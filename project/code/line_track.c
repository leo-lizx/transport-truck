#include "line_track.h"

#include <math.h>

#include "config/configLine.h"

/* 丢线时假定线在排外侧半个间距处，按最后看到的一侧继续横移找线。 */
#define LT_EDGE_OFFSET_MM   (((float)LINE_SENSOR_COUNT * 0.5f) * LINE_SENSOR_PITCH_MM)
#define LT_DT_MAX_S         (0.050f)

static float clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static void enter_state(line_track_t *lt, lt_state_t s, uint32_t now_ms)
{
    lt->state = s;
    lt->state_start_ms = now_ms;
}

static lf_output_t fault_out(line_track_t *lt, lt_fault_t f, uint32_t now_ms)
{
    lf_output_t out = {LF_CMD_STOP};

    lt->fault = f;
    lt->vx_mps = 0.0f;
    lt->vy_mps = 0.0f;
    enter_state(lt, LT_STATE_FAULT, now_ms);
    return out;
}

/* 每段从横线处（弯顶，斜率≈0）或起点直线出发，斜率估计与速度从零开始。 */
static void begin_segment(line_track_t *lt, const lf_input_t *in)
{
    lt->armed = 0U;
    lt->cross_cnt = 0U;
    lt->slope = 0.0f;
    lt->slope_ref_ok = 0U;
    lt->lost_dist_m = 0.0f;
    lt->vx_mps = 0.0f;
    lt->vy_mps = 0.0f;
    lt->seg_start_y_m = in->pose_y_m;
    lt->last_pose_y_m = in->pose_y_m;
    enter_state(lt, LT_STATE_RUN, in->now_ms);
}

/* 横线：原地停住（目标 = 当前位置），进入停顿。 */
static lf_output_t stop_out(line_track_t *lt, const lf_input_t *in)
{
    lf_output_t out = {LF_CMD_MOVE_TO};

    out.target_x_m = in->pose_x_m;
    out.target_y_m = in->pose_y_m;
    ++lt->cross_done;
    lt->vx_mps = 0.0f;
    lt->vy_mps = 0.0f;
    enter_state(lt, LT_STATE_STOPPING, in->now_ms);
    return out;
}

static void update_slope(line_track_t *lt, float x_line_m, float pose_y_m)
{
    float dy;

    if (lt->slope_ref_ok == 0U) {
        lt->slope_ref_x_m = x_line_m;
        lt->slope_ref_y_m = pose_y_m;
        lt->slope_ref_ok = 1U;
        return;
    }
    dy = pose_y_m - lt->slope_ref_y_m;
    if (dy >= LINE_TRACK_SLOPE_BASE_M) {
        float raw = (x_line_m - lt->slope_ref_x_m) / dy;

        lt->slope += LINE_TRACK_SLOPE_LPF_ALPHA * (raw - lt->slope);
        lt->slope = clampf(lt->slope, -LINE_TRACK_SLOPE_MAX, LINE_TRACK_SLOPE_MAX);
        lt->slope_ref_x_m = x_line_m;
        lt->slope_ref_y_m = pose_y_m;
    }
}

static lf_output_t run_step(line_track_t *lt, const lf_input_t *in, float dt_s)
{
    lf_output_t out = {LF_CMD_VELOCITY};
    const line_meas_t *m = &lt->meas;
    float dy = in->pose_y_m - lt->last_pose_y_m;
    float e_mm;
    float vx;
    float vy;

    lt->last_pose_y_m = in->pose_y_m;

    if (in->sensor_ok == 0U) {
        /* 偶发读失败：沿用上一拍并继续刷新底盘速度看门狗。 */
        out.vx_mps = lt->vx_mps;
        out.vy_mps = lt->vy_mps;
        return out;
    }
    if ((in->now_ms - lt->state_start_ms) >= LINE_TRACK_SEG_TIMEOUT_MS) {
        return fault_out(lt, LT_FAULT_TIMEOUT, in->now_ms);
    }

    if ((lt->armed == 0U) && (m->cross == 0U) &&
        ((in->pose_y_m - lt->seg_start_y_m) >= LINE_TRACK_REARM_M)) {
        lt->armed = 1U;
    }
    if ((lt->armed != 0U) && (m->cross != 0U)) {
        if (++lt->cross_cnt >= LINE_CROSS_CONFIRM_SAMPLES) {
            return stop_out(lt, in);
        }
    } else {
        lt->cross_cnt = 0U;
    }

    if (m->valid != 0U) {
        if (lt->have_valid == 0U) {
            lt->offset_filt_mm = m->offset_mm;
            lt->have_valid = 1U;
        } else {
            lt->offset_filt_mm += LINE_TRACK_OFFSET_LPF_ALPHA * (m->offset_mm - lt->offset_filt_mm);
        }
        lt->lost_dist_m = 0.0f;
        update_slope(lt, in->pose_x_m + (lt->offset_filt_mm * 0.001f), in->pose_y_m);
        e_mm = lt->offset_filt_mm;
        /* 线在前馈方向的反侧且偏差已明显：线正在拐回（如 S 线末端接直线），
         * 斜率估计还停在旧值，按拍快速衰减，避免前馈把车继续推出线外。 */
        if (((e_mm * lt->slope) < 0.0f) && (fabsf(e_mm) > LINE_TRACK_SLOPE_DECAY_ERR_MM)) {
            lt->slope *= (1.0f - LINE_TRACK_SLOPE_DECAY_PER_TICK);
        }
    } else if (m->lost != 0U) {
        lt->lost_dist_m += fabsf(dy);
        if (lt->lost_dist_m > LINE_TRACK_LOST_MAX_M) {
            return fault_out(lt, LT_FAULT_LOST, in->now_ms);
        }
        e_mm = (lt->offset_filt_mm >= 0.0f) ? LT_EDGE_OFFSET_MM : -LT_EDGE_OFFSET_MM;
    } else {
        /* 横线确认中或未武装时看到宽压线：保持上一偏差。 */
        e_mm = lt->offset_filt_mm;
    }

    /* 死区：去掉量化抖动引起的小幅来回横移。 */
    if (fabsf(e_mm) <= LINE_TRACK_DEADBAND_MM) {
        e_mm = 0.0f;
    } else {
        e_mm -= (e_mm > 0.0f) ? LINE_TRACK_DEADBAND_MM : -LINE_TRACK_DEADBAND_MM;
    }

    /* 前进速度：巡航 → 斜率限合速度 → 偏差大时降速 → 丢线降到最低速 → 加速度限幅。 */
    vy = LINE_TRACK_V_CRUISE_MPS;
    {
        float v_total = LINE_TRACK_V_TOTAL_MAX_MPS / sqrtf(1.0f + (lt->slope * lt->slope));
        if (vy > v_total) { vy = v_total; }
    }
    if (fabsf(e_mm) > LINE_TRACK_SLOW_ERR_MM) {
        vy *= LINE_TRACK_SLOW_ERR_MM / fabsf(e_mm);
    }
    if (m->lost != 0U) {
        vy = LINE_TRACK_V_MIN_MPS;
    }
    if (vy < LINE_TRACK_V_MIN_MPS) {
        vy = LINE_TRACK_V_MIN_MPS;
    }
    if (vy > (lt->vy_mps + (LINE_TRACK_ACCEL_MPS2 * dt_s))) {
        vy = lt->vy_mps + (LINE_TRACK_ACCEL_MPS2 * dt_s);
    }

    vx = (lt->slope * vy) + (LINE_TRACK_KP_PER_S * e_mm * 0.001f);
    vx = clampf(vx, -LINE_TRACK_VX_MAX_MPS, LINE_TRACK_VX_MAX_MPS);
    /* vx 变化率限制：量化跳变不会直接变成横向冲击。 */
    vx = clampf(vx, lt->vx_mps - (LINE_TRACK_VX_SLEW_MPS2 * dt_s),
                lt->vx_mps + (LINE_TRACK_VX_SLEW_MPS2 * dt_s));

    lt->vx_mps = vx;
    lt->vy_mps = vy;
    out.vx_mps = vx;
    out.vy_mps = vy;
    return out;
}

void line_track_init(line_track_t *lt)
{
    *lt = (line_track_t){0};
    lt->state = LT_STATE_WARMUP;
}

lf_output_t line_track_step(line_track_t *lt, const lf_input_t *in)
{
    lf_output_t out = {LF_CMD_NONE};
    float dt_s;

    if ((lt->state == LT_STATE_DONE) || (lt->state == LT_STATE_FAULT)) {
        return out;
    }

    if (lt->started == 0U) {
        lt->started = 1U;
        lt->last_ms = in->now_ms;
        lt->state_start_ms = in->now_ms;
        out.type = LF_CMD_HOLD_YAW;
    }
    dt_s = clampf((float)(in->now_ms - lt->last_ms) * 0.001f, 0.0f, LT_DT_MAX_S);
    lt->last_ms = in->now_ms;

    if (in->sensor_ok != 0U) {
        lt->iic_fail_cnt = 0U;
        lt->meas = line_measure(in->raw_state, lt->offset_filt_mm);
    } else if (++lt->iic_fail_cnt >= LINE_IIC_FAIL_MAX) {
        return fault_out(lt, LT_FAULT_IIC, in->now_ms);
    }

    switch (lt->state) {
    case LT_STATE_WARMUP:
        if (((in->now_ms - lt->state_start_ms) >= LINE_TRACK_WARMUP_MS) && (in->sensor_ok != 0U)) {
            if (lt->meas.valid == 0U) {
                return fault_out(lt, LT_FAULT_NO_LINE, in->now_ms);
            }
            begin_segment(lt, in);
            return run_step(lt, in, dt_s);
        }
        break;

    case LT_STATE_RUN:
        return run_step(lt, in, dt_s);

    case LT_STATE_STOPPING:
        if ((in->chassis_arrived != 0U) ||
            ((in->now_ms - lt->state_start_ms) >= LINE_STOP_SETTLE_TIMEOUT_MS)) {
            enter_state(lt, LT_STATE_DWELL, in->now_ms);
        }
        break;

    case LT_STATE_DWELL:
        if ((in->now_ms - lt->state_start_ms) >= LINE_TRACK_DWELL_MS) {
            if (lt->cross_done >= LINE_TRACK_STOP_COUNT) {
                enter_state(lt, LT_STATE_DONE, in->now_ms);
                out.type = LF_CMD_STOP;
                return out;
            }
            begin_segment(lt, in);
            return run_step(lt, in, dt_s);
        }
        break;

    default:
        break;
    }
    return out;
}
