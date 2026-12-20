#include "line_follow.h"

#include <math.h>

#include "config/configLine.h"

#define LINE_PI_F             (3.14159265f)
#define LINE_DT_MAX_S         (0.050f)
#define LINE_PATH_K           (LINE_PI_F / LINE_PATH_HALF_PERIOD_M)
#define LINE_LAST_APEX_Y_M    (LINE_PATH_APEX1_Y_M + (LINE_PATH_APEX_COUNT - 1U) * LINE_PATH_HALF_PERIOD_M)
#define LINE_ENTRY_K          (LINE_PI_F / (LINE_PATH_APEX1_Y_M - LINE_PATH_Y_BEGIN_M))
#define LINE_EXIT_K           (LINE_PI_F / (LINE_PATH_Y_END_M - LINE_LAST_APEX_Y_M))

static const float s_cross_y_m[LINE_STOP_COUNT] = LINE_CROSS_FIELD_Y_M_INIT;

/* 探头 i（0 = X1）中心相对排中心的位置，+ = 底盘 +x 方向。 */
static float sensor_pos_mm(float index)
{
    return (((float)(LINE_SENSOR_COUNT - 1U) * 0.5f) - index)
         * LINE_SENSOR_PITCH_MM * (float)LINE_SENSOR_DIR;
}

static float clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

line_meas_t line_measure(uint8_t raw_state, float last_offset_mm)
{
    line_meas_t m = {0};
    uint8_t i;
    float best_err = 0.0f;
    uint8_t have_best = 0U;
    int8_t run_start = -1;

    for (i = 0U; i < LINE_SENSOR_COUNT; ++i) {
        if (((raw_state >> (7U - i)) & 0x01U) == 0U) {
            m.black_mask |= (uint8_t)(1U << i);
            ++m.black_count;
        }
    }

    if (m.black_count == 0U) {
        m.lost = 1U;
        return m;
    }
    if (m.black_count >= LINE_CROSS_MIN_COUNT) {
        m.cross = 1U;
        return m;
    }

    /* 逐段扫描连续压线的探头；i 走到 COUNT 时收尾最后一段。 */
    for (i = 0U; i <= LINE_SENSOR_COUNT; ++i) {
        uint8_t black = (i < LINE_SENSOR_COUNT) && ((m.black_mask >> i) & 0x01U);

        if (black && (run_start < 0)) {
            run_start = (int8_t)i;
        } else if (!black && (run_start >= 0)) {
            float center = sensor_pos_mm(((float)run_start + (float)(i - 1U)) * 0.5f);
            float err = fabsf(center - last_offset_mm);

            if ((have_best == 0U) || (err < best_err)) {
                best_err = err;
                m.offset_mm = center;
                have_best = 1U;
            }
            run_start = -1;
        }
    }
    m.valid = 1U;
    return m;
}

/* 图纸给定首、末过渡长 280 / 305 mm，不能把中段的 235 mm 四分之一周期外推。
 * 各用半余弦连接直线和弯顶，确保接点的位置和一阶导数连续。 */
float line_path_x(float y_m)
{
    if ((y_m <= LINE_PATH_Y_BEGIN_M) || (y_m >= LINE_PATH_Y_END_M)) {
        return 0.0f;
    }
    if (y_m < LINE_PATH_APEX1_Y_M) {
        return 0.5f * LINE_PATH_AMP_M * (1.0f - cosf(LINE_ENTRY_K * (y_m - LINE_PATH_Y_BEGIN_M)));
    }
    if (y_m > LINE_LAST_APEX_Y_M) {
        return -0.5f * LINE_PATH_AMP_M * (1.0f + cosf(LINE_EXIT_K * (y_m - LINE_LAST_APEX_Y_M)));
    }
    return LINE_PATH_AMP_M * cosf(LINE_PATH_K * (y_m - LINE_PATH_APEX1_Y_M));
}

float line_path_slope(float y_m)
{
    if ((y_m <= LINE_PATH_Y_BEGIN_M) || (y_m >= LINE_PATH_Y_END_M)) {
        return 0.0f;
    }
    if (y_m < LINE_PATH_APEX1_Y_M) {
        return 0.5f * LINE_PATH_AMP_M * LINE_ENTRY_K * sinf(LINE_ENTRY_K * (y_m - LINE_PATH_Y_BEGIN_M));
    }
    if (y_m > LINE_LAST_APEX_Y_M) {
        return 0.5f * LINE_PATH_AMP_M * LINE_EXIT_K * sinf(LINE_EXIT_K * (y_m - LINE_LAST_APEX_Y_M));
    }
    return -LINE_PATH_AMP_M * LINE_PATH_K * sinf(LINE_PATH_K * (y_m - LINE_PATH_APEX1_Y_M));
}

/* 排压在第 idx 条横线上时车中心的场地 y。 */
static float detect_y(uint8_t idx)
{
    return s_cross_y_m[idx] - LINE_BAR_AHEAD_M;
}

static void enter_state(line_follow_t *lf, lf_state_t s, uint32_t now_ms)
{
    lf->state = s;
    lf->state_start_ms = now_ms;
}

static lf_output_t fault_out(line_follow_t *lf, lf_fault_t f, uint32_t now_ms)
{
    lf_output_t out = {LF_CMD_STOP};

    lf->fault = f;
    lf->vx_mps = 0.0f;
    lf->vy_mps = 0.0f;
    enter_state(lf, LF_STATE_FAULT, now_ms);
    return out;
}

static void begin_segment(line_follow_t *lf, uint8_t idx, uint32_t now_ms)
{
    lf->stop_idx = idx;
    lf->cross_cnt = 0U;
    lf->have_valid = 0U;
    lf->vx_mps = 0.0f;
    lf->vy_mps = 0.0f;
    enter_state(lf, LF_STATE_RUN, now_ms);
}

static lf_output_t stop_out(line_follow_t *lf, const lf_input_t *in, uint8_t cross_seen)
{
    lf_output_t out = {LF_CMD_MOVE_TO};
    uint8_t idx = lf->stop_idx;
    float cross_x = line_path_x(s_cross_y_m[idx]);

    out.target_x_m = cross_x;
    out.target_y_m = detect_y(idx);
    if (cross_seen != 0U) {
        /* 排正压在横线上：车中心 y 已知；横线前刚看到的线位置给出 x。 */
        out.set_pose = 1U;
        out.pose_y_m = detect_y(idx);
        out.pose_x_m = in->pose_x_m;
        if ((lf->have_valid != 0U) &&
            ((in->pose_y_m - lf->last_valid_y_m) <= LINE_X_FIX_MAX_GAP_M)) {
            out.pose_x_m = cross_x - (lf->offset_filt_mm * 0.001f);
        }
    } else {
        /* 越过窗口仍未见横线：不校正，退回到里程计认为的停点。 */
        ++lf->cross_missed;
    }
    lf->vx_mps = 0.0f;
    lf->vy_mps = 0.0f;
    enter_state(lf, LF_STATE_STOPPING, in->now_ms);
    return out;
}

/* 窗口内连续确认横线。 */
static uint8_t cross_confirmed(line_follow_t *lf, const lf_input_t *in)
{
    if ((lf->meas.cross != 0U) &&
        (fabsf(in->pose_y_m - detect_y(lf->stop_idx)) <= LINE_STOP_WINDOW_M)) {
        if (++lf->cross_cnt >= LINE_CROSS_CONFIRM_SAMPLES) {
            return 1U;
        }
    } else {
        lf->cross_cnt = 0U;
    }
    return 0U;
}

static float vy_profile(const line_follow_t *lf, float car_y_m, float slope, float dt_s)
{
    float d = detect_y(lf->stop_idx) - car_y_m;
    float v;

    if (d <= LINE_SEEK_DIST_M) {
        v = LINE_SEEK_SPEED_MPS;
    } else {
        v = sqrtf((LINE_SEEK_SPEED_MPS * LINE_SEEK_SPEED_MPS)
                  + (2.0f * LINE_DECEL_MPS2 * (d - LINE_SEEK_DIST_M)));
        if (v > LINE_V_CRUISE_MPS) {
            v = LINE_V_CRUISE_MPS;
        }
    }
    {
        float v_total = LINE_V_TOTAL_MAX_MPS / sqrtf(1.0f + (slope * slope));
        float v_accel = lf->vy_mps + (LINE_ACCEL_MPS2 * dt_s);

        if (v > v_total) { v = v_total; }
        if (v > v_accel) { v = v_accel; }
    }
    return v;
}

static lf_output_t run_step(line_follow_t *lf, const lf_input_t *in, float dt_s)
{
    lf_output_t out = {LF_CMD_VELOCITY};
    float bar_y = in->pose_y_m + LINE_BAR_AHEAD_M;
    float slope = line_path_slope(bar_y);
    float e_m;
    float vx;
    float vy;

    if (in->sensor_ok != 0U) {
        if (lf->meas.valid != 0U) {
            if (lf->have_valid == 0U) {
                lf->offset_filt_mm = lf->meas.offset_mm;
            } else {
                lf->offset_filt_mm += LINE_OFFSET_LPF_ALPHA
                                    * (lf->meas.offset_mm - lf->offset_filt_mm);
            }
            lf->have_valid = 1U;
            lf->last_valid_y_m = in->pose_y_m;
        }
        if (cross_confirmed(lf, in) != 0U) {
            return stop_out(lf, in, 1U);
        }
    }
    if (in->pose_y_m > (detect_y(lf->stop_idx) + LINE_STOP_WINDOW_M)) {
        return stop_out(lf, in, 0U);
    }
    if ((in->now_ms - lf->state_start_ms) >= LINE_SEG_TIMEOUT_MS) {
        return fault_out(lf, LF_FAULT_TIMEOUT, in->now_ms);
    }

    /* 本拍看得到线用传感器偏差，否则（丢线、横线、读失败）用模型与里程计的差。 */
    if ((in->sensor_ok != 0U) && (lf->meas.valid != 0U)) {
        float e_mm = lf->offset_filt_mm;

        if (fabsf(e_mm) <= LINE_DEADBAND_MM) {
            e_mm = 0.0f;
        } else {
            e_mm -= (e_mm > 0.0f) ? LINE_DEADBAND_MM : -LINE_DEADBAND_MM;
        }
        e_m = e_mm * 0.001f;
    } else {
        e_m = line_path_x(bar_y) - in->pose_x_m;
    }

    vy = vy_profile(lf, in->pose_y_m, slope, dt_s);
    vx = clampf((slope * vy) + (LINE_KP_PER_S * e_m), -LINE_VX_MAX_MPS, LINE_VX_MAX_MPS);

    lf->vx_mps = vx;
    lf->vy_mps = vy;
    out.vx_mps = vx;
    out.vy_mps = vy;
    return out;
}

void line_follow_init(line_follow_t *lf)
{
    *lf = (line_follow_t){0};
    lf->state = LF_STATE_WARMUP;
}

lf_output_t line_follow_step(line_follow_t *lf, const lf_input_t *in)
{
    lf_output_t out = {LF_CMD_NONE};
    float dt_s;

    if ((lf->state == LF_STATE_DONE) || (lf->state == LF_STATE_FAULT)) {
        return out;
    }

    if (lf->started == 0U) {
        lf->started = 1U;
        lf->last_ms = in->now_ms;
        lf->state_start_ms = in->now_ms;
        out.type = LF_CMD_HOLD_YAW;
    }
    dt_s = clampf((float)(in->now_ms - lf->last_ms) * 0.001f, 0.0f, LINE_DT_MAX_S);
    lf->last_ms = in->now_ms;

    if (in->sensor_ok != 0U) {
        lf->iic_fail_cnt = 0U;
        lf->meas = line_measure(in->raw_state, lf->offset_filt_mm);
    } else if (++lf->iic_fail_cnt >= LINE_IIC_FAIL_MAX) {
        return fault_out(lf, LF_FAULT_IIC, in->now_ms);
    }

    switch (lf->state) {
    case LF_STATE_WARMUP:
        if (((in->now_ms - lf->state_start_ms) >= LINE_WARMUP_MS) && (in->sensor_ok != 0U)) {
            lf_input_t start_in = *in;

            if (lf->meas.valid == 0U) {
                return fault_out(lf, LF_FAULT_NO_LINE, in->now_ms);
            }
            /* 排压在起弯点的线上：线位置已知，车中心 = 线位置 − 偏差、排后方 BAR_AHEAD。 */
            start_in.pose_x_m = line_path_x(LINE_START_BAR_FIELD_Y_M)
                              - (lf->meas.offset_mm * 0.001f);
            start_in.pose_y_m = LINE_START_BAR_FIELD_Y_M - LINE_BAR_AHEAD_M;
            begin_segment(lf, 0U, in->now_ms);
            out = run_step(lf, &start_in, dt_s);
            out.set_pose = 1U;
            out.pose_x_m = start_in.pose_x_m;
            out.pose_y_m = start_in.pose_y_m;
            return out;
        }
        break;

    case LF_STATE_RUN:
        return run_step(lf, in, dt_s);

    case LF_STATE_STOPPING:
        if ((in->chassis_arrived != 0U) ||
            ((in->now_ms - lf->state_start_ms) >= LINE_STOP_SETTLE_TIMEOUT_MS)) {
            enter_state(lf, LF_STATE_DWELL, in->now_ms);
        }
        break;

    case LF_STATE_DWELL:
        if ((in->now_ms - lf->state_start_ms) >= LINE_STOP_DWELL_MS) {
            if ((uint8_t)(lf->stop_idx + 1U) >= LINE_STOP_COUNT) {
                enter_state(lf, LF_STATE_DONE, in->now_ms);
                out.type = LF_CMD_STOP;
                return out;
            }
            begin_segment(lf, (uint8_t)(lf->stop_idx + 1U), in->now_ms);
            return run_step(lf, in, dt_s);
        }
        break;

    default:
        break;
    }
    return out;
}
