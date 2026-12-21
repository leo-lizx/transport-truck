#include "line_track.h"

#include <math.h>

#include "config/configLine.h"

#define LT_SAMPLE_MS              (5U)
#define LT_CHASSIS_PERIOD_S       (0.020f)
#define LT_PREVIEW_S              (LT_CHASSIS_PERIOD_S + LT_SAMPLE_MS * 0.001f)
#define LT_BRAKE_MPS2             (12.0f)
#define LT_LOST_EDGE_MM           (45.0f)  /* 探头半宽 40.25 mm，纵线半宽 10 mm */
#define LT_OUTER_SENSOR_MM        (0.5f * (LINE_SENSOR_COUNT - 1U) * LINE_SENSOR_PITCH_MM)
#define LT_CUT_SCALE              (2.59807621f)  /* 1.5√3 */
#define LT_CURVE_LOOKAHEAD_M      (0.035f)

static const float s_cross_y_m[LINE_STOP_COUNT] = LINE_CROSS_FIELD_Y_M_INIT;

static float clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static void enter_state(line_track_t *lt, lt_state_t state, uint32_t now_ms)
{
    lt->state = state;
    lt->state_start_ms = now_ms;
}

static lf_output_t fault_out(line_track_t *lt, lt_fault_t fault, uint32_t now_ms)
{
    lf_output_t out = {LF_CMD_STOP};

    lt->fault = fault;
    lt->vx_mps = 0.0f;
    lt->vy_mps = 0.0f;
    enter_state(lt, LT_STATE_FAULT, now_ms);
    return out;
}

static void begin_segment(line_track_t *lt, const lf_input_t *in)
{
    ++lt->station;
    lt->departure_x_m = (lt->station > 1U) ? line_path_x(in->pose_y_m + LINE_BAR_AHEAD_M) : 0.0f;
    lt->segment_ms = 0U;
    lt->cross_cnt = 0U;
    lt->have_valid = 0U;
    lt->lost_dist_m = 0.0f;
    lt->last_pose_y_m = in->pose_y_m;
    lt->offset_filt_mm = 0.0f;
    lt->profile_vy_mps = 0.0f;
    enter_state(lt, LT_STATE_RUN, in->now_ms);
}

/* 起弯点与首站之间的弦离黑线最多 17.63 mm。关闭内切时还原场地曲线。 */
static float entry_blend(void)
{
    return clampf(LINE_TRACK_INNER_CUT_MM / 18.0f, 0.0f, 1.0f);
}

/* 同一条参考轨迹同时给出目标偏差 (mm) 和 dx_ref/dy，探头排为定位基准。 */
static float reference(const line_track_t *lt, float y, float x, float *slope)
{
    float start_x = lt->departure_x_m;
    float u = x / LINE_PATH_AMP_M;
    float cut_mm = LINE_TRACK_INNER_CUT_MM;
    float gain = LT_CUT_SCALE * cut_mm;
    float shape = u * u;
    float derivative = 1.0f - 3.0f * shape;

    *slope = line_path_slope(y);
    if (cut_mm <= 0.0f || y <= LINE_PATH_Y_BEGIN_M ||
        y >= s_cross_y_m[lt->station - 1U]) {
        return 0.0f;
    }
    if (lt->station == 1U) {
        /* 155～435 mm 走斜线，两端用抛物线连接，进入和离开时横向速度为零。 */
        const float length = LINE_PATH_APEX1_Y_M - LINE_PATH_Y_BEGIN_M;
        const float ramp = LINE_TRACK_ENTRY_RAMP_M;
        float t = y - LINE_PATH_Y_BEGIN_M;
        float edge = fminf(t, length - t);
        float m = LINE_PATH_AMP_M / (length - ramp);
        float dx = m * ((edge < ramp) ? 0.5f * edge * edge / ramp : edge - 0.5f * ramp);
        float ref = (t < 0.5f * length) ? dx : LINE_PATH_AMP_M - dx;
        float blend = entry_blend();
        *slope += blend * (m * fminf(1.0f, edge / ramp) - *slope);
        return blend * (x - ref) * 1000.0f;
    }
    /* 进站用归一化 u(1-u²)，弯顶正好居中。离站从吸点接入，中线处斜率连续。 */
    if (fabsf(start_x) >= LINE_SENSOR_PITCH_MM * 0.001f && x * start_x > 0.0f) {
        shape = fminf(x / start_x, 1.0f);
        derivative = 1.0f - 2.0f * shape;
    }
    *slope *= 1.0f - gain * 0.001f * derivative / LINE_PATH_AMP_M;
    return gain * u * (1.0f - shape);
}

/* 只累计确认为全白的里程，I2C 失败由连续读失败保护单独处理。 */
static uint8_t lost_too_far(line_track_t *lt, const lf_input_t *in)
{
    if (lt->meas.valid) {
        lt->lost_dist_m = 0.0f;
    } else if (lt->meas.lost) {
        lt->lost_dist_m += fabsf(in->pose_y_m - lt->last_pose_y_m);
    }
    lt->last_pose_y_m = in->pose_y_m;
    return (uint8_t)(lt->lost_dist_m > LINE_TRACK_LOST_MAX_M);
}

static float plan_speed(line_track_t *lt, float bar_y, float slope_y, float distance, float dt_s)
{
    float d = distance - LINE_TRACK_SEEK_DIST_M;
    float limit = LINE_TRACK_SEEK_SPEED_MPS;
    float accel = LINE_TRACK_ACCEL_MPS2;
    float decel = LINE_TRACK_DECEL_MPS2;
    float cruise = LINE_TRACK_V_CRUISE_MPS;
    float tangent = sqrtf(1.0f + lt->slope * lt->slope);

    if (lt->station == 1U) {
        if (bar_y < LINE_PATH_Y_BEGIN_M) {
            /* 起点到第一拐点（0~155 mm）纯惯导直行：快速提速并在拐点前平稳收敛到入弯速度。 */
            cruise = fminf(cruise, LINE_TRACK_LAUNCH_CRUISE_MPS);
            d = LINE_PATH_Y_BEGIN_M - bar_y;
            limit = fminf(cruise, LINE_TRACK_LAUNCH_ENTRY_MPS);
        } else {
            /* 第一弯从直行转对角轮反转，给满载留出换向与横线对中余量。 */
            accel = fminf(accel, LINE_TRACK_BEND1_ACCEL_MPS2);
            decel = fminf(decel, LINE_TRACK_BEND1_DECEL_MPS2);
            cruise = fminf(cruise, LINE_TRACK_BEND1_CENTER_MPS +
                           entry_blend() * (LINE_TRACK_BEND1_CRUISE_MPS - LINE_TRACK_BEND1_CENTER_MPS));
        }
    }
    /* 已过横线，不再整段维持找线低速。仍按实际剩余距离收速，保留原制动点。 */
    if (lt->state == LT_STATE_ADVANCE && distance > 0.0f) {
        d = distance - LINE_TRACK_ADVANCE_SLOW_M;
        cruise = fminf(cruise, LINE_TRACK_ADVANCE_MAX_MPS);
    }
    /* v·T + (v² - v抓线²)/(2a) ≤ d。预留一拍底盘响应时间后求解限速。 */
    if (d > limit * LT_CHASSIS_PERIOD_S) {
        float dv = decel * LT_CHASSIS_PERIOD_S;
        limit = sqrtf(limit * limit + 2.0f * decel * d + dv * dv) - dv;
    }
    limit = fminf(limit, cruise);
    /* 斜向离站时把合加速度预算换算成纵向分量。 */
    accel = fminf(accel, LINE_TRACK_CURVE_AX_MPS2 / tangent);
    limit = fminf(limit, LINE_TRACK_V_TOTAL_MAX_MPS / tangent);
    /* 直道满速时也给正常压线纠偏留出合速度余量。 */
    {
        float reserve = LINE_TRACK_KP_PER_S * (LINE_TRACK_SLOW_BEGIN_M + LINE_DEADBAND_MM * 0.001f);
        limit = fminf(limit, sqrtf(LINE_TRACK_V_TOTAL_MAX_MPS * LINE_TRACK_V_TOTAL_MAX_MPS -
                                   reserve * reserve));
    }
    if (bar_y >= LINE_PATH_Y_BEGIN_M && distance > LINE_TRACK_SEEK_DIST_M) {
        /* 前方斜率变化对应的横向加速度约为 x''(y)·vy²，换向前先给轮子留余量。 */
        float next_y = fminf(slope_y + LT_CURVE_LOOKAHEAD_M, bar_y + distance);
        float next_slope;
        float delta;
        (void)reference(lt, next_y, line_path_x(next_y), &next_slope);
        delta = fabsf(next_slope - lt->slope);
        float span = next_y - slope_y;
        if (span > 0.0f && delta * limit * limit > LINE_TRACK_CURVE_AX_MPS2 * span) {
            limit = sqrtf(LINE_TRACK_CURVE_AX_MPS2 * span / delta);
        }
    }
    lt->profile_vy_mps = fminf(limit, lt->profile_vy_mps + accel * dt_s);
    return lt->profile_vy_mps;
}

static lf_output_t velocity(line_track_t *lt, float vx, float vy)
{
    lf_output_t out = {LF_CMD_VELOCITY};
    lt->vx_mps = out.vx_mps = vx;
    lt->vy_mps = out.vy_mps = vy;
    return out;
}

static float smooth_step(float t)
{
    t = clampf(t, 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

/* 横线前 120 mm 起逐步收拢，最后 60 mm 完全用纵线纠偏。 */
static float center_weight(float distance)
{
    return smooth_step((LINE_TRACK_CENTER_DIST_M - distance) / (0.5f * LINE_TRACK_CENTER_DIST_M));
}

/* 居中和过冲时前馈随实际纵速，滞后时平滑恢复规划前馈。 */
static lf_output_t follow_velocity(line_track_t *lt, float plan_vy, float error_m,
                                   float dt_s, uint8_t inertial)
{
    const float max_sq = LINE_TRACK_V_TOTAL_MAX_MPS * LINE_TRACK_V_TOTAL_MAX_MPS;
    float floor_vy = (inertial || lt->meas.valid) ? LINE_TRACK_ON_LINE_VY_MPS : LINE_TRACK_RECOVER_VY_MPS;
    uint8_t recovering = (uint8_t)(!inertial &&
                          (lt->meas.lost || (lt->state == LT_STATE_SEEK && !lt->meas.cross &&
                                             lt->meas.black_count > LINE_TRACK_NORMAL_MAX_COUNT)));
    float decel = recovering ? LINE_TRACK_RECOVER_DECEL_MPS2 : LINE_TRACK_DECEL_MPS2;
    float lag_m = (lt->slope * error_m > 0.0f) ? fabsf(error_m) : 0.0f;
    float slow_error_m = fabsf(error_m);
    float ratio, vy;
    float vy_max = fminf(plan_vy, lt->vy_mps + LINE_TRACK_ACCEL_MPS2 * dt_s);
    float vy_min = fmaxf(lt->vy_mps - decel * dt_s, floor_vy);
    float blend = smooth_step(lag_m / LINE_TRACK_SLOW_BEGIN_M);
    float feed = LINE_TRACK_VX_FF_GAIN * lt->slope;
    float a = feed * (1.0f - blend);
    float b = feed * blend * plan_vy + LINE_TRACK_KP_PER_S * error_m;
    float vx;

    /* 比赛找横线时，前沿只压黑部分探头也可能持续多拍。保留降速，避免按全白追线爬行。 */
    if (lt->competition && lt->state == LT_STATE_SEEK &&
        lt->meas.black_count > LINE_TRACK_NORMAL_MAX_COUNT && LINE_TRACK_SPEED == LINE_TRACK_FAST) {
        floor_vy = LINE_TRACK_ON_LINE_VY_MPS;
    }
    /* 内切时剩余探头余量也约束纵速，避免贴外缘时误差仍很小。 */
    if (!inertial && lt->meas.valid) {
        float offset = fabsf(lt->offset_filt_mm);
        float deadband = LINE_DEADBAND_MM * smooth_step((LT_OUTER_SENSOR_MM - offset) /
                                                       LINE_SENSOR_PITCH_MM - 0.5f);
        /* 入弯横移滞后时及时收纵速，直道保留两格探头的波动余量。 */
        slow_error_m = fmaxf(slow_error_m - (1.0f - blend) * deadband * 0.001f,
                             (offset - deadband) * 0.001f);
    }
    ratio = recovering ? 1.0f : smooth_step((slow_error_m - LINE_TRACK_SLOW_BEGIN_M) /
                                             (LINE_TRACK_SLOW_FULL_M - LINE_TRACK_SLOW_BEGIN_M));
    vy = plan_vy - ratio * fmaxf(0.0f, plan_vy - floor_vy);

    /* 先保留本拍按减速斜坡可达的纵速，再分配横移。站前规划始终优先。 */
    vy_min = fminf(vy_min, vy_max);
    vy = clampf(vy, vy_min, vy_max);
    /* forward = vy + blend * (plan_vy - vy)，所以 vx = a * vy + b。
     * 超限时直接求与速度圆的交点，避免上一拍压低 vy、下一拍又提速的振荡。 */
    vx = clampf(a * vy + b, -LINE_TRACK_VX_MAX_MPS, LINE_TRACK_VX_MAX_MPS);
    if (vx * vx + vy * vy > max_sq) {
        float q = 1.0f + a * a;
        float circle_vy = (sqrtf(fmaxf(0.0f, q * max_sq - b * b)) - a * b) / q;
        float at_vx_max = sqrtf(fmaxf(0.0f, max_sq - LINE_TRACK_VX_MAX_MPS * LINE_TRACK_VX_MAX_MPS));
        float vx_limit;
        vy = clampf(fmaxf(at_vx_max, circle_vy), vy_min, vy);
        vx_limit = fminf(LINE_TRACK_VX_MAX_MPS, sqrtf(fmaxf(0.0f, max_sq - vy * vy)));
        vx = clampf(a * vy + b, -vx_limit, vx_limit);
    }
    return velocity(lt, vx, vy);
}

/* 模式 13 的 start_line() 直接进 RUN，位姿相对起点。任务管理横线停车、
 * 重新起步和执行器时序，只需要低速居中循迹和一次 MOVE_TO 横线事件。 */
static lf_output_t mission_segment(line_track_t *lt, const lf_input_t *in, float dt_s)
{
    float bar_y = in->pose_y_m + LINE_START_BAR_FIELD_Y_M;
    float vy = fminf(LINE_V_CRUISE_MPS, lt->vy_mps + LINE_ACCEL_MPS2 * dt_s);
    float dv = LINE_MISSION_VX_SLEW_MPS2 * dt_s;
    float vx;
    float error;

    if (lt->meas.cross && in->pose_y_m - lt->seg_start_y_m >= LINE_TRACK_REARM_M) {
        if (++lt->cross_cnt >= LINE_CROSS_CONFIRM_SAMPLES) {
            lf_output_t out = {LF_CMD_MOVE_TO};
            out.target_x_m = in->pose_x_m;
            out.target_y_m = in->pose_y_m;
            return out;
        }
    } else {
        lt->cross_cnt = 0U;
    }
    lt->slope = line_path_slope(bar_y);
    if (lost_too_far(lt, in)) {
        return fault_out(lt, LT_FAULT_LOST, in->now_ms);
    }
    if (lt->meas.valid) {
        error = lt->offset_mm - clampf(lt->offset_mm, -LINE_MISSION_DEADBAND_MM, LINE_MISSION_DEADBAND_MM);
        error *= 0.001f;
    } else {
        error = line_path_x(bar_y) - in->pose_x_m;
    }
    lt->error_filt_m += LINE_MISSION_OFFSET_LPF_ALPHA * (error - lt->error_filt_m);
    vy = fminf(vy, LINE_V_TOTAL_MAX_MPS / sqrtf(1.0f + lt->slope * lt->slope));
    vx = lt->slope * vy + LINE_MISSION_KP_PER_S * lt->error_filt_m;
    vx = clampf(vx, lt->vx_mps - dv, lt->vx_mps + dv);
    /* 任务模式保持原有等比限幅。 */
    if (vx * vx + vy * vy > LINE_V_TOTAL_MAX_MPS * LINE_V_TOTAL_MAX_MPS) {
        float scale = LINE_V_TOTAL_MAX_MPS / sqrtf(vx * vx + vy * vy);
        vx *= scale;
        vy *= scale;
    }
    return velocity(lt, vx, vy);
}

static float brake_distance(const line_track_t *lt)
{
    return lt->vy_mps * (0.5f * LT_CHASSIS_PERIOD_S + lt->vy_mps / (2.0f * LT_BRAKE_MPS2));
}

/* 站间按相对内切轨迹的误差分级介入。接近外侧探头或横线时优先信任纵线。 */
static float tracking_error(line_track_t *lt, float model_m, float distance)
{
    float ir_mm = lt->offset_filt_mm - lt->target_offset_mm;
    float e = fabsf(ir_mm);
    float weak = smooth_step((e - LINE_TRACK_IR_BEGIN_MM) /
                             (LINE_TRACK_IR_MID_MM - LINE_TRACK_IR_BEGIN_MM));
    float strong = smooth_step((e - LINE_TRACK_IR_MID_MM) /
                               (LINE_TRACK_IR_FULL_MM - LINE_TRACK_IR_MID_MM));
    float edge = smooth_step((fabsf(lt->offset_filt_mm) - (LT_OUTER_SENSOR_MM - LINE_SENSOR_PITCH_MM)) /
                             LINE_SENSOR_PITCH_MM);
    float near = center_weight(distance);
    float trim = 0.001f * LINE_TRACK_IR_BEGIN_MM;
    float gain = 1.0f + near * (LINE_TRACK_CENTER_KP_PER_S / LINE_TRACK_KP_PER_S - 1.0f);
    lt->ir_weight = fmaxf(fmaxf(near, edge), 0.3f * weak + 0.7f * strong);
    /* 压线时限住累计里程漂移的影响，防止切入红外后仍被反向拉走。 */
    model_m = clampf(model_m, -trim, trim);
    return model_m + lt->ir_weight * (ir_mm * 0.001f * gain - model_m);
}

/* 底盘到位窗口为 ±30 mm，横线处就下发 MOVE_TO 会提前停。
 * 离开宽横线后用纵线微调，进入制动距离内只下发一次真实吸点。 */
static lf_output_t advance(line_track_t *lt, const lf_input_t *in, float pick_y, float dt_s)
{
    float bar_y = in->pose_y_m + LINE_BAR_AHEAD_M;
    float remaining = pick_y - bar_y;
    float plan_distance = 0.0f;
    float error;

    lt->target_offset_mm = 0.0f;
    lt->slope = line_path_slope(bar_y);
    if (lost_too_far(lt, in)) {
        return fault_out(lt, LT_FAULT_LOST, in->now_ms);
    }
    if (remaining <= brake_distance(lt)) {
        lf_output_t out = {LF_CMD_MOVE_TO};
        out.target_x_m = line_path_x(pick_y);
        out.target_y_m = pick_y - LINE_BAR_AHEAD_M;
        lt->vx_mps = 0.0f;
        lt->vy_mps = 0.0f;
        enter_state(lt, LT_STATE_STOPPING, in->now_ms);
        return out;
    }
    if (lt->competition && lt->station < LINE_STOP_COUNT && LINE_TRACK_SPEED == LINE_TRACK_FAST) {
        plan_distance = remaining;
        /* 弯顶后的横移滞后会拖长停后微调，前馈先指向吸点，红外仍按当前读数纠偏。 */
        lt->slope = (line_path_x(pick_y) - line_path_x(bar_y)) / remaining;
    }
    error = line_path_x(bar_y) - in->pose_x_m;
    if (lt->meas.valid) {
        error = tracking_error(lt, error, 0.0f);
    }
    return follow_velocity(lt, plan_speed(lt, bar_y, bar_y, plan_distance, dt_s), error, dt_s, 0U);
}

/* 制动与停后微调共用探头目标，比赛末站的前移留到右转后。 */
static float stop_bar_y(const line_track_t *lt)
{
    float y = s_cross_y_m[lt->station - 1U];
    if (lt->station != LINE_STOP_COUNT) { return y + LINE_TRACK_PICK_ADVANCE_M; }
    return lt->competition ? y : y + LINE_TRACK_PICK5_ADVANCE_M;
}

static lf_output_t run_step(line_track_t *lt, const lf_input_t *in, float dt_s)
{
    float cross_y = s_cross_y_m[lt->station - 1U];
    const uint8_t stop_at_cross = (uint8_t)(lt->competition && lt->station == LINE_STOP_COUNT);
    float pick_y = stop_bar_y(lt);
    float bar_y = in->pose_y_m + LINE_BAR_AHEAD_M;
    float d = cross_y - bar_y;
    float line_x;
    float slope_y = bar_y;
    float error;
    uint8_t recent_line;

    lt->ir_weight = 0.0f;
    if (lt->meas.valid) {
        if (lt->have_valid) {
            lt->offset_filt_mm += LINE_OFFSET_LPF_ALPHA * (lt->offset_mm - lt->offset_filt_mm);
        } else {
            lt->offset_filt_mm = lt->offset_mm;
        }
        lt->have_valid = 1U;
        lt->last_valid_y_m = in->pose_y_m;
    }
    if (lt->state == LT_STATE_ADVANCE) {
        return advance(lt, in, pick_y, dt_s);
    }
    recent_line = (uint8_t)(lt->have_valid &&
                            fabsf(in->pose_y_m - lt->last_valid_y_m) <= LINE_X_FIX_MAX_GAP_M);
    if (lt->state == LT_STATE_RUN && d <= LINE_TRACK_WINDOW_M) {
        enter_state(lt, LT_STATE_SEEK, in->now_ms);
    }
    if (fabsf(d) <= LINE_TRACK_WINDOW_M && lt->meas.cross) {
        if (++lt->cross_cnt >= LINE_CROSS_CONFIRM_SAMPLES) {
            lf_input_t fixed = *in;
            lf_output_t out;
            fixed.pose_y_m = cross_y - LINE_BAR_AHEAD_M;
            fixed.pose_x_m = line_path_x(cross_y);
            if (recent_line) {
                fixed.pose_x_m -= lt->offset_filt_mm * 0.001f;
            }
            ++lt->cross_done;
            lt->have_valid = 0U;  /* 出横线后首个正常质心直接接管，不混入横线前的偏差。 */
            lt->lost_dist_m = 0.0f;
            enter_state(lt, LT_STATE_ADVANCE, in->now_ms);
            out = advance(lt, &fixed, pick_y, dt_s);
            out.set_pose = 1U;
            out.pose_x_m = fixed.pose_x_m;
            out.pose_y_m = fixed.pose_y_m;
            return out;
        }
    } else {
        lt->cross_cnt = 0U;
    }
    /* 末站里程可能先于探头到线。过预计中心仍给两拍确认机会，漏线则回原目标制动。 */
    if (d < -LINE_TRACK_WINDOW_M ||
        (stop_at_cross ? (d <= -LINE_TRACK_LAST_SEEK_EXTRA_M && !lt->cross_cnt)
                       : pick_y - bar_y <= brake_distance(lt))) {
        ++lt->cross_missed;
        enter_state(lt, LT_STATE_ADVANCE, in->now_ms);
        return advance(lt, in, pick_y, dt_s);
    }

    line_x = line_path_x(bar_y);
    lt->target_offset_mm = reference(lt, bar_y, line_x, &lt->slope);
    /* 横线前预看一拍底盘加一拍采样，越过预计中心后仍按当前位置继续找线。 */
    if (d > 0.0f && bar_y >= LINE_PATH_Y_BEGIN_M) {
        float preview = LT_PREVIEW_S;
        /* 已经横移过头时，提前收掉弯顶前馈，抵消编码器低通与轮速响应的迟滞。 */
        if (lt->meas.valid && lt->offset_filt_mm * lt->slope < 0.0f) {
            preview += 3.0f * LT_CHASSIS_PERIOD_S * center_weight(d) *
                       smooth_step(fabsf(lt->offset_filt_mm) / LINE_SENSOR_PITCH_MM);
        }
        slope_y = fminf(cross_y, bar_y + lt->vy_mps * preview);
        (void)reference(lt, slope_y, line_path_x(slope_y), &lt->slope);
    }
    uint8_t launch_straight = (uint8_t)(lt->station == 1U && bar_y < LINE_PATH_Y_BEGIN_M);
    if (launch_straight) {
        /* 起点到第一拐点（0~155 mm）为纯直线，直接用惯导居中，避开蓝框与红外量化抖动。 */
        lt->lost_dist_m = 0.0f;
        lt->last_pose_y_m = in->pose_y_m;
        error = line_x - in->pose_x_m;
        return follow_velocity(lt, plan_speed(lt, bar_y, slope_y, d, dt_s), error, dt_s, 1U);
    }
    if (lost_too_far(lt, in)) {
        return fault_out(lt, LT_FAULT_LOST, in->now_ms);
    }
    error = line_x - lt->target_offset_mm * 0.001f - in->pose_x_m;
    if (lt->meas.valid) {
        error = tracking_error(lt, error, d);
    } else if (recent_line && lt->meas.black_count > LINE_TRACK_NORMAL_MAX_COUNT &&
               fabsf(d) <= LINE_TRACK_WINDOW_M) {
        /* 打滑后，横线前沿若切回里程计会反向推离横线。沿最近纵线偏差收拢到中心。 */
        lt->target_offset_mm = 0.0f;
        lt->ir_weight = 1.0f;
        error = lt->offset_filt_mm * 0.001f;
    } else {
        if (lt->meas.lost && lt->have_valid) {
            /* 打滑会高估已走过的横移量。保持滑出侧的纠偏下界，模型只能加强追线。 */
            float sign = (lt->offset_filt_mm >= 0.0f) ? 1.0f : -1.0f;
            float edge_mm = sign * LT_LOST_EDGE_MM - lt->target_offset_mm;
            float edge = sign * fmaxf(LT_LOST_EDGE_MM, fabsf(edge_mm)) * 0.001f;
            /* 中间探头直接变白也可能是断线。若最后读数在排内且已越过参考线，
             * 仍限低速，但禁止凭旧符号继续盲横移。X1/X8 滑出始终按边缘追线。 */
            if (fabsf(lt->offset_mm) >= LT_OUTER_SENSOR_MM || sign * error >= 0.0f) {
                error = (sign > 0.0f) ? fmaxf(error, edge) : fminf(error, edge);
            }
        }
    }
    return follow_velocity(lt, plan_speed(lt, bar_y, slope_y, d, dt_s), error, dt_s, 0U);
}

void line_track_init(line_track_t *lt)
{
    *lt = (line_track_t){0};
}

lf_output_t line_track_step(line_track_t *lt, const lf_input_t *in)
{
    lf_output_t out = {LF_CMD_NONE};
    uint32_t elapsed;
    float dt_s;

    if (lt->state == LT_STATE_DONE || lt->state == LT_STATE_FAULT) {
        return out;
    }
    if (!lt->started) {
        lt->started = 1U;
        lt->state_start_ms = lt->last_ms = in->now_ms;
        out.type = LF_CMD_HOLD_YAW;
    }
    elapsed = in->now_ms - lt->last_ms;
    lt->last_ms = in->now_ms;
    /* 先计入上个状态持续的完整间隔，含触发故障的最后一拍。终态不再累计。 */
    if (lt->state != LT_STATE_WARMUP) {
        lt->total_ms += elapsed;
        if (lt->state != LT_STATE_DWELL) {
            lt->segment_ms += elapsed;
            lt->drive_ms += elapsed;
        }
    }
    dt_s = fminf((float)elapsed * 0.001f, LT_CHASSIS_PERIOD_S);
    if (elapsed != LT_SAMPLE_MS) {
        lt->cross_cnt = 0U;  /* 不把跳拍前的全黑样本计入连续两拍 */
    }
    if (in->sensor_ok) {
        lt->iic_fail_cnt = 0U;
        lt->meas = line_measure(in->raw_state, lt->station ? lt->offset_filt_mm : lt->offset_mm);
        if (lt->station != 0U &&
            lt->meas.black_count > LINE_TRACK_NORMAL_MAX_COUNT) {
            lt->meas.valid = 0U;  /* 横线前沿可能只有 4～7 路压黑，运行期不更新纵线质心。 */
            /* 比赛允许仅最外侧一路未压黑，仍须在本站窗口连续两拍命中。 */
            if (lt->competition && (in->raw_state == 0x01U || in->raw_state == 0x80U)) {
                lt->meas.cross = 1U;
            }
        }
        if (lt->meas.valid) {
            lt->offset_mm = lt->meas.offset_mm;
        }
    } else {
        lt->meas = (line_meas_t){0};
        if (++lt->iic_fail_cnt >= LINE_IIC_FAIL_MAX) {
            return fault_out(lt, LT_FAULT_IIC, in->now_ms);
        }
    }

    if (lt->state == LT_STATE_WARMUP) {
        if ((lt->competition || in->now_ms - lt->state_start_ms >= LINE_TRACK_WARMUP_MS) && in->sensor_ok) {
            lf_input_t start = *in;
            float bar_y = LINE_TRACK_START_BAR_AT_BLUE ? 0.0f : LINE_BAR_AHEAD_M;
            if (!lt->meas.valid) {
                return fault_out(lt, LT_FAULT_NO_LINE, in->now_ms);
            }
            start.pose_x_m = line_path_x(bar_y) - lt->meas.offset_mm * 0.001f;
            start.pose_y_m = bar_y - LINE_BAR_AHEAD_M;
            begin_segment(lt, &start);
            out = run_step(lt, &start, dt_s);
            out.set_pose = 1U;
            out.pose_x_m = start.pose_x_m;
            out.pose_y_m = start.pose_y_m;
        }
        return out;
    }
    if (lt->state == LT_STATE_DWELL) {
        if (!lt->competition && in->now_ms - lt->state_start_ms < LINE_TRACK_DWELL_MS) {
            return out;
        }
        begin_segment(lt, in);
        /* 任务放块期间不调用循迹，离站时只推进一个采样周期。 */
        return run_step(lt, in, lt->competition ? LT_SAMPLE_MS * 0.001f : dt_s);
    }

    if (lt->segment_ms >= LINE_TRACK_SEG_TIMEOUT_MS) {
        return fault_out(lt, LT_FAULT_TIMEOUT, in->now_ms);
    }
    if (lt->state == LT_STATE_STOPPING && !in->chassis_arrived) {
        if (in->now_ms - lt->state_start_ms >= LINE_STOP_SETTLE_TIMEOUT_MS) {
            return fault_out(lt, LT_FAULT_TIMEOUT, in->now_ms);
        }
        return out;
    }
    if (lt->state == LT_STATE_STOPPING || lt->state == LT_STATE_TRIM) {
        /* 导航在 ±30 mm 内就能报到位。切速度模式后到位标志清零，按残差结束微调。 */
        if (lt->competition && lt->state == LT_STATE_STOPPING) {
            enter_state(lt, LT_STATE_TRIM, in->now_ms);
        }
        if (lt->state == LT_STATE_TRIM && in->now_ms - lt->state_start_ms < LINE_TRACK_TRIM_MS) {
            float y = stop_bar_y(lt);
            float dx = line_path_x(y) - in->pose_x_m;
            float dy = y - LINE_BAR_AHEAD_M - in->pose_y_m;
            if (fabsf(dx) > LINE_TRACK_TRIM_TOL_M || fabsf(dy) > LINE_TRACK_TRIM_TOL_M) {
                float gain = fminf(LINE_TRACK_TRIM_KP_PER_S,
                                   LINE_TRACK_TRIM_MAX_MPS / sqrtf(dx * dx + dy * dy));
                return velocity(lt, dx * gain, dy * gain);
            }
        }
        lt->vx_mps = lt->vy_mps = 0.0f;
        if (lt->station == LINE_STOP_COUNT) {
            enter_state(lt, LT_STATE_DONE, in->now_ms);
            out.type = LF_CMD_STOP;
        } else {
            enter_state(lt, LT_STATE_DWELL, in->now_ms);
        }
        return out;
    }
    if (lt->station == 0U) {
        return mission_segment(lt, in, dt_s);
    }
    return run_step(lt, in, dt_s);
}
