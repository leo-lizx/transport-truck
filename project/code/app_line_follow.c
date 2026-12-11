#include "app_line_follow.h"

#include "chassis_ctrl.h"
#include "config/configLine.h"
#include "drv_line_ir8.h"
#include "line_follow.h"

#define LINE_HOLD_YAW_DEG   (0.0f)
#define CROSS_LOG_MAX       (8U)

volatile app_line_debug_t g_line_debug;

static line_follow_t s_lf;
static uint8_t s_raw = 0xFFU;   /* 首次读成功前按"全白"处理 */

#if (LINE_FOLLOW_SENSOR_ONLY == 0)
static void apply_output(const lf_output_t *out)
{
    if (out->set_pose != 0U) {
        chassis_pose_t pose = chassis_ctrl_get_pose();
        chassis_ctrl_set_pose(out->pose_x_m, out->pose_y_m, pose.yaw_deg);
    }
    switch (out->type) {
    case LF_CMD_HOLD_YAW:
        chassis_ctrl_hold_yaw(LINE_HOLD_YAW_DEG);
        break;
    case LF_CMD_VELOCITY:
        chassis_ctrl_set_body_velocity(out->vx_mps, out->vy_mps, LINE_HOLD_YAW_DEG);
        break;
    case LF_CMD_MOVE_TO:
        chassis_ctrl_move_to_m_direct(out->target_x_m, out->target_y_m);
        break;
    case LF_CMD_STOP:
        chassis_ctrl_stop();
        break;
    default:
        break;
    }
}
#else
/* 标定模式：底盘不动，记录每条新出现横线时传感器排的 y。 */
static void sensor_only_log(const line_meas_t *m, float bar_y_m)
{
    static uint8_t s_cross_cnt;
    static uint8_t s_cross_latched;

    if (m->cross != 0U) {
        if ((s_cross_latched == 0U) && (++s_cross_cnt >= LINE_CROSS_CONFIRM_SAMPLES)) {
            s_cross_latched = 1U;
            if (g_line_debug.cross_log_count < CROSS_LOG_MAX) {
                g_line_debug.cross_log_bar_y_m[g_line_debug.cross_log_count] = bar_y_m;
                ++g_line_debug.cross_log_count;
            }
        }
    } else {
        s_cross_cnt = 0U;
        s_cross_latched = 0U;
    }
}
#endif

void app_line_follow_init(void)
{
    line_ir8_init();
    line_follow_init(&s_lf);
}

void app_line_follow_task(uint32_t now_ms)
{
    chassis_pose_t pose = chassis_ctrl_get_pose();
    uint8_t ok = line_ir8_read(&s_raw);
    float bar_y;
    line_meas_t m;

    if (ok == 0U) {
        ++g_line_debug.iic_fail_total;
    }

#if (LINE_FOLLOW_SENSOR_ONLY != 0)
    /* 标定模式里程计原点在起点车中心（排在起弯点），换算到场地 y 便于和横线表对照。 */
    bar_y = pose.y_m + LINE_START_BAR_FIELD_Y_M;
    m = line_measure(s_raw, g_line_debug.offset_mm);
    if (ok != 0U) {
        sensor_only_log(&m, bar_y);
    }
    (void)now_ms;
#else
    {
        lf_input_t in;
        lf_output_t out;

        in.now_ms          = now_ms;
        in.sensor_ok       = ok;
        in.raw_state       = s_raw;
        in.pose_x_m        = pose.x_m;
        in.pose_y_m        = pose.y_m;
        in.chassis_arrived = chassis_ctrl_is_arrived();
        out = line_follow_step(&s_lf, &in);
        apply_output(&out);
        m = s_lf.meas;
        /* 正式运行时起步后里程计已改写为场地坐标。 */
        bar_y = pose.y_m + LINE_BAR_AHEAD_M;
    }
#endif

    g_line_debug.raw          = s_raw;
    g_line_debug.black_mask   = m.black_mask;
    g_line_debug.black_count  = m.black_count;
    g_line_debug.cross        = m.cross;
    if (m.valid != 0U) {
        g_line_debug.offset_mm = m.offset_mm;
    }
    g_line_debug.pose_x_m     = pose.x_m;
    g_line_debug.pose_y_m     = pose.y_m;
    g_line_debug.bar_y_m      = bar_y;
    g_line_debug.state        = (uint8_t)s_lf.state;
    g_line_debug.fault        = (uint8_t)s_lf.fault;
    g_line_debug.stop_idx     = s_lf.stop_idx;
    g_line_debug.cross_missed = s_lf.cross_missed;
    g_line_debug.vx_mps       = s_lf.vx_mps;
    g_line_debug.vy_mps       = s_lf.vy_mps;
}
