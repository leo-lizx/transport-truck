#include "app_line_track.h"

#include "chassis_ctrl.h"
#include "drv_line_ir8.h"
#include "line_track.h"

#define LINE_HOLD_YAW_DEG   (0.0f)

volatile app_line_track_debug_t g_line_track_debug;

static line_track_t s_lt;
static uint8_t s_raw = 0xFFU;   /* 首次读成功前按"全白"处理 */

void app_line_track_apply(const lf_output_t *out)
{
    if (out->set_pose) {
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
        chassis_ctrl_move_to_m_direct_yaw(out->target_x_m, out->target_y_m, LINE_HOLD_YAW_DEG);
        break;
    case LF_CMD_STOP:
        chassis_ctrl_stop();
        break;
    default:
        break;
    }
}

void app_line_track_init(void)
{
    line_ir8_init();
    line_track_init(&s_lt);
    g_line_track_debug = (app_line_track_debug_t){0};
}

void app_line_track_task(uint32_t now_ms)
{
    chassis_pose_t pose = chassis_ctrl_get_pose();
    lf_input_t in;
    lf_output_t out;

    in.now_ms          = now_ms;
    in.sensor_ok       = line_ir8_read(&s_raw);
    in.raw_state       = s_raw;
    in.pose_x_m        = pose.x_m;
    in.pose_y_m        = pose.y_m;
    in.chassis_arrived = chassis_ctrl_is_arrived();
    if (in.sensor_ok == 0U) {
        ++g_line_track_debug.iic_fail_total;
    }

    out = line_track_step(&s_lt, &in);
    app_line_track_apply(&out);

    g_line_track_debug.raw         = s_raw;
    g_line_track_debug.black_mask  = s_lt.meas.black_mask;
    g_line_track_debug.black_count = s_lt.meas.black_count;
    g_line_track_debug.cross       = s_lt.meas.cross;
    g_line_track_debug.valid       = s_lt.meas.valid;
    g_line_track_debug.offset_mm   = s_lt.offset_mm;
    g_line_track_debug.target_offset_mm = s_lt.target_offset_mm;
    g_line_track_debug.ir_weight   = s_lt.ir_weight;
    g_line_track_debug.slope       = s_lt.slope;
    g_line_track_debug.vx_mps      = s_lt.vx_mps;
    g_line_track_debug.vy_mps      = s_lt.vy_mps;
    g_line_track_debug.pose_x_m    = out.set_pose ? out.pose_x_m : pose.x_m;
    g_line_track_debug.pose_y_m    = out.set_pose ? out.pose_y_m : pose.y_m;
    g_line_track_debug.state       = (uint8_t)s_lt.state;
    g_line_track_debug.station     = s_lt.station ? s_lt.station : 1U;
    g_line_track_debug.prepare_next = (uint8_t)(s_lt.state == LT_STATE_RUN || s_lt.state == LT_STATE_SEEK);
    g_line_track_debug.fault       = (uint8_t)s_lt.fault;
    g_line_track_debug.cross_done  = s_lt.cross_done;
    g_line_track_debug.cross_missed = s_lt.cross_missed;
    g_line_track_debug.segment_ms  = s_lt.segment_ms;
    g_line_track_debug.drive_ms    = s_lt.drive_ms;
    g_line_track_debug.total_ms    = s_lt.total_ms;
}
