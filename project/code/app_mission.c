#include "app_mission.h"

#include <math.h>
#include "app_line_track.h"
#include "app_servo_test.h"
#include "app_link.h"
#include "chassis_ctrl.h"
#include "config/configMission.h"
#include "config/pinMap.h"
#include "drv_line_ir8.h"
#include "drv_servo.h"
#include "drv_stepper.h"
#include "drv_suction.h"
#include "mission_log.h"
#include "zf_driver_gpio.h"
#include "zf_driver_uart.h"

volatile app_mission_debug_t g_mission_debug;
static mission_ctrl_t s_mission;
static uint8_t s_servo_ready;
static uint8_t s_drive_stopped;
static uint8_t s_pins_open_cmd;
static float s_servo_cur_deg;
static float s_servo_tgt_deg;
static uint32_t s_run_start_ms;

static void step_servo_ramp(void)
{
    const float dt = MISSION_TASK_MS * 0.001f;
    float max_step = MISSION_SERVO_SLEW_DPS * dt;
    float diff;

    if (!s_servo_ready || s_servo_cur_deg == s_servo_tgt_deg || s_mission.state == MS_FAULT) {
        return;
    }
    diff = s_servo_tgt_deg - s_servo_cur_deg;
    if (s_mission.state == MS_TURN_UNLOAD) {
        /* 整箱转出按距起点和终点较近的一侧限速。用 v² = 2aθ 倒推速度，
         * 每拍角位移为 v·dt ± a·dt²/2，末拍不足半个加速步时直接收至目标。 */
        const float cruise = MISSION_UNLOAD_SERVO_SLEW_DPS * dt;
        const float accel_step = cruise * MISSION_TASK_MS / MISSION_UNLOAD_SERVO_RAMP_MS;
        const float moved = fabsf(s_servo_cur_deg - MISSION_SERVO_CENTER_DEG);
        const float left = fabsf(diff);
        float step = sqrtf(2.0f * accel_step * fminf(moved, left));
        step += (moved < left ? 0.5f : -0.5f) * accel_step;
        max_step = fminf(cruise, fmaxf(step, 0.5f * accel_step));
    }
    if (diff > max_step) {
        s_servo_cur_deg += max_step;
    } else if (diff < -max_step) {
        s_servo_cur_deg -= max_step;
    } else {
        s_servo_cur_deg = s_servo_tgt_deg;
    }
    servo_set_angle(s_servo_cur_deg);
}

void app_mission_init(mission_mode_t mode)
{
    mission_ctrl_init(&s_mission, mode);
    s_pins_open_cmd = 0U;
    if (mode == MISSION_COMPETITION) { app_servo_test_init(); }
#if MISSION_LOG_ENABLE
    if (mode == MISSION_COMPETITION) { mission_log_init(); }
#endif
    g_mission_debug = (app_mission_debug_t){0};
    app_link_init();
    uart_init(MISSION_VISION_UART, MISSION_VISION_UART_BAUD,
              MISSION_VISION_UART_TX, MISSION_VISION_UART_RX);
    uart_rx_interrupt(MISSION_VISION_UART, 1U);
    if (mode == MISSION_RIGHT_DROP_TEST) {
        gpio_init(KEY_K1_PIN, GPI, GPIO_HIGH, GPI_PULL_UP);
    } else {
        line_ir8_init();
    }
    suction_init();
    stepper_init();
    s_run_start_ms = 0U;
    s_drive_stopped = 0U;
    s_servo_ready = 0U;  /* servo_init 会立即出 PWM，等回零升至安全高度才调用 */
}

static void apply(const mission_output_t *out)
{
    switch (out->drive) {
    case DRIVE_STOP:
        /* stop 会重置轮速滤波器，等待新帧期间只在停车沿执行一次。 */
        if (!s_drive_stopped) { chassis_ctrl_stop(); }
        break;
    case DRIVE_VELOCITY: chassis_ctrl_set_body_velocity(out->vx_mps, out->vy_mps, out->yaw_deg); break;
    case DRIVE_TURN_BY:  chassis_ctrl_rotate_by_deg(out->yaw_deg); break;
    case DRIVE_TURN_TO:  chassis_ctrl_rotate_to_deg(out->yaw_deg); break;
    case DRIVE_LINE:     app_line_track_apply(&out->line); break;
    case DRIVE_KEEP:     break;
    }
    if (out->drive != DRIVE_KEEP) {
        s_drive_stopped = (uint8_t)(out->drive == DRIVE_STOP);
    }
    if (out->set_servo) {
        if (!s_servo_ready) {
            s_servo_cur_deg = out->servo_deg;
            s_servo_tgt_deg = out->servo_deg;
            servo_init(out->servo_deg);
            s_servo_ready = 1U;
        } else {
            s_servo_tgt_deg = out->servo_deg;
        }
    }
    if (out->air != AIR_KEEP) {
        suction_set((uint8_t)(out->air == AIR_PUMP), (uint8_t)(out->air == AIR_RELEASE));
    }
    if (out->zero_stepper) { stepper_set_position(0); }
    if (out->step_delta_mm != 0.0f) {
        float steps = out->step_delta_mm * STEPPER_STEPS_PER_MM;
        int32_t delta = (int32_t)(steps + ((steps < 0.0f) ? -0.5f : 0.5f));
        if (!stepper_move(delta, out->step_speed_mmps * STEPPER_STEPS_PER_MM,
                          out->step_accel_mmps2 * STEPPER_STEPS_PER_MM)) {
            chassis_ctrl_stop();
            s_mission.state = MS_FAULT;
        }
    }
}

void app_mission_task(void)
{
    mission_input_t in = {0};
    app_link_block_offset_snapshot_t v = {0};
    chassis_pose_t pose = chassis_ctrl_get_pose();
    mission_output_t out;
    float vx, vy;
    const uint8_t competition = (uint8_t)(s_mission.mode == MISSION_COMPETITION);
    const uint8_t high_drop = (uint8_t)(competition || s_mission.mode == MISSION_RIGHT_DROP_TEST);
#if MISSION_LOG_ENABLE
    mission_log_tick_t sample;
#endif

    /* 退车结束前不扫描两键。完赛后保持抽销，按键只控制卸仓舵机。 */
    if (competition && s_mission.state == MS_DONE) {
        app_servo_test_task(app_link_get_ms());
        return;
    }
    if (s_mission.state == MS_TRACK || s_mission.state == MS_TRACK_TURN ||
        s_mission.state == MS_ADVANCE || s_mission.state == MS_STOW) {
        in.line.sensor_ok = line_ir8_read(&in.line.raw_state);
    }
    if (s_mission.state == MS_WAIT_KEY_UP || s_mission.state == MS_WAIT_START) {
        in.start_pressed = (uint8_t)(gpio_get_level(KEY_K1_PIN) == GPIO_LOW);
    }
    in.line.pose_x_m = pose.x_m;
    in.line.pose_y_m = pose.y_m;
    in.yaw_deg = pose.yaw_deg;
    in.pins_open_cmd = s_pins_open_cmd;
    in.line.chassis_arrived = chassis_ctrl_is_arrived();
    chassis_ctrl_get_odom_velocity_global_mps(&vx, &vy);
    in.stopped = (uint8_t)(vx * vx + vy * vy < MISSION_STOPPED_MPS * MISSION_STOPPED_MPS);
    in.busy = stepper_is_busy();
    in.home_hit = stepper_home_hit();
    /* 回零只能用驱动锁存的限位。停稳后在转臂、预降和整箱转出前再读 D4。 */
    if (!in.busy &&
        (s_mission.state == MS_UNLOAD_TOP || s_mission.state == MS_TURN_TRUCK ||
         (s_mission.state == MS_LIFT && s_mission.unloading) ||
         (high_drop &&
          (s_mission.state == MS_HOME_BACKOFF || s_mission.state == MS_READY ||
           s_mission.state == MS_AT_PICK || s_mission.state == MS_LIFT ||
           s_mission.state == MS_RETREAT || s_mission.state == MS_RELEASE ||
           (s_mission.state >= MS_BIN_PARK && s_mission.state <= MS_BIN_EXIT) ||
           s_mission.state == MS_TRACK_TURN || s_mission.state == MS_TURN_PICK ||
           s_mission.state == MS_CROSS_STOP || s_mission.state == MS_TURN_FIFTH ||
           s_mission.state == MS_LOWER_OBSERVE || s_mission.state == MS_SKIP ||
           s_mission.state == MS_STOW)))) {
        in.home_hit |= (uint8_t)(gpio_get_level(STEPPER_HOME_SWITCH_PIN) == GPIO_LOW);
    }
    in.down_mm = (float)stepper_get_position() / STEPPER_STEPS_PER_MM;
    in.servo_cmd_at_target = (uint8_t)(s_servo_ready && s_servo_cur_deg == s_servo_tgt_deg);

    app_link_get_block_offset_snapshot(&v);
    in.line.now_ms = app_link_get_ms();
    in.stamp_ms = v.stamp_ms;
    in.seq = v.seq;
    in.valid = v.valid;
    in.found = (uint8_t)((v.flags & APP_LINK_BLOCK_FOUND) != 0U);
    /* OpenART 初次丢失仍沿用旧坐标，零面积帧不能计入模式 14、15 的连续对中。 */
    if (high_drop && !v.area_div8) { in.found = 0U; }
    in.mm_valid = (uint8_t)((v.flags & APP_LINK_BLOCK_MM_VALID) != 0U);
    in.in_pick_roi = (uint8_t)((v.flags & APP_LINK_BLOCK_IN_PICK_ROI) != 0U);
    if (in.mm_valid) {
        in.ex_mm = MISSION_VISION_SIGN_EX * (v.ex_0p1 * 0.1f);
        in.ey_mm = MISSION_VISION_SIGN_EY * (v.ey_0p1 * 0.1f);
    }

    if (competition && s_mission.state != MS_DONE && s_mission.state != MS_FAULT) {
        /* 首次巡线测得底盘运动才起计，回零、首站预置不计入。 */
        if (!s_run_start_ms && s_mission.state == MS_TRACK && s_mission.track.started && !in.stopped) {
            s_run_start_ms = in.line.now_ms;
        }
        if (s_run_start_ms) { g_mission_debug.run_ms = in.line.now_ms - s_run_start_ms; }
    }
#if MISSION_LOG_ENABLE
    if (competition) {
        sample.before = s_mission.state;
        sample.had_seq = s_mission.have_seq;
        sample.last_seq = s_mission.last_seq;
        sample.yaw_deg = pose.yaw_deg;
        sample.servo_deg = s_servo_cur_deg;
        sample.vx = vx;
        sample.vy = vy;
        sample.conf = v.conf;
        sample.area_div8 = v.area_div8;
        if (s_mission.station == 1U && sample.before == MS_TRACK) {
            chassis_ctrl_get_wheel_feedback_snapshot(sample.wheel);
        }
    }
#endif
    out = mission_ctrl_step(&s_mission, &in);
    if (out.air == AIR_PUMP && !s_mission.unloading) {
        g_mission_debug.pick_ex_mm = in.ex_mm;
        g_mission_debug.pick_ey_mm = in.ey_mm;
    }
    apply(&out);
    if (out.open_pins) {
        s_pins_open_cmd = app_servo_test_open_step(in.line.now_ms);
    }
    if (competition && s_mission.state == MS_FAULT && in.busy) { stepper_stop(); }
    step_servo_ramp();
    if (s_servo_ready) { g_mission_debug.servo_cmd_deg = s_servo_cur_deg; }
    g_mission_debug.state = s_mission.state;
    g_mission_debug.station = s_mission.station;
    g_mission_debug.retry = s_mission.retry;
    g_mission_debug.skipped = s_mission.skipped;
    g_mission_debug.unverified = s_mission.unverified;
    g_mission_debug.fault = (uint8_t)(s_mission.state == MS_FAULT);
    g_mission_debug.vis_seq = v.seq;
    g_mission_debug.vis_found = (uint8_t)(in.valid && in.found &&
        in.line.now_ms - s_mission.last_frame_ms < MISSION_VISION_TIMEOUT_MS);
    g_mission_debug.vis_mm_valid = in.mm_valid;
    g_mission_debug.vis_in_pick_roi = in.in_pick_roi;
    g_mission_debug.vis_ex_mm = in.ex_mm;
    g_mission_debug.vis_ey_mm = in.ey_mm;
    g_mission_debug.down_mm = in.down_mm;
    g_mission_debug.line_fault = (uint8_t)s_mission.track.fault;
    g_mission_debug.cross_done = s_mission.track.cross_done;
    g_mission_debug.cross_missed = s_mission.track.cross_missed;
    g_mission_debug.drive_ms = s_mission.track.drive_ms;
#if MISSION_LOG_ENABLE
    if (competition) { mission_log_update(&s_mission, &in, &out, &sample, g_mission_debug.run_ms); }
#endif
}
