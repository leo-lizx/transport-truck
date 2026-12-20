#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "chassis_motion_profile.h"
#include "config/configChassis.h"
#include "config/configLine.h"
#include "line_follow.h"
#include "line_track.h"
#ifdef _MSC_VER
/* 既有底盘控制器用编译期常数选择位置积分、FISTA 步长。 */
#pragma warning(push)
#pragma warning(disable:4127)
#endif
#include "chassis_ctrl.c"
#include "chassis_mpc.c"
#ifdef _MSC_VER
#pragma warning(pop)
#endif

/* 保留量产轮控、模式分支及里程计，仅替代编码器、PWM、IMU 和地图。 */
static float wheel_input[CHASSIS_WHEEL_COUNT];
static float motor_pwm[CHASSIS_WHEEL_COUNT];
static float imu_yaw;
void chassis_imu_init(void) { imu_yaw = 0.0f; }
void chassis_imu_update_5ms(uint8 zupt) { (void)zupt; }
float chassis_imu_get_yaw_deg(void) { return imu_yaw; }
float chassis_imu_get_yaw_rate_dps(void) { return 0.0f; }
void chassis_imu_set_yaw_deg(float yaw) { imu_yaw = yaw; }
void chassis_imu_kf_correct_angle(float angle, float noise) { (void)angle; (void)noise; }
void chassis_zone_apply_soft_limit_guard(chassis_body_speed_cmd_t *cmd) { (void)cmd; }
void chassis_encoder_init(chassis_encoder_t *enc) { wheel_input[enc - s_enc] = 0.0f; }
void chassis_encoder_update(chassis_encoder_t *enc, float dt) { (void)enc; (void)dt; }
float chassis_encoder_get_speed(const chassis_encoder_t *enc) { return wheel_input[enc - s_enc]; }
void chassis_motor_init(chassis_motor_t *m) { motor_pwm[m - s_mot] = 0.0f; }
void chassis_motor_stop(chassis_motor_t *m) { motor_pwm[m - s_mot] = 0.0f; }
void chassis_motor_set_pwm(chassis_motor_t *m, float pwm) { motor_pwm[m - s_mot] = pwm * m->dir_sign; }

/* ---------------- 断言工具 ---------------- */
static unsigned s_assertions;
static unsigned s_failures;
static unsigned s_cases;
static const char *s_case_name;

#define CHECK(cond)                                                            \
    do {                                                                       \
        ++s_assertions;                                                        \
        if (!(cond)) {                                                         \
            ++s_failures;                                                      \
            printf("FAIL [%s] line %d: %s\n", s_case_name, __LINE__, #cond);   \
        }                                                                      \
    } while (0)
#define CHECK_NEAR(a, b, tol) CHECK(fabsf((float)(a) - (float)(b)) <= (float)(tol))

static void begin_case(const char *name)
{
    ++s_cases;
    s_case_name = name;
}

static uint8_t raw_black(uint8_t mask_x1_bit0)
{
    uint8_t raw = 0xFFU;
    uint8_t i;
    for (i = 0U; i < 8U; ++i) {
        if ((mask_x1_bit0 >> i) & 1U) {
            raw &= (uint8_t)~(1U << (7U - i));
        }
    }
    return raw;
}

#define RAW_CENTER   raw_black(0x18U)
#define RAW_X1       raw_black(0x01U)
#define RAW_CROSS    raw_black(0xFFU)

/* 图纸真值独立于量产配置，横线按每个探头的 X/Y 判定。 */
static const float s_cross_y[] = {0.435f, 0.905f, 1.375f, 1.845f, 2.315f};
static const float s_cross_x[] = {0.1675f, -0.1675f, 0.1675f, -0.1675f, 0.0f};

static lf_input_t s_in;
static lf_output_t s_out;

/* 与任务测试一样只替代板级依赖。涵盖真实 5 ms 适配层，检查先写位姿再下发速度。 */
#define chassis_ctrl_get_pose mock_get_pose
#define chassis_ctrl_is_arrived mock_is_arrived
#define chassis_ctrl_hold_yaw mock_hold_yaw
#define chassis_ctrl_set_pose mock_set_pose
#define chassis_ctrl_set_body_velocity mock_body_velocity
#define chassis_ctrl_move_to_m_direct_yaw mock_move_direct_yaw
#define chassis_ctrl_stop mock_stop
static chassis_pose_t chassis_ctrl_get_pose(void)
{
    chassis_pose_t pose = {s_in.pose_x_m, s_in.pose_y_m, 0.5f};
    return pose;
}
static uint8_t chassis_ctrl_is_arrived(void) { return s_in.chassis_arrived; }
static void chassis_ctrl_hold_yaw(float yaw)
{
    CHECK(yaw == 0.0f);
    s_out.type = LF_CMD_HOLD_YAW;
}
static void chassis_ctrl_set_pose(float x, float y, float yaw)
{
    CHECK(s_out.type == LF_CMD_NONE && !s_out.set_pose && yaw == 0.5f);
    s_out.set_pose = 1U;
    s_out.pose_x_m = x;
    s_out.pose_y_m = y;
}
static void chassis_ctrl_set_body_velocity(float vx, float vy, float yaw)
{
    CHECK(s_out.type == LF_CMD_NONE && yaw == 0.0f);
    s_out.type = LF_CMD_VELOCITY;
    s_out.vx_mps = vx;
    s_out.vy_mps = vy;
}
static void chassis_ctrl_move_to_m_direct_yaw(float x, float y, float yaw)
{
    CHECK(s_out.type == LF_CMD_NONE && yaw == 0.0f);
    s_out.type = LF_CMD_MOVE_TO;
    s_out.target_x_m = x;
    s_out.target_y_m = y;
}
static void chassis_ctrl_stop(void) { s_out.type = LF_CMD_STOP; }

#include "app_line_track.c"
#undef chassis_ctrl_get_pose
#undef chassis_ctrl_is_arrived
#undef chassis_ctrl_hold_yaw
#undef chassis_ctrl_set_pose
#undef chassis_ctrl_set_body_velocity
#undef chassis_ctrl_move_to_m_direct_yaw
#undef chassis_ctrl_stop

void line_ir8_init(void) {}
uint8_t line_ir8_read(uint8_t *raw)
{
    if (s_in.sensor_ok) { *raw = s_in.raw_state; }
    return s_in.sensor_ok;
}

static void sim_reset(void)
{
    app_line_track_init();
    s_in = (lf_input_t){0};
    s_in.sensor_ok = 1U;
    s_in.raw_state = RAW_CENTER;
}

static lf_output_t tick(void)
{
    s_out = (lf_output_t){0};
    app_line_track_task(s_in.now_ms);
    s_in.now_ms += 5U;
    return s_out;
}

static void sim_start(void)
{
    sim_reset();
    while (s_lt.state == LT_STATE_WARMUP) {
        lf_output_t out = tick();
        if (out.set_pose) {
            s_in.pose_x_m = out.pose_x_m;
            s_in.pose_y_m = out.pose_y_m;
        }
    }
}

static void test_warmup(void)
{
    lf_output_t out;
    unsigned n;
    float start_bar_y = LINE_TRACK_START_BAR_AT_BLUE ? 0.0f : 0.166f;

    begin_case("warmup_and_blue_start");
    sim_reset();
    s_in.raw_state = raw_black(0x0CU);
    out = tick();
    CHECK(out.type == LF_CMD_HOLD_YAW);
    for (n = 1U; n < LINE_TRACK_WARMUP_MS / 5U; ++n) {
        out = tick();
        CHECK(out.type == LF_CMD_NONE && !out.set_pose);
    }
    out = tick();
    CHECK(s_lt.state == LT_STATE_RUN && s_lt.station == 1U);
    CHECK(out.type == LF_CMD_VELOCITY && out.set_pose);
    CHECK_NEAR(out.pose_x_m, line_path_x(start_bar_y) - 0.0115f, 1e-6f);
    CHECK_NEAR(out.pose_y_m, start_bar_y - 0.166f, 1e-6f);
    CHECK(out.vy_mps > 0.0f && out.vy_mps <= LINE_TRACK_ACCEL_MPS2 * 0.0051f);

    begin_case("warmup_no_line");
    sim_reset();
    s_in.raw_state = 0xFFU;
    while (s_lt.state == LT_STATE_WARMUP) { out = tick(); }
    CHECK(s_lt.state == LT_STATE_FAULT && s_lt.fault == LT_FAULT_NO_LINE);
    CHECK(out.type == LF_CMD_STOP && tick().type == LF_CMD_NONE);

    begin_case("warmup_wide_line_allowed");
    sim_reset();
    s_in.raw_state = raw_black(0x3CU); /* 4 路压黑：起步允许，运行期才屏蔽横线前沿。 */
    while (s_lt.state == LT_STATE_WARMUP) { out = tick(); }
    CHECK(s_lt.state == LT_STATE_RUN && s_lt.station == 1U && out.type == LF_CMD_VELOCITY);
}

static void test_lateral(void)
{
    lf_output_t out;
    float slope;
    float target;
    float y = 0.29f;
    float x;
    unsigned n;

    begin_case("filtered_ir_blends_after_eight_mm");
    sim_start();
    s_lt.station = 5U;
    s_in.pose_y_m = 2.180f - LINE_BAR_AHEAD_M;
    for (n = 0U; n < 20U; ++n) { out = tick(); }
    CHECK_NEAR(out.vx_mps, 0.0f, 1e-6f);
    s_in.raw_state = RAW_X1;
    out = tick();
    CHECK(out.vx_mps > 0.0f);
    CHECK_NEAR(s_lt.offset_filt_mm, 40.25f * LINE_OFFSET_LPF_ALPHA, 1e-6f);
    CHECK(s_lt.ir_weight > 0.0f && s_lt.ir_weight < 0.3f);
    CHECK_NEAR(out.vx_mps, LINE_TRACK_KP_PER_S * s_lt.offset_filt_mm * s_lt.ir_weight * 0.001f, 1e-6f);

    begin_case("launch_straight_pure_inertial_no_ir_jitter");
    sim_start();
    s_in.pose_x_m = 0.0f;
    s_in.pose_y_m = 0.060f - LINE_BAR_AHEAD_M;
    for (n = 0U; n < 40U; ++n) {
        const uint8_t noise[4] = {RAW_X1, raw_black(0x80U), 0xFFU, raw_black(0x3CU)};
        s_in.raw_state = noise[n % 4U];
        out = tick();
        CHECK(out.type == LF_CMD_VELOCITY && s_lt.fault == LT_FAULT_NONE);
        CHECK_NEAR(out.vx_mps, 0.0f, 1e-6f);
        CHECK_NEAR(s_lt.lost_dist_m, 0.0f, 1e-6f);
    }
    CHECK(out.vy_mps > 0.25f);
    s_in.pose_x_m = -0.015f;
    s_in.raw_state = 0xFFU;
    out = tick();
    CHECK_NEAR(out.vx_mps, LINE_TRACK_KP_PER_S * 0.015f, 1e-6f);
    CHECK_NEAR(s_lt.lost_dist_m, 0.0f, 1e-6f);
    s_in.pose_x_m = 0.0f;
    s_in.pose_y_m = LINE_PATH_Y_BEGIN_M - LINE_BAR_AHEAD_M;
    s_in.raw_state = RAW_X1;
    out = tick();
    CHECK(out.vx_mps > 0.0f);

    begin_case("analytic_derivative_and_edge_feedback");
    sim_start();
    s_lt.vy_mps = 0.0f; /* 让提速档也在同一 y 验证解析导数。 */
    s_in.pose_y_m = y - LINE_BAR_AHEAD_M;
    tick();
    slope = s_lt.slope;
    target = s_lt.target_offset_mm;
    /* 首弯前半段斜线在黑线左侧，目标偏差为负，后半段对称。 */
    CHECK(target <= 0.0f && fabsf(target) <= LINE_TRACK_INNER_CUT_MM);
    s_in.pose_y_m -= 0.001f;
    tick();
    x = line_path_x(y - 0.001f) - s_lt.target_offset_mm * 0.001f;
    s_in.pose_y_m += 0.002f;
    tick();
    CHECK_NEAR((line_path_x(y + 0.001f) - s_lt.target_offset_mm * 0.001f - x) / 0.002f,
               slope, 0.001f);
    /* 小误差下只用模型，刻意让里程计比规划位置少 4 mm。 */
    s_in.pose_y_m = y - LINE_BAR_AHEAD_M;
    s_in.pose_x_m = line_path_x(y) - target * 0.001f - 0.004f;
    for (n = 0U; n < 120U; ++n) { out = tick(); }
    CHECK_NEAR(s_lt.ir_weight, 0.0f, 1e-6f);
    CHECK_NEAR(out.vx_mps - LINE_TRACK_VX_FF_GAIN * s_lt.slope * s_lt.profile_vy_mps,
               LINE_TRACK_KP_PER_S * 0.004f, 1e-4f);

    begin_case("white_after_center_slows_and_recovers");
    s_in.raw_state = 0xFFU;
    s_in.pose_x_m = line_path_x(y) - target * 0.001f;
    for (n = 0U; n < 60U; ++n) { out = tick(); }
    CHECK_NEAR(out.vy_mps, LINE_TRACK_RECOVER_VY_MPS, 1e-5f);
    CHECK(out.vx_mps > 0.0f);
    s_in.raw_state = RAW_CENTER;
    out = tick();
    CHECK_NEAR(out.vy_mps, LINE_TRACK_RECOVER_VY_MPS + LINE_TRACK_ACCEL_MPS2 * 0.005f, 1e-5f);
    CHECK_NEAR(out.vx_mps, LINE_TRACK_VX_FF_GAIN * s_lt.slope * out.vy_mps, 1e-4f);
}

/* 三档均与模式 10 对照首弯输入。保留纵线偏差滤波，但重载偏离时必须
 * 比模式 10 更早收纵速，且不应因此撤掉横向指令。 */
static void test_mode10_reference(void)
{
    line_follow_t ref;
    lf_input_t in = {0};
    unsigned n;

    begin_case("mode10_first_bend_replay");
    sim_start();
    line_follow_init(&ref);
    in.sensor_ok = 1U;
    in.raw_state = RAW_CENTER;
    line_follow_step(&ref, &in);
    in.now_ms = LINE_WARMUP_MS - 5U;
    line_follow_step(&ref, &in);
    in.now_ms += 5U;
    line_follow_step(&ref, &in);
    for (n = 1U; n <= 270U; ++n) {
        float y = 0.155f + (float)n * 0.001f;
        lf_output_t expected, out;
        float last_vy = s_lt.vy_mps;
        s_in.pose_y_m = y - LINE_BAR_AHEAD_M;
        s_in.pose_x_m = line_path_x(y);
        s_in.raw_state = RAW_CENTER;
        if (n >= 50U && n < 70U) {
            s_in.raw_state = RAW_X1;
        } else if (n >= 70U && n < 140U) {
            s_in.raw_state = 0xFFU;
            s_in.pose_x_m -= 0.080f;
        } else if (n >= 140U && n < 160U) {
            s_in.raw_state = raw_black(0x30U);
        }
        in.now_ms += 5U;
        in.pose_x_m = s_in.pose_x_m;
        in.pose_y_m = s_in.pose_y_m;
        in.raw_state = s_in.raw_state;
        expected = line_follow_step(&ref, &in);
        out = tick();
        CHECK(out.type == LF_CMD_VELOCITY && expected.type == LF_CMD_VELOCITY);
        CHECK_NEAR(s_lt.offset_filt_mm, ref.offset_filt_mm, 1e-6f);
        CHECK(out.vy_mps > 0.0f &&
              out.vy_mps <= fminf(LINE_TRACK_V_CRUISE_MPS, LINE_TRACK_BEND1_CRUISE_MPS) + 1e-5f);
        if (n >= 70U && n < 140U) {
            CHECK(out.vy_mps < expected.vy_mps);
            CHECK_NEAR(out.vy_mps, fmaxf(LINE_TRACK_RECOVER_VY_MPS,
                                        last_vy - LINE_TRACK_RECOVER_DECEL_MPS2 * 0.005f), 1e-5f);
            CHECK(out.vx_mps - out.vy_mps > 0.15f);
        }
        if (n == 140U) { CHECK(out.vy_mps <= LINE_TRACK_RECOVER_VY_MPS + LINE_TRACK_ACCEL_MPS2 * 0.0051f); }
    }
}

static void test_lateral_priority(void)
{
    unsigned n;
    lf_output_t out;
    float y = 0.3287f;

    begin_case("loaded_corner_reversal_and_vx_priority");
    sim_start();
    s_in.pose_y_m = y - LINE_BAR_AHEAD_M;
    for (n = 0; n < 100U; ++n) { tick(); }
    s_in.pose_x_m = 0.025f;
    s_in.raw_state = 0xFFU;
    for (n = 0; n < 16U; ++n) { out = tick(); }
    CHECK_NEAR(out.vy_mps, LINE_TRACK_RECOVER_VY_MPS, 1e-5f);
    CHECK(out.vx_mps > 0.60f && out.vy_mps - out.vx_mps < -0.49f);
    CHECK_NEAR(out.vx_mps, fminf(LINE_TRACK_VX_MAX_MPS,
        fminf(sqrtf(LINE_TRACK_V_TOTAL_MAX_MPS * LINE_TRACK_V_TOTAL_MAX_MPS -
                    LINE_TRACK_RECOVER_VY_MPS * LINE_TRACK_RECOVER_VY_MPS),
              LINE_TRACK_VX_FF_GAIN * s_lt.slope * s_lt.profile_vy_mps + LINE_TRACK_KP_PER_S *
              (line_path_x(y) - s_lt.target_offset_mm * 0.001f - s_in.pose_x_m))), 1e-5f);
    s_in.raw_state = raw_black(0x80U); /* 从右端滑出后才按负侧融合。 */
    tick();
    s_in.raw_state = 0xFFU;
    s_in.pose_x_m = 0.55f;
    out = tick();
    CHECK(out.vx_mps < -0.70f && out.vy_mps <= LINE_TRACK_RECOVER_VY_MPS + 1e-5f);
    CHECK(hypotf(out.vx_mps, out.vy_mps) <= LINE_TRACK_V_TOTAL_MAX_MPS + 1e-5f);

    begin_case("outer_ir_smooth_slowdown_and_tiny_departure_x");
    sim_start();
    s_in.pose_y_m = 0.155f - LINE_BAR_AHEAD_M;
    s_lt.departure_x_m = 1e-9f;
    s_in.pose_y_m += 0.045f;
    for (n = 0; n < 100U; ++n) { tick(); }
    CHECK(isfinite(s_lt.slope) && fabsf(s_lt.slope) < 1.2f);
    CHECK(fabsf(s_lt.target_offset_mm) <= LINE_TRACK_INNER_CUT_MM + 1e-5f);
    s_in.raw_state = RAW_X1;
    for (n = 0; n < 80U; ++n) { out = tick(); }
    CHECK(out.vx_mps > out.vy_mps && out.vy_mps >= LINE_TRACK_ON_LINE_VY_MPS - 1e-5f);
    CHECK(out.vy_mps < s_lt.profile_vy_mps);

    begin_case("inner_cut_exact_peak_and_overshoot");
    sim_start();
    s_lt.station = 2U;
    s_lt.departure_x_m = line_path_x(0.510f);
    /* u(1-u²) 的极值点，直接在指定位置采样，避免 20 ms 里程计跳过峰值。 */
    y = 0.905f - 0.470f * acosf(1.0f / sqrtf(3.0f)) / 3.14159265f;
    s_in.pose_y_m = y - LINE_BAR_AHEAD_M;
    for (n = 0; n < 120U; ++n) { tick(); }
    CHECK_NEAR(s_lt.target_offset_mm, -LINE_TRACK_INNER_CUT_MM, 0.001f);
    s_in.pose_x_m = line_path_x(y) - s_lt.target_offset_mm * 0.001f - 0.060f;
    s_in.raw_state = 0xFFU;
    for (n = 0; n < 32U; ++n) { out = tick(); }
    CHECK(s_lt.slope < 0.0f && out.vx_mps > 0.0f && out.vy_mps <= LINE_TRACK_RECOVER_VY_MPS + 1e-5f);

    begin_case("centered_velocity_limit_with_compensated_feedforward");
    sim_start();
    s_lt.station = 2U;
    s_lt.departure_x_m = line_path_x(0.510f);
    s_in.pose_y_m = 0.670f - LINE_BAR_AHEAD_M;
    for (n = 0; n < 160U; ++n) {
        float prev_vx = s_lt.vx_mps, prev_vy = s_lt.vy_mps;
        out = tick();
        if (n >= 120U) {
            CHECK_NEAR(out.vx_mps, prev_vx, 1e-5f);
            CHECK_NEAR(out.vy_mps, prev_vy, 1e-5f);
        }
    }
    CHECK_NEAR(fmaxf(out.vy_mps / LINE_TRACK_V_CRUISE_MPS,
                     hypotf(out.vx_mps, out.vy_mps) / LINE_TRACK_V_TOTAL_MAX_MPS), 1.0f, 0.001f);
}

/* 实车第一弯，全白前最后一次压 X1，里程计横移偏大。对称覆盖 X8。 */
static void test_slip_recovery(void)
{
    int side;
    begin_case("slip_lost_edge_overrides_odometry");
    for (side = 1; side >= -1; side -= 2) {
        unsigned n;
        lf_output_t out;
        float y = (side > 0) ? 0.3027f : 2.180f;
        sim_start();
        if (side < 0) { s_lt.station = 5U; }
        s_in.pose_y_m = y - LINE_BAR_AHEAD_M;
        s_in.pose_x_m = (side > 0) ? 0.0797f : -0.020f;
        for (n = 0; n < 60U; ++n) { tick(); }
        s_in.raw_state = (side > 0) ? RAW_X1 : raw_black(0x80U);
        tick();
        CHECK_NEAR(s_lt.offset_mm, side * 40.25f, 0.001f);
        s_in.raw_state = 0xFFU;
        for (n = 0; n < 30U; ++n) {
            float last_vy = s_lt.vy_mps;
            out = tick();
            CHECK(s_lt.meas.lost && out.type == LF_CMD_VELOCITY);
            CHECK_NEAR(out.vy_mps, fmaxf(0.08f, last_vy - 0.040f), 1e-5f);
            CHECK(side * out.vx_mps >= 0.315f - 1e-5f);
        }
        CHECK_NEAR(out.vy_mps, 0.08f, 1e-5f);
        if (side < 0) {
            CHECK_NEAR(out.vx_mps, -0.315f, 1e-5f);
            s_in.pose_x_m = 0.070f;
            CHECK_NEAR(tick().vx_mps, -0.490f, 1e-5f);
        }
        s_in.sensor_ok = 0U;
        s_in.pose_x_m = line_path_x(y) - 0.001f * s_lt.target_offset_mm;
        out = tick();
        CHECK(!s_lt.meas.lost && out.vy_mps > 0.08f);
        s_in.sensor_ok = 1U;
        s_in.raw_state = RAW_CENTER;
        tick();
        CHECK(s_lt.meas.valid && s_lt.lost_dist_m == 0.0f);
    }
}

/* 固定同一位置和限速历史，只改变滤波后的偏差。 */
static lf_output_t sample_offset(float offset_mm)
{
    sim_start();
    s_lt.station = 2U;
    s_in.pose_y_m = 0.670f - LINE_BAR_AHEAD_M;
    s_lt.vy_mps = 0.12f;
    s_lt.profile_vy_mps = 0.48f;
    s_lt.offset_filt_mm = offset_mm / (1.0f - LINE_OFFSET_LPF_ALPHA);
    return tick();
}

static void test_smooth_tracking(void)
{
    lf_output_t a, b, c;
    float max_step = 0.0f;
    float edge_mm = 2.5f * LINE_SENSOR_PITCH_MM;
    float cruise;
    unsigned n;

    begin_case("ir_weight_by_tracking_error");
    sample_offset(8.0f);
    CHECK_NEAR(g_line_track_debug.ir_weight, 0.0f, 1e-5f);
    sample_offset(-15.0f);
    CHECK_NEAR(g_line_track_debug.ir_weight, 0.30f, 1e-5f);
    sample_offset(25.0f);
    CHECK_NEAR(g_line_track_debug.ir_weight, 1.0f, 1e-5f);

    begin_case("center_before_cross_without_early_anchor");
    sim_start();
    s_lt.station = 5U;
    for (n = 0U; n <= 2U; ++n) {
        /* 末段是直线，保持横向误差为零，单独检查距横线 120/90/60 mm 时的权重。 */
        s_in.pose_y_m = s_cross_y[4] - LINE_BAR_AHEAD_M - 0.120f + n * 0.030f;
        a = tick();
        CHECK(a.type == LF_CMD_VELOCITY && !a.set_pose);
        CHECK_NEAR(g_line_track_debug.ir_weight, 0.5f * n, 1e-5f);
    }

    begin_case("continuous_feedforward_across_zero_and_outer_deadband");
    a = sample_offset(-LINE_DEADBAND_MM - 0.001f);
    b = sample_offset(0.0f);
    c = sample_offset(LINE_DEADBAND_MM + 0.001f);
    CHECK(s_lt.profile_vy_mps > 2.0f * b.vy_mps);
    CHECK_NEAR(a.vx_mps, b.vx_mps, 0.0001f);
    CHECK_NEAR(c.vx_mps, b.vx_mps, 0.0001f);
    CHECK_NEAR(a.vy_mps, c.vy_mps, 1e-6f);
    CHECK_NEAR(b.vx_mps, LINE_TRACK_VX_FF_GAIN * s_lt.slope * b.vy_mps, 1e-5f);
    printf("  [smoothing] zero crossing delta vx=%.6f m/s\n", fabsf(a.vx_mps - c.vx_mps));
    a = sample_offset(edge_mm - 0.001f);
    b = sample_offset(edge_mm + 0.001f);
    CHECK_NEAR(a.vx_mps, b.vx_mps, 0.0001f);

    begin_case("valid_line_no_sawtooth_and_ramped_recovery");
    sim_start();
    s_lt.station = 5U;
    s_in.pose_y_m = 2.160f - LINE_BAR_AHEAD_M;
    for (n = 0; n < 80U; ++n) { a = tick(); }
    cruise = a.vy_mps;
    CHECK(cruise >= LINE_SEEK_SPEED_MPS + 0.10f);
    for (n = 0; n < 240U; ++n) {
        s_in.raw_state = (n / 12U) % 2U ? raw_black(0x06U) : RAW_CENTER;
        b = tick();
        CHECK_NEAR(b.vy_mps, cruise, 1e-5f);
    }
    for (n = 0; n < 360U; ++n) {
        s_in.raw_state = (n / 60U) % 2U ? RAW_CENTER : RAW_X1;
        b = tick();
        max_step = fmaxf(max_step, fabsf(b.vy_mps - a.vy_mps));
        CHECK(b.vy_mps >= 0.20f - 1e-5f);
        CHECK(b.vy_mps - a.vy_mps <= LINE_TRACK_ACCEL_MPS2 * 0.005f + 1e-5f);
        CHECK(a.vy_mps - b.vy_mps <= LINE_TRACK_DECEL_MPS2 * 0.005f + 1e-5f);
        if (n % 120U == 59U) { CHECK_NEAR(b.vy_mps, 0.20f, 0.001f); }
        a = b;
    }
    printf("  [smoothing] max valid vy step=%.4f m/s per 5 ms\n", max_step);
}

static void test_cross(void)
{
    lf_output_t out;
    float detect = s_cross_y[0] - LINE_BAR_AHEAD_M;

    begin_case("outside_window_and_nonconsecutive_ignored");
    sim_start();
    s_in.pose_y_m = detect - 0.091f;
    s_in.raw_state = RAW_CROSS;
    tick();
    out = tick();
    CHECK(!out.set_pose && s_lt.cross_done == 0U);
    s_in.pose_y_m = detect - 0.02f;
    tick();
    s_in.sensor_ok = 0U;
    tick();
    s_in.sensor_ok = 1U;
    CHECK(!tick().set_pose);
    s_in.now_ms += 5U;
    CHECK(!tick().set_pose);
    s_in.raw_state = raw_black(0x7FU);
    tick();
    CHECK(s_lt.cross_done == 0U && s_lt.state == LT_STATE_SEEK);

    begin_case("late_cross_with_five_black_edge_and_filtered_x");
    s_in.pose_y_m = detect + 0.025f;
    s_in.pose_x_m = 0.130f;
    s_in.raw_state = raw_black(0x30U);
    out = tick();
    CHECK(s_lt.meas.valid && out.vx_mps < LINE_TRACK_VX_FF_GAIN * s_lt.slope * s_lt.profile_vy_mps);
    CHECK_NEAR(s_lt.offset_filt_mm, -11.5f * LINE_OFFSET_LPF_ALPHA, 1e-5f);
    s_in.raw_state = raw_black(0xF8U);
    tick();
    CHECK(!s_lt.meas.valid && !s_lt.meas.cross && s_lt.meas.black_count == 5U);
    CHECK_NEAR(s_lt.offset_mm, -11.5f, 1e-5f);
    CHECK_NEAR(s_lt.offset_filt_mm, -11.5f * LINE_OFFSET_LPF_ALPHA, 1e-5f);
    s_in.raw_state = RAW_CROSS;
    out = tick();
    CHECK(!out.set_pose && out.type == LF_CMD_VELOCITY);
    out = tick();
    CHECK(out.set_pose && out.type == LF_CMD_VELOCITY && out.vy_mps > 0.0f);
    CHECK_NEAR(out.pose_y_m, detect, 1e-6f);
    CHECK_NEAR(out.pose_x_m, 0.1675f + 0.0115f * LINE_OFFSET_LPF_ALPHA, 1e-6f);
    CHECK(s_lt.cross_done == 1U && s_lt.state == LT_STATE_ADVANCE);
    s_in.pose_y_m = out.pose_y_m;
    s_in.pose_x_m = out.pose_x_m;
    CHECK(!tick().set_pose && s_lt.cross_done == 1U);
    CHECK(!s_lt.have_valid && s_lt.ir_weight == 0.0f);
    s_in.raw_state = raw_black(0x3EU);
    tick();
    CHECK(!s_lt.have_valid && s_lt.ir_weight == 0.0f);
    /* 横线退出后里程计与纵线读数相反，首个正常质心应直接接管。 */
    s_in.pose_y_m = detect + 0.032f;
    s_in.pose_x_m = line_path_x(s_cross_y[0] + 0.032f) + 0.012f;
    s_in.raw_state = raw_black(0x0CU);
    out = tick();
    CHECK(out.type == LF_CMD_VELOCITY && out.vy_mps > 0.0f && !out.set_pose);
    CHECK(s_lt.ir_weight == 1.0f && s_lt.have_valid);
    CHECK_NEAR(s_lt.offset_filt_mm, 11.5f, 1e-5f);
    CHECK_NEAR(out.vx_mps - s_lt.slope * out.vy_mps * LINE_TRACK_VX_FF_GAIN,
               LINE_TRACK_CENTER_KP_PER_S * 0.0115f, 1e-5f);
    s_in.pose_y_m = detect + LINE_TRACK_PICK_ADVANCE_M;
    out = tick();
    CHECK(out.type == LF_CMD_MOVE_TO && !out.set_pose);
    CHECK_NEAR(out.target_y_m, detect + LINE_TRACK_PICK_ADVANCE_M, 1e-6f);
    s_in.chassis_arrived = 1U;
    tick();
    CHECK(s_lt.state == LT_STATE_DWELL);
    s_in.now_ms += LINE_TRACK_DWELL_MS - 10U;
    CHECK(tick().type == LF_CMD_NONE);
    CHECK(tick().type == LF_CMD_VELOCITY && s_lt.station == 2U);
    CHECK(!tick().set_pose && s_lt.cross_done == 1U);

    begin_case("lost_after_expected_cross_still_protected");
    sim_start();
    s_in.pose_y_m = detect - 0.031f;
    tick();
    s_in.raw_state = 0xFFU;
    s_in.pose_y_m = detect + 0.044f;
    CHECK(tick().type == LF_CMD_VELOCITY && s_lt.state == LT_STATE_SEEK);
    s_in.pose_y_m += 0.006f;
    CHECK(tick().type == LF_CMD_STOP && s_lt.fault == LT_FAULT_LOST);
    CHECK(s_lt.cross_done == 0U && s_lt.cross_missed == 0U);

    begin_case("white_after_fifth_anchor_still_protected");
    sim_start();
    s_lt.station = 5U;
    s_in.raw_state = RAW_CROSS;
    s_in.pose_y_m = s_cross_y[4] - LINE_BAR_AHEAD_M - 0.020f;
    CHECK(!tick().set_pose);
    out = tick();
    CHECK(out.set_pose && s_lt.state == LT_STATE_ADVANCE);
    s_in.raw_state = 0xFFU;
    s_in.pose_y_m = out.pose_y_m + 0.079f;
    CHECK(tick().type == LF_CMD_VELOCITY && s_lt.fault == LT_FAULT_NONE);
    s_in.pose_y_m += 0.002f;
    CHECK(tick().type == LF_CMD_STOP && s_lt.fault == LT_FAULT_LOST);

    begin_case("past_window_no_false_pose");
    sim_start();
    s_in.pose_y_m = detect + 0.091f;
    out = tick();
    CHECK(!out.set_pose && out.type == LF_CMD_MOVE_TO && s_lt.cross_missed == 1U);
    CHECK_NEAR(out.target_y_m, detect + LINE_TRACK_PICK_ADVANCE_M, 1e-6f);
    s_in.now_ms += LINE_STOP_SETTLE_TIMEOUT_MS;
    CHECK(tick().type == LF_CMD_STOP && s_lt.fault == LT_FAULT_TIMEOUT);
}

static void test_faults(void)
{
    lf_output_t out = {LF_CMD_NONE};
    unsigned n;

    begin_case("lost_distance_limit");
    sim_start();
    s_in.pose_y_m = LINE_PATH_Y_BEGIN_M - LINE_BAR_AHEAD_M;
    tick();
    s_in.raw_state = 0xFFU;
    s_in.pose_y_m += 0.079f;
    CHECK(tick().type == LF_CMD_VELOCITY);
    s_in.pose_y_m += 0.002f;
    CHECK(tick().type == LF_CMD_STOP && s_lt.fault == LT_FAULT_LOST);

    begin_case("iic_fault");
    sim_start();
    s_in.sensor_ok = 0U;
    for (n = 0U; n < (LINE_IIC_FAIL_MAX - 1U); ++n) {
        CHECK(tick().type == LF_CMD_VELOCITY);
    }
    CHECK(tick().type == LF_CMD_STOP && s_lt.fault == LT_FAULT_IIC);

    begin_case("elapsed_includes_fault_tick_and_freezes");
    sim_start();
    CHECK(g_line_track_debug.total_ms == 0U);
    s_in.now_ms += 12U;
    tick();
    CHECK(g_line_track_debug.total_ms == 17U);
    s_in.sensor_ok = 0U;
    for (n = 0U; n < LINE_IIC_FAIL_MAX; ++n) { out = tick(); }
    CHECK(out.type == LF_CMD_STOP && s_lt.fault == LT_FAULT_IIC);
    CHECK(g_line_track_debug.total_ms == 17U + 5U * LINE_IIC_FAIL_MAX);
    CHECK(s_lt.drive_ms == s_lt.total_ms && s_lt.segment_ms == s_lt.total_ms);
    s_in.now_ms += 500U;
    tick();
    CHECK(g_line_track_debug.total_ms == 17U + 5U * LINE_IIC_FAIL_MAX);

    begin_case("segment_timeout");
    sim_start();
    while (s_lt.state == LT_STATE_RUN) { out = tick(); }
    CHECK(s_lt.state == LT_STATE_FAULT && s_lt.fault == LT_FAULT_TIMEOUT);
    CHECK(out.type == LF_CMD_STOP);
}

/* 不用固件的横线表或模型反推读数，以图纸端点独立生成 20 mm 黑线。 */
static float field_x(float y)
{
    if (y <= 0.155f || y >= 2.150f) { return 0.0f; }
    if (y < 0.435f) {
        return 0.08375f * (1.0f - cosf(3.14159265f * (y - 0.155f) / 0.280f));
    }
    if (y > 1.845f) {
        return -0.08375f * (1.0f + cosf(3.14159265f * (y - 1.845f) / 0.305f));
    }
    return 0.1675f * cosf(3.14159265f * (y - 0.435f) / 0.470f);
}

static uint8_t sim_sensor(float x, float y, int omit)
{
    float line = field_x(y);
    uint8_t mask = 0U;
    int i;
    for (i = 0; i < 8; ++i) {
        float probe = x + (3.5f - (float)i) * 0.0115f;
        int j;
        if (fabsf(probe - line) <= 0.010f) { mask |= (uint8_t)(1U << i); }
        for (j = 0; j < 5; ++j) {
            if (j != omit && fabsf(y - s_cross_y[j]) <= 0.010f &&
                fabsf(probe - s_cross_x[j]) <= 0.060f) {
                mask |= (uint8_t)(1U << i);
            }
        }
    }
    return raw_black(mask);
}

/* 固定同一拍目标与反馈，直接测试量产轮控的模式门控，隔离导航上层。 */
static float wheel_pwm(ctrl_mode_t mode, float target, float feedback)
{
    chassis_body_speed_cmd_t cmd = {0};
    float fb[4] = {feedback, feedback, feedback, feedback};
    chassis_ctrl_init();
    enter_mode(mode);
    cmd.vy_body_mps = target;
    s_ramp = cmd;
    apply_speed(cmd, fb, CHASSIS_CMD_ACCEL_LIMIT_MPS2, CHASSIS_CMD_BRAKE_DECEL_LIMIT_MPS2);
    return motor_pwm[CHASSIS_WHEEL_LF];
}

static void test_chassis_modes(void)
{
    float point, body, reverse;
    unsigned n;
    begin_case("body_reverse_assist_only_and_bounded");
    point = wheel_pwm(MODE_POINT_NAV, -0.270f, 0.316f);
    body = wheel_pwm(MODE_BODY_VELOCITY, -0.270f, 0.316f);
    reverse = wheel_pwm(MODE_BODY_VELOCITY, 0.270f, -0.316f);
    CHECK_NEAR(point, -0.586f * (200.0f + 50.0f + 10.0f) - 0.270f * CHASSIS_HOLD_PWM_GAIN, 0.001f);
    CHECK_NEAR(wheel_pwm(MODE_YAW_HOLD, -0.270f, 0.316f), point, 0.001f);
    CHECK(body < point && point - body <= BODY_REVERSE_MAX_PWM);
    CHECK_NEAR(point - body, BODY_REVERSE_MAX_PWM * (1.0f - 0.316f / 1.90f), 0.001f);
    CHECK_NEAR(reverse, -body, 0.001f);
    for (n = 49; n <= 251; ++n) {
        float target = -(float)n * 0.001f;
        float gain = fminf(1.0f, fmaxf(0.0f, ((float)n - 50.0f) / 200.0f));
        point = wheel_pwm(MODE_POINT_NAV, target, 0.316f);
        body = wheel_pwm(MODE_BODY_VELOCITY, target, 0.316f);
        CHECK_NEAR(point, wheel_pwm(MODE_YAW_HOLD, target, 0.316f), 0.001f);
        CHECK_NEAR(point - body, gain * BODY_REVERSE_MAX_PWM * (1.0f - 0.316f / 1.90f), 0.001f);
    }
    point = wheel_pwm(MODE_POINT_NAV, 0.27f, 0.316f);
    CHECK_NEAR(wheel_pwm(MODE_BODY_VELOCITY, 0.27f, 0.316f), point, 0.001f);
    point = wheel_pwm(MODE_POINT_NAV, -0.27f, 0.0f);
    CHECK_NEAR(wheel_pwm(MODE_BODY_VELOCITY, -0.27f, 0.0f), point, 0.001f);

    begin_case("direct_pick_zero_yaw_and_existing_direct_holds_pose");
    chassis_ctrl_init();
    chassis_ctrl_set_pose(0.0f, 0.0f, 8.0f);
    chassis_ctrl_move_to_m_direct(0.1f, 0.2f);
    CHECK(s_point_nav_mode == CHASSIS_POINT_NAV_DIRECT_LINE && s_tgt_yaw_deg == 8.0f);
    chassis_ctrl_move_to_m_direct_yaw(0.003f, 0.006f, 0.0f);
    CHECK(s_mode == MODE_POINT_NAV && s_point_nav_mode == CHASSIS_POINT_NAV_DIRECT_LINE);
    CHECK(s_nav_lock_yaw && s_tgt_yaw_deg == 0.0f && s_pose.yaw_deg == 8.0f);
    for (n = 0; n <= CHASSIS_ARRIVAL_DWELL_COUNT; ++n) { chassis_ctrl_task_20ms(); }
    CHECK(!chassis_ctrl_is_arrived());
    chassis_ctrl_set_pose(0.003f, 0.006f, 0.0f);
    for (n = 0; n <= CHASSIS_ARRIVAL_DWELL_COUNT; ++n) { chassis_ctrl_task_20ms(); }
    CHECK(chassis_ctrl_is_arrived());
}

/* 可重复的满载压力模型，阻力和惯性是假设值，不是实测电机参数。
 * PWM 分解到车体轴后施加粘滞阻力和库仑阻力，锁定 yaw=0。 */
static float loaded_axis(float speed, float pwm, float friction, float viscous, float tau)
{
    float a = CHASSIS_TASK_DT_5MS_S / (viscous * tau);
    float v = speed + a * (pwm - viscous * speed);
    return copysignf(fmaxf(0.0f, fabsf(v) - a * friction), v);
}

static void test_loaded_corner(float ground_ratio)
{
    unsigned phase;
    begin_case(ground_ratio < 1.0f ? "loaded_corner_64_percent" : "loaded_O_mecanum_real_PID_and_breakaway");
    for (phase = 0; phase < 4; ++phase) {
        line_track_t ctrl;
        lf_input_t in = {0};
        float vx = 0.0f, vy = 0.0f;
        float x = 0.0f, y = LINE_TRACK_START_BAR_AT_BLUE ? 0.0f : 0.166f;
        float reverse_y = 0.0f, x_at_300 = 0.0f, max_lost_m = 0.0f;
        unsigned k, white = 0U;
        int forward = 0, reversing = 0;
        chassis_ctrl_init();
        line_track_init(&ctrl);
        in.sensor_ok = 1U;
        for (k = 0; k < 1500U; ++k) {
            chassis_pose_t pose;
            lf_output_t out;
            float px, py;
            in.now_ms = k * 5U;
            chassis_ctrl_task_5ms();
            if ((k + phase) % 4U == 0U) {
                chassis_ctrl_task_20ms();
                if (s_wheel_fb_lpf[CHASSIS_WHEEL_LF] > 0.1f &&
                    s_wheel_fb_lpf[CHASSIS_WHEEL_RB] > 0.1f) { forward = 1; }
                if (forward && g_chassis_diag_wheel_tgt[CHASSIS_WHEEL_LF] <= -0.15f &&
                    g_chassis_diag_wheel_tgt[CHASSIS_WHEEL_RB] <= -0.15f) {
                    reversing = 1;
                }
                if (reversing && reverse_y == 0.0f && s_wheel_fb_lpf[CHASSIS_WHEEL_LF] < 0.0f &&
                    s_wheel_fb_lpf[CHASSIS_WHEEL_RB] < 0.0f) { reverse_y = y; }
            }
            pose = chassis_ctrl_get_pose();
            in.pose_x_m = pose.x_m;
            in.pose_y_m = pose.y_m;
            in.raw_state = sim_sensor(x, y, -1);
            if (in.raw_state == 0xFFU) { ++white; }
            float last_vy = ctrl.vy_mps;
            out = line_track_step(&ctrl, &in);
            max_lost_m = fmaxf(max_lost_m, ctrl.lost_dist_m);
            if (ctrl.meas.lost && ctrl.have_valid) {
                CHECK(out.type == LF_CMD_VELOCITY &&
                      out.vy_mps <= fmaxf(LINE_TRACK_RECOVER_VY_MPS, last_vy - 0.040f) + 1e-5f);
            }
            if (out.set_pose && ctrl.cross_done) {
                CHECK(out.type == LF_CMD_VELOCITY && out.vy_mps > 0.0f);
                break;
            }
            if (out.set_pose) { chassis_ctrl_set_pose(out.pose_x_m, out.pose_y_m, 0.0f); }
            if (out.type == LF_CMD_HOLD_YAW) { chassis_ctrl_hold_yaw(0.0f); }
            if (out.type == LF_CMD_VELOCITY) {
                chassis_ctrl_set_body_velocity(out.vx_mps, out.vy_mps, 0.0f);
            }
            if (out.type == LF_CMD_STOP || out.type == LF_CMD_MOVE_TO) { break; }
            chassis_mecanum_inverse(motor_pwm, &px, &py);
            vx = loaded_axis(vx, px, 650.0f, 740.0f, 0.400f);
            vy = loaded_axis(vy, py, 140.0f, 380.0f, 0.320f);
            chassis_mecanum_forward(vx, vy, 0.0f, wheel_input);
            x += ground_ratio * vx * CHASSIS_ODOM_SCALE_X * CHASSIS_TASK_DT_5MS_S;
            y += vy * CHASSIS_ODOM_SCALE_Y * CHASSIS_TASK_DT_5MS_S;
            if (y < 0.300f) { x_at_300 = x; }
        }
        printf("  [loaded phase %u, %.0f%%] LF/RB reverse Y=%.1f mm X@300=%.1f mm "
               "white=%u max_lost=%.1f mm hit=%u fault=%u\n",
               phase, ground_ratio * 100.0f, reverse_y * 1000.0f, x_at_300 * 1000.0f, white, max_lost_m * 1000.0f,
               (unsigned)ctrl.cross_done, (unsigned)ctrl.fault);
        CHECK(reverse_y > 0.0f && reverse_y < 0.300f && x_at_300 > 0.050f);
        CHECK(ctrl.fault == LT_FAULT_NONE && ctrl.cross_done == 1U && ctrl.state == LT_STATE_ADVANCE);
        CHECK(fabsf(y - s_cross_y[0]) <= 0.010f);
        CHECK(white == 0U);
    }
}

/* 复现首弯的时序风险。模拟 20 ms 轮速低通和实际指令斜坡，额外假设
 * 车轮延迟两次底盘更新才响应。四个相位覆盖 5 ms 任务和底盘拍的错位。 */
static void test_first_bend_delay(void)
{
    unsigned phase;

    begin_case("first_bend_with_20ms_feedback_and_40ms_delay");
    for (phase = 0U; phase < 4U; ++phase) {
        float x = 0.0f, y = LINE_TRACK_START_BAR_AT_BLUE ? 0.0f : 0.166f;
        float last_x = x, last_y = y, fb_x = 0.0f, fb_y = 0.0f;
        float vx[3] = {0}, vy[3] = {0};
        float x_at_300 = 0.0f;
        const float dt = CHASSIS_TASK_DT_20MS_S;
        unsigned n;

        sim_start();
        for (n = 1U; n <= 800U && !s_lt.cross_done; ++n) {
            if (n % 4U == phase) {
                fb_x += 0.35f * ((x - last_x) / dt - fb_x);
                fb_y += 0.35f * ((y - last_y) / dt - fb_y);
                last_x = x;
                last_y = y;
                s_in.pose_x_m += fb_x * dt;
                s_in.pose_y_m += fb_y * dt;
                vx[2] = vx[1]; vx[1] = vx[0];
                vy[2] = vy[1]; vy[1] = vy[0];
                vx[0] = chassis_motion_ramp_step(vx[0], s_out.vx_mps, CHASSIS_CMD_ACCEL_LIMIT_MPS2,
                                                  CHASSIS_CMD_BRAKE_DECEL_LIMIT_MPS2, dt);
                vy[0] = chassis_motion_ramp_step(vy[0], s_out.vy_mps, CHASSIS_CMD_ACCEL_LIMIT_MPS2,
                                                  CHASSIS_CMD_BRAKE_DECEL_LIMIT_MPS2, dt);
            }
            s_in.raw_state = sim_sensor(x, y, -1);
            CHECK(s_in.raw_state != 0xFFU);
            if (tick().type != LF_CMD_VELOCITY) { break; }
            if (y < 0.300f) { x_at_300 = x; }
            x += vx[2] * CHASSIS_TASK_DT_5MS_S;
            y += vy[2] * CHASSIS_TASK_DT_5MS_S;
        }
        CHECK(x_at_300 > 0.050f);
        CHECK(s_lt.state == LT_STATE_ADVANCE && s_lt.cross_done == 1U);
        CHECK(s_out.set_pose && s_out.vy_mps > 0.0f);
    }
}

static void run_trip(const char *name, unsigned lag, int omit, int gap, int pit, float ground_ratio)
{
    float x = 0.0f, y = LINE_TRACK_START_BAR_AT_BLUE ? 0.0f : 0.166f;
    float ox = 0.0f, oy = 0.0f;
    float vx[8] = {0}, vy[8] = {0};
    float max_err = 0.0f, max_cut = 0.0f, peak_speed = 0.0f, stop_err = 0.0f;
    float peak_slope = 0.0f, peak_vy = 0.0f, cruise_peak;
    float brake_x = 0.0f, brake_y = 0.0f;
    float max_drift = 0.0f, max_residual = 0.0f;
    unsigned n, stops = 0U, anchors = 0U, lost = 0U, gap_samples = 0U;
    unsigned black[5] = {0};
    unsigned started = 0U;
    unsigned braking = 0U;

    begin_case(name);
    sim_reset();
    for (n = 0U; n < 6000U; ++n) {
        int in_gap = gap && y >= 0.625f && y < 0.698f;
        float last_vy = s_lt.vy_mps;
        float dx_odom;
        lf_output_t out;
        unsigned k;
        lt_state_t before = s_lt.state;
        float err = fabsf(field_x(y) - x);
        s_in.raw_state = sim_sensor(x, y, omit);
        if (s_in.raw_state == 0xFFU) { ++lost; }
        if (in_gap) { s_in.raw_state = 0xFFU; ++gap_samples; }
        if (s_in.raw_state == RAW_CROSS && stops < 5U) { ++black[stops]; }
        if (!pit || n % 4U == 0U) {
            s_in.pose_x_m = x + ox;
            s_in.pose_y_m = y - 0.166f + oy;
        }
        out = tick();
        max_err = fmaxf(max_err, err);
        max_cut = fmaxf(max_cut, fabsf(s_lt.target_offset_mm));
        peak_slope = fmaxf(peak_slope, fabsf(s_lt.slope));
        CHECK(g_line_track_debug.prepare_next ==
              (s_lt.state == LT_STATE_RUN || s_lt.state == LT_STATE_SEEK));
        if (out.set_pose) {
            if (before == LT_STATE_WARMUP) {
                started = n;
                CHECK_NEAR(out.pose_y_m, y - 0.166f, 1e-6f);
            } else {
                CHECK(stops < 5U && black[stops] == 2U);
                CHECK(s_lt.state == LT_STATE_ADVANCE);
                CHECK_NEAR(out.pose_y_m, s_cross_y[stops] - 0.166f, 1e-6f);
                CHECK_NEAR(out.pose_x_m, x, 0.007f);
                max_drift = fmaxf(max_drift, fabsf(s_in.pose_x_m - x));
                max_residual = fmaxf(max_residual, fabsf(out.pose_x_m - x));
                if (ground_ratio < 1.0f) {
                    CHECK(fabsf(out.pose_x_m - x) < fabsf(s_in.pose_x_m - x));
                }
                CHECK_NEAR(s_lt.profile_vy_mps, LINE_TRACK_SEEK_SPEED_MPS, 0.001f);
                CHECK(out.vy_mps <= LINE_TRACK_SEEK_SPEED_MPS + 1e-5f);
                ++anchors;
            }
            CHECK(out.type == LF_CMD_VELOCITY && out.vy_mps > 0.0f);
            /* 只重置里程计，不能让车的物理位置也瞬移。 */
            ox = out.pose_x_m - x;
            oy = out.pose_y_m - (y - 0.166f);
            s_in.pose_x_m = out.pose_x_m;
            s_in.pose_y_m = out.pose_y_m;
        }
        for (k = lag; k > 0U; --k) {
            vx[k] = vx[k - 1U];
            vy[k] = vy[k - 1U];
        }
        if (out.type == LF_CMD_VELOCITY) {
            float speed = sqrtf(out.vx_mps * out.vx_mps + out.vy_mps * out.vy_mps);
            float d = s_cross_y[stops] - s_in.pose_y_m - 0.166f;
            CHECK(out.vy_mps > 0.0f && speed <= LINE_TRACK_V_TOTAL_MAX_MPS + 1e-5f);
            CHECK(fabsf(out.vx_mps) <= LINE_TRACK_VX_MAX_MPS + 1e-5f);
            CHECK(s_lt.station == stops + 1U);
            if (!lag && !pit && d > 0.0f && d <= LINE_TRACK_SEEK_DIST_M) {
                CHECK(out.vy_mps <= LINE_TRACK_SEEK_SPEED_MPS + 1e-5f);
            }
            peak_speed = fmaxf(speed, peak_speed);
            peak_vy = fmaxf(peak_vy, out.vy_mps);
            CHECK(out.vy_mps <= LINE_TRACK_V_CRUISE_MPS + 1e-5f);
            if (stops == 0U && y >= 0.150f && y < 0.155f) {
                CHECK(out.vy_mps <= LINE_TRACK_LAUNCH_ENTRY_MPS + 0.08f);
            }
            if (in_gap) {
                CHECK_NEAR(out.vy_mps, fmaxf(LINE_TRACK_RECOVER_VY_MPS, last_vy - 0.040f), 1e-5f);
            }
            if (!pit || n % 4U == 3U) {
                vx[0] = out.vx_mps;
                vy[0] = out.vy_mps;
            }
            s_in.chassis_arrived = 0U;
        } else if (out.type == LF_CMD_MOVE_TO) {
            float advance = stops == 4U ? LINE_TRACK_PICK5_ADVANCE_M : LINE_TRACK_PICK_ADVANCE_M;
            float target = s_cross_y[stops] + advance;
            CHECK(!out.set_pose && s_lt.state == LT_STATE_STOPPING);
            CHECK_NEAR(out.target_y_m + 0.166f, target, 1e-6f);
            CHECK_NEAR(out.target_x_m, field_x(target), 1e-5f);
            CHECK(y > s_cross_y[stops] + 0.04f);
            CHECK(target - (y + oy) <= 0.011f && target - (y + oy) >= -0.002f);
            /* 理想主动制动：在剩余距离内线性减速到零，按 5 ms 逐拍积分。 */
            brake_x = out.target_x_m;
            brake_y = target - oy;
            braking = (unsigned)fmaxf(1.0f, roundf(2.0f * (brake_y - y) / (vy[lag] * 0.005f)));
            for (k = 0U; k <= lag; ++k) { vx[k] = vy[k] = 0.0f; }
            ++stops;
        } else if (out.type == LF_CMD_STOP) {
            CHECK(s_lt.state == LT_STATE_DONE);
            break;
        }
        if (braking) {
            float ratio = (2.0f * (float)braking - 1.0f) / ((float)braking * (float)braking);
            dx_odom = (brake_x - (x + ox)) * ratio;
            y += (brake_y - y) * ratio;
            if (--braking == 0U) {
                stop_err = fmaxf(stop_err, fabsf(oy));
                CHECK_NEAR(x + dx_odom * ground_ratio, field_x(y), 0.012f);
                s_in.chassis_arrived = 1U;
            }
        } else {
            dx_odom = vx[lag] * 0.005f;
            y += vy[lag] * 0.005f;
        }
        /* 传感器看地面，里程计 x + ox 仍累加完整的编码器位移。 */
        x += ground_ratio * dx_odom;
        ox += (1.0f - ground_ratio) * dx_odom;
    }
    if (ground_ratio < 1.0f) {
        printf("  [slip] max X drift before/after anchor=%.1f/%.1f mm\n",
               max_drift * 1000.0f, max_residual * 1000.0f);
        CHECK(max_drift > 0.080f && max_residual < 0.007f);
    }
    printf("  [%s] stops=%u hits=%u missed=%u lost=%u peak=%.4f m/s max_offset=%.1f mm "
           "stop_err=%.1f mm drive=%.3f s (excl. warmup/dwell)\n", name, stops, anchors,
           (unsigned)s_lt.cross_missed, lost, (double)peak_speed, (double)max_err * 1000.0,
           (double)stop_err * 1000.0, (double)s_lt.drive_ms * 0.001);
    CHECK(s_lt.state == LT_STATE_DONE && s_lt.fault == LT_FAULT_NONE && s_lt.station == 5U);
    CHECK(stops == 5U && anchors == (omit >= 0 ? 4U : 5U));
    CHECK(anchors == s_lt.cross_done && anchors + s_lt.cross_missed == 5U);
    CHECK(lost == 0U && max_err <= 0.045f);
    CHECK(stop_err <= 0.012f);
    CHECK(!gap || gap_samples > 10U);
    /* 对离散采样的峰值另计步距误差。归一化内切曲线在弯顶前的二阶导数
     * 绝对值不超过 400 /m²，采样间隙 h 内错过极值的上界为 400 h²/8。 */
    {
        float h = peak_vy * (pit ? 0.020f : 0.005f);
        float sample_gap = 50.0f * h * h * LINE_TRACK_INNER_CUT_MM;
        CHECK(max_cut <= LINE_TRACK_INNER_CUT_MM + 0.001f);
        CHECK_NEAR(max_cut, LINE_TRACK_INNER_CUT_MM, fmaxf(0.1f, sample_gap));
    }
    /* 直压中心时的全程最大斜率为 πA/H。 */
    CHECK(peak_slope <= 3.14159265f * 0.1675f / 0.470f + 1e-5f);
    if (max_cut > 20.0f) { CHECK(peak_slope < 1.10f); }
    CHECK(max_err * 1000.0f >= LINE_TRACK_INNER_CUT_MM - 5.0f);
    /* 保守档先触及纵向巡航值，中速和极速在弯道先触及合速度上限。 */
    CHECK_NEAR(fmaxf(peak_vy / LINE_TRACK_V_CRUISE_MPS,
                     peak_speed / LINE_TRACK_V_TOTAL_MAX_MPS), 1.0f, 0.001f);
    cruise_peak = LINE_TRACK_V_CRUISE_MPS * sqrtf(1.0f + peak_slope * peak_slope);
    if (max_cut > 0.0f && cruise_peak < LINE_TRACK_V_TOTAL_MAX_MPS) {
        /* 保守档纵向限 0.50 m/s，内切降低峰值斜率，按可达的合速度验收。 */
        CHECK(peak_speed > 0.95f * cruise_peak);
    } else {
        CHECK(peak_speed > 0.90f * LINE_TRACK_V_TOTAL_MAX_MPS);
    }
    CHECK((n - started) * 5U == s_lt.drive_ms + 4U * LINE_TRACK_DWELL_MS);
    CHECK(g_line_track_debug.total_ms == (n - started) * 5U);
    CHECK(g_line_track_debug.drive_ms == s_lt.drive_ms && g_line_track_debug.station == 5U);
    CHECK(!g_line_track_debug.fault && g_line_track_debug.cross_done == anchors);
    CHECK(g_line_track_debug.cross_missed == s_lt.cross_missed);
    for (n = 0U; n < 5U; ++n) {
        if ((int)n != omit) { CHECK(black[n] >= 10U); }
    }
}

int main(void)
{
    test_warmup();
    test_lateral();
    test_mode10_reference();
    test_lateral_priority();
    test_slip_recovery();
    test_smooth_tracking();
    test_cross();
    test_faults();
    test_chassis_modes();
    test_loaded_corner(1.0f);
    test_loaded_corner(0.64f);
    test_first_bend_delay();
    run_trip("Q-2.X8-3 ideal", 0U, -1, 0, 0, 1.0f);
    run_trip("64% lateral travel", 0U, -1, 0, 0, 0.64f);
    run_trip("lag 20ms", 4U, -1, 0, 0, 1.0f);
    run_trip("lag 35ms", 7U, -1, 0, 0, 1.0f);
    run_trip("20ms chassis samples", 0U, -1, 0, 1, 1.0f);
    run_trip("73mm gap", 0U, -1, 1, 0, 1.0f);
    run_trip("miss second", 0U, 1, 0, 0, 1.0f);
    run_trip("miss fifth", 0U, 4, 0, 0, 1.0f);
    printf("%u cases, %u assertions, %u failures\n", s_cases, s_assertions, s_failures);
    return (s_failures == 0U) ? 0 : 1;
}
