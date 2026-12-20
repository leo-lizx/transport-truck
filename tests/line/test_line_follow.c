#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "config/configLine.h"
#include "line_follow.h"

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

/* 探头 i（0 = X1）压黑 → 寄存器位 (7 - i) 为 0。 */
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

static const float s_cross_y[LINE_STOP_COUNT] = LINE_CROSS_FIELD_Y_M_INIT;

static float detect_y(uint8_t idx)
{
    return s_cross_y[idx] - LINE_BAR_AHEAD_M;
}

#define P            (LINE_SENSOR_PITCH_MM * (float)LINE_SENSOR_DIR)
#define RAW_CENTER   raw_black(0x18U)   /* X4 + X5：线在排中心 */
#define RAW_X1       raw_black(0x01U)
#define RAW_X3X4     raw_black(0x0CU)   /* +1 个间距 */
#define RAW_CROSS    raw_black(0xFFU)

/* ---------------- 单步驱动环境 ---------------- */
static line_follow_t s_lf;
static lf_input_t s_in;

static void sim_reset(void)
{
    line_follow_init(&s_lf);
    s_in = (lf_input_t){0};
    s_in.sensor_ok = 1U;
    s_in.raw_state = RAW_CENTER;
}

static lf_output_t tick(void)
{
    lf_output_t out = line_follow_step(&s_lf, &s_in);
    s_in.now_ms += 5U;
    return out;
}

/* 走完暖机；位姿按起步输出改写。 */
static lf_output_t sim_start(void)
{
    lf_output_t out = {LF_CMD_NONE};
    sim_reset();
    while (s_lf.state == LF_STATE_WARMUP) {
        out = tick();
    }
    s_in.pose_x_m = out.pose_x_m;
    s_in.pose_y_m = out.pose_y_m;
    return out;
}

/* ---------------- 用例：探头解析与黑线模型 ---------------- */
static void test_measure(void)
{
    line_meas_t m;

    begin_case("measure");
    m = line_measure(0xFFU, 0.0f);
    CHECK(m.lost == 1U && m.valid == 0U);
    m = line_measure(RAW_X1, 0.0f);
    CHECK_NEAR(m.offset_mm, 3.5f * P, 1e-4f);
    m = line_measure(raw_black(0x80U), 0.0f);
    CHECK_NEAR(m.offset_mm, -3.5f * P, 1e-4f);
    m = line_measure(RAW_CENTER, 10.0f);
    CHECK_NEAR(m.offset_mm, 0.0f, 1e-4f);
    m = line_measure(raw_black(0x81U), 3.0f * P);
    CHECK_NEAR(m.offset_mm, 3.5f * P, 1e-4f);

    begin_case("cross_needs_all_black");
    m = line_measure(RAW_CROSS, 0.0f);
    CHECK(m.cross == 1U && m.valid == 0U);
    m = line_measure(raw_black(0x7FU), 0.0f);
    CHECK(m.cross == 0U && m.valid == 1U);
}

static void test_path_model(void)
{
    float y;

    begin_case("path_straight_ends");
    CHECK_NEAR(line_path_x(0.155f), 0.0f, 1e-6f);
    CHECK_NEAR(line_path_x(0.295f), 0.08375f, 1e-6f);
    CHECK_NEAR(line_path_x(1.9975f), -0.08375f, 1e-6f);
    CHECK_NEAR(line_path_x(2.150f), 0.0f, 1e-6f);
    CHECK_NEAR(line_path_slope(0.155f), 0.0f, 1e-6f);
    CHECK_NEAR(line_path_slope(2.150f), 0.0f, 1e-6f);
    CHECK_NEAR(line_path_x(0.10f), 0.0f, 1e-6f);
    CHECK_NEAR(line_path_x(2.20f), 0.0f, 1e-6f);
    CHECK_NEAR(line_path_slope(0.10f), 0.0f, 1e-6f);

    begin_case("path_apexes_at_cross_lines");
    CHECK_NEAR(line_path_x(s_cross_y[0]),  LINE_PATH_AMP_M, 2e-3f);   /* 左 */
    CHECK_NEAR(line_path_x(s_cross_y[1]), -LINE_PATH_AMP_M, 2e-3f);   /* 右 */
    CHECK_NEAR(line_path_x(s_cross_y[2]),  LINE_PATH_AMP_M, 2e-3f);
    CHECK_NEAR(line_path_x(s_cross_y[3]), -LINE_PATH_AMP_M, 2e-3f);
    CHECK_NEAR(line_path_x(s_cross_y[4]), 0.0f, 1e-6f);               /* 第 5 条在中线 */
    CHECK_NEAR(line_path_slope(s_cross_y[0]), 0.0f, 1e-3f);

    begin_case("path_continuous");
    for (y = 0.0f; y < 2.5f; y += 0.001f) {
        float d = fabsf(line_path_x(y + 0.001f) - line_path_x(y));
        CHECK(d < 0.0015f);
        if (d >= 0.0015f) { break; }
    }

    begin_case("path_slope_matches_x");
    for (y = 0.15f; y < 2.20f; y += 0.05f) {
        float num = (line_path_x(y + 1e-3f) - line_path_x(y - 1e-3f)) / 2e-3f;
        CHECK_NEAR(line_path_slope(y), num, 0.01f);
    }
}

/* ---------------- 用例：暖机与起步 ---------------- */
static void test_warmup(void)
{
    lf_output_t out;
    unsigned n;

    begin_case("warmup_then_run");
    sim_reset();
    s_in.raw_state = RAW_X3X4;                 /* 起步时线在排 +1 间距处 */
    out = tick();
    CHECK(out.type == LF_CMD_HOLD_YAW);
    for (n = 1U; n < (LINE_WARMUP_MS / 5U); ++n) {
        out = tick();
        CHECK(out.type == LF_CMD_NONE);
        if (out.type != LF_CMD_NONE) { break; }
    }
    out = tick();
    CHECK(s_lf.state == LF_STATE_RUN && s_lf.stop_idx == 0U);
    CHECK(out.type == LF_CMD_VELOCITY && out.set_pose == 1U);
    CHECK_NEAR(out.pose_y_m, LINE_START_BAR_FIELD_Y_M - LINE_BAR_AHEAD_M, 1e-6f);
    CHECK_NEAR(out.pose_x_m, line_path_x(LINE_START_BAR_FIELD_Y_M) - 1.0f * P * 0.001f, 1e-6f);
    CHECK(out.vy_mps > 0.0f && out.vy_mps <= LINE_ACCEL_MPS2 * 0.0051f);

    begin_case("warmup_no_line");
    sim_reset();
    s_in.raw_state = 0xFFU;
    while (s_lf.state == LF_STATE_WARMUP) {
        out = tick();
    }
    CHECK(s_lf.state == LF_STATE_FAULT && s_lf.fault == LF_FAULT_NO_LINE);
    CHECK(out.type == LF_CMD_STOP);
    out = tick();
    CHECK(out.type == LF_CMD_NONE);
}

/* ---------------- 用例：单拍控制律 ---------------- */
static void test_control_law(void)
{
    lf_output_t out;
    float bar_y;

    begin_case("feedforward_follows_model_slope");
    sim_start();
    s_lf.vy_mps = LINE_V_CRUISE_MPS;
    s_in.pose_y_m = 0.40f - LINE_BAR_AHEAD_M - 0.2f + 0.2f;   /* 排在 y = 0.40 */
    s_in.pose_y_m = 0.30f;
    bar_y = s_in.pose_y_m + LINE_BAR_AHEAD_M;
    s_in.raw_state = RAW_CENTER;
    out = tick();
    CHECK(out.type == LF_CMD_VELOCITY);
    CHECK_NEAR(out.vx_mps, line_path_slope(bar_y) * out.vy_mps, 1e-4f);

    begin_case("deadband_and_correction_direction");
    s_lf.offset_filt_mm = 0.0f;
    s_in.raw_state = RAW_X3X4;                /* +11.5 mm，滤波后逐拍变大 */
    {
        unsigned n;
        for (n = 0U; n < 30U; ++n) {
            out = tick();
        }
    }
    bar_y = s_in.pose_y_m + LINE_BAR_AHEAD_M;
    CHECK(((out.vx_mps - line_path_slope(bar_y) * out.vy_mps) > 0.0f) == (LINE_SENSOR_DIR > 0));
    CHECK_NEAR(out.vx_mps - line_path_slope(bar_y) * out.vy_mps,
               LINE_KP_PER_S * (P - LINE_DEADBAND_MM * (float)LINE_SENSOR_DIR) * 0.001f, 1e-3f);

    begin_case("lost_uses_model_vs_odometry");
    s_in.raw_state = 0xFFU;
    s_in.pose_x_m = line_path_x(bar_y) - 0.01f;   /* 里程计在线右 1 cm */
    out = tick();
    CHECK_NEAR(out.vx_mps - line_path_slope(bar_y) * out.vy_mps, LINE_KP_PER_S * 0.01f, 1e-4f);

    begin_case("speed_limits");
    CHECK(out.vy_mps <= LINE_V_CRUISE_MPS + 1e-6f);
    CHECK(out.vy_mps * sqrtf(1.0f + line_path_slope(bar_y) * line_path_slope(bar_y))
          <= LINE_V_TOTAL_MAX_MPS + 1e-4f);
    CHECK(fabsf(out.vx_mps) <= LINE_VX_MAX_MPS + 1e-6f);

    begin_case("seek_speed_near_stop");
    s_in.raw_state = RAW_CENTER;
    s_in.pose_y_m = detect_y(0U) - (LINE_SEEK_DIST_M * 0.5f);
    s_lf.vy_mps = LINE_V_CRUISE_MPS;
    out = tick();
    CHECK_NEAR(out.vy_mps, LINE_SEEK_SPEED_MPS, 1e-6f);
}

/* ---------------- 用例：横线停车 ---------------- */
static void test_cross_stop(void)
{
    lf_output_t out;

    begin_case("cross_outside_window_ignored");
    sim_start();
    s_in.pose_y_m = detect_y(0U) - LINE_STOP_WINDOW_M - 0.01f;
    s_in.raw_state = RAW_CROSS;
    tick();
    out = tick();
    CHECK(s_lf.state == LF_STATE_RUN && out.type == LF_CMD_VELOCITY);

    begin_case("cross_corrects_pose_and_stops");
    sim_start();
    s_in.pose_y_m = detect_y(0U) + 0.02f;            /* 里程计 y 偏 2 cm */
    s_in.pose_x_m = 0.5f;
    s_in.raw_state = RAW_X3X4;
    tick();
    s_in.raw_state = RAW_CROSS;
    out = tick();
    CHECK(s_lf.state == LF_STATE_RUN);
    out = tick();
    CHECK(s_lf.state == LF_STATE_STOPPING);
    CHECK(out.type == LF_CMD_MOVE_TO && out.set_pose == 1U);
    CHECK_NEAR(out.pose_y_m, detect_y(0U), 1e-6f);
    CHECK_NEAR(out.pose_x_m, line_path_x(s_cross_y[0]) - s_lf.offset_filt_mm * 0.001f, 1e-6f);
    CHECK(s_lf.offset_filt_mm > 0.0f || LINE_SENSOR_DIR < 0);
    CHECK_NEAR(out.target_x_m, line_path_x(s_cross_y[0]), 1e-6f);
    CHECK_NEAR(out.target_y_m, detect_y(0U), 1e-6f);

    begin_case("cross_missed_fallback");
    sim_start();
    s_in.pose_y_m = detect_y(0U) + LINE_STOP_WINDOW_M + 0.001f;
    out = tick();
    CHECK(out.type == LF_CMD_MOVE_TO && out.set_pose == 0U);
    CHECK(s_lf.cross_missed == 1U);

    begin_case("dwell_2s_then_next_segment");
    sim_start();
    s_in.pose_y_m = detect_y(0U);
    s_in.raw_state = RAW_CROSS;
    tick();
    tick();
    CHECK(s_lf.state == LF_STATE_STOPPING);
    s_in.raw_state = RAW_CENTER;
    s_in.chassis_arrived = 1U;
    tick();
    s_in.chassis_arrived = 0U;
    CHECK(s_lf.state == LF_STATE_DWELL);
    {
        uint32_t t0 = s_in.now_ms;
        while ((s_in.now_ms - t0) < (LINE_STOP_DWELL_MS - 5U)) {
            out = tick();
            CHECK(out.type == LF_CMD_NONE);
            if (out.type != LF_CMD_NONE) { break; }
        }
    }
    out = tick();
    CHECK(s_lf.state == LF_STATE_RUN && s_lf.stop_idx == 1U);
    CHECK(out.type == LF_CMD_VELOCITY);

    begin_case("settle_timeout");
    sim_start();
    s_in.pose_y_m = detect_y(0U);
    s_in.raw_state = RAW_CROSS;
    tick();
    tick();
    {
        uint32_t t0 = s_in.now_ms;
        while ((s_in.now_ms - t0) <= LINE_STOP_SETTLE_TIMEOUT_MS) {
            tick();
        }
    }
    CHECK(s_lf.state == LF_STATE_DWELL);

    begin_case("segment_timeout");
    sim_start();
    while (s_lf.state == LF_STATE_RUN) {
        out = tick();                                /* 车不动 */
    }
    CHECK(s_lf.state == LF_STATE_FAULT && s_lf.fault == LF_FAULT_TIMEOUT);
    CHECK(out.type == LF_CMD_STOP);
}

static void test_iic_fault(void)
{
    lf_output_t out = {LF_CMD_NONE};
    unsigned n;

    begin_case("iic_transient_then_fault");
    sim_start();
    s_in.sensor_ok = 0U;
    for (n = 0U; n < (LINE_IIC_FAIL_MAX - 1U); ++n) {
        out = tick();
        CHECK(out.type == LF_CMD_VELOCITY);          /* 继续刷新底盘速度 */
    }
    out = tick();
    CHECK(s_lf.state == LF_STATE_FAULT && s_lf.fault == LF_FAULT_IIC);
    CHECK(out.type == LF_CMD_STOP);
}

/* ---------------- 闭环仿真：真实车按指令运动，传感器按真实线位置生成 ---------------- */
#define SIM_LINE_HALF_W_MM   (10.0f)   /* 引导线宽 20 mm */
#define SIM_CROSS_HALF_W_M   (0.010f)  /* 横线宽 20 mm */

static uint8_t sim_sensor(float car_x, float car_y)
{
    float bar_y = car_y + LINE_BAR_AHEAD_M;
    uint8_t i;
    uint8_t mask = 0U;
    float line_mm;

    for (i = 0U; i < LINE_STOP_COUNT; ++i) {
        if (fabsf(bar_y - s_cross_y[i]) <= SIM_CROSS_HALF_W_M) {
            return RAW_CROSS;
        }
    }
    line_mm = (line_path_x(bar_y) - car_x) * 1000.0f;
    for (i = 0U; i < 8U; ++i) {
        float pos = (3.5f - (float)i) * P;
        if (fabsf(pos - line_mm) <= SIM_LINE_HALF_W_MM) {
            mask |= (uint8_t)(1U << i);
        }
    }
    return raw_black(mask);
}

/* odo_err_y：里程计 y 相对真实的偏差（模拟惯导累积误差）。 */
static void run_closed_loop(const char *name, float start_off_mm, float odo_err_y)
{
    float car_x = line_path_x(LINE_START_BAR_FIELD_Y_M) - start_off_mm * 0.001f;
    float car_y = LINE_START_BAR_FIELD_Y_M - LINE_BAR_AHEAD_M;
    float odo_dx = 0.0f;   /* 里程计 = 真实 + 偏差 */
    float odo_dy = 0.0f;
    float vx = 0.0f;
    float vy = 0.0f;
    float max_err_mm = 0.0f;
    float stop_err_mm = 0.0f;
    uint8_t stops = 0U;
    uint8_t move_pending = 0U;
    float move_tx = 0.0f;
    float move_ty = 0.0f;
    uint32_t n;

    begin_case(name);
    sim_reset();
    for (n = 0U; n < 400000U; ++n) {
        lf_output_t out;

        s_in.raw_state = sim_sensor(car_x, car_y);
        s_in.pose_x_m = car_x + odo_dx;
        s_in.pose_y_m = car_y + odo_dy;
        s_in.chassis_arrived = (move_pending == 0U) ? 0U : 1U;
        out = tick();

        if (out.set_pose != 0U) {
            odo_dx = out.pose_x_m - car_x;
            odo_dy = out.pose_y_m - car_y;
            if (s_lf.state == LF_STATE_RUN) {
                odo_dy += odo_err_y;      /* 起步后注入里程计纵向误差 */
            }
        }
        if (out.type == LF_CMD_VELOCITY) {
            vx = out.vx_mps;
            vy = out.vy_mps;
            move_pending = 0U;
        } else if (out.type == LF_CMD_MOVE_TO) {
            /* 底盘直线移动到目标（里程计坐标）；理想底盘一步到位。 */
            move_tx = out.target_x_m - odo_dx;
            move_ty = out.target_y_m - odo_dy;
            vx = 0.0f;
            vy = 0.0f;
            car_x = move_tx;
            car_y = move_ty;
            move_pending = 1U;
            ++stops;
            {
                uint8_t idx = s_lf.stop_idx;
                float e = fabsf((car_y + LINE_BAR_AHEAD_M) - s_cross_y[idx]) * 1000.0f;
                if (e > stop_err_mm) { stop_err_mm = e; }
            }
        } else if ((out.type == LF_CMD_STOP) || (out.type == LF_CMD_HOLD_YAW)) {
            vx = 0.0f;
            vy = 0.0f;
        }
        if ((s_lf.state == LF_STATE_DONE) || (s_lf.state == LF_STATE_FAULT)) {
            break;
        }

        /* 底盘一拍延迟后执行速度（5 ms 积分）。 */
        car_x += vx * 0.005f;
        car_y += vy * 0.005f;

        if (s_lf.state == LF_STATE_RUN) {
            float e = fabsf(line_path_x(car_y + LINE_BAR_AHEAD_M) - car_x) * 1000.0f;
            if (e > max_err_mm) { max_err_mm = e; }
        }
    }
    printf("  [%s] stops=%u max_line_err=%.1f mm stop_y_err=%.1f mm missed=%u t=%.1f s\n",
           name, (unsigned)stops, (double)max_err_mm, (double)stop_err_mm,
           (unsigned)s_lf.cross_missed, (double)((float)s_in.now_ms * 0.001f));
    CHECK(s_lf.state == LF_STATE_DONE);
    CHECK(stops == LINE_STOP_COUNT);
    CHECK(s_lf.cross_missed == 0U);
    CHECK(max_err_mm <= 20.0f);          /* 排始终压在 20 mm 宽的线上 */
    CHECK(stop_err_mm <= 15.0f);         /* 停在横线上 */
}

static void test_closed_loop(void)
{
    run_closed_loop("closed_loop_nominal", 0.0f, 0.0f);
    run_closed_loop("closed_loop_start_offset", 11.5f, 0.0f);
    run_closed_loop("closed_loop_odometry_y_error", 0.0f, 0.04f);
}

static void test_config_sanity(void)
{
    volatile float seek = LINE_SEEK_DIST_M;
    volatile float window = LINE_STOP_WINDOW_M;
    volatile unsigned cross_min = LINE_CROSS_MIN_COUNT;
    volatile unsigned dwell = LINE_STOP_DWELL_MS;

    begin_case("config_sanity");
    CHECK(seek < window);
    CHECK(cross_min == LINE_SENSOR_COUNT);
    CHECK(dwell == 2000U);
}

int main(void)
{
    test_measure();
    test_path_model();
    test_warmup();
    test_control_law();
    test_cross_stop();
    test_iic_fault();
    test_closed_loop();
    test_config_sanity();

    printf("%u cases, %u assertions, %u failures\n", s_cases, s_assertions, s_failures);
    return (s_failures == 0U) ? 0 : 1;
}
