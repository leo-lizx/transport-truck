#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "config/configLine.h"
#include "line_follow.h"
#include "line_track.h"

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

#define P            (LINE_SENSOR_PITCH_MM * (float)LINE_SENSOR_DIR)
#define RAW_CENTER   raw_black(0x18U)
#define RAW_X1       raw_black(0x01U)
#define RAW_CROSS    raw_black(0xFFU)

static const float s_cross_y[LINE_STOP_COUNT] = LINE_CROSS_FIELD_Y_M_INIT;

static line_track_t s_lt;
static lf_input_t s_in;

static void sim_reset(void)
{
    line_track_init(&s_lt);
    s_in = (lf_input_t){0};
    s_in.sensor_ok = 1U;
    s_in.raw_state = RAW_CENTER;
}

static lf_output_t tick(void)
{
    lf_output_t out = line_track_step(&s_lt, &s_in);
    s_in.now_ms += 5U;
    return out;
}

static void sim_start(void)
{
    sim_reset();
    while (s_lt.state == LT_STATE_WARMUP) {
        tick();
    }
}

/* ---------------- 单步用例 ---------------- */
static void test_warmup(void)
{
    lf_output_t out;
    unsigned n;

    begin_case("warmup_2s_then_run");
    sim_reset();
    out = tick();
    CHECK(out.type == LF_CMD_HOLD_YAW);
    for (n = 1U; n < (LINE_TRACK_WARMUP_MS / 5U); ++n) {
        out = tick();
        CHECK(out.type == LF_CMD_NONE);
        if (out.type != LF_CMD_NONE) { break; }
    }
    CHECK(s_lt.state == LT_STATE_WARMUP);
    out = tick();
    CHECK(s_lt.state == LT_STATE_RUN);
    CHECK(out.type == LF_CMD_VELOCITY);
    CHECK(s_in.now_ms <= LINE_TRACK_WARMUP_MS + 10U);

    begin_case("warmup_no_line");
    sim_reset();
    s_in.raw_state = 0xFFU;
    while (s_lt.state == LT_STATE_WARMUP) {
        out = tick();
    }
    CHECK(s_lt.state == LT_STATE_FAULT && s_lt.fault == LT_FAULT_NO_LINE);
    CHECK(out.type == LF_CMD_STOP);
}

static void test_lateral(void)
{
    lf_output_t out = {LF_CMD_NONE};
    unsigned n;

    begin_case("deadband_no_motion_on_center");
    sim_start();
    for (n = 0U; n < 20U; ++n) {
        out = tick();
    }
    CHECK_NEAR(out.vx_mps, 0.0f, 1e-6f);

    begin_case("moves_toward_line_with_slew_limit");
    s_in.raw_state = RAW_X1;
    out = tick();
    CHECK((out.vx_mps > 0.0f) == (LINE_SENSOR_DIR > 0));
    CHECK(fabsf(out.vx_mps) <= LINE_TRACK_VX_SLEW_MPS2 * 0.0051f);

    begin_case("large_error_slows_down");
    for (n = 0U; n < 40U; ++n) {
        out = tick();
    }
    CHECK(out.vy_mps < LINE_TRACK_V_CRUISE_MPS);
    CHECK(out.vy_mps >= LINE_TRACK_V_MIN_MPS - 1e-6f);
}

static void test_cross_and_rearm(void)
{
    lf_output_t out;

    begin_case("cross_ignored_before_rearm");
    sim_start();
    s_in.raw_state = RAW_CROSS;
    tick();
    out = tick();
    CHECK(s_lt.state == LT_STATE_RUN && out.type == LF_CMD_VELOCITY);

    begin_case("cross_after_rearm_stops_in_place");
    s_in.raw_state = RAW_CENTER;
    s_in.pose_y_m = LINE_TRACK_REARM_M + 0.001f;
    tick();
    CHECK(s_lt.armed == 1U);
    s_in.pose_x_m = 0.12f;
    s_in.raw_state = RAW_CROSS;
    tick();
    out = tick();
    CHECK(s_lt.state == LT_STATE_STOPPING);
    CHECK(out.type == LF_CMD_MOVE_TO);
    CHECK_NEAR(out.target_x_m, 0.12f, 1e-6f);
    CHECK_NEAR(out.target_y_m, s_in.pose_y_m, 1e-6f);
    CHECK(s_lt.cross_done == 1U);

    begin_case("dwell_2s_then_resume_disarmed");
    s_in.chassis_arrived = 1U;
    tick();
    s_in.chassis_arrived = 0U;
    CHECK(s_lt.state == LT_STATE_DWELL);
    {
        uint32_t t0 = s_in.now_ms;
        while ((s_in.now_ms - t0) < (LINE_TRACK_DWELL_MS - 5U)) {
            out = tick();
            CHECK(out.type == LF_CMD_NONE);
            if (out.type != LF_CMD_NONE) { break; }
        }
    }
    out = tick();                      /* 排仍压在同一条横线上 */
    CHECK(s_lt.state == LT_STATE_RUN && out.type == LF_CMD_VELOCITY);
    CHECK(s_lt.armed == 0U);
    tick();
    tick();
    CHECK(s_lt.state == LT_STATE_RUN);  /* 不会把同一条横线再停一次 */
}

static void test_faults(void)
{
    lf_output_t out = {LF_CMD_NONE};
    unsigned n;

    begin_case("lost_searches_last_side_then_faults");
    sim_start();
    s_in.raw_state = RAW_X1;
    for (n = 0U; n < 10U; ++n) { tick(); }
    s_in.raw_state = 0xFFU;
    s_in.pose_y_m += 0.01f;
    out = tick();
    CHECK(out.type == LF_CMD_VELOCITY);
    CHECK(out.vx_mps > 0.0f || LINE_SENSOR_DIR < 0);
    CHECK(out.vy_mps <= LINE_TRACK_V_MIN_MPS + 1e-6f);   /* 丢线降到最低速 */
    while ((s_lt.state == LT_STATE_RUN) && (s_in.pose_y_m < 0.5f)) {
        s_in.pose_y_m += 0.005f;
        out = tick();
    }
    CHECK(s_lt.state == LT_STATE_FAULT && s_lt.fault == LT_FAULT_LOST);
    CHECK(out.type == LF_CMD_STOP);

    begin_case("iic_fault");
    sim_start();
    s_in.sensor_ok = 0U;
    for (n = 0U; n < (LINE_IIC_FAIL_MAX - 1U); ++n) {
        out = tick();
        CHECK(out.type == LF_CMD_VELOCITY);
    }
    out = tick();
    CHECK(s_lt.state == LT_STATE_FAULT && s_lt.fault == LT_FAULT_IIC);

    begin_case("segment_timeout");
    sim_start();
    while (s_lt.state == LT_STATE_RUN) {
        out = tick();
    }
    CHECK(s_lt.state == LT_STATE_FAULT && s_lt.fault == LT_FAULT_TIMEOUT);
}

/* ---------------- 闭环仿真：用场地 S 线模型当作真实黑线 ---------------- */
#define SIM_LINE_HALF_W_MM   (12.5f)
#define SIM_CROSS_HALF_W_M   (0.010f)

static uint8_t sim_sensor(float bar_x, float bar_y)
{
    uint8_t i;
    uint8_t mask = 0U;
    float line_mm;

    for (i = 0U; i < LINE_STOP_COUNT; ++i) {
        if (fabsf(bar_y - s_cross_y[i]) <= SIM_CROSS_HALF_W_M) {
            return RAW_CROSS;
        }
    }
    line_mm = (line_path_x(bar_y) - bar_x) * 1000.0f;
    for (i = 0U; i < 8U; ++i) {
        float pos = (3.5f - (float)i) * P;
        if (fabsf(pos - line_mm) <= SIM_LINE_HALF_W_MM) {
            mask |= (uint8_t)(1U << i);
        }
    }
    return raw_black(mask);
}

/* lag_ticks：底盘执行速度指令的延迟拍数（5 ms/拍）。 */
static void run_closed_loop(const char *name, unsigned lag_ticks)
{
    /* 真实位姿用场地坐标；里程计原点在起点车中心（同 main.c 的 set_pose(0,0,0)）。 */
    float car_x = 0.0f;
    float car_y = 0.200f - LINE_BAR_AHEAD_M;   /* 排在起弯点 */
    const float x0 = car_x;
    const float y0 = car_y;
    float vx_q[8] = {0};
    float vy_q[8] = {0};
    float max_err_mm = 0.0f;
    float max_err_bar_y = 0.0f;
    float max_stop_err_mm = 0.0f;
    float sum_dvx = 0.0f;
    float last_vx = 0.0f;
    float drive_time_s = 0.0f;
    uint8_t stops = 0U;
    uint8_t arrived = 0U;
    uint32_t n;

    begin_case(name);
    sim_reset();
    for (n = 0U; n < 200000U; ++n) {
        lf_output_t out;
        float bar_y = car_y + LINE_BAR_AHEAD_M;
        unsigned k;

        s_in.raw_state = sim_sensor(car_x, bar_y);
        s_in.pose_x_m = car_x - x0;
        s_in.pose_y_m = car_y - y0;
        s_in.chassis_arrived = arrived;
        out = tick();

        for (k = lag_ticks; k > 0U; --k) {
            vx_q[k] = vx_q[k - 1U];
            vy_q[k] = vy_q[k - 1U];
        }
        if (out.type == LF_CMD_VELOCITY) {
            vx_q[0] = out.vx_mps;
            vy_q[0] = out.vy_mps;
            arrived = 0U;
            sum_dvx += fabsf(out.vx_mps - last_vx);
            last_vx = out.vx_mps;
        } else if (out.type == LF_CMD_MOVE_TO) {
            /* 理想底盘：按当前惯性再走一拍后停住，然后报到位。 */
            for (k = 0U; k <= lag_ticks; ++k) {
                vx_q[k] = 0.0f;
                vy_q[k] = 0.0f;
            }
            arrived = 1U;
            last_vx = 0.0f;
            ++stops;
            {
                float best = 1.0f;
                uint8_t i;
                for (i = 0U; i < LINE_STOP_COUNT; ++i) {
                    float e = fabsf(bar_y - s_cross_y[i]);
                    if (e < best) { best = e; }
                }
                if (best * 1000.0f > max_stop_err_mm) { max_stop_err_mm = best * 1000.0f; }
            }
        } else if (out.type == LF_CMD_STOP) {
            for (k = 0U; k <= lag_ticks; ++k) { vx_q[k] = 0.0f; vy_q[k] = 0.0f; }
        }
        if ((s_lt.state == LT_STATE_DONE) || (s_lt.state == LT_STATE_FAULT)) {
            break;
        }

        car_x += vx_q[lag_ticks] * 0.005f;
        car_y += vy_q[lag_ticks] * 0.005f;

        if (s_lt.state == LT_STATE_RUN) {
            float e = fabsf(line_path_x(car_y + LINE_BAR_AHEAD_M) - car_x) * 1000.0f;
            if (e > max_err_mm) { max_err_mm = e; max_err_bar_y = car_y + LINE_BAR_AHEAD_M; }
            drive_time_s += 0.005f;
        }
    }
    printf("  [%s] stops=%u fault=%u max_line_err=%.1f mm @bar_y=%.3f stop_err=%.1f mm "
           "drive=%.2f s sum|dvx|=%.2f m/s\n",
           name, (unsigned)stops, (unsigned)s_lt.fault, (double)max_err_mm,
           (double)max_err_bar_y, (double)max_stop_err_mm, (double)drive_time_s,
           (double)sum_dvx);
    CHECK(s_lt.state == LT_STATE_DONE);
    CHECK(stops == LINE_TRACK_STOP_COUNT);
    /* 最大偏差出现在 S 线末端接直线的折角（y≈2.08）：仿真里是硬折角，比实地更苛刻。
     * 最外探头在 ±40 mm，线半宽 12.5 mm → 偏差 ≤ 45 mm 时线仍在探头下，不丢线。 */
    CHECK(max_err_mm <= 45.0f);
    CHECK(s_lt.fault == LT_FAULT_NONE);
    CHECK(max_stop_err_mm <= 12.0f);   /* 停在 20 mm 宽横线上 */
}

static void test_closed_loop(void)
{
    run_closed_loop("closed_loop_ideal", 0U);
    run_closed_loop("closed_loop_lag_20ms", 4U);
    run_closed_loop("closed_loop_lag_35ms", 7U);
}

int main(void)
{
    test_warmup();
    test_lateral();
    test_cross_and_rearm();
    test_faults();
    test_closed_loop();

    printf("%u cases, %u assertions, %u failures\n", s_cases, s_assertions, s_failures);
    return (s_failures == 0U) ? 0 : 1;
}
