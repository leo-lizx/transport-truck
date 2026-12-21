/* 真实 0x12 解析器、任务逻辑、硬件胶水和 line_track；仅替代板级依赖。 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app_mission.h"
#include "config/configLine.h"
#include "stepper_profile.h"
#include "config/configMission.h"
#include "mission_log.h"

static int cases, assertions;
#define CHECK(expr) do { ++assertions; if (!(expr)) { \
    printf("FAIL line %d: %s\n", __LINE__, #expr); exit(1); } } while (0)
#define NEAR(a,b) CHECK(fabsf((a) - (b)) < 0.01f)

/* SDK 头依赖 Cortex-M。保留协议实现和真实数据类型的位宽。 */
#define CHASSIS_CTRL_H
typedef uint8_t uint8;
typedef int16_t int16;
typedef uint16_t uint16;
typedef uint32_t uint32;
#define __DMB() ((void)0)
enum { UART_1 = 1, UART_4 = 4, UART4_TX_C16 = 16, UART4_RX_C17 = 17 };
#define D4 ((gpio_pin_enum)(32 * 3 + 4)) /* 共用的 GPIO 桩只声明了四个按键 */
static void uart_write_buffer(int id, uint8 *p, uint32 len)
{
    (void)id; (void)p; (void)len;
    CHECK(0);   /* 任务全程单向接收 */
}
#include "app_link.c"

typedef struct { float x_m, y_m, yaw_deg; } chassis_pose_t;
static struct {
    chassis_pose_t pose;
    float vx, vy, servo, pins, lips[32], angles[20];
    unsigned pin_steps;
    uint8_t center_pressed, center_ready;
    int32_t pos, dir;
    stepper_profile_t profile;
    double next_step_s;
    unsigned busy, rotating, nlip, nservo, pumps, releases, turns;
    unsigned fixes, moves, braking, reads, overlap, brake_ticks;
    float target_x, target_y, peak;
    uint8_t fail_read, miss_cross;
    uint8_t hit, pump, valve, ready, arrived, start_pressed, key_ready, switch_stuck;
    uint8_t allow_suction_travel;
} sim;

static void uart_init(int id, uint32_t baud, int tx, int rx)
{
    CHECK(id == 4 && tx == 16 && rx == 17 && baud == 115200U);
}
static void uart_rx_interrupt(int id, unsigned on) { CHECK(id == 4 && on); }
static chassis_pose_t chassis_ctrl_get_pose(void) { return sim.pose; }
static uint8_t chassis_ctrl_is_arrived(void) { return sim.arrived; }
static void chassis_ctrl_stop(void) { sim.vx = sim.vy = 0.0f; sim.arrived = 1U; }
static void chassis_ctrl_get_odom_velocity_global_mps(float *vx, float *vy)
{
    *vx = sim.vx;
    *vy = sim.vy;
}
#if MISSION_LOG_ENABLE
static void chassis_ctrl_get_wheel_feedback_snapshot(float wheel[4])
{
    wheel[0] = wheel[3] = sim.vy - sim.vx;
    wheel[1] = wheel[2] = sim.vy + sim.vx;
}
#endif
static void chassis_ctrl_set_body_velocity(float x, float y, float yaw)
{
    float a = sim.pose.yaw_deg * 0.01745329252f;
    NEAR(yaw, sim.pose.yaw_deg);
    sim.arrived = 0U;
    sim.peak = fmaxf(sim.peak, sqrtf(x*x + y*y));
    if (sim.busy) {
        CHECK(sim.ready && sim.dir == 1);
        CHECK(sim.allow_suction_travel || (!sim.pump && !sim.valve));
        ++sim.overlap;
    }
    sim.vx = x * cosf(a) + y * sinf(a);
    sim.vy = -x * sinf(a) + y * cosf(a);
}
static void chassis_ctrl_hold_yaw(float yaw) { NEAR(yaw, 0.0f); }
static void chassis_ctrl_set_pose(float x, float y, float yaw)
{
    NEAR(yaw, sim.pose.yaw_deg);
    if (!sim.fixes) {
        NEAR(y, LINE_TRACK_START_BAR_AT_BLUE ? -LINE_BAR_AHEAD_M : 0.0f);
        NEAR(sim.servo, 30.5f);
        CHECK(!sim.busy && !sim.pump && sim.ready);
        NEAR((float)sim.pos / STEPPER_STEPS_PER_MM, MISSION_DOWN_MM(130.0f));
    }
    ++sim.fixes;
    sim.pose.x_m = x;
    sim.pose.y_m = y;
}
static void chassis_ctrl_move_to_m_direct_yaw(float x, float y, float yaw)
{
    CHECK(!sim.braking);
    CHECK(sim.allow_suction_travel || (!sim.pump && !sim.valve));
    NEAR(yaw, 0.0f);
    sim.vx = sim.vy = 0.0f;
    sim.arrived = 0U;
    sim.target_x = x;
    sim.target_y = y;
    sim.braking = sim.brake_ticks ? sim.brake_ticks : 8U;
    ++sim.moves;
}
static void chassis_ctrl_rotate_by_deg(float angle)
{
    NEAR(angle, sim.center_ready ? -59.5f : 59.5f);
    sim.pose.yaw_deg += angle;
    sim.arrived = 0U;
    sim.rotating = 4U;
    ++sim.turns;
}
static void chassis_ctrl_rotate_to_deg(float angle)
{
    NEAR(angle, -90.0f);
    CHECK(!sim.pump && !sim.valve && !sim.busy && sim.turns == 1U);
    NEAR(sim.servo, 85.0f);
    NEAR(sim.pins, 124.85f);
    sim.pose.yaw_deg = angle;
    sim.arrived = 0U;
    sim.rotating = 4U;
    ++sim.turns;
}
#include "app_line_track.c"
#include "app_mission.c"

void gpio_init(gpio_pin_enum pin, gpio_dir_enum dir, uint8_t value, uint32_t pinconf)
{
    CHECK((pin == C15 || pin == C12) && dir == GPI && value == GPIO_HIGH && pinconf == GPI_PULL_UP);
    if (pin == C12) { sim.center_ready = 1U; }
    else { sim.key_ready = 1U; }
}

uint8_t gpio_get_level(gpio_pin_enum pin)
{
    if (pin == D4) { return sim.switch_stuck || sim.pos <= 0 ? GPIO_LOW : GPIO_HIGH; }
    if (pin == C12) {
        CHECK(sim.center_ready && s_mission.state == MS_DONE);
        return sim.center_pressed ? GPIO_LOW : GPIO_HIGH;
    }
    CHECK(sim.key_ready && pin == C15);
    CHECK(s_mission.mode == MISSION_RIGHT_DROP_TEST || s_mission.state == MS_DONE);
    return sim.start_pressed ? GPIO_LOW : GPIO_HIGH;
}

/* 与 tests/line 共用场地 S 线函数。由真实速度指令积分到探头位置再生成读数。 */
static const float cross_y[] = LINE_CROSS_FIELD_Y_M_INIT;
void line_ir8_init(void) { CHECK(s_mission.mode != MISSION_RIGHT_DROP_TEST); }
uint8_t line_ir8_read(uint8_t *raw)
{
    CHECK(s_mission.mode != MISSION_RIGHT_DROP_TEST);
    float y = sim.pose.y_m + LINE_START_BAR_FIELD_Y_M;
    if (s_mission.mode == MISSION_COMPETITION) {
        y = sim.fixes ? sim.pose.y_m + LINE_BAR_AHEAD_M :
                        (LINE_TRACK_START_BAR_AT_BLUE ? 0.0f : LINE_BAR_AHEAD_M);
    }
    float dx = (line_path_x(y) - sim.pose.x_m) * 1000.0f;
    unsigned i;
    ++sim.reads;
    if (sim.fail_read) { return 0U; }
    *raw = 0xFFU;
    for (i = 0; i < LINE_SENSOR_COUNT; ++i) {
        float x = (3.5f - (float)i) * LINE_SENSOR_PITCH_MM * LINE_SENSOR_DIR;
        unsigned j;
        /* 比赛场地纵线宽 20 mm，横线长 120 mm。横向偏离时不能直接伪造全黑。 */
        if (fabsf(x - dx) <= 10.0f) { *raw &= (uint8_t)~(0x80U >> i); }
        for (j = 0; j < LINE_STOP_COUNT; ++j) {
            if (j + 1U != sim.miss_cross && fabsf(y - cross_y[j]) <= 0.010f &&
                fabsf(sim.pose.x_m + x * 0.001f - line_path_x(cross_y[j])) <= 0.060f) {
                *raw &= (uint8_t)~(0x80U >> i);
            }
        }
    }
    return 1U;
}
void suction_init(void) {}
void suction_set(uint8_t pump, uint8_t valve)
{
    CHECK(!(pump && valve));
    sim.pump = pump;
    sim.valve = valve;
    sim.pumps += pump;
    sim.releases += valve;
}
void stepper_init(void) { sim.pos = 1500; }
uint8_t stepper_is_busy(void) { return (uint8_t)(sim.busy != 0U); }
int32_t stepper_get_position(void) { return sim.pos; }
void stepper_set_position(int32_t steps)
{
    CHECK(sim.hit && steps == 0);
    sim.pos = steps;
    sim.ready = 1U;
}
uint8_t stepper_home_hit(void) { return sim.hit; }
void stepper_stop(void) { sim.busy = 0U; }
uint8_t stepper_move(int32_t delta, float speed, float accel)
{
    CHECK(!sim.busy && speed > 0 && accel > 0);
    CHECK(speed <= STEPPER_DRIVER_MAX_HZ);
    if (s_mission.state == MS_HOME_FAST) {
        NEAR(accel / STEPPER_STEPS_PER_MM, 400.0f);
        NEAR(speed / STEPPER_STEPS_PER_MM, 25.0f);
    } else if (s_mission.state == MS_HOME_BACKOFF || s_mission.state == MS_HOME_SLOW ||
               s_mission.state == MS_READY) {
        NEAR(accel / STEPPER_STEPS_PER_MM, 400.0f);
        NEAR(speed / STEPPER_STEPS_PER_MM, 2.0f);
    } else {
        NEAR(speed / STEPPER_STEPS_PER_MM, s_mission.mode == MISSION_COMPETITION ? 135.0f : 60.0f);
        NEAR(accel / STEPPER_STEPS_PER_MM, s_mission.mode == MISSION_COMPETITION ? 550.0f : 400.0f);
    }
    if (sim.ready) {
        CHECK(sim.nlip < 32U);
        sim.lips[sim.nlip++] = MISSION_DOWN_MM((float)(sim.pos + delta) / STEPPER_STEPS_PER_MM);
    }
    if (!delta) { return 1U; }  /* 浮点微调可能取整为 0，驱动不启动。 */
    sim.dir = delta > 0 ? 1 : -1;
    sim.hit = 0U;
    stepper_profile_start(&sim.profile, (uint32_t)abs(delta),
                          STEPPER_START_SPEED_MMPS * STEPPER_STEPS_PER_MM, speed, accel);
    sim.next_step_s = 1.0 / stepper_profile_next(&sim.profile);
    sim.busy = 1U;
    return 1U;
}

/* lips 记录指令目标，pos 只随已完成的微步变化，才能检验下降途中的泵阀时序。 */
static void advance_stepper(void)
{
    if (!sim.busy) { return; }
    sim.next_step_s -= MISSION_TASK_MS * 0.001;
    while (sim.next_step_s <= 0.0) {
        sim.pos += sim.dir;
        sim.hit = (uint8_t)(sim.pos <= 0);
        if (sim.hit || !sim.profile.remaining) {
            sim.busy = 0U;
            break;
        }
        sim.next_step_s += 1.0 / stepper_profile_next(&sim.profile);
    }
}

void servo_set_angle(float deg)
{
    CHECK(sim.ready && !sim.busy);
    CHECK(MISSION_DOWN_MM((float)sim.pos / STEPPER_STEPS_PER_MM) >= MISSION_SAFE_LIP_MM);
    if (sim.nservo > 0U) {
        const float step = fabsf(deg - sim.servo);
        const float left = fabsf(s_servo_tgt_deg - sim.servo);
        CHECK(step <= MISSION_SERVO_SLEW_DPS * 0.005f + 0.001f);
        if (s_mission.state == MS_TURN_UNLOAD) {
            CHECK(step <= MISSION_UNLOAD_SERVO_SLEW_DPS * 0.005f + 0.001f);
            CHECK(fabsf(s_servo_tgt_deg - deg) < left);
        } else {
            NEAR(step, fminf(left, MISSION_SERVO_SLEW_DPS * 0.005f));
        }
    }
    sim.servo = deg;
    /* 末段缓停可能只剩不足 0.001°，只统计斜坡最终发出的目标角。 */
    if (deg == s_servo_tgt_deg) {
        CHECK(sim.nservo < 20U);
        sim.angles[sim.nservo++] = deg;
    }
}
void servo_init(float deg) { CHECK(sim.nservo == 0U); servo_set_angle(deg); }

void unload_servo_init(void)
{
    CHECK(s_mission.mode == MISSION_COMPETITION);
    sim.pins = 124.85f;
}

void unload_servo_set_angle(float deg)
{
    CHECK(!sim.busy && !sim.pump && !sim.valve && !sim.vx && !sim.vy && !sim.rotating);
    CHECK(deg >= 55.15f && deg <= 124.85f);
    if (s_mission.state != MS_DONE) {
        NEAR(sim.pose.yaw_deg, -90.0f);
        NEAR(sim.servo, 85.0f);
        CHECK(deg < sim.pins && sim.pins - deg <= 6.001f);
    }
    ++sim.pin_steps;
    sim.pins = deg;
}

static void feed(const uint8_t *p, size_t n, int map)
{
    size_t i;
    for (i = 0; i < n; ++i) {
        if (map) { app_link_isr_feed_map_byte(p[i]); }
        else { app_link_isr_feed_class_byte(p[i]); }
    }
}

static void camera_xy(uint8_t seq, uint8_t flags, int16_t x, int16_t y, uint8_t area)
{
    uint8_t p[] = {0xAA,0x55,0x12,8,seq,flags,(uint8_t)x,(uint8_t)((uint16_t)x >> 8),
                   (uint8_t)y,(uint8_t)((uint16_t)y >> 8),0,area,0};
    p[10] = area ? 90U : 0U;
    p[12] = app_link_compute_crc8(p+2, 10);
    feed(p, sizeof(p), 1);
}

static void camera(uint8_t seq, uint8_t flags, int16_t x)
{
    camera_xy(seq, flags, x, 0, 1U);
}

static void test_link(void)
{
    /* vision/test_vision_protocol.py 已知向量。CRC 不由被测代码生成。 */
    uint8_t p[] = {0xAA,0x55,0x12,8,0x2A,7,0x83,0xFF,0x54,1,92,100,0xEA};
    app_link_block_offset_snapshot_t v;
    ++cases;
    memset(&sim, 0, sizeof(sim));
    app_mission_init(MISSION_PICK_TEST);
    app_link_get_block_offset_snapshot(&v);
    CHECK(!v.valid);
    feed(p, sizeof(p), 0);
    CHECK(g_link_class_stats.frames_unknown_type == 1U);
    app_link_tick(15U);
    feed(p, sizeof(p), 1);
    app_link_get_block_offset_snapshot(&v);
    CHECK(v.valid && v.stamp_ms == 15U && v.frame_id == 1U);
    CHECK(v.seq == 42U && v.flags == 7U && v.ex_0p1 == -125 && v.ey_0p1 == 340);
    CHECK(v.conf == 92U && v.area_div8 == 100U);
    app_mission_task();
    NEAR(g_mission_debug.vis_ex_mm, -12.5f);
    NEAR(g_mission_debug.vis_ey_mm, 34.0f);
    CHECK(g_mission_debug.vis_in_pick_roi && g_mission_debug.vis_found && g_mission_debug.vis_mm_valid);
    ++p[12];
    feed(p, sizeof(p), 1);
    p[10] = 101U;
    p[12] = app_link_compute_crc8(p+2, 10);
    feed(p, sizeof(p), 1);
    p[3] = 7U;
    p[11] = app_link_compute_crc8(p+2, 9);
    feed(p, sizeof(p)-1U, 1);
    app_link_get_block_offset_snapshot(&v);
    CHECK(v.frame_id == 1U && g_link_map_stats.frames_ok == 1U);
    {
        app_link_box_class_snapshot_t old;
        uint8_t cls[] = {0xAA,0x55,0x02,5,0,3,17,1,96,0};
        cls[9] = app_link_compute_crc8(cls + 2, 7U);
        feed(cls, sizeof(cls), 0);
        app_link_get_box_class_snapshot(&old);
        CHECK(old.valid && old.vision_seq == 17U && old.class_id == 3U);
        camera(43U, 3U, -32768);
        app_link_get_block_offset_snapshot(&v);
        CHECK(v.frame_id == 2U && v.ex_0p1 == -32768 && v.seq == 43U);
        app_link_get_box_class_snapshot(&old);
        CHECK(old.frame_id == 1U && old.vision_seq == 17U);
        app_link_tick(150U);
        app_mission_task();
        CHECK(!g_mission_debug.vis_found);
    }
    CHECK(g_link_map_stats.frames_crc_err == 1U && g_link_map_stats.frames_len_err == 2U);
    app_link_init();
    app_link_get_block_offset_snapshot(&v);
    CHECK(!v.valid);
}


/* 用真实毫秒时基和 UART4 (P5) 接收路径驱动应用。底盘理想跟随，转向桩只模拟到位信号。 */
enum { NORMAL, EMPTY_ONCE, EMPTY_TWICE, MISS_FIRST, MISS_FIFTH, VERIFY_LOST, VERIFY_SHORT,
       MISS_CROSS2, MISS_CROSS5, SLOW_BRAKE, OFFSET_BLOCKS, EMPTY_VIEW };

static void trip(mission_mode_t mode, int scenario)
{
    const int direct = (mode == MISSION_RIGHT_DROP_TEST);
    const int competition = (mode == MISSION_COMPETITION);
    unsigned i, station_count, attempts = 0U, missed_station = 0U;
    uint8_t seq = 245U;
    float fifth_x = 0.0f, fifth_y = 0.0f;
    float reach_y = 0.0f;
    float goal_x = 0.0f, goal_y = 0.0f;
    float dock_x = 0.0f, dock_y = 0.0f, exit_x = 0.0f, exit_y = 0.0f;
    unsigned arrived_ms = 0U, opened_ms = 0U;
    unsigned pump_ms = 0, release_ms = 0, press_ms = 0, bin_ms = 0;
    unsigned retreat_ms = 0U, bridge_ms = 0U, top_ms = 0U, landed_ms = 0U;
    unsigned turn_ms = 0U, at_angle_ms = 0U, bin_at_target_ms = 0U;
    unsigned start_ms = 0U, overlap_turns = 0U, line_ticks = 0U, moving_releases = 0U;
    const float drop_cfg[] = MISSION_DROP_LIPS_MM;
    const float lip[] = {drop_cfg[0], drop_cfg[0], drop_cfg[1], drop_cfg[1], drop_cfg[2]};
    const float pick[] = {
        MISSION_SERVO_PICK_RIGHT_DEG, MISSION_SERVO_PICK_LEFT_DEG,
        MISSION_SERVO_PICK_RIGHT_DEG, MISSION_SERVO_PICK_LEFT_DEG,
        MISSION_SERVO_PICK_RIGHT_DEG
    };
    const float race_pick[] = {30.5f, 140.5f, 30.5f, 140.5f, 145.0f};
    const float single_bin[] = {85.0f, 85.0f, 85.0f, 85.0f, 85.0f};
    const float dual_bin[] = {
        MISSION_SERVO_BIN_RIGHT_DEG, MISSION_SERVO_BIN_LEFT_DEG,
        MISSION_SERVO_BIN_RIGHT_DEG, MISSION_SERVO_BIN_LEFT_DEG,
        MISSION_SERVO_BIN_RIGHT_DEG
    };
    const float *bin = competition ? single_bin : dual_bin;
    const float test_bin_deg = (MISSION_DROP_TEST_MODE == MISSION_DROP_RIGHT) ? 85.0f :
                               ((MISSION_DROP_TEST_MODE == MISSION_DROP_LEFT) ?
                                MISSION_SERVO_BIN_LEFT_DEG : MISSION_SERVO_BIN_RIGHT_DEG);
    ++cases;
    memset(&sim, 0, sizeof(sim));
    app_mission_init(mode);
    sim.allow_suction_travel = (uint8_t)competition;
    if (scenario == MISS_CROSS2) { sim.miss_cross = 2U; }
    if (scenario == MISS_CROSS5) { sim.miss_cross = 5U; }
    if (scenario == SLOW_BRAKE) { sim.brake_ticks = 280U; }
    if (scenario == MISS_FIRST) { missed_station = s_mission.station; }
    if (scenario == MISS_FIFTH) { missed_station = 5U; }
    CHECK(sim.key_ready == (direct || competition) && sim.center_ready == competition);
    if (competition) { NEAR(sim.pins, 124.85f); }
    station_count = (mode == MISSION_COMPETITION) ? 5U :
                    ((mode == MISSION_LINK_TEST) ? MISSION_LINK_TEST_STATIONS : 1U);
    for (i = 1U; i <= 100000U; ++i) {
        mission_state_t before = s_mission.state;
        mission_stow_phase_t before_stow = s_mission.stow_phase;
        unsigned now = i * 5U;
        app_link_tick(5U);
        if (direct) {
            /* 上电按住、松手、短毛刺均不能启动。最后一次正常按键后一直按住。 */
            sim.start_pressed = (uint8_t)(now < 2400U || (now >= 2450U && now < 2460U) || now >= 2600U);
        }
        advance_stepper();
        if (competition && (before == MS_TRACK || before == MS_TRACK_TURN || before == MS_STOW)) {
            ++line_ticks;
        }
        if (competition && before == MS_STOW) {
            if (!s_mission.stow_departed) { CHECK(!sim.vx && !sim.vy); }
            if (s_mission.station == 5U) {
                CHECK(!s_mission.stow_departed && !sim.vx && !sim.vy);
            }
        }
        if (competition && (before == MS_TRACK || before == MS_TRACK_TURN)) {
            unsigned s = s_mission.station;
            CHECK(!sim.pump && !sim.valve);
            if (before == MS_TRACK_TURN) {
                CHECK(s >= 2U && s <= 4U && !sim.busy);
                NEAR(s_servo_tgt_deg, race_pick[s - 1U]);
                if (sim.vy > 0.0f && sim.servo != s_servo_tgt_deg) { ++overlap_turns; }
            }
            if (sim.busy) {
                CHECK(s >= 2U && s <= 4U && sim.dir == 1);
                NEAR(sim.servo, race_pick[s - 1U]);
                NEAR(sim.lips[sim.nlip-1U], 130.0f);
            }
            if (s == 5U) {
                CHECK(!sim.busy);
                NEAR(sim.lips[sim.nlip-1U], 185.0f);
            }
        }
        if (competition && before == MS_STOW && before_stow == STOW_BIN_TURN &&
            sim.servo == MISSION_SINGLE_BIN_DEG && !bin_at_target_ms) {
            bin_at_target_ms = now;
        }
        if (competition && before == MS_STOW &&
            (before_stow == STOW_BIN_TURN || before_stow == STOW_NEXT_TURN) &&
            sim.vy > 0.0f && sim.servo != s_servo_tgt_deg) {
            ++overlap_turns;
        }
        if (before == MS_RELEASE && !s_mission.unloading && (competition || s_mission.station == 5U)) {
            CHECK(!sim.vx && !sim.vy && !sim.busy && !sim.pump && sim.valve);
            NEAR(sim.servo, bin[s_mission.station - 1U]);
        }
        if (before == MS_RETREAT) {
            CHECK(!sim.busy && !sim.pump && !sim.valve && !s_mission.unloading);
            NEAR(sim.servo, missed_station == 5U ?
                 MISSION_SERVO_PICK_RIGHT_DEG : MISSION_SERVO_BIN_RIGHT_DEG);
        }
        if (s_mission.unloading && before == MS_HOLD) {
            CHECK(sim.pump && !sim.valve && !sim.busy && !sim.vx && !sim.vy);
            NEAR(sim.servo, 85.5f);
            NEAR((float)sim.pos / STEPPER_STEPS_PER_MM, 46.0f);
        }
        if (s_mission.unloading && before == MS_LIFT) {
            CHECK(sim.pump && !sim.valve && !sim.vx && !sim.vy);
            NEAR(sim.servo, MISSION_SERVO_CENTER_DEG);
            if (!sim.busy) {
                CHECK(sim.pos == (int32_t)ceilf(STEPPER_SOFT_MIN_MM * STEPPER_STEPS_PER_MM));
                top_ms = now;
            }
        }
        if (before == MS_UNLOAD_TOP || before == MS_TURN_UNLOAD) {
            CHECK(sim.pump && !sim.valve && !sim.busy && !sim.vx && !sim.vy);
            CHECK(sim.pos == (int32_t)ceilf(STEPPER_SOFT_MIN_MM * STEPPER_STEPS_PER_MM));
            if (before == MS_UNLOAD_TOP) { NEAR(sim.servo, MISSION_SERVO_CENTER_DEG); }
        }
        if (s_mission.unloading && (before == MS_DROP || before == MS_RELEASE)) {
            CHECK(sim.pump == (before == MS_DROP) && sim.valve == (before == MS_RELEASE));
            if (!sim.busy && !landed_ms) {
                landed_ms = now;
                NEAR((float)sim.pos / STEPPER_STEPS_PER_MM, MISSION_DOWN_MM(MISSION_UNLOAD_LIP_MM));
            }
        }
        if (sim.rotating && --sim.rotating == 0U) { sim.arrived = 1U; }
        if (sim.braking) {
            float y = cross_y[sim.moves - 1U] + (sim.moves == 5U ? 0.0f : 0.075f);
            CHECK(!sim.arrived && (before == MS_TRACK || before == MS_TRACK_TURN ||
                                    before == MS_STOW));
            CHECK(sim.moves == s_mission.track.station);
            CHECK(fabsf(sim.target_y + LINE_BAR_AHEAD_M - y) < 0.0001f);
            CHECK(fabsf(sim.target_x - line_path_x(y)) < 0.0001f);
            if (--sim.braking == 0U) {
                sim.pose.x_m = sim.target_x;
                sim.pose.y_m = sim.target_y;
                sim.arrived = 1U;
            }
        }
        sim.pose.x_m += sim.vx * 0.005f;
        sim.pose.y_m += sim.vy * 0.005f;
        if (competition && !start_ms && sim.vy >= MISSION_STOPPED_MPS) { start_ms = now; }
        if ((i % 8U) == 0U) {
            if (before == MS_VERIFY) {
                if (scenario == VERIFY_SHORT) {
                    if (s_mission.frames < 2U) { camera(++seq, 7U, 0); }
                } else if (scenario != VERIFY_LOST) {
                    int empty = scenario == EMPTY_TWICE || (scenario == EMPTY_ONCE && !s_mission.retry);
                    camera(++seq, (uint8_t)(empty ? 7U : 0U), 0);
                }
            } else if (scenario == OFFSET_BLOCKS) {
                /* 以场地坐标生成相机偏差，修正后从实际停车点离站，不重置成理论吸点。 */
                float dx = (goal_x - sim.pose.x_m) * 1000.0f;
                float dy = (goal_y - sim.pose.y_m) * 1000.0f;
                float sg = s_mission.station == 5U ? 0.0f :
                           ((s_mission.station & 1U) ? -0.819152f : 0.819152f);
                float cg = s_mission.station == 5U ? 1.0f : 0.573576f;
                if (before == MS_ALIGN || before == MS_PULSE || before == MS_PAUSE) {
                    camera_xy(++seq, 7U, (int16_t)roundf((dx*sg + dy*cg)*10.0f),
                              (int16_t)roundf((dx*cg - dy*sg)*10.0f), 100U);
                } else {
                    camera(++seq, 7U, 0);
                }
            } else if (competition && (!s_mission.track.station || scenario == EMPTY_VIEW)) {
                /* 没有识别到物块，OpenART 仍发送 flags=0 的 0x12 帧。 */
                camera_xy(++seq, 0U, 0, 0, 0U);
            } else if (s_mission.station != missed_station) {
                /* 转仓后模拟视野变化，检查吸取瞬间的残差是否保留。 */
                camera(++seq, 7U, direct ? (sim.pumps ? 200 : 10) : 0);
            }
        }
        if (competition && (before == MS_PAUSE || before == MS_OBSERVE)) {
            CHECK(!sim.vx && !sim.vy && !sim.braking);
        }
        app_mission_task();
        if (competition) {
            CHECK(!s_mission.unloading && s_mission.state != MS_RETREAT);
            if (s_mission.state == MS_STOW && before == MS_HOLD) {
                CHECK(now - press_ms == 250U && sim.pump && !sim.valve);
                NEAR(sim.lips[sim.nlip-1U], 185.0f);
            }
            if (before == MS_STOW && before_stow == STOW_BIN_SETTLE &&
                s_mission.stow_phase == STOW_RELEASE) {
                CHECK(bin_at_target_ms && now - bin_at_target_ms == 100U);
                CHECK(!sim.pump && sim.valve && !sim.busy);
                NEAR(sim.servo, MISSION_SINGLE_BIN_DEG);
                NEAR(sim.lips[sim.nlip-1U], 185.0f);
                if (sim.vx != 0.0f || sim.vy != 0.0f) { ++moving_releases; }
                bin_at_target_ms = 0U;
                release_ms = now;
            }
            if (before == MS_STOW && before_stow == STOW_RELEASE &&
                (s_mission.state != MS_STOW || s_mission.stow_phase != STOW_RELEASE)) {
                CHECK(release_ms && now - release_ms == MISSION_COMPETITION_RELEASE_MS);
                CHECK(!sim.pump && !sim.valve);
                release_ms = 0U;
            }
            if (s_mission.state == MS_BIN_PARK && before != MS_BIN_PARK) {
                CHECK(!sim.busy && !sim.pump && !sim.valve && !sim.vx && !sim.vy);
                int nominal = (missed_station == 5U || scenario == EMPTY_VIEW);
                CHECK(before == (nominal ? MS_SKIP : MS_STOW));
                dock_x = (nominal ? 0.0f : sim.pose.x_m) - 0.0675f;
                dock_y = (nominal ? 2.3006f : sim.pose.y_m) + 0.0244f;
            }
            if (before == MS_BIN_APPROACH && !sim.vx && !sim.vy && !arrived_ms) { arrived_ms = now; }
            if (before == MS_BIN_OPEN) {
                CHECK(arrived_ms && now - arrived_ms >= 150U);
                CHECK(fabsf(sim.pose.x_m - dock_x) <= 0.0025f);
                CHECK(fabsf(sim.pose.y_m - dock_y) <= 0.0025f);
                if (sim.pins == 55.15f && !opened_ms) { opened_ms = now; }
            }
            if (before == MS_BIN_LAND) {
                CHECK(!sim.vx && !sim.vy && sim.pin_steps == 12U);
                exit_x = sim.pose.x_m;
                exit_y = sim.pose.y_m;
            }
            if (before == MS_BIN_EXIT) {
                CHECK(opened_ms && now - opened_ms >= 300U && sim.pins == 55.15f);
                CHECK(sim.vx >= 0.0f && fabsf(sim.vy) < 0.00001f);
                /* 退车中按住按键，一直到完赛也不应触发。 */
                sim.start_pressed = sim.center_pressed = 1U;
            }
            CHECK(sim.reads == line_ticks);
            CHECK(g_mission_debug.run_ms == (start_ms ? now - start_ms : 0U));
            CHECK(s_mission.state != MS_VERIFY && s_mission.state != MS_ADVANCE);
            CHECK(s_mission.state != MS_DROP || s_mission.unloading);
            if (s_mission.state == MS_TURN_BIN) {
                CHECK(sim.pump && !sim.valve && !sim.busy && !sim.vx && !sim.vy);
                if (!bin_at_target_ms && sim.servo == bin[s_mission.station - 1U]) {
                    bin_at_target_ms = now;
                }
            }
        }
        if (s_mission.state == MS_TURN_UNLOAD && !at_angle_ms && sim.servo == MISSION_SERVO_UNLOAD_DEG) {
            at_angle_ms = now;
        }
        if (before == s_mission.state) { continue; }
        if (s_mission.state == MS_ALIGN) {
            /* 首次观察和补吸共用棋盘格高度。绝对位置从慢碰限位定零处算起。 */
            NEAR(sim.lips[sim.nlip-1U], 130.0f);
            NEAR(g_mission_debug.down_mm, 57.0f);
            CHECK(sim.pos == 7600 && !sim.busy);
            if (competition) {
                CHECK(sim.moves == s_mission.station && !sim.braking);
                CHECK(before == MS_OBSERVE && !sim.vx && !sim.vy);
                NEAR(sim.servo, race_pick[s_mission.station - 1U]);
                if (scenario == OFFSET_BLOCKS && before == MS_OBSERVE) {
                    int fifth = s_mission.station == 5U;
                    goal_x = sim.pose.x_m + (fifth ? -0.008f :
                            ((s_mission.station & 1U) ? -0.0029f : 0.0029f));
                    goal_y = sim.pose.y_m + (fifth ? 0.014f : -0.01164f);
                }
            }
            if (s_mission.station == 5U) {
                NEAR(sim.pose.yaw_deg, competition ? -59.5f : 59.5f);
                NEAR(sim.servo, competition ? 145.0f : 26.0f);
            }
        }
        if (direct) {
            const int drop5 = (MISSION_DROP_TEST_MODE == MISSION_DROP_STATION5 ||
                               MISSION_DROP_TEST_MODE == MISSION_DROP_UNLOAD);
            const int drop_unload = (MISSION_DROP_TEST_MODE == MISSION_DROP_UNLOAD);
            const float exp_pick = drop5 ? MISSION_SERVO_PICK_RIGHT_DEG :
                                   ((MISSION_DROP_TEST_MODE == MISSION_DROP_LEFT) ?
                                    MISSION_LEFT_TEST_PICK_DEG : MISSION_RIGHT_TEST_PICK_DEG);
            if (s_mission.state == MS_HOME_FAST) { CHECK(now >= 2620U && now < 2640U); }
            CHECK(s_mission.state != MS_TRACK && s_mission.state != MS_ADVANCE);
            CHECK(s_mission.state != MS_VERIFY && (drop_unload || s_mission.state != MS_DROP));
            if (s_mission.state == MS_TURN_PICK) {
                CHECK(sim.ready && !sim.busy && sim.nservo == 1U);
                NEAR(sim.angles[0], exp_pick);
            }
            if (s_mission.state == MS_TURN_BIN) {
                CHECK(before == MS_LIFT && !sim.busy && sim.pump && !sim.valve);
                NEAR(sim.lips[sim.nlip-1U], 185.0f);
                bin_ms = now;
            }
        }
        if (s_mission.state == MS_CROSS_STOP) {
            if (competition) { CHECK(s_mission.station == 5U); }
            NEAR(sim.pose.y_m + (competition ? LINE_BAR_AHEAD_M : LINE_START_BAR_FIELD_Y_M),
                 cross_y[s_mission.station - 1U]);
            if (s_mission.station == 5U) { fifth_y = sim.pose.y_m; fifth_x = sim.pose.x_m; }
        }
        if (before == MS_ADVANCE) {
            CHECK(fabsf(sim.pose.y_m - s_mission.start_y_m - 0.075f) < 0.001f);
        }
        if (before == MS_FORWARD_FIFTH) {
            reach_y = sim.pose.y_m;
            CHECK(fabsf(reach_y - fifth_y - MISSION_STATION5_ADVANCE_M) < 0.002f);
            NEAR(sim.pose.x_m, fifth_x);
        }
        if (s_mission.state == MS_RETREAT) {
            if (scenario == OFFSET_BLOCKS) {
                fifth_x = sim.pose.x_m;
                reach_y = sim.pose.y_m;
            }
            CHECK(!retreat_ms && !sim.vx && !sim.vy && !sim.busy && !sim.pump && !sim.valve);
            NEAR(g_mission_debug.down_mm, MISSION_DOWN_MM(MISSION_TRAVEL_LIP_MM));
            retreat_ms = now;
            if (missed_station == 5U) {
                CHECK(before == MS_SKIP && sim.releases == (direct ? 0U : 4U));
            } else {
                CHECK(before == MS_RELEASE);
                CHECK(release_ms && now - release_ms == (competition ? MISSION_COMPETITION_RELEASE_MS : 700U));
            }
        }
        if (before == MS_RETREAT) {
            float a = MISSION_STATION5_YAW_DEG * 0.01745329252f;
            float exp_dx = cosf(a) * MISSION_STATION5_RETREAT_LEFT_M -
                           sinf(a) * MISSION_STATION5_RETREAT_BACK_M;
            float exp_dy = -sinf(a) * MISSION_STATION5_RETREAT_LEFT_M -
                           cosf(a) * MISSION_STATION5_RETREAT_BACK_M;
            CHECK(fabsf((sim.pose.x_m - fifth_x) - exp_dx) < 0.003f);
            CHECK(fabsf((sim.pose.y_m - reach_y) - exp_dy) < 0.003f);
            CHECK(!sim.vx && !sim.vy && !sim.pump && !sim.valve);
            CHECK(s_mission.state == ((direct && MISSION_DROP_TEST_MODE == MISSION_DROP_STATION5)
                                      ? MS_DONE : MS_TURN_BRIDGE));
        }
        if (s_mission.state == MS_TURN_BRIDGE) {
            CHECK(before == MS_RETREAT && retreat_ms && s_mission.unloading && !sim.busy);
            NEAR(g_mission_debug.down_mm, STEPPER_READY_MM);
            NEAR(s_servo_tgt_deg, MISSION_SERVO_CENTER_DEG);
            bridge_ms = now;
        }
        if (s_mission.state == MS_PUMP) {
            CHECK(sim.pump && !sim.valve);
            pump_ms = now;
            if (s_mission.unloading) {
                CHECK(bridge_ms && now - bridge_ms == MISSION_SERVO_SETTLE_MS && !sim.vx && !sim.vy);
                NEAR(sim.servo, MISSION_SERVO_CENTER_DEG);
            } else {
                if (scenario == OFFSET_BLOCKS) {
                    CHECK(fabsf(goal_x - sim.pose.x_m) < 0.0057f);
                    CHECK(fabsf(goal_y - sim.pose.y_m) < 0.0057f);
                    CHECK(!sim.vx && !sim.vy);
                }
                ++attempts;
            }
        }
        if (s_mission.state == MS_PRESS) {
            CHECK(now - pump_ms == (competition ? 20U : 100U) && sim.pump);
            NEAR(sim.lips[sim.nlip-1U], s_mission.unloading ? 141.0f :
                 (s_mission.retry ? 31.0f : 32.0f));
        }
        if (s_mission.state == MS_HOLD) {
            CHECK(before == MS_PRESS && !sim.busy && sim.pump && !sim.valve);
            press_ms = now;
        }
        if (s_mission.state == MS_LIFT) {
            CHECK(now - press_ms == (s_mission.unloading ? 750U : 250U) && sim.pump);
            if (s_mission.unloading && scenario == NORMAL) {
                printf("  bridge: lip %.3f mm, hold %u ms after contact position\n",
                       (double)MISSION_DOWN_MM(g_mission_debug.down_mm), now - press_ms);
            }
            NEAR(sim.lips[sim.nlip-1U], s_mission.unloading ? 186.0f : MISSION_TRAVEL_LIP_MM);
        }
        if (s_mission.state == MS_TURN_UNLOAD) {
            CHECK(top_ms && now - top_ms == 200U && !sim.busy && sim.pump && !sim.valve);
            NEAR(g_mission_debug.down_mm, STEPPER_SOFT_MIN_MM);
            NEAR(s_servo_tgt_deg, MISSION_SERVO_UNLOAD_DEG);
            turn_ms = now;
        }
        if (before == MS_TURN_UNLOAD) {
            CHECK(s_mission.state == MS_DROP && sim.busy && sim.pump && !sim.valve);
            CHECK(at_angle_ms > turn_ms && now - at_angle_ms == MISSION_UNLOAD_SERVO_SETTLE_MS);
            if (scenario == NORMAL) {
                printf("  loaded turn: %u ms to target, %u ms before lowering\n",
                       at_angle_ms - turn_ms, now - at_angle_ms);
            }
        }
        if (s_mission.state == MS_TURN_BIN && scenario == VERIFY_SHORT) {
            CHECK(sim.pump && !sim.valve && sim.pumps == 1U && !s_mission.retry);
        }
        if (s_mission.state == MS_RELEASE) {
            CHECK(!sim.pump && sim.valve);
            if (!s_mission.unloading) { CHECK(!sim.busy); }
            release_ms = now;
            if (competition && !s_mission.unloading) {
                CHECK(before == MS_TURN_BIN && sim.arrived && !sim.vx && !sim.vy);
                CHECK(bin_at_target_ms && now - bin_at_target_ms == 100U);
                bin_at_target_ms = 0U;
                NEAR(sim.servo, bin[s_mission.station - 1U]);
                NEAR(sim.lips[sim.nlip-1U], 185.0f);
            } else if (direct && !s_mission.unloading) {
                CHECK(now - bin_ms >= MISSION_SERVO_SETTLE_MS && !sim.busy);
                NEAR(sim.servo, test_bin_deg);
                NEAR(sim.lips[sim.nlip-1U], 185.0f);
            } else if (s_mission.unloading) {
                CHECK(before == MS_DROP && sim.busy == (MISSION_UNLOAD_RELEASE_LEAD_MS != 0U));
                NEAR(sim.lips[sim.nlip-1U], MISSION_UNLOAD_LIP_MM);
            } else if (scenario == MISS_FIRST && s_mission.station == 3U) {
                NEAR(sim.lips[sim.nlip-1U], drop_cfg[0]);
            } else if (scenario != MISS_FIRST) {
                NEAR(sim.lips[sim.nlip-1U], lip[s_mission.station-1U]);
            }
        }
        if (s_mission.state == MS_EXIT) {
            CHECK(!sim.valve && !sim.pump);
            if (s_mission.unloading) {
                CHECK(landed_ms >= release_ms && landed_ms <= now);
                CHECK(abs((int)(landed_ms - release_ms) - (int)MISSION_UNLOAD_RELEASE_LEAD_MS)
                      <= (int)MISSION_TASK_MS);
                CHECK(now - release_ms == MISSION_UNLOAD_RELEASE_MS);
                if (scenario == NORMAL) {
                    printf("  unload: vent %u ms before landing, lift %u ms after landing\n",
                           landed_ms - release_ms, now - landed_ms);
                }
            } else {
                CHECK(now - release_ms == (s_mission.station == 5U ? MISSION_STATION5_RELEASE_MS : 350U));
            }
            NEAR(sim.lips[sim.nlip-1U], MISSION_TRAVEL_LIP_MM);
        }
        if (s_mission.state == MS_DONE || s_mission.state == MS_FAULT) { break; }
    }
    CHECK(g_mission_debug.state == MS_DONE &&
          g_mission_debug.station == ((direct && (MISSION_DROP_TEST_MODE == MISSION_DROP_STATION5 ||
                                                  MISSION_DROP_TEST_MODE == MISSION_DROP_UNLOAD)) ? 5U : station_count));
    if (scenario == NORMAL) {
        printf("  mode %u, %u station(s), ideal drive + step profile: %.3f s\n",
               (unsigned)mode, station_count, (double)i * 0.005);
    }
    CHECK(!sim.busy && !sim.pump && !sim.valve && !sim.vx && !sim.vy);
    NEAR(sim.lips[0], MISSION_STEPPER_HOME_READY_LIP_MM);
    NEAR(sim.lips[sim.nlip-1U], MISSION_TRAVEL_LIP_MM);
    CHECK(sim.turns == (competition ? 2U :
                        (direct && (MISSION_DROP_TEST_MODE == MISSION_DROP_STATION5 ||
                                    MISSION_DROP_TEST_MODE == MISSION_DROP_UNLOAD)) ? 1U : 0U));
    if (direct && MISSION_DROP_TEST_MODE == MISSION_DROP_UNLOAD) {
        float a = MISSION_STATION5_YAW_DEG * 0.01745329252f;
        float exp_dx = cosf(a) * MISSION_STATION5_RETREAT_LEFT_M -
                       sinf(a) * MISSION_STATION5_RETREAT_BACK_M;
        float exp_dy = MISSION_STATION5_ADVANCE_M -
                       sinf(a) * MISSION_STATION5_RETREAT_LEFT_M -
                       cosf(a) * MISSION_STATION5_RETREAT_BACK_M;
        CHECK(!s_mission.retry && s_mission.unloading);
        if (scenario == MISS_FIRST) {
            /* 跳过第 5 块仍会倒车提箱，只执行整箱的一次吸放。 */
            CHECK(g_mission_debug.skipped == 1U && !attempts);
            CHECK(sim.pumps == 1U && sim.releases == 1U && sim.nservo == 3U && sim.nlip == 7U);
        } else {
            CHECK(!g_mission_debug.skipped && attempts == 1U);
            CHECK(sim.pumps == 2U && sim.releases == 2U && sim.nservo == 4U && sim.nlip == 8U);
            NEAR(sim.angles[1], MISSION_SERVO_BIN_RIGHT_DEG);
        }
        NEAR(sim.angles[0], MISSION_SERVO_PICK_RIGHT_DEG);
        NEAR(sim.angles[sim.nservo-2U], MISSION_SERVO_CENTER_DEG);
        NEAR(sim.angles[sim.nservo-1U], MISSION_SERVO_UNLOAD_DEG);
        NEAR(sim.lips[sim.nlip-4U], MISSION_BRIDGE_LIP_MM - MISSION_BRIDGE_PRESS_MM);
        NEAR(sim.lips[sim.nlip-3U], 186.0f);
        NEAR(sim.lips[sim.nlip-2U], MISSION_UNLOAD_LIP_MM);
        NEAR(sim.pose.x_m, exp_dx);
        NEAR(sim.pose.y_m, exp_dy);
        NEAR(sim.pose.yaw_deg, MISSION_STATION5_YAW_DEG);
        return;
    }
    CHECK(g_mission_debug.skipped == (scenario == EMPTY_VIEW ? station_count :
                                      (unsigned)(scenario == EMPTY_TWICE || missed_station != 0U)));
    CHECK(g_mission_debug.unverified == (scenario == VERIFY_LOST || scenario == VERIFY_SHORT));
    CHECK(attempts == station_count + (scenario == EMPTY_ONCE || scenario == EMPTY_TWICE)
                                   - (scenario == EMPTY_VIEW ? station_count : (unsigned)(missed_station != 0U)));
    CHECK(sim.releases == station_count - s_mission.skipped);
    if (direct) {
        CHECK(!s_mission.retry && !s_mission.unloading);
        if (direct && MISSION_DROP_TEST_MODE == MISSION_DROP_STATION5) {
            float a = MISSION_STATION5_YAW_DEG * 0.01745329252f;
            float exp_dx = cosf(a) * MISSION_STATION5_RETREAT_LEFT_M -
                           sinf(a) * MISSION_STATION5_RETREAT_BACK_M;
            float exp_dy = MISSION_STATION5_ADVANCE_M -
                           sinf(a) * MISSION_STATION5_RETREAT_LEFT_M -
                           cosf(a) * MISSION_STATION5_RETREAT_BACK_M;
            NEAR(sim.pose.x_m, exp_dx);
            NEAR(sim.pose.y_m, exp_dy);
        } else {
            NEAR(sim.pose.x_m, 0.0f);
            NEAR(sim.pose.y_m, 0.0f);
        }
        if (scenario == NORMAL) {
            CHECK(sim.nlip == 4U && sim.nservo == 2U);
            CHECK(sim.pumps == 1U && sim.releases == 1U);
            if (s_mission.station == 5U) {
                CHECK(retreat_ms && i * 5U > retreat_ms);
            } else {
                CHECK(i * 5U - release_ms == MISSION_RELEASE_MS);
            }
            NEAR(g_mission_debug.servo_cmd_deg, test_bin_deg);
            NEAR(g_mission_debug.pick_ex_mm, 1.0f);
            NEAR(g_mission_debug.vis_ex_mm, 20.0f);
        } else {
            CHECK(sim.nlip == 3U && sim.nservo == 1U && !sim.pumps && !sim.releases);
        }
        for (i = 0U; i < 100U; ++i) {
            sim.start_pressed = (uint8_t)(i > 50U);
            app_link_tick(5U);
            app_mission_task();
        }
        CHECK(g_mission_debug.state == MS_DONE && !sim.busy && !sim.pump && !sim.valve);
    } else if (competition) {
        const uint32_t completed_ms = g_mission_debug.run_ms;
#if MISSION_LOG_ENABLE
        const uint32_t frozen = g_mission_log.time_ms;
        CHECK(g_mission_log.status == MLOG_DONE && g_mission_log.run_ms == completed_ms);
        CHECK(g_mission_log.size == sizeof(g_mission_log) && sizeof(g_mission_log) < 10240U);
        CHECK(!g_mission_log.clipped && g_mission_log.bend_count > 15U);
        CHECK(g_mission_log.bend[0].y_dmm == -1660 && g_mission_log.bend[0].command == LF_CMD_VELOCITY);
        for (i = 1; i < g_mission_log.bend_count; ++i) {
            CHECK(g_mission_log.bend[i].ms - g_mission_log.bend[i - 1U].ms == 20U);
        }
        for (i = 0; i < 5U; ++i) {
            const volatile mission_log_station_t *s = &g_mission_log.stations[i];
            CHECK(!!(s->events & MLOG_ANCHOR) == (sim.miss_cross != i + 1U));
            CHECK(!!(s->events & MLOG_MISSED) == (sim.miss_cross == i + 1U));
            CHECK((s->events & (MLOG_BRAKE | MLOG_READY)) == (MLOG_BRAKE | MLOG_READY));
            CHECK(s->brake.ms < s->ready.ms && !s->dropped);
            if (missed_station == i + 1U || scenario == EMPTY_VIEW) {
                CHECK((s->events & MLOG_SKIP) && !(s->events & (MLOG_FIRST | MLOG_PUMP | MLOG_RELEASE)));
                CHECK(!s->starts && !s->pump.pose.ms);
                continue;
            }
            CHECK(!(s->events & MLOG_SKIP) && (s->events & MLOG_PUMP) && (s->events & MLOG_RELEASE));
            CHECK(s->pump.pose.ms < s->release_ms);
            CHECK((s->events & MLOG_FIRST) && s->first.conf == 90U && s->first.area_div8);
            CHECK(s->ready.ms < s->first.pose.ms);
            CHECK(s->first.pose.ms < s->pump.pose.ms);
            if (scenario != OFFSET_BLOCKS) {
                /* 每 40 ms 收一帧，停车帧不计入停稳后的两帧。 */
                CHECK(s->pump.pose.ms - s->first.pose.ms == MISSION_VISUAL_QUIET_MS + 40U);
            }
            CHECK(s->pump.pose.arm_cd == (i == 4U ? 5950 : (i & 1U) ? 5500 : -5500));
            if (scenario == OFFSET_BLOCKS) {
                CHECK(s->starts && s->count >= 2U && !s->moving);
                CHECK(s->moves[0].frame.pose.ms == s->first.pose.ms);
                CHECK(s->moves[0].vx_mmps || s->moves[0].vy_mmps);
                CHECK(!s->moves[s->count-1U].vx_mmps && !s->moves[s->count-1U].vy_mmps);
            } else {
                CHECK(!s->starts && !s->count);
            }
        }
        CHECK(g_mission_log.turn_start.yaw_cd == 0 && g_mission_log.turn_end.yaw_cd == -5950);
        CHECK(g_mission_log.turn_start.ms < g_mission_log.turn_end.ms);
        CHECK(g_mission_log.turn_end.ms < g_mission_log.fifth_stop.ms);
        CHECK(g_mission_log.fifth_stop.y_dmm - g_mission_log.turn_end.y_dmm >= 1450);
        CHECK(g_mission_log.fifth_stop.ms < g_mission_log.stations[4].ready.ms);
        if (scenario == OFFSET_BLOCKS) {
            const char *path = getenv("MISSION_TEST_LOG_BIN");
            CHECK(g_mission_log.stations[4].first.ex_dmm == 140);
            CHECK(g_mission_log.stations[4].first.ey_dmm == -80);
            CHECK(g_mission_log.stations[4].pump.pose.yaw_cd == -5950);
            /* 显式指定路径才导出，供 PC 端解码回归使用。 */
            if (path && path[0]) {
                FILE *file = NULL;
                CHECK(!fopen_s(&file, path, "wb") && file);
                CHECK(fwrite((const void *)&g_mission_log, sizeof(g_mission_log), 1, file) == 1U);
                CHECK(fclose(file) == 0);
            }
        }
#endif
        CHECK(sim.moves == 5U && sim.fixes == (sim.miss_cross ? 5U : 6U));
        CHECK(sim.overlap > 0U);
        if (scenario == NORMAL) { CHECK(moving_releases == 4U); }
        CHECK(g_mission_debug.cross_done == (sim.miss_cross ? 4U : 5U));
        CHECK(g_mission_debug.cross_missed == (sim.miss_cross ? 1U : 0U) && !g_mission_debug.line_fault);
        CHECK(start_ms && g_mission_debug.run_ms > g_mission_debug.drive_ms && overlap_turns);
        if (scenario == NORMAL) {
            CHECK(sim.nservo == 10U && sim.overlap > 0U);
            for (i = 0; i < station_count; ++i) {
                NEAR(sim.angles[i*2U], race_pick[i]);
                NEAR(sim.angles[1U+i*2U], bin[i]);
            }
            printf("  race: launch %u ms, run %u ms, line %u ms, peak %.3f m/s, overlap %u turn + %u lower ticks\n",
                   start_ms, g_mission_debug.run_ms, g_mission_debug.drive_ms, (double)sim.peak,
                   overlap_turns, sim.overlap);
        }
        if (scenario == OFFSET_BLOCKS) {
            printf("  race with five camera corrections: %u ms from motion, %u hits, %u skipped\n",
                   completed_ms, (unsigned)g_mission_debug.cross_done, (unsigned)g_mission_debug.skipped);
        }
        if (scenario == EMPTY_VIEW) {
            CHECK(!sim.pumps && !sim.releases && s_mission.skipped == 5U);
            printf("  race without detections: %u pumps, %u releases, %u skipped\n",
                   sim.pumps, sim.releases, (unsigned)s_mission.skipped);
        }
        app_link_tick(1234U);
        app_mission_task();
        CHECK(g_mission_debug.run_ms == completed_ms);
#if MISSION_LOG_ENABLE
        CHECK(g_mission_log.time_ms == frozen);
#endif
    } else if (scenario == NORMAL && mode != MISSION_PICK_TEST) {
        NEAR(sim.angles[0], MISSION_SERVO_CENTER_DEG);
        for (i = 0; i < station_count; ++i) {
            NEAR(sim.angles[1U+i*2U], pick[i]);
            NEAR(sim.angles[2U+i*2U], bin[i]);
        }
    }
    if (mode == MISSION_PICK_TEST) {
        NEAR(sim.angles[0], MISSION_TEST_PICK_SIDE == MISSION_LEFT ?
             MISSION_SERVO_PICK_LEFT_DEG : MISSION_SERVO_PICK_RIGHT_DEG);
    }
    if (mode == MISSION_COMPETITION) {
        NEAR(sim.angles[sim.nservo-1U], 85.0f);
        NEAR(sim.pose.yaw_deg, -90.0f);
        CHECK(s_mission.loaded[0] == 5U - s_mission.skipped && !s_mission.loaded[1]);
        CHECK(sim.pumps == sim.releases && sim.pin_steps == 12U && sim.pins == 55.15f);
        CHECK(sim.pose.x_m - exit_x >= 0.100f && sim.pose.x_m - exit_x < 0.102f);
        CHECK(fabsf(sim.pose.y_m - exit_y) < 0.00001f);
        for (i = 0U; i < 900U; ++i) {
            sim.start_pressed = (uint8_t)(i < 20U || (i >= 40U && i < 60U) ||
                                          (i >= 610U && i < 780U) || i >= 815U);
            sim.center_pressed = (uint8_t)(i < 20U || (i >= 400U && i < 420U));
            app_link_tick(5U);
            app_mission_task();
            if (i == 35U) { NEAR(sim.pins, 55.15f); }
            if (i == 390U) { NEAR(sim.pins, 124.85f); }
            if (i == 600U) { NEAR(sim.pins, 90.0f); }
            if (i == 800U) { NEAR(sim.pins, 124.85f); }
            if (i == 890U) { NEAR(sim.pins, 55.15f); }
            CHECK(!sim.vx && !sim.vy && !sim.pump && !sim.valve && !sim.busy);
            CHECK(s_mission.state == MS_DONE && sim.servo == 85.0f);
        }
    }
}


static mission_ctrl_t m;
static mission_input_t in;

static void align_at(uint32_t now)
{
    ++cases;
    memset(&in, 0, sizeof(in));
    mission_ctrl_init(&m, MISSION_COMPETITION);
    m.state = MS_ALIGN;
    m.align_start_ms = now;
    in.line.now_ms = now;
    in.valid = in.found = in.mm_valid = in.stopped = 1U;
    in.down_mm = MISSION_DOWN_MM(100.0f);
}

static mission_output_t tick(uint32_t elapsed, int frame)
{
    in.line.now_ms += elapsed;
    if (frame) {
        in.stamp_ms = in.line.now_ms;
        ++in.seq;
    }
    return mission_ctrl_step(&m, &in);
}

static void test_competition_launch(void)
{
    mission_output_t out;
    ++cases;
    memset(&in, 0, sizeof(in));
    mission_ctrl_init(&m, MISSION_COMPETITION);
    m.state = MS_READY;
    in.down_mm = STEPPER_READY_MM;
    in.stopped = 1U;
    out = tick(5, 0);
    CHECK(out.set_servo && out.drive == DRIVE_KEEP);
    NEAR(out.servo_deg, 30.5f);
    CHECK(tick(MISSION_SERVO_SETTLE_MS, 0).step_delta_mm == 0.0f);
    in.servo_cmd_at_target = 1U;
    out = tick(5, 0);
    CHECK(out.drive == DRIVE_KEEP);
    NEAR(out.step_delta_mm, 55.0f);
    in.busy = 1U;
    CHECK(tick(1500, 0).drive == DRIVE_KEEP && m.state == MS_LOWER_OBSERVE);
    in.busy = 0U;
    in.down_mm = MISSION_DOWN_MM(130.0f);
    CHECK(tick(5000, 0).drive == DRIVE_STOP && m.state == MS_LOWER_OBSERVE);
    in.valid = 1U;
    CHECK(tick(40, 1).drive == DRIVE_STOP);
    CHECK(tick(40, 0).drive == DRIVE_STOP); /* 重读缓存 */
    CHECK(tick(40, 1).drive == DRIVE_STOP);
    in.seq = 253U;
    CHECK(tick(MISSION_VISION_TIMEOUT_MS, 1).drive == DRIVE_STOP);
    CHECK(tick(40, 1).drive == DRIVE_STOP);
    CHECK(tick(40, 1).drive == DRIVE_KEEP && m.state == MS_TRACK && in.seq == 0U);
    in.line.sensor_ok = 1U;
    in.line.raw_state = 0xFFU;
    CHECK(tick(5, 0).drive == DRIVE_STOP && m.state == MS_FAULT);
    CHECK(m.track.fault == LT_FAULT_NO_LINE);

    ++cases;
    memset(&sim, 0, sizeof(sim));
    app_mission_init(MISSION_COMPETITION);
    sim.ready = 1U;
    sim.pos = (int32_t)roundf(STEPPER_READY_MM * STEPPER_STEPS_PER_MM);
    s_mission.state = MS_READY;
    app_link_tick(5U);
    app_mission_task();
    CHECK(s_mission.state == MS_TURN_PICK && !sim.busy);
    sim.switch_stuck = 1U;
    app_link_tick(MISSION_SERVO_SETTLE_MS);
    app_mission_task();
    CHECK(g_mission_debug.fault && !sim.busy && !sim.vx && !sim.vy && !sim.nlip);
#if MISSION_LOG_ENABLE
    CHECK(g_mission_log.status == MLOG_FAULT && !g_mission_log.bend_count);
#endif
}

static void test_competition_parking(void)
{
    mission_output_t out;
    float target_y = cross_y[1] + LINE_TRACK_PICK_ADVANCE_M;
    ++cases;
    memset(&in, 0, sizeof(in));
    mission_ctrl_init(&m, MISSION_COMPETITION);
    m.state = MS_TRACK;
    m.station = m.track.station = 2U;
    m.track.state = LT_STATE_SEEK;
    in.line.sensor_ok = 1U;
    in.line.pose_y_m = cross_y[1] - LINE_BAR_AHEAD_M;
    in.line.raw_state = 0x01U; /* 仅外侧一只未压黑 */
    CHECK(!tick(5, 0).line.set_pose);
    in.line.raw_state = 0xE7U;
    CHECK(!tick(5, 0).line.set_pose);
#if LINE_TRACK_SPEED == LINE_TRACK_FAST
    /* 首弯实测 0xE1 持续多拍。它既不能触发重定位，也不能降到全白爬行速度。 */
    in.line.raw_state = 0xE1U;
    for (unsigned i = 0; i < 16U; ++i) {
        out = tick(5, 0);
        CHECK(!out.line.set_pose && !m.track.cross_done);
    }
    NEAR(out.line.vy_mps, LINE_TRACK_ON_LINE_VY_MPS);
#endif
    in.line.raw_state = 0x80U;
    CHECK(!tick(5, 0).line.set_pose);
    CHECK(tick(5, 0).line.set_pose && m.track.cross_done == 1U);
#if LINE_TRACK_SPEED == LINE_TRACK_FAST
    in.line.raw_state = 0xE7U;
    for (unsigned i = 1U; i <= 16U; ++i) {
        in.line.pose_y_m = cross_y[1] - LINE_BAR_AHEAD_M + i * 0.001f;
        out = tick(5, 0);
        CHECK(out.line.type == LF_CMD_VELOCITY && out.line.vy_mps <= LINE_TRACK_ADVANCE_MAX_MPS);
    }
    CHECK(out.line.vy_mps > LINE_TRACK_SEEK_SPEED_MPS);
    for (unsigned i = 17U; i <= 55U; ++i) {
        in.line.pose_y_m = cross_y[1] - LINE_BAR_AHEAD_M + i * 0.001f;
        out = tick(5, 0);
        CHECK(out.line.type == LF_CMD_VELOCITY);
    }
    NEAR(out.line.vy_mps, LINE_TRACK_SEEK_SPEED_MPS);
#endif
    in.line.pose_y_m = target_y - LINE_BAR_AHEAD_M + 0.001f;
    in.line.raw_state = 0xE7U;
    CHECK(tick(5, 0).line.type == LF_CMD_MOVE_TO);
    /* 实车第二站导航报到位时仍差 -27.3 / +28 mm。 */
    in.line.pose_x_m = line_path_x(target_y) - 0.0273f;
    in.line.pose_y_m = target_y - LINE_BAR_AHEAD_M + 0.028f;
    in.line.chassis_arrived = 1U;
    out = tick(20, 0);
    CHECK(out.drive == DRIVE_LINE && out.line.type == LF_CMD_VELOCITY);
    CHECK(out.line.vx_mps > 0.0f && out.line.vy_mps < 0.0f);
    in.line.chassis_arrived = 0U; /* 速度模式会清到位标志 */
    CHECK(tick(20, 0).drive == DRIVE_LINE);
    in.line.pose_x_m = line_path_x(target_y) - 0.006f;
    in.line.pose_y_m = target_y - LINE_BAR_AHEAD_M + 0.009f;
    CHECK(tick(20, 0).drive == DRIVE_STOP && m.state == MS_LOWER_OBSERVE);

    ++cases;
    memset(&in, 0, sizeof(in));
    mission_ctrl_init(&m, MISSION_COMPETITION);
    m.state = MS_TRACK;
    m.station = m.track.station = 5U;
    m.track.state = LT_STATE_SEEK;
    in.line.sensor_ok = 1U;
    in.line.pose_y_m = 2.1525f;
    in.line.raw_state = 0xE7U;
    CHECK(tick(5, 0).line.type == LF_CMD_VELOCITY && !m.track.cross_missed);
    in.line.pose_y_m = 2.183f; /* 超出原先的 15 mm，仍可由探头确认末站。 */
    CHECK(tick(5, 0).line.type == LF_CMD_VELOCITY && !m.track.cross_missed);
    in.line.raw_state = 0U;
    CHECK(!tick(5, 0).line.set_pose);
    out = tick(5, 0);
    CHECK(out.line.set_pose && out.line.type == LF_CMD_MOVE_TO);
    NEAR(out.line.pose_y_m, 2.149f);
    CHECK(m.track.cross_done == 1U && !m.track.cross_missed);
    in.line.pose_x_m = 0.0273f;
    in.line.chassis_arrived = 1U;
    CHECK(tick(5, 0).line.vx_mps < 0.0f);
    in.line.chassis_arrived = 0U;
    CHECK(tick(600, 0).drive == DRIVE_STOP && m.state == MS_CROSS_STOP);
}

static void test_competition_fifth_move(void)
{
    mission_output_t out;
    ++cases;
    memset(&in, 0, sizeof(in));
    mission_ctrl_init(&m, MISSION_COMPETITION);
    m.state = MS_CROSS_STOP;
    m.station = m.track.station = 5U;
    in.stopped = 1U;
    in.down_mm = STEPPER_READY_MM;
    out = tick(5, 0);
    CHECK(out.drive == DRIVE_TURN_BY && out.set_servo && !out.step_delta_mm);
    NEAR(out.yaw_deg, -59.5f);
    NEAR(out.servo_deg, 145.0f);
    CHECK(m.state == MS_TURN_FIFTH);
    in.servo_cmd_at_target = 1U;
    CHECK(!tick(750U, 0).step_delta_mm && m.state == MS_TURN_FIFTH);
    in.servo_cmd_at_target = 0U;
    in.line.chassis_arrived = 1U;
    in.line.pose_x_m = 0.0332f;
    in.line.pose_y_m = 2.1328f;
    in.yaw_deg = -59.5f;
    CHECK(!tick(1005U, 0).step_delta_mm && m.state == MS_TURN_FIFTH);
    in.servo_cmd_at_target = 1U;
    out = tick(5, 0);
    CHECK(m.state == MS_FORWARD_FIFTH);
    NEAR(out.step_delta_mm, 55.0f);
    in.busy = 1U;
    out = tick(5, 0);
    CHECK(out.drive == DRIVE_VELOCITY && out.yaw_deg == -59.5f);
    NEAR(hypotf(out.vx_mps, out.vy_mps), 0.52f);
    CHECK(!out.step_delta_mm && !out.set_servo);
    CHECK(0.507538f * out.vx_mps - 0.861629f * out.vy_mps < -0.01f);
    in.line.pose_y_m += 0.135f;
    in.line.pose_x_m = -0.012f;
    out = tick(1000, 0);
    CHECK(0.507538f * out.vx_mps - 0.861629f * out.vy_mps > 0.0f);
    CHECK(hypotf(out.vx_mps, out.vy_mps) < MISSION_SHORT_MOVE_MPS);
    in.line.pose_y_m += 0.011f;
    CHECK(tick(5, 0).drive == DRIVE_VELOCITY);
    in.line.pose_x_m = 0.006f;
    CHECK(tick(5, 0).drive == DRIVE_STOP && m.state == MS_AT_PICK);
    CHECK(!tick(5, 0).set_servo && m.state == MS_AT_PICK);
    in.busy = 0U;
    in.down_mm = MISSION_DOWN_MM(130.0f);
    in.stopped = 0U;
    out = tick(5, 0);
    CHECK(!out.set_servo && !out.step_delta_mm && m.state == MS_LOWER_OBSERVE);
    CHECK(tick(5, 0).air == AIR_KEEP && m.state == MS_LOWER_OBSERVE);
    in.stopped = 1U;
    CHECK(tick(5, 0).air == AIR_KEEP && m.state == MS_OBSERVE);
    CHECK(tick(115, 1).air == AIR_KEEP && m.state == MS_OBSERVE);
    CHECK(tick(5, 1).air == AIR_KEEP && m.state == MS_ALIGN);
    CHECK(tick(5, 0).air == AIR_KEEP && !m.frames);
    ++cases;
    m.state = MS_FORWARD_FIFTH;
    in.busy = 1U;
    in.line.pose_y_m = m.start_y_m;
    CHECK(tick(5000, 0).drive == DRIVE_STOP && m.state == MS_FAULT);
    in.busy = 0U;
    m.state = MS_TURN_FIFTH;
    in.line.chassis_arrived = 0U;
    CHECK(tick(5000, 0).drive == DRIVE_STOP && m.state == MS_FAULT);
    m.state = MS_TURN_FIFTH;
    m.since_ms = in.line.now_ms;
    in.line.chassis_arrived = 1U;
    in.down_mm = STEPPER_READY_MM;
    in.home_hit = 1U;
    out = tick(1000, 0);
    CHECK(out.drive == DRIVE_STOP && !out.step_delta_mm && m.state == MS_FAULT);
}

static void test_competition_overlap(void)
{
    mission_output_t out;
    unsigned k;
    /* 到站早于转臂完成时，底盘先停。复用离站时的转臂时钟，不能二次转臂。 */
    ++cases;
    memset(&in, 0, sizeof(in));
    mission_ctrl_init(&m, MISSION_COMPETITION);
    m.station = m.track.station = 2U;
    m.state = MS_TRACK_TURN;
    m.track.state = LT_STATE_STOPPING;
    in.line.pose_y_m = cross_y[1] + LINE_TRACK_PICK_ADVANCE_M - LINE_BAR_AHEAD_M;
    in.line.pose_x_m = line_path_x(in.line.pose_y_m + LINE_BAR_AHEAD_M);
    in.down_mm = STEPPER_READY_MM;
    in.line.chassis_arrived = in.line.sensor_ok = 1U;
    out = tick(600U, 0);
    CHECK(out.drive == DRIVE_STOP && !out.set_servo && m.state == MS_TURN_PICK);
    CHECK(!tick(150U, 0).step_delta_mm);
    in.servo_cmd_at_target = 1U;
    CHECK(!tick(5U, 0).step_delta_mm);
    in.stopped = 1U;
    out = tick(5U, 0);
    CHECK(!out.set_servo && m.state == MS_LOWER_OBSERVE);
    NEAR(out.step_delta_mm, 55.0f);
    in.down_mm = MISSION_DOWN_MM(131.0f);
    CHECK(tick(1100U, 0).drive == DRIVE_STOP && m.state == MS_FAULT);

    /* 空臂预降期间读红外连续失败：不得再发送速度或继续下探。 */
    ++cases;
    memset(&sim, 0, sizeof(sim));
    app_mission_init(MISSION_COMPETITION);
    s_mission.station = s_mission.track.station = 2U;
    s_mission.state = MS_TRACK;
    s_mission.track.state = LT_STATE_RUN;
    sim.pos = 900;
    sim.ready = 1U;
    sim.fail_read = 1U;
    sim.busy = 1U;
    sim.dir = 1;
    sim.pose.y_m = 0.50f;
    for (k = 0U; k < LINE_IIC_FAIL_MAX; ++k) {
        CHECK(sim.busy && s_mission.state == MS_TRACK);
        app_link_tick(MISSION_TASK_MS);
        app_mission_task();
    }
    CHECK(sim.reads == LINE_IIC_FAIL_MAX && g_mission_debug.line_fault == LT_FAULT_IIC);
    CHECK(g_mission_debug.fault && !sim.busy && !sim.pump && !sim.valve && !sim.vx && !sim.vy);
    app_link_tick(1000U);
    app_mission_task();
    CHECK(g_mission_debug.fault && !sim.busy && !sim.vx && !sim.vy && !sim.pumps);

    /* 合并节拍时转仓可能超过原先的 750 ms。末拍指令发完后仍要等稳再泄气。 */
    ++cases;
    memset(&in, 0, sizeof(in));
    mission_ctrl_init(&m, MISSION_COMPETITION);
    m.state = MS_TURN_BIN;
    in.down_mm = STEPPER_READY_MM;
    out = tick(MISSION_SERVO_SETTLE_MS + MISSION_TASK_MS, 0);
    CHECK(out.air == AIR_KEEP && m.state == MS_TURN_BIN);
    in.servo_cmd_at_target = 1U;
    out = tick(MISSION_BIN_SETTLE_MS - MISSION_TASK_MS, 0);
    CHECK(out.air == AIR_KEEP && m.state == MS_TURN_BIN);
    CHECK(tick(MISSION_TASK_MS, 0).air == AIR_RELEASE && m.state == MS_RELEASE);
    out = tick(MISSION_COMPETITION_RELEASE_MS - MISSION_TASK_MS, 0);
    CHECK(out.air == AIR_KEEP && !out.set_servo && out.drive == DRIVE_KEEP && m.state == MS_RELEASE);
    CHECK(tick(MISSION_TASK_MS, 0).air == AIR_OFF && m.state == MS_TRACK_TURN);

    /* 上一站放完，升降低于就绪位或上限位粘连时禁止离站和转臂。 */
    for (k = 0U; k < 2U; ++k) {
        ++cases;
        memset(&in, 0, sizeof(in));
        mission_ctrl_init(&m, MISSION_COMPETITION);
        m.state = MS_RELEASE;
        in.down_mm = STEPPER_READY_MM + (k ? 0.0f : 1.0f);
        in.home_hit = (uint8_t)k;
        out = tick(MISSION_COMPETITION_RELEASE_MS, 0);
        CHECK(m.state == MS_FAULT && out.drive == DRIVE_STOP && !out.set_servo);
    }
}

static void test_competition_stow(void)
{
    mission_output_t out;
    unsigned k;
    const float y = cross_y[0] + LINE_TRACK_PICK_ADVANCE_M - LINE_BAR_AHEAD_M;

    /* 吸稳后动作：转到高位收放段，仅发出提块指令，不改变吸放状态。 */
    ++cases;
    memset(&in, 0, sizeof(in));
    mission_ctrl_init(&m, MISSION_COMPETITION);
    m.station = m.track.station = 1U;
    m.state = MS_HOLD;
    in.line.now_ms = 1000U + MISSION_VACUUM_HOLD_MS;
    m.since_ms = 1000U;
    in.down_mm = 155.0f;
    out = tick(0, 0);
    CHECK(m.state == MS_STOW && m.stow_phase == STOW_LIFT_TOP);
    CHECK(!m.stow_departed && !m.stow_arrived && !out.set_servo);
    CHECK(out.drive == DRIVE_KEEP && out.air == AIR_KEEP);
    NEAR(out.step_delta_mm, MISSION_DOWN_MM(185.0f) - 155.0f);
    NEAR(out.step_speed_mmps, MISSION_COMPETITION_LIFT_MMPS);
    NEAR(out.step_accel_mmps2, MISSION_COMPETITION_ACCEL_MMPS2);

    /* 提块未完成时，即使收到巡线输入也不能提前发车。 */
    in.busy = 1U;
    in.down_mm = MISSION_DOWN_MM(185.0f);
    in.line.sensor_ok = 1U;
    in.line.raw_state = 0xE7U;
    in.line.pose_x_m = line_path_x(cross_y[0] + LINE_TRACK_PICK_ADVANCE_M);
    in.line.pose_y_m = y;
    out = tick(5, 0);
    CHECK(m.state == MS_STOW && !m.stow_departed);
    CHECK(out.drive == DRIVE_STOP && out.line.type == LF_CMD_NONE);

    /* 到高位但已越过一步容差或限位触发：停车报故障，不发吸放和转臂。 */
    ++cases;
    memset(&in, 0, sizeof(in));
    mission_ctrl_init(&m, MISSION_COMPETITION);
    m.station = m.track.station = 1U;
    m.state = MS_STOW;
    m.stow_phase = STOW_LIFT_TOP;
    in.line.now_ms = 2000U;
    m.since_ms = in.line.now_ms;
    in.down_mm = STEPPER_READY_MM + 1.02f;
    in.line.sensor_ok = 1U;
    in.line.raw_state = 0xE7U;
    out = tick(5, 0);
    CHECK(out.drive == DRIVE_STOP && !out.step_delta_mm && !out.set_servo && !out.air);
    CHECK(m.state == MS_FAULT && !m.stow_departed);

    /* 离站后巡线持续到站：转仓、泄气、转到下一吸点并预降都在 MS_STOW 内推进。 */
    ++cases;
    memset(&in, 0, sizeof(in));
    mission_ctrl_init(&m, MISSION_COMPETITION);
    m.station = m.track.station = 1U;
    m.state = MS_STOW;
    m.stow_phase = STOW_BIN_TURN;
    m.since_ms = in.line.now_ms = 3000U;
    m.track.state = LT_STATE_DWELL;
    m.track.competition = 1U;
    m.track.state_start_ms = in.line.now_ms;
    m.track.last_ms = in.line.now_ms;
    in.line.sensor_ok = 1U;
    in.line.raw_state = 0xE7U;
    in.line.pose_x_m = line_path_x(cross_y[0] + LINE_TRACK_PICK_ADVANCE_M);
    in.line.pose_y_m = y;
    in.down_mm = STEPPER_READY_MM + 0.005f;
    in.stopped = 1U;
    out = tick(5, 0);
    CHECK(m.stow_departed && !m.stow_arrived && m.state == MS_STOW);
    CHECK(out.drive == DRIVE_LINE && out.line.type == LF_CMD_VELOCITY);

    in.servo_cmd_at_target = 1U;
    out = tick(5, 0);
    CHECK(m.stow_phase == STOW_BIN_SETTLE && out.drive == DRIVE_LINE);
    out = tick(MISSION_STOW_SERVO_SETTLE_MS, 0);
    CHECK(m.stow_phase == STOW_RELEASE && out.air == AIR_RELEASE && out.drive == DRIVE_LINE);
    out = tick(MISSION_COMPETITION_RELEASE_MS, 0);
    CHECK(out.air == AIR_OFF && out.drive == DRIVE_LINE);
    CHECK(m.station == 2U && m.loaded[0] == 1U && m.stow_phase == STOW_NEXT_TURN);
    CHECK(out.set_servo);
    NEAR(out.servo_deg, MISSION_LEFT_TEST_PICK_DEG);
    out = tick(5, 0);
    CHECK(m.stow_phase == STOW_NEXT_SETTLE && out.drive == DRIVE_LINE);
    out = tick(MISSION_STOW_SERVO_SETTLE_MS, 0);
    CHECK(m.stow_phase == STOW_NEXT_LOWER && !out.set_servo);
    NEAR(out.step_delta_mm, MISSION_DOWN_MM(130.0f) - (STEPPER_READY_MM + 0.005f));
    CHECK(out.drive == DRIVE_LINE);
    in.busy = 1U;
    in.down_mm = STEPPER_READY_MM;
    out = tick(5, 0);
    CHECK(m.stow_phase == STOW_NEXT_LOWER && out.drive == DRIVE_LINE && !out.step_delta_mm);
    in.busy = 0U;
    in.down_mm = MISSION_DOWN_MM(130.0f);
    out = tick(5, 0);
    CHECK(m.state == MS_TRACK && out.drive == DRIVE_LINE);

    /* 到站后的收尾阶段保持停车，不再调用巡线覆盖底盘。 */
    ++cases;
    m.state = MS_STOW;
    m.stow_phase = STOW_NEXT_LOWER;
    m.stow_arrived = 1U;
    m.since_ms = in.line.now_ms;
    in.busy = 0U;
    in.down_mm = MISSION_DOWN_MM(130.0f);
    out = tick(5, 0);
    CHECK(out.drive == DRIVE_STOP && out.line.type == LF_CMD_NONE);
    CHECK(m.state == MS_LOWER_OBSERVE);

    /* 收放途中连续读线失败：立即停车并报故障，不推进卸块站号。 */
    ++cases;
    memset(&in, 0, sizeof(in));
    mission_ctrl_init(&m, MISSION_COMPETITION);
    m.station = m.track.station = 1U;
    m.state = MS_STOW;
    m.stow_phase = STOW_RELEASE;
    m.stow_departed = 1U;
    in.line.now_ms = 4000U;
    m.since_ms = in.line.now_ms;
    m.track.state = LT_STATE_RUN;
    m.track.competition = 1U;
    m.track.state_start_ms = in.line.now_ms;
    m.track.last_ms = in.line.now_ms;
    in.line.sensor_ok = 0U;
    in.down_mm = STEPPER_READY_MM;
    for (k = 0U; k < LINE_IIC_FAIL_MAX; ++k) {
        out = tick(5, 0);
    }
    CHECK(m.state == MS_FAULT && out.drive == DRIVE_STOP);
    CHECK(m.station == 1U && m.loaded[0] == 0U);
    CHECK(!out.set_servo && out.step_delta_mm == 0.0f && out.air == AIR_KEEP);
    out = tick(5000, 0);
    CHECK(m.state == MS_FAULT && !out.set_servo && out.step_delta_mm == 0.0f);

    /* 非放气段超时停车；放气及到达前稳角段不受 4 s 阶段超时误伤。 */
    ++cases;
    memset(&in, 0, sizeof(in));
    mission_ctrl_init(&m, MISSION_COMPETITION);
    m.state = MS_STOW;
    m.stow_phase = STOW_BIN_TURN;
    m.stow_departed = m.stow_arrived = 1U;
    in.line.now_ms = 5000U;
    m.since_ms = in.line.now_ms;
    in.down_mm = STEPPER_READY_MM;
    out = tick(MISSION_STOW_PHASE_TIMEOUT_MS, 0);
    CHECK(m.state == MS_FAULT && out.drive == DRIVE_STOP && out.air == AIR_KEEP);

    ++cases;
    memset(&in, 0, sizeof(in));
    mission_ctrl_init(&m, MISSION_COMPETITION);
    m.state = MS_STOW;
    m.stow_phase = STOW_BIN_SETTLE;
    m.stow_departed = m.stow_arrived = 1U;
    in.line.now_ms = 5000U;
    m.since_ms = in.line.now_ms;
    in.down_mm = STEPPER_READY_MM;
    out = tick(MISSION_STOW_PHASE_TIMEOUT_MS + 2500U, 0);
    CHECK(m.state == MS_STOW && m.stow_phase == STOW_RELEASE && out.air == AIR_RELEASE);

    ++cases;
    memset(&in, 0, sizeof(in));
    mission_ctrl_init(&m, MISSION_COMPETITION);
    m.station = m.track.station = 1U;
    m.state = MS_STOW;
    m.stow_phase = STOW_RELEASE;
    m.stow_departed = m.stow_arrived = 1U;
    in.line.now_ms = 5000U;
    m.since_ms = in.line.now_ms;
    in.down_mm = STEPPER_READY_MM;
    out = tick(MISSION_STOW_PHASE_TIMEOUT_MS + 2500U, 0);
    CHECK(m.state == MS_STOW && m.stow_phase == STOW_NEXT_TURN);
    CHECK(m.station == 2U && m.loaded[0] == 1U);
    CHECK(out.air == AIR_OFF && out.set_servo);
}

static void test_bin_interlocks(void)
{
    mission_output_t out;
    ++cases;
    memset(&in, 0, sizeof(in));
    mission_ctrl_init(&m, MISSION_COMPETITION);
    m.station = 5U;
    m.state = MS_BIN_APPROACH;
    in.down_mm = STEPPER_READY_MM;
    in.line.pose_x_m = -0.0675f;
    in.line.pose_y_m = 0.0244f;
    in.stopped = 1U;
    in.yaw_deg = -88.0f;
    out = tick(200U, 0);
    CHECK(m.state == MS_BIN_APPROACH && !out.open_pins && out.drive == DRIVE_VELOCITY);
    CHECK(!out.vx_mps && !out.vy_mps && out.yaw_deg == -90.0f);
    in.yaw_deg = -90.0f;
    in.stopped = 0U;
    CHECK(!tick(200U, 0).open_pins && m.state == MS_BIN_APPROACH);
    in.stopped = 1U;
    CHECK(!tick(145U, 0).open_pins && m.state == MS_BIN_APPROACH);
    CHECK(!tick(5U, 0).open_pins && m.state == MS_BIN_OPEN);
    CHECK(tick(5U, 0).open_pins && m.state == MS_BIN_OPEN);
    CHECK(tick(310U, 0).open_pins && m.state == MS_BIN_OPEN);
    in.pins_open_cmd = 1U;
    CHECK(tick(5U, 0).drive == DRIVE_STOP && m.state == MS_BIN_LAND);
    CHECK(tick(295U, 0).drive == DRIVE_STOP && m.state == MS_BIN_LAND);
    CHECK(tick(5U, 0).drive == DRIVE_STOP && m.state == MS_BIN_EXIT);
    out = tick(5U, 0);
    CHECK(out.drive == DRIVE_VELOCITY && !out.vx_mps && out.vy_mps < 0.0f);
    in.line.pose_x_m += 0.101f;
    in.stopped = 0U;
    CHECK(tick(550U, 0).drive == DRIVE_STOP && m.state == MS_BIN_EXIT);
    in.stopped = 1U;
    CHECK(tick(145U, 0).drive == DRIVE_STOP && m.state == MS_BIN_EXIT);
    CHECK(tick(5U, 0).drive == DRIVE_STOP && m.state == MS_DONE);

    ++cases;
    m.state = MS_BIN_OPEN;
    in.pins_open_cmd = 0U;
    in.line.pose_x_m = m.start_x_m - 0.063f;
    out = tick(5U, 0);
    CHECK(m.state == MS_FAULT && !out.open_pins && out.drive == DRIVE_STOP);
    ++cases;
    m.state = MS_BIN_LAND;
    in.line.pose_x_m = m.start_x_m - 0.0675f;
    in.pins_open_cmd = 1U;
    in.home_hit = 1U;
    CHECK(tick(305U, 0).drive == DRIVE_STOP && m.state == MS_FAULT);
    ++cases;
    m.state = MS_BIN_TURN;
    in.home_hit = 0U;
    CHECK(tick(MISSION_BIN_PHASE_TIMEOUT_MS, 0).drive == DRIVE_STOP && m.state == MS_FAULT);
}

static void test_fifth_retreat(void)
{
    mission_output_t out;
    ++cases;
    memset(&in, 0, sizeof(in));
    mission_ctrl_init(&m, MISSION_COMPETITION);
    m.station = 5U;
    m.state = MS_EXIT;
    in.busy = 1U;
    in.down_mm = MISSION_DOWN_MM(MISSION_SAFE_LIP_MM - 0.1f);
    out = tick(1000U, 0);
    CHECK(m.state == MS_EXIT && out.drive == DRIVE_KEEP && !out.set_servo);
    /* 步进停止但吸盘还没退出仓口，禁止倒车。 */
    in.busy = 0U;
    out = tick(5U, 0);
    CHECK(m.state == MS_FAULT && out.drive == DRIVE_STOP && !out.set_servo);

#if MISSION_DROP_TEST_MODE == MISSION_DROP_UNLOAD
    ++cases;
    mission_ctrl_init(&m, MISSION_RIGHT_DROP_TEST);
    m.station = 5U;
    m.state = MS_EXIT;
    in.down_mm = STEPPER_READY_MM;
    in.stopped = 1U;
    in.line.pose_x_m = 0.300f;
    CHECK(tick(5U, 0).drive == DRIVE_KEEP && m.state == MS_RETREAT);
    out = tick(5U, 0);
    CHECK(out.drive == DRIVE_VELOCITY && out.vy_mps < 0.0f && !out.set_servo && !m.unloading);
    /* 里程已过目标，仍在滑行。即使等满转臂时间，也要等测速确认停稳。 */
    in.line.pose_x_m = 0.0f;
    in.stopped = 0U;
    out = tick(5U, 0);
    CHECK(out.drive == DRIVE_STOP && !out.set_servo && out.air == AIR_KEEP);
    out = tick(MISSION_SERVO_SETTLE_MS, 0);
    CHECK(m.state == MS_RETREAT && !m.unloading && !out.set_servo && out.air == AIR_KEEP);
    in.stopped = 1U;
    out = tick(5U, 0);
    CHECK(m.state == MS_TURN_BRIDGE && m.unloading && out.set_servo && out.air == AIR_KEEP);
    NEAR(out.servo_deg, MISSION_SERVO_CENTER_DEG);
    CHECK(tick(MISSION_SERVO_SETTLE_MS - 5U, 0).air == AIR_KEEP);
    in.servo_cmd_at_target = 1U;
    CHECK(tick(5U, 0).air == AIR_PUMP && m.state == MS_PUMP);

    /* 模式 15 倒车后仍需确认上限位，不能带故障转臂吸箱。 */
    ++cases;
    mission_ctrl_init(&m, MISSION_RIGHT_DROP_TEST);
    m.state = MS_RETREAT;
    m.start_x_m = 0.300f;
    in.home_hit = 1U;
    out = tick(5U, 0);
    CHECK(m.state == MS_FAULT && out.drive == DRIVE_STOP && !out.set_servo && out.air == AIR_KEEP);
#endif
}

static void test_unload_turn(void)
{
    mission_output_t out = {0};
    const float limit = MISSION_UNLOAD_SERVO_SLEW_DPS * (MISSION_TASK_MS * 0.001f);
    const float accel_step = limit * MISSION_TASK_MS / MISSION_UNLOAD_SERVO_RAMP_MS;
    float peak = 0.0f, step;
    unsigned i;
    ++cases;
    memset(&sim, 0, sizeof(sim));
    app_mission_init(MISSION_RIGHT_DROP_TEST);
    sim.ready = 1U;
    sim.pos = (int32_t)ceilf(STEPPER_SOFT_MIN_MM * STEPPER_STEPS_PER_MM);
    s_mission.station = 5U;
    s_mission.unloading = 1U;
    s_mission.state = MS_UNLOAD_TOP;
    out.set_servo = 1U;
    out.servo_deg = MISSION_SERVO_CENTER_DEG;
    out.air = AIR_PUMP;
    apply(&out);
    app_link_tick(MISSION_UNLOAD_TOP_SETTLE_MS);
    app_mission_task();
    step = fabsf(sim.servo - MISSION_SERVO_CENTER_DEG);
    CHECK(s_mission.state == MS_TURN_UNLOAD && step > 0.0f && step <= accel_step);

    /* 合并节拍时主循环只推进一步，不能因旧的转臂时间已过就开始下降。 */
    for (i = 0U; i < 500U && sim.servo != MISSION_SERVO_UNLOAD_DEG; ++i) {
        const float prev = sim.servo;
        const float prev_step = step;
        app_link_tick(i == 10U ? 1000U : MISSION_TASK_MS);
        app_mission_task();
        CHECK(s_mission.state == MS_TURN_UNLOAD && sim.pump && !sim.valve && !sim.busy);
        step = fabsf(sim.servo - prev);
        CHECK(fabsf(step - prev_step) <= accel_step + 0.001f);
        if (step > peak) { peak = step; }
    }
    CHECK(sim.servo == MISSION_SERVO_UNLOAD_DEG && step <= accel_step);
    NEAR(peak, limit);
    app_link_tick(MISSION_UNLOAD_SERVO_SETTLE_MS - MISSION_TASK_MS);
    app_mission_task();
    CHECK(!sim.busy && sim.pump && s_mission.state == MS_TURN_UNLOAD);
    app_link_tick(MISSION_TASK_MS);
    app_mission_task();
    CHECK(sim.busy && sim.pump && s_mission.state == MS_DROP);
}

static void test_unload_release(void)
{
    mission_output_t out;
    ++cases;
    memset(&in, 0, sizeof(in));
    mission_ctrl_init(&m, MISSION_RIGHT_DROP_TEST);
    m.station = 5U;
    m.state = MS_DROP;
    in.busy = 1U;
    in.down_mm = MISSION_DOWN_MM(MISSION_UNLOAD_LIP_MM + 1.0f);
    /* 同样的下行位置，第 5 块入仓不能在运动中开阀。 */
    CHECK(tick(2000U, 0).air == AIR_KEEP && m.state == MS_DROP);
    m.unloading = 1U;
    in.down_mm = STEPPER_READY_MM;
    CHECK(tick(2000U, 0).air == AIR_KEEP && m.state == MS_DROP);

    /* 若主循环错过提前量窗口，到位后仍从实际开阀时刻计时。 */
    in.busy = 0U;
    in.down_mm = MISSION_DOWN_MM(MISSION_UNLOAD_LIP_MM);
    in.line.now_ms = UINT32_MAX - 100U;
    CHECK(tick(5U, 0).air == AIR_RELEASE && m.state == MS_RELEASE);
    out = tick(MISSION_UNLOAD_RELEASE_MS - 5U, 0);
    CHECK(out.air == AIR_KEEP && out.step_delta_mm == 0.0f);
    out = tick(5U, 0);
    CHECK(out.air == AIR_OFF && out.step_delta_mm < 0.0f && m.state == MS_EXIT);

    /* 即便开阀时间已足，步进未结束也不能再次开阀、关阀或回提。 */
    ++cases;
    m.state = MS_RELEASE;
    m.since_ms = in.line.now_ms;
    in.busy = 1U;
    out = tick(MISSION_UNLOAD_RELEASE_MS + 5U, 0);
    CHECK(out.air == AIR_KEEP && out.step_delta_mm == 0.0f && m.state == MS_RELEASE);
    in.busy = 0U;
    out = tick(5U, 0);
    CHECK(out.air == AIR_OFF && out.step_delta_mm < 0.0f && m.state == MS_EXIT);
}

static void test_vision(void)
{
    mission_output_t out;
    unsigned i;
    align_at(0U);
    in.ex_mm = 20.0f;
    out = tick(0, 1);
    CHECK(out.drive == DRIVE_VELOCITY);
    /* 第 1～4 站与模式 15 对称侧抓相同，右 -55°、左 +55°。 */
    NEAR(out.vx_mps, -0.819152f * 0.200f);
    NEAR(out.vy_mps,  0.573576f * 0.200f);
    align_at(0U);
    in.ex_mm = 0.0f;
    in.ey_mm = 125.0f;
    m.station = 2U;
    out = tick(40, 1);
    CHECK(fabsf(out.vx_mps - 0.573576f * MISSION_ALIGN_MAX_MPS) < 0.0001f);
    CHECK(fabsf(out.vy_mps + 0.819152f * MISSION_ALIGN_MAX_MPS) < 0.0001f);

    /* 80 ms 停车等新帧。重复 seq 即使带新时间也不能续命。 */
    align_at(UINT32_MAX - 87U);
    in.ex_mm = 80.0f;
    CHECK(tick(0, 1).drive == DRIVE_VELOCITY);
    in.stamp_ms += 100U;
    CHECK(tick(75, 0).drive == DRIVE_VELOCITY);
    CHECK(tick(5, 0).drive == DRIVE_STOP);
    CHECK(tick(5, 1).drive == DRIVE_VELOCITY);
    in.found = 0U;
    CHECK(tick(5, 1).drive == DRIVE_STOP);
    in.found = 1U;
    in.mm_valid = 0U;
    CHECK(tick(5, 1).drive == DRIVE_STOP);
    CHECK(tick(MISSION_ALIGN_TIMEOUT_MS, 1).air == AIR_OFF && m.state == MS_SKIP);

    /* 联调模式仍使用原来的近距离点动。 */
    align_at(0U);
    m.mode = MISSION_LINK_TEST;
    in.ey_mm = 12.0f;
    out = tick(0, 1);
    CHECK(m.state == MS_PULSE);
    NEAR(sqrtf(out.vx_mps*out.vx_mps + out.vy_mps*out.vy_mps), MISSION_ALIGN_PULSE_SPEED_MPS);
    /* 轮子未破静摩擦（stopped==1）时不提前清零底盘 PID，持续推进；开始移动后再计时。 */
    CHECK(tick(100, 1).drive == DRIVE_VELOCITY && m.state == MS_PULSE);
    in.stopped = 0U;
    CHECK(tick(MISSION_ALIGN_PULSE_MS - 5U, 1).drive == DRIVE_VELOCITY);
    CHECK(tick(5, 0).drive == DRIVE_STOP && m.state == MS_PAUSE);
    in.stopped = 1U;
    CHECK(tick(MISSION_ALIGN_PAUSE_MS - 5U, 1).drive == DRIVE_KEEP);
    CHECK(tick(5, 0).drive == DRIVE_KEEP);
    CHECK(tick(5, 1).drive == DRIVE_VELOCITY && m.state == MS_PULSE);
    in.found = 0U;
    CHECK(tick(5, 1).drive == DRIVE_STOP && m.state == MS_PAUSE);
    in.found = 1U;
    CHECK(tick(40, 1).drive == DRIVE_KEEP);

    /* 模式 15 继续用原有的四帧判稳。 */
    align_at(0U);
    m.mode = MISSION_RIGHT_DROP_TEST;
    in.seq = 253U;
    CHECK(tick(0, 1).air == AIR_KEEP);
    for (i = 0U; i < 7U; ++i) { CHECK(tick(5, 0).air == AIR_KEEP); }
    CHECK(m.frames == 1U);
    in.stopped = 0U;
    CHECK(tick(5, 1).air == AIR_KEEP && m.frames == 0U);
    in.stopped = 1U;
    (void)tick(40, 1);
    CHECK(m.frames == 1U && in.seq == 0U);
    ++in.seq;  /* 中间缺了一帧，连续计数重新开始 */
    for (i = 0U; i < 3U; ++i) { CHECK(tick(40, 1).air == AIR_KEEP); }
    CHECK(tick(40, 1).air == AIR_PUMP && m.state == MS_PUMP);

    /* 临近截止才识别，留出复核窗口。模式 13 仍保留 5 mm 降级。 */
    align_at(UINT32_MAX - 10U);
    in.ex_mm = 2.0f;
    in.ey_mm = 2.0f;
    out = tick(MISSION_ALIGN_TIMEOUT_MS - 5U, 1);
    CHECK(out.drive == DRIVE_STOP && out.air == AIR_KEEP && !m.frames);
    CHECK(tick(5, 0).air == AIR_KEEP && !m.skipped);
    CHECK(tick(35, 1).air == AIR_KEEP && m.frames == 1U);
    CHECK(tick(35, 1).air == AIR_PUMP && m.state == MS_PUMP);
    align_at(UINT32_MAX - 10U);
    m.mode = MISSION_LINK_TEST;
    in.ex_mm = 3.0f;
    in.ey_mm = 4.0f;
    CHECK(tick(MISSION_ALIGN_TIMEOUT_MS - 5U, 1).air == AIR_KEEP);
    out = tick(5, 0);
    CHECK(out.drive == DRIVE_STOP && out.air == AIR_PUMP);
    align_at(0U);
    in.ex_mm = 5.1f;
    CHECK(tick(MISSION_ALIGN_TIMEOUT_MS, 1).air == AIR_OFF && m.state == MS_SKIP);
    align_at(0U);
    in.ex_mm = 20.0f;
    CHECK(tick(0U, 1).drive == DRIVE_VELOCITY);
    CHECK(tick(MISSION_ALIGN_TIMEOUT_MS - MISSION_VISION_TIMEOUT_MS, 1).drive == DRIVE_VELOCITY);
    in.stopped = 0U;
    out = tick(MISSION_VISION_TIMEOUT_MS, 0);
    CHECK(out.drive == DRIVE_STOP && out.air == AIR_KEEP && !out.step_delta_mm);
    in.stopped = 1U;
    CHECK(tick(20U, 0).air == AIR_OFF && m.state == MS_SKIP);
    align_at(0U);
    in.found = 0U;
    CHECK(tick(MISSION_ALIGN_TIMEOUT_MS, 1).air == AIR_OFF && m.state == MS_SKIP);

    /* 刹车时短暂丢失，停稳后越过目标则继续修正，不能按之前的好帧开泵。 */
    align_at(0U);
    in.down_mm = MISSION_DOWN_MM(MISSION_OBSERVE_LIP_MM);
    in.ey_mm = 10.0f;
    CHECK(tick(0U, 1).drive == DRIVE_VELOCITY && m.state == MS_ALIGN);
    in.stopped = 0U;
    in.ey_mm = 1.0f;
    out = tick(40U, 1);
    CHECK(out.drive == DRIVE_STOP && out.air == AIR_KEEP && !out.step_delta_mm);
    in.found = 0U;
    CHECK(tick(40U, 1).air == AIR_KEEP);
    in.stopped = 1U;
    CHECK(tick(20U, 0).air == AIR_KEEP && m.state == MS_ALIGN);
    in.found = 1U;
    in.ey_mm = -9.0f;
    out = tick(20U, 1);
    CHECK(out.vx_mps < 0.0f && out.vy_mps < 0.0f && out.air == AIR_KEEP);
    in.ey_mm = -2.0f;
    CHECK(tick(40U, 1).drive == DRIVE_STOP && !m.frames);
    CHECK(tick(40U, 1).air == AIR_KEEP && m.frames == 1U);
    CHECK(tick(35U, 0).air == AIR_KEEP && m.frames == 1U);
    CHECK(tick(5U, 1).air == AIR_PUMP && m.state == MS_PUMP);
    CHECK(!tick(15U, 0).step_delta_mm);
    out = tick(5U, 0);
    CHECK(m.state == MS_PRESS && out.air == AIR_KEEP && !m.skipped);
    NEAR(out.step_delta_mm, 98.0f);
    NEAR(out.step_speed_mmps, 135.0f);
    NEAR(out.step_accel_mmps2, 550.0f);
}

static void test_right_drop_start(void)
{
    unsigned i;
    ++cases;
    memset(&sim, 0, sizeof(sim));
    app_mission_init(MISSION_RIGHT_DROP_TEST);
    app_link_tick(2100U);
    for (i = 0U; i < 8U; ++i) {
        app_link_tick(5U);
        app_mission_task();
    }
    CHECK(g_mission_debug.state == MS_WAIT_START);
    /* 一拍跨过整个去抖时间并不代表连续按下。 */
    sim.start_pressed = 1U;
    app_link_tick(40U);
    app_mission_task();
    CHECK(g_mission_debug.state == MS_WAIT_START && !sim.busy);
    sim.start_pressed = 0U;
    app_link_tick(5U);
    app_mission_task();
    CHECK(!sim.busy && !sim.nservo && !sim.pump && !sim.valve && !sim.vx && !sim.vy);

    ++cases;
    /* 回退后上限位应已断开，始终接地时不可再次定零、转臂。 */
    s_mission.state = MS_HOME_BACKOFF;
    sim.switch_stuck = 1U;
    app_link_tick(5U);
    app_mission_task();
    CHECK(g_mission_debug.fault && !sim.busy && !sim.ready && !sim.nservo && !sim.pump);
}

static void test_right_drop_alignment(void)
{
    mission_output_t out;
    align_at(0U);
    mission_ctrl_init(&m, MISSION_RIGHT_DROP_TEST);
    m.state = MS_ALIGN;
    in.ex_mm = 20.0f;
    out = tick(0U, 1);
    /* 模式 15 随 MISSION_DROP_TEST_MODE 切换右(-55°)/左(+55°)/第 5 站(-59.5°)。 */
    {
        float deg = (MISSION_DROP_TEST_MODE == MISSION_DROP_STATION5 ||
                     MISSION_DROP_TEST_MODE == MISSION_DROP_UNLOAD) ? MISSION_SERVO_PICK_RIGHT_DEG :
                    ((MISSION_DROP_TEST_MODE == MISSION_DROP_LEFT) ?
                     MISSION_LEFT_TEST_PICK_DEG : MISSION_RIGHT_TEST_PICK_DEG);
        float a = (deg - MISSION_SERVO_CENTER_DEG) * MISSION_SERVO_SIGN * 0.01745329252f;
        float s = sinf(a), c = cosf(a);
        float speed = fminf(MISSION_ALIGN_KP_PER_S * 0.020f, MISSION_ALIGN_MAX_MPS);
        CHECK(out.drive == DRIVE_VELOCITY);
        CHECK(fabsf(out.vx_mps - s * speed) < 0.0001f);
        CHECK(fabsf(out.vy_mps - (m.station == 5U ? 0.0f : c * speed)) < 0.0001f);
        in.ex_mm = 0.0f;
        in.ey_mm = 5.0f;
        out = tick(40U, 1);
        CHECK(m.state == MS_PULSE && (s * out.vy_mps < 0.0f));
        CHECK(m.station == 5U ? out.vx_mps == 0.0f : out.vx_mps > 0.0f);
    }
    in.stopped = 0U;
    CHECK(tick(MISSION_ALIGN_PULSE_MS, 0).drive == DRIVE_STOP);
    in.stopped = 1U;
    /* 试抓超时不能用 5 mm 兜底吸取。 */
    out = tick(MISSION_ALIGN_TIMEOUT_MS - 40U - MISSION_ALIGN_PULSE_MS, 1);
    CHECK(out.drive == DRIVE_STOP && out.air == AIR_OFF && m.state == MS_SKIP);

    /* 即使不再忙，提升途中碰到了限位或仍比就绪位置低 1 mm 都不能转仓。 */
    ++cases;
    m.state = MS_LIFT;
    in.down_mm = STEPPER_READY_MM + 1.0f;
    CHECK(!tick(5, 0).set_servo && m.state == MS_FAULT);
    m.state = MS_LIFT;
    in.down_mm = STEPPER_READY_MM;
    in.home_hit = 1U;
    out = tick(5, 0);
    CHECK(!out.set_servo && out.air == AIR_KEEP && m.state == MS_FAULT);
}

/* 第 5 站模式 14 车右臂左、模式 15 车左臂右。相机 ex 沿场地前方，ey 沿场地左方。
 * 直接送串口坐标，避免测试和固件共用同一组角度公式掩盖方向错误。 */
static void test_fifth_camera_axes(mission_mode_t mode)
{
    static const int16_t offsets[][2] = {
        {200, 0}, {-200, 0}, {0, 200}, {0, -200},
        {80, 0}, {-80, 0}, {0, 80}, {0, -80},
        {-172, 102}, {172, -102}, {102, 172}, {-102, -172}
    };
    unsigned i;
    for (i = 0; i < sizeof(offsets) / sizeof(offsets[0]); ++i) {
        float dx = offsets[i][1] * 0.1f, dy = offsets[i][0] * 0.1f;
        float sine = mode == MISSION_COMPETITION ? -0.861629f : 0.861629f;
        float left = dx * 0.507538f - dy * sine;
        float front = dx * sine + dy * 0.507538f;
        int need_left = fabsf(left) > 4.0f, need_front = fabsf(front) > 4.0f;
        unsigned k;
        ++cases;
        memset(&sim, 0, sizeof(sim));
        app_mission_init(mode);
        sim.pose.yaw_deg = mode == MISSION_COMPETITION ? -59.5f : 59.5f;
        s_mission.station = 5U;
        s_mission.state = MS_ALIGN;
        for (k = 0U; k < 1000U && !sim.pump; ++k) {
            float x = dx - sim.pose.x_m * 1000.0f;
            float y = dy - sim.pose.y_m * 1000.0f;
            app_link_tick(5U);
            if (k % 8U == 0U) {
                camera_xy((uint8_t)(k/8U), 7U, (int16_t)roundf(y*10.0f),
                          (int16_t)roundf(x*10.0f), 100U);
            }
            app_mission_task();
            if (sim.vx || sim.vy) {
                if (s_mission.vx_mps) {
                    CHECK(!s_mission.vy_mps && s_mission.vx_mps * left > 0.0f);
                    need_left = 0;
                } else {
                    CHECK(!need_left && s_mission.vy_mps * front > 0.0f);
                    need_front = 0;
                }
            }
            sim.pose.x_m += sim.vx * 0.005f;
            sim.pose.y_m += sim.vy * 0.005f;
        }
        CHECK(!need_left && !need_front && sim.pump && !sim.vx && !sim.vy);
        CHECK(fabsf(left - 1000.0f * (sim.pose.x_m*0.507538f - sim.pose.y_m*sine)) <= 4.1f);
        CHECK(fabsf(front - 1000.0f * (sim.pose.x_m*sine + sim.pose.y_m*0.507538f)) <= 4.1f);
    }
}

/* 第一站取块角相对中心为 -55°，把指定车体误差换回相机的臂系输入。 */
static void first_station_error(float x, float y)
{
    in.ex_mm = -0.819152f * x + 0.573576f * y;
    in.ey_mm =  0.573576f * x + 0.819152f * y;
}

static void test_competition_pick_window(void)
{
    align_at(0U);
    first_station_error(20.0f, 0.0f);
    NEAR(tick(0U, 1).vx_mps, 0.20f);
    align_at(0U);
    first_station_error(6.0f, 0.0f);
    NEAR(tick(0U, 1).vx_mps, 0.06f);

    /* 静止时读数由 6 变成 4：3～4 mm 之间也必须立即制动，不能继续给速或卡死。 */
    first_station_error(4.0f, 0.0f);
    mission_output_t out = tick(40U, 1);
    CHECK(out.drive == DRIVE_STOP && !out.vx_mps && !out.vy_mps);
    CHECK(!tick(35U, 0).vx_mps);
    first_station_error(3.6f, 0.0f);
    CHECK(tick(5U, 1).drive == DRIVE_STOP && m.frames == 1U);
    CHECK(tick(40U, 1).air == AIR_PUMP && m.state == MS_PUMP);

    /* 停车后的早帧即使延迟到第 45 ms 才被读取，也不能算作稳态帧。 */
    align_at(UINT32_MAX - 20U);
    first_station_error(3.6f, 0.0f);
    CHECK(tick(0U, 1).drive == DRIVE_STOP);
    first_station_error(2.8f, 0.0f);
    CHECK(tick(10U, 1).drive == DRIVE_STOP && !m.frames);
    ++in.seq;
    in.stamp_ms = in.line.now_ms;
    CHECK(tick(45U, 0).air == AIR_KEEP && !m.frames);
    first_station_error(2.0f, 0.0f);
    CHECK(tick(15U, 1).air == AIR_KEEP && m.frames == 1U);
    CHECK(tick(5U, 0).air == AIR_KEEP && m.frames == 1U);
    /* 两帧实测都在容差内，即使外推大于 4 mm 也要开泵。 */
    first_station_error(3.6f, 0.0f);
    CHECK(tick(35U, 1).air == AIR_PUMP && m.state == MS_PUMP);

    /* 纵向越过外圈就重新给速。丢失再重获也须重新进入内圈。 */
    align_at(0U);
    first_station_error(2.9f, -2.9f);
    CHECK(tick(0U, 1).drive == DRIVE_STOP);
    first_station_error(3.8f, -3.8f);
    CHECK(tick(40U, 1).drive == DRIVE_STOP && m.frames == 1U);
    first_station_error(0.0f, -4.2f);
    CHECK(tick(40U, 1).vy_mps < 0.0f && !m.frames);
    first_station_error(0.0f, -2.7f);
    CHECK(tick(40U, 1).air == AIR_KEEP && !m.frames);
    CHECK(tick(40U, 1).air == AIR_KEEP && m.frames == 1U);
    in.found = 0U;
    CHECK(tick(40U, 1).drive == DRIVE_STOP && !m.frames);
    in.found = 1U;
    first_station_error(0.0f, -4.2f);
    CHECK(tick(40U, 1).vy_mps < 0.0f && !m.frames);
    first_station_error(0.0f, -2.8f);
    CHECK(tick(40U, 1).drive == DRIVE_STOP && !out.vx_mps && !m.frames);
    CHECK(tick(40U, 1).air == AIR_KEEP && m.frames == 1U);
    CHECK(tick(40U, 1).air == AIR_PUMP && m.state == MS_PUMP);
}

static void test_continuous_align(void)
{
    mission_output_t out;
    align_at(0U);
    m.station = 5U;
    in.ey_mm = 20.0f;  /* 横向约 10 mm，纵向约 -17 mm。 */
    out = tick(0U, 1);
    CHECK(m.state == MS_ALIGN && out.vx_mps > 0.0f && !out.vy_mps);
    NEAR(out.yaw_deg, -59.5f);
    in.stopped = 0U;
    CHECK(tick(20U, 0).drive == DRIVE_VELOCITY);
    in.ey_mm = 18.0f;
    float slower = tick(20U, 1).vx_mps;
    CHECK(slower > 0.0f && slower < out.vx_mps && m.state == MS_ALIGN);
    in.ex_mm = -8.6f;
    in.ey_mm = 14.7f;
    out = tick(40U, 1);
    CHECK(out.drive == DRIVE_VELOCITY && !out.vx_mps && out.vy_mps < 0.0f);
    NEAR(out.yaw_deg, -59.5f);
    in.ex_mm = 4.0f;
    in.ey_mm = -6.9f;
    CHECK(tick(40U, 1).vy_mps > 0.0f && m.state == MS_ALIGN);
    CHECK(tick(80U, 0).drive == DRIVE_STOP);

    /* 固定小偏差下不起步才加力。检测到运动后不等下一相机帧就撤掉补偿。 */
    align_at(UINT32_MAX - 100U);
    m.station = 5U;
    in.ey_mm = 8.5f; /* 车体横向约 4.31 mm，触发视觉速度下限。 */
    NEAR(tick(0U, 1).vx_mps, 0.045f);
    NEAR(tick(60U, 1).vx_mps, 0.045f);
    NEAR(tick(40U, 1).vx_mps, 0.081f);
    for (unsigned k = 0U; k < 4U; ++k) { out = tick(40U, 1); }
    NEAR(out.vx_mps, 0.12f);
    in.stopped = 0U;
    NEAR(tick(5U, 0).vx_mps, 0.045f);
    in.ey_mm = -8.5f;
    NEAR(tick(35U, 1).vx_mps, -0.045f);

    /* 短时慢帧仍可判稳。丢序号、车又动了或帧过期均须重新确认。 */
    align_at(0U);
    in.seq = 253U;
    CHECK(tick(0U, 1).air == AIR_KEEP);
    CHECK(tick(40U, 1).air == AIR_KEEP && m.frames == 1U);
    CHECK(tick(80U, 0).drive == DRIVE_STOP);
    CHECK(tick(20U, 1).air == AIR_PUMP && in.seq == 0U);
    align_at(0U);
    CHECK(tick(0U, 1).air == AIR_KEEP);
    CHECK(tick(40U, 1).air == AIR_KEEP && m.frames == 1U);
    ++in.seq;
    CHECK(tick(40U, 1).air == AIR_KEEP && !m.frames);
    CHECK(tick(40U, 1).air == AIR_KEEP && m.frames == 1U);
    in.stopped = 0U;
    CHECK(tick(20U, 0).air == AIR_KEEP && !m.frames);
    in.stopped = 1U;
    CHECK(tick(20U, 1).air == AIR_KEEP && !m.frames);
    CHECK(tick(40U, 1).air == AIR_KEEP && m.frames == 1U);
    CHECK(tick(150U, 1).air == AIR_KEEP && !m.frames);
    CHECK(tick(40U, 1).air == AIR_KEEP && m.frames == 1U);
    CHECK(tick(40U, 1).air == AIR_PUMP);

    /* 已明显接近目标时允许跨过 5 秒继续修正，收尾窗口内改善也不无限续时。 */
    align_at(0U);
    in.ex_mm = 30.0f;
    CHECK(tick(0U, 1).drive == DRIVE_VELOCITY);
    in.ex_mm = 20.0f;
    CHECK(tick(4960U, 1).drive == DRIVE_VELOCITY);
    in.ex_mm = 18.0f;
    CHECK(tick(40U, 1).drive == DRIVE_VELOCITY && !m.skipped);
    in.ex_mm = 10.0f;
    CHECK(tick(920U, 1).drive == DRIVE_VELOCITY);
    out = tick(40U, 1);
    CHECK(out.drive == DRIVE_STOP && out.air == AIR_OFF && m.state == MS_SKIP);
}

/* 20 ms 底盘响应，加入 EMA 和一帧传输延迟。
 * 用仿真位置检查开泵残差，不能只检查控制器自己看到的滞后坐标。 */
static void test_delayed_camera(unsigned frame_ms, unsigned deadline_ms)
{
    for (unsigned station = 1U; station <= 5U; ++station) {
        float a = (station == 5U ? 59.5f : ((station & 1U) ? -55.0f : 55.0f)) * 0.01745329252f;
        float s = sinf(a), c = cosf(a);
        float x = 25.0f, y = -20.0f, fx = x, fy = y;
        float vx = 0.0f, vy = 0.0f, cx = 0.0f, cy = 0.0f;
        align_at(0U);
        m.station = (uint8_t)station;
        for (unsigned t = 0U; t <= deadline_ms; t += 5U) {
            if (t % 20U == 0U) {
                vx += 0.5f * (cx - vx);
                vy += 0.5f * (cy - vy);
            }
            x -= vx * 5.0f;
            y -= vy * 5.0f;
            in.stopped = (uint8_t)(vx*vx + vy*vy < 0.02f * 0.02f);
            if (t % frame_ms == 0U) {
                in.ex_mm = roundf((fx*s + fy*c) * 10.0f) * 0.1f;
                in.ey_mm = roundf((fx*c - fy*s) * 10.0f) * 0.1f;
                fx += 0.45f * (x - fx);
                fy += 0.45f * (y - fy);
            }
            mission_output_t out = tick(t ? 5U : 0U, t % frame_ms == 0U);
            if (out.air == AIR_PUMP) {
                CHECK(in.stopped && fabsf(x) <= 4.0f && fabsf(y) <= 4.0f);
                break;
            }
            CHECK(m.state == MS_ALIGN && (out.drive == DRIVE_STOP || out.drive == DRIVE_VELOCITY));
            cx = out.vx_mps;
            cy = out.vy_mps;
        }
        CHECK(m.state == MS_PUMP && !m.skipped);
    }
}

static void test_right_drop_camera(void)
{
    /* 按当前模式 15 的全局臂朝向（a + yaw）建立独立相机观测。 */
    const int is5 = (MISSION_DROP_TEST_MODE == MISSION_DROP_STATION5 ||
                     MISSION_DROP_TEST_MODE == MISSION_DROP_UNLOAD);
    const float deg = is5 ? MISSION_SERVO_PICK_RIGHT_DEG :
                      ((MISSION_DROP_TEST_MODE == MISSION_DROP_LEFT) ?
                       MISSION_LEFT_TEST_PICK_DEG : MISSION_RIGHT_TEST_PICK_DEG);
    const float yaw = is5 ? MISSION_STATION5_YAW_DEG : 0.0f;
    const float a_global = ((deg - MISSION_SERVO_CENTER_DEG) * MISSION_SERVO_SIGN + yaw) * 0.01745329252f;
    const float sg = sinf(a_global), cg = cosf(a_global);
    const float dx = is5 ? -8.0f : (((sg > 0.0f) ? 149.9f : -149.9f) - 179.45f * sg);
    const float dy = is5 ? 14.0f : (91.3f - 179.45f * cg);
    unsigned i;
    ++cases;
    memset(&sim, 0, sizeof(sim));
    app_mission_init(MISSION_RIGHT_DROP_TEST);
    sim.pose.yaw_deg = yaw;
    s_mission.state = MS_ALIGN;
    for (i = 0U; i < 500U && !sim.pump; ++i) {
        float x = dx - sim.pose.x_m * 1000.0f;
        float y = dy - sim.pose.y_m * 1000.0f;
        app_link_tick(5U);
        if (i % 8U == 0U) {
            camera_xy((uint8_t)(i / 8U), 7U, (int16_t)roundf((x*sg + y*cg)*10.0f),
                      (int16_t)roundf((x*cg - y*sg)*10.0f), 100U);
        }
        app_mission_task();
        if (!i) { CHECK((dx * sim.vx > 0.0f) && (dy * sim.vy > 0.0f)); }
        sim.pose.x_m += sim.vx * 0.005f;
        sim.pose.y_m += sim.vy * 0.005f;
    }
    printf("  mode 15, ideal station %u correction: x=%.2f y=%.2f mm in %u ms\n",
           (unsigned)s_mission.station, (double)sim.pose.x_m * 1000.0, (double)sim.pose.y_m * 1000.0, i * 5U);
    CHECK(sim.pump && !sim.vx && !sim.vy && s_mission.state == MS_PUMP);
    CHECK(fabsf(dx - sim.pose.x_m * 1000.0f) <= MISSION_ALIGN_TOL_MM);
    CHECK(fabsf(dy - sim.pose.y_m * 1000.0f) <= MISSION_ALIGN_TOL_MM);
}

/* OpenART 首次丢失时可能带旧坐标和 FOUND，面积为 0 的帧不能触发对准。 */
static void test_empty_area(mission_mode_t mode)
{
    unsigned i;
    ++cases;
    memset(&sim, 0, sizeof(sim));
    app_mission_init(mode);
    s_mission.state = MS_ALIGN;
    if (mode == MISSION_COMPETITION) {
        camera_xy(1U, 7U, 0, 0, 0U);
        app_mission_task();
        CHECK(!sim.pump && s_mission.state == MS_ALIGN);
        app_link_tick(40U);
        camera_xy(2U, 7U, 0, 0, 100U);
        app_mission_task();
        CHECK(!sim.pump && !s_mission.frames);
        app_link_tick(40U);
        camera_xy(3U, 7U, 0, 0, 100U);
        app_mission_task();
        CHECK(!sim.pump && s_mission.frames == 1U);
        app_link_tick(40U);
        camera_xy(4U, 7U, 0, 0, 100U);
        app_mission_task();
        CHECK(sim.pump && s_mission.state == MS_PUMP);
        return;
    }
    for (i = 1U; i <= 8U; ++i) {
        app_link_tick(40U);
        camera_xy((uint8_t)i, 7U, 0, 0, i == 4U ? 0U : 100U);
        app_mission_task();
        CHECK(sim.pump == (i == 8U));
    }
}

#if MISSION_LOG_ENABLE
static void test_log_limits(void)
{
    const volatile mission_log_station_t *s = &g_mission_log.stations[0];
    uint8_t seq = 253U;
    unsigned i;
    ++cases;
    memset(&sim, 0, sizeof(sim));
    app_mission_init(MISSION_COMPETITION);
    s_mission.state = MS_ALIGN;
    camera_xy(seq, 7U, 0, 0, 100U);
    app_link_tick(MISSION_VISION_TIMEOUT_MS);
    app_mission_task(); /* 过期 */
    CHECK(!s->events && !s->invalid);
    camera_xy(++seq, 7U, 200, 0, 0U);
    app_mission_task(); /* 面积为零 */
    CHECK(!s->events && s->invalid == 1U);
    for (i = 0; i < MLOG_MOVE_CAP + 3U; ++i) {
        app_link_tick(30U);
        camera_xy(++seq, 7U, (int16_t)(200 + i), 0, 120U);
        app_mission_task();
        app_link_tick(5U);
        app_mission_task(); /* 同一帧不可重复占槽 */
    }
    CHECK(s->first.seq == 255U && s->first.ex_dmm == 200 && !s->seq_gaps);
    CHECK(s->count == MLOG_MOVE_CAP && s->dropped == 3U && s->starts == 1U);
    ++seq; /* 人为丢一帧 */
    for (i = 0; i < MISSION_ALIGN_FRAMES + 1U; ++i) {
        app_link_tick(40U);
        camera(++seq, 7U, 10);
        app_mission_task();
    }
    CHECK(s->seq_gaps == 1U && s->dropped == 4U && s->pump.ex_dmm == 10);
    CHECK((s->events & MLOG_PUMP) && !s->moving && sim.pump);
    CHECK(!g_mission_log.stations[1].events && !g_mission_log.stations[1].count);
    memset(&sim, 0, sizeof(sim));
    app_mission_init(MISSION_COMPETITION);
    CHECK(!s->count && !s->dropped && !s->events && !s->pump.pose.ms);
    sim.ready = 1U;
    sim.servo = 30.5f;
    sim.pos = (int32_t)roundf(MISSION_DOWN_MM(130.0f) * STEPPER_STEPS_PER_MM);
    s_mission.state = MS_TRACK;
    for (i = 0; i < MLOG_BEND_CAP + 3U; ++i) {
        app_link_tick(20U);
        app_mission_task();
    }
    CHECK(g_mission_log.bend_count == MLOG_BEND_CAP && g_mission_log.bend_dropped == 3U);
    CHECK(g_mission_log.bend[0].ms == 20U && g_mission_log.bend[MLOG_BEND_CAP-1U].ms == MLOG_BEND_CAP*20U);
    app_mission_init(MISSION_RIGHT_DROP_TEST);
    app_link_tick(5U);
    app_mission_task();
    CHECK(g_mission_log.bend_count == MLOG_BEND_CAP && g_mission_log.bend_dropped == 3U);
}
#endif

static void test_height_and_line(void)
{
    ++cases;
    memset(&in, 0, sizeof(in));
    mission_ctrl_init(&m, MISSION_PICK_TEST);
    m.state = MS_AT_PICK;
    in.stopped = 1U;
    in.down_mm = MISSION_DOWN_MM(MISSION_SAFE_LIP_MM);
    in.busy = 1U;
    CHECK(!tick(5, 0).set_servo);
    in.busy = 0U;
    CHECK(tick(5, 0).set_servo);
    m.state = MS_AT_PICK;
    in.down_mm = MISSION_DOWN_MM(MISSION_SAFE_LIP_MM - 0.1f);
    CHECK(!tick(5, 0).set_servo && m.state == MS_FAULT);
    m.state = MS_TURN_TRUCK;
    in.line.chassis_arrived = 1U;
    CHECK(!tick(5, 0).set_servo);
    ++cases;
    mission_ctrl_init(&m, MISSION_LINK_TEST);
    CHECK(tick(5, 0).step_delta_mm == 0.0f);
    CHECK(tick(2000, 0).step_delta_mm < -40.0f);
    CHECK(!tick(5, 0).set_servo && m.state == MS_FAULT);
    ++cases;
    mission_ctrl_init(&m, MISSION_COMPETITION);
    m.state = MS_TRACK;
    in.line.sensor_ok = 0U;
    for (int j = 0; j < 9; ++j) { (void)tick(5, 0); }
    CHECK(tick(5, 0).drive == DRIVE_STOP && m.state == MS_FAULT);
}

int main(void)
{
#if MISSION_LOG_ENABLE
    test_log_limits();
#endif
    test_competition_launch();
    test_competition_parking();
    test_competition_fifth_move();
    test_competition_overlap();
    test_competition_stow();
    test_link();
    test_bin_interlocks();
    test_fifth_retreat();
    test_unload_turn();
    test_unload_release();
    test_vision();
    test_right_drop_start();
    test_right_drop_alignment();
    test_competition_pick_window();
    test_continuous_align();
    test_delayed_camera(40U, 1200U);
    test_delayed_camera(80U, 2000U);
    test_fifth_camera_axes(MISSION_COMPETITION);
#if MISSION_DROP_TEST_MODE == MISSION_DROP_STATION5 || MISSION_DROP_TEST_MODE == MISSION_DROP_UNLOAD
    test_fifth_camera_axes(MISSION_RIGHT_DROP_TEST);
#endif
    test_right_drop_camera();
    test_empty_area(MISSION_COMPETITION);
    test_empty_area(MISSION_RIGHT_DROP_TEST);
    test_height_and_line();
    trip(MISSION_RIGHT_DROP_TEST, NORMAL);
    trip(MISSION_RIGHT_DROP_TEST, MISS_FIRST);
    trip(MISSION_PICK_TEST, NORMAL);
    trip(MISSION_LINK_TEST, NORMAL);
    trip(MISSION_COMPETITION, NORMAL);
    trip(MISSION_PICK_TEST, EMPTY_ONCE);
    trip(MISSION_PICK_TEST, EMPTY_TWICE);
    trip(MISSION_COMPETITION, MISS_FIRST);
    trip(MISSION_COMPETITION, MISS_FIFTH);
    trip(MISSION_COMPETITION, EMPTY_VIEW);
    trip(MISSION_COMPETITION, MISS_CROSS2);
    trip(MISSION_COMPETITION, MISS_CROSS5);
    trip(MISSION_COMPETITION, SLOW_BRAKE);
    trip(MISSION_COMPETITION, OFFSET_BLOCKS);
    trip(MISSION_PICK_TEST, VERIFY_LOST);
    trip(MISSION_PICK_TEST, VERIFY_SHORT);
    printf("Mission: %d cases, %d assertions, 0 failures\n", cases, assertions);
    return 0;
}
