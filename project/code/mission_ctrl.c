#include "mission_ctrl.h"

#include <math.h>
#include "config/configLine.h"
#include "config/configMission.h"

#define DEG_TO_RAD (0.01745329252f)

static const int8_t s_sides[] = MISSION_STATION_SIDES;
static const float s_drop_mm[] = MISSION_DROP_LIPS_MM;

/* 侧站对准角与相机坐标换算须用同一组实测值。末站仍按车头转角补偿。 */
static float side_pick_deg(int side)
{
    return side == MISSION_LEFT ? MISSION_LEFT_TEST_PICK_DEG : MISSION_RIGHT_TEST_PICK_DEG;
}

static void enter(mission_ctrl_t *m, mission_state_t state, uint32_t now)
{
    m->state = state;
    m->since_ms = now;
}

static void velocity(mission_output_t *out, float vx, float vy, float yaw)
{
    out->drive = DRIVE_VELOCITY;
    out->vx_mps = vx;
    out->vy_mps = vy;
    out->yaw_deg = yaw;
}

/* 只生成一次行程指令，不改变任务状态，供边行驶边收放的并行段复用。 */
static uint8_t lift_move(mission_ctrl_t *m, const mission_input_t *in, mission_output_t *out,
                         float lip_mm)
{
    float down = MISSION_DOWN_MM(lip_mm);
    if (down < STEPPER_SOFT_MIN_MM || down > MISSION_STEPPER_MAX_DOWN_MM) {
        out->drive = DRIVE_STOP;
        m->state = MS_FAULT;
        return 0U;
    }
    out->step_delta_mm = down - in->down_mm;
    out->step_speed_mmps = MISSION_STEPPER_SPEED_MMPS;
    if (m->mode == MISSION_COMPETITION) {
        out->step_speed_mmps = MISSION_COMPETITION_LIFT_MMPS;
        out->step_accel_mmps2 = MISSION_COMPETITION_ACCEL_MMPS2;
    }
    return 1U;
}

/* 只在回零成功且本拍步进空闲时调用。越界不能静默截短后当作已到位。 */
static void lift_to(mission_ctrl_t *m, const mission_input_t *in, mission_output_t *out,
                    float lip_mm, mission_state_t next)
{
    if (lift_move(m, in, out, lip_mm)) { enter(m, next, in->line.now_ms); }
}

/* 转臂和第 5 站倒车前都要确认吸盘已离开仓口。 */
static uint8_t check_travel_height(mission_ctrl_t *m, const mission_input_t *in,
                                   mission_output_t *out, mission_state_t next)
{
    const float step_mm = 1.0f / STEPPER_STEPS_PER_MM;
    uint8_t invalid = 0U;
    if (next == MS_TURN_UNLOAD) {
        /* 整箱转出要避开主板和车轮，只接受软件上限内侧的第一个微步。 */
        invalid = (uint8_t)(in->home_hit || in->down_mm < STEPPER_SOFT_MIN_MM ||
                            in->down_mm >= STEPPER_SOFT_MIN_MM + step_mm);
    } else if (m->mode == MISSION_RIGHT_DROP_TEST || m->mode == MISSION_COMPETITION) {
        /* 取块、转仓、转中桥仍用回零就绪位。 */
        invalid = (uint8_t)(in->home_hit || fabsf(in->down_mm - STEPPER_READY_MM) > step_mm);
    }
    if (invalid || in->down_mm > MISSION_DOWN_MM(MISSION_SAFE_LIP_MM)) {
        out->drive = DRIVE_STOP;
        m->state = MS_FAULT;
        return 0U;
    }
    return 1U;
}

/* 初始化 PWM 也会转动舵机，首条指令同样经过越障高度检查。 */
static void turn(mission_ctrl_t *m, const mission_input_t *in, mission_output_t *out,
                 float servo_deg, mission_state_t next)
{
    if (!check_travel_height(m, in, out, next)) { return; }
    out->set_servo = 1U;
    out->servo_deg = servo_deg;
    enter(m, next, in->line.now_ms);
}

/* 模式 13 保留独立低速联调段。 */
static void start_line(mission_ctrl_t *m, const lf_input_t *in, mission_state_t state)
{
    line_track_init(&m->track);
    m->track.state = LT_STATE_RUN;
    m->track.seg_start_y_m = in->pose_y_m;
    m->track.last_pose_y_m = in->pose_y_m;
    enter(m, state, in->now_ms);
}

/* 比赛每拍处理红外和制动，空臂转动、预降都不能让底盘断更。
 * 到站后不再调用 line_track_step，放块完成才从 DWELL 续跑下一段。 */
static uint8_t competition_follow(mission_ctrl_t *m, const mission_input_t *in,
                                  mission_output_t *out)
{
    out->line = line_track_step(&m->track, &in->line);
    if (m->track.state == LT_STATE_FAULT) {
        out->drive = DRIVE_STOP;
        m->state = MS_FAULT;
        return 0U;
    }
    if (m->track.state == LT_STATE_DWELL || m->track.state == LT_STATE_DONE) {
        out->drive = DRIVE_STOP;
        return 1U;
    }
    if (out->line.type != LF_CMD_NONE) { out->drive = DRIVE_LINE; }
    return 0U;
}

static void competition_track(mission_ctrl_t *m, const mission_input_t *in, mission_output_t *out)
{
    uint32_t now = in->line.now_ms;
    uint8_t held = competition_follow(m, in, out);
    if (m->state == MS_FAULT) { return; }
    if (held) {
        if (m->station == 5U) {
            enter(m, MS_CROSS_STOP, now);
        } else if (m->state == MS_TRACK_TURN) {
            /* 车先到，沿用离站转臂的起始时间，停稳后补完预降。 */
            m->state = MS_TURN_PICK;
        } else {
            enter(m, MS_LOWER_OBSERVE, now);
        }
        return;
    }
    if (m->state == MS_TRACK_TURN && now - m->since_ms >= MISSION_SERVO_SETTLE_MS &&
        in->servo_cmd_at_target && !in->busy) {
        if (!check_travel_height(m, in, out, MS_TRACK)) { return; }
        lift_to(m, in, out, MISSION_OBSERVE_LIP_MM, MS_TRACK);
    }
}

/* 提块后先等胶唇越过已确认净空，再让巡线继续；到站后保持停车直到收放完成。 */
static void stow_track(mission_ctrl_t *m, const mission_input_t *in, mission_output_t *out)
{
    if (m->station == 5U) {
        out->drive = DRIVE_STOP;
        return;
    }
    if (!m->stow_departed) {
        if (in->busy || in->home_hit ||
            fabsf(in->down_mm - MISSION_DOWN_MM(MISSION_STOW_CLEAR_LIP_MM)) >
                1.0f / STEPPER_STEPS_PER_MM) {
            out->drive = DRIVE_STOP;
            return;
        }
        m->stow_departed = 1U;
    }
    if (m->stow_arrived) {
        out->drive = DRIVE_STOP;
        return;
    }
    if (competition_follow(m, in, out)) { m->stow_arrived = 1U; }
}

/* 从落地位置沿步进梯形速度曲线倒推。末段包含减速，直接用巡航速度乘时间会过早放箱。 */
static uint8_t unload_release_due(float down_mm)
{
    const float lead_s = MISSION_UNLOAD_RELEASE_LEAD_MS * 0.001f;
    const float brake_s = (MISSION_STEPPER_SPEED_MMPS - STEPPER_START_SPEED_MMPS) / STEPPER_ACCEL_MMPS2;
    const float ramp_s = (lead_s < brake_s) ? lead_s : brake_s;
    const float lead_mm = MISSION_STEPPER_SPEED_MMPS * (lead_s - ramp_s) +
                          (STEPPER_START_SPEED_MMPS + 0.5f * STEPPER_ACCEL_MMPS2 * ramp_s) * ramp_s;
    return (uint8_t)(lead_mm > 0.0f && down_mm >= MISSION_DOWN_MM(MISSION_UNLOAD_LIP_MM) - lead_mm);
}

static void finish_station(mission_ctrl_t *m, const mission_input_t *in, mission_output_t *out)
{
    if (m->station == 5U && m->mode == MISSION_COMPETITION) {
        /* 跳过末站时没有可靠吸点，按场地基准卸仓。 */
        m->start_x_m = m->state == MS_SKIP ? 0.0f : in->line.pose_x_m;
        m->start_y_m = m->state == MS_SKIP ? MISSION_BIN_NOMINAL_PICK_Y_M : in->line.pose_y_m;
        turn(m, in, out, MISSION_SINGLE_BIN_DEG, MS_BIN_PARK);
    } else if (m->station == 5U) {
        /* 模式 15 保留原倒车试验。 */
        if (!check_travel_height(m, in, out, MS_RETREAT)) { return; }
        m->start_x_m = in->line.pose_x_m;
        m->start_y_m = in->line.pose_y_m;
        enter(m, MS_RETREAT, in->line.now_ms);
    } else if (m->mode == MISSION_PICK_TEST || m->mode == MISSION_RIGHT_DROP_TEST ||
               (m->mode == MISSION_LINK_TEST && m->station >= MISSION_LINK_TEST_STATIONS)) {
        out->drive = DRIVE_STOP;
        m->state = MS_DONE;
    } else {
        ++m->station;
        m->retry = 0U;
        if (m->mode == MISSION_COMPETITION) {
            if (m->station == 5U) {
                /* 保持高位到第 5 条横线，停车后车、臂同步转向。 */
                if (!check_travel_height(m, in, out, MS_TRACK)) { return; }
                enter(m, MS_TRACK, in->line.now_ms);
            } else {
                turn(m, in, out, side_pick_deg(s_sides[m->station - 1U]), MS_TRACK_TURN);
            }
        } else {
            start_line(m, &in->line, MS_TRACK);
        }
    }
}

static float short_move_speed(float remaining, float limit)
{
    return fminf(limit, fmaxf(MISSION_BIN_CRAWL_MPS, remaining * MISSION_BIN_POSITION_KP));
}

/* B13：转到场地右方后，车头朝 -X、车左朝 +Y。短移按两轴残差闭环，
 * 不能套用底盘长程导航的 30 mm 到位窗口。 */
static void unload_bin(mission_ctrl_t *m, const mission_input_t *in, mission_output_t *out)
{
    const uint32_t now = in->line.now_ms;
    const uint32_t elapsed = now - m->since_ms;
    const float yaw = MISSION_BIN_YAW_DEG;
    const float yaw_error = fabsf(in->yaw_deg - yaw);
    const float front = in->line.pose_x_m - m->start_x_m + MISSION_BIN_FORWARD_M;
    const float left = m->start_y_m + MISSION_BIN_LEFT_M - in->line.pose_y_m;
    const float distance = sqrtf(front * front + left * left);

    out->drive = DRIVE_STOP;
    if (elapsed >= MISSION_BIN_PHASE_TIMEOUT_MS || in->busy ||
        !isfinite(distance) || !isfinite(yaw_error) ||
        !check_travel_height(m, in, out, m->state)) {
        m->state = MS_FAULT;
        return;
    }
    switch (m->state) {
    case MS_BIN_PARK:
        if (in->stopped && in->servo_cmd_at_target) {
            out->drive = DRIVE_TURN_TO;
            out->yaw_deg = yaw;
            enter(m, MS_BIN_TURN, now);
        }
        break;
    case MS_BIN_TURN:
        out->drive = DRIVE_KEEP;
        if (in->line.chassis_arrived && in->stopped && yaw_error <= MISSION_BIN_YAW_TOL_DEG) {
            m->bin_quiet_since_ms = now;
            enter(m, MS_BIN_APPROACH, now);
        }
        break;
    case MS_BIN_APPROACH:
        if (distance > MISSION_BIN_POSITION_TOL_M) {
            float scale = short_move_speed(distance, MISSION_BIN_APPROACH_MPS) / distance;
            velocity(out, left * scale, front * scale, yaw);
            m->bin_quiet_since_ms = now;
        } else if (yaw_error > MISSION_BIN_YAW_TOL_DEG) {
            /* 位置已到，允许航向闭环消除剩余偏角，禁止带偏角抽销。 */
            velocity(out, 0.0f, 0.0f, yaw);
            m->bin_quiet_since_ms = now;
        } else if (!in->stopped) {
            m->bin_quiet_since_ms = now;
        } else if (now - m->bin_quiet_since_ms >= MISSION_BIN_STOP_MS) {
            enter(m, MS_BIN_OPEN, now);
        }
        break;
    case MS_BIN_OPEN:
    case MS_BIN_LAND:
        if (!in->stopped || yaw_error > MISSION_BIN_YAW_TOL_DEG ||
            distance > MISSION_BIN_POSITION_TOL_M) {
            m->state = MS_FAULT;
        } else if (m->state == MS_BIN_OPEN) {
            if (in->pins_open_cmd) { enter(m, MS_BIN_LAND, now); }
            else { out->open_pins = 1U; }
        } else if (!in->pins_open_cmd) {
            m->state = MS_FAULT;
        } else if (elapsed >= MISSION_BIN_LAND_MS) {
            m->start_x_m = in->line.pose_x_m;
            m->bin_quiet_since_ms = now;
            enter(m, MS_BIN_EXIT, now);
        }
        break;
    case MS_BIN_EXIT: {
        /* 前叉直退，全程保持抽销。刹车会清轮速滤波，待测速稳定后再交给按键。 */
        const float remaining = MISSION_BIN_EXIT_M - (in->line.pose_x_m - m->start_x_m);
        if (!in->pins_open_cmd) {
            m->state = MS_FAULT;
        } else if (remaining > 0.0f) {
            velocity(out, 0.0f, -short_move_speed(remaining, MISSION_BIN_EXIT_MPS), yaw);
            m->bin_quiet_since_ms = now;
        } else if (!in->stopped) {
            m->bin_quiet_since_ms = now;
        } else if (now - m->bin_quiet_since_ms >= MISSION_BIN_STOP_MS) {
            m->state = MS_DONE;
        }
        break;
    }
    default:
        m->state = MS_FAULT;
        break;
    }
}

static void skip_station(mission_ctrl_t *m, const mission_input_t *in, mission_output_t *out)
{
    ++m->skipped;
    m->empty = 1U;
    out->drive = DRIVE_STOP;
    out->air = AIR_OFF;
    lift_to(m, in, out, MISSION_TRAVEL_LIP_MM, MS_SKIP);
}

/* 预测值只能提前减速或停车，不能单独触发加速、反向或吸取。 */
static float approach_error(float measured, float predicted)
{
    if (fabsf(measured) <= MISSION_VISUAL_STOP_MM || fabsf(predicted) <= MISSION_VISUAL_STOP_MM ||
        measured * predicted <= 0.0f) { return 0.0f; }
    return fabsf(predicted) < fabsf(measured) ? predicted : measured;
}

/* 进入停车区后先等测速稳定，再核对两帧。帧到达时刻和任务时钟都允许回绕。 */
static void confirm_pick(mission_ctrl_t *m, const mission_input_t *in, mission_output_t *out,
                         uint8_t fresh)
{
    uint32_t now = in->line.now_ms;
    if (!in->stopped) {
        m->align_phase = ALIGN_BRAKE;
        return;
    }
    if (m->align_phase == ALIGN_BRAKE) {
        m->align_phase = ALIGN_CONFIRM;
        m->since_ms = now;
    }
    uint32_t quiet = now - m->since_ms;
    if (!fresh || quiet < MISSION_VISUAL_QUIET_MS ||
        now - in->stamp_ms > quiet - MISSION_VISUAL_QUIET_MS) { return; }
    if (++m->frames >= MISSION_VISUAL_CONFIRM_FRAMES) {
        out->air = AIR_PUMP;
        enter(m, MS_PUMP, now);
    }
}

/* 模式 14 每个新帧重算速度，帧间只刷新底盘指令。 */
static void align_competition(mission_ctrl_t *m, const mission_input_t *in, mission_output_t *out,
                              float x, float y, float yaw, uint8_t fresh, uint8_t previous)
{
    const uint32_t now = in->line.now_ms;
    out->drive = DRIVE_STOP;
    if (m->align_used_ms >= MISSION_ALIGN_TIMEOUT_MS && m->align_used_ms >= m->align_grace_ms) {
        if (in->stopped) { skip_station(m, in, out); }
        return;
    }
    if (!in->stopped) {
        m->frames = 0U;
        m->since_ms = now;
    }
    /* 断流、丢目标或跳号后须从内圈重新进入，不能继承上一段的停车资格。 */
    if (!previous || !m->have_target) { m->align_phase = ALIGN_APPROACH; }
    if (fresh && m->align_phase == ALIGN_WAIT_FRAME) {
        m->align_phase = ALIGN_APPROACH;
        m->vx_mps = m->vy_mps = 0.0f;
    }
    if (!m->have_target) { return; }
    if (fresh) {
        float error = fmaxf(fabsf(x), fabsf(y));

        /* 只在原窗口内延长，抖动、重复帧和反复重获都不能无限续时。 */
        if (m->align_used_ms < MISSION_ALIGN_TIMEOUT_MS &&
            (!m->align_grace_ms || error + MISSION_VISUAL_PROGRESS_MM <= m->best_error_mm)) {
            m->best_error_mm = error;
            m->align_grace_ms = m->align_used_ms + MISSION_VISUAL_GRACE_MS;
        }
        /* 实测双轴进入 4 mm 即请求制动，避免 3～4 mm 间停在 Approach 反复给速。 */
        if (error > MISSION_ALIGN_TOL_MM) {
            /* 重新起步时，停车前的偏差已不能反映这一拍的运动趋势。 */
            if (m->align_phase != ALIGN_APPROACH) { previous = 0U; }
            m->align_phase = ALIGN_APPROACH;
            m->frames = 0U;
        } else if (m->align_phase == ALIGN_APPROACH) {
            m->align_phase = ALIGN_BRAKE;
            m->vx_mps = m->vy_mps = 0.0f;
        }
    }
    if (m->align_phase == ALIGN_BRAKE || m->align_phase == ALIGN_CONFIRM) {
        confirm_pick(m, in, out, fresh);
        return;
    }
    if (now - m->last_frame_ms >= MISSION_VISUAL_HOLD_MS) { return; }
    if (fresh) {
        /* 静止时画面抖动不代表车在靠近，不能用外推值反复打断起步。 */
        uint8_t predict = (uint8_t)(previous && !in->stopped);
        float px = predict ? x + MISSION_VISUAL_LEAD_FRAMES * (x - m->prev_x_mm) : x;
        float py = predict ? y + MISSION_VISUAL_LEAD_FRAMES * (y - m->prev_y_mm) : y;
        m->prev_x_mm = x;
        m->prev_y_mm = y;
        x = approach_error(x, px);
        y = approach_error(y, py);
        /* 末站满载时先横移，停止横向给速后即可修正纵向。 */
        if (m->station == 5U && x != 0.0f) { y = 0.0f; }
        /* 仅累计同方向等待起步的时间。换轴、反向、重获目标都重新起步。 */
        if (!previous || x * m->vx_mps + y * m->vy_mps <= 0.0f) { m->since_ms = now; }
        float distance = sqrtf(x * x + y * y);
        float speed = fminf(MISSION_ALIGN_MAX_MPS,
                            fmaxf(MISSION_VISUAL_MIN_MPS, MISSION_VISUAL_KP_PER_S * 0.001f * distance));
        float scale = distance > 0.0f ? speed / distance : 0.0f;
        m->vx_mps = x * scale;
        m->vy_mps = y * scale;
    }
    if (m->vx_mps != 0.0f || m->vy_mps != 0.0f) {
        /* 运动中不长时间追旧坐标。留在速度闭环，避免慢帧间反复清轮速滤波。 */
        if (!in->stopped && now - m->last_frame_ms >= MISSION_VISUAL_COAST_MS) {
            m->align_phase = ALIGN_WAIT_FRAME;
        }
        if (m->align_phase == ALIGN_WAIT_FRAME) {
            velocity(out, 0.0f, 0.0f, yaw);
            return;
        }
        float boost = 1.0f;
        uint32_t waiting = now - m->since_ms;
        if (waiting > MISSION_VISUAL_STALL_MS) {
            float seconds = (waiting - MISSION_VISUAL_STALL_MS) * 0.001f;
            float start = fminf(MISSION_VISUAL_START_MPS,
                                MISSION_VISUAL_MIN_MPS + MISSION_VISUAL_START_ACCEL * seconds);
            float speed = sqrtf(m->vx_mps * m->vx_mps + m->vy_mps * m->vy_mps);
            if (start > speed) { boost = start / speed; }
        }
        velocity(out, m->vx_mps * boost, m->vy_mps * boost, yaw);
    }
}

void mission_ctrl_init(mission_ctrl_t *m, mission_mode_t mode)
{
    *m = (mission_ctrl_t){0};
    m->mode = mode;
    m->track.competition = (uint8_t)(mode == MISSION_COMPETITION);
    m->station = (mode == MISSION_RIGHT_DROP_TEST &&
                  (MISSION_DROP_TEST_MODE == MISSION_DROP_STATION5 ||
                   MISSION_DROP_TEST_MODE == MISSION_DROP_UNLOAD)) ? 5U : 1U;
    if (mode == MISSION_RIGHT_DROP_TEST) { m->state = MS_WAIT_KEY_UP; }
}

mission_output_t mission_ctrl_step(mission_ctrl_t *m, const mission_input_t *in)
{
    mission_output_t out = {0};
    const uint32_t now = in->line.now_ms;
    const uint32_t elapsed = now - m->since_ms;
    const uint8_t direct = (uint8_t)(m->mode == MISSION_RIGHT_DROP_TEST);
    const uint8_t competition = (uint8_t)(m->mode == MISSION_COMPETITION);
    const uint8_t before_launch = (uint8_t)(competition && m->state == MS_LOWER_OBSERVE &&
                                            !m->track.station);
    const uint8_t high_drop = (uint8_t)(direct || competition);
    const uint8_t drop5 = (uint8_t)(direct && (MISSION_DROP_TEST_MODE == MISSION_DROP_STATION5 ||
                                               MISSION_DROP_TEST_MODE == MISSION_DROP_UNLOAD));
    const uint8_t drop_unload = (uint8_t)(direct && MISSION_DROP_TEST_MODE == MISSION_DROP_UNLOAD);
    const int side = direct ? ((MISSION_DROP_TEST_MODE == MISSION_DROP_LEFT) ? MISSION_LEFT : MISSION_RIGHT) :
                     ((m->mode == MISSION_PICK_TEST) ? MISSION_TEST_PICK_SIDE : s_sides[m->station - 1U]);
    const uint8_t bin = (uint8_t)(side == MISSION_LEFT);
    const float pick_deg = (high_drop && m->station != 5U) ? side_pick_deg(side) :
                           (bin ? MISSION_SERVO_PICK_LEFT_DEG : MISSION_SERVO_PICK_RIGHT_DEG);
    const float yaw = (m->station != 5U) ? 0.0f :
                      (competition ? -MISSION_STATION5_YAW_DEG : MISSION_STATION5_YAW_DEG);
    const uint8_t fresh = (uint8_t)(in->valid && (!m->have_seq || in->seq != m->last_seq) &&
                                    (now - in->stamp_ms < MISSION_VISION_TIMEOUT_MS));

    out.step_accel_mmps2 = STEPPER_ACCEL_MMPS2;
    if (m->state >= MS_BIN_PARK && m->state <= MS_BIN_EXIT) {
        unload_bin(m, in, &out);
        return out;
    }

    /* 起点没有物块，检查 0x12 通信即可。利用预降时间收帧，不另加发车延时。 */
    if (before_launch && (!in->valid || now - m->last_frame_ms >= MISSION_VISION_TIMEOUT_MS)) {
        m->frames = 0U;
    }
    /* 5 ms 读同一帧不能累加判稳。移动途中也消费序号，落稳后只认新帧。 */
    if (fresh) {
        if ((before_launch || m->state == MS_ALIGN) && m->have_seq &&
            (in->seq != (uint8_t)(m->last_seq + 1U) ||
             (competition && in->stamp_ms - m->last_frame_ms >= MISSION_VISION_TIMEOUT_MS))) {
            m->frames = 0U;  /* 丢帧不跨过去累计连续判稳，255→0 正常 */
            m->have_target = 0U;
        }
        if (before_launch && m->frames < MISSION_CAMERA_START_FRAMES) { ++m->frames; }
        m->have_seq = 1U;
        m->last_seq = in->seq;
        m->last_frame_ms = in->stamp_ms;
    }
    /* 空臂预降和行驶中收放时持续刷新巡线或末站前移。停车后仍要等步进完成再观察。 */
    if (in->busy && !(competition &&
                      (m->state == MS_TRACK || m->state == MS_FORWARD_FIFTH || m->state == MS_STOW)) &&
        !(m->state == MS_DROP && m->unloading && unload_release_due(in->down_mm))) {
        return out;
    }

    switch (m->state) {
    case MS_WAIT_KEY_UP:
    case MS_WAIT_START: {
        /* 先松手再按下，只有连续的 5 ms 采样才计入去抖。 */
        uint8_t wait_press = (uint8_t)(m->state == MS_WAIT_START);
        m->since_ms = now;
        if (now < LINE_TRACK_WARMUP_MS || elapsed != MISSION_TASK_MS ||
            in->start_pressed != wait_press) {
            m->key_stable_ms = 0U;
        } else {
            m->key_stable_ms += MISSION_TASK_MS;
            if (m->key_stable_ms >= MISSION_START_DEBOUNCE_MS) {
                m->key_stable_ms = 0U;
                enter(m, wait_press ? MS_START : MS_WAIT_START, now);
            }
        }
        break;
    }
    case MS_START:
        /* app_link_init 清零时基，先静置完成 IMU 标定。 */
        if (now < LINE_TRACK_WARMUP_MS) { break; }
        out.drive = DRIVE_STOP;
        out.step_delta_mm = -MISSION_HOME_SEARCH_MM;
        out.step_speed_mmps = STEPPER_HOME_FAST_MMPS;
        enter(m, MS_HOME_FAST, now);
        break;
    case MS_HOME_FAST:
    case MS_HOME_SLOW:
        if (!in->home_hit) {
            m->state = MS_FAULT;
            break;
        }
        out.zero_stepper = (uint8_t)(m->state == MS_HOME_SLOW);
        out.step_delta_mm = out.zero_stepper ? STEPPER_READY_MM : STEPPER_HOME_BACKOFF_MM;
        out.step_speed_mmps = STEPPER_HOME_SLOW_MMPS;
        enter(m, out.zero_stepper ? MS_READY : MS_HOME_BACKOFF, now);
        break;
    case MS_HOME_BACKOFF:
        if (high_drop && in->home_hit) {
            m->state = MS_FAULT;
            break;
        }
        out.step_delta_mm = -STEPPER_HOME_SLOW_SEARCH_MM;
        out.step_speed_mmps = STEPPER_HOME_SLOW_MMPS;
        enter(m, MS_HOME_SLOW, now);
        break;
    case MS_READY:
        if (competition) {
            /* 起步前做完首站空臂转向和观察高度定位。 */
            turn(m, in, &out, pick_deg, MS_TURN_PICK);
        } else if (drop5) {
            out.drive = DRIVE_TURN_BY;
            out.yaw_deg = yaw;
            enter(m, MS_TURN_FIFTH, now);
        } else if (m->mode == MISSION_PICK_TEST || direct) {
            enter(m, MS_AT_PICK, now);
        } else {
            turn(m, in, &out, MISSION_SERVO_CENTER_DEG, MS_CENTER_START);
        }
        break;
    case MS_CENTER_START:
        if (elapsed >= MISSION_SERVO_SETTLE_MS) {
            start_line(m, &in->line, MS_TRACK);
        }
        break;
    case MS_TRACK_TURN:
    case MS_TRACK:
    case MS_ADVANCE: {
        if (competition) {
            competition_track(m, in, &out);
            break;
        }
        lf_output_t cmd = line_track_step(&m->track, &in->line);
        if (cmd.type == LF_CMD_STOP) {
            out.drive = DRIVE_STOP;
            m->state = MS_FAULT;
        } else if (cmd.type == LF_CMD_MOVE_TO) {
            out.drive = DRIVE_STOP;
            enter(m, MS_CROSS_STOP, now);
        } else if (m->state == MS_ADVANCE &&
                   in->line.pose_y_m - m->start_y_m >= MISSION_PRE_PICK_ADVANCE_M) {
            out.drive = DRIVE_STOP;
            enter(m, MS_AT_PICK, now);
        } else if (cmd.type == LF_CMD_VELOCITY) {
            float scale = 1.0f;
            if (m->state == MS_ADVANCE && cmd.vy_mps > MISSION_SHORT_MOVE_MPS) {
                scale = MISSION_SHORT_MOVE_MPS / cmd.vy_mps;
            }
            velocity(&out, cmd.vx_mps * scale, cmd.vy_mps * scale, 0.0f);
        }
        break;
    }
    case MS_CROSS_STOP:
        if (!in->stopped) { break; }
        if (m->station == 5U) {
            if (competition) {
                turn(m, in, &out, pick_deg, MS_TURN_FIFTH);
                if (m->state == MS_FAULT) { break; }
            } else {
                if (!check_travel_height(m, in, &out, MS_TURN_FIFTH)) { break; }
                enter(m, MS_TURN_FIFTH, now);
            }
            out.drive = DRIVE_TURN_BY;
            out.yaw_deg = yaw;
        } else {
            m->start_y_m = in->line.pose_y_m;
            start_line(m, &in->line, MS_ADVANCE);
        }
        break;
    case MS_TURN_FIFTH:
    case MS_FORWARD_FIFTH: {
        float dx, dy;
        if (competition && (elapsed >= MISSION_STATION5_PHASE_TIMEOUT_MS ||
                            !isfinite(in->line.pose_x_m) || !isfinite(in->line.pose_y_m) ||
                            !isfinite(in->yaw_deg))) {
            out.drive = DRIVE_STOP;
            m->state = MS_FAULT;
            break;
        }
        if (m->state == MS_TURN_FIFTH) {
            if (!in->line.chassis_arrived) { break; }
            if (competition) {
                /* 车先到角也等空臂跟上。转向全程保持高位，只在前移段预降。 */
                if (!in->servo_cmd_at_target || elapsed < MISSION_SERVO_SETTLE_MS) { break; }
                if (!check_travel_height(m, in, &out, MS_FORWARD_FIFTH)) { break; }
                lift_to(m, in, &out, MISSION_OBSERVE_LIP_MM, MS_FORWARD_FIFTH);
            } else {
                enter(m, MS_FORWARD_FIFTH, now);
            }
            m->start_y_m = in->line.pose_y_m;
            break;
        }
        /* 转车后沿场地 +Y 走 145 mm，比赛同时收回偏离中线的 X。 */
        dy = MISSION_STATION5_ADVANCE_M - (in->line.pose_y_m - m->start_y_m);
        dx = competition ? -in->line.pose_x_m : 0.0f;
        if (dy <= 0.0f && fabsf(dx) <= LINE_TRACK_TRIM_TOL_M) {
            out.drive = DRIVE_STOP;
            enter(m, MS_AT_PICK, now);
        } else if (competition) {
            float a = in->yaw_deg * DEG_TO_RAD;
            float c = cosf(a), s = sinf(a);
            float distance, scale;
            /* 前移到位后只修横向，收尾时不追逐容差内的横向噪声。 */
            dy = fmaxf(dy, 0.0f);
            if (dy < LINE_TRACK_TRIM_TOL_M && fabsf(dx) <= LINE_TRACK_TRIM_TOL_M) { dx = 0.0f; }
            distance = sqrtf(dx * dx + dy * dy);
            scale = short_move_speed(distance, MISSION_COMPETITION_ADVANCE_MPS) / distance;
            velocity(&out, (c * dx - s * dy) * scale, (s * dx + c * dy) * scale, yaw);
        } else {
            float a = yaw * DEG_TO_RAD;
            velocity(&out, -sinf(a) * MISSION_SHORT_MOVE_MPS, cosf(a) * MISSION_SHORT_MOVE_MPS, yaw);
        }
        break;
    }
    case MS_AT_PICK:
        if (competition) {
            /* 末站已发过预降，沿用同一套高度、停稳和指令角校验。 */
            enter(m, MS_LOWER_OBSERVE, now);
        } else if (in->stopped) {
            turn(m, in, &out, pick_deg, MS_TURN_PICK);
        }
        break;
    case MS_TURN_PICK:
        if (elapsed >= MISSION_SERVO_SETTLE_MS &&
            (!competition || (in->servo_cmd_at_target && in->stopped))) {
            /* 先停车、后完成转臂的路径也要在预降前复查就绪位。 */
            if (competition && !check_travel_height(m, in, &out, MS_LOWER_OBSERVE)) { break; }
            lift_to(m, in, &out, MISSION_OBSERVE_LIP_MM, MS_LOWER_OBSERVE);
        }
        break;
    case MS_LOWER_OBSERVE:
        if (competition) {
            if (in->home_hit || fabsf(in->down_mm - MISSION_DOWN_MM(MISSION_OBSERVE_LIP_MM)) >
                                1.0f / STEPPER_STEPS_PER_MM) {
                out.drive = DRIVE_STOP;
                m->state = MS_FAULT;
                break;
            }
            if (!in->stopped || !in->servo_cmd_at_target) { break; }
            if (before_launch) {
                if (m->frames >= MISSION_CAMERA_START_FRAMES) { enter(m, MS_TRACK, now); }
                else { out.drive = DRIVE_STOP; }
                break;
            }
        }
        enter(m, MS_OBSERVE, now);
        break;
    case MS_OBSERVE:
        if (elapsed >= (competition ? MISSION_COMPETITION_OBSERVE_MS : MISSION_OBSERVE_SETTLE_MS)) {
            m->frames = 0U;
            m->have_target = 0U;
            m->align_grace_ms = 0U;
            /* 同一站补吸共用微调时间，升降和保压时间不计入。 */
            m->align_start_ms = now - (m->retry ? m->align_used_ms : 0U);
            enter(m, MS_ALIGN, now);
        }
        break;
    case MS_ALIGN:
    case MS_PULSE:
    case MS_PAUSE: {
        float x = 0.0f, y = 0.0f, scale;
        uint8_t aligned = 0U;
        float e;
        uint8_t previous = m->have_target;
        uint8_t usable = (uint8_t)(in->valid && in->found && in->mm_valid &&
                                    now - m->last_frame_ms < MISSION_VISION_TIMEOUT_MS);
        if (fresh) {
            m->have_target = (uint8_t)(usable &&
                (!competition || now - in->stamp_ms < MISSION_VISUAL_HOLD_MS));
        }
        if (!usable || !m->have_target) {
            m->have_target = 0U;
            m->frames = 0U;
            out.drive = DRIVE_STOP;
            if (m->state == MS_PULSE) { enter(m, MS_PAUSE, now); }
        } else if (!competition || fresh) {
            /* 臂系 +X 沿臂向外、+Y 朝左，换算车体横向、纵向偏差。 */
            float a = (pick_deg - MISSION_SERVO_CENTER_DEG) * MISSION_SERVO_SIGN * DEG_TO_RAD;
            float s = sinf(a), c = cosf(a);
            x = in->ex_mm * s + in->ey_mm * c;
            y = in->ex_mm * c - in->ey_mm * s;
            aligned = (uint8_t)(fabsf(x) <= MISSION_ALIGN_TOL_MM && fabsf(y) <= MISSION_ALIGN_TOL_MM);
        }
        m->align_used_ms = now - m->align_start_ms;
        if (competition) {
            align_competition(m, in, &out, x, y, yaw, fresh, previous);
            break;
        }
        e = sqrtf(in->ex_mm * in->ex_mm + in->ey_mm * in->ey_mm);
        if (m->align_used_ms >= MISSION_ALIGN_TIMEOUT_MS) {
            if (!high_drop && m->have_target && e <= MISSION_ALIGN_FALLBACK_MM) {
                out.drive = DRIVE_STOP;
                out.air = AIR_PUMP;
                enter(m, MS_PUMP, now);
            } else {
                skip_station(m, in, &out);
            }
            break;
        }
        if (!m->have_target) { break; }

        if (m->state == MS_PAUSE) {
            if (m->station == 5U && !in->stopped) { break; }
            /* 静拍期间收到的帧不能在等待结束后重复使用。 */
            if (!fresh || elapsed < MISSION_ALIGN_PAUSE_MS ||
                now - in->stamp_ms > elapsed - MISSION_ALIGN_PAUSE_MS) { break; }
            enter(m, MS_ALIGN, now);
        }

        if (m->station == 5U) {
            /* 满载斜移时纵向容易先动。先让四轮单独横移，再按新帧修正前后。 */
            if (fabsf(x) > MISSION_ALIGN_TOL_MM) {
                y = 0.0f;
                e = fabsf(x);
            } else {
                x = 0.0f;
                e = fabsf(y);
            }
        }
        if (m->state == MS_PULSE) {
            /* 第 5 站一旦起动就停下复拍。新帧要求换轴或反向时也不能沿旧方向继续推。 */
            uint8_t stop_fifth = (uint8_t)(m->station == 5U &&
                (!in->stopped || (fresh && x * m->vx_mps + y * m->vy_mps <= 0.0f)));
            if (in->stopped) { m->since_ms = now; }
            if (stop_fifth || (fresh && aligned) ||
                now - m->since_ms >= MISSION_ALIGN_PULSE_MS ||
                now - m->pulse_start_ms >= MISSION_ALIGN_PULSE_MAX_MS) {
                out.drive = DRIVE_STOP;
                enter(m, MS_PAUSE, now);
            } else {
                velocity(&out, m->vx_mps, m->vy_mps, yaw);
            }
            break;
        }
        if (aligned) {
            out.drive = DRIVE_STOP;
            if (!in->stopped) {
                m->frames = 0U;
            } else if (fresh && ++m->frames >= MISSION_ALIGN_FRAMES) {
                out.air = AIR_PUMP;
                enter(m, MS_PUMP, now);
            }
            break;
        }
        m->frames = 0U;
        if (e > MISSION_ALIGN_COARSE_MM) {
            scale = MISSION_ALIGN_KP_PER_S * 0.001f;
            if (scale * e > MISSION_ALIGN_MAX_MPS) { scale = MISSION_ALIGN_MAX_MPS / e; }
        } else if (m->station == 5U && !in->stopped) {
            /* 粗调时已在移动，直接停下复拍，避免切入点动时又加速一拍。 */
            out.drive = DRIVE_STOP;
            enter(m, MS_PAUSE, now);
            break;
        } else {
            scale = MISSION_ALIGN_PULSE_SPEED_MPS / e;
            m->pulse_start_ms = now;
            enter(m, MS_PULSE, now);
        }
        m->vx_mps = x * scale;
        m->vy_mps = y * scale;
        velocity(&out, m->vx_mps, m->vy_mps, yaw);
        break;
    }
    case MS_PUMP:
        if (elapsed >= (competition ? MISSION_COMPETITION_PUMP_LEAD_MS : MISSION_PUMP_LEAD_MS)) {
            float lip = m->unloading ? MISSION_BRIDGE_LIP_MM - MISSION_BRIDGE_PRESS_MM :
                        MISSION_BLOCK_TOP_MM - MISSION_PICK_PRESS_MM - m->retry * MISSION_RETRY_EXTRA_MM;
            lift_to(m, in, &out, lip, MS_PRESS);
        }
        break;
    case MS_PRESS:
        enter(m, MS_HOLD, now);
        break;
    case MS_HOLD:
        if (elapsed >= (m->unloading ? MISSION_BRIDGE_HOLD_MS : MISSION_VACUUM_HOLD_MS)) {
            float lip = high_drop ? MISSION_STEPPER_HOME_READY_LIP_MM : MISSION_TRAVEL_LIP_MM;
            if (m->unloading) {
                /* 下行量向上取整到整步数，避免四舍五入越过 1 mm 软件上限。 */
                const float top_steps = ceilf(STEPPER_SOFT_MIN_MM * STEPPER_STEPS_PER_MM);
                lip = MISSION_STEPPER_HOME_READY_LIP_MM + STEPPER_READY_MM - top_steps / STEPPER_STEPS_PER_MM;
            }
            if (competition && !m->unloading) {
                if (!lift_move(m, in, &out, lip)) { break; }
                m->stow_departed = 0U;
                m->stow_arrived = 0U;
                m->stow_phase = STOW_LIFT_TOP;
                enter(m, MS_STOW, now);
            } else {
                lift_to(m, in, &out, lip, MS_LIFT);
            }
        }
        break;
    case MS_LIFT:
        if (m->unloading) {
            /* 步进结束后才开始计时，悬箱期间保持抽气和中桥角。 */
            if (check_travel_height(m, in, &out, MS_TURN_UNLOAD)) {
                enter(m, MS_UNLOAD_TOP, now);
            }
        } else if (high_drop) {
            const uint8_t single_bin = (uint8_t)(competition || (direct && MISSION_DROP_TEST_MODE == MISSION_DROP_RIGHT));
            const float bin_deg = single_bin ? MISSION_SINGLE_BIN_DEG :
                                  (bin ? MISSION_SERVO_BIN_LEFT_DEG : MISSION_SERVO_BIN_RIGHT_DEG);
            turn(m, in, &out, bin_deg, MS_TURN_BIN);
        } else {
            m->frames = 0U;
            m->empty = 0U;
            enter(m, MS_VERIFY, now);
        }
        break;
    case MS_VERIFY:
        /* FOUND=0 是相机已回报原处为空，断流则没有证据。25 Hz 三帧可能需 120 ms。 */
        if (fresh && m->frames < MISSION_VERIFY_FRAMES &&
            in->stamp_ms - m->since_ms <= MISSION_VISION_TIMEOUT_MS) {
            ++m->frames;
            if (in->in_pick_roi) { m->empty = 1U; }
        }
        if (elapsed < MISSION_VERIFY_MS) { break; }
        if (m->frames < MISSION_VERIFY_FRAMES) {
            if (elapsed < MISSION_VISION_TIMEOUT_MS) { break; }
            /* 不足三帧不能确认空吸，即使前两帧有 ROI 也保持真空入仓。 */
            m->empty = 0U;
            ++m->unverified;
        }
        if (m->empty) {
            if (!m->retry) {
                m->retry = 1U;
                out.air = AIR_OFF;
                lift_to(m, in, &out, MISSION_OBSERVE_LIP_MM, MS_LOWER_OBSERVE);
            } else {
                skip_station(m, in, &out);
            }
        } else {
            turn(m, in, &out, bin ? MISSION_SERVO_BIN_LEFT_DEG : MISSION_SERVO_BIN_RIGHT_DEG, MS_TURN_BIN);
        }
        break;
    case MS_RETREAT: {
        /* 保持 +59.5° 一次倒车到位：99.4% 纯纵向倒车避开麦轮横向打滑，末段平滑收速。 */
        const float a = MISSION_STATION5_YAW_DEG * DEG_TO_RAD;
        const float c = cosf(a), s = sinf(a);
        const float bx = MISSION_STATION5_RETREAT_LEFT_M;
        const float by = -MISSION_STATION5_RETREAT_BACK_M;
        const float len = sqrtf(bx * bx + by * by);
        const float gx = (c * bx + s * by) / len;
        const float gy = (-s * bx + c * by) / len;
        const float proj = (in->line.pose_x_m - m->start_x_m) * gx +
                           (in->line.pose_y_m - m->start_y_m) * gy;
        const float rem = len - proj;
        if (rem > 0.0f) {
            float spd = MISSION_RETREAT_SPEED_MPS;
            if (rem < MISSION_RETREAT_DECEL_DIST_M) {
                spd = MISSION_RETREAT_MIN_MPS +
                      (MISSION_RETREAT_SPEED_MPS - MISSION_RETREAT_MIN_MPS) *
                      (rem / MISSION_RETREAT_DECEL_DIST_M);
            }
            velocity(&out, (bx / len) * spd, (by / len) * spd, MISSION_STATION5_YAW_DEG);
        } else {
            out.drive = DRIVE_STOP;
            if (!in->stopped) { break; }
            if (direct && !drop_unload) {
                m->state = MS_DONE;
            } else {
                /* 倒车全程保持原臂角，里程到位且车速降下来后才转向中桥。 */
                m->unloading = 1U;
                turn(m, in, &out, MISSION_SERVO_CENTER_DEG, MS_TURN_BRIDGE);
            }
        }
        break;
    }
    case MS_TURN_BIN:
        /* 模式 14 把原来转仓后的部分等待留给泄气。舵机在本拍末更新，
         * 每次仍需转动时重置计时，合并节拍也不会在转动途中开阀。 */
        if (competition && !in->servo_cmd_at_target) {
            m->since_ms = now;
            break;
        }
        if (elapsed < (competition ? MISSION_BIN_SETTLE_MS : MISSION_SERVO_SETTLE_MS)) { break; }
        if (!high_drop) {
            /* 按各仓实际完成次数选层。跳过一站后不从空层上方抛块。 */
            lift_to(m, in, &out, s_drop_mm[m->loaded[bin]], MS_DROP);
            break;
        }
        /* 模式 14、15 在最高就绪位直接放气，不下探仓内。 */
        /* fall through */
    case MS_DROP:
        out.air = AIR_RELEASE;
        enter(m, MS_RELEASE, now);
        break;
    case MS_RELEASE: {
        uint32_t release_ms = MISSION_RELEASE_MS;
        if (m->unloading) { release_ms = MISSION_UNLOAD_RELEASE_MS; }
        else if (competition) { release_ms = MISSION_COMPETITION_RELEASE_MS; }
        else if (m->station == 5U) { release_ms = MISSION_STATION5_RELEASE_MS; }
        if (elapsed < release_ms) { break; }
        out.air = AIR_OFF;
        if (!m->unloading && !direct) { ++m->loaded[competition ? 0U : bin]; }
        if (high_drop && !m->unloading) {
            finish_station(m, in, &out);
        } else {
            lift_to(m, in, &out, MISSION_TRAVEL_LIP_MM, MS_EXIT);
        }
        break;
    }
    case MS_SKIP:
    case MS_EXIT:
        if (m->unloading) {
            out.drive = DRIVE_STOP;
            m->state = MS_DONE;
        } else {
            finish_station(m, in, &out);
        }
        break;
    case MS_STOW: {
        const uint8_t next_station = (uint8_t)(m->station + 1U);
        stow_track(m, in, &out);
        if (m->state == MS_FAULT) { break; }
        if (m->stow_phase != STOW_BIN_SETTLE && m->stow_phase != STOW_RELEASE &&
            elapsed >= MISSION_STOW_PHASE_TIMEOUT_MS) {
            out.drive = DRIVE_STOP;
            m->state = MS_FAULT;
            break;
        }
        switch (m->stow_phase) {
        case STOW_LIFT_TOP:
            if (in->busy) { break; }
            if (!check_travel_height(m, in, &out, MS_STOW)) { break; }
            out.set_servo = 1U;
            out.servo_deg = MISSION_SINGLE_BIN_DEG;
            m->stow_phase = STOW_BIN_TURN;
            m->since_ms = now;
            break;
        case STOW_BIN_TURN:
            if (!in->servo_cmd_at_target) { break; }
            m->stow_phase = STOW_BIN_SETTLE;
            m->since_ms = now;
            break;
        case STOW_BIN_SETTLE:
            if (elapsed < MISSION_STOW_SERVO_SETTLE_MS) { break; }
            out.air = AIR_RELEASE;
            m->stow_phase = STOW_RELEASE;
            m->since_ms = now;
            break;
        case STOW_RELEASE:
            if (elapsed < MISSION_COMPETITION_RELEASE_MS) { break; }
            out.air = AIR_OFF;
            ++m->loaded[0];
            if (m->station == 5U) {
                finish_station(m, in, &out);
            } else if (m->station == 4U) {
                m->station = 5U;
                m->retry = 0U;
                if (m->stow_arrived) {
                    out.drive = DRIVE_STOP;
                    enter(m, MS_CROSS_STOP, now);
                } else {
                    enter(m, MS_TRACK, now);
                }
            } else {
                if (!check_travel_height(m, in, &out, MS_STOW)) { break; }
                m->station = next_station;
                m->retry = 0U;
                out.set_servo = 1U;
                out.servo_deg = side_pick_deg(s_sides[m->station - 1U]);
                m->stow_phase = STOW_NEXT_TURN;
                m->since_ms = now;
            }
            break;
        case STOW_NEXT_TURN:
            if (!in->servo_cmd_at_target) { break; }
            m->stow_phase = STOW_NEXT_SETTLE;
            m->since_ms = now;
            break;
        case STOW_NEXT_SETTLE:
            if (elapsed < MISSION_STOW_SERVO_SETTLE_MS || in->busy) { break; }
            if (!check_travel_height(m, in, &out, MS_STOW)) { break; }
            if (!lift_move(m, in, &out, MISSION_OBSERVE_LIP_MM)) { break; }
            m->stow_phase = STOW_NEXT_LOWER;
            m->since_ms = now;
            break;
        case STOW_NEXT_LOWER:
            if (in->busy) { break; }
            if (in->home_hit ||
                fabsf(in->down_mm - MISSION_DOWN_MM(MISSION_OBSERVE_LIP_MM)) >
                    1.0f / STEPPER_STEPS_PER_MM) {
                out.drive = DRIVE_STOP;
                m->state = MS_FAULT;
                break;
            }
            if (m->stow_arrived) {
                out.drive = DRIVE_STOP;
                enter(m, MS_LOWER_OBSERVE, now);
            } else {
                enter(m, MS_TRACK, now);
            }
            break;
        }
        break;
    }
    case MS_TURN_BRIDGE:
        if (elapsed >= MISSION_SERVO_SETTLE_MS && (!competition || in->servo_cmd_at_target)) {
            out.air = AIR_PUMP;
            enter(m, MS_PUMP, now);
        }
        break;
    case MS_TURN_TRUCK:
        if (in->line.chassis_arrived && in->stopped) {
            out.drive = DRIVE_STOP;
            if (check_travel_height(m, in, &out, MS_TURN_UNLOAD)) {
                enter(m, MS_UNLOAD_TOP, now);
            }
        }
        break;
    case MS_UNLOAD_TOP:
        if (elapsed < MISSION_UNLOAD_TOP_SETTLE_MS) {
            (void)check_travel_height(m, in, &out, MS_TURN_UNLOAD);
        } else {
            turn(m, in, &out, MISSION_SERVO_UNLOAD_DEG, MS_TURN_UNLOAD);
        }
        break;
    case MS_TURN_UNLOAD:
        /* 主循环合并节拍也只更新一次舵机，最后一拍转动后再留足稳定时间。 */
        if (!in->servo_cmd_at_target) {
            m->since_ms = now;
        } else if (elapsed >= MISSION_UNLOAD_SERVO_SETTLE_MS) {
            lift_to(m, in, &out, MISSION_UNLOAD_LIP_MM, MS_DROP);
        }
        break;
    case MS_DONE:
    case MS_FAULT:
        break;
    }
    return out;
}
