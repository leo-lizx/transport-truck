#include "mission_log.h"

#if MISSION_LOG_ENABLE
#include "config/configLine.h"

volatile mission_log_t g_mission_log;
typedef char check_log_layout[(sizeof(mission_log_t) == 9248U && LINE_STOP_COUNT == 5U) ? 1 : -1];

/* 量化只用于导出。超量程或非数值时标记整趟，防止截断坐标进入补偿统计。 */
static int16_t quantize(float value)
{
    if (value >= -32768.0f && value <= 32767.0f) {
        return (int16_t)(value + (value < 0.0f ? -0.5f : 0.5f));
    }
    g_mission_log.clipped = 1U;
    return value < 0.0f ? -32768 : 32767;
}

void mission_log_init(void)
{
    /* 只在模式 14 初始化时清空。避免在栈上构造整份日志。 */
    volatile uint8_t *bytes = (volatile uint8_t *)&g_mission_log;
    uint32_t i;
    for (i = 0; i < sizeof(g_mission_log); ++i) { bytes[i] = 0U; }
    g_mission_log.magic = 0x474C3431U; /* "14LG" */
    g_mission_log.version = 1U;
    g_mission_log.size = (uint16_t)sizeof(g_mission_log);
    g_mission_log.bar_dmm = quantize(LINE_BAR_AHEAD_M * 10000.0f);
    g_mission_log.advance5_dmm = quantize(MISSION_STATION5_ADVANCE_M * 10000.0f);
    g_mission_log.status = MLOG_ACTIVE;
}

static mission_log_pose_t pose(const mission_input_t *in, const mission_log_tick_t *t)
{
    mission_log_pose_t p;
    p.ms = in->line.now_ms;
    p.x_dmm = quantize(in->line.pose_x_m * 10000.0f);
    p.y_dmm = quantize(in->line.pose_y_m * 10000.0f);
    p.yaw_cd = quantize(t->yaw_deg * 100.0f);
    p.arm_cd = quantize((t->servo_deg - MISSION_SERVO_CENTER_DEG) * MISSION_SERVO_SIGN * 100.0f);
    return p;
}

/* 起点和横线重定位当拍用应用后的坐标，重定位前坐标另存于 cross_in。 */
static mission_log_pose_t fixed_pose(const mission_input_t *in, const mission_log_tick_t *t,
                                     const lf_output_t *cmd)
{
    mission_log_pose_t p = pose(in, t);
    if (cmd->set_pose) {
        p.x_dmm = quantize(cmd->pose_x_m * 10000.0f);
        p.y_dmm = quantize(cmd->pose_y_m * 10000.0f);
    }
    return p;
}

static void log_bend(const mission_ctrl_t *m, const mission_input_t *in,
                     const lf_output_t *cmd, const mission_log_tick_t *t)
{
    volatile mission_log_bend_t *b;
    uint16_t n = g_mission_log.bend_count;
    mission_log_pose_t p;
    unsigned i;
    if (n && in->line.now_ms - g_mission_log.bend[n - 1U].ms <
             20U * (1U + g_mission_log.bend_dropped)) { return; }
    if (n == MLOG_BEND_CAP) {
        ++g_mission_log.bend_dropped;
        return;
    }
    p = fixed_pose(in, t, cmd);
    b = &g_mission_log.bend[n];
    b->ms = p.ms;
    b->x_dmm = p.x_dmm;
    b->y_dmm = p.y_dmm;
    b->yaw_cd = p.yaw_cd;
    b->offset_dmm = quantize(m->track.offset_filt_mm * 10.0f);
    b->cmd_vx = quantize(cmd->vx_mps * 1000.0f);
    b->cmd_vy = quantize(cmd->vy_mps * 1000.0f);
    b->fb_vx = quantize(t->vx * 1000.0f);
    b->fb_vy = quantize(t->vy * 1000.0f);
    for (i = 0; i < 4U; ++i) { b->wheel[i] = quantize(t->wheel[i] * 1000.0f); }
    b->raw = in->line.raw_state;
    b->sensor_ok = in->line.sensor_ok;
    b->command = (uint8_t)cmd->type;
    b->track_state = (uint8_t)m->track.state;
    ++g_mission_log.bend_count;
}

static mission_log_frame_t frame(const mission_input_t *in, const mission_log_tick_t *t, uint8_t usable)
{
    mission_log_frame_t f;
    uint32_t age = in->line.now_ms - in->stamp_ms;
    f.pose = pose(in, t);
    f.ex_dmm = quantize(in->ex_mm * 10.0f);
    f.ey_dmm = quantize(in->ey_mm * 10.0f);
    f.seq = in->seq;
    f.age_ms = (uint8_t)(age > 255U ? 255U : age);
    f.conf = t->conf;
    f.area_div8 = usable ? t->area_div8 : 0U;
    return f;
}

static void log_alignment(volatile mission_log_station_t *s, const mission_ctrl_t *m,
                          const mission_input_t *in, const mission_output_t *out,
                          const mission_log_tick_t *t)
{
    /* 用控制器本拍实际消费的帧，重复读取、过期帧和预降途中收到的帧不算首帧。 */
    uint8_t fresh = (uint8_t)(m->have_seq && (!t->had_seq || t->last_seq != m->last_seq));
    uint8_t move = (uint8_t)(out->drive == DRIVE_VELOCITY);
    if (fresh) {
        if (t->had_seq && m->last_seq != (uint8_t)(t->last_seq + 1U)) { ++s->seq_gaps; }
        if (!m->have_target) {
            ++s->invalid;
        } else if (!(s->events & MLOG_FIRST)) {
            s->first = frame(in, t, 1U);
            s->events |= MLOG_FIRST;
            if (!in->stopped) { s->events |= MLOG_FIRST_MOVING; }
        }
    }
    /* 记录每次起动、粗调新帧改速、点动切入与停车。保持同一脉冲不占用新槽。 */
    if ((move && (!s->moving || (fresh && t->before != MS_PULSE))) ||
        (s->moving && out->drive == DRIVE_STOP)) {
        if (move && !s->moving) { ++s->starts; }
        s->moving = move;
        if (s->count < MLOG_MOVE_CAP) {
            volatile mission_log_move_t *a = &s->moves[s->count];
            a->frame = frame(in, t, m->have_target);
            a->vx_mmps = move ? quantize(out->vx_mps * 1000.0f) : 0;
            a->vy_mmps = move ? quantize(out->vy_mps * 1000.0f) : 0;
            ++s->count;
        } else {
            ++s->dropped;
        }
    }
    if (out->air == AIR_PUMP) {
        s->pump = frame(in, t, m->have_target);
        s->events |= MLOG_PUMP;
    }
    if (m->state == MS_SKIP) { s->events |= MLOG_SKIP; }
}

void mission_log_update(const mission_ctrl_t *m, const mission_input_t *in,
                        const mission_output_t *out, const mission_log_tick_t *t, uint32_t run_ms)
{
    volatile mission_log_station_t *s;
    if (g_mission_log.status != MLOG_ACTIVE || !m->station || m->station > LINE_STOP_COUNT) { return; }
    s = &g_mission_log.stations[m->station - 1U];
    if (t->before == MS_TRACK || t->before == MS_TRACK_TURN || t->before == MS_STOW) {
        /* 边行驶边收放时车仍在上一站号，循迹事件属于正在接近的下一站。 */
        volatile mission_log_station_t *ts = s;
        if (t->before == MS_STOW && m->stow_departed && m->station < LINE_STOP_COUNT) {
            ts = &g_mission_log.stations[m->station];
        }
        if (m->station == 1U && t->before == MS_TRACK && m->track.state != LT_STATE_WARMUP) {
            log_bend(m, in, &out->line, t);
        }
        if (m->track.cross_done != g_mission_log.cross_done) {
            ts->cross_in = pose(in, t);
            ts->anchor = fixed_pose(in, t, &out->line);
            ts->events |= MLOG_ANCHOR;
        }
        if (m->track.cross_missed != g_mission_log.cross_missed) {
            ts->cross_in = pose(in, t);
            ts->events |= MLOG_MISSED;
        }
        if (out->line.type == LF_CMD_MOVE_TO) {
            ts->brake = fixed_pose(in, t, &out->line);
            ts->events |= MLOG_BRAKE;
        }
    }
    if (t->before == MS_CROSS_STOP && out->drive == DRIVE_TURN_BY) {
        g_mission_log.turn_start = pose(in, t);
        s->events |= MLOG_TURN_START;
    } else if (t->before == MS_TURN_FIFTH && m->state == MS_FORWARD_FIFTH) {
        g_mission_log.turn_end = pose(in, t);
        s->events |= MLOG_TURN_END;
    } else if (t->before == MS_FORWARD_FIFTH && m->state == MS_AT_PICK) {
        g_mission_log.fifth_stop = pose(in, t);
        s->events |= MLOG_FIFTH_STOP;
    } else if (t->before == MS_LOWER_OBSERVE && m->state == MS_OBSERVE) {
        s->ready = pose(in, t);
        s->events |= MLOG_READY;
    } else if (t->before == MS_ALIGN || t->before == MS_PULSE || t->before == MS_PAUSE) {
        log_alignment(s, m, in, out, t);
    }
    if (out->air == AIR_RELEASE && !m->unloading) {
        s->release_ms = in->line.now_ms;
        s->events |= MLOG_RELEASE;
    }
    g_mission_log.time_ms = in->line.now_ms;
    g_mission_log.run_ms = run_ms;
    g_mission_log.station = m->station;
    g_mission_log.state = (uint8_t)m->state;
    g_mission_log.line_fault = (uint8_t)m->track.fault;
    g_mission_log.cross_done = m->track.cross_done;
    g_mission_log.cross_missed = m->track.cross_missed;
    g_mission_log.skipped = m->skipped;
    /* 终态最后发布。后续空转不再修改，读回工具只接受已冻结的整份记录。 */
    if (m->state == MS_DONE) { g_mission_log.status = MLOG_DONE; }
    if (m->state == MS_FAULT) { g_mission_log.status = MLOG_FAULT; }
}
#endif
