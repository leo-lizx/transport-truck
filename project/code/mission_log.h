#ifndef MISSION_LOG_H
#define MISSION_LOG_H

#include "config/configMission.h"
#include "mission_ctrl.h"

#if MISSION_LOG_ENABLE
/* 模式 14 一趟一份。仅主循环写入，结束或故障后冻结，SWD 按小端定宽字段读取。
 * dmm 为 0.1 mm，cd 为 0.01°。变更布局时须同步 tools/read_mission_log.py 并升级版本。 */
#define MLOG_BEND_CAP   120U
#define MLOG_MOVE_CAP   40U
enum { MLOG_ACTIVE = 1, MLOG_DONE, MLOG_FAULT };
enum {
    MLOG_ANCHOR = 1U, MLOG_MISSED = 2U, MLOG_BRAKE = 4U, MLOG_READY = 8U,
    MLOG_FIRST = 16U, MLOG_PUMP = 32U, MLOG_RELEASE = 64U, MLOG_SKIP = 128U,
    MLOG_TURN_START = 256U, MLOG_TURN_END = 512U, MLOG_FIFTH_STOP = 1024U,
    MLOG_FIRST_MOVING = 2048U
};

typedef struct {
    uint32_t ms;
    int16_t x_dmm, y_dmm, yaw_cd, arm_cd; /* 场地里程、实测航向、相对车头的舵机指令角 */
} mission_log_pose_t;

typedef struct {
    mission_log_pose_t pose;
    int16_t ex_dmm, ey_dmm;               /* 臂系原始双轴误差，未做第 5 站选轴 */
    uint8_t seq, age_ms, conf, area_div8; /* 停车时若目标已失效，面积记 0 */
} mission_log_frame_t;

typedef struct {
    mission_log_frame_t frame;
    int16_t vx_mmps, vy_mmps;             /* 车体系指令，双零为本次微调的停车请求 */
} mission_log_move_t;

typedef struct {
    uint16_t events, count, dropped, starts;
    uint16_t invalid, seq_gaps;
    uint8_t moving, reserved[3];
    uint32_t release_ms;
    mission_log_pose_t cross_in, anchor, brake, ready;
    mission_log_frame_t first, pump;       /* 独立保留，过程区写满也不会丢 */
    mission_log_move_t moves[MLOG_MOVE_CAP];
} mission_log_station_t;

typedef struct {
    uint32_t ms;
    int16_t x_dmm, y_dmm, yaw_cd, offset_dmm;
    int16_t cmd_vx, cmd_vy, fb_vx, fb_vy;  /* mm/s，车系巡线指令、场地系里程反馈 */
    int16_t wheel[4];                      /* LF RF LB RB，mm/s */
    uint8_t raw, sensor_ok, command, track_state;
} mission_log_bend_t;

typedef struct {
    uint32_t magic;
    uint16_t version, size;
    uint32_t time_ms, run_ms;
    uint8_t status, station, state, line_fault;
    uint16_t bend_count, bend_dropped;
    int16_t bar_dmm, advance5_dmm;
    uint8_t cross_done, cross_missed, skipped, clipped;
    mission_log_pose_t turn_start, turn_end, fifth_stop;
    mission_log_station_t stations[5];
    mission_log_bend_t bend[MLOG_BEND_CAP];
} mission_log_t;

extern volatile mission_log_t g_mission_log;

/* 仅本拍使用，不参与二进制布局。输入、车速和姿态均在发出新指令前取样。 */
typedef struct {
    mission_state_t before;
    uint8_t had_seq, last_seq, conf, area_div8;
    float yaw_deg, servo_deg, vx, vy, wheel[4];
} mission_log_tick_t;

void mission_log_init(void);
void mission_log_update(const mission_ctrl_t *m, const mission_input_t *in,
                        const mission_output_t *out, const mission_log_tick_t *tick, uint32_t run_ms);
#endif
#endif /* MISSION_LOG_H */
