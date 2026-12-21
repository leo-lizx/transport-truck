#ifndef MISSION_CTRL_H
#define MISSION_CTRL_H

#include "line_track.h"

/* 任务只接收本拍的传感器数据，所有执行器操作由 app_mission 在主循环执行。 */
typedef enum {
    MISSION_PICK_TEST = 12, MISSION_LINK_TEST = 13, MISSION_COMPETITION = 14,
    MISSION_RIGHT_DROP_TEST = 15
} mission_mode_t;

typedef enum {
    MS_START, MS_HOME_FAST, MS_HOME_BACKOFF, MS_HOME_SLOW, MS_READY,
    MS_CENTER_START, MS_TRACK, MS_CROSS_STOP, MS_ADVANCE,
    MS_TURN_FIFTH, MS_FORWARD_FIFTH, MS_AT_PICK,
    MS_TURN_PICK, MS_LOWER_OBSERVE, MS_OBSERVE, MS_ALIGN, MS_PULSE, MS_PAUSE,
    MS_PUMP, MS_PRESS, MS_HOLD, MS_LIFT, MS_VERIFY, MS_RETREAT,
    MS_TURN_BIN, MS_DROP, MS_RELEASE, MS_EXIT, MS_SKIP,
    MS_TURN_BRIDGE, MS_TURN_TRUCK, MS_TURN_UNLOAD, MS_DONE, MS_FAULT,
    MS_WAIT_KEY_UP, MS_WAIT_START, MS_UNLOAD_TOP,
    MS_TRACK_TURN,  /* 模式 14 离站，高位空臂转向下一吸点，巡线继续 */
    MS_BIN_PARK, MS_BIN_TURN, MS_BIN_APPROACH, MS_BIN_OPEN, MS_BIN_LAND, MS_BIN_EXIT,
    MS_STOW         /* 模式 14 提块后边巡线边完成转仓、放块和下一站转臂 */
} mission_state_t;

/* 模式 14 的 MS_ALIGN 内部阶段，保留原任务状态编号和日志格式。 */
typedef enum { ALIGN_APPROACH, ALIGN_WAIT_FRAME, ALIGN_BRAKE, ALIGN_CONFIRM } mission_align_phase_t;
typedef enum {
    STOW_LIFT_TOP, STOW_BIN_TURN, STOW_BIN_SETTLE, STOW_RELEASE,
    STOW_NEXT_TURN, STOW_NEXT_SETTLE, STOW_NEXT_LOWER
} mission_stow_phase_t;

typedef struct {
    lf_input_t line;             /* now_ms 与相机帧 stamp_ms 同源 */
    float down_mm;               /* 步进已发脉冲换算的下行量 */
    uint8_t busy, home_hit, stopped, start_pressed;
    uint32_t stamp_ms;
    uint8_t valid, seq, found, mm_valid, in_pick_roi;
    uint8_t servo_cmd_at_target;  /* 软件斜坡已发到目标角，舵机无实际角度反馈 */
    uint8_t pins_open_cmd;        /* D14 已发完抽销指令 */
    float yaw_deg;
    float ex_mm, ey_mm;          /* 已换算极性的臂系误差 */
} mission_input_t;

typedef enum {
    DRIVE_KEEP, DRIVE_STOP, DRIVE_VELOCITY, DRIVE_TURN_BY, DRIVE_TURN_TO, DRIVE_LINE
} mission_drive_t;

typedef enum { AIR_KEEP, AIR_PUMP, AIR_RELEASE, AIR_OFF } mission_air_t;

typedef struct {
    mission_drive_t drive;
    float vx_mps, vy_mps, yaw_deg;
    float step_delta_mm, step_speed_mmps;  /* 仅在发起移动时非零 */
    float step_accel_mmps2;               /* 回零和常规行程分别限加速度 */
    uint8_t zero_stepper, set_servo;
    uint8_t open_pins;
    float servo_deg;
    mission_air_t air;
    lf_output_t line;         /* DRIVE_LINE 保留模式 11 的同拍校正和停车目标 */
} mission_output_t;

typedef struct {
    line_track_t track;
    mission_state_t state;
    mission_mode_t mode;
    uint32_t since_ms, align_start_ms, last_frame_ms, align_used_ms, pulse_start_ms;
    uint32_t align_grace_ms;  /* 从本站开始纠偏起算的收尾截止时间 */
    uint32_t bin_quiet_since_ms;
    float start_x_m, start_y_m, vx_mps, vy_mps;
    float prev_x_mm, prev_y_mm, best_error_mm;
    uint8_t station, loaded[2], skipped, retry, unloading;
    uint8_t have_seq, last_seq, have_target, frames, empty, unverified;
    uint8_t key_stable_ms;
    uint8_t stow_departed, stow_arrived;
    mission_align_phase_t align_phase;
    mission_stow_phase_t stow_phase;
} mission_ctrl_t;

/* 初始化后每个主循环节拍调用一次 step。速度连续刷新，其余指令只发一次。 */
void mission_ctrl_init(mission_ctrl_t *m, mission_mode_t mode);
mission_output_t mission_ctrl_step(mission_ctrl_t *m, const mission_input_t *in);

#endif /* MISSION_CTRL_H */
