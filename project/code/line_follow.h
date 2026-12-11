#ifndef LINE_FOLLOW_H
#define LINE_FOLLOW_H

#include <stdint.h>

/* 模式 10 纯逻辑：探头状态解析 + 黑线模型 + "沿线前进 → 横线停车 → 停顿"状态机。
 * 不访问硬件和底盘，由 app_line_follow.c 每 5 ms 喂入读数与位姿、执行输出指令，
 * 因此可在主机上直接测试。参数与坐标约定见 config/configLine.h。 */

/* ---------------- 探头状态解析 ---------------- */

typedef struct
{
    uint8_t black_mask;   /* bit i = 探头 X(i+1) 压在黑线上 */
    uint8_t black_count;
    uint8_t lost;         /* 一个探头都没压线 */
    uint8_t cross;        /* 压线数 ≥ LINE_CROSS_MIN_COUNT，停顿横线 */
    uint8_t valid;        /* 普通线段，offset_mm 有效 */
    float   offset_mm;    /* 黑线相对排中心的位置，+ = 底盘 +x 方向 */
} line_meas_t;

/* raw_state：模块寄存器 0x30，bit7 = X1，0 = 压黑线。
 * 有多段压线时取最靠近 last_offset_mm 的一段，避免被旁边的杂斑拉走。 */
line_meas_t line_measure(uint8_t raw_state, float last_offset_mm);

/* ---------------- 黑线模型（场地坐标） ---------------- */

/* 场地 y 处黑线的 x 与斜率 dx/dy。 */
float line_path_x(float y_m);
float line_path_slope(float y_m);

/* ---------------- 状态机 ---------------- */

typedef enum
{
    LF_STATE_WARMUP = 0,
    LF_STATE_RUN,         /* 沿线前进，到停点附近减速找横线 */
    LF_STATE_STOPPING,
    LF_STATE_DWELL,
    LF_STATE_DONE,
    LF_STATE_FAULT
} lf_state_t;

typedef enum
{
    LF_FAULT_NONE = 0,
    LF_FAULT_IIC,         /* 连续读模块失败 */
    LF_FAULT_NO_LINE,     /* 起步时传感器下没有线 */
    LF_FAULT_TIMEOUT      /* 单段超时 */
} lf_fault_t;

typedef enum
{
    LF_CMD_NONE = 0,      /* 保持上一条底盘指令 */
    LF_CMD_HOLD_YAW,      /* 原地锁 yaw = 0 */
    LF_CMD_MOVE_TO,       /* 直线移动到 target 并驻停 */
    LF_CMD_VELOCITY,      /* 车体速度 (vx, vy)，yaw 锁 0 */
    LF_CMD_STOP           /* 断电停车 */
} lf_cmd_type_t;

typedef struct
{
    uint32_t now_ms;
    uint8_t  sensor_ok;   /* 本拍 I2C 读取成功 */
    uint8_t  raw_state;
    float    pose_x_m;
    float    pose_y_m;
    uint8_t  chassis_arrived;
} lf_input_t;

typedef struct
{
    lf_cmd_type_t type;
    float vx_mps;
    float vy_mps;
    float target_x_m;
    float target_y_m;
    uint8_t set_pose;     /* 执行指令前先把里程计改成 (pose_x_m, pose_y_m) */
    float pose_x_m;
    float pose_y_m;
} lf_output_t;

typedef struct
{
    lf_state_t state;
    lf_fault_t fault;
    uint8_t  stop_idx;           /* 当前正在前往 / 停靠的停点序号 0..4 */
    uint32_t state_start_ms;
    uint32_t last_ms;
    uint8_t  started;
    uint8_t  iic_fail_cnt;
    uint8_t  cross_cnt;
    uint8_t  have_valid;         /* 本段看到过普通线 */
    float    offset_filt_mm;     /* 低通后的线偏差 */
    float    last_valid_y_m;
    float    vx_mps;
    float    vy_mps;
    uint8_t  cross_missed;       /* 按里程计兜底停车的次数 */
    line_meas_t meas;
} line_follow_t;

void line_follow_init(line_follow_t *lf);
lf_output_t line_follow_step(line_follow_t *lf, const lf_input_t *in);

#endif /* LINE_FOLLOW_H */
