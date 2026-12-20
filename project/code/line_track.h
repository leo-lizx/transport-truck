#ifndef LINE_TRACK_H
#define LINE_TRACK_H

#include "line_follow.h"   /* 模式 10 共用的探头解析、场地模型和底盘指令 */

/* 主循环每 5 ms 喂入一次，状态机不访问硬件。 */
typedef enum
{
    LT_STATE_WARMUP = 0,
    LT_STATE_RUN,         /* 起步 / 离站 */
    LT_STATE_SEEK,        /* 进入目标站横线窗口 */
    LT_STATE_ADVANCE,     /* 已锚定或漏检，普通纵线恢复后微调到吸点 */
    LT_STATE_STOPPING,    /* 等待底盘制动到位 */
    LT_STATE_DWELL,
    LT_STATE_DONE,
    LT_STATE_FAULT,
    LT_STATE_TRIM         /* 模式 14 底盘制动后短距离修正 */
} lt_state_t;

typedef enum
{
    LT_FAULT_NONE = 0,
    LT_FAULT_IIC,
    LT_FAULT_NO_LINE,
    LT_FAULT_LOST,
    LT_FAULT_TIMEOUT
} lt_fault_t;

typedef struct
{
    lt_state_t state;
    lt_fault_t fault;
    uint8_t station;          /* 模式 11、14 为 1..5，模式 13 以 0 表示独立循迹段 */
    uint8_t competition;      /* 外部负责预热及站间放行，第 5 站停在横线上再转车 */
    uint8_t cross_done;       /* 命中并锚定的次数 */
    uint8_t cross_missed;
    uint8_t started;
    uint8_t iic_fail_cnt;
    uint8_t cross_cnt;
    uint8_t have_valid;
    uint32_t state_start_ms;
    uint32_t last_ms;
    uint32_t segment_ms;      /* 本段起步至停稳 */
    uint32_t drive_ms;        /* 全程行驶，不含暖机、观察停顿 */
    uint32_t total_ms;        /* 首次出发至完成或故障，含站间停顿 */
    float seg_start_y_m;      /* 任务分段起点 */
    float departure_x_m;      /* 离站时纵线的有符号场地 x */
    float last_pose_y_m;
    float last_valid_y_m;
    float lost_dist_m;
    float offset_mm;          /* 最后一次有效的红外线偏差 */
    float target_offset_mm;   /* 期望线偏差 x_line - x_ref */
    float offset_filt_mm;     /* 只滤波普通纵线读数 */
    float ir_weight;          /* 0 仅用里程计，1 用红外纠偏 */
    float error_filt_m;       /* 仅模式 13 的分段循迹使用 */
    float slope;
    float profile_vy_mps;     /* 横移前馈使用未扣除追线降速的纵向规划值 */
    float vx_mps;
    float vy_mps;
    line_meas_t meas;
} line_track_t;

void line_track_init(line_track_t *lt);
lf_output_t line_track_step(line_track_t *lt, const lf_input_t *in);

#endif /* LINE_TRACK_H */
