#ifndef APP_LINE_TRACK_H
#define APP_LINE_TRACK_H

#include "line_follow.h"

/* 模式 11 只操作底盘和八路红外。Live Watch 只读快照。 */
typedef struct
{
    uint8_t  raw;            /* 寄存器 0x30 原值，bit7 = X1，0 = 黑 */
    uint8_t  black_mask;     /* bit0 = X1 压黑 */
    uint8_t  black_count;
    uint8_t  cross;
    uint8_t  valid;          /* 本拍有普通线偏差 */
    float    offset_mm;      /* 最近普通线偏差，+ = 底盘 +x（实车左） */
    float    target_offset_mm;
    float    ir_weight;      /* 0 惯导，1 红外全权纠偏 */
    float    slope;          /* 内切参考轨迹的 dx/dy */
    float    vx_mps;
    float    vy_mps;
    float    pose_x_m;
    float    pose_y_m;
    uint8_t  state;          /* lt_state_t，见 line_track.h */
    uint8_t  station;        /* 目标站 1..5 */
    uint8_t  prepare_next;   /* 离站 / 近线，建议预备目标站舵机与步进，仅观察 */
    uint8_t  fault;          /* lt_fault_t：1 I2C 2 起步无线 3 丢线 4 超时 */
    uint8_t  cross_done;     /* 已硬锚定次数 */
    uint8_t  cross_missed;
    uint32_t segment_ms;
    uint32_t drive_ms;       /* 不含暖机和停顿 */
    uint32_t total_ms;       /* 首次出发至停稳，含站间停顿 */
    uint32_t iic_fail_total;
} app_line_track_debug_t;

extern volatile app_line_track_debug_t g_line_track_debug;

void app_line_track_init(void);
void app_line_track_task(uint32_t now_ms);   /* 主循环每 5 ms 调用 */
void app_line_track_apply(const lf_output_t *out); /* 模式 11、14 共用里程校正与底盘指令 */

#endif /* APP_LINE_TRACK_H */
