#ifndef APP_LINE_FOLLOW_H
#define APP_LINE_FOLLOW_H

#include <stdint.h>

/* 模式 10：按场地黑线模型前馈斜向前进、探头排全程压线，红外小幅纠偏；
 * 8 路全黑 = 横线，停车 2 s，5 个点后停车。车头全程锁 0°。
 * 底盘须已 chassis_ctrl_init()，PIT CH0/CH1 已启动。 */

/* Live Watch 观察用；说明见 docs/八路巡线模式10接线与标定.md。 */
typedef struct
{
    uint8_t  raw;            /* 寄存器 0x30 原值，bit7 = X1，0 = 黑 */
    uint8_t  black_mask;     /* bit0 = X1 压黑 */
    uint8_t  black_count;
    uint8_t  cross;
    float    offset_mm;      /* 黑线相对排中心，+ = 底盘 +x（实车左） */
    float    pose_x_m;       /* 正式运行时为场地坐标：x 以中线为 0、+ 向左 */
    float    pose_y_m;       /* 正式运行时为场地坐标：从内框下沿量起 */
    float    bar_y_m;        /* 探头排的场地 y */
    uint8_t  state;          /* lf_state_t：0 暖机 1 沿线前进 2 停车 3 停顿 4 完成 5 故障 */
    uint8_t  fault;          /* lf_fault_t：1 I2C 2 起步无线 3 超时 */
    uint8_t  stop_idx;
    uint8_t  cross_missed;
    float    vx_mps;
    float    vy_mps;
    uint32_t iic_fail_total;
    /* 仅标定模式：每次新出现横线时记录 bar_y，最多 8 条。 */
    uint8_t  cross_log_count;
    float    cross_log_bar_y_m[8];
} app_line_debug_t;

extern volatile app_line_debug_t g_line_debug;

void app_line_follow_init(void);
void app_line_follow_task(uint32_t now_ms);   /* 主循环每 5 ms 调用 */

#endif /* APP_LINE_FOLLOW_H */
