#ifndef APP_LINE_TRACK_H
#define APP_LINE_TRACK_H

#include <stdint.h>

/* 模式 11：纯八路红外循迹，车头锁 0° 横移跟线；8 路全黑停 2 s，5 条横线后停车。
 * 上电只等 2 s。底盘须已 chassis_ctrl_init()，PIT CH0/CH1 已启动。 */

/* Live Watch 观察用。 */
typedef struct
{
    uint8_t  raw;            /* 寄存器 0x30 原值，bit7 = X1，0 = 黑 */
    uint8_t  black_mask;     /* bit0 = X1 压黑 */
    uint8_t  black_count;
    uint8_t  cross;
    float    offset_mm;      /* 低通后的线偏差，+ = 底盘 +x（实车左） */
    float    slope;          /* 线斜率估计 dx/dy */
    float    vx_mps;
    float    vy_mps;
    uint8_t  state;          /* lt_state_t：0 等待 1 循迹 2 停车 3 停顿 4 完成 5 故障 */
    uint8_t  fault;          /* lt_fault_t：1 I2C 2 起步无线 3 丢线 4 超时 */
    uint8_t  cross_done;     /* 已停过的横线数 */
    uint32_t iic_fail_total;
} app_line_track_debug_t;

extern volatile app_line_track_debug_t g_line_track_debug;

void app_line_track_init(void);
void app_line_track_task(uint32_t now_ms);   /* 主循环每 5 ms 调用 */

#endif /* APP_LINE_TRACK_H */
