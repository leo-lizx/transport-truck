#ifndef APP_MISSION_H
#define APP_MISSION_H

#include "mission_ctrl.h"

/* 模式 12～15 的唯一 Live Watch 入口。station 从 1 开始。 */
typedef struct {
    mission_state_t state;
    uint8_t station, retry, skipped, unverified, fault;
    uint8_t vis_seq, vis_found, vis_mm_valid, vis_in_pick_roi;
    float vis_ex_mm, vis_ey_mm, down_mm;
    float servo_cmd_deg;                /* 当前发出的舵机指令，无角度反馈 */
    float pick_ex_mm, pick_ey_mm;       /* 开泵前锁存臂系残差，转仓后仍可查看 */
    uint32_t run_ms;                    /* 模式 14 首次测到移动至完成或故障，含取放 */
    uint32_t drive_ms;                  /* 模式 11 循迹段累计，不含取放与末站机动 */
    uint8_t line_fault, cross_done, cross_missed;
} app_mission_debug_t;

extern volatile app_mission_debug_t g_mission_debug;

void app_mission_init(mission_mode_t mode);
void app_mission_task(void);     /* 主循环 5 ms，时基由 PIT0 的 app_link_tick 提供 */

#endif /* APP_MISSION_H */
