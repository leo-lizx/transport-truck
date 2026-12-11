#ifndef LINE_TRACK_H
#define LINE_TRACK_H

#include <stdint.h>

#include "line_follow.h"   /* line_measure、lf_input_t、lf_output_t 与模式 10 共用 */

/* 模式 11 纯逻辑：只靠八路红外循迹，不用场地模型。
 * 由 app_line_track.c 每 5 ms 喂入读数与位姿、执行输出指令；参数见 config/configLine.h。 */

typedef enum
{
    LT_STATE_WARMUP = 0,
    LT_STATE_RUN,
    LT_STATE_STOPPING,
    LT_STATE_DWELL,
    LT_STATE_DONE,
    LT_STATE_FAULT
} lt_state_t;

typedef enum
{
    LT_FAULT_NONE = 0,
    LT_FAULT_IIC,         /* 连续读模块失败 */
    LT_FAULT_NO_LINE,     /* 起步时传感器下没有线 */
    LT_FAULT_LOST,        /* 行进中丢线超过 LINE_TRACK_LOST_MAX_M */
    LT_FAULT_TIMEOUT      /* 单段超时 */
} lt_fault_t;

typedef struct
{
    lt_state_t state;
    lt_fault_t fault;
    uint8_t  cross_done;         /* 已停过的横线数 */
    uint32_t state_start_ms;
    uint32_t last_ms;
    uint8_t  started;
    uint8_t  iic_fail_cnt;
    uint8_t  cross_cnt;
    uint8_t  armed;              /* 1 = 接受横线 */
    uint8_t  have_valid;
    float    seg_start_y_m;
    float    offset_filt_mm;
    float    lost_dist_m;
    float    last_pose_y_m;
    float    slope;
    uint8_t  slope_ref_ok;
    float    slope_ref_x_m;
    float    slope_ref_y_m;
    float    vx_mps;
    float    vy_mps;
    line_meas_t meas;
} line_track_t;

void line_track_init(line_track_t *lt);
lf_output_t line_track_step(line_track_t *lt, const lf_input_t *in);

#endif /* LINE_TRACK_H */
