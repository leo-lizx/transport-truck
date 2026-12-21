                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                    /*********************************************************************************************************************
* RT1064DVL6A Opensourec Library 即（RT1064DVL6A 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
*                    
* 本文件是 RT1064DVL6A 开源库的一部分
*
* RT1064DVL6A 开源库 是免费软件
* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
*
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 更多细节请参见 GPL
*
* 您应该在收到本开源库的同时收到一份 GPL 的副本
* 如果没有，请参阅<https://www.gnu.org/licenses/>
*
* 额外注明：
* 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
* 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
* 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
* 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
*
* 文件名称          main
* 公司名称          成都逐飞科技有限公司
* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
* 开发环境          IAR 8.32.4 or MDK 5.33
* 适用平台          RT1064DVL6A
* 店铺链接          https://seekfree.taobao.com/
*
* 修改记录
* 日期              作者                备注
* 2022-09-21        SeekFree            first version
********************************************************************************************************************/

#include "zf_common_headfile.h"
#include "clock_config.h"
#include "chassis_ctrl.h"
#include "chassis_pid.h"
#include "app_suction_test.h"
#include "app_servo_test.h"
#include "app_servo_sequence.h"
#include "app_stepper_test.h"
#include "app_line_follow.h"
#include "app_line_track.h"
#include "app_mission.h"
#include <stdio.h>
#include "fsl_rtwdog.h"  /* 2s 硬件看门狗 */

#if (DEBUG_UART_ENABLE == 0)
/* 无线调试串口拆除后不再格式化日志，避免无输出设备时浪费主循环时间。 */
#define printf(...) ((void)0)
#endif

/* 编译期运行模式，保留原编号。入口由下方 MAIN_RUN_MODE 选择。 */
#define MAIN_RUN_MODE_YAW_HOLD        (1)   /* 航向保持调试 */
#define MAIN_RUN_MODE_SINGLE_WHEEL    (2)   /* 单轮 PID 调试 */
#define MAIN_RUN_MODE_POINT_NAV       (3)   /* 纯惯导横移测试：先左后右各 500 mm */
#define MAIN_RUN_MODE_SUCTION_TEST    (4)   /* C15 按住吸附，松手泄压 */
#define MAIN_RUN_MODE_SERVO_TEST      (5)   /* BDS300 卸仓台架：C15 开合，C12 回中 */
#define MAIN_RUN_MODE_SERVO_SEQUENCE  (6)   /* 舵机手动标定：上电 90°，按键粗调 ±10°、微调 ±0.5° */
#define MAIN_RUN_MODE_STORAGE_NAV     (7)   /* 右下角存放区航点导航，停顿 1s */
#define MAIN_RUN_MODE_STORAGE_NAV_FAST (8)  /* 同模式 7，停顿 0.3s */
#define MAIN_RUN_MODE_STEPPER_TEST    (9)   /* 升降步进：回原点 + K1/K2 点动 */
#define MAIN_RUN_MODE_LINE_FOLLOW     (10)  /* 场地模型前馈 + 红外纠偏：车头锁 0° 走斜线，5 个横线停顿点 */
#define MAIN_RUN_MODE_LINE_TRACK      (11)  /* 惯导切弯、红外纠偏，过横线直达吸点 */
#define MAIN_RUN_MODE_VISION_PICK_TEST  (12) /* 视觉微调、吸取、入仓 */
#define MAIN_RUN_MODE_STATION_LINK_TEST (13) /* 前 1～4 站循迹联调 */
#define MAIN_RUN_MODE_COMPETITION       (14) /* 五站单仓，右转抽销，完赛后 C15 开合、C12 回中 */
#define MAIN_RUN_MODE_RIGHT_DROP_TEST   (15) /* C15 启动，试验由 configMission.h 的 MISSION_DROP_TEST_MODE 选择 */

/* 修改此行切换模式：YAW_HOLD / SINGLE_WHEEL / POINT_NAV / SUCTION_TEST /
 * SERVO_TEST / SERVO_SEQUENCE / STORAGE_NAV / STORAGE_NAV_FAST / STEPPER_TEST /
 * LINE_FOLLOW / LINE_TRACK / VISION_PICK_TEST / STATION_LINK_TEST / COMPETITION /
 * RIGHT_DROP_TEST。 */
#define MAIN_RUN_MODE                 (MAIN_RUN_MODE_COMPETITION)

#if (MAIN_RUN_MODE < MAIN_RUN_MODE_YAW_HOLD) || (MAIN_RUN_MODE > MAIN_RUN_MODE_RIGHT_DROP_TEST)
#error "MAIN_RUN_MODE must select a mode from 1 to 15"
#endif

/* 入口直接把编号传给 app_mission_init，编译时核对两处定义。 */
typedef char check_mission_mode_ids[
    (MAIN_RUN_MODE_VISION_PICK_TEST  == MISSION_PICK_TEST &&
     MAIN_RUN_MODE_STATION_LINK_TEST == MISSION_LINK_TEST &&
     MAIN_RUN_MODE_COMPETITION       == MISSION_COMPETITION &&
     MAIN_RUN_MODE_RIGHT_DROP_TEST   == MISSION_RIGHT_DROP_TEST) ? 1 : -1];

#define MAIN_MODE_IS_MISSION ((MAIN_RUN_MODE == MAIN_RUN_MODE_VISION_PICK_TEST) || \
                              (MAIN_RUN_MODE == MAIN_RUN_MODE_STATION_LINK_TEST) || \
                              (MAIN_RUN_MODE == MAIN_RUN_MODE_COMPETITION) || \
                              (MAIN_RUN_MODE == MAIN_RUN_MODE_RIGHT_DROP_TEST))

/* 单模块台架模式（4/5/6/9）只初始化本模块外设，不初始化底盘和 IMU，
 * 节拍改由 PIT_CH2 产生；底盘相关模式（1/2/3/7/8）保持原初始化。 */
#if (MAIN_RUN_MODE == MAIN_RUN_MODE_SUCTION_TEST)   || \
    (MAIN_RUN_MODE == MAIN_RUN_MODE_SERVO_TEST)     || \
    (MAIN_RUN_MODE == MAIN_RUN_MODE_SERVO_SEQUENCE) || \
    (MAIN_RUN_MODE == MAIN_RUN_MODE_STEPPER_TEST)
#define MAIN_MODE_IS_STANDALONE       (1)
#else
#define MAIN_MODE_IS_STANDALONE       (0)
#endif

static volatile uint32 s_main_tick_pending = 0U;   /* PIT_CH0 累加, 主循环消费 */
static volatile uint32 s_main_tick_overrun = 0U;   /* 一次消费 >1 的累计差值 */
static volatile uint32 s_main_tick_total   = 0U;   /* 主循环已消费的 tick 总数 */

/* 由 isr.c 的 PIT_CH0 分支每 5ms 调用。 */
void main_loop_on_pit_tick(void)
{
    s_main_tick_pending++;
}

/* 等待并消费 5ms 节拍；合并节拍计入 overrun，主循环仍只执行一轮任务。
 * 保留原忙等方式，避免改变 SWD 调试行为；读取与清零在临界区中完成。 */
static uint32 wait_for_tick(void)
{
    uint32 ticks;
    while (s_main_tick_pending == 0U)
    {
    }
    __disable_irq();
    ticks = s_main_tick_pending;
    s_main_tick_pending = 0U;
    __enable_irq();
    if (ticks > 1U)
    {
        s_main_tick_overrun += (ticks - 1U);
    }
    s_main_tick_total += ticks;
    return ticks;
}

/* 模式 1、2 沿用原测试起点和网格换算。 */
#define MAIN_POS_NAV_START_X_GRID     (1.0f)
#define MAIN_POS_NAV_START_Y_GRID     (5.5f)
#define MAIN_POS_GRID_TO_M_X(g)       (((float)(g) - 0.5f) * CHASSIS_GRID_STEP_X_M)
#define MAIN_POS_GRID_TO_M_Y(g)       (((float)(g) - 0.5f) * CHASSIS_GRID_STEP_Y_M)

#if (MAIN_RUN_MODE == MAIN_RUN_MODE_YAW_HOLD)
#define MAIN_POS_NAV_HOLD_YAW_DEG     (180.0f)  /* 保留原航向保持目标 180° */
#endif

#if (MAIN_RUN_MODE == MAIN_RUN_MODE_POINT_NAV)
#define MAIN_STRAFE_DISTANCE_M        (0.500f)
#define MAIN_STRAFE_WARMUP_MS         (1000U)   /* IMU 初始化完成后再等 1 s */
#define MAIN_STRAFE_PAUSE_MS          (10000U)  /* 左移到位至自动右移的测量时间 */
#define MAIN_STRAFE_SETTLE_MS         (500U)    /* 记录停稳后的里程，包含停车滑行 */
#define MAIN_STRAFE_TIMEOUT_MS        (6000U)   /* 任一段超时即终止，不再发车 */

typedef enum {
    STRAFE_WARMUP, STRAFE_LEFT, STRAFE_LEFT_SETTLE, STRAFE_PAUSE,
    STRAFE_RIGHT, STRAFE_RIGHT_SETTLE, STRAFE_DONE, STRAFE_TIMEOUT
} strafe_state_t;

volatile struct {
    strafe_state_t state;
    float left_dx_mm;     /* 里程计有符号位移，按实车场地坐标左正右负 */
    float right_dx_mm;
} g_strafe_debug;

static void main_strafe_task(uint32 now_ms)
{
    static uint32 since_ms;
    static float start_x_m;
    uint32 elapsed = now_ms - since_ms;
    strafe_state_t state = g_strafe_debug.state;

    switch (state) {
    case STRAFE_WARMUP:
    case STRAFE_PAUSE: {
        uint8 left = (state == STRAFE_WARMUP);
        if (elapsed >= (left ? MAIN_STRAFE_WARMUP_MS : MAIN_STRAFE_PAUSE_MS)) {
            /* 每段从本段起点横移，避免把左移停车误差算进右移目标。 */
            chassis_pose_t pose = chassis_ctrl_get_pose();
            start_x_m = pose.x_m;
            chassis_ctrl_move_to_m_direct_yaw(
                start_x_m + (left ? MAIN_STRAFE_DISTANCE_M : -MAIN_STRAFE_DISTANCE_M),
                pose.y_m, 0.0f);
            since_ms = now_ms;
            g_strafe_debug.state = left ? STRAFE_LEFT : STRAFE_RIGHT;
        }
        break;
    }
    case STRAFE_LEFT:
    case STRAFE_RIGHT:
        if (chassis_ctrl_is_arrived()) {
            chassis_ctrl_stop();
            since_ms = now_ms;
            g_strafe_debug.state = (state == STRAFE_LEFT) ? STRAFE_LEFT_SETTLE : STRAFE_RIGHT_SETTLE;
        } else if (elapsed >= MAIN_STRAFE_TIMEOUT_MS) {
            chassis_ctrl_stop();
            g_strafe_debug.state = STRAFE_TIMEOUT;
        }
        break;
    case STRAFE_LEFT_SETTLE:
    case STRAFE_RIGHT_SETTLE:
        if (elapsed >= MAIN_STRAFE_SETTLE_MS) {
            float dx_mm = (chassis_ctrl_get_pose().x_m - start_x_m) * 1000.0f;
            if (state == STRAFE_LEFT_SETTLE) {
                g_strafe_debug.left_dx_mm = dx_mm;
                /* 延用左移停车时刻计时，停稳时间包含在 10 s 内。 */
                g_strafe_debug.state = STRAFE_PAUSE;
            } else {
                g_strafe_debug.right_dx_mm = dx_mm;
                g_strafe_debug.state = STRAFE_DONE;
            }
        }
        break;
    case STRAFE_DONE:
    case STRAFE_TIMEOUT:
        break;
    }
}
#endif

#if (MAIN_RUN_MODE == MAIN_RUN_MODE_STORAGE_NAV) || \
    (MAIN_RUN_MODE == MAIN_RUN_MODE_STORAGE_NAV_FAST)
#define MAIN_STORAGE_NAV_WARMUP_TICKS (200U)   /* 200 × 5ms = 1s */
#define MAIN_STORAGE_NAV_DWELL_TICKS  (200U)   /* 模式 7：到位后停留 1s */
#define MAIN_STORAGE_NAV_FAST_DWELL_TICKS (60U) /* 模式 8：停留 0.3s */

/* 单段超时保护：正常 0.5m 段几秒内应到位；若 6s 后已在目标 6cm 内
 * 仍未判到达（低速蠕行/航向条件卡住），强制进入 1s 停顿；
 * 12s 仍未接近则停车，避免状态机永久挂起。 */
#define MAIN_STORAGE_NAV_LEG_TIMEOUT_TICKS (1200U)
#define MAIN_STORAGE_NAV_LEG_ABORT_TICKS   (2400U)
#define MAIN_STORAGE_NAV_NEAR_M            (0.060f)
#endif

#if (MAIN_RUN_MODE == MAIN_RUN_MODE_SINGLE_WHEEL)
#define MAIN_PID_DEBUG_WHEEL_INDEX    (CHASSIS_WHEEL_RB)  /* 0=LF左前, 1=RF右前, 2=LB左后, 3=RB右后 */
#define MAIN_PID_DEBUG_TARGET_MPS     (0.10f)             /* 10 cm/s，仅用于转向核对 */
#define MAIN_PID_DEBUG_FORCE_PID      (1)                 /* 1=use KP/KI/KD below */
#define MAIN_PID_DEBUG_KP             (200.0f)
#define MAIN_PID_DEBUG_KI             (50.0f)
#define MAIN_PID_DEBUG_KD             (10.0f)
#endif /* MAIN_RUN_MODE_SINGLE_WHEEL */

#if (MAIN_RUN_MODE == MAIN_RUN_MODE_SINGLE_WHEEL) && (1 == MAIN_PID_DEBUG_FORCE_PID)
/*
 * 把 main 内 KP/KI/KD 写进 chassis_tune_params, 仅覆盖被调试的那一个轮子,
 * 其余轮子的 PID 维持编译期初始化值不动. 在 chassis_ctrl_init 之后调用.
 */
static void main_apply_debug_wheel_pid(void)
{
    chassis_tune_params_t tune_params;
    uint8 idx = (uint8)MAIN_PID_DEBUG_WHEEL_INDEX;

    chassis_ctrl_get_tune_params(&tune_params);
    tune_params.wheel_pid_kp[idx] = MAIN_PID_DEBUG_KP;
    tune_params.wheel_pid_ki[idx] = MAIN_PID_DEBUG_KI;
    tune_params.wheel_pid_kd[idx] = MAIN_PID_DEBUG_KD;
    chassis_ctrl_set_tune_params(&tune_params);
}
#endif

int main(void)
{
    clock_init(BOARD_BOOTCLOCKRUN_CORE_CLOCK);
#if DEBUG_UART_ENABLE
    debug_init();
#endif

#if (MAIN_RUN_MODE == MAIN_RUN_MODE_SUCTION_TEST)
    /* 只初始化 C15 按键和 D0/D1，两路先发送关闭指令。 */
    app_suction_test_init();
#elif (MAIN_RUN_MODE == MAIN_RUN_MODE_SERVO_TEST)
    /* 仅 C15、C12 和 P7.6/D14，卸仓舵机直接锁仓，不驱动转台。 */
    app_servo_test_init();
#elif (MAIN_RUN_MODE == MAIN_RUN_MODE_SERVO_SEQUENCE)
    app_servo_sequence_init();
#elif (MAIN_RUN_MODE == MAIN_RUN_MODE_STEPPER_TEST)
    /* 只配置引脚与 GPT1，不发脉冲；回原点在主循环 1s 后开始。 */
    app_stepper_test_init();
#endif

#if (MAIN_MODE_IS_STANDALONE != 0)
    /* 单模块台架模式：不初始化底盘、IMU、编码器和电机 PWM，
     * 避免未接 IMU 的台架主板卡在初始化里；也不设置底盘位姿。 */
#else
    /* 初始化前保持车体静止，供 IMU 零偏标定使用。 */
    chassis_ctrl_init();
#endif
#if (MAIN_MODE_IS_STANDALONE != 0)
#elif (MAIN_RUN_MODE == MAIN_RUN_MODE_POINT_NAV) || \
    (MAIN_RUN_MODE == MAIN_RUN_MODE_STORAGE_NAV) || \
    (MAIN_RUN_MODE == MAIN_RUN_MODE_STORAGE_NAV_FAST) || \
    (MAIN_RUN_MODE == MAIN_RUN_MODE_LINE_FOLLOW) || \
    (MAIN_RUN_MODE == MAIN_RUN_MODE_LINE_TRACK) || MAIN_MODE_IS_MISSION
    /* 初始里程计清零，车头朝 +y。模式 10/11 暖机后按探头排位置写入场地坐标。 */
    chassis_ctrl_set_pose(0.0f, 0.0f, 0.0f);
#else
    chassis_ctrl_set_pose(MAIN_POS_GRID_TO_M_X(MAIN_POS_NAV_START_X_GRID),
                          MAIN_POS_GRID_TO_M_Y(MAIN_POS_NAV_START_Y_GRID),
                          0.0f);
#endif

#if (MAIN_RUN_MODE == MAIN_RUN_MODE_SINGLE_WHEEL)
    /* 单轮闭环由 PIT_CH1 的 20ms 底盘任务执行。 */
  #if (1 == MAIN_PID_DEBUG_FORCE_PID)
    main_apply_debug_wheel_pid();
  #endif
    chassis_ctrl_start_single_wheel_pid_debug((uint8)MAIN_PID_DEBUG_WHEEL_INDEX,
                                              MAIN_PID_DEBUG_TARGET_MPS);
    printf("SW_BOOT wheel=%d target=%.3f kp=%.1f ki=%.1f kd=%.1f\n",
           (int)MAIN_PID_DEBUG_WHEEL_INDEX,
           MAIN_PID_DEBUG_TARGET_MPS,
           MAIN_PID_DEBUG_KP,
           MAIN_PID_DEBUG_KI,
           MAIN_PID_DEBUG_KD);
#elif (MAIN_RUN_MODE == MAIN_RUN_MODE_YAW_HOLD)
    chassis_ctrl_hold_yaw(MAIN_POS_NAV_HOLD_YAW_DEG);
#elif (MAIN_RUN_MODE == MAIN_RUN_MODE_POINT_NAV)
    /* 暖机期间保持初始航向，随后按车头朝向 0° 横移。 */
    chassis_ctrl_hold_yaw(0.0f);
#elif (MAIN_RUN_MODE == MAIN_RUN_MODE_STORAGE_NAV) || \
      (MAIN_RUN_MODE == MAIN_RUN_MODE_STORAGE_NAV_FAST)
    /* 暖机期间保持车头 +y，航点由主循环状态机依次下发。 */
    chassis_ctrl_hold_yaw(0.0f);
#elif (MAIN_RUN_MODE == MAIN_RUN_MODE_LINE_FOLLOW)
    /* 底盘先保持停止；正式巡线时由巡线状态机首拍锁航向，标定模式全程不动。 */
    app_line_follow_init();
#elif (MAIN_RUN_MODE == MAIN_RUN_MODE_LINE_TRACK)
    /* 底盘先保持停止；循迹状态机首拍锁航向，2s 后出发。 */
    app_line_track_init();
#elif MAIN_MODE_IS_MISSION
    app_mission_init((mission_mode_t)MAIN_RUN_MODE);
#endif

#if (MAIN_MODE_IS_STANDALONE != 0)
    /* 单模块台架模式不启动 CH0/CH1（其中断会调用底盘任务），
     * 改用 CH2 只产生 5ms 主循环节拍。 */
    pit_ms_init(PIT_CH2, 5);
#else
    /* CH0: 5ms 姿态采样与主循环节拍；CH1: 20ms 底盘闭环。 */
    pit_ms_init(PIT_CH0, 5);
    pit_ms_init(PIT_CH1, 20);
#endif

    /* 保留原看门狗参数：主循环停止刷新约 2s 后复位。 */
    {
        rtwdog_config_t wdt_cfg;
        RTWDOG_GetDefaultConfig(&wdt_cfg);
        wdt_cfg.enableRtwdog   = true;
        wdt_cfg.prescaler      = kRTWDOG_ClockPrescalerDivide256;
        wdt_cfg.timeoutValue   = 256U;
        wdt_cfg.enableUpdate   = true;
        wdt_cfg.workMode.enableDebug = true;
        RTWDOG_Init(RTWDOG, &wdt_cfg);
    }

    while (1)
    {
        (void)wait_for_tick();
        RTWDOG_Refresh(RTWDOG);

    #if (MAIN_RUN_MODE == MAIN_RUN_MODE_SINGLE_WHEEL)
        /* 内部每 100ms 输出目标轮速与实际轮速。 */
        chassis_pid_debug_task_5ms();
    #elif (MAIN_RUN_MODE == MAIN_RUN_MODE_YAW_HOLD)
        /* 内部每 50ms 输出航向调试数据。 */
        chassis_ctrl_attitude_debug_task_5ms();
    #elif (MAIN_RUN_MODE == MAIN_RUN_MODE_SUCTION_TEST)
        app_suction_test_task(s_main_tick_total * 5U);
    #elif (MAIN_RUN_MODE == MAIN_RUN_MODE_SERVO_TEST)
        app_servo_test_task(s_main_tick_total * 5U);
    #elif (MAIN_RUN_MODE == MAIN_RUN_MODE_SERVO_SEQUENCE)
        app_servo_sequence_task(s_main_tick_total * 5U);
    #elif (MAIN_RUN_MODE == MAIN_RUN_MODE_STEPPER_TEST)
        app_stepper_test_task(s_main_tick_total * 5U);
    #elif (MAIN_RUN_MODE == MAIN_RUN_MODE_STORAGE_NAV) || \
          (MAIN_RUN_MODE == MAIN_RUN_MODE_STORAGE_NAV_FAST)
        /*
         * 右下角存放区航点状态机：
         *   暖机 1s → 依次沿直线斜向前往各点（车头保持 +y，不转向）
         *   → 每点到位后停顿（模式 7：1s，模式 8：0.3s）→ 最后一点停完停车。
         * 坐标单位为米，顺序沿地图上的蛇形路径。
         */
        {
            typedef struct { float x_m; float y_m; } s_storage_wp_t;

            /* 场地图名义坐标：以内框底边中点为原点，单位为米。
             * 实车内部 +x 向左、+y 向前；横向偏移 150+35/2=167.5mm。
             * 末点采用确认的名义值 2.315m；上电车中心须与原点对齐。 */
            static const s_storage_wp_t s_wps[] = {
                {  0.1675f, 0.435f },
                { -0.1675f, 0.905f },
                {  0.1675f, 1.375f },
                { -0.1675f, 1.845f },
                {  0.0000f, 2.315f },
            };
            static const uint8 s_wp_count =
                (uint8)(sizeof(s_wps) / sizeof(s_wps[0]));

            static uint8  s_wp_idx        = 0U;
            static uint16 s_warmup_ticks  = 0U;
            static uint8  s_started       = 0U;
            static uint8  s_dwelling      = 0U;
            static uint16 s_dwell_ticks   = 0U;
            static uint16 s_leg_ticks     = 0U;
            static uint8  s_done          = 0U;

            /* 模式 8 与模式 7 只差到位停顿时间。 */
            const uint16 dwell_target_ticks =
#if (MAIN_RUN_MODE == MAIN_RUN_MODE_STORAGE_NAV)
                MAIN_STORAGE_NAV_DWELL_TICKS;
#else
                MAIN_STORAGE_NAV_FAST_DWELL_TICKS;
#endif

            if (!s_started) {
                if (++s_warmup_ticks >= MAIN_STORAGE_NAV_WARMUP_TICKS) {
                    s_started = 1U;
                    s_leg_ticks = 0U;
                    chassis_ctrl_move_to_m_direct(s_wps[0].x_m, s_wps[0].y_m);
                }
            } else if (!s_done) {
                if (s_dwelling) {
                    if (++s_dwell_ticks >= dwell_target_ticks) {
                        s_dwelling = 0U;
                        ++s_wp_idx;
                        if (s_wp_idx < s_wp_count) {
                            s_leg_ticks = 0U;
                            chassis_ctrl_move_to_m_direct(s_wps[s_wp_idx].x_m,
                                                          s_wps[s_wp_idx].y_m);
                        } else {
                            s_done = 1U;
                            chassis_ctrl_stop();
                        }
                    }
                } else {
                    uint8 force_arrive = 0U;

                    ++s_leg_ticks;
                    if (s_leg_ticks >= MAIN_STORAGE_NAV_LEG_TIMEOUT_TICKS) {
                        chassis_pose_t pose = chassis_ctrl_get_pose();
                        float dx = pose.x_m - s_wps[s_wp_idx].x_m;
                        float dy = pose.y_m - s_wps[s_wp_idx].y_m;

                        if ((dx * dx + dy * dy) <=
                            (MAIN_STORAGE_NAV_NEAR_M * MAIN_STORAGE_NAV_NEAR_M)) {
                            force_arrive = 1U;
                        } else if (s_leg_ticks >= MAIN_STORAGE_NAV_LEG_ABORT_TICKS) {
                            s_done = 1U;
                            chassis_ctrl_stop();
                        }
                    }

                    if ((s_done == 0U) &&
                        ((force_arrive != 0U) || (chassis_ctrl_is_arrived() != 0U))) {
                        s_dwelling    = 1U;
                        s_dwell_ticks = 0U;
                    }
                }
            }
        }
    #elif (MAIN_RUN_MODE == MAIN_RUN_MODE_LINE_FOLLOW)
        /* 暖机 20s → 巡线到各横线停顿 → 第 5 点停完停车；参数见 configLine.h。 */
        app_line_follow_task(s_main_tick_total * 5U);
    #elif (MAIN_RUN_MODE == MAIN_RUN_MODE_LINE_TRACK)
        /* 横线只校准，吸点刹停，末站结束。参数见 configLine.h。 */
        app_line_track_task(s_main_tick_total * 5U);
    #elif MAIN_MODE_IS_MISSION
        app_mission_task();
    #elif (MAIN_RUN_MODE == MAIN_RUN_MODE_POINT_NAV)
        main_strafe_task(s_main_tick_total * 5U);
    #endif
    }
}
