#ifndef CONFIG_LINE_H
#define CONFIG_LINE_H

/* 模式 10：按场地图已知的 S 形黑线做前馈，让探头排全程压在线上斜向快速前进；
 * 八路红外只做小幅纠偏，8 路全黑 = 停顿横线，停 2 s 后进入下一段。
 * 车头全程朝 +y（yaw = 0），只靠横移 vx 跟线，前进 vy 按到下一停点的距离规划。
 * 场地坐标（m）：x 以场地中线（起点直引导线）为 0，+x 向左（= 底盘 vx 正方向）；
 * y 从场地内框下沿量起，+y 向前。起步时程序把里程计改写成场地坐标。 */

/* ---- 模块通信（模块资料：地址 0x12，寄存器 0x30 读 8 路状态） ---- */
#define LINE_IIC_ADDR                   (0x12U)
#define LINE_IIC_REG_STATE              (0x30U)
#define LINE_IIC_BAUD_HZ                (100000U)
/* 连续读失败次数达到此值（5 ms 一次）即停车报故障。 */
#define LINE_IIC_FAIL_MAX               (10U)

/* ---- 传感器排几何 ---- */
#define LINE_SENSOR_COUNT               (8U)
/* 相邻探头中心距（mm），实测 11.5 mm（2026-12-02）。 */
#define LINE_SENSOR_PITCH_MM            (11.5f)
/* X1(L1) 所在一侧：+1 = 在 +x（实车左）侧，-1 = 在 -x 侧。实车 L1 在左（已确认）。 */
#define LINE_SENSOR_DIR                 (1)
/* 探头排在车体中心前方的距离（m）：底板长 282 → 中心到前沿 141 mm；
 * 模块外沿伸出底板 30 mm；探头中心距模块外沿约 4.5 mm。141 + 30 − 4.5 ≈ 166 mm。
 * 假定模块左右居中安装（探头排中心在车体中线上）。 */
#define LINE_BAR_AHEAD_M                (0.166f)
/* 通用判据为 8 路全黑。模式 14 在横线窗口另允许只漏一个边探头。 */
#define LINE_CROSS_MIN_COUNT            (8U)
/* 横线须连续确认的采样次数（5 ms 一次）。 */
#define LINE_CROSS_CONFIRM_SAMPLES      (2U)

/* ---- Q-2.X8-3，内框 800 × 2500 mm，蓝色起点为内框底边中点 ----
 * 直线从 0 到 155 mm，首尾过渡段与中间等间距余弦段相切。
 * 弯顶距方块边 150 mm，方块宽 35 mm。第 5 块中心在 (0, 2.4825)。 */
#define LINE_PATH_Y_BEGIN_M             (0.155f)
#define LINE_PATH_Y_END_M               (2.150f)
#define LINE_PATH_AMP_M                 (0.1675f)
#define LINE_PATH_HALF_PERIOD_M         (0.470f)
#define LINE_PATH_APEX1_Y_M             (0.435f)
#define LINE_PATH_APEX_COUNT            (4U)
#define LINE_STOP_COUNT                 (5U)
#define LINE_CROSS_FIELD_Y_M_INIT       { 0.435f, 0.905f, 1.375f, 1.845f, 2.315f }

/* 模式 10、13 沿用排中心在起弯点的放车方式。模式 11、14 见下方蓝框配置。 */
#define LINE_START_BAR_FIELD_Y_M        LINE_PATH_Y_BEGIN_M
/* 只在预计位置 ±此范围内接受横线；越过上界仍未见横线则按里程计停车。 */
#define LINE_STOP_WINDOW_M              (0.100f)
/* 横线确认前此距离内看到过普通线，才用它校正 x。 */
#define LINE_X_FIX_MAX_GAP_M            (0.030f)
#define LINE_STOP_DWELL_MS              (2000U)
/* 等待底盘到位的上限。超时后模式 10 进入停顿，模式 11 停车报故障。 */
#define LINE_STOP_SETTLE_TIMEOUT_MS     (3000U)

/* ---- 前进速度规划（vy，沿 +y）---- */
#define LINE_V_CRUISE_MPS               (0.50f)
#define LINE_ACCEL_MPS2                 (1.50f)
#define LINE_DECEL_MPS2                 (1.50f)
/* 合速度上限：vy·sqrt(1+斜率²) 不超过此值，斜线段自动降 vy。 */
#define LINE_V_TOTAL_MAX_MPS            (0.80f)
/* 车中心离预计停点此距离内保持低速，等横线。 */
#define LINE_SEEK_DIST_M                (0.050f)
#define LINE_SEEK_SPEED_MPS             (0.15f)
/* 单段（停点到停点）最长时间，超时停车报故障。 */
#define LINE_SEG_TIMEOUT_MS             (6000U)

/* ---- 横移 vx = 模型斜率·vy + Kp·e ----
 * e：看得到线时取滤波后的传感器偏差，丢线时取"模型线位置 − 里程计 x"。
 * 前馈承担主要横移量，Kp 只修剩余误差；偏差先低通再过死区，防量化跳变引起抖动。 */
#define LINE_KP_PER_S                   (4.0f)
#define LINE_OFFSET_LPF_ALPHA           (0.30f)
#define LINE_DEADBAND_MM                (3.0f)
#define LINE_VX_MAX_MPS                 (1.00f)

/* ---- 启动 ---- */
/* 模块资料要求每次上电至少等 20 s 让探头稳定；此期间车头锁定、不平移。 */
#define LINE_WARMUP_MS                  (20000U)

/* 1 = 只读传感器、底盘保持停止，用于标定（手推车观察 Live Watch）；0 = 正式运行。 */
#define LINE_FOLLOW_SENSOR_ONLY         (0)

/* ---- 模式 11、14：蓝框起步，惯导切弯，近站居中。比赛末站停在横线 ---- */
/* 1 = 探头排中心放在蓝色起点，车中心 y = -166 mm。
 * 0 = 车中心放在蓝色起点，排中心 y = +166 mm。两种放法都锁 yaw = 0°。 */
#ifndef LINE_TRACK_START_BAR_AT_BLUE
#define LINE_TRACK_START_BAR_AT_BLUE    (1)
#endif
#define LINE_TRACK_WARMUP_MS            (2000U)  /* 只等 IMU，红外模块须提前上电 */
#define LINE_TRACK_DWELL_MS             (1000U)  /* 站 1～4 到吸点后观察 */
#define LINE_TRACK_SEG_TIMEOUT_MS       (8000U)
#define LINE_TRACK_WINDOW_M             (0.090f)
#define LINE_TRACK_LAST_SEEK_EXTRA_M    (0.040f) /* 模式 14 末站里程可能比横线提前，仍在原窗口内确认 */
#define LINE_TRACK_ADVANCE_MAX_MPS      (0.68f)  /* 模式 14 FAST，横线已确认后的 75 mm */
#define LINE_TRACK_ADVANCE_SLOW_M       (0.020f) /* 最后 20 mm 恢复找线速度上限再制动 */
#define LINE_TRACK_TRIM_MAX_MPS         (0.32f)  /* 模式 14 制动后按剩余距离收速 */
#define LINE_TRACK_TRIM_KP_PER_S        (22.0f)
#define LINE_TRACK_TRIM_TOL_M           (0.010f) /* 模式 14 停车微调每轴目标，末站前移也用此横向容差 */
#define LINE_TRACK_TRIM_MS              (500U)   /* 超时转入原有停车观察流程 */
#define LINE_TRACK_PICK_ADVANCE_M       (0.075f)
#define LINE_TRACK_PICK5_ADVANCE_M      (0.145f) /* 独立试车值，按末站实测修正 */
#define LINE_TRACK_LOST_MAX_M           (0.080f)
#define LINE_TRACK_NORMAL_MAX_COUNT     (3U)    /* 4～7 路可能是横线前沿，不能更新纵线偏差 */
#define LINE_TRACK_VX_FF_GAIN           (1.00f)
#define LINE_TRACK_VX_MAX_MPS           (1.20f) /* 仅模式 11、14 */
#define LINE_TRACK_CURVE_AX_MPS2        (6.2f)  /* 低于底盘横向 6.8，给纠偏留余量 */
#define LINE_TRACK_CENTER_DIST_M        (0.120f)
#define LINE_TRACK_IR_BEGIN_MM          (8.0f)  /* 跟踪误差小，用惯导 */
#define LINE_TRACK_IR_MID_MM            (15.0f)
#define LINE_TRACK_IR_FULL_MM           (25.0f)
#define LINE_TRACK_KP_PER_S             (7.0f)
#define LINE_TRACK_CENTER_KP_PER_S      (13.0f) /* 进站收拢，避免只压到部分横线 */
#define LINE_TRACK_SLOW_BEGIN_M         (0.020f)
#define LINE_TRACK_SLOW_FULL_M          (0.038f)
#define LINE_TRACK_ON_LINE_VY_MPS       (0.20f) /* 正常压线纠偏下限，仍服从起步与站前规划 */
#define LINE_TRACK_RECOVER_VY_MPS       (0.08f) /* 脱线恢复 */
#define LINE_TRACK_RECOVER_DECEL_MPS2   (8.0f)  /* 丢线时尽快收速，保留 80 mm 内的追线距离 */
#define LINE_TRACK_LAUNCH_CRUISE_MPS    (0.95f) /* 起点到第一拐点（0~155 mm）纯惯导直行上限 */
#define LINE_TRACK_LAUNCH_ENTRY_MPS     (0.25f) /* 进入 155 mm 第一拐点时的平稳衔接纵速 */
#define LINE_TRACK_BEND1_CRUISE_MPS     (0.75f) /* 第一弯（直行转横移）巡航上限 */
#define LINE_TRACK_BEND1_CENTER_MPS     (0.46f) /* 关闭内切后按原始余弦弯的换向余量限速 */
#define LINE_TRACK_BEND1_ACCEL_MPS2     (2.5f)
#define LINE_TRACK_BEND1_DECEL_MPS2     (2.0f)
#define LINE_TRACK_ENTRY_RAMP_M         (0.035f) /* 首弯斜线两端平滑衔接 */
#define LINE_TRACK_REARM_M              (0.050f) /* 任务模式分段重启，防同一横线重触发 */

/* 0 恢复中心线。换档不改变内切量。 */
#ifndef LINE_TRACK_INNER_CUT_MM
#define LINE_TRACK_INNER_CUT_MM         (25.0f)
#endif

/* 模式 13 的独立循迹段保留原标定。 */
#define LINE_MISSION_KP_PER_S           (10.0f)
#define LINE_MISSION_OFFSET_LPF_ALPHA   (0.30f)
#define LINE_MISSION_DEADBAND_MM        (1.5f)
#define LINE_MISSION_VX_SLEW_MPS2       (6.8f)

/* 只改 LINE_TRACK_SPEED 即可换档。保守档沿用满载实测通过的模式 10 参数。 */
#define LINE_TRACK_SAFE                 (1)
#define LINE_TRACK_MEDIUM               (2)
#define LINE_TRACK_FAST                 (3)
#ifndef LINE_TRACK_SPEED
#define LINE_TRACK_SPEED                LINE_TRACK_FAST
#endif
#if LINE_TRACK_SPEED == LINE_TRACK_SAFE
#define LINE_TRACK_V_CRUISE_MPS         LINE_V_CRUISE_MPS
#define LINE_TRACK_V_TOTAL_MAX_MPS      LINE_V_TOTAL_MAX_MPS
#define LINE_TRACK_ACCEL_MPS2           LINE_ACCEL_MPS2
#define LINE_TRACK_DECEL_MPS2           LINE_DECEL_MPS2
#define LINE_TRACK_SEEK_DIST_M          LINE_SEEK_DIST_M
#define LINE_TRACK_SEEK_SPEED_MPS       LINE_SEEK_SPEED_MPS
#elif LINE_TRACK_SPEED == LINE_TRACK_MEDIUM
#define LINE_TRACK_V_CRUISE_MPS         (1.05f)
#define LINE_TRACK_V_TOTAL_MAX_MPS      (1.05f)
#define LINE_TRACK_ACCEL_MPS2           (3.5f)
#define LINE_TRACK_DECEL_MPS2           (5.0f)
#define LINE_TRACK_SEEK_DIST_M          (0.070f)
#define LINE_TRACK_SEEK_SPEED_MPS       (0.34f)
#elif LINE_TRACK_SPEED == LINE_TRACK_FAST
#define LINE_TRACK_V_CRUISE_MPS         (1.35f)
#define LINE_TRACK_V_TOTAL_MAX_MPS      (1.35f)
#define LINE_TRACK_ACCEL_MPS2           (5.5f)
#define LINE_TRACK_DECEL_MPS2           (7.0f)
#define LINE_TRACK_SEEK_DIST_M          (0.035f)
#define LINE_TRACK_SEEK_SPEED_MPS       (0.38f)
#else
#error "Select LINE_TRACK_SAFE, LINE_TRACK_MEDIUM or LINE_TRACK_FAST"
#endif

#endif /* CONFIG_LINE_H */
