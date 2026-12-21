#ifndef CONFIG_MISSION_H
#define CONFIG_MISSION_H

#include "configStepper.h"

/* 模式 14 实车采样。只写当次运行的 RAM，置 0 可去掉整个记录区。 */
#ifndef MISSION_LOG_ENABLE
#define MISSION_LOG_ENABLE                  (1)
#endif

/* B07C。臂系角相对车头，左正（实测角度增大=左转）；中桥/双仓为实测值，取块与卸箱按中桥推算。 */
#define MISSION_LEFT                        (1)
#define MISSION_RIGHT                       (-1)
#define MISSION_TEST_PICK_SIDE              MISSION_LEFT
#define MISSION_DROP_RIGHT                  (0)      /* 模式 15：右侧取件 → 单仓高位放气 */
#define MISSION_DROP_LEFT                   (1)      /* 模式 15：左侧取件 → 左仓高位放气 */
#define MISSION_DROP_STATION5               (2)      /* 模式 15：第 5 站取块 → 原地放入右仓 → 倒车停稳 */
#define MISSION_DROP_UNLOAD                 (3)      /* 模式 15：第 5 站倒车停稳后再转中桥吸箱卸货 */
#ifndef MISSION_DROP_TEST_MODE
/* 模式 15 只改下一行。右侧单站选 MISSION_DROP_RIGHT，第 5 站取块并卸箱选 MISSION_DROP_UNLOAD。 */
#define MISSION_DROP_TEST_MODE              MISSION_DROP_RIGHT
#endif
#define MISSION_LINK_TEST_STATIONS          (1U)     /* 模式 13，1～4 */
/* 相对车头的取块方向。模式 14 末站车身右转，臂向左补偿。 */
#define MISSION_STATION_SIDES               {MISSION_RIGHT, MISSION_LEFT, MISSION_RIGHT, MISSION_LEFT, MISSION_LEFT}
#define MISSION_PICK_ANGLE_DEG              (59.5f)
#define MISSION_SERVO_SIGN                  (1.0f)
#define MISSION_SERVO_CENTER_DEG            (85.5f)  /* 实测：提箱中桥中心 */
#define MISSION_SERVO_PICK_LEFT_DEG         (MISSION_SERVO_CENTER_DEG + MISSION_SERVO_SIGN * MISSION_PICK_ANGLE_DEG)  /* 145.0° */
#define MISSION_SERVO_PICK_RIGHT_DEG        (MISSION_SERVO_CENTER_DEG - MISSION_SERVO_SIGN * MISSION_PICK_ANGLE_DEG)  /* 26.0° */
#define MISSION_SINGLE_BIN_DEG              (85.0f)  /* 模式 14 和模式 15 右侧试抓共用，保留 85.5° 视觉基准 */
#define MISSION_SERVO_BIN_LEFT_DEG          (99.6f)  /* 实测：左仓中心（+14.1°） */
#define MISSION_SERVO_BIN_RIGHT_DEG         (73.0f)  /* 右仓中心（-12.5°） */
#define MISSION_RIGHT_TEST_PICK_DEG         (30.5f)  /* 模式 15 右侧试抓及模式 14 第 1、3 站 */
#define MISSION_LEFT_TEST_PICK_DEG          (140.5f) /* 模式 15 左侧试抓及模式 14 第 2、4 站 */
#define MISSION_TASK_MS                     (5U)     /* PIT_CH0 唤醒主循环 */
#define MISSION_START_DEBOUNCE_MS           (20U)    /* 模式 15，C15 先松开再按下 */
#define MISSION_SERVO_UNLOAD_DEG            (MISSION_SERVO_CENTER_DEG - MISSION_SERVO_SIGN * 80.0f)                     /* 5.5° */
#define MISSION_SERVO_SLEW_DPS              (180.0f) /* 取块、转仓、转中桥，0.9°/5ms */
#define MISSION_SERVO_SETTLE_MS             (750U)   /* 普通转臂从发出目标角开始计时，模式 14 转仓单独计时 */
#define MISSION_BIN_SETTLE_MS               (100U)   /* 模式 14 转仓发完目标角后留给舵机跟随的时间 */
/* 仅用于整箱提至最高位后从中桥转向卸货区。 */
#define MISSION_UNLOAD_SERVO_SLEW_DPS       (105.0f) /* 满载转出限速，0.525°/5ms */
#define MISSION_UNLOAD_SERVO_RAMP_MS        (100U)   /* 起步加速和到角减速各约 100 ms */
#define MISSION_UNLOAD_SERVO_SETTLE_MS      (300U)   /* 指令角到达后再等货框稳定 */

/* 从上限位二次慢碰的零点向下为正。就绪时退开 STEPPER_READY_MM (2 mm)。
 * 185.0 为实车 B07C 回零就绪自然唇高实测值（最低点约 13 mm，总有效行程约 172 mm；
 * 185.0 mm 处挂 35 mm 方块旋转实测不碰双仓）。模式 9 的 40 mm 上限不变。 */
#define MISSION_STEPPER_HOME_READY_LIP_MM   (185.0f)
#define MISSION_DOWN_MM(lip_mm)             ((MISSION_STEPPER_HOME_READY_LIP_MM + STEPPER_READY_MM) - (lip_mm))
#define MISSION_STEPPER_MAX_DOWN_MM         (170.0f)
#define MISSION_HOME_SEARCH_MM              (MISSION_STEPPER_MAX_DOWN_MM + 10.0f)
#define MISSION_STEPPER_SPEED_MMPS          (60.0f)
#define MISSION_COMPETITION_LIFT_MMPS       (135.0f) /* 模式 14 常规升降，18 kHz，回零单独限速 */
#define MISSION_COMPETITION_ACCEL_MMPS2     (550.0f)
#define MISSION_SAFE_LIP_MM                 (182.0f)
#define MISSION_TRAVEL_LIP_MM               (185.0f)
/* 棋盘格垫在 35 mm 块上，胶唇到格面为 133 - (35 + 3.3) = 94.7 mm。
 * 去掉棋盘格后胶唇离地 129.7 mm，取 130 mm。模式 12～15 首次观察和补吸共用。 */
#define MISSION_OBSERVE_LIP_MM              (130.0f)
#define MISSION_BLOCK_TOP_MM                (35.0f)
#define MISSION_PICK_PRESS_MM               (3.0f)
#define MISSION_RETRY_EXTRA_MM              (1.0f)
#define MISSION_DROP_LIPS_MM                {73.0f, 108.0f, 143.0f}  /* 实测底板 35mm + 块高 + 3mm 轻放 */
#define MISSION_BRIDGE_LIP_MM               (145.0f)                 /* 实测提箱中桥顶面 145mm */
#define MISSION_BRIDGE_PRESS_MM             (4.0f)                   /* 中桥名义压缩 4 mm，目标自然唇高 141 mm */
#define MISSION_UNLOAD_TOP_SETTLE_MS        (200U)   /* 整箱提到软件最高位后，保持中桥角等货框稳定 */
#define MISSION_UNLOAD_LIP_MM               (110.0f)                 /* 实测货箱净高 110mm */
#define MISSION_PUMP_LEAD_MS                (100U)
#define MISSION_COMPETITION_PUMP_LEAD_MS    (20U)    /* 开泵后等一拍底盘周期，再带泵下降 98 mm */
#define MISSION_VACUUM_HOLD_MS              (250U)   /* 取物块下压到位后保压 */
#define MISSION_BRIDGE_HOLD_MS              (750U)   /* 吸货框下压到位后保压 */
#define MISSION_RELEASE_MS                  (350U)   /* 分层放料及左右单站试抓 */
#define MISSION_COMPETITION_RELEASE_MS      (500U)   /* 模式 14 五站放块，原地停泵开阀，等物块脱吸落仓 */
#define MISSION_STATION5_RELEASE_MS         (700U)   /* 模式 15 第 5 站放块后原地泄气 */
/* 巡线行驶期间可完成转仓、泄气和下一站转臂。离站净空未经实车确认前沿用已验证的 185 mm。 */
#define MISSION_STOW_CLEAR_LIP_MM           MISSION_TRAVEL_LIP_MM
#define MISSION_STOW_SERVO_SETTLE_MS        (100U)
#define MISSION_STOW_PHASE_TIMEOUT_MS       (4000U)
/* 整箱开阀后约 500 ms 才脱吸。提前量从下降到位时刻倒推，开阀总时长含下降段。 */
#define MISSION_UNLOAD_RELEASE_LEAD_MS      (450U)   /* 设为 0 则到位后再泄气 */
#define MISSION_UNLOAD_RELEASE_MS           (550U)

/* 单向视觉。偏差单位 mm，速度单位 m/s。 */
#define MISSION_VISION_SIGN_EX              (1.0f)
#define MISSION_VISION_SIGN_EY              (1.0f)
#define MISSION_VISION_TIMEOUT_MS           (150U)
#define MISSION_CAMERA_START_FRAMES         (3U)     /* 模式 14 发车前确认相机连续出帧，允许空画面 */
#define MISSION_OBSERVE_SETTLE_MS           (250U)
#define MISSION_COMPETITION_OBSERVE_MS      (120U)   /* 已停车且预降到位后再接收新帧 */
#define MISSION_ALIGN_TIMEOUT_MS            (5000U)
#define MISSION_VISUAL_KP_PER_S             (10.0f)  /* 模式 14 连续视觉纠偏 */
#define MISSION_VISUAL_MIN_MPS              (0.045f)
#define MISSION_VISUAL_LEAD_FRAMES          (1.5f)   /* OpenART EMA α=0.45，按相邻帧变化提前收速 */
#define MISSION_VISUAL_COAST_MS             (35U)    /* 已移动时，约一帧未更新就收速等新帧 */
#define MISSION_VISUAL_HOLD_MS              (80U)    /* 帧过期后停车，静止起步也不得继续给速 */
#define MISSION_VISUAL_STALL_MS             (60U)    /* 连续三个底盘周期给速仍静止才补偿 */
#define MISSION_VISUAL_START_MPS            (0.12f)  /* 起步补偿上限，检测到运动即撤掉 */
#define MISSION_VISUAL_START_ACCEL          (0.90f)  /* m/s² */
#define MISSION_VISUAL_STOP_MM              (3.0f)   /* 两轴均进入停车区后，超过 MISSION_ALIGN_TOL_MM 才重新纠偏 */
#define MISSION_VISUAL_QUIET_MS             (40U)    /* 车速连续达标两个底盘周期后，才计入新帧 */
#define MISSION_VISUAL_CONFIRM_FRAMES       (2U)     /* 停稳后连续对准才开泵 */
#define MISSION_VISUAL_PROGRESS_MM          (2.0f)
#define MISSION_VISUAL_GRACE_MS             (1000U)  /* 首次发现或偏差明显缩小时留出收尾时间 */
#define MISSION_ALIGN_FALLBACK_MM           (5.0f)
#define MISSION_ALIGN_COARSE_MM             (12.0f)
#define MISSION_ALIGN_KP_PER_S              (10.0f)
#define MISSION_ALIGN_MAX_MPS               (0.30f)
#define MISSION_ALIGN_PULSE_SPEED_MPS       (0.30f)
#define MISSION_ALIGN_PULSE_MS              (60U)    /* 普通站起动后继续推步，第 5 站检测到起动即停下复拍 */
#define MISSION_ALIGN_PULSE_MAX_MS          (1200U)  /* 单次微步等待破静摩擦上限，防堵转死推 */
#define MISSION_ALIGN_PAUSE_MS              (100U)
#define MISSION_ALIGN_TOL_MM                (4.0f)
#define MISSION_STOPPED_MPS                 (0.02f)
#define MISSION_ALIGN_FRAMES                (4U)     /* 模式 12、13、15 点动后连续判稳 */
#define MISSION_VERIFY_MS                   (100U)
#define MISSION_VERIFY_FRAMES               (3U)

/* 第五站沿场地 +Y 接近。模式 14 右转，模式 15 仍左转。 */
#define MISSION_PRE_PICK_ADVANCE_M          (0.075f)
#define MISSION_SHORT_MOVE_MPS              (0.30f)
#define MISSION_STATION5_YAW_DEG            (59.5f)
#define MISSION_STATION5_ADVANCE_M          (0.145f)
#define MISSION_COMPETITION_ADVANCE_MPS     (0.52f)  /* 第五站转车后沿场地 +Y 前移 */
#define MISSION_STATION5_PHASE_TIMEOUT_MS   (4000U)  /* 模式 14 右转、前移分段计时 */

/* 模式 14，B13 对框首试值。场地 X 向左、Y 向前，红框中心 (-252.5, 2325) mm。
 * 第五块对准后转轴约在 (0, 2300.6)。右转至 -90°，仓心在车头前方 185 mm。 */
#define MISSION_BIN_YAW_DEG                 (-90.0f)
#define MISSION_BIN_FORWARD_M               (0.0675f)
#define MISSION_BIN_LEFT_M                  (0.0244f)
#define MISSION_BIN_NOMINAL_PICK_Y_M        (2.3006f) /* 第五站未对准而试吸时的场地参考 */
#define MISSION_BIN_EXIT_M                  (0.100f)
#define MISSION_BIN_APPROACH_MPS            (0.40f)
#define MISSION_BIN_EXIT_MPS                (0.32f)
#define MISSION_BIN_CRAWL_MPS               (0.10f)
#define MISSION_BIN_POSITION_KP             (14.0f)   /* 1/s，前移、对框、退出末段减速 */
#define MISSION_BIN_POSITION_TOL_M          (0.0025f)
#define MISSION_BIN_YAW_TOL_DEG             (1.0f)
#define MISSION_BIN_STOP_MS                 (150U)    /* 对框后连续停稳才抽销 */
#define MISSION_BIN_LAND_MS                 (300U)    /* 最后一个开仓角指令后等待，未装落地传感器 */
#define MISSION_BIN_PHASE_TIMEOUT_MS        (3000U)   /* 单个机动阶段超时停车 */

/* 模式 15 保留原双仓倒车和吸箱试验。 */
#define MISSION_STATION5_RETREAT_BACK_M     (0.223f) /* 车体系纯直倒 (-y_body)，避开麦轮横向打滑 */
#define MISSION_STATION5_RETREAT_LEFT_M     (0.024f) /* 同步微左偏 (+x_body)，把落点 Y 压回存放区正中 */
#define MISSION_RETREAT_SPEED_MPS           (0.45f)  /* 倒车巡航速度，末段 45 mm 平滑减速防过冲 */
#define MISSION_RETREAT_MIN_MPS             (0.18f)
#define MISSION_RETREAT_DECEL_DIST_M        (0.045f)

#if MISSION_LINK_TEST_STATIONS < 1 || MISSION_LINK_TEST_STATIONS > 4
#error "MISSION_LINK_TEST_STATIONS must be 1..4"
#endif

#if MISSION_UNLOAD_SERVO_RAMP_MS == 0U
#error "MISSION_UNLOAD_SERVO_RAMP_MS must be positive"
#endif

#endif /* CONFIG_MISSION_H */
