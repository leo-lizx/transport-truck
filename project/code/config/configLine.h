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
/* 8 路全部压黑才判为停顿横线（横线长 120 mm，宽于探头排约 80 mm）。 */
#define LINE_CROSS_MIN_COUNT            (8U)
/* 横线须连续确认的采样次数（5 ms 一次）。 */
#define LINE_CROSS_CONFIRM_SAMPLES      (2U)

/* ---- 黑线形状（场地工程图）----
 * 起点直引导线 x = 0，到 y ≈ 0.198 m 开始弯；之后是一段完整的余弦 S 线：
 *   x(y) = A·cos(π·(y − y_apex1) / H)
 * 弯顶在 y_apex1 + k·H（k = 0..3），左右交替；y ≈ 2.078 m 回到中线后直线到顶。
 *   A：弯顶距方块边 150 mm、方块 35 mm → 距中线 167.5 mm；
 *   H：相邻横线间距 470 mm；y_apex1：第 1 条横线 433 mm。
 * 按此模型，起弯点 433 − 235 = 198 mm，与图上"200"一致。 */
#define LINE_PATH_AMP_M                 (0.168f)
#define LINE_PATH_HALF_PERIOD_M         (0.470f)
#define LINE_PATH_APEX1_Y_M             (0.433f)
#define LINE_PATH_APEX_COUNT            (4U)

/* ---- 起点 ---- */
/* 探头排放在第一个拐角处、直线段的末端（起弯点），排中心压线。
 * 起步时用此 y 和传感器读到的线偏差换算车的场地位姿。 */
#define LINE_START_BAR_FIELD_Y_M        (0.200f)

/* ---- 停点 ---- */
#define LINE_STOP_COUNT                 (5U)
/* 5 条横线 y：间距 470 mm，第 5 条在方块 5 下方 150 mm。横线 x 由黑线模型给出。 */
#define LINE_CROSS_FIELD_Y_M_INIT       { 0.433f, 0.903f, 1.373f, 1.843f, 2.310f }
/* 只在预计位置 ±此范围内接受横线；越过上界仍未见横线则按里程计停车。 */
#define LINE_STOP_WINDOW_M              (0.100f)
/* 横线确认前此距离内看到过普通线，才用它校正 x。 */
#define LINE_X_FIX_MAX_GAP_M            (0.030f)
#define LINE_STOP_DWELL_MS              (2000U)
/* 停车后等待底盘到位的上限；超时也进入停顿，不让流程卡死。 */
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

/* ======================================================================
 * 模式 11：纯红外循迹（不用场地模型）。
 * 车头锁 0°，vx = 线斜率估计·vy + Kp·偏差；斜率由"里程计 x + 偏差"对 y 差分得到。
 * 8 路全黑 = 横线：原地停 2 s 后继续，第 5 条横线停完停车。
 * 传感器几何、通信、横线判据与模式 10 共用上面的参数。
 * ====================================================================== */
/* 上电后等待时间：只等 IMU 静止标定，不等模块 20 s 稳定（模块需提前上电）。 */
#define LINE_TRACK_WARMUP_MS            (2000U)
#define LINE_TRACK_STOP_COUNT           (5U)
#define LINE_TRACK_DWELL_MS             (2000U)
/* 起步/停顿后前进此距离才重新接受横线，防止同一条横线被识别两次。 */
#define LINE_TRACK_REARM_M              (0.050f)
/* 单段（横线到横线）最长时间，超时停车报故障。 */
#define LINE_TRACK_SEG_TIMEOUT_MS       (8000U)

/* ---- 前进速度 ---- */
#define LINE_TRACK_V_CRUISE_MPS         (0.50f)
#define LINE_TRACK_ACCEL_MPS2           (1.50f)
/* 合速度上限：vy·sqrt(1+斜率²) 不超过此值，斜线段自动降 vy。 */
#define LINE_TRACK_V_TOTAL_MAX_MPS      (0.90f)
/* 偏差超过此值时按比例降 vy，给横移留时间（弯道入口）。 */
#define LINE_TRACK_SLOW_ERR_MM          (12.0f)
#define LINE_TRACK_V_MIN_MPS            (0.15f)

/* ---- 横移（减抖：偏差低通 + 死区 + 斜率低通 + vx 变化率限制，去掉积分） ---- */
#define LINE_TRACK_KP_PER_S             (6.0f)
#define LINE_TRACK_OFFSET_LPF_ALPHA     (0.30f)
#define LINE_TRACK_DEADBAND_MM          (3.0f)
#define LINE_TRACK_VX_MAX_MPS           (1.00f)
#define LINE_TRACK_VX_SLEW_MPS2         (6.0f)
/* 线斜率 dx/dy 估计：每前进此距离差分一次，再一阶低通。 */
#define LINE_TRACK_SLOPE_BASE_M         (0.020f)
#define LINE_TRACK_SLOPE_LPF_ALPHA      (0.50f)
#define LINE_TRACK_SLOPE_MAX            (1.60f)
/* 线拐回（偏差与斜率反号且超过此值）时，斜率估计每拍衰减的比例。 */
#define LINE_TRACK_SLOPE_DECAY_ERR_MM   (6.0f)
#define LINE_TRACK_SLOPE_DECAY_PER_TICK (0.15f)

/* ---- 丢线 ---- */
/* 丢线后按最后一侧继续找线并降到最低速；累计前进超过此距离仍未找回则停车报故障。 */
#define LINE_TRACK_LOST_MAX_M           (0.080f)

#endif /* CONFIG_LINE_H */
