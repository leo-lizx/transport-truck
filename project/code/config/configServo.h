#ifndef CONFIG_SERVO_H
#define CONFIG_SERVO_H

/* FeETech FS5323M 数字舵机台架测试参数（2026-10-28 换用）。
 * 厂家参数：4.8–6V、500–2500µs（中位 1500µs）、180°(±5°)、
 * 堵转 21.5kg·cm / 1.5A@6V、空载 0.16s/60°、25T 输出轴。
 * 脉宽映射统一采用官方例程公式：
 *   duty = PWM_DUTY_MAX / (1000/freq) * (0.5 + angle/90)
 * 即 0.5ms→0°、1.5ms→90°、2.5ms→180°，与舵机 500–2500µs 量程一致，
 * 0–180° 全行程都在额定范围内。
 * 频率采用 50Hz（周期 20ms，FS5323M 标准刷新率）：
 *   此前 300Hz（周期 3.33ms）下 180°(2.5ms) 占空比高达 75%、低电平仅 0.83ms，
 *   实机空载模式 6 出现无法到 180° 端点的异常；50Hz 下 2.5ms 占空比仅 12.5%。 */
#define SERVO_PWM_FREQ_HZ           (50U)
#define SERVO_ANGLE_RANGE_DEG       (180.0f)

/* 模式 5 单独驱动 B13 卸仓 BDS300，50 Hz 对应 20 ms 周期。
 * 中位时两颗偏心螺丝竖直。半径 7 mm，单侧行程 8 mm，半角 asin(4/7)。
 * 按当前实车安装方向，指令角增大插销，减小抽销。 */
#define UNLOAD_SERVO_PWM_HZ         (50U)
#define UNLOAD_SERVO_CENTER_DEG     (90.0f)   /* C12 装舵盘时回中 */
#define UNLOAD_SERVO_LOCK_DEG       (124.85f) /* 上电和复位直接输出锁仓角 */
#define UNLOAD_SERVO_OPEN_DEG       (55.15f)
#define UNLOAD_SERVO_LOCK_STEP_DEG  (1.0f)   /* 慢速插销，便于装仓 */
#define UNLOAD_SERVO_OPEN_STEP_DEG  (6.0f)   /* 快速抽销 */
#define UNLOAD_SERVO_STEP_MS        (20U)

/* 模式 6：上电定位后手动标定，K1/K2 粗调，K3/K4 微调。 */
#define SERVO_SEQ_HOME_DEG          (90.0f)
#define SERVO_SEQ_COARSE_STEP_DEG   (10.0f)
#define SERVO_SEQ_FINE_STEP_DEG     (0.5f)

#endif /* CONFIG_SERVO_H */
