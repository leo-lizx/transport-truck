#ifndef DRV_SERVO_H
#define DRV_SERVO_H

/* 初始化 P16/C30 舵机 PWM（50Hz），并停在 home_deg。
 * 角度范围 0–180°，超出会被限幅。 */
void servo_init(float home_deg);

/* 设置舵机角度（0–180°），超范围会被限幅。 */
void servo_set_angle(float deg);

/* 模式 5 专用 BDS300，独立于转台。初始化即给出锁仓脉冲。 */
void unload_servo_init(void);
void unload_servo_set_angle(float deg);

#endif /* DRV_SERVO_H */
