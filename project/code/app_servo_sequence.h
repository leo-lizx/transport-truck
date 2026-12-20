#ifndef APP_SERVO_SEQUENCE_H
#define APP_SERVO_SEQUENCE_H

#include <stdint.h>

/* 模式 6：上电到 90° 后保持。K1/K2 粗调 ±10°，K3/K4 微调 ±0.5°。
 * IAR Live Watch 可直接读写目标角，范围 0–180°。 */
extern volatile float g_servo_cmd_deg;

void app_servo_sequence_init(void);

/* 主循环每 5ms 调用，按键稳定按下一次只调一步。 */
void app_servo_sequence_task(uint32_t now_ms);

#endif /* APP_SERVO_SEQUENCE_H */
