#ifndef APP_SERVO_TEST_H
#define APP_SERVO_TEST_H

#include <stdint.h>

/* 模式 5 和 14 启动时锁仓，手动操作前要先稳定松开对应按键。 */
void app_servo_test_init(void);

/* 模式 14 自动抽销，不读按键。返回 1 仅表示开仓指令已全部发出。 */
uint8_t app_servo_test_open_step(uint32_t now_ms);

/* 主循环每 5ms 调用，now_ms 为累计节拍时间，允许 uint32_t 回绕。
 * 每次最多推进一步，长按不连发。 */
void app_servo_test_task(uint32_t now_ms);

#endif /* APP_SERVO_TEST_H */
