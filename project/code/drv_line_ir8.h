#ifndef DRV_LINE_IR8_H
#define DRV_LINE_IR8_H

#include <stdint.h>

/* 八路巡线模块 I2C 驱动：LPI2C1，SCL=B16、SDA=B17（主板 P7 的 RST/INT 针）。 */
void line_ir8_init(void);

/* 读寄存器 0x30（bit7 = X1，0 = 压黑线）。成功返回 1；NAK/总线错误返回 0，*state 不变。
 * 阻塞约 0.3 ms（100 kHz），只能在主循环调用，不得在中断中调用。 */
uint8_t line_ir8_read(uint8_t *state);

#endif /* DRV_LINE_IR8_H */
