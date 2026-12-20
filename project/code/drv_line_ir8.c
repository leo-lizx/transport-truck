#include "drv_line_ir8.h"

#include "fsl_lpi2c.h"
#include "zf_driver_delay.h"
#include "zf_driver_gpio.h"
#include "zf_driver_iic.h"

#include "config/configLine.h"
#include "config/pinMap.h"

/* SDK 默认 I2C_RETRY_TIMES = 0（无限死等），从机未就绪或 SDA 锁死会卡死主循环触发看门狗复位。
 * 这里改用有限轮询超时（528 MHz 下约 1 ms），出错立即复位外设并返回 0，绝不阻塞 5 ms 节拍。 */
#define LINE_IR8_WAIT_LIMIT     (50000U)
#define LINE_IR8_SCL_GPIO       B16
#define LINE_IR8_SDA_GPIO       B17

static void line_ir8_recover_bus(void)
{
    uint8_t i;

    gpio_init(LINE_IR8_SCL_GPIO, GPO, GPIO_HIGH, GPO_OPEN_DTAIN);
    gpio_init(LINE_IR8_SDA_GPIO, GPO, GPIO_HIGH, GPO_OPEN_DTAIN);
    system_delay_us(10U);
    for (i = 0U; i < 9U; ++i) {
        gpio_low(LINE_IR8_SCL_GPIO);
        system_delay_us(10U);
        gpio_high(LINE_IR8_SCL_GPIO);
        system_delay_us(10U);
    }
    /* 发送一次 STOP 条件（SCL 高电平时 SDA 由低拉高）释放总线。 */
    gpio_low(LINE_IR8_SDA_GPIO);
    system_delay_us(10U);
    gpio_high(LINE_IR8_SCL_GPIO);
    system_delay_us(10U);
    gpio_high(LINE_IR8_SDA_GPIO);
    system_delay_us(10U);
}

static void line_ir8_reset_peripheral(void)
{
    LPI2C_MasterReset(LPI2C1);
    line_ir8_recover_bus();
    iic_init(IIC_1, LINE_IIC_ADDR, LINE_IIC_BAUD_HZ, LINE_IR_IIC_SCL_PIN, LINE_IR_IIC_SDA_PIN);
}

static uint8_t lpi2c_push_cmd(uint32_t cmd)
{
    uint32_t tx_fifo_size = (uint32_t)FSL_FEATURE_LPI2C_FIFO_SIZEn(LPI2C1);
    uint32_t wait = LINE_IR8_WAIT_LIMIT;

    while (wait-- > 0U) {
        uint32_t msr = LPI2C1->MSR;
        uint32_t tx_cnt = (LPI2C1->MFSR & LPI2C_MFSR_TXCOUNT_MASK) >> LPI2C_MFSR_TXCOUNT_SHIFT;

        if ((msr & (uint32_t)kLPI2C_MasterErrorFlags) != 0U) {
            return 0U;
        }
        if (tx_cnt < tx_fifo_size) {
            LPI2C1->MTDR = cmd;
            return 1U;
        }
    }
    return 0U;
}

void line_ir8_init(void)
{
    line_ir8_recover_bus();
    iic_init(IIC_1, LINE_IIC_ADDR, LINE_IIC_BAUD_HZ, LINE_IR_IIC_SCL_PIN, LINE_IR_IIC_SDA_PIN);
}

uint8_t line_ir8_read(uint8_t *state)
{
    uint32_t wait = LINE_IR8_WAIT_LIMIT;
    uint32_t rx_val = 0U;

    while ((LPI2C1->MSR & (uint32_t)(kLPI2C_MasterBusBusyFlag | kLPI2C_MasterBusyFlag)) != 0U) {
        if (wait-- == 0U) {
            line_ir8_reset_peripheral();
            return 0U;
        }
    }

    LPI2C_MasterClearStatusFlags(LPI2C1, (uint32_t)kLPI2C_MasterClearFlags);
    LPI2C1->MCFGR1 &= ~LPI2C_MCFGR1_AUTOSTOP_MASK;

    if (!lpi2c_push_cmd(LPI2C_MTDR_CMD(0x4U) | (uint32_t)(LINE_IIC_ADDR << 1U)) ||
        !lpi2c_push_cmd(LPI2C_MTDR_CMD(0x0U) | (uint32_t)LINE_IIC_REG_STATE) ||
        !lpi2c_push_cmd(LPI2C_MTDR_CMD(0x4U) | (uint32_t)((LINE_IIC_ADDR << 1U) | 1U)) ||
        !lpi2c_push_cmd(LPI2C_MTDR_CMD(0x1U) | 0U) ||
        !lpi2c_push_cmd(LPI2C_MTDR_CMD(0x2U))) {
        line_ir8_reset_peripheral();
        return 0U;
    }

    wait = LINE_IR8_WAIT_LIMIT;
    while (1) {
        uint32_t msr = LPI2C1->MSR;
        if ((msr & (uint32_t)kLPI2C_MasterErrorFlags) != 0U) {
            line_ir8_reset_peripheral();
            return 0U;
        }
        rx_val = LPI2C1->MRDR;
        if ((rx_val & LPI2C_MRDR_RXEMPTY_MASK) == 0U) {
            break;
        }
        if (wait-- == 0U) {
            line_ir8_reset_peripheral();
            return 0U;
        }
    }

    wait = LINE_IR8_WAIT_LIMIT;
    while ((LPI2C1->MSR & (uint32_t)kLPI2C_MasterStopDetectFlag) == 0U) {
        if ((LPI2C1->MSR & (uint32_t)kLPI2C_MasterErrorFlags) != 0U || wait-- == 0U) {
            line_ir8_reset_peripheral();
            return 0U;
        }
    }

    *state = (uint8_t)(rx_val & 0xFFU);
    return 1U;
}
