#include "drv_line_ir8.h"

#include "fsl_lpi2c.h"
#include "zf_driver_iic.h"

#include "config/configLine.h"
#include "config/pinMap.h"

void line_ir8_init(void)
{
    iic_init(IIC_1, LINE_IIC_ADDR, LINE_IIC_BAUD_HZ, LINE_IR_IIC_SCL_PIN, LINE_IR_IIC_SDA_PIN);
}

uint8_t line_ir8_read(uint8_t *state)
{
    /* 不用 zf 的 iic_read_8bit_register：它吞掉错误并返回 0，而 0 恰好表示
     * "8 路全压黑"，会被当成停顿横线；这里直接用 SDK 并检查返回状态。 */
    lpi2c_master_transfer_t xfer = {0};
    uint8_t value = 0U;

    xfer.slaveAddress   = LINE_IIC_ADDR;
    xfer.direction      = kLPI2C_Read;
    xfer.subaddress     = LINE_IIC_REG_STATE;
    xfer.subaddressSize = 1U;
    xfer.data           = &value;
    xfer.dataSize       = 1U;
    xfer.flags          = (uint32_t)kLPI2C_TransferDefaultFlag;

    if (LPI2C_MasterTransferBlocking(LPI2C1, &xfer) != kStatus_Success) {
        return 0U;
    }
    *state = value;
    return 1U;
}
