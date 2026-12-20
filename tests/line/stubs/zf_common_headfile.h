#ifndef LINE_HOST_SDK_H
#define LINE_HOST_SDK_H
#include "zf_common_typedef.h"
#include <stdio.h>
/* 主机串行调度，定时器和引脚仅作标识。 */
#define __DMB() ((void)0)
#define __disable_irq() ((void)0)
#define __enable_irq() ((void)0)
#define PWM_DUTY_MAX 10000U
#define DEBUG_UART_ENABLE 1
typedef enum { PWM2_MODULE2_CHB_C11, PWM2_MODULE3_CHB_D3, PWM2_MODULE0_CHA_C6, PWM2_MODULE1_CHA_C8 } pwm_channel_enum;
typedef enum { C10, D2, C7, C9 } gpio_pin_enum;
typedef enum { QTIMER2_ENCODER2, QTIMER2_ENCODER1, QTIMER1_ENCODER1, QTIMER1_ENCODER2 } encoder_index_enum;
typedef enum { QTIMER2_ENCODER2_CH1_C5, QTIMER2_ENCODER1_CH1_C3, QTIMER1_ENCODER1_CH1_C0, QTIMER1_ENCODER2_CH1_C2 } encoder_channel1_enum;
typedef enum { QTIMER2_ENCODER2_CH2_C25, QTIMER2_ENCODER1_CH2_C4, QTIMER1_ENCODER1_CH2_C1, QTIMER1_ENCODER2_CH2_C24 } encoder_channel2_enum;
#endif
