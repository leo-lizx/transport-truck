#ifndef SERVO_TEST_STUB_PWM_H
#define SERVO_TEST_STUB_PWM_H

#include <stdint.h>

typedef uint32_t uint32;
typedef enum { PWM1_MODULE1_CHA_D14, PWM4_MODULE2_CHA_C30 } pwm_channel_enum;
#define PWM_DUTY_MAX (10000)

void pwm_init(pwm_channel_enum pin, uint32 freq, uint32 duty);
void pwm_set_duty(pwm_channel_enum pin, uint32 duty);

#endif
