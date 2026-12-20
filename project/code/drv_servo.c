/*
 * FeETech FS5323M 数字舵机 PWM 输出：P16 / C30，PWM4 子模块 2 A。
 * 脉宽采用官方例程公式：0.5ms→0°、1.5ms→90°、2.5ms→180°，
 * 与舵机 500–2500µs 的额定量程一致。
 * 卸仓 BDS300 使用独立通道及频率，角度映射仅用作台架标定起点。
 */
#include "drv_servo.h"

#include "config/configServo.h"
#include "config/pinMap.h"
#include "zf_driver_pwm.h"

#if (SERVO_PWM_FREQ_HZ < 50U) || (SERVO_PWM_FREQ_HZ > 300U)
#error "SERVO_PWM_FREQ_HZ must stay in 50..300 Hz"
#endif

static float servo_clamp_deg(float deg)
{
    if (deg < 0.0f)
    {
        return 0.0f;
    }
    if (deg > SERVO_ANGLE_RANGE_DEG)
    {
        return SERVO_ANGLE_RANGE_DEG;
    }
    return deg;
}

/* 官方例程公式；PWM_DUTY_MAX 对应一个完整周期。 */
static float servo_duty_from_angle(float deg, uint32 freq_hz)
{
    return (float)PWM_DUTY_MAX / (1000.0f / (float)freq_hz) *
           (0.5f + deg / 90.0f);
}

void servo_set_angle(float deg)
{
    deg = servo_clamp_deg(deg);
    pwm_set_duty(SERVO_TEST_PWM_CHANNEL, (uint32)servo_duty_from_angle(deg, SERVO_PWM_FREQ_HZ));
}

void servo_init(float home_deg)
{
    pwm_init(SERVO_TEST_PWM_CHANNEL, SERVO_PWM_FREQ_HZ, 0U);
    servo_set_angle(home_deg);
}

static uint32 unload_servo_duty(float deg)
{
    /* 试调限在 1～2 ms，避免误用转台的 0～180° 全量程。 */
    if (deg < 45.0f)
    {
        deg = 45.0f;
    }
    else if (deg > 135.0f)
    {
        deg = 135.0f;
    }
    return (uint32)(servo_duty_from_angle(deg, UNLOAD_SERVO_PWM_HZ) + 0.5f);
}

void unload_servo_init(void)
{
    pwm_init(UNLOAD_SERVO_PWM_CHANNEL, UNLOAD_SERVO_PWM_HZ,
             unload_servo_duty(UNLOAD_SERVO_LOCK_DEG));
}

void unload_servo_set_angle(float deg)
{
    pwm_set_duty(UNLOAD_SERVO_PWM_CHANNEL, unload_servo_duty(deg));
}
