#include "app_servo_sequence.h"

#include "config/configServo.h"
#include "config/pinMap.h"
#include "drv_servo.h"
#include "zf_driver_gpio.h"

volatile float g_servo_cmd_deg;

static float s_applied_deg;

#define SERVO_KEY_COUNT             (4U)
#define SERVO_KEY_STABLE_SAMPLES    (4U)   /* 4 × 5ms = 20ms 去抖 */

static const gpio_pin_enum s_key_pins[SERVO_KEY_COUNT] = {
    KEY_K1_PIN, KEY_K2_PIN, KEY_K3_PIN, KEY_K4_PIN
};
static const float s_key_deltas[SERVO_KEY_COUNT] = {
    SERVO_SEQ_COARSE_STEP_DEG, -SERVO_SEQ_COARSE_STEP_DEG,
    SERVO_SEQ_FINE_STEP_DEG, -SERVO_SEQ_FINE_STEP_DEG
};
static uint8_t s_key_raw[SERVO_KEY_COUNT];
static uint8_t s_key_count[SERVO_KEY_COUNT];
static uint8_t s_key_stable[SERVO_KEY_COUNT];

static void servo_keys_init(void)
{
    uint8_t i;

    for (i = 0U; i < SERVO_KEY_COUNT; ++i)
    {
        gpio_init(s_key_pins[i], GPI, GPIO_HIGH, GPI_PULL_UP);
        s_key_raw[i] = 1U;
        s_key_count[i] = 0U;
        s_key_stable[i] = 1U;   /* 上电按住须先松开 */
    }
}

static float servo_keys_delta(void)
{
    float delta = 0.0f;
    uint8_t i;

    for (i = 0U; i < SERVO_KEY_COUNT; ++i)
    {
        uint8_t raw = (uint8_t)(gpio_get_level(s_key_pins[i]) == GPIO_LOW);

        if (raw != s_key_raw[i])
        {
            s_key_raw[i] = raw;
            s_key_count[i] = 0U;
        }
        if (s_key_count[i] < SERVO_KEY_STABLE_SAMPLES)
        {
            ++s_key_count[i];
            if ((s_key_count[i] >= SERVO_KEY_STABLE_SAMPLES) && (raw != s_key_stable[i]))
            {
                s_key_stable[i] = raw;
                if (raw != 0U)
                {
                    delta += s_key_deltas[i];
                }
            }
        }
    }
    return delta;
}

static float clamp_angle(float deg)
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

void app_servo_sequence_init(void)
{
    servo_init(SERVO_SEQ_HOME_DEG);
    g_servo_cmd_deg = SERVO_SEQ_HOME_DEG;
    s_applied_deg = SERVO_SEQ_HOME_DEG;
    servo_keys_init();
}

void app_servo_sequence_task(uint32_t now_ms)
{
    float requested = g_servo_cmd_deg;
    float target = clamp_angle(requested + servo_keys_delta());

    (void)now_ms;
    if (target != requested)
    {
        g_servo_cmd_deg = target;
    }
    if (target != s_applied_deg)
    {
        servo_set_angle(target);
        s_applied_deg = target;
    }
}
