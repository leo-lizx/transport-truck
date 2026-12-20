#include "app_servo_test.h"

#include "config/configServo.h"
#include "config/pinMap.h"
#include "drv_servo.h"
#include "zf_driver_gpio.h"

#define KEY_SAMPLE_MS       (5U)
#define KEY_DEBOUNCE_MS     (20U)

typedef struct
{
    uint32_t candidate_since_ms;
    uint8_t candidate_pressed;
    uint8_t stable_pressed;
} servo_key_t;

static float s_angle;
static float s_target;
static uint32_t s_last_step_ms;
static uint32_t s_last_sample_ms;
static servo_key_t s_toggle_key;
static servo_key_t s_center_key;

void app_servo_test_init(void)
{
    /* 上电按住的键须先稳定松开，避免误触发抽销或回中。 */
    const servo_key_t held = {0U, 1U, 1U};

    gpio_init(KEY_K1_PIN, GPI, GPIO_HIGH, GPI_PULL_UP);
    gpio_init(KEY_K4_PIN, GPI, GPIO_HIGH, GPI_PULL_UP);
    unload_servo_init();
    s_angle = UNLOAD_SERVO_LOCK_DEG;
    s_target = s_angle;
    s_last_step_ms = 0U;
    s_last_sample_ms = 0U;
    s_toggle_key = held;
    s_center_key = held;
}

static uint8_t key_pressed_edge(servo_key_t *key, gpio_pin_enum pin, uint32_t now_ms)
{
    uint8_t pressed = (uint8_t)(gpio_get_level(pin) == GPIO_LOW);

    /* 漏采、重复调用和电平变化都重新计时，长按只产生一个按下沿。 */
    if ((pressed != key->candidate_pressed) ||
        ((uint32_t)(now_ms - s_last_sample_ms) != KEY_SAMPLE_MS))
    {
        key->candidate_pressed = pressed;
        key->candidate_since_ms = now_ms;
    }
    if ((pressed == key->stable_pressed) ||
        ((uint32_t)(now_ms - key->candidate_since_ms) < KEY_DEBOUNCE_MS))
    {
        return 0U;
    }
    key->stable_pressed = pressed;
    return pressed;
}

static void step_pins(uint32_t now_ms)
{
    float step_deg;

    /* 中途再按可反向。合并节拍最多走一步，到达目标后由硬件保持 PWM。 */
    if ((uint32_t)(now_ms - s_last_step_ms) < UNLOAD_SERVO_STEP_MS)
    {
        return;
    }
    /* 仅抽销快动，回中和插销都用慢速。 */
    step_deg = (s_target == UNLOAD_SERVO_OPEN_DEG) ?
               UNLOAD_SERVO_OPEN_STEP_DEG : UNLOAD_SERVO_LOCK_STEP_DEG;
    if (s_angle < s_target)
    {
        s_angle += step_deg;
        if (s_angle > s_target)
        {
            s_angle = s_target;
        }
    }
    else if (s_angle > s_target)
    {
        s_angle -= step_deg;
        if (s_angle < s_target)
        {
            s_angle = s_target;
        }
    }
    else
    {
        return;
    }
    s_last_step_ms = now_ms;
    unload_servo_set_angle(s_angle);
}

uint8_t app_servo_test_open_step(uint32_t now_ms)
{
    s_target = UNLOAD_SERVO_OPEN_DEG;
    step_pins(now_ms);
    return (uint8_t)(s_angle == s_target);
}

void app_servo_test_task(uint32_t now_ms)
{
    uint8_t center = key_pressed_edge(&s_center_key, KEY_K4_PIN, now_ms);
    uint8_t toggle = key_pressed_edge(&s_toggle_key, KEY_K1_PIN, now_ms);

    s_last_sample_ms = now_ms;
    /* 安装舵盘时回中优先。两键都采样，避免松开 C12 后补发开合动作。 */
    if (center != 0U)
    {
        s_target = UNLOAD_SERVO_CENTER_DEG;
    }
    else if ((toggle != 0U) && (s_center_key.stable_pressed == 0U) &&
             (s_center_key.candidate_pressed == 0U))
    {
        s_target = (s_target == UNLOAD_SERVO_LOCK_DEG) ?
                   UNLOAD_SERVO_OPEN_DEG : UNLOAD_SERVO_LOCK_DEG;
    }
    step_pins(now_ms);
}
