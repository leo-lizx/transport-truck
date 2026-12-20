#include <stdint.h>
#include <stdio.h>

#include "app_servo_test.h"
#include "drv_servo.h"
#include "zf_driver_gpio.h"
#include "zf_driver_pwm.h"

/* 50 Hz、PWM_DUTY_MAX 10000，每格 2 µs。实车抽销每步下降最多 34 格，插销上升最多 6 格。 */
enum { OPEN = 556, CENTER = 750, LOCK = 944 };
static unsigned s_checks;
static unsigned s_failures;
static unsigned s_writes;
static unsigned s_init_count;
static unsigned s_key_count;
static unsigned s_center_key_count;
static uint8_t s_level;
static uint8_t s_center_level;
static uint32_t s_duty;
static uint32_t s_time;
static uint32_t s_previous_write;

#define CHECK(expr) do { ++s_checks; if (!(expr)) { ++s_failures; \
    printf("FAIL line %d: %s\n", __LINE__, #expr); } } while (0)

void gpio_init(gpio_pin_enum pin, gpio_dir_enum dir, uint8_t value, uint32_t pinconf)
{
    CHECK((pin == C15 || pin == C12) && dir == GPI && value == GPIO_HIGH && pinconf == GPI_PULL_UP);
    if (pin == C12)
    {
        ++s_center_key_count;
    }
    else
    {
        ++s_key_count;
    }
}

uint8_t gpio_get_level(gpio_pin_enum pin)
{
    CHECK(pin == C15 || pin == C12);
    return (pin == C12) ? s_center_level : s_level;
}

void pwm_init(pwm_channel_enum pin, uint32 freq, uint32 duty)
{
    CHECK(pin == PWM1_MODULE1_CHA_D14 && freq == 50U && duty == LOCK);
    ++s_init_count;
    s_duty = duty;
}

void pwm_set_duty(pwm_channel_enum pin, uint32 duty)
{
    CHECK(pin == PWM1_MODULE1_CHA_D14);
    CHECK(duty >= OPEN && duty <= LOCK);
    CHECK(duty != s_duty && duty <= s_duty + 6U && s_duty <= duty + 34U);
    CHECK(s_writes == 0U || (uint32_t)(s_time - s_previous_write) >= 20U);
    s_previous_write = s_time;
    ++s_writes;
    s_duty = duty;
}

static void start(uint32_t ms)
{
    s_time = ms;
    s_init_count = s_key_count = s_center_key_count = s_writes = 0U;
    s_center_level = GPIO_HIGH;
    app_servo_test_init();
    CHECK(s_init_count == 1U && s_key_count == 1U && s_writes == 0U);
    CHECK(s_center_key_count == 1U);
    CHECK(s_duty == LOCK);
}

static void ticks(uint8_t level, unsigned count)
{
    s_level = level;
    while (count-- > 0U)
    {
        s_time += 5U;
        app_servo_test_task(s_time);
    }
}

static void test_toggle_and_hold(void)
{
    start(0U);
    ticks(GPIO_HIGH, 400U);
    CHECK(s_writes == 0U);
    ticks(GPIO_LOW, 4U);
    CHECK(s_writes == 0U);
    ticks(GPIO_LOW, 1U);
    /* 首次按键快速抽销，全程 12 步。 */
    CHECK(s_writes == 1U && s_duty == 910U);
    ticks(GPIO_LOW, 3U);
    CHECK(s_writes == 1U);
    ticks(GPIO_LOW, 1U);
    CHECK(s_writes == 2U);
    ticks(GPIO_LOW, 39U);
    CHECK(s_duty > OPEN && s_writes == 11U);
    ticks(GPIO_LOW, 1U);
    CHECK(s_duty == OPEN && s_writes == 12U);
    ticks(GPIO_LOW, 500U);
    CHECK(s_duty == OPEN && s_writes == 12U);
    ticks(GPIO_HIGH, 4U);
    ticks(GPIO_LOW, 10U);
    CHECK(s_duty == OPEN && s_writes == 12U);
    /* 第二次按键慢速插销，保持锁仓直到再次按键。 */
    ticks(GPIO_HIGH, 5U);
    ticks(GPIO_LOW, 5U);
    CHECK(s_duty == 562U && s_writes == 13U);
    ticks(GPIO_LOW, 275U);
    CHECK(s_duty < LOCK && s_writes == 81U);
    ticks(GPIO_LOW, 1U);
    CHECK(s_duty == LOCK && s_writes == 82U);
    ticks(GPIO_LOW, 400U);
    CHECK(s_duty == LOCK && s_writes == 82U);
    ticks(GPIO_HIGH, 400U);
    CHECK(s_duty == LOCK && s_writes == 82U);
}

static void test_restart_from_open(void)
{
    start(0U);
    ticks(GPIO_HIGH, 5U);
    ticks(GPIO_LOW, 5U);
    ticks(GPIO_HIGH, 60U);
    CHECK(s_duty == OPEN && s_writes == 12U);
    /* 开仓时复位，首个 PWM 指令直接锁仓。按住 C15 不应重新开仓。 */
    start(0U);
    ticks(GPIO_LOW, 400U);
    CHECK(s_writes == 0U && s_duty == LOCK);
    ticks(GPIO_HIGH, 5U);
    ticks(GPIO_LOW, 5U);
    CHECK(s_writes == 1U && s_duty == 910U);
    start(0U);
    ticks(GPIO_HIGH, 400U);
    CHECK(s_writes == 0U && s_duty == LOCK);
}

static void test_boot_and_debounce(void)
{
    start(0U);
    ticks(GPIO_LOW, 200U);
    ticks(GPIO_HIGH, 4U);
    ticks(GPIO_LOW, 10U);
    CHECK(s_writes == 0U);
    ticks(GPIO_HIGH, 5U);
    ticks(GPIO_LOW, 3U);
    ticks(GPIO_HIGH, 1U);
    ticks(GPIO_LOW, 4U);
    s_time += 35U;
    ticks(GPIO_LOW, 4U);
    app_servo_test_task(s_time);
    ticks(GPIO_LOW, 3U);
    CHECK(s_writes == 0U);
    ticks(GPIO_LOW, 1U);
    CHECK(s_duty == 910U);
    s_time += 500U;
    ticks(GPIO_LOW, 1U);
    CHECK(s_writes == 2U);
    /* 行程中再次按下，从当前指令反向，不能瞬跳。 */
    ticks(GPIO_HIGH, 5U);
    ticks(GPIO_LOW, 5U);
    ticks(GPIO_HIGH, 300U);
    CHECK(s_duty == LOCK);
    start(0U);
    ticks(GPIO_LOW, 5U);
    CHECK(s_writes == 0U && s_duty == LOCK);
}

static void test_center_and_hold(void)
{
    start(0U);
    s_center_level = GPIO_LOW;
    ticks(GPIO_HIGH, 200U);
    CHECK(s_writes == 0U && s_duty == LOCK);
    s_center_level = GPIO_HIGH;
    ticks(GPIO_HIGH, 5U);
    s_center_level = GPIO_LOW;
    ticks(GPIO_HIGH, 4U);
    CHECK(s_writes == 0U);
    ticks(GPIO_HIGH, 1U);
    CHECK(s_writes == 1U && s_duty == 938U);
    /* 点按后松开，仍按 1°/20 ms 走完 35 步，保持 1500 µs。 */
    s_center_level = GPIO_HIGH;
    ticks(GPIO_HIGH, 135U);
    CHECK(s_writes == 34U && s_duty > CENTER);
    ticks(GPIO_HIGH, 1U);
    ticks(GPIO_HIGH, 400U);
    CHECK(s_writes == 35U && s_duty == CENTER);
    ticks(GPIO_LOW, 5U);
    CHECK(s_writes == 36U && s_duty == 756U);
    ticks(GPIO_HIGH, 160U);
    CHECK(s_writes == 70U && s_duty == LOCK);
    ticks(GPIO_LOW, 60U);
    CHECK(s_writes == 82U && s_duty == OPEN);
    s_center_level = GPIO_LOW;
    ticks(GPIO_HIGH, 5U);
    CHECK(s_writes == 83U && s_duty == 562U);
    ticks(GPIO_HIGH, 400U);
    CHECK(s_writes == 117U && s_duty == CENTER);
    start(0U);
    CHECK(s_duty == LOCK);
}

static void test_center_priority(void)
{
    start(0U);
    ticks(GPIO_HIGH, 5U);
    s_center_level = GPIO_LOW;
    ticks(GPIO_LOW, 180U);
    CHECK(s_duty == CENTER && s_writes == 35U);
    /* 按住 C12 期间的 C15 不生效，松开 C12 也不补发。 */
    ticks(GPIO_HIGH, 5U);
    ticks(GPIO_LOW, 5U);
    s_center_level = GPIO_HIGH;
    ticks(GPIO_LOW, 160U);
    CHECK(s_duty == CENTER && s_writes == 35U);
    /* 正在抽销时可切换到中位。 */
    start(0U);
    ticks(GPIO_HIGH, 5U);
    ticks(GPIO_LOW, 9U);
    CHECK(s_writes == 2U && s_duty > CENTER);
    s_center_level = GPIO_LOW;
    ticks(GPIO_LOW, 180U);
    CHECK(s_duty == CENTER);
}

static void test_timer_wrap(void)
{
    start(UINT32_MAX - 35U);
    ticks(GPIO_HIGH, 5U);
    ticks(GPIO_LOW, 150U);
    CHECK(s_writes == 12U && s_duty == OPEN);
    start(UINT32_MAX - 65U);
    ticks(GPIO_HIGH, 5U);
    ticks(GPIO_LOW, 150U);
    CHECK(s_writes == 12U && s_duty == OPEN);
}

int main(void)
{
    test_toggle_and_hold();
    test_restart_from_open();
    test_boot_and_debounce();
    test_center_and_hold();
    test_center_priority();
    test_timer_wrap();
    printf("RESULT 6 cases, %u assertions, %u failures\n", s_checks, s_failures);
    return (s_failures == 0U) ? 0 : 1;
}
