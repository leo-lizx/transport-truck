#include <stdint.h>
#include <stdio.h>

#include "app_servo_sequence.h"
#include "drv_servo.h"
#include "zf_driver_gpio.h"

static uint8_t s_levels[C15 + 1];
static unsigned s_pullups;
static uint32_t s_now_ms;
static unsigned s_init_calls;
static unsigned s_set_calls;
static float s_last_angle;
static unsigned s_assertions;
static unsigned s_failures;
static unsigned s_cases;
static const char *s_case_name;

void gpio_init(gpio_pin_enum pin, gpio_dir_enum dir, uint8_t value, uint32_t pinconf)
{
    if ((dir == GPI) && (value == GPIO_HIGH) && (pinconf == GPI_PULL_UP))
    {
        s_pullups |= 1U << (pin - C12);
    }
}

uint8_t gpio_get_level(gpio_pin_enum pin)
{
    return s_levels[pin];
}

void servo_init(float home_deg)
{
    ++s_init_calls;
    s_last_angle = home_deg;
}

void servo_set_angle(float deg)
{
    ++s_set_calls;
    s_last_angle = deg;
}

static void expect_angle(float expected, int line)
{
    float diff = s_last_angle - expected;
    if (diff < 0.0f)
    {
        diff = -diff;
    }
    ++s_assertions;
    if ((diff > 0.001f) || (g_servo_cmd_deg != expected))
    {
        ++s_failures;
        printf("FAIL %s:%d angle=%.3f watch=%.3f expected=%.3f\n",
               s_case_name, line, (double)s_last_angle, (double)g_servo_cmd_deg, (double)expected);
    }
}

static void expect_count(unsigned actual, unsigned expected, int line)
{
    ++s_assertions;
    if (actual != expected)
    {
        ++s_failures;
        printf("FAIL %s:%d count=%u expected=%u\n",
               s_case_name, line, actual, expected);
    }
}

#define EXPECT_ANGLE(a)     expect_angle((a), __LINE__)
#define EXPECT_COUNT(a, e)  expect_count((a), (e), __LINE__)

static void ticks(unsigned count)
{
    while (count-- > 0U)
    {
        s_now_ms += 5U;
        app_servo_sequence_task(s_now_ms);
    }
}

static void start(void)
{
    s_pullups = 0U;
    s_init_calls = 0U;
    s_set_calls = 0U;
    s_now_ms = 0U;
    s_levels[C12] = s_levels[C13] = s_levels[C14] = s_levels[C15] = GPIO_HIGH;
    app_servo_sequence_init();
    ticks(4U);  /* 上电先确认各键已松开。 */
}

static void press(gpio_pin_enum pin)
{
    s_levels[pin] = GPIO_LOW;
    ticks(4U);
    s_levels[pin] = GPIO_HIGH;
    ticks(4U);
}

static void test_boot_holds_home(void)
{
    start();
    EXPECT_COUNT(s_pullups, 0x0FU);
    EXPECT_COUNT(s_init_calls, 1U);
    EXPECT_ANGLE(90.0f);
    ticks(1200U);  /* 覆盖原先的 1.5 / 3 / 4.5 s 扫动时刻。 */
    EXPECT_COUNT(s_set_calls, 0U);
    EXPECT_ANGLE(90.0f);
}

static void test_coarse_and_fine_keys(void)
{
    start();
    press(C15);
    EXPECT_ANGLE(100.0f);
    press(C14);
    EXPECT_ANGLE(90.0f);
    press(C13);
    EXPECT_ANGLE(90.5f);
    press(C12);
    EXPECT_ANGLE(90.0f);
    EXPECT_COUNT(s_set_calls, 4U);
}

static void test_bounce_hold_and_release(void)
{
    start();
    s_levels[C13] = GPIO_LOW;
    ticks(3U);
    s_levels[C13] = GPIO_HIGH;
    ticks(1U);
    s_levels[C13] = GPIO_LOW;
    ticks(3U);
    EXPECT_COUNT(s_set_calls, 0U);
    ticks(1U);
    EXPECT_ANGLE(90.5f);
    ticks(1000U);
    s_levels[C13] = GPIO_HIGH;
    ticks(3U);
    press(C13);  /* 未稳定松开，不计第二次。 */
    EXPECT_COUNT(s_set_calls, 1U);
    press(C13);
    EXPECT_ANGLE(91.0f);
    EXPECT_COUNT(s_set_calls, 2U);
}

static void test_restart_with_key_held(void)
{
    start();
    press(C14);
    s_levels[C12] = GPIO_LOW;
    app_servo_sequence_init();
    ticks(20U);
    EXPECT_ANGLE(90.0f);
    EXPECT_COUNT(s_set_calls, 1U);
    s_levels[C12] = GPIO_HIGH;
    ticks(4U);
    press(C12);
    EXPECT_ANGLE(89.5f);
}

static void test_live_watch_and_keys(void)
{
    start();
    g_servo_cmd_deg = 25.5f;
    ticks(1U);
    EXPECT_ANGLE(25.5f);
    press(C13);
    EXPECT_ANGLE(26.0f);
    g_servo_cmd_deg = 144.5f;
    ticks(1000U);
    EXPECT_ANGLE(144.5f);
    EXPECT_COUNT(s_set_calls, 3U);
}

static void test_limits_and_writeback(void)
{
    start();
    g_servo_cmd_deg = 179.75f;
    ticks(1U);
    press(C13);
    EXPECT_ANGLE(180.0f);
    press(C15);
    g_servo_cmd_deg = 190.0f;
    ticks(1U);
    EXPECT_ANGLE(180.0f);
    EXPECT_COUNT(s_set_calls, 2U);
    g_servo_cmd_deg = 0.25f;
    ticks(1U);
    press(C12);
    EXPECT_ANGLE(0.0f);
    press(C14);
    g_servo_cmd_deg = -1.0f;
    ticks(1U);
    EXPECT_ANGLE(0.0f);
    EXPECT_COUNT(s_set_calls, 4U);
}

static void run_case(const char *name, void (*test)(void))
{
    unsigned failures_before = s_failures;
    s_case_name = name;
    ++s_cases;
    test();
    printf("%s %s\n", (s_failures == failures_before) ? "PASS" : "FAIL", name);
}

#define RUN_CASE(test) run_case(#test, test)

int main(void)
{
    RUN_CASE(test_boot_holds_home);
    RUN_CASE(test_coarse_and_fine_keys);
    RUN_CASE(test_bounce_hold_and_release);
    RUN_CASE(test_restart_with_key_held);
    RUN_CASE(test_live_watch_and_keys);
    RUN_CASE(test_limits_and_writeback);
    printf("RESULT %u cases, %u assertions, %u failures\n",
           s_cases, s_assertions, s_failures);
    return (s_failures == 0U) ? 0 : 1;
}
