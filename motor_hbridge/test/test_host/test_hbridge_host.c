/**
 * @file test_hbridge_host.c
 * @brief Host unit tests for Generic H-Bridge DC motor driver.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "motor_hbridge.h"

static void test_deadband_and_slew(void)
{
    const float deadband = 0.1f;
    const float max_slew = 4.0f; /* 4.0 /s */
    const float dt = 0.05f;      /* 50 ms -> max delta = 0.20 */
    bool limited = false;

    /* Jump to full forward: target effort = 1.0 -> target duty = 0.1 + 1.0*(1 - 0.1) = 1.0 */
    float duty = motor_hbridge_compute_duty(1.0f, 0.0f, deadband, max_slew, dt, &limited);
    assert(limited == true);
    assert(fabsf(duty - 0.20f) < 1e-4f);

    /* Zero effort: duty must drop to 0 */
    duty = motor_hbridge_compute_duty(0.0f, 0.05f, deadband, max_slew, dt, &limited);
    assert(fabsf(duty - 0.0f) < 1e-4f);

    /* Small non-zero effort (0.1): target duty = 0.1 + 0.1 * 0.9 = 0.19 */
    duty = motor_hbridge_compute_duty(0.1f, 0.0f, deadband, max_slew, 0.1f, &limited);
    assert(fabsf(duty - 0.19f) < 1e-4f);

    printf("[PASS] test_deadband_and_slew\n");
}

static void test_initialization_bounds(void)
{
    motor_hbridge_handle_t dev = NULL;
    motor_hbridge_config_t config = {
        .in1_gpio = 12,
        .in2_gpio = 13,
        .timer_num = LEDC_TIMER_1,
        .in1_channel = LEDC_CHANNEL_1,
        .in2_channel = LEDC_CHANNEL_2,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .deadband = 0.1f,
        .max_duty_slew_rate = 4.0f,
        .pwm_freq_hz = 20000
    };

    assert(motor_hbridge_init(NULL, &dev) == ESP_ERR_INVALID_ARG);
    assert(motor_hbridge_init(&config, NULL) == ESP_ERR_INVALID_ARG);

    config.deadband = 0.6f; /* >= 0.5 is invalid */
    assert(motor_hbridge_init(&config, &dev) == ESP_ERR_INVALID_ARG);
    config.deadband = 0.1f;

    config.max_duty_slew_rate = 0.0f;
    assert(motor_hbridge_init(&config, &dev) == ESP_ERR_INVALID_ARG);
    config.max_duty_slew_rate = 4.0f;

    assert(motor_hbridge_init(&config, &dev) == ESP_OK);
    assert(dev != NULL);
    assert(motor_hbridge_set_effort(dev, 0.5f) == ESP_OK);
    assert(motor_hbridge_brake(dev) == ESP_OK);
    assert(motor_hbridge_coast(dev) == ESP_OK);
    assert(motor_hbridge_deinit(dev) == ESP_OK);

    printf("[PASS] test_initialization_bounds\n");
}

int main(void)
{
    printf("--- Running Host Tests for motor_hbridge ---\n");
    test_deadband_and_slew();
    test_initialization_bounds();
    printf("--- All motor_hbridge host tests passed successfully! ---\n");
    return 0;
}
