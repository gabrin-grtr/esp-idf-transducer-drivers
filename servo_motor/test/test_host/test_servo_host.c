/**
 * @file test_servo_host.c
 * @brief Host unit tests for precision servomotor driver.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "servo_motor.h"
#include "../../src/servo_motor_priv.h"

static void test_angle_to_pulse_conversion(void)
{
    servo_motor_handle_t dev = NULL;
    servo_motor_config_t config = {
        .pwm_gpio = 4,
        .timer_num = LEDC_TIMER_0,
        .channel = LEDC_CHANNEL_0,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .min_angle_rad = -1.5707963f, /* -90 deg */
        .max_angle_rad = 1.5707963f,  /* +90 deg */
        .min_pulse_width_us = 500,
        .max_pulse_width_us = 2500,
        .pwm_freq_hz = 50
    };

    assert(servo_motor_init(&config, &dev) == ESP_OK);
    assert(dev != NULL);

    bool clamped = false;
    /* Center angle (0 rad): pulse width should be 1500 us */
    uint32_t pulse = servo_motor_angle_to_pulse_us(dev, 0.0f, &clamped);
    assert(clamped == false);
    assert(pulse == 1500);

    /* Min angle: 500 us */
    pulse = servo_motor_angle_to_pulse_us(dev, -1.5707963f, &clamped);
    assert(clamped == false);
    assert(pulse == 500);

    /* Max angle: 2500 us */
    pulse = servo_motor_angle_to_pulse_us(dev, 1.5707963f, &clamped);
    assert(clamped == false);
    assert(pulse == 2500);

    /* Clamping test: beyond max */
    pulse = servo_motor_angle_to_pulse_us(dev, 3.0f, &clamped);
    assert(clamped == true);
    assert(pulse == 2500);

    assert(servo_motor_deinit(dev) == ESP_OK);
    printf("[PASS] test_angle_to_pulse_conversion\n");
}

static void test_initialization_bounds(void)
{
    servo_motor_handle_t dev = NULL;
    servo_motor_config_t config = {
        .pwm_gpio = 4,
        .timer_num = LEDC_TIMER_0,
        .channel = LEDC_CHANNEL_0,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .min_angle_rad = 0.0f,
        .max_angle_rad = 3.14159f,
        .min_pulse_width_us = 1000,
        .max_pulse_width_us = 2000,
        .pwm_freq_hz = 50
    };

    assert(servo_motor_init(NULL, &dev) == ESP_ERR_INVALID_ARG);
    assert(servo_motor_init(&config, NULL) == ESP_ERR_INVALID_ARG);

    config.max_angle_rad = -1.0f; /* max < min */
    assert(servo_motor_init(&config, &dev) == ESP_ERR_INVALID_ARG);
    config.max_angle_rad = 3.14159f;

    config.max_pulse_width_us = 500; /* max < min */
    assert(servo_motor_init(&config, &dev) == ESP_ERR_INVALID_ARG);
    config.max_pulse_width_us = 2000;

    assert(servo_motor_init(&config, &dev) == ESP_OK);
    assert(servo_motor_deinit(dev) == ESP_OK);

    printf("[PASS] test_initialization_bounds\n");
}

static void test_multi_instance_resources(void)
{
    servo_motor_handle_t servo1 = NULL;
    servo_motor_handle_t servo2 = NULL;
    servo_motor_config_t cfg1 = {
        .pwm_gpio = 4,
        .timer_num = LEDC_TIMER_0,
        .channel = LEDC_CHANNEL_0,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .min_angle_rad = -1.57f,
        .max_angle_rad = 1.57f,
        .min_pulse_width_us = 500,
        .max_pulse_width_us = 2500,
        .pwm_freq_hz = 50
    };
    servo_motor_config_t cfg2 = {
        .pwm_gpio = 5,
        .timer_num = LEDC_TIMER_0, /* Share same 50 Hz timer */
        .channel = LEDC_CHANNEL_1, /* Distinct channel */
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .min_angle_rad = -1.57f,
        .max_angle_rad = 1.57f,
        .min_pulse_width_us = 500,
        .max_pulse_width_us = 2500,
        .pwm_freq_hz = 50
    };

    assert(servo_motor_init(&cfg1, &servo1) == ESP_OK);
    assert(servo_motor_init(&cfg2, &servo2) == ESP_OK);

    assert(servo1->channel == LEDC_CHANNEL_0);
    assert(servo2->channel == LEDC_CHANNEL_1);
    assert(servo1->timer_num == LEDC_TIMER_0);
    assert(servo2->timer_num == LEDC_TIMER_0);

    assert(servo_motor_deinit(servo1) == ESP_OK);
    assert(servo_motor_deinit(servo2) == ESP_OK);

    printf("[PASS] test_multi_instance_resources\n");
}

int main(void)
{
    printf("--- Running Host Tests for servo_motor ---\n");
    test_angle_to_pulse_conversion();
    test_initialization_bounds();
    test_multi_instance_resources();
    printf("--- All servo_motor host tests passed successfully! ---\n");
    return 0;
}
