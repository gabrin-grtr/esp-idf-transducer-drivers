/**
 * @file test_servo_mcu.c
 * @brief ESP-IDF Unity-compliant test for precision servomotor driver.
 */

#include "unity.h"
#include "servo_motor.h"

TEST_CASE("servo_motor initialization and angle control", "[actuators][servo]")
{
    servo_motor_handle_t dev = NULL;
    servo_motor_config_t config = {
        .pwm_gpio = GPIO_NUM_4,
        .timer_num = LEDC_TIMER_2,
        .channel = LEDC_CHANNEL_3,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .min_angle_rad = -1.5707963f,
        .max_angle_rad = 1.5707963f,
        .min_pulse_width_us = 500,
        .max_pulse_width_us = 2500,
        .pwm_freq_hz = 50
    };

    TEST_ASSERT_EQUAL(ESP_OK, servo_motor_init(&config, &dev));

    TEST_ASSERT_EQUAL(ESP_OK, servo_motor_set_angle_deg(dev, 0.0f));

    servo_motor_telemetry_t telem;
    TEST_ASSERT_EQUAL(ESP_OK, servo_motor_get_telemetry(dev, &telem));
    TEST_ASSERT_EQUAL(1500, telem.active_pulse_width_us);
    TEST_ASSERT_FALSE(telem.was_clamped);

    TEST_ASSERT_EQUAL(ESP_OK, servo_motor_deinit(dev));
}
