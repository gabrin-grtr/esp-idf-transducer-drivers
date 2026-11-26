/**
 * @file test_hbridge_mcu.c
 * @brief ESP-IDF Unity-compliant test for Generic H-Bridge motor driver.
 */

#include "unity.h"
#include "motor_hbridge.h"

TEST_CASE("motor_hbridge initialization and telemetry", "[actuators][hbridge]")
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

    TEST_ASSERT_EQUAL(ESP_OK, motor_hbridge_init(&config, &dev));

    motor_hbridge_telemetry_t telem;
    TEST_ASSERT_EQUAL(ESP_OK, motor_hbridge_get_telemetry(dev, &telem));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, telem.commanded_duty);

    TEST_ASSERT_EQUAL(ESP_OK, motor_hbridge_deinit(dev));
}

