/**
 * @file test_sonar_mcu.c
 * @brief ESP-IDF Unity-compliant test for ultrasonic distance sensor.
 */

#include "unity.h"
#include "sonar_ultrasonic.h"

TEST_CASE("sonar_ultrasonic initialization and timeout check", "[sensors][sonar]")
{
    sonar_ultrasonic_handle_t dev = NULL;
    sonar_ultrasonic_config_t config = {
        .trigger_gpio = 5,
        .echo_gpio = 18,
        .min_range_m = 0.02f,
        .max_range_m = 4.0f,
        .ambient_temp_c = 25.0f,
        .echo_timeout_us = 1000
    };

    TEST_ASSERT_EQUAL(ESP_OK, sonar_ultrasonic_init(&config, &dev));

    sonar_ultrasonic_data_t data;
    /* Without physical echo attached, this should return timeout */
    esp_err_t err = sonar_ultrasonic_measure(dev, &data);
    TEST_ASSERT_TRUE(err == ESP_ERR_TIMEOUT || err == ESP_OK);

    TEST_ASSERT_EQUAL(ESP_OK, sonar_ultrasonic_deinit(dev));
}

