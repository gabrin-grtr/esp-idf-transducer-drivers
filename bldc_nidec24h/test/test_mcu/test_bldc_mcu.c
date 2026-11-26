/**
 * @file test_bldc_mcu.c
 * @brief ESP-IDF Unity-compliant test for Nidec 24H BLDC driver.
 */

#include "unity.h"
#include "bldc_nidec24h.h"

TEST_CASE("bldc_nidec24h initialization and telemetry", "[actuators][bldc]")
{
    bldc_nidec24h_handle_t dev = NULL;
    bldc_nidec24h_config_t config = {
        .pwm_gpio = 15,
        .brake_gpio = 16,
        .dir_gpio = 17,
        .encoder_gpio = 18,
        .enable_gpio = GPIO_NUM_NC,
        .use_enable_gpio = false,
        .enable_active_low = false,
        .pulses_per_rev = 100,
        .max_rpm = 3500.0f,
        .max_rpm_slew_rate = 5000.0f,
        .pwm_freq_hz = 20000
    };

    TEST_ASSERT_EQUAL(ESP_OK, bldc_nidec24h_init(&config, &dev));
    TEST_ASSERT_NOT_NULL(dev);

    bldc_telemetry_t telem;
    TEST_ASSERT_EQUAL(ESP_OK, bldc_nidec24h_get_telemetry(dev, &telem));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, telem.commanded_rpm);
    TEST_ASSERT_TRUE(telem.is_enabled);

    /* Software disable returns ESP_ERR_NOT_SUPPORTED in hardwired mode */
    TEST_ASSERT_EQUAL(ESP_ERR_NOT_SUPPORTED, bldc_nidec24h_set_enable(dev, false));
    TEST_ASSERT_EQUAL(ESP_OK, bldc_nidec24h_deinit(dev));
}

TEST_CASE("bldc_nidec24h initialization with enable pin", "[actuators][bldc]")
{
    bldc_nidec24h_handle_t dev = NULL;
    bldc_nidec24h_config_t config = {
        .pwm_gpio = 15,
        .brake_gpio = 16,
        .dir_gpio = 17,
        .encoder_gpio = 18,
        .enable_gpio = 19,
        .use_enable_gpio = true,
        .enable_active_low = false,
        .pulses_per_rev = 100,
        .max_rpm = 3500.0f,
        .max_rpm_slew_rate = 5000.0f,
        .pwm_freq_hz = 20000
    };

    TEST_ASSERT_EQUAL(ESP_OK, bldc_nidec24h_init(&config, &dev));
    TEST_ASSERT_NOT_NULL(dev);

    bldc_telemetry_t telem;
    TEST_ASSERT_EQUAL(ESP_OK, bldc_nidec24h_get_telemetry(dev, &telem));
    TEST_ASSERT_TRUE(telem.is_enabled);

    /* Disable */
    TEST_ASSERT_EQUAL(ESP_OK, bldc_nidec24h_set_enable(dev, false));
    TEST_ASSERT_EQUAL(ESP_OK, bldc_nidec24h_get_telemetry(dev, &telem));
    TEST_ASSERT_FALSE(telem.is_enabled);
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_STATE, bldc_nidec24h_set_speed(dev, 500.0f));

    /* Re-enable */
    TEST_ASSERT_EQUAL(ESP_OK, bldc_nidec24h_set_enable(dev, true));
    TEST_ASSERT_EQUAL(ESP_OK, bldc_nidec24h_set_speed(dev, 500.0f));

    /* Deinit */
    TEST_ASSERT_EQUAL(ESP_OK, bldc_nidec24h_deinit(dev));
}
