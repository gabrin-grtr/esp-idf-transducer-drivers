/**
 * @file test_bldc_host.c
 * @brief Host unit tests for Nidec 24H BLDC driver and slew limiter.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "bldc_nidec24h.h"
#include "../../src/bldc_nidec24h_priv.h"

static void test_slew_limiter(void)
{
    const float max_slew = 5000.0f; /* 5000 RPM/s */
    const float dt = 0.05f;         /* 50 ms -> max step = 250 RPM */
    bool limited = false;

    /* Sudden jump from 0 to 2000 RPM */
    float rpm = bldc_nidec24h_slew_limit(2000.0f, 0.0f, max_slew, dt, &limited);
    assert(limited == true);
    assert(fabsf(rpm - 250.0f) < 1e-4f);

    /* Step within limit: jump from 0 to 100 RPM */
    rpm = bldc_nidec24h_slew_limit(100.0f, 0.0f, max_slew, dt, &limited);
    assert(limited == false);
    assert(fabsf(rpm - 100.0f) < 1e-4f);

    /* Deceleration slew limit */
    rpm = bldc_nidec24h_slew_limit(0.0f, 2000.0f, max_slew, dt, &limited);
    assert(limited == true);
    assert(fabsf(rpm - 1750.0f) < 1e-4f);

    printf("[PASS] test_slew_limiter\n");
}

static void test_initialization_bounds(void)
{
    bldc_nidec24h_handle_t dev = NULL;
    bldc_nidec24h_config_t config = {
        .pwm_gpio = 15,
        .brake_gpio = 16,
        .dir_gpio = 17,
        .encoder_gpio = 18,
        .pulses_per_rev = 100,
        .max_rpm = 3500.0f,
        .max_rpm_slew_rate = 5000.0f,
        .pwm_freq_hz = 20000
    };

    assert(bldc_nidec24h_init(NULL, &dev) == ESP_ERR_INVALID_ARG);
    assert(bldc_nidec24h_init(&config, NULL) == ESP_ERR_INVALID_ARG);

    config.max_rpm = 0.0f;
    assert(bldc_nidec24h_init(&config, &dev) == ESP_ERR_INVALID_ARG);
    config.max_rpm = 3500.0f;

    config.pulses_per_rev = 0;
    assert(bldc_nidec24h_init(&config, &dev) == ESP_ERR_INVALID_ARG);
    config.pulses_per_rev = 100;

    assert(bldc_nidec24h_init(&config, &dev) == ESP_OK);
    assert(dev != NULL);
    assert(bldc_nidec24h_deinit(dev) == ESP_OK);

    printf("[PASS] test_initialization_bounds\n");
}

static void test_enable_unassigned_assumes_electronics(void)
{
    bldc_nidec24h_handle_t dev = NULL;
    /* User does not declare enable_gpio (defaults to 0 / undeclared in C struct) */
    bldc_nidec24h_config_t config = {
        .pwm_gpio = 15,
        .brake_gpio = 16,
        .dir_gpio = 17,
        .encoder_gpio = 18,
        .pulses_per_rev = 100,
        .max_rpm = 3500.0f,
        .max_rpm_slew_rate = 5000.0f,
        .pwm_freq_hz = 20000
    };

    assert(bldc_nidec24h_init(&config, &dev) == ESP_OK);
    assert(dev->has_enable_gpio == false);
    assert(dev->enable_gpio == GPIO_NUM_NC);
    assert(dev->telemetry.is_enabled == true);

    /* Setting speed succeeds indistinctly because external electronics are assumed */
    assert(bldc_nidec24h_set_speed(dev, 1000.0f) == ESP_OK);

    /* Enabling succeeds (already enabled in hardware) */
    assert(bldc_nidec24h_set_enable(dev, true) == ESP_OK);

    /* Disabling returns ESP_ERR_NOT_SUPPORTED because software cannot disable hardwired electronics */
    assert(bldc_nidec24h_set_enable(dev, false) == ESP_ERR_NOT_SUPPORTED);

    assert(bldc_nidec24h_deinit(dev) == ESP_OK);

    printf("[PASS] test_enable_unassigned_assumes_electronics\n");
}

static void test_enable_pin_control(void)
{
    bldc_nidec24h_handle_t dev = NULL;
    bldc_nidec24h_config_t config = {
        .pwm_gpio = 15,
        .brake_gpio = 16,
        .dir_gpio = 17,
        .encoder_gpio = 18,
        .enable_gpio = 21, /* Dedicated enable pin */
        .pulses_per_rev = 100,
        .max_rpm = 3500.0f,
        .max_rpm_slew_rate = 5000.0f,
        .pwm_freq_hz = 20000
    };

    assert(bldc_nidec24h_init(&config, &dev) == ESP_OK);
    assert(dev->has_enable_gpio == true);
    assert(dev->enable_gpio == 21);
    assert(dev->telemetry.is_enabled == true);

    /* Speed command works when enabled */
    assert(bldc_nidec24h_set_speed(dev, 1000.0f) == ESP_OK);

    /* Disable motor via software */
    assert(bldc_nidec24h_set_enable(dev, false) == ESP_OK);
    assert(dev->telemetry.is_enabled == false);

    /* Setting speed while disabled must fail */
    assert(bldc_nidec24h_set_speed(dev, 1200.0f) == ESP_ERR_INVALID_STATE);

    /* Re-enable and verify operation resumes */
    assert(bldc_nidec24h_set_enable(dev, true) == ESP_OK);
    assert(dev->telemetry.is_enabled == true);
    assert(bldc_nidec24h_set_speed(dev, 1200.0f) == ESP_OK);

    /* Test clean deinitialization */
    assert(bldc_nidec24h_deinit(dev) == ESP_OK);

    printf("[PASS] test_enable_pin_control\n");
}

static void test_controlled_stop_and_boost(void)
{
    bldc_nidec24h_handle_t dev = NULL;
    bldc_nidec24h_config_t config = {
        .pwm_gpio = 15,
        .brake_gpio = 16,
        .dir_gpio = 17,
        .encoder_gpio = 18,
        .pulses_per_rev = 100,
        .max_rpm = 3500.0f,
        .max_rpm_slew_rate = 5000.0f,
        .pwm_freq_hz = 20000
    };

    assert(bldc_nidec24h_init(&config, &dev) == ESP_OK);
    assert(bldc_nidec24h_set_speed(dev, 1500.0f) == ESP_OK);

    /* Test Breakout Boost */
    assert(bldc_nidec24h_breakout_boost(NULL, 100.0f) == ESP_ERR_INVALID_ARG);
    assert(bldc_nidec24h_breakout_boost(dev, -10.0f) == ESP_ERR_INVALID_ARG);
    assert(bldc_nidec24h_breakout_boost(dev, 200.0f) == ESP_OK);

    /* Set current speed high so a single step doesn't stop immediately */
    dev->current_rpm_cmd = 1000.0f;

    /* Test Controlled Stop */
    bool stopped = false;
    assert(bldc_nidec24h_controlled_stop(dev, 50.0f, &stopped) == ESP_OK);
    /* In host simulation dt is 0.01s so slew limit brings 1000 down to 950, not stopped yet */
    assert(stopped == false);

    /* Now set speed very low (< 50 RPM) and test controlled stop triggering brake */
    dev->current_rpm_cmd = 30.0f;
    assert(bldc_nidec24h_controlled_stop(dev, 50.0f, &stopped) == ESP_OK);
    assert(stopped == true);
    assert(dev->telemetry.is_braking == true);

    assert(bldc_nidec24h_deinit(dev) == ESP_OK);
    printf("[PASS] test_controlled_stop_and_boost\n");
}

static void test_fm_modulation_and_si_units(void)
{
    bldc_nidec24h_handle_t dev = NULL;
    bldc_nidec24h_config_t config = {
        .fm_gpio = 15,
        .brake_gpio = 16,
        .dir_gpio = 17,
        .encoder_gpio = 18,
        .pulses_per_rev = 100,
        .max_rpm = 3000.0f,
        .max_rpm_slew_rate = 500000.0f, /* Large slew rate for immediate step response in unit test */
        .min_startup_rpm = 120.0f,
        .fm_hz_per_rpm = 1000.0f / 150.0f
    };

    assert(bldc_nidec24h_init(&config, &dev) == ESP_OK);

    /* Below deadband (50 RPM < 120 RPM) -> active FM frequency must be 0 Hz (coasting) */
    assert(bldc_nidec24h_set_speed_rpm(dev, 50.0f) == ESP_OK);
    bldc_telemetry_t telem;
    assert(bldc_nidec24h_get_telemetry(dev, &telem) == ESP_OK);
    assert(telem.active_fm_freq_hz == 0);
    assert(telem.is_braking == false); /* Not braking! Coasting */

    /* Above deadband: 1500 RPM -> f = 1500 * (1000 / 150) = 10000 Hz */
    assert(bldc_nidec24h_set_speed_rpm(dev, 1500.0f) == ESP_OK);
    assert(bldc_nidec24h_get_telemetry(dev, &telem) == ESP_OK);
    assert(telem.active_fm_freq_hz == 10000);

    /* Test SI units: 10 rad/s -> ~95.49 RPM (< 120 RPM deadband) */
    assert(bldc_nidec24h_set_speed_rad_s(dev, 10.0f) == ESP_OK);
    assert(bldc_nidec24h_get_telemetry(dev, &telem) == ESP_OK);
    assert(telem.active_fm_freq_hz == 0);

    /* 20 rad/s -> ~190.98 RPM -> f ~ 1273 Hz */
    assert(bldc_nidec24h_set_speed_rad_s(dev, 20.0f) == ESP_OK);
    assert(bldc_nidec24h_get_telemetry(dev, &telem) == ESP_OK);
    assert(telem.active_fm_freq_hz >= 1250 && telem.active_fm_freq_hz <= 1300);

    assert(bldc_nidec24h_deinit(dev) == ESP_OK);
    printf("[PASS] test_fm_modulation_and_si_units\n");
}

int main(void)
{
    printf("--- Running Host Tests for bldc_nidec24h ---\n");
    test_slew_limiter();
    test_initialization_bounds();
    test_enable_unassigned_assumes_electronics();
    test_enable_pin_control();
    test_controlled_stop_and_boost();
    test_fm_modulation_and_si_units();
    printf("--- All bldc_nidec24h host tests passed successfully! ---\n");
    return 0;
}
