/**
 * @file bldc_nidec24h.c
 * @brief Implementation of Nidec 24H BLDC Motor Driver and Slew Limiter.
 */

#include "bldc_nidec24h.h"
#include "bldc_nidec24h_priv.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>

#if defined(ESP_PLATFORM)
#include "esp_timer.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "esp_log.h"
static const char *TAG = "bldc_nidec24h";
#endif

float bldc_nidec24h_slew_limit(float target_rpm,
                               float current_rpm,
                               float max_slew_rate,
                               float dt_s,
                               bool *out_rate_limited)
{
    if (dt_s <= 0.0f || max_slew_rate <= 0.0f) {
        if (out_rate_limited) *out_rate_limited = false;
        return target_rpm;
    }

    const float max_delta = max_slew_rate * dt_s;
    const float diff = target_rpm - current_rpm;

    if (fabsf(diff) <= max_delta) {
        if (out_rate_limited) *out_rate_limited = false;
        return target_rpm;
    }

    if (out_rate_limited) *out_rate_limited = true;
    if (diff > 0.0f) {
        return current_rpm + max_delta;
    } else {
        return current_rpm - max_delta;
    }
}

esp_err_t bldc_nidec24h_init(const bldc_nidec24h_config_t *config, bldc_nidec24h_handle_t *ret_handle)
{
    if (config == NULL || ret_handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (config->max_rpm <= 0.0f || config->max_rpm_slew_rate <= 0.0f || config->pulses_per_rev == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    struct bldc_nidec24h_t *dev = (struct bldc_nidec24h_t *)calloc(1, sizeof(struct bldc_nidec24h_t));
    if (dev == NULL) {
        return ESP_ERR_NO_MEM;
    }

    dev->fm_gpio = config->fm_gpio;
    dev->brake_gpio = config->brake_gpio;
    dev->dir_gpio = config->dir_gpio;
    dev->encoder_gpio = config->encoder_gpio;
    dev->brake_active_low = config->brake_active_low;

    dev->pulses_per_rev = config->pulses_per_rev;
    dev->max_rpm = config->max_rpm;
    dev->max_rpm_slew_rate = config->max_rpm_slew_rate;
    dev->min_startup_rpm = (config->min_startup_rpm > 0.0f) ? config->min_startup_rpm : 120.0f;
    dev->fm_hz_per_rpm = (config->fm_hz_per_rpm > 0.0f) ? config->fm_hz_per_rpm : (1000.0f / 150.0f);
    dev->min_sample_window_s = (config->min_sample_window_ms > 0) ? ((float)config->min_sample_window_ms * 1e-3f) : 0.050f;

    dev->ledc_timer_num = (uint8_t)config->ledc_timer_num;
    dev->ledc_channel_num = (uint8_t)config->ledc_channel_num;

    /* Handle enable pin: if undeclared or unassigned, assume hardwired via electronics */
    bool has_enable = config->use_enable_gpio || (config->enable_gpio > 0);
    dev->has_enable_gpio = has_enable;
    dev->enable_active_low = config->enable_active_low;

    if (has_enable) {
        dev->enable_gpio = config->enable_gpio;
        dev->telemetry.is_enabled = true;
#if defined(ESP_PLATFORM)
        gpio_config_t en_cfg = {
            .pin_bit_mask = (1ULL << dev->enable_gpio),
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_ENABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        gpio_config(&en_cfg);
        int en_level = dev->enable_active_low ? 0 : 1;
        gpio_set_level(dev->enable_gpio, en_level);
#endif
    } else {
        dev->enable_gpio = GPIO_NUM_NC;
        dev->telemetry.is_enabled = true; /* Hardwired electronics assumed permanently enabled */
#if defined(ESP_PLATFORM)
        ESP_LOGW(TAG, "Hardware enable pin not declared; assuming motor is permanently enabled via external electronics.");
#endif
    }

#if defined(ESP_PLATFORM)
    /* Configure Brake and Direction GPIOs */
    gpio_config_t out_cfg = {
        .pin_bit_mask = (1ULL << dev->brake_gpio) | (1ULL << dev->dir_gpio),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&out_cfg);
    int brake_released = dev->brake_active_low ? 1 : 0;
    gpio_set_level(dev->brake_gpio, brake_released); /* Release brake */
    gpio_set_level(dev->dir_gpio, 0);                /* Forward */

    /* Configure LEDC Timer for PFM frequency modulation */
    ledc_timer_config_t ledc_timer = {
        .speed_mode       = LEDC_LOW_SPEED_MODE,
        .duty_resolution  = LEDC_TIMER_10_BIT,
        .timer_num        = (ledc_timer_t)dev->ledc_timer_num,
        .freq_hz          = 1000, /* Nominal carrier base (1 kHz ~ 150 RPM) */
        .clk_cfg          = LEDC_AUTO_CLK
    };
    ledc_timer_config(&ledc_timer);

    /* Configure LEDC Channel: initial duty is 0 (coasting / pulses off) */
    ledc_channel_config_t ledc_chan = {
        .speed_mode     = LEDC_LOW_SPEED_MODE,
        .channel        = (ledc_channel_t)dev->ledc_channel_num,
        .timer_sel      = (ledc_timer_t)dev->ledc_timer_num,
        .intr_type      = LEDC_INTR_DISABLE,
        .gpio_num       = dev->fm_gpio,
        .duty           = 0,
        .hpoint         = 0
    };
    ledc_channel_config(&ledc_chan);

    /* Initialize PCNT feedback */
    bldc_nidec24h_pcnt_init(dev);

    dev->last_speed_update_time_us = esp_timer_get_time();
    dev->last_pcnt_sample_time_us = dev->last_speed_update_time_us;
#endif

    dev->is_initialized = true;
    *ret_handle = dev;
    return ESP_OK;
}

esp_err_t bldc_nidec24h_deinit(bldc_nidec24h_handle_t dev)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

#if defined(ESP_PLATFORM)
    /* Stop FM output */
    ledc_stop(LEDC_LOW_SPEED_MODE, (ledc_channel_t)dev->ledc_channel_num, 0);

    /* Disable motor if enable pin was configured */
    if (dev->has_enable_gpio) {
        int dis_level = dev->enable_active_low ? 1 : 0;
        gpio_set_level(dev->enable_gpio, dis_level);
    }

    /* Engage brake on shutdown for safety */
    int brake_lvl = dev->brake_active_low ? 0 : 1;
    gpio_set_level(dev->brake_gpio, brake_lvl);
#endif

    dev->current_rpm_cmd = 0.0f;
    dev->telemetry.commanded_rpm = 0.0f;
    dev->telemetry.commanded_rad_s = 0.0f;
    dev->telemetry.active_fm_freq_hz = 0;
    dev->telemetry.is_braking = true;
    if (dev->has_enable_gpio) {
        dev->telemetry.is_enabled = false;
    }
    dev->is_initialized = false;
    free(dev);
    return ESP_OK;
}

esp_err_t bldc_nidec24h_set_enable(bldc_nidec24h_handle_t dev, bool enable)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    if (!dev->has_enable_gpio) {
        if (!enable) {
#if defined(ESP_PLATFORM)
            ESP_LOGW(TAG, "Cannot disable motor: hardware enable pin not configured (external electronics control assumed).");
#endif
            return ESP_ERR_NOT_SUPPORTED;
        }
        dev->telemetry.is_enabled = true;
        return ESP_OK;
    }

    dev->telemetry.is_enabled = enable;

#if defined(ESP_PLATFORM)
    int level = enable ? (dev->enable_active_low ? 0 : 1) : (dev->enable_active_low ? 1 : 0);
    gpio_set_level(dev->enable_gpio, level);

    if (!enable) {
        /* Zero FM output immediately when disabled */
        ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)dev->ledc_channel_num, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)dev->ledc_channel_num);
        dev->current_rpm_cmd = 0.0f;
        dev->telemetry.active_fm_freq_hz = 0;
    }
#else
    if (!enable) {
        dev->current_rpm_cmd = 0.0f;
        dev->telemetry.active_fm_freq_hz = 0;
    }
#endif

    return ESP_OK;
}

esp_err_t bldc_nidec24h_set_speed_rpm(bldc_nidec24h_handle_t dev, float target_rpm)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!dev->telemetry.is_enabled) {
        return ESP_ERR_INVALID_STATE;
    }

    /* Clamp target to [-max_rpm, +max_rpm] */
    if (target_rpm > dev->max_rpm) {
        target_rpm = dev->max_rpm;
    } else if (target_rpm < -dev->max_rpm) {
        target_rpm = -dev->max_rpm;
    }

    float dt_s = 0.01f;
#if defined(ESP_PLATFORM)
    uint64_t now_us = esp_timer_get_time();
    dt_s = (float)(now_us - dev->last_speed_update_time_us) * 1e-6f;
    dev->last_speed_update_time_us = now_us;
#endif

    bool was_limited = false;
    float rate_limited_rpm = bldc_nidec24h_slew_limit(target_rpm,
                                                      dev->current_rpm_cmd,
                                                      dev->max_rpm_slew_rate,
                                                      dt_s,
                                                      &was_limited);

    if (was_limited) {
        dev->telemetry.slew_limit_events++;
    }

    dev->current_rpm_cmd = rate_limited_rpm;
    dev->telemetry.commanded_rpm = rate_limited_rpm;
    dev->telemetry.commanded_rad_s = rate_limited_rpm * (2.0f * (float)M_PI / 60.0f);

    float abs_rpm = fabsf(rate_limited_rpm);
    bldc_direction_t new_dir = (rate_limited_rpm >= 0.0f) ? BLDC_DIR_FORWARD : BLDC_DIR_REVERSE;

#if defined(ESP_PLATFORM)
    /* Safe Direction Reversal: if direction toggles, mute pulses first to prevent Back-EMF spike */
    if (new_dir != dev->telemetry.direction) {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)dev->ledc_channel_num, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)dev->ledc_channel_num);
        gpio_set_level(dev->dir_gpio, (new_dir == BLDC_DIR_FORWARD) ? 0 : 1);
        dev->telemetry.direction = new_dir;
    }

    /* Deadband / Startup Threshold: Below min_startup_rpm, output 0 Hz (coasting / free wheeling) */
    if (abs_rpm < dev->min_startup_rpm) {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)dev->ledc_channel_num, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)dev->ledc_channel_num);
        dev->telemetry.active_fm_freq_hz = 0;
    } else {
        /* PFM Generation: frequency is linear with RPM, duty is constant 50% square wave */
        uint32_t freq_hz = (uint32_t)(abs_rpm * dev->fm_hz_per_rpm);
        if (freq_hz < 250) freq_hz = 250;
        else if (freq_hz > 26000) freq_hz = 26000;

        ledc_set_freq(LEDC_LOW_SPEED_MODE, (ledc_timer_t)dev->ledc_timer_num, freq_hz);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)dev->ledc_channel_num, 512); /* 50% on 10-bit */
        ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)dev->ledc_channel_num);

        dev->telemetry.active_fm_freq_hz = freq_hz;
    }
#else
    dev->telemetry.direction = new_dir;
    if (abs_rpm < dev->min_startup_rpm) {
        dev->telemetry.active_fm_freq_hz = 0;
    } else {
        uint32_t freq_hz = (uint32_t)(abs_rpm * dev->fm_hz_per_rpm);
        dev->telemetry.active_fm_freq_hz = freq_hz;
    }
#endif

    return ESP_OK;
}

esp_err_t bldc_nidec24h_set_speed_rad_s(bldc_nidec24h_handle_t dev, float target_rad_s)
{
    float target_rpm = target_rad_s * (60.0f / (2.0f * (float)M_PI));
    return bldc_nidec24h_set_speed_rpm(dev, target_rpm);
}

esp_err_t bldc_nidec24h_set_speed(bldc_nidec24h_handle_t dev, float target_rpm)
{
    return bldc_nidec24h_set_speed_rpm(dev, target_rpm);
}

esp_err_t bldc_nidec24h_brake(bldc_nidec24h_handle_t dev, bool enable)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    dev->telemetry.is_braking = enable;

#if defined(ESP_PLATFORM)
    int level = enable ? (dev->brake_active_low ? 0 : 1) : (dev->brake_active_low ? 1 : 0);
    gpio_set_level(dev->brake_gpio, level);
    if (enable) {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)dev->ledc_channel_num, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)dev->ledc_channel_num);
        dev->current_rpm_cmd = 0.0f;
        dev->telemetry.active_fm_freq_hz = 0;
    }
#endif

    return ESP_OK;
}

esp_err_t bldc_nidec24h_get_telemetry(bldc_nidec24h_handle_t dev, bldc_telemetry_t *telemetry)
{
    if (dev == NULL || telemetry == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    *telemetry = dev->telemetry;
    return ESP_OK;
}

esp_err_t bldc_nidec24h_controlled_stop(bldc_nidec24h_handle_t dev, float min_rpm_threshold, bool *out_stopped)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    if (min_rpm_threshold <= 0.0f) {
        min_rpm_threshold = 50.0f;
    }

    /* If already near zero speed, engage physical brake immediately */
    if (fabsf(dev->current_rpm_cmd) <= min_rpm_threshold) {
        esp_err_t err = bldc_nidec24h_brake(dev, true);
        if (out_stopped != NULL) {
            *out_stopped = true;
        }
        return err;
    }

    /* Decelerate smoothly towards zero using slew limiter */
    esp_err_t err = bldc_nidec24h_set_speed_rpm(dev, 0.0f);
    if (out_stopped != NULL) {
        *out_stopped = (fabsf(dev->current_rpm_cmd) <= min_rpm_threshold);
        if (*out_stopped) {
            bldc_nidec24h_brake(dev, true);
        }
    }

    return err;
}

esp_err_t bldc_nidec24h_breakout_boost(bldc_nidec24h_handle_t dev, float boost_rpm_delta)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (boost_rpm_delta <= 0.0f) {
        return ESP_ERR_INVALID_ARG;
    }

    /* Apply a transient boost in the direction of commanded motion */
    float target_boosted = dev->current_rpm_cmd;
    if (target_boosted >= 0.0f) {
        target_boosted += boost_rpm_delta;
        if (target_boosted > dev->max_rpm) {
            target_boosted = dev->max_rpm;
        }
    } else {
        target_boosted -= boost_rpm_delta;
        if (target_boosted < -dev->max_rpm) {
            target_boosted = -dev->max_rpm;
        }
    }

#if defined(ESP_PLATFORM)
    float abs_rpm = fabsf(target_boosted);
    if (abs_rpm >= dev->min_startup_rpm) {
        uint32_t freq_hz = (uint32_t)(abs_rpm * dev->fm_hz_per_rpm);
        if (freq_hz < 250) freq_hz = 250;
        else if (freq_hz > 26000) freq_hz = 26000;

        ledc_set_freq(LEDC_LOW_SPEED_MODE, (ledc_timer_t)dev->ledc_timer_num, freq_hz);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)dev->ledc_channel_num, 512);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)dev->ledc_channel_num);
        dev->telemetry.active_fm_freq_hz = freq_hz;
    }
#endif

    return ESP_OK;
}
