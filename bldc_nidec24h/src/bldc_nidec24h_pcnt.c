/**
 * @file bldc_nidec24h_pcnt.c
 * @brief Pulse Counter (PCNT) feedback implementation for Nidec 24H BLDC.
 */

#include "bldc_nidec24h.h"
#include "bldc_nidec24h_priv.h"
#include <stddef.h>
#include <math.h>

#if defined(ESP_PLATFORM)
#include "esp_timer.h"
#include "driver/pulse_cnt.h"

esp_err_t bldc_nidec24h_pcnt_init(bldc_nidec24h_handle_t dev)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    pcnt_unit_config_t unit_config = {
        .high_limit = 30000,
        .low_limit = -30000,
        .flags.accum_count = true,
    };
    pcnt_unit_handle_t pcnt_unit = NULL;
    esp_err_t err = pcnt_new_unit(&unit_config, &pcnt_unit);
    if (err != ESP_OK) return err;

    pcnt_chan_config_t chan_config = {
        .edge_gpio_num = dev->encoder_gpio,
        .level_gpio_num = -1,
    };
    pcnt_channel_handle_t pcnt_chan = NULL;
    err = pcnt_new_channel(pcnt_unit, &chan_config, &pcnt_chan);
    if (err != ESP_OK) return err;

    pcnt_channel_set_edge_action(pcnt_chan, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_HOLD);

    pcnt_unit_enable(pcnt_unit);
    pcnt_unit_clear_count(pcnt_unit);
    pcnt_unit_start(pcnt_unit);

    dev->pcnt_unit = pcnt_unit;
    dev->pcnt_chan = pcnt_chan;

    return ESP_OK;
}

esp_err_t bldc_nidec24h_get_speed_rpm(bldc_nidec24h_handle_t dev, float *out_rpm)
{
    if (dev == NULL || out_rpm == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    int count = 0;
    pcnt_unit_get_count(dev->pcnt_unit, &count);

    uint64_t now_us = esp_timer_get_time();
    float dt_s = (float)(now_us - dev->last_pcnt_sample_time_us) * 1e-6f;

    /* Enforce minimum integration window (default >= 50ms) to avoid quantization noise */
    if (dt_s >= dev->min_sample_window_s) {
        int32_t delta_pulses = (int32_t)count - dev->last_pcnt_count;
        dev->last_pcnt_count = (int32_t)count;
        dev->last_pcnt_sample_time_us = now_us;
        dev->telemetry.total_pulse_count += delta_pulses;

        /* Convert pulses to RPM: RPM = (delta_pulses / pulses_per_rev) / (dt_s / 60.0) */
        float rpm = ((float)delta_pulses / (float)dev->pulses_per_rev) * (60.0f / dt_s);
        if (dev->telemetry.direction == BLDC_DIR_REVERSE) {
            rpm = -rpm;
        }

        dev->last_measured_rpm = rpm;
        dev->telemetry.measured_rpm = rpm;
        dev->telemetry.measured_rad_s = rpm * (2.0f * (float)M_PI / 60.0f);
    }

    *out_rpm = dev->last_measured_rpm;
    return ESP_OK;
}

esp_err_t bldc_nidec24h_get_speed_rad_s(bldc_nidec24h_handle_t dev, float *out_rad_s)
{
    if (dev == NULL || out_rad_s == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    float rpm = 0.0f;
    esp_err_t err = bldc_nidec24h_get_speed_rpm(dev, &rpm);
    if (err == ESP_OK) {
        *out_rad_s = rpm * (2.0f * (float)M_PI / 60.0f);
    }
    return err;
}

esp_err_t bldc_nidec24h_get_speed(bldc_nidec24h_handle_t dev, float *out_rpm)
{
    return bldc_nidec24h_get_speed_rpm(dev, out_rpm);
}
#else
esp_err_t bldc_nidec24h_pcnt_init(bldc_nidec24h_handle_t dev)
{
    (void)dev;
    return ESP_OK;
}

esp_err_t bldc_nidec24h_get_speed_rpm(bldc_nidec24h_handle_t dev, float *out_rpm)
{
    if (dev == NULL || out_rpm == NULL) return ESP_ERR_INVALID_ARG;
    *out_rpm = dev->last_measured_rpm;
    return ESP_OK;
}

esp_err_t bldc_nidec24h_get_speed_rad_s(bldc_nidec24h_handle_t dev, float *out_rad_s)
{
    if (dev == NULL || out_rad_s == NULL) return ESP_ERR_INVALID_ARG;
    *out_rad_s = dev->last_measured_rpm * (2.0f * (float)M_PI / 60.0f);
    return ESP_OK;
}

esp_err_t bldc_nidec24h_get_speed(bldc_nidec24h_handle_t dev, float *out_rpm)
{
    return bldc_nidec24h_get_speed_rpm(dev, out_rpm);
}
#endif
