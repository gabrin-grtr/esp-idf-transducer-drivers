/**
 * @file bldc_nidec24h_priv.h
 * @brief Internal concrete structure definition for Nidec 24H BLDC Motor Driver.
 */

#pragma once

#include "bldc_nidec24h.h"

struct bldc_nidec24h_t {
    gpio_num_t fm_gpio;
    gpio_num_t brake_gpio;
    gpio_num_t dir_gpio;
    gpio_num_t encoder_gpio;
    gpio_num_t enable_gpio;
    bool has_enable_gpio;
    bool enable_active_low;
    bool brake_active_low;

    uint32_t pulses_per_rev;
    float max_rpm;
    float max_rpm_slew_rate;
    float min_startup_rpm;
    float fm_hz_per_rpm;
    float min_sample_window_s;

    uint8_t ledc_timer_num;
    uint8_t ledc_channel_num;

    /* Live state */
    float current_rpm_cmd;
    float last_measured_rpm;
    uint64_t last_speed_update_time_us;
    uint64_t last_pcnt_sample_time_us;
    int32_t last_pcnt_count;

    pcnt_unit_handle_t pcnt_unit;
    pcnt_channel_handle_t pcnt_chan;

    bldc_telemetry_t telemetry;
    bool is_initialized;
};

#if defined(ESP_PLATFORM)
esp_err_t bldc_nidec24h_pcnt_init(bldc_nidec24h_handle_t dev);
#endif

