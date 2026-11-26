/**
 * @file servo_motor.c
 * @brief Implementation of Precision Servomotor Driver with Explicit Resource Allocation.
 */

#include "servo_motor.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>

#define DEG_TO_RAD (3.14159265358979323846f / 180.0f)
#define RAD_TO_DEG (180.0f / 3.14159265358979323846f)

#include "servo_motor_priv.h"

uint32_t servo_motor_angle_to_pulse_us(servo_motor_handle_t dev, float angle_rad, bool *out_clamped)
{
    if (dev == NULL) {
        if (out_clamped) *out_clamped = false;
        return 1500;
    }

    float clamped_angle = angle_rad;
    bool clamped = false;

    if (angle_rad < dev->min_angle_rad) {
        clamped_angle = dev->min_angle_rad;
        clamped = true;
    } else if (angle_rad > dev->max_angle_rad) {
        clamped_angle = dev->max_angle_rad;
        clamped = true;
    }

    if (out_clamped) {
        *out_clamped = clamped;
    }

    const float angle_span = dev->max_angle_rad - dev->min_angle_rad;
    if (angle_span <= 1e-6f) {
        return dev->min_pulse_width_us;
    }

    const float fraction = (clamped_angle - dev->min_angle_rad) / angle_span;
    const float pulse_span = (float)(dev->max_pulse_width_us - dev->min_pulse_width_us);

    return dev->min_pulse_width_us + (uint32_t)(fraction * pulse_span);
}

esp_err_t servo_motor_init(const servo_motor_config_t *config, servo_motor_handle_t *ret_handle)
{
    if (config == NULL || ret_handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (config->max_angle_rad <= config->min_angle_rad ||
        config->max_pulse_width_us <= config->min_pulse_width_us) {
        return ESP_ERR_INVALID_ARG;
    }

    struct servo_motor_t *dev = (struct servo_motor_t *)calloc(1, sizeof(struct servo_motor_t));
    if (dev == NULL) {
        return ESP_ERR_NO_MEM;
    }

    dev->pwm_gpio = config->pwm_gpio;
    dev->timer_num = config->timer_num;
    dev->channel = config->channel;
    dev->speed_mode = config->speed_mode;
    dev->min_angle_rad = config->min_angle_rad;
    dev->max_angle_rad = config->max_angle_rad;
    dev->min_pulse_width_us = config->min_pulse_width_us;
    dev->max_pulse_width_us = config->max_pulse_width_us;
    dev->pwm_freq_hz = (config->pwm_freq_hz > 0) ? config->pwm_freq_hz : 50;

#if defined(ESP_PLATFORM)
    ledc_timer_config_t timer_cfg = {
        .speed_mode       = dev->speed_mode,
        .duty_resolution  = LEDC_TIMER_14_BIT, /* 16384 levels */
        .timer_num        = dev->timer_num,
        .freq_hz          = dev->pwm_freq_hz,  /* 50 Hz -> 20,000 us period */
        .clk_cfg          = LEDC_AUTO_CLK
    };
    esp_err_t err = ledc_timer_config(&timer_cfg);
    if (err != ESP_OK) {
        free(dev);
        return err;
    }

    ledc_channel_config_t chan_cfg = {
        .speed_mode     = dev->speed_mode,
        .channel        = dev->channel,
        .timer_sel      = dev->timer_num,
        .intr_type      = LEDC_INTR_DISABLE,
        .gpio_num       = dev->pwm_gpio,
        .duty           = 0,
        .hpoint         = 0
    };
    err = ledc_channel_config(&chan_cfg);
    if (err != ESP_OK) {
        free(dev);
        return err;
    }
#endif

    dev->is_initialized = true;
    *ret_handle = dev;
    return ESP_OK;
}

esp_err_t servo_motor_deinit(servo_motor_handle_t dev)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

#if defined(ESP_PLATFORM)
    ledc_stop(dev->speed_mode, dev->channel, 0);
#endif

    dev->is_initialized = false;
    free(dev);
    return ESP_OK;
}

esp_err_t servo_motor_set_angle_rad(servo_motor_handle_t dev, float angle_rad)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    bool was_clamped = false;
    uint32_t pulse_us = servo_motor_angle_to_pulse_us(dev, angle_rad, &was_clamped);

    dev->telemetry.commanded_angle_rad = angle_rad;
    dev->telemetry.commanded_angle_deg = angle_rad * RAD_TO_DEG;
    dev->telemetry.active_pulse_width_us = pulse_us;
    dev->telemetry.was_clamped = was_clamped;

#if defined(ESP_PLATFORM)
    /* 50 Hz = 20,000 us period. 14-bit timer = 16384 counts.
     * duty_counts = (pulse_us / 20000) * 16384
     */
    uint32_t duty = (uint32_t)(((uint64_t)pulse_us * 16384ULL) / 20000ULL);
    ledc_set_duty(dev->speed_mode, dev->channel, duty);
    ledc_update_duty(dev->speed_mode, dev->channel);
#endif

    return ESP_OK;
}

esp_err_t servo_motor_set_angle_deg(servo_motor_handle_t dev, float angle_deg)
{
    return servo_motor_set_angle_rad(dev, angle_deg * DEG_TO_RAD);
}

esp_err_t servo_motor_get_telemetry(servo_motor_handle_t dev, servo_motor_telemetry_t *telemetry)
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
