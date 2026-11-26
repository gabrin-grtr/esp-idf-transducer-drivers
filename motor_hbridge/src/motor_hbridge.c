/**
 * @file motor_hbridge.c
 * @brief Implementation of Generic H-Bridge DC Motor Driver.
 */

#include "motor_hbridge.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>

#if defined(ESP_PLATFORM)
#include "esp_timer.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#endif

struct motor_hbridge_t {
    gpio_num_t in1_gpio;
    gpio_num_t in2_gpio;
    ledc_timer_t timer_num;
    ledc_channel_t in1_channel;
    ledc_channel_t in2_channel;
    ledc_mode_t speed_mode;
    float deadband;
    float max_duty_slew_rate;
    uint32_t pwm_freq_hz;

    float current_duty;
    uint64_t last_update_time_us;

    motor_hbridge_telemetry_t telemetry;
    bool is_initialized;
};

float motor_hbridge_compute_duty(float target_effort,
                                 float current_duty,
                                 float deadband,
                                 float max_slew_rate,
                                 float dt_s,
                                 bool *out_limited)
{
    /* 1. Clamp target effort to [-1.0, +1.0] */
    if (target_effort > 1.0f) target_effort = 1.0f;
    if (target_effort < -1.0f) target_effort = -1.0f;

    /* 2. Deadband compensation */
    float target_duty = 0.0f;
    if (fabsf(target_effort) > 1e-4f) {
        if (target_effort > 0.0f) {
            target_duty = deadband + (target_effort * (1.0f - deadband));
        } else {
            target_duty = -deadband + (target_effort * (1.0f - deadband));
        }
    }

    /* 3. Slew rate limiting */
    if (dt_s <= 0.0f || max_slew_rate <= 0.0f) {
        if (out_limited) *out_limited = false;
        return target_duty;
    }

    const float max_delta = max_slew_rate * dt_s;
    const float diff = target_duty - current_duty;

    if (fabsf(diff) <= max_delta) {
        if (out_limited) *out_limited = false;
        return target_duty;
    }

    if (out_limited) *out_limited = true;
    if (diff > 0.0f) {
        return current_duty + max_delta;
    } else {
        return current_duty - max_delta;
    }
}

esp_err_t motor_hbridge_init(const motor_hbridge_config_t *config, motor_hbridge_handle_t *ret_handle)
{
    if (config == NULL || ret_handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (config->deadband < 0.0f || config->deadband >= 0.5f || config->max_duty_slew_rate <= 0.0f) {
        return ESP_ERR_INVALID_ARG;
    }

    struct motor_hbridge_t *dev = (struct motor_hbridge_t *)calloc(1, sizeof(struct motor_hbridge_t));
    if (dev == NULL) {
        return ESP_ERR_NO_MEM;
    }

    dev->in1_gpio = config->in1_gpio;
    dev->in2_gpio = config->in2_gpio;
    dev->timer_num = config->timer_num;
    dev->in1_channel = config->in1_channel;
    dev->in2_channel = config->in2_channel;
    dev->speed_mode = config->speed_mode;
    dev->deadband = config->deadband;
    dev->max_duty_slew_rate = config->max_duty_slew_rate;
    dev->pwm_freq_hz = (config->pwm_freq_hz > 0) ? config->pwm_freq_hz : 20000;

#if defined(ESP_PLATFORM)
    ledc_timer_config_t timer_cfg = {
        .speed_mode       = dev->speed_mode,
        .duty_resolution  = LEDC_TIMER_10_BIT,
        .timer_num        = dev->timer_num,
        .freq_hz          = dev->pwm_freq_hz,
        .clk_cfg          = LEDC_AUTO_CLK
    };
    ledc_timer_config(&timer_cfg);

    ledc_channel_config_t in1_chan = {
        .speed_mode     = dev->speed_mode,
        .channel        = dev->in1_channel,
        .timer_sel      = dev->timer_num,
        .intr_type      = LEDC_INTR_DISABLE,
        .gpio_num       = dev->in1_gpio,
        .duty           = 0,
        .hpoint         = 0
    };
    ledc_channel_config(&in1_chan);

    ledc_channel_config_t in2_chan = {
        .speed_mode     = dev->speed_mode,
        .channel        = dev->in2_channel,
        .timer_sel      = dev->timer_num,
        .intr_type      = LEDC_INTR_DISABLE,
        .gpio_num       = dev->in2_gpio,
        .duty           = 0,
        .hpoint         = 0
    };
    ledc_channel_config(&in2_chan);

    dev->last_update_time_us = esp_timer_get_time();
#endif

    dev->is_initialized = true;
    *ret_handle = dev;
    return ESP_OK;
}

esp_err_t motor_hbridge_deinit(motor_hbridge_handle_t dev)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

#if defined(ESP_PLATFORM)
    ledc_stop(dev->speed_mode, dev->in1_channel, 0);
    ledc_stop(dev->speed_mode, dev->in2_channel, 0);
#endif

    dev->is_initialized = false;
    free(dev);
    return ESP_OK;
}

esp_err_t motor_hbridge_set_effort(motor_hbridge_handle_t dev, float effort)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    float dt_s = 0.01f;
#if defined(ESP_PLATFORM)
    uint64_t now_us = esp_timer_get_time();
    dt_s = (float)(now_us - dev->last_update_time_us) * 1e-6f;
    dev->last_update_time_us = now_us;
#endif

    bool limited = false;
    float duty = motor_hbridge_compute_duty(effort,
                                            dev->current_duty,
                                            dev->deadband,
                                            dev->max_duty_slew_rate,
                                            dt_s,
                                            &limited);

    if (limited) {
        dev->telemetry.slew_limit_events++;
    }

    dev->current_duty = duty;
    dev->telemetry.commanded_duty = duty;
    dev->telemetry.is_braking = false;

#if defined(ESP_PLATFORM)
    uint32_t duty_counts = (uint32_t)(fabsf(duty) * 1023.0f);
    if (duty_counts > 1023) duty_counts = 1023;

    if (duty > 0.0f) {
        /* Forward: IN1 = PWM, IN2 = 0 */
        ledc_set_duty(dev->speed_mode, dev->in1_channel, duty_counts);
        ledc_set_duty(dev->speed_mode, dev->in2_channel, 0);
    } else if (duty < 0.0f) {
        /* Reverse: IN1 = 0, IN2 = PWM */
        ledc_set_duty(dev->speed_mode, dev->in1_channel, 0);
        ledc_set_duty(dev->speed_mode, dev->in2_channel, duty_counts);
    } else {
        /* Coast */
        ledc_set_duty(dev->speed_mode, dev->in1_channel, 0);
        ledc_set_duty(dev->speed_mode, dev->in2_channel, 0);
    }
    ledc_update_duty(dev->speed_mode, dev->in1_channel);
    ledc_update_duty(dev->speed_mode, dev->in2_channel);
#endif

    return ESP_OK;
}

esp_err_t motor_hbridge_brake(motor_hbridge_handle_t dev)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    dev->current_duty = 0.0f;
    dev->telemetry.commanded_duty = 0.0f;
    dev->telemetry.is_braking = true;

#if defined(ESP_PLATFORM)
    /* Short both terminals high to brake */
    ledc_set_duty(dev->speed_mode, dev->in1_channel, 1023);
    ledc_set_duty(dev->speed_mode, dev->in2_channel, 1023);
    ledc_update_duty(dev->speed_mode, dev->in1_channel);
    ledc_update_duty(dev->speed_mode, dev->in2_channel);
#endif

    return ESP_OK;
}

esp_err_t motor_hbridge_coast(motor_hbridge_handle_t dev)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    dev->current_duty = 0.0f;
    dev->telemetry.commanded_duty = 0.0f;
    dev->telemetry.is_braking = false;

#if defined(ESP_PLATFORM)
    ledc_set_duty(dev->speed_mode, dev->in1_channel, 0);
    ledc_set_duty(dev->speed_mode, dev->in2_channel, 0);
    ledc_update_duty(dev->speed_mode, dev->in1_channel);
    ledc_update_duty(dev->speed_mode, dev->in2_channel);
#endif

    return ESP_OK;
}

esp_err_t motor_hbridge_get_telemetry(motor_hbridge_handle_t dev, motor_hbridge_telemetry_t *telemetry)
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
