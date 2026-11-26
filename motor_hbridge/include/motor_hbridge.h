/**
 * @file motor_hbridge.h
 * @brief Production-ready driver for Generic H-Bridge DC Motor Controllers.
 * @defgroup actuator_motor_hbridge Generic H-Bridge DC Motor Driver
 * @{
 *
 * Implements:
 *   - Normalized effort control in range [-1.0, +1.0].
 *   - Configurable deadband compensation for static friction.
 *   - Slew-rate limiting to prevent inductive voltage spikes and inrush currents.
 *   - Active braking and passive coasting states.
 *   - Explicit LEDC timer and channel resource allocation for multi-instance support.
 */

#pragma once

#include "motor_hbridge_types.h"

#if defined(ESP_PLATFORM)
#include "esp_err.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#else
#ifndef _ESP_ERR_T_DEFINED
#define _ESP_ERR_T_DEFINED
typedef int32_t esp_err_t;
#endif
#ifndef ESP_OK
#define ESP_OK 0
#endif
#ifndef ESP_FAIL
#define ESP_FAIL -1
#endif
#ifndef ESP_ERR_NO_MEM
#define ESP_ERR_NO_MEM 0x101
#endif
#ifndef ESP_ERR_INVALID_ARG
#define ESP_ERR_INVALID_ARG 0x102
#endif
#ifndef ESP_ERR_INVALID_STATE
#define ESP_ERR_INVALID_STATE 0x103
#endif
typedef int gpio_num_t;
typedef int ledc_timer_t;
typedef int ledc_channel_t;
typedef int ledc_mode_t;
#define LEDC_TIMER_0 0
#define LEDC_TIMER_1 1
#define LEDC_TIMER_2 2
#define LEDC_TIMER_3 3
#define LEDC_CHANNEL_0 0
#define LEDC_CHANNEL_1 1
#define LEDC_CHANNEL_2 2
#define LEDC_CHANNEL_3 3
#define LEDC_CHANNEL_4 4
#define LEDC_CHANNEL_5 5
#define LEDC_CHANNEL_6 6
#define LEDC_CHANNEL_7 7
#define LEDC_LOW_SPEED_MODE 0
#endif

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Configuration structure for H-Bridge DC Motor Driver.
 *
 * Exposes explicit hardware timer and channel resource allocation
 * to support multiple independent H-bridge instances.
 */
typedef struct {
    gpio_num_t in1_gpio;            /**< Half-bridge 1 control pin */
    gpio_num_t in2_gpio;            /**< Half-bridge 2 control pin */
    ledc_timer_t timer_num;         /**< Assigned LEDC timer (e.g. LEDC_TIMER_0 .. LEDC_TIMER_3) */
    ledc_channel_t in1_channel;     /**< Assigned LEDC channel for IN1 (e.g. LEDC_CHANNEL_0 .. LEDC_CHANNEL_7) */
    ledc_channel_t in2_channel;     /**< Assigned LEDC channel for IN2 (e.g. LEDC_CHANNEL_0 .. LEDC_CHANNEL_7) */
    ledc_mode_t speed_mode;         /**< LEDC speed mode (nominally LEDC_LOW_SPEED_MODE) */
    float deadband;                 /**< Minimum duty threshold to overcome friction [0.0, 0.5) */
    float max_duty_slew_rate;       /**< Maximum duty change per second [1/s] (e.g. 4.0 = 250ms full-scale) */
    uint32_t pwm_freq_hz;           /**< Ultrasonic PWM frequency (typically 20000 - 25000 Hz) */
} motor_hbridge_config_t;

/**
 * @brief Handle representing an H-Bridge motor instance.
 */
typedef struct motor_hbridge_t *motor_hbridge_handle_t;

/**
 * @brief Initialize H-Bridge DC motor driver.
 *
 * @param[in]  config Pointer to configuration parameters.
 * @param[out] ret_handle Pointer to store returned driver handle.
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t motor_hbridge_init(const motor_hbridge_config_t *config, motor_hbridge_handle_t *ret_handle);

/**
 * @brief Deinitialize H-Bridge DC motor driver and release resources.
 *
 * @param[in] dev Initialized motor driver handle.
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t motor_hbridge_deinit(motor_hbridge_handle_t dev);

/**
 * @brief Set normalized control effort with slew rate limiting and deadband compensation.
 *
 * Range: [-1.0, +1.0].
 *
 * @param[in] dev Initialized motor driver handle.
 * @param[in] effort Normalized effort [-1.0, +1.0].
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t motor_hbridge_set_effort(motor_hbridge_handle_t dev, float effort);

/**
 * @brief Actively short motor terminals to GND for dynamic braking.
 *
 * @param[in] dev Initialized motor driver handle.
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t motor_hbridge_brake(motor_hbridge_handle_t dev);

/**
 * @brief Disengage bridge outputs to allow motor to coast freely.
 *
 * @param[in] dev Initialized motor driver handle.
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t motor_hbridge_coast(motor_hbridge_handle_t dev);

/**
 * @brief Retrieve motor operational telemetry.
 *
 * @param[in]  dev Initialized motor driver handle.
 * @param[out] telemetry Pointer to store telemetry.
 * @return esp_err_t ESP_OK on success, ESP_ERR_INVALID_ARG on NULL.
 */
esp_err_t motor_hbridge_get_telemetry(motor_hbridge_handle_t dev, motor_hbridge_telemetry_t *telemetry);

/**
 * @brief Pure math helper: compute deadband-compensated and slew-limited duty (host-testable).
 *
 * @param[in] target_effort Target effort in [-1.0, +1.0].
 * @param[in] current_duty Current active duty.
 * @param[in] deadband Deadband threshold.
 * @param[in] max_slew_rate Slew rate limit [1/s].
 * @param[in] dt_s Elapsed time in seconds.
 * @param[out] out_limited Set to true if slew rate limiting occurred.
 * @return float Effective duty in [-1.0, +1.0].
 */
float motor_hbridge_compute_duty(float target_effort,
                                 float current_duty,
                                 float deadband,
                                 float max_slew_rate,
                                 float dt_s,
                                 bool *out_limited);

#ifdef __cplusplus
}
#endif

/** @} */
