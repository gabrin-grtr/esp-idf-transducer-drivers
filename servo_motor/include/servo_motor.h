/**
 * @file servo_motor.h
 * @brief Production-ready driver for Precision RC Servomotors with Angular Travel Limits.
 * @defgroup actuator_servo Servomotor Driver
 * @{
 *
 * Implements:
 *   - Precise PWM pulse-width modulation (typically 50 Hz carrier).
 *   - Explicit LEDC timer and channel resource allocation for multi-instance support.
 *   - Strict angular safety boundaries in radians and degrees.
 *   - Automatic clamping to prevent mechanical stall and gear stripping.
 */

#pragma once

#include "servo_motor_types.h"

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
 * @brief Configuration structure for servomotor.
 *
 * Exposes explicit hardware timer and channel resource allocation
 * to support multiple independent servo instances.
 */
typedef struct {
    gpio_num_t pwm_gpio;                /**< PWM output signal pin */
    ledc_timer_t timer_num;             /**< Assigned LEDC timer (e.g. LEDC_TIMER_0 .. LEDC_TIMER_3) */
    ledc_channel_t channel;             /**< Assigned LEDC channel (e.g. LEDC_CHANNEL_0 .. LEDC_CHANNEL_7) */
    ledc_mode_t speed_mode;             /**< LEDC speed mode (nominally LEDC_LOW_SPEED_MODE) */
    float min_angle_rad;                /**< Minimum allowable angle [rad] (e.g. -PI/2) */
    float max_angle_rad;                /**< Maximum allowable angle [rad] (e.g. +PI/2) */
    uint32_t min_pulse_width_us;        /**< Pulse width corresponding to min_angle [us] (e.g. 500) */
    uint32_t max_pulse_width_us;        /**< Pulse width corresponding to max_angle [us] (e.g. 2500) */
    uint32_t pwm_freq_hz;               /**< PWM carrier frequency (nominally 50 Hz) */
} servo_motor_config_t;

/**
 * @brief Handle representing a servomotor instance.
 */
typedef struct servo_motor_t *servo_motor_handle_t;

/**
 * @brief Initialize servomotor driver.
 *
 * @param[in]  config Pointer to configuration parameters.
 * @param[out] ret_handle Pointer to store returned driver handle.
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t servo_motor_init(const servo_motor_config_t *config, servo_motor_handle_t *ret_handle);

/**
 * @brief Deinitialize servomotor driver and release LEDC channel.
 *
 * @param[in] dev Initialized motor driver handle.
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t servo_motor_deinit(servo_motor_handle_t dev);

/**
 * @brief Set servo target angle in radians with boundary clamping.
 *
 * @param[in] dev Initialized motor driver handle.
 * @param[in] angle_rad Target angle [rad].
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t servo_motor_set_angle_rad(servo_motor_handle_t dev, float angle_rad);

/**
 * @brief Set servo target angle in degrees with boundary clamping.
 *
 * @param[in] dev Initialized motor driver handle.
 * @param[in] angle_deg Target angle [deg].
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t servo_motor_set_angle_deg(servo_motor_handle_t dev, float angle_deg);

/**
 * @brief Retrieve servomotor operational telemetry.
 *
 * @param[in]  dev Initialized motor driver handle.
 * @param[out] telemetry Pointer to store telemetry.
 * @return esp_err_t ESP_OK on success, ESP_ERR_INVALID_ARG on NULL.
 */
esp_err_t servo_motor_get_telemetry(servo_motor_handle_t dev, servo_motor_telemetry_t *telemetry);

/**
 * @brief Pure math helper: map angle to pulse width in microseconds (host-testable).
 *
 * @param[in]  dev Initialized motor driver handle.
 * @param[in]  angle_rad Input angle in radians.
 * @param[out] out_clamped True if angle was clamped to min/max limits.
 * @return uint32_t Pulse width in microseconds.
 */
uint32_t servo_motor_angle_to_pulse_us(servo_motor_handle_t dev, float angle_rad, bool *out_clamped);

#ifdef __cplusplus
}
#endif

/** @} */
