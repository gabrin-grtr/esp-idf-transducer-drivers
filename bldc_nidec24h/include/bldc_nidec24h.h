/**
 * @file bldc_nidec24h.h
 * @brief Production-ready driver for Nidec 24H BLDC Motor with PCNT feedback and Slew Limiting.
 * @defgroup actuator_bldc_nidec24h Nidec 24H BLDC Motor Driver
 * @{
 *
 * Implements:
 *   - Homogeneous physical units: both input commands and feedback observations are in [RPM].
 *   - Current spike mitigation: slew-rate limiter restricts maximum acceleration (dRPM/dt).
 *   - Pulse Counter (PCNT) peripheral integration for hardware encoder counting.
 *   - Direction and active electronic braking control.
 *
 * Memory safety: Pure static memory allocation. Zero dynamic allocation.
 */

#pragma once

#include "bldc_nidec24h_types.h"

#if defined(ESP_PLATFORM)
#include "esp_err.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/pulse_cnt.h"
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
#ifndef ESP_ERR_NOT_SUPPORTED
#define ESP_ERR_NOT_SUPPORTED 0x106
#endif
#ifndef GPIO_NUM_NC
#define GPIO_NUM_NC (-1)
#endif
typedef int gpio_num_t;
typedef void* pcnt_unit_handle_t;
typedef void* pcnt_channel_handle_t;
#endif

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Configuration structure for Nidec 24H BLDC motor.
 */
typedef struct {
    union {
        gpio_num_t fm_gpio;                 /**< FM/PFM speed control pin (frequency modulation) */
        gpio_num_t pwm_gpio;                /**< Backward-compatible alias for FM control pin */
    };
    gpio_num_t brake_gpio;              /**< Electronic brake pin */
    gpio_num_t dir_gpio;                /**< Direction control pin */
    gpio_num_t encoder_gpio;            /**< Internal FG feedback pin */
    gpio_num_t enable_gpio;             /**< Optional hardware enable pin. Set to GPIO_NUM_NC (-1) or leave unassigned if hardwired via external electronics. */
    bool use_enable_gpio;               /**< Set true if enable_gpio is explicitly declared (required if using GPIO 0). Default false if enable_gpio <= 0. */
    bool enable_active_low;             /**< Inversion logic for enable pin (true = active-low, false = active-high). Default false. */
    bool brake_active_low;              /**< Inversion logic for brake pin (true = active-low GND, false = active-high). Default false. */

    uint32_t pulses_per_rev;            /**< Internal FG pulses per revolution (nominally 100 PPR) */
    float max_rpm;                      /**< Absolute maximum allowable speed [RPM] */
    float max_rpm_slew_rate;            /**< Maximum rate of speed change [RPM/s] */
    float min_startup_rpm;              /**< Deadband threshold below which FM output is paused [RPM] (default 120.0 RPM) */
    float fm_hz_per_rpm;                /**< PFM transfer gain [Hz/RPM] (typically 1000 Hz / 150 RPM = 6.6667) */
    uint32_t min_sample_window_ms;      /**< Minimum accumulation window for encoder velocity [ms] (default 50 ms) */
    uint32_t pwm_freq_hz;               /**< Deprecated compatibility alias */

#if defined(ESP_PLATFORM)
    ledc_timer_t ledc_timer_num;        /**< Dedicated LEDC timer for FM carrier (LEDC_TIMER_0 to LEDC_TIMER_3) */
    ledc_channel_t ledc_channel_num;    /**< Dedicated LEDC channel (LEDC_CHANNEL_0 to LEDC_CHANNEL_7) */
#else
    uint8_t ledc_timer_num;
    uint8_t ledc_channel_num;
#endif
} bldc_nidec24h_config_t;

/**
 * @brief Handle representing Nidec 24H BLDC motor instance.
 */
typedef struct bldc_nidec24h_t *bldc_nidec24h_handle_t;

/**
 * @brief Initialize Nidec 24H BLDC driver, FM generator (PFM), and PCNT.
 *
 * @param[in]  config Pointer to configuration parameters.
 * @param[out] ret_handle Pointer to store returned driver handle.
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t bldc_nidec24h_init(const bldc_nidec24h_config_t *config, bldc_nidec24h_handle_t *ret_handle);

/**
 * @brief Deinitialize Nidec 24H BLDC driver and release resources.
 *
 * @param[in] dev Initialized motor driver handle.
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t bldc_nidec24h_deinit(bldc_nidec24h_handle_t dev);

/**
 * @brief Enable or disable the motor via the hardware enable pin.
 *
 * If no enable pin was declared during initialization (external electronics assumed),
 * this function returns ESP_OK for enable=true, or ESP_ERR_NOT_SUPPORTED
 * for enable=false (since hardwired hardware cannot be disabled via software).
 *
 * @param[in] dev Initialized motor driver handle.
 * @param[in] enable True to enable motor, False to disable.
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t bldc_nidec24h_set_enable(bldc_nidec24h_handle_t dev, bool enable);

/**
 * @brief Set target motor velocity in RPM with dynamic slew rate limiting.
 *
 * Units: [RPM]. Positive values for forward, negative for reverse.
 *
 * @param[in] dev Initialized motor driver handle.
 * @param[in] target_rpm Target speed [RPM].
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t bldc_nidec24h_set_speed_rpm(bldc_nidec24h_handle_t dev, float target_rpm);

/**
 * @brief Set target motor velocity in SI units [rad/s] with dynamic slew rate limiting.
 *
 * Units: [rad/s]. Positive values for forward, negative for reverse.
 *
 * @param[in] dev Initialized motor driver handle.
 * @param[in] target_rad_s Target angular speed in radians per second [rad/s].
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t bldc_nidec24h_set_speed_rad_s(bldc_nidec24h_handle_t dev, float target_rad_s);

/**
 * @brief Set target motor velocity (backward compatible, defaults to RPM).
 *
 * @param[in] dev Initialized motor driver handle.
 * @param[in] target_rpm Target speed [RPM].
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t bldc_nidec24h_set_speed(bldc_nidec24h_handle_t dev, float target_rpm);

/**
 * @brief Engage or disengage active electronic brake.
 *
 * Note: Setting speed to zero or coasting does NOT engage this brake.
 * This function actively pulls the brake pin to lock the motor phases.
 *
 * @param[in] dev Initialized motor driver handle.
 * @param[in] enable True to brake, False to release.
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t bldc_nidec24h_brake(bldc_nidec24h_handle_t dev, bool enable);

/**
 * @brief Read measured speed in RPM computed from PCNT hardware pulses.
 *
 * Units: [RPM].
 *
 * @param[in]  dev Initialized motor driver handle.
 * @param[out] out_rpm Pointer to store measured speed [RPM].
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t bldc_nidec24h_get_speed_rpm(bldc_nidec24h_handle_t dev, float *out_rpm);

/**
 * @brief Read measured speed in SI units [rad/s] computed from PCNT hardware pulses.
 *
 * Units: [rad/s].
 *
 * @param[in]  dev Initialized motor driver handle.
 * @param[out] out_rad_s Pointer to store measured angular speed [rad/s].
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t bldc_nidec24h_get_speed_rad_s(bldc_nidec24h_handle_t dev, float *out_rad_s);

/**
 * @brief Read measured speed (backward compatible, defaults to RPM).
 *
 * @param[in]  dev Initialized motor driver handle.
 * @param[out] out_rpm Pointer to store measured speed [RPM].
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t bldc_nidec24h_get_speed(bldc_nidec24h_handle_t dev, float *out_rpm);

/**
 * @brief Retrieve motor operational telemetry.
 *
 * @param[in]  dev Initialized motor driver handle.
 * @param[out] telemetry Pointer to store telemetry.
 * @return esp_err_t ESP_OK on success, ESP_ERR_INVALID_ARG on NULL.
 */
esp_err_t bldc_nidec24h_get_telemetry(bldc_nidec24h_handle_t dev, bldc_telemetry_t *telemetry);

/**
 * @brief Pure math helper: compute rate-limited speed setpoint (host-testable).
 *
 * @param[in] target_rpm Desired target speed [RPM].
 * @param[in] current_rpm Current active speed [RPM].
 * @param[in] max_slew_rate Maximum allowable speed change rate [RPM/s].
 * @param[in] dt_s Elapsed time since last update [s].
 * @param[out] out_rate_limited True if command was rate-limited.
 * @return float Slew-rate-limited speed [RPM].
 */
float bldc_nidec24h_slew_limit(float target_rpm,
                               float current_rpm,
                               float max_slew_rate,
                               float dt_s,
                               bool *out_rate_limited);

/**
 * @brief Governed controlled deceleration to stop before applying active brake.
 *
 * Slew-rates down the commanded RPM towards zero at the maximum allowable slew rate.
 * Once absolute commanded RPM drops below min_rpm_threshold, engages electronic brake.
 *
 * @param[in]  dev Initialized motor driver handle.
 * @param[in]  min_rpm_threshold Speed below which hardware brake is applied [RPM].
 * @param[out] out_stopped True if motor has fully stopped and brake is engaged.
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t bldc_nidec24h_controlled_stop(bldc_nidec24h_handle_t dev, float min_rpm_threshold, bool *out_stopped);

/**
 * @brief Anti-stall breakout boost pulse for direct-drive low-speed startup.
 *
 * Injects a momentary boost duty to overcome static friction and wheel scrub on asphalt.
 *
 * @param[in] dev Initialized motor driver handle.
 * @param[in] boost_rpm_delta Momentary boost to add to internal duty/setpoint [RPM].
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t bldc_nidec24h_breakout_boost(bldc_nidec24h_handle_t dev, float boost_rpm_delta);

#ifdef __cplusplus
}
#endif

/** @} */

