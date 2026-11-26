/**
 * @file sonar_ultrasonic.h
 * @brief Production-ready driver for Ultrasonic Distance Sensors (HC-SR04 / generic pulse-based).
 * @defgroup sensor_sonar Ultrasonic Sensor Driver
 * @{
 *
 * Implements:
 *   - Pulse-width echo timing with microsecond precision.
 *   - Distance calculation in SI units [m].
 *   - Ambient temperature speed of sound compensation: v = 331.3 + 0.606 * T [m/s].
 *   - Hardware timeout protection and range clamping.
 */

#pragma once

#include "sonar_ultrasonic_types.h"

#if defined(ESP_PLATFORM)
#include "esp_err.h"
#include "driver/gpio.h"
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
#ifndef ESP_ERR_TIMEOUT
#define ESP_ERR_TIMEOUT 0x107
#endif
typedef int gpio_num_t;
#endif

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Configuration structure for ultrasonic sensor.
 */
typedef struct {
    gpio_num_t trigger_gpio;      /**< Trigger output pin */
    gpio_num_t echo_gpio;         /**< Echo input pin */
    float min_range_m;            /**< Minimum valid distance [m] (e.g. 0.02 m) */
    float max_range_m;            /**< Maximum valid distance [m] (e.g. 4.0 m) */
    float ambient_temp_c;         /**< Ambient temperature for sound speed compensation [degC] */
    uint32_t echo_timeout_us;     /**< Maximum timeout waiting for echo pulse [us] */
} sonar_ultrasonic_config_t;

/**
 * @brief Handle representing an ultrasonic sensor instance.
 */
typedef struct sonar_ultrasonic_t *sonar_ultrasonic_handle_t;

/**
 * @brief Initialize ultrasonic sensor driver.
 *
 * @param[in]  config Pointer to configuration parameters.
 * @param[out] ret_handle Pointer to store returned driver handle.
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t sonar_ultrasonic_init(const sonar_ultrasonic_config_t *config, sonar_ultrasonic_handle_t *ret_handle);

/**
 * @brief Deinitialize ultrasonic sensor driver and release resources.
 *
 * @param[in] dev Initialized sensor driver handle.
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t sonar_ultrasonic_deinit(sonar_ultrasonic_handle_t dev);

/**
 * @brief Trigger a measurement ping and read distance in meters.
 *
 * Blocks for maximum of echo_timeout_us.
 *
 * @param[in]  dev Initialized sensor driver handle.
 * @param[out] data Pointer to store measurement payload.
 * @return esp_err_t ESP_OK on success, ESP_ERR_TIMEOUT if no echo received.
 */
esp_err_t sonar_ultrasonic_measure(sonar_ultrasonic_handle_t dev, sonar_ultrasonic_data_t *data);

/**
 * @brief Retrieve sensor health telemetry.
 *
 * @param[in]  dev Initialized sensor driver handle.
 * @param[out] telemetry Pointer to store telemetry.
 * @return esp_err_t ESP_OK on success, ESP_ERR_INVALID_ARG on NULL.
 */
esp_err_t sonar_ultrasonic_get_telemetry(sonar_ultrasonic_handle_t dev, sonar_ultrasonic_telemetry_t *telemetry);

/**
 * @brief Pure math helper: convert echo microsecond duration to distance [m].
 *
 * @param[in] echo_us Round-trip echo duration in microseconds.
 * @param[in] speed_of_sound_mps Speed of sound in m/s.
 * @return float Distance in meters.
 */
float sonar_ultrasonic_echo_to_distance_m(uint32_t echo_us, float speed_of_sound_mps);

#ifdef __cplusplus
}
#endif

/** @} */
