/**
 * @file gnss_ublox_neo6m.h
 * @brief Production-ready driver for u-blox NEO-6M GNSS Receiver via I2C (DDC).
 * @defgroup sensor_gnss_ublox GNSS Receiver Driver
 * @{
 *
 * Implements:
 *   - Native I2C (DDC) communication at default address 0x42.
 *   - Dual-protocol parser: UBX binary (NAV-POSLLH, NAV-SOL, NAV-VELNED, NAV-SVINFO)
 *     and NMEA 0183 ($GPGGA, $GPRMC, $GPGSV).
 *   - 4-State Operational FSM:
 *       1. SCANNING_SATELLITES (Evaluating C/N0 dBHz vs threshold)
 *       2. CONNECTING (Network negotiation & satellite acquisition)
 *       3. STREAMING (Valid navigation solution streaming)
 *       4. MOMENTARY_DISCONNECT (Temporary signal degradation / lost fix)
 *   - ESP-IDF standard opaque handle architecture.
 */

#pragma once

#include "gnss_ublox_types.h"
#include "gnss_transport.h"
#include <stddef.h>

#if defined(ESP_PLATFORM)
#include "esp_err.h"
#include "driver/i2c_master.h"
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
#ifndef ESP_ERR_NOT_FOUND
#define ESP_ERR_NOT_FOUND 0x105
#endif
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define GNSS_NMEA_LINE_MAX 128
#define GNSS_UBLOX_DEFAULT_I2C_ADDR 0x42
#define GNSS_UBLOX_DEFAULT_I2C_SPEED 100000

/**
 * @brief Configuration structure for GNSS u-blox driver.
 */
typedef struct {
#if defined(ESP_PLATFORM)
    i2c_master_bus_handle_t i2c_bus;      /**< ESP-IDF I2C master bus handle */
#endif
    uint8_t device_address;               /**< 7-bit I2C address (nominally 0x42, 0 defaults to 0x42) */
    uint32_t scl_speed_hz;                /**< I2C clock frequency [Hz] (nominally 100000, 0 defaults to 100000) */
    float min_cn0_threshold_dbhz;         /**< Minimum carrier-to-noise ratio to advance state [dBHz] (nominally 25.0) */
    uint8_t min_satellites_threshold;     /**< Minimum satellites with admissible C/N0 (nominally 4) */
    uint32_t disconnect_timeout_ms;       /**< Inactivity timeout to enter MOMENTARY_DISCONNECT [ms] (nominally 3000) */
    gnss_transport_t transport;           /**< Optional custom transport interface (used for host unit tests) */
} gnss_ublox_config_t;

/**
 * @brief Opaque handle representing a GNSS u-blox driver instance.
 */
typedef struct gnss_ublox_neo6m_t *gnss_ublox_handle_t;

/**
 * @brief Initialize GNSS receiver driver.
 *
 * @param[in]  config Pointer to driver configuration.
 * @param[out] ret_dev Pointer to store returned driver handle.
 * @return esp_err_t ESP_OK on success, ESP_ERR_INVALID_ARG on error.
 */
esp_err_t gnss_ublox_init(const gnss_ublox_config_t *config, gnss_ublox_handle_t *ret_dev);

/**
 * @brief Release resources allocated by gnss_ublox_init.
 *
 * @param[in] dev Initialized GNSS driver handle.
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t gnss_ublox_deinit(gnss_ublox_handle_t dev);

/**
 * @brief Poll hardware transport, ingest byte stream, parse messages, and update FSM.
 *
 * @param[in] dev Initialized GNSS driver handle.
 * @param[in] timeout_ms Read timeout in milliseconds.
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t gnss_ublox_poll(gnss_ublox_handle_t dev, uint32_t timeout_ms);

/**
 * @brief Feed a single byte into the decoupled stream parser (host-testable).
 *
 * @param[in] dev Initialized GNSS driver handle.
 * @param[in] byte Incoming serial byte.
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t gnss_ublox_feed_byte(gnss_ublox_handle_t dev, uint8_t byte);

/**
 * @brief Parse a raw buffer containing UBX binary frames and/or NMEA lines.
 *
 * @param[in] dev Initialized GNSS driver handle.
 * @param[in] buffer Pointer to incoming data bytes.
 * @param[in] length Number of bytes in buffer.
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t gnss_ublox_parse_buffer(gnss_ublox_handle_t dev, const uint8_t *buffer, size_t length);

/**
 * @brief Retrieve current navigation telemetry.
 *
 * @param[in]  dev Initialized GNSS driver handle.
 * @param[out] telemetry Pointer to store telemetry.
 * @return esp_err_t ESP_OK on success, ESP_ERR_INVALID_ARG on NULL.
 */
esp_err_t gnss_ublox_get_telemetry(gnss_ublox_handle_t dev, gnss_telemetry_t *telemetry);

/**
 * @brief Retrieve current operational FSM state.
 *
 * @param[in]  dev Initialized GNSS driver handle.
 * @param[out] state Pointer to store FSM state.
 * @return esp_err_t ESP_OK on success, ESP_ERR_INVALID_ARG on NULL.
 */
esp_err_t gnss_ublox_get_state(gnss_ublox_handle_t dev, gnss_state_t *state);

/**
 * @brief Retrieve current data quality indicator.
 *
 * @param[in] dev Initialized GNSS driver handle.
 * @return gnss_data_quality_t Current quality level (GNSS_QUALITY_INVALID if dev is NULL or uninitialized).
 */
gnss_data_quality_t gnss_ublox_get_quality(gnss_ublox_handle_t dev);

/**
 * @brief Check if current latitude and longitude are valid coordinates.
 *
 * @param[in] dev Initialized GNSS driver handle.
 * @return bool True if position is valid, false otherwise.
 */
bool gnss_ublox_is_position_valid(gnss_ublox_handle_t dev);

/**
 * @brief Check if current ground speed reading is valid.
 *
 * @param[in] dev Initialized GNSS driver handle.
 * @return bool True if speed is valid, false if uninitialized / invalid.
 */
bool gnss_ublox_is_speed_valid(gnss_ublox_handle_t dev);

/**
 * @brief Check if the overall navigation solution fix is valid.
 *
 * @param[in] dev Initialized GNSS driver handle.
 * @return bool True if fix_type is 2D, 3D, or DGPS and marked valid.
 */
bool gnss_ublox_is_fix_valid(gnss_ublox_handle_t dev);

#ifdef __cplusplus
}
#endif

/** @} */
