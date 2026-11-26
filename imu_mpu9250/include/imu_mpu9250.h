/**
 * @file imu_mpu9250.h
 * @brief Production-ready driver for MPU9250 9-DOF IMU with Two-Tier Calibration.
 * @defgroup sensor_imu_mpu9250 MPU9250 IMU Driver
 * @{
 *
 * Implements:
 *   - Full kinematics: 3-axis Accel, 3-axis Gyro, 3-axis Mag (AK8963), and internal Temperature.
 *   - Two-Tier Data Extraction Architecture:
 *       Tier 1: imu_mpu9250_read_raw() -> Pure ADC integers.
 *       Tier 2: imu_mpu9250_read_calibrated() -> SI units with thermal drift compensation.
 *   - Bus diagnostics, recovery counter, and automatic I2C timeout recovery.
 */

#pragma once

#include "imu_mpu9250_types.h"
#include <stddef.h>

#if defined(ESP_PLATFORM)
#include "esp_err.h"
#include "driver/i2c_master.h"
#else
typedef int32_t esp_err_t;
#ifndef ESP_OK
#define ESP_OK                   0
#endif
#ifndef ESP_FAIL
#define ESP_FAIL                -1
#endif
#ifndef ESP_ERR_NO_MEM
#define ESP_ERR_NO_MEM          0x101
#endif
#ifndef ESP_ERR_INVALID_ARG
#define ESP_ERR_INVALID_ARG     0x102
#endif
#ifndef ESP_ERR_INVALID_STATE
#define ESP_ERR_INVALID_STATE   0x103
#endif
#ifndef ESP_ERR_TIMEOUT
#define ESP_ERR_TIMEOUT         0x107
#endif
typedef void* i2c_master_bus_handle_t;
typedef void* i2c_master_dev_handle_t;
#endif

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Configuration structure for MPU9250 driver.
 */
typedef struct {
    i2c_master_bus_handle_t i2c_bus;     /**< ESP-IDF v6 I2C master bus handle */
    uint8_t mpu_i2c_addr;                /**< MPU9250 I2C address (0x68 or 0x69) */
    imu_mpu9250_accel_fs_t accel_fs;     /**< Full-scale accelerometer range */
    imu_mpu9250_gyro_fs_t gyro_fs;       /**< Full-scale gyroscope range */
    uint32_t timeout_ms;                 /**< I2C transaction timeout in milliseconds */
    imu_mpu9250_calib_params_t calib;    /**< Initial calibration parameters */
} imu_mpu9250_config_t;

/**
 * @brief Handle representing an MPU9250 driver instance.
 */
typedef struct imu_mpu9250_t *imu_mpu9250_handle_t;

/**
 * @brief Initialize MPU9250 device, configure registers, and enable AK8963 bypass.
 *
 * @param[in]  config Pointer to driver configuration.
 * @param[out] ret_handle Pointer to store returned driver handle.
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t imu_mpu9250_init(const imu_mpu9250_config_t *config, imu_mpu9250_handle_t *ret_handle);

/**
 * @brief Deinitialize MPU9250 driver and release allocated memory.
 *
 * @param[in] dev Initialized IMU driver handle.
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t imu_mpu9250_deinit(imu_mpu9250_handle_t dev);

/**
 * @brief Tier 1: Read raw 16-bit ADC values for Accel, Gyro, Mag, and Temperature.
 *
 * Fast read path directly retrieving hardware register values.
 *
 * @param[in]  dev Initialized IMU driver handle.
 * @param[out] raw_data Pointer to store raw measurements.
 * @return esp_err_t ESP_OK on success, or error code on communication failure.
 */
esp_err_t imu_mpu9250_read_raw(imu_mpu9250_handle_t dev, imu_mpu9250_raw_data_t *raw_data);

/**
 * @brief Tier 2: Read calibrated sensor values in SI units with internal thermal compensation.
 *
 * Converts raw readings to [m/s^2], [rad/s], [uT], and [degC]. Automatically computes
 * gyroscope zero-rate offset adjustments using internal die temperature.
 *
 * @param[in]  dev Initialized IMU driver handle.
 * @param[out] calib_data Pointer to store calibrated measurements.
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t imu_mpu9250_read_calibrated(imu_mpu9250_handle_t dev, imu_mpu9250_calib_data_t *calib_data);

/**
 * @brief Set or update runtime calibration parameters.
 *
 * @param[in] dev Initialized IMU driver handle.
 * @param[in] params Pointer to new calibration parameters.
 * @return esp_err_t ESP_OK on success, ESP_ERR_INVALID_ARG on NULL.
 */
esp_err_t imu_mpu9250_set_calibration(imu_mpu9250_handle_t dev, const imu_mpu9250_calib_params_t *params);

/**
 * @brief Retrieve current calibration parameters.
 *
 * @param[in]  dev Initialized IMU driver handle.
 * @param[out] params Pointer to store calibration parameters.
 * @return esp_err_t ESP_OK on success, ESP_ERR_INVALID_ARG on NULL.
 */
esp_err_t imu_mpu9250_get_calibration(imu_mpu9250_handle_t dev, imu_mpu9250_calib_params_t *params);

/**
 * @brief Retrieve hardware diagnostics and bus health telemetry.
 *
 * @param[in]  dev Initialized IMU driver handle.
 * @param[out] telemetry Pointer to store telemetry structure.
 * @return esp_err_t ESP_OK on success, ESP_ERR_INVALID_ARG on NULL.
 */
esp_err_t imu_mpu9250_get_telemetry(imu_mpu9250_handle_t dev, imu_mpu9250_telemetry_t *telemetry);

/**
 * @brief Execute I2C bus recovery routine when bus locks or consecutive timeouts occur.
 *
 * @param[in] dev Initialized IMU driver handle.
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t imu_mpu9250_bus_recover(imu_mpu9250_handle_t dev);

/**
 * @brief Pure mathematical conversion from raw to calibrated data (host-testable).
 *
 * @param[in]  params Calibration parameters.
 * @param[in]  raw Raw data input.
 * @param[out] calib Calibrated data output.
 * @param[in]  accel_fs Accelerometer full-scale setting.
 * @param[in]  gyro_fs Gyroscope full-scale setting.
 * @return esp_err_t ESP_OK on success, ESP_ERR_INVALID_ARG on error.
 */
esp_err_t imu_mpu9250_raw_to_calibrated(const imu_mpu9250_calib_params_t *params,
                                        const imu_mpu9250_raw_data_t *raw,
                                        imu_mpu9250_calib_data_t *calib,
                                        imu_mpu9250_accel_fs_t accel_fs,
                                        imu_mpu9250_gyro_fs_t gyro_fs);

/**
 * @brief Align AK8963 magnetometer die coordinates to the MPU-9250 package reference frame (F_pkg).
 *
 * Physical Die Orientation vs Package Frame:
 *   InvenSense MPU-9250 integrates two silicon dies inside a single 3x3 mm QFN package:
 *     - MPU-6500 (3-axis Accelerometer + 3-axis Gyroscope)
 *     - AK8963 (3-axis Magnetometer by Asahi Kasei)
 *   Per MPU-9250 Product Specification (Section 9.1 "Orientation of Axes"):
 *   The AK8963 die is physically rotated 90 degrees and inverted along the vertical axis
 *   relative to the MPU-6500 die:
 *     X_package = +Y_ak8963
 *     Y_package = +X_ak8963
 *     Z_package = -Z_ak8963
 *
 * Coordinate Convention & Normal Reaction:
 *   - Package Frame (F_pkg, serigraphy UP):
 *       Ground normal reaction force points UP (+Z_pkg), reading +g (+9.81 m/s^2) at rest.
 *   - Chassis Body Frame (F_body, NED convention: X=Forward, Y=Right, Z=Down):
 *       Ground normal reaction force points UP (-Z_body), reading -g (-9.81 m/s^2) at rest.
 *   - Adaptation Layer:
 *       Software maps F_pkg to F_body (NED). Beyond this layer, downstream algorithms
 *       (Madgwick AHRS, ZUPT, collision supervisor) operate strictly in Chassis NED,
 *       completely decoupled from the IMU physical orientation.
 *
 * @param[in]  ak_mag   3D magnetic flux vector in raw AK8963 die frame [uT or LSB].
 * @param[out] pkg_mag  3D magnetic flux vector aligned to MPU-9250 package frame [X_pkg, Y_pkg, Z_pkg].
 */
void imu_mpu9250_align_ak8963_to_package(const float ak_mag[3], float pkg_mag[3]);

/**
 * @brief Execute stationary static calibration on deployment (Tier 1).
 *
 * Requirements & Operational Limits:
 *   - Vehicle MUST remain parked and completely stationary on approximately level ground.
 *   - Averages samples over 'duration_ms' (recommended 3000 to 5000 ms).
 *   - Recalibrates gyroscope 3-axis zero-rate bias (bgx, bgy, bgz) [rad/s].
 *   - Recalibrates accelerometer horizontal level trim (bax, bay to 0, baz to 1g) [m/s^2].
 *   - Zero vehicle movement required. Safe for large vehicles and heavy chassis.
 *
 * @param[in]  dev Initialized IMU driver handle.
 * @param[in]  duration_ms Duration of stationary sampling in milliseconds.
 * @param[out] out_calib Optional pointer to receive updated calibration parameters (nullable).
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t imu_mpu9250_calibrate_static(imu_mpu9250_handle_t dev, uint32_t duration_ms, imu_mpu9250_calib_params_t *out_calib);

/**
 * @brief Begin streaming 360-degree magnetometer field calibration (Tier 2).
 *
 * @param[in]  dev Initialized IMU driver handle.
 * @param[out] state Pointer to caller-allocated mag calibration state.
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t imu_mpu9250_calibrate_mag_start(imu_mpu9250_handle_t dev, imu_mpu9250_mag_calib_state_t *state);

/**
 * @brief Ingest a magnetometer sample into the active calibration state.
 *
 * @param[in]  dev Initialized IMU driver handle.
 * @param[in,out] state Pointer to active mag calibration state.
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t imu_mpu9250_calibrate_mag_update(imu_mpu9250_handle_t dev, imu_mpu9250_mag_calib_state_t *state);

/**
 * @brief Conclude 360-degree magnetometer calibration and apply hard-iron offsets.
 *
 * @param[in]  dev Initialized IMU driver handle.
 * @param[in,out] state Pointer to active mag calibration state.
 * @param[out] out_calib Optional pointer to receive updated calibration parameters (nullable).
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t imu_mpu9250_calibrate_mag_finish(imu_mpu9250_handle_t dev, imu_mpu9250_mag_calib_state_t *state, imu_mpu9250_calib_params_t *out_calib);

#ifdef __cplusplus
}
#endif

/** @} */
