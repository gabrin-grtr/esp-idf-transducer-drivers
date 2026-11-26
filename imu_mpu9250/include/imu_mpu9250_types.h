/**
 * @file imu_mpu9250_types.h
 * @brief Local isolated payload structures and configurations for MPU9250.
 *
 * Implements strict Adapter Pattern: flat, independent data structures.
 * Zero dependency on global vehicle structures.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Accelerometer full-scale range options.
 */
typedef enum {
    IMU_MPU9250_ACCEL_FS_2G  = 0, /**< +/- 2g  (16384 LSB/g) */
    IMU_MPU9250_ACCEL_FS_4G  = 1, /**< +/- 4g  (8192 LSB/g) */
    IMU_MPU9250_ACCEL_FS_8G  = 2, /**< +/- 8g  (4096 LSB/g) */
    IMU_MPU9250_ACCEL_FS_16G = 3  /**< +/- 16g (2048 LSB/g) */
} imu_mpu9250_accel_fs_t;

/**
 * @brief Gyroscope full-scale range options.
 */
typedef enum {
    IMU_MPU9250_GYRO_FS_250DPS  = 0, /**< +/- 250 deg/s  (131 LSB/(deg/s)) */
    IMU_MPU9250_GYRO_FS_500DPS  = 1, /**< +/- 500 deg/s  (65.5 LSB/(deg/s)) */
    IMU_MPU9250_GYRO_FS_1000DPS = 2, /**< +/- 1000 deg/s (32.8 LSB/(deg/s)) */
    IMU_MPU9250_GYRO_FS_2000DPS = 3  /**< +/- 2000 deg/s (16.4 LSB/(deg/s)) */
} imu_mpu9250_gyro_fs_t;

/**
 * @brief Tier 1: Raw 16-bit unadulterated sensor readings.
 */
typedef struct {
    int16_t accel_raw[3];     /**< Raw accelerometer [X, Y, Z] */
    int16_t gyro_raw[3];      /**< Raw gyroscope [X, Y, Z] */
    int16_t mag_raw[3];       /**< Raw magnetometer [X, Y, Z] */
    int16_t temp_raw;         /**< Raw internal die temperature */
    uint64_t timestamp_us;    /**< Microsecond capture timestamp */
} imu_mpu9250_raw_data_t;

/**
 * @brief Tier 2: Calibrated sensor data in standard SI units.
 */
typedef struct {
    float accel_mps2[3];      /**< Calibrated linear acceleration [m/s^2] in X, Y, Z */
    float gyro_radps[3];      /**< Calibrated angular velocity [rad/s] in X, Y, Z */
    float mag_ut[3];          /**< Calibrated magnetic flux density [uT] in X, Y, Z */
    float temperature_deg_c;  /**< Internal sensor die temperature [degC] */
    uint64_t timestamp_us;    /**< Microsecond capture timestamp */
} imu_mpu9250_calib_data_t;

/**
 * @brief Calibration parameters for offset, sensitivity, and thermal compensation.
 */
typedef struct {
    /* Accelerometer calibration */
    float accel_bias_mps2[3];         /**< Zero-g bias offset [m/s^2] */
    float accel_scale[3];             /**< Sensitivity scale correction factors (nominally 1.0) */

    /* Gyroscope calibration & thermal drift */
    float gyro_bias_radps[3];         /**< Zero-rate bias offset at ref temperature [rad/s] */
    float gyro_thermal_coeff[3];      /**< Thermal drift coefficient [rad/s / degC] */
    float temp_ref_deg_c;             /**< Reference temperature for thermal compensation [degC] */

    /* Magnetometer hard & soft iron calibration */
    float mag_hard_iron_bias_ut[3];   /**< Hard-iron bias offset [uT] */
    float mag_soft_iron_scale[3];     /**< Soft-iron scale factors (nominally 1.0) */
} imu_mpu9250_calib_params_t;

/**
 * @brief Hardware health diagnostics and telemetry.
 */
typedef struct {
    bool is_connected;                /**< Bus communication active */
    uint8_t mpu_who_am_i;             /**< MPU9250 WHO_AM_I register value (expected 0x71 or 0x73) */
    uint8_t mag_who_am_i;             /**< AK8963 WHO_AM_I register value (expected 0x48) */
    uint32_t i2c_error_count;         /**< Number of failed I2C transactions */
    uint32_t bus_recovery_count;      /**< Number of bus recovery resets triggered */
    uint32_t total_samples_read;      /**< Total successful samples read */
    uint32_t consecutive_failures;    /**< Current consecutive failure count */
} imu_mpu9250_telemetry_t;

/**
 * @brief State structure for streaming 360-degree magnetometer field calibration.
 */
typedef struct {
    float mag_min[3];                 /**< Minimum raw readings observed during rotation [uT] */
    float mag_max[3];                 /**< Maximum raw readings observed during rotation [uT] */
    uint32_t sample_count;            /**< Number of samples accumulated */
    bool is_active;                   /**< True if calibration routine is currently running */
} imu_mpu9250_mag_calib_state_t;

#ifdef __cplusplus
}
#endif

