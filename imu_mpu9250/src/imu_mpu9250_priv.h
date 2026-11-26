/**
 * @file imu_mpu9250_priv.h
 * @brief Internal concrete structure definition for MPU9250 IMU Driver.
 */

#pragma once

#include "imu_mpu9250.h"

struct imu_mpu9250_t {
    i2c_master_bus_handle_t bus_handle;
    i2c_master_dev_handle_t mpu_dev_handle;
    i2c_master_dev_handle_t mag_dev_handle;

    uint8_t mpu_addr;
    imu_mpu9250_accel_fs_t accel_fs;
    imu_mpu9250_gyro_fs_t gyro_fs;
    uint32_t timeout_ms;

    float accel_sensitivity;             /**< LSB / (m/s^2) */
    float gyro_sensitivity;              /**< LSB / (rad/s) */

    imu_mpu9250_calib_params_t calib;
    imu_mpu9250_telemetry_t telemetry;

    bool is_initialized;
};

