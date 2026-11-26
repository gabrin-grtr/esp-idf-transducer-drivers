/**
 * @file imu_mpu9250_calib.c
 * @brief Tier 2 Calibration Layer and Thermal Compensation for MPU9250.
 */

#include "imu_mpu9250.h"
#include "imu_mpu9250_priv.h"
#include <string.h>

#define AK8963_UT_PER_LSB 0.15f /* 16-bit mode: 0.15 uT / LSB */

esp_err_t imu_mpu9250_raw_to_calibrated(const imu_mpu9250_calib_params_t *params,
                                        const imu_mpu9250_raw_data_t *raw,
                                        imu_mpu9250_calib_data_t *calib,
                                        imu_mpu9250_accel_fs_t accel_fs,
                                        imu_mpu9250_gyro_fs_t gyro_fs)
{
    if (params == NULL || raw == NULL || calib == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    /* Compute sensitivities */
    float lsb_per_g = 16384.0f;
    if (accel_fs == IMU_MPU9250_ACCEL_FS_4G)  lsb_per_g = 8192.0f;
    if (accel_fs == IMU_MPU9250_ACCEL_FS_8G)  lsb_per_g = 4096.0f;
    if (accel_fs == IMU_MPU9250_ACCEL_FS_16G) lsb_per_g = 2048.0f;
    const float accel_sens = lsb_per_g / 9.80665f;

    float lsb_per_degps = 131.0f;
    if (gyro_fs == IMU_MPU9250_GYRO_FS_500DPS)  lsb_per_degps = 65.5f;
    if (gyro_fs == IMU_MPU9250_GYRO_FS_1000DPS) lsb_per_degps = 32.8f;
    if (gyro_fs == IMU_MPU9250_GYRO_FS_2000DPS) lsb_per_degps = 16.4f;
    const float gyro_sens = lsb_per_degps / 0.017453292519943295f;

    /* 1. Internal die temperature: T_degC = (TEMP_OUT / 333.87) + 21.0 */
    const float temp_deg_c = ((float)raw->temp_raw / 333.87f) + 21.0f;
    calib->temperature_deg_c = temp_deg_c;
    calib->timestamp_us = raw->timestamp_us;

    /* 2. Linear acceleration [m/s^2] */
    for (int i = 0; i < 3; ++i) {
        const float raw_scaled = (float)raw->accel_raw[i] / accel_sens;
        const float scale = (params->accel_scale[i] != 0.0f) ? params->accel_scale[i] : 1.0f;
        calib->accel_mps2[i] = (raw_scaled - params->accel_bias_mps2[i]) * scale;
    }

    /* 3. Angular velocity with internal thermal drift compensation [rad/s] */
    const float temp_delta = temp_deg_c - params->temp_ref_deg_c;
    for (int i = 0; i < 3; ++i) {
        const float raw_scaled = (float)raw->gyro_raw[i] / gyro_sens;
        const float thermal_bias = params->gyro_bias_radps[i] + (params->gyro_thermal_coeff[i] * temp_delta);
        calib->gyro_radps[i] = raw_scaled - thermal_bias;
    }

    /* 4. Magnetic flux density [uT] (in raw AK8963 die frame) */
    for (int i = 0; i < 3; ++i) {
        const float mag_ut_raw = (float)raw->mag_raw[i] * AK8963_UT_PER_LSB;
        const float soft_scale = (params->mag_soft_iron_scale[i] != 0.0f) ? params->mag_soft_iron_scale[i] : 1.0f;
        calib->mag_ut[i] = (mag_ut_raw - params->mag_hard_iron_bias_ut[i]) * soft_scale;
    }

    return ESP_OK;
}

void imu_mpu9250_align_ak8963_to_package(const float ak_mag[3], float pkg_mag[3])
{
    if (ak_mag == NULL || pkg_mag == NULL) {
        return;
    }

    /* InvenSense MPU-9250 Product Specification Section 9.1:
     * Orientation of AK8963 silicon die relative to MPU-6500 package:
     *   X_package = +Y_ak8963
     *   Y_package = +X_ak8963
     *   Z_package = -Z_ak8963
     * Uses local variables to safely support in-place remapping (ak_mag == pkg_mag).
     */
    const float y_ak = ak_mag[1];
    const float x_ak = ak_mag[0];
    const float z_ak = ak_mag[2];

    pkg_mag[0] = y_ak;
    pkg_mag[1] = x_ak;
    pkg_mag[2] = -z_ak;
}

esp_err_t imu_mpu9250_read_calibrated(imu_mpu9250_handle_t dev, imu_mpu9250_calib_data_t *calib_data)
{
    if (dev == NULL || calib_data == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    imu_mpu9250_raw_data_t raw;
    esp_err_t err = imu_mpu9250_read_raw(dev, &raw);
    if (err != ESP_OK) {
        return err;
    }

    return imu_mpu9250_raw_to_calibrated(&dev->calib, &raw, calib_data, dev->accel_fs, dev->gyro_fs);
}

esp_err_t imu_mpu9250_set_calibration(imu_mpu9250_handle_t dev, const imu_mpu9250_calib_params_t *params)
{
    if (dev == NULL || params == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    dev->calib = *params;
    return ESP_OK;
}

esp_err_t imu_mpu9250_get_calibration(imu_mpu9250_handle_t dev, imu_mpu9250_calib_params_t *params)
{
    if (dev == NULL || params == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    *params = dev->calib;
    return ESP_OK;
}

#if defined(ESP_PLATFORM)
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#endif

esp_err_t imu_mpu9250_calibrate_static(imu_mpu9250_handle_t dev, uint32_t duration_ms, imu_mpu9250_calib_params_t *out_calib)
{
    if (dev == NULL || duration_ms < 500) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    /* Compute sensitivities for raw conversion */
    float lsb_per_g = 16384.0f;
    if (dev->accel_fs == IMU_MPU9250_ACCEL_FS_4G)  lsb_per_g = 8192.0f;
    if (dev->accel_fs == IMU_MPU9250_ACCEL_FS_8G)  lsb_per_g = 4096.0f;
    if (dev->accel_fs == IMU_MPU9250_ACCEL_FS_16G) lsb_per_g = 2048.0f;
    const float accel_sens = lsb_per_g / 9.80665f;

    float lsb_per_degps = 131.0f;
    if (dev->gyro_fs == IMU_MPU9250_GYRO_FS_500DPS)  lsb_per_degps = 65.5f;
    if (dev->gyro_fs == IMU_MPU9250_GYRO_FS_1000DPS) lsb_per_degps = 32.8f;
    if (dev->gyro_fs == IMU_MPU9250_GYRO_FS_2000DPS) lsb_per_degps = 16.4f;
    const float gyro_sens = lsb_per_degps / 0.017453292519943295f;

    double accel_sum[3] = {0.0, 0.0, 0.0};
    double gyro_sum[3]  = {0.0, 0.0, 0.0};
    double temp_sum     = 0.0;
    uint32_t samples    = 0;

    const uint32_t sample_interval_ms = 10;
    const uint32_t target_samples = duration_ms / sample_interval_ms;

    for (uint32_t i = 0; i < target_samples; ++i) {
        imu_mpu9250_raw_data_t raw;
        esp_err_t err = imu_mpu9250_read_raw(dev, &raw);
        if (err == ESP_OK) {
            for (int j = 0; j < 3; ++j) {
                accel_sum[j] += (double)raw.accel_raw[j] / (double)accel_sens;
                gyro_sum[j]  += (double)raw.gyro_raw[j] / (double)gyro_sens;
            }
            temp_sum += ((double)raw.temp_raw / 333.87) + 21.0;
            samples++;
        }
#if defined(ESP_PLATFORM)
        vTaskDelay(pdMS_TO_TICKS(sample_interval_ms));
#endif
    }

    if (samples == 0) {
        return ESP_FAIL;
    }

    const double inv_n = 1.0 / (double)samples;
    const float avg_temp = (float)(temp_sum * inv_n);

    /* Update gyro zero-rate bias at current temperature */
    for (int j = 0; j < 3; ++j) {
        dev->calib.gyro_bias_radps[j] = (float)(gyro_sum[j] * inv_n);
    }
    dev->calib.temp_ref_deg_c = avg_temp;

    /* Update accel horizontal trim (level vehicle: ax=0, ay=0, az=+/-1g) */
    dev->calib.accel_bias_mps2[0] = (float)(accel_sum[0] * inv_n);
    dev->calib.accel_bias_mps2[1] = (float)(accel_sum[1] * inv_n);
    const float az_avg = (float)(accel_sum[2] * inv_n);
    if (az_avg >= 0.0f) {
        dev->calib.accel_bias_mps2[2] = az_avg - 9.80665f;
    } else {
        dev->calib.accel_bias_mps2[2] = az_avg + 9.80665f;
    }

    if (out_calib != NULL) {
        *out_calib = dev->calib;
    }

    return ESP_OK;
}

esp_err_t imu_mpu9250_calibrate_mag_start(imu_mpu9250_handle_t dev, imu_mpu9250_mag_calib_state_t *state)
{
    if (dev == NULL || state == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    for (int i = 0; i < 3; ++i) {
        state->mag_min[i] = 1e6f;
        state->mag_max[i] = -1e6f;
    }
    state->sample_count = 0;
    state->is_active = true;

    return ESP_OK;
}

esp_err_t imu_mpu9250_calibrate_mag_update(imu_mpu9250_handle_t dev, imu_mpu9250_mag_calib_state_t *state)
{
    if (dev == NULL || state == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!state->is_active) {
        return ESP_ERR_INVALID_STATE;
    }

    imu_mpu9250_raw_data_t raw;
    esp_err_t err = imu_mpu9250_read_raw(dev, &raw);
    if (err != ESP_OK) {
        return err;
    }

    for (int i = 0; i < 3; ++i) {
        const float val_ut = (float)raw.mag_raw[i] * AK8963_UT_PER_LSB;
        if (val_ut < state->mag_min[i]) state->mag_min[i] = val_ut;
        if (val_ut > state->mag_max[i]) state->mag_max[i] = val_ut;
    }
    state->sample_count++;

    return ESP_OK;
}

esp_err_t imu_mpu9250_calibrate_mag_finish(imu_mpu9250_handle_t dev, imu_mpu9250_mag_calib_state_t *state, imu_mpu9250_calib_params_t *out_calib)
{
    if (dev == NULL || state == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!state->is_active || state->sample_count < 20) {
        return ESP_ERR_INVALID_STATE;
    }

    /* Compute hard-iron offsets (midpoint of min and max) */
    float delta[3];
    float sum_delta = 0.0f;
    for (int i = 0; i < 3; ++i) {
        dev->calib.mag_hard_iron_bias_ut[i] = 0.5f * (state->mag_max[i] + state->mag_min[i]);
        delta[i] = 0.5f * (state->mag_max[i] - state->mag_min[i]);
        sum_delta += delta[i];
    }

    /* Compute soft-iron scaling factors */
    const float avg_delta = sum_delta / 3.0f;
    for (int i = 0; i < 3; ++i) {
        if (delta[i] > 1.0f) {
            dev->calib.mag_soft_iron_scale[i] = avg_delta / delta[i];
        } else {
            dev->calib.mag_soft_iron_scale[i] = 1.0f;
        }
    }

    state->is_active = false;

    if (out_calib != NULL) {
        *out_calib = dev->calib;
    }

    return ESP_OK;
}

