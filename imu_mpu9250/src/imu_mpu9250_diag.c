/**
 * @file imu_mpu9250_diag.c
 * @brief Telemetry, bus diagnostics, and recovery routines for MPU9250.
 */

#include "imu_mpu9250.h"
#include "imu_mpu9250_priv.h"

#if defined(ESP_PLATFORM)
#include "esp_log.h"
#include "driver/i2c_master.h"
static const char *TAG = "imu_mpu9250_diag";
#endif

esp_err_t imu_mpu9250_get_telemetry(imu_mpu9250_handle_t dev, imu_mpu9250_telemetry_t *telemetry)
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

esp_err_t imu_mpu9250_bus_recover(imu_mpu9250_handle_t dev)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    dev->telemetry.bus_recovery_count++;

#if defined(ESP_PLATFORM)
    ESP_LOGW(TAG, "Executing I2C bus recovery (recovery count: %lu)", (unsigned long)dev->telemetry.bus_recovery_count);
    esp_err_t err = i2c_master_bus_reset(dev->bus_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C bus reset failed: %d", err);
        return err;
    }
    dev->telemetry.consecutive_failures = 0;
#endif

    return ESP_OK;
}
