/**
 * @file imu_mpu9250_raw.c
 * @brief Tier 1 Hardware Driver and I2C Transport for MPU9250.
 */

#include "imu_mpu9250.h"
#include "imu_mpu9250_priv.h"
#include <string.h>
#include <stdlib.h>

#if defined(ESP_PLATFORM)
#include "freertos/FreeRTOS.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "driver/i2c_master.h"
static const char *TAG = "imu_mpu9250";
#endif

/* MPU9250 Registers */
#define REG_SMPLRT_DIV       0x19
#define REG_CONFIG           0x1A
#define REG_GYRO_CONFIG      0x1B
#define REG_ACCEL_CONFIG     0x1C
#define REG_ACCEL_CONFIG2    0x1D
#define REG_INT_PIN_CFG      0x37
#define REG_ACCEL_XOUT_H     0x3B
#define REG_TEMP_OUT_H       0x41
#define REG_GYRO_XOUT_H      0x43
#define REG_USER_CTRL        0x6A
#define REG_PWR_MGMT_1       0x6B
#define REG_PWR_MGMT_2       0x6C
#define REG_WHO_AM_I         0x75

/* AK8963 Magnetometer Registers */
#define AK8963_I2C_ADDR      0x0C
#define AK8963_REG_WIA       0x00
#define AK8963_REG_HXL       0x03
#define AK8963_REG_CNTL1     0x0A
#define AK8963_REG_CNTL2     0x0B
#define AK8963_MODE_CONT_100 0x16 /* 16-bit, 100Hz continuous */
#define AK8963_RESET         0x01

#define G_TO_MPS2            9.80665f
#define DEG_TO_RAD           0.017453292519943295f

esp_err_t imu_mpu9250_init(const imu_mpu9250_config_t *config, imu_mpu9250_handle_t *ret_handle)
{
    if (config == NULL || ret_handle == NULL) {
#if defined(ESP_PLATFORM)
        ESP_LOGE(TAG, "[INIT] config or ret_handle is NULL");
#endif
        return ESP_ERR_INVALID_ARG;
    }

    struct imu_mpu9250_t *dev = (struct imu_mpu9250_t *)calloc(1, sizeof(struct imu_mpu9250_t));
    if (dev == NULL) {
        return ESP_ERR_NO_MEM;
    }
    dev->bus_handle = config->i2c_bus;
    dev->mpu_addr = config->mpu_i2c_addr ? config->mpu_i2c_addr : 0x68;
    dev->accel_fs = config->accel_fs;
    dev->gyro_fs = config->gyro_fs;
    dev->timeout_ms = config->timeout_ms ? config->timeout_ms : 50;
    dev->calib = config->calib;

    /* Compute sensitivities: LSB per (m/s^2) and LSB per (rad/s) */
    float lsb_per_g = 16384.0f;
    if (dev->accel_fs == IMU_MPU9250_ACCEL_FS_4G)  lsb_per_g = 8192.0f;
    if (dev->accel_fs == IMU_MPU9250_ACCEL_FS_8G)  lsb_per_g = 4096.0f;
    if (dev->accel_fs == IMU_MPU9250_ACCEL_FS_16G) lsb_per_g = 2048.0f;
    dev->accel_sensitivity = lsb_per_g / G_TO_MPS2;

    float lsb_per_degps = 131.0f;
    if (dev->gyro_fs == IMU_MPU9250_GYRO_FS_500DPS)  lsb_per_degps = 65.5f;
    if (dev->gyro_fs == IMU_MPU9250_GYRO_FS_1000DPS) lsb_per_degps = 32.8f;
    if (dev->gyro_fs == IMU_MPU9250_GYRO_FS_2000DPS) lsb_per_degps = 16.4f;
    dev->gyro_sensitivity = lsb_per_degps / DEG_TO_RAD;

#if defined(ESP_PLATFORM)
    ESP_LOGI(TAG, "[INIT] Target MPU9250 addr: 0x%02X, timeout: %lu ms",
             dev->mpu_addr, (unsigned long)dev->timeout_ms);

    /* Probe address on bus first to confirm hardware ACK */
    esp_err_t probe_err = i2c_master_probe(dev->bus_handle, dev->mpu_addr, dev->timeout_ms);
    if (probe_err != ESP_OK) {
        ESP_LOGE(TAG, "[INIT] I2C probe failed at address 0x%02X: %s (0x%x). Device not responding on bus!",
                 dev->mpu_addr, esp_err_to_name(probe_err), probe_err);

        /* Auto-probe alternative address (0x68 vs 0x69) to assist diagnostic */
        uint8_t alt_addr = (dev->mpu_addr == 0x68) ? 0x69 : 0x68;
        if (i2c_master_probe(dev->bus_handle, alt_addr, dev->timeout_ms) == ESP_OK) {
            ESP_LOGW(TAG, "[INIT] NOTE: A device WAS detected at alternative address 0x%02X! Check AD0 pin wiring.", alt_addr);
        }
        return probe_err;
    }

    /* Register MPU9250 I2C device on bus */
    i2c_device_config_t mpu_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = dev->mpu_addr,
        .scl_speed_hz = 400000,
    };
    esp_err_t err = i2c_master_bus_add_device(dev->bus_handle, &mpu_cfg, &dev->mpu_dev_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[INIT] Failed to add MPU9250 device to I2C bus: %s (0x%x)", esp_err_to_name(err), err);
        return err;
    }

    /* Reset device: PWR_MGMT_1 = 0x80 */
    uint8_t reset_cmd[2] = { REG_PWR_MGMT_1, 0x80 };
    err = i2c_master_transmit(dev->mpu_dev_handle, reset_cmd, 2, dev->timeout_ms);
    if (err != ESP_OK) {
        dev->telemetry.i2c_error_count++;
        ESP_LOGE(TAG, "[INIT] Failed to write PWR_MGMT_1 reset (0x80): %s (0x%x)", esp_err_to_name(err), err);
        return err;
    }

    /* Wait for reset to complete */
    vTaskDelay(pdMS_TO_TICKS(100));

    /* Auto select best clock source (Auto Select: PLL if available, else internal) */
    uint8_t pwr_cfg[2] = { REG_PWR_MGMT_1, 0x01 };
    err = i2c_master_transmit(dev->mpu_dev_handle, pwr_cfg, 2, dev->timeout_ms);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[INIT] Failed to set clock source (PWR_MGMT_1=0x01): %s (0x%x)", esp_err_to_name(err), err);
        return err;
    }

    /* Verify WHO_AM_I */
    uint8_t who_am_i_reg = REG_WHO_AM_I;
    uint8_t who_am_i_val = 0;
    err = i2c_master_transmit_receive(dev->mpu_dev_handle, &who_am_i_reg, 1, &who_am_i_val, 1, dev->timeout_ms);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[INIT] Failed to read REG_WHO_AM_I: %s (0x%x)", esp_err_to_name(err), err);
        return err;
    }

    dev->telemetry.mpu_who_am_i = who_am_i_val;
    ESP_LOGI(TAG, "[INIT] Read MPU WHO_AM_I = 0x%02X", who_am_i_val);
    if (who_am_i_val != 0x71 && who_am_i_val != 0x73) {
        ESP_LOGE(TAG, "[INIT] Invalid MPU9250 WHO_AM_I: 0x%02X (expected 0x71 or 0x73)", who_am_i_val);
        return ESP_ERR_INVALID_STATE;
    }

    /* Configure Full Scale Ranges */
    uint8_t accel_cfg[2] = { REG_ACCEL_CONFIG, (uint8_t)(dev->accel_fs << 3) };
    err = i2c_master_transmit(dev->mpu_dev_handle, accel_cfg, 2, dev->timeout_ms);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[INIT] Failed to set ACCEL_CONFIG: %s (0x%x)", esp_err_to_name(err), err);
        return err;
    }

    uint8_t gyro_cfg[2] = { REG_GYRO_CONFIG, (uint8_t)(dev->gyro_fs << 3) };
    err = i2c_master_transmit(dev->mpu_dev_handle, gyro_cfg, 2, dev->timeout_ms);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[INIT] Failed to set GYRO_CONFIG: %s (0x%x)", esp_err_to_name(err), err);
        return err;
    }

    /* Enable I2C Bypass mode to access AK8963 directly on I2C bus:
     * USER_CTRL = 0x00 (disable I2C master mode)
     * INT_PIN_CFG = 0x02 (BYPASS_EN = 1)
     */
    uint8_t user_ctrl_cfg[2] = { REG_USER_CTRL, 0x00 };
    err = i2c_master_transmit(dev->mpu_dev_handle, user_ctrl_cfg, 2, dev->timeout_ms);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[INIT] Failed to set USER_CTRL: %s (0x%x)", esp_err_to_name(err), err);
        return err;
    }

    uint8_t bypass_cfg[2] = { REG_INT_PIN_CFG, 0x02 };
    err = i2c_master_transmit(dev->mpu_dev_handle, bypass_cfg, 2, dev->timeout_ms);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[INIT] Failed to set INT_PIN_CFG (bypass): %s (0x%x)", esp_err_to_name(err), err);
        return err;
    }

    /* Register AK8963 Magnetometer on bus */
    i2c_device_config_t mag_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = AK8963_I2C_ADDR,
        .scl_speed_hz = 400000,
    };
    err = i2c_master_bus_add_device(dev->bus_handle, &mag_cfg, &dev->mag_dev_handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "[INIT] Failed to add AK8963 device to I2C bus: %s (0x%x)", esp_err_to_name(err), err);
    } else {
        /* Check AK8963 WHO_AM_I */
        uint8_t mag_wia_reg = AK8963_REG_WIA;
        uint8_t mag_wia_val = 0;
        err = i2c_master_transmit_receive(dev->mag_dev_handle, &mag_wia_reg, 1, &mag_wia_val, 1, dev->timeout_ms);
        if (err == ESP_OK) {
            dev->telemetry.mag_who_am_i = mag_wia_val;
            ESP_LOGI(TAG, "[INIT] Read AK8963 WHO_AM_I = 0x%02X (expected 0x48)", mag_wia_val);
        } else {
            ESP_LOGW(TAG, "[INIT] Failed to read AK8963 WHO_AM_I: %s (0x%x)", esp_err_to_name(err), err);
        }

        /* Configure AK8963 for continuous 100Hz 16-bit measurement */
        uint8_t mag_cntl[2] = { AK8963_REG_CNTL1, AK8963_MODE_CONT_100 };
        i2c_master_transmit(dev->mag_dev_handle, mag_cntl, 2, dev->timeout_ms);
    }

    dev->telemetry.is_connected = true;
    ESP_LOGI(TAG, "[INIT] MPU9250 initialized successfully!");
#endif

    dev->is_initialized = true;
    *ret_handle = dev;
    return ESP_OK;
}

esp_err_t imu_mpu9250_deinit(imu_mpu9250_handle_t handle)
{
    if (handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
#if defined(ESP_PLATFORM)
    if (handle->mpu_dev_handle != NULL) {
        i2c_master_bus_rm_device(handle->mpu_dev_handle);
    }
    if (handle->mag_dev_handle != NULL) {
        i2c_master_bus_rm_device(handle->mag_dev_handle);
    }
#endif
    handle->is_initialized = false;
    free(handle);
    return ESP_OK;
}

esp_err_t imu_mpu9250_read_raw(imu_mpu9250_handle_t dev, imu_mpu9250_raw_data_t *raw_data)
{
    if (dev == NULL || raw_data == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

#if defined(ESP_PLATFORM)
    /* Read Accel (6 bytes), Temp (2 bytes), Gyro (6 bytes) = 14 bytes starting at REG_ACCEL_XOUT_H */
    uint8_t reg = REG_ACCEL_XOUT_H;
    uint8_t buf[14];
    esp_err_t err = i2c_master_transmit_receive(dev->mpu_dev_handle, &reg, 1, buf, 14, dev->timeout_ms);
    if (err != ESP_OK) {
        dev->telemetry.i2c_error_count++;
        dev->telemetry.consecutive_failures++;
        return err;
    }

    raw_data->accel_raw[0] = (int16_t)((buf[0] << 8) | buf[1]);
    raw_data->accel_raw[1] = (int16_t)((buf[2] << 8) | buf[3]);
    raw_data->accel_raw[2] = (int16_t)((buf[4] << 8) | buf[5]);

    raw_data->temp_raw     = (int16_t)((buf[6] << 8) | buf[7]);

    raw_data->gyro_raw[0]  = (int16_t)((buf[8] << 8) | buf[9]);
    raw_data->gyro_raw[1]  = (int16_t)((buf[10] << 8) | buf[11]);
    raw_data->gyro_raw[2]  = (int16_t)((buf[12] << 8) | buf[13]);

    /* Read Magnetometer if available */
    if (dev->mag_dev_handle != NULL) {
        uint8_t mag_reg = AK8963_REG_HXL;
        uint8_t mag_buf[7]; /* 6 data bytes + 1 status2 byte */
        if (i2c_master_transmit_receive(dev->mag_dev_handle, &mag_reg, 1, mag_buf, 7, dev->timeout_ms) == ESP_OK) {
            raw_data->mag_raw[0] = (int16_t)((mag_buf[1] << 8) | mag_buf[0]); /* AK8963 is Little Endian */
            raw_data->mag_raw[1] = (int16_t)((mag_buf[3] << 8) | mag_buf[2]);
            raw_data->mag_raw[2] = (int16_t)((mag_buf[5] << 8) | mag_buf[4]);
        }
    }

    raw_data->timestamp_us = esp_timer_get_time();
    dev->telemetry.total_samples_read++;
    dev->telemetry.consecutive_failures = 0;
#endif

    return ESP_OK;
}
