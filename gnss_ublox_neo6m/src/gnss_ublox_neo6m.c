/**
 * @file gnss_ublox_neo6m.c
 * @brief Top-level driver implementation for u-blox NEO-6M GNSS receiver via I2C (DDC).
 */

#include "gnss_ublox_neo6m.h"
#include "gnss_ublox_priv.h"
#include <string.h>
#include <stdlib.h>

#if defined(ESP_PLATFORM)
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
static const char *TAG = "GNSS_UBLOX";
#endif

esp_err_t gnss_ublox_init(const gnss_ublox_config_t *config, gnss_ublox_handle_t *ret_dev)
{
    if (config == NULL || ret_dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    struct gnss_ublox_neo6m_t *dev = (struct gnss_ublox_neo6m_t *)calloc(1, sizeof(struct gnss_ublox_neo6m_t));
    if (dev == NULL) {
        return ESP_ERR_NO_MEM;
    }

    dev->device_address = (config->device_address != 0) ? config->device_address : GNSS_UBLOX_DEFAULT_I2C_ADDR;
    dev->min_cn0_threshold_dbhz = (config->min_cn0_threshold_dbhz > 0.0f) ? config->min_cn0_threshold_dbhz : 25.0f;
    dev->min_satellites_threshold = (config->min_satellites_threshold > 0) ? config->min_satellites_threshold : 4;
    dev->disconnect_timeout_ms = (config->disconnect_timeout_ms > 0) ? config->disconnect_timeout_ms : 3000;

#if defined(ESP_PLATFORM)
    uint32_t speed_hz = (config->scl_speed_hz != 0) ? config->scl_speed_hz : GNSS_UBLOX_DEFAULT_I2C_SPEED;
    if (config->i2c_bus != NULL) {
        ESP_LOGI(TAG, "Probing u-blox GNSS at I2C address 0x%02X...", dev->device_address);
        esp_err_t probe_err = i2c_master_probe(config->i2c_bus, dev->device_address, 100);
        if (probe_err != ESP_OK) {
            ESP_LOGE(TAG, "u-blox GNSS not responding at I2C 0x%02X: %s (0x%x)",
                     dev->device_address, esp_err_to_name(probe_err), probe_err);
            free(dev);
            return probe_err;
        }

        i2c_device_config_t dev_cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = dev->device_address,
            .scl_speed_hz = speed_hz,
        };

        esp_err_t add_err = i2c_master_bus_add_device(config->i2c_bus, &dev_cfg, &dev->i2c_dev);
        if (add_err != ESP_OK) {
            ESP_LOGE(TAG, "Failed adding I2C device: %s (0x%x)", esp_err_to_name(add_err), add_err);
            free(dev);
            return add_err;
        }
        dev->owns_i2c_dev = true;

        gnss_transport_create_i2c(dev->i2c_dev, &dev->transport);

        vTaskDelay(pdMS_TO_TICKS(50));

        /* Enable UBX binary output streams over DDC (I2C) */
        /* CFG-MSG format: [msgClass, msgID, rateDDC, rateUART1, rateUART2, rateUSB, rateSPI, reserved] */
        uint8_t cfg_posllh[8] = { 0x01, 0x02, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00 };
        gnss_ublox_send_ubx_cmd(dev->i2c_dev, 0x06, 0x01, cfg_posllh, sizeof(cfg_posllh), 100);
        vTaskDelay(pdMS_TO_TICKS(20));

        uint8_t cfg_sol[8] = { 0x01, 0x06, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00 };
        gnss_ublox_send_ubx_cmd(dev->i2c_dev, 0x06, 0x01, cfg_sol, sizeof(cfg_sol), 100);
        vTaskDelay(pdMS_TO_TICKS(20));

        uint8_t cfg_velned[8] = { 0x01, 0x12, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00 };
        gnss_ublox_send_ubx_cmd(dev->i2c_dev, 0x06, 0x01, cfg_velned, sizeof(cfg_velned), 100);
        vTaskDelay(pdMS_TO_TICKS(20));

        uint8_t cfg_svinfo[8] = { 0x01, 0x30, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00 };
        gnss_ublox_send_ubx_cmd(dev->i2c_dev, 0x06, 0x01, cfg_svinfo, sizeof(cfg_svinfo), 100);
        vTaskDelay(pdMS_TO_TICKS(20));

        ESP_LOGI(TAG, "u-blox GNSS initialized on I2C (addr 0x%02X, speed %ld Hz)", dev->device_address, speed_hz);
    } else
#endif
    if (config->transport.read != NULL) {
        dev->transport = config->transport;
    }

    dev->telemetry.state = GNSS_STATE_SCANNING_SATELLITES;
    dev->telemetry.quality = GNSS_QUALITY_INVALID;
    dev->telemetry.fix_type = GNSS_FIX_NONE;
    dev->telemetry.is_valid = false;
    dev->telemetry.position_valid = false;
    dev->telemetry.altitude_valid = false;
    dev->telemetry.speed_valid = false;
    dev->telemetry.heading_valid = false;
    dev->telemetry.invalid_reads_count = 0;
    dev->is_initialized = true;

    *ret_dev = dev;
    return ESP_OK;
}

esp_err_t gnss_ublox_deinit(gnss_ublox_handle_t dev)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

#if defined(ESP_PLATFORM)
    if (dev->owns_i2c_dev && dev->i2c_dev != NULL) {
        i2c_master_bus_rm_device(dev->i2c_dev);
        dev->i2c_dev = NULL;
        dev->owns_i2c_dev = false;
    }
#endif

    dev->is_initialized = false;
    free(dev);
    return ESP_OK;
}

esp_err_t gnss_ublox_poll(gnss_ublox_handle_t dev, uint32_t timeout_ms)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    if (dev->transport.read != NULL) {
        uint8_t rx_buffer[256];
        for (int chunk = 0; chunk < 4; ++chunk) {
            size_t bytes_read = 0;
            esp_err_t err = dev->transport.read(dev->transport.context, rx_buffer, sizeof(rx_buffer), &bytes_read, timeout_ms);
            if (err != ESP_OK || bytes_read == 0) {
                break;
            }
            gnss_ublox_parse_buffer(dev, rx_buffer, bytes_read);
            if (bytes_read < sizeof(rx_buffer)) {
                break;
            }
        }
    }

#if defined(ESP_PLATFORM)
    dev->telemetry.timestamp_us = (uint64_t)esp_timer_get_time();
#endif

    gnss_fsm_update(dev);
    return ESP_OK;
}

esp_err_t gnss_ublox_get_telemetry(gnss_ublox_handle_t dev, gnss_telemetry_t *telemetry)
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

esp_err_t gnss_ublox_get_state(gnss_ublox_handle_t dev, gnss_state_t *state)
{
    if (dev == NULL || state == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    *state = dev->telemetry.state;
    return ESP_OK;
}

gnss_data_quality_t gnss_ublox_get_quality(gnss_ublox_handle_t dev)
{
    if (dev == NULL || !dev->is_initialized) {
        return GNSS_QUALITY_INVALID;
    }
    return dev->telemetry.quality;
}

bool gnss_ublox_is_position_valid(gnss_ublox_handle_t dev)
{
    if (dev == NULL || !dev->is_initialized) {
        return false;
    }
    return dev->telemetry.position_valid;
}

bool gnss_ublox_is_speed_valid(gnss_ublox_handle_t dev)
{
    if (dev == NULL || !dev->is_initialized) {
        return false;
    }
    return dev->telemetry.speed_valid;
}

bool gnss_ublox_is_fix_valid(gnss_ublox_handle_t dev)
{
    if (dev == NULL || !dev->is_initialized) {
        return false;
    }
    return (dev->telemetry.is_valid && dev->telemetry.fix_type != GNSS_FIX_NONE);
}
