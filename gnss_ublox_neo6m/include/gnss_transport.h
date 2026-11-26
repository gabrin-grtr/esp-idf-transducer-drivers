/**
 * @file gnss_transport.h
 * @brief Abstracted transport layer interface for GNSS receivers (I2C / Mock).
 */

#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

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
#ifndef ESP_ERR_TIMEOUT
#define ESP_ERR_TIMEOUT 0x107
#endif
#ifndef ESP_ERR_INVALID_ARG
#define ESP_ERR_INVALID_ARG 0x102
#endif
#ifndef ESP_ERR_NOT_FOUND
#define ESP_ERR_NOT_FOUND 0x105
#endif
#endif

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Generic GNSS transport interface structure.
 */
typedef struct gnss_transport_s gnss_transport_t;

struct gnss_transport_s {
    void *context; /**< Hardware context pointer (I2C device handle or Mock buffer) */

    /**
     * @brief Read available bytes from the transport channel.
     *
     * @param[in]  context Pointer to hardware context.
     * @param[out] buffer Output destination buffer.
     * @param[in]  max_length Capacity of destination buffer.
     * @param[out] bytes_read Number of bytes actually read.
     * @param[in]  timeout_ms Maximum blocking timeout.
     * @return esp_err_t ESP_OK on success, or error code.
     */
    esp_err_t (*read)(void *context, uint8_t *buffer, size_t max_length, size_t *bytes_read, uint32_t timeout_ms);

    /**
     * @brief Write command bytes to the transport channel.
     *
     * @param[in] context Pointer to hardware context.
     * @param[in] buffer Command buffer.
     * @param[in] length Number of bytes to transmit.
     * @param[in] timeout_ms Maximum blocking timeout.
     * @return esp_err_t ESP_OK on success, or error code.
     */
    esp_err_t (*write)(void *context, const uint8_t *buffer, size_t length, uint32_t timeout_ms);
};

#if defined(ESP_PLATFORM)
/**
 * @brief Create an I2C transport instance using a u-blox I2C device handle.
 *
 * Implements the u-blox DDC protocol:
 * - Polls register 0xFD/0xFE for bytes available.
 * - Streams up to available bytes from register 0xFF.
 * - Writes commands directly via I2C transmit.
 *
 * @param[in]  dev_handle Initialized I2C master device handle.
 * @param[out] out_transport Output transport structure.
 * @return esp_err_t ESP_OK on success, ESP_ERR_INVALID_ARG on NULL.
 */
esp_err_t gnss_transport_create_i2c(i2c_master_dev_handle_t dev_handle, gnss_transport_t *out_transport);

/**
 * @brief Transmit a raw UBX packet over an I2C transport channel.
 *
 * Calculates the standard 2-byte Fletcher checksum and writes the packet.
 *
 * @param[in] dev_handle I2C master device handle.
 * @param[in] msg_class UBX message class (e.g. 0x06 for CFG, 0x01 for NAV).
 * @param[in] msg_id UBX message ID (e.g. 0x01 for CFG-MSG).
 * @param[in] payload Pointer to payload buffer.
 * @param[in] payload_len Payload length in bytes.
 * @param[in] timeout_ms Timeout in milliseconds.
 * @return esp_err_t ESP_OK on success, or error code.
 */
esp_err_t gnss_ublox_send_ubx_cmd(i2c_master_dev_handle_t dev_handle,
                                  uint8_t msg_class,
                                  uint8_t msg_id,
                                  const uint8_t *payload,
                                  uint16_t payload_len,
                                  uint32_t timeout_ms);
#endif

#ifdef __cplusplus
}
#endif
