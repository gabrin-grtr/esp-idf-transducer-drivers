/**
 * @file gnss_transport_i2c.c
 * @brief u-blox DDC / I2C Transport Implementation.
 */

#include "gnss_transport.h"
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#if defined(ESP_PLATFORM)
#include "driver/i2c_master.h"

#define UBLOX_REG_BYTES_AVAIL_H  0xFD
#define UBLOX_REG_DATA_STREAM    0xFF

#define UBX_HEADER_BYTE_1        0xB5
#define UBX_HEADER_BYTE_2        0x62

static esp_err_t gnss_i2c_read(void *context, uint8_t *buffer, size_t max_length, size_t *bytes_read, uint32_t timeout_ms)
{
    if (context == NULL || buffer == NULL || bytes_read == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    i2c_master_dev_handle_t dev_handle = (i2c_master_dev_handle_t)context;

    /* 1. Read available bytes count from register 0xFD (MSB) and 0xFE (LSB) */
    uint8_t reg = UBLOX_REG_BYTES_AVAIL_H;
    uint8_t count_buf[2] = {0};
    esp_err_t err = i2c_master_transmit_receive(dev_handle, &reg, 1, count_buf, 2, timeout_ms);
    if (err != ESP_OK) {
        *bytes_read = 0;
        return err;
    }

    uint16_t available = (uint16_t)((count_buf[0] << 8) | count_buf[1]);
    if (available == 0 || available == 0xFFFF) {
        *bytes_read = 0;
        return ESP_OK;
    }

    /* 2. Read up to available bytes from stream register 0xFF */
    size_t to_read = (available < max_length) ? available : max_length;
    uint8_t stream_reg = UBLOX_REG_DATA_STREAM;
    err = i2c_master_transmit_receive(dev_handle, &stream_reg, 1, buffer, to_read, timeout_ms);
    if (err != ESP_OK) {
        *bytes_read = 0;
        return err;
    }

    *bytes_read = to_read;
    return ESP_OK;
}

static esp_err_t gnss_i2c_write(void *context, const uint8_t *buffer, size_t length, uint32_t timeout_ms)
{
    if (context == NULL || buffer == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    i2c_master_dev_handle_t dev_handle = (i2c_master_dev_handle_t)context;
    return i2c_master_transmit(dev_handle, buffer, length, timeout_ms);
}

esp_err_t gnss_transport_create_i2c(i2c_master_dev_handle_t dev_handle, gnss_transport_t *out_transport)
{
    if (dev_handle == NULL || out_transport == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    out_transport->context = (void*)dev_handle;
    out_transport->read = gnss_i2c_read;
    out_transport->write = gnss_i2c_write;

    return ESP_OK;
}

esp_err_t gnss_ublox_send_ubx_cmd(i2c_master_dev_handle_t dev_handle,
                                  uint8_t msg_class,
                                  uint8_t msg_id,
                                  const uint8_t *payload,
                                  uint16_t payload_len,
                                  uint32_t timeout_ms)
{
    if (dev_handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    /* UBX Frame: SYNC1(1) + SYNC2(1) + CLASS(1) + ID(1) + LEN_L(1) + LEN_H(1) + PAYLOAD(N) + CK_A(1) + CK_B(1) */
    size_t total_len = 6 + payload_len + 2;
    uint8_t frame[64];
    if (total_len > sizeof(frame)) {
        return ESP_ERR_INVALID_ARG;
    }

    frame[0] = UBX_HEADER_BYTE_1;
    frame[1] = UBX_HEADER_BYTE_2;
    frame[2] = msg_class;
    frame[3] = msg_id;
    frame[4] = (uint8_t)(payload_len & 0xFF);
    frame[5] = (uint8_t)((payload_len >> 8) & 0xFF);

    if (payload_len > 0 && payload != NULL) {
        memcpy(&frame[6], payload, payload_len);
    }

    /* Calculate Fletcher checksum over CLASS, ID, LENGTH, and PAYLOAD */
    uint8_t ck_a = 0;
    uint8_t ck_b = 0;
    for (size_t i = 2; i < (6 + payload_len); i++) {
        ck_a += frame[i];
        ck_b += ck_a;
    }

    frame[6 + payload_len] = ck_a;
    frame[7 + payload_len] = ck_b;

    return i2c_master_transmit(dev_handle, frame, total_len, timeout_ms);
}
#endif
