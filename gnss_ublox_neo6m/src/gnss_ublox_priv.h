/**
 * @file gnss_ublox_priv.h
 * @brief Internal concrete structure definition for u-blox NEO-6M GNSS Receiver Driver.
 */

#pragma once

#include "gnss_ublox_neo6m.h"

struct gnss_ublox_neo6m_t {
#if defined(ESP_PLATFORM)
    i2c_master_dev_handle_t i2c_dev;      /**< Dedicated I2C device handle */
    bool owns_i2c_dev;                    /**< True if created by gnss_ublox_init */
#endif
    gnss_transport_t transport;           /**< Active transport layer */
    uint8_t device_address;
    float min_cn0_threshold_dbhz;
    uint8_t min_satellites_threshold;
    uint32_t disconnect_timeout_ms;

    /* Decoupled Stream Parser State */
    char nmea_buffer[GNSS_NMEA_LINE_MAX];
    size_t nmea_index;
    bool in_sentence;

    /* Live Telemetry & FSM */
    gnss_telemetry_t telemetry;
    uint64_t last_valid_fix_time_us;
    uint64_t last_satellite_update_time_us;

    bool is_initialized;
};

void gnss_fsm_update(gnss_ublox_handle_t dev);

#if defined(ESP_PLATFORM)
esp_err_t gnss_ublox_send_ubx_cmd(i2c_master_dev_handle_t dev_handle,
                                  uint8_t msg_class,
                                  uint8_t msg_id,
                                  const uint8_t *payload,
                                  uint16_t payload_len,
                                  uint32_t timeout_ms);
#endif

