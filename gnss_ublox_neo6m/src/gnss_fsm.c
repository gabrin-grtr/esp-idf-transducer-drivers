/**
 * @file gnss_fsm.c
 * @brief Finite State Machine logic for GNSS connection and carrier-to-noise tracking.
 */

#include "gnss_ublox_neo6m.h"
#include "gnss_ublox_priv.h"

#if defined(ESP_PLATFORM)
#include "esp_timer.h"
#else
static uint64_t mock_time_us = 0;
static inline uint64_t esp_timer_get_time(void) {
    mock_time_us += 100000; /* +100ms per poll in host test */
    return mock_time_us;
}
#endif

void gnss_fsm_update(gnss_ublox_handle_t dev)
{
    if (dev == NULL || !dev->is_initialized) {
        return;
    }

    const uint64_t now_us = esp_timer_get_time();
    dev->telemetry.timestamp_us = now_us;

    switch (dev->telemetry.state) {
        case GNSS_STATE_SCANNING_SATELLITES:
            /* Check if satellite signal strength meets the minimum C/N0 threshold */
            if (dev->telemetry.satellites_in_view >= dev->min_satellites_threshold &&
                dev->telemetry.avg_cn0_dbhz >= dev->min_cn0_threshold_dbhz) {
                dev->telemetry.state = GNSS_STATE_CONNECTING;
            }
            break;

        case GNSS_STATE_CONNECTING:
            /* Check if a valid navigation fix is achieved */
            if (dev->telemetry.is_valid && dev->telemetry.fix_type != GNSS_FIX_NONE) {
                dev->telemetry.state = GNSS_STATE_STREAMING;
                dev->last_valid_fix_time_us = now_us;
            } else if (dev->telemetry.avg_cn0_dbhz < (dev->min_cn0_threshold_dbhz - 3.0f)) {
                /* Signal degraded during negotiation */
                dev->telemetry.state = GNSS_STATE_SCANNING_SATELLITES;
            }
            break;

        case GNSS_STATE_STREAMING:
            if (dev->telemetry.is_valid && dev->telemetry.fix_type != GNSS_FIX_NONE) {
                dev->last_valid_fix_time_us = now_us;
            } else {
                /* Fix lost or timeout exceeded */
                const uint64_t elapsed_ms = (now_us - dev->last_valid_fix_time_us) / 1000ULL;
                if (elapsed_ms >= (uint64_t)dev->disconnect_timeout_ms) {
                    dev->telemetry.state = GNSS_STATE_MOMENTARY_DISCONNECT;
                }
            }
            break;

        case GNSS_STATE_MOMENTARY_DISCONNECT:
            /* Check if signal restored */
            if (dev->telemetry.is_valid && dev->telemetry.fix_type != GNSS_FIX_NONE) {
                dev->telemetry.state = GNSS_STATE_STREAMING;
                dev->last_valid_fix_time_us = now_us;
            } else {
                const uint64_t elapsed_ms = (now_us - dev->last_valid_fix_time_us) / 1000ULL;
                /* If prolonged disconnect (> 3x timeout), fall back to scanning */
                if (elapsed_ms >= (uint64_t)(dev->disconnect_timeout_ms * 3)) {
                    dev->telemetry.state = GNSS_STATE_SCANNING_SATELLITES;
                }
            }
            break;

        default:
            dev->telemetry.state = GNSS_STATE_SCANNING_SATELLITES;
            break;
    }
}

