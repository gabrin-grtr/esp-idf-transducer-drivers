/**
 * @file gnss_ublox_types.h
 * @brief Local isolated payload types for GNSS u-blox receiver.
 *
 * Implements strict Adapter Pattern: independent data structures.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief GNSS Operational Finite State Machine states.
 */
typedef enum {
    GNSS_STATE_SCANNING_SATELLITES = 0, /**< Module searching; checking if C/N0 dBHz >= threshold */
    GNSS_STATE_CONNECTING,              /**< Ephemeris / almanac negotiation and fix acquisition */
    GNSS_STATE_STREAMING,               /**< Valid 2D/3D navigation fix streaming */
    GNSS_STATE_MOMENTARY_DISCONNECT     /**< Fix temporarily degraded / signal lost */
} gnss_state_t;

/**
 * @brief Fix quality indicator.
 */
typedef enum {
    GNSS_FIX_NONE = 0,
    GNSS_FIX_2D,
    GNSS_FIX_3D,
    GNSS_FIX_DGPS
} gnss_fix_type_t;

/**
 * @brief GNSS Data Quality State Indicator.
 *
 * Differentiates genuine physical zero values (e.g. vehicle stationary at 0.0 m/s
 * or coordinates near the equator) from uninitialized, disconnected, or missing-fix zeros.
 */
typedef enum {
    GNSS_QUALITY_INVALID = 0,          /**< Default initialization / bus read failure / CRC error. Any 0.0 is an artifact */
    GNSS_QUALITY_NO_FIX,               /**< Receiver communicating over bus, but no satellite fix acquired. Position not locked */
    GNSS_QUALITY_2D_FIX,               /**< 2D horizontal fix active (lat/lon valid; altitude invalid/uncalibrated) */
    GNSS_QUALITY_3D_FIX,               /**< 3D autonomous fix active (lat, lon, alt, speed valid) */
    GNSS_QUALITY_DGPS_FIX              /**< Differential / SBAS augmented high-accuracy fix */
} gnss_data_quality_t;

/**
 * @brief Flat GNSS navigation telemetry payload.
 */
typedef struct {
    double latitude_deg;             /**< Geodetic latitude [-90.0, +90.0] [deg] */
    double longitude_deg;            /**< Geodetic longitude [-180.0, +180.0] [deg] */
    float altitude_m;                /**< Altitude above mean sea level [m] */
    float speed_mps;                 /**< Ground speed [m/s] */
    float heading_deg;               /**< Course over ground [deg] [0.0, 360.0) */
    float hdop;                      /**< Horizontal Dilution of Precision */

    uint8_t satellites_in_view;      /**< Total satellites visible */
    uint8_t satellites_used;         /**< Satellites utilized in navigation solution */
    float avg_cn0_dbhz;              /**< Average Carrier-to-Noise density ratio [dBHz] */

    gnss_fix_type_t fix_type;        /**< Solution fix type */
    gnss_data_quality_t quality;     /**< Data quality & lock classification */
    gnss_state_t state;              /**< Operational FSM state */
    uint64_t timestamp_us;           /**< System capture timestamp [us] */

    /* Granular field validity flags: allows consumer to validate specific data channels */
    bool is_valid;                   /**< Overall navigation solution validity flag */
    bool position_valid;             /**< True only if lat/lon originate from an active, verified fix */
    bool altitude_valid;             /**< True only if altitude originates from a 3D fix */
    bool speed_valid;                /**< True when ground speed is measured (0.0 m/s is genuine standstill) */
    bool heading_valid;              /**< True when course-over-ground is valid */
    uint32_t invalid_reads_count;    /**< Count of invalid frames rejected since initialization */
} gnss_telemetry_t;

/**
 * @brief Satellite channel signal-to-noise observation.
 */
typedef struct {
    uint8_t satellite_prn;           /**< Satellite PRN ID */
    uint8_t elevation_deg;           /**< Elevation [deg] */
    uint16_t azimuth_deg;            /**< Azimuth [deg] */
    uint8_t cn0_dbhz;                /**< Signal-to-noise / Carrier-to-Noise [dBHz] */
} gnss_satellite_info_t;

#ifdef __cplusplus
}
#endif

