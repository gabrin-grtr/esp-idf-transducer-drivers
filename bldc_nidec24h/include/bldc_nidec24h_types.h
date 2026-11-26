/**
 * @file bldc_nidec24h_types.h
 * @brief Local isolated payload types for Nidec 24H BLDC Motor Driver.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief BLDC Motor rotational direction.
 */
typedef enum {
    BLDC_DIR_FORWARD = 0,
    BLDC_DIR_REVERSE = 1
} bldc_direction_t;

/**
 * @brief Operational telemetry for BLDC motor.
 */
typedef struct {
    float commanded_rpm;            /**< Target setpoint after slew limiting [RPM] */
    float commanded_rad_s;          /**< Target setpoint in SI units [rad/s] */
    float measured_rpm;             /**< Real-time velocity from PCNT feedback [RPM] */
    float measured_rad_s;           /**< Real-time velocity in SI units [rad/s] */
    uint32_t active_fm_freq_hz;     /**< Live output pulse frequency [Hz] (0 if below deadband) */
    int32_t total_pulse_count;      /**< Accumulated encoder pulses (exact monotonic count) */
    bool is_braking;                /**< Active electronic brake state */
    bool is_enabled;                /**< Hardware enable state */
    bldc_direction_t direction;     /**< Active motor direction */
    uint32_t slew_limit_events;     /**< Counter for rate-limited acceleration commands */
} bldc_telemetry_t;

#ifdef __cplusplus
}
#endif

