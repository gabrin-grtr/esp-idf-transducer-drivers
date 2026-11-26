/**
 * @file servo_motor_priv.h
 * @brief Internal concrete structure definition for precision servomotor driver.
 */

#pragma once

#include "servo_motor.h"

struct servo_motor_t {
    gpio_num_t pwm_gpio;
    ledc_timer_t timer_num;
    ledc_channel_t channel;
    ledc_mode_t speed_mode;
    float min_angle_rad;
    float max_angle_rad;
    uint32_t min_pulse_width_us;
    uint32_t max_pulse_width_us;
    uint32_t pwm_freq_hz;

    servo_motor_telemetry_t telemetry;
    bool is_initialized;
};

