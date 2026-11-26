# RC Servomotor Driver

Positions standard PWM servomotors directly in physical angles while respecting mechanical limits.

## Features

* Accepts target angles in radians or degrees.
* Clamps any command outside the configured range.
* Supports explicit LEDC timer and channel assignment per instance.

## Specifications

* Header: `include/servo_motor.h`
* ESP-IDF dependencies: `esp_driver_ledc`, `esp_driver_gpio`, `esp_timer`, `log`
* Typical carrier: 50 Hz

## Quick Start

```c
#include "servo_motor.h"

servo_motor_config_t cfg = {
    .pwm_gpio = 12, .timer_num = LEDC_TIMER_1, .channel = LEDC_CHANNEL_2,
    .speed_mode = LEDC_LOW_SPEED_MODE,
    .min_angle_rad = -1.5708f, .max_angle_rad = 1.5708f,
    .min_pulse_width_us = 500, .max_pulse_width_us = 2500, .pwm_freq_hz = 50,
};
servo_motor_handle_t servo = NULL;
servo_motor_init(&cfg, &servo);
servo_motor_set_angle_deg(servo, 15.0f);
```

### Multi-Instance Example (Two Servos Sharing a 50 Hz Timer)

```c
servo_motor_config_t cfg_pan = {
    .pwm_gpio = 12, .timer_num = LEDC_TIMER_1, .channel = LEDC_CHANNEL_2,
    .speed_mode = LEDC_LOW_SPEED_MODE,
    .min_angle_rad = -1.5708f, .max_angle_rad = 1.5708f,
    .min_pulse_width_us = 500, .max_pulse_width_us = 2500, .pwm_freq_hz = 50,
};
servo_motor_config_t cfg_tilt = cfg_pan;
cfg_tilt.pwm_gpio = 14; cfg_tilt.channel = LEDC_CHANNEL_3;

servo_motor_handle_t pan = NULL, tilt = NULL;
servo_motor_init(&cfg_pan, &pan);
servo_motor_init(&cfg_tilt, &tilt);
servo_motor_set_angle_deg(pan, 20.0f);
servo_motor_set_angle_deg(tilt, -10.0f);
```

Host unit tests:

```bash
cmake -S test/test_host -B build_host
cmake --build build_host
ctest --test-dir build_host --output-on-failure
```
