# Nidec 24H BLDC Motor Driver

Controls Nidec 24H brushless DC motors in revolutions per minute using frequency modulation and hardware pulse counting.

> Hardware note: Accessing the internal encoder signals requires a minor PCB trace modification on the motor board to expose the feedback line, documented by *NewsonsElectronics* in [Reverse Engineering the Nidec 24H055M020 Encoder Sensors](https://www.instructables.com/Reverse-Engineering-the-Nidec-24H055M020-Encoder-S/).

## Features

* Accepts setpoints and reports measurements in RPM.
* Limits acceleration rate to reduce current spikes.
* Measures speed via the PCNT peripheral and supports electronic braking.

## Specifications

* Header: `include/bldc_nidec24h.h`
* ESP-IDF dependencies: `esp_driver_gpio`, `esp_driver_ledc`, `esp_driver_pcnt`, `esp_timer`, `log`
* Memory: static allocation

## Quick Start

```c
#include "bldc_nidec24h.h"

bldc_nidec24h_config_t cfg = {
    .fm_gpio = 4, .brake_gpio = 5, .dir_gpio = 6, .encoder_gpio = 7,
    .enable_gpio = GPIO_NUM_NC, .pulses_per_rev = 100,
    .max_rpm = 3000.0f, .max_rpm_slew_rate = 1500.0f,
    .min_startup_rpm = 30.0f, .fm_hz_per_rpm = 6.6667f,
    .min_sample_window_ms = 50,
    .ledc_timer_num = LEDC_TIMER_0, .ledc_channel_num = LEDC_CHANNEL_0,
};
bldc_nidec24h_handle_t motor = NULL;
bldc_nidec24h_init(&cfg, &motor);
bldc_nidec24h_set_enable(motor, true);
bldc_nidec24h_set_speed_rpm(motor, 450.0f);
```

### Multi-Instance Example (Two Independent Motors)

```c
bldc_nidec24h_config_t cfg_left = {
    .fm_gpio = 4, .brake_gpio = 5, .dir_gpio = 6, .encoder_gpio = 7,
    .enable_gpio = GPIO_NUM_NC, .pulses_per_rev = 100,
    .max_rpm = 3000.0f, .max_rpm_slew_rate = 1500.0f,
    .min_startup_rpm = 30.0f, .fm_hz_per_rpm = 6.6667f,
    .min_sample_window_ms = 50,
    .ledc_timer_num = LEDC_TIMER_0, .ledc_channel_num = LEDC_CHANNEL_0,
};
bldc_nidec24h_config_t cfg_right = cfg_left;
cfg_right.fm_gpio = 15; cfg_right.brake_gpio = 16; cfg_right.dir_gpio = 17; cfg_right.encoder_gpio = 18;
cfg_right.ledc_timer_num = LEDC_TIMER_1; cfg_right.ledc_channel_num = LEDC_CHANNEL_1;

bldc_nidec24h_handle_t left = NULL, right = NULL;
bldc_nidec24h_init(&cfg_left, &left);
bldc_nidec24h_init(&cfg_right, &right);
bldc_nidec24h_set_speed_rpm(left, 450.0f);
bldc_nidec24h_set_speed_rpm(right, -450.0f);
```

Host unit tests:

```bash
cmake -S test/test_host -B build_host
cmake --build build_host
ctest --test-dir build_host --output-on-failure
```
