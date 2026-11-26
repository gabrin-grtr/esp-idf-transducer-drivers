# u-blox NEO-6M GNSS Driver

Reads and decodes UBX and NMEA 0183 positioning messages over the receiver's I2C/DDC interface.

## Features

* Operates on a shared I2C bus without requiring an extra UART port.
* Tracks satellite scanning, connection, streaming, and momentary disconnect states.
* Supports a custom byte transport interface for host unit testing.

## Specifications

* Header: `include/gnss_ublox_neo6m.h`
* ESP-IDF dependencies: `esp_driver_i2c`, `esp_timer`, `log`
* Default I2C address: `0x42` at 100 kHz

## Quick Start

```c
#include "gnss_ublox_neo6m.h"

gnss_ublox_config_t cfg = {
    .i2c_bus = i2c_bus_handle,
    .device_address = GNSS_UBLOX_DEFAULT_I2C_ADDR,
    .scl_speed_hz = GNSS_UBLOX_DEFAULT_I2C_SPEED,
    .min_cn0_threshold_dbhz = 25.0f, .min_satellites_threshold = 4,
    .disconnect_timeout_ms = 3000,
};
gnss_ublox_handle_t gnss = NULL;
gnss_ublox_init(&cfg, &gnss);

gnss_ublox_poll(gnss, 20);
gnss_telemetry_t data = {0};
gnss_ublox_get_telemetry(gnss, &data);
```

Host unit tests:

```bash
cmake -S test/test_host -B build_host
cmake --build build_host
ctest --test-dir build_host --output-on-failure
```
