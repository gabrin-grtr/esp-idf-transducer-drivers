/**
 * @file test_gnss_host.c
 * @brief Host unit tests for GNSS decoupled parser and FSM.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include <string.h>
#include "gnss_ublox_neo6m.h"
#include "../../src/gnss_ublox_priv.h"

static void feed_sentence(gnss_ublox_handle_t dev, const char *sentence)
{
    size_t len = strlen(sentence);
    for (size_t i = 0; i < len; ++i) {
        assert(gnss_ublox_feed_byte(dev, (uint8_t)sentence[i]) == ESP_OK);
    }
}

static void test_nmea_parsing_and_fsm(void)
{
    gnss_ublox_handle_t dev = NULL;
    gnss_ublox_config_t config = {
        .transport = { .context = NULL, .read = NULL, .write = NULL },
        .min_cn0_threshold_dbhz = 28.0f,
        .min_satellites_threshold = 4,
        .disconnect_timeout_ms = 3000
    };

    assert(gnss_ublox_init(NULL, &dev) == ESP_ERR_INVALID_ARG);
    assert(gnss_ublox_init(&config, NULL) == ESP_ERR_INVALID_ARG);
    assert(gnss_ublox_init(&config, &dev) == ESP_OK);
    assert(dev != NULL);

    gnss_state_t state;
    assert(gnss_ublox_get_state(dev, &state) == ESP_OK);
    assert(state == GNSS_STATE_SCANNING_SATELLITES);

    /* Verify initial uninitialized zero coordinates are flagged as INVALID */
    assert(gnss_ublox_get_quality(dev) == GNSS_QUALITY_INVALID);
    assert(gnss_ublox_is_position_valid(dev) == false);
    assert(gnss_ublox_is_speed_valid(dev) == false);
    assert(gnss_ublox_is_fix_valid(dev) == false);

    /* 0. Feed a void NMEA sentence ($GPRMC,,V,...): must be flagged as NO_FIX */
    const char *rmc_void = "$GPRMC,000000,V,,,,,,,230926,,*3D\r\n";
    feed_sentence(dev, rmc_void);
    assert(gnss_ublox_get_quality(dev) == GNSS_QUALITY_NO_FIX);
    assert(gnss_ublox_is_position_valid(dev) == false);
    assert(dev->telemetry.invalid_reads_count > 0);

    /* 1. Feed $GPGSV sentence with strong C/N0 (checksum is 0x77) */
    const char *gsv = "$GPGSV,2,1,08,01,40,083,46,02,17,308,41,12,07,344,39,14,66,039,45*77\r\n";
    feed_sentence(dev, gsv);

    /* Average C/N0 should be (46 + 41 + 39 + 45)/4 = 42.75 dBHz */
    assert(fabsf(dev->telemetry.avg_cn0_dbhz - 42.75f) < 0.1f);
    assert(dev->telemetry.satellites_in_view == 8);

    /* Trigger poll / FSM update */
    assert(gnss_ublox_poll(dev, 0) == ESP_OK);
    assert(gnss_ublox_get_state(dev, &state) == ESP_OK);
    assert(state == GNSS_STATE_CONNECTING);

    /* 2. Feed $GPGGA and $GPRMC with valid navigation solution */
    const char *gga = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n";
    const char *rmc = "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A\r\n";
    feed_sentence(dev, gga);
    feed_sentence(dev, rmc);

    assert(gnss_ublox_poll(dev, 0) == ESP_OK);
    assert(gnss_ublox_get_state(dev, &state) == ESP_OK);
    assert(state == GNSS_STATE_STREAMING);

    gnss_telemetry_t telem;
    assert(gnss_ublox_get_telemetry(dev, &telem) == ESP_OK);

    /* Check coordinates (48 deg 07.038 min N = 48 + 7.038/60 = 48.1173 deg) */
    assert(fabs(telem.latitude_deg - 48.1173) < 0.001);
    /* 11 deg 31.000 min E = 11 + 31.0/60 = 11.5166 deg */
    assert(fabs(telem.longitude_deg - 11.5166) < 0.001);

    assert(telem.satellites_used == 8);
    assert(fabsf(telem.hdop - 0.9f) < 0.05f);
    assert(fabsf(telem.altitude_m - 545.4f) < 0.1f);
    assert(telem.fix_type == GNSS_FIX_3D);
    assert(telem.is_valid == true);
    assert(telem.position_valid == true);
    assert(telem.altitude_valid == true);
    assert(telem.speed_valid == true);
    assert(gnss_ublox_get_quality(dev) == GNSS_QUALITY_3D_FIX);
    assert(gnss_ublox_is_position_valid(dev) == true);
    assert(gnss_ublox_is_fix_valid(dev) == true);

    printf("[PASS] test_nmea_parsing_and_fsm (lat=%.4f, lon=%.4f, quality=%d, state=%d)\n",
           telem.latitude_deg, telem.longitude_deg, telem.quality, telem.state);

    assert(gnss_ublox_deinit(dev) == ESP_OK);
}

static void test_ubx_binary_parsing(void)
{
    gnss_ublox_handle_t dev = NULL;
    gnss_ublox_config_t config = {
        .transport = { .context = NULL, .read = NULL, .write = NULL },
        .min_cn0_threshold_dbhz = 25.0f,
        .min_satellites_threshold = 4,
        .disconnect_timeout_ms = 3000
    };

    assert(gnss_ublox_init(&config, &dev) == ESP_OK);
    assert(dev != NULL);

    /* Construct UBX NAV-POSLLH packet:
     * Header: 0xB5 0x62
     * Class: 0x01 (NAV), ID: 0x02 (POSLLH)
     * Length: 28 (0x1C 0x00)
     * Payload:
     *   iTOW: 4 bytes (0)
     *   lon: -770427930 (-77.042793 deg, Lima) = 0xD21255E6
     *   lat: -120463740 (-12.046374 deg, Lima) = 0xF8D2F3E4
     *   height: 150000 mm = 150 m
     *   hMSL: 140000 mm = 140 m
     */
    uint8_t ubx_posllh[36] = {
        0xB5, 0x62, 0x01, 0x02, 0x1C, 0x00,
        0x00, 0x00, 0x00, 0x00, /* iTOW */
        0xE6, 0x33, 0x14, 0xD2, /* lon: -770427930 */
        0x84, 0xDE, 0xD1, 0xF8, /* lat: -120463740 */
        0x00, 0x00, 0x00, 0x00, /* height */
        0xA0, 0x22, 0x02, 0x00, /* hMSL: 140000 mm = 140.0 m */
        0x00, 0x00, 0x00, 0x00, /* hAcc */
        0x00, 0x00, 0x00, 0x00, /* vAcc */
        0x00, 0x00              /* checksum placeholder */
    };

    /* Construct UBX NAV-SOL packet:
     * Header: 0xB5 0x62, Class: 0x01, ID: 0x06, Len: 52 (0x34 0x00)
     * payload[10] = 3 (3D Fix)
     * payload[47] = 9 (9 satellites used)
     */
    uint8_t ubx_sol[60] = {0};
    ubx_sol[0] = 0xB5; ubx_sol[1] = 0x62;
    ubx_sol[2] = 0x01; ubx_sol[3] = 0x06;
    ubx_sol[4] = 0x34; ubx_sol[5] = 0x00;
    ubx_sol[6 + 10] = 3;  /* 3D Fix */
    ubx_sol[6 + 47] = 9;  /* 9 sats */

    /* Feed both UBX packets */
    assert(gnss_ublox_parse_buffer(dev, ubx_posllh, sizeof(ubx_posllh)) == ESP_OK);
    assert(gnss_ublox_parse_buffer(dev, ubx_sol, sizeof(ubx_sol)) == ESP_OK);

    gnss_telemetry_t telem;
    assert(gnss_ublox_get_telemetry(dev, &telem) == ESP_OK);

    assert(fabs(telem.latitude_deg - (-12.046374)) < 0.00001);
    assert(fabs(telem.longitude_deg - (-77.042793)) < 0.00001);
    assert(fabsf(telem.altitude_m - 140.0f) < 0.1f);
    assert(telem.fix_type == GNSS_FIX_3D);
    assert(telem.satellites_used == 9);
    assert(telem.is_valid == true);
    assert(telem.position_valid == true);
    assert(telem.quality == GNSS_QUALITY_3D_FIX);

    printf("[PASS] test_ubx_binary_parsing (lat=%.6f, lon=%.6f, alt=%.1f m, sats=%d, fix=%d, quality=%d)\n",
           telem.latitude_deg, telem.longitude_deg, telem.altitude_m,
           telem.satellites_used, telem.fix_type, telem.quality);

    assert(gnss_ublox_deinit(dev) == ESP_OK);
}

int main(void)
{
    printf("--- Running Host Tests for gnss_ublox_neo6m ---\n");
    test_nmea_parsing_and_fsm();
    test_ubx_binary_parsing();
    printf("--- All gnss_ublox_neo6m host tests passed successfully! ---\n");
    return 0;
}
