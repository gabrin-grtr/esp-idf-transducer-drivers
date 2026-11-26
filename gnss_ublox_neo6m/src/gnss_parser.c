/**
 * @file gnss_parser.c
 * @brief Decoupled NMEA 0183 and UBX byte-stream protocol parser.
 */

#define _POSIX_C_SOURCE 200809L
#include "gnss_ublox_neo6m.h"
#include "gnss_ublox_priv.h"
#include <string.h>
#include <stdlib.h>
#include <inttypes.h>
#include <stdio.h>

#define KNOTS_TO_MPS 0.5144444444444445f

/* Internal parser helper: converts NMEA coordinate DDMM.MMMM to decimal degrees */
static double nmea_to_decimal_degrees(const char *nmea_coord, char direction)
{
    if (nmea_coord == NULL || strlen(nmea_coord) < 4) {
        return 0.0;
    }

    double raw = strtod(nmea_coord, NULL);
    int degrees = (int)(raw / 100.0);
    double minutes = raw - (double)(degrees * 100);
    double dec_deg = (double)degrees + (minutes / 60.0);

    if (direction == 'S' || direction == 'W') {
        dec_deg = -dec_deg;
    }

    return dec_deg;
}

/* Validates NMEA sentence XOR checksum: "$...*XX" */
static bool nmea_validate_checksum(const char *sentence)
{
    if (sentence == NULL || sentence[0] != '$') {
        return false;
    }

    const char *star = strchr(sentence, '*');
    if (star == NULL || strlen(star) < 3) {
        return false;
    }

    uint8_t calculated = 0;
    for (const char *p = sentence + 1; p < star; ++p) {
        calculated ^= (uint8_t)(*p);
    }

    uint32_t expected = 0;
    if (sscanf(star + 1, "%" SCNx32, &expected) != 1) {
        return false;
    }

    return calculated == (uint8_t)expected;
}

/* Parse $GPRMC / $GNRMC: Recommended Minimum Navigation Information */
static void parse_rmc(gnss_ublox_handle_t dev, char *sentence)
{
    /* Format: $--RMC,time,status,lat,N/S,lon,E/W,speed_knots,track_deg,date,... */
    char *token;
    char *rest = sentence;
    int field = 0;

    char status = 'V';
    char lat_str[16] = {0};
    char lat_dir = 'N';
    char lon_str[16] = {0};
    char lon_dir = 'E';
    float speed_knots = 0.0f;
    float track_deg = 0.0f;

    while ((token = strtok_r(rest, ",", &rest)) != NULL) {
        switch (field) {
            case 2: status = token[0]; break;
            case 3: strncpy(lat_str, token, sizeof(lat_str) - 1); break;
            case 4: lat_dir = token[0]; break;
            case 5: strncpy(lon_str, token, sizeof(lon_str) - 1); break;
            case 6: lon_dir = token[0]; break;
            case 7: speed_knots = (float)strtod(token, NULL); break;
            case 8: track_deg = (float)strtod(token, NULL); break;
            default: break;
        }
        field++;
    }

    if (status == 'A' && strlen(lat_str) >= 4 && strlen(lon_str) >= 4) {
        dev->telemetry.latitude_deg = nmea_to_decimal_degrees(lat_str, lat_dir);
        dev->telemetry.longitude_deg = nmea_to_decimal_degrees(lon_str, lon_dir);
        dev->telemetry.speed_mps = speed_knots * KNOTS_TO_MPS;
        dev->telemetry.heading_deg = track_deg;
        dev->telemetry.position_valid = true;
        dev->telemetry.speed_valid = true;
        dev->telemetry.heading_valid = (speed_knots > 0.5f);
        dev->telemetry.is_valid = true;

        if (dev->telemetry.fix_type == GNSS_FIX_NONE) {
            dev->telemetry.fix_type = GNSS_FIX_2D;
            dev->telemetry.quality = GNSS_QUALITY_2D_FIX;
        } else if (dev->telemetry.fix_type == GNSS_FIX_3D) {
            dev->telemetry.quality = GNSS_QUALITY_3D_FIX;
        } else if (dev->telemetry.fix_type == GNSS_FIX_DGPS) {
            dev->telemetry.quality = GNSS_QUALITY_DGPS_FIX;
        }
    } else {
        dev->telemetry.position_valid = false;
        dev->telemetry.speed_valid = false;
        dev->telemetry.heading_valid = false;
        dev->telemetry.is_valid = false;
        dev->telemetry.quality = GNSS_QUALITY_NO_FIX;
        dev->telemetry.invalid_reads_count++;
    }
}

/* Parse $GPGGA / $GNGGA: Global Positioning System Fix Data */
static void parse_gga(gnss_ublox_handle_t dev, char *sentence)
{
    /* Format: $--GGA,time,lat,N/S,lon,E/W,fix_quality,num_sats,hdop,alt,M,... */
    char *token;
    char *rest = sentence;
    int field = 0;

    char lat_str[16] = {0};
    char lat_dir = 'N';
    char lon_str[16] = {0};
    char lon_dir = 'E';
    int fix_quality = 0;
    int num_sats = 0;
    float hdop = 99.9f;
    float alt = 0.0f;

    while ((token = strtok_r(rest, ",", &rest)) != NULL) {
        switch (field) {
            case 2: strncpy(lat_str, token, sizeof(lat_str) - 1); break;
            case 3: lat_dir = token[0]; break;
            case 4: strncpy(lon_str, token, sizeof(lon_str) - 1); break;
            case 5: lon_dir = token[0]; break;
            case 6: fix_quality = atoi(token); break;
            case 7: num_sats = atoi(token); break;
            case 8: hdop = (float)strtod(token, NULL); break;
            case 9: alt = (float)strtod(token, NULL); break;
            default: break;
        }
        field++;
    }

    dev->telemetry.satellites_used = (uint8_t)num_sats;
    dev->telemetry.hdop = hdop;

    if (fix_quality == 1 || fix_quality == 2) {
        dev->telemetry.altitude_m = alt;
        dev->telemetry.altitude_valid = true;
        dev->telemetry.fix_type = (fix_quality == 2) ? GNSS_FIX_DGPS : GNSS_FIX_3D;
        dev->telemetry.quality = (fix_quality == 2) ? GNSS_QUALITY_DGPS_FIX : GNSS_QUALITY_3D_FIX;
        dev->telemetry.is_valid = true;

        if (strlen(lat_str) >= 4 && strlen(lon_str) >= 4) {
            dev->telemetry.latitude_deg = nmea_to_decimal_degrees(lat_str, lat_dir);
            dev->telemetry.longitude_deg = nmea_to_decimal_degrees(lon_str, lon_dir);
            dev->telemetry.position_valid = true;
        }
    } else {
        dev->telemetry.altitude_valid = false;
        dev->telemetry.fix_type = GNSS_FIX_NONE;
        if (!dev->telemetry.position_valid) {
            dev->telemetry.quality = GNSS_QUALITY_NO_FIX;
            dev->telemetry.is_valid = false;
            dev->telemetry.invalid_reads_count++;
        }
    }
}

/* Parse $GPGSV / $GNGSV: Satellites in View and C/N0 (Carrier to Noise dBHz) */
static void parse_gsv(gnss_ublox_handle_t dev, char *sentence)
{
    /* Format: $--GSV,num_msgs,msg_num,total_sats, [prn, elev, azim, cn0] x 4 ... */
    char *token;
    char *rest = sentence;
    int field = 0;

    int total_sats = 0;
    float cn0_sum = 0.0f;
    int cn0_count = 0;

    while ((token = strtok_r(rest, ",", &rest)) != NULL) {
        if (field == 3) {
            total_sats = atoi(token);
        } else if (field >= 4) {
            /* Field 7, 11, 15, 19 are SNR / C/N0 */
            int sat_idx = field - 4;
            if ((sat_idx % 4) == 3) {
                int cn0 = atoi(token);
                if (cn0 > 0) {
                    cn0_sum += (float)cn0;
                    cn0_count++;
                }
            }
        }
        field++;
    }

    dev->telemetry.satellites_in_view = (uint8_t)total_sats;
    if (cn0_count > 0) {
        dev->telemetry.avg_cn0_dbhz = cn0_sum / (float)cn0_count;
    }
}

static void dispatch_nmea_sentence(gnss_ublox_handle_t dev, char *sentence)
{
    if (!nmea_validate_checksum(sentence)) {
        return;
    }

    /* Check sentence type: GGA, RMC, GSV */
    if (strstr(sentence, "RMC") != NULL) {
        parse_rmc(dev, sentence);
    } else if (strstr(sentence, "GGA") != NULL) {
        parse_gga(dev, sentence);
    } else if (strstr(sentence, "GSV") != NULL) {
        parse_gsv(dev, sentence);
    }
}

esp_err_t gnss_ublox_feed_byte(gnss_ublox_handle_t dev, uint8_t byte)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (byte == '$') {
        dev->in_sentence = true;
        dev->nmea_index = 0;
        dev->nmea_buffer[dev->nmea_index++] = '$';
        return ESP_OK;
    }

    if (dev->in_sentence) {
        if (byte == '\r' || byte == '\n') {
            dev->nmea_buffer[dev->nmea_index] = '\0';
            dev->in_sentence = false;
            dispatch_nmea_sentence(dev, dev->nmea_buffer);
        } else {
            if (dev->nmea_index < (GNSS_NMEA_LINE_MAX - 1)) {
                dev->nmea_buffer[dev->nmea_index++] = (char)byte;
            } else {
                /* Overflow protection */
                dev->in_sentence = false;
                dev->nmea_index = 0;
            }
        }
    }

    return ESP_OK;
}

esp_err_t gnss_ublox_parse_buffer(gnss_ublox_handle_t dev, const uint8_t *buffer, size_t length)
{
    if (dev == NULL || buffer == NULL || length == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    /* 1. Check for UBX binary frames (Sync bytes 0xB5 0x62) */
    for (size_t i = 0; i + 8 <= length; i++) {
        if (buffer[i] == 0xB5 && buffer[i + 1] == 0x62) {
            uint8_t msg_class = buffer[i + 2];
            uint8_t msg_id = buffer[i + 3];
            uint16_t payload_len = (uint16_t)(buffer[i + 4] | (buffer[i + 5] << 8));
            size_t p = i + 6;

            if (p + payload_len <= length && msg_class == 0x01 /* UBX_CLASS_NAV */) {
                if (msg_id == 0x02 /* UBX_ID_POSLLH */ && payload_len >= 28) {
                    int32_t lon = (int32_t)(buffer[p + 4] | (buffer[p + 5] << 8) | (buffer[p + 6] << 16) | (buffer[p + 7] << 24));
                    int32_t lat = (int32_t)(buffer[p + 8] | (buffer[p + 9] << 8) | (buffer[p + 10] << 16) | (buffer[p + 11] << 24));
                    int32_t alt = (int32_t)(buffer[p + 16] | (buffer[p + 17] << 8) | (buffer[p + 18] << 16) | (buffer[p + 19] << 24));

                    /* Reject cold boot uninitialized zero coordinates */
                    if (dev->telemetry.fix_type != GNSS_FIX_NONE || (lat != 0 || lon != 0)) {
                        dev->telemetry.longitude_deg = (double)lon / 10000000.0;
                        dev->telemetry.latitude_deg = (double)lat / 10000000.0;
                        dev->telemetry.altitude_m = (float)alt / 1000.0f;
                        dev->telemetry.position_valid = true;
                        dev->telemetry.altitude_valid = (dev->telemetry.fix_type == GNSS_FIX_3D || dev->telemetry.fix_type == GNSS_FIX_DGPS);
                        dev->telemetry.is_valid = true;

                        if (dev->telemetry.quality == GNSS_QUALITY_INVALID || dev->telemetry.quality == GNSS_QUALITY_NO_FIX) {
                            dev->telemetry.quality = (dev->telemetry.fix_type == GNSS_FIX_3D) ? GNSS_QUALITY_3D_FIX : GNSS_QUALITY_2D_FIX;
                        }
                    } else {
                        dev->telemetry.position_valid = false;
                        dev->telemetry.altitude_valid = false;
                        dev->telemetry.is_valid = false;
                        dev->telemetry.quality = GNSS_QUALITY_NO_FIX;
                        dev->telemetry.invalid_reads_count++;
                    }
                } else if (msg_id == 0x12 /* UBX_ID_VELNED */ && payload_len >= 36) {
                    int32_t gspeed = (int32_t)(buffer[p + 20] | (buffer[p + 21] << 8) | (buffer[p + 22] << 16) | (buffer[p + 23] << 24));
                    int32_t head = (int32_t)(buffer[p + 24] | (buffer[p + 25] << 8) | (buffer[p + 26] << 16) | (buffer[p + 27] << 24));

                    dev->telemetry.speed_mps = (float)gspeed / 100.0f;
                    dev->telemetry.heading_deg = (float)head / 100000.0f;
                    dev->telemetry.speed_valid = (dev->telemetry.fix_type != GNSS_FIX_NONE);
                    dev->telemetry.heading_valid = (dev->telemetry.speed_valid && dev->telemetry.speed_mps > 0.3f);
                } else if (msg_id == 0x06 /* UBX_ID_SOL */ && payload_len >= 52) {
                    uint8_t fix = buffer[p + 10];
                    if (fix == 3) {
                        dev->telemetry.fix_type = GNSS_FIX_3D;
                        dev->telemetry.quality = GNSS_QUALITY_3D_FIX;
                    } else if (fix == 2) {
                        dev->telemetry.fix_type = GNSS_FIX_2D;
                        dev->telemetry.quality = GNSS_QUALITY_2D_FIX;
                    } else {
                        dev->telemetry.fix_type = GNSS_FIX_NONE;
                        dev->telemetry.quality = GNSS_QUALITY_NO_FIX;
                        dev->telemetry.position_valid = false;
                        dev->telemetry.altitude_valid = false;
                        dev->telemetry.speed_valid = false;
                        dev->telemetry.is_valid = false;
                    }
                    dev->telemetry.satellites_used = buffer[p + 47];
                } else if (msg_id == 0x30 /* UBX_ID_SVINFO */ && payload_len >= 8) {
                    uint8_t num_ch = buffer[p + 4];
                    dev->telemetry.satellites_in_view = num_ch;

                    uint8_t max_cno = 0;
                    for (size_t ch = 0; ch < num_ch; ch++) {
                        size_t offset = p + 8 + (ch * 12);
                        if (offset + 4 < length) {
                            uint8_t cno = buffer[offset + 4];
                            if (cno > max_cno) max_cno = cno;
                        }
                    }
                    dev->telemetry.avg_cn0_dbhz = (float)max_cno;
                }
            }
        }
    }

    /* 2. Feed stream byte-by-byte into NMEA sentence state machine */
    for (size_t i = 0; i < length; i++) {
        gnss_ublox_feed_byte(dev, buffer[i]);
    }

    return ESP_OK;
}

