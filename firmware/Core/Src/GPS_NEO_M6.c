/**
  ******************************************************************************
  * @file    gps_neo6m.c
  * @brief   u-blox NEO-6M GPS driver implementation (Circular DMA)
  ******************************************************************************
  */
#include "GPS_NEO_M6.h"
#include <string.h>
#include <stdlib.h>
#define RAD2DEG (180.0f / 3.14159265f)
#define DEG2RAD (3.14159265f / 180.0f)
    /* UBX Command: Change Baud Rate to 115200 (CFG-PRT) */
static const uint8_t UBX_CFG_PRT_115200[] = {
    0xB5, 0x62, 0x06, 0x00, 0x14, 0x00, 0x01, 0x00, 0x00, 0x00,
    0xD0, 0x08, 0x00, 0x00, 0x00, 0xC2, 0x01, 0x00, 0x07, 0x00,
    0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0xC0, 0x7E
};

/* UBX Command: Change Update Rate to 10Hz (CFG-RATE) */
static const uint8_t UBX_CFG_RATE_10HZ[] = {
    0xB5, 0x62, 0x06, 0x08, 0x06, 0x00, 0x64, 0x00, 0x01, 0x00,
    0x01, 0x00, 0x7A, 0x12
};
    
static int gps_split_fields(char *line, char *fields[], int max_fields)
{
    int count = 0;
    char *saveptr;
    char *tok = strtok_r(line, ",", &saveptr);
    while (tok != NULL && count < max_fields)
    {
        fields[count++] = tok;
        tok = strtok_r(NULL, ",", &saveptr);
    }
    return count;
}

static float gps_nmea_to_decimal(const char *raw, char hemisphere)
{
    if (raw == NULL || raw[0] == '\0')
    {
        return 0.0f;
    }
    float value = (float)atof(raw);
    float degrees = (float)((int)(value / 100.0f));
    float minutes = value - (degrees * 100.0f);
    float decimal = degrees + (minutes / 60.0f);
    if (hemisphere == 'S' || hemisphere == 'W')
    {
        decimal = -decimal;
    }
    return decimal;
}
static uint8_t ubx_wait_ack(UART_HandleTypeDef *huart, uint8_t cls, uint8_t id, uint32_t timeout_ms)
{
    uint8_t b; uint8_t state = 0;
    uint32_t start = HAL_GetTick();
    while ((HAL_GetTick() - start) < timeout_ms)
    {
        if (HAL_UART_Receive(huart, &b, 1, 20) != HAL_OK) continue;
        switch (state)
        {
            case 0: state = (b == 0xB5) ? 1 : 0; break;
            case 1: state = (b == 0x62) ? 2 : 0; break;
            case 2: state = (b == 0x05) ? 3 : 0; break;      /* ACK class */
            case 3:
                if (b == 0x01 || b == 0x00) {
                    uint8_t is_ack = (b == 0x01);
                    uint8_t payload[6];
                    if (HAL_UART_Receive(huart, payload, 6, 50) == HAL_OK &&
                        payload[2] == cls && payload[3] == id)
                        return is_ack;
                }
                state = 0; break;
        }
    }
    return 0U; /* timeout, no ACK/NAK seen */
}
/* $..GGA: time,lat,N/S,lon,E/W,fix_quality,satellites,hdop,altitude,M,... */
static void gps_parse_gga(GPS_t *gps, char *line)
{
    char *fields[15];
    int n = gps_split_fields(line, fields, 15);
    if (n < 10)
    {
        return;
    }
    gps->utc_time   = (uint32_t)atol(fields[1]);
    gps->latitude   = gps_nmea_to_decimal(fields[2], fields[3][0]);
    gps->longitude  = gps_nmea_to_decimal(fields[4], fields[5][0]);
    gps->fix_valid  = (atoi(fields[6]) != 0) ? 1U : 0U;
    gps->satellites = (uint8_t)atoi(fields[7]);
    gps->altitude_m = (float)atof(fields[9]);
}

/* $..RMC: time,status(A/V),lat,N/S,lon,E/W,speed_knots,course,date,... */
static void gps_parse_rmc(GPS_t *gps, char *line)
{
    char *fields[13];
    int n = gps_split_fields(line, fields, 13);
    if (n < 9)
    {
        return;
    }
    gps->utc_time   = (uint32_t)atol(fields[1]);
    gps->fix_valid  = (fields[2][0] == 'A') ? 1U : 0U;
    gps->latitude   = gps_nmea_to_decimal(fields[3], fields[4][0]);
    gps->longitude  = gps_nmea_to_decimal(fields[5], fields[6][0]);
    gps->speed_kmh  = (float)atof(fields[7]) * 1.852f;
    gps->course_deg = (float)atof(fields[8]);
}

static void gps_parse_line(GPS_t *gps, char *line)
{
    if (strlen(line) < 6U || line[0] != '$')
    {
        return;
    }
    if (strncmp(&line[3], "GGA", 3) == 0)
    {
        gps_parse_gga(gps, line);
    }
    else if (strncmp(&line[3], "RMC", 3) == 0)
    {
        gps_parse_rmc(gps, line);
    }
    /* GSA, GSV, VTG, GLL, TXT, ... ignored for now */
}

/* Appends one raw byte to the in-progress line. On '\n' the line is
 * complete: snapshot it into last_line (for debug dumping) BEFORE parsing,
 * since parsing mutates the buffer in place via strtok_r. */
static void gps_feed_byte(GPS_t *gps, char c)
{
    if (c == '\n')
    {
        gps->line_acc[gps->line_acc_pos] = '\0';

        memcpy(gps->last_line, gps->line_acc, (size_t)gps->line_acc_pos + 1U);
        gps->last_line_new = 1U;

        gps_parse_line(gps, gps->line_acc); /* mutates line_acc -- fine, we're done with it */
        gps->line_acc_pos = 0U;
    }
    else if (c != '\r')
    {
        if (gps->line_acc_pos < (GPS_LINE_BUF_LEN - 1U))
        {
            gps->line_acc[gps->line_acc_pos++] = c;
        }
        else
        {
            gps->line_acc_pos = 0U; /* overflow/corrupt line -- drop and resync */
        }
    }
}

void GPS_Init(GPS_t *gps, UART_HandleTypeDef *huart)
{
    memset(gps, 0, sizeof(*gps));
    gps->huart = huart;

    /* 1. UART is initially 9600. Command NEO-M7 to switch to 115200 baud */
    HAL_UART_Transmit(huart, (uint8_t*)UBX_CFG_PRT_115200, sizeof(UBX_CFG_PRT_115200), 1000);
    HAL_Delay(100);

    /* 2. Reconfigure STM32 UART peripheral to match 115200 baud */
    HAL_UART_DeInit(huart);
    huart->Init.BaudRate = 115200;
    if (HAL_UART_Init(huart) != HAL_OK)
    {
        /* Optional: Handle error */
    }
    HAL_Delay(400);

    /* 3. Command NEO-M7 to output data at 10Hz */
    HAL_UART_Transmit(huart, (uint8_t*)UBX_CFG_RATE_10HZ, sizeof(UBX_CFG_RATE_10HZ), 1000);
    HAL_Delay(100);

    /* 4. Start continuous circular DMA reception at the new speed */
    HAL_UARTEx_ReceiveToIdle_DMA(gps->huart, gps->dma_buf, GPS_DMA_BUF_LEN);
}

void GPS_UART_RxEventCallback(GPS_t *gps, UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart != gps->huart)
    {
        return;
    }

    uint16_t pos = Size; /* HAL gives the current write position in the circular buffer */

    if (pos == gps->old_pos)
    {
        return; /* nothing new (shouldn't normally happen, but harmless) */
    }
    else if (pos > gps->old_pos)
    {
        /* No wraparound: new data is one contiguous chunk */
        for (uint16_t i = gps->old_pos; i < pos; i++)
        {
            gps_feed_byte(gps, (char)gps->dma_buf[i]);
        }
    }
    else
    {
        /* Wrapped around the end of the buffer: process the tail, then the head */
        for (uint16_t i = gps->old_pos; i < GPS_DMA_BUF_LEN; i++)
        {
            gps_feed_byte(gps, (char)gps->dma_buf[i]);
        }
        for (uint16_t i = 0; i < pos; i++)
        {
            gps_feed_byte(gps, (char)gps->dma_buf[i]);
        }
    }

    gps->old_pos = pos;
}

void GPS_Process(GPS_t *gps)
{
    (void)gps; /* parsing now happens directly in the RX event callback */
}

#define GPS_STABLE_FIX_COUNT  5
#define GPS_STABLE_TOL_M      3.0f

static uint8_t gps_stable_streak = 0U;
static float   gps_prev_lat = 0.0f, gps_prev_lon = 0.0f;

static float gps_delta_meters(float lat1, float lon1, float lat2, float lon2)
{
    float dlat_m = (lat2 - lat1) * 111320.0f;
    float dlon_m = (lon2 - lon1) * 111320.0f * cosf(lat1 * DEG2RAD);
    return sqrtf(dlat_m * dlat_m + dlon_m * dlon_m);
}

/* Call once per NEW fix, before checking gps_reference_established. */
static uint8_t gps_fix_is_settled(float lat, float lon)
{
    if (gps_stable_streak == 0U) {
        gps_prev_lat = lat; gps_prev_lon = lon;
        gps_stable_streak = 1U;
        return 0U;
    }
    float d = gps_delta_meters(gps_prev_lat, gps_prev_lon, lat, lon);
    gps_prev_lat = lat; gps_prev_lon = lon;
    gps_stable_streak = (d <= GPS_STABLE_TOL_M) ? (gps_stable_streak + 1U) : 1U;
    return (gps_stable_streak >= GPS_STABLE_FIX_COUNT) ? 1U : 0U;
}
