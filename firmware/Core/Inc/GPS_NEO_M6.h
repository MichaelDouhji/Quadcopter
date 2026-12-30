/**
  ******************************************************************************
  * @file    gps_neo6m.h
  * @brief   u-blox NEO-6M GPS driver (STM32 HAL, UART + Circular DMA)
  *
  * Uses Circular-mode DMA so the hardware is ALWAYS receiving, with no gap
  * where bytes could be lost (unlike Normal-mode DMA, which briefly stops
  * between an idle event and the next re-arm call). The RX event callback
  * tracks a moving read position, assembles lines byte-by-byte from newly
  * arrived data, and parses each complete line as soon as it's found.
  *
  * REQUIRES: DMA RX enabled for the chosen UART in CubeMX, Mode = CIRCULAR
  * (not Normal). This generates a hdma_usartX_rx handle linked to
  * huartX.hdmarx automatically.
  ******************************************************************************
  */
#ifndef GPS_NEO6M_H
#define GPS_NEO6M_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

#define GPS_DMA_BUF_LEN   512U  /* circular capture buffer */
#define GPS_LINE_BUF_LEN  96U   /* max length of one NMEA sentence */

typedef struct {
    UART_HandleTypeDef *huart;

    /* --- Circular DMA capture buffer: continuously filled by hardware --- */
    uint8_t  dma_buf[GPS_DMA_BUF_LEN];
    uint16_t old_pos;                 /* our last-read position within dma_buf */

    /* --- Line assembly: persists across callback invocations, since a
     * line can be split across two separate DMA events --- */
    char    line_acc[GPS_LINE_BUF_LEN];
    uint8_t line_acc_pos;

    /* --- Debug tap: latest complete raw line (untouched by parsing),
     * for optional inspection from the main loop --- */
    char              last_line[GPS_LINE_BUF_LEN];
    volatile uint8_t  last_line_new;

    /* --- Parsed state (updated whenever a relevant sentence completes) --- */
    uint8_t  fix_valid;
    uint8_t  satellites;
    float    latitude;
    float    longitude;
    float    altitude_m;
    float    speed_kmh;
    float    course_deg;
    uint32_t utc_time;
} GPS_t;

/* Initializes the struct and starts continuous circular DMA reception.
 * Call once at startup, after the UART + its DMA are already initialized. */
void GPS_Init(GPS_t *gps, UART_HandleTypeDef *huart);

/*
 * Call this from your project's HAL_UARTEx_RxEventCallback(). Parses any
 * newly arrived bytes immediately (in interrupt context) -- this is
 * lightweight (a handful of atof/atoi calls per sentence, a few times a
 * second), so it's fine here, but keep that in mind if you ever add
 * something heavier downstream.
 */
void GPS_UART_RxEventCallback(GPS_t *gps, UART_HandleTypeDef *huart, uint16_t Size);

/* No longer required for parsing (that now happens in the callback), but
 * kept as a harmless no-op so existing call sites don't need to change. */
void GPS_Process(GPS_t *gps);

#ifdef __cplusplus
}
#endif

#endif /* GPS_NEO6M_H */
