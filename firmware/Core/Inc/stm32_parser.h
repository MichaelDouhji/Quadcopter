/**
  ******************************************************************************
  * @file    stm32_parser.h
  * @brief   Non-blocking byte-wise parser for ControlFrame_t arriving over
  *          UART1, plus the shared CurrentSetpoints_t your control loop
  *          reads from.
  ******************************************************************************
  */
#ifndef STM32_PARSER_H
#define STM32_PARSER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "flight_frame.h"

#define FRAME_TIMEOUT_MS  300U

/* Decoded, ready-to-use setpoints for your control loop. Field meaning
 * depends on `mode` -- see FlightMode_t in flight_frame.h:
 *   MODE_RATE:     axis1_sp/axis2_sp/axis3_sp = roll/pitch/yaw rate (deg/s), aux_sp = thrust (0.0-1.0)
 *   MODE_ANGLE:    axis1_sp/axis2_sp = roll/pitch angle (deg), axis3_sp = yaw rate (deg/s), aux_sp = thrust (0.0-1.0)
 *   MODE_POSITION: axis1_sp/axis2_sp/axis3_sp = target X/Y/Z (meters), aux_sp = target yaw heading (deg)
 */
typedef struct {
    FlightMode_t mode;
    float        axis1_sp;
    float        axis2_sp;
    float        axis3_sp;
    float        aux_sp;
    uint8_t      armed;
    uint32_t     last_update_tick; /* HAL_GetTick() at the last VALID frame accepted */
} CurrentSetpoints_t;

/* The single shared instance the control loop reads from. Only ever
 * written via the critical section inside decode_frame() in stm32_parser.c --
 * treat it as read-only everywhere else. */
extern volatile CurrentSetpoints_t CurrentSetpoints;

/* Feed one incoming UART byte at a time into the frame state machine.
 * Call this from wherever bytes arrive -- a UART RX interrupt
 * (HAL_UART_RxCpltCallback, 1 byte at a time), or by adapting the
 * circular-DMA + idle-line pattern already used for the GPS driver in
 * this project (feed each newly-arrived byte from the DMA buffer through
 * this function instead of straight to an NMEA line assembler). */
void STM32_Parse_UART_Byte(uint8_t byte);

/* Call this once per main loop iteration. If no valid frame has been
 * accepted within FRAME_TIMEOUT_MS, forces armed=false and zeroes every
 * setpoint -- this is your RC-link failsafe. */
void STM32_Check_Frame_Timeout(void);

#ifdef __cplusplus
}
#endif

#endif /* STM32_PARSER_H */
