/**
  ******************************************************************************
  * @file    stm32_parser.c
  * @brief   Implements the WAIT_HEAD1 / WAIT_HEAD2 / READ_PAYLOAD /
  *          VERIFY_CHECKSUM state machine, frame decoding into
  *          CurrentSetpoints_t, and the 300ms failsafe timeout.
  ******************************************************************************
  */
#include "stm32_parser.h"

/* Publicly readable by the control loop; only ever written inside the
 * critical sections below. */
volatile CurrentSetpoints_t CurrentSetpoints = {0};

typedef enum {
    PARSE_WAIT_HEAD1 = 0,
    PARSE_WAIT_HEAD2,
    PARSE_READ_PAYLOAD,
    PARSE_VERIFY_CHECKSUM
} ParserState_t;

static ParserState_t       parser_state = PARSE_WAIT_HEAD1;
static ControlFrameUnion_t rx_u;
static uint8_t             payload_idx;

/* Converts a verified ControlFrame_t into CurrentSetpoints_t and publishes
 * it atomically. See flight_frame.h / stm32_parser.h for what each field
 * means in each mode. */
static void decode_frame(const ControlFrame_t *f)
{
    CurrentSetpoints_t local;
    local.mode             = (FlightMode_t)f->mode;
    local.armed             = (f->flags & FLAG_ARMED) ? 1U : 0U;
    local.last_update_tick  = HAL_GetTick();

    switch (local.mode)
    {
        case MODE_RATE:
            local.axis1_sp = (float)f->axis1;            /* deg/s */
            local.axis2_sp = (float)f->axis2;             /* deg/s */
            local.axis3_sp = (float)f->axis3;              /* deg/s */
            local.aux_sp   = (float)f->thrust / 1000.0f;    /* 0-1000 -> 0.0-1.0 */
            break;

        case MODE_ANGLE:
            local.axis1_sp = (float)f->axis1 / 10.0f;      /* deg*10 -> deg */
            local.axis2_sp = (float)f->axis2 / 10.0f;      /* deg*10 -> deg */
            local.axis3_sp = (float)f->axis3;               /* deg/s -- yaw stays rate-controlled */
            local.aux_sp   = (float)f->thrust / 1000.0f;    /* 0-1000 -> 0.0-1.0 */
            break;

        case MODE_POSITION:
            local.axis1_sp = (float)f->axis1 / 100.0f;     /* cm -> m: target X */
            local.axis2_sp = (float)f->axis2 / 100.0f;      /* cm -> m: target Y */
            local.axis3_sp = (float)f->axis3 / 100.0f;      /* cm -> m: target Z */
            local.aux_sp   = (float)f->thrust / 10.0f;      /* deg*10 -> deg: target yaw heading */
            break;

        default:
            /* Unrecognized mode byte -- treat the whole frame as invalid.
             * Do NOT publish; let the timeout below catch it if this
             * persists. */
            return;
    }

    /* Critical section: the control loop must never observe a
     * half-updated struct. Bare-metal: a short IRQ-disable is sufficient
     * since this write is a handful of float stores, done in a few dozen
     * cycles. If you move the STM32 side onto FreeRTOS, replace this with
     * a mutex (or better, a lock-free double-buffer swap) instead of
     * disabling interrupts globally. */
    __disable_irq();
    CurrentSetpoints = *(volatile CurrentSetpoints_t *)&local;
    __enable_irq();
}

void STM32_Parse_UART_Byte(uint8_t byte)
{
    switch (parser_state)
    {
        case PARSE_WAIT_HEAD1:
            if (byte == FRAME_HEAD1)
            {
                rx_u.raw[0] = byte;
                parser_state = PARSE_WAIT_HEAD2;
            }
            /* else: noise/garbage -- stay here waiting for a real sync byte */
            break;

        case PARSE_WAIT_HEAD2:
            if (byte == FRAME_HEAD2)
            {
                rx_u.raw[1] = byte;
                payload_idx = 2U;
                parser_state = PARSE_READ_PAYLOAD;
            }
            else if (byte != FRAME_HEAD1)
            {
                parser_state = PARSE_WAIT_HEAD1; /* false start, resync */
            }
            /* else byte == FRAME_HEAD1 again: stay here, handles a stray
             * repeated 0xAA gracefully instead of resetting unnecessarily */
            break;

        case PARSE_READ_PAYLOAD:
            rx_u.raw[payload_idx++] = byte;
            /* Payload is bytes 2..11 (mode..flags) = FRAME_CHECKSUM_LEN bytes.
             * Once we've filled index 11, the next byte is the checksum. */
            if (payload_idx >= (2U + FRAME_CHECKSUM_LEN))
            {
                parser_state = PARSE_VERIFY_CHECKSUM;
            }
            break;

        case PARSE_VERIFY_CHECKSUM:
        {
            rx_u.raw[12] = byte; /* the checksum byte itself, index 12 */
            uint8_t expected = Calculate_Checksum(&rx_u.raw[2], FRAME_CHECKSUM_LEN);
            if (expected == byte)
            {
                decode_frame(&rx_u.frame);
            }
            /* else: corrupt frame (bad checksum) -- silently dropped.
             * A single dropped frame is fine; if frames keep failing,
             * STM32_Check_Frame_Timeout() below will trigger failsafe. */
            parser_state = PARSE_WAIT_HEAD1;
            break;
        }

        default:
            parser_state = PARSE_WAIT_HEAD1;
            break;
    }
}

void STM32_Check_Frame_Timeout(void)
{
    if ((HAL_GetTick() - CurrentSetpoints.last_update_tick) > FRAME_TIMEOUT_MS)
    {
        __disable_irq();
        CurrentSetpoints.armed    = 0U;
        CurrentSetpoints.axis1_sp = 0.0f;
        CurrentSetpoints.axis2_sp = 0.0f;
        CurrentSetpoints.axis3_sp = 0.0f;
        CurrentSetpoints.aux_sp   = 0.0f;
        __enable_irq();
    }
}
