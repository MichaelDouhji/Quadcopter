/**
  ******************************************************************************
  * @file    flight_frame.h
  * @brief   Shared 13-byte control frame definition -- used identically by
  *          the ESP32 TX, ESP32 RX, and STM32 sides so all three speak the
  *          exact same wire format.
  *
  *          Byte layout (13 bytes total):
  *            0:    head1     0xAA
  *            1:    head2     0x55
  *            2:    mode      FlightMode_t
  *            3-4:  axis1     roll rate (deg/s) | roll angle (deg*10) | target X (cm)
  *            5-6:  axis2     pitch rate (deg/s) | pitch angle (deg*10) | target Y (cm)
  *            7-8:  axis3     yaw rate (deg/s) [all modes] | target Z (cm) in POSITION
  *            9-10: thrust    direct thrust 0-1000 [RATE/ANGLE] | target yaw heading deg*10 [POSITION]
  *            11:   flags     bit0 = armed
  *            12:   checksum  XOR over bytes 2..11 (10 bytes: mode..flags)
  ******************************************************************************
  */
#ifndef FLIGHT_FRAME_H
#define FLIGHT_FRAME_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FRAME_HEAD1          0xAAU
#define FRAME_HEAD2          0x55U
#define FRAME_SIZE           13U
#define FRAME_CHECKSUM_LEN   10U   /* bytes 2..11 inclusive: mode + axis1 + axis2 + axis3 + thrust + flags */

#define FLAG_ARMED           0x01U

typedef enum {
    MODE_RATE     = 0,  /* axis1/axis2/axis3 = roll/pitch/yaw RATE setpoints (deg/s), thrust = direct 0-1000 */
    MODE_ANGLE    = 1,  /* axis1/axis2 = roll/pitch ANGLE setpoints (deg*10), axis3 = yaw RATE (deg/s), thrust = direct 0-1000 */
    MODE_POSITION = 2   /* axis1/axis2/axis3 = target X/Y/Z (cm), thrust field repurposed as target yaw heading (deg*10) */
} FlightMode_t;

#pragma pack(push, 1)
typedef struct {
    uint8_t  head1;
    uint8_t  head2;
    uint8_t  mode;
    int16_t  axis1;
    int16_t  axis2;
    int16_t  axis3;
    int16_t thrust;
    uint8_t  flags;
    uint8_t  checksum;
} ControlFrame_t;
#pragma pack(pop)

/* Convenience union: lets TX/RX code treat a frame as either the typed
 * struct or a flat byte array (needed for esp_now_send / uart_write_bytes /
 * building it up byte-by-byte in the STM32 parser) without any manual
 * serialization code. */
typedef union {
    ControlFrame_t frame;
    uint8_t        raw[FRAME_SIZE];
} ControlFrameUnion_t;

/* Compile-time check that #pragma pack actually produced exactly 13 bytes
 * on this toolchain -- if this line ever fails to compile, the struct
 * picked up padding somewhere and the wire format is NOT what you expect. */
typedef char ControlFrame_SizeCheck[(sizeof(ControlFrame_t) == FRAME_SIZE) ? 1 : -1];

/* XOR checksum over `len` bytes starting at `data`. Used identically to
 * compute the checksum on TX and to verify it on RX. */
static inline uint8_t Calculate_Checksum(const uint8_t *data, uint8_t len)
{
    uint8_t chk = 0U;
    for (uint8_t i = 0U; i < len; i++)
    {
        chk ^= data[i];
    }
    return chk;
}

#ifdef __cplusplus
}
#endif

#endif /* FLIGHT_FRAME_H */
