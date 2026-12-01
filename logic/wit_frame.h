#ifndef LOGIC_WIT_FRAME_H
#define LOGIC_WIT_FRAME_H

#include <stdbool.h>
#include <stdint.h>

/*
 * Byte-level frame parser for the WIT serial IMU as wired to USART3.
 * Keeps the original firmware's behaviour: wait for 0x55 0x52, then consume
 * bytes until the 21-byte window is full and decode two little-endian words.
 */

#define WIT_FRAME_LEN 21

typedef struct
{
    int16_t yaw_raw;
    int16_t wz_raw;
} wit_sample_t;

typedef struct
{
    uint8_t buf[22];
    uint8_t count;
} wit_frame_t;

/* Feed one received byte; returns true when a sample was decoded. */
bool wit_feed(wit_frame_t *frame, uint8_t byte, wit_sample_t *out);

/* Raw -> physical units, matching the arithmetic used on the MCU. */
float wit_yaw_deg(int16_t raw);
float wit_wz(int16_t raw);

#endif /* LOGIC_WIT_FRAME_H */
