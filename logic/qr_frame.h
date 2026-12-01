#ifndef LOGIC_QR_FRAME_H
#define LOGIC_QR_FRAME_H

#include <stdbool.h>
#include <stdint.h>

/*
 * 7-byte ASCII frame from the barcode scanner: "XYZ+ABC" -> 123456.
 * The firmware only uses this path when BT_USE_UART5 is 0.
 *
 * Unlike the original atoi() based code, all six characters must be digits;
 * a malformed window is dropped instead of being partially parsed.
 */

#define QR_FRAME_LEN 7

typedef struct
{
    uint8_t buf[QR_FRAME_LEN];
    uint8_t count;
} qr_frame_t;

/* Feed one received byte; returns true when a complete valid frame is decoded. */
bool qr_feed(qr_frame_t *frame, uint8_t byte, int32_t *value);

#endif /* LOGIC_QR_FRAME_H */
