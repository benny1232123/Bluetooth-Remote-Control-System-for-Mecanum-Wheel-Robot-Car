#include "qr_frame.h"

static bool is_digit(uint8_t c)
{
    return c >= '0' && c <= '9';
}

bool qr_feed(qr_frame_t *frame, uint8_t byte, int32_t *value)
{
    frame->buf[frame->count] = byte;
    frame->count++;

    if (frame->count < QR_FRAME_LEN)
        return false;

    frame->count = 0;

    if (frame->buf[3] != '+')
        return false;

    if (!is_digit(frame->buf[0]) || !is_digit(frame->buf[1]) || !is_digit(frame->buf[2]) ||
        !is_digit(frame->buf[4]) || !is_digit(frame->buf[5]) || !is_digit(frame->buf[6]))
        return false;

    *value = (frame->buf[0] - '0') * 100000 +
             (frame->buf[1] - '0') * 10000 +
             (frame->buf[2] - '0') * 1000 +
             (frame->buf[4] - '0') * 100 +
             (frame->buf[5] - '0') * 10 +
             (frame->buf[6] - '0');

    return true;
}
