#include "wit_frame.h"

bool wit_feed(wit_frame_t *frame, uint8_t byte, wit_sample_t *out)
{
    frame->buf[frame->count] = byte;

    if (frame->count == 0)
    {
        if (byte == 0x55)
            frame->count++;
        return false;
    }

    if (frame->count == 1)
    {
        if (byte == 0x52)
            frame->count++;
        else
            frame->count = 0;
        return false;
    }

    frame->count++;

    if (frame->count < WIT_FRAME_LEN)
        return false;

    out->yaw_raw = (int16_t)(((int16_t)frame->buf[18] << 8) | frame->buf[17]);
    out->wz_raw = (int16_t)(((int16_t)frame->buf[7] << 8) | frame->buf[6]);
    frame->count = 0;

    return true;
}

float wit_yaw_deg(int16_t raw)
{
    return (float)raw / 32768.0f * 180.0f;
}

float wit_wz(int16_t raw)
{
    return (float)raw / 32768.0f * 2000.0f;
}
