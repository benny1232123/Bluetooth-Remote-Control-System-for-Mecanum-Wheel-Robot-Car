#include "servo_slew.h"

uint16_t servo_slew(uint16_t current, uint16_t target, uint16_t step)
{
    uint32_t value = current;

    if (value < target)
    {
        value += step;
        if (value > target)
            value = target;
    }
    else if (value > target)
    {
        value = (value > step) ? (value - step) : target;
    }

    return (uint16_t)value;
}
