#include "bt_cmd.h"

bt_cmd_t bt_decode(uint8_t raw, bool hold_mode)
{
    bt_cmd_t cmd;

    cmd.key = raw;
    cmd.is_press = true;
    cmd.valid = true;

    if (raw == 0)
    {
        cmd.valid = false;
        return cmd;
    }

    if (raw >= 'a' && raw <= 'z')
    {
        cmd.key = (uint8_t)(raw - 'a' + 'A');
        cmd.is_press = true;
    }
    else if (raw >= 'A' && raw <= 'Z')
    {
        cmd.is_press = hold_mode ? false : true;
    }

    return cmd;
}
