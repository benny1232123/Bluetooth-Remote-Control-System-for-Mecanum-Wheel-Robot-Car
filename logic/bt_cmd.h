#ifndef LOGIC_BT_CMD_H
#define LOGIC_BT_CMD_H

#include <stdbool.h>
#include <stdint.h>

/*
 * Normalisation of the single-byte Bluetooth protocol.
 * Lower-case letter = press, upper-case letter = release (in hold mode);
 * anything else is passed through as a press.
 */

typedef struct
{
    uint8_t key;   /* upper-case letter, or the raw byte for digits/symbols */
    bool is_press; /* false only for upper-case input in hold mode        */
    bool valid;    /* false for NUL, which the firmware ignores           */
} bt_cmd_t;

bt_cmd_t bt_decode(uint8_t raw, bool hold_mode);

#endif /* LOGIC_BT_CMD_H */
