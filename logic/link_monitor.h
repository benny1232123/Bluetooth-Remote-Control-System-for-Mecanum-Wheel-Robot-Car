#ifndef LOGIC_LINK_MONITOR_H
#define LOGIC_LINK_MONITOR_H

#include <stdbool.h>
#include <stdint.h>

/*
 * Tick arithmetic for the Bluetooth link supervisor. Both helpers work on
 * free-running 32-bit tick counters and handle wraparound.
 */

/* True when no byte arrived for more than timeout_ticks ticks. */
bool link_timed_out(uint32_t now, uint32_t last_rx, uint32_t timeout_ticks);

/* True when the heartbeat byte is due. */
bool heartbeat_due(uint32_t now, uint32_t last_tx, uint32_t period_ticks);

#endif /* LOGIC_LINK_MONITOR_H */
