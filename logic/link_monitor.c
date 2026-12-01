#include "link_monitor.h"

bool link_timed_out(uint32_t now, uint32_t last_rx, uint32_t timeout_ticks)
{
    return (uint32_t)(now - last_rx) > timeout_ticks;
}

bool heartbeat_due(uint32_t now, uint32_t last_tx, uint32_t period_ticks)
{
    return (uint32_t)(now - last_tx) >= period_ticks;
}
