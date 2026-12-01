// rg/ticket_wait.h - wait on a g2m ticket in short slices so a stop request cannot hang the caller.
// WorldTerrain's non-pool callers (render view, fields, roads) wait through this; `stop` is checked between slices
// (service shutdown, WorldTerrain::cancel_waits). Header-only so a test can drive it with a fake ticket.
#pragma once

#include <chrono>

namespace rg {

// Returns true once the ticket reached a terminal state, false as soon as stop() holds after a slice ran out.
// TicketT needs `bool wait_for(std::chrono::milliseconds) const`.
template <class TicketT, class StopFn>
bool wait_ticket_or_stop(const TicketT& ticket, StopFn&& stop,
                         std::chrono::milliseconds slice = std::chrono::milliseconds(50)) {
    while (!ticket.wait_for(slice)) {
        if (stop()) return false;
    }
    return true;
}

} // namespace rg
