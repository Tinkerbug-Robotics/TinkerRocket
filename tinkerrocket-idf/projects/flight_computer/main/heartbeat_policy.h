#pragma once

#include <stdint.h>

#include "RocketComputerTypes.h"

// #2157: how many times the blue light flashes on each heartbeat.
//
//   PRELAUNCH          two flashes: a satellite fix has held, the out computer
//                      answers, and the board is waiting for launch.
//   every other state  one flash.
//
// The product needs a phone by design, and this does not replace it. It is the
// one thing the board can say by itself, with the light it already has, about
// whether it finished getting ready. It can only be seen with the bay open.
//
// What ONE flash does not mean: it does not mean safe, and it does not mean a
// launch would be missed. The pyro channels are live from Power On, and READY
// and INITIALIZATION both go to INFLIGHT on a launch.
//
// Never zero, whatever the state (#1137 item 1): after landing the light is
// all that someone looking for the rocket in a field has to see.
//
// The boot cues (boot_cue_policy.h) own the light while one is active; the
// caller does not start or draw a heartbeat then.

namespace HeartbeatPolicy {

inline uint8_t flashesFor(RocketState state)
{
    return state == PRELAUNCH ? 2 : 1;
}

// Draws one heartbeat: `flashes` flashes with a gap between them. Each step is
// timed from the pass that made the last change, not from the start of the
// beat, so a slow pass makes a step longer and never swallows the gap: two
// flashes stay two.
class Flasher
{
public:
    // Lights the first flash. Restarts the beat if one is still being drawn.
    void start(uint32_t now_ms, uint8_t flashes)
    {
        left_ = flashes;
        lit_ = flashes > 0;
        since_ms_ = now_ms;
    }

    void stop() { left_ = 0; lit_ = false; }

    // Call on every pass; true when lit() has changed.
    bool step(uint32_t now_ms, uint32_t flash_ms, uint32_t gap_ms)
    {
        if (left_ == 0) return false;
        if ((uint32_t)(now_ms - since_ms_) < (lit_ ? flash_ms : gap_ms)) return false;
        since_ms_ = now_ms;
        if (lit_) --left_;
        lit_ = !lit_;
        return true;
    }

    bool lit() const { return lit_; }

private:
    uint32_t since_ms_ = 0;
    uint8_t  left_ = 0;      // flashes not finished yet, the lit one included
    bool     lit_ = false;
};

}  // namespace HeartbeatPolicy
