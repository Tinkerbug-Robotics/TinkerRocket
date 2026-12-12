#pragma once
// The region a base station takes from its rockets' reports (#2004).
//
// Each v7 SLOW frame says which LoRa region the rocket transmits under.  The
// base station used to follow whichever rocket reported last, so two rockets
// that disagreed (one with an override, or one still on a region saved
// somewhere else until its own fix latches) flipped it on every SLOW frame:
// a flash write, a new power pick, a settings push and, on the ground, a move
// to the rendezvous each time.
//
// The rule (owner decision 2026-12-11: "just don't flip"): the first region a
// rocket reports is picked, and the base station stays on it while any rocket
// it still hears reports it.  It moves to a reported region only when no
// rocket heard within fresh_ms reports the picked one any more: the one
// change a lone rocket makes when its own fix overrules the region it booted
// with, or every rocket having moved.  Pure, for the host tests.
#include <stddef.h>
#include <stdint.h>

namespace bs_region_follow {

constexpr uint8_t kNone = 0;   // LORA_REGION_NONE

struct Heard
{
    bool     active = false;
    uint8_t  region = kNone;      // the latest region this rocket reported
    uint32_t last_seen_ms = 0;    // any frame from it
};

enum class Verdict : uint8_t
{
    Same,     // the picked region again: nothing to do
    Follow,   // take the reported region
    Stay,     // another rocket still reports the picked one: keep it
};

// picked: the region taken from a report this power-on (kNone: none yet).
// heard[n]: every tracked rocket, the reporter's own entry already updated.
// *holder: the index of a rocket that keeps the picked region, on Stay.
inline Verdict decide(uint8_t picked, uint8_t reported, const Heard* heard, size_t n,
                      uint32_t now_ms, uint32_t fresh_ms, int* holder = nullptr)
{
    if (holder) *holder = -1;
    if (reported == picked) return Verdict::Same;
    if (picked == kNone) return Verdict::Follow;
    for (size_t i = 0; i < n; i++)
    {
        const Heard& h = heard[i];
        if (!h.active || h.region != picked || h.last_seen_ms == 0) continue;
        if ((uint32_t)(now_ms - h.last_seen_ms) > fresh_ms) continue;
        if (holder) *holder = (int)i;
        return Verdict::Stay;
    }
    return Verdict::Follow;
}

}  // namespace bs_region_follow
