#pragma once
// How a silent base station looks for its rocket on other regions' rendezvous
// channels (serviceRegionSweep in main.cpp).
//
// Region on Automatic: one sweep over every channel, then home, and the base
// station follows the region the rocket reports.
//
// Region picked by hand: the pick stands, and the base station never transmits
// outside it.  It used to skip the search altogether (#2018, "it could only
// find the rocket on a channel the picked region doesn't allow"), so a base
// station picked to IREC and a rocket on US sat side by side in silence and
// nothing said why (bench 2026-12-28).  Listening is allowed anywhere: it now
// takes one short look at a time, the likeliest channel first, and is home the
// rest of the time, where a rocket in the picked region appears.  A rocket it
// hears elsewhere is reported to the app ("lrr"), not followed.
// Pure, for the host tests.
#include <stddef.h>
#include <stdint.h>

namespace bs_region_sweep {

// Home between two looks with a region picked by hand.  Longer on a saved
// channel (IREC), where the silence recovery also leaves home (10 s of 40).
constexpr uint32_t kPickedHomeMs     = 12000;
constexpr uint32_t kPickedHomeKeptMs = 60000;
// On a hit, the longest wait for the frame that names the rocket's region (one
// in six; ~3 s at the normal rate).
constexpr uint32_t kPickedHeardMs    = 30000;

constexpr uint32_t pickedHomeMs(bool on_kept) { return on_kept ? kPickedHomeKeptMs : kPickedHomeMs; }

// Move the entry at `mhz`/`bw_khz` to position `at`, keeping the others' order.
// Returns the next free position: at + 1, or `at` when it is not in the list
// past `at`.
template <typename Channel>
size_t bringForward(Channel* list, size_t n, size_t at, float mhz, float bw_khz)
{
    for (size_t i = at; i < n; i++)
    {
        if (list[i].mhz != mhz || list[i].bw_khz != bw_khz) continue;
        const Channel hit = list[i];
        for (size_t j = i; j > at; j--) list[j] = list[j - 1];
        list[at] = hit;
        return at + 1;
    }
    return at;
}

// The channel of the next look.  A rocket heard at home since the last look
// starts the search over at the likeliest channel; one heard on a look leaves
// the cursor on its channel, so the next look goes straight back there.
constexpr size_t lookIndex(size_t cursor, size_t n, bool heard_at_home_since)
{
    return (n == 0 || heard_at_home_since) ? 0 : cursor % n;
}

enum class OnReport : uint8_t
{
    Follow,   // Automatic, or the picked region itself: the session moves here
    Report,   // another region than the picked one: tell the app and go home
};

constexpr OnReport onReport(bool picked, uint8_t rocket_region, uint8_t own_region)
{
    return (picked && rocket_region != own_region) ? OnReport::Report : OnReport::Follow;
}

}  // namespace bs_region_sweep
