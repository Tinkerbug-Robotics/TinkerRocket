#pragma once

#include <stdint.h>

// A LiPo pack that is nearly empty, on a board nobody is using: when the out
// computer switches itself off to save it (#2157, owner 2026-12-28).
//
// A board draws from its pack for as long as the pack is plugged in, flight
// computer on or off. The Beetle V3's pack switch opens at 6.38 V (PACK_OFF_V),
// which is about where a LiPo has to stop. The Beetle V4's opens at about 5.74 V, so that
// a LiFePO4 pack can fly on it, and that is far too low for a LiPo: a rocket put
// away with its pack plugged in would ruin it. So on such a board the out
// computer goes into deep sleep at kSleepBelowV, and draws next to nothing.
//
// The rules:
//
//   - Only on a board whose own switch opens under kSwitchSavesV. 0 = the
//     switch is not on record, which decides nothing: no sleep.
//   - Only a LiPo or Li-ion pack. A LiFePO4 pack may go down to the switch.
//   - Only on the ground with the flight computer off: not with the rail up,
//     not with arm consent up, not when the last flight on this board is not known
//     to be over (the flight token). A flight on a low pack goes on to the end.
//   - Never while anyone is using it: a phone connected, USB to a computer, an
//     update running or waiting to be confirmed.
//   - The pack has to read low for a whole minute. One reading over the line, or
//     one that failed, starts the minute again.
//   - Under kNoPackV there is no pack, only the USB supply.
//   - Not in the first ten minutes after a boot. Nothing but the battery (and
//     USB) coming off and back on wakes the board, and then the phone must have
//     the time to connect and be told why it was gone ("slp").
//
// NOT covered: a flight computer left on. It takes a LiPo down to the switch.
//
// Pure so the rules are host-tested (test_pack_sleep_policy). main.cpp owns the
// sleep itself.

namespace PackSleep {

inline constexpr float    kSleepBelowV  = 6.4f;      // 3.2 V a cell with next to no load
inline constexpr float    kNoPackV      = 5.5f;
inline constexpr float    kSwitchSavesV = 6.3f;      // a switch that opens from here up saves a LiPo itself
inline constexpr uint64_t kLowForMs     = 60 * 1000;
inline constexpr uint64_t kAwakeMs      = 10 * 60 * 1000;

// pack_off_v: PACK_OFF_V of the board header.
constexpr bool boardNeedsIt(float pack_off_v)
{
    return pack_off_v > 0.0f && pack_off_v < kSwitchSavesV;
}

struct Inputs
{
    bool     lipo          = false;
    bool     rail_on       = false;   // the flight computer's supply
    bool     consent_up    = false;   // arm consent, in flight or for a fire test
    bool     flight_open   = false;   // the flight token says a flight never ended
    bool     phone         = false;
    bool     usb           = false;   // a computer on the USB port
    bool     updating      = false;   // an update running, or not confirmed yet
    bool     volts_valid   = false;
    float    volts         = 0.0f;
    uint64_t since_boot_ms = 0;
};

struct Watch
{
    bool     low          = false;
    uint64_t low_since_ms = 0;
};

// Every pass with the rail off. True: go to sleep now.
inline bool due(Watch& w, const Inputs& in)
{
    const bool held = !in.lipo || in.rail_on || in.consent_up || in.flight_open ||
                      in.phone || in.usb || in.updating;
    const bool low  = in.volts_valid && in.volts >= kNoPackV && in.volts < kSleepBelowV;
    if (held || !low)
    {
        w.low = false;
        return false;
    }
    if (!w.low)
    {
        w.low          = true;
        w.low_since_ms = in.since_boot_ms;
    }
    return in.since_boot_ms >= kAwakeMs && in.since_boot_ms - w.low_since_ms >= kLowForMs;
}

// Whether the phone is still told that the run before this one ended this way.
constexpr bool tells(bool slept_last_run, uint64_t since_boot_ms)
{
    return slept_last_run && since_boot_ms < kAwakeMs;
}

}   // namespace PackSleep
