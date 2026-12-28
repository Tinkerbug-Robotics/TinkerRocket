#pragma once
// #1730: hold the Out Computer poll while a launch detector is counting.
//
// The poll and the app command it carries run on the flight loop, ahead of
// launch detection in the same pass. A normal pass costs a few ms, but a
// config command whose cached bytes miss falls back to two I2C reads with
// 100 ms timeouts, and its handler writes NVS: the worst case holds the loop
// about 0.3 s. A pass like that at ignition delays the pass that confirms
// launch by as much, and past 133 ms at 3,840 Hz it also overflows the IMU
// queue (ISM6_QUEUE_DEPTH 512), which drops the oldest samples.
//
// So while a detector is part way through its run
// (TR_KinematicChecks::launchCounting(): a push the accelerometer is counting
// speed over, from its first sample above 2 g, or the baro-only climb count),
// the FC starts no poll. The primary path latches a median 162 ms and at most
// 394 ms after that first sample (50 logged boosts, TR_KinematicChecks.cpp,
// #2157), and the longest hold over those boosts is 435 ms, so a hold is
// short. A hold that runs past kMaxHoldMs with no launch polls
// again: a counter that sticks (an accelerometer reading over 2 g at rest, or
// a test mode that stops calling kinematicChecks with a count running) must
// not cut the app off for the rest of the pad wait. A poll the hold skips
// costs nothing: the OC repeats a command for a number of polls, not of
// milliseconds, so a held command is served on the next poll.
//
// It does not help a slow pass that started just before ignition.
#include <cstdint>

namespace OcPollHold {

constexpr uint32_t kMaxHoldMs = 1000;
// A poll pass that holds the loop longer than this is logged, with its
// command, so the bench shows what a command pass really costs.
constexpr uint32_t kSlowPassLogUs = 10000;

enum class Action : uint8_t
{
    Poll,         // no detector counting
    Hold,         // a detector is counting: skip the poll this pass
    PollPastCap,  // counting for kMaxHoldMs with no launch: poll anyway
};

struct State
{
    bool     holding = false;
    bool     cap_reported = false;
    uint32_t since_ms = 0;
};

// Every pass, with the detector's state from the last kinematicChecks().
inline Action step(State& s, bool launch_counting, uint32_t now_ms)
{
    if (!launch_counting)
    {
        s = State{};
        return Action::Poll;
    }
    if (!s.holding)
    {
        s.holding = true;
        s.since_ms = now_ms;
    }
    return ((uint32_t)(now_ms - s.since_ms) < kMaxHoldMs) ? Action::Hold : Action::PollPastCap;
}

// True once per hold that ran past the cap, for its one log line.
inline bool reportCap(State& s)
{
    if (s.cap_reported) return false;
    s.cap_reported = true;
    return true;
}

}  // namespace OcPollHold
