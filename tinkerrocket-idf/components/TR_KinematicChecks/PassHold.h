#pragma once
#include <cstdint>

// How long a condition has held without a break, in milliseconds: the launch,
// burnout, deployment and landing-impact checks ask for a hold.
//
// They used to count flight-loop passes, sized for the loop's 1,000 a second.
// With the navigation filter running, a Beetle V3's loop makes about 500 a
// second on the bench and 420 in a simulated flight (2026-12-30), so 250
// passes over 3 g took about 590 ms there, and the shortest such stretch in a
// logged boost is 376 ms.
//
// THE RULE.  Each pass on which the condition is met adds the time since the
// pass before, met or not: a pass's reading stands for the stretch that led up
// to it (the flight computer averages the IMU's samples over it).  A pass on
// which it is not met clears the hold.  At 1,000 passes a second the hold in
// milliseconds is the old count.
//
// No pass adds more than kMaxPassMs, so a stalled loop, or calls skipped while
// the IMU was stale, cannot turn two readings into a long hold.  A hold of a
// few milliseconds, there to throw out a single reading, also needs `passes`:
// on a slow loop one pass can be that long.

namespace tr {

struct PassHold
{
    static constexpr uint32_t kMaxPassMs = 10;

    uint32_t ms     = 0;   // held this long...
    uint32_t passes = 0;   // ...over this many passes in a row

    // One pass at now_ms, on any clock that keeps running between passes.
    // Call it on every pass, or the first one after a gap adds up to
    // kMaxPassMs.  The first pass ever adds no time: there is none before it.
    void step(bool met, uint32_t now_ms)
    {
        uint32_t dt = clock_ok_ ? (uint32_t)(now_ms - last_ms_) : 0u;
        if (dt > kMaxPassMs) dt = kMaxPassMs;
        last_ms_  = now_ms;
        clock_ok_ = true;
        if (!met)
        {
            ms = 0;
            passes = 0;
            return;
        }
        if (ms < kFull) ms += dt;
        if (passes < kFull) passes++;
    }

private:
    static constexpr uint32_t kFull = 0x7FFFFFFFu;   // stop there, never wrap

    uint32_t last_ms_  = 0;
    bool     clock_ok_ = false;
};

}  // namespace tr
