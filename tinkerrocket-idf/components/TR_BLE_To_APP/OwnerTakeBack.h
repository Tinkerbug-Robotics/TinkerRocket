#pragma once

#include <atomic>
#include <stdint.h>

// ============================================================================
// Taking a board back when its owner code is lost for good (#2157).
//
// Reconnecting the battery (on a base station: switching it off and on) lets
// any phone name a new owner for two minutes. OwnerGate.h has the rest of the
// owner code. This header has the window's clock; what counts as a reconnected
// battery is each board's own (battery_return_policy.h on a rocket).
//
// It never opens with the flight computer on, and turning that on closes it, so
// a rocket on the pad or in the air cannot be taken over this way.
//
// Opened, closed and serviced by the loop task. The Bluetooth host task reads
// it, and closes it once the board has a new owner. One word, so neither can
// see half a change.
// ============================================================================

namespace tr_owner
{

inline constexpr uint32_t kTakeBackMs = 120000;

class TakeBackWindow
{
public:
    void open(uint32_t now_ms) { until_.store((now_ms + kTakeBackMs) | 1u); }   // 0 = closed
    void close() { until_.store(0); }

    // 1 to 120 while it is open, 0 once it is closed or over.
    uint8_t secondsLeft(uint32_t now_ms) const
    {
        const uint32_t until = until_.load();
        const int32_t  left  = (int32_t)(until - now_ms);
        if (until == 0 || left <= 0) return 0;
        const int32_t s = (left + 999) / 1000;
        return (uint8_t)(s > 120 ? 120 : s);
    }

    bool isOpen(uint32_t now_ms) const { return secondsLeft(now_ms) != 0; }

    // On every pass of the loop: closes a window that is over, so that it does
    // not come back when the clock has gone halfway round, 25 days on.
    void service(uint32_t now_ms)
    {
        uint32_t until = until_.load();
        if (until != 0 && !isOpen(now_ms)) until_.compare_exchange_strong(until, 0);
    }

private:
    std::atomic<uint32_t> until_{0};
};

}  // namespace tr_owner
