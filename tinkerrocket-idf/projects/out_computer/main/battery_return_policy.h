#pragma once

#include <cmath>
#include <stdint.h>

#include "pack_sleep_policy.h"

// Was the battery taken off and put back while the flight computer was off?
// That is what lets a new owner take this board back when the owner code is
// lost (#2157, OwnerTakeBack.h).
//
// The board's own start says it when the battery comes off a rocket that is on:
// that empties the hold-up capacitor in seconds, and the start after it is a
// power-on (setup_oc asks for it). With the flight computer off the capacitor
// can keep the out computer awake for minutes, so there is no start to see.
// Then the voltage tells: the current monitor sits on the battery's own wire,
// ahead of the pack switch, so without a battery it reads next to nothing, on
// USB too.
//
//   - Two readings in a row without a battery, then one with it. They come once
//     a second, each the average of most of that second.
//   - A reading that failed says nothing, either way.
//
// Pure: tests_cpp/test_battery_return_policy.cpp.

namespace BatteryReturn {

inline constexpr float   kNoPackV       = PackSleep::kNoPackV;
inline constexpr uint8_t kReadingsWithout = 2;

class Watch
{
public:
    // One reading. True: the battery has just come back.
    bool onReading(bool read_ok, float volts)
    {
        if (!read_ok || !std::isfinite(volts)) return false;
        if (volts < kNoPackV)
        {
            if (without_ < kReadingsWithout) without_++;
            return false;
        }
        const bool came_back = without_ == kReadingsWithout;
        without_ = 0;
        return came_back;
    }

private:
    uint8_t without_ = 0;
};

}   // namespace BatteryReturn
