#pragma once

#include <stdint.h>

#include "RocketComputerTypes.h"   // LORA_FRAME_*, LORA_PYRO_FIRED_MASK

// Which LoRa frame goes next: a charge that just fired does not wait for its
// turn (#2157).
//
// FAST and SLOW frames go five to one, and only the SLOW one says what fired
// (LoraPyroReport.h), so the news could take 3 s. After a firing the next two
// frames are SLOW instead: about 1 s, and one of them may get lost. Never more
// than two in a row, so that several charges in a row still leave every third
// frame for the position.
//
// A receiver reads the type from the frame's header, not from its number, so a
// frame out of turn needs nothing from the base station, whatever its firmware.
//
// Pure: tests_cpp/test_fired_first_policy.cpp.

namespace FiredFirst {

inline constexpr uint8_t kFrames = 2;

class Order
{
public:
    // On every pass, before typeFor(): what the report would say now.
    void onReport(uint8_t pyro)
    {
        const uint8_t fired = pyro & LORA_PYRO_FIRED_MASK;
        if (fired & (uint8_t)~fired_) owed_ = kFrames;
        fired_ = fired;
    }

    // slot_type: loraFrameTypeForSlot, the five-to-one order.
    uint8_t typeFor(uint8_t slot_type) const
    {
        if (in_a_row_ >= kFrames) return LORA_FRAME_FAST;
        return owed_ != 0 ? LORA_FRAME_SLOW : slot_type;
    }

    // Only a frame that went on the air. One that was held or failed is still owed.
    void onSent(uint8_t type)
    {
        if (type != LORA_FRAME_SLOW)
        {
            in_a_row_ = 0;
            return;
        }
        if (in_a_row_ < kFrames) in_a_row_++;
        if (owed_ != 0) owed_--;
    }

private:
    uint8_t fired_    = 0;
    uint8_t owed_     = 0;
    uint8_t in_a_row_ = 0;
};

}  // namespace FiredFirst
