// A charge that just fired does not wait for the SLOW frame's turn (#2157).
// fired_first_policy.h.

#include <gtest/gtest.h>

#include <string>

#include "fired_first_policy.h"

namespace {

constexpr uint8_t kNone = LORA_PYRO_FC_CURRENT;

// One transmission: 'F' or 'S'.
char send(FiredFirst::Order& o, uint16_t seq, uint8_t pyro)
{
    o.onReport(pyro);
    const uint8_t type = o.typeFor(loraFrameTypeForSlot(seq));
    o.onSent(type);
    return type == LORA_FRAME_SLOW ? 'S' : 'F';
}

}  // namespace

TEST(FiredFirst, WithoutAFiringTheOrderIsFiveToOne) {
    FiredFirst::Order o;
    for (uint16_t seq = 0; seq < 60; ++seq)
        EXPECT_EQ(send(o, seq, kNone), loraFrameTypeForSlot(seq) == LORA_FRAME_SLOW ? 'S' : 'F') << seq;
}

TEST(FiredFirst, TheNextTwoFramesCarryIt) {
    // From every place in the cycle.
    for (uint16_t at = 0; at < LORA_SLOT_CYCLE; ++at)
    {
        FiredFirst::Order o;
        for (uint16_t s = 0; s < at; ++s) send(o, s, kNone);
        std::string got;
        for (uint16_t s = at; s < at + 4; ++s) got += send(o, s, kNone | 0x01);
        if (at == 0)      EXPECT_EQ(got, "SSFF");
        else if (loraFrameTypeForSlot(at - 1) == LORA_FRAME_SLOW)
            EXPECT_EQ(got.substr(0, 3), "SFS") << at;   // the regular one had just gone
        else              EXPECT_EQ(got.substr(0, 3), "SSF") << at;
    }
}

TEST(FiredFirst, NeverMoreThanTwoInARowAndNoneIsLost) {
    // Four charges, one frame apart, at every place in the cycle: the position
    // keeps every third frame, and after the last firing two frames still say so.
    for (uint16_t at = 0; at < LORA_SLOT_CYCLE; ++at)
    {
        FiredFirst::Order o;
        std::string got;
        for (uint16_t s = 0; s < at; ++s) send(o, s, kNone);
        uint8_t pyro = kNone;
        for (int i = 0; i < 12; ++i)
        {
            if (i < 4) pyro |= (uint8_t)(1u << i);
            got += send(o, (uint16_t)(at + i), pyro);
        }
        EXPECT_EQ(got.find("SSS"), std::string::npos) << got;
        size_t after = 0;
        for (char c : got.substr(3, 4)) after += c == 'S';
        EXPECT_GE(after, 2u) << got;
    }
}

TEST(FiredFirst, AFrameThatDidNotGoOutIsStillOwed) {
    FiredFirst::Order o;
    send(o, 0, kNone);
    o.onReport(kNone | 0x02);
    for (int held = 0; held < 5; ++held)   // the radio was busy, or the region's limit held it
        EXPECT_EQ(o.typeFor(LORA_FRAME_FAST), LORA_FRAME_SLOW);
    EXPECT_EQ(send(o, 1, kNone | 0x02), 'S');
    EXPECT_EQ(send(o, 2, kNone | 0x02), 'S');
    EXPECT_EQ(send(o, 3, kNone | 0x02), 'F');
}

TEST(FiredFirst, OnlyANewlyFiredChannelCounts) {
    FiredFirst::Order o;
    // A fault trip rides along with the pulse it cut short, and the flight
    // computer going silent or a cleared mark is no hurry.
    EXPECT_EQ(send(o, 0, kNone | LORA_PYRO_FAULT_TRIP), 'F');
    EXPECT_EQ(send(o, 1, 0), 'F');
    EXPECT_EQ(send(o, 2, kNone | 0x01), 'S');
    EXPECT_EQ(send(o, 3, kNone | 0x01), 'S');
    EXPECT_EQ(send(o, 4, kNone | 0x01), 'F');
    EXPECT_EQ(send(o, 6, kNone), 'F');          // taken back
    EXPECT_EQ(send(o, 7, kNone | 0x01), 'S');   // and fired again
}
