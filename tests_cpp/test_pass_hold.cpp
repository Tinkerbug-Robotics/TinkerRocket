// How long a condition has held, in milliseconds (PassHold.h): what the launch,
// burnout, deployment and landing-impact checks measure.
#include <gtest/gtest.h>
#include "PassHold.h"

using tr::PassHold;

TEST(PassHold, AtAThousandPassesASecondItIsTheOldCount)
{
    PassHold h;
    h.step(false, 1000);
    for (uint32_t n = 1; n <= 300; ++n)
    {
        h.step(true, 1000 + n);
        EXPECT_EQ(h.ms, n);
        EXPECT_EQ(h.passes, n);
    }
}

TEST(PassHold, ItIsTimeWhateverTheLoopRate)
{
    for (uint32_t rate_hz : {1000u, 957u, 500u, 422u, 200u})
    {
        PassHold h;
        uint32_t reached_ms = 0;
        for (uint32_t us = 0; us < 2000000 && reached_ms == 0; us += 1000000 / rate_hz)
        {
            const uint32_t t = us / 1000;
            h.step(t >= 500, t);
            if (h.ms >= 250) reached_ms = t;
        }
        const uint32_t pass_ms = 1000 / rate_hz + 1;
        EXPECT_GE(reached_ms, 750 - pass_ms) << rate_hz;
        EXPECT_LE(reached_ms, 750 + pass_ms) << rate_hz;
    }
}

TEST(PassHold, OneMissClearsIt)
{
    PassHold h;
    for (uint32_t t = 0; t < 100; ++t) h.step(true, t);
    EXPECT_EQ(h.ms, 99u);
    h.step(false, 100);
    EXPECT_EQ(h.ms, 0u);
    EXPECT_EQ(h.passes, 0u);
    h.step(true, 101);
    EXPECT_EQ(h.ms, 1u);
    EXPECT_EQ(h.passes, 1u);
}

TEST(PassHold, TheFirstPassEverAddsNoTime)
{
    PassHold h;
    h.step(true, 123456);
    EXPECT_EQ(h.ms, 0u);
    EXPECT_EQ(h.passes, 1u);
}

TEST(PassHold, AStallIsNotAHold)
{
    PassHold h;
    h.step(false, 1000);
    h.step(true, 1001);
    h.step(true, 1501);   // half a second with no pass
    EXPECT_EQ(h.ms, 1u + PassHold::kMaxPassMs);
    // ...and a met pass right after a stall is not one either.
    h.step(false, 1502);
    h.step(true, 2502);
    EXPECT_EQ(h.ms, PassHold::kMaxPassMs);
}

TEST(PassHold, TheClockMayWrap)
{
    PassHold h;
    uint32_t t = 0xFFFFFFFFu - 20;
    h.step(false, t);
    for (int i = 0; i < 50; ++i) h.step(true, ++t);
    EXPECT_LT(t, 100u);
    EXPECT_EQ(h.ms, 50u);
}
