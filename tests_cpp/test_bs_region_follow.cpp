// Host tests for the region a base station takes from its rockets' reports
// (bs_region_follow.h, #2004): rockets that disagree never flip it.
#include <gtest/gtest.h>

#include "bs_region_follow.h"

using bs_region_follow::Heard;
using bs_region_follow::Verdict;
using bs_region_follow::decide;

namespace {
constexpr uint8_t  US = 1, CA = 2, EU = 3;
constexpr uint32_t kFresh = 20000;

Heard rocket(uint8_t region, uint32_t seen_ms)
{
    Heard h;
    h.active = true;
    h.region = region;
    h.last_seen_ms = seen_ms;
    return h;
}
}  // namespace

TEST(BsRegionFollow, TheFirstReportIsPicked)
{
    Heard r[3] = {rocket(US, 1000), {}, {}};
    EXPECT_EQ(decide(bs_region_follow::kNone, US, r, 3, 1000, kFresh), Verdict::Follow);
}

TEST(BsRegionFollow, ThePickedRegionAgainIsNothing)
{
    Heard r[3] = {rocket(US, 1000), {}, {}};
    EXPECT_EQ(decide(US, US, r, 3, 1000, kFresh), Verdict::Same);
}

TEST(BsRegionFollow, TwoRocketsThatDisagreeNeverFlipIt)
{
    // A on US (picked), B on CA; both report every 3 s for a minute.
    Heard r[3] = {rocket(US, 0), rocket(CA, 0), {}};
    uint8_t picked = US;
    int flips = 0;
    for (uint32_t t = 1000; t < 60000; t += 1500)
    {
        const int who = (t / 1500) % 2;            // A and B take turns
        r[who].last_seen_ms = t;
        const uint8_t said = r[who].region;
        int holder = -1;
        const Verdict v = decide(picked, said, r, 3, t, kFresh, &holder);
        if (v == Verdict::Follow) { picked = said; flips++; }
        if (v == Verdict::Stay) EXPECT_EQ(holder, 0);
    }
    EXPECT_EQ(flips, 0);
    EXPECT_EQ(picked, US);
}

TEST(BsRegionFollow, ALoneRocketThatChangesIsFollowed)
{
    // Its own fix overruled the region it booted with.
    Heard r[3] = {rocket(CA, 5000), {}, {}};      // its entry already says CA
    EXPECT_EQ(decide(US, CA, r, 3, 5000, kFresh), Verdict::Follow);
}

TEST(BsRegionFollow, OnceTheHolderIsGoneTheOthersRegionIsTaken)
{
    Heard r[3] = {rocket(US, 1000), rocket(EU, 30000), {}};
    // The US rocket last heard 29 s ago, past the fresh window.
    EXPECT_EQ(decide(US, EU, r, 3, 30000, kFresh), Verdict::Follow);
    // Still heard: stay.
    r[0].last_seen_ms = 25000;
    EXPECT_EQ(decide(US, EU, r, 3, 30000, kFresh), Verdict::Stay);
}

TEST(BsRegionFollow, AnInactiveOrNeverHeardSlotHoldsNothing)
{
    Heard r[3] = {rocket(EU, 1000), {}, {}};
    r[1].region = US;          // inactive slot with a stale region
    r[1].last_seen_ms = 900;
    Heard never = rocket(US, 0);
    r[2] = never;
    EXPECT_EQ(decide(US, EU, r, 3, 1000, kFresh), Verdict::Follow);
}

TEST(BsRegionFollow, EveryRocketMovedIsFollowed)
{
    Heard r[3] = {rocket(EU, 9000), rocket(EU, 9500), rocket(EU, 9800)};
    EXPECT_EQ(decide(US, EU, r, 3, 10000, kFresh), Verdict::Follow);
}

TEST(BsRegionFollow, TheWindowWrapsWithTheClock)
{
    Heard r[2] = {rocket(US, 0xFFFFF000u), rocket(CA, 500)};
    EXPECT_EQ(decide(US, CA, r, 2, 500, kFresh), Verdict::Stay);   // 4.8 s ago, across the wrap
}
