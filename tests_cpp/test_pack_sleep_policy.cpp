// When the out computer switches itself off to save a LiPo (pack_sleep_policy.h).

#include <gtest/gtest.h>

#include <cmath>

#include "pack_sleep_policy.h"

using namespace PackSleep;

namespace
{

// A forgotten rocket: a low LiPo, the flight computer off, nobody there.
Inputs forgotten(uint64_t since_boot_ms, float volts = 6.35f)
{
    Inputs in;
    in.lipo          = true;
    in.volts_valid   = true;
    in.volts         = volts;
    in.since_boot_ms = since_boot_ms;
    return in;
}

// Whether it sleeps at all when every pass of `hours` is this one.
template <typename Change>
bool everSleeps(Change change, int hours = 3)
{
    Watch w;
    for (uint64_t t = 0; t < (uint64_t)hours * 3600 * 1000; t += 1000)
    {
        Inputs in = forgotten(t);
        change(in);
        if (due(w, in)) return true;
    }
    return false;
}

// The moment it sleeps, in ms since boot; 0 = not within the hour.
template <typename Volts>
uint64_t sleepsAt(Volts volts)
{
    Watch w;
    for (uint64_t t = 0; t < 3600 * 1000; t += 1000)
        if (due(w, forgotten(t, volts(t)))) return t;
    return 0;
}

}  // namespace

TEST(PackSleep, OnlyABoardWhoseOwnSwitchIsTooLateNeedsIt)
{
    EXPECT_TRUE(boardNeedsIt(5.74f));    // Beetle V4 (calculated)
    EXPECT_FALSE(boardNeedsIt(6.38f));   // Beetle V3
    EXPECT_FALSE(boardNeedsIt(6.34f));   // Mantis V9, V10
    EXPECT_FALSE(boardNeedsIt(0.0f));    // not on record
}

TEST(PackSleep, AForgottenLowPackIsSavedOnceTheFirstTenMinutesAreOver)
{
    EXPECT_EQ(sleepsAt([](uint64_t) { return 6.35f; }), kAwakeMs);
    // Low only from 20 minutes on: a minute later.
    const uint64_t from = 20 * 60 * 1000;
    EXPECT_EQ(sleepsAt([=](uint64_t t) { return t < from ? 6.6f : 6.35f; }), from + kLowForMs);
}

TEST(PackSleep, AReadingOverTheLineStartsTheMinuteAgain)
{
    const uint64_t up = 30 * 60 * 1000;
    // Low from half a minute before `up`, but for that one reading.
    EXPECT_EQ(sleepsAt([=](uint64_t t) { return t < up - 30000 || t == up ? 6.41f : 6.39f; }),
              up + 1000 + kLowForMs);
    // Every half minute one over the line: never.
    EXPECT_EQ(sleepsAt([](uint64_t t) { return t % 30000 == 0 ? 6.41f : 6.39f; }), 0u);
}

TEST(PackSleep, TheLines)
{
    EXPECT_EQ(sleepsAt([](uint64_t) { return kSleepBelowV; }), 0u);
    EXPECT_NE(sleepsAt([](uint64_t) { return 6.39f; }), 0u);
    EXPECT_NE(sleepsAt([](uint64_t) { return kNoPackV; }), 0u);
    EXPECT_EQ(sleepsAt([](uint64_t) { return 5.49f; }), 0u);   // USB, no pack
    EXPECT_EQ(sleepsAt([](uint64_t) { return NAN; }), 0u);
}

TEST(PackSleep, NeverWithAnythingGoingOn)
{
    ASSERT_TRUE(everSleeps([](Inputs&) {}));
    EXPECT_FALSE(everSleeps([](Inputs& in) { in.rail_on = true; }));
    EXPECT_FALSE(everSleeps([](Inputs& in) { in.consent_up = true; }));
    EXPECT_FALSE(everSleeps([](Inputs& in) { in.flight_open = true; }));
    EXPECT_FALSE(everSleeps([](Inputs& in) { in.phone = true; }));
    EXPECT_FALSE(everSleeps([](Inputs& in) { in.usb = true; }));
    EXPECT_FALSE(everSleeps([](Inputs& in) { in.updating = true; }));
    EXPECT_FALSE(everSleeps([](Inputs& in) { in.volts_valid = false; }));
    EXPECT_FALSE(everSleeps([](Inputs& in) { in.lipo = false; }));   // LiFePO4
}

// The phone was connected until now: a whole minute more, not at once.
TEST(PackSleep, ItWaitsAMinuteAfterThePhoneIsGone)
{
    Watch w;
    const uint64_t gone = 40 * 60 * 1000;
    uint64_t slept = 0;
    for (uint64_t t = 0; t < 3600 * 1000 && slept == 0; t += 1000)
    {
        Inputs in = forgotten(t);
        in.phone = t < gone;
        if (due(w, in)) slept = t;
    }
    EXPECT_EQ(slept, gone + kLowForMs);
}

TEST(PackSleep, ThePhoneIsToldForAsLongAsTheBoardIsSureToBeAwake)
{
    EXPECT_TRUE(tells(true, 0));
    EXPECT_TRUE(tells(true, kAwakeMs - 1));
    EXPECT_FALSE(tells(true, kAwakeMs));
    EXPECT_FALSE(tells(false, 0));
}
