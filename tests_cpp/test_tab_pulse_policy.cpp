// tab_pulse_policy.h: the deliberate fin pulses in the coast. Checked here:
// off at zero, the order and timing of the pairs, that a pair leaves no net
// kick, and every reason a pair is given up.

#include <gtest/gtest.h>

#include <limits>
#include <vector>

#include "tab_pulse_policy.h"

namespace
{
using TabPulse::Axis;

TabPulse::Inputs at(uint32_t ms, float size = 8.0f)
{
    return {size, true, ms, 55.0f, 5.0f};
}

struct Tally
{
    float pitch = 0.0f, yaw = 0.0f;   // deg x ms, net
    int   passes = 0;
};

// Steps the sequence every 2 ms from 0 to 8 s; `edit` may change each input.
template <typename F>
Tally fly(F edit)
{
    TabPulse::Sequence s;
    Tally t;
    for (uint32_t ms = 0; ms < 8000; ms += 2)
    {
        TabPulse::Inputs in = at(ms);
        edit(in);
        const TabPulse::Command c = s.step(in);
        if (c.axis == Axis::None) { EXPECT_EQ(c.deg, 0.0f); continue; }
        t.passes++;
        (c.axis == Axis::Pitch ? t.pitch : t.yaw) += 2.0f * c.deg;
    }
    return t;
}
}  // namespace

TEST(TabPulsePolicy, OffAtZeroAndForANonsenseSize)
{
    for (float size : {0.0f, -8.0f, std::numeric_limits<float>::quiet_NaN()})
        EXPECT_EQ(fly([&](TabPulse::Inputs& in) { in.size_deg = size; }).passes, 0) << size;
}

TEST(TabPulsePolicy, SixPairsPitchFirstPlusThenMinus)
{
    TabPulse::Sequence s;
    const struct { uint32_t ms; Axis axis; float deg; } want[] = {
        {2898, Axis::None, 0.0f},
        {2900, Axis::Pitch, 8.0f},  {3148, Axis::Pitch, 8.0f},
        {3150, Axis::Pitch, -8.0f}, {3398, Axis::Pitch, -8.0f},
        {3400, Axis::Yaw, 8.0f},    {3650, Axis::Yaw, -8.0f},
        {3900, Axis::Pitch, 8.0f},  {4400, Axis::Yaw, 8.0f},
        {4900, Axis::Pitch, 8.0f},  {5400, Axis::Yaw, 8.0f},
        {5898, Axis::Yaw, -8.0f},   {5900, Axis::None, 0.0f},
    };
    size_t i = 0;
    for (uint32_t ms = 2000; ms <= 5900; ms += 2)
    {
        const TabPulse::Command c = s.step(at(ms));
        if (i < std::size(want) && want[i].ms == ms)
        {
            EXPECT_EQ(c.axis, want[i].axis) << ms;
            EXPECT_EQ(c.deg, want[i].deg) << ms;
            i++;
        }
    }
    EXPECT_EQ(i, std::size(want));
}

TEST(TabPulsePolicy, AWholeSequenceLeavesNoNetKick)
{
    const Tally t = fly([](TabPulse::Inputs&) {});
    EXPECT_EQ(t.passes, 1500);   // 3 s at 500 Hz
    EXPECT_FLOAT_EQ(t.pitch, 0.0f);
    EXPECT_FLOAT_EQ(t.yaw, 0.0f);
}

TEST(TabPulsePolicy, NeverWhileTheMotorBurns)
{
    EXPECT_EQ(fly([](TabPulse::Inputs& in) { in.burnout = false; }).passes, 0);
}

TEST(TabPulsePolicy, NeverOutsideTheSpeedWindowOrLeaningTooFar)
{
    // A J350 is still at well over 70 m/s at these times.
    EXPECT_EQ(fly([](TabPulse::Inputs& in) { in.speed_mps = 180.0f; }).passes, 0);
    EXPECT_EQ(fly([](TabPulse::Inputs& in) { in.speed_mps = 29.0f; }).passes, 0);
    EXPECT_EQ(fly([](TabPulse::Inputs& in) { in.lean_deg = 21.0f; }).passes, 0);
    const float nan = std::numeric_limits<float>::quiet_NaN();
    EXPECT_EQ(fly([&](TabPulse::Inputs& in) { in.speed_mps = nan; }).passes, 0);
    EXPECT_EQ(fly([&](TabPulse::Inputs& in) { in.lean_deg = nan; }).passes, 0);
}

TEST(TabPulsePolicy, APairGivenUpIsNotTakenUpAgainButTheNextOneIs)
{
    TabPulse::Sequence s;
    for (uint32_t ms = 2900; ms < 3000; ms += 2) EXPECT_EQ(s.step(at(ms)).axis, Axis::Pitch);
    TabPulse::Inputs over = at(3000);
    over.lean_deg = 20.5f;
    EXPECT_EQ(s.step(over).axis, Axis::None);
    for (uint32_t ms = 3002; ms < 3400; ms += 2) EXPECT_EQ(s.step(at(ms)).axis, Axis::None) << ms;
    EXPECT_EQ(s.step(at(3400)).axis, Axis::Yaw);
}

TEST(TabPulsePolicy, APairWhoseStartWasMissedIsNotFlown)
{
    TabPulse::Sequence s;
    EXPECT_EQ(s.step(at(3060)).axis, Axis::None);   // steering began inside the first pair
    EXPECT_EQ(s.step(at(3062)).axis, Axis::None);
}

TEST(TabPulsePolicy, APairThatSteeringDroppedOutOfIsNotFinished)
{
    TabPulse::Sequence s;
    EXPECT_EQ(s.step(at(2900)).axis, Axis::Pitch);
    EXPECT_EQ(s.step(at(2990)).axis, Axis::None);
    EXPECT_EQ(s.step(at(2992)).axis, Axis::None);
}

TEST(TabPulsePolicy, ResetStartsOver)
{
    TabPulse::Sequence s;
    EXPECT_EQ(s.step(at(5400)).axis, Axis::Yaw);
    s.reset();
    EXPECT_EQ(s.step(at(2900)).axis, Axis::Pitch);
}
