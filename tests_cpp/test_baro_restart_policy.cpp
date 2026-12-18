// The barometer's restart schedule (baro_restart_policy.h): when the sensor
// task sends a silent BMP585 its soft reset, when it re-initialises it, and
// that a healthy one, or one whose task was only away, is never touched.
// Monarch (BARC 2026-12-13): the chip stopped pulsing 2.2 s after the apogee
// charge and nothing ever asked it anything again.

#include <gtest/gtest.h>
#include <cstdint>
#include <vector>

#include "baro_restart_policy.h"

using baro_restart::Action;
using baro_restart::kRetryUs;
using baro_restart::kSettleUs;
using baro_restart::kSilentUs;
using baro_restart::State;

namespace
{
constexpr uint32_t kPeriodUs = 2040;   // the BMP585's conversion period at OSR x1/x1

// One sensor-task pass as the collector runs it: read (a frame if one is due),
// then step.
Action pass(State &s, uint32_t now_us, bool frame)
{
    if (frame && !baro_restart::resetting(s)) baro_restart::heard(s, now_us);
    return baro_restart::step(s, now_us);
}
}  // namespace

TEST(BaroRestartPolicy, TheFirstStepSeedsTheClock)
{
    // Booted long after the clock's zero: the first pass is not 'silent since 0'.
    State s;
    EXPECT_EQ(baro_restart::step(s, 3000000000u), Action::None);
    EXPECT_EQ(baro_restart::step(s, 3000000000u + kSilentUs), Action::None);
}

TEST(BaroRestartPolicy, AHealthyBarometerIsNeverRestarted)
{
    // Ten seconds of passes every 250 us, a frame every conversion -- and the
    // longest gap a healthy log shows (6.5 ms) every second.
    State s;
    uint32_t next_frame = 0;
    for (uint32_t t = 0; t < 10000000u; t += 250)
    {
        bool frame = false;
        if (t >= next_frame)
        {
            frame = true;
            next_frame = t + ((t % 1000000u) < 250 ? 6500u : kPeriodUs);
        }
        ASSERT_EQ(pass(s, t, frame), Action::None) << "at " << t << " us";
    }
}

TEST(BaroRestartPolicy, SilentFor50ms_ItIsReset_ThenReinitialisedAfterTheSettle)
{
    State s;
    const uint32_t t0 = 1000000u;
    EXPECT_EQ(pass(s, t0, true), Action::None);                  // the last frame
    EXPECT_EQ(pass(s, t0 + kSilentUs, false), Action::None);     // 50 ms: not yet
    EXPECT_EQ(pass(s, t0 + kSilentUs + 1, false), Action::Reset);
    EXPECT_TRUE(baro_restart::resetting(s));
    EXPECT_EQ(pass(s, t0 + kSilentUs + kSettleUs, false), Action::None);   // 5 ms - 1 us
    EXPECT_EQ(pass(s, t0 + kSilentUs + 1 + kSettleUs, false), Action::Reinit);
    EXPECT_FALSE(baro_restart::resetting(s));
}

TEST(BaroRestartPolicy, WhileTheResetSettles_NothingIsRead)
{
    // A pulse banked across the reset is the old chip's, not a conversion: the
    // pass reads nothing, so it neither feeds the flight loop nor ends the silence.
    State s;
    pass(s, 0, true);
    ASSERT_EQ(pass(s, kSilentUs + 1, false), Action::Reset);
    EXPECT_EQ(pass(s, kSilentUs + 1000, true), Action::None);   // pulse ignored
    EXPECT_TRUE(baro_restart::resetting(s));
    EXPECT_EQ(pass(s, kSilentUs + 1 + kSettleUs, true), Action::Reinit);
}

TEST(BaroRestartPolicy, StillSilent_ItIsRestartedEveryHalfSecond)
{
    State s;
    pass(s, 0, true);
    std::vector<uint32_t> resets;
    for (uint32_t t = 1000; t <= 3000000u; t += 1000)
    {
        if (pass(s, t, false) == Action::Reset) resets.push_back(t);
    }
    ASSERT_GE(resets.size(), 6u);
    EXPECT_EQ(resets.front(), 51000u);   // the first pass past 50 ms
    for (size_t i = 1; i < resets.size(); ++i)
    {
        EXPECT_GE(resets[i] - resets[i - 1], kRetryUs);
        EXPECT_LT(resets[i] - resets[i - 1], kRetryUs + 2000u);
    }
}

TEST(BaroRestartPolicy, ItComesBack_TheNextSilenceIsCaughtAt50msAgain)
{
    // Restarted once, converting again: a later silence waits 50 ms, not the
    // half-second retry from the first restart.
    State s;
    pass(s, 0, true);
    ASSERT_EQ(pass(s, 60000, false), Action::Reset);
    ASSERT_EQ(pass(s, 60000 + kSettleUs, false), Action::Reinit);
    uint32_t t = 70000;
    for (; t < 200000; t += kPeriodUs) ASSERT_EQ(pass(s, t, true), Action::None);
    const uint32_t last = t - kPeriodUs;
    EXPECT_EQ(pass(s, last + kSilentUs, false), Action::None);
    EXPECT_EQ(pass(s, last + kSilentUs + 1, false), Action::Reset);
}

TEST(BaroRestartPolicy, ATaskAwayForTenSeconds_ReadsItsBankedPulseFirst_NoRestart)
{
    // calibrateGyro() suspends the sensor task for 10 s; the chip pulses on
    // meanwhile and the pass that resumes reads before it steps.
    State s;
    for (uint32_t t = 0; t < 100000; t += kPeriodUs) pass(s, t, true);
    EXPECT_EQ(pass(s, 10100000u, true), Action::None);
}

TEST(BaroRestartPolicy, TheSilenceOutlastsTheClocksWrap)
{
    // Silent from just before the 32-bit clock wraps until long after: the
    // restarts never stop for the (now - last frame) difference to read small.
    State s;
    const uint32_t t0 = 0xFFFFFFFFu - 1000000u;
    pass(s, t0, true);
    uint32_t last_reset = 0;
    bool have_reset = false;
    uint32_t worst = 0;
    // 75 min (past one 71.6 min wrap) in 100 ms passes
    for (uint64_t k = 1; k <= 45000; ++k)
    {
        const uint32_t t = (uint32_t)(t0 + k * 100000u);
        if (pass(s, t, false) == Action::Reset)
        {
            if (have_reset && (uint32_t)(t - last_reset) > worst) worst = (uint32_t)(t - last_reset);
            last_reset = t;
            have_reset = true;
        }
    }
    EXPECT_TRUE(have_reset);
    EXPECT_LE(worst, kRetryUs + 100000u);
}

TEST(BaroRestartPolicy, TheFirstRestartEndsInsideTheFlightLoopsStalenessGate)
{
    // The flight loop calls the barometer stale after 0.5 s; a chip that comes
    // back on its first restart is converting again long before that.
    EXPECT_LT(kSilentUs + kSettleUs + 10u * kPeriodUs, 500000u / 4u);
    // and 50 ms is far past any healthy gap (6.5 ms in the logs)
    EXPECT_GE(kSilentUs, 7u * 6500u);
}
