// The pad calibration the flight computer runs by itself in PRELAUNCH
// (flight_computer/main/auto_pad_cal_policy.h): it opens the gyro/accel
// window once the rocket has stood still and near vertical, cancels it if the
// rocket stops being so while it runs, and runs once a boot.
//
// The windows fed here are the orientation estimator's: one every 2 s while
// the rocket is at rest, its pad "up" in the rocket frame.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>

#include "TR_Orientation.h"
#include "auto_pad_cal_policy.h"

using AutoPadCal::State;

namespace {

constexpr float kDeg = 3.14159265f / 180.0f;
constexpr uint32_t kWin = 2000;   // the estimator's window

// Pad "up" tilted `tilt_deg` from rocket +X, leaning toward `lean_deg` about it.
void up(float tilt_deg, float lean_deg, float u[3])
{
    u[0] = std::cos(tilt_deg * kDeg);
    u[1] = std::sin(tilt_deg * kDeg) * std::cos(lean_deg * kDeg);
    u[2] = std::sin(tilt_deg * kDeg) * std::sin(lean_deg * kDeg);
}

// `n` windows in a row at this tilt, the first at `t`; returns the last one's time.
uint32_t feed(State& s, uint32_t t, int n, float tilt_deg = 3.0f, float lean_deg = 40.0f)
{
    float u[3];
    up(tilt_deg, lean_deg, u);
    for (int i = 0; i < n; ++i)
    {
        if (i > 0) t += kWin;
        AutoPadCal::onWindow(s, t, u);
    }
    return t;
}

}  // namespace

TEST(AutoPadCal, OpensAfterThreeStillVerticalWindows)
{
    State s;
    uint32_t t = feed(s, 10000, AutoPadCal::kStillWindows - 1);
    EXPECT_FALSE(AutoPadCal::due(s, t, true, false));
    t = feed(s, t + kWin, 1);
    EXPECT_TRUE(AutoPadCal::due(s, t, true, false));
}

TEST(AutoPadCal, NotOutsidePrelaunchNorOverAnOpenWindow)
{
    State s;
    const uint32_t t = feed(s, 10000, AutoPadCal::kStillWindows);
    EXPECT_FALSE(AutoPadCal::due(s, t, /*eligible=*/false, false));
    EXPECT_FALSE(AutoPadCal::due(s, t, true, /*cal_open=*/true));
}

TEST(AutoPadCal, ALateWindowStartsTheRunAgain)
{
    State s;
    uint32_t t = feed(s, 10000, AutoPadCal::kStillWindows - 1);
    // a block failed between them: the next window comes late
    t += AutoPadCal::kWindowGapMs + 1;
    float u[3];
    up(3.0f, 40.0f, u);
    AutoPadCal::onWindow(s, t, u);
    EXPECT_EQ(s.windows, 1);
    EXPECT_FALSE(AutoPadCal::due(s, t, true, false));
}

TEST(AutoPadCal, AStaleRunDoesNotOpenIt)
{
    State s;
    const uint32_t t = feed(s, 10000, AutoPadCal::kStillWindows);
    // the rocket was picked up after its last window: none since
    EXPECT_FALSE(AutoPadCal::due(s, t + AutoPadCal::kWindowGapMs + 1, true, false));
}

TEST(AutoPadCal, TheRailLimitIsTheTiltLimit)
{
    State in;
    uint32_t t = feed(in, 10000, AutoPadCal::kStillWindows, AutoPadCal::kMaxTiltDeg - 0.5f);
    EXPECT_TRUE(AutoPadCal::due(in, t, true, false));

    State out;
    t = feed(out, 10000, AutoPadCal::kStillWindows, AutoPadCal::kMaxTiltDeg + 0.5f);
    EXPECT_EQ(out.windows, 0);
    EXPECT_FALSE(AutoPadCal::due(out, t, true, false));
}

// Every lean at one tilt: the limit is on the angle from +X, not on a component.
TEST(AutoPadCal, TiltIsJudgedWhateverTheLean)
{
    for (float lean = 0.0f; lean < 360.0f; lean += 30.0f)
    {
        State s;
        const uint32_t t = feed(s, 10000, AutoPadCal::kStillWindows, 15.0f, lean);
        EXPECT_TRUE(AutoPadCal::due(s, t, true, false)) << "lean " << lean;
        State lying;
        feed(lying, 10000, AutoPadCal::kStillWindows, 90.0f, lean);
        EXPECT_EQ(lying.windows, 0) << "lean " << lean;
    }
}

TEST(AutoPadCal, NoseDownIsNotVertical)
{
    State s;
    feed(s, 10000, AutoPadCal::kStillWindows, 178.0f);
    EXPECT_EQ(s.windows, 0);
}

// A rocket turned slowly on its stand passes each of the estimator's windows
// (5 deg inside one), but its "up" walks off the run's first.
TEST(AutoPadCal, ASlowTurnNeverOpensIt)
{
    State s;
    uint32_t t = 10000;
    for (int i = 0; i < 12; ++i, t += kWin)
    {
        float u[3];
        up(2.0f + 1.5f * (float)i, 0.0f, u);   // 1.5 deg a window
        AutoPadCal::onWindow(s, t, u);
        EXPECT_FALSE(AutoPadCal::due(s, t, true, false)) << "window " << i;
    }
}

TEST(AutoPadCal, RailSwayInsideTheHoldCounts)
{
    State s;
    uint32_t t = 10000;
    for (int i = 0; i < AutoPadCal::kStillWindows; ++i, t += kWin)
    {
        float u[3];
        up(5.0f + ((i % 2) ? 0.8f : -0.8f), 10.0f, u);
        AutoPadCal::onWindow(s, t, u);
    }
    EXPECT_TRUE(AutoPadCal::due(s, t - kWin, true, false));
}

TEST(AutoPadCal, ANonFiniteUpBreaksTheRun)
{
    State s;
    const uint32_t t = feed(s, 10000, AutoPadCal::kStillWindows);
    const float bad[3] = {std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f};
    AutoPadCal::onWindow(s, t + kWin, bad);
    EXPECT_EQ(s.windows, 0);
    EXPECT_FALSE(AutoPadCal::due(s, t + kWin, true, false));
}

TEST(AutoPadCal, AnOpenWindowGoesOnWhileTheRunDoes)
{
    State s;
    uint32_t t = feed(s, 10000, AutoPadCal::kStillWindows);
    AutoPadCal::opened(s, true, t);
    EXPECT_FALSE(AutoPadCal::due(s, t, true, false));
    // the calibration's ~10 s, a window every 2 s
    for (int i = 0; i < 5; ++i)
    {
        EXPECT_TRUE(AutoPadCal::holds(s, t + kWin - 1, true));
        t = feed(s, t + kWin, 1);
        EXPECT_TRUE(AutoPadCal::holds(s, t, true));
    }
    AutoPadCal::closed(s, t, true);
    EXPECT_TRUE(s.done);
    EXPECT_FALSE(s.running);
}

TEST(AutoPadCal, AMissedWindowCancelsAnOpenOne)
{
    State s;
    const uint32_t t = feed(s, 10000, AutoPadCal::kStillWindows);
    AutoPadCal::opened(s, true, t);
    EXPECT_TRUE(AutoPadCal::holds(s, t + AutoPadCal::kWindowGapMs, true));
    EXPECT_FALSE(AutoPadCal::holds(s, t + AutoPadCal::kWindowGapMs + 1, true));
}

TEST(AutoPadCal, ATiltedWindowCancelsAnOpenOne)
{
    State s;
    uint32_t t = feed(s, 10000, AutoPadCal::kStillWindows);
    AutoPadCal::opened(s, true, t);
    t = feed(s, t + kWin, 1, 35.0f);
    EXPECT_FALSE(AutoPadCal::holds(s, t, true));
}

// The rocket set down again at another angle inside the limit: a new run, but
// not the one the window was opened on.
TEST(AutoPadCal, AShiftedWindowCancelsAnOpenOneAndStaysCancelled)
{
    State s;
    uint32_t t = feed(s, 10000, AutoPadCal::kStillWindows, 3.0f, 0.0f);
    AutoPadCal::opened(s, true, t);
    t = feed(s, t + kWin, 1, 12.0f, 0.0f);
    EXPECT_FALSE(AutoPadCal::holds(s, t, true));
    t = feed(s, t + kWin, 2, 12.0f, 0.0f);   // still there, still cancelled
    EXPECT_FALSE(AutoPadCal::holds(s, t, true));
}

TEST(AutoPadCal, LeavingPrelaunchOrAFrameChangeCancelsAnOpenOne)
{
    State s;
    const uint32_t t = feed(s, 10000, AutoPadCal::kStillWindows);
    AutoPadCal::opened(s, true, t);
    EXPECT_FALSE(AutoPadCal::holds(s, t, /*eligible=*/false));

    State f;
    const uint32_t tf = feed(f, 10000, AutoPadCal::kStillWindows);
    AutoPadCal::opened(f, true, tf);
    AutoPadCal::breakRun(f);   // the board-to-rocket frame changed
    EXPECT_FALSE(AutoPadCal::holds(f, tf, true));
}

TEST(AutoPadCal, NothingToHoldWhenItOpenedNone)
{
    State s;   // the app's window is open, not this policy's
    EXPECT_TRUE(AutoPadCal::holds(s, 123456, false));
}

TEST(AutoPadCal, OneCalibrationABoot)
{
    State s;
    uint32_t t = feed(s, 10000, AutoPadCal::kStillWindows);
    AutoPadCal::opened(s, true, t);
    t = feed(s, t + kWin, 5);
    AutoPadCal::closed(s, t, true);
    t = feed(s, t + kWin, 60);   // two more minutes at rest
    EXPECT_FALSE(AutoPadCal::due(s, t, true, false));
}

TEST(AutoPadCal, TheAppsCalibrationCountsAsTheBoots)
{
    State s;
    AutoPadCal::closed(s, 5000, true);   // the app's window committed
    const uint32_t t = feed(s, 10000, AutoPadCal::kStillWindows + 2);
    EXPECT_FALSE(AutoPadCal::due(s, t, true, false));
}

TEST(AutoPadCal, TheAppsFailedWindowChangesNothing)
{
    State s;
    uint32_t t = feed(s, 10000, AutoPadCal::kStillWindows);
    AutoPadCal::closed(s, t, false);   // the app's, rejected
    EXPECT_EQ(s.attempts, 0);
    EXPECT_TRUE(AutoPadCal::due(s, t, true, false));
}

TEST(AutoPadCal, ARejectedWindowIsTriedAgainAfterTheWaitFromANewRun)
{
    State s;
    uint32_t t = feed(s, 10000, AutoPadCal::kStillWindows);
    AutoPadCal::opened(s, true, t);
    t = feed(s, t + kWin, 5);
    const uint32_t end = t;
    AutoPadCal::closed(s, end, false);
    EXPECT_EQ(s.windows, 0);

    // at rest throughout: the run is back long before the wait is over
    t = feed(s, t + kWin, AutoPadCal::kStillWindows);
    EXPECT_FALSE(AutoPadCal::due(s, t, true, false));
    while ((uint32_t)(t - end) < AutoPadCal::kRetryMs)
    {
        EXPECT_FALSE(AutoPadCal::due(s, t, true, false));
        t = feed(s, t + kWin, 1);
    }
    EXPECT_TRUE(AutoPadCal::due(s, t, true, false));
}

TEST(AutoPadCal, GivesUpAfterItsAttempts)
{
    State s;
    uint32_t t = 10000;
    for (int a = 0; a < AutoPadCal::kMaxAttempts; ++a)
    {
        // rest until it is due
        int guard = 0;
        do { t = feed(s, t + kWin, 1); } while (!AutoPadCal::due(s, t, true, false) && ++guard < 100);
        ASSERT_LT(guard, 100) << "attempt " << a;
        AutoPadCal::opened(s, true, t);
        t = feed(s, t + kWin, 5);
        AutoPadCal::closed(s, t, false);
    }
    for (int i = 0; i < 60; ++i)
    {
        t = feed(s, t + kWin, 1);
        EXPECT_FALSE(AutoPadCal::due(s, t, true, false));
    }
}

// The collector refused the start (no IMU, the poll task down): an attempt,
// and nothing left running to hold.
TEST(AutoPadCal, ARefusedStartIsAnAttempt)
{
    State s;
    const uint32_t t = feed(s, 10000, AutoPadCal::kStillWindows);
    AutoPadCal::opened(s, false, t);
    EXPECT_EQ(s.attempts, 1);
    EXPECT_FALSE(s.running);
    EXPECT_TRUE(AutoPadCal::holds(s, t, true));
    EXPECT_FALSE(AutoPadCal::due(s, t, true, false));
}

// millis() wraps after 49.7 days; the comparisons are on differences.
TEST(AutoPadCal, AcrossTheClocksWrap)
{
    State s;
    const uint32_t t0 = 0xFFFFFFFFu - 3000u;
    const uint32_t t = feed(s, t0, AutoPadCal::kStillWindows);
    EXPECT_LT(t, t0);   // wrapped
    EXPECT_TRUE(AutoPadCal::due(s, t, true, false));
}

// The policy's gap limit against the real estimator: a rocket at rest on a
// rail (sway and a gyro bias, as the estimator allows) gives windows close
// enough together to open the calibration and to hold it for its 10 s, at the
// loop rates the boards run (the Beetle's ~340 passes a second, and 1 kHz);
// one disturbed block breaks the run.
namespace {

struct Pad
{
    OrientationEstimator est;
    State s;
    uint32_t t_us = 5000000;
    uint32_t windows = 0;
    uint32_t max_gap_ms = 0;
    uint32_t last_ms = 0;

    // `dur_s` of samples every `dt_us`; shake_dps: a turn on every axis
    void run(float dur_s, uint32_t dt_us, float shake_dps = 0.0f)
    {
        const uint32_t end = t_us + (uint32_t)(dur_s * 1e6f);
        float u[3];
        up(8.0f, 70.0f, u);
        for (; t_us < end; t_us += dt_us)
        {
            const float ph = (float)(t_us % 700000u) / 700000.0f * 6.2831853f;
            const float sway = 4.0f * std::sin(ph);   // dps, zero mean
            if (est.update(t_us, 9.80665f * u[0], 9.80665f * u[1], 9.80665f * u[2],
                           0.3f + sway + shake_dps, -0.2f + shake_dps, 0.1f + shake_dps))
            {
                float e[3];
                if (est.takeEstimate(e))
                {
                    const uint32_t ms = t_us / 1000u;
                    if (windows > 0 && ms - last_ms > max_gap_ms) max_gap_ms = ms - last_ms;
                    last_ms = ms;
                    windows++;
                    AutoPadCal::onWindow(s, ms, e);
                }
            }
        }
    }
};

}  // namespace

TEST(AutoPadCalWithEstimator, ARocketAtRestOpensAndHoldsIt)
{
    for (uint32_t dt_us : {1000u, 2941u})
    {
        Pad p;
        p.run(8.0f, dt_us);
        ASSERT_GE(p.windows, 3u) << "dt " << dt_us;
        EXPECT_LE(p.max_gap_ms, AutoPadCal::kWindowGapMs) << "dt " << dt_us;
        ASSERT_TRUE(AutoPadCal::due(p.s, p.t_us / 1000u, true, false)) << "dt " << dt_us;
        AutoPadCal::opened(p.s, true, p.t_us / 1000u);
        // the calibration's 10 s, asked every 100 ms
        for (int i = 0; i < 100; ++i)
        {
            p.run(0.1f, dt_us);
            ASSERT_TRUE(AutoPadCal::holds(p.s, p.t_us / 1000u, true)) << "dt " << dt_us << " at " << i;
        }
        EXPECT_LE(p.max_gap_ms, AutoPadCal::kWindowGapMs) << "dt " << dt_us;
    }
}

TEST(AutoPadCalWithEstimator, AKnockDuringItCancels)
{
    Pad p;
    p.run(8.0f, 1000u);
    ASSERT_TRUE(AutoPadCal::due(p.s, p.t_us / 1000u, true, false));
    AutoPadCal::opened(p.s, true, p.t_us / 1000u);
    p.run(3.0f, 1000u);
    ASSERT_TRUE(AutoPadCal::holds(p.s, p.t_us / 1000u, true));
    p.run(0.3f, 1000u, /*shake_dps=*/40.0f);   // someone bumps the rail
    bool cancelled = false;
    for (int i = 0; i < 67 && !cancelled; ++i)   // the rest of the 10 s
    {
        p.run(0.1f, 1000u);
        cancelled = !AutoPadCal::holds(p.s, p.t_us / 1000u, true);
    }
    EXPECT_TRUE(cancelled);
}
