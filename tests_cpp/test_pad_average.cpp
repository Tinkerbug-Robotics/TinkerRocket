// The pad average (pad_average.h): a rolling window of the receiver's fixes
// from 2 minutes to 10 s old, frozen at launch (2026-12-05). A move is out of
// it 2 minutes later with nothing for the owner to do, and the first of a
// boost, before launch is detected, never gets in.
//
// #1783: the pad average a sim's launch froze is opened again by the sim's
// reset, with its fixes kept, so it goes on taking the rail's fixes as it
// would have with no sim; a real flight's, a restored flight's or a rig
// replay's restarts at the next sim reset, as at a reboot.
//
// Before, a sim's launch froze the average until a pad calibration or a
// reboot, and the raw filter's pad survey measured the satellites at the rail
// against the spot the board sat on before the sim: up to about 27 m away its
// corrections pulled the flight's position there, and further it lost the
// backup ionosphere.
//
// These tests run flight_computer/main/pad_average.h, with a model of
// main.cpp's flags (a sim running, its dry-fire latch, a rig replay) and the
// order main.cpp sets them in at a sim's Start and Stop.

#include <gtest/gtest.h>

#include <cmath>

#include "pad_average.h"

using PadAvg::AtSimReset;
using PadAvg::Launch;

namespace {

constexpr double kLat = 0.6981317;    // rad, about 40 deg N
constexpr double kLon = -1.4835299;   // rad
constexpr double kH   = 312.0;        // m above the ellipsoid

// Metres north and east of (kLat, kLon), as a fix.
double latN(double north_m) { return kLat + north_m / PadAvg::kRadiusM; }
double lonE(double east_m) { return kLon + east_m / (PadAvg::kRadiusM * std::cos(kLat)); }

// The FC: its pad average and the flags its add site and launch read.
struct Fc
{
    PadAvg::State avg;
    bool          replay      = false;
    bool          sim_active  = false;
    bool          sim_latched = false;
    bool          fixed       = true;   // false: the sim reset leaves the average alone
    uint32_t      t_ms        = 0;

    // A fix through the add site (main.cpp: gnss_gate3_init, not degraded,
    // and takesFixes), 1 Hz.
    void fixes(int n, double north_m, double east_m = 0.0, double up_m = 0.0)
    {
        for (int i = 0; i < n; ++i)
        {
            t_ms += 1000;
            if (PadAvg::takesFixes(replay, sim_active, sim_latched))
                PadAvg::add(avg, latN(north_m), lonE(east_m), kH + up_m, t_ms);
        }
    }
    // Time with no fix taken (a gap in the receiver's fixes).
    void wait(uint32_t ms) { t_ms += ms; }
    void launch() { PadAvg::freezeAtLaunch(avg, PadAvg::launchKind(replay, sim_active, sim_latched), t_ms); }
    AtSimReset reset()   // resetFlightStateForSim: the latch is cleared there
    {
        sim_latched = false;
        return fixed ? PadAvg::simReset(avg) : AtSimReset::Unchanged;
    }
    // The Start: startSim() (or startReplay()), then the edge's reset, then the latch.
    AtSimReset simStart(bool as_replay = false)
    {
        sim_active = true;
        replay     = as_replay;
        const AtSimReset r = reset();
        sim_latched = true;
        return r;
    }
    // The Stop: stopSim() (the replay too), then the reset.
    AtSimReset simStop()
    {
        sim_active = false;
        replay     = false;
        return reset();
    }
    // The window as read now.
    PadAvg::Window window() const
    {
        PadAvg::Window w;
        PadAvg::window(avg, t_ms, w);
        return w;
    }
    // The average's north offset from the rail (m), or NaN with no fix.
    double north() const
    {
        double p[3];
        if (!PadAvg::lla(avg, t_ms, p, nullptr, nullptr)) return NAN;
        return (p[0] - kLat) * PadAvg::kRadiusM;
    }
};

TEST(PadAverage, takesOnlyTheReceiversOwnFixes)
{
    // replay, sim running, latch
    EXPECT_TRUE(PadAvg::takesFixes(false, false, false));
    EXPECT_FALSE(PadAvg::takesFixes(false, true, false));
    EXPECT_FALSE(PadAvg::takesFixes(false, true, true)) << "a sim's synthetic GNSS";
    EXPECT_FALSE(PadAvg::takesFixes(false, false, true)) << "a flown-out sim's held LANDED";
    EXPECT_TRUE(PadAvg::takesFixes(true, true, true)) << "a rig replay's fixes are the receiver's";

    EXPECT_EQ(PadAvg::launchKind(false, false, false), Launch::Own) << "a real flight, or one restored";
    EXPECT_EQ(PadAvg::launchKind(false, true, true), Launch::Sim);
    EXPECT_EQ(PadAvg::launchKind(false, true, false), Launch::Sim);
    EXPECT_EQ(PadAvg::launchKind(false, false, true), Launch::Sim) << "a restored sim (the bench latch)";
    EXPECT_EQ(PadAvg::launchKind(true, true, true), Launch::Own) << "a rig replay";

    // the launch is a sim's exactly when the average refuses its fixes
    for (int b = 0; b < 8; ++b)
    {
        const bool r = b & 1, a = b & 2, l = b & 4;
        EXPECT_EQ(PadAvg::launchKind(r, a, l) == Launch::Sim, !PadAvg::takesFixes(r, a, l)) << b;
    }
}

// ── The rolling window ───────────────────────────────────────────────

TEST(PadAverage, theWindowIsTheFixesFrom10sTo2MinutesOld)
{
    EXPECT_EQ(PadAvg::kWindowMs, 120000u);
    EXPECT_EQ(PadAvg::kHoldOffMs, 10000u);

    // 1 Hz, each fix a metre further north than the last: fix i is i m north
    Fc fc;
    for (int i = 1; i <= 300; ++i) fc.fixes(1, (double)i);
    // read at the last fix (300 s): a bin counts when all it could hold is
    // inside the window, so at 1 Hz the fixes 11 s to 119 s old, 109 of them
    const PadAvg::Window w = fc.window();
    EXPECT_EQ(w.n, 109u);
    EXPECT_EQ(w.span_ms, 108000u);
    const double mean = (181.0 + 289.0) / 2.0;   // fixes 181..289
    EXPECT_NEAR(fc.north(), mean, 1e-6);
    // their scatter: a uniform run of 109 one-metre steps
    EXPECT_NEAR(w.scatter_m, std::sqrt((109.0 * 109.0 - 1.0) / 12.0), 1e-3);
}

TEST(PadAverage, theBinsHoldAnyFixRate)
{
    // 10 Hz for 200 s: the same 109 seconds, ten fixes each
    PadAvg::State a;
    for (uint32_t t = 100; t <= 200000; t += 100) PadAvg::add(a, kLat, kLon, kH, t);
    PadAvg::Window w;
    ASSERT_TRUE(PadAvg::window(a, 200000, w));
    EXPECT_EQ(w.n, 1090u);
    EXPECT_EQ(w.span_ms, 189900u - 81000u) << "the window's first fix to its last";
    EXPECT_NEAR(w.lla[2], kH, 1e-9);
    EXPECT_NEAR(w.scatter_m, 0.0f, 1e-4);
}

TEST(PadAverage, aMoveIsForgottenTwoMinutesLater)
{
    // powered at the prep table, 20 m north, then carried to the rail
    Fc fc;
    fc.fixes(300, 20.0);
    fc.fixes(60, 0.0);
    // a minute on the rail: of the fixes 11..119 s old, those up to 59 s are
    // the rail's (49) and the rest the prep table's (60)
    EXPECT_NEAR(fc.north(), 20.0 * 60.0 / 109.0, 1e-6);
    fc.fixes(70, 0.0);
    EXPECT_NEAR(fc.north(), 0.0, 1e-9) << "2 min 10 s on the rail: the rail only";
    // before, the average from power-up was still 20 * 300 / 430 = 14 m north
}

TEST(PadAverage, theFirstOfTheBoostNeverGetsIn)
{
    // ten minutes on the rail, then a boost the FC detects 3 s in: the fixes
    // up to the detection climb and drift, and the average freezes there
    Fc fc;
    fc.fixes(600, 0.0);
    fc.fixes(1, 2.0, 0.0, 5.0);
    fc.fixes(1, 10.0, 0.0, 60.0);
    fc.fixes(1, 30.0, 0.0, 250.0);
    fc.launch();
    EXPECT_NEAR(fc.north(), 0.0, 1e-9);
    double p[3];
    ASSERT_TRUE(PadAvg::lla(fc.avg, fc.t_ms, p, nullptr, nullptr));
    EXPECT_NEAR(p[2], kH, 1e-9) << "nor its height";

    // read as at the freeze for the rest of the flight: nothing ages out
    const PadAvg::Window at_launch = fc.window();
    fc.fixes(900, 3000.0);   // the flight: not taken
    fc.wait(3600000);
    const PadAvg::Window later = fc.window();
    EXPECT_EQ(later.n, at_launch.n);
    EXPECT_EQ(later.n, 109u);
    EXPECT_NEAR(fc.north(), 0.0, 1e-9);
}

TEST(PadAverage, noFixFor2MinutesIsNoPad)
{
    // the receiver lost on the pad: its old fixes are not kept past the window
    Fc fc;
    fc.fixes(300, 0.0);
    fc.wait(60000);
    EXPECT_NEAR(fc.north(), 0.0, 1e-9) << "a minute without: the fixes before it";
    fc.wait(60000);
    EXPECT_TRUE(std::isnan(fc.north())) << "two minutes without: none";
    fc.fixes(30, 4.0);
    EXPECT_NEAR(fc.north(), 4.0, 1e-9);
}

// ── Sim resets (#1783) ───────────────────────────────────────────────

TEST(PadAverage, aSimsResetReopensTheAverageWithItsFixesKept)
{
    Fc fc, nosim;
    fc.fixes(300, 20.0);      // five minutes at the prep table, 20 m north
    nosim.fixes(300, 20.0);
    EXPECT_EQ(fc.simStart(), AtSimReset::Unchanged);
    fc.fixes(30, 20.0);       // the sim on the pad: its fixes are not taken
    fc.launch();
    ASSERT_TRUE(fc.avg.frozen);
    EXPECT_EQ(fc.avg.frozen_by, Launch::Sim);
    EXPECT_EQ(fc.window().n, 90u) << "the window at the sim's launch: its last 30 s without a fix taken";
    fc.fixes(60, 20.0);
    EXPECT_EQ(fc.simStop(), AtSimReset::Reopened);
    EXPECT_FALSE(fc.avg.frozen);
    EXPECT_EQ(fc.avg.frozen_by, Launch::None);
    EXPECT_EQ(fc.window().n, 30u) << "the fixes from before the sim are kept, those not yet 2 min old";
    EXPECT_NEAR(fc.north(), 20.0, 1e-9);

    // carried to the rail: ten minutes there
    nosim.t_ms = fc.t_ms;
    fc.fixes(600, 0.0);
    nosim.fixes(600, 0.0);
    double a[3], b[3];
    float sa = 0, sb = 0;
    ASSERT_TRUE(PadAvg::lla(fc.avg, fc.t_ms, a, &sa, nullptr));
    ASSERT_TRUE(PadAvg::lla(nosim.avg, nosim.t_ms, b, &sb, nullptr));
    for (int i = 0; i < 3; ++i) EXPECT_EQ(a[i], b[i]) << "the average a board with no sim has, axis " << i;
    EXPECT_EQ(sa, sb);
    EXPECT_NEAR(fc.north(), 0.0, 1e-9);
}

TEST(PadAverage, beforeTheFixTheAverageStayedFrozenAtThePrepTable)
{
    Fc fc;
    fc.fixed = false;
    fc.fixes(300, 20.0);
    fc.simStart();
    fc.launch();
    fc.simStop();
    fc.fixes(600, 0.0);
    EXPECT_TRUE(fc.avg.frozen);
    EXPECT_NEAR(fc.north(), 20.0, 1e-6) << "the survey's pad: the prep table";
}

TEST(PadAverage, aSimRunBeforeAnyFixLeavesTheAverageOpenForTheRail)
{
    // before: frozen empty, no survey for the rest of the boot
    Fc fc;
    fc.simStart();
    fc.launch();
    EXPECT_EQ(fc.simStop(), AtSimReset::Reopened);
    EXPECT_TRUE(std::isnan(fc.north()));
    fc.fixes(30, 0.0);
    const PadAvg::Window w = fc.window();
    EXPECT_EQ(w.n, 19u);
    EXPECT_GE(w.span_ms, 10000u) << "past the seed's 10 s for pad_valid";
}

TEST(PadAverage, aFlownOutSimsResetReopensItToo)
{
    // a sim that flies out holds LANDED, the latch set, until its Stop
    Fc fc;
    fc.fixes(100, 5.0);
    fc.simStart();
    fc.launch();
    fc.sim_active = false;   // the sim's run over, the FC in LANDED
    fc.fixes(50, 400.0);
    EXPECT_NEAR(fc.north(), 5.0, 1e-9) << "the latch still keeps the fixes out";
    EXPECT_EQ(fc.simStop(), AtSimReset::Reopened);
    fc.fixes(30, 5.0);
    EXPECT_NEAR(fc.north(), 5.0, 1e-9) << "not the 400 m the latch kept out";
}

TEST(PadAverage, aSecondSimStartsFromTheReopenedAverage)
{
    Fc fc;
    fc.fixes(100, 0.0);
    fc.simStart();
    fc.launch();
    fc.sim_active = false;
    EXPECT_EQ(fc.simStart(), AtSimReset::Reopened) << "a Start from the held LANDED";
    fc.launch();
    EXPECT_EQ(fc.avg.frozen_by, Launch::Sim);
    EXPECT_EQ(fc.simStop(), AtSimReset::Reopened);
    EXPECT_EQ(fc.window().n, 89u);
    EXPECT_NEAR(fc.north(), 0.0, 1e-9);
}

TEST(PadAverage, aRealFlightsAverageRestartsAtTheNextSimReset)
{
    Fc fc;
    fc.fixes(600, 0.0);       // the first flight's rail
    fc.launch();
    EXPECT_EQ(fc.avg.frozen_by, Launch::Own);
    fc.fixes(300, 400.0);     // the flight and its landing: not taken
    EXPECT_NEAR(fc.north(), 0.0, 1e-9);
    // a sim Start in the real LANDED: its reset re-arms the FC
    EXPECT_EQ(fc.simStart(), AtSimReset::Restarted);
    EXPECT_FALSE(fc.avg.frozen);
    EXPECT_TRUE(std::isnan(fc.north())) << "empty, as at a reboot";
    fc.launch();
    EXPECT_EQ(fc.simStop(), AtSimReset::Reopened);
    fc.fixes(300, 15.0);      // the second flight's rail, 15 m from the first
    EXPECT_NEAR(fc.north(), 15.0, 1e-6) << "not pulled toward the first flight's pad";
}

TEST(PadAverage, aFlightRestoredAfterARebootRestartsAtTheNextSimReset)
{
    // main.cpp's restore freezes the (empty) average as the launch would
    Fc fc;
    fc.launch();
    fc.fixes(120, 250.0);     // the landing site: not taken
    EXPECT_TRUE(std::isnan(fc.north()));
    EXPECT_EQ(fc.simStart(), AtSimReset::Restarted);
    fc.launch();
    fc.simStop();
    fc.fixes(60, 8.0);
    EXPECT_NEAR(fc.north(), 8.0, 1e-6) << "the rail only";

    // a restored sim (the bench latch) is a sim's
    Fc bench;
    bench.fixes(30, 0.0);
    bench.sim_latched = true;
    bench.launch();
    EXPECT_EQ(bench.avg.frozen_by, Launch::Sim);
    EXPECT_EQ(bench.simStop(), AtSimReset::Reopened);
    EXPECT_EQ(bench.window().n, 19u);
}

TEST(PadAverage, aRigReplaysFreezeRestartsAtItsStop)
{
    // a replay starts only at boot, so no later replay uses the scene's pad
    Fc fc;
    fc.fixes(60, 0.0);
    fc.simStart(/*as_replay=*/true);
    fc.fixes(60, 0.0);        // the replayed sky's pad: the receiver's own fixes
    EXPECT_EQ(fc.window().n, 109u);
    fc.launch();
    EXPECT_EQ(fc.avg.frozen_by, Launch::Own);
    fc.fixes(60, 300.0);      // the replayed flight: not taken
    EXPECT_NEAR(fc.north(), 0.0, 1e-9);
    EXPECT_EQ(fc.simStop(), AtSimReset::Restarted);
    EXPECT_TRUE(std::isnan(fc.north()));

    // then an ordinary sim, before the board is back on a pad of its own
    fc.simStart();
    fc.launch();
    EXPECT_EQ(fc.simStop(), AtSimReset::Reopened);
    fc.fixes(30, 5.0);
    EXPECT_NEAR(fc.north(), 5.0, 1e-6) << "not mixed with the scene's pad";
}

TEST(PadAverage, aResetBeforeALaunchChangesNothing)
{
    Fc fc;
    fc.fixes(200, 3.0, -2.0, 1.5);
    const PadAvg::Window before = fc.window();
    EXPECT_EQ(fc.simStart(), AtSimReset::Unchanged);
    EXPECT_EQ(fc.simStop(), AtSimReset::Unchanged) << "a Stop before the sim's launch";
    const PadAvg::Window after = fc.window();
    EXPECT_EQ(after.n, before.n);
    for (int i = 0; i < 3; ++i) EXPECT_EQ(after.lla[i], before.lla[i]);
    EXPECT_FALSE(fc.avg.frozen);
}

TEST(PadAverage, theAverageItsScatterAndItsSpan)
{
    // fixes either side of a point 3 m north, 4 m east and 1 m up (2 m
    // north, 1 m east, 0.5 m up): the average is that point, the scatter
    // sqrt(2^2 + 1^2 + 0.5^2) m
    PadAvg::State a;
    uint32_t t = 5000;
    for (int i = 0; i < 50; ++i)
    {
        const double s = (i % 2) ? 1.0 : -1.0;
        PadAvg::add(a, latN(3.0 + 2.0 * s), lonE(4.0 + s), kH + 1.0 + 0.5 * s, t);
        t += 200;
    }
    double p[3];
    float scatter = 0.0f;
    uint32_t span = 0;
    EXPECT_FALSE(PadAvg::lla(a, t, p, &scatter, &span)) << "all of them younger than 10 s";
    ASSERT_TRUE(PadAvg::lla(a, 30000, p, &scatter, &span));
    EXPECT_NEAR((p[0] - kLat) * PadAvg::kRadiusM, 3.0, 1e-6);
    EXPECT_NEAR((p[1] - kLon) * PadAvg::kRadiusM * std::cos(kLat), 4.0, 1e-3);
    EXPECT_NEAR(p[2], kH + 1.0, 1e-9);
    EXPECT_NEAR(scatter, std::sqrt(5.25), 1e-4);
    EXPECT_EQ(span, 49u * 200u);
    EXPECT_FALSE(PadAvg::lla(PadAvg::State{}, 30000, p, &scatter, &span)) << "no fix";
}

}  // namespace
