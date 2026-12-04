// CENJARS 2026-11-01: the OC's verdict on whether the camera is running, from
// its rail current (#850 monitor, 10 Hz). Pins the thresholds against the
// currents the logs show, the half-second debounce, the hysteresis, and that an
// unreadable monitor is "unknown", never "dark".

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "cam_draw_policy.h"

using CamDrawPolicy::Debounce;
using CamDrawPolicy::kReads;

namespace {

void feed(Debounce& d, float amps, int n)
{
    for (int i = 0; i < n; ++i) d.update(amps);
}

}  // namespace

TEST(CamDrawPolicy, StartsUnmonitoredAndDark)
{
    Debounce d;
    EXPECT_FALSE(d.monitored());
    EXPECT_FALSE(d.drawing());
}

TEST(CamDrawPolicy, GateOffReadsMonitoredAndDark)
{
    Debounce d;
    feed(d, 0.000f, 20);
    EXPECT_TRUE(d.monitored());
    EXPECT_FALSE(d.drawing());
}

TEST(CamDrawPolicy, RunningNeedsHalfASecondOfRunningCurrent)
{
    Debounce d;
    feed(d, 0.0f, 3);
    feed(d, 0.085f, kReads - 1);   // the RunCam's boot sample, one read short
    EXPECT_FALSE(d.drawing());
    d.update(0.085f);
    EXPECT_TRUE(d.drawing());
}

TEST(CamDrawPolicy, ThresholdsSitBetweenTheLoggedLevels)
{
    // Every running level in the logs is at or above the on threshold, and the
    // gate-off reading is below the off threshold.
    for (float a : {0.085f, 0.101f, 0.140f, 0.225f, 0.321f,      // RunCam boot, recording
                    0.17f, 0.35f, 0.59f, 1.085f})                // GoPro idle, recording
    {
        Debounce d;
        feed(d, a, kReads);
        EXPECT_TRUE(d.drawing()) << a << " A";
    }
    Debounce d;
    feed(d, 0.0f, 50);
    EXPECT_FALSE(d.drawing());
}

TEST(CamDrawPolicy, OneLowReadDoesNotDropARunningCamera)
{
    Debounce d;
    feed(d, 0.2f, kReads);
    ASSERT_TRUE(d.drawing());
    feed(d, 0.0f, kReads - 1);
    d.update(0.2f);                // run broken before it completed
    feed(d, 0.0f, kReads - 1);
    EXPECT_TRUE(d.drawing());
    d.update(0.0f);
    EXPECT_FALSE(d.drawing());     // kReads in a row: the gate went off
}

TEST(CamDrawPolicy, HysteresisBandHoldsTheVerdict)
{
    Debounce on;
    feed(on, 0.2f, kReads);
    feed(on, 0.040f, 50);          // between off (30 mA) and on (50 mA)
    EXPECT_TRUE(on.drawing());

    Debounce off;
    feed(off, 0.0f, kReads);
    feed(off, 0.040f, 50);
    EXPECT_FALSE(off.drawing());
}

TEST(CamDrawPolicy, NoReadingIsUnknownNotDark)
{
    Debounce d;
    feed(d, 0.2f, kReads);
    ASSERT_TRUE(d.drawing());
    d.update(NAN);
    EXPECT_FALSE(d.monitored());
    EXPECT_FALSE(d.drawing());     // drawing() never claims "running" unmonitored
    // And the debounce starts over: a fresh number has to earn "running" again.
    feed(d, 0.2f, kReads - 1);
    EXPECT_TRUE(d.monitored());
    EXPECT_FALSE(d.drawing());
    d.update(0.2f);
    EXPECT_TRUE(d.drawing());
}

TEST(CamDrawPolicy, GtvWhitePadSequence)
{
    // GTV White's camera current on the pad as the FC's ladder drove it,
    // at 10 Hz (LoRa 3 s samples, held): on at 0.178, off 3 s, on, off, on.
    struct Seg { float amps; int reads; bool want; };
    const std::vector<Seg> segs = {
        {0.000f, 10, false}, {0.178f, 80, true},  {0.000f, 30, false},
        {0.236f, 80, true},  {0.000f, 30, false}, {0.220f, 40, true},
    };
    Debounce d;
    for (const Seg& s : segs)
    {
        feed(d, s.amps, s.reads);
        EXPECT_EQ(d.drawing(), s.want) << s.amps << " A";
    }
}

// ── Recording draw (2026-12-04) ──
// A GoPro's recording draw, for the FC's GoPro start and stop
// (flight_computer/main/gopro_close_policy.h). Pins the band against the
// logged levels and Rolly Polly V's 11-21 trace, and that it never claims a
// RunCam, or anything the running verdict does not, is recording.

using CamDrawPolicy::RailVerdict;

namespace {

void feed(RailVerdict& v, float amps, int n)
{
    for (int i = 0; i < n; ++i) v.update(amps);
}

}  // namespace

TEST(CamDrawPolicyRecording, BandSitsBetweenGoProIdleAndRecording)
{
    // GoPro booted and idle, and every RunCam level: never recording draw,
    // even with the monitor's +13 % gain spread.
    for (float a : {0.085f, 0.101f, 0.140f, 0.225f, 0.321f,   // RunCam
                    0.167f, 0.214f, 0.252f, 0.35f})           // GoPro idle (11-21: 0.17-0.25)
    {
        for (float g : {0.87f, 1.0f, 1.13f})
        {
            RailVerdict v;
            feed(v, a * g, 50);
            EXPECT_TRUE(v.drawing()) << a * g << " A";
            EXPECT_FALSE(v.recordingDraw()) << a * g << " A";
        }
    }
    // GoPro recording (logs 0.59-1.09 A; 11-21 0.67-1.19 A), at -13 % too.
    for (float a : {0.59f, 0.67f, 0.909f, 1.081f, 1.19f})
    {
        for (float g : {0.87f, 1.0f, 1.13f})
        {
            RailVerdict v;
            feed(v, a * g, kReads);
            EXPECT_TRUE(v.recordingDraw()) << a * g << " A";
        }
    }
}

TEST(CamDrawPolicyRecording, NeedsHalfASecondEachWay)
{
    RailVerdict v;
    feed(v, 0.2f, 20);
    feed(v, 0.95f, kReads - 1);
    EXPECT_FALSE(v.recordingDraw());
    v.update(0.95f);
    EXPECT_TRUE(v.recordingDraw());
    feed(v, 0.25f, kReads - 1);
    EXPECT_TRUE(v.recordingDraw());   // one read short of a stop
    v.update(0.25f);
    EXPECT_FALSE(v.recordingDraw());
    EXPECT_TRUE(v.drawing());         // stopped, still powered
}

TEST(CamDrawPolicyRecording, HysteresisBandHoldsTheVerdict)
{
    RailVerdict rec;
    feed(rec, 0.95f, kReads);
    feed(rec, 0.45f, 50);             // between off (0.42) and on (0.48)
    EXPECT_TRUE(rec.recordingDraw());

    RailVerdict idle;
    feed(idle, 0.25f, kReads);
    feed(idle, 0.45f, 50);
    EXPECT_FALSE(idle.recordingDraw());
}

TEST(CamDrawPolicyRecording, NeverWithoutTheRunningVerdict)
{
    // A camera that goes from dark straight to a recording level earns the
    // running verdict in the same half second, never after recording draw.
    RailVerdict v;
    feed(v, 0.0f, 20);
    for (int i = 0; i < 2 * kReads; ++i)
    {
        v.update(0.95f);
        EXPECT_TRUE(!v.recordingDraw() || v.drawing());
    }
    EXPECT_TRUE(v.recordingDraw());
    // An unreadable monitor drops both at once: unknown, never "not recording".
    v.update(NAN);
    EXPECT_FALSE(v.monitored());
    EXPECT_FALSE(v.drawing());
    EXPECT_FALSE(v.recordingDraw());
}

TEST(CamDrawPolicyRecording, RollyPollyV_2026_11_21)
{
    // The base station's cam_a on 11-21 (one new value every 3 s, held), at the
    // 10 Hz the OC reads: gate on at T-36 s, idle, recording from T-30 s to the
    // landing; then the stop leaves it idle before the gate goes.
    struct Seg { float amps; int reads; bool drawing; bool rec; };
    const std::vector<Seg> segs = {
        {0.000f, 30, false, false},   // gate off
        {0.167f, 30, true,  false},   // T-36: booted, idle
        {0.214f, 30, true,  false},   // T-33
        {1.081f, 30, true,  true},    // T-30: recording
        {0.976f, 30, true,  true},
        {1.167f, 30, true,  true},    // landed
        {0.250f, 30, true,  false},   // a stop that took
        {0.000f, 30, false, false},   // gate off
    };
    RailVerdict v;
    for (const Seg& s : segs)
    {
        feed(v, s.amps, s.reads);
        EXPECT_EQ(v.drawing(), s.drawing) << s.amps << " A";
        EXPECT_EQ(v.recordingDraw(), s.rec) << s.amps << " A";
    }
}

TEST(CamDrawPolicyRecording, RunningVerdictIsUnchanged)
{
    // RailVerdict's running verdict is the Debounce of old, read for read.
    Debounce d;
    RailVerdict v;
    const float trace[] = {0.0f, 0.04f, 0.06f, 0.06f, 0.06f, 0.06f, 0.06f, 0.02f, 0.9f,
                           NAN,  0.2f,  0.2f,  0.2f,  0.2f,  0.2f,  0.01f, 0.01f};
    for (float a : trace)
    {
        d.update(a);
        v.update(a);
        EXPECT_EQ(d.monitored(), v.monitored());
        EXPECT_EQ(d.drawing(), v.drawing());
    }
}
