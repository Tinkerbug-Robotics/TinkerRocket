// The live maxima the comms side reports (live_maxima_policy.h).
//
// The finding, Monarch at BARC 2026-12-13: the out computer's max_alt read
// 1,059 m for a ~1,126 m flight and its max_speed 1,288 m/s for a 215 m/s
// one. Its pad reference was the motor lighting (the bay's pressure started
// falling 90 ms before launch detection, so the reference sat 287 m above
// the pad), its maximum took the ejection charge's pressure pulse, and its
// speed maximum resumed on the descent when the per-detector apogee flags let
// go. Each rule is pinned here, and the flight's shape is walked end to end
// through the same calls the OC makes.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>

#include "live_maxima_policy.h"

using live_maxima::ChargeCutMax;
using live_maxima::PadReference;
using live_maxima::SpeedMax;

namespace
{

constexpr uint32_t kStepUs = 2000;   // the FC's ~500 Hz baro and NonSensor frames

float altFromPressure(float p, float ground)
{
    return 44330.0f * (1.0f - powf(p / ground, 1.0f / 5.255f));
}

float pressureFromAlt(float h, float ground)
{
    return ground * powf(1.0f - h / 44330.0f, 5.255f);
}

// A deterministic +/-1.5 Pa wobble (the BMP's noise at rest is about that).
float padNoise(uint32_t i)
{
    return 1.5f * sinf(0.37f * (float)i) * cosf(0.11f * (float)i);
}

// A coast to apogee and the fall after it: `peak` m at `t_peak` s.
float coast(float t, float peak, float t_peak)
{
    const float dt = t - t_peak;
    return peak - 4.9f * dt * dt;
}

}  // namespace

// ---------------------------------------------------------------------------
// PadReference
// ---------------------------------------------------------------------------

TEST(PadReference, IgnitionDipBeforeLaunchStaysOutOfTheReference)
{
    // Monarch's shape: 10 s on a 102,506 Pa pad, then the bay's pressure
    // falling to 98,300 Pa over the 60 ms before the FC detects launch.
    PadReference ref;
    const float pad = 102506.0f;
    uint32_t t = 1000000;
    uint32_t i = 0;
    for (; t < 11000000; t += kStepUs, ++i)
        ref.add(t, pad + padNoise(i));
    float newest = 0.0f;
    for (uint32_t k = 0; k < 30; ++k, t += kStepUs, ++i)
    {
        newest = pad - 4200.0f * (float)(k + 1) / 30.0f;
        ref.add(t, newest);
    }
    float out = 0.0f;
    ASSERT_TRUE(ref.reference(t, out));
    EXPECT_NEAR(out, pad, 1.0f);
    // The old rule took the newest sample: 290 m above the pad.
    EXPECT_GT(altFromPressure(newest, pad), 250.0f);
    EXPECT_NEAR(altFromPressure(pad, out), 0.0f, 0.1f);
}

TEST(PadReference, NothingOldEnoughYieldsNoReference)
{
    PadReference ref;
    float out = 0.0f;
    uint32_t t = 5000000;
    for (uint32_t i = 0; i < 350; ++i, t += kStepUs)   // 0.7 s
        ref.add(t, 101000.0f);
    EXPECT_FALSE(ref.reference(t, out));
    for (uint32_t i = 0; i < 50; ++i, t += kStepUs)    // to 0.8 s
        ref.add(t, 101000.0f);
    ASSERT_TRUE(ref.reference(t, out));
    EXPECT_FLOAT_EQ(out, 101000.0f);
}

TEST(PadReference, FollowsTheWeatherAFewSecondsBehind)
{
    // 100 Pa over 60 s, a fast front: the reference may lag by 0.5-2.5 s,
    // which is 1-4 Pa here, about 0.3 m.
    PadReference ref;
    uint32_t t = 0;
    float p = 0.0f;
    for (uint32_t i = 0; i < 30000; ++i, t += kStepUs)
    {
        p = 102500.0f - 100.0f * (float)i / 30000.0f;
        ref.add(t, p);
    }
    float out = 0.0f;
    ASSERT_TRUE(ref.reference(t, out));
    EXPECT_GT(out, p);
    EXPECT_LT(out - p, 5.0f);
}

TEST(PadReference, AnFcRebootStartsOver)
{
    PadReference ref;
    uint32_t t = 100000000;
    for (uint32_t i = 0; i < 2000; ++i, t += kStepUs)
        ref.add(t, 100000.0f);
    float out = 0.0f;
    ASSERT_TRUE(ref.reference(t, out));
    // The FC's micros() starts again from zero.
    ref.add(10000, 99000.0f);
    EXPECT_FALSE(ref.reference(10000, out));
}

TEST(PadReference, TheLastPadIsNotTheLandingSitesReference)
{
    // Tracking stops for the flight and resumes at LANDED, 120 s later and
    // 20 m lower: the pre-flight blocks are too old to count.
    PadReference ref;
    uint32_t t = 0;
    for (uint32_t i = 0; i < 5000; ++i, t += kStepUs)
        ref.add(t, 102500.0f);
    t += 120000000;
    float out = 0.0f;
    for (uint32_t i = 0; i < 300; ++i, t += kStepUs)
        ref.add(t, 102740.0f);
    EXPECT_FALSE(ref.reference(t, out));
    for (uint32_t i = 0; i < 200; ++i, t += kStepUs)
        ref.add(t, 102740.0f);
    ASSERT_TRUE(ref.reference(t, out));
    EXPECT_FLOAT_EQ(out, 102740.0f);
}

TEST(PadReference, NonsenseIsNotASample)
{
    PadReference ref;
    uint32_t t = 0;
    for (uint32_t i = 0; i < 1000; ++i, t += kStepUs)
    {
        ref.add(t, (i % 7 == 0) ? std::numeric_limits<float>::quiet_NaN()
                                : (i % 11 == 0 ? -5.0f : 100500.0f));
    }
    float out = 0.0f;
    ASSERT_TRUE(ref.reference(t, out));
    EXPECT_FLOAT_EQ(out, 100500.0f);
}

// ---------------------------------------------------------------------------
// ChargeCutMax
// ---------------------------------------------------------------------------

TEST(ChargeCutMax, APlainCoastReachesItsPeakSixTenthsOfASecondLate)
{
    ChargeCutMax m;
    uint32_t t = 0;
    for (; t <= 10300000; t += kStepUs)
        m.addSample(t, coast((float)t * 1e-6f, 1000.0f, 10.0f));
    // The peak's bins are still waiting out their 0.6 s.
    EXPECT_LT(m.max(), 999.9f);
    EXPECT_GT(m.max(), 995.0f);
    for (; t <= 10700000; t += kStepUs)
        m.addSample(t, coast((float)t * 1e-6f, 1000.0f, 10.0f));
    EXPECT_NEAR(m.max(), 1000.0f, 0.05f);
}

TEST(ChargeCutMax, TheDeploymentPulseIsCutOut)
{
    // Monarch's shape: the deployment edge at 11.60 s, a 2 ms sample 240 m
    // high, then a second of +/-150 m ringing; the rocket itself is near
    // apogee (1,100 m at 12.5 s).
    ChargeCutMax m;
    ChargeCutMax raw_like;   // the same samples with no charge reported
    const uint32_t edge = 11600000;
    bool told = false;
    for (uint32_t t = 0; t <= 16000000; t += kStepUs)
    {
        const float s = (float)t * 1e-6f;
        float h = coast(s, 1100.0f, 12.5f);
        const float since = s - 11.61f;
        if (since >= 0.0f && since < 0.002f)
            h += 240.0f;
        else if (since >= 0.002f && since < 1.0f)
            h += 150.0f * sinf(40.0f * since) * expf(-1.5f * since);
        m.addSample(t, h);
        raw_like.addSample(t, h);
        if (!told && t >= edge)
        {
            m.chargeAt(edge);
            told = true;
        }
    }
    // The apogee itself falls inside the cut (11.3-12.85 s): the maximum is
    // the first bin after it, about 12.92 s, 0.9 m under the top.
    EXPECT_GT(m.max(), 1098.9f);
    EXPECT_LT(m.max(), 1100.0f);
    EXPECT_GT(raw_like.max(), 1120.0f);
}

TEST(ChargeCutMax, APyroFiredBitReachesBackOverItsPulse)
{
    // The charge lights at 9.0 s and the bay reads 200 m high through the
    // FC's 200 ms pulse; the fired bit (the pulse's END) arrives at 9.2 s.
    ChargeCutMax m;
    bool told = false;
    for (uint32_t t = 0; t <= 14000000; t += kStepUs)
    {
        const float s = (float)t * 1e-6f;
        float h = coast(s, 900.0f, 9.5f);
        if (s >= 9.0f && s < 9.9f)
            h += 200.0f;
        m.addSample(t, h);
        if (!told && t >= 9200000)
        {
            m.pyroFiredAt(t);
            told = true;
        }
    }
    // Outside -0.3..+1.25 s of the charge's 9.0 s (8.7-10.25 s) the coast is
    // at most 900 - 4.9 * 0.8^2 = 896.9 m, and a bin's median sits a little
    // further out than its edge.
    EXPECT_GT(m.max(), 896.4f);
    EXPECT_LT(m.max(), 896.9f);
}

TEST(ChargeCutMax, AnEdgeThatTrailsThePulseStillCutsIt)
{
    // The deployment marker can trail the pulse by 0.25 s (events.py).
    ChargeCutMax m;
    bool told = false;
    for (uint32_t t = 0; t <= 14000000; t += kStepUs)
    {
        const float s = (float)t * 1e-6f;
        float h = coast(s, 900.0f, 9.0f);
        if (s >= 9.0f && s < 9.1f)
            h += 300.0f;
        m.addSample(t, h);
        if (!told && t >= 9250000)
        {
            m.chargeAt(t);
            told = true;
        }
    }
    EXPECT_LT(m.max(), 900.0f);
    EXPECT_GT(m.max(), 899.0f);
}

TEST(ChargeCutMax, AStraySampleIsNotTheApogee)
{
    ChargeCutMax m;
    for (uint32_t t = 0; t <= 12000000; t += kStepUs)
    {
        float h = coast((float)t * 1e-6f, 700.0f, 8.0f);
        if (t == 6000000)
            h += 500.0f;   // one corrupt frame, no charge anywhere near it
        m.addSample(t, h);
    }
    EXPECT_NEAR(m.max(), 700.0f, 0.05f);
}

TEST(ChargeCutMax, ABarometerThatStopsStillHasItsLastBinsCounted)
{
    // Monarch's baro went silent at 15.62 s; NonSensor frames carried on.
    ChargeCutMax m;
    uint32_t t = 0;
    for (; t <= 15620000; t += kStepUs)
        m.addSample(t, coast((float)t * 1e-6f, 1126.0f, 15.5f));
    EXPECT_LT(m.max(), 1125.0f);
    for (; t <= 17000000; t += kStepUs)
        m.tick(t);
    EXPECT_NEAR(m.max(), 1126.0f, 0.05f);
}

TEST(ChargeCutMax, AnFcRebootKeepsTheMaximumAndDropsWhatWasPending)
{
    ChargeCutMax m;
    uint32_t t = 30000000;
    for (; t <= 40000000; t += kStepUs)
        m.addSample(t, 500.0f + 0.01f * (float)((t - 30000000) / kStepUs));   // to 550 m
    const float before = m.max();
    EXPECT_GT(before, 545.0f);
    EXPECT_LT(before, 550.0f);
    // The FC reboots: its clock starts again, and the 0.6 s that was pending
    // (up to 550 m) is not counted; what follows is.
    uint32_t r = 50000;
    for (; r <= 300000; r += kStepUs)
        m.addSample(r, 400.0f);
    EXPECT_FLOAT_EQ(m.max(), before);
    for (; r <= 3000000; r += kStepUs)
        m.addSample(r, 600.0f);
    EXPECT_FLOAT_EQ(m.max(), 600.0f);
}

TEST(ChargeCutMax, TheFcClockWrapsMidFlight)
{
    ChargeCutMax m;
    uint32_t t = 0xFFFFFFFFu - 5000000u;   // 5 s before micros() wraps
    for (uint32_t i = 0; i < 6000; ++i, t += kStepUs)
        m.addSample(t, 100.0f + 0.1f * (float)i);   // climbing through the wrap
    EXPECT_GT(m.max(), 100.0f + 0.1f * 5600.0f);
    EXPECT_LT(m.max(), 100.0f + 0.1f * 6000.0f);
}

TEST(ChargeCutMax, FoldInAndTheBand)
{
    ChargeCutMax m;
    m.foldIn(812.5f);
    EXPECT_FLOAT_EQ(m.max(), 812.5f);
    m.foldIn(std::numeric_limits<float>::quiet_NaN());
    m.foldIn(250000.0f);
    EXPECT_FLOAT_EQ(m.max(), 812.5f);
    for (uint32_t t = 0; t <= 2000000; t += kStepUs)
        m.addSample(t, (t % 3 == 0) ? std::numeric_limits<float>::infinity() : 900.0f);
    EXPECT_FLOAT_EQ(m.max(), 900.0f);
    m.reset();
    EXPECT_FLOAT_EQ(m.max(), 0.0f);
}

// ---------------------------------------------------------------------------
// SpeedMax
// ---------------------------------------------------------------------------

TEST(SpeedMax, StopsForGoodAtTheMasterApogee)
{
    // Monarch: 215 m/s at burnout; the master flag at T+11.6 s; both detector
    // flags let go by T+38 s; the unaided filter read 1,288 m/s under canopy.
    SpeedMax s;
    s.add(120.0f, false, false);
    s.add(215.0f, false, false);
    s.add(40.0f, true, true);
    EXPECT_TRUE(s.ascentOver());
    s.add(386.0f, false, false);    // the detectors have let go
    s.add(1288.0f, false, false);
    EXPECT_FLOAT_EQ(s.max(), 215.0f);
}

TEST(SpeedMax, ADetectorFlagStillOnlyPausesBeforeTheMaster)
{
    SpeedMax s;
    s.add(150.0f, false, false);
    s.add(400.0f, false, true);     // a false per-detector call in the boost
    s.add(180.0f, false, false);
    EXPECT_FLOAT_EQ(s.max(), 180.0f);
    EXPECT_FALSE(s.ascentOver());
}

TEST(SpeedMax, TheMasterLatchesEvenOnAnImpossibleSpeed)
{
    SpeedMax s;
    s.add(200.0f, false, false);
    s.add(99999.0f, true, false);   // a corrupt frame that carries the master bit
    s.add(300.0f, false, false);
    EXPECT_FLOAT_EQ(s.max(), 200.0f);
    s.foldIn(214.6f);
    s.foldIn(-1.0f);
    s.foldIn(2000.0f);
    EXPECT_FLOAT_EQ(s.max(), 214.6f);
}

// ---------------------------------------------------------------------------
// The OC's sequence, end to end
// ---------------------------------------------------------------------------

TEST(LiveMaxima, MonarchShapedFlightThroughTheOcsCalls)
{
    // updateDerivedAltitudeFromBMP and updateChargeCutFromNonSensor, in the
    // order the frames arrive: a pad reference while the FC is not INFLIGHT,
    // the ignition dip in the last 60 ms of the pad, a coast to 1,126 m at
    // 13.2 s, the deployment edge at 11.6 s with its pulse, and a barometer
    // that dies at 13.84 s while NonSensor frames carry on.
    const float pad = 102506.0f;
    PadReference ref;
    ChargeCutMax m;
    float ground = 0.0f;
    bool ground_set = false;
    bool told = false;
    const uint32_t launch = 2000000;
    uint32_t i = 0;
    for (uint32_t t = 0; t <= 20000000; t += kStepUs, ++i)
    {
        const bool inflight = t >= launch;
        const float s = (float)live_maxima::usSince(t, launch) * 1e-6f;   // since launch
        float h = 0.0f;
        if (inflight)
            h = (s < 1.6f) ? 0.5f * 130.0f * s * s
                           : coast(s, 1126.0f, 13.2f);
        const float since = s - 11.61f;
        if (since >= 0.0f && since < 0.002f)
            h += 240.0f;
        else if (since >= 0.002f && since < 1.0f)
            h += 150.0f * sinf(40.0f * since) * expf(-1.5f * since);
        float p = pressureFromAlt(h, pad) + padNoise(i);
        if (!inflight && t >= launch - 60000)
            p -= 4200.0f * (float)(t - (launch - 60000)) / 60000.0f;
        const bool baro_alive = s < 13.84f;
        if (baro_alive)
        {
            if (!inflight)
            {
                ref.add(t, p);
                float r = p;
                (void)ref.reference(t, r);
                ground = r;
                ground_set = true;
            }
            if (ground_set)
                m.addSample(t, altFromPressure(p, ground));
        }
        if (!told && inflight && s >= 11.6f)
        {
            m.chargeAt(t);
            told = true;
        }
        m.tick(t);
    }
    EXPECT_NEAR(ground, pad, 1.0f);
    // Coast samples outside the cut (to 11.3 s, and 12.85-13.84 s) reach
    // 1,126 m at 13.2 s.
    EXPECT_NEAR(m.max(), 1126.0f, 0.5f);
}
