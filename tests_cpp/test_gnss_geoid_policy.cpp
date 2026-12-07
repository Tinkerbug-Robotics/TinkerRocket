// #1790: the geoid separation each receiver's fix heights take
// (TR_RocketComputerTypes/gnss_geoid_policy.h), and the pad average it lets
// fill (flight_computer/main/pad_average.h, addFix).
//
// The PX1105R and the gnss-sdr-dev board give heights on the ellipsoid, and
// their drivers said they had no separation, so the pad average dropped every
// fix from them: on the Beetle V2, and on the V10 board with either, the raw
// filter's pad survey never ran and the app's pad card never showed a pad
// average. Their separation is 0, and it is known.

#include <gtest/gtest.h>

#include <cmath>

#include "gnss_geoid_policy.h"
#include "pad_average.h"

using gnss_geoid::Height;

namespace {

constexpr double kLat = 0.6981317;   // rad
constexpr double kLon = -1.4835299;  // rad

// What a driver reports of its own: only the mosaic-G5 reports one, once its
// PVTGeodetic has carried the undulation.
struct Receiver
{
    uint8_t type;
    bool    reported;
    float   reported_m;
};

// main.cpp's padAverageAdd: the receiver's separation, then addFix. 600 fixes
// at 1 Hz, `h` the height as the receiver gives it.
PadAvg::State padSession(const Receiver& r, double h, bool before_the_fix = false)
{
    PadAvg::State a;
    for (uint32_t i = 0; i < 600; ++i)
    {
        float sep = 0.0f;
        bool known = gnss_geoid::separationM(r.type, r.reported, r.reported_m, sep);
        if (before_the_fix && r.type != GNSS_TYPE_MOSAIC) known = false;   // every getter but the mosaic's
        PadAvg::addFix(a, kLat, kLon, h, known, sep, 1000u * (i + 1));
    }
    return a;
}

// The fixes the average holds in all, its bins whatever their age (the
// window is pad_average.h's to test).
uint32_t fixesHeld(const PadAvg::State& a)
{
    uint32_t n = 0;
    for (const PadAvg::Bin& b : a.bin) n += b.n;
    return n;
}

// The window at the session's last fix (600 s).
constexpr uint32_t kSessionEndMs = 600000u;

TEST(GnssGeoid, eachReceiversHeight)
{
    EXPECT_EQ(gnss_geoid::heightOf(GNSS_TYPE_MOSAIC), Height::Geoid);
    EXPECT_EQ(gnss_geoid::heightOf(GNSS_TYPE_PX1105R), Height::Ellipsoid);
    EXPECT_EQ(gnss_geoid::heightOf(GNSS_TYPE_SDR), Height::Ellipsoid);
    EXPECT_EQ(gnss_geoid::heightOf(GNSS_TYPE_UBLOX), Height::Unknown);
    EXPECT_EQ(gnss_geoid::heightOf(GNSS_TYPE_LC86G), Height::Unknown);
    EXPECT_EQ(gnss_geoid::heightOf(GNSS_TYPE_NONE), Height::Unknown);
    EXPECT_EQ(gnss_geoid::heightOf(200), Height::Unknown) << "a type this firmware does not know";
}

TEST(GnssGeoid, thePx1105rAndTheGnssBoardGiveAKnownZero)
{
    for (uint8_t t : {GNSS_TYPE_PX1105R, GNSS_TYPE_SDR})
    {
        float sep = 99.0f;
        EXPECT_TRUE(gnss_geoid::separationM(t, false, 0.0f, sep)) << int(t);
        EXPECT_EQ(sep, 0.0f);
        sep = 99.0f;
        EXPECT_TRUE(gnss_geoid::separationM(t, true, -31.5f, sep)) << "nothing they report moves it";
        EXPECT_EQ(sep, 0.0f);
    }
}

TEST(GnssGeoid, theMosaicGivesItsOwnOnceReported)
{
    float sep = 99.0f;
    EXPECT_FALSE(gnss_geoid::separationM(GNSS_TYPE_MOSAIC, false, 0.0f, sep)) << "before its first PVTGeodetic";
    EXPECT_EQ(sep, 0.0f);
    EXPECT_TRUE(gnss_geoid::separationM(GNSS_TYPE_MOSAIC, true, -31.5f, sep));
    EXPECT_EQ(sep, -31.5f);
}

TEST(GnssGeoid, theOthersGiveNone)
{
    for (uint8_t t : {GNSS_TYPE_UBLOX, GNSS_TYPE_LC86G, GNSS_TYPE_NONE})
    {
        float sep = 99.0f;
        EXPECT_FALSE(gnss_geoid::separationM(t, true, -31.5f, sep)) << int(t);
        EXPECT_EQ(sep, 0.0f);
    }
}

TEST(GnssGeoid, thePadAverageFillsOnEveryRawReceiver)
{
    // ellipsoidal 280.0 m: the PX1105R and the board give it as it is; the
    // mosaic gives 311.5 m above the geoid and its undulation of -31.5 m
    const double h_ell = 280.0;
    struct Case { Receiver r; double h; };
    for (const Case& c : {Case{{GNSS_TYPE_PX1105R, false, 0.0f}, h_ell},
                          Case{{GNSS_TYPE_SDR, false, 0.0f}, h_ell},
                          Case{{GNSS_TYPE_MOSAIC, true, -31.5f}, h_ell + 31.5}})
    {
        const PadAvg::State a = padSession(c.r, c.h);
        EXPECT_EQ(fixesHeld(a), 120u) << "the ring's two minutes, " << int(c.r.type);
        double lla[3];
        uint32_t span = 0;
        ASSERT_TRUE(PadAvg::lla(a, kSessionEndMs, lla, nullptr, &span));
        EXPECT_NEAR(lla[2], h_ell, 1e-6) << "on the ellipsoid, " << int(c.r.type);
        EXPECT_GE(span, 10000u) << "the seed's pad_valid";
    }
}

TEST(GnssGeoid, beforeTheFixThePx1105rAndTheGnssBoardFilledNothing)
{
    // a model of the old getters, which said none for both: every fix dropped
    for (uint8_t t : {GNSS_TYPE_PX1105R, GNSS_TYPE_SDR})
    {
        const PadAvg::State a = padSession({t, false, 0.0f}, 280.0, /*before_the_fix=*/true);
        EXPECT_EQ(fixesHeld(a), 0u) << int(t);
        double lla[3];
        EXPECT_FALSE(PadAvg::lla(a, kSessionEndMs, lla, nullptr, nullptr))
            << "no pad average: no survey, no pad card";
    }
}

TEST(GnssGeoid, noSeparationNoFix)
{
    // the u-blox, no receiver, and a mosaic before its first undulation
    for (const Receiver& r : {Receiver{GNSS_TYPE_UBLOX, false, 0.0f}, Receiver{GNSS_TYPE_NONE, false, 0.0f},
                              Receiver{GNSS_TYPE_MOSAIC, false, 0.0f}})
        EXPECT_EQ(fixesHeld(padSession(r, 280.0)), 0u) << int(r.type);
}

TEST(GnssGeoid, addFixTakesOnlyAKnownSeparationAndOnlyWhileOpen)
{
    PadAvg::State a;
    EXPECT_FALSE(PadAvg::addFix(a, kLat, kLon, 100.0, false, 0.0f, 1000));
    EXPECT_EQ(fixesHeld(a), 0u);
    EXPECT_TRUE(PadAvg::addFix(a, kLat, kLon, 100.0, true, -20.0f, 2000));
    EXPECT_EQ(fixesHeld(a), 1u);
    EXPECT_DOUBLE_EQ(a.h0, 80.0) << "the height plus its separation";
    PadAvg::freezeAtLaunch(a, PadAvg::Launch::Own, 2500);
    EXPECT_FALSE(PadAvg::addFix(a, kLat, kLon, 100.0, true, 0.0f, 3000));
    EXPECT_EQ(fixesHeld(a), 1u);
}

}  // namespace
