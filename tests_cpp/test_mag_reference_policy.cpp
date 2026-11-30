// #1788: the magnetometer's reference field is the model's at the pad datum,
// or none (flight_computer/main/mag_reference_policy.h).
//
// A start with no fix has no pad datum, and the datum's zeros put the model
// at 0 N 0 E: 31.8 uT and -30.2 deg of dip, which every sample of a
// calibrated magnetometer at a mid-latitude site fails. These tests run the
// rule with the real TR_GeoMag, and main.cpp's start with the real GpsInsEKF:
// a degraded start's seed (0 N 0 E, no GNSS time), the reference handed on
// as main.cpp hands it, the calibration main.cpp hands it each pass
// (setMagCalibration), and a magnetometer reading the field of 35 N 118 W.
// The raw filter's half is in test_raw_gnss_shadow.cpp and
// test_raw_nav_adapter.cpp.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include "TR_GeoMag.h"
#include "TR_GpsInsEKF.h"
#include "mag_reference_policy.h"

namespace {

constexpr double kDeg = M_PI / 180.0;
constexpr double kSiteLat = 35.0 * kDeg, kSiteLon = -118.0 * kDeg;   // the issue's 35 N 118 W
constexpr double kYear = 2026.9;

// 30 deg from vertical, as test_ekf.cpp's mag tests sit (the heading update
// is skipped near vertical): body down d = (-cos30, 0, sin30)
const float kQ[4] = {0.86603f, 0.0f, 0.50000f, 0.0f};

EkfIMUData imuAt(uint32_t t)
{
    EkfIMUData d;
    d.time_us = t;
    d.acc_x = 0.8660 * 9.807;
    d.acc_y = 0.0;
    d.acc_z = -0.5000 * 9.807;
    d.gyro_x = d.gyro_y = d.gyro_z = 0.0;
    return d;
}

// main.cpp's degraded seed with no pad datum: 0 N 0 E, no GNSS time, so no
// GNSS update ever runs against it
EkfGNSSDataLLA degradedSeed()
{
    EkfGNSSDataLLA g;
    g.time_us = 0;
    g.lat_rad = 0.0;
    g.lon_rad = 0.0;
    g.alt_m = 0.0;
    g.vel_n_mps = g.vel_e_mps = g.vel_d_mps = 0.0f;
    return g;
}

// A calibrated magnetometer at the site: the model's field there, in the body
// frame of kQ (body to NED), its horizontal part along north
EkfMagData siteMag(uint32_t t, float scale = 1.0f)
{
    float b[3];
    TR_GeoMag::fieldNED_uT(kSiteLat, kSiteLon, 0.0, kYear, b);
    const double ned[3] = {std::hypot(b[0], b[1]) * scale, 0.0, b[2] * scale};
    const double q0 = kQ[0], q1 = kQ[1], q2 = kQ[2], q3 = kQ[3];
    const double r[3][3] = {
        {1 - 2 * (q2 * q2 + q3 * q3), 2 * (q1 * q2 - q0 * q3), 2 * (q1 * q3 + q0 * q2)},
        {2 * (q1 * q2 + q0 * q3), 1 - 2 * (q1 * q1 + q3 * q3), 2 * (q2 * q3 - q0 * q1)},
        {2 * (q1 * q3 - q0 * q2), 2 * (q2 * q3 + q0 * q1), 1 - 2 * (q1 * q1 + q2 * q2)}};
    EkfMagData m;
    m.time_us = t;
    m.mag_x = r[0][0] * ned[0] + r[1][0] * ned[1] + r[2][0] * ned[2];
    m.mag_y = r[0][1] * ned[0] + r[1][1] * ned[1] + r[2][1] * ned[2];
    m.mag_z = r[0][2] * ned[0] + r[1][2] * ned[1] + r[2][2] * ned[2];
    return m;
}

// main.cpp's start, either way: `fixed` hands on the rule's field; before, the
// model at the datum's zeros, at the model's epoch (no fix: no date). Then
// the magnetometer's calibration, as main.cpp hands it each pass.
void startDegraded(GpsInsEKF& ekf, bool fixed, bool calibrated = true)
{
    ekf.init(imuAt(0), degradedSeed(), siteMag(0));
    ekf.setQuaternion(kQ[0], kQ[1], kQ[2], kQ[3]);
    float ref[3];
    if (fixed)
        MagReference::atPad(/*have_pad_datum=*/false, 0.0, 0.0, 0.0, TR_GeoMag::WMM_EPOCH, ref);
    else
        TR_GeoMag::fieldNED_uT(0.0, 0.0, 0.0, TR_GeoMag::WMM_EPOCH, ref);
    ekf.setMagReference(ref);
    ekf.setMagCalibration(calibrated, false);
}

void padWait(GpsInsEKF& ekf, int samples, float scale = 1.0f)
{
    for (int i = 1; i <= samples; ++i)
    {
        const uint32_t t = static_cast<uint32_t>(i) * 2000u;   // 500 Hz
        ekf.update(true, imuAt(t), degradedSeed(), siteMag(t, scale));
    }
}

// the pad card's Mag amber (main.cpp: a fresh magnetometer the filter calls
// cal-suspect)
bool padCardAmber(const GpsInsEKF& ekf) { return ekf.getMagCalSuspect(); }

TEST(MagReference, theModelAtThePadDatumOrNone)
{
    float f[3];
    MagReference::atPad(true, kSiteLat, kSiteLon, 0.0, kYear, f);
    EXPECT_NEAR(std::sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]), 46.5, 1.0) << "the issue's 46.5 uT";
    MagReference::atPad(false, kSiteLat, kSiteLon, 0.0, kYear, f);
    EXPECT_EQ(f[0], 0.0f);
    EXPECT_EQ(f[1], 0.0f);
    EXPECT_EQ(f[2], 0.0f);
    // a restored flight that had no datum: have_ref_pos with the zeros
    MagReference::atPad(true, 0.0, 0.0, 0.0, kYear, f);
    EXPECT_EQ(f[0] * f[0] + f[1] * f[1] + f[2] * f[2], 0.0f) << "0 N 0 E is the zeros, not a place";
    GpsInsEKF ekf;
    ekf.setMagReference(f);
    EXPECT_FALSE(ekf.getMagReferenceValid()) << "no reference: the legacy window";
}

TEST(MagReference, aStartWithNoPadDatumFusesACalibratedMagnetometer)
{
    for (bool fixed : {false, true})
    {
        GpsInsEKF ekf;
        startDegraded(ekf, fixed);
        padWait(ekf, 2000);   // 4 s on the pad
        if (fixed)
        {
            EXPECT_EQ(ekf.getMagRejectedCount(), 0u);
            EXPECT_EQ(ekf.getMagFusedCount(), 2000u);
            EXPECT_FALSE(padCardAmber(ekf));
        }
        else
        {
            EXPECT_NEAR(ekf.getMagReferenceTotal_uT(), 31.8f, 0.5f) << "the model at 0 N 0 E";
            EXPECT_EQ(ekf.getMagFusedCount(), 0u) << "before: every sample refused";
            EXPECT_EQ(ekf.getMagRejectedCount(), 2000u);
            EXPECT_TRUE(padCardAmber(ekf)) << "before: the pad card's Mag amber";
        }
    }
}

TEST(MagReference, theNoneClearsAReferenceAnEarlierStartSet)
{
    // a sim's start set its site's field, and the magnetometer failed it; the
    // next start, with no pad datum, hands on none
    GpsInsEKF ekf;
    ekf.init(imuAt(0), degradedSeed(), siteMag(0));
    ekf.setQuaternion(kQ[0], kQ[1], kQ[2], kQ[3]);
    float elsewhere[3];   // a field the site's magnetometer fails: 0 N 0 E's
    TR_GeoMag::fieldNED_uT(0.0, 0.0, 0.0, kYear, elsewhere);
    ekf.setMagReference(elsewhere);
    padWait(ekf, 10);
    ASSERT_TRUE(padCardAmber(ekf));
    startDegraded(ekf, true);
    EXPECT_FALSE(ekf.getMagReferenceValid());
    EXPECT_FALSE(padCardAmber(ekf));
}

TEST(MagReference, withNoReferenceOnlyACalibratedMagnetometerIsAHeading)
{
    // #1788's review: with no reference the legacy window alone passes most
    // of an uncalibrated magnetometer's attitudes. The calibration is the
    // test left, as the raw filter's (#1590): refused, and amber.
    for (bool calibrated : {false, true})
    {
        GpsInsEKF ekf;
        startDegraded(ekf, true, calibrated);
        padWait(ekf, 500);   // the site's field: inside the window either way
        EXPECT_EQ(ekf.getMagFusedCount(), calibrated ? 500u : 0u);
        EXPECT_EQ(padCardAmber(ekf), !calibrated);
    }
    GpsInsEKF sim;
    startDegraded(sim, true, false);
    sim.setMagCalibration(false, /*sim_field=*/true);   // a sensor sim's field: the truth's
    padWait(sim, 100);
    EXPECT_EQ(sim.getMagFusedCount(), 100u);
}

TEST(MagReference, untilTheCalibrationIsKnownTheLegacyWindowAlone)
{
    // a filter the FC never told (a host harness, a tool): as before #1788
    GpsInsEKF ekf;
    ekf.init(imuAt(0), degradedSeed(), siteMag(0));
    ekf.setQuaternion(kQ[0], kQ[1], kQ[2], kQ[3]);
    padWait(ekf, 100);
    EXPECT_EQ(ekf.getMagFusedCount(), 100u);
    EXPECT_FALSE(ekf.getMagCalSuspect());
}

TEST(MagReference, theLegacyWindowStillRefusesAFieldNoEarthGives)
{
    // with no reference, a hard iron that takes the field past 80 uT
    GpsInsEKF ekf;
    startDegraded(ekf, true);
    padWait(ekf, 200, 2.0f);   // about 93 uT
    EXPECT_EQ(ekf.getMagFusedCount(), 0u);
    EXPECT_EQ(ekf.getMagRejectedCount(), 200u);
}

}  // namespace
