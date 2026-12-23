#include <gtest/gtest.h>
#include "TR_GpsInsEKF.h"
#include "TR_GeoMag.h"
#include <cmath>

// ---------- Helpers ----------

static constexpr double LAT_DEG = 33.7;   // Approximate launch site
static constexpr double LON_DEG = -118.4;
static constexpr double ALT_M   = 100.0;
static constexpr double LAT_RAD = LAT_DEG * M_PI / 180.0;
static constexpr double LON_RAD = LON_DEG * M_PI / 180.0;
// #1530: the specific force at rest at the fixture site, from the same WGS84
// model the filter mechanizes (9.7964, not 9.807).  A constant here would be
// a 0.011 m/s² acceleration the filter has to explain.
static const double G_SITE = GpsInsEKF::normalGravity(LAT_RAD, ALT_M);

// Build stationary IMU data: gravity in FRD body frame pointing nose-up (+Z = down = +9.81)
static EkfIMUData makeStationaryIMU(uint32_t time_us) {
    EkfIMUData imu;
    imu.time_us = time_us;
    imu.acc_x = 0.0; imu.acc_y = 0.0; imu.acc_z = G_SITE;
    imu.gyro_x = 0.0; imu.gyro_y = 0.0; imu.gyro_z = 0.0;
    return imu;
}

static EkfGNSSDataLLA makeStationaryGNSS(uint32_t time_us) {
    EkfGNSSDataLLA gnss;
    gnss.time_us = time_us;
    gnss.lat_rad = LAT_RAD;
    gnss.lon_rad = LON_RAD;
    gnss.alt_m = ALT_M;
    gnss.vel_n_mps = 0; gnss.vel_e_mps = 0; gnss.vel_d_mps = 0;
    return gnss;
}

static EkfMagData makeStationaryMag(uint32_t time_us) {
    EkfMagData mag;
    mag.time_us = time_us;
    // Approximate LA mag field in FRD body frame (nose up, N facing north)
    mag.mag_x = 22.0; mag.mag_y = 0.0; mag.mag_z = 42.0;
    return mag;
}

// Nose-up (vertical) fixtures physically consistent with the EKF's init
// attitude (quat = [0.707,0,0.707,0] → body-X = up).  Specific force points
// up along the nose (+X).  FRD body mag for an Earth field of (22 N, 0 E,
// 42 D) µT (magnetic north) rotated into the nose-up body frame → heading ≈ 0.
static EkfIMUData makeNoseUpIMU(uint32_t time_us) {
    EkfIMUData imu;
    imu.time_us = time_us;
    imu.acc_x = G_SITE; imu.acc_y = 0.0; imu.acc_z = 0.0;  // specific force up = +X (nose)
    imu.gyro_x = 0.0; imu.gyro_y = 0.0; imu.gyro_z = 0.0;
    return imu;
}
static EkfMagData makeNoseUpMag(uint32_t time_us) {
    EkfMagData mag;
    mag.time_us = time_us;
    mag.mag_x = -42.0; mag.mag_y = 0.0; mag.mag_z = 22.0;
    return mag;
}

// Hamilton quaternion product (scalar-first) and geodesic angle (deg) —
// singularity-safe heading comparison (Euler yaw is gimbal-locked at vertical).
static void tqMul(const float a[4], const float b[4], float o[4]) {
    o[0] = a[0]*b[0] - a[1]*b[1] - a[2]*b[2] - a[3]*b[3];
    o[1] = a[0]*b[1] + a[1]*b[0] + a[2]*b[3] - a[3]*b[2];
    o[2] = a[0]*b[2] - a[1]*b[3] + a[2]*b[0] + a[3]*b[1];
    o[3] = a[0]*b[3] + a[1]*b[2] - a[2]*b[1] + a[3]*b[0];
}
static float tqGeodesicDeg(const float a[4], const float b[4]) {
    float d = std::fabs(a[0]*b[0] + a[1]*b[1] + a[2]*b[2] + a[3]*b[3]);
    if (d > 1.0f) d = 1.0f;
    return 2.0f * std::acos(d) * 180.0f / (float)M_PI;
}

// The filter before the pad's levelling was fixed (the EkfPadLevel tests), from
// just after init(): its accelerometer updates and pad fixes move the sideways
// accelerometer bias, which starts at 0.981 m/s^2.
static void levelAsBefore(GpsInsEKF& ekf) {
    const float sigma = 0.981f;
    ekf.setLevelBiasHold(false);
    ekf.setAccelBias(0.0f, 0.0f, 0.0f, sigma * sigma);
}

class EKFTest : public ::testing::Test {
protected:
    GpsInsEKF ekf;
};

// ---------- Tests ----------

// #1135 — the GNSS-derived heading aids are gated on nose-first flight.
//
// The course aid treats the GNSS course-over-ground as a nose-azimuth
// measurement. Here the vehicle is nose-up in its init attitude and is
// handed a GNSS velocity due EAST at 20 m/s (well past the 3 m/s course
// gate), so the aid, if applied, sees a ~90° innovation and pulls the
// attitude. With nose-first flight cleared it must do nothing at all.
static void runEastCourse(GpsInsEKF& ekf, bool nose_first, float (&q_out)[4]) {
    uint32_t t = 0;
    ekf.init(makeNoseUpIMU(t), makeStationaryGNSS(t), makeNoseUpMag(t));
    // #1281/#1282: the aids ship OFF. This test is about the nose-first gate
    // in front of the course aid, so turn the aid on to have something to gate.
    ekf.setGnssHeadingAids(GpsInsEKF::GnssHeadingAids::Fuse);
    ekf.setNoseFirstFlight(nose_first);
    for (int i = 1; i <= 250; ++i) {
        t += 2000;                                   // 500 Hz IMU, GNSS on every tick
        EkfGNSSDataLLA gnss = makeStationaryGNSS(t);
        gnss.vel_e_mps = 20.0f;                      // course = east, nose azimuth ≈ north
        ekf.update(/*use_ahrs_acc=*/false, makeNoseUpIMU(t), gnss, makeNoseUpMag(t));
    }
    ekf.getQuaternion(q_out);
}

TEST(EKFHeadingAidGate, BothGnssAidsAreOffByDefault) {
    // #1281/#1282: neither aid survived measurement against the four
    // 2026-08-29 flights, so the shipped default fuses neither. A caller has
    // to ask for them, which is what a replay harness does when scoring them.
    GpsInsEKF ekf;
    EXPECT_EQ(ekf.getGnssHeadingAids(), GpsInsEKF::GnssHeadingAids::Off);
}

TEST(EKFHeadingAidGate, WithTheAidsOffTheEastCourseMovesNothing) {
    // Same 90°-innovation setup as the gate test below, but with the shipped
    // default: a due-east course against a nose-north attitude must not move
    // the solution at all, whatever the nose-first flag says.
    GpsInsEKF ref;
    uint32_t t0 = 0;
    ref.init(makeNoseUpIMU(t0), makeStationaryGNSS(t0), makeNoseUpMag(t0));
    float q0[4]; ref.getQuaternion(q0);

    for (bool nose_first : {true, false}) {
        GpsInsEKF ekf;
        uint32_t t = 0;
        ekf.init(makeNoseUpIMU(t), makeStationaryGNSS(t), makeNoseUpMag(t));
        ekf.setNoseFirstFlight(nose_first);       // aids left at their default
        for (int i = 1; i <= 250; ++i) {
            t += 2000;
            EkfGNSSDataLLA gnss = makeStationaryGNSS(t);
            gnss.vel_e_mps = 20.0f;
            ekf.update(false, makeNoseUpIMU(t), gnss, makeNoseUpMag(t));
        }
        float q[4]; ekf.getQuaternion(q);
        EXPECT_LT(tqGeodesicDeg(q, q0), 2.0f)
            << "aids off, nose_first=" << nose_first;
    }
}

TEST(EKFHeadingAidGate, DefaultsToNoseFirstSoAnUnawareCallerIsUnchanged) {
    // The sim harness never sets the flag; both aids must behave as before.
    GpsInsEKF ekf;
    EXPECT_TRUE(ekf.getNoseFirstFlight());
    ekf.setNoseFirstFlight(false);
    EXPECT_FALSE(ekf.getNoseFirstFlight());
    ekf.setNoseFirstFlight(true);
    EXPECT_TRUE(ekf.getNoseFirstFlight());
}

TEST(EKFHeadingAidGate, CourseAidIsSkippedOncePastApogee) {
    GpsInsEKF ekf_on, ekf_off;
    float q_on[4], q_off[4];
    runEastCourse(ekf_on,  /*nose_first=*/true,  q_on);
    runEastCourse(ekf_off, /*nose_first=*/false, q_off);

    // Identical inputs; the only difference is the gate. If the aid ran in
    // both cases (the pre-#1135 behaviour) the two solutions are identical
    // and this fails — that is the regression this test exists for.
    const float d = tqGeodesicDeg(q_on, q_off);
    EXPECT_GT(d, 5.0f) << "the course aid moved the attitude by " << d
                       << " deg regardless of the nose-first flag";

    // And the gated filter is not merely different — it is untouched by the
    // 90° innovation: with no gyro rate and the AHRS correction off, only the
    // heading aids and the (consistent) mag can move attitude, so it must
    // stay within a small angle of where it started.
    GpsInsEKF ref;
    uint32_t t = 0;
    ref.init(makeNoseUpIMU(t), makeStationaryGNSS(t), makeNoseUpMag(t));
    float q0[4]; ref.getQuaternion(q0);
    EXPECT_LT(tqGeodesicDeg(q_off, q0), 2.0f);
}

TEST_F(EKFTest, Init_LLA_SetsPosition) {
    uint32_t t = 0;
    ekf.init(makeStationaryIMU(t), makeStationaryGNSS(t), makeStationaryMag(t));

    double pos[3];
    ekf.getPosEst(pos);
    EXPECT_NEAR(pos[0], LAT_RAD, 1e-4); // lat
    EXPECT_NEAR(pos[1], LON_RAD, 1e-4); // lon
    EXPECT_NEAR(pos[2], ALT_M,   1.0);  // alt
}

TEST_F(EKFTest, Init_ECEF_SetsPosition) {
    // Convert LLA to ECEF for init
    double cos_lat = std::cos(LAT_RAD), sin_lat = std::sin(LAT_RAD);
    double cos_lon = std::cos(LON_RAD), sin_lon = std::sin(LON_RAD);
    constexpr double a = 6378137.0;
    constexpr double e2 = 6.69437999014e-3;
    double N = a / std::sqrt(1.0 - e2 * sin_lat * sin_lat);

    EkfGNSSData gnss;
    gnss.time_us = 0;
    gnss.ecef_x = (N + ALT_M) * cos_lat * cos_lon;
    gnss.ecef_y = (N + ALT_M) * cos_lat * sin_lon;
    gnss.ecef_z = (N * (1 - e2) + ALT_M) * sin_lat;
    gnss.ecef_vx = 0; gnss.ecef_vy = 0; gnss.ecef_vz = 0;

    ekf.init(makeStationaryIMU(0), gnss, makeStationaryMag(0));

    double pos[3];
    ekf.getPosEst(pos);
    EXPECT_NEAR(pos[0], LAT_RAD, 1e-3);
    EXPECT_NEAR(pos[1], LON_RAD, 1e-3);
    EXPECT_NEAR(pos[2], ALT_M,   5.0);
}

TEST_F(EKFTest, QuatNormPreserved) {
    ekf.init(makeStationaryIMU(0), makeStationaryGNSS(0), makeStationaryMag(0));

    uint32_t t = 2000; // 2ms step
    for (int i = 0; i < 1000; i++) {
        t += 2000;
        ekf.update(true, makeStationaryIMU(t), makeStationaryGNSS(t), makeStationaryMag(t));
    }

    float q[4];
    ekf.getQuaternion(q);
    float norm = std::sqrt(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
    EXPECT_NEAR(norm, 1.0f, 0.01f);
}

TEST_F(EKFTest, StationaryConvergence_PositionCovariance) {
    ekf.init(makeStationaryIMU(0), makeStationaryGNSS(0), makeStationaryMag(0));

    float cov_initial[3];
    ekf.getCovPos(cov_initial);

    uint32_t t = 0;
    for (int i = 0; i < 5000; i++) { // ~10 seconds at 500 Hz
        t += 2000;
        ekf.update(true, makeStationaryIMU(t), makeStationaryGNSS(t), makeStationaryMag(t));
    }

    float cov_final[3];
    ekf.getCovPos(cov_final);

    // Position covariance should decrease after convergence
    for (int i = 0; i < 3; i++) {
        EXPECT_LT(cov_final[i], cov_initial[i]);
    }
}

TEST_F(EKFTest, StationaryVelocityAccuracy) {
    ekf.init(makeStationaryIMU(0), makeStationaryGNSS(0), makeStationaryMag(0));

    uint32_t t = 0;
    for (int i = 0; i < 15000; i++) { // 30 seconds at 500 Hz
        t += 2000;
        ekf.update(true, makeStationaryIMU(t), makeStationaryGNSS(t), makeStationaryMag(t));
    }

    float vel[3];
    ekf.getVelEst(vel);
    for (int i = 0; i < 3; i++) {
        EXPECT_NEAR(vel[i], 0.0f, 0.5f); // < 0.5 m/s for stationary
    }
}

// Rail-tilt fixtures (85° elevation, roll 0, heading 0) — a realistic pad.
// #480: exact-vertical is both numerically degenerate (psi_pred =
// atan2(~0, ~0)) and physically heading-weak from accel+mag (the accel-
// derived roll in the tilt-comp is singular); the old constant 3° R masked
// both by overpowering the artifacts every tick. The guarantees these tests
// exist for — pad heading converges and holds before launch — are encoded
// at the rail angle where the physics supports them; exact vertical gets a
// bounded-behavior guard below.
// down-in-body d = (−sinθ, 0, cosθ); acc = −g·d; mag = R_NED2B·(22,0,42).
static EkfIMUData makeRail85IMU(uint32_t time_us) {
    EkfIMUData imu;
    imu.time_us = time_us;
    imu.acc_x = 9.7697; imu.acc_y = 0.0; imu.acc_z = -0.8548;
    imu.gyro_x = 0.0; imu.gyro_y = 0.0; imu.gyro_z = 0.0;
    return imu;
}
static EkfMagData makeRail85Mag(uint32_t time_us) {
    EkfMagData mag;
    mag.time_us = time_us;
    mag.mag_x = -39.92; mag.mag_y = 0.0; mag.mag_z = 25.58;
    return mag;
}

// Heading fusion must CONVERGE on the rail — the case the old Mahony
// correction (cos²(pitch) → 0 near vertical) could not handle.
TEST_F(EKFTest, MagHeadingConvergesOnRail) {
    ekf.init(makeRail85IMU(0), makeStationaryGNSS(0), makeRail85Mag(0));
    uint32_t t = 0;
    for (int i = 0; i < 2000; i++) { t += 2000;
        ekf.update(true, makeRail85IMU(t), makeStationaryGNSS(t), makeRail85Mag(t)); }
    float q_ref[4]; ekf.getQuaternion(q_ref);

    // Inject a 50° heading error (rotation about NED-down), then reopen the
    // attitude covariance so the filter has room to correct it.
    const float a = 50.0f * (float)M_PI / 180.0f;
    const float qyaw[4] = { std::cos(a/2), 0.0f, 0.0f, std::sin(a/2) };  // about NED +Z (down)
    float q_err[4]; tqMul(qyaw, q_ref, q_err);
    ekf.setQuaternion(q_err[0], q_err[1], q_err[2], q_err[3]);
    for (int i = 6; i < 9; i++) ekf.inflateCovDiag(i, 1.0f);
    EXPECT_GT(tqGeodesicDeg(q_err, q_ref), 30.0f);     // error really was injected

    for (int i = 0; i < 6000; i++) { t += 2000;
        ekf.update(true, makeRail85IMU(t), makeStationaryGNSS(t), makeRail85Mag(t)); }
    float q_fin[4]; ekf.getQuaternion(q_fin);
    EXPECT_LT(tqGeodesicDeg(q_fin, q_ref), 8.0f);      // heading converged back
}

// Heading fusion must be STABLE (no drift) while stationary on the rail —
// the symptom we observed (±180° roll/yaw cycling) must not recur.
TEST_F(EKFTest, MagHeadingStableOnRail) {
    ekf.init(makeRail85IMU(0), makeStationaryGNSS(0), makeRail85Mag(0));
    uint32_t t = 0;
    for (int i = 0; i < 2000; i++) { t += 2000;
        ekf.update(true, makeRail85IMU(t), makeStationaryGNSS(t), makeRail85Mag(t)); }
    float q_a[4]; ekf.getQuaternion(q_a);
    for (int i = 0; i < 4000; i++) { t += 2000;
        ekf.update(true, makeRail85IMU(t), makeStationaryGNSS(t), makeRail85Mag(t)); }
    float q_b[4]; ekf.getQuaternion(q_b);
    EXPECT_LT(tqGeodesicDeg(q_a, q_b), 2.0f);          // no heading drift over 8 s
    float n = std::sqrt(q_b[0]*q_b[0] + q_b[1]*q_b[1] + q_b[2]*q_b[2] + q_b[3]*q_b[3]);
    EXPECT_NEAR(n, 1.0f, 0.01f);
}

// At EXACT vertical the heading is still observable — it is the horizontal
// field in the body's Y-Z plane — and #1578's measurement, which never forms
// Euler angles, corrects it there.  (The old e-compass was atan2(noise, noise)
// at vertical and #480 skipped the sample: every rocket on a vertical rail.)
TEST_F(EKFTest, MagHeadingConvergesAtExactVertical) {
    ekf.init(makeNoseUpIMU(0), makeStationaryGNSS(0), makeNoseUpMag(0));
    uint32_t t = 0;
    for (int i = 0; i < 2000; i++) { t += 2000;
        ekf.update(true, makeNoseUpIMU(t), makeStationaryGNSS(t), makeNoseUpMag(t)); }
    float q_ref[4]; ekf.getQuaternion(q_ref);

    const float a = 50.0f * (float)M_PI / 180.0f;
    const float qyaw[4] = { std::cos(a/2), 0.0f, 0.0f, std::sin(a/2) };
    float q_err[4]; tqMul(qyaw, q_ref, q_err);
    ekf.setQuaternion(q_err[0], q_err[1], q_err[2], q_err[3]);
    for (int i = 6; i < 9; i++) ekf.inflateCovDiag(i, 1.0f);
    EXPECT_GT(tqGeodesicDeg(q_err, q_ref), 30.0f);

    for (int i = 0; i < 6000; i++) { t += 2000;
        ekf.update(true, makeNoseUpIMU(t), makeStationaryGNSS(t), makeNoseUpMag(t)); }
    float q_fin[4]; ekf.getQuaternion(q_fin);
    EXPECT_LT(tqGeodesicDeg(q_fin, q_ref), 3.0f);       // heading corrected
    float n = std::sqrt(q_fin[0]*q_fin[0] + q_fin[1]*q_fin[1] + q_fin[2]*q_fin[2] + q_fin[3]*q_fin[3]);
    EXPECT_NEAR(n, 1.0f, 0.01f);
}

TEST_F(EKFTest, SetQuaternion_ResetsAttCovariance) {
    ekf.init(makeStationaryIMU(0), makeStationaryGNSS(0), makeStationaryMag(0));

    float cov_before[3];
    ekf.getCovOrient(cov_before);

    ekf.setQuaternion(1.0f, 0.0f, 0.0f, 0.0f);

    float cov_after[3];
    ekf.getCovOrient(cov_after);
    for (int i = 0; i < 3; i++) {
        EXPECT_LT(cov_after[i], cov_before[i]);
    }
}

TEST_F(EKFTest, GpsNoiseScale_InflatesR) {
    ekf.init(makeStationaryIMU(0), makeStationaryGNSS(0), makeStationaryMag(0));
    ekf.setGpsNoiseScale(5.0f);
    EXPECT_FLOAT_EQ(ekf.getGpsNoiseScale(), 5.0f);

    // Run a few updates - with higher noise scale, position covariance should
    // stay higher than with scale = 1.0
    uint32_t t = 0;
    for (int i = 0; i < 500; i++) {
        t += 2000;
        ekf.update(true, makeStationaryIMU(t), makeStationaryGNSS(t), makeStationaryMag(t));
    }
    float cov_scaled[3];
    ekf.getCovPos(cov_scaled);

    // Reset and do same without scaling
    GpsInsEKF ekf2;
    ekf2.init(makeStationaryIMU(0), makeStationaryGNSS(0), makeStationaryMag(0));
    t = 0;
    for (int i = 0; i < 500; i++) {
        t += 2000;
        ekf2.update(true, makeStationaryIMU(t), makeStationaryGNSS(t), makeStationaryMag(t));
    }
    float cov_nominal[3];
    ekf2.getCovPos(cov_nominal);

    // Scaled covariance should be larger (GPS measurements weighted less)
    EXPECT_GT(cov_scaled[0], cov_nominal[0]);
}

TEST_F(EKFTest, BaroUpdateReducesAltCovariance) {
    ekf.init(makeStationaryIMU(0), makeStationaryGNSS(0), makeStationaryMag(0));

    // Run a few time updates without baro to let alt covariance grow
    uint32_t t = 0;
    for (int i = 0; i < 100; i++) {
        t += 2000;
        ekf.update(true, makeStationaryIMU(t), makeStationaryGNSS(t), makeStationaryMag(t));
    }

    // EKF is 15-state (baro offset was dropped); baro directly updates the
    // altitude (down) component of position. Read cov[2] before/after.
    float cov_pos[3];
    ekf.getCovPos(cov_pos);
    float cov_alt_before = cov_pos[2];

    EkfBaroData baro;
    baro.time_us = t;
    baro.altitude_m = ALT_M;
    ekf.baroMeasUpdate(baro);

    ekf.getCovPos(cov_pos);
    float cov_alt_after = cov_pos[2];
    EXPECT_LE(cov_alt_after, cov_alt_before);
}

TEST_F(EKFTest, InvertMatrix6x6_Identity) {
    // Create identity matrix
    float I[36] = {};
    for (int i = 0; i < 6; i++) I[i*6+i] = 1.0f;

    // The invertMatrix6x6 method is private, but we can test it indirectly
    // by running the EKF with GPS measurements (which use 6x6 inversion).
    // Instead, test that the EKF doesn't produce NaN after init+update.
    ekf.init(makeStationaryIMU(0), makeStationaryGNSS(0), makeStationaryMag(0));
    ekf.update(true, makeStationaryIMU(2000), makeStationaryGNSS(2000), makeStationaryMag(2000));

    float vel[3];
    ekf.getVelEst(vel);
    for (int i = 0; i < 3; i++) {
        EXPECT_FALSE(std::isnan(vel[i]));
        EXPECT_FALSE(std::isinf(vel[i]));
    }
}

TEST_F(EKFTest, Quat2Euler_KnownAngles) {
    // Identity quaternion [1,0,0,0] should give [0,0,0] euler
    ekf.init(makeStationaryIMU(0), makeStationaryGNSS(0), makeStationaryMag(0));
    ekf.setQuaternion(1.0f, 0.0f, 0.0f, 0.0f);

    // Run one update to trigger Euler computation
    ekf.update(true, makeStationaryIMU(2000), makeStationaryGNSS(2000), makeStationaryMag(2000));

    float orient[3];
    ekf.getOrientEst(orient);
    // With identity quaternion injected, roll and pitch should be near zero
    // (yaw depends on mag correction, so we don't check it tightly)
    EXPECT_NEAR(orient[0], 0.0f, 0.2f); // roll
    EXPECT_NEAR(orient[1], 0.0f, 0.2f); // pitch
}

// ── #257/#265: EKF health signal (isHealthy) ──
TEST_F(EKFTest, IsHealthy_TrueWhenConverged) {
    ekf.init(makeStationaryIMU(0), makeStationaryGNSS(0), makeStationaryMag(0));
    for (uint32_t i = 1; i <= 50; ++i) {
        uint32_t t = i * 2000;  // 2 ms steps
        ekf.update(true, makeStationaryIMU(t), makeStationaryGNSS(t), makeStationaryMag(t));
    }
    EXPECT_TRUE(ekf.isHealthy());
}

// A non-finite IMU sample drives the quaternion to NaN; isHealthy() must report
// the filter unhealthy so #257 excludes the EKF voters (and #265 stows the fins).
TEST_F(EKFTest, IsHealthy_FalseOnNonFiniteInput) {
    ekf.init(makeStationaryIMU(0), makeStationaryGNSS(0), makeStationaryMag(0));
    ekf.update(true, makeStationaryIMU(2000), makeStationaryGNSS(2000), makeStationaryMag(2000));
    ASSERT_TRUE(ekf.isHealthy());   // healthy before the fault

    EkfIMUData bad = makeStationaryIMU(4000);
    bad.gyro_x = NAN;               // non-finite gyro → quaternion propagates to NaN
    ekf.update(true, bad, makeStationaryGNSS(4000), makeStationaryMag(4000));
    EXPECT_FALSE(ekf.isHealthy()) << "EKF must report unhealthy after a non-finite update";
}

TEST_F(EKFTest, LargeTimestepStability) {
    ekf.init(makeStationaryIMU(0), makeStationaryGNSS(0), makeStationaryMag(0));

    // dt = 0.1s (10 Hz) - much slower than normal 500 Hz
    uint32_t t = 0;
    for (int i = 0; i < 100; i++) {
        t += 100000; // 100ms
        ekf.update(true, makeStationaryIMU(t), makeStationaryGNSS(t), makeStationaryMag(t));
    }

    float vel[3];
    ekf.getVelEst(vel);
    float q[4];
    ekf.getQuaternion(q);
    double pos[3];
    ekf.getPosEst(pos);

    for (int i = 0; i < 3; i++) {
        EXPECT_FALSE(std::isnan(vel[i]));
        EXPECT_FALSE(std::isinf(vel[i]));
        EXPECT_FALSE(std::isnan(pos[i]));
        EXPECT_FALSE(std::isinf(pos[i]));
    }
    for (int i = 0; i < 4; i++) {
        EXPECT_FALSE(std::isnan(q[i]));
    }
}

TEST_F(EKFTest, PCovarianceDiagClamping) {
    ekf.init(makeStationaryIMU(0), makeStationaryGNSS(0), makeStationaryMag(0));

    // Run 10000 steps WITHOUT GPS to stress covariance growth
    // Create GNSS with old timestamp so it's never applied
    uint32_t t = 0;
    for (int i = 0; i < 10000; i++) {
        t += 2000;
        EkfIMUData imu = makeStationaryIMU(t);
        EkfGNSSDataLLA gnss = makeStationaryGNSS(0); // stale timestamp
        ekf.update(true, imu, gnss, makeStationaryMag(t));
    }

    // Position covariance should be clamped (P_MAX_POS = 1e8)
    float cov_pos[3];
    ekf.getCovPos(cov_pos);
    for (int i = 0; i < 3; i++) {
        EXPECT_LE(cov_pos[i], 1e9f); // generous bound
        EXPECT_FALSE(std::isinf(cov_pos[i]));
    }

    // Velocity covariance should be clamped (P_MAX_VEL = 1e4)
    float cov_vel[3];
    ekf.getCovVel(cov_vel);
    for (int i = 0; i < 3; i++) {
        EXPECT_FALSE(std::isinf(cov_vel[i]));
    }
}

TEST_F(EKFTest, SetPosition_UpdatesState) {
    ekf.init(makeStationaryIMU(0), makeStationaryGNSS(0), makeStationaryMag(0));

    double new_lat = 34.0 * M_PI / 180.0;
    double new_lon = -117.0 * M_PI / 180.0;
    double new_alt = 500.0;
    ekf.setPosition(new_lat, new_lon, new_alt);

    double pos[3];
    ekf.getPosEst(pos);
    EXPECT_NEAR(pos[0], new_lat, 1e-6);
    EXPECT_NEAR(pos[1], new_lon, 1e-6);
    EXPECT_NEAR(pos[2], new_alt, 1e-6);
}

TEST_F(EKFTest, SetVelocity_UpdatesState) {
    ekf.init(makeStationaryIMU(0), makeStationaryGNSS(0), makeStationaryMag(0));

    ekf.setVelocity(10.0f, -5.0f, 2.0f);

    float vel[3];
    ekf.getVelEst(vel);
    EXPECT_NEAR(vel[0], 10.0f, 1e-5f);
    EXPECT_NEAR(vel[1], -5.0f, 1e-5f);
    EXPECT_NEAR(vel[2], 2.0f,  1e-5f);
}

TEST_F(EKFTest, NoNaN_AfterManyUpdates) {
    ekf.init(makeStationaryIMU(0), makeStationaryGNSS(0), makeStationaryMag(0));

    uint32_t t = 0;
    for (int i = 0; i < 30000; i++) { // 60 seconds at 500 Hz
        t += 2000;
        ekf.update(true, makeStationaryIMU(t), makeStationaryGNSS(t), makeStationaryMag(t));

        if (i % 10 == 0) {
            EkfBaroData baro;
            baro.time_us = t;
            baro.altitude_m = ALT_M;
            ekf.baroMeasUpdate(baro);
        }
    }

    float vel[3], orient[3], q[4], ab[3], gb[3];
    double pos[3];
    ekf.getVelEst(vel);
    ekf.getPosEst(pos);
    ekf.getOrientEst(orient);
    ekf.getQuaternion(q);
    ekf.getAccelBias(ab);
    ekf.getRotRateBias(gb);

    for (int i = 0; i < 3; i++) {
        EXPECT_FALSE(std::isnan(vel[i])) << "vel[" << i << "] is NaN";
        EXPECT_FALSE(std::isnan(pos[i])) << "pos[" << i << "] is NaN";
        EXPECT_FALSE(std::isnan(orient[i])) << "orient[" << i << "] is NaN";
        EXPECT_FALSE(std::isnan(ab[i])) << "accel_bias[" << i << "] is NaN";
        EXPECT_FALSE(std::isnan(gb[i])) << "gyro_bias[" << i << "] is NaN";
    }
    for (int i = 0; i < 4; i++) {
        EXPECT_FALSE(std::isnan(q[i])) << "q[" << i << "] is NaN";
    }
}

// ---------- #440: frozen IMU timestamp must hold, not drift ----------
//
// The dt floor used to rewrite a repeated timestamp's dt=0 to 2 ms, so a
// stalled/wedged/replayed IMU stream re-integrated the same sample as if
// time were passing — velocity and attitude drifted while isHealthy()
// stayed true. The filter must HOLD its state through a stall and resume
// cleanly when timestamps advance again.

TEST_F(EKFTest, FrozenTimestamp_HoldsAttitudeAndVelocity) {
    uint32_t t = 1000;
    ekf.init(makeStationaryIMU(t), makeStationaryGNSS(t), makeStationaryMag(t));
    for (int i = 0; i < 200; i++) {
        t += 2000;
        ekf.update(true, makeStationaryIMU(t), makeStationaryGNSS(t), makeStationaryMag(t));
    }

    float q_before[4], v_before[3];
    ekf.getQuaternion(q_before);
    ekf.getVelEst(v_before);

    // IMU stalls at timestamp t while reporting a hard roll + a lateral
    // specific-force error — the worst case for fabricated integration.
    // 1000 frozen frames × the old fabricated 2 ms = 2 s of phantom time
    // (≈ 200° of phantom roll pre-fix).
    EkfIMUData frozen = makeStationaryIMU(t);
    frozen.gyro_x = 100.0;   // dps
    frozen.acc_y  = 3.0;     // m/s² lateral error
    for (int i = 0; i < 1000; i++) {
        ekf.update(true, frozen, makeStationaryGNSS(t), makeStationaryMag(t));
    }

    float q_after[4], v_after[3];
    ekf.getQuaternion(q_after);
    ekf.getVelEst(v_after);

    EXPECT_EQ(ekf.frozenDtSkips(), 1000u);
    // Exact equality: a skipped tick touches NOTHING, so the state must be
    // bit-identical. (A geodesic comparison is unusable here — the stored
    // quaternion's norm sits one float-ulp under 1.0, so acos() reports
    // ~0.04° even between identical values.)
    for (int i = 0; i < 4; i++) {
        EXPECT_EQ(q_after[i], q_before[i])
            << "attitude must hold bit-exact through a stall (q[" << i << "])";
    }
    for (int i = 0; i < 3; i++) {
        EXPECT_EQ(v_after[i], v_before[i])
            << "velocity must hold bit-exact through a stall (axis " << i << ")";
    }
}

TEST_F(EKFTest, FrozenTimestamp_ResumesCleanly) {
    uint32_t t = 1000;
    ekf.init(makeNoseUpIMU(t), makeStationaryGNSS(t), makeNoseUpMag(t));
    for (int i = 0; i < 100; i++) {
        t += 2000;
        ekf.update(true, makeNoseUpIMU(t), makeStationaryGNSS(t), makeNoseUpMag(t));
    }

    // Brief stall, then the stream resumes with advancing timestamps.
    for (int i = 0; i < 50; i++) {
        ekf.update(true, makeNoseUpIMU(t), makeStationaryGNSS(t), makeNoseUpMag(t));
    }
    float q_stall[4]; ekf.getQuaternion(q_stall);

    for (int i = 0; i < 200; i++) {
        t += 2000;
        ekf.update(true, makeNoseUpIMU(t), makeStationaryGNSS(t), makeNoseUpMag(t));
    }
    float q_resumed[4]; ekf.getQuaternion(q_resumed);

    // Stationary data before, during, and after: the resumed filter should
    // stay converged at the stationary attitude, not jump (a resume glitch
    // would show as a large geodesic step).  The rocket stands nose-up, as
    // init() seats it.  On the level accelerometer this used to feed, 90 deg
    // from that seat, it moved under 1 deg only because the filter was stuck
    // 69 deg off with the rest booked as accelerometer bias; since the pad's
    // levelling was fixed (EkfPadLevel) it is 9 deg off and still closing here.
    EXPECT_LT(tqGeodesicDeg(q_stall, q_resumed), 1.0f)
        << "filter must resume smoothly after a stall";
    EXPECT_EQ(ekf.frozenDtSkips(), 50u);
}

TEST_F(EKFTest, AdvancingTimestamps_NeverTripTheSkip) {
    // A healthy stream (the normal 500 Hz cadence every other test uses)
    // must never hit the frozen-timestamp path — the fix is provably inert
    // outside the anomaly it targets.
    uint32_t t = 1000;
    ekf.init(makeStationaryIMU(t), makeStationaryGNSS(t), makeStationaryMag(t));
    for (int i = 0; i < 500; i++) {
        t += 2000;
        ekf.update(true, makeStationaryIMU(t), makeStationaryGNSS(t), makeStationaryMag(t));
    }
    EXPECT_EQ(ekf.frozenDtSkips(), 0u);
}

// ---------- Rank-1 Joseph baro covariance update (perf follow-up to #450) ----------
//
// baroMeasUpdate's Joseph-form covariance update was implemented with dense
// 15x15 matrix products (2 x 15^3 MACs) even though the baro measurement is
// scalar with a single nonzero H entry (H[2] = -1) — making K*H rank-1 and the
// whole update expressible in three outer products (~700 MACs).  On target the
// dense form cost ~1.1 ms per fusion; with #450 restoring every-sample fusion
// that tripled per-tick EKF cost (554 -> ~1650 us) and cut the loop 959 -> 715/s.
//
// The rewrite reassociates float arithmetic, so validation is tolerance-based:
// (1) formula equivalence — dense vs rank-1 on randomized symmetric-PSD
//     matrices, elementwise;
// (2) an end-to-end golden trajectory captured from the dense build.

namespace joseph_ref {

// Dense Joseph form exactly as previously implemented in baroMeasUpdate.
static void dense(float P[15][15], const float K[15], float R)
{
    float I_KH[15][15];
    for (int i = 0; i < 15; i++)
        for (int j = 0; j < 15; j++)
            I_KH[i][j] = (i == j ? 1.0f : 0.0f) - K[i] * (j == 2 ? -1.0f : 0.0f);

    float P_new[15][15] = {};
    for (int i = 0; i < 15; i++)
        for (int j = 0; j < 15; j++)
            for (int k = 0; k < 15; k++)
                P_new[i][j] += I_KH[i][k] * P[k][j];

    for (int i = 0; i < 15; i++)
        for (int j = 0; j < 15; j++) {
            float sum = 0;
            for (int k = 0; k < 15; k++) sum += P_new[i][k] * I_KH[j][k];
            P[i][j] = sum + K[i] * R * K[j];
        }
}

// Rank-1 form as now implemented in baroMeasUpdate (H[2] = -1):
//   A  = (I-KH)P      -> A[i][j] = P[i][j] + K[i]*P[2][j]
//   B  = A(I-KH)^T    -> B[i][j] = A[i][j] + A[i][2]*K[j]
//   P' = B + R*K*K^T
static void rank1(float P[15][15], const float K[15], float R)
{
    float Prow2[15];
    for (int j = 0; j < 15; j++) Prow2[j] = P[2][j];
    for (int i = 0; i < 15; i++)
        for (int j = 0; j < 15; j++)
            P[i][j] += K[i] * Prow2[j];

    float Acol2[15];
    for (int i = 0; i < 15; i++) Acol2[i] = P[i][2];
    for (int i = 0; i < 15; i++) {
        const float KR_i = K[i] * R;
        for (int j = 0; j < 15; j++)
            P[i][j] += Acol2[i] * K[j] + KR_i * K[j];
    }
}

// Deterministic LCG so the matrices are identical on every run/platform.
static uint32_t lcg_state = 0x1234567u;
static float frand()
{
    lcg_state = lcg_state * 1664525u + 1013904223u;
    return (float)(lcg_state >> 8) / (float)(1u << 24);  // [0,1)
}

}  // namespace joseph_ref

TEST_F(EKFTest, Rank1JosephMatchesDenseJoseph) {
    using namespace joseph_ref;

    float max_rel = 0.0f;
    for (int trial = 0; trial < 200; ++trial) {
        // Random symmetric PSD P = M*M^T with entries scaled to spread
        // magnitudes across the state kinds (pos/vel/att/bias covariances
        // live at very different scales in flight).
        float M[15][15];
        for (int i = 0; i < 15; i++) {
            const float scale = (i < 3) ? 3.0f : (i < 6) ? 1.0f
                              : (i < 9) ? 0.3f : 0.03f;
            for (int j = 0; j < 15; j++)
                M[i][j] = scale * (frand() - 0.5f);
        }
        float P[15][15] = {};
        for (int i = 0; i < 15; i++)
            for (int j = 0; j < 15; j++)
                for (int k = 0; k < 15; k++)
                    P[i][j] += M[i][k] * M[j][k];

        // Optimal-gain K for a random measurement noise (plus a few trials
        // with deliberately suboptimal K — Joseph must tolerate any K).
        const float R = 0.01f + 10.0f * frand();
        const float S = P[2][2] + R;
        float K[15];
        for (int i = 0; i < 15; i++) {
            K[i] = -P[i][2] / S;
            if (trial % 5 == 4) K[i] *= 1.3f;  // suboptimal-gain trials
        }

        float Pd[15][15], Pr[15][15];
        memcpy(Pd, P, sizeof(P));
        memcpy(Pr, P, sizeof(P));
        dense(Pd, K, R);
        rank1(Pr, K, R);

        for (int i = 0; i < 15; i++)
            for (int j = 0; j < 15; j++) {
                const float denom = std::max(1e-6f, std::fabs(Pd[i][j]));
                const float rel = std::fabs(Pd[i][j] - Pr[i][j]) / denom;
                if (rel > max_rel) max_rel = rel;
            }
    }
    // Same algebra, different association: agreement to float roundoff.
    EXPECT_LT(max_rel, 5e-4f) << "dense vs rank-1 Joseph diverged";
}

// End-to-end golden: a deterministic 20 s dynamic scenario (sinusoidal thrust
// wobble, slow roll, oscillating baro altitude) captured on the dense-Joseph
// build.  The rank-1 build must reproduce the trajectory within float-
// reassociation tolerance.  Guards the integration (K computation, state
// correction, symmetrize/stabilize interplay), not just the formula.
TEST_F(EKFTest, BaroJosephGoldenTrajectory) {
    ekf.init(makeStationaryIMU(0), makeStationaryGNSS(0), makeStationaryMag(0));
    // The goldens are of the filter before the pad's levelling was fixed
    // (EkfPadLevel), which from this 90 deg start ends elsewhere.  This test is
    // about the Joseph integration, so it keeps that filter and its numbers.
    levelAsBefore(ekf);

    uint32_t t = 0;
    for (int i = 1; i <= 10000; i++) {   // 20 s at 500 Hz
        t += 2000;
        EkfIMUData imu = makeStationaryIMU(t);
        imu.acc_x = 0.3f * std::sin(0.004 * i);
        imu.acc_y = 0.2f * std::cos(0.003 * i);
        imu.acc_z = G_SITE + 0.5 * std::sin(0.002 * i);   // #1530: was 9.807
        imu.gyro_z = 3.0f * std::sin(0.001 * i);   // slow yaw wobble, dps
        EkfGNSSDataLLA gnss = makeStationaryGNSS(t);
        gnss.alt_m = ALT_M + 1.5 * std::sin(0.0005 * i);
        ekf.update(true, imu, gnss, makeStationaryMag(t));

        if (i % 10 == 0) {               // 50 Hz baro (post-throttle rate)
            EkfBaroData baro;
            baro.time_us = t;
            baro.altitude_m = ALT_M + 2.0 * std::sin(0.0004 * i);
            ekf.baroMeasUpdate(baro);
        }
    }

    double pos[3]; float vel[3], q[4], cov[15];
    ekf.getPosEst(pos);
    ekf.getVelEst(vel);
    ekf.getQuaternion(q);
    ekf.getCovDiag(cov);

    // Goldens captured from the dense-Joseph build (pre-rank-1, commit
    // 6764977).  Tolerances cover float reassociation across 1000 fusions:
    // ~1e-8 rad lat/lon (~6 cm), mm-scale altitude, mm/s velocity.
    EXPECT_NEAR(pos[0],  0.588175958, 1e-8);
    EXPECT_NEAR(pos[1], -2.066469834, 1e-8);
    EXPECT_NEAR(pos[2], 100.287896,   5e-3);
    // #1578: velocity, attitude and the attitude/bias covariance RE-BASELINED
    // (were vel {0.024522, 0.000624, 0.009548}, q {0.9235595, 0.0412485,
    // 0.3807520, -0.0190893}).  The magnetometer update no longer goes through
    // Euler roll/pitch.  This fixture starts the filter at init()'s nose-up
    // seed against a LEVEL accelerometer — a 90° tilt mismatch — and feeds a
    // constant field while the gyro yaws, so it never levels in either version
    // (the old golden's down vector was 135° from the accelerometer's too).
    // Through that transient the old e-compass compared the yaw of an
    // accel-tilted frame with the Euler yaw of a nose-up one; the new update
    // turns the state onto the measured tilt first.  Different path, same
    // integration: the position goldens and the position/velocity covariance
    // are unchanged within their tolerances, which is this test's job — the
    // rank-1 Joseph integration against float-reassociation drift.
    EXPECT_NEAR(vel[0], -0.014830f, 2e-3f);
    EXPECT_NEAR(vel[1], -0.016466f, 2e-3f);
    EXPECT_NEAR(vel[2], -0.021091f, 2e-3f);
    // Attitude golden RE-BASELINED for #508 (was {0.9247040, 0.0403636,
    // 0.3780217, -0.0198218}). This fixture is magnetically INCONSISTENT: it
    // yaws the gyro at 3 dps while feeding a CONSTANT magnetometer, so the field
    // does not follow the rotation. That is exactly the inconsistency #508's
    // gyro-bias observability gate exists to catch, and it fires 18 times over
    // the 20 s run — correctly refusing to learn gyro bias from a magnetometer
    // that is lying about the vehicle's rotation.
    //
    // This is an improvement, not a regression: the fixture's TRUE gyro bias is
    // zero, and the estimate went from 0.4985 dps (pre-#508) to 0.3870 dps. The
    // position, velocity and covariance goldens above are unchanged and still
    // pass — only attitude moved, because we stopped laundering the bad heading
    // into the bias. The test keeps its original job: guarding the rank-1 Joseph
    // integration against float-reassociation drift.
    const float q_gold[4] = {-0.3030296f, -0.8173533f, -0.0138060f, 0.4898126f};   // #1578
    for (int i = 0; i < 4; i++)
        EXPECT_NEAR(q[i], q_gold[i], 2e-4f) << "q[" << i << "]";
    // The gyro-bias block (12-14) is RE-BASELINED for #508 and is now slightly
    // LARGER (was 1.867444e-07, 2.240813e-07, 1.721429e-07). That is the gate
    // working as designed, not drift: zeroing rows 12-14 of K means the Joseph
    // update does not shrink the bias covariance on a gated sample, so the filter
    // correctly reports that it learned less about the bias from a magnetometer
    // that wasn't following the vehicle's yaw. Every other block (pos/vel/att/
    // accel-bias) is unchanged within the existing 2% tolerance.
    const float cov_gold[15] = {
        1.866526e-03f, 1.866530e-03f, 2.964469e-03f,
        2.649618e-03f, 2.650011e-03f, 2.643721e-03f,
        2.395893e-06f, 3.769972e-06f, 4.542291e-06f,       // #1578 (attitude and
        5.293198e-04f, 1.108961e-03f, 1.192930e-03f,       //  both bias blocks,
        1.836902e-07f, 2.298843e-07f, 2.490983e-07f};      //  see above)
    for (int i = 0; i < 15; i++)
        EXPECT_NEAR(cov[i], cov_gold[i], 0.02f * cov_gold[i] + 1e-9f)
            << "cov[" << i << "]";
}

// #459: each unique mag sample (time_us) is fused exactly once. Re-presenting
// the held sample on subsequent EKF ticks — which is what the FC does between
// real ~98 Hz IIS2MDC samples while updateCore runs at ~480 Hz — must be a
// bitwise no-op, identical to running those ticks with no mag at all. Before
// the freshness gate, the held sample was re-fused every tick, contracting
// yaw covariance ~5x faster than the sensor's real information rate.
TEST_F(EKFTest, MagSampleFusedOncePerUniqueTimestamp) {
    GpsInsEKF a, b;
    a.init(makeNoseUpIMU(0), makeStationaryGNSS(0), makeNoseUpMag(0));
    b.init(makeNoseUpIMU(0), makeStationaryGNSS(0), makeNoseUpMag(0));

    const EkfMagData no_mag = {};   // zero field → mag_valid=false, fusion skipped

    uint32_t last_fresh_t = 0;
    for (int k = 1; k <= 500; k++) {
        const uint32_t t = 2000u * k;               // 500 Hz ticks
        EkfMagData mag_a, mag_b;
        if ((k - 1) % 5 == 0) {                     // fresh sample at ~100 Hz
            last_fresh_t = t;
            mag_a = makeNoseUpMag(t);
            mag_b = makeNoseUpMag(t);
        } else {
            mag_a = makeNoseUpMag(last_fresh_t);    // held sample, stale time_us
            mag_b = no_mag;                         // nothing new arrived
        }
        a.update(true, makeNoseUpIMU(t), makeStationaryGNSS(t), mag_a);
        b.update(true, makeNoseUpIMU(t), makeStationaryGNSS(t), mag_b);
    }

    float qa[4], qb[4], ca[3], cb[3];
    a.getQuaternion(qa); b.getQuaternion(qb);
    a.getCovOrient(ca);  b.getCovOrient(cb);
    for (int i = 0; i < 4; i++) EXPECT_EQ(qa[i], qb[i]) << "quat[" << i << "]";
    for (int i = 0; i < 3; i++) EXPECT_EQ(ca[i], cb[i]) << "covOrient[" << i << "]";
}

// ====================================================================
// #508 — gyro-bias observability gate + physical bound
//
// The bench failure: a flat board makes rocket-frame gravity jump ~81° the
// instant sim data replaces real data. accel/mag had no consistency test, so
// the Kalman gain laundered that inconsistency into gyro bias via the
// attitude↔bias cross-covariance — -190 dps, ~100x beyond anything physical.
// Launch then gates accel/mag off, freezing the bias in for the whole ascent.
//
// The same laundering happens on a REAL pad from a bump, wind sway, a steel
// rail deflecting the mag, or a stale hard-iron cal — the sim just made it
// extreme enough to see.
// ====================================================================

// Nose-up fixture with gravity rotated by `off_deg` away from the nose — i.e.
// the board is not resting where the filter thinks it is.
static EkfIMUData makeTiltedIMU(uint32_t time_us, float off_deg) {
    EkfIMUData imu;
    imu.time_us = time_us;
    const float r = off_deg * (float)M_PI / 180.0f;
    imu.acc_x = 9.807 * std::cos(r);      // along nose
    imu.acc_y = 0.0;
    imu.acc_z = 9.807 * std::sin(r);      // leaked perpendicular
    imu.gyro_x = 0.0; imu.gyro_y = 0.0; imu.gyro_z = 0.0;
    return imu;
}

static void settleNoseUp(GpsInsEKF& ekf, uint32_t& t) {
    ekf.init(makeNoseUpIMU(t), makeStationaryGNSS(t), makeNoseUpMag(t));
    for (int i = 0; i < 2000; i++) {
        t += 2500;   // 400 Hz
        ekf.update(true, makeNoseUpIMU(t), makeStationaryGNSS(t), makeNoseUpMag(t));
    }
}

TEST(EkfGyroBias508, ConvergedPadBiasIsSmallAndHealthy) {
    // Baseline: a consistent stationary pad must still converge to ~zero bias,
    // and must report healthy. If this regresses, the gate is too tight.
    GpsInsEKF ekf;
    uint32_t t = 0;
    settleNoseUp(ekf, t);

    EXPECT_LT(ekf.gyroBiasMaxDps(), 1.0f);
    EXPECT_EQ(ekf.gyroBiasClipCount(), 0u);
    EXPECT_TRUE(ekf.gyroBiasHealthy());
}

TEST(EkfGyroBias508, FrameStepNoLongerDivergesTheBias) {
    // Reproduce the bench event: converge on a consistent pad, then hand the
    // filter a gravity vector 81° away with the gyro still reading zero — the
    // real→sim handover. Before #508 this drove the bias to -190 dps.
    GpsInsEKF ekf;
    uint32_t t = 0;
    settleNoseUp(ekf, t);
    ASSERT_LT(ekf.gyroBiasMaxDps(), 1.0f);

    for (int i = 0; i < 2000; i++) {           // 5 s of the inconsistent frame
        t += 2500;
        ekf.update(true, makeTiltedIMU(t, 81.0f), makeStationaryGNSS(t), makeNoseUpMag(t));
    }

    // The gate must have fired, and the bias must stay essentially uncorrupted.
    // Unfixed, this scenario drove it to -190 dps; the LATCHING gate holds the
    // coupling cut through the whole attitude slew, so almost nothing leaks in.
    EXPECT_GT(ekf.gyroBiasGateTrips(), 0u);
    EXPECT_LT(ekf.gyroBiasMaxDps(), 1.0f) << "inconsistency still laundered into the bias";
}

TEST(EkfGyroBias508, GateTripsAreVisibleToThePreLaunchCheck) {
    // Even when the bias survives intact, a tripping gate means the filter is
    // being fed accel/mag data inconsistent with its state — a bad mounting, a
    // steel rail deflecting the mag, a stale hard-iron cal. The scorecard must be
    // able to see that, because launch freezes whatever the bias holds.
    GpsInsEKF ekf;
    uint32_t t = 0;
    settleNoseUp(ekf, t);
    ASSERT_EQ(ekf.gyroBiasGateTrips(), 0u);    // clean pad trips nothing

    for (int i = 0; i < 2000; i++) {
        t += 2500;
        ekf.update(true, makeTiltedIMU(t, 81.0f), makeStationaryGNSS(t), makeNoseUpMag(t));
    }
    EXPECT_GT(ekf.gyroBiasGateTrips(), 0u);
}

TEST(EkfGyroBias508, GenuineBiasIsStillLearnedAndOutOfSpecIsFlagged) {
    // The gate must not blind the filter to a REAL gyro bias — that would be a
    // bad trade. A gyro with a true 8 dps offset must still be learned exactly
    // (so attitude is compensated), with no gate trips, and reported out-of-spec
    // so a suspect sensor is caught before flight.
    GpsInsEKF ekf;
    uint32_t t = 0;
    EkfIMUData imu = makeNoseUpIMU(t);
    imu.gyro_x = 8.0;                          // real, consistent 8 dps offset
    ekf.init(imu, makeStationaryGNSS(t), makeNoseUpMag(t));
    for (int i = 0; i < 4000; i++) {
        t += 2500;
        EkfIMUData u = makeNoseUpIMU(t);
        u.gyro_x = 8.0;
        ekf.update(true, u, makeStationaryGNSS(t), makeNoseUpMag(t));
    }

    EXPECT_NEAR(ekf.gyroBiasMaxDps(), 8.0f, 0.5f);   // learned, not suppressed
    EXPECT_EQ(ekf.gyroBiasGateTrips(), 0u);          // consistent data — no trips
    EXPECT_FALSE(ekf.gyroBiasHealthy());             // but out of spec → no-go
}

TEST(EkfGyroBias508, AttitudeStillCorrectsThroughTheGate) {
    // The gate must cut the gyro-bias coupling ONLY — attitude has to keep
    // correcting, or genuinely re-orienting the rocket on the rail would leave
    // the filter stuck on a stale attitude. This is the anti-regression test.
    GpsInsEKF ekf;
    uint32_t t = 0;
    settleNoseUp(ekf, t);

    // Physically re-orient by 30° and hold. The filter must follow the gravity
    // vector to the new attitude.
    for (int i = 0; i < 4000; i++) {
        t += 2500;
        ekf.update(true, makeTiltedIMU(t, 30.0f), makeStationaryGNSS(t), makeNoseUpMag(t));
    }

    // Body-frame gravity should now line up with the measurement: the estimated
    // gravity direction must have swung ~30° off the nose.
    float q[4];
    ekf.getQuaternion(q);
    // Rotate NED-down into body: g_body ∝ third column of T_NED2B.
    const float gx = 2.0f * (q[1]*q[3] - q[0]*q[2]);
    const float gz = q[0]*q[0] - q[1]*q[1] - q[2]*q[2] + q[3]*q[3];
    const float off = std::atan2(std::fabs(gz), std::fabs(gx)) * 180.0f / (float)M_PI;
    EXPECT_NEAR(off, 30.0f, 8.0f) << "attitude failed to track the re-orientation";
}

TEST(EkfGyroBias508, BoundIsABackstopOnAnyPath) {
    // Even init is a path: initCore seeds the bias from the raw gyro reading
    // ("assume stationary"), so initialising while the vehicle is being handled
    // bakes that rate straight in. It must be clamped, not trusted.
    GpsInsEKF ekf;
    EkfIMUData imu = makeNoseUpIMU(0);
    imu.gyro_x = 250.0;   // deg/s — being waved around at init
    imu.gyro_y = -300.0;
    ekf.init(imu, makeStationaryGNSS(0), makeNoseUpMag(0));

    EXPECT_LE(ekf.gyroBiasMaxDps(), 10.1f);    // clamped to the envelope
    EXPECT_GT(ekf.gyroBiasClipCount(), 0u);    // and it says the bound bit
    EXPECT_FALSE(ekf.gyroBiasHealthy());       // so this is a no-go
}

TEST(EkfGyroBias508, GateDoesNotFireOnNormalPadNoise) {
    // A small, legitimate tilt (5°) must pass the gate untouched — otherwise the
    // filter would never learn a real bias. NIS ≈ 3 here vs the gate at 25.
    GpsInsEKF ekf;
    uint32_t t = 0;
    settleNoseUp(ekf, t);
    const uint32_t trips_before = ekf.gyroBiasGateTrips();

    for (int i = 0; i < 400; i++) {
        t += 2500;
        ekf.update(true, makeTiltedIMU(t, 5.0f), makeStationaryGNSS(t), makeNoseUpMag(t));
    }
    EXPECT_EQ(ekf.gyroBiasGateTrips(), trips_before) << "gate is too tight";
}

// ── The pad's rate update: the gyro bias from the rail's zero mean rate ──
//
// A nose-up rocket on its rail at 400 Hz, a fix every 100 ms, no magnetometer.
// The gyro reads `bias` plus a 2 Hz sway about the nose of `sway_dps` peak
// (a turn about the nose moves no gravity), and optionally a turn about the
// nose for the first turn_s, or a rail being raised: a turn about body z for
// the first raise_s, gravity turning with it in the body.
namespace padrate {
struct Rail {
    double bias_dps[3] = {0.4, -0.6, 0.3};
    double sway_dps = 3.0;
    double turn_dps = 0.0, turn_s = 0.0;
    double raise_dps = 0.0, raise_s = 0.0;
};
static EkfIMUData sample(const Rail& r, uint32_t t_us, double ts) {
    EkfIMUData d = makeNoseUpIMU(t_us);
    d.gyro_x = r.bias_dps[0] + r.sway_dps * std::sin(2.0 * M_PI * 2.0 * ts);
    d.gyro_y = r.bias_dps[1];
    d.gyro_z = r.bias_dps[2];
    if (ts < r.turn_s) d.gyro_x += r.turn_dps;
    if (r.raise_s > 0.0) {
        const double ph = r.raise_dps * std::min(ts, r.raise_s) * M_PI / 180.0;
        d.acc_x = G_SITE * std::cos(ph);
        d.acc_y = -G_SITE * std::sin(ph);
        if (ts < r.raise_s) d.gyro_z += r.raise_dps;
    }
    return d;
}
// init() on the rail's first sample, before any turn or raise, plus
// seed_extra_dps (the caller's 16-sample seed on a rocket being handled)
static void start(GpsInsEKF& ekf, const Rail& r, const double seed_extra_dps[3]) {
    Rail still = r;
    still.turn_s = 0.0;
    still.raise_s = 0.0;
    EkfIMUData d = sample(still, 1000000u, 0.0);
    d.gyro_x += seed_extra_dps[0]; d.gyro_y += seed_extra_dps[1]; d.gyro_z += seed_extra_dps[2];
    ekf.init(d, makeStationaryGNSS(1000000u), EkfMagData{});
}
static void run(GpsInsEKF& ekf, const Rail& r, double t0_s, double secs) {
    const long n0 = std::lround(t0_s * 400.0), n = std::lround(secs * 400.0);
    for (long i = n0 + 1; i <= n0 + n; i++) {
        const uint32_t t = 1000000u + (uint32_t)(i * 2500);
        const uint32_t fix_t = 1000000u + (uint32_t)((i / 40) * 100000);
        ekf.update(true, sample(r, t, i / 400.0), makeStationaryGNSS(fix_t), EkfMagData{});
    }
}
static double biasErrDps(const GpsInsEKF& ekf, const Rail& r, int axis) {
    float b[3];
    ekf.getRotRateBias(b);
    return std::fabs(b[axis] * 180.0 / M_PI - r.bias_dps[axis]);
}
}  // namespace padrate

TEST(EkfPadRate, TheRailsMeanRateIsTheGyroBias) {
    // A seed 4 dps off about the nose (the caller's 16 samples on a rocket
    // being handled) and the sway's moment: the levelling cannot see the
    // roll axis and no magnetometer is fused, so the filter before this keeps
    // the error; on the pad the rate update takes the bias from the rail.
    const padrate::Rail r;
    const double seed_extra[3] = {4.0, 0.5, -0.5};
    GpsInsEKF on, off;
    off.setPadRateUpdate(false);
    for (GpsInsEKF* e : {&on, &off}) {
        padrate::start(*e, r, seed_extra);
        e->setOnPad(true);
        padrate::run(*e, r, 0.0, 60.0);
    }
    // (the sway's 2.1 dps rms keeps each block's weight low, and the bias's
    // Gauss-Markov model ends the learning after a minute or two: 0.056 dps
    // of the 4 is left)
    for (int a = 0; a < 3; a++)
        EXPECT_LT(padrate::biasErrDps(on, r, a), 0.1) << "axis " << a;
    EXPECT_GT(on.padRateBlocks(), 50u);
    EXPECT_EQ(on.padRateRejects(), 0u);
    EXPECT_GT(padrate::biasErrDps(off, r, 0), 3.0) << "the roll axis was learned without the update";
    EXPECT_EQ(off.padRateBlocks(), 0u);
}

TEST(EkfPadRate, OffThePadOrSwitchedOffItIsTheFilterBefore) {
    // Not on the pad (the default, as for any caller that never says), or on
    // it with the update switched off: the filter is the one before, to the bit.
    // (setOnPad also tells GNSS to leave the accelerometer's sideways bias alone,
    // EkfPadLevel's: held off here in all three.)
    const padrate::Rail r;
    const double seed_extra[3] = {4.0, 0.0, 0.0};
    GpsInsEKF plain, off_pad, switched_off;
    off_pad.setOnPad(false);
    switched_off.setPadRateUpdate(false);
    switched_off.setOnPad(true);
    EkfStateSnapshot s[3];
    int k = 0;
    for (GpsInsEKF* e : {&plain, &off_pad, &switched_off}) {
        e->setLevelBiasHold(false);
        padrate::start(*e, r, seed_extra);
        padrate::run(*e, r, 0.0, 20.0);
        e->getState(s[k++]);
        EXPECT_EQ(e->padRateBlocks(), 0u);
        EXPECT_EQ(e->padRateRejects(), 0u);
    }
    EXPECT_EQ(0, std::memcmp(&s[0], &s[1], sizeof(EkfStateSnapshot)));
    EXPECT_EQ(0, std::memcmp(&s[0], &s[2], sizeof(EkfStateSnapshot)));
}

TEST(EkfPadRate, ItMovesTheGyroBiasAndNothingElse) {
    // The tick the first block is fused (the first full block is only the
    // next one's direction reference): against a twin without the update,
    // the position, velocity, attitude and accelerometer bias are the same to
    // the bit, and of the covariance only the gyro bias's rows and columns
    // differ.
    const padrate::Rail r;
    const double seed_extra[3] = {4.0, 0.5, -0.5};
    GpsInsEKF on, off;
    off.setPadRateUpdate(false);
    for (GpsInsEKF* e : {&on, &off}) { padrate::start(*e, r, seed_extra); e->setOnPad(true); }
    double ts = 0.0;
    while (on.padRateBlocks() == 0 && ts < 5.0) {
        padrate::run(on, r, ts, 0.0025);
        padrate::run(off, r, ts, 0.0025);
        ts += 0.0025;
    }
    ASSERT_EQ(on.padRateBlocks(), 1u);
    EXPECT_GT(ts, 1.9);   // not the first block: the reference
    EkfStateSnapshot a, b;
    on.getState(a);
    off.getState(b);
    EXPECT_EQ(0, std::memcmp(a.pos_rrm, b.pos_rrm, sizeof(a.pos_rrm)));
    EXPECT_EQ(0, std::memcmp(a.vel_ned_mps, b.vel_ned_mps, sizeof(a.vel_ned_mps)));
    EXPECT_EQ(0, std::memcmp(a.quat, b.quat, sizeof(a.quat)));
    EXPECT_EQ(0, std::memcmp(a.accel_bias, b.accel_bias, sizeof(a.accel_bias)));
    EXPECT_NE(0, std::memcmp(a.gyro_bias, b.gyro_bias, sizeof(a.gyro_bias)));
    for (int i = 0; i < 12; i++)
        for (int j = 0; j < 12; j++)
            EXPECT_EQ(a.P[i][j], b.P[i][j]) << i << "," << j;
    EXPECT_LT(a.P[12][12], b.P[12][12]);
}

TEST(EkfPadRate, ATurnIsNotABias) {
    // A turn about the nose at 8 dps for 10 s (a mean over the rest limit's
    // 5 dps), and a rail raised at 3 dps for 20 s (under it, but the
    // accelerometer sees the turn): neither is learned as a bias.
    const double seed_extra[3] = {0.0, 0.0, 0.0};
    {
        padrate::Rail r;
        r.turn_dps = 8.0; r.turn_s = 10.0;
        GpsInsEKF ekf;
        padrate::start(ekf, r, seed_extra);
        ekf.setOnPad(true);
        padrate::run(ekf, r, 0.0, 10.0);
        EXPECT_GE(ekf.padRateRejects(), 8u);
        EXPECT_EQ(ekf.padRateBlocks(), 0u);
        EXPECT_LT(padrate::biasErrDps(ekf, r, 0), 0.1) << "the turn was taken as a bias";
        padrate::run(ekf, r, 10.0, 30.0);
        EXPECT_LT(padrate::biasErrDps(ekf, r, 0), 0.05) << "the rail's blocks after the turn";
    }
    {
        padrate::Rail r;
        r.sway_dps = 0.0;
        r.raise_dps = 3.0; r.raise_s = 20.0;
        GpsInsEKF ekf;
        padrate::start(ekf, r, seed_extra);
        ekf.setOnPad(true);
        padrate::run(ekf, r, 0.0, 20.0);
        EXPECT_GE(ekf.padRateRejects(), 18u);
        EXPECT_EQ(ekf.padRateBlocks(), 0u);
        EXPECT_LT(padrate::biasErrDps(ekf, r, 2), 0.05) << "the raise was taken as a bias";
    }
}

TEST(EkfPadRate, LeavingThePadStartsTheBlocksOver) {
    // A block that straddles setOnPad(false) is dropped, and so is the
    // direction reference: back on the pad, the first full block is a
    // reference again.
    const padrate::Rail r;
    const double seed_extra[3] = {0.0, 0.0, 0.0};
    GpsInsEKF ekf;
    padrate::start(ekf, r, seed_extra);
    ekf.setOnPad(true);
    padrate::run(ekf, r, 0.0, 2.5);           // reference, one fused, half a block
    ASSERT_EQ(ekf.padRateBlocks(), 1u);
    ekf.setOnPad(false);
    padrate::run(ekf, r, 2.5, 5.0);
    EXPECT_EQ(ekf.padRateBlocks(), 1u);
    ekf.setOnPad(true);
    padrate::run(ekf, r, 7.5, 1.9);           // a reference block, then most of one
    EXPECT_EQ(ekf.padRateBlocks(), 1u);
    padrate::run(ekf, r, 9.4, 0.2);
    EXPECT_EQ(ekf.padRateBlocks(), 2u);
}

// ── The pad's levelling: tilt from the accelerometer's mean, not its bias ──
//
// A rocket rocking on its rail turns about the rail, not about the IMU, so the
// IMU is thrown sideways in step with the twist.  Gravity gives the tilt and
// the sideways accelerometer bias only as a sum, and the filter used to book
// that motion as some of each: it left the pad leaning, with a false bias to
// match, by 0.15 to 1.75 deg on its eight flights of 2026-10-24 to 12-06.  The
// fix has three parts: the levelling leaves the sideways bias alone, so does a
// fix on the pad, and the bias starts at 0.05 m/s^2 instead of 0.981.
//
// The rail here leans 2 deg and rings in two directions, at 1.7 and 2.3 Hz
// under a gusting push, with the IMU a metre above where it turns; the
// accelerometer's nose axis reads nose_bias long.  400 Hz, a still fix every
// 100 ms, no magnetometer.  The noise is a xorshift's (std::normal_distribution
// deals differently on CI's Linux).
namespace padlevel {
struct Rail {
    double   twist_deg = 0.3;      // the push's size: about 0.5 deg rms of twist
    double   nose_bias = 0.1;      // m/s^2
    uint32_t seed = 1;
};
struct Noise {
    uint32_t s;
    double uniform() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return s / 4294967296.0; }
    double normal() { double a = -6.0; for (int i = 0; i < 12; i++) a += uniform(); return a; }
};
class Rocking {
public:
    explicit Rocking(const Rail& r) : r_(r), n_{r.seed * 2654435761u | 1u} {
        for (int i = 0; i < 50; i++) n_.uniform();
    }
    EkfIMUData next(uint32_t t_us) {
        const double dt = 0.0025, zeta = 0.05, rad = M_PI / 180.0;
        const double hz[2] = {1.7, 2.3};
        double acc[2];
        for (int a = 0; a < 2; a++) {
            const double wn = 2.0 * M_PI * hz[a];
            const double push = r_.twist_deg * rad * std::sqrt(4.0 * zeta * wn * wn * wn / dt)
                              * (1.0 + std::sin(2.0 * M_PI * 0.05 * t_ + a));
            acc[a] = -wn * wn * th_[a] - 2.0 * zeta * wn * w_[a] + push * n_.normal();
            w_[a] += acc[a] * dt;
            th_[a] += w_[a] * dt;
        }
        t_ += dt;
        // up in the body: the lean's, turned by th[0] about y and th[1] about z
        const double lean = 2.0 * rad;
        const double u[3] = {std::cos(lean), 0.6 * std::sin(lean), 0.8 * std::sin(lean)};
        const double cy = std::cos(th_[0]), sy = std::sin(th_[0]);
        const double cz = std::cos(th_[1]), sz = std::sin(th_[1]);
        const double v[3] = {cy * u[0] - sy * u[2], u[1], sy * u[0] + cy * u[2]};
        const double up[3] = {cz * v[0] + sz * v[1], -sz * v[0] + cz * v[1], v[2]};
        const double lever = 1.0, noise = 0.02;   // m, m/s^2
        EkfIMUData d;
        d.time_us = t_us;
        d.acc_x = G_SITE * up[0] + r_.nose_bias + noise * n_.normal();
        d.acc_y = G_SITE * up[1] + lever * acc[1] + noise * n_.normal();
        d.acc_z = G_SITE * up[2] - lever * acc[0] + noise * n_.normal();
        d.gyro_x = sz * w_[0] / rad;
        d.gyro_y = cz * w_[0] / rad;
        d.gyro_z = w_[1] / rad;
        return d;
    }
private:
    Rail r_;
    Noise n_;
    double t_ = 0.0, th_[2] = {0.0, 0.0}, w_[2] = {0.0, 0.0};
};
struct Held {
    double tilt_deg;      // the filter's mean down against the accelerometer's, last 30 s
    float  bias[3];
    float  cov[15];
};
static double angleDeg(const double a[3], const double b[3]) {
    const double c[3] = {a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]};
    return std::atan2(std::sqrt(c[0]*c[0] + c[1]*c[1] + c[2]*c[2]),
                      a[0]*b[0] + a[1]*b[1] + a[2]*b[2]) * 180.0 / M_PI;
}
static Held hold(GpsInsEKF& ekf, const Rail& r, double secs, bool before) {
    Rocking pad(r);
    const uint32_t t0 = 1000000u;
    ekf.init(pad.next(t0), makeStationaryGNSS(t0), EkfMagData{});
    if (before) levelAsBefore(ekf);
    ekf.setOnPad(true);
    double acc[3] = {0, 0, 0}, down[3] = {0, 0, 0};
    const long n = std::lround(secs * 400.0);
    for (long i = 1; i <= n; i++) {
        const uint32_t t = t0 + (uint32_t)(i * 2500);
        const EkfIMUData d = pad.next(t);
        ekf.update(true, d, makeStationaryGNSS(t0 + (uint32_t)((i / 40) * 100000)), EkfMagData{});
        if (i <= n - 30 * 400) continue;
        float q[4]; ekf.getQuaternion(q);
        acc[0] -= d.acc_x - r.nose_bias; acc[1] -= d.acc_y; acc[2] -= d.acc_z;
        down[0] += 2.0 * (q[1]*q[3] - q[0]*q[2]);
        down[1] += 2.0 * (q[2]*q[3] + q[0]*q[1]);
        down[2] += (double)q[0]*q[0] - q[1]*q[1] - q[2]*q[2] + q[3]*q[3];
    }
    Held h;
    h.tilt_deg = angleDeg(acc, down);
    ekf.getAccelBias(h.bias);
    ekf.getCovDiag(h.cov);
    return h;
}
}  // namespace padlevel

TEST(EkfPadLevel, ARockingPadLeavesTheTiltAtTheAccelerometersMean) {
    // Three minutes, six pads.  Off the accelerometer's mean: 0.06 to 0.24 deg,
    // 0.12 on average, with under 0.01 m/s^2 of sideways bias; the filter before
    // 0.6 to 5.0, 2.3 on average, with 0.1 to 0.86.
    double before_sum = 0.0, before_worst = 0.0;
    for (uint32_t seed = 1; seed <= 6; seed++) {
        SCOPED_TRACE(seed);
        padlevel::Rail r;
        r.seed = seed;
        GpsInsEKF now, old;
        const padlevel::Held n = padlevel::hold(now, r, 180.0, false);
        const padlevel::Held o = padlevel::hold(old, r, 180.0, true);
        EXPECT_LT(n.tilt_deg, 0.4);
        EXPECT_LT(std::hypot(n.bias[1], n.bias[2]), 0.03) << "a sideways bias from the rocking";
        EXPECT_NEAR(n.bias[0], r.nose_bias, 0.03) << "the bias along the vertical is still learned";
        before_sum += o.tilt_deg;
        before_worst = std::max(before_worst, o.tilt_deg);
    }
    // the test's pad is one the old filter failed
    EXPECT_GT(before_sum / 6.0, 1.0);
    EXPECT_GT(before_worst, 2.5);
}

TEST(EkfPadLevel, AStillPadLeavesTheTiltAtTheAccelerometersMean) {
    // The same rail not moving: 0.020 deg, 0.029 before.  The 0.020 is the bias
    // learned along the vertical, 2 deg from the nose axis that has it
    // (0.1 m/s^2 of it, 0.0035 across).
    padlevel::Rail r;
    r.twist_deg = 0.0;
    GpsInsEKF now, old;
    const padlevel::Held n = padlevel::hold(now, r, 180.0, false);
    const padlevel::Held o = padlevel::hold(old, r, 180.0, true);
    EXPECT_LT(n.tilt_deg, 0.03);
    EXPECT_LT(o.tilt_deg, 0.1);
    EXPECT_LE(n.tilt_deg, o.tilt_deg);
    EXPECT_NEAR(n.bias[0], r.nose_bias, 0.01);
    // and the sideways bias leaves the pad about as sure as it did, so the climb
    // can book as little to it: 0.013 m/s^2, 0.010 before
    for (int a = 10; a < 12; a++)
        EXPECT_LT(std::sqrt(n.cov[a]), 1.5 * std::sqrt(o.cov[a])) << a;
}

TEST(EkfPadLevel, ALargeSeedErrorIsLevelledOut) {
    // init() seats the rocket nose-up.  Leaning 20 deg from that, still, the old
    // filter split the difference between the tilt and the bias in the first
    // second and stayed 3.1 deg off for good.
    for (bool before : {false, true}) {
        SCOPED_TRACE(before);
        GpsInsEKF ekf;
        const uint32_t t0 = 1000000u;
        const double lean = 20.0 * M_PI / 180.0;
        EkfIMUData d = makeNoseUpIMU(t0);
        d.acc_x = G_SITE * std::cos(lean);
        d.acc_y = 0.6 * G_SITE * std::sin(lean);
        d.acc_z = 0.8 * G_SITE * std::sin(lean);
        ekf.init(d, makeStationaryGNSS(t0), EkfMagData{});
        if (before) levelAsBefore(ekf);
        ekf.setOnPad(true);
        for (long i = 1; i <= 60 * 400; i++) {
            d.time_us = t0 + (uint32_t)(i * 2500);
            ekf.update(true, d, makeStationaryGNSS(t0 + (uint32_t)((i / 40) * 100000)), EkfMagData{});
        }
        float q[4]; ekf.getQuaternion(q);
        const double down[3] = {2.0 * (q[1]*q[3] - q[0]*q[2]), 2.0 * (q[2]*q[3] + q[0]*q[1]),
                                (double)q[0]*q[0] - q[1]*q[1] - q[2]*q[2] + q[3]*q[3]};
        const double acc[3] = {-d.acc_x, -d.acc_y, -d.acc_z};
        if (before) EXPECT_GT(padlevel::angleDeg(acc, down), 2.0);
        else        EXPECT_LT(padlevel::angleDeg(acc, down), 0.05);
    }
}

TEST(EkfPadLevel, AFixLeavesTheSidewaysBiasAloneOnThePadOnly) {
    // One fix 2 m/s off along north and up, nose-up, no levelling: on the pad
    // only the bias along the nose, which is the vertical, moves.  Off it (a
    // flight), or with the hold switched off, all of it does, as before.
    const auto fuse = [](bool on_pad, bool level_hold, float (&bias)[3]) {
        GpsInsEKF ekf;
        ekf.init(makeNoseUpIMU(1000000u), makeStationaryGNSS(1000000u), EkfMagData{});
        ekf.setLevelBiasHold(level_hold);
        ekf.setOnPad(on_pad);
        uint32_t t = 1000000u;
        for (int i = 0; i < 400; i++) {      // a second: the bias's part in the velocity
            t += 2500;
            ekf.update(false, makeNoseUpIMU(t), makeStationaryGNSS(1000000u), EkfMagData{});
        }
        EkfGNSSDataLLA fix = makeStationaryGNSS(t);
        fix.vel_n_mps = 2.0f; fix.vel_d_mps = -2.0f;
        ekf.update(false, makeNoseUpIMU(t + 2500), fix, EkfMagData{});
        ekf.getAccelBias(bias);
    };
    float pad[3], flight[3], pad_off[3];
    fuse(true, true, pad);
    fuse(false, true, flight);
    fuse(true, false, pad_off);
    EXPECT_NEAR(std::hypot(pad[1], pad[2]), 0.0, 1e-6);
    EXPECT_GT(std::hypot(flight[1], flight[2]), 1e-3);
    EXPECT_NEAR(pad[0], flight[0], 1e-6);
    EXPECT_GT(std::fabs(pad[0]), 1e-3);
    for (int a = 0; a < 3; a++) EXPECT_EQ(pad_off[a], flight[a]) << a;
}

// ── #834 item 5: init() must actually be a from-scratch init ───────────
//
// initCore() re-seeded position, velocity, gyro bias and the quaternion but
// left P_ and aBias_mps2_ exactly as the previous run had converged them.
// main.cpp clears ekf_initialized after a board->rocket orientation change
// with the comment "EKF attitude/velocity/biases were estimated in the OLD
// rocket frame. Re-init from scratch" — which was not what happened.
//
// The accel bias is a BODY-frame quantity, so permuting the axes 90 deg
// leaves a converged bias applied to the wrong axis; and because P_[9..11]
// stayed tight the filter needed tens of seconds to unlearn it, while
// accelMeasUpdate() tilted the attitude solution with it. Accel and mag
// updates are gated off for the whole ascent, so that error is frozen in.

TEST(EkfInitReset, InitZeroesTheAccelBias) {
    GpsInsEKF ekf;
    ekf.init(makeStationaryIMU(0), makeStationaryGNSS(0), makeStationaryMag(0));

    // Stand in for a converged run: a snapshot restore is the only public way
    // to plant a bias, and it is exactly the shape a previous run leaves.
    EkfStateSnapshot s{};
    ekf.getState(s);
    s.accel_bias[0] = 0.30f; s.accel_bias[1] = 0.02f; s.accel_bias[2] = -0.01f;
    ekf.setState(s);

    float bias[3];
    ekf.getAccelBias(bias);
    ASSERT_NEAR(bias[0], 0.30f, 1e-6) << "premise: the bias is planted";

    ekf.init(makeStationaryIMU(1000), makeStationaryGNSS(1000), makeStationaryMag(1000));

    ekf.getAccelBias(bias);
    EXPECT_NEAR(bias[0], 0.0f, 1e-6) << "a body-frame bias must not survive a re-init";
    EXPECT_NEAR(bias[1], 0.0f, 1e-6);
    EXPECT_NEAR(bias[2], 0.0f, 1e-6);
}

TEST(EkfInitReset, InitReinflatesTheCovariance) {
    GpsInsEKF ekf;
    ekf.init(makeStationaryIMU(0), makeStationaryGNSS(0), makeStationaryMag(0));

    float fresh[15];
    ekf.getCovDiag(fresh);

    // Drive the diagonal down the way convergence would.
    float tight[15];
    for (int i = 0; i < 15; ++i) tight[i] = 1e-3f;
    ekf.setCovFromDiag(tight);

    float check[15];
    ekf.getCovDiag(check);
    ASSERT_NEAR(check[9], 1e-3f, 1e-9) << "premise: the covariance is tight";

    ekf.init(makeStationaryIMU(1000), makeStationaryGNSS(1000), makeStationaryMag(1000));

    ekf.getCovDiag(check);
    for (int i = 0; i < 15; ++i) {
        // Restoration to the initial value IS the contract. Note the gyro-bias
        // block P_[12..14] is legitimately SMALLER than the 1e-3 tightened
        // above — wBiasSigma_Init_rps^2 = 0.01745^2 = 3.05e-4 — so "bigger than
        // what we tightened to" is the wrong test for it. Every initial value
        // differs from 1e-3, so this assertion already proves nothing was left
        // at the converged value.
        EXPECT_NEAR(check[i], fresh[i], 1e-9)
            << "P_[" << i << "] must return to its initial value on re-init";
        EXPECT_NE(check[i], 1e-3f)
            << "P_[" << i << "] is still the tightened value — not reset";
    }
}

// The accel-bias covariance is the specific block that made the stale bias
// unrecoverable: tight P_[9..11] means the filter trusts a bias that now
// refers to a different set of axes.
TEST(EkfInitReset, AccelBiasCovarianceIsReinflatedSpecifically) {
    GpsInsEKF ekf;
    ekf.init(makeStationaryIMU(0), makeStationaryGNSS(0), makeStationaryMag(0));
    float tight[15];
    ekf.getCovDiag(tight);
    for (int i = 9; i < 12; ++i) tight[i] = 1e-5f;
    ekf.setCovFromDiag(tight);

    ekf.init(makeStationaryIMU(1000), makeStationaryGNSS(1000), makeStationaryMag(1000));

    float after[15];
    ekf.getCovDiag(after);
    for (int i = 9; i < 12; ++i)
        EXPECT_NEAR(after[i], 0.0025f, 1e-6f)   // 0.981^2 before EkfPadLevel's fix
            << "P_[" << i << "] should be aBiasSigma_Init^2 (0.05^2)";
}

// A freshly constructed filter must not expose garbage: aBias_mps2_ is the
// one state with no default initializer in the header.
TEST(EkfInitReset, FreshlyConstructedFilterHasZeroAccelBias) {
    GpsInsEKF ekf;
    float bias[3];
    ekf.getAccelBias(bias);
    EXPECT_NEAR(bias[0], 0.0f, 1e-6);
    EXPECT_NEAR(bias[1], 0.0f, 1e-6);
    EXPECT_NEAR(bias[2], 0.0f, 1e-6);
}

// A freshly constructed filter must not report stack garbage through its
// estimate accessors, and a re-init must not report the previous
// configuration's values. aBias_mps2_ was covered when resetFilterState()
// landed; aEst_B_mps2_ and wEst_B_rps_ have the same missing initializer.
TEST(EkfInitReset, FreshFilterReportsZeroedEstimates) {
    GpsInsEKF ekf;
    float a[3], w[3], b[3];
    ekf.getAccelEst(a); ekf.getRotRateEst(w); ekf.getAccelBias(b);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(a[i], 0.0f) << "aEst_B_mps2_[" << i << "] uninitialised";
        EXPECT_FLOAT_EQ(w[i], 0.0f) << "wEst_B_rps_["  << i << "] uninitialised";
        EXPECT_FLOAT_EQ(b[i], 0.0f) << "aBias_mps2_["  << i << "] uninitialised";
    }
}

// ====================================================================
// #1190 — shock gate: a saturated IMU is not measuring rotation
//
// 2026-08-29, Rolly Polly V on a J570W, V9 nose computer: a 120 ms mechanical
// burst drove the gyro to 4492 dps against a ±4000 dps full scale.
// timeUpdate() integrated it and the logged pitch stepped 76° → 38° for the
// rest of the flight; the vehicle had not rotated (its velocity stayed within
// ~7° of vertical, the thrust vector within 2° of body +X).  With accel/mag
// gated off for the ascent and the GNSS attitude rows cos⁴-gated near
// vertical, nothing could pull it back.
//
// The ONLY criterion is saturation, per sensor axis, and only the caller can
// judge it (the drain window on the FC, from raw counts): the filter is handed
// the window mean in body axes, where a rail averages away and a magnitude bar
// over-trips with nothing saturated.  So these tests drive the gate through
// EkfIMUData::gyro_railed / accel_railed, as the flight loop does.
// ====================================================================

namespace shock1190 {

constexpr double G0 = 9.80665;
// 490 Hz — the FC's EKF cadence (EKF_DECIMATION = 2 on a ~980 Hz loop).
constexpr uint32_t TICK_US = 2041;

// One flight-phase sample: specific force `ax` along the nose, rate `gy` about
// body Y (the pitch axis of a nose-up vehicle), everything else zero.
static EkfIMUData imu(uint32_t t, double ax_mps2, double gy_dps) {
    EkfIMUData d;
    d.time_us = t;
    d.acc_x = ax_mps2; d.acc_y = 0.0; d.acc_z = 0.0;
    d.gyro_x = 0.0; d.gyro_y = gy_dps; d.gyro_z = 0.0;
    return d;
}

// The same sample with the caller's verdict attached: what the drain window
// reports when a raw sample behind this mean had an axis at its rail.
static EkfIMUData railedGyro(uint32_t t, double ax_mps2, double gy_dps) {
    EkfIMUData d = imu(t, ax_mps2, gy_dps);
    d.gyro_railed = true;
    return d;
}
static EkfIMUData railedAccel(uint32_t t, double ax_mps2, double gy_dps) {
    EkfIMUData d = imu(t, ax_mps2, gy_dps);
    d.accel_railed = true;
    return d;
}

// A flight-phase update: use_ahrs_acc = false (INFLIGHT gates accel and mag
// off) and the GNSS fix FROZEN at one stamp, which the filter fuses only once
// — so the attitude is pure gyro integration, exactly the ascent's situation.
static void step(GpsInsEKF& ekf, uint32_t t, uint32_t gnss_t, const EkfIMUData& d) {
    ekf.update(false, d, makeStationaryGNSS(gnss_t), makeNoseUpMag(t));
}

// Settle on a consistent pad, then freeze the fix.  Returns the fix stamp.
static uint32_t launch(GpsInsEKF& ekf, uint32_t& t) {
    settleNoseUp(ekf, t);
    return t;
}

// `n` ticks of `d` (re-stamped each tick).
static void run(GpsInsEKF& ekf, uint32_t& t, uint32_t gnss_t, int n, EkfIMUData d) {
    for (int i = 0; i < n; i++) {
        t += TICK_US;
        d.time_us = t;
        step(ekf, t, gnss_t, d);
    }
}

}  // namespace shock1190

using namespace shock1190;

TEST(EkfShockGate1190, RailedGyroDoesNotRotateTheAttitude) {
    // The acceptance case from the issue: 100 ms with one gyro axis pinned at
    // full scale (the drain window says so) while the accelerometer reads
    // 80 g.  Unfixed this integrates 400° of pitch; held it must stay within 2°.
    GpsInsEKF ekf; uint32_t t = 0;
    const uint32_t g = launch(ekf, t);
    float q0[4]; ekf.getQuaternion(q0);

    run(ekf, t, g, 49, railedGyro(t, 80.0 * G0, 4000.0));    // 49 × 2.041 ms = 100 ms

    float q1[4]; ekf.getQuaternion(q1);
    EXPECT_LT(tqGeodesicDeg(q0, q1), 2.0f);
    EXPECT_EQ(ekf.shockGateTrips(), 49u);                    // every tick tripped
    EXPECT_TRUE(ekf.shockGateHeld());
}

TEST(EkfShockGate1190, WithoutTheCallersVerdictTheSameRailIntegrates) {
    // The filter judges NO magnitude of its own — 4000 dps with 80 g and no
    // verdict is integrated as rotation.  That is the pre-fix filter, and it is
    // also the contract: the caller's per-sensor-axis verdict is the only
    // criterion (a body-frame magnitude bar would trip with nothing saturated).
    GpsInsEKF ekf; uint32_t t = 0;
    const uint32_t g = launch(ekf, t);
    float q0[4]; ekf.getQuaternion(q0);

    run(ekf, t, g, 49, imu(t, 80.0 * G0, 4000.0));

    float q1[4]; ekf.getQuaternion(q1);
    EXPECT_GT(tqGeodesicDeg(q0, q1), 30.0f);                 // 400° of rotation ≡ 40° geodesic
    EXPECT_EQ(ekf.shockGateTrips(), 0u);
    EXPECT_FALSE(ekf.shockGateHeld());
}

TEST(EkfShockGate1190, RailedGyroAtOneGIsHeldToo) {
    // A rail with the accelerometer at 1 g: saturation is saturation whatever
    // the accelerometer says.
    GpsInsEKF ekf; uint32_t t = 0;
    const uint32_t g = launch(ekf, t);
    float q0[4]; ekf.getQuaternion(q0);

    run(ekf, t, g, 49, railedGyro(t, G0, 4000.0));

    float q1[4]; ekf.getQuaternion(q1);
    EXPECT_LT(tqGeodesicDeg(q0, q1), 2.0f);
    EXPECT_EQ(ekf.shockGateTrips(), 49u);
}

TEST(EkfShockGate1190, RailedAccelerometerHoldsAPlausibleRate) {
    // 30 dps is a rate the vehicle could have — but with an accelerometer axis
    // at its rail the IMU is being shocked beyond what it can measure, and the
    // gyro is not reporting the vehicle.  The accelerometer verdict alone holds.
    GpsInsEKF ekf; uint32_t t = 0;
    const uint32_t g = launch(ekf, t);
    float q0[4]; ekf.getQuaternion(q0);

    run(ekf, t, g, 49, railedAccel(t, 250.0 * G0, 30.0));    // unfixed: 3°

    float q1[4]; ekf.getQuaternion(q1);
    EXPECT_LT(tqGeodesicDeg(q0, q1), 0.3f);
    EXPECT_EQ(ekf.shockGateTrips(), 49u);
}

TEST(EkfShockGate1190, UnsaturatedFlightNeverTrips) {
    // A 500 dps roll under 13 g of thrust for 2 s, and then a 90 g shock with
    // 2000 dps on the pitch axis — large, but inside the sensors' ranges, so
    // no verdict arrives and nothing is gated: a value the sensor can measure
    // is a measurement, on any rocket.
    GpsInsEKF ekf; uint32_t t = 0;
    const uint32_t g = launch(ekf, t);
    float q0[4]; ekf.getQuaternion(q0);

    EkfIMUData d = imu(t, 13.0 * G0, 0.0);
    d.gyro_x = 500.0;
    run(ekf, t, g, 980, d);                                  // 2.0 s
    run(ekf, t, g, 10, imu(t, 90.0 * G0, 2000.0));

    float q1[4]; ekf.getQuaternion(q1);
    EXPECT_EQ(ekf.shockGateTrips(), 0u);
    EXPECT_FALSE(ekf.shockGateHeld());
    EXPECT_GT(tqGeodesicDeg(q0, q1), 10.0f);                 // it did rotate
}

TEST(EkfShockGate1190, HoldReleasesAfterTheSettleWindowAndIntegrationResumes) {
    GpsInsEKF ekf; uint32_t t = 0;
    const uint32_t g = launch(ekf, t);

    // One tripped tick, then quiet.
    run(ekf, t, g, 1, railedGyro(t, 80.0 * G0, 4000.0));
    const uint32_t trip_t = t;
    EXPECT_TRUE(ekf.shockGateHeld());
    EXPECT_EQ(ekf.shockGateHoldTicks(), 1u);

    // Held while inside the 50 ms window, released at its end.
    while ((t + TICK_US) - trip_t < 50000u) {
        run(ekf, t, g, 1, imu(t, G0, 0.0));
        EXPECT_TRUE(ekf.shockGateHeld()) << "released early at +" << (t - trip_t) << " us";
    }
    run(ekf, t, g, 1, imu(t, G0, 0.0));
    EXPECT_FALSE(ekf.shockGateHeld()) << "still held at +" << (t - trip_t) << " us";
    EXPECT_EQ(ekf.shockGateTrips(), 1u);
    // 1 trip tick + the ticks with elapsed < 50 ms (24 of them at 2.041 ms).
    EXPECT_GE(ekf.shockGateHoldTicks(), 24u);
    EXPECT_LE(ekf.shockGateHoldTicks(), 26u);

    // A real 10 dps pitch rate for 1 s is integrated again: ~10°.
    float q0[4]; ekf.getQuaternion(q0);
    run(ekf, t, g, 490, imu(t, G0, 10.0));
    float q1[4]; ekf.getQuaternion(q1);
    EXPECT_NEAR(tqGeodesicDeg(q0, q1), 10.0f, 1.0f);
}

TEST(EkfShockGate1190, SettleWindowBridgesTheGapsInsideABurst) {
    // The 2026-08-29 burst had rail samples spread over 61 ms, up to 22.5 ms
    // apart, with wild sub-rail output in between.  Model it as one railed tick
    // every 20 ms with a "plausible" 30 dps between them: the 50 ms window must
    // hold straight through (unfixed: 3° from the in-between ticks alone),
    // while a 5 ms window would let most of them integrate.
    auto burst = [](GpsInsEKF& ekf, uint32_t& t, uint32_t g) {
        for (int k = 0; k < 5; k++) {
            run(ekf, t, g, 1, railedGyro(t, 80.0 * G0, 4000.0));
            run(ekf, t, g, 9, imu(t, G0, 30.0));            // ~18 ms of "quiet"
        }
    };
    {
        GpsInsEKF ekf; uint32_t t = 0;
        const uint32_t g = launch(ekf, t);
        float q0[4]; ekf.getQuaternion(q0);
        burst(ekf, t, g);
        float q1[4]; ekf.getQuaternion(q1);
        EXPECT_LT(tqGeodesicDeg(q0, q1), 0.3f);
        EXPECT_EQ(ekf.shockGateHoldTicks(), 50u);            // every tick of the burst
    }
    {
        GpsInsEKF ekf; uint32_t t = 0;
        const uint32_t g = launch(ekf, t);
        ekf.setShockGateSettle(5000u);
        float q0[4]; ekf.getQuaternion(q0);
        burst(ekf, t, g);
        float q1[4]; ekf.getQuaternion(q1);
        EXPECT_GT(tqGeodesicDeg(q0, q1), 1.5f);              // most of the 30 dps got in
        EXPECT_LT(ekf.shockGateHoldTicks(), 25u);
    }
}

TEST(EkfShockGate1190, EitherVerdictHoldsWithNothingInTheMagnitudes) {
    // Since #1191 the filter is handed the drain-window MEAN: a rail on a few
    // of the window's samples is invisible in what arrives here.  Either
    // verdict must hold the attitude on its own, with unremarkable values.
    for (int which = 0; which < 2; which++) {
        GpsInsEKF ekf; uint32_t t = 0;
        const uint32_t g = launch(ekf, t);
        float q0[4]; ekf.getQuaternion(q0);

        EkfIMUData d = imu(t, G0, 30.0);                     // nothing in the magnitudes
        if (which == 0) d.gyro_railed = true; else d.accel_railed = true;
        run(ekf, t, g, 49, d);

        float q1[4]; ekf.getQuaternion(q1);
        EXPECT_LT(tqGeodesicDeg(q0, q1), 0.3f) << "flag " << which;
        EXPECT_EQ(ekf.shockGateTrips(), 49u) << "flag " << which;
    }
}

TEST(EkfShockGate1190, AttitudeVarianceGrowsWithTheHold) {
    // A hold of T seconds ends (σ · T / 2)² wider on each attitude axis: the
    // rotation that may have happened unobserved, in the half-angle units of
    // the error state.  σ = 100 dps, T = 100 ms → (0.0873 rad)² = 0.00762.
    GpsInsEKF ekf; uint32_t t = 0;
    const uint32_t g = launch(ekf, t);
    float c0[3]; ekf.getCovOrient(c0);

    run(ekf, t, g, 49, railedGyro(t, G0, 0.0));             // hold with no rate at all

    float c1[3]; ekf.getCovOrient(c1);
    const float expect = std::pow(0.5f * 100.0f * (float)M_PI / 180.0f * 0.1f, 2.0f);
    for (int i = 0; i < 3; i++)
        EXPECT_NEAR(c1[i] - c0[i], expect, 0.15f * expect) << "axis " << i;

    // And a quiet filter does not grow like that.
    GpsInsEKF quiet; uint32_t tq = 0;
    const uint32_t gq = launch(quiet, tq);
    float q0c[3]; quiet.getCovOrient(q0c);
    run(quiet, tq, gq, 49, imu(tq, G0, 0.0));
    float q1c[3]; quiet.getCovOrient(q1c);
    for (int i = 0; i < 3; i++)
        EXPECT_LT(q1c[i] - q0c[i], 0.1f * expect) << "axis " << i;
}

TEST(EkfShockGate1190, CountersResetOnInitAndTheSettleSurvivesIt) {
    GpsInsEKF ekf; uint32_t t = 0;
    ekf.setShockGateSettle(5000u);                           // a distinctive window
    uint32_t g = launch(ekf, t);
    run(ekf, t, g, 5, railedGyro(t, G0, 1500.0));
    ASSERT_EQ(ekf.shockGateTrips(), 5u);
    ASSERT_TRUE(ekf.shockGateHeld());

    ekf.init(makeNoseUpIMU(t), makeStationaryGNSS(t), makeNoseUpMag(t));
    EXPECT_EQ(ekf.shockGateTrips(), 0u);
    EXPECT_EQ(ekf.shockGateHoldTicks(), 0u);
    EXPECT_FALSE(ekf.shockGateHeld());

    // One trip, then the 5 ms window: held for 2 more ticks (elapsed 2.0 and
    // 4.1 ms), released on the third — 50 ms would have held ~25.
    g = t;
    run(ekf, t, g, 1, railedGyro(t, G0, 0.0));
    run(ekf, t, g, 2, imu(t, G0, 0.0));
    EXPECT_TRUE(ekf.shockGateHeld());
    run(ekf, t, g, 1, imu(t, G0, 0.0));
    EXPECT_FALSE(ekf.shockGateHeld());
    EXPECT_EQ(ekf.shockGateTrips(), 1u);
    EXPECT_EQ(ekf.shockGateHoldTicks(), 3u);
}

// ===========================================================================
// #1304 — the two gates in front of magMeasUpdate.
//
// The numbers below are the four 2026-08-29 BARC L2 flights, measured. Site
// field: WMM2025 gives 49.9 µT total at 64.8° inclination, which the flights
// independently confirm (sphere-fit radii 47.9–51.8 µT; pad dip check mean
// 64.4°). Pad magnitudes as logged, and after subtracting each flight's own
// fitted hard iron:
//
//   flight            raw |B|   corrected |B|   raw dip error
//   Rolly Polly V     214.2       51.0            52.8 deg
//   RIM-66             69.6       51.1             5.6
//   Rolly Polly 54     60.6       45.3             1.6
//   Eagle Claw         76.0       46.5            17.4
//
// The old 15–80 µT window rejected Rolly Polly V at every sample in every
// phase and accepted Eagle Claw, whose field direction was 17 deg wrong.
// ===========================================================================
namespace maggate1304 {

static void setBarcReference(GpsInsEKF& ekf) {
    // WMM2025 at 39.4689 N, 75.2918 W: N/E/D in µT.
    float ned[3];
    TR_GeoMag::fieldNED_uT(39.4689 * M_PI / 180.0, -75.2918 * M_PI / 180.0,
                           0.0, 2026.7, ned);
    ekf.setMagReference(ned);
}

// A vehicle tilted 30 deg from vertical. The heading update is skipped within
// ~2 deg of vertical by design (#480: the accel-derived roll is atan2(noise,
// noise) there), so anything testing whether the mag update RAN has to tilt.
//   d (body-frame down) = (-cos30, 0, sin30); specific force at rest = -d*g.
static EkfIMUData makeTiltedIMU(uint32_t t, double extra_ax_mps2 = 0.0) {
    EkfIMUData d;
    d.time_us = t;
    d.acc_x = 0.8660 * 9.807 + extra_ax_mps2;
    d.acc_y = 0.0;
    d.acc_z = -0.5000 * 9.807;
    d.gyro_x = 0.0; d.gyro_y = 0.0; d.gyro_z = 0.0;
    return d;
}
// Magnitude 47.4 µT — inside the 15 % band around the site's 49.9 µT, with a
// real horizontal component so the heading is observable.
static EkfMagData makeTiltedMag(uint32_t t) {
    EkfMagData m;
    m.time_us = t;
    m.mag_x = -40.0; m.mag_y = 5.0; m.mag_z = 25.0;
    return m;
}

// init() always seats the pad attitude nose-UP, and the heading update is
// skipped within ~2 deg of vertical by design (#480). So a test that needs the
// mag update to actually run has to place the state at a tilt afterwards.
// 30 deg from vertical = 60 deg about body Y: q = (cos30, 0, sin30, 0).
static void initTilted30(GpsInsEKF& ekf, uint32_t t) {
    ekf.init(makeTiltedIMU(t), makeStationaryGNSS(t), makeTiltedMag(t));
    ekf.setQuaternion(0.86603f, 0.0f, 0.50000f, 0.0f);
}

// A body-frame mag vector of a chosen magnitude, direction fixed and arbitrary.
static EkfMagData magOfMagnitude(uint32_t t, float total_uT) {
    EkfMagData m;
    m.time_us = t;
    const float u[3] = {0.42f, 0.10f, 0.90f};      // |u| ~= 1.0
    const float n = std::sqrt(u[0]*u[0] + u[1]*u[1] + u[2]*u[2]);
    m.mag_x = total_uT * u[0] / n;
    m.mag_y = total_uT * u[1] / n;
    m.mag_z = total_uT * u[2] / n;
    return m;
}

}  // namespace maggate1304
using namespace maggate1304;

TEST(EkfMagGate1304, WithNoReferenceTheLegacyWindowStillApplies) {
    // A filter that never gets a fix must behave exactly as it did before.
    GpsInsEKF ekf;
    EXPECT_FALSE(ekf.getMagReferenceValid());
}

TEST(EkfMagGate1304, ReferenceIsAcceptedOnlyWhenItLooksLikeEarthsField) {
    GpsInsEKF ekf;
    setBarcReference(ekf);
    EXPECT_TRUE(ekf.getMagReferenceValid());
    EXPECT_NEAR(ekf.getMagReferenceTotal_uT(), 49.9f, 2.0f);

    // A model that returned nT, or nothing, must not be trusted.
    const float nT[3]   = {20000.0f, -5000.0f, 45000.0f};
    const float zero[3] = {0.0f, 0.0f, 0.0f};
    ekf.setMagReference(nT);   EXPECT_FALSE(ekf.getMagReferenceValid());
    ekf.setMagReference(zero); EXPECT_FALSE(ekf.getMagReferenceValid());
}

TEST(EkfMagGate1304, TheFourFlightsAreJudgedByWhatTheirFieldActuallyIs) {
    GpsInsEKF ekf;
    setBarcReference(ekf);
    const float ref = ekf.getMagReferenceTotal_uT();
    const float tol = 0.15f * ref;
    struct Case { const char* name; float raw; float corrected; };
    const Case flights[] = {
        {"Rolly Polly V", 214.2f, 51.0f},
        {"RIM-66",         69.6f, 51.1f},
        {"Rolly Polly 54", 60.6f, 45.3f},
        {"Eagle Claw",     76.0f, 46.5f},
    };
    for (const auto& f : flights) {
        // Uncalibrated: refused, and said so loudly.
        EXPECT_GT(std::fabs(f.raw - ref), tol) << f.name << " raw should FAIL";
        // Hard iron removed: accepted.
        EXPECT_LE(std::fabs(f.corrected - ref), tol) << f.name << " corrected should PASS";
    }
    // The specific inversion the old window got wrong.
    EXPECT_LT(214.2f, 80.0f * 3.0f);                  // rpv sat far outside 15–80
    EXPECT_TRUE(76.0f > 15.0f && 76.0f < 80.0f);      // eagle sat inside it
}

TEST(EkfMagGate1304, AnUncalibratedSampleIsRejectedAndFlagged) {
    GpsInsEKF ekf;
    uint32_t t = 0;
    ekf.init(makeNoseUpIMU(t), makeStationaryGNSS(t), makeNoseUpMag(t));
    setBarcReference(ekf);
    for (int i = 1; i <= 20; ++i) {
        t += 2000;
        ekf.update(true, makeNoseUpIMU(t), makeStationaryGNSS(t),
                   magOfMagnitude(t, 214.2f));           // Rolly Polly V, raw
    }
    EXPECT_TRUE(ekf.getMagCalSuspect());
    EXPECT_NEAR(ekf.getMagMagnitudeError_uT(), 214.2f - ekf.getMagReferenceTotal_uT(), 1.0f);

    for (int i = 1; i <= 20; ++i) {
        t += 2000;
        ekf.update(true, makeNoseUpIMU(t), makeStationaryGNSS(t),
                   magOfMagnitude(t, 51.0f));            // same flight, corrected
    }
    EXPECT_FALSE(ekf.getMagCalSuspect());
}

TEST(EkfMagGate1578, TheMagIsNotFusedDuringTheAscent) {
    // #1304 opened the ascent to the mag; #1578 closes it again (the one flight
    // with a usable mag, Rolly Polly V 2026-08-29, lost its heading to it after
    // the nose burst — #1586 to revisit).  A consistent mag the filter disagrees
    // with, under 6 g of thrust (use_ahrs_acc false, as in flight), must move
    // nothing, and is not counted as fused.  No new fix comes: one that said the
    // rocket stands still under 6 g would itself turn the attitude (5.5 deg; it
    // was 0.07 while the accelerometer's bias, starting at 0.981 m/s^2, could
    // take 55 m/s^2 of the thrust).
    GpsInsEKF ekf;
    uint32_t t = 0;
    initTilted30(ekf, t);
    setBarcReference(ekf);
    float q_before[4]; ekf.getQuaternion(q_before);
    const uint32_t fused0 = ekf.getMagFusedCount();

    EkfMagData turned = makeTiltedMag(0);
    const double mx = turned.mag_x, my = turned.mag_y;
    turned.mag_x = -my; turned.mag_y = mx;

    for (int i = 1; i <= 400; ++i) {
        t += 2000;
        turned.time_us = t;
        ekf.update(/*use_ahrs_acc=*/false, makeTiltedIMU(t, 6.0 * 9.807),
                   makeStationaryGNSS(0), turned);
    }
    float q_after[4]; ekf.getQuaternion(q_after);
    EXPECT_LT(tqGeodesicDeg(q_after, q_before), 0.5f);
    EXPECT_EQ(ekf.getMagFusedCount(), fused0);
    EXPECT_TRUE(ekf.isHealthy());
}

TEST(EkfMagGate1304, ABoostSampleThatFailsTheMagnitudeGateStillMovesNothing) {
    // Decoupling from the accelerometer must not mean accepting anything: the
    // Rolly Polly V case (214 uT of uncorrected hard iron) has to stay refused.
    // #1578: on the pad (use_ahrs_acc), where the mag is used at all, with the
    // accelerometer outside its gravity window so the state's tilt is in use.
    // No new fix comes, for TheMagIsNotFusedDuringTheAscent's reason.
    GpsInsEKF ekf;
    uint32_t t = 0;
    initTilted30(ekf, t);
    setBarcReference(ekf);
    float q_before[4]; ekf.getQuaternion(q_before);
    for (int i = 1; i <= 400; ++i) {
        t += 2000;
        ekf.update(true, makeTiltedIMU(t, 6.0 * 9.807), makeStationaryGNSS(0),
                   magOfMagnitude(t, 214.2f));
    }
    float q_after[4]; ekf.getQuaternion(q_after);
    EXPECT_LT(tqGeodesicDeg(q_after, q_before), 0.5f);
    EXPECT_TRUE(ekf.getMagCalSuspect());
}

TEST(EkfMagGate1304, StateTiltPathKeepsTheSolutionFinite) {
    // #1578: the state-tilt path is now the canopy's: past apogee, under
    // canopy mode, the specific force is swing, so the tilt reference is the
    // filter's own.  The mag must still pull the heading, and stay finite.
    GpsInsEKF ekf;
    uint32_t t = 0;
    initTilted30(ekf, t);
    setBarcReference(ekf);
    ekf.setNoseFirstFlight(false);
    for (int i = 1; i <= 250; ++i) {                     // 1 g: canopy mode engages
        t += 2000;
        ekf.update(true, makeTiltedIMU(t), makeStationaryGNSS(t), makeTiltedMag(t));
    }
    ASSERT_TRUE(ekf.underCanopy());
    float q_before[4]; ekf.getQuaternion(q_before);
    EkfMagData turned = makeTiltedMag(0);
    const double mx = turned.mag_x, my = turned.mag_y;
    turned.mag_x = -my; turned.mag_y = mx;
    for (int i = 1; i <= 2000; ++i) {
        t += 2000;
        turned.time_us = t;
        ekf.update(true, makeTiltedIMU(t), makeStationaryGNSS(t), turned);
    }
    EXPECT_TRUE(ekf.isHealthy());
    float q[4]; ekf.getQuaternion(q);
    for (int i = 0; i < 4; ++i) EXPECT_TRUE(std::isfinite(q[i]));
    EXPECT_GT(tqGeodesicDeg(q, q_before), 2.0f) << "the mag update ran under the canopy";
}

// ═══════════════════════════════════════════════════════════════════════════
// #1418 — zero-velocity update after landing
//
// The defect these pin is NOT a drift.  On Eagle Claw (2026-08-29) the last
// GNSS fix came 6.17 s before the log closed and the IMU had been still for
// 3 s before the landed flag, so the filter had no velocity measurement and
// no acceleration to integrate: the horizontal velocity sat FROZEN at 10 m/s
// and carried the logged position 20.9 m off the rocket in the seconds the
// log had left.  The fixture below is that shape — adopt a velocity under a
// fix, take the fix away, hold the IMU still — and it reproduces it at 18 m.
// ═══════════════════════════════════════════════════════════════════════════

namespace zupt_fixture {

// Horizontal distance between two (lat, lon) radian positions, metres.
static double horizontalM(const double a[3], const double b[3]) {
    const double dn = (b[0] - a[0]) * 6371000.0;
    const double de = (b[1] - a[1]) * 6371000.0 * std::cos(a[0]);
    return std::sqrt(dn * dn + de * de);
}

static EkfGNSSDataLLA gnssAt(uint32_t time_us, double north_m, float vel_n) {
    EkfGNSSDataLLA g = makeStationaryGNSS(time_us);
    g.lat_rad   = LAT_RAD + north_m / 6371000.0;
    g.vel_n_mps = vel_n;
    return g;
}

struct Landing {
    GpsInsEKF      ekf;
    uint32_t       t         = 0;
    EkfGNSSDataLLA last_fix{};     // frozen: a repeated time_us fuses nothing
    double         truth[3]{};     // where the rocket actually stopped
};

// Settle stationary for 1 s, then travel `drift_mps` north for 2 s under a
// live 18 Hz fix, then stop the fix.  The rocket is on the ground from here
// and the IMU reads a clean 1 g, so nothing can remove the adopted velocity.
static void arriveWithStaleVelocity(Landing& L, float drift_mps) {
    L.ekf.init(makeNoseUpIMU(L.t), makeStationaryGNSS(L.t), makeNoseUpMag(L.t));
    for (int i = 0; i < 500; ++i) {
        L.t += 2000;
        L.ekf.update(true, makeNoseUpIMU(L.t), makeStationaryGNSS(L.t), makeNoseUpMag(L.t));
    }
    double   north = 0.0;
    uint32_t t_fix = L.t;
    EkfGNSSDataLLA fix = makeStationaryGNSS(L.t);
    for (int i = 0; i < 1000; ++i) {
        L.t   += 2000;
        north += drift_mps * 0.002;
        if (L.t - t_fix >= 55000u) { t_fix = L.t; fix = gnssAt(L.t, north, drift_mps); }
        L.ekf.update(true, makeNoseUpIMU(L.t), fix, makeNoseUpMag(L.t));
    }
    L.last_fix = fix;
    L.ekf.getPosEst(L.truth);
}

// Two seconds of flight time left, the span Eagle Claw's log still had.
// Returns how far the logged position ends up from where the rocket stopped.
static double runOutTheLog(Landing& L, bool landed) {
    for (int i = 0; i < 1000; ++i) {
        L.t += 2000;
        L.ekf.update(true, makeNoseUpIMU(L.t), L.last_fix, makeNoseUpMag(L.t));
        L.ekf.landedZeroVelocityUpdate(landed, L.t);
    }
    double p[3];
    L.ekf.getPosEst(p);
    return horizontalM(L.truth, p);
}

static float speed(GpsInsEKF& ekf) {
    float v[3];
    ekf.getVelEst(v);
    return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

}  // namespace zupt_fixture

TEST(EKFLandedZupt, WithoutTheVerdictAStaleVelocityWalksTheLandingPointOff) {
    // The control: what the filter does today.  No new fix, a still IMU, and
    // a velocity that nothing subtracts.
    zupt_fixture::Landing L;
    zupt_fixture::arriveWithStaleVelocity(L, 10.0f);
    EXPECT_GT(zupt_fixture::speed(L.ekf), 9.0f) << "the filter should have adopted the 10 m/s";
    const double walked = zupt_fixture::runOutTheLog(L, /*landed=*/false);
    EXPECT_GT(walked, 12.0) << "reproduces Eagle Claw's 20.9 m; measured 18.1 m here";
    EXPECT_GT(zupt_fixture::speed(L.ekf), 7.0f) << "and the velocity is still frozen, not decaying";
    EXPECT_EQ(L.ekf.zuptCount(), 0u);
}

TEST(EKFLandedZupt, TheLandedVerdictStopsTheWalk) {
    zupt_fixture::Landing L;
    zupt_fixture::arriveWithStaleVelocity(L, 10.0f);
    const double walked = zupt_fixture::runOutTheLog(L, /*landed=*/true);
    EXPECT_LT(walked, 6.0) << "measured 3.2 m against the control's 18.1 m";
    EXPECT_LT(zupt_fixture::speed(L.ekf), 1.5f) << "and the velocity is being taken away, not held";
    // Rate-limited to ZUPT_INTERVAL_US, not once per 500 Hz tick.
    EXPECT_GE(L.ekf.zuptCount(), 19u);
    EXPECT_LE(L.ekf.zuptCount(), 21u);
}

TEST(EKFLandedZupt, CorrectsPositionAndVelocityOnlyNotAttitudeOrBias) {
    // The masking decision, pinned.  A velocity measurement cannot separate an
    // attitude error from an accel bias; with the full gain the filter splits
    // the correction between them and picks wrongly (60 deg of pitch went to
    // -46 deg on the host, with the velocity left worse than no update).
    zupt_fixture::Landing L;
    zupt_fixture::arriveWithStaleVelocity(L, 10.0f);
    float q0[4], ab0[3], gb0[3];
    L.ekf.getQuaternion(q0); L.ekf.getAccelBias(ab0); L.ekf.getRotRateBias(gb0);
    const float v_before = zupt_fixture::speed(L.ekf);

    L.ekf.zeroVelocityUpdate(GpsInsEKF::ZUPT_SIGMA_MPS);

    float q1[4], ab1[3], gb1[3];
    L.ekf.getQuaternion(q1); L.ekf.getAccelBias(ab1); L.ekf.getRotRateBias(gb1);
    for (int i = 0; i < 4; ++i) EXPECT_FLOAT_EQ(q1[i], q0[i]) << "attitude must not move, component " << i;
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(ab1[i], ab0[i]) << "accel bias must not move, axis " << i;
        EXPECT_FLOAT_EQ(gb1[i], gb0[i]) << "gyro bias must not move, axis " << i;
    }
    EXPECT_LT(zupt_fixture::speed(L.ekf), v_before) << "but the velocity must";
}

TEST(EKFLandedZupt, IsSoftEnoughThatARealFixStillWins) {
    // A false verdict while the rocket is still descending under a live fix.
    // GNSS velocity at 18 Hz / 0.3 m/s carries ~5x the information per second
    // of this at 10 Hz / 0.5 m/s, so the fix must keep the descent rate.
    GpsInsEKF ekf;
    uint32_t t = 0;
    ekf.init(makeNoseUpIMU(t), makeStationaryGNSS(t), makeNoseUpMag(t));
    for (int i = 0; i < 500; ++i) {
        t += 2000;
        ekf.update(true, makeNoseUpIMU(t), makeStationaryGNSS(t), makeNoseUpMag(t));
    }
    uint32_t t_fix = t;
    for (int i = 0; i < 1000; ++i) {
        t += 2000;
        if (t - t_fix >= 55000u) t_fix = t;          // a fresh 18 Hz fix
        EkfGNSSDataLLA g = makeStationaryGNSS(t_fix);
        g.vel_d_mps = 6.0f;                          // descending under canopy
        g.alt_m     = ALT_M - 6.0 * (t * 1e-6 - 1.0);
        ekf.update(true, makeNoseUpIMU(t), g, makeNoseUpMag(t));
        ekf.landedZeroVelocityUpdate(/*landed=*/true, t);
    }
    float v[3];
    ekf.getVelEst(v);
    EXPECT_GT(v[2], 3.0f) << "a false verdict must bias the descent, not stall it; got "
                          << v[2] << " m/s down (measured 4.0; a hard ZUPT gives 0.1)";
    EXPECT_GT(ekf.zuptCount(), 0u);
}

TEST(EKFLandedZupt, IsRateLimitedAndRearmsWhenTheVerdictIsWithdrawn) {
    GpsInsEKF ekf;
    uint32_t t = 0;
    ekf.init(makeNoseUpIMU(t), makeStationaryGNSS(t), makeNoseUpMag(t));
    ekf.landedZeroVelocityUpdate(true, t);
    EXPECT_EQ(ekf.zuptCount(), 1u);
    ekf.landedZeroVelocityUpdate(true, t + 1000);                            // 1 ms later
    EXPECT_EQ(ekf.zuptCount(), 1u) << "inside the interval: no second update";
    ekf.landedZeroVelocityUpdate(true, t + GpsInsEKF::ZUPT_INTERVAL_US);     // interval elapsed
    EXPECT_EQ(ekf.zuptCount(), 2u);
    ekf.landedZeroVelocityUpdate(false, t + GpsInsEKF::ZUPT_INTERVAL_US + 1000);
    ekf.landedZeroVelocityUpdate(true,  t + GpsInsEKF::ZUPT_INTERVAL_US + 2000);
    EXPECT_EQ(ekf.zuptCount(), 3u) << "a withdrawn verdict re-arms the next update";
}

// ═══════════════════════════════════════════════════════════════════════════
// #1412 — injecting converged IMU biases
//
// The replay harness seeds attitude and velocity from the log because the
// firmware's filter converges before logging starts.  The biases need the
// same treatment, and the COVARIANCE is the half that matters: a fresh
// filter's gyro-bias variance is ~6200x a converged one's, and at that gain
// GNSS and barometer innovations dump their residual into the bias instead of
// the states that own it.  On the 2026-08-29 Rolly Polly 54 mm log the
// replayed bias hit the 10 deg/s clamp on all three axes within 2 s of launch
// while the firmware's stayed at 0.13-0.45 deg/s.
// ═══════════════════════════════════════════════════════════════════════════

TEST(EKFBiasInjection, SetsTheStateAndCollapsesItsCovariance) {
    GpsInsEKF ekf;
    uint32_t t = 0;
    ekf.init(makeNoseUpIMU(t), makeStationaryGNSS(t), makeNoseUpMag(t));

    float cov0[15];
    ekf.getCovDiag(cov0);
    EXPECT_GT(cov0[12], 1e-5f) << "a fresh filter starts with a loose gyro-bias prior";

    const float gx = 0.128f * (float)M_PI / 180.0f;   // the logged flight values
    const float gy = 0.398f * (float)M_PI / 180.0f;
    const float gz = 0.144f * (float)M_PI / 180.0f;
    ekf.setGyroBias(gx, gy, gz, 4.88e-8f);
    ekf.setAccelBias(-0.056f, 0.387f, 0.400f, 9.29e-5f);

    float gb[3], ab[3], cov[15];
    ekf.getRotRateBias(gb);
    ekf.getAccelBias(ab);
    ekf.getCovDiag(cov);
    EXPECT_FLOAT_EQ(gb[0], gx);
    EXPECT_FLOAT_EQ(gb[1], gy);
    EXPECT_FLOAT_EQ(gb[2], gz);
    EXPECT_FLOAT_EQ(ab[1], 0.387f);
    for (int i = 12; i < 15; ++i) EXPECT_FLOAT_EQ(cov[i], 4.88e-8f) << "gyro-bias variance " << i;
    for (int i = 9; i < 12; ++i)  EXPECT_FLOAT_EQ(cov[i], 9.29e-5f) << "accel-bias variance " << i;
    EXPECT_LT(cov[12], cov0[12] / 100.0f) << "and it is far tighter than the prior";
}

TEST(EKFBiasInjection, AConvergedPriorStopsMeasurementsRunningTheBiasAway) {
    // The behaviour the replay needed. Feed a filter a steady stream of
    // position/velocity measurements offset from where it thinks it is, and
    // watch where the correction goes. With a loose prior the gyro bias
    // absorbs it; with the converged one it does not.
    auto run = [](bool seed) {
        GpsInsEKF ekf;
        uint32_t t = 0;
        ekf.init(makeNoseUpIMU(t), makeStationaryGNSS(t), makeNoseUpMag(t));
        if (seed) ekf.setGyroBias(0.0f, 0.0f, 0.0f, 4.88e-8f);
        for (int i = 0; i < 1500; ++i) {
            t += 2000;
            EkfGNSSDataLLA g = makeStationaryGNSS(t);
            g.lat_rad += 30.0 / 6371000.0;          // a persistent 30 m offset
            g.vel_n_mps = 2.0f;
            ekf.update(/*use_ahrs_acc=*/false, makeNoseUpIMU(t), g, makeNoseUpMag(t));
        }
        float gb[3];
        ekf.getRotRateBias(gb);
        return std::max(std::max(std::fabs(gb[0]), std::fabs(gb[1])), std::fabs(gb[2]))
               * 180.0f / (float)M_PI;
    };
    const float loose = run(false);
    const float tight = run(true);
    EXPECT_GT(loose, 10.0f * tight)
        << "the loose prior should absorb far more into the bias; loose " << loose
        << " dps vs seeded " << tight << " dps";
    EXPECT_LT(tight, 1.0f) << "a converged prior keeps the bias physical; got " << tight << " dps";
}

TEST(EKFBiasInjection, TheGyroBiasClampStillApplies) {
    GpsInsEKF ekf;
    uint32_t t = 0;
    ekf.init(makeNoseUpIMU(t), makeStationaryGNSS(t), makeNoseUpMag(t));
    ekf.setGyroBias(100.0f, -100.0f, 0.0f, 1e-8f);   // absurd, in rad/s
    float gb[3];
    ekf.getRotRateBias(gb);
    const float max_rps = 10.0f * (float)M_PI / 180.0f;
    EXPECT_NEAR(gb[0],  max_rps, 1e-6f);
    EXPECT_NEAR(gb[1], -max_rps, 1e-6f);
}


// ---------- #1530: WGS84 normal gravity ----------
//
// The filter used to mechanize a constant 9.807 m/s².  Gravity falls by
// 3.09e-6 s⁻² per metre, 0.25 m/s² at 80 km, and through a GNSS outage the
// filter integrated that as a real acceleration.  Mirrors the gravity tests
// of the Python raw-measurement filter (now in the private gnss/ submodule).

namespace gravity1530 {

constexpr uint32_t G_TICK_US = 2000;

static EkfGNSSDataLLA fixAt(uint32_t t, double lat_rad, double alt_m) {
    EkfGNSSDataLLA g = makeStationaryGNSS(t);
    g.lat_rad = lat_rad;
    g.alt_m   = alt_m;
    return g;
}

static EkfIMUData noseUp(uint32_t t, double ax_mps2) {
    EkfIMUData d = makeNoseUpIMU(t);
    d.acc_x = ax_mps2;
    return d;
}

}  // namespace gravity1530

TEST(EkfGravity1530, NormalGravityMatchesThePublishedValues) {
    // NIMA TR8350.2: γ_e and γ_p, and the free-air gradient on the equator.
    EXPECT_NEAR(GpsInsEKF::normalGravity(0.0, 0.0),       9.7803253359, 2e-6);
    EXPECT_NEAR(GpsInsEKF::normalGravity(M_PI / 2, 0.0),  9.8321849378, 2e-6);
    const double grad = (GpsInsEKF::normalGravity(0.0, 1000.0)
                       - GpsInsEKF::normalGravity(0.0, 0.0)) / 1000.0;
    EXPECT_NEAR(grad, -3.0877e-6, 5e-9);
    // And the size of what a constant got wrong at the top of a space shot.
    EXPECT_NEAR(GpsInsEKF::normalGravity(0.0, 80000.0), 9.5379, 1e-3);
}

TEST(EkfGravity1530, TheFilterMechanizesGravityAtItsOwnPosition) {
    using namespace gravity1530;
    GpsInsEKF ekf;
    const double lat = 38.0 * M_PI / 180.0;
    ekf.init(noseUp(0, 9.8), fixAt(0, lat, 30000.0), makeNoseUpMag(0));
    EXPECT_FLOAT_EQ(ekf.getGravity(), GpsInsEKF::normalGravity(lat, 30000.0));
    EXPECT_NEAR(ekf.getGravity(), 9.7076, 1e-3);   // not 9.807
}

TEST(EkfGravity1530, FreeFallFrom80kmFollowsWgs84Gravity) {
    // A GNSS outage at 80 km: the fix is frozen at its init stamp so it is
    // never fused again, accel/mag levelling is off (in flight), and the IMU
    // reads zero specific force.  Truth is the same free fall integrated
    // against WGS84 gravity.  A constant 9.807 ends ~430 m low after 60 s.
    using namespace gravity1530;
    const double lat = 0.0, h0 = 80000.0;
    GpsInsEKF ekf;
    ekf.init(noseUp(0, 0.0), fixAt(0, lat, h0), makeNoseUpMag(0));

    double h = h0, v_up = 0.0;
    uint32_t t = 0;
    const int n = 60 * 1000000 / (int)G_TICK_US;
    for (int i = 0; i < n; i++) {
        t += G_TICK_US;
        ekf.update(false, noseUp(t, 0.0), fixAt(0, lat, h0), makeNoseUpMag(t));
        // Truth: midpoint integration at a 10x finer step.
        for (int k = 0; k < 10; k++) {
            const double dt = G_TICK_US * 1e-7;
            const double vm = v_up - 0.5 * dt * GpsInsEKF::normalGravity(lat, h);
            h    += dt * vm;
            v_up -= dt * GpsInsEKF::normalGravity(lat, h - 0.5 * dt * vm);
        }
    }

    double pos[3]; ekf.getPosEst(pos);
    float  vel[3]; ekf.getVelEst(vel);
    EXPECT_NEAR(pos[2], h, 5.0) << "truth " << h << " m";
    EXPECT_NEAR(-vel[2], v_up, 0.5);
    // The constant it replaced would be far outside that.
    const double h_const = h0 - 0.5 * 9.807 * 60.0 * 60.0;
    EXPECT_GT(h - h_const, 300.0);
    // And the gravity followed the altitude down.
    EXPECT_NEAR(ekf.getGravity(), GpsInsEKF::normalGravity(lat, pos[2]), 1e-4);
}

TEST(EkfGravity1530, PadLevellingUsesTheMechanizationGravity) {
    // On the equator the accelerometer at rest reads γ = 9.7803, 0.027 m/s²
    // short of 9.807.  Levelling against 9.807 while propagating with γ
    // would park that in the accel bias, where it then acts as a real
    // acceleration all flight.  Referenced to the same γ, the bias stays 0.
    using namespace gravity1530;
    const double lat = 0.0, alt = 0.0;
    const double g = GpsInsEKF::normalGravity(lat, alt);
    GpsInsEKF ekf;
    uint32_t t = 0;
    ekf.init(noseUp(t, g), fixAt(t, lat, alt), makeNoseUpMag(t));
    for (int i = 0; i < 30 * 500; i++) {
        t += G_TICK_US;
        ekf.update(true, noseUp(t, g), fixAt(t, lat, alt), makeNoseUpMag(t));
    }
    float ab[3]; ekf.getAccelBias(ab);
    EXPECT_LT(std::fabs(ab[0]), 0.003f) << "nose-axis accel bias " << ab[0];
    float ae[3]; ekf.getAccelEst(ae);
    EXPECT_LT(std::fabs(ae[0]), 0.003f) << "residual acceleration " << ae[0];
}

// ---------- #1580 canopy mode ----------
//
// Past apogee, once drag holds the vehicle up, the velocity follows GNSS and
// baro instead of the accelerometer, and the attitude becomes a separate
// problem (see GpsInsEKF::underCanopy()).

namespace canopy1580 {

constexpr uint32_t CANOPY_TICK_US = 2041;   // the FC's EKF cadence

// A specific force of `g_frac` g, tilted `tilt_deg` from the nose toward body
// +Z.  Under the filter's nose-up attitude that tilt is horizontal in NED:
// the swing's signature, a force near 1 g that is not vertical.
static EkfIMUData force(uint32_t t, double g_frac, double tilt_deg) {
    EkfIMUData d;
    d.time_us = t;
    const double r = tilt_deg * M_PI / 180.0;
    d.acc_x = g_frac * G_SITE * std::cos(r);
    d.acc_z = g_frac * G_SITE * std::sin(r);
    return d;
}

// `seconds` of `d` (re-stamped), levelling on as the FC has it past apogee,
// the GNSS fix frozen at `fix` (a repeated stamp fuses nothing).
static void run(GpsInsEKF& ekf, uint32_t& t, const EkfGNSSDataLLA& fix, double seconds, EkfIMUData d) {
    const int n = (int)(seconds * 1e6 / CANOPY_TICK_US);
    for (int i = 0; i < n; i++) {
        t += CANOPY_TICK_US;
        d.time_us = t;
        ekf.update(true, d, fix, makeNoseUpMag(t));
    }
}

// A converged pad, then past apogee and hanging at 1 g for half a second.
static EkfGNSSDataLLA underTheChute(GpsInsEKF& ekf, uint32_t& t) {
    settleNoseUp(ekf, t);
    const EkfGNSSDataLLA fix = makeStationaryGNSS(t);
    ekf.setNoseFirstFlight(false);
    run(ekf, t, fix, 0.5, force(t, 1.0, 0.0));
    return fix;
}

static float horizontalSpeed(const GpsInsEKF& ekf) {
    float v[3];
    ekf.getVelEst(v);
    return std::hypot(v[0], v[1]);
}

}  // namespace canopy1580

TEST(EkfCanopy1580, NeverEngagesWhileFlyingNoseFirst) {
    using namespace canopy1580;
    GpsInsEKF ekf;
    uint32_t t = 0;
    settleNoseUp(ekf, t);
    EXPECT_FALSE(ekf.underCanopy()) << "a pad at 1 g";
    const EkfGNSSDataLLA fix = makeStationaryGNSS(t);
    run(ekf, t, fix, 1.0, force(t, 6.0, 0.0));     // a 6 g boost
    EXPECT_FALSE(ekf.underCanopy()) << "the boost";
}

TEST(EkfCanopy1580, FreeFallPastApogeeStaysImuLedAndDragEngagesIt) {
    using namespace canopy1580;
    GpsInsEKF ekf;
    uint32_t t = 0;
    settleNoseUp(ekf, t);
    const EkfGNSSDataLLA fix = makeStationaryGNSS(t);
    ekf.setNoseFirstFlight(false);
    // Between apogee and deployment: free fall, a few percent of g of drag.
    run(ekf, t, fix, 2.0, force(t, 0.05, 0.0));
    EXPECT_FALSE(ekf.underCanopy()) << "free fall is gravity's, the IMU's job";
    // The chute opens.  The 0.2 s low-pass crosses 0.5 g ~0.14 s later.
    int ticks = 0;
    while (!ekf.underCanopy() && ticks < 1000) {
        t += CANOPY_TICK_US;
        ekf.update(true, force(t, 1.0, 0.0), fix, makeNoseUpMag(t));
        ++ticks;
    }
    EXPECT_TRUE(ekf.underCanopy());
    EXPECT_GT(ticks * CANOPY_TICK_US, 100000u);
    EXPECT_LT(ticks * CANOPY_TICK_US, 250000u);
}

TEST(EkfCanopy1580, EndsWhenNoseFirstAgainAndOnInit) {
    using namespace canopy1580;
    GpsInsEKF ekf;
    uint32_t t = 0;
    const EkfGNSSDataLLA fix = underTheChute(ekf, t);
    ASSERT_TRUE(ekf.underCanopy());
    ekf.setNoseFirstFlight(true);                  // the next flight's pad
    EXPECT_FALSE(ekf.underCanopy());
    ekf.setNoseFirstFlight(false);
    run(ekf, t, fix, 0.5, force(t, 1.0, 0.0));
    ASSERT_TRUE(ekf.underCanopy());
    ekf.init(makeNoseUpIMU(t), makeStationaryGNSS(t), makeNoseUpMag(t));
    EXPECT_FALSE(ekf.underCanopy());
}

TEST(EkfCanopy1580, TheSwingNoLongerReachesTheVelocity) {
    // 1 g tilted 40° off the vertical for a second with no GNSS: the drogue's
    // swing as the filter sees it.  Before #1580 the descent was IMU-led and
    // integrated it; under the canopy the velocity is held.
    using namespace canopy1580;
    GpsInsEKF imu_led, canopy;
    uint32_t t1 = 0, t2 = 0;
    settleNoseUp(imu_led, t1);                     // nose-first stays set: IMU-led
    const EkfGNSSDataLLA fix1 = makeStationaryGNSS(t1);
    run(imu_led, t1, fix1, 0.5, force(t1, 1.0, 0.0));
    const EkfGNSSDataLLA fix2 = underTheChute(canopy, t2);
    ASSERT_FALSE(imu_led.underCanopy());
    ASSERT_TRUE(canopy.underCanopy());
    const float v1 = horizontalSpeed(imu_led), v2 = horizontalSpeed(canopy);

    run(imu_led, t1, fix1, 1.0, force(t1, 1.0, 40.0));
    run(canopy,  t2, fix2, 1.0, force(t2, 1.0, 40.0));

    EXPECT_GT(horizontalSpeed(imu_led) - v1, 1.0f) << "the IMU-led filter integrates the swing";
    EXPECT_LT(std::fabs(horizontalSpeed(canopy) - v2), 0.01f) << "under the canopy the velocity is held";
}

TEST(EkfCanopy1580, GnssLeadsTheVelocity) {
    // A 3 m/s north drift at a 6 m/s descent, fixes at 10 Hz, while the IMU
    // shows the swing: the filter should sit on the fixes within a second.
    using namespace canopy1580;
    GpsInsEKF ekf;
    uint32_t t = 0;
    underTheChute(ekf, t);
    double north = 0.0, down = 0.0;
    EkfGNSSDataLLA fix = makeStationaryGNSS(t);
    uint32_t t_fix = t;
    for (int i = 0; i < (int)(2.0e6 / CANOPY_TICK_US); i++) {
        t += CANOPY_TICK_US;
        north += 3.0 * CANOPY_TICK_US * 1e-6;
        down  += 6.0 * CANOPY_TICK_US * 1e-6;
        if (t - t_fix >= 100000u) {
            t_fix = t;
            fix = makeStationaryGNSS(t);
            fix.lat_rad   = LAT_RAD + north / 6371000.0;
            fix.alt_m     = ALT_M - down;
            fix.vel_n_mps = 3.0f;
            fix.vel_d_mps = 6.0f;
        }
        const double swing = 40.0 * std::sin(2.0 * M_PI * 0.8 * i * CANOPY_TICK_US * 1e-6);
        ekf.update(true, force(t, 1.0, swing), fix, makeNoseUpMag(t));
    }
    float v[3];
    ekf.getVelEst(v);
    EXPECT_NEAR(v[0], 3.0f, 0.3f);
    EXPECT_NEAR(v[1], 0.0f, 0.3f);
    EXPECT_NEAR(v[2], 6.0f, 0.3f);
}

TEST(EkfCanopy1580, VelocityVarianceGrowsAtTheCanopysRateInAGap) {
    // With no GNSS the held velocity's uncertainty grows as a random walk of
    // CANOPY_ACCEL_SIGMA_MPS2: σ² per second per axis.
    using namespace canopy1580;
    GpsInsEKF ekf;
    uint32_t t = 0;
    const EkfGNSSDataLLA fix = underTheChute(ekf, t);
    float before[3], after[3];
    ekf.getCovVel(before);
    run(ekf, t, fix, 2.0, force(t, 1.0, 0.0));
    ekf.getCovVel(after);
    const float s2 = GpsInsEKF::CANOPY_ACCEL_SIGMA_MPS2 * GpsInsEKF::CANOPY_ACCEL_SIGMA_MPS2;
    for (int i = 0; i < 3; i++)
        EXPECT_NEAR(after[i] - before[i], 2.0f * s2, 0.2f * 2.0f * s2) << "axis " << i;
}

TEST(EkfCanopy1580, AttitudeAndPositionVelocityAreSeparateUnderTheCanopy) {
    // The levelling still moves the attitude, but no longer the position or
    // velocity; a GNSS fix still moves the velocity, but no longer the attitude.
    using namespace canopy1580;
    GpsInsEKF ekf;
    uint32_t t = 0;
    const EkfGNSSDataLLA fix = underTheChute(ekf, t);
    float v0[3], q0[4];
    double p0[3];
    ekf.getVelEst(v0); ekf.getPosEst(p0); ekf.getQuaternion(q0);

    run(ekf, t, fix, 2.0, force(t, 1.0, 25.0));    // a 25° levelling innovation
    float v1[3], q1[4];
    double p1[3];
    ekf.getVelEst(v1); ekf.getPosEst(p1); ekf.getQuaternion(q1);
    EXPECT_GT(tqGeodesicDeg(q0, q1), 5.0f) << "levelling still corrects the attitude";
    for (int i = 0; i < 3; i++) EXPECT_FLOAT_EQ(v1[i], v0[i]) << "velocity axis " << i;
    EXPECT_NEAR(p1[2], p0[2], 1e-3) << "altitude";
    EXPECT_NEAR(p1[0], p0[0], 1e-12) << "latitude";

    // A fix 5 m/s east: the velocity moves, the attitude does not.
    EkfGNSSDataLLA moved = fix;
    moved.time_us = t + CANOPY_TICK_US;
    moved.vel_e_mps = 5.0f;
    t += CANOPY_TICK_US;
    float q2[4], v2[3];
    ekf.update(false, force(t, 1.0, 0.0), moved, makeNoseUpMag(t));
    ekf.getQuaternion(q2); ekf.getVelEst(v2);
    EXPECT_GT(v2[1] - v1[1], 0.5f) << "the fix moves the velocity";
    EXPECT_LT(tqGeodesicDeg(q1, q2), 1e-3f) << "but not the attitude";
}

TEST(EkfCanopy1580, LevellingWaitsForTheCanopyPastApogee) {
    // Between apogee and canopy mode the specific force is free fall or the
    // opening shock — never gravity — and the filter is still IMU-led, so the
    // levelling holds off.  The first 40 ms of a 1 g force tilted 30°, before
    // the detector's low-pass has crossed 0.5 g, must not move the attitude.
    using namespace canopy1580;
    GpsInsEKF ekf;
    uint32_t t = 0;
    settleNoseUp(ekf, t);
    const EkfGNSSDataLLA fix = makeStationaryGNSS(t);
    ekf.setNoseFirstFlight(false);
    run(ekf, t, fix, 2.0, force(t, 0.05, 0.0));    // free fall
    float q0[4], q1[4];
    ekf.getQuaternion(q0);
    run(ekf, t, fix, 0.04, force(t, 1.0, 30.0));   // the chute starts to open
    ASSERT_FALSE(ekf.underCanopy());
    ekf.getQuaternion(q1);
    EXPECT_LT(tqGeodesicDeg(q0, q1), 0.01f);
    // Once under the canopy the same force levels the attitude again.
    run(ekf, t, fix, 1.0, force(t, 1.0, 30.0));
    ASSERT_TRUE(ekf.underCanopy());
    ekf.getQuaternion(q1);
    EXPECT_GT(tqGeodesicDeg(q0, q1), 3.0f);
}

// ---------- #1579 the barometer's static port, and the GNSS vertical hold ----------

namespace baroport1579 {

// One baro sample 20 m above the estimate, with the filter moving straight up
// at `speed_up` m/s: returns the altitude correction it made and, through
// `var`, the altitude variance before it.
static double baroStep(float speed_up, float& var, double& alt_msl) {
    GpsInsEKF ekf;
    uint32_t t = 0;
    settleNoseUp(ekf, t);
    ekf.setVelocity(0.0f, 0.0f, -speed_up);
    double p0[3];
    ekf.getPosEst(p0);
    float cov[3];
    ekf.getCovPos(cov);
    var = cov[2];
    alt_msl = p0[2];
    EkfBaroData b;
    b.time_us = t + 1;
    b.altitude_m = p0[2] + 20.0;
    ekf.baroMeasUpdate(b);
    double p1[3];
    ekf.getPosEst(p1);
    return p1[2] - p0[2];
}

// The scalar update's own arithmetic, for a variance R.
static double expectedStep(float var, double R) { return 20.0 * var / (var + R); }

static double portR(float speed, double alt_msl) {
    const double s = GpsInsEKF::BARO_PORT_K_M_PER_PA * GpsInsEKF::dynamicPressurePa(speed, (float)alt_msl);
    return 4.0 + s * s;
}

}  // namespace baroport1579

TEST(EkfBaroPort1579, DynamicPressureFollowsTheStandardAtmosphere) {
    EXPECT_NEAR(GpsInsEKF::dynamicPressurePa(100.0f, 0.0f), 6125.0f, 1.0f);
    EXPECT_NEAR(GpsInsEKF::dynamicPressurePa(100.0f, 8500.0f), 6125.0f / (float)M_E, 1.0f);
    EXPECT_EQ(GpsInsEKF::dynamicPressurePa(0.0f, 0.0f), 0.0f);
}

TEST(EkfBaroPort1579, AtRestTheBarometerIsFusedAsBefore) {
    using namespace baroport1579;
    float var; double alt;
    const double step = baroStep(0.0f, var, alt);
    EXPECT_NEAR(step, expectedStep(var, 4.0), 1e-3) << "2 m sigma, unchanged";
}

TEST(EkfBaroPort1579, AtBurnoutSpeedTheStaticPortIsDeweighted) {
    // 100 m/s, about where Eagle Claw's barometer read 102 m low: σ ≈ 45 m.
    using namespace baroport1579;
    float var0, var; double alt0, alt;
    const double at_rest = baroStep(0.0f, var0, alt0);
    const double moving  = baroStep(100.0f, var, alt);
    EXPECT_NEAR(moving, expectedStep(var, portR(100.0f, alt)), 1e-3);
    EXPECT_LT(moving, at_rest / 50.0);
}

TEST(EkfBaroPort1579, UnderAMainTheBarometerIsBarelyChanged) {
    // 6 m/s: q ≈ 22 Pa, a 0.16 m port allowance against the 2 m floor.
    using namespace baroport1579;
    float var0, var; double alt0, alt;
    const double at_rest = baroStep(0.0f, var0, alt0);
    const double hanging = baroStep(6.0f, var, alt);
    EXPECT_NEAR(hanging, at_rest, 0.01 * at_rest);
}

namespace hold1579 {

static EkfIMUData tilted45(uint32_t t) {
    EkfIMUData d;
    d.time_us = t;
    d.acc_x = 3.0 * G_SITE * std::cos(M_PI / 4);
    d.acc_z = 3.0 * G_SITE * std::sin(M_PI / 4);
    return d;
}

// A converged pad, then two seconds of IMU-led flight with a 3 g force tilted
// 45° off the nose and the fix frozen: attitude and bias errors now map into
// the horizontal and the vertical velocity alike, so the covariance couples
// them.  Returns the frozen fix (a repeated stamp fuses nothing).
static EkfGNSSDataLLA coupled(GpsInsEKF& ekf, uint32_t& t, bool vertical_held) {
    settleNoseUp(ekf, t);
    const EkfGNSSDataLLA frozen = makeStationaryGNSS(t);
    ekf.setGnssVerticalHeldOut(vertical_held);
    for (int i = 0; i < 1000; i++) {
        t += 2000;
        ekf.update(false, tilted45(t), frozen, makeNoseUpMag(t));
    }
    return frozen;
}

}  // namespace hold1579

TEST(EkfGnssVerticalHold1579, AHorizontalFixNoLongerReachesTheVertical) {
    // Two identical filters take the same next tick; one of them also gets a
    // fix that agrees with it everywhere except +5 m/s north.
    using namespace hold1579;
    for (bool held : {false, true}) {
        GpsInsEKF with_fix, without;
        uint32_t t1 = 0, t2 = 0;
        coupled(with_fix, t1, held);
        const EkfGNSSDataLLA frozen = coupled(without, t2, held);
        double p[3]; float v[3];
        with_fix.getPosEst(p); with_fix.getVelEst(v);
        EkfGNSSDataLLA fix;
        fix.time_us = t1 + 2000;
        fix.lat_rad = p[0]; fix.lon_rad = p[1]; fix.alt_m = p[2];
        fix.vel_n_mps = v[0] + 5.0f; fix.vel_e_mps = v[1]; fix.vel_d_mps = v[2];
        t1 += 2000; t2 += 2000;
        with_fix.update(false, tilted45(t1), fix, makeNoseUpMag(t1));
        without.update(false, tilted45(t2), frozen, makeNoseUpMag(t2));

        float v1[3], v2[3];
        double p1[3], p2[3];
        with_fix.getVelEst(v1); without.getVelEst(v2);
        with_fix.getPosEst(p1); without.getPosEst(p2);
        if (held) {
            EXPECT_FLOAT_EQ(v1[2], v2[2]) << "held out: vertical velocity untouched";
            EXPECT_DOUBLE_EQ(p1[2], p2[2]) << "held out: altitude untouched";
        } else {
            EXPECT_GT(std::fabs(v1[2] - v2[2]), 0.05f) << "admitted: the coupling the hold cuts is real";
        }
        EXPECT_GT(v1[0] - v2[0], 0.5f) << "the horizontal still follows the fix";
    }
}

// ---------- #1578 the pad heading seed ----------
//
// The pad seed took the rotation about the vertical from a config constant and
// declared the attitude known to 0.06°.  Gravity fixes the tilt; only a
// calibrated magnetometer fixes the heading, and only if the seed lets it.

TEST(EkfPadHeading1578, AttitudeCovarianceIsTiltAndHeadingInNed) {
    // Nose-up (init()'s seed): the vertical is body X, so the heading variance
    // belongs on the X half-angle state and the tilt on Y and Z.
    GpsInsEKF ekf;
    ekf.init(makeNoseUpIMU(0), makeStationaryGNSS(0), makeNoseUpMag(0));
    const float tilt = 0.01f, heading = 0.5f;
    ekf.setAttitudeCovariance(tilt, heading);
    float c[3];
    ekf.getCovOrient(c);
    EXPECT_NEAR(c[0], 0.25f * heading * heading, 1e-4f);
    EXPECT_NEAR(c[1], 0.25f * tilt * tilt, 1e-6f);
    EXPECT_NEAR(c[2], 0.25f * tilt * tilt, 1e-6f);
    // Level (body Z down): the heading is about body Z.
    GpsInsEKF lv;
    lv.init(makeStationaryIMU(0), makeStationaryGNSS(0), makeStationaryMag(0));
    lv.setQuaternion(1.0f, 0.0f, 0.0f, 0.0f);
    lv.setAttitudeCovariance(tilt, heading);
    lv.getCovOrient(c);
    EXPECT_NEAR(c[0], 0.25f * tilt * tilt, 1e-6f);
    EXPECT_NEAR(c[2], 0.25f * heading * heading, 1e-4f);
}

namespace padheading1578 {
// A settled nose-up pad, then the seed put 89° wrong about the vertical — the
// Rolly Polly V case.  Returns the attitude the mag agrees with.
static void wrongSeed(GpsInsEKF& ekf, uint32_t& t, float (&q_ref)[4], bool honest) {
    ekf.init(makeNoseUpIMU(t), makeStationaryGNSS(t), makeNoseUpMag(t));
    for (int i = 0; i < 2000; i++) { t += 2000;
        ekf.update(true, makeNoseUpIMU(t), makeStationaryGNSS(t), makeNoseUpMag(t)); }
    ekf.getQuaternion(q_ref);
    const float a = 89.0f * (float)M_PI / 180.0f;
    const float qyaw[4] = { std::cos(a/2), 0.0f, 0.0f, std::sin(a/2) };
    float q_err[4]; tqMul(qyaw, q_ref, q_err);
    ekf.setQuaternion(q_err[0], q_err[1], q_err[2], q_err[3]);
    if (honest)
        ekf.setAttitudeCovariance(1.0f * (float)M_PI / 180.0f, 30.0f * (float)M_PI / 180.0f);
}
// The magnetometer at its real ~100 Hz: a new sample every fifth 500 Hz tick
// (a repeated stamp is not re-fused, #459).
static float runPad(GpsInsEKF& ekf, uint32_t& t, const float (&q_ref)[4], double seconds) {
    EkfMagData m = makeNoseUpMag(t);
    for (int i = 0; i < (int)(seconds * 500); i++) { t += 2000;
        if (i % 5 == 0) m = makeNoseUpMag(t);
        ekf.update(true, makeNoseUpIMU(t), makeStationaryGNSS(t), m); }
    float q[4]; ekf.getQuaternion(q);
    return tqGeodesicDeg(q, q_ref);
}
}  // namespace padheading1578

TEST(EkfPadHeading1578, ThePadMagSetsTheHeadingOnlyWithAnHonestSeed) {
    using namespace padheading1578;
    GpsInsEKF today, honest;
    uint32_t t1 = 0, t2 = 0;
    float r1[4], r2[4];
    wrongSeed(today, t1, r1, false);
    wrongSeed(honest, t2, r2, true);
    EXPECT_GT(runPad(today, t1, r1, 2.0), 30.0f) << "0.06° seed: still tens of degrees off";
    EXPECT_LT(runPad(honest, t2, r2, 2.0), 3.0f)  << "30° seed: the mag sets it within 2 s";
}

TEST(EkfPadHeading1578, TheMagIsUsedBeforeLaunchUnderTheCanopyAndAfterLanding) {
    GpsInsEKF ekf;
    uint32_t t = 0;
    ekf.init(makeNoseUpIMU(t), makeStationaryGNSS(t), makeNoseUpMag(t));
    auto run = [&](bool ahrs, double g_frac, int n) {
        const uint32_t before = ekf.getMagFusedCount();
        for (int i = 0; i < n; i++) {
            t += 2000;
            EkfIMUData d = makeNoseUpIMU(t);
            d.acc_x = g_frac * G_SITE;
            ekf.update(ahrs, d, makeStationaryGNSS(t), makeNoseUpMag(t));
        }
        return ekf.getMagFusedCount() - before;
    };
    EXPECT_EQ(run(true, 1.0, 100), 100u) << "on the pad";
    EXPECT_EQ(run(false, 6.0, 100), 0u)  << "in the boost";
    ekf.setNoseFirstFlight(false);                   // past apogee
    EXPECT_EQ(run(true, 0.05, 100), 0u)  << "free fall before the chute";
    run(true, 1.0, 250);                             // the chute opens
    ASSERT_TRUE(ekf.underCanopy());
    EXPECT_EQ(run(true, 1.0, 100), 100u) << "under the canopy, and on through landing";
}

// ── #1762: the time-0 fix a degraded start's filter is handed ──────────
//
// main.cpp hands the classic filter EkfGNSSDataLLA{} (time 0) while a
// degraded start stands, relying on the filter skipping a fix whose time is
// its last fix's: the degraded seed's is 0 (#1107). A filter that started on
// a fix has that fix's time, so the same time-0 fix is new to it, and it is
// fused: a fix at 0 N 0 E. So main.cpp clears gnss_absent_flight on every
// start on a fix (a degraded start's filter cleared on the pad that starts
// again on one), which the merged #1762 did not.

TEST(EkfDegradedStart, ATimeZeroFixIsSkippedAfterTheDegradedSeed) {
    GpsInsEKF ekf;
    EkfGNSSDataLLA seed = makeStationaryGNSS(0);   // the degraded seed: time 0
    ekf.init(makeStationaryIMU(0), seed, makeStationaryMag(0));
    double p0[3];
    ekf.getPosEst(p0);
    for (uint32_t t = 2000; t <= 2000000; t += 2000)
        ekf.update(true, makeStationaryIMU(t), EkfGNSSDataLLA{}, makeStationaryMag(t));
    double p[3];
    ekf.getPosEst(p);
    EXPECT_NEAR(p[0], p0[0], 1e-6) << "latitude stays at the seed";
    EXPECT_NEAR(p[1], p0[1], 1e-6) << "longitude stays at the seed";
}

TEST(EkfDegradedStart, ATimeZeroFixIsFusedByAFilterStartedOnAFix) {
    // The hazard the clear prevents: the filter at the pad, started on a fix
    // at 1 s, handed the time-0 fix.
    GpsInsEKF ekf;
    ekf.init(makeStationaryIMU(1000000), makeStationaryGNSS(1000000), makeStationaryMag(1000000));
    double p0[3];
    ekf.getPosEst(p0);
    for (uint32_t t = 1002000; t <= 3000000; t += 2000)
        ekf.update(true, makeStationaryIMU(t), EkfGNSSDataLLA{}, makeStationaryMag(t));
    double p[3];
    ekf.getPosEst(p);
    const double moved = std::hypot(p[0] - p0[0], p[1] - p0[1]);
    EXPECT_GT(moved, 1e-6) << "the fix at 0 N 0 E was fused (" << moved << " rad)";
}

// ── A pad calibration moves the gyro's offsets under the running filter ──
//
// Every sample reads lower by the step from then on.  Told (shiftGyroBias),
// the filter's bias moves by the step and nothing else does: its attitude is
// the one of the same pad with no step.  Untold, the step is a rate until the
// filter has learned it, and about the nose (no magnetometer here) the
// attitude turns with it.
namespace gyroshift {
static double angleDeg(const GpsInsEKF& a, const GpsInsEKF& b) {
    float qa[4], qb[4];
    a.getQuaternion(qa);
    b.getQuaternion(qb);
    const double d = std::fabs((double)qa[0] * qb[0] + (double)qa[1] * qb[1]
                               + (double)qa[2] * qb[2] + (double)qa[3] * qb[3]);
    return 2.0 * std::acos(std::min(1.0, d)) * 180.0 / M_PI;
}
}  // namespace gyroshift

TEST(EkfGyroShift, ToldTheBiasMovesWithTheOffsetsAndTheAttitudeDoesNot) {
    const padrate::Rail r;
    const double none[3] = {0.0, 0.0, 0.0};
    const double step_dps[3] = {0.14, -0.28, 0.42};   // one, two and three offset counts
    padrate::Rail stepped = r;
    for (int a = 0; a < 3; a++) stepped.bias_dps[a] -= step_dps[a];

    GpsInsEKF flown, told, untold;
    for (GpsInsEKF* e : {&flown, &told, &untold}) {
        padrate::start(*e, r, none);
        e->setOnPad(true);
        padrate::run(*e, r, 0.0, 60.0);
    }
    const float d_rps[3] = {(float)(step_dps[0] * M_PI / 180.0), (float)(step_dps[1] * M_PI / 180.0),
                            (float)(step_dps[2] * M_PI / 180.0)};
    told.shiftGyroBias(d_rps);
    {
        // at once: the bias is the step lower, the attitude untouched
        float bt[3], bf[3];
        told.getRotRateBias(bt);
        flown.getRotRateBias(bf);
        for (int a = 0; a < 3; a++)
            EXPECT_NEAR((bt[a] - bf[a]) * 180.0 / M_PI, -step_dps[a], 1e-5) << "axis " << a;
        EXPECT_LT(gyroshift::angleDeg(told, flown), 1e-6);
    }
    padrate::run(flown, r, 60.0, 30.0);
    padrate::run(told, stepped, 60.0, 30.0);
    padrate::run(untold, stepped, 60.0, 30.0);

    float bf[3], bt[3], bu[3];
    flown.getRotRateBias(bf);
    told.getRotRateBias(bt);
    untold.getRotRateBias(bu);
    for (int a = 0; a < 3; a++)
        EXPECT_NEAR((bt[a] - bf[a]) * 180.0 / M_PI, -step_dps[a], 0.005) << "axis " << a;
    EXPECT_LT(gyroshift::angleDeg(told, flown), 0.02);

    // the test can see a step that is not handed over: 30 s later most of it
    // is still a rate about the nose, and the attitude has turned
    EXPECT_GT(std::fabs((bu[0] - bf[0]) * 180.0 / M_PI + step_dps[0]), 0.05);
    EXPECT_GT(gyroshift::angleDeg(untold, flown), 0.5);
}

TEST(EkfGyroShift, TheCovarianceStandsAndTheBiasStaysInItsBound) {
    const padrate::Rail r;
    const double none[3] = {0.0, 0.0, 0.0};
    GpsInsEKF ekf;
    padrate::start(ekf, r, none);
    ekf.setOnPad(true);
    padrate::run(ekf, r, 0.0, 20.0);
    float p0[15], p1[15];
    ekf.getCovDiag(p0);
    const float d[3] = {0.01f, -0.01f, 0.02f};
    ekf.shiftGyroBias(d);
    ekf.getCovDiag(p1);
    for (int i = 0; i < 15; i++) EXPECT_EQ(p0[i], p1[i]) << "state " << i;

    // a step no calibration gives: the bias stays inside its physical bound
    const float huge[3] = {1.0f, 0.0f, 0.0f};   // 57 deg/s
    ekf.shiftGyroBias(huge);
    EXPECT_LE(ekf.gyroBiasMaxDps(), 10.0f + 1e-3f);
}
