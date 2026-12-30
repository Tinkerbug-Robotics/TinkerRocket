#include <gtest/gtest.h>
#include <limits>
#include "TR_KinematicChecks.h"
#include "fixtures/boost_20260517_rp54.h"
#include "GroundRefFreeze.h"

// TR_KinematicChecks depends on millis() via the host shim.
// Tests must call setMockMillis() to advance time.

class KinematicChecksTest : public ::testing::Test {
protected:
    TR_KinematicChecks kc;

    void SetUp() override {
        setMockMillis(0);
        kc.reset();
    }

    // Helper: call kinematicChecks with typical stationary data
    void callStationary(float alt = 0.0f, float acc_mag = 9.81f, bool new_baro = true) {
        float pos[3] = {0, 0, alt};
        float vel[3] = {0, 0, 0};
        kc.kinematicChecks(alt, acc_mag, pos, vel, 0.0f, new_baro);
    }

    // Helper: call with flight-like data
    // #574: drive a specific EKF speed (gps_stationary is an EKF-speed proxy).
    void callFlightVel(float alt, float acc_mag, float ekf_speed, float roll_rate,
                       bool imu_healthy) {
        float pos[3] = {0, 0, alt};
        float vel[3] = {ekf_speed, 0.0f, 0.0f};
        kc.kinematicChecks(alt, acc_mag, pos, vel, roll_rate, true, alt, true,
                           1.57f, false, false, 0.0f, true, true, imu_healthy);
    }
    void callFlight(float alt, float acc_mag, float vel_u, float roll_rate = 0.0f,
                    float gps_alt = 0.0f, bool new_gps = false,
                    float pitch_rad = 1.57f, bool burnout = false, bool baro_lockout = false,
                    float gps_vel_u = 0.0f, bool ekf_healthy = true, bool baro_healthy = true,
                    bool imu_healthy = true, bool gnss_may_vote = true) {
        float pos[3] = {0, 0, alt};
        float vel[3] = {0, 0, vel_u};
        kc.kinematicChecks(alt, acc_mag, pos, vel, roll_rate, true, gps_alt, new_gps,
                           pitch_rad, burnout, baro_lockout, gps_vel_u, ekf_healthy, baro_healthy,
                           imu_healthy, gnss_may_vote);
    }

    // The vote by sensor (owner's design 2026-11-19).  The filter is passed
    // as sure of apogee -- falling at 50 m/s, nose down -- to show it casts
    // no vote; the sensors' own readings come in the InertialVote.  The
    // barometer reads a constant 100 m: available when healthy, never passing.
    void callSensor(float inertial_vz, float inertial_pitch, bool pitch_may_vote,
                    bool new_gps, float gps_vel_u, bool baro_healthy,
                    bool inertial_healthy = true) {
        const float alt = 100.0f;
        float pos[3] = {0, 0, alt};
        float vel[3] = {0, 0, -50.0f};
        TR_KinematicChecks::InertialVote iv;
        iv.in_use = true;
        iv.healthy = inertial_healthy;
        iv.vz_up_mps = inertial_vz;
        iv.height_m = alt;
        iv.pitch_rad = inertial_pitch;
        iv.pitch_may_vote = pitch_may_vote;
        kc.kinematicChecks(alt, 5.0f, pos, vel, 0.0f, true, alt, new_gps,
                           /*filter pitch*/ -1.0f, /*burnout*/ true, /*baro_lockout*/ false,
                           gps_vel_u, /*ekf_healthy*/ true, baro_healthy, /*imu_healthy*/ true,
                           /*gnss_may_vote*/ true, /*baro_reading_fresh*/ true, &iv);
    }
    // A 10 g boost: 2 g held for the 50 samples by 100 ms, 10 m/s counted by
    // 112 ms (#2157).  Same 80 passes and the same climb to 39.5 m as before.
    void launch() {
        for (int i = 0; i < 80; i++) {
            setMockMillis(i * 2);
            callFlight(0.5f * i, 100.0f, 10.0f);
        }
        ASSERT_TRUE(kc.launch_flag);
    }
    // One pre-launch pass at the flight loop's own rate (1 ms): acceleration
    // size and pressure altitude, everything else at rest.
    void padTick(int t_ms, float acc_mag, float alt = 0.0f) {
        setMockMillis((uint32_t)t_ms);
        callFlight(alt, acc_mag, 0.0f);
    }
    // #2157: one pass of the vote by sensor with everything settable: the
    // barometer's altitude, the IMU's own height, climb and pitch, a GNSS
    // fix.  The filter is passed as sure it is 500 m up and falling nose
    // down, to show that by sensor it is neither a voter nor evidence.
    void sensorTick(int t_ms, float acc_mag, float baro_alt, float imu_height, float imu_vz,
                    float imu_pitch, bool burnout, bool new_gps = false, float gps_vel_u = 0.0f,
                    bool imu_ok = true, bool baro_healthy = true) {
        setMockMillis((uint32_t)t_ms);
        float pos[3] = {0, 0, 500.0f};
        float vel[3] = {0, 0, -50.0f};
        TR_KinematicChecks::InertialVote iv;
        iv.in_use = true;
        iv.healthy = imu_ok;
        iv.vz_up_mps = imu_vz;
        iv.height_m = imu_height;
        iv.pitch_rad = imu_pitch;
        iv.pitch_may_vote = true;
        kc.kinematicChecks(baro_alt, acc_mag, pos, vel, 0.0f, true, 0.0f, new_gps,
                           /*filter pitch*/ -1.0f, burnout, /*baro_lockout*/ false,
                           gps_vel_u, /*ekf_healthy*/ true, baro_healthy, /*imu_healthy*/ true,
                           /*gnss_may_vote*/ true, /*baro_reading_fresh*/ true, &iv);
    }
    // A launch call with the rocket still on the ground, by sensor: 6 g for
    // 300 ms (the speed primary latches at 204 ms), barometer and IMU at rest.
    // Returns the time the next pass is due.
    int falseLaunchBySensor() {
        int t = 0;
        for (; t < 300; t++) sensorTick(t, 6.0f * 9.80665f, 0.0f, 0.2f, 0.5f, 1.5f, false);
        return t;
    }
};

TEST_F(KinematicChecksTest, NoLaunch_BelowThreshold) {
    for (int i = 0; i < 200; i++) {
        setMockMillis(i);
        callStationary(0.0f, 15.0f); // below 20 m/s^2 threshold
    }
    EXPECT_FALSE(kc.launch_flag);
}

// #2157: the primary latches once the accelerometer has counted 10 m/s over a
// push that held 2 g for 50 samples.  6 g is 49.0 m/s2 net of gravity, so
// 10 m/s comes at 204 ms: not before, and with no help from the barometer,
// which reads flat here.
TEST_F(KinematicChecksTest, Launch_SustainedThrust_LatchesOnSpeed) {
    int latched_ms = -1;
    for (int t = 0; t < 400 && latched_ms < 0; t++) {
        padTick(t, 6.0f * 9.80665f);
        if (kc.launch_flag) latched_ms = t;
    }
    ASSERT_GE(latched_ms, 0);
    EXPECT_GE(latched_ms, 203);
    EXPECT_LE(latched_ms, 207);
    EXPECT_EQ(kc.launch_path, TR_KinematicChecks::LaunchPath::Speed);
    EXPECT_TRUE(kc.launch_baro_healthy);
    EXPECT_GT(kc.launch_speed, 10.0f);
    EXPECT_LT(kc.launch_speed, 10.2f);
}

// #2157, the bench finding of 2026-12-27: handling read as a launch.  The
// rocket is raised at 2 m/s for 0.6 s (the barometer follows it up 1.2 m) and
// gets a 2.5 g tug for 80 ms partway, then the hand slows it.  The old primary
// (2 g for 50 samples with a filtered climb of 1 m/s) latched on the tug's
// 51st sample; the speed counted here is 1.2 m/s.
TEST_F(KinematicChecksTest, Launch_TugWhileBeingRaised_NoLaunch) {
    float peak = 0.0f;
    for (int t = 0; t < 2000; t++) {
        const float acc = (t >= 300 && t < 380) ? 2.5f * 9.80665f
                        : ((t >= 380 && t < 530) ? 0.4f * 9.80665f : 9.80665f);
        padTick(t, acc, 0.002f * (t < 600 ? t : 600));
        ASSERT_FALSE(kc.launch_flag) << "handling read as a launch at " << t << " ms";
        if (kc.launch_speed > peak) peak = kc.launch_speed;
    }
    EXPECT_GT(peak, 1.0f);   // it was counted,
    EXPECT_LT(peak, 1.5f);   // and came nowhere near
    EXPECT_FLOAT_EQ(kc.launch_speed, 0.0f) << "the push is forgotten once it ends";
    EXPECT_FALSE(kc.launchCounting());
}

// A lift, then the rocket carried at a walk: every step swings the
// acceleration between 0.6 and 1.6 g, twice a second, for 20 s.
TEST_F(KinematicChecksTest, Launch_LiftThenCarry_NoLaunch) {
    for (int t = 0; t < 20000; t++) {
        const float acc = t < 80 ? 2.5f * 9.80665f
                                 : 9.80665f * (1.1f + 0.5f * sinf(2.0f * 3.14159265f * 2.0f * t * 1e-3f));
        padTick(t, acc);
        ASSERT_FALSE(kc.launch_flag) << t;
    }
}

// A hard shake along the airframe: +/-3 g at 4 Hz for 5 s, so |a| is
// |1 + 3 sin| g.  Each stroke holds 2 g for some 90 ms and gains about 2 m/s,
// and the slack half of the cycle (60 ms under the push bar) ends the push.
// Without that end the strokes add up to 10 m/s in about a second.
TEST_F(KinematicChecksTest, Launch_HardShake_NoLaunch) {
    float peak = 0.0f;
    for (int t = 0; t < 5000; t++) {
        padTick(t, 9.80665f * fabsf(1.0f + 3.0f * sinf(2.0f * 3.14159265f * 4.0f * t * 1e-3f)));
        ASSERT_FALSE(kc.launch_flag) << t;
        if (kc.launch_speed > peak) peak = kc.launch_speed;
    }
    EXPECT_GT(peak, 1.5f);
    EXPECT_LT(peak, 4.0f);
}

// A shock carries speed without being a launch: 40 g for 30 ms is 11.5 m/s
// (a hammer blow, a hard landing on its tail), but it never holds 2 g for the
// 50 samples.  The speed alone must not latch.
TEST_F(KinematicChecksTest, Launch_ShortShockWorthTenMetresASecond_NoLaunch) {
    float peak = 0.0f;
    for (int t = 0; t < 500; t++) {
        padTick(t, t >= 100 && t < 130 ? 40.0f * 9.80665f : 9.80665f);
        ASSERT_FALSE(kc.launch_flag) << t;
        if (kc.launch_speed > peak) peak = kc.launch_speed;
    }
    EXPECT_GT(peak, 10.0f) << "the stimulus must be worth more than the bar, or it proves nothing";
}

// A drop of 1 m onto the ground: 450 ms of free fall, then 25 g for 20 ms.
TEST_F(KinematicChecksTest, Launch_DroppedOneMetre_NoLaunch) {
    for (int t = 0; t < 1500; t++) {
        const float acc = t < 100 ? 9.80665f : (t < 550 ? 0.3f : (t < 570 ? 25.0f * 9.80665f : 9.80665f));
        padTick(t, acc);
        ASSERT_FALSE(kc.launch_flag) << t;
    }
}

// The flight the push bar is below the start bar for: a black-powder motor on
// a heavy model.  4 g for 200 ms (5.9 m/s), then seconds at 1.9 g, never
// above 2 g again.  The old primary caught it on the spike and the climb; a
// sum taken only above 2 g stops at 5.9 m/s and never does.
TEST_F(KinematicChecksTest, Launch_SpikeThenLowThrust_LatchesOnSpeed) {
    int latched_ms = -1;
    for (int t = 0; t < 3000 && latched_ms < 0; t++) {
        padTick(t, (t < 200 ? 4.0f : 1.9f) * 9.80665f);
        if (kc.launch_flag) latched_ms = t;
    }
    ASSERT_GE(latched_ms, 0) << "a real flight on a low-thrust tail was missed";
    EXPECT_GE(latched_ms, 600);    // 5.9 m/s at 200 ms, then 8.8 m/s2: 10 m/s at 667 ms
    EXPECT_LE(latched_ms, 700);
    EXPECT_EQ(kc.launch_path, TR_KinematicChecks::LaunchPath::Speed);
}

// Motor vibration: 5 g of thrust with |a| falling to 2 m/s2 for 10 ms in
// every 80.  The dips zero both counters, so the 3 g fallback never fills,
// but a dip of 20 ms or less does not end the push.
TEST_F(KinematicChecksTest, Launch_ThrustWithVibrationDips_StillLatchesOnSpeed) {
    int latched_ms = -1;
    for (int t = 0; t < 1500 && latched_ms < 0; t++) {
        padTick(t, (t % 80) >= 70 ? 2.0f : 5.0f * 9.80665f);
        if (kc.launch_flag) latched_ms = t;
    }
    ASSERT_GE(latched_ms, 0);
    EXPECT_LE(latched_ms, 400);
    EXPECT_EQ(kc.launch_path, TR_KinematicChecks::LaunchPath::Speed);
}

// ...and a dip one pass longer than the gap does end it: 21 ms under the push
// bar in every 91, each push worth 2.7 m/s.  The clock decides, not a count.
TEST_F(KinematicChecksTest, Launch_ThrustBrokenLongerThanTheGap_NeverAddsUp) {
    for (int t = 0; t < 5000; t++) {
        padTick(t, (t % 92) >= 70 ? 2.0f : 5.0f * 9.80665f);
        ASSERT_FALSE(kc.launch_flag) << t;
    }
}

// A push that something keeps alive without it getting anywhere: a 2.2 g
// knock, then a vibrating bench that crosses the push bar every 5 ms (13 and
// 9 m/s2: 1.2 m/s gained a second).  It is forgotten at 3 s, with 3.6 m/s
// counted; left to run it reaches 10 m/s after about 8 s.
TEST_F(KinematicChecksTest, Launch_APushKeptAliveByVibration_IsForgotten) {
    float peak = 0.0f;
    for (int t = 0; t < 20000; t++) {
        padTick(t, t < 60 ? 2.2f * 9.80665f : (((t / 5) % 2) ? 13.0f : 9.0f));
        ASSERT_FALSE(kc.launch_flag) << t;
        if (kc.launch_speed > peak) peak = kc.launch_speed;
    }
    EXPECT_GT(peak, 3.0f);
    EXPECT_LT(peak, 5.0f);
    EXPECT_FALSE(kc.launchCounting());
}

// A stalled pass credits its one reading with 10 ms at most.  60 passes at
// 2.5 g hold the 50 ms (0.9 m/s), then three passes 400 ms apart still
// read 2.5 g: at the wall clock that is 18 m/s, at the cap 0.5 m/s.
TEST_F(KinematicChecksTest, Launch_StalledPasses_AreNotCreditedWithTheStall) {
    int t = 0;
    for (; t < 60; t++) padTick(t, 2.5f * 9.80665f);
    for (int k = 0; k < 3; k++) {
        t += 400;
        padTick(t, 2.5f * 9.80665f);
        ASSERT_FALSE(kc.launch_flag) << "stall " << k;
    }
    EXPECT_LT(kc.launch_speed, 2.0f);
}

TEST_F(KinematicChecksTest, Launch_BriefSpike_NoTrigger) {
    // Only 10 samples of high accel -> should NOT trigger launch
    for (int i = 0; i < 10; i++) {
        setMockMillis(i * 2);
        callFlight(0.0f, 25.0f, 0.0f);
    }
    // Drop back below threshold
    for (int i = 0; i < 200; i++) {
        setMockMillis(20 + i * 2);
        callStationary(0.0f, 5.0f);
    }
    EXPECT_FALSE(kc.launch_flag);
}

// ── #258: accel-only launch fallback when the baro is invalid ──

// Baro invalid (dead) -> d_alt_est_ never confirms a climb.  Sustained >3 g for
// more than 250 ms must still latch launch
// so recovery arms (a missed launch = no pyro arming = ballistic).  callFlight's
// last arg is baro_healthy.
// (1 ms a pass, the flight loop's rate: 3.6 g for 250 ms is 6.3 m/s, so the
// fallback comes before the speed primary.  At 2 ms a pass it would not.)
TEST_F(KinematicChecksTest, Launch_DeadBaro_AccelOnlyFallbackFires) {
    for (int i = 0; i < 300; i++) {
        setMockMillis(i);
        // flat altitude (no climb), ~3.5 g, baro UNHEALTHY
        callFlight(0.0f, 35.0f, 0.0f, 0.0f, 0.0f, false, 1.57f, false, false, 0.0f,
                   /*ekf_healthy=*/true, /*baro_healthy=*/false);
    }
    EXPECT_TRUE(kc.launch_flag);
    EXPECT_EQ(kc.launch_path, TR_KinematicChecks::LaunchPath::AccelOnly);
    EXPECT_FALSE(kc.launch_baro_healthy);   // the #258 case: the baro was dead
}

// Baro invalid but only 150 ms of >3 g (< 250) -> fallback must NOT fire.
TEST_F(KinematicChecksTest, Launch_DeadBaro_ShortHighG_NoLaunch) {
    for (int i = 0; i < 150; i++) {
        setMockMillis(i);
        callFlight(0.0f, 35.0f, 0.0f, 0.0f, 0.0f, false, 1.57f, false, false, 0.0f,
                   true, /*baro_healthy=*/false);
    }
    EXPECT_FALSE(kc.launch_flag);
}

// The fallback's threshold is UNINTERRUPTED: a single sample at or below the
// 20 m/s2 reset floor clears both holds.  Since #2157 a single low sample
// does not end the push the primary counts speed over, so 3.6 g for seconds
// with one-sample dips is a launch on speed (the next test); what never adds
// up is an oscillating stimulus (hand motion, a bump), whose slack half lasts
// longer than the push's 20 ms gap.  Here: 200 ms above the bar (5 m/s), then
// 30 ms at rest, for 4 s.
TEST_F(KinematicChecksTest, Launch_DeadBaro_InterruptedHighG_NeverLatches) {
    for (int i = 0; i < 4000; i++) {
        setMockMillis(i);
        const float acc = (i % 230 >= 200) ? 9.81f : 35.0f;
        callFlight(0.0f, acc, 0.0f, 0.0f, 0.0f, false, 1.57f, false, false, 0.0f,
                   true, /*baro_healthy=*/false);
    }
    EXPECT_FALSE(kc.launch_flag);
}

// ...and the same thrust with one-sample dips is a launch, on speed: the
// dips keep the fallback's 250 from ever filling, and 3.6 g gains 10 m/s in
// 0.4 s.  Before #2157 this latched only with a barometric climb.
TEST_F(KinematicChecksTest, Launch_DeadBaro_HighGWithOneSampleDips_LatchesOnSpeed) {
    int latched_ms = -1;
    for (int i = 0; i < 2000 && latched_ms < 0; i++) {
        setMockMillis(i);
        const float acc = (i % 201 == 200) ? 15.0f : 35.0f;
        callFlight(0.0f, acc, 0.0f, 0.0f, 0.0f, false, 1.57f, false, false, 0.0f,
                   true, /*baro_healthy=*/false);
        if (kc.launch_flag) latched_ms = i;
    }
    ASSERT_GE(latched_ms, 0);
    EXPECT_GE(latched_ms, 390);
    EXPECT_LE(latched_ms, 410);
    EXPECT_EQ(kc.launch_path, TR_KinematicChecks::LaunchPath::Speed);
    EXPECT_FALSE(kc.launch_baro_healthy);
}

// Boundary: at 1 ms a pass, 248 ms is still short of the bar, 251 clears it.
TEST_F(KinematicChecksTest, Launch_DeadBaro_FallbackBoundary) {
    for (int i = 0; i < 249; i++) {
        setMockMillis(i);
        callFlight(0.0f, 35.0f, 0.0f, 0.0f, 0.0f, false, 1.57f, false, false, 0.0f,
                   true, /*baro_healthy=*/false);
    }
    EXPECT_FALSE(kc.launch_flag) << "248 ms must not latch";
    for (int i = 249; i < 252; i++) {
        setMockMillis(i);
        callFlight(0.0f, 35.0f, 0.0f, 0.0f, 0.0f, false, 1.57f, false, false, 0.0f,
                   true, /*baro_healthy=*/false);
    }
    EXPECT_TRUE(kc.launch_flag) << "251 ms must latch";
}

// The bars are time, whatever the flight loop's rate (PassHold.h).  A Beetle
// V3's loop makes 420 to 500 passes a second with the navigation filter
// running, where 250 passes were 500 to 590 ms.
TEST_F(KinematicChecksTest, Launch_TheThreeGFallback_IsAQuarterSecond_WhateverTheLoopRate) {
    for (uint32_t rate_hz : {1000u, 957u, 500u, 422u}) {
        kc.reset();
        const uint32_t boost_ms = 1000;
        uint32_t latched_ms = 0;
        for (uint32_t us = 0; us < 3000000 && latched_ms == 0; us += 1000000 / rate_hz) {
            const uint32_t t = us / 1000;
            setMockMillis(t);
            callFlight(0.0f, t < boost_ms ? 9.81f : 35.0f, 0.0f, 0.0f, 0.0f, false, 1.57f, false, false, 0.0f,
                       true, /*baro_healthy=*/false);
            if (kc.launch_flag) latched_ms = t;
        }
        ASSERT_NE(latched_ms, 0u) << rate_hz;
        EXPECT_EQ(kc.launch_path, TR_KinematicChecks::LaunchPath::AccelOnly) << rate_hz;
        const uint32_t pass_ms = 1000 / rate_hz + 1;
        EXPECT_GE(latched_ms - boost_ms, 251 - pass_ms) << rate_hz;
        EXPECT_LE(latched_ms - boost_ms, 251 + pass_ms) << rate_hz;
    }
}

// The primary's own bar: 2 g for 50 ms.  At 20 g the speed is there in 55 ms,
// so the hold is what the latch waits for.
TEST_F(KinematicChecksTest, Launch_HardThrust_LatchesAsSoonAtEveryLoopRate) {
    for (uint32_t rate_hz : {1000u, 957u, 500u, 422u}) {
        kc.reset();
        const uint32_t boost_ms = 1000;
        uint32_t latched_ms = 0;
        for (uint32_t us = 0; us < 3000000 && latched_ms == 0; us += 1000000 / rate_hz) {
            const uint32_t t = us / 1000;
            setMockMillis(t);
            callFlight(0.0f, t < boost_ms ? 9.81f : 300.0f, 0.0f);
            if (kc.launch_flag) latched_ms = t;
        }
        ASSERT_NE(latched_ms, 0u) << rate_hz;
        EXPECT_EQ(kc.launch_path, TR_KinematicChecks::LaunchPath::Speed) << rate_hz;
        const uint32_t pass_ms = 1000 / rate_hz + 1;
        EXPECT_GE(latched_ms - boost_ms, 51 - pass_ms) << rate_hz;
        EXPECT_LE(latched_ms - boost_ms, 51 + pass_ms) << rate_hz;
    }
}

// ── #1102: the fallback is NOT gated on baro health ──
//
// A blocked or taped static port leaves the barometer fresh and in range
// (baro_healthy == true) while indicated altitude never moves.  The old primary
// could not see a climb, and the #258 fallback used to be gated off exactly here,
// so the FC never left PRELAUNCH.  Sustained >3 g must latch regardless, and
// the latch must record that the baro was "healthy" — with its flat rate that
// is the blocked-port signature the INFLIGHT-entry log reports.
TEST_F(KinematicChecksTest, Launch_HealthyFlatBaro_SustainedHighG_AccelOnlyLatches) {
    for (int i = 0; i < 600; i++) {
        setMockMillis(i);
        callFlight(0.0f, 35.0f, 0.0f, 0.0f, 0.0f, false, 1.57f, false, false, 0.0f,
                   true, /*baro_healthy=*/true);
        if (i == 249) EXPECT_FALSE(kc.launch_flag) << "bar is 250 ms, not less";
        if (i == 251) EXPECT_TRUE(kc.launch_flag)  << "must latch as soon as the bar is met";
    }
    EXPECT_TRUE(kc.launch_flag);
    EXPECT_EQ(kc.launch_path, TR_KinematicChecks::LaunchPath::AccelOnly);
    EXPECT_TRUE(kc.launch_baro_healthy);
}

// Ungating the branch must not lower the bar: short high-G with a healthy,
// flat baro still does not launch...
TEST_F(KinematicChecksTest, Launch_HealthyFlatBaro_ShortHighG_NoLaunch) {
    for (int i = 0; i < 150; i++) {
        setMockMillis(i);
        callFlight(0.0f, 35.0f, 0.0f, 0.0f, 0.0f, false, 1.57f, false, false, 0.0f,
                   true, /*baro_healthy=*/true);
    }
    EXPECT_FALSE(kc.launch_flag);
}

// ...nor does an oscillating stimulus (the handling case), however long it
// goes on: the reset floor still clears the fallback's hold, and the 30 ms
// at rest ends each push at 5 m/s.
TEST_F(KinematicChecksTest, Launch_HealthyFlatBaro_InterruptedHighG_NeverLatches) {
    for (int i = 0; i < 4000; i++) {
        setMockMillis(i);
        const float acc = (i % 230 >= 200) ? 9.81f : 35.0f;
        callFlight(0.0f, acc, 0.0f, 0.0f, 0.0f, false, 1.57f, false, false, 0.0f,
                   true, /*baro_healthy=*/true);
    }
    EXPECT_FALSE(kc.launch_flag);
}

// A low-thrust motor behind a blocked port: 2.5 g, under the fallback's 3 g
// bar, with a barometer that never moves.  Before #2157 this flight was not
// detected at all (the old primary needed the climb, the fallback 3 g), so no
// drogue and no main.  The speed primary needs neither: 10 m/s at 658 ms.
TEST_F(KinematicChecksTest, Launch_HealthyFlatBaro_BelowFallbackBar_LatchesOnSpeed) {
    int latched_ms = -1;
    for (int i = 0; i < 1200 && latched_ms < 0; i++) {
        setMockMillis(i);
        callFlight(0.0f, 25.0f, 0.0f, 0.0f, 0.0f, false, 1.57f, false, false, 0.0f,
                   true, /*baro_healthy=*/true);
        if (kc.launch_flag) latched_ms = i;
    }
    ASSERT_GE(latched_ms, 0);
    EXPECT_GE(latched_ms, 650);
    EXPECT_LE(latched_ms, 670);
    EXPECT_EQ(kc.launch_path, TR_KinematicChecks::LaunchPath::Speed);
    EXPECT_TRUE(kc.launch_baro_healthy);
}

// #1102 on real data.  The noisiest logged boost (2026-05-17 Rolly Polly
// 54 mm: +/-300 m/s2 of motor vibration about the thrust level, gyro driven
// into garbage) with the barometer replaced by a healthy-but-flat one, i.e. a
// taped static port.  One sample per flight-loop tick, the FC's own channel
// pick, generated by Data_Analysis/analyze_launch_fallback.py.  Before #2157
// only the 3 g fallback could call this flight, at +300 ms; the speed primary
// calls it at +146 ms, well inside the 873 ms burn and not before the 50
// samples at 2 g.
TEST_F(KinematicChecksTest, Launch_RealBoost_BlockedPort_LatchesOnSpeedInsideTheBurn) {
    int latched_at = -1;
    for (int i = 0; i < kBoost20260517Rp54_n; i++) {
        setMockMillis(kBoost20260517Rp54_t_ms[i]);
        callFlight(0.0f, kBoost20260517Rp54_accel[i], 0.0f, 0.0f, 0.0f, false, 1.57f,
                   false, false, 0.0f, true, /*baro_healthy=*/true);
        if (kc.launch_flag && latched_at < 0) latched_at = i;
    }
    ASSERT_GE(latched_at, 0) << "a real boost with a blocked port must still latch";
    const int ms_after_ignition = (int)kBoost20260517Rp54_t_ms[latched_at]
                                - (int)kBoost20260517Rp54_t_ms[kBoost20260517Rp54_boost0];
    EXPECT_GE(ms_after_ignition, 50);    // never before the 50 samples
    EXPECT_LE(ms_after_ignition, 250);   // corpus replay measured +146 ms; burnout is +873
    EXPECT_EQ(kc.launch_path, TR_KinematicChecks::LaunchPath::Speed);
    EXPECT_TRUE(kc.launch_baro_healthy);
    EXPECT_GT(kc.launch_speed, 10.0f);
}

// The same flight as flown: real accel AND the real barometer.  The barometer
// is not in the launch test any more (#2157), so the latch must come on the
// very same tick as with the port blocked.
TEST_F(KinematicChecksTest, Launch_RealBoost_AsFlown_SameTickAsWithThePortBlocked) {
    int latched_at = -1;
    for (int i = 0; i < kBoost20260517Rp54_n; i++) {
        setMockMillis(kBoost20260517Rp54_t_ms[i]);
        float pos[3] = {0, 0, 0}, vel[3] = {0, 0, 0};
        kc.kinematicChecks(kBoost20260517Rp54_palt[i], kBoost20260517Rp54_accel[i], pos, vel, 0.0f,
                           kBoost20260517Rp54_baro_new[i] != 0);
        if (kc.launch_flag && latched_at < 0) latched_at = i;
    }
    ASSERT_GE(latched_at, 0);
    EXPECT_EQ(kc.launch_path, TR_KinematicChecks::LaunchPath::Speed);
    EXPECT_TRUE(kc.launch_baro_healthy);

    TR_KinematicChecks blocked;
    int blocked_at = -1;
    for (int i = 0; i < kBoost20260517Rp54_n && blocked_at < 0; i++) {
        setMockMillis(kBoost20260517Rp54_t_ms[i]);
        float pos[3] = {0, 0, 0}, vel[3] = {0, 0, 0};
        blocked.kinematicChecks(0.0f, kBoost20260517Rp54_accel[i], pos, vel, 0.0f,
                                kBoost20260517Rp54_baro_new[i] != 0);
        if (blocked.launch_flag) blocked_at = i;
    }
    EXPECT_EQ(latched_at, blocked_at);
    const int ms_after_ignition = (int)kBoost20260517Rp54_t_ms[latched_at]
                                - (int)kBoost20260517Rp54_t_ms[kBoost20260517Rp54_boost0];
    EXPECT_LT(ms_after_ignition, 250) << "the FC's own flag rose at +96 ms on this flight, under the old rule";
}

// ── #1730: launchCounting(), which holds the FC's Out Computer poll ──

TEST_F(KinematicChecksTest, LaunchCounting_FalseAtRest) {
    for (int i = 0; i < 200; i++) {
        setMockMillis(i);
        callStationary(0.0f, 9.81f);
        ASSERT_FALSE(kc.launchCounting()) << "tick " << i;
    }
}

// A bump counts while it lasts and for the push's gap after it (#2157: 20 ms
// under the push bar ends the push), then no more.
TEST_F(KinematicChecksTest, LaunchCounting_ABumpCountsWhileItLastsAndForTheGap) {
    for (int i = 0; i < 10; i++) {
        setMockMillis(i);
        callFlight(0.0f, 25.0f, 0.0f);
        EXPECT_TRUE(kc.launchCounting()) << "tick " << i;
    }
    for (int i = 10; i < 30; i++) {        // 20 ms at rest: still inside the gap
        setMockMillis(i);
        callStationary(0.0f, 9.81f);
        EXPECT_TRUE(kc.launchCounting()) << "tick " << i;
    }
    setMockMillis(30);                     // the 21st: the push is over
    callStationary(0.0f, 9.81f);
    EXPECT_FALSE(kc.launchCounting());
    EXPECT_FALSE(kc.launch_flag);
}


// ── #1108: baro-only fallback when the IMU is stale or absent ──
//
// Every latch above sits inside `acc_mag > 20`, and the FC passes 0 for a
// stale IMU, so an IMU that died on the pad made INFLIGHT unreachable while
// the barometer recorded the whole flight.  A sustained filtered climb, well
// off the pad and still rising across the run, must latch on its own — but
// ONLY with the IMU unusable (see the constant's comment: a barometric false
// launch is not contained the way an accel one is).

// Helper: a dead-IMU tick with the given pressure altitude.
#define DEAD_IMU_TICK(alt) \
    callFlight((alt), 0.0f, 0.0f, 0.0f, 0.0f, false, 1.57f, false, false, 0.0f, \
               true, /*baro_healthy=*/true, /*imu_healthy=*/false)

// A 20 m/s climb with no IMU: latches after the altitude bar (15 m) plus the
// 250-tick run, and records the baro-only path.
TEST_F(KinematicChecksTest, Launch_DeadIMU_SustainedClimb_BaroOnlyLatches) {
    int latched_at = -1;
    for (int i = 0; i < 3000; i++) {
        setMockMillis(i);
        DEAD_IMU_TICK(20.0f * i * 1e-3f);
        if (kc.launch_flag && latched_at < 0) latched_at = i;
    }
    ASSERT_GE(latched_at, 0);
    // 15 m at 20 m/s is 750 ms; the run then needs 250 more, plus filter lag.
    EXPECT_GE(latched_at, 1000);
    EXPECT_LE(latched_at, 1200);
    EXPECT_EQ(kc.launch_path, TR_KinematicChecks::LaunchPath::BaroOnly);
    EXPECT_TRUE(kc.launch_baro_healthy);
}

// ...at the same time on a slow loop: the run is 250 ms, not 250 passes.
TEST_F(KinematicChecksTest, Launch_DeadIMU_SustainedClimb_SameTimeAtEveryLoopRate) {
    uint32_t at_1khz = 0;
    for (uint32_t rate_hz : {1000u, 957u, 500u, 422u}) {
        kc.reset();
        uint32_t latched_ms = 0;
        for (uint32_t us = 0; us < 3000000 && latched_ms == 0; us += 1000000 / rate_hz) {
            setMockMillis(us / 1000);
            DEAD_IMU_TICK(20.0f * us * 1e-6f);
            if (kc.launch_flag) latched_ms = us / 1000;
        }
        ASSERT_NE(latched_ms, 0u) << rate_hz;
        EXPECT_EQ(kc.launch_path, TR_KinematicChecks::LaunchPath::BaroOnly) << rate_hz;
        if (rate_hz == 1000) at_1khz = latched_ms;
        EXPECT_NEAR((double)latched_ms, (double)at_1khz, 25.0) << rate_hz;
    }
}

// A lift, stairs or a car on a grade: 3 m/s for 20 s reaches 60 m and never
// launches, because the rate bar is 10 m/s.
TEST_F(KinematicChecksTest, Launch_DeadIMU_LiftSpeedClimb_NoLaunch) {
    for (int i = 0; i < 20000; i++) {
        setMockMillis(i);
        DEAD_IMU_TICK(3.0f * i * 1e-3f);
    }
    EXPECT_FALSE(kc.launch_flag);
}

// Fast but shallow: 20 m/s up to 12 m, then flat.  Never above the 15 m bar
// while climbing, so no run ever starts.
TEST_F(KinematicChecksTest, Launch_DeadIMU_ShallowClimb_NoLaunch) {
    for (int i = 0; i < 5000; i++) {
        setMockMillis(i);
        const float alt = i < 600 ? 20.0f * i * 1e-3f : 12.0f;
        DEAD_IMU_TICK(alt);
    }
    EXPECT_FALSE(kc.launch_flag);
}

// A pressure step (a door, HVAC, an ejection-charge ground test in the bay):
// 30 m in one sample, held for a second, then back.  The rate gate rejects
// the step, then accepts it after MAX_CONSEC_BARO_REJECTS, and the filter's
// rate and altitude both swing while it converges — but the raw reading sits
// flat at 30 m, so the gain term refuses the run.  Tested at both signs.
TEST_F(KinematicChecksTest, Launch_DeadIMU_PressureStep_NoLaunch) {
    for (int i = 0; i < 4000; i++) {
        setMockMillis(i);
        const float alt = (i >= 1000 && i < 2000) ? 30.0f : 0.0f;
        DEAD_IMU_TICK(alt);
    }
    EXPECT_FALSE(kc.launch_flag);
    kc.reset();
    for (int i = 0; i < 4000; i++) {
        setMockMillis(i);
        const float alt = (i >= 1000 && i < 2000) ? 8.0f : 0.0f;
        DEAD_IMU_TICK(alt);
    }
    EXPECT_FALSE(kc.launch_flag);
}

// The rate gate's step floor: a vented bay's static port passes the airflow's
// pressure noise, 1-1.7 m rms per sample at 70-100 m/s (BARC 2026-10-24), and
// at the BMP585's 2 ms spacing the 300 m/s rate alone trips on 0.6 m.  ±2 m
// noise about a level altitude must be kept: the rate alone dropped every
// sample on the far side of the first one it accepted, so the filter sat on
// +2 m instead of averaging.
TEST_F(KinematicChecksTest, BaroGate_StaticPortNoiseInsideTheStepFloor_IsKept) {
    for (int i = 0; i < 2000; i++) {
        setMockMillis(i * 2);
        callStationary(100.0f + ((i & 1) ? -2.0f : 2.0f));
    }
    EXPECT_NEAR(kc.alt_est, 100.0f, 0.5f);
}

// ...while a spike past the floor, faster than the rate, is still dropped:
// a single 6 m sample in 2 ms does not reach the filter.
TEST_F(KinematicChecksTest, BaroGate_SpikePastTheStepFloor_IsDropped) {
    for (int i = 0; i < 1000; i++) {
        setMockMillis(i * 2);
        callStationary(100.0f);
    }
    const float before = kc.alt_est;
    setMockMillis(2000);
    callStationary(106.0f);
    EXPECT_NEAR(kc.alt_est, before, 0.05f);
    // A real 4 m step inside the floor is taken at once.
    setMockMillis(2002);
    callStationary(104.0f);
    EXPECT_GT(kc.alt_est, before + 0.05f);
}

// The gate: a working IMU that shows no boost vetoes the barometer.  Same
// 20 m/s climb, IMU fresh at 1 g — the car-window case — must NOT launch.
TEST_F(KinematicChecksTest, Launch_HealthyIMU_ClimbAlone_NoLaunch) {
    for (int i = 0; i < 3000; i++) {
        setMockMillis(i);
        callFlight(20.0f * i * 1e-3f, 9.81f, 0.0f, 0.0f, 0.0f, false, 1.57f, false, false, 0.0f,
                   true, /*baro_healthy=*/true, /*imu_healthy=*/true);
    }
    EXPECT_FALSE(kc.launch_flag);
}

// #1108 on real data, PRELAUNCH case (datum frozen on the pad): the 2026-05-17
// 54 mm boost with the IMU replaced by a dead one.  The real barometer trace
// must latch the baro-only path inside the log, well after the 15 m bar.
TEST_F(KinematicChecksTest, Launch_RealBoost_DeadIMU_BaroOnlyLatches) {
    int latched_at = -1;
    for (int i = 0; i < kBoost20260517Rp54_n; i++) {
        setMockMillis(kBoost20260517Rp54_t_ms[i]);
        float pos[3] = {0, 0, 0}, vel[3] = {0, 0, 0};
        kc.kinematicChecks(kBoost20260517Rp54_palt[i], 0.0f, pos, vel, 0.0f,
                           kBoost20260517Rp54_baro_new[i] != 0, 0.0f, false, 1.57f, false, false,
                           0.0f, true, /*baro_healthy=*/true, /*imu_healthy=*/false);
        if (kc.launch_flag && latched_at < 0) latched_at = i;
    }
    ASSERT_GE(latched_at, 0) << "a real boost with a dead IMU must still latch";
    const int ms_after_ignition = (int)kBoost20260517Rp54_t_ms[latched_at]
                                - (int)kBoost20260517Rp54_t_ms[kBoost20260517Rp54_boost0];
    EXPECT_GE(ms_after_ignition, 500);    // never before the vehicle is well off the pad
    EXPECT_LE(ms_after_ignition, 1300);   // corpus replay: see the constant's comment
    EXPECT_EQ(kc.launch_path, TR_KinematicChecks::LaunchPath::BaroOnly);
}

// #1108 on real data, READY case: the datum re-seeds from every sample the way
// INITIALIZATION / READY do, through GroundRefFreeze, exactly as main.cpp does
// it.  The freeze must catch the climb early, roll the datum back to the pad,
// and the baro-only path must then latch off a datum that is within a couple
// of metres of the true pad pressure.
TEST_F(KinematicChecksTest, Launch_RealBoost_DeadIMU_FromReady_DatumHeldThenBaroOnlyLatches) {
    GroundRefFreeze::State gr;
    float ref = kBoost20260517Rp54_p_pa[0];
    int latched_at = -1, held_at = -1;
    for (int i = 0; i < kBoost20260517Rp54_n; i++) {
        setMockMillis(kBoost20260517Rp54_t_ms[i]);
        if (!kc.launch_flag) {
            switch (GroundRefFreeze::step(gr, kBoost20260517Rp54_t_ms[i] * 1000u, kBoost20260517Rp54_p_pa[i])) {
                case GroundRefFreeze::Verdict::Track:      ref = kBoost20260517Rp54_p_pa[i]; break;
                case GroundRefFreeze::Verdict::FreezeEdge: ref = gr.rollback_pa; if (held_at < 0) held_at = i; break;
                case GroundRefFreeze::Verdict::Frozen:     break;
            }
        }
        const float palt = 44330.0f * (1.0f - powf(kBoost20260517Rp54_p_pa[i] / ref, 1.0f / 5.255f));
        float pos[3] = {0, 0, 0}, vel[3] = {0, 0, 0};
        kc.kinematicChecks(palt, 0.0f, pos, vel, 0.0f,
                           kBoost20260517Rp54_baro_new[i] != 0, 0.0f, false, 1.57f, false, false,
                           0.0f, true, /*baro_healthy=*/true, /*imu_healthy=*/false);
        if (kc.launch_flag && latched_at < 0) latched_at = i;
    }
    ASSERT_GE(held_at, 0) << "the datum must be held during the boost";
    ASSERT_GE(latched_at, 0) << "a launch from READY with a dead IMU must still latch";
    const int t0 = (int)kBoost20260517Rp54_t_ms[kBoost20260517Rp54_boost0];
    EXPECT_LE((int)kBoost20260517Rp54_t_ms[held_at] - t0, 600) << "held late";
    EXPECT_GE(latched_at, held_at);
    EXPECT_EQ(kc.launch_path, TR_KinematicChecks::LaunchPath::BaroOnly);
    // datum error vs the pad mean, in metres
    const float datum_err_m = 44330.0f * (1.0f - powf(ref / kBoost20260517Rp54_p_ref, 1.0f / 5.255f));
    EXPECT_LT(fabsf(datum_err_m), 3.0f) << "datum drifted " << datum_err_m << " m";
}

TEST_F(KinematicChecksTest, MaxAltitude_SpikeRejection) {
    // Per #142, max_altitude tracks the KF-smoothed altitude (alt_est)
    // rather than the raw pressure_altitude so individual noise spikes
    // can't ratchet the running max above the true climb.  This test
    // verifies both: (a) a single huge spike does not drag max with it,
    // and (b) max still rises when the smoothed altitude rises.
    //
    // The KF takes a few samples to converge, so we feed a short ramp
    // up to ~100m before the spike to seed the filter.

    // Seed the filter at ~100m altitude (held steady — converges fast).
    for (int i = 0; i < 60; i++) {
        setMockMillis(i * 2);
        callFlight(100.0f, 5.0f, 0.0f);
    }
    EXPECT_NEAR(kc.max_altitude, 100.0f, 2.0f);
    const float max_before_spike = kc.max_altitude;

    // Single 400m upward spike — the KF damps it heavily and the
    // window-reject backstop catches whatever leaks through.
    setMockMillis(122);
    callFlight(500.0f, 5.0f, 0.0f);
    EXPECT_LT(kc.max_altitude - max_before_spike, 50.0f)
        << "single spike ratcheted max_altitude by "
        << (kc.max_altitude - max_before_spike) << " m";

    // A sustained rise to ~120m must still update max.  Feed enough
    // samples for the KF to recover from the prior spike (d_alt_est_
    // overshoots, then KF reels alt_est back to truth).  We accept a
    // small overshoot in the upper bound because the spike injected a
    // transient into the rate estimate — what matters is the order of
    // magnitude, not exact equality with 120m.
    for (int i = 0; i < 60; i++) {
        setMockMillis(124 + i * 2);
        callFlight(120.0f, 5.0f, 0.0f);
    }
    EXPECT_GT(kc.max_altitude, 115.0f);
    EXPECT_LT(kc.max_altitude, 135.0f);
}

// ---------------------------------------------------------------------------
// #2157: evidence of flight (flown_flag).  The pitch and GNSS apogee tests
// cast no vote until the barometer or the IMU has shown the rocket flying.
// ---------------------------------------------------------------------------

// The chain read from the code: a launch call on the ground, then the rocket
// held nose-down (burnout, and the pitch test) and lowered at 2 m/s under a
// receiver that sees it (the GNSS test).  By sensor the IMU and GNSS were a
// quorum, with the barometer at rest outvoted.  Ten seconds of it must not
// call apogee, and neither test may so much as count.
TEST_F(KinematicChecksTest, Apogee_FalseLaunch_NoseDownAndLowered_BySensor_NoApogee) {
    int t = falseLaunchBySensor();
    ASSERT_TRUE(kc.launch_flag);
    ASSERT_FALSE(kc.flown_flag);
    for (int k = 0; k < 10000; k++, t++) {
        sensorTick(t, 9.81f, 0.5f, 0.5f, -1.2f, -1.0f, /*burnout*/ true,
                   /*new_gps*/ (k % 100) == 0, -2.0f);
        ASSERT_FALSE(kc.apogee_flag) << "apogee called on the ground at " << k << " ms";
        ASSERT_FALSE(kc.pitch_apogee_flag) << k;
        ASSERT_FALSE(kc.gps_apogee_flag) << k;
    }
    EXPECT_FALSE(kc.flown_flag);
    EXPECT_FALSE(kc.apogee_single_sensor_flag);
}

// The same on the vote by filter, for the callers that still use it: there
// pitch and GNSS were two of four voters, and two was the quorum.
TEST_F(KinematicChecksTest, Apogee_FalseLaunch_NoseDownAndLowered_ByFilter_NoApogee) {
    int t = 0;
    for (; t < 300; t++) padTick(t, 6.0f * 9.80665f);
    ASSERT_TRUE(kc.launch_flag);
    for (int k = 0; k < 10000; k++, t++) {
        setMockMillis((uint32_t)t);
        callFlight(0.5f, 9.81f, -1.2f, 0.0f, 0.0f, /*new_gps*/ (k % 100) == 0,
                   /*pitch*/ -1.0f, /*burnout*/ true, false, /*gps_vel_u*/ -2.0f);
        ASSERT_FALSE(kc.apogee_flag) << "apogee called on the ground at " << k << " ms";
        ASSERT_FALSE(kc.pitch_apogee_flag) << k;
        ASSERT_FALSE(kc.gps_apogee_flag) << k;
    }
    EXPECT_FALSE(kc.flown_flag);
}

// The IMU's own height drifts on the ground: through 15 m in 20-60 s of a
// false flight.  Height alone is therefore not evidence.  Here it drifts to
// 30 m at 1.5 m/s and then sinks, so the IMU's velocity test passes (as it
// always could); GNSS, still without its evidence, does not join it.
TEST_F(KinematicChecksTest, Apogee_FalseLaunch_ImuHeightDriftAlone_IsNotEvidence) {
    int t = falseLaunchBySensor();
    ASSERT_TRUE(kc.launch_flag);
    for (int k = 0; k < 20000; k++, t++) {
        sensorTick(t, 9.81f, 0.5f, 0.0015f * k, 1.5f, -1.0f, true, (k % 100) == 0, -2.0f);
        ASSERT_FALSE(kc.apogee_flag) << k;
    }
    for (int k = 0; k < 5000; k++, t++) {
        sensorTick(t, 9.81f, 0.5f, 30.0f - 0.001f * k, -1.0f, -1.0f, true, (k % 100) == 0, -2.0f);
        ASSERT_FALSE(kc.apogee_flag) << k;
    }
    EXPECT_FALSE(kc.flown_flag);
    EXPECT_TRUE(kc.vel_u_apogee_flag) << "the drifted height does pass the velocity test: the IMU alone";
    EXPECT_FALSE(kc.gps_apogee_flag);
}

// A real flight with a blocked static port: the barometer healthy and flat,
// so the IMU is the only evidence there is.  It comes in the boost (15 m and
// 10 m/s together), before burnout, and at the top pitch and GNSS call
// apogee as they did before.
TEST_F(KinematicChecksTest, Apogee_BlockedPort_ImuEvidenceInTheBoost_PitchAndGnssStillCall) {
    int t = 0;
    int flown_at = -1;
    // Boost: 10 g for 1 s.  The IMU's own estimate follows it.
    for (; t < 1000; t++) {
        const float v = 88.0f * t * 1e-3f, h = 44.0f * t * t * 1e-6f;
        sensorTick(t, 100.0f, 0.0f, h, v, 1.5f, /*burnout*/ false);
        if (kc.flown_flag && flown_at < 0) flown_at = t;
    }
    ASSERT_TRUE(kc.launch_flag);
    ASSERT_GE(flown_at, 0) << "no evidence of flight in a 10 g boost";
    EXPECT_GE(flown_at, 580);   // 15 m at 584 ms (51 m/s by then)
    EXPECT_LE(flown_at, 600);
    // Coast up for 8 s, burnout seen, GNSS reading the climb.
    for (int k = 0; k < 8000; k++, t++) {
        sensorTick(t, 2.0f, 0.0f, 44.0f + 0.04f * k, 40.0f - 0.005f * k, 1.4f, true, (k % 100) == 0, 30.0f);
        ASSERT_FALSE(kc.apogee_flag) << "apogee called in the coast at " << k;
    }
    // Over the top: nose down, GNSS reading a descent of 3 m/s.
    int called_after = -1;
    for (int k = 0; k < 3000 && called_after < 0; k++, t++) {
        sensorTick(t, 2.0f, 0.0f, 360.0f, 0.5f, -0.5f, true, (k % 100) == 0, -3.0f);
        if (kc.apogee_flag) called_after = k;
    }
    ASSERT_GE(called_after, 0) << "pitch and GNSS no longer call apogee behind a blocked port";
    EXPECT_LE(called_after, 500);   // four fixes at 10 Hz
    EXPECT_TRUE(kc.pitch_apogee_flag);
    EXPECT_TRUE(kc.gps_apogee_flag);
    EXPECT_FALSE(kc.alt_apogee_flag);
    EXPECT_FALSE(kc.apogee_single_sensor_flag);
}

// The IMU's evidence needs the estimate healthy: one that is not levelled
// says 15 m and 10 m/s of nothing.
TEST_F(KinematicChecksTest, FlightEvidence_AnUnhealthyImuEstimateIsNone) {
    int t = falseLaunchBySensor();
    for (int k = 0; k < 2000; k++, t++)
        sensorTick(t, 9.81f, 0.0f, 300.0f, 80.0f, 1.5f, false, false, 0.0f, /*imu_ok*/ false);
    EXPECT_FALSE(kc.flown_flag);
}

// The barometer's evidence is 15 m held for a quarter second.  Its filtered
// altitude is taken over 15 m and back inside that (a pressure transient),
// which is none; then over 15 m to stay, which is.  The IMU estimate is
// unhealthy throughout, so the barometer is the only witness.
TEST_F(KinematicChecksTest, FlightEvidence_BarometerNeeds15mForAQuarterSecond) {
    int t = falseLaunchBySensor();
    ASSERT_TRUE(kc.launch_flag);
    // Up to 16.2 m at 30 m/s and straight back down: 80 ms over the bar as
    // read, more as filtered (the filter overshoots the corner).
    int above_ms = 0;
    for (int k = 0; k < 2500; k++, t++) {
        const float down = 16.2f - 0.03f * (k - 540);
        const float alt = k < 540 ? 0.03f * k : (down > 0.0f ? down : 0.0f);
        sensorTick(t, 9.81f, alt, 0.0f, 0.0f, 1.5f, false, false, 0.0f, /*imu_ok*/ false);
        if (kc.alt_est > 15.0f) above_ms++;
    }
    RecordProperty("filtered_ms_above_15m", above_ms);
    ASSERT_GT(above_ms, 60) << "the filter never went over the bar: the stimulus proves nothing";
    ASSERT_LT(above_ms, 240) << "the filter stayed over the bar: the stimulus proves nothing";
    EXPECT_FALSE(kc.flown_flag) << "a transient of " << above_ms << " ms was taken for flight";
    // Now a climb that stays up: evidence a quarter second after 15 m.
    int crossed = -1, flown_at = -1;
    for (int k = 0; k < 3000 && flown_at < 0; k++, t++) {
        sensorTick(t, 9.81f, 0.03f * k, 0.0f, 0.0f, 1.5f, /*burnout*/ false, false, 0.0f, false);
        if (kc.alt_est > 15.0f && crossed < 0) crossed = k;
        if (kc.flown_flag) flown_at = k;
    }
    ASSERT_GE(crossed, 0);
    ASSERT_GE(flown_at, 0) << "a barometer above 15 m was never taken for flight";
    EXPECT_GE(flown_at - crossed, 249);
    EXPECT_LE(flown_at - crossed, 252);
}

// ...and only a healthy barometer's.
TEST_F(KinematicChecksTest, FlightEvidence_AnUnhealthyBarometerIsNone) {
    int t = falseLaunchBySensor();
    for (int k = 0; k < 3000; k++, t++)
        sensorTick(t, 9.81f, 0.03f * k, 0.0f, 0.0f, 1.5f, false, false, 0.0f, /*imu_ok*/ false,
                   /*baro_healthy*/ false);
    EXPECT_FALSE(kc.flown_flag);
}

// A flight restored after a reboot brings its evidence with it, when it had
// any: a snapshot above 15 m, or past apogee.  One from a false flight on the
// bench (the 2026-12-27 finding: the reboot came back in flight) has none.
TEST_F(KinematicChecksTest, FlightEvidence_RestoredWithTheFlight) {
    kc.restoreFlightMaxima(3.0f, 2.0f, false);
    EXPECT_FALSE(kc.flown_flag) << "3 m is a bench, not a flight";
    kc.restoreFlightMaxima(NAN, NAN, false);
    EXPECT_FALSE(kc.flown_flag);
    kc.restoreFlightMaxima(120.0f, 60.0f, false);
    EXPECT_TRUE(kc.flown_flag);

    TR_KinematicChecks past;
    past.restoreFlightMaxima(0.0f, 0.0f, /*past_apogee*/ true);
    EXPECT_TRUE(past.flown_flag);
}

// By filter the evidence is the filter's height, in the boost; reset() takes
// it away with everything else.
TEST_F(KinematicChecksTest, FlightEvidence_ByFilterInTheBoost_AndClearedByReset) {
    EXPECT_FALSE(kc.flown_flag);
    launch();                       // climbs to 39.5 m, burnout never passed
    EXPECT_TRUE(kc.flown_flag);
    kc.reset();
    EXPECT_FALSE(kc.flown_flag);
}

// The apogee and landing tests below launch the detector first, with a 10 g
// boost: 2 g held for the 50 samples and 10 m/s counted by 112 ms (#2157).
// Before that the preambles were 2.5 g for 160 ms with a climbing barometer,
// which was a launch under the old primary and is 2.4 m/s under this one.

TEST_F(KinematicChecksTest, Apogee_VoteGatedOnBurnout) {
    // The 4-test apogee VOTE is gated on burnout_detected.  With burnout never
    // latched, a descent too shallow to trip the (burnout-independent, #556)
    // baro backstop must NOT declare apogee.  The backstop's own dead-IMU path
    // is covered by Apogee_DeadIMUInBoost_BaroBackstopStillFires below.
    for (int i = 0; i < 80; i++) {
        setMockMillis(i * 2);
        callFlight(float(i), 100.0f, 10.0f);
    }
    ASSERT_TRUE(kc.launch_flag);

    // Genuine but shallow descent (~15 m) from the ~79 m launch peak, burnout
    // NOT detected.  vel/pitch here would satisfy the vote had burnout latched.
    for (int i = 0; i < 50; i++) {
        setMockMillis(160 + i * 2);
        callFlight(79.0f - i * 0.3f, 5.0f, -10.0f, 0.0f, 0.0f, false, -0.2f, /*burnout*/false);
    }
    // Guard: confirm the descent stayed within APOGEE_BACKSTOP_DROP_M (30 m), so
    // the assertion below tests the burnout gate — not an insufficient descent.
    EXPECT_LT(kc.max_altitude - kc.alt_est, 30.0f);
    EXPECT_FALSE(kc.apogee_flag) << "vote is burnout-gated; a sub-backstop descent must not fire";
}

TEST_F(KinematicChecksTest, Apogee_DeadIMUInBoost_BaroBackstopStillFires) {
    // #556 regression: if the IMU dies during boost, burnout_detected never
    // latches (it only latches from a fresh-IMU accel sample).  Before the fix
    // the whole apogee block — including the baro-only Layer-2 backstop that is
    // documented to survive a dead IMU — was nested under the burnout gate, so
    // apogee was never declared and drogue/main never fired (ballistic).  This
    // mirrors Apogee_EKFUnhealthy_BaroBackstopFires but with burnout==false
    // (dead IMU) rather than a merely-unhealthy EKF: the backstop must still fire.
    kc.launch_flag = true;

    // Seed the baro KF at a 140 m apogee, then pin the running peak.  burnout is
    // NEVER set (the IMU stopped producing fresh samples during boost).
    for (int i = 0; i < 250; i++) {
        setMockMillis(i * 2);
        callFlight(140.0f, 9.81f, 0.0f, 0.0f, 0.0f, false, 1.0f, /*burnout*/false);
    }
    ASSERT_GT(kc.alt_est, 130.0f);
    ASSERT_FALSE(kc.apogee_flag) << "no apogee at the top of coast";
    kc.max_altitude = 140.0f;

    // Descend ~0.5 m/call (inside the baro rate-gate), burnout still FALSE AND
    // baro_locked_out=TRUE.  This is the exact dead-IMU failure mode found on the
    // bench (2026-07-21): a dead IMU freezes the EKF velocity, so the transonic
    // mach lockout latches true and never releases (it clears only below
    // BARO_MACH_LOCKOUT_OFF) — which vetoed the backstop and left the vehicle
    // ballistic.  The backstop must NOT be gated on the lockout and must fire
    // anyway.  Stays silent until > 30 m below the peak, then latches.  The
    // IMU is reported unhealthy, as it is when it has died: with a healthy IMU
    // the backstop waits for burnout and the lockout's end (the V10 pre-flight
    // review's tests below).  The descent starts past the altitude filter's
    // first second, as in flight, where the filter starts on the pad (#1754:
    // the stale-IMU backstop waits out a filter that has just started).
    uint32_t t = 1100;
    float alt = 140.0f;
    bool fired_too_high = false;
    for (int i = 0; i < 160; i++, t += 2) {
        alt -= 0.5f;
        setMockMillis(t);
        callFlight(alt, 5.0f, -10.0f, 0.0f, 0.0f, false, -0.5f,
                   /*burnout*/false, /*baro_lockout*/true, 0.0f,
                   /*ekf_healthy*/false, /*baro_healthy*/true, /*imu_healthy*/false);
        if (kc.apogee_flag && (140.0f - kc.alt_est) < 28.0f) fired_too_high = true;
    }
    EXPECT_TRUE(kc.apogee_flag)
        << "baro backstop must declare apogee without burnout (dead-IMU boost dropout, #556)";
    EXPECT_TRUE(kc.apogee_backstop_flag)
        << "Layer-2 backstop should be the firing path";
    EXPECT_FALSE(fired_too_high)
        << "backstop must not fire < 30 m below the peak";
}

TEST_F(KinematicChecksTest, Apogee_WithBurnout_DetectsApogee) {
    // Force launch
    for (int i = 0; i < 80; i++) {
        setMockMillis(i * 2);
        callFlight(float(i), 100.0f, 10.0f);
    }
    ASSERT_TRUE(kc.launch_flag);

    // Ascending phase
    for (int i = 0; i < 50; i++) {
        setMockMillis(160 + i * 2);
        callFlight(80.0f + i, 5.0f, 10.0f, 0.0f, 0.0f, false, 1.0f, true);
    }

    // Descending with burnout detected
    for (int i = 0; i < 50; i++) {
        setMockMillis(260 + i * 2);
        float alt = 130.0f - i * 2;
        // EKF velocity negative, altitude decreasing, pitch below horizontal
        callFlight(alt, 5.0f, -10.0f, 0.0f, alt, true, -0.2f, true);
    }
    EXPECT_TRUE(kc.apogee_flag);
}

// #1731: the mag-cal launch failsafe enters INFLIGHT once the barometer has
// shown 30 m of climb for a second, with the detector skipped until then (and
// reset at MAG_CAL_START).  On a short burn the motor is out by then, and in a
// coast under 2 g neither launch path (>20 m/s^2 for 50 passes, >3 g for
// 250 ms) ever latches: no launch_flag, so no apogee vote and no backstop, and
// no drogue or main.  The failsafe latches launch_flag itself, as the reboot
// restore does; the same coast then calls apogee on the way down.
TEST_F(KinematicChecksTest, Launch_LatchedByTheCaller_GentleCoast_StillCallsApogee) {
    for (bool caller_latches : {false, true}) {
        SCOPED_TRACE(caller_latches ? "failsafe latches launch_flag" : "before #1731");
        kc.reset();
        if (caller_latches) kc.launch_flag = true;
        // Coasting up from +30 m, 1.5 g of drag, burnout already latched.
        for (int i = 0; i < 80; i++) {
            setMockMillis(i * 2);
            callFlight(30.0f + i, 1.5f * 9.81f, 10.0f, 0.0f, 0.0f, false, 1.0f, /*burnout*/true);
        }
        for (int i = 0; i < 50; i++) {
            setMockMillis(160 + i * 2);
            callFlight(110.0f + i, 1.0f * 9.81f, 10.0f, 0.0f, 0.0f, false, 1.0f, /*burnout*/true);
        }
        // Over the top and down.
        for (int i = 0; i < 50; i++) {
            setMockMillis(260 + i * 2);
            const float alt = 160.0f - i * 2;
            callFlight(alt, 0.5f * 9.81f, -10.0f, 0.0f, alt, true, -0.2f, /*burnout*/true);
        }
        EXPECT_EQ(kc.launch_flag, caller_latches) << "the detector never latches in this coast";
        EXPECT_EQ(kc.apogee_flag, caller_latches);
    }
}

// #262: GPS is now a voter (re-enabled after the GNSS dynamic-model fix), but a
// single concurring sensor must still never fire the master — the floor-of-2
// quorum holds.  Drive ONLY GPS descending (others say still-ascending): the
// flag is computed, but apogee must not latch on one voter.
TEST_F(KinematicChecksTest, Apogee_GPSAlone_BelowQuorumFloor) {
    for (int i = 0; i < 80; i++) {           // launch
        setMockMillis(i * 2);
        callFlight(0.5f * i, 100.0f, 10.0f);
    }
    ASSERT_TRUE(kc.launch_flag);

    for (int i = 0; i < 60; i++) {
        setMockMillis(200 + i * 2);
        callFlight(/*alt*/100.0f + i, /*acc*/5.0f, /*vel_u*/10.0f, /*roll*/0.0f,
                   /*gps_alt*/0.0f, /*new_gps*/true, /*pitch*/1.0f, /*burnout*/true,
                   /*baro_lockout*/false, /*gps_vel_u*/-10.0f);
    }
    EXPECT_TRUE(kc.gps_apogee_flag)  << "GPS apogee flag should be computed";
    EXPECT_FALSE(kc.apogee_flag)     << "one voter (GPS) must not meet the 2-concurring floor";
}

// #262: N-2-when-N>3 quorum.  With all four voters available, exactly TWO
// concurring must fire (== the old 2-of-3) — NOT three.  Isolate the quorum
// arithmetic with deterministic voters: vel (EKF v<0) and GPS (Doppler descent)
// pass; pitch is held nose-up and baro is held at constant altitude (so it is
// AVAILABLE — not locked, healthy — but never < peak-5, so it does not pass).
// Under the old strict N-1 this 2-of-4 would have demanded a 3rd voter.
TEST_F(KinematicChecksTest, Apogee_N2Quorum_TwoOfFourFires) {
    for (int i = 0; i < 80; i++) {           // launch
        setMockMillis(i * 2);
        callFlight(0.5f * i, 100.0f, 10.0f);
    }
    ASSERT_TRUE(kc.launch_flag);
    for (int i = 0; i < 60; i++) {
        setMockMillis(200 + i * 2);
        callFlight(/*alt*/100.0f /*constant → baro available, not passing*/, 5.0f,
                   /*vel_u*/-10.0f /*descending → vel passes*/, 0.0f,
                   /*gps_alt*/100.0f, /*new_gps*/true,
                   /*pitch*/1.0f /*nose-up → NOT passing*/, /*burnout*/true,
                   /*baro_lockout*/false, /*gps_vel_u*/-10.0f /*GPS passes*/);
    }
    EXPECT_TRUE(kc.vel_u_apogee_flag);
    EXPECT_TRUE(kc.gps_apogee_flag);
    EXPECT_FALSE(kc.alt_apogee_flag) << "constant-alt baro is available but must not pass";
    EXPECT_FALSE(kc.pitch_apogee_flag);
    EXPECT_TRUE(kc.apogee_flag) << "2 of 4 concurring must fire under N-2 (would need 3 under N-1)";
}

// Baro settle window after burnout (7/05 V2 F1 flight). At thrust tail-off the
// bay pressure snaps back from its boost-suction offset: indicated altitude
// fell 15 m in 0.25 s while the rocket climbed at 46 m/s — which satisfies the
// baro apogee test (alt < ratcheted max − 5) the instant its burnout gate
// opens.  The baro voter must stay silent through BARO_BURNOUT_SETTLE_MS, then
// work normally on the real descent.
TEST_F(KinematicChecksTest, Apogee_BurnoutBaroTransient_NoVoteInSettleWindow) {
    for (int i = 0; i < 80; i++) {           // launch, climbing to ~40 m indicated
        setMockMillis(i * 2);
        callFlight(0.5f * i, 100.0f, 45.0f);
    }
    ASSERT_TRUE(kc.launch_flag);

    // Burnout at t=160 ms: indicated altitude dives 40 → 22 m over 250 ms
    // while EKF velocity says +45 m/s (still climbing hard).  Nose-up, no GPS.
    for (int i = 0; i < 25; i++) {
        setMockMillis(160 + i * 10);
        callFlight(40.0f - 0.72f * i, 2.0f, 45.0f, 0.0f, 0.0f, false,
                   /*pitch*/1.0f, /*burnout*/true);
        EXPECT_FALSE(kc.alt_apogee_flag)
            << "baro must not vote during the post-burnout settle window (i=" << i << ")";
    }
    EXPECT_FALSE(kc.apogee_flag);

    // Recovery + continued climb through the rest of the settle window.
    for (int i = 0; i < 80; i++) {
        setMockMillis(410 + i * 10);
        callFlight(25.0f + 1.0f * i, 2.0f, 30.0f, 0.0f, 0.0f, false, 1.0f, true);
    }
    EXPECT_FALSE(kc.alt_apogee_flag);

    // Well past the window (t≈1.2 s+ after burnout): genuine descent from the
    // peak — the baro voter must work normally again.
    for (int i = 0; i < 60; i++) {
        setMockMillis(1210 + i * 10);
        callFlight(105.0f - 2.0f * i, 2.0f, -10.0f, 0.0f, 0.0f, false, 1.0f, true);
    }
    EXPECT_TRUE(kc.alt_apogee_flag) << "baro voter must recover after the settle window";
}

// #262 CORE: during mach-lockout (baro excluded) a single EKF-voter fault would
// sink the old 2-of-2 {vel,pitch}.  With GPS restored as a non-EKF voter the
// vote becomes 2-of-3 {vel,gps,pitch}, so pitch+GPS carry it.  Here EKF velocity
// is faulted (reads +5 while truly descending), pitch + GPS agree on descent.
TEST_F(KinematicChecksTest, Apogee_GPSRescuesMachLockout_OneEKFFault) {
    for (int i = 0; i < 80; i++) {           // launch
        setMockMillis(i * 2);
        callFlight(0.5f * i, 100.0f, 10.0f);
    }
    ASSERT_TRUE(kc.launch_flag);
    for (int i = 0; i < 60; i++) {           // mach-locked descent, faulted vel
        setMockMillis(200 + i * 2);
        callFlight(/*alt*/100.0f, 5.0f, /*vel_u*/+5.0f /*FAULT: says ascending*/,
                   0.0f, /*gps_alt*/100.0f, /*new_gps*/true,
                   /*pitch*/-0.5f /*descending*/, /*burnout*/true,
                   /*baro_lockout*/true, /*gps_vel_u*/-10.0f /*descending*/);
    }
    EXPECT_FALSE(kc.vel_u_apogee_flag) << "faulted EKF velocity must not pass";
    EXPECT_TRUE(kc.gps_apogee_flag);
    EXPECT_TRUE(kc.pitch_apogee_flag);
    EXPECT_TRUE(kc.apogee_flag) << "GPS+pitch (2-of-3) must carry during lockout (#262)";
}

// Companion: identical lockout + faulted-vel scenario but with NO GPS fix — the
// vote falls back to 2-of-2 {vel,pitch} and CANNOT fire (the pre-#262 failure).
TEST_F(KinematicChecksTest, Apogee_MachLockout_OneEKFFault_NoGPS_DoesNotFire) {
    for (int i = 0; i < 80; i++) {           // launch
        setMockMillis(i * 2);
        callFlight(0.5f * i, 100.0f, 10.0f);
    }
    ASSERT_TRUE(kc.launch_flag);
    for (int i = 0; i < 60; i++) {           // same as above, but new_gps=false
        setMockMillis(200 + i * 2);
        callFlight(/*alt*/100.0f, 5.0f, /*vel_u*/+5.0f, 0.0f, /*gps_alt*/0.0f,
                   /*new_gps*/false, /*pitch*/-0.5f, /*burnout*/true,
                   /*baro_lockout*/true, /*gps_vel_u*/0.0f);
    }
    EXPECT_TRUE(kc.pitch_apogee_flag);
    EXPECT_FALSE(kc.apogee_flag) << "without GPS, lockout+vel-fault leaves 1-of-2 — no fire";
}

// GnssAscentGate: until GNSS is admitted it is not a voter.  Same lockout +
// faulted-velocity scenario as the #262 rescue above, where GPS + pitch carry
// it — here GPS is held out, so it must not.  Rolly Polly III's receiver read
// -38 m/s while the rocket climbed at 60, 1-2 s after burnout (#242).
TEST_F(KinematicChecksTest, Apogee_GnssNotAdmitted_DoesNotVote) {
    for (int i = 0; i < 80; i++) {           // launch
        setMockMillis(i * 2);
        callFlight(0.5f * i, 100.0f, 10.0f);
    }
    ASSERT_TRUE(kc.launch_flag);
    for (int i = 0; i < 60; i++) {
        setMockMillis(200 + i * 2);
        callFlight(/*alt*/100.0f, 5.0f, /*vel_u*/+5.0f, 0.0f, /*gps_alt*/100.0f,
                   /*new_gps*/true, /*pitch*/-0.5f, /*burnout*/true,
                   /*baro_lockout*/true, /*gps_vel_u*/-10.0f, true, true, true,
                   /*gnss_may_vote*/false);
    }
    EXPECT_FALSE(kc.gps_apogee_flag) << "a held-out receiver must not even accumulate";
    EXPECT_TRUE(kc.pitch_apogee_flag);
    EXPECT_FALSE(kc.apogee_flag) << "held-out GNSS must not make pitch a 2-of-2";
}

// ...and its history does not vote the moment it is admitted: the counter was
// held at zero, so it has to earn GPS_APOGEE_COUNT_HI (4) descending fixes.
TEST_F(KinematicChecksTest, Apogee_GnssAdmission_StartsFromZero) {
    for (int i = 0; i < 80; i++) {
        setMockMillis(i * 2);
        callFlight(0.5f * i, 100.0f, 10.0f);
    }
    ASSERT_TRUE(kc.launch_flag);
    uint32_t t = 200;
    for (int i = 0; i < 40; i++, t += 2) {   // held out, descending fixes
        setMockMillis(t);
        callFlight(100.0f, 5.0f, +5.0f, 0.0f, 100.0f, true, 1.0f, true, false,
                   -10.0f, true, true, true, /*gnss_may_vote*/false);
    }
    ASSERT_FALSE(kc.gps_apogee_flag);
    for (int i = 0; i < 3; i++, t += 2) {    // admitted: three fixes are not enough
        setMockMillis(t);
        callFlight(100.0f, 5.0f, +5.0f, 0.0f, 100.0f, true, 1.0f, true, false,
                   -10.0f, true, true, true, /*gnss_may_vote*/true);
    }
    EXPECT_FALSE(kc.gps_apogee_flag);
    setMockMillis(t);
    callFlight(100.0f, 5.0f, +5.0f, 0.0f, 100.0f, true, 1.0f, true, false,
               -10.0f, true, true, true, /*gnss_may_vote*/true);
    EXPECT_TRUE(kc.gps_apogee_flag) << "the fourth descending fix after admission";
}

// #262 freshness gate: a GPS apogee flag latched from earlier fixes must NOT
// keep voting once the fix goes stale (> GPS_APOGEE_FRESH_MS).  Phase 1 latches
// gps_apogee_flag (pitch not yet passing → no fire).  Phase 2 stops GPS updates
// and lets the clock pass the freshness window while pitch starts passing: GPS
// is now stale, so the vote is only {vel,pitch}=1 and must not fire.
TEST_F(KinematicChecksTest, Apogee_StaleGPS_DoesNotVote) {
    for (int i = 0; i < 80; i++) {           // launch
        setMockMillis(i * 2);
        callFlight(0.5f * i, 100.0f, 10.0f);
    }
    ASSERT_TRUE(kc.launch_flag);
    int t = 200;
    for (int i = 0; i < 40; i++) {           // Phase 1: latch GPS (pitch nose-up)
        setMockMillis(t); t += 2;
        callFlight(/*alt*/100.0f, 5.0f, /*vel_u*/+5.0f, 0.0f, /*gps_alt*/100.0f,
                   /*new_gps*/true, /*pitch*/1.0f, /*burnout*/true,
                   /*baro_lockout*/true, /*gps_vel_u*/-10.0f);
    }
    ASSERT_TRUE(kc.gps_apogee_flag);
    ASSERT_FALSE(kc.apogee_flag);
    // Phase 2: no more GPS; jump past the freshness window; pitch now passes.
    t += 700;                                 // > GPS_APOGEE_FRESH_MS (500) since last fix
    for (int i = 0; i < 40; i++) {
        setMockMillis(t); t += 2;
        callFlight(/*alt*/100.0f, 5.0f, /*vel_u*/+5.0f, 0.0f, /*gps_alt*/0.0f,
                   /*new_gps*/false, /*pitch*/-0.5f /*now descending*/, /*burnout*/true,
                   /*baro_lockout*/true, /*gps_vel_u*/0.0f);
    }
    EXPECT_TRUE(kc.pitch_apogee_flag);
    EXPECT_FALSE(kc.apogee_flag) << "stale GPS must not count — only pitch passes (1-of-2)";
}

TEST_F(KinematicChecksTest, Landing_StableAlt) {
    // Force launch and establish max_altitude > 15m
    for (int i = 0; i < 80; i++) {
        setMockMillis(i * 2);
        callFlight(float(i), 100.0f, 10.0f);
    }
    ASSERT_TRUE(kc.launch_flag);
    ASSERT_GT(kc.max_altitude, 15.0f);

    // Landing voting is gated on apogee_flag (#166) — set it the same
    // way Landing_FastPath_ImpactTriggers does.
    kc.apogee_flag = true;

    // Now simulate landed: alt < 50, stable, low roll rate, accel ~1g.
    // Voting needs the slow detectors to accumulate over ~4 s.
    for (int second = 0; second < 7; second++) {
        uint32_t base = 1000 + second * 1000;
        // Call many times within each second (landing_check_dt = 1000ms)
        for (int i = 0; i < 50; i++) {
            setMockMillis(base + i * 2);
            callFlight(5.0f, 9.81f, 0.0f, 0.1f); // stable at 5m, low roll rate
        }
    }
    EXPECT_TRUE(kc.alt_landed_flag);
}

TEST_F(KinematicChecksTest, Landing_NotPremature) {
    // If max_altitude was never > 15m, landing should NOT trigger
    for (int second = 0; second < 10; second++) {
        uint32_t base = second * 1000;
        for (int i = 0; i < 50; i++) {
            setMockMillis(base + i * 2);
            callFlight(5.0f, 9.81f, 0.0f, 0.1f);
        }
    }
    EXPECT_FALSE(kc.alt_landed_flag); // max_altitude < 15
}

// ── #1153 item 2: the reboot-recovery seed ──────────────────────────────────
//
// Reboot recovery does not replay the flight through kinematicChecks(); it
// seeds the object directly from the snapshot — launch_flag, the maxima
// (#1154 item 9) and, since #1153 item 2, the master apogee_flag — and leaves
// the sub-flags fresh, as enterInflight() does.  These pin what the seeded
// object then does with this boot's data, and what the un-seeded one (the
// restore before #1153) could not do.

TEST_F(KinematicChecksTest, Recovery_SeededPastApogee_TouchdownLatchesLanded) {
    // A snapshot from past apogee: launch latched, apogee latched, the
    // flight's maximum restored.
    kc.launch_flag  = true;
    kc.apogee_flag  = true;
    kc.max_altitude = 500.0f;

    // Touchdown on the pad's reference: 5 m, stable, ~1 g, quiet.  The slow
    // vote needs ~4 s of 1 Hz ticks.
    for (int second = 0; second < 7; second++) {
        uint32_t base = 1000 + second * 1000;
        for (int i = 0; i < 50; i++) {
            setMockMillis(base + i * 2);
            callFlight(5.0f, 9.81f, 0.0f, 0.1f);
        }
    }
    EXPECT_TRUE(kc.alt_landed_flag);
}

TEST_F(KinematicChecksTest, Recovery_ApogeeNotSeeded_TouchdownNeverLatches) {
    // The restore before #1153 item 2: launch and the maximum came back,
    // apogee did not.  The same touchdown trace gives the apogee vote nothing
    // to work on — the velocity and baro voters both need alt_est above 15 m,
    // and so does the Layer-2 backstop — so every landing detector stays
    // gated shut, however long the vehicle sits there.  Such a flight ended
    // only through the #1176 refutation or the 10-minute flight timeout.
    kc.launch_flag  = true;
    kc.max_altitude = 500.0f;

    for (int second = 0; second < 40; second++) {
        uint32_t base = 1000 + second * 1000;
        for (int i = 0; i < 50; i++) {
            setMockMillis(base + i * 2);
            callFlight(5.0f, 9.81f, 0.0f, 0.1f, /*gps_alt=*/0.0f, /*new_gps=*/false,
                       /*pitch_rad=*/1.57f, /*burnout=*/true);
        }
    }
    EXPECT_FALSE(kc.apogee_flag);
    EXPECT_TRUE(kc.baro_stable_flag) << "the mandatory voter had the evidence";
    EXPECT_FALSE(kc.alt_landed_flag) << "but the vote is gated on apogee_flag";
}

TEST_F(KinematicChecksTest, Recovery_SeededPastApogee_QuiescenceCanLatch) {
    // RecoveryArmGate documents that a restored flight's fresh
    // TR_KinematicChecks could never latch quiescent_flag, and carries its own
    // stillness accumulator because of it.  With the apogee seed a flight
    // restored from past apogee can — the shipped refutation source works
    // again.  Off the pad reference (a different field), so baro_stable
    // cannot carry the vote and quiescence is the only route.
    kc.launch_flag  = true;
    kc.apogee_flag  = true;
    kc.max_altitude = 500.0f;

    for (int second = 0; second < 40; second++) {
        for (int i = 0; i < 50; i++) {
            setMockMillis(1000 + second * 1000 + i * 2);
            callFlight(120.0f, 9.80665f, 0.0f, 0.0f);
        }
    }
    EXPECT_FALSE(kc.baro_stable_flag) << "120 m is outside the pad band";
    EXPECT_TRUE(kc.quiescent_flag);
    EXPECT_TRUE(kc.alt_landed_flag);
}

TEST_F(KinematicChecksTest, Recovery_SeededBeforeApogee_QuiescenceStillCannotLatch) {
    // A boost or coast reboot restores launch but no apogee, and a board that
    // then sits still on a bench has no descent to re-derive one from.  This
    // is the case RecoveryArmGate's own accumulator still exists for.
    kc.launch_flag = true;

    for (int second = 0; second < 40; second++) {
        for (int i = 0; i < 50; i++) {
            setMockMillis(1000 + second * 1000 + i * 2);
            callFlight(0.0f, 9.80665f, 0.0f, 0.0f, /*gps_alt=*/0.0f, /*new_gps=*/false,
                       /*pitch_rad=*/1.57f, /*burnout=*/true);
        }
    }
    EXPECT_FALSE(kc.apogee_flag);
    EXPECT_FALSE(kc.quiescent_flag);
    EXPECT_FALSE(kc.alt_landed_flag);
}

// #1754: an FC reboot in the boost or coast restores the flight from a
// snapshot taken just before the reset. The restore used to seed max_altitude
// from it; the snapshot's altitude is behind the climb, so the 50 m spike
// window refused every reading of the rest of the climb, and the barometer's
// apogee vote and backstop -- which measure the drop from max_altitude -- came
// on the descent, back near the snapshot's altitude. After a restore the
// InertialVertical voters are not flying (only enterInflight launches them) and
// the filter casts no vote, so the barometer decides, alone or with GNSS.
namespace {

struct RestoredCoast {
    // Drag-free coast from the restore: 400 m, 80 m/s up (apogee 726.2 m at
    // t = 8.155 s after the restore). The snapshot was taken at 300 m.
    static constexpr float kH0 = 400.0f, kV0 = 80.0f, kG = 9.80665f;
    static float alt(float t) { return kH0 + kV0 * t - 0.5f * kG * t * t; }
    static float vel(float t) { return kV0 - kG * t; }
    static float apogeeT() { return kV0 / kG; }
    static float apogeeH() { return alt(apogeeT()); }
};

struct CallResult { bool called = false; float t = 0.0f; float alt = 0.0f; bool backstop = false; };
// The first pass after the restore: a bad reading, or none.
struct First { float error_m = 0.0f; bool no_reading = false; };

} // namespace

class KinematicRestoreTest : public KinematicChecksTest {
protected:
    // One pass as the flight loop makes it after a restore: the vote by
    // sensor with the inertial voters not flying, burnout restored, the
    // barometer healthy, GNSS (when given) at 10 Hz and admitted.
    void pass(float t_s, bool with_gnss, float baro_error_m = 0.0f, bool new_baro = true,
              bool imu_healthy = true) {
        const float alt = RestoredCoast::alt(t_s);
        float pos[3] = {0, 0, alt};
        float vel[3] = {0, 0, RestoredCoast::vel(t_s)};
        TR_KinematicChecks::InertialVote iv;
        iv.in_use = true;
        iv.healthy = false;
        const uint32_t ms = static_cast<uint32_t>(t_s * 1000.0f + 0.5f);
        const bool new_gps = with_gnss && (ms % 100U == 0U);
        kc.kinematicChecks(new_baro ? alt + baro_error_m : 0.0f, 3.0f, pos, vel, 0.0f, new_baro,
                           alt, new_gps, /*pitch*/ 1.0f, /*burnout*/ true, /*baro_lockout*/ false,
                           RestoredCoast::vel(t_s), /*ekf_healthy*/ true, /*baro_healthy*/ true,
                           imu_healthy, /*gnss_may_vote*/ true,
                           /*baro_reading_fresh*/ true, &iv);
    }
    // `first` shapes the first pass after the restore: a bad reading, or none.
    CallResult fly(bool with_gnss, First first = {}, bool imu_healthy = true) {
        CallResult r;
        for (uint32_t ms = 0; ms <= 20000U; ms += 2U) {
            setMockMillis(5000U + ms);
            const float t = ms / 1000.0f;
            if (ms == 0U) pass(t, with_gnss, first.error_m, !first.no_reading, imu_healthy);
            else          pass(t, with_gnss, 0.0f, true, imu_healthy);
            if (kc.apogee_flag) {
                r.called = true; r.t = t; r.alt = RestoredCoast::alt(t);
                r.backstop = kc.apogee_backstop_flag;
                break;
            }
        }
        return r;
    }
};

TEST_F(KinematicRestoreTest, BeforeApogee_BarometerAlone_CallsApogeeNearThePeak) {
    kc.launch_flag = true;                                   // as the restore sets it
    kc.restoreFlightMaxima(300.0f, 120.0f, /*past_apogee=*/false);
    EXPECT_EQ(kc.max_altitude, 0.0f) << "not seeded before apogee";

    const CallResult r = fly(/*with_gnss=*/false);
    ASSERT_TRUE(r.called);
    EXPECT_TRUE(r.backstop) << "the barometer alone calls by its backstop";
    EXPECT_GT(r.t, RestoredCoast::apogeeT());
    EXPECT_LT(r.t - RestoredCoast::apogeeT(), 3.5f) << "called " << r.t << " s, apogee "
                                                    << RestoredCoast::apogeeT() << " s";
    EXPECT_LT(RestoredCoast::apogeeH() - r.alt, 45.0f);
}

TEST_F(KinematicRestoreTest, BeforeApogee_BarometerAndGnss_VoteNearThePeak) {
    kc.launch_flag = true;
    kc.restoreFlightMaxima(300.0f, 120.0f, /*past_apogee=*/false);

    const CallResult r = fly(/*with_gnss=*/true);
    ASSERT_TRUE(r.called);
    EXPECT_FALSE(r.backstop) << "two sensors: the vote calls";
    EXPECT_LT(r.t - RestoredCoast::apogeeT(), 2.0f);
    EXPECT_LT(RestoredCoast::apogeeH() - r.alt, 20.0f);
}

TEST_F(KinematicRestoreTest, BeforeApogee_ABadLowFirstReading_StillCallsNearThePeak) {
    // The rate gate takes the first reading unchecked and then refuses the
    // next ten good ones against it; the eleventh pulls the filter most of
    // the way up in one step. The maximum follows the filter while it settles.
    for (float err : {-55.0f, -80.0f, -200.0f}) {
        kc.reset();
        kc.launch_flag = true;
        kc.restoreFlightMaxima(300.0f, 120.0f, /*past_apogee=*/false);
        const CallResult r = fly(/*with_gnss=*/false, First{err, false});
        ASSERT_TRUE(r.called) << err;
        EXPECT_LT(r.t - RestoredCoast::apogeeT(), 3.5f) << "first reading " << err << " m";
        EXPECT_LT(RestoredCoast::apogeeH() - r.alt, 45.0f) << "first reading " << err << " m";
    }
}

TEST_F(KinematicRestoreTest, BeforeApogee_ABadHighFirstReading_DoesNotCallInTheClimb) {
    // With the IMU stale after the reboot the backstop is not gated on
    // burnout; a maximum left at a high first reading would let it fire while
    // the filter pulls back down to the climbing rocket. Kilometres high, the
    // filter is still falling when the follow window closes; the stale-IMU
    // backstop then waits for the filter's first second.
    for (float err : {40.0f, 150.0f, 10000.0f, 30000.0f}) {
        kc.reset();
        kc.launch_flag = true;
        kc.restoreFlightMaxima(300.0f, 120.0f, /*past_apogee=*/false);
        const CallResult r = fly(/*with_gnss=*/false, First{err, false}, /*imu_healthy=*/false);
        ASSERT_TRUE(r.called) << err;
        EXPECT_GT(r.t, RestoredCoast::apogeeT()) << "called climbing, first reading +" << err << " m";
        EXPECT_LT(RestoredCoast::apogeeH() - r.alt, 45.0f) << "first reading +" << err << " m";
    }
}

TEST_F(KinematicRestoreTest, BeforeApogee_AFirstPassWithNoReading_StillCallsNearThePeak) {
    kc.launch_flag = true;
    kc.restoreFlightMaxima(300.0f, 120.0f, /*past_apogee=*/false);
    const CallResult r = fly(/*with_gnss=*/false, First{0.0f, /*no_reading=*/true});
    ASSERT_TRUE(r.called);
    EXPECT_LT(r.t - RestoredCoast::apogeeT(), 3.5f);
    EXPECT_LT(RestoredCoast::apogeeH() - r.alt, 45.0f);
}

TEST_F(KinematicRestoreTest, TheOldSeedBeforeApogee_CalledApogeeOnTheDescent) {
    // Why the restore must not seed before apogee: a seeded maximum is
    // outside the follow window (that is for an unseeded start), so the 50 m
    // window holds it at the snapshot's 300 m through the whole climb.
    kc.launch_flag = true;
    kc.restoreFlightMaxima(300.0f, 120.0f, /*past_apogee=*/true);
    ASSERT_EQ(kc.max_altitude, 300.0f);

    const CallResult r = fly(/*with_gnss=*/false);
    ASSERT_TRUE(r.called);
    EXPECT_GT(RestoredCoast::apogeeH() - r.alt, 300.0f)
        << "the seeded maximum stalls the barometer until the descent";
    EXPECT_LT(RestoredCoast::vel(r.t), -70.0f);
}

TEST_F(KinematicRestoreTest, PastApogee_TheRunningMaximumIsTheSnapshots) {
    kc.launch_flag = true;
    kc.apogee_flag = true;
    kc.restoreFlightMaxima(800.0f, 150.0f, /*past_apogee=*/true);
    EXPECT_EQ(kc.max_altitude, 800.0f);
    EXPECT_EQ(kc.maxAltitudeReported(), 800.0f);
    EXPECT_EQ(kc.max_speed, 150.0f);
}

TEST_F(KinematicRestoreTest, BeforeApogee_TheReportedMaximumKeepsTheSnapshotUntilPassed) {
    // #1154 item 9 still holds: the flight's reported maximum never drops
    // below the snapshot's.
    kc.launch_flag = true;
    kc.restoreFlightMaxima(300.0f, 120.0f, /*past_apogee=*/false);
    EXPECT_EQ(kc.maxAltitudeReported(), 300.0f);
    EXPECT_EQ(kc.max_speed, 120.0f);

    setMockMillis(1000);
    callFlight(250.0f, 3.0f, 10.0f);             // a first reading below it
    EXPECT_EQ(kc.max_altitude, 250.0f);
    EXPECT_EQ(kc.maxAltitudeReported(), 300.0f);

    for (int i = 1; i <= 2000; i++) {            // climb 0.2 m a pass to 650 m
        setMockMillis(1000 + i * 2);
        callFlight(250.0f + 0.2f * i, 3.0f, 10.0f);
    }
    EXPECT_GT(kc.max_altitude, 640.0f) << "the running maximum follows the climb";
    EXPECT_EQ(kc.maxAltitudeReported(), kc.max_altitude);
}

TEST_F(KinematicRestoreTest, ANanSnapshotIsIgnored) {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    kc.restoreFlightMaxima(nan, nan, /*past_apogee=*/true);
    EXPECT_EQ(kc.max_altitude, 0.0f);
    EXPECT_EQ(kc.maxAltitudeReported(), 0.0f);
    EXPECT_EQ(kc.max_speed, 0.0f);
}

TEST_F(KinematicRestoreTest, ResetClearsTheRestoredMaximum) {
    kc.restoreFlightMaxima(300.0f, 120.0f, /*past_apogee=*/false);
    kc.reset();
    EXPECT_EQ(kc.maxAltitudeReported(), 0.0f);
}

TEST_F(KinematicChecksTest, AltKF_StartsOnTheFirstRealReading) {
    // #1754: a pass with no barometer reading used to start the filter at 0.
    // After a reboot at 1000 m its climb back outran the 50 m window, leaving
    // max_altitude short of the rocket.
    kc.launch_flag = true;
    setMockMillis(1000);
    callStationary(/*alt=*/0.0f, 9.81f, /*new_baro=*/false);
    EXPECT_FALSE(kc.alt_est > 0.0f);

    setMockMillis(1002);
    callStationary(1000.0f, 9.81f, /*new_baro=*/true);
    EXPECT_FLOAT_EQ(kc.alt_est, 1000.0f) << "started on the reading, not pulled up from 0";
    EXPECT_FLOAT_EQ(kc.max_altitude, 1000.0f);

    for (int i = 1; i <= 500; i++) {             // climb 0.5 m a pass
        setMockMillis(1002 + i * 2);
        callStationary(1000.0f + 0.5f * i, 9.81f, true);
    }
    EXPECT_GT(kc.max_altitude, 1200.0f) << "and the maximum follows the climb";
}

// V10 pre-flight review: above about 10.4 km the barometer reads under its
// 25 kPa floor and baro_healthy goes false, but it still reads.  A steady
// drogue descent passes both quiescence IMU gates up there; only the altitude
// test stops the count from calling LANDED in the air (and safing the main).
namespace {
void driftDownQuietly(TR_KinematicChecks& kc, bool baro_reading_fresh, int seconds)
{
    float alt = 14000.0f;
    for (int second = 0; second < seconds; second++) {
        for (int i = 0; i < 50; i++) {
            setMockMillis(1000 + second * 1000 + i * 2);
            alt -= 0.4f;                                    // 20 m/s under the drogue
            float pos[3] = {0, 0, alt};
            float vel[3] = {0, 0, -20.0f};
            kc.kinematicChecks(alt, 9.80665f, pos, vel, 0.0f, true, 0.0f, false,
                               -1.0f, true, false, 0.0f, true,
                               /*baro_healthy*/false, /*imu_healthy*/true, true,
                               baro_reading_fresh);
        }
    }
}
}  // namespace

TEST_F(KinematicChecksTest, Quiescence_AboveTheBarometersRange_KeepsTheAltitudeTest) {
    kc.launch_flag = true;
    kc.apogee_flag = true;
    driftDownQuietly(kc, /*baro_reading_fresh*/true, 90);
    EXPECT_FALSE(kc.quiescent_flag) << "the barometer still reads the descent";
    EXPECT_FALSE(kc.alt_landed_flag);
}

TEST_F(KinematicChecksTest, Quiescence_DeadBarometer_StillLands) {
    // #824's case unchanged: with no reading at all the IMU decides.
    kc.launch_flag = true;
    kc.apogee_flag = true;
    driftDownQuietly(kc, /*baro_reading_fresh*/false, 40);
    EXPECT_TRUE(kc.quiescent_flag);
}

TEST_F(KinematicChecksTest, AltKF_ConvergesToMeasurement) {
    // Feed constant altitude measurements
    for (int i = 0; i < 500; i++) {
        setMockMillis(i * 2);
        callStationary(100.0f, 9.81f);
    }
    EXPECT_NEAR(kc.alt_est, 100.0f, 1.0f);
}

TEST_F(KinematicChecksTest, AltKF_TracksRamp) {
    // Feed linearly increasing altitude
    for (int i = 0; i < 500; i++) {
        setMockMillis(i * 2);
        float alt = float(i) * 0.1f; // 50 m/s altitude rate
        callStationary(alt, 9.81f);
    }
    // The filtered rate should be positive
    EXPECT_GT(kc.d_alt_est_, 0.0f);
}

TEST_F(KinematicChecksTest, Reset_ClearsAll) {
    // Force launch
    for (int i = 0; i < 80; i++) {
        setMockMillis(i * 2);
        callFlight(float(i), 100.0f, 10.0f);
    }
    ASSERT_TRUE(kc.launch_flag);

    kc.reset();

    EXPECT_FALSE(kc.launch_flag);
    EXPECT_EQ(kc.launch_path, TR_KinematicChecks::LaunchPath::None);
    EXPECT_FALSE(kc.launch_baro_healthy);
    EXPECT_FALSE(kc.alt_landed_flag);
    EXPECT_FALSE(kc.alt_apogee_flag);
    EXPECT_FALSE(kc.vel_u_apogee_flag);
    EXPECT_FALSE(kc.gps_apogee_flag);
    EXPECT_FALSE(kc.pitch_apogee_flag);
    EXPECT_FALSE(kc.apogee_flag);
    EXPECT_FALSE(kc.apogee_backstop_flag);
    EXPECT_FLOAT_EQ(kc.max_altitude, 0.0f);
    EXPECT_FLOAT_EQ(kc.max_speed, 0.0f);
}

// ── Tests for issue #113: relaxed gyro threshold + impact fast path ──

TEST_F(KinematicChecksTest, Landing_RollRate15dps_StillPasses) {
    // The relaxed 20 dps threshold accepts steady 15 dps wobble (e.g. wind
    // on a landed rocket). Old 2 dps threshold would fail this case.
    for (int i = 0; i < 80; i++) {
        setMockMillis(i * 2);
        callFlight(float(i), 100.0f, 10.0f);
    }
    ASSERT_TRUE(kc.launch_flag);
    ASSERT_GT(kc.max_altitude, 15.0f);

    // Landing voting is gated on apogee_flag (#166).
    kc.apogee_flag = true;

    for (int second = 0; second < 7; second++) {
        uint32_t base = 1000 + second * 1000;
        for (int i = 0; i < 50; i++) {
            setMockMillis(base + i * 2);
            callFlight(5.0f, 9.81f, 0.0f, 15.0f);
        }
    }
    EXPECT_TRUE(kc.alt_landed_flag);
}

TEST_F(KinematicChecksTest, Landing_RollRate25dps_GyroNotQuiet) {
    // 25 dps exceeds the 20 dps threshold: gyro_quiet stays down.  This test
    // once asserted no landing, which held only because no apogee was ever
    // declared -- the baro rate gate dropped its 1 m per 2 ms climb until the
    // 5 m step floor.  The vote is N-1 of N (#113): with baro_stable and
    // accel_1g passing, a 25 dps roll alone does not hold off the landing.
    for (int i = 0; i < 80; i++) {
        setMockMillis(i * 2);
        callFlight(float(i), 100.0f, 10.0f);
    }
    ASSERT_TRUE(kc.launch_flag);

    // Landing voting is gated on apogee_flag (#166).
    kc.apogee_flag = true;

    for (int second = 0; second < 7; second++) {
        uint32_t base = 1000 + second * 1000;
        for (int i = 0; i < 50; i++) {
            setMockMillis(base + i * 2);
            callFlight(5.0f, 9.81f, 0.0f, 25.0f);
        }
    }
    EXPECT_FALSE(kc.gyro_quiet_flag);
}

// The fast-path tests below set apogee by hand.  Since #1103 the impact gate
// also demands that the barometer has SEEN the flight (max_altitude > 15 m),
// so each one states that precondition explicitly; the blocked-port tests
// further down are the ones that leave it unmet.
TEST_F(KinematicChecksTest, Landing_FastPath_ImpactTriggers) {
    // apogee + has flown + low altitude + >15g for 5 ms unbroken -> landed
    kc.apogee_flag = true;
    kc.max_altitude = 100.0f;
    for (int i = 0; i < 10; i++) {
        setMockMillis(1000 + i);
        callFlight(5.0f, 200.0f, -10.0f, 0.0f);  // ~20g, 5m alt
    }
    EXPECT_TRUE(kc.alt_landed_flag);
}

// A 10 ms impact is taken at every loop rate, and one reading over the bar at
// none, though on a slow loop that one pass is a good part of the 5 ms.
TEST_F(KinematicChecksTest, Landing_FastPath_NeedsMoreThanOneReading_AtEveryLoopRate) {
    for (uint32_t rate_hz : {1000u, 957u, 500u, 422u, 150u}) {
        for (bool one_reading : {false, true}) {
            if (rate_hz == 150 && !one_reading) continue;   // 10 ms is one pass there
            kc.reset();
            kc.apogee_flag = true;
            kc.max_altitude = 100.0f;
            int over = 0;
            for (uint32_t us = 1000000; us < 1300000; us += 1000000 / rate_hz) {
                const uint32_t t = us / 1000;
                setMockMillis(t);
                const bool hit = t >= 1200 && (one_reading ? over == 0 : t < 1210);
                over += hit;
                callFlight(5.0f, hit ? 200.0f : 9.81f, -10.0f, 0.0f);
            }
            EXPECT_EQ(kc.impact_flag, !one_reading) << rate_hz << " passes a second, " << over << " over the bar";
        }
    }
}

TEST_F(KinematicChecksTest, Landing_FastPath_GatedOnApogee) {
    // Same impact-magnitude accel pre-apogee -> NO trigger (e.g. boost spike)
    for (int i = 0; i < 50; i++) {
        setMockMillis(1000 + i);
        callFlight(5.0f, 200.0f, 10.0f, 0.0f);
    }
    EXPECT_FALSE(kc.alt_landed_flag);
}

TEST_F(KinematicChecksTest, Landing_FastPath_GatedOnAltitude) {
    // Apogee + impact-magnitude accel at altitude (e.g. ejection at apogee)
    // -> NO trigger because pressure_altitude > 20m
    kc.apogee_flag = true;
    kc.max_altitude = 100.0f;
    for (int i = 0; i < 50; i++) {
        setMockMillis(1000 + i);
        callFlight(100.0f, 200.0f, -10.0f, 0.0f);
    }
    EXPECT_FALSE(kc.alt_landed_flag);
}

TEST_F(KinematicChecksTest, Landing_FastPath_BelowG_NoTrigger) {
    // Apogee + low altitude but accel below 15 g threshold -> NO trigger
    kc.apogee_flag = true;
    kc.max_altitude = 100.0f;
    for (int i = 0; i < 50; i++) {
        setMockMillis(1000 + i);
        callFlight(5.0f, 100.0f, -10.0f, 0.0f);  // ~10g, below threshold
    }
    EXPECT_FALSE(kc.alt_landed_flag);
}

TEST_F(KinematicChecksTest, Landing_FastPath_BriefSpike_CounterResets) {
    // Single high-g sample then back to quiet -> count resets, no trigger.
    // Verifies the noise-rejection behavior of the unbroken-hold gate.
    kc.apogee_flag = true;
    kc.max_altitude = 100.0f;
    setMockMillis(1000);
    callFlight(5.0f, 200.0f, -10.0f, 0.0f);  // 1 sample at impact magnitude
    for (int i = 0; i < 100; i++) {
        setMockMillis(1001 + i);
        callFlight(5.0f, 9.81f, 0.0f, 0.0f);  // back to gravity floor
    }
    EXPECT_FALSE(kc.alt_landed_flag);
}

// ── #1103: impact must not be believed from a barometer that never saw the flight ──

// A blocked or taped static port: apogee is voted from the EKF / GNSS / pitch
// voters, pressure altitude sits at ~0 all flight, and the ejection charge's
// shock at apogee looks exactly like ground impact to the altitude window.
// It must NOT latch impact or landed -- that used to end the flight at apogee
// altitude with the main still Idle.
TEST_F(KinematicChecksTest, Landing_FastPath_BlockedPort_ShockAtApogeeDoesNotLatch) {
    for (int i = 0; i < 500; i++) {            // "flight" as the baro sees it: flat
        setMockMillis(i * 2);
        callFlight(0.0f, 9.81f, 0.0f, 0.0f);
    }
    ASSERT_LT(kc.max_altitude, 1.0f) << "a sealed port never sees the climb";
    kc.apogee_flag = true;                      // the other voters saw it
    for (int i = 0; i < 20; i++) {
        setMockMillis(2000 + i);
        callFlight(0.0f, 300.0f, -10.0f, 0.0f); // ~30 g ejection shock, 20 ticks
    }
    EXPECT_FALSE(kc.impact_flag);
    EXPECT_FALSE(kc.alt_landed_flag);
    // ...and it stays that way through the real touchdown shock too: LANDED
    // for this flight comes from the quiescence path, not from impact.
    for (int i = 0; i < 20; i++) {
        setMockMillis(60000 + i);
        callFlight(0.0f, 300.0f, -10.0f, 0.0f);
    }
    EXPECT_FALSE(kc.impact_flag);
}

// A leaky bay that only crept to 40 m of indicated altitude: the shock during
// descent still reads 60 m and is refused by the 20 m window, the shock at
// touchdown reads 5 m and latches.  The has-flown bar does not get in the way
// of a real landing once the baro has seen anything like a flight.
TEST_F(KinematicChecksTest, Landing_FastPath_LeakyPort_LatchesOnlyAtTouchdown) {
    kc.apogee_flag = true;
    kc.max_altitude = 40.0f;
    for (int i = 0; i < 20; i++) {
        setMockMillis(1000 + i);
        callFlight(60.0f, 300.0f, -10.0f, 0.0f);
    }
    EXPECT_FALSE(kc.impact_flag) << "60 m indicated is outside the ground window";
    for (int i = 0; i < 10; i++) {
        setMockMillis(60000 + i);
        callFlight(5.0f, 300.0f, -10.0f, 0.0f);
    }
    EXPECT_TRUE(kc.impact_flag);
    EXPECT_TRUE(kc.alt_landed_flag);
}

// The bar itself: 14 m of peak is not a flight, 16 m is.
TEST_F(KinematicChecksTest, Landing_FastPath_HasFlownBarBoundary) {
    kc.apogee_flag = true;
    kc.max_altitude = 14.0f;
    for (int i = 0; i < 10; i++) { setMockMillis(1000 + i); callFlight(5.0f, 200.0f, -10.0f, 0.0f); }
    EXPECT_FALSE(kc.impact_flag);
    kc.reset();
    kc.apogee_flag = true;
    kc.max_altitude = 16.0f;
    for (int i = 0; i < 10; i++) { setMockMillis(1000 + i); callFlight(5.0f, 200.0f, -10.0f, 0.0f); }
    EXPECT_TRUE(kc.impact_flag);
}

// ── Test for issue #192: landing sub-flag counters reset on apogee rising edge ──
TEST_F(KinematicChecksTest, Landing_SubflagsResetOnApogeeRisingEdge) {
    // The 1 Hz landing sub-detectors (gyro_quiet, gps_stationary, accel_1g,
    // baro_stable) tick regardless of flight state, so a rocket flying
    // straight pre-apogee (low roll rate, ~1g coast) can latch their flags
    // before apogee. The apogee-rising-edge code in kinematicChecks() must
    // zero those counters + flags so post-apogee voting sees only post-
    // apogee evidence. Verifies the observable: pre-latched flags reset
    // when apogee_flag transitions False → True inside the function.

    // Bypass launch detection (already covered by other tests) and force
    // max_altitude so baro_stable's > 15 m gate is satisfied.
    kc.launch_flag = true;
    kc.max_altitude = 50.0f;

    // Seed the KF at 30 m so alt_est tracks above 15 m (needed later for
    // baro/vel apogee tests). 80 calls @ 2 ms = ~160 ms, plenty for the KF
    // to converge.
    for (int i = 0; i < 80; i++) {
        setMockMillis(i * 2);
        callFlight(30.0f, 9.81f, 0.0f, 0.1f);  // hold at 30 m, ~1g, quiet
    }

    // Drive 6 s of "quiet coast" (low gyro, ~1g, vel=0). With the 1 Hz
    // sub-detector gate, gyro_quiet_count_ rises one tick/second; flag
    // latches at count >= 4 (~T+4 s into quiet).
    for (int second = 0; second < 6; second++) {
        uint32_t base = 200 + second * 1000;
        for (int i = 0; i < 50; i++) {
            setMockMillis(base + i * 2);
            callFlight(30.0f, 9.81f, 0.0f, 0.1f);  // quiet
        }
    }

    ASSERT_TRUE(kc.gyro_quiet_flag) << "Quiet inputs should latch gyro_quiet_flag pre-apogee";
    ASSERT_TRUE(kc.accel_1g_flag)  << "Quiet inputs should latch accel_1g_flag pre-apogee";
    ASSERT_FALSE(kc.apogee_flag)   << "apogee_flag should still be false";

    // Now drive apogee-triggering inputs to flip apogee_flag inside the
    // function (this is the rising edge the reset hooks on).
    //   vel_pass:   alt > 15 (pos[2]) && velocity[2] < 0
    //   baro_pass:  alt_est > 15 && alt_est < max_altitude - 5 && d_alt_est < 20
    //   pitch_pass: pitch_rad < -0.087  (5° below horizontal)
    // APOGEE_COUNT_HI = 6 so 6+ consecutive passing calls latches each
    // sub-flag; one more call after that fires the master vote.
    for (int i = 0; i < 20; i++) {
        setMockMillis(6500 + i * 2);
        float alt = 30.0f - i * 0.5f;  // descending from 30 m
        callFlight(alt, 5.0f, -10.0f, 0.1f,
                   /*gps_alt=*/0.0f, /*new_gps=*/false,
                   /*pitch_rad=*/-0.5f, /*burnout=*/true, /*baro_lockout=*/false);
    }

    EXPECT_TRUE(kc.apogee_flag)        << "apogee_flag should have transitioned to true";
    EXPECT_FALSE(kc.gyro_quiet_flag)   << "gyro_quiet_flag should reset on apogee rising edge";
    EXPECT_FALSE(kc.accel_1g_flag)     << "accel_1g_flag should reset on apogee rising edge";
    EXPECT_FALSE(kc.gps_stationary_flag)
        << "gps_stationary_flag should reset on apogee rising edge";
    EXPECT_FALSE(kc.baro_stable_flag)
        << "baro_stable_flag should reset on apogee rising edge";
}

// ── #257: health-aware adaptive quorum + Layer-2 baro descent backstop ──

// EKF demonstrably unhealthy → velocity + pitch voters excluded, so the primary
// vote is starved.  A healthy baro that has dropped > APOGEE_BACKSTOP_DROP_M
// (30 m) below the peak while descending must still fire apogee via Layer 2 —
// the rocket must not come in ballistic just because the EKF died.
TEST_F(KinematicChecksTest, Apogee_EKFUnhealthy_BaroBackstopFires) {
    kc.launch_flag = true;

    // Seed the baro KF at a 140 m apogee, then pin the running peak.
    for (int i = 0; i < 250; i++) {
        setMockMillis(i * 2);
        callFlight(140.0f, 9.81f, 0.0f, 0.0f, 0.0f, false, 1.0f, true);
    }
    ASSERT_GT(kc.alt_est, 130.0f);     // KF converged near the apogee
    kc.max_altitude = 140.0f;

    // Descend ~0.5 m/call (inside the baro rate-gate) with the EKF UNHEALTHY
    // and baro healthy.  The backstop must stay silent until > 30 m below the
    // peak, then latch apogee.  The descent starts past the baro settle window
    // that began at burnout (t = 0), which the backstop waits for while the IMU
    // is healthy.
    uint32_t t = 1100;
    float alt = 140.0f;
    bool fired_too_high = false;
    for (int i = 0; i < 160; i++, t += 2) {
        alt -= 0.5f;
        setMockMillis(t);
        callFlight(alt, 5.0f, -10.0f, 0.0f, 0.0f, false, -0.5f, true,
                   false, 0.0f, /*ekf_healthy=*/false, /*baro_healthy=*/true);
        if (kc.apogee_flag && (140.0f - kc.alt_est) < 28.0f) fired_too_high = true;
    }
    EXPECT_TRUE(kc.apogee_flag)          << "backstop should fire once > 30 m below peak";
    EXPECT_TRUE(kc.apogee_backstop_flag) << "Layer-2 backstop should be the firing path";
    EXPECT_FALSE(fired_too_high)         << "backstop must not fire < 30 m below the peak";
}

// V10 pre-flight review (2026-11-18): the static port's error grows with the
// dynamic pressure through the boost and jumps near Mach 1, so the indicated
// altitude can fall well over 30 m below its peak while the rocket climbs
// under thrust.  On the project's own port model the backstop called apogee at
// T+0.94 s, 294 m/s up, and both pyro triggers took it.  With a healthy IMU
// the backstop now waits for burnout, the baro settle window and the end of
// the mach lockout, as the vote does.
TEST_F(KinematicChecksTest, Apogee_PortDipUnderThrust_HealthyIMU_BackstopHeld) {
    for (int i = 0; i < 80; i++) {                       // launch
        setMockMillis(i * 2);
        callFlight(float(i), 100.0f, 10.0f);
    }
    ASSERT_TRUE(kc.launch_flag);
    uint32_t t = 160;
    float alt = 80.0f;
    for (int i = 0; i < 100; i++, t += 2) {              // the climb to a 130 m indicated peak
        alt += 0.5f;
        setMockMillis(t);
        callFlight(alt, 300.0f, 250.0f);
    }
    for (int i = 0; i < 120; i++, t += 2) {              // the port's dip, motor still burning
        alt -= 0.5f;
        setMockMillis(t);
        callFlight(alt, 300.0f, 250.0f, 0.0f, 0.0f, false, 1.5f, /*burnout*/false);
    }
    EXPECT_GT(kc.max_altitude - kc.alt_est, 30.0f) << "the dip must reach the backstop's depth";
    EXPECT_FALSE(kc.apogee_flag)          << "no apogee under thrust from the port's dip";
    EXPECT_FALSE(kc.apogee_backstop_flag);
}

TEST_F(KinematicChecksTest, Apogee_PortDipInMachLockoutAfterBurnout_BackstopHeld) {
    kc.launch_flag = true;
    uint32_t t = 0;
    float alt = 300.0f;
    for (int i = 0; i < 600; i++, t += 2) {              // a supersonic coast, burnout long past
        alt += 0.5f;
        setMockMillis(t);
        callFlight(alt, 5.0f, 300.0f, 0.0f, 0.0f, false, 1.5f, /*burnout*/true, /*baro_lockout*/true);
    }
    for (int i = 0; i < 120; i++, t += 2) {              // the transonic pressure jump at the port
        alt -= 0.5f;
        setMockMillis(t);
        callFlight(alt, 5.0f, 280.0f, 0.0f, 0.0f, false, 1.5f, /*burnout*/true, /*baro_lockout*/true);
    }
    EXPECT_GT(kc.max_altitude - kc.alt_est, 30.0f) << "the dip must reach the backstop's depth";
    EXPECT_FALSE(kc.apogee_flag)          << "no apogee from the port inside the mach lockout";
    EXPECT_FALSE(kc.apogee_backstop_flag);
}

// False-positive guard: the EKF flagged unhealthy DURING ascent must not fire
// apogee.  The vote is starved and the backstop stays silent because altitude
// is rising (never 30 m below the peak).
TEST_F(KinematicChecksTest, Apogee_NoFalsePositive_AscentWithUnhealthyEKF) {
    for (int i = 0; i < 80; i++) {                       // launch
        setMockMillis(i * 2);
        callFlight(0.5f * i, 100.0f, 10.0f);
    }
    ASSERT_TRUE(kc.launch_flag);
    for (int i = 0; i < 250; i++) {                      // long ascent, worst case
        setMockMillis(200 + i * 2);
        callFlight(40.0f + i * 1.0f, 5.0f, 10.0f, 0.0f, 0.0f, false, 1.0f, true,
                   false, 0.0f, /*ekf_healthy=*/false, /*baro_healthy=*/true);
    }
    EXPECT_FALSE(kc.apogee_flag)          << "no apogee during ascent even with EKF unhealthy";
    EXPECT_FALSE(kc.apogee_backstop_flag);
}

// Baro flagged unhealthy → excluded; a healthy EKF (velocity + pitch) must
// still carry the vote (floor of 2 = both EKF voters).  This is the
// mach-lockout-equivalent path, now also reachable on a baro fault.
TEST_F(KinematicChecksTest, Apogee_BaroUnhealthy_EKFVotersCarry) {
    for (int i = 0; i < 80; i++) {                       // launch
        setMockMillis(i * 2);
        callFlight(0.5f * i, 100.0f, 10.0f);
    }
    ASSERT_TRUE(kc.launch_flag);
    for (int i = 0; i < 50; i++) {                       // ascent, burnout latches
        setMockMillis(200 + i * 2);
        callFlight(80.0f + i, 5.0f, 10.0f, 0.0f, 0.0f, false, 1.0f, true);
    }
    for (int i = 0; i < 40; i++) {                       // descent, baro UNHEALTHY
        setMockMillis(300 + i * 2);
        callFlight(130.0f - i * 2, 5.0f, -10.0f, 0.0f, 0.0f, false, -0.5f, true,
                   false, 0.0f, /*ekf_healthy=*/true, /*baro_healthy=*/false);
    }
    EXPECT_TRUE(kc.apogee_flag)           << "EKF vel+pitch should carry when baro unhealthy";
    EXPECT_FALSE(kc.apogee_backstop_flag) << "primary vote fired, not the backstop";
}

// With NO healthy sensor there is nothing to detect apogee from, so apogee
// stays false (documented blind case — beyond recovery's reach).
TEST_F(KinematicChecksTest, Apogee_BothUnhealthy_NoFire) {
    for (int i = 0; i < 80; i++) {                       // launch
        setMockMillis(i * 2);
        callFlight(0.5f * i, 100.0f, 10.0f);
    }
    ASSERT_TRUE(kc.launch_flag);
    for (int i = 0; i < 120; i++) {                      // descend, both unhealthy
        setMockMillis(200 + i * 2);
        callFlight(130.0f - i, 5.0f, -10.0f, 0.0f, 0.0f, false, -0.5f, true,
                   false, 0.0f, /*ekf_healthy=*/false, /*baro_healthy=*/false);
    }
    EXPECT_FALSE(kc.apogee_flag);
    EXPECT_FALSE(kc.apogee_backstop_flag);
}

// ---------------------------------------------------------------------------
// #824: the landing vote must not be satisfiable by altitude-blind evidence.
// ---------------------------------------------------------------------------

TEST_F(KinematicChecksTest, Landing_NoGPS_SteadyDescentAloft_DoesNotLatch) {
    // The reported failure: with GPS stale the vote drops to 2-of-3, and
    // gyro_quiet + accel_1g both pass under a canopy at terminal velocity
    // (an accelerometer reads 1 g in steady descent).  Neither knows the
    // rocket is 300 m up, so the pair must not be able to latch LANDED.
    for (int i = 0; i < 80; i++) {
        setMockMillis(i * 2);
        callFlight(float(i), 100.0f, 10.0f);
    }
    ASSERT_TRUE(kc.launch_flag);
    kc.apogee_flag = true;

    // 60 s under canopy: quiet in roll, 1 g, no GPS, descending 3 m/s from
    // 300 m — still well above the pad when the window ends.
    for (int second = 0; second < 60; second++) {
        uint32_t base = 1000 + second * 1000;
        float alt = 300.0f - 3.0f * float(second);
        for (int i = 0; i < 50; i++) {
            setMockMillis(base + i * 2);
            callFlight(alt, 9.81f, -3.0f, 1.0f);
        }
    }
    EXPECT_TRUE(kc.gyro_quiet_flag);   // the altitude-blind pair does pass...
    EXPECT_TRUE(kc.accel_1g_flag);
    EXPECT_FALSE(kc.baro_stable_flag); // ...but the altitude-aware one does not
    EXPECT_FALSE(kc.alt_landed_flag);  // so no latch
}

TEST_F(KinematicChecksTest, Landing_Quiescent_OutOfBandBaro_EventuallyLatches) {
    // Requiring baro_stable must not strand a flight whose barometer can
    // never satisfy it.  Landing 400 m off the pad reference puts palt
    // outside BARO_STABLE_PALT_MAX forever; the quiescence backstop still
    // ends the flight after ~30 s of genuine stillness.
    for (int i = 0; i < 80; i++) {
        setMockMillis(i * 2);
        callFlight(float(i), 100.0f, 10.0f);
    }
    ASSERT_TRUE(kc.launch_flag);
    kc.apogee_flag = true;

    for (int second = 0; second < 40; second++) {
        uint32_t base = 1000 + second * 1000;
        for (int i = 0; i < 50; i++) {
            setMockMillis(base + i * 2);
            callFlight(400.0f, 9.80665f, 0.0f, 0.2f);
        }
    }
    EXPECT_FALSE(kc.baro_stable_flag);
    EXPECT_TRUE(kc.quiescent_flag);
    EXPECT_TRUE(kc.alt_landed_flag);
}

TEST_F(KinematicChecksTest, Landing_Quiescent_UnderChute_DoesNotLatch) {
    // Same 40 s aloft, but rolling the way the flight logs actually show
    // (median 40-460 dps under chute).  Quiescence must stay clear.
    for (int i = 0; i < 80; i++) {
        setMockMillis(i * 2);
        callFlight(float(i), 100.0f, 10.0f);
    }
    ASSERT_TRUE(kc.launch_flag);
    kc.apogee_flag = true;

    for (int second = 0; second < 40; second++) {
        uint32_t base = 1000 + second * 1000;
        for (int i = 0; i < 50; i++) {
            setMockMillis(base + i * 2);
            callFlight(300.0f, 9.81f, -6.0f, 40.0f);
        }
    }
    EXPECT_FALSE(kc.quiescent_flag);
    EXPECT_FALSE(kc.alt_landed_flag);
}

TEST_F(KinematicChecksTest, Landing_Quiescent_PendulumAccel_DoesNotLatch) {
    // The case the roll gate alone would miss: an airframe descending
    // without rolling.  A canopy pendulum modulates |a| well beyond the
    // 0.05 g quiescence tolerance even when roll is near zero.
    for (int i = 0; i < 80; i++) {
        setMockMillis(i * 2);
        callFlight(float(i), 100.0f, 10.0f);
    }
    ASSERT_TRUE(kc.launch_flag);
    kc.apogee_flag = true;

    for (int second = 0; second < 40; second++) {
        uint32_t base = 1000 + second * 1000;
        // +/- 0.2 g swing, alternating each second
        float acc = (second % 2 == 0) ? 11.77f : 7.85f;
        for (int i = 0; i < 50; i++) {
            setMockMillis(base + i * 2);
            callFlight(300.0f, acc, -6.0f, 0.5f);
        }
    }
    EXPECT_FALSE(kc.quiescent_flag);
    EXPECT_FALSE(kc.alt_landed_flag);
}

TEST_F(KinematicChecksTest, Landing_Quiescent_NotArmedBeforeApogee) {
    // A rocket sitting on the pad is quiescent by definition.  The apogee
    // rising-edge reset must zero the counter so the backstop cannot fire
    // the instant apogee latches.
    for (int second = 0; second < 60; second++) {
        for (int i = 0; i < 50; i++) {
            setMockMillis(second * 1000 + i * 2);
            callStationary(0.0f, 9.80665f);
        }
    }
    for (int i = 0; i < 80; i++) {
        setMockMillis(60000 + i * 2);
        callFlight(float(i), 100.0f, 10.0f);
    }
    ASSERT_TRUE(kc.launch_flag);

    kc.apogee_flag = true;
    setMockMillis(62000);
    callFlight(300.0f, 9.80665f, -6.0f, 0.0f);
    EXPECT_FALSE(kc.quiescent_flag);
    EXPECT_FALSE(kc.alt_landed_flag);
}

TEST_F(KinematicChecksTest, Landing_FrozenBaro_CannotSupplyTheMandatoryVoter) {
    // #824 follow-up: baro_stable is mandatory precisely because it is the
    // only altitude-aware voter, so an unhealthy barometer must not be able
    // to satisfy it.  A frozen sensor retains its last reading, which makes
    // landing_altitude_change exactly 0 — maximally "stable" — so without the
    // baro_healthy gate a baro stuck at an in-band value would hand the vote
    // its mandatory voter while the rocket is still descending.
    for (int i = 0; i < 80; i++) {
        setMockMillis(i * 2);
        callFlight(float(i), 100.0f, 10.0f);
    }
    ASSERT_TRUE(kc.launch_flag);
    kc.apogee_flag = true;

    // Baro frozen at 30 m (in band, zero delta) while actually descending;
    // the IMU pair is quiet, so the vote would otherwise be 3 of 3.
    for (int second = 0; second < 20; second++) {
        uint32_t base = 1000 + second * 1000;
        for (int i = 0; i < 50; i++) {
            setMockMillis(base + i * 2);
            callFlight(30.0f, 9.81f, -6.0f, 1.0f, 0.0f, false, 1.57f,
                       false, false, 0.0f, true, /*baro_healthy=*/false);
        }
    }
    EXPECT_TRUE(kc.gyro_quiet_flag);
    EXPECT_TRUE(kc.accel_1g_flag);
    EXPECT_FALSE(kc.baro_stable_flag) << "an unhealthy baro must not satisfy baro_stable";
    EXPECT_FALSE(kc.alt_landed_flag);
}

TEST_F(KinematicChecksTest, Landing_HealthyBaro_StillLatchesNormally) {
    // The gate above must not break the ordinary case: a healthy baro settled
    // near the pad still latches baro_stable and votes the rocket down.
    for (int i = 0; i < 80; i++) {
        setMockMillis(i * 2);
        callFlight(float(i), 100.0f, 10.0f);
    }
    ASSERT_TRUE(kc.launch_flag);
    kc.apogee_flag = true;

    for (int second = 0; second < 7; second++) {
        uint32_t base = 1000 + second * 1000;
        for (int i = 0; i < 50; i++) {
            setMockMillis(base + i * 2);
            callFlight(5.0f, 9.81f, 0.0f, 1.0f);
        }
    }
    EXPECT_TRUE(kc.baro_stable_flag);
    EXPECT_TRUE(kc.alt_landed_flag);
}

TEST_F(KinematicChecksTest, Landing_DeadBaro_QuiescenceStillNeedsAQuietIMU) {
    // With baro_healthy false the quiescence detector drops its altitude term
    // and runs on the IMU alone.  A frozen IMU is the one input that would
    // satisfy both gates forever, which is why both callers zero acc_mag when
    // the IMU is stale.  Confirm a moving airframe still cannot latch.
    for (int i = 0; i < 80; i++) {
        setMockMillis(i * 2);
        callFlight(float(i), 100.0f, 10.0f);
    }
    ASSERT_TRUE(kc.launch_flag);
    kc.apogee_flag = true;

    for (int second = 0; second < 60; second++) {
        uint32_t base = 1000 + second * 1000;
        float alt = 300.0f - 3.0f * float(second);
        // Real canopy accel scatter: the 0.05 g gate is missed most ticks.
        float acc = (second % 3 == 0) ? 9.80665f : 10.8f;
        for (int i = 0; i < 50; i++) {
            setMockMillis(base + i * 2);
            callFlight(alt, acc, -3.0f, 1.0f, 0.0f, false, 1.57f,
                       false, false, 0.0f, true, /*baro_healthy=*/false);
        }
    }
    EXPECT_FALSE(kc.quiescent_flag) << "a <50% duty cycle cannot climb a leaky counter";
    EXPECT_FALSE(kc.alt_landed_flag);
}

// ── #1137 item 7: a stale IMU must not cast the gyro-quiet vote ──
//
// main.cpp force-fails the accel evidence when the IMU is stale (it feeds
// 0.0f for acc_mag) but passes roll_rate through untouched, and have_ism6_si
// latches on the first read and never clears -- so roll_rate holds the LAST
// sample taken before the sensor went quiet, forever.
//
// That is not enough to keep the vote from latching.  With accel_1g force
// failed the tally is baro_stable + gyro_quiet + accel_1g = 3 available, and
// the rule is `passed >= available - 1`, so baro_stable plus a gyro_quiet
// cast on a frozen number is a complete 2-of-3 landing.
TEST_F(KinematicChecksTest, Landing_StaleImu_GyroQuietMustNotVote) {
    for (int i = 0; i < 80; i++) {
        setMockMillis(i * 2);
        callFlight(float(i), 100.0f, 10.0f);
    }
    ASSERT_TRUE(kc.launch_flag);
    ASSERT_GT(kc.max_altitude, 15.0f);
    kc.apogee_flag = true;

    // IMU stale: main.cpp substitutes 0.0f accel (fails accel_1g and every
    // quiescent/impact path) but roll_rate is the frozen last-known 5 dps.
    for (int second = 0; second < 10; second++) {
        uint32_t base = 1000 + second * 1000;
        for (int i = 0; i < 50; i++) {
            setMockMillis(base + i * 2);
            callFlight(5.0f, 0.0f, 0.0f, 5.0f, 0.0f, false, 1.57f, false,
                       false, 0.0f, true, /*baro_healthy=*/true,
                       /*imu_healthy=*/false);
        }
    }
    EXPECT_FALSE(kc.alt_landed_flag);
}

// ── #574: what a dead IMU actually leaves behind ──
//
// This test was written for #1137 item 7 (PR #1250) on the belief that
// baro_stable + gps_stationary remained a workable two-detector ballot when
// the IMU is unavailable.  That was wrong, and #574 is why: gps_stationary is
// an EKF SPEED proxy despite its name, and the EKF is IMU-driven, so on a real
// dead-IMU flight it holds the boost velocity rather than zero.  Feeding a
// zero velocity here made the test agree with a fallback that does not exist.
//
// Kept, re-aimed, and renamed: it now pins that the ballot still works when
// the EKF velocity is genuinely zero -- which is a real case (an IMU that dies
// while the vehicle is already stationary, so the filter's last estimate is
// the truth) -- and the two tests below cover the case that actually strands
// a flight.
TEST_F(KinematicChecksTest, Landing_StaleImu_WithAZeroedEkfVelocityStillLands) {
    for (int i = 0; i < 80; i++) {
        setMockMillis(i * 2);
        callFlight(float(i), 100.0f, 10.0f, 0.0f, float(i), true);
    }
    ASSERT_TRUE(kc.launch_flag);
    ASSERT_GT(kc.max_altitude, 15.0f);
    kc.apogee_flag = true;

    // Stale IMU (0.0f accel substituted by the caller, gyro frozen at a value
    // that would have vetoed) but a live GPS reporting a stationary vehicle.
    for (int second = 0; second < 10; second++) {
        uint32_t base = 1000 + second * 1000;
        for (int i = 0; i < 50; i++) {
            setMockMillis(base + i * 2);
            callFlight(5.0f, 0.0f, 0.0f, 90.0f, 5.0f, true, 1.57f, false,
                       false, 0.0f, true, /*baro_healthy=*/true,
                       /*imu_healthy=*/false);
        }
    }
    EXPECT_TRUE(kc.alt_landed_flag);
}

// ── #574: the flight this issue is about ──
//
// A dead IMU freezes the EKF velocity near the boost value (the 2026-07-21 HIL
// bench measured ~260 m/s), so gps_stationary fails permanently; impact and
// quiescent both read acc_mag and are equally dead.  Every route to
// alt_landed_flag was therefore IMU-dependent, and the vehicle sat in INFLIGHT
// until the 600 s flight timeout -- servos driving,
// post_flight_lockout unset, log unfinalised, for ten minutes after touchdown.
TEST_F(KinematicChecksTest, Landing_DeadImu_FrozenEkfVelocity_StillLands) {
    for (int i = 0; i < 80; i++) {
        setMockMillis(i * 2);
        callFlight(float(i), 100.0f, 10.0f, 0.0f, float(i), true);
    }
    ASSERT_TRUE(kc.launch_flag);
    ASSERT_GT(kc.max_altitude, 15.0f);
    kc.apogee_flag = true;

    // The bench reality: 0.0f accel substituted by the caller, gyro frozen,
    // and an EKF velocity stuck at boost speed.
    for (int second = 0; second < 40; second++) {
        uint32_t base = 1000 + second * 1000;
        for (int i = 0; i < 50; i++) {
            setMockMillis(base + i * 2);
            callFlightVel(5.0f, 0.0f, 260.0f, 90.0f, /*imu_healthy=*/false);
        }
    }
    EXPECT_TRUE(kc.alt_landed_flag);
    EXPECT_TRUE(kc.baro_landed_flag) << "it must be the baro-only path that fired";
}

TEST_F(KinematicChecksTest, Landing_DeadImu_UnderCanopyDoesNotLand) {
    // The safety property the 30 s dwell and the 2 m/s gate exist for.  A
    // canopy descent changes pressure altitude by 5-20 m per 1 s tick, an
    // order of magnitude outside BARO_STABLE_DELTA_MAX, so baro_stable_pass
    // fails every tick and the counter never climbs -- however long the
    // descent lasts.
    for (int i = 0; i < 80; i++) {
        setMockMillis(i * 2);
        callFlight(float(i), 100.0f, 10.0f, 0.0f, float(i), true);
    }
    ASSERT_TRUE(kc.launch_flag);
    kc.apogee_flag = true;

    float alt = 400.0f;
    for (int second = 0; second < 60; second++) {   // a full minute under canopy
        uint32_t base = 1000 + second * 1000;
        for (int i = 0; i < 50; i++) {
            setMockMillis(base + i * 2);
            callFlightVel(alt, 0.0f, 260.0f, 90.0f, /*imu_healthy=*/false);
        }
        alt -= 7.0f;   // ~7 m/s under canopy
    }
    EXPECT_FALSE(kc.alt_landed_flag) << "landed while still descending";
    EXPECT_FALSE(kc.baro_landed_flag);
}

TEST_F(KinematicChecksTest, Landing_DeadImu_DeadBaroCannotLand) {
    // Both sensors gone: no evidence remains and the 600 s timeout is the
    // correct answer, not a landing.  baro_healthy is what enforces that -- a
    // dead barometer holds its last reading, which looks maximally stable.
    for (int i = 0; i < 80; i++) {
        setMockMillis(i * 2);
        callFlight(float(i), 100.0f, 10.0f, 0.0f, float(i), true);
    }
    kc.apogee_flag = true;
    for (int second = 0; second < 40; second++) {
        uint32_t base = 1000 + second * 1000;
        for (int i = 0; i < 50; i++) {
            setMockMillis(base + i * 2);
            float pos[3] = {0, 0, 5.0f};
            float vel[3] = {260.0f, 0, 0};
            kc.kinematicChecks(5.0f, 0.0f, pos, vel, 90.0f, true, 0.0f, false,
                               1.57f, false, false, 0.0f, true,
                               /*baro_healthy=*/false, /*imu_healthy=*/false);
        }
    }
    EXPECT_FALSE(kc.alt_landed_flag);
}

TEST_F(KinematicChecksTest, Landing_HealthyImuFlightIsUnchangedByTheBaroPath) {
    // The gate is !imu_healthy precisely so a normal flight takes exactly the
    // code it always did.  A healthy landing must still come from the vote,
    // within its ~4 s budget, and never from the 30 s baro-only path.
    for (int i = 0; i < 80; i++) {
        setMockMillis(i * 2);
        callFlight(float(i), 100.0f, 10.0f, 0.0f, float(i), true);
    }
    kc.apogee_flag = true;
    for (int second = 0; second < 7; second++) {
        uint32_t base = 1000 + second * 1000;
        for (int i = 0; i < 50; i++) {
            setMockMillis(base + i * 2);
            callFlight(5.0f, 9.81f, 0.0f, 15.0f);
        }
    }
    EXPECT_TRUE(kc.alt_landed_flag);
    EXPECT_FALSE(kc.baro_landed_flag) << "the baro-only path fired on a healthy flight";
}

// ===================== The apogee vote by sensor (owner's design 2026-11-19) =====================
// The voters are the sensors -- barometer, GNSS and the IMU -- and the
// navigation filter, which fuses GNSS and the barometer, is none of them.  The
// IMU's accelerometer velocity and gyro pitch share one attitude, so they are
// one voter, passing on either (2026-12-18).  Pitch votes only solidly in the
// atmosphere.  With one sensor left it may call apogee alone past a clear
// descent (15 m/s); two that disagree wait.

TEST_F(KinematicChecksTest, BySensor_TheFilterCastsNoVote) {
    launch();
    // Below the barometer's range, no GNSS: the filter says apogee, the
    // accelerometer and the gyro say climbing nose-up.
    for (int i = 0; i < 60; i++) {
        setMockMillis(200 + i * 2);
        callSensor(/*vz*/ +20.0f, /*pitch*/ 1.4f, /*pitch_may_vote*/ true,
                   /*new_gps*/ false, 0.0f, /*baro_healthy*/ true);
    }
    EXPECT_FALSE(kc.vel_u_apogee_flag);
    EXPECT_FALSE(kc.pitch_apogee_flag);
    EXPECT_FALSE(kc.apogee_flag) << "the filter's velocity and pitch must not vote";
}

TEST_F(KinematicChecksTest, BySensor_AccelerometerAndGyro_AreOneSensor_TheyCannotOutvoteTheBarometer) {
    // Monarch (BARC 2026-12-13): one wrong attitude put the accelerometer's
    // velocity below zero and the gyro's pitch below -5 deg together, with
    // the barometer and GNSS still climbing.  Two of four, it called apogee
    // 1.65 s early.  Here GNSS is absent: counted once, the IMU is one of two
    // and waits.
    launch();
    for (int i = 0; i < 60; i++) {
        setMockMillis(200 + i * 2);
        callSensor(-2.0f, -0.3f, true, false, 0.0f, /*baro_healthy*/ true);
    }
    EXPECT_TRUE(kc.vel_u_apogee_flag);
    EXPECT_TRUE(kc.pitch_apogee_flag);
    EXPECT_FALSE(kc.apogee_flag) << "the IMU's two estimates are one sensor, and the barometer disagrees";
    EXPECT_FALSE(kc.apogee_single_sensor_flag);
}

TEST_F(KinematicChecksTest, BySensor_TheImuAndGnss_Agree_Call) {
    // Two of three sensors: the IMU and GNSS, the barometer not yet passing.
    launch();
    for (int i = 0; i < 60; i++) {
        setMockMillis(200 + i * 2);
        callSensor(-2.0f, -0.3f, true, /*new_gps*/ true, /*gps_vel_u*/ -2.0f, /*baro_healthy*/ true);
    }
    EXPECT_TRUE(kc.apogee_flag);
    EXPECT_FALSE(kc.apogee_single_sensor_flag);
}

TEST_F(KinematicChecksTest, BySensor_TheImuPassesOnEitherEstimate) {
    // The velocity alone (nose still up) or the pitch alone (velocity still
    // climbing) is the IMU passing; with GNSS agreeing, two of three.
    for (int which = 0; which < 2; ++which) {
        kc.reset();
        launch();
        const float vz = which == 0 ? -2.0f : +5.0f;
        const float pitch = which == 0 ? 1.4f : -0.3f;
        for (int i = 0; i < 60; i++) {
            setMockMillis(200 + i * 2);
            callSensor(vz, pitch, true, /*new_gps*/ true, /*gps_vel_u*/ -2.0f, /*baro_healthy*/ true);
        }
        EXPECT_TRUE(kc.apogee_flag) << (which == 0 ? "on its velocity" : "on its pitch");
    }
}

TEST_F(KinematicChecksTest, BySensor_AboveTheBarometersRange_PitchDoesNotVote) {
    // Thin air: the nose down says nothing.  The accelerometer is the only
    // sensor left and has not yet read a clear descent: no call.
    launch();
    for (int i = 0; i < 60; i++) {
        setMockMillis(200 + i * 2);
        callSensor(-2.0f, -0.3f, /*pitch_may_vote*/ false, false, 0.0f, /*baro_healthy*/ false);
    }
    EXPECT_FALSE(kc.pitch_apogee_flag) << "held at zero above the barometer's range";
    EXPECT_TRUE(kc.vel_u_apogee_flag);
    EXPECT_FALSE(kc.apogee_flag) << "one sensor, short of the clear-descent bar";
}

TEST_F(KinematicChecksTest, BySensor_AboveTheBarometersRange_AccelerometerAndGnssAgree) {
    launch();
    for (int i = 0; i < 60; i++) {
        setMockMillis(200 + i * 2);
        callSensor(-2.0f, 1.4f, false, /*new_gps*/ true, /*gps_vel_u*/ -2.0f, false);
    }
    EXPECT_TRUE(kc.apogee_flag) << "the two sensors left agree";
    EXPECT_FALSE(kc.apogee_single_sensor_flag);
}

TEST_F(KinematicChecksTest, BySensor_AboveTheBarometersRange_TwoThatDisagree_Wait) {
    // The accelerometer reads a clear descent, GNSS (fresh, admitted) a
    // climb: one is wrong and nothing can say which, so no call.
    launch();
    for (int i = 0; i < 60; i++) {
        setMockMillis(200 + i * 2);
        callSensor(-30.0f, 1.4f, false, true, /*gps_vel_u*/ +5.0f, false);
    }
    EXPECT_FALSE(kc.apogee_flag);
    EXPECT_FALSE(kc.apogee_single_sensor_flag);
}

TEST_F(KinematicChecksTest, BySensor_GnssLost_TheAccelerometerCallsAlone) {
    launch();
    for (int i = 0; i < 30; i++) {          // descending, short of 15 m/s
        setMockMillis(200 + i * 2);
        callSensor(-10.0f, 1.4f, false, false, 0.0f, false);
    }
    ASSERT_FALSE(kc.apogee_flag);
    for (int i = 0; i < 30; i++) {          // past it
        setMockMillis(260 + i * 2);
        callSensor(-16.0f, 1.4f, false, false, 0.0f, false);
    }
    EXPECT_TRUE(kc.apogee_flag);
    EXPECT_TRUE(kc.apogee_single_sensor_flag);
}

TEST_F(KinematicChecksTest, BySensor_ImuDown_GnssCallsAlone) {
    launch();
    for (int i = 0; i < 30; i++) {          // the normal voter passes, but alone
        setMockMillis(200 + i * 2);
        callSensor(0.0f, 1.4f, false, true, -10.0f, false, /*inertial_healthy*/ false);
    }
    EXPECT_TRUE(kc.gps_apogee_flag);
    ASSERT_FALSE(kc.apogee_flag);
    for (int i = 0; i < 30; i++) {
        setMockMillis(260 + i * 2);
        callSensor(0.0f, 1.4f, false, true, -16.0f, false, false);
    }
    EXPECT_TRUE(kc.apogee_flag);
    EXPECT_TRUE(kc.apogee_single_sensor_flag);
}

TEST_F(KinematicChecksTest, BySensor_PitchNeverCallsAlone) {
    // Below the range with the accelerometer down there is no gyro either
    // (one InertialVertical); with only the barometer, the backstop decides.
    launch();
    for (int i = 0; i < 60; i++) {
        setMockMillis(200 + i * 2);
        callSensor(-30.0f, -1.0f, true, false, 0.0f, /*baro_healthy*/ true, /*inertial*/ false);
    }
    EXPECT_FALSE(kc.pitch_apogee_flag);
    EXPECT_FALSE(kc.apogee_flag);
}

TEST_F(KinematicChecksTest, BySensor_ImuAlone_ItsAccelerometersClearDescentCalls_WhateverItsPitch) {
    // Below the range with the barometer and GNSS gone, the IMU is the one
    // sensor left.  Its pitch shares the accelerometer's attitude, so a
    // nose-up pitch is no second opinion: the clear descent calls alone.
    // (Counted as two sensors, they disagreed and nothing ever called.)
    launch();
    for (int i = 0; i < 60; i++) {
        setMockMillis(200 + i * 2);
        callSensor(-30.0f, 1.4f, true, false, 0.0f, /*baro_healthy*/ false);
    }
    EXPECT_TRUE(kc.apogee_flag);
    EXPECT_TRUE(kc.apogee_single_sensor_flag);
}

TEST_F(KinematicChecksTest, BySensor_InThePresenceOfASecondSensor_NoSingleCall) {
    // A clear descent on the accelerometer with the barometer available and
    // disagreeing: one of two, not a lone call.
    launch();
    for (int i = 0; i < 60; i++) {
        setMockMillis(200 + i * 2);
        callSensor(-30.0f, 1.4f, true, false, 0.0f, /*baro_healthy*/ true);
    }
    EXPECT_FALSE(kc.apogee_flag);
    EXPECT_FALSE(kc.apogee_single_sensor_flag);
}

TEST_F(KinematicChecksTest, BySensor_ResetClearsTheSingleSensorCall) {
    launch();
    for (int i = 0; i < 30; i++) {
        setMockMillis(200 + i * 2);
        callSensor(-16.0f, 1.4f, false, false, 0.0f, false);
    }
    ASSERT_TRUE(kc.apogee_single_sensor_flag);
    kc.reset();
    EXPECT_FALSE(kc.apogee_single_sensor_flag);
    EXPECT_FALSE(kc.apogee_flag);
}

TEST_F(KinematicChecksTest, GpsApogeeCountHi_TwoOfTheBoardsFixes) {
    // The gnss-sdr-dev board's fix comes once a second: two descending fixes
    // make the GPS voter, not four (the owner's 2 s bar, above the
    // barometer's range where GNSS is one of two sensors left).
    kc.setGpsApogeeFreshMs(1500);
    kc.setGpsApogeeCountHi(2);
    launch();
    uint32_t t = 200;
    for (int fix = 0; fix < 2; fix++) {
        for (int i = 0; i < 500; i++, t += 2) {
            setMockMillis(t);
            callSensor(-2.0f, 1.4f, false, /*new_gps*/ i == 0, -2.0f, false);
        }
        if (fix == 0) {
            EXPECT_FALSE(kc.gps_apogee_flag) << "one fix is not enough";
        }
    }
    EXPECT_TRUE(kc.gps_apogee_flag);
    EXPECT_TRUE(kc.apogee_flag) << "the accelerometer and GNSS agree above the barometer's range";
}

// ── #1730: launchCounting() on the as-flown boost and with no IMU ──

// The FC holds its Out Computer poll while this is true: on the 2026-05-17
// boost it counts in one unbroken run up to the latch, well inside the
// poll hold's 1 s cap, and stops at the latch.
TEST_F(KinematicChecksTest, LaunchCounting_RealBoost_OneRunUpToTheLatch) {
    int run_start = -1, latched_at = -1;
    for (int i = 0; i < kBoost20260517Rp54_n; i++) {
        setMockMillis(kBoost20260517Rp54_t_ms[i]);
        float pos[3] = {0, 0, 0}, vel[3] = {0, 0, 0};
        const bool was_counting = kc.launchCounting();
        kc.kinematicChecks(kBoost20260517Rp54_palt[i], kBoost20260517Rp54_accel[i], pos, vel, 0.0f,
                           kBoost20260517Rp54_baro_new[i] != 0);
        if (kc.launch_flag) { latched_at = i; break; }
        if (kc.launchCounting() && !was_counting) run_start = i;
    }
    ASSERT_GE(latched_at, 0);
    ASSERT_GE(run_start, 0);
    EXPECT_LE(run_start, kBoost20260517Rp54_boost0);
    EXPECT_FALSE(kc.launchCounting());
    const int run_ms = (int)kBoost20260517Rp54_t_ms[latched_at] - (int)kBoost20260517Rp54_t_ms[run_start];
    EXPECT_LT(run_ms, 1000) << "the poll hold's cap (OcPollHold::kMaxHoldMs)";
}

TEST_F(KinematicChecksTest, LaunchCounting_DeadIMU_BaroClimbCounts) {
    bool counted = false;
    for (int i = 0; i < 3000 && !kc.launch_flag; i++) {
        setMockMillis(i);
        DEAD_IMU_TICK(20.0f * i * 1e-3f);
        counted = counted || kc.launchCounting();
    }
    EXPECT_TRUE(counted);
    EXPECT_TRUE(kc.launch_flag);
    EXPECT_FALSE(kc.launchCounting());
}
