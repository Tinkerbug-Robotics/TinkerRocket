// Staging and air start: when an ascent pyro channel fires
// (TR_RocketComputerTypes/PyroAscentPolicy.h), and the config check for the
// ascent modes (PyroConfigGate.h).
//
// An ascent channel lights a motor or drops a stage in the climb. It fires a
// delay after launch or after the first burnout, only before apogee, never on
// a flight resumed after a reboot, only if the nose stayed within its
// since-launch tilt on every pass since launch (latched), and only if, when
// the delay runs, it is at least its min height above the pad, climbing at
// its min climb or more, and within its tilt when it fires. Locked out is for
// the flight.
//
// The since-launch tilt, min height and min climb are settings since
// 2026-12-06. The tests that pass the tilt alone (the uint8_t overloads) are a
// config from before them: it latches that tilt from launch and holds the
// 15 m and 15 m/s floors, as every ascent channel did; they are kept as they
// were written, to show such a config flies unchanged.

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>

#include "PyroAscentPolicy.h"
#include "PyroConfigGate.h"
#include "RocketComputerTypes.h"

using PyroAscent::Channel;
using PyroAscent::Inputs;
using PyroAscent::Lockout;
using PyroAscent::Verdict;

namespace {

constexpr uint8_t kLaunch  = PYRO_TRIGGER_TIME_AFTER_LAUNCH;
constexpr uint8_t kBurnout = PYRO_TRIGGER_TIME_AFTER_BURNOUT;
constexpr float   kNaN     = std::numeric_limits<float>::quiet_NaN();

// A healthy climb: upright, 100 m up, 80 m/s, T+t, burnout at T+2 s.
Inputs climb(uint32_t t_ms)
{
    Inputs in;
    in.since_launch_ms  = t_ms;
    in.burnout          = t_ms >= 2000;
    in.since_burnout_ms = in.burnout ? t_ms - 2000 : 0;
    in.imu_healthy      = true;
    in.tilt_deg         = 5.0f;
    in.speed_up_mps     = 80.0f;
    in.height_m         = 100.0f;
    return in;
}

// Step a channel every 10 ms from launch to `end_ms` with `in_at(t)`, and
// return the first non-Wait verdict and when.
template <typename F>
std::pair<Verdict, uint32_t> fly(Channel& c, uint8_t mode, float delay_s, uint8_t tilt,
                                 uint32_t end_ms, F in_at)
{
    for (uint32_t t = 0; t <= end_ms; t += 10)
    {
        const Verdict v = PyroAscent::step(c, mode, delay_s, tilt, in_at(t));
        if (v != Verdict::Wait) return { v, t };
    }
    return { Verdict::Wait, end_ms };
}

}  // namespace

// ---------------------------------------------------------------------------
// The modes and the config check
// ---------------------------------------------------------------------------

TEST(PyroAscentModes, LaunchAndBurnoutAreAscentModesAndTheRecoveryOnesAreNot)
{
    EXPECT_TRUE(pyroTriggerIsAscent(kLaunch));
    EXPECT_TRUE(pyroTriggerIsAscent(kBurnout));
    EXPECT_FALSE(pyroTriggerIsAscent(PYRO_TRIGGER_TIME_AFTER_APOGEE));
    EXPECT_FALSE(pyroTriggerIsAscent(PYRO_TRIGGER_ALTITUDE_ON_DESCENT));
    for (int m = 4; m < 256; ++m) EXPECT_FALSE(pyroTriggerIsAscent((uint8_t)m)) << m;
    // Wire values: the apps send these numbers.
    EXPECT_EQ(kLaunch, 2);
    EXPECT_EQ(kBurnout, 3);
}

TEST(PyroAscentConfig, ADelayFromZeroTo60SecondsWithATiltFrom1To45IsAccepted)
{
    for (uint8_t mode : { kLaunch, kBurnout })
        for (float v : { 0.0f, 0.25f, 1.0f, 12.5f, PYRO_ASCENT_MAX_DELAY_S })
            for (uint8_t t : { (uint8_t)1, (uint8_t)20, PYRO_ASCENT_MAX_TILT_DEG })
                EXPECT_EQ(pyroTriggerRc(mode, v, t), PYRO_CFG_OK) << int(mode) << " " << v << " " << int(t);
}

TEST(PyroAscentConfig, ANegativeOrLongerDelayIsRefused)
{
    for (uint8_t mode : { kLaunch, kBurnout })
        for (float v : { -0.01f, -1.0f, 60.01f, 120.0f, 500.0f })
            EXPECT_EQ(pyroTriggerRc(mode, v, 20), PYRO_CFG_REJ_ASCENT_DELAY) << int(mode) << " " << v;
}

TEST(PyroAscentConfig, ATiltLockoutOfZeroOrOver45IsRefused)
{
    // 0 is "not set": what an older app's 24-byte frame carries after the OC
    // zero-fills its tail. An ascent channel with no lockout is never flown.
    for (uint8_t mode : { kLaunch, kBurnout })
        for (int t : { 0, 46, 90, 255 })
            EXPECT_EQ(pyroTriggerRc(mode, 1.0f, (uint8_t)t), PYRO_CFG_REJ_TILT) << int(mode) << " " << t;
    // The two-argument form is the no-ascent-settings caller: refused.
    EXPECT_EQ(pyroTriggerRc(kLaunch, 1.0f), PYRO_CFG_REJ_TILT);
}

TEST(PyroAscentConfig, ANonFiniteDelayIsRefused)
{
    EXPECT_EQ(pyroTriggerRc(kLaunch, kNaN, 20), PYRO_CFG_REJ_VALUE);
    EXPECT_EQ(pyroTriggerRc(kBurnout, std::numeric_limits<float>::infinity(), 20), PYRO_CFG_REJ_VALUE);
}

TEST(PyroAscentConfig, ARecoveryChannelIgnoresTheTilt)
{
    for (int t : { 0, 20, 255 })
    {
        EXPECT_EQ(pyroTriggerRc(PYRO_TRIGGER_TIME_AFTER_APOGEE, 1.0f, (uint8_t)t), PYRO_CFG_OK);
        EXPECT_EQ(pyroTriggerRc(PYRO_TRIGGER_ALTITUDE_ON_DESCENT, 150.0f, (uint8_t)t), PYRO_CFG_OK);
    }
}

TEST(PyroAscentConfig, TheFrameCheckReadsEachChannelsTilt)
{
    PyroConfigFrame f{};
    f.config.ch1_enabled = 1; f.config.ch1_trigger_mode = PYRO_TRIGGER_TIME_AFTER_APOGEE;
    f.config.ch2_enabled = 1; f.config.ch2_trigger_mode = PYRO_TRIGGER_ALTITUDE_ON_DESCENT;
    f.config.ch2_trigger_value = 150.0f;
    f.config.ch3_enabled = 1; f.config.ch3_trigger_mode = kBurnout; f.config.ch3_trigger_value = 1.0f;
    f.config.ch4_enabled = 1; f.config.ch4_trigger_mode = kLaunch;  f.config.ch4_trigger_value = 0.8f;
    f.ascent.max_tilt_deg[2] = 20;
    f.ascent.max_tilt_deg[3] = 15;
    EXPECT_EQ(pyroConfigCheck(f).rc, PYRO_CFG_OK);

    f.ascent.max_tilt_deg[3] = 0;
    const PyroConfigVerdict v = pyroConfigCheck(f);
    EXPECT_EQ(v.rc, PYRO_CFG_REJ_TILT);
    EXPECT_EQ(v.channel, 4);

    // The 24-byte config alone (no tail): its ascent channels are refused.
    f.ascent.max_tilt_deg[3] = 15;
    EXPECT_EQ(pyroConfigCheck(f.config).rc, PYRO_CFG_REJ_TILT);
    EXPECT_EQ(pyroConfigCheck(f.config).channel, 3);

    // A disabled ascent channel is never checked, tilt or not.
    f.config.ch3_enabled = 0; f.config.ch4_enabled = 0;
    EXPECT_EQ(pyroConfigCheck(f.config).rc, PYRO_CFG_OK);
}

TEST(PyroAscentConfig, TheFrameIsThe24ByteConfigThenFourTiltsThenTheLimits)
{
    EXPECT_EQ(sizeof(PyroConfigFrame), 76u);
    EXPECT_EQ(offsetof(PyroConfigFrame, config), 0u);
    EXPECT_EQ(offsetof(PyroConfigFrame, ascent), 24u);
    EXPECT_EQ(offsetof(PyroConfigFrame, limits), 28u);
    EXPECT_EQ(offsetof(PyroAscentLimitsData, max_tilt_ever_deg), 0u);
    EXPECT_EQ(offsetof(PyroAscentLimitsData, min_height_m), 4u);
    EXPECT_EQ(offsetof(PyroAscentLimitsData, min_climb_mps), 20u);
    PyroConfigFrame f{};
    f.ascent.max_tilt_deg[0] = 11; f.ascent.max_tilt_deg[3] = 44;
    f.limits.max_tilt_ever_deg[0] = 61; f.limits.max_tilt_ever_deg[3] = 89;
    f.limits.min_height_m[3] = 30.5f;
    f.limits.min_climb_mps[0] = 20.0f;
    const uint8_t* b = reinterpret_cast<const uint8_t*>(&f);
    EXPECT_EQ(b[24], 11);
    EXPECT_EQ(b[27], 44);
    EXPECT_EQ(b[28], 61);
    EXPECT_EQ(b[31], 89);
    float h3 = 0.0f, c0 = 0.0f;
    std::memcpy(&h3, b + 32 + 12, 4);
    std::memcpy(&c0, b + 48, 4);
    EXPECT_FLOAT_EQ(h3, 30.5f);
    EXPECT_FLOAT_EQ(c0, 20.0f);
    EXPECT_EQ(pyroConfigChannel(f, 0).ascent.max_tilt_deg, 11);
    EXPECT_EQ(pyroConfigChannel(f, 3).ascent.max_tilt_deg, 44);
    EXPECT_EQ(pyroConfigChannel(f, 0).ascent.max_tilt_ever_deg, 61);
    EXPECT_FLOAT_EQ(pyroConfigChannel(f, 3).ascent.min_height_m, 30.5f);
    EXPECT_FLOAT_EQ(pyroConfigChannel(f, 0).ascent.min_climb_mps, 20.0f);
}

TEST(PyroAscentConfig, PadHealthIsBadForAnAscentChannelWithNoLockout)
{
    EXPECT_EQ(pyroChannelHealth(true, kBurnout, 1.0f, true, true, 20), SH_OK);
    EXPECT_EQ(pyroChannelHealth(true, kBurnout, 1.0f, true, true, 0), SH_BAD);
    EXPECT_EQ(pyroChannelHealth(true, kBurnout, 1.0f, true, true), SH_BAD);
    EXPECT_EQ(pyroChannelHealth(true, kLaunch, 1.0f, false, false, 20), SH_DEGRADED);
    EXPECT_EQ(pyroChannelHealth(true, kLaunch, 1.0f, true, false, 20), SH_BAD);
    EXPECT_EQ(pyroChannelHealth(false, kLaunch, 1.0f, true, true, 0), SH_NA);
}

TEST(PyroAscentConfig, TheRuleNamesStateTheBounds)
{
    EXPECT_NE(std::string(pyroConfigRcName(PYRO_CFG_REJ_ASCENT_DELAY)).find("0-60 s"), std::string::npos);
    EXPECT_NE(std::string(pyroConfigRcName(PYRO_CFG_REJ_TILT)).find("1-45 deg"), std::string::npos);
    EXPECT_NE(std::string(pyroConfigRcName(PYRO_CFG_REJ_MODE)).find("0-3"), std::string::npos);
    EXPECT_EQ(PYRO_ASCENT_MAX_DELAY_S, 60.0f);
    EXPECT_EQ(PYRO_ASCENT_MAX_TILT_DEG, 45);
}

// ---------------------------------------------------------------------------
// The tilt from the IMU's pitch
// ---------------------------------------------------------------------------

TEST(PyroAscentTilt, TiltIsNinetyLessTheNosesElevation)
{
    const float pi = 3.14159265358979f;
    EXPECT_NEAR(PyroAscent::tiltFromPitchDeg(pi / 2), 0.0f, 1e-4f);    // straight up
    EXPECT_NEAR(PyroAscent::tiltFromPitchDeg(0.0f), 90.0f, 1e-4f);     // level
    EXPECT_NEAR(PyroAscent::tiltFromPitchDeg(-pi / 2), 180.0f, 1e-4f); // straight down
    EXPECT_NEAR(PyroAscent::tiltFromPitchDeg(70.0f * pi / 180.0f), 20.0f, 1e-3f);
}

// ---------------------------------------------------------------------------
// When it fires
// ---------------------------------------------------------------------------

TEST(PyroAscentStep, AnAirStartFiresItsDelayAfterLaunch)
{
    Channel c;
    const auto r = fly(c, kLaunch, 1.5f, 20, 10000, climb);
    EXPECT_EQ(r.first, Verdict::Fire);
    EXPECT_EQ(r.second, 1500u);
    EXPECT_EQ(c.lockout, Lockout::None);
}

TEST(PyroAscentStep, ASustainerFiresItsDelayAfterTheFirstBurnout)
{
    Channel c;
    const auto r = fly(c, kBurnout, 1.0f, 20, 10000, climb);   // burnout at T+2 s
    EXPECT_EQ(r.first, Verdict::Fire);
    EXPECT_EQ(r.second, 3000u);
}

TEST(PyroAscentStep, NoBurnoutNoFire)
{
    Channel c;
    const auto r = fly(c, kBurnout, 0.0f, 20, 5000, [](uint32_t t) {
        Inputs in = climb(t);
        in.burnout = false;
        in.since_burnout_ms = 0;
        return in;
    });
    EXPECT_EQ(r.first, Verdict::Wait);
}

TEST(PyroAscentStep, ADelayOfZeroAfterBurnoutFiresOnTheBurnoutPass)
{
    Channel c;
    const auto r = fly(c, kBurnout, 0.0f, 20, 10000, climb);
    EXPECT_EQ(r.first, Verdict::Fire);
    EXPECT_EQ(r.second, 2000u);
}

TEST(PyroAscentStep, WaitsWhileNotDueAndChangesNothing)
{
    Channel c;
    EXPECT_EQ(PyroAscent::step(c, kLaunch, 2.0f, 20, climb(1990)), Verdict::Wait);
    EXPECT_EQ(c.lockout, Lockout::None);
    EXPECT_EQ(PyroAscent::step(c, kLaunch, 2.0f, 20, climb(2000)), Verdict::Fire);
}

// ---------------------------------------------------------------------------
// The tilt latch
// ---------------------------------------------------------------------------

TEST(PyroAscentStep, OnePassOverTheTiltLocksItOutEvenIfItComesBackUpright)
{
    // 22 deg at T+0.5 s for one 10 ms pass, upright again after: the sustainer
    // due at burnout + 1 s never fires.
    Channel c;
    const auto r = fly(c, kBurnout, 1.0f, 20, 10000, [](uint32_t t) {
        Inputs in = climb(t);
        if (t == 500) in.tilt_deg = 22.0f;
        return in;
    });
    EXPECT_EQ(r.first, Verdict::LockedOut);
    EXPECT_EQ(r.second, 500u);
    EXPECT_EQ(c.lockout, Lockout::Tilt);
    EXPECT_FLOAT_EQ(c.tilt_at_lock, 22.0f);
    // And it stays locked out on every later pass, due or not.
    for (uint32_t t = 510; t < 6000; t += 10)
        EXPECT_EQ(PyroAscent::step(c, kBurnout, 1.0f, 20, climb(t)), Verdict::LockedOut) << t;
}

TEST(PyroAscentStep, AtTheLimitExactlyIsStillUnder)
{
    Channel c;
    const auto r = fly(c, kLaunch, 1.0f, 20, 5000, [](uint32_t t) {
        Inputs in = climb(t);
        in.tilt_deg = 20.0f;
        return in;
    });
    EXPECT_EQ(r.first, Verdict::Fire);
    EXPECT_FLOAT_EQ(c.max_tilt_seen, 20.0f);
}

TEST(PyroAscentStep, EachChannelHasItsOwnLockout)
{
    // 25 deg at T+1 s: the 20-deg channel is out, the 30-deg one fires.
    auto in_at = [](uint32_t t) {
        Inputs in = climb(t);
        if (t >= 1000) in.tilt_deg = 25.0f;
        return in;
    };
    Channel tight, loose;
    EXPECT_EQ(fly(tight, kBurnout, 1.0f, 20, 10000, in_at).first, Verdict::LockedOut);
    EXPECT_EQ(fly(loose, kBurnout, 1.0f, 30, 10000, in_at).first, Verdict::Fire);
}

TEST(PyroAscentStep, NoAttitudeOnAnyPassLocksItOut)
{
    // The IMU estimate fails (a gap, a railed gyro, a frame the thrust axis
    // disproved): no tilt to check, so the motor is not lit.
    for (int which = 0; which < 2; ++which)
    {
        Channel c;
        const auto r = fly(c, kLaunch, 2.0f, 20, 5000, [which](uint32_t t) {
            Inputs in = climb(t);
            if (t >= 800)
            {
                if (which == 0) in.imu_healthy = false;
                else in.tilt_deg = std::numeric_limits<float>::quiet_NaN();
            }
            return in;
        });
        EXPECT_EQ(r.first, Verdict::LockedOut) << which;
        EXPECT_EQ(r.second, 800u) << which;
        EXPECT_EQ(c.lockout, Lockout::AttitudeLost) << which;
    }
}

TEST(PyroAscentStep, AnIMUThatNeverFlewLocksItOutAtLaunch)
{
    // InertialVertical with no still pad moment before launch never flies.
    Channel c;
    Inputs in = climb(0);
    in.imu_healthy = false;
    EXPECT_EQ(PyroAscent::step(c, kBurnout, 1.0f, 20, in), Verdict::LockedOut);
    EXPECT_EQ(c.lockout, Lockout::AttitudeLost);
}

// ---------------------------------------------------------------------------
// The hard floors, when the delay runs
// ---------------------------------------------------------------------------

TEST(PyroAscentStep, UnderTheHeightFloorWhenDueLocksItOut)
{
    // A vehicle hung on the rail with its motor burning: launch called,
    // 2 m up, barely moving.
    Channel c;
    const auto r = fly(c, kLaunch, 1.0f, 20, 5000, [](uint32_t t) {
        Inputs in = climb(t);
        in.height_m = 2.0f;
        in.speed_up_mps = 0.5f;
        return in;
    });
    EXPECT_EQ(r.first, Verdict::LockedOut);
    EXPECT_EQ(r.second, 1000u);
    EXPECT_EQ(c.lockout, Lockout::Height);
    EXPECT_FLOAT_EQ(c.height_at_due, 2.0f);
}

TEST(PyroAscentStep, UnderTheClimbFloorWhenDueLocksItOut)
{
    // A sustainer whose delay runs near apogee: high, upright, but slow.
    Channel c;
    Inputs in = climb(8000);
    in.speed_up_mps = 12.0f;
    EXPECT_EQ(PyroAscent::step(c, kBurnout, 6.0f, 20, in), Verdict::LockedOut);
    EXPECT_EQ(c.lockout, Lockout::Speed);
    EXPECT_FLOAT_EQ(c.speed_at_due, 12.0f);
}

TEST(PyroAscentStep, TheFloorsAreReadOnlyWhenDue)
{
    // Low and slow off the rail is normal; only the moment the delay runs counts.
    Channel c;
    const auto r = fly(c, kLaunch, 1.0f, 20, 5000, [](uint32_t t) {
        Inputs in = climb(t);
        in.height_m = t * 0.03f;           // 30 m at T+1 s
        in.speed_up_mps = t * 0.06f;       // 60 m/s at T+1 s
        return in;
    });
    EXPECT_EQ(r.first, Verdict::Fire);
    EXPECT_EQ(r.second, 1000u);
}

TEST(PyroAscentStep, AtTheFloorsExactlyItFires)
{
    Channel c;
    Inputs in = climb(1000);
    in.height_m = PYRO_ASCENT_MIN_HEIGHT_M;
    in.speed_up_mps = PYRO_ASCENT_MIN_SPEED_UP_MPS;
    EXPECT_EQ(PyroAscent::step(c, kLaunch, 1.0f, 20, in), Verdict::Fire);
}

TEST(PyroAscentStep, TheFloorsAreFifteenMetersAndFifteenMetersPerSecond)
{
    // Owner's decision 2026-11-30: hard constraints, not settings. The apps
    // state these numbers; tests/unit/test_pyro_config_gate_wiring.py pins them.
    EXPECT_EQ(PYRO_ASCENT_MIN_HEIGHT_M, 15.0f);
    EXPECT_EQ(PYRO_ASCENT_MIN_SPEED_UP_MPS, 15.0f);
}

TEST(PyroAscentStep, NonFiniteHeightOrClimbLocksItOut)
{
    Channel a, b;
    Inputs in = climb(1000);
    in.height_m = kNaN;
    EXPECT_EQ(PyroAscent::step(a, kLaunch, 1.0f, 20, in), Verdict::LockedOut);
    EXPECT_EQ(a.lockout, Lockout::Height);
    in = climb(1000);
    in.speed_up_mps = kNaN;
    EXPECT_EQ(PyroAscent::step(b, kLaunch, 1.0f, 20, in), Verdict::LockedOut);
    EXPECT_EQ(b.lockout, Lockout::Speed);
}

// ---------------------------------------------------------------------------
// Apogee and restored flights
// ---------------------------------------------------------------------------

TEST(PyroAscentStep, ApogeeBeforeTheDelayLocksItOut)
{
    Channel c;
    const auto r = fly(c, kBurnout, 20.0f, 20, 30000, [](uint32_t t) {
        Inputs in = climb(t);
        in.apogee = t >= 12000;
        return in;
    });
    EXPECT_EQ(r.first, Verdict::LockedOut);
    EXPECT_EQ(r.second, 12000u);
    EXPECT_EQ(c.lockout, Lockout::Apogee);
}

TEST(PyroAscentStep, ARestoredFlightNeverFiresOne)
{
    // After an FC reboot in the air every input came from the previous boot.
    Channel c;
    Inputs in = climb(5000);
    in.restored_flight = true;
    EXPECT_EQ(PyroAscent::step(c, kLaunch, 1.0f, 20, in), Verdict::LockedOut);
    EXPECT_EQ(c.lockout, Lockout::Restored);
}

TEST(PyroAscentStep, AChannelTheCheckRefusesNeverFires)
{
    // Belt and braces: the config check refuses these before they are held.
    Channel a, b, d;
    EXPECT_EQ(PyroAscent::step(a, kLaunch, 1.0f, 0, climb(2000)), Verdict::LockedOut);
    EXPECT_EQ(a.lockout, Lockout::Config);
    EXPECT_EQ(PyroAscent::step(b, kLaunch, 90.0f, 20, climb(2000)), Verdict::LockedOut);
    EXPECT_EQ(b.lockout, Lockout::Config);
    EXPECT_EQ(PyroAscent::step(d, PYRO_TRIGGER_TIME_AFTER_APOGEE, 1.0f, 20, climb(2000)),
              Verdict::LockedOut);
    EXPECT_EQ(d.lockout, Lockout::Config);
}

TEST(PyroAscentStep, ResetClearsTheLatchForTheNextFlight)
{
    Channel c;
    Inputs in = climb(500);
    in.tilt_deg = 40.0f;
    EXPECT_EQ(PyroAscent::step(c, kLaunch, 1.0f, 20, in), Verdict::LockedOut);
    PyroAscent::reset(c);
    EXPECT_EQ(c.lockout, Lockout::None);
    EXPECT_EQ(fly(c, kLaunch, 1.0f, 20, 5000, climb).first, Verdict::Fire);
}

TEST(PyroAscentStep, EveryLockoutHasAName)
{
    for (int l = 0; l <= 8; ++l)
        EXPECT_STRNE(PyroAscent::lockoutName((Lockout)l), "unknown") << l;
}

TEST(PyroAscentStep, AFlightWithBothKindsLightsTheAirStartAndTheSustainer)
{
    // Outboards at T+0.6 s (at 5 g: ~9 m and ~29 m/s then -- under the height
    // floor, so locked out) and at T+1.0 s (~25 m, ~49 m/s: fires); the
    // sustainer at burnout (T+2 s) + 1.5 s.
    auto in_at = [](uint32_t t) {
        Inputs in = climb(t);
        const float s = t * 1e-3f;
        in.speed_up_mps = s <= 2.0f ? 49.0f * s : 98.0f - 9.8f * (s - 2.0f);
        in.height_m = s <= 2.0f ? 24.5f * s * s : 98.0f + 98.0f * (s - 2.0f);
        return in;
    };
    Channel early, ok, sustainer;
    EXPECT_EQ(fly(early, kLaunch, 0.6f, 20, 10000, in_at).first, Verdict::LockedOut);
    EXPECT_EQ(early.lockout, Lockout::Height);
    const auto a = fly(ok, kLaunch, 1.0f, 20, 10000, in_at);
    EXPECT_EQ(a.first, Verdict::Fire);
    EXPECT_EQ(a.second, 1000u);
    const auto s = fly(sustainer, kBurnout, 1.5f, 20, 10000, in_at);
    EXPECT_EQ(s.first, Verdict::Fire);
    EXPECT_EQ(s.second, 3500u);
}

// ---------------------------------------------------------------------------
// Waiting its turn (one group at a time, 2026-12-02)
// ---------------------------------------------------------------------------

TEST(PyroAscentQueued, StaysClearWhileTheVehicleStaysUpright)
{
    Channel c;
    ASSERT_EQ(PyroAscent::step(c, kLaunch, 1.0f, 20, climb(1000)), Verdict::Fire);
    for (uint32_t t = 1010; t <= 2400; t += 10)
        EXPECT_EQ(PyroAscent::queued(c, 20, climb(t)), Verdict::Fire) << t;
    EXPECT_EQ(c.lockout, Lockout::None);
}

TEST(PyroAscentQueued, OnePassOverTheTiltWhileWaitingLocksItOut)
{
    Channel c;
    ASSERT_EQ(PyroAscent::step(c, kLaunch, 1.0f, 20, climb(1000)), Verdict::Fire);
    Inputs over = climb(1200);
    over.tilt_deg = 22.0f;
    EXPECT_EQ(PyroAscent::queued(c, 20, over), Verdict::LockedOut);
    EXPECT_EQ(c.lockout, Lockout::Tilt);
    EXPECT_FLOAT_EQ(c.tilt_at_lock, 22.0f);
    EXPECT_EQ(PyroAscent::queued(c, 20, climb(1210)), Verdict::LockedOut) << "latched";
    EXPECT_EQ(PyroAscent::step(c, kLaunch, 1.0f, 20, climb(1220)), Verdict::LockedOut)
        << "back in Idle it never fires";
}

TEST(PyroAscentQueued, ApogeeOrNoAttitudeWhileWaitingLocksItOut)
{
    Channel a;
    ASSERT_EQ(PyroAscent::step(a, kBurnout, 0.5f, 20, climb(2500)), Verdict::Fire);
    Inputs at_apogee = climb(2600);
    at_apogee.apogee = true;
    EXPECT_EQ(PyroAscent::queued(a, 20, at_apogee), Verdict::LockedOut);
    EXPECT_EQ(a.lockout, Lockout::Apogee);

    Channel b;
    ASSERT_EQ(PyroAscent::step(b, kBurnout, 0.5f, 20, climb(2500)), Verdict::Fire);
    Inputs lost = climb(2600);
    lost.imu_healthy = false;
    EXPECT_EQ(PyroAscent::queued(b, 20, lost), Verdict::LockedOut);
    EXPECT_EQ(b.lockout, Lockout::AttitudeLost);
}

TEST(PyroAscentQueued, TheFloorsAreNotReadAgainWhileWaiting)
{
    // Read once when the delay ran (TheFloorsAreReadOnlyWhenDue): a climb that
    // falls under the floor while the channel waits does not lock it out.
    Channel c;
    ASSERT_EQ(PyroAscent::step(c, kLaunch, 1.0f, 20, climb(1000)), Verdict::Fire);
    Inputs slow = climb(1400);
    slow.speed_up_mps = 5.0f;
    slow.height_m     = 10.0f;
    EXPECT_EQ(PyroAscent::queued(c, 20, slow), Verdict::Fire);
    EXPECT_FLOAT_EQ(c.speed_at_due, 80.0f);
    EXPECT_FLOAT_EQ(c.height_at_due, 100.0f);
}

// ---------------------------------------------------------------------------
// The ascent limits as settings (owner, 2026-12-06): the since-launch tilt
// and the tilt when it fires apart, and the height and climb per channel
// ---------------------------------------------------------------------------

namespace {

PyroAscentLimits limits(uint8_t when_it_fires, uint8_t since_launch,
                        float min_height_m = 15.0f, float min_climb_mps = 15.0f)
{
    PyroAscentLimits l;
    l.max_tilt_deg      = when_it_fires;
    l.max_tilt_ever_deg = since_launch;
    l.min_height_m      = min_height_m;
    l.min_climb_mps     = min_climb_mps;
    return l;
}

template <typename F>
std::pair<Verdict, uint32_t> flyLimits(Channel& c, uint8_t mode, float delay_s,
                                       const PyroAscentLimits& lim, uint32_t end_ms, F in_at)
{
    for (uint32_t t = 0; t <= end_ms; t += 10)
    {
        const Verdict v = PyroAscent::step(c, mode, delay_s, lim, in_at(t));
        if (v != Verdict::Wait) return { v, t };
    }
    return { Verdict::Wait, end_ms };
}

}  // namespace

TEST(PyroAscentLimitsConfig, TheSinceLaunchTiltRunsFromTheTiltWhenItFiresTo90)
{
    EXPECT_EQ(pyroAscentLimitsRc(limits(20, 60)), PYRO_CFG_OK);
    EXPECT_EQ(pyroAscentLimitsRc(limits(20, 20)), PYRO_CFG_OK) << "equal is the old latch";
    EXPECT_EQ(pyroAscentLimitsRc(limits(20, 90)), PYRO_CFG_OK);
    EXPECT_EQ(pyroAscentLimitsRc(limits(45, 45)), PYRO_CFG_OK);
    EXPECT_EQ(pyroAscentLimitsRc(limits(20, 19)), PYRO_CFG_REJ_TILT_EVER) << "the two swapped";
    EXPECT_EQ(pyroAscentLimitsRc(limits(20, 91)), PYRO_CFG_REJ_TILT_EVER);
    EXPECT_EQ(pyroAscentLimitsRc(limits(20, 255)), PYRO_CFG_REJ_TILT_EVER);
    EXPECT_EQ(pyroAscentLimitsRc(limits(20, 0)), PYRO_CFG_OK) << "0 = not given";
    EXPECT_EQ(pyroAscentLimitsRc(limits(0, 60)), PYRO_CFG_REJ_TILT)
        << "the tilt when it fires is still required";
    EXPECT_EQ(pyroAscentLimitsRc(limits(46, 60)), PYRO_CFG_REJ_TILT);
}

TEST(PyroAscentLimitsConfig, TheHeightAndClimbRunFrom3To10000mAnd3To1000mps)
{
    EXPECT_EQ(pyroAscentLimitsRc(limits(20, 60, 3.0f, 3.0f)), PYRO_CFG_OK);
    EXPECT_EQ(pyroAscentLimitsRc(limits(20, 60, 10000.0f, 1000.0f)), PYRO_CFG_OK);
    EXPECT_EQ(pyroAscentLimitsRc(limits(20, 60, 0.0f, 0.0f)), PYRO_CFG_OK) << "0 = not given";
    EXPECT_EQ(pyroAscentLimitsRc(limits(20, 60, 2.9f, 15.0f)), PYRO_CFG_REJ_MIN_HEIGHT);
    EXPECT_EQ(pyroAscentLimitsRc(limits(20, 60, 10000.5f, 15.0f)), PYRO_CFG_REJ_MIN_HEIGHT);
    EXPECT_EQ(pyroAscentLimitsRc(limits(20, 60, -15.0f, 15.0f)), PYRO_CFG_REJ_MIN_HEIGHT);
    EXPECT_EQ(pyroAscentLimitsRc(limits(20, 60, kNaN, 15.0f)), PYRO_CFG_REJ_MIN_HEIGHT);
    EXPECT_EQ(pyroAscentLimitsRc(limits(20, 60, 15.0f, 2.9f)), PYRO_CFG_REJ_MIN_CLIMB);
    EXPECT_EQ(pyroAscentLimitsRc(limits(20, 60, 15.0f, 1000.5f)), PYRO_CFG_REJ_MIN_CLIMB);
    EXPECT_EQ(pyroAscentLimitsRc(limits(20, 60, 15.0f, kNaN)), PYRO_CFG_REJ_MIN_CLIMB);
    EXPECT_EQ(pyroAscentLimitsRc(limits(20, 60, 15.0f,
                                        std::numeric_limits<float>::infinity())),
              PYRO_CFG_REJ_MIN_CLIMB);
}

TEST(PyroAscentLimitsConfig, TheFrameCheckReadsEachChannelsLimits)
{
    PyroConfigFrame f{};
    f.config.ch2_enabled = 1; f.config.ch2_trigger_mode = kLaunch; f.config.ch2_trigger_value = 1.0f;
    f.ascent.max_tilt_deg[1] = 20;
    f.limits.max_tilt_ever_deg[1] = 60;
    f.limits.min_height_m[1] = 30.0f;
    f.limits.min_climb_mps[1] = 20.0f;
    EXPECT_EQ(pyroConfigCheck(f).rc, PYRO_CFG_OK);
    f.limits.min_climb_mps[1] = 1.0f;
    EXPECT_EQ(pyroConfigCheck(f).rc, PYRO_CFG_REJ_MIN_CLIMB);
    EXPECT_EQ(pyroConfigCheck(f).channel, 2);
    f.limits.min_climb_mps[1] = 20.0f;
    f.limits.max_tilt_ever_deg[1] = 10;
    EXPECT_EQ(pyroConfigCheck(f).rc, PYRO_CFG_REJ_TILT_EVER);

    // A recovery channel carries limits nobody reads.
    PyroConfigFrame r{};
    r.config.ch1_enabled = 1; r.config.ch1_trigger_mode = PYRO_TRIGGER_TIME_AFTER_APOGEE;
    r.config.ch1_trigger_value = 1.0f;
    r.limits.min_height_m[0] = kNaN;
    r.limits.max_tilt_ever_deg[0] = 200;
    EXPECT_EQ(pyroConfigCheck(r).rc, PYRO_CFG_OK);

    // Pad health reads the same check.
    EXPECT_EQ(pyroChannelHealth(true, kLaunch, 1.0f, true, true, limits(20, 60, 30.0f, 20.0f)), SH_OK);
    EXPECT_EQ(pyroChannelHealth(true, kLaunch, 1.0f, true, true, limits(20, 60, 1.0f, 20.0f)), SH_BAD);
}

TEST(PyroAscentLimitsConfig, NotGivenFliesAsBeforeTheSettings)
{
    const PyroAscentLimits old = limits(20, 0, 0.0f, 0.0f);
    EXPECT_EQ(pyroAscentEverLimit(old), 20) << "the tilt when it fires, latched";
    EXPECT_FLOAT_EQ(pyroAscentMinHeight(old), 15.0f);
    EXPECT_FLOAT_EQ(pyroAscentMinClimb(old), 15.0f);
    const PyroAscentLimits set = limits(20, 60, 30.0f, 25.0f);
    EXPECT_EQ(pyroAscentEverLimit(set), 60);
    EXPECT_FLOAT_EQ(pyroAscentMinHeight(set), 30.0f);
    EXPECT_FLOAT_EQ(pyroAscentMinClimb(set), 25.0f);
    EXPECT_FLOAT_EQ(PYRO_ASCENT_MIN_HEIGHT_M, 15.0f) << "the default the apps offer";
    EXPECT_FLOAT_EQ(PYRO_ASCENT_MIN_SPEED_UP_MPS, 15.0f);
}

TEST(PyroAscentLimitsConfig, TheRuleNamesStateTheNewBounds)
{
    EXPECT_NE(std::string(pyroConfigRcName(PYRO_CFG_REJ_TILT_EVER)).find("90 deg"), std::string::npos);
    EXPECT_NE(std::string(pyroConfigRcName(PYRO_CFG_REJ_MIN_HEIGHT)).find("3-10000 m"), std::string::npos);
    EXPECT_NE(std::string(pyroConfigRcName(PYRO_CFG_REJ_MIN_CLIMB)).find("3-1000 m/s"), std::string::npos);
}

TEST(PyroAscentSinceLaunch, ATiltPastTheWhenItFiresLimitButUnderTheSinceLaunchOneDoesNotLatch)
{
    // 20 when it fires, 60 since launch: a 45-degree wobble at T+0.5 s, back
    // upright by the fire at T+1 s.
    Channel c;
    auto in_at = [](uint32_t t) {
        Inputs in = climb(t);
        if (t == 500) in.tilt_deg = 45.0f;
        return in;
    };
    const auto v = flyLimits(c, kLaunch, 1.0f, limits(20, 60), 5000, in_at);
    EXPECT_EQ(v.first, Verdict::Fire);
    EXPECT_EQ(v.second, 1000u);
    EXPECT_FLOAT_EQ(c.max_tilt_seen, 45.0f);

    // The same wobble with a config from before the settings (one number,
    // latched) locks it out, as it always did.
    Channel old;
    EXPECT_EQ(fly(old, kLaunch, 1.0f, 20, 5000, in_at).first, Verdict::LockedOut);
    EXPECT_EQ(old.lockout, Lockout::Tilt);
}

TEST(PyroAscentSinceLaunch, OnePassOverTheSinceLaunchTiltLatchesEvenIfItComesBack)
{
    Channel c;
    auto in_at = [](uint32_t t) {
        Inputs in = climb(t);
        if (t == 500) in.tilt_deg = 61.0f;
        return in;
    };
    const auto v = flyLimits(c, kLaunch, 1.0f, limits(20, 60), 5000, in_at);
    EXPECT_EQ(v.first, Verdict::LockedOut);
    EXPECT_EQ(v.second, 500u);
    EXPECT_EQ(c.lockout, Lockout::Tilt);
    EXPECT_FLOAT_EQ(c.tilt_at_lock, 61.0f);
}

TEST(PyroAscentAtFire, OverTheTiltWhenItFiresWhenDueLocksItOut)
{
    // 30 degrees all the way: under 60 since launch, over 20 when it fires.
    Channel c;
    auto tilted = [](uint32_t t) {
        Inputs in = climb(t);
        in.tilt_deg = 30.0f;
        return in;
    };
    const auto v = flyLimits(c, kLaunch, 1.0f, limits(20, 60), 5000, tilted);
    EXPECT_EQ(v.first, Verdict::LockedOut);
    EXPECT_EQ(v.second, 1000u) << "read when the delay runs, not before";
    EXPECT_EQ(c.lockout, Lockout::TiltAtFire);
    EXPECT_FLOAT_EQ(c.tilt_at_lock, 30.0f);
    EXPECT_STRNE(PyroAscent::lockoutName(Lockout::TiltAtFire), "unknown");

    // Locked out for the flight: it does not wait for the rocket to come back.
    EXPECT_EQ(PyroAscent::step(c, kLaunch, 1.0f, limits(20, 60), climb(1100)), Verdict::LockedOut);
}

TEST(PyroAscentAtFire, AtTheTiltWhenItFiresExactlyItFires)
{
    Channel c;
    auto at20 = [](uint32_t t) {
        Inputs in = climb(t);
        in.tilt_deg = 20.0f;
        return in;
    };
    EXPECT_EQ(flyLimits(c, kLaunch, 1.0f, limits(20, 60), 5000, at20).first, Verdict::Fire);
}

TEST(PyroAscentAtFire, WhileWaitingItsTurnTheTiltWhenItFiresIsReadOnEveryPass)
{
    Channel c;
    ASSERT_EQ(PyroAscent::step(c, kLaunch, 1.0f, limits(20, 60), climb(1000)), Verdict::Fire);
    EXPECT_EQ(PyroAscent::queued(c, limits(20, 60), climb(1100)), Verdict::Fire);
    Inputs leaning = climb(1200);
    leaning.tilt_deg = 25.0f;   // under 60 since launch, over 20 when it fires
    EXPECT_EQ(PyroAscent::queued(c, limits(20, 60), leaning), Verdict::LockedOut);
    EXPECT_EQ(c.lockout, Lockout::TiltAtFire);
    EXPECT_EQ(PyroAscent::queued(c, limits(20, 60), climb(1210)), Verdict::LockedOut) << "latched";
}

TEST(PyroAscentFloors, EachChannelHasItsOwnHeightAndClimb)
{
    // At T+1 s: 25 m up, 49 m/s.
    auto in_at = [](uint32_t t) {
        Inputs in = climb(t);
        const float s = t * 1e-3f;
        in.speed_up_mps = 49.0f * s;
        in.height_m = 24.5f * s * s;
        return in;
    };
    Channel low, high, fast;
    EXPECT_EQ(flyLimits(low, kLaunch, 1.0f, limits(20, 60, 20.0f, 40.0f), 5000, in_at).first,
              Verdict::Fire);
    EXPECT_EQ(flyLimits(high, kLaunch, 1.0f, limits(20, 60, 30.0f, 40.0f), 5000, in_at).first,
              Verdict::LockedOut);
    EXPECT_EQ(high.lockout, Lockout::Height);
    EXPECT_FLOAT_EQ(high.height_at_due, 24.5f);
    EXPECT_EQ(flyLimits(fast, kLaunch, 1.0f, limits(20, 60, 20.0f, 50.0f), 5000, in_at).first,
              Verdict::LockedOut);
    EXPECT_EQ(fast.lockout, Lockout::Speed);
}

TEST(PyroAscentFloors, ALowerFloorLetsAnEarlyAirStartFire)
{
    // The outboards at T+0.6 s (~9 m, ~29 m/s), which the old 15 m floor
    // locks out (AFlightWithBothKindsLightsTheAirStartAndTheSustainer).
    auto in_at = [](uint32_t t) {
        Inputs in = climb(t);
        const float s = t * 1e-3f;
        in.speed_up_mps = 49.0f * s;
        in.height_m = 24.5f * s * s;
        return in;
    };
    Channel set_low, defaults;
    EXPECT_EQ(flyLimits(set_low, kLaunch, 0.6f, limits(20, 60, 5.0f, 15.0f), 5000, in_at).first,
              Verdict::Fire);
    EXPECT_EQ(flyLimits(defaults, kLaunch, 0.6f, limits(20, 60, 0.0f, 0.0f), 5000, in_at).first,
              Verdict::LockedOut);
    EXPECT_EQ(defaults.lockout, Lockout::Height) << "not given = the 15 m floor";
}

TEST(PyroAscentFloors, ARefusedHeightOrClimbNeverFires)
{
    Channel c;
    EXPECT_EQ(PyroAscent::step(c, kLaunch, 1.0f, limits(20, 60, 1.0f, 15.0f), climb(0)),
              Verdict::LockedOut);
    EXPECT_EQ(c.lockout, Lockout::Config);
}

TEST(PyroAscentReport, TheLimitsReportIsAVersionByteThenTheLimits)
{
    EXPECT_EQ(sizeof(PyroAscentReportData), 49u);
    EXPECT_EQ(offsetof(PyroAscentReportData, limits), 1u);
    EXPECT_EQ(PyroAscentReportData::VERSION, 1);
    EXPECT_EQ(PYRO_ASCENT_REPORT_MSG, 0x73);
}

// ---------------------------------------------------------------------------
// Delay until (owner, 2026-12-06): past its delay the channel waits until the
// tilt predicted 3 s ahead reaches its setting, or its max delay runs
// ---------------------------------------------------------------------------

using PyroAscent::Cause;
using PyroAscent::Phase;

namespace {

constexpr float kG = 9.80665f;

PyroAscentLimits until(uint8_t pred_deg, uint16_t max_ms, uint8_t when_it_fires = 20,
                       uint8_t since_launch = 60)
{
    PyroAscentLimits l = limits(when_it_fires, since_launch);
    l.until_tilt_deg = pred_deg;
    l.until_max_ms   = max_ms;
    return l;
}

// The angle of a velocity (vh, vz) from vertical, deg.
float angleDeg(float vh, float vz) { return std::atan2(vh, vz) * 57.29577951f; }

}  // namespace

TEST(PyroAscentForecast, WithNoDragItIsTheBallisticAnswer)
{
    // No drag: the horizontal speed holds and the climb loses g t, exactly.
    for (float tilt : {1.0f, 5.0f, 12.0f, 30.0f})
        for (float climb : {40.0f, 120.0f, 300.0f})
        {
            const float vh = climb * std::tan(tilt / 57.29577951f);
            const float want = angleDeg(vh, climb - kG * 3.0f);
            EXPECT_NEAR(PyroAscent::predictTiltDeg(tilt, climb, 0.0f, kG), want, 1e-2f)
                << tilt << " deg, " << climb << " m/s";
        }
}

TEST(PyroAscentForecast, StraightUpStaysUprightUntilApogeeIsInsideTheHorizon)
{
    EXPECT_NEAR(PyroAscent::predictTiltDeg(0.0f, 100.0f, 5.0f, kG), 0.0f, 1e-4f);
    // 20 m/s up stops in about 2 s: in 3 s it is falling, straight down.
    EXPECT_NEAR(PyroAscent::predictTiltDeg(0.0f, 20.0f, 0.0f, kG), 180.0f, 1e-3f);
}

TEST(PyroAscentForecast, DragTurnsItSooner)
{
    const float none = PyroAscent::predictTiltDeg(5.0f, 150.0f, 0.0f, kG);
    const float some = PyroAscent::predictTiltDeg(5.0f, 150.0f, 20.0f, kG);
    const float more = PyroAscent::predictTiltDeg(5.0f, 150.0f, 60.0f, kG);
    EXPECT_GT(some, none);
    EXPECT_GT(more, some);
}

TEST(PyroAscentForecast, MatchesAFineStepFlightWithDragOnTheSquareOfSpeed)
{
    // The same flight flown at 1 ms steps: the 0.1 s steps stay within 0.5 deg.
    for (float drag : {0.0f, 10.0f, 40.0f})
        for (float tilt : {2.0f, 8.0f, 20.0f})
        {
            const float climb = 120.0f;
            const float th = tilt / 57.29577951f;
            float vh = climb * std::tan(th), vz = climb;
            const float v0 = climb / std::cos(th), k = drag / (v0 * v0);
            for (int i = 0; i < 3000; ++i)
            {
                const float v = std::sqrt(vh * vh + vz * vz);
                vh -= k * v * vh * 0.001f;
                vz -= (k * v * vz + kG) * 0.001f;
            }
            EXPECT_NEAR(PyroAscent::predictTiltDeg(tilt, climb, drag, kG), angleDeg(vh, vz), 0.5f)
                << drag << " m/s^2, " << tilt << " deg";
        }
}

TEST(PyroAscentForecast, StaysFiniteAtApogeeWithDragStillRead)
{
    // A climb of a few cm/s with drag still read: k = drag / v0^2 is huge, and
    // an explicit drag step overshot until it overflowed to NaN. The forecast
    // is past level by then, never NaN.
    for (float climb : {0.0001f, 0.01f, 0.05f, 0.2f, 1.0f})
        for (float drag : {0.4f, 5.0f, 20.0f})
            for (float tilt : {5.0f, 30.0f, 60.0f})
            {
                const float p = PyroAscent::predictTiltDeg(tilt, climb, drag, kG);
                EXPECT_TRUE(std::isfinite(p)) << climb << " m/s, " << drag << " m/s^2, " << tilt << " deg";
                EXPECT_GE(p, 90.0f) << climb << " m/s, " << drag << " m/s^2, " << tilt << " deg";
            }
}

TEST(PyroAscentForecast, NeverAheadOfNowInTheOtherDirection)
{
    // Climbing and under level, the turn only goes one way: the forecast is
    // never under the tilt now.
    for (float tilt = 0.0f; tilt < 89.0f; tilt += 3.0f)
        for (float climb : {5.0f, 30.0f, 200.0f})
            for (float drag : {0.0f, 15.0f, 80.0f})
                EXPECT_GE(PyroAscent::predictTiltDeg(tilt, climb, drag, kG), tilt - 1e-3f);
}

TEST(PyroAscentForecast, AtApogeeOrLevelItIsAtLeastNinetyAndNaNInIsNaNOut)
{
    EXPECT_FLOAT_EQ(PyroAscent::predictTiltDeg(10.0f, 0.0f, 0.0f, kG), 90.0f);
    EXPECT_FLOAT_EQ(PyroAscent::predictTiltDeg(10.0f, -5.0f, 0.0f, kG), 90.0f);
    EXPECT_FLOAT_EQ(PyroAscent::predictTiltDeg(89.5f, 50.0f, 0.0f, kG), 90.0f);
    EXPECT_FLOAT_EQ(PyroAscent::predictTiltDeg(120.0f, 50.0f, 0.0f, kG), 120.0f);
    EXPECT_TRUE(std::isnan(PyroAscent::predictTiltDeg(kNaN, 50.0f, 0.0f, kG)));
    EXPECT_TRUE(std::isnan(PyroAscent::predictTiltDeg(5.0f, kNaN, 0.0f, kG)));
    EXPECT_TRUE(std::isnan(PyroAscent::predictTiltDeg(5.0f, 50.0f, kNaN, kG)));
    // A horizon of 0 is now.
    EXPECT_NEAR(PyroAscent::predictTiltDeg(7.0f, 50.0f, 10.0f, kG, 0.0f), 7.0f, 1e-3f);
}

TEST(PyroAscentDrag, ACoastReadsItsDragAndThrustReadsNone)
{
    PyroAscent::DragEstimate d;
    for (uint32_t t = 0; t <= 2000000; t += 1000) d.update(t, -20.0f);
    EXPECT_NEAR(d.drag_mps2, 20.0f, 0.01f);
    for (uint32_t t = 2001000; t <= 4000000; t += 1000) d.update(t, 50.0f);
    EXPECT_NEAR(d.drag_mps2, 0.0f, 0.01f);
}

TEST(PyroAscentDrag, ItFollowsAStepWithItsTimeConstant)
{
    PyroAscent::DragEstimate d;
    d.update(0, 0.0f);
    const uint32_t tau_us = (uint32_t)(PyroAscent::kDragTauS * 1e6f);
    for (uint32_t t = 1000; t <= tau_us; t += 1000) d.update(t, -10.0f);
    EXPECT_NEAR(d.drag_mps2, 10.0f * (1.0f - std::exp(-1.0f)), 0.1f);
    d.update(tau_us + 1000, kNaN);   // skipped
    EXPECT_TRUE(std::isfinite(d.drag_mps2));
    d.reset();
    EXPECT_FALSE(d.have);
    EXPECT_FLOAT_EQ(d.drag_mps2, 0.0f);
}

TEST(PyroAscentUntilConfig, ThePredictedTiltRunsFrom1ToTheTiltWhenItFires)
{
    EXPECT_EQ(pyroTriggerRc(kBurnout, 1.0f, until(1, 10000)), PYRO_CFG_OK);
    EXPECT_EQ(pyroTriggerRc(kBurnout, 1.0f, until(20, 10000)), PYRO_CFG_OK);
    EXPECT_EQ(pyroTriggerRc(kBurnout, 1.0f, until(21, 10000)), PYRO_CFG_REJ_UNTIL_TILT);
    EXPECT_EQ(pyroTriggerRc(kBurnout, 1.0f, until(45, 10000, 45, 60)), PYRO_CFG_OK);
    EXPECT_EQ(PYRO_ASCENT_UNTIL_TILT_LOW_DEG, 1);
}

TEST(PyroAscentUntilConfig, TheMaxDelayRunsFromTheDelayTo60Seconds)
{
    EXPECT_EQ(pyroTriggerRc(kBurnout, 1.25f, until(10, 1250)), PYRO_CFG_OK);    // = the delay
    EXPECT_EQ(pyroTriggerRc(kBurnout, 1.25f, until(10, 1249)), PYRO_CFG_REJ_UNTIL_MAX);
    EXPECT_EQ(pyroTriggerRc(kLaunch, 0.0f, until(10, 60000)), PYRO_CFG_OK);
    EXPECT_EQ(pyroTriggerRc(kLaunch, 0.0f, until(10, 60001)), PYRO_CFG_REJ_UNTIL_MAX);
    EXPECT_EQ(pyroTriggerRc(kLaunch, 5.0f, until(10, 0)), PYRO_CFG_REJ_UNTIL_MAX);
}

TEST(PyroAscentUntilConfig, OffItsMaxDelayIsNotRead)
{
    EXPECT_EQ(pyroTriggerRc(kBurnout, 5.0f, until(0, 0)), PYRO_CFG_OK);
    EXPECT_EQ(pyroTriggerRc(kBurnout, 5.0f, until(0, 65535)), PYRO_CFG_OK);
    // The other limits are still read first.
    EXPECT_EQ(pyroTriggerRc(kBurnout, 5.0f, until(30, 9000, 20, 10)), PYRO_CFG_REJ_TILT_EVER);
}

TEST(PyroAscentUntilConfig, TheFrameCheckReadsEachChannelsDelayUntil)
{
    PyroConfigFrame f{};
    f.config.ch3_enabled = 1; f.config.ch3_trigger_mode = kBurnout; f.config.ch3_trigger_value = 1.25f;
    f.ascent.max_tilt_deg[2] = 25;
    f.limits.until_tilt_deg[2] = 10; f.limits.until_max_ms[2] = 10000;
    EXPECT_EQ(pyroConfigCheck(f).rc, PYRO_CFG_OK);
    EXPECT_EQ(pyroConfigChannel(f, 2).ascent.until_tilt_deg, 10);
    EXPECT_EQ(pyroConfigChannel(f, 2).ascent.until_max_ms, 10000);
    f.limits.until_max_ms[2] = 1000;
    EXPECT_EQ(pyroConfigCheck(f).rc, PYRO_CFG_REJ_UNTIL_MAX);
    EXPECT_EQ(pyroConfigCheck(f).channel, 3);
    // The bytes: four predicted tilts at 64, four u16 max delays at 68.
    EXPECT_EQ(offsetof(PyroConfigFrame, limits) + offsetof(PyroAscentLimitsData, until_tilt_deg), 64u);
    EXPECT_EQ(offsetof(PyroConfigFrame, limits) + offsetof(PyroAscentLimitsData, until_max_ms), 68u);
    const uint8_t* b = reinterpret_cast<const uint8_t*>(&f);
    EXPECT_EQ(b[66], 10);
    EXPECT_EQ(b[68 + 4], 1000 & 0xFF);
    EXPECT_EQ(b[68 + 5], 1000 >> 8);
}

TEST(PyroAscentUntilConfig, TheRuleNamesStateTheBounds)
{
    EXPECT_EQ(std::string(pyroConfigRcName(PYRO_CFG_REJ_UNTIL_TILT)),
              "delay until's predicted tilt over the tilt when it fires");
    EXPECT_EQ(std::string(pyroConfigRcName(PYRO_CFG_REJ_UNTIL_MAX)),
              "delay until's max delay before the delay, or over 60 s");
}

TEST(PyroAscentUntil, OffItFiresAtItsDelayAsBefore)
{
    Channel c;
    const auto r = flyLimits(c, kLaunch, 1.0f, until(0, 0), 5000, climb);
    EXPECT_EQ(r.first, Verdict::Fire);
    EXPECT_EQ(r.second, 1000u);
    EXPECT_EQ(c.cause, Cause::Delay);
    EXPECT_FALSE(c.waiting_tilt);
}

TEST(PyroAscentUntil, ItWaitsPastItsDelayForThePredictedTilt)
{
    Channel c;
    auto in_at = [](uint32_t t) {
        Inputs in = climb(t);
        in.pred_tilt_deg = t < 4000 ? 6.0f : 10.0f;   // reaches 10 at T+4 s
        return in;
    };
    EXPECT_EQ(PyroAscent::step(c, kBurnout, 1.0f, until(10, 10000), in_at(2500)), Verdict::Wait);
    EXPECT_FALSE(c.waiting_tilt);   // before the delay (burnout at T+2 s)
    EXPECT_EQ(PyroAscent::step(c, kBurnout, 1.0f, until(10, 10000), in_at(3000)), Verdict::Wait);
    EXPECT_TRUE(c.waiting_tilt);    // the delay has run: waiting
    EXPECT_EQ(PyroAscent::phaseOf(c, true, false, false), Phase::WaitTilt);
    EXPECT_EQ(c.cause, Cause::None);
    Channel d;
    const auto r = flyLimits(d, kBurnout, 1.0f, until(10, 10000), 15000, in_at);
    EXPECT_EQ(r.first, Verdict::Fire);
    EXPECT_EQ(r.second, 4000u);
    EXPECT_EQ(d.cause, Cause::PredictedTilt);
    EXPECT_EQ(d.due_ms, 4000u);
    EXPECT_FLOAT_EQ(d.pred_at_due, 10.0f);
    EXPECT_FALSE(d.waiting_tilt);
}

TEST(PyroAscentUntil, TheMaxDelayEndsAWaitTheTiltNeverEnds)
{
    Channel c;
    auto in_at = [](uint32_t t) {
        Inputs in = climb(t);
        in.pred_tilt_deg = 4.0f;
        return in;
    };
    const auto r = flyLimits(c, kBurnout, 1.0f, until(10, 7500), 15000, in_at);
    EXPECT_EQ(r.first, Verdict::Fire);
    EXPECT_EQ(r.second, 2000u + 7500u);   // on the burnout clock
    EXPECT_EQ(c.cause, Cause::MaxDelay);
}

TEST(PyroAscentUntil, NoForecastWaitsForTheMaxDelay)
{
    Channel c;
    auto in_at = [](uint32_t t) {
        Inputs in = climb(t);
        in.pred_tilt_deg = kNaN;
        return in;
    };
    const auto r = flyLimits(c, kLaunch, 1.0f, until(10, 6000), 15000, in_at);
    EXPECT_EQ(r.first, Verdict::Fire);
    EXPECT_EQ(r.second, 6000u);
    EXPECT_EQ(c.cause, Cause::MaxDelay);
}

TEST(PyroAscentUntil, ThePredictedTiltReachedBeforeTheDelayFiresAtTheDelay)
{
    Channel c;
    auto in_at = [](uint32_t t) {
        Inputs in = climb(t);
        in.pred_tilt_deg = 15.0f;
        return in;
    };
    const auto r = flyLimits(c, kLaunch, 2.5f, until(10, 9000), 15000, in_at);
    EXPECT_EQ(r.first, Verdict::Fire);
    EXPECT_EQ(r.second, 2500u);
    EXPECT_EQ(c.cause, Cause::PredictedTilt);
}

TEST(PyroAscentUntil, TheFloorsAndTheTiltWhenItFiresAreReadWhenTheWaitEnds)
{
    // Under the height floor at the delay, over it by the wait's end: fires.
    {
        Channel c;
        auto in_at = [](uint32_t t) {
            Inputs in = climb(t);
            in.height_m = t < 3000 ? 10.0f : 100.0f;
            in.pred_tilt_deg = t < 3000 ? 2.0f : 12.0f;
            return in;
        };
        const auto r = flyLimits(c, kLaunch, 1.0f, until(10, 9000), 15000, in_at);
        EXPECT_EQ(r.first, Verdict::Fire);
        EXPECT_EQ(r.second, 3000u);
        EXPECT_FLOAT_EQ(c.height_at_due, 100.0f);
    }
    // Over the tilt when it fires when the max delay ends the wait: locked out.
    {
        Channel c;
        auto in_at = [](uint32_t t) {
            Inputs in = climb(t);
            in.tilt_deg = t < 5000 ? 5.0f : 25.0f;
            in.pred_tilt_deg = 4.0f;   // a forecast that never gets there
            return in;
        };
        const auto r = flyLimits(c, kLaunch, 1.0f, until(10, 6000), 15000, in_at);
        EXPECT_EQ(r.first, Verdict::LockedOut);
        EXPECT_EQ(c.lockout, Lockout::TiltAtFire);
        EXPECT_EQ(c.cause, Cause::MaxDelay);
    }
    // Climbing too slowly by then: locked out.
    {
        Channel c;
        auto in_at = [](uint32_t t) {
            Inputs in = climb(t);
            in.speed_up_mps = t < 4000 ? 80.0f : 10.0f;
            in.pred_tilt_deg = t < 4000 ? 3.0f : 40.0f;
            return in;
        };
        const auto r = flyLimits(c, kLaunch, 1.0f, until(10, 9000), 15000, in_at);
        EXPECT_EQ(r.first, Verdict::LockedOut);
        EXPECT_EQ(c.lockout, Lockout::Speed);
    }
}

TEST(PyroAscentUntil, ApogeeOrTheSinceLaunchTiltWhileWaitingLocksItOut)
{
    {
        Channel c;
        auto in_at = [](uint32_t t) {
            Inputs in = climb(t);
            in.pred_tilt_deg = 3.0f;
            in.apogee = t >= 5000;
            return in;
        };
        const auto r = flyLimits(c, kLaunch, 1.0f, until(10, 9000), 15000, in_at);
        EXPECT_EQ(r.first, Verdict::LockedOut);
        EXPECT_EQ(r.second, 5000u);
        EXPECT_EQ(c.lockout, Lockout::Apogee);
        EXPECT_EQ(PyroAscent::phaseOf(c, true, false, false), Phase::LockedOut);
    }
    {
        Channel c;
        auto in_at = [](uint32_t t) {
            Inputs in = climb(t);
            in.pred_tilt_deg = 3.0f;
            in.tilt_deg = t >= 4000 ? 61.0f : 5.0f;
            return in;
        };
        const auto r = flyLimits(c, kLaunch, 1.0f, until(10, 9000), 15000, in_at);
        EXPECT_EQ(r.first, Verdict::LockedOut);
        EXPECT_EQ(c.lockout, Lockout::Tilt);
    }
}

TEST(PyroAscentUntil, OnABallisticTurnItFiresThreeSecondsBeforeTheTiltGetsThere)
{
    // No drag: the forecast is exact, so the channel fires on the pass whose
    // tilt three seconds later first reaches the setting, with the nose still
    // under it. 10 m/s sideways, 150 m/s up at burnout (T+2 s).
    const float vh = 10.0f, vz0 = 150.0f;
    auto tilt_at = [&](float s) { return angleDeg(vh, vz0 - kG * s); };
    auto in_at = [&](uint32_t t) {
        Inputs in = climb(t);
        const float s = t >= 2000 ? (float)(t - 2000) * 1e-3f : 0.0f;
        in.tilt_deg = tilt_at(s);
        in.speed_up_mps = vz0 - kG * s;
        in.pred_tilt_deg = PyroAscent::predictTiltDeg(in.tilt_deg, in.speed_up_mps, 0.0f, kG);
        return in;
    };
    Channel c;
    const auto r = flyLimits(c, kBurnout, 0.5f, until(10, 20000), 30000, in_at);
    ASSERT_EQ(r.first, Verdict::Fire);
    EXPECT_EQ(c.cause, Cause::PredictedTilt);
    const float s_fire = (float)(r.second - 2000) * 1e-3f;
    EXPECT_LT(tilt_at(s_fire), 10.0f);
    EXPECT_GE(tilt_at(s_fire + 3.0f), 10.0f - 1e-3f);
    EXPECT_LT(tilt_at(s_fire + 3.0f - 0.01f), 10.0f + 0.01f);
}

TEST(PyroAscentUntil, ResetClearsTheWait)
{
    Channel c;
    Inputs in = climb(3000);
    in.pred_tilt_deg = 1.0f;
    EXPECT_EQ(PyroAscent::step(c, kLaunch, 1.0f, until(10, 9000), in), Verdict::Wait);
    EXPECT_TRUE(c.waiting_tilt);
    PyroAscent::reset(c);
    EXPECT_FALSE(c.waiting_tilt);
    EXPECT_EQ(c.cause, Cause::None);
}

TEST(PyroAscentPhase, EachPhaseAndEveryCauseHasAName)
{
    Channel c;
    EXPECT_EQ(PyroAscent::phaseOf(c, false, false, false), Phase::Off);
    EXPECT_EQ(PyroAscent::phaseOf(c, true, false, false), Phase::Delay);
    EXPECT_EQ(PyroAscent::phaseOf(c, true, true, false), Phase::Firing);
    EXPECT_EQ(PyroAscent::phaseOf(c, true, false, true), Phase::Fired);
    for (Cause k : {Cause::None, Cause::Delay, Cause::PredictedTilt, Cause::MaxDelay})
        EXPECT_STRNE(PyroAscent::causeName(k), "unknown");
}

TEST(PyroAscentLog, TheTraceAndSettingsRecordsAreTheirSizes)
{
    EXPECT_EQ(sizeof(PyroAscentTraceData), 46u);
    EXPECT_EQ(offsetof(PyroAscentTraceData, time_us), 1u);
    EXPECT_EQ(offsetof(PyroAscentTraceData, flags), 13u);
    EXPECT_EQ(offsetof(PyroAscentTraceData, tilt_deg), 14u);
    EXPECT_EQ(offsetof(PyroAscentTraceData, phase), 38u);
    EXPECT_EQ(offsetof(PyroAscentTraceData, why), 42u);
    EXPECT_EQ(sizeof(PyroAscentSettingsData), 93u);
    EXPECT_EQ(offsetof(PyroAscentSettingsData, frame), 5u);
    EXPECT_EQ(offsetof(PyroAscentSettingsData, forecast_s), 81u);
    EXPECT_EQ(PYRO_ASCENT_TRACE_MSG, 0x71);
    EXPECT_EQ(PYRO_ASCENT_SETTINGS_MSG, 0x72);
    EXPECT_FLOAT_EQ(PYRO_ASCENT_FORECAST_S, 3.0f);
    EXPECT_EQ(PYRO_ASCENT_TRACE_MS, 100u);
}
