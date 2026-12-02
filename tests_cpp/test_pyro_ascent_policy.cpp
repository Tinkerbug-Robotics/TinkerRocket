// Staging and air start: when an ascent pyro channel fires
// (TR_RocketComputerTypes/PyroAscentPolicy.h), and the config check for the
// ascent modes (PyroConfigGate.h).
//
// An ascent channel lights a motor or drops a stage in the climb. It fires a
// delay after launch or after the first burnout, only before apogee, never on
// a flight resumed after a reboot, only if the nose stayed within its tilt
// lockout on every pass since launch (latched), and only if it is at least
// 15 m above the pad and climbing at 15 m/s or more when the delay runs (hard
// floors, not settings). Locked out is for the flight.

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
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

TEST(PyroAscentConfig, TheFrameIsThe24ByteConfigThenFourTilts)
{
    EXPECT_EQ(sizeof(PyroConfigFrame), 28u);
    EXPECT_EQ(offsetof(PyroConfigFrame, config), 0u);
    EXPECT_EQ(offsetof(PyroConfigFrame, ascent), 24u);
    PyroConfigFrame f{};
    f.ascent.max_tilt_deg[0] = 11; f.ascent.max_tilt_deg[3] = 44;
    const uint8_t* b = reinterpret_cast<const uint8_t*>(&f);
    EXPECT_EQ(b[24], 11);
    EXPECT_EQ(b[27], 44);
    EXPECT_EQ(pyroConfigChannel(f, 0).max_tilt_deg, 11);
    EXPECT_EQ(pyroConfigChannel(f, 3).max_tilt_deg, 44);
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
    for (int l = 0; l <= 7; ++l)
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
// Waiting its turn (one channel at a time, 2026-12-02)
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
