// Tests for the recovery-deployment detector, exercising the REAL firmware
// logic in tinkerrocket-idf/components/TR_KinematicChecks/DeploymentDetector.h
// (no hand-copied mirror).  The flight loop calls the same
// tr::deploymentDetectStep() once per iteration; these tests are the single
// source of truth for its behavior.
//
// The detector is threshold-driven, so a suite pinned to one config could not
// tell a real threshold dependency from a hardcoded constant.  Every behavioral
// case below either sweeps the tunable it is about, or asserts a relationship
// that must hold across configs (see the *_Swept and *_Param tests).

#include <gtest/gtest.h>
#include <cmath>
#include <cstdint>
#include <vector>
#include "DeploymentDetector.h"

namespace {

constexpr float G = 9.80665f;

// Mirror of config::DEPLOY_* in
// tinkerrocket-idf/projects/flight_computer/main/config.h.
tr::DeploymentConfig baseConfig()
{
    tr::DeploymentConfig c{};
    c.shock_ms2         = 8.0f * G;
    c.shock_hold_ms     = 3;
    c.baro_step_m       = 3.0f;
    c.coincidence_ms    = 250;
    c.ballistic_mps     = 18.0f;
    c.canopy_mps        = 10.0f;
    c.canopy_hold_ms    = 200;
    c.launch_lockout_ms = 1000;
    c.coast_quiet_ms2   = 2.0f * G;
    c.coast_quiet_hold_ms = 100;
    return c;
}

// One flight-loop iteration's worth of inputs.
struct Sample {
    float acc_ms2      = 1.0f * G;
    float palt_m       = 0.0f;
    bool  new_baro     = true;
    float palt_rate    = 0.0f;
    bool  burnout      = true;
    // The FC's apogee call (#1896: the slow path arms only from it).  Called by
    // default: the slow-path cases below model descents after apogee.
    bool  apogee       = true;
};

// Drives the detector at 1 kHz (1 ms per iteration) from t_start_ms, returning
// the t_since_launch_ms of the latch or 0 if it never fired.
uint32_t run(tr::DeploymentState& st, const tr::DeploymentConfig& cfg,
             uint32_t t_start_ms, const std::vector<Sample>& samples)
{
    uint32_t fired_at = 0;
    uint32_t t = t_start_ms;
    for (const Sample& s : samples) {
        if (tr::deploymentDetectStep(st, cfg, t, s.acc_ms2, s.palt_m,
                                     s.new_baro, s.palt_rate, s.burnout, s.apogee)
            && fired_at == 0) {
            fired_at = t;
        }
        ++t;
    }
    return fired_at;
}

// Coasting: 1 g of drag decel, descending gently, altitude tracking the rate.
std::vector<Sample> coast(size_t n, float palt_start, float rate_mps)
{
    std::vector<Sample> out;
    out.reserve(n);
    float palt = palt_start;
    for (size_t i = 0; i < n; ++i) {
        Sample s;
        s.acc_ms2   = 1.0f * G;
        s.palt_m    = palt;
        s.palt_rate = rate_mps;
        out.push_back(s);
        palt += rate_mps * 0.001f;   // 1 ms per iteration
    }
    return out;
}

// --------------------------------------------------------------------------
// FAST path: shock AND baro step, coincident
// --------------------------------------------------------------------------

TEST(DeploymentDetector, FastPath_ShockPlusBaroStep_Latches)
{
    const auto cfg = baseConfig();
    tr::DeploymentState st;

    auto s = coast(50, 300.0f, -5.0f);
    // Ejection: a 40 g shock and a 12 m indicated-altitude step, together.
    for (int i = 0; i < 5; ++i) {
        Sample e;
        e.acc_ms2   = 40.0f * G;
        e.palt_m    = 300.0f + 12.0f;
        e.palt_rate = -5.0f;
        s.push_back(e);
    }
    const uint32_t fired = run(st, cfg, 5000, s);
    EXPECT_NE(fired, 0u);
    EXPECT_TRUE(st.detected);
    EXPECT_EQ(st.reason & tr::kDeployReasonShockBaro, tr::kDeployReasonShockBaro);
    EXPECT_EQ(st.detected_ms, fired);
}

TEST(DeploymentDetector, FastPath_ShockAlone_DoesNotLatch)
{
    const auto cfg = baseConfig();
    tr::DeploymentState st;

    auto s = coast(50, 300.0f, -5.0f);
    for (int i = 0; i < 500; ++i) {          // sustained hard shock, no baro step
        Sample e;
        e.acc_ms2   = 60.0f * G;
        e.palt_m    = 300.0f;
        e.palt_rate = -5.0f;
        s.push_back(e);
    }
    EXPECT_EQ(run(st, cfg, 5000, s), 0u);
    EXPECT_FALSE(st.detected);
}

TEST(DeploymentDetector, FastPath_BaroStepAlone_DoesNotLatch)
{
    const auto cfg = baseConfig();
    tr::DeploymentState st;

    auto s = coast(50, 300.0f, -5.0f);
    for (int i = 0; i < 500; ++i) {          // baro sawtooth, no shock
        Sample e;
        e.acc_ms2   = 1.0f * G;
        e.palt_m    = (i % 2 == 0) ? 320.0f : 300.0f;
        e.palt_rate = -5.0f;
        s.push_back(e);
    }
    EXPECT_EQ(run(st, cfg, 5000, s), 0u);
    EXPECT_FALSE(st.detected);
}

TEST(DeploymentDetector, FastPath_NonCoincidentFeatures_DoNotLatch)
{
    auto cfg = baseConfig();
    cfg.coincidence_ms = 100;
    tr::DeploymentState st;

    auto s = coast(50, 300.0f, -5.0f);
    for (int i = 0; i < 5; ++i) {            // baro step first
        Sample e; e.acc_ms2 = 1.0f * G; e.palt_m = 320.0f; e.palt_rate = -5.0f;
        s.push_back(e);
    }
    auto gap = coast(400, 320.0f, -5.0f);    // 400 ms of quiet, well past the window
    s.insert(s.end(), gap.begin(), gap.end());
    for (int i = 0; i < 5; ++i) {            // shock much later
        Sample e; e.acc_ms2 = 40.0f * G; e.palt_m = 318.0f; e.palt_rate = -5.0f;
        s.push_back(e);
    }
    EXPECT_EQ(run(st, cfg, 5000, s), 0u);
    EXPECT_FALSE(st.detected);
}

// The coincidence window is a real parameter, not a constant: the same
// separated pair must latch when the window is wide enough to span it.
TEST(DeploymentDetector, FastPath_CoincidenceWindow_Swept)
{
    for (uint32_t window : {50u, 150u, 300u, 600u}) {
        auto cfg = baseConfig();
        cfg.coincidence_ms = window;
        tr::DeploymentState st;

        constexpr uint32_t kSeparationMs = 200;
        auto s = coast(50, 300.0f, -5.0f);
        for (int i = 0; i < 5; ++i) {
            Sample e; e.acc_ms2 = 1.0f * G; e.palt_m = 320.0f; e.palt_rate = -5.0f;
            s.push_back(e);
        }
        auto gap = coast(kSeparationMs, 320.0f, -5.0f);
        s.insert(s.end(), gap.begin(), gap.end());
        for (int i = 0; i < 5; ++i) {
            Sample e; e.acc_ms2 = 40.0f * G; e.palt_m = 320.0f; e.palt_rate = -5.0f;
            s.push_back(e);
        }
        const bool expect_fire = (window > kSeparationMs);
        EXPECT_EQ(st.detected, false) << "window=" << window;
        run(st, cfg, 5000, s);
        EXPECT_EQ(st.detected, expect_fire)
            << "coincidence_ms=" << window << " separation=" << kSeparationMs;
    }
}

// The shock threshold must actually gate: the SAME acceleration is a shock
// under a low threshold and is not under a high one.
TEST(DeploymentDetector, ShockThreshold_Swept)
{
    constexpr float kShockG = 20.0f;
    for (float thresh_g : {5.0f, 10.0f, 25.0f, 50.0f}) {
        auto cfg = baseConfig();
        cfg.shock_ms2 = thresh_g * G;
        tr::DeploymentState st;

        auto s = coast(50, 300.0f, -5.0f);
        for (int i = 0; i < 10; ++i) {
            Sample e;
            e.acc_ms2   = kShockG * G;
            e.palt_m    = 315.0f;
            e.palt_rate = -5.0f;
            s.push_back(e);
        }
        run(st, cfg, 5000, s);
        EXPECT_EQ(st.detected, thresh_g <= kShockG)
            << "shock threshold " << thresh_g << " g vs " << kShockG << " g event";
    }
}

// Likewise the baro-step threshold.
TEST(DeploymentDetector, BaroStepThreshold_Swept)
{
    constexpr float kStepM = 6.0f;
    for (float thresh_m : {1.0f, 5.0f, 8.0f, 20.0f}) {
        auto cfg = baseConfig();
        cfg.baro_step_m = thresh_m;
        tr::DeploymentState st;

        auto s = coast(50, 300.0f, -5.0f);
        for (int i = 0; i < 10; ++i) {
            Sample e;
            e.acc_ms2   = 40.0f * G;
            e.palt_m    = 300.0f + kStepM;
            e.palt_rate = -5.0f;
            s.push_back(e);
        }
        run(st, cfg, 5000, s);
        EXPECT_EQ(st.detected, thresh_m <= kStepM)
            << "baro step threshold " << thresh_m << " m vs " << kStepM << " m event";
    }
}

TEST(DeploymentDetector, ShockHold_RequiresAnUnbrokenRun)
{
    auto cfg = baseConfig();
    cfg.shock_hold_ms = 5;
    tr::DeploymentState st;

    auto s = coast(50, 300.0f, -5.0f);
    for (int burst = 0; burst < 20; ++burst) {   // 4-on / 1-off, never 5 in a row
        for (int i = 0; i < 4; ++i) {
            Sample e; e.acc_ms2 = 40.0f * G; e.palt_m = 320.0f; e.palt_rate = -5.0f;
            s.push_back(e);
        }
        Sample q; q.acc_ms2 = 1.0f * G; q.palt_m = 320.0f; q.palt_rate = -5.0f;
        s.push_back(q);
    }
    EXPECT_EQ(run(st, cfg, 5000, s), 0u);
    EXPECT_FALSE(st.detected);
}

// --------------------------------------------------------------------------
// SLOW path: descent-rate collapse
// --------------------------------------------------------------------------

TEST(DeploymentDetector, SlowPath_DescentCollapse_Latches)
{
    const auto cfg = baseConfig();
    tr::DeploymentState st;

    auto s = coast(2000, 400.0f, -30.0f);              // ballistic drogue-less fall
    auto under = coast(cfg.canopy_hold_ms + 50, 340.0f, -5.0f);   // canopy grabs
    s.insert(s.end(), under.begin(), under.end());

    const uint32_t fired = run(st, cfg, 5000, s);
    EXPECT_NE(fired, 0u);
    EXPECT_EQ(st.reason & tr::kDeployReasonDescentCollapse,
              tr::kDeployReasonDescentCollapse);
}

TEST(DeploymentDetector, SlowPath_NeverBallistic_DoesNotLatch)
{
    const auto cfg = baseConfig();
    tr::DeploymentState st;

    // Gentle descent that never reaches ballistic_mps — the collapse test must
    // stay disarmed even though the rate is below canopy_mps the whole time.
    auto s = coast(5000, 400.0f, -6.0f);
    EXPECT_EQ(run(st, cfg, 5000, s), 0u);
    EXPECT_FALSE(st.ballistic);
    EXPECT_FALSE(st.detected);
}

TEST(DeploymentDetector, SlowPath_BallisticOnly_DoesNotLatch)
{
    const auto cfg = baseConfig();
    tr::DeploymentState st;

    auto s = coast(5000, 900.0f, -45.0f);   // still falling fast: no canopy
    EXPECT_EQ(run(st, cfg, 5000, s), 0u);
    EXPECT_TRUE(st.ballistic);
    EXPECT_FALSE(st.detected);
}

TEST(DeploymentDetector, SlowPath_CanopyHold_RequiresSustained)
{
    auto cfg = baseConfig();
    cfg.canopy_hold_ms = 300;
    tr::DeploymentState st;

    auto s = coast(2000, 900.0f, -40.0f);
    for (int burst = 0; burst < 20; ++burst) {      // 100 ms slow, then fast again
        auto slow = coast(100, 500.0f, -4.0f);
        auto fast = coast(50, 500.0f, -40.0f);
        s.insert(s.end(), slow.begin(), slow.end());
        s.insert(s.end(), fast.begin(), fast.end());
    }
    EXPECT_EQ(run(st, cfg, 5000, s), 0u);
    EXPECT_FALSE(st.detected);
}

// canopy_hold_ms is a real dwell requirement: the same 250 ms of canopy-rate
// descent latches under a short dwell and does not under a long one.
TEST(DeploymentDetector, SlowPath_CanopyHold_Swept)
{
    constexpr size_t kSlowMs = 250;
    for (uint32_t dwell : {50u, 200u, 400u, 1000u}) {
        auto cfg = baseConfig();
        cfg.canopy_hold_ms = dwell;
        tr::DeploymentState st;

        auto s = coast(1500, 900.0f, -40.0f);
        auto slow = coast(kSlowMs, 800.0f, -4.0f);
        s.insert(s.end(), slow.begin(), slow.end());

        run(st, cfg, 5000, s);
        EXPECT_EQ(st.detected, dwell <= kSlowMs) << "canopy_hold_ms=" << dwell;
    }
}

// A canopy_hold_ms of 0 must still mean "one slow sample", never "fire the
// instant the ballistic flag arms while still falling at full speed".
TEST(DeploymentDetector, SlowPath_ZeroCanopyHold_StillNeedsASlowSample)
{
    auto cfg = baseConfig();
    cfg.canopy_hold_ms = 0;
    tr::DeploymentState st;

    auto s = coast(2000, 900.0f, -40.0f);      // ballistic arms, never slows
    EXPECT_EQ(run(st, cfg, 5000, s), 0u);
    EXPECT_TRUE(st.ballistic);
    EXPECT_FALSE(st.detected);
}

// #1896: the slow path arms only from the FC's apogee call.  A short descent
// at or below ballistic_mps (24 ms, as on the 11-21 65 mm Roll Control, whose
// real descent was that brief before its canopy) followed by a canopy: it arms
// when the call comes before the dip or inside it, and not when the call comes
// after it or never.
TEST(DeploymentDetector, SlowPath_ArmsOnlyFromTheApogeeCall_Swept)
{
    constexpr long kDipAt = 500, kDipMs = 24;
    for (long call_at : {0L, kDipAt + 6, kDipAt + kDipMs, 2000L, -1L}) {
        const auto cfg = baseConfig();
        tr::DeploymentState st;
        auto s = coast(kDipAt, 400.0f, -12.0f);
        auto dip = coast(kDipMs, s.back().palt_m, -20.0f);
        s.insert(s.end(), dip.begin(), dip.end());
        auto under = coast(cfg.canopy_hold_ms + 300, s.back().palt_m, -5.0f);
        s.insert(s.end(), under.begin(), under.end());
        for (long i = 0; i < (long)s.size(); ++i)
            s[i].apogee = call_at >= 0 && i >= call_at;

        const bool arms = call_at >= 0 && call_at < kDipAt + kDipMs;
        EXPECT_EQ(run(st, cfg, 5000, s) != 0u, arms) << "call at sample " << call_at;
        EXPECT_EQ(st.ballistic, arms) << "call at sample " << call_at;
    }
}

// --------------------------------------------------------------------------
// Gating
// --------------------------------------------------------------------------

TEST(DeploymentDetector, UnderThrust_NoDetection)
{
    const auto cfg = baseConfig();
    tr::DeploymentState st;

    // Boost: sustained high g and a fast-climbing (noisy) baro, but burnout has
    // not latched — nothing may fire.
    std::vector<Sample> s;
    for (int i = 0; i < 3000; ++i) {
        Sample e;
        e.acc_ms2   = 15.0f * G;
        e.palt_m    = (i % 2 == 0) ? 100.0f + i * 0.2f : 100.0f + i * 0.2f + 10.0f;
        e.palt_rate = 200.0f;
        e.burnout   = false;
        s.push_back(e);
    }
    EXPECT_EQ(run(st, cfg, 0, s), 0u);
    EXPECT_FALSE(st.detected);
}

TEST(DeploymentDetector, LaunchLockout_Swept)
{
    constexpr uint32_t kEventAtMs = 1500;
    for (uint32_t lockout : {500u, 1000u, 2000u, 4000u}) {
        auto cfg = baseConfig();
        cfg.launch_lockout_ms = lockout;
        tr::DeploymentState st;

        // Quiet up to kEventAtMs, then an unambiguous ejection signature.
        auto s = coast(kEventAtMs, 300.0f, -5.0f);
        for (int i = 0; i < 20; ++i) {
            Sample e; e.acc_ms2 = 40.0f * G; e.palt_m = 320.0f; e.palt_rate = -5.0f;
            s.push_back(e);
        }
        run(st, cfg, 0, s);
        EXPECT_EQ(st.detected, lockout < kEventAtMs) << "launch_lockout_ms=" << lockout;
    }
}

// Boost-phase shock must not carry a partial hold across the gate: the very
// first armed iteration cannot inherit credit earned under thrust.
TEST(DeploymentDetector, ShockHoldDoesNotCarryAcrossTheGate)
{
    auto cfg = baseConfig();
    cfg.shock_hold_ms     = 50;
    cfg.launch_lockout_ms = 100;
    tr::DeploymentState st;

    std::vector<Sample> s;
    for (int i = 0; i < 200; ++i) {          // hard shaking, still under thrust
        Sample e;
        e.acc_ms2 = 40.0f * G; e.palt_m = 100.0f; e.palt_rate = 100.0f;
        e.burnout = false;
        s.push_back(e);
    }
    for (int i = 0; i < 49; ++i) {           // burnout: 49 shocks, one short of 50
        Sample e;
        e.acc_ms2 = 40.0f * G; e.palt_m = 120.0f; e.palt_rate = -5.0f;
        s.push_back(e);
    }
    EXPECT_EQ(run(st, cfg, 0, s), 0u);
    EXPECT_FALSE(st.shock_seen);
    EXPECT_FALSE(st.detected);
}

// --------------------------------------------------------------------------
// Latch semantics
// --------------------------------------------------------------------------

TEST(DeploymentDetector, RisingEdgeFiresExactlyOnce)
{
    const auto cfg = baseConfig();
    tr::DeploymentState st;

    auto s = coast(50, 300.0f, -5.0f);
    for (int i = 0; i < 2000; ++i) {         // ejection signature held forever
        Sample e; e.acc_ms2 = 40.0f * G; e.palt_m = 320.0f; e.palt_rate = -5.0f;
        s.push_back(e);
    }

    int edges = 0;
    uint32_t t = 5000;
    for (const Sample& x : s) {
        if (tr::deploymentDetectStep(st, cfg, t, x.acc_ms2, x.palt_m,
                                     x.new_baro, x.palt_rate, x.burnout, x.apogee)) {
            ++edges;
        }
        ++t;
    }
    EXPECT_EQ(edges, 1);
    EXPECT_TRUE(st.detected);
}

TEST(DeploymentDetector, ResetClearsTheLatchForANewFlight)
{
    const auto cfg = baseConfig();
    tr::DeploymentState st;

    auto s = coast(50, 300.0f, -5.0f);
    for (int i = 0; i < 20; ++i) {
        Sample e; e.acc_ms2 = 40.0f * G; e.palt_m = 320.0f; e.palt_rate = -5.0f;
        s.push_back(e);
    }
    EXPECT_NE(run(st, cfg, 5000, s), 0u);

    tr::deploymentReset(st);
    EXPECT_FALSE(st.detected);
    EXPECT_EQ(st.reason, 0);
    EXPECT_EQ(st.detected_ms, 0u);
    EXPECT_FALSE(st.ballistic);
    EXPECT_FALSE(st.shock_seen);
    EXPECT_FALSE(st.baro_step_seen);

    // And it detects again on the next flight.
    EXPECT_NE(run(st, cfg, 5000, s), 0u);
}

// A stale baro reading (no fresh sample) must not manufacture a step, and the
// altitude carried across the lockout must be fresh — otherwise the first
// armed sample compares against a pad-era altitude and always "steps".
TEST(DeploymentDetector, NoFreshBaro_NoStep)
{
    const auto cfg = baseConfig();
    tr::DeploymentState st;

    std::vector<Sample> s;
    for (int i = 0; i < 2000; ++i) {
        Sample e;
        e.acc_ms2   = 40.0f * G;
        e.palt_m    = 300.0f + i;   // would be a huge step if it counted
        e.new_baro  = false;        // ...but no fresh baro sample ever arrives
        e.palt_rate = -5.0f;
        s.push_back(e);
    }
    EXPECT_EQ(run(st, cfg, 5000, s), 0u);
    EXPECT_FALSE(st.baro_step_seen);
}

TEST(DeploymentDetector, AltitudeDriftDuringLockoutIsNotAStep)
{
    auto cfg = baseConfig();
    cfg.launch_lockout_ms = 1000;
    tr::DeploymentState st;

    // 0-1000 ms: boost climbs 500 m while locked out. If baro history were only
    // tracked once armed, the first armed sample would look like a 500 m step.
    std::vector<Sample> s;
    float palt = 0.0f;
    for (int i = 0; i < 1200; ++i) {
        Sample e;
        e.acc_ms2   = 40.0f * G;      // shock feature satisfied throughout
        e.palt_m    = palt;
        e.palt_rate = 150.0f;
        e.burnout   = (i >= 900);
        s.push_back(e);
        palt += 0.15f;                // 150 m/s, smooth — no real step
    }
    EXPECT_EQ(run(st, cfg, 0, s), 0u);
    EXPECT_FALSE(st.baro_step_seen);
    EXPECT_FALSE(st.detected);
}

// --------------------------------------------------------------------------
// #1733: when the detector watches (tr::deploymentWatching)
// --------------------------------------------------------------------------

// Drives the detector with the flight loop's watch gate in front of it: burnout
// latched throughout, apogee called from sample `apogee_at` on (never if
// negative) and passed to both, as the flight loop does, and an ascent channel
// enabled or not.  Returns the latch time or 0.
uint32_t runWatched(tr::DeploymentState& st, const tr::DeploymentConfig& cfg,
                    uint32_t t_start_ms, const std::vector<Sample>& samples,
                    long apogee_at, bool ascent_channel)
{
    uint32_t fired_at = 0;
    uint32_t t = t_start_ms;
    for (size_t i = 0; i < samples.size(); ++i, ++t) {
        const Sample& e = samples[i];
        const bool apogee = apogee_at >= 0 && (long)i >= apogee_at;
        const bool watch = tr::deploymentWatching(st, cfg, t, /*burnout*/ true, apogee,
                                                  ascent_channel, e.acc_ms2);
        if (tr::deploymentDetectStep(st, cfg, t, e.acc_ms2, e.palt_m, e.new_baro,
                                     e.palt_rate, watch, apogee) && fired_at == 0)
            fired_at = t;
    }
    return fired_at;
}

// A high-drag Mach 1.7 coast from burnout (the V10 review's harness case):
// drag alone holds the specific force at 16 g, fading as the rocket slows, and
// the static port's noise at that dynamic pressure jitters the raw altitude by
// metres between barometer samples (a new one every 4 ms); both fade with the
// dynamic pressure.  Climbing throughout, so the slow path never arms.
std::vector<Sample> hardCoast(size_t n)
{
    std::vector<Sample> out;
    out.reserve(n);
    float palt = 1500.0f;
    for (size_t i = 0; i < n; ++i) {
        const float q = (1.0f - (float)i / (float)n) * (1.0f - (float)i / (float)n);
        Sample s;
        s.acc_ms2   = 16.0f * G * q + 0.2f * G;
        s.new_baro  = (i % 4 == 0);
        s.palt_m    = palt + 3.0f * q * ((i / 4) % 2 == 0 ? 1.0f : -1.0f);
        s.palt_rate = 400.0f * std::sqrt(q);
        out.push_back(s);
        palt += 0.4f * std::sqrt(q);   // ~400 m/s at burnout, 1 ms per iteration
    }
    return out;
}

// A charge's two signatures together: a 40 g shock and a 12 m step.
void appendCharge(std::vector<Sample>& s, float at_m)
{
    for (int i = 0; i < 5; ++i) {
        Sample e;
        e.acc_ms2   = 40.0f * G;
        e.palt_m    = at_m + 12.0f;
        e.palt_rate = 0.0f;
        s.push_back(e);
    }
}

TEST(DeploymentDetector, Watching_NeverUnderThrust_AlwaysFromApogee)
{
    const auto cfg = baseConfig();
    tr::DeploymentState st;
    uint32_t t = 2000;
    for (bool apogee : {false, true})
        for (bool ascent : {false, true})
            EXPECT_FALSE(tr::deploymentWatching(st, cfg, ++t, false, apogee, ascent, 0.0f));
    EXPECT_TRUE(tr::deploymentWatching(st, cfg, ++t, true, true, false, 16.0f * G));
    EXPECT_TRUE(tr::deploymentWatching(st, cfg, ++t, true, true, true, 16.0f * G));
}

TEST(DeploymentDetector, Watching_OpensOnceTheCoastHasBeenQuiet_Swept)
{
    for (uint32_t hold : {1u, 50u, 100u, 400u}) {
        auto cfg = baseConfig();
        cfg.coast_quiet_hold_ms = hold;
        tr::DeploymentState st;
        uint32_t t = 2000;
        // Loud, then quiet for one pass short of the hold (1 ms a pass): still closed.
        for (int i = 0; i < 1000; ++i)
            EXPECT_FALSE(tr::deploymentWatching(st, cfg, ++t, true, false, false, 3.0f * G));
        for (int i = 0; i + 1 < (int)hold; ++i)
            EXPECT_FALSE(tr::deploymentWatching(st, cfg, ++t, true, false, false, 1.0f * G)) << hold;
        // One loud pass restarts the hold.
        EXPECT_FALSE(tr::deploymentWatching(st, cfg, ++t, true, false, false, 2.5f * G));
        for (int i = 0; i + 1 < (int)hold; ++i)
            EXPECT_FALSE(tr::deploymentWatching(st, cfg, ++t, true, false, false, 1.0f * G)) << hold;
        EXPECT_TRUE(tr::deploymentWatching(st, cfg, ++t, true, false, false, 1.0f * G)) << hold;
        // Latched for the flight: a later loud pass does not close it.
        EXPECT_TRUE(tr::deploymentWatching(st, cfg, ++t, true, false, false, 20.0f * G));
        // A new flight starts closed.
        tr::deploymentReset(st);
        EXPECT_FALSE(st.coast_quiet);
        EXPECT_FALSE(tr::deploymentWatching(st, cfg, ++t, true, false, false, 3.0f * G));
    }
}

TEST(DeploymentDetector, Watching_AnAscentChannelWaitsForApogee)
{
    const auto cfg = baseConfig();
    tr::DeploymentState st;
    uint32_t t = 2000;
    for (int i = 0; i < 1000; ++i)
        EXPECT_FALSE(tr::deploymentWatching(st, cfg, ++t, true, false, /*ascent*/ true, 0.5f * G));
    EXPECT_TRUE(tr::deploymentWatching(st, cfg, ++t, true, true, /*ascent*/ true, 0.5f * G));
}

TEST(DeploymentDetector, HardSupersonicCoast_FromBurnoutAlone_LatchesAtBurnout)
{
    // Why there is a gate: watched from burnout alone (the input before
    // #1733), the coast's drag and port noise latch "shock+baro" at once.
    const auto cfg = baseConfig();
    tr::DeploymentState st;
    const uint32_t burnout_ms = 2303;
    const uint32_t fired = run(st, cfg, burnout_ms, hardCoast(8000));
    ASSERT_NE(fired, 0u);
    EXPECT_LT(fired - burnout_ms, 20u);
    EXPECT_EQ(st.reason & tr::kDeployReasonShockBaro, tr::kDeployReasonShockBaro);
}

TEST(DeploymentDetector, HardSupersonicCoast_WatchedOnceQuiet_OnlyTheEjectionLatches)
{
    const auto cfg = baseConfig();
    tr::DeploymentState st;
    const uint32_t burnout_ms = 2303;
    std::vector<Sample> s = hardCoast(8000);
    const size_t coast_n = s.size();
    // Apogee called after the coast; then the drogue's charge, from a barometer
    // whose history carries across (no step comes from the join).
    const float top_m = s.back().palt_m;
    std::vector<Sample> top = coast(200, top_m, -2.0f);
    s.insert(s.end(), top.begin(), top.end());
    appendCharge(s, top_m);
    const uint32_t fired = runWatched(st, cfg, burnout_ms, s, (long)coast_n, /*ascent*/ false);
    ASSERT_NE(fired, 0u);
    EXPECT_GE(fired, burnout_ms + coast_n + 200) << "latched in the coast, at " << fired - burnout_ms
                                                 << " ms after burnout";
    EXPECT_TRUE(st.coast_quiet) << "the coast went quiet before apogee";
    EXPECT_EQ(st.reason & tr::kDeployReasonShockBaro, tr::kDeployReasonShockBaro);
}

TEST(DeploymentDetector, MotorEjectionBeforeTheApogeeCall_IsStillSeen)
{
    // A gentle coast; the motor's own charge fires before the FC calls apogee.
    // That latch, with the apogee call, is the eject that cuts the fins' power
    // (#1768), so the watch must be open for it.
    const auto cfg = baseConfig();
    tr::DeploymentState st;
    std::vector<Sample> s = coast(5000, 900.0f, 5.0f);
    const float at_m = s.back().palt_m;
    appendCharge(s, at_m);
    const uint32_t burnout_ms = 3000;
    const uint32_t fired = runWatched(st, cfg, burnout_ms, s, /*apogee never*/ -1, /*ascent*/ false);
    ASSERT_NE(fired, 0u);
    EXPECT_GE(fired, burnout_ms + 5000);
    EXPECT_EQ(st.reason & tr::kDeployReasonShockBaro, tr::kDeployReasonShockBaro);
}

TEST(DeploymentDetector, AscentChannel_SeparationInTheCoastIsNotADeployment)
{
    // #1881: a separation charge in a quiet coast, on a flight with an ascent
    // channel, waits for apogee; the drogue's charge after it latches.
    const auto cfg = baseConfig();
    tr::DeploymentState st;
    std::vector<Sample> s = coast(3000, 900.0f, 30.0f);
    appendCharge(s, s.back().palt_m);                       // the separation
    std::vector<Sample> up = coast(3000, s.back().palt_m, 10.0f);
    s.insert(s.end(), up.begin(), up.end());
    const size_t apogee_at = s.size();
    std::vector<Sample> top = coast(300, s.back().palt_m, -2.0f);
    s.insert(s.end(), top.begin(), top.end());
    appendCharge(s, s.back().palt_m);                       // the drogue
    const uint32_t burnout_ms = 3000;
    const uint32_t fired = runWatched(st, cfg, burnout_ms, s, (long)apogee_at, /*ascent*/ true);
    ASSERT_NE(fired, 0u);
    EXPECT_GE(fired, burnout_ms + apogee_at + 300) << "latched at the separation";
}

// #1896, from the 2026-05-17 V2 flight: just after burnout the static port's
// reading snaps back, and the filtered rate is at or below -18 m/s for 0.13 s
// (to -21.4) while the rocket climbs; then it climbs on to apogee at T+6.25 s,
// and the charge comes at T+6.71 s.  Watched as the flight loop watches (the
// quiet coast opens the watch 100 ms after burnout).  The dip armed the slow
// path, the climb counted as a canopy, and it latched "descent-collapse" at
// T+1.44 s.  Now nothing latches before the charge.
TEST(DeploymentDetector, SlowPath_BurnoutDipThenTheClimb_IsNoCanopy)
{
    const auto cfg = baseConfig();
    tr::DeploymentState st;
    constexpr uint32_t kBurnoutMs = 818, kApogeeMs = 6247, kChargeMs = 6707;

    // Rate by time since launch, piecewise linear: +55 m/s; at or below -18
    // from T+0.993 s to T+1.127 s, -21.4 at T+1.047 s; back through -10 at
    // T+1.23 s and 0 at T+1.27 s; up to +45 at T+1.6 s, easing to 0 at apogee
    // and -5 at the charge.
    auto rateAt = [](float t_ms) -> float {
        static const float kT[] = {0.0f, 940.0f, 993.0f, 1047.0f, 1127.0f, 1230.0f,
                                   1270.0f, 1600.0f, 6247.0f, 6707.0f};
        static const float kV[] = {55.0f, 55.0f, -18.0f, -21.4f, -18.0f, -10.0f,
                                   0.0f, 45.0f, 0.0f, -5.0f};
        for (int i = 1; i < 10; ++i)
            if (t_ms < kT[i])
                return kV[i - 1] + (kV[i] - kV[i - 1]) * (t_ms - kT[i - 1]) / (kT[i] - kT[i - 1]);
        return kV[9];
    };
    std::vector<Sample> s;
    float palt = 30.0f;
    for (uint32_t t = kBurnoutMs; t < kChargeMs; ++t) {
        Sample e;
        e.acc_ms2   = 0.5f * G;      // the V2's coast
        e.palt_rate = rateAt((float)t);
        e.palt_m    = palt;
        s.push_back(e);
        palt += e.palt_rate * 0.001f;
    }
    appendCharge(s, palt);

    const uint32_t fired = runWatched(st, cfg, kBurnoutMs, s,
                                      (long)(kApogeeMs - kBurnoutMs), /*ascent*/ false);
    ASSERT_NE(fired, 0u);
    EXPECT_GE(fired, kChargeMs) << "latched in the coast, at T+" << fired << " ms";
    EXPECT_EQ(st.reason, tr::kDeployReasonShockBaro);
    EXPECT_TRUE(st.coast_quiet);
}

// From the 2026-11-01 SM-2 flight, which went unstable and turned down under
// thrust: the rate is already at -26 m/s at burnout (T+1.06 s), the FC calls
// apogee at T+1.10 s, and the canopy (with a swing to +8.7 m/s) slows it; the
// FC logged NSF2_DEPLOYED at T+1.40 s.  A real descent right after burnout,
// after the call, still latches the slow path.
TEST(DeploymentDetector, SlowPath_ADescentAfterTheCall_RightAfterBurnout_StillLatches)
{
    const auto cfg = baseConfig();
    tr::DeploymentState st;
    constexpr uint32_t kBurnoutMs = 1062, kApogeeMs = 1096;
    std::vector<Sample> s = coast(105, 30.0f, -26.0f);       // to T+1.167 s
    auto slowing = coast(40, s.back().palt_m, -12.0f);
    s.insert(s.end(), slowing.begin(), slowing.end());
    auto swing = coast(60, s.back().palt_m, 8.7f);
    s.insert(s.end(), swing.begin(), swing.end());
    auto under = coast(600, s.back().palt_m, -5.0f);
    s.insert(s.end(), under.begin(), under.end());

    const uint32_t fired = runWatched(st, cfg, kBurnoutMs, s,
                                      (long)(kApogeeMs - kBurnoutMs), /*ascent*/ false);
    ASSERT_NE(fired, 0u);
    EXPECT_EQ(st.reason, tr::kDeployReasonDescentCollapse);
    EXPECT_GE(fired, 1300u);
    EXPECT_LE(fired, 1500u);
}

// --------------------------------------------------------------------------
// The holds are time, whatever the flight loop's rate (PassHold.h).  A Beetle
// V3's loop makes 420 to 500 passes a second with the navigation filter
// running; the loop is built for 1,000.
// --------------------------------------------------------------------------

constexpr uint32_t kRatesHz[] = {1000, 957, 500, 422, 200};

TEST(DeploymentDetector, CanopyHold_IsTwoHundredMilliseconds_WhateverTheLoopRate)
{
    const auto cfg = baseConfig();
    for (uint32_t rate_hz : kRatesHz) {
        tr::DeploymentState st;
        const uint32_t canopy_at_ms = 6000;
        for (uint32_t us = 5000000; us < 7000000 && !st.detected; us += 1000000 / rate_hz) {
            const uint32_t t = us / 1000;
            const float rate = t < canopy_at_ms ? -30.0f : -5.0f;
            tr::deploymentDetectStep(st, cfg, t, 1.0f * G, 300.0f, true, rate, true, true);
        }
        ASSERT_TRUE(st.detected) << rate_hz;
        const uint32_t pass_ms = 1000 / rate_hz + 1;
        EXPECT_GE(st.detected_ms - canopy_at_ms, cfg.canopy_hold_ms - pass_ms) << rate_hz;
        EXPECT_LE(st.detected_ms - canopy_at_ms, cfg.canopy_hold_ms + pass_ms) << rate_hz;
    }
}

TEST(DeploymentDetector, CoastQuietHold_IsAHundredMilliseconds_WhateverTheLoopRate)
{
    const auto cfg = baseConfig();
    for (uint32_t rate_hz : kRatesHz) {
        tr::DeploymentState st;
        const uint32_t quiet_at_ms = 3000;
        uint32_t opened_ms = 0;
        for (uint32_t us = 2000000; us < 4000000 && opened_ms == 0; us += 1000000 / rate_hz) {
            const uint32_t t = us / 1000;
            if (tr::deploymentWatching(st, cfg, t, true, false, false, t < quiet_at_ms ? 3.0f * G : 1.0f * G))
                opened_ms = t;
        }
        ASSERT_NE(opened_ms, 0u) << rate_hz;
        const uint32_t pass_ms = 1000 / rate_hz + 1;
        EXPECT_GE(opened_ms - quiet_at_ms, cfg.coast_quiet_hold_ms - pass_ms) << rate_hz;
        EXPECT_LE(opened_ms - quiet_at_ms, cfg.coast_quiet_hold_ms + pass_ms) << rate_hz;
    }
}

// The charge's shock: a real one, 10 ms long, is taken at every rate, and one
// reading over the bar at none, though on a slow loop that one pass is longer
// than the 3 ms hold.
TEST(DeploymentDetector, Shock_NeedsMoreThanOneReading_AtEveryLoopRate)
{
    const auto cfg = baseConfig();
    for (uint32_t rate_hz : {1000u, 957u, 500u, 422u, 250u}) {
        for (bool one_reading : {false, true}) {
            tr::DeploymentState st;
            const uint32_t shock_at_ms = 5500;
            int over = 0;
            for (uint32_t us = 5000000; us < 6000000; us += 1000000 / rate_hz) {
                const uint32_t t = us / 1000;
                const bool charge = t >= shock_at_ms;
                const bool shock = charge && (one_reading ? over == 0 : t < shock_at_ms + 10);
                over += shock;
                tr::deploymentDetectStep(st, cfg, t, shock ? 40.0f * G : 1.0f * G,
                                         charge ? 312.0f : 300.0f, true, -5.0f, true, true);
            }
            EXPECT_EQ(st.detected, !one_reading) << rate_hz << " passes a second, " << over << " over the bar";
        }
    }
}

}  // namespace
