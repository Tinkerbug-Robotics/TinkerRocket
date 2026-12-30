#pragma once
#include <cstdint>
#include "PassHold.h"

// Single source of truth for the recovery-DEPLOYMENT detector: the moment the
// ejection charge fires and the recovery device (drogue on a dual-deploy, main
// on a single) comes out.  Pure, dependency-free logic — the host unit test
// (tests_cpp/test_deployment_detector.cpp) exercises the *real* firmware code
// rather than a hand-copied mirror, same contract as BurnoutDetector.h.
//
// This OBSERVES deployment; it never commands it.  Pyro firing stays on the
// apogee voter in TR_KinematicChecks — a detector that fired the charges it is
// trying to detect would be a circular trigger.  Current consumer is the
// dynamic logging rate (IMU_RATE_DYNAMIC): log at 3840 Hz from the pad through
// boost and coast, step down to 960 Hz once the airframe is under canopy and
// nothing fast is left to capture.  The latch is exported on the wire as
// NSF2_DEPLOYED so later features (recovery-phase telemetry cadence, landing
// prediction hand-off, post-flight event marking) can share one definition.
//
// Two independent paths latch it, because they fail in different places:
//
//   FAST  (shock + baro step, coincident)
//         The charge is a near-simultaneous pair: a structural shock on the
//         accelerometer and an abrupt step in indicated altitude as ejection
//         gas vents past the static port and the airframe separates.  Fires
//         within milliseconds, which is what the logging step-down wants.
//         Requires BOTH — either alone is too easy to fake.  Baro noise is
//         ~0.1-0.3 m RMS at the BMP585's 500 Hz, and 100 m/s of real motion
//         moves indicated altitude only ~0.2 m between samples, so a
//         several-metre step between consecutive samples is not something
//         flight can produce.
//
//   SLOW  (descent-rate collapse)
//         Descent rate having been ballistic and then holding well below that
//         for a sustained window is the unambiguous signature of a canopy,
//         and it survives a charge whose shock or pressure signature the FC
//         missed.  Costs ~1-2 s of canopy inflation before it fires.
//
//         It arms only once the FC has called apogee (#1896): a ballistic
//         descent comes after apogee, and before it the filtered baro rate
//         dips on things that are not one.  At burnout the static port's
//         reading snaps back by several meters while the rocket climbs: on
//         the 2026-05-17 V2 flight the rate was at or below -18 m/s for
//         0.13 s (to -21.4) just after burnout, which armed the path, and the
//         climb after it (any rate over -canopy_mps counted) latched "under
//         canopy" 4.8 s before the apogee call.  The 05-17 Rolly Polly 54 mm did the same, its dip reaching
//         -54 m/s for 0.24 s.  Neither the dip's length nor its depth tells
//         it from a real one: the 11-21 65 mm Roll Control's real descent sat
//         at or below -18 m/s for 24 ms before its canopy.  Nor can the canopy
//         count leave out a climb: a charge's pressure pulse drives the
//         filtered rate upward (to +484 m/s on one flight) for 200-300 ms,
//         and real latches count it.
//
// Known limits, deliberately not papered over:
//   * On a single-deploy flight that goes straight to main at apogee, descent
//     may never reach the ballistic threshold, so the SLOW path never arms and
//     detection rests on the FAST path.
//   * On a ballistic (no-deploy) flight the SLOW path fires at ground impact,
//     where descent rate genuinely does collapse.  Harmless for the logging
//     step-down; consumers needing a strict "recovery deployed" reading should
//     stop stepping the detector at LANDED, as the flight loop does.
//   * Before the apogee call only the FAST path watches.  A motor's ejection
//     before the FC calls apogee that the FAST path misses is seen by the SLOW
//     path only if a ballistic descent follows the call, or not at all; on a
//     flight where the FC never calls apogee the SLOW path never arms.  In the
//     logged flights that record the call, the SLOW path armed before it only
//     on a charge's own pressure pulse (six flights, each latched by the FAST
//     path 4-18 ms earlier) or on the burnout dip above.

namespace tr {

// Which path latched, as a bitmask — both may be set if they fire on the same
// step.  Logged and printed so a post-flight read says WHY, not just when.
inline constexpr uint8_t kDeployReasonShockBaro       = (1u << 0);
inline constexpr uint8_t kDeployReasonDescentCollapse = (1u << 1);

// Tunables.  Owned by config::DEPLOY_* on the FC; passed in rather than baked
// as constants so the host test can sweep them — a suite pinned to one
// parameter set cannot tell a threshold-dependent invariant from a constant.
struct DeploymentConfig
{
    // FAST path
    float    shock_ms2;         // |specific force| at or above this = shock
    uint32_t shock_hold_ms;     // for this long, and kShockMinPasses passes
    float    baro_step_m;       // |Δ indicated altitude| between consecutive
                                // baro samples that flight cannot produce
    uint32_t coincidence_ms;    // shock and baro step must both be this recent

    // SLOW path
    float    ballistic_mps;     // descent rate that arms the collapse test
    float    canopy_mps;        // descent rate that counts as "under canopy"
    uint32_t canopy_hold_ms;    // for this long

    // Both paths
    uint32_t launch_lockout_ms; // no detection this soon after launch

    // When the caller watches before apogee (deploymentWatching, #1733)
    float    coast_quiet_ms2;   // |specific force| under this = a quiet coast
    uint32_t coast_quiet_hold_ms; // for this long
};

// The shock is over in milliseconds and its hold is as short, there to throw
// out a single reading.  On a slow loop one pass can last that long, so it also
// takes this many passes in a row.
inline constexpr uint32_t kShockMinPasses = 2;

// Caller-owned state; persists across calls for one flight.  Reset it for a
// new flight (deploymentReset) — the latch is per-flight, like burnout.
struct DeploymentState
{
    bool     detected    = false;
    uint32_t detected_ms = 0;    // t_since_launch_ms at the latch
    uint8_t  reason      = 0;    // kDeployReason* bitmask

    // FAST path
    PassHold shock_hold;
    bool     shock_seen   = false;
    uint32_t shock_ms     = 0;
    bool     baro_step_seen = false;
    uint32_t baro_step_ms = 0;

    // Baro tracking runs even while locked out, so the first armed sample
    // compares against a fresh altitude instead of a stale one.
    bool     have_palt   = false;
    float    last_palt_m = 0.0f;

    // SLOW path
    bool     ballistic    = false;
    PassHold canopy_hold;

    // deploymentWatching's latch (#1733): the coast has gone quiet
    bool     coast_quiet  = false;
    PassHold quiet_hold;
};

inline void deploymentReset(DeploymentState& st) { st = DeploymentState{}; }

// #1733: when the detector may watch: the caller's `burnout_detected` input
// below.  After burnout, once the coast has gone quiet or the FC has called
// apogee; on a flight with a staging or air-start channel, from apogee only.
//
// From burnout alone, a hard supersonic coast reads as a deployment to both
// fast-path features at once.  Drag by itself holds the specific force over
// the shock bar (16 g at burnout on a high-drag Mach 1.7 boost in the V10
// review's harness), and the static port's noise at that dynamic pressure
// steps the raw altitude by more than the baro bar.  The review's run latched
// "shock+baro" 3 ms after burnout: the dynamic IMU rate stepped down for the
// coast, apogee and ejection, and NSF2_DEPLOYED set for the whole flight.
//
// So the watch opens once the specific force has stayed under
// coast_quiet_ms2 (2 g) for coast_quiet_hold_ms, latched for the flight.
// Drag and port noise both scale with dynamic pressure: under 2 g of drag the
// noise is an eighth of burnout's on that boost, well under the baro bar, and
// nothing but a real event reaches the 8 g shock bar.  A coast that starts
// quiet (most flights) opens it 100 ms after burnout.  The watch is not held
// to apogee: a motor's own ejection charge, which can fire before the FC
// calls apogee, is still seen when it happens, and with the apogee call that
// is the eject that cuts the fins' power (#1768).
//
// #1881: on a flight with an ascent channel, a separation charge's shock and
// baro step, or a sustainer's thrust after the first burnout, would read as a
// deployment in a quiet coast, so there the watch opens at apogee.
inline bool deploymentWatching(DeploymentState& st, const DeploymentConfig& cfg,
                               uint32_t t_since_launch_ms,
                               bool burnout_detected, bool apogee_called,
                               bool ascent_channel, float acc_mag_ms2)
{
    // Stepped on every pass, so its clock runs through the boost too.
    st.quiet_hold.step(burnout_detected && !apogee_called && !ascent_channel &&
                           acc_mag_ms2 < cfg.coast_quiet_ms2,
                       t_since_launch_ms);
    if (!burnout_detected) return false;
    if (apogee_called) return true;
    if (ascent_channel) return false;
    if (st.quiet_hold.passes > 0 && st.quiet_hold.ms >= cfg.coast_quiet_hold_ms)
        st.coast_quiet = true;
    return st.coast_quiet;
}

// Advance the detector by one flight-loop iteration.
//
//   st, cfg           : caller-owned state and tunables.
//   t_since_launch_ms : milliseconds since launch was latched.
//   acc_mag_ms2       : |specific force| (m/s^2) — the flight loop's
//                       accel_norm, which auto-switches to the high-g channel
//                       near low-g saturation, so an ejection shock is
//                       measured rather than clipped.
//   palt_m, new_baro  : RAW pressure altitude and whether this iteration
//                       carries a fresh baro sample.  Raw on purpose: the
//                       rate gate inside TR_KinematicChecks exists precisely
//                       to swallow ejection spikes, which is the signal here.
//   palt_rate_mps     : filtered altitude rate (negative = descending).
//   burnout_detected  : motor cutoff latched.  Gates both paths — under thrust
//                       the airframe is already shaking and climbing, and
//                       nothing has deployed.  The flight loop passes
//                       deploymentWatching's verdict here.
//   apogee_called     : the FC has called apogee (latched for the flight).
//                       The SLOW path arms only once it is set (#1896).
//
// The holds are in milliseconds (PassHold.h), so they last as long on a loop of
// 420 passes a second as on one of 1,000.  The loop calls this once per pass no
// matter what ODR the IMU is running.
//
// Returns true exactly once, on the rising edge that latches deployment, so
// the caller can stamp the time and act.  A no-op returning false thereafter.
inline bool deploymentDetectStep(DeploymentState& st, const DeploymentConfig& cfg,
                                 uint32_t t_since_launch_ms,
                                 float acc_mag_ms2,
                                 float palt_m, bool new_baro,
                                 float palt_rate_mps,
                                 bool burnout_detected,
                                 bool apogee_called)
{
    if (st.detected) return false;

    // Baro history tracks unconditionally; only the verdict is gated.
    float baro_step = 0.0f;
    bool  have_step = false;
    if (new_baro)
    {
        if (st.have_palt)
        {
            baro_step = palt_m - st.last_palt_m;
            have_step = true;
        }
        st.last_palt_m = palt_m;
        st.have_palt   = true;
    }

    if (!burnout_detected || t_since_launch_ms <= cfg.launch_lockout_ms)
    {
        // Under thrust / just off the pad: keep the holds empty so boost
        // vibration cannot carry a partial one into the live window.
        st.shock_hold.step(false, t_since_launch_ms);
        st.canopy_hold.step(false, t_since_launch_ms);
        return false;
    }

    // --- FAST path feature 1: structural shock ---
    st.shock_hold.step(acc_mag_ms2 >= cfg.shock_ms2, t_since_launch_ms);
    if (st.shock_hold.passes >= kShockMinPasses && st.shock_hold.ms >= cfg.shock_hold_ms)
    {
        st.shock_seen = true;
        st.shock_ms   = t_since_launch_ms;
    }

    // --- FAST path feature 2: baro step ---
    if (have_step)
    {
        const float mag = (baro_step < 0.0f) ? -baro_step : baro_step;
        if (mag >= cfg.baro_step_m)
        {
            st.baro_step_seen = true;
            st.baro_step_ms   = t_since_launch_ms;
        }
    }

    // --- SLOW path: descent-rate collapse ---
    // Armed only from the apogee call (#1896): see the header comment.
    if (apogee_called && palt_rate_mps <= -cfg.ballistic_mps)
    {
        st.ballistic = true;
    }
    st.canopy_hold.step(st.ballistic && palt_rate_mps > -cfg.canopy_mps, t_since_launch_ms);

    uint8_t reason = 0;
    if (st.shock_seen && st.baro_step_seen &&
        (t_since_launch_ms - st.shock_ms)    <= cfg.coincidence_ms &&
        (t_since_launch_ms - st.baro_step_ms) <= cfg.coincidence_ms)
    {
        reason |= kDeployReasonShockBaro;
    }
    // One pass under the canopy rate is required whatever the configured hold:
    // a hold of 0 must still mean "one slow sample", never "fires the
    // instant the ballistic flag arms, while still falling at full speed".
    if (st.ballistic && st.canopy_hold.passes > 0 && st.canopy_hold.ms >= cfg.canopy_hold_ms)
    {
        reason |= kDeployReasonDescentCollapse;
    }

    if (reason != 0)
    {
        st.detected    = true;
        st.detected_ms = t_since_launch_ms;
        st.reason      = reason;
        return true;
    }
    return false;
}

} // namespace tr
