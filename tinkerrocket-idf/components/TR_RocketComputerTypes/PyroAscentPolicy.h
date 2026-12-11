#ifndef PYRO_ASCENT_POLICY_H
#define PYRO_ASCENT_POLICY_H

// When an ASCENT pyro channel fires: staging (a separation charge, a
// sustainer igniter) and air start (outboard motors lit in the air). The
// trigger modes are PYRO_TRIGGER_TIME_AFTER_LAUNCH and _AFTER_BURNOUT
// (RocketComputerTypes.h); the config check is PyroConfigGate.h.
//
// A recovery channel waits for apogee and fires when its delay or altitude
// is reached. An ascent channel lights a motor, or drops a stage, while the
// vehicle is climbing, so it fires only when every one of these holds:
//
//   - its delay has run: seconds after the launch call, or after the first
//     burnout the FC latches (a sustainer's own burnout does not restart it);
//   - apogee has not been called. From apogee on the channel is LOCKED OUT;
//   - the flight is not one resumed after an FC reboot (a restored flight):
//     every input here came from the previous boot, and a motor is not lit
//     on a guess. Locked out from the first pass;
//   - TILT SINCE LAUNCH, latched (owner's decision 2026-11-30): the nose has
//     stayed within the channel's since-launch tilt of vertical on EVERY pass
//     from launch to the fire. One pass over it, or one pass with no attitude
//     to read, locks the channel out for the flight, even if the vehicle
//     comes back upright. The since-launch tilt is its own setting since
//     2026-12-06 (owner: the apps default it to 60 deg); a config from before
//     it latches the tilt when it fires instead (pyroAscentEverLimit());
//   - TILT WHEN IT FIRES (owner, 2026-12-06): when the delay has run, and on
//     every pass while the channel waits its turn, the nose is within the
//     channel's max_tilt_deg of vertical. Over it then, the channel is
//     locked out: it does not wait for the rocket to come back upright;
//   - the floors, checked once when it is due: at least the channel's min
//     height above the pad and climbing at its min climb or more. Under
//     either it is locked out. Fixed at 15 m and 15 m/s from 2026-11-30; the
//     channel's own settings since 2026-12-06 (owner), 15 and 15 by default
//     and for a config from before them (pyroAscentMinHeight(),
//     pyroAscentMinClimb(), PyroConfigGate.h).
//
// DUE is when its delay has run, or with DELAY UNTIL on (owner, 2026-12-06)
// the first pass from then on that the tilt predicted PYRO_ASCENT_FORECAST_S
// ahead (predictTiltDeg()) has reached the channel's predicted tilt, or its
// max delay has run, whichever comes first. The tilt when it fires and the
// floors are read then, not at the delay. Waiting is a pass like any before
// the delay: apogee, the attitude and the since-launch tilt still lock it out.
//
// THE FORECAST. A rocket coasting nose-first turns over because gravity bends
// its path, and turns faster as it slows. predictTiltDeg() flies that ahead
// from what the IMU reads now: the velocity along the nose (the climb over
// the cosine of the tilt: no angle of attack), gravity, and the drag the
// accelerometer measures along the nose (DragEstimate), scaled with the
// square of the speed. Assumed, not measured: the nose points along the
// path (a stable rocket after burnout, weathercocked into its own airflow),
// and no thrust (a motor still burning would slow the turn, so the forecast
// runs ahead of the rocket, and the channel fires early rather than late).
// It is the same for every channel, so channels with the same settings
// still go on the same pass.
//
// Locked out is for the flight: a channel that did not fire when it was due
// never fires later, when the vehicle is somewhere nobody planned for.
//
// The attitude, the climb rate and the height are the IMU's own
// (InertialVertical.h): the accelerometer rotated by the gyro, levelled on
// the pad's still moments, with no GNSS, barometer or navigation filter in
// them. It is healthy only from a launch that followed a still pad moment,
// never through an IMU gap or a long gyro rail, and never on a restored
// flight; unhealthy, the channel is locked out. Tilt is the angle of the
// rocket's +X (the nose) from vertical, 90 deg less its elevation, so a frame
// the thrust axis disproved (#1755: +X is not the nose) has no tilt either.
//
// Pure so it is host-testable (tests_cpp/test_pyro_ascent_policy.cpp). The
// FC's servicePyroChannels() steps it once per pass for each enabled Idle
// channel in an ascent mode and queues the channel on Fire; while it waits
// for its turn (one group at a time; ascent channels met on one pass fire
// together) queued() keeps the every-pass lockouts on it, and a lockout then
// sends it back to Idle, never to fire.

#include <cmath>
#include <stdint.h>

#include "PyroConfigGate.h"
#include "RocketComputerTypes.h"

namespace PyroAscent {

// What ended a channel's wait (logged, PyroAscentTraceData::why).
enum class Cause : uint8_t
{
    None          = 0,   // not due yet
    Delay         = 1,   // its delay ran (delay until off)
    PredictedTilt = 2,   // delay until: the predicted tilt reached the setting
    MaxDelay      = 3,   // delay until: the max delay ran first
};

// Where a channel is in the flight (logged, PyroAscentTraceData::phase).
enum class Phase : uint8_t
{
    Off       = 0,   // not an enabled ascent channel
    Delay     = 1,   // before its delay
    WaitTilt  = 2,   // delay until: past its delay, waiting for the predicted tilt
    Firing    = 3,   // due and clear: queued, settling or pulsing
    Fired     = 4,   // its pulse has run
    LockedOut = 5,   // never fires this flight (why = the Lockout)
};

// Why a channel was locked out. None while it waits or once it has fired.
enum class Lockout : uint8_t
{
    None         = 0,
    Restored     = 1,   // a flight resumed after an FC reboot
    Apogee       = 2,   // apogee came before it was due
    AttitudeLost = 3,   // no IMU attitude on some pass before the fire
    Tilt         = 4,   // the nose passed the since-launch tilt on some pass
    Height       = 5,   // under the channel's min height when it was due
    Speed        = 6,   // climbing slower than its min climb then
    Config       = 7,   // the channel's trigger fails the config check
    TiltAtFire   = 8,   // the nose was over max_tilt_deg when it was due, or while it waited its turn
};

enum class Verdict : uint8_t
{
    Wait      = 0,   // not yet due; every lockout still clear
    Fire      = 1,   // due and clear: the caller starts the pulse
    LockedOut = 2,   // never fires this flight
};

// One channel's latch, per flight. reset() at launch and on a sim's edge.
struct Channel
{
    Lockout  lockout       = Lockout::None;
    Cause    cause         = Cause::None;   // what made it due
    bool     waiting_tilt  = false;  // delay until: past its delay, waiting
    float    max_tilt_seen = 0.0f;   // deg, the largest tilt read before the fire (for the log)
    float    tilt_at_lock  = 0.0f;   // deg, what locked it out (Tilt, TiltAtFire)
    float    height_at_due = 0.0f;   // m, when it was due
    float    speed_at_due  = 0.0f;   // m/s up, when it was due
    float    tilt_at_due   = 0.0f;   // deg, when it was due
    float    pred_at_due   = 0.0f;   // deg predicted, when it was due (NaN if none)
    uint32_t due_ms        = 0;      // since launch, when it was due
};

inline void reset(Channel& c) { c = Channel{}; }

// What the FC knows this pass.
struct Inputs
{
    bool     restored_flight  = false;  // the flight was resumed after a reboot
    bool     apogee           = false;  // apogee called (either latch)
    uint32_t since_launch_ms  = 0;
    bool     burnout          = false;  // the first burnout is latched
    uint32_t since_burnout_ms = 0;
    bool     imu_healthy      = false;  // InertialVertical flying, and +X is the nose
    float    tilt_deg         = 0.0f;   // nose from vertical
    float    speed_up_mps     = 0.0f;   // + up
    float    height_m         = 0.0f;   // above the pad
    float    pred_tilt_deg    = NAN;    // predictTiltDeg(), PYRO_ASCENT_FORECAST_S ahead; NaN = none
};

// ---------------------------------------------------------------- forecast

// The forecast's integration step, s. 30 steps over 3 s: well inside the
// stiffness of the drag term for any drag a coast can measure.
inline constexpr float kForecastStepS = 0.1f;
// The drag estimate's time constant, s: smooths the accelerometer's buzz and
// a fin flutter, and follows a coast's drag, which changes over seconds.
inline constexpr float kDragTauS = 0.2f;

// The drag deceleration along the nose, from the specific force the
// accelerometer reads along body +X (FLU, + toward the nose): a coast reads
// it negative. Thrust reads positive and is never counted (0): the forecast
// assumes a coast. A first-order low-pass on the sample clock; reset() with
// the policy's latches.
struct DragEstimate
{
    float    drag_mps2 = 0.0f;
    uint32_t last_us   = 0;
    bool     have      = false;

    void reset() { *this = DragEstimate{}; }

    void update(uint32_t t_us, float f_nose_mps2)
    {
        if (!std::isfinite(f_nose_mps2)) return;
        const float d = f_nose_mps2 < 0.0f ? -f_nose_mps2 : 0.0f;
        if (!have)
        {
            have = true;
            last_us = t_us;
            drag_mps2 = d;
            return;
        }
        const float dt = (float)(uint32_t)(t_us - last_us) * 1e-6f;
        last_us = t_us;
        if (!(dt > 0.0f)) return;
        const float a = dt >= kDragTauS ? 1.0f : dt / (kDragTauS + dt);
        drag_mps2 += a * (d - drag_mps2);
    }
};

// The tilt from vertical, in degrees, a coasting rocket will have
// `horizon_s` from now, from its tilt now, its climb rate and the drag
// deceleration it feels (DragEstimate), with `g_mps2` gravity.
//
// The velocity points along the nose: horizontal vz tan(tilt), vertical vz.
// It is flown ahead under gravity and a drag of drag (v / v0)^2 against the
// motion; the answer is the angle of the velocity then, 0 straight up, 90
// level, up to 180 straight down. A climb of 0 or less is at apogee already,
// and a tilt of 89 deg or more level already: either answers at least 90.
// NaN when an input is not finite.
//
// The drag is taken implicitly, the velocity divided by (1 + k v dt) on each
// step rather than k v^2 dt taken off it: the same answer to within 0.11 deg on
// every coast pass of 32 logged flights (2026-12-06 study), and it stays finite
// with a climb of a few cm/s and drag still read, a step the explicit form
// overshot until it overflowed to NaN (a forecast of nothing, right at apogee).
inline float predictTiltDeg(float tilt_deg, float climb_mps, float drag_mps2, float g_mps2,
                            float horizon_s = PYRO_ASCENT_FORECAST_S)
{
    constexpr float kDeg = 57.29577951f;
    if (!std::isfinite(tilt_deg) || !std::isfinite(climb_mps) || !std::isfinite(drag_mps2) ||
        !std::isfinite(g_mps2) || !std::isfinite(horizon_s))
        return NAN;
    if (tilt_deg < 0.0f) tilt_deg = 0.0f;
    if (tilt_deg >= 89.0f || climb_mps <= 0.0f)
        return tilt_deg > 90.0f ? tilt_deg : 90.0f;
    const float th = tilt_deg / kDeg;
    float vz = climb_mps;
    float vh = climb_mps * std::tan(th);
    const float v0 = climb_mps / std::cos(th);
    const float k  = (drag_mps2 > 0.0f && v0 > 0.0f) ? drag_mps2 / (v0 * v0) : 0.0f;   // drag = k v^2
    const int   n  = horizon_s > 0.0f ? (int)std::lround(horizon_s / kForecastStepS) : 0;
    const float dt = n > 0 ? horizon_s / (float)n : 0.0f;
    for (int i = 0; i < n; ++i)
    {
        const float v = std::sqrt(vh * vh + vz * vz);
        // Drag k v^2 along -v/|v| is -k v (vh, vz): it slows the motion and
        // never turns it. Taken implicitly, dividing by 1 + k v dt, it can
        // slow a step's velocity to nearly nothing but never reverse it.
        const float slow = 1.0f + k * v * dt;
        vh = vh / slow;
        vz = vz / slow - g_mps2 * dt;
    }
    return std::atan2(vh, vz) * kDeg;
}

// The tilt from vertical of a nose at `pitch_rad` elevation (InertialVertical
// pitchRad(): + nose up), in degrees: 0 straight up, 90 level, 180 straight
// down.
inline float tiltFromPitchDeg(float pitch_rad)
{
    return 90.0f - pitch_rad * (180.0f / 3.14159265358979f);
}

// Has `ms` run on the channel's clock (after launch, or after burnout)?
inline bool elapsed(uint8_t mode, uint32_t ms, const Inputs& in)
{
    if (mode == PYRO_TRIGGER_TIME_AFTER_LAUNCH)
        return in.since_launch_ms >= ms;
    if (mode == PYRO_TRIGGER_TIME_AFTER_BURNOUT)
        return in.burnout && in.since_burnout_ms >= ms;
    return false;
}

// Has the channel's delay run?
inline bool due(uint8_t mode, float delay_s, const Inputs& in)
{
    if (!(delay_s >= 0.0f)) return false;
    return elapsed(mode, pyroAscentDelayMs(delay_s), in);
}

// Delay until, past the delay: what ends the wait this pass, or None. The
// predicted tilt first: on a pass where both hold, the forecast is the
// reason.
inline Cause untilCause(uint8_t mode, const PyroAscentLimits& lim, const Inputs& in)
{
    if (std::isfinite(in.pred_tilt_deg) && in.pred_tilt_deg >= (float)lim.until_tilt_deg)
        return Cause::PredictedTilt;
    if (elapsed(mode, lim.until_max_ms, in))
        return Cause::MaxDelay;
    return Cause::None;
}

// The lockouts read on every pass up to the fire: a restored flight, apogee,
// the attitude and the since-launch tilt (`ever_limit_deg`,
// pyroAscentEverLimit()). Latches the first that trips.
inline void everyPass(Channel& c, uint8_t ever_limit_deg, const Inputs& in)
{
    if (in.restored_flight)
        c.lockout = Lockout::Restored;
    else if (in.apogee)
        c.lockout = Lockout::Apogee;
    else if (!in.imu_healthy || !std::isfinite(in.tilt_deg))
        c.lockout = Lockout::AttitudeLost;
    else
    {
        if (in.tilt_deg > c.max_tilt_seen) c.max_tilt_seen = in.tilt_deg;
        if (in.tilt_deg > (float)ever_limit_deg)
        {
            c.lockout = Lockout::Tilt;
            c.tilt_at_lock = in.tilt_deg;
        }
    }
}

// The tilt when it fires, read when the delay has run and on every pass the
// channel then waits its turn, after everyPass() has found an attitude.
// Latches TiltAtFire.
inline void atFire(Channel& c, uint8_t max_tilt_deg, const Inputs& in)
{
    if (c.lockout == Lockout::None && in.tilt_deg > (float)max_tilt_deg)
    {
        c.lockout = Lockout::TiltAtFire;
        c.tilt_at_lock = in.tilt_deg;
    }
}

// One pass for one enabled channel still Idle. Latches its lockout. `lim` is
// the channel's limits as stored (PyroConfigGate.h): a "not given" one flies
// as before the settings.
inline Verdict step(Channel& c, uint8_t mode, float delay_s, const PyroAscentLimits& lim,
                    const Inputs& in)
{
    if (c.lockout != Lockout::None)
        return Verdict::LockedOut;

    if (!pyroTriggerIsAscent(mode) || pyroTriggerRc(mode, delay_s, lim) != PYRO_CFG_OK)
        c.lockout = Lockout::Config;
    else
        everyPass(c, pyroAscentEverLimit(lim), in);
    if (c.lockout != Lockout::None)
        return Verdict::LockedOut;

    if (!due(mode, delay_s, in))
        return Verdict::Wait;
    if (pyroAscentUntil(lim))
    {
        c.waiting_tilt = true;
        const Cause why = untilCause(mode, lim, in);
        if (why == Cause::None)
            return Verdict::Wait;
        c.cause = why;
    }
    else
        c.cause = Cause::Delay;
    c.waiting_tilt = false;

    c.due_ms        = in.since_launch_ms;
    c.tilt_at_due   = in.tilt_deg;
    c.pred_at_due   = in.pred_tilt_deg;
    c.height_at_due = in.height_m;
    c.speed_at_due  = in.speed_up_mps;
    if (!(in.height_m >= pyroAscentMinHeight(lim)))
        c.lockout = Lockout::Height;
    else if (!(in.speed_up_mps >= pyroAscentMinClimb(lim)))
        c.lockout = Lockout::Speed;
    else
        atFire(c, lim.max_tilt_deg, in);
    if (c.lockout != Lockout::None)
        return Verdict::LockedOut;
    return Verdict::Fire;
}

// The same for a config with the tilt alone (from before the other limits):
// it latches that tilt from launch and holds the 15 m and 15 m/s floors.
inline Verdict step(Channel& c, uint8_t mode, float delay_s, uint8_t max_tilt_deg,
                    const Inputs& in)
{
    PyroAscentLimits lim;
    lim.max_tilt_deg = max_tilt_deg;
    return step(c, mode, delay_s, lim, in);
}

// One pass for a channel step() has said Fire for that waits its turn: the
// FC fires one group at a time (flight_computer pyro_sequence_policy.h).
// Ascent channels met on one pass are one group and go together, but a group
// can wait for an earlier one: a second air-start pair set closer than 470 ms
// to the first starts its settle up to 470 ms after it. "Every pass from
// launch to the fire" still holds for the since-launch tilt, the attitude and
// apogee while it waits, and the tilt when it fires is read again on each of
// these passes, as the fire is still to come: Fire while they stay clear,
// LockedOut (latched) once one trips. The floors were read when the delay ran
// and are not read again.
inline Verdict queued(Channel& c, const PyroAscentLimits& lim, const Inputs& in)
{
    if (c.lockout == Lockout::None)
        everyPass(c, pyroAscentEverLimit(lim), in);
    atFire(c, lim.max_tilt_deg, in);
    return c.lockout != Lockout::None ? Verdict::LockedOut : Verdict::Fire;
}

inline Verdict queued(Channel& c, uint8_t max_tilt_deg, const Inputs& in)
{
    PyroAscentLimits lim;
    lim.max_tilt_deg = max_tilt_deg;
    return queued(c, lim, in);
}

// Where a channel is, for the log: `fired` is the FC's own record that its
// pulse has run, `firing` that it is queued, settling or pulsing.
inline Phase phaseOf(const Channel& c, bool ascent_enabled, bool firing, bool fired)
{
    if (!ascent_enabled) return Phase::Off;
    if (fired) return Phase::Fired;
    if (c.lockout != Lockout::None) return Phase::LockedOut;
    if (firing) return Phase::Firing;
    return c.waiting_tilt ? Phase::WaitTilt : Phase::Delay;
}

inline const char* causeName(Cause c)
{
    switch (c)
    {
        case Cause::None:          return "not due";
        case Cause::Delay:         return "its delay";
        case Cause::PredictedTilt: return "the predicted tilt";
        case Cause::MaxDelay:      return "the max delay";
    }
    return "unknown";
}

inline const char* lockoutName(Lockout l)
{
    switch (l)
    {
        case Lockout::None:         return "none";
        case Lockout::Restored:     return "restored flight";
        case Lockout::Apogee:       return "apogee before it was due";
        case Lockout::AttitudeLost: return "no IMU attitude";
        case Lockout::Tilt:         return "tilt over the since-launch limit";
        case Lockout::Height:       return "under its minimum height";
        case Lockout::Speed:        return "under its minimum climb rate";
        case Lockout::Config:       return "trigger fails the config check";
        case Lockout::TiltAtFire:   return "tilt over the limit when it was due to fire";
    }
    return "unknown";
}

}  // namespace PyroAscent

#endif  // PYRO_ASCENT_POLICY_H
