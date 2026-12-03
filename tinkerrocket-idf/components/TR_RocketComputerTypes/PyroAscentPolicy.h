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
//   - TILT, latched (owner's decision 2026-11-30): the nose has stayed within
//     the channel's max_tilt_deg of vertical on EVERY pass from launch to the
//     fire. One pass over it, or one pass with no attitude to read, locks the
//     channel out for the flight, even if the vehicle comes back upright;
//   - the HARD floors, checked once when the delay has run (owner: not
//     settings): at least PYRO_ASCENT_MIN_HEIGHT_M above the pad and climbing
//     at PYRO_ASCENT_MIN_SPEED_UP_MPS or more. Under either it is locked out.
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

// Why a channel was locked out. None while it waits or once it has fired.
enum class Lockout : uint8_t
{
    None         = 0,
    Restored     = 1,   // a flight resumed after an FC reboot
    Apogee       = 2,   // apogee came before the delay ran
    AttitudeLost = 3,   // no IMU attitude on some pass before the fire
    Tilt         = 4,   // the nose passed max_tilt_deg on some pass
    Height       = 5,   // under PYRO_ASCENT_MIN_HEIGHT_M when the delay ran
    Speed        = 6,   // climbing slower than PYRO_ASCENT_MIN_SPEED_UP_MPS then
    Config       = 7,   // the channel's trigger fails the config check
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
    Lockout lockout       = Lockout::None;
    float   max_tilt_seen = 0.0f;   // deg, the largest tilt read before the fire (for the log)
    float   tilt_at_lock  = 0.0f;   // deg, what locked it out (Tilt)
    float   height_at_due = 0.0f;   // m, when the delay ran
    float   speed_at_due  = 0.0f;   // m/s up, when the delay ran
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
};

// The tilt from vertical of a nose at `pitch_rad` elevation (InertialVertical
// pitchRad(): + nose up), in degrees: 0 straight up, 90 level, 180 straight
// down.
inline float tiltFromPitchDeg(float pitch_rad)
{
    return 90.0f - pitch_rad * (180.0f / 3.14159265358979f);
}

// Has the channel's delay run?
inline bool due(uint8_t mode, float delay_s, const Inputs& in)
{
    if (!(delay_s >= 0.0f)) return false;
    const uint32_t delay_ms = (uint32_t)std::lround((double)delay_s * 1000.0);
    if (mode == PYRO_TRIGGER_TIME_AFTER_LAUNCH)
        return in.since_launch_ms >= delay_ms;
    if (mode == PYRO_TRIGGER_TIME_AFTER_BURNOUT)
        return in.burnout && in.since_burnout_ms >= delay_ms;
    return false;
}

// The lockouts read on every pass up to the fire: a restored flight, apogee,
// the attitude and the tilt. Latches the first that trips.
inline void everyPass(Channel& c, uint8_t max_tilt_deg, const Inputs& in)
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
        if (in.tilt_deg > (float)max_tilt_deg)
        {
            c.lockout = Lockout::Tilt;
            c.tilt_at_lock = in.tilt_deg;
        }
    }
}

// One pass for one enabled channel still Idle. Latches its lockout.
inline Verdict step(Channel& c, uint8_t mode, float delay_s, uint8_t max_tilt_deg,
                    const Inputs& in)
{
    if (c.lockout != Lockout::None)
        return Verdict::LockedOut;

    if (!pyroTriggerIsAscent(mode) ||
        pyroTriggerRc(mode, delay_s, max_tilt_deg) != PYRO_CFG_OK)
        c.lockout = Lockout::Config;
    else
        everyPass(c, max_tilt_deg, in);
    if (c.lockout != Lockout::None)
        return Verdict::LockedOut;

    if (!due(mode, delay_s, in))
        return Verdict::Wait;

    c.height_at_due = in.height_m;
    c.speed_at_due  = in.speed_up_mps;
    if (!(in.height_m >= PYRO_ASCENT_MIN_HEIGHT_M))
        c.lockout = Lockout::Height;
    else if (!(in.speed_up_mps >= PYRO_ASCENT_MIN_SPEED_UP_MPS))
        c.lockout = Lockout::Speed;
    if (c.lockout != Lockout::None)
        return Verdict::LockedOut;
    return Verdict::Fire;
}

// One pass for a channel step() has said Fire for that waits its turn: the
// FC fires one group at a time (flight_computer pyro_sequence_policy.h).
// Ascent channels met on one pass are one group and go together, but a group
// can wait for an earlier one: a second air-start pair set closer than 470 ms
// to the first starts its settle up to 470 ms after it. "Every pass from
// launch to the fire" still holds for the tilt, the attitude and apogee while
// it waits: Fire while they stay
// clear, LockedOut (latched) once one trips. The floors were read when the
// delay ran and are not read again.
inline Verdict queued(Channel& c, uint8_t max_tilt_deg, const Inputs& in)
{
    if (c.lockout == Lockout::None) everyPass(c, max_tilt_deg, in);
    return c.lockout != Lockout::None ? Verdict::LockedOut : Verdict::Fire;
}

inline const char* lockoutName(Lockout l)
{
    switch (l)
    {
        case Lockout::None:         return "none";
        case Lockout::Restored:     return "restored flight";
        case Lockout::Apogee:       return "apogee before the delay ran";
        case Lockout::AttitudeLost: return "no IMU attitude";
        case Lockout::Tilt:         return "tilt over the lockout";
        case Lockout::Height:       return "under the minimum height";
        case Lockout::Speed:        return "under the minimum climb rate";
        case Lockout::Config:       return "trigger fails the config check";
    }
    return "unknown";
}

}  // namespace PyroAscent

#endif  // PYRO_ASCENT_POLICY_H
