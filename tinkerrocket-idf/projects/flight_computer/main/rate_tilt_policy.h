#pragma once
// Three additions to the guided pitch/yaw fin command. All three are OFF at
// zero, the factory value, and then the command is bit for bit what it was:
// accel command x accel_to_fin.
//
//   - The accel-to-fin gain falls with dynamic pressure above a set speed.
//     Fin force grows with speed squared, so one gain cannot suit both 80 and
//     200 m/s: in the simulator the 3 in testbed on a J350 swings itself apart
//     on a fixed 4 deg per m/s^2. The gain is only ever reduced.
//   - Rate damping: fin against the pitch and yaw rate, for as long as the
//     vehicle steers. The gain is given at 35 m/s and scaled by 1/q, so it
//     adds about the same damping at every speed.
//   - Boost tilt hold: fin against the lean from vertical while the motor
//     burns, when a few degrees of lean turn thrust into sideways speed. Off
//     in the coast: a stable vehicle has to lean into the wind to fly
//     straight up, and holding it to vertical would make it drift. It falls
//     with dynamic pressure above the same set speed as the accel-to-fin
//     gain, so that one set of gains suits an airframe on any motor.
//
// The same law as the simulator's (tinkerrocket-sim control/rate_tilt.py and
// physics/qbar_schedule.py); tests_cpp/test_rate_tilt_policy.cpp checks this
// file against numbers that code produced.
//
// Signs, body FRD. A positive pitch fin command turns the nose toward +z, a
// positive yaw fin command toward +y, and tilt and tilt rate are positive the
// same way. A positive FRD pitch rate q turns the nose toward -z, so the
// pitch tilt rate is -q; the yaw tilt rate is +r.
//
// A turn rate or attitude that is not finite adds nothing: the flown law
// carries on without that term. Pure, so it is host-tested.

#include <cmath>

namespace RateTilt {

constexpr float RHO_REF_KG_M3       = 1.225f;
constexpr float RATE_REF_SPEED_MPS  = 35.0f;  // the speed the rate gain is given at
constexpr float RATE_MIN_SPEED_MPS  = 15.0f;  // no more gain below this speed
constexpr float RATE_MAX_SCALE      = 4.0f;   // nor more than this many times the set gain

struct Gains
{
    float gain_fall_speed_mps    = 0.0f;  // accel-to-fin and the tilt hold fall with 1/q above this speed; 0 = fixed
    float rate_deg_per_rps       = 0.0f;  // fin deg per rad/s, at RATE_REF_SPEED_MPS; 0 = off
    float boost_tilt_deg_per_rad = 0.0f;  // fin deg per rad of lean, motor burning; 0 = off
};

struct Fins
{
    float pitch_deg;
    float yaw_deg;
};

// q_ref / q for a reference speed at sea level, floored in speed and capped.
// An air density that makes no sense counts as sea level.
inline float qScale(float speed_mps, float rho_kg_m3, float ref_speed_mps,
                    float min_speed_mps, float max_scale)
{
    const float rho = (rho_kg_m3 > 0.05f && rho_kg_m3 < 2.0f) ? rho_kg_m3 : RHO_REF_KG_M3;
    const float v = speed_mps > min_speed_mps ? speed_mps : min_speed_mps;
    if (!(v > 0.0f)) return max_scale;
    const float ratio = ref_speed_mps / v;
    const float scale = (RHO_REF_KG_M3 / rho) * ratio * ratio;
    return scale < max_scale ? scale : max_scale;
}

// A gain as set, less what it falls above the set speed.
inline float fallen(float gain, const Gains& g, float speed_mps, float rho_kg_m3)
{
    if (!(g.gain_fall_speed_mps > 0.0f)) return gain;
    return gain * qScale(speed_mps, rho_kg_m3, g.gain_fall_speed_mps, 0.0f, 1.0f);
}

// The accel-to-fin gain to fly at this speed.
inline float accelToFin(float accel_to_fin_deg, const Gains& g, float speed_mps, float rho_kg_m3)
{
    return fallen(accel_to_fin_deg, g, speed_mps, rho_kg_m3);
}

// Lean of the nose from vertical toward body +z (pitch) and +y (yaw), rad,
// from the body-FRD to NED quaternion: the world's down in the body frame.
inline Fins leanRad(const float (&quat)[4])
{
    const float down_y = 2.0f * (quat[2] * quat[3] + quat[0] * quat[1]);
    const float down_z = 1.0f - 2.0f * (quat[1] * quat[1] + quat[2] * quat[2]);
    const auto asin1 = [](float s) {
        return std::asin(s > 1.0f ? 1.0f : (s < -1.0f ? -1.0f : s));   // NaN stays NaN
    };
    return {asin1(down_z), asin1(down_y)};
}

// Rate damping and the boost tilt hold on top of the flown command. rates_rps
// is the body rate (p, q, r). Not limited here: the mixer's per-fin limit
// applies, as it does to the flown command.
inline Fins addTerms(Fins fins, const Gains& g, const float (&quat)[4], const float (&rates_rps)[3],
                     float speed_mps, float rho_kg_m3, bool motor_burning)
{
    if (g.rate_deg_per_rps > 0.0f)
    {
        const float k = g.rate_deg_per_rps * qScale(speed_mps, rho_kg_m3, RATE_REF_SPEED_MPS,
                                                    RATE_MIN_SPEED_MPS, RATE_MAX_SCALE);
        const float pitch = -k * -rates_rps[1];
        const float yaw   = -k * rates_rps[2];
        if (std::isfinite(pitch) && std::isfinite(yaw))
        {
            fins.pitch_deg += pitch;
            fins.yaw_deg   += yaw;
        }
    }
    if (g.boost_tilt_deg_per_rad > 0.0f && motor_burning)
    {
        const float k = fallen(g.boost_tilt_deg_per_rad, g, speed_mps, rho_kg_m3);
        const Fins lean = leanRad(quat);
        if (std::isfinite(lean.pitch_deg) && std::isfinite(lean.yaw_deg))
        {
            fins.pitch_deg -= k * lean.pitch_deg;
            fins.yaw_deg   -= k * lean.yaw_deg;
        }
    }
    return fins;
}

}  // namespace RateTilt
