#ifndef PID_CONFIG_GATE_H
#define PID_CONFIG_GATE_H

// The roll PID config (BLE / LoRa cmd 13, PIDConfigData: kp, ki, kd, min_cmd,
// max_cmd) acceptance policy, as PURE functions shared by both computers and
// host-tested (ServoConfigGate.h and RollProfileGate.h precedent).
//
// #1727. The FC loaded these five numbers into both roll PIDs (servo_control's
// and roll_rate_pid_standalone, the ground test's and the flight stabilization mix's) and
// into its NVS with no check at all, from the config frame and again at every
// boot; the OC cached them for the readback the same way. Every other value
// the app can tune is range-checked. Two operator slips then pin the fins for
// the whole flight, and nothing shows it on the pad, because the roll PID runs
// only in INFLIGHT (and in the ground roll test):
//   - min_cmd above max_cmd (a sign slip): constrain() (compat.h) is a ternary
//     on < and >, so with lo > hi it returns lo for every input -- a fixed
//     deflection on all four fins;
//   - a NaN or infinite gain or limit (the Android field takes "NaN" through
//     toFloatOrNull): a NaN passes every clamp on the way to the servo, and
//     in the 11-24 review's compile of the servo driver for the P4 (-O2) its
//     float-to-int cast lands every servo on its minimum pulse (#1727's
//     comment; TR_ServoControl::setServoAngles now maps it to neutral).
//
// Policy is REJECT, never clamp -- the rule ServoConfigGate.h states. A
// refused config leaves the previous gains flying and says so in the log.
//
// The rule:
//   - every value finite;
//   - no negative gain. A negative gain turns the roll loop into positive
//     feedback; which way a fin moves for a roll command is the fin layout's
//     roll-reverse mask (FinConfigData), not the sign of a gain. Zero is
//     allowed: ki = 0 and kd = 0 are ordinary tunes (kd is 0 by default), and
//     all three at 0 hold the fins neutral without turning roll control off;
//   - min_cmd < 0 < max_cmd: the loop must be able to push both ways, and
//     limits that do not straddle 0 hold a standing deflection;
//   - neither limit past PID_CMD_LIMIT_MAX_DEG. The servo path clamps to the
//     fin calibration anyway, so this rejects typos (a pulse width keyed into
//     the degrees field), not tunes.
// The bounds are generous on purpose, as ServoConfigGate.h's are: they refuse
// values that are not a roll tune at all, never one that is merely unusual.

#include <cmath>
#include <stdint.h>

// A fin deflection command past a quarter turn is not a fin angle.
static constexpr float PID_CMD_LIMIT_MAX_DEG = 90.0f;

enum PidConfigRc : uint8_t
{
    PID_CONFIG_OK               = 0,
    PID_CONFIG_REJ_NONFINITE    = 1,  // a NaN or +/-inf gain or limit
    PID_CONFIG_REJ_NEGATIVE     = 2,  // kp, ki or kd below zero
    PID_CONFIG_REJ_LIMITS       = 3,  // not min_cmd < 0 < max_cmd, or one past PID_CMD_LIMIT_MAX_DEG
};

// Non-finite is tested FIRST, so the log names it: every comparison with a
// NaN is false, and the later tests alone would call it a bad limit or gain.
static inline PidConfigRc pidConfigRc(float kp, float ki, float kd,
                                      float min_cmd, float max_cmd)
{
    if (!std::isfinite(kp) || !std::isfinite(ki) || !std::isfinite(kd) ||
        !std::isfinite(min_cmd) || !std::isfinite(max_cmd))
    {
        return PID_CONFIG_REJ_NONFINITE;
    }
    if (kp < 0.0f || ki < 0.0f || kd < 0.0f)
    {
        return PID_CONFIG_REJ_NEGATIVE;
    }
    if (!(min_cmd < 0.0f && max_cmd > 0.0f) ||
        min_cmd < -PID_CMD_LIMIT_MAX_DEG || max_cmd > PID_CMD_LIMIT_MAX_DEG)
    {
        return PID_CONFIG_REJ_LIMITS;
    }
    return PID_CONFIG_OK;
}

static inline bool pidConfigSane(float kp, float ki, float kd,
                                 float min_cmd, float max_cmd)
{
    return pidConfigRc(kp, ki, kd, min_cmd, max_cmd) == PID_CONFIG_OK;
}

static inline const char *pidConfigRcName(PidConfigRc rc)
{
    switch (rc)
    {
        case PID_CONFIG_OK:            return "ok";
        case PID_CONFIG_REJ_NONFINITE: return "non-finite value";
        case PID_CONFIG_REJ_NEGATIVE:  return "negative gain";
        case PID_CONFIG_REJ_LIMITS:    return "limits not min < 0 < max within 90 deg";
    }
    return "unknown";
}

#endif // PID_CONFIG_GATE_H
