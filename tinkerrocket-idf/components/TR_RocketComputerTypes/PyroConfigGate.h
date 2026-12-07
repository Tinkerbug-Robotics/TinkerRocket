#ifndef PYRO_CONFIG_GATE_H
#define PYRO_CONFIG_GATE_H

// #1775: the acceptance check for the pyro channel config (PyroConfigData:
// BLE command 34 on the OC, PYRO_CONFIG_PENDING on the FC, and both boot
// loads), as pure functions shared by both computers and host-tested
// (RollProfileGate.h precedent).  Since the ascent modes (staging, air
// start), the frame is PyroConfigFrame, and an ascent channel's limits (its
// tilt when it fires and since launch, its height and its climb) are checked
// with its trigger.
//
// Before, the config was applied and saved with only the frame CRC and the
// payload length checked. Three kinds of value leave an ENABLED channel
// unable to fire when it is needed:
//   - a mode other than 0 or 1 matches neither trigger branch, so the channel
//     stays Idle for the whole flight;
//   - a NaN value never satisfies `elapsed_s >= val` (time mode) or the deploy
//     gate's `<=` comparisons (altitude mode);
//   - an altitude of 0 m or less fires, on a trusted barometer, only once the
//     pad-referenced altitude reaches it while still descending: about
//     touchdown, or never on a landing site above the pad.
// The iOS dashboard's pyro sheet sent the last one for a cleared field
// (`Float(s) ?? 0`), and the pad health bits, built from "enabled" and
// continuity alone, read such a channel OK.
//
// An ascent channel (time after launch or after burnout: a motor igniter or
// a separation charge) has a delay and two tilt limits: the tilt when it
// fires and the since-launch tilt; and may wait past its delay for a
// predicted tilt, up to a max delay (delay until).  A delay past PYRO_ASCENT_MAX_DELAY_S is
// a typo (a millisecond value sent as seconds), and a tilt when it fires of 0
// is the "not set" an older app's frame carries: an ascent channel with no
// limit would light a motor at any attitude, so it is refused rather than
// flown with a default.  A since-launch tilt, min height or min climb of 0 is
// the "not given" of a frame from before them, and flies as before
// (pyroAscentEverLimit() and the two after it): that frame's one tilt was
// latched from launch, and the floors were fixed at 15 m and 15 m/s.
//
// The policy is REFUSE, never clamp (RollProfileGate.h): a refused frame
// leaves the previous config in place, the log names the failing channel and
// rule, and the config readback re-states what the rocket holds.
//
// Only ENABLED channels are checked. A disabled channel's mode and value are
// never read: the trigger loop, the flight timeout and the health bits all
// skip it, and both apps send whatever the profile last held for it.
// "Enabled" is any nonzero byte, as the FC's pyroChEnabled() and the OC's
// cache read it.

#include <cmath>
#include <stdint.h>

#include "RocketComputerTypes.h"

// Longest time-after-apogee delay accepted, in seconds.
//
// A policy bound, chosen for #1775, not a limit of the hardware. A deployment
// by time is a drogue or its backup, seconds after apogee; a main is set by
// altitude. The FC services the triggers only in INFLIGHT, so a delay that
// outlasts the descent never fires at all, and the rocket lands without it.
// 120 s leaves two minutes and refuses a millisecond value sent as seconds
// ("1500" for 1.5 s). An event wanted later than that on a high flight is set
// by altitude. A negative delay is refused too: it would fire at apogee,
// which 0 s already says.
inline constexpr float PYRO_TRIGGER_MAX_DELAY_S = 120.0f;

// Lowest altitude-on-descent accepted, in meters above the pad.
//
// At or below 0 m a channel fires at touchdown on a trusted barometer, or
// never on a landing site above the pad: that is what a cleared field sent.
// 30 m (98 ft) refuses those and the typos near them; a main set lower has
// little height left to open in. On the GNSS backstop the same setting fires
// 25 m higher (MainDeployGate's gnss_margin_m).
inline constexpr float PYRO_TRIGGER_MIN_ALTITUDE_M = 30.0f;

// Longest delay an ascent channel (time after launch or after burnout)
// accepts, in seconds.  A policy bound: an ascent channel never fires after
// apogee, and 60 s is past apogee on any flight these boards fly from a
// burnout or a launch, so a longer delay could only lock the channel out.
// It refuses a millisecond value sent as seconds ("500" for 0.5 s).
inline constexpr float PYRO_ASCENT_MAX_DELAY_S = 60.0f;

// Largest tilt WHEN IT FIRES an ascent channel accepts, in whole degrees
// from vertical.  1 is the smallest: 0 is "not set" (PyroAscentConfigData).
// Above 45 deg a motor lit would drive the vehicle more sideways than up.
inline constexpr uint8_t PYRO_ASCENT_MAX_TILT_DEG = 45;

// Largest SINCE-LAUNCH tilt an ascent channel accepts, in whole degrees from
// vertical (PyroAscentLimitsData).  The smallest is the channel's own tilt
// when it fires: the tilt when it fires is one of the tilts since launch, so
// a smaller since-launch limit would leave the other unread, and is taken
// for the two swapped.  90 deg is the nose level: a rocket that has been past
// it has turned over, and no ascent channel should fire on it.
inline constexpr uint8_t PYRO_ASCENT_MAX_TILT_EVER_DEG = 90;

// The height and climb an ascent channel needs when its delay has run
// (PyroAscentPolicy.h): under either, the channel never fires that flight.
// Fixed floors from 2026-11-30, settings per channel since 2026-12-06 (owner:
// "user inputs with the current values as defaults").  These two are the
// defaults the apps offer, and what a config from before the settings flies
// with (0 = not given, pyroAscentLimits()).
//
// Height above the pad: clears any launch rail with margin, and holds a
// motor that a false launch call, or a vehicle hung on the rail, would light
// on the ground.  15 m is reached about 0.8 s after launch at 5 g.
inline constexpr float PYRO_ASCENT_MIN_HEIGHT_M = 15.0f;
// Vertical speed, up: a vehicle climbing slower than a safe rail exit
// (about 15 m/s) is not in a stable climb, and one near apogee or falling
// is not one to light a motor in.
inline constexpr float PYRO_ASCENT_MIN_SPEED_UP_MPS = 15.0f;

// The range a channel's own height and climb may take.  A policy bound,
// chosen 2026-12-06, not a limit of the hardware.  The low end keeps a floor
// under both: 3 m (10 ft) and 3 m/s (10 ft/s) still hold a motor that a false
// launch call would light on the pad, where the IMU's height and climb stay
// near zero.  The high end refuses a typo (a value in feet sent as meters is
// still accepted, and only locks the channel out by asking for more): 10 km
// and 1 km/s are past what an ascent channel on these boards could want.
inline constexpr float PYRO_ASCENT_MIN_HEIGHT_LOW_M    = 3.0f;
inline constexpr float PYRO_ASCENT_MIN_HEIGHT_HIGH_M   = 10000.0f;
inline constexpr float PYRO_ASCENT_MIN_SPEED_UP_LOW_MPS  = 3.0f;
inline constexpr float PYRO_ASCENT_MIN_SPEED_UP_HIGH_MPS = 1000.0f;

// DELAY UNTIL (owner, 2026-12-06; PyroAscentLimitsData): the predicted tilt
// an ascent channel waits for, from 1 deg to the channel's own tilt when it
// fires.  The forecast runs ahead of the tilt it checks when it fires, so a
// wait for more than that limit would end, on a steady turn, with the nose
// already past it and the channel locked out.  The latest it waits, its max
// delay, is from the channel's delay up to PYRO_ASCENT_MAX_DELAY_S, on the
// delay's own clock: a max delay before the delay could never end the wait.
inline constexpr uint8_t PYRO_ASCENT_UNTIL_TILT_LOW_DEG = 1;

// Why a config was refused. The log line names it, and the apps' own copy of
// the rule (PyroTriggerRule) says the same range to the operator.
enum PyroConfigRc : uint8_t
{
    PYRO_CFG_OK           = 0,
    PYRO_CFG_REJ_MODE     = 1,  // an enabled channel's mode is not 0-3
    PYRO_CFG_REJ_VALUE    = 2,  // its value is NaN or infinite
    PYRO_CFG_REJ_DELAY    = 3,  // time after apogee, outside [0, PYRO_TRIGGER_MAX_DELAY_S]
    PYRO_CFG_REJ_ALTITUDE = 4,  // altitude mode, below PYRO_TRIGGER_MIN_ALTITUDE_M
    PYRO_CFG_REJ_ASCENT_DELAY = 5,  // ascent mode, outside [0, PYRO_ASCENT_MAX_DELAY_S]
    PYRO_CFG_REJ_TILT     = 6,  // ascent mode, tilt when it fires not in [1, PYRO_ASCENT_MAX_TILT_DEG]
    PYRO_CFG_REJ_TILT_EVER = 7, // ascent mode, since-launch tilt neither 0 nor in
                                // [tilt when it fires, PYRO_ASCENT_MAX_TILT_EVER_DEG]
    PYRO_CFG_REJ_MIN_HEIGHT = 8,  // ascent mode, min height neither 0 nor in
                                  // [PYRO_ASCENT_MIN_HEIGHT_LOW_M, _HIGH_M]
    PYRO_CFG_REJ_MIN_CLIMB  = 9,  // ascent mode, min climb neither 0 nor in
                                  // [PYRO_ASCENT_MIN_SPEED_UP_LOW_MPS, _HIGH_MPS]
    PYRO_CFG_REJ_UNTIL_TILT = 10, // ascent mode, delay until on with a predicted tilt
                                  // over the tilt when it fires
    PYRO_CFG_REJ_UNTIL_MAX  = 11, // ascent mode, delay until on with a max delay
                                  // before the delay or past PYRO_ASCENT_MAX_DELAY_S
};

// One ascent channel's limits beyond its delay, as stored: the tilt when it
// fires (PyroAscentConfigData) and the rest (PyroAscentLimitsData), where 0
// in any of the last three is "not given".  Recovery channels carry them
// too, and nothing reads them there.
struct PyroAscentLimits
{
    uint8_t  max_tilt_deg      = 0;     // the tilt when it fires; 0 = not set (refused)
    uint8_t  max_tilt_ever_deg = 0;     // since launch; 0 = the tilt when it fires
    float    min_height_m      = 0.0f;  // 0 = PYRO_ASCENT_MIN_HEIGHT_M
    float    min_climb_mps     = 0.0f;  // 0 = PYRO_ASCENT_MIN_SPEED_UP_MPS
    uint8_t  until_tilt_deg    = 0;     // delay until: the predicted tilt; 0 = off
    uint16_t until_max_ms      = 0;     // delay until: the latest, ms; read only when on
};

// Delay until is on for the channel.
inline bool pyroAscentUntil(const PyroAscentLimits& l) { return l.until_tilt_deg != 0; }

// What a channel flies with: "not given" read as before the settings.  The
// since-launch tilt is its own, or its tilt when it fires, which every ascent
// channel latched before the two were apart; the height and climb are their
// own, or the fixed floors they replaced.
inline uint8_t pyroAscentEverLimit(const PyroAscentLimits& l)
{
    return l.max_tilt_ever_deg != 0 ? l.max_tilt_ever_deg : l.max_tilt_deg;
}
inline float pyroAscentMinHeight(const PyroAscentLimits& l)
{
    return l.min_height_m != 0.0f ? l.min_height_m : PYRO_ASCENT_MIN_HEIGHT_M;
}
inline float pyroAscentMinClimb(const PyroAscentLimits& l)
{
    return l.min_climb_mps != 0.0f ? l.min_climb_mps : PYRO_ASCENT_MIN_SPEED_UP_MPS;
}

// Channel idx's limits from the frame's two ascent blocks.
inline PyroAscentLimits pyroAscentLimits(const PyroAscentConfigData& a,
                                         const PyroAscentLimitsData& l, int idx)
{
    PyroAscentLimits out;
    if (idx >= 0 && idx < 4)
    {
        out.max_tilt_deg      = a.max_tilt_deg[idx];
        out.max_tilt_ever_deg = l.max_tilt_ever_deg[idx];
        out.min_height_m      = l.min_height_m[idx];
        out.min_climb_mps     = l.min_climb_mps[idx];
        out.until_tilt_deg    = l.until_tilt_deg[idx];
        out.until_max_ms      = l.until_max_ms[idx];
    }
    return out;
}

// An ascent channel's limits on their own: the tilts, then the height and
// the climb.  0 is accepted for the last three ("not given").
inline PyroConfigRc pyroAscentLimitsRc(const PyroAscentLimits& l)
{
    if (!(l.max_tilt_deg >= 1 && l.max_tilt_deg <= PYRO_ASCENT_MAX_TILT_DEG))
    {
        return PYRO_CFG_REJ_TILT;
    }
    if (!(l.max_tilt_ever_deg == 0 ||
          (l.max_tilt_ever_deg >= l.max_tilt_deg &&
           l.max_tilt_ever_deg <= PYRO_ASCENT_MAX_TILT_EVER_DEG)))
    {
        return PYRO_CFG_REJ_TILT_EVER;
    }
    // NaN fails both comparisons, so it is refused.
    if (!(l.min_height_m == 0.0f ||
          (l.min_height_m >= PYRO_ASCENT_MIN_HEIGHT_LOW_M &&
           l.min_height_m <= PYRO_ASCENT_MIN_HEIGHT_HIGH_M)))
    {
        return PYRO_CFG_REJ_MIN_HEIGHT;
    }
    if (!(l.min_climb_mps == 0.0f ||
          (l.min_climb_mps >= PYRO_ASCENT_MIN_SPEED_UP_LOW_MPS &&
           l.min_climb_mps <= PYRO_ASCENT_MIN_SPEED_UP_HIGH_MPS)))
    {
        return PYRO_CFG_REJ_MIN_CLIMB;
    }
    if (pyroAscentUntil(l) && l.until_tilt_deg > l.max_tilt_deg)
    {
        return PYRO_CFG_REJ_UNTIL_TILT;
    }
    return PYRO_CFG_OK;
}

// The delay as the policy counts it, in whole milliseconds (PyroAscentPolicy.h
// due()), so the max delay is compared on the same clock.
inline uint32_t pyroAscentDelayMs(float delay_s)
{
    return (uint32_t)std::lround((double)delay_s * 1000.0);
}

// Delay until's max delay, read only when it is on: from the delay to
// PYRO_ASCENT_MAX_DELAY_S.  The delay is already in range here.
inline PyroConfigRc pyroAscentUntilRc(const PyroAscentLimits& l, float delay_s)
{
    if (!pyroAscentUntil(l))
    {
        return PYRO_CFG_OK;
    }
    if (!(l.until_max_ms >= pyroAscentDelayMs(delay_s) &&
          l.until_max_ms <= pyroAscentDelayMs(PYRO_ASCENT_MAX_DELAY_S)))
    {
        return PYRO_CFG_REJ_UNTIL_MAX;
    }
    return PYRO_CFG_OK;
}

// One enabled channel's trigger.  `lim` is the channel's ascent limits, read
// only for an ascent mode; a caller with no ascent settings passes none,
// whose tilt when it fires of 0 refuses an ascent mode.
inline PyroConfigRc pyroTriggerRc(uint8_t mode, float value, const PyroAscentLimits& lim)
{
    if (mode != PYRO_TRIGGER_TIME_AFTER_APOGEE && mode != PYRO_TRIGGER_ALTITUDE_ON_DESCENT &&
        !pyroTriggerIsAscent(mode))
    {
        return PYRO_CFG_REJ_MODE;
    }
    if (!std::isfinite(value))
    {
        return PYRO_CFG_REJ_VALUE;
    }
    if (mode == PYRO_TRIGGER_TIME_AFTER_APOGEE)
    {
        return (value >= 0.0f && value <= PYRO_TRIGGER_MAX_DELAY_S) ? PYRO_CFG_OK
                                                                     : PYRO_CFG_REJ_DELAY;
    }
    if (pyroTriggerIsAscent(mode))
    {
        if (!(value >= 0.0f && value <= PYRO_ASCENT_MAX_DELAY_S))
        {
            return PYRO_CFG_REJ_ASCENT_DELAY;
        }
        const PyroConfigRc rc = pyroAscentLimitsRc(lim);
        return rc != PYRO_CFG_OK ? rc : pyroAscentUntilRc(lim, value);
    }
    return (value >= PYRO_TRIGGER_MIN_ALTITUDE_M) ? PYRO_CFG_OK : PYRO_CFG_REJ_ALTITUDE;
}

// The same with the tilt when it fires alone, the rest not given: a config
// from before the ascent limits.
inline PyroConfigRc pyroTriggerRc(uint8_t mode, float value, uint8_t max_tilt_deg = 0)
{
    PyroAscentLimits lim;
    lim.max_tilt_deg = max_tilt_deg;
    return pyroTriggerRc(mode, value, lim);
}

// One channel of the wire structs, by index 0-3.
struct PyroConfigChannel
{
    bool             enabled = false;
    uint8_t          mode    = 0;
    float            value   = 0.0f;
    PyroAscentLimits ascent;   // ascent modes only
};

inline PyroConfigChannel pyroConfigChannel(const PyroConfigData& c, int idx)
{
    PyroConfigChannel ch;
    switch (idx)
    {
        case 0: ch.enabled = c.ch1_enabled != 0; ch.mode = c.ch1_trigger_mode; ch.value = c.ch1_trigger_value; break;
        case 1: ch.enabled = c.ch2_enabled != 0; ch.mode = c.ch2_trigger_mode; ch.value = c.ch2_trigger_value; break;
        case 2: ch.enabled = c.ch3_enabled != 0; ch.mode = c.ch3_trigger_mode; ch.value = c.ch3_trigger_value; break;
        case 3: ch.enabled = c.ch4_enabled != 0; ch.mode = c.ch4_trigger_mode; ch.value = c.ch4_trigger_value; break;
    }
    return ch;
}

inline PyroConfigChannel pyroConfigChannel(const PyroConfigFrame& f, int idx)
{
    PyroConfigChannel ch = pyroConfigChannel(f.config, idx);
    ch.ascent = pyroAscentLimits(f.ascent, f.limits, idx);
    return ch;
}

// The frame an app that predates the ascent modes sends: its 24 bytes, the
// tail zeroed (no ascent limits).  Also what a stored record without the
// ascent keys loads as.
inline PyroConfigFrame pyroConfigFrame(const PyroConfigData& c)
{
    PyroConfigFrame f = {};
    f.config = c;
    return f;
}

// The verdict on a whole config: the first enabled channel that fails, as
// 1-4, and its rule. channel is 0 when every enabled channel passes.
struct PyroConfigVerdict
{
    PyroConfigRc rc      = PYRO_CFG_OK;
    uint8_t      channel = 0;
};

inline PyroConfigVerdict pyroConfigCheck(const PyroConfigFrame& f)
{
    for (int i = 0; i < 4; ++i)
    {
        const PyroConfigChannel ch = pyroConfigChannel(f, i);
        if (!ch.enabled)
        {
            continue;
        }
        const PyroConfigRc rc = pyroTriggerRc(ch.mode, ch.value, ch.ascent);
        if (rc != PYRO_CFG_OK)
        {
            return { rc, (uint8_t)(i + 1) };
        }
    }
    return {};
}

// A config with no ascent settings: an ascent channel in it is refused.
inline PyroConfigVerdict pyroConfigCheck(const PyroConfigData& c)
{
    return pyroConfigCheck(pyroConfigFrame(c));
}

// #1775: one channel's pad health bit (SH_PYRO), as the FC's scorecard builds
// it (#303). A channel not enabled is NA, so it is left out of the go/no-go.
// One whose trigger fails the check is BAD whatever its continuity, since it
// cannot fire when it is needed. Otherwise continuity decides: DEGRADED until
// it is read, then OK or BAD.
// An ascent channel's limits are checked with its trigger.
inline SensorHealthState pyroChannelHealth(bool enabled, uint8_t mode, float value,
                                           bool cont_known, bool cont,
                                           const PyroAscentLimits& lim)
{
    if (!enabled)
    {
        return SH_NA;
    }
    if (pyroTriggerRc(mode, value, lim) != PYRO_CFG_OK)
    {
        return SH_BAD;
    }
    if (!cont_known)
    {
        return SH_DEGRADED;
    }
    return cont ? SH_OK : SH_BAD;
}

// The same with the tilt when it fires alone (a config from before the
// ascent limits).
inline SensorHealthState pyroChannelHealth(bool enabled, uint8_t mode, float value,
                                           bool cont_known, bool cont,
                                           uint8_t max_tilt_deg = 0)
{
    PyroAscentLimits lim;
    lim.max_tilt_deg = max_tilt_deg;
    return pyroChannelHealth(enabled, mode, value, cont_known, cont, lim);
}

// Short tag for the log line naming the rule.
inline const char* pyroConfigRcName(PyroConfigRc rc)
{
    switch (rc)
    {
        case PYRO_CFG_OK:           return "ok";
        case PYRO_CFG_REJ_MODE:     return "trigger mode not 0-3";
        case PYRO_CFG_REJ_VALUE:    return "value not finite";
        case PYRO_CFG_REJ_DELAY:    return "delay outside 0-120 s";
        case PYRO_CFG_REJ_ALTITUDE: return "altitude below 30 m";
        case PYRO_CFG_REJ_ASCENT_DELAY: return "ascent delay outside 0-60 s";
        case PYRO_CFG_REJ_TILT:     return "tilt when it fires not 1-45 deg";
        case PYRO_CFG_REJ_TILT_EVER: return "since-launch tilt under the tilt when it fires, or over 90 deg";
        case PYRO_CFG_REJ_MIN_HEIGHT: return "min height outside 3-10000 m";
        case PYRO_CFG_REJ_MIN_CLIMB:  return "min climb outside 3-1000 m/s";
        case PYRO_CFG_REJ_UNTIL_TILT: return "delay until's predicted tilt over the tilt when it fires";
        case PYRO_CFG_REJ_UNTIL_MAX:  return "delay until's max delay before the delay, or over 60 s";
    }
    return "unknown";
}

#endif  // PYRO_CONFIG_GATE_H
