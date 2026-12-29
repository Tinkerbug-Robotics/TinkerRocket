#pragma once

#include <stdint.h>

// May a firmware update start, or finish, right now? (#1106, #2157 GAP-U2)
//
// Refused in flight, and while the pyro arm line is up. An update ends in a
// restart: the out computer's drops its half of the two-processor arm
// (OC_ARM_EN), the flight computer's drops the arm line and the firing pulse.
//
// "Arm line up" is not the ARMED of docs/glossary.md, which starts at Power
// On: the flight computer has to be on to take an update, so that rule would
// refuse every one of them. The apps draw the same line (RocketUpdateRefusal
// `pyroArmed`). A charge that is connected is the user's to answer for: the
// board cannot tell it from a test load.
//
// Pure so the table is host-testable (inflight_refusal_policy.h pattern).

namespace OtaVetoPolicy {

enum class Refusal : uint8_t { None = 0, InFlight = 1, PyroArmed = 2 };

struct Inputs {
    bool inflight_hold  = false;   // InflightRefusalPolicy::refuse
    bool restore_wait   = false;   // InflightRefusalPolicy::refuseAwaitingFc
    bool fc_frame_fresh = false;   // a NonSensorData frame within FC_FRAME_STALE_MS
    bool fc_says_armed  = false;   // NSF_PYRO_ARMED in the last one: the live PYRO_ARM pin
    bool consent_up     = false;   // this board's arm consent, for a test fire or a flight
};

// In flight first: it is the reason that lasts, and the one the user can act on.
inline Refusal decide(const Inputs& in)
{
    if (in.inflight_hold || in.restore_wait) return Refusal::InFlight;
    // The arm line is up for a fire pulse only. Without fresh frames its last
    // word is old, and holding on it would refuse the update that revives a
    // flight computer which stopped talking.
    if (in.fc_frame_fresh && in.fc_says_armed) return Refusal::PyroArmed;
    if (in.consent_up) return Refusal::PyroArmed;
    return Refusal::None;
}

// The `err` token of ota_status; nullptr when the update may go ahead.
inline const char* token(Refusal r)
{
    switch (r)
    {
        case Refusal::InFlight:  return "inflight_refused";
        case Refusal::PyroArmed: return "pyro_armed";
        case Refusal::None:      break;
    }
    return nullptr;
}

}  // namespace OtaVetoPolicy
