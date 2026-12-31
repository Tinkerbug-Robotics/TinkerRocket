#pragma once

#include <stdint.h>

#include "RocketComputerTypes.h"   // LORA_PYRO_*, PSF_*, RocketState

// ============================================================================
// Which charges fired, over the radio (#2157, owner decision 2026-12-28).
//
// The v8 SLOW frame's last byte (LoRaSlowData::pyro). The rocket fills it, the
// base station hands it to the phone.
//
//   - FIRED means that the flight computer sent the pulse, not that the charge
//     burned. Continuity stays beside it (the FAST frame's health word).
//   - Nobody may read "not fired" out of a missing report. So a phone gets the
//     report as a key of its own that is absent when there is none, and "not
//     fired" counts only from a frame that itself said LANDED.
//   - A flight computer that is silent, off or starting has no word on this:
//     the fired bits are then 0 with LORA_PYRO_FC_CURRENT 0, which reads as
//     "treat as live", never as "fired".
//
// Pure: tests_cpp/test_lora_pyro_report.cpp.
// ============================================================================

namespace lora_pyro
{

// ---- the rocket ----

// pyro_status: the flight computer's last word (NonSensorData, PSF_*).
// fc_current: that word is fresh. fault_trip: the out computer has cut a pulse
// short for its current since it started (its own knowledge, so always valid).
inline uint8_t pack(uint8_t pyro_status, bool fc_current, bool fault_trip)
{
    uint8_t b = fault_trip ? LORA_PYRO_FAULT_TRIP : 0;
    if (!fc_current) return b;
    b |= LORA_PYRO_FC_CURRENT;
    if (pyro_status & PSF_CH1_FIRED) b |= 1u << 0;
    if (pyro_status & PSF_CH2_FIRED) b |= 1u << 1;
    if (pyro_status & PSF_CH3_FIRED) b |= 1u << 2;
    if (pyro_status & PSF_CH4_FIRED) b |= 1u << 3;
    return b;
}

// ---- the base station ----

// The phone's "pr": the byte as the rocket sent it, and this bit when the frame
// that brought it said LANDED.
inline constexpr uint16_t kAppLanded = 0x100;

// One rocket's last report. The newest always wins, also one that takes a FIRED
// back. A link that goes quiet keeps it. A launch or a restart ends it, because
// it then speaks of another flight's charges.
class Kept
{
public:
    // Every telemetry frame from this rocket, before its own report. restart:
    // the frame counter started over (another board, or this one switched on).
    void onFrame(uint8_t rocket_state, bool restart)
    {
        const Phase now = phaseOf(rocket_state);
        const bool same_flight = now == phase_ || (phase_ == Phase::Flight && now == Phase::Landed);
        if (restart || !same_flight) reported_ = false;
        phase_ = now;
    }

    // A v8 SLOW frame's byte.
    void onReport(uint8_t pyro, uint8_t rocket_state)
    {
        reported_ = true;
        value_    = (uint16_t)(pyro | (rocket_state == LANDED ? kAppLanded : 0u));
    }

    // A SLOW frame without one: the rocket runs older firmware.
    void onNoReport() { reported_ = false; }

    bool     reported() const { return reported_; }
    uint16_t appValue() const { return value_; }   // only while reported()

private:
    enum class Phase : uint8_t { Ground, Flight, Landed };

    static Phase phaseOf(uint8_t rocket_state)
    {
        return rocket_state == INFLIGHT ? Phase::Flight
             : rocket_state == LANDED   ? Phase::Landed
                                        : Phase::Ground;
    }

    bool     reported_ = false;
    Phase    phase_    = Phase::Ground;
    uint16_t value_    = 0;
};

}  // namespace lora_pyro
