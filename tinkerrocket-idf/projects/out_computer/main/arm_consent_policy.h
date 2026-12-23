#pragma once

#include <stdint.h>

#include "sim_flag_run.h"

// When the OC gives its half of the Beetle's two-processor pyro arm.
//
// On the Beetle (TR_BOARD_M2) the squib return FET U9 closes only while BOTH
// FC_ARM (FC GPIO44) and OC_ARM_EN (OC GPIO11, config::ARM_CONSENT_PIN) are
// high: Q12 and Q14 in series pull Q13's base, and Q13 drives U9's gate from
// the pack. With U9 open the return reaches ground only through R73 (2.2 k),
// the continuity-sense path: ~3.6 mA into an e-match, two orders of magnitude
// short of firing it, yet enough to light a bench LED. That is how the bench
// found this (2026-09-24). #1168 drove consent LOW at boot and nothing ever
// raised it, so no channel could fire in a ground test OR in flight, while
// continuity read true and an LED "fired" (design review 2026-09-21, findings
// 50 and 53).
//
// The Tinker-Mantis V10 (TR_BOARD_V10, #1593) carries the same chain with the
// same designators: FC_ARM is P4 GPIO33 through R132, OC_ARM_EN is S3 GPIO14,
// and INA_ALERT (S3 GPIO18) gives the #1553 trip its interrupt. The rule below
// is board-independent. The reboot notes further down name the Beetle's pads;
// on the V10 the four FIRE nets are P4 GPIO6/11/9/13, each held off through an
// FC reset by its R78-R81 pull-down, and FC_ARM's GPIO33 has no pull at reset
// (unlike the Beetle's GPIO44), so U9 stays open through an FC boot even with
// consent up. Both are datasheet readings until the first article's scope
// check (hardware/tinker-mantis/v10-bring-up.md).
//
// The FC raises FC_ARM only around a pulse, PYRO_ARM_SETTLE_MS (10) plus
// PYRO_FIRE_DURATION_MS (200), from either the in-flight deployment state
// machine or the PYRO_FIRE_TEST ground test. Consent must already be up when
// it does. There are exactly two reasons for it to be:
//
//   FireTest — the OC is serving a PYRO_FIRE_TEST to the FC. Every staging of
//     the command (CMD_REPEAT_LIMIT deliveries, plus any re-stage after a
//     dropped stage) opens or extends a window to kFireTestHoldMs past that
//     staging. It is keyed on the serve, not on the BLE/LoRa enqueue, because
//     the queue can hold the command behind the one being served for a second
//     or more. The FC reads a staged frame on its NEXT 250 ms poll and then runs
//     ARM -> settle -> FIRE synchronously: about 0.5 s from staging to the end
//     of the pulse at nominal timing, so 2 s is roughly 4x. Both entry points
//     refuse a fire test while the FC rail is off or the rocket is INFLIGHT,
//     and the FC refuses one after landing, so this window never opens in
//     flight.
//
//   Flight — the OC believes a REAL flight may be in progress: the #1162
//     InflightRefusalPolicy hold (the FC's latest word is INFLIGHT, and if the
//     FC has gone silent, less than MAX_FLIGHT_TIME has passed since the OC
//     first saw INFLIGHT). It is the same predicate behind the cmd-8 power-off
//     refusal and the self-OTA veto, so the three can never disagree about
//     whether the rocket is flying.
//
//     Held THROUGH a silent FC on purpose (owner decision, 2026-09-24). The
//     README's original contract dropped consent on FC heartbeat loss, which
//     would turn an FC->OC link dropout, or an FC reboot near apogee, into a
//     lost deployment: the FC's fire state machine never retries, and a channel
//     whose 200 ms passed with U9 open is marked Done. The FC does not poll the
//     OC at all while INFLIGHT, so it cannot receive a fire test then; this
//     hold is the ONLY way consent is up in flight.
//
//     A simulated flight does not count. The FC dry-fires a sim (ARM and FIRE
//     stay low, sim_flight_policy.h), so consent would buy nothing, and
//     holding it would leave a charge on the bench behind one processor for the
//     whole run. The FC latches its dry-fire decision for the flight (#1104)
//     because the sim's give-up tick drops isSimActive() while the FC is still
//     INFLIGHT. SimFlightLatch mirrors that latch from NSF_SIM_ACTIVE.
//
//     The flag counts only once ten frames in a row carry it (#1774,
//     sim_flag_run.h). A real sim carries it from its Start on the pad, so it
//     is a sim from its first INFLIGHT frame, as before. In a real flight, the
//     flag on one frame can only be a link error the CRC missed. Latching on
//     it would hold consent low until LANDED and lose every later deployment.
//
// Everywhere else, consent is LOW. That covers the pad, where PRELAUNCH can
// last hours with people around the rocket, and everything after LANDED.
// There, neither the FC's boot-time GPIO44 pull-up nor a stuck arm line can
// close U9 on its own.
//
// Reboots. Nothing fires through a boot, and that is deliberate (owner,
// 2026-09-25):
//
//   - An OC reset drops consent. GPIO11 floats from reset (Q14's built-in 47 k
//     holds it off), setup_oc drives it low, and the Flight reason returns only
//     once the first NonSensorData frame after the reboot has been processed, a
//     second or more into the new session. A pulse the FC fires inside that
//     window does not reach the squib. Carrying consent across the reset (RTC
//     memory, the flight token) was considered and declined; do not add it
//     (design review finding 53).
//
//   - An FC reset in flight keeps consent (the silent-FC hold above), and that
//     cannot fire through the FC's boot either. The four FIRE pads
//     (GPIO33/34/35/38) carry no pull at or after reset (ESP32-S3 datasheet
//     Table 2-1: IE only), so each Q3-Q6 driver's built-in 47 k holds its
//     channel off until initPyroPins() drives the pad low. GPIO44's reset
//     pull-up can close U9 for that stretch, but with no channel switched on,
//     no squib current flows.
//
// Fault current (#1553). While consent is up the OC also watches the pack
// current, and a shorted e-match mid-pulse drops consent for a hold-off, then
// gives it back so a later channel can still fire. That veto sits on top of
// this rule and never raises the pin; pyro_fault_trip_policy.h has it.
//
// Pack overvoltage. On the Beetle a pack measured over 9 V vetoes consent for a
// fire test (withPackVeto()), and never for a flight: a launched rocket fires on
// whatever pack it has. pack_overvoltage_policy.h has the verdict.
//
// Pure so the decision table is host-testable (the inflight_refusal_policy.h
// pattern). main.cpp owns the pin: serviceArmConsent() evaluates this every
// loop_oc pass, and once more the moment a fire test is staged.

namespace ArmConsentPolicy {

// How long one staging of a PYRO_FIRE_TEST keeps consent up (see above).
inline constexpr uint32_t kFireTestHoldMs = 2000;

// Why consent is up. None = OC_ARM_EN low.
enum class Reason : uint8_t
{
    None     = 0,
    FireTest = 1,
    Flight   = 2,
};

// ---- FireTest window -------------------------------------------------------

struct FireTestWindow
{
    bool     open     = false;
    uint32_t until_ms = 0;   // millis() deadline, meaningful only while open
};

// A PYRO_FIRE_TEST was staged for the FC at now_ms: open the window, or push
// its deadline out if it is already open.
inline void onFireTestStaged(FireTestWindow& w, uint32_t now_ms)
{
    w.open     = true;
    w.until_ms = now_ms + kFireTestHoldMs;
}

// Is the window still open at now_ms? Closes it once the deadline has passed.
// Closing is what makes the check wrap-safe: a deadline compared by signed
// difference reads as "open" again 2^31 ms (~24.8 days) after it expired if
// nothing ever clears the flag, and an OC can sit powered on a bench that long.
inline bool fireTestWindowOpen(FireTestWindow& w, uint32_t now_ms)
{
    if (w.open && (int32_t)(now_ms - w.until_ms) >= 0) w.open = false;
    return w.open;
}

// ---- Simulated-flight latch --------------------------------------------------

struct SimFlightLatch
{
    bool           prev_inflight = false;
    bool           sim           = false;
    SimFlagRun::Run flag;                  // #1774: the flag's run of frames
};

// Feed every NonSensorData frame's state (== INFLIGHT) and NSF_SIM_ACTIVE bit,
// in arrival order, once each. Returns whether the current INFLIGHT phase is a
// simulation, and false whenever the state is not INFLIGHT.
//
// The flag counts as set only once SimFlagRun::kFrames frames in a row have
// carried it, in any state (#1774). A sim's run starts on the pad, so a fresh
// INFLIGHT phase is decided on its first frame. An OC that rebooted mid-flight
// joins there too: a sim's flight is read as a sim once the run is full.
// Within the phase the counted flag can only latch the verdict on, never off.
// An FC from before #1766 clears NSF_SIM_ACTIVE on the sim's give-up tick
// while it still says INFLIGHT, and it is still dry-firing then.
inline bool step(SimFlightLatch& s, bool state_inflight, bool sim_active)
{
    const bool sim_flag = SimFlagRun::step(s.flag, sim_active);
    if (!state_inflight)       s.sim = false;
    else if (!s.prev_inflight) s.sim = sim_flag;
    else if (sim_flag)         s.sim = true;
    s.prev_inflight = state_inflight;
    return s.sim;
}

// ---- The decision ------------------------------------------------------------

// inflight_hold   — InflightRefusalPolicy::refuse(), via inflightHold().
// inflight_is_sim — step() above, for the frame that set the state.
// fire_test_open  — fireTestWindowOpen().
inline Reason decide(bool fire_test_open, bool inflight_hold, bool inflight_is_sim)
{
    if (inflight_hold && !inflight_is_sim) return Reason::Flight;
    if (fire_test_open)                    return Reason::FireTest;
    return Reason::None;
}

// A pack too high for the board (PackOvervoltage::State::refuse) takes a fire
// test's consent away. It never touches a flight's, and never gives any.
inline Reason withPackVeto(Reason due, bool pack_refused)
{
    return (pack_refused && due == Reason::FireTest) ? Reason::None : due;
}

inline bool pinHigh(Reason r)
{
    return r != Reason::None;
}

}  // namespace ArmConsentPolicy
