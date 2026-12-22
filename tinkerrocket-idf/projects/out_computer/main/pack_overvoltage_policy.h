#pragma once

#include <stdint.h>

// A pack too high for the board: report it, and refuse to arm.
//
// Boards with OVERVOLTAGE_REFUSES_ARM (the Tinker-Beetle) take a 2S pack only,
// 8.4 V full and 8.7 V for a high-voltage cell. A 3S pack fits the same
// connector. Past about 12 V a fired channel puts its P-FET's gate and Q13's
// input beyond their 12 V ratings (hardware/tinker-beetle/
// design-review-2026-12-01.md, item 22). Until 2026-12-22 the out computer
// discarded every reading over 9 V as a failed one, so the wrong pack showed as
// no battery at all, and nothing stopped a fire test on it.
//
// What the INA230 sees is the pack itself: its bus input is ahead of the
// eFuse's own overvoltage cutoff (about 10.1-11.0 V), so the reading is there
// even when the board is running from its hold-up cap or USB.
//
// The rules:
//
//   - Three readings in a row over kOverV declare it, as three failed ones
//     declare the battery unknown. Fewer are a glitch: held back as a failed
//     read is, so the last good value stays on the phone and in the log.
//   - It clears after three in a row under kClearV. The gap keeps a pack that
//     sags across the line from arming and refusing by turns.
//   - The verdict is made ON THE GROUND and holds through the flight. Consent
//     to fire in flight is the same pin, and a current monitor that goes wrong
//     in the boost must not cost a deployment. So in a real flight no reading
//     can start a refusal, and none can lift one.
//   - A missing reading decides nothing, either way (the rule of
//     pyro_fault_trip_policy.h: a dead INA230 leaves consent alone). A pack
//     already measured high stays refused while the monitor is silent, because
//     that was a measurement.
//
// The cost, stated: a rocket launched anyway with a refused pack deploys
// nothing. Its battery reads red and the app says "Do not fly" before that.
//
// Pure so the decision table is host-testable (test_pack_overvoltage_policy).
// main.cpp feeds it from commitPowerSample() and applies it in
// serviceArmConsent() and the two fire-test commands.

namespace PackOvervoltage {

inline constexpr float   kOverV    = 9.0f;   // above any 2S pack, 8.7 V high-voltage cells included
inline constexpr float   kClearV   = 8.8f;
inline constexpr uint8_t kReadings = 3;

// The INA230's bus register tops out here (15 bits of 1.25 mV). A larger value
// is a failed read (a bus stuck high returns 0xFFFF, 81.9 V), not a pack.
inline constexpr float   kFullScaleV = 40.96f;

struct State
{
    uint8_t over_run  = 0;       // readings in a row over kOverV
    uint8_t clear_run = 0;       // readings in a row under kClearV
    bool    refuse    = false;   // the verdict: do not arm
};

inline constexpr bool isOver(float volts) { return volts > kOverV; }

// One good reading of the pack (the caller drops failed ones). `in_flight` is
// a real flight in progress, simulations excluded. Returns whether to report
// the reading: false only for one over the line with fewer than kReadings - 1
// before it.
inline bool onReading(State& s, float volts, bool in_flight)
{
    if (isOver(volts))
    {
        s.clear_run = 0;
        if (s.over_run < kReadings) s.over_run++;
    }
    else
    {
        s.over_run = 0;
        if (volts >= kClearV)               s.clear_run = 0;
        else if (s.clear_run < kReadings)   s.clear_run++;
    }

    if (!in_flight)
    {
        if (s.over_run >= kReadings)       s.refuse = true;
        else if (s.clear_run >= kReadings) s.refuse = false;
    }
    return !isOver(volts) || s.over_run >= kReadings;
}

// Is the battery to be shown as bad (red, "Do not fly") at this voltage?
// While arming is refused it is, even with the reading back between the two
// lines, so the screen never says ready while the rocket will not arm.
inline constexpr bool showBad(const State& s, float volts)
{
    return s.refuse || isOver(volts);
}

}   // namespace PackOvervoltage
