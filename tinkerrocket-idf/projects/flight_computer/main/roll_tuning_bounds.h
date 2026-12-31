#pragma once
// The bounds the FC takes the app's roll-control and flight stabilization tuning values
// within, in one place: the config frames (ROLL_CTRL_CONFIG, FLIGHT_STABILIZATION_CONFIG)
// and the boot's NVS load both ask these (pure, host-tested in
// tests_cpp/test_roll_tuning_bounds.cpp; both callers' use in
// tests/unit/test_roll_command_wiring.py).
//
// #1727 (the 11-24 review's comment on it). The config frames checked each
// value against these bounds before taking it, and wrote only what passed to
// NVS; the boot loaded the same keys back with no check. Nothing writes a
// value past them today, but an NVS record from older firmware, or a corrupt
// one, went straight into the roll and flight stabilization laws: a NaN angle-loop gain
// (kpang) or accel-to-fin scale (gaf) becomes a NaN fin command. Now a stored
// value outside its bounds is refused at boot too, and the compiled default
// flies, as the flight stabilization tilt limits and the roll speed gate already did.
//
// Every test is written so a NaN fails it (a comparison with a NaN is false).
// The bounds are the frames' own, unchanged: saturation bounds, not stability
// bounds -- anything past them is a typo, not a tune.

namespace roll_tuning {

// Outer angle loop: the rate cap, deg/s, and the P-gain (rate per degree).
inline bool rateCapOk(float dps)       { return dps > 0.0f && dps <= 2000.0f; }
inline bool kpAngleOk(float k)         { return k > 0.0f && k <= 100.0f; }
// Integral-separation threshold, deg/s; 0 turns separation off.
inline bool integralSepOk(float dps)   { return dps >= 0.0f && dps <= 2000.0f; }

// Flight stabilization: the PN navigation gain, the accel budget (m/s^2), the accel-to-fin
// scale (deg per m/s^2), the fin authority (deg), the speed below which it
// holds (m/s), and the station-keep PD gains (/s^2, /s; kd 0 refused on
// purpose: an undamped PD regulator oscillates).
inline bool navGainOk(float g)         { return g > 0.0f && g <= 20.0f; }
inline bool maxAccelOk(float a)        { return a > 0.0f && a <= 200.0f; }
inline bool accelToFinOk(float k)      { return k > 0.0f && k <= 100.0f; }
inline bool maxFinOk(float deg)        { return deg > 0.0f && deg <= 60.0f; }
inline bool minSpeedOk(float mps)      { return mps >= 0.0f && mps <= 200.0f; }
inline bool kpPosOk(float k)           { return k > 0.0f && k <= 10.0f; }
inline bool kdVelOk(float k)           { return k > 0.0f && k <= 10.0f; }
// The additions to the guided fin command (rate_tilt_policy.h,
// tab_pulse_policy.h); 0 turns each off. The speed the accel-to-fin gain
// falls above (m/s), rate damping (fin deg per rad/s at 35 m/s), the boost
// tilt hold (fin deg per rad of lean), and the fin pulse in the coast (deg).
inline bool gainFallSpeedOk(float mps) { return mps == 0.0f || (mps >= 20.0f && mps <= 400.0f); }
inline bool rateDampOk(float k)        { return k >= 0.0f && k <= 200.0f; }
inline bool boostTiltOk(float k)       { return k >= 0.0f && k <= 200.0f; }
inline bool finPulseOk(float deg)      { return deg >= 0.0f && deg <= 15.0f; }

}  // namespace roll_tuning
