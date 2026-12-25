#pragma once
// #1786: the guided branch's step, one clock for the flight stabilization law and the
// roll PID, started over when flight stabilization comes back.
//
// The guided branch of the INFLIGHT servo block took the flight stabilization law's step
// from the time since the last guided pass, and its roll PID took its own
// from the time since its last call. Neither started over when flight stabilization came
// back after a drop-out, such as an unhealthy filter or a stale IMU (or, in a
// sim, servo control turned off and on). So the first guided pass after one
// stepped by the whole outage. The roll PID's I term took Ki * error * outage
// at once, about 3 deg of roll fin for 3 s at 100 deg/s, and kept it; after a
// sim earlier in the power cycle, the flight stabilization law's first step of a flight
// was the whole pad wait.
//
// The rule: the step is the time since the last guided pass only when the
// last pass was guided (main.cpp's flight_stabilization_active, which every pass without
// flight stabilization clears). Otherwise it is the flight loop's period. Pure, so it is
// host-tested (tests_cpp/test_guided_clock_policy.cpp).

#include <cstdint>

namespace GuidedClock {

// The step for this guided pass, in seconds. now_us and prev_us are the
// 32-bit microsecond clock at this pass and at the last guided pass; their
// difference is taken unsigned, so it holds across the clock's wrap.
inline float stepS(bool guided_last_pass, uint32_t now_us, uint32_t prev_us, float nominal_s)
{
    if (!guided_last_pass) return nominal_s;
    return static_cast<float>(static_cast<uint32_t>(now_us - prev_us)) * 1e-6f;
}

}  // namespace GuidedClock
