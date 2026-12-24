#pragma once

#include <stdint.h>

// #1784: after a frame change on the pad, the navigation filter starts again
// at once from the held fix, not on the next slow one.
//
// When the board-to-rocket frame changes on the pad (AUTO's re-snap from a
// still window, or an orientation set from the app), the FC clears
// ekf_initialized so that the filter starts again in the new frame. It started
// only on the next fix that passed gate 3, which includes a receiver speed
// under 2 m/s. The estimator runs in PRELAUNCH too, so a re-snap can come with
// the rocket armed, the last still window just before ignition:
//   - if launch detection came before that fix, or the fix already reported
//     the boost's speed, the rocket flew with no navigation filter: no raw
//     filter feed, no barometer fusion, no transonic lockout, flight stabilization off;
//   - on the raw-filter images, a start on the pad reached the raw filter only
//     through its next seed, sent at most once a second (main.cpp
//     raw_shadow_seed_ms), and only a seed flagged on the pad restarts it. A
//     launch before that seed flew the raw filter in the old frame.
//
// Now the frame change marks a restart (frameChanged), and the filter starts
// from the held fix (the last the feed accepted) as soon as all hold:
//   - that fix passed gate 3 when it was accepted, and is at most kMaxFixAgeMs
//     old: the receiver's position and velocity do not depend on the frame;
//   - the start's gyro-bias ring has refilled in the new frame. The estimator
//     decides before this pass's IMU sample is built, so the sample of the
//     change's own pass is the old frame's (sampleTaken skips it; on the app's
//     path, which comes later in the pass, the skip costs one good sample),
//     and the ring fills only while the filter is unstarted, or while a
//     degraded start stands on the pad;
//   - the rocket is at rest on the pad (nav_start::RestWatch: a second of rest,
//     vetoed by any sample more than 2.5 m/s^2 off 1 g, so a lit motor's
//     thrust past a quarter g), so the start's attitude, from this pass's
//     gravity, is a still one;
//   - within kWindowMs of the change. Past it, or if any of these never holds,
//     the next slow fix starts the filter, as before.
// While the ring refills, no start of any kind runs (holdsStart): a fix that
// passes gate 3 on the change's own pass, or a degraded start due then, would
// otherwise start the filter from the old frame's gravity and gyro ring, its
// tilt wrong by the whole frame change and declared known to a degree. The
// held-fix start then takes that fix ~17 ms later. A change that comes while a
// restart is still pending marks it again (marks), so the refill starts over.
// Every start of the filter also sends the raw filter its seed on the next
// tick, not up to a second later (main.cpp: raw_shadow_seed_ms = 0 at
// ekf.init, #1626 N3), so the new generation reaches it while on the pad.
//
// Pure so tests_cpp/test_frame_restart_policy.cpp can run it.
namespace FrameRestart {

inline constexpr uint32_t kMaxFixAgeMs = 500;   // the held fix: 5-10 fixes back at 10-20 Hz
inline constexpr uint32_t kWindowMs = 2000;     // the immediate start's chance; then the next slow fix

struct State
{
    bool     pending = false;   // a frame change cleared a running filter
    bool     skip = false;      // the next ring sample is the change's own pass's (old frame)
    uint32_t since_ms = 0;
    uint16_t samples = 0;       // ring samples taken in the new frame since
};

// Whether a frame change marks a restart: it clears a running filter, or it
// comes while a restart is still pending.
inline bool marks(const State& s, bool filter_running) { return filter_running || s.pending; }

// A frame change cleared a running filter (or came while one was pending).
inline void frameChanged(State& s, uint32_t now_ms)
{
    s.pending = true;
    s.skip = true;
    s.since_ms = now_ms;
    s.samples = 0;
}

// The start's gyro-bias ring took this pass's sample.
inline void sampleTaken(State& s)
{
    if (!s.pending) return;
    if (s.skip)
    {
        s.skip = false;
        return;
    }
    if (s.samples < 0xFFFF) s.samples++;
}

// Whether every start of the filter waits: a frame change pending, the ring
// not yet refilled in the new frame.
inline bool holdsStart(const State& s, uint16_t ring_size) { return s.pending && s.samples < ring_size; }

// Whether to start the filter now from the held fix.
inline bool startNow(const State& s, uint32_t now_ms, bool held_fix_gate3, uint32_t held_fix_ms, bool at_rest,
                     bool on_pad, uint16_t ring_size)
{
    return s.pending && on_pad && at_rest && held_fix_gate3 &&
           (uint32_t)(now_ms - held_fix_ms) <= kMaxFixAgeMs && s.samples >= ring_size &&
           (uint32_t)(now_ms - s.since_ms) <= kWindowMs;
}

// The filter started, from the held fix or the next slow one, or a sim's reset.
inline void started(State& s) { s = State{}; }

}  // namespace FrameRestart
