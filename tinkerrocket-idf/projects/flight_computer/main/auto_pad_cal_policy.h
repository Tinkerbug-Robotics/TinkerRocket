#pragma once

#include <cmath>
#include <cstdint>

// The pad calibration, run by the flight computer itself.
//
// The gyro/accel window (TR_Sensor_Collector startCalibration: the gyro's
// zero-rate offset, and the high-g accelerometer's bias against the low-g)
// ran only when the operator tapped "Gyro Calibration" in the app.  A rocket
// racked without that tap flew the offsets of its last calibration, whatever
// the temperature and however long ago.
//
// Now, in PRELAUNCH, the flight computer opens the same window by itself once
// the rocket has stood still and near vertical:
//   - still: the pad orientation estimator's windows (TR_Orientation
//     OrientationEstimator: 2 s of 250 ms blocks at rest) keep arriving, each
//     within kWindowGapMs of the last, so no block between them failed;
//   - near vertical: each window's pad "up" is within kMaxTiltDeg of rocket
//     +X, the steepest rail these rockets fly (orient_auto_policy.h kSnapDeg);
//   - not being moved: each window's "up" is within kHoldDeg of the run's
//     first.  The estimator's own limit is 5 deg inside one window, and it
//     lets a mean rate of 5 dps through as a bias: a rocket turned slowly on
//     its stand passes every block.
// kStillWindows of those in a row open the window.
//
// The window has no rest test of its own beyond the size of mean gravity (an
// operator held the rocket still).  So while a window this policy opened is
// running, the same run has to keep going: a late window, a tilted one, one
// off the run's direction, a frame change, or leaving PRELAUNCH cancels it
// (holds), and the previous calibration stays.  A launch cancels it as it
// cancels the app's (sensor_cal::refusal).
//
// One calibration a boot: a window that commits, this policy's or the app's,
// ends it.  A window cancelled or rejected is tried again after kRetryMs,
// from a new run, up to kMaxAttempts.
//
// Pure so tests_cpp/test_auto_pad_cal_policy.cpp can run it.
namespace AutoPadCal {

inline constexpr float    kMaxTiltDeg   = 20.0f;   // pad "up" from rocket +X
inline constexpr float    kHoldDeg      = 2.0f;    // a window's "up" from the run's first
inline constexpr uint8_t  kStillWindows = 3;       // ~6 s at rest before the window opens
inline constexpr uint32_t kWindowGapMs  = 2600;    // a 2 s window, one block and the loop's slack
inline constexpr uint32_t kRetryMs      = 30000;   // after a window that did not commit
inline constexpr uint8_t  kMaxAttempts  = 5;       // windows opened in a boot

struct State
{
    uint8_t  windows = 0;          // still, near-vertical windows in the current run
    uint32_t last_window_ms = 0;   // when the run's last one came
    float    up0[3] = {1.0f, 0.0f, 0.0f};   // the run's first "up", rocket frame
    bool     running = false;      // a window this policy opened is open
    bool     moved = false;        // the run broke while it was
    bool     done = false;         // a calibration committed this boot
    uint8_t  attempts = 0;         // windows this policy opened
    bool     ended = false;        // one of them ended without committing
    uint32_t ended_ms = 0;
};

// The angle between two unit vectors, deg.
inline float angleDeg(const float a[3], const float b[3])
{
    float c = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    if (!(c <= 1.0f)) c = 1.0f;   // negated: a NaN reads as no angle, and the tilt test below refuses it
    if (c < -1.0f) c = -1.0f;
    return std::acos(c) * (180.0f / 3.14159265f);
}

// The run is over: the rocket left PRELAUNCH, the frame changed, a ground
// test started.  A window open on it is cancelled at the next holds().
inline void breakRun(State& s)
{
    s.windows = 0;
    if (s.running) s.moved = true;
}

// One still window of the orientation estimator, in PRELAUNCH, its pad "up"
// in the rocket frame in use (a unit vector).
inline void onWindow(State& s, uint32_t now_ms, const float up_rocket[3])
{
    const float nose[3] = {1.0f, 0.0f, 0.0f};
    const bool finite = std::isfinite(up_rocket[0]) && std::isfinite(up_rocket[1]) && std::isfinite(up_rocket[2]);
    if (!finite || !(angleDeg(up_rocket, nose) <= kMaxTiltDeg))
    {
        breakRun(s);
        return;
    }
    const bool follows = s.windows > 0
        && (uint32_t)(now_ms - s.last_window_ms) <= kWindowGapMs
        && angleDeg(up_rocket, s.up0) <= kHoldDeg;
    if (follows)
    {
        if (s.windows < 0xFF) s.windows++;
    }
    else
    {
        // a new run from this window; one open on the old run is cancelled
        if (s.running) s.moved = true;
        s.windows = 1;
        for (int i = 0; i < 3; ++i) s.up0[i] = up_rocket[i];
    }
    s.last_window_ms = now_ms;
}

// Whether to open the window now.  eligible: PRELAUNCH, the receiver's own
// samples (no sim, no replay), no ground test.  cal_open: a window is open
// already (the app's).
inline bool due(const State& s, uint32_t now_ms, bool eligible, bool cal_open)
{
    return eligible && !cal_open && !s.running && !s.done
        && s.attempts < kMaxAttempts
        && s.windows >= kStillWindows
        && (uint32_t)(now_ms - s.last_window_ms) <= kWindowGapMs
        && (!s.ended || (uint32_t)(now_ms - s.ended_ms) >= kRetryMs);
}

// It was opened (or the collector refused it: an attempt either way).
inline void opened(State& s, bool started, uint32_t now_ms)
{
    if (s.attempts < 0xFF) s.attempts++;
    s.running = started;
    s.moved = false;
    if (!started)
    {
        s.ended = true;
        s.ended_ms = now_ms;
        s.windows = 0;
    }
}

// While a window this policy opened is open: whether it may go on.
inline bool holds(const State& s, uint32_t now_ms, bool eligible)
{
    return !s.running
        || (eligible && !s.moved && s.windows > 0
            && (uint32_t)(now_ms - s.last_window_ms) <= kWindowGapMs);
}

// A window closed: committed (this policy's or the app's), or not.  One that
// did not commit and was the app's changes nothing here.
inline void closed(State& s, uint32_t now_ms, bool committed)
{
    if (committed) s.done = true;
    if (!s.running) return;
    s.running = false;
    s.moved = false;
    if (!committed)
    {
        s.ended = true;
        s.ended_ms = now_ms;
        s.windows = 0;   // the next attempt needs a run of its own
    }
}

}  // namespace AutoPadCal
