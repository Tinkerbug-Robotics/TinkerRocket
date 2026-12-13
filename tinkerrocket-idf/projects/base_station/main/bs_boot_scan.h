#pragma once

// Base-station boot scan, and the channel list each rocket gets on the ground.
//
// A base station that hops builds its channel list from a noise scan: every
// channel whose peak RSSI over five passes sits more than
// LORA_NOISE_THRESHOLD_DB above the median is left out (loraSelectChannelSet).
// Until 2026-12-11 only the app's Frequency Scan ran that scan, so a base
// station that was never asked held no list, and on the hop bench of
// 2026-12-11 it could not correct a rocket that held a stale one (the V9 hopped
// 67 of 69 channels, and the base station had none to send).
//
// The boot scan runs the same five-pass scan once per power-on, over the
// region's hop band, before any rocket is heard. The rules (each one pinned by
// test_bs_boot_scan):
//   * never after an unexpected restart (a panic, a watchdog, a brownout): the
//     base station may have restarted in the middle of a flight, and a
//     rocket in flight must not lose 8 s of telemetry to a scan;
//   * only after a power-on: an update, a software, USB or reset-pin restart
//     keeps the saved list. A rocket heard after a restart is not a test at
//     boot (a hopping rocket is heard 40-60 s later: hop bench 2026-12-11,
//     09:08), and a base station restarted under hopping rockets parks on the
//     hop order's first channel for its first 10 s, which catches about one
//     rocket in four there; the 8 s scan would take most of that time;
//   * never once a rocket is heard, or while the frequency is locked for a
//     flight: the scan makes the base station deaf for its whole length;
//   * never after a requested scan has already finished in this power-on;
//   * it waits for a region that hops and the hopping link mode (a fixed
//     link has no list), and for the radio: a requested scan, a LoRa
//     reconfigure, a region sweep or queued uplinks;
//   * it covers the region's hop bands from the lowest edge to the highest
//     (a region with two bands is scanned across the gap; the list only reads
//     the channels inside the bands).
//
// The list then reaches each rocket on the ground: the first frame heard from
// a rocket on the session channel (INITIALIZATION, READY or MAG_CALIBRATION,
// not hopping) after the base station's list changed sends that rocket the
// list (LORA_CMD_CHANNEL_SET, targeted). Before this, a rocket switched on
// after the base station's scan kept its own list until its first hop frames
// showed the drift, and the re-push then had to land on a hop channel.
//
// Pure: no IDF, no radio. main.cpp gathers the inputs and acts.

#include <stdint.h>

namespace bs_boot_scan {

// The scan the app's Frequency Scan view sends (BLE cmd 60): 500 kHz steps,
// 30 ms dwell. main.cpp runs LORA_NOISE_SCAN_PASSES (5) of them.
static constexpr uint16_t kStepKHz = 500;
static constexpr uint16_t kDwellMs = 30;
// Time per step beyond the dwell: the 2026-12-11 bench scan took 8374 ms for
// 5 passes x 53 steps x 30 ms (06:20:00.456 to 06:20:08.830 in the base
// station log), 1.6 ms a step over the dwell. 2 ms keeps the countdown from
// reaching zero before the scan ends.
static constexpr uint16_t kStepOverheadMs = 2;

enum class Verdict : uint8_t { Run, Wait, Skip };

struct Inputs {
    bool unexpected_reset = false;   // panic, watchdog, brownout, power glitch
    bool power_on         = true;    // esp_reset_reason() == ESP_RST_POWERON
    bool rocket_heard     = false;   // any frame accepted since boot
    bool flight_locked    = false;   // freqLockedForFlight()
    bool scan_finished    = false;   // a requested scan already finished this power-on
    bool region_hops      = false;   // a region in force with hop bands, and the hop link mode
    bool radio_busy       = false;   // a scan, a reconfigure, a region sweep, queued uplinks
};

struct Decision {
    Verdict     verdict;
    const char* why;     // for the console line; never null
};

// Skip is final (the caller stops asking); Wait asks again on a later pass.
inline Decision decide(const Inputs& in)
{
    if (in.unexpected_reset)
        return {Verdict::Skip, "the base station restarted unexpectedly, and a rocket may be in flight"};
    if (!in.power_on)
        return {Verdict::Skip, "not a power-on (an update, software, USB or reset-pin restart keeps the saved list)"};
    if (in.rocket_heard)
        return {Verdict::Skip, "a rocket is already heard"};
    if (in.flight_locked)
        return {Verdict::Skip, "the frequency is locked for a flight"};
    if (in.scan_finished)
        return {Verdict::Skip, "a requested scan already set the channel list"};
    if (!in.region_hops)
        return {Verdict::Wait, "no region that hops yet, or the link is on one channel"};
    if (in.radio_busy)
        return {Verdict::Wait, "the radio is busy"};
    return {Verdict::Run, "no rocket heard yet"};
}

struct Band {
    float lo_mhz = 0.0f;
    float hi_mhz = 0.0f;
};

// The span to scan: the lowest band edge to the highest. False when the
// region has no hop band (n == 0) or the edges make no span.
inline bool scanSpan(uint8_t n_bands, const float* lo_mhz, const float* hi_mhz, Band* out)
{
    if (n_bands == 0 || out == nullptr) return false;
    float lo = lo_mhz[0], hi = hi_mhz[0];
    for (uint8_t i = 1; i < n_bands && i < 2; i++)
    {
        if (lo_mhz[i] < lo) lo = lo_mhz[i];
        if (hi_mhz[i] > hi) hi = hi_mhz[i];
    }
    if (!(hi > lo)) return false;
    out->lo_mhz = lo;
    out->hi_mhz = hi;
    return true;
}

// Steps in one pass, as TR_LoRa_Comms::startScan counts them: the span over
// the step, truncated, plus one, at most kMaxSteps (its SCAN_MAX_SAMPLES).
static constexpr uint32_t kMaxSteps = 128;
inline uint32_t stepsPerPass(float lo_mhz, float hi_mhz, uint16_t step_khz)
{
    if (step_khz == 0 || !(hi_mhz > lo_mhz)) return 0;
    const uint32_t n = (uint32_t)(((hi_mhz - lo_mhz) * 1000.0f) / (float)step_khz) + 1u;
    return n > kMaxSteps ? kMaxSteps : n;
}

// How long a whole scan takes, by the 2026-12-11 bench timing.
inline uint32_t expectedMs(float lo_mhz, float hi_mhz, uint16_t step_khz,
                           uint16_t dwell_ms, uint8_t passes)
{
    return (uint32_t)passes * stepsPerPass(lo_mhz, hi_mhz, step_khz)
           * (uint32_t)(dwell_ms + kStepOverheadMs);
}

// Whole seconds left, rounded up, and never below 1 while the scan runs: the
// apps show the countdown until the key disappears with the scan's end.
inline uint16_t secondsLeft(uint32_t started_ms, uint32_t now_ms, uint32_t expected_ms)
{
    const uint32_t elapsed = now_ms - started_ms;
    if (elapsed >= expected_ms) return 1;
    const uint32_t left_s = (expected_ms - elapsed + 999u) / 1000u;
    if (left_s == 0) return 1;
    if (left_s > 0xFFFFu) return 0xFFFFu;
    return (uint16_t)left_s;
}

// Rocket states on the ground, on the session channel: the list may go to
// these. (RocketState: INITIALIZATION 0, READY 1, MAG_CALIBRATION 5.)
inline bool groundListState(uint8_t rocket_state)
{
    return rocket_state == 0 || rocket_state == 1 || rocket_state == 5;
}

struct ListPushInputs {
    bool     base_hops        = false;   // the hop link mode in force
    bool     base_has_list    = false;   // a list for the bandwidth in use
    uint32_t list_gen         = 0;       // bumps each time the base station's list changes
    uint32_t rocket_sent_gen  = 0;       // the list_gen this rocket was last sent (0 = none)
    uint8_t  rocket_state     = 0;
    bool     frame_hopping    = false;   // the frame named a next hop channel (not NO_HOP)
    bool     flight_locked    = false;
    bool     radio_busy       = false;   // queued uplinks, a reconfigure, a scan, recovery
};

// Send this rocket the base station's list now?
//
// Not held while the base station follows another, hopping rocket (#2003).
// The push names this rocket, and a command for a rocket on the session
// channel goes out there (hopUplinkPlan), in a gap between the hopping
// rockets' frames (the uplink gap gate), as its heartbeats already do. Held,
// a rocket that powered on with an older list started hopping on it, and
// after any lost frame the base station looked for it on channels from its
// own list until the drift re-push landed, 10 s or more later.
inline bool listPushDue(const ListPushInputs& in)
{
    if (!in.base_hops || !in.base_has_list) return false;
    if (in.list_gen == 0 || in.rocket_sent_gen == in.list_gen) return false;
    if (!groundListState(in.rocket_state) || in.frame_hopping) return false;
    if (in.flight_locked || in.radio_busy) return false;
    return true;
}

}  // namespace bs_boot_scan
