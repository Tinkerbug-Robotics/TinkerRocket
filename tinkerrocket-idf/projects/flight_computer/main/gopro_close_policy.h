#pragma once

#include <stdint.h>

// The GoPro stop's power-off, closed on the camera rail's current.
//
// A GoPro shutter press is a TOGGLE, and until now the FC had no way to see
// what a press did. The stop was one press, then GOPRO_FINALIZE_MS (15 s), then
// the gate off. Whenever the camera was still recording at that point (a stop
// press that did not take, or a camera that was not in the state the FC
// assumed) it recorded straight into the power cut. A battery-less HERO10
// Bones that loses power while recording leaves an MP4 with no index (moov):
// Rolly Polly V's 11-21 clip came back that way and had to be rebuilt by hand.
//
// The start (one press at GOPRO_BOOT_MS) and the stop press (one press, if
// the start press went out) are unchanged. Only the power-off changes. The
// OC's camera-rail monitor now reports a GoPro's recording draw
// (OUT_STATUS_CAM_REC_DRAW_BIT; out_computer/main/cam_draw_policy.h: 0.59-1.09 A
// recording, 0.17-0.35 A idle), and after the stop press, every pass:
//
//   - hold the gate until the draw has been idle for settle_ms (10 s, owner
//     12-04), then power off;
//   - still recording repress_ms after a press: press again, up to max_presses;
//     recording with no press at all (the start press never went out): press;
//   - at cap_ms from the stop: power off, whatever the camera does.
//
// With no fresh verdict (no monitor on this board, an older OC, polls failing,
// or the FC's OTA wait, which does not poll) the stop is exactly the open-loop
// one this replaces: power off floor_ms after the last press. A verdict that
// goes stale mid-close falls back to the same rule.
//
// Pure so the decisions and the timing are host-testable, in the house style of
// runcam_probe_policy.h.

namespace GoProClosePolicy {

// What the OC's rail monitor says about the camera.
enum class Draw : uint8_t {
    Unknown,    // no fresh verdict, or the OC cannot read the rail
    Idle,       // powered, below a GoPro's recording draw (or dark)
    Recording,  // a GoPro's recording draw for the last half second
};

// fresh     — RunCamProbePolicy::camVerdictFresh() of the OC's last verdict
// monitored — OUT_STATUS_CAM_MONITORED_BIT
// rec_draw  — OUT_STATUS_CAM_REC_DRAW_BIT
inline Draw drawOf(bool fresh, bool monitored, bool rec_draw)
{
    if (!fresh || !monitored) return Draw::Unknown;
    return rec_draw ? Draw::Recording : Draw::Idle;
}

// ── Stop ──
struct Timing {
    uint32_t floor_ms;     // no verdict: last press released -> power-off (GOPRO_FINALIZE_MS)
    uint32_t settle_ms;    // verdict: off the recording draw this long -> power-off
    uint32_t repress_ms;   // still recording this long after a press: press again
    uint32_t cap_ms;       // the close began -> power off, whatever the camera does
    uint8_t  max_presses;  // stop presses per stop, the first included
};

// One stop's close, from the stop (after the start press's hold-back) to the power-off.
struct Close {
    uint32_t start_ms      = 0;  // the stop: the cap counts from here
    uint32_t last_press_ms = 0;  // the last stop press's release
    uint8_t  presses       = 0;  // stop presses released so far
    bool     idle          = false;  // Draw::Idle on every pass since idle_since_ms
    uint32_t idle_since_ms = 0;
};

inline void begin(Close& c, uint32_t now_ms)
{
    c = Close{};
    c.start_ms = now_ms;
    c.last_press_ms = now_ms;
}

// A stop press was released at release_ms. What the rail showed before the
// press says nothing about the camera after it, so the idle run starts over.
inline void notePress(Close& c, uint32_t release_ms)
{
    if (c.presses < 0xFF) ++c.presses;
    c.last_press_ms = release_ms;
    c.idle = false;
}

enum class Step : uint8_t {
    Hold,      // keep the gate up, ask again next pass
    Press,     // press the shutter (a stop press the camera did not take)
    PowerOff,  // park the shutter and drop the gate
};

// Why a PowerOff came, for the log.
enum class Reason : uint8_t {
    None,
    Closed,     // off its recording draw for settle_ms
    Blind,      // no verdict: floor_ms since the last press (or no press at all)
    Cap,        // cap_ms from the stop: the camera may still be recording
};

// One pass of the close. Updates the idle run in c, so call it once per pass.
inline Step step(Close& c, Draw d, uint32_t now_ms, const Timing& t,
                 Reason* why = nullptr)
{
    if (why) *why = Reason::None;
    if (d == Draw::Idle)
    {
        if (!c.idle)
        {
            c.idle = true;
            c.idle_since_ms = now_ms;
        }
    }
    else
    {
        c.idle = false;
    }

    if ((uint32_t)(now_ms - c.start_ms) >= t.cap_ms)
    {
        if (why) *why = Reason::Cap;
        return Step::PowerOff;
    }
    const uint32_t since_press = now_ms - c.last_press_ms;
    switch (d)
    {
    case Draw::Unknown:
        // Blind: the fixed finalize after the last press, as before this
        // policy; with no press there is nothing to wait for.
        if (c.presses > 0 && since_press < t.floor_ms) return Step::Hold;
        if (why) *why = Reason::Blind;
        return Step::PowerOff;
    case Draw::Recording:
        // Recording with no press yet (no start press went out, so the stop
        // did not press), or
        // still recording repress_ms after the last one (that press missed).
        if (c.presses < t.max_presses &&
            (c.presses == 0 || since_press >= t.repress_ms))
            return Step::Press;
        return Step::Hold;
    case Draw::Idle:
        // The rail is the camera's own word that it has stopped: settle_ms
        // after it leaves its recording draw, whenever the last press was.
        if ((uint32_t)(now_ms - c.idle_since_ms) < t.settle_ms) return Step::Hold;
        if (why) *why = Reason::Closed;
        return Step::PowerOff;
    }
    if (why) *why = Reason::Blind;
    return Step::PowerOff;
}

// The longest a stop can keep the gate up once it is due: the start press's
// hold-back before the stop, then the cap (the first press is inside it),
// plus one press begun just before the cap. The OC's power-off and OTA waits,
// and the FC's own OTA restart wait, must cover it (static_assert in main.cpp).
constexpr uint32_t worstCaseMs(uint32_t min_record_ms, uint32_t press_ms,
                               const Timing& t)
{
    return min_record_ms + t.cap_ms + press_ms;
}

}  // namespace GoProClosePolicy
