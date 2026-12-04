#pragma once

#include <stdint.h>

// The GoPro's shutter presses, closed on the camera rail's current.
//
// A GoPro shutter press is a TOGGLE, and until now the FC had no way to see
// what a press did. The stop was one press, then GOPRO_FINALIZE_MS (15 s), then
// the gate off. Whenever the camera was not in the state the FC assumed, it
// recorded straight into the power cut: a stop press that landed while the
// camera was busy, a start press it missed, or a camera that started recording
// on its own at power-up (the start press then STOPPED it, and the stop press
// started a fresh clip 15 s before the cut). A battery-less HERO10 Bones that
// loses power while recording leaves an MP4 with no index (moov): Rolly Polly
// V's 11-21 clip came back that way and had to be rebuilt by hand.
//
// The OC's camera-rail monitor now reports a GoPro's recording draw
// (OUT_STATUS_CAM_REC_DRAW_BIT; out_computer/main/cam_draw_policy.h: 0.59-1.09 A
// recording, 0.17-0.35 A idle). With it the FC presses only when the camera is
// recording, presses once more if a stop press did not take, and drops the gate
// only after the camera has been off its recording draw for a settle time:
//
//   start  — a camera that reaches recording draw on its own (a Bones set by
//            GoPro Labs to wake and record on power) is never pressed: the
//            press would stop it. An idle one is pressed once it has had
//            decide_ms to start by itself.
//   stop   — at the stop (after the start press's hold-back): recording draw ->
//            press; idle -> no press (a press would START a recording).
//   close  — then, every pass: hold until the draw has been idle for settle_ms,
//            and at least floor_ms (the old fixed finalize) after the last press;
//            still recording repress_ms after a press -> press again, up to
//            max_presses; at cap_ms from the stop -> power off whatever it does.
//
// With no fresh verdict (no monitor on this board, an older OC, polls failing,
// or the FC's OTA wait, which does not poll) every decision is exactly the
// open-loop one this replaces: press if a start press went out, power off
// floor_ms after the last press. A verdict that goes stale mid-close falls back
// to the same rule.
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

// ── Start ── From gate-up, every pass: press, wait, or leave it be?
//
// A HERO10 Bones does not wake on power by default, but GoPro Labs (installed
// on every Bones) can make it wake on power and start recording from a boot
// command (!MWAKE, !MBOOT). Rolly Polly V's camera behaves that way: on 11-21,
// flown as a RunCam with no press the camera could understand, it drew idle
// current from power-up and recording current 3-12 s later. A press during or
// after that start STOPS the recording (HERO10 Bones manual, p.15), and the old
// fixed press at GOPRO_BOOT_MS (7 s) landed right in that window.
//
// So with a verdict, the press waits for the camera to show what it does on its
// own: recording draw at any point -> no press, ever. Still idle at decide_ms
// -> press. Without a verdict the press goes out at boot_ms, as it always has.
enum class StartStep : uint8_t {
    Wait,              // ask again next pass
    Press,             // the start press
    AlreadyRecording,  // the camera started on its own; never press
};

// since_gate_ms — time since the gate went up
// boot_ms       — GOPRO_BOOT_MS, the blind press time
// decide_ms     — GOPRO_AUTO_START_WAIT_MS, the last chance for a camera to
//                 start on its own before the press
inline StartStep startStep(Draw d, uint32_t since_gate_ms, uint32_t boot_ms,
                           uint32_t decide_ms)
{
    if (d == Draw::Recording) return StartStep::AlreadyRecording;
    if (since_gate_ms < boot_ms) return StartStep::Wait;
    if (d == Draw::Unknown) return StartStep::Press;
    return (since_gate_ms >= decide_ms) ? StartStep::Press : StartStep::Wait;
}

// ── Stop ──
struct Timing {
    uint32_t floor_ms;     // last press released -> earliest power-off (GOPRO_FINALIZE_MS)
    uint32_t settle_ms;    // off the recording draw this long before the power-off
    uint32_t repress_ms;   // still recording this long after a press: press again
    uint32_t cap_ms;       // the close began -> power off, whatever the camera does
    uint8_t  max_presses;  // stop presses per stop, the first included
};

// The stop's first decision, once the start press's hold-back has passed.
// assumed_recording — the open-loop belief: a start press went out, or the
// start found the camera recording.
enum class Entry : uint8_t { Press, NoPress };

inline Entry entry(Draw d, bool assumed_recording)
{
    if (d == Draw::Recording) return Entry::Press;
    if (d == Draw::Idle) return Entry::NoPress;
    return assumed_recording ? Entry::Press : Entry::NoPress;
}

// One stop's close, from its entry to the power-off.
struct Close {
    uint32_t start_ms      = 0;  // the entry: the cap counts from here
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
    Closed,     // off its recording draw for settle_ms, and floor_ms since the last press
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
        // Recording with no press yet (it started after the entry looked), or
        // still recording repress_ms after the last one (that press missed).
        if (c.presses < t.max_presses &&
            (c.presses == 0 || since_press >= t.repress_ms))
            return Step::Press;
        return Step::Hold;
    case Draw::Idle:
        if ((uint32_t)(now_ms - c.idle_since_ms) < t.settle_ms) return Step::Hold;
        if (c.presses > 0 && since_press < t.floor_ms) return Step::Hold;
        if (why) *why = Reason::Closed;
        return Step::PowerOff;
    }
    if (why) *why = Reason::Blind;
    return Step::PowerOff;
}

// The longest a stop can keep the gate up once it is due: the start press's
// hold-back before the entry, then the cap (the first press is inside it),
// plus one press begun just before the cap. The OC's power-off and OTA waits,
// and the FC's own OTA restart wait, must cover it (static_assert in main.cpp).
constexpr uint32_t worstCaseMs(uint32_t min_record_ms, uint32_t press_ms,
                               const Timing& t)
{
    return min_record_ms + t.cap_ms + press_ms;
}

}  // namespace GoProClosePolicy
