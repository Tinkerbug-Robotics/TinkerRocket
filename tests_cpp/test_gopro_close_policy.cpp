// 2026-12-04: the GoPro stop's power-off closed on the camera rail's current
// (flight_computer/main/gopro_close_policy.h). Rolly Polly V's 11-21 clip came
// back with no index: the camera lost power while it was still recording.
// The start (one press at GOPRO_BOOT_MS) and the stop press are unchanged.
//
// Three layers:
//   1. each decision on its own (drawOf, step);
//   2. properties over random verdict traces: a power-off only after a full
//      idle settle (or the blind wait), the cap always holds, presses bounded;
//   3. an end-to-end model — a toggle camera, the OC's 10 Hz RailVerdict
//      (out_computer/main/cam_draw_policy.h), the FC's 250 ms status poll and
//      the FC's start/stop sequence as main.cpp drives it — for the cameras
//      that matter: a Bones dark or awake on power (pressed at 7 s), one that
//      starts recording by itself, a missed stop press, a camera that never
//      stops, and a board with no monitor.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <random>

#include "config.h"               // flight_computer/main/config.h, TR_BOARD_V10
#include "RocketComputerTypes.h"  // CAMERA_CLOSE_WAIT_MS, OUT_STATUS_CAM_*
#include "runcam_probe_policy.h"  // camVerdictFresh
#include "gopro_close_policy.h"
#include "cam_draw_policy.h"      // out_computer/main: the OC's verdict

using namespace GoProClosePolicy;

namespace {

constexpr Timing kT = {
    config::GOPRO_FINALIZE_MS, config::GOPRO_CLOSE_SETTLE_MS, config::GOPRO_REPRESS_MS,
    config::GOPRO_CLOSE_CAP_MS, config::GOPRO_MAX_STOP_PRESSES,
};

}  // namespace

// ── 1. Decisions ────────────────────────────────────────────────────────────

TEST(GoProClosePolicy, DrawNeedsAFreshMonitoredVerdict)
{
    EXPECT_EQ(drawOf(false, true, true), Draw::Unknown);
    EXPECT_EQ(drawOf(true, false, true), Draw::Unknown);
    EXPECT_EQ(drawOf(true, true, false), Draw::Idle);
    EXPECT_EQ(drawOf(true, true, true), Draw::Recording);
}

TEST(GoProClosePolicy, ATakenPressPowersOffTheSettleAfterTheRecordingDrawEnds)
{
    Close c;
    begin(c, 1000);
    notePress(c, 1200);
    // Still at recording draw to 2.5 s, idle from 2.6 s: the power-off is
    // settle_ms after 2.6 s, not tied to the press.
    Reason why;
    for (uint32_t t = 1300; t <= 2500; t += 100)
        ASSERT_EQ(step(c, Draw::Recording, t, kT, &why), Step::Hold) << t;
    for (uint32_t t = 2600; t < 2600 + kT.settle_ms; t += 100)
        ASSERT_EQ(step(c, Draw::Idle, t, kT, &why), Step::Hold) << t;
    EXPECT_EQ(step(c, Draw::Idle, 2600 + kT.settle_ms, kT, &why), Step::PowerOff);
    EXPECT_EQ(why, Reason::Closed);
}

TEST(GoProClosePolicy, TheSettleIsFifteenSeconds)
{
    // Owner 12-04: power off 15 s after the recording current ends.
    EXPECT_EQ(config::GOPRO_CLOSE_SETTLE_MS, 15000u);
}

TEST(GoProClosePolicy, StillRecordingIsPressedAgainOnce)
{
    Close c;
    begin(c, 0);
    notePress(c, 200);
    for (uint32_t t = 300; t < 200 + kT.repress_ms; t += 100)
        ASSERT_EQ(step(c, Draw::Recording, t, kT), Step::Hold) << t;
    EXPECT_EQ(step(c, Draw::Recording, 200 + kT.repress_ms, kT), Step::Press);
    notePress(c, 200 + kT.repress_ms + 200);
    // The second press is the last: held, then the cap.
    Reason why;
    for (uint32_t t = 200 + kT.repress_ms + 300; t < kT.cap_ms; t += 100)
        ASSERT_EQ(step(c, Draw::Recording, t, kT, &why), Step::Hold) << t;
    EXPECT_EQ(step(c, Draw::Recording, kT.cap_ms, kT, &why), Step::PowerOff);
    EXPECT_EQ(why, Reason::Cap);
}

TEST(GoProClosePolicy, SettleRestartsOnEveryRecordingPass)
{
    // Both presses spent, so a recording pass can only hold.
    Close c;
    begin(c, 0);
    notePress(c, 200);
    notePress(c, 10400);
    // Idle from 12 s, a recording blip at 13 s, idle again: the settle counts
    // from the blip's end, not from 12 s.
    EXPECT_EQ(step(c, Draw::Idle, 12000, kT), Step::Hold);
    EXPECT_EQ(step(c, Draw::Recording, 13000, kT), Step::Hold);
    EXPECT_EQ(step(c, Draw::Idle, 13100, kT), Step::Hold);
    EXPECT_EQ(step(c, Draw::Idle, 12000 + kT.settle_ms, kT), Step::Hold);
    EXPECT_EQ(step(c, Draw::Idle, 13100 + kT.settle_ms - 1, kT), Step::Hold);
    EXPECT_EQ(step(c, Draw::Idle, 13100 + kT.settle_ms, kT), Step::PowerOff);
}

TEST(GoProClosePolicy, NoPressEntryWaitsTheSettleOnly)
{
    Close c;
    begin(c, 5000);
    Reason why;
    EXPECT_EQ(step(c, Draw::Idle, 5000, kT, &why), Step::Hold);
    EXPECT_EQ(step(c, Draw::Idle, 5000 + kT.settle_ms - 1, kT, &why), Step::Hold);
    EXPECT_EQ(step(c, Draw::Idle, 5000 + kT.settle_ms, kT, &why), Step::PowerOff);
    EXPECT_EQ(why, Reason::Closed);
}

TEST(GoProClosePolicy, RecordingAfterANoPressEntryIsPressedAtOnce)
{
    Close c;
    begin(c, 0);
    EXPECT_EQ(step(c, Draw::Idle, 100, kT), Step::Hold);
    EXPECT_EQ(step(c, Draw::Recording, 200, kT), Step::Press);
}

TEST(GoProClosePolicy, NoVerdictIsTheOpenLoopStop)
{
    // A press: the fixed finalize after it.
    Close c;
    begin(c, 0);
    notePress(c, 200);
    Reason why;
    EXPECT_EQ(step(c, Draw::Unknown, 200 + kT.floor_ms - 1, kT, &why), Step::Hold);
    EXPECT_EQ(step(c, Draw::Unknown, 200 + kT.floor_ms, kT, &why), Step::PowerOff);
    EXPECT_EQ(why, Reason::Blind);
    // No press (the start never pressed): nothing to wait for.
    Close n;
    begin(n, 0);
    EXPECT_EQ(step(n, Draw::Unknown, 0, kT, &why), Step::PowerOff);
    EXPECT_EQ(why, Reason::Blind);
}

TEST(GoProClosePolicy, AVerdictLostMidCloseFallsBackToTheFloor)
{
    Close c;
    begin(c, 0);
    notePress(c, 200);
    EXPECT_EQ(step(c, Draw::Recording, 5000, kT), Step::Hold);
    EXPECT_EQ(step(c, Draw::Unknown, 5100, kT), Step::Hold);
    EXPECT_EQ(step(c, Draw::Unknown, 200 + kT.floor_ms, kT), Step::PowerOff);
}

TEST(GoProClosePolicy, TimesWrapWithMillis)
{
    const uint32_t t0 = 0xFFFFF000u;
    Close c;
    begin(c, t0);
    notePress(c, t0 + 200);
    EXPECT_EQ(step(c, Draw::Idle, t0 + 300, kT), Step::Hold);
    EXPECT_EQ(step(c, Draw::Idle, t0 + 300 + kT.settle_ms - 1, kT), Step::Hold);
    EXPECT_EQ(step(c, Draw::Idle, t0 + 300 + kT.settle_ms, kT), Step::PowerOff);
}

TEST(GoProClosePolicy, TheOcHoldCoversTheLongestStop)
{
    // main.cpp static_asserts the same; pinned here against the shipped values.
    EXPECT_EQ(worstCaseMs(config::GOPRO_MIN_RECORD_MS, config::GOPRO_STOP_PULSE_MS, kT),
              config::GOPRO_MIN_RECORD_MS + config::GOPRO_CLOSE_CAP_MS + config::GOPRO_STOP_PULSE_MS);
    EXPECT_LE(worstCaseMs(config::GOPRO_MIN_RECORD_MS, config::GOPRO_STOP_PULSE_MS, kT) + 2200u,
              CAMERA_CLOSE_WAIT_MS);
    // The blind wait is the old fixed finalize. The cap leaves room for a
    // re-press and then either a full blind wait, or 5 s for the camera to
    // stop plus the full settle.
    EXPECT_EQ(kT.floor_ms, config::GOPRO_FINALIZE_MS);
    EXPECT_GE(kT.cap_ms, kT.repress_ms + config::GOPRO_STOP_PULSE_MS + kT.floor_ms);
    EXPECT_GE(kT.cap_ms, kT.repress_ms + config::GOPRO_STOP_PULSE_MS + 5000u + kT.settle_ms);
}

// ── 2. Properties over random verdict traces ────────────────────────────────

TEST(GoProClosePolicy, RandomTraces_PowerOffOnlyAfterTheSettleOrTheBlindWait_CapHolds)
{
    std::mt19937 rng(20261204);
    for (int run = 0; run < 3000; ++run)
    {
        Close c;
        const uint32_t t0 = rng();
        begin(c, t0);
        const bool first_press = (rng() % 4) != 0;
        if (first_press) notePress(c, t0 + 200);
        // Verdicts that stick for a random 0.1-6 s each.
        Draw d = Draw::Idle;
        uint32_t next_change = 0;
        uint32_t presses = c.presses;
        bool off = false;
        bool in_idle = false;       // Idle on every pass since idle_start
        uint32_t idle_start = 0;
        for (uint32_t ms = 300; ms <= kT.cap_ms + 1000 && !off; ms += 100)
        {
            if (ms >= next_change)
            {
                d = (Draw)(rng() % 3);
                next_change = ms + 100 + rng() % 6000;
            }
            const uint32_t now = t0 + ms;
            if (d != Draw::Idle) in_idle = false;
            else if (!in_idle) { in_idle = true; idle_start = now; }
            Reason why;
            const Step s = step(c, d, now, kT, &why);
            if (s == Step::Press)
            {
                ASSERT_EQ(d, Draw::Recording);
                notePress(c, now + 200);
                ++presses;
                ms += 200;
                in_idle = false;
            }
            else if (s == Step::PowerOff)
            {
                off = true;
                ASSERT_LE(ms, kT.cap_ms + 300u);
                if (why == Reason::Closed)
                {
                    // Idle on every pass for the whole settle, since the
                    // last press too.
                    ASSERT_EQ(d, Draw::Idle) << run;
                    ASSERT_TRUE(in_idle) << run;
                    ASSERT_GE(now - idle_start, kT.settle_ms) << run;
                    if (c.presses > 0) ASSERT_GT(idle_start, c.last_press_ms - 1) << run;
                }
                else if (why == Reason::Blind)
                {
                    ASSERT_EQ(d, Draw::Unknown) << run;
                    if (c.presses > 0) ASSERT_GE(now - c.last_press_ms, kT.floor_ms) << run;
                }
                else
                {
                    ASSERT_EQ(why, Reason::Cap) << run;
                }
                // Never at recording draw except at the cap.
                if (d == Draw::Recording) ASSERT_EQ(why, Reason::Cap) << run;
            }
        }
        ASSERT_TRUE(off) << run;
        ASSERT_LE(presses, kT.max_presses) << run;
    }
}

// ── 3. End to end: camera, OC verdict, FC poll, FC sequence ─────────────────

namespace {

// A HERO10 Bones on a switched rail. A shutter press toggles recording once it
// has booted; a stopped clip is closed (indexed) close_ms later; a power cut
// while recording or closing leaves a clip with no index. Draw: dark 0,
// booted 0.22 A, recording 0.95 A (11-21: 0.17-0.25 / 0.67-1.19 A).
struct Camera
{
    bool     wakes_on_power  = false;  // GoPro Labs !MWAKE: boots on power
    uint32_t auto_record_ms  = 0;      // and records by itself at this (0: never)
    uint32_t boot_ms         = 4000;   // presses before this are lost
    int      missed_presses  = 0;      // the next N presses after boot are lost
    uint32_t miss_after_ms   = UINT32_MAX;  // and N presses from this time on
    int      missed_late     = 0;
    bool     never_stops     = false;  // every stop press is lost
    uint32_t close_ms        = 2000;

    bool     powered = false;
    uint32_t power_ms = 0;
    bool     awake = false;
    bool     recording = false;
    bool     closing = false;
    uint32_t close_done_ms = 0;
    bool     auto_done = false;
    uint32_t rec_end_ms = 0;           // a press last ended a recording here
    int clips = 0, closed = 0, cut = 0, presses_seen = 0;

    void power(bool on, uint32_t now)
    {
        if (on == powered) return;
        if (!on)
        {
            if (recording || closing) ++cut;
            recording = closing = awake = false;
        }
        powered = on;
        power_ms = now;
        auto_done = false;
        awake = on && wakes_on_power;
    }
    void press(uint32_t now)
    {
        ++presses_seen;
        if (!powered || now - power_ms < boot_ms) return;
        if (missed_presses > 0) { --missed_presses; return; }
        if (missed_late > 0 && now >= miss_after_ms) { --missed_late; return; }
        if (recording)
        {
            if (never_stops) return;
            recording = false;
            rec_end_ms = now;
            closing = true;
            close_done_ms = now + close_ms;
        }
        else
        {
            awake = true;   // QuikCapture: a press wakes it and records
            recording = true;
            ++clips;
        }
    }
    void tick(uint32_t now)
    {
        if (closing && (int32_t)(now - close_done_ms) >= 0) { closing = false; ++closed; }
        if (powered && awake && auto_record_ms && !auto_done && now - power_ms >= auto_record_ms)
        {
            auto_done = true;
            if (!recording) { recording = true; ++clips; }
        }
    }
    float amps() const
    {
        if (!powered) return 0.0f;
        if (recording) return 0.95f;
        return awake ? 0.22f : 0.01f;
    }
};

// The FC's GoPro sequence as main.cpp drives it (serviceCameraStart's GoPro arm
// and serviceCameraStop's GoPro arms), the OC's 10 Hz verdict, and the 250 ms
// status poll that carries it.
struct Rig
{
    Camera cam;
    bool monitor = true;   // the OC reads the camera rail
    bool polling = true;   // the FC polls the OC

    CamDrawPolicy::RailVerdict oc;
    bool seen = false, mon = false, rec = false;
    uint32_t verdict_ms = 0;

    enum class S { Idle, Settle, Boot, Press } sp = S::Idle;
    enum class T { Idle, Delay, Press, Finalize } tp = T::Idle;
    uint32_t start_due = 0, stop_due = 0, gate_ms = 0, released_ms = 0;
    bool gate = false, recording_flag = false, start_pressed = false;
    Close close;
    int start_presses = 0, stop_presses = 0;
    uint32_t stop_cmd_ms = 0, gate_off_ms = 0;
    uint32_t start_press_ms = 0, first_stop_press_ms = 0;
    bool done = false;

    Draw draw(uint32_t now) const
    {
        return drawOf(RunCamProbePolicy::camVerdictFresh(seen, verdict_ms, now), mon, rec);
    }

    void startCmd(uint32_t now)
    {
        gate = true;
        cam.power(true, now);
        gate_ms = now;
        recording_flag = true;
        start_pressed = false;
        sp = S::Settle;
        start_due = now + config::GOPRO_GATE_SETTLE_MS;
    }
    void stopCmd(uint32_t now)
    {
        stop_cmd_ms = now;
        if (sp == S::Press) { start_pressed = true; released_ms = now; }
        sp = S::Idle;
        tp = T::Delay;
        stop_due = now;
    }
    void pressDown(uint32_t now) { cam.press(now); }

    void serviceStart(uint32_t now)
    {
        if (sp == S::Idle || (int32_t)(now - start_due) < 0) return;
        if (sp == S::Settle)
        {
            sp = S::Boot;
            start_due = now + (config::GOPRO_BOOT_MS - config::GOPRO_GATE_SETTLE_MS);
            return;
        }
        if (sp == S::Boot)
        {
            pressDown(now);
            ++start_presses;
            start_press_ms = now - gate_ms;
            start_pressed = true;
            sp = S::Press;
            start_due = now + config::GOPRO_PULSE_MS;
            return;
        }
        released_ms = now;   // Press: release
        sp = S::Idle;
    }

    void powerOff(uint32_t now)
    {
        gate = false;
        cam.power(false, now);
        gate_off_ms = now;
        recording_flag = false;
        tp = T::Idle;
        done = true;
    }

    void serviceStop(uint32_t now)
    {
        if (tp == T::Idle || (int32_t)(now - stop_due) < 0) return;
        if (tp == T::Delay)
        {
            begin(close, now);
            if (!gate || !start_pressed) { tp = T::Finalize; stop_due = now; return; }
            if (now - released_ms < config::GOPRO_MIN_RECORD_MS)
            {
                stop_due = released_ms + config::GOPRO_MIN_RECORD_MS;
                return;
            }
            pressDown(now);
            if (stop_presses == 0) first_stop_press_ms = now;
            ++stop_presses;
            tp = T::Press;
            stop_due = now + config::GOPRO_STOP_PULSE_MS;
            return;
        }
        if (tp == T::Press)
        {
            notePress(close, now);
            tp = T::Finalize;
            stop_due = now + 100;
            return;
        }
        const Step st = gate ? step(close, draw(now), now, kT) : Step::PowerOff;
        if (st == Step::Hold) { stop_due = now + 100; return; }
        if (st == Step::Press)
        {
            pressDown(now);
            ++stop_presses;
            tp = T::Press;
            stop_due = now + config::GOPRO_STOP_PULSE_MS;
            return;
        }
        powerOff(now);
    }

    // Start at 0, stop at stop_at, run until the gate drops (or 2 min more).
    void run(uint32_t stop_at, uint32_t poll_until = UINT32_MAX)
    {
        startCmd(0);
        for (uint32_t now = 0; now < stop_at + 120000 && !done; now += 10)
        {
            if (now == stop_at) stopCmd(now);
            cam.tick(now);
            if (now % 100 == 0) oc.update(monitor ? cam.amps() : NAN);
            if (polling && now < poll_until && now % 250 == 0)
            {
                // outStatusByte: each bit never without the one before it.
                seen = true;
                mon = oc.monitored();
                rec = oc.drawing() && oc.recordingDraw();
                verdict_ms = now;
            }
            serviceStart(now);
            serviceStop(now);
        }
    }
};

}  // namespace

// The settle (15 s) after the recording current ends, plus the OC debounce and
// the poll.
#define EXPECT_OFF_SETTLE_AFTER_RECORDING(r)                                          \
    do {                                                                         \
        EXPECT_GE((r).gate_off_ms - (r).cam.rec_end_ms, config::GOPRO_CLOSE_SETTLE_MS); \
        EXPECT_LE((r).gate_off_ms - (r).cam.rec_end_ms,                          \
                  config::GOPRO_CLOSE_SETTLE_MS + 1000u);                        \
    } while (0)

TEST(GoProCloseEndToEnd, BonesDarkOnPower_PressedAtSevenSeconds_StoppedAndClosed)
{
    // A Bones as it ships: power alone does not wake it (one blink, then
    // dark); the 7 s press wakes it and records (QuikCapture).
    Rig r;
    r.run(90000);
    EXPECT_EQ(r.start_presses, 1);
    EXPECT_EQ(r.start_press_ms, config::GOPRO_BOOT_MS);
    EXPECT_EQ(r.stop_presses, 1);
    EXPECT_EQ(r.first_stop_press_ms, 90000u);
    EXPECT_EQ(r.cam.clips, 1);
    EXPECT_EQ(r.cam.closed, 1);
    EXPECT_EQ(r.cam.cut, 0);
    EXPECT_OFF_SETTLE_AFTER_RECORDING(r);
}

TEST(GoProCloseEndToEnd, BonesAwakeOnPower_PressedAtSevenSeconds_StoppedAndClosed)
{
    Rig r;
    r.cam.wakes_on_power = true;
    r.run(90000);
    EXPECT_EQ(r.start_presses, 1);
    EXPECT_EQ(r.start_press_ms, config::GOPRO_BOOT_MS);
    EXPECT_EQ(r.stop_presses, 1);
    EXPECT_EQ(r.cam.clips, 1);
    EXPECT_EQ(r.cam.closed, 1);
    EXPECT_EQ(r.cam.cut, 0);
    EXPECT_OFF_SETTLE_AFTER_RECORDING(r);
}

TEST(GoProCloseEndToEnd, ACameraThatStartsItselfLosesNoClipToThePowerCut)
{
    // A camera that also records on its own. Started before the 7 s press,
    // the press stops it and the stop press starts a new clip; the close sees
    // that one recording, presses again, and waits it out. Nothing is cut.
    for (uint32_t auto_ms : {4500u, 6000u, 9000u, 12000u})
    {
        Rig r;
        r.cam.wakes_on_power = true;
        r.cam.auto_record_ms = auto_ms;
        r.run(90000);
        EXPECT_EQ(r.start_presses, 1) << auto_ms;
        EXPECT_EQ(r.cam.cut, 0) << auto_ms;
        EXPECT_EQ(r.cam.closed, r.cam.clips) << auto_ms;
        EXPECT_OFF_SETTLE_AFTER_RECORDING(r);
    }
}

TEST(GoProCloseEndToEnd, ACameraThatStartsItself_OpenLoopCutsAClip)
{
    // The same camera on a board with no monitor: the open-loop sequence of
    // old. Its 7 s press lands after the camera's own start and stops it; the
    // stop press then starts a clip that the power cut truncates.
    Rig r;
    r.monitor = false;
    r.cam.wakes_on_power = true;
    r.cam.auto_record_ms = 6000;
    r.run(90000);
    EXPECT_EQ(r.start_presses, 1);
    EXPECT_EQ(r.cam.clips, 2);
    EXPECT_EQ(r.cam.cut, 1);
}

TEST(GoProCloseEndToEnd, AMissedStopPressIsPressedAgain)
{
    Rig x;
    x.cam.wakes_on_power = true;
    x.cam.miss_after_ms = 60000;   // the stop press is lost
    x.cam.missed_late = 1;
    x.run(60000);
    ASSERT_EQ(x.start_presses, 1);
    EXPECT_EQ(x.stop_presses, 2);
    EXPECT_EQ(x.cam.closed, 1);
    EXPECT_EQ(x.cam.cut, 0);
    EXPECT_GE(x.gate_off_ms - x.stop_cmd_ms,
              config::GOPRO_REPRESS_MS + config::GOPRO_CLOSE_SETTLE_MS);
    EXPECT_OFF_SETTLE_AFTER_RECORDING(x);
}

TEST(GoProCloseEndToEnd, ACameraThatNeverStopsIsCutAtTheCap)
{
    Rig r;
    r.cam.wakes_on_power = true;
    r.cam.never_stops = true;
    r.run(60000);
    EXPECT_EQ(r.stop_presses, (int)config::GOPRO_MAX_STOP_PRESSES);
    EXPECT_EQ(r.cam.cut, 1);
    EXPECT_GE(r.gate_off_ms - r.stop_cmd_ms, config::GOPRO_CLOSE_CAP_MS);
    EXPECT_LE(r.gate_off_ms - r.stop_cmd_ms, config::GOPRO_CLOSE_CAP_MS + 500u);
}

TEST(GoProCloseEndToEnd, AStopBeforeTheStartPressPressesNothing)
{
    // Toggled on and off on the pad before the 7 s press: no press either
    // way, as before; the gate drops once the camera has sat idle for the
    // settle.
    Rig r;
    r.cam.wakes_on_power = true;
    r.run(5000);
    EXPECT_EQ(r.start_presses, 0);
    EXPECT_EQ(r.stop_presses, 0);
    EXPECT_EQ(r.cam.clips, 0);
    EXPECT_EQ(r.cam.cut, 0);
    EXPECT_GE(r.gate_off_ms - r.stop_cmd_ms, config::GOPRO_CLOSE_SETTLE_MS);
    EXPECT_LE(r.gate_off_ms - r.stop_cmd_ms, config::GOPRO_CLOSE_SETTLE_MS + 1000u);
}

TEST(GoProCloseEndToEnd, AStopRightAfterTheStartIsHeldBackThenPressed)
{
    Rig r;
    r.cam.wakes_on_power = true;
    r.run(8000);   // start press released at 7.2 s; the stop press waits 3 s
    EXPECT_EQ(r.start_presses, 1);
    EXPECT_EQ(r.stop_presses, 1);
    EXPECT_EQ(r.first_stop_press_ms, config::GOPRO_BOOT_MS + config::GOPRO_PULSE_MS +
                                         config::GOPRO_MIN_RECORD_MS);
    EXPECT_EQ(r.cam.closed, 1);
    EXPECT_EQ(r.cam.cut, 0);
    EXPECT_OFF_SETTLE_AFTER_RECORDING(r);
}

TEST(GoProCloseEndToEnd, NoMonitorIsTheOldSequence)
{
    // A Bones on a board with no monitor: pressed at GOPRO_BOOT_MS, stopped,
    // cut GOPRO_FINALIZE_MS after the stop press.
    Rig r;
    r.monitor = false;
    r.run(60000);
    EXPECT_EQ(r.start_presses, 1);
    EXPECT_EQ(r.start_press_ms, config::GOPRO_BOOT_MS);
    EXPECT_EQ(r.stop_presses, 1);
    EXPECT_EQ(r.cam.closed, 1);
    EXPECT_EQ(r.cam.cut, 0);
    EXPECT_EQ(r.gate_off_ms - r.stop_cmd_ms,
              config::GOPRO_STOP_PULSE_MS + config::GOPRO_FINALIZE_MS);
}

TEST(GoProCloseEndToEnd, TheVerdictLostMidCloseStillWaitsTheFinalize)
{
    // The FC's OTA restart wait does not poll the OC: the verdict goes stale
    // during the close, and the stop finishes on the fixed finalize.
    Rig r;
    r.cam.wakes_on_power = true;
    r.run(60000, /*poll_until=*/61000);
    EXPECT_EQ(r.stop_presses, 1);
    EXPECT_EQ(r.cam.closed, 1);
    EXPECT_EQ(r.cam.cut, 0);
    EXPECT_GE(r.gate_off_ms - r.stop_cmd_ms, config::GOPRO_FINALIZE_MS);
}
