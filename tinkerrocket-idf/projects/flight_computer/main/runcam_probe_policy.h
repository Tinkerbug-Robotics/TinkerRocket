#pragma once

#include <stddef.h>
#include <stdint.h>

// The RunCam readiness probe (GET_DEVICE_INFO) without waiting on the camera.
//
// The probe used to be one blocking exchange on the flight loop: write the
// request, then uart_read_bytes() for up to RUNCAM_PROBE_READ_MS (60 ms). A
// camera that never answers ran every probe the full 60 ms, so the loop stopped
// for 60 ms every 250 ms on the pad. CENJARS 2026-11-01: neither GTV RunCam ever
// answered, and GTV Blue's log lost baro, mag and NonSensor frames in six
// 59-62 ms holes in the last 1.5 s before liftoff (the IMU FIFO kept its
// samples). #568 stops NEW probes once INFLIGHT is set, but a probe already
// waiting when the motor lit held the loop, launch detection included, for the
// rest of its 60 ms.
//
// Now the request goes out on one pass and every later pass reads whatever bytes
// have arrived, with a zero timeout, into a ReplyParser. The reply window and the
// probe cadence are unchanged; only the waiting moved off the loop.
//
// Pure so the parser and the per-pass decision are host-testable, in the house
// style of pwr_hold_policy.h.

namespace RunCamProbePolicy {

// RunCam Device Protocol CRC8: poly 0xD5, init 0x00, no reflection.
// (crc8({0xCC,0x01,0x01}) == 0xE7, matching RUNCAM_PWR_CMD.)
inline uint8_t crc8(const uint8_t* data, size_t len)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < len; ++i)
    {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit)
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5)
                               : (uint8_t)(crc << 1);
    }
    return crc;
}

constexpr uint8_t kHeader   = 0xCC;
constexpr size_t  kReplyLen = 5;  // header, protocol version, features lo, features hi, CRC8

// One GET_DEVICE_INFO reply, assembled from the pieces non-blocking reads
// return. Bytes before the 0xCC header are boot chatter and are skipped (the
// blocking read failed a reply that had any). The first five bytes from the
// header on decide it: Valid on a good CRC, Invalid otherwise, and nothing fed
// after that changes the verdict.
class ReplyParser
{
public:
    enum class State : uint8_t { Pending, Valid, Invalid };

    void reset()
    {
        n_ = 0;
        state_ = State::Pending;
    }

    State feed(const uint8_t* data, size_t len)
    {
        for (size_t i = 0; i < len && state_ == State::Pending; ++i)
        {
            if (n_ == 0 && data[i] != kHeader) continue;
            buf_[n_++] = data[i];
            if (n_ == kReplyLen)
                state_ = (crc8(buf_, kReplyLen - 1) == buf_[kReplyLen - 1])
                             ? State::Valid : State::Invalid;
        }
        return state_;
    }

    State state() const { return state_; }
    // Meaningful once Valid.
    uint8_t protocolVersion() const { return buf_[1]; }
    // Little-endian (bench reply cc 01 77 00 -> 0x0077).
    uint16_t features() const { return (uint16_t)buf_[2] | ((uint16_t)buf_[3] << 8); }
    const uint8_t* bytes() const { return buf_; }

private:
    uint8_t buf_[kReplyLen] = {0};
    size_t  n_ = 0;
    State   state_ = State::Pending;
};

// What one Probing pass does, on the pad and in flight alike. (Until #1720 the
// caller started the camera blind at launch instead of asking.)
enum class Step : uint8_t {
    Send,       // no probe out: write GET_DEVICE_INFO, read from the next pass on
    Wait,       // the reply window is open and nothing has decided it: read again next pass
    Alive,      // a valid reply: command START_RECORDING
    NextProbe,  // the window closed empty, or on a bad reply, before the boot
                // deadline: the next probe goes out at sent + the probe interval
    Silent,     // the same, at or after the boot deadline: the whole boot window was silent
};

// probe_out   — a request is out and its window has not been closed
// reply       — the parser's state for that request
// sent_ms     — when the request went out
// deadline_ms — the boot window's end (camera power-on + RUNCAM_BOOT_MAX_MS)
// window_ms   — the reply window (RUNCAM_PROBE_READ_MS)
//
// The deadline is judged only when a window closes, as the blocking probe did
// after its read: a request is always sent when one is due, and a reply inside
// its window counts even past the deadline. All times wrap with millis().
inline Step step(bool probe_out, ReplyParser::State reply, uint32_t sent_ms,
                 uint32_t now_ms, uint32_t deadline_ms, uint32_t window_ms)
{
    if (!probe_out) return Step::Send;
    if (reply == ReplyParser::State::Valid) return Step::Alive;
    if (reply == ReplyParser::State::Pending &&
        (uint32_t)(now_ms - sent_ms) < window_ms)
        return Step::Wait;
    return ((int32_t)(now_ms - deadline_ms) >= 0) ? Step::Silent : Step::NextProbe;
}

// ── A silent boot window: power-cycle, or record blind? ──
//
// The power-cycle retry exists for a camera that comes up DARK (the V8 battery
// cold start: phantom-fed through the UART pins, no LED, never boots). A
// camera can also be running and simply not answer: both GTV RunCams at
// CENJARS 2026-11-01 recorded on their own from power-up and never replied
// once. Silence alone cannot tell the two apart, so the FC power-cycled both
// twice on the pad, ending a recording each time, and White's last power-on
// landed about 1 s before liftoff.
//
// The OC's camera-rail monitor can tell them apart (out_computer/main/
// cam_draw_policy.h, OUT_STATUS_CAM_*_BIT). A rail drawing running current is
// a camera that booted, so it is left powered and START_RECORDING goes out
// blind: harmless to one already recording, and the start for one that is not.
// Only a dark rail is power-cycled. Without a fresh verdict (no monitor on this
// board, an older OC, failing polls) the ladder is exactly what it was.

// How old the OC's verdict may be and still count. The FC polls the OC about
// every 250 ms, so this is six polls in a row lost.
constexpr uint32_t kCamVerdictMaxAgeMs = 1500;

inline bool camVerdictFresh(bool seen, uint32_t verdict_ms, uint32_t now_ms)
{
    return seen && (uint32_t)(now_ms - verdict_ms) <= kCamVerdictMaxAgeMs;
}

enum class SilentAction : uint8_t {
    PowerCycle,   // park the pins, gate off, then boot it again
    RecordBlind,  // START_RECORDING with no reply, and leave the camera powered
};

// #1720: in flight a silent window always records blind. The probe runs in
// flight now (it never waits on the camera), so a start still booting at
// launch gets its boot window; but a power cycle there would cut a camera that
// may already be recording, and the off-time plus a second boot would push the
// start most of a flight later.
//
// in_flight    — the FC is INFLIGHT
// retries_left — power-cycle attempts left in this start
// fresh        — camVerdictFresh() of the OC's last verdict
// monitored    — OUT_STATUS_CAM_MONITORED_BIT
// drawing      — OUT_STATUS_CAM_DRAWING_BIT
inline SilentAction silentAction(bool in_flight, uint8_t retries_left, bool fresh,
                                 bool monitored, bool drawing)
{
    if (in_flight) return SilentAction::RecordBlind;
    if (retries_left == 0) return SilentAction::RecordBlind;
    if (fresh && monitored && drawing) return SilentAction::RecordBlind;
    return SilentAction::PowerCycle;
}

}  // namespace RunCamProbePolicy
