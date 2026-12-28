#pragma once

#include <stddef.h>
#include <stdint.h>

#include "dedup_reboot_policy.h"

// #2157 E5 (the window of #917): hearing a launch while the phone is served.
//
// A BLE file list, delete or download pauses the OC's I2S ingest
// (`i2s_ingest_paused`): the DMA callback drops every buffer, so nothing the FC
// sends reaches processFrame. A download holds that pause for minutes. The OC's
// half of the pyro arm (OC_ARM_EN, arm_consent_policy.h) goes up only when the
// FC is heard to say INFLIGHT, and each channel gets one 200 ms pulse, so a
// launch nobody heard was a flight on which no charge could fire.
//
// The pause stays, because its reason does: draining and parsing the whole
// stream (~350 kB/s) on core 1 next to BLE and flash is what starved the idle
// task and rebooted the OC in the middle of a download (#30). What changes is
// that the callback still LOOKS at each buffer it drops, for one frame type:
//
//   ISR          FrameTap::scan() copies out the whole NonSensorData frames in
//                the buffer (one or two in ~2.9 ms) and wakes the parser task.
//   parser task  FrameTap::pop(), the CRC, and Watch::fresh() / step(). A frame
//                or two, where the pause exists to avoid ~40.
//   loop_oc      polls heard() and gives the transfer up: ingest resumes, the
//                next frame goes through processFrame as always, and consent
//                follows from it.
//
// The watch never writes the rocket's state and never raises consent. It only
// ends a transfer. A false "heard" costs the operator a second tap on Download;
// the INFLIGHT that raises consent is still the one processFrame reads. (main.cpp
// also feeds the same frames to the simulation latch of arm_consent_policy.h, so
// that a simulation started just before the pause is known for one after it.)
//
// Pure, so tests_cpp/test_phone_io_launch_watch.cpp runs a byte stream through
// it at every phase of the frame against the DMA buffer.

namespace PhoneIoLaunchWatch {

// ---- The ISR's half: whole frames out of a DMA buffer ------------------------

// SOF(4) + type + length + payload + CRC(2), as TR_I2C_Interface packs it.
inline constexpr size_t kOverhead = 8;

// Room for the frame to grow: a newer FC may send a longer NonSensorData than
// this OC knows (processFrame takes it, by its first bytes), and a tap that
// wanted the exact length would be deaf to it. main.cpp asserts that this OC's
// own frame fits.
inline constexpr size_t kMaxPayload = 96;
inline constexpr size_t kMaxFrame   = kMaxPayload + kOverhead;

// Frames between two runs of the parser task. The task preempts everything
// else on its core, so one buffer's worth would do.
inline constexpr size_t kSlots = 6;   // one is kept empty

struct Frame
{
    uint8_t len = 0;
    uint8_t bytes[kMaxFrame] = {};
};

// One producer (the DMA ISR), one consumer (the parser task).
//
// A frame that straddles two buffers is not seen. That is about one in
// seventeen, and the next one is 2 ms behind it: keeping a tail across buffers
// would put state in the ISR to save that.
class FrameTap
{
public:
    // ISR context, possibly with the flash cache off (CONFIG_I2S_ISR_IRAM_SAFE):
    // always_inline puts it inside the IRAM callback, and the start bytes are
    // immediates rather than a table that would live in flash. Returns whether
    // a frame was kept.
    __attribute__((always_inline))
    inline bool scan(const uint8_t* buf, size_t n, uint8_t type, size_t min_payload)
    {
        bool kept = false;
        size_t i = 0;
        while (i + kOverhead <= n)
        {
            if (buf[i] != 0xAA || buf[i + 1] != 0x55 ||
                buf[i + 2] != 0xAA || buf[i + 3] != 0x55 ||
                buf[i + 4] != type)
            {
                ++i;
                continue;
            }
            const size_t payload = buf[i + 5];
            const size_t frame   = payload + kOverhead;
            if (payload < min_payload || payload > kMaxPayload || i + frame > n)
            {
                ++i;   // not one of ours, or its end is in the next buffer
                continue;
            }
            const size_t next = (head_ + 1u) % kSlots;
            if (next == tail_) return kept;   // full: the parser has enough to go on
            Frame& f = slot_[head_];
            for (size_t b = 0; b < frame; ++b) f.bytes[b] = buf[i + b];
            f.len = (uint8_t)frame;
            __sync_synchronize();   // the frame before the index that covers it
            head_ = next;
            kept  = true;
            i += frame;
        }
        return kept;
    }

    // Parser task. False when there is nothing left.
    bool pop(Frame& out)
    {
        if (tail_ == head_) return false;
        __sync_synchronize();
        out   = slot_[tail_];
        tail_ = (tail_ + 1u) % kSlots;
        return true;
    }

    // Only while the ISR is not scanning and the parser task is idle.
    void clear() { tail_ = head_; }

private:
    Frame           slot_[kSlots];
    volatile size_t head_ = 0;
    volatile size_t tail_ = 0;
};

// ---- The parser task's half: when is it a launch? ----------------------------

// Frames in a row that must say INFLIGHT. One can be a link error the CRC
// missed (#1729, #1774). Three cost ~6 ms at the FC's 500 Hz, and what they
// guard is only a transfer, so the ten of sim_flag_run.h would be waste here.
inline constexpr uint8_t kFrames = 3;

class Watch
{
public:
    // A new pause. It listens even if the rocket is flying already: a launch
    // can be parsed between a transfer's INFLIGHT refusal and its pause, and
    // that transfer has to end like any other. last_t_us is the FC time of the
    // last frame processFrame took, if it has taken one: a frame from before the
    // pause that arrives again in it is no news either.
    void begin(bool have_last, uint32_t last_t_us)
    {
        run_       = 0;
        have_t_    = have_last;
        last_t_us_ = last_t_us;
        clock_     = DedupRebootPolicy();
        heard_     = false;
    }

    // Asked first, of each NonSensorData frame that passed the CRC, in arrival
    // order. The FC's link sends old frames again, one or a whole DMA ring of
    // them (#69, #468), and processFrame's time_us filter, which drops those,
    // does not see the frames of a pause. So the same rule here: a frame that is
    // not newer than the last one is dropped, unless the clock stays back, which
    // is an FC reset, or has just wrapped (dedup_reboot_policy.h).
    bool fresh(uint32_t time_us, uint32_t now_ms)
    {
        if (have_t_ && time_us == last_t_us_) return false;
        const bool back = have_t_ && time_us < last_t_us_;
        const bool wrap = back && DedupRebootPolicy::isWrap(time_us, last_t_us_, kWrapWindowUs);
        if (clock_.onFrame(back, wrap, now_ms) == DedupRebootPolicy::Action::DROP_REPLAY)
            return false;
        have_t_    = true;
        last_t_us_ = time_us;
        return true;
    }

    // Each fresh frame. True on the one that makes it a launch, once per pause.
    bool step(bool inflight, uint32_t now_ms)
    {
        if (heard_) return false;
        if (!inflight)
        {
            run_ = 0;
            return false;
        }
        if (run_ == 0) first_ms_ = now_ms;
        if (++run_ < kFrames) return false;
        heard_ = true;
        return true;
    }

    // loop_oc polls this, up to once per 5 ms wait inside a BLE send.
    bool heard() const { return heard_; }

    // millis() at the first INFLIGHT frame of the run. Valid while heard().
    uint32_t firstInflightMs() const { return first_ms_; }

private:
    static constexpr uint32_t kWrapWindowUs = 10'000'000;   // processFrame's

    DedupRebootPolicy clock_;
    uint8_t       run_       = 0;
    bool          have_t_    = false;
    uint32_t      last_t_us_ = 0;
    uint32_t      first_ms_  = 0;
    volatile bool heard_     = false;
};

// ---- Telling the app ---------------------------------------------------------

// The EOF|ABORT the app is owed for a download given up at launch. Sending it
// can wait for room in the stack for as long as a chunk can, so it goes out from
// later loop passes, one attempt at a time, after consent and the flight's log.
// Twice, like the EOF of any other download: a lost one would leave the app
// waiting out its own timer.
class AbortNotice
{
public:
    static constexpr uint32_t kEveryMs  = 50;
    static constexpr uint32_t kGiveUpMs = 5000;   // the app's timer is 3 s
    static constexpr uint8_t  kCopies   = 2;

    void begin(uint32_t offset, uint32_t now_ms)
    {
        left_     = kCopies;
        offset_   = offset;
        start_ms_ = now_ms;
        next_ms_  = now_ms;
    }
    void clear() { left_ = 0; }

    bool due(uint32_t now_ms)
    {
        if (left_ == 0) return false;
        if ((uint32_t)(now_ms - start_ms_) >= kGiveUpMs)
        {
            left_ = 0;
            return false;
        }
        return (int32_t)(now_ms - next_ms_) >= 0;
    }
    void tried(bool sent, uint32_t now_ms)
    {
        if (sent && left_ > 0) --left_;
        next_ms_ = now_ms + kEveryMs;
    }
    uint32_t offset() const { return offset_; }

private:
    uint8_t  left_     = 0;
    uint32_t offset_   = 0;
    uint32_t start_ms_ = 0;
    uint32_t next_ms_  = 0;
};

// ---- What the window cost ----------------------------------------------------

// The part of the flight that went by unheard, for BlindWindowPolicy::classify.
// With the launch heard that is from its first frame to the first frame parsed
// afterwards. Without, all that is known is the length of the pause.
inline uint32_t missedMs(bool heard, uint32_t first_inflight_ms,
                         uint32_t pause_started_ms, uint32_t now_ms)
{
    return now_ms - (heard ? first_inflight_ms : pause_started_ms);
}

}  // namespace PhoneIoLaunchWatch
