#pragma once

// When the base station's log writer may write (#2000).
//
// The base station logs every frame it hears. Those writes ran on the radio
// loop, between reading a frame and moving the radio to the next rocket's
// channel. On internal flash, SPIFFS garbage collection scans the whole
// partition and erases a sector, and once a day's logging had used up its free
// blocks that froze the loop long enough to miss the next rocket's frame. On
// the bench (2026-12-11) two hopping rockets lost 8-10% of their frames, with
// no CRC failures, and clearing the logs brought one rocket from 2.4% to 0.4%.
//
// The loop now copies each record into a RAM message buffer, and a writer task
// at a lower priority, on the loop's core, does every file operation of the
// log. The loop preempts it between flash operations. A flash erase still stops
// both cores (about 45 ms for a 4 KB sector), so while the radio follows
// hopping rockets the writer starts only while the radio already sits on the
// channel of the next frame it waits for: a stall then delays reading that
// frame, and the radio receives it on its own. A record that has waited
// kForceAfterMs, or a buffer half full, is written anyway, so the log never
// stalls behind a rocket that went missing.
//
// Pure -- no ESP-IDF dependencies -- so the host gtest drives it directly.
// Times are millis(); every comparison is a wrapped difference.

#include <cstddef>
#include <cstdint>

namespace bs_log_writer {

inline constexpr size_t   kRingBytes      = 16u * 1024u;   // about 55 s of two rockets' records
inline constexpr size_t   kMsgOverhead    = 4u + 1u;       // the buffer's length word + the type byte
inline constexpr size_t   kControlReserve = 512u;          // kept free for start, stop and rename
inline constexpr uint32_t kForceAfterMs   = 2000u;
inline constexpr size_t   kForceBytes     = kRingBytes / 2u;

// What the radio loop tells the writer, each pass of the hop scheduler.
struct Gate
{
    bool     following_hop = false;  // the radio follows hopping rockets' windows
    uint32_t safe_until_ms = 0;      // it sits on the next frame's channel until then
};

// Whether the writer may start a write now. pending_since_ms: when the oldest
// waiting record was seen; pending_bytes: how much is waiting.
inline bool mayWrite(const Gate& g, uint32_t now_ms, uint32_t pending_since_ms,
                     size_t pending_bytes)
{
    if (!g.following_hop) return true;                          // one channel: a stall only delays a read
    if ((int32_t)(g.safe_until_ms - now_ms) > 0) return true;   // on the next frame's channel
    if ((uint32_t)(now_ms - pending_since_ms) >= kForceAfterMs) return true;
    return pending_bytes >= kForceBytes;
}

// The gate while the radio sits on a rocket's window: open until that frame's
// predicted end. A write started by then has the gap to the next window (about
// 45 ms between two rockets' frames, 65 ms between three) for an erase to end
// before the next retune.
inline uint32_t safeUntil(uint32_t frame_start_ms, uint32_t frame_ms)
{
    return frame_start_ms + frame_ms;
}

// Whether a record of rec_len bytes may go into the buffer: it must leave room
// for the control messages, so a stop or a rename never finds the buffer full.
inline bool recordFits(size_t space_bytes, size_t rec_len)
{
    return space_bytes >= rec_len + kMsgOverhead + kControlReserve;
}

}  // namespace bs_log_writer
