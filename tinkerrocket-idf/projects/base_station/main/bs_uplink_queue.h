#pragma once

// Base-station uplink command FIFO (#502).
//
// The uplink used to be a single slot: queuing a command overwrote whatever
// was pending, along with its remaining retries. Because the uplink is BLIND —
// the rocket sends no command ACK — the retry count *is* the delivery
// mechanism, so discarding retries directly cuts a command's odds of arriving.
// The bench log caught the sim-config (cmd 5) getting 3 of its 8 transmissions
// out before sim-start (cmd 6) clobbered it. Same class of bug as #366 on the
// OC side.
//
// This is the FIFO that replaces the slot: commands drain in order, each
// keeping its own retry budget, and a genuinely full queue drops loudly rather
// than silently trampling a pending command.
//
// Pure — no ESP-IDF / FreeRTOS / radio dependencies — so the host gtest can
// drive it directly. Same pattern as bs_uplink_policy.h / bs_log_policy.h.

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace bs_uplink_queue {

// Wire format v2: [0xCA][network_id][target_rid][next_channel_idx][cmd][len][payload...]
// and, on a base station with an owner, that owner's mark behind the payload
// (LoraUplinkMark.h, #2157). len counts the payload only, so a rocket that does
// not know the mark never looks at it.
inline constexpr size_t kHeaderBytes = 6;
inline constexpr size_t kMarkBytes   = 4;
inline constexpr size_t kMaxPacket   = 44;  // cmd 15 channel-set push needs 27 payload at BW=125
// == LORA_UPLINK_MAX_PACKET in RocketComputerTypes.h, which sizes the rocket's
// receive buffer; main.cpp static_asserts the two agree (#1155 item 11). This
// header stays self-contained (no include) so its host test stays minimal.
// 1 byte of slack, matching the pre-FIFO bound so #286's reject threshold is unchanged.
inline constexpr size_t kMaxPayload  = kMaxPacket - kMarkBytes - kHeaderBytes - 1;  // 33

// Depth 8 covers the bursts the app actually sends (config-then-start is 2;
// a full profile sync is a handful) with room to spare. Each entry is 56 B,
// so the whole FIFO is ~900 B of static RAM with the stops' places below.
inline constexpr size_t kDepth = 8;

// The stop of a simulation (7) and of a servo test (25) have places of their
// own, so a full queue turns neither away. Enough for both, to each of the three
// rockets a base station follows and to everyone (0xFF): the same stop never
// waits twice (bs_start_relay.h, renewStop).
inline constexpr size_t kStopDepth = 8;
inline constexpr bool isStop(uint8_t cmd) { return cmd == 7 || cmd == 25; }

inline constexpr size_t kSlots = kDepth + kStopDepth;   // of the ring

// Byte offset of the command id inside a built packet.
inline constexpr size_t kCmdOffset = 4;
// Of the payload's length. Entry::len is the whole packet, the mark included.
inline constexpr size_t kLenOffset = 5;

enum class PushResult : uint8_t
{
    Queued,
    RejectedOversized,  // #286: reject rather than truncate into a malformed command
    RejectedFull,
};

struct Entry
{
    uint8_t buf[kMaxPacket];
    size_t  len          = 0;
    uint8_t retries_left = 0;
    // #565: consecutive send() FAILURES (startTransmit error — nothing went on
    // air). Deliberately separate from retries_left, which counts blind
    // TRANSMISSIONS and is the delivery mechanism: an SPI hiccup must not eat
    // a command's delivery odds. serviceUplink pops the head when this hits
    // UPLINK_MAX_SEND_FAILURES so a wedged radio can't jam the queue forever.
    uint8_t send_failures = 0;
    // How many of its transmissions went out.
    uint8_t sent = 0;
    // millis() when the command reached this board. A command waits here for a
    // frequency scan, for the ones ahead of it and for the region's hourly
    // airtime. A pyro test is dropped once that took too long
    // (PyroTestAgePolicy.h; main.cpp dropOldPyroTests), and so are a servo test
    // and a simulation (bs_start_relay.h; main.cpp dropLateStarts).
    uint32_t arrived_ms = 0;

    uint8_t cmd() const { return buf[kCmdOffset]; }
    // First payload byte (the channel of a pyro test), 0 without a payload.
    uint8_t firstPayloadByte() const { return buf[kLenOffset] > 0 ? buf[kHeaderBytes] : 0; }
};

class Queue
{
public:
    bool   empty() const { return count_ == 0; }
    // No place left for a command that is not a stop.
    bool   full()  const { return countOf(false) == kDepth; }
    size_t size()  const { return count_; }

    // True while any command is queued or mid-retry. This is the successor to
    // the old `uplink_pending` flag: callers use it to mean "the uplink is
    // busy, don't start something else on the radio".
    bool busy() const { return count_ != 0; }

    // mark: this base station's owner's, 0 = none.
    PushResult push(uint8_t sync_byte, uint8_t network_id, uint8_t target_rid,
                    uint8_t next_channel, uint8_t cmd,
                    const uint8_t* payload, size_t payload_len, uint8_t retries,
                    uint32_t arrived_ms = 0, uint32_t mark = 0)
    {
        // Checked before the full() test so an oversized payload is reported as
        // oversized regardless of queue depth, and never displaces a real entry.
        if (payload_len > kMaxPayload) return PushResult::RejectedOversized;
        const bool stop = isStop(cmd);
        if (countOf(stop) == (stop ? kStopDepth : kDepth)) return PushResult::RejectedFull;

        Entry& e = slots_[(head_ + count_) % kSlots];
        e.buf[0] = sync_byte;
        e.buf[1] = network_id;
        e.buf[2] = target_rid;
        e.buf[3] = next_channel;
        e.buf[4] = cmd;
        e.buf[kLenOffset] = (uint8_t)payload_len;
        if (payload_len > 0 && payload != nullptr)
        {
            memcpy(&e.buf[kHeaderBytes], payload, payload_len);
        }
        e.len           = kHeaderBytes + payload_len;
        if (mark != 0)
        {
            for (size_t i = 0; i < kMarkBytes; i++) e.buf[e.len + i] = (uint8_t)(mark >> (8 * i));
            e.len += kMarkBytes;
        }
        e.retries_left  = retries;
        e.send_failures = 0;  // #565: slots are reused — never inherit a stale count
        e.sent          = 0;
        e.arrived_ms    = arrived_ms;
        count_++;
        return PushResult::Queued;
    }

    // Command currently transmitting; nullptr when idle.
    Entry*       head()       { return count_ ? &slots_[head_] : nullptr; }
    const Entry* head() const { return count_ ? &slots_[head_] : nullptr; }

    void pop()
    {
        if (count_ == 0) return;
        head_ = (head_ + 1) % kSlots;
        count_--;
    }

    // The i-th queued command, 0 = head. i < size().
    const Entry& at(size_t i) const { return slots_[(head_ + i) % kSlots]; }

    // Put the command at place `from` at place `to`, nearer to the head; the
    // ones it passes move back by one and keep their order.
    void bringForward(size_t from, size_t to)
    {
        if (from >= count_ || to >= from) return;
        const Entry e = at(from);
        for (size_t k = from; k > to; k--)
        {
            slots_[(head_ + k) % kSlots] = slots_[(head_ + k - 1) % kSlots];
        }
        slots_[(head_ + to) % kSlots] = e;
    }

    // Take the i-th command out; the ones behind it move up and keep their order.
    void removeAt(size_t i)
    {
        if (i >= count_) return;
        for (size_t k = i; k + 1 < count_; k++)
        {
            slots_[(head_ + k) % kSlots] = slots_[(head_ + k + 1) % kSlots];
        }
        count_--;
    }

private:
    // How many of the queued commands are stops, or are not.
    size_t countOf(bool stops) const
    {
        size_t n = 0;
        for (size_t i = 0; i < count_; i++)
        {
            if (isStop(at(i).cmd()) == stops) n++;
        }
        return n;
    }

    Entry  slots_[kSlots];
    size_t head_  = 0;
    size_t count_ = 0;
};

}  // namespace bs_uplink_queue
