#include <gtest/gtest.h>

#include <vector>

#include "bs_uplink_queue.h"

using bs_uplink_queue::Entry;
using bs_uplink_queue::PushResult;
using bs_uplink_queue::Queue;

// The #502 fix: the uplink was a single slot, so queuing a command overwrote
// the pending one along with its remaining retries. The uplink is BLIND — the
// rocket sends no command ACK — so the retry count IS the delivery mechanism.
// Discarding it directly cuts a command's odds of arriving, silently.
//
// These tests pin the FIFO behaviour that replaces the slot: commands drain in
// order, each keeps its own retry budget, and a full queue drops loudly instead
// of trampling something real.

namespace {

constexpr uint8_t SYNC    = 0xCA;  // config::UPLINK_SYNC_BYTE
constexpr uint8_t NID     = 0;
constexpr uint8_t BCAST   = 0xFF;
constexpr uint8_t NO_HOP  = 0;     // LORA_NEXT_CH_NO_HOP
constexpr uint8_t RETRIES = 8;     // config::UPLINK_RETRIES

PushResult push(Queue& q, uint8_t cmd, uint8_t retries = RETRIES,
                const uint8_t* payload = nullptr, size_t len = 0) {
    return q.push(SYNC, NID, BCAST, NO_HOP, cmd, payload, len, retries);
}

// Drain the head command's retries the way serviceUplink() does, and pop it on
// the pass after the last retry. Returns the number of transmissions it got.
int drainHead(Queue& q) {
    int sent = 0;
    while (Entry* e = q.head()) {
        if (e->retries_left == 0) { q.pop(); break; }
        e->retries_left--;
        sent++;
    }
    return sent;
}

}  // namespace

// ---- The regression: a second command must not eat the first one's retries ----

// Replays the exact bench-log sequence from #502: sim-config (cmd 5) is queued
// with 8 retries, gets 3 transmissions out, and then sim-start (cmd 6) arrives.
// Before the fix, cmd 5 was discarded with 5 of its 8 retries unsent.
TEST(BsUplinkQueue, NewCommandDoesNotDiscardPendingCommandsRetries) {
    Queue q;
    ASSERT_EQ(push(q, /*cmd=*/5), PushResult::Queued);

    for (int i = 0; i < 3; i++) q.head()->retries_left--;  // 3 blind TXs went out
    ASSERT_EQ(q.head()->cmd(), 5);
    ASSERT_EQ(q.head()->retries_left, 5);

    ASSERT_EQ(push(q, /*cmd=*/6), PushResult::Queued);

    // cmd 5 is still the head and still owns its remaining 5 retries.
    EXPECT_EQ(q.size(), 2u);
    EXPECT_EQ(q.head()->cmd(), 5);
    EXPECT_EQ(q.head()->retries_left, 5);

    // It drains those 5, and only then does cmd 6 get the radio — with its own
    // full budget of 8, not a truncated one.
    EXPECT_EQ(drainHead(q), 5);
    ASSERT_NE(q.head(), nullptr);
    EXPECT_EQ(q.head()->cmd(), 6);
    EXPECT_EQ(q.head()->retries_left, 8);

    EXPECT_EQ(drainHead(q), 8);
    EXPECT_TRUE(q.empty());
}

// ---- Ordering ----

TEST(BsUplinkQueue, CommandsDrainInFifoOrder) {
    Queue q;
    for (uint8_t cmd = 1; cmd <= 4; cmd++) ASSERT_EQ(push(q, cmd), PushResult::Queued);

    for (uint8_t expected = 1; expected <= 4; expected++) {
        ASSERT_NE(q.head(), nullptr);
        EXPECT_EQ(q.head()->cmd(), expected);
        drainHead(q);
    }
    EXPECT_TRUE(q.empty());
}

// The ring must wrap without corrupting order once entries have been popped.
TEST(BsUplinkQueue, RingWrapsWithoutLosingOrder) {
    Queue q;
    // Fill, drain, and refill several times over so head_ wraps.
    for (int round = 0; round < 3; round++) {
        for (size_t i = 0; i < bs_uplink_queue::kDepth; i++) {
            ASSERT_EQ(push(q, (uint8_t)(i + 11)), PushResult::Queued);
        }
        EXPECT_TRUE(q.full());
        for (size_t i = 0; i < bs_uplink_queue::kDepth; i++) {
            ASSERT_NE(q.head(), nullptr);
            EXPECT_EQ(q.head()->cmd(), (uint8_t)(i + 11)) << "round " << round;
            drainHead(q);
        }
        EXPECT_TRUE(q.empty());
    }
}

// ---- busy() is the successor to the old uplink_pending flag ----

TEST(BsUplinkQueue, BusyIsTrueUntilTheQueueFullyDrains) {
    Queue q;
    EXPECT_FALSE(q.busy());

    push(q, /*cmd=*/5);
    push(q, /*cmd=*/6);
    EXPECT_TRUE(q.busy());

    drainHead(q);
    EXPECT_TRUE(q.busy()) << "cmd 6 is still queued — the uplink is not done";

    drainHead(q);
    EXPECT_FALSE(q.busy());
}

// ---- Full queue: drop the newcomer loudly, never the pending work ----

TEST(BsUplinkQueue, FullQueueRejectsNewCommandAndKeepsExistingOnes) {
    Queue q;
    for (size_t i = 0; i < bs_uplink_queue::kDepth; i++) {
        ASSERT_EQ(push(q, (uint8_t)(i + 11)), PushResult::Queued);
    }
    ASSERT_TRUE(q.full());

    EXPECT_EQ(push(q, /*cmd=*/99), PushResult::RejectedFull);

    // The rejection must not have displaced anything: same depth, same head.
    EXPECT_EQ(q.size(), bs_uplink_queue::kDepth);
    EXPECT_EQ(q.head()->cmd(), 11);
    EXPECT_EQ(q.head()->retries_left, RETRIES);
}

// The stop of a servo test (25) or a simulation (7) must not be turned away
// because other commands wait, nor take a place from them.
TEST(BsUplinkQueue, StopsHavePlacesOfTheirOwn) {
    using bs_uplink_queue::kDepth;
    using bs_uplink_queue::kStopDepth;
    Queue q;
    for (size_t i = 0; i < kDepth; i++) ASSERT_EQ(push(q, 11), PushResult::Queued);
    for (size_t i = 0; i < kStopDepth; i++) EXPECT_EQ(push(q, i % 2 ? 7 : 25), PushResult::Queued);
    EXPECT_EQ(push(q, 7), PushResult::RejectedFull);
    EXPECT_EQ(push(q, 11), PushResult::RejectedFull);
    EXPECT_EQ(q.size(), kDepth + kStopDepth);
    EXPECT_EQ(q.at(kDepth).cmd(), 25) << "in the order they came";

    // The other way round: full of stops, there is room for eight commands.
    while (!q.empty()) q.pop();
    for (size_t i = 0; i < kStopDepth; i++) ASSERT_EQ(push(q, 25), PushResult::Queued);
    EXPECT_FALSE(q.full());
    for (size_t i = 0; i < kDepth; i++) EXPECT_EQ(push(q, 11), PushResult::Queued);
    EXPECT_TRUE(q.full());

    for (int cmd = 0; cmd < 256; cmd++)
        EXPECT_EQ(bs_uplink_queue::isStop((uint8_t)cmd), cmd == 7 || cmd == 25) << cmd;
}

// ---- #286: oversized payloads are rejected, not truncated ----

TEST(BsUplinkQueue, OversizedPayloadIsRejectedNotTruncated) {
    Queue q;
    uint8_t payload[bs_uplink_queue::kMaxPayload + 1] = {};

    EXPECT_EQ(push(q, /*cmd=*/7, RETRIES, payload, sizeof(payload)),
              PushResult::RejectedOversized);
    EXPECT_TRUE(q.empty()) << "a rejected command must not occupy a slot";
}

TEST(BsUplinkQueue, MaxSizePayloadIsAccepted) {
    Queue q;
    uint8_t payload[bs_uplink_queue::kMaxPayload] = {};
    payload[0] = 0xAB;
    payload[bs_uplink_queue::kMaxPayload - 1] = 0xCD;

    ASSERT_EQ(push(q, /*cmd=*/7, RETRIES, payload, sizeof(payload)), PushResult::Queued);
    const Entry* e = q.head();
    ASSERT_NE(e, nullptr);
    EXPECT_EQ(e->len, bs_uplink_queue::kHeaderBytes + bs_uplink_queue::kMaxPayload);
    EXPECT_EQ(e->buf[bs_uplink_queue::kHeaderBytes], 0xAB);
    EXPECT_EQ(e->buf[e->len - 1], 0xCD);
}

// An oversized payload must be reported as oversized even when the queue is
// also full — otherwise the operator gets told "queue full" for a command that
// could never have been sent at any depth.
TEST(BsUplinkQueue, OversizedIsReportedEvenWhenQueueIsFull) {
    Queue q;
    for (size_t i = 0; i < bs_uplink_queue::kDepth; i++) push(q, (uint8_t)(i + 11));
    ASSERT_TRUE(q.full());

    uint8_t payload[bs_uplink_queue::kMaxPayload + 1] = {};
    EXPECT_EQ(push(q, /*cmd=*/99, RETRIES, payload, sizeof(payload)),
              PushResult::RejectedOversized);
}

// ---- Wire format: the header the rocket parses ----

TEST(BsUplinkQueue, BuildsTheV2WireHeader) {
    Queue q;
    const uint8_t payload[3] = {0x11, 0x22, 0x33};
    ASSERT_EQ(q.push(SYNC, /*nid=*/7, /*target_rid=*/42, /*next_ch=*/0,
                     /*cmd=*/10, payload, sizeof(payload), RETRIES),
              PushResult::Queued);

    const Entry* e = q.head();
    ASSERT_NE(e, nullptr);
    // [0xCA][network_id][target_rid][next_channel_idx][cmd][len][payload...]
    EXPECT_EQ(e->buf[0], 0xCA);
    EXPECT_EQ(e->buf[1], 7);
    EXPECT_EQ(e->buf[2], 42);
    EXPECT_EQ(e->buf[3], 0);
    EXPECT_EQ(e->buf[4], 10);
    EXPECT_EQ(e->buf[5], 3);
    EXPECT_EQ(e->buf[6], 0x11);
    EXPECT_EQ(e->buf[7], 0x22);
    EXPECT_EQ(e->buf[8], 0x33);
    EXPECT_EQ(e->len, bs_uplink_queue::kHeaderBytes + 3u);
    EXPECT_EQ(e->cmd(), 10);
}

TEST(BsUplinkQueue, ZeroLengthPayloadIsHeaderOnly) {
    Queue q;
    ASSERT_EQ(push(q, /*cmd=*/6), PushResult::Queued);  // e.g. sim-start
    const Entry* e = q.head();
    ASSERT_NE(e, nullptr);
    EXPECT_EQ(e->len, bs_uplink_queue::kHeaderBytes);
    EXPECT_EQ(e->buf[5], 0);
}

// ---- The owner's mark behind the payload (#2157) ----

TEST(BsUplinkQueue, TheMarkGoesBehindThePayloadAndTheLengthByteDoesNotCountIt) {
    Queue q;
    const uint8_t payload[3] = {0x11, 0x22, 0x33};
    ASSERT_EQ(q.push(SYNC, NID, BCAST, NO_HOP, 10, payload, 3, RETRIES, 0, /*mark=*/0xD4C3B2A1u),
              PushResult::Queued);
    const Entry* e = q.head();
    EXPECT_EQ(e->buf[5], 3) << "an older rocket reads only what this byte says";
    ASSERT_EQ(e->len, bs_uplink_queue::kHeaderBytes + 3u + 4u);
    const uint8_t want[4] = {0xA1, 0xB2, 0xC3, 0xD4};
    EXPECT_EQ(memcmp(&e->buf[9], want, 4), 0);
}

TEST(BsUplinkQueue, TheLongestPayloadStillFitsWithTheMark) {
    Queue q;
    uint8_t payload[bs_uplink_queue::kMaxPayload];
    memset(payload, 0x5A, sizeof(payload));
    EXPECT_EQ(bs_uplink_queue::kMaxPayload, 33u) << "as before the mark";
    ASSERT_EQ(q.push(SYNC, NID, BCAST, NO_HOP, 50, payload, sizeof(payload), RETRIES, 0, 0x01020304u),
              PushResult::Queued);
    EXPECT_LE(q.head()->len, bs_uplink_queue::kMaxPacket);
    EXPECT_EQ(q.head()->buf[q.head()->len - 1], 0x01);
    EXPECT_EQ(q.head()->buf[q.head()->len - 5], 0x5A);
}

// A pyro test is told apart by its channel, the first payload byte. The mark
// must not be taken for one.
TEST(BsUplinkQueue, TheMarkIsNotAPayload) {
    Queue q;
    ASSERT_EQ(q.push(SYNC, NID, BCAST, NO_HOP, 6, nullptr, 0, RETRIES, 0, 0x01020304u),
              PushResult::Queued);
    EXPECT_EQ(q.head()->len, bs_uplink_queue::kHeaderBytes + 4u);
    EXPECT_EQ(q.head()->firstPayloadByte(), 0);
}

// Places are used again: a command without the mark after one with it.
TEST(BsUplinkQueue, AMarkDoesNotStayBehindInItsPlace) {
    Queue q;
    for (size_t i = 0; i < 2 * bs_uplink_queue::kSlots; i++) {
        const uint32_t mark = (i % 2) ? 0u : 0x01020304u;
        ASSERT_EQ(q.push(SYNC, NID, BCAST, NO_HOP, 6, nullptr, 0, RETRIES, 0, mark), PushResult::Queued);
        EXPECT_EQ(q.head()->len, bs_uplink_queue::kHeaderBytes + (mark ? 4u : 0u));
        q.pop();
    }
}

// Each entry owns its own buffer — a later push must not scribble on the
// packet bytes of one already queued (the single-slot bug, in miniature).
TEST(BsUplinkQueue, QueuedEntriesDoNotShareBuffers) {
    Queue q;
    const uint8_t a[2] = {0xAA, 0xAA};
    const uint8_t b[2] = {0xBB, 0xBB};
    ASSERT_EQ(push(q, /*cmd=*/5, RETRIES, a, sizeof(a)), PushResult::Queued);
    ASSERT_EQ(push(q, /*cmd=*/6, RETRIES, b, sizeof(b)), PushResult::Queued);

    const Entry* first = q.head();
    EXPECT_EQ(first->cmd(), 5);
    EXPECT_EQ(first->buf[6], 0xAA);
    EXPECT_EQ(first->buf[7], 0xAA);
}

// ---- Retry budgets are per-command ----

TEST(BsUplinkQueue, EachCommandKeepsItsOwnRetryBudget) {
    Queue q;
    push(q, /*cmd=*/1, /*retries=*/2);  // heartbeat-style: fewer retries, low airtime
    push(q, /*cmd=*/5, /*retries=*/8);  // config: full budget

    EXPECT_EQ(drainHead(q), 2);
    ASSERT_NE(q.head(), nullptr);
    EXPECT_EQ(q.head()->retries_left, 8);
    EXPECT_EQ(drainHead(q), 8);
    EXPECT_TRUE(q.empty());
}

// ---- Empty-queue safety ----

TEST(BsUplinkQueue, HeadIsNullAndPopIsSafeWhenEmpty) {
    Queue q;
    EXPECT_EQ(q.head(), nullptr);
    q.pop();  // must not underflow
    EXPECT_TRUE(q.empty());
    EXPECT_EQ(q.size(), 0u);
    EXPECT_EQ(q.head(), nullptr);
}

// ---- #565: send-failure counter starts clean, even in a reused ring slot ----

// serviceUplink pops the head after UPLINK_MAX_SEND_FAILURES consecutive
// send() failures so a wedged radio can't jam the queue until reboot. The
// counter lives in Entry, and ring slots are REUSED: if push() didn't reset
// it, a new command landing in a slot whose previous occupant died of send
// failures would inherit that count and be dropped prematurely — a healthy
// command silently losing (up to all of) its failure budget.
TEST(BsUplinkQueue, SendFailureCountStartsAtZeroInAReusedSlot) {
    Queue q;
    ASSERT_EQ(push(q, /*cmd=*/5), PushResult::Queued);
    EXPECT_EQ(q.head()->send_failures, 0);  // fresh entry starts clean

    // The command dies of send() failures, the way serviceUplink counts them.
    q.head()->send_failures = 20;  // config::UPLINK_MAX_SEND_FAILURES
    q.pop();
    EXPECT_TRUE(q.empty());

    // Cycle the ring so the SAME slot (index 0) is reused by a new command.
    for (size_t i = 0; i < bs_uplink_queue::kSlots - 1; i++) {
        ASSERT_EQ(push(q, (uint8_t)(10 + i)), PushResult::Queued);
        q.pop();
    }
    ASSERT_EQ(push(q, /*cmd=*/6), PushResult::Queued);

    ASSERT_NE(q.head(), nullptr);
    EXPECT_EQ(q.head()->cmd(), 6);
    EXPECT_EQ(q.head()->send_failures, 0)
        << "reused slot inherited the previous occupant's send-failure count";
}

// ---- A pyro test keeps its arrival time, and can leave from anywhere ----

// The base station drops a pyro test that waited too long for its turn on the
// air (PyroTestAgePolicy.h). It needs each entry's arrival time for that, and
// whether any of its transmissions went out.
TEST(BsUplinkQueue, AnEntryKnowsWhenItArrivedAndWhatWentOut) {
    Queue q;
    const uint8_t ch = 3;
    ASSERT_EQ(q.push(SYNC, NID, /*target_rid=*/2, NO_HOP, /*cmd=*/36, &ch, 1, RETRIES,
                     /*arrived_ms=*/123456), PushResult::Queued);
    EXPECT_EQ(q.at(0).arrived_ms, 123456u);
    EXPECT_EQ(q.at(0).sent, 0);
    EXPECT_EQ(q.at(0).firstPayloadByte(), 3);

    ASSERT_EQ(push(q, /*cmd=*/7), PushResult::Queued);
    EXPECT_EQ(q.at(1).firstPayloadByte(), 0) << "no payload";
}

// Slots are reused: the count and the stamp of a finished command must not show
// on the next one.
TEST(BsUplinkQueue, AReusedSlotStartsFresh) {
    Queue q;
    for (size_t i = 0; i < bs_uplink_queue::kSlots; i++) {
        ASSERT_EQ(q.push(SYNC, NID, BCAST, NO_HOP, 1, nullptr, 0, RETRIES, 1000), PushResult::Queued);
        q.head()->sent = 5;
        q.pop();
    }
    ASSERT_EQ(q.push(SYNC, NID, BCAST, NO_HOP, 2, nullptr, 0, RETRIES, 2000), PushResult::Queued);
    EXPECT_EQ(q.head()->sent, 0);
    EXPECT_EQ(q.head()->arrived_ms, 2000u);
}

// A fire held behind another command goes as soon as it is too old, not when it
// reaches the head. The others keep their order, retries and buffers, across
// the ring's wrap too.
TEST(BsUplinkQueue, RemoveAtTakesOneOutAndKeepsTheOrder) {
    for (size_t start = 0; start < bs_uplink_queue::kSlots; start++) {
        for (size_t victim = 0; victim < 4; victim++) {
            Queue q;
            for (size_t i = 0; i < start; i++) { push(q, 99); q.pop(); }   // move the head
            for (uint8_t cmd = 10; cmd < 14; cmd++) {
                const uint8_t mark = (uint8_t)(cmd * 2);
                ASSERT_EQ(push(q, cmd, /*retries=*/cmd, &mark, 1), PushResult::Queued);
            }
            q.removeAt(victim);
            ASSERT_EQ(q.size(), 3u);
            size_t i = 0;
            for (uint8_t cmd = 10; cmd < 14; cmd++) {
                if (cmd == 10 + victim) continue;
                EXPECT_EQ(q.at(i).cmd(), cmd) << "start " << start << " victim " << victim;
                EXPECT_EQ(q.at(i).retries_left, cmd);
                EXPECT_EQ(q.at(i).firstPayloadByte(), cmd * 2);
                i++;
            }
            // And the freed slot takes the next command at the end.
            ASSERT_EQ(push(q, 50), PushResult::Queued);
            EXPECT_EQ(q.at(3).cmd(), 50);
        }
    }
}

TEST(BsUplinkQueue, BringForwardPutsOneNearerToTheHeadAndKeepsTheOthersInOrder) {
    // From and to every place, with the ring starting at every slot.
    for (size_t first = 0; first < bs_uplink_queue::kSlots; first++) {
        for (size_t from = 0; from < 5; from++) {
            for (size_t to = 0; to < 5; to++) {
                Queue q;
                for (size_t i = 0; i < first; i++) { push(q, 99); q.pop(); }
                std::vector<int> want;
                for (uint8_t c = 1; c <= 5; c++) { push(q, c); want.push_back(c); }
                q.bringForward(from, to);
                if (to < from) {
                    want.erase(want.begin() + from);
                    want.insert(want.begin() + to, (int)from + 1);
                }
                std::vector<int> got;
                for (size_t i = 0; i < q.size(); i++) got.push_back(q.at(i).cmd());
                EXPECT_EQ(got, want) << "slot " << first << ", " << from << " to " << to;
            }
        }
    }
}

TEST(BsUplinkQueue, BringForwardFromPastTheEndDoesNothing) {
    Queue q;
    q.bringForward(0, 0);
    push(q, 1);
    push(q, 2);
    q.bringForward(2, 0);
    q.bringForward(7, 1);
    EXPECT_EQ(q.size(), 2u);
    EXPECT_EQ(q.at(0).cmd(), 1);
    EXPECT_EQ(q.at(1).cmd(), 2);
}

TEST(BsUplinkQueue, RemoveAtPastTheEndDoesNothing) {
    Queue q;
    q.removeAt(0);
    EXPECT_TRUE(q.empty());
    push(q, 1);
    q.removeAt(1);
    EXPECT_EQ(q.size(), 1u);
    EXPECT_EQ(q.head()->cmd(), 1);
}
