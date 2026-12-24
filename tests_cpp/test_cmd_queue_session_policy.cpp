// Host-side test for the OC relay queue's FC-session retirement (#1105).
//
// The queue and its serving slot outlive the FC. An FC reset inside a
// command's repeat window freezes the slot on that command, and a one-shot
// still waiting behind another command's window is the same hazard one step
// earlier. When the FC reports a boot, one-shot actuating commands are
// retired from both; everything else (a config sync queued across power-on)
// keeps its place and order.
//
// The queue also outlives the moment a one-shot was meant for: it moves only
// on FC polls, so a test fire waits in it while the FC hangs or the OC streams a
// file. A pyro test that is too old (PyroTestAgePolicy.h) and a start that stood
// still there (start_command_age_policy.h) are retired from both without a boot.
//
// The ring compaction is the policy, so these drive the real template with a
// stand-in QueuedCommand, including the wrap-around cases.

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <vector>

#include "cmd_queue_session_policy.h"

namespace
{

// Stand-in for main.cpp's QueuedCommand: the members the policy reads.
struct Entry
{
    uint8_t cmd;
    uint8_t cfg_type;
    uint8_t cfg_len;
    uint8_t cfg[4];
    uint32_t arrived_ms = 0;
};

constexpr size_t kDepth = 8;

Entry cmdOnly(uint8_t cmd)
{
    return Entry{cmd, 0, 0, {0, 0, 0, 0}};
}

Entry withChannel(uint8_t cmd, uint8_t ch)
{
    return Entry{cmd, cmd, 1, {ch, 0, 0, 0}};
}

Entry arrivedAt(Entry e, uint32_t ms)
{
    e.arrived_ms = ms;
    return e;
}

// Fill ring[head..] FIFO-style, wrapping, the way setPendingCommandWithConfig
// appends. Returns count.
size_t load(Entry (&ring)[kDepth], size_t head, const std::vector<Entry>& entries)
{
    for (size_t i = 0; i < entries.size(); i++)
    {
        ring[(head + i) % kDepth] = entries[i];
    }
    return entries.size();
}

std::vector<uint8_t> cmdsInOrder(const Entry (&ring)[kDepth], size_t head, size_t count)
{
    std::vector<uint8_t> out;
    for (size_t i = 0; i < count; i++)
    {
        out.push_back(ring[(head + i) % kDepth].cmd);
    }
    return out;
}

TEST(CmdQueueSessionPolicy, ServingSlotRule)
{
    EXPECT_TRUE(cmdQueueRetireServingOnFcBoot(PYRO_FIRE_TEST));
    EXPECT_TRUE(cmdQueueRetireServingOnFcBoot(PYRO_CONT_TEST));
    EXPECT_TRUE(cmdQueueRetireServingOnFcBoot(SERVO_TEST_PENDING));
    EXPECT_FALSE(cmdQueueRetireServingOnFcBoot(0));                     // idle slot
    EXPECT_FALSE(cmdQueueRetireServingOnFcBoot(SERVO_CONFIG_PENDING));  // a sync in flight
    EXPECT_FALSE(cmdQueueRetireServingOnFcBoot(CAMERA_START));
}

TEST(CmdQueueSessionPolicy, EmptyQueueIsANoop)
{
    Entry ring[kDepth] = {};
    size_t count = 0;
    CmdQueueRetired out[kDepth];
    EXPECT_EQ(cmdQueueRetireOneShots(ring, 0, count, out, kDepth), 0u);
    EXPECT_EQ(count, 0u);
}

TEST(CmdQueueSessionPolicy, ConfigSyncIsUntouched)
{
    // The connect-time profile sync must drain across the boundary as before.
    Entry ring[kDepth] = {};
    size_t count = load(ring, 0, {cmdOnly(SERVO_CONFIG_PENDING), cmdOnly(PID_CONFIG_PENDING),
                                  cmdOnly(ROLL_PROFILE_PENDING), cmdOnly(CAMERA_START)});
    CmdQueueRetired out[kDepth];
    EXPECT_EQ(cmdQueueRetireOneShots(ring, 0, count, out, kDepth), 0u);
    EXPECT_EQ(count, 4u);
    EXPECT_EQ(cmdsInOrder(ring, 0, count),
              (std::vector<uint8_t>{SERVO_CONFIG_PENDING, PID_CONFIG_PENDING,
                                    ROLL_PROFILE_PENDING, CAMERA_START}));
}

TEST(CmdQueueSessionPolicy, FireTestAtTheFrontIsRetiredAndTheSyncKeepsItsOrder)
{
    // The pyro tests front-queue; a fire tapped just before the FC reset sits
    // ahead of a sync that must survive.
    Entry ring[kDepth] = {};
    size_t count = load(ring, 0, {withChannel(PYRO_FIRE_TEST, 2), cmdOnly(SERVO_CONFIG_PENDING),
                                  cmdOnly(PID_CONFIG_PENDING)});
    CmdQueueRetired out[kDepth];
    EXPECT_EQ(cmdQueueRetireOneShots(ring, 0, count, out, kDepth), 1u);
    EXPECT_EQ(count, 2u);
    EXPECT_EQ(cmdsInOrder(ring, 0, count),
              (std::vector<uint8_t>{SERVO_CONFIG_PENDING, PID_CONFIG_PENDING}));
    EXPECT_EQ(out[0].cmd, PYRO_FIRE_TEST);
    EXPECT_EQ(out[0].sel, 2u);
}

TEST(CmdQueueSessionPolicy, InterleavedOneShotsAreRetiredInOrder)
{
    Entry ring[kDepth] = {};
    size_t count = load(ring, 0, {cmdOnly(SERVO_CONFIG_PENDING), withChannel(PYRO_CONT_TEST, 1),
                                  cmdOnly(PID_CONFIG_PENDING), withChannel(PYRO_FIRE_TEST, 3),
                                  cmdOnly(SERVO_TEST_PENDING), cmdOnly(CAMERA_STOP)});
    CmdQueueRetired out[kDepth];
    EXPECT_EQ(cmdQueueRetireOneShots(ring, 0, count, out, kDepth), 3u);
    EXPECT_EQ(count, 3u);
    EXPECT_EQ(cmdsInOrder(ring, 0, count),
              (std::vector<uint8_t>{SERVO_CONFIG_PENDING, PID_CONFIG_PENDING, CAMERA_STOP}));
    EXPECT_EQ(out[0].cmd, PYRO_CONT_TEST);
    EXPECT_EQ(out[0].sel, 1u);
    EXPECT_EQ(out[1].cmd, PYRO_FIRE_TEST);
    EXPECT_EQ(out[1].sel, 3u);
    EXPECT_EQ(out[2].cmd, SERVO_TEST_PENDING);
    EXPECT_EQ(out[2].sel, 0u) << "no payload -> selector 0";
}

TEST(CmdQueueSessionPolicy, WrapAroundCompactsInPlace)
{
    // head near the end of the ring so the live entries straddle the wrap.
    Entry ring[kDepth] = {};
    const size_t head = kDepth - 2;   // slots 6, 7, 0, 1, 2
    size_t count = load(ring, head, {withChannel(PYRO_FIRE_TEST, 4), cmdOnly(SERVO_CONFIG_PENDING),
                                     cmdOnly(GROUND_TEST_START), cmdOnly(PID_CONFIG_PENDING),
                                     cmdOnly(SIM_START_CMD)});
    CmdQueueRetired out[kDepth];
    EXPECT_EQ(cmdQueueRetireOneShots(ring, head, count, out, kDepth), 3u);
    EXPECT_EQ(count, 2u);
    // Survivors are contiguous from the SAME head, across the wrap.
    EXPECT_EQ(cmdsInOrder(ring, head, count),
              (std::vector<uint8_t>{SERVO_CONFIG_PENDING, PID_CONFIG_PENDING}));
    EXPECT_EQ(ring[head].cmd, SERVO_CONFIG_PENDING);
    EXPECT_EQ(ring[(head + 1) % kDepth].cmd, PID_CONFIG_PENDING);
}

TEST(CmdQueueSessionPolicy, AllOneShotsLeavesTheQueueEmpty)
{
    Entry ring[kDepth] = {};
    size_t count = load(ring, 3, {withChannel(PYRO_CONT_TEST, 1), withChannel(PYRO_CONT_TEST, 2),
                                  withChannel(PYRO_CONT_TEST, 3), withChannel(PYRO_CONT_TEST, 4)});
    CmdQueueRetired out[kDepth];
    EXPECT_EQ(cmdQueueRetireOneShots(ring, 3, count, out, kDepth), 4u);
    EXPECT_EQ(count, 0u);
    for (size_t i = 0; i < 4; i++)
    {
        EXPECT_EQ(out[i].cmd, PYRO_CONT_TEST);
        EXPECT_EQ(out[i].sel, i + 1);
    }
}

TEST(CmdQueueSessionPolicy, RecordCapIsHonouredButTheCountIsNot)
{
    Entry ring[kDepth] = {};
    size_t count = load(ring, 0, {withChannel(PYRO_FIRE_TEST, 1), withChannel(PYRO_FIRE_TEST, 2),
                                  withChannel(PYRO_FIRE_TEST, 3)});
    CmdQueueRetired out[1] = {{0xFF, 0xFF}};
    EXPECT_EQ(cmdQueueRetireOneShots(ring, 0, count, out, 1), 3u);
    EXPECT_EQ(count, 0u);
    EXPECT_EQ(out[0].sel, 1u) << "only the first fits";
    // A null record buffer is allowed.
    count = load(ring, 0, {withChannel(PYRO_FIRE_TEST, 1), cmdOnly(SERVO_CONFIG_PENDING)});
    EXPECT_EQ(cmdQueueRetireOneShots(ring, 0, count, nullptr, 0), 1u);
    EXPECT_EQ(count, 1u);
    EXPECT_EQ(ring[0].cmd, SERVO_CONFIG_PENDING);
}

// ---- a one-shot the FC did not take in time --------------------------------

// The FC has just polled: only a pyro test's own age counts.
size_t retireOldPyroTests(Entry (&ring)[kDepth], size_t head, size_t& count, uint32_t now_ms,
                          CmdQueueRetired* out, size_t out_cap)
{
    return cmdQueueRetireLate(ring, head, count, now_ms, /*last_answer_ms=*/now_ms, out, out_cap);
}

TEST(CmdQueueStalePyroTests, AFireTheHungFcNeverCameForIsRetired)
{
    // The operator taps FIRE at 10.000 s. The FC has just stopped polling.
    Entry ring[kDepth] = {};
    size_t count = load(ring, 0, {arrivedAt(withChannel(PYRO_FIRE_TEST, 2), 10000)});
    CmdQueueRetired out[kDepth];
    // At the limit it may still be served ...
    EXPECT_EQ(retireOldPyroTests(ring, 0, count, 10000 + PyroTestAgePolicy::kMaxAgeMs,
                                 out, kDepth), 0u);
    EXPECT_EQ(count, 1u);
    // ... and a millisecond later it is gone, long before the FC is back.
    EXPECT_EQ(retireOldPyroTests(ring, 0, count, 10001 + PyroTestAgePolicy::kMaxAgeMs,
                                 out, kDepth), 1u);
    EXPECT_EQ(count, 0u);
    EXPECT_EQ(out[0].cmd, PYRO_FIRE_TEST);
    EXPECT_EQ(out[0].sel, 2u);
}

TEST(CmdQueueStalePyroTests, OnlyTheOldOnesGoAndTheRestKeepsItsOrder)
{
    // A profile sync that has waited for minutes stays, and so does a one-shot
    // that is not a pyro test while the queue moves. A pyro test that has just
    // come in stays too.
    Entry ring[kDepth] = {};
    size_t count = load(ring, 0, {arrivedAt(withChannel(PYRO_FIRE_TEST, 1), 1000),
                                  arrivedAt(withChannel(PYRO_CONT_TEST, 3), 1000),
                                  arrivedAt(withChannel(PYRO_CONT_TEST, 4), 99000),
                                  arrivedAt(cmdOnly(SERVO_CONFIG_PENDING), 500),
                                  arrivedAt(cmdOnly(SERVO_TEST_PENDING), 500),
                                  arrivedAt(cmdOnly(PID_CONFIG_PENDING), 600)});
    CmdQueueRetired out[kDepth];
    EXPECT_EQ(retireOldPyroTests(ring, 0, count, 100000, out, kDepth), 2u);
    EXPECT_EQ(count, 4u);
    EXPECT_EQ(cmdsInOrder(ring, 0, count),
              (std::vector<uint8_t>{PYRO_CONT_TEST, SERVO_CONFIG_PENDING, SERVO_TEST_PENDING,
                                    PID_CONFIG_PENDING}));
    EXPECT_EQ(ring[0].cfg[0], 4u);
    EXPECT_EQ(ring[0].arrived_ms, 99000u) << "the stamp moves with its entry";
    EXPECT_EQ(out[0].cmd, PYRO_FIRE_TEST);
    EXPECT_EQ(out[1].cmd, PYRO_CONT_TEST);
    EXPECT_EQ(out[1].sel, 3u);
}

TEST(CmdQueueStalePyroTests, FourContinuityTestsInARowAllGetTheirTurn)
{
    // Tapped within a second; the FC takes one a second. The last is served
    // about 4.5 s after its tap, past the limit of a fire.
    Entry ring[kDepth] = {};
    size_t head = 0;
    size_t count = load(ring, head, {arrivedAt(withChannel(PYRO_CONT_TEST, 1), 1000),
                                     arrivedAt(withChannel(PYRO_CONT_TEST, 2), 1300),
                                     arrivedAt(withChannel(PYRO_CONT_TEST, 3), 1600),
                                     arrivedAt(withChannel(PYRO_CONT_TEST, 4), 1900)});
    for (uint32_t now = 2000; count > 0; now += 1100)
    {
        ASSERT_EQ(retireOldPyroTests(ring, head, count, now, nullptr, 0), 0u) << now;
        head = (head + 1) % kDepth;   // served
        count--;
    }
}

TEST(CmdQueueStalePyroTests, WorksAcrossTheRingWrapAndTheClockWrap)
{
    // millis() starts over between the arrivals and now.
    const uint32_t before_wrap = 0xFFFFFFFFu - 500u;
    Entry ring[kDepth] = {};
    const size_t head = kDepth - 1;   // slots 7, 0, 1
    size_t count = load(ring, head, {arrivedAt(withChannel(PYRO_FIRE_TEST, 1), before_wrap),
                                     arrivedAt(cmdOnly(PID_CONFIG_PENDING), before_wrap),
                                     arrivedAt(withChannel(PYRO_FIRE_TEST, 2), 1400)});
    EXPECT_EQ(retireOldPyroTests(ring, head, count, 1000 + 400, nullptr, 0), 0u)
        << "1.9 s old is not too old";
    EXPECT_EQ(retireOldPyroTests(ring, head, count, 1600, nullptr, 0), 1u);
    EXPECT_EQ(cmdsInOrder(ring, head, count),
              (std::vector<uint8_t>{PID_CONFIG_PENDING, PYRO_FIRE_TEST}));
    EXPECT_EQ(ring[(head + 1) % kDepth].cfg[0], 2u);
}

TEST(CmdQueueStuckStarts, AStartQueuedBeforeADownloadIsNotServedAfterIt)
{
    // The app has just connected, and its settings are still going out. The
    // operator starts a simulation, and then downloads a file. The last answer
    // before the file is at 10.000 s, and the loop comes back at 100.000 s.
    Entry ring[kDepth] = {};
    const size_t head = kDepth - 2;   // wraps
    size_t count = load(ring, head, {arrivedAt(cmdOnly(PID_CONFIG_PENDING), 5000),
                                     arrivedAt(cmdOnly(SERVO_TEST_PENDING), 8000),
                                     arrivedAt(cmdOnly(SERVO_TEST_STOP), 8500),
                                     arrivedAt(cmdOnly(SIM_CONFIG_PENDING), 9000),
                                     arrivedAt(cmdOnly(SIM_START_CMD), 9300),
                                     arrivedAt(withChannel(PYRO_CONT_TEST, 2), 99900),
                                     arrivedAt(cmdOnly(GROUND_TEST_START), 99950)});
    CmdQueueRetired out[kDepth];
    EXPECT_EQ(cmdQueueRetireLate(ring, head, count, 100000, 10000, out, kDepth), 2u);
    EXPECT_EQ(out[0].cmd, SERVO_TEST_PENDING);
    EXPECT_EQ(out[1].cmd, SIM_START_CMD);
    // The setting, the stop and the config stay, and so do the two that came in
    // during the last 100 ms of the file.
    EXPECT_EQ(cmdsInOrder(ring, head, count),
              (std::vector<uint8_t>{PID_CONFIG_PENDING, SERVO_TEST_STOP, SIM_CONFIG_PENDING,
                                    PYRO_CONT_TEST, GROUND_TEST_START}));
}

TEST(CmdQueueStuckStarts, AStartWaitsItsTurnWhileTheQueueMoves)
{
    // Seven settings ahead of it, a second each, and an answer every 250 ms.
    Entry ring[kDepth] = {};
    size_t head = 0;
    std::vector<Entry> sync(kDepth - 1, arrivedAt(cmdOnly(SERVO_CONFIG_PENDING), 1000));
    sync.push_back(arrivedAt(cmdOnly(SERVO_TEST_PENDING), 1500));
    size_t count = load(ring, head, sync);
    for (uint32_t now = 1750; count > 1; now += 250)
    {
        ASSERT_EQ(cmdQueueRetireLate(ring, head, count, now, now - 250, nullptr, 0), 0u) << now;
        if ((now - 1750) % 1000 == 750)
        {
            head = (head + 1) % kDepth;   // served
            count--;
        }
    }
    EXPECT_EQ(cmdsInOrder(ring, head, count), (std::vector<uint8_t>{SERVO_TEST_PENDING}));
}

TEST(CmdQueueStuckStarts, TheServingSlotGoesByTheSameRule)
{
    // main.cpp asks it for the slot and for the staged answer.
    EXPECT_FALSE(cmdTooLateForFc(SERVO_TEST_PENDING, 90000, 250));
    EXPECT_TRUE(cmdTooLateForFc(SERVO_TEST_PENDING, 90000, 90000));
    EXPECT_FALSE(cmdTooLateForFc(SERVO_TEST_STOP, 90000, 90000));
    // A pyro test goes by its age even while the FC polls.
    EXPECT_TRUE(cmdTooLateForFc(PYRO_FIRE_TEST, PyroTestAgePolicy::kMaxAgeMs + 1, 0));
    EXPECT_FALSE(cmdTooLateForFc(0, UINT32_MAX, UINT32_MAX)) << "an empty slot";
}

}  // namespace

// ---------------------------------------------------------------------------
// #1149 item 1 — priority commands must stay FIFO among THEMSELVES.
//
// PYRO_CONT_TEST / PYRO_FIRE_TEST jump the queue so they precede the app's
// ~13-command profile sync. The old insert did an unconditional push-front,
// which made them a STACK: two tests enqueued before the first was served were
// delivered newest-first, reversing the operator's channel order and letting a
// FIRE overtake a CONT test they tapped earlier. Since #837 item 11 the dedupe
// key includes the channel byte, so per-channel tests each take a slot instead
// of collapsing into one — which is what made the reversal reachable.
//
// This models the ring arithmetic the OC uses, so the wrap cases are covered.
// ---------------------------------------------------------------------------

namespace {

constexpr size_t kFrontDepth = 20;

struct MiniEntry { uint8_t cmd = 0; uint8_t tag = 0; };

struct MiniQueue {
    MiniEntry ring[kFrontDepth];
    size_t head = 0;
    size_t count = 0;

    void push(uint8_t cmd, uint8_t tag) {
        MiniEntry e{cmd, tag};
        if (cmdIsFrontPriority(cmd)) {
            size_t front_run = 0;
            while (front_run < count && cmdIsFrontPriority(ring[(head + front_run) % kFrontDepth].cmd)) {
                front_run++;
            }
            for (size_t i = count; i > front_run; --i) {
                ring[(head + i) % kFrontDepth] = ring[(head + i - 1) % kFrontDepth];
            }
            ring[(head + front_run) % kFrontDepth] = e;
        } else {
            ring[(head + count) % kFrontDepth] = e;
        }
        count++;
    }
    MiniEntry pop() {
        MiniEntry e = ring[head];
        head = (head + 1) % kFrontDepth;
        count--;
        return e;
    }
};

}  // namespace

TEST(CmdQueueFrontOrder, PriorityCommandsKeepTheOperatorsOrder) {
    MiniQueue q;
    q.push(PYRO_CONT_TEST, 1);   // operator taps channel 1 first
    q.push(PYRO_CONT_TEST, 2);
    q.push(PYRO_CONT_TEST, 3);
    EXPECT_EQ(q.pop().tag, 1) << "the first tap must be delivered first";
    EXPECT_EQ(q.pop().tag, 2);
    EXPECT_EQ(q.pop().tag, 3);
}

TEST(CmdQueueFrontOrder, AFireDoesNotOvertakeAnEarlierContTest) {
    MiniQueue q;
    q.push(PYRO_CONT_TEST, 10);
    q.push(PYRO_FIRE_TEST, 11);
    EXPECT_EQ(q.pop().cmd, PYRO_CONT_TEST);
    EXPECT_EQ(q.pop().cmd, PYRO_FIRE_TEST);
}

TEST(CmdQueueFrontOrder, PriorityStillPrecedesTheProfileSync) {
    MiniQueue q;
    for (uint8_t i = 0; i < 5; ++i) q.push(0x40 + i, i);   // ordinary sync burst
    q.push(PYRO_CONT_TEST, 99);
    EXPECT_EQ(q.pop().tag, 99) << "a priority command must still jump the queue";
    EXPECT_EQ(q.pop().tag, 0)  << "and the sync burst must keep its own order";
    EXPECT_EQ(q.pop().tag, 1);
}

TEST(CmdQueueFrontOrder, OrdinaryCommandsAreUntouchedByAFrontInsert) {
    MiniQueue q;
    for (uint8_t i = 0; i < 6; ++i) q.push(0x50 + i, i);
    q.push(PYRO_FIRE_TEST, 200);
    (void)q.pop();                       // the priority one
    for (uint8_t i = 0; i < 6; ++i) {
        EXPECT_EQ(q.pop().tag, i) << "the shift corrupted the ordinary tail at " << (int)i;
    }
}

TEST(CmdQueueFrontOrder, SurvivesRingWrap) {
    MiniQueue q;
    // Drive head deep into the ring so the insert and the shift both wrap.
    for (uint8_t i = 0; i < 18; ++i) q.push(0x60, i);
    for (uint8_t i = 0; i < 18; ++i) (void)q.pop();
    ASSERT_EQ(q.count, 0u);

    q.push(0x61, 1);
    q.push(0x61, 2);
    q.push(PYRO_CONT_TEST, 7);
    q.push(PYRO_CONT_TEST, 8);
    EXPECT_EQ(q.pop().tag, 7);
    EXPECT_EQ(q.pop().tag, 8);
    EXPECT_EQ(q.pop().tag, 1);
    EXPECT_EQ(q.pop().tag, 2);
}
