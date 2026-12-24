// Host-side test for the OC relay queue's dedupe key (#837 item 11).
//
// The queue collapses a re-pushed command onto the one already queued so a
// self-applying settings slider cannot flood it. That is right when the
// payload IS the command, and wrong for PYRO_CONT_TEST / PYRO_FIRE_TEST,
// whose payload is a channel byte: keying on the command id alone rewrote a
// queued test's channel and silently destroyed the earlier request.
//
// These tests pin both halves of the rule — different channels stay separate,
// the same channel still collapses.

#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "cmd_queue_dedupe_policy.h"

namespace
{

// A stand-in for QueuedCommand carrying only what the dedupe key reads.
struct Entry
{
    uint8_t cmd;
    uint8_t sel;   // first payload byte; 0 when there is no payload
};

// Mirrors the enqueue path in setPendingCommandWithConfig(): scan for a
// same-operation entry; an on/off setting's is taken out of the ring
// (cmdQueueRemoveAt, the real one) and the new tap appended, any other's is
// overwritten in place; otherwise append. The ring starts near its end, so
// the removals wrap. Returns the resulting queue, head first, so a test can
// assert what survived and in what order.
std::vector<Entry> enqueueAll(const std::vector<Entry>& requests)
{
    constexpr size_t kDepth = 20;   // CMD_QUEUE_DEPTH
    Entry ring[kDepth] = {};
    const size_t head = kDepth - 3;
    size_t count = 0;
    for (const Entry& e : requests)
    {
        bool merged = false;
        for (size_t i = 0; i < count; i++)
        {
            Entry& slot = ring[(head + i) % kDepth];
            if (cmdQueueSameOperation(slot.cmd, slot.sel, e.cmd, e.sel))
            {
                if (cmdQueueIsOnOffSetting(e.cmd))
                {
                    cmdQueueRemoveAt(ring, head, count, i);
                    break;
                }
                slot = e;
                merged = true;
                break;
            }
        }
        if (!merged) ring[(head + count++) % kDepth] = e;
    }
    std::vector<Entry> q;
    for (size_t i = 0; i < count; i++) q.push_back(ring[(head + i) % kDepth]);
    return q;
}

// A representative non-pyro command: the payload is a whole config struct, so
// latest-wins on the command id is the intended behaviour.
constexpr uint8_t kServoConfig = SERVO_CONFIG_PENDING;

}  // namespace

// ---------------------------------------------------------------------------
// The rule itself
// ---------------------------------------------------------------------------

TEST(CmdQueueDedupePolicy, UnrelatedCommandIdsAreNeverTheSameOperation)
{
    EXPECT_FALSE(cmdQueueSameOperation(kServoConfig, 0, PYRO_CONT_TEST, 1));
    EXPECT_FALSE(cmdQueueSameOperation(PYRO_CONT_TEST, 1, PYRO_FIRE_TEST, 1));
}

TEST(CmdQueueDedupePolicy, NonSelectorCommandsMatchOnIdAlone)
{
    // The payload is the command; a re-push must replace it whatever the
    // bytes happen to be. This is the flood protection and it must not regress.
    EXPECT_TRUE(cmdQueueSameOperation(kServoConfig, 0x11, kServoConfig, 0x77));
}

TEST(CmdQueueDedupePolicy, PyroTestsOnDifferentChannelsAreDistinctOperations)
{
    // The defect: these merged, and channel 1's test ceased to exist.
    EXPECT_FALSE(cmdQueueSameOperation(PYRO_CONT_TEST, 1, PYRO_CONT_TEST, 2));
    EXPECT_FALSE(cmdQueueSameOperation(PYRO_FIRE_TEST, 3, PYRO_FIRE_TEST, 4));
}

TEST(CmdQueueDedupePolicy, PyroTestsOnTheSameChannelStillCollapse)
{
    // Repeat-tapping one channel must not consume extra slots.
    EXPECT_TRUE(cmdQueueSameOperation(PYRO_CONT_TEST, 2, PYRO_CONT_TEST, 2));
    EXPECT_TRUE(cmdQueueSameOperation(PYRO_FIRE_TEST, 4, PYRO_FIRE_TEST, 4));
}

TEST(CmdQueueDedupePolicy, OnlyThePyroTestsAreSelectorKeyed)
{
    EXPECT_TRUE(cmdQueueKeyIncludesSelector(PYRO_CONT_TEST));
    EXPECT_TRUE(cmdQueueKeyIncludesSelector(PYRO_FIRE_TEST));
    EXPECT_FALSE(cmdQueueKeyIncludesSelector(kServoConfig));
    EXPECT_FALSE(cmdQueueKeyIncludesSelector(SERVO_TEST_PENDING));
    EXPECT_FALSE(cmdQueueKeyIncludesSelector(PYRO_CONFIG_PENDING));
}

// ---------------------------------------------------------------------------
// The operator-visible behaviour it exists to protect
// ---------------------------------------------------------------------------

TEST(CmdQueueDedupePolicy, CheckingAllFourContinuityChannelsTestsAllFour)
{
    // The pad workflow: tap each channel's Test Continuity button in turn,
    // faster than the ~1 s a served command sits at the queue head. Before the
    // fix this left a single entry holding channel 4, and channels 1-3 showed
    // "TESTING" (#411) for the full window before reverting to a stale value.
    const std::vector<Entry> q = enqueueAll({
        {PYRO_CONT_TEST, 1},
        {PYRO_CONT_TEST, 2},
        {PYRO_CONT_TEST, 3},
        {PYRO_CONT_TEST, 4},
    });

    ASSERT_EQ(q.size(), 4u);
    for (uint8_t ch = 1; ch <= 4; ch++)
    {
        EXPECT_EQ(q[ch - 1].cmd, PYRO_CONT_TEST);
        EXPECT_EQ(q[ch - 1].sel, ch) << "channel " << (int)ch << " was swallowed";
    }
}

TEST(CmdQueueDedupePolicy, TwoTestFiresOnDifferentChannelsBothSurvive)
{
    // The same collapse applied to PYRO_FIRE_TEST, where it produced exactly
    // one fire — on the second channel — for two distinct requests.
    const std::vector<Entry> q = enqueueAll({
        {PYRO_FIRE_TEST, 1},
        {PYRO_FIRE_TEST, 2},
    });

    ASSERT_EQ(q.size(), 2u);
    EXPECT_EQ(q[0].sel, 1);
    EXPECT_EQ(q[1].sel, 2);
}

TEST(CmdQueueDedupePolicy, RepeatedTapsOnOneChannelStayBounded)
{
    const std::vector<Entry> q = enqueueAll({
        {PYRO_CONT_TEST, 2},
        {PYRO_CONT_TEST, 2},
        {PYRO_CONT_TEST, 2},
    });

    ASSERT_EQ(q.size(), 1u);
    EXPECT_EQ(q[0].sel, 2);
}

TEST(CmdQueueDedupePolicy, ASettingsBurstStillCollapsesToOneSlot)
{
    // Regression guard on the reason the dedupe exists: a slider drag must not
    // occupy more than one slot, and the final value must win.
    const std::vector<Entry> q = enqueueAll({
        {kServoConfig, 10},
        {kServoConfig, 20},
        {kServoConfig, 30},
    });

    ASSERT_EQ(q.size(), 1u);
    EXPECT_EQ(q[0].sel, 30);
}

TEST(CmdQueueDedupePolicy, PyroTestsDoNotDisturbAQueuedSettingsBurst)
{
    // Mixed traffic: a profile sync draining while the operator checks
    // continuity. Each config command keeps its single slot; each channel
    // gets its own.
    const std::vector<Entry> q = enqueueAll({
        {kServoConfig, 10},
        {PYRO_CONT_TEST, 1},
        {kServoConfig, 20},
        {PYRO_CONT_TEST, 2},
        {SERVO_TEST_PENDING, 5},
    });

    ASSERT_EQ(q.size(), 4u);
    EXPECT_EQ(q[0].cmd, kServoConfig);
    EXPECT_EQ(q[0].sel, 20);          // latest wins, position preserved
    EXPECT_EQ(q[1].cmd, PYRO_CONT_TEST);
    EXPECT_EQ(q[1].sel, 1);
    EXPECT_EQ(q[2].cmd, PYRO_CONT_TEST);
    EXPECT_EQ(q[2].sel, 2);
    EXPECT_EQ(q[3].cmd, SERVO_TEST_PENDING);
}

// ---------------------------------------------------------------------------
// #1708: the two halves of an on/off setting are one operation
// ---------------------------------------------------------------------------
//
// Keyed on the command id alone, a later DISABLE replaced an earlier queued
// DISABLE in that earlier slot, ahead of the ENABLE queued between them; the
// FC applied the commands in queue order and ended on the operator's earlier
// choice, saved to its NVS, while the OC's readback showed the last one.

namespace
{
// What the FC ends up with: the last of the queued commands of one setting,
// applied in queue order.
uint8_t lastOf(const std::vector<Entry>& q, uint8_t on, uint8_t off)
{
    uint8_t last = 0;
    for (const Entry& e : q)
    {
        if (e.cmd == on || e.cmd == off) last = e.cmd;
    }
    return last;
}
}  // namespace

TEST(CmdQueueDedupePolicy, OffOnOffWithTheRailOffDeliversOff)
{
    // The review's rail-off case: the queue holds, three taps.
    const std::vector<Entry> q = enqueueAll({
        {SERVO_CTRL_DISABLE, 0},
        {SERVO_CTRL_ENABLE, 0},
        {SERVO_CTRL_DISABLE, 0},
    });
    ASSERT_EQ(q.size(), 1u);
    EXPECT_EQ(q[0].cmd, SERVO_CTRL_DISABLE);
}

TEST(CmdQueueDedupePolicy, OnOffOnOffDeliversOffAndOnOffOnDeliversOn)
{
    EXPECT_EQ(lastOf(enqueueAll({{SERVO_CTRL_ENABLE, 0}, {SERVO_CTRL_DISABLE, 0},
                                 {SERVO_CTRL_ENABLE, 0}, {SERVO_CTRL_DISABLE, 0}}),
                     SERVO_CTRL_ENABLE, SERVO_CTRL_DISABLE),
              SERVO_CTRL_DISABLE);
    EXPECT_EQ(lastOf(enqueueAll({{SERVO_CTRL_ENABLE, 0}, {SERVO_CTRL_DISABLE, 0},
                                 {SERVO_CTRL_ENABLE, 0}}),
                     SERVO_CTRL_ENABLE, SERVO_CTRL_DISABLE),
              SERVO_CTRL_ENABLE);
}

TEST(CmdQueueDedupePolicy, EveryOnOffSettingFollowsTheLastTapInEveryOrder)
{
    // Every sequence of up to five taps, for each of the four settings, with
    // other traffic around them: the FC ends on the last tap.
    const uint8_t pairs[4][2] = {
        {SERVO_CTRL_ENABLE, SERVO_CTRL_DISABLE},
        {GAIN_SCHED_ENABLE, GAIN_SCHED_DISABLE},
        {FLIGHT_STABILIZATION_ENABLE, FLIGHT_STABILIZATION_DISABLE},
        {CAMERA_START, CAMERA_STOP},
    };
    for (const auto& pr : pairs)
    {
        for (int n = 1; n <= 5; ++n)
        {
            for (int bits = 0; bits < (1 << n); ++bits)
            {
                std::vector<Entry> taps = {{kServoConfig, 1}};
                uint8_t want = 0;
                for (int i = 0; i < n; ++i)
                {
                    want = ((bits >> i) & 1) ? pr[0] : pr[1];
                    if (i == n - 1) taps.push_back({PID_CONFIG_PENDING, 0});   // traffic before the last tap
                    taps.push_back({want, 0});
                }
                const std::vector<Entry> q = enqueueAll(taps);
                EXPECT_EQ(lastOf(q, pr[0], pr[1]), want)
                    << "pair 0x" << std::hex << (int)pr[0] << " taps " << bits << " n " << std::dec << n;
                int of_pair = 0;
                for (const Entry& e : q) of_pair += (e.cmd == pr[0] || e.cmd == pr[1]);
                EXPECT_EQ(of_pair, 1) << "one slot per setting";
                EXPECT_EQ(q.back().cmd, want) << "the last tap goes last";
            }
        }
    }
}

TEST(CmdQueueDedupePolicy, TheSettingsStayApart)
{
    // Roll control and flight stabilization are different settings: one never replaces
    // the other.
    const std::vector<Entry> q = enqueueAll({
        {SERVO_CTRL_DISABLE, 0},
        {FLIGHT_STABILIZATION_ENABLE, 0},
        {GAIN_SCHED_DISABLE, 0},
        {CAMERA_START, 0},
        {SERVO_CTRL_ENABLE, 0},
    });
    ASSERT_EQ(q.size(), 4u);
    EXPECT_EQ(q[0].cmd, FLIGHT_STABILIZATION_ENABLE);
    EXPECT_EQ(q[1].cmd, GAIN_SCHED_DISABLE);
    EXPECT_EQ(q[2].cmd, CAMERA_START);
    EXPECT_EQ(q[3].cmd, SERVO_CTRL_ENABLE);   // the last roll tap, as the newest command
}

TEST(CmdQueueDedupePolicy, AFlightStabilizationTapAfterAFlightStabilizationConfigRunsAfterIt)
{
    // FLIGHT_STABILIZATION_CONFIG (cmd 65) carries an enable byte too. Taps OFF, ON, then
    // the config sent with flight stabilization on, then OFF: left in its first slot the
    // last tap would run before the config, and the FC would end with
    // flight stabilization on.
    const std::vector<Entry> q = enqueueAll({
        {FLIGHT_STABILIZATION_DISABLE, 0},
        {FLIGHT_STABILIZATION_ENABLE, 0},
        {FLIGHT_STABILIZATION_CONFIG_PENDING, 1},
        {FLIGHT_STABILIZATION_DISABLE, 0},
    });
    ASSERT_EQ(q.size(), 2u);
    EXPECT_EQ(q[0].cmd, FLIGHT_STABILIZATION_CONFIG_PENDING);
    EXPECT_EQ(q[1].cmd, FLIGHT_STABILIZATION_DISABLE);
}

TEST(CmdQueueDedupePolicy, RemovingAnEntryKeepsTheRestInOrderAcrossTheWrap)
{
    Entry ring[5] = {};
    const size_t head = 3;
    size_t count = 0;
    for (uint8_t c = 1; c <= 4; c++) ring[(head + count++) % 5] = {c, 0};   // slots 3, 4, 0, 1
    cmdQueueRemoveAt(ring, head, count, 1);                                // take out 2
    ASSERT_EQ(count, 3u);
    EXPECT_EQ(ring[(head + 0) % 5].cmd, 1);
    EXPECT_EQ(ring[(head + 1) % 5].cmd, 3);
    EXPECT_EQ(ring[(head + 2) % 5].cmd, 4);
    cmdQueueRemoveAt(ring, head, count, 2);                                // the last
    ASSERT_EQ(count, 2u);
    EXPECT_EQ(ring[(head + 1) % 5].cmd, 3);
    cmdQueueRemoveAt(ring, head, count, 5);                                // past the end: nothing
    EXPECT_EQ(count, 2u);
}

TEST(CmdQueueDedupePolicy, OnlyTheFourSettingsArePaired)
{
    EXPECT_EQ(cmdQueueOperationId(SERVO_CTRL_DISABLE), SERVO_CTRL_ENABLE);
    EXPECT_EQ(cmdQueueOperationId(GAIN_SCHED_DISABLE), GAIN_SCHED_ENABLE);
    EXPECT_EQ(cmdQueueOperationId(FLIGHT_STABILIZATION_DISABLE), FLIGHT_STABILIZATION_ENABLE);
    EXPECT_EQ(cmdQueueOperationId(CAMERA_STOP), CAMERA_START);
    for (uint8_t c : {SERVO_CTRL_ENABLE, GAIN_SCHED_ENABLE, FLIGHT_STABILIZATION_ENABLE, CAMERA_START})
        EXPECT_EQ(cmdQueueOperationId(c), c);
    for (uint8_t c : {SERVO_CTRL_ENABLE, SERVO_CTRL_DISABLE, GAIN_SCHED_ENABLE, GAIN_SCHED_DISABLE,
                      FLIGHT_STABILIZATION_ENABLE, FLIGHT_STABILIZATION_DISABLE, CAMERA_START, CAMERA_STOP})
        EXPECT_TRUE(cmdQueueIsOnOffSetting(c)) << std::hex << (int)c;
    for (uint8_t c : {kServoConfig, PID_CONFIG_PENDING, FLIGHT_STABILIZATION_CONFIG_PENDING, PYRO_CONT_TEST,
                      SIM_START_CMD, SIM_STOP_CMD, GROUND_TEST_STOP, SERVO_TEST_STOP})
        EXPECT_FALSE(cmdQueueIsOnOffSetting(c)) << std::hex << (int)c;
    // A sequence's start and stop stay two operations: the start is a
    // one-shot that moves hardware, and a stop must reach the run under way.
    EXPECT_FALSE(cmdQueueSameOperation(SIM_START_CMD, 0, SIM_STOP_CMD, 0));
    EXPECT_FALSE(cmdQueueSameOperation(GROUND_TEST_START, 0, GROUND_TEST_STOP, 0));
    EXPECT_FALSE(cmdQueueSameOperation(SERVO_TEST_PENDING, 0, SERVO_TEST_STOP, 0));
    EXPECT_FALSE(cmdQueueSameOperation(SERVO_REPLAY_PENDING, 0, SERVO_REPLAY_STOP, 0));
    EXPECT_FALSE(cmdQueueSameOperation(MAG_CAL_START, 0, MAG_CAL_ABORT, 0));
    // And no pair touches a one-shot or a front-priority command.
    for (uint8_t c : {SERVO_CTRL_ENABLE, SERVO_CTRL_DISABLE, GAIN_SCHED_ENABLE, GAIN_SCHED_DISABLE,
                      FLIGHT_STABILIZATION_ENABLE, FLIGHT_STABILIZATION_DISABLE, CAMERA_START, CAMERA_STOP})
        EXPECT_FALSE(cmdIsOneShotActuating(c)) << std::hex << (int)c;
}

TEST(CmdQueueDedupePolicy, AStopTappedDuringAStartSequenceIsKept)
{
    // The sim's start and stop keep their own slots, in order.
    const std::vector<Entry> q = enqueueAll({
        {SIM_START_CMD, 0},
        {SIM_STOP_CMD, 0},
    });
    ASSERT_EQ(q.size(), 2u);
    EXPECT_EQ(q[0].cmd, SIM_START_CMD);
    EXPECT_EQ(q[1].cmd, SIM_STOP_CMD);
}
