// Who fires when (pyro_sequence_policy.h; Beetle V3 review,
// design-review-2026-12-01, items 1 and 21; owner rule 2026-12-02: an air
// start is never staggered).
//
// The load-bearing rows, on the FC's own settle, pulse and gap (config.h via
// pyro_timing_fc.cpp):
//   - the channels fire in groups, one group at a time: a recovery channel
//     alone, the ascent channels met on one pass together;
//   - a group's channels raise FIRE on the same pass and drop it on the same
//     pass, whatever the loop period and the #1760 snapshot wait;
//   - no two groups' FIREs are ever high together;
//   - ARM is up at least the settle before every FIRE rises, and drops only
//     on a pass where every FIRE is low;
//   - the next group's settle starts at least the gap after the last pulse
//     ended, so it finds the OC's consent back up after a fault trip;
//   - a channel whose trigger is met is queued, never dropped: every one fires
//     exactly once, earliest-queued first, channel order on a tie;
//   - a lone group starts on the pass its trigger is met, as before.
//
// Seq below steps the channels the way main.cpp's servicePyroChannels does,
// in its order: the settle verdicts (groupMayFire), then triggers (Idle ->
// Queued), each channel's settle -> pulse and pulse -> Done, then the bus
// (dispatch), then ARM from the channels.

#include <gtest/gtest.h>

#include <vector>

#include "pyro_sequence_policy.h"

uint32_t fcPyroArmSettleMs();      // pyro_timing_fc.cpp
uint32_t fcPyroFireDurationMs();
uint32_t fcPyroPulseGapMs();

using namespace PyroSequence;

namespace {
constexpr uint32_t kNever = 0xFFFFFFFFu;

struct Pulse
{
    int      ch;
    int      group;      // the dispatch that started it
    uint32_t arm_up;     // the pass its settle started (ARM demanded from here)
    uint32_t fire_up;    // FIRE high
    uint32_t fire_down;  // FIRE low
};

struct Seq
{
    uint32_t settle = fcPyroArmSettleMs();
    uint32_t pulse  = fcPyroFireDurationMs();
    uint32_t gap    = fcPyroPulseGapMs();
    // #1760: the pulse also waits for the edge snapshot to reach the OC.
    // Per channel, so a test can hold one channel of a group back.
    uint32_t edge_wait[4] = {};

    bool     ascent[4]      = {};   // staging / air start (time after launch or burnout)
    ChState  st[4]          = { ChState::Idle, ChState::Idle, ChState::Idle, ChState::Idle };
    uint32_t phase_start[4] = {};
    uint32_t queued_ms[4]   = {};
    Bus      bus;
    bool     fire[4]        = {};
    bool     arm            = false;

    std::vector<Pulse> pulses;
    int      open_pulse[4]  = { -1, -1, -1, -1 };
    int      groups         = 0;
    // Invariant breaks seen while stepping.
    int      two_groups     = 0;   // passes with FIREs of two groups high
    int      fire_no_arm    = 0;   // passes with a FIRE high and ARM low
    int      arm_dropped_on_fire = 0;

    void setEdgeWait(uint32_t ms)
    {
        for (uint32_t& w : edge_wait) w = ms;
    }

    void pass(uint32_t now, const uint32_t trigger_at[4])
    {
        bool may[4] = {};
        for (int i = 0; i < 4; ++i)
            may[i] = st[i] == ChState::ArmSettle && now - phase_start[i] >= settle &&
                     now - phase_start[i] >= edge_wait[i];
        const bool group_fires = groupMayFire(st, may);

        for (int i = 0; i < 4; ++i)
        {
            if (st[i] == ChState::Idle && trigger_at[i] != kNever &&
                (int32_t)(now - trigger_at[i]) >= 0)
            {
                st[i]        = ChState::Queued;
                queued_ms[i] = now;
            }
            if (st[i] == ChState::ArmSettle && group_fires)
            {
                fire[i]        = true;
                st[i]          = ChState::Firing;
                phase_start[i] = now;
                pulses[open_pulse[i]].fire_up = now;
            }
            if (st[i] == ChState::Firing && now - phase_start[i] >= pulse)
            {
                fire[i]        = false;
                st[i]          = ChState::Done;
                pulses[open_pulse[i]].fire_down = now;
                pulseEnded(bus, now);
            }
        }
        const uint8_t group = dispatch(st, queued_ms, ascent, bus, now, gap);
        if (group != 0) groups++;
        for (int i = 0; i < 4; ++i)
        {
            if ((group & (1u << i)) == 0) continue;
            st[i]          = ChState::ArmSettle;
            phase_start[i] = now;
            open_pulse[i]  = (int)pulses.size();
            pulses.push_back({ i, groups, now, kNever, kNever });
        }
        const bool arm_was = arm;
        arm = armDemand(st);

        int high = 0, first_group = -1;
        bool mixed = false;
        for (int i = 0; i < 4; ++i)
        {
            if (!fire[i]) continue;
            high++;
            const int g = pulses[open_pulse[i]].group;
            if (first_group < 0) first_group = g;
            else if (g != first_group) mixed = true;
        }
        if (mixed) two_groups++;
        if (high > 0 && !arm) fire_no_arm++;
        if (arm_was && !arm && high > 0) arm_dropped_on_fire++;
    }

    void run(uint32_t from, uint32_t to, uint32_t loop_ms, const uint32_t trigger_at[4])
    {
        for (uint32_t t = from; (int32_t)(to - t) >= 0; t += loop_ms) pass(t, trigger_at);
    }

    const Pulse* of(int ch) const
    {
        for (const Pulse& p : pulses)
            if (p.ch == ch) return &p;
        return nullptr;
    }
};
}  // namespace

// ---------------------------------------------------------------------------
// The timing the out computer relies on
// ---------------------------------------------------------------------------

TEST(PyroSequenceTiming, TheGapIsTheFlightComputersOwn) {
    EXPECT_EQ(fcPyroPulseGapMs(), 260u)
        << "PYRO_PULSE_GAP_MS changed: the OC pins kFcPulseGapMs to it, and it must "
           "outlast the OC's 250 ms fault-trip hold-off";
    EXPECT_EQ(fcPyroArmSettleMs(), 10u);
    EXPECT_EQ(fcPyroFireDurationMs(), 200u);
}

// ---------------------------------------------------------------------------
// The bus
// ---------------------------------------------------------------------------

TEST(PyroSequenceBus, FreeWithNothingHeldAndNoPulseYet) {
    const ChState st[4] = { ChState::Queued, ChState::Idle, ChState::Done, ChState::Idle };
    Bus b;
    EXPECT_TRUE(busFree(st, b, 1234, 260));
    EXPECT_FALSE(armDemand(st));
}

TEST(PyroSequenceBus, HeldFromTheSettleToThePulsesEnd) {
    for (ChState held : { ChState::ArmSettle, ChState::Firing })
    {
        const ChState st[4] = { ChState::Idle, held, ChState::Queued, ChState::Idle };
        Bus b;
        EXPECT_FALSE(busFree(st, b, 1234, 260));
        EXPECT_TRUE(armDemand(st));
    }
    for (ChState free_st : { ChState::Idle, ChState::Queued, ChState::Done })
        EXPECT_FALSE(holdsBus(free_st));
}

TEST(PyroSequenceBus, TheGapRunsFromTheLastPulsesEnd) {
    const ChState st[4] = { ChState::Done, ChState::Queued, ChState::Idle, ChState::Idle };
    Bus b;
    pulseEnded(b, 5000);
    EXPECT_FALSE(busFree(st, b, 5000, 260));
    EXPECT_FALSE(busFree(st, b, 5259, 260));
    EXPECT_TRUE(busFree(st, b, 5260, 260));
}

TEST(PyroSequenceBus, TheGapIsWrapSafe) {
    const ChState st[4] = { ChState::Done, ChState::Queued, ChState::Idle, ChState::Idle };
    Bus b;
    pulseEnded(b, 0xFFFFFFFFu - 100u);
    EXPECT_FALSE(busFree(st, b, 100u, 260));   // 201 ms on
    EXPECT_TRUE(busFree(st, b, 159u, 260));    // 260 ms on
}

TEST(PyroSequenceBus, EarliestQueuedFirstThenChannelOrder) {
    const ChState st[4] = { ChState::Queued, ChState::Queued, ChState::Idle, ChState::Queued };
    const uint32_t q[4] = { 1100, 1000, 0, 1000 };
    EXPECT_EQ(nextQueued(st, q, 1200), 1) << "queued at 1000, ahead of channel 4 by order";
    const uint32_t same[4] = { 1000, 1000, 0, 1000 };
    EXPECT_EQ(nextQueued(st, same, 1200), 0);
    const ChState none[4] = { ChState::Idle, ChState::Done, ChState::ArmSettle, ChState::Firing };
    EXPECT_EQ(nextQueued(none, q, 1200), -1);
}

TEST(PyroSequenceBus, EarliestQueuedAcrossTheMillisRollover) {
    const ChState st[4] = { ChState::Queued, ChState::Queued, ChState::Idle, ChState::Idle };
    const uint32_t q[4] = { 20u, 0xFFFFFFF0u };   // channel 2 queued 36 ms before channel 1
    EXPECT_EQ(nextQueued(st, q, 40u), 1);
}

TEST(PyroSequenceBus, DispatchNeedsAFreeBus) {
    const ChState busy[4] = { ChState::Firing, ChState::Queued, ChState::Idle, ChState::Idle };
    const uint32_t q[4] = { 0, 1000, 0, 0 };
    const bool recovery[4] = {};
    Bus b;
    EXPECT_EQ(dispatch(busy, q, recovery, b, 1100, 260), 0);
    const ChState free_st[4] = { ChState::Done, ChState::Queued, ChState::Idle, ChState::Idle };
    pulseEnded(b, 1050);
    EXPECT_EQ(dispatch(free_st, q, recovery, b, 1309, 260), 0);
    EXPECT_EQ(dispatch(free_st, q, recovery, b, 1310, 260), 1u << 1);
}

// ---------------------------------------------------------------------------
// Groups
// ---------------------------------------------------------------------------

TEST(PyroSequenceGroup, RecoveryChannelsOnOnePassAreGroupsOfTheirOwn) {
    const ChState st[4] = { ChState::Queued, ChState::Queued, ChState::Queued, ChState::Idle };
    const uint32_t q[4] = { 1000, 1000, 1000, 0 };
    const bool recovery[4] = {};
    EXPECT_EQ(groupOf(0, st, q, recovery), 1u << 0);
    Bus b;
    EXPECT_EQ(dispatch(st, q, recovery, b, 1000, 260), 1u << 0);
}

TEST(PyroSequenceGroup, AscentChannelsQueuedOnOnePassAreOneGroup) {
    const ChState st[4] = { ChState::Queued, ChState::Idle, ChState::Queued, ChState::Queued };
    const uint32_t q[4] = { 2000, 0, 2000, 2000 };
    const bool ascent[4] = { true, true, true, false };
    Bus b;
    EXPECT_EQ(dispatch(st, q, ascent, b, 2000, 260), (1u << 0) | (1u << 2))
        << "channels 1 and 3 (ascent) together; channel 4 (recovery) is not one of them";
}

TEST(PyroSequenceGroup, AscentChannelsQueuedOnDifferentPassesAreNot) {
    const ChState st[4] = { ChState::Queued, ChState::Queued, ChState::Idle, ChState::Idle };
    const uint32_t q[4] = { 2000, 2001, 0, 0 };
    const bool ascent[4] = { true, true, false, false };
    Bus b;
    EXPECT_EQ(dispatch(st, q, ascent, b, 2001, 260), 1u << 0);
}

TEST(PyroSequenceGroup, ARecoveryHeadDoesNotTakeAscentChannels) {
    const ChState st[4] = { ChState::Queued, ChState::Queued, ChState::Queued, ChState::Idle };
    const uint32_t q[4] = { 2000, 2000, 2000, 0 };
    const bool mixed[4] = { false, true, true, false };
    Bus b;
    EXPECT_EQ(dispatch(st, q, mixed, b, 2000, 260), 1u << 0);
    EXPECT_EQ(groupOf(1, st, q, mixed), (1u << 1) | (1u << 2));
}

TEST(PyroSequenceGroup, OnlyQueuedChannelsJoin) {
    const ChState st[4] = { ChState::Queued, ChState::Done, ChState::Idle, ChState::Queued };
    const uint32_t q[4] = { 2000, 2000, 2000, 2000 };
    const bool ascent[4] = { true, true, true, true };
    EXPECT_EQ(groupOf(0, st, q, ascent), (1u << 0) | (1u << 3));
    EXPECT_EQ(groupOf(-1, st, q, ascent), 0u);
}

TEST(PyroSequenceGroup, TheGroupFiresWhenEveryChannelInItsSettleMay) {
    const ChState st[4] = { ChState::ArmSettle, ChState::Idle, ChState::ArmSettle, ChState::Done };
    const bool both[4]  = { true, false, true, false };
    const bool one[4]   = { true, false, false, false };
    const bool other[4] = { false, true, true, true };
    EXPECT_TRUE(groupMayFire(st, both));
    EXPECT_FALSE(groupMayFire(st, one)) << "channel 3 still waits: channel 1 waits with it";
    EXPECT_FALSE(groupMayFire(st, other));
    const ChState none[4] = { ChState::Idle, ChState::Queued, ChState::Firing, ChState::Done };
    const bool all[4] = { true, true, true, true };
    EXPECT_FALSE(groupMayFire(none, all)) << "nothing in its settle, nothing to start";
}

// ---------------------------------------------------------------------------
// Sequences, stepped like servicePyroChannels
// ---------------------------------------------------------------------------

TEST(PyroSequenceRun, ALoneChannelIsNotDelayed) {
    Seq s;
    const uint32_t trig[4] = { 1000, kNever, kNever, kNever };
    s.run(0, 3000, 1, trig);
    ASSERT_EQ(s.pulses.size(), 1u);
    EXPECT_EQ(s.pulses[0].arm_up, 1000u) << "settle starts on the trigger's pass";
    EXPECT_EQ(s.pulses[0].fire_up, 1010u);
    EXPECT_EQ(s.pulses[0].fire_down, 1210u);
    EXPECT_FALSE(s.arm);
}

TEST(PyroSequenceRun, ARedundantDeploymentPairOnOneTriggerFiresInTurn) {
    // Drogue and backup drogue, both 1 s after apogee (t = 1000).
    Seq s;
    const uint32_t trig[4] = { 1000, 1000, kNever, kNever };
    s.run(0, 3000, 1, trig);
    ASSERT_EQ(s.pulses.size(), 2u);
    const Pulse& a = s.pulses[0];
    const Pulse& b = s.pulses[1];
    EXPECT_EQ(a.ch, 0);
    EXPECT_EQ(b.ch, 1);
    EXPECT_EQ(a.fire_up, 1010u);
    EXPECT_EQ(a.fire_down, 1210u);
    EXPECT_EQ(b.arm_up, 1210u + 260u) << "the gap after the first pulse ends";
    EXPECT_EQ(b.fire_up, 1480u);
    EXPECT_EQ(b.fire_up - a.fire_up, 470u) << "settle + pulse + gap";
    EXPECT_EQ(s.two_groups, 0);
}

TEST(PyroSequenceRun, AnAirStartPairOnOneTriggerFiresTogether) {
    // Two outboard motors, both 1.5 s after launch (t = 1500): never staggered.
    Seq s;
    s.ascent[0] = s.ascent[1] = true;
    const uint32_t trig[4] = { 1500, 1500, kNever, kNever };
    s.run(0, 3000, 1, trig);
    ASSERT_EQ(s.pulses.size(), 2u);
    const Pulse& a = s.pulses[0];
    const Pulse& b = s.pulses[1];
    EXPECT_EQ(a.group, b.group);
    EXPECT_EQ(a.arm_up, 1500u) << "on the trigger's pass, as before";
    EXPECT_EQ(b.arm_up, 1500u);
    EXPECT_EQ(a.fire_up, 1510u);
    EXPECT_EQ(b.fire_up, 1510u) << "same pass";
    EXPECT_EQ(a.fire_down, 1710u);
    EXPECT_EQ(b.fire_down, 1710u);
    EXPECT_FALSE(s.arm);
}

TEST(PyroSequenceRun, AnAirStartPairWaitsForItsSlowerChannel) {
    // #1760: the pair's snapshot is one frame, but if one channel's wait ran
    // longer (its own count, read on another pass) the other waits with it.
    Seq s;
    s.ascent[0] = s.ascent[1] = true;
    s.edge_wait[0] = 15;
    s.edge_wait[1] = 40;
    const uint32_t trig[4] = { 1500, 1500, kNever, kNever };
    s.run(0, 3000, 1, trig);
    ASSERT_EQ(s.pulses.size(), 2u);
    EXPECT_EQ(s.pulses[0].fire_up, 1540u);
    EXPECT_EQ(s.pulses[1].fire_up, 1540u);
}

TEST(PyroSequenceRun, OpposingAirStartPairsFire470msApartEachTogether) {
    // Channels 1+3 at 1.0 s after burnout, 2+4 at 1.2 s: the second pair
    // waits for the first's pulse and the gap, then goes together.
    Seq s;
    for (bool& a : s.ascent) a = true;
    const uint32_t trig[4] = { 1000, 1200, 1000, 1200 };
    s.run(0, 3000, 1, trig);
    ASSERT_EQ(s.pulses.size(), 4u);
    const Pulse* p1 = s.of(0);
    const Pulse* p2 = s.of(1);
    const Pulse* p3 = s.of(2);
    const Pulse* p4 = s.of(3);
    EXPECT_EQ(p1->fire_up, 1010u);
    EXPECT_EQ(p3->fire_up, 1010u);
    EXPECT_EQ(p2->arm_up, 1470u);
    EXPECT_EQ(p2->fire_up, 1480u);
    EXPECT_EQ(p4->fire_up, 1480u);
    EXPECT_EQ(p2->fire_up - p1->fire_up, 470u);
    EXPECT_EQ(s.two_groups, 0);
}

TEST(PyroSequenceRun, OpposingAirStartPairsSetFarEnoughApartAreNotDelayed) {
    Seq s;
    for (bool& a : s.ascent) a = true;
    const uint32_t trig[4] = { 1000, 1470, 1000, 1470 };
    s.run(0, 3000, 1, trig);
    EXPECT_EQ(s.of(1)->arm_up, 1470u);
    EXPECT_EQ(s.of(3)->arm_up, 1470u);
}

TEST(PyroSequenceRun, FourOnOneAltitudeFireInChannelOrder) {
    Seq s;
    const uint32_t trig[4] = { 2000, 2000, 2000, 2000 };
    s.run(0, 6000, 1, trig);
    ASSERT_EQ(s.pulses.size(), 4u);
    for (int i = 0; i < 4; ++i)
    {
        EXPECT_EQ(s.pulses[i].ch, i);
        EXPECT_EQ(s.pulses[i].fire_up, 2010u + 470u * (uint32_t)i);
    }
}

TEST(PyroSequenceRun, TheEarliestTriggerGoesFirstNotTheLowestChannel) {
    // Channel 3 triggers first; channel 1 while 3 is firing; channel 2 later
    // still. They fire 3, 1, 2.
    Seq s;
    const uint32_t trig[4] = { 1100, 1150, 1000, kNever };
    s.run(0, 4000, 1, trig);
    ASSERT_EQ(s.pulses.size(), 3u);
    EXPECT_EQ(s.pulses[0].ch, 2);
    EXPECT_EQ(s.pulses[1].ch, 0);
    EXPECT_EQ(s.pulses[2].ch, 1);
}

TEST(PyroSequenceRun, ATriggerInsideTheGapWaitsForItsEnd) {
    Seq s;
    const uint32_t trig[4] = { 1000, 1300, kNever, kNever };
    s.run(0, 3000, 1, trig);
    ASSERT_EQ(s.pulses.size(), 2u);
    EXPECT_EQ(s.pulses[1].arm_up, 1470u);
}

TEST(PyroSequenceRun, ATriggerAfterTheGapIsNotDelayed) {
    // Drogue at apogee + 1 s, main at 150 m some 40 s later.
    Seq s;
    const uint32_t trig[4] = { 1000, 41000, kNever, kNever };
    s.run(0, 42000, 1, trig);
    ASSERT_EQ(s.pulses.size(), 2u);
    EXPECT_EQ(s.pulses[1].arm_up, 41000u);
}

TEST(PyroSequenceRun, TheEdgeSnapshotWaitLengthensTheSettleNotTheGap) {
    // #1760: the pulse waits until the OC holds the "started" snapshot (a DMA
    // ring, ~23 ms). The gap still runs from the pulse's end.
    Seq s;
    s.setEdgeWait(25);
    const uint32_t trig[4] = { 1000, 1000, kNever, kNever };
    s.run(0, 3000, 1, trig);
    ASSERT_EQ(s.pulses.size(), 2u);
    EXPECT_EQ(s.pulses[0].fire_up, 1025u);
    EXPECT_EQ(s.pulses[0].fire_down, 1225u);
    EXPECT_EQ(s.pulses[1].arm_up, 1485u);
}

// Every pin rule, over loop periods, snapshot waits, trigger patterns and
// mixes of ascent and recovery channels.
TEST(PyroSequenceRun, PinRulesHoldWhateverTheTriggersAndTheLoop) {
    uint32_t lcg = 12345u;
    auto rnd = [&lcg](uint32_t n) { lcg = lcg * 1664525u + 1013904223u; return (lcg >> 8) % n; };
    for (uint32_t loop_ms : { 1u, 2u, 5u, 10u })
        for (uint32_t edge_wait : { 0u, 23u, 35u })
            for (int trial = 0; trial < 300; ++trial)
            {
                Seq s;
                uint32_t trig[4];
                int enabled = 0;
                for (int i = 0; i < 4; ++i)
                {
                    s.ascent[i]    = trial % 3 == 0 ? true : trial % 3 == 1 ? false : rnd(2) == 0;
                    s.edge_wait[i] = rnd(4) == 0 ? edge_wait + rnd(20) : edge_wait;
                    // Clustered: most triggers within a second of each other,
                    // and often on one pass.
                    const uint32_t spread = trial % 2 ? 1200u : 80u;
                    trig[i] = rnd(5) == 0 ? kNever : 1000u + (rnd(3) == 0 ? 0u : rnd(spread));
                    if (trig[i] != kNever) enabled++;
                }
                s.run(0, 8000, loop_ms, trig);
                SCOPED_TRACE(::testing::Message() << "loop " << loop_ms << " ms, edge wait "
                                                  << edge_wait << ", trial " << trial);
                EXPECT_EQ(s.two_groups, 0);
                EXPECT_EQ(s.fire_no_arm, 0);
                EXPECT_EQ(s.arm_dropped_on_fire, 0);
                ASSERT_EQ((int)s.pulses.size(), enabled) << "a queued channel was dropped";
                auto passOf = [loop_ms](uint32_t t) { return (t + loop_ms - 1) / loop_ms; };
                for (size_t k = 0; k < s.pulses.size(); ++k)
                {
                    const Pulse& p = s.pulses[k];
                    ASSERT_NE(p.fire_down, kNever) << "channel " << p.ch << " never finished";
                    EXPECT_GE(p.fire_up - p.arm_up, s.settle) << "ARM up a settle before FIRE";
                    EXPECT_GE(p.fire_down - p.fire_up, s.pulse);
                    for (size_t j = 0; j < s.pulses.size(); ++j)
                    {
                        const Pulse& o = s.pulses[j];
                        if (j == k) continue;
                        const bool same_pass = passOf(trig[o.ch]) == passOf(trig[p.ch]);
                        // Ascent channels met on one pass: one group, together.
                        if (s.ascent[p.ch] && s.ascent[o.ch] && same_pass)
                        {
                            EXPECT_EQ(o.group, p.group) << "channels " << p.ch << ", " << o.ch;
                            EXPECT_EQ(o.fire_up, p.fire_up) << "channels " << p.ch << ", " << o.ch;
                            EXPECT_EQ(o.fire_down, p.fire_down);
                        }
                        // Anything else: never in one group.
                        else
                        {
                            EXPECT_NE(o.group, p.group) << "channels " << p.ch << ", " << o.ch;
                        }
                    }
                    // Groups in turn: the gap from the last pulse of the group
                    // before, in the order they were queued.
                    // (A group's pulses are pushed head first.)
                    if (k > 0 && s.pulses[k - 1].group != p.group)
                    {
                        const Pulse& q = s.pulses[k - 1];
                        EXPECT_GE(p.arm_up - q.fire_down, s.gap) << "the gap before channel " << p.ch;
                        size_t h = k - 1;
                        while (h > 0 && s.pulses[h - 1].group == q.group) h--;
                        const Pulse& head = s.pulses[h];
                        EXPECT_TRUE(passOf(trig[head.ch]) < passOf(trig[p.ch]) ||
                                    (passOf(trig[head.ch]) == passOf(trig[p.ch]) && head.ch < p.ch))
                            << "channel " << head.ch << "'s group before " << p.ch;
                    }
                }
                EXPECT_FALSE(s.arm) << "ARM down once the last pulse ended";
            }
}
