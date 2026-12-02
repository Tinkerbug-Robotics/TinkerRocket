// One pyro channel at a time (pyro_sequence_policy.h; Beetle V3 review,
// design-review-2026-12-01, items 1 and 21).
//
// The load-bearing rows, on the FC's own settle, pulse and gap (config.h via
// pyro_timing_fc.cpp):
//   - at most one FIRE pin is high at any time;
//   - ARM is up at least the settle before every FIRE rises, and drops only
//     on a pass where every FIRE is low;
//   - the next channel's settle starts at least the gap after the last pulse
//     ended, so it finds the OC's consent back up after a fault trip;
//   - a channel whose trigger is met is queued, never dropped: every one fires
//     exactly once, earliest-queued first, channel order on a tie;
//   - a lone channel starts on the pass its trigger is met, as before.
//
// Seq below steps the channels the way main.cpp's servicePyroChannels does,
// in its order: triggers (Idle -> Queued), each channel's settle -> pulse and
// pulse -> Done, then the bus (dispatch), then ARM from the channels.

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
    uint32_t edge_wait = 0;

    ChState  st[4]          = { ChState::Idle, ChState::Idle, ChState::Idle, ChState::Idle };
    uint32_t phase_start[4] = {};
    uint32_t queued_ms[4]   = {};
    Bus      bus;
    bool     fire[4]        = {};
    bool     arm            = false;

    std::vector<Pulse> pulses;
    int      open_pulse[4]  = { -1, -1, -1, -1 };
    // Invariant breaks seen while stepping.
    int      two_fires      = 0;   // passes with more than one FIRE high
    int      fire_no_arm    = 0;   // passes with a FIRE high and ARM low
    int      arm_dropped_on_fire = 0;

    void pass(uint32_t now, const uint32_t trigger_at[4])
    {
        for (int i = 0; i < 4; ++i)
        {
            if (st[i] == ChState::Idle && trigger_at[i] != kNever &&
                (int32_t)(now - trigger_at[i]) >= 0)
            {
                st[i]        = ChState::Queued;
                queued_ms[i] = now;
            }
            if (st[i] == ChState::ArmSettle && now - phase_start[i] >= settle &&
                now - phase_start[i] >= edge_wait)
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
        const int next = dispatch(st, queued_ms, bus, now, gap);
        if (next >= 0)
        {
            st[next]          = ChState::ArmSettle;
            phase_start[next] = now;
            open_pulse[next]  = (int)pulses.size();
            pulses.push_back({ next, now, kNever, kNever });
        }
        const bool arm_was = arm;
        arm = armDemand(st);

        int high = 0;
        for (bool f : fire) high += f ? 1 : 0;
        if (high > 1) two_fires++;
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
    Bus b;
    EXPECT_EQ(dispatch(busy, q, b, 1100, 260), -1);
    const ChState free_st[4] = { ChState::Done, ChState::Queued, ChState::Idle, ChState::Idle };
    pulseEnded(b, 1050);
    EXPECT_EQ(dispatch(free_st, q, b, 1309, 260), -1);
    EXPECT_EQ(dispatch(free_st, q, b, 1310, 260), 1);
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

TEST(PyroSequenceRun, ARedundantPairOnOneTriggerFiresInTurn) {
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
    EXPECT_EQ(s.two_fires, 0);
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
    s.edge_wait = 25;
    const uint32_t trig[4] = { 1000, 1000, kNever, kNever };
    s.run(0, 3000, 1, trig);
    ASSERT_EQ(s.pulses.size(), 2u);
    EXPECT_EQ(s.pulses[0].fire_up, 1025u);
    EXPECT_EQ(s.pulses[0].fire_down, 1225u);
    EXPECT_EQ(s.pulses[1].arm_up, 1485u);
}

// Every pin rule, over loop periods, snapshot waits and trigger patterns.
TEST(PyroSequenceRun, PinRulesHoldWhateverTheTriggersAndTheLoop) {
    uint32_t lcg = 12345u;
    auto rnd = [&lcg](uint32_t n) { lcg = lcg * 1664525u + 1013904223u; return (lcg >> 8) % n; };
    for (uint32_t loop_ms : { 1u, 2u, 5u, 10u })
        for (uint32_t edge_wait : { 0u, 23u, 35u })
            for (int trial = 0; trial < 200; ++trial)
            {
                Seq s;
                s.edge_wait = edge_wait;
                uint32_t trig[4];
                int enabled = 0;
                for (int i = 0; i < 4; ++i)
                {
                    // Clustered: most triggers within a second of each other.
                    trig[i] = rnd(5) == 0 ? kNever : 1000u + rnd(trial % 2 ? 1200u : 80u);
                    if (trig[i] != kNever) enabled++;
                }
                s.run(0, 8000, loop_ms, trig);
                SCOPED_TRACE(::testing::Message() << "loop " << loop_ms << " ms, edge wait "
                                                  << edge_wait << ", trial " << trial);
                EXPECT_EQ(s.two_fires, 0);
                EXPECT_EQ(s.fire_no_arm, 0);
                EXPECT_EQ(s.arm_dropped_on_fire, 0);
                ASSERT_EQ((int)s.pulses.size(), enabled) << "a queued channel was dropped";
                for (size_t k = 0; k < s.pulses.size(); ++k)
                {
                    const Pulse& p = s.pulses[k];
                    ASSERT_NE(p.fire_down, kNever) << "channel " << p.ch << " never finished";
                    EXPECT_GE(p.fire_up - p.arm_up, s.settle) << "ARM up a settle before FIRE";
                    EXPECT_GE(p.fire_down - p.fire_up, s.pulse);
                    if (k > 0)
                        EXPECT_GE(p.arm_up - s.pulses[k - 1].fire_down, s.gap)
                            << "the gap before channel " << p.ch;
                    // In the order they were queued, channel order on one pass.
                    if (k > 0)
                    {
                        const Pulse& q = s.pulses[k - 1];
                        auto passOf = [loop_ms](uint32_t t) { return (t + loop_ms - 1) / loop_ms; };
                        EXPECT_TRUE(passOf(trig[q.ch]) < passOf(trig[p.ch]) ||
                                    (passOf(trig[q.ch]) == passOf(trig[p.ch]) && q.ch < p.ch))
                            << "channel " << q.ch << " before " << p.ch;
                    }
                }
                EXPECT_FALSE(s.arm) << "ARM down once the last pulse ended";
            }
}
