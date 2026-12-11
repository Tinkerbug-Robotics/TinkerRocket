// Host tests for bs_hop_follow.h: the base station following several hopping
// rockets at once (decided 2026-12-10). The closed-loop cases model each rocket
// from LoraHopSchedule.h exactly as out_computer main.cpp drives it, and the
// base station's radio as one receiver that hears a frame only when it sat on
// the frame's channel for the whole of it.

#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <vector>

#include "RocketComputerTypes.h"
#include "LoraHopSchedule.h"
#include "bs_hop_follow.h"

using namespace bs_hop_follow;

namespace {

constexpr uint32_t P = 500;
constexpr uint32_t F = 102;          // FAST frame at SF8/BW250 (101.6 ms)
constexpr uint8_t  N_CH = 69;        // BW250 across 902-928 MHz
constexpr uint8_t  HOME_IDX = 55;    // the session channel's table index (skipped by the order)
constexpr uint8_t  NID = 7;

void buildOrder(LoraHopOrder& o, uint8_t extra_masked = 0xFF)
{
    uint8_t mask[LORA_SKIP_MASK_MAX_BYTES] = {0};
    mask[HOME_IDX / 8] |= (uint8_t)(1u << (HOME_IDX % 8));
    if (extra_masked != 0xFF) mask[extra_masked / 8] |= (uint8_t)(1u << (extra_masked % 8));
    loraHopOrderBuild(&o, NID, N_CH, mask);
}

struct SimRocket
{
    LoraHopStepper st;
    const LoraHopOrder* o = nullptr;   // its order; nullptr = Sim::o_rocket
    uint8_t  wait_ch    = 0;           // the channel its radio waits on (its last frame named)
    bool     wait_valid = false;
    uint32_t next_tx  = 0;
    bool     hopping  = true;
    bool     offsched = false;   // frames marked LORA_NEXT_CH_HOP_OFFSCHEDULE, on home
    // The frame on the air
    bool     on_air   = false;
    uint32_t f_start  = 0;
    uint8_t  f_ch     = kHome;
    uint8_t  f_byte   = 0;
    bool     f_ok     = false;
    // Counts after the warm-up
    uint32_t sent  = 0;
    uint32_t heard = 0;
};

struct Sim
{
    LoraHopOrder o_rocket;
    LoraHopOrder o_base;
    std::vector<SimRocket> r;
    Follow   f[3];
    bool     use[3] = {true, true, true};
    bool     park = false;
    uint32_t park_until = 0;
    uint32_t warmup_end = 0;
    uint32_t drift_reports = 0;
    uint8_t  base_ch = kHome;
    // main.cpp's rule: an on-time frame goes on the channel the radio waited on.
    bool     keep_waited = true;
    // A frame of rocket i is lost on the air (noise) when lose(i, frame_no) is true.
    std::vector<uint32_t> frame_no;
    bool (*lose)(size_t, uint32_t) = nullptr;

    void addRocket(uint32_t first_tx, uint32_t seed, bool start_hopping = true)
    {
        SimRocket s;
        loraHopStepperSeed(&s.st, seed);
        if (start_hopping) loraHopStepperStart(&s.st);
        s.next_tx = first_tx;
        s.hopping = start_hopping;
        r.push_back(s);
        frame_no.push_back(0);
    }

    void step(uint32_t t)
    {
        // Rockets transmit (LoraHopSchedule.h as main.cpp drives it).
        for (size_t i = 0; i < r.size(); i++)
        {
            SimRocket& s = r[i];
            if (t != s.next_tx) continue;
            const LoraHopOrder* o = s.o ? s.o : &o_rocket;
            const bool     had  = s.st.have_last;
            const uint32_t prev = s.st.step;
            loraHopStepperAttempt(&s.st, t, P);
            const bool on_time = had && s.st.step == prev + 1u;
            if (!s.hopping)
            {
                s.f_ch = kHome;
                s.f_byte = LORA_NEXT_CH_NO_HOP;
            }
            else if (s.offsched)
            {
                s.f_ch = kHome;
                s.f_byte = LORA_NEXT_CH_HOP_OFFSCHEDULE;
                s.wait_ch = loraHopStepperNextChannel(&s.st, o);
                s.wait_valid = true;
            }
            else
            {
                if (loraHopStepperInBootstrap(&s.st))          s.f_ch = kHome;
                else if (on_time && keep_waited && s.wait_valid) s.f_ch = s.wait_ch;
                else                                            s.f_ch = loraHopStepperChannel(&s.st, o);
                s.f_byte = loraHopStepperAnnounce(&s.st, o);
                loraHopStepperFrameDone(&s.st);
                s.wait_ch = loraHopStepperNextChannel(&s.st, o);
                s.wait_valid = true;
            }
            s.on_air  = true;
            s.f_start = t;
            s.f_ok    = !(lose && lose(i, frame_no[i]));
            frame_no[i]++;
            if (t >= warmup_end) s.sent++;
            s.next_tx += P;
        }
        // Two frames on one channel at once: both lost.
        for (size_t i = 0; i < r.size(); i++)
            for (size_t j = i + 1; j < r.size(); j++)
                if (r[i].on_air && r[j].on_air && r[i].f_ch == r[j].f_ch)
                    r[i].f_ok = r[j].f_ok = false;

        // The base station picks its channel.
        const RxChoice c = chooseRx(f, use, r.size(), o_base, t, F, 0,
                                    park && (int32_t)(t - park_until) < 0);
        base_ch = c.ch;

        for (size_t i = 0; i < r.size(); i++)
        {
            SimRocket& s = r[i];
            if (!s.on_air) continue;
            if (base_ch != s.f_ch) s.f_ok = false;
            if (t + 1 == s.f_start + F)
            {
                s.on_air = false;
                if (!s.f_ok) continue;
                if (s.f_start >= warmup_end) s.heard++;
                FrameIn in;
                in.next_ch_byte = s.f_byte;
                in.heard_ch     = s.f_ch;
                in.timed        = true;
                in.start_ms     = s.f_start;
                in.now_ms       = t + 1;
                if (onFrame(f[i], o_base, in)) drift_reports++;
            }
        }
    }

    void run(uint32_t from, uint32_t to)
    {
        for (uint32_t t = from; t < to; t++) step(t);
    }
};

}  // namespace

// ---- one rocket's prediction --------------------------------------------------

TEST(BsHopFollow, AFrameGivesEveryLaterPeriodsChannel)
{
    LoraHopOrder o;
    buildOrder(o);
    LoraHopStepper st;
    loraHopStepperSeed(&st, 1234);
    loraHopStepperAttempt(&st, 10000, P);
    Follow f;
    FrameIn in;
    in.next_ch_byte = loraHopStepperAnnounce(&st, &o);
    in.heard_ch = loraHopStepperChannel(&st, &o);
    in.timed = true;
    in.start_ms = 10000;
    in.now_ms = 10000 + F;
    EXPECT_FALSE(onFrame(f, o, in));
    EXPECT_EQ(f.mode, Mode::Hopping);
    for (uint32_t k = 0; k < 3u * N_CH; k++)
    {
        uint8_t ch = 0;
        ASSERT_TRUE(channelAt(f, o, k, ch));
        EXPECT_EQ(ch, loraHopOrderChannel(&o, st.step + k)) << "k=" << k;
    }
}

TEST(BsHopFollow, ModesFromTheHeaderByte)
{
    LoraHopOrder o;
    buildOrder(o);
    Follow f;
    FrameIn in;
    in.timed = true;
    in.start_ms = 1000;
    in.now_ms = 1102;
    in.next_ch_byte = LORA_NEXT_CH_NO_HOP;
    onFrame(f, o, in);
    EXPECT_EQ(f.mode, Mode::Home);
    uint8_t ch = 0;
    ASSERT_TRUE(channelAt(f, o, 5, ch));
    EXPECT_EQ(ch, kHome);

    // A start-of-hopping frame heard on the session channel: hopping, no drift check.
    in.next_ch_byte = o.order[10];
    in.heard_ch = kHome;
    in.start_ms = 1500;
    EXPECT_FALSE(onFrame(f, o, in));
    EXPECT_EQ(f.mode, Mode::Hopping);
    EXPECT_EQ(f.next_ch, o.order[10]);
    EXPECT_EQ(f.anchor_ms, 1500u);
}

// Off its schedule (a rendezvous visit, a scan pause) the rocket keeps counting
// periods; its frames re-time the follow and keep the position.
TEST(BsHopFollow, OffScheduleFramesKeepThePosition)
{
    LoraHopOrder o;
    buildOrder(o);
    Follow f;
    FrameIn in;
    in.timed = true;
    in.next_ch_byte = o.order[20];
    in.heard_ch = o.order[19];
    in.start_ms = 50000;
    in.now_ms = 50102;
    onFrame(f, o, in);
    // 7 periods later, 30 ms later in phase, a frame off the schedule.
    in.next_ch_byte = LORA_NEXT_CH_HOP_OFFSCHEDULE;
    in.heard_ch = kHome;
    in.start_ms = 50000 + 7 * P + 30;
    in.now_ms = in.start_ms + F;
    EXPECT_FALSE(onFrame(f, o, in));
    EXPECT_EQ(f.mode, Mode::Hopping);
    EXPECT_EQ(f.anchor_ms, in.start_ms);
    EXPECT_EQ(f.next_ch, o.order[27]);   // the frame after the 7th period's
    EXPECT_TRUE(f.off_schedule);
    // Off its schedule it waits on the session channel, and its next two frames
    // are looked for there; the ones after on its schedule.
    uint8_t ch = 0;
    uint32_t ns = 0;
    ASSERT_TRUE(listenChannel(f, o, in.now_ms + 50, ch, ns));
    EXPECT_EQ(ch, kHome);
    EXPECT_EQ(nextWindow(f, o, in.now_ms + 50, F).ch, kHome);
    EXPECT_EQ(nextWindow(f, o, in.start_ms + 2 * P, F).ch, kHome);
    const Window w3 = nextWindow(f, o, in.start_ms + 3 * P, F);
    EXPECT_EQ(w3.k, 3u);
    EXPECT_EQ(w3.ch, o.order[29]);
    // A start-of-hopping frame after it: back on the schedule.
    in.next_ch_byte = o.order[28];
    in.start_ms += P;
    in.now_ms = in.start_ms + F;
    onFrame(f, o, in);
    EXPECT_FALSE(f.off_schedule);
    EXPECT_EQ(nextWindow(f, o, in.now_ms, F).ch, o.order[28]);

    // A rocket not followed yet, heard off its schedule: on the session channel.
    Follow g;
    in.next_ch_byte = LORA_NEXT_CH_HOP_OFFSCHEDULE;
    onFrame(g, o, in);
    EXPECT_EQ(g.mode, Mode::Home);
    EXPECT_TRUE(g.off_schedule);
}

// A scheduled frame naming a channel other than the next one in the base
// station's order means the skip masks drifted.
TEST(BsHopFollow, MaskDriftIsReported)
{
    LoraHopOrder rocket, base;
    buildOrder(rocket);
    const uint8_t masked_here = rocket.order[31];
    buildOrder(base, masked_here);   // the base masked one channel the rocket still uses
    Follow f;
    FrameIn in;
    in.timed = true;
    in.start_ms = 1000;
    in.now_ms = 1102;
    // In step where the orders agree.
    in.heard_ch = rocket.order[10];
    in.next_ch_byte = rocket.order[11];
    EXPECT_FALSE(onFrame(f, base, in));
    // Heard on the channel before the masked one: names a channel the base does not hop on.
    in.heard_ch = rocket.order[30];
    in.next_ch_byte = rocket.order[31];
    EXPECT_TRUE(onFrame(f, base, in));
    // Heard on the masked channel itself: no position here, nothing to compare.
    in.heard_ch = rocket.order[31];
    in.next_ch_byte = rocket.order[32];
    EXPECT_FALSE(onFrame(f, base, in));
    // The named channel is not in the base's order: only the next frame is known.
    in.heard_ch = rocket.order[30];
    in.next_ch_byte = rocket.order[31];
    onFrame(f, base, in);
    uint8_t ch = 0;
    EXPECT_TRUE(channelAt(f, base, 1, ch));
    EXPECT_EQ(ch, masked_here);
    EXPECT_FALSE(channelAt(f, base, 2, ch));
}

TEST(BsHopFollow, NoWindowAfterSilenceOrWithoutTiming)
{
    LoraHopOrder o;
    buildOrder(o);
    Follow f;
    FrameIn in;
    in.timed = true;
    in.next_ch_byte = o.order[3];
    in.heard_ch = o.order[2];
    in.start_ms = 1000;
    in.now_ms = 1102;
    onFrame(f, o, in);
    Window w = nextWindow(f, o, 1200, F);
    ASSERT_TRUE(w.valid);
    EXPECT_EQ(w.k, 1u);
    EXPECT_EQ(w.start_ms, 1500u);
    EXPECT_EQ(w.ch, o.order[3]);
    EXPECT_EQ(w.open_ms, 1500u - kLeadMs - kRetuneMs);
    EXPECT_EQ(w.close_ms, 1500u + F + kTailMs);
    // Just after that window closes: the next period's.
    w = nextWindow(f, o, 1500 + F + kTailMs, F);
    ASSERT_TRUE(w.valid);
    EXPECT_EQ(w.k, 2u);
    EXPECT_EQ(w.ch, o.order[4]);
    EXPECT_TRUE(searching(f, 1500 + F + kTailMs + 1, F));
    // Silent for kStaleMs: no window.
    EXPECT_FALSE(nextWindow(f, o, 1102 + kStaleMs, F).valid);
    // A late clock opens the window earlier.
    in.lead_extra_ms = 20;
    in.now_ms = 1102;
    onFrame(f, o, in);
    EXPECT_EQ(nextWindow(f, o, 1200, F).open_ms, 1500u - kLeadMs - kRetuneMs - 20u);
}

// Uplinks go where the rocket waits between its frames: the channel of its
// next frame, which the rocket retunes to right after each frame.
TEST(BsHopFollow, ListenChannelIsWhereTheRocketWaits)
{
    LoraHopOrder o;
    buildOrder(o);
    LoraHopStepper st;
    loraHopStepperSeed(&st, 4321);
    Follow f;
    uint32_t t = 20000;
    loraHopStepperAttempt(&st, t, P);
    FrameIn in;
    in.timed = true;
    in.next_ch_byte = loraHopStepperAnnounce(&st, &o);
    in.heard_ch = loraHopStepperChannel(&st, &o);
    in.start_ms = t;
    in.now_ms = t + F;
    onFrame(f, o, in);
    for (int period = 0; period < 10; period++)
    {
        // Between this frame's end and the next one's start, the rocket waits on
        // its next channel, whether or not the base station heard the frame.
        for (uint32_t dt = F + 5; dt < P; dt += 50)
        {
            uint8_t ch = 0;
            uint32_t next_start = 0;
            ASSERT_TRUE(listenChannel(f, o, t + dt, ch, next_start));
            EXPECT_EQ(ch, loraHopStepperNextChannel(&st, &o));
            EXPECT_EQ(next_start, t + P);
        }
        t += P;
        loraHopStepperAttempt(&st, t, P);
    }
    Follow home;
    home.mode = Mode::Home;
    uint8_t ch = 0;
    uint32_t ns = 0;
    EXPECT_TRUE(listenChannel(home, o, 5, ch, ns));
    EXPECT_EQ(ch, kHome);
    EXPECT_FALSE(listenChannel(Follow{}, o, 5, ch, ns));
}

TEST(BsHopFollow, OneUplinkPerChannelVisit)
{
    Follow f;
    EXPECT_TRUE(visitFree(f, 1500));
    onUplinkSent(f, 1500);
    EXPECT_FALSE(visitFree(f, 1500));
    EXPECT_TRUE(visitFree(f, 2000));
}

TEST(BsHopFollow, BroadcastsTakeTurns)
{
    Follow fs[3];
    bool use[3] = {true, true, true};
    EXPECT_EQ(broadcastTurn(fs, use, 3, 0), -1);
    fs[0].mode = Mode::Hopping;
    fs[2].mode = Mode::Home;
    EXPECT_EQ(broadcastTurn(fs, use, 3, 0), 0);
    EXPECT_EQ(broadcastTurn(fs, use, 3, 1), 2);
    EXPECT_EQ(broadcastTurn(fs, use, 3, 2), 0);
    use[0] = false;
    EXPECT_EQ(broadcastTurn(fs, use, 3, 0), 2);
}

// ---- the base station's airtime per channel ----------------------------------

TEST(BsHopFollowLedger, BudgetWindowAndFullRing)
{
    EXPECT_EQ(ledgerBudgetMs(F), 390u - 3u * F);   // 84 ms at SF8/BW250
    EXPECT_EQ(ledgerBudgetMs(200), 0u);
    EXPECT_EQ(ledgerWindowMs(69), 20000u);
    EXPECT_EQ(ledgerWindowMs(30), 15000u);
    EXPECT_EQ(ledgerWindowMs(0), 20000u);

    TxLedger l;
    const uint32_t W = 20000, B = ledgerBudgetMs(F);
    EXPECT_TRUE(l.allows(4, 81, 1000, W, B));
    l.add(4, 81, 1000);
    EXPECT_FALSE(l.allows(4, 35, 1100, W, B));    // 81 + 35 > 84
    EXPECT_TRUE(l.allows(5, 81, 1100, W, B));     // another channel
    EXPECT_TRUE(l.allows(4, 35, 1000 + W, W, B)); // the first one left the window
    // A full ring inside the window refuses everything.
    TxLedger full;
    for (int i = 0; i < TxLedger::kMax; i++) full.add((uint8_t)(i % 50), 10, 2000 + (uint32_t)i);
    EXPECT_FALSE(full.allows(60, 10, 3000, W, B));
    EXPECT_TRUE(full.allows(60, 10, 2000 + W + 100, W, B));
}

// ---- closed loop: three rockets, one base station ----------------------------

// Three rockets in their slots, each on its own schedule from its own seed,
// start hopping (start-of-hopping frames on the session channel). The base
// station, which knew none of them, hears every frame once they are followed.
TEST(BsHopFollowLoop, ThreeSlottedRocketsEveryFrameHeard)
{
    Sim s;
    buildOrder(s.o_rocket);
    buildOrder(s.o_base);
    s.addRocket(1000, 11);
    s.addRocket(1167, 22222);
    s.addRocket(1333, 333);
    s.warmup_end = 4000;
    s.run(0, 64000);
    for (size_t i = 0; i < 3; i++)
    {
        EXPECT_EQ(s.f[i].mode, Mode::Hopping) << "rocket " << i;
        EXPECT_EQ(s.r[i].heard, s.r[i].sent) << "rocket " << i;
        EXPECT_GT(s.r[i].sent, 110u);
    }
    EXPECT_EQ(s.drift_reports, 0u);
}

// Frames lost on the air do not cost the next ones: the prediction counts
// periods, not frames heard.
TEST(BsHopFollowLoop, LostFramesDoNotLoseTheRocket)
{
    Sim s;
    buildOrder(s.o_rocket);
    buildOrder(s.o_base);
    s.addRocket(1000, 5);
    s.addRocket(1167, 6);
    s.addRocket(1333, 7);
    // Every 4th frame of every rocket, and a run of 5 from rocket 1, lost after the start.
    s.lose = [](size_t i, uint32_t n) {
        if (n < 8) return false;
        if (n % 4 == 0) return true;
        return i == 1 && n >= 40 && n < 45;
    };
    s.warmup_end = 4000;
    s.run(0, 64000);
    for (size_t i = 0; i < 3; i++)
    {
        const uint32_t expected_lost = s.r[i].sent / 4 + (i == 1 ? 4 : 0);
        EXPECT_GE(s.r[i].heard + expected_lost + 2, s.r[i].sent) << "rocket " << i;
    }
}

// A slot move the base station does not see land (rocket 1 moves 166 ms
// earlier, too late for the new grid point, so it skips to the one after):
// the base station finds it again by searching its channel by period.
TEST(BsHopFollowLoop, ASlotMoveIsFoundAgain)
{
    Sim s;
    buildOrder(s.o_rocket);
    buildOrder(s.o_base);
    s.addRocket(1000, 100);
    s.addRocket(1333, 200);
    s.warmup_end = 4000;
    s.run(0, 20000);
    ASSERT_EQ(s.r[1].heard, s.r[1].sent);
    // The move: the next frame 834 ms after the last one, then every 500 ms.
    s.r[1].next_tx += P - 166;
    const uint32_t heard_before = s.r[1].heard;
    s.run(20000, 30000);
    EXPECT_GT(s.r[1].heard, heard_before + 10);   // found again within the 10 s
    const uint32_t sent_mid = s.r[1].sent, heard_mid = s.r[1].heard;
    s.run(30000, 60000);
    EXPECT_EQ(s.r[1].heard - heard_mid, s.r[1].sent - sent_mid);   // and followed after
    EXPECT_EQ(s.r[0].heard, s.r[0].sent);   // rocket 0 never lost a frame to it
}

// A rendezvous visit: off-schedule frames on the session channel, then fresh
// start-of-hopping frames. The base station keeps the rocket's position through
// it and hears the first scheduled frame after.
TEST(BsHopFollowLoop, ARendezvousVisitKeepsThePosition)
{
    Sim s;
    buildOrder(s.o_rocket);
    buildOrder(s.o_base);
    s.addRocket(1000, 9);
    s.addRocket(1167, 10);
    s.warmup_end = 4000;
    s.run(0, 20000);
    s.r[0].offsched = true;
    s.run(20000, 23000);
    s.r[0].offsched = false;
    loraHopStepperStart(&s.r[0].st);
    const uint32_t sent0 = s.r[0].sent, heard0 = s.r[0].heard;
    s.run(23000, 40000);
    // Three start-of-hopping frames on the session channel may be missed (the
    // base station waits on the schedule); every scheduled frame is heard.
    EXPECT_GE(s.r[0].heard - heard0 + 3, s.r[0].sent - sent0);
    EXPECT_EQ(s.r[1].heard, s.r[1].sent);
}

// A base station restart with three rockets hopping and no start-of-hopping
// frames to come: parked on the order's first channel, it finds each rocket
// when that rocket's schedule passes it, within two cycles of the order. Each
// rocket here passes it in a period where the session channel would have had
// its turn every cycle under a plain one-in-four rotation (68 channels).
TEST(BsHopFollowLoop, BaseRestartFindsHoppingRockets)
{
    Sim s;
    buildOrder(s.o_rocket);
    buildOrder(s.o_base);
    s.addRocket(1000, 1);
    s.addRocket(1167, 2);
    s.addRocket(1333, 3);
    for (SimRocket& r : s.r) r.st.bootstrap_left = 0;   // hopping already
    s.park = true;
    s.park_until = parkMs(s.o_base.n_active);
    EXPECT_EQ(s.park_until, 2u * s.o_base.n_active * P + 1000u);
    s.run(0, s.park_until);
    for (size_t i = 0; i < 3; i++)
        EXPECT_EQ(s.f[i].mode, Mode::Hopping) << "rocket " << i;
    // Seeds swept: every rocket is found inside the window.
    for (uint32_t seed = 0; seed < 40; seed++)
    {
        Sim t;
        buildOrder(t.o_rocket);
        buildOrder(t.o_base);
        t.addRocket(1000 + seed * 7, seed * 977 + 5);
        t.r[0].st.bootstrap_left = 0;
        t.park = true;
        t.park_until = parkMs(t.o_base.n_active);
        t.run(0, t.park_until);
        EXPECT_EQ(t.f[0].mode, Mode::Hopping) << "seed " << seed;
    }
}

// A rocket on the session channel (not hopping) next to two hopping ones: its
// window is on the session channel and every frame of all three is heard.
TEST(BsHopFollowLoop, ARocketOnTheSessionChannelBesideHoppingOnes)
{
    Sim s;
    buildOrder(s.o_rocket);
    buildOrder(s.o_base);
    s.addRocket(1000, 31);
    s.addRocket(1167, 32, /*start_hopping=*/false);
    s.addRocket(1333, 33);
    s.warmup_end = 4000;
    s.run(0, 40000);
    EXPECT_EQ(s.f[1].mode, Mode::Home);
    for (size_t i = 0; i < 3; i++)
        EXPECT_EQ(s.r[i].heard, s.r[i].sent) << "rocket " << i;
}

// A rocket whose phase jumps onto another rocket's slot (a reboot or a
// release; here 260 ms earlier, onto rocket 0's phase plus 40 ms): the search
// turns find it, and then the two take turns, so both stay fresh (and get
// timed for the slot controller to move apart) instead of one going dark.
TEST(BsHopFollowLoop, ARocketOnAnotherRocketsPhaseIsFoundAndTakesTurns)
{
    Sim s;
    buildOrder(s.o_rocket);
    buildOrder(s.o_base);
    // Steps far apart: with equal steps (one rocket in 68 at random) two
    // rockets on one phase share every channel and collide on the air, which
    // the collision watch, not this scheduler, has to break up.
    s.addRocket(1000, 71);
    s.addRocket(1300, 5000);
    s.warmup_end = 4000;
    s.run(0, 10000);
    ASSERT_EQ(s.r[1].heard, s.r[1].sent);
    s.r[1].next_tx -= 260;
    s.run(10000, 30000);
    const uint32_t sent0 = s.r[0].sent, heard0 = s.r[0].heard;
    const uint32_t sent1 = s.r[1].sent, heard1 = s.r[1].heard;
    s.run(30000, 60000);
    EXPECT_GE((s.r[0].heard - heard0) * 10, (s.r[0].sent - sent0) * 4);   // 40 % or more each
    EXPECT_GE((s.r[1].heard - heard1) * 10, (s.r[1].sent - sent1) * 4);
}

// The search turns stop once a rocket has been missing for kLostTurnMs, so a
// rocket that is gone (landed out of range) does not cost the others a frame
// in four for ever.
TEST(BsHopFollowLoop, SearchTurnsStopForAGoneRocket)
{
    Sim s;
    buildOrder(s.o_rocket);
    buildOrder(s.o_base);
    s.addRocket(1000, 81);
    s.addRocket(1167, 82);
    s.warmup_end = 4000;
    s.run(0, 10000);
    s.r[1].next_tx = 0xFFFFFFFFu;   // gone
    s.run(10000, 10000 + kLostTurnMs + 2000);
    const uint32_t sent0 = s.r[0].sent, heard0 = s.r[0].heard;
    s.run(10000 + kLostTurnMs + 2000, 10000 + kLostTurnMs + 32000);
    EXPECT_EQ(s.r[0].heard - heard0, s.r[0].sent - sent0);
}

// A new channel set (cmd 15 after a scan, or a drift re-push): the base
// station's order changes first, then each rocket's as the push reaches it, a
// few hundred ms apart. An on-time frame goes on the channel the rocket's last
// frame named, and names one in the rocket's new order, so the base station
// keeps every rocket. Without that rule (the control run) a rocket's first
// frame after its switch is on a channel nobody listens to, and the base
// station's later predictions for it are wrong.
namespace {
uint32_t runChannelSetChange(bool keep_waited, uint32_t& sent, uint32_t& heard)
{
    Sim s;
    s.keep_waited = keep_waited;
    buildOrder(s.o_rocket);
    buildOrder(s.o_base);
    s.addRocket(1000, 91);
    s.addRocket(1167, 92);
    s.addRocket(1334, 93);
    s.warmup_end = 4000;
    s.run(0, 20000);
    LoraHopOrder o_new;
    buildOrder(o_new, /*extra_masked=*/12);
    s.o_base = o_new;
    uint32_t t = 20000;
    for (size_t i = 0; i < 3; i++)
    {
        s.run(t, t + 450);
        t += 450;
        s.r[i].o = &o_new;
    }
    s.run(t, 40000);
    sent = heard = 0;
    for (const SimRocket& r : s.r)
    {
        sent  += r.sent;
        heard += r.heard;
    }
    return s.drift_reports;
}
}  // namespace

TEST(BsHopFollowLoop, ANewChannelSetLosesNoRocket)
{
    uint32_t sent = 0, heard = 0;
    runChannelSetChange(/*keep_waited=*/true, sent, heard);
    EXPECT_GT(sent, 0u);
    EXPECT_EQ(heard, sent);

    runChannelSetChange(/*keep_waited=*/false, sent, heard);
    EXPECT_LT(heard * 10, sent * 9);   // the control loses more than a tenth
}
