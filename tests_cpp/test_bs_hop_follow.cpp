// Host tests for bs_hop_follow.h: the base station following several hopping
// rockets at once (decided 2026-12-10). The closed-loop cases model each rocket
// from LoraHopSchedule.h exactly as out_computer main.cpp drives it, and the
// base station's radio as one receiver that hears a frame only when it sat on
// the frame's channel for the whole of it.

#include <gtest/gtest.h>
#include <algorithm>

#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "RocketComputerTypes.h"
#include "LoraHopSchedule.h"
#include "bs_hop_follow.h"
#include "bs_tx_slots.h"
#include "bs_uplink_txwin.h"
#include "lora_slot_follow_policy.h"   // the rocket's turns (listening turns)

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
    uint32_t air_lost = 0;       // lost on the air (lose / lose_on)
    uint32_t miss_run = 0;       // frames in a row not heard, now
    uint32_t max_miss_run = 0;   // ...the longest such run
    uint32_t heard_run = 0;      // frames in a row heard, now
    uint32_t max_heard_run = 0;  // ...the longest such run
    uint32_t last_heard_start = 0;
};

struct Sim
{
    LoraHopOrder o_rocket;
    LoraHopOrder o_base;
    std::vector<SimRocket> r;
    Follow   f[3];
    bool     use[3] = {true, true, true};
    bool     in_flight[3] = {false, false, false};
    uint32_t flight_end = 0;   // when the last flight ended (0 = none)
    uint32_t flight_ms  = 0;   // and how long it took
    bool     park = false;
    uint32_t park_until = 0;
    uint32_t warmup_end = 0;
    uint32_t drift_reports = 0;
    uint8_t  base_ch = kHome;
    uint32_t base_ch_since = 0;   // when the base station's radio last moved
    // A frame is heard only if the radio was on its channel kRetuneMs before it
    // began (a retune, then the preamble), as well as for all of it.
    bool     settle_before = true;
    // main.cpp's rule: an on-time frame goes on the channel the radio waited on.
    bool     keep_waited = true;
    // main.cpp's receive hold (#2001): once a frame's header has arrived on
    // the channel the radio is on, neither a retune nor an uplink cuts it.
    bool     rx_hold = true;
    // A frame of rocket i is lost on the air (noise) when lose(i, frame_no) is
    // true, or lose_on(i, ch, frame_no), ch the channel it goes on.
    std::vector<uint32_t> frame_no;
    bool (*lose)(size_t, uint32_t) = nullptr;
    bool (*lose_on)(size_t, uint8_t, uint32_t) = nullptr;
    // Uplinks to rocket 0, as main.cpp times them (serviceUplink, hopUplinkPlan):
    // one per period, none during its start frames (inStartFrames), each in the
    // gap after its last frame heard and, with a second phase, after both
    // (listenBusy, hopAltPhase). While one is on the air the base station hears
    // nothing.
    uint8_t  ul_left  = 0;
    uint32_t ul_ready = 0;
    uint32_t ul_air   = 0;
    uint32_t ul_sent  = 0;
    uint32_t deaf_until = 0;
    uint32_t r0_heard_ms = 0;   // when rocket 0's last frame was heard
    // The slot controller's timing window of each rocket, fed as main.cpp
    // feeds it: every frame heard.
    bs_tx_slots::RocketSlot slot[3];
    uint32_t estimates[3] = {0, 0, 0};   // frames after which its window gave an estimate

    void queueUplinks(uint32_t t, uint8_t attempts)
    {
        ul_left  = attempts;
        ul_ready = t;
        ul_air   = bs_uplink_txwin::timeOnAirMs(16, 8, 250.0f, 5, 8) + 2u * kRetuneMs;
    }

    bool uplinkClear(uint32_t t) const
    {
        if (r.empty() || r0_heard_ms == 0) return true;
        bs_uplink_txwin::RocketPhase ph;
        ph.valid    = true;
        ph.start_ms = r[0].last_heard_start;
        ph.heard_ms = r0_heard_ms;
        if (inStartFrames(f[0], t, F)) return false;
        if ((uint32_t)(t - ph.heard_ms) < bs_uplink_txwin::kGapMarginMs) return false;
        if (!bs_uplink_txwin::clearOfRocket(t, ul_air, F, ph)) return false;
        if (listenBusy(f[0], t, F)) return false;
        if (f[0].alt_valid && f[0].timed)
        {
            bs_uplink_txwin::RocketPhase alt = ph;
            alt.start_ms = f[0].anchor_ms + (uint32_t)(int32_t)f[0].alt_off_ms;
            if (!bs_uplink_txwin::clearOfRocket(t, ul_air, F, alt)) return false;
        }
        return true;
    }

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

    // The radio caught this frame's header: on its channel from before it
    // began, and kHeaderMs into it (preamble and header at SF8/BW250).
    static constexpr uint32_t kHeaderMs = 25;
    bool rxHeld(uint32_t t) const
    {
        if (!rx_hold) return false;
        for (const SimRocket& s : r)
            if (s.on_air && s.f_ch == base_ch && (int32_t)(s.f_start - base_ch_since) >= 0 &&
                (uint32_t)(t - s.f_start) >= kHeaderMs)
                return true;
        return false;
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
            s.f_ok    = !(lose && lose(i, frame_no[i])) &&
                        !(lose_on && lose_on(i, s.f_ch, frame_no[i]));
            frame_no[i]++;
            if (t >= warmup_end) s.sent++;
            if (t >= warmup_end && !s.f_ok) s.air_lost++;
            s.next_tx += P;
        }
        // Two frames on one channel at once: both lost.
        for (size_t i = 0; i < r.size(); i++)
            for (size_t j = i + 1; j < r.size(); j++)
                if (r[i].on_air && r[j].on_air && r[i].f_ch == r[j].f_ch)
                    r[i].f_ok = r[j].f_ok = false;

        // The base station picks its channel, unless an uplink is on the air.
        const bool held = rxHeld(t);
        if (ul_left > 0 && (int32_t)(t - ul_ready) >= 0 && (int32_t)(t - deaf_until) >= 0 &&
            !held && uplinkClear(t))
        {
            deaf_until = t + ul_air;
            ul_ready   = t + P - 100u;   // the next attempt goes in the next period's gap
            ul_left--;
            ul_sent++;
        }
        const RxChoice c = chooseRx(f, use, r.size(), o_base, t, F,
                                    park && (int32_t)(t - park_until) < 0,
                                    in_flight, flight_end, flight_ms);
        const uint8_t ch_now = ((int32_t)(t - deaf_until) < 0) ? (uint8_t)0xFE
                             : held                           ? base_ch
                                                              : c.ch;
        if (ch_now != base_ch) base_ch_since = t;
        base_ch = ch_now;

        for (size_t i = 0; i < r.size(); i++)
        {
            SimRocket& s = r[i];
            if (!s.on_air) continue;
            if (base_ch != s.f_ch) s.f_ok = false;
            if (settle_before && t == s.f_start && (uint32_t)(t - base_ch_since) < kRetuneMs)
                s.f_ok = false;
            if (t + 1 == s.f_start + F)
            {
                s.on_air = false;
                if (s.f_start >= warmup_end)
                {
                    s.miss_run = s.f_ok ? 0u : s.miss_run + 1u;
                    if (s.miss_run > s.max_miss_run) s.max_miss_run = s.miss_run;
                    s.heard_run = s.f_ok ? s.heard_run + 1u : 0u;
                    if (s.heard_run > s.max_heard_run) s.max_heard_run = s.heard_run;
                }
                if (!s.f_ok) continue;
                s.last_heard_start = s.f_start;
                if (i == 0) r0_heard_ms = t + 1;
                if (s.f_start >= warmup_end) s.heard++;
                FrameIn in;
                in.next_ch_byte = s.f_byte;
                in.heard_ch     = s.f_ch;
                in.timed        = true;
                in.start_ms     = s.f_start;
                in.now_ms       = t + 1;
                if (onFrame(f[i], o_base, in)) drift_reports++;
                if (i < 3)
                {
                    uint16_t ref = 0;
                    uint32_t ref_start = 0;
                    slot[i].onFast((uint16_t)frame_no[i], s.f_start, t + 1);
                    if (slot[i].estimate(ref, ref_start)) estimates[i]++;
                }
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
    // A start-of-hopping frame after it: back on the schedule, after a window
    // on the session channel for the next start frame (nextWindow).
    in.next_ch_byte = o.order[28];
    in.start_ms += P;
    in.now_ms = in.start_ms + F;
    onFrame(f, o, in);
    EXPECT_FALSE(f.off_schedule);
    EXPECT_TRUE(startAnchor(f));
    EXPECT_EQ(nextWindow(f, o, in.now_ms, F).ch, kHome);
    const Window ws = nextWindow(f, o, in.start_ms + P + F + kTailMs, F);
    EXPECT_EQ(ws.k, 2u);
    EXPECT_EQ(ws.ch, o.order[29]);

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
    // Three frames missed (#2002: not two): from the fourth window on, every
    // other one tries the session channel, then one and two positions either
    // way in the order.
    EXPECT_EQ(nextWindow(f, o, 1000 + 3 * P - 50, F).ch, o.order[5]);      // k = 3: its order
    EXPECT_EQ(nextWindow(f, o, 1000 + 4 * P - 50, F).ch, kHome);           // k = 4
    EXPECT_EQ(nextWindow(f, o, 1000 + 5 * P - 50, F).ch, o.order[7]);      // k = 5: its order
    EXPECT_EQ(nextWindow(f, o, 1000 + 6 * P - 50, F).ch, o.order[2 + 6 + 1]);
    EXPECT_EQ(nextWindow(f, o, 1000 + 8 * P - 50, F).ch, o.order[2 + 8 - 1]);
    EXPECT_EQ(nextWindow(f, o, 1000 + 10 * P - 50, F).ch, o.order[2 + 10 + 2]);
    EXPECT_EQ(nextWindow(f, o, 1000 + 12 * P - 50, F).ch, o.order[2 + 12 - 2]);
    EXPECT_EQ(nextWindow(f, o, 1000 + 13 * P - 50, F).ch, o.order[2 + 13]);
    // The list ends inside kTryWindowMs even after a start-of-hopping frame
    // (try_after = LORA_HOP_BOOTSTRAP_FRAMES - 1).
    EXPECT_LT((LORA_HOP_BOOTSTRAP_FRAMES - 1u + kFirstTryWindow + 8u + 1u) * P, kTryWindowMs);
    // A hopping rocket keeps its windows past kStaleMs, for the whole list,
    // and silent for kTryWindowMs it has none.
    EXPECT_TRUE(nextWindow(f, o, 1102 + kStaleMs, F).valid);
    EXPECT_FALSE(nextWindow(f, o, 1102 + kTryWindowMs, F).valid);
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
    EXPECT_EQ(ledgerBudgetMs(F, 3, 1), 390u - 3u * F);   // 84 ms at SF8/BW250
    EXPECT_EQ(ledgerBudgetMs(200, 3, 1), 0u);
    EXPECT_EQ(ledgerWindowMs(69), 20000u);
    EXPECT_EQ(ledgerWindowMs(30), 15000u);
    EXPECT_EQ(ledgerWindowMs(0), 20000u);

    TxLedger l;
    const uint32_t W = 20000, B = ledgerBudgetMs(F, 3, 1);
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

// The room kept is for the rockets followed, each as often as it comes to a
// channel, and never for more than three frames: no setting has less than the
// flat three left it.
TEST(BsHopFollowLedger, BudgetCountsTheRocketsFollowed)
{
    EXPECT_EQ(ledgerBudgetMs(183, 1, 1), 207u);   // SF9/BW250, the focused rocket
    EXPECT_EQ(ledgerBudgetMs(183, 1, 2), 24u);    // ...in Taiwan, two visits a window
    EXPECT_EQ(ledgerBudgetMs(386, 1, 1), 4u);     // SF10/BW250
    EXPECT_EQ(ledgerBudgetMs(F, 1, 1), 288u);
    EXPECT_EQ(ledgerBudgetMs(F, 2, 1), 186u);
    EXPECT_EQ(ledgerBudgetMs(F, 0, 1), 288u);     // the one the command is for
    for (uint32_t frame : {16u, 56u, F, 112u, 183u, 345u, 386u})
        for (uint32_t rockets : {0u, 1u, 2u, 3u, 8u})
            for (uint32_t visits : {1u, 2u, 4u, UINT32_MAX})
                EXPECT_GE(ledgerBudgetMs(frame, rockets, visits),
                          (390u > 3u * frame) ? 390u - 3u * frame : 0u)
                    << frame << " x " << rockets << " x " << visits;
}

// ---- commands to one hopping rocket at the slow settings ---------------------

// One rocket hops at this setting, every frame heard, while the base station
// always has a command of len bytes to send, under serviceUplink's rules (one
// per channel visit, the ledger, the gap between two frames).
struct SlowLink
{
    uint32_t sent         = 0;   // transmissions in the first 5 s (8 are a whole command)
    uint32_t max_occupied = 0;   // the most airtime on one channel in the rule's window, both ends

    SlowLink(uint8_t sf, float bw, size_t len, uint32_t run_ms = 60000)
    {
        const auto toa = [&](size_t n) {
            return loraTimeOnAirMs(n, sf, bw, 5, LORA_TELEM_PREAMBLE_SYMS);
        };
        const uint32_t fast = toa(SIZE_OF_LORA_FAST), slow = toa(SIZE_OF_LORA_SLOW);
        const uint32_t air  = toa(len);
        LoraHopOrder o;
        uint8_t mask[LORA_SKIP_MASK_MAX_BYTES] = {0};
        loraHopOrderBuild(&o, NID, loraChannelCount(bw), mask);
        const uint32_t visits = loraHopVisitsPerWindow(o.n_active, 1, bw);

        struct Tx { uint32_t t; uint32_t air; uint8_t ch; };
        std::vector<Tx> txs;
        Follow   f;
        TxLedger ledger;
        bs_uplink_txwin::RocketPhase ph;
        uint32_t last_ul = 0;
        const uint32_t t0 = 1000;
        for (uint32_t t = t0; t < t0 + run_ms; t++)
        {
            const uint32_t n     = (t - t0) / P;
            const uint32_t f_air = loraFrameTypeForSlot((uint16_t)n) == LORA_FRAME_SLOW ? slow : fast;
            const uint32_t start = t0 + n * P;
            const uint8_t  ch    = o.order[n % o.n_active];
            const uint8_t  next  = o.order[(n + 1u) % o.n_active];
            if (t == start) txs.push_back({t, f_air, ch});
            if (t == start + f_air)
            {
                FrameIn in;
                in.next_ch_byte = next;
                in.heard_ch     = ch;
                in.timed        = true;
                in.start_ms     = start;
                in.now_ms       = t;
                onFrame(f, o, in);
                ph.valid        = true;
                ph.start_ms     = start;
                ph.heard_ms     = t;
                ph.heard_air_ms = (uint16_t)f_air;
            }
            uint8_t  to = kHome;
            uint32_t next_start = 0;
            if (last_ul != 0 && t - last_ul < 100u) continue;   // UPLINK_RETRY_INTERVAL_MS
            if (!listenChannel(f, o, t, to, next_start) || to == kHome) continue;
            if (!visitFree(f, next_start)) continue;
            if (!ledger.allows(to, air, t, ledgerWindowMs(o.n_active), ledgerBudgetMs(fast, 1, visits)))
                continue;
            if (t - ph.heard_ms < bs_uplink_txwin::kGapMarginMs) continue;
            if (!bs_uplink_txwin::clearOfRocket(t, air + 2u * kRetuneMs, fast, ph)) continue;
            ledger.add(to, air, t);
            onUplinkSent(f, next_start);
            last_ul = t;
            txs.push_back({t, air, to});
            if (t < t0 + 5000u) sent++;
            EXPECT_EQ(to, next) << "not the channel the rocket waits on";
            EXPECT_GE(t, start + f_air);
            EXPECT_LE(t + air, start + P);
        }
        for (const Tx& a : txs)
        {
            uint32_t sum = 0;
            for (const Tx& b : txs)
                if (b.ch == a.ch && b.t >= a.t && b.t - a.t < loraFhssWindowMs(bw)) sum += b.air;
            if (sum > max_occupied) max_occupied = sum;
        }
    }
};

constexpr size_t kShortest = 6;    // a heartbeat: the header alone
constexpr size_t kLongest  = LORA_UPLINK_MAX_PACKET;   // with the owner's mark

// A flat room for three frames held every one of these for good.
TEST(BsHopFollowLedger, ACommandReachesOneRocketAtTheSlowSettings)
{
    struct { uint8_t sf; float bw; } const at[] = {{9, 250.0f}, {8, 125.0f}, {10, 500.0f}};
    for (const auto& a : at)
        for (size_t len : {kShortest, (size_t)12, kLongest})
        {
            const SlowLink l(a.sf, a.bw, len);
            EXPECT_GE(l.sent, 8u) << "SF" << (int)a.sf << "/BW" << a.bw << " " << len << " bytes";
            EXPECT_LE(l.max_occupied, 390u) << "SF" << (int)a.sf << "/BW" << a.bw << " " << len << " bytes";
        }
}

// Every setting that offers hopping, in every region: is there room for a
// command to a single rocket? Where there is not, it is not the count of
// rockets: the rocket's own frames fill the channel's airtime. Those settings
// are named here, so one more of them is noticed; the rocket takes listening
// turns there, and only there, and in one every command fits.
TEST(BsHopFollowLedger, SettingsThatNeedListeningTurns)
{
    const uint8_t was = g_lora_active_region;
    size_t offered = 0, without = 0;
    for (uint8_t i = 0; i < LORA_REGION_COUNT; i++)
    {
        const LoraRegionProfile& p = kLoraRegionProfiles[i];
        loraSetActiveRegion(p.code);
        for (float bw : {125.0f, 250.0f, 500.0f})
            for (uint8_t sf = 5; sf <= 12; sf++)
            {
                if (loraHopDwellForLink(sf, bw, SIZE_OF_LORA_BUDGET, 5) == 0) continue;
                offered++;
                const auto toa = [&](size_t n) {
                    return loraTimeOnAirMs(n, sf, bw, 5, LORA_TELEM_PREAMBLE_SYMS);
                };
                const uint32_t visits = loraHopVisitsPerWindow(loraFhssMinChannels(bw), 1, bw);
                const uint32_t left   = ledgerBudgetMs(toa(SIZE_OF_LORA_FAST), 1, visits);
                const bool known = (sf == 10 && bw == 250.0f) || (sf == 9 && bw == 125.0f) ||
                                   (sf == 11 && bw == 500.0f) ||
                                   (sf == 9 && bw == 250.0f && visits == 2);   // Taiwan, Hong Kong
                EXPECT_EQ(loraHopNeedsListenTurns(sf, bw, 5), known)
                    << p.id << " SF" << (int)sf << "/BW" << bw;
                if (known)
                {
                    without++;
                    EXPECT_LT(left, toa(kShortest)) << p.id << " SF" << (int)sf << "/BW" << bw;
                    for (uint8_t n = loraFhssMinChannels(bw); n <= loraChannelCount(bw); n++)
                    {
                        // Taiwan and Hong Kong at their minimum of 10: a third
                        // visit begins just inside the window (listenBudgetMs).
                        const uint32_t turn = listenBudgetMs(toa(SIZE_OF_LORA_FAST), n, bw);
                        if (n == 10) EXPECT_LT(turn, toa(kShortest)) << p.id;
                        else         EXPECT_GE(turn, toa(kLongest))
                            << p.id << " SF" << (int)sf << "/BW" << bw << " " << (int)n << " channels";
                    }
                }
                else
                {
                    EXPECT_GE(left, toa(kLongest)) << p.id << " SF" << (int)sf << "/BW" << bw;
                }
            }
    }
    loraSetActiveRegion(was);
    EXPECT_GT(offered, 20u);
    EXPECT_GT(without, 0u);

    // SF10/BW250: nor is there time for one between two frames. The gap after
    // a FAST frame is 114 ms, 84 of it usable, and the shortest needs 140.
    const uint32_t fast = loraTimeOnAirMs(SIZE_OF_LORA_FAST, 10, 250.0f, 5, LORA_TELEM_PREAMBLE_SYMS);
    const uint32_t cmd  = loraTimeOnAirMs(kShortest, 10, 250.0f, 5, LORA_TELEM_PREAMBLE_SYMS);
    EXPECT_GT(fast + cmd + 2u * bs_uplink_txwin::kGapMarginMs + 2u * kRetuneMs, P);
}

TEST(BsHopFollowLedger, WhatIsLeftInAListeningTurn)
{
    EXPECT_EQ(listenBudgetMs(386, 68, 250.0f), 390u);   // SF10/BW250: the channel is free
    EXPECT_EQ(listenBudgetMs(366, 50, 125.0f), 390u);   // SF9/BW125, a 20 s window
    EXPECT_EQ(listenBudgetMs(304, 25, 500.0f), 390u);   // SF11/BW500
    EXPECT_EQ(listenBudgetMs(183, 13, 250.0f), 207u);   // Taiwan: its next visit stays
    EXPECT_EQ(listenBudgetMs(183, 11, 250.0f), 207u);
    EXPECT_EQ(listenBudgetMs(183, 10, 250.0f), 24u);    // ...and the one after
    EXPECT_EQ(listenBudgetMs(183, 0, 250.0f), 0u);
    // Two listening turns on one channel a short cycle apart share its airtime.
    EXPECT_EQ(ledgerWindowMs(12), 6000u);
    EXPECT_EQ(listenWindowMs(12, 250.0f), 10000u);
    EXPECT_EQ(listenWindowMs(68, 250.0f), 20000u);
    // A second command in one visit: in a listening turn, where no other visit
    // needs the airtime.
    EXPECT_TRUE(repeatInVisit(true, 1));
    EXPECT_FALSE(repeatInVisit(true, 2));
    EXPECT_FALSE(repeatInVisit(false, 1));
}

// ---- listening turns, both ends together --------------------------------------

namespace {

struct Setting
{
    uint8_t region;
    uint8_t sf;
    float   bw;
};

// Every setting of every region at which the rocket takes listening turns.
std::vector<Setting> listeningSettings()
{
    std::vector<Setting> v;
    const uint8_t was = g_lora_active_region;
    for (uint8_t i = 0; i < LORA_REGION_COUNT; i++)
    {
        loraSetActiveRegion(kLoraRegionProfiles[i].code);
        for (float bw : {125.0f, 250.0f, 500.0f})
            for (uint8_t sf = 5; sf <= 12; sf++)
                if (loraHopNeedsListenTurns(sf, bw, 5)) v.push_back({kLoraRegionProfiles[i].code, sf, bw});
    }
    loraSetActiveRegion(was);
    return v;
}

// One hopping rocket and one base station on the air, millisecond by
// millisecond. The rocket runs serviceLoRa's rules and the base station
// serviceHopRx's and serviceUplink's, with a command of len bytes always
// waiting. A frame is heard only if the base station's one radio sat on its
// channel from a retune before it to its end; a command arrives only if the
// rocket waited on its channel, not sending, for all of it.
struct ListenLink
{
    // What is on the air
    Setting  at;
    size_t   len          = kShortest;
    bool     rocket_new   = true;    // knows listening turns
    bool     base_new     = true;    // the same, and told the rocket so (cmd 10)
    bool     restarted    = false;   // the base station has not heard a SLOW frame yet
    uint32_t launch_ms    = 0;       // 0 = stays on the ground
    uint32_t land_ms      = 0;
    uint32_t lose_percent = 0;       // of the rocket's frames, on the air
    uint8_t  n_masked     = 0;       // channels skipped, from the bottom of the table
    std::vector<uint8_t> rocket_masks, base_masks;   // more of them, at one end only
    uint8_t  nid          = NID;
    uint32_t first_step   = 4711;    // where in the order the rocket starts
    uint32_t new_list_ms  = 0;       // from here the base station's commands carry its list (cmd 15)
    bool     repair       = true;    // it sends its list again when it sees that they differ

    // What came of it, from warm_ms on
    static constexpr uint32_t warm_ms = 10000;
    uint32_t sent = 0, heard = 0, lost_on_air = 0, counted_loss = 0;
    uint32_t sent_flight = 0, silent_flight = 0, silent_ground = 0, turns_ground = 0;
    uint32_t got_ground = 0, got_flight = 0, missed_cmds = 0;
    uint32_t covered = 0;            // frames the base station transmitted over
    uint32_t longest_wait = 0;       // on the ground, from one command that arrived to the next
    uint32_t max_occupied = 0;
    uint32_t max_unheard_run = 0;
    uint32_t max_silence  = 0;       // ms from one frame heard to the next, from the start on
    uint32_t drift_reports = 0;
    uint32_t list_taken_ms = 0;      // the rocket's list became the base station's
    uint32_t silence_after_list = 0; // from there to the next frame heard

    void run(uint32_t run_ms)
    {
        const uint8_t was = g_lora_active_region;
        loraSetActiveRegion(at.region);
        const auto toa = [&](size_t n) {
            return loraTimeOnAirMs(n, at.sf, at.bw, 5, LORA_TELEM_PREAMBLE_SYMS);
        };
        const uint32_t fast = toa(SIZE_OF_LORA_FAST), slow = toa(SIZE_OF_LORA_SLOW);
        const uint32_t cmd_air = toa(len);
        LoraHopOrder o;
        uint8_t mask[LORA_SKIP_MASK_MAX_BYTES] = {0};
        for (uint8_t i = 0; i < n_masked; i++) loraSkipMaskSet(mask, i);
        uint8_t mask_r[LORA_SKIP_MASK_MAX_BYTES], mask_b[LORA_SKIP_MASK_MAX_BYTES];
        memcpy(mask_r, mask, sizeof(mask));
        memcpy(mask_b, mask, sizeof(mask));
        for (uint8_t c : rocket_masks) loraSkipMaskSet(mask_r, c);
        for (uint8_t c : base_masks)   loraSkipMaskSet(mask_b, c);
        const bool same_lists = rocket_masks.empty() && base_masks.empty();
        LoraHopOrder r;   // the rocket's; o is the base station's
        loraHopOrderBuild(&r, nid, loraChannelCount(at.bw), mask_r);
        loraHopOrderBuild(&o, nid, loraChannelCount(at.bw), mask_b);
        const uint32_t visits = loraHopVisitsPerWindow(o.n_active, 1, at.bw);

        struct Tx { uint32_t t; uint32_t air; uint8_t ch; };
        std::vector<Tx> txs;

        // The rocket. Its schedule has begun: the base station heard a frame of it.
        LoraHopStepper          st;
        lora_slot_follow::State slot;           // free-running, as with one rocket at these settings
        loraHopStepperSeed(&st, first_step);
        uint16_t seq         = 0;
        uint32_t last_tx     = 1000 - P;
        const bool takes     = rocket_new && base_new;
        bool     listen_next = false, listened = false;
        uint8_t  named_ch    = 0;
        uint8_t  wait_ch     = 0;
        bool     have_wait   = false;
        bool     on_air      = false;
        uint32_t f_start = 0, f_end = 0;
        uint8_t  f_ch = 0, f_byte = 0, f_state = PRELAUNCH;
        uint16_t f_seq = 0;
        bool     f_slow = false, f_ok = false;
        uint32_t rnd = 12345, last_turn = 0;

        // The base station.
        Follow   f;
        TxLedger ledger;
        bs_uplink_txwin::RocketPhase ph;
        uint8_t  ch = kHome;
        uint32_t ch_since = 0, tx_end = 0, last_ul = 0;
        bool     tx = false, cmd_ok = false, slow_heard = !restarted, says = takes && slow_heard;
        uint8_t  heard_state = PRELAUNCH;
        int32_t  prev_seq = -1;
        uint32_t last_got = 0, unheard_run = 0, last_heard = 0;
        uint32_t push_ms = 0, pushes_left = 0;   // the list pushed again after a drift
        bool     tx_list = false;

        // The follow starts on the schedule: the first frame is given to it.
        for (uint32_t t = 1000; t < 1000 + run_ms; t++)
        {
            const bool warm   = t >= warm_ms;
            const bool flight = launch_ms != 0 && t >= launch_ms && t < land_ms;
            const uint8_t state = flight ? (uint8_t)INFLIGHT : (land_ms != 0 && t >= land_ms) ? (uint8_t)LANDED
                                                                                              : (uint8_t)PRELAUNCH;
            // ---- the rocket (serviceLoRa)
            if (on_air && t == f_end)
            {
                on_air = false;
                if (f_ok && !(lose_percent && (rnd = loraHopMix32(rnd + 1u)) % 100u < lose_percent))
                {
                    unheard_run = 0;
                    if (last_heard && t - last_heard > max_silence) max_silence = t - last_heard;
                    if (list_taken_ms && !silence_after_list) silence_after_list = t - list_taken_ms;
                    last_heard = t;
                    if (warm) heard++;
                    if (warm && prev_seq >= 0) counted_loss += (uint16_t)(f_seq - (uint16_t)prev_seq) - 1u;
                    prev_seq = f_seq;
                    if (f_slow) says = takes;
                    slow_heard  = slow_heard || f_slow;
                    heard_state = f_state;
                    FrameIn in;
                    in.next_ch_byte = f_byte;
                    in.heard_ch     = f_ch;
                    in.timed        = true;
                    in.start_ms     = f_start;
                    in.now_ms       = t;
                    in.may_listen   = base_new && loraHopNeedsListenTurns(at.sf, at.bw, 5) &&
                                      loraHopListensInState(f_state);
                    in.listens      = in.may_listen && says;
                    in.may_listen   = in.may_listen && !slow_heard;
                    in.seq          = f_seq;
                    if (onFrame(f, o, in))
                    {
                        drift_reports++;
                        EXPECT_FALSE(same_lists) << "mask drift";
                        if (repair && (push_ms == 0 || t - push_ms >= 30000u))   // CHSET_DRIFT_REPUSH_COOLDOWN_MS
                        {
                            push_ms     = t;
                            pushes_left = 8;
                        }
                    }
                    ph.valid        = true;
                    ph.start_ms     = f_start;
                    ph.heard_ms     = t;
                    ph.heard_air_ms = (uint16_t)(f_end - f_start);
                    ph.listen_next  = in.listens && loraHopListenTurnAfter(f_seq);
                }
                else
                {
                    if (f_ok && warm) lost_on_air++;
                    if (++unheard_run > max_unheard_run && warm) max_unheard_run = unheard_run;
                }
            }
            if (!on_air && lora_slot_follow::txDue(slot, t, last_tx, P))
            {
                bool skip = false;
                if (listen_next)
                {
                    listen_next = false;
                    skip = loraHopListensInState(state) && lora_slot_follow::skipTurn(slot, t, last_tx, P);
                    listened = skip;
                }
                if (warm && !flight) turns_ground++;
                if (skip)
                {
                    if (warm) (flight ? silent_flight : silent_ground)++;
                }
                else
                {
                    const bool     had = st.have_last;
                    const uint32_t before = st.step;
                    loraHopStepperAttempt(&st, t, P);
                    const bool on_time = had && have_wait && st.step == before + (listened ? 2u : 1u);
                    f_ch    = !on_time ? loraHopStepperChannel(&st, &r) : listened ? named_ch : wait_ch;
                    listened = false;
                    listen_next = takes && loraHopNeedsListenTurns(at.sf, at.bw, 5) &&
                                  loraHopListensInState(state) && loraHopListenTurnAfter(seq);
                    f_byte  = listen_next ? loraHopStepperAfterTurn(&st, &r) : loraHopStepperNextChannel(&st, &r);
                    f_seq   = seq;
                    f_state = state;
                    f_slow  = loraFrameTypeForSlot(seq) == LORA_FRAME_SLOW;
                    f_start = t;
                    f_end   = t + (f_slow ? slow : fast);
                    on_air  = true;
                    last_tx = t + (seq % 3u == 0 ? 1u : 0u);   // the loop's own time: the phase creeps
                    wait_ch  = loraHopStepperNextChannel(&st, &r);
                    named_ch = f_byte;
                    have_wait = true;
                    seq++;
                    txs.push_back({t, f_end - f_start, f_ch});
                    if (warm) sent++;
                    if (warm && flight) sent_flight++;
                    if (f.mode == Mode::Unknown) { ch = f_ch; ch_since = t - kRetuneMs; }
                    f_ok = !tx && ch == f_ch && t - ch_since >= kRetuneMs;
                    if (tx) covered++;
                    if (tx) cmd_ok = false;      // it does not hear while it sends
                }
                last_turn = t;
            }
            (void)last_turn;

            // ---- the base station
            if (tx && t == tx_end)
            {
                tx = false;
                if (cmd_ok)
                {
                    if (tx_list && list_taken_ms == 0)
                    {
                        list_taken_ms = t;
                        r = o;
                    }
                    if (warm && !flight)
                    {
                        got_ground++;
                        if (last_got != 0 && t - last_got > longest_wait) longest_wait = t - last_got;
                    }
                    if (warm && flight) got_flight++;
                    last_got = flight ? 0 : t;
                }
                else if (warm)
                {
                    missed_cmds++;
                }
            }
            if (flight) last_got = 0;
            if (tx || (on_air && f_ok)) continue;   // sending, or a frame on its way in

            // serviceUplink
            uint8_t  to = kHome;
            uint32_t next_start = 0;
            const bool go = [&] {
                if (last_ul != 0 && t - last_ul < 100u) return false;   // UPLINK_RETRY_INTERVAL_MS
                if (!listenChannel(f, o, t, to, next_start) || to == kHome) return false;
                if (listenBusy(f, t, fast)) return false;
                if (loraHopNeedsListenTurns(at.sf, at.bw, 5) && !(says && loraHopListensInState(heard_state)))
                    return false;                        // HopTxPlan::no_turns
                const bool turn = listenTurnNow(f, t);
                if (!visitFree(f, next_start) && !repeatInVisit(turn, visits)) return false;
                if (!ledger.allows(to, cmd_air, t,
                                   turn ? listenWindowMs(o.n_active, at.bw) : ledgerWindowMs(o.n_active),
                                   turn ? listenBudgetMs(fast, o.n_active, at.bw)
                                        : ledgerBudgetMs(fast, 1, visits)))
                    return false;
                if (t - ph.heard_ms < bs_uplink_txwin::kGapMarginMs) return false;
                const uint32_t need = cmd_air + 2u * kRetuneMs;
                if (f.alt_valid)
                {
                    bs_uplink_txwin::RocketPhase alt = ph;
                    alt.start_ms = f.anchor_ms + (uint32_t)(int32_t)f.alt_off_ms;
                    if (!bs_uplink_txwin::clearOfRocket(t, need, fast, alt)) return false;
                }
                return bs_uplink_txwin::clearOfRocket(t, need, fast, ph);
            }();
            if (go)
            {
                ledger.add(to, cmd_air, t);
                onUplinkSent(f, next_start);
                last_ul = t;
                tx_list = pushes_left > 0 || (new_list_ms != 0 && t >= new_list_ms);
                if (pushes_left > 0) pushes_left--;
                txs.push_back({t, cmd_air, to});
                if (ch != to) { ch = to; ch_since = t; }
                tx     = true;
                tx_end = t + cmd_air;
                cmd_ok = !on_air && to == wait_ch;
                continue;
            }
            // serviceHopRx
            const bool use = true;
            const uint8_t want = chooseRx(&f, &use, 1, o, t, fast, false).ch;
            if (want != ch && f.mode != Mode::Unknown) { ch = want; ch_since = t; }
        }
        max_silence = std::max(max_silence, 1000 + run_ms - last_heard);
        for (const Tx& a : txs)
        {
            // Not from before the rocket takes another list, or from the frame
            // after it (still on the channel named before), into the time after:
            // the order jumps then, at any setting, and a channel may come round
            // early that once.
            const uint32_t window = loraFhssWindowMs(at.bw);
            if (list_taken_ms && a.t < list_taken_ms + 2u * P && a.t + window > list_taken_ms) continue;
            uint32_t sum = 0;
            for (const Tx& b : txs)
                if (b.ch == a.ch && b.t >= a.t && b.t - a.t < window) sum += b.air;
            if (sum > max_occupied) max_occupied = sum;
        }
        loraSetActiveRegion(was);
    }
};

std::string nameOf(const Setting& s, size_t len = 0)
{
    std::string n = std::string(loraRegionProfile(s.region)->id) + " SF" + std::to_string(s.sf) +
                    "/BW" + std::to_string((int)s.bw);
    return len ? n + " " + std::to_string(len) + " bytes" : n;
}

}  // namespace

// On the ground every command arrives, short or long, about every 1.5 s, and
// every frame the rocket does send is heard: none is counted as lost, none is
// transmitted over, and no channel carries more than the rule allows.
TEST(BsListeningTurns, CommandsArriveOnTheGroundAndNoFrameIsLost)
{
    const std::vector<Setting> all = listeningSettings();
    ASSERT_GE(all.size(), 4u);
    for (const Setting& s : all)
        for (size_t len : {kShortest, (size_t)16, kLongest})
        {
            SCOPED_TRACE(nameOf(s, len));
            ListenLink l;
            l.at  = s;
            l.len = len;
            l.run(130000);
            // 120 s: 80 times two frames and a listening turn, with two
            // commands in each where a channel may carry both, else one (in
            // Taiwan and Hong Kong always one). At SF10/BW250 two of 16 bytes
            // are 404 ms, over the 390.
            const uint32_t air = loraTimeOnAirMs(len, s.sf, s.bw, 5, LORA_TELEM_PREAMBLE_SYMS);
            const bool two = 2u * air <= LORA_HOP_DWELL_BUDGET_MS && !(s.sf == 9 && s.bw == 250.0f);
            EXPECT_GE(l.got_ground, two ? 152u : 76u);
            EXPECT_EQ(l.missed_cmds, 0u);
            EXPECT_LE(l.longest_wait, 2700u);   // the slip: four frames in a row
            EXPECT_EQ(l.covered, 0u);
            EXPECT_EQ(l.heard, l.sent);
            EXPECT_EQ(l.counted_loss, 0u);
            EXPECT_NEAR((double)l.silent_ground / l.turns_ground, 1.0 / 3.0, 0.02);
            EXPECT_LE(l.max_occupied, 390u);
        }
}

// Fewer channels: a list with some masked off, down to the region's floor.
TEST(BsListeningTurns, TheAirtimeRuleHoldsAtEveryChannelCount)
{
    const uint8_t was = g_lora_active_region;
    for (const Setting& s : listeningSettings())
    {
        loraSetActiveRegion(s.region);
        const uint8_t n = loraChannelCount(s.bw), floor_n = loraFhssMinChannels(s.bw);
        for (uint8_t masked = 0; n - masked >= floor_n; masked = (uint8_t)(masked + (n > 40 ? 9 : 1)))
            for (size_t len : {kShortest, (size_t)16, kLongest})
            {
                SCOPED_TRACE(nameOf(s, len) + " " + std::to_string(n - masked) + " channels");
                ListenLink l;
                l.at       = s;
                l.len      = len;
                l.n_masked = masked;
                l.run(80000);
                EXPECT_LE(l.max_occupied, 390u);
                EXPECT_EQ(l.heard, l.sent);
                EXPECT_EQ(l.covered, 0u);
                if (n - masked == 10)
                {
                    EXPECT_EQ(l.got_ground, 0u);   // no room there (listenBudgetMs)
                }
                else
                {
                    // On 11 or 12 channels a long command can use up a channel's
                    // airtime for the listening turn a cycle on, a short one not.
                    EXPECT_GE(l.got_ground, 20u);
                    if (len != kLongest) EXPECT_LE(l.longest_wait, 2700u);
                    else                 EXPECT_LE(l.longest_wait, 7700u);
                }
            }
    }
    loraSetActiveRegion(was);
}

// In flight the rocket sends every turn, as ever, and gets no command. A launch
// costs at most the one frame a command may already be on top of.
TEST(BsListeningTurns, AFlightKeepsEveryFrame)
{
    for (const Setting& s : listeningSettings())
        for (uint32_t launch = 30000; launch < 31500; launch += 100)
        {
            SCOPED_TRACE(nameOf(s) + " launch at " + std::to_string(launch));
            ListenLink l;
            l.at        = s;
            l.len       = 16;
            l.launch_ms = launch;
            l.land_ms   = launch + 60000;
            l.run(130000);
            EXPECT_EQ(l.silent_flight, 0u);
            EXPECT_GE(l.sent_flight, 119u);
            EXPECT_LE(l.covered, 1u);
            EXPECT_GE(l.heard + 1u, l.sent);
            EXPECT_LE(l.counted_loss, 1u);
            EXPECT_LE(l.got_flight, 2u);        // those of the listening turn it launched in
            EXPECT_GE(l.got_ground, 35u);       // before the launch and after the landing, 60 s
        }
}

// One frame in five lost on the air: the rocket is still followed, commands
// still arrive, and none goes out on top of a frame.
TEST(BsListeningTurns, LostFramesDoNotUpsetThePattern)
{
    for (const Setting& s : listeningSettings())
    {
        SCOPED_TRACE(nameOf(s));
        ListenLink l;
        l.at           = s;
        l.len          = 16;
        l.lose_percent = 20;
        l.run(310000);
        EXPECT_EQ(l.covered, 0u);
        EXPECT_EQ(l.missed_cmds, 0u);
        EXPECT_GT(l.lost_on_air, 60u);
        // What the base station missed on top of what the air took.
        EXPECT_LE(l.sent - l.heard - l.lost_on_air, l.sent / 20u);
        EXPECT_LE(l.max_occupied, 390u);
        EXPECT_GE(l.got_ground, 150u);   // 200 listening turns, less those after a lost frame
        EXPECT_LE(l.max_unheard_run, 8u);
    }
}

// One end updated and the other not: no command arrives, as before, and the
// rocket is followed all the same.
TEST(BsListeningTurns, OneEndWithoutThemStaysAsItWas)
{
    for (const Setting& s : listeningSettings())
    {
        SCOPED_TRACE(nameOf(s));
        ListenLink old_rocket;
        old_rocket.at         = s;
        old_rocket.rocket_new = false;
        old_rocket.run(70000);
        EXPECT_EQ(old_rocket.got_ground, 0u);
        EXPECT_EQ(old_rocket.silent_ground, 0u);
        EXPECT_EQ(old_rocket.heard, old_rocket.sent);

        ListenLink old_base;
        old_base.at       = s;
        old_base.base_new = false;
        old_base.run(70000);
        EXPECT_EQ(old_base.got_ground, 0u);
        EXPECT_EQ(old_base.heard, old_base.sent);
        EXPECT_EQ(old_base.covered, 0u);
    }
}

// A listening turn is no miss: neither the search nor the lost-rocket turns
// start on it, and they start one missed frame later than it, not one earlier.
TEST(BsListeningTurns, AListeningTurnIsNoMiss)
{
    LoraHopOrder o;
    buildOrder(o);
    const auto heardFrame = [&](uint16_t seq, bool listens) {
        Follow f;
        FrameIn in;
        in.next_ch_byte = (listens && loraHopListenTurnAfter(seq)) ? o.order[7] : o.order[6];
        in.heard_ch     = o.order[5];
        in.timed        = true;
        in.start_ms     = 10000;
        in.now_ms       = 10345;
        in.listens      = listens;
        in.seq          = seq;
        EXPECT_FALSE(onFrame(f, o, in));
        return f;
    };
    const uint32_t A = 386;   // SF10/BW250
    uint32_t since = 0;

    const Follow plain = heardFrame(1, false);
    EXPECT_FALSE(listenTurnNow(plain, 10400));
    EXPECT_TRUE(searching(plain, 10000 + P + A + kTailMs + 1, A));
    EXPECT_TRUE(lost(plain, 10000 + 2 * P + A + kTailMs + 1, A, since));

    // After an odd seq the turn comes at once, after an even one a frame later.
    const Follow odd = heardFrame(1, true), even = heardFrame(2, true);
    EXPECT_TRUE(listenTurnNow(odd, 10400));
    EXPECT_TRUE(listenTurnNow(odd, 10999));
    EXPECT_FALSE(listenTurnNow(odd, 11000));   // the next frame is due
    EXPECT_FALSE(listenTurnNow(even, 10400));
    EXPECT_FALSE(searching(odd, 10000 + P + A + kTailMs + 1, A));
    EXPECT_TRUE(searching(odd, 10000 + 2 * P + A + kTailMs + 1, A));
    EXPECT_TRUE(searching(even, 10000 + P + A + kTailMs + 1, A));
    EXPECT_FALSE(lost(odd, 10000 + 2 * P + A + kTailMs + 1, A, since));
    EXPECT_FALSE(lost(even, 10000 + 2 * P + A + kTailMs + 1, A, since));
    EXPECT_TRUE(lost(even, 10000 + 3 * P + A + kTailMs + 1, A, since));

    // In the turn the rocket listens on the channel before the one it named, and
    // its next frame is two periods on.
    uint8_t  ch = 0;
    uint32_t next = 0;
    ASSERT_TRUE(listenChannel(odd, o, 10600, ch, next));
    EXPECT_EQ(ch, o.order[6]);
    EXPECT_EQ(next, 11000u);
    ASSERT_TRUE(listenChannel(even, o, 10600, ch, next));
    EXPECT_EQ(ch, o.order[7]);
    for (const Follow* f : {&plain, &odd, &even})
        for (uint32_t k = 0; k < 2u * N_CH; k++)
        {
            ASSERT_TRUE(channelAt(*f, o, k, ch));
            EXPECT_EQ(ch, o.order[(5 + k) % o.n_active]) << k;
            ASSERT_TRUE(channelAtOffset(*f, o, k, -2, ch));
            EXPECT_EQ(ch, o.order[(5 + k + o.n_active - 2) % o.n_active]) << k;
        }

    // Frames due by a period, against the pattern counted out.
    for (uint16_t seq : {(uint16_t)0, (uint16_t)1, (uint16_t)97, (uint16_t)98, (uint16_t)99, (uint16_t)65535})
    {
        const Follow f = heardFrame(seq, true);
        std::vector<bool> frame{true};     // period 0: the anchor
        for (uint16_t q = seq; frame.size() < 24; q++)
        {
            if (loraHopListenTurnAfter(q)) frame.push_back(false);
            frame.push_back(true);
        }
        uint32_t n = 0;
        for (uint32_t k = 1; k < 20; k++)
        {
            if (frame[k]) EXPECT_EQ(framePeriod(f, ++n), k) << seq;
            EXPECT_EQ(framesBy(f, k), n) << seq << " period " << k;
        }
    }
    EXPECT_EQ(framesBy(plain, 7), 7u);
    EXPECT_EQ(framePeriod(plain, 7), 7u);

    // Not after a start-of-hopping frame, one off the schedule, or one that
    // names no channel.
    for (uint8_t next_byte : {(uint8_t)LORA_NEXT_CH_NO_HOP, (uint8_t)LORA_NEXT_CH_HOP_OFFSCHEDULE, o.order[3]})
    {
        Follow f;
        FrameIn in;
        in.next_ch_byte = next_byte;
        in.heard_ch     = kHome;
        in.timed        = true;
        in.listens      = true;
        in.seq          = 1;
        (void)onFrame(f, o, in);
        EXPECT_FALSE(listenTurnNext(f)) << (int)next_byte;
    }
}

// The base station's list and the rocket's differ (a push that did not arrive, a
// rocket that kept another base station's): every frame is still heard, since
// each names the channel of the next one. A command may go out where the rocket
// does not listen; the list the base station sends again gets through.
TEST(BsListeningTurns, ListsThatDifferCostNoFrame)
{
    const uint8_t was = g_lora_active_region;
    for (const Setting& s : listeningSettings())
        for (uint32_t seed = 1; seed <= 12; seed++)
        {
            loraSetActiveRegion(s.region);
            const uint8_t  n    = loraChannelCount(s.bw);
            const uint32_t room = std::min<uint32_t>(10, n - loraFhssMinChannels(s.bw) - 1u);
            SCOPED_TRACE(nameOf(s) + " seed " + std::to_string(seed));
            ListenLink l;
            l.at         = s;
            l.len        = 16;
            l.nid        = (uint8_t)seed;
            l.first_step = loraHopMix32(seed) & 0xFFFFu;
            const uint32_t many = (seed % 3u == 0) ? room : 1u;
            for (uint32_t i = 0; i < many; i++)
            {
                if (seed % 2u) l.base_masks.push_back((uint8_t)(loraHopMix32(100u * seed + i) % n));
                else           l.rocket_masks.push_back((uint8_t)(loraHopMix32(100u * seed + i) % n));
            }
            l.run(130000);
            EXPECT_EQ(l.heard, l.sent);
            EXPECT_EQ(l.covered, 0u);
            EXPECT_LE(l.max_silence, 1200u);
            EXPECT_GT(l.drift_reports, 0u);
            EXPECT_NE(l.list_taken_ms, 0u);
            EXPECT_LE(l.max_occupied, 390u);

            // And if they stay apart: no command goes out on the channel the
            // rocket has just used, which its own order may give for the turn.
            ListenLink apart   = l;
            apart.repair       = false;
            apart.sent         = apart.heard = apart.covered = apart.got_ground = 0;
            apart.max_silence  = apart.max_occupied = apart.list_taken_ms = apart.silence_after_list = 0;
            apart.run(130000);
            EXPECT_EQ(apart.list_taken_ms, 0u);
            EXPECT_EQ(apart.heard, apart.sent);
            EXPECT_EQ(apart.covered, 0u);
            EXPECT_LE(apart.max_silence, 1200u);
            EXPECT_LE(apart.max_occupied, 390u);
            EXPECT_GE(apart.got_ground, 40u);
        }
    loraSetActiveRegion(was);
}

// The base station has heard no SLOW frame from this rocket yet (it restarted):
// the frames alone keep it in step, and commands start with the first SLOW one.
TEST(BsListeningTurns, ABaseStationThatRestartedKeepsUp)
{
    for (const Setting& s : listeningSettings())
        for (uint32_t step = 0; step < 40; step += 7)
        {
            SCOPED_TRACE(nameOf(s) + " from step " + std::to_string(step));
            ListenLink l;
            l.at         = s;
            l.len        = 16;
            l.restarted  = true;
            l.first_step = step;
            l.run(40000);
            EXPECT_EQ(l.heard, l.sent);
            EXPECT_LE(l.max_silence, 1200u);
            EXPECT_EQ(l.drift_reports, 0u);
            EXPECT_EQ(l.missed_cmds, 0u);
            EXPECT_GE(l.got_ground, 18u);
        }
}

// A new list the rocket takes in a listening turn: its next frame is on the
// channel it had named, and heard.
TEST(BsListeningTurns, ANewListTakenInATurnCostsNoFrame)
{
    const uint8_t was = g_lora_active_region;
    for (const Setting& s : listeningSettings())
        for (uint32_t seed = 1; seed <= 12; seed++)
        {
            loraSetActiveRegion(s.region);
            const uint8_t n = loraChannelCount(s.bw);
            SCOPED_TRACE(nameOf(s) + " seed " + std::to_string(seed));
            ListenLink l;
            l.at          = s;
            l.len         = 16;
            l.nid         = (uint8_t)seed;
            l.first_step  = loraHopMix32(seed) & 0xFFFFu;
            l.new_list_ms = 11000;
            for (uint32_t i = 0; i < 2; i++) l.base_masks.push_back((uint8_t)(loraHopMix32(77u * seed + i) % n));
            l.run(60000);
            ASSERT_NE(l.list_taken_ms, 0u);
            EXPECT_LE(l.silence_after_list, 1000u);
            EXPECT_EQ(l.heard, l.sent);
        }
    loraSetActiveRegion(was);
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

// A rocket whose phase jumps onto another rocket's slot (a release, or a slot
// move that went wrong; here 260 ms earlier, onto rocket 0's phase plus 40 ms):
// the search turns find it, and then the two take the periods in turn, so both
// get timed for the slot controller to move apart instead of one going dark.
//
// Their frames overlap, so the base station hears one a period, and since the
// hop bench of 2026-12-12 each rocket every other period. Before, the rocket in
// step kept the radio until its rival's windows ran out and a search turn found
// the rival, which then kept it in turn: blocks of 15 and 8 frames in this run,
// and on the bench 33 s without a frame from one rocket.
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
    const uint32_t est0 = s.estimates[0], est1 = s.estimates[1];
    s.r[0].max_miss_run = s.r[1].max_miss_run = 0;
    s.run(30000, 60000);
    const uint32_t periods = s.r[0].sent - sent0;
    const uint32_t h0 = s.r[0].heard - heard0, h1 = s.r[1].heard - heard1;
    EXPECT_EQ(h0 + h1, periods);                // a frame heard in every period
    EXPECT_EQ(h0 * 2, s.r[0].sent - sent0);     // half each
    EXPECT_EQ(h1 * 2, s.r[1].sent - sent1);
    EXPECT_EQ(s.r[0].max_miss_run, 1u);         // and never two missed in a row
    EXPECT_EQ(s.r[1].max_miss_run, 1u);
    // The slot controller times both: at one frame a second its window holds
    // an estimate after every frame.
    EXPECT_GE(s.estimates[0] - est0, h0 - 1);
    EXPECT_GE(s.estimates[1] - est1, h1 - 1);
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

// A rocket in flight keeps its frames (hop bench 2026-12-11: the turns for a
// restarted rocket took 8 of 41 V9 frames). Rocket 0 flies; rocket 1, on the
// ground, goes missing: no turn searches for it while rocket 0 is in flight.
// The control run (no flight) shows the turns would have cost frames.
namespace {
void runGroundRocketGoneDuringFlight(bool flying, uint32_t& sent, uint32_t& heard)
{
    Sim s;
    buildOrder(s.o_rocket);
    buildOrder(s.o_base);
    s.addRocket(1000, 81);
    s.addRocket(1167, 82);
    s.warmup_end = 4000;
    s.run(0, 10000);
    s.in_flight[0] = flying;
    s.r[1].next_tx = 0xFFFFFFFFu;   // gone (switched off, or restarting)
    const uint32_t sent0 = s.r[0].sent, heard0 = s.r[0].heard;
    s.run(10000, 40000);
    sent  = s.r[0].sent - sent0;
    heard = s.r[0].heard - heard0;
}
}  // namespace

TEST(BsHopFollowLoop, AFlyingRocketKeepsItsFramesFromASearchForAGroundRocket)
{
    uint32_t sent = 0, heard = 0;
    runGroundRocketGoneDuringFlight(true, sent, heard);
    EXPECT_GT(sent, 55u);
    EXPECT_EQ(heard, sent);

    runGroundRocketGoneDuringFlight(false, sent, heard);   // control: the turns run
    EXPECT_LT(heard + 8, sent);
}

// A rocket missing in flight still gets the turns while another flies (a drag
// race): the jump onto rocket 0's phase from ARocketOnAnotherRocketsPhase...,
// with both rockets in flight, is still found.
TEST(BsHopFollowLoop, ARocketMissingInFlightIsStillSearchedFor)
{
    Sim s;
    buildOrder(s.o_rocket);
    buildOrder(s.o_base);
    s.addRocket(1000, 71);
    s.addRocket(1300, 5000);
    s.in_flight[0] = s.in_flight[1] = true;
    s.warmup_end = 4000;
    s.run(0, 10000);
    ASSERT_EQ(s.r[1].heard, s.r[1].sent);
    s.r[1].next_tx -= 260;
    s.run(10000, 30000);
    const uint32_t sent1 = s.r[1].sent, heard1 = s.r[1].heard;
    s.run(30000, 60000);
    EXPECT_GE((s.r[1].heard - heard1) * 10, (s.r[1].sent - sent1) * 4);
}

// The turns resume after the flight, without the time it took: rocket 1
// restarts on the pad onto rocket 0's phase while rocket 0 flies for longer
// than kLostTurnMs. Rocket 0 keeps every frame in flight; once it lands rocket
// 1 is found. The control run (no end time) shows it would stay unheard.
namespace {
uint32_t runGroundRocketAfterFlight(bool give_end, uint32_t& flight_sent, uint32_t& flight_heard)
{
    Sim s;
    buildOrder(s.o_rocket);
    buildOrder(s.o_base);
    s.addRocket(1000, 71);
    s.addRocket(1300, 5000);
    s.warmup_end = 4000;
    s.run(0, 10000);
    s.in_flight[0] = true;
    s.r[1].next_tx -= 260;               // onto rocket 0's phase plus 40 ms
    const uint32_t sent0 = s.r[0].sent, heard0 = s.r[0].heard;
    const uint32_t land = 10000 + kLostTurnMs + 10000;
    s.run(10000, land);
    flight_sent  = s.r[0].sent - sent0;
    flight_heard = s.r[0].heard - heard0;
    s.in_flight[0] = false;
    if (give_end)
    {
        s.flight_end = land;
        s.flight_ms  = land - 10000;
    }
    const uint32_t heard1 = s.r[1].heard;
    s.run(land, land + 20000);
    return s.r[1].heard - heard1;
}
}  // namespace

TEST(BsHopFollowLoop, TurnsResumeAfterTheFlight)
{
    uint32_t sent = 0, heard = 0;
    const uint32_t found = runGroundRocketAfterFlight(true, sent, heard);
    EXPECT_EQ(heard, sent);              // the flight kept every frame
    EXPECT_GT(found, 10u);               // and rocket 1 is followed after it

    const uint32_t control = runGroundRocketAfterFlight(false, sent, heard);
    EXPECT_LT(control, 3u);
}

// A rocket gone long before the flight is not searched for again after it:
// only the flight's own time is left out of its kLostTurnMs.
TEST(BsHopFollowLoop, ARocketGoneBeforeTheFlightIsNotSearchedForAfterIt)
{
    Sim s;
    buildOrder(s.o_rocket);
    buildOrder(s.o_base);
    s.addRocket(1000, 81);
    s.addRocket(1167, 82);
    s.warmup_end = 4000;
    s.run(0, 10000);
    s.r[1].next_tx = 0xFFFFFFFFu;                    // gone at 10 s
    const uint32_t lift = 10000 + kLostTurnMs + 20000;
    s.run(10000, lift);                              // its turns ran out on the ground
    s.in_flight[0] = true;
    s.run(lift, lift + 30000);                       // a 30 s flight
    s.in_flight[0] = false;
    s.flight_end = lift + 30000;
    s.flight_ms  = 30000;
    const uint32_t sent0 = s.r[0].sent, heard0 = s.r[0].heard;
    s.run(lift + 30000, lift + 60000);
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

// ---- a second phase: an early frame, a slot adjust ---------------------------

// Hop bench 2026-12-11: the V9's first frame on its schedule came 108 ms early
// (cause not found), and the base station's windows, moved onto that frame,
// closed before every later frame had ended. A frame off the phase of a fresh
// rocket now keeps the old phase as a second one until the next frame shows
// which.
TEST(BsHopFollow, AnEarlyFrameKeepsTheOldPhase)
{
    LoraHopOrder o;
    buildOrder(o);
    Follow f;
    FrameIn in;
    in.timed = true;
    in.heard_ch = o.order[9];
    in.next_ch_byte = o.order[10];
    in.start_ms = 10457;
    in.now_ms = in.start_ms + F;
    onFrame(f, o, in);
    EXPECT_FALSE(f.alt_valid);
    // The next frame 108 ms early.
    in.heard_ch = o.order[10];
    in.next_ch_byte = o.order[11];
    in.start_ms = 10957 - 108;
    in.now_ms = in.start_ms + F;
    onFrame(f, o, in);
    EXPECT_EQ(f.anchor_ms, 10849u);
    ASSERT_TRUE(f.alt_valid);
    EXPECT_EQ(f.alt_off_ms, 108);
    // One window covers both: from the early phase's lead to the other's tail.
    Window w = nextWindow(f, o, in.now_ms, F);
    ASSERT_TRUE(w.valid);
    EXPECT_EQ(w.ch, o.order[11]);
    EXPECT_EQ(w.open_ms, 11349u - kLeadMs - kRetuneMs);
    EXPECT_EQ(w.close_ms, 11457u + F + kTailMs);
    // The next frame on the old grid: the anchor goes back, one phase again.
    in.heard_ch = o.order[11];
    in.next_ch_byte = o.order[12];
    in.start_ms = 11457;
    in.now_ms = in.start_ms + F;
    onFrame(f, o, in);
    EXPECT_EQ(f.anchor_ms, 11457u);
    EXPECT_FALSE(f.alt_valid);

    // A rocket that really moved (120 ms later): the old phase is kept until
    // its next frame lands on the new one.
    in.heard_ch = o.order[12];
    in.next_ch_byte = o.order[13];
    in.start_ms = 11957 + 120;
    in.now_ms = in.start_ms + F;
    onFrame(f, o, in);
    ASSERT_TRUE(f.alt_valid);
    EXPECT_EQ(f.alt_off_ms, -120);
    w = nextWindow(f, o, in.now_ms, F);
    EXPECT_EQ(w.open_ms, 12457u - kLeadMs - kRetuneMs);
    EXPECT_EQ(w.close_ms, 12577u + F + kTailMs);
    in.heard_ch = o.order[13];
    in.next_ch_byte = o.order[14];
    in.start_ms = 12577;
    in.now_ms = in.start_ms + F;
    onFrame(f, o, in);
    EXPECT_EQ(f.anchor_ms, 12577u);
    EXPECT_FALSE(f.alt_valid);

    // Silent for kStaleMs first: nothing says the old phase is still good.
    in.heard_ch = o.order[20];
    in.next_ch_byte = o.order[21];
    in.start_ms = 12577 + 7 * P + 200;
    in.now_ms = in.start_ms + F;
    onFrame(f, o, in);
    EXPECT_EQ(f.anchor_ms, in.start_ms);
    EXPECT_FALSE(f.alt_valid);
}

// A slot adjust on its way (expectPhase): the windows cover the target phase as
// well, and an uplink held for the rocket waits for the gap after both
// (listenBusy), where it waits on the same channel on either phase.
TEST(BsHopFollow, ASlotAdjustOnItsWayAddsItsTargetPhase)
{
    LoraHopOrder o;
    buildOrder(o);
    Follow f;
    FrameIn in;
    in.timed = true;
    in.heard_ch = o.order[9];
    in.next_ch_byte = o.order[10];
    in.start_ms = 10000;
    in.now_ms = 10102;
    onFrame(f, o, in);
    EXPECT_FALSE(listenBusy(f, 10500, F));   // one phase: never busy
    expectPhase(f, 10120, 20000);
    ASSERT_TRUE(f.alt_valid);
    EXPECT_EQ(f.alt_off_ms, 120);
    EXPECT_FALSE(listenBusy(f, 10300, F));
    EXPECT_TRUE(listenBusy(f, 10500, F));
    EXPECT_TRUE(listenBusy(f, 10500 + 120 + F + kTailMs - 1, F));
    EXPECT_FALSE(listenBusy(f, 10500 + 120 + F + kTailMs, F));
    uint8_t  ch = 0;
    uint32_t ns = 0;
    ASSERT_TRUE(listenChannel(f, o, 10300, ch, ns));
    EXPECT_EQ(ch, o.order[10]);
    EXPECT_EQ(ns, 10500u);

    // Frames on the old phase while the adjust may still land keep it.
    in.heard_ch = o.order[10];
    in.next_ch_byte = o.order[11];
    in.start_ms = 10500;
    in.now_ms = 10602;
    onFrame(f, o, in);
    ASSERT_TRUE(f.alt_valid);
    EXPECT_EQ(f.alt_off_ms, 120);
    // Its retries are over (expectPhaseUntil): from then on a frame on the old
    // phase drops it.
    expectPhaseUntil(f, 11602);
    in.heard_ch = o.order[11];
    in.next_ch_byte = o.order[12];
    in.start_ms = 11000;
    in.now_ms = 11102;
    onFrame(f, o, in);
    EXPECT_TRUE(f.alt_valid);
    in.heard_ch = o.order[12];
    in.next_ch_byte = o.order[13];
    in.start_ms = 11500;
    in.now_ms = 11602;
    onFrame(f, o, in);
    EXPECT_FALSE(f.alt_valid);

    // An adjust that lands: the next frame on the target phase moves the anchor.
    expectPhase(f, 11500 - 150, 30000);
    ASSERT_TRUE(f.alt_valid);
    EXPECT_EQ(f.alt_off_ms, -150);
    in.heard_ch = o.order[13];
    in.next_ch_byte = o.order[14];
    in.start_ms = 12000 - 150;
    in.now_ms = in.start_ms + F;
    onFrame(f, o, in);
    EXPECT_EQ(f.anchor_ms, 11850u);
    EXPECT_FALSE(f.alt_valid);
    // An adjust to the phase it is on adds nothing.
    expectPhase(f, 11850 + 5, 40000);
    EXPECT_FALSE(f.alt_valid);
}

// Silence recovery keeps off the radio while a hopping rocket heard within
// kLostHoldMs is being searched for (hop bench 2026-12-11: it took the radio
// for 82 s from 3 s after the lost rocket's last frame).
TEST(BsHopFollow, ALostHoppingRocketHoldsTheRadio)
{
    Follow fs[2];
    bool   use[2] = {true, true};
    EXPECT_FALSE(lostHopperHoldsRadio(fs, use, 2, 1000));   // nobody followed
    fs[1].mode = Mode::Hopping;
    fs[1].timed = true;
    fs[1].heard_ms = 5000;
    EXPECT_TRUE(lostHopperHoldsRadio(fs, use, 2, 5000 + kLostHoldMs - 1));
    EXPECT_FALSE(lostHopperHoldsRadio(fs, use, 2, 5000 + kLostHoldMs));
    use[1] = false;
    EXPECT_FALSE(lostHopperHoldsRadio(fs, use, 2, 6000));
    use[1] = true;
    fs[1].mode = Mode::Home;   // on the session channel: recovery's own case
    EXPECT_FALSE(lostHopperHoldsRadio(fs, use, 2, 6000));
}

// ---- the hop bench of 2026-12-11 ---------------------------------------------

// Its orders: network 240 at BW250, 69 channels, none masked on the base
// station (the session channel, 922.5 MHz, is no channel of the table), while
// the V9 kept a mask from another base station that drops channels 34 and 35.
namespace {
constexpr uint8_t kBenchNid = 240;

void buildBenchOrder(LoraHopOrder& o, bool v9_mask)
{
    uint8_t mask[LORA_SKIP_MASK_MAX_BYTES] = {0};
    if (v9_mask)
    {
        mask[34 / 8] |= (uint8_t)(1u << (34 % 8));
        mask[35 / 8] |= (uint8_t)(1u << (35 % 8));
    }
    loraHopOrderBuild(&o, kBenchNid, N_CH, mask);
}

uint8_t nextIn(const LoraHopOrder& o, uint8_t ch)
{
    const uint8_t p = loraHopOrderPos(&o, ch);
    return o.order[(p + 1u) % o.n_active];
}
}  // namespace

TEST(BsHopFollow, TheBenchOrders)
{
    LoraHopOrder base, v9;
    buildBenchOrder(base, false);
    buildBenchOrder(v9, true);
    EXPECT_EQ(base.n_active, 69u);
    EXPECT_EQ(v9.n_active, 67u);
    // The drift warnings of that bench: "idx=37 names next=11", "idx=30 names next=48".
    EXPECT_EQ(nextIn(base, 37), 34u);
    EXPECT_EQ(nextIn(base, 34), 11u);
    EXPECT_EQ(nextIn(base, 30), 35u);
    EXPECT_EQ(nextIn(base, 35), 48u);
    EXPECT_EQ(nextIn(v9, 37), 11u);
    EXPECT_EQ(nextIn(v9, 30), 48u);
}

// What a mask-drift re-push sends: a base station with no mask of its own
// (that bench's) sends every channel of the table active, laid out as
// out_computer's cmd 15 handler reads it, and a rocket that kept the stale
// mask builds the base station's order from it. One with a mask sends its own.
TEST(BsHopFollow, ADriftRepushCarriesTheBaseStationsChannelSet)
{
    const float bw = 250.0f;
    uint8_t own[LORA_SKIP_MASK_MAX_BYTES] = {0};
    own[12 / 8] |= (uint8_t)(1u << (12 % 8));
    uint8_t p[5 + LORA_SKIP_MASK_MAX_BYTES];
    memset(p, 0xAA, sizeof(p));
    size_t len = packDriftChannelSet(p, bw, N_CH, /*own_valid=*/false, own);
    ASSERT_EQ(len, 5u + (N_CH + 7u) / 8u);
    float pbw = 0.0f;
    memcpy(&pbw, p, 4);
    EXPECT_EQ(pbw, bw);
    EXPECT_EQ(p[4], N_CH);
    for (size_t i = 5; i < len; i++) EXPECT_EQ(p[i], 0u) << i;

    // The rocket (out_computer main.cpp, cmd 15): n and the mask bytes replace
    // what it kept, and its order is built over them.
    uint8_t rocket_mask[LORA_SKIP_MASK_MAX_BYTES] = {0};
    rocket_mask[34 / 8] |= (uint8_t)(1u << (34 % 8));
    rocket_mask[35 / 8] |= (uint8_t)(1u << (35 % 8));
    const uint8_t n = p[4];
    memset(rocket_mask, 0, sizeof(rocket_mask));
    memcpy(rocket_mask, p + 5, (n + 7u) / 8u);
    LoraHopOrder o_rocket, o_base;
    loraHopOrderBuild(&o_rocket, kBenchNid, n, rocket_mask);
    buildBenchOrder(o_base, false);
    ASSERT_EQ(o_rocket.n_active, o_base.n_active);
    EXPECT_EQ(memcmp(o_rocket.order, o_base.order, o_base.n_active), 0);

    // With a mask of its own for this table: that mask.
    len = packDriftChannelSet(p, bw, N_CH, /*own_valid=*/true, own);
    ASSERT_EQ(len, 5u + (N_CH + 7u) / 8u);
    EXPECT_EQ(memcmp(p + 5, own, len - 5), 0);
}

// A rocket whose order differs from the base station's (that bench's V9: two
// channels fewer). Each heard frame names the next channel, so the base
// station keeps it while it hears every frame; a frame lost right before a
// skipped channel leaves its prediction a step behind, and the rocket's own
// windows find it a step on (windowTry) a few frames later, every time.
TEST(BsHopFollowLoop, ARocketWhoseOrderDiffersIsFoundAgain)
{
    Sim s;
    buildBenchOrder(s.o_base, false);
    buildBenchOrder(s.o_rocket, true);
    s.addRocket(1457, 77);
    s.lose_on = [](size_t, uint8_t ch, uint32_t) { return ch == 37 || ch == 30; };
    s.warmup_end = 4000;
    s.run(0, 4000 + 3 * 67 * P + 200);   // three cycles of its order, no frame on the air at the end
    ASSERT_GE(s.r[0].air_lost, 6u);
    // Each frame lost before a skip costs four more: the base station's
    // order twice, the session channel's try, its order once more; then one
    // step on (#2002: the tries wait for a third miss).
    EXPECT_LE(s.r[0].max_miss_run, 5u);
    EXPECT_EQ(s.r[0].sent - s.r[0].heard, 5u * s.r[0].air_lost);
}

// #2002: a rocket still on its schedule that loses frames on the air, alone
// or two in a row (a burst, a base station stall), loses no more: the windows
// stay on its order until a third miss. With the tries from the third window,
// every two-frame loss cost a third frame.
TEST(BsHopFollowLoop, LossesOnTheAirCostNoMoreFrames)
{
    struct Case { uint32_t burst_every; uint32_t p_per_1000; };
    for (const Case c : {Case{40, 0}, Case{0, 20}})
    {
        static Case cur;
        static uint32_t seed;
        cur = c;
        seed = 7;
        Sim s;
        buildOrder(s.o_rocket);
        buildOrder(s.o_base);
        s.addRocket(1000, 71);
        s.lose = [](size_t, uint32_t n) {
            if (cur.burst_every != 0 && (n % cur.burst_every) < 2u) return true;
            seed = seed * 1103515245u + 12345u;
            return ((seed >> 8) % 1000u) < cur.p_per_1000;
        };
        s.warmup_end = 4000;
        s.run(0, 4000 + 2000 * P);
        ASSERT_GT(s.r[0].air_lost, 0u);
        EXPECT_EQ(s.r[0].sent - s.r[0].heard, s.r[0].air_lost)
            << "burst every " << c.burst_every << ", random " << c.p_per_1000 << "/1000";
    }
}

// That bench's sequence, as far as the receive scheduler goes (the slot
// controller, the drift re-push and silence recovery are not modeled: each
// has its own change and tests). The V10 hops in slot 1 in the base station's
// order. The V9 starts hopping in slot 0, at 457 ms on the base station's
// clock, with its stale mask; its first frame on its schedule comes 108 ms
// early; every frame it sends right before a skipped channel is lost; and from
// 40 s the V10 is silent for a minute, so the search turns take every fourth
// period. The V9 is never lost for long: before these changes it was lost
// from its early frame on.
TEST(BsHopFollowLoop, TheHopBench1211Sequence)
{
    Sim s;
    buildBenchOrder(s.o_base, false);
    buildBenchOrder(s.o_rocket, false);   // the V10's
    LoraHopOrder o_v9;
    buildBenchOrder(o_v9, true);
    s.addRocket(1124, 1207);              // V10, slot 1
    s.addRocket(2457, 101);               // V9, slot 0: start-of-hopping frames at 2457 .. 3457
    s.r[1].o = &o_v9;
    s.lose_on = [](size_t i, uint8_t ch, uint32_t) { return i == 1 && (ch == 37 || ch == 30); };
    s.warmup_end = 2400;
    s.run(0, 3800);
    s.r[1].next_tx -= 108;                // its first frame on its schedule: 3849
    s.run(3800, 3900);
    s.r[1].next_tx += 108;                // and on its grid again from 4457
    s.run(3900, 40000);
    EXPECT_EQ(s.f[1].mode, Mode::Hopping);
    const uint32_t v9_run_before = s.r[1].max_miss_run;
    s.r[0].next_tx = 0xFFFFFFFFu;         // the V10 goes silent
    s.run(40000, 100000);
    const uint32_t restart = 100000 + 124 + 500;
    s.r[0].next_tx = restart;             // and comes back on its phase
    s.run(100000, 160000);
    // Its start costs one frame: all three start frames are heard (the window
    // after each is on the session channel), then the early first hop frame
    // is missed while the window after the third waits there. Its longest run
    // before the V10 goes silent is a frame lost on 37 or 30 and the four its
    // order (it differs there) costs after it.
    EXPECT_LE(v9_run_before, 5u);
    // While the V10 is lost the turns take a frame in four from it, never two
    // in a row, nor one after a miss.
    EXPECT_LE(s.r[1].max_miss_run, 8u);
    EXPECT_GE(s.r[1].heard * 4, s.r[1].sent * 3);   // 75 % or more of its frames
    EXPECT_GT(s.r[0].heard, 0u);
}

// ---- a lost rocket at any phase ---------------------------------------------

// A rocket that went quiet for 2 s and came back at another phase (a reboot, or
// a move the base station did not order), beside one in step at phase 0. Its
// schedule counts periods, so it is at the step its old phase predicts. Every
// search holds one whole frame of it at any phase: on the hop bench of
// 2026-12-11 the searches switched at the base station's 500 ms boundaries,
// and a rocket whose frames straddled one (that bench's V9 at 457 ms; here
// phases 400 to 475) was never heard in them.
namespace {
uint32_t refindMs(uint32_t phase_to, uint32_t& r0_missed)
{
    Sim s;
    buildOrder(s.o_rocket);
    buildOrder(s.o_base);
    s.addRocket(1000, 61);     // in step at phase 0
    s.addRocket(1250, 5000);   // steps far apart: no collisions on the air
    s.warmup_end = 4000;
    s.run(0, 10000);
    const uint32_t back = 12000 + phase_to;
    s.r[1].next_tx = back;
    const uint32_t heard1 = s.r[1].heard;
    const uint32_t sent0 = s.r[0].sent, heard0 = s.r[0].heard;
    uint32_t t = 10000;
    for (; t < 70000; t += 50)
    {
        s.run(t, t + 50);
        if (s.r[1].heard > heard1) break;
    }
    r0_missed = (s.r[0].sent - sent0) - (s.r[0].heard - heard0);
    return t + 50 - back;
}
}  // namespace

TEST(BsHopFollowLoop, ALostRocketIsFoundAtAnyPhase)
{
    for (uint32_t ph = 0; ph < P; ph += 25)
    {
        uint32_t r0_missed = 0;
        const uint32_t ms = refindMs(ph, r0_missed);
        // Over the other rocket's frames only the search turns hear it: they
        // start once it is stale, a turn in four periods, its own every other.
        EXPECT_LE(ms, 6500u) << "phase " << ph;
        EXPECT_LE(r0_missed, 3u) << "phase " << ph;
    }
}

// A slot adjust to a hopping rocket (serviceTxSlotsOnFrame): the base station
// cannot tell when, or whether, the uplink reaches the rocket, so its windows
// cover the target phase too (expectPhase) until a frame lands on one. Rocket 1
// takes a +100 ms adjust 1.3 s after it went into the queue: with expectPhase
// every frame of both rockets is heard; without it (the control), frames after
// the move are missed until a search finds the rocket.
namespace {
void runSlotAdjust(bool expect, uint32_t& missed0, uint32_t& missed1)
{
    Sim s;
    buildOrder(s.o_rocket);
    buildOrder(s.o_base);
    s.addRocket(1000, 41);
    s.addRocket(1167, 5042);
    s.warmup_end = 4000;
    s.run(0, 10000);
    // Queued at 10000 from rocket 1's frame at 9667: to 9767's grid.
    if (expect) expectPhase(s.f[1], 9667 + 100, 10000 + 10000);
    s.run(10000, 11300);
    s.r[1].next_tx += 100;   // the adjust reached it
    s.run(11300, 14000);
    if (expect) expectPhaseUntil(s.f[1], 14000 + 2 * P);   // its retries are over
    s.run(14000, 30000);
    missed0 = s.r[0].sent - s.r[0].heard;
    missed1 = s.r[1].sent - s.r[1].heard;
}
}  // namespace

TEST(BsHopFollowLoop, ASlotAdjustLosesNoFrame)
{
    uint32_t missed0 = 0, missed1 = 0;
    runSlotAdjust(/*expect=*/true, missed0, missed1);
    EXPECT_EQ(missed0, 0u);
    EXPECT_EQ(missed1, 0u);
    runSlotAdjust(/*expect=*/false, missed0, missed1);
    EXPECT_GT(missed1, 0u);   // the control
}

// ---- a hop start after a loop stall ------------------------------------------

// One rocket at READY on the session channel (frames that do not hop; the base
// station follows it there on its grid) starts hopping as it goes to
// PRELAUNCH, and its first start frame goes out `late` ms after its grid point.
// On the hop bench of 2026-12-11 (06:31) the flight log's pre-create held the
// V9's LoRa service 405 ms, which the base station's wrapped view reads as a
// frame 95 ms early; it anchored on that frame and lost the rocket for 47 s.
// The rocket's grid brings every frame after the late one back (the next one
// waits for the late one to end). The slot controller sends an adjust only
// when the late frame reads as early (late > P/2: the earliest of its last
// four frames), to the rocket's own grid. That is the worst case: since the
// bench at 09:51 that day, a rocket locked on its slot gets no adjust for one
// late frame, only a check of a fresh window (bs_tx_slots), so no uplinks
// beyond the heartbeat. `fresh_before`: the base station was
// following the rocket at READY. `grid_phase`: where the rocket's grid sits on
// the base station's clock (the bench had it near 448 ms, where the old search
// turns, one period of the base station's own clock each, cut every frame).
// `lose_after`: frames right after the late one lost on the air. Returns the
// longest run of missed frames from the late one on, and the misses in all.
//
// The code before this fix (main b6a1c131), in this model with READY
// followed: every frame of the 30 s missed at 15 of 72 grid phases (7 ms
// apart, 399 among them) after a stall of 405 or 450 ms, and at 4 and 15 of
// them after 40 and 120 ms; 4 frames at the luckiest phase.
namespace {
uint32_t g_lose_from = 0;
uint32_t g_lose_n    = 0;
bool loseAfterLate(size_t, uint32_t n) { return n >= g_lose_from && n < g_lose_from + g_lose_n; }

uint32_t hopStartMissRun(uint32_t late, bool fresh_before, uint32_t& missed,
                         uint32_t grid_phase = 1, uint32_t lose_after = 0)
{
    Sim s;
    buildOrder(s.o_rocket);
    buildOrder(s.o_base);
    s.addRocket(1000 + grid_phase, 27588, /*start_hopping=*/false);
    const uint32_t g0 = 10000 + grid_phase;   // the grid point the first start frame was due on
    s.warmup_end = g0;
    s.run(0, g0);
    if (!fresh_before) s.f[0] = Follow{};   // nothing heard at READY
    SimRocket& r = s.r[0];
    r.hopping = true;
    loraHopStepperStart(&r.st);
    r.next_tx = g0 + late;
    g_lose_from = s.frame_no[0] + 1;
    g_lose_n    = lose_after;
    s.lose      = lose_after ? loseAfterLate : nullptr;
    s.run(g0, g0 + late + 1);                 // the late frame goes
    const uint32_t ends   = g0 + late + F;
    const uint32_t second = (ends < g0 + P) ? g0 + P : ends + 1;
    r.next_tx = second;
    s.run(g0 + late + 1, ends + 1);           // the base station hears it
    // The slot adjust (4 attempts) when the late frame reads as early, else the
    // heartbeat the base station sends a rocket it starts following (2).
    if (late > P / 2 && fresh_before)
    {
        expectPhase(s.f[0], g0 + P, ends + 1 + 2000);
        s.queueUplinks(ends + 1, 4);
    }
    else
    {
        s.queueUplinks(ends + 1, 2);
    }
    s.run(ends + 1, second + 1);              // the next one goes
    r.next_tx = g0 + 2 * P;                   // ...and the grid holds after it
    s.run(second + 1, g0 + 30000);            // 30 s: the old code lost 47 s on the bench
    missed = r.sent - r.heard;
    return r.max_miss_run;
}

const uint32_t kStalls[] = {0u, 10u, 40u, 120u, 200u, 249u, 250u, 251u, 300u, 405u, 450u, 499u};

std::vector<uint32_t> gridPhases()
{
    std::vector<uint32_t> v;
    for (uint32_t g = 0; g < P; g += 50) v.push_back(g);
    v.push_back(399);   // the probe's worst for the old code
    v.push_back(448);   // the bench's (base 398901 ms <-> V9 49954 ms, grid at 1 mod 500)
    return v;
}
}  // namespace

TEST(BsHopFollowLoop, AHopStartAfterALoopStallIsFollowed)
{
    for (uint32_t gp : gridPhases())
        for (uint32_t late : kStalls)
        {
            uint32_t missed = 0;
            const uint32_t run = hopStartMissRun(late, /*fresh_before=*/true, missed, gp);
            // The next start frame is heard on the session channel and puts
            // the follow on the rocket's grid; the first hop frame is the one
            // a window on the session channel can cost (nextWindow).
            EXPECT_LE(run, 1u) << "late " << late << " grid phase " << gp;
            EXPECT_LE(missed, 1u) << "late " << late << " grid phase " << gp;
        }
}

// The same with nothing heard before it (a base station that came up during the
// start frames): the late frame anchors alone, and the next start frame, heard
// on the session channel with no uplink in its way (inStartFrames), re-times it.
TEST(BsHopFollowLoop, AHopStartAfterALoopStallIsFoundWithoutReady)
{
    for (uint32_t gp : gridPhases())
        for (uint32_t late : kStalls)
        {
            uint32_t missed = 0;
            const uint32_t run = hopStartMissRun(late, /*fresh_before=*/false, missed, gp);
            EXPECT_LE(run, 1u) << "late " << late << " grid phase " << gp;
            EXPECT_LE(missed, 1u) << "late " << late << " grid phase " << gp;
        }
}

// With the start frames after the late one lost on the air, the phase it was
// followed on at READY (settlePhase's second phase) holds the windows.
TEST(BsHopFollowLoop, AHopStartAfterALoopStallSurvivesLostStartFrames)
{
    for (uint32_t lose : {1u, 2u})
        for (uint32_t gp : gridPhases())
            for (uint32_t late : kStalls)
            {
                uint32_t missed = 0;
                const uint32_t run = hopStartMissRun(late, /*fresh_before=*/true, missed, gp, lose);
                EXPECT_LE(run, 2u) << "lost " << lose << " late " << late << " grid phase " << gp;
                EXPECT_LE(missed, lose + 1u) << "lost " << lose << " late " << late
                                             << " grid phase " << gp;
            }
}

// ---- a restarted rocket on another rocket's phase (hop bench 2026-12-12) -------
//
// Run 3 of the bench: the V10 was power-cycled while the V9 hopped. It came
// back free-running, on the session channel, 22 ms after the V9's phase, so
// each period held one frame of each, overlapping, on two channels. The base
// station heard the V10 and no V9 frame for 33 s; when the V10 then started
// hopping, still on that phase, it heard the V9 and no V10 frame for 33 s.
namespace {
struct Restart
{
    Sim      s;
    uint32_t sent0 = 0, heard0 = 0, sent1 = 0, heard1 = 0, est0 = 0, est1 = 0;

    // Two hopping rockets in their slots; rocket 1 goes off at 20 s and comes
    // back at 30 s on the session channel, off_ms after rocket 0's phase.
    explicit Restart(uint32_t off_ms)
    {
        buildOrder(s.o_rocket);
        buildOrder(s.o_base);
        s.addRocket(1000, 71);
        s.addRocket(1167, 5000);
        s.warmup_end = 4000;
        s.run(0, 20000);
        s.r[1].next_tx = 0xFFFFFFFFu;
        s.run(20000, 30000);
        loraHopStepperSeed(&s.r[1].st, 5000);
        s.r[1].hopping    = false;
        s.r[1].wait_valid = false;
        s.r[1].next_tx    = 30000 + off_ms;
        mark();
    }
    void mark()
    {
        sent0 = s.r[0].sent;  heard0 = s.r[0].heard;
        sent1 = s.r[1].sent;  heard1 = s.r[1].heard;
        est0 = s.estimates[0];  est1 = s.estimates[1];
        s.r[0].max_miss_run = s.r[1].max_miss_run = 0;
        s.r[0].miss_run = s.r[1].miss_run = 0;
    }
    void startHopping()
    {
        loraHopStepperStart(&s.r[1].st);
        s.r[1].hopping = true;
    }
    uint32_t h0() const { return s.r[0].heard - heard0; }
    uint32_t h1() const { return s.r[1].heard - heard1; }
    uint32_t n0() const { return s.r[0].sent - sent0; }
    uint32_t n1() const { return s.r[1].sent - sent1; }
    uint32_t e0() const { return s.estimates[0] - est0; }
    uint32_t e1() const { return s.estimates[1] - est1; }
};
}  // namespace

// The restarted rocket waits on the session channel for its fix. The two take
// the periods in turn: neither goes dark, and the slot controller's window
// (bs_tx_slots::kWindow frames no older than kWindowAgeMs) fills for both, so
// it can move one. On main 6bf6239d rocket 0 was heard 4 times in 60 frames.
TEST(BsHopFollowLoop, ARestartedRocketOnAHoppingRocketsPhaseTakesTurns)
{
    for (uint32_t off : {0u, 22u, 40u, 60u, 90u, 400u, 460u, 480u})
    {
        Restart b(off);
        b.s.run(30000, 35000);   // found on the session channel by a search turn
        b.mark();
        b.s.run(35000, 65000);
        EXPECT_EQ(b.s.f[1].mode, Mode::Home) << "off " << off;
        EXPECT_EQ(b.h0() + b.h1(), b.n0()) << "off " << off;   // a frame heard in every period
        EXPECT_EQ(b.h0() * 2, b.n0()) << "off " << off;
        EXPECT_EQ(b.h1() * 2, b.n1()) << "off " << off;
        EXPECT_EQ(b.s.r[0].max_miss_run, 1u) << "off " << off;
        EXPECT_EQ(b.s.r[1].max_miss_run, 1u) << "off " << off;
        // An estimate after every frame (the first three fill the window).
        EXPECT_GE(b.e0() + 3, b.h0()) << "off " << off;
        EXPECT_GE(b.e1() + 3, b.h1()) << "off " << off;
    }
}

// Far enough apart for the radio to hear one frame and be on the next one's
// channel a retune before it starts, both are heard every period, as before:
// their windows overlap, their frames do not.
TEST(BsHopFollowLoop, ARestartedRocketClearOfTheOthersFramesLosesNothing)
{
    for (uint32_t off : {110u, 130u, 167u, 250u, 390u})
    {
        Restart b(off);
        b.s.run(30000, 35000);
        b.mark();
        b.s.run(35000, 65000);
        EXPECT_EQ(b.h0(), b.n0()) << "off " << off;
        EXPECT_EQ(b.h1(), b.n1()) << "off " << off;
    }
}

// ...and when it starts hopping, still on that phase (the slot controller did
// not move it on the bench: it waited for name beacons the base station never
// heard). On main 6bf6239d the restarted rocket was heard once in 80 frames at
// 60 ms, and rocket 0 19 times in 80 at 22 ms.
TEST(BsHopFollowLoop, ARestartedRocketOnAHoppingRocketsPhaseStartsHopping)
{
    for (uint32_t off : {0u, 22u, 40u, 60u, 90u, 400u, 460u, 480u})
    {
        Restart b(off);
        b.s.run(30000, 60000);
        b.startHopping();
        b.s.run(60000, 64000);   // its start frames, on the session channel
        b.mark();
        b.s.run(64000, 100000);
        EXPECT_EQ(b.s.f[1].mode, Mode::Hopping) << "off " << off;
        EXPECT_GE((b.h0() + b.h1()) * 100, b.n0() * 97) << "off " << off;
        EXPECT_GE(b.h0() * 100, b.n0() * 47) << "off " << off;
        EXPECT_GE(b.h1() * 100, b.n1() * 47) << "off " << off;
        EXPECT_LE(b.s.r[0].max_miss_run, 2u) << "off " << off;
        EXPECT_LE(b.s.r[1].max_miss_run, 2u) << "off " << off;
    }
}

// A rocket on another's phase that stops (switched off again) costs the other
// rocket three frames: its turn and the period after (two in a row), then it
// yields, and the one window it keeps five periods on. After that only the
// search turns for it take frames, one in four (kTurnEvery).
TEST(BsHopFollowLoop, ARocketThatStopsOnAnotherRocketsPhaseCostsThreeFrames)
{
    for (int hop = 0; hop < 2; hop++)
        for (uint32_t off : {22u, 60u, 460u})
        {
            Restart b(off);
            b.s.run(30000, 40000);
            if (hop) b.startHopping();
            b.s.run(40000, 60000);
            b.s.r[1].next_tx = 0xFFFFFFFFu;
            b.s.run(60000, 60600);   // their last turns
            b.mark();
            b.s.run(60600, 60000 + kStaleMs);
            EXPECT_GE(b.h0() + 3, b.n0()) << "off " << off << " hop " << hop;
            EXPECT_LE(b.s.r[0].max_miss_run, 2u) << "off " << off << " hop " << hop;
            b.mark();
            b.s.run(60000 + kStaleMs, 60000 + kStaleMs + 20000);
            EXPECT_GE(b.h0() * kTurnEvery + 4, b.n0() * (kTurnEvery - 1)) << "off " << off << " hop " << hop;
            EXPECT_LE(b.s.r[0].max_miss_run, 1u) << "off " << off << " hop " << hop;
        }
}

// Frames lost on the air while two rockets take turns. One: the rocket gets
// the next period as well and is heard there. Two or three in a row (its turn
// and the period after): it has gone quiet and yields, but for the window five
// periods after its last frame, where it is heard again.
namespace {
bool loseRocket0(size_t i, uint32_t n)
{
    return i == 0 && n >= g_lose_from && n < g_lose_from + g_lose_n;
}
}  // namespace

TEST(BsHopFollowLoop, AFrameLostOnTheAirDuringTurnsGetsTheNextPeriod)
{
    for (uint32_t lost : {1u, 2u, 3u})
        for (int hop = 0; hop < 2; hop++)
            for (uint32_t off : {22u, 60u, 460u})
            {
                Restart b(off);
                b.s.run(30000, 40000);
                if (hop) b.startHopping();
                b.s.run(40000, 60000);
                b.mark();
                g_lose_from = b.s.frame_no[0] + 1;
                g_lose_n    = lost;
                b.s.lose    = loseRocket0;
                b.s.run(60000, 90000);
                const uint32_t run0 = b.s.r[0].max_miss_run;
                if (lost == 1) EXPECT_LE(run0, 2u) << "off " << off << " hop " << hop;
                else           EXPECT_LE(run0, 4u) << "off " << off << " hop " << hop;
                EXPECT_LE(b.s.r[1].max_miss_run, 2u) << "off " << off << " hop " << hop;
                b.mark();
                b.s.lose = nullptr;
                b.s.run(90000, 110000);   // and they take turns again
                EXPECT_EQ(b.h0() + b.h1(), b.n0()) << "off " << off << " hop " << hop;
                EXPECT_LE(b.s.r[0].max_miss_run, 1u) << "off " << off << " hop " << hop;
                EXPECT_LE(b.s.r[1].max_miss_run, 1u) << "off " << off << " hop " << hop;
            }
}

// Three rockets on one phase (two of them moved onto the third's): a period
// each in turn, and the one that was out of step is found by the search turns
// although the other two's windows are open in every period.
TEST(BsHopFollowLoop, ThreeRocketsOnOnePhaseTakeTurns)
{
    for (int hop = 0; hop < 2; hop++)
    {
        Sim s;
        buildOrder(s.o_rocket);
        buildOrder(s.o_base);
        s.addRocket(1000, 71);
        s.addRocket(1167, 5000, hop != 0);
        s.addRocket(1333, 900);
        s.warmup_end = 4000;
        s.run(0, 10000);
        s.r[1].next_tx -= 140;
        s.r[2].next_tx -= 280;
        s.run(10000, 40000);
        uint32_t sent[3], heard[3];
        for (size_t i = 0; i < 3; i++)
        {
            sent[i]  = s.r[i].sent;
            heard[i] = s.r[i].heard;
            s.r[i].max_miss_run = s.r[i].miss_run = 0;
        }
        s.run(40000, 70000);
        for (size_t i = 0; i < 3; i++)
        {
            EXPECT_EQ((s.r[i].heard - heard[i]) * 3, s.r[i].sent - sent[i]) << "rocket " << i;
            EXPECT_EQ(s.r[i].max_miss_run, 2u) << "rocket " << i;
        }
    }
}

// Between windows the radio takes the session channel and a searched rocket's
// channel in turn, a dwell each. A rocket on the session channel sends its name
// beacon every 2 s, two dwells: with a round of two dwells the beacons all fell
// in the same one (hop bench 2026-12-12: no V10 beacon in 37 s while the V9 was
// searched for). The round is odd, so the session channel has the radio for one
// beacon in three or more, whichever second they fall in.
TEST(BsHopFollow, NameBeaconsAreHeardWhileARocketIsSearchedFor)
{
    LoraHopOrder o;
    buildOrder(o);
    for (size_t searched = 1; searched <= 3; searched++)
    {
        Follow f[3];
        bool   use[3] = {false, false, false};
        for (size_t i = 0; i < searched; i++)
        {
            FrameIn in;
            in.next_ch_byte = o.order[5 + 7 * i];
            in.heard_ch     = o.order[4 + 7 * i];
            in.timed        = true;
            in.start_ms     = 1000 + 167 * (uint32_t)i;
            in.now_ms       = in.start_ms + F;
            onFrame(f[i], o, in);
            use[i] = true;
        }
        // Long after: no windows, no search turns, only the dwells.
        const uint32_t t0 = 1000 + kLostTurnMs + 30000;
        for (uint32_t phase : {50u, 1050u})
        {
            uint32_t home = 0;
            for (uint32_t j = 0; j < 30; j++)
            {
                const RxChoice c = chooseRx(f, use, 3, o, t0 + phase + 2000u * j, F, false);
                EXPECT_EQ(c.rocket, -1);
                if (c.ch == kHome) home++;
            }
            EXPECT_GE(home, 6u) << searched << " searched, beacons at +" << phase;
            EXPECT_LE(home, 20u) << searched << " searched, beacons at +" << phase;
        }
    }
}

// The whole sequence with the slot controller in the loop (bs_tx_slots, fed as
// main.cpp feeds it: every frame heard, a check after each): the restarted
// rocket is timed while the two take turns, gets its adjust, and from two
// seconds after the adjust reaches it (1.3 s after it was queued) every frame
// of both is heard. Rocket 0 holds slot 0; the restarted rocket's slot is 1.
// In the second round its fix comes 4 s after the restart, so it starts
// hopping with the adjust still on its way.
TEST(BsHopFollowLoop, ARestartedRocketIsMovedOffTheOthersPhase)
{
    for (int hop = 0; hop < 2; hop++)
        for (uint32_t off : {0u, 22u, 60u, 90u, 400u, 460u})
        {
            Restart b(off);
            bs_tx_slots::Controller c;
            c.have_base = true;
            c.base_ms   = 1000;          // slot 0 is rocket 0's grid
            b.s.slot[1].reset();
            b.s.slot[1].slot = 1;
            uint32_t heard1 = b.s.r[1].heard;
            uint32_t first_heard = 0, first_adjust = 0, lands_at = 0, last_landed = 0;
            int32_t  delta = 0;
            uint32_t adjusts = 0;
            for (uint32_t t = 30000; t < 60000; t++)
            {
                if (hop && t == 34000) b.startHopping();
                b.s.step(t);
                if (b.s.r[1].heard != heard1)
                {
                    heard1 = b.s.r[1].heard;
                    if (first_heard == 0) first_heard = t;
                    const bs_tx_slots::Decision d = c.evaluate(b.s.slot[1], true, true, false);
                    if (d.adjust)
                    {
                        bs_tx_slots::Controller::onAdjustQueued(b.s.slot[1], t);
                        expectPhase(b.s.f[1], d.ref_start_ms + (uint32_t)(int32_t)d.delta_ms,
                                    t + bs_tx_slots::kAwaitMaxMs);
                        if (first_adjust == 0) first_adjust = t;
                        delta    = d.delta_ms;
                        lands_at = t + 1300;
                        adjusts++;
                    }
                }
                if (lands_at != 0 && t == lands_at)
                {
                    // The rocket's grid moves by delta: its next frame on the new grid.
                    uint32_t g = b.s.r[1].next_tx + (uint32_t)delta;
                    while ((int32_t)(g - t) <= 0) g += P;
                    while ((int32_t)(g - P - t) > 0) g -= P;
                    b.s.r[1].next_tx = g;
                    bs_tx_slots::Controller::onAdjustDone(b.s.slot[1]);
                    expectPhaseUntil(b.s.f[1], t + 2 * P);
                    last_landed = t;
                    lands_at    = 0;
                }
            }
            ASSERT_NE(first_heard, 0u) << "off " << off << " hop " << hop;
            ASSERT_NE(first_adjust, 0u) << "off " << off << " hop " << hop;
            // Found by a search turn, timed over four frames a second apart,
            // moved: the last adjust (a second one where the first landed a
            // frame time short of the slot) reaches it within 12 s of the restart.
            EXPECT_LE(first_heard - 30000, 4000u) << "off " << off << " hop " << hop;
            EXPECT_LE(first_adjust - first_heard, 4000u) << "off " << off << " hop " << hop;
            EXPECT_LE(adjusts, 2u) << "off " << off << " hop " << hop;
            EXPECT_LE(last_landed - 30000, 12000u) << "off " << off << " hop " << hop;
            EXPECT_TRUE(b.s.slot[1].locked) << "off " << off << " hop " << hop;
            b.mark();
            b.s.run(60000, 80000);
            EXPECT_EQ(b.h0(), b.n0()) << "off " << off << " hop " << hop;
            EXPECT_EQ(b.h1(), b.n1()) << "off " << off << " hop " << hop;
        }
}

// A rocket in flight shares no period with one on the ground. Rocket 1
// restarted on the pad onto rocket 0's phase and the two are taking turns when
// rocket 0 lifts off (the slot controller starts no move in flight): rocket 0
// keeps every frame of its flight, and rocket 1 is followed again after it.
TEST(BsHopFollowLoop, ARocketInFlightKeepsEveryPeriodFromOneOnTheGround)
{
    for (int hop = 0; hop < 2; hop++)
        for (uint32_t off : {0u, 22u, 60u, 460u})
        {
            Restart b(off);
            b.s.run(30000, 35000);
            if (hop) b.startHopping();
            b.s.run(35000, 40000);
            b.mark();
            ASSERT_GT(b.s.r[1].heard, 0u);
            b.s.in_flight[0] = true;
            b.s.run(40000, 100000);
            // The frame under way at liftoff aside, every one is heard.
            EXPECT_GE(b.h0() + 1, b.n0()) << "off " << off << " hop " << hop;
            EXPECT_EQ(b.s.r[0].max_miss_run <= 1u, true) << "off " << off << " hop " << hop;
            b.s.in_flight[0] = false;
            b.s.flight_end   = 100000;
            b.s.flight_ms    = 60000;
            b.s.run(100000, 110000);
            b.mark();
            b.s.run(110000, 130000);
            // Taking turns again: each is heard every other period.
            EXPECT_GE(b.h1() * 5, b.n1() * 2) << "off " << off << " hop " << hop;
            EXPECT_GE(b.h0() * 5, b.n0() * 2) << "off " << off << " hop " << hop;
            EXPECT_LE(b.s.r[0].max_miss_run, 2u) << "off " << off << " hop " << hop;
        }
}

