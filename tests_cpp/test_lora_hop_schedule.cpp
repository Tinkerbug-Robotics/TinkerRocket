// Several-rocket hopping: the per-network channel order and the rocket's hop
// position (LoraHopSchedule.h, decided 2026-12-10).

#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <set>
#include <vector>

#include "RocketComputerTypes.h"
#include "LoraHopSchedule.h"

namespace {

std::vector<uint8_t> orderOf(uint8_t nid, uint8_t n, const uint8_t* mask = nullptr)
{
    LoraHopOrder o;
    loraHopOrderBuild(&o, nid, n, mask);
    return std::vector<uint8_t>(o.order, o.order + o.n_active);
}

}  // namespace

// ---- the order ---------------------------------------------------------------

TEST(LoraHopOrder, EveryChannelOnceAndTheInverseMatches)
{
    for (uint8_t n : {13, 35, 50, 69, 139})
    {
        for (uint8_t nid : {0, 1, 42, 255})
        {
            LoraHopOrder o;
            loraHopOrderBuild(&o, nid, n, nullptr);
            ASSERT_EQ(o.n_active, n);
            std::set<uint8_t> seen(o.order, o.order + o.n_active);
            EXPECT_EQ(seen.size(), (size_t)n) << "nid " << (int)nid << " n " << (int)n;
            EXPECT_EQ(*seen.begin(), 0);
            EXPECT_EQ(*seen.rbegin(), n - 1);
            for (uint8_t k = 0; k < o.n_active; k++)
                EXPECT_EQ(loraHopOrderPos(&o, o.order[k]), k);
        }
    }
}

// Both ends build the order independently, so the algorithm is pinned: a change
// here is a change to the air interface (rockets and base stations flashed
// together), never a refactor.
TEST(LoraHopOrder, GoldenOrders)
{
    const std::vector<uint8_t> nid1  = orderOf(1, 69);
    const std::vector<uint8_t> nid42 = orderOf(42, 69);
    const std::vector<uint8_t> want1  = {4, 3, 14, 40, 9, 49, 18, 59, 60, 6, 19, 21};
    const std::vector<uint8_t> want42 = {36, 7, 44, 5, 12, 25, 2, 14, 66, 33, 27, 59};
    EXPECT_EQ(std::vector<uint8_t>(nid1.begin(), nid1.begin() + 12), want1);
    EXPECT_EQ(std::vector<uint8_t>(nid42.begin(), nid42.begin() + 12), want42);
    EXPECT_EQ(orderOf(1, 13), (std::vector<uint8_t>{9, 12, 11, 4, 10, 5, 2, 1, 3, 0, 6, 7, 8}));
}

TEST(LoraHopOrder, SameInputsSameOrder)
{
    EXPECT_EQ(orderOf(9, 69), orderOf(9, 69));
}

// Two base stations at one field must not share a channel order: with one
// linear order their networks collided on every overlapping frame or never.
// Across all 256 network IDs at 69 channels, two orders put the same channel
// on the same step about once per 69 steps, as independent orders would.
TEST(LoraHopOrder, NetworksGetIndependentOrders)
{
    std::vector<std::vector<uint8_t>> all;
    for (int nid = 0; nid < 256; nid++) all.push_back(orderOf((uint8_t)nid, 69));
    long agree_total = 0;
    long pairs = 0;
    int agree_max = 0;
    for (size_t a = 0; a < all.size(); a++)
    {
        for (size_t b = a + 1; b < all.size(); b++)
        {
            ASSERT_NE(all[a], all[b]) << "nid " << a << " and " << b;
            int agree = 0;
            for (size_t i = 0; i < 69; i++) agree += (all[a][i] == all[b][i]);
            agree_total += agree;
            agree_max = agree > agree_max ? agree : agree_max;
            pairs++;
        }
    }
    const double mean = (double)agree_total / (double)pairs;
    EXPECT_NEAR(mean, 1.0, 0.1);   // 69 steps x 1/69
    EXPECT_LE(agree_max, 10);
}

// Pseudo-random, not linear: the old order stepped to the next channel up on
// every frame. Count steps that move to a neighbouring channel.
TEST(LoraHopOrder, NotALinearWalk)
{
    for (int nid = 0; nid < 16; nid++)
    {
        const std::vector<uint8_t> o = orderOf((uint8_t)nid, 69);
        int neighbours = 0;
        for (size_t i = 0; i + 1 < o.size(); i++)
        {
            const int d = (int)o[i + 1] - (int)o[i];
            neighbours += (d == 1 || d == -1);
        }
        EXPECT_LE(neighbours, 10) << "nid " << nid;   // ~2 expected at random
    }
}

// Masking a channel removes it and keeps everyone else's relative order, so a
// base station and a rocket whose masks differ by a channel (a missed cmd 15)
// still agree on most steps.
TEST(LoraHopOrder, MaskFiltersWithoutReordering)
{
    uint8_t mask[LORA_SKIP_MASK_MAX_BYTES] = {0};
    for (uint8_t c : {0, 5, 17, 40, 68}) loraSkipMaskSet(mask, c);
    const std::vector<uint8_t> full   = orderOf(3, 69);
    const std::vector<uint8_t> masked = orderOf(3, 69, mask);
    std::vector<uint8_t> filtered;
    for (uint8_t c : full)
        if (!loraSkipMaskTest(mask, c)) filtered.push_back(c);
    EXPECT_EQ(masked, filtered);
    LoraHopOrder o;
    loraHopOrderBuild(&o, 3, 69, mask);
    EXPECT_EQ(o.n_active, 64);
    for (uint8_t c : {0, 5, 17, 40, 68}) EXPECT_EQ(loraHopOrderPos(&o, c), LORA_HOP_NO_POS);
}

// FCC 15.247(a)(1): "each frequency must be used equally on the average". Over
// every whole cycle each active channel carries exactly one frame per rocket,
// from any starting step, with the mask at the 50-channel floor.
TEST(LoraHopOrder, EqualUseOverWholeCycles)
{
    uint8_t mask[LORA_SKIP_MASK_MAX_BYTES] = {0};
    for (uint8_t i = 0; i < 19; i++) loraSkipMaskSet(mask, (uint8_t)(i * 3 + 1));
    LoraHopOrder o;
    loraHopOrderBuild(&o, 77, 69, mask);
    ASSERT_EQ(o.n_active, 50);
    // (The step is 32 bits: at 2 Hz it wraps after 68 years, so no start
    // near the wrap is tested.)
    for (uint32_t start : {0u, 12345u, 1u << 30})
    {
        uint32_t counts[69] = {0};
        for (uint32_t k = 0; k < 3u * o.n_active; k++) counts[loraHopOrderChannel(&o, start + k)]++;
        for (uint8_t c = 0; c < 69; c++)
            EXPECT_EQ(counts[c], loraSkipMaskTest(mask, c) ? 0u : 3u)
                << "ch " << (int)c << " start " << start;
    }
}

TEST(LoraHopOrder, AfterStepsAlongTheOrder)
{
    LoraHopOrder o;
    loraHopOrderBuild(&o, 11, 69, nullptr);
    for (uint32_t s = 0; s < 69; s++)
    {
        const uint8_t ch = loraHopOrderChannel(&o, s);
        for (uint32_t k : {0u, 1u, 2u, 68u, 69u, 1000u})
        {
            uint8_t got = 0xEE;
            ASSERT_TRUE(loraHopOrderAfter(&o, ch, k, &got));
            EXPECT_EQ(got, loraHopOrderChannel(&o, s + k));
        }
    }
    uint8_t mask[LORA_SKIP_MASK_MAX_BYTES] = {0};
    loraSkipMaskSet(mask, 9);
    loraHopOrderBuild(&o, 11, 69, mask);
    uint8_t out = 0;
    EXPECT_FALSE(loraHopOrderAfter(&o, 9, 1, &out));    // masked here
    EXPECT_FALSE(loraHopOrderAfter(&o, 200, 1, &out));  // not in the table
}

TEST(LoraHopOrder, AllMaskedFallsBackToTheUnmaskedOrder)
{
    uint8_t mask[LORA_SKIP_MASK_MAX_BYTES];
    memset(mask, 0xFF, sizeof(mask));
    LoraHopOrder o;
    loraHopOrderBuild(&o, 5, 16, mask);
    EXPECT_EQ(o.n_active, 16);
    EXPECT_EQ(std::vector<uint8_t>(o.order, o.order + 16), orderOf(5, 16));
}

TEST(LoraHopOrder, EmptyAndOversizedTables)
{
    LoraHopOrder o;
    loraHopOrderBuild(&o, 1, 0, nullptr);
    EXPECT_EQ(o.n_active, 0);
    EXPECT_EQ(loraHopOrderChannel(&o, 5), 0);
    loraHopOrderBuild(&o, 1, 250, nullptr);
    EXPECT_EQ(o.n_channels, LORA_HOP_MAX_CHANNELS);
    EXPECT_EQ(o.n_active, LORA_HOP_MAX_CHANNELS);
}

// ---- periods -------------------------------------------------------------------

TEST(LoraHopPeriods, RoundedToTheNearestPeriod)
{
    const uint32_t P = 500;
    EXPECT_EQ(loraHopPeriodsBetween(0, P), 0u);
    EXPECT_EQ(loraHopPeriodsBetween(249, P), 0u);
    EXPECT_EQ(loraHopPeriodsBetween(250, P), 1u);
    EXPECT_EQ(loraHopPeriodsBetween(498, P), 1u);
    EXPECT_EQ(loraHopPeriodsBetween(505, P), 1u);
    EXPECT_EQ(loraHopPeriodsBetween(749, P), 1u);
    EXPECT_EQ(loraHopPeriodsBetween(750, P), 2u);
    EXPECT_EQ(loraHopPeriodsBetween(1000, P), 2u);
    EXPECT_EQ(loraHopPeriodsBetween(5000, P), 10u);
    EXPECT_EQ(loraHopPeriodsBetween(1000, 0), 1u);
}

// The rocket sums periods over its attempts; the base station counts them over
// the whole time since the last frame it heard. Over the rocket's real timing
// paths the two agree: free-running (500 ms plus loop time), a slot move taken
// in time for the new grid point, one taken too late for it (the rocket skips
// to the grid point after: applyAdjust waits at least half a period), and a
// frame held back for a period.
TEST(LoraHopPeriods, RocketAndBaseCountTheSame)
{
    const uint32_t P = 500;
    struct Case { const char* what; std::vector<uint32_t> gaps; };
    const Case cases[] = {
        {"free-running, 3 ms loop time", {503, 503, 503, 503, 503, 503, 503, 503}},
        {"move -166 ms in time",         {334, 500, 500, 500}},
        {"move -166 ms too late",        {834, 500, 500, 500}},
        {"move +166 ms",                 {666, 500, 500, 500}},
        {"move -51 ms too late",         {949, 500, 500}},
        {"move +240 ms",                 {740, 500, 500}},
        {"a frame held a period",        {500, 1000, 500}},
        {"random phase after a release", {120, 500, 500}},
    };
    for (const Case& c : cases)
    {
        uint32_t rocket_sum = 0, t = 0;
        for (uint32_t g : c.gaps)
        {
            rocket_sum += loraHopPeriodsBetween(g, P);
            t += g;
            EXPECT_EQ(rocket_sum, loraHopPeriodsBetween(t, P)) << c.what << " at t=" << t;
        }
    }
}

// ---- the rocket's position ----------------------------------------------------

// Every frame names the schedule's channel one period on, start-of-hopping
// frames included, so a base station that hears any one of them can predict
// the rest; the first scheduled frame lands where the last one said.
TEST(LoraHopStepper, EveryFrameNamesTheNextPeriodsChannel)
{
    LoraHopOrder o;
    loraHopOrderBuild(&o, 21, 69, nullptr);
    LoraHopStepper s;
    loraHopStepperSeed(&s, 0xABCD0064u);   // step 100 after the 16-bit mask
    EXPECT_EQ(s.step, 0x0064u);
    loraHopStepperStart(&s);
    uint32_t t = 7000;
    for (int i = 0; i < LORA_HOP_BOOTSTRAP_FRAMES; i++, t += 500)
    {
        loraHopStepperAttempt(&s, t, 500);
        ASSERT_TRUE(loraHopStepperInBootstrap(&s));
        EXPECT_EQ(s.step, 100u + i);
        EXPECT_EQ(loraHopStepperAnnounce(&s, &o), loraHopOrderChannel(&o, 100u + i + 1))
            << "frame " << i;
        loraHopStepperFrameDone(&s);
    }
    EXPECT_FALSE(loraHopStepperInBootstrap(&s));
    loraHopStepperAttempt(&s, t, 500);
    EXPECT_EQ(loraHopStepperChannel(&s, &o), loraHopOrderChannel(&o, 103));
    EXPECT_EQ(loraHopStepperAnnounce(&s, &o), loraHopOrderChannel(&o, 104));
    EXPECT_EQ(loraHopStepperNextChannel(&s, &o), loraHopOrderChannel(&o, 104));
}

// A late attempt counts the periods it missed, so the schedule stays on time
// for a base station that steps once per period.
TEST(LoraHopStepper, MissedPeriodsKeepTheScheduleOnTime)
{
    LoraHopStepper s;
    loraHopStepperSeed(&s, 0);
    loraHopStepperAttempt(&s, 1000, 500);
    EXPECT_EQ(s.step, 0u);            // the first attempt keeps the seed
    loraHopStepperAttempt(&s, 1500, 500);
    EXPECT_EQ(s.step, 1u);
    loraHopStepperAttempt(&s, 3000, 500);   // two periods held back
    EXPECT_EQ(s.step, 4u);
    loraHopStepperAttempt(&s, 3100, 500);   // a retry inside the same period
    EXPECT_EQ(s.step, 4u);
}

TEST(LoraHopStepper, NoChannelsMeansNoHop)
{
    LoraHopOrder o;
    loraHopOrderBuild(&o, 1, 0, nullptr);
    LoraHopStepper s;
    EXPECT_EQ(loraHopStepperAnnounce(&s, &o), LORA_NEXT_CH_NO_HOP);
}

// ---- airtime with three rockets ------------------------------------------------

// The airtime case the dwell-1 decision rests on: every rocket of a base
// station can visit one channel inside one occupancy window, so a channel can
// carry one frame from each of three rockets. Wherever hopping is offered and
// three FAST frames fit the slots (SF7/SF8 at BW250, BW500), those three
// frames stay under the 390 ms budget.
TEST(LoraHopAirtime, ThreeRocketsOnOneChannelFitTheBudget)
{
    for (uint8_t sf = 7; sf <= 12; sf++)
    {
        for (float bw : {125.0f, 250.0f, 500.0f})
        {
            if (loraHopDwellForConfig(sf, bw, SIZE_OF_LORA_BUDGET) == 0) continue;
            const uint32_t fast = loraTimeOnAirMs(SIZE_OF_LORA_FAST, sf, bw,
                                                  LORA_FACTORY_RENDEZVOUS_CR,
                                                  LORA_TELEM_PREAMBLE_SYMS);
            // The three-slot grid: FAST frame + 30 ms guard in 500/3 ms.
            if ((fast + 30) * 3 > 500) continue;
            EXPECT_LE(3 * fast, LORA_HOP_DWELL_BUDGET_MS) << "SF" << (int)sf << "/BW" << bw;
        }
    }
}

// ---- listening turns -------------------------------------------------------------

// Two frames, then a listening turn, and once in 100 frames one is left out, so
// a rocket that hops sends two frames in three turns.
TEST(LoraHopListen, ATurnAfterEverySecondFrame)
{
    EXPECT_FALSE(loraHopListenTurnAfter(0));
    EXPECT_TRUE(loraHopListenTurnAfter(1));
    EXPECT_FALSE(loraHopListenTurnAfter(2));
    EXPECT_TRUE(loraHopListenTurnAfter(97));
    EXPECT_FALSE(loraHopListenTurnAfter(99));
    EXPECT_TRUE(loraHopListenTurnAfter(101));
    EXPECT_TRUE(loraHopListenTurnAfter(65535));   // the wrap: 65535, a turn, 0, 1, a turn
    EXPECT_FALSE(loraHopListenTurnAfter(0));
    // Every SLOW frame of the 5:1 pattern is followed by one, but for the slip.
    for (uint16_t q = 0; q < 99; q++)
        if (loraFrameTypeForSlot(q) == LORA_FRAME_SLOW) EXPECT_TRUE(loraHopListenTurnAfter(q)) << q;

    EXPECT_TRUE(loraHopListensInState(PRELAUNCH));
    EXPECT_FALSE(loraHopListensInState(INFLIGHT));
    EXPECT_TRUE(loraHopListensInState(LANDED));
}

// The rules want every channel used equally. Over 149 cycles of the order every
// channel carries exactly 100 frames, whatever the number of channels; without
// the slip a count that divides by three left a third of them unused for good.
TEST(LoraHopListen, EveryChannelIsUsedEqually)
{
    for (uint32_t n = 10; n <= LORA_HOP_MAX_CHANNELS; n++)
    {
        std::vector<uint32_t> used(n, 0);
        uint16_t seq = 0;
        for (uint32_t turn = 0; turn < 149u * n; turn++)
        {
            used[turn % n]++;
            if (loraHopListenTurnAfter(seq)) turn++;   // silent on the next one
            seq = (uint16_t)((seq + 1u) % 100u);       // the pattern repeats, so no 16-bit wrap in the count
        }
        for (uint32_t c = 0; c < n; c++) ASSERT_EQ(used[c], 100u) << n << " channels, channel " << c;
    }
}

// What a frame before a listening turn names: the channel of the next frame.
TEST(LoraHopListen, AFrameBeforeOneNamesTheChannelAfterIt)
{
    LoraHopOrder o;
    loraHopOrderBuild(&o, 7, 69, nullptr);
    LoraHopStepper st;
    loraHopStepperSeed(&st, 66);
    loraHopStepperAttempt(&st, 1000, 500);
    for (uint32_t t = 1000; t < 90000; t += 1000)
    {
        const uint8_t named = loraHopStepperAfterTurn(&st, &o);
        loraHopStepperAttempt(&st, t + 1000, 500);
        ASSERT_EQ(loraHopStepperChannel(&st, &o), named) << t;
    }
    LoraHopOrder none;
    EXPECT_EQ(loraHopStepperAfterTurn(&st, &none), LORA_NEXT_CH_NO_HOP);
}

// Which settings need them: test_bs_hop_follow.cpp goes through every region.
TEST(LoraHopListen, OnlyWhereAFrameLeavesNoRoom)
{
    const uint8_t was = g_lora_active_region;
    loraSetActiveRegion(1);   // US
    EXPECT_TRUE(loraHopNeedsListenTurns(10, 250.0f, 5));
    EXPECT_FALSE(loraHopNeedsListenTurns(9, 250.0f, 5));
    EXPECT_FALSE(loraHopNeedsListenTurns(8, 250.0f, 5));
    EXPECT_FALSE(loraHopNeedsListenTurns(11, 250.0f, 5));   // does not hop at all
    EXPECT_FALSE(loraHopNeedsListenTurns(10, 250.0f, 8));   // nor at another coding rate
    loraSetActiveRegion(was);
}
