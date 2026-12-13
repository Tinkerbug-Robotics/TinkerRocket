// Host tests for bs_boot_scan.h: when the base station runs its boot noise
// scan, over which span, how long the apps' countdown says it takes, and when
// a rocket on the ground is sent the base station's channel list.

#include <gtest/gtest.h>

#include <string>

#include "bs_boot_scan.h"
#include "LoraRegionTable.h"

using namespace bs_boot_scan;

namespace {

Inputs ready()
{
    Inputs in;
    in.region_hops = true;
    return in;
}

const LoraRegionProfile& region(const char* id)
{
    for (const auto& p : kLoraRegionProfiles)
        if (p.id[0] == id[0] && p.id[1] == id[1]) return p;
    ADD_FAILURE() << "no region " << id;
    return kLoraRegionProfiles[0];
}

bool spanOf(const LoraRegionProfile& p, Band* out)
{
    const float lo[2] = {p.hop_bands[0].lo_mhz, p.hop_bands[1].lo_mhz};
    const float hi[2] = {p.hop_bands[0].hi_mhz, p.hop_bands[1].hi_mhz};
    return scanSpan(p.n_hop_bands, lo, hi, out);
}

ListPushInputs groundRocket()
{
    ListPushInputs in;
    in.base_hops     = true;
    in.base_has_list = true;
    in.list_gen      = 2;
    in.rocket_state  = 1;   // READY
    return in;
}

}  // namespace

// ---------------------------------------------------------------- decide()

TEST(BootScanDecide, RunsWithAHoppingRegionAndNothingHeard)
{
    const Decision d = decide(ready());
    EXPECT_EQ(d.verdict, Verdict::Run);
    ASSERT_NE(d.why, nullptr);
}

// A crash, watchdog or brownout may come in the middle of a flight: the scan
// would cost the rocket ~8 s of telemetry, so it never runs, even with every
// other input saying go.
TEST(BootScanDecide, NeverAfterAnUnexpectedRestart)
{
    Inputs in = ready();
    in.unexpected_reset = true;
    EXPECT_EQ(decide(in).verdict, Verdict::Skip);
}

// Only after a power-on: an update or a software, USB or reset-pin restart
// keeps the saved list. A base station restarted under hopping rockets hears
// them only 40-60 s later (hop bench 2026-12-11, 09:08), so "a rocket is
// heard" cannot stop the scan at boot, and the scan would take most of the
// first 10 s, when parking on the hop order's first channel finds about one
// rocket in four.
TEST(BootScanDecide, OnlyAfterAPowerOn)
{
    Inputs in = ready();
    in.power_on = false;
    const Decision d = decide(in);
    EXPECT_EQ(d.verdict, Verdict::Skip);
    ASSERT_NE(d.why, nullptr);
    EXPECT_NE(std::string(d.why).find("power-on"), std::string::npos);
}

TEST(BootScanDecide, AnUnexpectedRestartSaysSoFirst)
{
    Inputs in = ready();
    in.power_on         = false;
    in.unexpected_reset = true;
    EXPECT_NE(std::string(decide(in).why).find("unexpectedly"), std::string::npos);
}

TEST(BootScanDecide, NeverOnceARocketIsHeard)
{
    Inputs in = ready();
    in.rocket_heard = true;
    EXPECT_EQ(decide(in).verdict, Verdict::Skip);
}

TEST(BootScanDecide, NeverWhileLockedForAFlight)
{
    Inputs in = ready();
    in.flight_locked = true;
    EXPECT_EQ(decide(in).verdict, Verdict::Skip);
}

TEST(BootScanDecide, NeverAfterARequestedScanFinished)
{
    Inputs in = ready();
    in.scan_finished = true;
    EXPECT_EQ(decide(in).verdict, Verdict::Skip);
}

// No region yet, a region that does not hop, or the Fixed Channel link: wait.
// A region picked later (the phone's) can still start it, while no rocket is
// heard.
TEST(BootScanDecide, WaitsForARegionThatHops)
{
    Inputs in = ready();
    in.region_hops = false;
    EXPECT_EQ(decide(in).verdict, Verdict::Wait);
}

TEST(BootScanDecide, WaitsForTheRadio)
{
    Inputs in = ready();
    in.radio_busy = true;
    EXPECT_EQ(decide(in).verdict, Verdict::Wait);
}

// A Skip rule beats a Wait: a rocket heard while the base station still waits
// for a region ends the boot scan for good.
TEST(BootScanDecide, SkipBeatsWait)
{
    Inputs in;
    in.region_hops  = false;
    in.radio_busy   = true;
    in.rocket_heard = true;
    EXPECT_EQ(decide(in).verdict, Verdict::Skip);
}

// ---------------------------------------------------------------- span

TEST(BootScanSpan, UnitedStatesIsTheWholeBand)
{
    Band b;
    ASSERT_TRUE(spanOf(region("US"), &b));
    EXPECT_FLOAT_EQ(b.lo_mhz, 902.0f);
    EXPECT_FLOAT_EQ(b.hi_mhz, 928.0f);
}

// Brazil hops in two bands: the scan crosses the gap between them, and the
// list reads only the channels inside the bands.
TEST(BootScanSpan, BrazilSpansBothBands)
{
    Band b;
    ASSERT_TRUE(spanOf(region("BR"), &b));
    EXPECT_FLOAT_EQ(b.lo_mhz, 902.0f);
    EXPECT_FLOAT_EQ(b.hi_mhz, 928.0f);
}

TEST(BootScanSpan, RegionsWithANarrowerBand)
{
    Band b;
    ASSERT_TRUE(spanOf(region("AR"), &b));
    EXPECT_FLOAT_EQ(b.lo_mhz, 915.0f);
    EXPECT_FLOAT_EQ(b.hi_mhz, 928.0f);
    ASSERT_TRUE(spanOf(region("TW"), &b));
    EXPECT_FLOAT_EQ(b.lo_mhz, 920.0f);
    EXPECT_FLOAT_EQ(b.hi_mhz, 925.0f);
}

TEST(BootScanSpan, NoneWithoutHopBands)
{
    Band b;
    EXPECT_FALSE(spanOf(region("EU"), &b));
    EXPECT_FALSE(spanOf(region("AU"), &b));
}

// Every region that hops fits the driver's 128 samples at 500 kHz steps.
TEST(BootScanSpan, EveryHoppingRegionFitsTheDriver)
{
    for (const auto& p : kLoraRegionProfiles)
    {
        Band b;
        if (p.n_hop_bands == 0) continue;
        ASSERT_TRUE(spanOf(p, &b)) << p.id;
        const uint32_t raw = (uint32_t)(((b.hi_mhz - b.lo_mhz) * 1000.0f) / kStepKHz) + 1u;
        EXPECT_LE(raw, kMaxSteps) << p.id;
    }
}

// ---------------------------------------------------------------- timing

TEST(BootScanTiming, StepsMatchTheDriver)
{
    EXPECT_EQ(stepsPerPass(902.0f, 928.0f, 500), 53u);
    EXPECT_EQ(stepsPerPass(920.0f, 925.0f, 500), 11u);
    EXPECT_EQ(stepsPerPass(902.0f, 902.0f, 500), 0u);
    EXPECT_EQ(stepsPerPass(902.0f, 928.0f, 0), 0u);
    EXPECT_EQ(stepsPerPass(860.0f, 930.0f, 100), kMaxSteps);   // clamped like the driver
}

// The 2026-12-11 bench scan, 902-928 MHz, took 8374 ms in the base station
// log. The estimate sits just above it, so the countdown does not reach zero
// first, and within half a second of it.
TEST(BootScanTiming, MatchesTheBenchScan)
{
    const uint32_t ms = expectedMs(902.0f, 928.0f, kStepKHz, kDwellMs, 5);
    EXPECT_EQ(ms, 5u * 53u * 32u);   // 8480
    EXPECT_GE(ms, 8374u);
    EXPECT_LT(ms, 8374u + 500u);
}

TEST(BootScanTiming, SecondsLeftRoundUpAndStayAboveZero)
{
    const uint32_t t0 = 1000;
    EXPECT_EQ(secondsLeft(t0, t0, 8480), 9);
    EXPECT_EQ(secondsLeft(t0, t0 + 480, 8480), 8);
    EXPECT_EQ(secondsLeft(t0, t0 + 481, 8480), 8);
    EXPECT_EQ(secondsLeft(t0, t0 + 7480, 8480), 1);
    EXPECT_EQ(secondsLeft(t0, t0 + 8480, 8480), 1);   // over time: still scanning
    EXPECT_EQ(secondsLeft(t0, t0 + 20000, 8480), 1);
}

TEST(BootScanTiming, SecondsLeftAcrossTheMillisWrap)
{
    const uint32_t t0 = 0xFFFFF000u;   // 4096 ms before the wrap
    EXPECT_EQ(secondsLeft(t0, t0 + 5000u, 8480), 4);
}

// ---------------------------------------------------------------- list push

TEST(ListPush, ARocketOnTheGroundGetsANewList)
{
    EXPECT_TRUE(listPushDue(groundRocket()));
    ListPushInputs in = groundRocket();
    in.rocket_state = 0;   // INITIALIZATION
    EXPECT_TRUE(listPushDue(in));
    in.rocket_state = 5;   // MAG_CALIBRATION
    EXPECT_TRUE(listPushDue(in));
}

TEST(ListPush, OncePerList)
{
    ListPushInputs in = groundRocket();
    in.rocket_sent_gen = in.list_gen;
    EXPECT_FALSE(listPushDue(in));
    in.list_gen++;   // a new scan
    EXPECT_TRUE(listPushDue(in));
}

TEST(ListPush, NeverOffTheGroundOrWhileHopping)
{
    for (uint8_t st : {2, 3, 4})   // PRELAUNCH, INFLIGHT, LANDED
    {
        ListPushInputs in = groundRocket();
        in.rocket_state = st;
        EXPECT_FALSE(listPushDue(in)) << (int)st;
    }
    ListPushInputs in = groundRocket();
    in.frame_hopping = true;
    EXPECT_FALSE(listPushDue(in));
    in = groundRocket();
    in.flight_locked = true;
    EXPECT_FALSE(listPushDue(in));
}

// #2003: a rocket on the ground gets the list while another rocket hops. The
// push names it and goes out on the session channel, where it listens, in a
// gap between the hopping rockets' frames (hopUplinkPlan, the gap gate).
TEST(ListPush, GoesOutWhileAnotherRocketHops)
{
    ListPushInputs in = groundRocket();   // the base station follows nobody here,
    EXPECT_TRUE(listPushDue(in));         // and nothing about the others is an input
    in.flight_locked = true;              // a rocket in flight still holds it
    EXPECT_FALSE(listPushDue(in));
}

TEST(ListPush, NeedsAListAndTheHopLink)
{
    ListPushInputs in = groundRocket();
    in.base_has_list = false;
    EXPECT_FALSE(listPushDue(in));
    in = groundRocket();
    in.base_hops = false;
    EXPECT_FALSE(listPushDue(in));
    in = groundRocket();
    in.list_gen = 0;
    EXPECT_FALSE(listPushDue(in));
}

TEST(ListPush, WaitsForTheRadio)
{
    ListPushInputs in = groundRocket();
    in.radio_busy = true;
    EXPECT_FALSE(listPushDue(in));
}
