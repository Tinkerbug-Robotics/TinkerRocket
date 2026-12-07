// #1593: the Tinker-Mantis V10's supply status lines on the out computer.
// PG_RAIL (the pack eFuse's power-good) and VBUCK_OK (the buck output, through
// a divider) both read high when all is well. The OC reports their level at
// boot and every change after it; the counts ride the stats lines.
#include <gtest/gtest.h>
#include <cmath>     // NAN
#include <cstring>   // memset
#include "supply_status_policy.h"
#include <SPI.h>       // host shim: SPI_MODE0, which the OC config.h names
#include "config.h"    // the SHIPPED V10 pins (TR_BOARD_V10 from CMake)

using SupplyStatus::Change;
using SupplyStatus::Line;
using SupplyStatus::sample;

TEST(SupplyStatus1593, TheBootLevelIsReportedAndCountsNothing)
{
    Line l;
    EXPECT_EQ(sample(l, true, 100), Change::First);
    EXPECT_TRUE(l.high);
    EXPECT_EQ(l.falls, 0u);
    EXPECT_EQ(l.rises, 0u);

    // A board that boots with the pack already cut reports it as the boot
    // level, not as a fall.
    Line low;
    EXPECT_EQ(sample(low, false, 100), Change::First);
    EXPECT_FALSE(low.high);
    EXPECT_EQ(low.falls, 0u);
}

TEST(SupplyStatus1593, EachChangeIsOneFallOrRiseAndARepeatIsNone)
{
    Line l;
    sample(l, true, 0);
    EXPECT_EQ(sample(l, true, 10), Change::None);
    EXPECT_EQ(sample(l, false, 20), Change::Fell);
    EXPECT_EQ(l.changed_ms, 20u);
    EXPECT_EQ(sample(l, false, 30), Change::None);
    EXPECT_EQ(sample(l, true, 40), Change::Rose);
    EXPECT_EQ(sample(l, false, 50), Change::Fell);
    EXPECT_EQ(l.falls, 2u);
    EXPECT_EQ(l.rises, 1u);
    EXPECT_FALSE(l.high);
    EXPECT_EQ(l.changed_ms, 50u);
}

TEST(SupplyStatus1593, TheV10ShipsTheNetlistPins)
{
    // board_v10.h, from the netlist: PG_RAIL on S3 GPIO17, VBUCK_OK on GPIO34.
    EXPECT_EQ(config::PG_RAIL_PIN, 17);
    EXPECT_EQ(config::VBUCK_OK_PIN, 34);
    // And the arm consent the same board carries, which the stats sit beside.
    EXPECT_EQ(config::ARM_CONSENT_PIN, 14);
    EXPECT_EQ(config::INA_ALERT_PIN, 18);
}

// ---------------------------------------------------------------------------
// #1409: the latch behind the flight-log record, and the run before a reset.
// ---------------------------------------------------------------------------
using SupplyStatus::Latch;
using SupplyStatus::Previous;
using SupplyStatus::Rtc;

TEST(SupplyLatch1409, ALineLowAtBootCountsNothingUntilItHasBeenHigh)
{
    Latch l = {};
    EXPECT_FALSE(SupplyStatus::level(l, false, 10));   // the pack was off at boot
    EXPECT_FALSE(SupplyStatus::fall(l, 15));           // nor does an edge before a high
    EXPECT_EQ(l.falls, 0u);
    EXPECT_FALSE(SupplyStatus::level(l, true, 20));    // armed
    EXPECT_TRUE(SupplyStatus::level(l, false, 30));
    EXPECT_EQ(l.falls, 1u);
    EXPECT_EQ(l.fell_ms, 30u);
}

TEST(SupplyLatch1409, TheInterruptAndThePollCountOneFallBetweenThem)
{
    // The interrupt fires first: the poll's low reading after it adds nothing.
    Latch l = {};
    SupplyStatus::level(l, true, 0);
    EXPECT_TRUE(SupplyStatus::fall(l, 5));
    EXPECT_FALSE(SupplyStatus::level(l, false, 10));
    EXPECT_EQ(l.falls, 1u);
    EXPECT_EQ(l.fell_ms, 5u);

    // The poll reads it first (the interrupt was held off): the edge after it
    // adds nothing.
    Latch m = {};
    SupplyStatus::level(m, true, 0);
    EXPECT_TRUE(SupplyStatus::level(m, false, 10));
    EXPECT_FALSE(SupplyStatus::fall(m, 10));
    EXPECT_EQ(m.falls, 1u);
}

TEST(SupplyLatch1409, ASlowEdgesBouncesCountOneAndAGlitchBetweenPollsCounts)
{
    Latch l = {};
    SupplyStatus::level(l, true, 0);
    // Five edges as the divider crawls through the threshold, inside one poll.
    for (uint32_t t = 100; t < 105; ++t) SupplyStatus::fall(l, t);
    EXPECT_EQ(l.falls, 1u);
    EXPECT_EQ(l.fell_ms, 100u);

    // Back up at the next poll, then a 2 ms dip the next poll never sees low:
    // the interrupt counts it.
    SupplyStatus::level(l, true, 110);
    SupplyStatus::fall(l, 113);
    SupplyStatus::level(l, true, 120);
    EXPECT_EQ(l.falls, 2u);
    EXPECT_EQ(l.fell_ms, 113u);
}

TEST(SupplyLatch1409, FallsSaturateAndTheAgeIsNoneUntilTheFirst)
{
    Latch l = {};
    EXPECT_EQ(SupplyStatus::fallAge(l, 1000), SUPPLY_MS_NONE);
    l.falls = 0xFFFE;
    l.armed = 1;
    SupplyStatus::fall(l, 500);
    l.armed = 1;
    SupplyStatus::fall(l, 600);
    EXPECT_EQ(l.falls, 0xFFFFu);
    EXPECT_EQ(SupplyStatus::fallAge(l, 1000), 400u);
    // An interrupt stamped after the caller read its clock: no negative age.
    EXPECT_EQ(SupplyStatus::fallAge(l, 590), 0u);
}

TEST(SupplyLatch1409, ColdBootHasNoPreviousRunAndStartsAFreshLatch)
{
    Rtc rtc;
    memset(&rtc, 0xA5, sizeof(rtc));   // what RTC memory holds after a power-on
    const Previous p = SupplyStatus::takePrevious(rtc);
    EXPECT_FALSE(p.valid);
    EXPECT_EQ(rtc.magic, SupplyStatus::kRtcMagic);
    EXPECT_EQ(rtc.pg_rail.falls, 0u);
    EXPECT_EQ(rtc.pg_rail.armed, 0u);
    EXPECT_EQ(rtc.vbuck_ok.falls, 0u);
    EXPECT_EQ(rtc.scap_mv, SUPPLY_SCAP_NONE);
    EXPECT_EQ(rtc.lines, 0u);
}

TEST(SupplyLatch1409, TheBootAfterAResetSaysHowTheRunBeforeEnded)
{
    // The run before: VBATT fell at 812.0 s, the board rode the cap down, and
    // the last poll before the brownout was at 813.8 s, with the cap at 1.12 V.
    Rtc rtc = {};
    SupplyStatus::takePrevious(rtc);   // that run's own boot
    SupplyStatus::level(rtc.pg_rail, true, 0);
    SupplyStatus::level(rtc.vbuck_ok, true, 0);
    SupplyStatus::fall(rtc.pg_rail, 812000);
    SupplyStatus::fall(rtc.vbuck_ok, 812004);
    rtc.alive_ms = 813800;
    rtc.scap_mv  = 1120;
    rtc.lines    = SUP_PG_RAIL_WIRED | SUP_VBUCK_OK_WIRED | SUP_SCAP_SENSE | SUP_SCAP_FROM_FC;

    const Previous p = SupplyStatus::takePrevious(rtc);
    ASSERT_TRUE(p.valid);
    EXPECT_EQ(p.run_ms, 813800u);
    EXPECT_EQ(p.pg_rail_falls, 1u);
    EXPECT_EQ(p.pg_rail_lead_ms, 1800u);
    EXPECT_EQ(p.vbuck_ok_falls, 1u);
    EXPECT_EQ(p.vbuck_ok_lead_ms, 1796u);
    EXPECT_EQ(p.scap_mv, 1120u);
    EXPECT_EQ(p.lines, SUP_PG_RAIL_WIRED | SUP_VBUCK_OK_WIRED | SUP_SCAP_SENSE | SUP_SCAP_FROM_FC);
    // ...and this run starts from nothing.
    EXPECT_EQ(rtc.pg_rail.falls, 0u);
    EXPECT_EQ(rtc.alive_ms, 0u);
    // A second boot with no run between them (it reset again at once) reads
    // this run's empty latch, not the one before.
    const Previous again = SupplyStatus::takePrevious(rtc);
    EXPECT_TRUE(again.valid);
    EXPECT_EQ(again.pg_rail_falls, 0u);
    EXPECT_EQ(again.pg_rail_lead_ms, SUPPLY_MS_NONE);
}

TEST(SupplyLatch1409, AFallTheInterruptCaughtAfterTheLastPollEndsTheRun)
{
    // No cap: the rail died within a poll of the eFuse cutting it. The
    // interrupt's stamp is the run's last sign of life.
    Rtc rtc = {};
    SupplyStatus::takePrevious(rtc);
    SupplyStatus::level(rtc.pg_rail, true, 0);
    rtc.alive_ms = 50000;
    SupplyStatus::fall(rtc.pg_rail, 50007);
    const Previous p = SupplyStatus::takePrevious(rtc);
    ASSERT_TRUE(p.valid);
    EXPECT_EQ(p.run_ms, 50007u);
    EXPECT_EQ(p.pg_rail_lead_ms, 0u);
    EXPECT_EQ(p.vbuck_ok_lead_ms, SUPPLY_MS_NONE);
}

TEST(SupplyLatch1409, ScapMillivoltsTakeNoReadingAsNone)
{
    EXPECT_EQ(SupplyStatus::scapMv(NAN), SUPPLY_SCAP_NONE);
    EXPECT_EQ(SupplyStatus::scapMv(-0.1f), SUPPLY_SCAP_NONE);
    EXPECT_EQ(SupplyStatus::scapMv(2.4996f), 2500u);
    EXPECT_EQ(SupplyStatus::scapMv(0.0f), 0u);
    EXPECT_EQ(SupplyStatus::scapMv(1.0e6f), 65534u);   // never the none value
}

TEST(SupplyLatch1409, TheRecordCarriesThisRunAndTheRunBefore)
{
    Rtc before = {};
    SupplyStatus::takePrevious(before);
    SupplyStatus::level(before.pg_rail, true, 0);
    SupplyStatus::fall(before.pg_rail, 9000);
    before.alive_ms = 9500;
    before.scap_mv  = 1300;
    before.lines    = SUP_PG_RAIL_WIRED | SUP_SCAP_SENSE;

    Rtc rtc = before;
    const Previous prev = SupplyStatus::takePrevious(rtc);
    SupplyStatus::level(rtc.pg_rail, true, 0);
    SupplyStatus::level(rtc.pg_rail, false, 4000);
    rtc.lines   = SUP_PG_RAIL_WIRED | SUP_VBUCK_OK_WIRED | SUP_VBUCK_OK_HIGH | SUP_SCAP_SENSE;
    rtc.scap_mv = 2430;

    const SupplyStatusData r = SupplyStatus::record(123456789u, 4250, SUPPLY_CAUSE_PG_RAIL,
                                                    rtc, 2 /*CHARGED*/, 9 /*brownout*/, prev);
    EXPECT_EQ(r.time_us, 123456789u);
    EXPECT_EQ(r.version, SUPPLY_STATUS_VERSION);
    EXPECT_EQ(r.cause, SUPPLY_CAUSE_PG_RAIL);
    EXPECT_EQ(r.lines, rtc.lines);
    EXPECT_EQ(r.holdup_state, 2u);
    EXPECT_EQ(r.scap_mv, 2430u);
    EXPECT_EQ(r.pg_rail_falls, 1u);
    EXPECT_EQ(r.vbuck_ok_falls, 0u);
    EXPECT_EQ(r.pg_rail_fall_age_ms, 250u);
    EXPECT_EQ(r.vbuck_ok_fall_age_ms, SUPPLY_MS_NONE);
    EXPECT_EQ(r.reset_reason, 9u);
    EXPECT_EQ(r.prev_flags, SUP_PREV_VALID | SUP_PG_RAIL_WIRED | SUP_SCAP_SENSE);
    EXPECT_EQ(r.prev_run_ms, 9500u);
    EXPECT_EQ(r.prev_pg_rail_lead_ms, 500u);
    EXPECT_EQ(r.prev_vbuck_ok_lead_ms, SUPPLY_MS_NONE);
    EXPECT_EQ(r.prev_pg_rail_falls, 1u);
    EXPECT_EQ(r.prev_vbuck_ok_falls, 0u);
    EXPECT_EQ(r.prev_scap_mv, 1300u);

    // No run before (a power-on): nothing in the prev_* fields but "none".
    const SupplyStatusData cold = SupplyStatus::record(1, 1, 0, rtc, 0, 1, Previous{});
    EXPECT_EQ(cold.prev_flags, 0u);
    EXPECT_EQ(cold.prev_run_ms, 0u);
    EXPECT_EQ(cold.prev_pg_rail_lead_ms, SUPPLY_MS_NONE);
    EXPECT_EQ(cold.prev_vbuck_ok_lead_ms, SUPPLY_MS_NONE);
    EXPECT_EQ(cold.prev_scap_mv, SUPPLY_SCAP_NONE);
}
