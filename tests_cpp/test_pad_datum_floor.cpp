// When the pad datum may back the GNSS main-deploy backstop (#834 item 4), on
// every receiver: flight_computer/main/pad_datum_floor.h, with config.h's
// floor as the V10 board's GNSS-board image builds it (TR_BOARD_V10,
// TR_GNSS_DRIVER_SDR).
//
// The GNSS board's fix comes once a second, and the datum freezes 2 minutes
// after its first fix (main.cpp REF_POS_MAX_AGE_MS, pinned by
// tests/unit/test_pad_datum_floor_wiring.py): about 121 fixes, under the
// 300-fix floor, so the backstop never armed on it. A receiver that fixes once
// a second now needs 30 fixes spanning 30 s; every other receiver keeps the
// 300-fix floor exactly. And the snapshot byte that carries the backstop's own
// height datum (the receiver's, which the raw filter's datum sat ~11 m from on
// 2026-11-21) across a reboot.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include "config.h"   // flight_computer/main/config.h
#include "pad_datum_floor.h"

#if !TR_BOARD_V10 || !(defined(TR_GNSS_DRIVER_SDR) && TR_GNSS_DRIVER_SDR)
#error "test_pad_datum_floor is built with TR_BOARD_V10=1 TR_GNSS_DRIVER_SDR=1"
#endif

namespace {

constexpr pad_datum_floor::Floor kFloor = {config::MAIN_DEPLOY_REF_MIN_FIXES,
                                           config::MAIN_DEPLOY_REF_MIN_FIXES_1HZ,
                                           config::MAIN_DEPLOY_REF_MIN_SPAN_MS_1HZ};
constexpr uint32_t kDatumMaxAgeMs = 120000;   // main.cpp REF_POS_MAX_AGE_MS

// The datum as main.cpp builds it: a fix every period_ms from first_ms, the
// first starting its clock; it freezes on the fix that is 2 minutes after the
// first, or at launch_ms (no fix at or after it is taken).
struct Datum
{
    uint32_t fixes = 0;
    uint32_t first_ms = 0;
    uint32_t last_ms = 0;
    bool frozen = false;
};

Datum build(uint32_t first_ms, uint32_t period_ms, uint32_t launch_ms)
{
    Datum d;
    for (uint32_t t = first_ms; !d.frozen && t < launch_ms; t += period_ms)
    {
        if (d.fixes == 0) d.first_ms = t;
        d.fixes++;
        d.last_ms = t;
        if (t - d.first_ms >= kDatumMaxAgeMs) d.frozen = true;
    }
    return d;
}

bool converged(const Datum& d, bool once_a_second)
{
    return pad_datum_floor::converged(d.fixes, pad_datum_floor::spanMs(d.fixes, d.first_ms, d.last_ms),
                                      once_a_second, kFloor);
}

// The rule before this change: the count alone
bool oldRule(uint32_t fixes) { return fixes >= config::MAIN_DEPLOY_REF_MIN_FIXES; }

}  // namespace

TEST(PadDatumFloor, TheFloorAsConfigured)
{
    EXPECT_EQ(config::MAIN_DEPLOY_REF_MIN_FIXES, 300u);
    EXPECT_EQ(config::MAIN_DEPLOY_REF_MIN_FIXES_1HZ, 30u);
    EXPECT_EQ(config::MAIN_DEPLOY_REF_MIN_SPAN_MS_1HZ, 30000u);
    // 300 fixes at the ~10 Hz the floor was sized for are the same 30 s
    EXPECT_EQ(config::MAIN_DEPLOY_REF_MIN_FIXES * 100u, config::MAIN_DEPLOY_REF_MIN_SPAN_MS_1HZ);
    // reachable inside the 2-minute datum, with room for fixes the init gate refuses
    EXPECT_LT(config::MAIN_DEPLOY_REF_MIN_SPAN_MS_1HZ * 2u, kDatumMaxAgeMs);
    EXPECT_LT(config::MAIN_DEPLOY_REF_MIN_FIXES_1HZ * 2u, kDatumMaxAgeMs / 1000u);
}

TEST(PadDatumFloor, TheDefectTheGnssBoardsTwoMinuteDatumNeverReachedThreeHundred)
{
    // one fix a second from its first, frozen 2 minutes on
    const Datum d = build(5000, 1000, 600000);
    EXPECT_TRUE(d.frozen);
    EXPECT_EQ(d.fixes, 121u);
    EXPECT_EQ(pad_datum_floor::spanMs(d.fixes, d.first_ms, d.last_ms), kDatumMaxAgeMs);
    EXPECT_FALSE(oldRule(d.fixes)) << "the backstop never armed on the GNSS board";
    EXPECT_TRUE(converged(d, true)) << "now it does";
}

TEST(PadDatumFloor, EveryOtherReceiverKeepsTheCountFloorExactly)
{
    // not once a second: the count alone decides, whatever the span
    const uint32_t spans[] = {0u, 1u, 29999u, 30000u, 30001u, 119999u, 120000u, 600000u, 0xFFFFFFFFu};
    for (uint32_t n = 0; n <= 1000; n++)
        for (uint32_t s : spans)
            ASSERT_EQ(pad_datum_floor::converged(n, s, false, kFloor), oldRule(n)) << n << " fixes over " << s << " ms";
}

TEST(PadDatumFloor, OnceASecondItIsNeverStricterThanTheCount)
{
    const uint32_t spans[] = {0u, 1000u, 29999u, 30000u, 120000u};
    for (uint32_t n = 0; n <= 1000; n++)
        for (uint32_t s : spans)
            if (oldRule(n)) ASSERT_TRUE(pad_datum_floor::converged(n, s, true, kFloor)) << n << " " << s;
}

TEST(PadDatumFloor, OnceASecondItNeedsThirtyFixesAndThirtySeconds)
{
    // the edges, each alone
    EXPECT_TRUE(pad_datum_floor::converged(30, 30000, true, kFloor));
    EXPECT_FALSE(pad_datum_floor::converged(29, 30000, true, kFloor)) << "one fix short";
    EXPECT_FALSE(pad_datum_floor::converged(30, 29999, true, kFloor)) << "a millisecond short";
    // a fast receiver the test calls once a second: its 30 fixes in 1.5 s do not pass
    EXPECT_FALSE(pad_datum_floor::converged(30, 1450, true, kFloor));
    EXPECT_FALSE(pad_datum_floor::converged(299, 14900, true, kFloor));
    // gaps: few fixes over a long span do not pass
    EXPECT_FALSE(pad_datum_floor::converged(29, 120000, true, kFloor));
    EXPECT_FALSE(pad_datum_floor::converged(2, 120000, true, kFloor));
    EXPECT_FALSE(pad_datum_floor::converged(0, 0, true, kFloor));
}

TEST(PadDatumFloor, ALaunchSoonAfterTheBoardsFirstFixLeavesTheBackstopOff)
{
    // the datum freezes at launch: the board's first fix at 10 s, launch on
    for (uint32_t launch_after_ms = 1000; launch_after_ms <= 200000; launch_after_ms += 500)
    {
        const Datum d = build(10000, 1000, 10000 + launch_after_ms);
        const bool want = launch_after_ms > 30000;   // the fix at +30 s, the 31st, spans 30 s
        ASSERT_EQ(converged(d, true), want) << "launch " << launch_after_ms << " ms after the first fix, "
                                            << d.fixes << " fixes";
        ASSERT_FALSE(converged(d, false)) << "121 at most: never 300";
    }
}

TEST(PadDatumFloor, TheTwentyHertzReceiversStillArmAtTheirFifteenSeconds)
{
    // the mosaic-G5 and the PX1105R at 20 Hz, the u-blox at 18 Hz (55 ms):
    // the 300th fix arms it, whichever way the receiver is called
    for (uint32_t period : {50u, 55u})
    {
        const Datum short_of = build(0, period, 299 * period);   // 299 fixes
        const Datum at = build(0, period, 299 * period + 1);     // the 300th
        EXPECT_EQ(short_of.fixes, 299u);
        EXPECT_EQ(at.fixes, 300u);
        EXPECT_FALSE(converged(short_of, false));
        EXPECT_TRUE(converged(at, false));
        EXPECT_FALSE(converged(short_of, true)) << "under 30 s: the once-a-second clause does not pass it";
        EXPECT_TRUE(converged(at, true));
    }
}

TEST(PadDatumFloor, TheGateRefusingMostFixesOnlyDelaysIt)
{
    // one fix in three passes the init gate: 30 of them by 87 s, inside the 2 minutes
    const Datum early = build(0, 3000, 60001);
    EXPECT_EQ(early.fixes, 21u);
    EXPECT_FALSE(converged(early, true));
    const Datum late = build(0, 3000, 87001);
    EXPECT_EQ(late.fixes, 30u);
    EXPECT_TRUE(converged(late, true));
}

TEST(PadDatumFloor, ARestoredDatumPassesOnEveryReceiver)
{
    // a reboot in flight re-seeds the count to MAIN_DEPLOY_REF_MIN_FIXES from
    // the snapshot's ref_datum_converged, with no span (main.cpp)
    EXPECT_TRUE(pad_datum_floor::converged(config::MAIN_DEPLOY_REF_MIN_FIXES, 0, false, kFloor));
    EXPECT_TRUE(pad_datum_floor::converged(config::MAIN_DEPLOY_REF_MIN_FIXES, 0, true, kFloor));
    EXPECT_FALSE(pad_datum_floor::converged(0, 0, true, kFloor)) << "not converged restores as 0";
}

TEST(PadDatumFloor, TheSpanIsFirstFixToLatest)
{
    EXPECT_EQ(pad_datum_floor::spanMs(0, 1000, 50000), 0u) << "no fixes";
    EXPECT_EQ(pad_datum_floor::spanMs(1, 1000, 50000), 0u) << "one fix spans nothing";
    EXPECT_EQ(pad_datum_floor::spanMs(2, 1000, 31000), 30000u);
    // the millisecond clock wraps between them
    EXPECT_EQ(pad_datum_floor::spanMs(31, 0xFFFFC000u, 0x00003530u), 30000u);
}

// ---- The backstop's own height datum across a reboot: the snapshot's
// ref_datum_converged byte, bit 0 the verdict, bits 1-7 the split in meters

TEST(PadDatumSnapshot, EveryWholeSplitInRangeComesBack)
{
    for (int m = pad_datum_floor::kSplitMinM; m <= pad_datum_floor::kSplitMaxM; m++)
    {
        const uint8_t b = pad_datum_floor::snapshotByte(true, static_cast<double>(m));
        ASSERT_TRUE(pad_datum_floor::snapshotConverged(b)) << m;
        ASSERT_EQ(pad_datum_floor::snapshotSplitM(b), static_cast<double>(m)) << m;
    }
    EXPECT_EQ(pad_datum_floor::kSplitMinM, -64);
    EXPECT_EQ(pad_datum_floor::kSplitMaxM, 63);
}

TEST(PadDatumSnapshot, ASplitComesBackToWithinHalfAMeter)
{
    for (double x = -64.4; x <= 63.4; x += 0.01)
    {
        const uint8_t b = pad_datum_floor::snapshotByte(true, x);
        ASSERT_TRUE(pad_datum_floor::snapshotConverged(b)) << x;
        ASSERT_LE(std::fabs(pad_datum_floor::snapshotSplitM(b) - x), 0.5 + 1e-9) << x;
    }
}

TEST(PadDatumSnapshot, TheFlightOf2026_11_21)
{
    // the datum (the raw filter's own height) 10.64 m, the board's pad fix -0.33 m
    const double datum = 10.64, rx = -0.33;
    const uint8_t b = pad_datum_floor::snapshotByte(true, rx - datum);
    ASSERT_TRUE(pad_datum_floor::snapshotConverged(b));
    const double restored = datum + pad_datum_floor::snapshotSplitM(b);
    EXPECT_NEAR(restored, rx, 0.5) << "a reboot measures from the receiver's own height, not the filter's";
}

TEST(PadDatumSnapshot, ADatumNotConvergedRecordsNothing)
{
    EXPECT_EQ(pad_datum_floor::snapshotByte(false, 0.0), 0u);
    EXPECT_EQ(pad_datum_floor::snapshotByte(false, -11.0), 0u);
    EXPECT_FALSE(pad_datum_floor::snapshotConverged(0u));
    EXPECT_EQ(pad_datum_floor::snapshotSplitM(0u), 0.0);
}

TEST(PadDatumSnapshot, ASplitItCannotCarryLeavesTheRestoredBackstopOff)
{
    for (double x : {-64.6, -65.0, 63.6, 64.0, -1000.0, 1000.0, std::nan(""), HUGE_VAL, -HUGE_VAL})
        EXPECT_EQ(pad_datum_floor::snapshotByte(true, x), 0u) << x;
    // the edges round to the nearest meter
    EXPECT_TRUE(pad_datum_floor::snapshotConverged(pad_datum_floor::snapshotByte(true, -64.4)));
    EXPECT_TRUE(pad_datum_floor::snapshotConverged(pad_datum_floor::snapshotByte(true, 63.4)));
}

TEST(PadDatumSnapshot, EveryOlderWritersByteReadsAsItDid)
{
    // 0 and 1 are all an older writer wrote: not converged, and converged with
    // no split (the restore measures from ref_alt_m, as it always has)
    EXPECT_FALSE(pad_datum_floor::snapshotConverged(0u));
    EXPECT_TRUE(pad_datum_floor::snapshotConverged(1u));
    EXPECT_EQ(pad_datum_floor::snapshotSplitM(1u), 0.0);
    // and a converged datum with no split writes that same 1
    EXPECT_EQ(pad_datum_floor::snapshotByte(true, 0.0), 1u);
    EXPECT_EQ(pad_datum_floor::snapshotByte(true, 0.4), 1u);
}

TEST(PadDatumSnapshot, BitZeroIsAlwaysTheVerdict)
{
    for (unsigned b = 0; b < 256; b++)
    {
        ASSERT_EQ(pad_datum_floor::snapshotConverged(static_cast<uint8_t>(b)), (b & 1u) != 0u) << b;
        if ((b & 1u) == 0u) ASSERT_EQ(pad_datum_floor::snapshotSplitM(static_cast<uint8_t>(b)), 0.0) << b;
    }
}
