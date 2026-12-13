// Host tests for bs_log_writer.h: when the base station's log writer task may
// start a write (#2000). The bench case: two rockets hopping at 500 ms, slots at
// 0 and 167 ms, a FAST frame 102 ms on air.

#include <gtest/gtest.h>

#include "bs_log_writer.h"

using namespace bs_log_writer;

namespace {

constexpr uint32_t kFrameMs = 102;

Gate hopping(uint32_t safe_until_ms)
{
    Gate g;
    g.following_hop = true;
    g.safe_until_ms = safe_until_ms;
    return g;
}

}  // namespace

TEST(BsLogWriter, OneChannelWritesAnyTime)
{
    // Not following hopping rockets: the radio stays put, so a stall only
    // delays reading a frame.
    Gate g;
    EXPECT_TRUE(mayWrite(g, 1000, 1000, 0));
    EXPECT_TRUE(mayWrite(g, 1000, 1000, kRingBytes - 1));
}

TEST(BsLogWriter, HoppingWritesOnlyBeforeTheFrameEnds)
{
    // The radio sits on the V9's window (frame at t=1000): open until its end.
    const uint32_t until = safeUntil(1000, kFrameMs);
    EXPECT_EQ(until, 1102u);
    EXPECT_TRUE(mayWrite(hopping(until), 980, 980, 75));    // window open, 20 ms early
    EXPECT_TRUE(mayWrite(hopping(until), 1101, 980, 75));
    // From the frame's end to the next window (the V10's at 1167), the loop
    // must be free to retune: no write starts there.
    EXPECT_FALSE(mayWrite(hopping(until), 1102, 1100, 75));
    EXPECT_FALSE(mayWrite(hopping(until), 1140, 1100, 75));
}

TEST(BsLogWriter, ARecordThatWaitedTooLongIsWrittenAnyway)
{
    // Every rocket missing: no window opens, but the log keeps up.
    const Gate g = hopping(500);
    EXPECT_FALSE(mayWrite(g, 2000, 2000 - kForceAfterMs + 1, 75));
    EXPECT_TRUE(mayWrite(g, 2000, 2000 - kForceAfterMs, 75));
}

TEST(BsLogWriter, AHalfFullBufferIsWrittenAnyway)
{
    const Gate g = hopping(500);
    EXPECT_FALSE(mayWrite(g, 2000, 1999, kForceBytes - 1));
    EXPECT_TRUE(mayWrite(g, 2000, 1999, kForceBytes));
}

TEST(BsLogWriter, TheGateWorksAcrossTheMillisWrap)
{
    const uint32_t start = 0xFFFFFFF0u;
    const uint32_t until = safeUntil(start, kFrameMs);   // wraps past zero
    EXPECT_TRUE(mayWrite(hopping(until), start, start, 75));
    EXPECT_TRUE(mayWrite(hopping(until), 50, start, 75));
    EXPECT_FALSE(mayWrite(hopping(until), until, until, 75));
}

TEST(BsLogWriter, RecordsLeaveRoomForControlMessages)
{
    // A stop or a rename must always fit: records stop short of the reserve.
    const size_t rec = 76;   // a packed FAST record plus the type byte
    EXPECT_TRUE(recordFits(rec + kMsgOverhead + kControlReserve, rec));
    EXPECT_FALSE(recordFits(rec + kMsgOverhead + kControlReserve - 1, rec));
    EXPECT_FALSE(recordFits(0, rec));
}

TEST(BsLogWriter, TheBufferHoldsLongerThanTheForceDelay)
{
    // Two rockets log about 280 B/s; the buffer must outlast a forced write's
    // wait many times over, so a slow flash never drops records.
    EXPECT_GT(kRingBytes / 280u * 1000u, 10u * kForceAfterMs);
}
