// The battery taken off and put back with the flight computer off, seen from
// the once-a-second voltage reading (battery_return_policy.h, #2157).
#include <gtest/gtest.h>

#include <cmath>
#include <initializer_list>

#include "battery_return_policy.h"

using BatteryReturn::Watch;

namespace
{

constexpr float kGone = 0.1f;

int returns(std::initializer_list<float> volts)
{
    Watch w;
    int n = 0;
    for (float v : volts) n += w.onReading(true, v);
    return n;
}

}  // namespace

TEST(BatteryReturn, TwoReadingsWithoutThenOneWith)
{
    EXPECT_EQ(returns({7.8f, 7.8f, kGone, kGone, 7.8f}), 1);
    EXPECT_EQ(returns({7.8f, kGone, kGone, kGone, kGone, kGone, 7.8f, 7.8f, 7.8f}), 1);
}

TEST(BatteryReturn, ABatteryThatNeverLeftOpensNothing)
{
    EXPECT_EQ(returns({7.8f, 7.8f, 7.7f, 7.8f}), 0);
    EXPECT_EQ(returns({7.8f, kGone, 7.8f}), 0) << "one reading is a wobble";
    EXPECT_EQ(returns({7.8f, kGone, 7.8f, kGone, 7.8f}), 0) << "two that are not in a row";
}

TEST(BatteryReturn, EveryReturnCountsOnce)
{
    EXPECT_EQ(returns({kGone, kGone, 7.8f, 7.8f, kGone, kGone, 8.2f, 8.2f}), 2);
}

TEST(BatteryReturn, UsbAloneIsNoBattery)
{
    EXPECT_EQ(returns({7.8f, 4.9f, 5.2f, 7.8f}), 1);
    EXPECT_EQ(returns({kGone, kGone, 5.2f, 5.2f}), 0);
}

TEST(BatteryReturn, EveryPackTheBoardTakesCountsAsOne)
{
    // A nearly empty LiPo, two LiFePO4 cells, and a pack that is too high.
    for (float v : {6.0f, 6.6f, 8.4f, 12.6f}) EXPECT_EQ(returns({kGone, kGone, v}), 1) << v;
}

TEST(BatteryReturn, AFailedReadingSaysNothing)
{
    Watch w;
    EXPECT_FALSE(w.onReading(true, 7.8f));
    // The sensor stops answering for a while: no battery left the board.
    for (int i = 0; i < 5; ++i) EXPECT_FALSE(w.onReading(false, 0.0f));
    EXPECT_FALSE(w.onReading(true, 7.8f));

    // Nor does a failure in between undo two readings without one.
    EXPECT_FALSE(w.onReading(true, kGone));
    EXPECT_FALSE(w.onReading(false, 0.0f));
    EXPECT_FALSE(w.onReading(true, NAN));
    EXPECT_FALSE(w.onReading(true, kGone));
    EXPECT_FALSE(w.onReading(false, 7.8f));
    EXPECT_TRUE(w.onReading(true, 7.8f));
}
