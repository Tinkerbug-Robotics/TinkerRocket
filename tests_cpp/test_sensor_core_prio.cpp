// #1798: the FC's sensor-core task priorities (TR_Sensor_Collector/sensor_core_prio.h).
// The header's static_asserts hold the order at compile time; these state the
// layout the docs draw, and the order once more where a test run shows it.

#include <gtest/gtest.h>

#include "sensor_core_prio.h"

using namespace SensorCorePrio;

TEST(SensorCorePrio, TheBuilderIsAboveIdleAndBelowTheFilter)
{
    // at idle's level the builder alternated with the idle task every tick:
    // half of the core's spare time, and a build_us twice its CPU time
    EXPECT_GT(kRawMeas, kIdle);
    EXPECT_LT(kRawMeas, kRawFilter);
}

TEST(SensorCorePrio, EveryTaskKeepsItsOldOrderAndCompany)
{
    EXPECT_EQ(kScapSense, kRawFilter);            // V_SCAP beside the filter
    EXPECT_LT(kRawFilter, kI2sSender);            // the sender above the filter...
    EXPECT_LT(kI2sSender, kGnssPoll);             // ...and alone at its level
    EXPECT_LT(kI2sSender, kMagPoll);
    EXPECT_EQ(kGnssPoll, kMagPoll);               // the two polls together
    EXPECT_LT(kGnssPoll, kImuPoll);               // the IMU above everything
}

TEST(SensorCorePrio, TheLayoutTheDocsDraw)
{
    // docs/architecture/flight-computer.md, "Two cores": each level one up
    // from before #1798, the builder's from the idle task's
    EXPECT_EQ(kRawMeas, 1);
    EXPECT_EQ(kRawFilter, 2);
    EXPECT_EQ(kScapSense, 2);
    EXPECT_EQ(kI2sSender, 3);
    EXPECT_EQ(kGnssPoll, 4);
    EXPECT_EQ(kMagPoll, 4);
    EXPECT_EQ(kImuPoll, 5);
}
