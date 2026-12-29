// The base station's memory of where a rocket last had a fix (#2157, C4).

#include <gtest/gtest.h>
#include <cmath>

#include "bs_last_fix.h"

using namespace bs_last_fix;

TEST(BsLastFix, NothingToSendBeforeTheFirstFix) {
    LastFix f;
    onPacket(f, NAN, NAN, 0, 1000);
    EXPECT_FALSE(sendWith(f, NAN, NAN, 0));
}

TEST(BsLastFix, ARocketThatLostItsFixIsStillWhereItLastWas) {
    LastFix f;
    onPacket(f, 40.12345, -105.25, 11, 10000);
    onPacket(f, NAN, NAN, 0, 95000);
    ASSERT_TRUE(sendWith(f, NAN, NAN, 0));
    EXPECT_DOUBLE_EQ(f.lat_deg, 40.12345);
    EXPECT_DOUBLE_EQ(f.lon_deg, -105.25);
    EXPECT_EQ(ageSeconds(f, 95000), 85U);
}

TEST(BsLastFix, AWeakFixNeitherReplacesNorHidesIt) {
    // Three satellites: the apps do not take that position either.
    LastFix f;
    onPacket(f, 40.0, -105.0, 9, 1000);
    onPacket(f, 41.0, -106.0, 3, 2000);
    EXPECT_DOUBLE_EQ(f.lat_deg, 40.0);
    EXPECT_TRUE(sendWith(f, 41.0, -106.0, 3));
}

TEST(BsLastFix, NotSentBesideAGoodPosition) {
    LastFix f;
    onPacket(f, 40.0, -105.0, 9, 1000);
    EXPECT_FALSE(sendWith(f, 40.0, -105.0, 9));
}

TEST(BsLastFix, TheNewestGoodPositionWins) {
    LastFix f;
    onPacket(f, 40.0, -105.0, 9, 1000);
    onPacket(f, 40.1, -105.1, 4, 5000);
    EXPECT_DOUBLE_EQ(f.lat_deg, 40.1);
    EXPECT_EQ(ageSeconds(f, 5999), 0U);
    EXPECT_EQ(ageSeconds(f, 6000), 1U);
}

TEST(BsLastFix, ZeroZeroIsNoPosition) {
    LastFix f;
    onPacket(f, 0.0, 0.0, 9, 1000);
    EXPECT_FALSE(f.valid);
}

TEST(BsLastFix, TheAgeSurvivesTheClockWrapping) {
    LastFix f;
    onPacket(f, 40.0, -105.0, 9, 0xFFFFFC18U);   // 1 s before millis() wraps
    EXPECT_EQ(ageSeconds(f, 2000), 3U);
}
