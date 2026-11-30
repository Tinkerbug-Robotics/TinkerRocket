// #1792: whether an ephemeris is the receiver's today, its week counted
// (TR_RawGnssShadow/eph_week_check.h). The stage's two paths through it are in
// test_raw_gnss_stage_v9.cpp; this is the rule at its edges.

#include <gtest/gtest.h>

#include "eph_week_check.h"

namespace {

constexpr double kMax = 4.0 * 3600.0;   // RawGnssMeasStage::kEphMaxOffsetS

gps_eph_t eph(int sys, int week, double toe)
{
    gps_eph_t e{};
    e.valid = 1;
    e.sys = sys;
    e.prn = 5;
    e.week = week;
    e.toe = toe;
    return e;
}

TEST(EphWeek, todaysToeWithinTheLimit)
{
    for (bool tw : {false, true})
    {
        EXPECT_TRUE(EphWeek::nearReceiver(eph(GNSS_SYS_GPS, 2440, 302400.0), 2440, 302400.0, kMax, tw));
        EXPECT_TRUE(EphWeek::nearReceiver(eph(GNSS_SYS_GPS, 2440, 302400.0 + kMax), 2440, 302400.0, kMax, tw));
        EXPECT_FALSE(EphWeek::nearReceiver(eph(GNSS_SYS_GPS, 2440, 302400.0 + kMax + 1.0), 2440, 302400.0, kMax, tw));
        EXPECT_TRUE(EphWeek::nearReceiver(eph(GNSS_SYS_GPS, 2440, 302400.0 - kMax), 2440, 302400.0, kMax, tw));
        EXPECT_FALSE(EphWeek::nearReceiver(eph(GNSS_SYS_GPS, 2440, 302400.0 - kMax - 1.0), 2440, 302400.0, kMax, tw));
    }
}

TEST(EphWeek, aCopyWholeWeeksOffIsNotToday)
{
    for (bool tw : {false, true})
        for (int off : {-2, -1, 1, 2})
            EXPECT_FALSE(EphWeek::nearReceiver(eph(GNSS_SYS_GAL, 2440 + off, 302400.0), 2440, 302400.0, kMax, tw))
                << off << tw;
}

TEST(EphWeek, BeiDousToeIsInBeiDouTime)
{
    // 14 s behind GPS: the same instant's toe is 14 s less
    EXPECT_TRUE(EphWeek::nearReceiver(eph(GNSS_SYS_BDS, 2440, 302400.0 - kMax - 10.0), 2440, 302400.0, kMax, false));
    EXPECT_FALSE(EphWeek::nearReceiver(eph(GNSS_SYS_BDS, 2440, 302400.0 + kMax - 10.0), 2440, 302400.0, kMax, false));
}

TEST(EphWeek, noWeekIsNothingToCheckBy)
{
    EXPECT_TRUE(EphWeek::nearReceiver(eph(GNSS_SYS_GPS, 0, 0.0), 2440, 302400.0, kMax, false));
}

TEST(EphWeek, aGpsSetSentBeforeTheTurnCarriesTheWeekBefore)
{
    // RTCM's week is the week of transmission. A GPS set is sent up to 2 h
    // before its toe: the one sent late on Saturday for Sunday 00:00
    const gps_eph_t sat = eph(GNSS_SYS_GPS, 2440, 0.0);
    EXPECT_TRUE(EphWeek::nearReceiver(sat, 2440, 604790.0, kMax, true)) << "before the turn";
    EXPECT_TRUE(EphWeek::nearReceiver(sat, 2441, 30.0, kMax, true)) << "after it";
    EXPECT_FALSE(EphWeek::nearReceiver(sat, 2440, 604790.0, kMax, false)) << "a toe's week: a week early";
    // only a toe in a week's first 2 h
    EXPECT_TRUE(EphWeek::nearReceiver(eph(GNSS_SYS_GPS, 2440, EphWeek::kGpsLeadS), 2441, 30.0, kMax, true));
    EXPECT_FALSE(EphWeek::nearReceiver(eph(GNSS_SYS_GPS, 2440, EphWeek::kGpsLeadS + 16.0), 2441, 30.0, kMax, true));
    // and at most 2 h ahead of the receiver, as a GPS set can be
    EXPECT_TRUE(EphWeek::nearReceiver(eph(GNSS_SYS_GPS, 2440, 3600.0), 2440, 603000.0, kMax, true));   // 1.5 h ahead
    EXPECT_FALSE(EphWeek::nearReceiver(eph(GNSS_SYS_GPS, 2440, 3600.0), 2440, 600000.0, kMax, true));  // 2.3 h
    // not for Galileo or BeiDou: they are sent after their toe
    EXPECT_FALSE(EphWeek::nearReceiver(eph(GNSS_SYS_GAL, 2440, 0.0), 2440, 604790.0, kMax, true));
    EXPECT_FALSE(EphWeek::nearReceiver(eph(GNSS_SYS_BDS, 2440, 600.0), 2441, 30.0, kMax, true));
}

TEST(EphWeek, aGalileoOrBeiDouSetSentAfterTheTurnCarriesTheWeekAfter)
{
    // #1792's review: a Galileo batch is sent about 11 min after its toe, a
    // BeiDou set 18 s. One with a toe late on Saturday, sent after the turn,
    // carries the new week
    EXPECT_TRUE(EphWeek::nearReceiver(eph(GNSS_SYS_GAL, 2441, 604200.0), 2441, 65.0, kMax, true));
    EXPECT_FALSE(EphWeek::nearReceiver(eph(GNSS_SYS_GAL, 2441, 604200.0), 2441, 65.0, kMax, false)) << "a driver's";
    // BeiDou in BeiDou time: toe 604786 BDT is the GPS week's end
    EXPECT_TRUE(EphWeek::nearReceiver(eph(GNSS_SYS_BDS, 2441, 604786.0), 2441, 20.0, kMax, true));
    // only a toe in a week's last hour
    EXPECT_TRUE(EphWeek::nearReceiver(eph(GNSS_SYS_GAL, 2441, 604800.0 - EphWeek::kLagS), 2441, 30.0, kMax, true));
    EXPECT_FALSE(EphWeek::nearReceiver(eph(GNSS_SYS_GAL, 2441, 604800.0 - EphWeek::kLagS - 60.0), 2441, 30.0, kMax, true));
    // not for GPS: it is sent before its toe
    EXPECT_FALSE(EphWeek::nearReceiver(eph(GNSS_SYS_GPS, 2441, 604200.0), 2441, 65.0, kMax, true));
}

TEST(EphWeek, theWindowTheWeekOfTransmissionLeaves)
{
    // a GPS copy exactly a week old, its toe in a week's first 2 h, the
    // receiver within 4 h of it: taken for one sent before the turn
    EXPECT_TRUE(EphWeek::nearReceiver(eph(GNSS_SYS_GPS, 2439, 3600.0), 2440, 3000.0, kMax, true));
    EXPECT_FALSE(EphWeek::nearReceiver(eph(GNSS_SYS_GPS, 2439, 3600.0), 2440, 3000.0, kMax, false));
    // a copy dated a week ahead is no such copy
    EXPECT_FALSE(EphWeek::nearReceiver(eph(GNSS_SYS_GPS, 2441, 7200.0), 2440, 7000.0, kMax, true));
}

TEST(EphWeek, theOffsetIsTheNearestReading)
{
    EXPECT_DOUBLE_EQ(EphWeek::offsetS(eph(GNSS_SYS_GPS, 2440, 302400.0), 2440, 300000.0, true), 2400.0);
    EXPECT_DOUBLE_EQ(EphWeek::offsetS(eph(GNSS_SYS_GPS, 2439, 302400.0), 2440, 302400.0, true), 604800.0);
    EXPECT_DOUBLE_EQ(EphWeek::offsetS(eph(GNSS_SYS_GPS, 2440, 0.0), 2441, 30.0, true), 30.0);
    EXPECT_DOUBLE_EQ(EphWeek::offsetS(eph(GNSS_SYS_GPS, 2440, 0.0), 2441, 30.0, false), 604830.0);
    EXPECT_DOUBLE_EQ(EphWeek::offsetS(eph(GNSS_SYS_GPS, 0, 0.0), 2441, 30.0, false), 0.0) << "no week";
}

}  // namespace
