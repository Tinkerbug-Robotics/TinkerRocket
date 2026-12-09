// Host tests for whether the gnss-sdr-dev board's own IMU aids its tracking
// loops, as the flight computer reports it to the apps' health dot
// (flight_computer/main/sdr_imu_status_policy.h): from each epoch's aiding
// block (4001 sub-type 1, SdrAid.cpp decodeEpochAid) and the board's mounting
// report (4001 sub-type 5, SdrRtcm.cpp decodeTrAlign). The epoch frames are
// test_sdr_aid.cpp's goldens.
#include <gtest/gtest.h>

#include <initializer_list>
#include <vector>

#include "RocketComputerTypes.h"
#include "SdrAid.h"
#include "SdrRtcm.h"
#include "sdr_imu_status_policy.h"

namespace {

using sdr_imu_status::Tracker;
using Bytes = std::vector<uint8_t>;

// test_sdr_aid.cpp's E1: a version 1 block, the board's IMU aiding
const Bytes kE1 = {
    0xD3, 0x00, 0x22, 0xFA, 0x11, 0x09, 0x57, 0x90, 0x32, 0x0F, 0xDA, 0x17,
    0xB8, 0x7F, 0xFF, 0xFF, 0xFF, 0xFE, 0x29, 0x0C, 0xBA, 0xD6, 0xC4, 0x8D,
    0x15, 0x9E, 0x26, 0xAF, 0x03, 0x0A, 0xEF, 0x01, 0x86, 0x34, 0xF0, 0x29,
    0x40, 0x7C, 0x97, 0xF2};
// and E4: a version 2 block, the IMU refused by the pad check
const Bytes kE4 = {
    0xD3, 0x00, 0x29, 0xFA, 0x11, 0x09, 0x57, 0x90, 0x32, 0x0F, 0xDA, 0x17,
    0xB8, 0x7F, 0xFF, 0xFF, 0xFF, 0xFE, 0x29, 0x0C, 0xBA, 0xD6, 0xC4, 0x8D,
    0x15, 0x9E, 0x26, 0xAF, 0x03, 0x0A, 0xEF, 0x01, 0x88, 0xA4, 0xB3, 0x8F,
    0x00, 0xD2, 0x40, 0x7F, 0xF7, 0xA0, 0x5C, 0x00, 0x8A, 0xF2, 0xDB};

constexpr int64_t kT = 50'000'000;   // some time after boot, us

sdr_aid::EpochAid block(uint8_t src, uint8_t check, uint8_t why, uint8_t ver = 2)
{
    sdr_aid::EpochAid a;
    a.present = true;
    a.ver = ver;
    a.src = src;
    a.check = check;
    a.why = why;
    return a;
}

sdr_rtcm::TrAlign report(uint8_t imu, uint8_t have = sdr_rtcm::TrAlign::kHaveWhole, uint8_t from = 2,
                         uint8_t frame = sdr_rtcm::TrAlign::kFrameImu)
{
    sdr_rtcm::TrAlign al;
    al.imu = imu;
    al.have = have;
    al.from = from;
    al.frame = frame;
    return al;
}

using sdr_imu_status::Verdict;

void expectVerdict(const Verdict& v, SensorHealthState s, uint8_t why)
{
    EXPECT_EQ(v.state, s);
    EXPECT_EQ(v.why, why);
}

}  // namespace

TEST(SdrImuStatus, NoBoardIsNotApplicable)
{
    Tracker t;
    EXPECT_EQ(t.state(false, kT), SH_NA);
    t.noteAid(block(2, 1, sdr_aid::kWhyAids), kT);
    EXPECT_EQ(t.state(false, kT), SH_NA);   // another receiver on J1: the board's frames do not count
}

TEST(SdrImuStatus, ABoardThatSaysNothingIsDegraded)
{
    Tracker t;
    EXPECT_EQ(t.state(true, kT), SH_DEGRADED);
    sdr_aid::EpochAid none;   // an epoch with no block (an older board image)
    t.noteAid(none, kT);
    EXPECT_EQ(t.state(true, kT), SH_DEGRADED);
}

TEST(SdrImuStatus, TheGoldenEpochs)
{
    Tracker t;
    sdr_aid::EpochAid a;
    ASSERT_TRUE(sdr_aid::decodeEpochAid(kE1.data(), kE1.size(), a));
    t.noteAid(a, kT);
    EXPECT_EQ(t.state(true, kT), SH_OK);
    ASSERT_TRUE(sdr_aid::decodeEpochAid(kE4.data(), kE4.size(), a));
    t.noteAid(a, kT + 10'000);
    EXPECT_EQ(t.state(true, kT + 10'000), SH_BAD);
}

TEST(SdrImuStatus, AidingIsOk)
{
    Tracker t;
    t.noteAid(block(2, 1, sdr_aid::kWhyAids), kT);
    EXPECT_EQ(t.state(true, kT), SH_OK);
    t.noteAid(block(2, 0, sdr_aid::kWhyAids, 1), kT);   // version 1 says no reason
    EXPECT_EQ(t.state(true, kT), SH_OK);
}

TEST(SdrImuStatus, AidingTheVerticalOnlyIsDegraded)
{
    // The board aids with its own levelling before it knows its heading: src 2 (its IMU), why 9.
    Tracker t;
    t.noteAid(block(2, 1, sdr_aid::kWhyVertical), kT);
    EXPECT_EQ(t.state(true, kT), SH_DEGRADED);
    t.noteAid(block(2, 1, sdr_aid::kWhyAids), kT + 10'000);   // its heading found: a full aid
    EXPECT_EQ(t.state(true, kT + 10'000), SH_OK);
    t.noteAid(block(2, 0, sdr_aid::kWhyVertical, 1), kT);      // version 1's bits there are reserved
    EXPECT_EQ(t.state(true, kT), SH_OK);
    // A whole mounting that disagrees with this flight computer's attitude: the board's own, the vertical only
    t.noteAid(block(2, 1, sdr_aid::kWhyMountDisagrees), kT);
    EXPECT_EQ(t.state(true, kT), SH_DEGRADED);
    t.noteAid(block(2, 1, 13), kT);                               // a reason from a later board: not full either
    EXPECT_EQ(t.state(true, kT), SH_DEGRADED);
}

TEST(SdrImuStatus, NotAidingByChoiceOrNoMountingIsDegraded)
{
    Tracker t;
    for (uint8_t why : std::initializer_list<uint8_t>{sdr_aid::kWhyAids, sdr_aid::kWhyLetGo, sdr_aid::kWhyNoMount, 9, 15})
    {
        t.noteAid(block(1, 0, why), kT);   // the GPS-derived rate aids
        EXPECT_EQ(t.state(true, kT), SH_DEGRADED) << int(why);
        t.noteAid(block(0, 0, why), kT);   // nothing aids
        EXPECT_EQ(t.state(true, kT), SH_DEGRADED) << int(why);
    }
}

TEST(SdrImuStatus, RefusedOrDroppedIsBad)
{
    Tracker t;
    t.noteAid(block(0, 2, sdr_aid::kWhyAids), kT);   // the pad check refused it
    EXPECT_EQ(t.state(true, kT), SH_BAD);
    t.noteAid(block(0, 2, sdr_aid::kWhyAids, 1), kT);   // so did version 1's
    EXPECT_EQ(t.state(true, kT), SH_BAD);
    for (uint8_t why : {sdr_aid::kWhyStale, sdr_aid::kWhyGap, sdr_aid::kWhyAttitude, sdr_aid::kWhyNaN,
                        sdr_aid::kWhyRange, sdr_aid::kWhyPadCheck})
    {
        t.noteAid(block(1, 1, why), kT);
        EXPECT_EQ(t.state(true, kT), SH_BAD) << int(why);
    }
    // Version 1's bits there are reserved: never read as a drop
    t.noteAid(block(1, 1, sdr_aid::kWhyGap, 1), kT);
    EXPECT_EQ(t.state(true, kT), SH_DEGRADED);
}

TEST(SdrImuStatus, TheEpochsGoStale)
{
    Tracker t;
    t.noteAid(block(2, 1, sdr_aid::kWhyAids), kT);
    EXPECT_EQ(t.state(true, kT + Tracker::kStaleUs - 1), SH_OK);
    EXPECT_EQ(t.state(true, kT + Tracker::kStaleUs), SH_DEGRADED);
}

TEST(SdrImuStatus, TheReportAloneIsNeverOk)
{
    // Before its first fix the board sends no epochs, only its mounting report:
    // nothing aids before a fix, however whole its mounting.
    Tracker t;
    t.noteAlign(report(2), kT);                                   // aid asked, a whole mounting in use
    EXPECT_EQ(t.state(true, kT), SH_DEGRADED);
    expectVerdict(t.verdict(true, true, kT), SH_DEGRADED, FCS_GNSS_IMU_WHY_NO_FIX);
    EXPECT_EQ(t.state(true, kT + Tracker::kStaleUs), SH_DEGRADED);
    t.noteAlign(report(2, sdr_rtcm::TrAlign::kHaveTilt), kT);    // aiding, its heading not known: the vertical only
    EXPECT_EQ(t.state(true, kT), SH_DEGRADED);
    t.noteAlign(report(2, sdr_rtcm::TrAlign::kHaveNone), kT);    // its own levelling alone
    EXPECT_EQ(t.state(true, kT), SH_DEGRADED);
    t.noteAlign(report(1), kT);   // watching only
    EXPECT_EQ(t.state(true, kT), SH_DEGRADED);
    t.noteAlign(report(0), kT);   // off
    EXPECT_EQ(t.state(true, kT), SH_DEGRADED);
}

TEST(SdrImuStatus, TheEpochsDecideOverTheReport)
{
    Tracker t;
    t.noteAlign(report(2), kT);
    t.noteAid(block(0, 0, sdr_aid::kWhyGap), kT);   // the IMU said aiding, then a gap dropped it
    EXPECT_EQ(t.state(true, kT), SH_BAD);
    t.noteAlign(report(1), kT + 100'000);
    t.noteAid(block(2, 1, sdr_aid::kWhyAids), kT + 100'000);
    EXPECT_EQ(t.state(true, kT + 100'000), SH_OK);
    // The epochs stop (the fix lost), the report goes on: no fix, not aiding
    t.noteAlign(report(2), kT + 3'000'000);
    EXPECT_EQ(t.state(true, kT + 3'000'000), SH_DEGRADED);
    t.noteAlign(report(1), kT + 3'000'000);
    EXPECT_EQ(t.state(true, kT + 3'000'000), SH_DEGRADED);
}

// ---- the reasons (FC_STATUS v4's gnss_imu_why), and the reds for an IMU that will not aid

TEST(SdrImuStatus, NoReasonWithOkOrNotApplicable)
{
    Tracker t;
    expectVerdict(t.verdict(false, true, kT), SH_NA, FCS_GNSS_IMU_WHY_NONE);
    t.noteAid(block(2, 1, sdr_aid::kWhyAids), kT);
    expectVerdict(t.verdict(true, false, kT), SH_OK, FCS_GNSS_IMU_WHY_NONE);
    expectVerdict(t.verdict(false, false, kT), SH_NA, FCS_GNSS_IMU_WHY_NONE);
    // Every block and report this side can be shown (imu 3: a later board's), each sent once a second for
    // none, the report's hold and the no-report hold: a reason whenever not OK or NA, one the apps know,
    // and every red reached
    bool red[FCS_GNSS_IMU_WHY_COUNT] = {};
    for (int src = 0; src < 3; src++)
        for (int check = 0; check < 3; check++)
            for (int why = 0; why < 16; why++)
                for (int imu = -1; imu < 4; imu++)
                    for (int64_t held : {int64_t{0}, Tracker::kWontAidUs, Tracker::kNeverGivenUs})
                    {
                        Tracker u;
                        for (int64_t dt = 0; dt <= held; dt += 1'000'000)
                        {
                            if (imu >= 0)
                                u.noteAlign(report((uint8_t)imu), kT + dt);
                            u.noteAid(block((uint8_t)src, (uint8_t)check, (uint8_t)why), kT + dt);
                        }
                        for (bool att : {false, true})
                        {
                            const Verdict v = u.verdict(true, att, kT + held);
                            EXPECT_LT(v.why, FCS_GNSS_IMU_WHY_COUNT);
                            if (v.state == SH_OK)
                                EXPECT_EQ(v.why, FCS_GNSS_IMU_WHY_NONE);
                            if (v.state == SH_BAD)
                            {
                                EXPECT_NE(v.why, FCS_GNSS_IMU_WHY_NONE) << src << " " << check << " " << why << " " << imu;
                                if (v.why < FCS_GNSS_IMU_WHY_COUNT)
                                    red[v.why] = true;
                            }
                            EXPECT_EQ(u.state(true, kT + held), v.state);   // the colour is the board's frames' alone
                        }
                    }
    for (uint8_t why : {FCS_GNSS_IMU_WHY_IMU_OFF, FCS_GNSS_IMU_WHY_WATCH_ONLY, FCS_GNSS_IMU_WHY_PAD_CHECK,
                        FCS_GNSS_IMU_WHY_DROPPED})
        EXPECT_TRUE(red[why]) << int(why);
}

TEST(SdrImuStatus, ANormalBootIsNeverRed)
{
    // The V10 and the board power up together. The board's report comes once its
    // UART is up, its IMU off until the IMU task's first read (rx_live.c: the
    // flight computer's reader retried for up to 5 s first); the first fix
    // ~40 s on; epochs from then, the vertical only on its own levelling; this
    // flight computer's attitude once its clock line is usable; agreement 1 s on.
    Tracker t;
    std::vector<uint8_t> whys;
    auto at = [&](int64_t t_us, bool att) {
        const Verdict v = t.verdict(true, att, t_us);
        EXPECT_NE(v.state, SH_BAD) << t_us;
        if (whys.empty() || whys.back() != v.why)
            whys.push_back(v.why);
        return v;
    };
    int64_t now = 0;
    for (; now < 1'000'000; now += 200'000)
        at(now, false);                                    // nothing yet
    for (int64_t s = 1; s <= 7; s++, now += 1'000'000)
    {
        t.noteAlign(report(0), now);                       // its IMU starting: 6 s, the worst start
        at(now, false);
    }
    for (; now < 45'000'000; now += 200'000)
    {
        if (now % 1'000'000 == 0)
            t.noteAlign(report(2), now);                   // aid asked, a saved whole mounting
        at(now, false);
    }
    for (; now < 50'000'000; now += 10'000)
    {
        if (now % 1'000'000 == 0)
            t.noteAlign(report(2), now);
        const bool att = now >= 45'500'000;                // the attitude from 0.5 s after the fix
        const bool agreed = now >= 46'500'000;             // and agreed 1 s on
        t.noteAid(block(2, now >= 47'000'000 ? 1 : 0, agreed ? sdr_aid::kWhyAids : sdr_aid::kWhyVertical), now);
        at(now, att);
    }
    EXPECT_EQ(t.state(true, now), SH_OK);
    EXPECT_EQ(whys, (std::vector<uint8_t>{FCS_GNSS_IMU_WHY_NO_WORD, FCS_GNSS_IMU_WHY_STARTING,
                                          FCS_GNSS_IMU_WHY_NO_FIX, FCS_GNSS_IMU_WHY_NO_ATT,
                                          FCS_GNSS_IMU_WHY_MATCHING, FCS_GNSS_IMU_WHY_NONE}));
}

TEST(SdrImuStatus, TheImuOffIsRedAfterItsStart)
{
    // rx auto with the IMU off, or U10 failed at boot: rx_imu_start never ran, so
    // the report says off (0) for good, and the epochs never given, never checked
    Tracker t;
    for (int64_t now = kT; now < kT + Tracker::kWontAidUs; now += 1'000'000)   // once a second
    {
        t.noteAlign(report(0), now);
        expectVerdict(t.verdict(true, true, now), SH_DEGRADED, FCS_GNSS_IMU_WHY_STARTING);
    }
    expectVerdict(t.verdict(true, true, kT + Tracker::kWontAidUs - 1), SH_DEGRADED, FCS_GNSS_IMU_WHY_STARTING);
    t.noteAlign(report(0), kT + Tracker::kWontAidUs);
    expectVerdict(t.verdict(true, true, kT + Tracker::kWontAidUs), SH_BAD, FCS_GNSS_IMU_WHY_IMU_OFF);
    // the fix comes: its epochs agree
    t.noteAid(block(0, 0, sdr_aid::kWhyAids), kT + Tracker::kWontAidUs);
    expectVerdict(t.verdict(true, true, kT + Tracker::kWontAidUs), SH_BAD, FCS_GNSS_IMU_WHY_IMU_OFF);
    // a lost report, then two, keeps it red (once a second: gaps of 2 s and 3 s)
    int64_t now = kT + Tracker::kWontAidUs + 2'000'000;
    t.noteAlign(report(0), now);
    expectVerdict(t.verdict(true, true, now), SH_BAD, FCS_GNSS_IMU_WHY_IMU_OFF);
    now += 3'000'000;
    t.noteAlign(report(0), now);
    expectVerdict(t.verdict(true, true, now), SH_BAD, FCS_GNSS_IMU_WHY_IMU_OFF);
    // a longer silence starts the wait over (the board restarted: its IMU's start again)
    now += Tracker::kRestartGapUs;
    t.noteAlign(report(0), now);
    expectVerdict(t.verdict(true, true, now), SH_DEGRADED, FCS_GNSS_IMU_WHY_STARTING);
    // and it running starts it over
    Tracker u;
    for (int64_t s = 0; s < 5; s++)
        u.noteAlign(report(0), kT + s * 1'000'000);
    u.noteAlign(report(2), kT + 5'000'000);
    for (int64_t s = 6; s < 16; s++)
        u.noteAlign(report(0), kT + s * 1'000'000);
    EXPECT_EQ(u.state(true, kT + 15'000'000), SH_DEGRADED);   // 9 s since it said 0 again
    u.noteAlign(report(0), kT + 16'000'000);
    EXPECT_EQ(u.state(true, kT + 16'000'000), SH_BAD);
}

TEST(SdrImuStatus, WatchedOnlyIsRedAfterTenSeconds)
{
    // `rx imu on` or `rx aid off` on the board, or its at-rest check failed: the report says 1
    Tracker t;
    for (int64_t now = kT; now < kT + Tracker::kWontAidUs; now += 1'000'000)
    {
        t.noteAlign(report(1), now);
        expectVerdict(t.verdict(true, true, now), SH_DEGRADED, FCS_GNSS_IMU_WHY_WATCH_ONLY);
    }
    t.noteAlign(report(1), kT + Tracker::kWontAidUs);
    expectVerdict(t.verdict(true, true, kT + Tracker::kWontAidUs), SH_BAD, FCS_GNSS_IMU_WHY_WATCH_ONLY);
    // with epochs: its at-rest check refusing says why, at once
    Tracker u;
    u.noteAlign(report(1), kT);
    u.noteAid(block(0, 2, sdr_aid::kWhyPadCheck), kT);
    expectVerdict(u.verdict(true, true, kT), SH_BAD, FCS_GNSS_IMU_WHY_PAD_CHECK);
    u.noteAid(block(0, 1, sdr_aid::kWhyLetGo), kT + 1'000'000);   // its check passing: watched by choice
    expectVerdict(u.verdict(true, true, kT + 1'000'000), SH_DEGRADED, FCS_GNSS_IMU_WHY_WATCH_ONLY);
}

TEST(SdrImuStatus, ABoardWithoutTheReportNeverGivenIsRedAfterAMinute)
{
    // 2026-11-21's board: no report, every epoch src 0 (1 in the boost), why 0, check 0
    Tracker t;
    int64_t now = kT;
    for (; now < kT + Tracker::kNeverGivenUs; now += 10'000)
    {
        t.noteAid(block(now < kT + 30'000'000 ? 0 : 1, 0, sdr_aid::kWhyAids), now);
        ASSERT_EQ(t.state(true, now), SH_DEGRADED);
    }
    t.noteAid(block(0, 0, sdr_aid::kWhyAids), now);
    expectVerdict(t.verdict(true, true, now), SH_BAD, FCS_GNSS_IMU_WHY_IMU_OFF);
    // One epoch checked (a running IMU) starts it over
    t.noteAid(block(0, 1, sdr_aid::kWhyAids), now + 10'000);
    t.noteAid(block(0, 0, sdr_aid::kWhyAids), now + 20'000);
    expectVerdict(t.verdict(true, true, now + 20'000), SH_DEGRADED, FCS_GNSS_IMU_WHY_SETTLING);
    // and so does a gap in the epochs
    Tracker u;
    u.noteAid(block(0, 0, sdr_aid::kWhyAids), kT);
    u.noteAid(block(0, 0, sdr_aid::kWhyAids), kT + Tracker::kStaleUs);
    EXPECT_EQ(u.state(true, kT + Tracker::kStaleUs + Tracker::kNeverGivenUs - 1), SH_DEGRADED);
    // A board with the report decides by it instead (aid asked: still getting ready)
    Tracker w;
    for (now = kT; now <= kT + Tracker::kNeverGivenUs; now += 10'000)
    {
        if (now % 1'000'000 == 0)
            w.noteAlign(report(2), now);
        w.noteAid(block(0, 0, sdr_aid::kWhyAids), now);
    }
    expectVerdict(w.verdict(true, true, now - 10'000), SH_DEGRADED, FCS_GNSS_IMU_WHY_SETTLING);
}

TEST(SdrImuStatus, WhyTheVerticalOnly)
{
    Tracker t;
    t.noteAid(block(2, 1, sdr_aid::kWhyVertical), kT);
    expectVerdict(t.verdict(true, false, kT), SH_DEGRADED, FCS_GNSS_IMU_WHY_NO_ATT);   // no report: by this side
    expectVerdict(t.verdict(true, true, kT), SH_DEGRADED, FCS_GNSS_IMU_WHY_NONE);
    t.noteAlign(report(2, sdr_rtcm::TrAlign::kHaveTilt, 1), kT);   // this boot's tilt alone: not whole
    expectVerdict(t.verdict(true, true, kT), SH_DEGRADED, FCS_GNSS_IMU_WHY_NO_MOUNT);
    t.noteAlign(report(2, sdr_rtcm::TrAlign::kHaveNone, 0), kT);   // none
    expectVerdict(t.verdict(true, false, kT), SH_DEGRADED, FCS_GNSS_IMU_WHY_NO_MOUNT);
    t.noteAlign(report(2, sdr_rtcm::TrAlign::kHaveWhole, 2, sdr_rtcm::TrAlign::kFrameBody), kT);   // whole, but the body's
    expectVerdict(t.verdict(true, true, kT), SH_DEGRADED, FCS_GNSS_IMU_WHY_NO_MOUNT);
    // Whole into this IMU, as the board counts it: saved (2), saved with this boot's tilt (3, 2026-12-04's),
    // this boot's whole rotation (1 and whole)
    for (const sdr_rtcm::TrAlign& al : {report(2, sdr_rtcm::TrAlign::kHaveWhole, 2),
                                        report(2, sdr_rtcm::TrAlign::kHaveTilt, 3),
                                        report(2, sdr_rtcm::TrAlign::kHaveWhole, 1)})
    {
        t.noteAlign(al, kT);
        expectVerdict(t.verdict(true, false, kT), SH_DEGRADED, FCS_GNSS_IMU_WHY_NO_ATT);    // held back, or none
        expectVerdict(t.verdict(true, true, kT), SH_DEGRADED, FCS_GNSS_IMU_WHY_MATCHING);  // its 1 s of agreement
    }
    t.noteAid(block(2, 1, sdr_aid::kWhyMountDisagrees), kT);
    expectVerdict(t.verdict(true, true, kT), SH_DEGRADED, FCS_GNSS_IMU_WHY_DISAGREE);
    t.noteAid(block(2, 1, 13), kT);   // a later board's reason
    expectVerdict(t.verdict(true, true, kT), SH_DEGRADED, FCS_GNSS_IMU_WHY_NONE);
}

TEST(SdrImuStatus, WhyNotAidingYetAndWhyRed)
{
    Tracker t;
    expectVerdict(t.verdict(true, true, kT), SH_DEGRADED, FCS_GNSS_IMU_WHY_NO_WORD);
    t.noteAid(block(0, 1, sdr_aid::kWhyAids), kT);
    expectVerdict(t.verdict(true, true, kT), SH_DEGRADED, FCS_GNSS_IMU_WHY_SETTLING);
    t.noteAid(block(0, 1, sdr_aid::kWhyNoMount), kT);   // an older board: watched until it has a mounting
    expectVerdict(t.verdict(true, true, kT), SH_DEGRADED, FCS_GNSS_IMU_WHY_NO_MOUNT);
    t.noteAid(block(0, 2, sdr_aid::kWhyAids), kT);
    expectVerdict(t.verdict(true, true, kT), SH_BAD, FCS_GNSS_IMU_WHY_PAD_CHECK);
    for (uint8_t why : {sdr_aid::kWhyStale, sdr_aid::kWhyGap, sdr_aid::kWhyAttitude, sdr_aid::kWhyNaN,
                        sdr_aid::kWhyRange})
    {
        t.noteAid(block(0, 1, why), kT);
        expectVerdict(t.verdict(true, true, kT), SH_BAD, FCS_GNSS_IMU_WHY_DROPPED);
    }
    t.noteAid(block(0, 1, sdr_aid::kWhyPadCheck), kT);
    expectVerdict(t.verdict(true, true, kT), SH_BAD, FCS_GNSS_IMU_WHY_PAD_CHECK);
}

// The report comes once a second, so one lost (a bad CRC, the drain held back) leaves a 2 s gap, and with
// the next one late the report is stale for a moment. That neither undoes a red nor makes one.
TEST(SdrImuStatus, LostReportsNeitherClearTheRedNorMakeOne)
{
    // The IMU off for good: red from 10 s. The 15 s report lost and the 16 s one 50 ms late; the 22 s and
    // 23 s ones lost. Red again the moment a report comes, never its start's amber again.
    {
        Tracker t;
        int64_t first_red = -1;
        for (int64_t s = 0; s <= 30'000'000; s += 10'000)
        {
            const bool lost = s == 15'000'000 || s == 16'000'000 || s == 22'000'000 || s == 23'000'000;
            const bool due = (s % 1'000'000 == 0 && !lost) || s == 16'050'000;
            if (due)
                t.noteAlign(report(0), kT + s);
            if (s % 200'000 != 0)
                continue;   // FC_STATUS, 5 a second
            const Verdict v = t.verdict(true, true, kT + s);
            if (v.state == SH_BAD && first_red < 0)
                first_red = s;
            if (first_red < 0)
                continue;
            ASSERT_NE(v.why, FCS_GNSS_IMU_WHY_STARTING) << s;   // the hold never started over
            if (v.state != SH_BAD)
                ASSERT_EQ(v.why, FCS_GNSS_IMU_WHY_NO_WORD) << s;   // only while the report is stale
            if (due)
                ASSERT_EQ(v.state, SH_BAD) << s;   // red the moment one comes
        }
        EXPECT_EQ(first_red, Tracker::kWontAidUs);
    }
    // A board with the report, its IMU running, never given for 90 s after its fix (the rocket carried,
    // never still): the rule for a board without the report is not its, however its reports come
    {
        Tracker t;
        for (int64_t s = 0; s <= 90'000'000; s += 10'000)
        {
            const bool lost = s == 64'000'000 || s == 65'000'000 || s == 70'000'000 || s == 71'000'000;
            if ((s % 1'000'000 == 0 && !lost) || s == 65'050'000)
                t.noteAlign(report(2), kT + s);
            t.noteAid(block(0, 0, sdr_aid::kWhyAids), kT + s);
            const Verdict v = t.verdict(true, true, kT + s);
            ASSERT_EQ(v.state, SH_DEGRADED) << s;
            ASSERT_EQ(v.why, FCS_GNSS_IMU_WHY_SETTLING) << s;
        }
    }
}

// A report value no board sends yet (its imu is two bits: 3, a later image's) is not "off or watched":
// amber with no reason of its own until the epochs say more, never red
TEST(SdrImuStatus, ALaterBoardsImuValueIsNeverRed)
{
    Tracker t;
    for (int64_t s = 0; s <= 15; s++)
    {
        t.noteAlign(report(3), kT + s * 1'000'000);
        expectVerdict(t.verdict(true, true, kT + s * 1'000'000), SH_DEGRADED, FCS_GNSS_IMU_WHY_NONE);
    }
    t.noteAid(block(2, 1, sdr_aid::kWhyAids), kT + 15'000'000);
    expectVerdict(t.verdict(true, true, kT + 15'000'000), SH_OK, FCS_GNSS_IMU_WHY_NONE);
    t.noteAid(block(0, 1, sdr_aid::kWhyAids), kT + 15'010'000);
    expectVerdict(t.verdict(true, true, kT + 15'010'000), SH_DEGRADED, FCS_GNSS_IMU_WHY_SETTLING);
}

// 2026-11-21's evening image (gnss d830612): aid asked with no whole mounting held the IMU's output back
// (why 8), its report saying watched (1) meanwhile. The epochs say why, past the report's 10 s.
TEST(SdrImuStatus, AnOlderBoardHeldForAMountingIsAmberWithItsReport)
{
    Tracker t;
    for (int64_t s = 0; s <= 15; s++)
    {
        const int64_t now = kT + s * 1'000'000;
        t.noteAlign(report(1, sdr_rtcm::TrAlign::kHaveTilt, 1), now);
        t.noteAid(block(0, 1, sdr_aid::kWhyNoMount), now);
        expectVerdict(t.verdict(true, true, now), SH_DEGRADED, FCS_GNSS_IMU_WHY_NO_MOUNT);
    }
}
