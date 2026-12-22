// The Tinker-Beetle's answer to a pack that is too high for it: a 3S on a board
// that takes 2S only. Until 2026-12-22 every reading over 9 V was thrown away as
// a failed one, so the wrong pack read as "no battery" and a fire test ran on it.
//
// The load-bearing rows:
//   - three high readings in a row refuse fire tests and are reported, one or
//     two are a glitch, held back as a failed read is;
//   - a flight fires whatever the pack reads (owner, 2026-12-22): neither the
//     wrong pack nor a current monitor gone wrong may cost a deployment;
//   - a missing reading (never fed in here) changes nothing, so the verdict
//     only ever rests on measurements.

#include <gtest/gtest.h>

#include "arm_consent_policy.h"
#include "pack_overvoltage_policy.h"

using ArmConsentPolicy::Reason;
using ArmConsentPolicy::decide;
using ArmConsentPolicy::withPackVeto;
using PackOvervoltage::isOver;
using PackOvervoltage::kClearV;
using PackOvervoltage::kFullScaleV;
using PackOvervoltage::kOverV;
using PackOvervoltage::kReadings;
using PackOvervoltage::onReading;
using PackOvervoltage::showBad;
using PackOvervoltage::State;

namespace {
// n readings of v; returns whether the last was reported.
bool feed(State& s, float v, int n)
{
    bool r = false;
    for (int i = 0; i < n; ++i) r = onReading(s, v);
    return r;
}

State refused()
{
    State s;
    feed(s, 12.3f, kReadings);
    return s;
}
}  // namespace

TEST(PackOvervoltage, EveryTwoCellPackIsReportedAndMayFireATest) {
    // Empty, full, and a full high-voltage pack (4.35 V a cell).
    for (float v : {5.2f, 6.6f, 7.4f, 8.4f, 8.7f, 9.0f})
    {
        SCOPED_TRACE(v);
        State s;
        for (int i = 0; i < 100; ++i) EXPECT_TRUE(onReading(s, v));
        EXPECT_FALSE(s.refuse);
        EXPECT_FALSE(showBad(s, v));
    }
}

TEST(PackOvervoltage, AThreeCellPackIsReportedAndRefused) {
    // Flat to full, and at the edge.
    for (float v : {9.01f, 9.6f, 11.1f, 12.6f, kFullScaleV})
    {
        SCOPED_TRACE(v);
        State s;
        EXPECT_FALSE(onReading(s, v));
        EXPECT_FALSE(s.refuse);
        EXPECT_FALSE(onReading(s, v));
        EXPECT_FALSE(s.refuse);
        // The third: the reading goes to the phone and the log from here on,
        // where it used to turn the battery into "unknown".
        for (int i = 0; i < 100; ++i)
        {
            EXPECT_TRUE(onReading(s, v));
            EXPECT_TRUE(s.refuse);
            EXPECT_TRUE(showBad(s, v));
        }
    }
}

TEST(PackOvervoltage, OneOrTwoHighReadingsAreAGlitch) {
    State s;
    for (int i = 0; i < 50; ++i)
    {
        EXPECT_TRUE(feed(s, 8.1f, 1));
        EXPECT_FALSE(feed(s, 14.0f, kReadings - 1)) << "held back, as a failed read is";
        EXPECT_FALSE(s.refuse);
    }
}

TEST(PackOvervoltage, ItClearsAfterThreeReadingsUnderTheLowerLine) {
    State s = refused();
    feed(s, 8.3f, kReadings - 1);
    EXPECT_TRUE(s.refuse);
    EXPECT_TRUE(showBad(s, 8.3f)) << "red for as long as fire tests are refused";
    feed(s, 8.3f, 1);
    EXPECT_FALSE(s.refuse);
    EXPECT_FALSE(showBad(s, 8.3f));
}

TEST(PackOvervoltage, APackSaggingAcrossTheLineStaysRefused) {
    // A flat 3S at 9.1 V that sags to 8.9 V whenever the radio transmits.
    static_assert(kClearV < 8.9f && kOverV < 9.1f);
    State s;
    feed(s, 9.1f, kReadings);
    ASSERT_TRUE(s.refuse);
    for (int i = 0; i < 200; ++i)
    {
        feed(s, 8.9f, 7);
        EXPECT_TRUE(s.refuse);
        EXPECT_TRUE(showBad(s, 8.9f));
        feed(s, 9.1f, 4);
        EXPECT_TRUE(s.refuse);
    }
}

TEST(PackOvervoltage, ARefusedPackStillFiresInAFlight) {
    // Launched on a 3S: the drogue and the main keep their consent, with the
    // verdict up from the pad and every reading in the flight still high.
    State s = refused();
    for (int i = 0; i < 6000; ++i)
    {
        onReading(s, 12.3f);
        ASSERT_TRUE(s.refuse) << i;
        ASSERT_EQ(withPackVeto(decide(false, true, false), s.refuse), Reason::Flight) << i;
    }
}

TEST(PackOvervoltage, ABadMonitorInFlightCostsNoDeployment) {
    // A 2S pack, and the monitor reads high for a minute at 100 Hz in the boost.
    State s;
    feed(s, 8.2f, 10);
    for (int i = 0; i < 6000; ++i)
    {
        onReading(s, 25.0f);
        ASSERT_EQ(withPackVeto(decide(false, true, false), s.refuse), Reason::Flight) << i;
    }
    // It is shown and logged as read: the record says what was measured.
    EXPECT_TRUE(onReading(s, 25.0f));
    EXPECT_TRUE(showBad(s, 25.0f));
    // On the ground, good readings give fire tests back.
    feed(s, 8.0f, kReadings);
    EXPECT_FALSE(s.refuse);
}

TEST(PackOvervoltage, AFireTestIsRefusedOnTheBench) {
    const State s = refused();
    EXPECT_EQ(withPackVeto(decide(true, false, false), s.refuse), Reason::None);
    // Its window still open at launch does not matter: the flight comes first.
    EXPECT_EQ(withPackVeto(decide(true, true, false), s.refuse), Reason::Flight);
    // A simulated flight is no flight: a fire test in one stays refused.
    EXPECT_EQ(withPackVeto(decide(true, true, true), s.refuse), Reason::None);
}

TEST(PackOvervoltage, TheLinesLeaveRoomForEveryTwoCellPack) {
    EXPECT_FALSE(isOver(kOverV));
    EXPECT_GT(kOverV, 8.7f);    // a full high-voltage 2S
    EXPECT_GT(kClearV, 8.7f);   // which must also clear a refusal
    EXPECT_LT(kClearV, kOverV);
    // Under U19's lowest cutoff, 10.14 V: the refusal is up while the board
    // still runs from the pack.
    EXPECT_LT(kOverV, 10.14f);
    // The INA230's bus register: 15 bits of 1.25 mV. A bus stuck high reads
    // 0xFFFF, which is outside it.
    EXPECT_NEAR(kFullScaleV, 32767 * 0.00125f, 0.002f);
    EXPECT_GT(0xFFFF * 0.00125f, kFullScaleV);
}
