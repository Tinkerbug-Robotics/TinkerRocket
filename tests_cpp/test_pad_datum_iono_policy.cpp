// The raw-GNSS filter's height above the pad is measured from a height datum
// of its own once its ionosphere has changed on the pad
// (flight_computer/main/pad_datum_iono_policy.h); the pad datum, and every
// height taken from the receiver's own fix, stay as they were.
//
// Where the raw filter navigates, the pad datum is the filter's own position,
// averaged for 2 minutes and then frozen until launch. A change of the
// filter's ionosphere (its source: none, the broadcast parameters, the pad
// survey's corrections; or its model chosen anew) moves its height, and the
// datum did not follow: the filter's height above the pad was off by the
// change, or by the share of the average before it when the change fell
// inside the datum's 2 minutes.
//
// These tests run the rule and the real height datum (NavHeight) in a model
// of main.cpp's pass: each fix (10 Hz) on the pad, the rule, then the pad
// datum's take (its average, frozen 2 minutes after its first fix: a model of
// main.cpp's) and the height datum's.

#include <gtest/gtest.h>

#include <cmath>
#include <functional>

#include "RocketComputerTypes.h"   // PAD_IONO_*
#include "pad_datum_iono_policy.h"

using PadDatumIono::Iono;
using PadDatumIono::kHoldMs;
using PadDatumIono::kSettleMs;
using PadDatumIono::Restart;

namespace {

// RawGnssShadow::IonoSource, as the pad status and the app's PAD_IONO_* carry it
constexpr uint8_t kNone = PAD_IONO_NONE, kBroadcast = PAD_IONO_BROADCAST, kPad = PAD_IONO_PAD;
static_assert(kNone == 0 && kBroadcast == 1 && kPad == 2, "RawGnssShadow::IonoSource's values");

Iono io(uint8_t source, uint16_t changes = 1)
{
    Iono i;
    i.source = source;
    i.changes = changes;
    return i;
}

// main.cpp's pass, each fix on the pad.
struct Fc
{
    PadDatumIono::State     rule;
    PadDatumIono::NavHeight nav;
    bool     fixed = true;          // false: the height datum never starts (before)
    bool     second_start = true;   // false: the Settled start ignored
    bool     ref_from_nav = true;   // the pad datum is the filter's own
    bool     on_pad = true;
    // the pad datum, its height (a model of main.cpp's)
    double   ref_sum = 0.0, ref_alt = 0.0;
    uint32_t ref_n = 0, ref_first = 0;
    bool     ref_frozen = false;
    int      changed = 0, settled = 0;
    uint32_t t_ms = 0;

    void fix(double h, const Iono& iono)
    {
        t_ms += 100;
        if (on_pad)
        {
            Restart r = PadDatumIono::step(rule, iono, t_ms);
            if (r == Restart::Settled && !second_start) r = Restart::None;
            if (fixed && r != Restart::None && ref_from_nav)
            {
                PadDatumIono::restart(nav);
                (r == Restart::Changed ? changed : settled)++;
            }
        }
        if (on_pad && !ref_frozen)
        {
            if (ref_n == 0) ref_first = t_ms;
            ref_sum += h;
            ref_n++;
            ref_alt = ref_sum / ref_n;
            if (t_ms - ref_first >= 120000) ref_frozen = true;
        }
        if (fixed && on_pad && ref_from_nav) PadDatumIono::take(nav, h, t_ms);
    }
    void fixes(double secs, const std::function<double(uint32_t)>& h, const Iono& iono)
    {
        const int k = static_cast<int>(std::lround(secs * 10.0));
        for (int i = 0; i < k; ++i) fix(h(t_ms + 100), iono);
    }
    void fixes(double secs, double h, const Iono& iono)
    {
        fixes(secs, [h](uint32_t) { return h; }, iono);
    }
    // the filter's height above the pad (imu_pos's up)
    double up(double h) const { return h - PadDatumIono::upDatum(nav, ref_alt); }
};

// The rule

TEST(PadDatumIono, theFirstIonosphereIsAdoptedAndASteadyOneNeverRestarts)
{
    PadDatumIono::State s;
    EXPECT_EQ(PadDatumIono::step(s, io(kNone), 1000), Restart::None);
    EXPECT_TRUE(s.adopted);
    for (uint32_t t = 1100; t < 600000; t += 100) ASSERT_EQ(PadDatumIono::step(s, io(kNone), t), Restart::None);
}

TEST(PadDatumIono, theBootsFirstChoiceIsNotAChange)
{
    // the pad status from before the filter's first epoch: none, no choice
    PadDatumIono::State s;
    for (uint32_t t = 100; t < 20000; t += 100) ASSERT_EQ(PadDatumIono::step(s, io(kNone, 0), t), Restart::None);
    EXPECT_FALSE(s.adopted);
    for (uint32_t t = 20000; t < 200000; t += 100)
        ASSERT_EQ(PadDatumIono::step(s, io(kNone, 1), t), Restart::None) << "the first choice, adopted";
    EXPECT_TRUE(s.adopted);
}

TEST(PadDatumIono, aCountWrappingToZeroIsAChange)
{
    // mod 256: once adopted, a count of 0 is the 256th choice
    PadDatumIono::State s;
    PadDatumIono::step(s, io(kBroadcast, 255), 0);
    PadDatumIono::step(s, io(kBroadcast, 0), 1000);
    EXPECT_EQ(PadDatumIono::step(s, io(kBroadcast, 0), 1000 + kHoldMs), Restart::Changed);
}

TEST(PadDatumIono, aChangeThatHoldsRestartsAndAgainOnceSettled)
{
    PadDatumIono::State s;
    PadDatumIono::step(s, io(kNone), 0);
    EXPECT_EQ(PadDatumIono::step(s, io(kPad), 1000), Restart::None) << "its hold starts";
    EXPECT_EQ(PadDatumIono::step(s, io(kPad), 1000 + kHoldMs - 1), Restart::None);
    EXPECT_EQ(PadDatumIono::step(s, io(kPad), 1000 + kHoldMs), Restart::Changed);
    EXPECT_EQ(PadDatumIono::step(s, io(kPad), 1000 + kHoldMs + 100), Restart::None);
    EXPECT_EQ(PadDatumIono::step(s, io(kPad), 1000 + kSettleMs - 1), Restart::None);
    EXPECT_EQ(PadDatumIono::step(s, io(kPad), 1000 + kSettleMs), Restart::Settled) << "from the change, not the hold";
    for (uint32_t t = 1000 + kSettleMs + 100; t < 600000; t += 100)
        ASSERT_EQ(PadDatumIono::step(s, io(kPad), t), Restart::None) << "once";
}

TEST(PadDatumIono, aNewModelUnderTheSameSourceRestarts)
{
    // the receiver's own set replacing the app's: broadcast throughout
    PadDatumIono::State s;
    PadDatumIono::step(s, io(kBroadcast, 1), 0);
    PadDatumIono::step(s, io(kBroadcast, 2), 1000);
    EXPECT_EQ(PadDatumIono::step(s, io(kBroadcast, 2), 1000 + kHoldMs), Restart::Changed);
}

TEST(PadDatumIono, aChangeThatDoesNotHoldIsDropped)
{
    PadDatumIono::State s;
    PadDatumIono::step(s, io(kNone), 0);
    for (uint32_t t = 1000; t < 200000; t += 2000)
    {
        // the survey's pad check flipping every 2 s
        ASSERT_EQ(PadDatumIono::step(s, io(kPad), t), Restart::None);
        ASSERT_EQ(PadDatumIono::step(s, io(kNone), t + 1000), Restart::None);
    }
    EXPECT_EQ(s.iono.source, kNone);
}

TEST(PadDatumIono, aThirdIonosphereStartsItsOwnHold)
{
    PadDatumIono::State s;
    PadDatumIono::step(s, io(kNone), 0);
    PadDatumIono::step(s, io(kPad), 1000);
    EXPECT_EQ(PadDatumIono::step(s, io(kBroadcast, 2), 4000), Restart::None) << "not the pad's hold";
    EXPECT_EQ(PadDatumIono::step(s, io(kBroadcast, 2), 4000 + kHoldMs - 1), Restart::None);
    EXPECT_EQ(PadDatumIono::step(s, io(kBroadcast, 2), 4000 + kHoldMs), Restart::Changed);
    EXPECT_EQ(s.iono.source, kBroadcast);
}

TEST(PadDatumIono, aChangeWhileSettlingStartsItsOwnSettle)
{
    PadDatumIono::State s;
    PadDatumIono::step(s, io(kNone, 1), 0);
    PadDatumIono::step(s, io(kPad, 1), 1000);
    ASSERT_EQ(PadDatumIono::step(s, io(kPad, 1), 1000 + kHoldMs), Restart::Changed);
    PadDatumIono::step(s, io(kBroadcast, 2), 30000);
    ASSERT_EQ(PadDatumIono::step(s, io(kBroadcast, 2), 30000 + kHoldMs), Restart::Changed);
    EXPECT_EQ(PadDatumIono::step(s, io(kBroadcast, 2), 1000 + kSettleMs), Restart::None) << "the first change's settle is gone";
    EXPECT_EQ(PadDatumIono::step(s, io(kBroadcast, 2), 30000 + kSettleMs), Restart::Settled);
}

TEST(PadDatumIono, theHoldAndTheSettleSpanTheMillisecondWrap)
{
    PadDatumIono::State s;
    PadDatumIono::step(s, io(kNone), 0xFFFFF000u);
    PadDatumIono::step(s, io(kPad), 0xFFFFF800u);
    EXPECT_EQ(PadDatumIono::step(s, io(kPad), 0xFFFFF800u + 2000u), Restart::None);
    EXPECT_EQ(PadDatumIono::step(s, io(kPad), 0xFFFFF800u + kHoldMs), Restart::Changed);
    EXPECT_EQ(PadDatumIono::step(s, io(kPad), 0xFFFFF800u + kSettleMs), Restart::Settled);
}

TEST(PadDatumIono, aSimsResetAdoptsTheNextIonosphere)
{
    PadDatumIono::State s;
    PadDatumIono::step(s, io(kNone), 0);
    PadDatumIono::step(s, io(kPad), 1000);
    PadDatumIono::step(s, io(kPad), 1000 + kHoldMs);   // settling
    PadDatumIono::reset(s);
    EXPECT_EQ(PadDatumIono::step(s, io(kPad), 7000), Restart::None);
    EXPECT_EQ(s.iono.source, kPad);
    for (uint32_t t = 7100; t < 200000; t += 100)
        ASSERT_EQ(PadDatumIono::step(s, io(kPad), t), Restart::None) << "no settle left from before the reset";
}

// The height datum

TEST(PadDatumIono, theHeightDatumIsOffUntilStartedThenAveragesForItsWindow)
{
    PadDatumIono::NavHeight h;
    PadDatumIono::take(h, 300.0, 100);
    EXPECT_FALSE(h.active);
    EXPECT_EQ(h.n, 0u) << "nothing averaged while off";
    EXPECT_EQ(PadDatumIono::upDatum(h, 312.0), 312.0) << "the pad datum's height";
    PadDatumIono::restart(h);
    EXPECT_EQ(PadDatumIono::upDatum(h, 312.0), 312.0) << "no fix of its own yet";
    PadDatumIono::take(h, 309.0, 1000);
    PadDatumIono::take(h, 310.0, 1100);
    EXPECT_DOUBLE_EQ(PadDatumIono::upDatum(h, 312.0), 309.5);
    PadDatumIono::take(h, 309.5, 1000 + PadDatumIono::kWindowMs);
    EXPECT_TRUE(h.frozen);
    PadDatumIono::take(h, 400.0, 1000 + PadDatumIono::kWindowMs + 100);
    EXPECT_DOUBLE_EQ(PadDatumIono::upDatum(h, 312.0), 309.5) << "frozen";
    PadDatumIono::restart(h);
    EXPECT_FALSE(h.frozen);
    EXPECT_DOUBLE_EQ(PadDatumIono::upDatum(h, 312.0), 309.5) << "the last average until the next take";
    PadDatumIono::take(h, 308.0, 200000);
    EXPECT_DOUBLE_EQ(PadDatumIono::upDatum(h, 312.0), 308.0) << "afresh";
    PadDatumIono::clear(h);
    EXPECT_EQ(PadDatumIono::upDatum(h, 312.0), 312.0);
}

// The cases #1790's review named. The filter sits at 312.0 m uncorrected;
// the survey's corrections put it 2.5 m lower, and the broadcast set 2.2 m.

TEST(PadDatumIono, theSurveyStartingInsideTheDatumsTwoMinutes)
{
    double pad_datum[2];
    for (bool fixed : {false, true})
    {
        Fc fc;
        fc.fixed = fixed;
        fc.fixes(90.0, 312.0, io(kNone));    // aided; the survey settling
        fc.fixes(510.0, 309.5, io(kPad));    // correcting, to launch at 10 min
        pad_datum[fixed] = fc.ref_alt;
        if (fixed)
        {
            EXPECT_EQ(fc.changed, 1);
            EXPECT_EQ(fc.settled, 1);
            EXPECT_NEAR(fc.up(309.5), 0.0, 1e-9) << "from the corrected filter's height";
        }
        else
        {
            EXPECT_NEAR(fc.up(309.5), -2.5 * 90.0 / 120.0, 0.01) << "before: the share before the change";
        }
    }
    EXPECT_EQ(pad_datum[0], pad_datum[1]) << "the pad datum itself, the backstop's, is untouched";
}

TEST(PadDatumIono, aBroadcastSetArrivingAfterTheDatumFroze)
{
    for (bool fixed : {false, true})
    {
        Fc fc;
        fc.fixed = fixed;
        fc.fixes(600.0, 312.0, io(kNone, 1));   // frozen at 2 min, uncorrected
        fc.fixes(300.0, 309.8, io(kBroadcast, 2));
        EXPECT_NEAR(fc.ref_alt, 312.0, 1e-9) << "the pad datum stays frozen";
        if (fixed)
            EXPECT_NEAR(fc.up(309.8), 0.0, 1e-9);
        else
            EXPECT_NEAR(fc.up(309.8), -2.2, 1e-9) << "before: the whole step";
    }
}

TEST(PadDatumIono, theSecondStartTakesTheFilterOnceItHasFollowed)
{
    // the barometer fused on the pad: the filter reaching the new model with
    // a 30 s time constant (an assumption read from the code, not measured)
    const double tau_s = 30.0, step_m = -2.5;
    for (bool second : {false, true})
    {
        Fc fc;
        fc.second_start = second;
        fc.fixes(600.0, 312.0, io(kNone));
        const uint32_t t_change = fc.t_ms;
        const auto h = [&](uint32_t t) {
            return 312.0 + step_m * (1.0 - std::exp(-(double)(t - t_change) * 1.0e-3 / tau_s));
        };
        fc.fixes(300.0, h, io(kPad));
        const double off = fc.up(312.0 + step_m);
        if (second)
            EXPECT_LT(std::fabs(off), 0.05 * std::fabs(step_m)) << "within 5% of the step: " << off;
        else
            EXPECT_GT(std::fabs(off), 0.15 * std::fabs(step_m)) << "the hold's start alone: a fifth left, " << off;
    }
}

TEST(PadDatumIono, aChangeJustBeforeTheSwitchStillSettles)
{
    // the rule watches from the first status; it acts once the pad datum is
    // the filter's own
    Fc fc;
    fc.ref_from_nav = false;
    fc.fixes(20.0, 312.0, io(kNone));
    fc.fixes(10.0, 309.5, io(kPad));        // its Changed comes before the switch: not acted on
    EXPECT_EQ(fc.changed, 0);
    // the switch: the pad datum starts over, the height datum off
    fc.ref_from_nav = true;
    fc.ref_sum = 0.0;
    fc.ref_n = 0;
    PadDatumIono::clear(fc.nav);
    fc.fixes(60.0, 309.5, io(kPad));
    EXPECT_EQ(fc.settled, 1) << "60 s after the change";
    EXPECT_TRUE(fc.nav.active);
}

TEST(PadDatumIono, theHeightDatumStopsAtLaunch)
{
    Fc fc;
    fc.fixes(600.0, 312.0, io(kNone, 1));
    fc.fixes(10.0, 309.8, io(kBroadcast, 2));   // started 5 s in
    const double at_launch = fc.nav.alt_m;
    fc.on_pad = false;                           // INFLIGHT
    fc.fixes(60.0, 900.0, io(kBroadcast, 3));    // nothing chosen in flight, but even so
    EXPECT_EQ(fc.nav.alt_m, at_launch);
    EXPECT_EQ(fc.changed, 1);
    EXPECT_NEAR(fc.up(1209.8), 900.0, 1e-9);
}

TEST(PadDatumIono, aFlippingIonosphereLeavesItAlone)
{
    Fc fc;
    fc.fixes(30.0, 312.0, io(kNone));
    for (int i = 0; i < 40; ++i)
    {
        fc.fixes(2.0, 309.5, io(kPad));
        fc.fixes(2.0, 312.0, io(kNone));
    }
    EXPECT_EQ(fc.changed + fc.settled, 0);
    EXPECT_FALSE(fc.nav.active);
}

}  // namespace
