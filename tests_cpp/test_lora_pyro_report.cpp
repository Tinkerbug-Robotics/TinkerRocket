// Which charges fired, over the radio (#2157): the rocket's byte, and how long
// the base station keeps the last one. LoraPyroReport.h.

#include <gtest/gtest.h>

#include "LoraPyroReport.h"

using namespace lora_pyro;

namespace {

constexpr uint8_t kAllBits = PSF_CH1_CONT | PSF_CH1_FIRED | PSF_CH2_CONT | PSF_CH2_FIRED
                           | PSF_CH3_CONT | PSF_CH3_FIRED | PSF_CH4_CONT | PSF_CH4_FIRED;

// A SLOW frame of a v8 rocket, as the base station takes one.
void slow(Kept& k, uint8_t state, uint8_t pyro)
{
    k.onFrame(state, false);
    k.onReport(pyro, state);
}

void fast(Kept& k, uint8_t state) { k.onFrame(state, false); }

}  // namespace

// ---- the rocket's byte ----

TEST(LoraPyroPack, EachChannelHasItsOwnBitAndContinuityHasNone) {
    EXPECT_EQ(pack(PSF_CH1_FIRED, true, false), LORA_PYRO_FC_CURRENT | 0x01);
    EXPECT_EQ(pack(PSF_CH2_FIRED, true, false), LORA_PYRO_FC_CURRENT | 0x02);
    EXPECT_EQ(pack(PSF_CH3_FIRED, true, false), LORA_PYRO_FC_CURRENT | 0x04);
    EXPECT_EQ(pack(PSF_CH4_FIRED, true, false), LORA_PYRO_FC_CURRENT | 0x08);
    EXPECT_EQ(pack(PSF_CH1_CONT | PSF_CH2_CONT | PSF_CH3_CONT | PSF_CH4_CONT, true, false),
              LORA_PYRO_FC_CURRENT);
    EXPECT_EQ(pack(kAllBits, true, false), LORA_PYRO_FC_CURRENT | LORA_PYRO_FIRED_MASK);
}

TEST(LoraPyroPack, NothingFiredIsAReportOfItsOwn) {
    EXPECT_EQ(pack(0, true, false), LORA_PYRO_FC_CURRENT);
}

TEST(LoraPyroPack, ASilentFlightComputerNeverSaysFired) {
    // Whatever its last word was: a reader that looks only at the fired bits
    // then reads "not known to have fired", which is the careful side.
    for (int p = 0; p < 256; ++p) EXPECT_EQ(pack((uint8_t)p, false, false), 0u) << p;
}

TEST(LoraPyroPack, TheFaultTripIsTheOutComputersOwnWord) {
    EXPECT_EQ(pack(0, true, true), LORA_PYRO_FC_CURRENT | LORA_PYRO_FAULT_TRIP);
    EXPECT_EQ(pack(kAllBits, false, true), LORA_PYRO_FAULT_TRIP);
}

TEST(LoraPyroPack, TheSpareBitsStayZero) {
    for (int p = 0; p < 256; ++p)
        for (bool cur : {false, true})
            for (bool trip : {false, true}) EXPECT_EQ(pack((uint8_t)p, cur, trip) & 0xC0, 0u);
}

// ---- the base station ----

TEST(LoraPyroKept, NothingIsReportedUntilASlowFrameSaysIt) {
    Kept k;
    EXPECT_FALSE(k.reported());
    fast(k, READY);
    fast(k, INFLIGHT);
    fast(k, LANDED);
    EXPECT_FALSE(k.reported());
}

TEST(LoraPyroKept, ZeroIsAReport) {
    // Flight computer silent, no trip: the byte is 0 and still a report.
    Kept k;
    slow(k, LANDED, 0);
    EXPECT_TRUE(k.reported());
    EXPECT_EQ(k.appValue(), kAppLanded);
}

TEST(LoraPyroKept, LandedIsWhatTheReportsOwnFrameSaid) {
    Kept k;
    slow(k, INFLIGHT, 0x11);
    EXPECT_EQ(k.appValue(), 0x11u);
    // The state says LANDED now, by a FAST frame: the report is still the one
    // from the flight, so a channel without its bit is not "not fired" yet.
    fast(k, LANDED);
    EXPECT_TRUE(k.reported());
    EXPECT_EQ(k.appValue(), 0x11u);
    slow(k, LANDED, 0x11);
    EXPECT_EQ(k.appValue(), 0x11u | kAppLanded);
}

TEST(LoraPyroKept, TheAppBitIsOutsideTheRocketsByte) {
    // The rocket's spare bits can get a meaning without a new phone key.
    EXPECT_EQ(kAppLanded & 0xFF, 0);
    Kept k;
    slow(k, LANDED, 0xFF);
    EXPECT_EQ(k.appValue(), 0x1FFu);
}

TEST(LoraPyroKept, ALinkThatGoesQuietKeepsTheReport) {
    Kept k;
    slow(k, INFLIGHT, 0x11);
    // Nothing is called while no frame arrives. Then the link is back:
    fast(k, INFLIGHT);
    EXPECT_TRUE(k.reported());
    EXPECT_EQ(k.appValue(), 0x11u);
}

TEST(LoraPyroKept, TheNewestReportWinsAlsoOneThatTakesFiredBack) {
    Kept k;
    slow(k, READY, 0x11);   // a ground test
    slow(k, READY, 0x10);   // the rocket cleared its marks: a simulation was stopped
    EXPECT_TRUE(k.reported());
    EXPECT_EQ(k.appValue(), 0x10u);
    slow(k, LANDED, 0x13);
    slow(k, LANDED, 0x00);  // the flight computer went silent after landing
    EXPECT_EQ(k.appValue(), kAppLanded);
}

TEST(LoraPyroKept, ALaunchEndsIt) {
    // A charge fired in a ground test may have been replaced since.
    Kept k;
    slow(k, PRELAUNCH, 0x11);
    fast(k, INFLIGHT);
    EXPECT_FALSE(k.reported());
    slow(k, INFLIGHT, 0x10);
    EXPECT_EQ(k.appValue(), 0x10u);
}

TEST(LoraPyroKept, TheGroundStatesAreOnePhase) {
    Kept k;
    slow(k, INITIALIZATION, 0x11);
    for (uint8_t st : {READY, PRELAUNCH, MAG_CALIBRATION, READY, INITIALIZATION})
    {
        fast(k, st);
        EXPECT_TRUE(k.reported()) << (int)st;
    }
}

TEST(LoraPyroKept, ARestartEndsIt) {
    // Seen as the state going back to the ground ones...
    for (uint8_t before : {INFLIGHT, LANDED})
    {
        Kept k;
        slow(k, before, 0x11);
        fast(k, INITIALIZATION);
        EXPECT_FALSE(k.reported()) << (int)before;
    }
    // ...as a flight that follows a landing, with everything between unheard...
    Kept k;
    slow(k, LANDED, 0x11);
    fast(k, INFLIGHT);
    EXPECT_FALSE(k.reported());
    // ...or, in the same state, as the frame counter starting over.
    Kept r;
    slow(r, READY, 0x11);
    r.onFrame(READY, true);
    EXPECT_FALSE(r.reported());
}

TEST(LoraPyroKept, TheFrameThatEndsItMayBringTheNextOne) {
    Kept k;
    slow(k, PRELAUNCH, 0x11);
    slow(k, INFLIGHT, 0x10);
    EXPECT_TRUE(k.reported());
    EXPECT_EQ(k.appValue(), 0x10u);
}

TEST(LoraPyroKept, AnOlderRocketsSlowFrameIsNoReport) {
    // The same rocket number, now with older firmware or on another board.
    Kept k;
    slow(k, READY, 0x11);
    k.onFrame(READY, false);
    k.onNoReport();
    EXPECT_FALSE(k.reported());
}
