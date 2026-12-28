// #1716: the FC reads pad continuity once a second in READY and PRELAUNCH, and
// a change stands only after two reads in a row agree on it. #2157: it carries
// on after a channel has fired and after landing.

#include <gtest/gtest.h>

#include "pad_cont_policy.h"

using PadCont::active;
using PadCont::atRest;
using PadCont::due;
using PadCont::feed;
using PadCont::kAgree;
using PadCont::kPeriodMs;
using PyroSequence::ChState;

namespace {
const RocketState kAll[] = {INITIALIZATION, READY, PRELAUNCH, INFLIGHT, LANDED, MAG_CALIBRATION};

// The reported value (pyro_ch[i].cont_known / cont) and the reader's channel.
struct Reported
{
    bool known = false;
    bool cont  = false;
    PadCont::Channel ch;

    bool read(bool closed) { return feed(ch, closed, known, cont); }
};
}  // namespace

TEST(PadCont, TheOwnersRate)
{
    EXPECT_EQ(kPeriodMs, 1000u);
    EXPECT_EQ(kAgree, 2);
}

TEST(PadCont, ReadsOnThePadAndAfterLandingAndNowhereElse)
{
    for (RocketState s : kAll)
        EXPECT_EQ(active(s, false, false, true), s == READY || s == PRELAUNCH || s == LANDED)
            << "state " << (int)s;
}

TEST(PadCont, NeverOnABoardThatNeedsTheArmToRead)
{
    // V5: a read would raise the arm once a second
    for (RocketState s : kAll) EXPECT_FALSE(active(s, true, false, true));
}

TEST(PadCont, NeverWithTheArmUpOrAChannelNotAtRest)
{
    for (RocketState s : kAll)
    {
        EXPECT_FALSE(active(s, false, true, true)) << "state " << (int)s;
        EXPECT_FALSE(active(s, false, false, false)) << "state " << (int)s;
    }
}

TEST(PadCont, AFiredChannelIsAtRestAndOneOnItsWayToAPulseIsNot)
{
    // Done: a ground test or a simulated flight leaves a channel there, and it
    // used to stop the reads of all four
    EXPECT_TRUE(atRest(ChState::Idle));
    EXPECT_TRUE(atRest(ChState::Done));
    EXPECT_FALSE(atRest(ChState::Queued));
    EXPECT_FALSE(atRest(ChState::ArmSettle));
    EXPECT_FALSE(atRest(ChState::Firing));
}

TEST(PadCont, AChannelThatHoldsTheBusIsNeverAtRest)
{
    for (ChState s : {ChState::Idle, ChState::ArmSettle, ChState::Firing, ChState::Done, ChState::Queued})
        EXPECT_FALSE(atRest(s) && PyroSequence::holdsBus(s)) << "channel state " << (int)s;
}

TEST(PadCont, TheFirstPassReadsAtOnceThenOnceASecond)
{
    EXPECT_TRUE(due(false, 0, 0));
    EXPECT_TRUE(due(false, 12345, 99999));
    EXPECT_FALSE(due(true, 1999, 1000));
    EXPECT_TRUE(due(true, 2000, 1000));
    // across the millis wrap
    EXPECT_FALSE(due(true, 100, 0xFFFFFF00u));
    EXPECT_TRUE(due(true, 0x2E8, 0xFFFFFF00u));
}

TEST(PadCont, AChannelIsKnownAfterTwoAgreeingReads)
{
    Reported r;
    EXPECT_FALSE(r.read(true));
    EXPECT_FALSE(r.known) << "one read is not enough";
    EXPECT_TRUE(r.read(true));
    EXPECT_TRUE(r.known);
    EXPECT_TRUE(r.cont);
}

TEST(PadCont, ALeadPulledOutShowsOpenWithinTwoReads)
{
    // the issue's first case: continuity at the PRELAUNCH edge, then a lead
    // comes out on the rail
    Reported r;
    r.known = true;
    r.cont  = true;
    EXPECT_FALSE(r.read(false));
    EXPECT_TRUE(r.cont);
    EXPECT_TRUE(r.read(false));
    EXPECT_FALSE(r.cont);
    EXPECT_TRUE(r.known);
}

TEST(PadCont, AnEmatchConnectedLaterShowsWithNoTap)
{
    // the issue's second case: open at the edge, the e-match goes in after
    Reported r;
    r.known = true;
    r.cont  = false;
    for (int i = 0; i < 5; ++i) EXPECT_FALSE(r.read(false));
    EXPECT_FALSE(r.read(true));
    EXPECT_TRUE(r.read(true));
    EXPECT_TRUE(r.cont);
}

TEST(PadCont, OneSpikeNeverFlipsAChannel)
{
    Reported r;
    r.known = true;
    r.cont  = true;
    for (int i = 0; i < 50; ++i)
    {
        EXPECT_FALSE(r.read(i % 10 == 3 ? false : true)) << "read " << i;
        EXPECT_TRUE(r.cont);
    }
}

TEST(PadCont, AlternatingReadsNeverFlipIt)
{
    // a chattering contact holds the last reading that two reads agreed on
    Reported r;
    r.known = true;
    r.cont  = true;
    for (int i = 0; i < 20; ++i) EXPECT_FALSE(r.read(i % 2 == 0 ? false : true));
    EXPECT_TRUE(r.cont);
}

TEST(PadCont, AOneShotReadLandsAndTheReaderCarriesOn)
{
    // the PRELAUNCH read or the app's Test Continuity sets the reported value
    // at once; a reader read that agrees with it leaves it alone
    Reported r;
    EXPECT_FALSE(r.read(true));           // one reader read, pending
    r.known = true;                       // Test Continuity: closed
    r.cont  = true;
    EXPECT_FALSE(r.read(true));
    EXPECT_TRUE(r.cont);
    EXPECT_EQ(r.ch.run, 0);
}

TEST(PadCont, TwoReaderReadsOverruleAOneShotRead)
{
    Reported r;
    r.known = true;                       // a one-shot read: open
    r.cont  = false;
    EXPECT_FALSE(r.read(true));
    EXPECT_TRUE(r.read(true));
    EXPECT_TRUE(r.cont);
}

TEST(PadCont, AfterATestFireTheBurnedEmatchShowsOpenAndANewOneShowsClosed)
{
    Reported r;
    r.known = true;                       // closed before the fire
    r.cont  = true;
    EXPECT_FALSE(r.read(false));          // may be only milliseconds after the pulse
    EXPECT_TRUE(r.cont) << "one read so soon after the pulse is not enough";
    EXPECT_TRUE(r.read(false));
    EXPECT_FALSE(r.cont);
    EXPECT_FALSE(r.read(true));           // a new e-match goes in
    EXPECT_TRUE(r.read(true));
    EXPECT_TRUE(r.cont);
}

TEST(PadCont, AFalseOpenRightAfterThePulseNeverShows)
{
    // the charge did not burn, and the first read lands on an unsettled node
    Reported r;
    r.known = true;
    r.cont  = true;
    EXPECT_FALSE(r.read(false));
    for (int i = 0; i < 5; ++i) EXPECT_FALSE(r.read(true));
    EXPECT_TRUE(r.cont);
}

TEST(PadCont, AReadBeforeATestFireNeverPairsWithTheFirstOneAfterIt)
{
    // the fire runs between two reads, so the reader sees no pause: main.cpp
    // resets the runs itself at the end of the fire
    Reported r;
    r.known = true;
    r.cont  = true;
    EXPECT_FALSE(r.read(false));          // a stray open just before the fire
    PadCont::reset(r.ch);                 // the fire
    EXPECT_FALSE(r.read(false));          // milliseconds after the pulse, unsettled
    EXPECT_TRUE(r.cont);
    for (int i = 0; i < 5; ++i) EXPECT_FALSE(r.read(true));
    EXPECT_TRUE(r.cont);
}

TEST(PadCont, AReadBeforeAPauseNeverCountsAfterIt)
{
    Reported r;
    r.known = true;
    r.cont  = true;
    EXPECT_FALSE(r.read(false));
    PadCont::reset(r.ch);                 // e.g. a mag-cal session
    EXPECT_FALSE(r.read(false));
    EXPECT_TRUE(r.cont);
    EXPECT_TRUE(r.read(false));
    EXPECT_FALSE(r.cont);
}
