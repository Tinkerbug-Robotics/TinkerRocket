// #1716: the FC reads pad continuity once a second in READY and PRELAUNCH, and
// a change stands only after two reads in a row agree on it.

#include <gtest/gtest.h>

#include "pad_cont_policy.h"

using PadCont::active;
using PadCont::due;
using PadCont::feed;
using PadCont::kAgree;
using PadCont::kPeriodMs;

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

TEST(PadCont, ReadsOnlyInReadyAndPrelaunch)
{
    for (RocketState s : kAll)
        EXPECT_EQ(active(s, false, false, false, true), s == READY || s == PRELAUNCH)
            << "state " << (int)s;
}

TEST(PadCont, NeverOnABoardThatNeedsTheArmToRead)
{
    // V5: a read would raise the arm once a second
    for (RocketState s : kAll) EXPECT_FALSE(active(s, true, false, false, true));
}

TEST(PadCont, NeverAfterTheLockout)
{
    for (RocketState s : kAll) EXPECT_FALSE(active(s, false, true, false, true));
}

TEST(PadCont, NeverWithTheArmUpOrAChannelOutOfIdle)
{
    for (RocketState s : {READY, PRELAUNCH})
    {
        EXPECT_FALSE(active(s, false, false, true, true));
        EXPECT_FALSE(active(s, false, false, false, false));
    }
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
