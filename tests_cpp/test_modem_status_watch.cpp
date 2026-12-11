#include <gtest/gtest.h>
#include <math.h>
#include "modem_status_watch.h"

// #1709: the LoRa daughterboard's one unacknowledged BOOT frame was the only
// thing that re-pushed the host's config after a modem reboot, and a modem
// that hung without rebooting was never power-cycled.  modem_status_watch
// judges the 2 s STATUS poll instead.

using namespace modem_status_watch;

namespace {
constexpr float   kF  = 903.9f;   // a non-factory channel
constexpr uint8_t kSF = 9;
const Want kWant{kF, kSF};

// One poll and its reply, 2 s after the last, the modem up `up_ms`.
struct Link {
    State    s;
    uint32_t now_ms = 100000;
    uint32_t up_ms  = 60000;

    Action poll() { return onPoll(s); }
    Action reply(float f = kF, uint8_t sf = kSF, bool comparable = true) {
        return onStatus(s, Reply{up_ms, f, sf}, kWant, now_ms, comparable);
    }
    // the next poll interval: both clocks advance 2 s
    Action tick(float f = kF, uint8_t sf = kSF, bool comparable = true) {
        now_ms += 2000;
        up_ms  += 2000;
        const Action p = poll();
        if (p != Action::None) return p;
        return reply(f, sf, comparable);
    }
};
}  // namespace

// ---- the reboot whose BOOT frame was lost -----------------------------------

TEST(ModemStatusWatch, AHealthyLinkAsksForNothing) {
    Link l;
    l.poll();
    EXPECT_EQ(l.reply(), Action::None);
    for (int i = 0; i < 100; ++i) EXPECT_EQ(l.tick(), Action::None) << i;
}

TEST(ModemStatusWatch, UptimeGoingBackwardsIsAReboot) {
    Link l;
    l.poll();
    l.reply();
    l.now_ms += 2000;
    l.up_ms = 900;   // rebooted; its BOOT never arrived
    l.poll();
    // on boot defaults, but the reboot alone asks for the re-push: no second reply needed
    EXPECT_EQ(l.reply(915.0f, 8), Action::Rebooted);
}

TEST(ModemStatusWatch, ARebootIsCaughtEvenOnTheFactoryChannel) {
    // the defaults equal the config there: the on-air compare cannot see it,
    // and a re-push is harmless
    Link l;
    l.poll();
    l.reply();
    l.now_ms += 2000;
    l.up_ms = 700;
    l.poll();
    EXPECT_EQ(l.reply(), Action::Rebooted);
}

TEST(ModemStatusWatch, ASecondRebootInsideOneIntervalIsCaught) {
    // last reply at 0.8 s of uptime, then a brownout chatter: 2 s later it
    // reads 1.2 s, forwards, but 1.6 s short of the host's clock
    Link l;
    l.up_ms = 800;
    l.poll();
    l.reply();
    l.now_ms += 2000;
    l.up_ms = 1200;
    l.poll();
    EXPECT_EQ(l.reply(915.0f, 8), Action::Rebooted);
}

TEST(ModemStatusWatch, AStalledHostIsNotAReboot) {
    // a reply held 1.4 s by a host stall: inside the slack
    Link l;
    l.poll();
    l.reply();
    l.now_ms += 3400;
    l.up_ms  += 2000;
    l.poll();
    EXPECT_EQ(l.reply(), Action::None);
}

TEST(ModemStatusWatch, TwoQueuedRepliesAreNotAReboot) {
    Link l;
    l.poll();
    l.reply();
    l.now_ms += 3400;          // the first is 1.4 s late, the second queued behind it
    l.up_ms  += 2000;
    l.poll();
    EXPECT_EQ(l.reply(), Action::None) << "inside the slack";
    l.up_ms += 2000;
    l.poll();
    EXPECT_EQ(l.reply(), Action::None) << "the second arrives with no host time between";
}

TEST(ModemStatusWatch, TheUptimeWrapIsNotAReboot) {
    Link l;
    l.up_ms = 0xFFFFFF00u;
    l.poll();
    l.reply();
    l.now_ms += 2000;
    l.up_ms += 2000;   // wraps past zero
    l.poll();
    EXPECT_EQ(l.reply(), Action::None);
}

TEST(ModemStatusWatch, TheFirstReplyHasNothingToCompareItsUptimeWith) {
    Link l;
    l.up_ms = 5;
    l.poll();
    EXPECT_EQ(l.reply(), Action::None);
}

// ---- off its config ---------------------------------------------------------

TEST(ModemStatusWatch, TwoRepliesOffTheConfigAskForARepush) {
    Link l;
    l.poll();
    l.reply();
    EXPECT_EQ(l.tick(915.0f, 8), Action::None) << "one could be a race";
    EXPECT_EQ(l.tick(915.0f, 8), Action::Repush);
}

TEST(ModemStatusWatch, TheSpreadingFactorAloneCounts) {
    Link l;
    l.poll();
    l.reply();
    l.tick(kF, 8);
    EXPECT_EQ(l.tick(kF, 8), Action::Repush);
}

TEST(ModemStatusWatch, AMatchingReplyEndsTheRun) {
    Link l;
    l.poll();
    l.reply();
    l.tick(915.0f, 8);
    l.tick();
    EXPECT_EQ(l.tick(915.0f, 8), Action::None);
    EXPECT_EQ(l.tick(915.0f, 8), Action::Repush);
}

TEST(ModemStatusWatch, TheFrequencyHasTheConfigAcksTolerance) {
    Link l;
    l.poll();
    l.reply();
    for (int i = 0; i < 5; ++i) EXPECT_EQ(l.tick(kF + 0.0005f), Action::None);
    l.tick(kF + 0.01f);
    EXPECT_EQ(l.tick(kF + 0.01f), Action::Repush);
}

TEST(ModemStatusWatch, ANonFiniteFrequencyIsOffTheConfig) {
    Link l;
    l.poll();
    l.reply();
    l.tick(NAN);
    EXPECT_EQ(l.tick(NAN), Action::Repush);
}

TEST(ModemStatusWatch, AReplyThatCannotBeComparedNeitherCountsNorClears) {
    // inside a SET_CONFIG wait, a scan, or with a re-push pending
    Link l;
    l.poll();
    l.reply();
    l.tick(915.0f, 8);
    for (int i = 0; i < 5; ++i) EXPECT_EQ(l.tick(915.0f, 8, /*comparable=*/false), Action::None);
    EXPECT_EQ(l.tick(915.0f, 8), Action::Repush) << "the run stood";
}

TEST(ModemStatusWatch, AnUncomparableReplyStillCatchesAReboot) {
    Link l;
    l.poll();
    l.reply();
    l.now_ms += 2000;
    l.up_ms = 300;
    l.poll();
    EXPECT_EQ(l.reply(915.0f, 8, /*comparable=*/false), Action::Rebooted);
}

TEST(ModemStatusWatch, AHopAfterThePollIsNotJudged) {
    // the modem took GET_STATUS before HOP_FREQ and reports the old channel
    Link l;
    l.poll();
    l.reply();
    for (int i = 0; i < 5; ++i) {
        l.now_ms += 2000;
        l.up_ms  += 2000;
        l.poll();
        onHop(l.s);
        EXPECT_EQ(l.reply(902.3f), Action::None) << i;
    }
}

TEST(ModemStatusWatch, AHopBeforeThePollIsJudged) {
    // a lost HOP_FREQ: the host moved, the modem did not
    Link l;
    l.poll();
    l.reply();
    onHop(l.s);            // went out before the next poll
    EXPECT_EQ(l.tick(902.3f), Action::None);
    EXPECT_EQ(l.tick(902.3f), Action::Repush);
}

TEST(ModemStatusWatch, AnAppliedConfigClearsTheRun) {
    Link l;
    l.poll();
    l.reply();
    l.tick(915.0f, 8);
    onConfigApplied(l.s);
    EXPECT_EQ(l.tick(915.0f, 8), Action::None);
}

// ---- silent -----------------------------------------------------------------

TEST(ModemStatusWatch, FiveUnansweredPollsPowerCycleIt) {
    Link l;
    l.poll();
    l.reply();
    for (int i = 0; i < 5; ++i) EXPECT_EQ(l.poll(), Action::None) << i;   // the 5th poll finds 4 unanswered
    EXPECT_EQ(l.poll(), Action::PowerCycle);
}

TEST(ModemStatusWatch, AnyReplyResetsTheSilentCount) {
    Link l;
    l.poll();
    for (int i = 0; i < 4; ++i) l.poll();
    l.reply();
    for (int i = 0; i < 5; ++i) EXPECT_EQ(l.poll(), Action::None) << i;
    EXPECT_EQ(l.poll(), Action::PowerCycle);
}

TEST(ModemStatusWatch, APowerCycleStartsTheCountOver) {
    Link l;
    for (int i = 0; i < 6; ++i) l.poll();
    for (int i = 0; i < 5; ++i) EXPECT_EQ(l.poll(), Action::None) << i;
    EXPECT_EQ(l.poll(), Action::PowerCycle);
}

TEST(ModemStatusWatch, ResetForgetsEverything) {
    Link l;
    l.poll();
    l.reply();
    l.tick(915.0f, 8);
    for (int i = 0; i < 4; ++i) l.poll();
    reset(l.s);
    l.up_ms = 100;   // a new link: no uptime to compare with
    l.poll();
    EXPECT_EQ(l.reply(915.0f, 8), Action::None);
    EXPECT_EQ(l.tick(915.0f, 8), Action::Repush) << "a run of one, then two";
}
