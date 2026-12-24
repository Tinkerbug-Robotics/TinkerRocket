// Host-side test for how old a pyro ground-test command may be when a board
// acts on it (PyroTestAgePolicy.h).
//
// The out computer's loop takes no command while it streams a flight file, so
// a test fire (36) or continuity test (35) sent meanwhile waited in the
// Bluetooth ring and ran when the file was over, minutes after the operator's
// countdown. The LoRa inbox, the queue for the flight computer and the base
// station's uplink queue can each hold one back the same way.

#include <gtest/gtest.h>

#include <cstdint>

#include "PyroTestAgePolicy.h"

using namespace PyroTestAgePolicy;

namespace
{

constexpr uint32_t kDownloadMs = 90'000;   // a flight file at ~35 kB/s
constexpr uint32_t kPollMs     = 251;      // the flight computer's poll of the out computer

TEST(PyroTestAgePolicy, ATestSentDuringADownloadIsRefusedWhenItIsOver)
{
    EXPECT_TRUE(refuseOnArrival(36, kDownloadMs));
    EXPECT_TRUE(refuseOnArrival(35, kDownloadMs));
}

TEST(PyroTestAgePolicy, ATestTheLoopTakesAtOnceRuns)
{
    for (uint8_t cmd : {35, 36}) {
        EXPECT_FALSE(refuseOnArrival(cmd, 0)) << (int)cmd;
        EXPECT_FALSE(refuseOnArrival(cmd, 20)) << "one idle pass " << (int)cmd;
        EXPECT_FALSE(refuseOnArrival(cmd, 16 * 20)) << "a full ring ahead of it " << (int)cmd;
        EXPECT_FALSE(refuseOnArrival(cmd, 745)) << "the longest stall seen " << (int)cmd;
    }
}

TEST(PyroTestAgePolicy, TheLimitItselfStillRunsAndOneMillisecondMoreDoesNot)
{
    for (uint8_t cmd : {35, 36}) {
        EXPECT_FALSE(refuseOnArrival(cmd, kMaxAgeMs)) << (int)cmd;
        EXPECT_TRUE(refuseOnArrival(cmd, kMaxAgeMs + 1)) << (int)cmd;
    }
}

TEST(PyroTestAgePolicy, OnlyThePyroTestsAgeOut)
{
    // A setting, a power command or a file request sent during a download is
    // still wanted afterwards.
    for (int cmd = 0; cmd < 256; ++cmd) {
        const bool pyro = cmd == 35 || cmd == 36;
        EXPECT_EQ(refuseOnArrival((uint8_t)cmd, UINT32_MAX), pyro) << cmd;
        EXPECT_EQ(refuseInRelayQueue((uint8_t)cmd, UINT32_MAX), pyro) << cmd;
        const bool fc_pyro = cmd == PYRO_CONT_TEST || cmd == PYRO_FIRE_TEST;
        EXPECT_EQ(refuseInFcQueue((uint8_t)cmd, UINT32_MAX), fc_pyro) << cmd;
        EXPECT_EQ(refuseOnFlightComputer((uint8_t)cmd, UINT32_MAX), fc_pyro) << cmd;
    }
}

TEST(PyroTestAgePolicy, AFireBehindOneBusySlotStillReachesTheFlightComputer)
{
    // It arrives just after a poll that started serving another command: that
    // command's two more deliveries, the idle poll, then its own three.
    for (int poll = 4; poll <= 6; ++poll)
        EXPECT_FALSE(refuseInFcQueue(PYRO_FIRE_TEST, poll * kPollMs)) << poll;
}

TEST(PyroTestAgePolicy, AFireTheFlightComputerNeverPolledForIsDropped)
{
    EXPECT_TRUE(refuseInFcQueue(PYRO_FIRE_TEST, kMaxAgeMs + 1));
    EXPECT_TRUE(refuseInFcQueue(PYRO_FIRE_TEST, 30'000));
}

TEST(PyroTestAgePolicy, FourContinuityTestsTappedInARowAllReachTheFlightComputer)
{
    // Channel n waits for the config command being served and for n - 1 tests,
    // four polls each; the last repeat is two polls after the first delivery.
    for (int ch = 1; ch <= 4; ++ch) {
        const uint32_t last_repeat = (4 * ch + 2) * kPollMs;
        EXPECT_FALSE(refuseInFcQueue(PYRO_CONT_TEST, last_repeat)) << "CH" << ch;
    }
    EXPECT_TRUE(refuseInFcQueue(PYRO_CONT_TEST, kContTestQueueMaxAgeMs + 1));
}

TEST(PyroTestAgePolicy, AFireNeverGetsTheContinuityTestsLongerWait)
{
    EXPECT_LT(kMaxAgeMs, kContTestQueueMaxAgeMs);
    EXPECT_TRUE(refuseInFcQueue(PYRO_FIRE_TEST, kContTestQueueMaxAgeMs));
}

TEST(PyroTestAgePolicy, AWholeRetryTrainFitsTheRelayQueueAndAHeldOneDoesNot)
{
    EXPECT_FALSE(refuseInRelayQueue(36, 1'800)) << "8 transmissions, three rockets on one channel";
    EXPECT_FALSE(refuseInRelayQueue(36, 5 * 500 + 500)) << "6 to a hopping rocket, one a frame";
    EXPECT_TRUE(refuseInRelayQueue(36, 60'000)) << "held for the region's hourly airtime";
    EXPECT_TRUE(refuseInRelayQueue(35, 60'000));
}

TEST(PyroTestAgePolicy, ARelayedFireRunsWhileTheAppsStillWaitForTheCharge)
{
    // PyroTestView / PyroTestFire wait 5 s after a fire ("Waiting for the
    // charge"). The base station's limit and the out computer's add up: the
    // rocket's clock starts when the command comes in. The flight computer's
    // comes on top only when it hangs while the out computer is busy, too.
    EXPECT_LE(kRelayMaxAgeMs + kMaxAgeMs, 5'000u);
    // The rocket ignores a repeated fire for 13 s: a train must not outlive it.
    EXPECT_LT(kRelayMaxAgeMs, 13'000u);
}

TEST(PyroTestAgePolicy, TheFlightComputerRefusesAnAnswerFromBeforeItHung)
{
    EXPECT_FALSE(refuseOnFlightComputer(PYRO_FIRE_TEST, kPollMs));
    EXPECT_FALSE(refuseOnFlightComputer(PYRO_FIRE_TEST, 1'000 + kPollMs)) << "the launch detector's poll hold";
    EXPECT_TRUE(refuseOnFlightComputer(PYRO_FIRE_TEST, 3'000));
    EXPECT_TRUE(refuseOnFlightComputer(PYRO_CONT_TEST, 3'000));
}

TEST(PyroTestAgePolicy, TheRefusalNamesTheCommandByItsBluetoothNumber)
{
    EXPECT_EQ(bleCmdOf(PYRO_FIRE_TEST), 36);
    EXPECT_EQ(bleCmdOf(PYRO_CONT_TEST), 35);
    EXPECT_EQ(kRefusalTooOld, 4) << "the apps know the reason by this number";
}

// ---- the flight computer ----

TEST(AnswerWatch, ACommandInARegularAnswerIsAsOldAsThePollBefore)
{
    AnswerWatch w;
    uint32_t now = 10'000;
    for (int i = 0; i < 10; ++i) w.onAnswer(now += kPollMs);
    EXPECT_EQ(w.onAnswer(now += kPollMs), kPollMs);
    EXPECT_EQ(w.onAnswer(now += 1'000 + kPollMs), 1'000 + kPollMs) << "the launch detector's poll hold";
    EXPECT_EQ(w.onAnswer(now += kPollMs), kPollMs) << "and it leaves nothing behind";
}

TEST(AnswerWatch, AfterAPauseFourAnswersCanBeFromBeforeIt)
{
    // The one that ends the pause, and the three that the out computer's I2C
    // driver has room for.
    AnswerWatch w;
    uint32_t now = 10'000;
    for (int i = 0; i < 10; ++i) w.onAnswer(now += kPollMs);
    for (int i = 0; i < 4; ++i) {
        const uint32_t age = w.onAnswer(now += i == 0 ? 3'000 : kPollMs);
        EXPECT_EQ(age, 3'000u) << "answer " << i;
        EXPECT_TRUE(refuseOnFlightComputer(PYRO_FIRE_TEST, age)) << i;
        EXPECT_TRUE(refuseOnFlightComputer(PYRO_CONT_TEST, age)) << i;
        EXPECT_FALSE(refuseOnFlightComputer(SERVO_TEST_STOP, age)) << i;
    }
    const uint32_t age = w.onAnswer(now += kPollMs);
    EXPECT_EQ(age, kPollMs);
    EXPECT_FALSE(refuseOnFlightComputer(PYRO_FIRE_TEST, age)) << "the polls run again, and so does a fire";
}

TEST(AnswerWatch, ThePauseCountsFromMoreThanTheLimit)
{
    AnswerWatch w;
    uint32_t now = 10'000;
    for (int i = 0; i < 10; ++i) w.onAnswer(now += kPollMs);
    EXPECT_EQ(w.onAnswer(now += kMaxAgeMs), kMaxAgeMs);
    EXPECT_EQ(w.onAnswer(now += kPollMs), kPollMs);
    EXPECT_EQ(w.onAnswer(now += kMaxAgeMs + 1), kMaxAgeMs + 1);
    EXPECT_EQ(w.onAnswer(now += kPollMs), kMaxAgeMs + 1);
}

TEST(AnswerWatch, NobodyKnowsForTheFirstAnswersAfterBoot)
{
    AnswerWatch w;
    uint32_t now = 700;
    for (int i = 0; i < 4; ++i) {
        EXPECT_EQ(w.onAnswer(now += kPollMs), UINT32_MAX) << i;
    }
    EXPECT_EQ(w.onAnswer(now += kPollMs), kPollMs);
}

TEST(AnswerWatch, ASecondPauseStartsTheCountAgain)
{
    AnswerWatch w;
    uint32_t now = 10'000;
    for (int i = 0; i < 10; ++i) w.onAnswer(now += kPollMs);
    EXPECT_EQ(w.onAnswer(now += 5'000), 5'000u);
    EXPECT_EQ(w.onAnswer(now += kPollMs), 5'000u);
    EXPECT_EQ(w.onAnswer(now += 2'500), 2'500u);
    for (int i = 0; i < 3; ++i) EXPECT_EQ(w.onAnswer(now += kPollMs), 2'500u) << i;
    EXPECT_EQ(w.onAnswer(now += kPollMs), kPollMs);
}

TEST(AnswerWatch, SurvivesMillisStartingOver)
{
    AnswerWatch w;
    uint32_t now = UINT32_MAX - 5 * kPollMs;
    for (int i = 0; i < 4; ++i) w.onAnswer(now += kPollMs);
    for (int i = 0; i < 4; ++i) EXPECT_EQ(w.onAnswer(now += kPollMs), kPollMs) << i;
}

// ---- the LoRa inbox ----

TEST(LastClear, UnknownUntilTheFirstMark)
{
    LastClear c;
    EXPECT_EQ(c.ageMs(0), UINT32_MAX);
    EXPECT_EQ(c.ageMs(123'456), UINT32_MAX);
    EXPECT_TRUE(refuseOnArrival(36, c.ageMs(5)));
}

TEST(LastClear, ACommandIsAtMostAsOldAsTheLastEmptyInbox)
{
    LastClear inbox;
    for (uint32_t t = 1'000; t < 2'000; ++t) inbox.mark(t);   // a pass every millisecond
    EXPECT_FALSE(refuseOnArrival(36, inbox.ageMs(2'000)));

    // The loop streams a file; the fire arrives somewhere in it. The first
    // read afterwards finds it, and so does the one after: neither may run.
    const uint32_t back = 2'000 + kDownloadMs;
    EXPECT_TRUE(refuseOnArrival(36, inbox.ageMs(back)));
    EXPECT_TRUE(refuseOnArrival(36, inbox.ageMs(back + 1)));

    // Once the inbox has been empty again, a new fire runs.
    inbox.mark(back + 2);
    EXPECT_FALSE(refuseOnArrival(36, inbox.ageMs(back + 3)));
}

TEST(LastClear, SurvivesMillisStartingOver)
{
    LastClear c;
    c.mark(UINT32_MAX - 99);
    EXPECT_EQ(c.ageMs(400), 500u);
    EXPECT_FALSE(refuseOnArrival(36, c.ageMs(400)));
    EXPECT_TRUE(refuseOnArrival(36, c.ageMs(2'000)));
}

}  // namespace
