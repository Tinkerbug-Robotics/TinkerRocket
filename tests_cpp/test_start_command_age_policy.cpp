// Host-side test for the commands that move or start something and must not
// run late (start_command_age_policy.h).
//
// The out computer's loop takes no command while it streams a flight file. A
// servo test (24), a ground test (15) or a simulation (5, then 6) sent meanwhile
// waited in the Bluetooth ring and ran when the file was over: the fins moved,
// or a simulated flight began, minutes after the operator had asked for it.

#include <gtest/gtest.h>

#include <cstdint>
#include <utility>
#include <vector>

#include "start_command_age_policy.h"

using namespace StartCommandAgePolicy;

namespace
{

constexpr uint32_t kDownloadMs = 90'000;   // a flight file at ~35 kB/s
constexpr uint32_t kPollMs     = 251;      // the flight computer's poll of the out computer

// ---- on Bluetooth ----

TEST(StartCommandAgePolicy, AStartSentDuringADownloadIsRefusedWhenItIsOver)
{
    for (uint8_t cmd : {5, 6, 15, 24, 29}) EXPECT_TRUE(Gate{}.refuseBle(cmd, kDownloadMs)) << (int)cmd;
}

TEST(StartCommandAgePolicy, AStopIsNeverRefusedForItsAge)
{
    // Simulation, ground test, servo test, servo replay.
    Gate gate;
    EXPECT_TRUE(gate.refuseBle(5, UINT32_MAX));   // nor because a simulation was refused before
    for (uint8_t cmd : {7, 16, 25, 30}) {
        EXPECT_FALSE(gate.refuseBle(cmd, kDownloadMs)) << (int)cmd;
        EXPECT_FALSE(gate.refuseBle(cmd, UINT32_MAX)) << (int)cmd;
        EXPECT_FALSE(gate.refuseUplink(cmd, UINT32_MAX)) << (int)cmd;
    }
}

TEST(StartCommandAgePolicy, AServoSliderIsNeverRefusedByAHealthyLoop)
{
    // It sends a command at every step. The loop takes one a pass, so the last
    // of a full ring waits for 16 of them.
    Gate gate;
    EXPECT_FALSE(gate.refuseBle(24, 0));
    EXPECT_FALSE(gate.refuseBle(24, 16 * 1));
    EXPECT_FALSE(gate.refuseBle(24, 16 * 20)) << "with the rail off a pass takes 20 ms";
    EXPECT_FALSE(gate.refuseBle(24, 745)) << "the longest stall seen on the bench";
}

TEST(StartCommandAgePolicy, TheLimitItselfStillRunsAndOneMillisecondMoreDoesNot)
{
    for (uint8_t cmd : {5, 6, 15, 24, 29}) {
        EXPECT_FALSE(Gate{}.refuseBle(cmd, kMaxAgeMs)) << (int)cmd;
        EXPECT_TRUE(Gate{}.refuseBle(cmd, kMaxAgeMs + 1)) << (int)cmd;
    }
}

TEST(StartCommandAgePolicy, OnlyTheStartsAgeOut)
{
    // A setting, a power command or a file request sent during a download is
    // still wanted afterwards. The pyro tests (35, 36) have their own rule.
    for (int cmd = 0; cmd < 256; ++cmd) {
        const bool start = cmd == 5 || cmd == 6 || cmd == 15 || cmd == 24 || cmd == 29;
        EXPECT_FALSE(Gate{}.refuseBle((uint8_t)cmd, 0)) << cmd;
        EXPECT_EQ(Gate{}.refuseBle((uint8_t)cmd, UINT32_MAX), start) << cmd;
    }
}

// ---- on the LoRa uplink ----

TEST(StartCommandAgePolicy, OnTheUplinkOnlyTheServoTestAndTheSimulationAgeOut)
{
    for (int cmd = 0; cmd < 256; ++cmd) {
        const bool start = cmd == 5 || cmd == 6 || cmd == 24;
        EXPECT_FALSE(Gate{}.refuseUplink((uint8_t)cmd, 0)) << cmd;
        EXPECT_EQ(Gate{}.refuseUplink((uint8_t)cmd, UINT32_MAX), start) << cmd;
    }
}

TEST(StartCommandAgePolicy, TheUplinksChannelListIsNotAGroundTest)
{
    // The same number, 15. A rocket that refused the list would lose the link.
    Gate gate;
    EXPECT_FALSE(gate.refuseUplink(LORA_CMD_CHANNEL_SET, kDownloadMs));
    EXPECT_FALSE(gate.refuseUplink(LORA_CMD_HOP_PAUSE, kDownloadMs));
}

// ---- a simulation's config and its start ----

TEST(StartCommandAgePolicy, AStartDoesNotFlyWithoutTheConfigThatWasRefused)
{
    // The loop comes back 2.1 s after the config and 1.8 s after the start.
    Gate gate;
    EXPECT_TRUE(gate.refuseBle(5, 2100));
    EXPECT_FALSE(gate.refuseBle(24, 1900)) << "nothing else waits for that config";
    EXPECT_TRUE(gate.refuseBle(6, 1800));
    // Nor later on, however fresh it is.
    EXPECT_TRUE(gate.refuseBle(6, 0));
}

TEST(StartCommandAgePolicy, ANewConfigOpensTheWayAgain)
{
    Gate gate;
    EXPECT_TRUE(gate.refuseBle(5, kDownloadMs));
    EXPECT_TRUE(gate.refuseBle(6, kDownloadMs - 300));
    EXPECT_FALSE(gate.refuseBle(5, 1));
    EXPECT_FALSE(gate.refuseBle(6, 1));
    EXPECT_FALSE(gate.refuseBle(6, 1)) << "and it stays open";
}

TEST(StartCommandAgePolicy, AStartAloneStillRunsWhenNothingWasRefused)
{
    Gate gate;
    EXPECT_FALSE(gate.refuseBle(6, 1));
}

TEST(StartCommandAgePolicy, ALateRepeatOfARelayedStartDoesNotFlyAnOldConfig)
{
    // The base station sent the config 8 times and then the start 8 times. The
    // loop was busy with a file, and the radio kept only the last frame: a start.
    Gate gate;
    EXPECT_TRUE(gate.refuseUplink(6, kDownloadMs));
    EXPECT_TRUE(gate.refuseUplink(6, 1)) << "the next repeat, read at once";
    // The operator starts it again.
    EXPECT_FALSE(gate.refuseUplink(5, 1));
    EXPECT_FALSE(gate.refuseUplink(6, 1));
}

TEST(StartCommandAgePolicy, BothWaysInStartTheSameSimulation)
{
    Gate gate;
    EXPECT_TRUE(gate.refuseBle(5, kDownloadMs));
    EXPECT_TRUE(gate.refuseUplink(6, 1));
    EXPECT_FALSE(gate.refuseUplink(5, 1));
    EXPECT_FALSE(gate.refuseBle(6, 1));
}

// ---- the queue for the flight computer ----

TEST(StartCommandAgePolicy, AStartBehindTheSettingsOfANewConnectionStillGetsItsTurn)
{
    // The app's settings are in a full queue ahead of it: 20 commands of four
    // polls each. It waits 20 s, but an answer goes out at every poll.
    for (uint8_t cmd : {SERVO_TEST_PENDING, SERVO_REPLAY_PENDING, GROUND_TEST_START, SIM_START_CMD})
        for (uint32_t waited = 0; waited <= 21 * 4 * kPollMs; waited += kPollMs)
            EXPECT_FALSE(refuseInFcQueue(cmd, waited, kPollMs)) << (int)cmd << " after " << waited;
}

TEST(StartCommandAgePolicy, AStartThatStoodStillIsDropped)
{
    // The operator opens the servo test and taps a download behind it, or the
    // flight computer hangs. The next answer comes when that is over.
    for (uint8_t cmd : {SERVO_TEST_PENDING, SERVO_REPLAY_PENDING, GROUND_TEST_START, SIM_START_CMD}) {
        EXPECT_FALSE(refuseInFcQueue(cmd, kMaxAgeMs, kMaxAgeMs)) << (int)cmd;
        EXPECT_TRUE(refuseInFcQueue(cmd, kMaxAgeMs + 1, kMaxAgeMs + 1)) << (int)cmd;
        EXPECT_TRUE(refuseInFcQueue(cmd, kDownloadMs, kDownloadMs)) << (int)cmd;
    }
}

TEST(StartCommandAgePolicy, AStartSentRightAfterADownloadIsNotBlamedForIt)
{
    // The last answer is from before the file, and this one has just come in.
    EXPECT_FALSE(refuseInFcQueue(SERVO_TEST_PENDING, 0, kDownloadMs));
    EXPECT_FALSE(refuseInFcQueue(SERVO_TEST_PENDING, 2 * kPollMs, kDownloadMs));
}

TEST(StartCommandAgePolicy, TheFlightComputersLongestHoldDropsNothing)
{
    // It stops polling for up to 1 s while a launch detector counts
    // (OcPollHold::kMaxHoldMs), then asks at its next poll.
    EXPECT_FALSE(refuseInFcQueue(GROUND_TEST_START, 10'000, 1000 + kPollMs));
}

TEST(StartCommandAgePolicy, SettingsAndStopsStayInTheQueue)
{
    // A setting may wait there for the next power-on, and a stop always goes
    // through. The pyro tests go by their age, wherever they stand.
    for (int cmd = 0; cmd < 256; ++cmd) {
        const bool start = cmd == SERVO_TEST_PENDING || cmd == SERVO_REPLAY_PENDING ||
                           cmd == GROUND_TEST_START || cmd == SIM_START_CMD;
        EXPECT_EQ(refuseInFcQueue((uint8_t)cmd, UINT32_MAX, UINT32_MAX), start) << cmd;
    }
    for (uint8_t cmd : {SIM_CONFIG_PENDING, SIM_STOP_CMD, GROUND_TEST_STOP, SERVO_TEST_STOP, SERVO_REPLAY_STOP})
        EXPECT_FALSE(refuseInFcQueue(cmd, UINT32_MAX, UINT32_MAX)) << (int)cmd;
}

// ---- what the app hears of it ----

// The loop comes back to these in its Bluetooth ring, as (command, age), and
// takes one a pass. Once the ring is empty it tells the app.
std::vector<int> told(const std::vector<std::pair<int, uint32_t>>& ring)
{
    Gate gate;
    Refusals refusals;
    for (const auto& [cmd, age_ms] : ring) {
        if (gate.refuseBle((uint8_t)cmd, age_ms)) refusals.refused((uint8_t)cmd);
        else                                      refusals.settled((uint8_t)cmd);
    }
    std::vector<int> starts;
    while (const uint8_t start = refusals.next()) {
        starts.push_back(start);
        refusals.settled(start);
    }
    return starts;
}

using Starts = std::vector<int>;

TEST(StartCommandAgePolicy, TheAppHearsWhichTestWasNotStarted)
{
    EXPECT_EQ(told({{6, kDownloadMs}}), Starts{6});
    EXPECT_EQ(told({{15, kDownloadMs}}), Starts{15});
    EXPECT_EQ(told({{24, kDownloadMs}}), Starts{24});
    EXPECT_EQ(told({{24, kDownloadMs}, {15, kDownloadMs}, {5, kDownloadMs}}), (Starts{6, 15, 24}));
}

TEST(StartCommandAgePolicy, ASimulationIsOneMessageForItsConfigAndItsStart)
{
    EXPECT_EQ(told({{5, kDownloadMs}, {6, kDownloadMs - 300}}), Starts{6});
    EXPECT_EQ(told({{5, 2100}, {6, 1800}}), Starts{6}) << "only the config was too old";
}

TEST(StartCommandAgePolicy, ARingFullOfLateSliderStepsIsOneMessage)
{
    EXPECT_EQ(told(std::vector<std::pair<int, uint32_t>>(16, {24, kDownloadMs})), Starts{24});
}

TEST(StartCommandAgePolicy, TheAppHearsNothingWhenItsStopWasBehindTheStart)
{
    // The operator has given up on it, and the app shows nothing any more.
    EXPECT_EQ(told({{5, kDownloadMs}, {6, kDownloadMs}, {7, kDownloadMs}}), Starts{});
    EXPECT_EQ(told({{15, kDownloadMs}, {16, kDownloadMs}}), Starts{});
    EXPECT_EQ(told({{24, kDownloadMs}, {25, kDownloadMs}}), Starts{});
    EXPECT_EQ(told({{15, kDownloadMs}, {25, kDownloadMs}}), Starts{15}) << "the stop of another test";
}

TEST(StartCommandAgePolicy, TheAppHearsNothingWhenANewerStartRuns)
{
    // It would take the banner away from the test that is running.
    EXPECT_EQ(told({{15, kDownloadMs}, {16, kDownloadMs}, {15, 100}}), Starts{});
    EXPECT_EQ(told({{5, kDownloadMs}, {6, kDownloadMs}, {5, 1400}, {6, 1100}}), Starts{});
    EXPECT_EQ(told({{24, kDownloadMs}, {24, 100}}), Starts{});
}

TEST(StartCommandAgePolicy, AMessageThatDidNotGoOutIsStillToTell)
{
    Refusals refusals;
    EXPECT_EQ(refusals.next(), 0);
    refusals.refused(24);
    EXPECT_EQ(refusals.next(), 24);
    EXPECT_EQ(refusals.next(), 24);
    refusals.settled(24);
    EXPECT_EQ(refusals.next(), 0);
}

TEST(StartCommandAgePolicy, EveryStartTheAppsSendHasItsMessage)
{
    // Not the servo replay: no app sends it.
    for (int cmd = 0; cmd < 256; ++cmd) {
        Refusals refusals;
        refusals.refused((uint8_t)cmd);
        if (isBleStart((uint8_t)cmd) && cmd != 29)
            EXPECT_EQ(refusals.next(), cmd == 5 ? 6 : cmd) << cmd;
        if (startOf((uint8_t)cmd) == 0)
            EXPECT_EQ(refusals.next(), 0) << cmd;
    }
    // The same for those that were dropped on their way to the flight computer.
    EXPECT_EQ(startOfFcCommand(SIM_START_CMD), 6);
    EXPECT_EQ(startOfFcCommand(GROUND_TEST_START), 15);
    EXPECT_EQ(startOfFcCommand(SERVO_TEST_PENDING), 24);
    for (int cmd = 0; cmd < 256; ++cmd) {
        const bool told = refuseInFcQueue((uint8_t)cmd, UINT32_MAX, UINT32_MAX) && cmd != SERVO_REPLAY_PENDING;
        EXPECT_EQ(startOfFcCommand((uint8_t)cmd) != 0, told) << cmd;
    }
}

}  // namespace
