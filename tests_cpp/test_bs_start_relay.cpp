// Host-side test for a relayed servo test or simulation in the base station's
// uplink queue (bs_start_relay.h).
//
// Both apps send the servo angles at every half degree, and each command goes
// out 8 times: one drag of a second filled the queue, the rest of the drag and
// the stop behind it were dropped, and the fins followed for up to 14 s. And a
// start that waited out a frequency scan went out after it, for a new one.

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>

#include "bs_pyro_relay.h"
#include "bs_start_relay.h"
#include "inflight_refusal_policy.h"
#include "start_command_age_policy.h"

using bs_start_relay::kEveryone;
using bs_start_relay::kMaxRingMs;
using bs_start_relay::kMaxStandstillMs;
using bs_start_relay::kMaxWaitMs;
using bs_start_relay::SimGate;
using bs_uplink_queue::Entry;
using bs_uplink_queue::PushResult;
using bs_uplink_queue::Queue;

namespace
{

constexpr uint8_t kConfig = 5, kStart = 6, kSimStop = 7, kAngles = 24, kServoStop = 25;
constexpr uint8_t kLog = 23, kCont = 35;
constexpr uint8_t kRetries = 8;   // config::UPLINK_RETRIES

using Order = std::vector<std::string>;

// The queue as main.cpp runs it: command() is buildUplinkPacket(), and run()
// serviceUplink() with room for one transmission every `gap` ms. `closed` is a
// scan, used-up airtime or a radio that cannot send. `deaf_in_flight`: rocket 1
// flies at a setting where it hears no command before it has landed.
struct Board
{
    explicit Board(uint32_t gap_ms = 200) : gap(gap_ms) {}

    // False: refused.
    bool command(uint8_t cmd, uint8_t rid = 1, uint8_t value = 0, uint32_t age_ms = 0,
                 size_t len = 1)
    {
        if (bs_start_relay::refuseOnArrival(gate, cmd, rid, age_ms)) return false;
        const bool was_idle = q.empty();
        if (len <= bs_uplink_queue::kMaxPayload && bs_start_relay::takeOut(q, gate, cmd, rid)) new_heads++;
        if (bs_start_relay::renewStop(q, cmd, rid, kRetries)) return true;
        std::vector<uint8_t> payload(len, value);
        const auto res = q.push(0xCA, 0, rid, 0, cmd, payload.data(), len, kRetries, now - age_ms);
        gate.offered(cmd, rid, res == PushResult::Queued);
        if (res == PushResult::Queued && !was_idle) (void)bs_pyro_relay::place(q);
        return res == PushResult::Queued;
    }

    void pop() { gate.leaves(*q.head()); q.pop(); }

    void run(uint32_t ms)
    {
        for (const uint32_t end = now + ms; now != end; now++)
        {
            for (size_t i; (i = bs_start_relay::firstToDrop(q, gate, now, moved)) < q.size();)
            {
                dropped.push_back(key(q.at(i)));
                if (i == 0) pop();
                else        { gate.leaves(q.at(i)); q.removeAt(i); }
            }
            if (q.empty()) continue;
            if (q.head()->retries_left == 0) { pop(); continue; }
            if (closed) continue;
            if (deaf_in_flight)
            {
                for (size_t i; (i = bs_start_relay::firstToDropInFlight(q, 1)) < q.size();)
                {
                    dropped.push_back(key(q.at(i)));
                    if (i == 0) pop();
                    else        { gate.leaves(q.at(i)); q.removeAt(i); }
                }
                continue;
            }
            moved = now;
            if (now % gap != 0) continue;
            q.head()->retries_left--;
            q.head()->sent++;
            air.push_back(key(*q.head()));
            air_ms.push_back(now);
            (void)bs_pyro_relay::takeTurns(q);
        }
    }

    // "24:2/9": angles of 9 to rocket 2.
    static std::string key(const Entry& e)
    {
        return std::to_string(e.cmd()) + ":" + std::to_string(e.buf[2]) + "/" +
               std::to_string(e.firstPayloadByte());
    }
    Order waiting() const
    {
        Order v;
        for (size_t i = 0; i < q.size(); i++) v.push_back(key(q.at(i)));
        return v;
    }
    int sent(const std::string& what) const { return (int)std::count(air.begin(), air.end(), what); }

    Queue q;
    SimGate gate;
    uint32_t gap;
    uint32_t now = 100'000, moved = 0;
    bool closed = false, deaf_in_flight = false;
    Order air, dropped;
    std::vector<uint32_t> air_ms;
    int new_heads = 0;
};

// ---- the commands ----

TEST(BsStartRelay, TheSameStartsAndTheSameWaitForTheLoopAsOnTheRocket)
{
    for (int cmd = 0; cmd < 256; cmd++)
        EXPECT_EQ(bs_start_relay::isStart((uint8_t)cmd), StartCommandAgePolicy::isUplinkStart((uint8_t)cmd)) << cmd;
    EXPECT_EQ(kMaxRingMs, StartCommandAgePolicy::kMaxAgeMs);
}

TEST(BsStartRelay, OnlyAStartIsRefusedForItsWaitInTheRing)
{
    for (int cmd = 0; cmd < 256; cmd++)
    {
        SimGate gate;
        EXPECT_FALSE(bs_start_relay::refuseOnArrival(gate, (uint8_t)cmd, 1, kMaxRingMs)) << cmd;
        EXPECT_EQ(bs_start_relay::refuseOnArrival(gate, (uint8_t)cmd, 1, kMaxRingMs + 1),
                  cmd == kConfig || cmd == kStart || cmd == kAngles) << cmd;
    }
}

// ---- the slider ----

TEST(BsStartRelayAngles, TheFinsEndWhereTheSliderDoes)
{
    // A drag of a second to 10 degrees, on a quick link and on one that takes a
    // command every 2.4 s (three hopping rockets on a Base V3).
    for (uint32_t gap : {150u, 500u, 1000u, 2400u})
    {
        Board b(gap);
        for (uint8_t half_degrees = 1; half_degrees <= 20; half_degrees++)
        {
            EXPECT_TRUE(b.command(kAngles, 1, half_degrees)) << gap;
            EXPECT_EQ(b.waiting(), (Order{"24:1/" + std::to_string(half_degrees)})) << gap;
            b.run(50);
        }
        const uint32_t end = b.now;
        b.run(60'000);
        ASSERT_EQ(b.sent("24:1/20"), kRetries) << gap;
        EXPECT_EQ(b.air.back(), "24:1/20") << gap;
        EXPECT_LE(b.air_ms.back(), end + kRetries * gap) << gap;
        EXPECT_TRUE(b.dropped.empty()) << gap;
    }
}

TEST(BsStartRelayAngles, WhatWaitsBehindThemGetsItsTurnWhileTheSliderMoves)
{
    Board b(500);
    b.command(kAngles, 1, 1);
    b.run(600);
    b.command(kCont, 1, 3);
    b.command(10);
    for (uint8_t step = 2; step < 200; step++) { b.command(kAngles, 1, step); b.run(50); }
    ASSERT_EQ(b.sent("35:1/3"), kRetries);
    EXPECT_EQ(b.sent("10:1/0"), kRetries);
    EXPECT_EQ(b.air[2], "35:1/3") << "the pyro test goes next, ahead of the newer angles";
}

TEST(BsStartRelayAngles, NewerOnesGoOnWithTheWaitOfTheOlder)
{
    // Another command at the head starts its own wait for a gap between the
    // rockets' frames. A slider must not: nothing would go out while it moves.
    Board b;
    b.command(kAngles, 1, 1);
    b.command(kAngles, 1, 2);
    b.command(kAngles, kEveryone, 3);
    EXPECT_EQ(b.new_heads, 0);
    b.command(kLog);
    b.command(kAngles, 1, 4);
    EXPECT_EQ(b.waiting(), (Order{"23:1/0", "24:1/4"}));
    EXPECT_EQ(b.new_heads, 1) << "the log command";
    b.command(kServoStop);
    EXPECT_EQ(b.new_heads, 1) << "the log command is still there";
}

TEST(BsStartRelayAngles, EachRocketHasItsOwn)
{
    Board b;
    b.command(kAngles, 1, 11);
    b.command(kAngles, 2, 12);
    b.command(kAngles, 1, 21);
    EXPECT_EQ(b.waiting(), (Order{"24:2/12", "24:1/21"}));
    // The apps send to everyone until a rocket is in focus.
    b.command(kAngles, kEveryone, 30);
    EXPECT_EQ(b.waiting(), (Order{"24:255/30"}));
    b.command(kAngles, 2, 32);
    EXPECT_EQ(b.waiting(), (Order{"24:2/32"}));
}

TEST(BsStartRelayAngles, OnesTheQueueRejectsLeaveTheOldOnes)
{
    Board b;
    b.command(kAngles, 1, 5);
    EXPECT_FALSE(b.command(kAngles, 1, 6, 0, bs_uplink_queue::kMaxPayload + 1));
    EXPECT_EQ(b.waiting(), (Order{"24:1/5"}));
}

// ---- the stop ----

TEST(BsStartRelayStop, TakesOutWhatItStopsAndNothingElse)
{
    for (int old = 0; old < 256; old++)
    {
        for (uint8_t stop : {kServoStop, kSimStop})
        {
            const bool stopped = stop == kServoStop ? old == kAngles : (old == kConfig || old == kStart);
            for (uint8_t to : {(uint8_t)1, (uint8_t)2, kEveryone})
            {
                for (uint8_t rid : {(uint8_t)1, kEveryone})
                {
                    Queue q;
                    SimGate gate;
                    q.push(0xCA, 0, to, 0, (uint8_t)old, nullptr, 0, kRetries);
                    const bool meets = to == rid || to == kEveryone || rid == kEveryone;
                    EXPECT_EQ(bs_start_relay::takeOut(q, gate, stop, rid), stopped && meets)
                        << old << " to " << (int)to << ", " << (int)stop << " to " << (int)rid;
                    EXPECT_EQ(q.empty(), stopped && meets) << old;
                }
            }
        }
    }
}

TEST(BsStartRelayStop, NoAnglesAndNoSimulationGoOutAfterIt)
{
    Board b;
    for (uint8_t step = 1; step <= 20; step++) { b.command(kAngles, 1, step); b.run(50); }
    b.command(kServoStop);
    const size_t before = b.air.size();
    b.run(10'000);
    ASSERT_EQ(b.air.size(), before + kRetries);
    for (size_t i = before; i < b.air.size(); i++) EXPECT_EQ(b.air[i], "25:1/0");

    Board s;
    s.command(kConfig);
    s.run(1'000);
    s.command(kStart);
    s.command(kSimStop);
    s.run(10'000);
    EXPECT_EQ(s.sent("6:1/0"), 0);
    EXPECT_EQ(s.sent("7:1/0"), kRetries);
    EXPECT_LT(s.sent("5:1/0"), kRetries);
}

TEST(BsStartRelayStop, AlwaysGetsIntoTheQueue)
{
    Board b;
    for (uint8_t i = 0; i < bs_uplink_queue::kDepth; i++) ASSERT_TRUE(b.command(10, 1, i));
    EXPECT_FALSE(b.command(kAngles));
    // Both stops, to every rocket it can follow and to everyone, twice.
    for (int twice = 0; twice < 2; twice++)
        for (uint8_t rid : {(uint8_t)1, (uint8_t)2, (uint8_t)3, kEveryone})
            for (uint8_t stop : {kServoStop, kSimStop}) EXPECT_TRUE(b.command(stop, rid)) << (int)rid;
    EXPECT_EQ(b.q.size(), bs_uplink_queue::kSlots);
    b.run(60'000);
    EXPECT_EQ(b.sent("25:3/0"), kRetries);
    EXPECT_EQ(b.sent("7:255/0"), kRetries);
}

TEST(BsStartRelayStop, IsNeverTooOld)
{
    for (uint8_t stop : {kServoStop, kSimStop})
    {
        Board b;
        b.closed = true;
        EXPECT_TRUE(b.command(stop, 1, 0, 600'000));
        b.run(3'600'000);
        b.closed = false;
        b.run(10'000);
        EXPECT_EQ((int)b.air.size(), kRetries);
    }
}

TEST(BsStartRelayStop, TheSameOneAgainStartsOverWhereItIs)
{
    // At the end of the queue, each further tap would put it back again.
    Board b;
    b.command(kSimStop);
    b.run(500);
    b.command(kLog);
    b.command(kServoStop);
    ASSERT_LT(b.q.head()->retries_left, kRetries);
    b.command(kSimStop);
    b.command(kServoStop);
    EXPECT_EQ(b.waiting(), (Order{"7:1/0", "23:1/0", "25:1/0"}));
    EXPECT_EQ(b.q.head()->retries_left, kRetries);
    EXPECT_EQ(b.q.at(1).retries_left, kRetries);
    // Another rocket's is a command of its own.
    b.command(kSimStop, 2);
    b.command(kSimStop, kEveryone);
    EXPECT_EQ(b.waiting(), (Order{"7:1/0", "23:1/0", "25:1/0", "7:2/0", "7:255/0"}));
}

// ---- the simulation and its config ----

TEST(BsStartRelaySim, GoesOutAfterItsConfig)
{
    Board b;
    EXPECT_TRUE(b.command(kConfig, 1, 9));
    b.run(1'000);
    EXPECT_TRUE(b.command(kStart));
    b.run(10'000);
    ASSERT_EQ(b.sent("5:1/9"), kRetries);
    ASSERT_EQ(b.sent("6:1/0"), kRetries);
    EXPECT_EQ(b.air[kRetries], "6:1/0");
}

// Every way to lose the config. The start alone would fly the config of the
// simulation before.
TEST(BsStartRelaySim, DoesNotStartWithoutItsConfig)
{
    struct Loss { const char* name; void (*lose)(Board&); };
    const Loss losses[] = {
        {"too old in the ring", [](Board& b) { EXPECT_FALSE(b.command(kConfig, 1, 9, kMaxRingMs + 1)); }},
        {"the queue was full", [](Board& b) {
            for (uint8_t i = 0; i < bs_uplink_queue::kDepth; i++) b.command(10, 1, i);
            EXPECT_FALSE(b.command(kConfig, 1, 9));
            while (b.q.full()) b.run(1);   // room for the start again
        }},
        {"oversized", [](Board& b) {
            EXPECT_FALSE(b.command(kConfig, 1, 9, 0, bs_uplink_queue::kMaxPayload + 1));
        }},
        {"stood still", [](Board& b) {
            b.closed = true;
            b.command(kConfig, 1, 9);
            b.run(kMaxStandstillMs + 2);
            b.closed = false;
        }},
        {"stood still after three of its transmissions", [](Board& b) {
            b.command(kConfig, 1, 9);
            while (b.air.size() < 3) b.run(1);
            b.closed = true;
            b.run(kMaxStandstillMs + 2);
            b.closed = false;
        }},
        // popUplinkHead() with transmissions left: the region allows none, or the
        // radio failed 20 times in a row.
        {"dropped at the head", [](Board& b) { b.command(kConfig, 1, 9); b.pop(); }},
        {"stopped", [](Board& b) { b.command(kConfig, 1, 9); b.command(kSimStop); }},
    };
    for (const Loss& loss : losses)
    {
        for (uint8_t rid : {(uint8_t)1, kEveryone})   // the start's address: the focus may come in between
        {
            Board b;
            loss.lose(b);
            b.command(kStart, rid);
            b.run(60'000);
            const std::string start = "6:" + std::to_string(rid) + "/0";
            EXPECT_EQ(b.sent(start), 0) << loss.name;
            EXPECT_EQ(std::count(b.dropped.begin(), b.dropped.end(), start), 1) << loss.name;
            // A new config opens the way again.
            b.command(kConfig, 1, 8);
            b.command(kStart, 1);
            b.run(60'000);
            EXPECT_EQ(b.sent("5:1/8"), kRetries) << loss.name;
            EXPECT_EQ(b.sent("6:1/0"), kRetries) << loss.name;
        }
    }
}

TEST(BsStartRelaySim, AStartThatAlreadyWaitsIsDroppedWithItsConfig)
{
    // The config came a second earlier, so it is the first to be too late.
    for (uint8_t ahead : {(uint8_t)0, kLog})
    {
        Board b;
        b.closed = true;
        if (ahead) b.command(ahead);
        b.command(kConfig);
        b.run(1'000);
        b.command(kStart);
        b.run(kMaxStandstillMs - 1'000 + 2);
        EXPECT_EQ(b.dropped, (Order{"5:1/0", "6:1/0"})) << (int)ahead;
    }
}

TEST(BsStartRelaySim, ANewerOneTakesOutTheOlder)
{
    // So a start in the queue always belongs to the last config.
    Board b;
    b.command(kLog);
    b.command(kConfig, 1, 1);
    b.command(kStart, 1, 1);
    b.command(kConfig, 1, 2);
    EXPECT_EQ(b.waiting(), (Order{"23:1/0", "5:1/2"}));
    b.command(kStart, 1, 2);
    b.run(60'000);
    EXPECT_EQ(b.sent("5:1/1") + b.sent("6:1/1"), 0);
    EXPECT_EQ(b.sent("6:1/2"), kRetries);

    // Also when the newer config is refused: the operator wanted another one.
    Board r;
    r.command(kConfig, 1, 1);
    r.command(kStart, 1, 1);
    EXPECT_FALSE(r.command(kConfig, 1, 2, kMaxRingMs + 1));
    r.run(60'000);
    EXPECT_EQ(r.sent("6:1/1"), 0);
}

TEST(BsStartRelaySim, ALostConfigHoldsBackOnlyItsRocketsStart)
{
    SimGate gate;
    gate.offered(kConfig, 1, false);
    EXPECT_TRUE(gate.refuses(kStart, 1));
    EXPECT_TRUE(gate.refuses(kStart, kEveryone)) << "rocket 1 is one of them";
    EXPECT_FALSE(gate.refuses(kStart, 2));
    for (int cmd = 0; cmd < 256; cmd++)
        if (cmd != kStart) EXPECT_FALSE(gate.refuses((uint8_t)cmd, 1)) << cmd;
    // No other command opens or closes the way.
    for (int cmd = 0; cmd < 256; cmd++)
        if (cmd != kConfig) { gate.offered((uint8_t)cmd, 1, true); gate.offered((uint8_t)cmd, 2, false); }
    EXPECT_TRUE(gate.refuses(kStart, 1));
    EXPECT_FALSE(gate.refuses(kStart, 2));

    gate.offered(kConfig, kEveryone, false);
    for (int rid = 0; rid < 256; rid++) EXPECT_TRUE(gate.refuses(kStart, (uint8_t)rid)) << rid;
    gate.offered(kConfig, 2, true);
    EXPECT_FALSE(gate.refuses(kStart, 2));
    EXPECT_TRUE(gate.refuses(kStart, 3));
    gate.offered(kConfig, kEveryone, true);
    for (int rid = 0; rid < 256; rid++) EXPECT_FALSE(gate.refuses(kStart, (uint8_t)rid)) << rid;
}

// ---- too late ----

TEST(BsStartRelayAge, NothingIsTooLateWhileTheQueueMoves)
{
    // Behind a full queue, on the slowest link with nothing wrong.
    Board b(1'500);
    for (uint8_t i = 0; i < bs_uplink_queue::kDepth - 2; i++) b.command(10, 1, i);
    b.command(kConfig);
    b.run(1'000);
    b.command(kStart);
    b.run(200'000);
    EXPECT_TRUE(b.dropped.empty());
    ASSERT_EQ(b.sent("6:1/0"), kRetries);
    EXPECT_GT(b.air_ms.back(), b.air_ms.front() + 90'000);
}

TEST(BsStartRelayAge, AFrequencyScanDropsTheStartsAndNothingElse)
{
    Board b;
    b.closed = true;
    for (uint8_t cmd : {(uint8_t)10, kLog, kAngles, kConfig, kStart}) b.command(cmd);
    b.command(kServoStop, 2);
    b.command(kSimStop, 2);
    b.run(kMaxStandstillMs + 1);
    EXPECT_TRUE(b.dropped.empty()) << "the limit itself is fine";
    b.run(1);
    EXPECT_EQ(b.dropped, (Order{"24:1/0", "5:1/0", "6:1/0"}));
    b.run(6'000);
    b.closed = false;
    b.run(20'000);
    EXPECT_EQ((int)b.air.size(), 4 * kRetries);
}

TEST(BsStartRelayAge, OneThatCameDuringTheScanHasItsOwnThreeSeconds)
{
    Board b;
    b.closed = true;
    b.command(kLog);
    b.run(6'500);
    b.command(kAngles, 1, 7);
    b.run(2'500);
    b.closed = false;
    b.run(10'000);
    EXPECT_EQ(b.sent("24:1/7"), kRetries);
    EXPECT_TRUE(b.dropped.empty());
}

TEST(BsStartRelayAge, TheRestOfItsTransmissionsIsDroppedToo)
{
    // The rocket may have missed the first ones, and would run a late one.
    Board b;
    b.command(kAngles, 1, 7);
    while (b.air.size() < 3) b.run(1);
    b.closed = true;
    b.run(kMaxStandstillMs + 2);
    b.closed = false;
    b.run(10'000);
    EXPECT_EQ(b.sent("24:1/7"), 3);
    EXPECT_EQ(b.dropped, (Order{"24:1/7"}));
}

TEST(BsStartRelayAge, AConfigWithNothingLeftToSendIsNotLost)
{
    Board b;
    b.command(kConfig);
    b.command(kStart);
    b.q.head()->retries_left = 0;
    EXPECT_FALSE(bs_start_relay::tooLate(b.q.at(0), b.now + 600'000, b.now));
    b.pop();
    b.run(10'000);
    EXPECT_EQ(b.sent("6:1/0"), kRetries);
}

TEST(BsStartRelayAge, TheLimitsAlsoWhenMillisStartsOver)
{
    for (uint32_t came : {1'000u, UINT32_MAX - 1'000u})
    {
        for (uint8_t cmd : {kConfig, kStart, kAngles})
        {
            Queue q;
            q.push(0xCA, 0, 1, 0, cmd, nullptr, 0, kRetries, came);
            const Entry& e = q.at(0);
            const auto late = [&](uint32_t waited, uint32_t stood) {
                return bs_start_relay::tooLate(e, came + waited, came + waited - stood);
            };
            EXPECT_FALSE(late(kMaxStandstillMs, 60'000));
            EXPECT_TRUE(late(kMaxStandstillMs + 1, 60'000));
            EXPECT_FALSE(late(60'000, kMaxStandstillMs));
            EXPECT_TRUE(late(60'000, kMaxStandstillMs + 1));
            // However the queue moved.
            EXPECT_FALSE(late(kMaxWaitMs, 0));
            EXPECT_TRUE(late(kMaxWaitMs + 1, 0));
        }
    }
}

// At a setting whose commands wait for the landing: what the rocket refuses in
// flight is dropped, not carried out at touchdown. The list is the rocket's own,
// but for the pyro tests, which bs_pyro_relay.h drops and tells the app about.
TEST(BsStartRelayInFlight, WhatTheRocketRefusesIsDropped)
{
    for (unsigned cmd = 0; cmd < 256; cmd++)
    {
        const bool pyro = cmd == 35 || cmd == 36;
        EXPECT_EQ(bs_start_relay::dropInFlight((uint8_t)cmd),
                  InflightRefusalPolicy::refusedInflight((uint8_t)cmd) && !pyro) << cmd;
    }
    // The stops, and a servo test: that one goes by its age (tooLate).
    EXPECT_FALSE(bs_start_relay::dropInFlight(BLE_BS_CMD_SIM_STOP));
    EXPECT_FALSE(bs_start_relay::dropInFlight(BLE_BS_CMD_SERVO_TEST_STOP));
    EXPECT_TRUE(bs_start_relay::isStart(BLE_BS_CMD_SERVO_TEST_ANGLES));
}

// As on the bench on 2026-12-29: a heartbeat waits for the landing, and what is
// pressed in the flight waits behind it. Nothing of that goes out at touchdown.
TEST(BsStartRelayInFlight, NothingPressedInFlightGoesOutAtTouchdown)
{
    for (uint8_t cmd : {uint8_t{1}, kConfig, kStart, kLog, uint8_t{28}})
        for (uint8_t rid : {uint8_t{1}, kEveryone})
            for (int in_front = 0; in_front < 3; in_front++)
            {
                SCOPED_TRACE("cmd " + std::to_string(cmd) + " to " + std::to_string(rid) + " behind " +
                             std::to_string(in_front));
                Board b;
                b.deaf_in_flight = true;
                if (in_front > 0) b.command(LORA_CMD_HEARTBEAT);
                if (in_front > 1) b.command(LORA_CMD_CHANNEL_SET);
                b.run(12'000);
                ASSERT_TRUE(b.command(cmd, rid));
                b.run(1);
                EXPECT_EQ(b.q.size(), (size_t)in_front);
                b.run(46'000);
                EXPECT_TRUE(b.air.empty());

                b.deaf_in_flight = false;   // landed
                b.run(60'000);
                EXPECT_EQ(b.sent(std::to_string(cmd) + ":" + std::to_string(rid) + "/0"), 0);
                EXPECT_EQ(b.sent("254:1/0"), in_front > 0 ? kRetries : 0);
                EXPECT_EQ(b.dropped.size(), 1u);
                // Pressed again now, it goes.
                if (cmd == kStart) b.command(kConfig, rid);
                b.command(cmd, rid);
                b.run(60'000);
                EXPECT_EQ(b.sent(std::to_string(cmd) + ":" + std::to_string(rid) + "/0"), kRetries);
            }
}

// Only those, and only this rocket's: the others wait in their order.
TEST(BsStartRelayInFlight, TheOthersKeepWaiting)
{
    Board b;
    b.deaf_in_flight = true;
    b.command(LORA_CMD_HEARTBEAT);
    b.command(1);
    b.command(1, 2);          // to another rocket
    b.command(kLog);
    b.command(kSimStop);
    b.command(kLog, kEveryone);
    b.command(LORA_CMD_CHANNEL_SET);
    b.run(1);
    EXPECT_EQ(b.dropped, (Order{"1:1/0", "23:1/0", "23:255/0"}));
    EXPECT_EQ(b.waiting().size(), 4u);
    b.run(30'000);
    EXPECT_EQ(b.waiting(), (Order{"254:1/0", "1:2/0", "7:1/0", std::to_string(LORA_CMD_CHANNEL_SET) + ":1/0"}));
}

// A simulation whose config was dropped in flight does not start either, not
// even when the start comes after the landing: it would fly the config before.
TEST(BsStartRelayInFlight, AStartWithoutItsConfigStaysOut)
{
    Board b;
    b.deaf_in_flight = true;
    b.command(LORA_CMD_HEARTBEAT);
    b.command(kConfig);
    b.run(1'000);
    b.deaf_in_flight = false;
    b.command(kStart);
    b.run(60'000);
    EXPECT_EQ(b.sent("5:1/0"), 0);
    EXPECT_EQ(b.sent("6:1/0"), 0);
}

}  // namespace
