// Host-side test for the place of a relayed pyro test in the base station's
// uplink queue (bs_pyro_relay.h).
//
// A pyro test may wait there for 3 s. A command goes out 8 times, and a hopping
// rocket takes one a frame, so in plain order the log command ahead of a test
// used that time up: the continuity test after a fire was dropped before its
// first transmission, every time.

#include <gtest/gtest.h>

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "bs_pyro_relay.h"

using bs_uplink_queue::Entry;
using bs_uplink_queue::PushResult;
using bs_uplink_queue::Queue;

namespace
{

constexpr uint8_t kLog = 23, kCont = 35, kFire = 36, kBeat = LORA_CMD_HEARTBEAT;
constexpr uint8_t kRetries = 8;   // config::UPLINK_RETRIES

bool push(Queue& q, uint8_t cmd, uint8_t ch = 0, uint32_t now = 0)
{
    EXPECT_EQ(q.push(0xCA, 0, 1, 0, cmd, &ch, 1, kRetries, now), PushResult::Queued);
    return bs_pyro_relay::place(q);
}

// "35/0" for a continuity test of channel 0, one string per place.
std::vector<std::string> order(const Queue& q)
{
    std::vector<std::string> v;
    for (size_t i = 0; i < q.size(); i++)
        v.push_back(std::to_string(q.at(i).cmd()) + "/" + std::to_string(q.at(i).firstPayloadByte()));
    return v;
}
using Order = std::vector<std::string>;

// One transmission of the head, as serviceUplink() does it.
void transmit(Queue& q)
{
    q.head()->retries_left--;
    q.head()->sent++;
}

// ---- its place ----

TEST(BsPyroRelayPlace, APyroTestGoesAheadOfTheLogCommandsRepeats)
{
    for (uint8_t cmd : {kCont, kFire}) {
        Queue q;
        push(q, kLog, 1);
        for (int i = 0; i < 3; i++) transmit(q);
        EXPECT_TRUE(push(q, cmd, 2)) << "another command is at the head";
        EXPECT_EQ(order(q), (Order{std::to_string(cmd) + "/2", "23/1"}));
        // The log command waits with what it has left.
        EXPECT_EQ(q.at(1).retries_left, kRetries - 3);
        EXPECT_EQ(q.at(1).sent, 3);
        EXPECT_EQ(q.at(0).retries_left, kRetries);
        EXPECT_EQ(q.at(0).sent, 0);
    }
}

TEST(BsPyroRelayPlace, TheLogCommandsKeepTheirOwnOrder)
{
    Queue q;
    push(q, kLog, 1);   // start
    push(q, kLog, 0);   // stop
    EXPECT_TRUE(push(q, kCont, 3));
    EXPECT_EQ(order(q), (Order{"35/3", "23/1", "23/0"}));
}

TEST(BsPyroRelayPlace, AHeartbeatGivesWayAsWell)
{
    for (uint8_t cmd : {kCont, kFire}) {
        Queue q;
        push(q, kBeat);
        transmit(q);
        push(q, kLog, 1);
        EXPECT_TRUE(push(q, cmd, 2));
        EXPECT_EQ(order(q), (Order{std::to_string(cmd) + "/2", "254/0", "23/1"}));
    }
}

TEST(BsPyroRelayPlace, NothingElseIsOvertaken)
{
    // Above all none that moves the radio: the test would go out on a channel
    // the rocket has left, or is about to leave.
    for (int cmd = 0; cmd < 256; cmd++) {
        if (cmd == kLog || cmd == kBeat) continue;
        for (uint8_t pyro : {kCont, kFire}) {
            Queue q;
            push(q, (uint8_t)cmd, 0);
            transmit(q);
            const bool turn = cmd == kCont && pyro == kCont;   // two continuity tests take turns
            EXPECT_EQ(push(q, pyro, 1), turn) << cmd << " then " << (int)pyro;
            EXPECT_EQ(q.at(turn ? 1 : 0).cmd(), cmd) << (int)pyro;
        }
    }
}

TEST(BsPyroRelayPlace, ItStopsBehindTheFirstOtherCommand)
{
    Queue q;
    push(q, kLog, 1);
    push(q, 10, 0);     // moves both radios to another channel
    push(q, kLog, 0);
    EXPECT_FALSE(push(q, kFire, 1)) << "the head is still the same";
    EXPECT_EQ(order(q), (Order{"23/1", "10/0", "36/1", "23/0"}));
}

TEST(BsPyroRelayPlace, AFireKeepsTheOperatorsOrder)
{
    Queue q;
    push(q, kCont, 0);
    push(q, kLog, 1);
    EXPECT_FALSE(push(q, kFire, 0));
    EXPECT_EQ(order(q), (Order{"35/0", "36/0", "23/1"}));
}

TEST(BsPyroRelayPlace, AnyOtherCommandStaysWhereItIs)
{
    for (int cmd = 0; cmd < 256; cmd++) {
        if (cmd == kCont || cmd == kFire) continue;
        Queue q;
        push(q, kLog, 1);
        EXPECT_FALSE(push(q, (uint8_t)cmd, 0)) << cmd;
        EXPECT_EQ(q.at(1).cmd(), cmd);
    }
}

TEST(BsPyroRelayPlace, AnEmptyQueueAndALoneTestNeedNoPlacing)
{
    Queue q;
    EXPECT_FALSE(bs_pyro_relay::place(q));
    EXPECT_FALSE(push(q, kFire, 0)) << "the head is the command just pushed, and the queue was idle";
    EXPECT_EQ(order(q), (Order{"36/0"}));
}

TEST(BsPyroRelayPlace, WorksWhereTheRingWrapsAndWhenItIsFull)
{
    for (size_t first = 0; first < bs_uplink_queue::kDepth; first++) {
        Queue q;
        for (size_t i = 0; i < first; i++) { push(q, 1); q.pop(); }
        for (uint8_t i = 0; i < bs_uplink_queue::kDepth - 1; i++) push(q, kLog, i);
        EXPECT_TRUE(push(q, kFire, 3));
        EXPECT_EQ(order(q), (Order{"36/3", "23/0", "23/1", "23/2", "23/3", "23/4", "23/5", "23/6"})) << first;
    }
}

// ---- turns ----

TEST(BsPyroRelayTurns, ContinuityTestsAlternate)
{
    Queue q;
    push(q, kCont, 0, 100);
    push(q, kCont, 1, 200);
    push(q, kCont, 2, 300);
    std::vector<int> sent_to;
    for (int i = 0; i < 7; i++) {
        sent_to.push_back(q.head()->firstPayloadByte());
        transmit(q);
        bs_pyro_relay::takeTurns(q);
    }
    EXPECT_EQ(sent_to, (std::vector<int>{0, 1, 2, 0, 1, 2, 0}));
}

TEST(BsPyroRelayTurns, ANewOneGoesBeforeTheOthersRepeats)
{
    Queue q;
    push(q, kCont, 0, 100);
    for (int i = 0; i < 3; i++) { transmit(q); EXPECT_FALSE(bs_pyro_relay::takeTurns(q)); }
    EXPECT_TRUE(push(q, kCont, 1, 1'600));
    EXPECT_EQ(order(q), (Order{"35/1", "35/0"}));
}

TEST(BsPyroRelayTurns, AmongEqualsTheOldestGoesFirstAlsoWhenMillisStartsOver)
{
    Queue q;
    push(q, kCont, 0, UINT32_MAX - 50);
    push(q, kCont, 1, 40);   // 91 ms later
    EXPECT_EQ(q.head()->firstPayloadByte(), 0);
    transmit(q); bs_pyro_relay::takeTurns(q);
    transmit(q); bs_pyro_relay::takeTurns(q);
    EXPECT_EQ(q.head()->firstPayloadByte(), 0);
}

TEST(BsPyroRelayTurns, AFireNeverGivesItsTurnAway)
{
    Queue q;
    push(q, kFire, 0);
    EXPECT_FALSE(push(q, kCont, 1));
    for (int i = 0; i < kRetries; i++) {
        transmit(q);
        EXPECT_FALSE(bs_pyro_relay::takeTurns(q));
        EXPECT_EQ(q.head()->cmd(), kFire);
    }
}

TEST(BsPyroRelayTurns, OnlyTestsRightBehindEachOtherShare)
{
    for (uint8_t between : {(uint8_t)10, kFire, kLog}) {
        Queue q;
        push(q, kCont, 0);
        push(q, between, 0);
        // Not through place(): a continuity test would pass the log command.
        const uint8_t ch = 1;
        ASSERT_EQ(q.push(0xCA, 0, 1, 0, kCont, &ch, 1, kRetries, 0), PushResult::Queued);
        transmit(q);
        EXPECT_FALSE(bs_pyro_relay::takeTurns(q)) << (int)between;
        EXPECT_EQ(q.head()->firstPayloadByte(), 0);
    }
    Queue empty;
    EXPECT_FALSE(bs_pyro_relay::takeTurns(empty));
}

// ---- too old ----

TEST(BsPyroRelayAge, FindsTheTestThatWaitedTooLongAndNothingElse)
{
    using PyroTestAgePolicy::kRelayMaxAgeMs;
    Queue q;
    push(q, 10, 0, 0);
    push(q, kCont, 1, 1'000);
    push(q, kFire, 2, 2'000);
    EXPECT_EQ(bs_pyro_relay::firstTooOld(q, 1'000 + kRelayMaxAgeMs), q.size()) << "the limit itself is fine";
    EXPECT_EQ(bs_pyro_relay::firstTooOld(q, 1'001 + kRelayMaxAgeMs), 1u);
    q.removeAt(1);
    EXPECT_EQ(bs_pyro_relay::firstTooOld(q, 1'001 + kRelayMaxAgeMs), q.size());
    EXPECT_EQ(bs_pyro_relay::firstTooOld(q, 60'000), 1u);
    q.removeAt(1);
    EXPECT_EQ(bs_pyro_relay::firstTooOld(q, 60'000), q.size()) << "the channel change stays, however old";
    EXPECT_EQ(q.head()->cmd(), 10);
}

TEST(BsPyroRelayAge, OneWithNothingLeftToSendIsOverLikeAnyOther)
{
    Queue q;
    push(q, kFire, 0, 0);
    q.head()->retries_left = 0;
    EXPECT_EQ(bs_pyro_relay::firstTooOld(q, 60'000), q.size());
}

// ---- on the air: one transmission per `gap` ms, which is what a hopping rocket
// takes (500 ms), or a Base V3 with three of them in slots (about 1000 ms) ----

struct Sent { int n = 0; uint32_t first = 0, last = 0; };

struct Air
{
    explicit Air(uint32_t gap_ms) : gap(gap_ms) {}

    void push(uint8_t cmd, uint8_t ch) { ::push(q, cmd, ch, now); }

    void runUntil(uint32_t end)
    {
        for (; now < end; now++) {
            for (size_t i; (i = bs_pyro_relay::firstTooOld(q, now)) < q.size();) {
                if (q.at(i).sent == 0) refused.push_back(key(q.at(i)));
                q.removeAt(i);
            }
            while (q.head() && q.head()->retries_left == 0) q.pop();
            if (now % gap != 0 || !q.head()) continue;
            Sent& s = sent[key(*q.head())];
            if (s.n++ == 0) s.first = now;
            s.last = now;
            transmit(q);
            bs_pyro_relay::takeTurns(q);
        }
    }

    static int key(const Entry& e) { return e.cmd() * 100 + e.firstPayloadByte(); }

    Queue q;
    uint32_t gap;
    uint32_t now = 0;
    std::map<int, Sent> sent;
    std::vector<int> refused;
};

constexpr int kLogOn = 2301, kLogOff = 2300, kFire2 = 3602, kCont2 = 3502;

TEST(BsPyroRelayOnTheAir, AFireAtTheEndOfTheCountdownGoesOutInTheNextGap)
{
    for (uint32_t gap : {500u, 1000u}) {
        Air air(gap);
        air.now = 1;                 // just missed a gap
        air.push(kLog, 1);           // T-5
        air.runUntil(5'001);
        air.push(kFire, 2);          // T-0
        air.runUntil(20'000);
        EXPECT_TRUE(air.refused.empty()) << gap;
        EXPECT_LE(air.sent[kFire2].first, 5'001 + gap) << gap;
        EXPECT_GE(air.sent[kFire2].n, 3) << gap;
        EXPECT_LE(air.sent[kFire2].last, 5'001 + PyroTestAgePolicy::kRelayMaxAgeMs) << gap;
        EXPECT_EQ(air.sent[kLogOn].n, kRetries) << "the log command gets the rest of its turns " << gap;
    }
}

TEST(BsPyroRelayOnTheAir, TheTestAfterAFireGoesOutBeforeTheLogStops)
{
    for (uint32_t gap : {500u, 1000u}) {
        Air air(gap);
        air.now = 1;
        air.push(kLog, 0);           // T+5: the apps send both, one after the other
        air.push(kCont, 2);
        air.runUntil(20'000);
        EXPECT_TRUE(air.refused.empty()) << gap;
        EXPECT_LE(air.sent[kCont2].first, 1 + gap) << gap;
        EXPECT_GE(air.sent[kCont2].n, 3) << gap;
        EXPECT_EQ(air.sent[kLogOff].n, kRetries) << gap;
        EXPECT_GT(air.sent[kLogOff].first, air.sent[kCont2].last) << gap;
    }
}

TEST(BsPyroRelayOnTheAir, ATestDoesNotWaitForAHeartbeat)
{
    // Two of them a second apart cost a test most of its 3 s.
    for (uint8_t cmd : {kCont, kFire}) {
        Air air(1000);
        air.now = 1;
        air.push(kBeat, 0);
        air.push(cmd, 2);
        air.runUntil(20'000);
        EXPECT_TRUE(air.refused.empty());
        EXPECT_EQ(air.sent[cmd * 100 + 2].first, 1'000u);
        EXPECT_EQ(air.sent[cmd * 100 + 2].n, 3);
        EXPECT_EQ(air.sent[kBeat * 100].n, kRetries) << "it goes on afterwards";
    }
}

TEST(BsPyroRelayOnTheAir, FourChannelsTappedQuicklyAllGoOut)
{
    for (uint32_t between : {0u, 300u, 500u, 700u}) {
        Air air(500);
        air.now = 1;
        for (uint8_t ch = 0; ch < 4; ch++) {
            air.push(kCont, ch);
            air.runUntil(air.now + between);
        }
        air.runUntil(20'000);
        EXPECT_TRUE(air.refused.empty()) << between;
        for (uint8_t ch = 0; ch < 4; ch++)
            EXPECT_GE(air.sent[3500 + ch].n, 1) << "CH" << ch + 1 << ", " << between << " ms apart";
    }
}

TEST(BsPyroRelayOnTheAir, ATestBehindAChannelChangeIsRefusedRatherThanSentLate)
{
    Air air(500);
    air.now = 1;
    air.push(10, 0);
    air.push(kFire, 2);
    air.runUntil(20'000);
    EXPECT_EQ(air.sent[1000].n, kRetries);
    EXPECT_EQ(air.sent[kFire2].n, 0);
    EXPECT_EQ(air.refused, std::vector<int>{kFire2});
}

}  // namespace
