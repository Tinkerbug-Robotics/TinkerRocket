// Which board a rocket number is (base_station/main/bs_board_id.h): what the
// base station relays as "rui" after each beacon and each frame-counter
// restart, and what the duplicate check (bs_dup_detect.h) now compares.

#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>

#include "RocketComputerTypes.h"
#include "bs_board_id.h"
#include "bs_dup_detect.h"

namespace {

const uint8_t kBoardA[bs_board_id::kUidBytes] = {0xA1, 0xB2, 0xC3, 0xD4};
const uint8_t kBoardB[bs_board_id::kUidBytes] = {0x0F, 0x00, 0x9E, 0x01};

// One rocket number in the base station's tracker, as main.cpp drives it: a
// beacon goes through the duplicate check first, then sets the board.
struct Rid
{
    bs_board_id::State   board;
    bs_dup_detect::State dup;
    int32_t              last_seq = -1;
    uint32_t             last_ms  = 0;

    bs_dup_detect::Edge beacon(const char* name, const uint8_t* uid)
    {
        char ident[bs_board_id::kIdentLen];
        bs_board_id::beaconIdent(name, uid != nullptr, uid, ident);
        const bs_dup_detect::Edge e = bs_dup_detect::onBeacon(dup, board.ident, ident);
        bs_board_id::onBeacon(board, name, uid != nullptr, uid);
        return e;
    }

    // A telemetry frame at now_ms (the rocket sends two a second).
    bs_dup_detect::Edge frame(uint16_t seq, uint32_t now_ms, uint8_t state = READY)
    {
        const LoraSeqGap gap = loraClassifySeqGap(last_seq, seq, now_ms - last_ms, 500);
        const bs_dup_detect::Edge e = bs_dup_detect::onTelemetry(dup, last_seq, seq, state);
        if (gap.restart) bs_board_id::onSeqRestart(board);
        last_seq = (int32_t)seq;
        last_ms  = now_ms;
        return e;
    }

    const char* rui() const { return bs_board_id::relayed(board); }
};

}  // namespace

// The ID is printed as the out computer prints its "uid": the apps hold that
// string as the board's key in My Devices.
TEST(BsBoardId, TheIdIsTheBoardsUidString)
{
    char hex[bs_board_id::kHexLen];
    bs_board_id::formatHex(kBoardA, hex);
    EXPECT_STREQ(hex, "a1b2c3d4");
    bs_board_id::formatHex(kBoardB, hex);
    EXPECT_STREQ(hex, "0f009e01");   // leading zeros and zero bytes kept
}

// Before any beacon the base station cannot say which board it hears, and
// says so: "" is not "no key".
TEST(BsBoardId, NotKnownBeforeTheFirstBeacon)
{
    Rid r;
    ASSERT_NE(r.rui(), nullptr);
    EXPECT_STREQ(r.rui(), "");
    r.frame(10, 1000);
    r.frame(11, 1500);
    EXPECT_STREQ(r.rui(), "");
}

TEST(BsBoardId, ABeaconWithAnIdMakesItKnownOnEveryFrameAfter)
{
    Rid r;
    r.frame(10, 1000);
    r.beacon("TinkerRocket", kBoardA);
    EXPECT_STREQ(r.rui(), "a1b2c3d4");
    // Frames lost, a long outage (10 s and more), the counter wrapping: the
    // same board went on counting.
    r.frame(11, 1500);
    r.frame(15, 3500);
    r.frame(900, 600000);
    EXPECT_STREQ(r.rui(), "a1b2c3d4");
    Rid w;
    w.beacon("TinkerRocket", kBoardA);
    w.frame(65534, 1000);
    w.frame(1, 2500);   // 65534, 65535, 0, 1
    EXPECT_STREQ(w.rui(), "a1b2c3d4");
}

// An older rocket's beacon has no ID: the key is left out and the apps go by
// the name, as they did.
TEST(BsBoardId, ABeaconWithoutAnIdLeavesTheKeyOut)
{
    Rid r;
    r.beacon("Atlas", nullptr);
    EXPECT_EQ(r.rui(), nullptr);
    r.frame(1, 500);
    EXPECT_EQ(r.rui(), nullptr);
    // The board is updated and beacons its ID from then on.
    r.beacon("Atlas", kBoardA);
    EXPECT_STREQ(r.rui(), "a1b2c3d4");
    // And an older board taking the number over takes the ID away again.
    r.beacon("Atlas", nullptr);
    EXPECT_EQ(r.rui(), nullptr);
}

// The swap: board A switched off, board B on, same rocket number. B counts
// from 0, the base station sees the counter start over and stops vouching for
// A; B's first beacon names it. Before this the relayed name stayed A's until
// that beacon and B's first frames were read as A's.
TEST(BsBoardId, AnotherBoardSwitchedOnInItsPlaceIsNotReadAsTheFirst)
{
    Rid r;
    r.beacon("TinkerRocket", kBoardA);
    for (uint16_t s = 0; s < 40; s++) r.frame(s, 1000 + 500u * s);
    EXPECT_STREQ(r.rui(), "a1b2c3d4");

    r.frame(0, 30000);                 // B's first frame, 9 s later
    EXPECT_STREQ(r.rui(), "");         // not A, not yet B
    r.frame(1, 30500);
    EXPECT_STREQ(r.rui(), "");
    r.beacon("TinkerRocket", kBoardB);
    EXPECT_STREQ(r.rui(), "0f009e01");
    r.frame(2, 31000);
    EXPECT_STREQ(r.rui(), "0f009e01");
    EXPECT_FALSE(r.dup.flagged);       // one change of board is a swap, not two rockets
}

// The same board restarting reads "not known" for the same seconds, then
// itself again.
TEST(BsBoardId, ARestartReadsNotKnownUntilItsNextBeacon)
{
    Rid r;
    r.beacon("Atlas", kBoardA);
    r.frame(500, 1000);
    r.frame(0, 9000);
    EXPECT_STREQ(r.rui(), "");
    r.beacon("Atlas", kBoardA);
    EXPECT_STREQ(r.rui(), "a1b2c3d4");
    EXPECT_FALSE(r.dup.flagged);
}

// An older rocket's restart: "not known" too, so the apps do not go by a name
// that may be the last board's, then the name again once it beacons.
TEST(BsBoardId, ARestartTakesTheNoIdStateBackToo)
{
    Rid r;
    r.beacon("Atlas", nullptr);
    r.frame(500, 1000);
    EXPECT_EQ(r.rui(), nullptr);
    r.frame(0, 9000);
    EXPECT_STREQ(r.rui(), "");
    r.beacon("Atlas", nullptr);
    EXPECT_EQ(r.rui(), nullptr);
}

// The limit that is left: the new board's first heard frame has a count the
// old board's could have reached by then, so nothing says a board changed
// until the new beacon. Only when the old board had sent fewer frames than the
// new one has by then.
TEST(BsBoardId, ASwapTheCounterCannotShowWaitsForTheBeacon)
{
    Rid r;
    r.beacon("TinkerRocket", kBoardA);
    r.frame(0, 1000);
    r.frame(1, 1500);                  // A switched off after two frames
    r.frame(9, 12000);                 // B, on for a while before it is heard
    EXPECT_STREQ(r.rui(), "a1b2c3d4");
    r.beacon("TinkerRocket", kBoardB);
    EXPECT_STREQ(r.rui(), "0f009e01");
}

// ── What the duplicate check compares ───────────────────────────────────────

// An older rocket's identity is its name, so the check is what it was.
TEST(BsBoardId, AnOlderRocketsIdentityIsItsName)
{
    char ident[bs_board_id::kIdentLen];
    bs_board_id::beaconIdent("Atlas", false, nullptr, ident);
    EXPECT_STREQ(ident, "Atlas");
    const char longest[] = "TwentyThreeCharacters!!";
    ASSERT_EQ(strlen(longest), 23u);
    bs_board_id::beaconIdent(longest, false, nullptr, ident);
    EXPECT_STREQ(ident, longest);
}

// A rocket named like an ID is not the board with that ID.
TEST(BsBoardId, ANameThatLooksLikeAnIdIsNotOne)
{
    char by_id[bs_board_id::kIdentLen];
    char by_name[bs_board_id::kIdentLen];
    bs_board_id::beaconIdent("Atlas", true, kBoardA, by_id);
    bs_board_id::beaconIdent("a1b2c3d4", false, nullptr, by_name);
    EXPECT_STRNE(by_id, by_name);
    EXPECT_EQ(by_id[0], bs_board_id::kIdentUidMark);
    EXPECT_STREQ(by_id + 1, "a1b2c3d4");
}

// Two boards with ONE name on one rocket number (both "TinkerRocket" after a
// skipped setup), both switched on. Their names never differ, so the name rule
// could not see them; their IDs alternate, and the flag rises on the second
// change, as it does for two names.
TEST(BsBoardId, TwoBoardsWithOneNameAreFlaggedByTheirIds)
{
    Rid r;
    EXPECT_EQ(r.beacon("TinkerRocket", kBoardA), bs_dup_detect::Edge::None);
    EXPECT_EQ(r.beacon("TinkerRocket", kBoardB), bs_dup_detect::Edge::None);   // could be a swap
    EXPECT_EQ(r.beacon("TinkerRocket", kBoardA), bs_dup_detect::Edge::Set);
    EXPECT_TRUE(r.dup.flagged);
    EXPECT_EQ(r.dup.reasons & bs_dup_detect::kReasonNames, bs_dup_detect::kReasonNames);
}

// Before this, the same pair by their names alone: never a change.
TEST(BsBoardId, TheSamePairWithoutIdsWasInvisibleToTheNameRule)
{
    Rid r;
    for (int i = 0; i < 6; i++) EXPECT_EQ(r.beacon("TinkerRocket", nullptr), bs_dup_detect::Edge::None);
    EXPECT_FALSE(r.dup.flagged);
}

// One board renamed is one board: its ID did not change, so a rename, and a
// second rename soon after, is no sign of two rockets.
TEST(BsBoardId, ARenameIsNotAChangeOfBoard)
{
    Rid r;
    r.beacon("Atlas", kBoardA);
    EXPECT_EQ(r.beacon("Atlas II", kBoardA), bs_dup_detect::Edge::None);
    EXPECT_EQ(r.beacon("Atlas III", kBoardA), bs_dup_detect::Edge::None);
    EXPECT_FALSE(r.dup.flagged);
    EXPECT_STREQ(r.rui(), "a1b2c3d4");
}

// Both boards on, heard in turn: every switch back to the lower counter is a
// restart to the base station, so between beacons it relays "not known" and
// not whichever board beaconed last.
TEST(BsBoardId, TwoBoardsOnTheAirReadNotKnownBetweenTheirBeacons)
{
    Rid r;
    r.beacon("TinkerRocket", kBoardA);
    r.frame(4000, 1000);               // A, on for a long time
    EXPECT_STREQ(r.rui(), "a1b2c3d4");
    r.frame(3, 1250);                  // B, just switched on
    EXPECT_STREQ(r.rui(), "");
    r.frame(4001, 1500);               // A again
    EXPECT_STREQ(r.rui(), "");
    r.beacon("TinkerRocket", kBoardB);
    EXPECT_STREQ(r.rui(), "0f009e01");
    r.frame(4, 1750);                  // B's next frame: a restart again, after A's
    EXPECT_STREQ(r.rui(), "");
}

// The limit that is left while both are on and the flag is not up yet: a
// frame carries no ID of its own, so one that continues the counter of the
// frame before it is relayed under the last beacon's board, whoever sent that
// beacon. Here A's frame goes out as B's.
TEST(BsBoardId, AFrameBetweenBeaconsIsReadAsTheLastBeaconsBoard)
{
    Rid r;
    r.beacon("TinkerRocket", kBoardA);
    r.frame(4000, 1000);               // A
    r.frame(4001, 1500);               // A (B's frame in between was lost)
    r.beacon("TinkerRocket", kBoardB);
    r.frame(4002, 2000);               // A, right after B's beacon
    EXPECT_STREQ(r.rui(), "0f009e01");
}

// A frame-counter restart does not make the next beacon a "first" one for the
// duplicate check: it still compares beacon with beacon.
TEST(BsBoardId, ARestartDoesNotHideAChangeOfBoardFromTheCheck)
{
    Rid r;
    r.beacon("TinkerRocket", kBoardA);
    r.frame(4000, 1000);
    r.frame(3, 1250);
    EXPECT_EQ(r.beacon("TinkerRocket", kBoardB), bs_dup_detect::Edge::None);
    r.frame(4001, 1500);
    EXPECT_EQ(r.beacon("TinkerRocket", kBoardA), bs_dup_detect::Edge::Set);
}
