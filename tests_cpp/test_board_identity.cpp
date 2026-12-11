// #773 step 2: board identity that survives a reflash.
//
// The point of the feature is that "what this board IS" and "what this image
// was BUILT FOR" are different questions, and a disagreement between them is
// the signal. These pin the normalising, the comparison and the wire encoding
// that carries the first answer across the FC->OC link.

#include <gtest/gtest.h>
#include <BoardIdentity.h>
#include <string>

using namespace board_identity;

static std::string norm(const char* in) {
    char out[kMaxRev + 1];
    normalizeRev(in, out, sizeof(out));
    return std::string(out);
}

TEST(BoardIdentity, NormalisesTheCompileTimeConstantsThisRepoActuallyUses) {
    // These are the literal TR_BOARD_REV_STR values in flight_computer/config.h.
    EXPECT_EQ(norm("V10"), "V10");
    EXPECT_EQ(norm("V9"), "V9");
    EXPECT_EQ(norm("M1 (rocket-computer-mini)"), "M1");
    // ...and the one every V9 image built before #1593 still reports.
    EXPECT_EQ(norm("V9/V10"), "V9");
    EXPECT_EQ(norm("V8"), "V8");
    EXPECT_EQ(norm("V7"), "V7");
}

TEST(BoardIdentity, V9SlashV10ReducingToV9IsDeliberate) {
    // Images built before #1593 said "V9/V10" because the two shared one
    // image. They no longer do: that image drives the V9's arm pin and cannot
    // arm a V10. A board provisioned as V10 running one therefore DISAGREES,
    // which is the answer that matters, not a bug to paper over.
    EXPECT_FALSE(revsMatch("V9/V10", "V10"));
    EXPECT_TRUE(revsMatch("V9/V10", "v9"));
}

TEST(BoardIdentity, V10HasItsOwnImageNow) {
    // #1593: TR_BOARD_V10 builds name their board "V10".
    EXPECT_TRUE(revsMatch("V10", "v10"));
    EXPECT_FALSE(revsMatch("V10", "V9"));
    EXPECT_FALSE(revsMatch("V10", "V1"));
    EXPECT_EQ(board_identity::encodeRevCode("V10", true), 0x9A);
}

TEST(BoardIdentity, CaseAndPunctuationDoNotMatter) {
    EXPECT_TRUE(revsMatch("v9", "V9"));
    EXPECT_TRUE(revsMatch(" V9 ", "v9"));
    EXPECT_TRUE(revsMatch("V9-rev-b", "v9"));
}

TEST(BoardIdentity, UnprovisionedNeverReadsAsAgreement) {
    // The whole feature fails safe on this: an empty side must never match.
    EXPECT_FALSE(revsMatch("", "V9"));
    EXPECT_FALSE(revsMatch("V9", ""));
    EXPECT_FALSE(revsMatch("", ""));
    EXPECT_FALSE(revsMatch(nullptr, "V9"));
    EXPECT_FALSE(revsMatch("V9", nullptr));
    EXPECT_FALSE(revsMatch("---", "V9"));   // nothing usable in it
}

TEST(BoardIdentity, DifferentBoardsDoNotMatch) {
    EXPECT_FALSE(revsMatch("V8", "V9"));
    EXPECT_FALSE(revsMatch("M1", "V9"));
    EXPECT_FALSE(revsMatch("V1", "V10"));   // not a prefix comparison
}

TEST(BoardIdentity, PayloadRoundTrips) {
    char buf[64], ver[40], rev[kMaxRev + 1];
    const size_t n = encodePayload("537dc3ff-dirty-v9+20260909-1835", "v9", buf, sizeof(buf));
    decodePayload(buf, n, ver, sizeof(ver), rev, sizeof(rev));
    EXPECT_STREQ(ver, "537dc3ff-dirty-v9+20260909-1835");
    EXPECT_STREQ(rev, "V9");
}

TEST(BoardIdentity, AnOldFcSendsNoRevisionAndThatReadsAsUnprovisioned) {
    // Pre-#773 the payload was a bare version string. A new OC must read that
    // as "not provisioned", never as a match against anything.
    const char* legacy = "537dc3ff-dirty-v9+20260909-1835";
    char ver[40], rev[kMaxRev + 1];
    decodePayload(legacy, strlen(legacy), ver, sizeof(ver), rev, sizeof(rev));
    EXPECT_STREQ(ver, "537dc3ff-dirty-v9+20260909-1835");
    EXPECT_STREQ(rev, "");
    EXPECT_FALSE(revsMatch(rev, "V9"));
}

TEST(BoardIdentity, AnOldOcReadingANewPayloadStillGetsTheVersion) {
    // The old OC does a bounded memcpy into a zeroed buffer and uses it as a
    // C string, so it stops at the NUL and never sees the revision. Simulate
    // exactly that.
    char buf[64];
    const size_t n = encodePayload("abc123-v9+1", "V9", buf, sizeof(buf));
    ASSERT_GT(n, strlen("abc123-v9+1"));
    char old_side[40] = {0};
    memcpy(old_side, buf, (n < sizeof(old_side) - 1) ? n : sizeof(old_side) - 1);
    EXPECT_STREQ(old_side, "abc123-v9+1");
}

TEST(BoardIdentity, ATrailingNulPaddedRevisionIsTrimmed) {
    // A fixed-size sender may NUL-pad the tail; the decode must not carry that
    // padding into the string.
    char buf[64] = {0};
    memcpy(buf, "abc-v9+1", 8);
    buf[8] = '\0';
    memcpy(buf + 9, "V9", 2);
    char ver[40], rev[kMaxRev + 1];
    decodePayload(buf, 32, ver, sizeof(ver), rev, sizeof(rev));
    EXPECT_STREQ(ver, "abc-v9+1");
    EXPECT_STREQ(rev, "V9");
}

TEST(BoardIdentity, EncodeTruncatesRatherThanOverruns) {
    char tiny[8];
    const size_t n = encodePayload("a-very-long-version-string", "V9", tiny, sizeof(tiny));
    EXPECT_LE(n, sizeof(tiny));
    EXPECT_EQ(tiny[sizeof(tiny) - 1], '\0');
}

// --- Phase 3: whether the running image has confirmed itself ----------------
//
// The fourth field (docs/plans/rocket-firmware-bundle.md). The apps wait for
// it after an update instead of a fixed time, so a reader that predates it
// must still read the first three fields exactly as before, and a payload
// without it must read as "the FC does not say", never as confirmed.

static std::string bytes(const char* buf, size_t n) { return std::string(buf, n); }

TEST(BoardIdentity, TheConfirmedFlagRidesAfterTheReceiver) {
    char buf[64], ver[40], rev[kMaxRev + 1], gnss[16];
    const size_t n = encodePayload("c0ffee12-v10+20261211-1201", "V10", buf, sizeof(buf),
                                   "mosaic-G5", '1');
    EXPECT_EQ(bytes(buf, n), std::string("c0ffee12-v10+20261211-1201\0V10\0mosaic-G5\0" "1", 42));
    EXPECT_EQ(decodeOtaState(buf, n), OtaState::Confirmed);
    // What every OC before it reads: unchanged.
    decodePayload(buf, n, ver, sizeof(ver), rev, sizeof(rev));
    decodeGnss(buf, n, gnss, sizeof(gnss));
    EXPECT_STREQ(ver, "c0ffee12-v10+20261211-1201");
    EXPECT_STREQ(rev, "V10");
    EXPECT_STREQ(gnss, "mosaic-G5");
}

TEST(BoardIdentity, APendingImageWithNoReceiverKeepsTheThirdFieldEmpty) {
    char buf[64], rev[kMaxRev + 1], ver[40], gnss[16];
    const size_t n = encodePayload("abc-v9+1", "", buf, sizeof(buf), "", '0');
    EXPECT_EQ(bytes(buf, n), std::string("abc-v9+1\0\0\0" "0", 12));
    EXPECT_EQ(decodeOtaState(buf, n), OtaState::Pending);
    decodePayload(buf, n, ver, sizeof(ver), rev, sizeof(rev));
    decodeGnss(buf, n, gnss, sizeof(gnss));
    EXPECT_STREQ(rev, "");    // unprovisioned, not "0"
    EXPECT_STREQ(gnss, "");   // no receiver, not "0"
}

TEST(BoardIdentity, WithoutTheFlagThePayloadIsByteForByteTheOldOne) {
    char a[64], b[64];
    const size_t na = encodePayload("abc-v9+1", "V9", a, sizeof(a), "u-blox");
    const size_t nb = encodePayload("abc-v9+1", "V9", b, sizeof(b), "u-blox", 'x');
    EXPECT_EQ(bytes(a, na), std::string("abc-v9+1\0V9\0u-blox", 18));
    EXPECT_EQ(bytes(b, nb), bytes(a, na));   // not '0' or '1': no fourth field
    const size_t nc = encodePayload("abc-v9+1", "V9", a, sizeof(a));
    EXPECT_EQ(bytes(a, nc), std::string("abc-v9+1\0V9", 11));
}

TEST(BoardIdentity, AnFcThatDoesNotSayIsUnknownNeverConfirmed) {
    char buf[64];
    size_t n = encodePayload("abc-v9+1", "V9", buf, sizeof(buf), "u-blox");
    EXPECT_EQ(decodeOtaState(buf, n), OtaState::Unknown);
    n = encodePayload("abc-v9+1", "V9", buf, sizeof(buf));
    EXPECT_EQ(decodeOtaState(buf, n), OtaState::Unknown);
    const char* legacy = "abc-v9+1";
    EXPECT_EQ(decodeOtaState(legacy, strlen(legacy)), OtaState::Unknown);
    EXPECT_EQ(decodeOtaState(nullptr, 0), OtaState::Unknown);
}

TEST(BoardIdentity, OnlyASingleZeroOrOneIsAFlag) {
    const char longer[] = "v\0V9\0\0" "10";   // two characters
    EXPECT_EQ(decodeOtaState(longer, sizeof(longer) - 1), OtaState::Unknown);
    const char other[] = "v\0V9\0\0" "y";
    EXPECT_EQ(decodeOtaState(other, sizeof(other) - 1), OtaState::Unknown);
    const char empty[] = "v\0V9\0\0";        // a fourth field with nothing in it
    EXPECT_EQ(decodeOtaState(empty, sizeof(empty)), OtaState::Unknown);
}

TEST(BoardIdentity, NulPaddingAfterTheFlagIsIgnored) {
    char buf[32] = {0};
    const size_t n = encodePayload("v", "V9", buf, sizeof(buf), "LC86G", '1');
    ASSERT_LT(n, sizeof(buf));
    EXPECT_EQ(decodeOtaState(buf, sizeof(buf)), OtaState::Confirmed);
}

TEST(BoardIdentity, TheFlagIsWrittenWholeOrNotAtAll) {
    // "abc\0V9\0u-blox" is 13 bytes; the flag needs two more.
    char buf[14];
    size_t n = encodePayload("abc", "V9", buf, sizeof(buf), "u-blox", '1');
    EXPECT_EQ(bytes(buf, n), std::string("abc\0V9\0u-blox", 13));
    EXPECT_EQ(decodeOtaState(buf, n), OtaState::Unknown);
    // A receiver name that does not fit is dropped; the flag still goes.
    char small[12];
    n = encodePayload("abc", "V9", small, sizeof(small), "mosaic-G5", '0');
    EXPECT_EQ(bytes(small, n), std::string("abc\0V9\0\0" "0", 9));
    EXPECT_EQ(decodeOtaState(small, n), OtaState::Pending);
}

TEST(BoardIdentity, ACorruptNvsValueCannotBecomeAnUnboundedString) {
    // The cap is why kMaxRev exists: garbage in NVS must not reach the wire.
    std::string junk(200, 'X');
    char out[kMaxRev + 1];
    const size_t n = normalizeRev(junk.c_str(), out, sizeof(out));
    EXPECT_EQ(n, kMaxRev);
    EXPECT_EQ(strlen(out), kMaxRev);
}

// --- #413: the one-byte revision code for the flight log --------------------
//
// The log had no way to say which board produced it — fw_git_sha is seven
// characters of SHA and nothing else — so Data_Analysis could not tell a V7
// log from a V9 one. One byte was all the headroom FlightSettingsData had
// against MAX_PAYLOAD, hence a code rather than a string.

TEST(BoardIdentity, RevCodeRoundTripsEveryShippedBoard) {
    char out[24];
    struct { const char* rev; uint8_t want; } cases[] = {
        {"V5", 0x15}, {"V7", 0x17}, {"V8", 0x18}, {"V9", 0x19}, {"V10", 0x1A},
        {"M1", 0x21}, {"B1", 0x31},
    };
    for (const auto& c : cases) {
        const uint8_t code = board_identity::encodeRevCode(c.rev, false);
        EXPECT_EQ(code, c.want) << c.rev;
        board_identity::revCodeToString(code, out, sizeof(out));
        EXPECT_STREQ(out, c.rev);
    }
}

TEST(BoardIdentity, TheAssertedBitSurvivesAndIsVisible) {
    // #773's whole point: the image's idea of its own board is circular, so a
    // log that mixed the two silently would be worse than one carrying
    // neither. The byte has to say which question it answered.
    char out[24];
    const uint8_t provisioned = board_identity::encodeRevCode("V9", false);
    const uint8_t asserted = board_identity::encodeRevCode("V9", true);
    EXPECT_NE(provisioned, asserted);
    EXPECT_EQ(asserted & 0x7F, provisioned);
    EXPECT_TRUE(asserted & board_identity::kRevAsserted);
    board_identity::revCodeToString(asserted, out, sizeof(out));
    EXPECT_STREQ(out, "V9 (asserted)");
}

TEST(BoardIdentity, TheBuildFlagStringsUsedByTheFirmwareEncode) {
    // The FC passes TR_BOARD_REV_STR straight in, and some are prose:
    // "M1 (rocket-computer-mini)", and "V9/V10" before #1593. normalizeRev cuts
    // at the first non-alphanumeric, so both reduce to a token. "V9/V10"
    // reducing to V9 is deliberate: that image cannot arm a V10, so a V10
    // board provisioned as "V10" is a real mismatch and must not be hidden.
    char out[24];
    EXPECT_EQ(board_identity::encodeRevCode("V9/V10", true), 0x99);
    board_identity::revCodeToString(
        board_identity::encodeRevCode("M1 (rocket-computer-mini)", true),
        out, sizeof(out));
    EXPECT_STREQ(out, "M1 (asserted)");
}

TEST(BoardIdentity, UnrepresentableRevisionsBecomeUnknownNotAWrongGuess) {
    // A code that cannot be trusted must read as absent. Every one of these
    // would be worse as a plausible-looking wrong board than as "unknown".
    for (const char* bad : {"", "V", "9", "X9", "V0", "V16", "V1A",
                            (const char*)nullptr}) {
        EXPECT_EQ(board_identity::encodeRevCode(bad, false),
                  board_identity::kRevUnknown) << (bad ? bad : "(null)");
    }
    char out[24];
    board_identity::revCodeToString(board_identity::kRevUnknown, out, sizeof(out));
    EXPECT_STREQ(out, "unknown");
    // A pre-v9 log decodes as a zeroed byte, and that is exactly right: the
    // field was never recorded, which is not the same as a board with no name.
    board_identity::revCodeToString(0x00, out, sizeof(out));
    EXPECT_STREQ(out, "unknown");
}

TEST(BoardIdentity, ANibbleOverflowIsRefusedRatherThanWrapped) {
    // V16 does not fit four bits. Wrapping it would report V0, or worse, V1.
    EXPECT_EQ(board_identity::encodeRevCode("V16", false),
              board_identity::kRevUnknown);
    // V15 is the last one that fits, and must still work.
    char out[24];
    const uint8_t code = board_identity::encodeRevCode("V15", false);
    EXPECT_NE(code, board_identity::kRevUnknown);
    board_identity::revCodeToString(code, out, sizeof(out));
    EXPECT_STREQ(out, "V15");
}
