#include <gtest/gtest.h>

#include "TR_FlightLog_types.h"
#include "WireFormat.h"

#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

// Byte-for-byte regression guard on the BLE wire formats iOS depends on.
// Fixture files under fixtures/ble_wire_format/ are the source of truth;
// any change to the encoders must either match the fixtures exactly, or
// be accompanied by updated fixtures + an explicit format-version bump.

using tr_flightlog::FlightIndexEntry;
using tr_flightlog::FLGT_MAGIC;
namespace wire = tr_flightlog::wire_format;

namespace {

// Compile-time path to the fixtures directory, resolved from the test build
// via a CMake-supplied define (see tests_cpp/CMakeLists.txt).
#ifndef TR_FLIGHTLOG_FIXTURES_DIR
#error "TR_FLIGHTLOG_FIXTURES_DIR must be defined by the build"
#endif

std::vector<uint8_t> loadFixture(const char* name) {
    std::string path = TR_FLIGHTLOG_FIXTURES_DIR;
    path += "/";
    path += name;
    std::ifstream in(path, std::ios::binary);
    if (!in) return {};
    return std::vector<uint8_t>((std::istreambuf_iterator<char>(in)),
                                 std::istreambuf_iterator<char>());
}

FlightIndexEntry makeEntry(const char* filename, uint32_t size) {
    FlightIndexEntry e{};
    e.magic       = FLGT_MAGIC;
    std::strncpy(e.filename, filename, sizeof(e.filename) - 1);
    e.final_bytes = size;
    return e;
}

}  // namespace

// ================================================================
// cmd 2 — file list JSON
// ================================================================

TEST(WireFormatFileList, EmptyListMatchesFixture) {
    auto golden = loadFixture("cmd2_list_empty.json");
    ASSERT_FALSE(golden.empty());

    char out[64] = {};
    size_t n = wire::encodeFileListJson(nullptr, 0, out, sizeof(out));
    ASSERT_EQ(n, golden.size());
    EXPECT_EQ(0, std::memcmp(out, golden.data(), n));
}

TEST(WireFormatFileList, ThreeFilesMatchFixture) {
    auto golden = loadFixture("cmd2_list_3_files.json");
    ASSERT_FALSE(golden.empty());

    FlightIndexEntry entries[3] = {
        makeEntry("flight_001.bin",              1234),
        makeEntry("flight_002.bin",              999999),
        makeEntry("flight_20260422_143000.bin",  0),
    };
    char out[256] = {};
    size_t n = wire::encodeFileListJson(entries, 3, out, sizeof(out));
    ASSERT_EQ(n, golden.size())
        << "encoded: " << std::string(out, n) << "\n"
        << "golden:  " << std::string(reinterpret_cast<const char*>(golden.data()),
                                      golden.size());
    EXPECT_EQ(0, std::memcmp(out, golden.data(), n));
}

TEST(WireFormatFileList, RejectsUndersizedBuffer) {
    FlightIndexEntry e = makeEntry("f.bin", 1);
    char out[8] = {};
    EXPECT_EQ(wire::encodeFileListJson(&e, 1, out, sizeof(out)), 0u);
}

// #2210: an entry with a flight ID ends ,"fid":N} and one without is as it was
// (the three-file fixture above has none and did not change).
TEST(WireFormatFileList, FlightIdsMatchFixture) {
    auto golden = loadFixture("cmd2_list_flight_ids.json");
    ASSERT_FALSE(golden.empty());

    FlightIndexEntry entries[3] = {
        makeEntry("flight_20261230_101500.bin", 1234567),
        makeEntry("flight_recovered_41.bin",    4080),      // put back after a power loss: none
        makeEntry("flight_7.bin",               99),
    };
    entries[0].radio_flight_id = 42;
    entries[2].radio_flight_id = 65535;
    char out[256] = {};
    size_t n = wire::encodeFileListJson(entries, 3, out, sizeof(out));
    ASSERT_EQ(n, golden.size())
        << "encoded: " << std::string(out, n) << "\n"
        << "golden:  " << std::string(reinterpret_cast<const char*>(golden.data()),
                                      golden.size());
    EXPECT_EQ(0, std::memcmp(out, golden.data(), n));
}

TEST(WireFormatFileList, AFlightIdThatDoesNotFitIsNoList) {
    // Never a list cut short inside the key: 0, as for any buffer too small.
    FlightIndexEntry e = makeEntry("f.bin", 1);
    e.radio_flight_id = 65535;
    char out[64] = {};
    const size_t whole = wire::encodeFileListJson(&e, 1, out, sizeof(out));
    ASSERT_EQ(std::string(out, whole), "[{\"name\":\"f.bin\",\"size\":1,\"fid\":65535}]");
    for (size_t cap = 0; cap < whole; ++cap) {
        char small[64] = {};
        EXPECT_EQ(wire::encodeFileListJson(&e, 1, small, cap), 0u) << cap;
    }
}

// ================================================================
// cmd 4 — download chunk framing
// ================================================================

TEST(WireFormatFileChunk, FirstChunkMatchesFixture) {
    auto golden = loadFixture("cmd4_chunk_first.bin");
    ASSERT_FALSE(golden.empty());

    uint8_t data[16];
    for (size_t i = 0; i < sizeof(data); ++i) data[i] = static_cast<uint8_t>(i);
    uint8_t out[64] = {};
    size_t n = wire::encodeFileChunk(0, data, sizeof(data), false, out, sizeof(out));
    ASSERT_EQ(n, golden.size());
    EXPECT_EQ(0, std::memcmp(out, golden.data(), n));
}

TEST(WireFormatFileChunk, MidChunkMatchesFixture) {
    auto golden = loadFixture("cmd4_chunk_mid.bin");
    ASSERT_FALSE(golden.empty());

    const uint8_t data[] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x11, 0x22};
    uint8_t out[64] = {};
    size_t n = wire::encodeFileChunk(2048, data, sizeof(data), false, out, sizeof(out));
    ASSERT_EQ(n, golden.size());
    EXPECT_EQ(0, std::memcmp(out, golden.data(), n));
}

TEST(WireFormatFileChunk, EofFlagMatchesFixture) {
    auto golden = loadFixture("cmd4_chunk_last.bin");
    ASSERT_FALSE(golden.empty());

    const uint8_t data[] = {0xDE, 0xAD, 0xBE, 0xEF};
    uint8_t out[64] = {};
    size_t n = wire::encodeFileChunk(4096, data, sizeof(data), /*eof=*/true,
                                     out, sizeof(out));
    ASSERT_EQ(n, golden.size());
    EXPECT_EQ(0, std::memcmp(out, golden.data(), n));
}

TEST(WireFormatFileChunk, EmptyChunkStillEmitsHeader) {
    auto golden = loadFixture("cmd4_chunk_empty.bin");
    ASSERT_FALSE(golden.empty());

    uint8_t out[16] = {};
    size_t n = wire::encodeFileChunk(0, nullptr, 0, /*eof=*/true, out, sizeof(out));
    ASSERT_EQ(n, golden.size());
    EXPECT_EQ(0, std::memcmp(out, golden.data(), n));
}

TEST(WireFormatFileChunk, DecodeRoundTripRecoversFields) {
    const uint8_t data[] = {1, 2, 3, 4, 5};
    uint8_t pkt[32] = {};
    size_t n = wire::encodeFileChunk(1234, data, sizeof(data), true, pkt, sizeof(pkt));
    ASSERT_EQ(n, sizeof(data) + wire::CHUNK_HEADER_SIZE);

    uint32_t off = 0;
    uint16_t len = 0;
    bool eof = false;
    const uint8_t* data_ptr = nullptr;
    ASSERT_TRUE(wire::decodeFileChunk(pkt, n, off, len, eof, &data_ptr));
    EXPECT_EQ(off, 1234u);
    EXPECT_EQ(len, 5u);
    EXPECT_TRUE(eof);
    ASSERT_NE(data_ptr, nullptr);
    EXPECT_EQ(0, std::memcmp(data_ptr, data, sizeof(data)));
}

TEST(WireFormatFileChunk, DecodeRejectsShortPacket) {
    uint8_t pkt[3] = {};
    uint32_t off = 0; uint16_t len = 0; bool eof = false; const uint8_t* d = nullptr;
    EXPECT_FALSE(wire::decodeFileChunk(pkt, sizeof(pkt), off, len, eof, &d));
}

TEST(WireFormatFileChunk, EncodeRejectsOversizedLength) {
    // Length field is 16-bit; > 65535 must fail cleanly.
    std::vector<uint8_t> huge(70000);
    uint8_t out[8] = {};
    EXPECT_EQ(wire::encodeFileChunk(0, huge.data(), huge.size(), false, out, sizeof(out)),
              0u);
}

// ── #1144: the negotiated file-list page size ───────────────────────────────
//
// The page size was a flat 5 on the firmware and both apps with no reference
// to the link MTU. A five-entry page is ~271 B worst case; an ATT MTU of 185
// allows 182. #1284 stopped the over-MTU page being SENT, which turned a
// garbage-parse into no list at all for a phone with four or more flights.
// cmd 2 now carries an optional per_page the app derives from its own MTU,
// and the firmware clamps it to what actually fits.

TEST(FileListPageSize, TheWorstCaseEntryMatchesTheStructsOwnBounds) {
    // 9 + 27 + 9 + 10 + 1: the braces/keys, the longest legal filename
    // (FlightIndexEntry::filename is 28 B including the NUL), and a uint32
    // final_bytes at its widest.
    EXPECT_EQ(tr_flightlog::wire_format::kFileListEntryMaxBytes, 56u);

    // And it really is an upper bound: encode the widest entry the struct can
    // hold and check the encoder does not exceed it.
    tr_flightlog::FlightIndexEntry e{};
    std::memset(e.filename, 'x', sizeof(e.filename) - 1);
    e.filename[sizeof(e.filename) - 1] = '\0';
    e.final_bytes = 4294967295u;
    char buf[256];
    const size_t n = tr_flightlog::wire_format::encodeFileListJson(&e, 1, buf, sizeof(buf));
    ASSERT_GT(n, 0u);
    // n includes the two brackets; the entry itself is n - 2.
    EXPECT_LE(n - 2, tr_flightlog::wire_format::kFileListEntryMaxBytes);
}

TEST(FileListPageSize, AnEntryWithAFlightIdHasItsOwnWorstCase) {
    // #2210: ,"fid": is 7 and a uint16 at its widest 5 more.
    EXPECT_EQ(tr_flightlog::wire_format::kFileListFlightIdMaxBytes, 12u);
    EXPECT_EQ(tr_flightlog::wire_format::kFileListEntryWithIdMaxBytes, 68u);

    tr_flightlog::FlightIndexEntry e{};
    std::memset(e.filename, 'x', sizeof(e.filename) - 1);
    e.filename[sizeof(e.filename) - 1] = '\0';
    e.final_bytes = 4294967295u;
    e.radio_flight_id = 65535;
    char buf[256];
    const size_t n = tr_flightlog::wire_format::encodeFileListJson(&e, 1, buf, sizeof(buf));
    ASSERT_GT(n, 0u);
    EXPECT_LE(n - 2, tr_flightlog::wire_format::kFileListEntryWithIdMaxBytes);
    // And the narrower bound really is too small for it: a list whose entries
    // can have an ID must be sized with the wider one.
    EXPECT_GT(n - 2, tr_flightlog::wire_format::kFileListEntryMaxBytes);
}

TEST(FileListPageSize, APageOfEntriesWithFlightIdsFitsTheBudgetItWasComputedFor) {
    // The rocket's list (flightlogBuildFileListJson): whatever page size the
    // wider entry gives must encode within the budget with every entry at its
    // widest, or sendFileList refuses the page and the phone sees no flights.
    namespace wf = tr_flightlog::wire_format;
    tr_flightlog::FlightIndexEntry widest{};
    std::memset(widest.filename, 'x', sizeof(widest.filename) - 1);
    widest.final_bytes = 4294967295u;
    widest.radio_flight_id = 65535;
    static tr_flightlog::FlightIndexEntry entries[wf::kFileListMaxPerPage];
    for (auto& e : entries) e = widest;
    static char buf[wf::kFileListMaxPerPage * (wf::kFileListEntryWithIdMaxBytes + 1) + 2];
    for (size_t budget = 70; budget <= 1200; ++budget) {
        for (size_t asked : {size_t{0}, size_t{1}, size_t{5}, size_t{9}, size_t{16}, size_t{255}}) {
            const size_t n = wf::clampFileListPerPage(asked, budget, wf::kFileListEntryWithIdMaxBytes);
            ASSERT_GE(n, 1u);
            ASSERT_LE(n, wf::kFileListMaxPerPage);
            const size_t len = wf::encodeFileListJson(entries, n, buf, sizeof(buf));
            ASSERT_GT(len, 0u) << "budget " << budget << " asked " << asked;
            EXPECT_LE(len, budget) << "budget " << budget << " asked " << asked << " served " << n;
        }
    }
}

TEST(FileListPageSize, WhatTheFlightIdCostsAPage) {
    // An app sizes its request for entries without the key (56 B), so the
    // rocket may serve a shorter page than asked; both apps take the page they
    // are given (#1144). One entry fewer at the common MTUs, two at the widest.
    namespace wf = tr_flightlog::wire_format;
    struct { size_t mtu, was, now; } rows[] = {
        {185, 3, 2},    // the iPhone case of #1144
        {247, 4, 3},
        {517, 9, 7},
    };
    for (const auto& r : rows) {
        const size_t budget = r.mtu - 3;
        EXPECT_EQ(wf::fileListEntriesThatFit(budget), r.was) << r.mtu;
        EXPECT_EQ(wf::fileListEntriesThatFit(budget, wf::kFileListEntryWithIdMaxBytes), r.now) << r.mtu;
        // The app asks for what the narrower entry allows.
        EXPECT_EQ(wf::clampFileListPerPage(r.was, budget, wf::kFileListEntryWithIdMaxBytes), r.now) << r.mtu;
    }
    // An app that sends no per_page still gets five where five fit.
    EXPECT_EQ(wf::clampFileListPerPage(0, 1000, wf::kFileListEntryWithIdMaxBytes), wf::kFileListDefaultPerPage);
}

TEST(FileListPageSize, AnEntryCountAlwaysFitsTheBudgetItWasComputedFor) {
    // The property that matters: whatever fileListEntriesThatFit returns must
    // actually encode within the budget, or the caller's own maxNotifyBytes()
    // guard refuses the page and the operator sees no flights.
    for (size_t budget = 58; budget <= 600; ++budget) {
        const size_t n = tr_flightlog::wire_format::fileListEntriesThatFit(budget);
        ASSERT_GE(n, 1u) << "budget " << budget;
        const size_t worst =
            n * tr_flightlog::wire_format::kFileListEntryMaxBytes + (n - 1) + 2;
        EXPECT_LE(worst, budget) << "budget " << budget << " claimed " << n << " entries";
    }
}

TEST(FileListPageSize, TheReportedIphoneCaseNowFits) {
    // ATT MTU 185 -> maxNotifyBytes 182. Five entries is 281 B worst case and
    // was refused outright; three is 172 and fits.
    const size_t budget = 185 - 3;
    EXPECT_EQ(tr_flightlog::wire_format::fileListEntriesThatFit(budget), 3u);
    EXPECT_EQ(tr_flightlog::wire_format::clampFileListPerPage(0, budget), 3u);
    EXPECT_EQ(tr_flightlog::wire_format::clampFileListPerPage(5, budget), 3u);
}

TEST(FileListPageSize, AnAppThatSendsNoPerPageStillGetsTheHistoricalFive) {
    // Every shipped app sends only [cmd][page]. Their behaviour must not
    // change on a link that can carry five entries — this is the whole reason
    // the byte is optional rather than required.
    const size_t roomy = 1000;
    EXPECT_EQ(tr_flightlog::wire_format::clampFileListPerPage(0, roomy),
              tr_flightlog::wire_format::kFileListDefaultPerPage);
}

TEST(FileListPageSize, AnAbsurdRequestIsBoundedRatherThanTrusted) {
    // The app knows its MTU; only this side knows the entry width. A request
    // of 255 must not become a 14 KB page or a buffer overrun.
    const size_t roomy = 100000;
    EXPECT_EQ(tr_flightlog::wire_format::clampFileListPerPage(255, roomy),
              tr_flightlog::wire_format::kFileListMaxPerPage);
}

TEST(FileListPageSize, ATinyMtuYieldsOneEntryNotZero) {
    // Returning 0 would turn "this link cannot carry a page" into "you have no
    // flights", which is the silent-empty failure this issue exists to remove.
    // One entry is refused loudly by sendFileList's own guard instead.
    EXPECT_EQ(tr_flightlog::wire_format::fileListEntriesThatFit(20), 1u);
    EXPECT_EQ(tr_flightlog::wire_format::clampFileListPerPage(5, 20), 1u);
}

