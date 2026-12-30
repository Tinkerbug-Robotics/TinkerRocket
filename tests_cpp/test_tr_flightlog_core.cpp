#include <gtest/gtest.h>

#include "BlockStateBitmap.h"
#include "FlightIndex.h"
#include "NvsBitmapStore.h"
#include "TR_FlightLog.h"
#include "TR_NandBackend_esp.h"
#include "fakes/fake_nand_backend.h"
#include "fakes/memory_bitmap_store.h"

#include <atomic>
#include <cstdlib>
#include <string>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>

using tr_flightlog::BLOCK_ALLOCATED;
using tr_flightlog::BLOCK_BAD;
using tr_flightlog::BLOCK_FREE;
using tr_flightlog::BlockStateBitmap;
using tr_flightlog::FlightIndex;
using tr_flightlog::FlightIndexEntry;
using tr_flightlog::FLGT_MAGIC;
using tr_flightlog::FPAG_MAGIC;
using tr_flightlog::PageHeader;
using tr_flightlog::NAND_BLOCK_COUNT_MAX;
using tr_flightlog::NAND_PAGE_SIZE_MAX;
using tr_flightlog::Status;
using tr_flightlog::TR_FlightLog;
using tr_flightlog_test::MemoryBitmapStore;

namespace {

// ---------------------------------------------------------------------------
// #671: geometry is runtime. The WHOLE suite runs at one of three chip
// geometries selected by the TR_TEST_NAND_GEOMETRY env var; CMake registers
// the same binary three times (legacy / gd2g / gd1g) so every behaviour is
// exercised at 4096/64/2048 (F35SQB004G, the pre-#671 byte-identical case),
// 2048/64/2048 (GD5F2GQ5UE, V9) and 2048/64/1024 (GD5F1GQ5UE, mini).
// The old compile-time component constants are shadowed with runtime values
// of the SAME NAMES so the file's arithmetic follows the selected geometry;
// compile-time contexts (array sizes) use the *_MAX constants instead.
// ---------------------------------------------------------------------------
struct TestGeo { uint32_t page, ppb, blocks; const char* name; };
inline TestGeo testGeoFromEnv() {
    const char* g = std::getenv("TR_TEST_NAND_GEOMETRY");
    if (g && std::string(g) == "gd2g") return {2048, 64, 2048, "GD5F2GQ5UE"};
    if (g && std::string(g) == "gd1g") return {2048, 64, 1024, "GD5F1GQ5UE"};
    return {4096, 64, 2048, "legacy/F35SQB004G"};
}
const TestGeo G = testGeoFromEnv();
const uint32_t NAND_PAGE_SIZE     = G.page;
const uint32_t NAND_PAGES_PER_BLK = G.ppb;
const uint32_t NAND_BLOCK_COUNT   = G.blocks;

// Every `FakeNandBackend nand;` below gets the selected geometry.
struct FakeNandBackend : tr_flightlog_test::FakeNandBackend {
    FakeNandBackend() : tr_flightlog_test::FakeNandBackend(G.page, G.ppb, G.blocks) {}
};

// Helper: build a filled-in FlightIndexEntry for tests.
FlightIndexEntry makeEntry(uint32_t id, const char* filename,
                           uint16_t start_block, uint16_t n_blocks,
                           uint32_t final_bytes) {
    FlightIndexEntry e{};
    e.magic       = FLGT_MAGIC;
    e.flight_id   = id;
    std::strncpy(e.filename, filename, sizeof(e.filename) - 1);
    e.start_block = start_block;
    e.n_blocks    = n_blocks;
    e.final_bytes = final_bytes;
    e.crc16       = 0;  // per-entry CRC not used by FlightIndex dual-copy
    return e;
}

// Match the derived Config metadata blocks (the chip's top four), so tests
// that seed the index here line up with a sentinel-config begin() (#671).
const uint32_t META_A = G.blocks - 4;
const uint32_t META_B = G.blocks - 3;

}  // namespace

// ================================================================
// FakeNandBackend sanity — every later test depends on these semantics
// ================================================================

TEST(FakeNandBackend, FreshChipIsAllOnes) {
    FakeNandBackend nand;
    std::vector<uint8_t> buf(NAND_PAGE_SIZE);
    ASSERT_TRUE(nand.readPage(0, 0, buf.data()));
    for (auto b : buf) EXPECT_EQ(b, 0xFF);
}

TEST(FakeNandBackend, ProgramOnlyClearsBits) {
    // Real NAND: programming a page without prior erase can only set 1->0.
    // Writing 0xAA then 0x55 to the same page should yield 0xAA & 0x55 = 0x00.
    FakeNandBackend nand;
    std::vector<uint8_t> aa(NAND_PAGE_SIZE, 0xAA);
    std::vector<uint8_t> five(NAND_PAGE_SIZE, 0x55);

    ASSERT_TRUE(nand.programPage(10, 0, aa.data()));
    ASSERT_TRUE(nand.programPage(10, 0, five.data()));

    std::vector<uint8_t> out(NAND_PAGE_SIZE);
    ASSERT_TRUE(nand.readPage(10, 0, out.data()));
    for (auto b : out) EXPECT_EQ(b, 0x00);
}

TEST(FakeNandBackend, EraseResetsBlockToOnes) {
    FakeNandBackend nand;
    std::vector<uint8_t> zero(NAND_PAGE_SIZE, 0x00);
    // Fill several pages in a block with zeros.
    for (uint32_t p = 0; p < 4; ++p) {
        ASSERT_TRUE(nand.programPage(42, p, zero.data()));
    }
    ASSERT_TRUE(nand.eraseBlock(42));

    std::vector<uint8_t> out(NAND_PAGE_SIZE);
    for (uint32_t p = 0; p < NAND_PAGES_PER_BLK; ++p) {
        ASSERT_TRUE(nand.readPage(42, p, out.data()));
        for (auto b : out) EXPECT_EQ(b, 0xFF);
    }
}

TEST(FakeNandBackend, BadBlockInjectionPersists) {
    FakeNandBackend nand;
    EXPECT_FALSE(nand.isBlockBad(7));
    nand.injectFactoryBadBlock(7);
    EXPECT_TRUE(nand.isBlockBad(7));
}

TEST(FakeNandBackend, MarkBlockBadIsSticky) {
    FakeNandBackend nand;
    EXPECT_FALSE(nand.isBlockBad(99));
    ASSERT_TRUE(nand.markBlockBad(99));
    EXPECT_TRUE(nand.isBlockBad(99));
}

TEST(FakeNandBackend, ProgramFailOnceFiresOnlyOnce) {
    FakeNandBackend nand;
    nand.injectProgramFailOnce(50, 5);

    std::vector<uint8_t> buf(NAND_PAGE_SIZE, 0xA5);
    EXPECT_FALSE(nand.programPage(50, 5, buf.data()));
    EXPECT_TRUE(nand.programPage(50, 5, buf.data()));  // second call succeeds
}

TEST(FakeNandBackend, ReadErrorPersistent) {
    FakeNandBackend nand;
    nand.injectReadErrorPersistent(100, 0);

    std::vector<uint8_t> out(NAND_PAGE_SIZE);
    EXPECT_FALSE(nand.readPage(100, 0, out.data()));
    EXPECT_FALSE(nand.readPage(100, 0, out.data()));   // still fails
    EXPECT_TRUE(nand.readPage(100, 1, out.data()));    // other pages OK
}

TEST(FakeNandBackend, OutOfRangeAddressesFail) {
    FakeNandBackend nand;
    std::vector<uint8_t> buf(NAND_PAGE_SIZE);
    EXPECT_FALSE(nand.readPage(NAND_BLOCK_COUNT, 0, buf.data()));
    EXPECT_FALSE(nand.readPage(0, NAND_PAGES_PER_BLK, buf.data()));
    EXPECT_FALSE(nand.programPage(NAND_BLOCK_COUNT, 0, buf.data()));
    EXPECT_FALSE(nand.eraseBlock(NAND_BLOCK_COUNT));
}

TEST(FakeNandBackend, CountersAdvance) {
    FakeNandBackend nand;
    std::vector<uint8_t> buf(NAND_PAGE_SIZE, 0x33);

    nand.programPage(0, 0, buf.data());
    nand.programPage(0, 1, buf.data());
    nand.readPage(0, 0, buf.data());
    nand.eraseBlock(0);

    EXPECT_EQ(nand.programCount(), 2u);
    EXPECT_EQ(nand.readCount(), 1u);
    EXPECT_EQ(nand.eraseCount(), 1u);
}

TEST(FakeNandBackend, ResetWipesEverything) {
    FakeNandBackend nand;
    std::vector<uint8_t> buf(NAND_PAGE_SIZE, 0x00);
    nand.programPage(5, 0, buf.data());
    nand.markBlockBad(5);
    nand.injectProgramFailOnce(6, 0);

    nand.reset();

    std::vector<uint8_t> out(NAND_PAGE_SIZE);
    ASSERT_TRUE(nand.readPage(5, 0, out.data()));
    for (auto b : out) EXPECT_EQ(b, 0xFF);
    EXPECT_FALSE(nand.isBlockBad(5));
    EXPECT_EQ(nand.programCount(), 0u);
}

// ================================================================
// TR_FlightLog scaffold — initialization only. Functional tests land as
// each subsequent step fills in behavior.
// ================================================================

TEST(TRFlightLogScaffold, BeginAcceptsDefaultConfig) {
    FakeNandBackend nand;
    TR_FlightLog fl;
    TR_FlightLog::Config cfg;
    EXPECT_EQ(fl.begin(nand, cfg), Status::Ok);
    EXPECT_TRUE(fl.isInitialized());
    EXPECT_EQ(fl.config().prealloc_blocks, 40);
}

TEST(TRFlightLogScaffold, BeginRejectsInvertedRegion) {
    FakeNandBackend nand;
    TR_FlightLog fl;
    TR_FlightLog::Config cfg;
    cfg.flight_region_start = 500;
    cfg.flight_region_end   = 100;
    EXPECT_EQ(fl.begin(nand, cfg), Status::OutOfRange);
    EXPECT_FALSE(fl.isInitialized());
}

// #671: the gates that were blind on the mini — explicit legacy-part numbers
// on a smaller chip must be rejected, and the sentinel Config must derive
// on-die values. (At the legacy/gd2g geometries the legacy numbers ARE
// on-die, so the reject case only bites at gd1g — which is the point of
// running the suite there.)
TEST(TRFlightLogScaffold, ExplicitLegacyConfigRejectedWhenOffDie) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    TR_FlightLog::Config cfg{};
    cfg.flight_region_end  = 2044;                    // legacy 2048-block layout
    const uint16_t md[4] = {2044, 2045, 2046, 2047};
    for (int i = 0; i < 4; ++i) cfg.metadata_blocks[i] = md[i];
    const auto st = fl.begin(nand, cfg, &store);
    if (G.blocks < 2048) {
        EXPECT_EQ(st, Status::OutOfRange);            // off-die on the mini part
    } else {
        EXPECT_EQ(st, Status::Ok);                    // on-die on 2048-block parts
    }
}

TEST(TRFlightLogScaffold, SentinelConfigDerivesTopOfChip) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    EXPECT_EQ(fl.config().flight_region_end, G.blocks - 4);
    for (int i = 0; i < 4; ++i) {
        EXPECT_EQ(fl.config().metadata_blocks[i], G.blocks - 4 + i);
    }
    EXPECT_EQ(fl.blockCount(), G.blocks);
    EXPECT_EQ(fl.pageSize(), G.page);
    EXPECT_EQ(fl.payloadPerPage(), G.page - 16);
}

TEST(TRFlightLogScaffold, MetadataInsideFlightRegionRejected) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    TR_FlightLog::Config cfg{};
    cfg.flight_region_end = static_cast<uint16_t>(G.blocks - 4);
    // Deliberately point one metadata block INSIDE the flight region: the
    // allocator could hand it to a flight and erase the index.
    cfg.metadata_blocks[0] = 40;
    cfg.metadata_blocks[1] = static_cast<uint16_t>(G.blocks - 3);
    cfg.metadata_blocks[2] = static_cast<uint16_t>(G.blocks - 2);
    cfg.metadata_blocks[3] = static_cast<uint16_t>(G.blocks - 1);
    EXPECT_EQ(fl.begin(nand, cfg, &store), Status::OutOfRange);
}

TEST(TRFlightLogScaffold, BeginRejectsRegionBeyondChip) {
    FakeNandBackend nand;
    TR_FlightLog fl;
    TR_FlightLog::Config cfg;
    cfg.flight_region_end = NAND_BLOCK_COUNT + 10;
    EXPECT_EQ(fl.begin(nand, cfg), Status::OutOfRange);
}

TEST(TRFlightLogScaffold, BeginRejectsPreallocLargerThanRegion) {
    FakeNandBackend nand;
    TR_FlightLog fl;
    TR_FlightLog::Config cfg;
    cfg.flight_region_start = 32;
    cfg.flight_region_end   = 64;      // only 32 blocks available
    cfg.prealloc_blocks     = 256;     // asking for more than fits
    EXPECT_EQ(fl.begin(nand, cfg), Status::OutOfRange);
}

TEST(TRFlightLogScaffold, HotPathMethodsReturnNotInitializedBeforeBegin) {
    TR_FlightLog fl;
    uint32_t flight_id = 0;
    uint8_t buf[NAND_PAGE_SIZE_MAX] = {};
    size_t out_len = 0;

    EXPECT_EQ(fl.prepareFlight(flight_id), Status::NotInitialized);
    EXPECT_EQ(fl.writePage(buf), Status::NotInitialized);
    EXPECT_EQ(fl.finalizeFlight("x", 0), Status::NotInitialized);
    EXPECT_EQ(fl.readFlightPage("x", 0, buf, sizeof(buf), out_len), Status::NotInitialized);
    EXPECT_EQ(fl.deleteFlight("x"), Status::NotInitialized);
    EXPECT_EQ(fl.renameFlight("x", "y"), Status::NotInitialized);
    EXPECT_EQ(fl.markBlockBad(5), Status::NotInitialized);
}

TEST(TRFlightLogTypes, FlightIndexEntryLayoutIsStable) {
    // This is a wire/storage format guard. Changes here force a format bump.
    EXPECT_EQ(sizeof(tr_flightlog::FlightIndexEntry), 48u);
    EXPECT_EQ(sizeof(tr_flightlog::PageHeader), 16u);
    EXPECT_EQ(tr_flightlog::FLGT_MAGIC, 0x54474C46u);  // 'FLGT'
    EXPECT_EQ(tr_flightlog::FPAG_MAGIC, 0x47415046u);  // 'FPAG'
}

// ================================================================
// BlockStateBitmap — 3-state (FREE / ALLOCATED / BAD), 2 bits/block
// ================================================================

TEST(BlockStateBitmap, DefaultIsAllFree) {
    BlockStateBitmap bm;
    bm.setBlockCount(G.blocks);
    EXPECT_EQ(bm.countInState(BLOCK_FREE), NAND_BLOCK_COUNT);
    EXPECT_EQ(bm.countInState(BLOCK_BAD), 0u);
    EXPECT_EQ(bm.countInState(BLOCK_ALLOCATED), 0u);
}

TEST(BlockStateBitmap, GetSetSingleBlocks) {
    BlockStateBitmap bm;
    bm.setBlockCount(G.blocks);
    bm.set(0, BLOCK_BAD);
    bm.set(1, BLOCK_ALLOCATED);
    bm.set(2, BLOCK_FREE);
    bm.set(1023, BLOCK_BAD);

    EXPECT_EQ(bm.get(0), BLOCK_BAD);
    EXPECT_EQ(bm.get(1), BLOCK_ALLOCATED);
    EXPECT_EQ(bm.get(2), BLOCK_FREE);
    EXPECT_EQ(bm.get(3), BLOCK_FREE);
    EXPECT_EQ(bm.get(1023), BLOCK_BAD);
}

TEST(BlockStateBitmap, SetAcrossByteBoundaryDoesNotClobberNeighbors) {
    BlockStateBitmap bm;
    bm.setBlockCount(G.blocks);
    // Blocks 0..3 share byte[0]; block 4 is first in byte[1]. Make sure
    // setting each state independently doesn't leak into neighbors.
    bm.set(3, BLOCK_ALLOCATED);
    bm.set(4, BLOCK_BAD);
    EXPECT_EQ(bm.get(3), BLOCK_ALLOCATED);
    EXPECT_EQ(bm.get(4), BLOCK_BAD);
    EXPECT_EQ(bm.get(2), BLOCK_FREE);
    EXPECT_EQ(bm.get(5), BLOCK_FREE);
}

TEST(BlockStateBitmap, OutOfRangeGetReturnsBad) {
    BlockStateBitmap bm;
    bm.setBlockCount(G.blocks);
    EXPECT_EQ(bm.get(NAND_BLOCK_COUNT), BLOCK_BAD);
    EXPECT_EQ(bm.get(9999), BLOCK_BAD);
}

TEST(BlockStateBitmap, MarkAllocatedRangeSkipsBadBlocks) {
    BlockStateBitmap bm;
    bm.setBlockCount(G.blocks);
    bm.set(105, BLOCK_BAD);
    size_t touched = bm.markAllocatedRange(100, 10);
    EXPECT_EQ(touched, 9u);  // 10 blocks, 1 bad skipped
    EXPECT_EQ(bm.get(104), BLOCK_ALLOCATED);
    EXPECT_EQ(bm.get(105), BLOCK_BAD);       // sticky
    EXPECT_EQ(bm.get(106), BLOCK_ALLOCATED);
}

TEST(BlockStateBitmap, MarkFreeRangePreservesBad) {
    BlockStateBitmap bm;
    bm.setBlockCount(G.blocks);
    bm.markAllocatedRange(200, 20);
    bm.set(210, BLOCK_BAD);
    size_t touched = bm.markFreeRange(200, 20);
    EXPECT_EQ(touched, 19u);
    EXPECT_EQ(bm.get(210), BLOCK_BAD);
    for (uint32_t b : {200u, 205u, 219u}) EXPECT_EQ(bm.get(b), BLOCK_FREE);
}

TEST(BlockStateBitmap, FindContiguousFreeHappyPath) {
    BlockStateBitmap bm;
    bm.setBlockCount(G.blocks);
    uint32_t start = 0;
    ASSERT_TRUE(bm.findContiguousFree(256, 32, 1020, start));
    EXPECT_EQ(start, 32u);
}

TEST(BlockStateBitmap, FindContiguousFreeSkipsAllocatedAndBad) {
    BlockStateBitmap bm;
    bm.setBlockCount(G.blocks);
    bm.markAllocatedRange(32, 100);          // blocks 32..131 occupied
    bm.set(200, BLOCK_BAD);                  // splits later run
    uint32_t start = 0;
    // First 256-block run in [32, 1020) must start after block 200, so at 201.
    // But note 132..199 is only 68 free blocks — too small for 256.
    // Next candidate run is [201 .. 1020) = 819 blocks. Pick starts at 201.
    ASSERT_TRUE(bm.findContiguousFree(256, 32, 1020, start));
    EXPECT_EQ(start, 201u);
}

TEST(BlockStateBitmap, FindContiguousFreeReturnsFalseWhenNoFit) {
    BlockStateBitmap bm;
    bm.setBlockCount(G.blocks);
    // Occupy every even block — longest free run is 1 block.
    for (uint32_t b = 0; b < NAND_BLOCK_COUNT; b += 2) {
        bm.set(b, BLOCK_ALLOCATED);
    }
    uint32_t start = 42;
    EXPECT_FALSE(bm.findContiguousFree(2, 0, NAND_BLOCK_COUNT, start));
    EXPECT_EQ(start, 42u);  // unchanged on failure
}

TEST(BlockStateBitmap, SerializeRoundTrip) {
    BlockStateBitmap a;
    a.setBlockCount(G.blocks);
    a.markAllocatedRange(32, 256);
    a.set(100, BLOCK_BAD);
    a.set(1023, BLOCK_BAD);

    uint8_t buf[BlockStateBitmap::SERIALIZED_SIZE_MAX] = {};
    a.serializeTo(buf, sizeof(buf));

    BlockStateBitmap b;

    b.setBlockCount(G.blocks);
    ASSERT_TRUE(b.deserializeFrom(buf, sizeof(buf)));

    for (uint32_t blk = 0; blk < NAND_BLOCK_COUNT; ++blk) {
        EXPECT_EQ(a.get(blk), b.get(blk)) << "mismatch at block " << blk;
    }
}

TEST(BlockStateBitmap, DeserializeRejectsShortBuffer) {
    BlockStateBitmap bm;
    bm.setBlockCount(G.blocks);
    bm.setBlockCount(G.blocks);
    uint8_t buf[BlockStateBitmap::SERIALIZED_SIZE_MAX] = {};
    EXPECT_FALSE(bm.deserializeFrom(buf, bm.serializedSize() - 1));
}

TEST(BlockStateBitmap, SerializedSizeMatchesGeometry) {
    // Storage layout guard: 2 bits per block, runtime count (#671):
    // 512 B at 2048 blocks, 256 B at the mini's 1024.
    BlockStateBitmap bm;
    bm.setBlockCount(G.blocks);
    bm.setBlockCount(G.blocks);
    EXPECT_EQ(bm.serializedSize(), (G.blocks + 3) / 4);
    EXPECT_EQ(BlockStateBitmap::SERIALIZED_SIZE_MAX, 512u);
}

// ================================================================
// TR_FlightLog + BlockStateBitmap integration
// ================================================================

TEST(TRFlightLogBitmap, FreshBeginSeedsBadBlocksFromBackend) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    nand.injectFactoryBadBlock(42);
    nand.injectFactoryBadBlock(500);

    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);

    EXPECT_EQ(fl.bitmap().get(42), BLOCK_BAD);
    EXPECT_EQ(fl.bitmap().get(500), BLOCK_BAD);
    EXPECT_EQ(fl.bitmap().get(0), BLOCK_FREE);
}

TEST(TRFlightLogBitmap, FreshBeginPersistsSeededBitmap) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    nand.injectFactoryBadBlock(7);

    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);

    EXPECT_GE(store.saveCount(), 1u);
    EXPECT_EQ(store.raw().size(), (G.blocks + 3) / 4);
}

TEST(TRFlightLogBitmap, RebootRestoresBitmapFromStore) {
    FakeNandBackend nand;
    MemoryBitmapStore store;

    // First boot — factory bad block at 300.
    nand.injectFactoryBadBlock(300);
    {
        TR_FlightLog fl;
        ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
        ASSERT_EQ(fl.markBlockBad(301), Status::Ok);  // runtime-discovered bad
    }

    // Simulate reboot — backend no longer remembers that 301 was bad, only the
    // bitmap did. Clear the factory-bad injection to prove we're loading
    // from the store, not rescanning.
    nand.reset();

    TR_FlightLog fl2;
    size_t saves_before = store.saveCount();
    ASSERT_EQ(fl2.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);

    EXPECT_EQ(fl2.bitmap().get(300), BLOCK_BAD);
    EXPECT_EQ(fl2.bitmap().get(301), BLOCK_BAD);
    EXPECT_EQ(store.loadCount(), 1u);
    // Loading a valid saved bitmap should not trigger a fresh save.
    EXPECT_EQ(store.saveCount(), saves_before);
}

TEST(TRFlightLogBitmap, MarkBlockBadPersistsImmediately) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);

    size_t before = store.saveCount();
    ASSERT_EQ(fl.markBlockBad(555), Status::Ok);
    EXPECT_EQ(store.saveCount(), before + 1);
    EXPECT_EQ(fl.bitmap().get(555), BLOCK_BAD);
    EXPECT_TRUE(nand.isBlockBad(555));
}

TEST(TRFlightLogBitmap, VolatileModeWorksWithNullStore) {
    FakeNandBackend nand;
    nand.injectFactoryBadBlock(11);
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, /*store=*/nullptr), Status::Ok);
    EXPECT_EQ(fl.bitmap().get(11), BLOCK_BAD);
    EXPECT_EQ(fl.markBlockBad(12), Status::Ok);  // no crash, no-op on persist
}

// ================================================================
// FlightIndex — in-memory collection
// ================================================================

TEST(FlightIndex, AppendAndFindByFilename) {
    FlightIndex idx;
    EXPECT_EQ(idx.append(makeEntry(1, "flight_001.bin", 32, 256, 1000)), Status::Ok);
    EXPECT_EQ(idx.append(makeEntry(2, "flight_002.bin", 288, 256, 2000)), Status::Ok);
    EXPECT_EQ(idx.size(), 2u);

    auto* e = idx.findByFilename("flight_002.bin");
    ASSERT_NE(e, nullptr);
    EXPECT_EQ(e->flight_id, 2u);
    EXPECT_EQ(e->start_block, 288u);

    EXPECT_EQ(idx.findByFilename("nope.bin"), nullptr);
}

TEST(FlightIndex, NextFlightIdIsMaxPlusOne) {
    FlightIndex idx;
    EXPECT_EQ(idx.nextFlightId(), 1u);
    idx.append(makeEntry(5, "a.bin", 0, 1, 0));
    idx.append(makeEntry(10, "b.bin", 0, 1, 0));
    idx.append(makeEntry(7, "c.bin", 0, 1, 0));
    EXPECT_EQ(idx.nextFlightId(), 11u);
}

TEST(FlightIndex, RemoveByFilenameShiftsEntries) {
    FlightIndex idx;
    idx.append(makeEntry(1, "a.bin", 0, 1, 0));
    idx.append(makeEntry(2, "b.bin", 0, 1, 0));
    idx.append(makeEntry(3, "c.bin", 0, 1, 0));

    EXPECT_TRUE(idx.removeByFilename("b.bin"));
    EXPECT_EQ(idx.size(), 2u);
    EXPECT_EQ(idx.at(0).flight_id, 1u);
    EXPECT_EQ(idx.at(1).flight_id, 3u);

    EXPECT_FALSE(idx.removeByFilename("b.bin"));  // already gone
}

TEST(FlightIndex, RenameChangesFilename) {
    FlightIndex idx;
    idx.append(makeEntry(1, "flight_001.bin", 0, 1, 0));
    EXPECT_TRUE(idx.rename("flight_001.bin", "flight_20260422_143000.bin"));

    auto* e = idx.findByFilename("flight_20260422_143000.bin");
    ASSERT_NE(e, nullptr);
    EXPECT_EQ(e->flight_id, 1u);
    EXPECT_EQ(idx.findByFilename("flight_001.bin"), nullptr);
}

TEST(FlightIndex, AppendUpToMaxEntries) {
    FlightIndex idx;
    for (size_t i = 0; i < FlightIndex::MAX_ENTRIES; ++i) {
        char name[20];
        std::snprintf(name, sizeof(name), "f_%zu.bin", i);
        EXPECT_EQ(idx.append(makeEntry(static_cast<uint32_t>(i + 1),
                                       name, 0, 1, 0)), Status::Ok);
    }
    EXPECT_EQ(idx.size(), FlightIndex::MAX_ENTRIES);

    EXPECT_EQ(idx.append(makeEntry(999, "overflow.bin", 0, 1, 0)), Status::NoSpace);
}

// ================================================================
// FlightIndex — persistence via dual-copy metadata
// ================================================================

TEST(FlightIndexPersist, FreshChipLoadsEmpty) {
    FakeNandBackend nand;
    FlightIndex idx;
    EXPECT_EQ(idx.load(nand, META_A, META_B), Status::Ok);
    EXPECT_EQ(idx.size(), 0u);
    EXPECT_EQ(idx.sequence(), 0u);
}

TEST(FlightIndexPersist, SaveThenLoadRoundTrip) {
    FakeNandBackend nand;
    FlightIndex idx;
    idx.append(makeEntry(1, "flight_001.bin", 32, 256, 1234));
    idx.append(makeEntry(2, "flight_002.bin", 288, 256, 5678));
    ASSERT_EQ(idx.save(nand, META_A, META_B), Status::Ok);

    FlightIndex loaded;
    ASSERT_EQ(loaded.load(nand, META_A, META_B), Status::Ok);
    EXPECT_EQ(loaded.size(), 2u);
    EXPECT_EQ(loaded.at(0).flight_id, 1u);
    EXPECT_EQ(loaded.at(1).flight_id, 2u);
    EXPECT_STREQ(loaded.at(0).filename, "flight_001.bin");
    EXPECT_STREQ(loaded.at(1).filename, "flight_002.bin");
}

TEST(FlightIndexPersist, FullIndexRoundTripsAcrossPages) {
    // At MAX_ENTRIES=128 the serialized snapshot is ~6.2 KB — several NAND pages
    // — and is built in a heap buffer off the 4 KB stack (#281). Fill the index
    // to capacity and confirm save/load round-trips every entry, including the
    // last one (which lives on a later page).
    FakeNandBackend nand;
    FlightIndex idx;
    for (size_t i = 0; i < FlightIndex::MAX_ENTRIES; ++i) {
        char name[24];
        std::snprintf(name, sizeof(name), "flight_%03zu.bin", i);
        ASSERT_EQ(idx.append(makeEntry(static_cast<uint32_t>(i + 1), name,
                                       static_cast<uint16_t>(32 + i), 1,
                                       static_cast<uint32_t>(1000 + i))),
                  Status::Ok);
    }
    ASSERT_EQ(idx.save(nand, META_A, META_B), Status::Ok);

    FlightIndex loaded;
    ASSERT_EQ(loaded.load(nand, META_A, META_B), Status::Ok);
    ASSERT_EQ(loaded.size(), FlightIndex::MAX_ENTRIES);
    EXPECT_EQ(loaded.at(0).flight_id, 1u);
    EXPECT_STREQ(loaded.at(0).filename, "flight_000.bin");
    EXPECT_EQ(loaded.at(FlightIndex::MAX_ENTRIES - 1).flight_id,
              static_cast<uint32_t>(FlightIndex::MAX_ENTRIES));
    EXPECT_EQ(loaded.at(FlightIndex::MAX_ENTRIES - 1).final_bytes,
              static_cast<uint32_t>(1000 + FlightIndex::MAX_ENTRIES - 1));
}

TEST(FlightIndexPersist, SequenceIncrementsOnEachSave) {
    FakeNandBackend nand;
    FlightIndex idx;
    idx.append(makeEntry(1, "a.bin", 0, 1, 0));
    ASSERT_EQ(idx.save(nand, META_A, META_B), Status::Ok);
    uint32_t seq1 = idx.sequence();
    ASSERT_EQ(idx.save(nand, META_A, META_B), Status::Ok);
    uint32_t seq2 = idx.sequence();
    ASSERT_EQ(idx.save(nand, META_A, META_B), Status::Ok);
    uint32_t seq3 = idx.sequence();
    EXPECT_LT(seq1, seq2);
    EXPECT_LT(seq2, seq3);
}

TEST(FlightIndexPersist, DualCopyWritesAlternateBlocks) {
    // After repeated saves, both metadata blocks should have been erased at
    // least once. This guards the "write the older copy" logic.
    FakeNandBackend nand;
    FlightIndex idx;
    idx.append(makeEntry(1, "a.bin", 0, 1, 0));
    for (int i = 0; i < 4; ++i) {
        ASSERT_EQ(idx.save(nand, META_A, META_B), Status::Ok);
    }
    EXPECT_GE(nand.eraseCount(), 2u);
}

TEST(FlightIndexPersist, LoadFallsBackToShadowWhenActiveCorrupt) {
    FakeNandBackend nand;
    FlightIndex idx;
    idx.append(makeEntry(1, "a.bin", 32, 1, 100));
    ASSERT_EQ(idx.save(nand, META_A, META_B), Status::Ok);           // lands in A
    idx.append(makeEntry(2, "b.bin", 33, 1, 200));
    ASSERT_EQ(idx.save(nand, META_A, META_B), Status::Ok);           // lands in B

    // Corrupt the newer copy (B): erase it, leaving it all-0xFF.
    nand.eraseBlock(META_B);

    FlightIndex loaded;
    ASSERT_EQ(loaded.load(nand, META_A, META_B), Status::Ok);
    // A had only entry 1; that's what we should recover.
    EXPECT_EQ(loaded.size(), 1u);
    EXPECT_EQ(loaded.at(0).flight_id, 1u);
}

TEST(FlightIndexPersist, LoadReturnsEmptyWhenBothCopiesInvalid) {
    FakeNandBackend nand;
    FlightIndex idx;
    idx.append(makeEntry(1, "a.bin", 0, 1, 0));
    ASSERT_EQ(idx.save(nand, META_A, META_B), Status::Ok);
    ASSERT_EQ(idx.save(nand, META_A, META_B), Status::Ok);

    // Nuke both.
    nand.eraseBlock(META_A);
    nand.eraseBlock(META_B);

    FlightIndex loaded;
    EXPECT_EQ(loaded.load(nand, META_A, META_B), Status::Ok);  // clean fresh-chip state
    EXPECT_EQ(loaded.size(), 0u);
}

TEST(FlightIndexPersist, SavePicksHigherSequenceSourceAfterExternalEdit) {
    // Two independent writers see the same ground truth: if one writer crashed
    // mid-save (older seq in a block), the next save should pick that older
    // block to overwrite, preserving the newer one.
    FakeNandBackend nand;

    FlightIndex idx;
    idx.append(makeEntry(1, "a.bin", 0, 1, 0));
    ASSERT_EQ(idx.save(nand, META_A, META_B), Status::Ok);  // seq=1 in A
    ASSERT_EQ(idx.save(nand, META_A, META_B), Status::Ok);  // seq=2 in B
    // Now META_B holds seq=2. If we add an entry and save, the older copy (A,
    // seq=1) should be overwritten; B (seq=2) survives until the next save.
    idx.append(makeEntry(2, "b.bin", 0, 1, 0));
    uint64_t erases_before = nand.eraseCount();
    ASSERT_EQ(idx.save(nand, META_A, META_B), Status::Ok);  // seq=3 in A
    EXPECT_EQ(nand.eraseCount(), erases_before + 1);

    // Now corrupt B (higher seq before this last save — should be seq=2), and
    // verify that load picks A (seq=3).
    nand.eraseBlock(META_B);
    FlightIndex loaded;
    ASSERT_EQ(loaded.load(nand, META_A, META_B), Status::Ok);
    EXPECT_EQ(loaded.size(), 2u);
}

TEST(FlightIndexPersist, CrcMismatchDetectedOnBitFlip) {
    // Bit flip in an entry field -> CRC check must reject that snapshot.
    FakeNandBackend nand;
    FlightIndex idx;
    idx.append(makeEntry(1, "a.bin", 32, 256, 999));
    ASSERT_EQ(idx.save(nand, META_A, META_B), Status::Ok);

    // Zero out the CRC32 field of the first metadata block's page 0. NAND
    // program can only drive bits 1->0, so writing zeros over the CRC is
    // always a legal corruption simulation and reliably breaks the CRC check.
    uint8_t page[NAND_PAGE_SIZE];
    ASSERT_TRUE(nand.readPage(META_A, 0, page));
    std::memset(page, 0, 4);  // CRC32 field at offset 0
    ASSERT_TRUE(nand.programPage(META_A, 0, page));

    FlightIndex loaded;
    // Load should now fall back to B (empty / invalid) -> Ok, empty index.
    Status st = loaded.load(nand, META_A, META_B);
    EXPECT_EQ(st, Status::Ok);
    EXPECT_EQ(loaded.size(), 0u);
}

// ================================================================
// TR_FlightLog + FlightIndex integration
// ================================================================

TEST(TRFlightLogIndex, FreshChipBeginHasEmptyIndex) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    EXPECT_EQ(fl.index().size(), 0u);
}

// ================================================================
// prepareFlight — range pick + erase + bitmap transition
// ================================================================

namespace {
// Return true if every byte of every page in [start_block, start_block+n) is 0xFF.
bool rangeIsErased(FakeNandBackend& nand, uint32_t start_block, uint32_t n_blocks) {
    for (uint32_t b = start_block; b < start_block + n_blocks; ++b) {
        for (uint32_t p = 0; p < NAND_PAGES_PER_BLK; ++p) {
            const uint8_t* page = nand.peekPage(b, p);
            for (size_t i = 0; i < NAND_PAGE_SIZE; ++i) {
                if (page[i] != 0xFF) return false;
            }
        }
    }
    return true;
}
}  // namespace

TEST(TRFlightLogPrepare, FreshChipPicksRangeStart) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    TR_FlightLog::Config cfg;  // default prealloc_blocks = 80
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);

    uint32_t flight_id = 0;
    ASSERT_EQ(fl.prepareFlight(flight_id), Status::Ok);
    EXPECT_EQ(flight_id, 1u);

    for (uint32_t b = cfg.flight_region_start;
         b < cfg.flight_region_start + cfg.prealloc_blocks; ++b) {
        EXPECT_EQ(fl.bitmap().get(b), BLOCK_ALLOCATED) << "block " << b;
    }
    EXPECT_TRUE(rangeIsErased(nand, cfg.flight_region_start, cfg.prealloc_blocks));
}

TEST(TRFlightLogPrepare, RefusesWhenAlreadyFlying) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    uint32_t a = 0, b = 0;
    ASSERT_EQ(fl.prepareFlight(a), Status::Ok);
    EXPECT_EQ(fl.prepareFlight(b), Status::Error);
}

TEST(TRFlightLogPrepare, SkipsKnownBadBlocksWhenPicking) {
    // Inject bad blocks at the start of the flight region; picker should jump
    // past them to the first contiguous free run.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    TR_FlightLog::Config cfg;
    // Factory-bad a block partway through the first natural prealloc-block range
    // (must be < prealloc_blocks so it actually breaks the first candidate run).
    nand.injectFactoryBadBlock(cfg.flight_region_start + 20);

    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
    uint32_t flight_id = 0;
    ASSERT_EQ(fl.prepareFlight(flight_id), Status::Ok);

    // The chosen start must be >= flight_region_start + 21 (first fresh free
    // run after the bad block).
    // Walk the bitmap to find the chosen range.
    uint32_t first_alloc = 0;
    for (uint32_t b = 0; b < NAND_BLOCK_COUNT; ++b) {
        if (fl.bitmap().get(b) == BLOCK_ALLOCATED) { first_alloc = b; break; }
    }
    EXPECT_EQ(first_alloc, cfg.flight_region_start + 21);
    EXPECT_EQ(fl.bitmap().get(cfg.flight_region_start + 20), BLOCK_BAD);
}

TEST(TRFlightLogPrepare, NoSpaceWhenInsufficientContiguousFree) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;

    TR_FlightLog::Config cfg;
    // Shrink the flight region so 256 blocks don't fit, then try to prepare.
    cfg.flight_region_start = 32;
    cfg.flight_region_end   = 200;   // only 168 blocks available
    cfg.prealloc_blocks     = 256;
    // Can't even pass begin with this config (guard rejects prealloc > region).
    EXPECT_EQ(fl.begin(nand, cfg, &store), Status::OutOfRange);

    // Retry with a valid config but artificially fragment the bitmap.
    cfg.flight_region_end = 1020;
    cfg.prealloc_blocks   = 256;
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
    // Inject bad blocks every 100 blocks so no 256-block run exists.
    for (uint32_t b = cfg.flight_region_start; b < cfg.flight_region_end; b += 100) {
        ASSERT_EQ(fl.markBlockBad(b), Status::Ok);
    }
    uint32_t flight_id = 0;
    EXPECT_EQ(fl.prepareFlight(flight_id), Status::NoSpace);
}

TEST(TRFlightLogPrepare, AssignsMonotonicFlightId) {
    // Seed the index with a couple of entries, then begin + prepareFlight
    // should assign the next id in sequence.
    FakeNandBackend nand;
    MemoryBitmapStore store;

    FlightIndex idx;
    idx.append(makeEntry(5, "a.bin", 0, 1, 0));
    idx.append(makeEntry(9, "b.bin", 0, 1, 0));
    ASSERT_EQ(idx.save(nand, META_A, META_B), Status::Ok);

    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    EXPECT_EQ(fl.index().size(), 2u);

    uint32_t flight_id = 0;
    ASSERT_EQ(fl.prepareFlight(flight_id), Status::Ok);
    EXPECT_EQ(flight_id, 10u);  // max(5,9)+1
}

TEST(TRFlightLogPrepare, PersistsBitmapOnSuccess) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);

    size_t saves_before = store.saveCount();
    uint32_t flight_id = 0;
    ASSERT_EQ(fl.prepareFlight(flight_id), Status::Ok);
    EXPECT_GT(store.saveCount(), saves_before);
}

// ================================================================
// Deferred prepareFlight — issue #77
// requestPrepareFlight() sets a flag; servicePendingPrepareFlight() does
// the work. Lets the ~770 ms 256-block erase loop run on the flush task's
// core (Core 0) instead of blocking sensor ingest on Core 1.
// ================================================================

TEST(TRFlightLogDeferredPrepare, RequestDoesNotEraseUntilServiced) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);

    const uint64_t erases_before = nand.eraseCount();
    fl.requestPrepareFlight();

    // Pure flag-set: no NAND I/O, no flight active.
    EXPECT_EQ(nand.eraseCount(), erases_before);
    EXPECT_FALSE(fl.isFlightActive());
    EXPECT_TRUE(fl.isPrepareFlightPending());
}

TEST(TRFlightLogDeferredPrepare, ServiceRunsPrepareWhenPending) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    TR_FlightLog::Config cfg;
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);

    fl.requestPrepareFlight();

    uint32_t id = 0;
    Status st = Status::Error;
    EXPECT_TRUE(fl.servicePendingPrepareFlight(id, st));
    EXPECT_EQ(st, Status::Ok);
    EXPECT_EQ(id, 1u);
    EXPECT_TRUE(fl.isFlightActive());
    EXPECT_FALSE(fl.isPrepareFlightPending());

    // Bitmap was updated and the chosen range was actually erased — i.e.
    // the deferred path produced the same end state as a direct
    // prepareFlight() call.
    EXPECT_EQ(fl.activeBlockCount(), cfg.prealloc_blocks);
    for (uint32_t b = fl.activeStartBlock();
         b < fl.activeStartBlock() + fl.activeBlockCount(); ++b) {
        EXPECT_EQ(fl.bitmap().get(b), BLOCK_ALLOCATED) << "block " << b;
    }
    EXPECT_TRUE(rangeIsErased(nand, fl.activeStartBlock(), fl.activeBlockCount()));
}

TEST(TRFlightLogDeferredPrepare, ServiceWithoutRequestIsNoOp) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);

    const uint64_t erases_before = nand.eraseCount();
    uint32_t id = 0;
    Status st = Status::Error;
    EXPECT_FALSE(fl.servicePendingPrepareFlight(id, st));
    EXPECT_EQ(nand.eraseCount(), erases_before);
    EXPECT_FALSE(fl.isFlightActive());
}

TEST(TRFlightLogDeferredPrepare, RequestIsIdempotent) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);

    // Multiple requests collapse into one pending flag → at most one
    // prepareFlight runs per service call.
    fl.requestPrepareFlight();
    fl.requestPrepareFlight();
    fl.requestPrepareFlight();

    uint32_t id = 0;
    Status st = Status::Error;
    EXPECT_TRUE(fl.servicePendingPrepareFlight(id, st));
    EXPECT_EQ(st, Status::Ok);
    EXPECT_TRUE(fl.isFlightActive());

    // A second service call after the flight is active does nothing.
    uint32_t id2 = 99;
    Status st2 = Status::Ok;
    EXPECT_FALSE(fl.servicePendingPrepareFlight(id2, st2));
    EXPECT_EQ(id2, 99u);  // untouched
}

TEST(TRFlightLogDeferredPrepare, RequestIgnoredWhileFlightActive) {
    // Once a flight is active, requestPrepareFlight() must not arm a
    // pending request — otherwise a stale flag could fire on the next
    // service call after finalizeFlight, claiming a fresh range without
    // the caller asking for it.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);

    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    ASSERT_TRUE(fl.isFlightActive());

    fl.requestPrepareFlight();
    EXPECT_FALSE(fl.isPrepareFlightPending());

    uint32_t id2 = 0;
    Status st2 = Status::Error;
    EXPECT_FALSE(fl.servicePendingPrepareFlight(id2, st2));
}

TEST(TRFlightLogDeferredPrepare, ServiceClearsRequestEvenIfFlightActive) {
    // Race condition guard: if some other path activates a flight between
    // the request being set and service running, the flag must still be
    // cleared so it can't fire after the flight finalizes.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);

    // Direct-prepare to simulate an alternate code path landing first,
    // then forcibly arm the deferred flag (white-box scenario for what
    // would otherwise require multi-task scheduling).
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    // requestPrepareFlight bails when active, so reach in via a fresh
    // request that lands before activation: simulate by using a separate
    // instance and forcing flag through the public API in a non-active
    // window first.
    // (Easiest concrete way: finalize + then request + activate-by-direct.)
    ASSERT_EQ(fl.finalizeFlight("flight_001.bin", 0), Status::Ok);
    fl.requestPrepareFlight();
    ASSERT_TRUE(fl.isPrepareFlightPending());
    // Now activate via direct call before service runs — service must still
    // clear the stale flag.
    uint32_t direct_id = 0;
    ASSERT_EQ(fl.prepareFlight(direct_id), Status::Ok);

    uint32_t serviced_id = 0;
    Status st = Status::Error;
    EXPECT_FALSE(fl.servicePendingPrepareFlight(serviced_id, st));
    EXPECT_FALSE(fl.isPrepareFlightPending());
}

// ================================================================
// writePage — hot path, bad-block skip, overflow extend
// ================================================================

TEST(TRFlightLogWrite, RefusesWhenNoFlightActive) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);

    uint8_t page[NAND_PAGE_SIZE_MAX] = {};
    EXPECT_EQ(fl.writePage(page), Status::Error);
}

TEST(TRFlightLogWrite, RejectsNullPagePointer) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    EXPECT_EQ(fl.writePage(nullptr), Status::OutOfRange);
}

TEST(TRFlightLogWrite, HappyPathAdvancesPageCounter) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);

    std::vector<uint8_t> buf(NAND_PAGE_SIZE, 0x42);
    for (int i = 0; i < 10; ++i) {
        ASSERT_EQ(fl.writePage(buf.data()), Status::Ok);
    }
    EXPECT_EQ(fl.activePagesWritten(), 10u);
    EXPECT_EQ(nand.programCount(), 10u);

    // Every page landed at the expected (start + i/PAGES, i%PAGES) address.
    for (uint32_t p = 0; p < 10; ++p) {
        uint32_t b = fl.activeStartBlock() + p / NAND_PAGES_PER_BLK;
        uint32_t pib = p % NAND_PAGES_PER_BLK;
        const uint8_t* actual = nand.peekPage(b, pib);
        EXPECT_EQ(actual[0], 0x42) << "page " << p;
    }
}

TEST(TRFlightLogWrite, ProgramFailMarksBlockBadAndSkipsToNextBlock) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    TR_FlightLog::Config cfg;
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);

    // Write one successful page so we know the base block.
    std::vector<uint8_t> buf(NAND_PAGE_SIZE, 0xAA);
    ASSERT_EQ(fl.writePage(buf.data()), Status::Ok);

    // Poison the next page's program call.
    const uint32_t next_rel = fl.activePagesWritten();
    const uint32_t bad_block = fl.activeStartBlock() + next_rel / NAND_PAGES_PER_BLK;
    const uint32_t bad_page  = next_rel % NAND_PAGES_PER_BLK;
    nand.injectProgramFailOnce(bad_block, bad_page);

    // Subsequent writePage retires the now-bad block. The page already written
    // in it (page 0) is RELOCATED to the next block rather than orphaned (#371),
    // and the current write lands right after the relocated page.
    ASSERT_EQ(fl.writePage(buf.data()), Status::Ok);
    EXPECT_EQ(fl.bitmap().get(bad_block), BLOCK_BAD);
    EXPECT_TRUE(nand.isBlockBad(bad_block));
    EXPECT_EQ(fl.salvagedBlockCount(), 1u);  // one page relocated, not lost

    // Next write position: next-block page 2 — page 0 holds the salvaged page,
    // page 1 holds the write that hit the bad page, so the cursor is at page 2.
    const uint32_t next_written_rel = fl.activePagesWritten();
    EXPECT_EQ(next_written_rel, (next_rel / NAND_PAGES_PER_BLK + 1) * NAND_PAGES_PER_BLK + 2);
}

TEST(TRFlightLogWrite, OverflowExtendSucceedsWhenAdjacentFree) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    TR_FlightLog::Config cfg;
    cfg.prealloc_blocks = 4;   // tiny flight, easy to overrun
    cfg.extend_blocks   = 2;
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);

    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    EXPECT_EQ(fl.activeBlockCount(), 4u);

    // Fill the entire prealloc range: 4 blocks * 64 pages = 256 pages.
    std::vector<uint8_t> buf(NAND_PAGE_SIZE, 0x11);
    for (int i = 0; i < 4 * static_cast<int>(NAND_PAGES_PER_BLK); ++i) {
        ASSERT_EQ(fl.writePage(buf.data()), Status::Ok);
    }

    // One more write triggers the extend path.
    EXPECT_EQ(fl.overflowExtensionCount(), 0u);
    ASSERT_EQ(fl.writePage(buf.data()), Status::Ok);
    EXPECT_EQ(fl.activeBlockCount(), 6u);
    EXPECT_EQ(fl.overflowExtensionCount(), 1u);
}

TEST(TRFlightLogWrite, OverflowExtendFailsWhenRegionExhausted) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    TR_FlightLog::Config cfg;
    cfg.flight_region_start = 32;
    cfg.flight_region_end   = 36;    // only 4 blocks in the region
    cfg.prealloc_blocks     = 4;
    cfg.extend_blocks       = 2;
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);

    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    std::vector<uint8_t> buf(NAND_PAGE_SIZE, 0x22);
    for (int i = 0; i < 4 * static_cast<int>(NAND_PAGES_PER_BLK); ++i) {
        ASSERT_EQ(fl.writePage(buf.data()), Status::Ok);
    }
    EXPECT_EQ(fl.writePage(buf.data()), Status::NoSpace);
}

TEST(TRFlightLogWrite, OverflowExtendFailsWhenAdjacentAllocated) {
    // A stored flight right after the active range: extension has no
    // contiguous room. (#1758: BAD blocks used to stand in for one here; the
    // extension now steps over them, as ARunOfBadBlocksLongerThanAnExtension
    // IsSteppedOver shows.)
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    TR_FlightLog::Config cfg;
    cfg.prealloc_blocks     = 4;
    cfg.extend_blocks       = 2;
    cfg.flight_region_start = 32;
    cfg.flight_region_end   = 40;   // two 4-block flights
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);

    std::vector<uint8_t> buf(NAND_PAGE_SIZE, 0x33);
    const int pages = 4 * static_cast<int>(NAND_PAGES_PER_BLK);
    uint32_t id = 0;
    for (const char* name : {"a.bin", "b.bin"}) {   // [32, 36) and [36, 40), kept whole
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
        for (int i = 0; i < pages; ++i) ASSERT_EQ(fl.writePage(buf.data()), Status::Ok);
        ASSERT_EQ(fl.finalizeFlight(name, (uint32_t)pages * (NAND_PAGE_SIZE - 16)), Status::Ok);
    }
    ASSERT_EQ(fl.deleteFlight("a.bin"), Status::Ok);

    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    ASSERT_EQ(fl.activeStartBlock(), 32u);
    for (int i = 0; i < pages; ++i) ASSERT_EQ(fl.writePage(buf.data()), Status::Ok);
    EXPECT_EQ(fl.writePage(buf.data()), Status::NoSpace);
    EXPECT_EQ(fl.overflowExtensionCount(), 0u);
    EXPECT_EQ(fl.index().findByFilename("b.bin")->start_block, 36u) << "b is untouched";
}

TEST(TRFlightLogPrepare, PicksNextRangeAfterFirstAllocation) {
    // Prepare+finalize a first flight, then prepare again — the second
    // range should start right after the first flight's TRIMMED extent.
    // finalizeFlight releases unused tail blocks (#74), so a tiny first
    // flight (1000 B = 1 page = 1 block) only keeps 1 block, freeing
    // blocks 1..255 for the next prepareFlight to pick from.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    TR_FlightLog::Config cfg;
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);

    uint32_t first_id = 0;
    ASSERT_EQ(fl.prepareFlight(first_id), Status::Ok);
    ASSERT_EQ(fl.finalizeFlight("flight_001.bin", 1000), Status::Ok);

    uint32_t second_id = 0;
    ASSERT_EQ(fl.prepareFlight(second_id), Status::Ok);
    EXPECT_EQ(fl.activeStartBlock(),
              cfg.flight_region_start + 1u);
}

// ================================================================
// finalizeFlight + listFlights + readFlightPage
// ================================================================

TEST(TRFlightLogFinalize, RefusesWhenNoFlightActive) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    EXPECT_EQ(fl.finalizeFlight("x.bin", 0), Status::Error);
}

TEST(TRFlightLogFinalize, AppendsEntryAndClearsActiveState) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);

    std::vector<uint8_t> page(NAND_PAGE_SIZE, 0x77);
    for (int i = 0; i < 5; ++i) ASSERT_EQ(fl.writePage(page.data()), Status::Ok);

    ASSERT_EQ(fl.finalizeFlight("flight_001.bin", 5 * NAND_PAGE_SIZE), Status::Ok);
    EXPECT_FALSE(fl.isFlightActive());
    EXPECT_EQ(fl.activeFlightId(), 0u);
    EXPECT_EQ(fl.index().size(), 1u);

    auto* e = fl.index().findByFilename("flight_001.bin");
    ASSERT_NE(e, nullptr);
    EXPECT_EQ(e->flight_id, id);
    // n_blocks reflects the trimmed extent (#74). final_bytes=5*2048=10240
    // payload bytes / 2032 B per page = 6 logical pages, /64 pages per
    // block = 1 block. The remaining 255 prealloc blocks are released.
    EXPECT_EQ(e->n_blocks, 1u);
    EXPECT_EQ(e->final_bytes, 5u * NAND_PAGE_SIZE);
}

TEST(TRFlightLogFinalize, PersistsIndexAcrossReboot) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    {
        TR_FlightLog fl;
        ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
        uint32_t id = 0;
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
        ASSERT_EQ(fl.finalizeFlight("flight_001.bin", 1234), Status::Ok);
    }
    TR_FlightLog fl2;
    ASSERT_EQ(fl2.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    EXPECT_EQ(fl2.index().size(), 1u);
    EXPECT_STREQ(fl2.index().at(0).filename, "flight_001.bin");
}

// #398: when the bitmap store comes up empty but the index survives on NAND
// (fresh chip, NVS wipe, or the one-time NVS->NAND bitmap migration), begin()
// must reconstruct the ALLOCATED state of every indexed flight from the index
// — otherwise findContiguousFree (bitmap-only) hands out blocks that still hold
// a flight and the next flight overwrites it.
TEST(TRFlightLogMigration, FreshBitmapReconstructsAllocationsFromIndex) {
    FakeNandBackend nand;
    MemoryBitmapStore store;

    // Session 1: log a flight so its block range lands in the on-NAND index.
    {
        TR_FlightLog fl;
        ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
        uint32_t id = 0;
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
        ASSERT_EQ(fl.finalizeFlight("flight_001.bin", 5 * NAND_PAGE_SIZE), Status::Ok);
    }

    // Simulate the migration: bitmap persistence is gone, index stays on NAND.
    store.forgetSaved();

    TR_FlightLog fl2;
    ASSERT_EQ(fl2.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    ASSERT_EQ(fl2.index().size(), 1u);
    const auto& e = fl2.index().at(0);

    // The indexed flight's blocks must read ALLOCATED, not FREE.
    for (uint32_t b = e.start_block; b < e.start_block + e.n_blocks; ++b) {
        EXPECT_EQ(fl2.bitmap().get(b), BLOCK_ALLOCATED) << "reconstructed block " << b;
    }

    // And a fresh flight must be allocated clear of the existing one.
    uint32_t id2 = 0;
    ASSERT_EQ(fl2.prepareFlight(id2), Status::Ok);
    const uint32_t nb  = fl2.activeBlockCount();
    const uint32_t sb  = fl2.activeStartBlock();
    const bool disjoint = (sb + nb <= e.start_block) ||
                          (sb >= static_cast<uint32_t>(e.start_block) + e.n_blocks);
    EXPECT_TRUE(disjoint) << "new flight [" << sb << "," << (sb + nb)
                          << ") overlaps existing [" << e.start_block << ","
                          << (e.start_block + e.n_blocks) << ")";
}

// #398: a device migrated by an EARLIER build persisted a bitmap that lacks the
// index reconciliation, so it comes up "restored" but missing existing flights'
// allocations. begin() must self-heal it on a restored boot too (not only on a
// fresh seed) and re-persist the corrected bitmap.
TEST(TRFlightLogMigration, RestoredBitmapMissingAllocationIsSelfHealed) {
    FakeNandBackend nand;
    MemoryBitmapStore store;

    // Session 1: one flight -> its range lands in the on-NAND index.
    {
        TR_FlightLog fl;
        ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
        uint32_t id = 0;
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
        ASSERT_EQ(fl.finalizeFlight("flight_001.bin", 5 * NAND_PAGE_SIZE), Status::Ok);
    }

    // Overwrite the store with an all-FREE bitmap while the index survives on
    // NAND — exactly the state left by a pre-reconciliation build's migration.
    {
        BlockStateBitmap blank;  // all FREE
        blank.setBlockCount(G.blocks);
        uint8_t buf[BlockStateBitmap::SERIALIZED_SIZE_MAX];
        // Runtime length, not sizeof: a MAX-length blob would fail the
        // exact-length load at gd1g and silently flip this test onto the
        // fresh-seed path instead of the restore path it exists to cover.
        blank.serializeTo(buf, blank.serializedSize());
        store.save(buf, blank.serializedSize());
    }
    const size_t saves_before = store.saveCount();

    // Restored boot: bitmap loads but is missing flight_001 -> must self-heal.
    TR_FlightLog fl2;
    ASSERT_EQ(fl2.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    ASSERT_EQ(fl2.index().size(), 1u);
    const auto& e = fl2.index().at(0);
    for (uint32_t b = e.start_block; b < e.start_block + e.n_blocks; ++b) {
        EXPECT_EQ(fl2.bitmap().get(b), BLOCK_ALLOCATED) << "healed block " << b;
    }
    EXPECT_GT(store.saveCount(), saves_before) << "self-heal must re-persist";

    uint32_t id2 = 0;
    ASSERT_EQ(fl2.prepareFlight(id2), Status::Ok);
    const uint32_t sb = fl2.activeStartBlock(), nb = fl2.activeBlockCount();
    const bool disjoint = (sb + nb <= e.start_block) ||
                          (sb >= static_cast<uint32_t>(e.start_block) + e.n_blocks);
    EXPECT_TRUE(disjoint);
}

TEST(TRFlightLogList, EmptyIndexReturnsZero) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    FlightIndexEntry out[10] = {};
    EXPECT_EQ(fl.listFlights(out, 10, 0, 10), 0u);
}

TEST(TRFlightLogList, PaginationSegments) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    TR_FlightLog::Config cfg;
    cfg.prealloc_blocks = 4;   // cheap flights so we can run many
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);

    for (int i = 0; i < 5; ++i) {
        uint32_t id = 0;
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
        char name[20]; std::snprintf(name, sizeof(name), "flight_%03d.bin", i + 1);
        ASSERT_EQ(fl.finalizeFlight(name, 100 * (i + 1)), Status::Ok);
    }

    FlightIndexEntry p0[3] = {};
    FlightIndexEntry p1[3] = {};
    FlightIndexEntry p2[3] = {};

    EXPECT_EQ(fl.listFlights(p0, 3, /*page=*/0, /*per_page=*/3), 3u);
    EXPECT_STREQ(p0[0].filename, "flight_001.bin");
    EXPECT_STREQ(p0[2].filename, "flight_003.bin");

    EXPECT_EQ(fl.listFlights(p1, 3, /*page=*/1, /*per_page=*/3), 2u);
    EXPECT_STREQ(p1[0].filename, "flight_004.bin");
    EXPECT_STREQ(p1[1].filename, "flight_005.bin");

    EXPECT_EQ(fl.listFlights(p2, 3, /*page=*/2, /*per_page=*/3), 0u);
}

TEST(TRFlightLogRead, UnknownFilenameReturnsNotFound) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    uint8_t buf[64];
    size_t out_len = 0;
    EXPECT_EQ(fl.readFlightPage("nope.bin", 0, buf, sizeof(buf), out_len),
              Status::NotFound);
    EXPECT_EQ(out_len, 0u);
}

// readFlightPage is now PageHeader-aware: logical offsets index into the
// concatenated payload stream produced by writeFrame, with 2032 payload
// bytes per physical NAND page.
const uint32_t PAYLOAD_PER_PAGE = NAND_PAGE_SIZE - 16;  // 4080 legacy / 2032 GD5F  // sizeof(PageHeader)

TEST(TRFlightLogRead, OffsetPastEndReturnsEOF) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    std::vector<uint8_t> payload(PAYLOAD_PER_PAGE, 0x88);
    ASSERT_EQ(fl.writeFrame(payload.data(), payload.size()), Status::Ok);
    ASSERT_EQ(fl.finalizeFlight("f.bin", PAYLOAD_PER_PAGE), Status::Ok);

    uint8_t out[16];
    size_t out_len = 42;
    EXPECT_EQ(fl.readFlightPage("f.bin", PAYLOAD_PER_PAGE,
                                 out, sizeof(out), out_len),
              Status::Ok);
    EXPECT_EQ(out_len, 0u);
}

TEST(TRFlightLogRead, RoundTripMatchesWrittenBytes) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);

    // Write 3 distinct payloads via writeFrame. Each frame is PAYLOAD_PER_PAGE
    // bytes so the read-side mapping is 1 frame = 1 physical page.
    std::vector<uint8_t> p0(PAYLOAD_PER_PAGE, 0xAA);
    std::vector<uint8_t> p1(PAYLOAD_PER_PAGE, 0xBB);
    std::vector<uint8_t> p2(PAYLOAD_PER_PAGE, 0xCC);
    for (auto& buf : {&p0, &p1, &p2}) {
        ASSERT_EQ(fl.writeFrame(buf->data(), buf->size()), Status::Ok);
    }
    ASSERT_EQ(fl.finalizeFlight("f.bin", 3 * PAYLOAD_PER_PAGE), Status::Ok);

    // Read each frame's payload back via the logical offset stream.
    for (uint32_t p = 0; p < 3; ++p) {
        std::vector<uint8_t> out(PAYLOAD_PER_PAGE);
        size_t out_len = 0;
        ASSERT_EQ(fl.readFlightPage("f.bin", p * PAYLOAD_PER_PAGE,
                                     out.data(), out.size(), out_len),
                  Status::Ok);
        EXPECT_EQ(out_len, PAYLOAD_PER_PAGE);
        uint8_t expected = (p == 0) ? 0xAA : (p == 1) ? 0xBB : 0xCC;
        for (auto b : out) EXPECT_EQ(b, expected) << "page " << p;
    }
}

// V10 pre-flight review (2026-11-18): a factory-bad block in an extension's
// window used to end the log for the rest of the flight (NoSpace on every
// later page). The extension now steps over it, as the writer, the reader and
// recovery already step over a block that went bad mid-flight.
TEST(TRFlightLogRead, ExtensionStepsOverABadBlockAndReadsBackIntact) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    TR_FlightLog::Config cfg;
    cfg.prealloc_blocks = 4;
    cfg.extend_blocks   = 2;
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
    const uint32_t bad = cfg.flight_region_start + cfg.prealloc_blocks;   // first block of the first extension
    ASSERT_EQ(fl.markBlockBad(bad), Status::Ok);

    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    ASSERT_EQ(fl.activeStartBlock(), cfg.flight_region_start);

    const uint32_t n_pages = 7 * NAND_PAGES_PER_BLK;   // past the bad block and two extensions
    std::vector<uint8_t> frame(PAYLOAD_PER_PAGE);
    for (uint32_t p = 0; p < n_pages; ++p) {
        std::memset(frame.data(), 0, frame.size());
        std::memcpy(frame.data(), &p, sizeof(p));
        ASSERT_EQ(fl.writeFrame(frame.data(), frame.size()), Status::Ok) << "page " << p;
    }
    EXPECT_EQ(fl.bitmap().get(bad), BLOCK_BAD);
    ASSERT_EQ(fl.finalizeFlight("f.bin", n_pages * PAYLOAD_PER_PAGE), Status::Ok);

    std::vector<uint8_t> out(PAYLOAD_PER_PAGE);
    for (uint32_t p = 0; p < n_pages; ++p) {
        size_t out_len = 0;
        ASSERT_EQ(fl.readFlightPage("f.bin", p * PAYLOAD_PER_PAGE, out.data(), out.size(), out_len),
                  Status::Ok) << "page " << p;
        uint32_t tag = 0;
        std::memcpy(&tag, out.data(), sizeof(tag));
        ASSERT_EQ(tag, p) << "page " << p;
    }
}

// V10 pre-flight review (2026-11-18): first-fit put a new flight into the hole
// an evicted or deleted flight left, where it could only grow up to the next
// stored flight. It now starts where it can grow furthest.
TEST(TRFlightLogPrepare, NewFlightStartsWhereItCanGrowFurthest) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    TR_FlightLog::Config cfg;
    cfg.prealloc_blocks = 4;
    cfg.extend_blocks   = 2;
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
    std::vector<uint8_t> frame(PAYLOAD_PER_PAGE, 0x5A);

    uint32_t id = 0;   // flight A: six blocks at the region's start
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    for (uint32_t p = 0; p < 6 * NAND_PAGES_PER_BLK; ++p)
        ASSERT_EQ(fl.writeFrame(frame.data(), frame.size()), Status::Ok);
    ASSERT_EQ(fl.finalizeFlight("a.bin", 6 * NAND_PAGES_PER_BLK * PAYLOAD_PER_PAGE), Status::Ok);
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);   // flight B: one block right after it
    const uint32_t b_start = fl.activeStartBlock();
    ASSERT_EQ(b_start, cfg.flight_region_start + 6);
    ASSERT_EQ(fl.writeFrame(frame.data(), frame.size()), Status::Ok);
    ASSERT_EQ(fl.finalizeFlight("b.bin", PAYLOAD_PER_PAGE), Status::Ok);
    ASSERT_EQ(fl.deleteFlight("a.bin"), Status::Ok);   // a six-block hole below B

    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    EXPECT_EQ(fl.activeStartBlock(), b_start + 1) << "the open region after B, not A's hole";
}

TEST(TRFlightLogRead, ReadAcrossPageBoundary) {
    // Straddle a frame/page boundary to verify the mapping advances correctly.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);

    std::vector<uint8_t> p0(PAYLOAD_PER_PAGE, 0x11);
    std::vector<uint8_t> p1(PAYLOAD_PER_PAGE, 0x22);
    ASSERT_EQ(fl.writeFrame(p0.data(), p0.size()), Status::Ok);
    ASSERT_EQ(fl.writeFrame(p1.data(), p1.size()), Status::Ok);
    ASSERT_EQ(fl.finalizeFlight("f.bin", 2 * PAYLOAD_PER_PAGE), Status::Ok);

    // Read a window that starts 10 bytes before the end of page 0 and
    // extends 10 bytes into page 1 — should see both fill bytes.
    constexpr size_t STRADDLE = 20;
    std::vector<uint8_t> out(STRADDLE, 0);
    size_t out_len = 0;
    ASSERT_EQ(fl.readFlightPage("f.bin", PAYLOAD_PER_PAGE - 10,
                                 out.data(), out.size(), out_len),
              Status::Ok);
    // readFlightPage caps at one physical page at a time — confirms the
    // first half of the window comes back, the caller would re-issue for
    // the remainder.
    EXPECT_EQ(out_len, 10u);
    for (size_t i = 0; i < 10; ++i) EXPECT_EQ(out[i], 0x11) << i;

    // Second read, straight into page 1.
    ASSERT_EQ(fl.readFlightPage("f.bin", PAYLOAD_PER_PAGE,
                                 out.data(), out.size(), out_len),
              Status::Ok);
    EXPECT_EQ(out_len, STRADDLE);
    for (size_t i = 0; i < STRADDLE; ++i) EXPECT_EQ(out[i], 0x22) << i;
}

// ================================================================
// deleteFlight + renameFlight
// ================================================================

TEST(TRFlightLogDelete, RemovesEntryAndReleasesBlocks) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    TR_FlightLog::Config cfg;
    cfg.prealloc_blocks = 4;
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    const uint32_t start = fl.activeStartBlock();
    ASSERT_EQ(fl.finalizeFlight("flight_001.bin", 100), Status::Ok);
    EXPECT_EQ(fl.bitmap().get(start), BLOCK_ALLOCATED);

    ASSERT_EQ(fl.deleteFlight("flight_001.bin"), Status::Ok);
    EXPECT_EQ(fl.index().size(), 0u);
    for (uint32_t b = start; b < start + 4; ++b) {
        EXPECT_EQ(fl.bitmap().get(b), BLOCK_FREE) << "block " << b;
    }
}

TEST(TRFlightLogDelete, UnknownFilenameReturnsNotFound) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    EXPECT_EQ(fl.deleteFlight("nope.bin"), Status::NotFound);
}

TEST(TRFlightLogDelete, PreservesBadBlocksWithinFreedRange) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    TR_FlightLog::Config cfg;
    cfg.prealloc_blocks = 4;
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);

    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    const uint32_t start = fl.activeStartBlock();

    // Simulate a runtime program-fail that marked one block bad mid-flight.
    ASSERT_EQ(fl.markBlockBad(start + 1), Status::Ok);
    // Re-mark the other three ALLOCATED since markBlockBad only touches one;
    // the range was already allocated from prepareFlight so state is:
    //   [ALLOC, BAD, ALLOC, ALLOC]
    ASSERT_EQ(fl.finalizeFlight("flight_001.bin", 100), Status::Ok);
    ASSERT_EQ(fl.deleteFlight("flight_001.bin"), Status::Ok);

    EXPECT_EQ(fl.bitmap().get(start + 0), BLOCK_FREE);
    EXPECT_EQ(fl.bitmap().get(start + 1), BLOCK_BAD);   // sticky
    EXPECT_EQ(fl.bitmap().get(start + 2), BLOCK_FREE);
    EXPECT_EQ(fl.bitmap().get(start + 3), BLOCK_FREE);
}

TEST(TRFlightLogDelete, DeletedBlocksReusedByNextPrepare) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    TR_FlightLog::Config cfg;
    cfg.prealloc_blocks = 8;
    cfg.flight_region_end = cfg.flight_region_start + 8;  // only fits one flight
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);

    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    ASSERT_EQ(fl.finalizeFlight("flight_001.bin", 100), Status::Ok);

    // No room for a second flight without delete.
    uint32_t id2 = 0;
    EXPECT_EQ(fl.prepareFlight(id2), Status::NoSpace);

    // After delete, the second prepare succeeds — blocks are reclaimed.
    ASSERT_EQ(fl.deleteFlight("flight_001.bin"), Status::Ok);
    EXPECT_EQ(fl.prepareFlight(id2), Status::Ok);
}

TEST(TRFlightLogDelete, PersistsAcrossReboot) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    {
        TR_FlightLog fl;
        ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
        uint32_t id = 0;
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
        ASSERT_EQ(fl.finalizeFlight("flight_001.bin", 100), Status::Ok);
        ASSERT_EQ(fl.deleteFlight("flight_001.bin"), Status::Ok);
    }
    TR_FlightLog fl2;
    ASSERT_EQ(fl2.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    EXPECT_EQ(fl2.index().size(), 0u);
}

TEST(TRFlightLogRename, UpdatesFilenameInPlace) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    ASSERT_EQ(fl.finalizeFlight("flight_001.bin", 100), Status::Ok);

    ASSERT_EQ(fl.renameFlight("flight_001.bin",
                              "flight_20260422_143000.bin"), Status::Ok);
    EXPECT_EQ(fl.index().findByFilename("flight_001.bin"), nullptr);
    EXPECT_NE(fl.index().findByFilename("flight_20260422_143000.bin"), nullptr);
}

TEST(TRFlightLogRename, UnknownFilenameReturnsNotFound) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    EXPECT_EQ(fl.renameFlight("absent.bin", "whatever.bin"), Status::NotFound);
}

// ================================================================
// #315 rolling-buffer auto-eviction. When Config::auto_evict_oldest is set,
// prepareFlight reclaims space by deleting the oldest finalized flight(s) at
// arm time — until the new flight fits, an index slot is free, and the
// free-block headroom floor is restored. Off by default; never touches the
// active flight; fails loudly (NoSpace) when nothing eligible remains.
// ================================================================

namespace {
// Prepare + finalize a flight that KEEPS its whole prealloc range, so a small
// flight region fills predictably. finalizeFlight trims the tail to the pages
// actually spanned; passing final_bytes = (allocated blocks × block bytes)
// keeps every block. Returns prepare's status on prepare failure, else
// finalize's status.
Status flyFullFlight(TR_FlightLog& fl, const char* name) {
    uint32_t id = 0;
    Status st = fl.prepareFlight(id);
    if (st != Status::Ok) return st;
    const uint32_t full_bytes =
        fl.activeBlockCount() * NAND_PAGES_PER_BLK * NAND_PAGE_SIZE;
    return fl.finalizeFlight(name, full_bytes);
}

// A tiny flight region that fits exactly `n_flights` full flights of `prealloc`
// blocks each, so the "card full" boundary is deterministic.
TR_FlightLog::Config smallRegionCfg(uint16_t prealloc, uint16_t n_flights) {
    TR_FlightLog::Config cfg;
    cfg.prealloc_blocks     = prealloc;
    cfg.extend_blocks       = prealloc;   // unused here; keep it in-region
    cfg.flight_region_start = 32;
    cfg.flight_region_end   =
        static_cast<uint16_t>(32 + prealloc * n_flights);
    return cfg;
}
}  // namespace

TEST(TRFlightLogAutoEvict, EvictOldestUntilFitReclaimsAndRecords) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    auto cfg = smallRegionCfg(4, 3);
    cfg.auto_evict_oldest = true;   // target 0 → reclaim only just enough to fit
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);

    // Fill the card: 3 full flights, region now has no room for a 4th.
    ASSERT_EQ(flyFullFlight(fl, "flight_001.bin"), Status::Ok);
    ASSERT_EQ(flyFullFlight(fl, "flight_002.bin"), Status::Ok);
    ASSERT_EQ(flyFullFlight(fl, "flight_003.bin"), Status::Ok);
    ASSERT_EQ(fl.index().size(), 3u);

    // Arm a 4th: with auto-evict, prepareFlight reclaims the oldest (id 1) and
    // succeeds; the flight then finalizes normally.
    ASSERT_EQ(flyFullFlight(fl, "flight_004.bin"), Status::Ok);

    EXPECT_EQ(fl.autoEvictedCount(), 1u);
    EXPECT_EQ(fl.lastEvictedFlightId(), 1u);
    EXPECT_EQ(fl.index().findByFilename("flight_001.bin"), nullptr);  // evicted
    EXPECT_NE(fl.index().findByFilename("flight_002.bin"), nullptr);  // survives
    EXPECT_NE(fl.index().findByFilename("flight_004.bin"), nullptr);  // recorded
    EXPECT_EQ(fl.index().size(), 3u);  // rolled: 2, 3, 4
}

TEST(TRFlightLogAutoEvict, NeverEvictsActiveFlight) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    auto cfg = smallRegionCfg(4, 3);
    cfg.auto_evict_oldest = true;
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);

    // Two finalized flights, then a 3rd left ACTIVE (prepared, not finalized) so
    // the region is full with one flight in progress.
    ASSERT_EQ(flyFullFlight(fl, "flight_001.bin"), Status::Ok);
    ASSERT_EQ(flyFullFlight(fl, "flight_002.bin"), Status::Ok);
    uint32_t active_id = 0;
    ASSERT_EQ(fl.prepareFlight(active_id), Status::Ok);
    ASSERT_TRUE(fl.isFlightActive());
    const uint32_t active_start = fl.activeStartBlock();

    // A second prepareFlight while one is active must refuse (Error) BEFORE any
    // eviction — the active flight and both finalized flights stay untouched.
    uint32_t id2 = 0;
    EXPECT_EQ(fl.prepareFlight(id2), Status::Error);
    EXPECT_EQ(fl.autoEvictedCount(), 0u);
    EXPECT_EQ(fl.index().size(), 2u);
    EXPECT_NE(fl.index().findByFilename("flight_001.bin"), nullptr);
    EXPECT_NE(fl.index().findByFilename("flight_002.bin"), nullptr);
    for (uint32_t b = active_start; b < active_start + 4; ++b) {
        EXPECT_EQ(fl.bitmap().get(b), BLOCK_ALLOCATED) << "block " << b;
    }
}

TEST(TRFlightLogAutoEvict, IndexFullTriggersEviction) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    TR_FlightLog::Config cfg;
    cfg.prealloc_blocks     = 1;
    cfg.flight_region_start = 32;
    cfg.flight_region_end   = 32 + 200;   // ample block space — index is the limit
    cfg.auto_evict_oldest   = true;
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);

    // Fill the index to capacity (128); block space is NOT the constraint.
    for (size_t i = 0; i < FlightIndex::MAX_ENTRIES; ++i) {
        char name[24];
        std::snprintf(name, sizeof(name), "flight_%03zu.bin", i);
        ASSERT_EQ(flyFullFlight(fl, name), Status::Ok);
    }
    ASSERT_EQ(fl.index().size(), FlightIndex::MAX_ENTRIES);

    // One more flight: blocks are available but the index is full. Auto-evict
    // must reclaim an index slot (deleting the oldest) so this flight records.
    ASSERT_EQ(flyFullFlight(fl, "flight_new.bin"), Status::Ok);
    EXPECT_EQ(fl.autoEvictedCount(), 1u);
    EXPECT_EQ(fl.lastEvictedFlightId(), 1u);  // flight_000 got flight_id 1
    EXPECT_EQ(fl.index().size(), FlightIndex::MAX_ENTRIES);  // still full, rolled
    EXPECT_EQ(fl.index().findByFilename("flight_000.bin"), nullptr);
    EXPECT_NE(fl.index().findByFilename("flight_new.bin"), nullptr);
}

TEST(TRFlightLogAutoEvict, NoEligibleFlightStillFailsLoud) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    TR_FlightLog::Config cfg;
    cfg.prealloc_blocks     = 4;
    cfg.flight_region_start = 32;
    cfg.flight_region_end   = 40;         // 8 blocks
    cfg.auto_evict_oldest   = true;
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);

    // Fragment the region so no 4-block contiguous free run exists, with an
    // EMPTY index (nothing eligible to evict).
    ASSERT_EQ(fl.markBlockBad(34), Status::Ok);
    ASSERT_EQ(fl.markBlockBad(38), Status::Ok);

    uint32_t id = 0;
    EXPECT_EQ(fl.prepareFlight(id), Status::NoSpace);  // loud, not a silent no-op
    EXPECT_EQ(fl.autoEvictedCount(), 0u);
    EXPECT_FALSE(fl.isFlightActive());
}

TEST(TRFlightLogAutoEvict, DisabledByDefaultLeavesFullCardFailing) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    auto cfg = smallRegionCfg(4, 3);   // auto_evict_oldest stays false (default)
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);

    ASSERT_EQ(flyFullFlight(fl, "flight_001.bin"), Status::Ok);
    ASSERT_EQ(flyFullFlight(fl, "flight_002.bin"), Status::Ok);
    ASSERT_EQ(flyFullFlight(fl, "flight_003.bin"), Status::Ok);

    uint32_t id = 0;
    EXPECT_EQ(fl.prepareFlight(id), Status::NoSpace);
    EXPECT_EQ(fl.autoEvictedCount(), 0u);
    EXPECT_EQ(fl.index().size(), 3u);  // nothing deleted
}

TEST(TRFlightLogAutoEvict, FreeTargetReclaimsMultipleFlights) {
    // Fill the region completely with auto-evict OFF, then reboot with the
    // headroom floor ON so the first arm faces a full card and must evict
    // MULTIPLE oldest flights at once to reach the target (not just enough to
    // fit one prealloc). (With the floor on during a fill, eviction instead
    // happens incrementally per-arm — the steady-state rolling buffer — which
    // never presents a full card to a single arm; this reboot isolates the
    // batch-reclaim path.)
    FakeNandBackend nand;
    MemoryBitmapStore store;
    {
        TR_FlightLog fl;
        auto cfg = smallRegionCfg(4, 6);   // region fits 6 full flights
        ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
        for (int i = 1; i <= 6; ++i) {
            char name[24];
            std::snprintf(name, sizeof(name), "flight_%03d.bin", i);
            ASSERT_EQ(flyFullFlight(fl, name), Status::Ok);
        }
        ASSERT_EQ(fl.index().size(), 6u);  // region full
    }

    TR_FlightLog fl2;
    auto cfg2 = smallRegionCfg(4, 6);
    cfg2.auto_evict_oldest = true;
    cfg2.auto_evict_target_free_blocks = 8;  // keep 2 flights' worth free
    ASSERT_EQ(fl2.begin(nand, cfg2, &store), Status::Ok);
    ASSERT_EQ(fl2.index().size(), 6u);       // full card carried across reboot

    // First arm: reaching the 8-free-block floor requires evicting the two
    // oldest flights (ids 1 and 2), not just the single one needed to fit.
    uint32_t id = 0;
    ASSERT_EQ(fl2.prepareFlight(id), Status::Ok);
    EXPECT_EQ(fl2.autoEvictedCount(), 2u);
    EXPECT_EQ(fl2.lastEvictedFlightId(), 2u);
    EXPECT_EQ(fl2.index().findByFilename("flight_001.bin"), nullptr);
    EXPECT_EQ(fl2.index().findByFilename("flight_002.bin"), nullptr);
    EXPECT_NE(fl2.index().findByFilename("flight_003.bin"), nullptr);
}

TEST(TRFlightLogAutoEvict, DeferredPrepareAlsoEvicts) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    auto cfg = smallRegionCfg(4, 3);
    cfg.auto_evict_oldest = true;
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
    ASSERT_EQ(flyFullFlight(fl, "flight_001.bin"), Status::Ok);
    ASSERT_EQ(flyFullFlight(fl, "flight_002.bin"), Status::Ok);
    ASSERT_EQ(flyFullFlight(fl, "flight_003.bin"), Status::Ok);

    // The Core-0 deferred path (requestPrepareFlight + service) runs the same
    // prepareFlightLocked, so it must evict too.
    fl.requestPrepareFlight();
    uint32_t id = 0;
    Status st = Status::Error;
    EXPECT_TRUE(fl.servicePendingPrepareFlight(id, st));
    EXPECT_EQ(st, Status::Ok);
    EXPECT_TRUE(fl.isFlightActive());
    EXPECT_EQ(fl.autoEvictedCount(), 1u);
    EXPECT_EQ(fl.lastEvictedFlightId(), 1u);
}

TEST(TRFlightLogAutoEvict, EvictionPersistsAcrossReboot) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    auto cfg = smallRegionCfg(4, 3);
    cfg.auto_evict_oldest = true;
    {
        TR_FlightLog fl;
        ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
        ASSERT_EQ(flyFullFlight(fl, "flight_001.bin"), Status::Ok);
        ASSERT_EQ(flyFullFlight(fl, "flight_002.bin"), Status::Ok);
        ASSERT_EQ(flyFullFlight(fl, "flight_003.bin"), Status::Ok);
        ASSERT_EQ(flyFullFlight(fl, "flight_004.bin"), Status::Ok);  // evicts 001
        ASSERT_EQ(fl.autoEvictedCount(), 1u);
    }
    // Reboot: the eviction (index remove + bitmap free) was persisted.
    TR_FlightLog fl2;
    ASSERT_EQ(fl2.begin(nand, cfg, &store), Status::Ok);
    EXPECT_EQ(fl2.index().findByFilename("flight_001.bin"), nullptr);
    EXPECT_NE(fl2.index().findByFilename("flight_004.bin"), nullptr);
    EXPECT_EQ(fl2.index().size(), 3u);
    EXPECT_EQ(fl2.autoEvictedCount(), 0u);  // per-session counter resets on begin
}

// ================================================================
// #1758: the room a flight gets. A flight is one contiguous range and nothing
// evicts in flight, so on a card that has filled, its log ends at the next
// stored flight or the region end. The arm now clears a room target unbroken
// (oldest first), the last extension takes the blocks short of a stored
// flight or the region end, and flightRoom() predicts the arm exactly.
// ================================================================

namespace {
// The OC's configuration (out_computer main.cpp) on this geometry.
TR_FlightLog::Config ocCfg() {
    TR_FlightLog::Config cfg;
    cfg.prealloc_blocks   = 80;
    cfg.flight_region_end = static_cast<uint16_t>(NAND_BLOCK_COUNT - 4);
    for (int i = 0; i < 4; ++i)
        cfg.metadata_blocks[i] = static_cast<uint16_t>(NAND_BLOCK_COUNT - 4 + i);
    const uint32_t region = cfg.flight_region_end - cfg.flight_region_start;
    cfg.auto_evict_oldest             = true;
    cfg.auto_evict_target_free_blocks = static_cast<uint16_t>(region * 10u / 100u);
    cfg.auto_evict_target_room_blocks = static_cast<uint16_t>(region / 5u);
    return cfg;
}

// The page these harnesses write. writePage() runs the same allocation path as
// writeFrame() (writePageLocked: extensions, NoSpace) without the per-page
// CRC, which dominates a card-sized run in a Debug build.
const std::vector<uint8_t>& roomPage() {
    static const std::vector<uint8_t> page(NAND_PAGE_SIZE, 0x5A);
    return page;
}

// One flight as the flush task logs it: arm, write pages until `blocks` worth
// are in or the log refuses one, finalize. Returns the pages logged.
uint32_t logFlight(TR_FlightLog& fl, uint32_t blocks, const char* name) {
    uint32_t id = 0;
    if (fl.prepareFlight(id) != Status::Ok) return 0;
    const uint32_t want = blocks * NAND_PAGES_PER_BLK;
    uint32_t pages = 0;
    while (pages < want && fl.writePage(roomPage().data()) == Status::Ok) ++pages;
    EXPECT_EQ(fl.finalizeFlight(name, pages * PAYLOAD_PER_PAGE), Status::Ok);
    return pages;
}

// Flies the card through `fills` region-fulls of flights whose sizes `next()`
// gives, checking at every arm that flightRoom() predicted it. Returns how
// many flights logged fewer pages than they wanted.
template <class Next>
uint32_t flyCard(TR_FlightLog& fl, uint32_t fills, Next next, uint32_t* flights_out = nullptr) {
    const auto& cfg = fl.config();
    const uint32_t region = cfg.flight_region_end - cfg.flight_region_start;
    uint32_t written = 0, flights = 0, cut = 0;
    while (written < fills * region) {
        const uint32_t blocks = next();
        const TR_FlightLog::FlightRoom planned = fl.flightRoom();
        const uint32_t evicted_before = fl.autoEvictedCount();
        uint32_t id = 0;
        if (fl.prepareFlight(id) != Status::Ok) { ADD_FAILURE() << "arm refused"; break; }
        EXPECT_EQ(fl.autoEvictedCount() - evicted_before, planned.evictions) << "flight " << flights;
        const TR_FlightLog::FlightRoom actual = fl.flightRoom();
        EXPECT_EQ(actual.room_blocks, planned.room_blocks) << "flight " << flights;
        EXPECT_EQ(fl.regionFreeBlocks() + cfg.prealloc_blocks, planned.region_free_blocks)
            << "flight " << flights;
        const uint32_t want = blocks * NAND_PAGES_PER_BLK;
        uint32_t pages = 0;
        while (pages < want && fl.writePage(roomPage().data()) == Status::Ok) ++pages;
        char name[24];
        std::snprintf(name, sizeof(name), "f%04u.bin", (unsigned)flights);
        EXPECT_EQ(fl.finalizeFlight(name, pages * PAYLOAD_PER_PAGE), Status::Ok);
        if (pages < want) {
            ++cut;
            // a cut flight still filled every block of its room
            EXPECT_EQ(pages, actual.room_blocks * NAND_PAGES_PER_BLK) << "flight " << flights;
        }
        written += (pages + NAND_PAGES_PER_BLK - 1) / NAND_PAGES_PER_BLK;
        ++flights;
    }
    if (flights_out) *flights_out = flights;
    return cut;
}
}  // namespace

TEST(TRFlightLogRoom, OnAFullCardEveryFlightWithinItsRoomIsLoggedWhole) {
    // Random flights up to the room target, two region-fulls: the card fills,
    // eviction rolls, and every flight lands whole.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, ocCfg(), &store), Status::Ok);
    const uint32_t target = fl.config().auto_evict_target_room_blocks;
    uint32_t seed = 1758;
    uint32_t flights = 0;
    const uint32_t cut = flyCard(fl, 2, [&] {
        seed = seed * 1103515245u + 12345u;
        return 1u + (seed >> 8) % target;
    }, &flights);
    EXPECT_EQ(cut, 0u);
    EXPECT_GT(fl.autoEvictedCount(), 0u) << "the card never filled";
    EXPECT_GT(flights, 6u);
}

TEST(TRFlightLogRoom, TheIssuesShortThenLongFlightsAreLoggedWhole) {
    // #1758's case: a 10 MB flight, then a long one, over and over (on the V10
    // board 77 and ~335 blocks, inside its 402-block room). Each long one used
    // to stop where eviction's hole ended.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, ocCfg(), &store), Status::Ok);
    const uint32_t region = fl.config().flight_region_end - fl.config().flight_region_start;
    bool longer = false;
    const uint32_t cut = flyCard(fl, 2, [&] { longer = !longer; return longer ? 77u : region / 6u; });
    EXPECT_EQ(cut, 0u);
}

TEST(TRFlightLogRoom, BeforeThisFixFlightsWithinTheRoomWereCut) {
    // The first test's flights with only the 10% total floor (the room target
    // off): the harness reproduces #1758. With it on, none is cut.
    for (bool room_target : {false, true}) {
        FakeNandBackend nand;
        MemoryBitmapStore store;
        TR_FlightLog fl;
        auto cfg = ocCfg();
        const uint32_t target = cfg.auto_evict_target_room_blocks;
        if (!room_target) cfg.auto_evict_target_room_blocks = 0;
        ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
        uint32_t seed = 1758;
        const uint32_t cut = flyCard(fl, 2, [&] {
            seed = seed * 1103515245u + 12345u;
            return 1u + (seed >> 8) % target;
        });
        if (room_target) EXPECT_EQ(cut, 0u);
        else             EXPECT_GT(cut, 0u);
    }
}

TEST(TRFlightLogRoom, AFlightLongerThanItsRoomFillsEveryBlockOfIt) {
    // A full card, then a flight longer than anything: it gets the room the arm
    // promised and logs into every block of it, the last short window included.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, ocCfg(), &store), Status::Ok);
    uint32_t seed = 7;
    const uint32_t target = fl.config().auto_evict_target_room_blocks;
    flyCard(fl, 1, [&] { seed = seed * 1103515245u + 12345u; return 1u + (seed >> 8) % target; });
    for (int i = 0; i < 2; ++i) {
        const uint32_t room = fl.flightRoom().room_blocks;
        ASSERT_GE(room, target);
        char name[24];
        std::snprintf(name, sizeof(name), "long%d.bin", i);
        EXPECT_EQ(logFlight(fl, 2 * fl.config().flight_region_end, name), room * NAND_PAGES_PER_BLK);
    }
}

TEST(TRFlightLogRoom, TheArmClearsItsRoomOldestFirst) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    {
        TR_FlightLog fl;
        auto cfg = smallRegionCfg(4, 6);   // six full 4-block flights fill it
        ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
        for (int i = 1; i <= 6; ++i) {
            char name[24];
            std::snprintf(name, sizeof(name), "flight_%03d.bin", i);
            ASSERT_EQ(flyFullFlight(fl, name), Status::Ok);
        }
    }
    TR_FlightLog fl;
    auto cfg = smallRegionCfg(4, 6);
    cfg.auto_evict_oldest             = true;
    cfg.auto_evict_target_room_blocks = 10;   // three flights' worth, unbroken
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
    const TR_FlightLog::FlightRoom planned = fl.flightRoom();
    EXPECT_EQ(planned.evictions, 3u);
    EXPECT_EQ(planned.room_blocks, 12u);
    EXPECT_EQ(fl.index().size(), 6u) << "planning deletes nothing";
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    EXPECT_EQ(fl.autoEvictedCount(), 3u);
    EXPECT_EQ(fl.lastEvictedFlightId(), 3u);
    EXPECT_NE(fl.index().findByFilename("flight_004.bin"), nullptr);
    EXPECT_EQ(fl.activeStartBlock(), cfg.flight_region_start);
    EXPECT_EQ(fl.flightRoom().room_blocks, 12u);
}

TEST(TRFlightLogRoom, ARoomTargetPastTheRegionIsClamped) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    auto cfg = smallRegionCfg(4, 6);
    cfg.auto_evict_oldest             = true;
    cfg.auto_evict_target_room_blocks = 60000;
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
    for (int i = 1; i <= 3; ++i) {
        char name[24];
        std::snprintf(name, sizeof(name), "flight_%03d.bin", i);
        ASSERT_EQ(flyFullFlight(fl, name), Status::Ok) << "each arm clears the whole region";
    }
    EXPECT_EQ(fl.index().size(), 1u);
}

TEST(TRFlightLogRoom, FlightRoomWithoutEvictionIsTheRoomiestStretch) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    auto cfg = smallRegionCfg(4, 6);
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
    EXPECT_EQ(fl.flightRoom().room_blocks, 24u);
    ASSERT_EQ(flyFullFlight(fl, "a.bin"), Status::Ok);
    const TR_FlightLog::FlightRoom r = fl.flightRoom();
    EXPECT_EQ(r.room_blocks, 20u);
    EXPECT_EQ(r.region_free_blocks, 20u);
    EXPECT_EQ(r.evictions, 0u);
}

TEST(TRFlightLogRoom, FlightRoomIsZeroBeforeBegin) {
    TR_FlightLog fl;
    const TR_FlightLog::FlightRoom r = fl.flightRoom();
    EXPECT_EQ(r.room_blocks, 0u);
    EXPECT_EQ(r.region_free_blocks, 0u);
    EXPECT_EQ(r.evictions, 0u);
}

TEST(TRFlightLogRoom, TwoFlightsSharingAnIdArePlannedInTheArmsOrder) {
    // Two stored flights can share an id: a flight armed before the deferred
    // recovery adopts an orphan whose first pages could not be read at boot
    // (a transient read fault hides its id) takes the same one. The plan must
    // take them in evictOldestLocked's order (the first in the index), or
    // flightRoom() promises a room the arm misses: at a 12-block target,
    // taking the orphan first plans 12 blocks where the arm, deleting a.bin,
    // gets 16.
    const auto base = [] {
        auto cfg = smallRegionCfg(4, 7);   // [32, 60)
        cfg.extend_blocks = 4;
        return cfg;
    };
    for (uint16_t target : {8, 12, 16, 20}) {
        FakeNandBackend nand;
        MemoryBitmapStore store;
        {
            TR_FlightLog fl;
            ASSERT_EQ(fl.begin(nand, base(), &store), Status::Ok);
            for (const char* name : {"x.bin", "y.bin", "z.bin", "w.bin"})
                ASSERT_EQ(logFlight(fl, 4, name), 4u * NAND_PAGES_PER_BLK);
            uint32_t id = 0;
            ASSERT_EQ(fl.prepareFlight(id), Status::Ok);   // id 5: cut off by a reboot
            std::vector<uint8_t> frame(PAYLOAD_PER_PAGE, 0x33);
            for (uint32_t p = 0; p < 4 * NAND_PAGES_PER_BLK; ++p)
                ASSERT_EQ(fl.writeFrame(frame.data(), frame.size()), Status::Ok);
        }
        {
            TR_FlightLog fl;
            auto cfg = base();
            cfg.defer_recovery = true;
            for (uint32_t blk = 48; blk < 52; ++blk) nand.injectReadErrorPersistent(blk, 0);
            ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);   // the orphan's id unseen
            nand.clearReadErrors();
            ASSERT_EQ(fl.deleteFlight("x.bin"), Status::Ok);
            ASSERT_EQ(fl.deleteFlight("y.bin"), Status::Ok);
            ASSERT_EQ(logFlight(fl, 8, "a.bin"), 8u * NAND_PAGES_PER_BLK);   // id 5 again, [32, 40)
            ASSERT_EQ(fl.runDeferredRecovery(), Status::Ok);                 // the orphan, id 5, [48, 52)
            ASSERT_EQ(logFlight(fl, 4, "b.bin"), 4u * NAND_PAGES_PER_BLK);
            size_t fives = 0;
            for (size_t i = 0; i < fl.index().size(); ++i) fives += fl.index().at(i).flight_id == 5u;
            ASSERT_EQ(fives, 2u) << "the layout this test needs";
        }
        TR_FlightLog fl;
        auto cfg = base();
        cfg.auto_evict_oldest             = true;
        cfg.auto_evict_target_room_blocks = target;
        ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
        const TR_FlightLog::FlightRoom planned = fl.flightRoom();
        uint32_t id = 0;
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
        EXPECT_EQ(fl.autoEvictedCount(), planned.evictions) << "target " << target;
        EXPECT_EQ(fl.flightRoom().room_blocks, planned.room_blocks) << "target " << target;
    }
}

TEST(TRFlightLogRoom, AnUnmetTargetDeletesOnlyWhatBuysRoom) {
    // An orphaned run the deferred recovery has not adopted yet splits the
    // region: a 12-block hole below it, the two stored flights above it with 4
    // free blocks past them. No eviction can reach a 20-block room, and
    // deleting both flights would only give 12, which the hole already does:
    // the arm deletes nothing and starts the flight in the hole.
    const auto base = [] {
        auto cfg = smallRegionCfg(4, 7);   // [32, 60)
        cfg.extend_blocks  = 4;
        cfg.defer_recovery = true;
        return cfg;
    };
    FakeNandBackend nand;
    MemoryBitmapStore store;
    {
        TR_FlightLog fl;
        ASSERT_EQ(fl.begin(nand, base(), &store), Status::Ok);
        for (const char* name : {"x.bin", "y.bin", "z.bin"})   // [32, 44)
            ASSERT_EQ(logFlight(fl, 4, name), 4u * NAND_PAGES_PER_BLK);
        uint32_t id = 0;
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);           // [44, 48), cut off by a reboot
        std::vector<uint8_t> frame(PAYLOAD_PER_PAGE, 0x33);
        for (uint32_t p = 0; p < 4 * NAND_PAGES_PER_BLK; ++p)
            ASSERT_EQ(fl.writeFrame(frame.data(), frame.size()), Status::Ok);
    }
    {
        TR_FlightLog fl;
        ASSERT_EQ(fl.begin(nand, base(), &store), Status::Ok);
        ASSERT_EQ(logFlight(fl, 4, "a.bin"), 4u * NAND_PAGES_PER_BLK);   // [48, 52)
        ASSERT_EQ(logFlight(fl, 4, "b.bin"), 4u * NAND_PAGES_PER_BLK);   // [52, 56)
        for (const char* name : {"x.bin", "y.bin", "z.bin"}) ASSERT_EQ(fl.deleteFlight(name), Status::Ok);
        ASSERT_EQ(fl.index().size(), 2u);
        ASSERT_EQ(fl.index().at(0).start_block, 48u);
    }
    TR_FlightLog fl;
    auto cfg = base();
    cfg.auto_evict_oldest             = true;
    cfg.auto_evict_target_room_blocks = 20;
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
    const TR_FlightLog::FlightRoom planned = fl.flightRoom();
    EXPECT_EQ(planned.evictions, 0u);
    EXPECT_EQ(planned.room_blocks, 12u);
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    EXPECT_EQ(fl.autoEvictedCount(), 0u);
    EXPECT_EQ(fl.activeStartBlock(), 32u);
    EXPECT_EQ(fl.index().size(), 2u) << "both stored flights kept";
}

TEST(TRFlightLogRoom, NoFlightIsDeletedWhenNoneCouldStartAnyway) {
    // Every other block bad: no 4-block run exists even on an empty region, so
    // deleting the stored flights could not help. The arm fails and keeps them.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    auto cfg = smallRegionCfg(4, 6);   // [32, 56)
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
    ASSERT_EQ(flyFullFlight(fl, "a.bin"), Status::Ok);   // [32, 36)
    for (uint32_t b = 37; b < 56; b += 2) ASSERT_EQ(fl.markBlockBad(b), Status::Ok);
    ASSERT_EQ(fl.markBlockBad(33), Status::Ok);   // a's own range too, once it is freed
    TR_FlightLog fl2;
    auto cfg2 = cfg;
    cfg2.auto_evict_oldest = true;
    ASSERT_EQ(fl2.begin(nand, cfg2, &store), Status::Ok);
    EXPECT_EQ(fl2.flightRoom().evictions, 0u);
    uint32_t id = 0;
    EXPECT_EQ(fl2.prepareFlight(id), Status::NoSpace);
    EXPECT_NE(fl2.index().findByFilename("a.bin"), nullptr) << "kept";
}

TEST(TRFlightLogRoom, FlightRoomFollowsADeleteAndABadBlock) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, smallRegionCfg(4, 6), &store), Status::Ok);
    ASSERT_EQ(flyFullFlight(fl, "a.bin"), Status::Ok);
    EXPECT_EQ(fl.flightRoom().room_blocks, 20u);
    EXPECT_EQ(fl.flightRoom().room_blocks, 20u) << "the same answer twice";
    ASSERT_EQ(fl.deleteFlight("a.bin"), Status::Ok);
    EXPECT_EQ(fl.flightRoom().room_blocks, 24u);
    ASSERT_EQ(fl.markBlockBad(50), Status::Ok);
    EXPECT_EQ(fl.flightRoom().room_blocks, 23u);
}

TEST(TRFlightLogRoom, ThePlanMatchesTheArmOnRoughCards) {
    // Bad blocks appearing over the card's life, manual deletes and random
    // sizes: at every arm the plan said what the arm did.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    auto cfg = smallRegionCfg(4, 30);   // [32, 152)
    cfg.extend_blocks                 = 4;
    cfg.auto_evict_oldest             = true;
    cfg.auto_evict_target_free_blocks = 12;
    cfg.auto_evict_target_room_blocks = 24;
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
    uint32_t seed = 99;
    const auto rnd = [&](uint32_t n) { seed = seed * 1103515245u + 12345u; return (seed >> 8) % n; };
    for (int arm = 0; arm < 120; ++arm) {
        if (rnd(4) == 0) {   // a block goes bad somewhere free
            const uint32_t b = 32 + rnd(120);
            if (fl.bitmap().get(b) == BLOCK_FREE) ASSERT_EQ(fl.markBlockBad(b), Status::Ok);
        }
        if (rnd(5) == 0 && fl.index().size() > 2) {   // the operator deletes one
            char name[28];
            std::strncpy(name, fl.index().at(rnd((uint32_t)fl.index().size())).filename, sizeof(name));
            name[sizeof(name) - 1] = '\0';
            ASSERT_EQ(fl.deleteFlight(name), Status::Ok);
        }
        const TR_FlightLog::FlightRoom planned = fl.flightRoom();
        const uint32_t evicted_before = fl.autoEvictedCount();
        uint32_t id = 0;
        if (fl.prepareFlight(id) != Status::Ok) {
            EXPECT_EQ(planned.room_blocks, 0u) << "arm " << arm;
            continue;
        }
        EXPECT_EQ(fl.autoEvictedCount() - evicted_before, planned.evictions) << "arm " << arm;
        const uint32_t room = fl.flightRoom().room_blocks;
        EXPECT_EQ(room, planned.room_blocks) << "arm " << arm;
        const uint32_t want = (1 + rnd(30)) * NAND_PAGES_PER_BLK;
        uint32_t pages = 0;
        while (pages < want && fl.writePage(roomPage().data()) == Status::Ok) ++pages;
        EXPECT_EQ(pages, want < room * NAND_PAGES_PER_BLK ? want : room * NAND_PAGES_PER_BLK) << "arm " << arm;
        char name[24];
        std::snprintf(name, sizeof(name), "r%03d.bin", arm);
        ASSERT_EQ(fl.finalizeFlight(name, pages * PAYLOAD_PER_PAGE), Status::Ok);
    }
    EXPECT_GT(fl.autoEvictedCount(), 10u);
}

namespace {
// A 14-block region holding stored flights A [32,36), B [36,40), C [40,44)
// and a 2-block tail; A and B are then deleted, so a new flight starts at 32
// with eight blocks before C.
void layoutBeforeC(FakeNandBackend& nand, MemoryBitmapStore& store, TR_FlightLog& fl,
                   uint16_t extend) {
    auto cfg = smallRegionCfg(4, 3);
    cfg.flight_region_end = 32 + 14;
    cfg.extend_blocks     = extend;
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
    ASSERT_EQ(flyFullFlight(fl, "a.bin"), Status::Ok);
    ASSERT_EQ(flyFullFlight(fl, "b.bin"), Status::Ok);
    ASSERT_EQ(flyFullFlight(fl, "c.bin"), Status::Ok);
    ASSERT_EQ(fl.index().findByFilename("c.bin")->start_block, 40u);
    ASSERT_EQ(fl.deleteFlight("a.bin"), Status::Ok);
    ASSERT_EQ(fl.deleteFlight("b.bin"), Status::Ok);
}
}  // namespace

TEST(TRFlightLogExtend, TheLastExtensionStopsShortAtAStoredFlight) {
    // 4 prealloc + 3 + the 1 block before C: the window [39, 42) used to be
    // refused whole, and block 39 never used.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    layoutBeforeC(nand, store, fl, 3);
    EXPECT_EQ(fl.flightRoom().room_blocks, 8u);
    EXPECT_EQ(logFlight(fl, 20, "d.bin"), 8u * NAND_PAGES_PER_BLK);
    const FlightIndexEntry* c = fl.index().findByFilename("c.bin");
    ASSERT_NE(c, nullptr);
    EXPECT_EQ(c->start_block, 40u);
    EXPECT_EQ(fl.bitmap().get(40), BLOCK_ALLOCATED) << "C is untouched";
    EXPECT_EQ(fl.index().findByFilename("d.bin")->n_blocks, 8u);
}

TEST(TRFlightLogExtend, TheLastExtensionStopsShortAtTheRegionEnd) {
    // A fresh 10-block region with 4-block extensions: 4 + 4 + the last 2.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    auto cfg = smallRegionCfg(4, 3);
    cfg.flight_region_end = 32 + 10;
    cfg.extend_blocks     = 4;
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
    EXPECT_EQ(logFlight(fl, 20, "d.bin"), 10u * NAND_PAGES_PER_BLK);
}

TEST(TRFlightLogExtend, TheShortWindowStepsOverABadBlockAndLeavesATrailingOne) {
    // Block 37 goes bad inside the path and 39, just before C, too: the flight
    // steps over 37 and stops at 38, leaving 39 out of its range. (With 4-block
    // extensions the old whole-window rule took [36, 40), 39 included.)
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    layoutBeforeC(nand, store, fl, 4);
    ASSERT_EQ(fl.markBlockBad(37), Status::Ok);
    ASSERT_EQ(fl.markBlockBad(39), Status::Ok);
    EXPECT_EQ(fl.flightRoom().room_blocks, 6u);
    EXPECT_EQ(logFlight(fl, 20, "d.bin"), 6u * NAND_PAGES_PER_BLK);
    EXPECT_EQ(fl.index().findByFilename("d.bin")->n_blocks, 7u) << "[32, 39): 37 inside, 39 outside";
}

TEST(TRFlightLogExtend, ARunOfBadBlocksLongerThanAnExtensionIsSteppedOver) {
    // Four bad blocks in a row ahead of the flight, with 2-block extensions:
    // the window counts FREE blocks only, so the run no longer ends the log
    // short of the room flightRoom() promised.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    auto cfg = smallRegionCfg(4, 5);   // [32, 52)
    cfg.extend_blocks = 2;
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
    for (uint32_t b = 36; b < 40; ++b) ASSERT_EQ(fl.markBlockBad(b), Status::Ok);
    EXPECT_EQ(fl.flightRoom().room_blocks, 16u);
    EXPECT_EQ(logFlight(fl, 40, "d.bin"), 16u * NAND_PAGES_PER_BLK);
}

TEST(TRFlightLogExtend, AShortWindowReadsBackAndSurvivesABrownout) {
    // writeFrame (headers, CRC) through the short last window: the stored
    // flight reads back to its last byte, and a flight cut off by a reboot is
    // recovered with the same span.
    const auto cfgFor = [] {
        auto cfg = smallRegionCfg(4, 3);
        cfg.flight_region_end = 32 + 10;   // 4 + 4 + a 2-block last window
        cfg.extend_blocks     = 4;
        return cfg;
    };
    std::vector<uint8_t> frame(PAYLOAD_PER_PAGE);
    const uint32_t pages = 10 * NAND_PAGES_PER_BLK;
    {
        FakeNandBackend nand;
        MemoryBitmapStore store;
        TR_FlightLog fl;
        ASSERT_EQ(fl.begin(nand, cfgFor(), &store), Status::Ok);
        uint32_t id = 0;
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
        for (uint32_t p = 0; p < pages; ++p) {
            std::memset(frame.data(), (int)(p & 0xFF), frame.size());
            ASSERT_EQ(fl.writeFrame(frame.data(), frame.size()), Status::Ok) << "page " << p;
        }
        EXPECT_EQ(fl.writeFrame(frame.data(), frame.size()), Status::NoSpace);
        ASSERT_EQ(fl.finalizeFlight("d.bin", pages * PAYLOAD_PER_PAGE), Status::Ok);
        std::vector<uint8_t> buf(PAYLOAD_PER_PAGE);
        size_t got = 0;
        ASSERT_EQ(fl.readFlightPage("d.bin", (pages - 1) * PAYLOAD_PER_PAGE, buf.data(), buf.size(), got),
                  Status::Ok);
        ASSERT_EQ(got, (size_t)PAYLOAD_PER_PAGE);
        EXPECT_EQ(buf[0], (uint8_t)((pages - 1) & 0xFF));
        EXPECT_EQ(buf[PAYLOAD_PER_PAGE - 1], (uint8_t)((pages - 1) & 0xFF));
    }
    {
        FakeNandBackend nand;
        MemoryBitmapStore store;
        {
            TR_FlightLog fl;
            ASSERT_EQ(fl.begin(nand, cfgFor(), &store), Status::Ok);
            uint32_t id = 0;
            ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
            for (uint32_t p = 0; p < pages; ++p)
                ASSERT_EQ(fl.writeFrame(frame.data(), frame.size()), Status::Ok);
        }   // power lost before finalizeFlight
        TR_FlightLog fl;
        ASSERT_EQ(fl.begin(nand, cfgFor(), &store), Status::Ok);
        ASSERT_EQ(fl.index().size(), 1u);
        EXPECT_EQ(fl.index().at(0).start_block, 32u);
        EXPECT_EQ(fl.index().at(0).n_blocks, 10u);
        EXPECT_EQ(fl.index().at(0).final_bytes, pages * PAYLOAD_PER_PAGE);
    }
}

TEST(TRFlightLogExtend, FlightRoomWhileFlyingIsTheRangePlusWhatItCanStillTake) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    layoutBeforeC(nand, store, fl, 3);
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    EXPECT_EQ(fl.flightRoom().room_blocks, 8u);
    ASSERT_EQ(fl.markBlockBad(38), Status::Ok);   // a block ahead of it goes bad
    EXPECT_EQ(fl.flightRoom().room_blocks, 7u);
}

// ================================================================
// writeFrame + brownout scanner / recovery
// ================================================================

TEST(TRFlightLogWriteFrame, EmbedsPageHeaderInWrittenPage) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);

    uint8_t payload[32];
    for (size_t i = 0; i < sizeof(payload); ++i) payload[i] = static_cast<uint8_t>(i);
    ASSERT_EQ(fl.writeFrame(payload, sizeof(payload)), Status::Ok);

    // Inspect the raw NAND page — PageHeader should be at offset 0.
    const uint8_t* raw = nand.peekPage(fl.activeStartBlock(), 0);
    PageHeader hdr;
    std::memcpy(&hdr, raw, sizeof(hdr));
    EXPECT_EQ(hdr.magic, FPAG_MAGIC);
    EXPECT_EQ(hdr.flight_id, id);
    EXPECT_EQ(hdr.seq_number, 0u);
    // Payload bytes follow the header unchanged.
    for (size_t i = 0; i < sizeof(payload); ++i) {
        EXPECT_EQ(raw[sizeof(hdr) + i], payload[i]) << "byte " << i;
    }
}

TEST(TRFlightLogWriteFrame, RejectsOversizedPayload) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    std::vector<uint8_t> too_big(NAND_PAGE_SIZE, 0);
    EXPECT_EQ(fl.writeFrame(too_big.data(), too_big.size()), Status::OutOfRange);
}

TEST(TRFlightLogWriteFrame, RefusesWhenNoFlightActive) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    uint8_t payload[4] = {};
    EXPECT_EQ(fl.writeFrame(payload, sizeof(payload)), Status::Error);
}

TEST(TRFlightLogBrownout, NoOrphansOnFreshChip) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    size_t saves_before = store.saveCount();
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    EXPECT_EQ(fl.index().size(), 0u);
    // First boot persists the freshly-seeded bitmap exactly once; scanner
    // should not add extra saves beyond that.
    EXPECT_EQ(store.saveCount(), saves_before + 1);
}

TEST(TRFlightLogBrownout, RecoversPartialFlightWithValidHeaders) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    uint32_t expected_flight_id = 0;

    // Simulated first boot — start a flight and crash (scope exit with no
    // finalizeFlight call leaves the blocks orphaned).
    {
        TR_FlightLog fl;
        ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
        ASSERT_EQ(fl.prepareFlight(expected_flight_id), Status::Ok);

        uint8_t payload[64];
        for (size_t i = 0; i < sizeof(payload); ++i) payload[i] = 0xA0 + (i & 0xF);
        for (int i = 0; i < 50; ++i) {
            ASSERT_EQ(fl.writeFrame(payload, sizeof(payload)), Status::Ok);
        }
    }

    // Simulated reboot.
    TR_FlightLog fl2;
    ASSERT_EQ(fl2.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    ASSERT_EQ(fl2.index().size(), 1u);

    const auto& e = fl2.index().at(0);
    EXPECT_EQ(e.flight_id, expected_flight_id);
    // 50 single-page frames -> 50 pages -> 1 block. The recovered entry is now
    // TRIMMED to the blocks actually used (was the full prealloc), and the
    // reserved-but-unused tail is returned to FREE — so a brownout flight no
    // longer permanently holds its whole prealloc (#281 root cause).
    EXPECT_EQ(e.n_blocks, 1u);
    EXPECT_EQ(fl2.bitmap().get(e.start_block), BLOCK_ALLOCATED);
    EXPECT_EQ(fl2.bitmap().get(e.start_block + e.n_blocks), BLOCK_FREE);  // tail freed
    // #273: final_bytes uses PAYLOAD_PER_PAGE (2032), not NAND_PAGE_SIZE (2048),
    // so the downloader stops at the last real page (clean tail, correct size).
    EXPECT_EQ(e.final_bytes, 50u * (NAND_PAGE_SIZE - sizeof(PageHeader)));
    // Filename is synthesized — caller can rename later.
    EXPECT_NE(std::strstr(e.filename, "recovered"), nullptr);
}

TEST(TRFlightLogBrownout, OrphanedRangeWithNoValidPagesIsFreed) {
    FakeNandBackend nand;
    MemoryBitmapStore store;

    // First boot — prepareFlight then crash before any writes.
    {
        TR_FlightLog fl;
        ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
        uint32_t id = 0;
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    }

    TR_FlightLog fl2;
    ASSERT_EQ(fl2.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    EXPECT_EQ(fl2.index().size(), 0u);
    // The orphaned range should have been released.
    TR_FlightLog::Config cfg;
    for (uint32_t b = cfg.flight_region_start;
         b < cfg.flight_region_start + cfg.prealloc_blocks; ++b) {
        EXPECT_EQ(fl2.bitmap().get(b), BLOCK_FREE) << "block " << b;
    }
}

TEST(TRFlightLogBrownout, TornLastPageReverts) {
    // A page that was partially programmed (CRC mismatch) must be rejected;
    // recovery should land on the previous good page.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    uint32_t start_block = 0;

    {
        TR_FlightLog fl;
        ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
        uint32_t id = 0;
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
        start_block = fl.activeStartBlock();
        uint8_t payload[16] = {0};
        for (int i = 0; i < 10; ++i) {
            ASSERT_EQ(fl.writeFrame(payload, sizeof(payload)), Status::Ok);
        }
    }

    // Corrupt the CRC field of the 10th page (seq=9) by writing zeros. NAND
    // only allows 1->0 transitions; zero-clearing the CRC field always
    // invalidates the page.
    {
        uint8_t page[NAND_PAGE_SIZE];
        uint32_t abs_block = start_block + 9 / NAND_PAGES_PER_BLK;
        uint32_t page_in_blk = 9 % NAND_PAGES_PER_BLK;
        ASSERT_TRUE(nand.readPage(abs_block, page_in_blk, page));
        std::memset(page, 0, 4);  // CRC32 field
        ASSERT_TRUE(nand.programPage(abs_block, page_in_blk, page));
    }

    TR_FlightLog fl2;
    ASSERT_EQ(fl2.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    ASSERT_EQ(fl2.index().size(), 1u);
    // Recovery should stop at seq=8 (last intact page); final_bytes = 9 pages
    // of PAYLOAD_PER_PAGE (#273), not NAND_PAGE_SIZE.
    EXPECT_EQ(fl2.index().at(0).final_bytes, 9u * (NAND_PAGE_SIZE - sizeof(PageHeader)));
}

TEST(TRFlightLogBrownout, BadBlockMidFlightRecoversOneCleanFlight) {
    // #276: a flight that hits BOTH a runtime bad block and a brownout must
    // recover as ONE flight with the correct length (count of valid pages, not
    // the physical span of the highest-seq page) and read back with no interior
    // 0xFF garbage — recovery spans the bad block, the read walks over it.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    uint32_t start_block = 0;

    const uint32_t BLOCK0_PAGES    = NAND_PAGES_PER_BLK;  // fills block 0
    constexpr uint32_t AFTER_GAP_PAGES = 30;                  // lands in block 2
    const uint32_t VALID_PAGES = BLOCK0_PAGES + AFTER_GAP_PAGES;  // 94

    {
        TR_FlightLog fl;
        ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
        uint32_t id = 0;
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
        start_block = fl.activeStartBlock();

        std::vector<uint8_t> payload(PAYLOAD_PER_PAGE, 0xA5);
        // Fill block 0 (seq 0..63).
        for (uint32_t i = 0; i < BLOCK0_PAGES; ++i) {
            ASSERT_EQ(fl.writeFrame(payload.data(), payload.size()), Status::Ok);
        }
        // Poison the first page of block 1: the whole block is marked BAD and
        // writePage skips to block 2 — a physical-page gap mid-flight.
        nand.injectProgramFailOnce(start_block + 1, 0);
        for (uint32_t i = 0; i < AFTER_GAP_PAGES; ++i) {
            ASSERT_EQ(fl.writeFrame(payload.data(), payload.size()), Status::Ok);
        }
        // No finalizeFlight() — simulate the brownout.
    }
    EXPECT_TRUE(nand.isBlockBad(start_block + 1));

    // Reboot -> brownout recovery.
    TR_FlightLog fl2;
    ASSERT_EQ(fl2.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);

    // ONE recovered flight spanning the bad block, not two split halves.
    ASSERT_EQ(fl2.index().size(), 1u);
    const auto& e = fl2.index().at(0);
    EXPECT_EQ(e.start_block, start_block);
    EXPECT_EQ(e.n_blocks, 3u);  // physical span blocks 0,1,2 (bad block kept)

    // Length is the valid-page count (94), NOT the physical span (158) that
    // would fold block 1's 64 skipped pages in as 0xFF garbage.
    EXPECT_EQ(e.final_bytes, VALID_PAGES * PAYLOAD_PER_PAGE);

    // Block states: 0 and 2 allocated, 1 bad, the reserved tail freed.
    EXPECT_EQ(fl2.bitmap().get(start_block + 0), BLOCK_ALLOCATED);
    EXPECT_EQ(fl2.bitmap().get(start_block + 1), BLOCK_BAD);
    EXPECT_EQ(fl2.bitmap().get(start_block + 2), BLOCK_ALLOCATED);
    EXPECT_EQ(fl2.bitmap().get(start_block + 3), BLOCK_FREE);

    // Every logical page reads back the written 0xA5 with no 0xFF gap — the read
    // walks over the bad block instead of hopping into it.
    for (uint32_t p = 0; p < VALID_PAGES; ++p) {
        std::vector<uint8_t> out(PAYLOAD_PER_PAGE, 0x00);
        size_t out_len = 0;
        ASSERT_EQ(fl2.readFlightPage(e.filename, p * PAYLOAD_PER_PAGE,
                                     out.data(), out.size(), out_len),
                  Status::Ok) << "page " << p;
        ASSERT_EQ(out_len, PAYLOAD_PER_PAGE) << "page " << p;
        for (uint8_t b : out) ASSERT_EQ(b, 0xA5u) << "garbage at page " << p;
    }

    // One past the last valid page is clean EOF (no trailing garbage).
    std::vector<uint8_t> tail(PAYLOAD_PER_PAGE, 0x00);
    size_t tail_len = 123;
    ASSERT_EQ(fl2.readFlightPage(e.filename, VALID_PAGES * PAYLOAD_PER_PAGE,
                                 tail.data(), tail.size(), tail_len),
              Status::Ok);
    EXPECT_EQ(tail_len, 0u);
}

TEST(TRFlightLogBrownout, RecoveryDefersWhenTimeBudgetExceeded) {
    // #277: an over-budget recovery pass stops at a run boundary, leaving the
    // orphaned range for the next boot rather than scanning to completion and
    // risking the app's 180 s power-on watchdog. Exercised with an injected clock.
    FakeNandBackend nand;
    MemoryBitmapStore store;

    {  // Crash a flight -> one orphaned ALLOCATED run at flight_region_start.
        TR_FlightLog fl;
        ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
        uint32_t id = 0;
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
        uint8_t payload[64] = {0};
        for (int i = 0; i < 10; ++i)
            ASSERT_EQ(fl.writeFrame(payload, sizeof(payload)), Status::Ok);
        // no finalizeFlight() — leaves the range orphaned
    }

    // Reboot with a clock that advances past the budget on the first check.
    static uint32_t fake_now;
    fake_now = 0;
    {
        TR_FlightLog fl2;
        TR_FlightLog::Config cfg;
        cfg.recovery_budget_ms = 1000;
        cfg.now_ms = []() -> uint32_t { fake_now += 2000; return fake_now; };
        ASSERT_EQ(fl2.begin(nand, cfg, &store), Status::Ok);
        EXPECT_EQ(fl2.index().size(), 0u);  // budget hit before any run -> deferred
        EXPECT_EQ(fl2.bitmap().get(TR_FlightLog::Config{}.flight_region_start),
                  BLOCK_ALLOCATED);                 // run left orphaned for next boot
    }

    // Reboot within budget (default now_ms -> 0 on host) -> recovers normally.
    TR_FlightLog fl3;
    ASSERT_EQ(fl3.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    ASSERT_EQ(fl3.index().size(), 1u);
    EXPECT_NE(std::strstr(fl3.index().at(0).filename, "recovered"), nullptr);
}

TEST(TRFlightLogBrownout, RecoveryDefersWhenTheBudgetExpiresInsideASingleRun) {
    // #1279: the budget used to be tested ONLY at run boundaries, so it could
    // not interrupt a run once started. One long orphaned run therefore ran to
    // completion however long it took — and on the OC that scan sits in front
    // of loop_oc's BLE command dispatch, so the board advertised, accepted a
    // connection, queued the app's power-on and never acted on it. Bench
    // 2026-09-09: still scanning at 300 s against the 90 s budget.
    //
    // The clock here passes the boundary check and then expires a block or two
    // into the run, which is the case the old code had no way to notice.
    FakeNandBackend nand;
    MemoryBitmapStore store;

    {  // Crash a flight -> one orphaned ALLOCATED run, several blocks long.
        TR_FlightLog fl;
        ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
        uint32_t id = 0;
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
        // A few small frames are enough: prepareFlight allocates the whole
        // prealloc run, so the orphaned run is already many blocks long
        // whatever is written into it. Sizing the write to fill the run
        // instead overflows the smaller geometries CI also runs (gd1g/gd2g),
        // where writeFrame returns NoSpace long before the run is full.
        uint8_t payload[64] = {0};
        for (int i = 0; i < 10; ++i)
            ASSERT_EQ(fl.writeFrame(payload, sizeof(payload)), Status::Ok);
        // no finalizeFlight() — the range stays orphaned
    }

    static uint32_t fake_now;
    fake_now = 0;
    {
        TR_FlightLog fl2;
        TR_FlightLog::Config cfg;
        // The clock advances a little on every read, so elapsed time is really
        // a count of budget checks. Deliberately NOT tuned to a single call:
        // entering the run costs one check (elapsed 100, far under budget),
        // while crossing 600 needs six, which only the per-block checks can
        // deliver. A test that hinged on one call either way would flip on any
        // future change to how often the scan reads the clock.
        cfg.recovery_budget_ms = 600;
        cfg.now_ms = []() -> uint32_t { fake_now += 100; return fake_now; };
        ASSERT_EQ(fl2.begin(nand, cfg, &store), Status::Ok);

        // No entry may be synthesized from a partial scan — that is the whole
        // reason the old code refused to stop mid-run.
        EXPECT_EQ(fl2.index().size(), 0u);
        // And the run must be left exactly as found, so the next boot sees it.
        EXPECT_EQ(fl2.bitmap().get(TR_FlightLog::Config{}.flight_region_start),
                  BLOCK_ALLOCATED);
    }

    // With time to finish, the same range still recovers normally — the defer
    // is a pause, not a loss.
    TR_FlightLog fl3;
    ASSERT_EQ(fl3.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    ASSERT_EQ(fl3.index().size(), 1u);
    EXPECT_NE(std::strstr(fl3.index().at(0).filename, "recovered"), nullptr);
}

TEST(TRFlightLogBrownout, DeferredRecoveryLandsExactlyWhereTheSynchronousScanDoes) {
    // #1279 follow-up: deferring must change WHEN the scan runs, never WHAT it
    // concludes. Same orphan, both routes, identical end state.
    auto make_orphan = [](FakeNandBackend& nand, MemoryBitmapStore& store) {
        TR_FlightLog fl;
        EXPECT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
        uint32_t id = 0;
        EXPECT_EQ(fl.prepareFlight(id), Status::Ok);
        uint8_t payload[64] = {0};
        for (int i = 0; i < 10; ++i)
            EXPECT_EQ(fl.writeFrame(payload, sizeof(payload)), Status::Ok);
        // no finalizeFlight() — the range stays orphaned
    };

    FakeNandBackend nand_sync;  MemoryBitmapStore store_sync;
    FakeNandBackend nand_def;   MemoryBitmapStore store_def;
    make_orphan(nand_sync, store_sync);
    make_orphan(nand_def,  store_def);

    TR_FlightLog sync_fl;
    ASSERT_EQ(sync_fl.begin(nand_sync, TR_FlightLog::Config{}, &store_sync), Status::Ok);
    ASSERT_FALSE(sync_fl.recoveryDeferred());

    TR_FlightLog def_fl;
    TR_FlightLog::Config cfg;
    cfg.defer_recovery = true;
    ASSERT_EQ(def_fl.begin(nand_def, cfg, &store_def), Status::Ok);
    // begin() returned WITHOUT scanning: that is the whole point.
    EXPECT_TRUE(def_fl.recoveryDeferred());
    EXPECT_EQ(def_fl.index().size(), 0u);
    // And the object is already usable — allocation safety never depended on
    // the scan, because an orphaned run is ALLOCATED and findContiguousFree
    // only hands out FREE blocks.
    EXPECT_EQ(def_fl.bitmap().get(TR_FlightLog::Config{}.flight_region_start),
              BLOCK_ALLOCATED);

    ASSERT_EQ(def_fl.runDeferredRecovery(), Status::Ok);
    EXPECT_FALSE(def_fl.recoveryDeferred());

    // Same conclusion, down to the synthesized filename and block accounting.
    ASSERT_EQ(def_fl.index().size(), sync_fl.index().size());
    ASSERT_EQ(def_fl.index().size(), 1u);
    EXPECT_STREQ(def_fl.index().at(0).filename, sync_fl.index().at(0).filename);
    EXPECT_EQ(def_fl.index().at(0).n_blocks,    sync_fl.index().at(0).n_blocks);
    EXPECT_EQ(def_fl.index().at(0).final_bytes, sync_fl.index().at(0).final_bytes);
}

TEST(TRFlightLogBrownout, DeferredRecoveryRunsToCompletionRegardlessOfTheBudget) {
    // The budget exists to stop the scan holding up the caller that is waiting
    // on begin(). A deferred scan holds up nobody, so it must NOT be enforced —
    // otherwise a run larger than the budget stays unresolved for ever, which
    // is the #1279 failure mode this whole change exists to remove.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    {
        TR_FlightLog fl;
        ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
        uint32_t id = 0;
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
        uint8_t payload[64] = {0};
        for (int i = 0; i < 10; ++i)
            ASSERT_EQ(fl.writeFrame(payload, sizeof(payload)), Status::Ok);
    }

    static uint32_t fake_now;
    fake_now = 0;
    TR_FlightLog fl2;
    TR_FlightLog::Config cfg;
    cfg.defer_recovery     = true;
    // A clock that blows this budget on the very first check. The synchronous
    // path would defer the run (see RecoveryDefersWhenTheBudgetExpires...);
    // the deferred path must ignore it and finish.
    cfg.recovery_budget_ms = 1;
    cfg.now_ms = []() -> uint32_t { fake_now += 100000; return fake_now; };
    ASSERT_EQ(fl2.begin(nand, cfg, &store), Status::Ok);
    ASSERT_EQ(fl2.runDeferredRecovery(), Status::Ok);

    EXPECT_EQ(fl2.index().size(), 1u);
    EXPECT_NE(std::strstr(fl2.index().at(0).filename, "recovered"), nullptr);
}

// ----------------------------------------------------------------
// The deferred scan runs beside a live flight log. With defer_recovery the
// board is usable while the scan walks the region, so a flight can be armed,
// logged and downloaded from meanwhile. The scan must leave the active flight
// alone (it is ALLOCATED and not yet in the index, which is exactly what an
// orphan looks like), and must not share writeFrame's and readFlightPage's
// page buffer, which it reads into without the lock.
// ----------------------------------------------------------------

namespace {
TR_FlightLog::Config liveScanCfg() {
    TR_FlightLog::Config cfg;
    cfg.prealloc_blocks     = 4;
    cfg.extend_blocks       = 4;
    cfg.flight_region_start = 32;
    cfg.flight_region_end   = 32 + 24;
    cfg.defer_recovery      = true;
    return cfg;
}

// A frame whose bytes say which page of which flight it is.
std::vector<uint8_t> liveFrame(uint8_t flight_tag, uint32_t page) {
    std::vector<uint8_t> f(PAYLOAD_PER_PAGE);
    for (size_t i = 0; i < f.size(); ++i) f[i] = (uint8_t)(flight_tag ^ (page * 7u + i));
    return f;
}

// Arm and write `pages` frames tagged `tag`, then cut the power: an orphan.
void makeLiveScanOrphan(FakeNandBackend& nand, MemoryBitmapStore& store, uint32_t pages, uint8_t tag) {
    TR_FlightLog fl;
    auto cfg = liveScanCfg();
    cfg.defer_recovery = false;
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    for (uint32_t p = 0; p < pages; ++p) {
        const auto f = liveFrame(tag, p);
        ASSERT_EQ(fl.writeFrame(f.data(), f.size()), Status::Ok);
    }
}

// Every logical page of `name` reads back as liveFrame(tag, page).
void expectLiveFlight(TR_FlightLog& fl, const char* name, uint32_t pages, uint8_t tag) {
    const FlightIndexEntry* e = fl.index().findByFilename(name);
    ASSERT_NE(e, nullptr) << name;
    ASSERT_EQ(e->final_bytes, pages * PAYLOAD_PER_PAGE) << name;
    std::vector<uint8_t> buf(PAYLOAD_PER_PAGE);
    for (uint32_t p = 0; p < pages; ++p) {
        size_t got = 0;
        ASSERT_EQ(fl.readFlightPage(name, p * PAYLOAD_PER_PAGE, buf.data(), buf.size(), got), Status::Ok);
        ASSERT_EQ(got, (size_t)PAYLOAD_PER_PAGE);
        ASSERT_EQ(buf, liveFrame(tag, p)) << name << " page " << p;
    }
}
}  // namespace

TEST(TRFlightLogDeferredScan, TheActiveFlightIsNotAdopted) {
    // No orphan at all: the scan finds only the flight being logged, which
    // used to come back as flight_recovered_1.bin with its tail freed under it.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, liveScanCfg(), &store), Status::Ok);
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    const uint32_t pages = 6 * NAND_PAGES_PER_BLK;   // past the prealloc: one extension
    for (uint32_t p = 0; p < pages / 2; ++p) {
        const auto f = liveFrame(0xA1, p);
        ASSERT_EQ(fl.writeFrame(f.data(), f.size()), Status::Ok);
    }
    ASSERT_EQ(fl.runDeferredRecovery(), Status::Ok);
    EXPECT_EQ(fl.index().size(), 0u) << "the live flight was adopted";
    for (uint32_t b = fl.activeStartBlock(); b < fl.activeStartBlock() + fl.activeBlockCount(); ++b)
        EXPECT_EQ(fl.bitmap().get(b), BLOCK_ALLOCATED) << "block " << b;
    for (uint32_t p = pages / 2; p < pages; ++p) {
        const auto f = liveFrame(0xA1, p);
        ASSERT_EQ(fl.writeFrame(f.data(), f.size()), Status::Ok);
    }
    ASSERT_EQ(fl.finalizeFlight("live.bin", pages * PAYLOAD_PER_PAGE), Status::Ok);
    ASSERT_EQ(fl.index().size(), 1u);
    expectLiveFlight(fl, "live.bin", pages, 0xA1);
}

TEST(TRFlightLogDeferredScan, AnOrphanNextToTheActiveFlightIsRecoveredAlone) {
    // The usual layout after a reboot: the new flight starts right after the
    // orphan, the last allocated range. The scan's run walk went straight on
    // into the live flight and recovered the two as one.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    const uint32_t orphan_pages = 2 * NAND_PAGES_PER_BLK + 5;
    makeLiveScanOrphan(nand, store, orphan_pages, 0x0F);
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, liveScanCfg(), &store), Status::Ok);
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    ASSERT_EQ(fl.activeStartBlock(), 36u) << "the layout this test needs";
    const uint32_t pages = 3 * NAND_PAGES_PER_BLK;
    for (uint32_t p = 0; p < pages; ++p) {
        const auto f = liveFrame(0xA1, p);
        ASSERT_EQ(fl.writeFrame(f.data(), f.size()), Status::Ok);
    }
    ASSERT_EQ(fl.runDeferredRecovery(), Status::Ok);
    ASSERT_EQ(fl.index().size(), 1u);
    const FlightIndexEntry& o = fl.index().at(0);
    EXPECT_EQ(o.start_block, 32u);
    EXPECT_EQ(o.n_blocks, 3u);
    expectLiveFlight(fl, o.filename, orphan_pages, 0x0F);
    ASSERT_EQ(fl.finalizeFlight("live.bin", pages * PAYLOAD_PER_PAGE), Status::Ok);
    expectLiveFlight(fl, "live.bin", pages, 0xA1);

    TR_FlightLog again;   // and a later boot finds nothing more to recover
    auto cfg = liveScanCfg();
    cfg.defer_recovery = false;
    ASSERT_EQ(again.begin(nand, cfg, &store), Status::Ok);
    EXPECT_EQ(again.index().size(), 2u);
}

TEST(TRFlightLogDeferredScan, AFlightArmedButNotYetLoggingKeepsItsBlocks) {
    // Armed with nothing written yet, the flight's blocks read blank, so no
    // flight id splits them off the orphan before them: only the run walk's
    // check keeps the orphan's unused-tail trim from freeing them.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    makeLiveScanOrphan(nand, store, NAND_PAGES_PER_BLK + 3, 0x0F);   // 2 of [32, 36) used
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, liveScanCfg(), &store), Status::Ok);
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    ASSERT_EQ(fl.activeStartBlock(), 36u) << "the layout this test needs";
    ASSERT_EQ(fl.runDeferredRecovery(), Status::Ok);
    for (uint32_t b = 36; b < 40; ++b) EXPECT_EQ(fl.bitmap().get(b), BLOCK_ALLOCATED) << "block " << b;
    ASSERT_EQ(fl.index().size(), 1u);
    EXPECT_EQ(fl.index().at(0).n_blocks, 2u);
    const uint32_t pages = 6 * NAND_PAGES_PER_BLK;
    for (uint32_t p = 0; p < pages; ++p) {
        const auto f = liveFrame(0xA1, p);
        ASSERT_EQ(fl.writeFrame(f.data(), f.size()), Status::Ok);
    }
    ASSERT_EQ(fl.finalizeFlight("live.bin", pages * PAYLOAD_PER_PAGE), Status::Ok);
    expectLiveFlight(fl, "live.bin", pages, 0xA1);
}

TEST(TRFlightLogDeferredScan, EveryPageTheScanReadsIsReadUnderTheLock) {
    // Unlocked, the scan's reads shared page_buf_ with writeFrame and
    // readFlightPage, and the chip's cache register with them too: the NAND
    // driver drops its SPI lock between the read-to-cache command and the
    // readout. Every read the scan makes in the flight region must hold the
    // object lock.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    makeLiveScanOrphan(nand, store, 3 * NAND_PAGES_PER_BLK, 0x0F);
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, liveScanCfg(), &store), Status::Ok);
    uint32_t reads = 0, unlocked = 0;
    nand.after_read = [&](uint32_t block, uint32_t) {
        if (block >= liveScanCfg().flight_region_end) return;   // the index save's own reads
        ++reads;
        if (!fl.lockHeldByThisThreadForTest()) ++unlocked;
    };
    ASSERT_EQ(fl.runDeferredRecovery(), Status::Ok);
    nand.after_read = nullptr;
    EXPECT_GE(reads, 3u * NAND_PAGES_PER_BLK);
    EXPECT_EQ(unlocked, 0u);
    ASSERT_EQ(fl.index().size(), 1u);
    expectLiveFlight(fl, fl.index().at(0).filename, 3 * NAND_PAGES_PER_BLK, 0x0F);
}

// #2010: the OC's loop reads the room for every LoRa frame and must never wait
// for the lock the flush task holds through an erase. tryFlightRoom says no
// while another thread holds it, and gives flightRoom()'s answer when it is
// free.
TEST(TRFlightLogDeferredScan, TryFlightRoomNeverWaitsForTheLock) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    makeLiveScanOrphan(nand, store, 3 * NAND_PAGES_PER_BLK, 0x0F);
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, liveScanCfg(), &store), Status::Ok);
    uint32_t tried = 0, got = 0;
    nand.after_read = [&](uint32_t block, uint32_t) {
        if (block >= liveScanCfg().flight_region_end || tried >= 3) return;
        ASSERT_TRUE(fl.lockHeldByThisThreadForTest());
        ++tried;
        std::thread other([&] {
            TR_FlightLog::FlightRoom r;
            if (fl.tryFlightRoom(r)) ++got;
        });
        other.join();
    };
    ASSERT_EQ(fl.runDeferredRecovery(), Status::Ok);
    nand.after_read = nullptr;
    EXPECT_EQ(tried, 3u);
    EXPECT_EQ(got, 0u);
    TR_FlightLog::FlightRoom r;
    ASSERT_TRUE(fl.tryFlightRoom(r));
    const TR_FlightLog::FlightRoom w = fl.flightRoom();
    EXPECT_EQ(r.room_blocks, w.room_blocks);
    EXPECT_EQ(r.region_free_blocks, w.region_free_blocks);
    EXPECT_EQ(r.evictions, w.evictions);
}

TEST(TRFlightLogDeferredScan, FlightsLoggedAndDownloadedBesideTheScanComeOutWhole) {
    // The OC's real layout: the scan on its own task while the flush task logs
    // and the app downloads. Each scan read takes a little while (under the
    // lock), so the two threads interleave page by page: the live flight
    // extends, finalizes and a second one is armed while the scan runs.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    const uint32_t stored_pages = 1 * NAND_PAGES_PER_BLK;
    const uint32_t orphan_pages = 3 * NAND_PAGES_PER_BLK;
    {
        TR_FlightLog fl;
        auto cfg = liveScanCfg();
        cfg.flight_region_end = 32 + 40;
        cfg.defer_recovery    = false;
        ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
        uint32_t id = 0;
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
        for (uint32_t p = 0; p < stored_pages; ++p) {
            const auto f = liveFrame(0x5A, p);
            ASSERT_EQ(fl.writeFrame(f.data(), f.size()), Status::Ok);
        }
        ASSERT_EQ(fl.finalizeFlight("stored.bin", stored_pages * PAYLOAD_PER_PAGE), Status::Ok);
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);   // the orphan, cut off by a reboot
        for (uint32_t p = 0; p < orphan_pages; ++p) {
            const auto f = liveFrame(0x0F, p);
            ASSERT_EQ(fl.writeFrame(f.data(), f.size()), Status::Ok);
        }
    }
    TR_FlightLog fl;
    auto cfg = liveScanCfg();
    cfg.flight_region_end = 32 + 40;
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
    nand.after_read = [&](uint32_t block, uint32_t) {
        if (block < cfg.flight_region_end && fl.lockHeldByThisThreadForTest() && fl.recoveryDeferred())
            std::this_thread::sleep_for(std::chrono::microseconds(30));
    };
    Status scan_st = Status::Error;
    std::thread scan([&] { scan_st = fl.runDeferredRecovery(); });

    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    const uint32_t live_pages = 6 * NAND_PAGES_PER_BLK;   // the prealloc and an extension
    uint32_t bad_downloads = 0;
    std::vector<uint8_t> buf(PAYLOAD_PER_PAGE);
    for (uint32_t p = 0; p < live_pages; ++p) {
        const auto f = liveFrame(0xA1, p);
        ASSERT_EQ(fl.writeFrame(f.data(), f.size()), Status::Ok) << "page " << p;
        size_t got = 0;
        const uint32_t q = p % stored_pages;
        if (fl.readFlightPage("stored.bin", q * PAYLOAD_PER_PAGE, buf.data(), buf.size(), got) != Status::Ok ||
            buf != liveFrame(0x5A, q))
            ++bad_downloads;
    }
    ASSERT_EQ(fl.finalizeFlight("live1.bin", live_pages * PAYLOAD_PER_PAGE), Status::Ok);
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);   // re-armed while the scan may still run
    for (uint32_t p = 0; p < NAND_PAGES_PER_BLK; ++p) {
        const auto f = liveFrame(0xB2, p);
        ASSERT_EQ(fl.writeFrame(f.data(), f.size()), Status::Ok);
    }
    scan.join();
    nand.after_read = nullptr;
    ASSERT_EQ(scan_st, Status::Ok);
    ASSERT_EQ(fl.finalizeFlight("live2.bin", NAND_PAGES_PER_BLK * PAYLOAD_PER_PAGE), Status::Ok);
    EXPECT_EQ(bad_downloads, 0u);

    ASSERT_EQ(fl.index().size(), 4u);
    const FlightIndexEntry* orphan = nullptr;
    for (size_t i = 0; i < fl.index().size(); ++i)
        if (std::strncmp(fl.index().at(i).filename, "flight_recovered_", 17) == 0) orphan = &fl.index().at(i);
    ASSERT_NE(orphan, nullptr);
    expectLiveFlight(fl, orphan->filename, orphan_pages, 0x0F);
    expectLiveFlight(fl, "stored.bin", stored_pages, 0x5A);
    expectLiveFlight(fl, "live1.bin", live_pages, 0xA1);
    expectLiveFlight(fl, "live2.bin", NAND_PAGES_PER_BLK, 0xB2);
    for (size_t i = 0; i < fl.index().size(); ++i)
        for (size_t j = i + 1; j < fl.index().size(); ++j)
            EXPECT_NE(fl.index().at(i).flight_id, fl.index().at(j).flight_id) << i << " and " << j;
}

TEST(TRFlightLogDeferredScan, AFlightArmedBeforeTheScanTakesANewId) {
    // The flight cut off by the reboot holds index_.nextFlightId(): a flight
    // armed before the scan adopts it must not take the same id.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    makeLiveScanOrphan(nand, store, NAND_PAGES_PER_BLK, 0x0F);   // id 1
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, liveScanCfg(), &store), Status::Ok);
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    EXPECT_EQ(id, 2u);
    ASSERT_EQ(fl.runDeferredRecovery(), Status::Ok);
    ASSERT_EQ(fl.index().size(), 1u);
    EXPECT_EQ(fl.index().at(0).flight_id, 1u);
}

TEST(TRFlightLogDeferredScan, TwoOrphansBackToBackAreRecoveredApart) {
    // The OC reboots in flight, re-arms, and reboots again before its deferred
    // scan got to the first orphan: two orphans side by side at the next boot.
    // The run walk joins them; the scan used to recover one merged flight and
    // free the second's blocks as the first's tail.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    const uint32_t first_pages = 2 * NAND_PAGES_PER_BLK + 5;   // [32, 35) used of [32, 36)
    makeLiveScanOrphan(nand, store, first_pages, 0x0F);
    const uint32_t second_pages = 3 * NAND_PAGES_PER_BLK;
    {
        TR_FlightLog fl;
        ASSERT_EQ(fl.begin(nand, liveScanCfg(), &store), Status::Ok);   // deferred, never run
        uint32_t id = 0;
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
        ASSERT_EQ(fl.activeStartBlock(), 36u) << "the layout this test needs";
        for (uint32_t p = 0; p < second_pages; ++p) {
            const auto f = liveFrame(0xA1, p);
            ASSERT_EQ(fl.writeFrame(f.data(), f.size()), Status::Ok);
        }
    }
    TR_FlightLog fl;
    auto cfg = liveScanCfg();
    cfg.defer_recovery = false;
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
    ASSERT_EQ(fl.index().size(), 2u);
    const FlightIndexEntry& a = fl.index().at(0);
    const FlightIndexEntry& b = fl.index().at(1);
    EXPECT_EQ(a.start_block, 32u);
    EXPECT_EQ(a.n_blocks, 3u);
    EXPECT_EQ(b.start_block, 36u);
    EXPECT_EQ(b.n_blocks, 3u);
    EXPECT_NE(a.flight_id, b.flight_id);
    expectLiveFlight(fl, a.filename, first_pages, 0x0F);
    expectLiveFlight(fl, b.filename, second_pages, 0xA1);
    EXPECT_EQ(fl.bitmap().get(35), BLOCK_FREE) << "the first's unused tail";
    EXPECT_EQ(fl.bitmap().get(39), BLOCK_FREE) << "the second's unused tail";
}

TEST(TRFlightLogDeferredScan, AFailedScanLetsTheFlightBeingLoggedGoOn) {
    // A full index makes the deferred scan fail. That refuses new flights
    // (#1127), but the flight already being logged must not stop mid-flight.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog::Config cfg;
    cfg.prealloc_blocks     = 1;
    cfg.extend_blocks       = 1;
    cfg.flight_region_start = 32;
    cfg.flight_region_end   = 32 + 200;
    {
        TR_FlightLog fl;
        ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
        const auto f = liveFrame(0x11, 0);
        for (size_t n = 0; n < FlightIndex::MAX_ENTRIES; ++n) {
            uint32_t id = 0;
            ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
            ASSERT_EQ(fl.writeFrame(f.data(), f.size()), Status::Ok);
            char name[24];
            std::snprintf(name, sizeof(name), "f%03zu.bin", n);
            ASSERT_EQ(fl.finalizeFlight(name, PAYLOAD_PER_PAGE), Status::Ok);
        }
        uint32_t id = 0;
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);   // the orphan
        ASSERT_EQ(fl.writeFrame(f.data(), f.size()), Status::Ok);
    }
    TR_FlightLog fl;
    auto dcfg = cfg;
    dcfg.defer_recovery = true;
    ASSERT_EQ(fl.begin(nand, dcfg, &store), Status::Ok);
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    for (uint32_t p = 0; p < 10; ++p) {
        const auto f = liveFrame(0xA1, p);
        ASSERT_EQ(fl.writeFrame(f.data(), f.size()), Status::Ok);
    }
    EXPECT_NE(fl.runDeferredRecovery(), Status::Ok) << "the index is full";
    ASSERT_TRUE(fl.recoveryFailed());
    for (uint32_t p = 10; p < 3 * NAND_PAGES_PER_BLK; ++p) {
        const auto f = liveFrame(0xA1, p);
        ASSERT_EQ(fl.writeFrame(f.data(), f.size()), Status::Ok) << "page " << p;
    }
}

TEST(TRFlightLogFinalize, BadBlockMidFlightKeepsAllDataAndBlocks) {
    // #276 sibling (finalize path): a finalized flight (no brownout) that hit a
    // runtime bad block must size n_blocks from the physical span. Sizing the
    // trim from the logical byte count frees the post-gap block (data loss) and
    // shrinks the readable range — readFlightPage would EOF early.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    const uint32_t start_block = fl.activeStartBlock();

    const uint32_t BLOCK0_PAGES    = NAND_PAGES_PER_BLK;
    constexpr uint32_t AFTER_GAP_PAGES = 30;
    const uint32_t VALID_PAGES = BLOCK0_PAGES + AFTER_GAP_PAGES;  // 94

    std::vector<uint8_t> payload(PAYLOAD_PER_PAGE, 0x5A);
    for (uint32_t i = 0; i < BLOCK0_PAGES; ++i)
        ASSERT_EQ(fl.writeFrame(payload.data(), payload.size()), Status::Ok);
    nand.injectProgramFailOnce(start_block + 1, 0);
    for (uint32_t i = 0; i < AFTER_GAP_PAGES; ++i)
        ASSERT_EQ(fl.writeFrame(payload.data(), payload.size()), Status::Ok);

    ASSERT_EQ(fl.finalizeFlight("flight.bin", VALID_PAGES * PAYLOAD_PER_PAGE),
              Status::Ok);

    const FlightIndexEntry* e = fl.index().findByFilename("flight.bin");
    ASSERT_NE(e, nullptr);
    EXPECT_EQ(e->n_blocks, 3u);  // physical span (0,1,2), not ceil(94/64)=2
    EXPECT_EQ(e->final_bytes, VALID_PAGES * PAYLOAD_PER_PAGE);
    // The block holding post-gap data must NOT have been freed by the trim.
    EXPECT_EQ(fl.bitmap().get(start_block + 2), BLOCK_ALLOCATED);

    // All pages read back clean — no early EOF into the (would-be) freed region.
    for (uint32_t p = 0; p < VALID_PAGES; ++p) {
        std::vector<uint8_t> out(PAYLOAD_PER_PAGE, 0x00);
        size_t out_len = 0;
        ASSERT_EQ(fl.readFlightPage("flight.bin", p * PAYLOAD_PER_PAGE,
                                    out.data(), out.size(), out_len),
                  Status::Ok) << "page " << p;
        ASSERT_EQ(out_len, PAYLOAD_PER_PAGE) << "page " << p;
        for (uint8_t b : out) ASSERT_EQ(b, 0x5Au) << "garbage at page " << p;
    }
}

// Helper for the #371 relocation tests: fill a page with a byte equal to its
// logical index so a *shift* (not just a loss) is detectable on read-back.
// Frame count is kept < 256 so the byte uniquely identifies the frame.
namespace {
void writeIndexedFrame(TR_FlightLog& fl, uint32_t idx) {
    std::vector<uint8_t> payload(PAYLOAD_PER_PAGE, static_cast<uint8_t>(idx));
    ASSERT_EQ(fl.writeFrame(payload.data(), payload.size()), Status::Ok);
}
void expectIndexedReadback(TR_FlightLog& fl, const char* name, uint32_t total) {
    for (uint32_t p = 0; p < total; ++p) {
        std::vector<uint8_t> out(PAYLOAD_PER_PAGE, 0xEE);
        size_t out_len = 0;
        ASSERT_EQ(fl.readFlightPage(name, p * PAYLOAD_PER_PAGE, out.data(),
                                    out.size(), out_len), Status::Ok)
            << "page " << p;
        ASSERT_EQ(out_len, PAYLOAD_PER_PAGE) << "early EOF at page " << p;
        for (uint8_t b : out)
            ASSERT_EQ(b, static_cast<uint8_t>(p))
                << "misaligned/lost data at logical page " << p;
    }
}
}  // namespace

TEST(TRFlightLogFinalize, MidBlockFailureRelocatesSalvagedPagesInOrder) {
    // #371: a program failure at page p>0 must relocate the p pages already
    // written in the block (not orphan them + shift everything after). The
    // pre-fix code marked the whole block BAD and skipped it, losing those p
    // pages and misaligning the rest — undetectable with same-byte payloads,
    // so this fills each page with its logical index.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    const uint32_t start_block = fl.activeStartBlock();

    const uint32_t BLOCK0 = NAND_PAGES_PER_BLK;  // 64 -> fills block 0
    constexpr uint32_t P      = 10;                  // fail at page 10 of block 1
    constexpr uint32_t TAIL   = 40;
    const uint32_t TOTAL  = BLOCK0 + P + TAIL;   // 114 frames (< 256)

    // Frame (BLOCK0+P) is the write that hits the injected failure; the P
    // frames before it (block 1 pages 0..P-1) are the salvaged ones.
    nand.injectProgramFailOnce(start_block + 1, P);
    for (uint32_t i = 0; i < TOTAL; ++i) writeIndexedFrame(fl, i);

    EXPECT_EQ(fl.salvagedBlockCount(), 1u);       // block 1 relocated (p>0)
    EXPECT_EQ(fl.unrecoverablePageCount(), 0u);   // every page re-read fine

    ASSERT_EQ(fl.finalizeFlight("f.bin", TOTAL * PAYLOAD_PER_PAGE), Status::Ok);
    const FlightIndexEntry* e = fl.index().findByFilename("f.bin");
    ASSERT_NE(e, nullptr);
    EXPECT_EQ(e->final_bytes, TOTAL * PAYLOAD_PER_PAGE);
    EXPECT_EQ(fl.bitmap().get(start_block + 1), BLOCK_BAD);  // retired

    expectIndexedReadback(fl, "f.bin", TOTAL);

    // Survives a reboot (index + data reload) with the same alignment.
    TR_FlightLog fl2;
    ASSERT_EQ(fl2.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    expectIndexedReadback(fl2, "f.bin", TOTAL);
}

TEST(TRFlightLogFinalize, MidBlockFailureCascadesToSecondBadBlock) {
    // Salvage destination ALSO fails mid-relocation: the relocation restarts
    // into the next block, re-reading the (still-readable) source, so no
    // salvaged page is dropped even across two bad blocks.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    const uint32_t start_block = fl.activeStartBlock();

    const uint32_t BLOCK0 = NAND_PAGES_PER_BLK;
    constexpr uint32_t P      = 10;
    constexpr uint32_t TAIL   = 40;
    const uint32_t TOTAL  = BLOCK0 + P + TAIL;

    nand.injectProgramFailOnce(start_block + 1, P);       // block 1 page 10
    nand.injectProgramFailOnce(start_block + 2, 5);       // block 2 page 5 (salvage dst)
    for (uint32_t i = 0; i < TOTAL; ++i) writeIndexedFrame(fl, i);

    EXPECT_EQ(fl.salvagedBlockCount(), 1u);       // one source block salvaged
    EXPECT_EQ(fl.unrecoverablePageCount(), 0u);
    EXPECT_EQ(fl.bitmap().get(start_block + 1), BLOCK_BAD);
    EXPECT_EQ(fl.bitmap().get(start_block + 2), BLOCK_BAD);  // failed destination

    ASSERT_EQ(fl.finalizeFlight("f.bin", TOTAL * PAYLOAD_PER_PAGE), Status::Ok);
    expectIndexedReadback(fl, "f.bin", TOTAL);
}

TEST(TRFlightLogFinalize, MidBlockFailureUnreadableSalvagePageKeepsAlignment) {
    // If a salvaged page cannot be re-read (a committed page that won't read
    // back — genuinely unrecoverable), a zeroed placeholder is written so the
    // stream stays ALIGNED (one lost page, not a shift of everything after).
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    const uint32_t start_block = fl.activeStartBlock();

    const uint32_t BLOCK0 = NAND_PAGES_PER_BLK;
    constexpr uint32_t P      = 10;
    constexpr uint32_t TAIL   = 20;
    const uint32_t TOTAL  = BLOCK0 + P + TAIL;
    const uint32_t LOST   = BLOCK0 + 3;  // salvage page 3 of block 1 won't read

    nand.injectProgramFailOnce(start_block + 1, P);
    nand.injectReadErrorPersistent(start_block + 1, 3);  // salvage re-read fails
    for (uint32_t i = 0; i < TOTAL; ++i) writeIndexedFrame(fl, i);

    EXPECT_EQ(fl.salvagedBlockCount(), 1u);
    EXPECT_EQ(fl.unrecoverablePageCount(), 1u);  // exactly the one page

    ASSERT_EQ(fl.finalizeFlight("f.bin", TOTAL * PAYLOAD_PER_PAGE), Status::Ok);

    // Every page except the unrecoverable one reads its own index; the lost
    // page reads as the zeroed placeholder — alignment preserved either way.
    for (uint32_t p = 0; p < TOTAL; ++p) {
        std::vector<uint8_t> out(PAYLOAD_PER_PAGE, 0xEE);
        size_t out_len = 0;
        ASSERT_EQ(fl.readFlightPage("f.bin", p * PAYLOAD_PER_PAGE, out.data(),
                                    out.size(), out_len), Status::Ok) << "page " << p;
        ASSERT_EQ(out_len, PAYLOAD_PER_PAGE) << "page " << p;
        const uint8_t expect = (p == LOST) ? 0x00 : static_cast<uint8_t>(p);
        for (uint8_t b : out) ASSERT_EQ(b, expect) << "page " << p;
    }
}

// ================================================================
// TR_NandBackend_esp — Stage 1 stub is not yet wired to real hardware.
// These tests only verify the class satisfies the interface; Stage 2 will
// replace the stubs with real SPI NAND calls and land proper tests.
// ================================================================

TEST(TRNandBackendEsp, StubInstantiatesAndReturnsFailures) {
    tr_flightlog::TR_NandBackend_esp backend;
    uint8_t buf[NAND_PAGE_SIZE_MAX] = {};
    EXPECT_FALSE(backend.readPage(0, 0, buf));
    EXPECT_FALSE(backend.programPage(0, 0, buf));
    EXPECT_FALSE(backend.eraseBlock(0));
    EXPECT_FALSE(backend.markBlockBad(0));
    EXPECT_TRUE(backend.isBlockBad(0));  // conservative — all blocks "bad"
}

// ================================================================
// NvsBitmapStore — real implementation only exists on ESP-IDF; host
// compiles to a stub so TR_FlightLog::begin() falls back to a fresh
// chip + seed-from-backend. These tests guard that contract so the
// host build behaves the same as a first-boot-on-new-firmware path.
// ================================================================

TEST(NvsBitmapStore, HostStubReturnsFalseForBothOps) {
    tr_flightlog::NvsBitmapStore store;
    uint8_t buf[tr_flightlog::BlockStateBitmap::SERIALIZED_SIZE_MAX] = {};
    EXPECT_FALSE(store.load(buf, sizeof(buf)));
    EXPECT_FALSE(store.save(buf, sizeof(buf)));
}

TEST(NvsBitmapStore, TRFlightLogAcceptsNvsStoreOnHostWithFreshSeed) {
    // Using an NvsBitmapStore on host should behave identically to passing
    // nullptr — begin() sees load() fail, seeds from backend, (tries to)
    // persist via save() which also fails silently. No crash.
    FakeNandBackend nand;
    nand.injectFactoryBadBlock(77);
    tr_flightlog::NvsBitmapStore store;

    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    EXPECT_EQ(fl.bitmap().get(77), BLOCK_BAD);
}

TEST(TRFlightLogBrownout, FinalizedFlightsAreNotRecovered) {
    // A normal finalized flight must not be double-counted by the scanner.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    {
        TR_FlightLog fl;
        ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
        uint32_t id = 0;
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
        uint8_t payload[16] = {0};
        ASSERT_EQ(fl.writeFrame(payload, sizeof(payload)), Status::Ok);
        ASSERT_EQ(fl.finalizeFlight("flight_001.bin", NAND_PAGE_SIZE), Status::Ok);
    }

    TR_FlightLog fl2;
    ASSERT_EQ(fl2.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    // Expect exactly the one entry we finalized — no synthetic recovery one.
    EXPECT_EQ(fl2.index().size(), 1u);
    EXPECT_STREQ(fl2.index().at(0).filename, "flight_001.bin");
}

TEST(TRFlightLogRename, PersistsAcrossReboot) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    {
        TR_FlightLog fl;
        ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
        uint32_t id = 0;
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
        ASSERT_EQ(fl.finalizeFlight("flight_001.bin", 100), Status::Ok);
        ASSERT_EQ(fl.renameFlight("flight_001.bin",
                                  "flight_20260422_143000.bin"), Status::Ok);
    }
    TR_FlightLog fl2;
    ASSERT_EQ(fl2.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    EXPECT_EQ(fl2.index().size(), 1u);
    EXPECT_STREQ(fl2.index().at(0).filename, "flight_20260422_143000.bin");
}

TEST(TRFlightLogRead, CapsReadAtFileEnd) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);

    // Write a full-payload frame but declare final_bytes = 100 to prove
    // the read caps at the declared file size even when more NAND data exists.
    std::vector<uint8_t> payload(PAYLOAD_PER_PAGE, 0x5A);
    ASSERT_EQ(fl.writeFrame(payload.data(), payload.size()), Status::Ok);
    ASSERT_EQ(fl.finalizeFlight("f.bin", 100), Status::Ok);

    uint8_t out[NAND_PAGE_SIZE_MAX] = {};
    size_t out_len = 0;
    ASSERT_EQ(fl.readFlightPage("f.bin", 0, out, sizeof(out), out_len), Status::Ok);
    EXPECT_EQ(out_len, 100u);  // capped at final_bytes
    for (size_t i = 0; i < 100; ++i) EXPECT_EQ(out[i], 0x5A);
}

// ================================================================
// #388 — cross-core locking. The single flightlog instance is mutated from
// two pinned tasks: Core-0 flush (prepareFlight / writeFrame / finalizeFlight)
// and Core-1 oc_loop BLE handler (deleteFlight, listFlights, readFlightPage).
// Without a lock, a BLE delete concurrent with a flush-side finalize/prepare
// interleaves two erase+program sequences on the dual index snapshot and can
// tear BOTH copies -> next boot both CRC-fail and all flight metadata is lost.
// The fix guards every flight-log entry point with one mutex, so at most one
// operation touches the NAND / index / bitmap at a time.
// ================================================================

namespace {

// Wraps a FakeNandBackend and measures how many threads are ever inside a NAND
// op at once. TR_FlightLog only reaches the backend from inside a guarded
// flight-log operation, so post-#388 the mutex serializes every caller and the
// observed concurrency is 1. Pre-fix, the two cores reach the backend at the
// same time and it climbs to 2.
//
// An internal io_mutex_ serializes the inner (non-thread-safe) fake so a
// pre-fix data race can't segfault it before the assertion runs; concurrency
// is sampled by an atomic counter taken BEFORE that mutex, with a short window
// (only while `armed`) so the sample reflects true flight-log-level overlap.
class SerializationProbeBackend : public tr_flightlog::TR_NandBackend {
public:
    explicit SerializationProbeBackend(FakeNandBackend& inner) : inner_(inner) {}

    void arm()  { armed_.store(true); }
    int  maxConcurrency() const { return max_concurrency_.load(); }

    bool readPage(uint32_t b, uint32_t p, uint8_t* out) override {
        ScopedProbe probe(*this);
        std::lock_guard<std::mutex> lk(io_mutex_);
        return inner_.readPage(b, p, out);
    }
    // #671: geometry pass-throughs (no probing — pure metadata).
    uint32_t pageSize() const override { return inner_.pageSize(); }
    uint32_t pagesPerBlock() const override { return inner_.pagesPerBlock(); }
    uint32_t blockCount() const override { return inner_.blockCount(); }

    bool programPage(uint32_t b, uint32_t p, const uint8_t* d) override {
        ScopedProbe probe(*this);
        std::lock_guard<std::mutex> lk(io_mutex_);
        return inner_.programPage(b, p, d);
    }
    bool eraseBlock(uint32_t b) override {
        ScopedProbe probe(*this);
        std::lock_guard<std::mutex> lk(io_mutex_);
        return inner_.eraseBlock(b);
    }
    bool isBlockBad(uint32_t b) override {
        ScopedProbe probe(*this);
        std::lock_guard<std::mutex> lk(io_mutex_);
        return inner_.isBlockBad(b);
    }
    bool markBlockBad(uint32_t b) override {
        ScopedProbe probe(*this);
        std::lock_guard<std::mutex> lk(io_mutex_);
        return inner_.markBlockBad(b);
    }

private:
    struct ScopedProbe {
        SerializationProbeBackend& s;
        explicit ScopedProbe(SerializationProbeBackend& self) : s(self) {
            int now = s.active_.fetch_add(1) + 1;
            int prev = s.max_concurrency_.load();
            while (now > prev &&
                   !s.max_concurrency_.compare_exchange_weak(prev, now)) {}
            if (s.armed_.load())  // widen the overlap window during the race phase
                std::this_thread::sleep_for(std::chrono::microseconds(40));
        }
        ~ScopedProbe() { s.active_.fetch_sub(1); }
        ScopedProbe(const ScopedProbe&) = delete;
        ScopedProbe& operator=(const ScopedProbe&) = delete;
    };

    FakeNandBackend& inner_;
    std::mutex       io_mutex_;
    std::atomic<int> active_{0};
    std::atomic<int> max_concurrency_{0};
    std::atomic<bool> armed_{false};
};

}  // namespace

TEST(TRFlightLogConcurrency, FlushAndBleOpsAreSerialized) {
    FakeNandBackend inner;
    SerializationProbeBackend nand(inner);

    // prealloc_blocks=1 lets us cycle many short flights without exhausting the
    // region; bitmap_store=nullptr keeps the probe focused on the index path.
    TR_FlightLog::Config cfg;
    cfg.prealloc_blocks = 1;

    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, cfg, nullptr), Status::Ok);

    // Seed a pool of flights for the BLE thread to read and delete.
    constexpr int kSeeds = 8;
    for (int i = 0; i < kSeeds; ++i) {
        uint32_t id = 0;
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
        std::vector<uint8_t> payload(64, static_cast<uint8_t>(i));
        ASSERT_EQ(fl.writeFrame(payload.data(), payload.size()), Status::Ok);
        char name[32];
        std::snprintf(name, sizeof(name), "seed_%02d.bin", i);
        ASSERT_EQ(fl.finalizeFlight(name, 64), Status::Ok);
    }

    constexpr int kRuns = 60;
    std::atomic<bool> go{false};
    std::atomic<int>  created{0};

    // Core-0 role: create + finalize new flights (prepare erase, page write,
    // index append + dual-copy save).
    std::thread creator([&] {
        while (!go.load()) { std::this_thread::yield(); }
        for (int i = 0; i < kRuns; ++i) {
            uint32_t id = 0;
            if (fl.prepareFlight(id) != Status::Ok) continue;
            std::vector<uint8_t> payload(64, 0xA5);
            fl.writeFrame(payload.data(), payload.size());
            char name[32];
            std::snprintf(name, sizeof(name), "run_%03d.bin", i);
            if (fl.finalizeFlight(name, 64) == Status::Ok) created.fetch_add(1);
        }
    });

    // Core-1 role: read + delete seeded flights, then churn list/read against
    // the creator's freshly finalized flights.
    std::thread ble([&] {
        while (!go.load()) { std::this_thread::yield(); }
        for (int i = 0; i < kSeeds; ++i) {
            char name[32];
            std::snprintf(name, sizeof(name), "seed_%02d.bin", i);
            uint8_t buf[64];
            size_t got = 0;
            fl.readFlightPage(name, 0, buf, sizeof(buf), got);
            fl.deleteFlight(name);
        }
        for (int i = 0; i < kRuns; ++i) {
            FlightIndexEntry out[4] = {};
            fl.listFlights(out, 4, 0, 4);
            char name[32];
            std::snprintf(name, sizeof(name), "run_%03d.bin", i);
            uint8_t buf[64];
            size_t got = 0;
            fl.readFlightPage(name, 0, buf, sizeof(buf), got);
        }
    });

    nand.arm();
    go.store(true);
    creator.join();
    ble.join();

    // (1) The lock held: no two flight-log operations were ever in flight at
    //     once on the NAND backend. Pre-#388 this reaches 2.
    EXPECT_EQ(nand.maxConcurrency(), 1)
        << "flight-log operations overlapped on the NAND backend — index/bitmap "
           "mutation is not mutually exclusive (#388)";

    // (2) The on-flash index survived intact: reload it and confirm no tear
    //     (never the empty-both-copies catastrophe) and every surviving entry
    //     is well-formed.
    TR_FlightLog fl2;
    ASSERT_EQ(fl2.begin(nand, cfg, nullptr), Status::Ok);
    const size_t n = fl2.index().size();
    EXPECT_GT(n, 0u) << "index reloaded empty — both snapshot copies torn (#388)";
    for (size_t i = 0; i < n; ++i) {
        const FlightIndexEntry& e = fl2.index().at(i);
        EXPECT_EQ(e.magic, FLGT_MAGIC) << "torn/garbled index entry " << i;
        EXPECT_GT(std::strlen(e.filename), 0u) << "empty filename at entry " << i;
        EXPECT_LT(std::strlen(e.filename), sizeof(e.filename))
            << "unterminated filename at entry " << i;
    }
}

// ================================================================
// #1126 / #1127 — a failure to READ the index must not look like a fresh
// chip, and a failure to RECOVER must not take the whole surface offline.
// ================================================================

// #1126: inspect() returns the same default SnapshotInfo{valid=false} for five
// different causes — alloc failure, readPage failure, bad magic, oversized
// entry_count and CRC mismatch — and load() then reads "neither copy valid" as
// "fresh chip, empty index" and returns Ok. On a populated chip a transient
// read failure therefore presents as an empty index, and the caller proceeds to
// treat every stored flight as unindexed.
TEST(FlightIndexLoad, BackendReadFailureIsNotAFreshChip) {
    FakeNandBackend nand;

    // Populate and persist a real index.
    {
        FlightIndex idx;
        ASSERT_EQ(idx.append(makeEntry(1, "flight_1.bin", 10, 2, 4096)), Status::Ok);
        ASSERT_EQ(idx.append(makeEntry(2, "flight_2.bin", 12, 2, 4096)), Status::Ok);
        ASSERT_EQ(idx.save(nand, META_A, META_B), Status::Ok);
    }

    // Both copies are physically present but unreadable.
    nand.injectReadErrorPersistent(META_A, 0);
    nand.injectReadErrorPersistent(META_B, 0);

    FlightIndex idx2;
    const Status st = idx2.load(nand, META_A, META_B);

    // Ok here is the defect: it is indistinguishable from a genuinely blank
    // chip, and every caller treats it as one.
    EXPECT_NE(st, Status::Ok)
        << "a read failure on both index copies must not report Ok";
    EXPECT_EQ(st, Status::BackendFailed);
    EXPECT_EQ(idx2.size(), 0u);
}

// A genuinely blank chip must still be Ok — the fix must not turn a fresh chip
// into an error.
TEST(FlightIndexLoad, TrulyBlankChipStillLoadsOk) {
    FakeNandBackend nand;
    FlightIndex idx;
    EXPECT_EQ(idx.load(nand, META_A, META_B), Status::Ok);
    EXPECT_EQ(idx.size(), 0u);
}

// A corrupt-but-readable snapshot is also not a backend failure: the bytes
// arrived, they just did not parse. begin() tolerates CrcMismatch by design.
TEST(FlightIndexLoad, CorruptSnapshotIsDistinguishedFromReadFailure) {
    FakeNandBackend nand;
    {
        FlightIndex idx;
        ASSERT_EQ(idx.append(makeEntry(1, "flight_1.bin", 10, 2, 4096)), Status::Ok);
        ASSERT_EQ(idx.save(nand, META_A, META_B), Status::Ok);
    }
    // Corrupt the payload without touching readability: clear bits in the
    // entry area so the CRC no longer matches (program only clears 1->0).
    std::vector<uint8_t> page(NAND_PAGE_SIZE, 0xFF);
    ASSERT_TRUE(nand.readPage(META_A, 0, page.data()));
    page[sizeof(tr_flightlog::MetadataHeader) + 4] = 0x00;
    ASSERT_TRUE(nand.programPage(META_A, 0, page.data()));

    FlightIndex idx2;
    const Status st = idx2.load(nand, META_A, META_B);
    EXPECT_NE(st, Status::BackendFailed)
        << "a parse/CRC failure is not a backend read failure";
}

// #1126, end to end: the damage is not the empty index, it is what the boot
// path then does with it — brownout recovery sees every stored flight as an
// orphan, merges the runs into one synthetic entry and saves that over both
// index copies, after which the real flights are gone.
TEST(TRFlightLogBrownout, IndexReadFailureDoesNotDestroyStoredFlights) {
    FakeNandBackend nand;
    MemoryBitmapStore store;

    // Boot 1 — fly and finalize two flights.
    {
        TR_FlightLog fl;
        ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
        uint8_t payload[64];
        std::memset(payload, 0xC3, sizeof(payload));
        for (int f = 0; f < 2; ++f) {
            uint32_t fid = 0;
            ASSERT_EQ(fl.prepareFlight(fid), Status::Ok);
            for (int i = 0; i < 40; ++i) {
                ASSERT_EQ(fl.writeFrame(payload, sizeof(payload)), Status::Ok);
            }
            char name[32];
            std::snprintf(name, sizeof(name), "flight_%d.bin", f);
            ASSERT_EQ(fl.finalizeFlight(name, 40 * 64), Status::Ok);
        }
        ASSERT_EQ(fl.index().size(), 2u);
    }

    // Boot 2 — both index copies unreadable. begin() must refuse rather than
    // proceed on an empty index.
    {
        TR_FlightLog fl2;
        nand.injectReadErrorPersistent(META_A, 0);
        nand.injectReadErrorPersistent(META_B, 0);
        const Status st = fl2.begin(nand, TR_FlightLog::Config{}, &store);
        EXPECT_NE(st, Status::Ok)
            << "begin() must not proceed when the index could not be read";
    }

    // Boot 3 — the fault clears (contents intact; reset() would blank the chip).
    nand.clearReadErrors();
    {
        TR_FlightLog fl3;
        ASSERT_EQ(fl3.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
        EXPECT_EQ(fl3.index().size(), 2u)
            << "a transient index read failure destroyed stored flights";
    }
}

// #1127: begin() sets initialized_ = false on ANY non-Ok from
// scanForBrownoutRecovery(). initialized_ gates listFlights, readFlightPage,
// deleteFlight and renameFlight as well as the write path — so a single failed
// recovery takes the stored flights offline AND removes the delete that would
// free the space causing the failure. It repeats identically every boot.
TEST(TRFlightLogBrownout, RecoveryFailureKeepsStoredFlightsManageable) {
    FakeNandBackend nand;
    MemoryBitmapStore store;

    // Boot 1 — one finalized flight (goes in the index), then a second flight
    // left unfinalized so the next boot has an orphan run to recover.
    {
        TR_FlightLog fl;
        ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
        uint8_t payload[64];
        std::memset(payload, 0x5A, sizeof(payload));

        uint32_t fid = 0;
        ASSERT_EQ(fl.prepareFlight(fid), Status::Ok);
        for (int i = 0; i < 40; ++i) {
            ASSERT_EQ(fl.writeFrame(payload, sizeof(payload)), Status::Ok);
        }
        ASSERT_EQ(fl.finalizeFlight("keeper.bin", 40 * 64), Status::Ok);

        ASSERT_EQ(fl.prepareFlight(fid), Status::Ok);
        for (int i = 0; i < 40; ++i) {
            ASSERT_EQ(fl.writeFrame(payload, sizeof(payload)), Status::Ok);
        }
        // No finalizeFlight — the brownout.
    }

    // Boot 2 — recovery finds the orphan, appends an entry, and fails to
    // persist it. Whichever copy save() targets, the first program fails.
    TR_FlightLog fl2;
    nand.injectProgramFailOnce(META_A, 0);
    nand.injectProgramFailOnce(META_B, 0);
    const Status st = fl2.begin(nand, TR_FlightLog::Config{}, &store);
    ASSERT_NE(st, Status::Ok) << "test precondition: recovery must have failed";

    // The failure is real and must be reported — but it must not disarm the
    // management surface. The operator has to be able to see the flight that
    // is already on the chip, download it, and delete it to free space.
    EXPECT_TRUE(fl2.isInitialized())
        << "a failed recovery scan must not take the whole log surface offline";

    FlightIndexEntry listed[8]{};
    const size_t n = fl2.listFlights(listed, 8, 0, 8);
    EXPECT_GE(n, 1u) << "stored flights must remain listable after a failed recovery";

    EXPECT_EQ(fl2.deleteFlight("keeper.bin"), Status::Ok)
        << "delete is the remedy for the index-full case that causes this; "
           "gating it on the same flag makes the failure self-sustaining";

    // The other half of the contract: the surface stays readable, but the
    // orphaned range is unresolved, so no NEW flight may start. This is what
    // keeps ocStorageHealth() red — the scorecard must not go green just
    // because the log surface is initialized again.
    EXPECT_TRUE(fl2.recoveryFailed());
    uint32_t fid_after = 0;
    EXPECT_EQ(fl2.prepareFlight(fid_after), Status::RecoveryPending)
        << "a new flight must not be allocated over an unresolved orphan run";
    uint8_t p2[16]{};
    EXPECT_EQ(fl2.writeFrame(p2, sizeof(p2)), Status::RecoveryPending);
}

// ---------------------------------------------------------------------------
// #1155 item 13: a delete whose index persist fails must not remove the
// flight from the listing.
// ---------------------------------------------------------------------------
TEST(TRFlightLogDelete, FailedIndexSaveKeepsTheFlight) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    TR_FlightLog::Config cfg;
    cfg.prealloc_blocks = 4;
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    const uint32_t start = fl.activeStartBlock();
    ASSERT_EQ(fl.finalizeFlight("flight_001.bin", 100), Status::Ok);

    // save() targets the older-or-invalid index copy; arm a one-shot program
    // failure on page 0 of BOTH copies so whichever the delete picks fails.
    nand.injectProgramFailOnce(fl.config().metadata_blocks[0], 0);
    nand.injectProgramFailOnce(fl.config().metadata_blocks[1], 0);
    EXPECT_EQ(fl.deleteFlight("flight_001.bin"), Status::BackendFailed);

    // Still listed, block still held: RAM, NAND and bitmap agree. (finalize
    // already released the unused tail of the 4-block preallocation, so the
    // flight owns exactly its first block here — same as the happy-path test.)
    ASSERT_EQ(fl.index().size(), 1u);
    EXPECT_NE(fl.index().findByFilename("flight_001.bin"), nullptr);
    EXPECT_EQ(fl.bitmap().get(start), BLOCK_ALLOCATED);

    // The retry lands once the fault has passed.
    ASSERT_EQ(fl.deleteFlight("flight_001.bin"), Status::Ok);
    EXPECT_EQ(fl.index().size(), 0u);
    for (uint32_t b = start; b < start + 4; ++b) {
        EXPECT_EQ(fl.bitmap().get(b), BLOCK_FREE) << "block " << b;
    }
}

// ---------------------------------------------------------------------------
// #1155 item 19: a filename the entry cannot hold is refused, not truncated.
// ---------------------------------------------------------------------------
TEST(TRFlightLogFinalize, RejectsFilenameLongerThanTheEntry) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    TR_FlightLog::Config cfg;
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);

    // 28 characters: the OC's pre-#1155 MRAM-recovery name from id 10 on,
    // which strncpy cut to "flight_mram_recovered_10.bi".
    const char* too_long = "flight_mram_recovered_10.bin";
    ASSERT_EQ(std::strlen(too_long), sizeof(FlightIndexEntry::filename));
    EXPECT_EQ(fl.finalizeFlight(too_long, 100), Status::OutOfRange);
    EXPECT_TRUE(fl.isFlightActive());          // nothing was closed under a bad name
    EXPECT_EQ(fl.index().size(), 0u);
    EXPECT_EQ(fl.finalizeFlight(nullptr, 100), Status::OutOfRange);

    // The longest legal form and the new recovery prefix both fit.
    ASSERT_EQ(fl.finalizeFlight("flight_20260909_143005.bin", 100), Status::Ok);
    EXPECT_FALSE(fl.isFlightActive());
    EXPECT_STREQ(fl.index().at(0).filename, "flight_20260909_143005.bin");
}

// ---------------------------------------------------------------------------
// #1235 item 3: the flight-region free count.
//
// bitmap().countInState(BLOCK_FREE) walks the whole die, and the 32 LFS
// pre-region blocks plus the 4 metadata blocks are never allocated by this
// layer, so they always read FREE — the count sits 36 high on every shipping
// geometry. The OC fed it to shStorageState() against prealloc_blocks (80) and
// the BAD trip point moved from 80 genuinely free region blocks to 44.
// regionFreeBlocks() is the number the thresholds were written for, and the
// one the #315 eviction floor was already measured against.
// ---------------------------------------------------------------------------

TEST(BlockStateBitmap, CountInStateRangeIsScopedAndClamped) {
    BlockStateBitmap bm;
    bm.setBlockCount(G.blocks);
    bm.set(10, BLOCK_ALLOCATED);
    bm.set(11, BLOCK_BAD);
    bm.set(G.blocks - 1, BLOCK_ALLOCATED);

    // The whole die, both ways.
    EXPECT_EQ(bm.countInStateRange(BLOCK_FREE, 0, G.blocks), NAND_BLOCK_COUNT - 3);
    EXPECT_EQ(bm.countInStateRange(BLOCK_FREE, 0, G.blocks), bm.countInState(BLOCK_FREE));
    EXPECT_EQ(bm.countInStateRange(BLOCK_BAD, 0, G.blocks), 1u);
    // A window: [10, 12) holds one ALLOCATED and one BAD, no FREE.
    EXPECT_EQ(bm.countInStateRange(BLOCK_FREE, 10, 12), 0u);
    EXPECT_EQ(bm.countInStateRange(BLOCK_ALLOCATED, 10, 12), 1u);
    EXPECT_EQ(bm.countInStateRange(BLOCK_FREE, 12, 20), 8u);
    // `end` past the die is clamped; empty and inverted ranges count nothing.
    EXPECT_EQ(bm.countInStateRange(BLOCK_FREE, G.blocks - 2, G.blocks + 100), 1u);
    EXPECT_EQ(bm.countInStateRange(BLOCK_FREE, 20, 20), 0u);
    EXPECT_EQ(bm.countInStateRange(BLOCK_FREE, 30, 20), 0u);
}

TEST(TRFlightLogRegionFree, ExcludesThePreRegionAndMetadataBlocks) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    TR_FlightLog::Config cfg;   // region [32, blocks - 4), metadata in the top four
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);

    const uint32_t region = fl.config().flight_region_end - fl.config().flight_region_start;
    ASSERT_EQ(fl.config().flight_region_start, 32u);
    ASSERT_EQ(NAND_BLOCK_COUNT - fl.config().flight_region_end, 4u);

    EXPECT_EQ(fl.regionFreeBlocks(), region);
    // The whole-die count is exactly 36 higher: the defect, as arithmetic.
    EXPECT_EQ(fl.bitmap().countInState(BLOCK_FREE), region + 32u + 4u);
}

TEST(TRFlightLogRegionFree, FollowsAllocationAndInRegionBadBlocksOnly) {
    FakeNandBackend nand;
    nand.injectFactoryBadBlock(3);      // pre-region: invisible to the region count
    nand.injectFactoryBadBlock(100);    // in-region: one block the region cannot use
    MemoryBitmapStore store;
    TR_FlightLog fl;
    TR_FlightLog::Config cfg;
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
    const uint32_t region = fl.config().flight_region_end - fl.config().flight_region_start;

    EXPECT_EQ(fl.regionFreeBlocks(), region - 1);
    EXPECT_EQ(fl.bitmap().countInState(BLOCK_FREE), region - 1 + 35u);

    // Arming a flight reserves prealloc blocks out of the region...
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    EXPECT_EQ(fl.regionFreeBlocks(), region - 1 - cfg.prealloc_blocks);
    // ...finalizing trims the unwritten tail back to what the flight used
    // (one block for a one-page flight), and deleting gives the rest back.
    ASSERT_EQ(fl.finalizeFlight("flight_001.bin", 4096), Status::Ok);
    ASSERT_EQ(fl.index().size(), 1u);
    const uint32_t kept = fl.index().at(0).n_blocks;
    EXPECT_EQ(kept, 1u);
    EXPECT_EQ(fl.regionFreeBlocks(), region - 1 - kept);
    ASSERT_EQ(fl.deleteFlight("flight_001.bin"), Status::Ok);
    EXPECT_EQ(fl.regionFreeBlocks(), region - 1);
}

TEST(TRFlightLogRegionFree, ReadsZeroWhenTheRegionIsFullWhileTheDieCountStillReads36) {
    // The trip-point shift end to end: a region with no room at all, on which
    // the whole-die count still claims 36 free blocks. With prealloc 4 that
    // is "room for nine flights" against a region that cannot take one.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    auto cfg = smallRegionCfg(4, 3);   // region [32, 44): exactly three flights
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
    ASSERT_EQ(flyFullFlight(fl, "flight_001.bin"), Status::Ok);
    ASSERT_EQ(flyFullFlight(fl, "flight_002.bin"), Status::Ok);
    ASSERT_EQ(flyFullFlight(fl, "flight_003.bin"), Status::Ok);

    EXPECT_EQ(fl.regionFreeBlocks(), 0u);
    EXPECT_EQ(fl.bitmap().countInState(BLOCK_FREE), NAND_BLOCK_COUNT - 12u);
    uint32_t id = 0;
    EXPECT_EQ(fl.prepareFlight(id), Status::NoSpace);   // the region agrees with itself
}

// #1758: the room is what lies after the start the search picks.
TEST(BlockStateBitmap, FindRoomiestFreeChoosesByTheRoomFromItsStart) {
    BlockStateBitmap bm;
    bm.markAllocatedRange(0, 100);
    bm.markFreeRange(10, 20);    // stretch [10, 30) ...
    bm.set(12, BLOCK_BAD);       // ... whose first 4-run starts at 13: 17 blocks of room
    bm.markFreeRange(40, 18);    // stretch [40, 58): 18 blocks of room
    uint32_t start = 0, room = 0;
    ASSERT_TRUE(bm.findRoomiestFree(4, 0, 100, start, &room));
    EXPECT_EQ(start, 40u) << "19 FREE in the first stretch, but only 17 after its start";
    EXPECT_EQ(room, 18u);
}

TEST(BlockStateBitmap, FindRoomiestFreeLeavesTheRoomAloneWhenNothingFits) {
    BlockStateBitmap bm;
    bm.markAllocatedRange(0, NAND_BLOCK_COUNT_MAX);
    uint32_t start = 5, room = 99;
    EXPECT_FALSE(bm.findRoomiestFree(4, 0, 100, start, &room));
    EXPECT_EQ(room, 99u);
    EXPECT_EQ(start, 5u);
}


// ================================================================
// #2210: the flight ID a rocket sends over the radio
// ================================================================
// One number for a flight's log on the rocket and its frames in a base
// station's log, so the two can be put together. It comes from the index's
// save count, which the chip keeps: nothing new is stored for it.

TEST(TRFlightLogRadioId, MapsTheSaveCountOntoOneTo65535) {
    using tr_flightlog::radioFlightIdFor;
    EXPECT_EQ(tr_flightlog::RADIO_FLIGHT_ID_NONE, 0u);
    EXPECT_EQ(radioFlightIdFor(0), 0u);          // no save: no flight
    EXPECT_EQ(radioFlightIdFor(1), 1u);
    EXPECT_EQ(radioFlightIdFor(2), 2u);
    EXPECT_EQ(radioFlightIdFor(65535), 65535u);
    EXPECT_EQ(radioFlightIdFor(65536), 1u);      // round again, never 0
    EXPECT_EQ(radioFlightIdFor(131070), 65535u);
    EXPECT_EQ(radioFlightIdFor(131071), 1u);
    EXPECT_EQ(radioFlightIdFor(0xFFFFFFFFu), 0xFFFFFFFEu % 65535u + 1u);
    for (uint32_t n = 1; n < 200000; n += 7) EXPECT_NE(radioFlightIdFor(n), 0u) << n;
}

TEST(TRFlightLogRadioId, NoneUntilAFlightIsPreparedThenItStays) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    EXPECT_EQ(fl.radioFlightId(), 0u);           // before begin()
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    EXPECT_EQ(fl.radioFlightId(), 0u);           // nothing prepared yet

    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    EXPECT_EQ(fl.radioFlightId(), 1u);           // a fresh chip's first flight
    ASSERT_EQ(fl.finalizeFlight("flight_001.bin", 1234), Status::Ok);
    // After the landing the rocket goes on sending it, until the next flight.
    EXPECT_EQ(fl.radioFlightId(), 1u);

    auto* e = fl.index().findByFilename("flight_001.bin");
    ASSERT_NE(e, nullptr);
    EXPECT_EQ(e->radio_flight_id, 1u);           // listed with the flight's file

    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    EXPECT_EQ(fl.radioFlightId(), 2u);
    ASSERT_EQ(fl.finalizeFlight("flight_002.bin", 99), Status::Ok);
    EXPECT_EQ(fl.index().findByFilename("flight_002.bin")->radio_flight_id, 2u);
    EXPECT_EQ(fl.index().findByFilename("flight_001.bin")->radio_flight_id, 1u);
}

TEST(TRFlightLogRadioId, DeletingFlightsDoesNotBringAnIdBack) {
    // The index's own flight_id restarts once the newest flights are deleted
    // (highest stored + 1). The radio's must not: a base station's log still
    // holds the old one.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    uint32_t id = 0;
    std::vector<uint16_t> sent;
    for (int i = 0; i < 3; ++i) {
        char name[28];
        std::snprintf(name, sizeof(name), "flight_%03d.bin", i + 1);
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
        sent.push_back(fl.radioFlightId());
        ASSERT_EQ(fl.finalizeFlight(name, 100), Status::Ok);
    }
    EXPECT_EQ(sent, (std::vector<uint16_t>{1, 2, 3}));

    ASSERT_EQ(fl.deleteFlight("flight_003.bin"), Status::Ok);
    ASSERT_EQ(fl.deleteFlight("flight_002.bin"), Status::Ok);
    ASSERT_EQ(fl.deleteFlight("flight_001.bin"), Status::Ok);
    EXPECT_EQ(fl.index().size(), 0u);

    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    EXPECT_EQ(id, 1u);                           // the index's number starts over
    EXPECT_EQ(fl.radioFlightId(), 7u);           // the radio's does not: 3 flights + 3 deletes
    for (uint16_t old : sent) EXPECT_NE(fl.radioFlightId(), old);
    ASSERT_EQ(fl.finalizeFlight("flight_001.bin", 100), Status::Ok);
    EXPECT_EQ(fl.index().findByFilename("flight_001.bin")->radio_flight_id, 7u);
}

TEST(TRFlightLogRadioId, CarriesOnAfterARestart) {
    FakeNandBackend nand;
    MemoryBitmapStore store;
    {
        TR_FlightLog fl;
        ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
        uint32_t id = 0;
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
        ASSERT_EQ(fl.finalizeFlight("flight_001.bin", 100), Status::Ok);
        ASSERT_EQ(fl.renameFlight("flight_001.bin", "flight_20261230_101500.bin"), Status::Ok);
        EXPECT_EQ(fl.index().at(0).radio_flight_id, 1u);   // a rename keeps it
    }
    TR_FlightLog fl2;
    ASSERT_EQ(fl2.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    EXPECT_EQ(fl2.radioFlightId(), 0u);          // a board that has prepared nothing yet
    ASSERT_EQ(fl2.index().size(), 1u);
    EXPECT_EQ(fl2.index().at(0).radio_flight_id, 1u);      // read back from the chip
    uint32_t id = 0;
    ASSERT_EQ(fl2.prepareFlight(id), Status::Ok);
    EXPECT_EQ(fl2.radioFlightId(), 3u);          // past the flight and its rename
}

TEST(TRFlightLogRadioId, APrepareThatStoresNothingUsesNoId) {
    // Armed and switched off before any launch, with nothing logged: the
    // empty range is freed at the next start and the index is not saved, so
    // the next flight has the ID that one would have had.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    {
        TR_FlightLog fl;
        ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
        uint32_t id = 0;
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
        EXPECT_EQ(fl.radioFlightId(), 1u);
    }
    TR_FlightLog fl2;
    ASSERT_EQ(fl2.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    EXPECT_EQ(fl2.index().size(), 0u);
    uint32_t id = 0;
    ASSERT_EQ(fl2.prepareFlight(id), Status::Ok);
    EXPECT_EQ(fl2.radioFlightId(), 1u);
}

TEST(TRFlightLogRadioId, AFlightPutBackAfterAPowerLossListsNoneAndTheNextIsNew) {
    // The ID a flight sent was in RAM alone. Its log has it (every SLOW frame
    // the rocket sent is in the log), the index entry made for it does not.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    {
        TR_FlightLog fl;
        ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
        uint32_t id = 0;
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
        EXPECT_EQ(fl.radioFlightId(), 1u);
        uint8_t payload[64] = {0};
        for (int i = 0; i < 10; ++i) ASSERT_EQ(fl.writeFrame(payload, sizeof(payload)), Status::Ok);
        // power lost: no finalizeFlight()
    }
    TR_FlightLog fl2;
    ASSERT_EQ(fl2.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    ASSERT_EQ(fl2.index().size(), 1u);
    EXPECT_NE(std::strstr(fl2.index().at(0).filename, "recovered"), nullptr);
    EXPECT_EQ(fl2.index().at(0).radio_flight_id, 0u);
    // Putting it back saved the index, so the flight after it has a new ID.
    uint32_t id = 0;
    ASSERT_EQ(fl2.prepareFlight(id), Status::Ok);
    EXPECT_EQ(fl2.radioFlightId(), 2u);
}

TEST(TRFlightLogRadioId, AFlightRestoredBeforeTheScanKeepsItsId) {
    // The out computer puts the scan off (defer_recovery) and a flight restored
    // in the air prepares its second log at once. If that comes first, the
    // index has not been saved since the first log's prepare, and both logs of
    // the one flight carry one ID. If the scan comes first it is the test
    // above. Either way a base station's log holds every ID the rocket sent.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    {
        TR_FlightLog fl;
        ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
        uint32_t id = 0;
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
        EXPECT_EQ(fl.radioFlightId(), 1u);
        uint8_t payload[64] = {0};
        for (int i = 0; i < 10; ++i) ASSERT_EQ(fl.writeFrame(payload, sizeof(payload)), Status::Ok);
    }
    TR_FlightLog fl2;
    TR_FlightLog::Config cfg;
    cfg.defer_recovery = true;
    ASSERT_EQ(fl2.begin(nand, cfg, &store), Status::Ok);
    ASSERT_TRUE(fl2.recoveryDeferred());
    uint32_t id = 0;
    ASSERT_EQ(fl2.prepareFlight(id), Status::Ok);
    EXPECT_EQ(fl2.radioFlightId(), 1u);
    ASSERT_EQ(fl2.runDeferredRecovery(), Status::Ok);
    EXPECT_EQ(fl2.radioFlightId(), 1u);          // the scan's save does not change what was sent
    ASSERT_EQ(fl2.finalizeFlight("flight_002.bin", 100), Status::Ok);
    EXPECT_EQ(fl2.index().findByFilename("flight_002.bin")->radio_flight_id, 1u);
    // And the flight after that is past both saves.
    ASSERT_EQ(fl2.prepareFlight(id), Status::Ok);
    EXPECT_EQ(fl2.radioFlightId(), 3u);
}

TEST(TRFlightLogRadioId, FlightsEvictedForRoomAreCountedBeforeTheIdIsTaken) {
    // #315: a prepare may delete the oldest flights first, and each delete
    // saves the index. The ID is the save AFTER those: the one that will
    // store this flight.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    TR_FlightLog::Config cfg;
    cfg.flight_region_end = static_cast<uint16_t>(cfg.flight_region_start + 2 * cfg.prealloc_blocks);
    cfg.auto_evict_oldest = true;
    ASSERT_EQ(fl.begin(nand, cfg, &store), Status::Ok);
    const uint32_t per_block = NAND_PAGES_PER_BLK * (NAND_PAGE_SIZE - sizeof(PageHeader));
    uint32_t id = 0;
    for (int i = 0; i < 2; ++i) {
        char name[28];
        std::snprintf(name, sizeof(name), "flight_%03d.bin", i + 1);
        ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
        // Keep the whole range, so the region is full after two.
        ASSERT_EQ(fl.finalizeFlight(name, cfg.prealloc_blocks * per_block), Status::Ok);
    }
    const uint32_t saves_before = fl.index().sequence();
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    ASSERT_GT(fl.autoEvictedCount(), 0u);
    ASSERT_GT(fl.index().sequence(), saves_before);
    EXPECT_EQ(fl.radioFlightId(), tr_flightlog::radioFlightIdFor(fl.index().sequence() + 1));
    ASSERT_EQ(fl.finalizeFlight("flight_003.bin", 100), Status::Ok);
    EXPECT_EQ(fl.index().findByFilename("flight_003.bin")->radio_flight_id, fl.radioFlightId());
    // No flight still stored has the same one.
    for (size_t i = 0; i < fl.index().size(); ++i) {
        if (std::strcmp(fl.index().at(i).filename, "flight_003.bin") == 0) continue;
        EXPECT_NE(fl.index().at(i).radio_flight_id, fl.radioFlightId()) << fl.index().at(i).filename;
    }
}

TEST(TRFlightLogRadioId, AFlightWrittenFromRecoveredDataHasNone) {
    // The OC's MRAM ring after a dirty start: the bytes belong to an earlier
    // session, and its prepare runs before anything is on the radio.
    FakeNandBackend nand;
    MemoryBitmapStore store;
    TR_FlightLog fl;
    ASSERT_EQ(fl.begin(nand, TR_FlightLog::Config{}, &store), Status::Ok);
    uint32_t id = 0;
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    ASSERT_EQ(fl.radioFlightId(), 1u);
    fl.clearRadioFlightId();
    EXPECT_EQ(fl.radioFlightId(), 0u);
    ASSERT_EQ(fl.finalizeFlight("flight_mramrec_1.bin", 512), Status::Ok);
    EXPECT_EQ(fl.index().findByFilename("flight_mramrec_1.bin")->radio_flight_id, 0u);
    EXPECT_EQ(fl.radioFlightId(), 0u);           // and none on the radio after it

    // The flight that is then logged has a number of its own, not the one
    // that prepare took.
    ASSERT_EQ(fl.prepareFlight(id), Status::Ok);
    EXPECT_EQ(fl.radioFlightId(), 2u);
    ASSERT_EQ(fl.finalizeFlight("flight_002.bin", 99), Status::Ok);
    EXPECT_EQ(fl.index().findByFilename("flight_002.bin")->radio_flight_id, 2u);
}
