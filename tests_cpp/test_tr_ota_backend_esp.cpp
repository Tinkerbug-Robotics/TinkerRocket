// Host tests for TR_OTA_Backend_esp: WHEN the target slot gets erased.
//
// 2026-12-11, V9 out computer, app OTA of a 985,216 B image: OTA_BEGIN arrived,
// esp_ota_begin() erased the whole image range (~3.5 s, the main loop stalled
// throughout), and the phone's BLE link dropped with reason 520 (supervision
// timeout) in the millisecond the erase ended. Both the out computer's and the
// base station's own updates run begin() and every chunk on the NimBLE host
// task. They now erase one 4 KB sector at a time as the image reaches it
// (Erase::SectorAsWritten); the flight computer's relay receiver keeps the
// up-front erase (Erase::WholeImageAtBegin).
//
// The esp_ota_* calls below model ESP-IDF v6.0.1's app_update/esp_ota_ops.c:
// esp_ota_begin() erases ALIGN_UP(image_size, 4096) unless given
// OTA_WITH_SEQUENTIAL_WRITES, and esp_ota_write() in that mode erases the
// sectors a write reaches before writing it (esp_ota_ops.c:181-201 and
// 316-327). The flash model refuses a write onto bytes that were not erased
// first, which is what NOR flash would corrupt. So these tests check OUR side:
// which mode each caller asks for, that nothing is erased before "ready", and
// that the IDF rule, as modelled, never erases more than one sector per chunk.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "TR_OTA_Backend_esp.h"
#include "TR_OTA_Receiver.h"
#include "mbedtls/sha256.h"

// ---------------------------------------------------------------------------
// Flash model + fake esp_ota_* (global, extern "C": an unnamed namespace would
// give them internal linkage under GCC 15 and the backend would not link).
// ---------------------------------------------------------------------------
namespace flashmodel {

constexpr uint32_t kSector = 4096;

enum class Cell : uint8_t { Stale, Erased, Written };

struct Flash
{
    esp_partition_t part{};
    std::vector<Cell> cells;          // one per byte of the partition
    std::vector<uint8_t> data;        // the bytes written, for esp_partition_read

    // What the calls did.
    bool     begin_called    = false;
    size_t   begin_arg       = 0;     // image_size passed to esp_ota_begin
    size_t   erased_in_begin = 0;
    size_t   erased_total    = 0;
    size_t   largest_erase_in_one_call = 0;
    size_t   writes          = 0;
    size_t   bad_writes      = 0;     // bytes written onto flash not erased first
    bool     need_erase      = false;
    size_t   wrote           = 0;
    bool     ended           = false;
    bool     aborted         = false;
    int      boot_sets       = 0;
};

Flash g;

void reset(uint32_t part_size)
{
    g = Flash{};
    g.part.address    = 0x310000;
    g.part.size       = part_size;
    g.part.erase_size = kSector;
    std::strncpy(g.part.label, "ota_1", sizeof(g.part.label) - 1);
    g.cells.assign(part_size, Cell::Stale);   // the previous image is still there
    g.data.assign(part_size, 0xA5);
}

// esp_partition_erase_range(): offset and size sector-aligned, inside the
// partition, else ESP_ERR_INVALID_SIZE / ESP_ERR_INVALID_ARG.
esp_err_t eraseRange(size_t offset, size_t size, size_t& erased_this_call)
{
    if (offset % kSector || size % kSector) return ESP_ERR_INVALID_ARG;
    if (offset + size > g.part.size) return ESP_ERR_INVALID_SIZE;
    std::fill(g.cells.begin() + offset, g.cells.begin() + offset + size, Cell::Erased);
    g.erased_total += size;
    erased_this_call += size;
    return ESP_OK;
}

void noteErase(size_t n)
{
    g.largest_erase_in_one_call = std::max(g.largest_erase_in_one_call, n);
}

}  // namespace flashmodel

extern "C" const char* esp_err_to_name(esp_err_t) { return "fake"; }

extern "C" const esp_partition_t* esp_ota_get_next_update_partition(const esp_partition_t*)
{
    return &flashmodel::g.part;
}

extern "C" const esp_partition_t* esp_ota_get_running_partition(void)
{
    static esp_partition_t running{};
    return &running;
}

extern "C" esp_err_t esp_ota_begin(const esp_partition_t* partition, size_t image_size,
                                   esp_ota_handle_t* out_handle)
{
    using namespace flashmodel;
    if (!partition || !out_handle) return ESP_ERR_INVALID_ARG;
    g.begin_called = true;
    g.begin_arg    = image_size;
    g.need_erase   = (image_size == OTA_WITH_SEQUENTIAL_WRITES);
    g.wrote        = 0;
    *out_handle    = 1;
    if (!g.need_erase)
    {
        const size_t erase_size = (image_size == 0 || image_size == OTA_SIZE_UNKNOWN)
                                      ? partition->size
                                      : (image_size + kSector - 1) / kSector * kSector;
        size_t n = 0;
        const esp_err_t err = eraseRange(0, erase_size, n);
        g.erased_in_begin = n;
        noteErase(n);
        if (err != ESP_OK) return err;
    }
    return ESP_OK;
}

extern "C" esp_err_t esp_ota_write(esp_ota_handle_t, const void* data, size_t size)
{
    using namespace flashmodel;
    if (!data) return ESP_ERR_INVALID_ARG;
    if (size == 0) return ESP_OK;
    ++g.writes;
    if (g.need_erase)
    {
        const size_t first = g.wrote / kSector;
        const size_t last  = (g.wrote + size - 1) / kSector;
        size_t n = 0;
        esp_err_t err = ESP_OK;
        if (g.wrote % kSector == 0)
            err = eraseRange(g.wrote, (last - first + 1) * kSector, n);
        else if (first != last)
            err = eraseRange((first + 1) * kSector, (last - first) * kSector, n);
        noteErase(n);
        if (err != ESP_OK) return err;
    }
    if (g.wrote + size > g.part.size) return ESP_ERR_INVALID_SIZE;
    for (size_t i = 0; i < size; ++i)
    {
        Cell& c = g.cells[g.wrote + i];
        if (c != Cell::Erased) ++g.bad_writes;
        c = Cell::Written;
        g.data[g.wrote + i] = static_cast<const uint8_t*>(data)[i];
    }
    g.wrote += size;
    return ESP_OK;
}

extern "C" esp_err_t esp_partition_read(const esp_partition_t*, size_t src_offset, void* dst, size_t size)
{
    using namespace flashmodel;
    if (src_offset + size > g.data.size()) return ESP_ERR_INVALID_SIZE;
    std::memcpy(dst, g.data.data() + src_offset, size);
    return ESP_OK;
}

extern "C" esp_err_t esp_ota_end(esp_ota_handle_t)
{
    flashmodel::g.ended = true;
    return flashmodel::g.bad_writes == 0 ? ESP_OK : ESP_FAIL;   // image would not verify
}

extern "C" esp_err_t esp_ota_abort(esp_ota_handle_t)
{
    flashmodel::g.aborted = true;
    return ESP_OK;
}

extern "C" esp_err_t esp_ota_set_boot_partition(const esp_partition_t*)
{
    ++flashmodel::g.boot_sets;
    return ESP_OK;
}

// ---------------------------------------------------------------------------

namespace {

using flashmodel::g;
using Erase = TR_OTA_Backend_esp::Erase;

constexpr uint32_t kOcSlot      = 0x300000;   // partitions.csv ota_1 (V9/V10)
constexpr uint32_t kSmallSlot   = 0x100000;   // base station partitions_4mb.csv
constexpr size_t   kImage1211   = 985216;     // the image that dropped the link

std::vector<uint8_t> makeImage(size_t n)
{
    std::vector<uint8_t> v(n);
    for (size_t i = 0; i < n; ++i) v[i] = (uint8_t)(0x5A + i * 31);
    v[0] = 0xE9;   // ESP image magic
    return v;
}

std::array<uint8_t, 32> sha256Of(const std::vector<uint8_t>& d)
{
    mbedtls_sha256_context ctx;
    mbedtls_sha256_init(&ctx);
    mbedtls_sha256_starts(&ctx, 0);
    mbedtls_sha256_update(&ctx, d.data(), d.size());
    std::array<uint8_t, 32> out{};
    mbedtls_sha256_finish(&ctx, out.data());
    mbedtls_sha256_free(&ctx);
    return out;
}

size_t alignUp(size_t n) { return (n + 4095) / 4096 * 4096; }

std::string readRepoFile(const char* rel)
{
    std::ifstream in(std::string(TR_REPO_ROOT) + "/" + rel, std::ios::binary);
    std::stringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

// ----------- the two modes at begin() -----------

TEST(OtaBackendErase, SectorAsWrittenBeginErasesNothing)
{
    flashmodel::reset(kOcSlot);
    TR_OTA_Backend_esp be(Erase::SectorAsWritten);
    ASSERT_EQ(be.begin(kImage1211), 0);
    EXPECT_EQ(g.begin_arg, (size_t)OTA_WITH_SEQUENTIAL_WRITES);
    EXPECT_EQ(g.erased_in_begin, 0u);
    EXPECT_EQ(g.erased_total, 0u);
}

TEST(OtaBackendErase, TheFlightComputerDefaultStillErasesTheWholeImageAtBegin)
{
    // The FC relay receiver relies on this: it erases, answers ready, and only
    // then flips its I2S link to receive into a forward-only ring.
    flashmodel::reset(kOcSlot);
    TR_OTA_Backend_esp be;
    EXPECT_EQ(be.eraseMode(), Erase::WholeImageAtBegin);
    ASSERT_EQ(be.begin(kImage1211), 0);
    EXPECT_EQ(g.begin_arg, kImage1211);
    EXPECT_EQ(g.erased_in_begin, alignUp(kImage1211));   // 241 sectors before ready
}

// ----------- streaming an image through SectorAsWritten -----------

struct StreamCase { size_t image; size_t chunk; };

void PrintTo(const StreamCase& c, std::ostream* os)
{
    *os << c.image << " B in " << c.chunk << " B chunks";
}

class OtaBackendStream : public ::testing::TestWithParam<StreamCase> {};

TEST_P(OtaBackendStream, NoChunkErasesMoreThanOneSectorAndEveryByteLandsOnErasedFlash)
{
    const StreamCase c = GetParam();
    flashmodel::reset(kOcSlot);
    TR_OTA_Backend_esp be(Erase::SectorAsWritten);
    const auto img = makeImage(c.image);
    ASSERT_EQ(be.begin(img.size()), 0);
    for (size_t off = 0; off < img.size(); off += c.chunk)
    {
        const size_t n = std::min(c.chunk, img.size() - off);
        ASSERT_EQ(be.write(img.data() + off, n), 0) << "at offset " << off;
    }
    EXPECT_EQ(be.end(), 0);
    EXPECT_EQ(g.bad_writes, 0u);
    EXPECT_LE(g.largest_erase_in_one_call, (size_t)flashmodel::kSector);
    EXPECT_EQ(g.erased_total, alignUp(c.image));   // the same range, just spread out
    EXPECT_EQ(g.erased_in_begin, 0u);
}

INSTANTIATE_TEST_SUITE_P(
    BleChunkSizes, OtaBackendStream,
    ::testing::Values(
        StreamCase{kImage1211, 502},     // 512-byte MTU: 509-byte writes less the 7-byte frame header
        StreamCase{kImage1211, 237},     // 247-byte MTU
        StreamCase{kImage1211, 170},     // the iOS fallback before the MTU is known
        StreamCase{kImage1211, 20},      // the floor both apps clamp to
        StreamCase{kImage1211, 4096},    // one sector per chunk, aligned
        StreamCase{1002000, 502},        // the largest out-computer image of 12-11
        StreamCase{717000, 502},         // a base-station image
        StreamCase{12000, 3000},         // chunks that straddle sector boundaries
        StreamCase{4097, 4096}));        // a one-byte tail in a sector of its own

// ----------- sizes -----------

TEST(OtaBackendErase, AnImageLargerThanTheSlotIsRefusedAtBeginWithNothingErased)
{
    for (Erase mode : {Erase::SectorAsWritten, Erase::WholeImageAtBegin})
    {
        flashmodel::reset(kSmallSlot);
        TR_OTA_Backend_esp be(mode);
        EXPECT_NE(be.begin(kSmallSlot + 1), 0);
        EXPECT_FALSE(g.begin_called);
        EXPECT_EQ(g.erased_total, 0u);
    }
}

TEST(OtaBackendErase, AnImageThatFillsTheSlotExactlyIsAccepted)
{
    flashmodel::reset(kSmallSlot);
    TR_OTA_Backend_esp be(Erase::SectorAsWritten);
    const auto img = makeImage(kSmallSlot);
    ASSERT_EQ(be.begin(img.size()), 0);
    for (size_t off = 0; off < img.size(); off += 505)
        ASSERT_EQ(be.write(img.data() + off, std::min<size_t>(505, img.size() - off)), 0);
    EXPECT_EQ(be.end(), 0);
    EXPECT_EQ(g.erased_total, (size_t)kSmallSlot);
}

TEST(OtaBackendErase, AbortPartWayLeavesTheBootPartitionAlone)
{
    flashmodel::reset(kOcSlot);
    TR_OTA_Backend_esp be(Erase::SectorAsWritten);
    const auto img = makeImage(kImage1211);
    ASSERT_EQ(be.begin(img.size()), 0);
    ASSERT_EQ(be.write(img.data(), 100000), 0);
    be.abort();
    EXPECT_TRUE(g.aborted);
    EXPECT_EQ(g.boot_sets, 0);
    EXPECT_EQ(be.end(), -1);   // no session any more
}

// ----------- through the receiver: "ready" goes out before any erase -----------

struct Seen { size_t erased_at_ready = (size_t)-1; int ready = 0; int boot_ready = 0; };

void onStatus(void* user, TR_OTA_Receiver::State st, TR_OTA_Receiver::Error, size_t)
{
    auto* s = static_cast<Seen*>(user);
    if (st == TR_OTA_Receiver::State::Writing && s->ready++ == 0) s->erased_at_ready = g.erased_total;
    if (st == TR_OTA_Receiver::State::ReadyToBoot) ++s->boot_ready;
}

TEST(OtaBackendErase, ReceiverSaysReadyBeforeAnythingIsErasedAndTheImageCommits)
{
    flashmodel::reset(kOcSlot);
    TR_OTA_Backend_esp be(Erase::SectorAsWritten);
    TR_OTA_Receiver rx(be);
    Seen seen;
    rx.setStatusCallback(onStatus, &seen);

    const auto img = makeImage(kImage1211);
    const auto sha = sha256Of(img);
    ASSERT_EQ(rx.begin((uint32_t)img.size(), sha.data()), TR_OTA_Receiver::Error::Ok);
    EXPECT_EQ(seen.erased_at_ready, 0u);   // the 12-11 begin erased 987,136 B here

    for (size_t off = 0; off < img.size(); off += 505)
    {
        const size_t n = std::min<size_t>(505, img.size() - off);
        ASSERT_EQ(rx.writeChunk((uint32_t)off, img.data() + off, n), TR_OTA_Receiver::Error::Ok);
    }
    ASSERT_EQ(rx.finish(), TR_OTA_Receiver::Error::Ok);
    EXPECT_EQ(rx.state(), TR_OTA_Receiver::State::ReadyToBoot);
    EXPECT_EQ(seen.boot_ready, 1);
    EXPECT_EQ(g.boot_sets, 1);
    EXPECT_EQ(g.bad_writes, 0u);
}

// Bench 2026-12-20 and 2026-12-31: the out computer refused an image whose
// slot read back byte-for-byte correct. With the real backend over the flash
// model, the receiver re-hashes the staged slot through esp_partition_read and
// commits the image; a slot holding different bytes is still refused. The
// receiver is handed an image with one byte flipped, so the hash it keeps
// while receiving disagrees with the app's.
TEST(OtaBackendRehash, AWrongRunningHashIsRescuedByTheSlotReadBack)
{
    flashmodel::reset(kOcSlot);
    TR_OTA_Backend_esp be(Erase::SectorAsWritten);
    TR_OTA_Receiver rx(be);
    const auto img = makeImage(kImage1211);
    const auto sha = sha256Of(img);
    auto handed = img;
    handed[70000] ^= 0xFF;
    ASSERT_EQ(rx.begin((uint32_t)img.size(), sha.data()), TR_OTA_Receiver::Error::Ok);
    for (size_t off = 0; off < handed.size(); off += 505)
    {
        const size_t n = std::min<size_t>(505, handed.size() - off);
        ASSERT_EQ(rx.writeChunk((uint32_t)off, handed.data() + off, n), TR_OTA_Receiver::Error::Ok);
    }
    g.data[70000] ^= 0xFF;   // the slot holds the right image all the same
    ASSERT_EQ(rx.finish(), TR_OTA_Receiver::Error::Ok);
    EXPECT_TRUE(rx.streamHashDisagreed());
    EXPECT_EQ(rx.verifyReport().flash, TR_OTA_Receiver::Check::Matches);
    EXPECT_EQ(g.boot_sets, 1);
}

TEST(OtaBackendRehash, ASlotHoldingOtherBytesIsStillRefused)
{
    flashmodel::reset(kOcSlot);
    TR_OTA_Backend_esp be(Erase::SectorAsWritten);
    TR_OTA_Receiver rx(be);
    const auto img = makeImage(4096 * 3);
    const auto sha = sha256Of(img);
    auto handed = img;
    handed[7] ^= 0xFF;
    ASSERT_EQ(rx.begin((uint32_t)img.size(), sha.data()), TR_OTA_Receiver::Error::Ok);
    ASSERT_EQ(rx.writeChunk(0, handed.data(), handed.size()), TR_OTA_Receiver::Error::Ok);
    g.data[7] ^= 0xFF;      // that byte is right in the slot
    g.data[5000] ^= 0xFF;   // a bad flash write
    EXPECT_EQ(rx.finish(), TR_OTA_Receiver::Error::ShaMismatch);
    EXPECT_FALSE(rx.streamHashDisagreed());
    EXPECT_EQ(rx.verifyReport().flash, TR_OTA_Receiver::Check::Differs);
    EXPECT_EQ(g.boot_sets, 0);
}

// ----------- which caller asks for which mode -----------

TEST(OtaBackendErase, TheBleSelfUpdateErasesSectorBySectorAndTheFcRelayDoesNot)
{
    // The out computer and base station flash themselves through
    // TR_BLE_To_APP, on the NimBLE host task; the FC relay receiver lives in
    // flight_computer/main.cpp. Pin both choices to the source.
    const std::string ble = readRepoFile("tinkerrocket-idf/components/TR_BLE_To_APP/TR_BLE_To_APP.cpp");
    ASSERT_FALSE(ble.empty());
    EXPECT_NE(ble.find("ota_backend_(TR_OTA_Backend_esp::Erase::SectorAsWritten)"), std::string::npos);

    const std::string fc = readRepoFile("tinkerrocket-idf/projects/flight_computer/main/main.cpp");
    ASSERT_FALSE(fc.empty());
    EXPECT_NE(fc.find("fc_ota_backend(TR_OTA_Backend_esp::Erase::WholeImageAtBegin)"), std::string::npos);
}

}  // namespace
