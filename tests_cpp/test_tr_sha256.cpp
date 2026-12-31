// Host tests for TR_Sha256, the SHA-256 the firmware update's image check
// runs in software (TR_Sha256.h says why it is not the chip's hasher).
//
// Two kinds of check: the published FIPS 180-4 vectors, and agreement with a
// second, independent implementation (the mbedtls/sha256.h shim over
// host_shim/sha256_impl.c) across the message lengths and chunk splits where
// padding and block buffering go wrong.

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "TR_Sha256.h"
#include "mbedtls/sha256.h"

namespace {

using Digest = std::array<uint8_t, 32>;

std::string hex(const Digest& d)
{
    static const char kHex[] = "0123456789abcdef";
    std::string out;
    for (uint8_t b : d)
    {
        out += kHex[b >> 4];
        out += kHex[b & 0x0F];
    }
    return out;
}

Digest ours(const uint8_t* data, size_t len)
{
    TR_Sha256 h;
    h.update(data, len);
    Digest out{};
    h.finish(out.data());
    return out;
}

Digest ours(const std::string& s)
{
    return ours(reinterpret_cast<const uint8_t*>(s.data()), s.size());
}

Digest reference(const uint8_t* data, size_t len)
{
    mbedtls_sha256_context ctx;
    mbedtls_sha256_init(&ctx);
    mbedtls_sha256_starts(&ctx, 0);
    mbedtls_sha256_update(&ctx, data, len);
    Digest out{};
    mbedtls_sha256_finish(&ctx, out.data());
    mbedtls_sha256_free(&ctx);
    return out;
}

std::vector<uint8_t> pattern(size_t n, uint8_t seed = 0x42)
{
    std::vector<uint8_t> v(n);
    for (size_t i = 0; i < n; ++i) v[i] = (uint8_t)(seed + i * 31 + (i >> 8));
    return v;
}

// ----------- published vectors (FIPS 180-4 / NIST CAVP examples) -----------

TEST(TrSha256, TheEmptyMessage)
{
    EXPECT_EQ("e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855", hex(ours("")));
}

TEST(TrSha256, Abc)
{
    EXPECT_EQ("ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad", hex(ours("abc")));
}

TEST(TrSha256, TheTwoBlockMessage)
{
    EXPECT_EQ("248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1",
              hex(ours("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq")));
}

TEST(TrSha256, AMillionAs)
{
    const std::string chunk(1000, 'a');
    TR_Sha256 h;
    for (int i = 0; i < 1000; ++i) h.update(reinterpret_cast<const uint8_t*>(chunk.data()), chunk.size());
    Digest out{};
    h.finish(out.data());
    EXPECT_EQ("cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0", hex(out));
}

// ----------- the padding boundaries -----------
// 55 bytes is the longest message whose padding fits its own block; 56 needs
// a second block; 64 is a whole block with nothing buffered.

TEST(TrSha256, ThePaddingBoundaries)
{
    EXPECT_EQ("d5e285683cd4efc02d021a5c62014694958901005d6f71e89e0989fac77e4072", hex(ours(std::string(55, 'x'))));
    EXPECT_EQ("04c26261370ee7541549d16dee320c723e3fd14671e66a099afe0a377c16888e", hex(ours(std::string(56, 'x'))));
    EXPECT_EQ("7ce100971f64e7001e8fe5a51973ecdfe1ced42befe7ee8d5fd6219506b5393c", hex(ours(std::string(64, 'x'))));
}

TEST(TrSha256, EveryLengthUpToThreeBlocksMatchesTheReference)
{
    const auto data = pattern(200);
    for (size_t n = 0; n <= data.size(); ++n)
    {
        EXPECT_EQ(hex(reference(data.data(), n)), hex(ours(data.data(), n))) << "length " << n;
    }
}

// ----------- chunking does not change the digest -----------

TEST(TrSha256, AnySplitInTwoGivesTheSameDigest)
{
    const auto data = pattern(200);
    const auto want = hex(reference(data.data(), data.size()));
    for (size_t cut = 0; cut <= data.size(); ++cut)
    {
        TR_Sha256 h;
        h.update(data.data(), cut);
        h.update(data.data() + cut, data.size() - cut);
        Digest out{};
        h.finish(out.data());
        EXPECT_EQ(want, hex(out)) << "cut at " << cut;
    }
}

// The sizes an update really arrives in: the BLE chunk for each MTU the apps
// use, and the 256-byte pieces of the read-back.
TEST(TrSha256, AnImageInUpdateSizedChunksMatchesTheReference)
{
    const auto img = pattern(1030800);   // the image of bench 2026-12-31
    const auto want = hex(reference(img.data(), img.size()));
    for (size_t chunk : {505u, 502u, 237u, 170u, 20u, 256u, 4096u, 1u << 16})
    {
        TR_Sha256 h;
        for (size_t off = 0; off < img.size(); off += chunk)
        {
            const size_t n = (img.size() - off < chunk) ? img.size() - off : chunk;
            h.update(img.data() + off, n);
        }
        Digest out{};
        h.finish(out.data());
        EXPECT_EQ(want, hex(out)) << "chunk " << chunk;
    }
}

TEST(TrSha256, EmptyAndNullUpdatesChangeNothing)
{
    const auto data = pattern(100);
    TR_Sha256 h;
    h.update(nullptr, 0);
    h.update(data.data(), 0);
    h.update(nullptr, 10);        // refused, not dereferenced
    h.update(data.data(), data.size());
    h.update(nullptr, 0);
    Digest out{};
    h.finish(out.data());
    EXPECT_EQ(hex(reference(data.data(), data.size())), hex(out));
}

TEST(TrSha256, ResetStartsANewMessage)
{
    const auto a = pattern(300, 0x11);
    const auto b = pattern(77, 0x77);
    TR_Sha256 h;
    h.update(a.data(), a.size());
    Digest out{};
    h.finish(out.data());
    EXPECT_EQ(hex(reference(a.data(), a.size())), hex(out));

    h.reset();
    h.update(b.data(), b.size());
    h.finish(out.data());
    EXPECT_EQ(hex(reference(b.data(), b.size())), hex(out));

    // And a reset part way through discards what was hashed so far.
    h.reset();
    h.update(a.data(), 100);
    h.reset();
    h.update(b.data(), b.size());
    h.finish(out.data());
    EXPECT_EQ(hex(reference(b.data(), b.size())), hex(out));
}

// One flipped bit anywhere changes the digest: the property the update check
// rests on.
TEST(TrSha256, AFlippedBitChangesTheDigest)
{
    auto data = pattern(5000);
    const auto base = hex(ours(data.data(), data.size()));
    for (size_t at : {0u, 63u, 64u, 2500u, 4999u})
    {
        data[at] ^= 0x01;
        EXPECT_NE(base, hex(ours(data.data(), data.size()))) << "bit flipped at byte " << at;
        data[at] ^= 0x01;
    }
}

}  // namespace
