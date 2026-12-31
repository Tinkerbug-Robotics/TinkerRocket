#include "TR_Sha256.h"

#include <cstring>

namespace {

// FIPS 180-4 section 4.2.2: the first 32 bits of the fractional parts of the
// cube roots of the first 64 primes.
constexpr uint32_t kK[64] = {
    0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
    0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
    0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
    0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
    0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
    0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
    0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
    0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u,
};

inline uint32_t rotr(uint32_t x, unsigned n)
{
    return (x >> n) | (x << (32u - n));
}

}  // namespace

void TR_Sha256::reset()
{
    // FIPS 180-4 section 5.3.3.
    h_[0] = 0x6a09e667u; h_[1] = 0xbb67ae85u; h_[2] = 0x3c6ef372u; h_[3] = 0xa54ff53au;
    h_[4] = 0x510e527fu; h_[5] = 0x9b05688cu; h_[6] = 0x1f83d9abu; h_[7] = 0x5be0cd19u;
    total_bytes_ = 0;
    fill_ = 0;
}

void TR_Sha256::compress(const uint8_t* p)
{
    // The schedule W[0..63] as a 16-word window: W[i] depends on nothing older
    // than W[i-16], so each new word overwrites the one it no longer needs.
    uint32_t w[16];
    for (unsigned i = 0; i < 16; ++i)
    {
        w[i] = ((uint32_t)p[4 * i] << 24) | ((uint32_t)p[4 * i + 1] << 16) |
               ((uint32_t)p[4 * i + 2] << 8) | (uint32_t)p[4 * i + 3];
    }

    uint32_t a = h_[0], b = h_[1], c = h_[2], d = h_[3];
    uint32_t e = h_[4], f = h_[5], g = h_[6], h = h_[7];

    for (unsigned i = 0; i < 64; ++i)
    {
        if (i >= 16)
        {
            const uint32_t w15 = w[(i + 1) & 15];    // W[i-15]
            const uint32_t w2  = w[(i + 14) & 15];   // W[i-2]
            const uint32_t s0 = rotr(w15, 7) ^ rotr(w15, 18) ^ (w15 >> 3);
            const uint32_t s1 = rotr(w2, 17) ^ rotr(w2, 19) ^ (w2 >> 10);
            w[i & 15] += s0 + w[(i + 9) & 15] + s1;  // W[i-16] + s0 + W[i-7] + s1
        }
        const uint32_t big_s1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
        const uint32_t ch = (e & f) ^ (~e & g);
        const uint32_t t1 = h + big_s1 + ch + kK[i] + w[i & 15];
        const uint32_t big_s0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
        const uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
        const uint32_t t2 = big_s0 + maj;
        h = g; g = f; f = e; e = d + t1;
        d = c; c = b; b = a; a = t1 + t2;
    }

    h_[0] += a; h_[1] += b; h_[2] += c; h_[3] += d;
    h_[4] += e; h_[5] += f; h_[6] += g; h_[7] += h;
}

void TR_Sha256::update(const uint8_t* data, size_t len)
{
    if (!data || len == 0) return;
    total_bytes_ += len;

    // Top up a block left part-filled by an earlier call.
    if (fill_ > 0)
    {
        const size_t want = sizeof(block_) - fill_;
        const size_t take = (len < want) ? len : want;
        std::memcpy(block_ + fill_, data, take);
        fill_ += take;
        data += take;
        len -= take;
        if (fill_ < sizeof(block_)) return;
        compress(block_);
        fill_ = 0;
    }

    // Whole blocks straight from the caller's buffer.
    while (len >= sizeof(block_))
    {
        compress(data);
        data += sizeof(block_);
        len -= sizeof(block_);
    }

    if (len > 0)
    {
        std::memcpy(block_, data, len);
        fill_ = len;
    }
}

void TR_Sha256::finish(uint8_t out[kDigestBytes])
{
    // FIPS 180-4 section 5.1.1: a 1 bit, zeros to 56 mod 64, then the message
    // length in bits as a 64-bit big-endian number.
    const uint64_t bits = total_bytes_ * 8u;
    block_[fill_++] = 0x80;
    if (fill_ > 56)
    {
        std::memset(block_ + fill_, 0, sizeof(block_) - fill_);
        compress(block_);
        fill_ = 0;
    }
    std::memset(block_ + fill_, 0, 56 - fill_);
    for (unsigned i = 0; i < 8; ++i)
    {
        block_[56 + i] = (uint8_t)(bits >> (56 - 8 * i));
    }
    compress(block_);
    fill_ = 0;

    for (unsigned i = 0; i < 8; ++i)
    {
        out[4 * i]     = (uint8_t)(h_[i] >> 24);
        out[4 * i + 1] = (uint8_t)(h_[i] >> 16);
        out[4 * i + 2] = (uint8_t)(h_[i] >> 8);
        out[4 * i + 3] = (uint8_t)h_[i];
    }
}
