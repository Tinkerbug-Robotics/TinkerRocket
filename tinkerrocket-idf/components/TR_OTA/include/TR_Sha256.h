#ifndef TR_SHA256_H
#define TR_SHA256_H

#include <cstddef>
#include <cstdint>

// SHA-256 (FIPS 180-4) in plain C++, for the firmware update's image check.
//
// Why not the chip's hasher: bench 2026-12-31, Beetle V3 out computer on the
// pad with the flight computer streaming. An update failed twice with
// sha_mismatch at a full byte count, and the rejected slot, read over USB, was
// byte-for-byte the image. That firmware hashed through PSA Crypto on the
// ESP32-S3's SHA peripheral, and it already re-hashed the staged image from
// flash before refusing it (2026-12-20): over correct bytes, the hash kept
// while receiving and the re-hash each came out wrong or could not run. The
// cause inside the hardware path was not found. The update check must not
// rest on it, so the receiver hashes here: no peripheral, no DMA, no lock, no
// heap, and nothing that can fail, which also removes the "no hash was
// computed" outcomes.
//
// Cost: 64 rounds of 32-bit arithmetic per 64-byte block. Estimated, not
// measured, at well under a second for a 1 MB image, spread over the
// transfer. The message schedule is kept as a 16-word window, so compress()
// needs about 100 bytes of stack: the out computer hashes on the NimBLE host
// task, whose stack is 4 KB.
//
// One object hashes one message: reset(), update() as often as needed,
// finish(). Not thread-safe; the receiver calls it from one task.
class TR_Sha256
{
public:
    static constexpr size_t kDigestBytes = 32;

    TR_Sha256() { reset(); }

    void reset();
    void update(const uint8_t* data, size_t len);
    // Pads the message and writes the digest. The object then holds a
    // finished state: reset() before hashing again.
    void finish(uint8_t out[kDigestBytes]);

private:
    uint32_t h_[8];
    uint64_t total_bytes_;
    uint8_t  block_[64];
    size_t   fill_;

    void compress(const uint8_t* block);
};

#endif // TR_SHA256_H
