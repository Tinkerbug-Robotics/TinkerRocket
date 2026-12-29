#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

// ============================================================================
// The owner code: which phone may command this board (#2157).
//
// A board that has an owner answers only a phone that has the owner's code. The
// aim is to stop accidents at a shared field, a tap on somebody else's board,
// not somebody who sets out to take a board over. The design and the rulings
// behind it: docs/plans/2157-owner-code.md.
//
//   code   eight characters, known to the owner's phones only
//   key    16 bytes the phone makes from the code (slowly, so that what a board
//          broadcasts does not give the code away). The board stores the key.
//   label  2 bytes from the key, in the Bluetooth broadcast: lets a phone mark
//          its own boards before it connects. Never a filter.
//   proof  16 bytes from the key and this connection's random number
//
// On connecting, the board sends a hello with a random number. Until the proof
// is right the link is closed: nothing but the hello goes out, no command is
// taken, and the board drops the link after kProofDeadlineMs.
//
// Two rules the code below has to keep:
//   * A board without an owner behaves as it always did.
//   * A fault opens the board and never shuts it: a damaged record is no owner,
//     and a hash that cannot be computed lets the phone in.
//
// Pure: bytes in, verdicts and frames out, the hash handed in by the caller.
// All of it runs on the NimBLE host task (TR_BLE_To_APP). Tested in
// tests_cpp/test_owner_gate.cpp against the vectors the apps use too
// (tests_cpp/fixtures/ble_wire_format/owner_code_v1.json).
// ============================================================================

namespace tr_owner
{

// Bluetooth commands, taken inside TR_BLE_To_APP on both boards (like the
// update commands 70 to 72), so no main.cpp may use these numbers.
inline constexpr uint8_t kCmdProof       = 89;  // [proof 16]; no payload = send the hello again
inline constexpr uint8_t kCmdSetOwner    = 90;  // [key 16]
inline constexpr uint8_t kCmdRemoveOwner = 91;  // no payload

inline constexpr size_t kKeyBytes   = 16;
inline constexpr size_t kNonceBytes = 16;
inline constexpr size_t kProofBytes = 16;
inline constexpr size_t kLabelBytes = 2;
inline constexpr size_t kHashBytes  = 32;

// From the connection to the right proof. Service discovery and three
// subscriptions come first, which takes a slow phone several seconds.
inline constexpr uint32_t kProofDeadlineMs = 10000;

inline constexpr bool isOwnerCommand(uint8_t cmd)
{
    return cmd == kCmdProof || cmd == kCmdSetOwner || cmd == kCmdRemoveOwner;
}

// ---- Hashing ---------------------------------------------------------------

struct Bytes
{
    const uint8_t* data;
    size_t         len;
};

// SHA-256 over the parts in order. False = it could not be computed.
using HashFn = bool (*)(const Bytes* parts, size_t n, uint8_t out[kHashBytes]);

// HMAC-SHA256(key, label || data). The label keeps the values apart: none of
// them can be used as another.
inline bool hmac(HashFn hash, const uint8_t key[kKeyBytes], const char* label,
                 const uint8_t* data, size_t len, uint8_t out[kHashBytes])
{
    if (hash == nullptr) return false;
    constexpr size_t kBlock = 64;
    uint8_t pad[kBlock];
    uint8_t inner[kHashBytes];

    for (size_t i = 0; i < kBlock; ++i)
        pad[i] = (uint8_t)((i < kKeyBytes ? key[i] : 0) ^ 0x36);
    const Bytes first[3] = {{pad, kBlock},
                            {reinterpret_cast<const uint8_t*>(label), strlen(label)},
                            {data, len}};
    if (!hash(first, 3, inner)) return false;

    for (size_t i = 0; i < kBlock; ++i) pad[i] ^= (uint8_t)(0x36 ^ 0x5C);
    const Bytes second[2] = {{pad, kBlock}, {inner, kHashBytes}};
    return hash(second, 2, out);
}

inline bool proofFor(HashFn hash, const uint8_t key[kKeyBytes], const uint8_t nonce[kNonceBytes],
                     uint8_t out[kProofBytes])
{
    uint8_t full[kHashBytes];
    if (!hmac(hash, key, "proof", nonce, kNonceBytes, full)) return false;
    memcpy(out, full, kProofBytes);
    return true;
}

inline bool scanLabel(HashFn hash, const uint8_t key[kKeyBytes], uint8_t out[kLabelBytes])
{
    uint8_t full[kHashBytes];
    if (!hmac(hash, key, "scan", nullptr, 0, full)) return false;
    memcpy(out, full, kLabelBytes);
    return true;
}

// ---- What the board stores -------------------------------------------------

// ['O']['C'][version][0][key 16][crc32 LE over all before it]
inline constexpr size_t  kRecordBytes   = 24;
inline constexpr uint8_t kRecordVersion = 1;

enum class RecordState : uint8_t
{
    None,      // nothing stored: no owner
    Ok,
    Damaged,   // stored but not readable: no owner, and the hello says so
};

inline uint32_t crc32(const uint8_t* p, size_t n)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; ++i)
    {
        crc ^= p[i];
        for (int b = 0; b < 8; ++b) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

inline void encodeRecord(const uint8_t key[kKeyBytes], uint8_t out[kRecordBytes])
{
    out[0] = 'O';
    out[1] = 'C';
    out[2] = kRecordVersion;
    out[3] = 0;
    memcpy(out + 4, key, kKeyBytes);
    const uint32_t crc = crc32(out, 4 + kKeyBytes);
    for (size_t i = 0; i < 4; ++i) out[4 + kKeyBytes + i] = (uint8_t)(crc >> (8 * i));
}

// len 0 = nothing is stored. key is written only for Ok.
inline RecordState decodeRecord(const uint8_t* rec, size_t len, uint8_t key[kKeyBytes])
{
    if (rec == nullptr || len == 0) return RecordState::None;
    if (len != kRecordBytes || rec[0] != 'O' || rec[1] != 'C' || rec[2] != kRecordVersion)
        return RecordState::Damaged;
    uint32_t crc = 0;
    for (size_t i = 0; i < 4; ++i) crc |= (uint32_t)rec[4 + kKeyBytes + i] << (8 * i);
    if (crc != crc32(rec, 4 + kKeyBytes)) return RecordState::Damaged;
    memcpy(key, rec + 4, kKeyBytes);
    return RecordState::Ok;
}

// ---- The gate --------------------------------------------------------------

// Frame on file ops: [0xD7][version][flags][take-back seconds][nonce 16]. 20
// bytes, so it fits a link whose size has not been agreed yet. An app that does
// not know the marker drops it.
inline constexpr uint8_t kHelloMarker  = 0xD7;
inline constexpr uint8_t kHelloVersion = 1;
inline constexpr size_t  kHelloBytes   = 4 + kNonceBytes;

inline constexpr uint8_t kHelloHasOwner = 0x01;
inline constexpr uint8_t kHelloOpen     = 0x02;  // this phone may command the board
inline constexpr uint8_t kHelloDamaged  = 0x04;  // an owner was stored and could not be read

// Manufacturer field of the broadcast: [company 2][version << 4 | flags][label 2].
// The flags byte's bit 0: the board has an owner. The label is 0 without one.
//
// 0xFFFF is the Bluetooth SIG's number for tests. A released product needs a
// number of its own: see "To check first" in the plan.
inline constexpr uint16_t kCompanyId     = 0xFFFF;
inline constexpr size_t   kAdvFieldBytes = 5;

class Gate
{
public:
    enum class Write : uint8_t
    {
        Pass,    // an ordinary command on an open link
        Owner,   // one of the three above
        Refuse,  // the link is closed
    };

    enum class Proof : uint8_t
    {
        SendHello,  // no proof in it, or none is needed: answer with the hello
        Right,      // the link has just opened
        Wrong,      // drop the link
    };

    // At start-up, with what the store held.
    void load(HashFn hash, const uint8_t* rec, size_t len)
    {
        hash_    = hash;
        open_    = false;
        link_    = false;
        const RecordState st = decodeRecord(rec, len, key_);
        damaged_ = st == RecordState::Damaged;
        owned_   = st == RecordState::Ok;
        refreshLabel();
    }

    void connect(const uint8_t nonce[kNonceBytes])
    {
        memcpy(nonce_, nonce, kNonceBytes);
        link_ = true;
        open_ = !owned_;
    }

    void disconnect()
    {
        link_ = false;
        open_ = false;
    }

    bool hasOwner() const { return owned_; }
    // The phone on this link may see and command the board.
    bool open() const { return link_ && open_; }
    bool waitsForProof() const { return link_ && !open_; }

    Write admit(uint8_t cmd) const
    {
        if (isOwnerCommand(cmd)) return Write::Owner;
        return open() ? Write::Pass : Write::Refuse;
    }

    Proof onProof(const uint8_t* payload, size_t len)
    {
        if (!waitsForProof() || len == 0) return Proof::SendHello;
        if (len != kProofBytes || payload == nullptr) return Proof::Wrong;
        uint8_t want[kProofBytes];
        // No hash, no way to tell: let the phone in (see the top).
        if (proofFor(hash_, key_, nonce_, want))
        {
            uint8_t diff = 0;
            for (size_t i = 0; i < kProofBytes; ++i) diff |= (uint8_t)(want[i] ^ payload[i]);
            if (diff != 0) return Proof::Wrong;
        }
        open_ = true;
        return Proof::Right;
    }

    // May this link name a new owner, with this payload? The caller stores the
    // record first and calls setOwner only when that worked.
    bool maySetOwner(const uint8_t* payload, size_t len) const
    {
        if (!open() || payload == nullptr || len != kKeyBytes) return false;
        uint8_t any = 0;
        for (size_t i = 0; i < kKeyBytes; ++i) any |= payload[i];
        return any != 0;
    }

    // Leaves the link as it is: the one that asked was open and stays open, and
    // one that came while the record was being written gets nothing from it.
    void setOwner(const uint8_t key[kKeyBytes])
    {
        memcpy(key_, key, kKeyBytes);
        owned_   = true;
        damaged_ = false;
        refreshLabel();
    }

    bool mayRemoveOwner() const { return open(); }

    void removeOwner()
    {
        memset(key_, 0, kKeyBytes);
        owned_   = false;
        damaged_ = false;
        open_    = link_;
        refreshLabel();
    }

    void hello(uint8_t out[kHelloBytes]) const
    {
        out[0] = kHelloMarker;
        out[1] = kHelloVersion;
        out[2] = (uint8_t)((owned_ ? kHelloHasOwner : 0) | (open() ? kHelloOpen : 0) |
                           (damaged_ ? kHelloDamaged : 0));
        out[3] = 0;   // seconds left to take the board back: not built yet
        memcpy(out + 4, nonce_, kNonceBytes);
    }

    void advField(uint8_t out[kAdvFieldBytes]) const
    {
        out[0] = (uint8_t)(kCompanyId & 0xFF);
        out[1] = (uint8_t)(kCompanyId >> 8);
        out[2] = (uint8_t)((kHelloVersion << 4) | (owned_ ? 0x01 : 0x00));
        memcpy(out + 3, label_, kLabelBytes);
    }

private:
    void refreshLabel()
    {
        memset(label_, 0, kLabelBytes);
        if (owned_ && !scanLabel(hash_, key_, label_)) memset(label_, 0, kLabelBytes);
    }

    HashFn  hash_ = nullptr;
    uint8_t key_[kKeyBytes]     = {};
    uint8_t nonce_[kNonceBytes] = {};
    uint8_t label_[kLabelBytes] = {};
    bool    owned_   = false;
    bool    damaged_ = false;
    bool    link_    = false;
    bool    open_    = false;
};

}  // namespace tr_owner
