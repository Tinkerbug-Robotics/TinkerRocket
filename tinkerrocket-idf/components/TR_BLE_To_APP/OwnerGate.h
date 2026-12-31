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
//   mark   4 bytes from the key, behind every command a base station sends by
//          radio (LoraUplinkMark.h). A rocket with a mark takes only commands
//          that carry it. It goes with the network the rocket is on, so it can
//          be another owner's (command 92).
//
// On connecting, the board sends a hello with a random number. Until the proof
// is right the link is closed: nothing but the hello goes out, no command is
// taken, and the board drops the link after kProofDeadlineMs.
//
// A lost code: for two minutes after its battery was reconnected, and only with
// the flight computer off, the board lets any phone name a new owner
// (OwnerTakeBack.h). Nothing else opens for that phone before it has.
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
inline constexpr uint8_t kCmdProof        = 89;  // [proof 16]; no payload = send the hello again
inline constexpr uint8_t kCmdSetOwner     = 90;  // [key 16]
inline constexpr uint8_t kCmdRemoveOwner  = 91;  // no payload
inline constexpr uint8_t kCmdSetRadioMark = 92;  // [mark 4], on a rocket; four zeros = no mark

inline constexpr size_t kKeyBytes   = 16;
inline constexpr size_t kNonceBytes = 16;
inline constexpr size_t kProofBytes = 16;
inline constexpr size_t kLabelBytes = 2;
inline constexpr size_t kMarkBytes  = 4;
inline constexpr size_t kHashBytes  = 32;

// From the connection to the right proof. Service discovery and three
// subscriptions come first, which takes a slow phone several seconds.
inline constexpr uint32_t kProofDeadlineMs = 10000;

inline constexpr bool isOwnerCommand(uint8_t cmd)
{
    return cmd >= kCmdProof && cmd <= kCmdSetRadioMark;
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

inline uint32_t readLe32(const uint8_t* p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

inline void writeLe32(uint8_t* p, uint32_t v)
{
    for (size_t i = 0; i < 4; ++i) p[i] = (uint8_t)(v >> (8 * i));
}

// The radio mark of a key's own network, as a number: its four bytes, lowest
// first. 0 means no mark: a rocket then takes every command on its network, as
// one without an owner does.
inline uint32_t radioMark(HashFn hash, const uint8_t key[kKeyBytes])
{
    uint8_t full[kHashBytes];
    return hmac(hash, key, "radio", nullptr, 0, full) ? readLe32(full) : 0u;
}

// ---- What the board stores -------------------------------------------------

struct Owner
{
    uint8_t  key[kKeyBytes] = {};
    uint32_t mark           = 0;   // of the network the board is on; 0 = none
};

// ['O']['C'][version][0][key 16][mark 4 LE][crc32 LE over all before it]
inline constexpr size_t  kRecordBytes   = 28;
inline constexpr uint8_t kRecordVersion = 2;   // 1 had no mark and was never released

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

inline void encodeRecord(const Owner& owner, uint8_t out[kRecordBytes])
{
    out[0] = 'O';
    out[1] = 'C';
    out[2] = kRecordVersion;
    out[3] = 0;
    memcpy(out + 4, owner.key, kKeyBytes);
    writeLe32(out + 4 + kKeyBytes, owner.mark);
    writeLe32(out + kRecordBytes - 4, crc32(out, kRecordBytes - 4));
}

// len 0 = nothing is stored. owner is written only for Ok.
inline RecordState decodeRecord(const uint8_t* rec, size_t len, Owner& owner)
{
    if (rec == nullptr || len == 0) return RecordState::None;
    if (len != kRecordBytes || rec[0] != 'O' || rec[1] != 'C' || rec[2] != kRecordVersion)
        return RecordState::Damaged;
    if (readLe32(rec + kRecordBytes - 4) != crc32(rec, kRecordBytes - 4)) return RecordState::Damaged;
    memcpy(owner.key, rec + 4, kKeyBytes);
    owner.mark = readLe32(rec + 4 + kKeyBytes);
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
inline constexpr uint8_t kHelloOtherMark = 0x08; // the radio mark is not this owner's own (command 92)

// Manufacturer field of the broadcast: [company 2][version << 4 | flags][label 2].
// The label is 0 without an owner.
//
// 0xFFFF is the Bluetooth SIG's number for tests. A released product needs a
// number of its own: see "To check first" in the plan.
inline constexpr uint16_t kCompanyId     = 0xFFFF;
inline constexpr size_t   kAdvFieldBytes = 5;
inline constexpr uint8_t  kAdvHasOwner   = 0x01;
inline constexpr uint8_t  kAdvTakeBack   = 0x02;  // can be taken back now

class Gate
{
public:
    enum class Write : uint8_t
    {
        Pass,    // an ordinary command on an open link
        Owner,   // one of the four above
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
        owner_   = Owner{};
        const RecordState st = decodeRecord(rec, len, owner_);
        damaged_ = st == RecordState::Damaged;
        owned_   = st == RecordState::Ok;
        refresh();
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
    // What a base station puts behind its commands, and what a rocket wants
    // there. 0 = nothing.
    uint32_t mark() const { return owned_ ? owner_.mark : 0u; }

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
        if (proofFor(hash_, owner_.key, nonce_, want))
        {
            uint8_t diff = 0;
            for (size_t i = 0; i < kProofBytes; ++i) diff |= (uint8_t)(want[i] ^ payload[i]);
            if (diff != 0) return Proof::Wrong;
        }
        open_ = true;
        return Proof::Right;
    }

    // May this link name a new owner, with this payload? take_back: the board
    // can be taken back now, which lets a phone without the code do it too.
    // The caller stores `out` first and calls setOwner only when that worked.
    // The mark is reset to the new owner's own.
    bool newOwner(const uint8_t* payload, size_t len, bool take_back, Owner& out) const
    {
        if (!link_ || !(open_ || take_back) || payload == nullptr || len != kKeyBytes) return false;
        uint8_t any = 0;
        for (size_t i = 0; i < kKeyBytes; ++i) any |= payload[i];
        if (any == 0) return false;
        memcpy(out.key, payload, kKeyBytes);
        out.mark = radioMark(hash_, out.key);
        return true;
    }

    // The same for the mark of another network. Not on a board without an
    // owner: that one takes every command, as it always did, and a mark left
    // behind on it would shut out a base station with nothing on screen to
    // explain it.
    bool newMark(const uint8_t* payload, size_t len, Owner& out) const
    {
        if (!open() || !owned_ || payload == nullptr || len != kMarkBytes) return false;
        out      = owner_;
        out.mark = readLe32(payload);
        return true;
    }

    // same_link: the phone that asked is still the one connected. Its link is
    // open from now on: it was already, or it has just taken the board back.
    // Another phone, one that came while the record was being written, gets
    // nothing from it.
    void setOwner(const Owner& owner, bool same_link)
    {
        owner_   = owner;
        owned_   = true;
        damaged_ = false;
        if (same_link) open_ = link_;
        refresh();
    }

    bool mayRemoveOwner() const { return open(); }

    void removeOwner()
    {
        owner_   = Owner{};
        owned_   = false;
        damaged_ = false;
        open_    = link_;
        refresh();
    }

    // take_back_s: how long the board can still be taken back, 0 = not now.
    void hello(uint8_t out[kHelloBytes], uint8_t take_back_s) const
    {
        out[0] = kHelloMarker;
        out[1] = kHelloVersion;
        out[2] = (uint8_t)((owned_ ? kHelloHasOwner : 0) | (open() ? kHelloOpen : 0) |
                           (damaged_ ? kHelloDamaged : 0) | (other_mark_ ? kHelloOtherMark : 0));
        out[3] = owned_ ? take_back_s : 0;
        memcpy(out + 4, nonce_, kNonceBytes);
    }

    void advField(uint8_t out[kAdvFieldBytes], bool take_back) const
    {
        out[0] = (uint8_t)(kCompanyId & 0xFF);
        out[1] = (uint8_t)(kCompanyId >> 8);
        out[2] = (uint8_t)((kHelloVersion << 4) | (owned_ ? kAdvHasOwner : 0) |
                           (owned_ && take_back ? kAdvTakeBack : 0));
        memcpy(out + 3, label_, kLabelBytes);
    }

private:
    // What follows from the owner and is asked for often.
    void refresh()
    {
        if (!owned_ || !scanLabel(hash_, owner_.key, label_)) memset(label_, 0, kLabelBytes);
        other_mark_ = owned_ && owner_.mark != radioMark(hash_, owner_.key);
    }

    HashFn  hash_ = nullptr;
    Owner   owner_{};
    uint8_t nonce_[kNonceBytes] = {};
    uint8_t label_[kLabelBytes] = {};
    bool    other_mark_ = false;
    bool    owned_   = false;
    bool    damaged_ = false;
    bool    link_    = false;
    bool    open_    = false;
};

}  // namespace tr_owner
