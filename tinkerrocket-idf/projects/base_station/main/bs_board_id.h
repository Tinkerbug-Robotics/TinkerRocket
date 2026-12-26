#pragma once
// bs_board_id.h — which BOARD a rocket number is, as far as the base station
// can vouch for it (2026-12-24).
//
// A rocket reaches the base station as a network ID, a rocket ID and a name.
// The apps turned that into a board in My Devices by the number, and by the
// name when two boards share a number, and that guess was wrong in ways they
// could only document: two boards with one name (both "TinkerRocket" after a
// skipped setup), a name left out of a full frame, a name still the last
// board's after a swap, a board renumbered from another phone.
//
// A rocket's name beacon now carries its unit ID (loraBeaconBuild in
// RocketComputerTypes.h), and the base station relays it with every frame of
// that rocket number, in Tier 1 as "rui". What it relays is one of three
// things, and the apps treat each differently:
//
//   Known    "rui":"a1b2c3d4"  A beacon with an ID was heard on this contact
//                              and nothing since says the board changed. The
//                              apps find the board by it, whatever its number
//                              or name in My Devices.
//   Unknown  "rui":""          No beacon yet since this rocket number was
//                              taken up, or the frame counter restarted since
//                              the last one: the board restarted, or another
//                              was switched on in its place. The apps must not
//                              go by the name then: it may be the last board's.
//   None     (no "rui")        The last beacon carried no ID (rocket firmware
//                              from before this). The apps go by the name, as
//                              they did.
//
// The ID comes from beacons only (the telemetry frames have no room for it),
// so it is as fresh as the last beacon. A rocket sends none in flight or while
// its hop schedule runs: a rocket first heard then stays Unknown until it is
// back in READY. A name remembered from NVS (bs_name_cache) is not a beacon
// and brings no ID.
//
// It also gives the duplicate check (bs_dup_detect) something better than the
// name to compare: two boards with the same name on one rocket number now
// alternate IDs where their names never differed.
//
// Pure: no ESP-IDF, so the host gtest drives it directly.

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace bs_board_id {

inline constexpr size_t kUidBytes = 4;
inline constexpr size_t kHexLen   = 2 * kUidBytes + 1;   // "a1b2c3d4" and its NUL
// A beacon's identity for the duplicate check: a 23-character name, or the
// marker and eight hex digits. NUL included.
inline constexpr size_t kIdentLen = 24;
// Leads an identity made from a unit ID, so a rocket NAMED "a1b2c3d4" is not
// the board with that ID. A name is printable text and never starts with it.
inline constexpr char   kIdentUidMark = '\x01';

enum class Kind : uint8_t { Unknown, None, Known };

struct State
{
    Kind kind = Kind::Unknown;
    char hex[kHexLen] = {};      // Known: the unit ID as the apps hold it
    // The last beacon's identity (beaconIdent); empty until this rocket
    // number's first beacon. A frame-counter restart does not clear it: the
    // duplicate check compares beacon with beacon.
    char ident[kIdentLen] = {};
};

// The unit ID as the out computer prints it ("uid", %02x of each byte).
inline void formatHex(const uint8_t uid[kUidBytes], char out[kHexLen])
{
    snprintf(out, kHexLen, "%02x%02x%02x%02x", uid[0], uid[1], uid[2], uid[3]);
}

// What one beacon gives the duplicate check: its unit ID when it carries one,
// else its name. So one board renamed is still one board, and two boards with
// one name are two.
inline void beaconIdent(const char* name, bool has_uid, const uint8_t* uid, char out[kIdentLen])
{
    memset(out, 0, kIdentLen);
    if (has_uid && uid != nullptr)
    {
        out[0] = kIdentUidMark;
        formatHex(uid, out + 1);
        return;
    }
    if (name != nullptr) memcpy(out, name, strnlen(name, kIdentLen - 1));
}

// A name beacon from this rocket number. Call AFTER the duplicate check has
// compared s.ident with this beacon's identity. Returns true when what is
// relayed changed (for the log).
inline bool onBeacon(State& s, const char* name, bool has_uid, const uint8_t* uid)
{
    const Kind was = s.kind;
    char was_hex[kHexLen];
    memcpy(was_hex, s.hex, kHexLen);

    beaconIdent(name, has_uid, uid, s.ident);
    if (has_uid && uid != nullptr)
    {
        s.kind = Kind::Known;
        formatHex(uid, s.hex);
    }
    else
    {
        s.kind = Kind::None;
        s.hex[0] = '\0';
    }
    return s.kind != was || strcmp(s.hex, was_hex) != 0;
}

// The rocket number's frame counter restarted (loraClassifySeqGap): the board
// restarted, or another one took its place. Either way the last beacon no
// longer says which board this is. Returns true when that took an ID or a
// "no ID" away (for the log).
inline bool onSeqRestart(State& s)
{
    if (s.kind == Kind::Unknown) return false;
    s.kind = Kind::Unknown;
    s.hex[0] = '\0';
    return true;
}

// The value for the frame's "rui": the ID, "" for not known now, or nullptr
// for a rocket whose beacons carry none (the key is then left out).
inline const char* relayed(const State& s)
{
    switch (s.kind)
    {
        case Kind::Known:   return s.hex;
        case Kind::Unknown: return "";
        case Kind::None:    break;
    }
    return nullptr;
}

}  // namespace bs_board_id
