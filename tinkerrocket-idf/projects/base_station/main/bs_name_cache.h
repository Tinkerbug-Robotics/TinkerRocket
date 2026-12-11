#pragma once
// bs_name_cache.h — the last name each rocket beaconed, kept across restarts.
//
// A rocket sends its name only in a beacon, and it sends none while its hop
// schedule runs (#150). After a base station restart the base station follows
// a hopping rocket again within a minute or so, but it shows "Rocket 1" until
// that rocket goes back to READY, restarts or makes a rendezvous visit (hop
// bench 2026-12-11). So the base station keeps the last name per network ID
// and rocket ID in NVS, and shows it as soon as the rocket is heard again.
//
// A remembered name is only shown. It never counts as a beacon for the
// duplicate check (bs_dup_detect), and the next beacon replaces it.
//
// The table is written to NVS only when a beacon brings a name it does not
// hold: the first beacon from a rocket and a rename. A beacon with the same
// name (every 2 s at READY) writes nothing.
//
// Pure: no ESP-IDF, so the host gtest drives it directly. The table is plain
// bytes (no padding), saved and loaded as one blob.

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace bs_name_cache {

inline constexpr uint8_t kVersion = 1;
inline constexpr size_t  kEntries = 8;    // rockets remembered, most recent first
inline constexpr size_t  kNameLen = 24;   // = TrackedRocket::unit_name, NUL included

struct Entry
{
    uint8_t nid = 0;
    uint8_t rid = 0;
    char    name[kNameLen] = {};
};

struct Table
{
    uint8_t version = kVersion;
    uint8_t n       = 0;                  // entries in use, e[0..n)
    Entry   e[kEntries] = {};
};

static_assert(sizeof(Entry) == 2 + kNameLen, "Entry is saved as raw bytes");
static_assert(sizeof(Table) == 2 + kEntries * sizeof(Entry), "Table is saved as raw bytes");

// Rocket IDs that name no rocket: 0 = unset, 0xFF = broadcast.
inline bool isRocketId(uint8_t rid) { return rid != 0 && rid != 0xFF; }

// A blob read back from NVS: the right version, a count in range, and every
// name in use NUL-terminated and not empty.
inline bool valid(const Table& t)
{
    if (t.version != kVersion || t.n > kEntries) return false;
    for (size_t i = 0; i < t.n; i++)
    {
        const Entry& e = t.e[i];
        if (!isRocketId(e.rid)) return false;
        if (memchr(e.name, '\0', kNameLen) == nullptr || e.name[0] == '\0') return false;
    }
    return true;
}

inline int find(const Table& t, uint8_t nid, uint8_t rid)
{
    for (size_t i = 0; i < t.n; i++)
    {
        if (t.e[i].nid == nid && t.e[i].rid == rid) return (int)i;
    }
    return -1;
}

// The last name this rocket beaconed on this network, or nullptr.
inline const char* lookup(const Table& t, uint8_t nid, uint8_t rid)
{
    const int i = find(t, nid, rid);
    return (i >= 0) ? t.e[i].name : nullptr;
}

// A beacon brought `name`. Returns true when the table changed and should be
// saved: a rocket it did not hold (it goes first; the oldest drops when full)
// or a new name. The same name again returns false and leaves the order as it
// is, so two rockets beaconing in turn never cause a write.
inline bool remember(Table& t, uint8_t nid, uint8_t rid, const char* name)
{
    if (!isRocketId(rid) || name == nullptr || name[0] == '\0') return false;

    Entry fresh;
    fresh.nid = nid;
    fresh.rid = rid;
    strncpy(fresh.name, name, kNameLen - 1);
    fresh.name[kNameLen - 1] = '\0';

    int i = find(t, nid, rid);
    if (i >= 0 && strcmp(t.e[i].name, fresh.name) == 0) return false;

    if (i < 0)
    {
        if (t.n < kEntries) t.n++;
        i = (int)t.n - 1;                 // a new rocket takes the last place
    }
    for (int k = i; k > 0; k--) t.e[k] = t.e[k - 1];
    t.e[0] = fresh;
    t.version = kVersion;
    return true;
}

}  // namespace bs_name_cache
