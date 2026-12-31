#pragma once

// ============================================================================
// LoRa band by region
// ============================================================================
// The rocket picks its LoRa band profile from where it is, and the base station
// follows the rocket. The profiles (LoraRegionTable.h) and the country grid
// (LoraRegionGrid.h) are generated from tools/lora_regions/regions.json by
// tools/gen_lora_regions.py; both apps carry the same table and grid, generated
// from the same file. Everything here is pure (no clock, radio or NVS), so the
// host tests run it as the firmware does.
//
// The rules, as the owner decided them (2026-12-10):
//   * The region is set once per power-on and held until power-off. The rocket
//     boots on the region it saved last. Its first good fix (3 fixes over at
//     least 60 s, outside border cells) sets the region for the session.
//     Crossing a border never changes it, and nothing changes in flight.
//   * No region (none saved, no fix yet, or a country outside the table): the
//     LoRa transmitter stays off. Receive stays on.
//   * The rocket's fix comes first; a region from the phone (sent by the app)
//     counts only while the rocket has no fix.
//   * An app override (a picked region) beats all of these until it is set back
//     to Automatic.
//   * A row with no countries is an event's rules, not a country's (IREC,
//     2026-12-28). It is in no grid cell, so only the override picks it.
//   * In duty-limited regions an hourly airtime meter keeps each transmitter
//     inside its share, sending slowly on the pad and keeping a reserve for
//     the flight.
//   * The region sets the default power. The user may go above the region's
//     limit, up to the module's maximum; the app warns when they do.
//
// The wire byte for a region is LoraRegionProfile::code: 0 = none, 1..N, and
// 0xFF marks a border cell in the grid (never sent).

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include "LoraRegionTable.h"

static constexpr uint8_t LORA_REGION_NONE   = 0x00;
static constexpr uint8_t LORA_REGION_BORDER = 0xFF;

// A radio with no region listens here (and transmits nowhere). It is the
// channel every board used before regions, so a base station or rocket on an
// older build still shows up in a receive-only Frequency Scan.
static constexpr float   LORA_NO_REGION_RX_MHZ    = 915.0f;
static constexpr float   LORA_NO_REGION_RX_BW_KHZ = 250.0f;

// The profile for a wire code, or nullptr for none, border or an unknown code
// (a newer build's region: treated as no region, so nothing transmits under
// rules this build does not know).
static inline const LoraRegionProfile* loraRegionProfile(uint8_t code)
{
    if (code == LORA_REGION_NONE || code > LORA_REGION_COUNT) return nullptr;
    const LoraRegionProfile* p = &kLoraRegionProfiles[code - 1];
    return (p->code == code) ? p : nullptr;
}

static inline bool loraRegionKnown(uint8_t code) { return loraRegionProfile(code) != nullptr; }

// Two letters for logs and JSON ("US"), "--" for none, "XB" for a border cell.
static inline const char* loraRegionId(uint8_t code)
{
    if (code == LORA_REGION_BORDER) return "XB";
    const LoraRegionProfile* p = loraRegionProfile(code);
    return p ? p->id : "--";
}

// ----------------------------------------------------------------------------
// Grid lookup
// ----------------------------------------------------------------------------
// Region code of the grid cell holding (lat, lon): 0 = no region (sea, or a
// country outside the table), 1..N, or LORA_REGION_BORDER. The grid format is
// documented in tools/gen_lora_regions.py, whose decode_cell() is the
// reference this mirrors. Bounds-checked throughout: a malformed blob answers
// "no region", which keeps the transmitter off, never "some region".
static inline uint8_t loraRegionGridLookup(const uint8_t* grid, size_t len,
                                           double lat_deg, double lon_deg)
{
    if (grid == nullptr || len < 16) return LORA_REGION_NONE;
    if (grid[0] != 'L' || grid[1] != 'R' || grid[2] != 'G' || grid[3] != '1') return LORA_REGION_NONE;
    if (!(lat_deg >= -90.0 && lat_deg <= 90.0 && lon_deg >= -180.0 && lon_deg <= 180.0))
        return LORA_REGION_NONE;                       // also NaN
    const uint32_t k    = grid[4];
    const uint32_t rows = (uint32_t)grid[6] | ((uint32_t)grid[7] << 8);
    const uint32_t cols = (uint32_t)grid[8] | ((uint32_t)grid[9] << 8);
    if (k == 0 || rows == 0 || cols == 0) return LORA_REGION_NONE;
    const size_t base = 16 + 4 * (size_t)rows;
    if (base > len) return LORA_REGION_NONE;

    int32_t r = (int32_t)floor((90.0 - lat_deg) * (double)k);
    if (r < 0) r = 0;
    if (r >= (int32_t)rows) r = (int32_t)rows - 1;
    int32_t c = (int32_t)floor((lon_deg + 180.0) * (double)k);
    c %= (int32_t)cols;
    if (c < 0) c += (int32_t)cols;

    const uint8_t* o = grid + 16 + 4 * (size_t)r;
    const uint32_t off = (uint32_t)o[0] | ((uint32_t)o[1] << 8) | ((uint32_t)o[2] << 16) | ((uint32_t)o[3] << 24);
    size_t pos = base + off;
    uint32_t acc = 0;
    while (pos < len)
    {
        const uint8_t v = grid[pos++];
        uint32_t n = 0;
        uint32_t shift = 0;
        while (true)
        {
            if (pos >= len || shift > 28) return LORA_REGION_NONE;
            const uint8_t b = grid[pos++];
            n |= (uint32_t)(b & 0x7Fu) << shift;
            shift += 7;
            if (!(b & 0x80u)) break;
        }
        acc += n;
        if ((uint32_t)c < acc) return v;
        if (acc >= cols) break;
    }
    return LORA_REGION_NONE;
}

// ----------------------------------------------------------------------------
// Power
// ----------------------------------------------------------------------------
// The default transmit power in a region: the region's limit for the mode in
// use, clamped to what the module can do. Above this is the user's choice (the
// app warns). With no region there is no default: callers keep the transmitter
// off.
static inline int8_t loraRegionDefaultTxDbm(const LoraRegionProfile* p, bool hopping)
{
    if (p == nullptr) return LORA_REGION_MODULE_MIN_DBM;
    return (hopping && p->n_hop_bands > 0) ? p->hop_default_dbm : p->fixed_default_dbm;
}

// Is tx_dbm above the region's limit for this mode? Also true where even the
// module's lowest setting is above the limit (Mexico's and Argentina's fixed
// channel), which is why this compares against the limit, not the default.
// The region's power limit for this mode, as a conducted figure at the module
// (2.15 dBi antenna assumed). May be below the module's lowest setting.
static inline int8_t loraRegionLimitDbm(const LoraRegionProfile* p, bool hopping)
{
    if (p == nullptr) return LORA_REGION_MODULE_MIN_DBM;
    return (hopping && p->n_hop_bands > 0) ? p->hop_limit_dbm : p->fixed_limit_dbm;
}

static inline bool loraRegionTxAboveLimit(const LoraRegionProfile* p, bool hopping, int8_t tx_dbm)
{
    if (p == nullptr) return false;
    return tx_dbm > loraRegionLimitDbm(p, hopping);
}

// A power the user picked, as it arrives off the air (BLE or uplink cmd 18),
// moved into the module's range. Above the region's limit stays allowed.
static inline int8_t loraTxPickClamp(int8_t tx_dbm)
{
    if (tx_dbm < LORA_REGION_MODULE_MIN_DBM) return LORA_REGION_MODULE_MIN_DBM;
    if (tx_dbm > LORA_REGION_MODULE_MAX_DBM) return LORA_REGION_MODULE_MAX_DBM;
    return tx_dbm;
}

// The hopping power in force: the user's pick (cmd 18), or else the most the
// region allows while hopping, clamped to the module (decided 2026-12-11:
// "board should raise power to the max available"). A pick lives in RAM only:
// every power-on, and every change of region, starts again at the maximum.
static inline int8_t loraHopTxDbm(const LoraRegionProfile* p, bool picked, int8_t pick)
{
    return picked ? pick : loraRegionDefaultTxDbm(p, true);
}

// The power one frame goes out at, on either end (decided 2026-12-11).
//   Fixed Channel (hop_mode false): fixed_dbm, the one-channel power. Every
//     power-on starts it at the region's one-channel default; the user may
//     set any power (cmd 10), above the limit too, and the apps warn.
//   Hopping (hop_mode true), on a hop channel: hop_dbm (loraHopTxDbm).
//   Hopping, on one channel (the session channel before hopping starts or
//     while READY, the start-of-hopping frames, a scan pause, an uplink to a
//     rocket that is not hopping): the lower of hop_dbm and the region's
//     one-channel default, so the hopping power never reaches one channel.
// hop_mode is the link mode in force: hopping picked, and the region and the
// modulation allow it. Rendezvous visits keep the rendezvous power, outside
// this rule.
static inline int8_t loraFrameTxDbm(const LoraRegionProfile* p, bool hop_mode, bool on_hop_channel,
                                    int8_t fixed_dbm, int8_t hop_dbm)
{
    if (!hop_mode) return fixed_dbm;
    if (on_hop_channel) return hop_dbm;
    const int8_t one_channel = loraRegionDefaultTxDbm(p, false);
    return (hop_dbm < one_channel) ? hop_dbm : one_channel;
}

// ----------------------------------------------------------------------------
// Fixed channels
// ----------------------------------------------------------------------------
// Slack on band edges and grid points for float rounding, as the 902-928 MHz
// check used (100 Hz).
static constexpr double LORA_REGION_EDGE_SLACK_MHZ = 0.0001;

// May a fixed channel centred at freq_mhz, bw_khz wide, be used in this region?
// The whole channel must sit inside one of the region's fixed bands, the
// bandwidth must be one the region allows, and where the region fixes the
// channel centres (Japan's 200 kHz units, Korea's channel table) the centre
// must sit on that grid. A refusal predicate, not a clamp: NaN, zero and
// negative inputs are out, and so is everything with no region.
//
// This replaces the 902-928 MHz check (loraChannelInIsmBand) for cmd 10 on the
// base station and for the apps' Frequency Scan and Change Channel offers.
static inline bool loraRegionChannelAllowed(const LoraRegionProfile* p, float freq_mhz, float bw_khz)
{
    if (p == nullptr) return false;
    if (!(bw_khz > 0.0f) || !(freq_mhz > 0.0f)) return false;
    if (bw_khz > (float)p->max_bw_khz + 0.5f) return false;
    if (bw_khz < (float)p->min_bw_khz - 0.5f) return false;   // IREC: 500 kHz only
    const double f    = (double)freq_mhz;
    const double half = (double)bw_khz / 2000.0;
    bool inside = false;
    for (uint8_t i = 0; i < p->n_fixed_bands && i < LORA_REGION_MAX_FIXED_BANDS; i++)
    {
        const double lo = (double)p->fixed_bands[i].lo_mhz + half;
        const double hi = (double)p->fixed_bands[i].hi_mhz - half;
        if (lo > hi + LORA_REGION_EDGE_SLACK_MHZ) continue;
        if (f >= lo - LORA_REGION_EDGE_SLACK_MHZ && f <= hi + LORA_REGION_EDGE_SLACK_MHZ) inside = true;
    }
    if (!inside) return false;
    if (p->grid_step_mhz > 0.0f)
    {
        const double steps = (f - (double)p->grid_start_mhz) / (double)p->grid_step_mhz;
        const double near  = floor(steps + 0.5);
        if (near < 0.0) return false;
        if (fabs(steps - near) * (double)p->grid_step_mhz > 0.001) return false;   // 1 kHz
    }
    return true;
}

// Is a channel centred at freq_mhz, bw_khz wide, inside one of the region's
// hop bands?  The hop table builds its channels there (loraChannelMHz), so a
// base station following hopping rockets checks the channel it is about to
// send on against this as well as loraRegionChannelAllowed: after a region
// change it may still sit on the old region's table (#2027).
static inline bool loraRegionHopChannelInside(const LoraRegionProfile* p, float freq_mhz, float bw_khz)
{
    if (p == nullptr) return false;
    if (!(bw_khz > 0.0f) || !(freq_mhz > 0.0f)) return false;
    const double f    = (double)freq_mhz;
    const double half = (double)bw_khz / 2000.0;
    for (uint8_t i = 0; i < p->n_hop_bands && i < 2; i++)
    {
        const double lo = (double)p->hop_bands[i].lo_mhz + half;
        const double hi = (double)p->hop_bands[i].hi_mhz - half;
        if (f >= lo - LORA_REGION_EDGE_SLACK_MHZ && f <= hi + LORA_REGION_EDGE_SLACK_MHZ) return true;
    }
    return false;
}

// The longest single send a region allows (Japan 200 ms; Korea 4 s), against
// a send's time on air. No region: nothing is allowed.
static inline bool loraRegionSendTimeOk(const LoraRegionProfile* p, uint32_t toa_ms)
{
    if (p == nullptr) return false;
    return p->max_send_ms == 0 || toa_ms <= p->max_send_ms;
}

// ----------------------------------------------------------------------------
// The rendezvous presets a base station sweeps
// ----------------------------------------------------------------------------
// Every region's rendezvous channel and bandwidth, once each, in table order,
// then the no-region channel (915.0 MHz / BW250), where a rocket from before
// regions still is. A base station that hears no rocket listens on each in
// turn (it never transmits there) and follows the region the rocket reports.
struct LoraRendezvousPreset { float mhz; float bw_khz; };
static constexpr uint8_t LORA_RENDEZVOUS_PRESETS_MAX = LORA_REGION_COUNT + 1;

static inline uint8_t loraRendezvousPresets(LoraRendezvousPreset* out, uint8_t max)
{
    uint8_t n = 0;
    auto add = [&](float mhz, float bw) {
        for (uint8_t i = 0; i < n; i++)
            if (out[i].mhz == mhz && out[i].bw_khz == bw) return;
        if (n < max) out[n++] = LoraRendezvousPreset{mhz, bw};
    };
    for (uint8_t c = 1; c <= LORA_REGION_COUNT; c++)
    {
        const LoraRegionProfile* p = loraRegionProfile(c);
        if (p) add(p->rendezvous_mhz, p->rendezvous_bw_khz);
    }
    add(LORA_NO_REGION_RX_MHZ, LORA_NO_REGION_RX_BW_KHZ);
    return n;
}

// ----------------------------------------------------------------------------
// Region latch: once per power-on
// ----------------------------------------------------------------------------
// How many agreeing fixes, over how long, set the region (owner's starting
// values, not tuned).
static constexpr uint8_t  LORA_REGION_FIXES_NEEDED = 3;
static constexpr uint32_t LORA_REGION_FIX_SPAN_MS  = 60000;

enum class LoraRegionSource : uint8_t
{
    None     = 0,   // no region: transmitter off
    Saved    = 1,   // the region this board used last (NVS), until a fix
    Phone    = 2,   // the app's phone location, while the rocket has no fix
    Fix      = 3,   // the rocket's own fix (latched for the session)
    Override = 4,   // the user picked it in the app
};

struct LoraRegionLatch
{
    uint8_t  saved       = LORA_REGION_NONE;   // NVS at boot
    uint8_t  override_   = LORA_REGION_NONE;   // 0 = Automatic
    uint8_t  phone       = LORA_REGION_NONE;
    uint8_t  fix_region  = LORA_REGION_NONE;   // the session's region from the fix, once latched
    bool     fix_latched = false;
    uint8_t  last_lookup = LORA_REGION_NONE;   // what the latest good fix looked up (display; may be BORDER)
    bool     have_lookup = false;
    uint8_t  cand        = LORA_REGION_NONE;
    uint8_t  cand_count  = 0;
    uint32_t cand_first_ms = 0;
    // #2020: the rocket has been in flight this power-on. The fix and the
    // phone no longer change the region: one that latched after landing (a
    // run that started before launch, or the first one) could set "no region"
    // at sea or in a country outside the table and turn the transmitter off
    // just when the rocket has to be found.
    bool     flown       = false;
    // #2019: a fix that would have moved an armed rocket to another region
    // was held (for the caller's log; cleared when the hold ends).
    bool     armed_hold  = false;
};

// Boot: start from the saved region and any override. An unknown code (a
// newer build's) reads as none.
static inline void loraRegionLatchBoot(LoraRegionLatch& l, uint8_t saved, uint8_t override_code)
{
    l = LoraRegionLatch{};
    l.saved     = loraRegionKnown(saved) ? saved : LORA_REGION_NONE;
    l.override_ = loraRegionKnown(override_code) ? override_code : LORA_REGION_NONE;
}

// The region in force now, and where it came from.
static inline uint8_t loraRegionEffective(const LoraRegionLatch& l, LoraRegionSource* src = nullptr)
{
    LoraRegionSource s = LoraRegionSource::None;
    uint8_t r = LORA_REGION_NONE;
    if (l.override_ != LORA_REGION_NONE)      { r = l.override_;  s = LoraRegionSource::Override; }
    else if (l.fix_latched)                   { r = l.fix_region; s = r ? LoraRegionSource::Fix : LoraRegionSource::None; }
    else if (l.phone != LORA_REGION_NONE)     { r = l.phone;      s = LoraRegionSource::Phone; }
    else if (l.saved != LORA_REGION_NONE)     { r = l.saved;      s = LoraRegionSource::Saved; }
    if (src) *src = s;
    return r;
}

// What counts as a good fix for the latch: a 3D fix (or GNSS + dead
// reckoning), at least five satellites, a horizontal accuracy reported and no
// worse than 50 m, and a position that is a position. Starting values, not
// tuned: a region cell is about 11 km across, so 50 m is far tighter than the
// lookup needs; the point is to refuse a receiver's first wild solutions.
static constexpr uint8_t LORA_REGION_FIX_MIN_SATS   = 5;
static constexpr float   LORA_REGION_FIX_MAX_HACC_M = 50.0f;
static inline bool loraRegionFixIsGood(uint8_t fix_mode, uint8_t num_sats, float hacc_m,
                                       double lat_deg, double lon_deg)
{
    if (fix_mode != 3 && fix_mode != 4) return false;
    if (num_sats < LORA_REGION_FIX_MIN_SATS) return false;
    if (!(hacc_m > 0.0f && hacc_m <= LORA_REGION_FIX_MAX_HACC_M)) return false;   // NaN fails
    if (!(lat_deg >= -90.0 && lat_deg <= 90.0)) return false;
    if (!(lon_deg >= -180.0 && lon_deg <= 180.0)) return false;
    if (lat_deg == 0.0 && lon_deg == 0.0) return false;   // a receiver's "no position"
    return true;
}

// One good fix (loraRegionFixIsGood). region is the grid lookup for it. Returns true when this fix
// latched the session's region (the caller then saves it if it changed).
//
// Nothing changes in flight: the caller passes in_flight and the fix is only
// remembered for display. Border cells never count toward a region and break a
// run of agreeing fixes, so a site near a border keeps the region the board
// booted with (or stays silent with none). A confirmed fix outside the table
// (sea, or a country not in it) latches "no region": the transmitter stays off
// until the user picks a profile.
//
// #2019: armed (PRELAUNCH), the fix may give a rocket with no region its first
// one, but never move it from one region to another (or to none): that move
// restarts the link on a new rendezvous channel, possibly on a new table, and
// the base station can take 30 s to find the rocket again. The run is kept,
// so the fix latches once the rocket is back on the ground (READY).
// #2020: nothing latches once the rocket has flown this power-on
// (loraRegionLatchMarkFlown).
static inline bool loraRegionLatchOnFix(LoraRegionLatch& l, uint8_t region, uint32_t now_ms, bool in_flight,
                                        bool armed = false)
{
    l.last_lookup = region;
    l.have_lookup = true;
    if (l.fix_latched || in_flight || l.flown) return false;
    if (region == LORA_REGION_BORDER)
    {
        l.cand_count = 0;
        return false;
    }
    if (region != LORA_REGION_NONE && !loraRegionKnown(region)) region = LORA_REGION_NONE;
    if (l.cand_count == 0 || region != l.cand)
    {
        l.cand = region;
        l.cand_count = 1;
        l.cand_first_ms = now_ms;
        return false;
    }
    if (l.cand_count < 255) l.cand_count++;
    if (l.cand_count >= LORA_REGION_FIXES_NEEDED &&
        (uint32_t)(now_ms - l.cand_first_ms) >= LORA_REGION_FIX_SPAN_MS)
    {
        const uint8_t before = loraRegionEffective(l);
        if (armed && before != LORA_REGION_NONE && region != before)
        {
            l.armed_hold = true;
            return false;
        }
        l.armed_hold  = false;
        l.fix_latched = true;
        l.fix_region  = region;
        return true;
    }
    return false;
}

// #2020: the rocket is in flight. From now until power-off neither the fix
// nor the phone changes the region; the user's pick still does on the ground.
static inline void loraRegionLatchMarkFlown(LoraRegionLatch& l)
{
    l.flown = true;
}

// The app sent the phone's region (0 clears it). Ignored once the rocket's own
// fix has decided, in flight and once flown (#2020). Armed, it may give a
// rocket with no region its first one but not move it to another (#2019).
static inline void loraRegionLatchSetPhone(LoraRegionLatch& l, uint8_t region, bool in_flight,
                                           bool armed = false)
{
    if (in_flight || l.flown) return;
    const uint8_t before = loraRegionEffective(l);
    const uint8_t keep   = l.phone;
    l.phone = loraRegionKnown(region) ? region : LORA_REGION_NONE;
    if (armed && before != LORA_REGION_NONE && loraRegionEffective(l) != before) l.phone = keep;
}

// The user's override (0 = Automatic). Refused in flight. Returns whether it
// was applied.
static inline bool loraRegionLatchSetOverride(LoraRegionLatch& l, uint8_t region, bool in_flight)
{
    if (in_flight) return false;
    if (region != LORA_REGION_NONE && !loraRegionKnown(region)) return false;
    l.override_ = region;
    return true;
}

// ----------------------------------------------------------------------------
// Hourly airtime meter
// ----------------------------------------------------------------------------
// Where a region limits airtime per hour (EU, UK, South Africa, Japan,
// Thailand at 10%; India 2.5%; Israel and China 1%), each transmitter keeps
// its own total for the last hour. The EU, Japanese and Thai texts state an
// hourly total; India, Israel and China state no period, and this meter uses
// an hour for them too (an assumption).
//
// Sixty one-minute buckets. A bucket leaves the window only when all of it is
// over an hour old, so the meter never undercounts. The total is not kept
// across a power cycle: a board restarted inside the hour starts a fresh
// hour, so it can send up to one more hour's share.
struct LoraAirtimeMeter
{
    static constexpr uint8_t kBuckets = 60;
    uint32_t budget_ms = 0;          // per hour; 0 = no limit
    uint32_t bucket_ms[kBuckets] = {};
    uint32_t cur_minute = 0;         // minute index of the newest bucket
    bool     started = false;
};

static inline void loraAirtimeConfigure(LoraAirtimeMeter& m, uint16_t duty_permille)
{
    m.budget_ms = (uint32_t)duty_permille * 3600u;   // permille of 3 600 000 ms
}

static inline void loraAirtimeAdvance(LoraAirtimeMeter& m, uint32_t now_ms)
{
    const uint32_t minute = now_ms / 60000u;
    if (!m.started)
    {
        m.started = true;
        m.cur_minute = minute;
        return;
    }
    uint32_t steps = minute - m.cur_minute;
    if (steps == 0) return;
    if (steps > LoraAirtimeMeter::kBuckets) steps = LoraAirtimeMeter::kBuckets;
    for (uint32_t i = 1; i <= steps; i++)
        m.bucket_ms[(m.cur_minute + i) % LoraAirtimeMeter::kBuckets] = 0;
    m.cur_minute = minute;
}

static inline uint32_t loraAirtimeUsedMs(LoraAirtimeMeter& m, uint32_t now_ms)
{
    loraAirtimeAdvance(m, now_ms);
    uint32_t s = 0;
    for (uint8_t i = 0; i < LoraAirtimeMeter::kBuckets; i++) s += m.bucket_ms[i];
    return s;
}

static inline void loraAirtimeRecord(LoraAirtimeMeter& m, uint32_t now_ms, uint32_t toa_ms)
{
    loraAirtimeAdvance(m, now_ms);
    m.bucket_ms[m.cur_minute % LoraAirtimeMeter::kBuckets] += toa_ms;
}

// The share of the hour kept for a flight: five minutes at the given average
// airtime per second (the 2 Hz telemetry pattern), but never more than three
// quarters of the budget, so the pad always keeps some link.
static constexpr uint32_t LORA_DUTY_FLIGHT_RESERVE_S = 300;
static inline uint32_t loraAirtimeFlightReserveMs(uint32_t budget_ms, uint32_t airtime_ms_per_s)
{
    const uint32_t want = LORA_DUTY_FLIGHT_RESERVE_S * airtime_ms_per_s;
    const uint32_t cap  = budget_ms / 4u * 3u;
    return want < cap ? want : cap;
}

// May a send of toa_ms go now? In flight the whole hourly budget is open; on
// the pad the flight reserve stays untouched and sends are spaced so the
// pad's share lasts the hour (min_gap_ms: the caller enforces it against its
// last send). No limit: always yes, gap 0.
static inline bool loraAirtimeAllow(LoraAirtimeMeter& m, uint32_t now_ms, uint32_t toa_ms,
                                    bool in_flight, uint32_t reserve_ms, uint32_t* min_gap_ms = nullptr)
{
    if (min_gap_ms) *min_gap_ms = 0;
    if (m.budget_ms == 0) return true;
    const uint32_t used = loraAirtimeUsedMs(m, now_ms);
    if (in_flight) return used + toa_ms <= m.budget_ms;
    if (reserve_ms >= m.budget_ms) return false;
    const uint32_t pad_budget = m.budget_ms - reserve_ms;
    if (min_gap_ms)
    {
        // Steady pad rate: toa / (pad_budget / hour).
        *min_gap_ms = (uint32_t)(((uint64_t)toa_ms * 3600000ull) / pad_budget);
    }
    return used + toa_ms <= pad_budget;
}

// The rocket's telemetry against the meter (user decisions 2026-12-10). In
// flight nothing is held: the rocket never sends slower in flight, even once
// the hour's budget is spent. On the pad the user's Full rate override (cmd 87)
// sends every frame too, and the app warns. Otherwise loraAirtimeAllow's pad
// rule: the flight's share kept, sends spaced. Once landed the pad rule
// applies, but a landed rocket never waits more than LORA_LANDED_MAX_GAP_MS
// between frames, even with the hour spent, so it stays findable. The caller
// enforces *min_gap_ms against its last send (not in flight) and records
// every send, so the meter and the app's "lru" show the real total. The base
// station's own sends use loraAirtimeAllow directly (the whole budget, no
// reserve).
static constexpr uint32_t LORA_LANDED_MAX_GAP_MS = 10000;
static inline bool loraTelemetryAirtimeAllow(LoraAirtimeMeter& m, uint32_t now_ms, uint32_t toa_ms,
                                             bool in_flight, bool landed, bool pad_full_rate,
                                             uint32_t reserve_ms, uint32_t* min_gap_ms = nullptr)
{
    if (min_gap_ms) *min_gap_ms = 0;
    if (in_flight || pad_full_rate) return true;
    uint32_t gap = 0;
    const bool ok = loraAirtimeAllow(m, now_ms, toa_ms, /*in_flight=*/false, reserve_ms, &gap);
    if (landed)
    {
        // The pad's spacing, or the landed floor, whichever is shorter; with
        // the hour spent, the floor alone.
        if (!ok || gap > LORA_LANDED_MAX_GAP_MS) gap = LORA_LANDED_MAX_GAP_MS;
        if (min_gap_ms) *min_gap_ms = gap;
        return true;
    }
    if (min_gap_ms) *min_gap_ms = gap;
    return ok;
}

// The base station's heartbeat (#2033).  With no hourly limit: two attempts
// every 10 s.  Under a limit the heartbeats may use half of the hour's budget
// and the rest stays for the user's commands: one attempt, spaced to fit that
// half (Israel at BW125: a 70 ms heartbeat every 14 s), and a heartbeat goes
// only while half the budget is still free (loraHeartbeatReserveMs), so one
// never waits on the meter in front of a command.  Never further apart than
// LORA_HEARTBEAT_MAX_INTERVAL_MS: past the rocket's 15 s quiet trigger it
// would leave its session for the rendezvous (RENDEZVOUS_TRIGGER_QUIET_MS).
static constexpr uint32_t LORA_HEARTBEAT_INTERVAL_MS     = 10000;
static constexpr uint32_t LORA_HEARTBEAT_MAX_INTERVAL_MS = 14000;
static inline uint8_t loraHeartbeatAttempts(uint32_t budget_ms)
{
    return budget_ms == 0 ? 2u : 1u;
}
static inline uint32_t loraHeartbeatReserveMs(uint32_t budget_ms)
{
    return budget_ms / 2u;
}
static inline uint32_t loraHeartbeatIntervalMs(uint32_t budget_ms, uint32_t toa_ms)
{
    if (budget_ms == 0) return LORA_HEARTBEAT_INTERVAL_MS;
    const uint32_t share = budget_ms - loraHeartbeatReserveMs(budget_ms);
    if (share == 0) return LORA_HEARTBEAT_MAX_INTERVAL_MS;
    const uint64_t want = (uint64_t)loraHeartbeatAttempts(budget_ms) * toa_ms * 3600000ull / share;
    if (want <= LORA_HEARTBEAT_INTERVAL_MS) return LORA_HEARTBEAT_INTERVAL_MS;
    if (want >= LORA_HEARTBEAT_MAX_INTERVAL_MS) return LORA_HEARTBEAT_MAX_INTERVAL_MS;
    return (uint32_t)want;
}

// A rocket's telemetry on the pad, in a region with an hourly airtime limit:
// the gap between its frames once the pad's share of the hour paces them
// (loraAirtimeAllow's min_gap for a FAST frame, with the same flight reserve
// the rocket keeps).  fast_ms / slow_ms are the two frames' time on air at
// the modulation in use, rate_hz the telemetry rate.  No limit: 0.  The base
// station uses it to tell a quiet pad from a lost rocket.
static inline uint32_t loraRegionPadGapMs(const LoraRegionProfile* p, uint32_t fast_ms,
                                          uint32_t slow_ms, uint32_t rate_hz)
{
    if (p == nullptr || p->duty_permille == 0) return 0;
    const uint32_t budget  = (uint32_t)p->duty_permille * 3600u;
    const uint32_t per_s   = (5u * fast_ms + slow_ms) * rate_hz / 6u;
    const uint32_t reserve = loraAirtimeFlightReserveMs(budget, per_s);
    if (budget <= reserve) return 0;
    return (uint32_t)(((uint64_t)fast_ms * 3600000ull) / (budget - reserve));
}
