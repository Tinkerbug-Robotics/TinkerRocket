// The channel an event assigned, saved through power-off (user, 2026-12-28).
//
// Every power-on starts on the region's rendezvous preset (#136), which is how
// two boards always find each other. IREC does not allow that: it assigns one
// channel at the flight review, and nothing may be sent on another one after
// that. So in a region with keep_channel (LoraRegionTable.h; today only IREC)
// both ends save the channel they are using together, in NVS, and:
//
//   * both start on it at power-on (loraStartPreset);
//   * the rocket stops its rendezvous visits while it is on it
//     (rocketStaysOnKeptChannel): it never leaves the channel by itself;
//   * the base station still looks on the rendezvous channel when it hears
//     nothing, listening only, for a rocket that lost its memory or was never
//     moved. It is home most of the time, because the rocket no longer comes to
//     the rendezvous: see bsRecoveryMayStart.
//
// When a channel is saved. The base station saves on the commit of a cmd 10
// transaction, when it has heard the rocket on the new channel. The rocket
// cannot know that from the cmd 10 alone (the base station may have rolled
// back), so it saves on the first uplink it hears on the channel afterwards,
// and until then it keeps visiting the rendezvous, where a base station that
// rolled back finds it.
//
// When it is forgotten. The user picks another region or Automatic: the next
// IREC starts on the pit channel again. The base station keeps the figure for
// its region sweep only (in_use = 0), in case a rocket still uses it.
//
// Not covered: a base station with no saved channel (a replacement) next to a
// rocket that has one. The user picks the channel in the app, or sets the
// rocket to Automatic and back to IREC.
//
// The power is not saved: it starts at the region's default, as everywhere.
#pragma once

#include <stdint.h>

#include "RocketComputerTypes.h"

// Saved as a blob in NVS "lregion", key "kept": the layout is the format.
struct LoraKeptChannel
{
    float   mhz    = 0.0f;
    float   bw_khz = 0.0f;
    uint8_t region = LORA_REGION_NONE;
    uint8_t sf     = 0;
    uint8_t cr     = 0;
    uint8_t in_use = 0;      // 1 = start on it; 0 = none, or only for the sweep
};
static_assert(sizeof(LoraKeptChannel) == 12, "NVS blob layout");

// A figure that can be used at all: from NVS it could be anything.
static inline bool loraKeptValid(const LoraKeptChannel& k)
{
    const LoraRegionProfile* p = loraRegionProfile(k.region);
    return p != nullptr && p->keep_channel &&
           loraRegionChannelAllowed(p, k.mhz, k.bw_khz) &&
           k.sf >= 5 && k.sf <= 12 && k.cr >= 5 && k.cr <= 8;
}

// The saved channel applies now: the region in force is the one it is for.
static inline bool loraKeptInForce(const LoraKeptChannel& k)
{
    return k.in_use == 1 && loraKeptValid(k) && loraActiveRegion() == loraRegionProfile(k.region);
}

static inline bool loraKeptIs(const LoraKeptChannel& k, float mhz, uint8_t sf, float bw_khz, uint8_t cr)
{
    const float df  = mhz - k.mhz;
    const float dbw = bw_khz - k.bw_khz;
    return df >= -0.001f && df <= 0.001f && dbw >= -0.5f && dbw <= 0.5f && sf == k.sf && cr == k.cr;
}

// Where this board starts, at power-on and when it enters a region: the saved
// channel if there is one for the region in force, else its rendezvous preset.
struct LoraStartPreset { float mhz; float bw_khz; uint8_t sf; uint8_t cr; int8_t tx_dbm; };

static inline LoraStartPreset loraStartPreset(const LoraKeptChannel& k)
{
    if (loraKeptInForce(k))
        return LoraStartPreset{k.mhz, k.bw_khz, k.sf, k.cr, loraRendezvousTxDbm()};
    return LoraStartPreset{loraRendezvousMHz(), loraRendezvousBwKHz(), LORA_FACTORY_RENDEZVOUS_SF,
                           LORA_FACTORY_RENDEZVOUS_CR, loraRendezvousTxDbm()};
}

// Both ends are together on this session channel: keep it. Returns true when k
// changed and has to be written to NVS. Nothing to keep in a region without
// keep_channel, or on the rendezvous preset with nothing saved. Moving back to
// the rendezvous preset does replace a saved channel.
static inline bool loraKeepSession(LoraKeptChannel& k, float mhz, uint8_t sf, float bw_khz, uint8_t cr)
{
    const LoraRegionProfile* p = loraActiveRegion();
    if (p == nullptr || !p->keep_channel) return false;
    if (!loraRegionChannelAllowed(p, mhz, bw_khz)) return false;
    if (loraKeptInForce(k) ? loraKeptIs(k, mhz, sf, bw_khz, cr)
                           : loraIsRendezvousPreset(mhz, sf, bw_khz, cr))
        return false;
    LoraKeptChannel n;
    n.mhz = mhz; n.bw_khz = bw_khz; n.region = p->code; n.sf = sf; n.cr = cr; n.in_use = 1;
    if (!loraKeptValid(n)) return false;
    k = n;
    return true;
}

// The user picked `region` (0 = Automatic): forget the channel, unless that is
// the region it is for. Returns true when k changed.
static inline bool loraKeptOnUserRegion(LoraKeptChannel& k, uint8_t region)
{
    if (k.in_use == 0 || region == k.region) return false;
    k.in_use = 0;
    return true;
}

// Rocket: does an accepted uplink prove that the base station is on the session
// channel? Not one heard on a rendezvous visit, nor while the radio still has
// to move to a new region. Never in flight: no flash write there.
static inline bool rocketUplinkConfirmsChannel(bool heard_during_rendezvous_visit,
                                               bool region_move_owed, bool in_flight)
{
    return !heard_during_rendezvous_visit && !region_move_owed && !in_flight;
}

// Rocket: no rendezvous visits while the session is the saved channel.
static inline bool rocketStaysOnKeptChannel(const LoraKeptChannel& k, float mhz, uint8_t sf,
                                            float bw_khz, uint8_t cr)
{
    return loraKeptInForce(k) && loraKeptIs(k, mhz, sf, bw_khz, cr);
}

// Base station, silence recovery and region sweep while the session is the
// saved channel (on_kept). Elsewhere the silent base station goes back to the
// rendezvous as soon as it is home, because the rocket visits it there. A
// rocket on its saved channel never does, so here the base station listens at
// home for 30 s between looks of 10 s. A rocket whose cmd 10 was not confirmed
// is on the rendezvous for 10 s of every 30 s: the 40 s cycle moves 10 s
// against that each time, so within three looks one overlaps by 5 s or more
// (test_lora_kept_channel).
static constexpr uint32_t BS_KEPT_HOME_MS         = 30000;
static constexpr uint32_t BS_KEPT_DWELL_MS        = 10000;
static constexpr uint32_t BS_KEPT_SWEEP_REPEAT_MS = 120000;

// silent_ms: since the last packet (or power-on). since_end_ms: since the last
// recovery ended; has_ended false if none has yet.
static inline bool bsRecoveryMayStart(bool on_kept, uint32_t silent_ms, uint32_t silence_ms,
                                      bool has_ended, uint32_t since_end_ms)
{
    if (!on_kept) return silent_ms >= silence_ms;
    return silent_ms >= BS_KEPT_HOME_MS && (!has_ended || since_end_ms >= BS_KEPT_HOME_MS);
}
