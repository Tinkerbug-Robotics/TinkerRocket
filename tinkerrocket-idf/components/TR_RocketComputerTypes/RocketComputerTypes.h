#ifndef ROCKETCOMPUTERTYPES_H
#define ROCKETCOMPUTERTYPES_H

#include <stdint.h>
#include <stddef.h>

#include "LoraLowDataRate.h"   // which settings use the low data rate mode
#include "LoraRegion.h"   // band profile by region (generated table + latch, meter, checks)

// Logging state flag structure
union LogStateFlags 
{
    uint8_t all;
    struct 
    {
        uint8_t log        : 1;
        uint8_t end_flight : 1;
        uint8_t _unused    : 6;
    } bits;
};
static_assert(sizeof(LogStateFlags) == 1, 
              "LogStateFlags must be 1 byte");

// Data ready flag structure
union DataReadyFlags
{
    uint8_t all;
    struct
    {
        uint8_t gnss      : 1;
        uint8_t power     : 1;
        uint8_t bmp585    : 1;
        uint8_t ism6hg256 : 1;
        uint8_t mmc5983ma : 1;
        uint8_t nonsensor : 1;
        uint8_t logstate  : 1;
        uint8_t _unused   : 1;
    } bits;
};
static_assert(sizeof(DataReadyFlags) == 1, 
              "DataReadyFlags must be 1 byte");

// Rocket‐state enum
//
// MAG_CALIBRATION is an optional ground-only excursion from READY for the
// hard-iron magnetometer cal flow (issue #96).  Entered by user request via
// BLE cmd MAG_CAL_START, exits back to READY on accept/abort/retry.
// Refused if the rocket is in PRELAUNCH/INFLIGHT/LANDED — only safe on the
// pad / bench.  Sticky-flight, beacon, and hop predicates above all leave
// MAG_CALIBRATION at their ground-state defaults (no lock, beacons on, no
// hopping).
enum RocketState : uint8_t
{
    INITIALIZATION,
    READY,
    PRELAUNCH,
    INFLIGHT,
    LANDED,
    MAG_CALIBRATION
};

// ============================================================================
// Shared LoRa-recovery helpers (issue #71)
// ============================================================================
// Pure functions used by both the rocket and base station firmware so the
// behaviour stays bit-for-bit identical and is unit-testable from the host
// side without dragging in the radio/state machinery.

// Sticky frequency-lock-for-flight transition.  Given the previous lock
// state and the latest rocket state, returns the new lock state:
//   • INFLIGHT       → true  (latch on)
//   • READY/LANDED   → false (clear: back on the ground)
//   • everything else (INITIALIZATION/PRELAUNCH) → unchanged
// PRELAUNCH explicitly does NOT clear, so a post-flight LANDED→PRELAUNCH
// transition (rocket regains GPS while still on the ground) doesn't drop
// the lock prematurely.  Overload taking uint8_t exists because the base
// station receives state numerically from the LoRa downlink.
static inline bool computeFreqLockForFlight(bool prev_locked, RocketState s)
{
    if (s == INFLIGHT)                  return true;
    if (s == LANDED || s == READY)      return false;
    return prev_locked;
}

static inline bool computeFreqLockForFlight(bool prev_locked, uint8_t s)
{
    return computeFreqLockForFlight(prev_locked, (RocketState)s);
}

// Whether the rocket should be transmitting LoRa name beacons in this
// state.  Suppress only in INFLIGHT — telemetry needs that airtime, and
// the BS already knows where we are.  All other states (including
// INITIALIZATION) beacon: this lets the BS find the rocket even before
// the FlightComputer has finished booting and reported READY.
static inline bool shouldBeaconInState(RocketState s)
{
    return s != INFLIGHT;
}

// Whether per-packet channel hopping should be active in this state.
// PRELAUNCH, INFLIGHT, and LANDED — every state where the rocket streams
// telemetry at the full unconditional 2 Hz cadence.  Ground setup states
// (READY/INITIALIZATION/MAG_CALIBRATION) stay on the static configured
// channel so configuration and the initial handshake stay simple and
// predictable.
//
// Hopping starts at PRELAUNCH (rather than INFLIGHT) so the behaviour gets
// real ground-test airtime before the rocket leaves the pad — that's the
// window where defects are cheap to find.
//
// LANDED hops too (#150): telemetry keeps its 2 Hz cadence after landing,
// and parking ~2.1 s of accumulated airtime per 10 s on ONE frequency is
// 5x the FCC 15.247 FHSS occupancy bound (0.4 s per 10 s window).
// Recovery is not hurt: the BS keeps following the schedule, and if the
// BS power-cycles, the rocket's hop-silence fallback periodically
// revisits the rendezvous channel where the rebooted BS is waiting.
// This also erases the old LANDED → PRELAUNCH re-hop edge case that used
// to be documented here — both states hop now, so the transition is a
// no-op for the hop schedule.
static inline bool shouldHopInState(RocketState s)
{
    return s == PRELAUNCH || s == INFLIGHT || s == LANDED;
}

static inline bool shouldHopInState(uint8_t s)
{
    return shouldHopInState((RocketState)s);
}

// Whether a requested LoRa transmit-mute change may be applied in this state.
//
// "LoRa off" (radio silence) stops every transmit the rocket makes —
// telemetry, name beacon, hop schedule — while leaving the receiver up, so
// the mute can be lifted again over the air.  Muting an AIRBORNE rocket
// throws away the only link that says where it is, and the operator would
// have no way to notice before it lands somewhere unknown, so a DISABLE is
// refused while INFLIGHT.  An ENABLE is always allowed: it can only restore
// telemetry, never remove it, and un-muting a rocket that took off muted is
// exactly the recovery this rule has to leave open.
//
// Shared by the OC and mini BLE handlers, both uplink handlers, and the
// host tests, so all four cannot drift.
static inline bool loraTxMuteChangeAllowed(bool want_disabled, RocketState s)
{
    return !(want_disabled && s == INFLIGHT);
}

static inline bool loraTxMuteChangeAllowed(bool want_disabled, uint8_t s)
{
    return loraTxMuteChangeAllowed(want_disabled, (RocketState)s);
}

// Whether a requested LoRa frequency-HOP change may be applied (#1147 item 5).
//
// Same asymmetry as the mute rule above, for the same reason, on the other
// axis.  cmd 17 does not change whether the rocket transmits; it changes WHICH
// CHANNEL it transmits on.  Enabling hopping moves the rocket off its fixed
// operating channel onto a per-packet schedule, with a bootstrap handoff that
// the base station has to catch — the #150 bench note records a missed
// bootstrap costing ~60 s of link darkness, and 60 s mid-flight is 60 s of a
// flight, on the only link that says where the rocket is.
//
// So an ENABLE is refused once the frequency is locked for flight, which is
// exactly the rule cmd 10 (retune) and the rendezvous cycle already follow.  A
// DISABLE stays allowed in every state: it can only pin the rocket to the
// channel it is already using, never move it somewhere the BS is not
// listening, and refusing it would strand a rocket that took off hopping.
//
// The base station sends cmd 17 as a broadcast (target_rid 0xFF), so without
// this an operator configuring one rocket on the pad retunes every airborne
// rocket on the network.  The OC uplink handler applies this; the BS BLE
// handler applies the stricter loraHopModeSendAllowed below (#2016).
static inline bool loraHopChangeAllowed(bool want_disabled,
                                        bool freq_locked_for_flight)
{
    return want_disabled || !freq_locked_for_flight;
}

// What the base station may SEND (#2016). The rocket's rule above still takes
// a disable in flight, so cmd 17, a broadcast, turning hopping off for a
// rocket on the pad also took every airborne rocket on the network off its
// schedule, onto lora_freq_mhz at its Fixed Channel power. So the base
// station refuses a change either way while any rocket it hears is locked for
// flight, and the command never goes out. The rocket keeps taking a disable:
// a base station that sent one has stopped following the schedule, and a
// rocket that refused it would hop where nobody listens.
static inline bool loraHopModeSendAllowed(bool any_rocket_locked_for_flight)
{
    return !any_rocket_locked_for_flight;
}

// ============================================================================
// Channel-set generator for per-packet frequency hopping (issues #40 / #41)
// ============================================================================
// The rocket and base station derive an identical channel table from the
// active LoRa bandwidth.  Both sides hold the same NVS preset (set via cmd
// 10), so neither side has to push the table over the wire — the agreement
// falls out of the existing modulation-config sync.
//
// Layout: channel centers are spaced at 1.5 × BW so each channel keeps a
// half-BW guard from its neighbours.  Channel 0 sits half a BW above the
// low band edge; the last channel sits half a BW below the high edge.  The
// US 902-928 MHz ISM band fits 35/69/130 channels at the Fast/250kHz/Max
// Range presets respectively.  All three counts exceed the FCC Part
// 15.247 FHSS minimums (25 channels at >= 250 kHz-wide channels, 50
// below), which are BINDING whenever hopping is enabled (#150).  At
// BW <= 250 kHz we additionally hold >= 50 active channels — the
// threshold for the 1 W FHSS power tier.  See
// docs/plans/150-fhss-reenable.md for the full compliance analysis.
//
// next_channel_idx in the LoRa header is 1 byte (0..N-1).  The sentinel
// LORA_NEXT_CH_NO_HOP means "stay on the current channel for one more
// window".  Phase 1 wires the byte through but always sends the sentinel;
// Phase 2 will start emitting real indices.
static constexpr float   LORA_BAND_LO_MHZ        = 902.0f;  // US ISM band low edge
static constexpr float   LORA_BAND_HI_MHZ        = 928.0f;  // US ISM band high edge

// ----------------------------------------------------------------------------
// The region this board runs under (LoraRegion.h), and the hop band it gives.
// ----------------------------------------------------------------------------
// Set by the out computer when its region latch decides, and by the base
// station when it adopts the region a rocket reports. Everything below that
// builds a hop channel table, and the rendezvous accessors further down, read
// it. With no region the hop table is the US 902-928 MHz one it has always
// been (the default the host tests were written against); a board with no
// region does not transmit, so that table is never used on the air.
//
// A C++17 inline variable: one instance across every translation unit.
inline uint8_t g_lora_active_region = LORA_REGION_NONE;

static inline void loraSetActiveRegion(uint8_t code)
{
    g_lora_active_region = loraRegionKnown(code) ? code : LORA_REGION_NONE;
}
static inline const LoraRegionProfile* loraActiveRegion()
{
    return loraRegionProfile(g_lora_active_region);
}

// The hop bands in force: the region's, or the US ones with no region. A
// region that does not hop (a fixed-channel region) has none, so its channel
// count is 0 and hopping is refused (loraHopDwellForLink).
struct LoraHopBands { uint8_t n; LoraBandEdge band[2]; uint8_t min_channels; uint8_t min_channels_wide; };
static inline LoraHopBands loraActiveHopBands()
{
    const LoraRegionProfile* p = loraActiveRegion();
    if (p == nullptr)
        return LoraHopBands{1, {{LORA_BAND_LO_MHZ, LORA_BAND_HI_MHZ}, {0.0f, 0.0f}}, 50, 25};
    return LoraHopBands{p->n_hop_bands, {p->hop_bands[0], p->hop_bands[1]},
                        p->hop_min_channels, p->hop_min_channels_wide};
}
static constexpr float   LORA_CHANNEL_SPACING_X  = 1.5f;    // spacing as multiple of BW
static constexpr uint8_t LORA_NEXT_CH_NO_HOP     = 0xFF;    // sentinel: not hopping

// #150: second sentinel — "hop session active, but this frame is
// momentarily off-schedule" (rendezvous visit or coordinated-scan pause).
// Distinguishes a genuinely-fixed rocket (0xFF) from a hopping one that a
// listening BS has lost: a fixed-mode BS hearing 0xFE has immediate
// mode-mismatch evidence while the rocket is parked and LISTENING on the
// shared rendezvous — exactly the window where a cmd-17 push can land —
// and a hop-enabled BS knows to hold its channel for the rocket's return
// rather than treating the frame as "not hopping".  Real channel indices
// top out at 130 (BW125); loraChannelCount caps at 253 so neither
// sentinel can collide.  Requires both ends flashed together (same
// coordinated-re-flash rule the dwell change already imposes); an old BS
// would misread 0xFE as a channel index and get a 0.0 MHz sentinel from
// loraChannelMHz.
static constexpr uint8_t LORA_NEXT_CH_HOP_OFFSCHEDULE = 0xFE;

// ============================================================================
// LoRa factory rendezvous (#105 follow-up): a single shared known-good config
// ============================================================================
// Hardcoded ONCE in this shared header so the BS and OC firmware are
// guaranteed to compile against the same fallback.  Issue #105 hit the
// chicken-and-egg case: both sides had matching factory defaults in their
// per-project config.h files, but NVS-persisted operating freq drifted
// (OC was on 926.5 MHz from a prior test, BS on 915), and neither side
// knew where the other was so the BS uplink couldn't push corrections.
//
// Since LoRa regions (LoraRegion.h) the frequency, bandwidth and power come
// from the region in force: call loraRendezvousMHz() / loraRendezvousBwKHz()
// / loraRendezvousTxDbm().  The constants below are the no-region values
// (915.0 MHz, where a rocket with no region listens); SF and CR stay fixed.
//
// Frequency, BW, SF, CR, and TX power must ALL match between BS and OC for
// the radios to decode each other (LLCC68 demodulator parameters), so the
// rendezvous config carries the full modulation tuple, not just the freq.
//
// Moved up here (was further down with the LoRa structs) so
// loraPickQuietestChannelMHz() below can fall back to it without a
// forward declaration.
// #1143 item 1: the band the radio hardware is actually matched for.
//
// The E220-900MM22S module's matching network is 850-930 MHz, and the modem
// reports these same edges in its IDENTITY frame — but until #1143 nothing on
// either end compared anything against them, and the bare LLCC68 die accepts
// 150-960 MHz. So an uplinked cmd-10 frequency was applied, acked, cached and
// written to NVS whatever it said, and a rocket parked outside its matching
// network survives a reboot. Transmitting into an unmatched network is a PA
// and antenna problem, not a link-quality one.
//
// Shared here rather than per-project because both ends of cmd 10 — the base
// station that sends it and the out computer that applies it — have to agree
// on what is legal, and the daughterboard's own copy lives in
// radio_board/config.h beside the module part number it comes from.
static constexpr float   LORA_BAND_MIN_MHZ              = 850.0f;
static constexpr float   LORA_BAND_MAX_MHZ              = 930.0f;

// Is this a frequency the radio hardware is matched for?
//
// Deliberately a REFUSAL predicate rather than a clamp helper. Clamping would
// put the radio on a frequency nobody asked for while the caller cached the
// one it requested, so the two ends would disagree about what is on the air —
// which is the failure class the whole config-ack path exists to prevent.
//
// NaN is out of band: it fails both comparisons, and a NaN frequency reaching
// setFrequency() is not something to pass through on the grounds that it is
// "not less than" the minimum.
static inline bool loraFreqInBand(float freq_mhz)
{
    return freq_mhz >= LORA_BAND_MIN_MHZ && freq_mhz <= LORA_BAND_MAX_MHZ;
}

// Before regions, every board met on 915.0 MHz / BW250 at 12 dBm. Those three
// figures are now the region's (loraRendezvousMHz() and friends below); the
// constants stay as what a board with NO region tunes its receiver to, and as
// the values the host tests compare against with no region set. SF and CR are
// the same in every region.
static constexpr float   LORA_FACTORY_RENDEZVOUS_MHZ    = LORA_NO_REGION_RX_MHZ;
static constexpr uint8_t LORA_FACTORY_RENDEZVOUS_SF     = 8;
static constexpr float   LORA_FACTORY_RENDEZVOUS_BW_KHZ = LORA_NO_REGION_RX_BW_KHZ;
static constexpr uint8_t LORA_FACTORY_RENDEZVOUS_CR     = 5;
static constexpr int8_t  LORA_FACTORY_RENDEZVOUS_TX_DBM = 12;

// The rendezvous in force: the active region's channel and bandwidth, at the
// region's default power (its limit, clamped to the module). Both ends start
// every power-on here (#136); a cmd 10 moves them off it within the region.
static inline float loraRendezvousMHz()
{
    const LoraRegionProfile* p = loraActiveRegion();
    return p ? p->rendezvous_mhz : LORA_FACTORY_RENDEZVOUS_MHZ;
}
static inline float loraRendezvousBwKHz()
{
    const LoraRegionProfile* p = loraActiveRegion();
    return p ? p->rendezvous_bw_khz : LORA_FACTORY_RENDEZVOUS_BW_KHZ;
}
static inline int8_t loraRendezvousTxDbm()
{
    const LoraRegionProfile* p = loraActiveRegion();
    return p ? p->fixed_default_dbm : LORA_FACTORY_RENDEZVOUS_TX_DBM;
}

// Uplink cmd 10: retune to [freq:4f][bw:4f][sf:1][cr:1][txpwr:1].
static constexpr uint8_t LORA_CMD_RECONFIGURE = 10;

// ----------------------------------------------------------------------------
// Fixed Channel after a one-sided restart
// ----------------------------------------------------------------------------
// Both ends start every power-on on the rendezvous preset above (#136), and
// only a cmd 10 moves them off it, so a channel picked after a Frequency Scan
// lasts until one of them restarts. Before these rules, in Fixed Channel:
//
//   * Rocket restarted alone: it came up on the rendezvous preset while the
//     base station stayed on the picked channel, and the base station's
//     silence recovery was switched off in Fixed Channel, so nothing went
//     to look for it. The link stayed down until the base station restarted
//     too.
//   * Base station restarted alone: it came up on the rendezvous preset; the
//     rocket, still on the picked channel, visits the rendezvous channel
//     after 15 s without an uplink, heard the base station there, and the
//     uplink sent it straight back to the picked channel. The link came and
//     went every 30 s.
//
// The two rules below close both cases with the machinery each end already
// has. The base station keeps the session (a rocket restart returns to the
// picked channel); a base-station restart returns both ends to the
// rendezvous preset, as a power-on of both always did.

// Is this channel and modulation the rendezvous preset? Transmit power is
// left out: it does not decide whether two radios decode each other. NaN
// fails the frequency test, so a corrupt config never counts as rendezvous.
static inline bool loraIsRendezvousPreset(float freq_mhz, uint8_t sf,
                                          float bw_khz, uint8_t cr)
{
    const float df  = freq_mhz - loraRendezvousMHz();
    const float dbw = bw_khz   - loraRendezvousBwKHz();
    return df >= -0.001f && df <= 0.001f &&
           dbw >= -0.5f  && dbw <= 0.5f &&
           sf == LORA_FACTORY_RENDEZVOUS_SF &&
           cr == LORA_FACTORY_RENDEZVOUS_CR;
}

// Base station: may silence recovery run? Its Phase A dwells on the
// rendezvous preset and relays a cmd 10 back to the session channel when it
// hears a rocket there. While hopping that has always run. In Fixed Channel
// it runs only when the session is somewhere else, because only then can a
// rocket that restarted (or was switched on later) sit where the base
// station is not listening. On the rendezvous preset itself the visit
// would be a no-op, which is why #136/#150 switched it off. Phase B (the
// ±2 MHz grid) stays hopping-only: a fixed-channel rocket is either on the
// session channel or on rendezvous, never in between.
static inline bool bsSilenceRecoveryAllowed(bool hop_disabled,
                                            bool session_is_rendezvous)
{
    return !hop_disabled || !session_is_rendezvous;
}

// Rocket: an uplink from our base station has just arrived. Should the
// rocket make the rendezvous preset its session channel instead of going
// back to its saved one?
//
// Yes when the uplink was heard during a slow-rendezvous visit (the radio
// was on the rendezvous preset), the saved channel is somewhere else, and
// the uplink was not a cmd 10. Hearing the base station there means it is
// listening there: it restarted onto the rendezvous preset. Going back to
// the saved channel would lose it again.
//
// A cmd 10 names its own channel (that is how the base station's recovery
// moves a rocket back to the session channel), so it always wins. Never
// while locked for flight or hopping: the visit does not run then, and the
// session channel must not move under either.
static inline bool rocketAdoptRendezvousOnUplink(bool heard_during_rendezvous_visit,
                                                 bool saved_is_rendezvous,
                                                 uint8_t uplink_cmd,
                                                 bool freq_locked_for_flight,
                                                 bool hop_active)
{
    return heard_during_rendezvous_visit && !saved_is_rendezvous &&
           uplink_cmd != LORA_CMD_RECONFIGURE &&
           !freq_locked_for_flight && !hop_active;
}

// Number of channels available for a given LoRa bandwidth.  Returns 0 if
// the BW would not fit a single channel inside the band.
// Channels in one band [lo, hi] (the layout described above).
static inline int loraChannelsInBand(float lo_mhz, float hi_mhz, float bw_khz)
{
    const float bw_mhz   = bw_khz / 1000.0f;
    const float spacing  = bw_mhz * LORA_CHANNEL_SPACING_X;
    const float min_f    = lo_mhz + bw_mhz * 0.5f;
    const float max_f    = hi_mhz - bw_mhz * 0.5f;
    if (max_f <= min_f) return 0;
    const float span     = max_f - min_f;
    const int   n        = (int)(span / spacing) + 1;
    return n < 1 ? 0 : n;
}

// Region hop bands (#region): a region can hop in two bands (Brazil's 902-907.5
// and 915-928 MHz); the table numbers the first band's channels first.
static inline uint8_t loraChannelCount(float bw_khz)
{
    if (bw_khz <= 0.0f) return 0;
    const LoraHopBands hb = loraActiveHopBands();
    int n = 0;
    for (uint8_t b = 0; b < hb.n && b < 2; b++)
        n += loraChannelsInBand(hb.band[b].lo_mhz, hb.band[b].hi_mhz, bw_khz);
    if (n < 1)   return 0;
    if (n > 253) return 253;  // cap below the 0xFE/0xFF header sentinels
    return (uint8_t)n;
}

// Center frequency of channel `idx` for the given bandwidth.  Returns 0.0
// if idx is out of range — callers should treat that as "fall back to
// rendezvous".
static inline float loraChannelMHz(float bw_khz, uint8_t idx)
{
    const uint8_t n = loraChannelCount(bw_khz);
    if (idx >= n) return 0.0f;
    const LoraHopBands hb = loraActiveHopBands();
    const float bw_mhz  = bw_khz / 1000.0f;
    const float spacing = bw_mhz * LORA_CHANNEL_SPACING_X;
    int i = idx;
    for (uint8_t b = 0; b < hb.n && b < 2; b++)
    {
        const int nb = loraChannelsInBand(hb.band[b].lo_mhz, hb.band[b].hi_mhz, bw_khz);
        if (i < nb) return hb.band[b].lo_mhz + bw_mhz * 0.5f + spacing * (float)i;
        i -= nb;
    }
    return 0.0f;
}

// Slack on the ISM edges for Float rounding: a scan grid point is built in
// float as start + step*i and can land a few tens of Hz off the exact value.
// 100 Hz absorbs that and is far below any channel width or scan step.
static constexpr double LORA_ISM_EDGE_SLACK_MHZ = 0.0001;

// Does a channel centred at freq_mhz, bw_khz wide, lie wholly inside the US ISM
// band (LORA_BAND_LO_MHZ..LORA_BAND_HI_MHZ)? Centres 902 + BW/2 .. 928 - BW/2,
// so 902.125 .. 927.875 MHz at BW250.
//
// The fixed-channel twin of the hop table above: loraChannelMHz() never puts a
// centre closer than BW/2 to either edge, and a channel picked by hand must not
// either. The base station checks every cmd-10 transaction against this before
// it relays or retunes, because a BLE request carries any float. The iOS and
// Android Frequency Scan screens offer only channels that pass it
// (ScanChannelPick.fitsBand: same edges, same slack, same double arithmetic),
// so a channel the app offers is never one the base station refuses.
//
// Stricter than loraFreqInBand() (the 850-930 MHz matching network), so any
// frequency this accepts the out computer accepts too.
//
// A refusal predicate, not a clamp, for the reason given at loraFreqInBand().
// NaN fails every comparison below, so a NaN frequency or bandwidth is out, as
// are zero, negative and infinite values.
static inline bool loraChannelInIsmBand(float freq_mhz, float bw_khz)
{
    if (!(bw_khz > 0.0f)) return false;   // also NaN
    const double f    = (double)freq_mhz;
    const double half = (double)bw_khz / 2000.0;
    const double lo   = (double)LORA_BAND_LO_MHZ + half;
    const double hi   = (double)LORA_BAND_HI_MHZ - half;
    if (lo > hi) return false;            // wider than the band (or infinite)
    return f >= lo - LORA_ISM_EDGE_SLACK_MHZ && f <= hi + LORA_ISM_EDGE_SLACK_MHZ;
}

// ============================================================================
// Channel-set selection from pre-launch scan (#40 / #41 phase 3)
// ============================================================================
// After the pre-launch frequency scan (#6), the BS analyzes the result to
// pick (a) a rendezvous channel — the quietest frequency in the scanned
// range — and (b) a per-preset skip-mask of channels too noisy to use for
// hopping.  Both are then pushed to the rocket via LORA_CMD_CHANNEL_SET
// so the per-packet hop sequence skips noisy channels and the
// slow-rendezvous fallback uses the quietest meeting point.
//
// Skip-mask packing: bit i of byte (i / 8) represents channel i, LSB
// first.  A 1 means "skip this channel."  The mask is sized for the
// largest hop table we generate (139 channels at Max Range / BW=125,
// rounded up to 18 bytes = 144 bits).
//
// Threshold rule: a channel is marked as skip if its peak RSSI exceeds
// median(all channel peaks) + LORA_NOISE_THRESHOLD_DB.  An FCC floor
// (loraFhssMinChannels) is applied last — if the relative rule would
// take the active count below the floor, we instead keep the K quietest
// channels and skip the rest, regardless of absolute level.

static constexpr size_t  LORA_SKIP_MASK_MAX_BYTES = 18;   // 18*8 = 144 bits ≥ 139 channels
static constexpr uint8_t LORA_NOISE_THRESHOLD_DB  = 15;   // skip if peak > median + this
static constexpr uint8_t LORA_CMD_CHANNEL_SET     = 15;   // uplink cmd: rendezvous + mask
static constexpr uint8_t LORA_CMD_HOP_PAUSE       = 16;   // uplink cmd: park on lora_freq_mhz for N ms (#90)
static constexpr uint16_t LORA_HOP_PAUSE_MAX_MS   = 60000; // server-side cap on cmd 16 duration
static constexpr uint8_t LORA_CMD_SET_HOP_DISABLED = 17;  // uplink cmd: 1 byte payload, 0=hopping enabled (default), 1=disabled (fixed-frequency mode for diagnostics, #106)
static constexpr uint8_t LORA_CMD_SET_HOP_TX_POWER = 18;  // BS BLE + uplink cmd: [dbm:i8], the hopping power the user picked (RAM only: the next power-on is back at the region's maximum; loraHopTxDbm)
// #1155 item 11: ONE bound for an uplink air frame, shared by the base
// station's queue (bs_uplink_queue::kMaxPacket, static_asserted equal in
// base_station/main.cpp) and the rocket receive buffers. Wire format
// [0xCA][nid][rid][next_ch][cmd][len][payload...][mark 4] — 6 header bytes and
// the owner's mark (LoraUplinkMark.h, #2157), which grew the bound from 40 so
// that the longest payload stayed what it was. The rocket read
// buffer was 32 bytes while the queue accepted 39-byte packets, and
// readPacket() DROPS (never truncates) a frame longer than its buffer — so the
// BW=125 channel-set push (27 payload bytes, 33 on air) never reached the
// rocket, and the only trace was the generic rx_len_drop counter.
static constexpr size_t  LORA_UPLINK_MARK_BYTES   = 4;
static constexpr size_t  LORA_UPLINK_MAX_PACKET   = 44;
// LoRa transmit mute ("LoRa off").  1 byte payload: 1 = radio silent, 0 =
// transmitting (the default).  ONE number for two transports: the app sends
// it straight to a rocket over BLE, and the base station relays the same
// byte as an uplink command — the OC and mini dispatch both from this
// constant so they cannot drift apart.  Deliberately NOT a toggle: a
// dropped retry on a toggle inverts the setting, and this one decides
// whether the rocket is trackable.  See loraTxMuteChangeAllowed() for the
// in-flight refusal rule.
static constexpr uint8_t LORA_CMD_SET_TX_DISABLED  = 68;  // uplink + rocket BLE cmd: 1 byte payload, 1 = "LoRa off" (mute every transmit, keep listening), 0 = transmitting (default)
// LoRa region (LoraRegion.h). The user's override: payload [code], 0 =
// Automatic (the rocket's fix, else the phone's region, else the saved one),
// 1-22 a profile. Like cmd 68, ONE number for two transports: the app sends it
// straight to a rocket over BLE, and the base station relays the same byte as
// an uplink. Refused in flight; NVS. Not a toggle.
static constexpr uint8_t LORA_CMD_SET_REGION        = 85;  // uplink + rocket BLE cmd: [code], 0 = Automatic
// The region the phone's own location looks up to: payload [code], 0 = none
// (unknown, not in the table, or a border cell). RAM only; ignored in flight
// and once the rocket's own fix has decided. Rocket BLE only.
static constexpr uint8_t BLE_CMD_SET_PHONE_REGION   = 86;
// Telemetry rate on the pad where the region limits airtime per hour (user
// decision 2026-12-10): payload [full], 1 = Full rate (every frame, the hourly
// limit not applied on the pad; the app warns), 0 = Automatic (frames spaced by
// the limit, a share kept for the flight). In flight the rocket never holds a
// frame for airtime either way. Like cmd 85, ONE number for two transports (BLE
// straight to a rocket, or relayed by the base station as an uplink). Refused
// in flight; NVS. Not a toggle.
static constexpr uint8_t LORA_CMD_SET_PAD_FULL_RATE = 87;  // uplink + rocket BLE cmd: [full], 1 = Full rate, 0 = Automatic
// What the rocket's pack is (BatteryType.h): payload [type], 0 = LiPo or
// Li-ion (default), 1 = LiFePO4. The out computer measures the pack, so it
// keeps the setting (NVS) and relays nothing. Refused in flight, so a pack
// cannot change its verdict in the air. Rocket BLE only. Not a toggle.
static constexpr uint8_t BLE_CMD_SET_BATTERY_TYPE   = 88;
// Transmit slots (up to three rockets on one base station).  The BASE STATION
// runs them: it times each rocket's frames on its own clock and tells each
// rocket where to put its transmit grid, so slot k (0..2) starts k * 500/3 ms
// after slot 0.  Rockets never need to hear each other.  A rocket that never
// gets an adjust keeps today's free-running timing; a lock lives in RAM only
// (a reboot or a release returns the rocket to free-running).
//
// Uplink, base station -> one rocket (targeted rid): payload
//   [ref_seq u16 LE][delta_ms i16 LE] = 4 B.
// "Put your grid at (the time you started transmitting frame ref_seq) +
// delta_ms, then every 500 ms."  The base station measured that frame's
// on-air start itself, so each rocket's own send latency (direct radio vs the
// UART daughterboard) cancels.  Re-sending the same adjust gives the same grid,
// so blind retries are safe.  delta_ms == LORA_TX_SLOT_RELEASE releases the
// rocket to free-running (may be broadcast, rid 0xFF).
static constexpr uint8_t LORA_CMD_TX_SLOT_ADJUST   = 82;  // uplink: [ref_seq u16][delta_ms i16]; delta INT16_MIN = release
static constexpr int16_t LORA_TX_SLOT_RELEASE      = INT16_MIN;
static constexpr uint8_t LORA_TX_SLOT_COUNT        = 3;   // slot = (rid - 1) % 3 unless that slot is taken

// ── App ↔ Base Station BLE command IDs (#287) ─────────────────────────────
// The command byte the iOS app sends to the *base station* on the BLE command
// characteristic.  Promoted from bare literals in the BS dispatch so a renumber
// is greppable and tools/check_ble_command_ids.py resolves them to numbers.
// This is the BS command space; the app↔Out-Computer space is INDEPENDENT and
// may reuse the same number for a different meaning (e.g. 50 = relay-to-rocket
// here, but mag-cal-start on the OC — that overlap is correct).  Some are
// relayed verbatim to the rocket (camera/logging/sim/servo-test); their value
// happens to equal the OC's inner command number.  LORA_CMD_SET_HOP_DISABLED
// (17, above) doubles as the BS hop-disable BLE command and is reused as-is.
static constexpr uint8_t BLE_BS_CMD_CAMERA_TOGGLE     = 1;
static constexpr uint8_t BLE_BS_CMD_FILE_LIST         = 2;
static constexpr uint8_t BLE_BS_CMD_FILE_DELETE       = 3;
static constexpr uint8_t BLE_BS_CMD_FILE_DOWNLOAD     = 4;
static constexpr uint8_t BLE_BS_CMD_SIM_CONFIG        = 5;
static constexpr uint8_t BLE_BS_CMD_SIM_START         = 6;
static constexpr uint8_t BLE_BS_CMD_SIM_STOP          = 7;
static constexpr uint8_t BLE_BS_CMD_TIME_SYNC         = 9;
static constexpr uint8_t BLE_BS_CMD_LORA_RECONFIG     = 10;
static constexpr uint8_t BLE_BS_CMD_CONFIG_READBACK   = 20;
static constexpr uint8_t BLE_BS_CMD_LOGGING_TOGGLE    = 23;
static constexpr uint8_t BLE_BS_CMD_SERVO_TEST_ANGLES = 24;
static constexpr uint8_t BLE_BS_CMD_SERVO_TEST_STOP   = 25;
static constexpr uint8_t BLE_BS_CMD_SET_UNIT_NAME     = 40;
static constexpr uint8_t BLE_BS_CMD_SET_NETWORK_ID    = 41;
// #390: pin the BS's radio focus to one rocket ([rid]; 0 = auto sticky
// first-heard). Hop-follow, stale re-push, and untargeted uplink defaults
// key off the focused rocket instead of whichever packet arrived last.
static constexpr uint8_t BLE_BS_CMD_SET_FOCUS_ROCKET  = 45;
// #390: BS-only CSV logging toggle ([on]) — decoupled from the legacy
// cmd 23, which also broadcasts a rocket-logging uplink.
static constexpr uint8_t BLE_BS_CMD_SET_BS_LOGGING    = 46;
// Phone GPS fix, pushed by the app so the CSV records where the base station
// actually was.  The BS has no GNSS of its own -- the lat/lon columns in the
// log are the ROCKET's relayed position -- so until now nothing anywhere
// recorded the one number a range test is about: the distance between the two
// ends.  The app computes and displays that distance live from the phone fix,
// then throws it away; the 2026-08-08 Kaua'i test was reconstructed only
// because the operator remembered the site.
// Payload: [lat_e7 i32][lon_e7 i32][alt_m i16][h_acc_m u8] = 11 B.
// 1e-7 deg matches GNSSData and is ~1 cm -- far finer than any phone fix.
static constexpr uint8_t BLE_BS_CMD_SET_PHONE_FIX     = 47;
static constexpr uint8_t BLE_BS_CMD_RELAY_TO_ROCKET   = 50;
static constexpr uint8_t BLE_BS_CMD_FREQ_SCAN         = 60;
// Transmit slots on/off (see LORA_CMD_TX_SLOT_ADJUST).  Payload [on]: 1 = the
// base station runs slots (default), 0 = it stops adjusting and broadcasts a
// release so every rocket goes back to free-running.  NVS; reported as "lts"
// in the config readback.  Not a toggle.  82 because 70-72 are the BLE OTA
// commands handled inside TR_BLE_To_APP.cpp and 81 is taken on a branch.
static constexpr uint8_t BLE_BS_CMD_SET_TX_SLOTS      = 82;
// LoRa region (LoraRegion.h): the base station's own override [code], 0 =
// Automatic (the region a rocket reports, else the phone's, else the saved
// one); NVS. And the phone's region [code], RAM only. Same numbers and
// payloads as the rocket's 85 / 86.
static constexpr uint8_t BLE_BS_CMD_SET_LORA_REGION   = 85;
static constexpr uint8_t BLE_BS_CMD_SET_PHONE_REGION  = 86;

// Minimum SNR (dB) for an RX packet to be considered trustworthy at the
// given spreading factor.  Bench-confirmed in #90 follow-up: a CRC-
// passing decode at -12.8 dB SNR on SF8 (sensitivity -10 dB) was a
// noise-floor false positive that confused recovery + hop tracking for
// 50+ s.  Any decode below this threshold is treated as garbage and
// dropped before it touches application state.
//
// LoRa modulation theory gives demod sensitivity per SF (SNR floor at
// PER ~10%):
//   SF6:  -5    SF7:  -7.5   SF8:  -10    SF9:  -12.5
//   SF10: -15   SF11: -17.5  SF12: -20    (in dB)
//
// We keep a 2 dB margin BELOW that floor so the cutoff doesn't reject
// borderline-but-real packets that the radio happens to demod a touch
// below the theoretical limit.  Floor − 2 dB lands at:
//   SF6:  -7    SF7:  -9.5   SF8:  -12    SF9:  -14.5
//   SF10: -17   SF11: -19.5  SF12: -22
// — enough to drop the field-log -12.8 dB SF8 false positive while
// preserving every genuine decode within the demod's working range.
static inline float loraMinValidSnrDb(uint8_t sf)
{
    if (sf < 6)  sf = 6;
    if (sf > 12) sf = 12;
    const float sensitivity = -2.5f * (float)(sf - 6) - 5.0f;
    return sensitivity - 2.0f;
}

// Compute observed packet-loss between two consecutive RXes on the BS,
// from the rocket's free-running TX sequence counter (#105).  Widened to
// 16-bit seq in proto v4 (slow-hop seq-anchored hop schedule needs the
// extra range — see loraHopDwellForConfig()).
//
//   prev_seq_signed  : last seq seen (cast from uint16_t), or -1 if no
//                      prior packet (first contact).  Caller stores as
//                      int32_t to hold the full uint16 range plus the -1
//                      sentinel.
//   curr_seq         : seq from the just-received packet.
//   plausibility_max : maximum forward delta to treat as a real run.  A
//                      delta beyond this is almost certainly a rocket
//                      reboot (seq reset to 0) or an extended outage we
//                      can't attribute, so we report -1 ("unknown") rather
//                      than a misleading "you lost N packets" reading.
//                      Default raised to 1000 to track the wider seq
//                      range; a 1000-packet outage at 2 Hz is 8 minutes,
//                      well past the rocket's slow-rendezvous timer.
//
// Returns the number of packets lost between the two RXes, or -1 when
// not computable (first contact, duplicate seq, or implausible delta).
// Pure / branch-only so it's safely host-testable without millis().
static inline int32_t loraComputeObservedLoss(int32_t  prev_seq_signed,
                                                uint16_t curr_seq,
                                                uint32_t plausibility_max = 1000)
{
    if (prev_seq_signed < 0)            return -1;            // first contact
    const uint16_t prev  = (uint16_t)prev_seq_signed;
    const uint32_t delta = (uint32_t)((uint16_t)(curr_seq - prev));
    if (delta == 0)                     return -1;            // duplicate / replay
    if (delta > plausibility_max)       return -1;            // reboot or long outage
    return (int32_t)(delta - 1);
}

// #2008: a gap in a rocket's seq, read against the time between the two
// frames that bound it. loraComputeObservedLoss counted a gap of more than
// 1,000 frames as nothing, so an outage never showed, and a restart close to
// the 16-bit wrap as up to 1,000 lost frames.
//
//   restart: the seq moved further than the rocket can count in the time (it
//            sends a frame every min_period_ms at most, and restarts its seq at
//            0 on a reboot), or the time is past what 16 bits can tell. Counts
//            nothing.
//   outage : the frames missed in a gap of outage_ms or longer, kept apart
//            from the loss, so a long silence shows without swamping the
//            loss rate while in contact.
//   lost   : the frames missed in a shorter gap.
// valid is false on first contact and for a duplicate seq.
static constexpr uint32_t LORA_SEQ_GAP_SLACK_FRAMES = 2;   // a random phase, an adjust's half period
static constexpr uint32_t LORA_SEQ_GAP_OUTAGE_MS    = 10000;

struct LoraSeqGap
{
    bool     valid   = false;
    bool     restart = false;
    uint32_t lost    = 0;
    uint32_t outage  = 0;
};

static inline LoraSeqGap loraClassifySeqGap(int32_t  prev_seq_signed,
                                            uint16_t curr_seq,
                                            uint32_t elapsed_ms,
                                            uint32_t min_period_ms,
                                            uint32_t outage_ms = LORA_SEQ_GAP_OUTAGE_MS)
{
    LoraSeqGap g;
    if (prev_seq_signed < 0 || min_period_ms == 0) return g;            // first contact
    const uint32_t delta = (uint32_t)(uint16_t)(curr_seq - (uint16_t)prev_seq_signed);
    if (delta == 0) return g;                                           // duplicate / replay
    g.valid = true;
    const uint64_t most = (uint64_t)elapsed_ms / min_period_ms + LORA_SEQ_GAP_SLACK_FRAMES;
    if (most > 0xFFFFu || delta > most)
    {
        g.restart = true;
        return g;
    }
    if (elapsed_ms >= outage_ms) g.outage = delta - 1;
    else                         g.lost   = delta - 1;
    return g;
}

// "Is the rocket presumed to be hopping right now, from the BS's
// perspective?" — used to decide whether a BLE cmd 60 should take the
// direct-scan or coordinated-pause path (#90).
//
// Returns true when:
//   • we're actively following the hop sequence (hop_active = true), OR
//   • we caught a recent packet (within recent_threshold_ms) showing the
//     rocket in PRELAUNCH/INFLIGHT, even if its next_channel_idx was
//     LORA_NEXT_CH_NO_HOP.  The latter case covers a rocket that is
//     bootstrapping (hop_first_pkt_ true but the BS missed it), visiting
//     rendezvous as a hop-silence fallback (#41 phase 2b), or already
//     paused for an earlier coordinated scan.  In all of those, a direct
//     scan would still drop the link — the rocket is conceptually
//     hopping, just momentarily off the regular schedule.
//
// Pure helper so we can unit-test the predicate without spinning up the
// BS module-statics that real code reads from.
static inline bool rocketLikelyHopping(bool hop_active,
                                        uint32_t last_packet_ms,
                                        uint32_t now_ms,
                                        uint8_t last_rocket_state,
                                        uint32_t recent_threshold_ms)
{
    if (hop_active) return true;
    if (last_packet_ms == 0) return false;
    if ((now_ms - last_packet_ms) > recent_threshold_ms) return false;
    return shouldHopInState(last_rocket_state);
}

// FCC Part 15.247 minimum active-channel floor for FHSS operation —
// BINDING while hopping is enabled (#150).  The rule (15.247(a)(1)):
// >= 25 hopping frequencies when the 20 dB channel bandwidth is
// >= 250 kHz, >= 50 below that.  We hold a floor of 50 at BW <= 250 kHz
// (stricter than the rule requires at BW250) because 50+ channels is
// also what unlocks the 1 W FHSS power tier.  Note fixed-channel mode
// is NOT the "DTS" alternative the old comment here claimed: DTS
// requires >= 500 kHz of 6 dB bandwidth, which a 125/250 kHz LoRa
// carrier does not have.  See docs/plans/150-fhss-reenable.md.
static inline uint8_t loraFhssMinChannels(float bw_khz)
{
    // The region's figures (US/Canada/Mexico/Argentina 50/25, Brazil 35,
    // Taiwan and Hong Kong 10); the US ones with no region.  Argentina's band
    // (915-928 MHz) fits 35 channels at BW250, so it hops there only at BW125
    // until BW250's 20 dB bandwidth is measured at 250 kHz or more.
    const LoraHopBands hb = loraActiveHopBands();
    return (bw_khz <= 250.0f) ? hb.min_channels : hb.min_channels_wide;
}

// Skip-mask bit accessors (LSB-first within each byte).
static inline bool loraSkipMaskTest(const uint8_t* mask, uint8_t idx)
{
    return (mask[idx >> 3] >> (idx & 7)) & 1u;
}

static inline void loraSkipMaskSet(uint8_t* mask, uint8_t idx)
{
    mask[idx >> 3] |= (uint8_t)(1u << (idx & 7));
}

// #2014: what the rocket does with a cmd-15 channel list. The base station
// sends each list several times (its uplink retries, and again for each
// rocket it reaches), and the rocket used to rewrite three NVS keys for every
// copy on the loop that sends its frames.
//   Unchanged       the list it already holds: nothing to do, no NVS write.
//   TooFewChannels  fewer channels left on than the region's minimum for
//                   hopping (loraFhssMinChannels): keep the list it has.
//   Apply           take it.
// Pure: the caller passes the minimum, so the host tests need no region.
enum class LoraChannelSetVerdict : uint8_t { Apply, Unchanged, TooFewChannels };

static inline LoraChannelSetVerdict loraChannelSetVerdict(
    const uint8_t* cur_mask, uint8_t cur_n, float cur_bw_khz,
    const uint8_t* new_mask, uint8_t new_n, float new_bw_khz,
    uint8_t min_active)
{
    uint8_t active = 0;
    for (uint8_t i = 0; i < new_n; i++)
        if (!loraSkipMaskTest(new_mask, i)) active++;
    if (active < min_active) return LoraChannelSetVerdict::TooFewChannels;
    if (cur_n == new_n && cur_bw_khz == new_bw_khz)
    {
        bool same = true;
        for (uint8_t i = 0; i < new_n && same; i++)
            same = (loraSkipMaskTest(cur_mask, i) == loraSkipMaskTest(new_mask, i));
        if (same) return LoraChannelSetVerdict::Unchanged;
    }
    return LoraChannelSetVerdict::Apply;
}

// #150: index of the hop-grid channel whose center coincides with
// freq_mhz (10 kHz tolerance), or -1.  The factory rendezvous 915.0 is
// deliberately OFF the BW250 grid (channels sit at 902.125 + 0.375k),
// but a scan-applied operating frequency can land exactly on a grid
// channel.
static inline int16_t loraGridIndexOfFreq(float bw_khz, float freq_mhz)
{
    const uint8_t n = loraChannelCount(bw_khz);
    for (uint8_t i = 0; i < n; i++)
    {
        const float c = loraChannelMHz(bw_khz, i);
        const float d = (c > freq_mhz) ? (c - freq_mhz) : (freq_mhz - c);
        if (d < 0.010f) return (int16_t)i;
    }
    return -1;
}

// #150: implicit "home channel" skip.  Hop-session transition packets
// (bootstraps after activation, rendezvous visits, scan pauses) transmit
// on lora_freq_mhz OUTSIDE the hop schedule.  If that frequency is also a
// grid channel the schedule visits, the transition packets plus a
// scheduled visit can stack inside one FCC window and exceed the 400 ms
// occupancy line (SF8/BW250 at dwell 1: three start-of-hopping frames,
// 305 ms, plus a scheduled frame, 102 ms, is 407 ms).  Fix: both
// ends implicitly skip the coincident grid slot so the schedule never
// dwells on the home frequency.  The skip is withheld when it would take
// the active count below the FCC floor (that corner requires a
// floor-tight mask AND an on-grid home — accept the residual and keep
// the floor).  Apply to a caller-owned mask copy; returns true if a bit
// was set.  Pure — both ends compute identically from (bw, home freq).
static inline bool loraApplyHomeChannelSkip(uint8_t* mask, float bw_khz,
                                            float home_freq_mhz)
{
    const int16_t idx = loraGridIndexOfFreq(bw_khz, home_freq_mhz);
    if (idx < 0) return false;
    if (loraSkipMaskTest(mask, (uint8_t)idx)) return false;
    const uint8_t n = loraChannelCount(bw_khz);
    uint8_t active = 0;
    for (uint8_t i = 0; i < n; i++)
    {
        if (!loraSkipMaskTest(mask, i)) active++;
    }
    if (active <= loraFhssMinChannels(bw_khz)) return false;
    loraSkipMaskSet(mask, (uint8_t)idx);
    return true;
}

// Given the current channel index and a skip-mask, returns the next
// active (non-skipped) channel index, wrapping at n_channels.  Used by
// both sides when computing next_channel_idx for the hop header.  If
// every channel were masked (defensive — the FCC floor prevents this),
// returns (current + 1) % n_channels so we still make progress.
static inline uint8_t loraNextActiveChannelIdx(
    uint8_t current_idx, const uint8_t* mask, uint8_t n_channels)
{
    if (n_channels == 0) return 0;
    for (uint8_t step = 1; step <= n_channels; step++)
    {
        const uint8_t cand = (uint8_t)((current_idx + step) % n_channels);
        if (!loraSkipMaskTest(mask, cand)) return cand;
    }
    return (uint8_t)((current_idx + 1) % n_channels);
}

// ============================================================================
// LoRa time-on-air + FCC hop-dwell derivation (#150)
// ============================================================================
// Semtech AN1200.13 airtime formula, shared so the OC (which schedules
// the hop), the BS (which follows it), and the host tests all compute
// the SAME number.  bs_uplink_txwin.h delegates here for its TX-window
// math — do not fork the formula.
static inline uint32_t loraTimeOnAirMs(size_t payload_len, uint8_t sf, float bw_khz,
                                       uint8_t cr /* 5..8 => 4/5..4/8 */,
                                       uint16_t preamble_syms)
{
    if (sf < 6)   sf = 6;
    if (sf > 12)  sf = 12;
    if (bw_khz <= 0.0f) bw_khz = 125.0f;

    // cr is the denominator form used in config (5 == 4/5). The formula wants 1..4.
    int cr_idx = (int)cr - 4;
    if (cr_idx < 1) cr_idx = 1;
    if (cr_idx > 4) cr_idx = 4;

    const float ts_ms = (float)(1u << sf) / bw_khz;      // symbol time, ms (bw in kHz)
    const float preamble_ms = ((float)preamble_syms + 4.25f) * ts_ms;

    // The low data rate mode, by the rule the radio itself is set by.
    const int de = loraLowDataRate(sf, bw_khz) ? 1 : 0;

    const int num = 8 * (int)payload_len - 4 * (int)sf + 28 + 16;   // explicit header, CRC on
    const int den = 4 * ((int)sf - 2 * de);
    int n_payload = 0;
    if (num > 0 && den > 0)
    {
        n_payload = ((num + den - 1) / den) * (cr_idx + 4);   // ceil(num/den) * (CR+4)
    }
    const float payload_ms = (float)(8 + n_payload) * ts_ms;

    return (uint32_t)(preamble_ms + payload_ms + 0.5f);
}

// FCC 15.247 FHSS dwell rule: accumulated transmit airtime on any single
// frequency must stay under 0.4 s within any 10 s window (channel BW
// >= 250 kHz; 20 s window below 250 kHz).  Argentina's rule is the same
// (ENACOM-Q2-63.03 5.4.5); the table gives no window for Brazil, Taiwan or
// Hong Kong, so the same one is assumed there.  The airtime that counts is
// the frames of one visit times the visits one window can hold: a single
// visit in the US table, where the full cycle (n_active x dwell / TX rate)
// outlasts the window, but two in Taiwan and Hong Kong at BW250 (13
// channels, 10 at the floor: a 5 s cycle).  loraHopDwellForLink counts
// them (#2023).
//
// The budget is 390 ms, not 400: headroom for formula-vs-measured drift,
// while still admitting the long-range SF10/BW250 rung whose single
// 55-byte packet is ~386 ms in the low data rate mode (LoraLowDataRate.h).
// One byte more pushes SF10 over budget
// and the AdaptiveTable gtest will fail — that is deliberate: growing
// the telemetry frame has a real regulatory cost and should be a
// conscious decision.
static constexpr uint32_t LORA_HOP_DWELL_BUDGET_MS = 390;
static constexpr uint16_t LORA_TELEM_PREAMBLE_SYMS = 12;  // = LORA_PREAMBLE_LEN in both config.h

// The rocket's transmit period while hopping: one hop position per frame at
// out_computer config.h LORA_TX_RATE_HZ (2 Hz; a static_assert there).
static constexpr uint32_t LORA_HOP_TX_PERIOD_MS = 500;

// The window the per-channel airtime is counted over (see above).
static inline uint32_t loraFhssWindowMs(float bw_khz)
{
    return (bw_khz >= 250.0f) ? 10000u : 20000u;
}

// #2023: the most visits one channel gets inside one window. The rocket walks
// its order once per n_active x dwell frames, so a channel comes round every
// cycle; a window of W holds ceil(W / cycle) of them.
static inline uint32_t loraHopVisitsPerWindow(uint8_t n_active, uint8_t dwell, float bw_khz)
{
    const uint32_t cycle_ms = (uint32_t)n_active * dwell * LORA_HOP_TX_PERIOD_MS;
    if (cycle_ms == 0) return UINT32_MAX;
    return 1u + (loraFhssWindowMs(bw_khz) - 1u) / cycle_ms;
}

// Frames per channel visit.  Several-rocket hopping (decided 2026-12-10,
// LoraHopSchedule.h): dwell 1 for every hopping rocket, alone or with
// others.  Each rocket keeps its own schedule and the offsets between
// rockets are not coordinated, so all three of a base station's rockets
// can visit one channel inside one occupancy window: at dwell 1 that is
// three frames (305 ms at SF8/BW250), under the budget whether occupancy
// counts one transmitter or the whole system; at the old dwell of 3 it was
// 915 ms.  Returns 0 when even a single frame exceeds the budget =>
// hopping is not permitted at this config (e.g. SF9+ @ BW125, SF11+ @
// BW250) — firmware refuses the cmd-17 enable and the app greys the
// option (config JSON key "lhdw" == 0).
static inline uint8_t loraHopDwellForConfig(uint8_t sf, float bw_khz,
                                            size_t frame_len,
                                            uint8_t cr = LORA_FACTORY_RENDEZVOUS_CR)
{
    const uint32_t toa = loraTimeOnAirMs(frame_len, sf, bw_khz, cr,
                                         LORA_TELEM_PREAMBLE_SYMS);
    if (toa == 0 || toa > LORA_HOP_DWELL_BUDGET_MS) return 0;
    return 1;
}

// Link-level dwell gate — what the firmware actually calls (#150 review).
// sf/bw agreement is guaranteed by the cmd-10 transaction (a divergence
// there kills the link and rolls back), but CR is NOT verifiable: the
// explicit-header PHY decodes any payload coding rate, so the cmd-10
// commit criterion is CR-blind and a one-sided CR-only commit leaves a
// fully working link whose two ends would compute DIFFERENT dwells
// (SF8/BW250: 3 at CR5 vs 2 at CR8 — schedule divergence with no heal
// short of reboot).  Rather than make CR load-bearing, hopping is only
// offered at the factory CR: any other CR computes dwell 0 (hopping
// unavailable, app greys the option via "lhdw"), which no packet-loss
// pattern can turn into a silent schedule split.
static inline uint8_t loraHopDwellForLink(uint8_t sf, float bw_khz,
                                          size_t frame_len, uint8_t cr)
{
    if (cr != LORA_FACTORY_RENDEZVOUS_CR) return 0;
    // A region that does not hop, or whose band holds fewer channels than it
    // requires at this bandwidth (Taiwan and Hong Kong at BW500: 7 < 10), does
    // not offer hopping: dwell 0 greys the option in the apps ("lhdw").
    const uint8_t n = loraChannelCount(bw_khz);
    const uint8_t floor_n = loraFhssMinChannels(bw_khz);
    if (n == 0 || n < floor_n) return 0;
    const uint8_t d = loraHopDwellForConfig(sf, bw_khz, frame_len, cr);
    if (d == 0) return 0;
    // #2023: every visit one window can hold, at the fewest channels the skip
    // mask may leave (the floor), stays inside the budget. Taiwan and Hong
    // Kong at BW250 hold two (5 s cycle at 10 channels): SF8 and SF9 hop,
    // SF10 does not. Brazil at BW125 (35 at the floor, 17.5 s against 20 s)
    // holds two: SF6 and SF7 hop there.
    const uint32_t toa = loraTimeOnAirMs(frame_len, sf, bw_khz, cr, LORA_TELEM_PREAMBLE_SYMS);
    const uint32_t visits = loraHopVisitsPerWindow(floor_n, d, bw_khz);
    if (visits > LORA_HOP_DWELL_BUDGET_MS || visits * d * toa > LORA_HOP_DWELL_BUDGET_MS) return 0;
    return d;
}

// The hop schedule itself (the channel order per network and the rocket's
// position in it) is in LoraHopSchedule.h.  It replaced the seq-anchored
// linear order, active_idx = (seq / dwell) % n_active, on 2026-12-10.

// Skip-mask + channel count produced by the pre-launch noise scan.  The
// rendezvous frequency was previously part of this struct (and thus part
// of the cmd 15 payload) so the scan could pick the quietest channel as
// the rendezvous, but that introduced a divergence path: BS and OC could
// end up with different stored rdv_mhz values and never meet again.
// Issue #105 follow-up: rendezvous is now hardcoded at compile time
// (LORA_FACTORY_RENDEZVOUS_MHZ above) so both sides cannot disagree.
// The skip-mask still drives hop-channel selection.
typedef struct
{
    uint8_t n_channels;                         // hop table size for the given BW
    uint8_t skip_mask[LORA_SKIP_MASK_MAX_BYTES]; // 1 = skip, LSB-first
} LoRaChannelSetSelection;

// Find the scan grid point with frequency closest to center_mhz; return
// its RSSI.  Returns INT8_MIN if scan_count is zero.
static inline int8_t loraScanRssiAtMHz(
    const float* scan_freqs, const int8_t* scan_rssi,
    size_t scan_count, float center_mhz)
{
    if (scan_count == 0) return INT8_MIN;
    size_t best = 0;
    float best_dist = scan_freqs[0] - center_mhz;
    if (best_dist < 0) best_dist = -best_dist;
    for (size_t i = 1; i < scan_count; i++)
    {
        float d = scan_freqs[i] - center_mhz;
        if (d < 0) d = -d;
        if (d < best_dist) { best = i; best_dist = d; }
    }
    return scan_rssi[best];
}

// Insertion-sort + median.  In-place.  n ≤ 130 in practice, so O(n²)
// is fine (~17k ops, microseconds on ESP32).
static inline int8_t loraI8MedianInPlace(int8_t* arr, size_t n)
{
    if (n == 0) return INT8_MIN;
    for (size_t i = 1; i < n; i++)
    {
        const int8_t key = arr[i];
        size_t j = i;
        while (j > 0 && arr[j - 1] > key) { arr[j] = arr[j - 1]; j--; }
        arr[j] = key;
    }
    return arr[n / 2];
}

// Pick the single quietest channel from a (freq, rssi) scan grid, snapped
// to the channel-table grid for the operating BW.  Used by the BS
// auto-acquire flow (#136) when we want one fixed frequency for the whole
// flight rather than a hop table: in Fixed Channel mode, or in a region (or
// at a bandwidth) where hopping is unavailable.  Hopping is the default since
// 2026-12-10 wherever the region hops (LORA_HOP_DEFAULT_VERSION).
//
// Returns the chosen frequency in MHz.  Falls back to
// LORA_FACTORY_RENDEZVOUS_MHZ if the scan is empty or the BW yields zero
// channels — those cases shouldn't happen in practice, but failing back
// to the rendezvous keeps the link from disappearing if they do.
static inline float loraPickQuietestChannelMHz(
    const float* scan_freqs, const int8_t* scan_rssi, size_t scan_count,
    float bw_khz)
{
    const uint8_t n = loraChannelCount(bw_khz);
    if (scan_count == 0 || n == 0) return loraRendezvousMHz();
    uint8_t best_idx  = 0;
    int8_t  best_rssi = INT8_MAX;
    for (uint8_t i = 0; i < n; i++)
    {
        const float c = loraChannelMHz(bw_khz, i);
        const int8_t r = loraScanRssiAtMHz(scan_freqs, scan_rssi,
                                            scan_count, c);
        if (r < best_rssi) { best_rssi = r; best_idx = i; }
    }
    return loraChannelMHz(bw_khz, best_idx);
}

// Pure orchestrator.  Computes the skip-mask for the current operating
// BW from a (freq, rssi) scan grid.  See the comment block above for the
// threshold rule and FCC-floor handling.  Rendezvous freq is no longer
// computed here — it is hardcoded to LORA_FACTORY_RENDEZVOUS_MHZ on both
// sides of the link so they always agree on a meeting place (#105).
//
// scan_count == 0 (e.g., scan never run yet) leaves skip_mask all-zero
// (no skips) and n_channels reflecting the BW table.
static inline void loraSelectChannelSet(
    const float* scan_freqs, const int8_t* scan_rssi, size_t scan_count,
    float bw_khz,
    LoRaChannelSetSelection* out)
{
    out->n_channels = loraChannelCount(bw_khz);
    for (size_t i = 0; i < LORA_SKIP_MASK_MAX_BYTES; i++) out->skip_mask[i] = 0;

    if (scan_count == 0 || out->n_channels == 0)
    {
        return;
    }

    // (2) Per-channel peak RSSI from the nearest scan grid point.
    int8_t peak[LORA_SKIP_MASK_MAX_BYTES * 8];
    for (uint8_t i = 0; i < out->n_channels; i++)
    {
        const float c = loraChannelMHz(bw_khz, i);
        peak[i] = loraScanRssiAtMHz(scan_freqs, scan_rssi, scan_count, c);
    }

    // (3) Median + threshold.
    int8_t sorted[LORA_SKIP_MASK_MAX_BYTES * 8];
    for (uint8_t i = 0; i < out->n_channels; i++) sorted[i] = peak[i];
    const int8_t median    = loraI8MedianInPlace(sorted, out->n_channels);
    const int    threshold = (int)median + (int)LORA_NOISE_THRESHOLD_DB;

    // (4) Initial mask: channels above threshold.
    uint8_t skip_count = 0;
    for (uint8_t i = 0; i < out->n_channels; i++)
    {
        if ((int)peak[i] > threshold)
        {
            loraSkipMaskSet(out->skip_mask, i);
            skip_count++;
        }
    }

    // (5) FCC floor: keep at least fhss_min channels active.  If the
    // relative rule wants more than that skipped, fall back to "keep
    // the quietest fhss_min" by re-deriving from the sorted peaks.
    const uint8_t fhss_min = loraFhssMinChannels(bw_khz);
    const uint8_t active   = (uint8_t)(out->n_channels - skip_count);
    if (active < fhss_min && fhss_min <= out->n_channels)
    {
        const int8_t cutoff = sorted[fhss_min - 1];
        for (size_t i = 0; i < LORA_SKIP_MASK_MAX_BYTES; i++) out->skip_mask[i] = 0;
        for (uint8_t i = 0; i < out->n_channels; i++)
        {
            if (peak[i] > cutoff) loraSkipMaskSet(out->skip_mask, i);
        }
    }
}

// Which magnetometer chip produced the IIS2MDC-named (0xD1) count stream,
// carried in OutStatusQueryData v6+ so log readers can pick the count scale
// per log instead of assuming the big board's chip:
//   IIS2MDC  — 0.15 µT/LSB (ST datasheet 9.13), big board V8+
//   QMC5883P — 100/3750 µT/LSB at ±8 G (QST Table 2), the V10 (and the
//              retired Beetle V1)
//              via TR_Sensor_Collector's TR_MAG_DRIVER_QMC5883P seam, which
//              swaps the TR_QMC5883P driver into the IIS2MDC-named slot (#1312)
// Logs older than v6 carry no field; readers assume IIS2MDC.
static constexpr uint8_t MAG_TYPE_IIS2MDC  = 0;
static constexpr uint8_t MAG_TYPE_QMC5883P = 1;

// The count→µT scale each MAG_TYPE stands for (#1312).  Firmware's one copy
// of the two numbers: SensorCollector publishes the chip it drives,
// SensorConverter and MagCalibrator take their scale from here, and the OC
// applies the FC's stamp.  Data_Analysis/plot_flight_data_mini.py carries the
// same two values for the log reader.  Double, because the converter has
// always multiplied by a double 0.15 and the IIS2MDC path must stay
// bit-identical; float consumers (the calibrator, the collector) narrow it.
//
// QMC5883P logs written before TR_QMC5883P released its soft reset (#1590
// scale) are not at this scale.  The ±8 G range never took, so the part
// counted at ±30 G (1000 LSB/G): read at 100/3750, their |B| is 3.75x small
// (the Beetle's 13 µT on the bench).  Directions are right.  Nothing in such
// a log marks it, and none of them is a flight.
static constexpr double MAG_UT_PER_LSB_IIS2MDC  = 0.15;              // 1.5 mgauss/LSB
static constexpr double MAG_UT_PER_LSB_QMC5883P = 100.0 / 3750.0;   // 3750 LSB/G at ±8 G
// The MMC5983MA's own stream (MMC5983MA_MSG, not a MAG_TYPE): 18-bit counts
// centered on 2^17, ±8 G full scale.  The converter's scale; the calibrator
// restates these counts at MAG_UT_PER_LSB_IIS2MDC (TR_MagCalibrator/mag_cal_mmc.h).
static constexpr double MAG_UT_PER_COUNT_MMC5983MA = (8.0 * 100.0) / 131072.0;  // 0.006103515625
static constexpr double magTypeUtPerLsb(uint8_t mag_type)
{
    // Unknown → IIS2MDC: the pre-v6 reader convention, and what a zeroed
    // frame decodes as.
    return (mag_type == MAG_TYPE_QMC5883P) ? MAG_UT_PER_LSB_QMC5883P
                                           : MAG_UT_PER_LSB_IIS2MDC;
}

// Each magnetometer's own axes, carried into its NORMALIZED frame: a
// right-handed set with Z out of the top of the package.  The sensor->board
// rotation about +Z (the board header's MAG_ROT_Z_DEG_*) is then the
// placement rotation alone, because a rotation about Z cannot fix either of
// the two things below.
//
//   IIS2MDC  (-1, +1, +1)  ST draws each axis pointing toward its X/Y/Z
//            marking, and on this family (LIS2MDL / IIS2MDC) that gives
//            X x Y = -Z — ST's own words are "frame is left-handed".  With an
//            Rz alone every V8/V9 board vector had board y reversed and the
//            fused heading was the mirror of the true one (#1589).  Negating
//            X leaves (-X, Y, Z) right-handed with Z still out of the top.
//   QMC5883P (+1, -1, -1)  At axis-sign word 0x29 = 0x00, its value after
//            a reset and the one TR_QMC5883P writes, the set is right-handed
//            but Z points INTO the board: on a Beetle bench log the field
//            read pointing up with the board flat (#1590).  Negating Y and Z
//            (a half turn about X) brings Z out of the top.  (The driver used
//            to write the datasheet's 0x06, but that write never took, so
//            every QMC5883P log is at 0x00; see qmc5883p_regs.h.)
//
// SensorConverter::convertIIS2MDCData applies these, the SIL's encoder
// inverts them, and Data_Analysis/plot_flight_data_mini.py and both apps
// carry the same signs for logs.  Raw counts on every wire and in every log
// are untouched chip counts, so the signs apply retroactively.  Unknown →
// IIS2MDC, as for the scale.  axis: 0 = X, 1 = Y, 2 = Z.
static constexpr int8_t magTypeChipSign(uint8_t mag_type, int axis)
{
    return (mag_type == MAG_TYPE_QMC5883P) ? (axis == 0 ? 1 : -1)
                                           : (axis == 0 ? -1 : 1);
}

// Which GNSS receiver the flight computer talks to.  The build chooses it on
// most boards (the u-blox on V7-V8, the LC86G on the Beetle); the V9 and V10
// images find it at boot, because their J1 takes the stock u-blox SAM-M10Q
// carrier, a Septentrio mosaic-G5 harness or TinkerRocket's own gnss-sdr-dev
// receiver board (TR_Sensor_Collector's TR_GNSS_DRIVER_AUTO, gnss_detect.h).
// The FC names it in its FC_IDENTITY push (BoardIdentity.h encodePayload) and
// the OC relays the name to the apps as fc_identity's "fc_gnss", so the pad
// shows which receiver the FC found.
// NONE: no receiver came up (the FC flies GNSS-absent, #557), the FC is in
// rescue mode, or the FC predates this.
static constexpr uint8_t GNSS_TYPE_NONE   = 0;
static constexpr uint8_t GNSS_TYPE_UBLOX  = 1;   // u-blox SAM-M10Q: UBX
static constexpr uint8_t GNSS_TYPE_MOSAIC = 2;   // Septentrio mosaic-G5: SBF
static constexpr uint8_t GNSS_TYPE_LC86G  = 3;   // Quectel LC86G (the Beetle): NMEA and RTCM3
// TinkerRocket's gnss-sdr-dev board: RTCM3 only (MSM7 at up to 100 Hz,
// TinkerRocket's message 4001, ephemerides), logged and not yet navigated on
// (gnssTypeGivesFix).
static constexpr uint8_t GNSS_TYPE_SDR    = 4;
static constexpr uint8_t GNSS_TYPE_PX1105R = 5;  // SkyTraq PX1105R on the V9's or V10's J1 (its own image), or the Beetle's PX100: SkyTraq binary
// #1797: every image knows every name and IMU limit here, whatever receiver
// driver it builds. The PX1105R's were compiled only into the images that
// drive one and the Beetle V2's OC, so the V10 board's OC named the one
// image's PX1105R carrier "none" and offered the apps 8k IMU rates the FC
// flies at 3840 Hz. An FC and an OC must read these alike
// (test_imu_rate_board_parity compares them, built as each side is).
static constexpr uint8_t GNSS_TYPE_LAST_NAMED = GNSS_TYPE_PX1105R;

// The name each type goes by on the wire and on screen ("" for NONE).
constexpr const char* gnssTypeName(uint8_t type)
{
    return type == GNSS_TYPE_UBLOX  ? "u-blox"
         : type == GNSS_TYPE_MOSAIC ? "mosaic-G5"
         : type == GNSS_TYPE_LC86G  ? "LC86G"
         : type == GNSS_TYPE_SDR    ? "gnss-sdr-dev"
         : type == GNSS_TYPE_PX1105R ? "PX1105R"
         : "";
}

// Whether the FC's navigation filter takes this receiver's fixes. The
// gnss-sdr-dev board's stream is logged only, so with it the FC flies
// GNSS-absent (#557) as with no receiver at all.
constexpr bool gnssTypeGivesFix(uint8_t type)
{
    return type == GNSS_TYPE_UBLOX || type == GNSS_TYPE_MOSAIC || type == GNSS_TYPE_LC86G;
}

// gnssTypeName() read back: NONE for an empty name or one this firmware does
// not know (a newer FC's receiver), never a guess.
constexpr uint8_t gnssTypeFromName(const char* name)
{
    if (name == nullptr || name[0] == '\0') return GNSS_TYPE_NONE;
    for (uint8_t t = GNSS_TYPE_UBLOX; t <= GNSS_TYPE_LAST_NAMED; t++)
    {
        const char* a = gnssTypeName(t);
        size_t i = 0;
        while (a[i] != '\0' && a[i] == name[i]) i++;
        if (a[i] == '\0' && name[i] == '\0') return t;
    }
    return GNSS_TYPE_NONE;
}

// Payload sent with OUT_STATUS_QUERY so the OUT processor can configure
// its SensorConverter consistently with the FlightComputer.
typedef struct __attribute__((packed))
{
    uint8_t  ism6_low_g_fs_g;     // e.g. 16
    uint16_t ism6_high_g_fs_g;    // e.g. 256
    uint16_t ism6_gyro_fs_dps;    // e.g. 4000
    int16_t  ism6_rot_z_cdeg;     // centi-deg
    int16_t  mmc_rot_z_cdeg;      // centi-deg
    uint8_t  format_version;      // payload format version
                                  //   2 = has HG bias
                                  //   3 = has board→rocket orientation
                                  //   4 = has IIS2MDC rotation
                                  //   5 = has flight-stabilization-target echo (#435)
                                  //   6 = has mag_type
    int16_t  hg_bias_x_cmss;     // high-g bias X, centi-m/s² (0.01 m/s² units)
    int16_t  hg_bias_y_cmss;     // high-g bias Y, centi-m/s²
    int16_t  hg_bias_z_cmss;     // high-g bias Z, centi-m/s²

    // Board→rocket mounting orientation (format_version >= 3).  The
    // quaternion (scalar-first, ×10000 like NonSensorData) is what the
    // OC actually applies to its SensorConverter — it covers both the
    // 24 discrete codes and a future exact (non-snapped) auto rotation.
    // code/mode (TR_Orientation ORIENT_*) describe it for display/log.
    uint8_t  b2r_code;           // discrete orientation code (0 = +X nose)
    uint8_t  b2r_mode;           // ORIENT_MODE_* (how it was determined)
    int16_t  b2r_q[4];           // board→rocket quaternion ×10000

    // Per-chip IIS2MDC magnetometer rotation (format_version >= 4, #204).
    // New-PCB boards carry the IIS2MDC, whose sensor→board rotation differs
    // from the MMC5983MA's (mmc_rot_z_cdeg).  Consumers must apply THIS to
    // IIS2MDC data — using mmc_rot_z_cdeg gives a 180° (or worse) heading error.
    int16_t  iis2mdc_rot_z_cdeg; // centi-deg

    // Flight-stabilization-target echo (format_version >= 5, #435).  f32 degrees: ulp is
    // ~0.4 m at mid-latitudes — fine for the app's send-verify, NOT for
    // navigation (the FC keeps the f64 originals).  tgt_status describes the
    // CURRENT target; tgt_last_rc the result of the LAST processed cmd 28.
    // They are separate fields so a rejected upload does not erase the
    // display of a still-active previous target.
    float   tgt_lat_deg;   // WGS84 (0 when no cmd-28 geodetic point)
    float   tgt_lon_deg;
    int16_t tgt_alt_m;     // stored/echoed only — station-keep ignores altitude
    uint8_t tgt_seq;       // ++ on EVERY processed cmd 28 (accept or reject)
                           // and on any cmd-65 apply that changes the echo
    uint8_t tgt_status;    // GUID_TGT_*
    uint8_t tgt_last_rc;   // GUID_RC_*

    // Which chip is behind the IIS2MDC-named mag stream (format_version >= 6).
    // MAG_TYPE_* above; keys the count→µT scale in log analysis, where the
    // mini's QMC5883P counts (100/3750 µT/LSB) would otherwise be misread at
    // the IIS2MDC's 0.15 µT/LSB.
    uint8_t mag_type;
} OutStatusQueryData;
static_assert(sizeof(OutStatusQueryData) == 42,
              "OutStatusQueryData must be 42 bytes");

// ### OUT_STATUS_RESPONSE, payload byte 0: the out computer's status bits ###
// Historically a bare 0/1 "ready" byte, and every flight-computer firmware
// reads it as `!= 0` meaning ready. Bit 1 now carries a second fact (#1188,
// #1176 decision 4): this OC session began with the OC raising the FC rail
// from a flight token, not with an operator's power-on. The FC turns that into
// a local LED cue whenever it is on the ground without a restored flight
// (flight_computer/main/boot_cue_policy.h).
//
// The invariant that keeps every older reader correct: the OC NEVER sets bit 1
// without bit 0. outStatusByte() enforces it, so `!= 0` still means exactly
// "ready" on any firmware pairing, and an old FC simply never sees the cue.
static constexpr uint8_t OUT_STATUS_READY_BIT         = 0x01;
static constexpr uint8_t OUT_STATUS_TOKEN_POWERED_BIT = 0x02;
// Bits 2-3 (CENJARS 2026-11-01): what the OC's camera-rail current monitor
// (#850) says, so the FC can tell a RunCam that is running from one that is
// dark without waiting on its UART. Neither GTV RunCam ever answered the
// readiness probe; both were running and recording, and the FC power-cycled
// each twice on the pad because silence was all it could see.
//   CAM_MONITORED — this OC reads the camera rail and the reading is current
//                   (V9/V10). Without it, CAM_DRAWING means nothing.
//   CAM_DRAWING   — the camera rail has drawn running current for the last
//                   half second (out_computer/main/cam_draw_policy.h).
// Never without READY, and DRAWING never without MONITORED.
static constexpr uint8_t OUT_STATUS_CAM_MONITORED_BIT = 0x04;
static constexpr uint8_t OUT_STATUS_CAM_DRAWING_BIT   = 0x08;
// Bit 4 (2026-12-04): the camera rail draws what a GoPro draws while it
// RECORDS (0.59-1.09 A in the logs, against 0.17-0.35 A booted and idle), for
// the last half second. The FC holds its GoPro stop's power-off on it: a
// shutter press is a toggle with no other feedback, so without this a stop
// press that did not take ran straight into the power cut. A
// RunCam records at 0.10-0.32 A and never sets it. Never without DRAWING (so
// never without MONITORED or READY); an older FC never sees it.
static constexpr uint8_t OUT_STATUS_CAM_REC_DRAW_BIT  = 0x10;

// The longest the OC holds a power-off or an OTA reboot for the FC to close
// the camera's file. Either one drops the FC rail, which is a hard power cut to
// the camera. Shared so the two ends cannot drift: the FC static_asserts that
// its longest GoPro stop (gopro_close_policy.h worstCaseMs, about 38 s) and its
// RunCam stop fit inside, with room for the command's trip to the FC.
static constexpr uint32_t CAMERA_CLOSE_WAIT_MS = 42000;

// Payload width of OUT_STATUS_RESPONSE: [status byte][pending cmd][serve epoch].
//
// This exists because the two ends drifted once and the link died silently.
// #1137 item 4 grew the OC's payload from 2 to 3 to carry the serving epoch,
// but the FC's receive buffer stayed 2 — and unpackMessage refuses a payload
// wider than the destination, so EVERY status read failed to unpack. The FC
// then saw no served command at all: no config, no calibration, no sim start,
// no OTA, while telemetry and BLE looked perfectly healthy because those do
// not travel this way. Both ends now size their buffers from this constant, so
// widening the payload cannot leave one side behind again.
static constexpr size_t OUT_STATUS_PAYLOAD_BYTES = 3;

// On-wire width of that frame: [SOF 4][type 1][len 1][payload][CRC 2].
//
// unpackMessage() demands an EXACT length match (frame_len != expected_len ->
// reject), so a reader that hardcodes the old width rejects every frame after
// the payload grows — which is precisely how the 2->3 byte change killed the
// link. The config frame the OC appends starts at this offset too, so a stale
// literal here silently misaligns that read as well.
static constexpr size_t OUT_STATUS_FRAME_BYTES = 4 + 1 + 1 + OUT_STATUS_PAYLOAD_BYTES + 2;
static inline uint8_t outStatusByte(bool ready, bool token_powered,
                                    bool cam_monitored = false,
                                    bool cam_drawing = false,
                                    bool cam_rec_draw = false)
{
    if (!ready) return 0;
    const bool drawing = cam_monitored && cam_drawing;
    return (uint8_t)(OUT_STATUS_READY_BIT |
                     (token_powered ? OUT_STATUS_TOKEN_POWERED_BIT : 0) |
                     (cam_monitored ? OUT_STATUS_CAM_MONITORED_BIT : 0) |
                     (drawing ? OUT_STATUS_CAM_DRAWING_BIT : 0) |
                     ((drawing && cam_rec_draw) ? OUT_STATUS_CAM_REC_DRAW_BIT : 0));
}

// ### Data Structures ###
// Packed and unpacked data structures for each type ---

typedef struct __attribute__((packed))
{
    uint32_t time_us;

    uint16_t year;
    uint8_t  month;
    uint8_t  day;

    uint8_t  hour;
    uint8_t  minute;
    uint8_t  second;
    uint16_t milli_second;

    uint8_t  fix_mode;     // 0..5 (no fix → time only)
    uint8_t  num_sats;     // 0..255
    uint8_t  pdop_x10;     // PDOP * 10

    int32_t  lat_e7;       // deg * 1e7
    int32_t  lon_e7;       // deg * 1e7
    int32_t  alt_mm;       // mm

    int32_t  vel_e_mmps;   // mm/s
    int32_t  vel_n_mmps;
    int32_t  vel_u_mmps;

    uint8_t  h_acc_m;      // horizontal accuracy (m)
    uint8_t  v_acc_m;      // vertical accuracy (m)

} GNSSData;

static_assert(sizeof(GNSSData) == 42, 
              "GNSSData must be 42 bytes");

// --- GNSS ---
typedef struct 
{
    uint32_t time_us;
    uint16_t year;
    uint8_t month;
    uint8_t day; 
    uint8_t hour;
    uint8_t minute; 
    uint8_t second;
    uint16_t milli_second;
    uint8_t fix_mode; // 0: No Fix, 1: Dead Reckoning, 2: 2D Fix, 3: 3D Fix, 4:GNSS + Dead Reckoning, 5: Time Only
    uint8_t num_sats;
    float pdop;
    double lat; // deg
    double lon; // deg
    double alt; // m
    double vel_e; // m/s
    double vel_n; // m/s
    double vel_u; // m/s
    float horizontal_accuracy; // m
    float vertical_accuracy; // m
} GNSSDataSI;

// --- GNSS per-satellite report (UBX-NAV-SAT), one record per navigation epoch ---
// Logged beside GNSSData at the same rate (GNSS_SAT_MSG).  The fix summary
// says HOW MANY satellites the solution used; this says WHICH ones the
// receiver holds, how strong each is and where it sits in the sky.  That is
// the difference between "channels dropped" and "position withheld" when a
// fix goes away, and it is the only way to ask whether a boost-phase dropout
// is elevation-shaped (Doppler rate goes as a*sin(elevation): ~693 Hz/s toward
// zenith against ~60 Hz/s at the horizon on a 13.5 g burn).  Same field set
// the SDR bench diagnostic prints (gnss:sv:cno:used:elev) plus the tracking
// quality indicator, azimuth and health, so a flight log converts into the
// rig's UBX capture format and the bench analysis runs on real flights
// unchanged (cocom_flightlog.py, in the private gnss/ submodule).
//
// Variable length on the wire: GNSS_SAT_HEADER_BYTES + 6 * num_blocks.  The
// receiver's table can exceed GNSS_SAT_MAX_BLOCKS because it lists satellites
// it is merely searching for (cno 0); gnssSatSelect() keeps tracked entries
// first, so truncation, when it happens, drops only entries with no signal.
// The mini's LC86G has no NAV-SAT: it fills this record from NMEA GSV about
// once a second instead of every epoch, highest satellites first, with flags
// always 0 (see Lc86Parser::takeSat).
typedef struct __attribute__((packed))
{
    uint8_t gnss_id;    // UBX gnssId: 0 GPS, 1 SBAS, 2 Galileo, 3 BeiDou, 5 QZSS, 6 GLONASS, 7 NavIC
    uint8_t sv_id;      // satellite number within that constellation
    uint8_t cno_dbhz;   // C/N0, dB-Hz; 0 = no signal
    int8_t  elev_deg;   // elevation, -90..+90 deg (negative = below the horizon)
    uint8_t azim_2deg;  // azimuth / 2, 0..179 (2 deg steps)
    uint8_t flags;      // GNSS_SAT_F_* below
} GNSSSatBlock;

// GNSSSatBlock.flags.  Quality is the NAV-SAT qualityInd: 0 no signal,
// 1 searching, 2 acquired, 3 detected but unusable, 4 code locked, 5-7 code
// AND carrier locked.  A loop under Doppler-rate stress drops from 5-7 to 4
// before the satellite leaves the table, which is why it is worth a field.
static constexpr uint8_t GNSS_SAT_F_USED         = 1u << 0;   // used in this epoch's solution
static constexpr uint8_t GNSS_SAT_F_QUAL_SHIFT   = 1;         // bits 1-3: qualityInd
static constexpr uint8_t GNSS_SAT_F_QUAL_MASK    = 0x07u << 1;
static constexpr uint8_t GNSS_SAT_F_HEALTH_SHIFT = 4;         // bits 4-5: 0 unknown, 1 healthy, 2 unhealthy
static constexpr uint8_t GNSS_SAT_F_HEALTH_MASK  = 0x03u << 4;
static constexpr uint8_t GNSS_SAT_F_EPH          = 1u << 6;   // ephemeris available for this SV
static constexpr uint8_t GNSS_SAT_F_ALM          = 1u << 7;   // almanac available for this SV

static inline uint8_t gnssSatFlags(bool used, uint8_t quality, uint8_t health,
                                   bool eph, bool alm)
{
    return (uint8_t)((used ? GNSS_SAT_F_USED : 0)
                   | ((quality & 0x07u) << GNSS_SAT_F_QUAL_SHIFT)
                   | ((health  & 0x03u) << GNSS_SAT_F_HEALTH_SHIFT)
                   | (eph ? GNSS_SAT_F_EPH : 0)
                   | (alm ? GNSS_SAT_F_ALM : 0));
}

// 32 blocks: 26-27 tracked satellites is the most any flight has shown on a
// good sky, and 10 + 6*32 = 202 bytes fits one I2S frame beside the 224-byte
// snapshot that sizes MAX_PAYLOAD.
static constexpr uint8_t GNSS_SAT_MAX_BLOCKS = 32;

typedef struct __attribute__((packed))
{
    uint32_t time_us;     // FC clock at parse — same clock as GNSSData.time_us
    uint32_t itow_ms;     // GPS time of week of the epoch: pairs this record with
                          // the GNSSData (NAV-PVT) of the same epoch exactly
    uint8_t  num_svs;     // entries in the receiver's table this epoch
    uint8_t  num_blocks;  // entries that follow; < num_svs only when truncated
    GNSSSatBlock sat[GNSS_SAT_MAX_BLOCKS];
} GNSSSatData;

static constexpr size_t GNSS_SAT_HEADER_BYTES = 10;

/// Bytes a GNSSSatData occupies on the wire when it carries `num_blocks`
/// entries.  Senders MUST use this, not sizeof: an epoch with 12 satellites
/// is 82 bytes, not 202.
static inline size_t gnssSatWireSize(uint8_t num_blocks)
{
    const uint8_t n = num_blocks > GNSS_SAT_MAX_BLOCKS ? GNSS_SAT_MAX_BLOCKS
                                                       : num_blocks;
    return GNSS_SAT_HEADER_BYTES + (size_t)n * sizeof(GNSSSatBlock);
}

/// Fill out.sat[] from `n` candidate blocks: every entry with a signal
/// (cno > 0) first, in receiver order, then the rest, until
/// GNSS_SAT_MAX_BLOCKS is reached.  out.num_svs = n, out.num_blocks = kept.
/// Does not touch out.time_us / out.itow_ms.  Pure, host-tested.
static inline void gnssSatSelect(const GNSSSatBlock* all, uint8_t n, GNSSSatData& out)
{
    uint8_t kept = 0;
    for (int pass = 0; pass < 2 && kept < GNSS_SAT_MAX_BLOCKS; pass++)
    {
        for (uint16_t i = 0; i < n && kept < GNSS_SAT_MAX_BLOCKS; i++)
        {
            const bool tracked = all[i].cno_dbhz > 0;
            if ((pass == 0) == tracked)
                out.sat[kept++] = all[i];
        }
    }
    out.num_svs    = n;
    out.num_blocks = kept;
}

// Elevation and azimuth a record cannot give: a raw receiver's satellite
// before its ephemeris, or before a receiver position to see it from
// (gnss_sat_from_raw.h). Outside every real value (-90..90, 0..179).
static constexpr int8_t  GNSS_SAT_ELEV_UNKNOWN = -128;
static constexpr uint8_t GNSS_SAT_AZIM_UNKNOWN = 0xFF;

// --- The per-satellite record, to the app ---
// The out computer forwards GNSS_SAT_MSG to the app on file-ops behind 0xD3,
// at most once a second: the record's header, then only its entries with a
// signal, as many as the link's packet holds (gnssSatForApp). The app's GNSS
// page draws each satellite's C/N0 from it. An app that predates 0xD3 drops
// it, as it drops any file-ops marker it does not know.
//
// Who fills the record: the u-blox driver at every epoch (NAV-SAT) and the
// LC86G from GSV, both logged in flight too; the PX1105R, the mosaic-G5 and
// the gnss-sdr-dev board from their raw epochs, once a second and never in
// flight (gnss_sat_from_raw.h), so the guided-coast I2S budget never sees it.
//
// The raw receivers track two bands, and the page shows them apart: their
// GNSS_SAT_MSG holds the L1 band's signals (GPS L1, Galileo E1, BeiDou B1,
// GLONASS L1, QZSS L1) and GNSS_SAT_L5_MSG, the same layout, the L5 band's
// (GPS and QZSS L5, Galileo E5a, BeiDou B2a), which goes to the app behind
// 0xD4 the same way. A u-blox or LC86G record, one entry a satellite, comes
// behind 0xD3 alone.
static constexpr uint8_t  GNSS_SAT_APP_MARKER    = 0xD3;
static constexpr uint8_t  GNSS_SAT_L5_APP_MARKER = 0xD4;
static constexpr uint32_t GNSS_SAT_APP_PERIOD_MS = 1000;

/// A GNSS_SAT_MSG payload as the app gets it, into `out` (at most `cap`
/// bytes): the header, then the entries with a signal (cno > 0) in the
/// record's order, as many as fit. num_blocks becomes the entries kept;
/// num_svs stays the receiver's. 0 when the payload is not a whole record or
/// `cap` cannot hold the header. Pure, host-tested.
static inline size_t gnssSatForApp(const uint8_t* payload, size_t len, uint8_t* out, size_t cap)
{
    if (payload == nullptr || out == nullptr) return 0;
    if (len < GNSS_SAT_HEADER_BYTES || cap < GNSS_SAT_HEADER_BYTES) return 0;
    const uint8_t blocks = payload[offsetof(GNSSSatData, num_blocks)];
    if (blocks > GNSS_SAT_MAX_BLOCKS || len < gnssSatWireSize(blocks)) return 0;
    for (size_t i = 0; i < GNSS_SAT_HEADER_BYTES; i++) out[i] = payload[i];
    size_t at = GNSS_SAT_HEADER_BYTES;
    uint8_t kept = 0;
    for (uint8_t i = 0; i < blocks; i++)
    {
        const uint8_t* b = payload + GNSS_SAT_HEADER_BYTES + (size_t)i * sizeof(GNSSSatBlock);
        if (b[offsetof(GNSSSatBlock, cno_dbhz)] == 0) continue;
        if (at + sizeof(GNSSSatBlock) > cap) break;
        for (size_t k = 0; k < sizeof(GNSSSatBlock); k++) out[at + k] = b[k];
        at += sizeof(GNSSSatBlock);
        kept++;
    }
    out[offsetof(GNSSSatData, num_blocks)] = kept;
    return at;
}

// --- What the receiver tracks, in one word ---
// The fix summary's num_sats is the satellites IN THE FIX: 0 until the first
// fix, so a receiver tracking seven satellites, the strongest at 42 dB-Hz, and
// one that hears nothing read the same in the apps. This word says what it
// tracks, fix or no fix: the satellites with a signal above 0 dB-Hz in its
// low byte, the strongest of those signals' C/N0 (dB-Hz) in its high byte.
// The flight computer sends it in FC_STATUS_MSG (v5's gnss_tracked and
// gnss_cn0_max, the word's two bytes in that order); the out computer sends
// it to the apps as "gt" while the receiver has no fix (gnssTrackForApps).
//
// GNSS_TRACK_UNKNOWN: the receiver's driver gives no count (the mosaic-G5 and
// the gnss-sdr-dev board, whose per-satellite C/N0 is in their logged frames),
// its last one is too old, or an image from before v5. A count never reads as
// 255 satellites (GNSS_TRACK_SATS_MAX), so no real word is the unknown one.
static constexpr uint16_t GNSS_TRACK_UNKNOWN  = 0xFFFFu;
static constexpr uint8_t  GNSS_TRACK_SATS_MAX = 254;

static inline uint16_t gnssTrackWord(unsigned sats, unsigned cn0_max_dbhz)
{
    const unsigned s = sats > GNSS_TRACK_SATS_MAX ? GNSS_TRACK_SATS_MAX : sats;
    const unsigned c = cn0_max_dbhz > 255u ? 255u : cn0_max_dbhz;
    return (uint16_t)(s | (c << 8));
}
static inline bool    gnssTrackKnown(uint16_t word) { return (word & 0xFFu) != 0xFFu; }
static inline uint8_t gnssTrackSats(uint16_t word)  { return (uint8_t)(word & 0xFFu); }
static inline uint8_t gnssTrackCn0(uint16_t word)   { return (uint8_t)(word >> 8); }

/// The word of a per-satellite report (GNSSSatData: a u-blox's NAV-SAT): its
/// satellites with a signal, each counted once however many entries it has,
/// and the strongest entry. The report carries GNSS_SAT_MAX_BLOCKS entries at
/// most, those with a signal first (gnssSatSelect), so the count is whole up
/// to that many. Pure, host-tested.
static inline uint16_t gnssSatTrackWord(const GNSSSatData& sat)
{
    const uint8_t n = sat.num_blocks > GNSS_SAT_MAX_BLOCKS ? GNSS_SAT_MAX_BLOCKS : sat.num_blocks;
    unsigned sats = 0, cn0 = 0;
    for (uint8_t i = 0; i < n; i++)
    {
        const GNSSSatBlock& b = sat.sat[i];
        if (b.cno_dbhz == 0) continue;
        if (b.cno_dbhz > cn0) cn0 = b.cno_dbhz;
        bool seen = false;
        for (uint8_t k = 0; k < i && !seen; k++)
            seen = sat.sat[k].cno_dbhz > 0 && sat.sat[k].gnss_id == b.gnss_id && sat.sat[k].sv_id == b.sv_id;
        if (!seen) sats++;
    }
    return gnssTrackWord(sats, cn0);
}

/// Whether a fix record's fix_mode is a position fix: 2-D, 3-D, or GNSS with
/// dead reckoning (2, 3, 4). No fix (0), a prediction or dead reckoning alone
/// (1) and a u-blox's time-only fix (5) are none: the record's count of
/// satellites in the fix then says nothing of what the receiver hears.
static inline bool gnssTrackHaveFix(uint8_t fix_mode) { return fix_mode >= 2u && fix_mode <= 4u; }

/// What the out computer sends the apps as "gt": the flight computer's word
/// while the receiver has no fix, nothing (GNSS_TRACK_UNKNOWN: the key is left
/// out) once it has one. With a fix the count of satellites in it says the
/// receiver hears, and that frame has no room: a V10's READY frame with a fix
/// is whole by 3 B (test_telemetry_json_packer). Pure, host-tested.
static inline uint16_t gnssTrackForApps(uint16_t word, bool have_fix)
{
    return (have_fix || !gnssTrackKnown(word)) ? GNSS_TRACK_UNKNOWN : word;
}

// --- Power Data ---
// GROWS BY APPENDING. Readers must dispatch on the payload length, not assume
// the current size — see MSG_EXPECTED_LEN in Data_Analysis/plot_flight_data*.py,
// whose tuple form exists for exactly this ("wire structs grow by appending
// version-gated fields"). v1 logs are 10 B and stay readable forever.
typedef struct __attribute__((packed))
{
    uint32_t time_us;
    uint16_t voltage_raw; // (V / 10.0) * 65535        → 0..10 V
    int16_t  current_raw; // (mA / 10000.0) * 32767   → -10000..+10000 mA
    int16_t  soc_raw;     // (soc + 25) * (32767/150) → -25..+125 %; negative = no percentage (BatteryType.h):
                          // -1 a LiFePO4 pack, -2 the same on a board that does not start on one

    // --- v2 (#850): high-side-switch load currents, milliamps, OC-measured ---
    // Straight mA, NOT a scaled raw — one encoding shared by both channels so
    // firmware, iOS and Android cannot drift apart on a per-channel scale
    // factor. uint16 spans 0-65.5 A; the real ceiling is the ADC front end
    // (~5 A camera, ~10 A servo at ADC_ATTEN_DB_0), both ~3.3x design current.
    //
    // ACCURACY: the TPS22811 GIMON is 95.3 uA/A typical but 82.9-107.6 over
    // temperature, so absolute readings carry about +/-13% (+/-194 mA at the
    // camera's 1.5 A design point, +/-387 mA at the servo's 3 A) until the
    // board is calibrated against a known load. That error is a stable GAIN
    // term, not noise — relative movement is faithful, which is what spotting
    // a stalled servo actually needs. Resolution floor is the ADC, 1.22 mA
    // (camera, R85 = 2k) and 2.43 mA (servo, R88 = 1k).
    //
    // 0 on any board without the monitors fitted: V7/V8 rocket-computers and
    // the mini, whose board headers set CAM_IMON_GPIO / SERVO_IMON_GPIO to -1.
    uint16_t cam_ma;
    uint16_t servo_ma;

} POWERData;

static_assert(sizeof(POWERData) == 14,
              "POWERData must be 14 bytes (v2, #850: +cam_ma +servo_ma)");

// Payload length of the pre-#850 frame. Kept so decoders can accept both.
static constexpr size_t SIZE_OF_POWER_DATA_V1 = 10;

typedef struct
{
    uint32_t time_us;
    float voltage;
    float current;
    float soc;
    float cam_current;    // A; NaN when the board has no monitor (#850)
    float servo_current;  // A; NaN when the board has no monitor (#850)
} POWERDataSI;

// --- BMP585 Pressure and Temperature Data ---
typedef struct __attribute__((packed))
{
    uint32_t time_us;   // micros()
    int32_t  temp_q16;  // degC * 65536
    uint32_t press_q6;  // Pa * 64
} BMP585Data;
static_assert(sizeof(BMP585Data) == 12, 
              "BMP585Data must be 12 bytes");

typedef struct 
{
    uint32_t time_us;
    float pressure;
    float temperature;
} BMP585DataSI;

// #260 / #1149 item 2: the band a BMP585 pressure sample must fall in to be
// trusted at all. Wide on purpose — it only has to exclude a dead or
// SPI-corrupted read, not bound real flight pressure; because the bounds are
// finite the same comparison also rejects NaN and +/-Inf, which fail every
// finite compare. Downstream trust gates (kinematics, scorecard) use a tighter
// 25-125 kPa window.
//
// Shared because BOTH ends need it and they drifted: the flight computer
// range-checked the sample before letting it touch its own altitude math but
// still transmitted the raw frame, and the out computer's
// updateDerivedAltitudeFromBMP() gated only on `p <= 0`. One corrupted frame
// therefore poisoned the OC's ground baseline, pressure_alt and max_alt — the
// last of which is latched, so it never recovered — and those are what the
// LoRa builder and the BLE telemetry report.
static constexpr float BMP_PRESSURE_MIN_PA = 1000.0f;
static constexpr float BMP_PRESSURE_MAX_PA = 120000.0f;

// --- ISM6HG256 IMU Data ---
typedef struct __attribute__((packed))
{
    int16_t x;
    int16_t y;
    int16_t z;
} Vec3i16;
static_assert(sizeof(Vec3i16) == 6, 
              "Vec3i16 must be 6 bytes");

typedef struct __attribute__((packed))
{
    uint32_t time_us;     // micros()

    Vec3i16 acc_low_raw;  // low-G accel raw counts
    Vec3i16 acc_high_raw; // high-G accel raw counts
    Vec3i16 gyro_raw;     // gyro raw counts

} ISM6HG256Data;

static_assert(sizeof(ISM6HG256Data) == 22,
              "ISM6HG256Data must be 22 bytes");

typedef struct 
{
    uint32_t time_us;
    double low_g_acc_x;
    double low_g_acc_y;
    double low_g_acc_z;
    double high_g_acc_x;
    double high_g_acc_y;
    double high_g_acc_z;
    double gyro_x;
    double gyro_y;
    double gyro_z;
} ISM6HG256DataSI;

// --- ISM6HG256 die temperature (IMU_TEMP_MSG 0x9C, 1 Hz) ---
// The gyro's bias and scale both move with the die's temperature, so a
// calibration against it, or a flight replayed against one, needs it beside
// the IMU's counts.  Raw, as the chip gives it (OUT_TEMP): 256 LSB per degC,
// 0 at 25 degC, so degC = 25 + temp_raw / 256.
typedef struct __attribute__((packed))
{
    uint32_t time_us;    // micros() just before the read: the IMU stream's clock
    int16_t  temp_raw;   // OUT_TEMP, 256 LSB/degC, 0 = 25 degC
} Ism6TempData;
static_assert(sizeof(Ism6TempData) == 6,
              "Ism6TempData must be 6 bytes");

// --- Magnetometer Data ---
typedef struct __attribute__((packed))
{
    uint32_t time_us;// micros()
    uint32_t mag_x;  // Raw counts
    uint32_t mag_y;
    uint32_t mag_z;

} MMC5983MAData;

static_assert(sizeof(MMC5983MAData) == 16, 
              "MMC5983MAData must be 16 bytes");

typedef struct
{
    uint32_t time_us;
    double mag_x_uT; // Micro Tesla
    double mag_y_uT;
    double mag_z_uT;
} MMC5983MADataSI;

// --- IIS2MDC Magnetometer Data (new PCB rev) ---
// Raw int16 per axis at 0.15 µT/LSB (datasheet 9.13). Scaling and frame
// rotation handled by TR_Sensor_Data_Converter (Stage 2 follow-up).
typedef struct __attribute__((packed))
{
    uint32_t time_us;   // micros()
    int16_t  mag_x;     // Raw counts (signed 16-bit)
    int16_t  mag_y;
    int16_t  mag_z;
} IIS2MDCData;

static_assert(sizeof(IIS2MDCData) == 10,
              "IIS2MDCData must be 10 bytes");

typedef struct
{
    uint32_t time_us;
    double mag_x_uT;
    double mag_y_uT;
    double mag_z_uT;
} IIS2MDCDataSI;

// --- Magnetometer hard-iron calibration status (#96) ---
// Single fixed-size frame carrying either live progress, final fit (review),
// applied (post-NVS-save), aborted, or idle.  FC→OC over I2S, and OC
// forwards verbatim to the iOS app over BLE on the file_ops characteristic
// with a 0xCA discriminator byte prepended.  Sized small so the OC→BLE
// notification stays well under MTU regardless of negotiated value.
//
// Field encoding:
//   offset_*       — raw IIS2MDC LSB units, signed 16-bit, 0.15 µT/LSB.
//                    On the MMC5983MA path these are the centered-counts
//                    offset (caller multiplies by UT_PER_COUNT for µT).
//   *_uT_x10       — magnitude in tenths of µT (range 0..6553.5 µT, ~130×
//                    Earth's field — plenty of headroom over the 50 µT
//                    nominal and the 1640 µT residual seen on the new PCB).
//   reject_code    — only meaningful when sub_type == REVIEW. 0 = fit
//                    passes the R-band gate AND has sufficient coverage —
//                    iOS shows "Accept".  Non-zero codes describe why iOS
//                    should show "Retry".
enum MagCalSubType : uint8_t {
    MAG_CAL_SUB_IDLE      = 0,
    MAG_CAL_SUB_SAMPLING  = 1,
    MAG_CAL_SUB_REVIEW    = 2,
    MAG_CAL_SUB_APPLIED   = 3,
    MAG_CAL_SUB_ABORTED   = 4,
    // #206 post-accept verification pass — the chip's OFFSET regs are
    // programmed with the newly-accepted cal but NVS is not yet written.
    // The FC samples mag for ~5 s while the user rotates the rocket, and
    // confirms the corrected |B| stays inside a tight band before
    // persisting.  On verify-fail the OFFSET regs are restored and the
    // calibrator falls back to REVIEW with MAG_CAL_REJECT_VERIFY_FAILED
    // so the user can retry.
    MAG_CAL_SUB_VERIFYING = 5
};

enum MagCalRejectCode : uint8_t {
    MAG_CAL_OK                    = 0,
    MAG_CAL_REJECT_R_TOO_LOW      = 1,  // fitted R < 20 µT
    MAG_CAL_REJECT_R_TOO_HIGH     = 2,  // fitted R > 80 µT
    MAG_CAL_REJECT_HIGH_RESIDUAL  = 3,  // RMS residual > threshold (poor sphere fit)
    MAG_CAL_REJECT_LOW_COVERAGE   = 4,  // < min populated wedges
    // #206: post-accept verification pass failed.  Originally a single
    // code; split into sub-codes so the iOS UI can show the actual gate
    // that failed (the previous "Verify failed — corrected |B| reached
    // X µT" message was misleading when the gate that failed was
    // coverage or sample-count rather than |B| magnitude — observed by
    // user 2026-05-26).  In all cases inst_field_uT_x10 in the same
    // frame carries the worst observed |B| (most-extreme for the
    // _TOO_HIGH/LOW/RANGE cases, last-observed for the COUNT cases).
    MAG_CAL_REJECT_VERIFY_FAILED          = 5,  // legacy / kept for back-compat
    MAG_CAL_REJECT_VERIFY_TOO_HIGH        = 6,  // verify |B| max > VERIFY_MAX_UT
    MAG_CAL_REJECT_VERIFY_TOO_LOW         = 7,  // verify |B| min < VERIFY_MIN_UT
    MAG_CAL_REJECT_VERIFY_RANGE_WIDE      = 8,  // max - min > VERIFY_RANGE_UT
    MAG_CAL_REJECT_VERIFY_LOW_COVERAGE    = 9,  // < VERIFY_MIN_COVERAGE_BINS wedges during verify
    MAG_CAL_REJECT_VERIFY_FEW_SAMPLES     = 10  // < VERIFY_MIN_SAMPLES samples accumulated
};

typedef struct __attribute__((packed))
{
    uint32_t time_us;
    uint8_t  sub_type;            // MagCalSubType
    uint8_t  coverage_bins;       // 0..32 populated wedges (truncated-icosahedron tessellation, see #148; == popcount(coverage_mask))
    uint16_t sample_count;        // total samples accumulated this run
    uint16_t inst_field_uT_x10;   // |B| of the most recent sample × 10
    int16_t  offset_x;            // fitted hard-iron offset (raw LSB units), or 0 if no fit
    int16_t  offset_y;
    int16_t  offset_z;
    uint16_t field_R_uT_x10;      // fitted Earth-field magnitude × 10, or 0 if no fit
    uint16_t residual_uT_x10;     // fit RMS residual × 10
    uint8_t  reject_code;         // MagCalRejectCode (only valid in REVIEW)
    uint8_t  _pad;
    // Bitmap of populated wedges (bit i = wedge i, see directionWedge()
    // in TR_MagCalibrator).  Drives the iOS UI's 3D sphere visualization
    // — cells fill with semi-transparent green as the rocket rotates
    // through each orientation.  Bits 0–31 map 1:1 to the 32 cells of
    // the truncated-icosahedron tessellation (12 pentagonal cells at
    // icosahedron vertices, indices 0–11; 20 hexagonal cells at face
    // centroids, indices 12–31).  See #148 for the switch from the
    // older 3³-1 = 26 cube-aligned scheme.
    uint32_t coverage_mask;
    // Live raw mag vector (last sample), in IIS2MDC LSB units
    // (0.15 µT/LSB).  Lets iOS render real-time direction feedback so
    // the user can see which body axis is currently dominant and
    // adjust the orientation — without this they're guessing whether
    // the rocket is "really" pointing up.
    int16_t  inst_x_lsb;
    int16_t  inst_y_lsb;
    int16_t  inst_z_lsb;
    // #148 — partial-coverage mask.  Bit i is set when wedge i has
    // accumulated 1..(MAG_CAL_MIN_SAMPLES_PER_WEDGE - 1) samples and
    // NOT yet been promoted into coverage_mask.  Lets iOS render a
    // 3-state cell: untouched / in-progress (this mask) / captured
    // (coverage_mask).  coverage_mask and partial_mask are disjoint
    // — a wedge graduates from partial → captured once enough samples
    // accumulate.  Wire-format extension (frame goes 32 → 36 bytes);
    // old iOS builds that decode the 32-byte tail still work — they
    // just don't get the new field and stay on 2-state visualisation.
    uint32_t partial_mask;
} MagCalStatusData;
static_assert(sizeof(MagCalStatusData) == 36,
              "MagCalStatusData must be 36 bytes");

// 14-byte payload for MAG_CAL_APPLY_MSG (issue #132).  Carries the hard-iron
// offsets in the calibrator's counts (the status frame's: IIS2MDC LSB, a
// QMC5883P's own, or an MMC5983MA board's restated at 0.15 µT, mag_cal_mmc.h)
// plus the R / residual diagnostics so NVS state is bit-identical to what
// cmd 52 writes after a fresh cal — re-boot path is the same regardless of
// whether cal came from the sphere fit or an app push.  No soft-iron.  The app
// pushes it at every connect; the FC takes it only when it has none (#2157).
typedef struct __attribute__((packed))
{
    int16_t cx;        // raw IIS2MDC LSB
    int16_t cy;
    int16_t cz;
    float   R_uT;      // fitted field magnitude when the cal was originally accepted
    float   res_uT;    // fit RMS residual when the cal was originally accepted
} MagCalApplyData;
static_assert(sizeof(MagCalApplyData) == 14,
              "MagCalApplyData must be 14 bytes");

// FC boot progress (FC→OC over I2C, during setup_fc only).
//
// Why this exists as its own message rather than riding sensor_health: the FC
// spends ~10 s in setup_fc() before loop_fc() ever runs, and NonSensorData —
// which carries sensor_health — is not transmitted until then (FC main.cpp
// enqueueI2STx(NON_SENSOR_MSG, ...)).  For that whole window the OC's
// latest_non_sensor is still zeroed, and rocket_state == 0 == INITIALIZATION,
// so the app cannot tell "flight computer off", "flight computer booting" and
// "flight computer in the INITIALIZATION state" apart — all three render as
// INIT.  The I2C master link is up early in setup_fc (well before sensor and
// servo bring-up), so every slow step after it can report itself.
//
// `degraded` is a bitmask, not a step: a step that completed but degraded sets
// its bit and boot CONTINUES, so the operator sees "GNSS: no fix yet" while the
// sequence moves on rather than only learning at the end.  Bits persist for the
// rest of the boot.
typedef struct __attribute__((packed))
{
    uint8_t  step;        // FcBootStep — the step now STARTING
    uint8_t  degraded;    // FCB_DEG_* bitmask of steps that completed degraded
    uint16_t elapsed_ms;  // ms since FC reset, so the app can show a stall
} FcBootStatusData;
static_assert(sizeof(FcBootStatusData) == 4,
              "FcBootStatusData must be 4 bytes");

// ── FcStatusData (FC_STATUS_MSG 0x92, ~5 Hz) ────────────────────────────────
// #1154 item 4.  The FC's own truth about hardware the OC can otherwise only
// REQUEST.  The out computer tracks the camera as camera_recording_requested:
// what it last asked for.  The FC can drop the camera by itself — a sim reset,
// a camera-type change, or a start serviced with no type all run
// cameraAbortAndPowerOff() — and nothing told the OC.  Its belief stayed true,
// the app kept rendering "recording", and because the next press computes
// want_on = !camera_recording_requested, that press resolved to "turn off" an
// already-off camera and did nothing the operator could see.
//
// A periodic frame rather than a one-shot event on abort: a repeated truth is
// self-healing, so a dropped frame costs 200 ms of staleness instead of a
// permanently wrong belief.  5 Hz because this changes a few times per flight
// — see the FC_STATUS_MSG comment for why NonSensorData's 500 Hz was not an
// option.
//
// `flags` is a byte rather than a bool so the next FC-truth signal is free.
//
// v2 (#1409) appends `scap_mv`: the hold-up supercap voltage on the boards
// whose sense line lands on the FLIGHT computer (the Tinker-Mantis V10 and
// V11: V_SCAP_ADC is P4 GPIO17). On the mini the out computer reads the cap
// itself (#1166); here the out computer runs the same verdict on this field.
// Read once a second by the FC and repeated in every frame until the next
// read; 2 bytes at 5 Hz, inside the I2S budget (test_i2s_link_budget). A v1
// frame (5 bytes, an FC image from before #1409) is still a valid frame:
// the out computer takes the flags and has no V_SCAP from it, and the
// decoders accept both lengths (FC_STATUS_V1_SIZE).
//
// v3 (#1800) appends the flight computer's own log losses, each a count since
// its boot: the records enqueueI2STx() found the I2S queue full for (or too
// long for it), the records the I2S sender took off the queue and failed to
// write, the frames the GNSS receiver's driver lost before they reached the
// flight loop (its log ring full, a frame too long or cut short), and the
// raw-GNSS filter task's records the queue refused (some of the first). They
// were counted only on the console, so a hole across every stream in a log
// looked like a sensor stall, and a lost one-record GNSS frame left no trace
// at all. Counts, not events: a dropped status frame loses nothing, the next
// one carries them. 16 bytes at 5 Hz (test_i2s_link_budget). v1 and v2 frames
// stay valid: no counts.
//
// v4 appends `gnss_imu_why`: why the GNSS IMU dot (flags bits 3-4) is not
// SH_OK, one FCS_GNSS_IMU_WHY_* code (below), 0 with SH_OK or SH_NA. 1 byte
// at 5 Hz. v1-v3 frames stay valid: no reason (the apps show the colour's own
// line).
//
// v5 appends what the receiver tracks, fix or no fix: `gnss_tracked`, its
// satellites with a signal above 0 dB-Hz, and `gnss_cn0_max`, the strongest of
// those signals (dB-Hz). Together the two bytes are the word gnssTrackWord
// makes (GNSS_TRACK_UNKNOWN, both 255: the receiver's driver gives no count,
// or its last is too old). The fix's own count is 0 until the first fix, so
// without these a receiver that tracks and one that hears nothing read the
// same in the apps; the out computer sends them as "gt" while there is no
// fix. 2 bytes at 5 Hz. v1-v4 frames stay valid: no count.
//
// v6 appends the barometer's restarts, counts since boot: `baro_restarts`, the
// soft resets the sensor task sent a BMP585 that had stopped converting (50 ms
// with no frame, then one every 0.5 s while it lasts; baro_restart_policy.h),
// `baro_restarts_ok`, those after which the chip answered its init and took
// its configuration, and `baro_chip_id`, the ID the last restart read back
// (0x50/0x51 a BMP585 that answers, 0x00 or 0xFF no chip talking; 0 before
// the first). Monarch's barometer (BARC 2026-12-13) stopped 2.2 s after the
// apogee charge and was never read again, and the log could not say whether
// the chip was dead or only silent: with these, the frames after a restart
// say whether it converts again and the ID whether it answered at all. Each
// count saturates at 65535. Log-only. 5 bytes at 5 Hz (test_i2s_link_budget).
// v1-v5 frames stay valid: no counts.
//
// v7 appends `no_gnss_why`: why the navigation filter is on a start without
// GNSS (SH_GNSS_ABSENT_SHIFT's state, which only says that it is), one
// FCS_NO_GNSS_WHY_* code (below), 0 while it is not. `flags` is full. 1 byte
// at 5 Hz. v1-v6 frames stay valid: no reason.
typedef struct __attribute__((packed))
{
    uint32_t time_us;   // FC clock at send — same micros() origin as every
                        // other FC stream, so this overlays the sensor traces
    uint8_t  flags;     // FCS_* bits below
    uint16_t scap_mv;   // v2: V_SCAP in mV (after the divider), meaningful only
                        // with FCS_SCAP_SENSE; FCS_SCAP_NO_READING = none
    uint32_t i2s_drops;        // v3: FC records the I2S queue refused, since boot
    uint32_t i2s_send_fails;   // v3: FC records the I2S sender failed to write, since boot
    uint32_t gnss_frame_drops; // v3: GNSS frames the receiver's driver lost, since boot (0: none logged)
    uint32_t raw_rec_drops;    // v3: raw-GNSS filter records the queue refused, since boot (0: no filter)
    uint8_t  gnss_imu_why;     // v4: why the GNSS IMU dot is not SH_OK (FCS_GNSS_IMU_WHY_*; 0 none)
    uint8_t  gnss_tracked;     // v5: satellites the receiver tracks, fix or no fix (255: no count)
    uint8_t  gnss_cn0_max;     // v5: the strongest of their signals, dB-Hz (255 with no count)
    uint16_t baro_restarts;    // v6: soft resets sent a silent barometer, since boot (saturates)
    uint16_t baro_restarts_ok; // v6: of them, the chip answered its init and took its configuration
    uint8_t  baro_chip_id;     // v6: the chip ID the last restart read back (0: none yet)
    uint8_t  no_gnss_why;      // v7: why the filter started without GNSS (FCS_NO_GNSS_WHY_*; 0 it did not)
} FcStatusData;
static_assert(sizeof(FcStatusData) == 32,
              "FcStatusData must be 32 bytes");
static constexpr size_t FC_STATUS_V1_SIZE = 5;    // time_us + flags, before #1409
static constexpr size_t FC_STATUS_V2_SIZE = 7;    // + scap_mv, before #1800
static constexpr size_t FC_STATUS_V3_SIZE = 23;   // + the four drop counts (#1800)
static constexpr size_t FC_STATUS_V4_SIZE = 24;   // + gnss_imu_why
static constexpr size_t FC_STATUS_V5_SIZE = 26;   // + gnss_tracked, gnss_cn0_max
static constexpr size_t FC_STATUS_V6_SIZE = 31;   // + the barometer's restarts
static constexpr size_t FC_STATUS_V7_SIZE = 32;   // + no_gnss_why
static_assert(FC_STATUS_V1_SIZE == offsetof(FcStatusData, scap_mv),
              "FcStatusData v2 only appends: v1 is its first FC_STATUS_V1_SIZE bytes");
static_assert(FC_STATUS_V2_SIZE == offsetof(FcStatusData, i2s_drops),
              "FcStatusData v3 only appends: v2 is its first FC_STATUS_V2_SIZE bytes");
static_assert(FC_STATUS_V3_SIZE == offsetof(FcStatusData, raw_rec_drops) + sizeof(uint32_t),
              "FcStatusData v3 ends at its last count: a v4 only appends");
static_assert(FC_STATUS_V4_SIZE == offsetof(FcStatusData, gnss_imu_why) + sizeof(uint8_t),
              "FcStatusData v4 ends at gnss_imu_why: a v5 only appends");
static_assert(FC_STATUS_V4_SIZE == offsetof(FcStatusData, gnss_tracked)
              && offsetof(FcStatusData, gnss_cn0_max) == offsetof(FcStatusData, gnss_tracked) + 1,
              "FcStatusData v5 appends the tracking word's two bytes, low (the count) first");
static_assert(FC_STATUS_V5_SIZE == offsetof(FcStatusData, gnss_cn0_max) + sizeof(uint8_t),
              "FcStatusData v5 ends at gnss_cn0_max: a v6 only appends");
static_assert(FC_STATUS_V5_SIZE == offsetof(FcStatusData, baro_restarts) &&
              FC_STATUS_V6_SIZE == offsetof(FcStatusData, baro_chip_id) + sizeof(uint8_t),
              "FcStatusData v6 appends the barometer's restarts after v5 and ends at baro_chip_id: a v7 only appends");
static_assert(FC_STATUS_V6_SIZE == offsetof(FcStatusData, no_gnss_why) &&
              FC_STATUS_V7_SIZE == offsetof(FcStatusData, no_gnss_why) + sizeof(uint8_t),
              "FcStatusData v7 appends no_gnss_why after v6 and ends there: a v8 only appends");

// A decoder's side (the host tests; the OC passes the frame through to its log
// and reads none of these): v3's drop counts, false for a v1 or v2 frame (an
// FC image from before #1800), which has none. Gated on v3's length, not the
// struct's, so a later version that appends still reads here.
struct FcStatusDrops
{
    uint32_t i2s = 0;
    uint32_t i2s_send = 0;
    uint32_t gnss_frames = 0;
    uint32_t raw_recs = 0;
};
static inline bool fcStatusDrops(const uint8_t* payload, size_t len, FcStatusDrops* out)
{
    if (payload == nullptr || len < FC_STATUS_V3_SIZE) return false;
    auto u32 = [payload](size_t o) {   // little-endian, as packed
        return (uint32_t)payload[o] | ((uint32_t)payload[o + 1] << 8) | ((uint32_t)payload[o + 2] << 16) |
               ((uint32_t)payload[o + 3] << 24);
    };
    if (out != nullptr)
    {
        out->i2s = u32(offsetof(FcStatusData, i2s_drops));
        out->i2s_send = u32(offsetof(FcStatusData, i2s_send_fails));
        out->gnss_frames = u32(offsetof(FcStatusData, gnss_frame_drops));
        out->raw_recs = u32(offsetof(FcStatusData, raw_rec_drops));
    }
    return true;
}

// "Engaged", deliberately wider than "recording": the rail is up and the start
// sequence is running from the moment of the request, but camera_recording only
// becomes true once that sequence finishes (a GoPro boot plus shutter press, or
// a RunCam probe ladder — hundreds of ms either way).  A bare camera_recording
// mirror would report OFF for that whole window and invite the OC to clear the
// request it had just issued.  This matches the composite
// cameraAbortAndPowerOff() itself uses to decide the camera was active, so the
// two agree by construction.
static constexpr uint8_t FCS_CAMERA_ENGAGED = (1u << 0);

// The mosaic-only image's raw vote guard (flight_computer main/raw_vote_guard.h)
// has latched this flight: the raw-GNSS filter -- that image's one navigation
// filter -- read its vertical velocity more than 10 m/s below the barometer's
// climb rate for a second after burnout, so its velocity and pitch apogee votes
// are withheld until the next launch (or sim edge). Never set on any other
// image. A flight log reads the latch time from the first frame with it set.
static constexpr uint8_t FCS_RAW_VOTES_WITHHELD = (1u << 1);

// #1409: this flight computer has the hold-up cap's sense line (V10/V11), so
// scap_mv is its reading of V_SCAP, or FCS_SCAP_NO_READING when its ADC did
// not answer (no calibration, a failed read). Clear on every other board,
// whose scap_mv is FCS_SCAP_NO_READING and means nothing.
static constexpr uint8_t  FCS_SCAP_SENSE      = (1u << 2);
static constexpr uint16_t FCS_SCAP_NO_READING = 0xFFFFu;

// Bits 3-4: the gnss-sdr-dev board's own IMU, as the flight computer reads it
// from the board's frames (flight_computer main/sdr_imu_status_policy.h): a
// sensor-health state (SH_NA, SH_OK, SH_DEGRADED, SH_BAD, defined further
// down). SH_NA: no gnss-sdr-dev board on J1 (or an image without its driver);
// SH_OK: an epoch's aiding block under 2 s old says the board's IMU fully aids
// its tracking loops (its heading known) -- never from the mounting report
// alone: before its first fix nothing can aid; SH_DEGRADED: the board is
// there and its IMU does not aid yet (no fix, starting, levelling) or aids the
// vertical only; SH_BAD: it will not aid -- its IMU off or never started, set
// to watch only, refused by its at-rest check, or dropped (its samples
// stopped). The out computer passes it to the apps' health dots (telemetry
// key "gi"), and v4's gnss_imu_why beside it ("gw"). An FC image from before
// this sends 0 there: SH_NA.
static constexpr uint8_t FCS_GNSS_IMU_SHIFT = 3;
static constexpr uint8_t FCS_GNSS_IMU_MASK  = (uint8_t)(0x3u << FCS_GNSS_IMU_SHIFT);
static inline uint8_t fcStatusWithGnssImu(uint8_t flags, uint8_t state)
{
    return (uint8_t)((flags & (uint8_t)~FCS_GNSS_IMU_MASK) | (uint8_t)((state & 0x3u) << FCS_GNSS_IMU_SHIFT));
}
// The out computer's side: the state in an FC_STATUS_MSG payload (v1 or v2;
// 0 = SH_NA for a payload too short to carry the flags).
static inline uint8_t fcStatusGnssImu(const uint8_t* payload, size_t len)
{
    if (payload == nullptr || len < FC_STATUS_V1_SIZE) return 0;
    return (uint8_t)((payload[offsetof(FcStatusData, flags)] & FCS_GNSS_IMU_MASK) >> FCS_GNSS_IMU_SHIFT);
}
// v4's gnss_imu_why: why the GNSS IMU dot is not SH_OK, as the flight
// computer reads the board's frames and its own side (sdr_imu_status_policy.h).
// APPEND-ONLY: an app shows a value it does not know as the colour's own line.
// 0 with SH_OK and SH_NA. With SH_DEGRADED, the IMU does not aid yet or aids
// the vertical only:
static constexpr uint8_t FCS_GNSS_IMU_WHY_NONE       = 0;   // none (SH_OK, SH_NA, or an FC image before v4)
static constexpr uint8_t FCS_GNSS_IMU_WHY_NO_WORD    = 1;   // no frame from the board for 2 s
static constexpr uint8_t FCS_GNSS_IMU_WHY_STARTING   = 2;   // its report: IMU off, under 10 s (its start)
static constexpr uint8_t FCS_GNSS_IMU_WHY_NO_FIX     = 3;   // its report: aid asked; no epochs (no fix yet, or lost)
static constexpr uint8_t FCS_GNSS_IMU_WHY_SETTLING   = 4;   // epochs: aid asked, nothing given yet (its levelling)
static constexpr uint8_t FCS_GNSS_IMU_WHY_NO_MOUNT   = 5;   // the vertical only: no whole mounting into this IMU
static constexpr uint8_t FCS_GNSS_IMU_WHY_NO_ATT     = 6;   // the vertical only: no valid attitude sent within 1 s
static constexpr uint8_t FCS_GNSS_IMU_WHY_MATCHING   = 7;   // the vertical only: attitude sent, mounting whole, not agreed yet
static constexpr uint8_t FCS_GNSS_IMU_WHY_DISAGREE   = 8;   // the vertical only: the attitude disagrees through the mounting
// With SH_BAD, it will not aid (WATCH_ONLY also with SH_DEGRADED, its first 10 s):
static constexpr uint8_t FCS_GNSS_IMU_WHY_IMU_OFF    = 9;   // its IMU off or never started (its settings, or U10 at boot)
static constexpr uint8_t FCS_GNSS_IMU_WHY_WATCH_ONLY = 10;  // its report: IMU watched only (its settings, or its at-rest check)
static constexpr uint8_t FCS_GNSS_IMU_WHY_PAD_CHECK  = 11;  // refused by its at-rest (pad) check
static constexpr uint8_t FCS_GNSS_IMU_WHY_DROPPED    = 12;  // given, then dropped: samples stopped, a gap, attitude lapsed, NaN, range
static constexpr uint8_t FCS_GNSS_IMU_WHY_COUNT      = 13;
// The out computer's side: v4's reason in an FC_STATUS_MSG payload; 0 (none)
// for a v1-v3 frame (an FC image from before v4).
static inline uint8_t fcStatusGnssImuWhy(const uint8_t* payload, size_t len)
{
    if (payload == nullptr || len < FC_STATUS_V4_SIZE) return 0;
    return payload[offsetof(FcStatusData, gnss_imu_why)];
}

// The out computer's side: v5's word of what the receiver tracks in an
// FC_STATUS_MSG payload (gnssTrackWord: the count low, the strongest signal
// high); GNSS_TRACK_UNKNOWN for a v1-v4 frame (an FC image from before v5)
// and from a receiver whose driver gives no count.
static inline uint16_t fcStatusGnssTrack(const uint8_t* payload, size_t len)
{
    if (payload == nullptr || len < FC_STATUS_V5_SIZE) return GNSS_TRACK_UNKNOWN;
    const uint8_t sats = payload[offsetof(FcStatusData, gnss_tracked)];
    if (sats == 0xFFu) return GNSS_TRACK_UNKNOWN;
    return gnssTrackWord(sats, payload[offsetof(FcStatusData, gnss_cn0_max)]);
}

// v7's no_gnss_why: why the navigation filter is on a start without GNSS, the
// state SH_GNSS_ABSENT_SHIFT reports without a reason. Decided by
// nav_start::noGnssWhy (flight_computer main/nav_start_policy.h) from what the
// flight computer hears now, so it can change while the start stands.
//
// Two bits wide everywhere after the flight computer: LoRaSlowData.status bits
// 4-5 over LoRa, bits 11-12 of the apps' "fs" over Bluetooth. All four values
// are taken, so a fifth reason needs a wider field in both.
static constexpr uint8_t FCS_NO_GNSS_WHY_NONE      = 0;   // no such start, not known yet, or an image before v7
static constexpr uint8_t FCS_NO_GNSS_WHY_NO_ANSWER = 1;   // the receiver does not answer: it failed its bring-up
                                                          // (dead or deaf UART), or went silent since
static constexpr uint8_t FCS_NO_GNSS_WHY_NO_FIX    = 2;   // the receiver answers, and gave no usable fix
static constexpr uint8_t FCS_NO_GNSS_WHY_LEFT_OUT  = 3;   // this boot does not use it: left out after a crash
                                                          // restart, or one this image only logs
static constexpr uint8_t FCS_NO_GNSS_WHY_COUNT     = 4;
// The out computer's side: v7's reason in an FC_STATUS_MSG payload; 0 for a
// v1-v6 frame (an FC image from before v7), and for a value past the two bits
// that carry it on.
static inline uint8_t fcStatusNoGnssWhy(const uint8_t* payload, size_t len)
{
    if (payload == nullptr || len < FC_STATUS_V7_SIZE) return FCS_NO_GNSS_WHY_NONE;
    const uint8_t why = payload[offsetof(FcStatusData, no_gnss_why)];
    return why < FCS_NO_GNSS_WHY_COUNT ? why : FCS_NO_GNSS_WHY_NONE;
}

// Bits 5-6 (#1755): on AUTO board-to-rocket mounting, whether a still pad
// window confirmed the frame recently, as the flight computer judges it
// (flight_computer main/mount_health_policy.h): a sensor-health state (SH_NA,
// SH_OK, SH_DEGRADED, defined further down; SH_BAD is not used). SH_NA: a
// manual mounting code, or off the pad (anything but READY and PRELAUNCH,
// where the pad orientation estimator runs); SH_OK: AUTO, and a still window
// completed in the last 30 s; SH_DEGRADED: AUTO, and no window this boot or
// none in the last 30 s (a board snapped on a prep table, then racked on a
// rail swaying too much to finish one, flies the table's frame). The out
// computer passes it to the apps' health dots (telemetry key "mo"), where
// SH_DEGRADED holds "Ready to fly" to amber, never red. An FC image from
// before this sends 0 there: SH_NA.
static constexpr uint8_t FCS_MOUNT_SHIFT = 5;
static constexpr uint8_t FCS_MOUNT_MASK  = (uint8_t)(0x3u << FCS_MOUNT_SHIFT);
static inline uint8_t fcStatusWithMount(uint8_t flags, uint8_t state)
{
    return (uint8_t)((flags & (uint8_t)~FCS_MOUNT_MASK) | (uint8_t)((state & 0x3u) << FCS_MOUNT_SHIFT));
}

// Bit 7: the attitude the flight computer sends the gnss-sdr-dev board is
// withheld, because the raw-GNSS filter's heading is unset -- no magnetometer
// heading fused since it started and none handed over by its heading fit
// (flight_computer main/sdr_aid_policy.h). The board then aids its loops on
// its own levelling, the vertical only, until its own heading fit finds the
// heading. On the pad it means the magnetometer has not given a heading yet.
// Clear with no board on J1, on an image without the raw filter, and on an FC
// image from before it. The out computer logs it with the frame; the apps do
// not read it yet.
static constexpr uint8_t FCS_SDR_ATT_WITHHELD = (1u << 7);
// The out computer's side: the state in an FC_STATUS_MSG payload (v1 or v2;
// 0 = SH_NA for a payload too short to carry the flags).
static inline uint8_t fcStatusMount(const uint8_t* payload, size_t len)
{
    if (payload == nullptr || len < FC_STATUS_V1_SIZE) return 0;
    return (uint8_t)((payload[offsetof(FcStatusData, flags)] & FCS_MOUNT_MASK) >> FCS_MOUNT_SHIFT);
}

// The FC side: the scap_mv field for a V_SCAP reading in volts. NaN (no
// reading) becomes the sentinel, a reading at or below zero is 0 mV, and the
// top is clamped under the sentinel, so a reading never passes for "no
// reading".
static inline uint16_t fcStatusScapMv(float scap_v)
{
    if (!(scap_v == scap_v)) return FCS_SCAP_NO_READING;   // NaN
    if (scap_v <= 0.0f) return 0;
    const float mv = scap_v * 1000.0f + 0.5f;
    if (mv >= (float)(FCS_SCAP_NO_READING - 1u)) return (uint16_t)(FCS_SCAP_NO_READING - 1u);
    return (uint16_t)mv;
}

// The out computer's side: what an FC_STATUS_MSG payload says about V_SCAP.
enum FcScapReport : uint8_t
{
    FC_SCAP_ABSENT     = 0,   // nothing: a v1 frame, or an FC with no sense line
    FC_SCAP_VOLTS      = 1,   // *mv_out holds V_SCAP in mV
    FC_SCAP_NO_READING = 2,   // the FC has the sense line and its ADC did not answer
};
static inline uint8_t fcStatusScapReport(const uint8_t* payload, size_t len, uint16_t* mv_out)
{
    // v2's length: a v2 frame (an FC from before #1800) carries it as v3 does
    if (payload == nullptr || len < FC_STATUS_V2_SIZE) return FC_SCAP_ABSENT;
    const uint8_t flags = payload[offsetof(FcStatusData, flags)];
    if ((flags & FCS_SCAP_SENSE) == 0) return FC_SCAP_ABSENT;
    const size_t o = offsetof(FcStatusData, scap_mv);   // little-endian, as packed
    const uint16_t mv = (uint16_t)(payload[o] | ((uint16_t)payload[o + 1] << 8));
    if (mv == FCS_SCAP_NO_READING) return FC_SCAP_NO_READING;
    if (mv_out != nullptr) *mv_out = mv;
    return FC_SCAP_VOLTS;
}

// ── RawGnssEkfData (RAW_GNSS_EKF_MSG 0x96, 10 Hz) ───────────────────────────
// #1600 phase 4.  The raw-GNSS shadow filter (TR_RawGnssEKF, run by
// TR_RawGnssShadow on core 0): a tightly coupled GNSS/INS filter fed the
// flight filter's own IMU input and the LC86G's raw MSM7 measurements, logged
// beside the flight filter so flights can compare them.  It is a SHADOW:
// nothing it computes reaches the flight filter, the state machine or a
// deployment.  Ten records a second of its state, each also carrying what the
// last raw epoch did and what it cost, so a log shows both how it tracked and
// whether core 0 kept up.
typedef struct __attribute__((packed))
{
    uint32_t time_us;          // the filter's time: the flight filter's IMU tick it last
                               // propagated to (the same micros() as every FC stream)
    int32_t  lat_e7;           // degrees x 1e7
    int32_t  lon_e7;
    int32_t  alt_mm;           // ellipsoidal height, mm
    float    vel_ned[3];       // m/s
    float    quat[4];          // body attitude, scalar-first, as the flight filter's
    float    clk_bias_m;       // receiver clock bias, m
    float    clk_drift_mps;    // and drift, m/s
    float    isb_gal_m;        // Galileo - GPS time offset, m
    float    isb_bds_m;        // BeiDou - GPS
    uint16_t pos_sigma_cm[3];  // 1-sigma N, E, D, cm (saturates at 65535)
    uint16_t vel_sigma_mmps[3];// 1-sigma N, E, D, mm/s (saturates)
    uint32_t epoch_tow_ms;     // the last raw epoch applied: GPS time of week
    int16_t  epoch_age_ms;     // how long after its own time it was applied
    uint8_t  used_pr;          // that epoch's updates: pseudoranges used
    uint8_t  used_rr;          //   range rates used
    uint8_t  rejected_pr;      //   refused by the gate
    uint8_t  rejected_rr;
    uint8_t  eph_sats;         // satellites with a broadcast ephemeris held
    uint8_t  flags;            // RGE_* bits below
    uint16_t build_us;         // CPU (core 0) of that epoch: its measurements
    uint16_t update_us;        //   and its filter update
    uint16_t prop_us;          // mean IMU step (propagation + levelling) since the last record
} RawGnssEkfData;
static_assert(sizeof(RawGnssEkfData) == 90,
              "RawGnssEkfData must be 90 bytes");
static constexpr uint8_t RGE_RUNNING    = 0x01;  // the filter is running (seeded from the flight filter)
static constexpr uint8_t RGE_CLOCK      = 0x02;  // its receiver clock is set (a raw epoch has been applied)
static constexpr uint8_t RGE_TIMED      = 0x04;  // raw epochs arrive placed on the MCU clock
static constexpr uint8_t RGE_CLOCK_STEP = 0x08;  // the last epoch stepped the receiver clock
static constexpr uint8_t RGE_STALE      = 0x10;  // an epoch was dropped as too late since the last record
static constexpr uint8_t RGE_LEVEL      = 0x20;  // its last step levelled on the accelerometer (the ground; under a chute once steady)
static constexpr uint8_t RGE_IN_FLIGHT  = 0x40;  // the flight filter's IMU says INFLIGHT
static constexpr uint8_t RGE_RESYNC     = 0x80;  // the attitude was retaken from the flight filter (pad) since the last record

// ── RawGnssAttData (RAW_GNSS_ATT_MSG 0x9B, 10 Hz) ───────────────────────────
// What RawGnssEkfData leaves out of the raw-GNSS filter: how well it knows its
// attitude, and what it has made of the IMU.  The attitude's 1-sigma as
// rotations about north, east and down -- down is the heading, and on a rocket
// near vertical the roll -- and the accelerometer and gyro bias estimates with
// their 1-sigma.  Written beside each RawGnssEkfData record, with its time_us,
// so a log shows when the heading converged and what moved it, which the
// quaternion alone cannot.
typedef struct __attribute__((packed))
{
    uint32_t time_us;                 // the RawGnssEkfData record's
    uint16_t att_sigma_cdeg[3];       // attitude 1-sigma about N, E and D (the heading), centi-deg (saturates)
    float    acc_bias_mps2[3];        // accelerometer bias estimate, body FRD, m/s^2
    float    gyro_bias_dps[3];        // gyro bias estimate, body FRD, deg/s
    uint16_t acc_bias_sigma_mmps2[3]; // their 1-sigma: mm/s^2 (saturates)
    uint16_t gyro_bias_sigma_mdps[3]; //   and milli-deg/s (saturates)
} RawGnssAttData;
static_assert(sizeof(RawGnssAttData) == 46,
              "RawGnssAttData must be 46 bytes");

// ── GnssClockData (GNSS_CLOCK_MSG 0x9D, ~1 Hz) ─────────────────────────────
// The MCU clock against GPS time as the LC86G driver's GnssTimeSync holds it
// (no 1PPS on the Beetle M1: it fits a line to when each $PQTMPVT arrived),
// each time that line moves -- a new GPS second filed, or a restart: about
// once a second while the receiver has a fix.  Everything that places a raw
// epoch or a fix on the IMU's clock goes through it, so a replay that places
// them by the line in force when each epoch's last frame arrived places them
// exactly as the flight did. In force by time_us, not by log order: the flight
// loop takes up to 8 GNSS frames a pass before it drains this queue, so a line
// can be logged after frames that arrived after it took effect (#1626 T9).
//   t = gps_s - gps0_s
//   mcu_us = mcu0_us + llround((t + a_s + drift * (t - t_ref_s) - latency_s) * 1e6)
// Valid (GCL_VALID) once it holds 4 s of history (10 s before #1626 T3);
// mcuAt answers nothing before.
// The PX1105R (the V9's and V10's carrier, the Beetle V2's PX100) logs its
// line from each 0xE5's first byte; on the Beetle V2, latency_s is the delay
// its 1PPS measured (the line's lag behind GPS time, Px1105rPps.h), and 0
// elsewhere.
// A V9 or V10 (the auto images) with TinkerRocket's gnss-sdr-dev board on J1
// logs the board's line, fitted the same way to its 4001 epochs, each at its
// latch (the MSMs' tag less the board's sub-ms shift), against when the frame
// arrived, all but those the board marks late (its aiding block); time_us is
// that frame's backdated end. The 4002 frames sent to the board are stamped
// off it: the flight image's phase, a bench image's script.
typedef struct __attribute__((packed))
{
    uint32_t time_us;      // FC micros the line took effect: the backdated end of the $PQTMPVT that moved it
    uint32_t seq;          // line changes since boot (GnssTimeSync::lineSeq): a gap is a record lost
    uint32_t gps0_s;       // the line's GPS reference: whole seconds, week * 604800 + time of week
    int64_t  mcu0_us;      // its MCU reference: esp_timer, us, all 64 bits -- time_us is the low 32, so they part by
                           // 2^32 us after 71.6 min of uptime; the line keeps the reference it started with (a line
                           // that never restarted: from boot), so a replay moves it onto time_us's clock (#1626 T9)
    double   a_s;          // the envelope's MCU - GPS at t_ref_s, s from the references
    double   t_ref_s;      // that anchor, s after gps0_s
    double   drift;        // d(MCU - GPS) / d(GPS): the MCU crystal (x 1e6: ppm)
    double   latency_s;    // the receiver's own delay taken out (Config::latency_s; uncalibrated: 0)
    float    env_rms_ms;   // the near-envelope seconds' RMS about the line, ms
    float    late90_ms;    // 90 % of the recent stamps sit this far above it, ms
    uint32_t samples;      // $PQTMPVT stamps taken since boot
    uint16_t restarts;     // history restarts since boot (saturates)
    uint8_t  bins;         // GPS seconds the envelope holds (0-64)
    uint8_t  flags;        // GCL_* below
} GnssClockData;
static_assert(sizeof(GnssClockData) == 68,
              "GnssClockData must be 68 bytes");
static constexpr uint8_t GCL_VALID   = 0x01;  // the line answers (mcuAt): 4 s of history
static constexpr uint8_t GCL_STARTED = 0x02;  // a sample has started the history
// The line's samples are 1PPS edges on an MCU pin, each paired with its GPS
// second, not sentence arrivals (the mosaic-G5 on the V9: J1 pin 5). An edge
// IS its GPS second, so latency_s is 0 and needs no calibration; time_us is
// the edge that moved the line (the driver took it a few ms later, when the
// block naming the edge's second arrived). The mosaic-only image logs one at
// every edge paired, moved or not (seq repeats, and moves by at most 1 from
// one record to the next: more is a record lost): a replay judges each edge
// against the line, as its raw epochs' time tag does (MosaicTimeTag.h).
static constexpr uint8_t GCL_PPS     = 0x04;

// ── PAD_CONTEXT_MSG (0x9E): the pad, written once after launch ──────────────
// The log's pre-launch ring keeps 1.5-2 s before INFLIGHT (the flights to
// 2026-11-21), so what was set on the pad never reached a flight log: the
// calibrations in use, the
// raw-GNSS filter's state and covariance as it left, the broadcast ionosphere
// a pad calibration brought, the pad survey's corrections -- and most of the
// broadcast ephemerides, which the receiver sends one a second. A replay had
// to guess them. None of it changes in flight, so it is written once after
// launch, when the out computer's ring has drained: the flight loop's
// calibrations (and the clock line in force at launch) beside its settings
// copy at +5 s, the raw-GNSS task's records from +6 s, paced
// (config::PAD_CONTEXT_PERIOD_MS), the last of them every ephemeris the
// filter holds.
// VARIABLE length: PadContextHeader + its kind's body (sizeof, or the
// *WireSize helpers for the parts).
typedef struct __attribute__((packed))
{
    uint32_t time_us;   // FC micros when written, so the type's records stay in time order
    uint8_t  kind;      // PCX_* below
    uint8_t  part;      // this record's index among its kind's, from 0
    uint8_t  parts;     // the records its kind takes
} PadContextHeader;
static_assert(sizeof(PadContextHeader) == 7, "PadContextHeader is 7 bytes on the wire");
static constexpr uint8_t PCX_CAL    = 1;  // PadContextCal, from the flight loop
static constexpr uint8_t PCX_NAV    = 2;  // PadContextNav, from the raw-GNSS task
static constexpr uint8_t PCX_COV    = 3;  // PadContextCov, in parts
static constexpr uint8_t PCX_SURVEY = 4;  // PadContextSurvey, in parts
static constexpr uint8_t PCX_EPH    = 5;  // a broadcast ephemeris: a whole RTCM3 frame, one per record
static constexpr uint8_t PCX_ACC    = 6;  // PadContextAcc, from the flight loop beside PCX_CAL
static constexpr uint8_t PCX_HG     = 7;  // PadContextHg, from the flight loop beside PCX_CAL
static constexpr uint8_t PCX_ANT    = 8;  // PadContextAnt, from the flight loop beside PCX_CAL
static constexpr uint8_t PCX_CLOCK  = 9;  // GnssClockData, from the flight loop beside PCX_CAL
static constexpr uint8_t PCX_GNSS   = 10; // PadContextGnss, from the flight loop beside PCX_CAL

// PCX_CLOCK: the GPS-to-MCU clock line (GNSS_CLOCK_MSG's GnssClockData, its
// own time_us when the line took effect) in force when the flight loop went
// INFLIGHT: the last one it logged before. One is logged each time the line
// moves, about once a second, and the log keeps 1.5-2 s before INFLIGHT (one
// or two lines on each flight to 2026-11-21), so it misses this one only where
// the line stopped moving for longer just before launch. Then a replay places
// the epochs before the next logged line by this one, not by a later one
// (#1626 T9). None after a reboot in
// flight (the loop never logged one before INFLIGHT) or on a board with no
// line (a u-blox).

// PCX_CAL: what the flight flew with that the logged counts do not carry.
typedef struct __attribute__((packed))
{
    int16_t gyro_offset_lsb[3];  // the gyro's zero-rate offset, raw LSB; the poll task subtracts it, so
                                 // ISM6HG256_MSG's gyro counts are after it
    float   hg_bias_mps2[3];     // high-g less low-g accelerometer, body frame, m/s^2; applied after the log
    int16_t mag_offset_lsb[3];   // the IIS2MDC hard-iron offset in its OFFSET registers, raw LSB; IIS2MDC_MSG's
                                 // counts are after it
    uint8_t mag_offset_set;      // 1 if one was programmed this boot
    float   cal_gravity_mps2;    // |g| the last gyro/accel window measured (0: none this boot)
    int32_t mmc_offset_counts[3];  // the MMC5983MA's hard-iron offset, centered counts: the converter
                                   // subtracts it after the log (MMC5983MA_MSG's counts are before it)
} PadContextCal;
static_assert(sizeof(PadContextCal) == 41, "PadContextCal must be 41 bytes");

// PCX_ACC: the low-g accelerometer's hand-calibrated offset (AccelCalApplyData),
// which the converter takes off after the log: ISM6HG256_MSG's counts are
// before it, so a replay takes it off the low-g and the high-g alike.
typedef struct __attribute__((packed))
{
    uint8_t applied;             // 1 if the converter took it off this flight (stored, and not in sim)
    float   offset_mps2[3];      // board frame, m/s^2
} PadContextAcc;
static_assert(sizeof(PadContextAcc) == 13, "PadContextAcc must be 13 bytes");

// PCX_HG: the high-g accelerometer's alignment to the low-g (HighGCalApplyData's
// matrix), which the converter applies after the log, before the high-g bias
// (PCX_CAL's hg_bias_mps2) and the low-g offset (PCX_ACC) come off. A flight
// without the record flew without one (identity), as before it existed.
typedef struct __attribute__((packed))
{
    uint8_t applied;             // 1 if the converter applied it this flight (stored, and not in sim)
    float   matrix[9];           // row-major, board frame: high = M * h - bias - offset
} PadContextHg;
static_assert(sizeof(PadContextHg) == 37, "PadContextHg must be 37 bytes");

// PCX_ANT: the GNSS antenna's offset from the IMU (AntennaOffsetConfigData,
// BLE cmd 81) on the flight: the owner's setting in the board's frame, the
// same turned into the navigation filter's by the mounting, and the offset
// that filter flew with -- an earlier one while a setting sent just before
// launch waits for the ground in it. Every board but the Beetle writes it; a
// flight without the record had none (unknown), as before it existed.
typedef struct __attribute__((packed))
{
    uint8_t known;               // 1 measured, 0 unknown (the rest 0)
    int16_t board_mm[3];         // the setting: board FLU, mm
    float   body_m[3];           // the same in body FRD by the mounting, m (antennaOffsetInBody)
    uint8_t used;                // 1 if the navigation filter flew with this offset: the mosaic-only
                                 // image's raw-GNSS filter started and had body_m on at the record; 0
                                 // otherwise (unknown, another image, a filter that never started, or
                                 // one still on an earlier offset)
    uint8_t applied_known;       // 1 if that filter started and had a known offset on at the record
                                 // (the one it flew with); 0 otherwise (the rest 0)
    float   applied_body_m[3];   // that offset, body FRD, m
} PadContextAnt;
static_assert(sizeof(PadContextAnt) == 33, "PadContextAnt must be 33 bytes");

// PCX_GNSS: which GNSS receiver and firmware this flight flew, read once at
// bring-up (gnssTypeName(type), and the receiver's own version string) and
// console-only before this record existed. The flight log is now the lasting
// home for it: the app's model field is fetched live over BLE at download, so
// a dead link leaves it empty (what happened to the destroyed 65mm 2026-11-21
// unit), while this rides every log. `version` is the PX1105R/PX100's SkyTraq
// "kernel ODM date" (e.g. "3.6.0 1.7.33 230831"); empty where the receiver
// reports none, or none was read, or there is no receiver (type NONE).
// It does NOT tell the e5weak images from their base (fw_cocom_e5weak_v2.bin
// reports the same 3.6.0 / 1.7.33): a provenance stamp (model + base version +
// build date), not image verification. The image is known only from the flash
// sha, or from the 0x100 cells in the receiver's 0xE5 stream (the log keeps
// each 0xE5 whole). A flight without the record flew a firmware that did not
// write one, as before it existed.
typedef struct __attribute__((packed))
{
    uint8_t gnss_type;    // GNSS_TYPE_* (gnssTypeName() for the model); NONE if no receiver came up
    char    version[40];  // NUL-terminated; all-zero where none. Sized to SkyTraqLink::version_[40].
} PadContextGnss;
static_assert(sizeof(PadContextGnss) == 41, "PadContextGnss must be 41 bytes");

// PCX_NAV: the raw-GNSS filter at the IMU tick the flight computer called
// INFLIGHT, and what it had taken from the pad. The state is the filter's as
// that tick found it: at its last step (state_time_us, up to a step before the
// tick), and, where it was working an epoch a slice a step (epoch_slice_us),
// part-way through it -- that epoch's clock and some of its measurements in,
// the rest still to come (PCN_MID_EPOCH, #1626 K6). A replay that starts from
// it fuses only what the epoch_* fields say is left. Logs written before the
// two were added (124 bytes) end at flags.
typedef struct __attribute__((packed))
{
    uint32_t filter_time_us;     // that tick (RawGnssEkfData's clock)
    double   lla[3];             // lat, lon (rad), height above the ellipsoid (m)
    float    vel_ned[3];         // m/s
    float    quat[4];            // body -> NED, scalar first
    float    acc_bias_mps2[3];   // body FRD
    float    gyro_bias_rps[3];   // body FRD, rad/s
    double   clk_bias_m;
    float    clk_drift_mps;
    float    isb_gal_m;          // Galileo - GPS time offset, m
    float    isb_bds_m;          // BeiDou - GPS
    float    baro_offset_m;      // the filter's height less the barometer's, learned on the pad
    float    declination_rad;    // the seed's: true north east of magnetic, at the pad
    float    field_ut;           // the field model's size there (0: none)
    int8_t   iono[8];            // the broadcast Klobuchar a pad calibration brought (PadCalConfigData's)
    uint16_t iono_gps_day;       // its navigation file's date, days since 1980-01-06 (0: none)
    uint8_t  iono_source;        // what took the ionosphere out: 0 neither, 1 the broadcast, 2 the pad survey
    uint8_t  flags;              // PCN_* below
    uint32_t state_time_us;      // the state's own instant: the filter's last step, at or before filter_time_us
                                 // (the same clock; 0 with the filter not running)
    uint32_t epoch_tow_ms;       // with PCN_MID_EPOCH: the epoch's GPS time of week, ms (RawGnssEkfData's
                                 // epoch_tow); else 0
    uint8_t  epoch_meas;         //   its measurements as built (one a signal: its pseudorange and range rate)
    uint8_t  epoch_fused;        //   of them in the state: the first epoch_fused in the filter's own order
    uint8_t  epoch_stage;        //   PCE_* below: what of it the state holds
} PadContextNav;
static_assert(sizeof(PadContextNav) == 135, "PadContextNav must be 135 bytes");
static constexpr size_t PCX_NAV_V1_SIZE = 124;   // to flags: a log written before state_time_us and epoch_*
static constexpr uint8_t PCN_RUNNING     = 0x01;  // the filter was running
static constexpr uint8_t PCN_CLOCK       = 0x02;  // its receiver clock was set
static constexpr uint8_t PCN_BARO        = 0x04;  // it had a barometer offset (baro_offset_m)
static constexpr uint8_t PCN_IONO        = 0x08;  // it held a broadcast ionosphere (iono)
static constexpr uint8_t PCN_DECLINATION = 0x10;  // its seed carried a declination and field size
static constexpr uint8_t PCN_PRIMARY     = 0x20;  // it was the navigation filter (TR_RAW_GNSS_PRIMARY)
static constexpr uint8_t PCN_MID_EPOCH   = 0x40;  // its state held part of an epoch (epoch_*)
static constexpr uint8_t PCN_EARTH_RATE  = 0x80;  // it modelled the Earth's rotation (#1529): its gyro bias is
                                                  // without the Earth's rate (a log without it: with)
// epoch_stage: how far the epoch's work had gone. Its clock step goes in
// first, then its measurements one at a time, then (bench carrier fuse mode
// only) its carrier rates; the close after that changes no state.
static constexpr uint8_t PCE_NONE    = 0;  // none of an epoch: no job, or one not yet at its clock
static constexpr uint8_t PCE_CLOCK   = 1;  // its clock step only: being screened, no measurement yet
static constexpr uint8_t PCE_FUSING  = 2;  // its clock and epoch_fused of its epoch_meas measurements
static constexpr uint8_t PCE_CARRIER = 3;  // its clock and every measurement; its carrier rates still to come
static constexpr uint8_t PCE_CLOSING = 4;  // all the state will take of it (a dropped epoch: its clock only)

// PCX_COV: that filter's covariance at the same tick, the upper triangle of
// its 19 error states (TR_RawGnssEKF.h: position, velocity, attitude
// half-angle, accelerometer and gyro biases, clock bias and drift, Galileo and
// BeiDou offsets) row by row, i <= j: 190 values in parts of 48.
static constexpr int PCX_COV_N        = 19;
static constexpr int PCX_COV_VALUES   = PCX_COV_N * (PCX_COV_N + 1) / 2;
static constexpr int PCX_COV_PER_PART = 48;
typedef struct __attribute__((packed))
{
    uint16_t first;                  // the first value's index in the triangle
    uint8_t  n;                      // values in this part
    uint8_t  reserved;
    float    p[PCX_COV_PER_PART];
} PadContextCov;
static constexpr size_t padContextCovWireSize(uint8_t n) { return 4u + 4u * (size_t)n; }

// PCX_SURVEY: the pad survey's per-satellite pseudorange corrections at the
// same tick (PadSurvey.h; the filter used them only when they took the
// ionosphere out), with its summary, in parts of 30.
typedef struct __attribute__((packed))
{
    uint8_t sys;      // gnss_sys_t: 0 GPS, 1 Galileo, 2 BeiDou
    uint8_t prn;
    float   corr_m;
} PadSurveyEntry;
static constexpr int PCX_SURVEY_PER_PART = 30;
typedef struct __attribute__((packed))
{
    uint8_t  tracked;        // satellites with a pseudorange in the last epoch
    uint8_t  settling;       //   locked less than the survey's settle time
    uint8_t  corrected;      //   with a correction in use
    uint8_t  pad_ok;         // the raw measurements vouched for the launch site
    float    rms_m;          // the corrections' RMS
    float    pad_offset_m;   // how far the raw measurements put the launch site
    uint8_t  n;              // entries in this part
    PadSurveyEntry e[PCX_SURVEY_PER_PART];
} PadContextSurvey;
static constexpr size_t padContextSurveyWireSize(uint8_t n) { return 13u + 6u * (size_t)n; }

// PCX_EPH: each broadcast ephemeris the filter held (RTCM 1019 GPS, 1042
// BeiDou, 1046 Galileo; one of each message and satellite) as a whole RTCM3
// frame, 0xD3 to its CRC-24Q. From a receiver that sends RTCM3 (the LC86G,
// the gnss-sdr-dev board): the bytes the receiver framed, the latest it sent.
// From the PX1105R, which sends navigation subframes and no RTCM3: the flight
// computer's encoding of the set its driver decoded from them, the one the
// filter placed the satellite by (PadEphRelay.h) -- the same parameters,
// exactly, in the message a receiver would have sent; its week field is the
// toe's week, and the fields a subframe decode does not keep are zero
// (RtcmEphemeris.h encodeEphemeris). part counts them, parts is how many. Not
// in GNSS_RTCM_MSG, which keeps the receiver's frames as and when they came:
// a replay feeds these to its RTCM3 parser before the flight's own.
static constexpr size_t PCX_EPH_MAX_FRAME = 78;   // a 72-byte payload (the LC86G driver's kEphMaxPayload), framed

// ── HEADING_FIT_MSG (0x9F): the heading from thrust, each fit ───────────────
// The raw-GNSS filter's batch fit of the pad's heading against the GNSS
// velocity (RawGnssShadow, HeadingFit.h), once for each raw epoch it takes in
// flight -- about once a second on the LC86G, from the first epoch fast enough
// sideways until heading_fit_max_s after launch: the turn it finds for the
// pad's heading, how sure it is, where the filter's own heading stood against
// it, and in act mode the hand-off to the navigation filter. With its CPU
// time. LC86G boards with the fit on (config.h TR_HEADING_FIT).
typedef struct __attribute__((packed))
{
    uint32_t time_us;         // the epoch's Doppler instant, FC micros (RawGnssEkfData's clock)
    int16_t  psi_cdeg;        // the turn about vertical that rights the pad's heading, centidegrees
    uint16_t sigma_cdeg;      // its 1-sigma, centidegrees; 0xFFFF: not within 90 deg yet
    int16_t  filt_cdeg;       // the filter's heading less the fit's, centidegrees, before any turn
    int16_t  turn_cdeg;       // the turn handed to the filter at this epoch (HFT_HANDED_NOW), else 0
    int16_t  bias_mmps2[2];   // the lateral accelerometer biases it fits, body y and z, mm/s^2
    uint16_t speed_cmps;      // the epoch's horizontal GNSS speed, cm/s
    uint16_t vel_sigma_mmps;  // its per-axis 1-sigma, mm/s
    uint16_t rms_c;           // the fit's weighted residual RMS per axis, hundredths
    uint8_t  n;               // epochs in the fit
    uint8_t  n_cut;           //   cut from it
    uint8_t  sats;            // satellites in the epoch's Doppler velocity
    uint8_t  flags;           // HFT_* below
    uint16_t vel_us;          // the epoch's Doppler velocity, CPU us
    uint16_t solve_us;        // the fit, CPU us
    uint16_t seed_ms;         // the seed's age at launch, ms (the last still step before it)
} HeadingFitData;
static_assert(sizeof(HeadingFitData) == 32, "HeadingFitData must be 32 bytes");
static constexpr uint8_t  HFT_ACT        = 0x01;    // act mode: the fit hands its heading over
static constexpr uint8_t  HFT_SOLVED     = 0x02;    // two epochs or more: psi and the rest are a fit
static constexpr uint8_t  HFT_HANDED_NOW = 0x04;    // handed over at this epoch (turn_cdeg)
static constexpr uint8_t  HFT_HANDED     = 0x08;    // handed over before this epoch
static constexpr uint8_t  HFT_RIVAL      = 0x10;    // another heading far off fits nearly as well (a second
                                                    //   valley within heading_handoff_rival): not handed over
static constexpr uint16_t HFT_NO_SIGMA   = 0xFFFF;

// Ordered: the app may render a progress bar from step/FCB_STEP_COUNT.  Append
// only — the apps map unknown values to a generic "starting up".
enum FcBootStep : uint8_t
{
    FCB_LINKS      = 0,  // I2C + I2S up (first reportable step)
    FCB_NVS        = 1,  // reading stored config
    FCB_SENSORS    = 2,  // IMU / baro / mag bring-up + ODR programming
    FCB_GNSS       = 3,  // GNSS receiver bring-up
    FCB_SERVOS     = 4,  // servo init + neutral settle
    FCB_COMPLETE   = 5,  // setup_fc done; the state machine takes over
    FCB_STEP_COUNT = 6,
    // Not a progress step, so it sits outside 0..FCB_STEP_COUNT and a progress
    // bar never reads it as "past complete". setup_fc stopped after the links
    // and the FC serves the OTA relay and nothing else, until an update lands
    // or the rail is power-cycled (flight_computer fc_rescue_policy.h). The FC
    // repeats it every 500 ms and never sends NonSensorData in this mode, so
    // the OC keeps forwarding it as "bs" for as long as the mode lasts.
    FCB_RESCUE     = 64,
    // Not a progress step either: setup_fc finished, but the flight task could
    // not be created (its 16 KB stack needs one block of internal RAM), so NO
    // flight loop runs: no NonSensorData, no command service, no flight. Left
    // at FCB_COMPLETE, the OC and the apps said "Flight computer ready" while
    // the dashboard sat on "Syncing…" for good (Beetle bench image, 2026-10-26).
    // app_main repeats it every 500 ms instead, so the OC keeps forwarding it as
    // "bs". Only another image fixes it: a power cycle boots the same way, and
    // an app update cannot reach an FC whose loop serves the OTA relay.
    FCB_NO_FLIGHT_LOOP = 65,
};

// Degraded bits.  Set means "this step finished, but not fully" — boot did NOT
// stop.  A step that is still running reports via `step` alone.
static constexpr uint8_t FCB_DEG_SENSORS = 1u << 0;  // a sensor failed bring-up
static constexpr uint8_t FCB_DEG_GNSS    = 1u << 1;  // no receiver / no fix yet
static constexpr uint8_t FCB_DEG_SERVOS  = 1u << 2;  // servo init failed
static constexpr uint8_t FCB_DEG_NVS     = 1u << 3;  // stored config unreadable

// Sensor cal payload (issue #132): gyro zero-rate bias in raw LSB (subtracted
// from raw gyro) + high-g accel bias in m/s².  app→FC via SENSOR_CAL_APPLY_MSG,
// at every connect; the FC takes only what it has none of its own of (#2157).
typedef struct __attribute__((packed))
{
    int16_t gyro_x;    // raw gyro LSB
    int16_t gyro_y;
    int16_t gyro_z;
    float   hg_x;      // high-g accel bias, m/s²
    float   hg_y;
    float   hg_z;
} SensorCalApplyData;
static_assert(sizeof(SensorCalApplyData) == 18,
              "SensorCalApplyData must be 18 bytes");

// FC→OC/app sensor-cal readback: same fields plus a validity flag (0 when the
// rocket has no stored sensor cal).  Rides the file_ops characteristic behind
// a 0xCB discriminator, like mag cal's 0xCA frame.
typedef struct __attribute__((packed))
{
    uint8_t valid;     // 1 if a sensor cal is stored in NVS, else 0
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
    float   hg_x;
    float   hg_y;
    float   hg_z;
} SensorCalStatusData;
static_assert(sizeof(SensorCalStatusData) == 19,
              "SensorCalStatusData must be 19 bytes");

// ── The low-g accelerometer's hand calibration (#1629, for the 2026-10-24 flights) ──
// On a still pad the filter levels on gravity, and an accelerometer offset is
// indistinguishable from tilt there: the pad calibration's one still window
// cannot separate them.  With each body axis turned straight up and then
// straight down, gravity flips sign on that axis and the offset does not, so
// the six faces give the offset (tools/accel_cal_six_face.py solves it).  The
// offset is in the BOARD frame (after the ISM6's Z rotation, before the
// board->rocket mounting: +X forward, +Y left, +Z up), and the converter takes
// it off the low-g AND the high-g reading -- the high-g's bias is calibrated
// against the raw low-g (sensor_cal_math), so it keeps its meaning.  Not taken
// off in sim, whose counts are the truth's.  NVS namespace "acc_cal", keys ver
// (ACC_CAL_NVS_SCHEMA_VERSION), done, ox/oy/oz (float, m/s^2).
static constexpr uint8_t ACC_CAL_NVS_SCHEMA_VERSION = 1;
static constexpr float   ACC_CAL_OFFSET_MAX_MPS2    = 1.0f;   // ~100 mg: a larger offset is refused as a bad solve

// ACC_CAL_APPLY_MSG payload: the offset to store and apply.  All zero clears it.
typedef struct __attribute__((packed))
{
    float offset_mps2[3];   // board frame, m/s^2
} AccelCalApplyData;
static_assert(sizeof(AccelCalApplyData) == 12, "AccelCalApplyData must be 12 bytes");

// A face window (ACC_FACE_PENDING): the low-g reading averaged over
// ACC_FACE_WINDOW_US, the board still on one face.
static constexpr uint32_t ACC_FACE_WINDOW_US   = 3000000;
static constexpr float    ACC_FACE_STILL_SD    = 0.05f;   // m/s^2: any axis's sample SD above this, it moved
static constexpr float    ACC_FACE_G_TOL       = 0.5f;    // m/s^2: |mean| this far from 9.80665, not one g
static constexpr uint8_t  ACC_FACE_IDLE        = 0;
static constexpr uint8_t  ACC_FACE_MEASURING   = 1;
static constexpr uint8_t  ACC_FACE_DONE        = 2;
static constexpr uint8_t  ACC_FACE_FAILED      = 3;       // moving, or not one g (the numbers still sent)
static constexpr uint8_t  ACCF_STORED          = 1u << 0; // an offset is in NVS
static constexpr uint8_t  ACCF_APPLIED         = 1u << 1; //   and the converter takes it off (not in sim)

// ACC_CAL_STATUS_MSG (FC->OC over I2S), forwarded to the app on file-ops
// behind 0xD1: the stored offset and the last face window.
typedef struct __attribute__((packed))
{
    uint8_t  flags;              // ACCF_*
    uint8_t  face_state;         // ACC_FACE_*
    float    offset_mps2[3];     // the stored offset, board frame, m/s^2 (0 when none)
    float    face_mean_mps2[3];  // the last face window's mean low-g reading, board frame, before any offset
    float    face_sd_mps2[3];    // each axis's sample SD over it
    uint16_t face_n;             // its samples
} AccelCalStatusData;
static_assert(sizeof(AccelCalStatusData) == 40, "AccelCalStatusData must be 40 bytes");

// ── The high-g accelerometer's six-face calibration (aligned to the low-g) ──
// One model for the high-g, board frame (after the ISM6's Z rotation, before
// the board->rocket mounting), m/s^2:
//
//     high = M * h - b - o
//
//   h  the high-g reading (counts at the configured full scale);
//   M  the alignment: a 3x3 (scale and cross-axis) that makes the high-g read
//      as the low-g does. The six faces fit it, by least squares, to the RAW
//      low-g reading l on every face: l = M * h - b. The low-g is the
//      reference (on the bench it is the accurate channel), so the high-g
//      takes over from it at its rail with no step. Identity until a six-face
//      fit is saved: then the converter runs exactly the arithmetic it ran
//      before this existed.
//   b  the high-g's offset against the raw low-g (NVS "cal" hgbx/hgby/hgbz,
//      SensorCalApplyData's hg_x/y/z): the six faces' fit, or the pad
//      calibration, which measures it again on the day (the high-g offset
//      drifts by tens of mg between days: about 2 mg/degC) as
//      mean(M * h) - mean(l) over its still window, keeping M. Today's
//      high-g bias is this b with M = identity, so it carries over as it is.
//   o  the low-g's six-face offset (ACC_CAL_*), off both channels.
//
// M lives in NVS "hg_cal" (keys ver = HG_CAL_NVS_SCHEMA_VERSION, done, m: 9
// floats row-major), b in "cal" beside the gyro (plus hgsrc: HG_BIAS_SRC_*).
// "acc_cal" is untouched, so an older image still reads the low-g offset (it
// ignores "hg_cal" and flies the high-g with M = identity). Off in sim, like
// the low-g offset. The apps and tools/accel_cal_six_face.py solve it; the
// flight computer checks it against the limits below and stores it.
static constexpr uint8_t HG_CAL_NVS_SCHEMA_VERSION = 1;
static constexpr float   HG_CAL_SCALE_MIN      = 0.97f;  // the alignment's diagonal: each channel's sensitivity
static constexpr float   HG_CAL_SCALE_MAX      = 1.03f;  //   is trimmed to +-1 %, so the ratio is within 2 %
static constexpr float   HG_CAL_CROSS_MAX      = 0.03f;  // |off-diagonal| (1.7 deg of misalignment)
static constexpr float   HG_CAL_BIAS_MAX_MPS2  = 11.0f;  // |b|: the high-g's zero-g is within +-1000 mg, the low-g's +-65 mg
static constexpr uint8_t HG_CAL_OP_CLEAR       = 0;      // M back to identity; b is kept (a pad calibration re-measures it)
static constexpr uint8_t HG_CAL_OP_STORE       = 1;      // store M and b, and apply them
static constexpr uint8_t HG_BIAS_SRC_NONE      = 0;      // none stored, or written before hgsrc existed
static constexpr uint8_t HG_BIAS_SRC_PAD       = 1;      // the pad calibration, or a saved one the app pushed back (cmd 62)
static constexpr uint8_t HG_BIAS_SRC_SIX_FACE  = 2;      // the six-face fit (HG_CAL_APPLY)
static constexpr uint8_t HGF_STORED            = 1u << 0; // an alignment is in NVS
static constexpr uint8_t HGF_APPLIED           = 1u << 1; //   and the converter applies it (not in sim)
static constexpr uint8_t HGF_BIAS              = 1u << 2; // a high-g bias is in NVS ("cal")

// HG_CAL_APPLY_MSG payload (BLE 80): the six faces' alignment and offset.
typedef struct __attribute__((packed))
{
    uint8_t op;                  // HG_CAL_OP_*
    float   matrix[9];           // M, row-major (ignored by a clear)
    float   bias_mps2[3];        // b, board frame (ignored by a clear)
} HighGCalApplyData;
static_assert(sizeof(HighGCalApplyData) == 49, "HighGCalApplyData must be 49 bytes");

// What a flight computer that knows the high-g sends after AccelCalStatusData
// in the same ACC_CAL_STATUS_MSG (AccelCalStatusFrame): the face window's
// high-g reading and the stored alignment. A frame of only the first 40 bytes
// is an older flight computer's -- or an older out computer's, which relays
// sizeof(AccelCalStatusData) of whatever comes -- and carries no high-g.
typedef struct __attribute__((packed))
{
    float    face_hg_mean_mps2[3];  // the last face window's mean high-g reading, board frame, before M, b and o
    float    face_hg_sd_mps2[3];    // each axis's sample SD over it
    uint8_t  hg_flags;              // HGF_*
    uint8_t  hg_bias_src;           // HG_BIAS_SRC_*: what wrote the bias in use
    float    hg_matrix[9];          // the stored M, row-major (identity when none)
    float    hg_bias_mps2[3];       // the bias in use, b ("cal"; 0 when none)
} AccelCalHighGStatus;
static_assert(sizeof(AccelCalHighGStatus) == 74, "AccelCalHighGStatus must be 74 bytes");

typedef struct __attribute__((packed))
{
    AccelCalStatusData  lg;
    AccelCalHighGStatus hg;
} AccelCalStatusFrame;
static_assert(sizeof(AccelCalStatusFrame) == 114, "AccelCalStatusFrame must be 114 bytes");

// ── The gnss-sdr-dev board's IMU on its flight board ──
// The board on J1 has its own IMU (U10), and finds how it is mounted, and
// calibrates its accelerometer, against this flight computer: each rest the
// flight computer sends it (its mean specific force over a still second,
// TinkerRocket's 4002 sub-type 5) paired with its own mean over the same
// window is one direction seen in both frames. Two poses apart give the whole
// rotation, six faces every axis's scale and bias (the gnss repo's
// gnss/imu_align.h). The board keeps the result in its own NVS and reports it
// in its 4001 sub-type 5 (sdr_align_policy.h); the flight computer relays it
// here, its poses turned into its own IMU's frame -- the six-face board frame
// above, so the apps match them to the same faces -- and sends the board the
// apps' commands (4002 sub-type 6), again until the board echoes their id.
static constexpr uint8_t SDR_ALIGN_STATUS_VER  = 1;
static constexpr uint8_t SDR_ALIGN_POSES       = 8;      // the board keeps this many at most
// SdrAlignCmdData.op (BLE 83), as the board's 4002 sub-type 6.
static constexpr uint8_t SDR_ALIGN_OP_SAVE     = 1;      // the mounting and calibration in use, to the board's NVS
static constexpr uint8_t SDR_ALIGN_OP_CLEAR    = 2;      // forget the one in use and the saved one
static constexpr uint8_t SDR_ALIGN_OP_RESTART  = 3;      // forget the one in use, keep the saved one: a new procedure
static constexpr uint8_t SDR_ALIGN_OP_REPORT   = 4;      // the board's report now (no change)
// SdrAlignStatusData.flags
static constexpr uint8_t SDRA_BOARD    = 1u << 0;  // the receiver on J1 is the gnss-sdr-dev board
static constexpr uint8_t SDRA_REPORT   = 1u << 1;  // its report is held: one under 3 s old
static constexpr uint8_t SDRA_TIME     = 1u << 2;  // the board can place a rest (GPS time, or a tq-0 rest's arrival)
static constexpr uint8_t SDRA_LINE     = 1u << 3;  // this side's clock line is valid: its rests go stamped (else tq 0)
static constexpr uint8_t SDRA_AUTOSAVE = 1u << 4;  // the board saves by its own rule this boot (any command turns it off)
static constexpr uint8_t SDRA_BODY     = 1u << 5;  // the board solved against the body: turned here with the mounting
static constexpr uint8_t SDRA_STILL    = 1u << 6;  // this side's last 1 s window was still
// SdrAlignStatusData.have / from / saved / last_rest / cmd_res, as the board's
static constexpr uint8_t SDRA_HAVE_NONE = 0, SDRA_HAVE_TILT = 1, SDRA_HAVE_WHOLE = 2;
static constexpr uint8_t SDRA_FROM_NONE = 0, SDRA_FROM_RESTS = 1, SDRA_FROM_SAVED = 2, SDRA_FROM_SAVED_RESTS = 3;
static constexpr uint8_t SDRA_SAVED_NONE = 0, SDRA_SAVED_SAME = 1, SDRA_SAVED_DIFFERS = 2;
static constexpr uint8_t SDRA_REST_NONE = 0, SDRA_REST_PAIRED = 1, SDRA_REST_MOVING = 2, SDRA_REST_SHORT = 3,
                         SDRA_REST_LATE = 4, SDRA_REST_NOT_1G = 5, SDRA_REST_NO_TIME = 6, SDRA_REST_IMU_OFF = 7;
static constexpr uint8_t SDRA_RES_NONE = 0, SDRA_RES_DONE = 1, SDRA_RES_NOTHING = 2,
                         SDRA_RES_REFUSED = 3,   // a flight phase, a test frame, or the board's IMU off
                         SDRA_RES_NVS = 4, SDRA_RES_UNKNOWN = 5;
// SdrAlignStatusData.fc_cmd_state: this side's command to the board
static constexpr uint8_t SDRA_CMD_IDLE     = 0;   // none since boot
static constexpr uint8_t SDRA_CMD_SENDING  = 1;   // going out every 200 ms until echoed
static constexpr uint8_t SDRA_CMD_ECHOED   = 2;   // the board echoed its id: cmd_res says what it did
static constexpr uint8_t SDRA_CMD_NO_ANSWER = 3;  // no echo within 3 s
static constexpr uint8_t SDRA_CMD_REFUSED  = 4;   // not sent: in flight, after a flight, or no board on J1

// SDR_ALIGN_CMD_MSG payload (BLE 83): the op and the app's id for it, which
// the board echoes (1-255; the app's next request takes the next one).
typedef struct __attribute__((packed))
{
    uint8_t op;   // SDR_ALIGN_OP_*
    uint8_t id;
} SdrAlignCmdData;
static_assert(sizeof(SdrAlignCmdData) == 2, "SdrAlignCmdData must be 2 bytes");

// SDR_ALIGN_STATUS_MSG (FC->OC over I2S), forwarded to the app on file-ops
// behind 0xD2: the board's report and this side's part in it.
typedef struct __attribute__((packed))
{
    uint8_t  ver;                // SDR_ALIGN_STATUS_VER
    uint8_t  flags;              // SDRA_*
    uint8_t  imu;                // the board's IMU watch: 0 off (no pairing), 1 watching, 2 aiding
    uint8_t  have;               // SDRA_HAVE_*
    uint8_t  from;               // SDRA_FROM_*: what the one in use comes from
    uint8_t  saved;              // SDRA_SAVED_*
    uint8_t  n_pose;             // poses held, 0..SDR_ALIGN_POSES
    uint8_t  cal_axes;           // bit j: the board's accelerometer axis j calibrated
    uint8_t  last_rest;          // SDRA_REST_*: what the board did with the last rest
    uint8_t  gen;                // the board's solution's generation (+1 on each change, mod 256)
    uint8_t  n_rest;             // rests the board received, mod 256
    uint8_t  n_pair;             //   and paired, mod 256
    uint8_t  cmd_id;             // the board's echo: the last command it acted on
    uint8_t  cmd_op;             //   its op
    uint8_t  cmd_res;            //   SDRA_RES_*
    uint8_t  fc_cmd_state;       // SDRA_CMD_*: this side's last command
    uint8_t  fc_cmd_op;
    uint8_t  fc_cmd_id;
    uint8_t  rests_sent;         // this side's rests sent, mod 256
    uint16_t rest_age_ds;        // since this side's last rest, 0.1 s (65535: none, or that long)
    uint16_t board_age_ds;       // since the board's last report, 0.1 s (65535: none, or that long)
    float    spread_deg;         // whole: the poses apart, the most short of opposite
    float    resid_deg;          // the poses off the solution, the largest
    float    cal_rms_mps2;       // the calibration fit's rms
    float    q[4];               // the mounting: U10 to this IMU's (board) frame, Hamilton, scalar first, q0 >= 0
    float    scale[3];           // the board's accelerometer, its axes: f_read = s f_true + b (1 and 0 uncalibrated)
    float    bias_mps2[3];
    int8_t   pose_dir[SDR_ALIGN_POSES][3];  // each pose's specific force's direction, this IMU's frame, 1/127
    uint8_t  pose_pairs[SDR_ALIGN_POSES];   //   and its pairs (255: that or more); n_pose of each are used
    float    moved_deg;          // from SDRA_FROM_SAVED_RESTS only: the rail pose off the saved rotation (5.1: that or more)
} SdrAlignStatusData;
static_assert(sizeof(SdrAlignStatusData) == 111, "SdrAlignStatusData must be 111 bytes");

// ── Pad calibration (#1600 phase 5) ──────────────────────────────────────────
// OC→FC, after PAD_CAL_PENDING: the GPS broadcast (Klobuchar) ionosphere the
// app read from the day's navigation file.  The LC86G does not pass these on
// (RTCM has no message for them), and without them the raw-GNSS filter's
// absolute altitude reads 6-10 m high.  As GPS broadcasts them, so the app
// sends exact values: alpha0..3 at 2^-30, 2^-27, 2^-24, 2^-24 s/semicircle^n,
// beta0..3 at 2^11, 2^14, 2^16, 2^16 s/semicircle^n (IS-GPS-200 20.3.3.5.1.7).
typedef struct __attribute__((packed))
{
    int8_t   iono[8];       // alpha0..3, beta0..3, two's complement
    uint16_t iono_gps_day;  // the navigation file's date: days since 1980-01-06.
                            // 0: the app has none, and any stored set is kept
} PadCalConfigData;
static_assert(sizeof(PadCalConfigData) == 10,
              "PadCalConfigData must be 10 bytes");

// FC→OC→app: what a pad calibration is doing, once a second on the ground and
// at each change.  The OC relays it on the file_ops characteristic behind a
// 0xD0 discriminator.  The gyro/accel result itself still comes as
// SensorCalStatusData (0xCB) when the window closes.
typedef struct __attribute__((packed))
{
    uint32_t time_us;         // FC micros()
    uint8_t  cal_state;       // PAD_CAL_* below
    uint8_t  cal_progress;    // % of the gyro/accel window gone (100 once it closed)
    uint16_t cal_gravity_mg;  // |gravity| the window measured, milli-g (0: none yet)
    uint8_t  sats_tracked;    // GPS, Galileo, BeiDou satellites with a pseudorange, last epoch
    uint8_t  sats_no_eph;     //   of those, no broadcast ephemeris received yet
    uint8_t  sats_settling;   //   locked under 50 s: not yet surveyed (a relocked pseudorange starts biased)
    uint8_t  sats_corrected;  //   with a pad correction ready
    uint16_t corr_rms_cm;     // those corrections' spread about each system's mean, cm
    uint8_t  iono_source;     // PAD_IONO_*: what the raw-GNSS filter takes the ionosphere out with
    uint8_t  flags;           // PCS_* below
    uint16_t iono_gps_day;    // the stored broadcast parameters' file date (0: none stored); the app offers a
                              // newer set when this is older than its own
    int16_t  iono_age_days;   // the age of the set IN USE by the receiver's date (PCS_IONO_AGE): the stored
                              // one's, or with PCS_IONO_RX the receiver's own
    uint16_t pad_fixes;       // receiver fixes in the pad average (restarted by each pad calibration)
    uint16_t pad_secs;        // the span they cover, s
    uint16_t pad_scatter_cm;  // their 3-D RMS about the average, cm
    int32_t  pad_lat_e7;      // the pad: degrees x 1e7
    int32_t  pad_lon_e7;
    int32_t  pad_alt_mm;      // ellipsoidal height, mm
    uint16_t pos_sigma_cm;    // the raw-GNSS filter's 3-D position sigma, cm (0: not running)
} PadCalStatusData;
static_assert(sizeof(PadCalStatusData) == 40,
              "PadCalStatusData must be 40 bytes");

// FC→OC→app: how GNSS is feeding the raw-GNSS filter's state, once a second
// on the ground (RAW_NAV_STATUS_MSG; the OC relays it on the file_ops
// characteristic behind a 0xD5 discriminator, RAW_NAV_APP_MARKER). The GNSS
// page's Navigation Filter section: what the last raw epoch fused and refused,
// how well those measurements agreed with the state, and the position,
// velocity and heading 1-sigmas GNSS holds the state to. The counts and the
// residuals are the last epoch's (RNS_AIDED says it is recent); the 1-sigmas
// are the state's at time_us.
typedef struct __attribute__((packed))
{
    uint32_t time_us;          // the filter's time (the flight filter's IMU tick it is at)
    uint8_t  flags;            // RNS_* below
    uint8_t  used_pr;          // the last epoch's pseudoranges fused
    uint8_t  rejected_pr;      //   and refused by the gate
    uint8_t  used_rr;          // its range rates (Dopplers, both bands) fused
    uint8_t  rejected_rr;      //   and refused
    uint8_t  reserved;         // 0
    uint16_t pos_sigma_cm;     // 3-D position 1-sigma, cm (saturates)
    uint16_t vel_sigma_mmps;   // 3-D velocity 1-sigma, mm/s (saturates)
    uint16_t hdg_sigma_cdeg;   // the attitude's 1-sigma about down (the heading), centi-deg (saturates)
    uint16_t pr_resid_cm;      // RMS of the fused pseudoranges' innovations, cm (RNS_NO_RESID: none fused)
    uint16_t rr_resid_mmps;    // and of the fused range rates', mm/s (RNS_NO_RESID: none)
} RawNavStatusData;
static_assert(sizeof(RawNavStatusData) == 20,
              "RawNavStatusData must be 20 bytes");
static constexpr uint8_t  RNS_RUNNING  = 0x01;  // the raw-GNSS filter is running (else every other field is 0)
static constexpr uint8_t  RNS_AIDED    = 0x02;  // a raw epoch was applied within the last 2 s
static constexpr uint8_t  RNS_HDG_UNSET = 0x04; // no magnetometer heading fused since it started: the heading is a guess
static constexpr uint16_t RNS_NO_RESID = 0xFFFF;
static constexpr uint8_t  RAW_NAV_APP_MARKER = 0xD5;   // file_ops discriminator to the app
static constexpr uint8_t PAD_CAL_IDLE     = 0;  // no pad calibration since boot
static constexpr uint8_t PAD_CAL_RUNNING  = 1;  // the gyro/accel window is open
static constexpr uint8_t PAD_CAL_DONE     = 2;  // it closed and the new offsets are in use
static constexpr uint8_t PAD_CAL_REJECTED = 3;  // it closed implausible (gravity), the previous offsets kept
static constexpr uint8_t PAD_CAL_REFUSED  = 4;  // not run: launched, landed, a sim, or no IMU
static constexpr uint8_t PAD_IONO_NONE      = 0;  // neither: Klobuchar's night-time 5 ns only
static constexpr uint8_t PAD_IONO_BROADCAST = 1;  // the broadcast parameters the app sent
static constexpr uint8_t PAD_IONO_PAD       = 2;  // the pad survey's per-satellite corrections (the backup)
static constexpr uint8_t PCS_RAW_GNSS   = 0x01;  // this board runs the raw-GNSS filter (LC86G)
static constexpr uint8_t PCS_RUNNING    = 0x02;  //   and it is running
static constexpr uint8_t PCS_IONO_AGE   = 0x04;  // iono_age_days is known (the receiver has given its date)
static constexpr uint8_t PCS_PAD        = 0x08;  // the pad average has fixes (pad_* are set)
static constexpr uint8_t PCS_PAD_FROZEN = 0x10;  // launched: the pad average and corrections are frozen
static constexpr uint8_t PCS_PAD_MISMATCH = 0x20;  // the raw measurements put the pad more than 30 m from the
                                                   // receiver's average fix: its corrections are not used
static constexpr uint8_t PCS_FIX_SUSPECT  = 0x40;  // the receiver's last fix moved in a way the IMU says the
                                                   // rocket did not (GnssCheckData, #1508)
static constexpr uint8_t PCS_IONO_RX      = 0x80;  // the broadcast set in use is the receiver's own (decoded from
                                                   // the satellites), not the stored one iono_gps_day names:
                                                   // iono_age_days is its age (raw_iono_rule.h)

// ── GnssCheckData (GNSS_CHECK_MSG 0x9A) ─────────────────────────────────────
// #1508.  Each receiver fix the raw-GNSS shadow judged against the IMU: from the
// last fix that passed, the IMU's own motion predicts this one's position and
// velocity (FixCheck.h), and a fix outside the tolerance -- the fixes' noise and
// timing, the IMU's error growing with the span -- is flagged.  Also carried:
// how many satellites the last raw epoch took as having jumped (their
// pseudoranges against the IMU, epoch to epoch: SatJumpCheck.h).
// Report-only: the flight filter takes every fix as before.
typedef struct __attribute__((packed))
{
    uint32_t time_us;       // the fix's GPS instant on the MCU clock (micros(), truncated)
    uint8_t  verdict;       // GCK_* below
    uint8_t  sats_jumped;   // satellites the last raw epoch took as jumped
    uint16_t span_ms;       // from the fix it was judged from
    float    pos_err_m;     // the fix's distance from the IMU's prediction
    float    pos_tol_m;     //   and what was allowed
    float    vel_err_mps;   // its velocity's
    float    vel_tol_mps;
} GnssCheckData;
static_assert(sizeof(GnssCheckData) == 24,
              "GnssCheckData must be 24 bytes");
static constexpr uint8_t GCK_UNJUDGED = 0;  // no passed fix near enough to judge it from (it is the next one's)
static constexpr uint8_t GCK_PASS     = 1;
static constexpr uint8_t GCK_FLAGGED  = 2;

// OC→app flash-space stats for the rocket NAND flight log.  Rides the file_ops
// characteristic behind a 0xCC discriminator (sibling of the 0xCB sensor-cal
// frame).  All counts are 128 KB NAND blocks; the app derives bytes and the
// used / reserved / free bar: total = flight_region + system, used = used_blocks,
// reserved = bad + system, free = free_blocks.  Accurate on a DIRECT rocket link.
typedef struct __attribute__((packed))
{
    uint16_t flight_region_blocks;  // total blocks the flight layer manages (~2012)
    uint16_t used_blocks;           // ALLOCATED (finalized + active flights)
    uint16_t free_blocks;           // FREE
    uint16_t bad_blocks;            // BAD (unusable)
    uint16_t system_blocks;         // LFS + metadata blocks (fixed overhead)
    uint16_t flight_count;          // entries in the flight index
    uint16_t block_size_kb;         // NAND block size in KB (256; u16 — 256 > uint8 max)
    uint8_t  flags;                 // bit0 = flight log initialized
} RocketStorageStatsData;
static_assert(sizeof(RocketStorageStatsData) == 15,
              "RocketStorageStatsData must be 15 bytes");

// RocketStorageStatsData.flags bits.  Wire-compatible: the app ignores unknown
// bits, so new flags don't bump the format.
static constexpr uint8_t RSS_FLAG_INITIALIZED  = (1u << 0);  // flight log up
// #315: at least one oldest-flight auto-eviction has run since boot (rolling
// buffer reclaimed space to arm a flight). Surfaces the event so a silently
// dropped-then-reclaimed card is observable in the app's storage view.
static constexpr uint8_t RSS_FLAG_AUTO_EVICTED = (1u << 1);
// #1271/#917: at least one launch was lost to a phone-IO blind window, and the
// operator has not acknowledged it. NOTE this is RocketStorageStatsData bit 2,
// NOT BaseStationStorageStatsData bit 2 (BSS_FLAG_RETRIED, below) — the two
// structs share a notify characteristic behind 0xCC/0xCD discriminators and
// their bit 2s mean unrelated things.
//
// Unlike RSS_FLAG_AUTO_EVICTED this one is NOT per-session: it is persisted in
// NVS on the out computer and survives the power cycle between the lost flight
// and the operator connecting to download, which is the whole point — the
// counter it replaces was RAM-only and read nowhere, so a flight lost this way
// was indistinguishable from a flight that was simply never flown. Cleared by
// an explicit acknowledgement (BLE command 73), not by time or by flying again.
//
// The out computer sets it only when the window was long enough to have
// swallowed the ascent; a short pause merely clips the front of a log that
// still exists, because the OC's launch edge is delayed rather than missed.
// See out_computer/main/blind_window_policy.h for that rule.
static constexpr uint8_t RSS_FLAG_BLIND_LAUNCH = (1u << 2);
// #2157 E5: this out computer hears a launch during a file transfer, ends the
// transfer and gives its arm consent (out_computer/main/phone_io_launch_watch.h).
// Always set by firmware that does. Clear means older firmware, on which a
// launch during a download is one no charge can fire on, and the app has to say
// "do not launch" before it starts one.
static constexpr uint8_t RSS_FLAG_HEARS_LAUNCH = (1u << 3);

// BS→app flash-space stats for the base station's own log filesystem.  Rides the
// file_ops characteristic behind a 0xCD discriminator.  Bytes (not blocks) since
// the backend may be SD/FAT (GB) or SPIFFS (MB).  reserved is FS overhead =
// total - used - free (often ~0).  Accurate on a base-station link.
typedef struct __attribute__((packed))
{
    uint64_t total_bytes;
    uint64_t used_bytes;
    uint64_t free_bytes;
    uint8_t  backend;   // 0 = SPIFFS, 1 = SD/FAT, 2 = ext-NAND/FAT
    uint8_t  flags;     // see BSS_FLAG_* below
} BaseStationStorageStatsData;
static_assert(sizeof(BaseStationStorageStatsData) == 26,
              "BaseStationStorageStatsData must be 26 bytes");

// BaseStationStorageStatsData.flags bits.  Wire-compatible in the same way as
// RSS_FLAG_*: the app ignores unknown bits, so new flags don't bump the format.
static constexpr uint8_t BSS_FLAG_MOUNTED = (1u << 0);  // filesystem mounted
// #761: this board is fitted with primary storage (SPI NAND or an SD slot) but
// its bring-up failed at boot, so the whole session is logging to the ~1.9 MB
// internal SPIFFS partition instead of 512 MB.  `backend` alone can't say this
// — it reports where we ended up, not that somewhere better was expected and
// lost — and on a V1 board SPIFFS is a legitimate resting place.  A flight
// logged under this bit truncates; the app must say so, not show a neutral
// backend name next to a nearly-full bar.
static constexpr uint8_t BSS_FLAG_FALLBACK = (1u << 1);
// #761: primary storage IS up, but only after one or more bring-up attempts
// failed and were retried.  Healthy for this boot and not worth alarming over,
// but a unit that sets this every boot is on its way to setting
// BSS_FLAG_FALLBACK, so it is worth surfacing somewhere quiet.
static constexpr uint8_t BSS_FLAG_RETRIED  = (1u << 2);

// MMC5983MA centered-counts offset (legacy path).  Stored in NVS as
// int32_t in the same 18-bit signed centered-counts space as
// mmc5983ma_centered_counts() returns.  Subtracted before scaling to µT.
typedef struct __attribute__((packed))
{
    int32_t cx_counts;
    int32_t cy_counts;
    int32_t cz_counts;
} MagCalMMCOffset;
static_assert(sizeof(MagCalMMCOffset) == 12,
              "MagCalMMCOffset must be 12 bytes");

// Sphere-fit R sanity gate (issue #96).  WMM total field at Earth's
// surface ranges ~22-67 µT.  20-80 µT covers everywhere with margin and
// rejects fits dominated by a moving magnet during tumble.
static constexpr float MAG_CAL_R_MIN_UT = 20.0f;
static constexpr float MAG_CAL_R_MAX_UT = 80.0f;

// Coverage gate — minimum populated wedges (out of 32) for the fit to be
// considered well-conditioned.  A perfect tumble hits all 32; insisting on
// 32 is fragile, so we accept ≥ 22 (~70% — same proportion the old
// 18/26 ≈ 69% bar used in the cube-aligned scheme).  See #148 for the
// switch from 3³-1 = 26 cube wedges to a 32-cell truncated icosahedron.
static constexpr uint8_t MAG_CAL_MIN_COVERAGE_BINS = 22;

// Residual gate — RMS deviation from the fitted sphere, in µT.  A clean
// sphere on the bench should sit well under 5 µT; bigger means soft-iron
// or moving interferer dominated the capture.
static constexpr float MAG_CAL_MAX_RESIDUAL_UT = 8.0f;

// Sample-buffer cap.  Bucketed per accel-wedge (27 wedges × 100 slots
// each = 2700 total) so a user lingering in one orientation can't
// crowd out samples from other orientations — diversity is preserved
// even across long sessions.  Heap cost: 2700 × 3 × int16 ≈ 16 KiB.
static constexpr uint16_t MAG_CAL_MAX_SAMPLES = 2700;

// Minimum samples before we'll attempt a fit.  Matches the issue's "≥500
// samples (~5 s at 100 Hz)" guidance.
static constexpr uint16_t MAG_CAL_MIN_SAMPLES = 500;

// #148 — per-wedge sample threshold for a wedge to count as "captured"
// in coverage_mask.  Before this, coverage_mask's bit was set on the
// FIRST sample landing in a wedge, which meant the iOS sphere
// visualisation cleared a cell after a fleeting visit — misleading
// because the fit's linear-LSQ needs multiple samples per orientation
// to be well-conditioned.  With this threshold, coverage_mask bits
// only set once a wedge has accumulated enough samples to actually
// contribute to a stable fit.  Wedges with 1..(threshold-1) samples
// are reported in MagCalStatusData.partial_mask so iOS can render
// an intermediate "in-progress" colour.  20 samples ≈ 200 ms at the
// IIS2MDC's 100 Hz ODR — a brief deliberate pause, not a fleeting
// glance, and 22 cells × 20 samples = 440 ≈ MAG_CAL_MIN_SAMPLES so
// both gates align.
static constexpr uint16_t MAG_CAL_MIN_SAMPLES_PER_WEDGE = 20;

// NVS schema version for the mag_cal namespace.  Bump if the persisted
// field set changes meaningfully so old persisted state is ignored.
static constexpr uint8_t MAG_CAL_NVS_SCHEMA_VERSION = 1;

// --- #206 post-accept verification thresholds ---
//
// After accept, the chip's OFFSET regs are programmed and we measure
// |B| of the corrected stream over a short rotation.  The fit's R is
// already inside [20, 80] µT thanks to MAG_CAL_R_MIN/MAX_UT; here we
// insist the rotated |B| also lands inside a *tighter* band — if the
// fitted center was wrong (good fit, wrong center) the rotation will
// expose it by sweeping |B| outside this band even though the fit's
// own R sat in the wider band.
//
// 20-70 µT is the sustainable band: WMM tops out around 67 µT, and 70
// gives a couple µT of room.  Going below 20 means we landed in a hard
// magnetic null — should be physically impossible at Earth's surface,
// so it indicates the cal is over-subtracting.
static constexpr float MAG_CAL_VERIFY_MIN_UT = 20.0f;
static constexpr float MAG_CAL_VERIFY_MAX_UT = 70.0f;

// Max acceptable |B| spread (max - min) across the verify rotation.
// A perfectly-calibrated mag tracing Earth's field gives near-constant
// |B| as the rocket rotates — sub-µT in theory, a few µT after sensor
// noise and small soft-iron.  25 µT leaves headroom for tilt-coupling
// from imperfect axis alignment without letting a 30-µT residual hard
// iron sneak through.
static constexpr float MAG_CAL_VERIFY_RANGE_UT = 25.0f;

// Minimum accel-wedge coverage during verification.  The user should
// rotate the rocket through enough orientations that a residual
// hard-iron offset becomes visible — without rotation the |B|
// trivially stays in band even with a wrong center.  Tracked via the
// existing per-accel-wedge mechanism (see TR_MagCalibrator).  Bumped
// from 6 (out of 26 cube wedges) to 8 (out of 32 geodesic cells) to
// keep the proportion roughly constant after the #148 tessellation
// switch.
static constexpr uint8_t MAG_CAL_VERIFY_MIN_COVERAGE_BINS = 8;

// Minimum samples accumulated in VERIFYING before evaluateVerify() is
// allowed to declare pass.  At the new-PCB IIS2MDC's ~100 Hz output rate
// this hits in ~1 s — the FC main loop drives a longer duration target
// (~5 s) but we cap the floor here so a slow ODR can't trip the gate.
static constexpr uint16_t MAG_CAL_VERIFY_MIN_SAMPLES = 100;

// --- Non sensor data ---
typedef struct __attribute__((packed))
{
    uint32_t time_us;

    // Attitude quaternion (unit quaternion * 10000, scalar-first)
    // q = q0 + q1*i + q2*j + q3*k,  |q| = 1
    // Range: -10000 .. 10000  (resolution: 0.0001 ≈ 0.01° at small angles)
    int16_t q0;
    int16_t q1;
    int16_t q2;
    int16_t q3;
    int16_t roll_cmd;   // deg * 100

    // Position (cm)
    int32_t e_pos;
    int32_t n_pos;
    int32_t u_pos;

    // Velocity (cm/s)
    int32_t e_vel;
    int32_t n_vel;
    int32_t u_vel;

    // Flight-status bitfield.  The bit map is the NSF_* constants below; it is
    // deliberately NOT restated here, because the restated copy that used to
    // sit at this spot is what drifted — it still claimed bits 6–7 were
    // reserved long after NSF_PYRO_ARMED and NSF_SIM_ACTIVE took them.
    // The byte is FULL.
    uint8_t flags;

    uint8_t rocket_state; // RocketState enum

    // KF-filtered barometric altitude rate from FlightComputer (dm/s = 0.1 m/s)
    int16_t baro_alt_rate_dmps;

    // Pyro channel status: 4 channels × (continuity, fired), interleaved per
    // channel — ch1 cont, ch1 fired, ch2 cont, ch2 fired, … — and NOT grouped
    // by type.  The bit map is the PSF_* constants below; it is deliberately
    // NOT restated here.  The copy that used to sit at this spot had the
    // grouping backwards (all conts, then all fireds) and claimed channels 3
    // and 4 were free bits.  That is not a harmless doc nit: a Python decoder
    // was written from it, which reported pyro1_fired as pyro2_cont and left
    // pyro1_fired permanently false in flight reports — see the note above
    // PSF_CH1_CONT in Data_Analysis/plot_flight_data_mini.py.  The byte is FULL.
    uint8_t pyro_status;

    // Apogee detector outputs (bitfield, appended in #142/#143).
    // The `flags` byte was full, so the remaining per-detector flags and the
    // master voted result live here.  alt_apogee_flag and vel_u_apogee_flag
    // remain in `flags` for backwards-compatible decoding of old logs.
    // The bit map is the NSF2_* constants below; it is deliberately NOT restated
    // here.  The copy that used to sit at this spot listed only the three
    // apogee bits and called 3–7 reserved, long after reboot-recovery,
    // flight-stabilization-enabled, orientation-mismatch, FC-IMU-drop and the deployment
    // latch had claimed them.  The byte is FULL — a new signal needs a new
    // field, not a bit.
    uint8_t apogee_flags;

    // Sensor health scorecard (#303): 2 bits per item (SensorHealthState), see
    // the SH_*_SHIFT positions below — incl. a state per pyro channel.  FC fills
    // baro/IMU/EKF/mag/GNSS/pyro×4; the OC ORs in battery + flight-log storage
    // before relay (both OC-owned — the FC reads neither).
    uint32_t sensor_health;

    // Free-running count of EKF update ticks (#529), wraps at 2^16.  Frozen at
    // 0 until the EKF initializes (first good GNSS fix).  The loop rate is not
    // otherwise recoverable from a flight log, so the EKF replay derives the
    // achieved EKF rate from deltas of this counter against time_us instead of
    // hand-maintaining an EKF_RATE_HZ constant that silently goes stale when
    // the loop rate or EKF_DECIMATION moves.
    uint16_t ekf_ticks;

    // #1190: EKF shock-gate trips — update ticks behind which a raw IMU sample
    // had a gyro or high-g accelerometer SENSOR axis at its rail, and whose
    // attitude propagation was held for it.  Counts ticks, so at the 500 Hz NonSensor
    // cadence the delta between consecutive records places every trip to
    // ~2 ms; wraps at 2^16.  0 on a clean flight; the 2026-08-29 nose burst
    // would have read 14 here.
    uint16_t shock_gate_trips;

} NonSensorData;

static_assert(sizeof(NonSensorData) == 52,
              "NonSensorData must be 52 bytes");

// ── Sensor health scorecard (#303) ──────────────────────────────────────────
// 2 bits per item packed into NonSensorData.sensor_health (FC→OC) and
// LoRaData.sensor_health (OC→BS), a uint32.  Surfaced to the operator pre-launch
// on iOS (BLE JSON key "h").  Mirror this encoding in the iOS app's
// TelemetryData.  Per pyro channel so the operator sees each configured charge.
enum SensorHealthState : uint8_t { SH_NA = 0, SH_OK = 1, SH_DEGRADED = 2, SH_BAD = 3 };
// Bit shift (×2) per item within the 32-bit field.
static constexpr uint8_t SH_BARO_SHIFT = 0;
static constexpr uint8_t SH_IMU_SHIFT  = 2;
static constexpr uint8_t SH_EKF_SHIFT  = 4;   // EKF filter health: init + isHealthy + covariance converged
static constexpr uint8_t SH_MAG_SHIFT  = 6;
static constexpr uint8_t SH_GNSS_SHIFT = 8;
static constexpr uint8_t SH_BATT_SHIFT = 10;  // set by the OC from POWERData
// Per pyro channel.  SH_NA = channel not configured for this flight (ignored by
// the operator's go/no-go); OK = continuity present; DEGRADED = configured but
// continuity not yet tested; BAD = configured, tested, no continuity.
static constexpr uint8_t SH_PYRO_SHIFT[4] = { 12, 14, 16, 18 };
// Flight-log storage (#281 no-eviction / #278 silent drop): OC-owned, like
// battery.  BAD = a full or write-failing NAND that will NOT record the flight
// — the silent failure mode that lost the 2026-06-25 guided flight.
static constexpr uint8_t SH_STORAGE_SHIFT = 20;
// #557: GNSS-absent degraded flight mode.  DISTINCT from SH_GNSS (shift 8,
// which reports fix health): this reports that the FC started its navigation
// filter on the barometer and the IMU alone, so the filter has no absolute
// position, flight stabilization is forced off, and roll control is rate-null
// only.  Encoded SH_BAD = degraded mode active, SH_NA = normal.  Rides the
// existing sensor_health carrier to the app on BOTH the direct-BLE and
// LoRa/BS-relay paths (BLE JSON key "h").
//
// It does NOT say that the module is missing.  Until #1762 only a receiver that
// failed its bring-up got this start; since then one that answers but gives no
// usable fix gets it too (2 min after boot in READY, at once in PRELAUNCH:
// nav_start_policy.h).  Why is FC_STATUS_MSG v7's no_gnss_why
// (FCS_NO_GNSS_WHY_*).  The value stays SH_BAD for every reason: the apps show
// their banner for SH_BAD alone, so another value would hide it on every phone
// whose app is from before the reason.
static constexpr uint8_t SH_GNSS_ABSENT_SHIFT = 22;
// Per pyro channel, MEASURED continuity — reported for EVERY channel whether or
// not it is configured for flight.  Distinct from SH_PYRO_SHIFT above, which is
// deliberately config-gated because it feeds the operator's go/no-go rollup.
//
// Why both exist (bench 2026-08-17): the direct-BLE pyro_status CONT bit has no
// config gate, but the scorecard's did — so a ground test on an unconfigured
// channel read CONT over Bluetooth and "no reading" over LoRa, and the LoRa
// stand-back test (#803) could never confirm a charge on a channel that wasn't
// already armed for flight.  The gate cannot simply be dropped: the app treats
// ANY SH_BAD pyro as a hard "Do not fly" (TelemetryData.flightReadiness), so a
// bench-tested empty channel would ground the rocket.  Hence a second field
// that answers "what did the wire actually measure", leaving the first to
// answer "is this flight's deployment train ready".
//
// SH_NA = never tested this session (no reading to report); SH_OK = continuity
// present; SH_BAD = tested, open.  SH_DEGRADED is unused here — "untested" is
// SH_NA, since an unconfigured channel has nothing to be degraded about.
// All-NA across the four means the rocket predates this field: consumers fall
// back to SH_PYRO_SHIFT.
static constexpr uint8_t SH_PYRO_MEAS_SHIFT[4] = { 24, 26, 28, 30 };
static inline uint32_t shSet(uint32_t field, uint8_t shift, SensorHealthState st) {
    return (field & ~(uint32_t)(0x3u << shift)) | ((uint32_t)st << shift);
}
static inline uint8_t shGet(uint32_t field, uint8_t shift) {
    return (uint8_t)((field >> shift) & 0x3u);
}
// Battery verdict from pack voltage (2S LiPo or Li-ion; battery::state() in
// BatteryType.h asks here for that type and has a LiFePO4 pack's own lines).
// The OC owns this — the FC never reads the pack — so both OC downlink paths
// (LoRa relay + direct BLE) classify here to keep the thresholds in one place.
// NaN/implausible -> NA.
//
// Thresholds (#1029, 2026-09-12).  The eFuse's UVLO re-enables only above
// ~6.96 V on the mini (R44/R45/R85 on the TPS2596 EN/UVLO pin) and 6.91 V on
// the V10, so a pack resting below that which sags through the 6.38 V trip
// on a pyro fire stays off for the rest of the flight, and the board rides
// the hold-up cap.  Red therefore starts where a trip can no longer clear —
// BAD below 7.0 V ("Do not fly") — not 0.36 V under it as before (6.6 V).
// DEGRADED 7.0–7.2 V; OK from 7.2 V (3.6 V/cell).  Nothing refuses ARM on
// this verdict: it is the operator's go/no-go, so the colour has to say it.
static inline SensorHealthState shBatteryState(float voltage) {
    if (!(voltage == voltage) || voltage < 1.0f) return SH_NA;  // NaN or no reading
    if (voltage >= 7.2f) return SH_OK;
    if (voltage >= 7.0f) return SH_DEGRADED;
    return SH_BAD;
}
// Flight-log storage verdict (#281/#278).  The OC owns the NAND flight log; the
// FC has no visibility, so the OC classifies here and ORs the bits into
// sensor_health before relay (mirrors shBatteryState).  A full or write-failing
// store silently dropped the 2026-06-25 flight — this surfaces it pre-launch.
//   free_blocks     : BlockStateBitmap::countInState(BLOCK_FREE)
//   prealloc_blocks : blocks one flight reserves (TR_FlightLog::Config)
//   write_fail      : NAND program failures this session (nand_prog_fail)
// BAD = won't record (writes failing, or no room for the next flight);
// DEGRADED = room for fewer than 2 more flights; OK = ample room + healthy writes.
static inline SensorHealthState shStorageState(uint32_t free_blocks,
                                               uint32_t prealloc_blocks,
                                               uint32_t write_fail) {
    if (prealloc_blocks == 0) return SH_NA;          // logger not configured
    if (write_fail > 0) return SH_BAD;               // NAND writes failing now
    if (free_blocks < prealloc_blocks) return SH_BAD;        // no room for a flight
    if (free_blocks < 2u * prealloc_blocks) return SH_DEGRADED;  // low space
    return SH_OK;
}

static constexpr uint8_t NSF_ALT_LANDED   = (1u << 0);
static constexpr uint8_t NSF_ALT_APOGEE   = (1u << 1);
static constexpr uint8_t NSF_VEL_APOGEE   = (1u << 2);
static constexpr uint8_t NSF_LAUNCH       = (1u << 3);
static constexpr uint8_t NSF_BURNOUT      = (1u << 4);
static constexpr uint8_t NSF_FLIGHT_STABILIZATION     = (1u << 5);
// New-PCB pyro: single shared arming FET drives all four channels, so
// only one global "armed" bit is reported. Live-mirrors the ARM pin.
static constexpr uint8_t NSF_PYRO_ARMED   = (1u << 6);
// Simulated flight in progress (#393): reported so the app's sim banner /
// Stop-sim control is driven by the rocket's actual state instead of a
// client-side latch that dies on BLE reconnect (BLEDevice is recreated).
// #1766: for the whole of a sim's flight state, the held LANDED of a
// flown-out sim included, until the Stop (or next Start) resets it
// (sim_flight::reportsSim).
static constexpr uint8_t NSF_SIM_ACTIVE   = (1u << 7);

// NonSensorData.apogee_flags bit masks (appended in #142/#143).
static constexpr uint8_t NSF2_GPS_APOGEE       = (1u << 0);
static constexpr uint8_t NSF2_PITCH_APOGEE     = (1u << 1);
static constexpr uint8_t NSF2_MASTER_APOGEE    = (1u << 2);
// Relocated from pyro_status when that byte was reclaimed for the
// 4-channel pyro layout.
static constexpr uint8_t NSF2_REBOOT_RECOVERY  = (1u << 3);  // mid-flight reboot recovery occurred
static constexpr uint8_t NSF2_FLIGHT_STABILIZATION_ENABLED = (1u << 4);  // FC's live flight_stabilization_enabled config
// Thrust-axis cross-check failed: the boost-phase accel direction
// disagreed with the latched board→rocket orientation by >25°.  The
// orientation is NOT corrected mid-flight — this flags the mismatch for
// telemetry and post-flight analysis (suspect attitude-derived data).
static constexpr uint8_t NSF2_ORIENT_THRUST_MISMATCH = (1u << 5);
// FC loop stalled long enough to overflow the ISM6 IMU handoff queue and drop
// samples this session (#474).  Sticky: set once ism6_queue_drops > 0 and stays
// set, so the previously-silent all-stream logging hole (a blocking I2C poll
// starving the single-threaded sensor loop) is now recorded in the flight log
// instead of vanishing with no counter.  Post-flight witness; the app ignores
// this bit.  Pairs with the deepened ISM6_QUEUE_DEPTH that should keep it clear.
static constexpr uint8_t NSF2_FC_IMU_DROP = (1u << 6);
// Recovery deployment detected this flight (tr::deploymentDetectStep).  Sticky
// once latched, cleared only by a new flight.  Drives the dynamic logging-rate
// step-down (IMU_RATE_DYNAMIC) and is the post-flight witness for WHEN the
// detector fired — the .bin timestamps the first frame carrying this bit, so
// the detector can be scored against the actual ejection signature without
// re-running anything.  Deliberately a telemetry bit and not a pyro output:
// this observes deployment, it does not command it.
static constexpr uint8_t NSF2_DEPLOYED = (1u << 7);  // recovery deployment detected (sticky)

// Pyro status byte — 4 channels × (continuity, fired) = exactly 8 bits.
static constexpr uint8_t PSF_CH1_CONT  = (1u << 0);
static constexpr uint8_t PSF_CH1_FIRED = (1u << 1);
static constexpr uint8_t PSF_CH2_CONT  = (1u << 2);
static constexpr uint8_t PSF_CH2_FIRED = (1u << 3);
static constexpr uint8_t PSF_CH3_CONT  = (1u << 4);
static constexpr uint8_t PSF_CH3_FIRED = (1u << 5);
static constexpr uint8_t PSF_CH4_CONT  = (1u << 6);
static constexpr uint8_t PSF_CH4_FIRED = (1u << 7);

typedef struct
{
    uint32_t time_us;

    // Quaternion (scalar-first, unit quaternion)
    float q0;
    float q1;
    float q2;
    float q3;

    // Euler angles (derived from quaternion, for display)
    float roll;      // deg
    float pitch;     // deg
    float yaw;       // deg
    float roll_cmd;  // deg

    double e_pos;    // m
    double n_pos;
    double u_pos;

    double e_vel;    // m/s
    double n_vel;
    double u_vel;

    float pressure_alt;   // m
    float altitude_rate;  // m/s
    float max_alt;        // m
    float max_speed;      // m/s

    bool alt_landed_flag;
    bool alt_apogee_flag;
    bool vel_u_apogee_flag;
    bool launch_flag;

    // Per #142/#143: full apogee detector set + master voted result.
    bool gps_apogee_flag;
    bool pitch_apogee_flag;
    bool apogee_flag;        // master voted result

    RocketState rocket_state;

} NonSensorDataSI;

// --- LoRa Data ---

typedef struct __attribute__((packed)) 
{
    // little-endian signed 24-bit stored in 3 bytes
    uint8_t b0, b1, b2; 
} i24le_t;
static_assert(sizeof(i24le_t) == 3, "i24le_t must be 3 bytes");

// LoRa NVS schema version (#105 follow-up).  Stored alongside the LoRa
// settings; on boot, if the stored version doesn't match this constant,
// the LoRa-related NVS keys are wiped so the device falls back to the
// factory rendezvous above.  Bump whenever the NVS field set changes
// meaningfully (new keys, repurposed keys, byte-format changes), or when
// you ship a build that needs to force-clear stale settings.
//   v1: original LoRa NVS layout
//   v2: post-#105 — first version that gates on this field
//   v3: dropped rdv_mhz NVS key (rendezvous freq is now compile-time
//       hardcoded to LORA_FACTORY_RENDEZVOUS_MHZ; cmd 15 no longer
//       carries a rendezvous freq either).
//   v4: #150 hopping re-enable — boot no longer force-overrides
//       lora_hop_disabled, and the NVS default flips to 1 (fixed mode).
//       A stale hopdis=0 left over from pre-#150 cmd-17 developer
//       experiments would otherwise silently boot the device straight
//       into hopping; the wipe clears it.
static constexpr uint8_t LORA_NVS_SCHEMA_VERSION = 4;

// Link-mode default (user decision 2026-12-10): hopping wherever the region
// hops at the bandwidth in use (US, Canada, Mexico, Brazil, Taiwan and Hong
// Kong at the default BW250; Argentina only at BW125, since its band holds 35
// channels at BW250 against its floor of 50).  A region without hop bands, or
// a bandwidth with too few channels, stays on a fixed channel, because
// loraHopDwellForLink returns 0 there; the apps then say which bandwidth hops
// (#2021).  NVS "hopdis" now defaults to 0 on the rocket and the base
// station.  A board stored on Fixed Channel (1: the old default, or picked
// before this build; the two look the same in NVS) moves to hopping once, on
// the first boot of a build whose LORA_HOP_DEFAULT_VERSION is above its
// stored "hopdef".  A Fixed Channel choice made after that sticks.  Not a
// schema bump: a wipe would also clear the channel set and the "LoRa off"
// mute.
//   v1: 2026-12-10, hopping becomes the default.
static constexpr uint8_t LORA_HOP_DEFAULT_VERSION = 1;

// The one-time move to hopping, on the open "lora" namespace and before
// "hopdis" is read.  Prefs is the Arduino Preferences class (or a test
// double).  Returns true when it moved a board off a saved Fixed Channel, so
// the caller can log it.  A second call in the same boot does nothing.
template <typename Prefs>
static inline bool loraHopDefaultMigrate(Prefs& p)
{
    if (p.getUChar("hopdef", 0) >= LORA_HOP_DEFAULT_VERSION) return false;
    const bool was_fixed = p.getUChar("hopdis", 0) != 0;
    p.putUChar("hopdis", 0);
    p.putUChar("hopdef", LORA_HOP_DEFAULT_VERSION);
    return was_fixed;
}

// Identity NVS schema version (#150).  The "identity" namespace (unit
// name `un`, network id `nid`, and on the OC `rid`) versions SEPARATELY
// from the "lora" namespace, and on mismatch it MIGRATES rather than
// wipes.  A wipe here is what caused the #133-era field regression: the
// lora-namespace schema bump wiped storage, the BS came back on nid=0
// while the rocket kept nid=180, and the network-id RX filter silently
// dropped every packet.  Migration policy: never destroy `un` (user
// data); reset `nid`/`rid` to compile-time defaults only if a future
// version actually changes those keys' layout; always log the migration
// loudly.
//   v1: first versioned layout (un/nid/rid semantics unchanged from the
//       unversioned era; absent/0 stored version just writes v1).
static constexpr uint8_t IDENTITY_NVS_SCHEMA_VERSION = 1;

// LoRa protocol version — bump on frame format changes.
//   v1: original 60-byte frame with 2-byte routing header.
//   v2: 60-byte frame with 3-byte routing header (next_channel_idx for #40/#41 hopping).
//   v3: 61-byte frame, appends a 1-byte free-running TX sequence counter (#105
//       lock-loss diagnostics).  BS uses the seq to compute observed loss
//       rates and distinguish missed packets from full hop-table desync.
//   v4: 62-byte frame, seq widened to 16 bits for slow-hop seq-anchored
//       hop schedule.  With dwell=4 and BW=250 (69 channels) an 8-bit seq
//       only spans 64 active positions, leaving 5 channels unreachable —
//       16 bits covers any (BW, dwell) combination we'd reasonably pick.
//   v5: TWO frames (#850). 55 B FAST at 5-of-6 slots + 22 B SLOW at 1-of-6,
//       both led by the 7-byte LoRaFrameHeader whose ver_type carries THIS
//       constant. Unlike v1-v4, the version is now actually transmitted and
//       checked — see the note on LoRaFrameHeader and #837 item 14, which
//       recorded that the constant had been decorative (and its own changelog
//       wrong: it described v4 as 62 B against a 65-byte struct) since #191.
//   v6: the SLOW frame grows one byte (22 -> 23 B), `status`: bits 0-1 the
//       gnss-sdr-dev board's IMU aiding (LORA_SLOW_GNSS_IMU_MASK), 2-7 spare.
//       The FAST frame is unchanged. A v6 base station still reads v5 frames
//       (loraTelemetryLenOk: a v5 SLOW frame is v6's without the byte), so a
//       base station can be flashed ahead of its rockets; a v5 base station
//       drops v6 frames as a version mismatch, loudly, as before.
//       #1755 took `status` bits 2-3 (LORA_SLOW_MOUNT_MASK) with no version
//       change: a rocket from before it sends them 0 (N/A in the apps), and a
//       base station from before it never reads them (the apps show N/A).
//       Bit 6 (LORA_SLOW_LISTENS_MASK, listening turns, LoraHopSchedule.h)
//       the same way: a rocket sets it only for a base station that said it
//       knows them (LORA_SESSION_BASE_LISTENS, uplink cmd 10), and that one
//       does not look for them at a rocket that sends 0.
//   v7: SLOW frame 24 B, appending `region` (the LoRa region the rocket
//       transmits under, LoraRegion.h). The FAST frame is unchanged. A v7
//       base station still reads v6 and v5 frames; a rocket that sends no
//       region never tells it which region it is in, so the base station
//       keeps the region the user picked, the phone's, or its saved one
//       (with none of those it only listens).
//   v8: SLOW frame 27 B, appending `pyro` (which charges fired, and the pyro
//       fault trip, LORA_PYRO_*, #2157) and `flight_id` (the flight ID, #2210:
//       see the last lines of this note). The FAST frame is unchanged and stays
//       stamped 7: a base station drops every frame of a version it does not
//       know, so one from before v8 loses the SLOW frames of a v8 rocket
//       (battery, maxima, region) but keeps its position, altitude and state.
//       A v8 base station still reads v7, v6 and v5.
//       #2210 added `flight_id` to v8 itself (SLOW frame 27 B) and made no v9:
//       the 25-byte v8 of #2175 ran on bench boards only, in no release. A
//       25-byte v8 SLOW frame is therefore read by nothing, and those boards
//       are flashed again, rockets and base stations together.
static constexpr uint8_t LORA_PROTO_VERSION = 8;      // the SLOW frame's
static constexpr uint8_t LORA_PROTO_VERSION_FAST = 7; // the FAST frame's: its layout is v7's
static constexpr uint8_t LORA_PROTO_VERSION_V7 = 7;   // still read: no pyro byte
static constexpr uint8_t LORA_PROTO_VERSION_V6 = 6;   // still read: no region byte
static constexpr uint8_t LORA_PROTO_VERSION_V5 = 5;   // still read: see v6 above

// Slow-hop dwell (#133) — how many consecutive packets the rocket
// transmits on a single channel before advancing.  Dwell > 1 gives the
// BS up to (dwell-1) consecutive missed packets per channel before it
// falls out of sync, eliminates BS-side TX-vs-retune races (heartbeat
// retries no longer collide with hop boundaries), and reduces per-cycle
// radio churn.
//
// #150: the production dwell is no longer a compile-time constant — it
// is derived per modulation preset by loraHopDwellForConfig() (defined
// with the hop helpers above) so the FCC 15.247 FHSS occupancy bound
// (< 0.4 s of airtime on any one frequency per window) holds at every
// preset.  At SF8/BW250 with the 66-byte telemetry frame that yields
// dwell 3 (~336 ms per channel visit).  The old fixed dwell=4 exceeded
// the bound (~448 ms), and the comment that used to live here claiming
// "we operate as DTS, so there is no dwell limit" was wrong on both
// counts: hopping must satisfy the FHSS occupancy rule, and a fixed
// 250 kHz LoRa carrier is not DTS-eligible either (DTS requires
// >= 500 kHz of 6 dB bandwidth).  See docs/plans/150-fhss-reenable.md.

// LoRa name beacon sync byte (distinguishes from telemetry by size + prefix)
static constexpr uint8_t LORA_BEACON_SYNC = 0xBE;

// Heartbeat uplink command (issue #71).  Sent by the base station roughly
// every 30 s while it's actively hearing rocket telemetry, so the rocket
// has positive proof of comms in the absence of any user-initiated
// uplink.  Without this, the rocket's slow-rendezvous timer would expire
// during a passive monitoring session and waste airtime visiting the
// rendezvous frequency.  The handler is a no-op — last_uplink_rx_ms
// updates unconditionally on any successfully decoded uplink, which is
// all the rocket needs to keep the timer reset.
static constexpr uint8_t LORA_CMD_HEARTBEAT = 0xFE;

// ---------------------------------------------------------------------------
//  LoRa downlink: two interleaved frames (#850 / #837 item 14)
// ---------------------------------------------------------------------------
// The downlink used to be one 65-byte frame at a flat 2 Hz. That paid full
// freight for fields that barely change, and it left the long-range rung with
// no room: at SF10/BW250 a 65 B frame is 386 ms against a 390 ms dwell budget,
// so the #150 doc records that "frame growth breaks this first".
//
// Now there are two frames on a 6-slot cycle: FAST five times, SLOW once, so
// fast telemetry runs at ~1.67 Hz and the slow set every 3 s.
//
//   frame        bytes   SF8 ToA   dwell   per-visit   SF10 ToA   margin/390
//   -----------  -----   -------   -----   ---------   --------   ----------
//   old single      65    112 ms       3      336 ms     386 ms         4 ms
//   FAST            55    102 ms       3      306 ms     345 ms        45 ms
//   SLOW            22     56 ms       4      224 ms     202 ms       188 ms
//
// (At SF10/BW250 as it was then. The low data rate mode, on there since
// 2026-12-29, takes FAST to 386 ms and SLOW, 27 bytes by now, to 243 ms, so the
// margin is back to 4 ms: LoraLowDataRate.h.)
//
// Airtime per 3 s falls from 672 ms to 566 ms (22.4% -> 18.9% duty), and the
// SF10 margin goes from 4 ms to 45 ms — an 11x improvement in the constraint
// that actually binds.
//
// WHY sensor_health STAYS IN THE FAST FRAME even though it is nominally slow:
// its bits 24-30 (SH_PYRO_MEAS_SHIFT) are how the stand-back LoRa pyro test
// (#803) returns its answer, and the app's relay-side pending window is 8 s.
// On a 3 s frame, two dropped packets push the reply past that window and the
// continuity test appears to time out, reverting to exactly the stale reading
// #411 exists to suppress. Moving it would also have made things WORSE on
// airtime: at 51 B the auto-derived dwell jumps 3 -> 4 and per-visit occupancy
// goes to 388 ms, tighter than today. Keeping it is better on both counts.
//
// COMPATIBILITY. The old guard was `rx_len == SIZE_OF_LORA_DATA` — length as
// identity. Two frame types make that untenable, so ver_type below carries the
// protocol version explicitly and is CHECKED, closing #837 item 14 (the old
// LORA_PROTO_VERSION was transmitted and verified by nothing). Both ends must
// be flashed together; a version mismatch is now loud instead of silent.

// Shared prefix, byte-identical in both frames so a receiver can read the
// routing header and dispatch on ver_type before it knows the frame's size.
// Keep this first in both structs and keep it 7 bytes.
typedef struct __attribute__((packed))
{
    uint8_t  network_id;      // LoRa network namespace (0..255)
    uint8_t  rocket_id;       // Source rocket ID (1..254, 0=unset, 255=broadcast)
    uint8_t  next_channel_idx;// 0..N-1 = hop after this RX; 0xFF stay; 0xFE off-schedule
    uint16_t seq;             // free-running TX sequence, wraps mod 65536
    uint8_t  ver_type;        // high nibble = proto version, low nibble = LORA_FRAME_*
    uint8_t  flags_state;     // bits 0..3 flags, bits 4..6 rocket_state
} LoRaFrameHeader;

static_assert(sizeof(LoRaFrameHeader) == 7, "LoRaFrameHeader must be 7 bytes");

// ver_type accessors. The version occupies the high nibble so a receiver can
// reject a mismatched build without knowing anything else about the frame.
static constexpr uint8_t LORA_FRAME_FAST = 0x0;
static constexpr uint8_t LORA_FRAME_SLOW = 0x1;

static inline constexpr uint8_t loraVerType(uint8_t version, uint8_t frame_type)
{
    return (uint8_t)(((version & 0x0Fu) << 4) | (frame_type & 0x0Fu));
}
static inline constexpr uint8_t loraFrameVersion(uint8_t ver_type) { return (uint8_t)(ver_type >> 4); }
static inline constexpr uint8_t loraFrameType(uint8_t ver_type)    { return (uint8_t)(ver_type & 0x0Fu); }

// FAST frame: everything that moves on flight timescales.
typedef struct __attribute__((packed))
{
    LoRaFrameHeader hdr;

    uint8_t num_sats;        // 0..255
    uint8_t pdop_u8;         // 0..100
    uint8_t hacc_u8;         // 0..100

    i24le_t ecef_x_m;        // meters, signed 24-bit
    i24le_t ecef_y_m;
    i24le_t ecef_z_m;

    int16_t acc_x_x10;       // m/s^2 * 10
    int16_t acc_y_x10;
    int16_t acc_z_x10;

    int16_t gyro_x_x10;      // deg/s * 10
    int16_t gyro_y_x10;
    int16_t gyro_z_x10;

    int16_t q0;              // quaternion * 10000
    int16_t q1;
    int16_t q2;
    int16_t q3;

    i24le_t pressure_alt_m;  // meters
    int16_t altitude_rate;   // m/s

    int16_t vel_e_dms;       // EKF launch-relative ENU velocity, dm/s (#191)
    int16_t vel_n_dms;
    int16_t vel_u_dms;

    uint32_t sensor_health;  // #303 scorecard (see SH_*_SHIFT) — see note above

    uint8_t flags2;          // bit 0 burnout; bits 1-5 orient code; 6-7 mode (#390)
} LoRaFastData;

static_assert(sizeof(LoRaFastData) == 55, "LoRaFastData must be 55 bytes");

// SLOW frame: slow-moving state, plus the two maxima the ground could in
// principle recompute but keeps as insurance against packet loss.
typedef struct __attribute__((packed))
{
    LoRaFrameHeader hdr;

    i24le_t max_alt_m;       // meters
    int16_t max_speed;       // m/s

    int16_t temp_x10;        // degC * 10
    uint8_t voltage_u8;      // encodeVoltage_2_10_01()
    int16_t current_ma;      // mA
    int8_t  soc_i8;          // percent, -25..125; -100 / -101 = a LiFePO4 pack (BatteryType.h)

    // #850: high-side-switch load currents, milliamps. 0 on any board without
    // the TPS22811 monitors fitted (V7/V8, mini) — the ground renders a
    // missing measurement as absent, not as a measured zero.
    uint16_t cam_ma;
    uint16_t servo_ma;

    // v6: bits 0-1 the gnss-sdr-dev board's IMU aiding as the flight computer
    // reports it (a SensorHealthState; 0 = no board, or a rocket without it),
    // the apps' "GNSS IMU" dot on a relayed link; bits 2-3 (#1755) whether a
    // still pad window confirmed an AUTO mounting recently (FCS_MOUNT_*, a
    // SensorHealthState; 0 = a manual code, off the pad, or a rocket without
    // it), the apps' "Mounting" dot; bits 4-5 why the navigation filter
    // started without GNSS (FCS_NO_GNSS_WHY_*; 0 = it did not, or a rocket
    // without it); bit 6 the rocket takes listening turns while it hops at the
    // modulation it is on (LoraHopSchedule.h; 0 = it does not, or a rocket
    // without them); bit 7 spare (0).
    uint8_t  status;

    // v7: the LoRa region the rocket transmits under (LoraRegionProfile::code;
    // never 0, since a rocket with no region does not transmit). A base
    // station sweeping the rendezvous channels listen-only learns from it
    // which region's rules to transmit under; 922.5 MHz alone is the
    // rendezvous of 14 regions.
    uint8_t  region;

    // v8: which charges fired, LORA_PYRO_* below. LoraPyroReport.h has what it
    // means and how long it holds.
    uint8_t  pyro;

    // v8 (#2210): the flight ID. The number of the flight whose log this board
    // has prepared, or last prepared since it started; 0 before the first. A
    // base station logs it with the frame, and the rocket lists it with the
    // flight's file, so the two logs of one flight can be put together.
    // tr_flightlog::radioFlightIdFor has where the number comes from, and why
    // it is never taken as proof alone.
    uint16_t flight_id;
} LoRaSlowData;

static_assert(sizeof(LoRaSlowData) == 27, "LoRaSlowData must be 27 bytes");
static constexpr uint8_t LORA_SLOW_GNSS_IMU_MASK = 0x03u;   // LoRaSlowData.status bits 0-1
static constexpr uint8_t LORA_SLOW_MOUNT_SHIFT   = 2;       // LoRaSlowData.status bits 2-3 (#1755)
static constexpr uint8_t LORA_SLOW_MOUNT_MASK    = (uint8_t)(0x3u << LORA_SLOW_MOUNT_SHIFT);
static constexpr uint8_t LORA_SLOW_NO_GNSS_SHIFT = 4;       // LoRaSlowData.status bits 4-5 (FCS_NO_GNSS_WHY_*)
static constexpr uint8_t LORA_SLOW_NO_GNSS_MASK  = (uint8_t)(0x3u << LORA_SLOW_NO_GNSS_SHIFT);
static constexpr uint8_t LORA_SLOW_LISTENS_MASK  = (1u << 6);   // LoRaSlowData.status bit 6: listening turns
static constexpr uint8_t LORA_PYRO_FIRED_MASK = 0x0Fu;        // LoRaSlowData.pyro bits 0-3: CH1 to CH4 fired
static constexpr uint8_t LORA_PYRO_FC_CURRENT = (1u << 4);    // the flight computer's word is current (0: bits 0-3 are 0)
static constexpr uint8_t LORA_PYRO_FAULT_TRIP = (1u << 5);    // a pyro fault trip since the out computer started
                                                              // bits 6-7 spare (0)

// The two frames MUST agree on the shared prefix, or dispatch reads garbage.
static_assert(offsetof(LoRaFastData, hdr) == 0, "header must lead the fast frame");
static_assert(offsetof(LoRaSlowData, hdr) == 0, "header must lead the slow frame");

// Slot schedule: five FAST then one SLOW, so SLOW rides every 6th transmission
// (3.0 s at the 2 Hz LORA_TX_RATE_HZ). After a firing two SLOW frames go out of
// turn (#2157), so a receiver takes the type from ver_type, never from the seq.
static constexpr uint8_t LORA_SLOT_CYCLE     = 6;
static constexpr uint8_t LORA_SLOW_SLOT      = 5;   // 0-based index within the cycle

static inline constexpr uint8_t loraFrameTypeForSlot(uint16_t seq)
{
    return ((seq % LORA_SLOT_CYCLE) == LORA_SLOW_SLOT) ? LORA_FRAME_SLOW : LORA_FRAME_FAST;
}

static constexpr uint8_t LORA_LAUNCH      = (1u << 0);  // bit 0
static constexpr uint8_t LORA_VEL_APOGEE  = (1u << 1);  // bit 1
static constexpr uint8_t LORA_ALT_APOGEE  = (1u << 2);  // bit 2
static constexpr uint8_t LORA_ALT_LANDED  = (1u << 3);  // bit 3
static constexpr uint8_t LORA_STATE_SHIFT = 4;           // bits 4-6: rocket state
static constexpr uint8_t LORA_CAMERA_REC  = (1u << 7);  // bit 7: camera recording

// logging_active is packed into the MSB of num_sats (real range 0-40, 7 bits plenty)
static constexpr uint8_t LORA_LOGGING_BIT = 0x80;

// #835 item 9: sim_active rides num_sats bit 6, alongside LORA_LOGGING_BIT.
// The FC raises NSF_SIM_ACTIVE while TR_Sensor_Collector_Sim is substituting
// IMU/baro/GNSS (and, #1766, through a flown-out sim's held LANDED until the
// Stop), and a DIRECT BLE link relays it ("fs" bit 8) — but the LoRa
// frame had nowhere to put it: flags_state is fully allocated (4 flags + 3-bit
// state + camera) and so is flags2 (burnout + 5-bit orient code + 2-bit mode).
// The base station memset()s its output and never assigned sim_active, so a
// relayed sim flight reported sim_active=FALSE — an affirmative "this is real",
// not an absence.  A pad sim watched through the BS was indistinguishable from
// a real flight, in the app and in the CSV the flight-report tooling consumes.
//
// num_sats really runs 0-40, so 6 bits (0-63) still covers it with room; the
// packer clamps to 63 rather than 127 now.  0 on the wire means "not reported"
// for legacy senders, which is the same as the pre-#835 behaviour.
static constexpr uint8_t LORA_SIM_BIT     = 0x40;
static constexpr uint8_t LORA_NUM_SATS_MASK = 0x3F;

// LoRaData.flags2 bit masks (#191).
static constexpr uint8_t LORA2_BURNOUT = (1u << 0);   // NSF_BURNOUT relay

// LoRaData.flags2 board→rocket orientation fields (#390): lets the base
// station display the rocket's IMU mounting without a BLE link to it.
static constexpr uint8_t LORA2_ORIENT_CODE_SHIFT = 1;     // bits 1-5
static constexpr uint8_t LORA2_ORIENT_CODE_MASK  = 0x1Fu;
static constexpr uint8_t LORA2_ORIENT_CODE_NONE  = 31u;   // auto-exact: no discrete code
static constexpr uint8_t LORA2_ORIENT_MODE_SHIFT = 6;     // bits 6-7
static constexpr uint8_t LORA2_ORIENT_MODE_MASK  = 0x03u;
// Wire mode values (NOT ORIENT_MODE_* — 0 must mean "absent" on the wire):
static constexpr uint8_t LORA2_OMODE_NONE    = 0;  // not reported (legacy firmware)
static constexpr uint8_t LORA2_OMODE_DEFAULT = 1;
static constexpr uint8_t LORA2_OMODE_MANUAL  = 2;
static constexpr uint8_t LORA2_OMODE_AUTO    = 3;  // snap when code < 31, exact at 31

// Readable LoRa data structure
typedef struct
{                                   // Precision    : Range
    uint8_t  network_id;             // Routing header: network namespace
    uint8_t  rocket_id;              // Routing header: source rocket ID
    uint8_t  next_channel_idx;       // Routing header: 0..N-1 hop target, 0xFF = stay
    uint16_t seq;                    // Routing header: free-running TX seq (#105, proto v4)
    uint8_t num_sats;               // int          : 0 to 255
    float   pdop;                   // meter        : 0 to 100
    double  ecef_x, ecef_y, ecef_z; // meter        : +/- 7,000,000
    float   horizontal_accuracy;    // meter        : 0 to 100
    bool    alt_landed_flag,        // bit          : bool
            alt_apogee_flag,        // bit          : bool
            vel_u_apogee_flag,      // bit          : bool
            launch_flag,            // bit          : bool
            camera_recording,       // bit 7        : bool
            logging_active,         // MSB of num_sats byte
            sim_active;             // #835 item 9: num_sats bit 6 — the rocket
                                    // is running TR_Sensor_Collector_Sim, so
                                    // this trace is synthetic, not a flight
    uint8_t rocket_state;           // 3 bits       : states 0 through 5 (incl. MAG_CALIBRATION; field holds 0-7)
    float   acc_x;                  // 0.1 m/s2     : -400 to 400
    float   acc_y;                  // 0.1 m/s2     : -400 to 400
    float   acc_z;                  // 0.1 m/s2     : -400 to 400
    float   gyro_x;                 // 0.1 deg/s    : +/- 4500
    float   gyro_y;                 // 0.1 deg/s    : +/- 4500
    float   gyro_z;                 // 0.1 deg/s    : +/- 4500
    float   temp;                   // 0.1 deg      : -40 to 200
    float   voltage;                // 0.1          : 3 to 10
    float   current;                // 1 mA         : -10000 to 10000
    float   soc;                    // 1%           : -25 to 125, or a LiFePO4 pack's code (BatteryType.h)
    // #850: high-side-switch load currents, AMPS, carried on the SLOW frame.
    // 0 on any board without the TPS22811 monitors fitted (V7/V8, mini). The
    // base station forwards these to the app, which renders "no monitor" from
    // the ABSENT JSON key rather than from a zero here.
    float   cam_current;            // 1 A          : 0 to ~5
    float   servo_current;          // 1 A          : 0 to ~10
    float   base_station_voltage;   // N/A
    float   base_station_current;   // N/A
    float   base_station_soc;       // N/A
    float   rssi;                   // N/A
    float   snr;                    // N/A
    float   pressure_alt;           // 1 m          : -1000 to 100000
    float   altitude_rate;          // 1 m/s        : -2000 to 2000
    float   max_alt;                // 1 m          : -1000 to 400000
    float   max_speed;              // 1 m/s        : 0 to 4000
    float   roll;                   // DERIVED (#191): from quaternion on unpack, not on the wire
    float   pitch;                  // DERIVED (#191)
    float   yaw;                    // DERIVED (#191)
    float   q0, q1, q2, q3;        // quaternion   : -1 to 1
    float   speed;                  // DERIVED (#191): |vel| on unpack, not on the wire
    uint32_t sensor_health;         // #303 scorecard bitfield (see SH_*_SHIFT)
    float   vel_e;                  // 0.1 m/s      : #191 EKF ENU velocity
    float   vel_n;                  // 0.1 m/s
    float   vel_u;                  // 0.1 m/s
    bool    burnout_detected;       // #191 NSF_BURNOUT relay (flags2 bit 0)
    uint8_t imu_orient_code;        // #390: b2r code 0-23; LORA2_ORIENT_CODE_NONE = none
    uint8_t imu_orient_mode;        // #390: LORA2_OMODE_* (0 = not reported)
    uint8_t gnss_imu;               // v6 SLOW status bits 0-1: the gnss-sdr-dev board's
                                    // IMU aiding, a SensorHealthState (0 = not reported)
    uint8_t mount;                  // SLOW status bits 2-3 (#1755): an AUTO mounting's
                                    // pad confirmation, a SensorHealthState (0 = not reported)
    uint8_t no_gnss_why;            // SLOW status bits 4-5: why the navigation filter started
                                    // without GNSS, FCS_NO_GNSS_WHY_* (0 = not reported)
    bool listen_turns;              // SLOW status bit 6: takes listening turns while it hops
                                    // at this modulation (LoraHopSchedule.h)
    uint8_t region;                 // v7 SLOW byte 23: the LoRa region the rocket transmits
                                    // under (LoraRegion.h; 0 = not reported, a v6/v5 rocket)
    uint8_t pyro;                   // v8 SLOW byte 24: LORA_PYRO_*, which charges fired. 0 from
                                    // an older rocket too: lora_pyro::Kept knows which it is
    uint16_t flight_id;             // v8 SLOW bytes 25-26 (#2210): the flight ID. 0 = no flight
                                    // prepared since the rocket started, or an older rocket
} LoRaDataSI;


// ### Register Read Addressess ###
static constexpr uint8_t REG_MMC5983MA_DATA = 0x00;
static constexpr uint8_t REG_BMP585_DATA    = 0x01;
static constexpr uint8_t REG_GNSS_DATA      = 0x02;
static constexpr uint8_t REG_ISM6HG256_DATA = 0x03;
static constexpr uint8_t REG_POWER_DATA     = 0x04;
static constexpr uint8_t REG_NONSENSOR_DATA = 0x05;
static constexpr uint8_t REG_DATA_READY     = 0x06;
static constexpr uint8_t REG_LOG_STATE      = 0x07;
static constexpr uint8_t REG_TEST           = 0x08;

// ### Message Types from In ESP32 ###
// 0xA0-0xFD are all assigned (see the note at CONFIG_REPORT_MSG).  New FC→OC
// records open the 0x90-0x9F block instead.  Nothing on any link gates on the
// RANGE of a type byte: the OC admits types by isKnownMessageType() and every
// .bin decoder skips a type it does not know, so a code below 0xA0 is as valid
// as one above it.  Keep 0x00-0x08 clear — that is the I2C register space.
static constexpr uint8_t GNSS_SAT_MSG        = 0x90;  // FC→OC over I2S: GNSSSatData, per-satellite C/N0 at every GNSS
                                                      // epoch, straight to the log.  VARIABLE length: 10 + 6*num_blocks
                                                      // bytes (gnssSatWireSize), never sizeof.
// FC→OC over I2S: GNSSSatData again, the L5 band's signals of a raw receiver
// (its GNSS_SAT_MSG holds the L1 band's), once a second on the ground only;
// logged, and to the app behind 0xD4. In the 0x70 block, after the ascent
// records: 0x80-0xFD are full (see SUPPLY_STATUS_MSG).
static constexpr uint8_t RAW_NAV_STATUS_MSG  = 0x75;  // FC→OC over I2S: RawNavStatusData, 1 Hz on the ground; logged, and to the app behind 0xD5
static constexpr uint8_t GNSS_SAT_L5_MSG     = 0x74;  // FC→OC over I2S: GNSSSatData, a raw receiver's L5 band, 1 Hz on the ground
static constexpr uint8_t FIN_STATUS_MSG      = 0x76;  // FC→OC over I2S: 22-byte FinStatusData, 5 Hz in flight, log-only
static constexpr uint8_t FLIGHT_STABILIZATION_ID_MSG     = 0x77;  // FC→OC over I2S: 44-byte FlightStabilizationIdData, 500 Hz while IMU log <= 3840 Hz, log-only
// OC→FC: end a restored flight on the operator's explicit request (#1176
// step 6).  Carries no payload — the FC decides whether to honour it, and it
// is a code rather than a flag only because the pending-command channel is a
// single byte.
//
// In the 0x90 block, not 0xFC. An earlier draft took 0xFC on the grounds that
// its only other user is a base-station log record in a namespace that never
// reaches this wire — true, but #1183 had already ruled 0xA0-0xFD full for
// exactly that reason and opened this block. One convention beats two
// defensible ones.
static constexpr uint8_t RECOVERY_END_PENDING = 0x91;

// FC→OC over I2S: FcStatusData, the FC's own truth about hardware the OC can
// otherwise only *request*.  ~5 Hz (#1154 item 4).
//
// In the 0x90 block for the reason RECOVERY_END_PENDING gives, and at 5 Hz for
// a measured one.  The obvious home was a bit in NonSensorData, and that does
// not fit: NonSensorData ships at 500 Hz, so one byte there costs 500 B/s, and
// the guided-coast I2S budget was already at 94.8% of the 176,400 B/s link
// with 390 B/s to spare.  Adding it measured 95.06% and tripped the 0.95 guard
// in test_i2s_link_budget, whose whole point is that above the line
// enqueueI2STx starts dropping frames and says nothing.  A camera bit changes
// a few times per flight; sending it 500 times a second was never the right
// shape.  At 5 Hz the same signal costs well under 100 B/s.
static constexpr uint8_t FC_STATUS_MSG       = 0x92;

// FC→OC over I2S: several IMU samples in one frame (#1485).  Sending one frame
// per sample paid 8 bytes of framing on every 22-byte record and one queue
// item, one CRC and one DMA write each, which the mini's ESP32-S3 could not
// keep up with at 3,840 Hz.  The OC unpacks every batch into ordinary
// ISM6HG256_MSG frames before its dedup and logger, so the flight log and
// every .bin decoder keep seeing one 0xA2 record per sample.
static constexpr uint8_t ISM6_BATCH_MSG      = 0x93;  // FC→OC over I2S: a count byte, then that many ISM6HG256Data records.
                                                      // VARIABLE length: 1 + 22*count bytes (ism6BatchWireSize), count 1..ISM6_BATCH_MAX.
static constexpr uint8_t ISM6_BATCH_MAX      = 10;

// FC→OC over I2S: the GNSS receiver's raw RTCM3 frames, verbatim, straight to
// the log.  On the mini that is the LC86G's MSM7 ($PAIR432,1): per satellite
// the pseudorange, carrier phase, Doppler, C/N0 and lock time, one epoch a
// second as ~5 frames; and its broadcast ephemeris ($PAIR436,1: 1019, 1020,
// 1042, 1044, 1046), one message a second round-robin over the satellites it
// has.  Together, everything needed to recompute the receiver's solution.
// Logged raw, not decoded, so a flight can be
// reconstructed later with any RTCM3 tool: the frames of a log joined in order
// ARE a standard .rtcm3 stream (Data_Analysis/extract_gnss_rtcm.py), and
// nothing the module said is lost to a struct layout.  Every frame whose CRC-24Q
// checks is sent, MSM7 or not.
//
// VARIABLE length: GnssRtcmHeader (5 B) + up to GNSS_RTCM_MAX_CHUNK frame
// bytes.  A frame longer than one chunk (an MSM7 with 14+ satellites of one
// constellation) goes as consecutive parts with the same time_us; the reader
// joins them.  No-op on u-blox boards, whose driver emits none.
//
// On the V9 with a Septentrio mosaic-G5 (TR_GNSS_DRIVER_MOSAIC) the same
// record carries that receiver's own output instead: every SBF block whose
// CRC checks, verbatim from "$@" ("$@" vs 0xD3 tells a reader which).  The
// G5 has no RTCM3 output, and SBF carries more: per signal the pseudorange,
// carrier phase, Doppler, C/N0 and lock time (MeasEpoch, 20 Hz), the
// receiver's own noise estimates and multipath corrections (MeasExtra,
// 20 Hz), its fix (PVTGeodetic, 20 Hz), status at 1 Hz and the navigation
// data.  The blocks joined in order ARE a standard .sbf file
// (Data_Analysis/extract_gnss_sbf.py).  A block takes up to 15 parts
// (GNSS_SBF_MAX_FRAME); MeasEpoch and MeasExtra take 7-9.
//
// On the V9 and V10 with TinkerRocket's gnss-sdr-dev board on J1 it is that
// board's RTCM3, every frame as on the mini: MSM7 1077/1097/1127 each epoch
// (100 Hz in its measurement mode), TinkerRocket's message 4001 after each
// epoch (sub-type 1) and each fix (sub-type 2), and its ephemerides
// (1019/1046/1042), about 400 frames and 40-55 kB a second. The flight
// computer also logs here every frame it sent the board, TinkerRocket's
// message 4002 (TR_GNSSReceiverSdr_Serial/SdrAid.h), each whole in one
// record, time_us when it went out: a flight image's flight phase (sub-type
// 3 alone, about one a second and three more after each change), a bench
// image's (TR_BENCH_SDR_AID) P1 script, every sub-type, about 16 a second.
// Only the flight computer sends 4002 and only the board 4001, so the number
// gives the direction.
static constexpr uint8_t GNSS_RTCM_MSG      = 0x95;  // FC→OC over I2S: GnssRtcmHeader + the GNSS receiver's own frame (RTCM3 or SBF)
                                                      // (or one part of it), straight to the log.  VARIABLE length.

// FC→OC over I2S: the raw-GNSS shadow filter's state (#1600), 10 Hz while it
// runs (see RawGnssEkfData).  LC86G boards only; no-op elsewhere.
static constexpr uint8_t RAW_GNSS_EKF_MSG    = 0x96;  // FC→OC over I2S: RawGnssEkfData, the raw-GNSS shadow filter at 10 Hz, straight to the log.

// The pad calibration (#1600 phase 5).  The app's "Pad calibration" (BLE
// command 75) runs the gyro/accel window GYRO_CAL_CMD runs, and hands the
// flight computer the GPS broadcast ionosphere for the raw-GNSS filter
// (PadCalConfigData).  Progress comes back as PadCalStatusData.
static constexpr uint8_t PAD_CAL_PENDING     = 0x97;  // OC→FC: pad calibration; PadCalConfigData follows as PAD_CAL_CONFIG_MSG
static constexpr uint8_t PAD_CAL_CONFIG_MSG  = 0x98;  // OC→FC: 10-byte PadCalConfigData
static constexpr uint8_t PAD_CAL_STATUS_MSG  = 0x99;  // FC→OC over I2S: PadCalStatusData, 1 Hz on the ground; logged, and relayed to the app
                                                      // behind a 0xD0 file_ops discriminator.
// FC→OC over I2S: the receiver's fix and its raw measurements checked against
// the IMU for physically impossible motion (#1508), one GnssCheckData per fix
// the raw-GNSS shadow judged; straight to the log.  LC86G boards only.
static constexpr uint8_t GNSS_CHECK_MSG      = 0x9A;
// FC→OC over I2S: the raw-GNSS filter's attitude 1-sigma and IMU bias
// estimates (RawGnssAttData), beside each RAW_GNSS_EKF_MSG record, 10 Hz while
// it runs; straight to the log.  LC86G boards only.
static constexpr uint8_t RAW_GNSS_ATT_MSG    = 0x9B;
static constexpr uint8_t IMU_TEMP_MSG        = 0x9C;  // FC→OC over I2S: Ism6TempData, the IMU's die temperature once a
                                                      // second; straight to the log.
static constexpr uint8_t GNSS_CLOCK_MSG      = 0x9D;  // FC→OC over I2S: GnssClockData, the MCU clock against GPS time
                                                      // each time its line moves (~1 Hz); straight to the log.  LC86G
                                                      // boards, and the V9 with a mosaic-G5 (from its 1PPS: GCL_PPS),
                                                      // and the V9 or V10 with the gnss-sdr-dev board (its epochs).
static constexpr uint8_t PAD_CONTEXT_MSG     = 0x9E;  // FC→OC over I2S: PadContextHeader + its kind's body, what a
                                                      // replay needs from the pad, once after launch; straight to the
                                                      // log.  VARIABLE length.
static constexpr uint8_t HEADING_FIT_MSG     = 0x9F;  // FC→OC over I2S: HeadingFitData, the heading from thrust, each
                                                      // fit (~1 Hz in flight); straight to the log.  LC86G boards
                                                      // with the fit on.  The 0x90 block's last code.

static constexpr uint8_t OUT_STATUS_QUERY    = 0xA0;
static constexpr uint8_t GNSS_MSG            = 0xA1;
static constexpr uint8_t ISM6HG256_MSG       = 0xA2;
static constexpr uint8_t BMP585_MSG          = 0xA3;
static constexpr uint8_t MMC5983MA_MSG       = 0xA4;
static constexpr uint8_t NON_SENSOR_MSG      = 0xA5;
static constexpr uint8_t POWER_MSG           = 0xA6;
static constexpr uint8_t START_LOGGING       = 0xA7;
static constexpr uint8_t END_FLIGHT          = 0xA8;
static constexpr uint8_t OUT_STATUS_RESPONSE = 0xA9;
static constexpr uint8_t CAMERA_START        = 0xAA;
static constexpr uint8_t CAMERA_STOP         = 0xAB;
// 0xAC / 0xAD: retired (were SOUNDS_ENABLE / SOUNDS_DISABLE; the piezo is
// gone).  Do not reuse: a down-level OC can still serve them to the FC.
static constexpr uint8_t SERVO_CONFIG_PENDING = 0xAE;
static constexpr uint8_t PID_CONFIG_PENDING   = 0xAF;
static constexpr uint8_t SERVO_CONFIG_MSG     = 0xB0;
static constexpr uint8_t PID_CONFIG_MSG       = 0xB1;
static constexpr uint8_t SERVO_CTRL_ENABLE    = 0xB2;
static constexpr uint8_t SERVO_CTRL_DISABLE   = 0xB3;
static constexpr uint8_t SIM_CONFIG_PENDING   = 0xB4;
static constexpr uint8_t SIM_CONFIG_MSG       = 0xB5;
static constexpr uint8_t SIM_START_CMD        = 0xB6;
static constexpr uint8_t SIM_STOP_CMD         = 0xB7;
static constexpr uint8_t GROUND_TEST_START   = 0xB8;
static constexpr uint8_t GROUND_TEST_STOP    = 0xB9;
static constexpr uint8_t GYRO_CAL_CMD        = 0xBA;
static constexpr uint8_t GAIN_SCHED_ENABLE   = 0xBB;
static constexpr uint8_t GAIN_SCHED_DISABLE  = 0xBC;
static constexpr uint8_t SERVO_TEST_PENDING  = 0xBD;
static constexpr uint8_t SERVO_TEST_MSG      = 0xBE;
static constexpr uint8_t SERVO_TEST_STOP     = 0xBF;
static constexpr uint8_t ROLL_PROFILE_PENDING = 0xC0;
static constexpr uint8_t ROLL_PROFILE_MSG     = 0xC1;
static constexpr uint8_t ROLL_PROFILE_CLEAR   = 0xC2;
static constexpr uint8_t SERVO_REPLAY_PENDING = 0xC3;
static constexpr uint8_t SERVO_REPLAY_MSG     = 0xC4;
static constexpr uint8_t SERVO_REPLAY_STOP    = 0xC5;
static constexpr uint8_t ROLL_CTRL_CONFIG_PENDING = 0xC6;
static constexpr uint8_t ROLL_CTRL_CONFIG_MSG     = 0xC7;
static constexpr uint8_t FLIGHT_STABILIZATION_ENABLE          = 0xC8;
static constexpr uint8_t FLIGHT_STABILIZATION_DISABLE         = 0xC9;
static constexpr uint8_t FLIGHT_STABILIZATION_TELEM_MSG       = 0xCA;
static constexpr uint8_t CAMERA_CONFIG_PENDING    = 0xCB;
static constexpr uint8_t CAMERA_CONFIG_MSG        = 0xCC;
static constexpr uint8_t PYRO_CONFIG_PENDING      = 0xCD;
static constexpr uint8_t PYRO_CONFIG_MSG          = 0xCE;  // OC→FC: 76-byte PyroConfigFrame (PyroConfigData + ascent limits)
static constexpr uint8_t PYRO_CONT_TEST           = 0xCF;  // momentary arm → read continuity → disarm
static constexpr uint8_t PYRO_FIRE_TEST            = 0xD0;  // test-fire a pyro channel from app
static constexpr uint8_t IIS2MDC_MSG          = 0xD1;  // new-PCB IIS2MDC magnetometer raw frame
static constexpr uint8_t SNAPSHOT_MSG         = 0xD2;  // FlightSnapshotData — FC→OC over I2S during INFLIGHT,
                                                       // and OC→FC over I2C as the response to GET_FLIGHT_SNAPSHOT
static constexpr uint8_t GET_FLIGHT_SNAPSHOT  = 0xD3;  // FC→OC: request the latest snapshot from the OC's store at boot (RAM cache + NAND tail-scan; MRAM slot on V7/V8 — #846)

// --- One-shot actuating commands (#1105) ---
// The OC→FC commands whose DELIVERY moves or energises hardware, or starts an
// autonomous sequence: a deployment-channel test fire, the momentary ARM of a
// continuity test, a servo test or replay, the fin ground test, a simulated
// flight. Every other command sets state — a config, a desired camera
// state, a cal step, a stop — and is idempotent to deliver twice.
//
// The distinction matters at an FC session boundary. The OC repeats a served
// command for CMD_REPEAT_LIMIT polls and advances only on polls it receives,
// so an FC reset inside that window freezes the serving slot; the rebooted FC
// then reads the same command with a zeroed dedup key and would execute it a
// second time — for PYRO_FIRE_TEST a second ARM + FIRE pulse with no operator
// action, after a gap bounded only by the FC's downtime. Delivering a config
// across that boundary is harmless and wanted (a connect-time sync queues
// across power-on by design, #366); delivering one of THESE is never wanted,
// because the operator issued it to a session that no longer exists.
//
// Both ends consult this list. The FC executes one only on a 0 -> cmd edge it
// observed THIS boot (flight_computer oc_cmd_session_gate.h); the OC retires
// them from its serving slot and queue when the FC reports a boot
// (out_computer cmd_queue_session_policy.h). Deliberately NOT here: the stop
// commands (a stop must never be refused), the mag/sensor-cal and OTA session
// commands (state entries with their own session handling, no hardware
// motion), and CAMERA_START (a desired state the OC re-asserts anyway).
static inline constexpr bool cmdIsOneShotActuating(uint8_t cmd)
{
    return cmd == PYRO_FIRE_TEST ||
           cmd == PYRO_CONT_TEST ||
           cmd == SERVO_TEST_PENDING ||
           cmd == SERVO_REPLAY_PENDING ||
           cmd == GROUND_TEST_START ||
           cmd == SIM_START_CMD;
}

// --- Magnetometer hard-iron cal (issue #96) ---
// OC→FC commands (passed via I2C as setPendingCommand byte) and a single
// FC→OC status message that carries either live progress or the final fit.
static constexpr uint8_t MAG_CAL_START        = 0xD4;  // OC→FC: enter MAG_CALIBRATION + begin sampling
static constexpr uint8_t MAG_CAL_ABORT        = 0xD5;  // OC→FC: drop sampling, return to READY
static constexpr uint8_t MAG_CAL_ACCEPT       = 0xD6;  // OC→FC: program new offsets, enter VERIFYING
static constexpr uint8_t MAG_CAL_RETRY        = 0xD7;  // OC→FC: discard fit, restart sampling
static constexpr uint8_t MAG_CAL_STATUS_MSG   = 0xD8;  // FC→OC: live progress / final result (MagCalStatusData)
static constexpr uint8_t MAG_CAL_COMPUTE_FIT  = 0xD9;  // OC→FC: run sphere fit on current buffer, transition to REVIEW
// User-driven verify (replaces the original 5 s auto-timeout) — see #148
// for the UX rationale.  After ACCEPT puts the FC into VERIFYING, the
// user rotates the rocket and watches a live min/max readout on iOS;
// they tap "Done" when satisfied (sends DONE) or "Retry verification"
// to clear the min/max accumulators and continue (sends RESET).  A 60 s
// safety timeout is still armed on the FC in case the user just walks
// away — without it the chip could sit with unverified offsets forever.
static constexpr uint8_t MAG_CAL_VERIFY_DONE  = 0xDD;  // OC→FC: evaluate verify gates now; pass→APPLIED, fail→REVIEW
static constexpr uint8_t MAG_CAL_VERIFY_RESET = 0xDE;  // OC→FC: clear verify min/max/coverage, stay in VERIFYING
// #148 — user-override save.  The iOS Verifying screen evaluates the
// gates locally (it has the same |B| stream as the FC).  When the user
// taps Save, iOS sends either VERIFY_DONE (when all gates green —
// firmware re-checks for safety) or FORCE_APPLY (when some gates red —
// user explicitly accepts a borderline cal).  FORCE_APPLY skips the
// gate evaluation entirely and writes NVS unconditionally.
static constexpr uint8_t MAG_CAL_FORCE_APPLY  = 0xDF;

// --- App-driven mag cal apply / read (issue #132) ---
// The apps keep a board's saved cal with the board, whatever rocket it
// flies in.  On connect they push it back into FC NVS (APPLY) or, with none
// saved, read what's already there (READ).  Both bypass the cal flow entirely
// — no sphere fit, no MAG_CALIBRATION state transition.
static constexpr uint8_t MAG_CAL_APPLY_PENDING = 0xDA;  // OC→FC: payload follows as MAG_CAL_APPLY_MSG
static constexpr uint8_t MAG_CAL_APPLY_MSG     = 0xDB;  // 14-byte MagCalApplyData payload
static constexpr uint8_t MAG_CAL_READ          = 0xDC;  // OC→FC: publish current NVS cal as a status frame

// --- App-driven sensor cal apply / read (issue #132) ---
// The on-pad "Calibrate Sensors" routine produces a gyro zero-rate bias and
// a high-g accel bias.  Mirroring mag cal, the apps keep both with the board
// and push them back on connect (APPLY) or read what's stored (READ).  The
// low-g accelerometer is this cal's reference, not corrected by it; its own
// offset is the six-face hand calibration's (ACC_CAL_*, below).
//
// These three OC→FC codes originally sat at 0xDD/0xDE/0xDF, which ALIAS the
// mag-cal MAG_CAL_VERIFY_DONE/RESET/FORCE_APPLY codes above.  The FC's
// command dispatch is a flat if/else-if chain that matched the mag-cal
// branch first, so the SENSOR_CAL_* branches were dead code and a
// connect-time SENSOR_CAL_READ (0xDF) was refused on the FC as
// MAG_CAL_FORCE_APPLY ("force_apply refused: not in MAG_CALIBRATION
// session" — bench, 2026-05-29).  Reassigned to the first free block after
// the OTA relay codes.  NOTE the values are intentionally NOT contiguous
// with SENSOR_CAL_STATUS_MSG (0xE0): 0xE3–0xE7 are reserved for the OTA
// Phase 4 FC relay control codes (OTA_BEGIN_PENDING … OTA_STATUS_MSG, branch
// ota/phase4-fc, #8), so sensor cal jumps to 0xE8.  Keep that block free
// here to avoid re-colliding when ota/phase4-fc merges.  NVS layout is
// unaffected — this is purely the I2C wire-code routing.
static constexpr uint8_t SENSOR_CAL_APPLY_PENDING = 0xE8;  // OC→FC: payload follows as SENSOR_CAL_APPLY_MSG
static constexpr uint8_t SENSOR_CAL_APPLY_MSG     = 0xE9;  // 18-byte SensorCalApplyData payload
static constexpr uint8_t SENSOR_CAL_READ          = 0xEA;  // OC→FC: publish current NVS sensor cal
static constexpr uint8_t SENSOR_CAL_STATUS_MSG    = 0xE0;  // FC→OC: SensorCalStatusData

// --- The low-g accelerometer's hand calibration (#1629; AccelCalApplyData) ---
// 0x90-0x9F and 0xA0-0xFD are full: these open the 0x80 block (nothing on any
// link gates on a type byte's range -- see GNSS_SAT_MSG).  BLE 76/77/78.
static constexpr uint8_t ACC_CAL_APPLY_PENDING = 0x80;  // OC→FC: payload follows as ACC_CAL_APPLY_MSG
static constexpr uint8_t ACC_CAL_APPLY_MSG     = 0x81;  // 12-byte AccelCalApplyData payload
static constexpr uint8_t ACC_CAL_READ          = 0x82;  // OC→FC: publish the stored offset as a status frame
static constexpr uint8_t ACC_CAL_STATUS_MSG    = 0x83;  // FC→OC over I2S: AccelCalStatusData
static constexpr uint8_t ACC_FACE_PENDING      = 0x84;  // OC→FC: average the low-g over one face window
// The high-g's alignment to the low-g (HighGCalApplyData; BLE 80). Answered,
// like 76, with ACC_CAL_STATUS_MSG, which then carries the high-g.
static constexpr uint8_t HG_CAL_APPLY_PENDING  = 0x85;  // OC→FC: payload follows as HG_CAL_APPLY_MSG
static constexpr uint8_t HG_CAL_APPLY_MSG      = 0x86;  // 49-byte HighGCalApplyData payload

// #1658: the out computer names itself in the log. The 0x90 block that the
// other OC→self records use is full, and 0xAC/0xAD are retired codes, so this
// takes the next free one here. See OcIdentityData.
static constexpr uint8_t OC_IDENTITY_MSG       = 0x87;  // OC→self: 68-byte OcIdentityData, ~1 Hz while logging, straight to the log

// The gnss-sdr-dev board's IMU mounting and calibration on its flight board
// (SdrAlignStatusData, SdrAlignCmdData; BLE 83): the board's own report,
// relayed, and the app's commands to it, through the flight computer.
static constexpr uint8_t SDR_ALIGN_STATUS_MSG  = 0x88;  // FC→OC over I2S: 111-byte SdrAlignStatusData, 1 Hz on the ground with the board on J1
static constexpr uint8_t SDR_ALIGN_CMD_PENDING = 0x89;  // OC→FC: payload follows as SDR_ALIGN_CMD_MSG
static constexpr uint8_t SDR_ALIGN_CMD_MSG     = 0x8A;  // OC→FC: 2-byte SdrAlignCmdData payload
// The broadcast ionosphere on its own (BLE cmd 84): the set the app holds,
// offered whenever the rocket's pad calibration status (0xD0) shows an older
// one, so the raw-GNSS filter has it without a gyro calibration. Its payload
// is the pad calibration's own 10-byte PadCalConfigData, sent as
// PAD_CAL_CONFIG_MSG. The FC stores it on the ground, and only when it is
// newer than the stored set (iono_offer_policy.h); no gyro/accel window, no
// restart of the pad average. 0x8B: the last free code in the 0x80 block.
static constexpr uint8_t IONO_SET_PENDING      = 0x8B;  // OC→FC: PadCalConfigData follows as PAD_CAL_CONFIG_MSG

// The ascent channels' limits beyond the tilt when it fires, as the FC holds
// them (PyroAscentReportData), pushed with every config report: the report
// itself is 10 bytes under MAX_PAYLOAD.  The 0x80-0xFD codes are full, so
// the ascent records take 0x71-0x73 in the 0x70 block, after the OC's
// SUPPLY_STATUS_MSG (0x70, #1409); nothing on any link gates on a type byte's
// range -- see GNSS_SAT_MSG.  An OC from before it drops the frame as an
// unknown type, and serves its own copy of what it relayed.
static constexpr uint8_t PYRO_ASCENT_REPORT_MSG = 0x73;  // FC→OC over I2S: 49-byte PyroAscentReportData, with each config report
// The ascent channels' flight record (PyroAscentSettingsData, PyroAscentTraceData), log-only.
static constexpr uint8_t PYRO_ASCENT_TRACE_MSG    = 0x71;  // FC→OC over I2S: 46-byte PyroAscentTraceData, 10 Hz launch to apogee + each phase change
static constexpr uint8_t PYRO_ASCENT_SETTINGS_MSG = 0x72;  // FC→OC over I2S: 93-byte PyroAscentSettingsData, once at launch

// FC→OC over I2S, emitted once at the PRELAUNCH→INFLIGHT transition. A
// snapshot of the active roll-control / IMU settings so the per-flight .bin
// (and the .json the app derives from it) records what actually flew (#165).
static constexpr uint8_t FLIGHT_SETTINGS_MSG = 0xE1;

// OC→self, emitted into the log once per stats interval (~1 Hz) while a
// session is open.  Carries the runtime ring-buffer capacity and peak-fill
// metrics so post-flight analysis can judge how much MRAM the flight
// actually used and whether a smaller / cheaper chip would have fit
// (the MR25H10 is 128 KB; payload here lets us compare against the real
// high-water mark per flight).  v2 (#1659) adds the I2S link's receive
// health and the longest flash stall.  See LogBufferStatsData.
static constexpr uint8_t LOG_BUFFER_STATS_MSG = 0xE2;  // OC→self: 52-byte LogBufferStatsData (28 before #1659), ~1 Hz, straight to the log

// FC→OC over I2C during setup_fc only: 4-byte FcBootStatusData.  Sent before
// the I2S telemetry stream exists, which is the whole point — see
// FcBootStatusData above.  Stops once the FC enters loop_fc().
static constexpr uint8_t FC_BOOT_STATUS_MSG   = 0xFA;  // FC→OC: 4-byte FcBootStatusData, boot progress during setup_fc only
static constexpr uint8_t CONFIG_REPORT_MSG   = 0xFB;  // FC→OC: 222-byte ConfigReportData, everything the app's config
                                                      // readback cannot otherwise see (#915).  PUSHED, not requested —
                                                      // the OC also logs one launch snapshot of this payload (the
                                                      // flight's only record of fin layout + FlightStabilizationConfigData) —
                                                      // see the struct comment.  0xFC/0xFD have since gone to the base
                                                      // station's own log records: 0xA0-0xFD is FULL.  New codes open
                                                      // the 0x90 block — see GNSS_SAT_MSG.

// --- OTA firmware relay to the Flight Computer (#8 Phase 4) ---
// Control plane rides the OC↔FC I2C link: the OC stages OTA_BEGIN_PENDING
// (with the OTA_BEGIN_MSG payload) / OTA_FINISH_CMD / OTA_ABORT_CMD as
// pending commands, the FC pulls them on its poll. The FC reports progress
// back over I2S via OTA_STATUS_MSG (Layer 2). The image bytes themselves
// travel over the reconfigured I2S link (Phase 4 Layer 3), not here.
static constexpr uint8_t OTA_BEGIN_PENDING   = 0xE3;  // OC→FC: OTA_BEGIN_MSG payload follows
static constexpr uint8_t OTA_BEGIN_MSG       = 0xE4;  // [size:4 LE][sha256:32] = 36 bytes
static constexpr uint8_t OTA_FINISH_CMD      = 0xE5;  // OC→FC: finalize + verify + reboot
static constexpr uint8_t OTA_ABORT_CMD       = 0xE6;  // OC→FC: abort session
static constexpr uint8_t OTA_STATUS_MSG      = 0xE7;  // FC→OC: OtaRelayStatusData. Rides I2S in
                                                      // Layer 2; once the link flips for the image
                                                      // pump it rides I2C instead (FC master write).
// Image-pump frame (Layer 3): OC→FC over the *flipped* I2S link (OC master TX,
// FC slave RX). Payload = [offset:4 LE][image bytes:N]; the FC writes each by
// offset, ignoring stale-repeat offsets (< bytes_written) so an I2S underrun
// that replays a DMA buffer can't corrupt the image. 0xE8-0xEA are sensor cal.
static constexpr uint8_t OTA_DATA_CHUNK      = 0xEB;

// FC→OC: firmware version string (null-terminated, <=31 chars), pushed by the
// FC every ~2 s over I2C. The OC caches it and relays it to the app as a small
// "fc_identity" config JSON. Lets the app detect a *FC* OTA rollback by comparing
// the FC's real running version — the OC's own "fw" never changes on an FC-only
// update, which is why the connected-device version check false-positived (#8).
static constexpr uint8_t FC_IDENTITY         = 0xEC;

// --- Board→rocket mounting orientation setting (app → OC → FC) ---
// Two-phase like CAMERA_CONFIG: the OC stages ORIENT_CONFIG_PENDING with an
// ImuOrientConfigData payload readable as ORIENT_CONFIG_MSG.  The OC also
// re-stages a stored MANUAL setting whenever the FC's status query reports a
// different mapping (e.g. after an FC reboot fell back to auto), so manual
// roll clocking survives power cycles without the app connected.
static constexpr uint8_t ORIENT_CONFIG_PENDING = 0xED;  // OC→FC: payload follows as ORIENT_CONFIG_MSG
static constexpr uint8_t ORIENT_CONFIG_MSG     = 0xEE;  // 1-byte ImuOrientConfigData
static constexpr uint8_t FLIGHT_STABILIZATION_CONFIG_PENDING = 0xEF;  // OC→FC: payload follows as FLIGHT_STABILIZATION_CONFIG_MSG
static constexpr uint8_t FLIGHT_STABILIZATION_CONFIG_MSG     = 0xF0;  // 70-byte FlightStabilizationConfigFrame
static constexpr uint8_t FIN_CONFIG_PENDING      = 0xF2;  // OC→FC: payload follows as FIN_CONFIG_MSG
static constexpr uint8_t FIN_CONFIG_MSG          = 0xF3;  // 18-byte FinConfigData
// IMU logging rate (user setting, BLE cmd 67): the ISM6HG256 ODR the FC
// programs for all three channels (low-g XL / high-g XL / gyro) and logs
// at. Whitelisted to 960/1920/3840 Hz — the chip's ODR ladder steps that
// the 44100 Hz I2S link can carry (3840 ≈ 156 of 176 KB/s framed).
static constexpr uint8_t IMU_RATE_CONFIG_PENDING = 0xF5;  // OC→FC: payload follows as IMU_RATE_CONFIG_MSG
static constexpr uint8_t IMU_RATE_CONFIG_MSG     = 0xF6;  // 2-byte ImuRateConfigData
// GNSS log detail (user setting, BLE cmd 79): how much of the mosaic-G5's SBF
// the FC logs, and so how fast the IMU may run beside it (GnssLogConfigData).
// 0xA0-0xFD and the 0x90 block are full, 0x80-0x84 are the accelerometer
// calibration's (#1637, on main after this branch was cut) and 0x9F is held
// by branches not merged yet, so this pair takes the top of the 0x80 block.
static constexpr uint8_t GNSS_LOG_CONFIG_PENDING = 0x8E;  // OC→FC: payload follows as GNSS_LOG_CONFIG_MSG
static constexpr uint8_t GNSS_LOG_CONFIG_MSG     = 0x8F;  // OC→FC: 1-byte GnssLogConfigData
// GNSS antenna offset (user setting, BLE cmd 81): where the GNSS antenna sits
// from the FC's IMU, if the owner measured it (AntennaOffsetConfigData). The
// next pair down from the GNSS log's.
static constexpr uint8_t ANTENNA_CONFIG_PENDING  = 0x8C;  // OC→FC: payload follows as ANTENNA_CONFIG_MSG
static constexpr uint8_t ANTENNA_CONFIG_MSG      = 0x8D;  // OC→FC: 7-byte AntennaOffsetConfigData
// Drift-Cast flight stabilization aim point (#435, BLE cmd 28): OC→FC two-phase like the
// other config pairs.  Payload is byte-for-byte the app's 20-byte
// {lat f64, lon f64, alt f32} LE frame (FlightStabilizationPointData).  0xF7-0xFD were
// free — the contiguous config block ended at 0xF6; stay clear of 0xFE/0xFF
// (LoRa-namespace sentinels, a separate code space, but don't tempt fate).
static constexpr uint8_t FLIGHT_STABILIZATION_POINT_PENDING  = 0xF7;  // OC→FC: payload follows as FLIGHT_STABILIZATION_POINT_MSG
static constexpr uint8_t FLIGHT_STABILIZATION_POINT_MSG      = 0xF8;  // 20-byte FlightStabilizationPointData

// #402: FC→OC over I2C, sent as a master WRITE (writes still work while the
// slave TX ring is desynced by an aborted read).  On receipt the OC resets its
// V2 slave device to flush the residue; the FC guarantees a bus-idle window by
// suspending ALL polling for I2C_RESYNC_GRACE_MS after sending, so the reset
// can never race an in-flight read (the #279 constraint).  No payload.
static constexpr uint8_t I2C_TX_RESYNC           = 0xF4;

// I2S sample rate of the FC->OC telemetry link.  Bandwidth = rate * 4 bytes
// (16-bit stereo, raw byte transport), so 88200 carries 352,800 B/s.  One
// shared constant, like the OTA rate below, so the FC's master clock and the
// OC's slave setup cannot disagree: both config.h files take their
// I2S_SAMPLE_RATE from here.
//
// History: 22050 until the IMU went 960 -> 1920 Hz, then 44100.  88200 for
// the 7680 Hz IMU rate (#1485): its batched records alone need ~176 KB/s,
// which is the whole of the 44100 link.  The OC slave samples BCLK with an
// internal clock set 8x above the rate it was configured for, so an OC set
// for 88200 still reads an FC clocking at 44100 — the order that matters
// when the two are updated one at a time (the OC first).
static constexpr uint32_t I2S_LINK_SAMPLE_RATE_HZ = 88200;

// I2S sample rate for the Layer 3 image pump.  BCLK = rate * 32 (16-bit stereo).
// Counter-intuitively this wants to be SLOW, not fast.  BLE (~6-16 KB/s) is the
// real bottleneck, and the FC writes each received frame to flash (~2-3 ms/frame)
// with its I2S RX effectively blind during that write.  At a fast BCLK the OC's
// per-chunk burst outruns the FC: the frames after the first arrive while it's
// mid-flash-write and are dropped, and the forward-only pump can't resend them
// (bench 2026-05-31: stuck at bytes_written=212, every later frame logged as a
// "gap").  ~50 KB/s spaces frames ~4 ms apart — longer than one flash write — so
// the FC catches every frame, while still far exceeding the BLE feed rate.  Both
// OC and FC read this one constant so the master/slave clock can't drift.
// Bench-tunable (#15); the doc's 2.5 MHz target assumed I2S was the bottleneck.
static constexpr uint32_t OTA_I2S_SAMPLE_RATE_HZ = 12500;  // ~50 KB/s, ~400 kHz BCLK

// OtaRelayStatusData.state values (FC→OC). The OC maps these to the iOS
// ota_status JSON strings it already sends for local (OC/BS) OTA.
static constexpr uint8_t OTA_RELAY_READY         = 1;  // begin OK, ota_1 erased, ready for image
static constexpr uint8_t OTA_RELAY_WRITING       = 2;  // receiving image (Layer 3)
static constexpr uint8_t OTA_RELAY_READY_TO_BOOT = 3;  // verified, rebooting (Layer 3)
static constexpr uint8_t OTA_RELAY_VERIFY_FAILED = 4;  // begin/verify error (see err)
static constexpr uint8_t OTA_RELAY_ABORTED       = 5;  // session aborted
static constexpr uint8_t OTA_RELAY_DATA_READY    = 6;  // FC flipped to I2S slave-RX; OC may start
static constexpr uint8_t OTA_RELAY_VERIFYING     = 7;  // FINISH accepted; blocking verify running
                                                       // the image pump (Layer 3 flip handshake)

struct __attribute__((packed)) OtaRelayStatusData {
    uint8_t  state;          // OTA_RELAY_* above
    uint8_t  err;            // 0 = none; else TR_OTA_Receiver::Error code
    uint32_t bytes_written;  // progress / final size
};

static constexpr uint8_t LORA_MSG            = 0xF1;

// --- LoRa uplink RX log record (LORA_UPLINK_MSG payload) --------------------
// OC self-emitted, one per uplink packet the radio hands up, logged straight
// into the flight log.
//
// This is the only rocket-side measurement of link quality that exists.  A
// transmitter cannot measure its own downlink, so LoRaData (0xF1) carries no
// RSSI — it gives per-packet LOSS via `seq`, not signal strength.  What the
// rocket CAN measure is the packets coming the other way: the base station's
// ~30 s heartbeat plus any operator command.  Channel reciprocity makes the
// uplink RSSI a good proxy for the downlink path, so a flight whose base
// station log is lost still yields a path-loss history.
//
// Every decode is logged, INCLUDING the ones thrown away.  The low-SNR drops
// are the marginal-link samples — the packets that arrived too weak to trust
// are exactly the evidence you want when asking how close to the floor the
// link was running, and counting them without recording their RSSI throws
// away the interesting half of the distribution.
typedef struct __attribute__((packed))
{
    uint32_t time_us;       // OC esp_timer at RX.  Note this is the OC clock,
                            // NOT the FC time_us the sensor records carry;
                            // the record's position in the log stream is what
                            // ties it to flight time.  Kept anyway because it
                            // shares a clock with LOG_BUFFER_STATS_MSG and is
                            // what lines these up against the base station.
    int16_t  rssi_dbm_x10;  // dBm * 10
    int16_t  snr_db_x10;    // dB * 10
    uint16_t freq_khz_o900; // (MHz - 900) * 1000; covers the whole 902-928 band
    uint8_t  sf;            // spreading factor in use at RX (rendezvous differs)
    uint8_t  cmd;           // uplink command byte, 0 when not parsed that far
    uint8_t  flags;         // LORA_UL_* below
} LoRaUplinkData;
static_assert(sizeof(LoRaUplinkData) == 13, "LoRaUplinkData must be 13 bytes");

// The trailing marker is load-bearing: gen_protocol_reference.py reads the
// SAME-LINE comment, and without it infers "FC → OC" from the _MSG suffix and
// publishes this as a link message, which it never is.
static constexpr uint8_t LORA_UPLINK_MSG     = 0xF9;  // OC→self: 13-byte LoRaUplinkData, one per uplink decode, straight to the log

// --- Pyro fault-current trip log record (PYRO_FAULT_TRIP_MSG payload) -------
// #1553: OC self-emitted, two per trip, straight into the flight log. The OC
// drops arm consent when the INA230 reads the pack over the trip limit, or
// over a sustained-current tier for long enough, while consent is up — a
// shorted e-match or harness mid-pulse — and re-arms once
// the shorted channel's pulse is over (out_computer pyro_fault_trip_policy.h).
// A channel that did nothing in flight leaves no other trace of why.
//
// One record when the trip starts (phase 1, held_ms 0) and one when it
// releases (phase 2), whose peak is the highest reading over the hold.
typedef struct __attribute__((packed))
{
    uint32_t time_us;       // OC esp_timer at the record (the LORA_UPLINK_MSG clock)
    int16_t  peak_counts;   // INA230 shunt register: 2.5 uV/count, 800 counts/A on
                            // R72 (2 mOhm); 32767 = clipped (>= 40.96 A)
    uint16_t trip_index;    // 1 for the first trip this boot
    uint16_t held_ms;       // phase 2: how long consent was held low; 0 in phase 1
    uint8_t  reason;        // ArmConsentPolicy::Reason up at the trip: 1 fire test, 2 flight
    uint8_t  source;        // 1 shunt poll, 2 INA_ALERT edge, 3 shunt poll on
                            // sustained current (18 A x 2 or 11 A x 5 polls)
    uint8_t  phase;         // PYRO_FAULT_PHASE_* below
} PyroFaultTripData;
static_assert(sizeof(PyroFaultTripData) == 13, "PyroFaultTripData must be 13 bytes");

static constexpr uint8_t PYRO_FAULT_PHASE_TRIP    = 1;
static constexpr uint8_t PYRO_FAULT_PHASE_RELEASE = 2;

// 0xA0-0xFD are full; the third OC→self record opens the 0x90 block after
// ISM6_BATCH_MSG. Trailing marker: see LORA_UPLINK_MSG.
static constexpr uint8_t PYRO_FAULT_TRIP_MSG = 0x94;  // OC→self: 13-byte PyroFaultTripData, two per fault-current trip, straight to the log

// --- Supply status log record (SUPPLY_STATUS_MSG payload, #1409) ------------
// OC self-emitted, straight into the flight log, on every board: once a
// second, and at once when PG_RAIL or VBUCK_OK changes. One record for both
// boards, so a log reads the same whichever computer wrote it:
//
//   V10 board: PG_RAIL (U19 pack eFuse power-good, OC GPIO17, low = VBATT
//              off) and VBUCK_OK (OC GPIO34, low = the buck is gone and the
//              board runs on the hold-up cap), and V_SCAP as the flight
//              computer reads it (FcStatusData.scap_mv).
//   Beetle:    V_SCAP as the out computer reads it (#1166). Its VBUCK_OK is
//              on the flight computer, which does not read it, and it has no
//              PG_RAIL, so `lines` says neither is wired.
//
// The falls are counted by an interrupt as well as the 100 Hz poll, so a fall
// shorter than the poll still counts, and they are latched in RTC memory with
// the cap voltage and the out computer's uptime. RTC memory survives a panic,
// watchdog, restart or brownout-detector reset, not a power-on (a sag deep
// enough to reset the chip is one), so the boot after such a reset knows how
// the run before it ended, and every record of that boot carries it (the
// prev_* fields): the pre-launch ring keeps only about a second, so a one-shot
// frame at boot would be gone after a pad wait. That turns "the computer
// rebooted" into "VBATT went off 1.8 s before the out computer went down".
//
// A fall is counted once per high level seen: bounces on a slow edge count
// one. Ages and leads are SUPPLY_MS_NONE when there was no fall.
typedef struct __attribute__((packed))
{
    uint32_t time_us;          // OC esp_timer at the record (the LORA_UPLINK_MSG clock)
    uint8_t  version;          // SUPPLY_STATUS_VERSION
    uint8_t  cause;            // SUPPLY_CAUSE_* bits: which line changed; 0 = the 1 Hz record
    uint8_t  lines;            // SUP_* bits: which lines this board has, and their levels now
    uint8_t  holdup_state;     // the hold-up verdict (the BLE "hu" value, HoldupState); 0 = none
    uint16_t scap_mv;          // V_SCAP at the cap, mV; SUPPLY_SCAP_NONE = no reading
    uint16_t pg_rail_falls;    // PG_RAIL falls since this boot (saturates)
    uint16_t vbuck_ok_falls;   // VBUCK_OK falls since this boot (saturates)
    uint8_t  reset_reason;     // esp_reset_reason() of this boot: how the run before it ended
    uint8_t  prev_flags;       // SUP_PREV_VALID, and the run before's SUP_* lines at its last poll
    uint32_t pg_rail_fall_age_ms;   // ms from the last PG_RAIL fall to this record
    uint32_t vbuck_ok_fall_age_ms;  // ms from the last VBUCK_OK fall to this record
    uint32_t prev_run_ms;           // the run before: the out computer's uptime at its last poll
    uint32_t prev_pg_rail_lead_ms;  // the run before: ms from its last PG_RAIL fall to its end
    uint32_t prev_vbuck_ok_lead_ms; // the run before: ms from its last VBUCK_OK fall to its end
    uint16_t prev_pg_rail_falls;    // the run before: PG_RAIL falls
    uint16_t prev_vbuck_ok_falls;   // the run before: VBUCK_OK falls
    uint16_t prev_scap_mv;          // the run before: its last V_SCAP reading; SUPPLY_SCAP_NONE = none
} SupplyStatusData;
static_assert(sizeof(SupplyStatusData) == 42, "SupplyStatusData must be 42 bytes");

static constexpr uint8_t  SUPPLY_STATUS_VERSION = 1;
static constexpr uint16_t SUPPLY_SCAP_NONE      = 0xFFFF;
static constexpr uint32_t SUPPLY_MS_NONE        = 0xFFFFFFFFu;

// SupplyStatusData.cause: what wrote the record. Both bits can be set.
static constexpr uint8_t SUPPLY_CAUSE_PG_RAIL  = (1u << 0);  // PG_RAIL changed or fell
static constexpr uint8_t SUPPLY_CAUSE_VBUCK_OK = (1u << 1);  // VBUCK_OK changed or fell

// SupplyStatusData.lines, and the low six bits of prev_flags.
static constexpr uint8_t SUP_PG_RAIL_WIRED  = (1u << 0);  // the out computer reads PG_RAIL
static constexpr uint8_t SUP_PG_RAIL_HIGH   = (1u << 1);  // VBATT on
static constexpr uint8_t SUP_VBUCK_OK_WIRED = (1u << 2);  // the out computer reads VBUCK_OK
static constexpr uint8_t SUP_VBUCK_OK_HIGH  = (1u << 3);  // the buck supplies
static constexpr uint8_t SUP_SCAP_SENSE     = (1u << 4);  // this board senses V_SCAP
static constexpr uint8_t SUP_SCAP_FROM_FC   = (1u << 5);  // ... on the flight computer (V10)
// prev_flags only: the RTC latch survived, so the prev_* fields are the run
// before's. Clear on a power-on or the first boot of this firmware.
static constexpr uint8_t SUP_PREV_VALID     = (1u << 7);

// The 0x80, 0x90 and 0xA0-0xFD blocks are full: this opens the 0x70 block.
// Trailing marker: see LORA_UPLINK_MSG.
static constexpr uint8_t SUPPLY_STATUS_MSG = 0x70;  // OC→self: 42-byte SupplyStatusData, 1 Hz and on a supply line change, straight to the log


// ===========================================================================
//  Base-station binary log records
// ===========================================================================
// The base station used to write a 39-column CSV straight to storage, one row
// per received packet, formatting every float on the MCU. That cost ~174 bytes
// per packet (measured over examples/flights/lora_20260705_173025.csv) against
// ~70 for the binary form, and it does not survive the two-frame split well:
// with FAST and SLOW arriving asynchronously, a CSV row is a snapshot of an
// accumulator rather than a record of what was actually received.
//
// So the base station now does what the rocket computer already does — it logs
// the bytes it saw, framed exactly like every other log record
// (TR_I2C_Interface::packMessage: SOF/type/len/CRC16), and the CSV is generated
// on the app side. Same framing means the same walkers and the same tooling.
//
// What the base station knows that the frame does not: when it arrived, how
// strong it was, and which channel it landed on. That is the envelope below;
// everything else is either in the frame or derived from it (lat/lon from ECEF,
// Euler from the quaternion, gap from seq).

typedef struct __attribute__((packed))
{
    uint32_t time_ms;        // BS-relative arrival; the CSV's time_ms column
    int16_t  rssi_dbm_x10;   // dBm * 10  (-1200 = -120.0 dBm); INT16_MIN = unknown
    int16_t  snr_db_x10;     // dB  * 10
    uint32_t rx_freq_hz;     // channel it was received on (hop state)
    // The raw LoRa frame follows immediately: SIZE_OF_LORA_FAST or
    // SIZE_OF_LORA_SLOW bytes (an older version's SLOW frame is shorter, down
    // to SIZE_OF_LORA_SLOW_V5),
    // verbatim, self-describing through its own ver_type. NOT repeated here — the record's length byte gives the frame
    // length as (payload_len - sizeof(BsLoRaRxHeader)), so the two can never
    // disagree the way a duplicated length field can.
} BsLoRaRxHeader;

static_assert(sizeof(BsLoRaRxHeader) == 12, "BsLoRaRxHeader must be 12 bytes");

// Sentinel for "the radio gave us no reading". Distinct from a genuine 0 dBm,
// which is a legal (if implausible) measurement.
static constexpr int16_t BS_RSSI_UNKNOWN = INT16_MIN;

// Hop / session events — the EVENT rows of the old CSV. Free text rather than
// an enum because these are diagnostic breadcrumbs whose vocabulary changes
// with the hop work, and an unknown code is worse than an unknown string.
typedef struct __attribute__((packed))
{
    uint32_t time_ms;
    uint32_t rx_freq_hz;
    uint8_t  text_len;       // bytes of UTF-8 text following, 0..63
    // text follows
} BsEventHeader;

static_assert(sizeof(BsEventHeader) == 9, "BsEventHeader must be 9 bytes");

static constexpr size_t BS_EVENT_TEXT_MAX = 63;

// The trailing marker is load-bearing: gen_protocol_reference.py reads the
// SAME-LINE comment, and without it infers a link direction from the _MSG
// suffix that these do not have.
// Every base-station log opens with the 8 bytes "TRBSLOG" + this version, so a
// reader identifies the file by content rather than by extension and refuses an
// unknown one instead of walking arbitrary bytes as records. Bump on any change
// to the record layouts above.
static constexpr uint8_t BS_LOG_FORMAT_VERSION = 1;
static constexpr size_t  BS_LOG_MAGIC_LEN      = 8;

static constexpr uint8_t BS_LORA_RX_MSG = 0xFC;  // BS→self: BsLoRaRxHeader + the raw LoRa frame, one per received packet
static constexpr uint8_t BS_EVENT_MSG   = 0xFD;  // BS→self: BsEventHeader + UTF-8 text, one per hop/session event

// LoRaUplinkData.flags — the disposition of the decode.  Exactly one of these
// is set; they are separate bits rather than an enum so a reader can mask for
// "anything that reached us" (all of them) vs "acted on" (ACCEPTED).
static constexpr uint8_t LORA_UL_ACCEPTED   = (1u << 0);  // passed every filter, command dispatched
static constexpr uint8_t LORA_UL_SNR_DROP   = (1u << 1);  // under loraMinValidSnrDb for the current SF
static constexpr uint8_t LORA_UL_NID_DROP   = (1u << 2);  // wrong network_id
static constexpr uint8_t LORA_UL_NOT_FOR_US = (1u << 3);  // our network, another rocket_id
static constexpr uint8_t LORA_UL_MALFORMED  = (1u << 4);  // bad sync byte or short frame
static constexpr uint8_t LORA_UL_OWNER_DROP = (1u << 5);  // our network and rocket_id, without our owner's mark (#2157)

// 0.1-unit fixed point, saturating.  NAN and out-of-range readings clamp
// rather than wrap: a garbage RSSI that wraps to a plausible value would be
// indistinguishable from a real one in the log.
static inline int16_t loraPackTenths(float v)
{
    if (!(v > -3276.7f)) return -32767;   // also catches NAN
    if (v > 3276.7f)     return 32767;
    return (int16_t)(v * 10.0f + (v >= 0.0f ? 0.5f : -0.5f));
}

// Camera types
static constexpr uint8_t CAM_TYPE_NONE   = 0;
static constexpr uint8_t CAM_TYPE_GOPRO  = 1;
static constexpr uint8_t CAM_TYPE_RUNCAM = 2;

// Camera config data (1 byte)
typedef struct __attribute__((packed))
{
    uint8_t camera_type;  // CAM_TYPE_NONE, CAM_TYPE_GOPRO, CAM_TYPE_RUNCAM
} CameraConfigData;
static_assert(sizeof(CameraConfigData) == 1, "CameraConfigData must be 1 byte");

// Board→rocket mounting orientation setting (ORIENT_CONFIG_MSG payload).
// IMU_ORIENT_AUTO lets the pad-gravity detect drive the mapping (fine for
// non-controlled flights); a manual TR_Orientation code (0..23) is
// authoritative and also fixes the roll clocking, which gravity cannot
// observe — required when roll control / flight stabilization must know which way the
// control surfaces point.
static constexpr uint8_t IMU_ORIENT_AUTO = 0xFF;
typedef struct __attribute__((packed))
{
    uint8_t setting;  // IMU_ORIENT_AUTO or orientation code 0..23
} ImuOrientConfigData;
static_assert(sizeof(ImuOrientConfigData) == 1, "ImuOrientConfigData must be 1 byte");

// IMU logging rate setting (IMU_RATE_CONFIG_MSG payload).
//
// The fixed ODR steps the firmware can program. 7680 Hz is the chip's top
// step and needs two things a board may not have (#1485): FIFO capture, since
// one read per data-ready edge cannot keep up with a 130 us period, and room
// on the FC->OC link. So a board declares the highest rate it can carry
// (config::IMU_RATE_MAX_HZ, both processors), and every check that accepts a
// USER setting passes it: imuRateSettingValid(hz, max_hz). The 3840 Hz
// default keeps any caller that does not pass one where every board was
// before 7680 existed.
static constexpr uint16_t IMU_RATE_OPTIONS_HZ[] = {960, 1920, 3840, 7680};
static constexpr uint16_t IMU_RATE_BASELINE_MAX_HZ = 3840;  // every board carries this
static constexpr uint16_t IMU_RATE_TOP_HZ          = 7680;  // needs FIFO capture + the fast link

// DYNAMIC logging rates. Sent as sentinels in the SAME 2-byte rate_hz field
// rather than a wider struct: growing ImuRateConfigData would ripple the
// OC/FC config frame, the BLE cmd-67 length check, and every wire test for
// one extra mode. Sentinels sit below the lowest ODR step, so firmware that
// predates a mode rejects it (imuRateSettingValid() == false) and keeps the
// rate it already had, instead of silently reading it as some other ODR.
//
// In a dynamic mode the FC logs at the mode's boost rate from the pad through
// boost and coast, then drops to POST_HZ the moment the deployment detector
// latches (tr::deploymentDetectStep, TR_KinematicChecks/DeploymentDetector.h).
// The rates are ODR-ladder rungs — the ISM6HG256 has no 4000/1000 Hz step —
// so "4k Dynamic" is 3840 then 960 Hz and "8k Dynamic" 7680 then 960 Hz.
//
// Boost rate runs from the pad (not from launch detect) deliberately: an ODR
// switch is staged for the poll task and takes effect on the next DRDY, so
// arming the change AT launch would sample the first milliseconds of boost —
// the highest-jerk part of the flight — at the low rate.  Pad dwell costs no
// flash because pre-launch data lives in the OC's pre-launch ring.
static constexpr uint16_t IMU_RATE_DYNAMIC          = 0;     // "4k Dynamic" (the default)
static constexpr uint16_t IMU_RATE_DYNAMIC_8K       = 1;     // "8k Dynamic" (#1485)
static constexpr uint16_t IMU_RATE_DYNAMIC_BOOST_HZ = 3840;  // 4k Dynamic: pad → deployment
static constexpr uint16_t IMU_RATE_DYNAMIC_8K_BOOST_HZ = 7680;  // 8k Dynamic: pad → deployment
static constexpr uint16_t IMU_RATE_DYNAMIC_POST_HZ  = 960;   // either mode: deployment → landing

typedef struct __attribute__((packed))
{
    uint16_t rate_hz;  // IMU_RATE_DYNAMIC, IMU_RATE_DYNAMIC_8K or one of IMU_RATE_OPTIONS_HZ
} ImuRateConfigData;
static_assert(sizeof(ImuRateConfigData) == 2, "ImuRateConfigData must be 2 bytes");

// True for a FIXED ODR the chip can be programmed to. Deliberately excludes
// the dynamic sentinels: callers that hand a rate straight to the hardware
// (SensorCollector::setIsm6Rate) must never be given a mode value.
constexpr bool imuRateValid(uint16_t hz)
{
    for (uint16_t opt : IMU_RATE_OPTIONS_HZ)
    {
        if (hz == opt) return true;
    }
    return false;
}

constexpr bool imuRateIsDynamic(uint16_t hz)
{
    return hz == IMU_RATE_DYNAMIC || hz == IMU_RATE_DYNAMIC_8K;
}

// The highest ODR a setting ever runs at: a fixed rate is its own, a dynamic
// mode its boost rate. 0 for a value that is not a setting at all.
constexpr uint16_t imuRatePeakHz(uint16_t setting_hz)
{
    if (setting_hz == IMU_RATE_DYNAMIC)    return IMU_RATE_DYNAMIC_BOOST_HZ;
    if (setting_hz == IMU_RATE_DYNAMIC_8K) return IMU_RATE_DYNAMIC_8K_BOOST_HZ;
    return imuRateValid(setting_hz) ? setting_hz : 0;
}

// True for any valid user SETTING — dynamic or a fixed step — that a board
// carrying at most max_hz can fly. This is what the BLE/config intake and the
// NVS loads validate against; imuRateValid() is what the ODR programming
// path validates against.
constexpr bool imuRateSettingValid(uint16_t hz, uint16_t max_hz = IMU_RATE_BASELINE_MAX_HZ)
{
    const uint16_t peak = imuRatePeakHz(hz);
    return peak != 0 && peak <= max_hz;
}

// The ODR a setting resolves to right now. `deployed` is the FC's latched
// deployment flag for the current flight; it is ignored for a fixed setting.
constexpr uint16_t imuRateResolve(uint16_t setting_hz, bool deployed)
{
    if (!imuRateIsDynamic(setting_hz)) return setting_hz;
    return deployed ? IMU_RATE_DYNAMIC_POST_HZ : imuRatePeakHz(setting_hz);
}

// GNSS log detail (GNSS_LOG_CONFIG_MSG payload, BLE cmd 79): what the FC
// logs of a mosaic-G5's SBF or a PX1105R's / PX100's SkyTraq binary.
//   DETAILED (the default): every block or message the receiver sends, as
//     before this setting. The raw measurements are about the IMU's size at
//     3840 Hz, so the IMU stops there (imuRateMaxForGnss).
//   REDUCED: the raw measurements once a second (the mosaic's MeasEpoch and
//     MeasExtra, the SkyTraq 0xE5) and everything else as it comes (the
//     mosaic's PVTGeodetic at 20 Hz, status and navigation blocks; the
//     SkyTraq 0xDF navigation state at 20 Hz and the rest) (gnss_log_policy.h).
//     The IMU flies the board's own limit, 8k included.
// The receiver streams the full set either way to the FC, which parses all of
// it (the raw-GNSS filter flies every epoch), and the mosaic to its own
// microSD card too; only the FC's log is cut. No other receiver has a stream
// this touches (the u-blox sends no raw data, the LC86G's RTCM3 is
// ~0.6 kB/s, and the gnss-sdr-dev board's RTCM3 is logged whole), so for them
// the setting changes nothing.
// Kept like the IMU rate: the OC stores it and relays it, the FC stores it
// and applies it (never INFLIGHT), and both start a fresh board on DETAILED.
static constexpr uint8_t GNSS_LOG_DETAILED = 0;
static constexpr uint8_t GNSS_LOG_REDUCED  = 1;

typedef struct __attribute__((packed))
{
    uint8_t setting;  // GNSS_LOG_DETAILED or GNSS_LOG_REDUCED
} GnssLogConfigData;
static_assert(sizeof(GnssLogConfigData) == 1, "GnssLogConfigData must be 1 byte");

constexpr bool gnssLogSettingValid(uint8_t setting)
{
    return setting == GNSS_LOG_DETAILED || setting == GNSS_LOG_REDUCED;
}

// For log lines.
constexpr const char* gnssLogName(uint8_t setting)
{
    return setting == GNSS_LOG_DETAILED ? "detailed"
         : setting == GNSS_LOG_REDUCED  ? "reduced"
         : "?";
}

// GNSS antenna offset (ANTENNA_CONFIG_MSG payload, BLE cmd 81): the GNSS
// antenna's phase centre from the FC's IMU, where the owner measured it, in
// the BOARD's own frame (FLU: +X, +Y, +Z as the board carries them, Z out of
// the component side), mm. The FC turns it into the rocket's frame with the
// mounting it applies to the IMU (b2r), so the setting holds whatever the
// mounting -- an auto-detected roll clocking included. Unknown (known 0, the
// default) is the antenna nobody measured: the navigation filter allows for
// one up to 0.3 m from the IMU (the raw-GNSS images' flight safeguards).
// Known, the raw-GNSS filter (every TR_RAW_NAV_P4 image while it flies: the
// mosaic-G5, the PX1105R, the GNSS board) predicts every Doppler and
// pseudorange at the antenna (TR_RawGnssEKF.h lever_on), with a few cm of
// uncertainty on the value. Kept like the GNSS log: the OC stores it and
// relays it, the FC stores it (every board but the Beetle V2's, whose offset
// is built in) and applies it,
// never INFLIGHT (one that arrives then is held until the FC is not); both
// start a fresh board on unknown. The FC reports its own (ConfigReportData
// v4); the OC's readback serves it once the FC took what was sent and keeps it.
static constexpr int16_t ANTENNA_OFFSET_MAX_MM = 2000;   // each component's size at most

typedef struct __attribute__((packed))
{
    uint8_t known;   // 0 unknown (the default; x, y, z 0), 1 measured
    int16_t x_mm;    // the IMU to the antenna's phase centre, board X
    int16_t y_mm;    //   board Y
    int16_t z_mm;    //   board Z (out of the component side)
} AntennaOffsetConfigData;
static_assert(sizeof(AntennaOffsetConfigData) == 7, "AntennaOffsetConfigData must be 7 bytes");

// A setting the FC and OC take: known 0 with every component 0, or known 1
// with each component within ANTENNA_OFFSET_MAX_MM.
constexpr bool antennaOffsetValid(const AntennaOffsetConfigData& a)
{
    return a.known == 0 ? (a.x_mm == 0 && a.y_mm == 0 && a.z_mm == 0)
         : a.known == 1 && a.x_mm >= -ANTENNA_OFFSET_MAX_MM && a.x_mm <= ANTENNA_OFFSET_MAX_MM &&
               a.y_mm >= -ANTENNA_OFFSET_MAX_MM && a.y_mm <= ANTENNA_OFFSET_MAX_MM &&
               a.z_mm >= -ANTENNA_OFFSET_MAX_MM && a.z_mm <= ANTENNA_OFFSET_MAX_MM;
}

// The fastest IMU rate a board flies with this GNSS receiver and GNSS log
// setting. The mosaic-G5's SBF blocks (MeasEpoch, MeasExtra and PVTGeodetic
// at 20 Hz: ~66 kB/s on a 33-satellite sky) share the FC->OC link and the
// OC's flash with the IMU. At 7680 Hz the link would run at ~92 %
// (test_i2s_link_budget, budgeted at 130 signals) and the log would outrun
// the OC's ~310 kB/s flash drain (measured 221 kB/s at 3840 Hz with the SBF
// on the Goblin's V9, 2026-10-16, and 7680 Hz adds another ~115 kB/s). So
// with it and the DETAILED log the IMU stops at 3840 Hz. The REDUCED log
// keeps ~9 kB/s of the SBF, which 7680 Hz has room for (the log at ~94 % of
// the drain in a guided coast, a u-blox flight's ~91 %), and every other
// receiver flies the board's own IMU_RATE_MAX_HZ whatever the setting. The FC
// applies this once its receiver is known and the OC once the FC has named
// it (FC_IDENTITY). Both still take any IMU setting the board flies, and keep
// it, and the FC flies imuRateSettingClamp() of it; the OC reports that
// ("irate") and this limit ("irmax"), so the apps' menus offer only what
// flies. A gnss_log that is no setting reads as DETAILED: the limit that is
// safe for every log.
// The gnss-sdr-dev board's RTCM3 (MSM7 at 100 Hz: ~40 kB/s on a 26-satellite
// sky, ~71 kB/s with the framing budgeted at 32) is the same size of stream,
// and the GNSS log setting does not thin it, so it holds the IMU at 3840 Hz
// whatever the setting.
// The PX1105R image logs every 0xE5 and 0xDF at 20 Hz (~30 kB/s on the open
// sky, 2026-09-26: 1.4 kB a 0xE5), half the mosaic's SBF, but 7680 Hz would
// still put the log at ~97 % of the drain: with the DETAILED log it stops at
// 3840 Hz too. The REDUCED log keeps an 0xE5 a second (gnss_log_policy.h),
// so the IMU flies the board's limit, as with the mosaic (user 2026-11-30,
// for the Tinker-Beetle V2's PX100).
static constexpr uint16_t IMU_RATE_MAX_HZ_MOSAIC = 3840;
static constexpr uint16_t IMU_RATE_MAX_HZ_SDR    = 3840;
constexpr uint16_t imuRateMaxForGnss(uint16_t board_max_hz, uint8_t gnss_type,
                                     uint8_t gnss_log = GNSS_LOG_DETAILED)
{
    if (gnss_type == GNSS_TYPE_PX1105R && gnss_log != GNSS_LOG_REDUCED && board_max_hz > IMU_RATE_MAX_HZ_MOSAIC)
        return IMU_RATE_MAX_HZ_MOSAIC;
    return (gnss_type == GNSS_TYPE_MOSAIC && gnss_log != GNSS_LOG_REDUCED &&
            board_max_hz > IMU_RATE_MAX_HZ_MOSAIC)
               ? IMU_RATE_MAX_HZ_MOSAIC
           : (gnss_type == GNSS_TYPE_SDR && board_max_hz > IMU_RATE_MAX_HZ_SDR)
               ? IMU_RATE_MAX_HZ_SDR
               : board_max_hz;
}

// A setting brought within max_hz: a dynamic mode that does not fit becomes
// "4k Dynamic", a fixed rate the fastest step at or below max_hz. What the
// FC flies and the OC reports when the receiver lowers the limit; both keep
// the setting the user chose in NVS, so a board whose receiver no longer
// lowers it gets it back. A value that is no setting at all comes back as
// it went in, for the caller's own validation to refuse.
constexpr uint16_t imuRateSettingClamp(uint16_t setting_hz, uint16_t max_hz)
{
    if (imuRatePeakHz(setting_hz) == 0) return setting_hz;
    if (imuRateSettingValid(setting_hz, max_hz)) return setting_hz;
    if (imuRateIsDynamic(setting_hz)) return IMU_RATE_DYNAMIC;
    uint16_t best = 0;
    for (uint16_t opt : IMU_RATE_OPTIONS_HZ)
    {
        if (opt <= max_hz && opt > best) best = opt;
    }
    return best != 0 ? best : setting_hz;
}

// Pyro trigger modes.  0 and 1 are recovery events, serviced from apogee on.
// 2 and 3 are ascent events (staging, air start): a motor igniter or a
// separation charge, fired a delay after launch or after burnout, only before
// apogee and only while the ascent lockouts pass (PyroAscentPolicy.h).
// Firmware older than modes 2 and 3 refuses a config that uses them
// (PyroConfigGate.h), so it keeps the config it holds.
enum PyroTriggerMode : uint8_t {
    PYRO_TRIGGER_TIME_AFTER_APOGEE    = 0,
    PYRO_TRIGGER_ALTITUDE_ON_DESCENT  = 1,
    PYRO_TRIGGER_TIME_AFTER_LAUNCH    = 2,   // value: seconds after the launch is detected
    PYRO_TRIGGER_TIME_AFTER_BURNOUT   = 3,   // value: seconds after the first burnout
};

// An ascent event (staging, air start): fired before apogee, never after.
inline constexpr bool pyroTriggerIsAscent(uint8_t mode)
{
    return mode == PYRO_TRIGGER_TIME_AFTER_LAUNCH || mode == PYRO_TRIGGER_TIME_AFTER_BURNOUT;
}

// Pyro channel configuration — 4 channels × (enabled, mode, value) = 24 bytes
typedef struct __attribute__((packed))
{
    uint8_t  ch1_enabled;       // 0 = disabled, 1 = enabled
    uint8_t  ch1_trigger_mode;  // PyroTriggerMode
    float    ch1_trigger_value; // seconds (time mode) or meters (altitude mode)
    uint8_t  ch2_enabled;
    uint8_t  ch2_trigger_mode;
    float    ch2_trigger_value;
    uint8_t  ch3_enabled;
    uint8_t  ch3_trigger_mode;
    float    ch3_trigger_value;
    uint8_t  ch4_enabled;
    uint8_t  ch4_trigger_mode;
    float    ch4_trigger_value;
} PyroConfigData;
static_assert(sizeof(PyroConfigData) == 24, "PyroConfigData must be 24 bytes");

// The per-channel settings an ascent channel (modes 2 and 3) needs beyond its
// delay: the tilt WHEN IT FIRES, the largest angle of the nose from vertical
// the rocket may be at when the delay runs out (and while the channel waits
// its turn to fire) and still have the channel fire.  Over it then, the
// channel never fires that flight (PyroAscentPolicy.h).  Whole degrees, 1 to
// PYRO_ASCENT_MAX_TILT_DEG; 0 is "not set", which an older app's frame
// carries and the check refuses for an ascent channel.  Ignored for a
// recovery channel (modes 0 and 1).
//
// Before the since-launch tilt (PyroAscentLimitsData) this one number was
// latched from launch to the fire.  A frame or record without the
// since-launch tilt still flies that way: see PyroAscentLimitsData.
//
// Its own struct rather than fields on PyroConfigData: that struct is
// embedded mid-ConfigReportData and mid-FlightSettingsData, where growing it
// would move every block after it.  The report carries this one at its end
// instead (v6).
typedef struct __attribute__((packed))
{
    uint8_t max_tilt_deg[4];   // channels 1-4: the tilt when it fires
} PyroAscentConfigData;
static_assert(sizeof(PyroAscentConfigData) == 4, "PyroAscentConfigData must be 4 bytes");

// The rest of an ascent channel's limits (owner, 2026-12-06), each per
// channel and each set in the apps:
//
//   - max_tilt_ever_deg, the SINCE-LAUNCH tilt: the largest angle of the nose
//     from vertical the rocket may reach at any moment from launch to the
//     fire and still have the channel fire.  Latched: once the IMU's tilt
//     passes it, the channel never fires that flight, even if the rocket
//     comes back upright.  Whole degrees, from the channel's tilt when it
//     fires (PyroAscentConfigData) to PYRO_ASCENT_MAX_TILT_EVER_DEG; the apps
//     default it to 60.
//   - min_height_m: how high above the pad the rocket must be when the delay
//     runs out, PYRO_ASCENT_MIN_HEIGHT_LOW_M to _HIGH_M; the apps default it
//     to PYRO_ASCENT_MIN_HEIGHT_M (15 m), the fixed floor before it was a
//     setting.
//   - min_climb_mps: how fast it must be climbing then, PYRO_ASCENT_MIN_
//     SPEED_UP_LOW_MPS to _HIGH_MPS; default PYRO_ASCENT_MIN_SPEED_UP_MPS
//     (15 m/s), the fixed floor before.
//   - until_tilt_deg and until_max_ms, DELAY UNTIL (owner, 2026-12-06): with
//     until_tilt_deg set, the channel's delay is the earliest it fires, and
//     from then it waits until the tilt the FC predicts
//     PYRO_ASCENT_FORECAST_S ahead reaches until_tilt_deg, or until
//     until_max_ms after launch or burnout (the delay's own clock), whichever
//     comes first.  The checks that run "when it is due" run then.
//     until_tilt_deg is whole degrees, 1 to the channel's tilt when it fires;
//     until_max_ms is milliseconds, from the delay to PYRO_ASCENT_MAX_DELAY_S
//     (u16: 60000 fits).  until_tilt_deg 0 is OFF, the channel fires at its
//     delay, and until_max_ms is then not read.
//
// 0 in any of the first three is "not given": a frame from an app, or a
// record from firmware, that predates it.  The channel then flies as every ascent
// channel did before: it latches its tilt when it fires from launch, and
// holds the 15 m and 15 m/s floors (pyroAscentLimits(), PyroConfigGate.h),
// so an older config never flies looser than it was set.
//
// A struct of its own, appended after PyroAscentConfigData in the frame, so
// the 28-byte frame stays a prefix.  The FC reports what it holds in its own
// message (PYRO_ASCENT_REPORT_MSG): ConfigReportData has no room left under
// MAX_PAYLOAD for 48 more bytes.  The delay-until pair is sized to fit the
// whole frame in 76 bytes (see PyroConfigFrame).
typedef struct __attribute__((packed))
{
    uint8_t  max_tilt_ever_deg[4];   // channels 1-4, deg; 0 = the tilt when it fires
    float    min_height_m[4];        // channels 1-4, m above the pad; 0 = 15 m
    float    min_climb_mps[4];       // channels 1-4, m/s up; 0 = 15 m/s
    uint8_t  until_tilt_deg[4];      // channels 1-4, deg predicted; 0 = off (fires at its delay)
    uint16_t until_max_ms[4];        // channels 1-4, ms after launch / burnout; read only with until_tilt_deg
} PyroAscentLimitsData;
static_assert(sizeof(PyroAscentLimitsData) == 48, "PyroAscentLimitsData must be 48 bytes");
static_assert(offsetof(PyroAscentLimitsData, until_tilt_deg) == 36 &&
              offsetof(PyroAscentLimitsData, until_max_ms) == 40,
              "the delay-until pair follows the floors");

// The BLE cmd 34 payload and the OC->FC PYRO_CONFIG_MSG: PyroConfigData, then
// the ascent settings APPENDED at offset 24 (the tilt when it fires) and 28
// (the rest of the ascent limits), so each shorter frame stays a byte-exact
// prefix (the FlightStabilizationConfigFrame pattern).  An app that predates the ascent
// modes sends 24 bytes, and one that predates the ascent limits 28; the OC
// zero-fills the missing tail before checking and relaying it.  An FC older
// than this frame behind a newer OC finds no frame of its length (its length
// check) and keeps its config: flash both boards.
//
// 76 bytes is the most it can be: the OC's combined I2C read
// (FC_COMBINED_READ_SIZE, 96) holds the status frame and one config frame of
// up to RollProfileData's 76 bytes.
typedef struct __attribute__((packed))
{
    PyroConfigData       config;
    PyroAscentConfigData ascent;
    PyroAscentLimitsData limits;
} PyroConfigFrame;
static_assert(sizeof(PyroConfigFrame) == 76, "PyroConfigFrame must be 76 bytes");
static_assert(offsetof(PyroConfigFrame, ascent) == sizeof(PyroConfigData),
              "the 24-byte PyroConfigData must stay a prefix of the frame");
static_assert(offsetof(PyroConfigFrame, limits) == 28,
              "the 28-byte frame (no ascent limits) must stay a prefix");

// FC→OC, PYRO_ASCENT_REPORT_MSG: the ascent limits the FC holds, live,
// beside the tilt when it fires that ConfigReportData carries (pyro_ascent).
// The OC serves them to the app ("config_pyro_lim") as it serves the report's
// pyro block: what the FC will fly, not what the OC last relayed.
struct __attribute__((packed)) PyroAscentReportData
{
    static constexpr uint8_t VERSION = 1;
    uint8_t              version;   // = VERSION
    PyroAscentLimitsData limits;
};
static_assert(sizeof(PyroAscentReportData) == 49, "PyroAscentReportData must be 49 bytes");

// How far ahead the FC predicts an ascent channel's tilt for DELAY UNTIL
// (PyroAscentLimitsData), in seconds.  Owner, 2026-12-06: 3 s.
inline constexpr float PYRO_ASCENT_FORECAST_S = 3.0f;

// The ascent channels' flight record, so a flight can be reconstructed
// (owner, 2026-12-06).  FC->OC over I2S, log-only, on a flight with an
// enabled ascent channel:
//
//   - PYRO_ASCENT_SETTINGS_MSG, once at launch: the whole pyro frame the FC
//     flies (its modes and delays, both tilts, the floors, delay until) and
//     the forecast's own constants.
//   - PYRO_ASCENT_TRACE_MSG, every PYRO_ASCENT_TRACE_MS from launch until
//     apogee, and on every pass a channel's phase changes: the IMU's tilt,
//     climb and height, the drag the forecast holds, the predicted tilt, and
//     each channel's phase and why it ended (PyroAscent::Phase, ::Cause,
//     ::Lockout in PyroAscentPolicy.h).
//
// Times are the FC's (time_us, its micros clock) and the flight's
// (since_launch_ms, since_burnout_ms) as the policy reads them.
inline constexpr uint32_t PYRO_ASCENT_TRACE_MS = 100;

struct __attribute__((packed)) PyroAscentSettingsData
{
    static constexpr uint8_t VERSION = 1;
    uint8_t         version;          // = VERSION
    uint32_t        time_us;          // FC clock, at launch
    PyroConfigFrame frame;            // what flies: PyroConfigData + both ascent blocks
    float           forecast_s;       // PYRO_ASCENT_FORECAST_S
    float           forecast_step_s;  // the forecast's integration step
    float           drag_tau_s;       // the drag estimate's time constant
};
static_assert(sizeof(PyroAscentSettingsData) == 93, "PyroAscentSettingsData must be 93 bytes");

struct __attribute__((packed)) PyroAscentTraceData
{
    static constexpr uint8_t VERSION = 1;
    // flags
    static constexpr uint8_t F_IMU_HEALTHY = 0x01;   // InertialVertical flying and +X is the nose
    static constexpr uint8_t F_BURNOUT     = 0x02;   // the first burnout is latched
    static constexpr uint8_t F_APOGEE      = 0x04;   // apogee called
    static constexpr uint8_t F_RESTORED    = 0x08;   // a flight resumed after an FC reboot
    static constexpr uint8_t F_EVENT       = 0x10;   // sent for a phase change, not on the period
    uint8_t  version;            // = VERSION
    uint32_t time_us;            // FC clock
    uint32_t since_launch_ms;
    uint32_t since_burnout_ms;   // 0 before the first burnout (F_BURNOUT clear)
    uint8_t  flags;
    float    tilt_deg;           // the nose from vertical, now
    float    pred_tilt_deg;      // the tilt PYRO_ASCENT_FORECAST_S ahead; NaN when not predicted
    float    climb_mps;          // + up
    float    height_m;           // above the pad
    float    drag_mps2;          // the drag deceleration the forecast holds (>= 0)
    float    max_tilt_deg;       // the largest tilt read since launch
    uint8_t  phase[4];           // channels 1-4: PyroAscent::Phase
    uint8_t  why[4];             // channels 1-4: a PyroAscent::Cause once fired, a ::Lockout once locked out
};
static_assert(sizeof(PyroAscentTraceData) == 46, "PyroAscentTraceData must be 46 bytes");

// Packed config data structures for BLE → I2C relay
typedef struct __attribute__((packed))
{
    int16_t bias_us[4];   // Per-servo bias in microseconds
    int16_t hz;           // PWM frequency
    int16_t min_us;       // Minimum pulse width
    int16_t max_us;       // Maximum pulse width
    float   fin_min_deg;  // #267: physical fin angle (deg) at min_us pulse
    float   fin_max_deg;  // #267: physical fin angle (deg) at max_us pulse
} ServoConfigData;
static_assert(sizeof(ServoConfigData) == 22, "ServoConfigData must be 22 bytes");

typedef struct __attribute__((packed))
{
    float kp;
    float ki;
    float kd;
    float min_cmd;
    float max_cmd;
} PIDConfigData;
static_assert(sizeof(PIDConfigData) == 20, "PIDConfigData must be 20 bytes");
// #572: field-ORDER pin. This struct is homogeneous (same-typed fields), is
// hand-packed byte-by-byte in the iOS app (BLEDevice.swift) and memcpy'd on
// the FC — a same-size field reorder passes the sizeof assert and every gtest
// while silently mismapping (e.g. the app's ki applied as kd: wrong gains
// fly). The offsets ARE the wire ABI.
static_assert(offsetof(PIDConfigData, kp) == 0 && offsetof(PIDConfigData, ki) == 4 &&
              offsetof(PIDConfigData, kd) == 8 && offsetof(PIDConfigData, min_cmd) == 12 &&
              offsetof(PIDConfigData, max_cmd) == 16,
              "PIDConfigData field order is wire ABI (app hand-packs it)");

// Flight stabilization target mode (which point the rocket steers toward).
static constexpr uint8_t GUIDE_TARGET_OVERHEAD = 0;  // directly over the pad: (0,0,target_alt)
static constexpr uint8_t GUIDE_TARGET_POINT    = 1;  // configured point: (target_e,target_n,target_alt)

// Flight stabilization law selector.  Values MIRROR TR_FlightStabilization::Mode by value; the two
// are pinned together by the FC's static_asserts at the configure sites.  The
// wire type is declared here so the OC/app/tests never include the flight stabilization
// library (the OC EXCLUDE_COMPONENTS it entirely).
static constexpr uint8_t GUIDE_LAW_PN           = 0;  // proportional navigation (legacy)
static constexpr uint8_t GUIDE_LAW_STATION_KEEP = 1;  // overhead PD regulator (#335)
static constexpr uint8_t GUIDE_LAW_MAX          = 1;  // highest defined law (validation bound)

// Flight-stabilization-target echo codes (OutStatusQueryData v5 tgt_status / tgt_last_rc,
// #435).  Shared FC/OC via this header; the app mirrors them as a Swift enum.
static constexpr uint8_t GUID_TGT_NONE       = 0;  // no aim point (overhead / cleared)
static constexpr uint8_t GUID_TGT_GEO_ACTIVE = 1;  // cmd-28 geodetic point active
static constexpr uint8_t GUID_TGT_EN_ACTIVE  = 2;  // cmd-65 profile E/N point active
// tgt_last_rc: result of the last processed cmd 28.
static constexpr uint8_t GUID_RC_NONE       = 0;  // no cmd 28 processed since boot
static constexpr uint8_t GUID_RC_ACCEPTED   = 1;
static constexpr uint8_t GUID_RC_REJ_RADIUS = 2;  // converted point > FLIGHT_STABILIZATION_MAX_AIM_RADIUS_M
static constexpr uint8_t GUID_RC_REJ_STATE  = 3;  // not READY/PRELAUNCH, or post-flight lockout
static constexpr uint8_t GUID_RC_REJ_LAW    = 4;  // law is PN — a point would be silently inert (#376)
static constexpr uint8_t GUID_RC_REJ_NOREF  = 5;  // no GNSS launch-site reference yet
static constexpr uint8_t GUID_RC_REJ_BADVAL = 6;  // non-finite / out-of-range lat/lon/alt

// App-configurable flight stabilization (PN and station-keep share this frame).
// ENU metres are relative to the launch pad, matching the FC's imu_pos frame
// (no conversion).
//
// LAYOUT NOTE (#534): the first 36 bytes are FROZEN and the v1 "floats first,
// naturally aligned" ordering is DELIBERATELY BROKEN past offset 35 — the
// station-keep fields are APPENDED after the two u8s rather than inserted with
// the other floats.  Rationale: the FC accepts any frame with
// cfg_len >= sizeof(FlightStabilizationConfigData) (flight_computer/main.cpp), so an
// append leaves a 36-byte-era FC reading a 45-byte app frame correctly (it
// parses the prefix and ignores the tail), whereas inserting floats mid-struct
// would make it silently MISPARSE every field after the insertion point.
// Silent misparse of nav_gain/max_accel is a flight-safety hazard; a truncated
// tail is not.  kp_pos_per_s2/kd_vel_per_s land at offsets 36/40 — both are
// 4-byte aligned by luck of 36 % 4 == 0, so the packed struct still has no
// internal padding and sizeof == 45 exactly.
//
// Compatibility is ONE-DIRECTIONAL and accepted: a 45-byte-era FC rejects a
// 36-byte app frame outright (length check) and logs it loudly.  The app must
// ship in lockstep.
typedef struct __attribute__((packed))
{
    float    nav_gain;          // MODE_PN: navigation constant N (3-5)
    float    max_accel_mps2;    // lateral accel command clamp (m/s^2), BOTH laws
    float    accel_to_fin_deg;  // accel (m/s^2) -> fin (deg) scale (FC-side, both laws)
    float    max_fin_deg;       // per-fin deflection clamp in guided mode (deg)
    float    min_speed_mps;     // airspeed gate below which flight stabilization is inactive
    float    target_e_m;        // POINT: East rel. pad (m); OVERHEAD: ignored (0)
    float    target_n_m;        // POINT: North rel. pad (m); OVERHEAD: ignored (0)
    float    target_alt_m;      // MODE_PN: target altitude above pad (m)
    uint16_t coast_delay_ms;    // delay after burnout before flight stabilization engages (ms; inert)
    uint8_t  enable;            // 0/1 runtime flight stabilization master enable
    uint8_t  target_mode;       // GUIDE_TARGET_OVERHEAD / _POINT
    // --- appended #534 (v2 of this frame) ---
    float    kp_pos_per_s2;     // MODE_STATION_KEEP: position gain (1/s^2)
    float    kd_vel_per_s;      // MODE_STATION_KEEP: velocity gain (1/s)
    uint8_t  flight_stabilization_law;      // GUIDE_LAW_PN / GUIDE_LAW_STATION_KEEP
                                //   (mirrors TR_FlightStabilization::Mode by value)
} FlightStabilizationConfigData;
static_assert(sizeof(FlightStabilizationConfigData) == 45, "FlightStabilizationConfigData must be 45 bytes");

// The flight stabilization tilt-limit safety gate (config::FLIGHT_STABILIZATION_TILT_LIMIT_*_DEG),
// settable from the app.  Off-vertical angle of the nose above which flight stabilization
// is latched off for the rest of the flight: `boost` before burnout, `coast`
// after.  The FC accepts (0, 60] deg and keeps its previous value for
// anything else — 0 included, which is what an older app's frame carries
// (see FlightStabilizationConfigFrame).
//
// Its own struct rather than two more fields on FlightStabilizationConfigData: that
// struct is embedded mid-ConfigReportData, where growing it would move every
// block after it and break the report's prefix versioning.  The report
// carries this one at its end instead (v5).
typedef struct __attribute__((packed))
{
    float tilt_limit_boost_deg;  // latch angle before burnout (deg)
    float tilt_limit_coast_deg;  // latch angle after burnout (deg)
} FlightStabilizationTiltLimitData;
static_assert(sizeof(FlightStabilizationTiltLimitData) == 8, "FlightStabilizationTiltLimitData must be 8 bytes");

// The additions to the guided pitch/yaw fin command (the FC's
// rate_tilt_policy.h and tab_pulse_policy.h), each OFF at 0, the factory
// value: then the vehicle flies accel command x accel_to_fin_deg and nothing
// else.  0 is therefore a setting, not "not given", so `present` says whether
// the sender knows these at all: the OC zero-fills the tail of an older app's
// frame, and the FC then keeps what it holds instead of turning them off.
// The FC takes each value within roll_tuning_bounds.h and keeps its previous
// one for anything else.
typedef struct __attribute__((packed))
{
    float   gain_fall_speed_mps;    // accel_to_fin_deg and the tilt hold fall with 1/q above this speed (m/s); 0 = fixed gains
    float   rate_damp_deg_per_rps;  // fin deg per rad/s of pitch/yaw rate at 35 m/s, scaled 1/q; 0 = off
    float   boost_tilt_deg_per_rad; // fin deg per rad of lean from vertical, motor burning only; 0 = off
    float   fin_pulse_deg;          // size of the measuring pulses in the coast (deg); 0 = none
    uint8_t present;                // 1 = the sender sets these; 0 = an older app: keep them
} FlightStabilizationRateTiltData;
static_assert(sizeof(FlightStabilizationRateTiltData) == 17, "FlightStabilizationRateTiltData must be 17 bytes");

// The BLE cmd 65 payload and the OC->FC FLIGHT_STABILIZATION_CONFIG_MSG (v3 of the
// frame): FlightStabilizationConfigData, then the tilt limits APPENDED at offset 45, so
// the 45-byte v2 frame stays a byte-exact prefix, then (v4) the rate and tilt
// terms at 53, so the 53-byte v3 frame does too.  A v2-era FC reading this
// frame through a v2-era OC gets its 45 bytes (the OC relays only what it
// knows) and flies its compiled tilt limits.  A v3 OC given a 45-byte frame
// by an older app zero-fills the tail before relaying, and the FC keeps the
// limits it already holds.  A v2-era FC behind a v3 OC refuses the 53-byte
// frame (its length check) and logs it, as #534's step did — the OTA relay
// updates both.  v4 goes the same way: a v4 OC zero-fills the tail of a 45- or
// 53-byte app frame, and a v4 FC refuses the 53 bytes of a v3 OC.
//
// 76 bytes is the most it can be (see PyroConfigFrame).
typedef struct __attribute__((packed))
{
    FlightStabilizationConfigData    config;
    FlightStabilizationTiltLimitData tilt;
    FlightStabilizationRateTiltData  rate_tilt;
} FlightStabilizationConfigFrame;
static_assert(sizeof(FlightStabilizationConfigFrame) == 70, "FlightStabilizationConfigFrame must be 70 bytes");
static_assert(offsetof(FlightStabilizationConfigFrame, tilt) == 45 &&
              offsetof(FlightStabilizationConfigFrame, rate_tilt) == 53,
              "each shorter frame must stay a prefix");

// What the FC holds of FlightStabilizationRateTiltData, in tenths, for the
// end of ConfigReportData: that report has no room left for four floats.  The
// OC serves one decimal to the apps, so tenths lose nothing.
typedef struct __attribute__((packed))
{
    uint16_t gain_fall_speed_x10;     // m/s x10
    uint16_t rate_damp_x10;           // deg per rad/s x10
    uint16_t boost_tilt_x10;          // deg per rad x10
    uint16_t fin_pulse_x10;           // deg x10
} FlightStabilizationRateTiltReport;
static_assert(sizeof(FlightStabilizationRateTiltReport) == 8, "FlightStabilizationRateTiltReport must be 8 bytes");

// Drift-Cast flight stabilization aim point (#435, BLE cmd 28).  Byte-for-byte the app
// payload built by BLEDevice.sendFlightStabilizationPoint: {lat f64, lon f64, alt f32} LE.
// The FC converts to pad-relative ENU at receipt (and re-converts when the
// reference freezes at launch); it is held in RAM only — never NVS — so a
// stale wind-compensated target can't self-apply on a later boot.
typedef struct __attribute__((packed)) {
    double lat_deg;   // WGS84
    double lon_deg;
    float  alt_m;     // profile apogee (m). Stored + echoed only — station-keep
                      // does not consume a target altitude (see FC handler).
} FlightStabilizationPointData;
static_assert(sizeof(FlightStabilizationPointData) == 20, "FlightStabilizationPointData must be 20 bytes");

// App-configurable fin→servo mix.  azimuth_deg[i] is the RING-POSITION azimuth of
// the fin driven by servo i (0 = top slot, 90, 180, 270 — exactly what the app's
// ring GUI shows).  A fin's tangential lift is perpendicular to its radial arm
// (top/bottom fins are yaw rudders, right/left fins are pitch elevators), so the FC
// maps position → force internally:
//   deflection_i = tilt_i·(pitch·sin(az_i) − yaw·cos(az_i)) + roll_i·roll
// (Earlier firmware used cos/sin here — treating the position azimuth as the force
// azimuth — which swapped the pitch/yaw fin pairs; see TR_ControlMixer::setFinLayout.)
// tilt_i = -1 if bit i of reverse_mask is set (flips that fin's pitch/yaw response);
// roll_i = -1 if bit i of roll_reverse_mask is set (flips its roll response).  The two
// are INDEPENDENT: a fin's tilt and roll directions don't always share a sign in real
// hardware (e.g. a linkage that mirrors pitch/yaw but not the roll moment), so one bit
// can't express both.  Both masks 0 + azimuths {0,90,180,270} give the "+" mix
// (servo 0 = top/+yaw, 1 = right/+pitch, 2 = bottom, 3 = left).  The app derives all
// of this from the ring GUI.
typedef struct __attribute__((packed))
{
    float   azimuth_deg[4];     // per-servo fin ring-position azimuth (deg)
    uint8_t reverse_mask;       // bit i ⇒ negate servo i pitch/yaw (tilt) response
    uint8_t roll_reverse_mask;  // bit i ⇒ negate servo i roll response (independent)
} FinConfigData;
static_assert(sizeof(FinConfigData) == 18, "FinConfigData must be 18 bytes");

// UNIT TRAP: this struct is the OC→FC I2C frame and the sim's internal config —
// mass in KILOGRAMS.  The BLE cmd-5 payload the app sends has the same field
// order but its first float is mass in GRAMS; the OC relay handlers (BLE and
// LoRa uplink, out_computer main.cpp) divide by 1000 when building this struct.
// Never memcpy a raw cmd-5 payload into SimConfigData.
typedef struct __attribute__((packed))
{
    float mass_kg;
    float thrust_n;
    float burn_time_s;
    float descent_rate_mps;
} SimConfigData;
static_assert(sizeof(SimConfigData) == 16, "SimConfigData must be 16 bytes");
// #572: field-order pin — see PIDConfigData.
static_assert(offsetof(SimConfigData, mass_kg) == 0 && offsetof(SimConfigData, thrust_n) == 4 &&
              offsetof(SimConfigData, burn_time_s) == 8 && offsetof(SimConfigData, descent_rate_mps) == 12,
              "SimConfigData field order matches the cmd-5 BLE payload (app hand-packs it), "
              "but the BLE mass field is grams — OC converts (see unit trap above)");

typedef struct __attribute__((packed))
{
    int16_t angle_cdeg[4];  // Per-servo angle in centi-degrees (-2000 to +2000)
} ServoTestAnglesData;
static_assert(sizeof(ServoTestAnglesData) == 8, "ServoTestAnglesData must be 8 bytes");
// #572: field-order pin — see PIDConfigData.
static_assert(offsetof(ServoTestAnglesData, angle_cdeg) == 0 &&
              sizeof(((ServoTestAnglesData*)nullptr)->angle_cdeg[0]) == 2,
              "ServoTestAnglesData layout is wire ABI (app hand-packs it)");

// --- Servo Replay Data ---
// Replays recorded flight data through the control loop to observe servo response
typedef struct __attribute__((packed))
{
    int16_t roll_rate_cdps;   // centi-deg/s  (roll rate * 100)
    int16_t speed_cmps;       // centi-m/s    (speed * 100)
} ServoReplayData;
static_assert(sizeof(ServoReplayData) == 4, "ServoReplayData must be 4 bytes");

// --- Roll Profile Data ---
// Max 8 waypoints: fits in single BLE MTU with header
static constexpr uint8_t MAX_ROLL_WAYPOINTS = 8;

// Controller behavior for a stretch of the profile (roll_profile_query result).
// Since FlightSettingsData v4 this is NOT a per-waypoint choice anymore: the
// profile is pure (time, angle) waypoints — the target ramps linearly
// (shortest path) between them, null-rate flies before the first waypoint,
// and the last angle holds after it. To hold an angle mid-profile, give two
// consecutive waypoints the same angle.
enum RollSegmentMode : uint8_t
{
    ROLL_SEG_ANGLE     = 0,  // track the profile's interpolated target angle (cascaded angle PID)
    ROLL_SEG_NULL_RATE = 1,  // hold roll rate = 0 (rate-only inner PID); angle field ignored
};

// #1115: both computers RANGE-CHECK these fields on arrival and REJECT the
// whole frame if any used waypoint fails — see RollProfileGate.h, which owns
// the bounds (finite, 0 <= time_s <= 600, |angle_deg| <= 720, non-decreasing
// times).  A rejected profile is not clamped and not persisted: the rocket
// keeps the profile it already had, so a client that sends an out-of-range
// value gets the OLD profile back in the config report, not the one it sent.
// A client that wants the operator to see the error at the moment they type
// it must validate its own input against these bounds, as both apps do
// (tests_cpp/fixtures/app_behavior/settings_limits.json).
typedef struct __attribute__((packed))
{
    float   time_s;     // seconds after launch; finite, 0..600, non-decreasing
    float   angle_deg;  // target roll angle (deg) at this time; finite, |a| <= 720
    uint8_t mode;       // LEGACY (pre-v4 per-waypoint RollSegmentMode); kept for wire
                        // layout, ignored by firmware — always write ROLL_SEG_ANGLE
} RollWaypoint;
static_assert(sizeof(RollWaypoint) == 9, "RollWaypoint must be 9 bytes");

typedef struct __attribute__((packed))
{
    uint8_t      num_waypoints;             // 0 = no profile (rate-only mode)
    uint8_t      _pad[3];                   // alignment padding
    RollWaypoint waypoints[MAX_ROLL_WAYPOINTS];
} RollProfileData;
static_assert(sizeof(RollProfileData) == 76, "RollProfileData must be 76 bytes");

// --- Roll Control Config (runtime-configurable from app) ---
typedef struct __attribute__((packed))
{
    uint8_t  use_angle_control;   // 0 = rate-only (null roll), 1 = cascaded angle control w/ profile
    uint8_t  _pad;
    uint16_t roll_delay_ms;       // ms after launch before any roll control activates
    float    kp_angle_rate_cap_dps;  // outer-loop angle→rate command cap (deg/s); <=0 keeps firmware default
    float    kp_angle;               // outer-loop angle P-gain; <=0 keeps firmware default
    float    integral_sep_threshold_dps;  // roll-rate PID integral-separation anti-windup threshold (deg/s); >=0 applies (0 disables), <0 keeps firmware default
    // Control-authority speed gate (v2 tail).  Airspeed (m/s, EKF speed) the
    // vehicle must reach before roll control and flight stabilization engage; 0 disables
    // the gate and restores the pure time-delay behaviour.  ANDed with
    // roll_delay_ms — both gates must open.  <0 or non-finite keeps the
    // firmware's current value, matching the sentinel style of the gains above.
    float    roll_min_speed_mps;
} RollControlConfigData;
static_assert(sizeof(RollControlConfigData) == 20, "RollControlConfigData must be 20 bytes");
// #572: field-order pin — see PIDConfigData.
static_assert(offsetof(RollControlConfigData, use_angle_control) == 0 &&
              offsetof(RollControlConfigData, roll_delay_ms) == 2 &&
              offsetof(RollControlConfigData, kp_angle_rate_cap_dps) == 4 &&
              offsetof(RollControlConfigData, kp_angle) == 8 &&
              offsetof(RollControlConfigData, integral_sep_threshold_dps) == 12 &&
              offsetof(RollControlConfigData, roll_min_speed_mps) == 16,
              "RollControlConfigData field order is wire ABI (app hand-packs it)");
// Legacy 16-byte payload from an app built before the speed gate.  The OC
// pads such a frame out to the full struct (roll_min_speed_mps = 0, gate off)
// rather than dropping it, so an older phone keeps configuring roll control.
static constexpr size_t ROLL_CTRL_CONFIG_LEN_V1 = 16;

// --- Flight settings snapshot (#165) ---
// One-shot snapshot of the rocket's runtime settings, emitted FC→OC over I2S
// at the PRELAUNCH→INFLIGHT transition and logged into the per-flight .bin.
// The iOS app decodes it into the flight summary .json so post-flight analysis
// can reconstruct the exact loop that flew, instead of guessing from config.h
// defaults (the original confusion in #165 — wrong Kp sent reconstruction off
// by 5x).  Covers every per-rocket setting editable in the app's settings UI
// (PID, gain schedule, servo trim/timing, roll control + profile, camera,
// pyro) plus the issue's IMU full-scale and outer-loop knobs.  Read at
// the snapshot point from the live servo_control values, the runtime override
// globals, config:: constants, pyro_config, and the active roll_profile.
// time_us is first so the generic frame parser's "timestamp = first 4 payload
// bytes" convention still holds.
// GNSS high-performance-clock OTP state, as the FC determined it at boot.
// Logged per flight in FlightSettingsData (v7+) so a flight record says
// whether the receiver was running the high clock.
//
// #837 item 6 asked what the OTP clock buys and nobody could answer it: every
// real flight measures 18.18 Hz whether it predates OTP programming or not,
// and the log recorded no way to tell which modules were programmed. The
// driver has always determined this at every boot and then thrown it away.
namespace gnss_otp {
static constexpr uint8_t UNKNOWN     = 0;  // never evaluated (no GNSS, or pre-v7 log)
static constexpr uint8_t NOT_M10     = 1;  // not a positively identified M10 — never eligible
static constexpr uint8_t VERIFIED    = 2;  // all four keys read the high-clock values
static constexpr uint8_t PARTIAL     = 3;  // some keys readable or mismatched — never auto-written
static constexpr uint8_t BLANK       = 4;  // all keys NACK: unprogrammed, and left that way
static constexpr uint8_t BLOCKLISTED = 5;  // BLANK but on kOtpNeverProgram (a failed write reads BLANK)
static constexpr uint8_t PROGRAMMED  = 6;  // written THIS boot and verified after the reset
static constexpr uint8_t WRITE_FAILED = 7; // written this boot, verify still failed
// #1136 item 3: the verification poll itself failed, so the OTP contents are
// simply NOT KNOWN. Distinct from BLANK, which is a positive claim that the
// module is unprogrammed — and the ONE state eligible for an irreversible
// write. Until 2026-09-11 an unreadable poll was recorded as BLANK, so every
// log said BLANK whatever the module actually held.
static constexpr uint8_t READ_FAILED = 8;
}  // namespace gnss_otp

struct __attribute__((packed)) FlightSettingsData
{
    // v2: appended board→rocket mounting orientation (b2r_* fields).
    // v3: appended fin-angle calibration (fin_min_deg/fin_max_deg, #267).
    // v4: NO layout change — marks the roll-profile semantics switch: the
    //     target ramps linearly between waypoints, null-rate before the first
    //     waypoint, hold after the last; per-waypoint mode bytes are ignored.
    //     (Pre-v4 firmware stepped to the NEXT waypoint's angle and honored
    //     per-waypoint null_rate modes — analysis must branch on this.)
    // v5: appended ism6_update_rate_hz (user-configurable IMU logging rate).
    // (no version bump for #534: F_FLIGHT_STABILIZATION_STATION_KEEP claims a previously
    //  free flags bit, bit 6.  Layout is byte-identical, so VERSION stays 5 —
    //  bumping it would force a sweep of the Data_Analysis parsers, which
    //  hardcode message lengths, for a bit that older readers already ignore.)
    // v6: appended the flown flight stabilization target (guid_tgt_* tail, #435).
    // v7: appended gnss_otp_state (#837 item 6) — whether the GNSS receiver
    //     was running the high-performance clock on this flight.  The FC has
    //     always determined this at boot and logged it only to serial, so no
    //     flight record could say which modules were programmed; that is
    //     precisely what made "what does the OTP clock buy" unanswerable.
    // (no version bump for the dynamic logging rate: F_IMU_RATE_DYNAMIC claims
    //  the last free flags bit, bit 7. Layout is byte-identical — same reasoning
    //  as F_FLIGHT_STABILIZATION_STATION_KEEP above; older readers ignore the bit and read
    //  ism6_update_rate_hz as the flown rate, which is exactly what it is up to
    //  the deployment step-down.)
    // v8 appends the roll-control speed gate (roll_min_speed_dmps).
    // v9 appends board_rev_code (#413): which board produced this log. Until
    //     now the only hardware hint in a log was fw_git_sha, which is seven
    //     characters of SHA and nothing else, so Data_Analysis could not tell
    //     a V7 log from a V9 one without guessing from the flight itself.
    static constexpr uint8_t VERSION = 9;

    // flags bit positions
    static constexpr uint8_t F_USE_ANGLE_CONTROL = 0;  // cascaded angle vs rate-only
    static constexpr uint8_t F_GAIN_SCHEDULE     = 1;  // gain scheduling enabled
    static constexpr uint8_t F_FLIGHT_STABILIZATION          = 2;  // flight stabilization enabled
    static constexpr uint8_t F_SERVO_ENABLED     = 3;  // servo/roll control enabled at all
    static constexpr uint8_t F_FW_DIRTY          = 4;  // build had uncommitted changes
    // bit 5: retired (was F_SOUNDS, piezo sounds enabled).  Never set by
    // current firmware; older logs may carry it.  Do not reuse.
    static constexpr uint8_t F_FLIGHT_STABILIZATION_STATION_KEEP = 6;  // flight stabilization law: 1 = station-keep, 0 = PN
                                                           // (meaningful only when F_FLIGHT_STABILIZATION set)
    static constexpr uint8_t F_IMU_RATE_DYNAMIC      = 7;  // logging rate was DYNAMIC (4k or 8k),
                                                           // not fixed: ism6_update_rate_hz below
                                                           // is the rate at the snapshot (the
                                                           // mode's boost rate, 3840 or 7680 Hz,
                                                           // which is how the two modes tell
                                                           // apart), and the log steps down to
                                                           // IMU_RATE_DYNAMIC_POST_HZ at the frame
                                                           // that first carries NSF2_DEPLOYED

    uint32_t time_us;            // micros() at snapshot
    uint8_t  version;            // = VERSION
    uint8_t  flags;              // see F_* bit positions above
    uint16_t roll_delay_ms;      // roll-control activation delay after launch (ms)

    // Inner rate PID — gain-schedule base gains (what the loop uses at V_ref)
    float    kp;
    float    ki;
    float    kd;
    float    d_lpf_hz;           // D-term low-pass cutoff (Hz; 0 = disabled)
    float    min_cmd_deg;        // fin command lower limit (deg)
    float    max_cmd_deg;        // fin command upper limit (deg)

    // Outer (cascaded angle) loop
    float    kp_angle;
    float    kp_angle_rate_cap_dps;

    // Gain schedule (meaningful only when F_GAIN_SCHEDULE set)
    float    gs_v_ref;           // reference speed (m/s)
    float    gs_v_min;           // min speed clamp (m/s)
    float    gs_scale_cap;       // max gain scale factor

    // Rate-only setpoint (deg/s)
    float    roll_rate_set_point;

    // IMU full-scale (mirror of OutStatusQueryData)
    uint8_t  ism6_low_g_fs_g;    // e.g. 16
    uint16_t ism6_high_g_fs_g;   // e.g. 256
    uint16_t ism6_gyro_fs_dps;   // e.g. 4000

    // Servo trim + timing (app "Servo" settings)
    int16_t  servo_bias_us[4];   // per-servo µs trim offset
    int16_t  servo_hz;           // PWM frequency
    int16_t  servo_min_us;       // min pulse width (µs)
    int16_t  servo_max_us;       // max pulse width (µs)

    // Camera (0 = none, 1 = GoPro, 2 = RunCam)
    uint8_t  camera_type;

    // Pyro channel config (all four channels)
    PyroConfigData pyro;

    // Firmware identity: git short SHA, NUL-terminated ("unknown" if no git)
    char     fw_git_sha[12];

    // Active roll profile (num_waypoints == 0 → rate-only)
    RollProfileData roll_profile;

    // Board→rocket mounting orientation that actually flew (v2+).
    // Mirrors OutStatusQueryData v3: quaternion is authoritative,
    // code/mode (TR_Orientation ORIENT_*) describe it.  residual is the
    // angle between the auto-detected nose vector and the snapped axis
    // (0 for manual/default; meaningful once auto-detect lands).
    uint8_t  b2r_code;            // discrete orientation code (0 = +X nose)
    uint8_t  b2r_mode;            // ORIENT_MODE_*
    int16_t  b2r_residual_cdeg;   // auto-snap residual, centi-deg
    int16_t  b2r_q[4];            // board→rocket quaternion ×10000

    // Fin-angle calibration that actually flew (v3+, #267): physical fin
    // deflection (deg) at servo_min_us / servo_max_us.
    float    fin_min_deg;
    float    fin_max_deg;

    // IMU logging rate that actually flew (v5+): the ISM6HG256 ODR in Hz.
    uint16_t ism6_update_rate_hz;

    // Flown flight stabilization target (v6+, #435).  ENU metres relative to the pad —
    // the frame flight stabilization actually flies.  A cmd-28 geodetic point is snapped
    // here AFTER the launch-time re-conversion against the frozen reference,
    // so these are the FLOWN values (the receipt-time geodetic original lives
    // in the OutStatusQueryData echo + the app's record; serial log lines
    // don't persist).  guid_tgt_src = GUID_TGT_* (0 = overhead/none,
    // 1 = cmd-28 geodetic point, 2 = cmd-65 profile E/N point).  Kept to
    // E/N + src (9 B, sizeof 219) deliberately: a lat/lon+E/N tail would
    // cross MAX_PAYLOAD (224, FlightSnapshotData-bound) and force an I2S
    // frame-size ripple across FC+OC.
    float    guid_tgt_e_m;
    float    guid_tgt_n_m;
    uint8_t  guid_tgt_src;

    // GNSS high-perf-clock OTP state at boot (v7+, #837 item 6).  One of the
    // gnss_otp::* constants above.  Pre-v7 logs decode as UNKNOWN, which is
    // exactly what they are — the state was determined and discarded.
    uint8_t  gnss_otp_state;

    // Roll-control speed gate that flew (v8+): the airspeed the vehicle had to
    // reach before control engaged, in DECI-metres/second (0.1 m/s units).
    // 0 = no speed gate, which is how every pre-v8 log decodes and exactly
    // what those flights did.  Scaled uint16 rather than a float on purpose:
    // this struct is bounded by MAX_PAYLOAD (224) and a float would spend the
    // last of that headroom for resolution a gate does not need — same reason
    // b2r_residual_cdeg and b2r_q are scaled ints.
    uint16_t roll_min_speed_dmps;

    // Which board produced this log (v9+, #413).  board_identity::encodeRevCode
    // — family in bits 4-6, number in bits 0-3, bit 7 set when the value came
    // from the IMAGE's build flag rather than the board's provisioned NVS
    // value.  0 = unknown, which is how every pre-v9 log decodes and exactly
    // what they are: the field was never recorded.
    //
    // One byte rather than a string because this struct is bounded by
    // MAX_PAYLOAD (224) and had two bytes left.  The string forms of board
    // identity stay where they already work — FC_IDENTITY over I2S and the BLE
    // status — and this is only the part a post-flight reader needs.
    //
    // Read bit 7 before trusting it: an ASSERTED value is what the image
    // believed about its own board, and #773 exists because that is circular.
    uint8_t  board_rev_code;
};
static_assert(sizeof(FlightSettingsData) == 223,
              "FlightSettingsData layout check (v9: board revision)");

// --- Full config report (#915) ---
// FC→OC over I2S.  Carries exactly what the app's config readback CANNOT
// otherwise see, so the phone can show and verify the whole editable surface
// instead of displaying profile values it has no way to check against the
// vehicle: servo trim 2-4, fin travel, fin layout, the flight stabilization
// parameters, the roll waypoints, and the orientation SETTING.
// Since v2 (#1231) also the live deployment configuration: the app's
// config_pyro readback used to be the OC echoing its own cache, so a
// divergence between what the operator configured and what the FC would
// actually fire on (#1117 dropped frame, #1131 rail-off defaults, #1078
// stale tiles) was invisible on every screen.  Since v3 (#1472) also the
// camera type the FC will act on: the readback's "camt" was the OC's cache
// too, the apps adopted it into the profile on connect, and "Send all" then
// wrote it to the FC — which is how a GoPro rocket could be switched to
// RunCam mode by an OC copy the FC never agreed to.  Since v4 also the GNSS
// antenna offset the FC holds (BLE cmd 81), for the same reason: the
// readback's "antk".."antz" were the OC's cache, so a setting the FC never
// applied (or an FC whose NVS was erased) still read as the rocket's.  Since
// #1708 also whether roll control and the gain schedule are on: the
// readback's "sen" and "gs" were the OC's cache of the last cmd 14 / cmd 22
// it relayed, so an FC that never got one, or one that applied a different
// one, was invisible to the app.
//
// Why not extend FlightSettingsData: that struct is 219 bytes against a
// MAX_PAYLOAD of 224, and the fin layout plus the flight stabilization parameters need
// ~63 more.  It is also emitted at the PRELAUNCH→INFLIGHT transition and
// logged into the flight .bin — a different job from a pre-flight readback.
//
// Why PUSHED rather than requested: the FC emits this at boot, on every
// accepted config change, and slowly while not INFLIGHT.  A request/response
// would have cost a second message code, and this space has three values left
// (0xFB here, 0xFC and 0xFD after it).  The push also self-heals an OC that
// rebooted independently, which a connect-time request would not.
//
// Composed from the very structs the app writes rather than re-listing their
// fields: a field that moves in ServoConfigData / FinConfigData /
// FlightStabilizationConfigData / RollProfileData moves here with it, and their existing
// offsetof pins already guard the internal order.
struct __attribute__((packed)) ConfigReportData
{
    // v1 (#915): 169 bytes, through `roll`.  v2 (#1231): + `pyro`, 193
    // bytes.  v3 (#1472): + `camera_type`, 194 bytes.  v4 (BLE cmd 81): +
    // `antenna`, 201 bytes.  v5: + `flight_stabilization_tilt`, 209 bytes.  v6: +
    // `pyro_ascent`, 213 bytes; since #1708 + `roll_ctrl`, 214 bytes, then +
    // `rate_tilt`, 222 bytes, both STILL VERSION 6.  Each version is a byte-exact PREFIX of the next — the OC
    // accepts all six and simply has nothing FC-sourced to serve for the
    // groups an older sender lacks.
    // An OC OLDER than its FC refuses a newer version outright (it will not
    // reinterpret a layout it does not know), so a v6 FC behind a pre-v6 OC
    // has no report at all until the OC is updated — the OTA relay updates
    // the OC first, which is the order that never hits this.  `roll_ctrl` is
    // told apart by the frame's length instead, so it adds no such step: a
    // v6 OC from before it takes any version-6 frame of 213 bytes or more
    // and reads the first 213, so an FC flashed on its own (USB) still
    // reports to it.  `rate_tilt` does the same: an OC from before it reads
    // the first 214.  The report is now 2 bytes under MAX_PAYLOAD, so nothing
    // more fits: the next setting needs a message of its own, as the ascent
    // limits (PyroAscentLimitsData) have in PYRO_ASCENT_REPORT_MSG.
    static constexpr uint8_t VERSION = 6;

    // flags bit positions
    // bit 0: retired (was F_SOUNDS, piezo sounds enabled).  Never set by
    // current firmware.  Do not reuse.
    // Set when imu_orient_setting below came from the FC's own NVS record
    // rather than the compile-time board fallback.  This is what lets the OC
    // tell "the FC deliberately holds AUTO" from "the FC has never been told":
    // in the first case the FC's setting wins, in the second the OC re-pushes
    // the setting it still remembers (and the FC then persists it).  Without
    // the bit, reflashing either board silently loses whichever one's memory
    // the other happened to overwrite.
    static constexpr uint8_t F_ORIENT_FROM_NVS = 1;
    // Set when `pyro` below is a stored record (the FC's NVS, or a config
    // frame applied this boot — which is written to NVS in the same step)
    // rather than the zeroed compile-time default of a board that has never
    // been told.  Both look like "all four channels disabled" on the wire;
    // only the first is a configuration somebody chose.  The app renders
    // the second as an advisory, not as four switched-off channels.
    static constexpr uint8_t F_PYRO_FROM_NVS = 2;
    // v3 (#1472).  Set when `camera_type` below is a stored record (the FC's
    // NVS `rocket`/`camt`, or a camera frame applied this boot — written to
    // NVS in the same step) rather than config::CAMERA_TYPE, the compiled
    // default of a board that has never been told.  Never set by a v1/v2
    // sender, which has no `camera_type` at all.
    static constexpr uint8_t F_CAMERA_FROM_NVS = 3;
    // v4.  Set when `antenna` below is a stored record (the FC's NVS
    // `antenna`/`ofs`, or an antenna frame applied this boot — written to
    // NVS in the same step) rather than the unknown a board that has never
    // been told starts on.  Both can read "unknown" on the wire; only the
    // first is a setting somebody chose, and the OC re-sends its own copy to
    // the second, as it does the orientation (F_ORIENT_FROM_NVS).  Never set
    // by the Beetle's FC (TR_BOARD_M2, as the V1's before it), which keeps no
    // antenna offset.
    static constexpr uint8_t F_ANTENNA_FROM_NVS = 4;

    // #1708: `roll_ctrl` bit positions.  The FC's LIVE settings, the
    // ones its control loop reads: servo_enabled (forced off on a board with
    // no servo pins, whatever its NVS says) and gain_sched_enabled.
    static constexpr uint8_t RC_SERVO_ENABLED = 0;   // roll control (cmd 14)
    static constexpr uint8_t RC_GAIN_SCHED    = 1;   // the gain schedule (cmd 22)

    uint32_t time_us;              // micros() at build — first, so the generic
                                   // frame parser's "timestamp = first 4
                                   // payload bytes" convention still holds
    uint8_t  version;              // = VERSION
    uint8_t  imu_orient_setting;   // IMU_ORIENT_AUTO, or a manual code 0..23.
                                   // The SETTING, not the active frame — the
                                   // active one is already in the status query
                                   // as b2r_code/b2r_mode, and the two differ
                                   // whenever pad-gravity detect has re-snapped
                                   // an AUTO rocket.
    uint8_t  flags;                // see F_* above
    uint8_t  _pad;

    ServoConfigData    servo;      // biases 1-4, hz, pulse endpoints, fin travel
    FinConfigData      fin;        // ring azimuths + both reverse masks
    FlightStabilizationConfigData flight_stabilization;   // enable + every PN / station-keep parameter
    RollProfileData    roll;       // waypoints (num_waypoints == 0 → rate-only)
    // v2 (#1231).  The FC's LIVE pyro_config — the struct servicePyroChannels()
    // reads — not a copy of what was last written to it.  Appended after
    // `roll` so a v1 report stays a prefix; see VERSION.
    PyroConfigData     pyro;
    // v3 (#1472).  The FC's LIVE runtime_camera_type — the value cameraStart()
    // dispatches on (CAM_TYPE_NONE / GOPRO / RUNCAM) — so the app can show and
    // adopt the camera mode the FC will actually drive, not the OC's copy of
    // the last cmd 33 it relayed.  Appended after `pyro` so a v2 report stays
    // a prefix; see VERSION.
    uint8_t            camera_type;
    // v4.  The GNSS antenna offset the FC holds (AntennaOffsetConfigData,
    // BLE cmd 81): the setting in the board's frame that the raw-GNSS
    // filter is given on the ground where it flies, not the OC's copy of the
    // last cmd 81 it relayed.  All zero (unknown) with F_ANTENNA_FROM_NVS
    // clear on the Beetle V2's FC.  Appended after `camera_type` so a v3 report stays
    // a prefix; see VERSION.
    AntennaOffsetConfigData antenna;
    // v5.  The flight stabilization tilt limits the FC will latch at (cmd 65's tail) —
    // its live values, NVS or compiled defaults alike, since every FC has a
    // pair it will fly.  Not inside `flight_stabilization`: see FlightStabilizationTiltLimitData.
    // Appended after `antenna` so a v4 report stays a prefix; see VERSION.
    FlightStabilizationTiltLimitData   flight_stabilization_tilt;
    // v6.  The ascent channels' tilt when it fires (cmd 34's tail at 24) the
    // FC holds beside `pyro`, live.  Not inside `pyro`: see PyroAscentConfigData.
    // Appended after `flight_stabilization_tilt` so a v5 report stays a prefix; see
    // VERSION.
    PyroAscentConfigData    pyro_ascent;
    // #1708.  Whether roll control and the gain schedule are on, as the FC
    // flies them: bits RC_* above.  Appended after `pyro_ascent`, so a
    // 213-byte version-6 report is a prefix; present when the frame is 214
    // bytes or more (see VERSION).
    uint8_t                 roll_ctrl;
    // The additions to the guided fin command the FC flies (cmd 65's tail at
    // 53), live, in tenths.  Appended after `roll_ctrl`, so a 214-byte
    // version-6 report is a prefix; present when the frame is 222 bytes or
    // more (see VERSION).
    FlightStabilizationRateTiltReport rate_tilt;
};
static_assert(sizeof(ConfigReportData) == 222,
              "ConfigReportData layout check (v6 213 + #1708's roll_ctrl 1 + rate_tilt 8)");
// Nested-struct starts are wire ABI: the OC parses this by memcpy of the
// whole thing, so a member reordered here silently reinterprets every field
// after it.
static_assert(offsetof(ConfigReportData, servo) == 8 &&
              offsetof(ConfigReportData, fin) == 30 &&
              offsetof(ConfigReportData, flight_stabilization) == 48 &&
              offsetof(ConfigReportData, roll) == 93 &&
              offsetof(ConfigReportData, pyro) == 169 &&
              offsetof(ConfigReportData, camera_type) == 193 &&
              offsetof(ConfigReportData, antenna) == 194 &&
              offsetof(ConfigReportData, flight_stabilization_tilt) == 201 &&
              offsetof(ConfigReportData, pyro_ascent) == 209 &&
              offsetof(ConfigReportData, roll_ctrl) == 213 &&
              offsetof(ConfigReportData, rate_tilt) == 214,
              "ConfigReportData member order is wire ABI");
// The OC copies an older report by these lengths, so each must equal the
// whole of that version's layout — v1 is everything before `pyro`, v2
// everything before `camera_type`, v3 everything before `antenna`, v4
// everything before `flight_stabilization_tilt`, v5 everything before `pyro_ascent`, a
// v6 from before #1708 everything before `roll_ctrl`.
static_assert(offsetof(ConfigReportData, pyro) == 169,
              "v1 ConfigReportData must remain a byte-exact prefix of v2");
static_assert(offsetof(ConfigReportData, camera_type) == 193,
              "v2 ConfigReportData must remain a byte-exact prefix of v3");
static_assert(offsetof(ConfigReportData, antenna) == 194,
              "v3 ConfigReportData must remain a byte-exact prefix of v4");
static_assert(offsetof(ConfigReportData, flight_stabilization_tilt) == 201,
              "v4 ConfigReportData must remain a byte-exact prefix of v5");
static_assert(offsetof(ConfigReportData, pyro_ascent) == 209,
              "v5 ConfigReportData must remain a byte-exact prefix of v6");
static_assert(offsetof(ConfigReportData, roll_ctrl) == 213,
              "a 213-byte v6 ConfigReportData must remain a byte-exact prefix (#1708)");
static_assert(offsetof(ConfigReportData, rate_tilt) == 214,
              "a 214-byte v6 ConfigReportData must remain a byte-exact prefix");

// --- Log Buffer Stats Data (OC self-emitted, ~1 Hz while logging) -----------
// Snapshot of the OC's ring-buffer health written into the flight log so the
// per-flight .bin records exactly how much MRAM the session actually used.
// This is the data point we need to decide if the current 1 Mbit MR25H10
// (128 KB) is over-provisioned and we can drop to a smaller / cheaper part.
//
// All counters are cumulative since boot (the OC doesn't reset between
// sessions in normal operation); analysis tooling pulls the *last* sample
// before close to get the per-flight peak.
typedef struct __attribute__((packed))
{
    uint32_t time_us;                  // micros() at emit
    uint32_t ring_size;                // ring capacity in bytes
                                       //   (MRAM region size when MRAM is wired,
                                       //    else RAM fallback ring size)
    uint32_t ring_fill;                // current bytes resident in ring at emit
    uint32_t ring_highwater;           // peak ring fill since boot
    uint32_t ring_overruns;            // count of overrun events since boot
    uint32_t ring_drop_oldest_bytes;   // cumulative bytes dropped from tail since boot
    uint32_t ring_bad_sof_clears;      // ring-clear events from corrupt-tail recovery

    // v2 (#1659): the receive side of the FC->OC I2S link, so a hole in the
    // log can be pinned on a flash stall, the parser or the link from the log
    // alone. The 2026-10-24 RIM66 gap could only be attributed by inference.
    uint32_t rx_peak;                  // I2S rx_ring high-water since the previous
                                       //   record, bytes: 352.8 B per ms the
                                       //   parser was held off at 88200
    uint32_t rx_overflow_bytes;        // bytes the RX ISR dropped on a full
                                       //   rx_ring, since boot
    uint32_t rx_bad_crc;               // link frames that failed their CRC, since boot
    uint32_t rx_resync_bytes;          // bytes skipped hunting for a frame start,
                                       //   since boot
    uint32_t parser_max_us;            // longest single parse pass since the
                                       //   previous record
    uint32_t flash_stall_max_us;       // longest stretch the RX ISR ran with the
                                       //   flash cache off (a flash op; long ones
                                       //   are erases)
                                       //   since the previous record, to within one
                                       //   DMA buffer (~2.9 ms); 0 = none seen
} LogBufferStatsData;
static_assert(sizeof(LogBufferStatsData) == 52,
              "LogBufferStatsData must be 52 bytes (v2, #1659: +link receive health)");

// Payload length of the pre-#1659 frame. Kept so decoders can accept both,
// and sent by the legacy single-MCU mini, which has no I2S link to report.
static constexpr size_t SIZE_OF_LOG_BUFFER_STATS_V1 = 28;
static_assert(offsetof(LogBufferStatsData, rx_peak) == SIZE_OF_LOG_BUFFER_STATS_V1,
              "v1 LogBufferStatsData must remain a byte-exact prefix of v2");

// --- Out computer identity (#1658, OC self-emitted ~1 Hz while logging) -----
// Which computer wrote this log, written into the log itself, so a .bin read
// straight off the board, converted again, or pulled by the host tools still
// names its computer. Until this the unit ID and name reached only the BLE
// readback and the LoRa beacon, and a phone recorded them only if it was the
// one that downloaded the flight (the summary's `source` block).
//
// Sent every stats interval rather than once at file open: before launch the
// log ring is drop-oldest and keeps only about a second, so a one-shot frame
// written at open is gone after a long pad wait. The FC's FLIGHT_SETTINGS
// repeats for the same reason. The FC's own identity is already in the log
// (FLIGHT_SETTINGS' fw_git_sha and board_rev_code).
//
// Strings are fixed fields, NUL-padded, and not NUL-terminated when full.
typedef struct __attribute__((packed))
{
    uint32_t time_us;          // esp_timer at emit: the OC's clock, like LogBufferStats
    uint8_t  version;          // OC_IDENTITY_VERSION
    uint8_t  network_id;
    uint8_t  rocket_id;
    uint8_t  board_rev_code;   // board_identity::encodeRevCode, as in FlightSettingsData:
                               //   the provisioned board, else the image's own claim
                               //   with bit 7 set; 0 = unknown
    char     unit_id[8];       // last 4 bytes of the MAC as hex, "a1b2c3d4"
    char     unit_name[20];    // the BLE rename cap (cmd 40); default "TR-R-xxxx"
    char     fw_version[32];   // esp_app_desc_t::version, "<sha>[-dirty]-<board>+<build>"
} OcIdentityData;
static_assert(sizeof(OcIdentityData) == 68, "OcIdentityData must be 68 bytes");
static_assert(offsetof(OcIdentityData, board_rev_code) == 7 &&
              offsetof(OcIdentityData, unit_id) == 8 &&
              offsetof(OcIdentityData, unit_name) == 16 &&
              offsetof(OcIdentityData, fw_version) == 36,
              "OcIdentityData member order is wire ABI (the apps and Python decode it)");
static constexpr uint8_t OC_IDENTITY_VERSION = 1;

// --- Flight Stabilization Telemetry Data (sent at ~10 Hz during guided coast) ---
// Logged to the flight log as FLIGHT_STABILIZATION_TELEM_MSG (0xCA). NOTE: the field
// names prior to this struct's extension were misleading — pitch_cmd/yaw_cmd
// actually held PN acceleration commands and pitch_fin/yaw_fin held the LOS
// angle and closing velocity, NOT fin deflections. Fields are now named for
// their true contents, and the genuinely-commanded pitch/yaw fin deflections
// (the flight stabilization analogue of NonSensorData.roll_cmd) are logged explicitly.
typedef struct __attribute__((packed))
{
    uint32_t time_us;            // FC monotonic time (us)
    int16_t  accel_cmd_n_cmps2;  // PN acceleration command, North (m/s^2 x100)
    int16_t  accel_cmd_e_cmps2;  // PN acceleration command, East  (m/s^2 x100)
    int16_t  lateral_offset_cm;  // lateral distance from pad vertical (cm)
    int16_t  los_angle_cdeg;     // line-of-sight angle to target (deg x100)
    int16_t  closing_vel_cmps;   // closing velocity to target (m/s x100)
    int16_t  pitch_fin_cmd_cdeg; // commanded pitch fin deflection, pre-mix (deg x100)
    int16_t  yaw_fin_cmd_cdeg;   // commanded yaw fin deflection, pre-mix (deg x100)
    uint8_t  guid_flags;         // bit 0: flight_stabilization_active, bit 1: burnout_detected,
                                 // bits 2-7: why it is not steering (tilt latch, speed
                                 // floor, EKF, no origin, no heading, fins held) --
                                 // GF_* in flight_computer/main/flight_stabilization_gate_policy.h.
                                 // Frames with bit 0 clear are the ~10 Hz status stream
                                 // sent while flight stabilization is enabled in flight but not
                                 // steering; their command fields are 0.
} FlightStabilizationTelemData;
static_assert(sizeof(FlightStabilizationTelemData) == 19, "FlightStabilizationTelemData must be 19 bytes");

// --- Final fin-actuator status (FIN_STATUS_MSG 0x76) ------------------------
// Log-only, FC→OC over I2S, at FIN_STATUS_RATE_HZ while INFLIGHT.  Per-fin
// logical command and final servo pulse, after TR_ServoControl's physical
// fin-calibration clamp and per-servo bias.  The high nibble of flags is the
// guided mixer's max_fin clamp mask; the low nibble says which path was
// driving and whether the physical stops were reached.  The full-flight
// full-rate per-fin commands remain reconstructable from FlightStabilizationTelemData
// (pre-mix pitch/yaw), NonSensorData.roll_cmd and the launch ConfigReportData
// snapshot; this 5 Hz frame is the explicit final-actuator record and costs
// 150 B/s on the I2S link (22-byte payload + framing, budgeted in
// tests_cpp/test_i2s_link_budget.cpp).
typedef struct __attribute__((packed))
{
    uint32_t time_us;
    int16_t  fin_cmd_cdeg[4];   // final logical fin command, deg x100
    uint16_t fin_pulse_us[4];   // final pulse written, us
    uint8_t  flags;             // FIN_STATUS_* bits
    uint8_t  version;           // FIN_STATUS_VERSION
} FinStatusData;
static_assert(sizeof(FinStatusData) == 22, "FinStatusData must be 22 bytes");
static constexpr uint8_t FIN_STATUS_VERSION = 1;
static constexpr uint8_t FIN_STATUS_FLAG_FLIGHT_STABILIZATION_ACTIVE = 1u << 0;
static constexpr uint8_t FIN_STATUS_FLAG_SERVO_ENABLED   = 1u << 1;
static constexpr uint8_t FIN_STATUS_FLAG_OUTPUTS_LOCKED  = 1u << 2;
static constexpr uint8_t FIN_STATUS_FLAG_PHYSICAL_SAT    = 1u << 3;
static constexpr uint8_t FIN_STATUS_MIXER_SAT_SHIFT      = 4;

// --- High-rate system-ID record (FLIGHT_STABILIZATION_ID_MSG 0x77) ----------------------
// Log-only, FC→OC, 500 Hz while the configured IMU log rate is <=3840 Hz (the
// normal 4k-dynamic flight and the Dec 6 configuration).  At 8k-dynamic the
// flash guard is tighter than the extra 26 kB/s this adds, so the record is
// skipped there; p/q/r are still in the IMU stream and qbar/VT/alpha/beta can
// be derived from NonSensor.  It exists to bring the fast roll/pitch loop's
// states and final actuator commands into one time-aligned ID table:
//   - qbar/V_T/alpha/beta and body rates from the EKF/IMU attitude and velocity
//   - final per-servo logical command and commanded pulse (there is no measured
//     fin-position feedback, so "actual" is the commanded pulse after servo
//     calibration/bias)
//   - the same saturation/limit flags as FlightStabilizationTelemData, plus the effective
//     accel->fin mapping and the aim point/law
// Rates are p (roll) / q (pitch) / r (yaw) in body FRD, deg/s * 10.
// alpha/beta are computed from the EKF ground-relative velocity and attitude
// (no air-data sensor/wind estimate on the vehicle).
typedef struct __attribute__((packed))
{
    uint32_t time_us;
    uint16_t qbar_pa;            // dynamic pressure, Pa
    int16_t  v_total_cmps;       // EKF total speed, cm/s
    int16_t  alpha_cdeg;         // angle of attack, deg x100
    int16_t  beta_cdeg;          // sideslip, deg x100
    int16_t  p_ddps;             // body-X roll rate, deg/s x10 (FRD)
    int16_t  q_ddps;             // body-Y pitch rate, deg/s x10
    int16_t  r_ddps;             // body-Z yaw rate, deg/s x10
    int16_t  fin_cmd_cdeg[4];    // final physical fin command, deg x100
    uint16_t fin_pulse_us[4];    // final commanded servo pulse, us
    uint16_t accel_to_fin_x1000; // accel->fin gain flown on this pass, deg/(m/s2) x1000: the setting,
                                 // reduced at speed when gain_fall_speed_mps is set
    int16_t  target_e_cm;        // aim point East of pad, cm
    int16_t  target_n_cm;        // aim point North of pad, cm
    uint8_t  law;                // GUIDE_LAW_*
    uint16_t flags;              // FLIGHT_STABILIZATION_ID_FLAG_* bits
    uint8_t  version;            // FLIGHT_STABILIZATION_ID_VERSION
} FlightStabilizationIdData;
static_assert(sizeof(FlightStabilizationIdData) == 44, "FlightStabilizationIdData must be 44 bytes");
static constexpr uint8_t FLIGHT_STABILIZATION_ID_VERSION = 1;
static constexpr uint16_t FLIGHT_STABILIZATION_ID_FLAG_ACTIVE        = 1u << 0;
static constexpr uint16_t FLIGHT_STABILIZATION_ID_FLAG_BURNOUT       = 1u << 1;
static constexpr uint16_t FLIGHT_STABILIZATION_ID_FLAG_ROLL_ONLY     = 1u << 2;
static constexpr uint16_t FLIGHT_STABILIZATION_ID_FLAG_OUTPUTS_LOCKED = 1u << 3;
static constexpr uint16_t FLIGHT_STABILIZATION_ID_FLAG_MIXER_SAT_SHIFT = 4;  // bits 4-7
static constexpr uint16_t FLIGHT_STABILIZATION_ID_FLAG_ACCEL_SAT     = 1u << 8;
static constexpr uint16_t FLIGHT_STABILIZATION_ID_FLAG_PHYS_SAT      = 1u << 9;
static constexpr uint16_t FLIGHT_STABILIZATION_ID_FLAG_SERVO_ENABLED = 1u << 10;
static constexpr uint16_t FLIGHT_STABILIZATION_ID_FLAG_EKF_INVALID   = 1u << 11;
static constexpr uint16_t FLIGHT_STABILIZATION_ID_FLAG_FIN_PULSE     = 1u << 12;  // a measuring pulse has the pitch or yaw fins

// --- Flight snapshot (#104 follow-up) ---
// Periodic snapshot of FC flight state for crash recovery.  Sent FC→OC
// over I2S at 10 Hz during INFLIGHT; OC stores the latest in a reserved
// MRAM region.  On reboot, FC requests the snapshot back via I2C
// (GET_FLIGHT_SNAPSHOT) and restores state if the magic+CRC validate.
//
// Replaces the older NVS-based recovery — keeping NVS writes off the FC
// kept loop_fc free of the ~70-90 ms periodic stalls (#104).
//
// Sized to fit one I2S frame: payload ≤ MAX_PAYLOAD, ≤ 255 byte length.
//
// EKF covariance is stored as the diagonal only (15 floats) instead of
// the full 15×15 matrix (225 floats).  On recovery, the EKF rebuilds
// off-diagonals from zero — cross-correlations are re-discovered within
// ~0.5-1 s of running the filter, but the per-state uncertainty is
// preserved exactly.  This is the wire-format compromise that keeps the
// snapshot in a single I2S frame.
struct __attribute__((packed)) FlightSnapshotData
{
    static constexpr uint32_t MAGIC   = 0xF1A75A7E;  // distinct from old NVS magic (0xF1A7C0DE)
    static constexpr uint8_t  VERSION = 6;           // v2: 4-channel pyro layout, no per-channel ARM
                                                     // v3: board→rocket orientation (b2r_*)
                                                     // v4: sim_flight flag (reclaimed from pad)
                                                     // v5: max_alt_m + max_speed_mps
                                                     //     (reclaimed from ekf_euler, same offsets;
                                                     //      size stays 224, meaning changes)
                                                     // v6: layout unchanged; where the raw-GNSS
                                                     //     filter is the navigation filter,
                                                     //     ekf_pos_rrm[2] is its height above the
                                                     //     ellipsoid (GpsInsEKF's was above the
                                                     //     geoid). A v5 frame from an older image,
                                                     //     still held by the OC across a reflash,
                                                     //     is refused, not restored off by the
                                                     //     geoid separation (#1626 K11)

    // --- Header ---
    uint32_t magic;
    uint8_t  version;
    uint8_t  rocket_state;
    // 1 = snapshot was built during a SIMULATED flight (v4).  isSimActive()
    // does not survive a reboot, so restore paths MUST refuse sim snapshots:
    // restoring one would resume LIVE INFLIGHT with the pyro dry-fire gate
    // off and bench igniters connected.  Restore paths also refuse v3
    // snapshots outright (version check) — a v3 frame can't prove it wasn't
    // a sim flight.
    uint8_t  sim_flight;
    // GnssAscentGate state (reclaimed from pad[1], 2026-09-26): whether the
    // GNSS vertical is feeding the EKF yet and why — low nibble 1 pad, 2 held out,
    // 3 admitted (altitude agreed with the barometer), 4 admitted (agreed
    // with the EKF's own altitude: the barometer could not vouch), 5 admitted
    // (the barometer was judged stuck); bit 7 set while the barometer is
    // judged stuck and not fused; bit 6 set once it has been judged stuck this
    // flight, so it casts no apogee vote (#1764; never set by an older writer,
    // whose restore falls back on code 5 and bit 7).  Size- and offset-neutral,
    // and 0 — what every older writer left here — reads "not recorded", which
    // a restore treats as "not admitted": GNSS must qualify again.  Fail-safe,
    // so no VERSION bump.  Codes: GnssAscentGate.h.
    uint8_t  gnss_admission;

    // --- Flight timestamps (relative to launch) ---
    uint32_t flight_elapsed_ms;
    uint32_t apogee_elapsed_ms;
    uint32_t burnout_elapsed_ms;

    // --- Pyro state (safety-critical) ---
    // "Armed" is no longer snapshotted: with per-fire arming, the ARM
    // pin is only HIGH momentarily, and a reboot leaves it LOW anyway.
    // On recovery we re-fire any channel that had not started whose trigger
    // condition is still satisfied.
    //
    // pyroN_fired, #1760: 0 not started, 1 fired (Done: the pulse ran its
    // length, every older writer's only non-zero value; or restored as spent
    // after a reset that cut it short), 2 started (in its arm settle or pulse
    // when the snapshot was taken; its pulse waits until the OC holds this). A restore treats any
    // non-zero value as spent, so a fire that had started is never repeated:
    // one whose own short reset the FC used to fire again on every boot.
    // Values in flight_computer/main/pyro_restore_policy.h. Size- and
    // offset-neutral, and every older snapshot reads as before: no VERSION
    // bump.
    uint8_t  pyro_apogee_detected;
    uint8_t  pyro1_fired;
    uint8_t  pyro2_fired;
    uint8_t  pyro3_fired;
    uint8_t  pyro4_fired;
    // Board→rocket orientation that was active at launch (v3, reclaimed
    // from pad2).  Restored BEFORE the EKF state below — the quaternion,
    // velocities and biases were all estimated in this rocket frame, so a
    // post-reboot boot-default orientation would silently invalidate them.
    uint8_t  b2r_code;            // discrete orientation code
    // Low nibble: ORIENT_MODE_* (SNAP_B2R_MODE_MASK).  #1755, high bits: bit 7
    // (SNAP_B2R_DISPROVED) set when the boost thrust axis disproved this AUTO
    // frame, bits 4-6 (SNAP_B2R_AXIS_*) that axis's nearest rocket-frame axis,
    // 1-6 = +X, -X, +Y, -Y, +Z, -Z (0 = none).  A restore then reads burnout,
    // the roll rate and the pitch voter as the flight before the reboot did.
    // Size- and offset-neutral, and every older writer left the high bits 0,
    // which reads "not disproved": the frame as before.  No VERSION bump.
    uint8_t  b2r_mode;
    // #834 item 4: did the pad datum below come from a CONVERGED pad average?
    // The GNSS main-deploy backstop measures from it, and an
    // under-converged pad datum has been measured 132 m off — far past the
    // backstop's margin. ref_pos_count cannot be recomputed after a reboot
    // (the accumulator is frozen), so the evidence has to ride the snapshot.
    // Reclaimed from pad2[1]: size- and offset-neutral, and 0 (what every
    // older writer left here) means "no evidence", which disables the
    // backstop — fail-safe, so no VERSION bump is needed.
    // Bit 0 is that verdict. Bits 1-7: the backstop's own height datum (the
    // receiver's fix heights over the same pad fixes) less ref_alt_m, signed
    // whole meters, -64..+63 (0 wherever the datum is the receiver's own;
    // where it is the raw-GNSS filter's, the 2026-11-21 flight's was -11).
    // Older writers wrote 0 or 1: the backstop measured from ref_alt_m.
    // flight_computer/main/pad_datum_floor.h snapshotByte.
    uint8_t  ref_datum_converged;

    // --- Flight references ---
    float    ground_pressure_pa;
    double   ref_lat_rad;
    double   ref_lon_rad;
    double   ref_alt_m;

    // --- Control state flags ---
    // ekf_initialized, #1762: bit 0 (SNAP_EKF_STARTED) the navigation filter
    // started, bit 1 (SNAP_EKF_WITHOUT_GNSS) on a degraded start (the IMU and
    // the barometer, GNSS held out), which a restore keeps for the flight.
    // Every older writer wrote 0 or 1, which reads as before (started on
    // fixes); any non-zero value is a started filter. Size- and
    // offset-neutral, no VERSION bump. flight_computer/main/nav_start_policy.h.
    uint8_t  ekf_initialized;
    uint8_t  flight_stabilization_enabled;
    uint8_t  burnout_detected;
    // servo_enabled: bit 0 (SNAP_SERVO_ENABLED) servo control on; #1768, bit 1
    // (SNAP_SERVO_FINS_CUT) the eject has cut the fins' pulses and rail, which
    // a restore keeps for the flight. Every older writer wrote 0 or 1, which
    // reads as before. Size- and offset-neutral, no VERSION bump.
    uint8_t  servo_enabled;

    // --- EKF state (covariance reduced to diagonal) ---
    double   ekf_pos_rrm[3];
    float    ekf_vel_ned_mps[3];
    float    ekf_quat[4];
    float    ekf_accel_bias[3];
    float    ekf_gyro_bias[3];
    float    ekf_P_diag[15];      // diagonal of P[15][15]
    uint32_t ekf_t_prev_us;

    // --- v5: reclaimed from ekf_euler[3], exactly in its place ------------
    // ekf_euler was a CACHE. EkfStateSnapshot documents it as "cached Euler
    // angles", and the filter recomputes it from quat_BL_ via Quat2Euler on
    // every update — so carrying it cost 12 wire bytes to ship a value the
    // receiver can derive from ekf_quat above. setState() now derives it on
    // restore, the same way it already rebuilds the DCM from the quaternion
    // (#386), which also makes an inconsistent euler/quat pair unspellable.
    //
    // Spending those 12 bytes here rather than appending is deliberate:
    // sizeof(FlightSnapshotData) IS MAX_PAYLOAD (224), so growing this struct
    // moves the wire-wide frame ceiling and forces an I2S frame-size ripple
    // across FC + OC + mini — the cost this file twice refuses to pay (see
    // guid_tgt_e_m and roll_min_speed_dmps). Reusing the slot keeps the size
    // and EVERY other field offset identical, so v4 and v5 differ in meaning
    // only, which is the contract the Python decoder already relies on.
    //
    // #1154 item 9: the running flight maxima. Without these a reboot-
    // recovered flight reported an apogee measured only from the reboot
    // onward, because max_alt_m/max_speed_mps restart at 0 on boot.
    float    max_alt_m;           // v5 (was ekf_euler[0])
    float    max_speed_mps;       // v5 (was ekf_euler[1])
    // v5 (was ekf_euler[2]). Every image whose navigation filter is the
    // raw-GNSS filter (TR_RAW_NAV_P4: the mosaic, the GNSS board, the PX1105R)
    // writes the receiver's geoid separation here, m: that filter keeps heights
    // above the ellipsoid (ekf_pos_rrm[2] is one) and turns them to MSL with it,
    // and a reboot in flight may have no receiver to ask (a crash boot leaves
    // the mosaic out). 0 = not recorded (GpsInsEKF's images, and the receivers
    // that give heights with no separation): the restore then keeps whatever
    // separation it has.
    float    reserved_v5;

    // Board→rocket quaternion ×10000 (v3) — authoritative rotation,
    // covers AUTO_EXACT mountings the discrete code can't express.
    int16_t  b2r_q[4];

    // --- Integrity (CRC32 over all preceding bytes) ---
    uint32_t crc32;
};
static_assert(sizeof(FlightSnapshotData) == 224,
              "FlightSnapshotData must be 224 bytes — fits one I2S frame and one I2C TX response");
// FlightSnapshotData.b2r_mode (#1755): the mode in the low nibble, the boost
// thrust-axis verdict in the high bits.  Encoded and decoded by the flight
// computer's thrust_axis_policy.h; Data_Analysis decodes the same bits.
static constexpr uint8_t SNAP_B2R_MODE_MASK  = 0x0Fu;
static constexpr uint8_t SNAP_B2R_DISPROVED  = 0x80u;
static constexpr uint8_t SNAP_B2R_AXIS_SHIFT = 4;
static constexpr uint8_t SNAP_B2R_AXIS_MASK  = 0x70u;   // 1-6 = +X, -X, +Y, -Y, +Z, -Z
// FlightSnapshotData.ekf_initialized (#1762)
static constexpr uint8_t SNAP_EKF_STARTED      = 0x01u;
static constexpr uint8_t SNAP_EKF_WITHOUT_GNSS = 0x02u;
// FlightSnapshotData.servo_enabled (#1768)
static constexpr uint8_t SNAP_SERVO_ENABLED  = 0x01u;
static constexpr uint8_t SNAP_SERVO_FINS_CUT = 0x02u;

static constexpr size_t SIZE_OF_GNSS_DATA = sizeof(GNSSData);
static constexpr size_t SIZE_OF_BMP585_DATA     = sizeof(BMP585Data);
static constexpr size_t SIZE_OF_ISM6HG256_DATA  = sizeof(ISM6HG256Data);
static constexpr size_t SIZE_OF_MMC5983MA_DATA  = sizeof(MMC5983MAData);
static constexpr size_t SIZE_OF_IIS2MDC_DATA    = sizeof(IIS2MDCData);
static constexpr size_t SIZE_OF_POWER_DATA      = sizeof(POWERData);
static constexpr size_t SIZE_OF_NON_SENSOR_DATA = sizeof(NonSensorData);
// --- #386: wire-layout offset pins ------------------------------------
// The cross-device structs are size-pinned, but a same-size field reorder
// or type swap passes a size assert silently and scrambles every consumer
// of the wire format. Pin every field offset so any layout change is a
// loud compile error on firmware and host builds alike. Values were
// derived from the declared layouts; the compiler proves each line.
static_assert(sizeof(LoRaFastData) == 55, "LoRaFastData wire size");
static_assert(sizeof(LoRaSlowData) == 27, "LoRaSlowData wire size");
// Shared header — byte-identical in both frames, which is what makes
// dispatch-before-you-know-the-size safe. If these ever diverge, a receiver
// reads ver_type out of the middle of a payload field.
static_assert(offsetof(LoRaFrameHeader, network_id) == 0, "hdr.network_id moved");
static_assert(offsetof(LoRaFrameHeader, rocket_id) == 1, "hdr.rocket_id moved");
static_assert(offsetof(LoRaFrameHeader, next_channel_idx) == 2, "hdr.next_channel_idx moved");
static_assert(offsetof(LoRaFrameHeader, seq) == 3, "hdr.seq moved");
static_assert(offsetof(LoRaFrameHeader, ver_type) == 5, "hdr.ver_type moved");
static_assert(offsetof(LoRaFrameHeader, flags_state) == 6, "hdr.flags_state moved");

static_assert(offsetof(LoRaFastData, hdr) == 0, "fast.hdr moved");
static_assert(offsetof(LoRaFastData, num_sats) == 7, "fast.num_sats moved");
static_assert(offsetof(LoRaFastData, pdop_u8) == 8, "fast.pdop_u8 moved");
static_assert(offsetof(LoRaFastData, hacc_u8) == 9, "fast.hacc_u8 moved");
static_assert(offsetof(LoRaFastData, ecef_x_m) == 10, "fast.ecef_x_m moved");
static_assert(offsetof(LoRaFastData, ecef_y_m) == 13, "fast.ecef_y_m moved");
static_assert(offsetof(LoRaFastData, ecef_z_m) == 16, "fast.ecef_z_m moved");
static_assert(offsetof(LoRaFastData, acc_x_x10) == 19, "fast.acc_x_x10 moved");
static_assert(offsetof(LoRaFastData, acc_y_x10) == 21, "fast.acc_y_x10 moved");
static_assert(offsetof(LoRaFastData, acc_z_x10) == 23, "fast.acc_z_x10 moved");
static_assert(offsetof(LoRaFastData, gyro_x_x10) == 25, "fast.gyro_x_x10 moved");
static_assert(offsetof(LoRaFastData, gyro_y_x10) == 27, "fast.gyro_y_x10 moved");
static_assert(offsetof(LoRaFastData, gyro_z_x10) == 29, "fast.gyro_z_x10 moved");
static_assert(offsetof(LoRaFastData, q0) == 31, "fast.q0 moved");
static_assert(offsetof(LoRaFastData, q1) == 33, "fast.q1 moved");
static_assert(offsetof(LoRaFastData, q2) == 35, "fast.q2 moved");
static_assert(offsetof(LoRaFastData, q3) == 37, "fast.q3 moved");
static_assert(offsetof(LoRaFastData, pressure_alt_m) == 39, "fast.pressure_alt_m moved");
static_assert(offsetof(LoRaFastData, altitude_rate) == 42, "fast.altitude_rate moved");
static_assert(offsetof(LoRaFastData, vel_e_dms) == 44, "fast.vel_e_dms moved");
static_assert(offsetof(LoRaFastData, vel_n_dms) == 46, "fast.vel_n_dms moved");
static_assert(offsetof(LoRaFastData, vel_u_dms) == 48, "fast.vel_u_dms moved");
static_assert(offsetof(LoRaFastData, sensor_health) == 50, "fast.sensor_health moved");
static_assert(offsetof(LoRaFastData, flags2) == 54, "fast.flags2 moved");

static_assert(offsetof(LoRaSlowData, hdr) == 0, "slow.hdr moved");
static_assert(offsetof(LoRaSlowData, max_alt_m) == 7, "slow.max_alt_m moved");
static_assert(offsetof(LoRaSlowData, max_speed) == 10, "slow.max_speed moved");
static_assert(offsetof(LoRaSlowData, temp_x10) == 12, "slow.temp_x10 moved");
static_assert(offsetof(LoRaSlowData, voltage_u8) == 14, "slow.voltage_u8 moved");
static_assert(offsetof(LoRaSlowData, current_ma) == 15, "slow.current_ma moved");
static_assert(offsetof(LoRaSlowData, soc_i8) == 17, "slow.soc_i8 moved");
static_assert(offsetof(LoRaSlowData, cam_ma) == 18, "slow.cam_ma moved");
static_assert(offsetof(LoRaSlowData, servo_ma) == 20, "slow.servo_ma moved");
static_assert(offsetof(LoRaSlowData, status) == 22, "slow.status moved");
static_assert(offsetof(LoRaSlowData, region) == 23, "slow.region moved");
static_assert(offsetof(LoRaSlowData, pyro) == 24, "slow.pyro moved");
static_assert(offsetof(LoRaSlowData, flight_id) == 25, "slow.flight_id moved");

static_assert(sizeof(GNSSData) == 42, "GNSSData wire size");
static_assert(offsetof(GNSSData, time_us) == 0, "GNSSData.time_us moved");
static_assert(offsetof(GNSSData, year) == 4, "GNSSData.year moved");
static_assert(offsetof(GNSSData, month) == 6, "GNSSData.month moved");
static_assert(offsetof(GNSSData, day) == 7, "GNSSData.day moved");
static_assert(offsetof(GNSSData, hour) == 8, "GNSSData.hour moved");
static_assert(offsetof(GNSSData, minute) == 9, "GNSSData.minute moved");
static_assert(offsetof(GNSSData, second) == 10, "GNSSData.second moved");
static_assert(offsetof(GNSSData, milli_second) == 11, "GNSSData.milli_second moved");
static_assert(offsetof(GNSSData, fix_mode) == 13, "GNSSData.fix_mode moved");
static_assert(offsetof(GNSSData, num_sats) == 14, "GNSSData.num_sats moved");
static_assert(offsetof(GNSSData, pdop_x10) == 15, "GNSSData.pdop_x10 moved");
static_assert(offsetof(GNSSData, lat_e7) == 16, "GNSSData.lat_e7 moved");
static_assert(offsetof(GNSSData, lon_e7) == 20, "GNSSData.lon_e7 moved");
static_assert(offsetof(GNSSData, alt_mm) == 24, "GNSSData.alt_mm moved");
static_assert(offsetof(GNSSData, vel_e_mmps) == 28, "GNSSData.vel_e_mmps moved");
static_assert(offsetof(GNSSData, vel_n_mmps) == 32, "GNSSData.vel_n_mmps moved");
static_assert(offsetof(GNSSData, vel_u_mmps) == 36, "GNSSData.vel_u_mmps moved");
static_assert(offsetof(GNSSData, h_acc_m) == 40, "GNSSData.h_acc_m moved");
static_assert(offsetof(GNSSData, v_acc_m) == 41, "GNSSData.v_acc_m moved");

static_assert(sizeof(GNSSSatBlock) == 6, "GNSSSatBlock wire size");
static_assert(offsetof(GNSSSatBlock, gnss_id) == 0, "GNSSSatBlock.gnss_id moved");
static_assert(offsetof(GNSSSatBlock, sv_id) == 1, "GNSSSatBlock.sv_id moved");
static_assert(offsetof(GNSSSatBlock, cno_dbhz) == 2, "GNSSSatBlock.cno_dbhz moved");
static_assert(offsetof(GNSSSatBlock, elev_deg) == 3, "GNSSSatBlock.elev_deg moved");
static_assert(offsetof(GNSSSatBlock, azim_2deg) == 4, "GNSSSatBlock.azim_2deg moved");
static_assert(offsetof(GNSSSatBlock, flags) == 5, "GNSSSatBlock.flags moved");
static_assert(sizeof(GNSSSatData) == 202, "GNSSSatData wire size (10 + 6 * 32)");
static_assert(offsetof(GNSSSatData, time_us) == 0, "GNSSSatData.time_us moved");
static_assert(offsetof(GNSSSatData, itow_ms) == 4, "GNSSSatData.itow_ms moved");
static_assert(offsetof(GNSSSatData, num_svs) == 8, "GNSSSatData.num_svs moved");
static_assert(offsetof(GNSSSatData, num_blocks) == 9, "GNSSSatData.num_blocks moved");
static_assert(offsetof(GNSSSatData, sat) == GNSS_SAT_HEADER_BYTES, "GNSSSatData.sat moved");

static_assert(sizeof(NonSensorData) == 52, "NonSensorData wire size");   // #1190: +shock_gate_trips
static_assert(offsetof(NonSensorData, time_us) == 0, "NonSensorData.time_us moved");
static_assert(offsetof(NonSensorData, q0) == 4, "NonSensorData.q0 moved");
static_assert(offsetof(NonSensorData, q1) == 6, "NonSensorData.q1 moved");
static_assert(offsetof(NonSensorData, q2) == 8, "NonSensorData.q2 moved");
static_assert(offsetof(NonSensorData, q3) == 10, "NonSensorData.q3 moved");
static_assert(offsetof(NonSensorData, roll_cmd) == 12, "NonSensorData.roll_cmd moved");
static_assert(offsetof(NonSensorData, e_pos) == 14, "NonSensorData.e_pos moved");
static_assert(offsetof(NonSensorData, n_pos) == 18, "NonSensorData.n_pos moved");
static_assert(offsetof(NonSensorData, u_pos) == 22, "NonSensorData.u_pos moved");
static_assert(offsetof(NonSensorData, e_vel) == 26, "NonSensorData.e_vel moved");
static_assert(offsetof(NonSensorData, n_vel) == 30, "NonSensorData.n_vel moved");
static_assert(offsetof(NonSensorData, u_vel) == 34, "NonSensorData.u_vel moved");
static_assert(offsetof(NonSensorData, flags) == 38, "NonSensorData.flags moved");
static_assert(offsetof(NonSensorData, rocket_state) == 39, "NonSensorData.rocket_state moved");
static_assert(offsetof(NonSensorData, baro_alt_rate_dmps) == 40, "NonSensorData.baro_alt_rate_dmps moved");
static_assert(offsetof(NonSensorData, pyro_status) == 42, "NonSensorData.pyro_status moved");
static_assert(offsetof(NonSensorData, apogee_flags) == 43, "NonSensorData.apogee_flags moved");
static_assert(offsetof(NonSensorData, sensor_health) == 44, "NonSensorData.sensor_health moved");
static_assert(offsetof(NonSensorData, ekf_ticks) == 48, "NonSensorData.ekf_ticks moved");

static_assert(sizeof(OutStatusQueryData) == 42, "OutStatusQueryData wire size");
static_assert(offsetof(OutStatusQueryData, ism6_low_g_fs_g) == 0, "OutStatusQueryData.ism6_low_g_fs_g moved");
static_assert(offsetof(OutStatusQueryData, ism6_high_g_fs_g) == 1, "OutStatusQueryData.ism6_high_g_fs_g moved");
static_assert(offsetof(OutStatusQueryData, ism6_gyro_fs_dps) == 3, "OutStatusQueryData.ism6_gyro_fs_dps moved");
static_assert(offsetof(OutStatusQueryData, ism6_rot_z_cdeg) == 5, "OutStatusQueryData.ism6_rot_z_cdeg moved");
static_assert(offsetof(OutStatusQueryData, mmc_rot_z_cdeg) == 7, "OutStatusQueryData.mmc_rot_z_cdeg moved");
static_assert(offsetof(OutStatusQueryData, format_version) == 9, "OutStatusQueryData.format_version moved");
static_assert(offsetof(OutStatusQueryData, hg_bias_x_cmss) == 10, "OutStatusQueryData.hg_bias_x_cmss moved");
static_assert(offsetof(OutStatusQueryData, hg_bias_y_cmss) == 12, "OutStatusQueryData.hg_bias_y_cmss moved");
static_assert(offsetof(OutStatusQueryData, hg_bias_z_cmss) == 14, "OutStatusQueryData.hg_bias_z_cmss moved");
static_assert(offsetof(OutStatusQueryData, b2r_code) == 16, "OutStatusQueryData.b2r_code moved");
static_assert(offsetof(OutStatusQueryData, b2r_mode) == 17, "OutStatusQueryData.b2r_mode moved");
static_assert(offsetof(OutStatusQueryData, b2r_q) == 18, "OutStatusQueryData.b2r_q moved");
static_assert(offsetof(OutStatusQueryData, iis2mdc_rot_z_cdeg) == 26, "OutStatusQueryData.iis2mdc_rot_z_cdeg moved");
// v5 flight-stabilization-target echo tail (#435).
static_assert(offsetof(OutStatusQueryData, tgt_lat_deg) == 28, "OutStatusQueryData.tgt_lat_deg moved");
static_assert(offsetof(OutStatusQueryData, tgt_lon_deg) == 32, "OutStatusQueryData.tgt_lon_deg moved");
static_assert(offsetof(OutStatusQueryData, tgt_alt_m)   == 36, "OutStatusQueryData.tgt_alt_m moved");
static_assert(offsetof(OutStatusQueryData, tgt_seq)     == 38, "OutStatusQueryData.tgt_seq moved");
static_assert(offsetof(OutStatusQueryData, tgt_status)  == 39, "OutStatusQueryData.tgt_status moved");
static_assert(offsetof(OutStatusQueryData, tgt_last_rc) == 40, "OutStatusQueryData.tgt_last_rc moved");
// v6 mag-type byte.
static_assert(offsetof(OutStatusQueryData, mag_type) == 41, "OutStatusQueryData.mag_type moved");

static_assert(sizeof(ServoConfigData) == 22, "ServoConfigData wire size");
static_assert(offsetof(ServoConfigData, bias_us) == 0, "ServoConfigData.bias_us moved");
static_assert(offsetof(ServoConfigData, hz) == 8, "ServoConfigData.hz moved");
static_assert(offsetof(ServoConfigData, min_us) == 10, "ServoConfigData.min_us moved");
static_assert(offsetof(ServoConfigData, max_us) == 12, "ServoConfigData.max_us moved");
static_assert(offsetof(ServoConfigData, fin_min_deg) == 14, "ServoConfigData.fin_min_deg moved");
static_assert(offsetof(ServoConfigData, fin_max_deg) == 18, "ServoConfigData.fin_max_deg moved");

static_assert(sizeof(RollProfileData) == 76, "RollProfileData wire size");
static_assert(offsetof(RollProfileData, num_waypoints) == 0, "RollProfileData.num_waypoints moved");
static_assert(offsetof(RollProfileData, _pad) == 1, "RollProfileData._pad moved");
static_assert(offsetof(RollProfileData, waypoints) == 4, "RollProfileData.waypoints moved");

// LoRaChannelSetSelection is all-uint8_t (alignment 1, padding impossible),
// so a size pin fully constrains the layout without adding packed (which
// could have changed the in-memory layout for existing consumers).
static_assert(sizeof(LoRaChannelSetSelection) == 1 + LORA_SKIP_MASK_MAX_BYTES,
              "LoRaChannelSetSelection wire size");

static constexpr size_t SIZE_OF_LORA_FAST       = sizeof(LoRaFastData);
static constexpr size_t SIZE_OF_LORA_SLOW       = sizeof(LoRaSlowData);
// A v7 rocket's SLOW frame: v8's without its last three bytes (pyro and the
// flight ID). Still read.
static constexpr size_t SIZE_OF_LORA_SLOW_V7    = SIZE_OF_LORA_SLOW - 3;
static_assert(offsetof(LoRaSlowData, pyro) == SIZE_OF_LORA_SLOW_V7,
              "v8 only appends to the v7 SLOW frame");
// A v6 rocket's SLOW frame: v7's without its last byte (region). Still read.
static constexpr size_t SIZE_OF_LORA_SLOW_V6    = SIZE_OF_LORA_SLOW_V7 - 1;
static_assert(offsetof(LoRaSlowData, region) == SIZE_OF_LORA_SLOW_V6,
              "v7 only appends to the v6 SLOW frame");
// A v5 rocket's SLOW frame: v6's without its last byte (status). Still read.
static constexpr size_t SIZE_OF_LORA_SLOW_V5    = SIZE_OF_LORA_SLOW_V6 - 1;
static_assert(offsetof(LoRaSlowData, status) == SIZE_OF_LORA_SLOW_V5,
              "v6 only appends to the v5 SLOW frame");

// The SLOW frame length each version sends (0: not a version this build reads).
static inline constexpr size_t loraSlowLenForVersion(uint8_t version)
{
    return version == LORA_PROTO_VERSION    ? SIZE_OF_LORA_SLOW
         : version == LORA_PROTO_VERSION_V7 ? SIZE_OF_LORA_SLOW_V7
         : version == LORA_PROTO_VERSION_V6 ? SIZE_OF_LORA_SLOW_V6
         : version == LORA_PROTO_VERSION_V5 ? SIZE_OF_LORA_SLOW_V5
         : 0;
}

// Whether a length is one of the telemetry frames': the FAST one, or any SLOW
// one this build reads. Each by name: since v8 they are no longer one run of
// lengths (22, 23, 24, then 27), and 25 and 26 are no frame's.
static inline constexpr bool loraIsTelemetryLen(size_t len)
{
    return len == SIZE_OF_LORA_FAST || len == SIZE_OF_LORA_SLOW || len == SIZE_OF_LORA_SLOW_V7
        || len == SIZE_OF_LORA_SLOW_V6 || len == SIZE_OF_LORA_SLOW_V5;
}

// Whether a received frame is telemetry this build reads: its header's
// version and type, and its length, agree. v8, v7, v6 and v5 frames (the same
// FAST frame; each older SLOW frame shorter). Anything else is a beacon (if it
// starts with LORA_BEACON_SYNC), corrupt, or another build's.
static inline constexpr bool loraTelemetryLenOk(uint8_t version, uint8_t frame_type, size_t len)
{
    return loraSlowLenForVersion(version) != 0
        && ((frame_type == LORA_FRAME_FAST && len == SIZE_OF_LORA_FAST)
            || (frame_type == LORA_FRAME_SLOW && len == loraSlowLenForVersion(version)));
}

// How many NUL pad bytes a name beacon needs so its length cannot be mistaken
// for a telemetry frame (#1147 item 4).
//
// The beacon is [0xBE][network_id][rocket_id][unit_name...] with no length
// field, and the base station tells beacons from telemetry PURELY by length:
// `rx_len >= 3 && rx_len != SIZE_OF_LORA_FAST && rx_len != SIZE_OF_LORA_SLOW
// && rx_buf[0] == LORA_BEACON_SYNC` (since v6 by the header's version and type
// too, loraTelemetryLenOk).  SIZE_OF_LORA_SLOW was 22 (v5), so a
// 19-character rocket name produced exactly 22 bytes and fell through to the
// telemetry branch, where ver_type is read from unit_name[2] and almost never
// matches LORA_PROTO_VERSION -- so the beacon was counted as a version
// mismatch and logged as "rocket and base station flashed from different
// builds".  A rocket whose owner named it with 19 characters simply never
// appeared in the base station's rocket list.
//
// Padding with NUL rather than changing the framing keeps every base station
// already in the field working: the BS copies rx_len - 3 bytes into a buffer
// and NUL-terminates, so an embedded NUL just ends the C string one byte
// early -- the name it displays is unchanged.
//
// Loops rather than returning a flat 1 so that a future frame size landing on
// beacon_len + 1 cannot silently reintroduce the collision. v6: v5's SLOW
// size too, since a v6 base station still reads v5 frames (and a v5 base
// station reads that length as telemetry). v8: a rocket from before it sends
// exactly 27 bytes, the v8 SLOW length, when its name has 18 characters and its
// ID follows. A base station tells the two apart by the header's version nibble
// (loraTelemetryLenOk): in a beacon that byte is the name's third letter, and
// only 0x81 there, the second half of a letter like "Á", would read as a v8
// SLOW frame.
static inline size_t loraBeaconPadBytes(size_t beacon_len)
{
    size_t pad = 0;
    while (loraIsTelemetryLen(beacon_len + pad))
    {
        pad++;
    }
    return pad;
}

// ── The name beacon's unit ID (2026-12-24) ──
// A rocket's name beacon also says which BOARD it is, so a base station can
// tell the apps (Tier 1 "rui") and they need not guess a board from its
// rocket number and name: two of one person's boards on one number are both
// "TinkerRocket" after a skipped setup.
//
//   [0xBE][network_id][rocket_id][unit_name...][0x00][0x55][unit ID, 4 bytes]
//
// The unit ID is the out computer's own (the last four bytes of its eFuse MAC,
// "uid" in its identity readback, the key of the apps' My Devices), in that
// byte order.
//
// No air-format break: every base station copies rx_len - 3 bytes and ends the
// string with a NUL (loraBeaconPadBytes above relies on the same), so a base
// station from before this reads the name it always read and nothing else. An
// beacon without an ID has at most three bytes behind its first NUL (its pad),
// so it can never look like one that carries an ID.
//
// The ID rides the beacon only: the telemetry frames have no room for it
// without a new protocol version. It is therefore as fresh as the beacon, and
// a rocket sends none in flight or while its hop schedule runs.
static constexpr uint8_t LORA_BEACON_UID_TAG   = 0x55;
static constexpr size_t  LORA_BEACON_UID_BYTES = 4;
static constexpr size_t  LORA_BEACON_NAME_MAX  = 23;   // = unit_name[24] less its NUL
// The longest beacon: a 23-character name with its ID. No pad at this length.
static constexpr size_t  LORA_BEACON_MAX_LEN   = 3 + LORA_BEACON_NAME_MAX + 2 + LORA_BEACON_UID_BYTES;

// Build a name beacon into out (cap bytes; LORA_BEACON_MAX_LEN always takes
// it). uid: LORA_BEACON_UID_BYTES bytes, or nullptr for a beacon without one.
// Returns its length, padded off every telemetry length; 0 when cap cannot
// hold even the name. An ID that does not fit is left out, never the name.
static inline size_t loraBeaconBuild(uint8_t* out, size_t cap, uint8_t network_id,
                                     uint8_t rocket_id, const char* name, const uint8_t* uid)
{
    if (out == nullptr || cap < 3) return 0;
    size_t name_len = 0;
    while (name != nullptr && name[name_len] != '\0' && name_len < LORA_BEACON_NAME_MAX) name_len++;
    if (3 + name_len > cap) return 0;

    size_t len = 0;
    out[len++] = LORA_BEACON_SYNC;
    out[len++] = network_id;
    out[len++] = rocket_id;
    for (size_t i = 0; i < name_len; i++) out[len++] = (uint8_t)name[i];

    const size_t tail = 2 + LORA_BEACON_UID_BYTES;
    if (uid != nullptr && len + tail + loraBeaconPadBytes(len + tail) <= cap)
    {
        out[len++] = 0;
        out[len++] = LORA_BEACON_UID_TAG;
        for (size_t i = 0; i < LORA_BEACON_UID_BYTES; i++) out[len++] = uid[i];
    }
    // The pad goes last: the ID is found from the first NUL, not from the end.
    for (size_t pad = loraBeaconPadBytes(len); pad > 0 && len < cap; pad--) out[len++] = 0;
    return len;
}

struct LoraBeaconFields
{
    char    name[LORA_BEACON_NAME_MAX + 1];
    bool    has_uid;
    uint8_t uid[LORA_BEACON_UID_BYTES];
};

// Read a received name beacon (buf[0] is LORA_BEACON_SYNC; the caller has
// ruled out telemetry). The name ends at its first NUL or at 23 characters,
// as every base station has read it.
static inline bool loraBeaconParse(const uint8_t* buf, size_t len, LoraBeaconFields& out)
{
    out = LoraBeaconFields{};
    if (buf == nullptr || len < 3 || buf[0] != LORA_BEACON_SYNC) return false;
    const size_t body = len - 3;
    size_t name_len = 0;
    while (name_len < body && buf[3 + name_len] != 0) name_len++;
    const size_t keep = name_len < LORA_BEACON_NAME_MAX ? name_len : LORA_BEACON_NAME_MAX;
    for (size_t i = 0; i < keep; i++) out.name[i] = (char)buf[3 + i];
    out.name[keep] = '\0';

    // Behind the name's NUL: the tag and the ID. Anything shorter is a pad.
    if (name_len < body)
    {
        const size_t at = 3 + name_len + 1;
        if (len - at >= 1 + LORA_BEACON_UID_BYTES && buf[at] == LORA_BEACON_UID_TAG)
        {
            for (size_t i = 0; i < LORA_BEACON_UID_BYTES; i++) out.uid[i] = buf[at + 1 + i];
            out.has_uid = true;
        }
    }
    return true;
}

// Airtime, dwell and the BS's RX reserve must all be budgeted against the
// LARGER frame, or a schedule sized on the slow one under-counts the fast one
// and walks into the occupancy limit. There is exactly one right answer here,
// so name it rather than letting each call site pick.
static constexpr size_t SIZE_OF_LORA_BUDGET     = SIZE_OF_LORA_FAST;
static constexpr size_t SIZE_OF_LORA_DATA_SI = sizeof(LoRaDataSI);

// Calculate max message size to get MAX_PAYLOAD and MAX_FRAME
static constexpr size_t P1 = SIZE_OF_ISM6HG256_DATA;
static constexpr size_t P2 = SIZE_OF_BMP585_DATA;
static constexpr size_t P3 = SIZE_OF_MMC5983MA_DATA;
static constexpr size_t P4 = SIZE_OF_GNSS_DATA;
static constexpr size_t P5 = SIZE_OF_POWER_DATA;
static constexpr size_t P6 = SIZE_OF_NON_SENSOR_DATA;
static constexpr size_t P7 = SIZE_OF_LORA_FAST;
static constexpr size_t P8 = sizeof(RollProfileData);
static constexpr size_t P9 = sizeof(FlightSnapshotData);  // largest payload (224 B as of snapshot v4)

static constexpr size_t M12   = (P1 > P2 ? P1 : P2);
static constexpr size_t M34   = (P3 > P4 ? P3 : P4);
static constexpr size_t M56   = (P5 > P6 ? P5 : P6);
static constexpr size_t M567  = (M56 > P7 ? M56 : P7);
static constexpr size_t M1234 = (M12 > M34 ? M12 : M34);
static constexpr size_t M_SENSOR = (M1234 > M567 ? M1234 : M567);

static constexpr size_t M_SENSOR_OR_PROFILE = (M_SENSOR > P8 ? M_SENSOR : P8);
static constexpr size_t MAX_PAYLOAD = (M_SENSOR_OR_PROFILE > P9 ? M_SENSOR_OR_PROFILE : P9);

// The per-satellite GNSS record rides the same I2S frame path (GNSS_SAT_MSG).
// It is not in the max() chain above because it is variable-length and never
// the largest; this pins that assumption so a bigger GNSS_SAT_MAX_BLOCKS or a
// smaller snapshot cannot silently make enqueueI2STx() drop every epoch.
// #1485: a full ISM6 batch fits one frame.
static constexpr size_t ism6BatchWireSize(uint8_t count)
{
    return 1u + (size_t)count * sizeof(ISM6HG256Data);
}
static_assert(ism6BatchWireSize(ISM6_BATCH_MAX) <= MAX_PAYLOAD,
              "ISM6_BATCH_MSG: ISM6_BATCH_MAX records must fit in MAX_PAYLOAD");
static_assert(sizeof(GNSSSatData) <= MAX_PAYLOAD,
              "GNSSSatData must fit one I2S frame payload");
static_assert(sizeof(RawGnssEkfData) <= MAX_PAYLOAD,
              "RawGnssEkfData must fit one I2S frame payload");
static_assert(sizeof(RawGnssAttData) <= MAX_PAYLOAD,
              "RawGnssAttData must fit one I2S frame payload");
static_assert(sizeof(Ism6TempData) <= MAX_PAYLOAD,
              "Ism6TempData must fit one I2S frame payload");
static_assert(sizeof(GnssClockData) <= MAX_PAYLOAD,
              "GnssClockData must fit one I2S frame payload");
static_assert(sizeof(PadContextHeader) + sizeof(PadContextNav) <= MAX_PAYLOAD &&
              sizeof(PadContextHeader) + sizeof(PadContextCal) <= MAX_PAYLOAD &&
              sizeof(PadContextHeader) + padContextCovWireSize(PCX_COV_PER_PART) <= MAX_PAYLOAD &&
              sizeof(PadContextHeader) + padContextSurveyWireSize(PCX_SURVEY_PER_PART) <= MAX_PAYLOAD &&
              sizeof(PadContextHeader) + PCX_EPH_MAX_FRAME <= MAX_PAYLOAD &&
              sizeof(PadContextHeader) + sizeof(PadContextHg) <= MAX_PAYLOAD,
              "every PAD_CONTEXT_MSG record must fit one I2S frame payload");
static_assert(sizeof(HeadingFitData) <= MAX_PAYLOAD,
              "HeadingFitData must fit one I2S frame payload");
static_assert(sizeof(PadCalStatusData) <= MAX_PAYLOAD,
              "PadCalStatusData must fit one I2S frame payload");
static_assert(sizeof(RawNavStatusData) <= MAX_PAYLOAD,
              "RawNavStatusData must fit one I2S frame payload");
static_assert(sizeof(AccelCalStatusFrame) <= MAX_PAYLOAD,
              "AccelCalStatusFrame must fit one I2S frame payload");
static_assert(sizeof(GnssCheckData) <= MAX_PAYLOAD,
              "GnssCheckData must fit one I2S frame payload");

// The flight settings snapshot (#165) rides the same I2S frame path, so it
// must also fit one payload.  Checked here since MAX_PAYLOAD is defined below
// the struct.
static_assert(sizeof(FlightSettingsData) <= MAX_PAYLOAD,
              "FlightSettingsData must fit one I2S frame");

// Same for the #915 config report — it rides the same path, and it is the
// struct most likely to grow next (every new editable setting the app cannot
// otherwise verify belongs in it).
static_assert(sizeof(ConfigReportData) <= MAX_PAYLOAD,
              "ConfigReportData must fit one I2S frame");

// GNSS_RTCM_MSG (0x95) payload header.  `part` packs this part's index (high
// nibble, from 0) and the frame's part count (low nibble): 0x01 is a whole
// frame in one record, 0x02 then 0x12 a frame in two.
typedef struct __attribute__((packed))
{
    uint32_t time_us;   // FC micros when the frame's last byte was parsed
    uint8_t  part;
} GnssRtcmHeader;
static_assert(sizeof(GnssRtcmHeader) == 5, "GnssRtcmHeader is 5 bytes on the wire");

// An RTCM3 frame: 0xD3, 6 reserved bits + 10-bit length, up to 1023 payload
// bytes, CRC-24Q.
static constexpr size_t GNSS_RTCM_MAX_FRAME = 3 + 1023 + 3;
static constexpr size_t GNSS_RTCM_MAX_CHUNK = MAX_PAYLOAD - sizeof(GnssRtcmHeader);

// Parts a frame of `frame_len` bytes is sent as (1 for every frame up to a
// chunk, 0 for an empty one).
static constexpr uint8_t gnssRtcmParts(size_t frame_len)
{
    return (uint8_t)((frame_len + GNSS_RTCM_MAX_CHUNK - 1) / GNSS_RTCM_MAX_CHUNK);
}
static_assert(gnssRtcmParts(GNSS_RTCM_MAX_FRAME) <= 15,
              "GNSS_RTCM_MSG: the part count must fit its nibble");

// The longest SBF block GNSS_RTCM_MSG carries: fifteen full parts (3,285 B).
// The mosaic-G5's longest block, MeasExtra, is 16 B a signal: 1,812 B at the
// ~100 signals of an open sky (2026-10-15 spin-rig capture), so ~200 fit.
static constexpr size_t GNSS_SBF_MAX_FRAME = 15 * GNSS_RTCM_MAX_CHUNK;
static_assert(gnssRtcmParts(GNSS_SBF_MAX_FRAME) == 15,
              "GNSS_SBF_MAX_FRAME: fifteen parts, no more");

// Frame: [0xAA][0x55][0xAA][0x55] + type + length + payload + CRC16
static constexpr size_t MAX_FRAME = 4 + 1 + 1 + MAX_PAYLOAD + 2;
#endif
