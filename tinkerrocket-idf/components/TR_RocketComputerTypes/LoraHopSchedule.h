#pragma once

// ============================================================================
// Several-rocket hopping: the channel order and the rocket's hop position
// ============================================================================
// Decided 2026-12-10 (doc "Frequency hopping with several Beetles"):
//   * each rocket keeps its own schedule, in the transmit slot the base station
//     gives it, and the base station retunes before each slot;
//   * dwell 1 for every hopping rocket: one frame per channel visit
//     (loraHopDwellForConfig);
//   * a pseudo-random channel order per network, keyed by network ID, in place
//     of the linear order (rockets and base stations are flashed together:
//     the two ends must build the same order);
//   * start-of-hopping frames go on the session channel (lora_freq_mhz) at the
//     fixed-channel power.
//
// The rocket's position in the order advances once per 500 ms transmit
// period, counted from the time between its frame attempts, whether or not a
// frame went out (a held, failed or off-schedule frame still uses up its
// step), so the base station can tell where a rocket is from time alone after
// it misses frames. Pure, so the host tests run it as the firmware does.

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "RocketComputerTypes.h"

// The channel table never exceeds the skip mask (139 channels at BW125 across
// 902-928 MHz; the mask holds 144).
static constexpr uint8_t LORA_HOP_MAX_CHANNELS = (uint8_t)(LORA_SKIP_MASK_MAX_BYTES * 8);
static constexpr uint8_t LORA_HOP_NO_POS       = 0xFF;

// Start-of-hopping frames per hop session. Three, as #150 benched: one frame
// carried the whole hand-off and three separate deaf windows at the base
// station ate it, so every (re)start sends three, any one of which tells the
// base station where the rocket will be. They go on the session channel at the
// fixed-channel power, so they are not part of the hop schedule's airtime.
static constexpr uint8_t LORA_HOP_BOOTSTRAP_FRAMES = 3;

// ---- the order ---------------------------------------------------------------

// MurmurHash3's 32-bit finalizer: a well-mixed word from a counter. Both ends
// must compute the same words, so this is pinned by a golden test.
static inline uint32_t loraHopMix32(uint32_t z)
{
    z ^= z >> 16;
    z *= 0x85EBCA6Bu;
    z ^= z >> 13;
    z *= 0xC2B2AE35u;
    z ^= z >> 16;
    return z;
}

// One network's hop order: every channel of the table once, in a pseudo-random
// order keyed by the network ID, with the skip mask applied afterwards. Masking
// a channel removes it and leaves the others in the same relative order, so two
// ends whose masks differ by a channel still agree almost everywhere.
struct LoraHopOrder
{
    uint8_t network_id = 0;
    uint8_t n_channels = 0;                     // table size it was built for
    uint8_t n_active   = 0;                     // entries in order[]
    uint8_t order[LORA_HOP_MAX_CHANNELS]  = {}; // channel indices, in hop order
    uint8_t pos_of[LORA_HOP_MAX_CHANNELS] = {}; // position in order[], or LORA_HOP_NO_POS
};

// Build the order for this network over a table of n_channels, skipping the
// channels set in mask (LORA_SKIP_MASK_MAX_BYTES bytes, or nullptr for none).
static inline void loraHopOrderBuild(LoraHopOrder* o, uint8_t network_id,
                                     uint8_t n_channels, const uint8_t* mask)
{
    if (n_channels > LORA_HOP_MAX_CHANNELS) n_channels = LORA_HOP_MAX_CHANNELS;
    o->network_id = network_id;
    o->n_channels = n_channels;
    o->n_active   = 0;
    memset(o->pos_of, LORA_HOP_NO_POS, sizeof(o->pos_of));

    // Fisher-Yates over 0..n-1. Each draw is a fresh hash of a counter seeded
    // by (network ID, table size); j = (r * (i + 1)) >> 32 is uniform enough
    // for a channel order and has no modulo.
    uint8_t perm[LORA_HOP_MAX_CHANNELS];
    for (uint8_t i = 0; i < n_channels; i++) perm[i] = i;
    uint32_t ctr = 0x484F5000u ^ ((uint32_t)network_id << 8) ^ (uint32_t)n_channels;
    for (int i = (int)n_channels - 1; i > 0; i--)
    {
        ctr += 0x9E3779B9u;
        const uint32_t r = loraHopMix32(ctr);
        const uint32_t j = (uint32_t)(((uint64_t)r * (uint64_t)(i + 1)) >> 32);
        const uint8_t t = perm[i];
        perm[i] = perm[j];
        perm[j] = t;
    }

    for (uint8_t k = 0; k < n_channels; k++)
    {
        const uint8_t ch = perm[k];
        if (mask != nullptr && loraSkipMaskTest(mask, ch)) continue;
        o->pos_of[ch] = o->n_active;
        o->order[o->n_active++] = ch;
    }
    // Every channel masked: the channel floor prevents it, but never hop on
    // nothing. Fall back to the unmasked order.
    if (o->n_active == 0)
    {
        for (uint8_t k = 0; k < n_channels; k++)
        {
            o->pos_of[perm[k]] = k;
            o->order[k] = perm[k];
        }
        o->n_active = n_channels;
    }
}

// Channel of the frame at hop step `step`.
static inline uint8_t loraHopOrderChannel(const LoraHopOrder* o, uint32_t step)
{
    if (o->n_active == 0) return 0;
    return o->order[step % o->n_active];
}

// Position of a channel in the order, or LORA_HOP_NO_POS (masked, or not in
// the table).
static inline uint8_t loraHopOrderPos(const LoraHopOrder* o, uint8_t ch)
{
    if (ch >= o->n_channels) return LORA_HOP_NO_POS;
    return o->pos_of[ch];
}

// The channel k steps after channel ch (k = 0 gives ch). False when ch is not
// in this order, so no step from it can be predicted.
static inline bool loraHopOrderAfter(const LoraHopOrder* o, uint8_t ch, uint32_t k,
                                     uint8_t* out)
{
    const uint8_t pos = loraHopOrderPos(o, ch);
    if (pos == LORA_HOP_NO_POS || o->n_active == 0) return false;
    *out = o->order[((uint32_t)pos + (k % o->n_active)) % o->n_active];
    return true;
}

// ---- periods -------------------------------------------------------------------

// Transmit periods between two frames dt_ms apart, as both ends count them:
// rounded to the nearest period, so 0 for a frame less than half a period
// after the last one. The rocket sums this over its attempts and the base
// station takes it over the time since the last frame it heard; the two agree
// as long as the rocket's frames keep their phase, or move it by less than
// half a period between frames the base station hears. A slot move is less
// than that, and when the rocket takes a move too late for the new grid point
// and sends on the one after, both ends count the period it skipped. The base
// station moves a rocket at most 200 ms at a time (bs_tx_slots::kMaxMoveMs,
// #2013) so the time across a move stays 50 ms or more from a rounding edge,
// where loop jitter could make the two ends count different steps.
static inline uint32_t loraHopPeriodsBetween(uint32_t dt_ms, uint32_t period_ms)
{
    if (period_ms == 0) return 1;
    return (dt_ms + period_ms / 2) / period_ms;
}

// ---- the rocket's position ----------------------------------------------------

struct LoraHopStepper
{
    uint32_t step           = 0;      // hop step of the last attempt's frame
    uint32_t last_ms        = 0;      // when that attempt was
    bool     have_last      = false;  // false until the first attempt
    uint8_t  bootstrap_left = 0;      // start-of-hopping frames still to send
};

// The starting step, from a random word, so two rockets that start hopping in
// the same period still use different channels. Kept to 16 bits: the 32-bit
// step then cannot wrap (2^32 periods is 68 years), where the order would jump.
static inline void loraHopStepperSeed(LoraHopStepper* s, uint32_t rnd)
{
    s->step      = rnd & 0xFFFFu;
    s->have_last = false;
}

// A hop session starts (or restarts after a rendezvous visit or a scan pause):
// the next LORA_HOP_BOOTSTRAP_FRAMES frames go on the session channel.
static inline void loraHopStepperStart(LoraHopStepper* s)
{
    s->bootstrap_left = LORA_HOP_BOOTSTRAP_FRAMES;
}

static inline bool loraHopStepperInBootstrap(const LoraHopStepper* s)
{
    return s->bootstrap_left > 0;
}

// A frame attempt at now_ms (sent, failed or held back after this point): its
// step is the last attempt's plus the periods between them. Counted on every
// attempt, hopping or not, so the position never depends on which frames went
// out.
static inline void loraHopStepperAttempt(LoraHopStepper* s, uint32_t now_ms, uint32_t period_ms)
{
    if (s->have_last) s->step += loraHopPeriodsBetween(now_ms - s->last_ms, period_ms);
    s->have_last = true;
    s->last_ms   = now_ms;
}

// After the attempt: one start-of-hopping frame fewer.
static inline void loraHopStepperFrameDone(LoraHopStepper* s)
{
    if (s->bootstrap_left > 0) s->bootstrap_left--;
}

// Channel of the attempt's frame, when it is a scheduled one (the session
// channel during start-of-hopping frames).
static inline uint8_t loraHopStepperChannel(const LoraHopStepper* s, const LoraHopOrder* o)
{
    return loraHopOrderChannel(o, s->step);
}

// The schedule's channel one period on: where the radio waits after the
// attempt, and what the frame names.
static inline uint8_t loraHopStepperNextChannel(const LoraHopStepper* s, const LoraHopOrder* o)
{
    return loraHopOrderChannel(o, s->step + 1);
}

// The channel byte the attempt's frame carries: the schedule's channel one
// period on, for every frame, start-of-hopping ones included. Since the
// position counts periods, one frame tells a base station where the rocket is
// in its order and where it will be k periods later; a start-of-hopping frame
// only adds that the next frame or two may still be on the session channel.
// (Under #150 these frames named the entry channel and the base station parked
// there; with three rockets it has to keep following the other two, so it
// predicts instead.)
static inline uint8_t loraHopStepperAnnounce(const LoraHopStepper* s, const LoraHopOrder* o)
{
    if (o->n_active == 0) return LORA_NEXT_CH_NO_HOP;
    return loraHopStepperNextChannel(s, o);
}
