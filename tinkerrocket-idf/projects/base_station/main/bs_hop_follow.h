#pragma once

// Several-rocket hopping, the base station's half (decided 2026-12-10, doc
// "Frequency hopping with several Beetles"): every rocket keeps its own hop
// schedule in its own transmit slot, and the base station follows all of them.
//
//   * One Follow per tracked rocket. A frame's header byte says where the
//     rocket goes next: LORA_NEXT_CH_NO_HOP = it stays on the session channel
//     ("home"), LORA_NEXT_CH_HOP_OFFSCHEDULE = it is off its schedule for a
//     moment (a rendezvous visit or a scan pause), anything else = the channel
//     of its frame one transmit period on. The rocket counts its hop steps by
//     time (LoraHopSchedule.h), so that byte and the frame's on-air start give
//     its channel for every later period: k periods after the anchor frame it
//     is k - 1 steps after the named channel in the network's order.
//   * The receive scheduler (chooseRx): around each rocket's next predicted
//     frame, from kLeadMs (plus a retune) before its start to kTailMs after its
//     end, the radio sits on that rocket's channel. Between those windows it
//     rotates, one search dwell (kSearchDwellMs, two periods) each, over the
//     session channel (new rockets, rockets that do not hop, start-of-hopping
//     frames) and the channels of hopping rockets whose last expected frame did
//     not come, searched by period. After a base station restart it parks on
//     one hop channel, which every hopping rocket visits once per cycle of the
//     order (parkMs: two cycles, and the session channel one period in four).
//   * Two rockets whose frames overlap in time (one restarted onto the other's
//     phase) take the periods in turn until the slot controller has moved one
//     (chooseRx: the one heard longer ago gets the period).
//   * A hopping rocket that misses three frames in a row is looked for in its
//     own windows on the session channel (it stopped hopping, or a rendezvous
//     visit) and a position or two either way in the order (an order that
//     differs from the base station's), every other window (windowTry), for
//     kTryWindowMs.
//   * A rocket silent for kStaleMs is searched between windows, and for a
//     while in search turns that take one period in four from everyone
//     (lost); one silent for kTryWindowMs (kStaleMs on the session channel)
//     keeps no window, and its slot time goes back to the others. Both
//     hold a whole frame of the searched rocket at any phase: a dwell between
//     windows is two periods, and a turn is one period of the searched
//     rocket's own timing. One period counted on the base station's clock
//     holds none of a rocket whose frames straddle its 500 ms boundary (hop
//     bench 2026-12-11: a rocket at 457 ms was searched for minutes and never
//     heard). Each search of a rocket tries the next position offset
//     (searchOffset), so a rocket whose order differs is found too.
//   * A frame off the phase the windows expected (one frame early, as on the
//     hop bench, or a rocket that moved) keeps the old phase as a second one,
//     and a slot adjust sent to the rocket adds its target phase (expectPhase):
//     the windows cover both until a frame shows which.
//   * Uplinks to a hopping rocket go on the channel it waits on between its
//     frames (listenChannel), at most one per channel visit (Follow::tx_frame_ms),
//     and the base station's own airtime on each hop channel is capped by
//     TxLedger. At the slowest settings a frame leaves no room for that, and a
//     rocket on the ground skips one turn in three to listen (LoraHopSchedule.h,
//     "listening turns"): its commands go out then, on the channel of the frame
//     it left out, as many as the channel's airtime allows (listenTurnNow,
//     repeatInVisit, listenBudgetMs).
//
// Pure — no ESP-IDF / radio dependencies — so the host gtest drives it directly
// (bs_tx_slots.h pattern). Times are millis(); every comparison is a wrapped
// difference.

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "LoraHopSchedule.h"

namespace bs_hop_follow {

inline constexpr uint32_t kPeriodMs = 500;
inline constexpr uint32_t kLeadMs   = 15;    // on the channel this long before a predicted start
inline constexpr uint32_t kTailMs   = 15;    // ...and this long after its predicted end
inline constexpr uint32_t kStaleMs  = 3000;  // silent this long: searched in turns too (lost)
// One retune of the base station's radio. Assumed, not measured: a retune is a
// few SPI commands, and the UART radio board adds a transfer over its link.
// The image calibration is no longer part of it: the radio driver calibrates
// on the first hop into a band and not again (LoRaImageCalPolicy.h), where
// RadioLib's rule added it to every jump of 20 MHz or more.
inline constexpr uint32_t kRetuneMs = 5;
inline constexpr uint8_t  kHome     = 0xFF;  // "the session channel" where a channel index goes
// A timed frame within this of a phase is on it (the windows give kLeadMs plus
// a retune before a predicted start and kTailMs after its end).
inline constexpr uint32_t kPhaseTolMs = 15;

// x wrapped into (-P/2, P/2].
inline int32_t wrapHalfMs(int32_t x)
{
    const int32_t p = (int32_t)kPeriodMs;
    int32_t m = x % p;
    if (m < 0) m += p;
    if (m > p / 2) m -= p;
    return m;
}

enum class Mode : uint8_t
{
    Unknown = 0,   // nothing heard since the follow was reset
    Home,          // on the session channel
    Hopping,       // on its schedule
};

// Off its schedule, a rocket's next two frames are looked for on the session
// channel (more off-schedule frames, then its start-of-hopping frames), and
// the ones after on its schedule, in case it came back while unheard.
inline constexpr uint32_t kOffScheduleHomePeriods = 2;

struct Follow
{
    Mode     mode           = Mode::Unknown;
    uint8_t  next_ch        = 0;      // Hopping: the channel the anchor frame named (namedPeriod)
    bool     timed          = false;  // anchor_ms holds an on-air start
    uint32_t anchor_ms      = 0;      // on-air start of the anchor frame
    uint32_t heard_ms       = 0;      // when a frame from it was last heard
    uint8_t  lead_extra_ms  = 0;      // its start came from a late clock: open windows earlier
    // Its last frame was off its schedule (a rendezvous visit or a scan pause:
    // it waits on the channel it sent that frame on, the session channel).
    bool     off_schedule   = false;
    bool     tx_frame_valid = false;
    uint32_t tx_frame_ms    = 0;      // predicted start of the frame whose gap the last uplink used
    // A second phase it may be on, alt_off_ms from the anchor's (|off| < P/2,
    // so a period k after the anchor is the same hop step on either): the
    // phase it was on before one frame came off it, or the target of a slot
    // adjust sent to it. Windows cover both until a frame lands on one; a
    // frame on the anchor's phase drops it only from alt_until_ms on (the
    // adjust's retries may still reach the rocket until then).
    bool     alt_valid      = false;
    int16_t  alt_off_ms     = 0;
    uint32_t alt_until_ms   = 0;
    // Periods after the anchor in which a miss is no sign of trouble: the
    // anchor was a start-of-hopping frame (more of them may follow on the
    // session channel) or an off-schedule frame (see windowTry).
    uint8_t  try_after      = 0;
    // The rocket takes listening turns now, and the anchor's seq, which says
    // which of its turns are (LoraHopSchedule.h).
    bool     listens        = false;
    uint16_t seq            = 0;
    // The anchor's own channel and the one it named are not as far apart in the
    // base station's order as in the rocket's, or the first is not in it: the
    // masks differ just here.
    bool     drifted        = false;
};

// A listening turn follows the anchor frame: nothing comes one period after it.
inline bool listenTurnNext(const Follow& f)
{
    return f.listens && loraHopListenTurnAfter(f.seq);
}

// The period, counted from the anchor, whose channel the anchor named: the next
// frame's, so the second one when a listening turn comes in between.
inline uint32_t namedPeriod(const Follow& f)
{
    return listenTurnNext(f) ? 2u : 1u;
}

// Periods from the anchor to the n-th frame after it: n, and one more for each
// listening turn on the way.
inline uint32_t framePeriod(const Follow& f, uint32_t n)
{
    uint32_t k = n;
    for (uint32_t i = 0; f.listens && i < n; i++)
        if (loraHopListenTurnAfter((uint16_t)(f.seq + i))) k++;
    return k;
}

// Frames that should have come by the k-th period after the anchor (k itself
// included): k, without the listening turns.
inline uint32_t framesBy(const Follow& f, uint32_t k)
{
    if (!f.listens) return k;
    uint32_t n = 0;
    for (uint32_t at = 0;; n++)
    {
        at += loraHopListenTurnAfter((uint16_t)(f.seq + n)) ? 2u : 1u;   // the n+1-th frame's period
        if (at > k) return n;
    }
}

// The earliest and latest phase it may be on, from the anchor's (both 0 with
// no second phase).
inline int32_t phaseLo(const Follow& f)
{
    return (f.alt_valid && f.alt_off_ms < 0) ? (int32_t)f.alt_off_ms : 0;
}
inline int32_t phaseHi(const Follow& f)
{
    return (f.alt_valid && f.alt_off_ms > 0) ? (int32_t)f.alt_off_ms : 0;
}

// The anchor is a start-of-hopping frame: heard on the session channel, naming
// a hop channel. Up to LORA_HOP_BOOTSTRAP_FRAMES - 1 more may follow there.
inline bool startAnchor(const Follow& f)
{
    return f.mode == Mode::Hopping && f.try_after > 0 && !f.off_schedule;
}

// The rocket's channel k periods after the anchor frame (k = namedPeriod is the
// one the anchor named; k = 0 the anchor's own; in a listening turn the one it
// listens on). kHome for a rocket on the session channel. False when the base
// station cannot say: the named channel is not in its order (the masks drifted)
// and k is another.
inline bool channelAt(const Follow& f, const LoraHopOrder& o, uint32_t k, uint8_t& ch)
{
    if (f.mode != Mode::Hopping)
    {
        ch = kHome;
        return f.mode == Mode::Home;
    }
    const uint32_t named = namedPeriod(f);
    if (k == named)
    {
        ch = f.next_ch;
        return true;
    }
    const uint8_t pos = loraHopOrderPos(&o, f.next_ch);
    if (pos == LORA_HOP_NO_POS || o.n_active == 0) return false;
    const uint32_t n = o.n_active;
    const uint32_t idx = (pos + k % n + 2u * n - named) % n;
    ch = o.order[idx];
    return true;
}

// channelAt, off positions further along the base station's order. A rocket
// whose order skips channels this one hops on runs ahead of the prediction (a
// positive offset finds it), one that hops channels this one skips runs
// behind (a negative one).
inline bool channelAtOffset(const Follow& f, const LoraHopOrder& o, uint32_t k, int32_t off,
                            uint8_t& ch)
{
    if (off == 0 || f.mode != Mode::Hopping) return channelAt(f, o, k, ch);
    const uint8_t pos = loraHopOrderPos(&o, f.next_ch);
    if (pos == LORA_HOP_NO_POS || o.n_active == 0) return false;
    const int64_t n = o.n_active;
    int64_t idx = ((int64_t)pos + (int64_t)k - (int64_t)namedPeriod(f) + (int64_t)off) % n;
    if (idx < 0) idx += n;
    ch = o.order[(size_t)idx];
    return true;
}

// One received frame, as the receive path saw it.
struct FrameIn
{
    uint8_t  next_ch_byte  = LORA_NEXT_CH_NO_HOP;  // the header's next_channel_idx
    uint8_t  heard_ch      = kHome;    // the hop channel the radio was on, or kHome
    bool     timed         = false;    // start_ms is the frame's measured on-air start
    uint32_t start_ms      = 0;        // on-air start (an estimate when !timed)
    uint32_t now_ms        = 0;
    uint8_t  lead_extra_ms = 0;
    bool     listens       = false;    // it takes listening turns, now and at this modulation
    bool     may_listen    = false;    // it could, but no SLOW frame has said so or not yet
    uint16_t seq           = 0;
};

inline bool fresh(const Follow& f, uint32_t now_ms)
{
    return f.mode != Mode::Unknown && f.timed && (now_ms - f.heard_ms) < kStaleMs;
}

// A timed frame against the phases its windows covered, before the frame
// becomes the anchor. On the anchor's phase: a second phase is kept while a
// slot adjust may still land (alt_until_ms), else dropped. On the second
// phase: the rocket is there, so that is the only one left. Off both, while it
// was followed: one frame early or late (the hop bench of 2026-12-11 had a
// rocket's first hopping frame 108 ms ahead of its grid, and the windows built
// on it closed before every later frame ended) or a real move; the phase it
// was on stays as the second one, so the next frame settles which. Found again
// after a silence: this frame's phase only.
inline void settlePhase(Follow& f, const FrameIn& in, bool was_fresh)
{
    const int32_t tol = (int32_t)(kPhaseTolMs + in.lead_extra_ms);
    const int32_t d   = wrapHalfMs((int32_t)(in.start_ms - f.anchor_ms));
    if (d <= tol && d >= -tol)
    {
        if (f.alt_valid)
        {
            if ((int32_t)(in.now_ms - f.alt_until_ms) >= 0) f.alt_valid = false;
            else f.alt_off_ms = (int16_t)wrapHalfMs((int32_t)f.alt_off_ms - d);
        }
        return;
    }
    if (f.alt_valid)
    {
        const int32_t da = wrapHalfMs(d - (int32_t)f.alt_off_ms);
        if (da <= tol && da >= -tol)
        {
            f.alt_valid = false;
            return;
        }
    }
    if (was_fresh)
    {
        // -d, not wrapped again: a frame exactly half a period late (d = +P/2)
        // was counted as the later period by the rocket's hop position (its
        // periods round half up, loraHopPeriodsBetween), so the frames after
        // it come half a period before the anchor's grid, at -P/2.
        f.alt_valid    = true;
        f.alt_off_ms   = (int16_t)(-d);
        f.alt_until_ms = in.now_ms;
    }
    else
    {
        f.alt_valid = false;
    }
}

// Fold one frame from this rocket in. True when it shows that the rocket's
// order differs from the base station's (the skip masks drifted): a scheduled
// frame heard on a hop channel named a channel other than the next one, or one
// the base station does not hop on.
inline bool onFrame(Follow& f, const LoraHopOrder& o, const FrameIn& in)
{
    if (in.timed && f.timed) settlePhase(f, in, fresh(f, in.now_ms));
    f.heard_ms      = in.now_ms;
    f.lead_extra_ms = in.lead_extra_ms;
    const uint8_t b = in.next_ch_byte;

    if (b == LORA_NEXT_CH_HOP_OFFSCHEDULE)
    {
        // Off its schedule for a moment. The rocket keeps counting periods, so
        // a followed rocket keeps its position; only the timing is new.
        if (f.mode == Mode::Hopping)
        {
            if (f.timed && in.timed)
            {
                const uint32_t k = loraHopPeriodsBetween(in.start_ms - f.anchor_ms, kPeriodMs);
                uint8_t ch = 0;
                if (channelAt(f, o, k + 1u, ch))
                {
                    f.next_ch   = ch;
                    f.anchor_ms = in.start_ms;
                }
                else
                {
                    f.timed     = false;   // cannot place it: found again by its next frame
                    f.alt_valid = false;
                }
            }
        }
        else
        {
            // Not followed yet (a base station restart during a visit): its
            // frames are on the session channel until it names a channel.
            f.mode = Mode::Home;
            if (in.timed)
            {
                f.anchor_ms = in.start_ms;
                f.timed     = true;
            }
        }
        f.listens      = false;   // no listening turn follows this one
        f.off_schedule = true;
        f.try_after    = (uint8_t)kOffScheduleHomePeriods;
        return false;
    }

    // Only a frame of its schedule, on a hop channel, has listening turns after it.
    // Before the first SLOW frame (this base station restarted) the frame itself
    // tells: before a listening turn it does not name the next channel but the one
    // after it. Taken as the schedule only; commands wait for the SLOW frame.
    const bool scheduled = in.heard_ch != kHome && b < LORA_NEXT_CH_HOP_OFFSCHEDULE;
    uint8_t    one_on    = 0;
    f.listens = scheduled &&
                (in.listens || (in.may_listen && loraHopListenTurnAfter(in.seq) &&
                                !(loraHopOrderAfter(&o, in.heard_ch, 1, &one_on) && one_on == b)));
    f.seq     = in.seq;
    f.off_schedule = false;
    bool drift = false;
    if (b == LORA_NEXT_CH_NO_HOP)
    {
        f.mode = Mode::Home;
    }
    else
    {
        if (in.heard_ch != kHome && o.n_active > 0)
        {
            const uint8_t ph = loraHopOrderPos(&o, in.heard_ch);
            const uint8_t pa = loraHopOrderPos(&o, b);
            drift = (pa == LORA_HOP_NO_POS) ||
                    (ph != LORA_HOP_NO_POS && pa != (uint8_t)((ph + namedPeriod(f)) % o.n_active));
        }
        f.drifted = drift || loraHopOrderPos(&o, in.heard_ch) == LORA_HOP_NO_POS;
        f.mode    = Mode::Hopping;
        f.next_ch = b;
        // Heard on the session channel: a start-of-hopping frame, and up to
        // two more may follow there.
        f.try_after = (in.heard_ch == kHome) ? (uint8_t)(LORA_HOP_BOOTSTRAP_FRAMES - 1u) : 0u;
    }

    if (in.timed)
    {
        f.anchor_ms = in.start_ms;
        f.timed     = true;
    }
    else if (f.timed)
    {
        // No trustworthy start: keep the phase measured before, moved on to
        // this frame's period, which is what next_ch now belongs to.
        f.anchor_ms += loraHopPeriodsBetween(in.start_ms - f.anchor_ms, kPeriodMs) * kPeriodMs;
    }
    return drift;
}

// A slot adjust went out to this rocket (or may go): it moves to phase_ms's
// grid when the uplink reaches it. Its windows cover that phase as well as the
// one it is on, until a frame lands on the new one, or on the old one from
// until_ms on. The base station cannot shift the anchor by the adjust instead:
// nothing tells it whether, or after which retry, the rocket took it.
inline void expectPhase(Follow& f, uint32_t phase_ms, uint32_t until_ms)
{
    if (f.mode == Mode::Unknown || !f.timed) return;
    const int32_t off = wrapHalfMs((int32_t)(phase_ms - f.anchor_ms));
    const int32_t tol = (int32_t)kPhaseTolMs;
    if (off <= tol && off >= -tol)
    {
        // Moved onto the phase it is on: a second phase it may still be on
        // (it came off it by one frame) stays as long as the adjust may land.
        if (f.alt_valid && (int32_t)(until_ms - f.alt_until_ms) > 0) f.alt_until_ms = until_ms;
        return;
    }
    f.alt_valid    = true;
    f.alt_off_ms   = (int16_t)off;
    f.alt_until_ms = until_ms;
}

// The adjust's retries are over: a frame on the old phase may settle it from
// until_ms on.
inline void expectPhaseUntil(Follow& f, uint32_t until_ms)
{
    if (f.alt_valid) f.alt_until_ms = until_ms;
}

// A hopping rocket whose last expected frame did not come: it moved (a slot
// move or a release the base station has not seen land yet) or went quiet.
inline bool searching(const Follow& f, uint32_t now_ms, uint32_t frame_ms)
{
    return f.mode == Mode::Hopping && f.timed &&
           (int32_t)(now_ms - (f.anchor_ms + (uint32_t)phaseHi(f))) >
               (int32_t)(framePeriod(f, 1) * kPeriodMs + frame_ms + kTailMs);
}

// The channel to search a lost rocket on now: its channel for the period now,
// counted from the anchor, off positions along the order (channelAtOffset). A
// frame d ms off the old phase (-P/2 <= d < P/2) is on the channel of the
// nearest period, so the channel changes at d = -P/2; switching late_ms after
// that point hears whole every frame with d in
// [-P/2 + late_ms + kRetuneMs, P/2 + late_ms - F] (the radio has to be on the
// channel a retune before the frame starts). Between windows late_ms is first
// F/2 (-194..+199 ms at SF8/BW250, enough for a one-slot move of 167 ms), then
// kEarlyLateMs and F, which together cover every phase; the search turns
// alternate kEarlyLateMs and F. With 0 in place of kEarlyLateMs a frame within
// a retune after -P/2 was never heard: the switch onto its channel came just as
// it began (a frame 249 ms off its anchor, as a hop start 249 ms late leaves it).
inline constexpr int32_t kEarlyLateMs = -(int32_t)kRetuneMs;

inline bool searchChannel(const Follow& f, const LoraHopOrder& o, uint32_t now_ms,
                          uint32_t frame_ms, uint8_t& ch, int32_t late_ms, int32_t off = 0)
{
    (void)frame_ms;
    const int32_t half = (int32_t)(kPeriodMs / 2u);
    if (late_ms > half) late_ms = half;
    if (late_ms < -half) late_ms = -half;
    const uint32_t k = (now_ms - f.anchor_ms + (uint32_t)(half - late_ms)) / kPeriodMs;
    return channelAtOffset(f, o, k, off, ch);
}

inline bool searchChannel(const Follow& f, const LoraHopOrder& o, uint32_t now_ms,
                          uint32_t frame_ms, uint8_t& ch)
{
    return searchChannel(f, o, now_ms, frame_ms, ch, (int32_t)(frame_ms / 2u));
}

// A followed rocket that missed two expected frames in a row: since_ms says
// how long ago the second one should have ended.
inline bool lost(const Follow& f, uint32_t now_ms, uint32_t frame_ms, uint32_t& since_ms)
{
    if (f.mode == Mode::Unknown || !f.timed) return false;
    const uint32_t second_miss_end =
        f.anchor_ms + (uint32_t)phaseHi(f) + framePeriod(f, 2) * kPeriodMs + frame_ms + kTailMs;
    if ((int32_t)(now_ms - second_miss_end) <= 0) return false;
    since_ms = now_ms - second_miss_end;
    return true;
}

// Search turns: while a rocket is lost, one period in four the radio leaves
// every window and searches, in turn, the session channel and each lost
// rocket's channel for the period. A rocket that moved onto another rocket's
// slot (a reboot, a release) is otherwise not heard: the radio is on the other
// rocket's channel at that time. Each turn costs the rockets in step a frame, so the turns
// stop kLostTurnMs after the rocket went missing; it is then searched between
// windows only, and its own rendezvous visit after 30 s without an uplink
// brings it to the session channel. A turn is one period of the searched
// rocket's own segments (searchChannel's switch points, turnStart), not of the
// base station's clock, so it holds that rocket's whole frame at any phase.
// It is not longer than a period: two frames missed in a row would make every
// rocket in step lost, and their turns would take more frames still.
//
// A rocket in flight keeps its frames (hop bench 2026-12-11: the turns for a
// restarted rocket took one V9 frame in four, 8 of 41). While any rocket is
// in flight, no turn searches for a rocket that was on the ground when it went
// missing; one that was in flight itself still gets them (a drag race). The
// kLostTurnMs budget leaves out the time the last flight took, so a rocket
// that went missing on the pad just before or during a flight is searched for
// after it, and one gone long before is not searched for again.
inline constexpr uint32_t kLostTurnMs    = 60000;
inline constexpr uint32_t kTurnEvery     = 4;     // periods
// Between windows the radio takes the session channel and each searched
// rocket's channel in turn, a dwell each: two periods, so a dwell holds a whole
// frame of a rocket at any phase.
inline constexpr uint32_t kSearchDwellMs = 2u * kPeriodMs;

// The first of searchChannel's switch points for (anchor_ms, late_ms) at or
// after block_ms: from there one period hears whole every frame searchChannel
// places on that period's channel.
inline uint32_t turnStart(uint32_t block_ms, uint32_t anchor_ms, int32_t late_ms)
{
    const uint32_t ref = anchor_ms - kPeriodMs / 2u + (uint32_t)late_ms;
    int32_t m = (int32_t)(block_ms - ref) % (int32_t)kPeriodMs;
    if (m < 0) m += (int32_t)kPeriodMs;
    return (m == 0) ? block_ms : block_ms + (kPeriodMs - (uint32_t)m);
}

// The position offset for a rocket's n-th search dwell (channelAtOffset): its
// own order first, then one and two channels either way.
inline int32_t searchOffset(uint32_t n)
{
    static constexpr int8_t kOff[] = {0, 1, -1, 2, -2};
    return kOff[n % (uint32_t)(sizeof(kOff) / sizeof(kOff[0]))];
}

// The window around a fresh rocket's next predicted frame.
struct Window
{
    bool     valid    = false;
    uint32_t k        = 0;      // periods after the anchor
    uint32_t start_ms = 0;      // predicted on-air start
    uint32_t open_ms  = 0;      // be on the channel from here
    uint32_t close_ms = 0;      // ...to here
    uint8_t  ch       = kHome;
};

// A hopping rocket that missed three frames in a row at its known time may
// have left the base station's idea of its schedule while keeping its timing:
// one that stops hopping (it landed) or comes back from a rendezvous visit
// sends on the session channel, and an order that differs from the base
// station's (a stale channel mask, hop bench 2026-12-11) puts its frames a
// position or two away after a missed frame, since only a heard frame names
// the next channel. Its windows from the fourth on try these in turn
// (windowTry: the session channel, then one and two positions either way,
// then its own order again), all in its own time, which costs no other rocket
// a frame. Misses the anchor makes likely do not count (try_after): after a
// start-of-hopping frame the next ones may be on the session channel too, and
// after an off-schedule frame the next two are looked for there.
//
// A try costs the frame when the rocket is still on its schedule, so the
// tries wait for a third miss (#2002): from the third window they turned every
// two-frame loss (a burst on the air, a base station stall) into a
// three-frame loss.
inline constexpr int32_t kTryHome = INT32_MIN;
inline constexpr uint32_t kFirstTryWindow = 4;
inline int32_t windowTry(uint32_t k)
{
    // Every other window stays on its own order: frames lost on the air are
    // still the likeliest reason for a miss.
    static constexpr int8_t kTry[] = {0, 1, -1, 2, -2};   // [0]: the session channel
    if (k < kFirstTryWindow || ((k - kFirstTryWindow) & 1u)) return 0;
    const uint32_t i = ((k - kFirstTryWindow) / 2u) % (uint32_t)(sizeof(kTry) / sizeof(kTry[0]));
    return (i == 0) ? kTryHome : kTry[i];
}

// A hopping rocket keeps its windows this long after it was last heard, so
// they go through windowTry's whole list (kStaleMs ends the windows of a
// rocket on the session channel).
inline constexpr uint32_t kTryWindowMs = 16u * kPeriodMs;   // 8 s, the list once even after a start-of-hopping frame

// The first predicted frame whose window has not closed by now. With a second
// phase the window runs from the earlier phase's lead to the later one's tail:
// one period k is the same hop step on both, so the same channel.
//
// A listening turn keeps its window, on the channel the rocket listens on: the
// radio has nowhere better to be, and a rocket that launched in between sends
// there after all. It is no miss, though (framesBy).
//
// After a start-of-hopping frame the next window is on the session channel.
// Nothing tells the base station which of the rocket's three start frames it
// heard: after the first or second the next one comes there, after the third
// the first hop frame comes on the schedule. The session channel hears the
// next start frame, which re-times the follow on the rocket's grid, so a
// first start frame that came late (a loop stall held the rocket's LoRa
// service: 405 ms on the hop bench of 2026-12-11) does not leave the windows
// off its grid; the cost is the first hop frame when the third was heard, one
// frame where windows on the schedule from the first start frame on lost two.
inline Window nextWindow(const Follow& f, const LoraHopOrder& o, uint32_t now_ms, uint32_t frame_ms)
{
    Window w;
    if (f.mode == Mode::Unknown || !f.timed) return w;
    if ((now_ms - f.heard_ms) >= ((f.mode == Mode::Hopping) ? kTryWindowMs : kStaleMs)) return w;
    const int32_t  lo    = phaseLo(f);
    const uint32_t first = f.anchor_ms + (uint32_t)lo;   // the earlier phase's start in the anchor's period
    const uint32_t span  = (uint32_t)(phaseHi(f) - lo) + frame_ms + kTailMs;
    const uint32_t e = now_ms - first;
    if ((int32_t)e < 0) return w;   // a start in the future: a clock oddity
    const uint32_t k = (e >= span) ? (e - span) / kPeriodMs + 1u : 1u;
    const uint32_t due = framesBy(f, k);
    const int32_t  t = (f.mode == Mode::Hopping && due > f.try_after) ? windowTry(due - f.try_after) : 0;
    if (f.off_schedule && k <= kOffScheduleHomePeriods) w.ch = kHome;
    else if (k == 1 && startAnchor(f)) w.ch = kHome;
    else if (t == kTryHome) w.ch = kHome;
    else if (!channelAtOffset(f, o, k, t, w.ch)) return w;
    w.k        = k;
    w.start_ms = first + k * kPeriodMs;
    w.open_ms  = w.start_ms - kLeadMs - kRetuneMs - f.lead_extra_ms;
    w.close_ms = w.start_ms + span;
    w.valid    = true;
    return w;
}

// How long to park after a restart: two cycles of the order and a second.
inline uint32_t parkMs(uint8_t n_active)
{
    return 2u * (uint32_t)n_active * kPeriodMs + 1000u;
}

// Where the radio listens now.
struct RxChoice
{
    uint8_t ch     = kHome;   // hop channel index, or kHome
    int8_t  rocket = -1;      // whose window it is; -1 between windows
};

// Two rockets whose frames one radio cannot both hear in a period: the radio
// has to be on a frame's channel a retune before it starts and stay to its end,
// and those two spans overlap. Slotted rockets never do (a slot is 167 ms, a
// frame 102). A rocket that restarts comes back free-running at any phase, and
// about four phases in ten put its frames on another rocket's (hop bench
// 2026-12-12: the V10, power-cycled, came back 22 ms after the V9's phase).
//
// Then the two take the periods in turn: the one heard longer ago gets this
// one, for the whole of its window, so each is heard every other period and
// the slot controller can time both and move one. The choice holds from before
// the earlier window opens (a frame has landed by the time it changes), so the
// radio never leaves one frame partway for the other.
//
// A rocket whose window comes more than a period after its turn was due
// (kYieldExtraMs past one period per rocket in the conflict, plus one) has
// gone quiet: it yields to the others. So a rocket that stops costs the other
// two frames in a row, and one lost on the air gets the next period as well.
// A quiet rocket still gets its window kQuietRetry periods after its last frame
// (one on its own order, windowTry, and before the search turns start to look
// for it at kStaleMs), so one that is still there (two of its turns lost on the
// air) is heard again two periods on. One that is gone costs the other that
// third frame, and then the search turns' one in four.
//
// Before, a rocket that had missed a frame gave way to one that had not ("in
// step first"), and losing one period to the other rocket counted as a miss.
// A hopping rocket lost every period from then on to a rocket on the session
// channel, which never counted as missing (the bench: no V9 frame in 33 s,
// until its own rendezvous visit), and of two hopping rockets the one heard
// last kept the radio (then no V10 frame in 33 s).
inline constexpr uint32_t kYieldExtraMs = kPeriodMs / 4u;
inline constexpr uint32_t kQuietRetry   = 5;   // periods; odd, so the window is on its own order
inline constexpr size_t   kMaxFollows   = 8;   // chooseRx looks at this many rockets

// The receive scheduler. use[i] false leaves rocket i out (not tracked, or
// only the focused rocket is followed because three slots do not fit). park:
// the base station restarted, so rockets may be hopping that it does not know;
// between windows it parks on the order's first channel (see parkMs).
//
// Windows that are open at once without a conflict (one's tail on the other's
// lead) are served in order: the earlier frame, then the later one.
//
// in_flight[i]: rocket i is in flight (or was, when it went missing); nullptr
// = none is. flight_end_ms / flight_ms: when the last flight ended (0 = none
// yet) and how long it took. See kLostTurnMs for what they change.
inline RxChoice chooseRx(const Follow* fs, const bool* use, size_t n, const LoraHopOrder& o,
                         uint32_t now_ms, uint32_t frame_ms, bool park,
                         const bool* in_flight = nullptr, uint32_t flight_end_ms = 0,
                         uint32_t flight_ms = 0)
{
    RxChoice best;
    if (n > kMaxFollows) n = kMaxFollows;
    bool any_flight = false;
    for (size_t i = 0; in_flight != nullptr && i < n; i++) any_flight = any_flight || in_flight[i];

    // Each rocket's next window, and the span its frame needs the radio for.
    Window   w[kMaxFollows];
    bool     ok[kMaxFollows] = {};
    uint32_t need_from[kMaxFollows] = {};
    uint32_t need_to[kMaxFollows] = {};
    for (size_t i = 0; i < n; i++)
    {
        if (!use[i]) continue;
        w[i]  = nextWindow(fs[i], o, now_ms, frame_ms);
        ok[i] = w[i].valid;
        need_from[i] = w[i].open_ms + kLeadMs;    // a retune before its earliest start
        need_to[i]   = w[i].close_ms - kTailMs;   // its latest end
    }
    auto conflict = [&](size_t a, size_t b)
    {
        return (int32_t)(need_from[a] - need_to[b]) < 0 && (int32_t)(need_from[b] - need_to[a]) < 0;
    };
    // Whether rocket i has this period among the rockets in conflict with it
    // (and with those; count: how many they are). The one heard longer ago has
    // it, then, of the rest that are clear of that one's frame, the next heard
    // longer ago, and so on. A rocket in flight comes before any on the
    // ground, heard or not: it keeps every period, and the one on the ground
    // waits for the flight to end (the slot controller starts no move in
    // flight, so the two would share the periods for the whole flight).
    // Returns -1 when i has it, else the rocket whose frame keeps i's out.
    auto keptOutBy = [&](size_t i, size_t& count)
    {
        bool left[kMaxFollows] = {};
        count = 1;
        left[i] = true;
        for (bool grew = true; grew;)
        {
            grew = false;
            for (size_t a = 0; a < n; a++)
            {
                if (!ok[a] || left[a]) continue;
                for (size_t b = 0; b < n; b++)
                {
                    if (!left[b] || !conflict(a, b)) continue;
                    left[a] = true;
                    count++;
                    grew = true;
                    break;
                }
            }
        }
        const int32_t yield_ms = (int32_t)((count + 1u) * kPeriodMs + kYieldExtraMs);
        for (;;)
        {
            size_t win = i;
            bool   have = false, win_yields = false, win_flies = false;
            for (size_t a = 0; a < n; a++)
            {
                if (!left[a]) continue;
                const int32_t quiet_ms = (int32_t)(w[a].start_ms - fs[a].heard_ms);
                const bool flies  = in_flight != nullptr && in_flight[a];
                const bool yields = quiet_ms >= yield_ms &&
                                    !(w[a].k == kQuietRetry && quiet_ms < (int32_t)kStaleMs);
                bool take = !have;
                if (have)
                {
                    if (flies != win_flies) take = flies;
                    else if (yields != win_yields) take = !yields;
                    else take = (int32_t)(fs[a].heard_ms - fs[win].heard_ms) < 0;   // heard longer ago
                }
                if (take)
                {
                    have       = true;
                    win        = a;
                    win_yields = yields;
                    win_flies  = flies;
                }
            }
            if (win == i) return -1;
            if (conflict(i, win)) return (int)win;
            left[win] = false;
            for (size_t a = 0; a < n; a++)
                if (left[a] && conflict(a, win)) left[a] = false;
        }
    };

    // The window to sit on now: an open one that has this period, the one
    // whose frame is still to come before one whose frame should have ended.
    // With every open window given up to a rocket whose own is not open yet,
    // the radio waits on that rocket's channel.
    bool     have = false;
    bool     best_due = false;
    uint32_t best_start = 0;
    bool     miss_open = false;   // an open window, not given up, of a rocket that missed its last frame
    int      early = -1;
    for (size_t i = 0; i < n; i++)
    {
        if (!ok[i] || (int32_t)(now_ms - w[i].open_ms) < 0) continue;
        size_t count = 1;
        const int by = keptOutBy(i, count);
        if (by >= 0)
        {
            if ((int32_t)(now_ms - w[(size_t)by].open_ms) < 0 &&
                (early < 0 || (int32_t)(w[(size_t)by].open_ms - w[(size_t)early].open_ms) < 0))
            {
                early = by;
            }
            continue;
        }
        // Its last frame: one period back, or with rockets in conflict one
        // turn back (their turns in between are no misses).
        if (fs[i].mode == Mode::Hopping && framesBy(fs[i], w[i].k) >= (uint32_t)fs[i].try_after + 1u + count)
            miss_open = true;
        const bool due = (int32_t)(now_ms - need_to[i]) < 0;
        bool take = !have;
        if (have)
        {
            if (due != best_due) take = due;
            else take = (int32_t)(w[i].start_ms - best_start) < 0;
        }
        if (take)
        {
            have        = true;
            best.ch     = w[i].ch;
            best.rocket = (int8_t)i;
            best_due    = due;
            best_start  = w[i].start_ms;
        }
    }
    if (!have && early >= 0)
    {
        have        = true;
        best.ch     = w[(size_t)early].ch;
        best.rocket = (int8_t)early;
    }

    if (!park)
    {
        // Turn t (one in each block of kTurnEvery periods) goes to entry t % len
        // of [session channel, lost hopping rocket, ...]. A rocket's own turns,
        // counted from when it went missing, alternate the switch point
        // (searchChannel) and step through the position offsets, one per two
        // turns. A turn on the session channel keeps the phase of a lost rocket
        // there, else of a lost hopping one (its start-of-hopping frames come
        // there).
        const uint32_t block = kTurnEvery * kPeriodMs;
        int8_t   who[1 + kMaxFollows];
        uint32_t who_since[1 + kMaxFollows] = {};
        size_t   len = 0;
        who[len++] = -1;
        int      home_ref = -1;
        for (size_t i = 0; i < n; i++)
        {
            // A rocket still fresh is searched in its own windows (windowTry).
            uint32_t since = 0;
            if (!use[i] || fresh(fs[i], now_ms)) continue;
            if (!lost(fs[i], now_ms, frame_ms, since)) continue;
            // A rocket in flight keeps its frames from a search for one on the ground.
            if (any_flight && !in_flight[i]) continue;
            if (flight_end_ms != 0 && (now_ms - flight_end_ms) < since)
            {
                // Missing since before the flight ended: leave out the part
                // of the flight it was missing for.
                const uint32_t to_end = since - (now_ms - flight_end_ms);
                since -= (to_end < flight_ms) ? to_end : flight_ms;
            }
            if (since >= kLostTurnMs) continue;
            if (fs[i].mode == Mode::Hopping)
            {
                who_since[len] = since;
                who[len++]     = (int8_t)i;
                if (home_ref < 0) home_ref = (int)i;
            }
            else if (home_ref < 0 || fs[(size_t)home_ref].mode == Mode::Hopping)
            {
                home_ref = (int)i;
            }
        }
        // A turn does not take the window of a rocket that missed its last
        // frame: a second miss in a row would leave a rocket whose order
        // differs a step off (hop bench 2026-12-11), and from the fourth the
        // window is a search too (windowTry), the likeliest place to find it.
        // A window given up to another rocket this period is no such place,
        // so it does not hold a turn off (miss_open): the turns are what finds
        // a rocket that yields.
        if (home_ref >= 0 && !miss_open)
        {
            const uint32_t t    = now_ms / block;
            const size_t   e    = t % len;
            const int8_t   r    = who[e];
            const uint32_t m    = who_since[e] / (block * (uint32_t)len);   // its turns so far
            const int32_t  late = (r >= 0) ? ((m & 1u) ? (int32_t)frame_ms : kEarlyLateMs)
                                           : (int32_t)(frame_ms / 2u);
            const Follow&  a    = fs[(size_t)(r >= 0 ? r : home_ref)];
            const uint32_t s    = turnStart(t * block, a.anchor_ms, late);
            if ((int32_t)(now_ms - s) >= 0 && (now_ms - s) < kPeriodMs)
            {
                RxChoice turn;
                uint8_t  ch = kHome;
                if (r >= 0 && searchChannel(a, o, now_ms, frame_ms, ch, late, searchOffset(m / 2u)))
                    turn.ch = ch;
                return turn;
            }
        }
    }
    if (have) return best;

    // Between windows after a restart: the order's first channel, and the
    // session channel one period in four. A hopping rocket passes the first
    // channel once per cycle of the order, always in the same period of the
    // cycle, so the session channel's turn moves between odd and even cycles:
    // any two cycles in a row are on the first channel for that period once.
    if (park && o.n_active > 0)
    {
        const uint32_t p = now_ms / kPeriodMs;
        const uint32_t q = p % o.n_active;
        const uint32_t c = p / o.n_active;
        best.ch = ((q % 4u) == ((c & 1u) ? 1u : 3u)) ? kHome : o.order[0];
        return best;
    }

    // Between windows: a search dwell each, in turn, the session channel and
    // each searched rocket's channel, a rocket's dwells stepping through the
    // position offsets.
    //
    // The round has an odd number of dwells (with an even one the session
    // channel gets a second dwell). A rocket on the session channel sends its
    // name beacon every 2 s, two dwells: in a round of two the beacons all fell
    // in the same dwell, and when that was a searched rocket's the base station
    // heard none (hop bench 2026-12-12: no V10 beacon in 37 s while the V9 was
    // searched for, so the slot controller, which waits for beacons, left the
    // V10 on the V9's phase).
    const uint32_t dwell = now_ms / kSearchDwellMs;
    int8_t who[2 + kMaxFollows];
    size_t len = 0;
    who[len++] = -1;
    for (size_t i = 0; i < n; i++)
    {
        uint8_t ch = kHome;
        if (use[i] && searching(fs[i], now_ms, frame_ms) &&
            searchChannel(fs[i], o, now_ms, frame_ms, ch))
        {
            who[len++] = (int8_t)i;
        }
    }
    if ((len & 1u) == 0) who[len++] = -1;
    const int8_t r = who[dwell % len];
    if (r >= 0)
    {
        // Its dwells so far, counted from when it went missing (0 until then),
        // go through the switch points (searchChannel: half a frame late hears
        // a one-slot move either way, a retune early and a frame late the
        // phases beyond it) and then the next position offset.
        uint32_t since = 0;
        const uint32_t m = lost(fs[(size_t)r], now_ms, frame_ms, since)
                               ? since / (kSearchDwellMs * (uint32_t)len) : 0u;
        const int32_t lates[3] = {(int32_t)(frame_ms / 2u), kEarlyLateMs, (int32_t)frame_ms};
        uint8_t ch = kHome;
        if (searchChannel(fs[(size_t)r], o, now_ms, frame_ms, ch, lates[m % 3u],
                          searchOffset(m / 3u)))
        {
            best.ch = ch;
        }
    }
    return best;
}

// The rocket is between the frame heard last and the next one, with a
// listening turn in between: it listens from the end of that frame to the start
// of the next, two periods after it. Only right after a frame the base station
// heard: after one it missed, it cannot say that the rocket is still on the
// ground.
inline bool listenTurnNow(const Follow& f, uint32_t now_ms)
{
    if (f.mode != Mode::Hopping || !f.timed || !listenTurnNext(f)) return false;
    const uint32_t e = now_ms - (f.anchor_ms + (uint32_t)phaseLo(f));
    return (int32_t)e >= 0 && e < 2u * kPeriodMs;
}

// The channel a rocket waits on now, between its frames: the one its next
// frame goes on, since the rocket retunes right after each frame. In a
// listening turn it stays on that turn's channel, the one before the channel it
// named; the base station takes it from its own order, so it cannot say where
// the frame just heard shows that the masks differ there (it could be the
// channel that frame was on, whose airtime is used up). kHome for a rocket on
// the session channel. next_start_ms: that frame's predicted start. False when
// the base station cannot say.
inline bool listenChannel(const Follow& f, const LoraHopOrder& o, uint32_t now_ms, uint8_t& ch,
                          uint32_t& next_start_ms)
{
    if (f.mode == Mode::Unknown || !f.timed)
    {
        ch = kHome;
        return f.mode == Mode::Home;
    }
    const uint32_t first = f.anchor_ms + (uint32_t)phaseLo(f);   // the earlier phase
    const uint32_t e = now_ms - first;
    if ((int32_t)e < 0) return false;
    if (listenTurnNow(f, now_ms))
    {
        next_start_ms = first + 2u * kPeriodMs;
        return !f.drifted && channelAt(f, o, 1, ch);
    }
    const uint32_t k = e / kPeriodMs + 1u;   // the first frame that starts after now
    next_start_ms = first + k * kPeriodMs;
    if (f.off_schedule)
    {
        ch = kHome;   // it waits where it sent its off-schedule frame
        return true;
    }
    return channelAt(f, o, k, ch);
}

// With a second phase the rocket may be sending from the earlier phase's start
// to the later one's end (plus kTailMs): which channel it waits on is not
// known then, and it may not be listening. An uplink to it waits for the gap
// after, where listenChannel's answer holds on both phases.
inline bool listenBusy(const Follow& f, uint32_t now_ms, uint32_t frame_ms)
{
    if (!f.alt_valid || !f.timed || f.mode == Mode::Unknown) return false;
    if (listenTurnNow(f, now_ms)) return false;   // its frame is over and the next is not due on either
    const int32_t  lo = phaseLo(f);
    const uint32_t e  = now_ms - (f.anchor_ms + (uint32_t)lo);
    if ((int32_t)e < 0) return true;
    return (e % kPeriodMs) < (uint32_t)(phaseHi(f) - lo) + frame_ms + kTailMs;
}

// The rocket may still be sending start-of-hopping frames: up to try_after
// periods after a start-frame anchor (with a second phase, from the earlier
// one's start to the later one's end, plus kTailMs). It sends and listens on
// the session channel then, so an uplink on the hop channel listenChannel
// names is lost on it; and the next start frame can come right after a late
// first one, ahead of the anchor's grid (hop bench 2026-12-11), where an
// uplink would deafen the base station to the frame that gives the rocket's
// phase. Uplinks to it wait (hopUplinkPlan).
inline bool inStartFrames(const Follow& f, uint32_t now_ms, uint32_t frame_ms)
{
    if (!startAnchor(f) || !f.timed) return false;
    const int32_t  lo = phaseLo(f);
    const uint32_t e  = now_ms - (f.anchor_ms + (uint32_t)lo);
    if ((int32_t)e < 0) return true;
    return e < (uint32_t)f.try_after * kPeriodMs + (uint32_t)(phaseHi(f) - lo) + frame_ms + kTailMs;
}

// At most one uplink per channel visit (the doc's airtime table: three frames
// and one uplink fit 400 ms, two Change Channel sends do not).
inline bool visitFree(const Follow& f, uint32_t next_start_ms)
{
    return !f.tx_frame_valid || f.tx_frame_ms != next_start_ms;
}

// In a listening turn more than one may go, as far as the airtime reaches: the
// turns are 1.5 s apart, and a pyro test is dropped after 3 s. Not where a
// channel comes round twice in the rule's window (Taiwan and Hong Kong): a
// second one could take the airtime of the next listening turn there.
inline bool repeatInVisit(bool listen_turn, uint32_t visits)
{
    return listen_turn && visits <= 1u;
}

inline void onUplinkSent(Follow& f, uint32_t next_start_ms)
{
    f.tx_frame_valid = true;
    f.tx_frame_ms    = next_start_ms;
}

// ---------------------------------------------------------------------------
// The base station's own airtime per hop channel.
// ---------------------------------------------------------------------------
// Every rocket can visit one channel inside one occupancy window, so a channel
// can carry a frame from each rocket the base station follows; it keeps its own
// transmissions on that channel to what is left of 390 ms (400 ms less a
// margin), whether occupancy counts each transmitter or the whole system. The
// window is the region's 20 s, or one cycle of the order when that is shorter
// (each rocket then still visits a channel once per window).
//
// The frames it leaves room for: rockets (the ones followed now; only the
// focused one where three frames do not fit the slots, main.cpp hopFollowUse)
// times visits (loraHopVisitsPerWindow: how often one rocket comes to a channel
// inside the rule's window, two in Taiwan and Hong Kong at BW250), and never
// more than three. It was always three: at SF9/BW250 (a 183 ms frame),
// SF8/BW125 and SF10/BW500 that left nothing, so every command to a hopping
// rocket was held for good, and the queue behind it.
//
// Still no room for even the shortest command, with one rocket: SF10/BW250 (45
// ms left, 140 needed), SF9/BW125 (24, 140), SF11/BW500 (86, 140), and in
// Taiwan and Hong Kong SF9/BW250 (24, 70). There the rocket takes listening
// turns (LoraHopSchedule.h), and listenBudgetMs is what is left in one.
inline constexpr uint32_t kOccupancyMs      = LORA_HOP_DWELL_BUDGET_MS;   // 390
inline constexpr uint32_t kOccupancyWindowMs = 20000;

inline uint32_t ledgerBudgetMs(uint32_t frame_ms, uint32_t rockets, uint32_t visits)
{
    if (rockets == 0) rockets = 1;   // the one the command is for
    const uint32_t frames = (rockets >= 3u || visits >= 3u || rockets * visits >= 3u)
                                ? 3u : rockets * visits;
    const uint32_t used = frames * frame_ms;
    return kOccupancyMs > used ? kOccupancyMs - used : 0u;
}

inline uint32_t ledgerWindowMs(uint8_t n_active)
{
    const uint32_t cycle = (uint32_t)n_active * kPeriodMs;
    return (cycle != 0 && cycle < kOccupancyWindowMs) ? cycle : kOccupancyWindowMs;
}

// The two for a listening turn, where a command may use most of what the rule
// allows, so both count what the rule's own window can hold.
//
// What is left: 390 ms less the frames of the rocket's other visits. The
// command goes out up to a period away from where the frame would have, so the
// window that starts with it reaches a period further into the visits after.
// That leaves all of it wherever a channel comes round once a window, and in
// Taiwan and Hong Kong 207 ms with 11 to 13 channels. With their minimum of 10
// it is 24 ms, too little for a command: a rocket there hears none, as before.
//
// How far back its own transmissions count: two listening turns on one channel,
// a short cycle apart, share its airtime.
inline uint32_t listenBudgetMs(uint32_t frame_ms, uint8_t n_active, float bw_khz)
{
    if (n_active == 0) return 0;
    const uint32_t frames = (loraFhssWindowMs(bw_khz) + kPeriodMs - 1u) / ((uint32_t)n_active * kPeriodMs);
    const uint32_t used   = frames * frame_ms;
    return kOccupancyMs > used ? kOccupancyMs - used : 0u;
}

inline uint32_t listenWindowMs(uint8_t n_active, float bw_khz)
{
    const uint32_t w = ledgerWindowMs(n_active), rule = loraFhssWindowMs(bw_khz);
    return (w > rule) ? w : rule;
}

struct TxLedger
{
    static constexpr uint8_t kMax = 64;
    struct Rec
    {
        uint32_t t_ms   = 0;
        uint16_t air_ms = 0;
        uint8_t  ch     = 0;
    };
    Rec     rec[kMax];
    uint8_t head = 0;   // next write
    uint8_t n    = 0;

    void reset() { head = 0; n = 0; }

    uint32_t usedMs(uint8_t ch, uint32_t now_ms, uint32_t window_ms) const
    {
        uint32_t sum = 0;
        for (uint8_t i = 0; i < n; i++)
        {
            const Rec& r = rec[(uint8_t)((head + kMax - 1 - i) % kMax)];
            if ((now_ms - r.t_ms) >= window_ms) break;   // newest first: the rest are older
            if (r.ch == ch) sum += r.air_ms;
        }
        return sum;
    }

    // Full with every record still inside the window: it cannot tell what an
    // older transmission on this channel was, so it refuses.
    bool full(uint32_t now_ms, uint32_t window_ms) const
    {
        if (n < kMax) return false;
        return (now_ms - rec[head].t_ms) < window_ms;   // head = the oldest when full
    }

    bool allows(uint8_t ch, uint32_t air_ms, uint32_t now_ms, uint32_t window_ms,
                uint32_t budget_ms) const
    {
        if (full(now_ms, window_ms)) return false;
        return usedMs(ch, now_ms, window_ms) + air_ms <= budget_ms;
    }

    void add(uint8_t ch, uint32_t air_ms, uint32_t now_ms)
    {
        rec[head].t_ms   = now_ms;
        rec[head].air_ms = (uint16_t)(air_ms > 0xFFFFu ? 0xFFFFu : air_ms);
        rec[head].ch     = ch;
        head = (uint8_t)((head + 1u) % kMax);
        if (n < kMax) n++;
    }
};

// A hopping rocket heard less than kLostHoldMs ago, now silent, is still being
// searched for: its channels between windows and the session channel, where
// its start-of-hopping frames come after each of its rendezvous visits (30 or
// 60 s after its last uplink, then every ~33 s). Two minutes covers two of
// them. Meanwhile the base station's silence recovery keeps off the radio:
// its scan leaves the session channel, and on the hop bench of 2026-12-11 the
// lost rocket's visits came during the scan and were missed.
inline constexpr uint32_t kLostHoldMs = 120000;

inline bool lostHopperHoldsRadio(const Follow* fs, const bool* use, size_t n, uint32_t now_ms)
{
    for (size_t i = 0; i < n; i++)
    {
        if (!use[i] || fs[i].mode != Mode::Hopping) continue;
        if ((now_ms - fs[i].heard_ms) < kLostHoldMs) return true;
    }
    return false;
}

// What a mask-drift re-push sends (cmd 15, [bw f4][n u1][mask ceil(n/8)]): the
// channel set this base station hops on, without the home-channel skip both
// ends add themselves. Its own mask when it holds one for this table, else
// every channel of the table active, so a rocket that kept a mask from another
// base station (hop bench 2026-12-11: 67 of 69 channels) drops it and builds
// this base station's order. Returns the payload length.
inline size_t packDriftChannelSet(uint8_t* out, float bw_khz, uint8_t table_n,
                                  bool own_valid, const uint8_t* own_mask)
{
    if (table_n > LORA_HOP_MAX_CHANNELS) table_n = LORA_HOP_MAX_CHANNELS;
    size_t off = 0;
    memcpy(out + off, &bw_khz, 4);
    off += 4;
    out[off++] = table_n;
    const size_t bytes = ((size_t)table_n + 7u) / 8u;
    for (size_t i = 0; i < bytes; i++) out[off++] = own_valid ? own_mask[i] : 0u;
    return off;
}

// A broadcast reaches hopping rockets one at a time: its retries take turns
// over the followed rockets. Returns the tracker index for this attempt, or -1
// when none is followed.
inline int broadcastTurn(const Follow* fs, const bool* use, size_t n, uint32_t attempt)
{
    size_t count = 0;
    for (size_t i = 0; i < n; i++)
        if (use[i] && fs[i].mode != Mode::Unknown) count++;
    if (count == 0) return -1;
    size_t want = attempt % count;
    for (size_t i = 0; i < n; i++)
    {
        if (!use[i] || fs[i].mode == Mode::Unknown) continue;
        if (want == 0) return (int)i;
        want--;
    }
    return -1;
}

}  // namespace bs_hop_follow
