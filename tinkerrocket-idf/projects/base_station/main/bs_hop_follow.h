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
//     rotates, one 500 ms period each, over the session channel (new rockets,
//     rockets that do not hop, start-of-hopping frames) and the channels of
//     hopping rockets whose last expected frame did not come, searched by
//     period. After a base station restart it parks on one hop channel, which
//     every hopping rocket visits once per cycle of the order (parkMs: two
//     cycles, and the session channel one period in four).
//   * A rocket silent for kStaleMs keeps no window: its slot time goes back to
//     the others, and it is searched between windows, and for a while in
//     search turns that take one period in four from everyone (lost).
//   * Uplinks to a hopping rocket go on the channel it waits on between its
//     frames (listenChannel), at most one per channel visit (Follow::tx_frame_ms),
//     and the base station's own airtime on each hop channel is capped by
//     TxLedger.
//
// Pure — no ESP-IDF / radio dependencies — so the host gtest drives it directly
// (bs_tx_slots.h pattern). Times are millis(); every comparison is a wrapped
// difference.

#include <cstddef>
#include <cstdint>

#include "LoraHopSchedule.h"

namespace bs_hop_follow {

inline constexpr uint32_t kPeriodMs = 500;
inline constexpr uint32_t kLeadMs   = 15;    // on the channel this long before a predicted start
inline constexpr uint32_t kTailMs   = 15;    // ...and this long after its predicted end
inline constexpr uint32_t kStaleMs  = 3000;  // silent this long: no window, searched between windows
// One retune of the base station's radio. Assumed, not measured: a retune is a
// few SPI commands, plus an image calibration on a jump of 20 MHz or more
// (RadioLib), and the UART radio board adds a transfer over its link.
inline constexpr uint32_t kRetuneMs = 5;
inline constexpr uint8_t  kHome     = 0xFF;  // "the session channel" where a channel index goes

enum class Mode : uint8_t
{
    Unknown = 0,   // nothing heard since the follow was reset
    Home,          // on the session channel
    Hopping,       // on its schedule
};

struct Follow
{
    Mode     mode           = Mode::Unknown;
    uint8_t  next_ch        = 0;      // Hopping: the channel the anchor frame named
    bool     timed          = false;  // anchor_ms holds an on-air start
    uint32_t anchor_ms      = 0;      // on-air start of the anchor frame
    uint32_t heard_ms       = 0;      // when a frame from it was last heard
    uint8_t  lead_extra_ms  = 0;      // its start came from a late clock: open windows earlier
    // Its last frame was off its schedule (a rendezvous visit or a scan pause:
    // it waits on the channel it sent that frame on, the session channel).
    bool     off_schedule   = false;
    bool     tx_frame_valid = false;
    uint32_t tx_frame_ms    = 0;      // predicted start of the frame whose gap the last uplink used
};

// Channel of the rocket's frame k periods after the anchor frame (k = 1 is the
// one the anchor named; k = 0 the anchor's own). kHome for a rocket on the
// session channel. False when the base station cannot say: the named channel is
// not in its order (the masks drifted) and k != 1.
inline bool channelAt(const Follow& f, const LoraHopOrder& o, uint32_t k, uint8_t& ch)
{
    if (f.mode != Mode::Hopping)
    {
        ch = kHome;
        return f.mode == Mode::Home;
    }
    if (k == 1)
    {
        ch = f.next_ch;
        return true;
    }
    const uint8_t pos = loraHopOrderPos(&o, f.next_ch);
    if (pos == LORA_HOP_NO_POS || o.n_active == 0) return false;
    const uint32_t n = o.n_active;
    const uint32_t idx = (k == 0) ? (pos + n - 1u) % n : (pos + (k - 1u) % n) % n;
    ch = o.order[idx];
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
};

// Fold one frame from this rocket in. True when it shows that the rocket's
// order differs from the base station's (the skip masks drifted): a scheduled
// frame heard on a hop channel named a channel other than the next one, or one
// the base station does not hop on.
inline bool onFrame(Follow& f, const LoraHopOrder& o, const FrameIn& in)
{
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
                    f.timed = false;   // cannot place it: found again by its next frame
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
        f.off_schedule = true;
        return false;
    }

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
                    (ph != LORA_HOP_NO_POS && pa != (uint8_t)((ph + 1u) % o.n_active));
        }
        f.mode    = Mode::Hopping;
        f.next_ch = b;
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

inline bool fresh(const Follow& f, uint32_t now_ms)
{
    return f.mode != Mode::Unknown && f.timed && (now_ms - f.heard_ms) < kStaleMs;
}

// A hopping rocket whose last expected frame did not come: it moved (a slot
// move or a release the base station has not seen land yet) or went quiet.
inline bool searching(const Follow& f, uint32_t now_ms, uint32_t frame_ms)
{
    return f.mode == Mode::Hopping && f.timed &&
           (int32_t)(now_ms - f.anchor_ms) > (int32_t)(kPeriodMs + frame_ms + kTailMs);
}

// The channel to search a lost rocket on now: its channel for the period now,
// counted from the anchor. A frame d ms off the old phase (|d| < P/2) is on the
// channel of the nearest period, so the channel changes at d = P/2; switching
// late_ms after that point hears whole every frame with d in
// [-P/2 + late_ms, P/2 + late_ms - F]. Between windows late_ms is F/2
// (+-199 ms at SF8/BW250, enough for a one-slot move of 167 ms); the search
// turns alternate 0 and F, which together cover every phase.
inline bool searchChannel(const Follow& f, const LoraHopOrder& o, uint32_t now_ms,
                          uint32_t frame_ms, uint8_t& ch, uint32_t late_ms)
{
    if (late_ms > kPeriodMs / 2u) late_ms = kPeriodMs / 2u;
    const uint32_t k = (now_ms - f.anchor_ms + kPeriodMs / 2u - late_ms) / kPeriodMs;
    return channelAt(f, o, k, ch);
}

inline bool searchChannel(const Follow& f, const LoraHopOrder& o, uint32_t now_ms,
                          uint32_t frame_ms, uint8_t& ch)
{
    return searchChannel(f, o, now_ms, frame_ms, ch, frame_ms / 2u);
}

// A followed rocket that missed two expected frames in a row: since_ms says
// how long ago the second one should have ended.
inline bool lost(const Follow& f, uint32_t now_ms, uint32_t frame_ms, uint32_t& since_ms)
{
    if (f.mode == Mode::Unknown || !f.timed) return false;
    const uint32_t second_miss_end = f.anchor_ms + 2u * kPeriodMs + frame_ms + kTailMs;
    if ((int32_t)(now_ms - second_miss_end) <= 0) return false;
    since_ms = now_ms - second_miss_end;
    return true;
}

// Search turns: while a rocket is lost, one period in four the radio leaves
// every window and searches, in turn, the session channel and each lost
// rocket's channel for the period. A rocket that moved onto another rocket's
// slot (a reboot, a release) is otherwise never heard: the rocket in step
// keeps that time. Each turn costs the rockets in step one frame, so the
// turns stop kLostTurnMs after the rocket went missing; it is then searched
// between windows only, and its own rendezvous visit after 30 s without an
// uplink brings it to the session channel.
inline constexpr uint32_t kLostTurnMs   = 60000;
inline constexpr uint32_t kTurnEvery    = 4;     // periods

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

// Off its schedule, a rocket's next two frames are looked for on the session
// channel (more off-schedule frames, then its start-of-hopping frames), and
// the ones after on its schedule, in case it came back while unheard.
inline constexpr uint32_t kOffScheduleHomePeriods = 2;

// The first predicted frame whose window has not closed by now.
inline Window nextWindow(const Follow& f, const LoraHopOrder& o, uint32_t now_ms, uint32_t frame_ms)
{
    Window w;
    if (!fresh(f, now_ms)) return w;
    const uint32_t span = frame_ms + kTailMs;
    const uint32_t e = now_ms - f.anchor_ms;
    if ((int32_t)e < 0) return w;   // a start in the future: a clock oddity
    const uint32_t k = (e >= span) ? (e - span) / kPeriodMs + 1u : 1u;
    if (f.off_schedule && k <= kOffScheduleHomePeriods) w.ch = kHome;
    else if (!channelAt(f, o, k, w.ch)) return w;
    w.k        = k;
    w.start_ms = f.anchor_ms + k * kPeriodMs;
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

// The receive scheduler. use[i] false leaves rocket i out (not tracked, or
// only the focused rocket is followed because three slots do not fit). park:
// the base station restarted, so rockets may be hopping that it does not know;
// between windows it parks on the order's first channel (see parkMs).
//
// Two windows at once (rockets not slotted yet, or on top of each other): a
// rocket in step before a lost one, then the one heard longer ago, so two
// rockets on one phase are each heard every other period and stay fresh for
// the slot controller to move apart; then the earlier start, then the focus.
inline RxChoice chooseRx(const Follow* fs, const bool* use, size_t n, const LoraHopOrder& o,
                         uint32_t now_ms, uint32_t frame_ms, int focus, bool park)
{
    RxChoice best;
    const uint32_t period = now_ms / kPeriodMs;
    if (!park && (period % kTurnEvery) == kTurnEvery - 1u)
    {
        // Turn t goes to entry t % len of [session channel, lost rocket, ...];
        // a rocket's own turns alternate the switch point (searchChannel).
        int8_t who[1 + 8];
        size_t len = 0;
        who[len++] = -1;
        for (size_t i = 0; i < n && len < sizeof(who); i++)
        {
            uint32_t since = 0;
            if (!use[i] || !lost(fs[i], now_ms, frame_ms, since) || since >= kLostTurnMs) continue;
            if (fs[i].mode == Mode::Hopping) who[len++] = (int8_t)i;   // a lost one at home: entry 0
        }
        bool any_lost = len > 1;
        for (size_t i = 0; i < n && !any_lost; i++)
        {
            uint32_t since = 0;
            any_lost = use[i] && lost(fs[i], now_ms, frame_ms, since) && since < kLostTurnMs;
        }
        if (any_lost)
        {
            const uint32_t turn = period / kTurnEvery;
            const int8_t   r    = who[turn % len];
            if (r >= 0)
            {
                const uint32_t late = ((turn / len) & 1u) ? frame_ms : 0u;
                uint8_t ch = kHome;
                if (searchChannel(fs[(size_t)r], o, now_ms, frame_ms, ch, late)) best.ch = ch;
            }
            return best;
        }
    }

    bool     have = false;
    bool     best_searching = false;
    uint32_t best_start = 0;
    for (size_t i = 0; i < n; i++)
    {
        if (!use[i]) continue;
        const Window w = nextWindow(fs[i], o, now_ms, frame_ms);
        if (!w.valid) continue;
        if ((int32_t)(now_ms - w.open_ms) < 0 || (int32_t)(now_ms - w.close_ms) >= 0) continue;
        const bool srch = searching(fs[i], now_ms, frame_ms);
        bool take = !have;
        if (have)
        {
            const Follow& b = fs[(size_t)best.rocket];
            if (srch != best_searching)              take = !srch;   // a rocket in step first
            else if (fs[i].heard_ms != b.heard_ms)   take = (int32_t)(fs[i].heard_ms - b.heard_ms) < 0;
            else if (w.start_ms != best_start)       take = (int32_t)(w.start_ms - best_start) < 0;
            else                                     take = ((int)i == focus);
        }
        if (take)
        {
            have           = true;
            best.ch        = w.ch;
            best.rocket    = (int8_t)i;
            best_searching = srch;
            best_start     = w.start_ms;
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

    // Between windows: a period each, in turn.
    uint8_t list[1 + 8];
    size_t  len = 0;
    list[len++] = kHome;
    for (size_t i = 0; i < n && len < sizeof(list); i++)
    {
        uint8_t ch = kHome;
        if (use[i] && searching(fs[i], now_ms, frame_ms) &&
            searchChannel(fs[i], o, now_ms, frame_ms, ch))
        {
            list[len++] = ch;
        }
    }
    best.ch = list[(now_ms / kPeriodMs) % len];
    return best;
}

// The channel a rocket waits on now, between its frames: the one its next
// frame goes on, since the rocket retunes right after each frame. kHome for a
// rocket on the session channel. next_start_ms: that frame's predicted start.
// False when the base station cannot say.
inline bool listenChannel(const Follow& f, const LoraHopOrder& o, uint32_t now_ms, uint8_t& ch,
                          uint32_t& next_start_ms)
{
    if (f.mode == Mode::Unknown || !f.timed)
    {
        ch = kHome;
        return f.mode == Mode::Home;
    }
    const uint32_t e = now_ms - f.anchor_ms;
    if ((int32_t)e < 0) return false;
    const uint32_t k = e / kPeriodMs + 1u;   // the first frame that starts after now
    next_start_ms = f.anchor_ms + k * kPeriodMs;
    if (f.off_schedule)
    {
        ch = kHome;   // it waits where it sent its off-schedule frame
        return true;
    }
    return channelAt(f, o, k, ch);
}

// At most one uplink per channel visit (the doc's airtime table: three frames
// and one uplink fit 400 ms, two Change Channel sends do not).
inline bool visitFree(const Follow& f, uint32_t next_start_ms)
{
    return !f.tx_frame_valid || f.tx_frame_ms != next_start_ms;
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
// can carry one frame from each of three rockets; the base station keeps its
// own transmissions on that channel to what is left of 390 ms (400 ms less a
// margin), whether occupancy counts each transmitter or the whole system. The
// window is the region's 20 s, or one cycle of the order when that is shorter
// (each rocket then still visits a channel once per window).
inline constexpr uint32_t kOccupancyMs      = LORA_HOP_DWELL_BUDGET_MS;   // 390
inline constexpr uint32_t kOccupancyWindowMs = 20000;

inline uint32_t ledgerBudgetMs(uint32_t frame_ms)
{
    const uint32_t rockets = 3u * frame_ms;
    return kOccupancyMs > rockets ? kOccupancyMs - rockets : 0u;
}

inline uint32_t ledgerWindowMs(uint8_t n_active)
{
    const uint32_t cycle = (uint32_t)n_active * kPeriodMs;
    return (cycle != 0 && cycle < kOccupancyWindowMs) ? cycle : kOccupancyWindowMs;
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
