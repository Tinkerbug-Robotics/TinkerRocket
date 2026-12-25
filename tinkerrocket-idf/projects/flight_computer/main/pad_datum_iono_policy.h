#pragma once

#include <stdint.h>

// The raw-GNSS filter's height above the pad, and its ionosphere.
//
// Where the raw-GNSS filter navigates, the pad datum (main.cpp ref_lat_rad,
// ref_lon_rad, ref_alt_m) is the filter's own position once it is GNSS-aided
// (ref_from_nav): an average that starts then, freezes 2 minutes later, and
// holds until launch. The filter's height above the pad (imu_pos's up:
// telemetry's u_pos, the log, flight stabilization, and the apogee velocity vote's 15 m
// floor; the GNSS ascent gate does not take it where this filter navigates)
// is the filter's height less that datum.
//
// The filter's position moves when its ionosphere does, which can happen on
// the pad at any time:
//   - its source changes (the shadow's pad status, RawGnssShadow::IonoSource:
//     none, the broadcast parameters, or the pad survey's corrections). The
//     survey starts correcting about 90 s after the pad average opens (#1790
//     turned it on for the PX1105R and the GNSS board), and stops when it
//     starts over;
//   - or its model is chosen anew under the same source: the receiver's own
//     set replacing an older one from the app, say (the pad status's
//     iono_changes counts each choice, mod 256). The filter's first choice of
//     a boot is not a change: the rule waits for it before adopting.
// The datum held the old model's height while the flight flew the new one,
// so the filter's height above the pad was off by the change: a few metres.
// When the change fell inside the datum's 2 minutes, the share before it was
// off.
//
// Now the filter has a height datum of its own for that one height
// (NavHeight). A change that holds kHoldMs starts it, or starts it over: the
// filter's height averaged from its next fix, frozen 2 minutes later, as the
// pad datum is. kSettleMs after the change it starts over once more, because
// the filter does not take a change at once. With the barometer fused on the
// pad (the default; not the PX1105R's), the barometer's offset follows the
// filter's height with a 30 s low-pass (RawGnssShadow baro_offset_tau_s).
// The height reaches the new model over tens of seconds or more; that was
// read from the code, not measured, so 60 s is an assumption. A launch
// between the two starts keeps the first average. The hold keeps a source
// that flips back and forth faster than kHoldMs (the survey's pad check near
// its limit, say) from starting it over on every flip; a change that does not
// hold is dropped. Flips that each hold longer start it over each time, and
// never settle: the corrections themselves are switching on and off then.
// The height datum takes only the fixes the pad datum would, with the filter
// still (main.cpp), so a start just before launch takes no boost.
//
// Everything else keeps the pad datum, unchanged:
//   - the GNSS heights from the receiver's own fix (the GNSS backstop's AGL,
//     the GNSS ascent gate's). The receiver's fix does not move with the raw
//     filter's ionosphere, and the backstop's fix count and margin stay what
//     they were;
//   - east and north, so flight stabilization's origin and the Drift-Cast point are in
//     the frame they were;
//   - the reboot snapshot. A flight restored after an in-flight reboot has
//     no height datum: its height above the pad is the pad datum's again. A
//     restore that starts the filter at the barometer's height (Rebase) lands
//     on it exactly; one that starts it at the snapshot's height (Locked, or
//     no barometer) steps by the two datums' difference, a few metres;
//   - a degraded start (no usable fix) seeds the filter at the barometer plus
//     the pad datum, so it turns the height datum off (main.cpp).
// Only on the pad: the height datum freezes at launch with the rest.
//
// Pure so tests_cpp/test_pad_datum_iono_policy.cpp can run it.
namespace PadDatumIono {

inline constexpr uint32_t kHoldMs = 5000;       // a change holds this long first
inline constexpr uint32_t kSettleMs = 60000;    // the second start, this long after the change
inline constexpr uint32_t kWindowMs = 120000;   // the height datum averages this long, as the pad datum

// The filter's ionosphere: its source, and how many times its model has been
// chosen (mod 256; 0 before its first choice).
struct Iono
{
    uint8_t  source = 0;
    uint16_t changes = 0;
};
inline constexpr bool same(const Iono& a, const Iono& b)
{
    return a.source == b.source && a.changes == b.changes;
}

enum class Restart : uint8_t {
    None,
    Changed,   // a change held: the height datum starts over
    Settled,   // kSettleMs after it: over once more
};

struct State
{
    bool     adopted = false;   // the height datum is in `iono`
    Iono     iono;
    bool     pending = false;   // another, holding since next_since_ms
    Iono     next;
    uint32_t next_since_ms = 0;
    bool     settling = false;  // the second start still to come
    uint32_t changed_ms = 0;    // when that change was first seen
};

// A sim's reset: the next ionosphere seen (after the filter's first choice)
// is the one adopted.
inline void reset(State& s) { s = State{}; }

// Each fix on the pad, with the ionosphere the filter last reported.
inline Restart step(State& s, const Iono& now, uint32_t now_ms, uint32_t hold_ms = kHoldMs,
                    uint32_t settle_ms = kSettleMs)
{
    if (!s.adopted)
    {
        // a status from before the filter's first choice: that choice is the
        // boot's own, not a change
        if (now.changes == 0) return Restart::None;
        s.adopted = true;
        s.iono = now;
        s.pending = false;
        s.settling = false;
        return Restart::None;
    }
    if (same(now, s.iono))
    {
        s.pending = false;   // a change that did not hold
        if (s.settling && (uint32_t)(now_ms - s.changed_ms) >= settle_ms)
        {
            s.settling = false;
            return Restart::Settled;
        }
        return Restart::None;
    }
    if (!s.pending || !same(now, s.next))
    {
        s.pending = true;    // a new change: its hold starts now
        s.next = now;
        s.next_since_ms = now_ms;
        return Restart::None;
    }
    if ((uint32_t)(now_ms - s.next_since_ms) < hold_ms) return Restart::None;
    s.iono = now;
    s.pending = false;
    s.settling = true;
    s.changed_ms = s.next_since_ms;
    return Restart::Changed;
}

// The filter's own height datum: off until the rule first starts it.
struct NavHeight
{
    bool     active = false;
    bool     have = false;      // an average to give (kept through a restart)
    bool     frozen = false;
    double   sum_m = 0.0;
    uint32_t n = 0;
    uint32_t first_ms = 0;
    double   alt_m = 0.0;   // the average, once n > 0
};

// Off: the pad datum's height again (the switch to the filter's own
// position, a sim's reset).
inline void clear(NavHeight& h) { h = NavHeight{}; }

// The rule's Changed or Settled: averaged afresh from the next fix; until
// that fix the last average stands.
inline void restart(NavHeight& h)
{
    h.active = true;
    h.frozen = false;
    h.sum_m = 0.0;
    h.n = 0;
}

// Each fix the pad datum would take, the filter's height: averaged while
// active, for kWindowMs from its first.
inline void take(NavHeight& h, double alt_m, uint32_t now_ms, uint32_t window_ms = kWindowMs)
{
    if (!h.active || h.frozen) return;
    if (h.n == 0) h.first_ms = now_ms;
    h.sum_m += alt_m;
    h.n++;
    h.alt_m = h.sum_m / h.n;
    h.have = true;
    if ((uint32_t)(now_ms - h.first_ms) >= window_ms) h.frozen = true;
}

// The height imu_pos's up is measured from: the filter's own once it has an
// average, else the pad datum's.
inline double upDatum(const NavHeight& h, double ref_alt_m)
{
    return (h.active && h.have) ? h.alt_m : ref_alt_m;
}

}  // namespace PadDatumIono
