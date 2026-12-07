#pragma once

#include <math.h>
#include <stdint.h>

// The pad average (#1600 phase 5): the receiver's recent fixes on the pad,
// ellipsoidal, the reference the raw-GNSS filter's pad survey measures each
// satellite against (the backup ionosphere, PadSurvey.h). main.cpp feeds it
// the fixes that pass the launch-site average's gate, where the receiver's
// geoid separation is known (addFix; the mosaic-G5, the PX1105R and the GNSS
// board since #1790), and freezes it at launch so the flight's fixes stay out.
//
// A rolling window (2026-12-05). It used to average every fix from the boot,
// or from the last pad calibration, until launch, so a rocket powered at a
// prep table and carried to the rail was surveyed against a point between
// the two, unless the owner calibrated again at the rail. Now it holds only
// the fixes from kWindowMs before the moment it is read to kHoldOffMs before
// it:
//   - older ones are dropped, so a move (the prep table to the rail, the
//     rail raised) is out of the average kWindowMs later, with nothing for
//     the owner to do. The pad calibration no longer restarts it;
//   - the newest kHoldOffMs are left out, so the first of the boost, before
//     launch is detected and the average frozen, never gets in (the
//     receiver's own smoothing lags the move too).
// Frozen, it is read as at the freeze, so the flight is surveyed against the
// window that ended kHoldOffMs before launch detection.
//
// Fixes are summed into one-second bins, kBins of them in a ring, so the
// window costs the same at 1 Hz and 20 Hz. A bin counts only when all of its
// fixes are inside the window: between kHoldOffMs and kWindowMs old, to the
// second (window() below). Offsets are in metres from the first fix since
// the last restart (north, east, ellipsoidal up), so the sums keep their
// precision.
//
// What a 2-minute window costs: the receiver's slow errors (multipath, the
// ionosphere it leaves) wander over minutes, and fewer minutes average less
// of them out than a long stay on the pad did. That is assumed, not measured
// here.
//
// #1783: a sim's reset never opened it again. A sim's launch froze it like a
// real one, and the only code that cleared the freeze was the pad
// calibration's restart. So after a sim that reached its launch and was
// stopped (or given up), the average stayed frozen until a pad calibration or
// a reboot, and the seed kept handing the raw filter the fixes from before
// the sim with pad_valid set. Carried from the prep table to the rail, the
// survey measured the satellites at the rail against the prep table:
//   - up to about 27 m away, pad_ok held and its corrections pulled the raw
//     filter's position (telemetry, the log, the landing point, the launch
//     point and a Drift-Cast aim point measured from it) toward the prep
//     table by that distance;
//   - further, pad_ok failed (a pad mismatch on the app), nothing was
//     corrected, and the backup ionosphere was lost;
//   - after a sim run before any real fix, the average was frozen empty, and
//     there was no survey until a pad calibration or a reboot.
//
// The same freeze outlived a real flight's landing: a sim Start is accepted
// in LANDED and its reset re-arms the FC, so a second flight in that power
// cycle was surveyed against the first flight's pad.
//
// Now the freeze records whose launch it was, and a sim's reset (its Start,
// its Stop, its give-up: resetFlightStateForSim) acts on it:
//   - a sim's launch: its GNSS is synthetic, another vehicle's, and the
//     average never takes it (takesFixes), so the average holds this pad's
//     real fixes from before the sim and nothing else. It is opened again
//     with them kept, and goes on taking fixes as it would have with no sim;
//   - a launch whose fixes the average was taking: a real flight's, or a rig
//     replay's (the receiver's own fixes, from the replayed sky). The average
//     is that flight's pad, or the scene's, and the board is no longer on it.
//     It restarts empty, as a reboot would: the reset is the sim's equivalent
//     of one (#1176, #435). A replay starts only at boot, so no later replay
//     in the boot could use the scene's pad;
//   - not frozen (a Start, or a Stop before the sim's launch): unchanged.
// A flight restored after an in-flight reboot is frozen as at its launch
// (main.cpp's restore), so a sim's reset after its landing restarts it too.
// With the rolling window a reopened average's fixes from before the sim age
// out as any others do.
//
// Pure so tests_cpp/test_pad_average.cpp can run it.
namespace PadAvg {

// Whose launch froze the average.
enum class Launch : uint8_t {
    None,   // not frozen
    Sim,    // a sim's: its fixes were never taken
    Own,    // one whose fixes it was taking: a real flight's, or a rig replay's
};

// main.cpp's flags, at a fix and at the launch: a rig replay, a sim running,
// and the sim's dry-fire latch (still set through a flown-out sim's held
// LANDED, cleared by the next sim reset).
inline constexpr bool takesFixes(bool replay, bool sim_active, bool sim_latched)
{
    return replay || (!sim_active && !sim_latched);
}
inline constexpr Launch launchKind(bool replay, bool sim_active, bool sim_latched)
{
    return takesFixes(replay, sim_active, sim_latched) ? Launch::Own : Launch::Sim;
}

// The window: fixes between kHoldOffMs and kWindowMs old.
inline constexpr uint32_t kWindowMs  = 120000;   // older fixes are dropped
inline constexpr uint32_t kHoldOffMs = 10000;    // the newest this much are left out
inline constexpr int      kBins      = (int)(kWindowMs / 1000U);   // one a second

// One second's fixes.
struct Bin
{
    uint32_t sec = 0;                  // now_ms / 1000 of its fixes
    uint16_t n = 0;                    // 0: empty
    uint32_t first_ms = 0, last_ms = 0;
    double   sum[3] = {};              // m: north, east, up
    double   sq = 0.0;                 // m^2: the squared offsets, all three axes
};

struct State
{
    bool     frozen = false;              // launched
    Launch   frozen_by = Launch::None;    // whose launch
    uint32_t frozen_ms = 0;               // when: the moment a frozen average is read at
    bool     have_origin = false;
    double   lat0 = 0.0, lon0 = 0.0, h0 = 0.0;   // rad, rad, m: the first fix since the restart
    Bin      bin[kBins];
};

inline constexpr double kRadiusM = 6378137.0;   // metres per radian; the same both ways

// At a sim's reset, an average a flight of its own froze: empty, as at a reboot.
inline void restart(State& a) { a = State{}; }

// One fix, its height above the ellipsoid. Refused while frozen.
inline void add(State& a, double lat_rad, double lon_rad, double h_ell_m, uint32_t now_ms)
{
    if (a.frozen) return;
    if (!a.have_origin)
    {
        a.lat0 = lat_rad;
        a.lon0 = lon_rad;
        a.h0 = h_ell_m;
        a.have_origin = true;
    }
    const double d[3] = {(lat_rad - a.lat0) * kRadiusM,
                         (lon_rad - a.lon0) * kRadiusM * cos(a.lat0),
                         h_ell_m - a.h0};
    const uint32_t sec = now_ms / 1000U;
    Bin& b = a.bin[sec % (uint32_t)kBins];
    if (b.n == 0 || b.sec != sec)
    {
        b = Bin{};   // a bin kBins seconds old, or never used
        b.sec = sec;
        b.first_ms = now_ms;
    }
    if (b.n == UINT16_MAX) return;   // a second this full is no receiver's
    for (int i = 0; i < 3; i++)
    {
        b.sum[i] += d[i];
        b.sq += d[i] * d[i];
    }
    b.n++;
    b.last_ms = now_ms;
}

// One receiver fix, its height as the receiver gives it, with the receiver's
// geoid separation and whether it is known (gnss_geoid_policy.h: the
// mosaic-G5's own, 0 for the PX1105R and the GNSS board, #1790). A fix whose
// separation is not known is dropped: its height cannot be put on the
// ellipsoid. True when taken.
inline bool addFix(State& a, double lat_rad, double lon_rad, double alt_m, bool sep_known, float sep_m,
                   uint32_t now_ms)
{
    if (a.frozen || !sep_known) return false;
    add(a, lat_rad, lon_rad, alt_m + (double)sep_m, now_ms);
    return true;
}

// The window as read at now_ms (at the freeze, once frozen).
struct Window
{
    uint32_t n = 0;           // fixes in it
    double   lla[3] = {};     // rad, rad, m above the ellipsoid
    float    scatter_m = 0;   // their scatter about the average, all three axes
    uint32_t span_ms = 0;     // from its first fix to its last
};

// A bin of age k whole seconds (0: the current second) holds fixes from
// (k - 1) s to k + 1 s old, less a millisecond. It counts when all of them
// are inside the window: k from kHoldOffMs / 1000 + 1 to
// kWindowMs / 1000 - 1. False with no fix in it.
inline bool window(const State& a, uint32_t now_ms, Window& w)
{
    w = Window{};
    const uint32_t t = a.frozen ? a.frozen_ms : now_ms;
    const uint32_t now_sec = t / 1000U;
    double sum[3] = {}, sq = 0.0;
    uint32_t first = 0, last = 0;
    for (int k = (int)(kHoldOffMs / 1000U) + 1; k <= kBins - 1; k++)
    {
        if ((uint32_t)k > now_sec) break;   // before the boot
        const uint32_t sec = now_sec - (uint32_t)k;
        const Bin& b = a.bin[sec % (uint32_t)kBins];
        if (b.n == 0 || b.sec != sec) continue;
        for (int i = 0; i < 3; i++) sum[i] += b.sum[i];
        sq += b.sq;
        if (w.n == 0 || b.first_ms < first) first = b.first_ms;
        if (w.n == 0 || b.last_ms > last) last = b.last_ms;
        w.n += b.n;
    }
    if (w.n == 0) return false;
    double mean[3], m2 = 0.0;
    for (int i = 0; i < 3; i++)
    {
        mean[i] = sum[i] / w.n;
        m2 += mean[i] * mean[i];
    }
    const double var = sq / w.n - m2;
    w.lla[0] = a.lat0 + mean[0] / kRadiusM;
    w.lla[1] = a.lon0 + mean[1] / (kRadiusM * cos(a.lat0));
    w.lla[2] = a.h0 + mean[2];
    w.scatter_m = (float)sqrt(var > 0.0 ? var : 0.0);
    w.span_ms = last - first;
    return true;
}

// The average (rad, rad, m above the ellipsoid), the fixes' scatter (m) and
// the time they span, as read at now_ms; false with no fix in the window.
inline bool lla(const State& a, uint32_t now_ms, double out[3], float* scatter_m, uint32_t* span_ms)
{
    Window w;
    if (!window(a, now_ms, w)) return false;
    for (int i = 0; i < 3; i++) out[i] = w.lla[i];
    if (scatter_m) *scatter_m = w.scatter_m;
    if (span_ms) *span_ms = w.span_ms;
    return true;
}

// enterInflight(), and a flight restored after a reboot: the flight's fixes
// stay out from here, and the average is read as at now_ms.
inline void freezeAtLaunch(State& a, Launch by, uint32_t now_ms)
{
    a.frozen = true;
    a.frozen_by = by;
    a.frozen_ms = now_ms;
}

enum class AtSimReset : uint8_t {
    Unchanged,   // not frozen
    Reopened,    // a sim's freeze: open again, its fixes kept (they age out as any do)
    Restarted,   // a real flight's or a rig replay's freeze: empty, as at a reboot
};

// resetFlightStateForSim(): a sim's Start, its Stop or its give-up.
inline AtSimReset simReset(State& a)
{
    if (!a.frozen) return AtSimReset::Unchanged;
    switch (a.frozen_by)
    {
        case Launch::Sim:
            a.frozen = false;
            a.frozen_by = Launch::None;
            a.frozen_ms = 0;
            return AtSimReset::Reopened;
        case Launch::Own:
            restart(a);
            return AtSimReset::Restarted;
        case Launch::None:
        default:
            return AtSimReset::Unchanged;
    }
}

}  // namespace PadAvg
