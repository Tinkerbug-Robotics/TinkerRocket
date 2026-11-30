#pragma once

#include <math.h>
#include <stdint.h>

// The pad average (#1600 phase 5): the receiver's fixes from the pad
// calibration (or the boot) until launch, ellipsoidal, the reference the
// raw-GNSS filter's pad survey measures each satellite against (the backup
// ionosphere, PadSurvey.h). main.cpp feeds it the fixes that pass the
// launch-site average's gate, where the receiver's geoid separation is known
// (addFix; the mosaic-G5, the PX1105R and the GNSS board since #1790), and
// freezes it at launch so the flight's fixes stay out.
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
// A pad calibration still restarts it, frozen or not.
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

// In metres from its first fix (north, east, ellipsoidal up), so the sums
// keep their precision over hours on the pad.
struct State
{
    bool     frozen = false;              // launched
    Launch   frozen_by = Launch::None;    // whose launch
    uint32_t n = 0;
    uint32_t first_ms = 0, last_ms = 0;
    double   lat0 = 0.0, lon0 = 0.0, h0 = 0.0;   // rad, rad, m
    double   sum[3] = {}, sq[3] = {};
};

inline constexpr double kRadiusM = 6378137.0;   // metres per radian; the same both ways

// The pad calibration, and at a sim's reset an average a flight of its own froze.
inline void restart(State& a) { a = State{}; }

// One fix, its height above the ellipsoid. Refused while frozen.
inline void add(State& a, double lat_rad, double lon_rad, double h_ell_m, uint32_t now_ms)
{
    if (a.frozen) return;
    if (a.n == 0)
    {
        a.lat0 = lat_rad;
        a.lon0 = lon_rad;
        a.h0 = h_ell_m;
        a.first_ms = now_ms;
    }
    const double d[3] = {(lat_rad - a.lat0) * kRadiusM,
                         (lon_rad - a.lon0) * kRadiusM * cos(a.lat0),
                         h_ell_m - a.h0};
    for (int i = 0; i < 3; i++)
    {
        a.sum[i] += d[i];
        a.sq[i] += d[i] * d[i];
    }
    a.n++;
    a.last_ms = now_ms;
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

// The average (rad, rad, m above the ellipsoid), the fixes' scatter (m) and
// the time they span; false with no fix.
inline bool lla(const State& a, double out[3], float* scatter_m, uint32_t* span_ms)
{
    if (a.n == 0) return false;
    double mean[3], var = 0.0;
    for (int i = 0; i < 3; i++)
    {
        mean[i] = a.sum[i] / a.n;
        var += a.sq[i] / a.n - mean[i] * mean[i];
    }
    out[0] = a.lat0 + mean[0] / kRadiusM;
    out[1] = a.lon0 + mean[1] / (kRadiusM * cos(a.lat0));
    out[2] = a.h0 + mean[2];
    if (scatter_m) *scatter_m = (float)sqrt(var > 0.0 ? var : 0.0);
    if (span_ms) *span_ms = a.last_ms - a.first_ms;
    return true;
}

// enterInflight(), and a flight restored after a reboot: the flight's fixes
// stay out from here.
inline void freezeAtLaunch(State& a, Launch by)
{
    a.frozen = true;
    a.frozen_by = by;
}

enum class AtSimReset : uint8_t {
    Unchanged,   // not frozen
    Reopened,    // a sim's freeze: open again, its fixes kept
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
