// pad_datum_floor.h -- when the pad datum may back the GNSS main-deploy
// backstop (#834 item 4), on every receiver.  Pure logic, no ESP-IDF,
// host-tested (tests_cpp/test_pad_datum_floor.cpp).
//
// The backstop fires the main on the receiver's height above the pad datum
// (the mean of the pad fixes that pass the init gate, frozen at launch or 2
// minutes after its first fix; its height the receiver's own, ref_rx_alt_m,
// below).  A datum averaged from a short pad
// dwell has been measured 132 m off, past the gate's 25 m margin (where and on
// which receiver was not recorded), so the backstop waits for a floor of 300
// fixes.  When it was set (2026-08) the u-blox was taken to fix at about 10 Hz,
// which makes 300 fixes about 30 s of pad fixes; the u-blox measured 18 Hz days
// later, so the floor has meant 15-16.5 s on the u-blox, mosaic-G5 and PX1105R
// (18-20 Hz).
//
// The gnss-sdr-dev board's own fix (4001 sub-type 2), which the datum is
// sampled on, comes once a second in the measurements mode it flies in
// (measured 2026-11-21 on the V10 board: 79 fixes in 80 s, median 1003 ms
// apart).  300 of them would take 5 minutes, and the datum freezes 2 minutes
// after its first, at about 121, so on the GNSS board's image and on the one
// image with the board the backstop never armed (every snapshot of that flight
// recorded the datum as not converged).
//
// A datum's protection against a short dwell is the time its fixes cover: an
// early fix's error is diluted over the span averaged, and fixes many times a
// second are not that many more independent samples of the receiver's slowly
// varying error.  So a receiver that fixes once a second needs 30 fixes
// spanning 30 s: the dwell the 300-fix floor meant at the assumed 10 Hz, about
// twice the span the 18-20 Hz receivers need, and a quarter of what its
// 2-minute datum gets.  This is reasoned, not measured on a cold start: the
// 2026-11-21 recording of the board starts with its receiver settled (its
// 30 s means were within 0.84 m of its 280 s mean on the pad).
//
// Every other receiver keeps the 300-fix floor exactly: the second clause
// applies only where main.cpp says the fix comes once a second (its
// gnssFixOnceASecond(), the same test the GPS voter's freshness and the ascent
// gate's fix gap use), and it needs the span measured, so a receiver called
// once a second that fixes faster is never let in sooner than 30 s (at 10 Hz
// or more the 300 fixes come first, as before).
//
// The backstop's own height datum.  Where the raw-GNSS filter navigates, the
// pad datum is the filter's own position once its raw epochs lead (#1600: the
// filter's heights above the pad need it), but the backstop subtracts the
// datum from the RECEIVER's fix height, so any height between the two solutions
// went straight into the backstop's height above the pad.  Measured on the
// 2026-11-21 flight (V10 board + GNSS board): the board's pad fix -0.33 m, the
// datum 10.64 m; in the descent the backstop's height read 7.3 m under the
// barometer's (sd 3.5 m, 58 fixes), 3.7 m over it from the receiver's own pad
// height.  So main.cpp keeps the receiver's own height averaged over the same
// pad fixes as the datum (ref_rx_alt_m: the same count, span and freeze), and
// the backstop measures from that, as does GnssAscentGate (whose pad offset
// absorbs a split, but which a restore starts over with none).  Where the
// datum is the receiver's own
// (every other image, and the raw images until their filter leads) it is the
// same sum of the same heights, so ref_alt_m to the bit.  A reboot keeps it in
// the snapshot's ref_datum_converged byte (snapshotByte below).
#pragma once

#include <cmath>
#include <cstdint>

namespace pad_datum_floor
{

struct Floor
{
    uint32_t min_fixes;                  // any receiver (config::MAIN_DEPLOY_REF_MIN_FIXES)
    uint32_t once_a_second_min_fixes;    // a receiver that fixes once a second: this many
    uint32_t once_a_second_min_span_ms;  // spanning at least this long, first fix to latest
};

// The time the datum's fixes cover, its first to its latest (uint32_t ms, so a
// wrap of the millisecond clock between them still reads right); 0 with fewer
// than two, whatever the times say.
inline uint32_t spanMs(uint32_t fixes, uint32_t first_ms, uint32_t last_ms)
{
    return fixes >= 2u ? static_cast<uint32_t>(last_ms - first_ms) : 0u;
}

// Whether a datum of `fixes` fixes covering span_ms may back the backstop.
// The snapshot records it (ref_datum_converged), and a restore re-seeds the
// count to min_fixes from it, which passes on every receiver.
inline bool converged(uint32_t fixes, uint32_t span_ms, bool fix_once_a_second, const Floor& f)
{
    if (fixes >= f.min_fixes) return true;
    return fix_once_a_second && fixes >= f.once_a_second_min_fixes && span_ms >= f.once_a_second_min_span_ms;
}

// The snapshot's ref_datum_converged byte (FlightSnapshotData, no spare room
// and no VERSION bump): bit 0 whether the datum may back the backstop, as
// every writer has set it; bits 1-7 the backstop's height datum less ref_alt_m
// (ref_rx_alt_m - ref_alt_m), signed, in whole meters, -64..+63 (rounded, at
// most 0.5 m off, against the backstop's 25 m margin; both heights are in the
// receiver's frame, so the split is the two solutions', no geoid).  Every
// older writer left those bits 0: a restore then measures from ref_alt_m, as
// it always has.  A converged datum whose split will not fit, or is not a
// number, is recorded as not converged: after a reboot the backstop stays off
// rather than measure from a height it cannot place.
static constexpr int kSplitMinM = -64;
static constexpr int kSplitMaxM = 63;

inline uint8_t snapshotByte(bool datum_converged, double rx_minus_datum_m)
{
    if (!datum_converged || !std::isfinite(rx_minus_datum_m)) return 0u;
    const double m = std::round(rx_minus_datum_m);
    if (m < kSplitMinM || m > kSplitMaxM) return 0u;
    const int steps = static_cast<int>(m);
    return static_cast<uint8_t>(1u | ((static_cast<unsigned>(steps) & 0x7Fu) << 1));
}

inline bool snapshotConverged(uint8_t b) { return (b & 1u) != 0u; }

// The split the byte carries, m (0 when bit 0 is clear: nothing to place)
inline double snapshotSplitM(uint8_t b)
{
    if (!snapshotConverged(b)) return 0.0;
    int steps = static_cast<int>((b >> 1) & 0x7Fu);
    if (steps & 0x40) steps -= 0x80;
    return static_cast<double>(steps);
}

}  // namespace pad_datum_floor
