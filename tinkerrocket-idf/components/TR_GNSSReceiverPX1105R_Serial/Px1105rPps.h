// Px1105rPps.h — the PX100's 1PPS on the Beetle V2: how far behind GPS time the arrival line sits, measured each second (pure, header-only, host-tested)
//
// #1771. The PX1105R driver places each 0xE5 on the MCU clock by when its
// frame's first byte arrived (lc86::GnssTimeSync, the arrival line;
// Px1105rRawEpoch.h). That line sits late by the receiver's own delay from an
// epoch to the start of its 0xE5, which nothing else measures: every epoch and
// fix was placed that much late. On the Beetle V2 the PX100's 1PPS (U5 pin 31)
// reaches the flight computer (GPIO47, board_m2.h), and each pulse's rising
// edge is taken to mark a whole GPS second once the receiver has a fix. That
// is SkyTraq's description of the pulse, ASSUMED, not measured on this board:
// the driver never sets or reads the receiver's 1PPS settings (its cable delay
// is taken as the default 0). The checks below refuse a pulse far from its
// second or one that wanders; a pulse at a steady offset inside the window (a
// cable delay, the falling edge on time, a pulse on the receiver's own clock)
// is NOT told apart and is taken as part of the delay: every epoch would then
// be off by that offset. A scope on the pulse against the UART, once on a
// Beetle V2, is what settles it (#1771's bench check).
//
// At each edge the line, with no latency, says the edge was GPS time g0. The
// second the edge marks is N = round(g0), and N - g0 is how far behind GPS
// time the line sits there: the receiver's delay, with whatever the line's
// envelope carries. An edge is taken only with N - g0 in [kMinS, kMaxS],
// well inside half a second, so the rounding always names its second. kMaxS,
// 0.1 s, is far over any delay a receiver at 20 Hz keeps up with, and well
// under the raw filter's epoch age limit (the profile's max_epoch_age_s,
// 0.3 s) less the epoch's build: a delay over it is refused, and the line
// keeps it (the driver's console line counts those edges as off their
// second). An edge is refused:
//   - with the line not valid or its drift not fitted yet (until then a flat
//     line parts from the MCU clock by its ppm a second, GnssTimeSync.h);
//   - with no fix (before one the pulse need not mark GPS time);
//   - off its second, N - g0 outside [kMinS, kMaxS]: a pulse not aligned to
//     GPS time, or a glitch the driver's spacing check let through.
//
// The delay is the median of the last kWindow edges taken, once kAdoptN are
// in and their middle half lies within kSpreadS of each other:
//   - an edge whose interrupt was held off (a flash write) reads short, and
//     moves the median by nothing;
//   - a run that does not agree (a pulse that wanders against GPS time) is
//     never taken up, and the delay before it is kept;
//   - a change in the line (a restart, a step in the receiver's own delay)
//     is followed within kWindow / 2 + 1 edges if it is under kSpreadS,
//     three quarters of the window if it is larger (the window disagrees and
//     the delay before it is kept until then): meanwhile the tags carry the
//     change, as every tag did before;
//   - once taken up, the delay is kept when the edges stop (a fix lost in the
//     boost): it is the receiver's, and does not go away with the pulse;
//   - each edge is measured against the line as it stood then, and the line
//     refits every second: its wander between refits stays in the tags (up to
//     0.1 ms in the host test's simulated wire), as does a restart's change of
//     the line until five edges have been taken on the new one.
//
// The driver sets the line's latency to it (GnssTimeSync::Config::latency_s;
// PpsLatency::apply), only as the line moves, so every epoch and fix it places
// and every GNSS_CLOCK_MSG it logs carry the same latency: a replay of the
// logged lines places them as the flight did. The receiver profile's
// epoch_latency_s stays 0 (ReceiverProfile.h px1105rProfile), or the raw
// filter would take the delay off a second time.
//
// Host-tested in tests_cpp/test_px1105r_epoch_tag.cpp (the PpsDelay rules,
// and the 1PPS through the simulated wire, the real frame parser and the real
// GnssTimeSync); the driver's use in tests/unit/test_px1105r_pps_wiring.py.
#ifndef PX1105R_PPS_H
#define PX1105R_PPS_H

#include <cmath>
#include <cstdint>

#include "GnssTimeSync.h"

namespace px1105r
{

class PpsDelay
{
public:
    static constexpr int    kWindow  = 8;        // the last edges taken
    static constexpr int    kAdoptN  = 5;        // taken before the delay is used
    static constexpr double kMinS    = -0.002;   // N - g0 this short ...
    static constexpr double kMaxS    = 0.100;    // ... or this long is no edge of its second, s
    static constexpr double kSpreadS = 0.002;    // the window's middle half, within this, s

    enum class Edge : uint8_t
    {
        TAKEN,
        NO_LINE,      // the line not valid, or its drift not fitted
        NO_FIX,       // the receiver has no fix
        OFF_SECOND,   // N - g0 outside [kMinS, kMaxS]
    };

    struct Stats
    {
        uint32_t edges = 0;        // noted
        uint32_t taken = 0;
        uint32_t no_line = 0;
        uint32_t no_fix = 0;
        uint32_t off_second = 0;
        uint32_t unsettled = 0;    // taken with the window's middle half wider than kSpreadS: the delay not moved
        uint32_t updates = 0;      // the delay set from the window
        double   last_s = 0.0;     // N - g0 of the last edge taken
    };

    // One edge: whether the line is valid with its drift fitted, whether the
    // receiver has a fix, and g0, the GPS time the line (no latency) gives
    // the edge's MCU instant.
    Edge note(bool line_ok, bool fix, double g0_s)
    {
        st_.edges++;
        if (!line_ok)
        {
            st_.no_line++;
            return Edge::NO_LINE;
        }
        if (!fix)
        {
            st_.no_fix++;
            return Edge::NO_FIX;
        }
        const double n = std::round(g0_s);
        const double d = n - g0_s;
        if (!(d >= kMinS && d <= kMaxS))
        {
            st_.off_second++;
            return Edge::OFF_SECOND;
        }
        ring_[head_ % kWindow] = d;
        head_++;
        if (n_ < kWindow) n_++;
        st_.taken++;
        st_.last_s = d;
        settle();
        return Edge::TAKEN;
    }

    bool adopted() const { return adopted_; }
    double delayS() const { return adopted_ ? delay_s_ : 0.0; }   // 0 until taken up
    const Stats& stats() const { return st_; }

private:
    void settle()
    {
        const int n = n_ < kWindow ? n_ : kWindow;
        if (n < kAdoptN) return;
        // sorted by insertion: at most kWindow values, and bounds the
        // compiler can see (the ESP32 toolchain's std::sort warns on them)
        double s[kWindow] = {};
        for (int i = 0; i < n; i++)
        {
            const double v = ring_[i];
            int j = i;
            while (j > 0 && s[j - 1] > v)
            {
                s[j] = s[j - 1];
                j--;
            }
            s[j] = v;
        }
        if (s[(3 * n) / 4] - s[n / 4] > kSpreadS)
        {
            st_.unsettled++;
            return;
        }
        delay_s_ = (n % 2 != 0) ? s[n / 2] : 0.5 * (s[n / 2 - 1] + s[n / 2]);
        adopted_ = true;
        st_.updates++;
    }

    double   ring_[kWindow] = {};
    uint32_t head_ = 0;
    int      n_ = 0;
    bool     adopted_ = false;
    double   delay_s_ = 0.0;
    Stats    st_;
};

// The driver's glue: each edge named against the arrival line, and the line's
// latency set to the delay.
class PpsLatency
{
public:
    // One edge at MCU time edge_us; fix: the receiver has a fix now.
    PpsDelay::Edge noteEdge(const lc86::GnssTimeSync& line, bool fix, int64_t edge_us)
    {
        double g0 = 0.0;
        const bool line_ok = line.valid() && line.driftFitted() && lineGpsAt(line, edge_us, g0);
        return delay_.note(line_ok, fix, g0);
    }

    // After a sample: the line's latency set to the delay, if it moved with
    // that sample (line_moved) and the delay is taken up and differs. True
    // when it was set.
    bool apply(lc86::GnssTimeSync& line, bool line_moved)
    {
        if (!line_moved || !delay_.adopted()) return false;
        lc86::GnssTimeSync::Config cfg = line.config();
        if (std::fabs(cfg.latency_s - delay_.delayS()) < 0.5e-6) return false;
        cfg.latency_s = delay_.delayS();
        line.setConfig(cfg);
        applied_++;
        return true;
    }

    // The GPS time the line gives an MCU instant with no latency taken off.
    static bool lineGpsAt(const lc86::GnssTimeSync& line, int64_t mcu_us, double& gps_s)
    {
        const int64_t lat_us = std::llround(line.config().latency_s * 1.0e6);
        return line.gpsAt(mcu_us - lat_us, gps_s);
    }

    const PpsDelay& delay() const { return delay_; }
    uint32_t applied() const { return applied_; }

private:
    PpsDelay delay_;
    uint32_t applied_ = 0;
};

}  // namespace px1105r

#endif  // PX1105R_PPS_H
