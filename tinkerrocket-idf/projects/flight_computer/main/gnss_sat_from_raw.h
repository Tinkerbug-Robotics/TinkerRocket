// gnss_sat_from_raw.h -- the per-satellite record (GNSSSatData, GNSS_SAT_MSG)
// for a receiver that gives raw epochs: the PX1105R, the mosaic-G5 and the
// gnss-sdr-dev board. Pure logic, no ESP-IDF, host-tested
// (tests_cpp/test_gnss_sat_from_raw.cpp).
//
// A u-blox fills the record from its own NAV-SAT at every epoch and the LC86G
// from GSV (RocketComputerTypes.h, gnssSatSelect). These three have no such
// table to hand on, but every raw epoch lists each signal's C/N0, and the
// measurements the raw stage builds from it place each satellite it has an
// ephemeris for. The flight computer turns one epoch a second into a record
// while the rocket is on the ground (rawGnssMeasTask; not in flight, as the
// pad calibration's 0xD0 status), for the app's GNSS page: the out computer
// forwards it behind 0xD3. Never in flight, so it costs the guided-coast I2S
// budget nothing; these receivers' raw frames are logged in flight already.
//
// One record per band, one entry per satellite in it: build() with
// gnss_raw::kBandL1 makes GNSS_SAT_MSG, with kBandL5 GNSS_SAT_L5_MSG (the
// PX1105R and the mosaic-G5 track both), so the page shows the bands apart.
// A band's record is made from the epoch's signals of that band, measured or
// not: the gnss-sdr-dev board's L5-band ones come with a C/N0 alone
// (SdrRawEpoch.h), and are placed by their satellite's L1-band measurement.
//  - C/N0: its signal's in that band;
//  - elevation and azimuth: seen from the receiver the measurements were
//    built at, where the stage built one for the satellite (it has the
//    ephemeris) and has a receiver position; GNSS_SAT_ELEV_UNKNOWN and
//    GNSS_SAT_AZIM_UNKNOWN otherwise. Geocentric up, as the console's pad
//    correction line: within a few tenths of a degree of the geodetic one;
//  - flags: GNSS_SAT_F_EPH where a measurement was built for it. Nothing else
//    is known: these receivers do not say which satellites their own fix
//    used, and the raw filter's choice is its own.
#pragma once

#include <math.h>
#include <stdint.h>

#include <RocketComputerTypes.h>
#include <gnss/types.h>
#include "RawMeas.h"

namespace gnss_sat_raw
{

// The UBX gnssId GNSSSatBlock carries, for a gnss_sys_t; 255 for none.
constexpr uint8_t ubxGnssId(uint8_t sys)
{
    return sys == GNSS_SYS_GPS ? 0
         : sys == GNSS_SYS_GAL ? 2
         : sys == GNSS_SYS_BDS ? 3
         : sys == GNSS_SYS_QZS ? 5
         : sys == GNSS_SYS_GLO ? 6
         : 255;
}

// The UBX svId: the PRN, but QZSS as 1-10 where its PRN is 193-202.
constexpr uint8_t ubxSvId(uint8_t sys, uint8_t prn)
{
    return (sys == GNSS_SYS_QZS && prn >= 193) ? (uint8_t)(prn - 192) : prn;
}

// A satellite at `sat` seen from a receiver at `r` (both ECEF, m): elevation
// in whole degrees and azimuth in 2-degree steps, as GNSSSatBlock holds them.
// False (and nothing set) for a receiver at the Earth's centre or on its
// axis, which has no up or no east.
inline bool elevAzim(const double r[3], const double sat[3], int8_t& elev_deg, uint8_t& azim_2deg)
{
    const double rn = sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
    const double rh = sqrt(r[0] * r[0] + r[1] * r[1]);
    if (rn < 1.0 || rh < 1.0) return false;
    const double up[3] = {r[0] / rn, r[1] / rn, r[2] / rn};
    const double ea[3] = {-r[1] / rh, r[0] / rh, 0.0};
    const double no[3] = {up[1] * ea[2] - up[2] * ea[1], up[2] * ea[0] - up[0] * ea[2],
                          up[0] * ea[1] - up[1] * ea[0]};
    double dd = 0.0, de = 0.0, dn = 0.0, du = 0.0;
    for (int a = 0; a < 3; a++)
    {
        const double d = sat[a] - r[a];
        dd += d * d;
        de += d * ea[a];
        dn += d * no[a];
        du += d * up[a];
    }
    if (dd <= 0.0) return false;
    const double el = asin(du / sqrt(dd)) * 180.0 / M_PI;
    double az = atan2(de, dn) * 180.0 / M_PI;
    if (az < 0.0) az += 360.0;
    long e = lround(el);
    if (e > 90) e = 90;
    if (e < -90) e = -90;
    long a2 = lround(az / 2.0);
    if (a2 >= 180) a2 -= 180;   // 359.5 deg rounds to 360: north again
    elev_deg  = (int8_t)e;
    azim_2deg = (uint8_t)a2;
    return true;
}

// The candidates build() gathers before gnssSatSelect: a satellite each,
// ~290 B, so the caller keeps it off a small task stack.
using Scratch = GNSSSatBlock[gnss_raw::RawEpoch::kMaxObs];

// One epoch's record of one band (gnss_raw::kBandL1 or kBandL5). `meas`
// (n_meas of them) are the measurements the stage built from it, at receiver
// `r` (ECEF, m; all zero: none); nullptr / 0 where it built none (the filter
// held, no slot free, no ephemeris yet). Sets out.time_us, out.itow_ms and
// every entry; gnssSatSelect keeps the tracked first if there are more than
// GNSS_SAT_MAX_BLOCKS. A band the epoch has no signal in makes a record with
// no entries (num_svs 0).
inline void build(const gnss_raw::RawEpoch& ep, const gnss_raw::RawMeas* meas, int n_meas,
                  const double r[3], uint32_t time_us, uint8_t band, Scratch& all, GNSSSatData& out)
{
    uint8_t n = 0;
    const bool have_r = r != nullptr && (r[0] != 0.0 || r[1] != 0.0 || r[2] != 0.0);
    const int obs_n = ep.n < 0 ? 0 : (ep.n > gnss_raw::RawEpoch::kMaxObs ? gnss_raw::RawEpoch::kMaxObs : ep.n);
    for (int i = 0; i < obs_n; i++)
    {
        const gnss_raw::RawObs& o = ep.obs[i];
        if (o.band != band) continue;
        const uint8_t gid = ubxGnssId(o.sys);
        if (gid == 255) continue;
        const uint8_t sv = ubxSvId(o.sys, o.prn);
        float c = o.cn0_dbhz;
        const uint8_t cno = (c > 0.0f) ? (uint8_t)(c >= 255.0f ? 255 : lroundf(c)) : 0;
        // The satellite's entry, if another signal of it in this band came first
        int at = -1;
        for (int k = 0; k < n; k++)
            if (all[k].gnss_id == gid && all[k].sv_id == sv) { at = k; break; }
        if (at < 0)
        {
            if (n >= gnss_raw::RawEpoch::kMaxObs) continue;
            at = n++;
            all[at].gnss_id   = gid;
            all[at].sv_id     = sv;
            all[at].cno_dbhz  = cno;
            all[at].elev_deg  = GNSS_SAT_ELEV_UNKNOWN;
            all[at].azim_2deg = GNSS_SAT_AZIM_UNKNOWN;
            all[at].flags     = 0;
        }
        else if (cno > all[at].cno_dbhz)
        {
            all[at].cno_dbhz = cno;   // two in one band (BeiDou's B1I and B1C): the stronger
        }
    }
    // Where the stage built a measurement: the ephemeris is there, and so is
    // the satellite's place
    for (int m = 0; meas != nullptr && m < n_meas; m++)
    {
        const uint8_t gid = ubxGnssId(meas[m].sys);
        const uint8_t sv  = ubxSvId(meas[m].sys, meas[m].prn);
        for (int k = 0; k < n; k++)
        {
            if (all[k].gnss_id != gid || all[k].sv_id != sv) continue;
            all[k].flags |= GNSS_SAT_F_EPH;
            if (have_r && all[k].elev_deg == GNSS_SAT_ELEV_UNKNOWN)
                (void)elevAzim(r, meas[m].sat_pos, all[k].elev_deg, all[k].azim_2deg);
            break;
        }
    }
    gnssSatSelect(all, n, out);
    out.time_us = time_us;
    const double tow_ms = ep.tow_s * 1000.0;
    out.itow_ms = (tow_ms > 0.0 && tow_ms < 4294967295.0) ? (uint32_t)llround(tow_ms) : 0;
}

// Once a second, and only on the ground.
struct Pacer
{
    uint32_t last_ms = 0;
    bool     sent = false;

    bool due(uint32_t now_ms, bool on_ground)
    {
        if (!on_ground) return false;
        if (sent && now_ms - last_ms < GNSS_SAT_APP_PERIOD_MS) return false;
        last_ms = now_ms;
        sent = true;
        return true;
    }
};

}  // namespace gnss_sat_raw
