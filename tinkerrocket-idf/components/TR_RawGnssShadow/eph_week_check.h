#pragma once
// #1792: whether an ephemeris is the receiver's today, its week counted.
//
// The ephemeris store places a satellite by second of week alone, so a copy a
// whole number of weeks old (a receiver's stored copy, sent at its start) is
// taken as today's. RawGnssMeasStage::addEphemeris, the drivers' path, has
// refused one whose toe is more than max_s from the receiver's time since
// #1645 (#1626's review); the RTCM path (onEphemeris: the GNSS board, the
// LC86G) filed it.
//
// The week differs by path. The drivers' decodes give the toe's own week
// (SkyTraqNav's handover rule, the mosaic's WNt_oe). RTCM's DF076, DF289 and
// DF489 are taken as the week of transmission, and RTCM carries no transmit
// time to tell the toe's week by. So with transmit_week:
//   - a GPS set is sent up to 2 h before its toe: one sent late on Saturday
//     for a toe early on Sunday carries the week before the toe's. A GPS toe
//     in a week's first kGpsLeadS is tried in the next week too, at most
//     kGpsLeadS ahead of the receiver;
//   - a Galileo or BeiDou set is sent after its toe (a Galileo batch about
//     11 min after, a BeiDou set 18 s; each until the next): one with a toe
//     late on Saturday, sent after the turn, carries the week after the toe's.
//     Such a toe in a week's last kLagS is tried in the week before too.
// What this lets through: a GPS copy exactly a week old whose toe is in a
// week's first 2 h, from 2 h before that toe to 4 h after it. And, by any
// rule that takes RTCM's week as given, a Galileo or BeiDou copy sent just
// after a turn with a toe in the hour before it, a week later. Both are hours
// around the week turn.
//
// Pure: host-tested in tests_cpp/test_eph_week_check.cpp, and through the
// stage in test_raw_gnss_stage_v9.cpp.

#include <cmath>

#include "gnss/eph.h"     // gps_eph_t, BDT_MINUS_GPST
#include "gnss/types.h"   // GNSS_SYS_*

namespace EphWeek {

constexpr double kWeekS = 604800.0;
constexpr double kGpsLeadS = 7200.0;   // a GPS set's toe, at most this after it is sent
constexpr double kLagS = 3600.0;       // a Galileo or BeiDou set's toe, this before it is sent at the turn

// How far e's toe is from the receiver's GPS week and time of week, in
// seconds, its week counted: the nearest of the readings its week allows.
// 0 where e's week is not known (<= 0): nothing to check by.
inline double offsetS(const gps_eph_t& e, int rx_week, double rx_tow_s, bool transmit_week)
{
    if (e.week <= 0)
        return 0.0;
    // BeiDou's toe is in BeiDou time, 14 s behind GPS
    const double toe_gps = e.toe - (e.sys == GNSS_SYS_BDS ? BDT_MINUS_GPST : 0.0);
    const double d = (e.week - rx_week) * kWeekS + (toe_gps - rx_tow_s);
    double best = std::fabs(d);
    if (!transmit_week)
        return best;
    if (e.sys == GNSS_SYS_GPS && toe_gps <= kGpsLeadS && d + kWeekS <= kGpsLeadS)
        best = std::fmin(best, std::fabs(d + kWeekS));   // sent the week before its toe
    if ((e.sys == GNSS_SYS_GAL || e.sys == GNSS_SYS_BDS) && toe_gps >= kWeekS - kLagS)
        best = std::fmin(best, std::fabs(d - kWeekS));   // sent the week after its toe
    return best;
}

// e's toe within max_s of the receiver's time. True where e's week is not
// known.
inline bool nearReceiver(const gps_eph_t& e, int rx_week, double rx_tow_s, double max_s, bool transmit_week)
{
    return offsetS(e, rx_week, rx_tow_s, transmit_week) <= max_s;
}

}  // namespace EphWeek
