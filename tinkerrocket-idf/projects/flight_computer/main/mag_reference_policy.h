#pragma once
// #1788: the magnetometer's reference field is the model's at the pad datum,
// or none.
//
// A navigation filter's start hands it the field the magnetometer should read
// at the pad (#1304), the model's at the pad datum. A degraded start before
// any usable fix (no receiver, one that failed its bring-up, or none usable in
// time) has no pad datum, and the datum's zeros put the model at 0 N 0 E:
// 31.8 uT, -30.2 deg of dip. That passes the filters' 20-70 uT check, so it
// replaced GpsInsEKF's legacy 15-80 uT window and became the raw filter's
// size and dip, and at a mid-latitude site (46-58 uT, a dip of 60-67 deg,
// downward in the north) every sample of a calibrated magnetometer was
// refused, its heading unused for the session, and the pad card's Mag amber.
//
// The rule: the model's field at the pad datum when there is one; otherwise
// zeros, which both filters take as no reference (setMagReference's 20-70 uT
// check). A datum at exactly 0 N 0 E is the zeros, not a place: a restored
// flight that had no datum restores have_ref_pos with them. GpsInsEKF then keeps its legacy window, and the raw filter's seed
// carries no size or dip (it takes the same window, RawGnssShadow's
// mag_legacy_min_ut / max). With no reference both take a heading only from a
// calibrated magnetometer (setMagCalibration, #1590). Always handed on, so the
// zeros also clear a reference an earlier start set (a sim's site). Host-tested in
// tests_cpp/test_mag_reference_policy.cpp.

#include <TR_GeoMag.h>

namespace MagReference {

// The field (NED, uT) for setMagReference(). decimal_year as the declination's.
inline void atPad(bool have_pad_datum, double lat_rad, double lon_rad, double alt_m, double decimal_year,
                  float ned_uT[3])
{
    ned_uT[0] = ned_uT[1] = ned_uT[2] = 0.0f;
    if (have_pad_datum && !(lat_rad == 0.0 && lon_rad == 0.0))
        TR_GeoMag::fieldNED_uT(lat_rad, lon_rad, alt_m, decimal_year, ned_uT);
}

}  // namespace MagReference
