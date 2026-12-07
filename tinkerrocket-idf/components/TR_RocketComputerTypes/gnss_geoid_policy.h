#pragma once

#include <stdint.h>

#include "RocketComputerTypes.h"   // GNSS_TYPE_*

// #1790: the geoid separation that puts a receiver's fix height on the WGS84
// ellipsoid, and whether it is known.
//
// The FC's pad average (flight_computer/main/pad_average.h) holds ellipsoidal
// heights: it is the reference the raw-GNSS filter's pad survey measures each
// satellite against, and the raw filter works on the ellipsoid. The FC adds
// the receiver's separation to each fix's height, and drops a fix whose
// receiver gives none: a height it cannot place.
//
// The PX1105R (the SkyTraq PX100) and the gnss-sdr-dev board give heights
// that are on the ellipsoid already. Both drivers turn the receiver's ECEF fix
// into latitude, longitude and ellipsoidal height, and neither receiver sends
// a geoid. Their drivers said "no separation", so the pad average dropped
// every fix from them:
//   - it never filled, and the raw filter's seed never set pad_valid;
//   - the survey never ran: no backup ionosphere, and no check of the
//     receiver's pad position against its raw measurements (pad mismatch);
//   - the app's pad card never showed a pad average.
// That is every image that navigates on them: the Beetle V2's, the V10
// board's one image (TR_GNSS_AUTO_RAW) with a PX1105R carrier or the GNSS
// board, its PX1105R and GNSS-board images, and the V9's PX1105R image. Their
// separation is 0, and it is known.
//
// By receiver:
//   - the mosaic-G5: its fix height (PVTGeodetic) is above the geoid, and it
//     reports the undulation beside it: known once it has, and its value;
//   - the PX1105R and the gnss-sdr-dev board: 0, always known;
//   - the u-blox, the LC86G and none: not known. None of them has a pad
//     survey here: the u-blox flies GpsInsEKF, and the LC86G's board (the
//     Beetle V1) is retired.
//
// Pure so tests_cpp/test_gnss_geoid_policy.cpp can run it.
namespace gnss_geoid {

// What a receiver's fix height is measured from.
enum class Height : uint8_t {
    Unknown,     // no separation to give
    Geoid,       // the receiver reports its separation beside it
    Ellipsoid,   // on the ellipsoid already: the separation is 0
};

constexpr Height heightOf(uint8_t gnss_type)
{
    return gnss_type == GNSS_TYPE_MOSAIC ? Height::Geoid
         : (gnss_type == GNSS_TYPE_PX1105R || gnss_type == GNSS_TYPE_SDR) ? Height::Ellipsoid
         : Height::Unknown;
}

// The separation (m) for a receiver of `gnss_type`, given what its driver has
// reported of its own (only the mosaic-G5 reports one): true when it is known.
inline bool separationM(uint8_t gnss_type, bool reported, float reported_m, float& sep_m)
{
    switch (heightOf(gnss_type))
    {
        case Height::Ellipsoid:
            sep_m = 0.0f;
            return true;
        case Height::Geoid:
            sep_m = reported ? reported_m : 0.0f;
            return reported;
        case Height::Unknown:
        default:
            sep_m = 0.0f;
            return false;
    }
}

}  // namespace gnss_geoid
