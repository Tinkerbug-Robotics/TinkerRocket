// RtcmEphemeris.h — RTCM 10403.3 broadcast-ephemeris messages to the receiver's gps_eph_t, and back
//
// With $PAIR436,1 the Beetle's LC86G sends the broadcast ephemeris it decodes,
// one RTCM3 message a second round-robin: 1019 GPS LNAV, 1046 Galileo I/NAV,
// 1042 BeiDou D1 (and 1020/1044 for GLONASS and QZSS, not used here). A
// raw-measurement filter places each satellite from them, so the flight
// computer needs no ephemeris of its own (decoded fields checked against the
// day's broadcast file on the bench: identical, gnss/sim/tinkerrocket_gnss).
//
// A decoded ephemeris keeps its system's own time, as gnss/eph.h expects:
// toe/toc in GPS seconds of week for GPS and Galileo (GST tracks GPS), BeiDou
// time (GPS - 14 s) for BeiDou. Units are SI and radians; field references are
// the RTCM data fields (DFnnn). Pure and host-compilable
// (tests_cpp/test_gnss_raw.cpp).
#ifndef RTCM_EPHEMERIS_H
#define RTCM_EPHEMERIS_H

#include <cstddef>
#include <cstdint>

#include "gnss/eph.h"

namespace gnss_raw
{

// The 12-bit message number at the start of an RTCM3 payload (DF002); 0 if too short.
uint16_t rtcmMessageType(const uint8_t* payload, size_t len);

// A GPS week that RTCM sends modulo 1024 (DF076), made whole by taking the
// one nearest a week known to be close (the receiver's current week, or any
// week within ~9 years of it).
int fullGpsWeek(int week_mod_1024, int near_gps_week);

// Decode one ephemeris payload (the message body, after the 3-byte frame
// header and before the CRC; the caller checks the CRC). True for a complete
// 1019, 1046 or 1042 message; false for anything else, a short payload, or a
// BeiDou GEO (PRN 1-5 and 59-63: D2, which gnss/eph.h does not place).
//
// `week` becomes the message's week as a full GPS week: GPS from the 10-bit
// week and `near_gps_week`, Galileo GST week + 1024, BeiDou BDT week + 1356.
// It is taken as the week of transmission, not of toe (#1792): near the week
// turn the two can differ by one, and RawGnssMeasStage checks it so
// (eph_week_check.h).
// `health` is 0 for usable: GPS the 6-bit SV health, Galileo the E1-B signal
// health and data validity ((HS << 1) | DVS), BeiDou SatH1. `tgd` is the
// group delay for the signal the LC86G tracks: GPS TGD, Galileo BGD(E1,E5b)
// (the I/NAV clock's), BeiDou TGD1 (B1I). `tgd5` (with `has_tgd5`) is the L5
// band pilot's, for a range on that band (gnss/eph.h gps_eph_gd5): Galileo's
// BGD(E1,E5a), and a 1042's second delay. That field is TGD2 (B2I's) from a
// D1 sender and T_GDB2ap (the B2a pilot's) from the gnss-sdr-dev board, whose
// 1042s carry B-CNAV1 sets; only that board's profile fuses a BeiDou L5 band
// range, so only its meaning is used. Either field at 0 is read as none, the
// board's rule for a set without the delay or one past the field (a 1042's
// ends at 51.1 ns, B-CNAV1's at 119 ns).
bool decodeEphemeris(const uint8_t* payload, size_t len, int near_gps_week, gps_eph_t& out);

// The gnss-sdr-dev board's B1C ephemerides are B-CNAV1 sets, whose orbit has
// two terms RTCM 1042 (made for D1's) has no field for: the semi-major axis's
// rate (Adot) and the mean motion difference's (delta-n dot). The board sends
// them right behind each BeiDou 1042 in its own message, 4001 sub-type 9
// (the gnss repo's RTCM_TR_BDS_RATES, receiver/core/nav/rtcm_msm.c): 112
// bits, MSB first -- 12 message number, 4 sub-type, 6 PRN, 13 BDT week and 17
// toe (8 s) as the 1042 carries them, 8 IODE (the 1042's AODE is its low 5
// bits), 25 Adot (signed, 2^-21 m/s), 23 delta-n dot (signed, pi 2^-57
// rad/s^2), 4 reserved. Since 2026-12-21 the frame is 128 bits: the first of
// those 4 says the set has its B2a pilot's group delay, T_GDB2ap, and 12 bits
// (signed, 2^-34 s) and 4 reserved follow -- B-CNAV1's own width, where the
// 1042's field stops at 51.1 ns (C12's is about 57 ns). The 112-bit frame
// still reads, as one without the delay. EphemerisStore::addBdsRates pairs
// them with their ephemeris.
constexpr uint16_t kTrMessageNumber = 4001;   // TinkerRocket's message (SdrRtcm.h kTrMessage)
constexpr uint8_t  kTrBdsRates      = 9;      // its sub-type
struct BdsRates
{
    int    prn = 0;
    int    week = 0;            // full GPS week (BDT week + 1356), as decodeEphemeris gives a 1042's
    double toe = 0.0;           // s of BDT week
    int    iode = 0;            // B-CNAV1's IODE, 8 bits
    double adot = 0.0;          // m/s
    double delta_n_dot = 0.0;   // rad/s^2
    bool   has_tgd5 = false;    // tgd5 is the set's T_GDB2ap (the 128-bit frame's)
    double tgd5 = 0.0;          // s
};
// True for a whole 4001 sub-type 9 payload of a BeiDou MEO or IGSO satellite
// (the PRNs decodeEphemeris takes).
bool decodeBdsRates(const uint8_t* payload, size_t len, BdsRates& out);

// The other way, for a receiver that sends no RTCM: the PX1105R's ephemerides
// are its driver's decode of the navigation subframes (SkyTraqNav.h), and the
// flight log's pad context keeps each as the RTCM3 message of its system
// (EphemerisFrames.h, PadEphRelay.h), so one reader serves every receiver's
// log. Writes the payload (no frame header, no CRC) of 1019 for a GPS set,
// 1046 for a Galileo one and 1042 for a BeiDou one, and returns its length:
// 61, 63 or 64 bytes.
//
// Exact or nothing. The three messages carry the subframes' own integers --
// the same widths and units -- so decodeEphemeris gives back, bit for bit,
// every field it fills (near_gps_week within 512 weeks of the set's): the
// orbit, the clock, the group delays of both bands (a Galileo L5-band range
// is fused only by a set that has BGD(E1,E5a), so a replay without it would
// leave out ranges the flight had), the issue, the health and accuracy.
// Returns 0, and writes nothing, for a set that is not valid, has no week, is
// of another system (GLONASS: no 1020 here), is a BeiDou GEO or a B-CNAV1 set
// with its rates (above: 1042 has no field for them), has a field that is not
// a whole number of its message's units or does not fit its bits (a Galileo
// health beyond E1-B's three bits), or does not fit cap.
//
// What a decode does not read back, the message's other fields, are zero:
// 1019's code on L2, L2 P data flag and fit interval; 1046's E5b health and
// validity. A GPS TGD the satellite sent as "not available" is a 0, which
// decodes to the same 0 s.
//
// The week written is the set's own, the toe's (`week`), where a receiver's
// message carries the week it was sent in. The two differ only for a set
// that straddles the week's turn, and RawGnssMeasStage's check takes either
// (eph_week_check.h: the lenient rule only adds readings to the toe's own).
static constexpr size_t kEphemerisPayloadMax = 64;        // 1042, the longest
size_t encodeEphemeris(const gps_eph_t& e, uint8_t* out, size_t cap);

}  // namespace gnss_raw

#endif  // RTCM_EPHEMERIS_H
