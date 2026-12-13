// gnss_track_policy.h -- what the receiver tracks, fix or no fix, for
// FC_STATUS_MSG v5 (gnss_tracked, gnss_cn0_max) and the apps' "gt".  Pure
// logic, no ESP-IDF, host-tested (tests_cpp/test_gnss_tracking.cpp).
//
// The fix record's num_sats is the satellites in the fix: 0 until the first
// fix.  On 2026-12-12 a PX100 on a new antenna tracked 4 signals growing to 11
// (7 satellites), the strongest at 42 dB-Hz, through a 26 s log that ended
// 73 s after boot with no fix yet, and the apps showed 0 satellites all
// through it: a receiver that hears and one that hears nothing read the same.
// The count of satellites tracked and the strongest signal tell them apart.
//
// Two sources, by receiver:
//  - the PX1105R and PX100: the driver's own word, from the channel list the
//    receiver sends once a second with or without a fix (its 0xE7,
//    TR_GNSSReceiverPX1105R_Serial::tracking);
//  - a u-blox: the per-satellite table the flight loop already takes for the
//    log every epoch (its NAV-SAT as GNSSSatData, GNSS_SAT_MSG), summed here.
// The mosaic-G5 and the gnss-sdr-dev board have neither: GNSS_TRACK_UNKNOWN,
// and the apps show what they showed before.  (Each of their signals' C/N0 is
// in their logged frames and, on an image with the raw-GNSS filter, in the
// raw epochs built for it; nothing here sums those.)
// No receiver is asked for anything it does not already send.
#pragma once

#include <cstdint>

#include <RocketComputerTypes.h>

namespace gnss_track
{

// The last per-satellite table's word and when the flight loop took it.  A
// table older than kStaleUs says nothing about now (the receiver went quiet,
// or a sim took the stream): unknown, as the PX1105R driver's own word after
// kTrackStaleMs.
struct SatTable
{
    static constexpr int64_t kStaleUs = 3'000'000;

    uint16_t word  = GNSS_TRACK_UNKNOWN;
    int64_t  at_us = 0;

    void note(const GNSSSatData& sat, int64_t now_us)
    {
        word  = gnssSatTrackWord(sat);
        at_us = now_us;
    }

    uint16_t now(int64_t now_us) const
    {
        return (gnssTrackKnown(word) && now_us - at_us <= kStaleUs) ? word : GNSS_TRACK_UNKNOWN;
    }
};

// The status record's word: the driver's own where it has one, the table's
// otherwise.  A receiver has one source or the other, never both.
inline uint16_t pick(uint16_t driver_word, uint16_t table_word)
{
    return gnssTrackKnown(driver_word) ? driver_word : table_word;
}

}  // namespace gnss_track
