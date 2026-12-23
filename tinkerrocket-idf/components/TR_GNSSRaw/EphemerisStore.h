// EphemerisStore.h — the broadcast ephemerides a raw-GNSS filter places satellites by
//
// Filled from the receiver's RTCM ephemeris (RtcmEphemeris.h) as it arrives,
// a satellite every second or so; read once per satellite per raw epoch. A
// fixed pool rather than a table indexed by system and PRN: the LC86G tracks
// about 30 satellites at a time, and a table for every GPS, Galileo and
// BeiDou PRN would hold ~130 ephemerides of ~260 bytes for ~30 in use.
//
// Each satellite keeps its two latest ephemerides (by toe), so the one in use
// is still there for the epochs that straddle an update. Pure and
// host-compilable (tests_cpp/test_gnss_raw.cpp).
//
// The pool's size is a build's (TR_EPH_CAPACITY): 64 by default, the Beetle
// V1's. The mosaic-G5 build takes 128, set project-wide: that receiver
// sends the navigation data of every GPS, Galileo and BeiDou satellite it
// tracks, ~50 different ones over a 2-4 h pad wait, and two each of them is
// ~100 (tests_cpp/test_eph_store_pad_wait.cpp).
#ifndef EPHEMERIS_STORE_H
#define EPHEMERIS_STORE_H

#include <cstddef>

#include "gnss/eph.h"
#include "gnss/types.h"

namespace gnss_raw
{

class EphemerisStore
{
public:
    // No default #define of TR_EPH_CAPACITY: a build that does not set it
    // sees no macro it did not see before.
#ifdef TR_EPH_CAPACITY
    static constexpr size_t kCapacity = TR_EPH_CAPACITY;
#else
    static constexpr size_t kCapacity = 64;   // two each for 32 satellites
#endif
    static constexpr int    kPerSat   = 2;
    static_assert(kCapacity >= static_cast<size_t>(kPerSat), "TR_EPH_CAPACITY holds at least one satellite's");

#ifdef TR_EPH_CAPACITY
    // The kCapacity EphemerisStore.cpp was compiled with. Every translation
    // unit that sees this class lays the pool out by its own kCapacity, and
    // nothing at link time catches two of them, so a build that sets
    // TR_EPH_CAPACITY checks at boot that its components agree
    // (RawGnssMeasStage::ephCapacityAgrees). A component compiled without it
    // does not define this, and the image does not link.
    static size_t builtCapacity();
#endif

    EphemerisStore() { clear(); }
    void clear();

    // File a decoded ephemeris. A copy of one held (same IODE and toe) gives
    // only its health and accuracy (ura): the latest copy's are taken, the
    // first copy's orbit and clock kept (#1791: a satellite flagged unhealthy
    // within an issue was fused until its next one, and one cleared stayed
    // refused); a third for a satellite replaces its oldest; with the pool
    // full, the ephemeris whose toe is furthest from this one's goes. True if
    // it was new, or changed a held one's health or accuracy.
    bool add(const gps_eph_t& e);

    // A BeiDou B-CNAV1 ephemeris's rates (RtcmEphemeris.h decodeBdsRates),
    // which arrive apart from it: onto the ephemeris held for that satellite
    // with the same toe, the week within one, and the IODE's low 5 bits (all
    // a 1042 keeps), which then has them (gps_eph_t::rates). Where none is
    // held yet they wait, the latest kPendingRates of them, for add() to
    // find: the order the two come in does not matter (a pad context's
    // frames are not in the board's). True if an ephemeris took them now and
    // had not before.
    // With them, where the message has it (has_tgd5), goes the B2a pilot's
    // group delay at its full range; without, what the 1042 gave stays.
    bool addBdsRates(int prn, int week, double toe, int iode, double adot, double delta_n_dot,
                     bool has_tgd5 = false, double tgd5 = 0.0);
    static constexpr int kPendingRates = 16;

    // The ephemeris to place sys/prn by at time t (s of week in that system's
    // own time, as gnss/eph.h takes it): the one with toe nearest t, if within
    // kMaxAgeS of it and healthy, and no later issue held for the satellite is
    // flagged (#1791: the later one is what it broadcasts now); nullptr
    // otherwise. Nearest within 2 h is the
    // bench prototype's rule (gnss/sim/tinkerrocket_gnss/gnss_raw.py, pick).
    const gps_eph_t* select(int sys, int prn, double t) const;

    // The one ephemeris of sys/prn that answers for the satellite at t when
    // it is held alone: a flight log's pad context keeps one a satellite
    // (EphemerisFrames.h), and a replay's store, filled from it, must answer
    // select() as this one does. So: the one select() gives; where it gives
    // none, the one it refused by -- the later issue that is flagged, else
    // the one with toe nearest t, however old or unhealthy. nullptr only if
    // none is held for the satellite.
    const gps_eph_t* standIn(int sys, int prn, double t) const;

    // #1792: drop every ephemeris pred is true of; how many went.
    template <class Pred>
    size_t removeIf(Pred pred)
    {
        size_t gone = 0;
        for (size_t i = 0; i < used_;)
        {
            if (pred(static_cast<const gps_eph_t&>(pool_[i])))
            {
                pool_[i] = pool_[used_ - 1];
                pool_[used_ - 1] = gps_eph_t{};
                --used_;
                ++gone;
            }
            else
            {
                ++i;
            }
        }
        return gone;
    }

    // Satellites of one system (gnss_sys_t) with at least one ephemeris held.
    int satellites(int sys) const;
    size_t size() const { return used_; }

    static constexpr double kMaxAgeS = 7200.0;

private:
    struct Rates
    {
        bool   used = false;
        int    prn = 0, week = 0, iode = 0;
        double toe = 0.0, adot = 0.0, delta_n_dot = 0.0, tgd5 = 0.0;
        bool   has_tgd5 = false;
        bool   of(const gps_eph_t& e) const
        {
            return used && e.sys == GNSS_SYS_BDS && e.prn == prn && e.toe == toe && e.week - week >= -1
                   && e.week - week <= 1 && ((e.iode ^ iode) & 31) == 0;
        }
        void   into(gps_eph_t& e) const
        {
            e.adot = adot;
            e.delta_n_dot = delta_n_dot;
            e.rates = 1;
            if (has_tgd5)
            {
                e.tgd5 = tgd5;
                e.has_tgd5 = 1;
            }
        }
    };

    gps_eph_t pool_[kCapacity];
    size_t    used_ = 0;
    Rates     pending_[kPendingRates];
    int       pending_next_ = 0;
};

}  // namespace gnss_raw

#endif  // EPHEMERIS_STORE_H
