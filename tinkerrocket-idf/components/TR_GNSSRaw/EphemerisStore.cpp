// EphemerisStore.cpp — see EphemerisStore.h
#include "EphemerisStore.h"

#include <cmath>
#include <cstring>

namespace gnss_raw
{

void EphemerisStore::clear()
{
    std::memset(pool_, 0, sizeof(pool_));
    used_ = 0;
    for (Rates& r : pending_)
        r = Rates{};
    pending_next_ = 0;
}

bool EphemerisStore::addBdsRates(int prn, int week, double toe, int iode, double adot, double delta_n_dot,
                                 bool has_tgd5, double tgd5)
{
    Rates r;
    r.used = true;
    r.prn = prn;
    r.week = week;
    r.iode = iode;
    r.toe = toe;
    r.adot = adot;
    r.delta_n_dot = delta_n_dot;
    r.has_tgd5 = has_tgd5;
    r.tgd5 = tgd5;
    for (size_t i = 0; i < used_; ++i)
    {
        if (!r.of(pool_[i]))
            continue;
        const bool fresh = pool_[i].rates == 0;
        r.into(pool_[i]);
        return fresh;
    }
    // none held yet: kept for add(), in place of the same satellite's and toe's or else of the oldest
    for (Rates& p : pending_)
    {
        if (p.used && p.prn == prn && p.toe == toe)
        {
            p = r;
            return false;
        }
    }
    pending_[pending_next_] = r;
    pending_next_ = (pending_next_ + 1) % kPendingRates;
    return false;
}

bool EphemerisStore::add(const gps_eph_t& e)
{
    if (!e.valid)
        return false;
    size_t mine[kCapacity];
    size_t n_mine = 0;
    for (size_t i = 0; i < used_; ++i)
    {
        const gps_eph_t& h = pool_[i];
        if (h.sys != e.sys || h.prn != e.prn)
            continue;
        if (h.iode == e.iode && h.toe == e.toe)
        {
            // #1791: already held. Its health and accuracy can change within
            // the issue, and the latest copy's are taken; its orbit, clock
            // and group delay are the first copy's (a Galileo F/NAV copy
            // repeats the I/NAV issue with its own clock, SbfNav.h; Galileo's
            // BGD rides word type 5 with the health, a sub-ns change kept
            // out).
            if (h.health == e.health && h.ura == e.ura)
                return false;                              // a repeat
            pool_[i].health = e.health;
            pool_[i].ura = e.ura;
            return true;
        }
        mine[n_mine++] = i;
    }
    size_t slot = used_;
    if (n_mine >= static_cast<size_t>(kPerSat))
    {
        // replace this satellite's oldest (by toe, across the week boundary)
        slot = mine[0];
        for (size_t k = 1; k < n_mine; ++k)
            if (gps_time_diff(pool_[mine[k]].toe, pool_[slot].toe) < 0.0)
                slot = mine[k];
        if (gps_time_diff(e.toe, pool_[slot].toe) < 0.0)
            return false;                                  // older than both held
    }
    else if (used_ == kCapacity)
    {
        // pool full: drop the ephemeris whose toe is furthest from this one's
        slot = 0;
        double worst = -1.0;
        for (size_t i = 0; i < used_; ++i)
        {
            const double d = std::fabs(gps_time_diff(e.toe, pool_[i].toe));
            if (d > worst)
            {
                worst = d;
                slot = i;
            }
        }
    }
    else
    {
        ++used_;
    }
    pool_[slot] = e;
    if (e.sys == GNSS_SYS_BDS && e.rates == 0)
    {
        for (Rates& p : pending_)
        {
            if (p.of(e))
            {
                p.into(pool_[slot]);   // its rates came first
                p.used = false;
                break;
            }
        }
    }
    return true;
}

const gps_eph_t* EphemerisStore::select(int sys, int prn, double t) const
{
    const gps_eph_t* best = nullptr;
    double best_dt = kMaxAgeS;
    for (size_t i = 0; i < used_; ++i)
    {
        const gps_eph_t& h = pool_[i];
        if (h.sys != sys || h.prn != prn)
            continue;
        const double dt = std::fabs(gps_time_diff(t, h.toe));
        if (dt < best_dt)
        {
            best_dt = dt;
            best = &h;
        }
    }
    if (best == nullptr || best->health != 0)
        return nullptr;
    // #1791: a later issue held for the satellite is the one it broadcasts
    // now, and its health is the satellite's now. A GPS issue is broadcast
    // about 2 h before its toe, so for its first hour the one before it is
    // still the nearest: its health, frozen when its broadcast ended, would
    // stand for up to an hour against a flag the new one carries.
    for (size_t i = 0; i < used_; ++i)
    {
        const gps_eph_t& h = pool_[i];
        if (h.sys == sys && h.prn == prn && h.health != 0 && gps_time_diff(h.toe, best->toe) > 0.0)
            return nullptr;
    }
    return best;
}

const gps_eph_t* EphemerisStore::standIn(int sys, int prn, double t) const
{
    // select()'s pick without its limits: the nearest toe, at any age
    const gps_eph_t* best = nullptr;
    double best_dt = 0.0;
    for (size_t i = 0; i < used_; ++i)
    {
        const gps_eph_t& h = pool_[i];
        if (h.sys != sys || h.prn != prn)
            continue;
        const double dt = std::fabs(gps_time_diff(t, h.toe));
        if (best == nullptr || dt < best_dt)
        {
            best_dt = dt;
            best = &h;
        }
    }
    if (best == nullptr || best->health != 0)
        return best;                                       // none, or refused for its own health
    // ... and its rule for a later issue that is flagged (#1791): that one is
    // why the satellite is refused, and alone it refuses it too
    for (size_t i = 0; i < used_; ++i)
    {
        const gps_eph_t& h = pool_[i];
        if (h.sys == sys && h.prn == prn && h.health != 0 && gps_time_diff(h.toe, best->toe) > 0.0)
            return &h;
    }
    return best;
}

int EphemerisStore::satellites(int sys) const
{
    int n = 0;
    for (size_t i = 0; i < used_; ++i)
    {
        if (pool_[i].sys != sys)
            continue;
        bool first = true;
        for (size_t j = 0; j < i; ++j)
            if (pool_[j].sys == sys && pool_[j].prn == pool_[i].prn)
                first = false;
        n += first ? 1 : 0;
    }
    return n;
}

#ifdef TR_EPH_CAPACITY
size_t EphemerisStore::builtCapacity()
{
    return kCapacity;
}
#endif

}  // namespace gnss_raw
