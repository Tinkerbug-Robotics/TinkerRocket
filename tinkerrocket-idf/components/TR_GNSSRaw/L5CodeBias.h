// L5CodeBias.h — the receiver's delay between its bands, taken out of the
// L5-band codes a filter fuses as their own (gnss repo, docs
// l5-range-fusion-plan.md)
//
// A receiver that tracks a satellite on both bands measures its L5-band code
// through another path than its L1-band one: another front end, another
// filter, another correlator. The two pseudoranges of one satellite then
// differ by that path's delay, the same for every satellite, beside what the
// builder has already taken out of each (RawMeasBuilder's ownCode: the
// ionosphere at each carrier, the satellite's own group delay between the
// bands where its message gives it). The gnss-sdr-dev board's is some 50 m
// under the sky and 68 m on the RF rig, steady within a metre over four
// power-ups on one antenna (2026-12-19 and 12-21), drifting 2.7 m through one
// run: not a constant to write down, and nothing the filter's clock or system
// offsets can take, since the L1-band rows beside it have none of it.
//
// So it is measured where it shows: an epoch's satellites with both codes
// each give L5 minus L1, the geometry, both clocks and the troposphere gone
// from it, and their median is the delay. A mean of those medians that
// forgets over tau_s is kept by group:
//   - Galileo and BeiDou together, whose satellites' own delays between the
//     bands their messages give (their groups agreed within 0.3 m);
//   - GPS apart: LNAV has no L5 term (ISC_L5 is CNAV's), so its mean carries
//     its satellites' mean group delay as well, about 2 m from the others'.
// Each own-band row then has its group's mean taken off, and is fused once
// that mean has min_n epochs behind it and none older than max_age_s. A row
// whose satellite has an L1-band code in the epoch is checked against it
// first: further than gate_m from the group's mean, it is not fused (a set
// with a wrong group delay, a code period off). One whose satellite has none
// there is fused unchecked, or not at all (alone; the Tinker-Beetle V3's row
// budget turns it off, RawGnssMeasStage.h). The median of an epoch
// standing gate_m off for restart_n epochs is a new delay (the board measures
// its own again at each start), and the mean starts over.
//
// What the mean is made of is the L1-band codes' error, averaged over the
// group's satellites and tau_s; sigma_m of it joins each row's
// time-correlated sigma. An error in it is common to a group's L5-band rows,
// so most of it goes to the filter's clock like any common error; what
// differs between the groups reads as a system offset would.
//
// The filter is not changed by any of this: a row leaves here as a
// pseudorange on the L1 band's clock, and the 19 states take it as they take
// any other.
//
// Pure C++, header-only: the measurement stage runs it on each built epoch
// (RawGnssMeasStage), tests_cpp/test_l5_code_bias.cpp tests it.
#ifndef GNSS_RAW_L5_CODE_BIAS_H
#define GNSS_RAW_L5_CODE_BIAS_H

#include <cmath>
#include <cstdint>

#include "RawMeas.h"
#include "gnss/types.h"

namespace gnss_raw
{

struct L5CodeBiasConfig
{
    double   tau_s       = 60.0;   // the mean forgets over this
    uint32_t min_n       = 50;     // epochs behind a mean before a row is fused by it (5 s at 10 Hz)
    int      min_pairs   = 2;      // satellites with both codes an epoch needs to add to a mean
    double   max_age_s   = 30.0;   // a mean with no epoch added for this long fuses nothing, and starts over
    double   gate_m      = 10.0;   // a pair this far from its group's mean: that row is not fused
    uint32_t restart_n   = 20;     // epochs whose median stands gate_m off before the mean starts over
    bool     alone       = true;   // a row with no L1-band code of its satellite in the epoch, so nothing to gate it
                                   //   by, fused as well; false: only a row checked against its pair
    double   sigma_m     = 0.5;    // the mean's own error, into each fused row's time-correlated sigma
};

struct L5CodeBiasStats
{
    uint32_t epochs   = 0;   // epochs with an own-band row
    uint32_t fused    = 0;   // rows left fused, their group's mean taken off
    uint32_t alone    = 0;   //   of those, with no L1-band code of their satellite in the epoch to check against
    uint32_t waiting  = 0;   // rows not fused: their group's mean too new, too old or starting over
    uint32_t gated    = 0;   // rows not fused: gate_m or more from their group's mean
    uint32_t unpaired = 0;   // rows not fused: nothing to check them against (Config's alone off)
    uint32_t restarts = 0;   // means started over after a step
};

class L5CodeBias
{
public:
    static constexpr int kGroups = 2;
    static constexpr int kGroupGps = 0;      // GPS: no broadcast group delay on LNAV
    static constexpr int kGroupGd = 1;       // Galileo and BeiDou: each satellite's from its message

    explicit L5CodeBias(const L5CodeBiasConfig& c = L5CodeBiasConfig()) : cfg_(c) {}

    void setConfig(const L5CodeBiasConfig& c) { cfg_ = c; }
    const L5CodeBiasConfig& config() const { return cfg_; }
    const L5CodeBiasStats& stats() const { return st_; }

    void reset()
    {
        for (Group& g : grp_)
            g = Group{};
    }

    static int groupOf(int sys) { return sys == GNSS_SYS_GPS ? kGroupGps : kGroupGd; }

    // A group's mean (m, L5 minus L1) and the epochs behind it; false with none.
    bool biasOf(int group, double& off_m, uint32_t& n) const
    {
        if (group < 0 || group >= kGroups || grp_[group].n == 0)
            return false;
        off_m = grp_[group].off_m;
        n = grp_[group].n;
        return true;
    }

    // Whether a group's mean fuses rows at tow_s.
    bool ready(int group, double tow_s) const
    {
        if (group < 0 || group >= kGroups)
            return false;
        const Group& g = grp_[group];
        return g.n >= cfg_.min_n && g.off_step == 0 && std::fabs(towDiff(tow_s, g.last_tow)) <= cfg_.max_age_s;
    }

    // One built epoch: the pairs noted, then each own-band row (RawMeas::pr_own
    // with has_pr) either put on the L1 band's clock and left fused, or not
    // fused (has_pr false; its Doppler is untouched either way). Returns the
    // rows left fused. Rows that are not own-band are not touched.
    int apply(RawMeas* m, int n, double tow_s)
    {
        // each own-band row's L1-band partner (-1: none), and the pairs' differences by group
        int8_t partner[RawEpoch::kMaxObs];
        double d[kGroups][RawEpoch::kMaxObs];
        int nd[kGroups] = {};
        bool any = false;
        if (n > RawEpoch::kMaxObs)
            n = RawEpoch::kMaxObs;
        for (int i = 0; i < n; ++i)
        {
            partner[i] = -1;
            if (!m[i].pr_own || !m[i].has_pr || m[i].sys > GNSS_SYS_BDS)
                continue;
            any = true;
            for (int j = 0; j < n; ++j)
            {
                if (m[j].band == kBandL1 && m[j].has_pr && !m[j].pr_own && m[j].sys == m[i].sys && m[j].prn == m[i].prn)
                {
                    partner[i] = static_cast<int8_t>(j);
                    break;
                }
            }
            if (partner[i] >= 0)
            {
                const double di = m[i].pr - m[partner[i]].pr;
                const int g = groupOf(m[i].sys);
                if (std::isfinite(di))
                    d[g][nd[g]++] = di;
                else
                    partner[i] = -2;   // not a number: never fused
            }
        }
        if (!any)
            return 0;
        st_.epochs++;
        for (int g = 0; g < kGroups; ++g)
            if (nd[g] >= cfg_.min_pairs && nd[g] > 0)
                note(grp_[g], median(d[g], nd[g]), tow_s);

        int fused = 0;
        for (int i = 0; i < n; ++i)
        {
            if (!m[i].pr_own || !m[i].has_pr)
                continue;
            if (m[i].sys > GNSS_SYS_BDS || partner[i] == -2)
            {
                m[i].has_pr = false;
                st_.gated++;
                continue;
            }
            const int g = groupOf(m[i].sys);
            if (!ready(g, tow_s))
            {
                m[i].has_pr = false;
                st_.waiting++;
                continue;
            }
            const double off = grp_[g].off_m;
            if (partner[i] < 0 && !cfg_.alone)
            {
                m[i].has_pr = false;
                st_.unpaired++;
                continue;
            }
            if (partner[i] >= 0 && std::fabs(m[i].pr - m[partner[i]].pr - off) > cfg_.gate_m)
            {
                m[i].has_pr = false;
                st_.gated++;
                continue;
            }
            m[i].pr -= off;
            m[i].sigma_pr_corr = static_cast<float>(std::hypot(static_cast<double>(m[i].sigma_pr_corr), cfg_.sigma_m));
            if (partner[i] < 0)
                st_.alone++;
            st_.fused++;
            fused++;
        }
        return fused;
    }

private:
    struct Group
    {
        double   off_m = 0.0;      // the mean L5 - L1 code difference
        double   last_tow = 0.0;   // the last epoch added (GPS time of week, s)
        uint32_t n = 0;            // epochs since it (re)started; 0: none
        uint32_t off_step = 0;     // epochs in a row whose median stood gate_m off
        double   step_m = 0.0;     //   the last of those medians
    };

    static double towDiff(double a, double b)
    {
        double d = a - b;
        if (d > 302400.0)
            d -= 604800.0;
        else if (d < -302400.0)
            d += 604800.0;
        return d;
    }

    // the median, by insertion (an epoch's pairs: a dozen); the mean of the middle two of an even count
    static double median(double* v, int n)
    {
        for (int i = 1; i < n; ++i)
        {
            const double x = v[i];
            int j = i - 1;
            for (; j >= 0 && v[j] > x; --j)
                v[j + 1] = v[j];
            v[j + 1] = x;
        }
        return (n & 1) != 0 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
    }

    void note(Group& g, double med, double tow)
    {
        const double dt = g.n > 0 ? std::fabs(towDiff(tow, g.last_tow)) : 0.0;
        if (g.n == 0 || dt > cfg_.max_age_s)
        {
            g.off_m = med;
            g.n = 1;
            g.off_step = 0;
            g.last_tow = tow;
            return;
        }
        if (std::fabs(med - g.off_m) > cfg_.gate_m)
        {
            // off the mean: one such epoch is an outlier, restart_n of them a new delay
            g.off_step++;
            g.step_m = med;
            if (g.off_step >= cfg_.restart_n)
            {
                g.off_m = med;
                g.n = 1;
                g.off_step = 0;
                g.last_tow = tow;
                st_.restarts++;
            }
            return;
        }
        g.off_step = 0;
        // a mean that forgets over tau_s: equal weights until it has that many epochs' worth
        const double a_time = cfg_.tau_s > 0.0 ? dt / cfg_.tau_s : 1.0;
        const double a_count = 1.0 / static_cast<double>(g.n + 1);
        const double a = a_count > a_time ? a_count : a_time;
        g.off_m += (a < 1.0 ? a : 1.0) * (med - g.off_m);
        if (g.n < 0xFFFFFFFFu)
            g.n++;
        g.last_tow = tow;
    }

    L5CodeBiasConfig cfg_;
    L5CodeBiasStats  st_;
    Group            grp_[kGroups];
};

}  // namespace gnss_raw

#endif  // GNSS_RAW_L5_CODE_BIAS_H
