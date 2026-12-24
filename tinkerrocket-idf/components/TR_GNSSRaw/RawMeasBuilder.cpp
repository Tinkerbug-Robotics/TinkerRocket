// RawMeasBuilder.cpp — see RawMeasBuilder.h
#include "RawMeasBuilder.h"

#include <cmath>

#include "gnss/atmo.h"
#include "gnss/types.h"

namespace gnss_raw
{

namespace
{

constexpr double kBdtMinusGpst = BDT_MINUS_GPST;   // s
constexpr double kPi = 3.14159265358979323846;

double cn0Sigma(double a, double b, double cn0)
{
    return std::sqrt(a * a + b * b * std::pow(10.0, -(cn0 - 35.0) / 10.0));
}

}  // namespace

void RawMeasBuilder::reset()
{
    for (int i = 0; i < kSatCache; ++i)
        cache_[i].valid = false;
    cr_n_[0] = cr_n_[1] = 0;
    cr_done_ = true;
    for (int b = 0; b < kBands; ++b)
        for (int k = 0; k < kSys * kPrn; ++k)
        {
            firstOf(b)[k] = 0.0;
            lastOf(b)[k] = 0.0;
            seenOf(b)[k] = false;
        }
}

void RawMeasBuilder::noteEpoch(const RawEpoch& ep)
{
    for (int i = 0; i < ep.n; ++i)
    {
        const RawObs& o = ep.obs[i];
        if (o.sys >= kSys || o.prn >= kPrn || o.band >= kBands)
            continue;
        const int k = o.sys * kPrn + o.prn;
        double* first = firstOf(o.band);
        double* last = lastOf(o.band);
        bool* seen = seenOf(o.band);
        if (!seen[k] || gps_time_diff(ep.tow_s, last[k]) > cfg_.relock_gap_s)
            first[k] = ep.tow_s;
        last[k] = ep.tow_s;
        seen[k] = true;
    }
}

// The satellite's state near t_sv: kept from an earlier epoch if it is the
// same ephemeris's and within sat_refresh_s, else solved exactly here -- the
// position at the transmit time and half a second either side (velocity and
// acceleration from them, as the bench prototype takes them), the clock
// likewise.
const RawMeasBuilder::SatState& RawMeasBuilder::satState(const gps_eph_t& e, int sys, int prn, double t_sv)
{
    cache_tick_++;
    SatState* slot = nullptr;
    for (int i = 0; i < kSatCache; ++i)
    {
        SatState& c = cache_[i];
        if (c.valid && c.sys == sys && c.prn == prn)
        {
            if (c.iode == e.iode && c.toe == e.toe && c.rates == (e.rates != 0) && cfg_.sat_refresh_s > 0.0
                && std::fabs(gps_time_diff(t_sv, c.t_ref)) <= cfg_.sat_refresh_s)
            {
                c.used = cache_tick_;
                return c;
            }
            slot = &c;                    // stale: solve it again in place
            break;
        }
    }
    if (slot == nullptr)
    {
        slot = &cache_[0];
        for (int i = 0; i < kSatCache; ++i)
        {
            if (!cache_[i].valid)
            {
                slot = &cache_[i];
                break;
            }
            if (cache_[i].used < slot->used)
                slot = &cache_[i];
        }
    }
    const double t_tx = t_sv - gps_sat_clock(&e, t_sv);
    double rs[3], rs1[3], rs2[3], dts, dts1, dts2;
    gps_sat_pos(&e, t_tx, rs, nullptr, &dts);
    gps_sat_pos(&e, t_tx + 0.5, rs2, nullptr, &dts2);
    gps_sat_pos(&e, t_tx - 0.5, rs1, nullptr, &dts1);
    SatState& c = *slot;
    c.sys = static_cast<uint8_t>(sys);
    c.prn = static_cast<uint8_t>(prn);
    c.valid = true;
    c.iode = e.iode;
    c.toe = e.toe;
    c.rates = e.rates != 0;
    c.t_ref = t_tx;
    for (int k = 0; k < 3; ++k)
    {
        c.pos[k] = rs[k];
        c.vel[k] = rs2[k] - rs1[k];
        c.acc[k] = (rs2[k] - 2.0 * rs[k] + rs1[k]) / 0.25;
    }
    c.clk = dts;
    c.clk_rate = dts2 - dts1;
    c.used = cache_tick_;
    return c;
}

// An L5-band code as its own band's (GnssSignalProfile::pr_fused on a sig_l5 entry): whether it can be, and then
// corr (the L1 band's so far: the satellite clock less that band's group delay, the atmosphere at sig_atm's
// carrier, of which iono is the ionosphere) made this band's --
//   - the ionosphere at this carrier: (f_atm / f)^2 of the L1 band's, 1.79 of it for L5 against L1;
//   - the satellite's own delay between the bands, where its message gives it (gps_eph_gd5): this code is that
//     much longer than the one the clock is for. Without it, only a signal that does not need it (GPS).
// Not without a receiver position and an ionosphere model: the band's ionosphere left in would be told from
// the receiver's delay between the bands by nothing (L5CodeBias takes the pairs' mean for that delay).
bool RawMeasBuilder::ownCode(const gps_eph_t& e, const GnssSignalProfile& sig, const GnssSignalProfile& sig_atm,
                             double iono, double& corr) const
{
    if (!have_pos_ || (!iono_.valid && !cfg_.own_code_without_iono))
        return false;
    double gd = 0.0;
    if (gps_eph_gd5(&e, &gd) != 0)
        corr -= GNSS_C * gd;
    else if (sig.pr_needs_gd5)
        return false;
    // (with no model the Klobuchar floor is what both bands' codes lost, 5 ns at the zenith: nothing of it is
    // scaled to this band, in a sky that has no ionosphere: Config::own_code_without_iono)
    if (iono_.valid)
    {
        const double f = sig_atm.carrier_hz / sig.carrier_hz;
        corr -= (f * f - 1.0) * iono;
    }
    return true;
}

void RawMeasBuilder::markRelock(int sys, int prn, double tow)
{
    if (sys < 0 || sys >= kSys || prn < 0 || prn >= kPrn)
        return;
    for (int b = 0; b < kBands; ++b)
    {
        firstOf(b)[sys * kPrn + prn] = tow;
        lastOf(b)[sys * kPrn + prn] = tow;
        seenOf(b)[sys * kPrn + prn] = true;
    }
}

double RawMeasBuilder::relockAge(int sys, int prn, double tow, int band) const
{
    if (sys < 0 || sys >= kSys || prn < 0 || prn >= kPrn || band < 0 || band >= kBands
        || !seenOf(band)[sys * kPrn + prn])
        return 0.0;
    return gps_time_diff(tow, firstOf(band)[sys * kPrn + prn]);
}

int RawMeasBuilder::build(const RawEpoch& ep, const EphemerisStore& eph, const double* r_approx,
                          double g_peak, RawMeas* out, int cap)
{
    begin(ep, r_approx, g_peak);
    return next(ep, eph, out, 0, cap, ep.n);
}

void RawMeasBuilder::begin(const RawEpoch& ep, const double* r_approx, double g_peak)
{
    noteEpoch(ep);

    have_pos_ = r_approx != nullptr
        && std::sqrt(r_approx[0] * r_approx[0] + r_approx[1] * r_approx[1] + r_approx[2] * r_approx[2]) > 6.0e6;
    lat_ = lon_ = hgt_ = 0.0;
    if (have_pos_)
    {
        for (int k = 0; k < 3; ++k)
            r_approx_[k] = r_approx[k];
        ecef_to_geo(r_approx_, &lat_, &lon_, &hgt_);
    }
    el_mask_ = cfg_.el_mask_deg * kPi / 180.0;
    g_over_ = g_peak > 0.0 ? g_peak : 0.0;
    trop_rate_z_ = tropoRateZenith();
    next_obs_ = 0;
    // this epoch's carrier ends, from none: the last epoch's are kept until
    // it is done (an epoch begun and not finished leaves them as they were)
    cr_n_[cr_side_ ^ 1] = 0;
    cr_done_ = false;
    cr_model_ = have_pos_ ? static_cast<uint8_t>(1u | (static_cast<unsigned>(iono_gen_) << 1)) : 0;
    if (cfg_.lite)
        beginLite(ep, false);             // the cheaper build's epoch (RawMeasBuilderLite.cpp): its solves at once
}

// The troposphere's rate at the zenith over the epoch's receiver as it
// climbs (Config::tropo_rate): the model's height gradient there times the
// caller's climb rate. 0 with it off, without the troposphere or a position.
double RawMeasBuilder::tropoRateZenith() const
{
    if (!cfg_.tropo_rate || !cfg_.troposphere || !have_pos_ || climb_mps_ == 0.0)
        return 0.0;
    return tropo_zenith_gradient(lat_, hgt_) * climb_mps_;
}

int RawMeasBuilder::next(const RawEpoch& ep, const EphemerisStore& eph, RawMeas* out, int n, int cap, int max_obs)
{
    if (cfg_.lite)
        return nextLite(ep, eph, nullptr, out, n, cap, max_obs);   // the cheaper build (RawMeasBuilderLite.cpp)
    for (int looked = 0; looked < max_obs && next_obs_ < ep.n && n < cap; ++looked)
    {
        const int i = next_obs_++;
        const RawObs& o = ep.obs[i];
        if (!o.has_pr || o.sys >= kSys || o.prn >= kPrn || o.band >= kBands)
            continue;
        const GnssSignalProfile& sig = cfg_.signal(o.sys, o.band);   // the receiver's signal of that system and band
        if (o.cn0_dbhz < sig.cn0_min_pr)
            continue;
        // the atmosphere on the L1 band's carrier whatever the band, as the
        // cheaper build keeps it: an L5-band code is fused only moved onto the
        // L1 band's (RawObs::pr_l1)
        const GnssSignalProfile& sig_atm = cfg_.sig[o.sys];
        const bool moved = o.band == kBandL5 && o.pr_l1;
        // ... or as its own band's code, where the profile fuses that (ownCode, RawMeasBuilder.h)
        const bool own = o.band == kBandL5 && !moved && sig.pr_fused;
        // each ephemeris keeps its own system's time: BeiDou runs 14 s behind GPS
        const double to_sys = o.sys == GNSS_SYS_BDS ? kBdtMinusGpst : 0.0;
        const gps_eph_t* e = eph.select(o.sys, o.prn, ep.tow_s + to_sys);
        if (e == nullptr)
            continue;

        // transmit time: the travel time, then the satellite's own clock
        const double t_sv = ep.tow_s - o.pr_m / GNSS_C + to_sys;
        const SatState& c = satState(*e, o.sys, o.prn, t_sv);
        const double t_tx = t_sv - (c.clk + c.clk_rate * gps_time_diff(t_sv, c.t_ref));
        const double dt = gps_time_diff(t_tx, c.t_ref);
        double rs[3];
        for (int k = 0; k < 3; ++k)
            rs[k] = c.pos[k] + (c.vel[k] + 0.5 * c.acc[k] * dt) * dt;
        const double dts = c.clk + c.clk_rate * dt;

        double corr = GNSS_C * dts;   // the clock with relativity, less the group delay
        double iono = 0.0, trop = 0.0;
        double trop_rate = 0.0;       // the troposphere's rate along the line of sight (tropo_rate)
        if (have_pos_)
        {
            const double d[3] = {rs[0] - r_approx_[0], rs[1] - r_approx_[1], rs[2] - r_approx_[2]};
            double az, el;
            gnss_az_el(lat_, lon_, d, &az, &el);
            if (el < el_mask_)
                continue;
            const double fr = GNSS_FREQ_L1_HZ / sig_atm.carrier_hz;
            iono = iono_klobuchar(&iono_, lat_, lon_, az, el, ep.tow_s) * fr * fr;
            trop = cfg_.troposphere ? tropo_saastamoinen(lat_, hgt_, el) : 0.0;
            corr -= iono + trop;
            if (trop_rate_z_ != 0.0 && el > 0.0)
                trop_rate = trop_rate_z_ / std::sin(el);
        }

        RawMeas& m = out[n++];
        m.sys = o.sys;
        m.prn = o.prn;
        m.band = o.band;
        for (int k = 0; k < 3; ++k)
        {
            m.sat_pos[k] = rs[k];
            m.sat_vel[k] = c.vel[k] + c.acc[k] * dt;
            m.sat_acc[k] = c.acc[k];
        }
        // false: read for the transmit time alone (GnssSignalProfile::pr_fused); an L5-band code moved onto
        // the L1 band's as that band's
        const GnssSignalProfile& sig_pr = moved ? sig_atm : sig;
        // ... and where the signal needs its ephemeris's rates, only by an orbit solved with them (c's: the
        // rates come after the ephemeris, and a kept orbit may be from before)
        m.has_pr = sig_pr.pr_fused && (!sig_pr.pr_needs_eph_rates || c.rates);
        m.pr_own = false;
        if (own)
            m.pr_own = m.has_pr = m.has_pr && ownCode(*e, sig, sig_atm, iono, corr);
        m.pr = o.pr_m + corr;
        m.has_rr = o.has_rate && !(o.cn0_dbhz < sig.cn0_min_rr);
        m.rr = m.has_rr ? o.rate_mps + GNSS_C * c.clk_rate - trop_rate : 0.0;

        const double cn0 = static_cast<double>(o.cn0_dbhz);
        const double lam = GNSS_C / sig.carrier_hz;
        double s_rr_w = cn0Sigma(cfg_.rr_white_a, cfg_.rr_white_b, cn0);
        if (sig.rr_sigma_scale != 1.0f)
            s_rr_w *= static_cast<double>(sig.rr_sigma_scale);   // the band's wavelength (GnssSignalProfile)
        // the step's rounding, in an epoch whose Dopplers were rounded to it (RawEpoch::rr_unrounded)
        const double step_hz = ep.rr_unrounded ? 0.0 : cfg_.doppler_step_hz;
        const double s_rr = std::hypot(s_rr_w, lam * step_hz / std::sqrt(12.0));
        double s_corr = cn0Sigma(cfg_.pr_corr_a, cfg_.pr_corr_b, cn0) * cfg_.pr_corr_scale;
        if (m.pr_own)
            s_corr = std::hypot(s_corr * static_cast<double>(sig.pr_corr_scale), static_cast<double>(sig.pr_corr_add_m));
        const double age = relockAge(o.sys, o.prn, ep.tow_s, o.band);
        const double fresh = std::exp(-age / cfg_.relock_tau_s);
        if (cfg_.relock_sigma_m > 0.0)
            s_corr = std::hypot(s_corr, cfg_.relock_sigma_m * fresh);
        if (moved && cfg_.bridge_sigma_m > 0.0)
            s_corr = std::hypot(s_corr, cfg_.bridge_sigma_m);
        const double s_dyn = cfg_.rr_dyn_sigma * g_over_;
        const double s_rel = cfg_.rr_relock_sigma * fresh;
        const double s_rr2 = s_rr * cfg_.rr_scale;
        m.sigma_pr = static_cast<float>(cn0Sigma(cfg_.pr_white_a, cfg_.pr_white_b, cn0));
        if (m.pr_own)
            m.sigma_pr *= sig.pr_white_scale;
        m.sigma_pr_corr = static_cast<float>(s_corr);
        m.tau_pr = static_cast<float>(cfg_.pr_tau_s);
        m.sigma_rr = static_cast<float>(std::sqrt(s_rr2 * s_rr2 + s_dyn * s_dyn + s_rel * s_rel));
        m.tau_rr = static_cast<float>(cfg_.rr_tau_s);
        m.rr_settled = o.band == kBandL5 && cfg_.rr_l5_hold_ms > 0 && o.lock_ms >= cfg_.rr_l5_hold_ms;

        // the carrier range rate (RawMeasCarrier.cpp)
        carrierRate(o, sig, ep.tow_s, dts, iono, trop, rs, m);
    }
    if (!cr_done_ && next_obs_ >= ep.n)
    {
        cr_side_ ^= 1;                    // the epoch is done: its ends are the last epoch's now
        cr_done_ = true;
    }
    return n;
}

}  // namespace gnss_raw
