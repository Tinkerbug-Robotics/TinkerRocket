// RawGnssEKFUpdate.h -- TR_RawGnssEKF's epoch units, beginGnssRaw and
// updateGnssRawPart (TR_RawGnssEKF.h), the one source of both their forms:
// kShare false, instantiated by TR_RawGnssEKF.cpp (in flash too, by name in
// raw_gnss_iram.lf), and kShare true, with the epoch's geometry
// shared by its units (RawGnssEKFParams::share_los), instantiated by
// TR_RawGnssCarrier.cpp with the rest of that geometry, in flash. The Beetle
// V1 never turned share_los on; the Tinker-Beetle V2 flies it on (the mosaic
// profile's set), so the form it does not run no longer takes internal RAM
// there, and the one it runs is in flash (#1796: whether that one moves into
// internal RAM is left to its bench measurement). The filter's own beginGnssRaw and updateGnssRawPart
// take one or the other as share_los stands. Internal: not part of the
// filter's interface; those two sources include it, each instantiating its
// own form (TR_RawGnssEKF.cpp declares the other extern).
#ifndef TR_RAW_GNSS_EKF_UPDATE_H
#define TR_RAW_GNSS_EKF_UPDATE_H

#include <cmath>

#include "RawGnssEKFGeometry.h"
#include "TR_RawGnssEKF.h"
#include "gnss/types.h"

namespace gnss_raw
{
namespace ekf_update
{
namespace
{

// numpy's median: the mean of the two middle values for an even count.
double median(double* v, int n)
{
    for (int i = 1; i < n; ++i)
    {
        const double x = v[i];
        int j = i - 1;
        while (j >= 0 && v[j] > x)
        {
            v[j + 1] = v[j];
            --j;
        }
        v[j + 1] = x;
    }
    return (n % 2) ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}

}  // namespace
}  // namespace ekf_update

template <typename T>
template <bool kShare>
bool RawGnssEKF<T>::beginGnssRawAs(const RawMeas* m, int n, double age_s, RawGnssStats& st)
{
    ord_n_ = 0;                           // the receiver's order until orderRangeRates
    countLetIn(m, n);
    if (age_s < 0.0)
        age_s = 0.0;
    if (!clk_ready_ && !initClockFrom(m, n, age_s))
        return false;

    // the receiver's history back to the epoch
    T dp_e[3], dv_e[3];
    historyChange(age_s, dv_e, dp_e);
    // #1626 E3: and back to its Dopplers' instants, as the update takes them
    // (tau before the epoch; an L5-band row's rr_lag_l5_s further back until
    // it is settled). The drift step's median was formed at the epoch's
    // velocity: 15 g at the LC86G's 55.5 ms spread it by up to 8 m/s, against
    // its 2 m/s spread.
    const double tau = rrLag(), tau5 = tau + p_.rr_lag_l5_s;
    T dp_l[3], dv_l[3], dp_l5[3], dv_l5[3];
    if (tau > 0.0)
        historyChange(age_s + tau, dv_l, dp_l);
    bool have_l5 = false;
    for (int i = 0; i < n && !have_l5; ++i)
        have_l5 = m[i].band == kBandL5 && m[i].has_rr && !m[i].rr_settled;
    if (have_l5 && p_.rr_lag_l5_s > 0.0)
        historyChange(age_s + tau5, dv_l5, dp_l5);

    // Receiver clock steps: every satellite's innovation agrees on one
    {
        double r[3], v[3], Tm[3][3], r_e[3], v_e[3], r_l[3], v_l[3], v_l5[3];
        if constexpr (kShare)
            frameOf(r, v, Tm);
        else
            receiverState(r, v, Tm);
        ekf_geom::backDate(r, v, Tm, dp_e, dv_e, r_e, v_e);
        if (tau > 0.0)
            ekf_geom::backDate(r, v, Tm, dp_l, dv_l, r_l, v_l);
        else
            for (int a = 0; a < 3; ++a)
                v_l[a] = v_e[a];
        if (have_l5 && p_.rr_lag_l5_s > 0.0)
            ekf_geom::backDate(r, v, Tm, dp_l5, dv_l5, r_l, v_l5);
        else
            for (int a = 0; a < 3; ++a)
                v_l5[a] = v_l[a];
        double inn[RawEpoch::kMaxObs], inn_rr[RawEpoch::kMaxObs], dev[RawEpoch::kMaxObs];
        // each pseudorange's innovation variance and its own (the re-center's, E3)
        double s_pr[RawEpoch::kMaxObs], r_pr[RawEpoch::kMaxObs];
        int ni = 0, nr = 0;
        const double b_e = clk_b_ - static_cast<double>(clk_d_) * age_s;
        for (int i = 0; i < n; ++i)
        {
            // GPS, Galileo, BeiDou, either band: an L5-band row's Doppler carries
            // the same clock drift, and its code is fused only moved onto its
            // satellite's L1-band code (RawObs::pr_l1), which carries the same bias
            if (m[i].sys > GNSS_SYS_BDS)
                continue;
            ekf_geom::Los L;
            if constexpr (kShare)
                L.rho = losOf(m, n, i, t_ - age_s, r_e, L.u, L.vs);   // the epoch's (TR_RawGnssEKF.h share_los)
            else
                ekf_geom::lineOfSight(m[i], r_e, v_e, L);
            // a non-finite innovation into no median (the update refuses it: #1626 E7)
            const double y_pr = m[i].pr - (L.rho + b_e + static_cast<double>(isb(m[i].sys)));
            if (m[i].has_pr && ni < RawEpoch::kMaxObs && std::isfinite(y_pr))
            {
                T u_ned[3];
                for (int a = 0; a < 3; ++a)
                    u_ned[a] = T(Tm[a][0] * L.u[0] + Tm[a][1] * L.u[1] + Tm[a][2] * L.u[2]);
                int hidx[10];
                T hval[10];
                const int hn = prRow(m[i], u_ned, age_s, hidx, hval);
                r_pr[ni] = static_cast<double>(prVariance(m[i]));
                s_pr[ni] = static_cast<double>(hph(hidx, hval, hn)) + r_pr[ni];
                inn[ni++] = y_pr;
            }
            if (m[i].has_rr && nr < RawEpoch::kMaxObs)
            {
                // the range rate at the Doppler's instant (the satellite's own
                // range acceleration over tau left out: about 0.01 m/s at the
                // profiles' lags)
                const double* vd = m[i].band == kBandL5 && !m[i].rr_settled ? v_l5 : v_l;
                const double rate =
                    L.u[0] * (L.vs[0] - vd[0]) + L.u[1] * (L.vs[1] - vd[1]) + L.u[2] * (L.vs[2] - vd[2]);
                const double y_rr = m[i].rr - (rate + static_cast<double>(clk_d_));
                if (std::isfinite(y_rr))
                    inn_rr[nr++] = y_rr;
            }
        }
        if (ni > 0)
        {
            for (int i = 0; i < ni; ++i)
                dev[i] = inn[i];
            const double med = ekf_update::median(dev, ni);
            const double ms = ekf_geom::kC * 1e-3;
            const long k = std::lround(med / ms);
            if (k != 0 && std::fabs(med - static_cast<double>(k) * ms) < 0.1 * ms)
            {
                // #1626 E3: on two pseudoranges at least that agree on it, as
                // the step's below (one alone may be its own millisecond off)
                for (int i = 0; i < ni; ++i)
                    dev[i] = std::fabs(inn[i] - med);
                if (ni >= 2 && ekf_update::median(dev, ni) < p_.clock_step_spread_m)
                {
                    clk_b_ += static_cast<double>(k) * ms;
                    st.clock_jump_ms = static_cast<int>(k);
                }
            }
            else if (ni >= 4 && std::fabs(med) > p_.clock_step_m)
            {
                for (int i = 0; i < ni; ++i)
                    dev[i] = std::fabs(inn[i] - med);
                if (ekf_update::median(dev, ni) < p_.clock_step_spread_m)
                {
                    clk_b_ += med;
                    st.clock_step_m = med;
                }
            }
            else if (ni >= 4 && p_.clock_recenter)
            {
                // #1626 E3: a common error under clock_step_m. The gate
                // refuses a pseudorange past sqrt(gate_chi2 * S), S its
                // innovation variance (the bias's ~21-34 m^2 at 1 Hz, R's
                // 37-120): from about 25-40 m. Before, the let-ins after
                // reject_persist moved the bias some each and the counts
                // restarted: on those numbers (the host test, drift noise
                // 100 and sigma 8 m) 6 epochs refused at 100 m and the bias
                // off for 9 s; 15 epochs and 21 s at 300 m. Re-centered here
                // when the median would be refused on the median S and the
                // rows agree with each other to within kRecenterSpread of
                // their own sigma (a consistent epoch's median |deviation| is
                // 0.67 sigma): a common error, the clock's. A position error
                // spreads the rows by its geometry instead; one the filter's
                // own covariance admits widens S, and so is the update's to
                // share out.
                constexpr double kRecenterSpread = 3.0;
                for (int i = 0; i < ni; ++i)
                    dev[i] = s_pr[i];
                const double s_med = ekf_update::median(dev, ni);
                if (med * med > p_.gate_chi2 * s_med)
                {
                    for (int i = 0; i < ni; ++i)
                        dev[i] = std::fabs(inn[i] - med) / std::sqrt(r_pr[i] > 1e-6 ? r_pr[i] : 1e-6);
                    if (ekf_update::median(dev, ni) < kRecenterSpread)
                    {
                        clk_b_ += med;
                        st.clock_step_m = med;
                    }
                }
            }
        }
        if (nr >= 4)
        {
            for (int i = 0; i < nr; ++i)
                dev[i] = inn_rr[i];
            const double med = ekf_update::median(dev, nr);
            if (std::fabs(med) > p_.drift_step_mps)
            {
                for (int i = 0; i < nr; ++i)
                    dev[i] = std::fabs(inn_rr[i] - med);
                if (ekf_update::median(dev, nr) < p_.drift_step_spread_mps)
                {
                    clk_d_ += T(med);
                    // #1626 E4: and the bias by the same step times the
                    // epoch's age, so the bias at the epoch (b_e above, clk_b_
                    // less the drift's run back to it) is what it was: only
                    // the drift was measured. Without it a -71 m/s step at a
                    // 0.1-0.25 s age moved every pseudorange 7-18 m, enough to
                    // push an epoch into E3's refusals. initClockFrom does
                    // the same (clk_b_ = b0 + d0 * age).
                    clk_b_ += med * age_s;
                    st.drift_step_mps = med;
                }
            }
        }
    }
    // The carrier's receiver at this epoch: back-dated as the pseudoranges
    // take it, before they correct it (each correction from here moves it)
    if (p_.cr_mode != kCarrierOff)
        crSnapshot(age_s, dp_e);
    // hdg_obs_mode's share of the heading, once for the whole epoch: its parts
    // fused over later steps take the same
    if (p_.hdg_obs_mode != kHdgObsOff)
        hdg_obs_s_ = hdgObsScaleNow(age_s);
    return true;
}

template <typename T>
template <bool kShare>
void RawGnssEKF<T>::updateGnssRawPartAs(const RawMeas* m, int i0, int i1, double age_s, RawGnssStats& st)
{
    if (age_s < 0.0)
        age_s = 0.0;
    // the receiver's history back to the epoch, and to its Doppler's instant,
    // as it stands now: a part fused later takes the epoch back further (the
    // instant: rr_lag_s before, and on an epoch in pairs rr_pair_lag_s more)
    const double tau = rrLag();
    // rr_float's Doppler prediction (TR_RawGnssEKF.h): share_los's form only,
    // and only where the Doppler has no lag (an epoch in pairs has: it takes
    // the double prediction, the pair's lag and pairAccel, as with rr_float off)
    const bool rr_float = kShare && p_.rr_float && tau <= 0.0;
    T dp_e[3], dv_e[3], dp_l[3], dv_l[3];
    historyChange(age_s, dv_e, dp_e);
    historyChange(age_s + tau, dv_l, dp_l);
    // an L5-band Doppler's own instant, rr_lag_l5_s further back (only where
    // the part has such a row with a Doppler, not settled: none on an L1-only
    // receiver)
    const double tau5 = tau + p_.rr_lag_l5_s;
    T dp_l5[3], dv_l5[3];
    bool have_l5 = false;
    for (int k = i0; k < i1 && !have_l5; ++k)
    {
        const RawMeas& mk = m[fuseIndex(k)];
        have_l5 = mk.band == kBandL5 && mk.has_rr && !mk.rr_settled;
    }
    if (have_l5 && p_.rr_lag_l5_s > 0.0)
        historyChange(age_s + tau5, dv_l5, dp_l5);
    // lever_on: the antenna, not the IMU, at the epoch and the Doppler's
    // instant, an L5-band one's its own until it is settled
    LeverEpoch lv;
    LeverDoppler lv5;
    if (p_.lever_on)
    {
        leverBack(age_s, tau, dp_e, dv_e, dv_l, lv);
        if (have_l5 && p_.rr_lag_l5_s > 0.0)
            leverDoppler(age_s + tau5, dv_l5, lv5);
    }
    // #1626 E5: the displacement back to the epoch is the velocity as it
    // stands times the age, less the IMU's part (historyChange), so each
    // satellite takes it at the velocity the satellites before it left: a
    // correction dv moves the epoch's receiver by -age dv, as the row has it
    // (velocity's +age u). v0: the velocity dp_e was formed at.
    T v0[3];
    for (int a = 0; a < 3; ++a)
        v0[a] = v_[a];

    const T att = attGate();
    T vert[3];                            // the vertical in the body frame (att_gate_vertical)
    const T* axis = gnssAttAxis(vert);
    // att_gnss_off: the attitude and the gyro bias kept out of every GNSS row
    // here, and only here (scalarUpdate's other callers -- the levelling, the
    // height, zero velocity, the magnetometer -- keep theirs). The
    // accelerometer bias keeps its gain (RawGnssEKFParams::att_gnss_off says
    // what that leaves). The hold (setAttHold) is the same mask for a while.
    // The IMU-free mode (setImuFree) masks the accelerometer bias as well:
    // none of the inertial states is GNSS's to move then.
    const uint32_t kmask =
        imu_free_ ? ~((0x7u << kAtt) | (0x7u << kAccBias) | (0x7u << kGyroBias))
        : p_.att_gnss_off || att_hold_ ? ~((0x7u << kAtt) | (0x7u << kGyroBias)) : 0xFFFFFFFFu;
    // hdg_obs_mode: the rows' heading part -- the attitude about the vertical,
    // the gyro bias along it -- scaled by the epoch's s (beginGnssRaw); none
    // to scale with att_gnss_off, and none with s 1 (the mode off: today's)
    const bool hdg_scaled = p_.hdg_obs_mode != kHdgObsOff && !p_.att_gnss_off && hdg_obs_s_ < T(1);
    T hvert[3];
    if (hdg_scaled)
        gnssAttAxis(hvert);
    const T* hdg_axis = hdg_scaled ? hvert : nullptr;
    // [i0, i1) in orderRangeRates' order where it set one (#1626 E2), else the receiver's
    for (int k = i0; k < i1; ++k)
    {
        const int i = fuseIndex(k);
        const RawMeas& mi = m[i];
        // GPS, Galileo, BeiDou; GLONASS's Dopplers (its pseudorange never comes: GnssSignalProfile::pr_fused);
        // the L5 band's GPS, Galileo and BeiDou (rowKept)
        if (!rowKept(mi))
            continue;
        const bool l5 = mi.band == kBandL5;
        // an L5-band row's Doppler at its own instant, rr_lag_l5_s further
        // back, until it is settled
        const bool own = l5 && p_.rr_lag_l5_s > 0.0 && !mi.rr_settled;
        if ((!mi.has_pr || !fuse_pr_) && !mi.has_rr)
            continue;
        // The geometry once per satellite, at the state every satellite
        // before it left (the prototype redoes it per measurement too, but
        // this satellite's own pseudorange update moves the receiver by
        // metres at most, turning its line of sight by ~1e-7 rad).
        double r[3], v[3], Tm[3][3], r_e[3], v_e[3];
        T dp_s[3];
        for (int a = 0; a < 3; ++a)
            dp_s[a] = dp_e[a] + (v_[a] - v0[a]) * T(age_s);
        ekf_geom::Los L;
        if constexpr (kShare)
        {
            // the epoch's line of sight (TR_RawGnssEKF.h share_los) at the
            // receiver back-dated as below, the frame kept: no velocity here
            // (its rate is the Doppler's own, below)
            frameOf(r, nullptr, Tm);
            for (int a = 0; a < 3; ++a)
            {
                double sp = 0.0;
                for (int k = 0; k < 3; ++k)
                    sp += Tm[k][a] * static_cast<double>(dp_s[k]);
                r_e[a] = r[a] - sp;
            }
            L.rho = losOf(m, 0, i, t_ - age_s, r_e, L.u, L.vs);
            L.rate = 0.0;
        }
        else
        {
            receiverState(r, v, Tm);
            ekf_geom::backDate(r, v, Tm, dp_s, dv_e, r_e, v_e);
            ekf_geom::lineOfSight(mi, r_e, v_e, L);
        }
        T u_ned[3];
        for (int a = 0; a < 3; ++a)
            u_ned[a] = T(Tm[a][0] * L.u[0] + Tm[a][1] * L.u[1] + Tm[a][2] * L.u[2]);
        for (int kind = 0; kind < 2; ++kind)
        {
            if (kind == 0 ? (!mi.has_pr || !fuse_pr_) : !mi.has_rr)
                continue;
            double pred_rate = 0.0;
            if constexpr (kShare)
            {
                if (kind == 1 && rr_float && !l5)
                {
                    // rr_float (TR_RawGnssEKF.h): the receiver's part in NED, float
                    T vl[3];
                    for (int a = 0; a < 3; ++a)
                        vl[a] = v_[a] - dv_e[a];
                    pred_rate = rrFloat(L.u[0] * L.vs[0] + L.u[1] * L.vs[1] + L.u[2] * L.vs[2], u_ned, vl);
                }
            }
            if (kind == 1 && (!rr_float || l5))
            {
                // the receiver's velocity as the pseudorange update left it,
                // taken back to the Doppler's instant (a late Doppler: tau
                // before the epoch, the satellite's own range acceleration
                // backed out -- on an epoch in pairs as its first consumer
                // took it, pairAccel)
                double vr[3], v_l[3];
                for (int a = 0; a < 3; ++a)
                    vr[a] = Tm[0][a] * static_cast<double>(v_[0]) + Tm[1][a] * static_cast<double>(v_[1])
                          + Tm[2][a] * static_cast<double>(v_[2]);
                const double tau_i = own ? tau5 : tau;
                const T* dv = own ? dv_l5 : (tau > 0.0 ? dv_l : dv_e);
                for (int a = 0; a < 3; ++a)
                    v_l[a] = vr[a] - (Tm[0][a] * static_cast<double>(dv[0]) + Tm[1][a] * static_cast<double>(dv[1])
                                      + Tm[2][a] * static_cast<double>(dv[2]));
                ekf_geom::Los Lr = L;
                Lr.rate = 0.0;
                for (int a = 0; a < 3; ++a)
                    Lr.rate += L.u[a] * (L.vs[a] - v_l[a]);
                pred_rate = tau_i > 0.0 ? Lr.rate - tau_i * (rr_paired_ ? pairAccel(i, mi, Lr, v_l)
                                                                        : ekf_geom::satRangeAccel(mi, Lr, v_l))
                                        : Lr.rate;
            }

            int hidx[10];
            T hval[10];
            int hn = 0;
            T y, R;
            const double dt_i = t_ - lastUpdOf(mi, kind);
            if (kind == 0)
            {
                hn = prRow(mi, u_ned, age_s, hidx, hval);
                const double b_e = clk_b_ - static_cast<double>(clk_d_) * age_s;
                y = T(mi.pr - (L.rho + b_e + static_cast<double>(isb(mi.sys))));
                R = prVariance(mi);
            }
            else
            {
                for (int a = 0; a < 3; ++a)
                {
                    hidx[hn] = kVel + a;
                    hval[hn++] = -u_ned[a];
                }
                hidx[hn] = kClkDrift;
                hval[hn++] = T(1);
                y = T(mi.rr - (pred_rate + static_cast<double>(clk_d_)));
                const double s_r = static_cast<double>(mi.sigma_rr);
                R = T(s_r * s_r * ekf_geom::corrInflation(dt_i, static_cast<double>(mi.tau_rr)));
                if (p_.lever_on)
                    hn = leverRows(u_ned, own ? lv5 : lv.l, hidx, hval, hn, R);
            }

            uint8_t& rej = rejectOf(mi, kind);
            T gate = T(p_.gate_chi2);
            if (rej >= rejectPersist(kind))
            {
                // persistent disagreement: the filter is the suspect, so let
                // it in, its variance scaled by its NIS over the gate (the
                // prototype's rule: on R alone, it would just have passed) --
                // unless the other satellites say it is this one (letInRefused)
                const T nis0 = y * y / (hph(hidx, hval, hn) + R);
                const bool past = nis0 > T(p_.gate_chi2);
                if (!(past && kind == 1 && letInRefused(m, i, u_ned, static_cast<double>(y))))
                {
                    gate = T(0);
                    if (past)
                        R *= nis0 / T(p_.gate_chi2);
                }
            }
            T dx[N];
            T nis = T(0);
            const bool ok =
                scalarUpdate(hidx, hval, hn, y, R, gate, att, dx, &nis, kmask, axis, hdg_axis, hdg_obs_s_) == 1;
            if (ok)
            {
                inject(dx);
                stabilize();
                lastUpdOf(mi, kind) = t_;
                rej = 0;
                if (static_cast<float>(nis) > st.nis_max)
                    st.nis_max = static_cast<float>(nis);
                const double y2 = static_cast<double>(y) * static_cast<double>(y);
                if (kind == 0)
                {
                    st.used_pr++;
                    st.pr_y2 += y2;
                }
                else
                {
                    st.used_rr++;
                    st.rr_y2 += y2;
                }
            }
            else
            {
                if (rej < 255)
                    rej++;
                if (kind == 0)
                    st.rejected_pr++;
                else
                    st.rejected_rr++;
            }
        }
    }
}

}  // namespace gnss_raw

#endif  // TR_RAW_GNSS_EKF_UPDATE_H
