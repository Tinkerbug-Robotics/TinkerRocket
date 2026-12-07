// RollThrough.h — the roll through a railed gyro: the board's profile, the
// centripetal rate's fit, and the two-band carrier turn counter
// (gnss-attitude-study/windup-saturated-roll, section 5; header-only, pure)
//
// A fast-rolling rocket rails the gyro: the Beetle V2's ISM6HG256X sits 45 deg
// about Z, so a roll p puts p / sqrt(2) on chip x and y, which clip together
// at 4000 dps (15.7 rev/s); body y (their difference) is lost with body x, and
// body z (chip z) stays good. The raw filter used to hold all three axes
// through a rail (RawGnssEKF::propagate's shock_hold): the roll came out
// random, and the specific force went on being integrated through the frozen
// attitude, so an IMU off the spin axis (184 m/s^2 across the nose at 22 rev/s
// with Roly Poly II's 9.65 mm) pushed the velocity one fixed way for the whole
// stretch.
//
// The roll-through mode (RawGnssShadow, RawGnssEKF::enterRollThrough) turns
// the roll on at an estimated rate instead: the gyro bias's state about the
// nose carries the rate (seeded from the last good gyro rate), the good chip-z
// rate is kept, a lost body-y rate is taken as 0, and only the roll's variance
// grows fast; the specific force turns with the propagated roll, so the
// centripetal averages out over each turn. Into it, each gated, each from this
// profile:
//   - the magnetometer's angle across the nose (the roll angle);
//   - the centripetal rate sqrt(a_across / r) (the roll rate's size; r fitted
//     in flight on the spin-up while the gyro is still good, CentripetalFit;
//     the sign the last good gyro rate's);
//   - the two-band carrier turn counter (RollTurnCounter): the geometry-free
//     carrier lambda1 phi1 - lambda5 phi5 moves lambda5 - lambda1 (64.5 mm on
//     GPS) for every body turn on a satellite near the roll axis. Coded, and
//     OFF in every shipped profile: its PX100 inputs (lock under spin, how far
//     off the axis it holds, survival through ignition) are unmeasured until
//     the RF rig's spinning scene runs.
// With no roll measurement accepted for no_meas_s, only the specific force
// along the nose is integrated.
//
// Every value below says where it comes from: [M] measured (and on what),
// [A] assumed. Roly Poly II (2025-11-15) is another board (ICM45686,
// LIS3MDL, also 45 deg); nothing here was measured on a Beetle.
#ifndef RAW_GNSS_ROLL_THROUGH_H
#define RAW_GNSS_ROLL_THROUGH_H

#include <cmath>
#include <cstdint>

#include "RawMeas.h"
#include "gnss/types.h"

namespace gnss_raw
{

struct RollThroughProfile
{
    const char* name = "off";
    // The mode in place of the full hold while the roll axis is railed. Off:
    // every rail holds all three axes, as before.
    bool   on = false;

    // ---- the mode
    // The roll rate's random walk, rev/s per sqrt(s). [A] The study's
    // 1 rev/s/sqrt(s) cannot follow a spin-up or a spin-down: Roly Poly II's
    // rate went 15.7 -> 22.6 -> 15.7 rev/s inside the 2 s railed stretch
    // (~7 rev/s^2), and a host flight at 10 and 20 rev/s^2 ended 45 deg off
    // in roll with 1 against 13 deg with 5 (test_roll_through.cpp). 5 grows
    // the rate's 1-sigma to 3.5 rev/s over the 0.5 s without a measurement
    // that ends in the along-nose-only step anyway.
    double rate_walk_revs = 5.0;
    // The roll angle's own random walk, deg per sqrt(s): "grow only the roll
    // variance fast" (the study's section 5), so the magnetometer's angle,
    // not the rate alone, carries the roll through a spin-up or a spin-down
    // the rate's walk cannot follow [A]
    double roll_walk_deg = 30.0;
    // Its 1-sigma as the mode starts, rev/s: the last good gyro rate is one
    // step (10 ms) old [A: 0.3]
    double rate_sigma0_revs = 0.3;
    // Its 1-sigma at most, rev/s [A: 10, past which the rate says nothing]
    double rate_cap_revs = 10.0;
    // A lost transverse axis (body y on the 45 deg mount), its rate taken as
    // 0: its angle's 1-sigma grows as (sigma T) over a stretch of T s.
    // [M] Roly Poly II's nose moved 0.3-3 deg/s net in the coast
    // (rolypoly_nose_rate.py): 3 deg/s.
    double lost_rate_dps = 3.0;
    // The mode ends this long after the last railed tick (0: at the first
    // step with none: a sample under the rail is a measurement, #1190)
    double exit_settle_s = 0.0;
    // No roll measurement accepted for this long: only the specific force
    // along the nose is integrated [A: 0.5 s, where the walk alone has put
    // the roll's 1-sigma near a turn]
    double no_meas_s = 0.5;
    // The roll measurements' gate (chi-square, 1 dof) and how many refused
    // running are let in, the roll's or rate's variance widened to the gate
    // first (a spin-up the walk cannot follow) [A]
    double gate_chi2 = 10.83;
    int    reject_persist = 3;

    // ---- the magnetometer's angle across the nose
    bool   mag_on = false;
    // The sample's delay behind its time stamp, s. [M] 23 ms on Roly Poly
    // II's LIS3MDL after the rail, 4.5 ms in the spin-up (rolypoly_mag_angle.py,
    // one delay fitted a window). The MMC5983MA's is UNMEASURED.
    double mag_delay_s = 0.005;
    // What that delay could be off by, s: at 22 rev/s every ms is 8 deg [A]
    double mag_delay_sigma_s = 0.003;
    // The angle's 1-sigma, deg [M: 5-12 deg rms against the gyro at 6-13 rev/s,
    // Roly Poly II's LIS3MDL]
    double mag_sigma_deg = 10.0;
    // The hard iron the stored calibration leaves, uT: its angle error is
    // atan(this / the field across) [A]
    double mag_hard_iron_ut = 2.0;
    // The field across the nose at least this, uT, measured and predicted
    // [M: 31.6 uT on Roly Poly II; the study: disable below ~15]
    double mag_min_cross_ut = 15.0;
    // One sample in this long (the rest are the same angle's noise) [A]
    double mag_period_s = 0.05;
    // Refused this long after a pyro channel starts its pulse (main.cpp marks
    // the samples, kShadowMagCurrent) [A: the pulse and its settling]
    double mag_current_quiet_s = 0.5;

    // ---- the centripetal rate
    bool   cen_on = false;
    // Its 1-sigma, rev/s, over one window [M: 0.42 rev/s rms against the
    // magnetometer's rate over 0.2 s windows, Roly Poly II's railed stretch]
    double cen_sigma_revs = 0.4;
    double cen_period_s = 0.2;          // the window it is averaged over [M: the 0.2 s above]
    // The fit a_across = r w^2 + c (CentripetalFit), on in-flight steps with
    // the gyro good and |w| at least cen_fit_lo_revs [M: Roly Poly II's fit
    // took 1000 dps (2.8 rev/s) up to the rail: r 9.65 mm, 1.6 m/s^2 rms]
    double cen_fit_lo_revs = 2.8;
    int    cen_fit_min_n = 30;          // steps at least (0.3 s at 100) [A]
    double cen_fit_spread = 1.5;        // the largest w^2 this many times the smallest [A]
    double cen_fit_res_max = 4.0;       // m/s^2 rms at most [A: 2.5 x Roly Poly II's]
    double cen_r_min_m = 0.001;         // useless under ~1 mm (the study)
    double cen_r_max_m = 0.05;          // past any board's offset in an airframe [A]
    double cen_min_revs = 3.0;          // a rate under this is not taken [A]

    // ---- the two-band carrier turn counter: OFF until the RF rig's spinning
    // scene measures what decides it (the study's section 7, run 1)
    bool   tc_on = false;
    // Satellites within this of the nose (either end) [A: the sim's 30 deg;
    // the 11-21 flight's front/back pattern says no further]
    double tc_alpha_max_deg = 30.0;
    // Cycles a turn on each band, times sign(cos alpha): +1 [A: the study's
    // topological argument; the 11-21 nose antenna showed L1 - L5 k = 0.98 +-
    // 0.08, M, on another antenna; its sign on the PX100's phase is unmeasured]
    double tc_k = 1.0;
    // The geometry-free carrier's noise an epoch, m [M: 6 mm static on the rig
    // at C/N0 >= 35; x1.5 under spin, A]
    double tc_gf_sigma_m = 0.009;
    // The wind-up's departure from uniform within a turn, cycles, at 10, 20
    // and 30 deg off the axis [A: an ideal side-facing crossed dipole; the
    // GVLB258's pattern is unmeasured, so it goes in as noise, not a prediction]
    double tc_dist_cyc[3] = {0.03, 0.06, 0.09};
    // The ionosphere's drift (learned before the rail from the gyro's turns):
    // its time constant, and what it can be off by, m/s [A: 1 mm/s, the sim's]
    double tc_iono_tau_s = 2.0;
    double tc_iono_sigma_mps = 0.001;
    // An interval's residual within this of 0 is no slip; within this of a
    // single band's half or whole cycle, that slip, repaired; else the
    // satellite is anchored again on the filter's roll [A]
    double tc_zero_tol_m = 0.025;
    double tc_slip_tol_m = 0.025;
};

// The Beetle V2: ISM6HG256X at 45 deg about Z (both chip x and y rail with the
// roll, chip z = body z good), MMC5983MA at 200 Hz, PX100 + GVLB258. The
// magnetometer and the centripetal on; the turn counter coded and off.
inline RollThroughProfile rollThroughBeetleV2()
{
    RollThroughProfile p;
    p.name = "Beetle V2";
    p.on = true;
    p.mag_on = true;
    p.cen_on = true;
    p.tc_on = false;   // OFF: the RF rig's spinning scene first
    return p;
}

// The centripetal fit, a_across = r w^2 + c, least squares over the in-flight
// steps with the gyro good: running sums, solved when the rail comes.
struct CentripetalFit
{
    double s4 = 0.0, s2 = 0.0, sa2 = 0.0, sa = 0.0, saa = 0.0;
    double w2_min = 1.0e30, w2_max = 0.0;
    int    n = 0;
    // the solution (solve)
    bool   ok = false;
    double r = 0.0, c = 0.0, res_rms = 0.0;

    void reset() { *this = CentripetalFit(); }
    void add(double w, double a_across)
    {
        const double w2 = w * w;
        s4 += w2 * w2;
        s2 += w2;
        sa2 += a_across * w2;
        sa += a_across;
        saa += a_across * a_across;
        if (w2 < w2_min)
            w2_min = w2;
        if (w2 > w2_max)
            w2_max = w2;
        n++;
    }
    // Solve, and say whether the profile takes it
    bool solve(const RollThroughProfile& p)
    {
        ok = false;
        if (n < p.cen_fit_min_n || n < 3 || !(w2_max >= p.cen_fit_spread * w2_min))
            return false;
        const double det = s4 * n - s2 * s2;
        if (!(std::fabs(det) > 0.0))
            return false;
        r = (sa2 * n - s2 * sa) / det;
        c = (s4 * sa - s2 * sa2) / det;
        // the residual's sum of squares from the sums: sum (a - r w2 - c)^2
        const double ss = saa - 2.0 * r * sa2 - 2.0 * c * sa + r * r * s4 + 2.0 * r * c * s2 + c * c * n;
        res_rms = std::sqrt(ss > 0.0 ? ss / n : 0.0);
        ok = std::isfinite(r) && std::isfinite(c) && r >= p.cen_r_min_m && r <= p.cen_r_max_m
             && res_rms <= p.cen_fit_res_max;
        return ok;
    }
    // The rate's size from a_across (rad/s); 0 where there is none
    double rate(double a_across) const
    {
        const double x = (a_across - c) / r;
        return ok && x > 0.0 ? std::sqrt(x) : 0.0;
    }
};

// The two-band carrier turn counter, one satellite at a time: each epoch's
// change of the geometry-free carrier gf = lambda1 phi1 - lambda5 phi5 (m,
// the stage's BuiltEpoch::gf_dphi_m) on a satellite within tc_alpha_max_deg of
// the nose. Per body turn (+2 pi about the nose) gf moves g = tc_k
// sign(cos alpha) (lambda5 - lambda1); the clock, the geometry, the TCXO and
// the antenna's lever arm cancel between the bands.
//   - learn (the gyro good): each interval's change less the gyro's turns is
//     the satellite's ionosphere drift, averaged over tc_iono_tau_s;
//   - step (the roll through the rail): a satellite not anchored (new, or
//     back after a gap) is anchored on the filter's roll then; an anchored
//     one's interval, less the drift and the turns the filter predicts, is a
//     slip if it is past tc_zero_tol_m -- one band's half or whole cycle,
//     repaired, or anything else, anchored again -- and the sum since the
//     anchor gives the roll then: anchor + 2 pi sum / g.
class RollTurnCounter
{
public:
    // satellites followed at once: those within tc_alpha_max_deg of the
    // nose's axis, a few a sky (the least recently seen gives way)
    static constexpr int kSlots = 12;
    static constexpr double kC = 299792458.0;

    // One satellite's interval
    struct In
    {
        uint8_t sys, prn;
        double  gf_d_m;     // gf's change over the interval
        double  dt_s;       // the interval
        double  cos_alpha;  // its line of sight on the nose (body x)
    };
    struct Out
    {
        enum : int { kNone = 0, kAnchored = 1, kRoll = 2 };
        int    kind = kNone;
        bool   repaired = false;
        double roll_rad = 0.0;    // the roll at the epoch (kRoll)
        double sigma_rad = 0.0;   //   its 1-sigma
    };

    void reset()
    {
        for (int k = 0; k < kSlots; ++k)
            sat_[k] = Sat();
    }
    // The wavelengths: the L1 band's by system (BeiDou's B1I), the L5 band's 1176.45 MHz
    static double lambda1(int sys) { return kC / (sys == GNSS_SYS_BDS ? 1561.098e6 : 1575.42e6); }
    static double lambda5() { return kC / 1176.45e6; }
    // gf per body turn
    static double perTurn(const RollThroughProfile& p, int sys, double cos_alpha)
    {
        return p.tc_k * (cos_alpha >= 0.0 ? 1.0 : -1.0) * (lambda5() - lambda1(sys));
    }
    static bool nearAxis(const RollThroughProfile& p, double cos_alpha)
    {
        return std::fabs(cos_alpha) >= std::cos(p.tc_alpha_max_deg * 3.14159265358979323846 / 180.0);
    }

    // The gyro good: droll the gyro's roll over the interval (rad)
    void learn(const RollThroughProfile& p, const In& in, double droll)
    {
        if (!valid(in) || !nearAxis(p, in.cos_alpha))
            return;
        Sat& s = slot(in.sys, in.prn, in.dt_s);
        s.anchored = false;   // the counter starts from the rail's own anchor
        const double g = perTurn(p, in.sys, in.cos_alpha);
        const double res = in.gf_d_m - g * droll / (2.0 * 3.14159265358979323846);
        if (!(std::fabs(res) <= p.tc_zero_tol_m) || !(in.dt_s > 0.0))
            return;   // a slip: no drift in it
        const double k = in.dt_s >= p.tc_iono_tau_s ? 1.0 : in.dt_s / p.tc_iono_tau_s;
        s.drift_mps += k * (res / in.dt_s - s.drift_mps);
        s.have_drift = true;
    }

    // The roll through the rail: droll_pred the filter's roll over the
    // interval (rad), roll_then its roll at the epoch (rad, unwrapped), t the
    // epoch's time (s)
    Out step(const RollThroughProfile& p, const In& in, double droll_pred, double roll_then, double t)
    {
        Out o;
        if (!valid(in) || !nearAxis(p, in.cos_alpha))
            return o;
        Sat& s = slot(in.sys, in.prn, t);
        const double g = perTurn(p, in.sys, in.cos_alpha);
        const double drift = s.have_drift ? s.drift_mps : 0.0;
        if (!s.anchored || !(t - s.t_last <= in.dt_s + 0.05) || g * s.g < 0.0)
            return anchor(s, g, roll_then, t);
        double d = in.gf_d_m - drift * in.dt_s;
        const double res = d - g * droll_pred / (2.0 * 3.14159265358979323846);
        if (!(std::fabs(res) <= p.tc_zero_tol_m))
        {
            // one band's half or whole cycle (an L1-band step moves gf with
            // it, an L5-band one against it)
            const double l1 = lambda1(in.sys), l5 = lambda5();
            const double cand[8] = {0.5 * l1, -0.5 * l1, l1, -l1, -0.5 * l5, 0.5 * l5, -l5, l5};
            int best = -1;
            double bd = 1.0e30;
            for (int k = 0; k < 8; ++k)
            {
                const double e = std::fabs(res - cand[k]);
                if (e < bd)
                {
                    bd = e;
                    best = k;
                }
            }
            if (!(bd <= p.tc_slip_tol_m))
                return anchor(s, g, roll_then, t);
            d -= cand[best];
            o.repaired = true;
        }
        s.sum_m += d;
        s.t_last = t;
        o.kind = Out::kRoll;
        o.roll_rad = s.roll_anchor + 2.0 * 3.14159265358979323846 * s.sum_m / g;
        // both ends' noise and in-turn departure, and the drift's error since the anchor
        const double ca = std::fabs(in.cos_alpha) > 1.0 ? 1.0 : std::fabs(in.cos_alpha);
        const double alpha = std::acos(ca) * 180.0 / 3.14159265358979323846;
        const double dist = distortion(p, alpha) * std::fabs(lambda5() - lambda1(in.sys));
        const double dr = p.tc_iono_sigma_mps * (t - s.t_anchor);
        const double sig_m = std::sqrt(2.0 * p.tc_gf_sigma_m * p.tc_gf_sigma_m + 2.0 * dist * dist + dr * dr);
        o.sigma_rad = 2.0 * 3.14159265358979323846 * sig_m / std::fabs(g);
        return o;
    }

    // tc_dist_cyc at alpha (deg): linear between 10, 20 and 30, held past them
    static double distortion(const RollThroughProfile& p, double alpha_deg)
    {
        if (alpha_deg <= 10.0)
            return p.tc_dist_cyc[0];
        if (alpha_deg <= 20.0)
            return p.tc_dist_cyc[0] + (alpha_deg - 10.0) / 10.0 * (p.tc_dist_cyc[1] - p.tc_dist_cyc[0]);
        if (alpha_deg <= 30.0)
            return p.tc_dist_cyc[1] + (alpha_deg - 20.0) / 10.0 * (p.tc_dist_cyc[2] - p.tc_dist_cyc[1]);
        return p.tc_dist_cyc[2];
    }

private:
    struct Sat
    {
        bool   used = false;
        uint8_t sys = 0, prn = 0;
        uint32_t seen = 0;          // the counter's call it was last seen at
        bool   anchored = false;
        bool   have_drift = false;
        double drift_mps = 0.0;     // the ionosphere's drift of gf
        double roll_anchor = 0.0;   // the filter's roll at the anchor
        double sum_m = 0.0;         // gf's change since, less the drift and the repairs
        double g = 0.0;             // gf per turn at the anchor (its sign: the satellite's end of the nose)
        double t_anchor = 0.0, t_last = 0.0;
    };
    static bool valid(const In& in)
    {
        return in.sys <= GNSS_SYS_BDS && std::isfinite(in.gf_d_m) && std::isfinite(in.cos_alpha)
               && std::isfinite(in.dt_s);
    }
    // its slot, or a fresh one (an unused one, else the least recently seen)
    Sat& slot(uint8_t sys, uint8_t prn, double)
    {
        calls_++;
        int lru = 0;
        for (int k = 0; k < kSlots; ++k)
        {
            if (sat_[k].used && sat_[k].sys == sys && sat_[k].prn == prn)
            {
                sat_[k].seen = calls_;
                return sat_[k];
            }
            if (!sat_[k].used || (sat_[lru].used && sat_[k].seen < sat_[lru].seen))
                lru = k;
        }
        Sat& s = sat_[lru];
        s = Sat();
        s.used = true;
        s.sys = sys;
        s.prn = prn;
        s.seen = calls_;
        return s;
    }
    static Out anchor(Sat& s, double g, double roll_then, double t)
    {
        s.anchored = true;
        s.roll_anchor = roll_then;
        s.sum_m = 0.0;
        s.g = g;
        s.t_anchor = s.t_last = t;
        Out o;
        o.kind = Out::kAnchored;
        return o;
    }
    Sat      sat_[kSlots];
    uint32_t calls_ = 0;
};

// Each satellite's geometry-free carrier, the L1 band's phase (an RawObs
// with has_phase) less the L5 band's (TimedRawEpoch::l5), and its change
// since the epoch before (the stage's, into BuiltEpoch::gf): only over an
// interval both bands held their lock through -- neither flagged a slip,
// neither's lock time went back, no more than max_dt_s between.
class GfTrack
{
public:
    static constexpr int kSlots = 16;
    double max_dt_s = 1.5;

    void reset()
    {
        for (int k = 0; k < kSlots; ++k)
            sat_[k] = Sat();
    }
    // The epoch's changes into out (max of them); returns how many
    int step(const TimedRawEpoch& e, GfStep* out, int max)
    {
        calls_++;
        int n = 0;
        const double t = e.epoch.tow_s;
        for (int i = 0; i < e.n_l5; ++i)
        {
            const TimedRawEpoch::L5Carrier& c5 = e.l5[i];
            const RawObs* o1 = nullptr;
            for (int j = 0; j < e.epoch.n; ++j)
            {
                const RawObs& o = e.epoch.obs[j];
                if (o.sys == c5.sys && o.prn == c5.prn && o.band == kBandL1 && o.has_phase)
                {
                    o1 = &o;
                    break;
                }
            }
            if (o1 == nullptr)
                continue;
            Sat& s = slot(c5.sys, c5.prn);
            const double gf = o1->phase_m - c5.phase_m;
            const double dt = t - s.t;
            const bool held = s.have && !c5.slip && dt > 0.0 && dt <= max_dt_s && o1->lock_ms >= s.lock1
                              && c5.lock_ms >= s.lock5;
            if (held && n < max)
            {
                GfStep& g = out[n++];
                g.sys = c5.sys;
                g.prn = c5.prn;
                g.dt_s = static_cast<float>(dt);
                g.gf_d_m = gf - s.gf;
            }
            s.have = true;
            s.gf = gf;
            s.t = t;
            s.lock1 = o1->lock_ms;
            s.lock5 = c5.lock_ms;
        }
        return n;
    }

private:
    struct Sat
    {
        bool     used = false, have = false;
        uint8_t  sys = 0, prn = 0;
        uint32_t seen = 0;
        double   gf = 0.0, t = 0.0;
        uint32_t lock1 = 0, lock5 = 0;
    };
    Sat& slot(uint8_t sys, uint8_t prn)
    {
        int lru = 0;
        for (int k = 0; k < kSlots; ++k)
        {
            if (sat_[k].used && sat_[k].sys == sys && sat_[k].prn == prn)
            {
                sat_[k].seen = calls_;
                return sat_[k];
            }
            if (!sat_[k].used || (sat_[lru].used && sat_[k].seen < sat_[lru].seen))
                lru = k;
        }
        Sat& s = sat_[lru];
        s = Sat();
        s.used = true;
        s.sys = sys;
        s.prn = prn;
        s.seen = calls_;
        return s;
    }
    Sat      sat_[kSlots];
    uint32_t calls_ = 0;
};

}  // namespace gnss_raw

#endif  // RAW_GNSS_ROLL_THROUGH_H
