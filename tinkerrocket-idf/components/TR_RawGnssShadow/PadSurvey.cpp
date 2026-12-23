// PadSurvey.cpp — see PadSurvey.h
#include "PadSurvey.h"

#include <cmath>

#include "TR_RawGnssEKF.h"

namespace gnss_raw
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

// The median of v[0..n) (sorted in place; the mean of the middle two for an even count).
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

// Solve the n x n system a x = b in place (Gaussian elimination, partial
// pivoting); false if it is singular.
bool solve(double a[6][6], double b[6], int n, double x[6])
{
    for (int c = 0; c < n; ++c)
    {
        int p = c;
        for (int r = c + 1; r < n; ++r)
            if (std::fabs(a[r][c]) > std::fabs(a[p][c]))
                p = r;
        if (std::fabs(a[p][c]) < 1.0e-9)
            return false;
        if (p != c)
        {
            for (int k = 0; k < n; ++k)
            {
                const double t = a[c][k];
                a[c][k] = a[p][k];
                a[p][k] = t;
            }
            const double t = b[c];
            b[c] = b[p];
            b[p] = t;
        }
        for (int r = c + 1; r < n; ++r)
        {
            const double f = a[r][c] / a[c][c];
            for (int k = c; k < n; ++k)
                a[r][k] -= f * a[c][k];
            b[r] -= f * b[c];
        }
    }
    for (int r = n - 1; r >= 0; --r)
    {
        double s = b[r];
        for (int k = r + 1; k < n; ++k)
            s -= a[r][k] * x[k];
        x[r] = s / a[r][r];
    }
    return true;
}

}  // namespace

double PadSurvey::towDiff(double a, double b)
{
    double d = a - b;
    if (d < -302400.0)
        d += 604800.0;
    else if (d > 302400.0)
        d -= 604800.0;
    return d;
}

void PadSurvey::reset()
{
    for (auto& sys : sat_)
        for (Sat& s : sys)
            s = Sat();
    have_pad_ = false;
    sum_ = Summary();
}

void PadSurvey::observe(const RawMeas* m, int n, const double* lock_age_s, double tow_s, const double pad[3])
{
    observeBegin(m, n, lock_age_s, tow_s, pad);
    while (observeStep())
    {
    }
}

void PadSurvey::observeBegin(const RawMeas* m, int n, const double* lock_age_s, double tow_s, const double pad[3])
{
    if (have_pad_)
    {
        const double d0 = pad[0] - pad_[0], d1 = pad[1] - pad_[1], d2 = pad[2] - pad_[2];
        if (d0 * d0 + d1 * d1 + d2 * d2 > cfg_.pad_move_m * cfg_.pad_move_m)
            reset();
    }
    for (int a = 0; a < 3; ++a)
        pad_[a] = pad[a];
    have_pad_ = true;
    obs_ = Obs();
    obs_.m = m;
    obs_.n = n;
    obs_.lock_age_s = lock_age_s;
    obs_.tow_s = tow_s;
    obs_.step = kStepResid;
}

bool PadSurvey::observeStep()
{
    Obs& o = obs_;
    switch (o.step)
    {
    case kStepResid:
        // each settled satellite's residual against the pad
        if (o.k < o.n && o.nr < RawEpoch::kMaxObs)
        {
            residOne(o.k++);
            if (o.k < o.n && o.nr < RawEpoch::kMaxObs)
                return true;
        }
        o.step = kStepClock;
        o.k = 0;
        return true;
    case kStepClock:
        // per system, the clock and its offset
        clockOf(o.k++);
        if (o.k >= kSys)
        {
            o.step = kStepUpdate;
            o.k = 0;
        }
        return true;
    case kStepUpdate:
        if (o.k < o.nr)
            updateOne(o.k++);
        if (o.k >= o.nr)
        {
            o.step = kStepSums;
            o.k = 0;
        }
        return true;
    case kStepSums:
        if (o.k < o.nr)
            sumsOne(o.k++);
        if (o.k >= o.nr)
            o.step = kStepFit;
        return true;
    case kStepFit:
        fitAndSummary();
        o.step = kStepDone;
        return false;
    default:
        return false;
    }
}

void PadSurvey::residOne(int i)
{
    Obs& o = obs_;
    const RawMeas& mi = o.m[i];
    // (an own-band L5 code is a second range of its satellite: the survey keeps the L1 band's)
    if (!mi.has_pr || mi.pr_own || mi.sys >= kSys || mi.prn >= kPrn)
        return;
    o.tracked++;
    Sat& s = sat_[mi.sys][mi.prn];
    const bool relocked = s.seen && towDiff(o.tow_s, s.last_obs) > cfg_.gap_s;
    const bool young = o.lock_age_s != nullptr && o.lock_age_s[i] < cfg_.settle_s;
    if (relocked || young)
        s = Sat();
    s.seen = true;
    s.last_obs = o.tow_s;
    if (young)
    {
        o.settling++;
        return;
    }
    Resid& rk = res_[o.nr++];
    rk.sys = mi.sys;
    rk.prn = mi.prn;
    rk.res = mi.pr - sagnacRange(mi, pad_);
    double d = 0.0;
    for (int a = 0; a < 3; ++a)
    {
        rk.u[a] = mi.sat_pos[a] - pad_[a];
        d += rk.u[a] * rk.u[a];
    }
    d = std::sqrt(d);
    for (int a = 0; a < 3; ++a)
        rk.u[a] /= d;
}

// The system's clock: the median of the residuals less their corrections,
// over the satellites in use (else those started, else all). Each system's
// satellites are its own, so every clock can be taken before any update.
void PadSurvey::clockOf(int sys)
{
    Obs& o = obs_;
    double v[RawEpoch::kMaxObs];
    int nv = 0;
    for (int pass = 0; pass < 3 && nv == 0; ++pass)
        for (int k = 0; k < o.nr; ++k)
        {
            if (res_[k].sys != sys)
                continue;
            const Sat& s = sat_[sys][res_[k].prn];
            if (pass == 0 ? usable(s) : (pass == 1 ? s.n > 0 : true))
                v[nv++] = res_[k].res - s.corr;
        }
    o.have_b[sys] = nv > 0;
    if (nv > 0)
        o.b[sys] = median(v, nv);
}

void PadSurvey::updateOne(int k)
{
    Obs& o = obs_;
    const int sys = res_[k].sys;
    if (!o.have_b[sys])
        return;
    Sat& s = sat_[sys][res_[k].prn];
    const double x = res_[k].res - o.b[sys];
    if (s.n == 0)
    {
        s.corr = x;
        s.first = s.last_upd = o.tow_s;
        s.n = 1;
        return;
    }
    if (usable(s) && std::fabs(x - s.corr) > cfg_.max_resid_m)
        return;
    const double dt = towDiff(o.tow_s, s.last_upd);
    const double cum = 1.0 / static_cast<double>(s.n + 1);
    const double ew = 1.0 - std::exp(-(dt > 0.0 ? dt : 0.0) / cfg_.tau_s);
    s.corr += (cum > ew ? cum : ew) * (x - s.corr);
    s.n++;
    s.last_upd = o.tow_s;
}

// A residual's part of the summary (how many are in use, and their spread
// about each system's mean) and of where the corrections in use put the pad:
// corr = clock(system) - u . dp, dp the offset from the receiver's average,
// by least squares, a clock per system seen.
void PadSurvey::sumsOne(int k)
{
    Obs& o = obs_;
    const int sys = res_[k].sys;
    const Sat& s = sat_[sys][res_[k].prn];
    if (!usable(s))
        return;
    o.sum[sys] += s.corr;
    o.sum2[sys] += s.corr * s.corr;
    o.nk[sys]++;
    if (o.col[sys] < 0)
        o.col[sys] = o.nu++;
    double row[6] = {-res_[k].u[0], -res_[k].u[1], -res_[k].u[2], 0.0, 0.0, 0.0};
    row[o.col[sys]] = 1.0;
    for (int i = 0; i < o.nu; ++i)
    {
        o.rhs[i] += row[i] * s.corr;
        for (int j = 0; j < o.nu; ++j)
            o.nrm[i][j] += row[i] * row[j];
    }
    o.nused++;
}

// The fit (it needs two satellites more than unknowns) and the summary.
void PadSurvey::fitAndSummary()
{
    Obs& o = obs_;
    int used = 0;
    double ss = 0.0;
    for (int sys = 0; sys < kSys; ++sys)
        if (o.nk[sys] > 0)
        {
            ss += o.sum2[sys] - o.sum[sys] * o.sum[sys] / o.nk[sys];
            used += o.nk[sys];
        }
    double x[6] = {};
    sum_.pad_ok = false;
    sum_.pad_offset_m = 0.0f;
    if (o.nused >= o.nu + 2 && solve(o.nrm, o.rhs, o.nu, x))
    {
        const double off = std::sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]);
        sum_.pad_offset_m = static_cast<float>(off);
        sum_.pad_ok = off <= cfg_.max_pad_offset_m;
    }

    auto u8 = [](int v) { return static_cast<uint8_t>(v > 255 ? 255 : v); };
    sum_.tracked = u8(o.tracked);
    sum_.settling = u8(o.settling);
    sum_.corrected = u8(used);
    sum_.rms_m = used > 0 ? static_cast<float>(std::sqrt((ss > 0.0 ? ss : 0.0) / used)) : 0.0f;
    sum_.last_tow_s = o.tow_s;
}

int PadSurvey::correct(RawMeas* m, int n, const double r[3]) const
{
    if (!correctBegin(m, n))
        return 0;
    const double rn = std::sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
    int k = 0;
    for (int i = 0; i < n; ++i)
        k += correctOne(m[i], r, rn);
    return k;
}

bool PadSurvey::correctBegin(const RawMeas* m, int n) const
{
    // a pad the raw measurements do not vouch for corrects nothing
    if (!sum_.pad_ok)
        return false;
    // with none in use every satellite keeps the same ionosphere, much of it
    // common, which the filter's clock takes up: the measurements are left as
    // they were (phase 4's shadow), not all widened alike
    for (int i = 0; i < n; ++i)
        if (m[i].has_pr && !m[i].pr_own && m[i].sys < kSys && m[i].prn < kPrn && usable(sat_[m[i].sys][m[i].prn]))
            return true;
    return false;
}

int PadSurvey::correctOne(RawMeas& mi, const double r[3], double rn) const
{
    // (an own-band L5 code is built only with the broadcast ionosphere, where nothing is corrected here:
    // RawMeasBuilder's ownCode)
    if (!mi.has_pr || mi.pr_own || mi.sys >= kSys || mi.prn >= kPrn)
        return 0;
    const Sat& s = sat_[mi.sys][mi.prn];
    if (usable(s))
    {
        mi.pr -= s.corr;
        return 1;
    }
    // no correction: the ionosphere it keeps, by Klobuchar's obliquity
    // factor at its elevation (geocentric: within a fifth of a degree)
    double d[3], dn = 0.0, dot = 0.0;
    for (int a = 0; a < 3; ++a)
    {
        d[a] = mi.sat_pos[a] - r[a];
        dn += d[a] * d[a];
        dot += d[a] * r[a];
    }
    dn = std::sqrt(dn);
    double sin_el = (dn > 0.0 && rn > 0.0) ? dot / (dn * rn) : 1.0;
    sin_el = sin_el > 1.0 ? 1.0 : (sin_el < 0.0 ? 0.0 : sin_el);
    const double e = 0.53 - std::asin(sin_el) / kPi;
    const double extra = static_cast<double>(cfg_.iono_zenith_m) * (1.0 + 16.0 * e * e * e);
    const double sc = static_cast<double>(mi.sigma_pr_corr);
    mi.sigma_pr_corr = static_cast<float>(std::sqrt(sc * sc + extra * extra));
    return 0;
}

bool PadSurvey::correction(int sys, int prn, double& corr_m) const
{
    if (sys < 0 || sys >= kSys || prn < 0 || prn >= kPrn)
        return false;
    const Sat& s = sat_[sys][prn];
    if (!usable(s))
        return false;
    corr_m = s.corr;
    return true;
}

}  // namespace gnss_raw
