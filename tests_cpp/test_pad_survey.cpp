// Host tests for the GNSS pad survey (#1600 phase 5, PadSurvey.h): each
// satellite's pad correction, against a pad whose pseudoranges carry a
// per-satellite bias (the ionosphere it stands for), a receiver clock that
// wanders and steps, and noise -- what it recovers, when a satellite counts,
// a relock, a satellite rising late, a refused residual, the pad moving, and
// correct() in flight.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

#include "PadSurvey.h"
#include "TR_RawGnssEKF.h"
#include "gnss/types.h"

using gnss_raw::PadSurvey;
using gnss_raw::RawMeas;

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
// the pad: the bench fix of tests_cpp/fixtures/raw_meas_golden.h
const double kPad[3] = {1251903.5764443001, -4769240.891127206, 4033008.234123381};
constexpr double kTow0 = 345600.0;     // Thursday 00:00 of the GPS week

struct Sv
{
    uint8_t sys, prn;
    double az, el;   // deg
    double bias;     // m: the ionosphere and the rest the pseudorange carries
};

// The satellites: GPS, Galileo, BeiDou around the sky (geocentric
// elevations, as correct() reckons them).
std::vector<Sv> sky()
{
    return {
        {GNSS_SYS_GPS, 5, 40, 75, 4.1},  {GNSS_SYS_GPS, 10, 130, 35, 6.3},
        {GNSS_SYS_GPS, 18, 220, 20, 8.8}, {GNSS_SYS_GPS, 20, 310, 50, 5.0},
        {GNSS_SYS_GPS, 23, 10, 12, 11.2}, {GNSS_SYS_GPS, 27, 270, 28, 7.4},
        {GNSS_SYS_GAL, 4, 80, 60, 4.9},   {GNSS_SYS_GAL, 9, 190, 40, 6.0},
        {GNSS_SYS_GAL, 31, 350, 25, 7.9}, {GNSS_SYS_BDS, 22, 150, 65, 4.6},
        {GNSS_SYS_BDS, 37, 240, 33, 6.8},
    };
}

void basis(const double r[3], double e[3], double n[3], double u[3])
{
    const double rn = std::sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
    for (int a = 0; a < 3; ++a)
        u[a] = r[a] / rn;
    const double h = std::sqrt(r[0] * r[0] + r[1] * r[1]);
    e[0] = -r[1] / h;
    e[1] = r[0] / h;
    e[2] = 0.0;
    n[0] = u[1] * e[2] - u[2] * e[1];
    n[1] = u[2] * e[0] - u[0] * e[2];
    n[2] = u[0] * e[1] - u[1] * e[0];
}

RawMeas satAt(const Sv& s, const double pad[3])
{
    double e[3], n[3], u[3];
    basis(pad, e, n, u);
    const double az = s.az * kDeg, el = s.el * kDeg, d = 2.2e7;
    RawMeas m{};
    m.sys = s.sys;
    m.prn = s.prn;
    m.has_pr = m.has_rr = true;
    for (int a = 0; a < 3; ++a)
        m.sat_pos[a] = pad[a] + d * (std::cos(el) * std::sin(az) * e[a] + std::cos(el) * std::cos(az) * n[a]
                                     + std::sin(el) * u[a]);
    m.sigma_pr = 1.0f;
    m.sigma_pr_corr = 2.0f;
    m.tau_pr = 15.0f;
    return m;
}

// One epoch: each satellite's pseudorange from the pad, with the receiver
// clock, its system's offset, its bias and noise.
std::vector<RawMeas> epoch(const std::vector<Sv>& svs, const double pad[3], double clock_m, double noise_m,
                           std::mt19937& rng)
{
    std::normal_distribution<double> g(0.0, 1.0);
    const double isb[3] = {0.0, 12.5, -31.0};
    std::vector<RawMeas> out;
    for (const Sv& s : svs)
    {
        RawMeas m = satAt(s, pad);
        m.pr = gnss_raw::sagnacRange(m, pad) + clock_m + isb[s.sys] + s.bias + noise_m * g(rng);
        out.push_back(m);
    }
    return out;
}

// The corrections against the biases, each system's constant taken out.
double worstCorrectionError(const PadSurvey& ps, const std::vector<Sv>& svs)
{
    double worst = 0.0;
    for (int sys = 0; sys < 3; ++sys)
    {
        double dsum = 0.0;
        int k = 0;
        for (const Sv& s : svs)
        {
            double c;
            if (s.sys == sys && ps.correction(s.sys, s.prn, c))
            {
                dsum += c - s.bias;
                k++;
            }
        }
        if (k == 0)
            continue;
        const double off = dsum / k;
        for (const Sv& s : svs)
        {
            double c;
            if (s.sys == sys && ps.correction(s.sys, s.prn, c))
                worst = std::max(worst, std::fabs(c - s.bias - off));
        }
    }
    return worst;
}

std::vector<double> ages(size_t n, double a)
{
    return std::vector<double>(n, a);
}

}  // namespace

TEST(PadSurvey, RecoversEachSatellitesBiasThroughAWanderingClock)
{
    const std::vector<Sv> svs = sky();
    PadSurvey ps;
    std::mt19937 rng(7);
    // the receiver clock drifts 30 m/s and steps once by a millisecond and a bit
    for (int k = 0; k < 300; ++k)
    {
        const double clock = 1.0e5 + 30.0 * k + (k >= 140 ? 299792.458 + 17.0 : 0.0);
        auto m = epoch(svs, kPad, clock, 1.0, rng);
        ps.observe(m.data(), static_cast<int>(m.size()), ages(m.size(), 600.0).data(), kTow0 + k, kPad);
    }
    EXPECT_EQ(ps.summary().tracked, svs.size());
    EXPECT_EQ(ps.summary().settling, 0);
    EXPECT_EQ(ps.summary().corrected, svs.size());
    // 1 m of white noise over a 120 s average: a tenth of a metre or so
    EXPECT_LT(worstCorrectionError(ps, svs), 0.35);
    // their spread about each system's mean is the biases' own
    double ss = 0.0;
    for (int sys = 0; sys < 3; ++sys)
    {
        double sum = 0.0, sum2 = 0.0;
        int k = 0;
        for (const Sv& s : svs)
            if (s.sys == sys)
            {
                sum += s.bias;
                sum2 += s.bias * s.bias;
                k++;
            }
        ss += sum2 - sum * sum / k;
    }
    EXPECT_NEAR(ps.summary().rms_m, std::sqrt(ss / svs.size()), 0.15);
    EXPECT_EQ(ps.summary().last_tow_s, kTow0 + 299);
}

// An L5-band code fused as its own band's (RawMeas::pr_own) is a second range of its satellite: the survey
// neither counts nor learns from it, and corrects nothing on it (it is built only with the broadcast ionosphere).
// With such rows beside the L1 band's, off by the receiver's 50 m between the bands, the survey is the one
// without them, bit for bit.
TEST(PadSurvey, AnOwnBandL5CodeIsLeftOutAndLeftAlone)
{
    const std::vector<Sv> svs = sky();
    PadSurvey ps, ref;
    std::mt19937 rng(11), rng_ref(11);
    for (int k = 0; k < 300; ++k)
    {
        auto r = epoch(svs, kPad, 1.0e5 + 30.0 * k, 1.0, rng_ref);
        auto m = epoch(svs, kPad, 1.0e5 + 30.0 * k, 1.0, rng);
        const size_t n = m.size();
        for (size_t i = 0; i < n; ++i)
        {
            RawMeas t = m[i];
            t.band = gnss_raw::kBandL5;
            t.pr_own = true;
            t.pr -= 50.0 + 3.0 * static_cast<double>(i);
            m.push_back(t);
        }
        ps.observe(m.data(), static_cast<int>(m.size()), ages(m.size(), 600.0).data(), kTow0 + k, kPad);
        ref.observe(r.data(), static_cast<int>(r.size()), ages(r.size(), 600.0).data(), kTow0 + k, kPad);
        if (k == 299)
        {
            const auto before = m;
            const int nc = ps.correct(m.data(), static_cast<int>(m.size()), kPad);
            EXPECT_EQ(nc, ref.correct(r.data(), static_cast<int>(r.size()), kPad));
            EXPECT_EQ(nc, static_cast<int>(svs.size()));
            for (size_t i = 0; i < m.size(); ++i)
            {
                if (i < n)
                    EXPECT_EQ(m[i].pr, r[i].pr);
                else
                {
                    EXPECT_EQ(m[i].pr, before[i].pr);
                    EXPECT_EQ(m[i].sigma_pr_corr, before[i].sigma_pr_corr);
                }
            }
        }
    }
    EXPECT_EQ(ps.summary().tracked, svs.size());
    EXPECT_EQ(ps.summary().corrected, ref.summary().corrected);
    EXPECT_EQ(ps.summary().rms_m, ref.summary().rms_m);
    for (const Sv& s : svs)
    {
        double c = 0.0, cr = 1.0;
        ASSERT_TRUE(ps.correction(s.sys, s.prn, c));
        ASSERT_TRUE(ref.correction(s.sys, s.prn, cr));
        EXPECT_EQ(c, cr);
    }
}

// #1626 K3: the survey a piece at a time (the navigation filter's epoch
// job, a piece a unit) -- each piece one measurement's residual, one
// system's clock, or one residual's update or sums, then the fit -- is
// observe() bit for bit: through settling, a satellite on two bands, a gap
// (its relock), an epoch with nothing, and the pad moving. And correct() a
// measurement at a time is correct().
TEST(PadSurvey, APieceAtATimeIsTheWholeEpochBitForBit)
{
    const std::vector<Sv> svs = sky();
    PadSurvey whole, part;
    std::mt19937 rng(3);
    double pad[3] = {kPad[0], kPad[1], kPad[2]};
    int corrected_epochs = 0, vouched = 0;
    for (int k = 0; k < 260; ++k)
    {
        if (k == 200)
            pad[2] += 30.0;                       // the pad moves: both start over
        auto m = epoch(svs, pad, 1.0e5 + 30.0 * k, 1.0, rng);
        RawMeas l5 = m[1];                        // G10 on a second band too, a few metres off
        l5.band = gnss_raw::kBandL5;
        l5.pr += 3.0;
        m.push_back(l5);
        if (k >= 100 && k < 104)
            m.erase(m.begin() + 4);               // G23 gone 4 s: a relock when it is back
        if (k == 150)
            m.clear();                            // an epoch with nothing
        const int n = static_cast<int>(m.size());
        const std::vector<double> age = ages(m.size(), 20.0 + k);   // settling for the first 30 s
        const double tow = kTow0 + k;
        whole.observe(m.data(), n, age.data(), tow, pad);
        part.observeBegin(m.data(), n, age.data(), tow, pad);
        int pieces = 1;
        while (part.observeStep())
            pieces++;
        // a residual a measurement, 3 clocks, an update and sums a residual, the fit
        EXPECT_LE(pieces, 3 * std::max(n, 1) + 4) << k;
        EXPECT_GE(pieces, std::max(n, 1) + 6) << k;
        const PadSurvey::Summary& a = whole.summary();
        const PadSurvey::Summary& b = part.summary();
        EXPECT_EQ(b.tracked, a.tracked) << k;
        EXPECT_EQ(b.settling, a.settling) << k;
        EXPECT_EQ(b.corrected, a.corrected) << k;
        EXPECT_EQ(b.rms_m, a.rms_m) << k;
        EXPECT_EQ(b.pad_ok, a.pad_ok) << k;
        EXPECT_EQ(b.pad_offset_m, a.pad_offset_m) << k;
        EXPECT_EQ(b.last_tow_s, a.last_tow_s) << k;
        for (const Sv& sv : svs)
        {
            double ca = 0.0, cb = 0.0;
            const bool ha = whole.correction(sv.sys, sv.prn, ca), hb = part.correction(sv.sys, sv.prn, cb);
            EXPECT_EQ(hb, ha) << k;
            EXPECT_EQ(cb, ca) << k;
        }
        // correct(), all at once and a measurement at a time, 100 m above the pad
        const double r[3] = {pad[0] * 1.0000157, pad[1] * 1.0000157, pad[2] * 1.0000157};
        auto ma = m, mb = m;
        const int ka = whole.correct(ma.data(), n, r);
        int kb = 0;
        if (part.correctBegin(mb.data(), n))
        {
            const double rn = std::sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
            for (int i = 0; i < n; ++i)
                kb += part.correctOne(mb[i], r, rn);
        }
        EXPECT_EQ(kb, ka) << k;
        for (int i = 0; i < n; ++i)
        {
            EXPECT_EQ(mb[i].pr, ma[i].pr) << k << " " << i;
            EXPECT_EQ(mb[i].sigma_pr_corr, ma[i].sigma_pr_corr) << k << " " << i;
        }
        corrected_epochs += ka > 0 ? 1 : 0;
        vouched += a.pad_ok ? 1 : 0;
    }
    // it reached its corrections, before and after the pad moved
    EXPECT_GT(corrected_epochs, 150);
    EXPECT_GT(vouched, 150);
    EXPECT_GT(whole.summary().corrected, 0);
}

TEST(PadSurvey, ASatelliteCountsOnceSettledAndInUseAfterMinSpan)
{
    const std::vector<Sv> svs = sky();
    PadSurvey ps;
    std::mt19937 rng(1);
    const PadSurvey::Config& c = ps.config();
    // locked 10 s when the survey starts
    for (int k = 0; k < 120; ++k)
    {
        auto m = epoch(svs, kPad, 0.0, 0.5, rng);
        const double age = 10.0 + k;
        ps.observe(m.data(), static_cast<int>(m.size()), ages(m.size(), age).data(), kTow0 + k, kPad);
        if (age < c.settle_s)
        {
            EXPECT_EQ(ps.summary().settling, svs.size()) << k;
            EXPECT_EQ(ps.summary().corrected, 0) << k;
        }
        else if (age - c.settle_s < c.min_span_s)
        {
            EXPECT_EQ(ps.summary().settling, 0) << k;
            EXPECT_EQ(ps.summary().corrected, 0) << k;
        }
        else
        {
            EXPECT_EQ(ps.summary().corrected, svs.size()) << k;
        }
    }
}

// #1789: the time of week wraps from 604800 to 0 at the GPS week turn (00:00
// GPS Sunday: late Saturday afternoon on the US West Coast, evening in the
// East). A satellite tracked across it kept the first time of its span from
// before the turn, so the span read about -604800 s and the satellite was
// unusable for the rest of its pass: with none usable the survey corrected
// nothing.
namespace
{
double towOf(double t) { return std::fmod(t, 604800.0); }
}  // namespace

TEST(PadSurvey, KeepsItsCorrectionsAcrossTheGpsWeekTurn)
{
    const std::vector<Sv> svs = sky();
    PadSurvey ps;
    std::mt19937 rng(11);
    const PadSurvey::Config& c = ps.config();
    // ten minutes either side of the turn, every satellite settled
    for (int k = 0; k < 1200; ++k)
    {
        const double tow = towOf(604200.0 + k);
        auto m = epoch(svs, kPad, 0.0, 0.5, rng);
        ps.observe(m.data(), static_cast<int>(m.size()), ages(m.size(), 600.0 + k).data(), tow, kPad);
        if (k >= c.min_span_s)
        {
            ASSERT_EQ(ps.summary().corrected, svs.size()) << "tow " << tow;
            ASSERT_TRUE(ps.summary().pad_ok) << "tow " << tow;
        }
    }
    EXPECT_LT(ps.summary().last_tow_s, 700.0) << "into the new week";
    EXPECT_LT(worstCorrectionError(ps, svs), 0.35);
    auto m = epoch(svs, kPad, 0.0, 0.5, rng);
    EXPECT_EQ(ps.correct(m.data(), static_cast<int>(m.size()), kPad), static_cast<int>(svs.size()))
        << "the corrections still applied after the turn";
}

TEST(PadSurvey, ASatelliteStartedJustBeforeTheTurnIsUsedOnceItsSpanIsDone)
{
    const std::vector<Sv> svs = sky();
    PadSurvey ps;
    std::mt19937 rng(12);
    const PadSurvey::Config& c = ps.config();
    // the survey starts 10 s before the turn; its span ends 20 s after
    for (int k = 0; k <= 60; ++k)
    {
        const double tow = towOf(604790.0 + k);
        auto m = epoch(svs, kPad, 0.0, 0.5, rng);
        ps.observe(m.data(), static_cast<int>(m.size()), ages(m.size(), 600.0 + k).data(), tow, kPad);
        if (k < c.min_span_s)
            EXPECT_EQ(ps.summary().corrected, 0) << k;
        else
            EXPECT_EQ(ps.summary().corrected, svs.size()) << k;
    }
}

TEST(PadSurvey, AGapAcrossTheWeekTurnIsStillARelock)
{
    // a satellite last seen at 604799 and next at 3 has been away 4 s, past
    // gap_s: it starts over, as on any other day
    const std::vector<Sv> svs = sky();
    PadSurvey ps;
    std::mt19937 rng(13);
    for (int k = 0; k < 60; ++k)
    {
        auto m = epoch(svs, kPad, 0.0, 0.5, rng);
        ps.observe(m.data(), static_cast<int>(m.size()), ages(m.size(), 600.0 + k).data(), towOf(604740.0 + k), kPad);
    }
    ASSERT_EQ(ps.summary().corrected, svs.size());
    auto m = epoch(svs, kPad, 0.0, 0.5, rng);
    ps.observe(m.data(), static_cast<int>(m.size()), ages(m.size(), 664.0).data(), 3.0, kPad);
    EXPECT_GT(ps.config().gap_s, 1.0);
    EXPECT_EQ(ps.summary().corrected, 0) << "every satellite started over";
}

TEST(PadSurvey, ARelockStartsASatelliteOver)
{
    const std::vector<Sv> svs = sky();
    PadSurvey ps;
    std::mt19937 rng(2);
    int k = 0;
    for (; k < 100; ++k)
    {
        auto m = epoch(svs, kPad, 0.0, 0.5, rng);
        ps.observe(m.data(), static_cast<int>(m.size()), ages(m.size(), 600.0).data(), kTow0 + k, kPad);
    }
    double c;
    ASSERT_TRUE(ps.correction(GNSS_SYS_GPS, 18, c));
    // G18 missing for 3 epochs: back, it has relocked
    std::vector<Sv> less;
    for (const Sv& s : svs)
        if (!(s.sys == GNSS_SYS_GPS && s.prn == 18))
            less.push_back(s);
    for (; k < 103; ++k)
    {
        auto m = epoch(less, kPad, 0.0, 0.5, rng);
        ps.observe(m.data(), static_cast<int>(m.size()), ages(m.size(), 600.0).data(), kTow0 + k, kPad);
    }
    EXPECT_TRUE(ps.correction(GNSS_SYS_GPS, 18, c));   // frozen while it is away
    auto m = epoch(svs, kPad, 0.0, 0.5, rng);
    ps.observe(m.data(), static_cast<int>(m.size()), ages(m.size(), 600.0).data(), kTow0 + k, kPad);
    EXPECT_FALSE(ps.correction(GNSS_SYS_GPS, 18, c));
    EXPECT_EQ(ps.summary().corrected, svs.size() - 1);
}

TEST(PadSurvey, ASatelliteRisingLateTakesTheOthersReference)
{
    std::vector<Sv> svs = sky();
    const Sv late = svs.back();          // C37
    svs.pop_back();
    PadSurvey ps;
    std::mt19937 rng(3);
    std::vector<Sv> all = svs;
    all.push_back(late);
    for (int k = 0; k < 400; ++k)
    {
        const bool up = k >= 150;
        auto m = epoch(up ? all : svs, kPad, 5.0e4 - 11.0 * k, 0.8, rng);
        std::vector<double> age(m.size(), 600.0);
        if (up)
            age.back() = 60.0 + (k - 150);   // settled, as it rises
        ps.observe(m.data(), static_cast<int>(m.size()), age.data(), kTow0 + k, kPad);
    }
    double c22, c37;
    ASSERT_TRUE(ps.correction(GNSS_SYS_BDS, 22, c22));
    ASSERT_TRUE(ps.correction(GNSS_SYS_BDS, 37, c37));
    // on C22's reference: their difference is their biases'
    EXPECT_NEAR(c37 - c22, late.bias - 4.6, 0.3);
    EXPECT_LT(worstCorrectionError(ps, all), 0.4);
}

TEST(PadSurvey, ARefusedResidualLeavesTheCorrection)
{
    const std::vector<Sv> svs = sky();
    PadSurvey ps;
    std::mt19937 rng(4);
    int k = 0;
    for (; k < 100; ++k)
    {
        auto m = epoch(svs, kPad, 0.0, 0.0, rng);
        ps.observe(m.data(), static_cast<int>(m.size()), ages(m.size(), 600.0).data(), kTow0 + k, kPad);
    }
    double before, after;
    ASSERT_TRUE(ps.correction(GNSS_SYS_GPS, 23, before));
    auto m = epoch(svs, kPad, 0.0, 0.0, rng);
    for (RawMeas& x : m)
        if (x.sys == GNSS_SYS_GPS && x.prn == 23)
            x.pr += 120.0;
    ps.observe(m.data(), static_cast<int>(m.size()), ages(m.size(), 600.0).data(), kTow0 + k, kPad);
    ASSERT_TRUE(ps.correction(GNSS_SYS_GPS, 23, after));
    EXPECT_NEAR(after, before, 1e-9);
}

TEST(PadSurvey, ThePadMovingStartsItOver)
{
    const std::vector<Sv> svs = sky();
    PadSurvey ps;
    std::mt19937 rng(5);
    int k = 0;
    for (; k < 100; ++k)
    {
        auto m = epoch(svs, kPad, 0.0, 0.5, rng);
        ps.observe(m.data(), static_cast<int>(m.size()), ages(m.size(), 600.0).data(), kTow0 + k, kPad);
    }
    EXPECT_EQ(ps.summary().corrected, svs.size());
    // the averaged fix creeping by 5 m is not a move
    const double creep[3] = {kPad[0] + 3.0, kPad[1] - 3.0, kPad[2] + 2.5};
    auto m = epoch(svs, creep, 0.0, 0.5, rng);
    ps.observe(m.data(), static_cast<int>(m.size()), ages(m.size(), 600.0).data(), kTow0 + k++, creep);
    EXPECT_EQ(ps.summary().corrected, svs.size());
    const double moved[3] = {creep[0] + 30.0, creep[1], creep[2]};
    m = epoch(svs, moved, 0.0, 0.5, rng);
    ps.observe(m.data(), static_cast<int>(m.size()), ages(m.size(), 600.0).data(), kTow0 + k, moved);
    EXPECT_EQ(ps.summary().corrected, 0);
}

TEST(PadSurvey, CorrectTakesTheCorrectionOutOrWidensTheSigma)
{
    std::vector<Sv> svs = sky();
    PadSurvey ps;
    std::mt19937 rng(6);
    for (int k = 0; k < 100; ++k)
    {
        auto m = epoch(svs, kPad, 0.0, 0.0, rng);
        ps.observe(m.data(), static_cast<int>(m.size()), ages(m.size(), 600.0).data(), kTow0 + k, kPad);
    }
    // in flight: two satellites risen since, one at the zenith, one at 5 degrees
    svs.push_back({GNSS_SYS_GPS, 30, 0, 90, 3.0});
    svs.push_back({GNSS_SYS_GAL, 12, 90, 5, 14.0});
    auto m = epoch(svs, kPad, 0.0, 0.0, rng);
    const std::vector<RawMeas> before = m;
    EXPECT_EQ(ps.correct(m.data(), static_cast<int>(m.size()), kPad), static_cast<int>(svs.size()) - 2);
    for (size_t i = 0; i + 2 < m.size(); ++i)
    {
        double c;
        ASSERT_TRUE(ps.correction(m[i].sys, m[i].prn, c));
        EXPECT_DOUBLE_EQ(m[i].pr, before[i].pr - c);
        EXPECT_EQ(m[i].sigma_pr_corr, before[i].sigma_pr_corr);
    }
    // the zenith one keeps 5 m (the obliquity factor is 1), the low one ~3x that
    const RawMeas& z = m[m.size() - 2];
    const RawMeas& lo = m.back();
    EXPECT_EQ(z.pr, before[m.size() - 2].pr);
    EXPECT_NEAR(z.sigma_pr_corr, std::sqrt(4.0 + 25.0), 0.01);
    const double e = 0.53 - 5.0 / 180.0;
    const double f = 1.0 + 16.0 * e * e * e;
    EXPECT_NEAR(lo.sigma_pr_corr, std::sqrt(4.0 + 25.0 * f * f), 0.05);
    EXPECT_GT(f, 2.9);
    // the corrected pseudoranges, less their pad ranges, now agree per system
    // to the constant the filter's clock takes up
    double spread = 0.0;
    double ref[3] = {NAN, NAN, NAN};
    for (size_t i = 0; i + 2 < m.size(); ++i)
    {
        const double r = m[i].pr - gnss_raw::sagnacRange(m[i], kPad);
        if (std::isnan(ref[m[i].sys]))
            ref[m[i].sys] = r;
        spread = std::max(spread, std::fabs(r - ref[m[i].sys]));
    }
    EXPECT_LT(spread, 1e-6);
}

TEST(PadSurvey, WithNoCorrectionInUseCorrectLeavesEveryMeasurementAlone)
{
    const std::vector<Sv> svs = sky();
    PadSurvey ps;
    std::mt19937 rng(8);
    // settled, but not yet min_span_s behind them
    for (int k = 0; k < 10; ++k)
    {
        auto m = epoch(svs, kPad, 0.0, 0.5, rng);
        ps.observe(m.data(), static_cast<int>(m.size()), ages(m.size(), 600.0).data(), kTow0 + k, kPad);
    }
    ASSERT_EQ(ps.summary().corrected, 0);
    auto m = epoch(svs, kPad, 0.0, 0.5, rng);
    const std::vector<RawMeas> before = m;
    EXPECT_EQ(ps.correct(m.data(), static_cast<int>(m.size()), kPad), 0);
    for (size_t i = 0; i < m.size(); ++i)
    {
        EXPECT_EQ(m[i].pr, before[i].pr);
        EXPECT_EQ(m[i].sigma_pr_corr, before[i].sigma_pr_corr);
    }
}

namespace
{

// The pad as the receiver's average gives it: offset from the true one by
// east, north, up (m).
std::vector<double> padOff(double e_m, double n_m, double u_m)
{
    double e[3], n[3], u[3];
    basis(kPad, e, n, u);
    std::vector<double> p(3);
    for (int a = 0; a < 3; ++a)
        p[a] = kPad[a] + e_m * e[a] + n_m * n[a] + u_m * u[a];
    return p;
}

}  // namespace

TEST(PadSurvey, ARawSolutionNearTheReceiversPadVouchesForIt)
{
    // the receiver's average 10 m off the truth: the ionosphere and the
    // receiver's own error are of that order, and the pad is used
    const std::vector<Sv> svs = sky();
    const std::vector<double> pad = padOff(6.0, -3.0, 7.0);
    PadSurvey ps;
    std::mt19937 rng(9);
    for (int k = 0; k < 120; ++k)
    {
        auto m = epoch(svs, kPad, 0.0, 0.5, rng);   // satellites seen from the true pad
        ps.observe(m.data(), static_cast<int>(m.size()), ages(m.size(), 600.0).data(), kTow0 + k, pad.data());
    }
    EXPECT_TRUE(ps.summary().pad_ok);
    EXPECT_LT(ps.summary().pad_offset_m, 20.0f);
    auto m = epoch(svs, kPad, 0.0, 0.5, rng);
    EXPECT_EQ(ps.correct(m.data(), static_cast<int>(m.size()), kPad), static_cast<int>(svs.size()));
}

TEST(PadSurvey, AReceiverFixFarFromTheRawMeasurementsCorrectsNothing)
{
    // 2026-10-13 on the bench: the LC86G's fix 316 m below and 70 m east of
    // where its own pseudoranges put it
    const std::vector<Sv> svs = sky();
    const std::vector<double> pad = padOff(67.6, 18.0, -316.4);
    PadSurvey ps;
    std::mt19937 rng(10);
    for (int k = 0; k < 120; ++k)
    {
        auto m = epoch(svs, kPad, 0.0, 0.5, rng);
        ps.observe(m.data(), static_cast<int>(m.size()), ages(m.size(), 600.0).data(), kTow0 + k, pad.data());
    }
    EXPECT_EQ(ps.summary().corrected, svs.size());   // surveyed all the same
    EXPECT_FALSE(ps.summary().pad_ok);
    // where the raw measurements put the pad: the offset, less the biases' share
    EXPECT_NEAR(ps.summary().pad_offset_m, std::sqrt(67.6 * 67.6 + 18.0 * 18.0 + 316.4 * 316.4), 15.0);
    auto m = epoch(svs, kPad, 0.0, 0.5, rng);
    const std::vector<RawMeas> before = m;
    EXPECT_EQ(ps.correct(m.data(), static_cast<int>(m.size()), kPad), 0);
    for (size_t i = 0; i < m.size(); ++i)
    {
        EXPECT_EQ(m[i].pr, before[i].pr);
        EXPECT_EQ(m[i].sigma_pr_corr, before[i].sigma_pr_corr);
    }
}

TEST(PadSurvey, TooFewSatellitesToVouchForThePadCorrectNothing)
{
    // two systems, five satellites: three position unknowns and two clocks
    // leave no redundancy to judge the pad by
    std::vector<Sv> svs;
    for (const Sv& s : sky())
        if (s.sys == GNSS_SYS_GPS && svs.size() < 3)
            svs.push_back(s);
    svs.push_back({GNSS_SYS_GAL, 4, 80, 60, 4.9});
    svs.push_back({GNSS_SYS_GAL, 9, 190, 40, 6.0});
    PadSurvey ps;
    std::mt19937 rng(11);
    for (int k = 0; k < 100; ++k)
    {
        auto m = epoch(svs, kPad, 0.0, 0.5, rng);
        ps.observe(m.data(), static_cast<int>(m.size()), ages(m.size(), 600.0).data(), kTow0 + k, kPad);
    }
    EXPECT_EQ(ps.summary().corrected, svs.size());
    EXPECT_FALSE(ps.summary().pad_ok);
    auto m = epoch(svs, kPad, 0.0, 0.5, rng);
    EXPECT_EQ(ps.correct(m.data(), static_cast<int>(m.size()), kPad), 0);
}
