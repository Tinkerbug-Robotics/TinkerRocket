// Host tests for L5CodeBias.h: the receiver's delay between its bands, measured from an epoch's satellites with
// both codes and taken out of the L5-band codes a filter fuses as their own (RawMeas::pr_own).
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "L5CodeBias.h"
#include "RawMeas.h"
#include "gnss/types.h"

using gnss_raw::L5CodeBias;
using gnss_raw::L5CodeBiasConfig;
using gnss_raw::RawMeas;

namespace
{

struct Sat
{
    int    sys;
    int    prn;
    double l1_err;    // on its L1-band code (m)
    double l5_err;    // on its L5-band code, beside the delay (m)
    bool   has_l1 = true;
    bool   has_l5 = true;
};

// An epoch's rows: each satellite's L1-band row, then its L5-band one, a range of 2.2e7 m + 1000 m a PRN.
std::vector<RawMeas> rows(const std::vector<Sat>& sats, double delay_gps, double delay_gd)
{
    std::vector<RawMeas> m;
    for (const Sat& s : sats)
    {
        const double rho = 2.2e7 + 1000.0 * s.prn;
        RawMeas a = {};
        a.sys = static_cast<uint8_t>(s.sys);
        a.prn = static_cast<uint8_t>(s.prn);
        a.band = gnss_raw::kBandL1;
        a.has_pr = s.has_l1;
        a.has_rr = true;
        a.pr = rho + s.l1_err;
        a.rr = 100.0 + s.prn;
        a.sigma_pr = 0.2f;
        a.sigma_pr_corr = 1.5f;
        m.push_back(a);
        if (!s.has_l5)
            continue;
        RawMeas b = a;
        b.band = gnss_raw::kBandL5;
        b.has_pr = true;
        b.pr_own = true;
        b.pr = rho + (s.sys == GNSS_SYS_GPS ? delay_gps : delay_gd) + s.l5_err;
        b.sigma_pr_corr = 1.2f;
        m.push_back(b);
    }
    return m;
}

const std::vector<Sat> kSky = {
    {GNSS_SYS_GPS, 3, 0.8, 0.1},  {GNSS_SYS_GPS, 7, -1.1, -0.2}, {GNSS_SYS_GPS, 12, 0.3, 0.0},
    {GNSS_SYS_GAL, 4, 0.5, 0.1},  {GNSS_SYS_GAL, 9, -0.7, 0.0},  {GNSS_SYS_BDS, 21, 0.2, -0.1},
};

int fusedOwn(const std::vector<RawMeas>& m)
{
    int n = 0;
    for (const RawMeas& x : m)
        n += x.pr_own && x.has_pr ? 1 : 0;
    return n;
}

}  // namespace

// Nothing is fused until a group's mean has min_n epochs behind it; from then each own-band row leaves on the L1
// band's clock: its group's mean off, sigma_m more in its time-correlated sigma. The L1-band rows and every
// Doppler are never touched. GPS's mean and Galileo's and BeiDou's are apart.
TEST(L5CodeBias, FusesOnceItsMeanIsOldEnoughAndTakesTheDelayOff)
{
    L5CodeBiasConfig cfg;
    L5CodeBias b(cfg);
    const double dg = -50.3, dd = -52.9;
    double tow = 1000.0;
    for (uint32_t k = 0; k < cfg.min_n + 5; ++k, tow += 0.1)
    {
        std::vector<RawMeas> m = rows(kSky, dg, dd);
        const std::vector<RawMeas> in = m;
        const int fused = b.apply(m.data(), static_cast<int>(m.size()), tow);
        SCOPED_TRACE(testing::Message() << "epoch " << k);
        EXPECT_EQ(fused, k + 1 >= cfg.min_n ? 6 : 0);
        EXPECT_EQ(fusedOwn(m), fused);
        for (size_t i = 0; i < m.size(); ++i)
        {
            EXPECT_EQ(m[i].rr, in[i].rr);
            EXPECT_EQ(m[i].has_rr, in[i].has_rr);
            if (!in[i].pr_own)
            {
                EXPECT_EQ(m[i].pr, in[i].pr);
                EXPECT_EQ(m[i].has_pr, in[i].has_pr);
                EXPECT_EQ(m[i].sigma_pr_corr, in[i].sigma_pr_corr);
            }
            else if (fused > 0)
            {
                double off = 0.0;
                uint32_t n = 0;
                ASSERT_TRUE(b.biasOf(L5CodeBias::groupOf(in[i].sys), off, n));
                EXPECT_EQ(n, k + 1);
                EXPECT_DOUBLE_EQ(m[i].pr, in[i].pr - off);
                EXPECT_NEAR(m[i].sigma_pr_corr, std::hypot(1.2, cfg.sigma_m), 1e-6);
                EXPECT_TRUE(m[i].pr_own);
            }
        }
    }
    double off = 0.0;
    uint32_t n = 0;
    // GPS's pairs: L5 - L1 errors -0.7, +0.9, -0.3: the median -0.3
    ASSERT_TRUE(b.biasOf(L5CodeBias::kGroupGps, off, n));
    EXPECT_NEAR(off, dg - 0.3, 1e-6);
    // Galileo's and BeiDou's together: -0.4, +0.7, -0.3: the median -0.3
    ASSERT_TRUE(b.biasOf(L5CodeBias::kGroupGd, off, n));
    EXPECT_NEAR(off, dd - 0.3, 1e-6);
    EXPECT_EQ(b.stats().epochs, cfg.min_n + 5);
    EXPECT_EQ(b.stats().fused, 6u * 6u);
    EXPECT_EQ(b.stats().waiting, 6u * (cfg.min_n - 1));
    EXPECT_EQ(b.stats().gated, 0u);
    EXPECT_EQ(b.stats().alone, 0u);
}

// An epoch with no own-band row is none of its business: nothing counted, nothing changed.
TEST(L5CodeBias, AnEpochWithoutOwnBandRowsIsLeftAlone)
{
    L5CodeBias b;
    std::vector<RawMeas> m = rows(kSky, -50.0, -53.0);
    for (RawMeas& x : m)
        if (x.band == gnss_raw::kBandL5)
        {
            x.pr_own = false;      // as the builder leaves them with the profile's switch off
            x.has_pr = false;
        }
    const std::vector<RawMeas> in = m;
    EXPECT_EQ(b.apply(m.data(), static_cast<int>(m.size()), 1000.0), 0);
    EXPECT_EQ(b.stats().epochs, 0u);
    double off;
    uint32_t n;
    EXPECT_FALSE(b.biasOf(L5CodeBias::kGroupGps, off, n));
    for (size_t i = 0; i < m.size(); ++i)
    {
        EXPECT_EQ(m[i].pr, in[i].pr);
        EXPECT_EQ(m[i].has_pr, in[i].has_pr);
    }
}

// One satellite's pair far from its group's mean (a wrong group delay in its set, a code period off): that row is
// not fused, the others are, and the median keeps it out of the mean. A row whose satellite has no L1-band code
// in the epoch is fused by the mean unchecked.
TEST(L5CodeBias, ARowOffItsGroupsMeanIsNotFused)
{
    L5CodeBiasConfig cfg;
    L5CodeBias b(cfg);
    double tow = 2000.0;
    for (uint32_t k = 0; k < cfg.min_n; ++k, tow += 0.1)
    {
        std::vector<RawMeas> m = rows(kSky, -50.0, -53.0);
        b.apply(m.data(), static_cast<int>(m.size()), tow);
    }
    std::vector<Sat> sky = kSky;
    sky[1].l5_err = 17.0;          // GPS 7: 17 m off (BeiDou C12's, 2026-12-19, by a delay its message could not hold)
    sky[4].has_l1 = false;         // Galileo 9: its L1-band code missing this epoch
    std::vector<RawMeas> m = rows(sky, -50.0, -53.0);
    double before = 0.0, after = 0.0;
    uint32_t n = 0;
    ASSERT_TRUE(b.biasOf(L5CodeBias::kGroupGps, before, n));
    EXPECT_EQ(b.apply(m.data(), static_cast<int>(m.size()), tow), 5);
    ASSERT_TRUE(b.biasOf(L5CodeBias::kGroupGps, after, n));
    EXPECT_NEAR(after, before, 0.05);
    for (const RawMeas& x : m)
        if (x.pr_own)
            EXPECT_EQ(x.has_pr, !(x.sys == GNSS_SYS_GPS && x.prn == 7));
    EXPECT_EQ(b.stats().gated, 1u);
    EXPECT_EQ(b.stats().alone, 1u);
}

// A group needs min_pairs satellites with both codes to add to its mean; a mean nothing was added to for
// max_age_s fuses nothing, and starts over with the next epoch that has them.
TEST(L5CodeBias, AMeanTooOldFusesNothingAndStartsOver)
{
    L5CodeBiasConfig cfg;
    L5CodeBias b(cfg);
    double tow = 604795.0;         // across the end of the week
    for (uint32_t k = 0; k < cfg.min_n + 10; ++k, tow += 0.1)
    {
        std::vector<RawMeas> m = rows(kSky, -50.0, -53.0);
        b.apply(m.data(), static_cast<int>(m.size()), tow >= 604800.0 ? tow - 604800.0 : tow);
    }
    tow -= 604800.0;
    EXPECT_TRUE(b.ready(L5CodeBias::kGroupGps, tow));
    // GPS down to one pair: its mean stands, and still fuses while it is young
    std::vector<Sat> one = kSky;
    one[0].has_l1 = one[1].has_l1 = false;
    double off0 = 0.0, off = 0.0;
    uint32_t n0 = 0, n = 0;
    ASSERT_TRUE(b.biasOf(L5CodeBias::kGroupGps, off0, n0));
    for (int k = 0; k < 100; ++k, tow += 0.1)
    {
        std::vector<RawMeas> m = rows(one, -80.0, -53.0);      // (a delay it never learns from one pair)
        b.apply(m.data(), static_cast<int>(m.size()), tow);
    }
    ASSERT_TRUE(b.biasOf(L5CodeBias::kGroupGps, off, n));
    EXPECT_EQ(off, off0);
    EXPECT_EQ(n, n0);
    EXPECT_TRUE(b.ready(L5CodeBias::kGroupGps, tow));
    EXPECT_FALSE(b.ready(L5CodeBias::kGroupGps, tow + cfg.max_age_s));
    EXPECT_TRUE(b.ready(L5CodeBias::kGroupGd, tow));
    // past max_age_s of that: nothing of GPS's fused, Galileo's and BeiDou's as before; then it starts over
    for (int k = 0; k < static_cast<int>(cfg.max_age_s * 10.0); ++k, tow += 0.1)
    {
        std::vector<RawMeas> m = rows(one, -80.0, -53.0);
        const int fused = b.apply(m.data(), static_cast<int>(m.size()), tow);
        if (k + 1 == static_cast<int>(cfg.max_age_s * 10.0))
            EXPECT_EQ(fused, 3);
    }
    std::vector<RawMeas> m = rows(kSky, -80.0, -53.0);
    EXPECT_EQ(b.apply(m.data(), static_cast<int>(m.size()), tow), 3);
    ASSERT_TRUE(b.biasOf(L5CodeBias::kGroupGps, off, n));
    EXPECT_EQ(n, 1u);
    EXPECT_NEAR(off, -80.3, 1e-6);
}

// The receiver measures its own delay again at each start: an epoch's median standing gate_m off is an outlier
// once, a new delay after restart_n epochs. Nothing of the group is fused from the first such epoch until the new
// mean is old enough.
TEST(L5CodeBias, AStepInTheDelayStartsTheMeanOver)
{
    L5CodeBiasConfig cfg;
    L5CodeBias b(cfg);
    double tow = 3000.0;
    for (uint32_t k = 0; k < cfg.min_n; ++k, tow += 0.1)
    {
        std::vector<RawMeas> m = rows(kSky, -50.0, -53.0);
        b.apply(m.data(), static_cast<int>(m.size()), tow);
    }
    // one epoch off, then back: the mean did not move, and fuses again at once
    {
        std::vector<RawMeas> m = rows(kSky, -68.0, -53.0);
        EXPECT_EQ(b.apply(m.data(), static_cast<int>(m.size()), tow), 3);
        tow += 0.1;
        m = rows(kSky, -50.0, -53.0);
        EXPECT_EQ(b.apply(m.data(), static_cast<int>(m.size()), tow), 6);
        tow += 0.1;
        EXPECT_EQ(b.stats().restarts, 0u);
    }
    // the delay steps for good
    for (uint32_t k = 0; k < cfg.restart_n + cfg.min_n - 1; ++k, tow += 0.1)
    {
        std::vector<RawMeas> m = rows(kSky, -68.0, -53.0);
        const int fused = b.apply(m.data(), static_cast<int>(m.size()), tow);
        SCOPED_TRACE(testing::Message() << "epoch " << k << " after the step");
        // the restart's own epoch is the new mean's first: min_n - 1 more to go
        EXPECT_EQ(fused, k + 1 >= cfg.restart_n + cfg.min_n - 1 ? 6 : 3);
    }
    EXPECT_EQ(b.stats().restarts, 1u);
    double off = 0.0;
    uint32_t n = 0;
    ASSERT_TRUE(b.biasOf(L5CodeBias::kGroupGps, off, n));
    EXPECT_NEAR(off, -68.3, 1e-6);
    EXPECT_EQ(n, cfg.min_n);
}

// The mean forgets over tau_s: a slow drift of the delay (2.7 m through one run, 2026-12-21) is followed, an
// epoch's noise is not.
TEST(L5CodeBias, TheMeanFollowsADriftAndNotAnEpochsNoise)
{
    L5CodeBiasConfig cfg;
    L5CodeBias b(cfg);
    double tow = 4000.0;
    double off = 0.0;
    uint32_t n = 0;
    for (int k = 0; k < 6000; ++k, tow += 0.1)      // 10 minutes, the delay drifting 3 m, +-1 m an epoch on top
    {
        const double drift = 3.0 * k / 6000.0;
        const double jit = (k % 2 == 0) ? 1.0 : -1.0;
        std::vector<RawMeas> m = rows(kSky, -50.0 + drift + jit, -53.0);
        b.apply(m.data(), static_cast<int>(m.size()), tow);
        if (k > 1200)
        {
            ASSERT_TRUE(b.biasOf(L5CodeBias::kGroupGps, off, n));
            // behind the drift by about tau_s of it (0.3 m), the jitter down to millimetres
            EXPECT_NEAR(off, -50.3 + drift - 3.0 * cfg.tau_s / 600.0, 0.1) << k;
        }
    }
}

// With alone off (a row budget's stage) a row is fused only beside its satellite's L1-band code: one that would be
// refused does not come in once its L1-band code is gone.
TEST(L5CodeBias, WithAloneOffOnlyARowCheckedAgainstItsPairIsFused)
{
    std::vector<Sat> sky = kSky;
    sky[0].l5_err = 14.0;                       // GPS 3, refused beside its L1-band code
    for (const bool alone : {true, false})
    {
        SCOPED_TRACE(alone);
        L5CodeBiasConfig cfg;
        cfg.alone = alone;
        L5CodeBias b(cfg);
        double tow = 1000.0;
        for (int k = 0; k < 80; ++k, tow += 0.1)
        {
            std::vector<RawMeas> m = rows(sky, 30.0, 12.0);
            b.apply(m.data(), static_cast<int>(m.size()), tow);
            if (k > 60)
                EXPECT_EQ(fusedOwn(m), 5);
        }
        EXPECT_EQ(b.stats().unpaired, 0u);
        const uint32_t before = b.stats().fused;
        std::vector<Sat> lost = sky;
        lost[0].has_l1 = false;                 // its L1-band row has no code
        std::vector<RawMeas> m = rows(lost, 30.0, 12.0);
        EXPECT_EQ(b.apply(m.data(), static_cast<int>(m.size()), tow), alone ? 6 : 5);
        EXPECT_EQ(m[1].has_pr, alone);
        EXPECT_TRUE(m[1].has_rr);               // its Doppler stays
        EXPECT_EQ(b.stats().fused - before, alone ? 6u : 5u);
        EXPECT_EQ(b.stats().unpaired, alone ? 0u : 1u);
    }
}
