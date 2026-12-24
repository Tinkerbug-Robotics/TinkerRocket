// Host tests for the raw-GNSS measurement builder (#1600): the LC86G's MSM7
// epochs through the flight code's own parser (Lc86Parser), Lc86RawEpoch.h and
// TR_GNSSRaw's RawMeasBuilder must give the corrected measurements the bench
// prototype's filter took (gnss repo sim/tinkerrocket_gnss gnss_raw.corrected,
// sim/tc_ekf_cocom.py meas_at). fixtures/raw_meas_golden.h holds two
// consecutive epochs of RTCM the Beetle's LC86G sent on the COCOM rig, every
// ephemeris it sent, and the prototype's measurements for the second.
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "EphemerisStore.h"
#include "Lc86Parser.h"
#include "Lc86RawEpoch.h"
#include "RawMeasBuilder.h"
#include "Rtcm3Msm.h"
#include "RtcmEphemeris.h"
#include "fixtures/raw_meas_golden.h"
#include "gnss/atmo.h"
#include "gnss/types.h"

using gnss_raw::EphemerisStore;
using gnss_raw::RawEpoch;
using gnss_raw::RawMeas;
using gnss_raw::RawMeasBuilder;

namespace
{

constexpr int kNearWeek = 2440;

// A payload framed as the module sends it: preamble, length, payload, CRC-24Q.
std::vector<uint8_t> frame(const GoldenPayload& p)
{
    std::vector<uint8_t> f(static_cast<size_t>(p.len) + rtcm3::kFrameOverhead);
    f[0] = rtcm3::kPreamble;
    f[1] = static_cast<uint8_t>((p.len >> 8) & 0x03);
    f[2] = static_cast<uint8_t>(p.len & 0xFF);
    for (int i = 0; i < p.len; ++i)
        f[3 + i] = p.bytes[i];
    const uint32_t crc = rtcm3::crc24q(f.data(), static_cast<size_t>(p.len) + 3);
    f[p.len + 3] = static_cast<uint8_t>(crc >> 16);
    f[p.len + 4] = static_cast<uint8_t>(crc >> 8);
    f[p.len + 5] = static_cast<uint8_t>(crc);
    return f;
}

// Both epochs, through the parser as the flight computer reads them.
std::vector<RawEpoch> parseEpochs()
{
    lc86::Lc86Parser parser;
    std::vector<RawEpoch> out;
    for (int i = 0; i < kGoldenRmMsmN; ++i)
        for (uint8_t b : frame(kGoldenRmMsm[i]))
            if (parser.feed(b) == lc86::Event::MSM_EPOCH)
            {
                rtcm3::MsmEpoch me;
                EXPECT_TRUE(parser.takeMsmEpoch(me));
                EXPECT_TRUE(me.complete);
                RawEpoch ep;
                EXPECT_TRUE(lc86::rawEpochFromMsm(me, ep));
                out.push_back(ep);
            }
    return out;
}

EphemerisStore storeAll()
{
    EphemerisStore s;
    for (int i = 0; i < kGoldenRmEphN; ++i)
    {
        gps_eph_t e;
        EXPECT_TRUE(gnss_raw::decodeEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len),
                                              kNearWeek, e));
        s.add(e);
    }
    return s;
}

gps_iono_t goldenIono()
{
    gps_iono_t io{};
    io.valid = 1;
    for (int k = 0; k < 4; ++k)
    {
        io.alpha[k] = kGoldenRmIon[k];
        io.beta[k] = kGoldenRmIon[4 + k];
    }
    return io;
}

const GoldenMeas* goldenFor(int sys, int prn)
{
    for (int i = 0; i < kGoldenRmMeasN; ++i)
        if (kGoldenRmMeas[i].sys == sys && kGoldenRmMeas[i].prn == prn)
            return &kGoldenRmMeas[i];
    return nullptr;
}

}  // namespace

TEST(RawGnssMeas, TheParserGivesTheEpochsThePrototypeRead)
{
    const std::vector<RawEpoch> eps = parseEpochs();
    ASSERT_EQ(eps.size(), 2u);
    EXPECT_DOUBLE_EQ(eps[0].tow_s, kGoldenRmTowA);
    EXPECT_DOUBLE_EQ(eps[1].tow_s, kGoldenRmTowB);
    int matched = 0;
    for (int i = 0; i < kGoldenRmObsN; ++i)
    {
        const GoldenObs& g = kGoldenRmObs[i];
        for (int k = 0; k < eps[1].n; ++k)
        {
            const gnss_raw::RawObs& o = eps[1].obs[k];
            if (o.sys != g.sys || o.prn != g.prn)
                continue;
            SCOPED_TRACE(testing::Message() << "sys " << g.sys << " prn " << g.prn);
            ASSERT_TRUE(o.has_pr && o.has_rate);
            EXPECT_NEAR(o.pr_m, g.pr, 1e-6);
            EXPECT_NEAR(o.rate_mps, g.rate, 5e-4);   // the driver keeps the rate in float
            EXPECT_FLOAT_EQ(o.cn0_dbhz, static_cast<float>(g.cn0));
            matched++;
        }
    }
    EXPECT_EQ(matched, kGoldenRmObsN);
}

TEST(RawGnssMeas, BuildsTheMeasurementsThePrototypeFiltered)
{
    const std::vector<RawEpoch> eps = parseEpochs();
    ASSERT_EQ(eps.size(), 2u);
    const EphemerisStore store = storeAll();
    RawMeasBuilder b;                        // the LC86G defaults
    b.setIono(goldenIono());
    b.noteEpoch(eps[0]);
    RawMeas m[RawEpoch::kMaxObs];
    const int n = b.build(eps[1], store, kGoldenRmRx, kGoldenRmGPeak, m, RawEpoch::kMaxObs);
    ASSERT_EQ(n, kGoldenRmMeasN);
    for (int i = 0; i < n; ++i)
    {
        SCOPED_TRACE(testing::Message() << "sys " << int(m[i].sys) << " prn " << int(m[i].prn));
        const GoldenMeas* g = goldenFor(m[i].sys, m[i].prn);
        ASSERT_NE(g, nullptr);
        for (int k = 0; k < 3; ++k)
        {
            EXPECT_NEAR(m[i].sat_pos[k], g->sat_pos[k], 1e-3);
            EXPECT_NEAR(m[i].sat_vel[k], g->sat_vel[k], 1e-5);
            EXPECT_NEAR(m[i].sat_acc[k], g->sat_acc[k], 1e-5);
        }
        // the C core's dry troposphere constant is 0.0022768, the prototype's
        // 0.0022767: up to 2 mm near the mask
        EXPECT_NEAR(m[i].pr, g->pr, 3e-3);
        ASSERT_TRUE(m[i].has_rr);
        EXPECT_NEAR(m[i].rr, g->rr, 5e-4);
        EXPECT_NEAR(m[i].sigma_pr, g->sigma_pr, 1e-6 * g->sigma_pr);
        EXPECT_NEAR(m[i].sigma_pr_corr, g->sigma_pr_corr, 1e-6 * g->sigma_pr_corr);
        EXPECT_NEAR(m[i].sigma_rr, g->sigma_rr, 1e-6 * g->sigma_rr);
        EXPECT_FLOAT_EQ(m[i].tau_pr, 15.0f);
        EXPECT_FLOAT_EQ(m[i].tau_rr, 0.1f);
    }
}

TEST(RawGnssMeas, WithoutAPositionNothingIsMaskedOrCorrectedForTheAtmosphere)
{
    const std::vector<RawEpoch> eps = parseEpochs();
    const EphemerisStore store = storeAll();
    RawMeasBuilder b;
    b.setIono(goldenIono());
    RawMeas with[RawEpoch::kMaxObs], without[RawEpoch::kMaxObs];
    const int n0 = b.build(eps[1], store, nullptr, 0.0, without, RawEpoch::kMaxObs);
    EXPECT_EQ(n0, kGoldenRmUnmaskedN);
    // from the other side of the Earth every satellite is below the mask
    const double antipode[3] = {-kGoldenRmRx[0], -kGoldenRmRx[1], -kGoldenRmRx[2]};
    EXPECT_EQ(b.build(eps[1], store, antipode, 0.0, with, RawEpoch::kMaxObs), 0);
    // at the receiver the atmosphere comes off: ionosphere and troposphere both delay the code
    const int n1 = b.build(eps[1], store, kGoldenRmRx, 0.0, with, RawEpoch::kMaxObs);
    ASSERT_EQ(n1, n0);
    for (int i = 0; i < n1; ++i)
    {
        EXPECT_LT(with[i].pr, without[i].pr - 2.0);
        EXPECT_GT(with[i].pr, without[i].pr - 100.0);
    }
}

TEST(RawGnssMeas, ASatelliteMissingLongerThanTheGapHasRelocked)
{
    RawMeasBuilder b;                         // gap 2.5 s
    RawEpoch ep;
    ep.n = 1;
    ep.obs[0] = gnss_raw::RawObs{GNSS_SYS_GPS, 7, true, true, 40.0f, 2.2e7, 100.0, 0};
    for (int s = 0; s <= 5; ++s)
    {
        ep.tow_s = 1000.0 + s;
        b.noteEpoch(ep);
    }
    EXPECT_DOUBLE_EQ(b.relockAge(GNSS_SYS_GPS, 7, 1005.0), 5.0);
    ep.tow_s = 1007.0;                        // 2 s missing: still the same lock
    b.noteEpoch(ep);
    EXPECT_DOUBLE_EQ(b.relockAge(GNSS_SYS_GPS, 7, 1007.0), 7.0);
    ep.tow_s = 1011.0;                        // 4 s missing: relocked
    b.noteEpoch(ep);
    EXPECT_DOUBLE_EQ(b.relockAge(GNSS_SYS_GPS, 7, 1011.0), 0.0);
    EXPECT_DOUBLE_EQ(b.relockAge(GNSS_SYS_GPS, 8, 1011.0), 0.0);   // never seen
    // across the end of the GPS week
    ep.tow_s = 604799.0;
    b.reset();
    b.noteEpoch(ep);
    ep.tow_s = 0.0;
    b.noteEpoch(ep);
    EXPECT_DOUBLE_EQ(b.relockAge(GNSS_SYS_GPS, 7, 1.0), 2.0);
}

// The L5 band (RawObs band 1): a GPS satellite's L5-band signal beside its
// L1-band one, both the golden epoch's, in the full build and the cheaper one.
// As it comes, its Doppler is built (its own floor, its sigma the wavelength's
// over the L1 band's) and its code is read for the transmit time alone; moved
// onto the L1 band's code (CodeBridge.h, pr_l1) its code is fused as that:
// the L1 band's corrections, bridge_sigma_m more.
TEST(RawGnssMeas, AnL5BandSignalGivesItsDopplerAndOnlyAMovedCode)
{
    const auto eps = parseEpochs();
    ASSERT_EQ(eps.size(), 2u);
    const EphemerisStore store = storeAll();
    for (bool lite : {false, true})
    {
        SCOPED_TRACE(lite ? "the cheaper build" : "the full build");
        RawEpoch ep = eps[1];
        int g = -1;
        for (int i = 0; i < ep.n && g < 0; ++i)
            if (ep.obs[i].sys == GNSS_SYS_GPS && ep.obs[i].has_pr && ep.obs[i].has_rate)
                g = i;
        ASSERT_GE(g, 0);
        ASSERT_LE(ep.n + 2, RawEpoch::kMaxObs);
        gnss_raw::RawObs l5 = ep.obs[g];
        l5.band = gnss_raw::kBandL5;
        l5.has_phase = false;
        ep.obs[ep.n++] = l5;                   // as it came
        l5.pr_l1 = true;
        ep.obs[ep.n++] = l5;                   // moved (a second copy: the builder takes each as it is)
        RawMeasBuilder::Config cfg;
        cfg.doppler_step_hz = 1.0;
        cfg.lite = lite;
        cfg.rr_relock_sigma = 0.0;             // every signal new here: no relock terms in the sigmas
        cfg.relock_sigma_m = 0.0;
        RawMeasBuilder b(cfg);
        RawMeas m[RawEpoch::kMaxObs];
        const int n = b.build(ep, store, kGoldenRmRx, 0.0, m, RawEpoch::kMaxObs);
        const RawMeas *m1 = nullptr, *m5 = nullptr, *m5m = nullptr;
        for (int i = 0; i < n; ++i)
            if (m[i].sys == GNSS_SYS_GPS && m[i].prn == ep.obs[g].prn)
            {
                if (m[i].band == gnss_raw::kBandL1)
                    m1 = &m[i];
                else if (m5 == nullptr)
                    m5 = &m[i];
                else
                    m5m = &m[i];
            }
        ASSERT_NE(m1, nullptr);
        ASSERT_NE(m5, nullptr);
        ASSERT_NE(m5m, nullptr);
        EXPECT_TRUE(m1->has_pr);
        EXPECT_FALSE(m5->has_pr);              // its code never as it came
        EXPECT_TRUE(m5m->has_pr);              // moved: the L1 band's sig.pr_fused
        EXPECT_EQ(m5m->pr, m1->pr);            // the same code, the L1 band's corrections
        EXPECT_TRUE(m5->has_rr);
        EXPECT_EQ(m5->rr, m1->rr);             // the same rate in, the same clock drift added
        for (int k = 0; k < 3; ++k)
            EXPECT_EQ(m5->sat_pos[k], m1->sat_pos[k]);
        // its Doppler's sigma: the model's times 1176.45 / 1575.42 the L1 band's, the 1 Hz step at its wavelength
        const double cn0 = ep.obs[g].cn0_dbhz;
        const double w = std::sqrt(cfg.rr_white_a * cfg.rr_white_a +
                                   cfg.rr_white_b * cfg.rr_white_b * std::pow(10.0, -(cn0 - 35.0) / 10.0));
        const double w5 = w * static_cast<double>(static_cast<float>(GNSS_FREQ_L1_HZ / GNSS_FREQ_L5_HZ));
        const double s5 = std::hypot(w5, GNSS_C / GNSS_FREQ_L5_HZ / std::sqrt(12.0));
        const double s1 = std::hypot(w, GNSS_C / GNSS_FREQ_L1_HZ / std::sqrt(12.0));
        EXPECT_NEAR(m5->sigma_rr, s5 * cfg.rr_scale, 1e-5);
        EXPECT_NEAR(m1->sigma_rr, s1 * cfg.rr_scale, 1e-5);
        // the moved code's correlated sigma: bridge_sigma_m more, in quadrature
        EXPECT_NEAR(m5m->sigma_pr_corr, std::hypot(static_cast<double>(m1->sigma_pr_corr), cfg.bridge_sigma_m), 1e-4);
        EXPECT_EQ(m5->sigma_pr, m1->sigma_pr);
        // its own floor: under the L5 band's, not built; the L1 band's untouched
        cfg.sig_l5[GNSS_SYS_GPS].cn0_min_pr = static_cast<float>(cn0) + 1.0f;
        RawMeasBuilder b2(cfg);
        const int n2 = b2.build(ep, store, kGoldenRmRx, 0.0, m, RawEpoch::kMaxObs);
        EXPECT_EQ(n2, n - 2);
    }
}

// An L5-band Doppler's lag ends once its channel has held its carrier rr_l5_hold_ms (RawMeas::rr_settled, which
// the filter reads): the L5-band rows locked that long are marked, a shorter lock's and every L1-band row are not,
// and with no hold (every receiver but the PX1105R) none is. A row's mark is this epoch's, whatever the array held.
TEST(RawGnssMeas, AnL5BandDopplerIsSettledOnceItsLockHasLasted)
{
    const auto eps = parseEpochs();
    ASSERT_EQ(eps.size(), 2u);
    EphemerisStore eph;
    for (int i = 0; i < kGoldenRmEphN; ++i)
    {
        gps_eph_t e;
        ASSERT_TRUE(gnss_raw::decodeEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len), kNearWeek,
                                              e));
        eph.add(e);
    }
    // the golden epoch, every L1-band signal long locked, with an L5-band twin of each
    RawEpoch ep = eps[1];
    const int n1 = ep.n;
    ASSERT_LE(2 * n1, RawEpoch::kMaxObs);
    for (int i = 0; i < n1; ++i)
    {
        ep.obs[i].lock_ms = 100000;
        ep.obs[ep.n] = ep.obs[i];
        ep.obs[ep.n].band = gnss_raw::kBandL5;
        ep.obs[ep.n++].has_phase = false;
    }
    for (bool lite : {false, true})
        for (uint32_t hold : {0u, 800u})
            for (uint32_t lock : {0u, 799u, 800u, 100000u})
            {
                SCOPED_TRACE(testing::Message() << (lite ? "the cheaper build" : "the full build") << ", hold " << hold
                                                << " ms, L5 locked " << lock << " ms");
                for (int i = n1; i < ep.n; ++i)
                    ep.obs[i].lock_ms = lock;
                RawMeasBuilder::Config cfg;
                cfg.lite = lite;
                cfg.rr_l5_hold_ms = hold;
                RawMeasBuilder b(cfg);
                b.setIono(goldenIono());
                RawMeas m[RawEpoch::kMaxObs];
                for (RawMeas& x : m)
                    x.rr_settled = true;         // left by an epoch before
                const int n = b.build(ep, eph, kGoldenRmRx, 0.0, m, RawEpoch::kMaxObs);
                int rows[2] = {0, 0};
                for (int i = 0; i < n; ++i)
                {
                    const bool l5 = m[i].band == gnss_raw::kBandL5;
                    rows[l5 ? 1 : 0]++;
                    EXPECT_EQ(m[i].rr_settled, l5 && hold > 0 && lock >= hold) << "row " << i;
                }
                EXPECT_GE(rows[0], 4);
                EXPECT_EQ(rows[1], rows[0]);
            }
}

// An L5-band code fused as its own band's (a sig_l5 entry's pr_fused: ReceiverProfile.h enableL5Ranges), in the
// full build and the cheaper one. It leaves the builder corrected as that band's, with the receiver's delay
// between the bands still in it (RawMeas::pr_own; L5CodeBias takes that out):
//   - the ionosphere at its carrier: (f1/f5)^2 - 1 of the L1 band's more comes off;
//   - Galileo's satellite's own delay between the bands comes off too, and without it in the ephemeris the code
//     is not fused; GPS's has none to take and is fused without;
//   - a signal that needs its ephemeris's rates (BeiDou's, as its L1-band code) is not fused without them;
//   - not without an ionosphere model, nor without a receiver position;
//   - its noise is the band's: the profile's scales on the model's, and what no message corrects in quadrature.
// The L1-band rows and every Doppler are the same with it on or off.
TEST(RawGnssMeas, AnL5BandCodeIsFusedAsItsOwnBands)
{
    const auto eps = parseEpochs();
    ASSERT_EQ(eps.size(), 2u);
    const double gamma = (GNSS_FREQ_L1_HZ / GNSS_FREQ_L5_HZ) * (GNSS_FREQ_L1_HZ / GNSS_FREQ_L5_HZ);
    double lat, lon, hgt;
    ecef_to_geo(kGoldenRmRx, &lat, &lon, &hgt);
    for (bool lite : {false, true})
    {
        SCOPED_TRACE(lite ? "the cheaper build" : "the full build");
        // the golden epoch with an L5-band twin of one satellite a system (it has no BeiDou one with an
        // ephemeris: GPS and Galileo), the code 50 m short (the board's delay)
        RawEpoch ep = eps[1];
        int at[3] = {-1, -1, -1};
        for (int i = 0; i < ep.n; ++i)
            if (ep.obs[i].sys <= GNSS_SYS_BDS && at[ep.obs[i].sys] < 0 && ep.obs[i].has_pr && ep.obs[i].has_rate)
                at[ep.obs[i].sys] = i;
        ASSERT_GE(at[GNSS_SYS_GPS], 0);
        ASSERT_GE(at[GNSS_SYS_GAL], 0);
        const int n1 = ep.n;
        for (int s = 0; s <= GNSS_SYS_GAL; ++s)
        {
            gnss_raw::RawObs l5 = ep.obs[at[s]];
            l5.band = gnss_raw::kBandL5;
            l5.has_phase = false;
            l5.pr_m -= 50.0;
            ep.obs[ep.n++] = l5;
        }
        // a store whose Galileo sets have their E5a delay or not, and their rates' mark or not
        auto storeWith = [](bool gal_gd5, bool rates) {
            EphemerisStore s;
            for (int i = 0; i < kGoldenRmEphN; ++i)
            {
                gps_eph_t e;
                EXPECT_TRUE(gnss_raw::decodeEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len),
                                                      kNearWeek, e));
                if (e.sys == GNSS_SYS_GAL)
                {
                    e.has_tgd5 = gal_gd5 ? 1 : 0;
                    e.tgd5 = -3.0e-9;
                    e.rates = rates ? 1 : 0;
                }
                s.add(e);
            }
            return s;
        };
        RawMeasBuilder::Config cfg;
        cfg.lite = lite;
        cfg.rr_relock_sigma = 0.0;             // every signal new here: no relock terms in the sigmas
        cfg.relock_sigma_m = 0.0;
        RawMeasBuilder::Config on = cfg;
        gnss_raw::enableL5Ranges(on.sig_l5);
        auto find = [](const RawMeas* m, int n, int sys, int prn, int band) -> const RawMeas* {
            for (int i = 0; i < n; ++i)
                if (m[i].sys == sys && m[i].prn == prn && m[i].band == band)
                    return &m[i];
            return nullptr;
        };
        RawMeas m0[RawEpoch::kMaxObs], m[RawEpoch::kMaxObs];
        const EphemerisStore full = storeWith(true, true);
        RawMeasBuilder b_off(cfg), b_on(on);
        b_off.setIono(goldenIono());
        b_on.setIono(goldenIono());
        const int n = b_on.build(ep, full, kGoldenRmRx, 0.0, m, RawEpoch::kMaxObs);
        ASSERT_EQ(b_off.build(ep, full, kGoldenRmRx, 0.0, m0, RawEpoch::kMaxObs), n);
        ASSERT_GE(n, 4);
        ASSERT_LE(n, n1 + 2);
        // on or off: every L1-band row and every Doppler the same, and off no L5-band code
        for (int i = 0; i < n; ++i)
        {
            ASSERT_EQ(m[i].sys, m0[i].sys);
            ASSERT_EQ(m[i].band, m0[i].band);
            EXPECT_EQ(m[i].has_rr, m0[i].has_rr);
            EXPECT_EQ(m[i].rr, m0[i].rr);
            EXPECT_EQ(m[i].sigma_rr, m0[i].sigma_rr);
            EXPECT_FALSE(m0[i].pr_own);
            if (m[i].band == gnss_raw::kBandL1)
            {
                EXPECT_EQ(m[i].has_pr, m0[i].has_pr);
                EXPECT_EQ(m[i].pr, m0[i].pr);
                EXPECT_EQ(m[i].sigma_pr_corr, m0[i].sigma_pr_corr);
                EXPECT_FALSE(m[i].pr_own);
            }
            else
            {
                EXPECT_FALSE(m0[i].has_pr);
            }
        }
        for (int s = 0; s <= GNSS_SYS_GAL; ++s)
        {
            SCOPED_TRACE(testing::Message() << "system " << s);
            const int prn = ep.obs[at[s]].prn;
            const RawMeas* l1 = find(m, n, s, prn, gnss_raw::kBandL1);
            const RawMeas* l5 = find(m, n, s, prn, gnss_raw::kBandL5);
            ASSERT_NE(l1, nullptr);
            ASSERT_NE(l5, nullptr);
            ASSERT_TRUE(l1->has_pr);
            ASSERT_TRUE(l5->has_pr);
            EXPECT_TRUE(l5->pr_own);
            // the L1 band's ionosphere on this line of sight, as the model gives it
            const double d[3] = {l1->sat_pos[0] - kGoldenRmRx[0], l1->sat_pos[1] - kGoldenRmRx[1],
                                 l1->sat_pos[2] - kGoldenRmRx[2]};
            double az, el;
            gnss_az_el(lat, lon, d, &az, &el);
            const gps_iono_t io = goldenIono();
            const double f1 = GNSS_FREQ_L1_HZ / cfg.sig[s].carrier_hz;
            const double iono1 = iono_klobuchar(&io, lat, lon, az, el, ep.tow_s) * f1 * f1;
            ASSERT_GT(iono1, 1.0);
            const gps_eph_t* e = full.select(s, prn, ep.tow_s);
            ASSERT_NE(e, nullptr);
            double gd = 0.0;
            const bool has_gd = gps_eph_gd5(e, &gd) != 0;
            EXPECT_EQ(has_gd, s != GNSS_SYS_GPS);
            // (the code's own 50 m moved the transmit time by 170 ns: millimetres of orbit and clock)
            const double f5 = cfg.sig[s].carrier_hz / GNSS_FREQ_L5_HZ;
            const double want = -50.0 - (f5 * f5 - 1.0) * iono1 - (has_gd ? GNSS_C * gd : 0.0);
            EXPECT_NEAR(l5->pr - l1->pr, want, 0.01);
            if (s == GNSS_SYS_GPS)
                EXPECT_NEAR(f5 * f5, gamma, 1e-12);
            // its noise: the band's
            const gnss_raw::GnssSignalProfile& sg = on.sig_l5[s];
            EXPECT_NEAR(l5->sigma_pr, l1->sigma_pr * sg.pr_white_scale, 1e-6);
            EXPECT_NEAR(l5->sigma_pr_corr,
                        std::hypot(static_cast<double>(l1->sigma_pr_corr) * sg.pr_corr_scale,
                                   static_cast<double>(sg.pr_corr_add_m)),
                        1e-4);
        }
        // Galileo's without its delay: not fused, the Doppler still built; GPS's, with none to take, is
        {
            const EphemerisStore bare = storeWith(false, true);
            RawMeasBuilder b(on);
            b.setIono(goldenIono());
            const int nb = b.build(ep, bare, kGoldenRmRx, 0.0, m, RawEpoch::kMaxObs);
            for (int s = 0; s <= GNSS_SYS_GAL; ++s)
            {
                const RawMeas* l5 = find(m, nb, s, ep.obs[at[s]].prn, gnss_raw::kBandL5);
                ASSERT_NE(l5, nullptr);
                EXPECT_EQ(l5->has_pr, s == GNSS_SYS_GPS) << "system " << s;
                EXPECT_EQ(l5->pr_own, s == GNSS_SYS_GPS);
                EXPECT_TRUE(l5->has_rr);
            }
        }
        // a signal that needs its ephemeris's rates (the profile's BeiDou; Galileo's stands in here): only with them
        {
            RawMeasBuilder::Config needs = on;
            needs.sig_l5[GNSS_SYS_GAL].pr_needs_eph_rates = true;
            for (bool rates : {false, true})
            {
                const EphemerisStore st = storeWith(true, rates);
                RawMeasBuilder b(needs);
                b.setIono(goldenIono());
                const int nb = b.build(ep, st, kGoldenRmRx, 0.0, m, RawEpoch::kMaxObs);
                const RawMeas* l5 = find(m, nb, GNSS_SYS_GAL, ep.obs[at[GNSS_SYS_GAL]].prn, gnss_raw::kBandL5);
                ASSERT_NE(l5, nullptr);
                EXPECT_EQ(l5->has_pr, rates);
                EXPECT_EQ(l5->pr_own, rates);
            }
        }
        // no ionosphere model: none fused, unless the sky is said to have none; no position: none either way
        {
            RawMeasBuilder b(on);
            int nb = b.build(ep, full, kGoldenRmRx, 0.0, m, RawEpoch::kMaxObs);
            for (int i = 0; i < nb; ++i)
                if (m[i].band == gnss_raw::kBandL5)
                    EXPECT_FALSE(m[i].has_pr || m[i].pr_own);
            RawMeasBuilder::Config sim = on;
            sim.own_code_without_iono = true;
            RawMeasBuilder bs(sim);
            nb = bs.build(ep, full, kGoldenRmRx, 0.0, m, RawEpoch::kMaxObs);
            int fused = 0;
            for (int i = 0; i < nb; ++i)
                fused += m[i].band == gnss_raw::kBandL5 && m[i].has_pr && m[i].pr_own ? 1 : 0;
            EXPECT_EQ(fused, 2);
            nb = bs.build(ep, full, nullptr, 0.0, m, RawEpoch::kMaxObs);
            for (int i = 0; i < nb; ++i)
                if (m[i].band == gnss_raw::kBandL5)
                    EXPECT_FALSE(m[i].has_pr || m[i].pr_own);
        }
    }
}

// A receiver whose profile gives its Doppler a step (the PX1105R: 1 Hz, from its stock image) and an epoch that
// says its Dopplers came unrounded (RawEpoch::rr_unrounded: the e5weak images' frames): the step's rounding stays
// out of their sigma on either band, in the full build and the cheaper one, and nothing else of a measurement
// moves. An epoch nobody marked takes the step as before. One builder across both kinds of epoch gives each its
// own: the cheaper build's kept noise is kept for the epoch's rounding too.
TEST(RawGnssMeas, AnUnroundedEpochsDopplersTakeNoStep)
{
    const auto eps = parseEpochs();
    ASSERT_EQ(eps.size(), 2u);
    const EphemerisStore store = storeAll();
    for (bool lite : {false, true})
    {
        SCOPED_TRACE(lite ? "the cheaper build" : "the full build");
        RawEpoch ep = eps[1];
        ASSERT_FALSE(ep.rr_unrounded);         // the LC86G's reader marks nothing
        // every satellite's L5-band signal beside its L1-band one (the PX1105R's TR_RAW_L5)
        const int n_l1 = ep.n;
        for (int i = 0; i < n_l1 && ep.n < RawEpoch::kMaxObs; ++i)
            if (ep.obs[i].has_pr && ep.obs[i].has_rate)
            {
                gnss_raw::RawObs l5 = ep.obs[i];
                l5.band = gnss_raw::kBandL5;
                l5.has_phase = false;
                ep.obs[ep.n++] = l5;
            }
        RawMeasBuilder::Config cfg;
        cfg.doppler_step_hz = 1.0;             // the PX1105R profile's Doppler: its step,
        cfg.rr_white_a = 0.01;                 //   the C/N0 model's two numbers
        cfg.rr_white_b = 0.075;
        cfg.rr_scale = 1.5;                    //   and the margin on top
        cfg.lite = lite;
        cfg.rr_relock_sigma = 0.0;             // every signal new here: no relock terms in the sigmas
        cfg.relock_sigma_m = 0.0;
        RawEpoch exact = ep;
        exact.rr_unrounded = true;
        RawMeasBuilder b_rounded(cfg), b_exact(cfg);
        RawMeas rounded[RawEpoch::kMaxObs], unrounded[RawEpoch::kMaxObs];
        const int n = b_rounded.build(ep, store, kGoldenRmRx, 0.0, rounded, RawEpoch::kMaxObs);
        ASSERT_EQ(b_exact.build(exact, store, kGoldenRmRx, 0.0, unrounded, RawEpoch::kMaxObs), n);
        int rates[gnss_raw::kBands] = {};
        for (int i = 0; i < n; ++i)
        {
            const RawMeas& r = rounded[i];
            const RawMeas& u = unrounded[i];
            SCOPED_TRACE(testing::Message() << "sys " << int(r.sys) << " prn " << int(r.prn) << " band " << int(r.band));
            // the same measurement but for the Doppler's sigma
            ASSERT_EQ(u.sys, r.sys);
            ASSERT_EQ(u.prn, r.prn);
            ASSERT_EQ(u.band, r.band);
            EXPECT_EQ(u.has_pr, r.has_pr);
            EXPECT_EQ(u.has_rr, r.has_rr);
            EXPECT_EQ(u.pr, r.pr);
            EXPECT_EQ(u.rr, r.rr);
            EXPECT_EQ(u.sigma_pr, r.sigma_pr);
            EXPECT_EQ(u.sigma_pr_corr, r.sigma_pr_corr);
            if (!r.has_rr)
                continue;
            float cn0 = -1.0f;
            for (int k = 0; k < ep.n; ++k)
                if (ep.obs[k].sys == r.sys && ep.obs[k].prn == r.prn && ep.obs[k].band == r.band)
                    cn0 = ep.obs[k].cn0_dbhz;
            ASSERT_GT(cn0, 0.0f);
            const bool l5 = r.band == gnss_raw::kBandL5;
            const double carrier = l5 ? GNSS_FREQ_L5_HZ : cfg.sig[r.sys].carrier_hz;
            double w = std::sqrt(cfg.rr_white_a * cfg.rr_white_a +
                                 cfg.rr_white_b * cfg.rr_white_b * std::pow(10.0, -(cn0 - 35.0) / 10.0));
            if (l5)
                w *= static_cast<double>(static_cast<float>(GNSS_FREQ_L1_HZ / GNSS_FREQ_L5_HZ));
            const double step = GNSS_C / carrier / std::sqrt(12.0);   // 0.055 m/s on L1, 0.074 on L5
            EXPECT_NEAR(r.sigma_rr, std::hypot(w, step) * cfg.rr_scale, 1e-5);
            EXPECT_NEAR(u.sigma_rr, w * cfg.rr_scale, 1e-5);
            EXPECT_LT(u.sigma_rr, r.sigma_rr);
            rates[r.band]++;
        }
        EXPECT_GE(rates[gnss_raw::kBandL1], 8);
        EXPECT_GE(rates[gnss_raw::kBandL5], 8);
        // one builder, a rounded epoch, an unrounded one, a rounded one again: each its own sigma
        RawMeasBuilder b(cfg);
        RawMeas m[RawEpoch::kMaxObs];
        const bool marks[4] = {false, true, true, false};
        for (bool mark : marks)
        {
            SCOPED_TRACE(mark ? "unrounded" : "rounded");
            ep.rr_unrounded = mark;
            ASSERT_EQ(b.build(ep, store, kGoldenRmRx, 0.0, m, RawEpoch::kMaxObs), n);
            for (int i = 0; i < n; ++i)
                if (m[i].has_rr)
                    EXPECT_EQ(m[i].sigma_rr, (mark ? unrounded : rounded)[i].sigma_rr) << i;
        }
    }
}

TEST(RawGnssMeas, AGlonassSatelliteGivesItsDopplerNotItsCode)
{
    // R11's broadcast set of 2026-11-21 (tb 16:15 UTC; gnss/eph.h's GLONASS layout), 866 s on: with the
    // PX1105R's GLONASS signal (its profile's: the only receiver that gives GLONASS) the builder fuses the
    // Doppler and reads the code for the transmit time alone (pr_fused false)
    gps_eph_t e{};
    e.valid = 1;
    e.sys = GNSS_SYS_GLO;
    e.prn = 11;
    e.week = 2445;
    e.toe = e.toc = 576918.0;
    e.iode = e.iodc = 77;
    e.af0 = -1.867301762104e-06;
    e.af1 = 9.094947017729e-13;
    const double pos[3] = {-1196560.058594, -19449728.02734, 16479836.42578};
    const double vel[3] = {926.9247055054, 2058.210372925, 2495.192527771};
    const double acc[3] = {0.0, -1.862645149231e-06, -2.793967723846e-06};
    for (int k = 0; k < 3; ++k)
    {
        e.glo_pos[k] = pos[k];
        e.glo_vel[k] = vel[k];
        e.glo_acc[k] = acc[k];
    }
    EphemerisStore store;
    ASSERT_TRUE(store.add(e));
    RawEpoch ep;
    ep.tow_s = 576918.0 + 866.0;
    ep.n = 1;
    ep.obs[0] = gnss_raw::RawObs{GNSS_SYS_GLO, 11, true, true, 34.0f, 2.05e7, -172.9, 0};
    RawMeasBuilder::Config cfg;
    cfg.sig[GNSS_SYS_GLO] = gnss_raw::px1105rProfile().sig[GNSS_SYS_GLO];
    RawMeasBuilder b(cfg);
    RawMeas m[RawEpoch::kMaxObs];
    ASSERT_EQ(b.build(ep, store, nullptr, 0.0, m, RawEpoch::kMaxObs), 1);
    EXPECT_EQ(m[0].sys, GNSS_SYS_GLO);
    EXPECT_EQ(m[0].prn, 11);
    EXPECT_FALSE(m[0].has_pr);
    EXPECT_TRUE(m[0].has_rr);
    EXPECT_FALSE(m[0].has_cr);
    // the satellite where gnss/eph.h puts it at the transmit time, and its clock drift back in the Doppler
    // (as the clock goes back into the code: rr = rate + c x the clock's rate, gamma_n's)
    double p[3], v[3], clk;
    const double t_tx = ep.tow_s - 2.05e7 / GNSS_C - gps_sat_clock(&e, ep.tow_s - 2.05e7 / GNSS_C);
    gps_sat_pos(&e, t_tx, p, v, &clk);
    for (int k = 0; k < 3; ++k)
    {
        EXPECT_NEAR(m[0].sat_pos[k], p[k], 0.01) << k;
        EXPECT_NEAR(m[0].sat_vel[k], v[k], 0.01) << k;
    }
    EXPECT_NEAR(m[0].rr, -172.9 + GNSS_C * e.af1, 1e-6);
    // under the profile's 25 dB-Hz floor: not built
    ep.obs[0].cn0_dbhz = 24.0f;
    RawMeasBuilder b2(cfg);
    EXPECT_EQ(b2.build(ep, store, nullptr, 0.0, m, RawEpoch::kMaxObs), 0);
}

TEST(RawGnssMeas, Lc86EpochKeepsOneL1SignalOfGpsGalileoAndBeiDou)
{
    rtcm3::MsmEpoch me{};
    me.gps_tow_ms = 123456789;
    auto cell = [](uint8_t gnss, uint8_t sv, uint8_t sig, double pr, float rate) {
        rtcm3::MsmCell c{};
        c.pseudorange_m = pr;
        c.phase_range_m = pr;
        c.rate_mps = rate;
        c.cn0_dbhz = 42.0f;
        c.lock_ms = 1000;
        c.gnss_id = gnss;
        c.sv_id = sv;
        c.sig_id = sig;
        return c;
    };
    me.cells[me.n_cells++] = cell(0, 5, 2, 2.1e7, -300.0f);          // GPS L1 C/A
    me.cells[me.n_cells++] = cell(0, 6, 15, 2.1e7, -300.0f);         // GPS, another signal
    me.cells[me.n_cells++] = cell(6, 3, 2, 2.1e7, -300.0f);          // GLONASS
    me.cells[me.n_cells++] = cell(2, 11, 2, 2.4e7, 150.0f);          // Galileo E1
    me.cells[me.n_cells++] = cell(3, 25, 2, 2.3e7, std::nanf(""));   // BeiDou B1I, no rate
    me.cells[me.n_cells++] = cell(5, 2, 2, 3.7e7, 10.0f);            // QZSS
    me.cells[me.n_cells++] = cell(0, 9, 2, std::nan(""), 12.0f);     // GPS, no pseudorange
    RawEpoch ep;
    ASSERT_TRUE(lc86::rawEpochFromMsm(me, ep));
    EXPECT_DOUBLE_EQ(ep.tow_s, 123456.789);
    ASSERT_EQ(ep.n, 4);
    EXPECT_EQ(ep.obs[0].sys, GNSS_SYS_GPS);
    EXPECT_EQ(ep.obs[0].prn, 5);
    EXPECT_TRUE(ep.obs[0].has_pr && ep.obs[0].has_rate);
    EXPECT_EQ(ep.obs[1].sys, GNSS_SYS_GAL);
    EXPECT_EQ(ep.obs[2].sys, GNSS_SYS_BDS);
    EXPECT_TRUE(ep.obs[2].has_pr);
    EXPECT_FALSE(ep.obs[2].has_rate);
    EXPECT_EQ(ep.obs[3].prn, 9);
    EXPECT_FALSE(ep.obs[3].has_pr);
    me.gps_tow_ms = rtcm3::kInvalidTow;      // GLONASS alone: no GPS time
    EXPECT_FALSE(lc86::rawEpochFromMsm(me, ep));
    EXPECT_EQ(ep.n, 0);
}

TEST(RawGnssMeas, AnEpochTakesThePvtWeekAcrossTheWeeksEnd)
{
    // the same week
    EXPECT_DOUBLE_EQ(lc86::epochGpsSeconds(345600000u, 2440, 345599000u), 2440 * 604800.0 + 345600.0);
    // the epoch just after the week ended, the latest $PQTMPVT just before
    EXPECT_DOUBLE_EQ(lc86::epochGpsSeconds(1000u, 2440, 604799000u), 2441 * 604800.0 + 1.0);
    // and the other way round
    EXPECT_DOUBLE_EQ(lc86::epochGpsSeconds(604799000u, 2441, 1000u), 2440 * 604800.0 + 604799.0);
}

TEST(RawGnssMeas, Lc86EpochCarriesThePhaseItsHalfCycleFlagAndLockTime)
{
    // The MSM7 phase range (DF397 + DF398 + DF406) as the observation's
    // carrier phase, its half-cycle flag (DF420) beside it; a phase the module
    // marked invalid is none
    rtcm3::MsmEpoch me{};
    me.gps_tow_ms = 123456789;
    auto cell = [](uint8_t gnss, uint8_t sv, double pr, double phase, bool half, uint32_t lock) {
        rtcm3::MsmCell c{};
        c.pseudorange_m = pr;
        c.phase_range_m = phase;
        c.rate_mps = -300.0f;
        c.cn0_dbhz = 42.0f;
        c.lock_ms = lock;
        c.gnss_id = gnss;
        c.sv_id = sv;
        c.sig_id = 2;
        c.half_cycle = half;
        return c;
    };
    me.cells[me.n_cells++] = cell(0, 5, 2.1e7, 2.1e7 + 3.25, false, 557056);           // GPS, locked
    me.cells[me.n_cells++] = cell(2, 11, 2.4e7, std::nan(""), false, 0);               // Galileo, no phase
    me.cells[me.n_cells++] = cell(3, 25, 2.3e7, 2.3e7 - 1.5, true, 64);                // BeiDou, half-cycle unresolved
    RawEpoch ep;
    ASSERT_TRUE(lc86::rawEpochFromMsm(me, ep));
    ASSERT_EQ(ep.n, 3);
    EXPECT_TRUE(ep.obs[0].has_phase);
    EXPECT_DOUBLE_EQ(ep.obs[0].phase_m, 2.1e7 + 3.25);
    EXPECT_FALSE(ep.obs[0].halfcyc);
    EXPECT_EQ(ep.obs[0].lock_ms, 557056u);
    EXPECT_FALSE(ep.obs[1].has_phase);
    EXPECT_EQ(ep.obs[1].phase_m, 0.0);
    EXPECT_TRUE(ep.obs[2].has_phase);
    EXPECT_DOUBLE_EQ(ep.obs[2].phase_m, 2.3e7 - 1.5);
    EXPECT_TRUE(ep.obs[2].halfcyc);
    EXPECT_EQ(ep.obs[2].lock_ms, 64u);
}

TEST(RawGnssMeas, TheBeetlesCarrierPhaseMovesWithItsDoppler)
{
    // The fixture's two epochs, a second apart: where a satellite's phase is
    // continuous across them (a phase at both, the lock time grown by the
    // second, no half cycle pending), its change over the second is its range
    // rate over the second -- the two Dopplers' mean, to their noise -- less a
    // rate common to every satellite (the receiver clock's, which the MSM7
    // Doppler has taken out and the phase has not). Two do here, G10 and G29:
    // the rest have no phase at one end or the other.
    const std::vector<RawEpoch> eps = parseEpochs();
    ASSERT_EQ(eps.size(), 2u);
    std::vector<double> excess;
    int continuous = 0;
    for (int j = 0; j < eps[1].n; ++j)
    {
        const gnss_raw::RawObs& b = eps[1].obs[j];
        for (int i = 0; i < eps[0].n; ++i)
        {
            const gnss_raw::RawObs& a = eps[0].obs[i];
            if (a.sys != b.sys || a.prn != b.prn || !a.has_phase || !b.has_phase || a.halfcyc || b.halfcyc
                || b.lock_ms < a.lock_ms + 900)
                continue;
            continuous++;
            SCOPED_TRACE(testing::Message() << "sys " << int(b.sys) << " prn " << int(b.prn));
            // within a code-minus-carrier's metres of the pseudorange
            EXPECT_NEAR(b.phase_m, b.pr_m, 30.0);
            excess.push_back((b.phase_m - a.phase_m) - 0.5 * (a.rate_mps + b.rate_mps));
        }
    }
    ASSERT_EQ(continuous, 2);
    // the common rate: the receiver's clock, a few m/s here
    EXPECT_LT(std::fabs(excess[0]), 5.0);
    // and each satellite's to the Dopplers' noise: a decimetre a second
    EXPECT_NEAR(excess[0], excess[1], 0.25);
}

// ---- the carrier range rate (RawMeasBuilder's carrierRate)

namespace
{

// An epoch tow - tow0 seconds after the fixture's first: each of its
// satellites with a pseudorange moved on by its range rate, a phase range a
// fixed distance from it, locked lock0 + the time since, at 42 dB-Hz.
RawEpoch carrierEpoch(const RawEpoch& first, double tow, uint32_t lock0 = 60000)
{
    RawEpoch ep;
    ep.tow_s = tow;
    const double dt = tow - first.tow_s;
    for (int i = 0; i < first.n; ++i)
    {
        const gnss_raw::RawObs& a = first.obs[i];
        if (!a.has_pr || !a.has_rate)
            continue;
        gnss_raw::RawObs o = a;
        o.pr_m = a.pr_m + a.rate_mps * dt;
        o.cn0_dbhz = 42.0f;
        o.has_phase = true;
        o.halfcyc = false;
        o.phase_m = o.pr_m + 1000.0 + 7.0 * o.prn;
        o.lock_ms = lock0 + static_cast<uint32_t>(std::lround(dt * 1000.0));
        ep.obs[ep.n++] = o;
    }
    return ep;
}

const RawMeas* findMeas(const RawMeas* m, int n, int sys, int prn)
{
    for (int i = 0; i < n; ++i)
        if (m[i].sys == sys && m[i].prn == prn)
            return &m[i];
    return nullptr;
}

int countCr(const RawMeas* m, int n)
{
    int c = 0;
    for (int i = 0; i < n; ++i)
        c += m[i].has_cr ? 1 : 0;
    return c;
}

}  // namespace

TEST(RawGnssMeas, TheCarrierRateIsThePhaseRangesChangeCorrectedAsTheCodeIs)
{
    const std::vector<RawEpoch> eps = parseEpochs();
    const EphemerisStore store = storeAll();
    RawMeasBuilder b;                          // the LC86G's: carrier rates built
    RawMeas m0[RawEpoch::kMaxObs], m1[RawEpoch::kMaxObs];
    // no receiver position: the satellite clock alone corrects either
    const int n0 = b.build(carrierEpoch(eps[0], eps[0].tow_s), store, nullptr, 0.0, m0, RawEpoch::kMaxObs);
    ASSERT_GE(n0, 8);
    EXPECT_EQ(countCr(m0, n0), 0);             // the first epoch: nothing to difference
    const int n1 = b.build(carrierEpoch(eps[0], eps[0].tow_s + 1.0), store, nullptr, 0.0, m1, RawEpoch::kMaxObs);
    ASSERT_EQ(n1, n0);
    EXPECT_EQ(countCr(m1, n1), n1);
    for (int i = 0; i < n1; ++i)
    {
        SCOPED_TRACE(testing::Message() << "sys " << int(m1[i].sys) << " prn " << int(m1[i].prn));
        const RawMeas* p = findMeas(m0, n0, m1[i].sys, m1[i].prn);
        ASSERT_NE(p, nullptr);
        EXPECT_FLOAT_EQ(m1[i].cr_dt, 1.0f);
        // the phase sits a fixed distance from the code here: its change is
        // the corrected code's (the satellite clock in both)
        EXPECT_NEAR(m1[i].cr_dphi_m, m1[i].pr - p->pr, 1e-6);
        for (int k = 0; k < 3; ++k)
            EXPECT_EQ(m1[i].sat_pos_prev[k], p->sat_pos[k]);
        // both ends' phase sigma at 42 dB-Hz, over the second, above the floor
        const gnss_raw::GnssSignalProfile& sig = b.config().sig[m1[i].sys];
        const double s = std::sqrt(2.0) * gnss_raw::phaseSigmaM(sig, 42.0f);
        EXPECT_NEAR(m1[i].sigma_cr, std::fmax(s, 0.008), 1e-7);
    }
    // with the receiver: the ionosphere, which advances the phase, comes off
    // with the other sign -- a millimetre's change over a second here
    RawMeasBuilder c;
    c.build(carrierEpoch(eps[0], eps[0].tow_s), store, kGoldenRmRx, 0.0, m0, RawEpoch::kMaxObs);
    const int n2 = c.build(carrierEpoch(eps[0], eps[0].tow_s + 1.0), store, kGoldenRmRx, 0.0, m1, RawEpoch::kMaxObs);
    ASSERT_GT(n2, 4);
    EXPECT_EQ(countCr(m1, n2), n2);
    for (int i = 0; i < n2; ++i)
    {
        const RawMeas* p = findMeas(m0, n2, m1[i].sys, m1[i].prn);
        ASSERT_NE(p, nullptr);
        EXPECT_NEAR(m1[i].cr_dphi_m, m1[i].pr - p->pr, 0.01);
    }
}

TEST(RawGnssMeas, AClimbsTroposphereComesOffTheCarrierRate)
{
    // 300 m up in the second: the troposphere's delay falls by a decimetre at
    // the zenith, more lower down, and the rate takes it out (a climbing
    // rocket's carrier would otherwise read it as a vertical velocity)
    const std::vector<RawEpoch> eps = parseEpochs();
    const EphemerisStore store = storeAll();
    double lat, lon, h, r_up[3];
    ecef_to_geo(kGoldenRmRx, &lat, &lon, &h);
    geo_to_ecef(lat, lon, h + 300.0, r_up);
    RawMeasBuilder::Config no_trop;
    no_trop.troposphere = false;
    RawMeasBuilder with, without(no_trop);
    RawMeas a0[RawEpoch::kMaxObs], a1[RawEpoch::kMaxObs], b0[RawEpoch::kMaxObs], b1[RawEpoch::kMaxObs];
    with.build(carrierEpoch(eps[0], eps[0].tow_s), store, kGoldenRmRx, 0.0, a0, RawEpoch::kMaxObs);
    without.build(carrierEpoch(eps[0], eps[0].tow_s), store, kGoldenRmRx, 0.0, b0, RawEpoch::kMaxObs);
    const int na = with.build(carrierEpoch(eps[0], eps[0].tow_s + 1.0), store, r_up, 0.0, a1, RawEpoch::kMaxObs);
    const int nb = without.build(carrierEpoch(eps[0], eps[0].tow_s + 1.0), store, r_up, 0.0, b1, RawEpoch::kMaxObs);
    ASSERT_EQ(na, nb);
    ASSERT_GT(na, 4);
    for (int i = 0; i < na; ++i)
    {
        SCOPED_TRACE(testing::Message() << "sys " << int(a1[i].sys) << " prn " << int(a1[i].prn));
        ASSERT_TRUE(a1[i].has_cr && b1[i].has_cr);
        const double trop_fall = a1[i].cr_dphi_m - b1[i].cr_dphi_m;
        EXPECT_GT(trop_fall, 0.05);
        EXPECT_LT(trop_fall, 2.0);             // 15 times the zenith's near the 3 deg mask
    }
}

TEST(RawGnssMeas, ACarrierRateNeedsAContinuousLockAtBothEnds)
{
    const std::vector<RawEpoch> eps = parseEpochs();
    const EphemerisStore store = storeAll();
    const double t0 = eps[0].tow_s;
    RawMeas m[RawEpoch::kMaxObs];
    auto rateOf = [&](RawMeasBuilder& b, const RawEpoch& e, int idx) -> bool {
        const int n = b.build(e, store, nullptr, 0.0, m, RawEpoch::kMaxObs);
        const RawMeas* x = findMeas(m, n, e.obs[idx].sys, e.obs[idx].prn);
        return x != nullptr && x->has_cr;
    };
    const RawEpoch e0 = carrierEpoch(eps[0], t0), e1 = carrierEpoch(eps[0], t0 + 1.0);
    {
        RawMeasBuilder b;                      // the reference: a rate
        rateOf(b, e0, 0);
        EXPECT_TRUE(rateOf(b, e1, 0));
    }
    {
        RawMeasBuilder b;                      // the lock time went back: a relock
        rateOf(b, e0, 0);
        RawEpoch e = e1;
        e.obs[0].lock_ms = 500;
        const int n = b.build(e, store, nullptr, 0.0, m, RawEpoch::kMaxObs);
        const RawMeas* x0 = findMeas(m, n, e.obs[0].sys, e.obs[0].prn);
        const RawMeas* x1 = findMeas(m, n, e.obs[1].sys, e.obs[1].prn);
        ASSERT_TRUE(x0 != nullptr && x1 != nullptr);
        EXPECT_FALSE(x0->has_cr);
        EXPECT_TRUE(x1->has_cr);               // the others are kept
    }
    {
        RawMeasBuilder b;                      // locked under min_lock_ms at the earlier end
        RawEpoch e = carrierEpoch(eps[0], t0, 400);
        rateOf(b, e, 0);
        EXPECT_FALSE(rateOf(b, carrierEpoch(eps[0], t0 + 1.0, 400), 0));
        EXPECT_TRUE(rateOf(b, carrierEpoch(eps[0], t0 + 2.0, 400), 0));   // 1,400 ms then
    }
    {
        RawMeasBuilder b;                      // the later end's lock younger than the interval
        rateOf(b, e0, 0);
        RawEpoch e = e1;
        for (int i = 0; i < e.n; ++i)
            e.obs[i].lock_ms = 60000;          // grown less than the second since: relocked between
        e.obs[0].lock_ms = 900;
        EXPECT_FALSE(rateOf(b, e, 0));
    }
    for (int end = 0; end < 2; ++end)
    {
        RawMeasBuilder b;                      // a half cycle pending at either end
        RawEpoch a = e0, c = e1;
        (end == 0 ? a : c).obs[0].halfcyc = true;
        rateOf(b, a, 0);
        EXPECT_FALSE(rateOf(b, c, 0)) << "end " << end;
    }
    for (int end = 0; end < 2; ++end)
    {
        RawMeasBuilder b;                      // under the system's carrier floor at either end
        RawEpoch a = e0, c = e1;
        const float floor = b.config().sig[a.obs[0].sys].cn0_min_cr;
        (end == 0 ? a : c).obs[0].cn0_dbhz = floor - 0.5f;
        rateOf(b, a, 0);
        EXPECT_FALSE(rateOf(b, c, 0)) << "end " << end;
        a.obs[0].cn0_dbhz = c.obs[0].cn0_dbhz = floor;   // at the floor: taken
        RawMeasBuilder d;
        rateOf(d, a, 0);
        EXPECT_TRUE(rateOf(d, c, 0)) << "end " << end;
    }
    {
        RawMeasBuilder b;                      // no phase at the earlier end
        RawEpoch a = e0;
        a.obs[0].has_phase = false;
        rateOf(b, a, 0);
        EXPECT_FALSE(rateOf(b, e1, 0));
    }
    {
        RawMeasBuilder b;                      // a gap: two seconds is not the epoch before
        rateOf(b, e0, 0);
        EXPECT_FALSE(rateOf(b, carrierEpoch(eps[0], t0 + 2.0), 0));
        EXPECT_TRUE(rateOf(b, carrierEpoch(eps[0], t0 + 3.0), 0));   // and from there it goes on
    }
    {
        RawMeasBuilder b;                      // missing for an epoch: it starts over
        rateOf(b, e0, 0);
        RawEpoch e = e1;
        const gnss_raw::RawObs missing = e.obs[0];
        e.obs[0] = e.obs[--e.n];
        b.build(e, store, nullptr, 0.0, m, RawEpoch::kMaxObs);
        RawEpoch back = carrierEpoch(eps[0], t0 + 2.0);
        const int n = b.build(back, store, nullptr, 0.0, m, RawEpoch::kMaxObs);
        const RawMeas* x = findMeas(m, n, missing.sys, missing.prn);
        ASSERT_NE(x, nullptr);
        EXPECT_FALSE(x->has_cr);
        EXPECT_GT(countCr(m, n), 0);           // the others went on
    }
    {
        RawMeasBuilder b;                      // an epoch only noted, not built: nothing to difference
        rateOf(b, e0, 0);
        b.noteEpoch(e1);
        EXPECT_FALSE(rateOf(b, carrierEpoch(eps[0], t0 + 2.0), 0));
    }
    {
        RawMeasBuilder b;                      // a position at one end, none at the other
        b.build(e0, store, kGoldenRmRx, 0.0, m, RawEpoch::kMaxObs);
        EXPECT_FALSE(rateOf(b, e1, 0));
        // and an ionosphere set between two epochs
        RawMeasBuilder c;
        c.build(e0, store, kGoldenRmRx, 0.0, m, RawEpoch::kMaxObs);
        c.setIono(goldenIono());
        const int n = c.build(e1, store, kGoldenRmRx, 0.0, m, RawEpoch::kMaxObs);
        EXPECT_EQ(countCr(m, n), 0);
        const int n2 = c.build(carrierEpoch(eps[0], t0 + 2.0), store, kGoldenRmRx, 0.0, m, RawEpoch::kMaxObs);
        EXPECT_EQ(countCr(m, n2), n2);
    }
    {
        RawMeasBuilder::Config off;            // the profile's mode off: none at all
        off.carrier = false;
        RawMeasBuilder b(off);
        b.build(e0, store, nullptr, 0.0, m, RawEpoch::kMaxObs);
        const int n = b.build(e1, store, nullptr, 0.0, m, RawEpoch::kMaxObs);
        EXPECT_EQ(countCr(m, n), 0);
    }
    {
        RawMeasBuilder b;                      // reset forgets every end
        rateOf(b, e0, 0);
        b.reset();
        EXPECT_FALSE(rateOf(b, e1, 0));
    }
}

TEST(RawGnssMeas, AnEpochBuiltInPartsGivesTheSameCarrierRates)
{
    const std::vector<RawEpoch> eps = parseEpochs();
    const EphemerisStore store = storeAll();
    const RawEpoch e0 = carrierEpoch(eps[0], eps[0].tow_s), e1 = carrierEpoch(eps[0], eps[0].tow_s + 1.0);
    RawMeas whole[RawEpoch::kMaxObs], parts[RawEpoch::kMaxObs];
    RawMeasBuilder a, b;
    a.build(e0, store, kGoldenRmRx, 0.0, whole, RawEpoch::kMaxObs);
    const int n = a.build(e1, store, kGoldenRmRx, 0.0, whole, RawEpoch::kMaxObs);
    for (const RawEpoch* e : {&e0, &e1})
    {
        b.begin(*e, kGoldenRmRx, 0.0);
        int k = 0;
        while (!b.done(*e))
            k = b.next(*e, store, parts, k, RawEpoch::kMaxObs, 2);
        ASSERT_EQ(k, n);
    }
    EXPECT_EQ(countCr(whole, n), n);
    for (int i = 0; i < n; ++i)
    {
        EXPECT_EQ(parts[i].has_cr, whole[i].has_cr);
        EXPECT_EQ(parts[i].cr_dphi_m, whole[i].cr_dphi_m);
        EXPECT_EQ(parts[i].sigma_cr, whole[i].sigma_cr);
    }
    // an epoch begun and left half built keeps the last epoch's ends
    RawMeas again[RawEpoch::kMaxObs];
    RawMeasBuilder c;
    c.build(e0, store, kGoldenRmRx, 0.0, again, RawEpoch::kMaxObs);
    c.begin(e1, kGoldenRmRx, 0.0);
    c.next(e1, store, again, 0, RawEpoch::kMaxObs, 3);   // abandoned
    const int n2 = c.build(e1, store, kGoldenRmRx, 0.0, again, RawEpoch::kMaxObs);
    EXPECT_EQ(countCr(again, n2), n2);
}

TEST(RawGnssMeas, TheBeetlesOwnEpochsGiveTwoCarrierRates)
{
    // The fixture's second epoch built after its first: G10 and G29 had a
    // continuous phase (above), the rest none at one end or the other. Their
    // rates against the Dopplers: a common clock rate and a decimetre's noise.
    const std::vector<RawEpoch> eps = parseEpochs();
    const EphemerisStore store = storeAll();
    RawMeasBuilder b;
    b.setIono(goldenIono());
    RawMeas m0[RawEpoch::kMaxObs], m[RawEpoch::kMaxObs];
    b.build(eps[0], store, kGoldenRmRx, kGoldenRmGPeak, m0, RawEpoch::kMaxObs);
    const int n = b.build(eps[1], store, kGoldenRmRx, kGoldenRmGPeak, m, RawEpoch::kMaxObs);
    ASSERT_EQ(n, kGoldenRmMeasN);
    std::vector<double> excess;
    for (int i = 0; i < n; ++i)
    {
        if (!m[i].has_cr)
            continue;
        EXPECT_EQ(m[i].sys, GNSS_SYS_GPS);
        EXPECT_TRUE(m[i].prn == 10 || m[i].prn == 29) << int(m[i].prn);
        EXPECT_FLOAT_EQ(m[i].cr_dt, 1.0f);
        const RawMeas* p = findMeas(m0, kGoldenRmMeasN, m[i].sys, m[i].prn);
        ASSERT_NE(p, nullptr);
        excess.push_back(m[i].cr_dphi_m / m[i].cr_dt - 0.5 * (m[i].rr + p->rr));
    }
    ASSERT_EQ(excess.size(), 2u);
    EXPECT_LT(std::fabs(excess[0]), 5.0);
    EXPECT_NEAR(excess[0], excess[1], 0.25);
}
