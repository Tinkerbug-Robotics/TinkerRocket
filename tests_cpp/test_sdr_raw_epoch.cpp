// Host tests for the gnss-sdr-dev board's epochs as the raw-GNSS filter takes
// them (TR_GNSSReceiverSdr_Serial/SdrRawEpoch.h): each epoch made whole by
// its 4001, the board's clock steps put back into every range and the time of
// week, its marks obeyed, one signal a system kept, the fused grid, and what a
// lost or lone record does. On the board's recorded stream
// (fixtures/sdr_rtcm_stream.h), with records re-made where a test needs
// another step sum or marks. And the L5 band's cells (MSM signal 23): put into
// the recorded MSM7s beside their own, they go after every L1-band cell with a
// C/N0 and a lock time alone, and the L1 band's come out as without them.
// With Config::l5_rates a settled L5-band cell brings its Doppler and its
// pseudorange too, a mark takes from it what it takes from its L1-band cell,
// its Doppler's mean is its own -- and the L1 band's still come out the same.
#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <vector>

#include "Rtcm3Msm.h"
#include "SdrRawEpoch.h"
#include "fixtures/sdr_rtcm_stream.h"

using namespace sdr_rtcm;

namespace {

std::vector<std::vector<uint8_t>> frames()
{
    std::vector<std::vector<uint8_t>> out;
    size_t i = 0;
    while (i + 6 <= sizeof(kSdrStream))
    {
        const size_t len = 6 + (((kSdrStream[i + 1] & 3) << 8) | kSdrStream[i + 2]);
        out.emplace_back(kSdrStream + i, kSdrStream + i + len);
        i += len;
    }
    return out;
}

// A 4001 sub-type 1 written to its layout (receiver/core/nav/rtcm_msm.c
// rtcm_tr_epoch_encode), with the tail when it has marks.
std::vector<uint8_t> record(const TrEpoch& e, bool tail)
{
    std::vector<uint8_t> m(80, 0);
    size_t pos = 0;
    auto put = [&](uint64_t v, int n) {
        for (int i = n - 1; i >= 0; i--, pos++)
            if ((v >> i) & 1U) m[pos / 8] |= static_cast<uint8_t>(0x80 >> (pos % 8));
    };
    put(kTrMessage, 12);
    put(kTrEpoch, 4);
    put(e.week, 16);
    put(e.tow_ms, 30);
    put(static_cast<uint64_t>(e.shift_ns) & 0xFFFFF, 20);
    put(e.clk_steps, 16);
    put(static_cast<uint64_t>(std::llround(e.clk_step_m * 1000.0)) & 0xFFFFFFFFFFFFull, 48);
    put(e.mode, 2);
    put(e.nobs, 6);
    put(e.sample & 0xFFFFFFFFFFFFull, 48);
    if (tail)
    {
        put(e.ndrop, 6);
        put(e.nmark, 6);
        for (int k = 0; k < e.nmark; k++)
        {
            put(e.mark[k].sys, 2);
            put(e.mark[k].prn, 6);
            put(e.mark[k].flags, 2);
        }
    }
    m.resize((pos + 7) / 8);
    std::vector<uint8_t> f = {0xD3, static_cast<uint8_t>(m.size() >> 8), static_cast<uint8_t>(m.size())};
    f.insert(f.end(), m.begin(), m.end());
    const uint32_t crc = rtcm3::crc24q(f.data(), f.size());
    f.push_back(static_cast<uint8_t>(crc >> 16));
    f.push_back(static_cast<uint8_t>(crc >> 8));
    f.push_back(static_cast<uint8_t>(crc));
    return f;
}

struct Assembled
{
    std::vector<SdrEpoch> epochs;
    SdrEpochAssembler::Counts counts;
    SdrDopplerMeanStats mean;
};

Assembled feed(const std::vector<std::vector<uint8_t>>& fs, const SdrEpochAssembler::Config& cfg)
{
    SdrEpochAssembler a(cfg);
    Assembled r;
    int64_t t = 1000;
    for (const auto& f : fs)
    {
        SdrEpoch e;
        t += 500;
        if (a.onFrame(f.data(), f.size(), t, e)) r.epochs.push_back(e);
    }
    r.counts = a.counts();
    r.mean = a.meanStats();
    return r;
}

constexpr double kSum = 2591783.819;   // the fixture's step sum (18 steps)

// ── The L5 band's cells, put into the recorded MSM7s ────────────────────

// An RTCM payload's bits, most significant first.
struct BitReader
{
    const uint8_t* p;
    size_t pos = 0;
    uint64_t u(int n)
    {
        uint64_t v = 0;
        for (int i = 0; i < n; i++, pos++) v = (v << 1) | ((p[pos / 8] >> (7 - pos % 8)) & 1U);
        return v;
    }
};
struct BitWriter
{
    std::vector<uint8_t> m;
    size_t pos = 0;
    void u(uint64_t v, int n)
    {
        for (int i = n - 1; i >= 0; i--, pos++)
        {
            if (pos / 8 >= m.size()) m.push_back(0);
            if ((v >> i) & 1U) m[pos / 8] |= static_cast<uint8_t>(0x80 >> (pos % 8));
        }
    }
};

// An L5-band cell for an MSM7's sat-th satellite (in its mask's order), with
// this C/N0 and lock-time indicator (DF407); alone: the satellite's own cell
// taken out, a satellite on the L5 band only.
struct L5Add
{
    int      sat;
    double   cn0_dbhz;
    uint16_t lock_ind;
    bool     alone;
};

// One of the recorded MSM7s (a signal a satellite) with MSM signal 23 cells
// put in: its header, satellites and satellite data bit for bit, and each
// cell of its own as it was. A new cell carries its satellite's own fine
// pseudorange, phase and Doppler -- valid ones, which the assembler is to
// leave out. Signal 23 sorts after GPS's and Galileo's signal 2 and before
// BeiDou's 31, so in a 1127 the L5-band cell comes first.
std::vector<uint8_t> withL5(const std::vector<uint8_t>& frame, const std::vector<L5Add>& add)
{
    BitReader r{frame.data() + 3};
    BitWriter w;
    w.u(r.u(36), 36);   // the header: 73 bits up to the satellite mask
    w.u(r.u(37), 37);
    const uint64_t sats = r.u(64);
    w.u(sats, 64);
    const uint32_t sigs = static_cast<uint32_t>(r.u(32));
    int own = 0;
    for (int i = 0; i < 32; i++)
        if ((sigs >> (31 - i)) & 1U) own = i + 1;
    w.u(sigs | (1U << (32 - kMsmSigL5)), 32);
    const int ns = __builtin_popcountll(sats);
    r.u(ns);   // its cell mask: a cell a satellite
    const bool l5_first = kMsmSigL5 < own;
    struct Cell
    {
        int sat;
        const L5Add* l5;   // nullptr: the satellite's own
    };
    std::vector<Cell> cells;
    for (int sat = 0; sat < ns; sat++)
    {
        const L5Add* a = nullptr;
        for (const L5Add& x : add)
            if (x.sat == sat) a = &x;
        const bool has_own = a == nullptr || !a->alone;
        w.u(l5_first ? a != nullptr : has_own, 1);
        w.u(l5_first ? has_own : a != nullptr, 1);
        if (l5_first && a != nullptr) cells.push_back({sat, a});
        if (has_own) cells.push_back({sat, nullptr});
        if (!l5_first && a != nullptr) cells.push_back({sat, a});
    }
    for (int left = 36 * ns; left > 0; left -= 32)   // the satellite data
        w.u(r.u(left < 32 ? left : 32), left < 32 ? left : 32);
    // the cells' six fields, each for every cell: DF405, DF406, DF407, DF420, DF408, DF404
    static const int kBits[6] = {20, 24, 10, 1, 10, 15};
    for (int f = 0; f < 6; f++)
    {
        std::vector<uint64_t> v(static_cast<size_t>(ns));
        for (int sat = 0; sat < ns; sat++) v[static_cast<size_t>(sat)] = r.u(kBits[f]);
        for (const Cell& c : cells)
        {
            uint64_t x = v[static_cast<size_t>(c.sat)];
            if (c.l5 != nullptr && f == 2) x = c.l5->lock_ind;
            if (c.l5 != nullptr && f == 3) x = 0;
            if (c.l5 != nullptr && f == 4) x = static_cast<uint64_t>(std::llround(c.l5->cn0_dbhz * 16.0));
            w.u(x, kBits[f]);
        }
    }
    std::vector<uint8_t> f = {0xD3, static_cast<uint8_t>(w.m.size() >> 8), static_cast<uint8_t>(w.m.size())};
    f.insert(f.end(), w.m.begin(), w.m.end());
    const uint32_t crc = rtcm3::crc24q(f.data(), f.size());
    f.push_back(static_cast<uint8_t>(crc >> 16));
    f.push_back(static_cast<uint8_t>(crc >> 8));
    f.push_back(static_cast<uint8_t>(crc));
    return f;
}

// The recorded stream with five satellites also on the L5 band at every
// epoch: two GPS (the 1077's first and fourth), a Galileo (the 1097's third)
// and two BeiDou (the 1127's second and seventh).
std::vector<std::vector<uint8_t>> framesWithL5()
{
    auto fs = frames();
    for (size_t k = 5; k + 3 < fs.size(); k += 4)
    {
        fs[k] = withL5(fs[k], {{0, 41.5, 300, false}, {3, 38.0, 200, false}});
        fs[k + 1] = withL5(fs[k + 1], {{2, 44.25, 400, false}});
        fs[k + 2] = withL5(fs[k + 2], {{1, 36.0, 100, false}, {6, 33.5, 64, false}});
    }
    return fs;
}

// The same observation, field for field.
void expectSame(const gnss_raw::RawObs& a, const gnss_raw::RawObs& b)
{
    EXPECT_EQ(a.sys, b.sys);
    EXPECT_EQ(a.prn, b.prn);
    EXPECT_EQ(a.band, b.band);
    EXPECT_EQ(a.has_pr, b.has_pr);
    EXPECT_EQ(a.has_rate, b.has_rate);
    EXPECT_EQ(a.has_phase, b.has_phase);
    EXPECT_EQ(a.halfcyc, b.halfcyc);
    EXPECT_EQ(a.pr_l1, b.pr_l1);
    EXPECT_EQ(a.cn0_dbhz, b.cn0_dbhz);
    EXPECT_EQ(a.lock_ms, b.lock_ms);
    EXPECT_EQ(a.pr_m, b.pr_m);
    EXPECT_EQ(a.rate_mps, b.rate_mps);
    EXPECT_EQ(a.phase_m, b.phase_m);
}

// An L5-band row: its satellite, its C/N0 and lock time, and nothing measured.
void expectL5(const gnss_raw::RawObs& o, const gnss_raw::RawObs& its_l1, float cn0, uint16_t lock_ind)
{
    EXPECT_EQ(o.sys, its_l1.sys);
    EXPECT_EQ(o.prn, its_l1.prn);
    EXPECT_EQ(o.band, gnss_raw::kBandL5);
    EXPECT_FALSE(o.has_pr);
    EXPECT_FALSE(o.has_rate);
    EXPECT_FALSE(o.has_phase);
    EXPECT_FALSE(o.halfcyc);
    EXPECT_FALSE(o.pr_l1);
    EXPECT_EQ(o.pr_m, 0.0);
    EXPECT_EQ(o.rate_mps, 0.0);
    EXPECT_EQ(o.phase_m, 0.0);
    EXPECT_FLOAT_EQ(o.cn0_dbhz, cn0);
    EXPECT_EQ(o.lock_ms, rtcm3::lockTimeMs(lock_ind));
}

}  // namespace

TEST(SdrRawEpoch, EveryEpochIsMadeWholeByItsRecord)
{
    const Assembled r = feed(frames(), SdrEpochAssembler::Config());
    ASSERT_EQ(r.epochs.size(), kSdrStreamEpochs);
    EXPECT_EQ(r.counts.epochs, kSdrStreamEpochs);
    EXPECT_EQ(r.counts.msm, 3 * kSdrStreamEpochs);
    EXPECT_EQ(r.counts.no_record, 0u);
    EXPECT_EQ(r.counts.lone_record, 0u);
    EXPECT_EQ(r.counts.short_epochs, 0u);
    EXPECT_EQ(r.counts.other_signal, 0u);
    uint32_t tow = kSdrStreamFirstEpochTow;
    for (const SdrEpoch& e : r.epochs)
    {
        EXPECT_EQ(e.tow_ms, tow);
        EXPECT_EQ(e.week, 2443);
        EXPECT_DOUBLE_EQ(e.gps_s, 2443 * 604800.0 + tow * 1.0e-3);
        EXPECT_EQ(e.nobs, 18);
        EXPECT_EQ(e.mode, 1);
        ASSERT_EQ(e.epoch.n, 18);
        int n[3] = {};
        for (int i = 0; i < e.epoch.n; i++) n[e.epoch.obs[i].sys]++;
        EXPECT_EQ(n[GNSS_SYS_GPS], 5);
        EXPECT_EQ(n[GNSS_SYS_GAL], 6);
        EXPECT_EQ(n[GNSS_SYS_BDS], 7);   // the B1C pilot, MSM signal 31
        tow += 10;
    }
}

TEST(SdrRawEpoch, TheClockStepsGoBackIntoEveryRangeAndTheTimeOfWeek)
{
    SdrEpochAssembler::Config raw;
    raw.restore_steps = false;
    const Assembled as_sent = feed(frames(), raw);
    const Assembled fixed = feed(frames(), SdrEpochAssembler::Config());
    ASSERT_EQ(as_sent.epochs.size(), fixed.epochs.size());
    for (size_t k = 0; k < fixed.epochs.size(); k++)
    {
        const SdrEpoch& a = as_sent.epochs[k];
        const SdrEpoch& b = fixed.epochs[k];
        EXPECT_DOUBLE_EQ(a.step_m, 0.0);
        EXPECT_NEAR(b.step_m, kSum, 1e-6);
        EXPECT_NEAR(b.epoch.tow_s - a.epoch.tow_s, kSum / kC, 1e-10);
        EXPECT_DOUBLE_EQ(b.gps_s, a.gps_s);   // the GPS instant to place is the tag either way
        for (int i = 0; i < b.epoch.n; i++)
        {
            EXPECT_NEAR(b.epoch.obs[i].pr_m - a.epoch.obs[i].pr_m, kSum, 1e-6);
            if (b.epoch.obs[i].has_phase)
                EXPECT_NEAR(b.epoch.obs[i].phase_m - a.epoch.obs[i].phase_m, kSum, 1e-6);
            EXPECT_DOUBLE_EQ(b.epoch.obs[i].rate_mps, a.epoch.obs[i].rate_mps);   // a step moves no rate
            // each satellite's transmit time is the tag's: tow_s - pr / c the same
            EXPECT_NEAR(b.epoch.tow_s - b.epoch.obs[i].pr_m / kC, a.epoch.tow_s - a.epoch.obs[i].pr_m / kC, 1e-10);
        }
    }
}

TEST(SdrRawEpoch, AStepBetweenTwoEpochsLeavesTheRangesContinuous)
{
    // The second epoch's record says the clock stepped by -332.857 m (the V10
    // log's first): whatever its MSMs carried, its ranges come out moved by
    // the new sum, so the board's own jump of +332.857 m cancels.
    auto fs = frames();
    TrEpoch rec;
    ASSERT_TRUE(decodeTrEpoch(fs[12].data(), fs[12].size(), rec));
    rec.clk_steps++;
    rec.clk_step_m -= 332.857;
    fs[12] = record(rec, false);
    const Assembled r = feed(fs, SdrEpochAssembler::Config());
    ASSERT_EQ(r.epochs.size(), kSdrStreamEpochs);
    EXPECT_NEAR(r.epochs[1].step_m - r.epochs[0].step_m, -332.857, 1e-6);
    EXPECT_NEAR(r.epochs[2].step_m, kSum, 1e-6);
}

TEST(SdrRawEpoch, TheBoardsMarksLeaveOutWhatTheyCover)
{
    auto fs = frames();
    TrEpoch rec;
    ASSERT_TRUE(decodeTrEpoch(fs[8].data(), fs[8].size(), rec));
    // the first epoch's GPS 16 (left out of the fix) and BeiDou 20 (a new channel)
    rec.nmark = 2;
    rec.mark[0] = TrMark{GNSS_SYS_GPS, 16, kMarkFix};
    rec.mark[1] = TrMark{GNSS_SYS_BDS, 20, kMarkNew};
    rec.ndrop = 1;
    fs[8] = record(rec, true);
    TrEpoch back;
    ASSERT_TRUE(decodeTrEpoch(fs[8].data(), fs[8].size(), back));
    EXPECT_TRUE(back.has_tail);
    EXPECT_EQ(back.ndrop, 1);
    ASSERT_EQ(back.nmark, 2);
    EXPECT_EQ(back.mark[1].sys, GNSS_SYS_BDS);
    EXPECT_EQ(back.mark[1].prn, 20);
    EXPECT_EQ(back.mark[1].flags, kMarkNew);

    auto find = [](const SdrEpoch& e, uint8_t sys, uint8_t prn) -> const gnss_raw::RawObs* {
        for (int i = 0; i < e.epoch.n; i++)
            if (e.epoch.obs[i].sys == sys && e.epoch.obs[i].prn == prn) return &e.epoch.obs[i];
        return nullptr;
    };
    const Assembled r = feed(fs, SdrEpochAssembler::Config());
    ASSERT_FALSE(r.epochs.empty());
    const gnss_raw::RawObs* g16 = find(r.epochs[0], GNSS_SYS_GPS, 16);
    const gnss_raw::RawObs* c20 = find(r.epochs[0], GNSS_SYS_BDS, 20);
    ASSERT_TRUE(g16 && c20);
    EXPECT_FALSE(g16->has_pr);
    EXPECT_FALSE(g16->has_phase);
    EXPECT_TRUE(g16->has_rate);       // its Doppler stays: the fix's test was on the range
    EXPECT_FALSE(c20->has_pr);
    EXPECT_FALSE(c20->has_rate);      // a channel not settled: nothing of it
    EXPECT_EQ(r.counts.marked_pr, 2u);
    EXPECT_EQ(r.counts.marked_rate, 1u);
    EXPECT_EQ(r.epochs[0].ndrop, 1);
    // the next epoch is unmarked
    EXPECT_TRUE(find(r.epochs[1], GNSS_SYS_GPS, 16)->has_pr);

    SdrEpochAssembler::Config keep;
    keep.drop_fix_marked = false;
    keep.drop_new_marked = false;
    const Assembled k = feed(fs, keep);
    EXPECT_TRUE(find(k.epochs[0], GNSS_SYS_GPS, 16)->has_pr);
    EXPECT_TRUE(find(k.epochs[0], GNSS_SYS_BDS, 20)->has_rate);
    EXPECT_EQ(k.counts.marked_pr, 0u);
}

TEST(SdrRawEpoch, TheFusedGridTakesTheFirstEpochOfEachPeriod)
{
    // The board's epochs sit at their own millisecond phase (the V10 log's end
    // in 7 ms): the grid is each period's first, not a whole multiple
    SdrEpochAssembler::Config c;
    c.fuse_period_ms = 100;
    const Assembled r = feed(frames(), c);
    ASSERT_EQ(r.epochs.size(), 2u);   // 156619330 opens one period, 156619400 the next
    EXPECT_EQ(r.epochs[0].tow_ms, kSdrStreamFirstEpochTow);
    EXPECT_EQ(r.epochs[1].tow_ms, 156619400u);
    EXPECT_EQ(r.counts.off_grid, kSdrStreamEpochs - 2);
    c.fuse_period_ms = 20;   // 330 alone in its period, then 340/350, 360/370, 380/390, 400/410, 420
    EXPECT_EQ(feed(frames(), c).epochs.size(), 6u);
}

TEST(SdrRawEpoch, ALostRecordCostsOnlyItsEpoch)
{
    auto fs = frames();
    fs.erase(fs.begin() + 12);   // the second epoch's 4001
    const Assembled r = feed(fs, SdrEpochAssembler::Config());
    EXPECT_EQ(r.epochs.size(), kSdrStreamEpochs - 1);
    EXPECT_EQ(r.counts.no_record, 1u);
    EXPECT_EQ(r.epochs[1].tow_ms, kSdrStreamFirstEpochTow + 20);
    // and a record with no MSMs of its time is counted, not made into an epoch
    auto lone = frames();
    lone.erase(lone.begin() + 9, lone.begin() + 12);   // the second epoch's three MSMs
    const Assembled l = feed(lone, SdrEpochAssembler::Config());
    EXPECT_EQ(l.epochs.size(), kSdrStreamEpochs - 1);
    EXPECT_EQ(l.counts.lone_record, 1u);
}

TEST(SdrRawEpoch, OtherMessagesPassThrough)
{
    // the fix and the ephemerides make no epoch and leave a pending one alone
    auto fs = frames();
    std::vector<std::vector<uint8_t>> interleaved(fs.begin() + 5, fs.begin() + 8);   // an epoch's MSMs
    interleaved.push_back(fs[0]);                                                  // the fix
    interleaved.push_back(fs[1]);                                                  // an ephemeris
    interleaved.push_back(fs[8]);                                                  // its record
    const Assembled r = feed(interleaved, SdrEpochAssembler::Config());
    ASSERT_EQ(r.epochs.size(), 1u);
    EXPECT_EQ(r.epochs[0].epoch.n, 18);
}

TEST(SdrRawEpoch, TheL5BandsCellsGoInAfterTheL1BandsWithNothingMeasured)
{
    const Assembled plain = feed(frames(), SdrEpochAssembler::Config());
    const Assembled r = feed(framesWithL5(), SdrEpochAssembler::Config());
    ASSERT_EQ(r.epochs.size(), kSdrStreamEpochs);
    EXPECT_EQ(r.counts.cells, plain.counts.cells);
    EXPECT_EQ(r.counts.l5_cells, 5 * kSdrStreamEpochs);
    EXPECT_EQ(r.counts.other_signal, 0u);
    EXPECT_EQ(r.counts.full, 0u);
    EXPECT_EQ(r.counts.short_epochs, 0u);
    for (size_t k = 0; k < r.epochs.size(); k++)
    {
        const gnss_raw::RawEpoch& a = plain.epochs[k].epoch;
        const gnss_raw::RawEpoch& b = r.epochs[k].epoch;
        ASSERT_EQ(a.n, 18);
        ASSERT_EQ(b.n, 18 + 5);
        EXPECT_EQ(b.tow_s, a.tow_s);
        EXPECT_EQ(r.epochs[k].step_m, plain.epochs[k].step_m);
        // the L1 band's rows, each where it was and as it was (the clock's steps put back the same)
        for (int i = 0; i < 18; i++) expectSame(a.obs[i], b.obs[i]);
        // then the L5 band's, in their messages' order: GPS (rows 0-4 its
        // L1-band ones), Galileo (5-10), BeiDou (11-17), whose signal 23 came
        // before its satellite's 31 in the message
        expectL5(b.obs[18], a.obs[0], 41.5f, 300);
        expectL5(b.obs[19], a.obs[3], 38.0f, 200);
        expectL5(b.obs[20], a.obs[5 + 2], 44.25f, 400);
        expectL5(b.obs[21], a.obs[11 + 1], 36.0f, 100);
        expectL5(b.obs[22], a.obs[11 + 6], 33.5f, 64);
    }
}

TEST(SdrRawEpoch, ASatelliteOnTheL5BandAloneIsStillHandedOver)
{
    auto fs = frames();
    const Assembled plain = feed(fs, SdrEpochAssembler::Config());
    fs[5] = withL5(fs[5], {{1, 39.0, 250, true}});   // the first epoch's second GPS satellite: no L1 C/A cell
    const Assembled r = feed(fs, SdrEpochAssembler::Config());
    ASSERT_FALSE(r.epochs.empty());
    const gnss_raw::RawEpoch& a = plain.epochs[0].epoch;
    const gnss_raw::RawEpoch& b = r.epochs[0].epoch;
    ASSERT_EQ(b.n, 18);                 // 17 on the L1 band and the one on the L5 band
    expectSame(a.obs[0], b.obs[0]);
    for (int i = 1; i < 17; i++) expectSame(a.obs[i + 1], b.obs[i]);
    expectL5(b.obs[17], a.obs[1], 39.0f, 250);
    EXPECT_EQ(r.counts.short_epochs, 0u);   // 18 cells came, as the record says
    EXPECT_EQ(r.epochs[1].epoch.n, 18);     // the next epoch is the recorded one
    EXPECT_EQ(r.epochs[1].epoch.obs[17].band, gnss_raw::kBandL1);
}

TEST(SdrRawEpoch, AMarkAndTheDopplerMeansTakeNothingFromAnL5Cell)
{
    // The fourth epoch marks the first GPS satellite as a new channel: in
    // both streams its L1-band cell loses everything, and the L5-band row,
    // with nothing to lose, still shows its signal
    auto plain_fs = frames();
    auto l5_fs = framesWithL5();
    TrEpoch rec;
    ASSERT_TRUE(decodeTrEpoch(plain_fs[20].data(), plain_fs[20].size(), rec));
    const Assembled unmarked = feed(plain_fs, SdrEpochAssembler::Config());
    rec.nmark = 1;
    rec.mark[0] = TrMark{GNSS_SYS_GPS, unmarked.epochs[3].epoch.obs[0].prn, kMarkNew};
    plain_fs[20] = l5_fs[20] = record(rec, true);

    const Assembled plain = feed(plain_fs, SdrEpochAssembler::Config());
    const Assembled r = feed(l5_fs, SdrEpochAssembler::Config());
    ASSERT_EQ(r.epochs.size(), kSdrStreamEpochs);
    EXPECT_EQ(plain.counts.marked_pr, 1u);
    EXPECT_EQ(plain.counts.marked_rate, 1u);
    EXPECT_EQ(r.counts.marked_pr, 1u);      // the L5-band row adds none
    EXPECT_EQ(r.counts.marked_rate, 1u);
    EXPECT_FALSE(r.epochs[3].epoch.obs[0].has_pr);
    EXPECT_FALSE(r.epochs[3].epoch.obs[0].has_rate);
    for (int i = 0; i < 18; i++) expectSame(plain.epochs[3].epoch.obs[i], r.epochs[3].epoch.obs[i]);
    expectL5(r.epochs[3].epoch.obs[18], unmarked.epochs[3].epoch.obs[0], 41.5f, 300);

    // On the fused grid with the Dopplers' means: the second grid epoch
    // (156619400) closes a window of seven epochs, the marked one among them.
    // The means, what was dropped and the counts are the L1 band's alone
    SdrEpochAssembler::Config c;
    c.fuse_period_ms = 100;
    c.mean.n = 7;
    c.mean.period_ms = 10;
    const Assembled gp = feed(plain_fs, c);
    const Assembled gr = feed(l5_fs, c);
    ASSERT_EQ(gp.epochs.size(), 2u);
    ASSERT_EQ(gr.epochs.size(), 2u);
    EXPECT_EQ(gp.epochs[1].rr_mean, 1);
    EXPECT_GT(gp.mean.means, 0u);
    EXPECT_EQ(gp.mean.alone_missing, 1u);   // the marked satellite's Doppler: missing from one epoch of the window
    for (size_t k = 0; k < 2; k++)
    {
        EXPECT_EQ(gr.epochs[k].rr_mean, gp.epochs[k].rr_mean);
        ASSERT_EQ(gr.epochs[k].epoch.n, 18 + 5);
        for (int i = 0; i < 18; i++) expectSame(gp.epochs[k].epoch.obs[i], gr.epochs[k].epoch.obs[i]);
        for (int i = 18; i < 23; i++) EXPECT_FALSE(gr.epochs[k].epoch.obs[i].has_rate);
    }
    EXPECT_EQ(gr.mean.epochs, gp.mean.epochs);
    EXPECT_EQ(gr.mean.dopplers, gp.mean.dopplers);
    EXPECT_EQ(gr.mean.means, gp.mean.means);
    EXPECT_EQ(gr.mean.alone_epoch, gp.mean.alone_epoch);
    EXPECT_EQ(gr.mean.alone_missing, gp.mean.alone_missing);
    EXPECT_EQ(gr.mean.alone_lock, gp.mean.alone_lock);
    EXPECT_EQ(gr.mean.alone_step, gp.mean.alone_step);
}

TEST(SdrRawEpoch, MoreCellsThanAnEpochHoldsCostTheL5BandsFirst)
{
    // An epoch's three MSM7s sent twice over, every satellite on both bands:
    // 36 L1-band cells and 36 of the L5 band's for the 48 rows an epoch has
    const auto fs = frames();
    const std::vector<uint8_t> gps = withL5(fs[5], {{0, 40, 100, false}, {1, 40, 100, false}, {2, 40, 100, false},
                                                    {3, 40, 100, false}, {4, 40, 100, false}});
    const std::vector<uint8_t> gal = withL5(fs[6], {{0, 40, 100, false}, {1, 40, 100, false}, {2, 40, 100, false},
                                                    {3, 40, 100, false}, {4, 40, 100, false}, {5, 40, 100, false}});
    const std::vector<uint8_t> bds = withL5(fs[7], {{0, 40, 100, false}, {1, 40, 100, false}, {2, 40, 100, false},
                                                    {3, 40, 100, false}, {4, 40, 100, false}, {5, 40, 100, false},
                                                    {6, 40, 100, false}});
    const Assembled r = feed({gps, gal, bds, gps, gal, bds, fs[8]}, SdrEpochAssembler::Config());
    ASSERT_EQ(r.epochs.size(), 1u);
    const gnss_raw::RawEpoch& e = r.epochs[0].epoch;
    ASSERT_EQ(e.n, gnss_raw::RawEpoch::kMaxObs);
    for (int i = 0; i < 36; i++) EXPECT_EQ(e.obs[i].band, gnss_raw::kBandL1) << i;
    for (int i = 36; i < 48; i++) EXPECT_EQ(e.obs[i].band, gnss_raw::kBandL5) << i;
    EXPECT_TRUE(e.obs[35].has_pr);          // the last L1-band cell, whole
    EXPECT_EQ(r.counts.cells, 36u);
    EXPECT_EQ(r.counts.l5_cells, 12u);
    EXPECT_EQ(r.counts.full, 24u);
}

// ── The L5 band's Dopplers (Config::l5_rates) ──────────────────────────

// An L5-band row with its Doppler: the cell's own (the fixture's L5-band
// cells carry their satellite's L1-band fine fields, so the L1 row's values),
// its pseudorange on the unstepped clock, and no phase.
void expectL5Rate(const gnss_raw::RawObs& o, const gnss_raw::RawObs& its_l1, float cn0, uint16_t lock_ind)
{
    EXPECT_EQ(o.sys, its_l1.sys);
    EXPECT_EQ(o.prn, its_l1.prn);
    EXPECT_EQ(o.band, gnss_raw::kBandL5);
    EXPECT_TRUE(o.has_pr);
    EXPECT_TRUE(o.has_rate);
    EXPECT_FALSE(o.has_phase);
    EXPECT_FALSE(o.halfcyc);
    EXPECT_FALSE(o.pr_l1);
    EXPECT_EQ(o.pr_m, its_l1.pr_m);
    EXPECT_EQ(o.rate_mps, its_l1.rate_mps);
    EXPECT_EQ(o.phase_m, 0.0);
    EXPECT_FLOAT_EQ(o.cn0_dbhz, cn0);
    EXPECT_EQ(o.lock_ms, rtcm3::lockTimeMs(lock_ind));
}

TEST(SdrRawEpoch, WithTheSwitchASettledL5CellBringsItsDopplerAndPseudorange)
{
    // framesWithL5's five: lock-time indicators 300, 200, 400, 100 and 64
    ASSERT_GE(rtcm3::lockTimeMs(300), 5000u);
    ASSERT_LT(rtcm3::lockTimeMs(200), 5000u);
    ASSERT_GE(rtcm3::lockTimeMs(200), 1000u);
    ASSERT_GE(rtcm3::lockTimeMs(400), 5000u);
    ASSERT_LT(rtcm3::lockTimeMs(100), 1000u);
    const Assembled plain = feed(frames(), SdrEpochAssembler::Config());
    SdrEpochAssembler::Config c;
    EXPECT_FALSE(c.l5_rates);               // off unless asked
    EXPECT_EQ(c.l5_min_lock_ms, 5000u);
    c.l5_rates = true;
    const Assembled r = feed(framesWithL5(), c);
    ASSERT_EQ(r.epochs.size(), kSdrStreamEpochs);
    EXPECT_EQ(r.counts.cells, plain.counts.cells);
    EXPECT_EQ(r.counts.l5_cells, 5 * kSdrStreamEpochs);
    EXPECT_EQ(r.counts.l5_rates, 2 * kSdrStreamEpochs);   // the two whose own lock time is 5 s or more
    EXPECT_EQ(r.counts.l5_new, 3 * kSdrStreamEpochs);
    EXPECT_EQ(r.counts.marked_pr, plain.counts.marked_pr);
    EXPECT_EQ(r.counts.marked_rate, plain.counts.marked_rate);
    for (size_t k = 0; k < r.epochs.size(); k++)
    {
        SCOPED_TRACE(k);
        const gnss_raw::RawEpoch& a = plain.epochs[k].epoch;
        const gnss_raw::RawEpoch& b = r.epochs[k].epoch;
        ASSERT_EQ(b.n, 18 + 5);
        EXPECT_EQ(b.tow_s, a.tow_s);
        // the L1 band's rows, each where it was and as it was
        for (int i = 0; i < 18; i++) expectSame(a.obs[i], b.obs[i]);
        ASSERT_TRUE(a.obs[0].has_pr && a.obs[0].has_rate);
        ASSERT_TRUE(a.obs[5 + 2].has_pr && a.obs[5 + 2].has_rate);
        expectL5Rate(b.obs[18], a.obs[0], 41.5f, 300);
        expectL5(b.obs[19], a.obs[3], 38.0f, 200);        // 1.28 s of lock: nothing measured yet
        expectL5Rate(b.obs[20], a.obs[5 + 2], 44.25f, 400);
        expectL5(b.obs[21], a.obs[11 + 1], 36.0f, 100);
        expectL5(b.obs[22], a.obs[11 + 6], 33.5f, 64);
    }
    // the lock time it takes is the config's: at 1 s the second GPS cell comes too, at 0 every one
    c.l5_min_lock_ms = 1000;
    const Assembled r1 = feed(framesWithL5(), c);
    EXPECT_EQ(r1.counts.l5_rates, 3 * kSdrStreamEpochs);
    expectL5Rate(r1.epochs[0].epoch.obs[19], plain.epochs[0].epoch.obs[3], 38.0f, 200);
    expectL5(r1.epochs[0].epoch.obs[21], plain.epochs[0].epoch.obs[11 + 1], 36.0f, 100);
    c.l5_min_lock_ms = 0;
    const Assembled r0 = feed(framesWithL5(), c);
    EXPECT_EQ(r0.counts.l5_rates, 5 * kSdrStreamEpochs);
    EXPECT_EQ(r0.counts.l5_new, 0u);
}

TEST(SdrRawEpoch, WithTheSwitchAMarkTakesFromAnL5CellWhatItTakesFromItsL1Cell)
{
    // The fourth epoch marks the first GPS satellite new and the third
    // Galileo satellite out of the fix: a mark names a satellite and no band
    auto plain_fs = frames();
    auto l5_fs = framesWithL5();
    TrEpoch rec;
    ASSERT_TRUE(decodeTrEpoch(plain_fs[20].data(), plain_fs[20].size(), rec));
    const Assembled unmarked = feed(plain_fs, SdrEpochAssembler::Config());
    const gnss_raw::RawEpoch& u = unmarked.epochs[3].epoch;
    rec.nmark = 2;
    rec.mark[0] = TrMark{GNSS_SYS_GPS, u.obs[0].prn, kMarkNew};
    rec.mark[1] = TrMark{GNSS_SYS_GAL, u.obs[5 + 2].prn, kMarkFix};
    plain_fs[20] = l5_fs[20] = record(rec, true);
    SdrEpochAssembler::Config c;
    c.l5_rates = true;
    const Assembled plain = feed(plain_fs, SdrEpochAssembler::Config());
    const Assembled r = feed(l5_fs, c);
    ASSERT_EQ(r.epochs.size(), kSdrStreamEpochs);
    EXPECT_EQ(plain.counts.marked_pr, 2u);
    EXPECT_EQ(plain.counts.marked_rate, 1u);
    EXPECT_EQ(r.counts.marked_pr, 4u);      // and the same of each one's L5-band row
    EXPECT_EQ(r.counts.marked_rate, 2u);
    const gnss_raw::RawEpoch& b = r.epochs[3].epoch;
    for (int i = 0; i < 18; i++) expectSame(plain.epochs[3].epoch.obs[i], b.obs[i]);
    // new: the pseudorange and the Doppler gone from both bands' rows
    EXPECT_FALSE(b.obs[0].has_pr);
    EXPECT_FALSE(b.obs[0].has_rate);
    EXPECT_EQ(b.obs[18].band, gnss_raw::kBandL5);
    EXPECT_EQ(b.obs[18].prn, u.obs[0].prn);
    EXPECT_FALSE(b.obs[18].has_pr);
    EXPECT_FALSE(b.obs[18].has_rate);
    EXPECT_FLOAT_EQ(b.obs[18].cn0_dbhz, 41.5f);   // its signal still shows
    // out of the fix: the pseudorange gone from both, the Dopplers kept (the
    // builder then passes over both rows: neither has a transmit time)
    EXPECT_FALSE(b.obs[5 + 2].has_pr);
    EXPECT_TRUE(b.obs[5 + 2].has_rate);
    EXPECT_FALSE(b.obs[20].has_pr);
    EXPECT_TRUE(b.obs[20].has_rate);
    // the epochs either side are whole on both bands
    expectL5Rate(r.epochs[2].epoch.obs[18], unmarked.epochs[2].epoch.obs[0], 41.5f, 300);
    expectL5Rate(r.epochs[4].epoch.obs[20], unmarked.epochs[4].epoch.obs[5 + 2], 44.25f, 400);
}

TEST(SdrRawEpoch, WithTheSwitchAnL5DopplersMeanIsItsOwnAndTheL1BandsAreAsTheyWere)
{
    // The stream of AMarkAndTheDopplerMeansTakeNothingFromAnL5Cell: the
    // fourth epoch marks the first GPS satellite new; on the fused grid the
    // second grid epoch closes a window of seven epochs, that one among them
    auto plain_fs = frames();
    auto l5_fs = framesWithL5();
    TrEpoch rec;
    ASSERT_TRUE(decodeTrEpoch(plain_fs[20].data(), plain_fs[20].size(), rec));
    const Assembled unmarked = feed(plain_fs, SdrEpochAssembler::Config());
    rec.nmark = 1;
    rec.mark[0] = TrMark{GNSS_SYS_GPS, unmarked.epochs[3].epoch.obs[0].prn, kMarkNew};
    plain_fs[20] = l5_fs[20] = record(rec, true);
    SdrEpochAssembler::Config c;
    c.fuse_period_ms = 100;
    c.mean.n = 7;
    c.mean.period_ms = 10;
    const Assembled gp = feed(plain_fs, c);
    c.l5_rates = true;
    const Assembled gr = feed(l5_fs, c);
    ASSERT_EQ(gp.epochs.size(), 2u);
    ASSERT_EQ(gr.epochs.size(), 2u);
    // the L1 band: every row and every count as without the L5 band's Dopplers
    for (size_t k = 0; k < 2; k++)
    {
        EXPECT_EQ(gr.epochs[k].rr_mean, gp.epochs[k].rr_mean);
        ASSERT_EQ(gr.epochs[k].epoch.n, 18 + 5);
        for (int i = 0; i < 18; i++) expectSame(gp.epochs[k].epoch.obs[i], gr.epochs[k].epoch.obs[i]);
    }
    EXPECT_EQ(gr.mean.epochs, gp.mean.epochs);
    EXPECT_EQ(gr.mean.dopplers, gp.mean.dopplers);
    EXPECT_EQ(gr.mean.means, gp.mean.means);
    EXPECT_EQ(gr.mean.epochs_short, gp.mean.epochs_short);
    EXPECT_EQ(gr.mean.epochs_few, gp.mean.epochs_few);
    EXPECT_EQ(gr.mean.alone_epoch, gp.mean.alone_epoch);
    EXPECT_EQ(gr.mean.alone_missing, gp.mean.alone_missing);
    EXPECT_EQ(gr.mean.alone_lock, gp.mean.alone_lock);
    EXPECT_EQ(gr.mean.alone_step, gp.mean.alone_step);
    EXPECT_EQ(gr.mean.step_max_mps, gp.mean.step_max_mps);
    EXPECT_EQ(gr.mean.spread_max_mps, gp.mean.spread_max_mps);
    // the first grid epoch has no window behind it: it goes as it came, its
    // two settled L5-band Dopplers with it
    EXPECT_EQ(gr.epochs[0].rr_mean, 0);
    expectL5Rate(gr.epochs[0].epoch.obs[18], gp.epochs[0].epoch.obs[0], 41.5f, 300);
    expectL5Rate(gr.epochs[0].epoch.obs[20], gp.epochs[0].epoch.obs[5 + 2], 44.25f, 400);
    // the second goes with means. The Galileo satellite's L5-band Doppler is
    // its own window's mean -- the fixture's L5-band cells carry their
    // satellite's L1-band Doppler, so the same mean as its L1 row's; the
    // marked GPS satellite's is missing from one epoch of its window and is
    // dropped, as its L1 row's is
    ASSERT_EQ(gr.epochs[1].rr_mean, 1);
    const gnss_raw::RawEpoch& m = gr.epochs[1].epoch;
    const gnss_raw::RawEpoch* own = nullptr;   // that grid epoch as it came
    for (const SdrEpoch& e : unmarked.epochs)
        if (e.epoch.tow_s == m.tow_s) own = &e.epoch;
    ASSERT_NE(own, nullptr);
    ASSERT_TRUE(m.obs[5 + 2].has_rate);
    EXPECT_TRUE(m.obs[20].has_rate);
    EXPECT_DOUBLE_EQ(m.obs[20].rate_mps, m.obs[5 + 2].rate_mps);
    EXPECT_NE(m.obs[20].rate_mps, own->obs[5 + 2].rate_mps);   // not the epoch's own
    EXPECT_FALSE(m.obs[0].has_rate);
    EXPECT_FALSE(m.obs[18].has_rate);
    EXPECT_TRUE(m.obs[18].has_pr);          // only the Doppler goes
    EXPECT_EQ(gr.mean.l5_dopplers, 4u);     // two a grid epoch
    EXPECT_EQ(gr.mean.l5_alone, 2u);
    EXPECT_EQ(gr.mean.l5_means, 1u);
    EXPECT_EQ(gr.mean.l5_dropped, 1u);
    EXPECT_EQ(gp.mean.l5_dopplers, 0u);

    // under the L5 band's own floor a Doppler is not one the builder would
    // use: it has no window and is left as it came
    c.mean.cn0_min_l5[GNSS_SYS_GAL] = 45.0f;   // the Galileo cell's 44.25 dB-Hz
    const Assembled gf = feed(l5_fs, c);
    ASSERT_EQ(gf.epochs.size(), 2u);
    for (int i = 0; i < 18; i++) expectSame(gp.epochs[1].epoch.obs[i], gf.epochs[1].epoch.obs[i]);
    EXPECT_TRUE(gf.epochs[1].epoch.obs[20].has_rate);
    EXPECT_EQ(gf.epochs[1].epoch.obs[20].rate_mps, own->obs[5 + 2].rate_mps);
    EXPECT_EQ(gf.mean.l5_dopplers, 2u);     // the GPS one alone, a grid epoch
    EXPECT_EQ(gf.mean.l5_means, 0u);
}
