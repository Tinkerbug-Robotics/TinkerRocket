// Host tests for the raw-GNSS shadow filter (#1600 phase 4): the cross-core
// handoffs (ShadowLink.h) and RawGnssShadow, the part of the flight
// computer's core-0 task that is not FreeRTOS -- when it starts and stops,
// when a raw epoch is applied and how late, the pad resync, its 10 Hz log
// record -- and, end to end, two real MSM7 epochs the Beetle's LC86G sent
// (fixtures/raw_meas_golden.h) through the flight parser into a running
// shadow filter.
#include <gtest/gtest.h>

#include <cstdlib>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstring>
#include <functional>
#include <memory>
#include <random>
#include <thread>
#include <string>
#include <vector>

#include "Lc86Parser.h"
#include "Lc86RawEpoch.h"
#include "RawGnssShadow.h"
#include "ReceiverProfileApply.h"
#include "Rtcm3Msm.h"
#include "RtcmEphemeris.h"
#include "ShadowLink.h"
#include "fixtures/raw_meas_golden.h"
#include "gnss/atmo.h"
#include "../tinkerrocket-idf/projects/flight_computer/main/restore_control_policy.h"   // #1769

using gnss_raw::RawGnssShadow;
using gnss_raw::ShadowImu;
using gnss_raw::ShadowSeed;
using gnss_raw::TimedRawEpoch;

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr int64_t kT0 = 5000000000LL;      // 5000 s of MCU time: past a 32-bit wrap
constexpr double kG = 9.807;

ShadowSeed padSeed(int64_t t_us, double lat = 32.99 * kPi / 180.0, double lon = -106.97 * kPi / 180.0,
                   double h = 1400.0)
{
    ShadowSeed s{};
    s.time_us = static_cast<uint32_t>(t_us);
    s.lla[0] = lat;
    s.lla[1] = lon;
    s.lla[2] = h;
    s.quat[0] = 1.0f;          // body = NED: level
    s.on_pad = 1;
    return s;
}

ShadowImu still(int64_t t_us, uint8_t flags = gnss_raw::kShadowLevel)
{
    ShadowImu s{};
    s.time_us = static_cast<uint32_t>(t_us);
    s.acc[2] = static_cast<float>(-kG);
    s.flags = flags;
    return s;
}

// The golden epochs are the LC86G's on the rig in a coasting flight (all
// their Dopplers agree on a climb of 29-39 m/s), fed here to a filter held
// still: the vertical check would drop them, rightly. The tests that take them
// for their pseudoranges and plumbing run without it.
RawGnssShadow::Config goldenStill()
{
    RawGnssShadow::Config c;
    c.vert_check_mps = 0.0;
    return c;
}

// A filter that steps on every tick, for the tests that time things to one.
RawGnssShadow::Config everyTick()
{
    RawGnssShadow::Config c = goldenStill();
    c.min_step_s = 0.0;
    return c;
}

// IMU ticks at 200 Hz from t0 (inclusive) to t1 (exclusive), us.
void feedStill(RawGnssShadow& sh, int64_t t0, int64_t t1, uint8_t flags = gnss_raw::kShadowLevel)
{
    for (int64_t t = t0; t < t1; t += 5000)
        sh.onImu(still(t, flags), t);
}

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

}  // namespace

// ---------------------------------------------------------------- ShadowLink

TEST(ShadowLink, RingKeepsOrderAndCountsWhatItDrops)
{
    gnss_raw::SpscRing<int, 4> r;
    int v = 0;
    EXPECT_FALSE(r.pop(v));
    for (int i = 0; i < 4; ++i)
        EXPECT_TRUE(r.push(i));
    EXPECT_FALSE(r.push(99));                 // full: dropped, counted
    EXPECT_EQ(r.dropped(), 1u);
    for (int i = 0; i < 4; ++i)
    {
        ASSERT_TRUE(r.pop(v));
        EXPECT_EQ(v, i);
    }
    EXPECT_FALSE(r.pop(v));
    for (int i = 0; i < 10; ++i)              // around the end of the buffer
    {
        EXPECT_TRUE(r.push(100 + i));
        ASSERT_TRUE(r.pop(v));
        EXPECT_EQ(v, 100 + i);
    }
}

TEST(ShadowLink, RingCarriesEveryTickBetweenTwoThreads)
{
    gnss_raw::SpscRing<ShadowImu, 64> r;
    constexpr uint32_t kN = 200000;
    std::thread producer([&] {
        for (uint32_t i = 0; i < kN; ++i)
        {
            ShadowImu s{};
            s.time_us = i;
            s.acc[0] = static_cast<float>(i);
            while (!r.push(s))
                std::this_thread::yield();
        }
    });
    uint32_t next = 0;
    bool in_order = true;
    while (next < kN)
    {
        ShadowImu s;
        if (!r.pop(s))
        {
            std::this_thread::yield();
            continue;
        }
        in_order = in_order && s.time_us == next && s.acc[0] == static_cast<float>(next);
        next++;
    }
    producer.join();
    EXPECT_TRUE(in_order);
}

TEST(ShadowLink, SeqLockReadsWholeWritesOnly)
{
    gnss_raw::SeqLock<ShadowSeed> lock;
    ShadowSeed s{};
    uint32_t seq = 0;
    EXPECT_FALSE(lock.read(s, seq));          // nothing written yet
    std::atomic<bool> done{false};
    std::thread writer([&] {
        for (uint32_t i = 1; i <= 50000; ++i)
        {
            ShadowSeed w{};
            w.time_us = i;
            for (int k = 0; k < 3; ++k)
                w.lla[k] = i;                 // a torn read would mix two writes
            lock.write(w);
        }
        done = true;
    });
    bool whole = true;
    uint32_t reads = 0, last_seq = 0;
    while (!done)
    {
        ShadowSeed r;
        if (lock.read(r, seq))
        {
            reads++;
            whole = whole && r.lla[0] == r.time_us && r.lla[1] == r.time_us && r.lla[2] == r.time_us;
            whole = whole && seq >= last_seq;
            last_seq = seq;
        }
    }
    writer.join();
    EXPECT_TRUE(whole);
    EXPECT_GT(reads, 0u);
    ShadowSeed r;
    ASSERT_TRUE(lock.read(r, seq));
    EXPECT_EQ(r.time_us, 50000u);
}

TEST(ShadowLink, SlotsAreFilledAndReadInPlaceInOrder)
{
    // The GNSS task's built epochs (~6 kB) are not copied through the ring:
    // the task fills a slot where it lies (PSRAM on the flight computer), the
    // filter's task reads it there; two wait at most.
    gnss_raw::SpscSlots<int, 2> slots;
    EXPECT_EQ(slots.claim(), nullptr);        // nothing attached
    int items[2] = {};
    slots.attach(items);
    EXPECT_EQ(slots.peek(), nullptr);
    for (int v = 1; v <= 2; ++v)
    {
        int* s = slots.claim();
        ASSERT_NE(s, nullptr);
        *s = v;
        EXPECT_EQ(slots.peek() == nullptr, v == 1);   // not the consumer's until published
        slots.publish();
    }
    EXPECT_EQ(slots.claim(), nullptr);        // both waiting: full
    ASSERT_NE(slots.peek(), nullptr);
    EXPECT_EQ(*slots.peek(), 1);
    slots.release();
    int* s = slots.claim();                   // the freed one, filled again
    ASSERT_NE(s, nullptr);
    *s = 3;
    slots.publish();
    for (int want : {2, 3})
    {
        ASSERT_NE(slots.peek(), nullptr);
        EXPECT_EQ(*slots.peek(), want);
        slots.release();
    }
    EXPECT_EQ(slots.peek(), nullptr);
}

TEST(ShadowLink, UnwrapsThe32BitClock)
{
    const int64_t ref = (1LL << 32) + 1000;   // just past a wrap
    EXPECT_EQ(RawGnssShadow::unwrap32(500, ref), (1LL << 32) + 500);
    EXPECT_EQ(RawGnssShadow::unwrap32(0xFFFFFF00u, ref), (1LL << 32) - 256);   // from before it
    EXPECT_EQ(RawGnssShadow::unwrap32(2000, ref), (1LL << 32) + 2000);         // a little ahead
}

// ------------------------------------------------------------- RawGnssShadow

TEST(RawGnssShadow, StartsOnlyFromAFreshPadSeed)
{
    RawGnssShadow sh(everyTick());
    feedStill(sh, kT0, kT0 + 100000);
    EXPECT_FALSE(sh.running());               // no seed

    ShadowSeed off_pad = padSeed(kT0 + 100000);
    off_pad.on_pad = 0;
    sh.onSeed(off_pad);
    feedStill(sh, kT0 + 100000, kT0 + 200000);
    EXPECT_FALSE(sh.running());               // not from a rocket that left the pad

    sh.onSeed(padSeed(kT0 - 3000000));        // 3 s old
    feedStill(sh, kT0 + 200000, kT0 + 300000);
    EXPECT_FALSE(sh.running());

    const ShadowSeed seed = padSeed(kT0 + 300000);
    sh.onSeed(seed);
    feedStill(sh, kT0 + 300000, kT0 + 1300000);
    ASSERT_TRUE(sh.running());
    EXPECT_EQ(sh.stats().starts, 1u);
    EXPECT_NEAR(sh.filter().lla()[0], seed.lla[0], 1e-9);
    EXPECT_NEAR(sh.filter().lla()[2], seed.lla[2], 1e-3);
    // the filter adds up its float steps: within a microsecond of the IMU's clock
    EXPECT_NEAR(sh.filter().time(), (kT0 + 1295000) * 1e-6, 1e-6);
}

TEST(RawGnssShadow, AStepNotTakenStopsIt)
{
    RawGnssShadow sh;
    sh.onSeed(padSeed(kT0));
    feedStill(sh, kT0, kT0 + 500000);
    ASSERT_TRUE(sh.running());
    sh.onImu(still(kT0 + 495000), kT0 + 495000);   // a repeated stamp: skipped
    EXPECT_TRUE(sh.running());
    EXPECT_EQ(sh.stats().imu_repeats, 1u);
    feedStill(sh, kT0 + 1200000, kT0 + 1210000);    // a 0.7 s hole
    EXPECT_EQ(sh.stats().last_stop, RawGnssShadow::kStopGap);
    feedStill(sh, kT0 + 1210000, kT0 + 1300000);    // and the next fresh pad seed? none: still old
    sh.onSeed(padSeed(kT0 + 1300000));
    feedStill(sh, kT0 + 1300000, kT0 + 1400000);
    EXPECT_TRUE(sh.running());
    sh.onImu(still(kT0 + 1400000, gnss_raw::kShadowSim), kT0 + 1400000);   // a sensor sim
    EXPECT_FALSE(sh.running());
    EXPECT_EQ(sh.stats().last_stop, RawGnssShadow::kStopSim);
}

TEST(RawGnssShadow, LogsTenRecordsASecondWhileRunning)
{
    RawGnssShadow sh;
    RawGnssEkfData rec;
    sh.onSeed(padSeed(kT0));
    int n = 0;
    for (int64_t t = kT0; t < kT0 + 2000000; t += 5000)
    {
        sh.onImu(still(t), t);
        while (sh.takeLog(rec))
        {
            n++;
            EXPECT_EQ(rec.time_us, static_cast<uint32_t>(t));
        }
    }
    EXPECT_NEAR(n, 20, 1);
    EXPECT_EQ(rec.lat_e7, static_cast<int32_t>(std::lround(32.99e7)));
    EXPECT_EQ(rec.lon_e7, static_cast<int32_t>(std::lround(-106.97e7)));
    EXPECT_NEAR(rec.alt_mm, 1400000, 2);
    EXPECT_TRUE(rec.flags & RGE_RUNNING);
    EXPECT_TRUE(rec.flags & RGE_LEVEL);
    EXPECT_FALSE(rec.flags & RGE_CLOCK);      // no raw epoch yet
    EXPECT_FALSE(rec.flags & RGE_IN_FLIGHT);
    EXPECT_FLOAT_EQ(rec.quat[0], 1.0f);
}

TEST(RawGnssShadow, HoldsAnEpochUntilTheImuPassesItThenAppliesItWithItsAge)
{
    RawGnssShadow sh(everyTick());
    sh.onSeed(padSeed(kT0));
    feedStill(sh, kT0, kT0 + 1000000);
    TimedRawEpoch e;
    e.epoch.tow_s = 100.0;
    e.epoch.n = 0;                            // nothing to build: only its timing is tested here
    e.mcu_us = kT0 + 1200000;                 // ahead of the IMU
    sh.onEpoch(e);
    feedStill(sh, kT0 + 1000000, kT0 + 1200000);
    EXPECT_EQ(sh.stats().epochs_applied, 0u);   // the IMU is just short of it
    feedStill(sh, kT0 + 1200000, kT0 + 1260000);
    EXPECT_EQ(sh.stats().epochs_applied, 1u);
    EXPECT_NEAR(sh.stats().last_age_s, 0.0, 1e-6);   // the first tick at it

    e.mcu_us = kT0 + 1100000;                 // 0.16 s behind the IMU when it arrives
    e.epoch.tow_s = 101.0;
    sh.onEpoch(e);
    feedStill(sh, kT0 + 1260000, kT0 + 1265000);
    EXPECT_EQ(sh.stats().epochs_applied, 2u);
    EXPECT_NEAR(sh.stats().last_age_s, 0.16, 1e-6);
    EXPECT_EQ(sh.stats().last_tow_ms, 101000u);

    e.mcu_us = kT0 + 500000;                  // 0.77 s behind: past the history
    sh.onEpoch(e);
    feedStill(sh, kT0 + 1265000, kT0 + 1270000);
    EXPECT_EQ(sh.stats().epochs_applied, 2u);
    EXPECT_EQ(sh.stats().epochs_stale, 1u);

    e.mcu_us = 0;                             // no MCU time yet
    sh.onEpoch(e);
    EXPECT_EQ(sh.stats().epochs_untimed, 1u);
}

TEST(RawGnssShadow, TakesTheWholeStateFromThePadUntilItHasAFixOfItsOwn)
{
    RawGnssShadow sh;
    ShadowSeed seed = padSeed(kT0);
    sh.onSeed(seed);
    feedStill(sh, kT0, kT0 + 500000);
    // the flight filter moves its pad position (its own GNSS settling)
    seed.lla[2] = 1410.0;
    seed.time_us = static_cast<uint32_t>(kT0 + 500000);
    seed.quat[0] = 0.0f;                       // and its attitude: nose up
    seed.quat[0] = 0.70710678f;
    seed.quat[2] = 0.70710678f;
    sh.onSeed(seed);
    feedStill(sh, kT0 + 500000, kT0 + 1100000);
    EXPECT_GE(sh.stats().resyncs, 1u);
    // taken whole (no fix of its own yet): 1,410 m, not the 1,400 it started at
    // (the level IMU this test feeds disagrees with the nose-up attitude
    // taken with it, so the height wanders a few cm after the resync, and
    // the levelling turns the attitude toward it: 0.2 deg in the 0.6 s (this
    // component by 1.5e-3), where to 2026-12-14 it booked the difference
    // to the accelerometer's bias and turned it 0.03 (1.8e-4))
    EXPECT_NEAR(sh.filter().lla()[2], 1410.0, 0.5);
    EXPECT_NEAR(sh.filter().quat()[2], 0.70710678f, 2e-3f);
    // in flight nothing is taken
    seed.lla[2] = 1500.0;
    seed.time_us = static_cast<uint32_t>(kT0 + 1100000);
    sh.onSeed(seed);
    feedStill(sh, kT0 + 1100000, kT0 + 2300000, gnss_raw::kShadowInFlight);
    EXPECT_LT(sh.filter().lla()[2], 1420.0);
}

TEST(RawGnssShadow, StepsAtTwentyFiveHertzOnTheMeanOfTheTicks)
{
    // 200 Hz ticks of 1 m/s^2 north, alternately 0.5 and 1.5 so only their
    // mean is the truth: one step in eight, on that mean
    RawGnssShadow sh;                         // min_step_s 0.04
    RawGnssShadow every(everyTick());
    sh.onSeed(padSeed(kT0));
    every.onSeed(padSeed(kT0));
    for (int64_t t = kT0; t < kT0 + 1000000; t += 5000)
    {
        ShadowImu s = still(t, 0);
        s.acc[0] = ((t - kT0) / 5000) % 2 ? 1.5f : 0.5f;
        sh.onImu(s, t);
        every.onImu(s, t);
    }
    EXPECT_NEAR(static_cast<double>(sh.stats().step_n), 25.0, 1.0);
    EXPECT_NEAR(static_cast<double>(every.stats().step_n), 199.0, 1.0);
    // each has the velocity of the time it has integrated, at 1 m/s^2
    const double t0 = static_cast<double>(kT0) * 1e-6;
    EXPECT_NEAR(sh.filter().velNed()[0], sh.filter().time() - t0, 0.01);
    EXPECT_NEAR(every.filter().velNed()[0], every.filter().time() - t0, 0.01);
}

TEST(RawGnssShadow, FlightFromTheBeetlesOwnRtcm)
{
    // Every ephemeris and two MSM7 epochs the LC86G sent on the rig, through
    // the flight parser, into a shadow filter seeded at the prototype's fix.
    lc86::Lc86Parser parser;
    std::vector<TimedRawEpoch> epochs;
    for (int i = 0; i < kGoldenRmMsmN; ++i)
        for (uint8_t b : frame(kGoldenRmMsm[i]))
            if (parser.feed(b) == lc86::Event::MSM_EPOCH)
            {
                TimedRawEpoch e;
                ASSERT_TRUE(lc86::rawEpochFromMsm(parser.msmEpoch(), e.epoch));
                epochs.push_back(e);
            }
    ASSERT_EQ(epochs.size(), 2u);
    double lat, lon, h;
    ecef_to_geo(kGoldenRmRx, &lat, &lon, &h);

    RawGnssShadow sh(everyTick());
    for (int i = 0; i < kGoldenRmEphN; ++i)
        sh.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
    EXPECT_EQ(sh.stats().eph_added, static_cast<uint32_t>(kGoldenRmEphN));
    EXPECT_EQ(sh.ephemerisSatellites(), kGoldenRmEphN);

    sh.onSeed(padSeed(kT0, lat, lon, h));
    feedStill(sh, kT0, kT0 + 1000000);
    ASSERT_TRUE(sh.running());
    // the epochs on the MCU clock: a second apart, each arriving 0.2 s late
    for (size_t k = 0; k < epochs.size(); ++k)
    {
        const int64_t te = kT0 + 1000000 + static_cast<int64_t>(k) * 1000000;
        feedStill(sh, kT0 + 1000000 + static_cast<int64_t>(k) * 1000000, te + 200000);
        epochs[k].mcu_us = te;
        sh.onEpoch(epochs[k]);
        feedStill(sh, te + 200000, te + 205000);
        EXPECT_EQ(sh.stats().epochs_applied, k + 1);
        EXPECT_NEAR(sh.stats().last_age_s, 0.2, 1e-6);
        // the first epoch has 8 satellites, the second 4 more (the fixture's 12)
        EXPECT_GE(sh.stats().last.used_pr, k == 0 ? 7 : kGoldenRmMeasN - 1);
        EXPECT_EQ(sh.stats().last.rejected_pr, 0);
    }
    EXPECT_TRUE(sh.filter().clockReady());
    // it stays at the fix the same pseudoranges gave the prototype (the
    // flight computer has no ionosphere yet: the night-time model only)
    double r[3], v[3];
    sh.filter().receiverEcef(r, v);
    const double d = std::sqrt((r[0] - kGoldenRmRx[0]) * (r[0] - kGoldenRmRx[0])
                             + (r[1] - kGoldenRmRx[1]) * (r[1] - kGoldenRmRx[1])
                             + (r[2] - kGoldenRmRx[2]) * (r[2] - kGoldenRmRx[2]));
    EXPECT_LT(d, 10.0);
}

// ------------------------------------------------- the ionosphere (phase 5)

namespace
{

// The fixture's Klobuchar (BRDC_2026241, kGoldenRmIon) in the bytes GPS
// broadcasts, dated by GPS day (2026-08-29 is 17037: week 2433, Saturday).
constexpr uint16_t kGoldenDay = 17037;
constexpr uint16_t kGoldenWeek = 2433;

gnss_raw::ShadowIono goldenIono(uint16_t day)
{
    gnss_raw::ShadowIono io{};
    const int8_t b[8] = {14, 3, -1, -2, 51, 6, -2, -5};
    for (int k = 0; k < 8; ++k)
        io.raw[k] = b[k];
    io.gps_day = day;
    return io;
}

// The fixture's two MSM7 epochs through the flight parser, on the MCU clock
// a second apart from kT0 + 1 s.
std::vector<TimedRawEpoch> goldenEpochs()
{
    lc86::Lc86Parser parser;
    std::vector<TimedRawEpoch> epochs;
    for (int i = 0; i < kGoldenRmMsmN; ++i)
        for (uint8_t b : frame(kGoldenRmMsm[i]))
            if (parser.feed(b) == lc86::Event::MSM_EPOCH)
            {
                TimedRawEpoch e;
                EXPECT_TRUE(lc86::rawEpochFromMsm(parser.msmEpoch(), e.epoch));
                e.mcu_us = kT0 + 1000000 + static_cast<int64_t>(epochs.size()) * 1000000;
                e.gps_week = kGoldenWeek;
                epochs.push_back(e);
            }
    return epochs;
}

ShadowSeed goldenSeed(int64_t t_us, bool pad_valid)
{
    double lat, lon, h;
    ecef_to_geo(kGoldenRmRx, &lat, &lon, &h);
    ShadowSeed s = padSeed(t_us, lat, lon, h);
    s.pad_valid = pad_valid ? 1 : 0;
    s.pad_sigma_m = 2.5f;
    for (int a = 0; a < 3; ++a)
        s.pad_lla[a] = s.lla[a];
    return s;
}

// Each golden epoch handed over 0.2 s late, and the IMU carried past it.
void runGolden(RawGnssShadow& sh, std::vector<TimedRawEpoch>& epochs, size_t k, uint8_t flags = gnss_raw::kShadowLevel)
{
    const int64_t te = epochs[k].mcu_us;
    feedStill(sh, te - 1000000 + 5000, te + 200000, flags);
    sh.onEpoch(epochs[k]);
    feedStill(sh, te + 200000, te + 205000, flags);
}

// Each look at the clock a millisecond on: every unit of an epoch's work
// costs 1 ms, so the slicing does not hang on the host's speed.
int64_t g_fake_us = 0;
int64_t fakeClock() { return g_fake_us += 1000; }

}  // namespace

TEST(RawGnssShadow, TheNavigationFilterFusesAnEpochInSlicesAndKeepsStepping)
{
    // As the navigation filter it works an epoch a slice a step
    // (epoch_slice_us), so the state it publishes keeps up with the IMU while
    // it builds and fuses a sky: on the rig (r7-r9) one pass over 14
    // satellites held it 40 ms. The golden epochs, each handed over 20 ms
    // late, at once and in 2.5 ms slices: the sliced run steps through its
    // epochs, fuses every one, and ends where the other does.
    std::vector<TimedRawEpoch> epochs = goldenEpochs();
    ASSERT_EQ(epochs.size(), 2u);
    double r_end[2][3];
    uint32_t slices[2] = {};
    uint32_t steps_during[2] = {};
    for (int sliced = 0; sliced < 2; ++sliced)
    {
        RawGnssShadow::Config cfg = goldenStill();   // the navigation filter's (primaryCfg, below)
        cfg.primary = true;
        cfg.min_step_s = 0.01;
        if (sliced)
            cfg.epoch_slice_us = 2500.0;
        RawGnssShadow sh(cfg);
        g_fake_us = 0;
        sh.setClock(fakeClock);               // both runs on it: only the slicing differs
        for (int i = 0; i < kGoldenRmEphN; ++i)
            sh.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
        sh.onSeed(goldenSeed(kT0, false));
        int64_t t = kT0;
        feedStill(sh, t, kT0 + 1000000);
        t = kT0 + 1000000;
        ASSERT_TRUE(sh.running());
        for (size_t k = 0; k < epochs.size(); ++k)
        {
            const int64_t te = epochs[k].mcu_us;
            feedStill(sh, t, te + 20000);
            t = te + 20000;
            sh.onEpoch(epochs[k]);
            const uint32_t applied = sh.stats().epochs_applied;
            const uint32_t steps0 = sh.stats().step_n;
            while (sh.stats().epochs_applied == applied && t < te + 400000)
            {
                feedStill(sh, t, t + 5000);
                t += 5000;
            }
            ASSERT_EQ(sh.stats().epochs_applied, applied + 1) << "epoch " << k;
            steps_during[sliced] = std::max(steps_during[sliced], sh.stats().step_n - steps0);
            EXPECT_GE(sh.stats().last.used_pr, k == 0 ? 7 : kGoldenRmMeasN - 1);
            EXPECT_LT(sh.stats().last_age_s, 0.3);
            slices[sliced] = std::max(slices[sliced], sh.stats().epoch_slices);
        }
        double v[3];
        sh.filter().receiverEcef(r_end[sliced], v);
    }
    EXPECT_EQ(slices[0], 1u);
    EXPECT_GE(slices[1], 5u);
    EXPECT_LE(steps_during[0], 1u);
    EXPECT_GE(steps_during[1], 5u);           // it stepped while it fused
    const double d = std::sqrt((r_end[0][0] - r_end[1][0]) * (r_end[0][0] - r_end[1][0])
                             + (r_end[0][1] - r_end[1][1]) * (r_end[0][1] - r_end[1][1])
                             + (r_end[0][2] - r_end[1][2]) * (r_end[0][2] - r_end[1][2]));
    EXPECT_LT(d, 1.0);
}

// #1626 K3: the checks on the built sky a satellite a unit, as the build and
// the update are -- on the RF rig a whole sky's in one unit held the state up
// to 11.4 ms at once. The golden epochs on the pad with a launch site (the
// pad survey on) and the lines of sight shared (share_los, as every flight
// profile has them), worked at once and with every unit its own slice: sliced,
// the lines of sight, each satellite's check, each piece of the survey and
// each correction take a unit of their own -- the epoch in more slices than
// four times its satellites, with the Doppler change check's rows a
// satellite a unit too -- and the survey ends exactly where it does worked at
// once (it reads no state the steps between move).
TEST(RawGnssShadow, TheChecksTakeASatelliteAUnit)
{
    std::vector<TimedRawEpoch> epochs = goldenEpochs();
    ASSERT_EQ(epochs.size(), 2u);
    uint32_t slices[2] = {};
    gnss_raw::PadSurvey::Summary sum[2];
    double corr[2][2] = {};
    for (int sliced = 0; sliced < 2; ++sliced)
    {
        RawGnssShadow::Config cfg = goldenStill();
        cfg.primary = true;
        cfg.min_step_s = 0.01;
        cfg.epoch_job_max_s = 1.5;            // every unit a step: never worked at once
        cfg.ekf.share_los = true;
        cfg.dv_check = RawGnssShadow::kDvAct; // the Doppler change check's units too
        if (sliced)
            cfg.epoch_slice_us = 500.0;       // a unit (1 ms on the fake clock) a slice
        RawGnssShadow sh(cfg);
        g_fake_us = 0;
        sh.setClock(fakeClock);
        for (int i = 0; i < kGoldenRmEphN; ++i)
            sh.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
        sh.onSeed(goldenSeed(kT0, true));
        int64_t t = kT0;
        feedStill(sh, t, kT0 + 1000000);
        t = kT0 + 1000000;
        ASSERT_TRUE(sh.running());
        for (size_t k = 0; k < epochs.size(); ++k)
        {
            const int64_t te = epochs[k].mcu_us;
            feedStill(sh, t, te + 20000);
            t = te + 20000;
            sh.onSeed(goldenSeed(t, true));   // the launch site fresh (seed_max_age_s)
            sh.onEpoch(epochs[k]);
            const uint32_t applied = sh.stats().epochs_applied;
            while (sh.stats().epochs_applied == applied && t < te + 2000000)
            {
                feedStill(sh, t, t + 5000);
                t += 5000;
            }
            ASSERT_EQ(sh.stats().epochs_applied, applied + 1) << "epoch " << k;
            slices[sliced] = std::max(slices[sliced], sh.stats().epoch_slices);
        }
        EXPECT_EQ(sh.stats().survey_epochs, 2u) << sliced;
        sum[sliced] = sh.survey().summary();
        corr[sliced][0] = sh.stats().last_pad_corrected;
        corr[sliced][1] = sh.stats().last_sats_jumped;
        // every kind of the checks timed, a unit each (1 ms on the fake clock)
        for (const char* kind :
             {"los", "dv check", "dv sat", "dv fit", "checks", "sat check", "sat verdict", "survey", "correct"})
        {
            int i = 0;
            while (RawGnssShadow::jobUnitName(i) != nullptr && std::string(RawGnssShadow::jobUnitName(i)) != kind)
                ++i;
            ASSERT_NE(RawGnssShadow::jobUnitName(i), nullptr) << kind;
            EXPECT_EQ(sh.stats().unit_us_max[i], 1000u) << kind;
        }
    }
    EXPECT_EQ(slices[0], 1u);
    EXPECT_GT(slices[1], 4u * static_cast<uint32_t>(kGoldenRmMeasN));
    EXPECT_EQ(sum[1].tracked, sum[0].tracked);
    EXPECT_EQ(sum[1].settling, sum[0].settling);
    EXPECT_EQ(sum[1].corrected, sum[0].corrected);
    EXPECT_EQ(sum[1].pad_ok, sum[0].pad_ok);
    EXPECT_EQ(sum[1].last_tow_s, sum[0].last_tow_s);
    EXPECT_GT(sum[1].tracked, 0);
    EXPECT_EQ(corr[1][0], corr[0][0]);
    EXPECT_EQ(corr[1][1], corr[0][1]);
    // the kinds by name, in the job's order
    EXPECT_STREQ(RawGnssShadow::jobUnitName(0), "build");
    EXPECT_STREQ(RawGnssShadow::jobUnitName(3), "dv sat");
    EXPECT_STREQ(RawGnssShadow::jobUnitName(18), "close");
    EXPECT_EQ(RawGnssShadow::jobUnitName(19), nullptr);
    EXPECT_EQ(RawGnssShadow::jobUnitName(-1), nullptr);
}

TEST(RawGnssShadow, TheBroadcastBytesAreTheDaysKlobuchar)
{
    const gps_iono_t io = gnss_raw::RawMeasBuilder::ionoFromBroadcast(goldenIono(kGoldenDay).raw);
    EXPECT_TRUE(io.valid);
    for (int k = 0; k < 4; ++k)
    {
        // the RINEX header prints five digits
        EXPECT_NEAR(io.alpha[k], kGoldenRmIon[k], 1e-4 * std::fabs(kGoldenRmIon[k])) << k;
        EXPECT_NEAR(io.beta[k], kGoldenRmIon[4 + k], 1e-4 * std::fabs(kGoldenRmIon[4 + k])) << k;
    }
}

TEST(RawGnssShadow, AnIonosphereDatedAfterTheReceiversDateGivesWay)
{
    // #1626 T5: on the rig the NVS set was from a pad calibration 45 days
    // after the scenario's sky, and its age (-45 days) passed `age <= 30`.
    std::vector<TimedRawEpoch> epochs = goldenEpochs();
    ASSERT_EQ(epochs.size(), 2u);
    RawGnssShadow sh(everyTick());
    for (int i = 0; i < kGoldenRmEphN; ++i)
        sh.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
    sh.onSeed(goldenSeed(kT0, false));
    feedStill(sh, kT0, kT0 + 5000);
    ASSERT_TRUE(sh.running());
    sh.setIono(goldenIono(kGoldenDay + 45));
    runGolden(sh, epochs, 0);
    int age = 0;
    ASSERT_TRUE(sh.ionoAgeDays(age));
    EXPECT_EQ(age, -45);
    EXPECT_EQ(sh.ionoSource(), RawGnssShadow::kIonoNone);
    EXPECT_FALSE(sh.builder().iono().valid);
    // today's set is taken
    sh.setIono(goldenIono(kGoldenDay));
    runGolden(sh, epochs, 1);
    ASSERT_TRUE(sh.ionoAgeDays(age));
    EXPECT_EQ(age, 0);
    EXPECT_EQ(sh.ionoSource(), RawGnssShadow::kIonoBroadcast);
}

TEST(RawGnssShadow, UsesTheBroadcastIonosphereWhileItIsCurrent)
{
    std::vector<TimedRawEpoch> epochs = goldenEpochs();
    ASSERT_EQ(epochs.size(), 2u);
    RawGnssShadow sh(everyTick());
    for (int i = 0; i < kGoldenRmEphN; ++i)
        sh.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
    sh.onSeed(goldenSeed(kT0, false));
    feedStill(sh, kT0, kT0 + 5000);
    ASSERT_TRUE(sh.running());
    int age = 0;
    EXPECT_FALSE(sh.haveIono());
    EXPECT_FALSE(sh.ionoAgeDays(age));
    EXPECT_EQ(sh.ionoSource(), RawGnssShadow::kIonoNone);

    sh.setIono(goldenIono(kGoldenDay - 3));
    EXPECT_FALSE(sh.ionoAgeDays(age));        // the receiver's date is not known yet
    runGolden(sh, epochs, 0);
    ASSERT_TRUE(sh.ionoAgeDays(age));
    EXPECT_EQ(age, 3);
    EXPECT_EQ(sh.ionoSource(), RawGnssShadow::kIonoBroadcast);
    EXPECT_DOUBLE_EQ(sh.builder().iono().alpha[0], 14 * 9.313225746154785e-10);
    EXPECT_EQ(sh.stats().last_pad_corrected, 0);
    EXPECT_EQ(sh.stats().iono_changes, 1u) << "the first epoch's choice";

    // a set 31 days old gives way: no pad corrections yet, so nothing
    sh.setIono(goldenIono(kGoldenDay - 31));
    runGolden(sh, epochs, 1);
    ASSERT_TRUE(sh.ionoAgeDays(age));
    EXPECT_EQ(age, 31);
    EXPECT_EQ(sh.ionoSource(), RawGnssShadow::kIonoNone);
    EXPECT_FALSE(sh.builder().iono().valid);
    EXPECT_EQ(sh.builder().iono().alpha[0], 0.0);
    EXPECT_EQ(sh.stats().iono_sets, 2u);
    // each choice counted, for the FC's pad datum, and in the pad status
    EXPECT_EQ(sh.stats().iono_changes, 2u);
    gnss_raw::ShadowPadStatus ps;
    sh.padStatus(ps);
    EXPECT_EQ(ps.iono_changes, 2u);
    EXPECT_EQ(ps.iono_source, RawGnssShadow::kIonoNone);
}

TEST(RawGnssShadow, KeepsItsIonosphereThroughTheFlight)
{
    std::vector<TimedRawEpoch> epochs = goldenEpochs();
    RawGnssShadow sh(everyTick());
    for (int i = 0; i < kGoldenRmEphN; ++i)
        sh.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
    sh.setIono(goldenIono(kGoldenDay));
    sh.onSeed(goldenSeed(kT0, false));
    feedStill(sh, kT0, kT0 + 5000);
    runGolden(sh, epochs, 0);
    ASSERT_EQ(sh.ionoSource(), RawGnssShadow::kIonoBroadcast);
    // in flight, parameters that would not be used on the pad change nothing
    const uint32_t changes = sh.stats().iono_changes;
    sh.setIono(goldenIono(kGoldenDay - 90));
    runGolden(sh, epochs, 1, gnss_raw::kShadowInFlight);
    EXPECT_EQ(sh.ionoSource(), RawGnssShadow::kIonoBroadcast);
    EXPECT_TRUE(sh.builder().iono().valid);
    EXPECT_EQ(sh.stats().iono_changes, changes) << "no model chosen in flight";
}

TEST(RawGnssShadow, SurveysThePadOnlyOnThePadWithALaunchSite)
{
    std::vector<TimedRawEpoch> epochs = goldenEpochs();
    {
        RawGnssShadow sh(everyTick());
        for (int i = 0; i < kGoldenRmEphN; ++i)
            sh.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
        sh.onSeed(goldenSeed(kT0, false));    // no launch site yet
        feedStill(sh, kT0, kT0 + 5000);
        runGolden(sh, epochs, 0);
        EXPECT_EQ(sh.stats().survey_epochs, 0u);
        sh.onSeed(goldenSeed(kT0 + 1300000, true));
        runGolden(sh, epochs, 1);
        EXPECT_EQ(sh.stats().survey_epochs, 1u);
        // each satellite's lock is the shadow's own: two epochs is still settling
        EXPECT_EQ(sh.survey().summary().tracked, sh.stats().last_meas);
        EXPECT_EQ(sh.survey().summary().settling, sh.stats().last_meas);
        EXPECT_EQ(sh.survey().summary().corrected, 0);
    }
    {
        RawGnssShadow sh(everyTick());
        for (int i = 0; i < kGoldenRmEphN; ++i)
            sh.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
        sh.onSeed(goldenSeed(kT0, true));
        feedStill(sh, kT0, kT0 + 5000);
        runGolden(sh, epochs, 0, gnss_raw::kShadowInFlight);
        EXPECT_EQ(sh.stats().survey_epochs, 0u);   // not in flight
    }
}

TEST(RawGnssShadow, CountsTheTrackedSatellitesWithNoEphemeris)
{
    std::vector<TimedRawEpoch> epochs = goldenEpochs();
    RawGnssShadow sh(everyTick());
    sh.onEpoch(epochs[1]);                    // not running: still counted
    const int tracked = sh.stats().tracked;
    EXPECT_GE(tracked, kGoldenRmMeasN);
    EXPECT_EQ(sh.stats().tracked_no_eph, tracked);
    for (int i = 0; i < kGoldenRmEphN; ++i)
        sh.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
    sh.onEpoch(epochs[1]);
    EXPECT_EQ(sh.stats().tracked, tracked);
    // the capture carried an ephemeris for every satellite the epoch has but
    // the ones the builder leaves for want of one
    EXPECT_EQ(sh.stats().tracked_no_eph, tracked - kGoldenRmUnmaskedN);
}

// ------------------------------------------------ the physics checks (#1508)

namespace
{

// A receiver fix at the golden pad, offset north by n_m, its GPS instant at t_us.
gnss_raw::TimedFix goldenFix(int64_t t_us, double n_m = 0.0, uint8_t fix_mode = 3)
{
    double lat, lon, h;
    ecef_to_geo(kGoldenRmRx, &lat, &lon, &h);
    gnss_raw::TimedFix f;
    f.lat_rad = lat + n_m / 6.37e6;
    f.lon_rad = lon;
    f.alt_m = h;
    f.fix_mode = fix_mode;
    f.num_sats = 12;
    f.mcu_us = t_us;
    f.arrival_us = t_us + 120000;
    return f;
}

}  // namespace

TEST(RawGnssShadow, JudgesEachReceiverFixOnceTheImuHasPassedIt)
{
    RawGnssShadow sh;                         // 25 Hz steps: the flight computer's history
    sh.onSeed(goldenSeed(kT0, false));
    feedStill(sh, kT0, kT0 + 5000);
    ASSERT_TRUE(sh.running());
    GnssCheckData rec;
    int pass = 0, flagged = 0, unjudged = 0;
    for (int k = 0; k < 20; ++k)
    {
        const int64_t tf = kT0 + 100000 + k * 100000;
        // the fix arrives before the IMU reaches its instant: held
        sh.onFix(goldenFix(tf, k == 12 ? 300.0 : 0.0));
        feedStill(sh, tf - 95000, tf - 5000);
        EXPECT_FALSE(sh.takeCheckLog(rec));
        feedStill(sh, tf - 5000, tf + 45000);  // a 25 Hz step past it
        ASSERT_TRUE(sh.takeCheckLog(rec)) << k;
        EXPECT_EQ(rec.time_us, static_cast<uint32_t>(tf));
        if (rec.verdict == GCK_PASS) pass++;
        if (rec.verdict == GCK_FLAGGED) flagged++;
        if (rec.verdict == GCK_UNJUDGED) unjudged++;
        if (k == 12)
        {
            EXPECT_EQ(rec.verdict, GCK_FLAGGED);
            EXPECT_NEAR(rec.pos_err_m, 300.0, 3.0);
        }
    }
    // Unjudged: the first, and the one or two after each pad resync. With no
    // raw epoch of its own yet the shadow retakes its whole state from the
    // flight filter once a second, which starts the IMU history over.
    EXPECT_GE(unjudged, 1);
    EXPECT_LE(unjudged, 5);
    EXPECT_EQ(flagged, 1);                    // the jump, and the track passes again after it
    EXPECT_EQ(pass + flagged + unjudged, 20);
    EXPECT_EQ(sh.fixCheck().stats().flagged, 1u);
    // a fix with no MCU time, or no 3-D fix, is not judged
    sh.onFix(goldenFix(0));
    sh.onFix(goldenFix(kT0 + 2200000, 0.0, 2));
    feedStill(sh, kT0 + 2100000, kT0 + 2400000);
    EXPECT_FALSE(sh.takeCheckLog(rec));
    EXPECT_EQ(sh.stats().fixes_untimed, 1u);
    gnss_raw::ShadowPadStatus ps;
    sh.padStatus(ps);
    EXPECT_EQ(ps.fix_suspect, 0);
}

TEST(RawGnssShadow, TakesASatelliteWhoseCodeJumpedAsRelocked)
{
    // The rig's two epochs were taken under way (the builder's g_peak is 2 g)
    // and this IMU stands still, so the check already sees a satellite or two
    // move as the receiver did; a 40 m jump put on one it did not flag is
    // flagged as well, and taken as relocked.
    auto run = [](int jump_index, RawGnssShadow& sh) {
        std::vector<TimedRawEpoch> epochs = goldenEpochs();
        for (int i = 0; i < kGoldenRmEphN; ++i)
            sh.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
        sh.onSeed(goldenSeed(kT0, false));
        feedStill(sh, kT0, kT0 + 5000);
        runGolden(sh, epochs, 0);
        EXPECT_EQ(sh.satCheck().summary().judged, 0);
        if (jump_index >= 0)
            epochs[1].epoch.obs[jump_index].pr_m += 40.0;
        runGolden(sh, epochs, 1);
        return epochs;
    };
    RawGnssShadow ref(everyTick());
    const std::vector<TimedRawEpoch> epochs = run(-1, ref);
    const int base = ref.stats().last_sats_jumped;
    EXPECT_GE(ref.satCheck().summary().judged, 5);
    // a satellite of both epochs the check left alone
    int target = -1;
    for (int i = 0; i < epochs[1].epoch.n && target < 0; ++i)
    {
        const gnss_raw::RawObs& o = epochs[1].epoch.obs[i];
        if (!o.has_pr || o.sys > GNSS_SYS_BDS)
            continue;
        bool in_first = false;
        for (int j = 0; j < epochs[0].epoch.n; ++j)
            in_first |= epochs[0].epoch.obs[j].sys == o.sys && epochs[0].epoch.obs[j].prn == o.prn;
        if (in_first && ref.builder().relockAge(o.sys, o.prn, kGoldenRmTowB) > 0.5)
            target = i;
    }
    ASSERT_GE(target, 0);
    RawGnssShadow sh(everyTick());
    run(target, sh);
    const gnss_raw::RawObs& o = epochs[1].epoch.obs[target];
    EXPECT_EQ(sh.stats().last_sats_jumped, base + 1);
    EXPECT_EQ(sh.builder().relockAge(o.sys, o.prn, kGoldenRmTowB), 0.0);
    EXPECT_EQ(sh.stats().sats_jumped, static_cast<uint32_t>(base + 1));
}

TEST(RawGnssShadow, LevelsOnTheGroundButInFlightOnlyOnceSteady)
{
    // The flight filter levels after apogee, and as a drogue opens that is
    // wrong (LevelGate.h, the rig replay of 2026-10-13). With no raw epochs
    // there is nothing to call the descent steady from: in flight the shadow
    // holds off, and its records say it did not level.
    RawGnssShadow sh;
    RawGnssEkfData rec;
    sh.onSeed(padSeed(kT0));
    feedStill(sh, kT0, kT0 + 1000000);           // the pad
    ASSERT_TRUE(sh.running());
    const uint32_t pad_levels = sh.stats().levels;
    EXPECT_GT(pad_levels, 20u);                  // 25 steps a second
    EXPECT_EQ(sh.stats().levels_held, 0u);
    while (sh.takeLog(rec)) {}
    EXPECT_TRUE(rec.flags & RGE_LEVEL);

    const uint8_t descent = gnss_raw::kShadowLevel | gnss_raw::kShadowInFlight;   // after apogee
    feedStill(sh, kT0 + 1000000, kT0 + 2000000, descent);
    ASSERT_TRUE(sh.running());
    EXPECT_EQ(sh.stats().levels, pad_levels);
    EXPECT_GT(sh.stats().levels_held, 20u);
    while (sh.takeLog(rec)) {}
    EXPECT_FALSE(rec.flags & RGE_LEVEL);
    EXPECT_TRUE(rec.flags & RGE_IN_FLIGHT);

    feedStill(sh, kT0 + 2000000, kT0 + 2500000);   // landed: the ground again
    EXPECT_GT(sh.stats().levels, pad_levels);
}

// ------------------------------------------- the barometer and the landing

namespace
{

// A shadow with a fix of its own: the golden ephemerides and two MSM7 epochs
// (FlightFromTheBeetlesOwnRtcm), on the pad at the prototype's fix. Returns
// the MCU time it has reached.
int64_t ownFixShadow(RawGnssShadow& sh, double& h0)
{
    lc86::Lc86Parser parser;
    std::vector<TimedRawEpoch> epochs;
    for (int i = 0; i < kGoldenRmMsmN; ++i)
        for (uint8_t b : frame(kGoldenRmMsm[i]))
            if (parser.feed(b) == lc86::Event::MSM_EPOCH)
            {
                TimedRawEpoch e;
                lc86::rawEpochFromMsm(parser.msmEpoch(), e.epoch);
                epochs.push_back(e);
            }
    double lat, lon;
    ecef_to_geo(kGoldenRmRx, &lat, &lon, &h0);
    for (int i = 0; i < kGoldenRmEphN; ++i)
        sh.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
    sh.onSeed(padSeed(kT0, lat, lon, h0));
    feedStill(sh, kT0, kT0 + 1000000);
    for (size_t k = 0; k < epochs.size(); ++k)
    {
        const int64_t te = kT0 + 1000000 + static_cast<int64_t>(k) * 1000000;
        feedStill(sh, te, te + 200000);
        epochs[k].mcu_us = te;
        sh.onEpoch(epochs[k]);
        feedStill(sh, te + 200000, te + 1000000);
    }
    return kT0 + 1000000 + static_cast<int64_t>(epochs.size()) * 1000000;
}

// Ticks at 200 Hz with the vertical specific force a_up too strong (m/s^2),
// and a barometer sample every 0.1 s at height_m if baro.
int64_t feedFlight(RawGnssShadow& sh, int64_t t0, double secs, float a_up, uint8_t flags, bool baro,
                   float height_m = 0.0f)
{
    const int64_t t1 = t0 + static_cast<int64_t>(secs * 1e6);
    for (int64_t t = t0; t < t1; t += 5000)
    {
        ShadowImu s = still(t, flags);
        s.acc[2] -= a_up;
        if (baro && (t - t0) % 100000 == 0)
            sh.onBaro(gnss_raw::ShadowBaro{static_cast<uint32_t>(t), height_m});
        sh.onImu(s, t);
    }
    return t1;
}

}  // namespace

TEST(RawGnssShadow, TheBarometerHoldsTheHeightWithNoSatellites)
{
    // On the rig the receiver lost the sky under the main and the shadow,
    // with nothing else, drifted 70 m in 20 s. With the barometer's offset
    // learned on the pad and frozen at launch, 15 s of an IMU 0.3 m/s^2
    // strong in the vertical and no satellites stay at the barometer's height.
    double drift[2] = {};
    for (int with_baro = 0; with_baro < 2; ++with_baro)
    {
        RawGnssShadow sh(goldenStill());
        double h0 = 0.0;
        int64_t t = ownFixShadow(sh, h0);
        ASSERT_TRUE(sh.running());
        // 12 s on the pad with the barometer at the pad (0 m)
        t = feedFlight(sh, t, 12.0, 0.0f, gnss_raw::kShadowLevel, with_baro != 0);
        const double h_pad = sh.filter().lla()[2];
        if (with_baro)
        {
            EXPECT_GE(sh.stats().baro_fused, 10u);
            EXPECT_NEAR(sh.stats().baro_offset_m, h_pad, 1.0);   // the filter's height less 0
            EXPECT_EQ(sh.stats().baro_offset_frozen, 0);
        }
        t = feedFlight(sh, t, 15.0, 0.3f, gnss_raw::kShadowInFlight, with_baro != 0);
        ASSERT_TRUE(sh.running());
        drift[with_baro] = sh.filter().lla()[2] - h_pad;
        if (with_baro)
            EXPECT_EQ(sh.stats().baro_offset_frozen, 1);
    }
    EXPECT_GT(drift[0], 25.0);                   // 0.3 m/s^2 for 15 s: 34 m
    EXPECT_LT(std::fabs(drift[1]), 3.0);
}

TEST(RawGnssShadow, NoOffsetNoBarometer)
{
    // without a fix of its own on the pad there is nothing to refer the
    // barometer to: it is counted, not fused
    RawGnssShadow sh;
    sh.onSeed(padSeed(kT0));
    int64_t t = feedFlight(sh, kT0, 12.0, 0.0f, gnss_raw::kShadowLevel, true);
    EXPECT_GE(sh.stats().baro, 100u);
    EXPECT_EQ(sh.stats().baro_fused, 0u);
    (void)t;
}

TEST(RawGnssShadow, LandedIsZeroVelocityTenTimesASecond)
{
    RawGnssShadow sh;
    sh.onSeed(padSeed(kT0));
    feedStill(sh, kT0, kT0 + 1000000);
    // 3 s in flight with the IMU 0.5 m/s^2 strong: about 1.5 m/s up
    int64_t t = feedFlight(sh, kT0 + 1000000, 3.0, 0.5f, gnss_raw::kShadowInFlight, false);
    EXPECT_LT(sh.filter().velNed()[2], -1.0f);
    // landed: 2 s still
    t = feedFlight(sh, t, 2.0, 0.0f, gnss_raw::kShadowLanded | gnss_raw::kShadowLevel, false);
    EXPECT_NEAR(sh.stats().zupts, 20u, 1u);
    for (int i = 0; i < 3; ++i)
        EXPECT_NEAR(sh.filter().velNed()[i], 0.0f, 0.15f);
}

// ------------------------------------- the navigation filter (Config::primary)

namespace
{

RawGnssShadow::Config primaryCfg()
{
    RawGnssShadow::Config c;
    c.primary = true;
    c.min_step_s = 0.01;
    return c;
}

// body FRD -> NED, yaw then pitch, scalar first (Quat2DCM of it is NED -> body)
void quatYawPitch(double yaw, double pitch, float q[4])
{
    const double cy = std::cos(yaw / 2), sy = std::sin(yaw / 2), cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
    q[0] = float(cy * cp);
    q[1] = float(-sy * sp);
    q[2] = float(cy * sp);
    q[3] = float(sy * cp);
}

void nedToBody(const float q[4], const double v[3], float out[3])
{
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    const double M[3][3] = {{1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)},
                            {2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)},
                            {2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)}};
    for (int i = 0; i < 3; ++i)
        out[i] = float(M[i][0] * v[0] + M[i][1] * v[1] + M[i][2] * v[2]);
}

// The angle between two attitudes: the rotation of the one relative to the
// other, each normalized in double first. A float quaternion's norm is 1 only
// to ~1e-7, and 2 acos of their dot product near 1 read that as 0.02-0.05 deg
// between two attitudes the same bit for bit (0.0168 deg on gcc's rounding of
// the boost screen's flights, under its 0.01 deg bounds); the relative
// rotation's own axis part is exactly 0 for them.
double attErrDeg(const float a[4], const float b[4])
{
    double p[4], q[4], np = 0.0, nq = 0.0;
    for (int i = 0; i < 4; ++i)
    {
        np += double(a[i]) * a[i];
        nq += double(b[i]) * b[i];
    }
    np = std::sqrt(np);
    nq = std::sqrt(nq);
    for (int i = 0; i < 4; ++i)
    {
        p[i] = a[i] / np;
        q[i] = b[i] / nq;
    }
    // conj(p) (x) q
    const double w = p[0] * q[0] + p[1] * q[1] + p[2] * q[2] + p[3] * q[3];
    const double x = p[0] * q[1] - q[0] * p[1] - (p[2] * q[3] - p[3] * q[2]);
    const double y = p[0] * q[2] - q[0] * p[2] - (p[3] * q[1] - p[1] * q[3]);
    const double z = p[0] * q[3] - q[0] * p[3] - (p[1] * q[2] - p[2] * q[1]);
    return 2.0 * std::atan2(std::sqrt(x * x + y * y + z * z), std::fabs(w)) * 180.0 / kPi;
}

}  // namespace

TEST(RawGnssShadow, TheNavigationFilterSetsItsOwnAttitudeOnThePad)
{
    // rp5_0829 on its rail: 83.6 deg up, heading 44.7 deg; the seed only knows
    // the tilt (the flight computer's guess at the heading: north). Levelling
    // and the magnetometer, never a resync, bring it to the truth.
    float q_true[4], q_seed[4];
    quatYawPitch(44.7 * kPi / 180.0, 83.6 * kPi / 180.0, q_true);
    quatYawPitch(0.0, 83.6 * kPi / 180.0, q_seed);
    const double b_ned[3] = {21.0, -4.3, 45.5};
    const double up[3] = {0.0, 0.0, -kG};
    float acc[3], mag[3];
    nedToBody(q_true, up, acc);
    nedToBody(q_true, b_ned, mag);

    RawGnssShadow sh(primaryCfg());
    ShadowSeed seed = padSeed(kT0);
    for (int i = 0; i < 4; ++i)
        seed.quat[i] = q_seed[i];
    seed.declination_rad = float(std::atan2(b_ned[1], b_ned[0]));
    seed.field_ut = 50.3f;
    seed.have_declination = 1;
    sh.onSeed(seed);
    for (int64_t t = kT0; t < kT0 + 5000000; t += 5000)
    {
        ShadowImu s{};
        s.time_us = static_cast<uint32_t>(t);
        for (int i = 0; i < 3; ++i)
            s.acc[i] = acc[i];
        s.flags = gnss_raw::kShadowLevel;
        if ((t - kT0) % 20000 == 0)                // a 50 Hz magnetometer, calibrated
        {
            gnss_raw::ShadowMag m{};
            m.time_us = static_cast<uint32_t>(t);
            for (int i = 0; i < 3; ++i)
                m.mag[i] = mag[i];
            m.flags = gnss_raw::kShadowMagCalibrated;
            sh.onMag(m);
        }
        if ((t - kT0) % 1000000 == 0)              // and the seed, once a second as main.cpp sends it
        {
            seed.time_us = static_cast<uint32_t>(t);
            sh.onSeed(seed);
        }
        sh.onImu(s, t);
    }
    ASSERT_TRUE(sh.running());
    EXPECT_EQ(sh.stats().resyncs, 0u);
    EXPECT_GT(sh.stats().mag_fused, 200u);
    EXPECT_LT(attErrDeg(sh.filter().quat(), q_true), 1.0);

    gnss_raw::ShadowNav nav;
    sh.navState(nav);
    EXPECT_EQ(nav.running, 1);
    for (int i = 0; i < 4; ++i)
        EXPECT_FLOAT_EQ(nav.quat[i], sh.filter().quat()[i]);
    EXPECT_NEAR(nav.lla[2], 1400.0, 1.0);
    EXPECT_EQ(nav.gnss_aided, 0);                 // no raw measurements in this test
    EXPECT_GT(nav.var[8], 0.0f);
}

TEST(RawGnssShadow, EachRecordCarriesTheAttitudeSigmaAndTheBiasesBesideIt)
{
    // RAW_GNSS_ATT_MSG, beside every RAW_GNSS_EKF_MSG record at the same tick.
    // The navigation filter up rp5_0829's rail: levelling learns the tilt, so
    // north and east are known long before down -- the heading -- is; the
    // magnetometer, from 3 s, brings the heading in, and the records show when.
    float q[4];
    quatYawPitch(44.7 * kPi / 180.0, 83.6 * kPi / 180.0, q);
    const double b_ned[3] = {21.0, -4.3, 45.5};
    const double up[3] = {0.0, 0.0, -kG};
    float acc[3], mag[3];
    nedToBody(q, up, acc);
    nedToBody(q, b_ned, mag);

    RawGnssShadow sh(primaryCfg());
    ShadowSeed seed = padSeed(kT0);
    for (int i = 0; i < 4; ++i)
        seed.quat[i] = q[i];
    seed.declination_rad = float(std::atan2(b_ned[1], b_ned[0]));
    seed.field_ut = 50.3f;
    seed.have_declination = 1;
    sh.onSeed(seed);
    RawGnssEkfData rec;
    RawGnssAttData att, before_mag{}, after_mag{};
    int n = 0;
    for (int64_t t = kT0; t < kT0 + 6000000; t += 5000)
    {
        ShadowImu s{};
        s.time_us = static_cast<uint32_t>(t);
        for (int i = 0; i < 3; ++i)
            s.acc[i] = acc[i];
        s.flags = gnss_raw::kShadowLevel;
        if (t >= kT0 + 3000000 && (t - kT0) % 20000 == 0)   // a 50 Hz magnetometer, from 3 s
        {
            gnss_raw::ShadowMag m{};
            m.time_us = static_cast<uint32_t>(t);
            for (int i = 0; i < 3; ++i)
                m.mag[i] = mag[i];
            m.flags = gnss_raw::kShadowMagCalibrated;
            sh.onMag(m);
        }
        if ((t - kT0) % 1000000 == 0)              // the seed, once a second as main.cpp sends it
        {
            seed.time_us = static_cast<uint32_t>(t);
            sh.onSeed(seed);
        }
        sh.onImu(s, t);
        while (sh.takeLog(rec))
        {
            ASSERT_TRUE(sh.takeAttLog(att));
            EXPECT_EQ(att.time_us, rec.time_us);
            n++;
            (t < kT0 + 3000000 ? before_mag : after_mag) = att;
        }
        EXPECT_FALSE(sh.takeAttLog(att));          // never one without its record
    }
    EXPECT_GT(n, 50);
    EXPECT_LT(before_mag.att_sigma_cdeg[0], before_mag.att_sigma_cdeg[2] / 4);
    EXPECT_LT(before_mag.att_sigma_cdeg[1], before_mag.att_sigma_cdeg[2] / 4);
    EXPECT_LT(after_mag.att_sigma_cdeg[2], before_mag.att_sigma_cdeg[2] / 4);
    for (int i = 0; i < 3; ++i)
    {
        EXPECT_TRUE(std::isfinite(after_mag.acc_bias_mps2[i]));
        EXPECT_TRUE(std::isfinite(after_mag.gyro_bias_dps[i]));
        EXPECT_GT(after_mag.acc_bias_sigma_mmps2[i], 0);
        EXPECT_GT(after_mag.gyro_bias_sigma_mdps[i], 0);
    }
}

// ------------------------------- the magnetometer's hard iron (#1590)

namespace
{

// rp5_0829 on its rail, as above: the truth's attitude and its field (WMM's at
// the pad: 50.3 uT, 64.8 deg below the horizontal, heading 44.7 deg), and the
// seed main.cpp starts from -- the accelerometer's tilt and a guess at the
// heading, north.
struct RailPad
{
    float q_true[4] = {}, acc[3] = {}, mag[3] = {};
    double b_ned[3] = {21.0, -4.3, 45.5};
    ShadowSeed seed{};

    RailPad()
    {
        float q_seed[4];
        quatYawPitch(44.7 * kPi / 180.0, 83.6 * kPi / 180.0, q_true);
        quatYawPitch(0.0, 83.6 * kPi / 180.0, q_seed);
        const double up[3] = {0.0, 0.0, -kG};
        nedToBody(q_true, up, acc);
        nedToBody(q_true, b_ned, mag);
        seed = padSeed(kT0);
        for (int i = 0; i < 4; ++i)
            seed.quat[i] = q_seed[i];
        seed.declination_rad = float(std::atan2(b_ned[1], b_ned[0]));
        seed.field_ut = 50.3f;
        seed.have_declination = 1;
        seed.dip_rad = float(dipRad());
        seed.have_dip = 1;
    }

    double dipRad() const { return std::atan2(b_ned[2], std::hypot(b_ned[0], b_ned[1])); }

    // A hard iron on the board, given in NED (on the still pad it is fixed
    // there too): the body's part of it.
    void hardIron(const double h_ned[3], float h_body[3]) const { nedToBody(q_true, h_ned, h_body); }

    // From t0 for secs, still on the rail: the IMU at 200 Hz (its specific
    // force acc_scale times gravity's, flagged imu_flags), the seed once a
    // second as main.cpp sends it, and a 50 Hz magnetometer reading the field
    // plus h_body (uT), each sample's flags flags_at(seconds since kT0).
    // Returns where it stopped.
    template <typename F>
    int64_t run(RawGnssShadow& sh, int64_t t0, double secs, const float h_body[3], F flags_at,
                uint8_t imu_flags = gnss_raw::kShadowLevel, float acc_scale = 1.0f)
    {
        int64_t t = t0;
        for (; t < t0 + static_cast<int64_t>(secs * 1e6); t += 5000)
        {
            ShadowImu s{};
            s.time_us = static_cast<uint32_t>(t);
            for (int i = 0; i < 3; ++i)
                s.acc[i] = acc[i] * acc_scale;
            s.flags = imu_flags;
            if ((t - kT0) % 20000 == 0)
            {
                gnss_raw::ShadowMag m{};
                m.time_us = static_cast<uint32_t>(t);
                for (int i = 0; i < 3; ++i)
                    m.mag[i] = mag[i] + h_body[i];
                m.flags = flags_at((t - kT0) * 1e-6);
                sh.onMag(m);
            }
            if ((t - kT0) % 1000000 == 0)
            {
                seed.time_us = static_cast<uint32_t>(t);
                sh.onSeed(seed);
            }
            sh.onImu(s, t);
        }
        return t;
    }
};

// The filter's heading less the truth's about the vertical, deg.
double headingErrDeg(const RawGnssShadow& sh, const float q_true[4])
{
    return gnss_raw::headingBetween(sh.filter().quat(), q_true) * 180.0 / kPi;
}

double headingSigmaDeg(const RawGnssShadow& sh)
{
    float s[3];
    sh.filter().attSigmaNed(s);
    return s[2] * 180.0 / kPi;
}

// 40 uT of hard iron, as an uncalibrated Beetle carries, laid where it keeps
// |B| at the model's 50.3 uT exactly: across the field's horizontal part and
// 17.6 uT up, 114 deg from B. The size test passes it, and it reads a heading
// 59 deg east of the truth (at 64.8 deg of dip it also lifts the field to
// 33.7 deg).
void sizePassingHardIron(const RailPad& pad, float h_body[3])
{
    const double bh = std::hypot(pad.b_ned[0], pad.b_ned[1]);
    const double across[2] = {-pad.b_ned[1] / bh, pad.b_ned[0] / bh};   // the horizontal, 90 deg east of B's
    const double h_d = -17.58, h_a = std::sqrt(40.0 * 40.0 - h_d * h_d);
    const double h_ned[3] = {h_a * across[0], h_a * across[1], h_d};
    pad.hardIron(h_ned, h_body);
}

}  // namespace

TEST(RawGnssShadow, AnUncalibratedMagnetometerIsNoHeading)
{
    // An uncalibrated Beetle on the rail, its 40 uT of hard iron at an
    // attitude where the field's size is the model's: refused, every sample
    // counted, though the size test alone would pass it. The heading stays
    // the start's guess and as unsure as the start left it.
    RailPad pad;
    float h[3];
    sizePassingHardIron(pad, h);
    const double mm = std::sqrt(double(pad.mag[0] + h[0]) * (pad.mag[0] + h[0]) +
                                double(pad.mag[1] + h[1]) * (pad.mag[1] + h[1]) +
                                double(pad.mag[2] + h[2]) * (pad.mag[2] + h[2]));
    ASSERT_NEAR(mm, 50.3, 0.5);                   // the size test's 15 % is no help
    RawGnssShadow sh(primaryCfg());
    pad.run(sh, kT0, 5.0, h, [](double) { return uint8_t(0); });
    ASSERT_TRUE(sh.running());
    EXPECT_EQ(sh.stats().mag_fused, 0u);
    EXPECT_GE(sh.stats().mag_uncal, 245u);        // 50 a second, from the start's first step
    EXPECT_EQ(sh.stats().mag_suspect, 0u);        // counted once, by the gate it failed first
    EXPECT_EQ(sh.stats().mag_dip, 0u);
    EXPECT_NEAR(headingErrDeg(sh, pad.q_true), -44.7, 1.0);   // north: the seed's guess
    EXPECT_GT(headingSigmaDeg(sh), 50.0);
}

TEST(RawGnssShadow, TheHeadingIsUnsetUntilAMagnetometerHeadingFusesAndAgainAfterARestart)
{
    // The heading unset (headingUnset; ShadowNav::heading's kNavHdgUnset)
    // from the start while the magnetometer is refused (uncalibrated here),
    // set by the first sample fused, unset again when the filter starts over
    // (a new start_gen on the pad) until one fuses again.
    RailPad pad;
    const float none[3] = {};
    RawGnssShadow sh(primaryCfg());
    gnss_raw::ShadowNav n;
    sh.navState(n);
    EXPECT_FALSE(sh.headingUnset());   // not running: nothing to withhold
    EXPECT_EQ(n.heading, 0);
    int64_t t = pad.run(sh, kT0, 2.0, none, [](double) { return uint8_t(0); });
    ASSERT_TRUE(sh.running());
    EXPECT_EQ(sh.stats().mag_fused, 0u);
    EXPECT_TRUE(sh.headingUnset());
    sh.navState(n);
    EXPECT_EQ(n.heading, gnss_raw::kNavHdgUnset);
    t = pad.run(sh, t, 0.1, none, [](double) { return gnss_raw::kShadowMagCalibrated; });
    ASSERT_GT(sh.stats().mag_fused, 0u);
    EXPECT_FALSE(sh.headingUnset());
    sh.navState(n);
    EXPECT_EQ(n.heading, 0);
    // the magnetometer refused again: still set (one was fused since the start)
    t = pad.run(sh, t, 1.0, none, [](double) { return uint8_t(0); });
    EXPECT_FALSE(sh.headingUnset());
    // the flight computer started over: unset from the new start
    const uint32_t starts = sh.stats().starts;
    pad.seed.start_gen++;
    t = pad.run(sh, t, 1.5, none, [](double) { return uint8_t(0); });
    ASSERT_TRUE(sh.running());
    EXPECT_EQ(sh.stats().starts, starts + 1);
    EXPECT_TRUE(sh.headingUnset());
    sh.navState(n);
    EXPECT_EQ(n.heading, gnss_raw::kNavHdgUnset);
    pad.run(sh, t, 0.1, none, [](double) { return gnss_raw::kShadowMagCalibrated; });
    EXPECT_FALSE(sh.headingUnset());
}

TEST(RawGnssShadow, ACalibratedMagnetometerIsAHeading)
{
    // The true field, its hard iron out by a stored calibration: fused, and
    // the heading turned from the guess onto the truth.
    RailPad pad;
    const float none[3] = {};
    RawGnssShadow sh(primaryCfg());
    pad.run(sh, kT0, 5.0, none, [](double) { return gnss_raw::kShadowMagCalibrated; });
    EXPECT_GE(sh.stats().mag_fused, 245u);
    EXPECT_EQ(sh.stats().mag_uncal, 0u);
    EXPECT_EQ(sh.stats().mag_suspect, 0u);
    EXPECT_EQ(sh.stats().mag_dip, 0u);
    EXPECT_NEAR(sh.stats().mag_dip_err_deg, 0.0f, 0.01f);   // the truth's dip, the model's
    EXPECT_NEAR(headingErrDeg(sh, pad.q_true), 0.0, 1.0);
    EXPECT_LT(headingSigmaDeg(sh), 5.0);
}

TEST(RawGnssShadow, WithNoModelACalibratedMagnetometerIsStillAHeading)
{
    // #1788: a start with no pad datum hands the raw filter no model (the
    // seed's field_ut 0, no dip). A calibrated magnetometer inside GpsInsEKF's
    // legacy 15-80 uT window is a heading, as with the model; before, the
    // start handed on the model at 0 N 0 E (31.8 uT, -30.2 deg of dip) and
    // every sample here failed its size (counted by the first gate it fails).
    for (bool fixed : {false, true})
    {
        RailPad pad;
        pad.seed.field_ut = fixed ? 0.0f : 31.8f;
        pad.seed.dip_rad = fixed ? 0.0f : float(-30.2 * kPi / 180.0);
        pad.seed.have_dip = fixed ? 0 : 1;
        const float none[3] = {};
        RawGnssShadow sh(primaryCfg());
        pad.run(sh, kT0, 5.0, none, [](double) { return gnss_raw::kShadowMagCalibrated; });
        if (fixed)
        {
            EXPECT_GE(sh.stats().mag_fused, 245u);
            EXPECT_EQ(sh.stats().mag_suspect, 0u);
            EXPECT_EQ(sh.stats().mag_dip, 0u);
            EXPECT_NEAR(headingErrDeg(sh, pad.q_true), 0.0, 1.0);
        }
        else
        {
            EXPECT_EQ(sh.stats().mag_fused, 0u) << "before: the model at 0 N 0 E";
            EXPECT_GE(sh.stats().mag_suspect, 245u);
        }
    }
}

TEST(RawGnssShadow, WithNoModelAFieldOutsideTheLegacyWindowIsNoHeading)
{
    // #1788: with no model, a field no Earth gives is still refused: a hard
    // iron along the field that doubles it, to 100.6 uT, past the window's 80,
    // or leaves a fifth of it, 10.1 uT, short of its 15
    for (double scale : {2.0, 0.2})
    {
        RailPad pad;
        pad.seed.field_ut = 0.0f;
        pad.seed.dip_rad = 0.0f;
        pad.seed.have_dip = 0;
        const double h_ned[3] = {(scale - 1.0) * pad.b_ned[0], (scale - 1.0) * pad.b_ned[1],
                                 (scale - 1.0) * pad.b_ned[2]};
        float h[3];
        pad.hardIron(h_ned, h);
        RawGnssShadow sh(primaryCfg());
        pad.run(sh, kT0, 5.0, h, [](double) { return gnss_raw::kShadowMagCalibrated; });
        EXPECT_EQ(sh.stats().mag_fused, 0u) << scale;
        EXPECT_GE(sh.stats().mag_suspect, 245u) << scale;   // counted as off the size
    }
}

TEST(RawGnssShadow, ACalibrationAppliedWhileItRunsCountsFromItsFirstSample)
{
    // Each sample carries whether its hard iron is out, so a calibration the
    // app pushes on the pad counts from the next sample, with no restart.
    RailPad pad;
    const float none[3] = {};
    RawGnssShadow sh(primaryCfg());
    pad.run(sh, kT0, 6.0, none,
            [](double t) { return t < 3.0 ? uint8_t(0) : gnss_raw::kShadowMagCalibrated; });
    EXPECT_EQ(sh.stats().starts, 1u);
    EXPECT_NEAR(double(sh.stats().mag_uncal), 149.0, 2.0);
    EXPECT_NEAR(double(sh.stats().mag_fused), 150.0, 2.0);
    EXPECT_NEAR(headingErrDeg(sh, pad.q_true), 0.0, 1.0);
}

TEST(RawGnssShadow, ASimsFieldNeedsNoCalibration)
{
    // A sensor sim's field, and the rig replay's, is the truth's
    // (kShadowMagSim): taken with no stored calibration.
    RailPad pad;
    const float none[3] = {};
    RawGnssShadow sh(primaryCfg());
    pad.run(sh, kT0, 5.0, none, [](double) { return gnss_raw::kShadowMagSim; });
    EXPECT_GE(sh.stats().mag_fused, 245u);
    EXPECT_EQ(sh.stats().mag_uncal, 0u);
    EXPECT_NEAR(headingErrDeg(sh, pad.q_true), 0.0, 1.0);
}

namespace
{

// The field the magnetometer reads turned off the truth's, as a hard iron
// (body, uT) that does it: tipped by d_dip_deg toward the vertical (its size
// and heading kept), and turned about the vertical by turn_deg (its size and
// dip kept).
void turnedField(const RailPad& pad, double d_dip_deg, double turn_deg, float h_body[3])
{
    const double bn = std::sqrt(pad.b_ned[0] * pad.b_ned[0] + pad.b_ned[1] * pad.b_ned[1] +
                                pad.b_ned[2] * pad.b_ned[2]);
    const double dip = pad.dipRad() + d_dip_deg * kPi / 180.0;
    const double az = std::atan2(pad.b_ned[1], pad.b_ned[0]) + turn_deg * kPi / 180.0;
    const double m_ned[3] = {bn * std::cos(dip) * std::cos(az), bn * std::cos(dip) * std::sin(az), bn * std::sin(dip)};
    const double h_ned[3] = {m_ned[0] - pad.b_ned[0], m_ned[1] - pad.b_ned[1], m_ned[2] - pad.b_ned[2]};
    pad.hardIron(h_ned, h_body);
}

}  // namespace

TEST(RawGnssShadow, AFieldOffTheModelsDipIsNoHeading)
{
    // The 40 uT the size test passes, on a magnetometer flagged calibrated (a
    // calibration gone stale: a battery moved, a screw changed): it lifts the
    // field 31 deg toward the horizontal, and the dip test refuses every
    // sample. The heading stays the start's guess.
    RailPad pad;
    float h[3];
    sizePassingHardIron(pad, h);
    RawGnssShadow sh(primaryCfg());
    pad.run(sh, kT0, 5.0, h, [](double) { return gnss_raw::kShadowMagCalibrated; });
    EXPECT_EQ(sh.stats().mag_fused, 0u);
    EXPECT_GE(sh.stats().mag_dip, 245u);
    EXPECT_EQ(sh.stats().mag_uncal, 0u);
    EXPECT_EQ(sh.stats().mag_suspect, 0u);         // its size is the model's
    EXPECT_NEAR(sh.stats().mag_dip_err_deg, 33.7f - 64.8f, 0.2f);
    EXPECT_NEAR(headingErrDeg(sh, pad.q_true), -44.7, 1.0);

    // What it keeps out: with no dip to hold it to, the size test alone takes
    // it, and the heading goes 59 deg the wrong way of the truth.
    RailPad nodip;
    nodip.seed.have_dip = 0;
    RawGnssShadow open(primaryCfg());
    nodip.run(open, kT0, 5.0, h, [](double) { return gnss_raw::kShadowMagCalibrated; });
    EXPECT_GE(open.stats().mag_fused, 245u);
    EXPECT_EQ(open.stats().mag_dip, 0u);
    const double bh = std::hypot(pad.b_ned[0], pad.b_ned[1]);
    const double wrong_deg = std::atan2(std::sqrt(40.0 * 40.0 - 17.58 * 17.58), bh) * 180.0 / kPi;   // 59.2
    EXPECT_NEAR(headingErrDeg(open, nodip.q_true), -wrong_deg, 2.0);
}

TEST(RawGnssShadow, TheDipTestTakesWhatACalibratedMagnetometerIsOffBy)
{
    // mag_dip_tol_deg (6): a field tipped 5 deg -- a calibrated QMC5883P's
    // worst case (RawGnssShadow.h) -- is fused either way; 7 deg is refused.
    ASSERT_DOUBLE_EQ(RawGnssShadow::Config().mag_dip_tol_deg, 6.0);
    for (double d : {-5.0, 5.0, -7.0, 7.0})
    {
        RailPad pad;
        float h[3];
        turnedField(pad, d, 0.0, h);
        RawGnssShadow sh(primaryCfg());
        pad.run(sh, kT0, 2.0, h, [](double) { return gnss_raw::kShadowMagCalibrated; });
        EXPECT_NEAR(sh.stats().mag_dip_err_deg, d, 0.01) << d;
        if (std::fabs(d) < 6.0)
        {
            EXPECT_GE(sh.stats().mag_fused, 95u) << d;
            EXPECT_EQ(sh.stats().mag_dip, 0u) << d;
            EXPECT_NEAR(headingErrDeg(sh, pad.q_true), 0.0, 1.0) << d;   // tipped, not turned
        }
        else
        {
            EXPECT_EQ(sh.stats().mag_fused, 0u) << d;
            EXPECT_GE(sh.stats().mag_dip, 95u) << d;
        }
    }
}

TEST(RawGnssShadow, OnlyTheCalibrationGuardsAHardIronThatTurnsTheFieldAboutTheVertical)
{
    // 21 uT laid so the field only turns 60 deg about the vertical: its size
    // and its dip are the model's, and neither test can see it. Flagged
    // calibrated it is fused, the heading 60 deg off -- what the size and dip
    // tests cannot do; uncalibrated it is refused.
    RailPad pad;
    float h[3];
    turnedField(pad, 0.0, 60.0, h);
    RawGnssShadow stale(primaryCfg());
    pad.run(stale, kT0, 5.0, h, [](double) { return gnss_raw::kShadowMagCalibrated; });
    EXPECT_GE(stale.stats().mag_fused, 245u);
    EXPECT_EQ(stale.stats().mag_suspect + stale.stats().mag_dip, 0u);
    EXPECT_NEAR(headingErrDeg(stale, pad.q_true), -60.0, 2.0);

    RailPad pad2;
    RawGnssShadow uncal(primaryCfg());
    pad2.run(uncal, kT0, 5.0, h, [](double) { return uint8_t(0); });
    EXPECT_EQ(uncal.stats().mag_fused, 0u);
    EXPECT_GE(uncal.stats().mag_uncal, 245u);
}

TEST(RawGnssShadow, TheMagnetometerIsTakenOnlyOnTheGroundAtGsSize)
{
    // The dip test takes the specific force as down: so the magnetometer is
    // applied only on the ground, the force g's size. In flight, and on the
    // pad with a motor burning before the launch detector's verdict, every
    // sample is seen and none is applied -- fused, or refused by any gate.
    RailPad pad;
    float h[3];
    sizePassingHardIron(pad, h);                   // what the dip test would refuse
    RawGnssShadow sh(primaryCfg());
    int64_t t = pad.run(sh, kT0, 1.0, h, [](double) { return gnss_raw::kShadowMagCalibrated; });
    const RawGnssShadow::Stats before = sh.stats();
    ASSERT_GT(before.mag_dip, 40u);
    t = pad.run(sh, t, 1.0, h, [](double) { return gnss_raw::kShadowMagCalibrated; },
                gnss_raw::kShadowInFlight);         // in flight
    t = pad.run(sh, t, 1.0, h, [](double) { return gnss_raw::kShadowMagCalibrated; },
                gnss_raw::kShadowLevel, 4.0f);      // 4 g on the pad
    ASSERT_TRUE(sh.running());
    EXPECT_GE(sh.stats().mags, before.mags + 100u);
    EXPECT_EQ(sh.stats().mag_fused, before.mag_fused);
    EXPECT_EQ(sh.stats().mag_dip, before.mag_dip);
    EXPECT_EQ(sh.stats().mag_suspect, before.mag_suspect);
    EXPECT_EQ(sh.stats().mag_uncal, before.mag_uncal);
}

TEST(RawGnssShadow, HeadingFreeLevellingLeavesTheMagnetometersPadHeading)
{
    // Gravity carries no heading on the ground either (the EKF's
    // level_heading_free, on by default): with a calibrated magnetometer the
    // pad's heading and its 1-sigma are what they were with the levelling's
    // heading row left in -- the magnetometer sets them.
    double err[2], sig[2];
    for (int free = 0; free < 2; ++free)
    {
        RawGnssShadow::Config c = primaryCfg();
        c.ekf.level_heading_free = free != 0;
        RawGnssShadow sh(c);
        RailPad pad;
        const float none[3] = {};
        pad.run(sh, kT0, 10.0, none, [](double) { return gnss_raw::kShadowMagCalibrated; });
        ASSERT_TRUE(sh.running());
        EXPECT_GE(sh.stats().mag_fused, 495u);
        err[free] = headingErrDeg(sh, pad.q_true);
        sig[free] = headingSigmaDeg(sh);
    }
    EXPECT_TRUE(RawGnssShadow::Config().ekf.level_heading_free);
    EXPECT_NEAR(err[1], 0.0, 0.5);
    EXPECT_NEAR(err[1], err[0], 0.001);                        // 0.0096 deg both
    EXPECT_LT(sig[1], 1.0);
    EXPECT_NEAR(sig[1], sig[0], 0.001 * sig[0]);               // 0.283 deg both
}

TEST(RawGnssShadow, WithNoMagnetometerThePadLevellingKeepsTheHeadingUnknown)
{
    // No heading on the pad (the magnetometer uncalibrated, refused), and a
    // seed 3 deg off the rail's tilt: the levelling learns the tilt and,
    // heading-free, leaves the heading as unknown as the start said (p0_hdg's
    // 57 deg, growing). With the heading row left in, the linearization's
    // move gave the levelling part of the heading's variance (#1626 N10):
    // a 1-sigma degrees smaller that nothing measured.
    double sig[2], err[2];
    for (int free = 0; free < 2; ++free)
    {
        RawGnssShadow::Config c = primaryCfg();
        c.ekf.level_heading_free = free != 0;
        RawGnssShadow sh(c);
        RailPad pad;
        quatYawPitch(0.0, 80.6 * kPi / 180.0, pad.seed.quat);   // the tilt 3 deg off
        const float none[3] = {};
        pad.run(sh, kT0, 10.0, none, [](double) { return uint8_t(0); });
        ASSERT_TRUE(sh.running());
        EXPECT_EQ(sh.stats().mag_fused, 0u);
        sig[free] = headingSigmaDeg(sh);
        err[free] = headingErrDeg(sh, pad.q_true);
        // the tilt learned either way: from p0_att's 40 deg to what a still
        // pad can tell from an accelerometer bias of p0_abias (#1626 K1: 0.6
        // deg with its 0.1 m/s^2, 5.7 with the 0.1 g before 2026-12-14)
        float s[3];
        sh.filter().attSigmaNed(s);
        EXPECT_LT(s[0] * 180.0 / kPi, 6.0) << free;
        EXPECT_LT(s[1] * 180.0 / kPi, 6.0) << free;
    }
    EXPECT_GT(sig[1], 57.0);                                   // 57.9 deg
    EXPECT_LT(sig[0], sig[1] - 10.0);                          // 41.5 with the heading rows left in
    EXPECT_NEAR(err[1], -44.7, 1.0);                           // north, the seed's guess
}

TEST(RawGnssShadow, ALaunchWithNoMagnetometerHeadingIsCountedWithItsOwnSigma)
{
    // The no-magnetometer start: a pad that fused no heading (here its
    // magnetometer uncalibrated, so refused) launches on the start's guess,
    // 44.7 deg off on this rail, at p0_hdg's 57 deg 1-sigma and growing. Each
    // launch keeps its own 1-sigma, and one with no magnetometer heading is
    // counted. Act lets the heading go to its unset prior (180: any heading,
    // wider than the filter's own) and arms the fit's hand-off -- what the
    // flight computer says loudly; observe keeps the filter's own. A
    // calibrated pad's launch is not counted, and act loosens its sub-degree
    // heading to the magnetometer's prior (10).
    for (uint8_t mode : {uint8_t(RawGnssShadow::kHeadingObserve), uint8_t(RawGnssShadow::kHeadingAct)})
        for (bool cal : {false, true})
        {
            RawGnssShadow::Config c = primaryCfg();
            c.heading_mode = mode;
            RawGnssShadow sh(c);
            RailPad pad;
            const float none[3] = {};
            const uint8_t flags = cal ? gnss_raw::kShadowMagCalibrated : uint8_t(0);
            const int64_t t = pad.run(sh, kT0, 10.0, none, [flags](double) { return flags; });
            const double own = headingSigmaDeg(sh);
            const double err = headingErrDeg(sh, pad.q_true);
            EXPECT_EQ(sh.stats().heading_unset_launches, 0u);
            // launch: a tenth of a second at 4 g along the nose
            pad.run(sh, t, 0.1, none, [flags](double) { return flags; }, gnss_raw::kShadowInFlight, 4.0f);
            ASSERT_TRUE(sh.running());
            const char* what = cal ? "calibrated" : "no heading";
            EXPECT_EQ(sh.stats().heading_unset_launches, cal ? 0u : 1u) << int(mode) << what;
            EXPECT_NEAR(sh.stats().heading_launch_sigma_deg, own, 0.5) << int(mode) << what;
            if (cal)
            {
                EXPECT_LT(own, 1.0) << int(mode);
                EXPECT_NEAR(err, 0.0, 0.5) << int(mode);
            }
            else
            {
                EXPECT_GT(own, 55.0) << int(mode);
                EXPECT_NEAR(err, -44.7, 1.0) << int(mode);   // north, the guess
            }
            if (mode == RawGnssShadow::kHeadingAct)
                EXPECT_NEAR(headingSigmaDeg(sh), cal ? 10.0 : 180.0, 0.5) << what;   // act's prior
            else
                EXPECT_NEAR(headingSigmaDeg(sh), own, 1.0) << what;
        }
}

namespace
{

// A pad on rp5_0829's rail in act: the magnetometer read as seg_flags says
// through each segment (secs, flags, the field tipped by dip_deg toward the
// vertical), then the launch edge (a tenth of a second at 4 g along the
// nose). The heading's 1-sigma just after the edge, deg.
struct PadSeg
{
    double secs;
    uint8_t flags;
    double dip_deg;
};

double launchPrior(RawGnssShadow& sh, const std::vector<PadSeg>& segs)
{
    RailPad pad;
    int64_t t = kT0;
    for (const PadSeg& g : segs)
    {
        float h[3] = {};
        if (g.dip_deg != 0.0)
            turnedField(pad, g.dip_deg, 0.0, h);
        const uint8_t f = g.flags;
        t = pad.run(sh, t, g.secs, h, [f](double) { return f; });
    }
    const float none[3] = {};
    pad.run(sh, t, 0.1, none, [](double) { return gnss_raw::kShadowMagCalibrated; }, gnss_raw::kShadowInFlight, 4.0f);
    EXPECT_TRUE(sh.running());
    return headingSigmaDeg(sh);
}

RawGnssShadow::Config actCfg()
{
    RawGnssShadow::Config c = primaryCfg();
    c.heading_mode = RawGnssShadow::kHeadingAct;
    return c;
}

}  // namespace

TEST(RawGnssShadow, ActsLaunchPriorIsTheMagnetometersOnlyWhenItsHeadingIsRecent)
{
    // heading_pad_sigma_deg (10) where the pad's heading is the
    // magnetometer's -- a sample through the calibration, size and dip gates
    // fused within heading_mag_recent_s (5 s) of the launch edge --
    // heading_pad_sigma_unset_deg (180: any heading) where the pad fused none
    // at all (the heading is the start's guess, #1590), else
    // heading_pad_sigma_fallback_deg (30: a magnetometer heading gone stale).
    constexpr uint8_t kCal = gnss_raw::kShadowMagCalibrated;
    const RawGnssShadow::Config d;
    EXPECT_DOUBLE_EQ(d.heading_pad_sigma_deg, 10.0);
    EXPECT_DOUBLE_EQ(d.heading_pad_sigma_fallback_deg, 30.0);
    EXPECT_DOUBLE_EQ(d.heading_pad_sigma_unset_deg, 180.0);
    EXPECT_DOUBLE_EQ(d.heading_mag_recent_s, 5.0);
    {
        SCOPED_TRACE("calibrated to the launch");
        RawGnssShadow sh(actCfg());
        EXPECT_NEAR(launchPrior(sh, {{10.0, kCal, 0.0}}), 10.0, 0.5);
        EXPECT_EQ(sh.stats().heading_act_launches, 1u);
        EXPECT_EQ(sh.stats().heading_mag_launches, 1u);
        EXPECT_EQ(sh.stats().heading_launch_mag, 1);
        EXPECT_FLOAT_EQ(sh.stats().heading_launch_prior_deg, 10.0f);
        EXPECT_LT(sh.stats().heading_launch_mag_age_s, 0.1f);
        EXPECT_EQ(sh.stats().heading_unset_launches, 0u);
    }
    {
        SCOPED_TRACE("uncalibrated: none fused");
        RawGnssShadow sh(actCfg());
        EXPECT_NEAR(launchPrior(sh, {{10.0, 0, 0.0}}), 180.0, 0.5);
        EXPECT_FLOAT_EQ(sh.stats().heading_launch_prior_deg, 180.0f);
        EXPECT_EQ(sh.stats().heading_mag_launches, 0u);
        EXPECT_EQ(sh.stats().heading_launch_mag, 0);
        EXPECT_LT(sh.stats().heading_launch_mag_age_s, 0.0f);
        EXPECT_EQ(sh.stats().heading_unset_launches, 1u);
    }
    {
        SCOPED_TRACE("stale: calibrated, then refused for the last 6 s (the calibration gone)");
        RawGnssShadow sh(actCfg());
        EXPECT_NEAR(launchPrior(sh, {{10.0, kCal, 0.0}, {6.0, 0, 0.0}}), 30.0, 0.5);
        EXPECT_EQ(sh.stats().heading_launch_mag, 0);
        EXPECT_NEAR(sh.stats().heading_launch_mag_age_s, 6.0f, 0.1f);
        EXPECT_EQ(sh.stats().heading_unset_launches, 0u);   // it had one: not an unset launch
    }
    {
        SCOPED_TRACE("recent: refused for the last 4 s only");
        RawGnssShadow sh(actCfg());
        EXPECT_NEAR(launchPrior(sh, {{10.0, kCal, 0.0}, {4.0, 0, 0.0}}), 10.0, 0.5);
        EXPECT_EQ(sh.stats().heading_launch_mag, 1);
        EXPECT_NEAR(sh.stats().heading_launch_mag_age_s, 4.0f, 0.1f);
    }
    {
        SCOPED_TRACE("the dip gate refusing every sample: none fused");
        RawGnssShadow sh(actCfg());
        EXPECT_NEAR(launchPrior(sh, {{10.0, kCal, 10.0}}), 180.0, 0.5);
        EXPECT_EQ(sh.stats().heading_unset_launches, 1u);
        EXPECT_EQ(sh.stats().mag_fused, 0u);
        EXPECT_GE(sh.stats().mag_dip, 495u);
        EXPECT_EQ(sh.stats().heading_launch_mag, 0);
    }
    {
        SCOPED_TRACE("the dip gate refusing for the last 6 s: stale");
        RawGnssShadow sh(actCfg());
        EXPECT_NEAR(launchPrior(sh, {{10.0, kCal, 0.0}, {6.0, kCal, 10.0}}), 30.0, 0.5);
        EXPECT_GE(sh.stats().mag_dip, 295u);
        EXPECT_EQ(sh.stats().heading_launch_mag, 0);
    }
    {
        SCOPED_TRACE("observe: no prior set");
        RawGnssShadow::Config c = primaryCfg();
        c.heading_mode = RawGnssShadow::kHeadingObserve;
        RawGnssShadow sh(c);
        EXPECT_LT(launchPrior(sh, {{10.0, kCal, 0.0}}), 1.0);
        EXPECT_EQ(sh.stats().heading_act_launches, 0u);
    }
    {
        SCOPED_TRACE("the priors as configured");
        RawGnssShadow::Config c = actCfg();
        c.heading_pad_sigma_deg = 7.0;
        c.heading_pad_sigma_fallback_deg = 45.0;
        c.heading_pad_sigma_unset_deg = 90.0;
        RawGnssShadow a(c), b(c), e(c);
        EXPECT_NEAR(launchPrior(a, {{10.0, kCal, 0.0}}), 7.0, 0.5);
        EXPECT_NEAR(launchPrior(b, {{10.0, kCal, 0.0}, {6.0, 0, 0.0}}), 45.0, 0.5);
        EXPECT_NEAR(launchPrior(e, {{10.0, 0, 0.0}}), 90.0, 0.5);
    }
}

TEST(RawGnssShadow, TheChangeChecksHeadingAllowanceIsTheLaunchsWithNoMagnetometerHeading)
{
    // The Doppler change check's dv_hdg_unset_deg: taken where the launch had
    // no magnetometer heading, as act's launch prior judges it (a sample
    // through the gates fused within heading_mag_recent_s of the edge), kept
    // in flight
    constexpr uint8_t kCal = gnss_raw::kShadowMagCalibrated;
    auto cfg = [] {
        RawGnssShadow::Config c = actCfg();
        c.dv_check = RawGnssShadow::kDvAct;
        c.dv_hdg_unset_deg = 180.0;
        return c;
    };
    {
        SCOPED_TRACE("calibrated to the launch");
        RawGnssShadow sh(cfg());
        launchPrior(sh, {{10.0, kCal, 0.0}});
        EXPECT_EQ(sh.stats().heading_launch_mag, 1);
        EXPECT_EQ(sh.stats().dv_hdg_unset, 0);
    }
    {
        SCOPED_TRACE("uncalibrated: none fused");
        RawGnssShadow sh(cfg());
        launchPrior(sh, {{10.0, 0, 0.0}});
        EXPECT_EQ(sh.stats().heading_launch_mag, 0);
        EXPECT_EQ(sh.stats().dv_hdg_unset, 1);
    }
    {
        SCOPED_TRACE("stale: calibrated, then refused for the last 6 s");
        RawGnssShadow sh(cfg());
        launchPrior(sh, {{10.0, kCal, 0.0}, {6.0, 0, 0.0}});
        EXPECT_EQ(sh.stats().heading_launch_mag, 0);
        EXPECT_EQ(sh.stats().dv_hdg_unset, 1);
    }
    {
        SCOPED_TRACE("recent: refused for the last 4 s only");
        RawGnssShadow sh(cfg());
        launchPrior(sh, {{10.0, kCal, 0.0}, {4.0, 0, 0.0}});
        EXPECT_EQ(sh.stats().heading_launch_mag, 1);
        EXPECT_EQ(sh.stats().dv_hdg_unset, 0);
    }
    {
        SCOPED_TRACE("off (the Beetle's): never taken");
        RawGnssShadow::Config c = cfg();
        c.dv_hdg_unset_deg = 0.0;
        RawGnssShadow sh(c);
        launchPrior(sh, {{10.0, 0, 0.0}});
        EXPECT_EQ(sh.stats().dv_hdg_unset, 0);
    }
}

TEST(RawGnssShadow, TheNavigationFilterStartsInFlightFromARestoredFlight)
{
    RawGnssShadow sh(primaryCfg());
    ShadowSeed seed = padSeed(kT0, 39.47 * kPi / 180.0, -75.29 * kPi / 180.0, 600.0);
    seed.on_pad = 0;
    seed.vel_ned[2] = 15.0f;                      // descending under the drogue
    seed.restore = 1;
    sh.onSeed(seed);
    int64_t t = feedFlight(sh, kT0, 0.5, 0.0f, gnss_raw::kShadowInFlight, false);
    ASSERT_TRUE(sh.running());
    EXPECT_EQ(sh.stats().restores, 1u);
    EXPECT_NEAR(sh.filter().velNed()[2], 15.0f, 0.5f);
    // its first barometer sample sets the offset from the restored height,
    // frozen: no pad to learn it on
    t = feedFlight(sh, t, 5.0, 0.0f, gnss_raw::kShadowInFlight, true, 0.0f);
    EXPECT_EQ(sh.stats().baro_offset_frozen, 1);
    EXPECT_GE(sh.stats().baro_fused, 40u);
    // a shadow (not the navigation filter) would not start from it
    RawGnssShadow shadow;
    shadow.onSeed(seed);
    feedFlight(shadow, kT0, 0.5, 0.0f, gnss_raw::kShadowInFlight, false);
    EXPECT_FALSE(shadow.running());
}

namespace
{

// #1795: a vertical flight's truth (up, from the pad), stepped with the IMU at
// 200 Hz: a_up its net upward acceleration (-kG coasting), and with baro a
// barometer sample every 0.1 s reading low by the static port's error at its
// speed, on the filter's own model (#1579's baro_port_k).
struct VerticalTruth
{
    double h = 0.0;
    double v = 0.0;
};

int64_t flyVertical(RawGnssShadow& sh, VerticalTruth& tr, int64_t t0, double secs, double a_up, bool baro,
                    double h_pad_msl)
{
    const double port_k = RawGnssShadow::Config{}.baro_port_k;
    const int64_t t1 = t0 + static_cast<int64_t>(secs * 1e6);
    for (int64_t t = t0; t < t1; t += 5000)
    {
        if (baro && (t - t0) % 100000 == 0)
        {
            const double rho = 1.225 * std::exp(-(h_pad_msl + tr.h) / 8500.0);
            const double port_m = port_k * 0.5 * rho * tr.v * tr.v;
            sh.onBaro(gnss_raw::ShadowBaro{static_cast<uint32_t>(t), static_cast<float>(tr.h - port_m)});
        }
        ShadowImu s = still(t, gnss_raw::kShadowInFlight);
        s.acc[2] -= static_cast<float>(a_up);
        sh.onImu(s, t);
        tr.h += tr.v * 0.005 + 0.5 * a_up * 0.005 * 0.005;
        tr.v += a_up * 0.005;
    }
    return t1;
}

// The navigation filter as the flight computer configures it for a restore
// (config::RAW_RESTORE_*): unsure of the restored state, so its barometer
// sets the height.
RawGnssShadow::Config restoreCfg()
{
    RawGnssShadow::Config c = primaryCfg();
    c.restore_pos_sigma_m = 100.0;
    c.restore_vel_sigma_mps = 20.0;
    c.restore_att_sigma_deg = 15.0;
    c.restore_seed_bias = true;
    return c;
}

// The filter stopped in flight by an IMU hole of hole_s (the truth's net
// acceleration a_up through it), and the flight computer's restart
// (RawNavAdapter::restartFromLastGood) on the truth's speed and height, the
// height seed_err_m off (the held state is carried forward on the IMU alone).
// The next tick, at the returned time, starts it.
void restartSeed(RawGnssShadow& sh, const VerticalTruth& tr, int64_t t, double h_pad_msl, double seed_err_m)
{
    ShadowSeed seed = padSeed(t, 32.99 * kPi / 180.0, -106.97 * kPi / 180.0, h_pad_msl + tr.h + seed_err_m);
    seed.on_pad = 0;
    seed.restore = 1;
    seed.vel_ned[2] = static_cast<float>(-tr.v);
    sh.onSeed(seed);
}

int64_t stopAndRestart(RawGnssShadow& sh, VerticalTruth& tr, int64_t t, double hole_s, double a_up,
                       double h_pad_msl, double seed_err_m = 0.0)
{
    tr.h += tr.v * hole_s + 0.5 * a_up * hole_s * hole_s;
    tr.v += a_up * hole_s;
    t += static_cast<int64_t>(hole_s * 1e6);
    ShadowImu s = still(t, gnss_raw::kShadowInFlight);
    s.acc[2] -= static_cast<float>(a_up);
    sh.onImu(s, t);                               // the tick after the hole stops it
    EXPECT_FALSE(sh.running());
    EXPECT_EQ(sh.stats().last_stop, RawGnssShadow::kStopGap);
    tr.h += tr.v * 0.005 + 0.5 * a_up * 0.005 * 0.005;
    tr.v += a_up * 0.005;
    t += 5000;
    restartSeed(sh, tr, t, h_pad_msl, seed_err_m);
    return t;
}

}  // namespace

TEST(RawGnssShadow, ARestartInFlightKeepsTheBarometersOffsetFromThePad)
{
    // #1795: 3 s of boost at 70 m/s^2 (210 m/s), a 6 s IMU hole in the coast
    // that stops the filter, a restart at 151 m/s near 1,400 m up, then the
    // coast to the top and 20 s there; no satellites, the barometer reading
    // low by the static port's error. The offset learned on the pad goes on:
    // taken afresh at the restart, it took in that error (about 75 m) and the
    // height kept it. Also with no barometer in the boost (as the transonic
    // lockout would), where the pad's offset was learned but not yet frozen;
    // and with the restart's height 50 m off (the held state carried forward
    // on the IMU alone), which the kept offset takes back out and the old
    // code's took in.
    struct Case
    {
        bool boost_baro;
        double seed_err_m;
        const char* what;
    };
    for (const Case& c : {Case{true, 0.0, "barometer in the boost"}, Case{false, 0.0, "no barometer in the boost"},
                          Case{true, 50.0, "the restart's height 50 m high"}})
    {
        SCOPED_TRACE(c.what);
        const bool boost_baro = c.boost_baro;
        RawGnssShadow sh(restoreCfg());
        const double h_msl = 1400.0;
        sh.onSeed(padSeed(kT0));
        int64_t t = feedFlight(sh, kT0, 12.0, 0.0f, gnss_raw::kShadowLevel, true);
        const double h_pad = sh.filter().lla()[2];
        const double offset_pad = sh.stats().baro_offset_m;
        ASSERT_NEAR(offset_pad, h_pad, 1.0);       // the filter's height less the pad's 0
        VerticalTruth tr;
        t = flyVertical(sh, tr, t, 3.0, 70.0, boost_baro, h_msl);
        ASSERT_TRUE(sh.running());
        t = stopAndRestart(sh, tr, t, 6.0, -kG, h_pad, c.seed_err_m);   // coasting through the hole
        const double v_restart = tr.v;
        const double rho = 1.225 * std::exp(-(h_msl + tr.h) / 8500.0);
        const double port_restart = RawGnssShadow::Config{}.baro_port_k * 0.5 * rho * v_restart * v_restart;
        EXPECT_NEAR(v_restart, 151.2, 0.5);
        EXPECT_GT(port_restart, 60.0);            // what the old offset took in
        const uint32_t held = sh.stats().baro_held;
        t = flyVertical(sh, tr, t, v_restart / kG, -kG, true, h_msl);
        ASSERT_TRUE(sh.running());
        EXPECT_EQ(sh.stats().restores, 1u);
        EXPECT_EQ(sh.stats().stops, 1u);
        // the hold-out still holds it out in the fast coast: 151 m/s down to
        // 21 m/s is 13 s, under 30 s from launch
        EXPECT_GE(sh.stats().baro_held - held, 120u);
        t = flyVertical(sh, tr, t, 20.0, 0.0, true, h_msl);
        EXPECT_EQ(sh.stats().baro_offset_frozen, 1);
        EXPECT_NEAR(sh.stats().baro_offset_m, offset_pad, 1e-9);   // the pad's, through the restart
        const double err = sh.filter().lla()[2] - (h_pad + tr.h);
        std::printf("restart at %.0f m/s (port %.0f m, seed %+.0f m): height %+.1f m off at the top, %.0f m up\n",
                    v_restart, port_restart, c.seed_err_m, err, tr.h);
        EXPECT_LT(std::fabs(err), 5.0);
    }
}

TEST(RawGnssShadow, ARestartInFlightKeepsTheBarometersHoldOutTimedFromLaunch)
{
    // #1795: the hold-out (baro_hold_max_s) runs from launch, not from a
    // restart: a 6 s hole from 27 s after launch, then a restart under a
    // drogue at 30 m/s (over the hold-out's 21 m/s), 33 s after launch: the
    // barometer is fused at once, not held 30 s more
    RawGnssShadow sh(restoreCfg());
    sh.onSeed(padSeed(kT0));
    int64_t t = feedFlight(sh, kT0, 12.0, 0.0f, gnss_raw::kShadowLevel, true);
    const double h_pad = sh.filter().lla()[2];
    const double offset_pad = sh.stats().baro_offset_m;
    VerticalTruth tr;
    t = flyVertical(sh, tr, t, 27.0, 0.0, true, 1400.0);   // in flight, the offset frozen
    ASSERT_EQ(sh.stats().baro_offset_frozen, 1);
    tr.v = -30.0;                                 // under the drogue through the hole
    t = stopAndRestart(sh, tr, t, 6.0, 0.0, h_pad);
    const uint32_t held = sh.stats().baro_held;
    const uint32_t fused = sh.stats().baro_fused;
    t = flyVertical(sh, tr, t, 5.0, 0.0, true, 1400.0);
    ASSERT_TRUE(sh.running());
    EXPECT_EQ(sh.stats().restores, 1u);
    EXPECT_EQ(sh.stats().baro_held - held, 0u);
    EXPECT_GE(sh.stats().baro_fused - fused, 45u);
    EXPECT_NEAR(sh.stats().baro_offset_m, offset_pad, 1e-9);
}

TEST(RawGnssShadow, ARestartAfterTheImuClockRanBackKeepsTheTimeSinceLaunch)
{
    // #1795: a stop on the IMU clock running back (a second or more) starts
    // again at an earlier time. 40 s after launch, the clock 60 s back, then
    // a restart under a drogue at 30 m/s: the hold-out's 30 s from launch are
    // past, so the barometer is fused at once, not held until the new clock
    // passes the old launch time plus 30 s (50 s more)
    RawGnssShadow sh(restoreCfg());
    sh.onSeed(padSeed(kT0));
    int64_t t = feedFlight(sh, kT0, 12.0, 0.0f, gnss_raw::kShadowLevel, true);
    const double h_pad = sh.filter().lla()[2];
    const double offset_pad = sh.stats().baro_offset_m;
    VerticalTruth tr;
    t = flyVertical(sh, tr, t, 40.0, 0.0, true, 1400.0);
    ASSERT_EQ(sh.stats().baro_offset_frozen, 1);
    tr.v = -30.0;
    t -= 60000000;                                // the IMU clock 60 s back: the next tick stops it
    sh.onImu(still(t, gnss_raw::kShadowInFlight), t);
    EXPECT_FALSE(sh.running());
    EXPECT_EQ(sh.stats().last_stop, RawGnssShadow::kStopGap);
    tr.h += tr.v * 0.005;
    t += 5000;
    restartSeed(sh, tr, t, h_pad, 0.0);
    const uint32_t held = sh.stats().baro_held;
    const uint32_t fused = sh.stats().baro_fused;
    t = flyVertical(sh, tr, t, 5.0, 0.0, true, 1400.0);
    ASSERT_TRUE(sh.running());
    EXPECT_EQ(sh.stats().restores, 1u);
    EXPECT_EQ(sh.stats().baro_held - held, 0u);
    EXPECT_GE(sh.stats().baro_fused - fused, 45u);
    EXPECT_NEAR(sh.stats().baro_offset_m, offset_pad, 1e-9);
}

TEST(RawGnssShadow, ARebootsRestoreSetsTheBarometersOffsetFromThePad)
{
    // #1626 N1: a reboot's restore that could not rebase its height on a
    // barometer (the transonic lockout, or none in 3 s) starts at the
    // snapshot's, as old as the reboot: here 80 m high, a drogue's 4 s at
    // 20 m/s. The offset was taken from that height and kept the 80 m to
    // landing. The pad's height in the seed (the restored reference turned by
    // the restored separation) takes it out. Without one, the old rule: the
    // filter's own height at the first sample.
    const double h_pad = 1400.0;
    for (int with_pad = 0; with_pad < 2; ++with_pad)
    {
        SCOPED_TRACE(with_pad ? "the pad's height in the seed" : "none in the seed");
        RawGnssShadow sh(restoreCfg());
        VerticalTruth tr;
        tr.h = 500.0;
        tr.v = -20.0;
        ShadowSeed seed = padSeed(kT0, 32.99 * kPi / 180.0, -106.97 * kPi / 180.0, h_pad + tr.h + 80.0);
        seed.on_pad = 0;
        seed.restore = 1;
        seed.vel_ned[2] = static_cast<float>(-tr.v);
        seed.has_pad_height = static_cast<uint8_t>(with_pad);
        seed.pad_height_m = h_pad;
        sh.onSeed(seed);
        flyVertical(sh, tr, kT0, 15.0, 0.0, true, h_pad);
        ASSERT_TRUE(sh.running());
        EXPECT_EQ(sh.stats().restores, 1u);
        EXPECT_EQ(sh.stats().baro_offset_frozen, 1);
        const double err = sh.filter().lla()[2] - (h_pad + tr.h);
        std::printf("restore 80 m high, %s: offset %.1f m, height %+.1f m off after 15 s\n",
                    with_pad ? "the pad's height" : "no pad height", sh.stats().baro_offset_m, err);
        if (with_pad)
        {
            EXPECT_NEAR(sh.stats().baro_offset_m, h_pad, 1e-9);
            EXPECT_LT(std::fabs(err), 5.0);
        }
        else
        {
            EXPECT_NEAR(sh.stats().baro_offset_m, h_pad + 80.0, 5.0);
        }
    }
}

TEST(RawGnssShadow, ARebootsRestoreKeepsTheBarometersHoldOutTimedFromLaunch)
{
    // #1626 N1: a reboot 35 s after launch, still climbing at 60 m/s near
    // 3 km up (a high flight's coast): the hold-out's 30 s from launch are
    // past, so the barometer is fused at once. Timed from the restore, it was
    // held out for the rest of the climb. A reboot 10 s after launch is held
    // as before.
    const double h_pad = 1400.0;
    for (double since : {35.0, 10.0})
    {
        SCOPED_TRACE(since);
        RawGnssShadow sh(restoreCfg());
        VerticalTruth tr;
        tr.h = 3000.0;
        tr.v = 60.0;
        ShadowSeed seed = padSeed(kT0, 32.99 * kPi / 180.0, -106.97 * kPi / 180.0, h_pad + tr.h);
        seed.on_pad = 0;
        seed.restore = 1;
        seed.vel_ned[2] = static_cast<float>(-tr.v);
        seed.has_pad_height = 1;
        seed.pad_height_m = h_pad;
        seed.has_since_launch = 1;
        seed.since_launch_s = static_cast<float>(since);
        sh.onSeed(seed);
        flyVertical(sh, tr, kT0, 3.0, -kG, true, h_pad);
        ASSERT_TRUE(sh.running());
        EXPECT_EQ(sh.stats().restores, 1u);
        if (since > RawGnssShadow::Config{}.baro_hold_max_s)
        {
            EXPECT_EQ(sh.stats().baro_held, 0u);
            EXPECT_GE(sh.stats().baro_fused, 25u);
        }
        else
        {
            EXPECT_GE(sh.stats().baro_held, 25u);
            EXPECT_EQ(sh.stats().baro_fused, 0u);
        }
    }
}

TEST(RawGnssShadow, AnOnPadSeedStartsItOnlyOnATickThatSaysGround)
{
    // #1626 N3: the seed comes once a second, so its on-pad flag lags the
    // launch by up to a second. A filter not running in that second (stopped
    // in boost) does not start from it on a tick in flight, where it took the
    // pad's velocity, about 0, and its vertical was short by the speed from
    // there on. The next tick on the ground starts it.
    for (bool primary : {true, false})
    {
        SCOPED_TRACE(primary ? "the navigation filter" : "the shadow");
        RawGnssShadow sh(primary ? primaryCfg() : RawGnssShadow::Config{});
        sh.onSeed(padSeed(kT0));
        const int64_t t = feedFlight(sh, kT0, 0.5, 40.0f, gnss_raw::kShadowInFlight, false);
        EXPECT_FALSE(sh.running());
        EXPECT_EQ(sh.stats().starts, 0u);
        feedStill(sh, t, t + 100000);
        EXPECT_TRUE(sh.running());
        EXPECT_EQ(sh.stats().starts, 1u);
    }
}

TEST(RawGnssShadow, FarFromItsSeedTheNavigationFilterRunsOnAndTheShadowStops)
{
    // #1626 N3: on the pad the navigation filter's seed is the receiver's
    // first fix, never updated (RawNavAdapter::startSeed). With that fix 500 m
    // or more off, the raw epochs pulling the filter to the truth stopped it,
    // and it started again from the same fix, over and over. Here the filter
    // and its seed come 600 m apart (the seed moves; the distance is the
    // same). The navigation filter runs on and counts the steps. The shadow,
    // whose seed is the flight filter's state, stops and starts again from
    // it.
    for (bool primary : {true, false})
    {
        SCOPED_TRACE(primary ? "the navigation filter" : "the shadow");
        RawGnssShadow::Config cfg = primary ? primaryCfg() : RawGnssShadow::Config{};
        cfg.resync_period_s = 1.0e9;              // the shadow takes no state from the seed (as with a fix of its own)
        RawGnssShadow sh(cfg);
        ShadowSeed seed = padSeed(kT0);
        sh.onSeed(seed);
        feedStill(sh, kT0, kT0 + 1000000);
        ASSERT_TRUE(sh.running());
        const double lat0 = sh.filter().lla()[0];
        seed.lla[0] += 600.0 / 6.371e6;
        seed.time_us = static_cast<uint32_t>(kT0 + 1000000);
        sh.onSeed(seed);
        feedStill(sh, kT0 + 1000000, kT0 + 2000000);
        EXPECT_TRUE(sh.running());
        if (primary)
        {
            EXPECT_EQ(sh.stats().stops, 0u);
            EXPECT_EQ(sh.stats().starts, 1u);
            EXPECT_GE(sh.stats().far_steps, 50u);
            EXPECT_NEAR(sh.filter().lla()[0], lat0, 1.0 / 6.371e6);   // where it was, not the seed
        }
        else
        {
            EXPECT_EQ(sh.stats().stops, 1u);
            EXPECT_EQ(sh.stats().last_stop, RawGnssShadow::kStopFar);
            EXPECT_EQ(sh.stats().starts, 2u);
            EXPECT_EQ(sh.stats().far_steps, 0u);
            EXPECT_NEAR(sh.filter().lla()[0], seed.lla[0], 1.0 / 6.371e6);
        }
    }
}

TEST(RawGnssShadow, ANewStartOnThePadLearnsTheBarometersOffsetAgain)
{
    // #1795 keeps the offset only for a restore: the flight computer starting
    // over on the pad (a sim's reset, the next flight) learns it afresh
    RawGnssShadow sh(primaryCfg());
    ShadowSeed seed = padSeed(kT0);
    seed.start_gen = 1;
    sh.onSeed(seed);
    int64_t t = feedFlight(sh, kT0, 12.0, 0.0f, gnss_raw::kShadowLevel, true);
    t = feedFlight(sh, t, 5.0, 0.0f, gnss_raw::kShadowInFlight, true);
    ASSERT_EQ(sh.stats().baro_offset_frozen, 1);
    seed.start_gen = 2;
    seed.time_us = static_cast<uint32_t>(t);
    sh.onSeed(seed);
    t = feedFlight(sh, t, 12.0, 0.0f, gnss_raw::kShadowLevel, true, 10.0f);
    EXPECT_EQ(sh.stats().starts, 2u);
    EXPECT_EQ(sh.stats().baro_offset_frozen, 0);
    EXPECT_NEAR(sh.stats().baro_offset_m, sh.filter().lla()[2] - 10.0, 1.0);
}

TEST(RawGnssShadow, TheNavigationFilterFliesASimAndStartsOverOnANewStart)
{
    RawGnssShadow sh(primaryCfg());
    ShadowSeed seed = padSeed(kT0);
    seed.start_gen = 1;
    sh.onSeed(seed);
    feedStill(sh, kT0, kT0 + 500000, gnss_raw::kShadowLevel | gnss_raw::kShadowSim);
    EXPECT_TRUE(sh.running());                    // the sim's IMU is all it has
    EXPECT_EQ(sh.stats().starts, 1u);
    seed.start_gen = 2;                           // the flight computer started over on the pad
    seed.time_us = static_cast<uint32_t>(kT0 + 500000);
    sh.onSeed(seed);
    feedStill(sh, kT0 + 500000, kT0 + 600000);
    EXPECT_TRUE(sh.running());
    EXPECT_EQ(sh.stats().starts, 2u);
}

TEST(RawGnssShadow, ARailedTickHoldsTheAttitudeThroughItsSettleWindow)
{
    // #1190, #1626 N9: 40 ms of ticks whose raw samples railed (4500 dps on
    // the pitch axis), then 30 ms of ring-down the drain window did not flag
    // (10 rad/s): the attitude holds through both, and through shock_settle_s
    // after the last railed tick. A turn after that turns it. The same ticks
    // unflagged turn it by most of a turn.
    for (const uint8_t rail : {uint8_t(0), gnss_raw::kShadowGyroRailed, gnss_raw::kShadowAccelRailed})
    {
        RawGnssShadow sh(primaryCfg());
        sh.onSeed(padSeed(kT0));
        feedStill(sh, kT0, kT0 + 500000);
        ASSERT_TRUE(sh.running());
        const int64_t t0 = kT0 + 500000;
        auto feed = [&](int64_t from, int64_t to, float wy, uint8_t extra) {
            for (int64_t t = from; t < to; t += 5000)
            {
                ShadowImu s = still(t, gnss_raw::kShadowInFlight | extra);
                s.gyro[1] = wy;
                sh.onImu(s, t);
            }
        };
        float q0[4];
        std::memcpy(q0, sh.filter().quat(), sizeof q0);
        const float p0 = sh.filter().P(6, 6);
        feed(t0, t0 + 40000, 78.5f, rail);                        // railed: 8 ticks, the last at +35 ms
        feed(t0 + 40000, t0 + 70000, 10.0f, 0);                   // the ring-down
        feed(t0 + 70000, t0 + 100000, 0.0f, 0);                   // quiet, past the settle window (+85 ms)
        const float* q1 = sh.filter().quat();
        const double held_deg = 2.0 * std::acos(std::fmin(1.0, std::fabs(double(q0[0]) * q1[0] + double(q0[1]) * q1[1]
                                                                          + double(q0[2]) * q1[2] + double(q0[3]) * q1[3])))
                                * 180.0 / kPi;
        if (rail == 0)
        {
            EXPECT_GT(held_deg, 90.0);                            // unflagged: integrated in full
            EXPECT_EQ(sh.stats().shock_trips, 0u);
            EXPECT_EQ(sh.stats().shock_held, 0u);
            continue;
        }
        EXPECT_LT(held_deg, 0.1) << int(rail);
        EXPECT_EQ(sh.stats().shock_trips, 8u);
        // the 10 ms steps ending from the first railed tick to +85 ms
        EXPECT_GE(sh.stats().shock_held, 8u);
        EXPECT_LE(sh.stats().shock_held, 9u);
        EXPECT_GT(sh.filter().P(6, 6) - p0, 0.5f * 0.25f * 1.745f * 1.745f * 0.08f * 0.08f);   // (sigma T / 2)^2, T >= 80 ms
        float q2[4];
        std::memcpy(q2, sh.filter().quat(), sizeof q2);
        feed(t0 + 100000, t0 + 200000, 1.0f, 0);                  // released: 0.1 rad
        const float* q3 = sh.filter().quat();
        const double turn = 2.0 * std::acos(std::fmin(1.0, std::fabs(double(q2[0]) * q3[0] + double(q2[1]) * q3[1]
                                                                       + double(q2[2]) * q3[2] + double(q2[3]) * q3[3])));
        EXPECT_NEAR(turn, 0.1, 0.011) << int(rail);
    }
}

TEST(RawGnssShadow, TheImuHistoryReachesTheOldestEpochAtAnyStepRate)
{
    // #1626 E8: an epoch can be worked max_epoch_age_s (0.6 s) old, and its
    // Dopplers are rr_lag_s (55.5 ms) before that: the filter's IMU history
    // reaches past both at any step rate. Stepping on every tick, it reached
    // 0.64 s at 200 Hz, and less at 1 kHz.
    const double back = 0.6 + 0.0555;
    for (const int64_t tick_us : {1000, 5000})
    {
        RawGnssShadow sh(everyTick());
        EXPECT_NEAR(sh.config().ekf.hist_spacing_s, (back + RawGnssShadow::kHistoryReachSlackS) / 126.0, 1e-12);
        EXPECT_EQ(sh.filter().params().hist_spacing_s, sh.config().ekf.hist_spacing_s);
        sh.onSeed(padSeed(kT0));
        for (int64_t t = kT0; t < kT0 + 2000000; t += tick_us)
            sh.onImu(still(t, gnss_raw::kShadowLevel), t);
        ASSERT_TRUE(sh.running());
        const double t = sh.filter().time();
        float dv[3], dp[3];
        EXPECT_TRUE(sh.filter().imuMotion(t - back, t, dv, dp)) << tick_us;
    }
    // asked for more than that, or stepping at 10 ms or more, it is as given
    RawGnssShadow::Config c = primaryCfg();
    c.ekf.hist_spacing_s = 0.01;
    EXPECT_EQ(RawGnssShadow::withHistoryReach(c).ekf.hist_spacing_s, 0.01);
    EXPECT_EQ(RawGnssShadow::withHistoryReach(RawGnssShadow::Config()).max_epoch_age_s, 0.6);
}

TEST(RawGnssShadow, TheNavigationFilterStepsOverAHoleTheShadowStopsAt)
{
    for (bool primary : {false, true})
    {
        RawGnssShadow::Config c;
        c.primary = primary;
        RawGnssShadow sh(c);
        sh.onSeed(padSeed(kT0));
        feedStill(sh, kT0, kT0 + 500000);
        ASSERT_TRUE(sh.running());
        feedStill(sh, kT0 + 1500000, kT0 + 2000000, gnss_raw::kShadowInFlight);   // a 1 s hole, in flight
        EXPECT_EQ(sh.stats().stops, primary ? 0u : 1u);
        if (primary)
        {
            EXPECT_TRUE(sh.running());
            EXPECT_EQ(sh.stats().gaps_bridged, 1u);
            EXPECT_NEAR(sh.filter().time(), (kT0 + 1995000) * 1e-6, 0.05);   // still on the IMU's clock
        }
        else
        {
            EXPECT_EQ(sh.stats().last_stop, RawGnssShadow::kStopGap);
        }
    }
}

TEST(RawGnssShadow, AShortPadStillGivesTheFlightItsBarometer)
{
    // A sim's pad is 5 s, under the offset's 10 s: launch freezes what was
    // learned, so the flight still has its vertical
    RawGnssShadow sh(primaryCfg());
    sh.onSeed(padSeed(kT0));
    int64_t t = feedFlight(sh, kT0, 3.0, 0.0f, gnss_raw::kShadowLevel, true);
    EXPECT_EQ(sh.stats().baro_fused, 0u);         // too short to fuse on the pad
    const double h_pad = sh.filter().lla()[2];
    t = feedFlight(sh, t, 15.0, 0.3f, gnss_raw::kShadowInFlight, true);
    EXPECT_EQ(sh.stats().baro_offset_frozen, 1);
    EXPECT_GE(sh.stats().baro_fused, 140u);
    EXPECT_LT(std::fabs(sh.filter().lla()[2] - h_pad), 3.0);
}

TEST(RawGnssShadow, WithPadFuseOffTheBarometerOnlyLearnsItsOffsetOnThePad)
{
    // baro_pad_fuse off (the PX1105R image): on the pad the barometer's
    // offset is learned but nothing fused, so the seed's height keeps its
    // uncertainty for the pseudoranges to set; launch freezes the offset and
    // in flight it is fused as before. On, a hundred samples of an offset
    // learned from the filter's own height make that height look known.
    for (bool fuse : {true, false})
    {
        SCOPED_TRACE(fuse ? "fused on the pad" : "not fused on the pad");
        RawGnssShadow::Config c = primaryCfg();
        c.baro_pad_fuse = fuse;
        RawGnssShadow sh(c);
        sh.onSeed(padSeed(kT0));
        int64_t t = feedFlight(sh, kT0, 20.0, 0.0f, gnss_raw::kShadowLevel, true, 3.0f);
        gnss_raw::ShadowNav nav;
        sh.navState(nav);
        const double sig_d = std::sqrt(static_cast<double>(nav.var[2]));
        if (fuse)
        {
            EXPECT_GE(sh.stats().baro_fused, 50u);
            EXPECT_EQ(sh.stats().baro_pad_skipped, 0u);
            EXPECT_LT(sig_d, 1.0);
        }
        else
        {
            EXPECT_EQ(sh.stats().baro_fused, 0u);
            EXPECT_GE(sh.stats().baro_pad_skipped, 50u);
            EXPECT_GT(sig_d, 3.0);
        }
        EXPECT_NEAR(sh.stats().baro_offset_m, sh.filter().lla()[2] - 3.0, 0.5);   // learned either way
        const uint32_t fused = sh.stats().baro_fused;
        feedFlight(sh, t, 5.0, 0.0f, gnss_raw::kShadowInFlight, true, 3.0f);
        EXPECT_EQ(sh.stats().baro_offset_frozen, 1);
        EXPECT_GE(sh.stats().baro_fused - fused, 40u);
    }
}

TEST(RawGnssShadow, InFlightTheBarometerIsHeldOutAtSpeed)
{
    // #1579's static-port error is a bias, low at speed: on the rig replay
    // (r3) the barometer read 1.4 times the modelled term low through boost
    // and coast, and fused fifty times a second it took the raw filter 21 m
    // low at the top of the coast. Here that barometer, no satellites, and
    // 1 s at 60 m/s^2 then 3 s at 60 m/s (210 m): held out from 21 m/s up,
    // the climb the IMU feels stands.
    double err[2] = {};
    for (int hold = 0; hold < 2; ++hold)
    {
        RawGnssShadow::Config cfg = primaryCfg();
        if (!hold)
            cfg.baro_hold_port_m = 1e9;           // at any speed, as before
        RawGnssShadow sh(cfg);
        sh.onSeed(padSeed(kT0));
        int64_t t = feedFlight(sh, kT0, 12.0, 0.0f, gnss_raw::kShadowLevel, true);
        const double h_pad = sh.filter().lla()[2];
        double h = 0.0, v = 0.0;                  // the truth, up
        for (int64_t k = t; k < t + 4000000; k += 5000)
        {
            const float a_up = k - t < 1000000 ? 60.0f : 0.0f;
            ShadowImu s = still(k, gnss_raw::kShadowInFlight);
            s.acc[2] -= a_up;
            if ((k - t) % 100000 == 0)
            {
                const double q = 0.5 * 1.225 * v * v;
                sh.onBaro(gnss_raw::ShadowBaro{static_cast<uint32_t>(k),
                                               static_cast<float>(h - 1.4 * cfg.baro_port_k * q)});
            }
            sh.onImu(s, k);
            h += v * 0.005 + 0.5 * a_up * 0.005 * 0.005;
            v += a_up * 0.005;
        }
        t += 4000000;
        err[hold] = sh.filter().lla()[2] - h_pad - h;
        if (!hold)
        {
            EXPECT_EQ(sh.stats().baro_held, 0u);
            continue;
        }
        EXPECT_GE(sh.stats().baro_held, 35u);
        // and for no longer than 30 s after launch: a wrong speed cannot
        // keep it out for good
        const uint32_t fused = sh.stats().baro_fused;
        t = feedFlight(sh, t, 27.0, 0.0f, gnss_raw::kShadowInFlight, true);
        EXPECT_GE(sh.stats().baro_fused - fused, 5u);
    }
    std::printf("height at 210 m up, 60 m/s: %+.1f m with the barometer held out, %+.1f m without\n",
                err[1], err[0]);
    EXPECT_LT(std::fabs(err[1]), 2.0);
    // pulled toward the port's reading: modestly here, the IMU perfect and the
    // filter's vertical tight off the pad (with the rig's IMU, 21 m in r3)
    EXPECT_LT(err[0], -3.0);
}

TEST(RawGnssShadow, DriftingWithTheWindKeepsTheBarometer)
{
    // Under a chute the rocket drifts with the wind, which moves no air past
    // the port: the vertical speed decides, not the ground speed
    RawGnssShadow sh(primaryCfg());
    sh.onSeed(padSeed(kT0));
    int64_t t = feedFlight(sh, kT0, 12.0, 0.0f, gnss_raw::kShadowLevel, true);
    const uint32_t fused = sh.stats().baro_fused;
    // 3 s at 10 m/s^2 sideways: 30 m/s over the ground, level
    for (int64_t k = t; k < t + 3000000; k += 5000)
    {
        ShadowImu s = still(k, gnss_raw::kShadowInFlight);
        s.acc[0] += 10.0f;
        if ((k - t) % 100000 == 0)
            sh.onBaro(gnss_raw::ShadowBaro{static_cast<uint32_t>(k), 0.0f});
        sh.onImu(s, k);
    }
    const float* v = sh.filter().velNed();
    EXPECT_GT(std::hypot(v[0], v[1]), 25.0f);
    EXPECT_EQ(sh.stats().baro_held, 0u);
    EXPECT_GE(sh.stats().baro_fused - fused, 25u);
}

TEST(RawGnssShadow, AFastDescentKeepsTheBarometerAFastClimbDoesNot)
{
    // #1626 N5: the static port's error is held out while climbing fast, not
    // in a fast drogue descent: there the barometer was out from apogee to
    // T+30 s, just as the receiver might lose the sky. Free fall for 3 s in
    // flight (30 m/s down, 3-4 m of port error by the model), then the same
    // climbing.
    for (int climb = 0; climb < 2; ++climb)
    {
        RawGnssShadow sh(primaryCfg());
        sh.onSeed(padSeed(kT0));
        int64_t t = feedFlight(sh, kT0, 12.0, 0.0f, gnss_raw::kShadowLevel, true);
        const uint32_t fused = sh.stats().baro_fused;
        const uint32_t held = sh.stats().baro_held;
        for (int64_t k = t; k < t + 3000000; k += 5000)
        {
            ShadowImu s = still(k, gnss_raw::kShadowInFlight);
            s.acc[2] += climb ? static_cast<float>(-kG) : static_cast<float>(kG);   // 1 g up, or none
            const double tau = (k - t) * 1e-6;
            if ((k - t) % 100000 == 0)
                sh.onBaro(gnss_raw::ShadowBaro{static_cast<uint32_t>(k),
                                               static_cast<float>((climb ? 0.5 : -0.5) * kG * tau * tau)});
            sh.onImu(s, k);
        }
        const float* v = sh.filter().velNed();
        if (climb)
        {
            EXPECT_LT(v[2], -20.0f);
            EXPECT_GT(sh.stats().baro_held - held, 0u) << "climbing fast: held out";
        }
        else
        {
            EXPECT_GT(v[2], 20.0f);
            EXPECT_EQ(sh.stats().baro_held - held, 0u) << "descending fast: kept";
            EXPECT_GE(sh.stats().baro_fused - fused, 25u);
        }
    }
}

TEST(RawGnssShadow, OnThePadWithNoSatellitesZeroVelocityHoldsItStill)
{
    // On the rig (r4) the receiver lost the sky 87 s before launch and the
    // navigation filter, with nothing to hold it, drifted 150 m on the pad.
    // Here a filter that has come to think it moves 1 m/s sideways, then 60 s
    // still on the pad with no satellites.
    double drift[2] = {}, speed[2] = {};
    for (int zupt = 0; zupt < 2; ++zupt)
    {
        RawGnssShadow::Config cfg = primaryCfg();
        cfg.pad_zupt = zupt != 0;
        RawGnssShadow sh(cfg);
        sh.onSeed(padSeed(kT0));
        int64_t t = feedFlight(sh, kT0, 5.0, 0.0f, gnss_raw::kShadowLevel, false);
        // 0.5 s at 2 m/s^2 sideways (no levelling on it): 1 m/s
        for (int64_t k = t; k < t + 500000; k += 5000)
        {
            ShadowImu s = still(k, 0);
            s.acc[0] += 2.0f;
            sh.onImu(s, k);
        }
        t += 500000;
        const double lat0 = sh.filter().lla()[0], lon0 = sh.filter().lla()[1];
        t = feedFlight(sh, t, 60.0, 0.0f, gnss_raw::kShadowLevel, false);
        const double dn = (sh.filter().lla()[0] - lat0) * 6.371e6;
        const double de = (sh.filter().lla()[1] - lon0) * 6.371e6 * std::cos(lat0);
        drift[zupt] = std::hypot(dn, de);
        speed[zupt] = std::hypot(sh.filter().velNed()[0], sh.filter().velNed()[1]);
        if (zupt)
            EXPECT_GE(sh.stats().pad_zupts, 600u);
        else
            EXPECT_EQ(sh.stats().pad_zupts, 0u);
        EXPECT_EQ(sh.stats().zupts, 0u);          // the landed count is the landing's
    }
    EXPECT_GT(drift[0], 40.0);
    EXPECT_GT(speed[0], 0.5);
    EXPECT_LT(drift[1], 2.0);
    EXPECT_LT(speed[1], 0.05);
}

TEST(RawGnssShadow, ThrustBeforeTheLaunchVerdictIsNotLevelledOn)
{
    // Between ignition and the launch detector's verdict the vehicle is "on
    // the pad" (no kShadowInFlight) with 4 g of thrust: levelling on that
    // would take the thrust for gravity (a Beetle sim, 2026-10-13)
    RawGnssShadow sh(primaryCfg());
    sh.onSeed(padSeed(kT0));
    feedStill(sh, kT0, kT0 + 1000000);
    const uint32_t lv = sh.stats().levels;
    const float ab0 = sh.filter().accelBias()[2];
    feedFlight(sh, kT0 + 1000000, 0.3, 3.0f * float(kG), gnss_raw::kShadowLevel, false);   // 4 g, still "on the pad"
    EXPECT_EQ(sh.stats().levels, lv);
    EXPECT_GE(sh.stats().levels_held, 25u);
    EXPECT_NEAR(sh.filter().accelBias()[2], ab0, 1e-3f);
    // straight up, as the thrust pushes it: no horizontal velocity from it
    EXPECT_NEAR(sh.filter().velNed()[0], 0.0f, 0.05f);
    EXPECT_NEAR(sh.filter().velNed()[1], 0.0f, 0.05f);
    EXPECT_LT(sh.filter().velNed()[2], -8.0f);
}

// ------------------- the firmware's own sim through the navigation filter

namespace
{

// TR_Sensor_Collector_Sim's physics and sensors (its defaults: 0.5 kg, 20 N
// for 2 s, 5 m/s under the chute; 85 degrees on the rail, a gravity turn in
// coast, a pendulum under the chute), in its FLU body frame, heading north.
struct FwSim
{
    double alt = 0, vel = 0, acc = 0, pitch = 85.0 * kPi / 180.0, rate = 0;
    int phase = 0;                 // 0 pad, 1 powered, 2 coasting, 3 descent, 4 landed
    double t_phase = 0;
    static constexpr double kM = 0.5, kThrust = 20.0, kBurn = 2.0, kDescent = 5.0, kG0 = 9.80665;
    static double rho(double h) { const double x = 1.0 - 2.2558e-5 * h; return x > 0 ? 1.225 * std::pow(x, 4.2559) : 0; }
    double drag() const
    {
        const double v = std::fabs(vel), f = 0.5 * 0.5 * 0.0019635 * rho(alt) * v * v;
        return (vel > 0 ? f : -f) / kM;
    }
    void step(double dt)
    {
        t_phase += dt;
        switch (phase)
        {
        case 0:
            if (t_phase >= 5.0) { phase = 1; t_phase = 0; }
            break;
        case 1:
        {
            const double net = kThrust / kM - kG0 - drag();
            vel += net * dt; alt += vel * dt; acc = net;
            if (t_phase >= kBurn) { phase = 2; t_phase = 0; }
            break;
        }
        case 2:
        {
            const double net = -kG0 - drag();
            vel += net * dt; alt += vel * dt; acc = net;
            const double m_grav = kM * kG0 * std::sin(pitch) * (-0.075);
            double m_damp = 0;
            if (std::fabs(vel) > 1.0)
            {
                const double q = 0.5 * rho(alt) * vel * vel;
                m_damp = -20.0 * q * 0.0019635 / std::fabs(vel) * rate;
            }
            rate += (m_grav + m_damp) / 0.02 * dt;
            pitch += rate * dt;
            if (vel <= 0) { vel = 0; phase = 3; t_phase = 0; }
            break;
        }
        case 3:
        {
            vel = -kDescent; alt += vel * dt; acc = 0;
            const double m_pend = -kM * kG0 * std::sin(pitch) * 0.1, m_damp = -0.5 * rate;
            rate += (m_pend + m_damp) / 0.02 * dt;
            pitch += rate * dt;
            if (alt <= 0) { alt = 0; vel = 0; phase = 4; t_phase = 0; }
            break;
        }
        default:
            vel = 0; acc = 0; rate = 0;
            break;
        }
    }
    // FLU -> FRD
    void imu(float f_frd[3], float w_frd[3]) const
    {
        const double sf = acc + kG0;
        const double f[3] = {sf * std::sin(pitch), 0.0, sf * std::cos(pitch)};   // upInBody
        const double w[3] = {0.0, -rate, 0.0};                                  // gyroInBody
        f_frd[0] = float(f[0]); f_frd[1] = float(-f[1]); f_frd[2] = float(-f[2]);
        w_frd[0] = float(w[0]); w_frd[1] = float(-w[1]); w_frd[2] = float(-w[2]);
    }
    void mag(float m_frd[3]) const
    {
        const double sp = std::sin(pitch), cp = std::cos(pitch);           // fieldInBody (22, 5, 42 uT NED)
        const double m[3] = {22.0 * cp - 42.0 * sp, -5.0, -22.0 * sp - 42.0 * cp};
        m_frd[0] = float(m[0]); m_frd[1] = float(-m[1]); m_frd[2] = float(-m[2]);
    }
};

}  // namespace

namespace
{

struct SimScore
{
    double max_h_err = 0, max_horiz = 0, t_land = -1;
    float  v_end[3] = {};
    bool   running = false;
    uint32_t mag_fused = 0, mag_refused = 0;
};

// A sim on the Beetle drops the receiver's raw output: the navigation filter
// flies it on the IMU, the barometer and the magnetometer alone. The sim's
// world is vertical -- no horizontal motion at all -- so what the filter puts
// there is its own error. gyro_bias_dps: on every axis of the IMU it sees.
SimScore flyFirmwareSim(double gyro_bias_dps)
{
    SimScore sc;
    RawGnssShadow sh(primaryCfg());
    FwSim sim;
    ShadowSeed seed = padSeed(kT0, 38.0 * kPi / 180.0, -122.0 * kPi / 180.0, 0.0);
    {
        float f[3], w[3];
        sim.imu(f, w);
        // main.cpp's start: the accelerometer's tilt, a heading of north (a guess)
        const double pitch = std::atan2(-double(f[0]), -double(f[2])) ;   // nose up: f along -z body
        (void)pitch;
        quatYawPitch(0.0, 85.0 * kPi / 180.0, seed.quat);
    }
    seed.declination_rad = float(std::atan2(5.0, 22.0));
    seed.field_ut = 47.7f;
    seed.have_declination = 1;
    seed.dip_rad = float(std::atan2(42.0, std::hypot(22.0, 5.0)));   // the sim's field's (WMM's there: 0.4 deg less)
    seed.have_dip = 1;
    const double h0 = 0.0;
    double max_h_err = 0, max_horiz = 0, t_land = -1;
    bool launched = false, apogee = false;
    int64_t t = kT0;
    double acc_f[3] = {}, acc_w[3] = {};
    int n_acc = 0;
    for (int k = 0; k < 140000; ++k)            // 140 s at 1 kHz
    {
        sim.step(0.001);
        float f[3], w[3];
        sim.imu(f, w);
        for (int i = 0; i < 3; ++i)
            w[i] += float(gyro_bias_dps * kPi / 180.0);
        for (int i = 0; i < 3; ++i) { acc_f[i] += f[i]; acc_w[i] += w[i]; }
        n_acc++;
        t += 1000;
        if (sim.phase >= 1 && sim.t_phase > 0.2) launched = launched || sim.phase >= 1;
        if (sim.phase == 3) apogee = true;
        if (sim.phase == 4 && t_land < 0) t_land = (t - kT0) * 1e-6;
        const bool landed = t_land > 0 && (t - kT0) * 1e-6 > t_land + 1.0;
        const bool in_flight = launched && !(t_land > 0 && (t - kT0) * 1e-6 > t_land + 2.0);
        if (n_acc == 4)                          // the flight filter's ticks, 250 Hz
        {
            ShadowImu s{};
            s.time_us = static_cast<uint32_t>(t);
            for (int i = 0; i < 3; ++i) { s.acc[i] = float(acc_f[i] / 4); s.gyro[i] = float(acc_w[i] / 4); acc_f[i] = acc_w[i] = 0; }
            n_acc = 0;
            s.flags = static_cast<uint8_t>((!in_flight || apogee ? gnss_raw::kShadowLevel : 0)
                                           | (in_flight ? gnss_raw::kShadowInFlight : 0)
                                           | (landed ? gnss_raw::kShadowLanded : 0));
            if ((t - kT0) % 20000 == 0)          // barometer and magnetometer at 50 Hz
            {
                sh.onBaro(gnss_raw::ShadowBaro{static_cast<uint32_t>(t), float(sim.alt)});
                gnss_raw::ShadowMag m{};
                m.time_us = static_cast<uint32_t>(t);
                sim.mag(m.mag);
                m.flags = gnss_raw::kShadowMagSim;   // the sim's field: the truth's
                sh.onMag(m);
            }
            if (!in_flight && (t - kT0) % 1000000 == 0)
            {
                seed.time_us = static_cast<uint32_t>(t);
                seed.on_pad = launched ? 0 : 1;
                sh.onSeed(seed);
            }
            sh.onImu(s, t);
            if (std::getenv("SIM_TRACE") && sh.running() && (t - kT0) % 500000 == 0)
            {
                const float* q = sh.filter().quat();
                const float* v = sh.filter().velNed();
                const double nose_d = 2 * (q[1] * q[3] - q[0] * q[2]);
                const double nose_e = 2 * (q[1] * q[2] + q[0] * q[3]);
                const double rz_e = 2 * (q[2] * q[3] - q[0] * q[1]);       // body FRD z in NED, east part
                std::printf("t %6.2f ph %d sim pitch %6.1f filt pitch %6.1f nose_e %+.3f z_e %+.3f v %+6.2f %+6.2f %+6.2f "
                            "ab %+.3f %+.3f %+.3f wb %+.4f %+.4f %+.4f\n",
                            (t - kT0) * 1e-6, sim.phase, sim.pitch * 180 / kPi, std::asin(-nose_d) * 180 / kPi, nose_e, rz_e,
                            v[0], v[1], v[2], sh.filter().accelBias()[0], sh.filter().accelBias()[1],
                            sh.filter().accelBias()[2], sh.filter().gyroBias()[0], sh.filter().gyroBias()[1],
                            sh.filter().gyroBias()[2]);
            }
            if (sh.running() && launched)
            {
                const double h_err = (sh.filter().lla()[2] - h0) - sim.alt;
                const double dn = (sh.filter().lla()[0] - seed.lla[0]) * 6.371e6;
                const double de = (sh.filter().lla()[1] - seed.lla[1]) * 6.371e6 * std::cos(seed.lla[0]);
                max_h_err = std::max(max_h_err, std::fabs(h_err));
                max_horiz = std::max(max_horiz, std::hypot(dn, de));
            }
        }
    }
    sc.running = sh.running();
    sc.t_land = t_land;
    sc.mag_fused = sh.stats().mag_fused;
    sc.mag_refused = sh.stats().mag_uncal + sh.stats().mag_suspect + sh.stats().mag_dip;
    sc.max_h_err = max_h_err;
    sc.max_horiz = max_horiz;
    for (int i = 0; i < 3; ++i)
        sc.v_end[i] = sh.filter().velNed()[i];
    std::printf("sim flight (gyro bias %.2f dps): landed %.1f s; max height error %.1f m, max horizontal %.1f m; "
                "baro fused %u (held at speed %u), levelled %u (held %u), mag %u\n",
                gyro_bias_dps, t_land, max_h_err, max_horiz, sh.stats().baro_fused, sh.stats().baro_held,
                sh.stats().levels, sh.stats().levels_held, sh.stats().mag_fused);
    return sc;
}

}  // namespace

TEST(RawGnssShadow, TheNavigationFilterFliesTheFirmwaresSim)
{
    const SimScore sc = flyFirmwareSim(0.0);
    ASSERT_TRUE(sc.running);
    ASSERT_GT(sc.t_land, 0.0);
    EXPECT_LT(sc.max_h_err, 5.0);
    EXPECT_LT(sc.max_horiz, 5.0);
    for (int i = 0; i < 3; ++i)
        EXPECT_NEAR(sc.v_end[i], 0.0f, 0.3f);
    // the sim's field passes every magnetometer gate, on the pad and landed (#1590)
    EXPECT_GT(sc.mag_fused, 100u);
    EXPECT_EQ(sc.mag_refused, 0u);
}

TEST(RawGnssShadow, UnderAChuteWithNoSatellitesLevellingHoldsAGyroBias)
{
    // Half a degree a second on every axis -- a sim's synthetic counts less
    // the board's stored gyro calibration did that on the Beetle, and put the
    // navigation filter 1.5 km east in 40 s with nothing to level on
    const SimScore sc = flyFirmwareSim(0.4);
    ASSERT_TRUE(sc.running);
    EXPECT_LT(sc.max_h_err, 10.0);
    EXPECT_LT(sc.max_horiz, 150.0);
    for (int i = 0; i < 3; ++i)
        EXPECT_NEAR(sc.v_end[i], 0.0f, 0.5f);
}

// ------------------------------------------- the pad context (PAD_CONTEXT_MSG)

namespace
{

// A broadcast ephemeris payload for msg and sat, len bytes, filled with fill.
std::vector<uint8_t> ephPayload(uint16_t msg, uint8_t sat, size_t len = 61, uint8_t fill = 0x5A)
{
    std::vector<uint8_t> p(len, fill);
    p[0] = static_cast<uint8_t>(msg >> 4);
    p[1] = static_cast<uint8_t>(((msg & 0x0F) << 4) | (sat >> 2));
    p[2] = static_cast<uint8_t>(((sat & 0x03) << 6) | (fill & 0x3F));
    return p;
}

// The message and satellite of a framed ephemeris (6-bit satellite IDs).
std::pair<uint16_t, uint8_t> ephKey(const uint8_t* frame)
{
    const uint16_t msg = static_cast<uint16_t>((frame[3] << 4) | (frame[4] >> 4));
    return {msg, static_cast<uint8_t>(((frame[4] & 0x0F) << 2) | (frame[5] >> 6))};
}

struct PadContextRec
{
    PadContextHeader h;
    std::vector<uint8_t> body;
};

// Every record the shadow writes at now_us, until it has none.
std::vector<PadContextRec> drainPadContext(RawGnssShadow& sh, uint32_t now_us)
{
    std::vector<PadContextRec> out;
    uint8_t buf[MAX_PAYLOAD];
    size_t len = 0;
    while (sh.takePadContext(buf, sizeof(buf), len, now_us))
    {
        PadContextRec r;
        EXPECT_GE(len, sizeof(PadContextHeader));
        EXPECT_LE(len, sizeof(buf));
        std::memcpy(&r.h, buf, sizeof(r.h));
        r.body.assign(buf + sizeof(r.h), buf + len);
        out.push_back(r);
        if (out.size() > 200)
            break;
    }
    return out;
}

}  // namespace

TEST(EphemerisFrames, EachComesBackAsTheFrameTheReceiverSent)
{
    // The Beetle's own ephemerides (GPS, Galileo, BeiDou): framed again they
    // are the receiver's bytes, and the flight parser takes every one.
    gnss_raw::EphemerisFrames ef;
    for (int i = 0; i < kGoldenRmEphN; ++i)
        ASSERT_TRUE(ef.add(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len)));
    ASSERT_EQ(ef.count(), kGoldenRmEphN);
    lc86::Lc86Parser parser;
    int rtcm = 0, bad = 0;
    for (int i = 0; i < kGoldenRmEphN; ++i)
    {
        uint8_t out[PCX_EPH_MAX_FRAME];
        const size_t n = ef.frame(i, out, sizeof(out));
        const std::vector<uint8_t> want = frame(kGoldenRmEph[i]);
        ASSERT_EQ(n, want.size());
        EXPECT_TRUE(std::equal(want.begin(), want.end(), out)) << "ephemeris " << i;
        EXPECT_EQ(gnss_raw::EphemerisFrames::crc24q(out, n - 3), rtcm3::crc24q(out, n - 3));
        for (size_t k = 0; k < n; ++k)
        {
            const lc86::Event e = parser.feed(out[k]);
            rtcm += e == lc86::Event::RTCM;
            bad += e == lc86::Event::BAD;
        }
        EXPECT_EQ(ef.frame(i, out, n - 1), 0u);     // one byte short: nothing
    }
    EXPECT_EQ(rtcm, kGoldenRmEphN);
    EXPECT_EQ(bad, 0);
    EXPECT_EQ(parser.rtcmEphFrames(), static_cast<uint32_t>(kGoldenRmEphN));
}

TEST(EphemerisFrames, ABeidouEphemerissRatesAreKeptBesideItBySatellite)
{
    // The gnss-sdr-dev board's 4001 sub-type 9 (12 bits of number, 4 of sub-type, then the PRN's 6): each
    // satellite's latest, apart from its 1042 and from the next satellite's.
    auto rates = [](uint8_t prn, uint8_t fill) {
        std::vector<uint8_t> p(14, fill);
        p[0] = 0xFA;                                   // 4001 = 0xFA1
        p[1] = 0x19;                                   //   ... sub-type 9
        p[2] = static_cast<uint8_t>((prn << 2) | (fill & 0x03));
        return p;
    };
    gnss_raw::EphemerisFrames ef;
    uint8_t out[PCX_EPH_MAX_FRAME];
    auto e27 = ephPayload(1042, 27, 64);
    const auto r27 = rates(27, 0x11), r27b = rates(27, 0x22), r28 = rates(28, 0x33), r43 = rates(43, 0x44);
    ASSERT_TRUE(ef.add(e27.data(), e27.size()));
    ASSERT_TRUE(ef.add(r27.data(), r27.size()));
    ASSERT_TRUE(ef.add(r28.data(), r28.size()));
    ASSERT_TRUE(ef.add(r43.data(), r43.size()));       // (27 and 43 share the PRN's low 4 bits)
    EXPECT_EQ(ef.count(), 4);
    ASSERT_TRUE(ef.add(r27b.data(), r27b.size()));     // C27's again: in its place
    ASSERT_EQ(ef.count(), 4);
    ASSERT_EQ(ef.frame(0, out, sizeof(out)), 70u);     // the 1042 still there
    ASSERT_EQ(ef.frame(1, out, sizeof(out)), 20u);
    EXPECT_TRUE(std::equal(r27b.begin(), r27b.end(), out + 3));
    ASSERT_EQ(ef.frame(2, out, sizeof(out)), 20u);
    EXPECT_TRUE(std::equal(r28.begin(), r28.end(), out + 3));
    EXPECT_EQ(gnss_raw::EphemerisFrames::crc24q(out, 17), rtcm3::crc24q(out, 17));
}

TEST(EphemerisFrames, KeepsEachSatellitesLatestAndDropsTheOldestWhenFull)
{
    gnss_raw::EphemerisFrames ef;
    uint8_t out[PCX_EPH_MAX_FRAME];
    // a new one for a satellite replaces its last
    auto a = ephPayload(1019, 5, 61, 0x11), b = ephPayload(1019, 5, 61, 0x22);
    ASSERT_TRUE(ef.add(a.data(), a.size()));
    ASSERT_TRUE(ef.add(b.data(), b.size()));
    ASSERT_EQ(ef.count(), 1);
    ASSERT_EQ(ef.frame(0, out, sizeof(out)), 67u);
    EXPECT_EQ(out[3 + 10], 0x22);
    // the same satellite in another message is another
    auto c = ephPayload(1046, 5, 63);
    ASSERT_TRUE(ef.add(c.data(), c.size()));
    EXPECT_EQ(ef.count(), 2);
    // full: the one added longest ago goes, not the one refreshed
    for (uint8_t sat = 6; ef.count() < gnss_raw::EphemerisFrames::kMax; ++sat)
    {
        auto p = ephPayload(1019, sat);
        ASSERT_TRUE(ef.add(p.data(), p.size()));
    }
    ASSERT_TRUE(ef.add(b.data(), b.size()));           // 1019 sat 5 again: now the newest
    auto d = ephPayload(1042, 1, 64);
    ASSERT_TRUE(ef.add(d.data(), d.size()));
    EXPECT_EQ(ef.count(), gnss_raw::EphemerisFrames::kMax);
    bool has_1019_5 = false, has_1046_5 = false, has_1042_1 = false;
    for (int i = 0; i < ef.count(); ++i)
    {
        ASSERT_GT(ef.frame(i, out, sizeof(out)), 0u);
        const auto k = ephKey(out);
        has_1019_5 |= k == std::make_pair<uint16_t, uint8_t>(1019, 5);
        has_1046_5 |= k == std::make_pair<uint16_t, uint8_t>(1046, 5);
        has_1042_1 |= k == std::make_pair<uint16_t, uint8_t>(1042, 1);
    }
    EXPECT_TRUE(has_1019_5);
    EXPECT_FALSE(has_1046_5);                          // the oldest
    EXPECT_TRUE(has_1042_1);
    // too short or too long to be one: refused
    EXPECT_FALSE(ef.add(a.data(), 2));
    auto big = ephPayload(1042, 2, gnss_raw::EphemerisFrames::kMaxPayload + 1);
    EXPECT_FALSE(ef.add(big.data(), big.size()));
    EXPECT_FALSE(ef.add(nullptr, 61));
}

TEST(RawGnssShadow, WritesThePadContextOnceFromSixSecondsAfterLaunch)
{
    // The Beetle's ephemerides and two epochs on a surveyed pad with a
    // broadcast ionosphere; then the launch. Everything the filter had at the
    // launch tick comes back, as it was, from 6 s later: its state, its
    // covariance in four parts, the pad survey, then each ephemeris framed.
    // (The survey takes each satellite at once here: two epochs are all the
    // fixture has.)
    RawGnssShadow::Config cfg = primaryCfg();
    cfg.survey.settle_s = 0.0;
    cfg.survey.min_span_s = 0.0;
    RawGnssShadow sh(cfg);
    for (int i = 0; i < kGoldenRmEphN; ++i)
        sh.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
    sh.setIono(goldenIono(kGoldenDay));
    auto epochs = goldenEpochs();
    ShadowSeed seed = goldenSeed(kT0, true);
    seed.declination_rad = 0.15f;
    seed.field_ut = 48.0f;
    seed.have_declination = 1;
    sh.onSeed(seed);
    for (size_t k = 0; k < epochs.size(); ++k)
        runGolden(sh, epochs, k);
    ASSERT_TRUE(sh.running());
    const int64_t t_edge = epochs.back().mcu_us + 205000;
    feedStill(sh, epochs.back().mcu_us + 205000, t_edge);
    uint8_t buf[MAX_PAYLOAD];
    size_t len = 0;
    EXPECT_FALSE(sh.takePadContext(buf, sizeof(buf), len, static_cast<uint32_t>(t_edge + 10000000)));
    EXPECT_EQ(sh.stats().pad_contexts, 0u);

    // the filter as it is at the launch tick, before the tick steps it
    const auto& f = sh.filter();
    const double lla[3] = {f.lla()[0], f.lla()[1], f.lla()[2]};
    const double f_time = f.time();
    EXPECT_EQ(sh.epochInState().stage, PCE_NONE);   // its epochs all closed: none part-way
    float q[4];
    for (int i = 0; i < 4; ++i)
        q[i] = f.quat()[i];
    std::vector<float> tri;
    for (int i = 0; i < PCX_COV_N; ++i)
        for (int j = i; j < PCX_COV_N; ++j)
            tri.push_back(f.P(i, j));
    std::vector<PadSurveyEntry> corrections;
    for (int sys = 0; sys <= 2; ++sys)
        for (int prn = 1; prn < 64; ++prn)
        {
            double c = 0.0;
            if (sh.survey().correction(sys, prn, c))
                corrections.push_back({static_cast<uint8_t>(sys), static_cast<uint8_t>(prn), static_cast<float>(c)});
        }
    ASSERT_GE(corrections.size(), 8u);
    const uint8_t tracked = sh.survey().summary().tracked;

    int64_t t = feedFlight(sh, t_edge, 2.0, 20.0f, gnss_raw::kShadowInFlight, false);
    EXPECT_EQ(sh.stats().pad_contexts, 1u);
    // an ephemeris for a new satellite in flight is in the flight's own log:
    // not one of these
    const auto late = ephPayload(1019, 31);
    sh.onEphemeris(late.data(), late.size());
    // nothing until 6 s after the launch tick
    EXPECT_FALSE(sh.takePadContext(buf, sizeof(buf), len, static_cast<uint32_t>(t_edge + 5999000)));
    t = feedFlight(sh, t, 4.5, 0.0f, gnss_raw::kShadowInFlight, false);
    const uint32_t now = static_cast<uint32_t>(t);
    // a buffer too small for the next record takes nothing from it
    EXPECT_FALSE(sh.takePadContext(buf, sizeof(PadContextHeader) + 10, len, now));

    const std::vector<PadContextRec> recs = drainPadContext(sh, now);
    ASSERT_EQ(recs.size(), 1u + 4u + 1u + static_cast<size_t>(kGoldenRmEphN));
    for (const auto& r : recs)
        EXPECT_EQ(r.h.time_us, now);
    // the state
    ASSERT_EQ(recs[0].h.kind, PCX_NAV);
    EXPECT_EQ(recs[0].h.parts, 1);
    ASSERT_EQ(recs[0].body.size(), sizeof(PadContextNav));
    PadContextNav nav;
    std::memcpy(&nav, recs[0].body.data(), sizeof(nav));
    EXPECT_EQ(nav.filter_time_us, static_cast<uint32_t>(t_edge));
    for (int i = 0; i < 3; ++i)
        EXPECT_EQ(nav.lla[i], lla[i]);
    for (int i = 0; i < 4; ++i)
        EXPECT_EQ(nav.quat[i], q[i]);
    EXPECT_EQ(nav.flags, PCN_RUNNING | PCN_CLOCK | PCN_IONO | PCN_DECLINATION | PCN_PRIMARY);
    // #1626 K6: no epoch part-way; the state at the filter's last step, 10 ms before the launch tick (the
    // tick between did not step: min_step_s 0.01 on 5 ms ticks), which is the filter's own time (its sum of
    // steps, to its float rounding; both on the log's 32-bit clock)
    EXPECT_EQ(nav.epoch_stage, PCE_NONE);
    EXPECT_EQ(nav.epoch_tow_ms, 0u);
    EXPECT_EQ(nav.epoch_meas, 0);
    EXPECT_EQ(nav.epoch_fused, 0);
    EXPECT_EQ(nav.state_time_us, static_cast<uint32_t>(t_edge - 10000));
    const int64_t f_us = std::llround(f_time * 1.0e6);
    EXPECT_LE(std::abs(static_cast<int32_t>(static_cast<uint32_t>(f_us) - nav.state_time_us)), 50);
    EXPECT_EQ(nav.iono_gps_day, kGoldenDay);
    EXPECT_EQ(nav.iono[0], 14);
    EXPECT_EQ(nav.iono[7], -5);
    EXPECT_EQ(nav.iono_source, sh.ionoSource());
    EXPECT_FLOAT_EQ(nav.declination_rad, 0.15f);
    EXPECT_FLOAT_EQ(nav.field_ut, 48.0f);
    // the covariance's triangle, in four parts
    std::vector<float> got;
    for (int p = 0; p < 4; ++p)
    {
        const PadContextRec& r = recs[1 + p];
        ASSERT_EQ(r.h.kind, PCX_COV);
        EXPECT_EQ(r.h.part, p);
        EXPECT_EQ(r.h.parts, 4);
        PadContextCov c{};
        ASSERT_LE(r.body.size(), sizeof(c));
        std::memcpy(&c, r.body.data(), r.body.size());
        EXPECT_EQ(c.first, p * PCX_COV_PER_PART);
        EXPECT_EQ(c.n, p < 3 ? 48 : 46);
        EXPECT_EQ(r.body.size(), padContextCovWireSize(c.n));
        for (int k = 0; k < c.n; ++k)
            got.push_back(c.p[k]);
    }
    EXPECT_EQ(got, tri);
    // the pad survey
    ASSERT_EQ(recs[5].h.kind, PCX_SURVEY);
    EXPECT_EQ(recs[5].h.parts, 1);
    PadContextSurvey sv{};
    ASSERT_LE(recs[5].body.size(), sizeof(sv));
    std::memcpy(&sv, recs[5].body.data(), recs[5].body.size());
    EXPECT_EQ(sv.tracked, tracked);
    EXPECT_EQ(recs[5].body.size(), padContextSurveyWireSize(sv.n));
    ASSERT_EQ(sv.n, corrections.size());
    for (size_t i = 0; i < corrections.size(); ++i)
    {
        EXPECT_EQ(sv.e[i].sys, corrections[i].sys);
        EXPECT_EQ(sv.e[i].prn, corrections[i].prn);
        EXPECT_EQ(sv.e[i].corr_m, corrections[i].corr_m);
    }
    // each ephemeris, as the receiver framed it
    for (int i = 0; i < kGoldenRmEphN; ++i)
    {
        const PadContextRec& r = recs[6 + i];
        ASSERT_EQ(r.h.kind, PCX_EPH);
        EXPECT_EQ(r.h.part, i);
        EXPECT_EQ(r.h.parts, kGoldenRmEphN);
        EXPECT_EQ(r.body, frame(kGoldenRmEph[i]));
    }
    // and once: nothing more this flight
    t = feedFlight(sh, t, 1.0, 0.0f, gnss_raw::kShadowInFlight, false);
    EXPECT_FALSE(sh.takePadContext(buf, sizeof(buf), len, static_cast<uint32_t>(t)));
    EXPECT_EQ(sh.stats().pad_contexts, 1u);
    // a flight after this one, back on the ground, is another
    t = feedFlight(sh, t, 1.0, 0.0f, gnss_raw::kShadowLevel, false);
    t = feedFlight(sh, t, 1.0, 20.0f, gnss_raw::kShadowInFlight, false);
    EXPECT_EQ(sh.stats().pad_contexts, 2u);
    EXPECT_FALSE(drainPadContext(sh, static_cast<uint32_t>(t + 6000000)).empty());
}

namespace
{

// #1626 K6: the navigation filter working the golden epochs a slice a step
// (each unit of the work 1 ms on the fake clock: about 3 a slice), the first
// one closed on the pad and the second just handed over, 20 ms late.
std::unique_ptr<RawGnssShadow> slicedGoldenToSecondEpoch(std::vector<TimedRawEpoch>& epochs)
{
    RawGnssShadow::Config cfg = goldenStill();
    cfg.primary = true;
    cfg.min_step_s = 0.01;
    cfg.epoch_slice_us = 2500.0;
    std::unique_ptr<RawGnssShadow> shp(new RawGnssShadow(cfg));
    RawGnssShadow& sh = *shp;
    g_fake_us = 0;
    sh.setClock(fakeClock);
    for (int i = 0; i < kGoldenRmEphN; ++i)
        sh.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
    sh.onSeed(goldenSeed(kT0, false));
    feedStill(sh, kT0, kT0 + 1000000);
    if (!sh.running())
        return nullptr;
    int64_t t = kT0 + 1000000;
    feedStill(sh, t, epochs[0].mcu_us + 20000);
    t = epochs[0].mcu_us + 20000;
    sh.onEpoch(epochs[0]);
    while (sh.stats().epochs_applied == 0 && t < epochs[0].mcu_us + 400000)
    {
        feedStill(sh, t, t + 5000);
        t += 5000;
    }
    if (sh.stats().epochs_applied != 1 || sh.epochInState().stage != PCE_NONE)
        return nullptr;
    feedStill(sh, t, epochs[1].mcu_us + 20000);
    sh.onEpoch(epochs[1]);
    return shp;
}

}  // namespace

TEST(RawGnssShadow, AnEpochIsInTheStateFromItsClockOnInOrder)
{
    // #1626 K6: worked a slice a step, the second golden epoch is in the
    // state from its clock step on, its measurements one at a time, and none
    // of it is "part-way" once it closes.
    std::vector<TimedRawEpoch> epochs = goldenEpochs();
    ASSERT_EQ(epochs.size(), 2u);
    std::unique_ptr<RawGnssShadow> shp = slicedGoldenToSecondEpoch(epochs);
    ASSERT_TRUE(shp);
    RawGnssShadow& sh = *shp;
    EXPECT_EQ(sh.epochInState().stage, PCE_NONE);   // handed over, not yet at its clock
    uint8_t stage = PCE_NONE, fused = 0;
    int fusing_ticks = 0;
    for (int64_t t = epochs[1].mcu_us + 20000; sh.stats().epochs_applied == 1 && t < epochs[1].mcu_us + 400000;
         t += 5000)
    {
        sh.onImu(still(t), t);
        const RawGnssShadow::EpochInState e = sh.epochInState();
        if (e.stage == PCE_NONE)
            continue;                     // before its clock, or closed (below)
        EXPECT_GE(e.stage, stage) << "back a stage at " << t;
        EXPECT_GE(e.fused, fused) << "fewer in at " << t;
        EXPECT_LE(e.fused, e.meas);
        EXPECT_EQ(e.tow_ms, static_cast<uint32_t>(std::llround(epochs[1].epoch.tow_s * 1000.0)));
        EXPECT_NE(e.stage, PCE_CARRIER);  // no carrier rates fused (the flight images' mode)
        if (e.stage == PCE_FUSING)
            fusing_ticks++;
        if (e.stage == PCE_CLOSING)
            EXPECT_EQ(e.fused, e.meas);   // all of it in, the close still to run
        stage = e.stage;
        fused = e.fused;
    }
    EXPECT_EQ(sh.stats().epochs_applied, 2u);
    EXPECT_GE(fusing_ticks, 3) << "its measurements went in over several steps";
    EXPECT_EQ(sh.epochInState().stage, PCE_NONE);
    EXPECT_EQ(sh.epochInState().fused, 0);
}

TEST(RawGnssShadow, ThePadContextSaysHowFarThroughAnEpochItsStateWas)
{
    // #1626 K6: the navigation filter works an epoch a slice a step, so the
    // launch tick can find its state with the epoch's clock step and some of
    // its measurements in, the rest still to come. The record says so: the
    // epoch, its measurements, how many were in, and the instant the state
    // was at (its last step, before the tick). A replay that started from it
    // and fused the whole epoch again would count those twice.
    std::vector<TimedRawEpoch> epochs = goldenEpochs();
    ASSERT_EQ(epochs.size(), 2u);
    std::unique_ptr<RawGnssShadow> shp = slicedGoldenToSecondEpoch(epochs);
    ASSERT_TRUE(shp);
    RawGnssShadow& sh = *shp;
    int64_t t = epochs[1].mcu_us + 20000;
    // a tick at a time until its measurements are part-way in
    int64_t last_step = -1;
    RawGnssShadow::EpochInState mid;
    for (; t < epochs[1].mcu_us + 400000; t += 5000)
    {
        const uint32_t steps = sh.stats().step_n;
        sh.onImu(still(t), t);
        if (sh.stats().step_n != steps)
            last_step = t;
        mid = sh.epochInState();
        if (mid.stage == PCE_FUSING && mid.fused > 0 && mid.fused < mid.meas)
            break;
    }
    ASSERT_EQ(mid.stage, PCE_FUSING) << "never caught part-way";
    ASSERT_EQ(sh.stats().epochs_applied, 1u);
    ASSERT_GE(last_step, epochs[1].mcu_us);

    // the next tick is the launch tick: the record takes the state before
    // that tick's own step
    t += 5000;
    const uint32_t launch = static_cast<uint32_t>(t);
    const double clk_at = sh.filter().clockBias();
    const double lla_at = sh.filter().lla()[0];
    feedFlight(sh, t, 6.5, 0.0f, gnss_raw::kShadowInFlight, false);
    EXPECT_EQ(sh.stats().pad_contexts, 1u);
    EXPECT_EQ(sh.stats().epochs_applied, 2u) << "the epoch closed in flight";
    const std::vector<PadContextRec> recs = drainPadContext(sh, static_cast<uint32_t>(t + 6500000));
    ASSERT_FALSE(recs.empty());
    ASSERT_EQ(recs[0].h.kind, PCX_NAV);
    ASSERT_EQ(recs[0].body.size(), sizeof(PadContextNav));
    PadContextNav nav;
    std::memcpy(&nav, recs[0].body.data(), sizeof(nav));
    EXPECT_EQ(nav.filter_time_us, launch);
    EXPECT_EQ(nav.state_time_us, static_cast<uint32_t>(last_step));
    EXPECT_GT(launch - nav.state_time_us, 0u);
    EXPECT_LE(launch - nav.state_time_us, 10000u);   // a step (min_step_s) at most before the tick
    EXPECT_TRUE(nav.flags & PCN_MID_EPOCH);
    EXPECT_EQ(nav.epoch_stage, PCE_FUSING);
    EXPECT_EQ(nav.epoch_tow_ms, static_cast<uint32_t>(std::llround(epochs[1].epoch.tow_s * 1000.0)));
    EXPECT_EQ(nav.epoch_meas, mid.meas);
    EXPECT_EQ(nav.epoch_fused, mid.fused);
    EXPECT_GT(nav.epoch_fused, 0);
    EXPECT_LT(nav.epoch_fused, nav.epoch_meas);
    EXPECT_GE(nav.epoch_meas, kGoldenRmMeasN - 1);
    // the state is the one that held them: its clock and position as the tick found them
    EXPECT_EQ(nav.clk_bias_m, clk_at);
    EXPECT_EQ(nav.lla[0], lla_at);
}

TEST(RawGnssShadow, ARestoredFlightWritesNoPadContext)
{
    // Rebooted in the air: it never saw the pad, so it has none to write.
    RawGnssShadow sh(primaryCfg());
    ShadowSeed seed = padSeed(kT0);
    seed.on_pad = 0;
    seed.restore = 1;
    sh.onSeed(seed);
    const int64_t t = feedFlight(sh, kT0, 8.0, 0.0f, gnss_raw::kShadowInFlight, false);
    ASSERT_TRUE(sh.running());
    EXPECT_EQ(sh.stats().pad_contexts, 0u);
    EXPECT_TRUE(drainPadContext(sh, static_cast<uint32_t>(t)).empty());
}

// ------------------------------------------- the GNSS task's stage (#1626)

namespace
{

// The GNSS task, as main.cpp plays it beside the filter's: each epoch seen by
// the stage and built from the filter's published state, then handed to the
// filter built; the satellites the filter found jumped go back to the stage
// first, and its counts come with each epoch.
void offerBuilt(RawGnssShadow& sh, gnss_raw::RawGnssMeasStage& stage, const TimedRawEpoch& e,
                gnss_raw::BuiltEpoch& built)
{
    gnss_raw::ShadowRelock r;
    while (sh.takeRelock(r))
        stage.markRelock(r.sys, r.prn, r.tow_s);
    gnss_raw::ShadowNav nav;
    sh.navState(nav);
    if (stage.offer(e, nav, built))
        sh.onBuilt(built);
    sh.onMeasStats(stage.stats());
}

// runGolden, the epoch built in the GNSS task.
void runGoldenBuilt(RawGnssShadow& sh, gnss_raw::RawGnssMeasStage& stage, std::vector<TimedRawEpoch>& epochs,
                    size_t k, gnss_raw::BuiltEpoch& built)
{
    const int64_t te = epochs[k].mcu_us;
    feedStill(sh, te - 1000000 + 5000, te + 200000);
    offerBuilt(sh, stage, epochs[k], built);
    feedStill(sh, te + 200000, te + 205000);
}

gnss_raw::ShadowNav goldenNav(bool running)
{
    gnss_raw::ShadowNav nav{};
    ecef_to_geo(kGoldenRmRx, &nav.lla[0], &nav.lla[1], &nav.lla[2]);
    nav.running = running ? 1 : 0;
    return nav;
}

}  // namespace

TEST(RawGnssMeasStage, BuildsATimedEpochForARunningFilterAsTheBuilderDoes)
{
    // The GNSS task's turn for each epoch: an epoch with no MCU time yet, or
    // for a filter not running, keeps its satellites' lock ages and is not
    // built; one for a running filter is built at the filter's position --
    // what RawMeasBuilder makes of it there, with no stress on the Doppler
    // (the filter adds that), each measurement with its satellite's lock age.
    gnss_raw::RawGnssMeasStage stage;
    for (int i = 0; i < kGoldenRmEphN; ++i)
        ASSERT_TRUE(stage.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len)));
    EXPECT_GT(stage.ephemerisSatellites(), 0);
    std::vector<TimedRawEpoch> epochs = goldenEpochs();
    gnss_raw::BuiltEpoch b;
    TimedRawEpoch untimed = epochs[0];
    untimed.mcu_us = 0;
    EXPECT_FALSE(stage.offer(untimed, goldenNav(true), b));
    EXPECT_EQ(stage.stats().untimed, 1u);
    EXPECT_EQ(stage.stats().last_timed, 0);
    EXPECT_FALSE(stage.offer(epochs[0], goldenNav(false), b));
    EXPECT_EQ(stage.stats().idle, 1u);
    stage.skip(epochs[0]);                    // the handoff full: seen, not built
    EXPECT_EQ(stage.stats().dropped, 1u);
    ASSERT_TRUE(stage.offer(epochs[0], goldenNav(true), b));
    EXPECT_EQ(stage.stats().epochs, 4u);
    EXPECT_EQ(stage.stats().built, 1u);
    EXPECT_EQ(stage.stats().last_timed, 1);
    EXPECT_GT(stage.stats().tracked, 0);
    EXPECT_EQ(b.mcu_us, epochs[0].mcu_us);
    EXPECT_EQ(b.tow_s, epochs[0].epoch.tow_s);
    EXPECT_EQ(b.gps_week, kGoldenWeek);
    EXPECT_EQ(b.iono_changed, 1);             // the first epoch on the pad chooses the ionosphere
    EXPECT_EQ(b.use_broadcast, 0);            //   none brought: the pad survey's
    ASSERT_GE(b.n, 7);

    gnss_raw::RawMeasBuilder ref{gnss_raw::RawMeasBuilder::Config{}};
    ref.setIono(gps_iono_t{});
    gnss_raw::RawMeas want[gnss_raw::RawEpoch::kMaxObs];
    double r[3];
    geo_to_ecef(goldenNav(true).lla[0], goldenNav(true).lla[1], goldenNav(true).lla[2], r);
    const int n = ref.build(epochs[0].epoch, stage.ephemerides(), r, 0.0, want, gnss_raw::RawEpoch::kMaxObs);
    ASSERT_EQ(b.n, n);
    for (int i = 0; i < n; ++i)
    {
        EXPECT_EQ(b.meas[i].sys, want[i].sys);
        EXPECT_EQ(b.meas[i].prn, want[i].prn);
        EXPECT_EQ(b.meas[i].pr, want[i].pr);
        EXPECT_EQ(b.meas[i].rr, want[i].rr);
        EXPECT_EQ(b.meas[i].sat_pos[0], want[i].sat_pos[0]);
        EXPECT_EQ(b.meas[i].sigma_rr, want[i].sigma_rr);
        EXPECT_EQ(b.meas[i].sigma_pr_corr, want[i].sigma_pr_corr);
        EXPECT_EQ(b.lock_age_s[i], stage.builder().relockAge(b.meas[i].sys, b.meas[i].prn, b.tow_s));
    }
}

namespace
{

struct GoldenRun
{
    double   r_end[3] = {};
    uint32_t slices = 0;           // over both epochs
    uint32_t used_pr = 0;
    uint32_t min_steps_during = 0; // the fewest steps the filter took while an epoch was worked
};

// The golden epochs through the navigation filter, each handed over 20 ms
// late: built here or in the GNSS task, at once or a 2.5 ms slice a step.
GoldenRun runGoldenNav(bool split, bool sliced)
{
    std::vector<TimedRawEpoch> epochs = goldenEpochs();
    GoldenRun out;
    out.min_steps_during = 1000000;
    RawGnssShadow::Config cfg = goldenStill();
    cfg.primary = true;
    cfg.min_step_s = 0.01;
    cfg.epoch_slice_us = sliced ? 2500.0 : 0.0;
    cfg.external_build = split;
    RawGnssShadow sh(cfg);
    gnss_raw::RawGnssMeasStage stage(RawGnssShadow::stageConfig(cfg));
    gnss_raw::BuiltEpoch built;
    g_fake_us = 0;
    sh.setClock(fakeClock);
    for (int i = 0; i < kGoldenRmEphN; ++i)
    {
        sh.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
        stage.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
    }
    sh.onSeed(goldenSeed(kT0, false));
    int64_t t = kT0;
    feedStill(sh, t, kT0 + 1000000);
    t = kT0 + 1000000;
    EXPECT_TRUE(sh.running());
    for (size_t k = 0; k < epochs.size(); ++k)
    {
        const int64_t te = epochs[k].mcu_us;
        feedStill(sh, t, te + 20000);
        t = te + 20000;
        if (split)
            offerBuilt(sh, stage, epochs[k], built);
        else
            sh.onEpoch(epochs[k]);
        const uint32_t applied = sh.stats().epochs_applied;
        const uint32_t steps0 = sh.stats().step_n;
        while (sh.stats().epochs_applied == applied && t < te + 400000)
        {
            feedStill(sh, t, t + 5000);
            t += 5000;
        }
        EXPECT_EQ(sh.stats().epochs_applied, applied + 1) << "split " << split << ", epoch " << k;
        out.min_steps_during = std::min(out.min_steps_during, sh.stats().step_n - steps0);
        out.slices += sh.stats().epoch_slices;
        out.used_pr += static_cast<uint32_t>(sh.stats().last.used_pr);
    }
    if (split)
    {
        EXPECT_EQ(sh.stats().epochs, 2u);           // the GNSS task's counts
        EXPECT_EQ(sh.stats().epochs_stale, 0u);
        EXPECT_EQ(sh.ephemerisSatellites(), stage.ephemerisSatellites());
    }
    double v[3];
    sh.filter().receiverEcef(out.r_end, v);
    return out;
}

double dist3(const double a[3], const double b[3])
{
    return std::sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2]));
}

}  // namespace

TEST(RawGnssShadow, BuiltInAGnssTaskTheGoldenEpochsLandWhereTheyDoBuiltHere)
{
    // The navigation filter with its epochs built in the GNSS task
    // (external_build, main.cpp) fuses what the one that builds its own does.
    // At once, the same epochs fused at the same steps: the same place, the
    // build's position (the filter's published state, a tick earlier) all
    // that differs. A 2.5 ms slice a step: the split one works each epoch in
    // fewer slices -- the build is no longer among them -- stepping all the
    // while, and ends near the other (it fuses earlier, between other steps'
    // updates, as the sliced and the at-once runs differ).
    const GoldenRun here = runGoldenNav(false, false);
    const GoldenRun task = runGoldenNav(true, false);
    EXPECT_EQ(task.used_pr, here.used_pr);
    EXPECT_GE(here.used_pr, 7u + kGoldenRmMeasN - 1);
    EXPECT_LT(dist3(here.r_end, task.r_end), 1e-3);
    EXPECT_EQ(here.slices, 2u);
    EXPECT_EQ(task.slices, 2u);

    const GoldenRun here_sliced = runGoldenNav(false, true);
    const GoldenRun task_sliced = runGoldenNav(true, true);
    EXPECT_EQ(task_sliced.used_pr, here.used_pr);
    EXPECT_LT(task_sliced.slices, here_sliced.slices);
    EXPECT_GE(task_sliced.min_steps_during, 2u);   // it stepped while it fused
    EXPECT_LT(dist3(task_sliced.r_end, here.r_end), 1.0);
    EXPECT_LT(dist3(task_sliced.r_end, here_sliced.r_end), 0.2);
}

TEST(RawGnssShadow, BuiltInAGnssTaskAJumpedSatelliteGoesBackToItsStage)
{
    // TakesASatelliteWhoseCodeJumpedAsRelocked, with the epochs built in the
    // GNSS task: the satellite the filter's check finds jumped comes back to
    // that task's stage (takeRelock), which takes it as relocked for the
    // epochs after; the filter widens it at once as before.
    std::vector<TimedRawEpoch> epochs = goldenEpochs();
    RawGnssShadow::Config cfg = everyTick();
    cfg.external_build = true;
    auto run = [&](int jump_index, RawGnssShadow& sh, gnss_raw::RawGnssMeasStage& stage) {
        std::vector<TimedRawEpoch> es = goldenEpochs();
        gnss_raw::BuiltEpoch built;
        for (int i = 0; i < kGoldenRmEphN; ++i)
        {
            sh.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
            stage.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
        }
        sh.onSeed(goldenSeed(kT0, false));
        feedStill(sh, kT0, kT0 + 5000);
        runGoldenBuilt(sh, stage, es, 0, built);
        if (jump_index >= 0)
            es[1].epoch.obs[jump_index].pr_m += 40.0;
        runGoldenBuilt(sh, stage, es, 1, built);
    };
    RawGnssShadow ref(cfg);
    gnss_raw::RawGnssMeasStage ref_stage(RawGnssShadow::stageConfig(cfg));
    run(-1, ref, ref_stage);
    const int base = ref.stats().last_sats_jumped;
    gnss_raw::ShadowRelock r;
    int base_marks = 0;
    while (ref.takeRelock(r))
        base_marks++;
    EXPECT_EQ(base_marks, base);
    int target = -1;
    for (int i = 0; i < epochs[1].epoch.n && target < 0; ++i)
    {
        const gnss_raw::RawObs& o = epochs[1].epoch.obs[i];
        if (!o.has_pr || o.sys > GNSS_SYS_BDS)
            continue;
        bool in_first = false;
        for (int j = 0; j < epochs[0].epoch.n; ++j)
            in_first |= epochs[0].epoch.obs[j].sys == o.sys && epochs[0].epoch.obs[j].prn == o.prn;
        if (in_first && ref_stage.builder().relockAge(o.sys, o.prn, kGoldenRmTowB) > 0.5)
            target = i;
    }
    ASSERT_GE(target, 0);
    RawGnssShadow sh(cfg);
    gnss_raw::RawGnssMeasStage stage(RawGnssShadow::stageConfig(cfg));
    run(target, sh, stage);
    const gnss_raw::RawObs& o = epochs[1].epoch.obs[target];
    EXPECT_EQ(sh.stats().last_sats_jumped, base + 1);
    EXPECT_GT(stage.builder().relockAge(o.sys, o.prn, kGoldenRmTowB), 0.5);   // not yet told
    bool marked = false;
    while (sh.takeRelock(r))
    {
        marked |= r.sys == o.sys && r.prn == o.prn && r.tow_s == kGoldenRmTowB;
        stage.markRelock(r.sys, r.prn, r.tow_s);
    }
    EXPECT_TRUE(marked);
    EXPECT_EQ(stage.builder().relockAge(o.sys, o.prn, kGoldenRmTowB), 0.0);
    EXPECT_EQ(sh.builder().relockAge(o.sys, o.prn, kGoldenRmTowB), 0.0)
        << "the shadow's own stage builds nothing here";
}

TEST(RawGnssShadow, ABuiltEpochIsHeldAndDroppedAsARawEpochIs)
{
    // Built in the GNSS task, an epoch waits for the IMU to pass its instant
    // as a raw one does: one for a filter not running, one the IMU passed
    // more than max_epoch_age_s ago, and the oldest of three waiting are
    // dropped as stale. And each path takes only its own kind of epoch.
    RawGnssShadow::Config cfg = everyTick();
    cfg.external_build = true;
    RawGnssShadow sh(cfg);
    gnss_raw::BuiltEpoch b;                   // no satellites: a job of a check, the clock and the close
    b.mcu_us = kT0 + 100000;
    sh.onBuilt(b);
    EXPECT_EQ(sh.stats().epochs_stale, 1u);   // not running
    sh.onSeed(padSeed(kT0));
    feedStill(sh, kT0, kT0 + 50000);
    ASSERT_TRUE(sh.running());
    TimedRawEpoch raw;
    raw.mcu_us = kT0 + 60000;
    sh.onEpoch(raw);                          // a raw epoch: not this path's
    EXPECT_EQ(sh.stats().epochs, 0u);
    // the IMU is at kT0 + 45 ms: an epoch a second old is stale when taken
    b.mcu_us = kT0 + 45000 - 1000000;
    sh.onBuilt(b);
    feedStill(sh, kT0 + 50000, kT0 + 55000);
    EXPECT_EQ(sh.stats().epochs_stale, 2u);
    EXPECT_EQ(sh.stats().epochs_applied, 0u);
    // three ahead of the IMU: the oldest goes, the two after are applied
    for (int k = 0; k < 3; ++k)
    {
        b.mcu_us = kT0 + 100000 + k * 10000;
        sh.onBuilt(b);
    }
    EXPECT_EQ(sh.stats().epochs_stale, 3u);
    feedStill(sh, kT0 + 55000, kT0 + 200000);
    EXPECT_EQ(sh.stats().epochs_applied, 2u);
    EXPECT_EQ(sh.stats().last_tow_ms, 0u);

    RawGnssShadow inline_sh(everyTick());     // builds its own: takes no built epoch
    inline_sh.onSeed(padSeed(kT0));
    feedStill(inline_sh, kT0, kT0 + 50000);
    b.mcu_us = kT0 + 60000;
    inline_sh.onBuilt(b);
    feedStill(inline_sh, kT0 + 50000, kT0 + 100000);
    EXPECT_EQ(inline_sh.stats().epochs_applied, 0u);
    EXPECT_EQ(inline_sh.stats().epochs_stale, 0u);
}

TEST(RawGnssShadow, BuiltInAGnssTaskItKeepsTheEphemeridesForThePadContextOnly)
{
    // The GNSS task's stage decodes the ephemerides; the filter still takes
    // each as the receiver sent it, for the pad context, and decodes none.
    RawGnssShadow::Config cfg;
    cfg.external_build = true;
    RawGnssShadow sh(cfg);
    for (int i = 0; i < kGoldenRmEphN; ++i)
        sh.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
    EXPECT_EQ(sh.ephemerisFrames().count(), kGoldenRmEphN);
    EXPECT_EQ(sh.ephemerides().satellites(GNSS_SYS_GPS), 0);
    EXPECT_EQ(sh.ephemerisSatellites(), 0);
    gnss_raw::ShadowMeasStats ms{};
    ms.eph_sats = 9;
    ms.tracked = 12;
    ms.tracked_no_eph = 3;
    ms.iono_age_known = 1;
    ms.iono_age_days = -45;
    sh.onMeasStats(ms);
    EXPECT_EQ(sh.ephemerisSatellites(), 9);
    EXPECT_EQ(sh.stats().tracked_no_eph, 3);
    int age = 0;
    EXPECT_TRUE(sh.ionoAgeDays(age));
    EXPECT_EQ(age, -45);
    gnss_raw::ShadowPadStatus ps;
    sh.padStatus(ps);
    EXPECT_EQ(ps.tracked, 12);
    EXPECT_EQ(ps.no_eph, 3);
    EXPECT_EQ(ps.iono_from_rx, 0);   // no set yet
}

TEST(RawGnssShadow, ThePadStatusSaysWhoseIonosphereIsInUse)
{
    // The GNSS task hands the filter the set its rule chose, marked with its
    // source: the 0xD0 names the stored (app) set's day, so once the
    // receiver's own wins the app must not pair that day with this set's age
    // (PCS_IONO_RX).
    RawGnssShadow::Config cfg;
    cfg.external_build = true;
    RawGnssShadow sh(cfg);
    gnss_raw::ShadowPadStatus ps;
    gnss_raw::ShadowIono app = goldenIono(kGoldenDay - 43);
    sh.setIono(app);
    sh.padStatus(ps);
    EXPECT_EQ(ps.iono_from_rx, 0);
    gnss_raw::ShadowIono rx = goldenIono(kGoldenDay);
    rx.raw[0] = 15;
    rx.from_rx = 1;
    sh.setIono(rx);
    sh.padStatus(ps);
    EXPECT_EQ(ps.iono_from_rx, 1);
    sh.setIono(app);   // a later app set that wins (a newer day) clears it
    sh.padStatus(ps);
    EXPECT_EQ(ps.iono_from_rx, 0);
}

TEST(RawGnssShadow, ItsNavStateSaysWhetherItIsInFlight)
{
    // The GNSS task keeps its ionosphere through the flight on this flag.
    RawGnssShadow sh(everyTick());
    sh.onSeed(padSeed(kT0));
    feedStill(sh, kT0, kT0 + 20000);
    gnss_raw::ShadowNav nav;
    sh.navState(nav);
    EXPECT_EQ(nav.running, 1);
    EXPECT_EQ(nav.in_flight, 0);
    feedStill(sh, kT0 + 20000, kT0 + 40000, gnss_raw::kShadowLevel | gnss_raw::kShadowInFlight);
    sh.navState(nav);
    EXPECT_EQ(nav.in_flight, 1);
}

// ------------------------------------------- the heading from thrust (HeadingFit)

namespace
{

struct Mat3
{
    double m[3][3];
};

Mat3 mat3Mul(const Mat3& a, const Mat3& b)
{
    Mat3 r{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 3; ++k)
                r.m[i][j] += a.m[i][k] * b.m[k][j];
    return r;
}

void mat3Vec(const Mat3& a, const double v[3], double o[3])
{
    for (int i = 0; i < 3; ++i)
        o[i] = a.m[i][0] * v[0] + a.m[i][1] * v[1] + a.m[i][2] * v[2];
}

Mat3 rotAbout(const double axis[3], double a)
{
    const double n = std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
    const double k[3] = {axis[0] / n, axis[1] / n, axis[2] / n};
    const double K[3][3] = {{0, -k[2], k[1]}, {k[2], 0, -k[0]}, {-k[1], k[0], 0}};
    Mat3 r{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
        {
            double kk = 0.0;
            for (int l = 0; l < 3; ++l)
                kk += K[i][l] * K[l][j];
            r.m[i][j] = (i == j ? 1.0 : 0.0) + std::sin(a) * K[i][j] + (1.0 - std::cos(a)) * kk;
        }
    return r;
}

// A nose-up body leaning lean_deg toward azimuth toward_deg, rolled about
// its nose: body -> NED
Mat3 leaningBody(double lean_deg, double toward_deg, double roll_deg)
{
    const double z[3] = {0, 0, 1}, y[3] = {0, 1, 0}, up[3] = {0, 0, -1.0};
    double nose[3];
    mat3Vec(mat3Mul(rotAbout(z, toward_deg * kPi / 180.0), rotAbout(y, lean_deg * kPi / 180.0)), up, nose);
    Mat3 C{};                                    // body x up
    C.m[0][2] = 1;
    C.m[1][1] = 1;
    C.m[2][0] = -1;
    const double cx[3] = {C.m[0][0], C.m[1][0], C.m[2][0]};
    const double ax[3] = {cx[1] * nose[2] - cx[2] * nose[1], cx[2] * nose[0] - cx[0] * nose[2],
                          cx[0] * nose[1] - cx[1] * nose[0]};
    const double an = std::sqrt(ax[0] * ax[0] + ax[1] * ax[1] + ax[2] * ax[2]);
    if (an > 1e-12)
        C = mat3Mul(rotAbout(ax, std::asin(an)), C);
    return mat3Mul(rotAbout(nose, roll_deg * kPi / 180.0), C);
}

// body -> NED as a scalar-first quaternion (Quat2DCM of it is NED -> body)
void quatOf(const Mat3& Cm, float q[4])
{
    const double (&R)[3][3] = Cm.m;
    const double t = R[0][0] + R[1][1] + R[2][2];
    double w, x, y, z;
    if (t > 0.0)
    {
        w = 0.5 * std::sqrt(1.0 + t);
        x = (R[2][1] - R[1][2]) / (4 * w);
        y = (R[0][2] - R[2][0]) / (4 * w);
        z = (R[1][0] - R[0][1]) / (4 * w);
    }
    else if (R[0][0] >= R[1][1] && R[0][0] >= R[2][2])
    {
        x = 0.5 * std::sqrt(1.0 + 2 * R[0][0] - t);
        w = (R[2][1] - R[1][2]) / (4 * x);
        y = (R[0][1] + R[1][0]) / (4 * x);
        z = (R[0][2] + R[2][0]) / (4 * x);
    }
    else if (R[1][1] >= R[2][2])
    {
        y = 0.5 * std::sqrt(1.0 + 2 * R[1][1] - t);
        w = (R[0][2] - R[2][0]) / (4 * y);
        x = (R[0][1] + R[1][0]) / (4 * y);
        z = (R[1][2] + R[2][1]) / (4 * y);
    }
    else
    {
        z = 0.5 * std::sqrt(1.0 + 2 * R[2][2] - t);
        w = (R[1][0] - R[0][1]) / (4 * z);
        x = (R[0][2] + R[2][0]) / (4 * z);
        y = (R[1][2] + R[2][1]) / (4 * z);
    }
    const double sgn = w < 0 ? -1.0 : 1.0;
    q[0] = float(sgn * w);
    q[1] = float(sgn * x);
    q[2] = float(sgn * y);
    q[3] = float(sgn * z);
}

// The sky the Beetle's own ephemerides give at the pad of its rig: each
// satellite's pseudorange and range rate as the LC86G reports them, for a
// receiver whose truth the test sets. A twin of the flight's builder finds
// each satellite's transmit state, so the shadow's builder takes them back to
// that truth (its troposphere off; the night-time ionosphere it removes, a
// few metres, the clock and position absorb). The range rate is the receiver's
// rr_lag before the tag, as the LC86G's.
struct SynthSky
{
    gnss_raw::EphemerisStore store;
    gnss_raw::RawMeasBuilder builder;
    std::mt19937 rng{11};
    double clk_m = 3000.0;        // the receiver's clock, m
    double drift_mps = 0.0;
    double sigma_pr = 1.0, sigma_rr = 0.05;

    explicit SynthSky(const gnss_raw::RawMeasBuilder::Config& c) : builder(c)
    {
        for (int i = 0; i < kGoldenRmEphN; ++i)
        {
            gps_eph_t e;
            if (gnss_raw::decodeEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len),
                                          kGoldenWeek, e))
                store.add(e);
        }
    }

    // r: the receiver at the tag (ECEF), v_lag: its velocity rr_lag before (ECEF)
    gnss_raw::RawEpoch epoch(double tow, const double r[3], const double v_lag[3])
    {
        gnss_raw::RawEpoch ep;
        ep.tow_s = tow;
        for (int i = 0; i < kGoldenRmEphN; ++i)
        {
            gps_eph_t e;
            if (!gnss_raw::decodeEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len),
                                           kGoldenWeek, e))
                continue;
            gnss_raw::RawObs& o = ep.obs[ep.n++];
            o.sys = static_cast<uint8_t>(e.sys);
            o.prn = static_cast<uint8_t>(e.prn);
            o.has_pr = o.has_rate = true;
            o.cn0_dbhz = 42.0f;
            o.pr_m = 2.2e7;
            o.rate_mps = 0.0;
            o.lock_ms = 600000;
        }
        // twice: the transmit time follows the pseudorange
        gnss_raw::RawMeas m[gnss_raw::RawEpoch::kMaxObs];
        for (int it = 0; it < 3; ++it)
        {
            gnss_raw::RawEpoch probe = ep;
            const int n = builder.build(probe, store, r, 0.0, m, gnss_raw::RawEpoch::kMaxObs);
            for (int k = 0; k < n; ++k)
                for (int j = 0; j < ep.n; ++j)
                {
                    gnss_raw::RawObs& o = ep.obs[j];
                    if (o.sys != m[k].sys || o.prn != m[k].prn)
                        continue;
                    const double corr = m[k].pr - o.pr_m;            // the builder's clock, less the ionosphere
                    o.pr_m = gnss_raw::sagnacRange(m[k], r) + clk_m - corr;
                    double u[3];
                    const double still = gnss_raw::stillRangeRate(m[k], r, u);
                    const double clk_rate = m[k].rr - o.rate_mps;     // the satellite clock's rate, m/s
                    o.rate_mps = still - (u[0] * v_lag[0] + u[1] * v_lag[1] + u[2] * v_lag[2]) + drift_mps
                               - clk_rate;
                }
        }
        // the builder drops what it cannot place (below its mask): keep what it takes
        gnss_raw::RawEpoch out;
        out.tow_s = tow;
        const int n = builder.build(ep, store, r, 0.0, m, gnss_raw::RawEpoch::kMaxObs);
        std::normal_distribution<double> npr(0.0, sigma_pr), nrr(0.0, sigma_rr);
        for (int k = 0; k < n; ++k)
            for (int j = 0; j < ep.n; ++j)
                if (ep.obs[j].sys == m[k].sys && ep.obs[j].prn == m[k].prn)
                {
                    gnss_raw::RawObs o = ep.obs[j];
                    o.pr_m += npr(rng);
                    o.rate_mps += nrr(rng);
                    out.obs[out.n++] = o;
                }
        return out;
    }
};

// What a scene does to the synthetic sky's epochs (stuck_sat_guard's tests):
// from from_s on only the satellites in keep (their places in the
// epoch; empty: all of them), and each of off's off by its own rate, m/s, from
// its own time if later; with l5, each one's L5-band Doppler beside it, off as
// its L1-band one is. late: one of keep that comes into view only then, s.
struct SkyFault
{
    struct Off
    {
        int sat;
        double mps, since_s = 0.0;
    };
    double from_s = 0.0;
    std::vector<int> keep;
    std::vector<Off> off;
    bool l5 = false;
    std::vector<std::pair<int, double>> late;
    bool inView(int i, double t) const
    {
        for (const std::pair<int, double>& l : late)
            if (l.first == i && t < l.second)
                return false;
        return true;
    }
    void apply(double t, gnss_raw::RawEpoch& e) const
    {
        if (t < from_s)
            return;
        for (const Off& f : off)
            if (f.sat < e.n && t >= f.since_s)
                e.obs[f.sat].rate_mps += f.mps;
        if (!keep.empty())
        {
            gnss_raw::RawEpoch k = e;
            k.n = 0;
            for (int i : keep)
                if (i < e.n && inView(i, t))
                    k.obs[k.n++] = e.obs[i];
            e = k;
        }
        const int n = l5 ? e.n : 0;
        for (int i = 0; i < n; ++i)
        {
            e.obs[e.n] = e.obs[i];
            e.obs[e.n++].band = gnss_raw::kBandL5;      // its code times its Doppler and is not fused
        }
    }
};

struct BoostRun
{
    std::vector<HeadingFitData> recs;
    float q_true[4] = {};
    float q_end[4] = {};       // the filter's attitude at the end
    RawGnssShadow::Stats st;
    int handed_at = -1;        // the record that handed over
    float att_sigma_pad[3] = {};      // attSigmaNed (rad) at the last step before the launch edge,
    float att_sigma_launch[3] = {};   //   and just after it
    float q_launch[4] = {};    // the filter's attitude just after the launch edge,
    float q_burnout[4] = {};   //   at burnout (T+1.5 s: one epoch, T+1, fused in the boost)
    double tilt_max_deg = 0.0; // the filter's largest tilt error from the launch edge on (tiltErrDeg)
    // The heading unset (headingUnset, ShadowNav::heading) at each running step: on the pad, the steps and those
    // unset; the first instant (s from ignition) it went from unset to set; at the end; steps whose ShadowNav said
    // otherwise than headingUnset.
    int pad_steps = 0, pad_unset = 0;
    double set_at_s = -1.0;
    bool unset_at_end = false;
    int nav_mismatch = 0;
};

// The tilt between two attitudes, deg: a's turned about the vertical onto
// b's heading, then the angle between them.
double tiltErrDeg(const float a[4], const float b[4])
{
    const double hd = gnss_raw::headingBetween(a, b);
    const float qz[4] = {float(std::cos(-0.5 * hd)), 0.0f, 0.0f, float(std::sin(-0.5 * hd))};
    const float q[4] = {qz[0] * a[0] - qz[3] * a[3], qz[0] * a[1] - qz[3] * a[2], qz[0] * a[2] + qz[3] * a[1],
                        qz[0] * a[3] + qz[3] * a[0]};
    return attErrDeg(q, b);
}

// The Beetle's pad: still for 6 s, then a boost (10 g for 1.5 s) and drag to
// T+10 s on a body leaning 5 deg toward azimuth 70, rolled 25 deg; raw epochs
// once a GPS second, each delivered 0.2 s late. The navigation filter starts
// from a seed whose heading is seed_err_deg off (no magnetometer: it keeps
// it); the launch detector calls it at T+0.1 s. external: each epoch built by
// the GNSS task's stage and handed over built, as on the Beetle (#1626).
// apart, min_epochs, sure_deg: heading_handoff_apart, _min_epochs and
// _sure_deg, when not negative (else the defaults). tilt_floor_deg:
// heading_launch_tilt_sigma_deg; gate: heading_gate (no apogee call here).
// handoff_deg: heading_handoff_deg -- 10 deg, the hand-off these flights test
// (the config's default is never). No magnetometer here, so each launch is
// one with no magnetometer heading: these flights were written before such a
// launch had its own prior and hand-off (2026-10-26), so they fly the
// fallback prior and handoff_deg there too, unless tweak (applied last) says
// otherwise. apogee_at_s: the flight computer's apogee call that long after
// ignition (below 0: none). doppler_fault(ts, v): a receiver whose Dopplers
// in the epoch ts after ignition describe v (NED, m/s; the truth's lagged
// velocity coming in) instead.
BoostRun flyBoost(uint8_t mode, double seed_err_deg, double bias_y = 0.0, double bias_z = 0.0, bool external = false,
                  double apart = -1.0, int min_epochs = -1, double sure_deg = -1.0, double tilt_floor_deg = 0.0,
                  uint8_t gate = RawGnssShadow::kGateHeading, double handoff_deg = 10.0,
                  const std::function<void(RawGnssShadow::Config&)>& tweak = {}, double apogee_at_s = -1.0,
                  const std::function<void(double, double[3])>& doppler_fault = {})
{
    double lat, lon, h;
    ecef_to_geo(kGoldenRmRx, &lat, &lon, &h);
    double r0[3];
    geo_to_ecef(lat, lon, h, r0);
    const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
    auto nedToEcefVec = [&](const double n[3], double o[3]) {
        const double e[3] = {n[1], n[0], -n[2]};
        o[0] = -so * e[0] - sl * co * e[1] + cl * co * e[2];
        o[1] = co * e[0] - sl * so * e[1] + cl * so * e[2];
        o[2] = cl * e[1] + sl * e[2];
    };

    RawGnssShadow::Config cfg = primaryCfg();
    cfg.heading_mode = mode;
    if (apart >= 0.0)
        cfg.heading_handoff_apart = apart;
    if (min_epochs >= 0)
        cfg.heading_handoff_min_epochs = min_epochs;
    if (sure_deg >= 0.0)
        cfg.heading_handoff_sure_deg = sure_deg;
    cfg.heading_launch_tilt_sigma_deg = tilt_floor_deg;
    cfg.heading_gate = gate;
    cfg.heading_handoff_deg = handoff_deg;
    cfg.heading_pad_sigma_unset_deg = cfg.heading_pad_sigma_fallback_deg;
    cfg.heading_handoff_unset_deg = handoff_deg;
    cfg.meas.troposphere = false;
    cfg.external_build = external;
    if (tweak)
        tweak(cfg);
    RawGnssShadow sh(cfg);
    gnss_raw::RawGnssMeasStage stage(RawGnssShadow::stageConfig(cfg));
    gnss_raw::BuiltEpoch built;
    for (int i = 0; i < kGoldenRmEphN; ++i)
    {
        sh.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
        stage.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
    }
    SynthSky sky(cfg.meas);
    sky.drift_mps = 0.0;

    const Mat3 Ct = leaningBody(5.0, 70.0, 25.0);
    const double zax[3] = {0, 0, 1};
    BoostRun run;
    quatOf(Ct, run.q_true);
    float q_seed[4];
    quatOf(mat3Mul(rotAbout(zax, seed_err_deg * kPi / 180.0), Ct), q_seed);
    ShadowSeed seed = padSeed(kT0, lat, lon, h);
    for (int i = 0; i < 4; ++i)
        seed.quat[i] = q_seed[i];
    sh.onSeed(seed);

    const double tow0 = goldenEpochs()[0].epoch.tow_s;    // the ephemerides' day
    const double t_ign = 6.0, t_det = 6.1, t_end = 16.0, dt = 0.005, rr_lag = cfg.ekf.rr_lag_s;
    double p_ned[3] = {}, v_ned[3] = {};
    std::vector<std::pair<double, double>> hist_v;            // (t, a step's start) for the lagged velocity
    std::vector<std::array<double, 3>> vel_hist;
    int next_epoch = 1;
    std::vector<TimedRawEpoch> due;                           // built at their tag, handed over 0.2 s later
    int flight_ticks = 0;
    for (double t = dt; t <= t_end + 1e-9; t += dt)
    {
        // the truth: piecewise-constant specific force, the body's attitude fixed
        double f_b[3] = {0.0, 0.0, 0.0};
        if (t > t_ign)
            f_b[0] = t <= t_ign + 1.5 ? 100.0 : -3.0;
        double f_n[3], a_n[3];
        if (t > t_ign)
        {
            mat3Vec(Ct, f_b, f_n);
            for (int i = 0; i < 3; ++i)
                a_n[i] = f_n[i] + (i == 2 ? kG : 0.0);
        }
        else
        {
            a_n[0] = a_n[1] = a_n[2] = 0.0;
            const double up[3] = {0, 0, -kG};             // on the pad: gravity's reaction, in the body
            Mat3 CtT{};
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    CtT.m[i][j] = Ct.m[j][i];
            mat3Vec(CtT, up, f_b);
        }
        for (int i = 0; i < 3; ++i)
        {
            p_ned[i] += v_ned[i] * dt + 0.5 * a_n[i] * dt * dt;
            v_ned[i] += a_n[i] * dt;
        }
        vel_hist.push_back({v_ned[0], v_ned[1], v_ned[2]});
        ShadowImu s{};
        s.time_us = static_cast<uint32_t>(kT0 + static_cast<int64_t>(std::llround(t * 1e6)));
        s.acc[0] = float(f_b[0]);
        s.acc[1] = float(f_b[1] + bias_y);
        s.acc[2] = float(f_b[2] + bias_z);
        s.flags = t < t_ign ? gnss_raw::kShadowLevel : (t >= t_det ? gnss_raw::kShadowInFlight : 0);
        if (apogee_at_s >= 0.0 && t >= t_ign + apogee_at_s && (s.flags & gnss_raw::kShadowInFlight))
            s.flags |= gnss_raw::kShadowApogee;
        const int64_t t64 = kT0 + static_cast<int64_t>(std::llround(t * 1e6));
        const bool was_unset = sh.running() && sh.headingUnset();
        sh.onImu(s, t64);
        if (sh.running())
        {
            gnss_raw::ShadowNav nv;
            sh.navState(nv);
            const bool unset = sh.headingUnset();
            run.nav_mismatch += ((nv.heading & gnss_raw::kNavHdgUnset) != 0) != unset;
            if (!(s.flags & gnss_raw::kShadowInFlight))
            {
                run.pad_steps++;
                run.pad_unset += unset ? 1 : 0;
            }
            if (was_unset && !unset && run.set_at_s < 0.0)
                run.set_at_s = t - t_ign;
            run.unset_at_end = unset;
        }
        if (!(s.flags & gnss_raw::kShadowInFlight))
        {
            sh.filter().attSigmaNed(run.att_sigma_pad);
        }
        else if (++flight_ticks == 3)                         // a step (10 ms) into the flight
        {
            sh.filter().attSigmaNed(run.att_sigma_launch);
            for (int i = 0; i < 4; ++i)
                run.q_launch[i] = sh.filter().quat()[i];
        }
        if (std::fabs(t - (t_ign + 1.5)) < 0.5 * dt)
            for (int i = 0; i < 4; ++i)
                run.q_burnout[i] = sh.filter().quat()[i];
        if (s.flags & gnss_raw::kShadowInFlight)
            run.tilt_max_deg = std::max(run.tilt_max_deg, tiltErrDeg(sh.filter().quat(), run.q_true));
        // an epoch at each whole GPS second, built where the receiver truly is
        if (t + 1e-9 >= next_epoch)
        {
            const int lag_steps = static_cast<int>(std::lround(rr_lag / dt));
            const auto& vl = vel_hist[vel_hist.size() > static_cast<size_t>(lag_steps)
                                          ? vel_hist.size() - 1 - lag_steps : 0];
            double dr[3], r[3], vlag_e[3], vl_rx[3] = {vl[0], vl[1], vl[2]};
            if (doppler_fault)
                doppler_fault(static_cast<double>(next_epoch) - t_ign, vl_rx);
            nedToEcefVec(p_ned, dr);
            nedToEcefVec(vl_rx, vlag_e);
            for (int i = 0; i < 3; ++i)
                r[i] = r0[i] + dr[i];
            TimedRawEpoch e;
            e.epoch = sky.epoch(tow0 + next_epoch, r, vlag_e);
            e.mcu_us = t64;
            e.gps_week = kGoldenWeek;
            due.push_back(e);
            next_epoch++;
        }
        // handed over 0.2 s after its tag
        while (!due.empty() && t64 - due.front().mcu_us >= 200000)
        {
            if (external)
                offerBuilt(sh, stage, due.front(), built);
            else
                sh.onEpoch(due.front());
            due.erase(due.begin());
        }
        HeadingFitData d;
        while (sh.takeHeadingLog(d))
        {
            if (d.flags & HFT_HANDED_NOW)
                run.handed_at = static_cast<int>(run.recs.size());
            run.recs.push_back(d);
        }
    }
    for (int i = 0; i < 4; ++i)
        run.q_end[i] = sh.filter().quat()[i];
    run.st = sh.stats();
    return run;
}

}  // namespace

TEST(RawGnssShadow, TheHeadingFitObservesWithoutActing)
{
    // Observe: the fit finds the pad's 40 deg error in the boost's first
    // epochs and logs it, the filter flies on as before (cos4 keeps a
    // vertical heading where it was)
    const BoostRun run = flyBoost(RawGnssShadow::kHeadingObserve, 40.0);
    EXPECT_EQ(run.st.heading_flights, 1u);
    EXPECT_GT(run.st.heading_seeds, 100u);
    ASSERT_GE(run.recs.size(), 5u);
    EXPECT_EQ(run.st.heading_handoffs, 0u);
    EXPECT_EQ(run.handed_at, -1);
    const HeadingFitData& last = run.recs.back();
    EXPECT_TRUE(last.flags & HFT_SOLVED);
    EXPECT_FALSE(last.flags & (HFT_ACT | HFT_HANDED | HFT_HANDED_NOW));
    EXPECT_NEAR(last.psi_cdeg / 100.0, -40.0, 1.0);          // the turn back
    ASSERT_NE(last.sigma_cdeg, HFT_NO_SIGMA);
    EXPECT_LT(last.sigma_cdeg / 100.0, 3.0);
    EXPECT_NEAR(last.filt_cdeg / 100.0, 40.0, 3.0);          // the filter still 40 off
    EXPECT_LT(last.seed_ms, 120);                            // seeded at the last still step
    EXPECT_GE(last.sats, 5);
    EXPECT_NEAR(gnss_raw::headingBetween(run.q_end, run.q_true) * 180.0 / kPi, 40.0, 5.0);
}

TEST(RawGnssShadow, TheHeadingIsUnsetFromTheStartUntilTheFitHandsOneOver)
{
    // No magnetometer on this pad, the start's heading 40 deg off: the heading
    // is unset (the attitude the gnss-sdr-dev board is sent is withheld:
    // main.cpp sdrAidNoteUpdate) from the filter's first step, through the
    // launch edge, until act's fit hands its heading over in the boost, and
    // set from then on. Observe hands none over: unset to the end. The
    // navigation state says the same at every step.
    const BoostRun act = flyBoost(RawGnssShadow::kHeadingAct, 40.0);
    ASSERT_EQ(act.st.heading_handoffs, 1u);
    ASSERT_GE(act.handed_at, 0);
    EXPECT_EQ(act.st.mag_fused, 0u);
    EXPECT_GT(act.pad_steps, 100);
    EXPECT_EQ(act.pad_unset, act.pad_steps);   // from the start, every step on the pad
    EXPECT_GT(act.set_at_s, 0.0);              // set in flight, at the hand-off ...
    EXPECT_LT(act.set_at_s, 12.0);
    EXPECT_FALSE(act.unset_at_end);            // ... and kept
    EXPECT_EQ(act.nav_mismatch, 0);
    const BoostRun obs = flyBoost(RawGnssShadow::kHeadingObserve, 40.0);
    EXPECT_EQ(obs.st.heading_handoffs, 0u);
    EXPECT_EQ(obs.pad_unset, obs.pad_steps);
    EXPECT_EQ(obs.set_at_s, -1.0);
    EXPECT_TRUE(obs.unset_at_end);
    EXPECT_EQ(obs.nav_mismatch, 0);
}

TEST(RawGnssShadow, TheHeadingFitHandsItsHeadingOverOnce)
{
    // Act: the same flight, the fit's heading handed to the navigation filter
    // once it is sure -- once; the filter flies the truth's heading to the end
    // with its tilt untouched. With the accelerometer biased sideways, and
    // with the epochs built in the GNSS task, as the Beetle builds them. The
    // filter's GNSS turns 16 of the 40 deg out but its own 1-sigma stays
    // wide, so by the default rule the fit waits until it is sure to 3 deg
    // (the 9th epoch) and turns the last 24 deg.
    for (int external = 0; external < 2; ++external)
    for (double by : {0.0, 0.08})
    {
        const BoostRun run = flyBoost(RawGnssShadow::kHeadingAct, 40.0, by, -0.05, external != 0);
        SCOPED_TRACE(external ? "built in the GNSS task" : "built here");
        ASSERT_GE(run.recs.size(), 5u) << by;
        EXPECT_EQ(run.st.heading_handoffs, 1u) << by;
        ASSERT_GE(run.handed_at, 0) << by;
        const HeadingFitData& h = run.recs[run.handed_at];
        EXPECT_TRUE(h.flags & HFT_ACT);
        ASSERT_NE(h.sigma_cdeg, HFT_NO_SIGMA);
        EXPECT_LE(h.sigma_cdeg, 1000);
        EXPECT_NEAR(h.turn_cdeg, -h.filt_cdeg, 1);
        for (size_t i = run.handed_at + 1; i < run.recs.size(); ++i)
        {
            EXPECT_TRUE(run.recs[i].flags & HFT_HANDED);
            EXPECT_FALSE(run.recs[i].flags & HFT_HANDED_NOW);
        }
        for (const HeadingFitData& d : run.recs)             // thrust along the nose: one valley
            EXPECT_FALSE(d.flags & HFT_RIVAL);
        EXPECT_LE(h.sigma_cdeg, 300);
        // the whole attitude: the hand-off's heading is as good as the fit's
        // 1-sigma then, and the coast's gentle push teaches the filter little
        // after it
        EXPECT_LT(attErrDeg(run.q_end, run.q_true), 3.0) << by;
        // turned about the vertical only: the filter's tilt is the truth's
        float q_lev[4];
        const float* qe = run.q_end;
        const double hd = gnss_raw::headingBetween(qe, run.q_true);
        const float qz[4] = {float(std::cos(-0.5 * hd)), 0.0f, 0.0f, float(std::sin(-0.5 * hd))};
        q_lev[0] = qz[0] * qe[0] - qz[3] * qe[3];
        q_lev[1] = qz[0] * qe[1] - qz[3] * qe[2];
        q_lev[2] = qz[0] * qe[2] + qz[3] * qe[1];
        q_lev[3] = qz[0] * qe[3] + qz[3] * qe[0];
        EXPECT_LT(attErrDeg(q_lev, run.q_true), 2.0) << by;
    }
}

TEST(RawGnssShadow, TheHeadingFitLeavesAFilterThatIsNotLost)
{
    // heading_handoff_apart: the hand-off waits until the filter's heading is
    // further from the fit's than that many of their combined 1-sigmas (the
    // rig's r18 handed a two-epoch fit 9.8 deg off to a filter 2.5 deg off) --
    // or, with heading_handoff_sure_deg, until the fit is that sure.
    // Seeded right, the filter agrees with the fit and keeps its own heading.
    const BoostRun right = flyBoost(RawGnssShadow::kHeadingAct, 0.0, 0.0, 0.0, false, 2.0, 0, 0.0);
    ASSERT_GE(right.recs.size(), 5u);
    EXPECT_TRUE(right.recs.back().flags & HFT_SOLVED);
    EXPECT_EQ(right.st.heading_handoffs, 0u);
    EXPECT_EQ(right.handed_at, -1);
    EXPECT_LT(std::fabs(gnss_raw::headingBetween(right.q_end, right.q_true)) * 180.0 / kPi, 2.0);

    // Seeded 40 deg off, the filter's own GNSS turns it out in the boost: 0.06
    // deg at the end, nothing handed over. (What the wrong heading puts into
    // the velocity is the attitude's to answer for: the accelerometer's bias
    // may take 0.1 m/s^2 of it, p0_abias.)
    const BoostRun own = flyBoost(RawGnssShadow::kHeadingAct, 40.0, 0.0, 0.0, false, 2.0, 0, 0.0);
    EXPECT_EQ(own.st.heading_handoffs, 0u);
    EXPECT_LT(std::fabs(gnss_raw::headingBetween(own.q_end, own.q_true)) * 180.0 / kPi, 1.0);

    // The filter the hand-off is for is one that does not: here the one these
    // flights were written with, its accelerometer bias free to 0.1 g (p0_abias
    // to 2026-12-14) on a pad of 6 s, so the boost's sideways velocity error is
    // booked to the bias. Its GNSS turns it part of the way, its own 1-sigma
    // still wide (30 deg at launch): never twice their 1-sigmas apart, it
    // stalls 22 deg off. Sure to 3 deg, the fit hands over, late but whole.
    const auto bias_free = [](RawGnssShadow::Config& c) { c.ekf.p0_abias = 0.981; };
    const BoostRun stalled = flyBoost(RawGnssShadow::kHeadingAct, 40.0, 0.0, 0.0, false, 2.0, 0, 0.0, 0.0,
                                      RawGnssShadow::kGateHeading, 10.0, bias_free);
    EXPECT_EQ(stalled.st.heading_handoffs, 0u);
    EXPECT_GT(std::fabs(gnss_raw::headingBetween(stalled.q_end, stalled.q_true)) * 180.0 / kPi, 8.0);
    const BoostRun sure = flyBoost(RawGnssShadow::kHeadingAct, 40.0, 0.0, 0.0, false, 2.0, 0, 3.0, 0.0,
                                   RawGnssShadow::kGateHeading, 10.0, bias_free);
    EXPECT_EQ(sure.st.heading_handoffs, 1u);
    ASSERT_GE(sure.handed_at, 0);
    EXPECT_LE(sure.recs[sure.handed_at].sigma_cdeg, 300);
    EXPECT_GT(std::fabs(sure.recs[sure.handed_at].filt_cdeg / 100.0), 8.0);
    EXPECT_LT(attErrDeg(sure.q_end, sure.q_true), 3.0);
    // and a looser apart takes the lost filter early
    const BoostRun lost = flyBoost(RawGnssShadow::kHeadingAct, 40.0, 0.0, 0.0, false, 1.0, 0, 0.0, 0.0,
                                   RawGnssShadow::kGateHeading, 10.0, bias_free);
    EXPECT_EQ(lost.st.heading_handoffs, 1u);
    ASSERT_GE(lost.handed_at, 0);
    EXPECT_LE(lost.recs[lost.handed_at].n, 4);
    EXPECT_LT(attErrDeg(lost.q_end, lost.q_true), 3.0);

    // heading_handoff_min_epochs: held to that many epochs (unasked, the
    // third's 6 deg 1-sigma hands over)
    const BoostRun later = flyBoost(RawGnssShadow::kHeadingAct, 40.0, 0.0, 0.0, false, 0.0, 5, 0.0);
    EXPECT_EQ(later.st.heading_handoffs, 1u);
    ASSERT_GE(later.handed_at, 0);
    EXPECT_EQ(later.recs[later.handed_at].n, 5);
    EXPECT_LT(attErrDeg(later.q_end, later.q_true), 3.0);
}

namespace
{
// The firmware's own settings for a launch with no magnetometer heading
// (flyBoost pins the older ones): its prior and its hand-off
void unsetDefaults(RawGnssShadow::Config& c)
{
    const RawGnssShadow::Config d;
    c.heading_pad_sigma_unset_deg = d.heading_pad_sigma_unset_deg;
    c.heading_handoff_unset_deg = d.heading_handoff_unset_deg;
}
}  // namespace

TEST(RawGnssShadow, ALaunchWithNoMagnetometerHeadingLetsTheHeadingGoAndHandsTheFitsOver)
{
    // No magnetometer: the heading at launch is the start's guess, any
    // heading. Act lets it go to heading_pad_sigma_unset_deg (180) and arms
    // the fit's hand-off at heading_handoff_unset_deg (10), the config's own
    // hand-off (heading_handoff_deg) never. From a guess 150 or 180 deg off the
    // filter's own small-step update stalls -- the horizontal velocity
    // predicted near backwards turns the heading hardly at all (here 66-67 and
    // 176 deg off at T+10; the 2026-10-24 Goblin replayed from -150 and 180
    // stalled 63 and 17 deg off) -- and the hand-off ends each at the truth's.
    for (double err : {150.0, 180.0, -150.0})
    {
        SCOPED_TRACE(err);
        const BoostRun run = flyBoost(RawGnssShadow::kHeadingAct, err, 0.0, 0.0, false, -1.0, -1, -1.0, 0.0,
                                      RawGnssShadow::kGateHeading, -1.0, unsetDefaults);
        EXPECT_EQ(run.st.heading_unset_launches, 1u);
        EXPECT_FLOAT_EQ(run.st.heading_launch_prior_deg, 180.0f);
        EXPECT_NEAR(run.att_sigma_launch[2] * 180.0 / kPi, 180.0, 0.5);
        EXPECT_EQ(run.st.heading_handoffs, 1u);
        ASSERT_GE(run.handed_at, 0);
        EXPECT_LE(run.recs[run.handed_at].sigma_cdeg, 1000);
        EXPECT_LT(attErrDeg(run.q_end, run.q_true), 1.0);

        // the same flight with the unset hand-off off: GNSS alone
        const BoostRun alone = flyBoost(RawGnssShadow::kHeadingAct, err, 0.0, 0.0, false, -1.0, -1, -1.0, 0.0,
                                        RawGnssShadow::kGateHeading, -1.0, [](RawGnssShadow::Config& c) {
                                            unsetDefaults(c);
                                            c.heading_handoff_unset_deg = -1.0;
                                        });
        EXPECT_EQ(alone.st.heading_handoffs, 0u);
        EXPECT_GT(std::fabs(gnss_raw::headingBetween(alone.q_end, alone.q_true)) * 180.0 / kPi, 45.0);
    }
}

namespace
{
// The V10 board's change check on the GNSS board, as its flight safeguards set it
// (applyMosaicFlightSafeguards: the latch at 5 sigmas, a 1 s window that
// starts over as a step's latch lets go, any heading allowed on a launch with
// no magnetometer heading), the firmware's prior and hand-off for such a
// launch, and heading_fit_latched
std::function<void(RawGnssShadow::Config&)> sdrLatch(bool fit_latched)
{
    return [fit_latched](RawGnssShadow::Config& c) {
        unsetDefaults(c);
        c.dv_check = RawGnssShadow::kDvAct;
        c.dv_window_s = 1.0;
        c.dv_window_restart = true;
        c.dv_att_allow_deg = 10.0;
        c.dv_epoch_k = 4.0;
        c.dv_latch_k = 5.0;
        c.dv_ground = false;
        c.dv_sat_k = 5.0;
        c.dv_floor_mps = 0.03;
        c.dv_sigma_per_g = 0.1;
        c.dv_scale_allow = 0.01;
        c.dv_bias_allow_mps2 = 0.1;
        c.dv_lever_allow_m = 0.3;
        c.dv_hold_s = 1.0;
        c.dv_epoch_hold_s = 0.5;
        c.dv_deweight = false;
        c.dv_noise_tau_s = 0.0;
        c.dv_hold_all_frac = 0.5;
        c.dv_hdg_unset_deg = 180.0;
        c.heading_fit_latched = fit_latched;
    };
}

// An unset launch through that check, the whole attitude GNSS's from launch
// (RAW_HEADING_GATE 1), every Doppler from T+1 s to T+until_s as if the
// receiver climbed 15 m/s faster (until_s below 0: to the end)
BoostRun flyLatched(double err_deg, bool fit_latched, double until_s)
{
    return flyBoost(RawGnssShadow::kHeadingAct, err_deg, 0.0, 0.0, false, -1.0, -1, -1.0, 0.0,
                    RawGnssShadow::kGateFullLaunch, -1.0, sdrLatch(fit_latched), -1.0,
                    [until_s](double ts, double v[3]) {
                        if (ts > 0.999 && (until_s < 0.0 || ts < until_s + 0.001))
                            v[2] -= 15.0;
                    });
}
}  // namespace

TEST(RawGnssShadow, AnUnsetHeadingIsHandedOverUnderTheChangeChecksLatch)
{
    // The change check's latch lets go when the Dopplers agree with the
    // filter's velocity, with no heading allowance. Here the receiver's
    // Dopplers are 15 m/s off from T+1 to T+4 and right again from T+5 (on the
    // V10's 11-21 flight the GNSS board's jumped together for 0.3 s
    // mid-boost), but with the heading 180 deg off the horizontal velocity is
    // predicted backwards: the latch never lets go, and the Dopplers it holds
    // out of the update were the fit's only velocity, so the hand-off never
    // comes either. With heading_fit_latched the fit takes them -- the update
    // still does not -- and hands over under the latch, north's and east's
    // velocity and position let go by the Dopplers' offset: the latch lets
    // go, the heading ends at the truth's and the tilt is pulled about half
    // as far (5.1 deg at most against 11.4). The pseudoranges, fused
    // throughout under the full gate, pull the tilt while the heading is
    // wrong in both.
    const BoostRun before = flyLatched(180.0, false, 4.0);
    EXPECT_EQ(before.st.dv_latches, 1u);
    EXPECT_EQ(before.st.dv_latch_releases, 0u);
    EXPECT_EQ(before.st.heading_handoffs, 0u);
    EXPECT_EQ(before.st.heading_fit_latched_rr, 0u);
    EXPECT_GT(std::fabs(gnss_raw::headingBetween(before.q_end, before.q_true)) * 180.0 / kPi, 90.0);

    const BoostRun after = flyLatched(180.0, true, 4.0);
    EXPECT_EQ(after.st.dv_latches, 1u);
    EXPECT_EQ(after.st.dv_latch_releases, 1u);
    EXPECT_EQ(after.st.heading_handoffs, 1u);
    EXPECT_EQ(after.st.heading_handoff_latched, 1u);
    EXPECT_GE(after.st.heading_fit_latched_epochs, 2u);
    EXPECT_GT(after.st.heading_fit_latched_rr, 0u);
    EXPECT_GT(after.st.heading_handoff_vel_ne_mps, 10.0f);   // the backwards velocity's offset
    EXPECT_GT(after.st.heading_handoff_pos_ne_m, 20.0f);
    ASSERT_GE(after.handed_at, 0);
    EXPECT_LE(after.recs[after.handed_at].sigma_cdeg, 1000);
    EXPECT_LT(std::fabs(gnss_raw::headingBetween(after.q_end, after.q_true)) * 180.0 / kPi, 1.0);
    EXPECT_LT(attErrDeg(after.q_end, after.q_true), 3.5);
    EXPECT_LT(after.tilt_max_deg, 0.6 * before.tilt_max_deg);
}

TEST(RawGnssShadow, AHandOffUnderTheLatchLeavesTheVerticalToTheLatch)
{
    // The receiver's Dopplers 15 m/s off from T+1 to the end: a bias that
    // stands, which the latch is for. The fit takes them -- their horizontal
    // is right -- and hands the heading over under the latch; north and east
    // are let go, the vertical is left as the latch judges it, so the latch
    // still holds the biased Dopplers out to the end. (Let go on every axis
    // instead, as a hand-off off the latch is, to heading_handoff_vel_mps,
    // the 180 deg flight's latch let the bias back in at the next epoch: 15
    // m/s is 5 sigmas of 3.) The heading ends at the truth's; without the
    // fit's hand-off the Dopplers held leave it where the pseudoranges took
    // it.
    for (double err : {180.0, -135.0, 90.0})
    {
        SCOPED_TRACE(err);
        const BoostRun before = flyLatched(err, false, -1.0);
        EXPECT_EQ(before.st.dv_latch_releases, 0u);
        EXPECT_EQ(before.st.heading_handoffs, 0u);
        EXPECT_GT(std::fabs(gnss_raw::headingBetween(before.q_end, before.q_true)) * 180.0 / kPi, 20.0);

        const BoostRun after = flyLatched(err, true, -1.0);
        EXPECT_EQ(after.st.dv_latches, 1u);
        EXPECT_EQ(after.st.dv_latch_releases, 0u);
        EXPECT_EQ(after.st.heading_handoffs, 1u);
        EXPECT_EQ(after.st.heading_handoff_latched, 1u);
        EXPECT_EQ(after.st.dv_held_rr, before.st.dv_held_rr);
        EXPECT_LT(std::fabs(gnss_raw::headingBetween(after.q_end, after.q_true)) * 180.0 / kPi, 1.0);
        EXPECT_LE(after.tilt_max_deg, before.tilt_max_deg + 0.05);
    }
}

TEST(RawGnssShadow, TheApogeeCallEndsTheHeadingFitsHandOff)
{
    // The hand-off is the ascent's: under a chute the fit is no heading to
    // hand over (on the 2026-10-24 RIM66 replays it claimed 8-10 deg for
    // headings 40-118 deg off), so the flight computer's apogee call ends it
    // for the flight, whichever threshold armed it. Called at T+0.5, before
    // the fit is sure, it hands nothing over: the filter keeps its own, which
    // its GNSS has turned from 40 deg off to 3.2 by the end and from 150 to
    // 58 (a handed heading ends under 1).
    for (double err : {40.0, 150.0})
    {
        SCOPED_TRACE(err);
        const BoostRun run = flyBoost(RawGnssShadow::kHeadingAct, err, 0.0, 0.0, false, -1.0, -1, -1.0, 0.0,
                                      RawGnssShadow::kGateHeading, -1.0, unsetDefaults, 0.5);
        EXPECT_EQ(run.st.heading_handoffs, 0u);
        EXPECT_EQ(run.handed_at, -1);
        ASSERT_GE(run.recs.size(), 5u);
        EXPECT_TRUE(run.recs.back().flags & HFT_SOLVED);   // the fit still solves and logs
        EXPECT_GT(std::fabs(gnss_raw::headingBetween(run.q_end, run.q_true)) * 180.0 / kPi, 2.0);
    }
    // and the older flights' hand-off at handoff_deg alike
    const BoostRun old = flyBoost(RawGnssShadow::kHeadingAct, 40.0, 0.0, 0.0, false, -1.0, -1, -1.0, 0.0,
                                  RawGnssShadow::kGateHeading, 10.0, {}, 0.5);
    EXPECT_EQ(old.st.heading_handoffs, 0u);
}

TEST(RawGnssShadow, TheHeadingFitIsOffByDefault)
{
    const BoostRun run = flyBoost(RawGnssShadow::kHeadingOff, 40.0);
    EXPECT_TRUE(run.recs.empty());
    EXPECT_EQ(run.st.heading_seeds, 0u);
    EXPECT_EQ(run.st.heading_epochs, 0u);
}

TEST(RawGnssShadow, TheFullGateOpensAtLaunchAndClosesOnTheGround)
{
    // heading_gate kGateFullLaunch (A), the default: in act, from the launch
    // edge, neither the vertical gate nor cos^4; back on the ground both are
    // the EKF config's again. kGateHeading (C) gates to the vertical.
    EXPECT_EQ(RawGnssShadow::Config().heading_gate, RawGnssShadow::kGateFullLaunch);
    for (bool full : {false, true})
    {
        RawGnssShadow::Config cfg = primaryCfg();
        cfg.heading_mode = RawGnssShadow::kHeadingAct;
        cfg.heading_gate = full ? RawGnssShadow::kGateFullLaunch : RawGnssShadow::kGateHeading;
        RawGnssShadow sh(cfg);
        sh.onSeed(padSeed(kT0));
        int64_t t = feedFlight(sh, kT0, 1.0, 0.0f, gnss_raw::kShadowLevel, false);
        ASSERT_TRUE(sh.running());
        EXPECT_TRUE(sh.filter().params().att_gate_cos4);
        EXPECT_FALSE(sh.filter().params().att_gate_vertical);
        t = feedFlight(sh, t, 0.5, 20.0f, gnss_raw::kShadowInFlight, false);
        ASSERT_TRUE(sh.running());
        EXPECT_EQ(sh.filter().params().att_gate_cos4, !full) << full;
        EXPECT_EQ(sh.filter().params().att_gate_vertical, !full) << full;
        feedFlight(sh, t, 0.5, 0.0f, gnss_raw::kShadowLanded, false);
        ASSERT_TRUE(sh.running());
        EXPECT_TRUE(sh.filter().params().att_gate_cos4) << full;
        EXPECT_FALSE(sh.filter().params().att_gate_vertical) << full;
    }
}

namespace
{

// The attitude gate the filter has: 'h' the heading's (att_gate_vertical),
// 'f' the whole attitude's (neither that nor cos^4), 'g' the EKF config's
// (the ground's: cos^4 pitch).
char gateOf(const RawGnssShadow& sh)
{
    const gnss_raw::RawGnssEKFParams& p = sh.filter().params();
    if (p.att_gate_vertical)
        return 'h';
    return p.att_gate_cos4 ? 'g' : 'f';
}

RawGnssShadow::Config gateCfg(uint8_t mode, uint8_t gate)
{
    RawGnssShadow::Config c = primaryCfg();
    c.heading_mode = mode;
    c.heading_gate = gate;
    return c;
}

constexpr uint8_t kFlight = gnss_raw::kShadowInFlight;
constexpr uint8_t kApogee = gnss_raw::kShadowInFlight | gnss_raw::kShadowApogee;

}  // namespace

TEST(RawGnssShadow, FromTheApogeeCallTheGateOpensInFullAndStaysOpen)
{
    // kGateFullApogee (H): the launch edge gates GNSS to the heading, as C;
    // the flight computer's apogee call (kShadowApogee on the IMU tick) opens
    // the whole attitude, once a flight and counted. It stays open whatever
    // the flag does, to the ground. Only the gate changes there: the
    // heading's 1-sigma is the launch edge's, carried on.
    RawGnssShadow sh(gateCfg(RawGnssShadow::kHeadingAct, RawGnssShadow::kGateFullApogee));
    sh.onSeed(padSeed(kT0));
    int64_t t = feedFlight(sh, kT0, 1.0, 0.0f, gnss_raw::kShadowLevel, false);
    ASSERT_TRUE(sh.running());
    EXPECT_EQ(gateOf(sh), 'g');
    t = feedFlight(sh, t, 0.5, 20.0f, kFlight, false);           // the boost
    EXPECT_EQ(gateOf(sh), 'h');
    EXPECT_NEAR(headingSigmaDeg(sh), 180.0, 0.5);                 // act's prior at launch (no magnetometer here)
    t = feedFlight(sh, t, 2.0, 0.0f, kFlight, false);             // the coast
    EXPECT_EQ(gateOf(sh), 'h');
    EXPECT_EQ(sh.stats().heading_gate_apogee, 0u);
    const double sig = headingSigmaDeg(sh);
    float tilt[3];
    sh.filter().attSigmaNed(tilt);
    t = feedFlight(sh, t, 0.02, 0.0f, kApogee, false);            // the apogee call
    EXPECT_EQ(gateOf(sh), 'f');
    EXPECT_EQ(sh.stats().heading_gate_apogee, 1u);
    EXPECT_NEAR(sh.stats().heading_gate_apogee_s, 2.5, 0.02);     // after the launch edge
    float tilt2[3];
    sh.filter().attSigmaNed(tilt2);
    EXPECT_NEAR(headingSigmaDeg(sh), sig, 0.1);                   // no new prior
    EXPECT_NEAR(tilt2[0], tilt[0], 1.0e-3f);                      // no tilt floor
    EXPECT_NEAR(tilt2[1], tilt[1], 1.0e-3f);
    // under the drogue, with the call held as main.cpp latches it -- and
    // without it: latched here too
    t = feedFlight(sh, t, 1.0, 0.0f, kApogee | gnss_raw::kShadowLevel, false);
    t = feedFlight(sh, t, 1.0, 0.0f, kFlight | gnss_raw::kShadowLevel, false);
    EXPECT_EQ(gateOf(sh), 'f');
    EXPECT_EQ(sh.stats().heading_gate_apogee, 1u);
    // landed (the call still set): the ground's
    feedFlight(sh, t, 0.5, 0.0f, gnss_raw::kShadowLanded | gnss_raw::kShadowLevel | gnss_raw::kShadowApogee,
               false);
    ASSERT_TRUE(sh.running());
    EXPECT_EQ(gateOf(sh), 'g');
    EXPECT_EQ(sh.stats().heading_gate_apogee, 1u);
}

TEST(RawGnssShadow, FromLaunchTheGateIsFullAndTheHeadingsNeverOpens)
{
    // A (kGateFullLaunch) opens at the launch edge as before; C
    // (kGateHeading) keeps the heading's through the apogee call. Neither
    // counts an opening at the call.
    for (uint8_t gate : {uint8_t(RawGnssShadow::kGateFullLaunch), uint8_t(RawGnssShadow::kGateHeading)})
    {
        RawGnssShadow sh(gateCfg(RawGnssShadow::kHeadingAct, gate));
        sh.onSeed(padSeed(kT0));
        int64_t t = feedFlight(sh, kT0, 1.0, 0.0f, gnss_raw::kShadowLevel, false);
        t = feedFlight(sh, t, 0.5, 20.0f, kFlight, false);
        const char at_launch = gateOf(sh);
        EXPECT_EQ(at_launch, gate == RawGnssShadow::kGateFullLaunch ? 'f' : 'h') << int(gate);
        feedFlight(sh, t, 1.0, 0.0f, kApogee | gnss_raw::kShadowLevel, false);
        EXPECT_EQ(gateOf(sh), at_launch) << int(gate);
        EXPECT_EQ(sh.stats().heading_gate_apogee, 0u) << int(gate);
    }
}

TEST(RawGnssShadow, ARestoredFlightComesBackInItsPhasesGate)
{
    // A reboot in flight: the navigation filter starts in the air from the
    // snapshot, with no launch edge to set act's gate, so the start sets the
    // flight's. Past the apogee call -- the snapshot restores it, so it rides
    // the first tick -- H's is whole at the first step (counted, untimed);
    // before it, the heading's until the call. A's is whole from the start.
    for (bool past_apogee : {true, false})
    {
        RawGnssShadow sh(gateCfg(RawGnssShadow::kHeadingAct, RawGnssShadow::kGateFullApogee));
        ShadowSeed seed = padSeed(kT0);
        seed.on_pad = 0;
        seed.restore = 1;
        sh.onSeed(seed);
        int64_t t = feedFlight(sh, kT0, 0.5, 0.0f, past_apogee ? kApogee : kFlight, false);
        ASSERT_TRUE(sh.running());
        ASSERT_EQ(sh.stats().restores, 1u);
        EXPECT_EQ(gateOf(sh), past_apogee ? 'f' : 'h') << past_apogee;
        EXPECT_EQ(sh.stats().heading_gate_apogee, past_apogee ? 1u : 0u);
        if (past_apogee)
            EXPECT_LT(sh.stats().heading_gate_apogee_s, 0.0f);     // no launch edge to time it from
        t = feedFlight(sh, t, 0.1, 0.0f, kApogee, false);
        EXPECT_EQ(gateOf(sh), 'f') << past_apogee;
        EXPECT_EQ(sh.stats().heading_gate_apogee, 1u) << past_apogee;
    }
    RawGnssShadow a(gateCfg(RawGnssShadow::kHeadingAct, RawGnssShadow::kGateFullLaunch));
    ShadowSeed seed = padSeed(kT0);
    seed.on_pad = 0;
    seed.restore = 1;
    a.onSeed(seed);
    feedFlight(a, kT0, 0.5, 0.0f, kFlight, false);
    ASSERT_TRUE(a.running());
    EXPECT_EQ(gateOf(a), 'f');
    EXPECT_EQ(a.stats().heading_gate_apogee, 0u);
}

TEST(RawGnssShadow, ObserveNeverTouchesTheGate)
{
    // Observe (and off) fit and log only: whatever heading_gate says, the
    // gate stays the EKF config's through launch, the apogee call, the
    // ground, and a restored flight.
    for (uint8_t mode : {uint8_t(RawGnssShadow::kHeadingObserve), uint8_t(RawGnssShadow::kHeadingOff)})
        for (uint8_t gate : {uint8_t(RawGnssShadow::kGateHeading), uint8_t(RawGnssShadow::kGateFullLaunch),
                             uint8_t(RawGnssShadow::kGateFullApogee)})
        {
            RawGnssShadow sh(gateCfg(mode, gate));
            sh.onSeed(padSeed(kT0));
            int64_t t = feedFlight(sh, kT0, 1.0, 0.0f, gnss_raw::kShadowLevel, false);
            EXPECT_EQ(gateOf(sh), 'g');
            t = feedFlight(sh, t, 0.5, 20.0f, kFlight, false);
            EXPECT_EQ(gateOf(sh), 'g') << int(mode) << int(gate);
            t = feedFlight(sh, t, 1.0, 0.0f, kApogee | gnss_raw::kShadowLevel, false);
            EXPECT_EQ(gateOf(sh), 'g') << int(mode) << int(gate);
            feedFlight(sh, t, 0.5, 0.0f, gnss_raw::kShadowLanded | gnss_raw::kShadowLevel, false);
            EXPECT_EQ(gateOf(sh), 'g') << int(mode) << int(gate);
            EXPECT_EQ(sh.stats().heading_gate_apogee, 0u);

            RawGnssShadow r(gateCfg(mode, gate));
            ShadowSeed seed = padSeed(kT0);
            seed.on_pad = 0;
            seed.restore = 1;
            r.onSeed(seed);
            feedFlight(r, kT0, 0.5, 0.0f, kApogee, false);
            ASSERT_TRUE(r.running());
            EXPECT_EQ(gateOf(r), 'g') << int(mode) << int(gate);
        }
}

TEST(RawGnssShadow, TheFullGateTakesThePadsTiltOutInTheBoost)
{
    // The pad's tilt 1 deg off: the accelerometer reads g tan(1 deg) (0.17
    // m/s^2) sideways, which the 6 s pad's levelling takes as tilt (#1626
    // K1); the heading is right. In the boost the 10 g of thrust turns that
    // tilt into 1.7 m/s^2 the bias cannot make. With the full gate from
    // launch (kGateFullLaunch) GNSS takes it out: the boost's one epoch to
    // 0.82 deg, the coast's epochs to 0.10. Through the heading's gate it
    // stays 1.0. (The pad leaves the tilt 0.6 deg unsure, p0_abias's 0.1
    // m/s^2 over g, as a pad of minutes does; with the 0.1 g before
    // 2026-12-14 these 6 s left it 5.3 deg unsure, and the boost's one
    // epoch took the tilt to 0.29.)
    const double by = kG * std::tan(1.0 * kPi / 180.0);
    const BoostRun hdg = flyBoost(RawGnssShadow::kHeadingAct, 0.0, by, 0.0, false, -1.0, -1, -1.0, 0.0,
                                  RawGnssShadow::kGateHeading);
    const BoostRun full = flyBoost(RawGnssShadow::kHeadingAct, 0.0, by, 0.0, false, -1.0, -1, -1.0, 0.0,
                                   RawGnssShadow::kGateFullLaunch);
    for (const BoostRun* r : {&hdg, &full})
        EXPECT_NEAR(tiltErrDeg(r->q_launch, r->q_true), 1.0, 0.1);
    const double h0 = tiltErrDeg(hdg.q_launch, hdg.q_true);
    EXPECT_NEAR(tiltErrDeg(hdg.q_burnout, hdg.q_true), h0, 0.02);
    EXPECT_NEAR(tiltErrDeg(hdg.q_end, hdg.q_true), h0, 0.02);
    const double f0 = tiltErrDeg(full.q_launch, full.q_true);
    EXPECT_LT(tiltErrDeg(full.q_burnout, full.q_true), 0.9 * f0);
    EXPECT_LT(tiltErrDeg(full.q_end, full.q_true), 0.15 * f0);
    EXPECT_LT(attErrDeg(full.q_end, full.q_true), 0.5);
    // What the full gate costs: with the heading 40 deg off (its own
    // velocity error in the boost), it puts some of that into the tilt --
    // 1.55 deg at the end (0.65 at burnout; 2 and 1.2 with the 0.1 g
    // before) -- where the heading's gate leaves the pad's 1.
    const BoostRun lost = flyBoost(RawGnssShadow::kHeadingAct, 40.0, by, 0.0, false, -1.0, -1, -1.0, 0.0,
                                   RawGnssShadow::kGateFullLaunch);
    EXPECT_GT(tiltErrDeg(lost.q_end, lost.q_true), 1.3);
}

TEST(RawGnssShadow, ActLetsTheTiltGoToItsLaunchFloor)
{
    // heading_launch_tilt_sigma_deg: at the launch edge act raises the tilt's
    // 1-sigma about north and east to at least it, beside the heading's own
    // (a pad cannot tell its tilt from an accelerometer bias, #1626 K1). The
    // 6 s pad here levels the tilt to ~5 deg, so the floor is 8. Off (0) by
    // default, and never in observe.
    const double floor_deg = 8.0;
    const BoostRun act = flyBoost(RawGnssShadow::kHeadingAct, 0.0, 0.0, 0.0, false, -1.0, -1, -1.0, floor_deg);
    const BoostRun plain = flyBoost(RawGnssShadow::kHeadingAct, 0.0);
    const BoostRun observe = flyBoost(RawGnssShadow::kHeadingObserve, 0.0, 0.0, 0.0, false, -1.0, -1, -1.0, floor_deg);
    EXPECT_EQ(RawGnssShadow::Config().heading_launch_tilt_sigma_deg, 0.6);
    for (int i = 0; i < 2; ++i)
    {
        EXPECT_LT(act.att_sigma_pad[i] * 180.0 / kPi, floor_deg - 1.0) << i;
        EXPECT_GE(act.att_sigma_launch[i] * 180.0 / kPi, floor_deg * (1.0 - 1.0e-4)) << i;
        EXPECT_NEAR(plain.att_sigma_launch[i], plain.att_sigma_pad[i], 1.0e-3f * plain.att_sigma_pad[i]) << i;
        EXPECT_NEAR(observe.att_sigma_launch[i], observe.att_sigma_pad[i], 1.0e-3f * observe.att_sigma_pad[i]) << i;
    }
    // the heading's is act's own either way (no magnetometer here: the fallback)
    EXPECT_NEAR(act.att_sigma_launch[2] * 180.0 / kPi, RawGnssShadow::Config().heading_pad_sigma_fallback_deg, 0.1);
    EXPECT_NEAR(plain.att_sigma_launch[2] * 180.0 / kPi, RawGnssShadow::Config().heading_pad_sigma_fallback_deg,
                0.1);
}

// ------------------------------------------- the carrier range rate (#1600)

namespace
{

// Normal draws the same on every platform (test_heading_fit.cpp's): Box-Muller
// on mt19937's own words.
double portableNormal(std::mt19937& rng)
{
    const double u1 = (static_cast<double>(rng()) + 0.5) / 4294967296.0;
    const double u2 = (static_cast<double>(rng()) + 0.5) / 4294967296.0;
    return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * kPi * u2);
}

// SynthSky's twin with carrier phases: each satellite's phase range the
// pseudorange's truth plus an integer of its own, the receiver clock with a
// drift, a common wind-up; the code and the Doppler noisy as the LC86G's.
struct CarrierSky
{
    gnss_raw::EphemerisStore store;
    gnss_raw::RawMeasBuilder::Config cfg;
    std::mt19937 rng{1015};
    double clk_m = 3000.0, drift_mps = -1.5;
    double wind_cyc_s = 0.5;          // the wind-up, cycles a second
    double sigma_pr = 1.0, sigma_rr = 0.1, sigma_phase = 0.003;
    double tow0 = 0.0;

    explicit CarrierSky(const gnss_raw::RawMeasBuilder::Config& c) : cfg(c)
    {
        for (int i = 0; i < kGoldenRmEphN; ++i)
        {
            gps_eph_t e;
            if (gnss_raw::decodeEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len),
                                          kGoldenWeek, e))
                store.add(e);
        }
    }

    // r: the receiver at the tag (ECEF), v_lag: its velocity rr_lag before (ECEF)
    gnss_raw::RawEpoch epoch(double tow, const double r[3], const double v_lag[3])
    {
        const double t = tow - tow0;
        const double clk = clk_m + drift_mps * t;
        gnss_raw::RawEpoch ep;
        ep.tow_s = tow;
        for (int i = 0; i < kGoldenRmEphN; ++i)
        {
            gps_eph_t e;
            if (!gnss_raw::decodeEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len),
                                           kGoldenWeek, e))
                continue;
            gnss_raw::RawObs& o = ep.obs[ep.n++];
            o.sys = static_cast<uint8_t>(e.sys);
            o.prn = static_cast<uint8_t>(e.prn);
            o.has_pr = o.has_rate = true;
            o.cn0_dbhz = 42.0f;
            o.pr_m = 2.2e7;
            o.rate_mps = 0.0;
            o.lock_ms = 600000 + static_cast<uint32_t>(std::lround(t * 1000.0));
        }
        gnss_raw::RawMeas m[gnss_raw::RawEpoch::kMaxObs];
        for (int it = 0; it < 3; ++it)
        {
            gnss_raw::RawEpoch probe = ep;
            gnss_raw::RawMeasBuilder b(cfg);
            const int n = b.build(probe, store, r, 0.0, m, gnss_raw::RawEpoch::kMaxObs);
            for (int k = 0; k < n; ++k)
                for (int j = 0; j < ep.n; ++j)
                {
                    gnss_raw::RawObs& o = ep.obs[j];
                    if (o.sys != m[k].sys || o.prn != m[k].prn)
                        continue;
                    const double corr = m[k].pr - o.pr_m;
                    o.pr_m = gnss_raw::sagnacRange(m[k], r) + clk - corr;
                    double u[3];
                    const double still = gnss_raw::stillRangeRate(m[k], r, u);
                    const double clk_rate = m[k].rr - o.rate_mps;
                    o.rate_mps = still - (u[0] * v_lag[0] + u[1] * v_lag[1] + u[2] * v_lag[2]) + drift_mps - clk_rate;
                }
        }
        gnss_raw::RawEpoch out;
        out.tow_s = tow;
        gnss_raw::RawMeasBuilder b(cfg);
        const int n = b.build(ep, store, r, 0.0, m, gnss_raw::RawEpoch::kMaxObs);
        for (int k = 0; k < n; ++k)
            for (int j = 0; j < ep.n; ++j)
                if (ep.obs[j].sys == m[k].sys && ep.obs[j].prn == m[k].prn)
                {
                    gnss_raw::RawObs o = ep.obs[j];
                    const double lam = 299792458.0 / cfg.sig[o.sys].carrier_hz;
                    o.has_phase = true;
                    o.halfcyc = false;
                    o.phase_m = o.pr_m + lam * (100.0 + o.prn + wind_cyc_s * t) + sigma_phase * portableNormal(rng);
                    o.pr_m += sigma_pr * portableNormal(rng);
                    o.rate_mps += sigma_rr * portableNormal(rng);
                    out.obs[out.n++] = o;
                }
        return out;
    }
};

struct CarrierRun
{
    RawGnssShadow::Stats st;
    std::vector<double> verr;          // the velocity's error against the truth at the filter's time, each 0.5 s in flight
    std::vector<uint64_t> state;       // a hash of the filter's whole state, each 0.25 s
};

uint64_t stateHash(const gnss_raw::RawGnssEKF<float>& f)
{
    uint64_t h = 1469598103934665603ULL;
    auto add = [&](const void* p, size_t n) {
        const uint8_t* b = static_cast<const uint8_t*>(p);
        for (size_t i = 0; i < n; ++i)
        {
            h ^= b[i];
            h *= 1099511628211ULL;
        }
    };
    add(f.lla(), 3 * sizeof(double));
    add(f.velNed(), 3 * sizeof(float));
    add(f.quat(), 4 * sizeof(float));
    add(f.accelBias(), 3 * sizeof(float));
    add(f.gyroBias(), 3 * sizeof(float));
    const double cb = f.clockBias();
    const float cd = f.clockDrift();
    add(&cb, sizeof(cb));
    add(&cd, sizeof(cd));
    for (int i = 0; i < gnss_raw::RawGnssEKF<float>::N; ++i)
        for (int j = 0; j < gnss_raw::RawGnssEKF<float>::N; ++j)
        {
            const float p = f.P(i, j);
            add(&p, sizeof(p));
        }
    return h;
}

// The navigation filter on a pad (4 s) and a boost (3 g up the nose for 2 s)
// and coast, turning half a revolution a second about its nose from launch;
// an epoch each GPS second, built in the GNSS task's stage and handed over
// 0.2 s late; a barometer at 50 Hz; the epochs worked a slice a step on a
// clock of 1 ms a look. mode: the carrier's.
CarrierRun flyCarrier(uint8_t mode, double t_end = 14.0)
{
    double lat, lon, h;
    ecef_to_geo(kGoldenRmRx, &lat, &lon, &h);
    double r0[3];
    geo_to_ecef(lat, lon, h, r0);
    const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
    auto nedToEcefVec = [&](const double n[3], double o[3]) {
        const double e[3] = {n[1], n[0], -n[2]};
        o[0] = -so * e[0] - sl * co * e[1] + cl * co * e[2];
        o[1] = co * e[0] - sl * so * e[1] + cl * so * e[2];
        o[2] = cl * e[1] + sl * e[2];
    };
    RawGnssShadow::Config cfg = primaryCfg();
    cfg.external_build = true;
    cfg.epoch_slice_us = 2500.0;
    cfg.meas.troposphere = false;
    cfg.ekf.cr_mode = mode;
    cfg.meas.carrier = mode != gnss_raw::kCarrierOff;
    RawGnssShadow sh(cfg);
    g_fake_us = 0;
    sh.setClock(fakeClock);
    gnss_raw::RawGnssMeasStage stage(RawGnssShadow::stageConfig(cfg));
    gnss_raw::BuiltEpoch built;
    for (int i = 0; i < kGoldenRmEphN; ++i)
    {
        sh.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
        stage.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
    }
    CarrierSky sky(cfg.meas);
    sky.tow0 = goldenEpochs()[0].epoch.tow_s;
    ShadowSeed seed = padSeed(kT0, lat, lon, h);
    const float q_up[4] = {float(std::cos(kPi / 4)), 0.0f, float(std::sin(kPi / 4)), 0.0f};   // body x up
    for (int i = 0; i < 4; ++i)
        seed.quat[i] = q_up[i];
    sh.onSeed(seed);
    const double t_ign = 4.0, t_det = 4.1, dt = 0.005, rr_lag = cfg.ekf.rr_lag_s;
    double p_ned[3] = {}, v_ned[3] = {};
    std::vector<std::array<double, 3>> vel_hist;
    int next_epoch = 1;
    std::vector<TimedRawEpoch> due;
    CarrierRun run;
    for (double t = dt; t <= t_end + 1e-9; t += dt)
    {
        double a_n[3] = {0.0, 0.0, 0.0};
        double fx = kG;                                // on the pad: up the body's x
        if (t > t_ign)
        {
            fx = t <= t_ign + 2.0 ? 3.0 * kG : 0.0;    // then coasting, weightless
            a_n[2] = -fx + kG;
        }
        for (int i = 0; i < 3; ++i)
        {
            p_ned[i] += v_ned[i] * dt + 0.5 * a_n[i] * dt * dt;
            v_ned[i] += a_n[i] * dt;
        }
        vel_hist.push_back({v_ned[0], v_ned[1], v_ned[2]});
        ShadowImu s{};
        const int64_t t64 = kT0 + static_cast<int64_t>(std::llround(t * 1e6));
        s.time_us = static_cast<uint32_t>(t64);
        s.acc[0] = float(fx);
        s.gyro[0] = t > t_ign ? float(kPi) : 0.0f;    // half a turn a second about the nose
        s.flags = t < t_ign ? gnss_raw::kShadowLevel : (t >= t_det ? gnss_raw::kShadowInFlight : 0);
        const int step = static_cast<int>(std::llround(t / dt));
        if (step % 4 == 0)
        {
            gnss_raw::ShadowBaro b{};
            b.time_us = s.time_us;
            b.height_m = float(-p_ned[2]);
            sh.onBaro(b);
        }
        sh.onImu(s, t64);
        if (t + 1e-9 >= next_epoch)
        {
            const int lag_steps = static_cast<int>(std::lround(rr_lag / dt));
            const auto& vl = vel_hist[vel_hist.size() > static_cast<size_t>(lag_steps)
                                          ? vel_hist.size() - 1 - lag_steps : 0];
            double dr[3], r[3], vlag_e[3];
            nedToEcefVec(p_ned, dr);
            nedToEcefVec(vl.data(), vlag_e);
            for (int i = 0; i < 3; ++i)
                r[i] = r0[i] + dr[i];
            TimedRawEpoch e;
            e.epoch = sky.epoch(sky.tow0 + next_epoch, r, vlag_e);
            e.mcu_us = t64;
            e.gps_week = kGoldenWeek;
            due.push_back(e);
            next_epoch++;
        }
        while (!due.empty() && t64 - due.front().mcu_us >= 200000)
        {
            offerBuilt(sh, stage, due.front(), built);
            due.erase(due.begin());
        }
        if (step % 50 == 0)
            run.state.push_back(stateHash(sh.filter()));
        if (step % 100 == 50 && t > t_ign + 3.0)
        {
            // against the truth at the filter's own time (it steps at 100 Hz on 200 Hz ticks)
            const double tf = sh.filter().time() - static_cast<double>(kT0) * 1e-6;
            double e2 = 0.0;
            for (int i = 0; i < 3; ++i)
            {
                const double vt = v_ned[i] - a_n[i] * (t - tf);
                e2 += (sh.filter().velNed()[i] - vt) * (sh.filter().velNed()[i] - vt);
            }
            run.verr.push_back(std::sqrt(e2));
        }
    }
    run.st = sh.stats();
    return run;
}

double rmsOf(const std::vector<double>& v)
{
    double s = 0.0;
    for (double x : v)
        s += x * x;
    return v.empty() ? 0.0 : std::sqrt(s / static_cast<double>(v.size()));
}

}  // namespace

TEST(RawGnssShadow, ObservingTheCarrierChangesNothingTheFilterDoes)
{
    // The LC86G's default. The navigation filter's flight with the epochs
    // built in the GNSS task and worked a slice a step: off and observed,
    // every bit of the state alike every 0.25 s -- the screen runs in the
    // unit that closes an epoch, so no slice falls differently -- and observe
    // has screened every rate the builder gave
    const CarrierRun off = flyCarrier(gnss_raw::kCarrierOff);
    const CarrierRun obs = flyCarrier(gnss_raw::kCarrierObserve);
    ASSERT_EQ(off.state.size(), obs.state.size());
    for (size_t i = 0; i < off.state.size(); ++i)
        ASSERT_EQ(off.state[i], obs.state[i]) << "at " << 0.25 * static_cast<double>(i) << " s";
    EXPECT_EQ(off.st.cr_epochs, 0u);
    EXPECT_EQ(off.st.cr_built, 0u);
    EXPECT_GE(obs.st.cr_epochs, 12u);
    EXPECT_GT(obs.st.cr_built, 100u);
    EXPECT_EQ(obs.st.cr_in, obs.st.cr_built);         // no good rate refused
    EXPECT_EQ(obs.st.cr_used, 0u);                    // and none fused
    EXPECT_EQ(obs.st.cr_too_few + obs.st.cr_unmatched + obs.st.cr_half + obs.st.cr_other, 0u);
    // the common rate: the clock's drift and the wind-up (half a cycle a second)
    EXPECT_NEAR(obs.st.cr_last_common_mps, -1.5 + 0.5 * 299792458.0 / GNSS_FREQ_L1_HZ, 0.05);
    EXPECT_NEAR(obs.st.cr_last_roll_rev_s, 0.5f, 0.01f);
    EXPECT_GT(obs.st.cr_last_rms_mps, 0.0f);
}

TEST(RawGnssShadow, FusingTheCarrierHoldsTheVelocityTheDopplerCannot)
{
    // The same flight with the carrier fused (a bench mode on the LC86G):
    // the screen a unit, every screened rate fused at once the next, through
    // the epochs' slices
    const CarrierRun obs = flyCarrier(gnss_raw::kCarrierObserve);
    const CarrierRun fuse = flyCarrier(gnss_raw::kCarrierFuse);
    EXPECT_GT(fuse.st.cr_used, 100u);
    EXPECT_EQ(fuse.st.cr_used, fuse.st.cr_in);
    EXPECT_EQ(fuse.st.cr_other + fuse.st.cr_half, 0u);
    const double e_obs = rmsOf(obs.verr), e_fuse = rmsOf(fuse.verr);
    EXPECT_LT(e_fuse, 0.5 * e_obs) << "observe " << e_obs << ", fuse " << e_fuse;
    EXPECT_LT(e_fuse, 0.02);
    EXPECT_NEAR(fuse.st.cr_last_common_mps, -1.5 + 0.5 * 299792458.0 / GNSS_FREQ_L1_HZ, 0.05);
}

// ------------------------------------------------ the boost screen (a6h)

namespace
{

// One flight for the boost screen: the Beetle's pad 6 s, a boost of
// boost_mps2 along the nose for 1.5 s from T+0 (6 s), then drag, on a body
// leaning lean_deg toward azimuth 70; act with the heading's gate, its 30
// deg launch prior and no hand-off (design H's ascent). Raw epochs once a
// GPS second from the synthetic sky, each delivered 0.2 s late. The epoch at
// T+bad_s is, if asked, cut to its first keep satellites with offs[k] (m/s)
// on the k-th Doppler, or left out (drop_bad); with lost_after, no epoch
// comes after it (the receiver has lost the sky). kShadowApogee from
// apogee_s (flight time; never if negative). screen: Config::boost_screen;
// screen_g: Config::boost_screen_g (0 judges every epoch). vcheck:
// Config::vert_check_mps (0: off). bad_dv_ned: the bad epoch's Dopplers as a
// receiver this much faster (NED, m/s) would have them -- a stale epoch, a
// receiver still on the pad, has the climb's down. vrelease:
// Config::vert_release_mps (negative: the config's own). tail_down: the
// epochs after the bad one, as a receiver this much faster down would have
// them (a receiver closing on the truth), each cut to its tail_keep entry's
// first satellites if that is above 0.
struct ScreenFlight
{
    uint8_t mode = RawGnssShadow::kHeadingAct;
    uint8_t screen = RawGnssShadow::kScreenAct;
    double screen_g = 2.0;
    double vcheck = 0.0;
    double bad_dv_ned[3] = {0.0, 0.0, 0.0};
    double cut_from_s = 1.0e9, cut_to_s = 1.0e9;   // epochs strictly between (flight time) never come
    double boost_mps2 = 100.0;
    double lean_deg = 5.0;
    double bad_s = 1.0;
    int keep = 0;                   // 0: every satellite the sky gives
    std::vector<double> offs;
    bool offs_at_end = false;       // offs on the last Dopplers (fused last), not the first
    bool drop_bad = false;
    bool lost_after = false;
    double apogee_s = -1.0;
    double vrelease = -1.0;
    std::vector<double> tail_down;
    std::vector<int> tail_keep;
    bool rr_median_order = true;    // RawGnssEKFParams::rr_median_order (#1626 E2)
};

struct ScreenRun
{
    RawGnssShadow::Stats st;
    gnss_raw::RawGnssStats bad;     // the bad epoch's own, at its close
    bool bad_closed = false;
    float q_end[4] = {};
    float q_true[4] = {};
};

ScreenRun flyScreen(const ScreenFlight& o)
{
    double lat, lon, h;
    ecef_to_geo(kGoldenRmRx, &lat, &lon, &h);
    double r0[3];
    geo_to_ecef(lat, lon, h, r0);
    const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
    auto nedToEcefVec = [&](const double n[3], double out[3]) {
        const double e[3] = {n[1], n[0], -n[2]};
        out[0] = -so * e[0] - sl * co * e[1] + cl * co * e[2];
        out[1] = co * e[0] - sl * so * e[1] + cl * so * e[2];
        out[2] = cl * e[1] + sl * e[2];
    };
    RawGnssShadow::Config cfg = primaryCfg();
    cfg.heading_mode = o.mode;
    cfg.heading_gate = RawGnssShadow::kGateHeading;
    cfg.heading_handoff_deg = -1.0;
    cfg.heading_pad_sigma_unset_deg = cfg.heading_pad_sigma_fallback_deg;   // no magnetometer: as these flights were
    cfg.heading_handoff_unset_deg = -1.0;                                     //   written (2026-10-26)
    cfg.heading_launch_tilt_sigma_deg = 0.0;   // no tilt floor, as these flights were written
    cfg.boost_screen = o.screen;
    cfg.boost_screen_g = o.screen_g;
    cfg.vert_check_mps = o.vcheck;
    if (o.vrelease >= 0.0)
        cfg.vert_release_mps = o.vrelease;
    cfg.meas.troposphere = false;
    // the accelerometer bias a long pad leaves (the bias's Gauss-Markov
    // prior, 0.01 m/s^2, after minutes): 6 s from the 0.1 g p0_abias was
    // when these were written (0.1 m/s^2 since 2026-12-14) would leave the
    // tilt 5.7 deg unsure, the boost's velocity 10 m/s, and the gate four
    // times what it is on a real pad
    cfg.ekf.p0_abias = 0.02;
    cfg.ekf.rr_median_order = o.rr_median_order;
    RawGnssShadow sh(cfg);
    for (int i = 0; i < kGoldenRmEphN; ++i)
        sh.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
    SynthSky sky(cfg.meas);
    const Mat3 Ct = leaningBody(o.lean_deg, 70.0, 25.0);
    ScreenRun run;
    quatOf(Ct, run.q_true);
    ShadowSeed seed = padSeed(kT0, lat, lon, h);
    quatOf(Ct, seed.quat);                                    // the pad's attitude, its heading the truth's
    sh.onSeed(seed);
    const double tow0 = goldenEpochs()[0].epoch.tow_s;
    const double t_ign = 6.0, t_det = 6.1, t_end = 12.0, dt = 0.005, rr_lag = cfg.ekf.rr_lag_s;
    double p_ned[3] = {}, v_ned[3] = {};
    std::vector<std::array<double, 3>> vel_hist;
    std::vector<TimedRawEpoch> due;
    int next_epoch = 1;
    const uint32_t bad_tow_ms = static_cast<uint32_t>(std::llround((tow0 + t_ign + o.bad_s) * 1000.0));
    for (double t = dt; t <= t_end + 1e-9; t += dt)
    {
        double f_b[3] = {0.0, 0.0, 0.0}, a_n[3];
        if (t > t_ign)
        {
            f_b[0] = t <= t_ign + 1.5 ? o.boost_mps2 : -3.0;
            double f_n[3];
            mat3Vec(Ct, f_b, f_n);
            for (int i = 0; i < 3; ++i)
                a_n[i] = f_n[i] + (i == 2 ? kG : 0.0);
        }
        else
        {
            a_n[0] = a_n[1] = a_n[2] = 0.0;
            const double up[3] = {0, 0, -kG};
            Mat3 CtT{};
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    CtT.m[i][j] = Ct.m[j][i];
            mat3Vec(CtT, up, f_b);
        }
        for (int i = 0; i < 3; ++i)
        {
            p_ned[i] += v_ned[i] * dt + 0.5 * a_n[i] * dt * dt;
            v_ned[i] += a_n[i] * dt;
        }
        vel_hist.push_back({v_ned[0], v_ned[1], v_ned[2]});
        const int64_t t64 = kT0 + static_cast<int64_t>(std::llround(t * 1e6));
        ShadowImu s{};
        s.time_us = static_cast<uint32_t>(t64);
        for (int i = 0; i < 3; ++i)
            s.acc[i] = float(f_b[i]);
        s.flags = t < t_ign ? gnss_raw::kShadowLevel : (t >= t_det ? gnss_raw::kShadowInFlight : 0);
        if (o.apogee_s >= 0.0 && t >= t_ign + o.apogee_s)
            s.flags |= gnss_raw::kShadowApogee;
        sh.onImu(s, t64);
        if (!run.bad_closed && sh.stats().last_tow_ms == bad_tow_ms)
        {
            run.bad = sh.stats().last;
            run.bad_closed = true;
        }
        if (t + 1e-9 >= next_epoch)
        {
            const int lag_steps = static_cast<int>(std::lround(rr_lag / dt));
            const auto& vl = vel_hist[vel_hist.size() > static_cast<size_t>(lag_steps)
                                          ? vel_hist.size() - 1 - lag_steps : 0];
            double dr[3], r[3], vlag_e[3];
            nedToEcefVec(p_ned, dr);
            nedToEcefVec(vl.data(), vlag_e);
            for (int i = 0; i < 3; ++i)
                r[i] = r0[i] + dr[i];
            TimedRawEpoch e;
            const bool bad = std::fabs(next_epoch - (t_ign + o.bad_s)) < 1e-6;
            if (bad)
            {
                double dv_e[3];
                nedToEcefVec(o.bad_dv_ned, dv_e);
                for (int i = 0; i < 3; ++i)
                    vlag_e[i] += dv_e[i];
            }
            // the tail: the k-th epoch after the bad one
            const long k_tail = std::lround(next_epoch - (t_ign + o.bad_s));
            const bool tail = k_tail >= 1 && static_cast<size_t>(k_tail) <= o.tail_down.size();
            if (tail)
            {
                const double dn[3] = {0.0, 0.0, o.tail_down[static_cast<size_t>(k_tail - 1)]};
                double dv_e[3];
                nedToEcefVec(dn, dv_e);
                for (int i = 0; i < 3; ++i)
                    vlag_e[i] += dv_e[i];
            }
            e.epoch = sky.epoch(tow0 + next_epoch, r, vlag_e);
            e.mcu_us = t64;
            e.gps_week = kGoldenWeek;
            const bool after = next_epoch > t_ign + o.bad_s + 1e-6;
            const double rel = next_epoch - t_ign;
            next_epoch++;
            if ((bad && o.drop_bad) || (after && o.lost_after) || (rel > o.cut_from_s && rel < o.cut_to_s))
                continue;
            if (tail && static_cast<size_t>(k_tail) <= o.tail_keep.size() &&
                o.tail_keep[static_cast<size_t>(k_tail - 1)] > 0 &&
                e.epoch.n > o.tail_keep[static_cast<size_t>(k_tail - 1)])
                e.epoch.n = o.tail_keep[static_cast<size_t>(k_tail - 1)];
            if (bad && (o.keep > 0 || !o.offs.empty()))
            {
                if (o.keep > 0 && e.epoch.n > o.keep)
                    e.epoch.n = o.keep;
                for (size_t k = 0; k < o.offs.size() && static_cast<int>(k) < e.epoch.n; ++k)
                    e.epoch.obs[o.offs_at_end ? e.epoch.n - 1 - static_cast<int>(k) : static_cast<int>(k)].rate_mps +=
                        o.offs[k];
            }
            due.push_back(e);
        }
        while (!due.empty() && t64 - due.front().mcu_us >= 200000)
        {
            sh.onEpoch(due.front());
            due.erase(due.begin());
        }
    }
    for (int i = 0; i < 4; ++i)
        run.q_end[i] = sh.filter().quat()[i];
    run.st = sh.stats();
    return run;
}

// c30's T+1, as the rig's LC86G gave it losing lock in the boost: eight
// satellites, four Dopplers 40-62 m/s off (the gate refuses them at the
// epoch's prior), one 12 m/s off (it passes, and it is wrong), three good;
// and nothing after it.
ScreenFlight c30Like()
{
    ScreenFlight o;
    o.keep = 8;
    o.offs = {48.0, -55.0, 62.0, 40.0, 12.0};
    o.lost_after = true;
    return o;
}

}  // namespace

TEST(RawGnssShadow, TheBoostScreenDropsAnEpochWhoseDopplersTheGateMostlyRefuses)
{
    // A c30-like epoch at T+1 (10 g), the sky lost after it: the screen
    // gates its 8 Dopplers at the prior, refuses 4, and drops it whole -- no
    // pseudorange or Doppler fused, not counted applied, the flight then
    // what it is with that epoch never sent. Unscreened, the update's own
    // gate refuses the same four and lets the fifth, 12 m/s off, turn the
    // heading for the rest of the flight. The epoch at T+0 is a boost epoch
    // too (the IMU's peak since the epoch before it is the boost's), and
    // passes.
    const ScreenRun screened = flyScreen(c30Like());
    ScreenFlight none = c30Like();
    none.drop_bad = true;
    const ScreenRun without = flyScreen(none);
    ScreenFlight off = c30Like();
    off.screen = RawGnssShadow::kScreenOff;
    const ScreenRun unscreened = flyScreen(off);

    ASSERT_TRUE(screened.bad_closed);
    EXPECT_TRUE(screened.bad.screen_dropped);
    EXPECT_EQ(screened.bad.screen_rr, 8);
    EXPECT_EQ(screened.bad.screen_refused, 4);
    EXPECT_EQ(screened.bad.used_pr, 0);
    EXPECT_EQ(screened.bad.used_rr, 0);
    EXPECT_EQ(screened.st.boost_screened, 2u);
    EXPECT_EQ(screened.st.boost_dropped, 1u);
    EXPECT_EQ(screened.st.boost_dropped_dry, 0u);       // the prior's gate dropped it: not worked through
    EXPECT_EQ(screened.st.boost_last_dry_used, -1);
    EXPECT_EQ(screened.st.epochs_applied + 1, unscreened.st.epochs_applied);
    // as if it never came
    EXPECT_LT(attErrDeg(screened.q_end, without.q_end), 0.01);
    // unscreened: the gate takes the fifth
    ASSERT_TRUE(unscreened.bad_closed);
    EXPECT_FALSE(unscreened.bad.screen_dropped);
    EXPECT_EQ(unscreened.st.boost_screened, 0u);
    EXPECT_GE(unscreened.bad.rejected_rr, 4);
    EXPECT_GT(unscreened.bad.used_rr, 0);
    EXPECT_LT(attErrDeg(screened.q_end, screened.q_true), 0.5);
    EXPECT_GT(attErrDeg(unscreened.q_end, unscreened.q_true), 5.0);   // 10.1 deg, all of it heading
}

TEST(RawGnssShadow, TheBoostScreenKeepsAnEpochWithUnderHalfRefused)
{
    // Three of eight far off: under half at the prior and worked through,
    // the epoch is fused, and the update's own gate refuses the three.
    ScreenFlight o = c30Like();
    o.offs = {48.0, -55.0, 62.0};
    const ScreenRun run = flyScreen(o);
    ASSERT_TRUE(run.bad_closed);
    EXPECT_EQ(run.bad.screen_rr, 8);
    EXPECT_EQ(run.bad.screen_refused, 3);
    EXPECT_EQ(run.bad.screen_seq_refused, 3);           // worked through: the same three
    EXPECT_EQ(run.bad.screen_seq_used, 5);
    EXPECT_FALSE(run.bad.screen_dropped);
    EXPECT_EQ(run.st.boost_dropped, 0u);
    EXPECT_EQ(run.st.boost_screened, 2u);
    EXPECT_EQ(run.bad.used_pr, 8);
    EXPECT_EQ(run.bad.rejected_rr, 3);
    EXPECT_EQ(run.bad.used_rr, 5);
    EXPECT_LT(attErrDeg(run.q_end, run.q_true), 1.0);
}

TEST(RawGnssShadow, TheBoostScreenNeverActsBelowItsThreshold)
{
    // The same epoch in a 1.2 g climb (the IMU's peak never past 2 g): not
    // screened, fused, the update's gate alone refusing what it refuses.
    ScreenFlight o = c30Like();
    o.boost_mps2 = 12.0;
    const ScreenRun run = flyScreen(o);
    ASSERT_TRUE(run.bad_closed);
    EXPECT_EQ(run.st.boost_screened, 0u);
    EXPECT_EQ(run.st.boost_dropped, 0u);
    EXPECT_EQ(run.bad.screen_rr, 0);
    EXPECT_FALSE(run.bad.screen_dropped);
    EXPECT_GT(run.bad.used_pr, 0);
    EXPECT_GE(run.bad.rejected_rr, 4);
}

TEST(RawGnssShadow, TheBoostScreenNeverActsAfterTheApogeeCall)
{
    // Past 2 g after the apogee call -- a drogue's snatch, the epoch after it
    // the carrier's first -- the screen never runs: here the call comes in
    // the boost (T+0.5), and the c30-like epoch at T+1 is fused as the
    // update's gate takes it. The epoch at T+0, before the call, is screened.
    ScreenFlight o = c30Like();
    o.apogee_s = 0.5;
    const ScreenRun run = flyScreen(o);
    ASSERT_TRUE(run.bad_closed);
    EXPECT_EQ(run.st.boost_screened, 1u);
    EXPECT_EQ(run.st.boost_dropped, 0u);
    EXPECT_EQ(run.bad.screen_rr, 0);
    EXPECT_FALSE(run.bad.screen_dropped);
    EXPECT_GT(run.bad.used_pr, 0);
}

TEST(RawGnssShadow, TheScreenAtZeroGJudgesEveryEpochBeforeTheApogeeCall)
{
    // boost_screen_g 0: every epoch before the apogee call is judged, whatever
    // the IMU read. The c30-like epoch in a 1.2 g climb, which a 2 g screen
    // never sees, is dropped whole; with the call before it (T+0.5) it is
    // fused as the update's gate takes it.
    ScreenFlight o = c30Like();
    o.boost_mps2 = 12.0;
    o.screen_g = 0.0;
    const ScreenRun run = flyScreen(o);
    ASSERT_TRUE(run.bad_closed);
    EXPECT_GE(run.st.boost_screened, 2u);
    EXPECT_EQ(run.st.boost_dropped, 1u);
    EXPECT_TRUE(run.bad.screen_dropped);
    EXPECT_EQ(run.bad.used_pr, 0);
    o.apogee_s = 0.5;
    const ScreenRun late = flyScreen(o);
    ASSERT_TRUE(late.bad_closed);
    EXPECT_EQ(late.st.boost_dropped, 0u);
    EXPECT_FALSE(late.bad.screen_dropped);
    EXPECT_GT(late.bad.used_pr, 0);
}

TEST(RawGnssShadow, OneBadFirstDopplerIsRefusedNotTheRest)
{
    // #1626 E2 through the shadow's job, the vertical check on (the
    // firmware's 20 m/s; its screen sets the order): in the coast, the epoch's
    // first Doppler in the receiver's order 10 m/s off. Nearest the epoch's
    // median first (orderRangeRates), it is fused last and refused, the rest
    // used, the attitude as true. In the receiver's order (rr_median_order
    // off) it is fused first and takes the drift (clk_drift_psd 100: a gain
    // near 1): at T+4 the other 14 are refused against it; at T+3 the rest
    // pass and it turns the attitude 2.7 deg. (1-3 m/s off, the gate after
    // the boost passes it in either order, and the order changes nothing.)
    ScreenFlight o;
    o.screen = RawGnssShadow::kScreenOff;
    o.vcheck = 20.0;
    o.offs = {10.0};
    for (double bad_s : {3.0, 4.0})
    {
        o.bad_s = bad_s;
        o.rr_median_order = true;
        const ScreenRun run = flyScreen(o);
        ASSERT_TRUE(run.bad_closed) << "T+" << bad_s;
        EXPECT_FALSE(run.bad.screen_dropped) << "T+" << bad_s;
        ASSERT_GE(run.bad.screen_rr, 10) << "T+" << bad_s;
        EXPECT_EQ(run.bad.rejected_rr, 1) << "T+" << bad_s;
        EXPECT_EQ(run.bad.used_rr, run.bad.screen_rr - 1) << "T+" << bad_s;
        EXPECT_LT(attErrDeg(run.q_end, run.q_true), 0.1) << "T+" << bad_s;   // 0.000-0.007
        o.rr_median_order = false;
        const ScreenRun off = flyScreen(o);
        ASSERT_TRUE(off.bad_closed) << "T+" << bad_s;
        EXPECT_EQ(off.bad.screen_rr, run.bad.screen_rr) << "T+" << bad_s;
        if (bad_s == 4.0)
        {
            EXPECT_GE(off.bad.rejected_rr, off.bad.screen_rr - 3);              // 14 of 15
            EXPECT_LE(off.bad.used_rr, 3);
        }
        else
            EXPECT_GT(attErrDeg(off.q_end, off.q_true), 1.0);                  // 2.7 deg
    }
}

TEST(RawGnssShadow, TheVerticalCheckDropsAStaleEpoch)
{
    // A receiver that lost its loops in the boost hands over the Dopplers of
    // one still on the pad: at T+1 the climb is ~90 m/s, and the epoch's
    // Dopplers agree on a velocity ~90 m/s down of the filter's. The vertical
    // check drops it whole -- the flight what it is with the epoch never sent.
    ScreenFlight o;
    o.screen = RawGnssShadow::kScreenOff;     // the vertical check alone
    o.vcheck = 20.0;
    o.bad_dv_ned[2] = 90.0;
    o.lost_after = true;
    const ScreenRun run = flyScreen(o);
    ScreenFlight none = o;
    none.drop_bad = true;
    const ScreenRun without = flyScreen(none);
    ASSERT_TRUE(run.bad_closed);
    EXPECT_GE(run.bad.screen_fit_n, 4);
    EXPECT_GT(run.bad.screen_dv_down_mps, 60.0f);
    EXPECT_TRUE(run.bad.screen_dropped);
    EXPECT_EQ(run.bad.used_pr, 0);
    EXPECT_EQ(run.bad.used_rr, 0);
    EXPECT_EQ(run.st.vert_dropped, 1u);
    EXPECT_EQ(run.st.boost_screened, 0u);
    EXPECT_LT(attErrDeg(run.q_end, without.q_end), 0.01);
    // off, the same epoch is fused as the update's gate takes it
    o.vcheck = 0.0;
    const ScreenRun off = flyScreen(o);
    ASSERT_TRUE(off.bad_closed);
    EXPECT_FALSE(off.bad.screen_dropped);
    EXPECT_EQ(off.st.vert_checked, 0u);
}

TEST(RawGnssShadow, TheVerticalCheckKeepsGoodEpochsAndAHorizontalDisagreement)
{
    // Every epoch with four Dopplers or more is judged, in every phase, and a
    // good one kept. A disagreement across the ground -- what a filter wrong
    // about its heading sees, the data right -- leaves the vertical alone:
    // kept, so such a filter is never locked out.
    ScreenFlight o;
    o.screen = RawGnssShadow::kScreenOff;
    o.vcheck = 20.0;
    const ScreenRun good = flyScreen(o);
    EXPECT_GE(good.st.vert_checked, 6u);
    EXPECT_EQ(good.st.vert_dropped, 0u);
    EXPECT_LT(std::fabs(good.st.vert_worst_dv_down), 2.0f);
    o.bad_dv_ned[0] = 15.0;
    const ScreenRun across = flyScreen(o);
    ASSERT_TRUE(across.bad_closed);
    EXPECT_GE(across.bad.screen_fit_n, 4);
    EXPECT_LT(std::fabs(across.bad.screen_dv_down_mps), 2.0f);
    EXPECT_FALSE(across.bad.screen_dropped);
    EXPECT_EQ(across.st.vert_dropped, 0u);
}

TEST(RawGnssShadow, TheVerticalCheckLeavesThinEpochsToTheBoostScreen)
{
    // Under four Dopplers there is no velocity to fit: the boost screen is
    // that epoch's only judge. The c30-like epoch cut to three satellites, two
    // of them 48 and 55 m/s off: unjudged by the vertical check, screened by
    // the boost screen and dropped.
    ScreenFlight o = c30Like();
    o.keep = 3;
    o.offs = {48.0, -55.0};
    o.vcheck = 20.0;
    const ScreenRun run = flyScreen(o);
    ASSERT_TRUE(run.bad_closed);
    EXPECT_EQ(run.bad.screen_fit_n, 0);
    EXPECT_EQ(run.st.boost_screened, 2u);         // T+0's too: every boost epoch is
    EXPECT_TRUE(run.bad.screen_dropped);
    EXPECT_EQ(run.st.boost_dropped, 1u);
    EXPECT_EQ(run.st.vert_dropped, 0u);
}

TEST(RawGnssShadow, TheBoostScreenStillJudgesABoostEpochTheVerticalCheckPasses)
{
    // An epoch that disagrees across the ground, 60 m/s sideways, passes the
    // vertical check (its fitted vertical is the filter's); in the boost the
    // boost screen still judges it, refuses half or more of its Dopplers and
    // drops it. Each check sees what the other misses. (30 m/s sideways, all
    // satellites agreeing, the boost's wide gate passes: a coherent error is
    // the boost screen's blind spot, as a stale receiver is.)
    ScreenFlight o;
    o.vcheck = 20.0;
    o.bad_dv_ned[1] = 60.0;
    o.lost_after = true;
    const ScreenRun run = flyScreen(o);
    ASSERT_TRUE(run.bad_closed);
    EXPECT_GE(run.bad.screen_fit_n, 4);
    EXPECT_LT(std::fabs(run.bad.screen_dv_down_mps), 2.0f);
    EXPECT_EQ(run.st.vert_dropped, 0u);
    EXPECT_GT(run.bad.screen_rr, 0);
    EXPECT_TRUE(run.bad.screen_dropped);
    EXPECT_EQ(run.st.boost_dropped, 1u);
}

TEST(RawGnssShadow, TheBoostScreenIsNotArmedByABoostLongPast)
{
    // A boost epoch is one whose start finds the IMU past 2 g within the last
    // 1.5 s, not since the epoch before: after a dropout from T+1.5 to T+4.5
    // the first epoch back (T+5, the boost 3.5 s gone) is not screened --
    // a filter that long without GNSS refuses its rows, and the screen would
    // drop the epoch that rights it. The boost's own epochs still are.
    ScreenFlight o = c30Like();
    o.keep = 8;
    o.offs = {12.0};
    o.lost_after = false;
    o.bad_s = 5.0;
    o.cut_from_s = 1.5;
    o.cut_to_s = 4.5;
    const ScreenRun run = flyScreen(o);
    ASSERT_TRUE(run.bad_closed);
    EXPECT_EQ(run.bad.screen_rr, 0);              // not screened
    EXPECT_FALSE(run.bad.screen_dropped);
    EXPECT_GT(run.bad.used_pr, 0);
    EXPECT_GE(run.st.boost_screened, 1u);         // the boost's epochs were
}

TEST(RawGnssShadow, TheVerticalCheckLeavesOutOneBadSatelliteAndKeepsTheEpoch)
{
    // One satellite gone stale among good ones (GTV's E13, 50-63 m/s off for
    // four epochs) would pull the epoch's fit: it is left out -- more than
    // four of its own 1-sigmas off the rest's fit -- the rest fitted again,
    // and the epoch kept for the per-row gate to refuse that satellite alone.
    ScreenFlight o;
    o.screen = RawGnssShadow::kScreenOff;     // the vertical check alone
    o.vcheck = 20.0;
    o.keep = 8;
    o.offs = {60.0};
    o.lost_after = true;
    const ScreenRun run = flyScreen(o);
    ASSERT_TRUE(run.bad_closed);
    EXPECT_EQ(run.bad.screen_fit_out, 1);
    EXPECT_EQ(run.bad.screen_fit_n, 7);
    EXPECT_LT(std::fabs(run.bad.screen_dv_down_mps), 2.0f);
    EXPECT_FALSE(run.bad.screen_dropped);
    EXPECT_EQ(run.st.vert_dropped, 0u);
    EXPECT_GT(run.bad.used_pr, 0);
}

TEST(RawGnssShadow, TheLatchHoldsOutAReceiverClosingAfterAVerticalDrop)
{
    // A receiver that lost its loops comes back over seconds: T+1 ~80 m/s
    // down of the filter's (dropped by the vertical check), then 12 and 8 m/s
    // (under vert_check_mps, so fused without the latch), then within 1. The
    // latch holds T+2 and T+3 out and T+4, back within vert_release_mps, is
    // fused: the attitude ends 0.17 deg off the truth's, against 1.1 with
    // the tail fused. (Not to the hundredth what never sending them gives:
    // the receiver's side still saw them, so T+4's relock ages differ.)
    ScreenFlight o;
    o.screen = RawGnssShadow::kScreenOff;     // the vertical check alone
    o.vcheck = 20.0;
    o.vrelease = 5.0;
    o.bad_dv_ned[2] = 80.0;
    o.tail_down = {12.0, 8.0, 1.0};
    const ScreenRun run = flyScreen(o);
    ASSERT_TRUE(run.bad_closed);
    EXPECT_TRUE(run.bad.screen_dropped);
    EXPECT_EQ(run.st.vert_dropped, 1u);
    EXPECT_EQ(run.st.vert_latched, 2u);
    EXPECT_LT(attErrDeg(run.q_end, run.q_true), 0.3);
    // with no latch the tail is fused: under 20 m/s, the vertical check passes it
    o.vrelease = 0.0;
    const ScreenRun off = flyScreen(o);
    EXPECT_EQ(off.st.vert_dropped, 1u);
    EXPECT_EQ(off.st.vert_latched, 0u);
    EXPECT_GT(off.st.epochs_applied, run.st.epochs_applied);
    EXPECT_GT(attErrDeg(off.q_end, off.q_true), 0.8);
}

TEST(RawGnssShadow, TheLatchHoldsOutThinEpochsUntilOneFitsBack)
{
    // After a vertical drop an epoch too thin to fit (under four Dopplers)
    // cannot show it is back: held out while the latch holds. The first epoch
    // that fits within vert_release_mps (T+4, every satellite) releases it.
    // These thin epochs were good, and holding them out costs next to nothing.
    ScreenFlight o;
    o.screen = RawGnssShadow::kScreenOff;
    o.vcheck = 20.0;
    o.vrelease = 5.0;
    o.bad_dv_ned[2] = 80.0;
    o.tail_down = {0.0, 0.0, 0.0};
    o.tail_keep = {3, 3, 0};
    const ScreenRun run = flyScreen(o);
    EXPECT_EQ(run.st.vert_dropped, 1u);
    EXPECT_EQ(run.st.vert_latched, 2u);
    o.vrelease = 0.0;
    const ScreenRun off = flyScreen(o);
    EXPECT_EQ(off.st.vert_latched, 0u);
    EXPECT_LT(std::fabs(attErrDeg(run.q_end, run.q_true) - attErrDeg(off.q_end, off.q_true)), 0.05);
    // a flight with no vertical drop never latches: its thin epochs are fused
    ScreenFlight clean = o;
    clean.bad_dv_ned[2] = 0.0;
    const ScreenRun c = flyScreen(clean);
    EXPECT_EQ(c.st.vert_dropped, 0u);
    EXPECT_EQ(c.st.vert_latched, 0u);
}

TEST(RawGnssShadow, TheBoostScreenRunsInActByDefault)
{
    // kScreenAct, the default: in act only. Observe flies the epoch as the
    // update's gate takes it (GNSS barely reaches its attitude in a boost);
    // kScreenOn screens there too. The default judges boost epochs (2 g), and
    // the vertical check runs beside it at 20 m/s.
    EXPECT_EQ(RawGnssShadow::Config().boost_screen, RawGnssShadow::kScreenAct);
    EXPECT_DOUBLE_EQ(RawGnssShadow::Config().boost_screen_g, 2.0);
    EXPECT_DOUBLE_EQ(RawGnssShadow::Config().boost_screen_window_s, 1.5);
    EXPECT_DOUBLE_EQ(RawGnssShadow::Config().vert_check_mps, 20.0);
    EXPECT_DOUBLE_EQ(RawGnssShadow::Config().vert_release_mps, 5.0);
    ScreenFlight o = c30Like();
    o.mode = RawGnssShadow::kHeadingObserve;
    const ScreenRun obs = flyScreen(o);
    EXPECT_EQ(obs.st.boost_screened, 0u);
    EXPECT_EQ(obs.st.boost_dropped, 0u);
    o.screen = RawGnssShadow::kScreenOn;
    const ScreenRun on = flyScreen(o);
    EXPECT_EQ(on.st.boost_screened, 2u);
    EXPECT_EQ(on.st.boost_dropped, 1u);
}

TEST(RawGnssShadow, TheBoostScreenWorksTheEpochThroughForWhatThePriorsGatePasses)
{
    // Four good Dopplers, then four 20 m/s off: at the epoch's prior the gate
    // is wide -- the boost's velocity and act's opened heading -- and passes
    // all eight; worked through on the scratch copy, each update shrinks it
    // and the last four are refused: half, and the epoch is dropped whole --
    // the flight what it is with the epoch never sent, the filter untouched by
    // the copy's work. As the offline replay's majority check, which worked
    // the epoch and counted (c30-like draws: 3 of 7 refused at the prior, 4-5
    // worked through).
    ScreenFlight o;
    o.keep = 8;
    o.offs = {20.0, -20.0, 20.0, -20.0};
    o.offs_at_end = true;
    o.lost_after = true;
    const ScreenRun run = flyScreen(o);
    ScreenFlight none = o;
    none.drop_bad = true;
    const ScreenRun without = flyScreen(none);
    ASSERT_TRUE(run.bad_closed);
    EXPECT_EQ(run.bad.screen_rr, 8);
    EXPECT_EQ(run.bad.screen_refused, 0);
    EXPECT_EQ(run.bad.screen_seq_refused, 4);
    EXPECT_EQ(run.bad.screen_seq_used, 4);
    EXPECT_TRUE(run.bad.screen_dropped);
    EXPECT_EQ(run.bad.used_pr, 0);
    EXPECT_EQ(run.bad.used_rr, 0);
    EXPECT_EQ(run.st.boost_dropped, 1u);
    EXPECT_EQ(run.st.boost_dropped_dry, 1u);
    EXPECT_LT(attErrDeg(run.q_end, without.q_end), 0.01);
    // 18 m/s off: two refused worked through, under half: kept and fused
    o.offs = {18.0, -18.0, 18.0, -18.0};
    const ScreenRun kept = flyScreen(o);
    EXPECT_EQ(kept.bad.screen_refused, 0);
    EXPECT_EQ(kept.bad.screen_seq_refused, 2);
    EXPECT_FALSE(kept.bad.screen_dropped);
    EXPECT_EQ(kept.bad.used_pr, 8);
    EXPECT_EQ(kept.bad.used_rr, 6);
    EXPECT_EQ(kept.st.boost_dropped, 0u);
}


// ---------------------------------------------------------------- the spinning body (the windup study)

namespace
{

constexpr double kLambdaL1 = 299792458.0 / GNSS_FREQ_L1_HZ;
constexpr double kLambdaB1I = 299792458.0 / 1561.098e6;
constexpr double kLambdaL5 = 299792458.0 / GNSS_FREQ_L5_HZ;

struct SpinOpts
{
    double rev_s = 10.0;        // the roll from ignition, rev/s about the nose
    double spinup_rev_s2 = 0.0; //   or (> 0) a spin-up from ignition instead: this many rev/s more each second
    double k_true = 0.99;       // the wind-up the Dopplers carry (cycles a turn)
    double k_fix = 0.0;         // RawGnssShadow::Config::windup_k
    bool   monitor = false;     //   windup_monitor
    bool   gal_b1i = false;     // Galileo's Dopplers on B1I's wavelength too (the golden sky has one BeiDou: three more
                                // on the second wavelength)
    uint8_t dv_check = 0;       // RawGnssShadow::kDv*
    uint8_t dv_lever_mode = 0;
    double dv_lever_radial_m = 0.0;
    double sigma_rr = 0.05;     // the sky's Doppler noise
    double pair_lag_s = 0.0;    // > 0: every epoch handed over in pairs (the Dopplers in pairs, exp/v9-dop-avg), its
                                // Dopplers this much further back (RawGnssEKFParams::rr_pair_lag_s)
    double lag_l5_s = 0.0;      // RawGnssEKFParams::rr_lag_l5_s
    int    l5 = 0;              // 1: each GPS and Galileo satellite's L5-band Doppler too, lag_l5_s before its L1-band
                                // one, with the wind-up it had then at its own wavelength; 2: those alone
    bool   geom = false;        // RawGnssShadow::Config::windup_geom
    bool   settled = false;     // the L5-band Dopplers marked settled (RawMeas::rr_settled) and measured, with their
                                // wind-up, at the L1 band's instant
};

struct SpinRun
{
    RawGnssShadow::Stats st;
    double drift_end = 0.0;     // the filter's clock drift at the end, m/s
    double drift_true = 0.0;
    float  lever_last = 0.0f;   // the change check's lever allowance, its last epoch's
    double te_last = 0.0;       // the last epoch handed over: its tag, s of MCU time from the start
};

// Beside each GPS and Galileo row of a built epoch, its L5-band Doppler: the row again with e5's rate for e1's. alone:
// the L1 band's Dopplers left out. settled: marked as RawMeas::rr_settled.
void addL5Rows(const gnss_raw::RawEpoch& e1, const gnss_raw::RawEpoch& e5, bool alone, bool settled,
               gnss_raw::BuiltEpoch& b)
{
    const int n = b.n;
    for (int k = 0; k < n; ++k)
    {
        gnss_raw::RawMeas m = b.meas[k];
        if (alone)
            b.meas[k].has_rr = false;
        for (int j = 0; j < e1.n && m.sys != GNSS_SYS_BDS; ++j)
            if (e1.obs[j].sys == m.sys && e1.obs[j].prn == m.prn)
            {
                m.rr += e5.obs[j].rate_mps - e1.obs[j].rate_mps;
                m.band = gnss_raw::kBandL5;
                m.rr_settled = settled;
                m.has_pr = false;
                b.lock_age_s[b.n] = b.lock_age_s[k];
                b.meas[b.n++] = m;
                break;
            }
    }
}

// flyCarrier's pad and boost, the carrier off, rolling at o.rev_s from ignition, each epoch's Dopplers carrying the
// wind-up of an antenna on the nose (RawGnssWindup.h's rollRate, each system's wavelength: GPS and Galileo L1/E1's,
// BeiDou B1I's), the covariance's
// attitude transition exact (the first order's is its own test)
SpinRun flySpin(const SpinOpts& o, double t_end = 12.0)
{
    double lat, lon, h;
    ecef_to_geo(kGoldenRmRx, &lat, &lon, &h);
    double r0[3];
    geo_to_ecef(lat, lon, h, r0);
    const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
    auto nedToEcefVec = [&](const double n[3], double out[3]) {
        const double e[3] = {n[1], n[0], -n[2]};
        out[0] = -so * e[0] - sl * co * e[1] + cl * co * e[2];
        out[1] = co * e[0] - sl * so * e[1] + cl * so * e[2];
        out[2] = cl * e[1] + sl * e[2];
    };
    RawGnssShadow::Config cfg = primaryCfg();
    cfg.external_build = true;
    cfg.meas.troposphere = false;
    cfg.ekf.cr_mode = gnss_raw::kCarrierOff;
    cfg.meas.carrier = false;
    cfg.ekf.att_exact = true;
    cfg.windup_k = o.k_fix;
    cfg.windup_geom = o.geom;
    cfg.windup_monitor = o.monitor;
    cfg.dv_check = o.dv_check;
    cfg.dv_lever_mode = o.dv_lever_mode;
    cfg.dv_lever_radial_m = o.dv_lever_radial_m;
    cfg.ekf.rr_pair_lag_s = o.pair_lag_s;
    cfg.ekf.rr_lag_l5_s = o.lag_l5_s;
    if (o.gal_b1i)
        cfg.ekf.cr_carrier_hz[GNSS_SYS_GAL] = 1561.098e6;
    RawGnssShadow sh(cfg);
    gnss_raw::RawGnssMeasStage stage(RawGnssShadow::stageConfig(cfg));
    gnss_raw::BuiltEpoch built;
    for (int i = 0; i < kGoldenRmEphN; ++i)
    {
        sh.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
        stage.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
    }
    CarrierSky sky(cfg.meas);
    sky.tow0 = goldenEpochs()[0].epoch.tow_s;
    sky.sigma_rr = o.sigma_rr;
    sky.wind_cyc_s = 0.0;
    ShadowSeed seed = padSeed(kT0, lat, lon, h);
    const float q_up[4] = {float(std::cos(kPi / 4)), 0.0f, float(std::sin(kPi / 4)), 0.0f};   // body x up
    for (int i = 0; i < 4; ++i)
        seed.quat[i] = q_up[i];
    sh.onSeed(seed);
    const double t_ign = 4.0, t_det = 4.1, dt = 0.005, rr_lag = cfg.ekf.rr_lag_s + o.pair_lag_s;
    const double p = o.rev_s * 2.0 * kPi;
    // the roll rate at time at (rad/s); a spin-up's rate grows from ignition
    auto rollAt = [&](double at) {
        return at > t_ign ? (o.spinup_rev_s2 > 0.0 ? o.spinup_rev_s2 * 2.0 * kPi * (at - t_ign) : p) : 0.0;
    };
    double te_last = 0.0;
    double p_ned[3] = {}, v_ned[3] = {};
    std::vector<std::array<double, 3>> vel_hist;
    int next_epoch = 1;
    std::vector<TimedRawEpoch> due;
    std::vector<gnss_raw::RawEpoch> due_l5;     // beside each: the same satellites' L5-band Dopplers
    for (double t = dt; t <= t_end + 1e-9; t += dt)
    {
        double a_n[3] = {0.0, 0.0, 0.0};
        double fx = kG;
        if (t > t_ign)
        {
            fx = t <= t_ign + 2.0 ? 3.0 * kG : 0.0;
            a_n[2] = -fx + kG;
        }
        for (int i = 0; i < 3; ++i)
        {
            p_ned[i] += v_ned[i] * dt + 0.5 * a_n[i] * dt * dt;
            v_ned[i] += a_n[i] * dt;
        }
        vel_hist.push_back({v_ned[0], v_ned[1], v_ned[2]});
        ShadowImu s{};
        const int64_t t64 = kT0 + static_cast<int64_t>(std::llround(t * 1e6));
        s.time_us = static_cast<uint32_t>(t64);
        s.acc[0] = float(fx);
        const bool spinning = t > t_ign;
        s.gyro[0] = spinning ? float(o.spinup_rev_s2 > 0.0 ? rollAt(t - 0.5 * dt) : p) : 0.0f;   // the step's mean
        s.flags = t < t_ign ? gnss_raw::kShadowLevel : (t >= t_det ? gnss_raw::kShadowInFlight : 0);
        sh.onImu(s, t64);
        if (t + 1e-9 >= next_epoch)
        {
            auto velAgo = [&](double lag_s) {
                const size_t steps = static_cast<size_t>(std::lround(lag_s / dt));
                return vel_hist[vel_hist.size() > steps ? vel_hist.size() - 1 - steps : 0];
            };
            const auto vl = velAgo(rr_lag);
            double dr[3], r[3], vlag_e[3];
            nedToEcefVec(p_ned, dr);
            nedToEcefVec(vl.data(), vlag_e);
            for (int i = 0; i < 3; ++i)
                r[i] = r0[i] + dr[i];
            TimedRawEpoch e;
            e.epoch = sky.epoch(sky.tow0 + next_epoch, r, vlag_e);
            // the antenna's wind-up at the Doppler's instant (rr_lag before the tag): range-like, each system's
            // wavelength
            const bool spun = t - rr_lag > t_ign;
            for (int j = 0; j < e.epoch.n; ++j)
            {
                gnss_raw::RawObs& ob = e.epoch.obs[j];
                const double lam = ob.sys == GNSS_SYS_BDS || (o.gal_b1i && ob.sys == GNSS_SYS_GAL) ? kLambdaB1I
                                                                                                     : kLambdaL1;
                if (spun)
                    ob.rate_mps += gnss_raw::windup::rollRate(lam, o.k_true,
                                                              o.spinup_rev_s2 > 0.0 ? rollAt(t - rr_lag) : p);
            }
            e.mcu_us = t64;
            e.gps_week = kGoldenWeek;
            e.rr_paired = o.pair_lag_s > 0.0 ? 1 : 0;
            if (o.l5 != 0)
            {
                const double lag5 = rr_lag + (o.settled ? 0.0 : o.lag_l5_s);
                nedToEcefVec(velAgo(lag5).data(), vlag_e);
                gnss_raw::RawEpoch e5 = sky.epoch(sky.tow0 + next_epoch, r, vlag_e);
                for (int j = 0; j < e5.n; ++j)
                    e5.obs[j].rate_mps += gnss_raw::windup::rollRate(kLambdaL5, o.k_true, rollAt(t - lag5));
                due_l5.push_back(e5);
            }
            due.push_back(e);
            next_epoch++;
        }
        while (!due.empty() && t64 - due.front().mcu_us >= 200000)
        {
            te_last = static_cast<double>(due.front().mcu_us - kT0) * 1e-6;
            if (o.l5 == 0)
                offerBuilt(sh, stage, due.front(), built);
            else
            {
                gnss_raw::ShadowNav nav;
                sh.navState(nav);
                if (stage.offer(due.front(), nav, built))
                {
                    addL5Rows(due.front().epoch, due_l5.front(), o.l5 == 2, o.settled, built);
                    sh.onBuilt(built);
                }
                due_l5.erase(due_l5.begin());
            }
            due.erase(due.begin());
        }
    }
    SpinRun run;
    run.st = sh.stats();
    run.drift_end = static_cast<double>(sh.filter().clockDrift());
    run.drift_true = sky.drift_mps;
    run.lever_last = sh.stats().dv_last_lever_mps;
    run.te_last = te_last;
    return run;
}

}  // namespace

TEST(RawGnssShadow, AtTenRevsASecondTheClockDriftTakesTheWindupUnlessItIsTakenOff)
{
    // An antenna on the nose rolling at 10 rev/s winds every L1/E1 Doppler by -k lambda p / 2pi = -1.88 m/s. Off
    // (the Beetle's and RC3's filter), the clock drift takes it: it reads the true drift plus that. With windup_k
    // the gyro's roll takes it off each Doppler first, and the drift reads the receiver's own. That pins the sign
    // end to end: taken off the wrong way, the drift would be off by twice the wind-up.
    SpinOpts o;
    const SpinRun off = flySpin(o);
    o.k_fix = 0.99;
    const SpinRun on = flySpin(o);
    const double wu = gnss_raw::windup::rollRate(kLambdaL1, 0.99, 10.0 * 2.0 * kPi);
    EXPECT_NEAR(wu, -1.884, 0.002);
    EXPECT_NEAR(off.drift_end, off.drift_true + wu, 0.05);
    EXPECT_NEAR(on.drift_end, on.drift_true, 0.05);
    EXPECT_EQ(off.st.windup_epochs, 0u);
    EXPECT_GE(on.st.windup_epochs, 7u);
    EXPECT_EQ(on.st.windup_misses, 0u);
    EXPECT_NEAR(on.st.windup_last_p_rps, 10.0 * 2.0 * kPi, 1e-3);
    EXPECT_NEAR(on.st.windup_last_l1_mps, -wu, 1e-3);
}

TEST(RawGnssShadow, ThroughASpinUpTheWindupIsTakenAtTheDopplersOwnInstant)
{
    // The roll spinning up from ignition at 1 rev/s more each second (about 7 rev/s by the last epoch), each
    // epoch's Dopplers carrying the wind-up at their own instant, rr_lag_s (55.5 ms) before the tag. The correction
    // reads the gyro's roll there: the last epoch's rate is the gyro's at te - rr_lag_s, within its 10 ms filter step
    // (0.063 rad/s), where read at the tag it would be 0.35 rad/s off and a quarter second late 1.6. With the
    // correction, the clock drift stays the receiver's own through the ramp.
    SpinOpts o;
    o.spinup_rev_s2 = 1.0;
    o.k_fix = 0.99;
    const SpinRun on = flySpin(o);
    const double a = 2.0 * kPi, lag = gnss_raw::RawGnssEKFParams().rr_lag_s;
    EXPECT_NEAR(lag, 0.0555, 1e-9);
    EXPECT_NEAR(on.te_last, 11.0, 1e-3);
    EXPECT_GE(on.st.windup_epochs, 7u);
    EXPECT_EQ(on.st.windup_misses, 0u);
    EXPECT_NEAR(on.st.windup_last_p_rps, a * (on.te_last - lag - 4.0), a * 0.01);
    EXPECT_NEAR(on.drift_end, on.drift_true, 0.05);
}

// The wind-up with the Dopplers in pairs (the bench integration,
// exp/v9-moredata-bench): an epoch handed over in pairs has its Dopplers the
// pair's mean, at the pair's middle, rr_pair_lag_s (25 ms) further back, and
// so has their wind-up. Through the same spin-up the correction reads the
// gyro's roll there, at te - rr_lag_s - rr_pair_lag_s, where read at rr_lag_s
// alone it would be 0.16 rad/s off; the epoch is built in the GNSS task, so
// its pairs mark is set before the wind-up reads it.
TEST(RawGnssShadow, ThroughASpinUpAnEpochInPairsHasItsWindupTakenAtThePairsMiddle)
{
    SpinOpts o;
    o.spinup_rev_s2 = 1.0;
    o.k_fix = 0.99;
    o.pair_lag_s = 0.025;
    const SpinRun on = flySpin(o);
    const double a = 2.0 * kPi, lag = gnss_raw::RawGnssEKFParams().rr_lag_s + 0.025;
    EXPECT_NEAR(on.te_last, 11.0, 1e-3);
    EXPECT_GE(on.st.windup_epochs, 7u);
    EXPECT_EQ(on.st.windup_misses, 0u);
    EXPECT_NEAR(on.st.windup_last_p_rps, a * (on.te_last - lag - 4.0), a * 0.01);
    EXPECT_NEAR(on.drift_end, on.drift_true, 0.05);
}

TEST(RawGnssShadow, ThroughASpinUpAnL5BandDopplerHasItsWindupTakenAtItsOwnInstant)
{
    // An L5-band Doppler is measured rr_lag_l5_s before the L1 band's (the PX1105R's 40 ms here), and so is its
    // wind-up. At 2 rev/s more each second it had 0.02 m/s less then than at the L1 band's instant. With each taken
    // off as it was at its own instant the clock drift is that of the same flight without any wind-up, from both
    // bands' Dopplers and from the L5 band's alone, the epochs in pairs or not, from the roll or Wu's in full; the
    // rate logged is still the L1 band's.
    SpinOpts o;
    o.spinup_rev_s2 = 2.0;
    o.k_fix = 0.99;
    o.sigma_rr = 0.0005;
    o.lag_l5_s = 0.040;
    const double a = 2.0 * 2.0 * kPi;
    ASSERT_NEAR(gnss_raw::windup::rollRate(kLambdaL5, 0.99, a * o.lag_l5_s), -0.0202, 1e-4);
    for (const int l5 : {1, 2})
        for (const double pair_lag : {0.0, 0.025})
            for (const bool geom : {false, true})
            {
                SCOPED_TRACE(testing::Message() << "l5 " << l5 << ", pair lag " << pair_lag << ", geom " << geom);
                o.l5 = l5;
                o.pair_lag_s = pair_lag;
                o.geom = geom;
                const SpinRun on = flySpin(o, 9.0);
                SpinOpts n = o;
                n.k_true = n.k_fix = 0.0;
                const SpinRun none = flySpin(n, 9.0);
                const double lag = gnss_raw::RawGnssEKFParams().rr_lag_s + pair_lag;
                EXPECT_GE(on.st.windup_epochs, 5u);
                EXPECT_EQ(on.st.windup_misses, 0u);
                EXPECT_NEAR(on.st.windup_last_p_rps, a * (on.te_last - lag - 4.0), a * 0.01);
                EXPECT_NEAR(on.drift_end, none.drift_end, 0.004);   // the rate is held over each 10 ms step
            }
}

TEST(RawGnssShadow, ThroughASpinUpASettledL5BandDopplerHasItsWindupTakenAtTheL1BandsInstant)
{
    // An L5-band Doppler marked settled is taken at the L1 band's instant, with the wind-up it had then: off at its
    // own, 40 ms before, it would leave 0.02 m/s through this spin-up.
    SpinOpts o;
    o.spinup_rev_s2 = 2.0;
    o.k_fix = 0.99;
    o.sigma_rr = 0.0005;
    o.lag_l5_s = 0.040;
    o.settled = true;
    for (const int l5 : {1, 2})
        for (const bool geom : {false, true})
        {
            SCOPED_TRACE(testing::Message() << "l5 " << l5 << ", geom " << geom);
            o.l5 = l5;
            o.geom = geom;
            const SpinRun on = flySpin(o, 9.0);
            SpinOpts n = o;
            n.k_true = n.k_fix = 0.0;
            const SpinRun none = flySpin(n, 9.0);
            EXPECT_NEAR(on.drift_end, none.drift_end, 0.004);
        }
}

TEST(RawGnssShadow, AnL5BandDopplerWhoseInstantTheHistoryNoLongerHoldsTakesTheL1BandsRate)
{
    // An L5-band lag past the 0.64 s the rates are kept for: the L1 band's instant is held and the L5 band's is not.
    // Its Dopplers have the wind-up of the L1 band's instant taken off, all of it at a steady 10 rev/s (2.5 m/s),
    // rather than none.
    SpinOpts o;
    o.k_fix = 0.99;
    o.lag_l5_s = 0.6;
    o.l5 = 2;
    const SpinRun on = flySpin(o, 9.0);
    o.k_true = o.k_fix = 0.0;
    const SpinRun none = flySpin(o, 9.0);
    EXPECT_GE(on.st.windup_epochs, 5u);
    EXPECT_EQ(on.st.windup_misses, 0u);
    EXPECT_NEAR(on.drift_end, none.drift_end, 0.004);
}

TEST(RawGnssShadow, TheMonitorReadsTheRollRateFromTwoWavelengthsAndSetsItAgainstTheGyro)
{
    // Galileo on a second wavelength (B1I's, 0.92 % longer): the Dopplers' wind-up differs between the systems by
    // 1.7 mm/s per rev/s, which the monitor fits for the roll rate (observe: nothing in the filter changes). At
    // 20 rev/s with quiet Dopplers it reads the gyro's rate; with the correction on it reads the same (what was
    // taken off, plus what is left); with a wind-up of k 0.9 under a k 0.99 correction, 10 % less.
    SpinOpts o;
    o.rev_s = 20.0;
    o.gal_b1i = true;
    o.monitor = true;
    o.sigma_rr = 0.0005;
    const double p = 20.0 * 2.0 * kPi;
    const SpinRun mon = flySpin(o);
    ASSERT_GE(mon.st.wumon_epochs, 6u);
    EXPECT_NEAR(mon.st.wumon_last_gyro_rps, p, 1e-3);
    EXPECT_NEAR(mon.st.wumon_last_p_rps, p, 0.05 * p);
    EXPECT_GT(mon.st.wumon_last_sig_rps, 0.0f);
    o.k_fix = 0.99;
    const SpinRun both = flySpin(o);
    EXPECT_NEAR(both.st.wumon_last_p_rps, p, 0.05 * p);
    // observing changes nothing the filter does
    SpinOpts q = o;
    q.monitor = false;
    const SpinRun plain = flySpin(q);
    EXPECT_EQ(plain.drift_end, both.drift_end);
    // a gyro that reads 10 % more than the wind-up says
    o.k_true = 0.9;
    const SpinRun lo = flySpin(o);
    EXPECT_NEAR(lo.st.wumon_last_p_rps, 0.9 / 0.99 * p, 0.05 * p);
    EXPECT_LT(lo.st.wumon_dp_rps, -0.05 * p);
}

TEST(RawGnssShadow, TheChangeChecksLeverAllowanceTakesTheNosesTurnNotTheRoll)
{
    // A roll about the nose does not move an antenna on the nose's axis. The change check's allowance on the whole
    // rate (dv_lever_mode 0) gives 0.3 m x |w|^2 dt: a thousand m/s an epoch at 10 rev/s, nothing left to judge.
    // On the nose's own turn (1) it is what the nose turned (nothing, here: it points up throughout), and with a
    // radial bound, the bound at twice its speed: 1 cm, 1.3 m/s.
    SpinOpts o;
    o.k_fix = 0.99;
    o.dv_check = RawGnssShadow::kDvObserve;
    const SpinRun whole = flySpin(o);
    o.dv_lever_mode = 1;
    const SpinRun nose = flySpin(o);
    o.dv_lever_radial_m = 0.01;
    const SpinRun radial = flySpin(o);
    EXPECT_GE(whole.st.dv_checks, 5u);
    EXPECT_GT(whole.lever_last, 100.0f);
    EXPECT_LT(nose.lever_last, 0.05f);
    EXPECT_LT(radial.lever_last, 1.4f);
    EXPECT_GT(radial.lever_last, 1.0f);
}

// ------------------------------------- the descent without the IMU (Config::descent_imu_free)

TEST(RawGnssShadow, TheDescentGoesImuFreeAtTheApogeeCallInFlightAndKeepsTheBarometer)
{
    // Under the chute the IMU reads 15 m/s^2 up too strong for 5 s (a tilt the
    // filter lost, as on the 2026-10-24 Goblin) while the barometer holds 0 m.
    // As before, the filter believes the IMU, its vertical speed passes the
    // port hold's 21 m/s and the barometer is held out: the vertical runs away.
    // In the IMU-free descent the velocity is the barometer's and GNSS's alone.
    for (int on = 0; on < 2; ++on)
    {
        RawGnssShadow::Config cfg = primaryCfg();
        cfg.descent_imu_free = on != 0;
        RawGnssShadow sh(cfg);
        sh.onSeed(padSeed(kT0));
        int64_t t = feedFlight(sh, kT0, 12.0, 0.0f, gnss_raw::kShadowLevel, true);   // the pad: the offset learned
        ASSERT_TRUE(sh.running());
        // an apogee call on the ground is no descent
        t = feedFlight(sh, t, 0.5, 0.0f, gnss_raw::kShadowLevel | gnss_raw::kShadowApogee, true);
        EXPECT_FALSE(sh.filter().imuFree());
        // nor is the flight before it
        t = feedFlight(sh, t, 3.0, 0.0f, gnss_raw::kShadowInFlight, true);
        EXPECT_FALSE(sh.filter().imuFree());
        EXPECT_EQ(sh.stats().imu_free, 0);
        t = feedFlight(sh, t, 0.1, 0.0f, gnss_raw::kShadowInFlight | gnss_raw::kShadowApogee, true);
        EXPECT_EQ(sh.filter().imuFree(), on != 0);
        EXPECT_EQ(sh.stats().imu_free, on);
        if (on)
            EXPECT_NEAR(sh.stats().imu_free_t, static_cast<double>(t - kT0) * 1e-6 + static_cast<double>(kT0) * 1e-6,
                        0.11);
        const double h0 = sh.filter().lla()[2];
        const uint32_t held = sh.stats().baro_held;
        t = feedFlight(sh, t, 5.0, 15.0f, gnss_raw::kShadowInFlight | gnss_raw::kShadowApogee, true);
        ASSERT_TRUE(sh.running());
        const float vd = sh.filter().velNed()[2];
        std::printf("IMU-free %d: vd %+.1f m/s, height %+.1f m, barometer held %u\n", on, vd,
                    sh.filter().lla()[2] - h0, sh.stats().baro_held - held);
        if (on)
        {
            EXPECT_LT(std::fabs(vd), 1.0f);
            EXPECT_LT(std::fabs(sh.filter().lla()[2] - h0), 3.0);
            EXPECT_EQ(sh.stats().baro_held, held);
        }
        else
        {
            EXPECT_LT(vd, -20.0f);
            EXPECT_GT(sh.stats().baro_held, held);
        }
        // landed, it stays IMU-free (the zero-velocity updates hold it) until the next start
        t = feedFlight(sh, t, 1.0, 0.0f, gnss_raw::kShadowLanded | gnss_raw::kShadowLevel | gnss_raw::kShadowApogee, true);
        EXPECT_EQ(sh.filter().imuFree(), on != 0);
    }
}

TEST(RawGnssShadow, TheImuFreeDescentNeedsGnssOrTheBarometerToHoldItsVelocity)
{
    // The mode holds its velocity on GNSS and the barometer alone. With
    // neither -- no GNSS, and above the barometer's floor or under the
    // transonic lockout no barometer (the V10's rig run rs2) -- it would hold
    // whatever velocity it had while the rocket fell: the IMU-coupled filter
    // navigates instead (imu_free_gnss_s, 2 s), and the mode comes when one of
    // them does and goes again when both are gone. 0 keeps the old rule: from
    // the apogee call on whatever.
    for (double window : {2.0, 0.0})
    {
        SCOPED_TRACE(testing::Message() << "imu_free_gnss_s " << window);
        RawGnssShadow::Config cfg = primaryCfg();
        cfg.descent_imu_free = true;
        cfg.imu_free_gnss_s = window;
        RawGnssShadow sh(cfg);
        sh.onSeed(padSeed(kT0));
        int64_t t = feedFlight(sh, kT0, 12.0, 0.0f, gnss_raw::kShadowLevel, true);   // the pad: the offset learned
        ASSERT_TRUE(sh.running());
        ASSERT_GT(sh.stats().baro_fused, 0u);
        // 3 s of flight with no barometer (and no GNSS), then the apogee call
        t = feedFlight(sh, t, 3.0, 0.0f, gnss_raw::kShadowInFlight, false);
        const uint8_t desc = gnss_raw::kShadowInFlight | gnss_raw::kShadowApogee;
        t = feedFlight(sh, t, 0.5, 0.0f, desc, false);
        EXPECT_EQ(sh.filter().imuFree(), window <= 0.0);
        if (window <= 0.0)
            continue;
        EXPECT_EQ(sh.stats().imu_free, 0);
        // the barometer back: into the mode
        t = feedFlight(sh, t, 1.0, 0.0f, desc, true);
        EXPECT_TRUE(sh.filter().imuFree());
        EXPECT_EQ(sh.stats().imu_free, 1);
        EXPECT_EQ(sh.stats().imu_free_exits, 0u);
        // a second without it: still in (the window is 2 s)
        t = feedFlight(sh, t, 1.0, 0.0f, desc, false);
        EXPECT_TRUE(sh.filter().imuFree());
        // past the window: out, the IMU-coupled filter's
        t = feedFlight(sh, t, 1.5, 0.0f, desc, false);
        EXPECT_FALSE(sh.filter().imuFree());
        EXPECT_EQ(sh.stats().imu_free, 0);
        EXPECT_EQ(sh.stats().imu_free_exits, 1u);
        // and in again with the barometer
        t = feedFlight(sh, t, 0.5, 0.0f, desc, true);
        EXPECT_TRUE(sh.filter().imuFree());
        EXPECT_EQ(sh.stats().imu_free_exits, 1u);
        ASSERT_TRUE(sh.running());
    }
}

// ------------------------------------- a chute's opening in the IMU-free descent (the vertical check's latch)

namespace
{

struct OpeningRun
{
    RawGnssShadow::Stats st;
    double err_max_event = 0.0; // the largest velocity error from the event's start (the opening, the stale epochs) on
    double catch_s = -1.0;      // after the opening ends: the velocity within 2 m/s from here on (-1: never)
    double err_max_late = 0.0;  // the largest velocity error from 3 s after the opening began to the end
    double err_end = 0.0;       //   and at the end
};

struct OpeningCase
{
    double v0 = 25.0;           // m/s down before the opening
    double t_open = 1.0;        // s it takes to 7 m/s down (and 3 m/s north)
    bool baro = true;           // a barometer at the true height, ten a second (the pad's at 0)
    double t_dep = 40.0;        // s of the run the opening starts at (34 s after launch: past baro_hold_max_s)
    double t_end = 52.0;
    // a stale receiver: from stale_from_s for stale_s, every epoch built as if
    // the rocket fell stale_dv_down m/s faster than it does (coherent, as a
    // receiver that lost its loops hands them over)
    double stale_from_s = -1.0;
    double stale_s = 0.0;
    double stale_dv_down = 0.0;
    SkyFault sky;               // and what becomes of its satellites
};

// The pad to 6 s, then a fall at g to v0 down, held there; at t_dep the
// opening; steady to t_end. The apogee call at 6.1 s (the descent IMU-free
// from there). Ten epochs a second from the synthetic sky, as the V10's.
// again: flown by this shadow, t0 s after its first flight's start (it stops
// at the gap, and starts over on the pad).
OpeningRun flyOpening(const OpeningCase& o, RawGnssShadow::Config cfg, RawGnssShadow* again = nullptr, double t0 = 0.0)
{
    double lat, lon, h;
    ecef_to_geo(kGoldenRmRx, &lat, &lon, &h);
    double r0[3];
    geo_to_ecef(lat, lon, h, r0);
    const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
    auto nedToEcefVec = [&](const double n[3], double out[3]) {
        const double e[3] = {n[1], n[0], -n[2]};
        out[0] = -so * e[0] - sl * co * e[1] + cl * co * e[2];
        out[1] = co * e[0] - sl * so * e[1] + cl * so * e[2];
        out[2] = cl * e[1] + sl * e[2];
    };
    cfg.descent_imu_free = true;
    cfg.meas.troposphere = false;
    std::unique_ptr<RawGnssShadow> own;
    if (!again)
        own = std::make_unique<RawGnssShadow>(cfg);
    RawGnssShadow& sh = again ? *again : *own;
    const int64_t t0_us = kT0 + static_cast<int64_t>(std::llround(t0 * 1e6));
    for (int i = 0; i < kGoldenRmEphN; ++i)
        sh.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
    SynthSky sky(cfg.meas);
    sh.onSeed(padSeed(t0_us, lat, lon, h));
    const double tow0 = goldenEpochs()[0].epoch.tow_s + t0;
    const double t_fall = 6.0, t_call = 6.1, dt = 0.002;
    double p_ned[3] = {}, v_ned[3] = {};
    std::vector<TimedRawEpoch> due;
    int next_epoch = 10;   // tenths of a second
    OpeningRun run;
    for (double t = dt; t <= o.t_end + 1e-9; t += dt)
    {
        double a_n[3] = {0.0, 0.0, 0.0};
        if (t > t_fall && t <= o.t_dep && v_ned[2] < o.v0)
            a_n[2] = std::min(kG, (o.v0 - v_ned[2]) / dt);
        else if (t > o.t_dep && t <= o.t_dep + o.t_open)
        {
            a_n[2] = (7.0 - o.v0) / o.t_open;
            a_n[0] = 3.0 / o.t_open;
        }
        for (int i = 0; i < 3; ++i)
        {
            p_ned[i] += v_ned[i] * dt + 0.5 * a_n[i] * dt * dt;
            v_ned[i] += a_n[i] * dt;
        }
        const int64_t t64 = t0_us + static_cast<int64_t>(std::llround(t * 1e6));
        ShadowImu s{};
        s.time_us = static_cast<uint32_t>(t64);
        s.acc[0] = static_cast<float>(a_n[0]);   // body = NED (level): f = a - g
        s.acc[1] = static_cast<float>(a_n[1]);
        s.acc[2] = static_cast<float>(a_n[2] - kG);
        s.flags = t < t_fall ? gnss_raw::kShadowLevel
                             : (t >= t_call ? gnss_raw::kShadowInFlight | gnss_raw::kShadowApogee
                                            : gnss_raw::kShadowInFlight);
        const long step = std::lround(t / dt);
        if (o.baro && step % 50 == 0)
            sh.onBaro(gnss_raw::ShadowBaro{static_cast<uint32_t>(t64), static_cast<float>(-p_ned[2])});
        sh.onImu(s, t64);
        if (t + 1e-9 >= next_epoch * 0.1)
        {
            double dr[3], r[3], v_e[3];
            nedToEcefVec(p_ned, dr);
            double v_built[3] = {v_ned[0], v_ned[1], v_ned[2]};
            if (o.stale_from_s >= 0.0 && t >= o.stale_from_s && t < o.stale_from_s + o.stale_s)
                v_built[2] += o.stale_dv_down;
            nedToEcefVec(v_built, v_e);
            for (int i = 0; i < 3; ++i)
                r[i] = r0[i] + dr[i];
            TimedRawEpoch e;
            e.epoch = sky.epoch(tow0 + next_epoch * 0.1, r, v_e);
            o.sky.apply(t, e.epoch);
            e.mcu_us = t64;
            e.gps_week = kGoldenWeek;
            due.push_back(e);
            next_epoch++;
        }
        while (!due.empty() && t64 - due.front().mcu_us >= 200000)
        {
            sh.onEpoch(due.front());
            due.erase(due.begin());
        }
        if (sh.running() && t > (o.stale_from_s >= 0.0 ? o.stale_from_s : o.t_dep))
        {
            const float* v = sh.filter().velNed();
            const double err = std::sqrt((v[0] - v_ned[0]) * (v[0] - v_ned[0]) + (v[1] - v_ned[1]) * (v[1] - v_ned[1]) +
                                         (v[2] - v_ned[2]) * (v[2] - v_ned[2]));
            if (err >= 2.0)
                run.catch_s = -1.0;
            else if (run.catch_s < 0.0)
                run.catch_s = t - (o.t_dep + o.t_open);
            if (t > o.t_dep + 3.0 && err > run.err_max_late)
                run.err_max_late = err;
            if (err > run.err_max_event)
                run.err_max_event = err;
            run.err_end = err;
        }
    }
    run.st = sh.stats();
    return run;
}

}  // namespace

TEST(RawGnssShadow, AChutesOpeningInTheImuFreeDescent)
{
    // A main's opening, v0 to 7 m/s down and 3 m/s north, 34 s after launch
    // (the barometer's port hold over), from about 2 g to 10 g, with the
    // barometer at the true height and without one, up to about 12 g. Before
    // vert_imu_free_release_s (0): with the barometer the latch lets go by
    // itself; without one, from 6.8 g on, GNSS stays out and the error stays
    // (40-92 m/s). With it (1 s, the gnss-sdr-dev image's): without the
    // barometer GNSS is back within about a second of the opening's end, and
    // nothing changes where the latch never held or the barometer judged.
    RawGnssShadow::Config before = primaryCfg();
    RawGnssShadow::Config after = primaryCfg();
    after.vert_imu_free_release_s = 1.0;
    for (const bool baro : {true, false})
        for (const auto& c : {std::make_pair(25.0, 1.0), std::make_pair(40.0, 0.8), std::make_pair(50.0, 0.8),
                              std::make_pair(60.0, 0.8), std::make_pair(80.0, 0.75), std::make_pair(100.0, 0.8)})
        {
            OpeningCase o;
            o.v0 = c.first;
            o.t_open = c.second;
            o.baro = baro;
            const OpeningRun b = flyOpening(o, before);
            const OpeningRun a = flyOpening(o, after);
            const double g = (c.first - 7.0) / c.second / kG;
            std::printf("opening %.0f->7 m/s in %.2f s (%.1f g), baro %d: before caught %.2f s after (end %.2f m/s, "
                        "latched %u, IMU-free exits %u); after %.2f s (end %.2f, latched %u, released %u, exits %u)\n",
                        c.first, c.second, g, baro ? 1 : 0, b.catch_s, b.err_end, b.st.vert_latched,
                        b.st.imu_free_exits, a.catch_s, a.err_end, a.st.vert_latched, a.st.vert_imu_free_releases,
                        a.st.imu_free_exits);
            ASSERT_GE(a.catch_s, 0.0);
            // where the release acts: back within a second or so. With the
            // barometer it is the barometer's time, as before (1-3.4 s, and
            // not the same on every platform: the synthetic sky's noise is
            // the standard library's normal distribution)
            if (!baro)
                EXPECT_LE(a.catch_s, 1.5);
            EXPECT_LT(a.err_end, 0.5);
            EXPECT_EQ(a.st.imu_free_exits, 0u);
            if (baro || b.st.vert_dropped == 0)
            {
                // the barometer judges, or the latch never held: as before
                EXPECT_EQ(a.st.vert_imu_free_releases, 0u);
                EXPECT_EQ(a.catch_s, b.catch_s);
                EXPECT_EQ(a.st.epochs_applied, b.st.epochs_applied);
            }
            else
            {
                EXPECT_LT(b.catch_s, 0.0);            // before: never back
                EXPECT_GT(b.err_end, 30.0);
                EXPECT_EQ(a.st.vert_imu_free_releases, 1u);
            }
        }
}

// ── The vertical check's coast release (#1706, its own switch since #1767) ──

namespace
{

struct CoastCase
{
    double accel_scale = 1.12;  // the IMU's specific force in the boost, this much high
    double boost_mps2 = 40.0;   // up, for burn_s
    double burn_s = 5.0;
    double gnss_back_s = 2.5;   // after burnout: GNSS lost from ignition to here
    double t_end_after_bo = 17.0;
    // a reboot in the coast: the filter restored this long after burnout from
    // a velocity restore_stale_s old (the snapshot's, as main.cpp seeds it)
    double restore_after_bo = -1.0;
    double restore_stale_s = 3.0;
    // on the pad: from pad_dv_from_s to the launch, each epoch's vertical
    // pad_dv_mps off (a receiver coherently wrong while the rocket stands)
    double pad_dv_mps = 0.0;
    double pad_dv_from_s = 2.0;
    double t_launch = 6.0;
    double t_end = -1.0;        // the run's end (s), if not t_end_after_bo past burnout
    double call_after_bo = 1.0e9;   // the apogee call, this long after burnout: from there a steady fall
    bool baro = false;          // a barometer at the true height, ten a second (below its range's floor)
    // a stale receiver: from stale_from_s for stale_s, each epoch's vertical stale_dv_mps off (coherent)
    double stale_from_s = -1.0;
    double stale_s = 0.0;
    double stale_dv_mps = 0.0;
    // a receiver still settling when GNSS is back: each epoch's vertical
    // alternately jitter_mps off either way, for jitter_s after it is back
    double jitter_mps = 0.0;
    double jitter_s = 0.0;
    SkyFault sky;               // what becomes of the sky's satellites
};

struct CoastRun
{
    RawGnssShadow::Stats st;
    double err_at_back = 0.0;   // the filter's vertical velocity error when GNSS came back
    double err_end = 0.0;       //   and at the end
    double back_s = -1.0;       // after GNSS came back: the vertical within 1 m/s from here on (-1: never)
    double restored_at = -1.0;  // the run's time of the restore (-1: none)
    double release_after_bo = -1.0;   // the coast release's time after burnout (none: release_seen false)
    bool release_seen = false;
    double err_max_pad = 0.0;   // the largest vertical velocity error on the pad
    double err_max_stale = 0.0; // the largest from stale_from_s to the end
    double verr_max_back = 0.0; // the whole velocity's largest error from GNSS being back to the end
    double verr_end = 0.0;      //   and at the end
    int rr_at_release = 0;      // the Dopplers the epoch of the coast's first release gave the update
};

// The pad to 6 s; a boost of boost_mps2 for burn_s with the IMU reading
// accel_scale high and no GNSS from ignition; then a coast at g, still
// climbing at the end (no apogee, so never the IMU-free mode, unless
// call_after_bo gives the call: a steady fall from there), with no barometer
// (above its range). GNSS back gnss_back_s after burnout, ten epochs a second.
CoastRun flyCoast(const CoastCase& o, RawGnssShadow::Config cfg)
{
    double lat, lon, h;
    ecef_to_geo(kGoldenRmRx, &lat, &lon, &h);
    double r0[3];
    geo_to_ecef(lat, lon, h, r0);
    const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
    auto nedToEcefVec = [&](const double n[3], double out[3]) {
        const double e[3] = {n[1], n[0], -n[2]};
        out[0] = -so * e[0] - sl * co * e[1] + cl * co * e[2];
        out[1] = co * e[0] - sl * so * e[1] + cl * so * e[2];
        out[2] = cl * e[1] + sl * e[2];
    };
    cfg.meas.troposphere = false;
    auto make = [&]() {
        auto p = std::make_unique<RawGnssShadow>(cfg);
        for (int i = 0; i < kGoldenRmEphN; ++i)
            p->onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
        return p;
    };
    std::unique_ptr<RawGnssShadow> shp = make();
    SynthSky sky(cfg.meas);
    shp->onSeed(padSeed(kT0, lat, lon, h));
    const double tow0 = goldenEpochs()[0].epoch.tow_s;
    const double t_launch = o.t_launch, t_bo = t_launch + o.burn_s, dt = 0.002;
    const double t_restore = o.restore_after_bo >= 0.0 ? t_bo + o.restore_after_bo : 1.0e9;
    const double t_back = o.restore_after_bo >= 0.0 ? t_restore : t_bo + o.gnss_back_s;
    const double t_end = o.t_end > 0.0 ? o.t_end : t_bo + o.t_end_after_bo;
    double p_ned[3] = {}, v_ned[3] = {};
    std::vector<TimedRawEpoch> due;
    int next_epoch = 1;
    CoastRun run;
    bool noted_back = false;
    for (double t = dt; t <= t_end + 1e-9; t += dt)
    {
        double a_n[3] = {0.0, 0.0, 0.0};
        double scale = 1.0;
        if (t > t_launch && t <= t_bo)
        {
            a_n[2] = -o.boost_mps2;
            scale = o.accel_scale;
        }
        else if (t > t_bo)
            a_n[2] = t < t_bo + o.call_after_bo ? kG : 0.0;   // the coast: free fall
        for (int i = 0; i < 3; ++i)
        {
            p_ned[i] += v_ned[i] * dt + 0.5 * a_n[i] * dt * dt;
            v_ned[i] += a_n[i] * dt;
        }
        const int64_t t64 = kT0 + static_cast<int64_t>(std::llround(t * 1e6));
        if (t >= t_restore && run.restored_at < 0.0)
        {
            // the reboot: a new filter, restored in flight from a stale velocity
            double dr[3], r[3], la, lo, hh;
            nedToEcefVec(p_ned, dr);
            for (int i = 0; i < 3; ++i)
                r[i] = r0[i] + dr[i];
            ecef_to_geo(r, &la, &lo, &hh);
            ShadowSeed seed{};
            seed.time_us = static_cast<uint32_t>(t64);
            seed.lla[0] = la;
            seed.lla[1] = lo;
            seed.lla[2] = hh;
            seed.vel_ned[2] = static_cast<float>(v_ned[2] - kG * o.restore_stale_s);   // the climb's, that old
            seed.quat[0] = 1.0f;
            seed.restore = 1;
            shp = make();
            shp->onSeed(seed);
            run.restored_at = t;
        }
        RawGnssShadow& sh = *shp;
        // half a sample off the epochs' steps, so "fused within the window" is
        // the window's doing and not the same step's
        if (o.baro && std::lround(t / dt) % 50 == 25)
            sh.onBaro(gnss_raw::ShadowBaro{static_cast<uint32_t>(t64), static_cast<float>(-p_ned[2])});
        ShadowImu s{};
        s.time_us = static_cast<uint32_t>(t64);
        s.acc[2] = static_cast<float>((a_n[2] - kG) * scale);   // body = NED (level): f = a - g
        s.flags = t < t_launch ? gnss_raw::kShadowLevel : gnss_raw::kShadowInFlight;
        if (t >= t_bo + o.call_after_bo)
            s.flags |= gnss_raw::kShadowApogee;
        sh.onImu(s, t64);
        if (t + 1e-9 >= next_epoch * 0.1)
        {
            const bool lost = o.restore_after_bo < 0.0 && t >= t_launch && t < t_back;
            if (!lost)
            {
                double dr[3], r[3], v_e[3];
                nedToEcefVec(p_ned, dr);
                double v_built[3] = {v_ned[0], v_ned[1], v_ned[2]};
                if (o.jitter_mps > 0.0 && t >= t_back && t < t_back + o.jitter_s)
                    v_built[2] += (next_epoch % 2 ? o.jitter_mps : -o.jitter_mps);
                if (o.pad_dv_mps != 0.0 && t >= o.pad_dv_from_s && t < t_launch)
                    v_built[2] += o.pad_dv_mps;
                if (o.stale_from_s >= 0.0 && t >= o.stale_from_s && t < o.stale_from_s + o.stale_s)
                    v_built[2] += o.stale_dv_mps;
                nedToEcefVec(v_built, v_e);
                for (int i = 0; i < 3; ++i)
                    r[i] = r0[i] + dr[i];
                TimedRawEpoch e;
                e.epoch = sky.epoch(tow0 + next_epoch * 0.1, r, v_e);
                o.sky.apply(t, e.epoch);
                e.mcu_us = t64;
                e.gps_week = kGoldenWeek;
                due.push_back(e);
            }
            next_epoch++;
        }
        while (!due.empty() && t64 - due.front().mcu_us >= 200000)
        {
            sh.onEpoch(due.front());
            due.erase(due.begin());
        }
        if (!run.release_seen && sh.stats().vert_coast_releases > 0)
        {
            run.release_seen = true;
            run.release_after_bo = t - t_bo;
            run.rr_at_release = sh.stats().last.used_rr + sh.stats().last.rejected_rr;
        }
        if (sh.running() && t < t_launch)
            run.err_max_pad = std::max(run.err_max_pad, static_cast<double>(std::fabs(sh.filter().velNed()[2] - v_ned[2])));
        if (sh.running() && o.stale_from_s >= 0.0 && t >= o.stale_from_s)
            run.err_max_stale = std::max(run.err_max_stale, static_cast<double>(std::fabs(sh.filter().velNed()[2] - v_ned[2])));
        if (sh.running() && t >= t_back + 0.25)
        {
            const double err = std::fabs(sh.filter().velNed()[2] - v_ned[2]);
            const double en = sh.filter().velNed()[0] - v_ned[0], ee = sh.filter().velNed()[1] - v_ned[1];
            run.verr_end = std::sqrt(en * en + ee * ee + err * err);
            run.verr_max_back = std::max(run.verr_max_back, run.verr_end);
            if (!noted_back)
            {
                run.err_at_back = err;
                noted_back = true;
            }
            if (err >= 1.0)
                run.back_s = -1.0;
            else if (run.back_s < 0.0)
                run.back_s = t - t_back;
            run.err_end = err;
        }
    }
    run.st = shp->stats();
    return run;
}

RawGnssShadow::Config safeguarded(int receiver)
{
    RawGnssShadow::Config c = primaryCfg();
    if (receiver == 0) gnss_raw::applyMosaicFlightSafeguards(c);
    if (receiver == 1) gnss_raw::applySdrFlightSafeguards(c);
    if (receiver == 2) gnss_raw::applyPx1105rFlightSafeguards(c);
    return c;
}

}  // namespace

// #1767: a boost that leaves the IMU's vertical over the vertical check's
// 20 m/s off, GNSS lost from ignition, a coast above the barometer's range.
// Every receiver's flight safeguards let the latch go once past the boost and
// take GNSS's vertical; before #1767 the mosaic's (the coast release behind
// the IMU-free release's switch, which its set leaves off) held GNSS out to
// the end of the run.
TEST(RawGnssShadow, TheCoastReleaseLetsGoOnEveryReceiver)
{
    const char* names[] = {"mosaic-G5", "gnss-sdr-dev", "PX1105R"};
    for (int rx = 0; rx < 3; ++rx)
    {
        const CoastRun a = flyCoast(CoastCase{}, safeguarded(rx));
        std::printf("coast, %s: %.1f m/s off when GNSS came back, latched %u, coast releases %u; within 1 m/s "
                    "%.2f s after, %.2f m/s at the end\n",
                    names[rx], a.err_at_back, a.st.vert_latched, a.st.vert_coast_releases, a.back_s, a.err_end);
        EXPECT_GT(a.err_at_back, 20.0) << names[rx];          // the check latched it
        EXPECT_GT(a.st.vert_latched, 0u) << names[rx];
        EXPECT_EQ(a.st.vert_coast_releases, 1u) << names[rx];
        EXPECT_EQ(a.st.vert_imu_free_releases, 0u) << names[rx];
        EXPECT_GE(a.back_s, 5.0) << names[rx];                // not before the 5 s hold
        EXPECT_LT(a.back_s, 9.0) << names[rx];
        EXPECT_LT(a.err_end, 1.0) << names[rx];
    }
    // before #1767: the mosaic's set with the coast release off
    RawGnssShadow::Config before = safeguarded(0);
    before.vert_coast_release_s = 0.0;
    const CoastRun b = flyCoast(CoastCase{}, before);
    std::printf("coast, mosaic-G5 before #1767: latched %u, releases %u, %.1f m/s at the end\n", b.st.vert_latched,
                b.st.vert_coast_releases, b.err_end);
    EXPECT_GT(b.st.vert_latched, 0u);
    EXPECT_EQ(b.st.vert_coast_releases, 0u);
    EXPECT_LT(b.back_s, 0.0);
    EXPECT_GT(b.err_end, 20.0);
}

// #1767: a reboot in the coast above the barometer's range, the filter
// restored from the snapshot's velocity 3 s stale (about 29 m/s off on a
// coast at g): the first epochs latch the check. Every receiver's safeguards
// let it go once held; before #1767 the mosaic's held GNSS out.
TEST(RawGnssShadow, TheCoastReleaseLetsGoAfterARestoreOnEveryReceiver)
{
    CoastCase o;
    o.accel_scale = 1.0;
    o.restore_after_bo = 3.0;
    const char* names[] = {"mosaic-G5", "gnss-sdr-dev", "PX1105R"};
    for (int rx = 0; rx < 3; ++rx)
    {
        const CoastRun a = flyCoast(o, safeguarded(rx));
        std::printf("restore, %s: %.1f m/s off after it, latched %u, coast releases %u; within 1 m/s %.2f s after, "
                    "%.2f m/s at the end\n",
                    names[rx], a.err_at_back, a.st.vert_latched, a.st.vert_coast_releases, a.back_s, a.err_end);
        ASSERT_GE(a.restored_at, 0.0);
        EXPECT_GT(a.err_at_back, 20.0) << names[rx];
        EXPECT_GT(a.st.vert_latched, 0u) << names[rx];
        EXPECT_EQ(a.st.vert_coast_releases, 1u) << names[rx];
        EXPECT_GE(a.back_s, 4.5) << names[rx];
        EXPECT_LT(a.back_s, 9.0) << names[rx];
        EXPECT_LT(a.err_end, 1.0) << names[rx];
    }
    RawGnssShadow::Config before = safeguarded(0);
    before.vert_coast_release_s = 0.0;
    const CoastRun b = flyCoast(o, before);
    std::printf("restore, mosaic-G5 before #1767: latched %u, releases %u, %.1f m/s at the end\n", b.st.vert_latched,
                b.st.vert_coast_releases, b.err_end);
    EXPECT_GT(b.st.vert_latched, 0u);
    EXPECT_EQ(b.st.vert_coast_releases, 0u);
    EXPECT_LT(b.back_s, 0.0);
    EXPECT_GT(b.err_end, 20.0);
}

// The coast release waits for the boost to end (#1706; pinned with #1767): a
// long burn with the IMU high and GNSS lost from ignition, back 6 s before
// burnout, latches the check under thrust; the release still waits until
// boost_screen_window_s past burnout -- never a fit taken from under thrust.
// The limit of the rule: "past the boost" is the IMU under boost_screen_g
// (2 g) for that long, so a burn the IMU reads under 2 g is not told from a
// coast; this burn reads 4.1 g.
TEST(RawGnssShadow, TheCoastReleaseNeverActsUnderThrust)
{
    CoastCase o;
    o.burn_s = 12.0;
    o.boost_mps2 = 30.0;
    o.gnss_back_s = -6.0;   // lost from ignition, back 6 s before burnout: under thrust
    o.t_end_after_bo = 12.0;
    const CoastRun a = flyCoast(o, safeguarded(0));
    std::printf("long burn, GNSS back under thrust: latched %u, coast releases %u, %.2f s after burnout\n",
                a.st.vert_latched, a.st.vert_coast_releases, a.release_after_bo);
    ASSERT_GT(a.st.vert_latched, 0u);
    ASSERT_EQ(a.st.vert_coast_releases, 1u);
    EXPECT_GE(a.release_after_bo, safeguarded(0).boost_screen_window_s);
    EXPECT_LT(a.err_end, 1.0);
}

// And for fits steady to 1 m/s (kVertCoastSteadyMps), not the latch's 5 m/s:
// a receiver whose vertical still jumps 2 m/s each way when it is back is not
// taken for a steady one; the release waits until it settles.
TEST(RawGnssShadow, TheCoastReleaseWaitsForASettledReceiver)
{
    CoastCase o;
    o.jitter_mps = 2.0;
    o.jitter_s = 8.0;
    // the Doppler change check off: it would hold some of the jumping epochs,
    // and what reaches the vertical check then depends on which -- this is
    // the coast release's own steadiness rule
    RawGnssShadow::Config c = safeguarded(0);
    c.dv_check = RawGnssShadow::kDvOff;
    const CoastRun a = flyCoast(o, c);
    std::printf("settling receiver: coast releases %u, %.2f s after burnout (settled %.2f s after)\n",
                a.st.vert_coast_releases, a.release_after_bo, o.gnss_back_s + o.jitter_s);
    ASSERT_EQ(a.st.vert_coast_releases, 1u);
    EXPECT_GE(a.release_after_bo, o.gnss_back_s + o.jitter_s);
    EXPECT_LT(a.err_end, 1.0);
}

// The harness itself: the same coast with the IMU right never latches.
TEST(RawGnssShadow, TheCoastHarnessNeverLatchesWithTheImuRight)
{
    CoastCase o;
    o.accel_scale = 1.0;
    const CoastRun a = flyCoast(o, safeguarded(0));
    EXPECT_EQ(a.st.vert_latched, 0u);
    EXPECT_EQ(a.st.vert_coast_releases, 0u);
    EXPECT_LT(a.err_end, 1.0);
}

// Never on the pad (#1767 review): the filter's start leaves no boost seen, so
// "past the boost" holds on the pad; a receiver coherently 25 m/s off in the
// vertical there, with no barometer, latched the check and every receiver's
// set took its velocity. In flight only, now: the latch holds, the filter
// stays right.
TEST(RawGnssShadow, TheCoastReleaseNeverActsOnThePad)
{
    CoastCase o;
    o.accel_scale = 1.0;
    o.pad_dv_mps = 25.0;
    o.pad_dv_from_s = 2.0;
    o.t_launch = 40.0;   // never launched in the run
    o.t_end = 30.0;
    const char* names[] = {"mosaic-G5", "gnss-sdr-dev", "PX1105R"};
    for (int rx = 0; rx < 3; ++rx)
    {
        const CoastRun a = flyCoast(o, safeguarded(rx));
        std::printf("pad, %s: latched %u, coast releases %u, the vertical at most %.2f m/s off\n", names[rx],
                    a.st.vert_latched, a.st.vert_coast_releases, a.err_max_pad);
        EXPECT_GT(a.st.vert_latched, 0u) << names[rx];
        EXPECT_EQ(a.st.vert_coast_releases, 0u) << names[rx];
        EXPECT_LT(a.err_max_pad, 1.0) << names[rx];
    }
}

// Where a barometer is fused it judges (as in the IMU-free descent): a
// receiver coherently 30 m/s off for 15 s late in the flight, the barometer
// fused (30 s past launch: the port hold over), is held out and never taken;
// the filter stays on the barometer's side.
TEST(RawGnssShadow, TheCoastReleaseStandsAsideWhereTheBarometerIsFused)
{
    CoastCase o;
    o.accel_scale = 1.0;
    o.baro = true;
    o.t_end = 60.0;
    o.stale_from_s = 40.0;
    o.stale_s = 15.0;
    o.stale_dv_mps = 30.0;
    const char* names[] = {"mosaic-G5", "gnss-sdr-dev", "PX1105R"};
    for (int rx = 0; rx < 3; ++rx)
    {
        // the Doppler change check off: it holds a step this size itself; the
        // vertical check and its release are what this pins
        RawGnssShadow::Config c = safeguarded(rx);
        c.dv_check = RawGnssShadow::kDvOff;
        const CoastRun a = flyCoast(o, c);
        std::printf("baro fused, stale receiver, %s: latched %u, coast releases %u, the vertical at most %.2f m/s "
                    "off\n", names[rx], a.st.vert_latched, a.st.vert_coast_releases, a.err_max_stale);
        EXPECT_GT(a.st.vert_latched, 0u) << names[rx];
        EXPECT_EQ(a.st.vert_coast_releases, 0u) << names[rx];
        EXPECT_LT(a.err_max_stale, 5.0) << names[rx];
    }
}

// The mosaic's descent as it was (#1767 review): once its IMU-free descent
// has begun the coast release does not act for it (the descent release is
// not verified on its data). With no barometer, a stale receiver before a
// main's opening and a hard opening run exactly as with the coast release
// off -- the release would take the stale velocity in some runs.
TEST(RawGnssShadow, TheMosaicsDescentIsAsItWas)
{
    RawGnssShadow::Config off = safeguarded(0);
    off.vert_coast_release_s = 0.0;
    OpeningCase stale;
    stale.baro = false;
    stale.stale_from_s = 30.0;
    stale.stale_s = 8.0;
    stale.stale_dv_down = 30.0;
    OpeningCase hard;
    hard.baro = false;
    hard.v0 = 60.0;
    hard.t_open = 0.8;
    for (const OpeningCase& o : {stale, hard})
    {
        const OpeningRun a = flyOpening(o, safeguarded(0));
        const OpeningRun b = flyOpening(o, off);
        EXPECT_EQ(a.st.vert_coast_releases, 0u);
        EXPECT_EQ(a.st.vert_imu_free_releases, 0u);
        EXPECT_EQ(a.st.epochs_applied, b.st.epochs_applied);
        EXPECT_EQ(a.err_end, b.err_end);
        EXPECT_EQ(a.catch_s, b.catch_s);
    }
}

TEST(RawGnssShadow, AStaleReceiverInTheImuFreeDescentIsStillKeptOut)
{
    // A receiver that hands over Dopplers 30 m/s off for 0.3 s (three epochs,
    // coherent, as one that lost its loops): dropped and latched as before,
    // with and without the barometer, the latch released by the first good
    // fit, the velocity never moved. For 3 s with the barometer fused: the
    // barometer holds the filter and the latch stays, as before. For 3 s with
    // no barometer the mode has nothing else to go by and takes GNSS after
    // the release's second (vert_imu_free_release_s): the trade it makes.
    RawGnssShadow::Config before = primaryCfg();
    RawGnssShadow::Config after = primaryCfg();
    after.vert_imu_free_release_s = 1.0;
    for (const bool baro : {true, false})
        for (const double secs : {0.3, 3.0})
        {
            OpeningCase o;
            o.baro = baro;
            o.t_dep = 1.0e9;            // no opening: a steady 25 m/s down
            o.stale_from_s = 40.0;
            o.stale_s = secs;
            o.stale_dv_down = 30.0;
            const OpeningRun b = flyOpening(o, before);
            const OpeningRun a = flyOpening(o, after);
            std::printf("stale %.1f s, baro %d: before the velocity at most %.2f m/s off (dropped %u, latched %u); after "
                        "%.2f (dropped %u, latched %u, released %u)\n",
                        secs, baro ? 1 : 0, b.err_max_event, b.st.vert_dropped, b.st.vert_latched, a.err_max_event,
                        a.st.vert_dropped, a.st.vert_latched, a.st.vert_imu_free_releases);
            EXPECT_GE(a.st.vert_dropped, 1u);
            EXPECT_LT(b.err_max_event, 1.0);           // before: kept out, the velocity held
            if (baro || secs < 1.0)
            {
                EXPECT_EQ(a.st.vert_imu_free_releases, 0u);
                EXPECT_EQ(a.err_max_event, b.err_max_event);
                EXPECT_EQ(a.st.epochs_applied, b.st.epochs_applied);
            }
            else
            {
                // no barometer and 3 s of it: taken after the release's second, and left again when it ends
                EXPECT_GE(a.st.vert_imu_free_releases, 1u);
                EXPECT_LT(a.err_end, 0.5);
            }
        }
}

// ── One satellite steadily wrong, at the vertical check (stuck_sat_guard) ──

namespace
{
// the PX1105R's safeguards, the guard on or off
RawGnssShadow::Config guarded(bool on)
{
    RawGnssShadow::Config c = safeguarded(2);
    c.stuck_sat_guard = on;
    return c;
}

// a coast (CoastCase: the IMU's vertical accel_scale high in the boost, GNSS
// lost from ignition to 2.5 s after burnout) with only keep in view, and one
// of them off by mps (sat < 0: none)
CoastCase coastWith(double accel_scale, const std::vector<int>& keep, int sat, double mps)
{
    CoastCase o;
    o.accel_scale = accel_scale;
    o.sky.from_s = o.t_launch;
    o.sky.keep = keep;
    if (sat >= 0)
        o.sky.off = {{sat, mps}};
    return o;
}
}  // namespace

// The filter right and one of five satellites 49 m/s off: with five in, the
// fit leaves none out, and its velocity is far from the filter's. The latch's
// release took it after its hold; four of the five agree with the filter, and
// the guard refuses it for as long as they do.
TEST(RawGnssShadow, AStuckSatellitesFitDoesNotMoveARightFilter)
{
    const CoastCase o = coastWith(1.0, {0, 7, 9, 12, 14}, 7, 49.0);
    const CoastRun b = flyCoast(o, guarded(false)), a = flyCoast(o, guarded(true));
    EXPECT_GE(b.st.vert_coast_releases, 1u);
    EXPECT_GT(b.verr_max_back, 20.0);
    EXPECT_EQ(b.st.vert_release_refused, 0u);
    EXPECT_GT(a.st.vert_latched, 0u);
    EXPECT_EQ(a.st.vert_coast_releases, 0u);
    EXPECT_GT(a.st.vert_release_refused, 5u);
    EXPECT_LT(a.verr_max_back, 2.0);
}

// The filter 30 m/s off after the boost, one of seven satellites off, then one
// of six: the fit chose which to leave out by the residual alone, dropped a
// good one for it and either took a wrong velocity (the first) or never
// settled and held GNSS out (the second). By each residual's own 1-sigma the
// bad one goes and the filter takes the others' velocity.
TEST(RawGnssShadow, AStuckSatelliteIsTheOneTheVerticalFitLeavesOut)
{
    const CoastCase wrong = coastWith(1.12, {0, 2, 4, 5, 9, 11, 12}, 9, 54.0);
    const CoastCase never = coastWith(1.12, {3, 4, 5, 7, 10, 13}, 4, -31.0);
    EXPECT_GE(flyCoast(wrong, guarded(false)).st.vert_coast_releases, 1u);
    EXPECT_EQ(flyCoast(never, guarded(false)).st.vert_coast_releases, 0u);
    for (const CoastCase& o : {wrong, never})
    {
        const CoastRun b = flyCoast(o, guarded(false)), a = flyCoast(o, guarded(true));
        EXPECT_GT(b.verr_end, 20.0);
        EXPECT_EQ(a.st.vert_coast_releases, 1u);
        EXPECT_EQ(a.st.vert_release_refused, 0u);
        EXPECT_EQ(a.st.last.screen_fit_out, 1);
        EXPECT_LT(a.verr_end, 3.0);
    }
    // the filter 75 m/s off and one of six: three agree with it within 3 m/s (kVertVoteMps), and the five kept
    // are two more than that; within 5 m/s four would, and the release be refused
    const CoastRun far = flyCoast(coastWith(1.3, {0, 1, 6, 7, 10, 12}, 6, -31.0), guarded(true));
    EXPECT_EQ(far.st.vert_coast_releases, 1u);
    EXPECT_LT(far.verr_end, 3.0);
}

// What the guard costs: seven good satellites, none under 25 deg, and the
// filter 30 m/s off straight up. The clock takes up most of that, six of them
// still agree with the filter within 3 m/s, and seven are not two more than
// that -- the same numbers one bad satellite can make. It keeps the filter's
// velocity where the release took the right one.
TEST(RawGnssShadow, TheGuardKeepsTheFilterWhereItsVelocityHasNearlyAsManyBehindIt)
{
    const CoastCase o = coastWith(1.12, {4, 5, 6, 7, 10, 11, 12}, -1, 0.0);
    const CoastRun b = flyCoast(o, guarded(false)), a = flyCoast(o, guarded(true));
    EXPECT_EQ(b.st.vert_coast_releases, 1u);
    EXPECT_LT(b.verr_end, 3.0);
    EXPECT_EQ(a.st.vert_coast_releases, 0u);
    EXPECT_GT(a.st.vert_release_refused, 5u);
    EXPECT_GT(a.verr_end, 20.0);
}

// The same after a parachute's opening with no barometer, five good satellites
// in view and the filter left with the fall's 97 m/s: to the end of the run.
TEST(RawGnssShadow, TheGuardsCostInTheImuFreeDescentWithFiveSatellites)
{
    OpeningCase o;
    o.baro = false;
    o.v0 = 97.0;
    o.t_open = 0.96;
    o.sky.from_s = 39.0;
    o.sky.keep = {0, 2, 6, 7, 10};
    const OpeningRun b = flyOpening(o, guarded(false)), a = flyOpening(o, guarded(true));
    EXPECT_GE(b.st.vert_imu_free_releases, 1u);
    EXPECT_LT(b.err_end, 3.0);
    EXPECT_EQ(a.st.vert_imu_free_releases, 0u);
    EXPECT_GT(a.st.vert_release_refused, 5u);
    EXPECT_EQ(a.st.last.screen_fit_n, 5);
    EXPECT_GT(a.err_end, 50.0);
}

// The filter only 5-12 m/s off and every satellite good, the latch brought on
// by a second of stale epochs as GNSS comes back: every satellite can agree
// with the filter's velocity as well as with the fit's, and a vote kept GNSS
// out to the end with fifteen in view. A fit this near is taken without one
// (kVertNoVoteMps), as it is with no guard; in the IMU-free descent too.
TEST(RawGnssShadow, AFilterALittleOffIsNotKeptFromGoodSatellites)
{
    const std::vector<int> ten{0, 1, 2, 3, 4, 5, 6, 7, 8, 9}, eight{0, 2, 4, 6, 8, 10, 12, 14},
        high{4, 5, 6, 7, 10, 11, 12};
    for (const double scale : {1.025, 1.030, 1.040})
        for (const std::vector<int>& keep : {std::vector<int>{}, ten, eight, high})
        {
            CoastCase o = coastWith(scale, keep, -1, 0.0);
            o.stale_from_s = o.t_launch + o.burn_s + o.gnss_back_s;
            o.stale_s = 1.0;
            o.stale_dv_mps = 40.0;
            const CoastRun b = flyCoast(o, guarded(false)), a = flyCoast(o, guarded(true));
            EXPECT_GT(a.err_at_back, 5.0);
            EXPECT_LT(a.err_at_back, 12.0);
            EXPECT_GE(b.st.vert_coast_releases, 1u) << scale << " " << keep.size();
            EXPECT_EQ(a.st.vert_coast_releases, b.st.vert_coast_releases) << scale << " " << keep.size();
            EXPECT_EQ(a.st.vert_release_refused, 0u) << scale << " " << keep.size();
            EXPECT_LT(a.verr_end, 2.0) << scale << " " << keep.size();
        }
    for (const double v0 : {12.5, 14.5})
    {
        OpeningCase o;
        o.baro = false;
        o.v0 = v0;
        o.t_open = 0.4;
        o.t_end = 70.0;
        o.stale_from_s = 39.95;
        o.stale_s = 0.6;
        o.stale_dv_down = 40.0;
        o.sky.from_s = 39.0;
        o.sky.keep = eight;
        const OpeningRun a = flyOpening(o, guarded(true));
        EXPECT_GE(a.st.vert_imu_free_releases, 1u) << v0;
        EXPECT_EQ(a.st.vert_release_refused, 0u) << v0;
        EXPECT_LT(a.err_end, 1.0) << v0;
    }
}

// The filter 30 m/s off and one satellite 19-21 m/s off: the fit leaves it out
// and is right, and the re-anchor opens the velocity to 5 m/s. The satellite
// left out was then fused in the same epoch, passed its test and took the
// filter 16-22 m/s away with it. It gives that epoch no Doppler, and the next
// refuses it. So with its L5-band Doppler, which no fit of the screen's has.
TEST(RawGnssShadow, TheSatelliteAReleasesFitLeftOutIsNotFusedWithIt)
{
    const CoastCase of_ten = coastWith(1.12, {1, 2, 5, 6, 7, 8, 10, 11, 12, 14}, 8, 21.0);
    const CoastCase of_seven = coastWith(1.12, {0, 4, 8, 9, 12, 13, 14}, 14, -19.0);
    CoastCase both_bands = of_ten;
    both_bands.sky.l5 = true;
    EXPECT_EQ(flyCoast(both_bands, guarded(false)).rr_at_release, 20);
    EXPECT_EQ(flyCoast(both_bands, guarded(true)).rr_at_release, 18);
    for (const CoastCase& o : {of_ten, of_seven, both_bands})
    {
        const CoastRun b = flyCoast(o, guarded(false)), a = flyCoast(o, guarded(true));
        EXPECT_EQ(a.st.last_meas, static_cast<int>(o.sky.keep.size()) * (o.sky.l5 ? 2 : 1));
        EXPECT_GT(b.verr_end, 10.0);
        EXPECT_EQ(a.st.vert_coast_releases, 1u);
        EXPECT_LT(a.verr_end, 3.0);
    }
}

// A fit further off than kVertNoVoteMps is voted on (one nearer is not:
// AFilterALittleOffIsNotKeptFromGoodSatellites). The filter right, one of five
// satellites off, and the fit 21 m/s along the ground from the filter but 11 in
// the vertical (the first), or 19 in all (the second): both are refused.
TEST(RawGnssShadow, AFitFurtherOffThanThatIsVotedOn)
{
    CoastCase along = coastWith(1.0, {0, 2, 3, 8, 10}, 2, -17.0), twenty = coastWith(1.0, {4, 7, 8, 12, 13}, 13, 18.0);
    for (CoastCase* o : {&along, &twenty})
    {
        o->stale_from_s = o->t_launch + o->burn_s + o->gnss_back_s;
        o->stale_s = 1.0;
        o->stale_dv_mps = 60.0;
        const CoastRun b = flyCoast(*o, guarded(false)), a = flyCoast(*o, guarded(true));
        EXPECT_GE(b.st.vert_coast_releases, 1u);
        EXPECT_GT(b.verr_end, 15.0);
        EXPECT_EQ(a.st.vert_coast_releases, 0u);
        EXPECT_GT(a.st.vert_release_refused, 5u);
        EXPECT_LT(a.verr_end, 2.0);
    }
}

// The satellites' geometry (kVertSpreadMax), the filter so far off that few
// agree with it. Seven satellites close together and none left out: taken, as
// before. One of six left out and the five kept close together: refused in the
// coast, where a small error of theirs is a large one of the fit's.
TEST(RawGnssShadow, AThinFitThatLeftASatelliteOutIsNotTakenInTheCoast)
{
    const CoastRun all = flyCoast(coastWith(1.6, {4, 6, 7, 10, 11, 12, 13}, -1, 0.0), guarded(true));
    EXPECT_GT(all.err_at_back, 100.0);
    EXPECT_EQ(all.st.vert_coast_releases, 1u);
    EXPECT_EQ(all.st.vert_release_refused, 0u);
    EXPECT_LT(all.verr_end, 3.0);

    for (const CoastCase& one : {coastWith(1.3, {5, 7, 9, 10, 11, 14}, 11, -69.0),
                                 coastWith(1.12, {0, 1, 2, 7, 8, 10}, 0, 56.0)})
    {
        const CoastRun a = flyCoast(one, guarded(true));
        EXPECT_EQ(a.st.last.screen_fit_out, 1);
        EXPECT_EQ(a.st.vert_coast_releases, 0u);
        EXPECT_GT(a.st.vert_release_refused, 5u);
    }
}

// The IMU-free descent's release, with no barometer. A steady fall and one of
// five satellites off: the release took its fit; the guard keeps the filter. A
// hard opening with one off: GNSS is taken without that one -- also where the
// ones kept lie close together (the second), which is asked only until the
// apogee call: here the filter has nothing else to go by.
TEST(RawGnssShadow, AStuckSatelliteInTheImuFreeDescent)
{
    const auto fly = [](OpeningCase o, const std::vector<int>& keep, int sat, double mps, bool guard) {
        o.baro = false;
        o.sky.from_s = 39.0;
        o.sky.keep = keep;
        o.sky.off = {{sat, mps}};
        RawGnssShadow::Config c = guarded(guard);
        c.dv_check = RawGnssShadow::kDvOff;   // the vertical check and its release are what this pins
        return flyOpening(o, c);
    };
    OpeningCase steady;
    steady.t_dep = 1.0e9;
    steady.stale_from_s = 39.0;               // where the errors are counted from (nothing stale: stale_s 0)
    const OpeningRun sb = fly(steady, {0, 4, 7, 12, 13}, 13, -56.0, false);
    const OpeningRun sa = fly(steady, {0, 4, 7, 12, 13}, 13, -56.0, true);
    EXPECT_GE(sb.st.vert_imu_free_releases, 1u);
    EXPECT_GT(sb.err_max_event, 20.0);
    EXPECT_EQ(sa.st.vert_imu_free_releases, 0u);
    EXPECT_GT(sa.st.vert_release_refused, 5u);
    EXPECT_LT(sa.err_max_event, 2.0);

    OpeningCase open;
    open.v0 = 60.0;
    open.t_open = 0.8;
    const OpeningRun ob = fly(open, {2, 4, 5, 7, 9, 10, 12, 14}, 9, 45.0, false);
    const OpeningRun oa = fly(open, {2, 4, 5, 7, 9, 10, 12, 14}, 9, 45.0, true);
    EXPECT_GT(ob.err_end, 20.0);
    EXPECT_EQ(oa.st.vert_imu_free_releases, 1u);
    EXPECT_LT(oa.err_end, 3.0);

    OpeningCase thin;
    thin.v0 = 100.0;
    thin.t_open = 0.8;
    const OpeningRun ta = fly(thin, {4, 6, 9, 10, 11, 12}, 6, 63.0, true);
    EXPECT_EQ(ta.st.vert_imu_free_releases, 1u);
    EXPECT_LT(ta.err_end, 3.0);
}

// And past the guard, in the descent: a satellite refused for 3 s was let in,
// gate off, whatever the others said, and with few in view took the filter with
// it (the EKF's rr_let_in_vote_s, the PX1105R's and the PX100's 3 s). Steady
// falls and openings with four to six in view, one of them off since before the
// others went: 12 to 80 m/s off at the end, and right with the others asked.
// (Each scene over 300 seeds of the sky's noise, 2026-12-24: 6 m/s off or more
// at the end without it, at most 2 with it.)
TEST(RawGnssShadow, AStuckSatelliteIsNotLetInAgainstTheOthersInTheImuFreeDescent)
{
    struct Scene
    {
        double v0;
        bool opens;
        std::vector<int> keep;
        SkyFault::Off off;
    };
    for (const Scene& w : {Scene{51.0, false, {11, 12, 2, 13, 6, 1}, {11, 29.0, 41.0}},
                           Scene{34.0, false, {1, 6, 10, 14, 7, 11}, {1, -57.0, 37.0}},
                           Scene{12.0, true, {9, 8, 2, 11, 4}, {9, -12.0, 39.0}},
                           Scene{19.0, true, {9, 8, 6, 11, 4}, {9, -27.0, 43.0}},
                           Scene{38.0, true, {5, 1, 14, 11}, {5, 22.0, 41.0}}})
    {
        OpeningCase o;
        o.baro = false;
        o.v0 = w.v0;
        o.t_open = 0.8;
        o.t_end = 60.0;
        if (!w.opens)
        {
            o.t_dep = 1.0e9;
            o.stale_from_s = 39.0;            // where the errors are counted from (nothing stale: stale_s 0)
        }
        o.sky.from_s = 39.0;
        o.sky.keep = w.keep;
        o.sky.off = {w.off};
        RawGnssShadow::Config c = guarded(true);
        c.ekf.reject_persist = c.ekf.reject_persist_rr = 30;
        ASSERT_EQ(c.ekf.rr_let_in_vote_s, 3.0);
        const OpeningRun a = flyOpening(o, c);
        c.ekf.rr_let_in_vote_s = 0.0;
        const OpeningRun b = flyOpening(o, c);
        EXPECT_GT(b.err_end, 5.0) << w.off.mps;
        EXPECT_LT(a.err_end, 3.0) << w.off.mps;
        EXPECT_LT(a.err_max_event, b.err_max_event - 3.0) << w.off.mps;
    }
}

namespace
{
// An opening with no barometer, the guard on and the refusals counted as the
// receivers fly them; and what is in view from a second before it, wrong and late.
OpeningRun openingWith(double v0, double t_open, const std::vector<int>& keep, const std::vector<SkyFault::Off>& off,
                       const std::vector<std::pair<int, double>>& late = {}, double t_end = 62.0)
{
    OpeningCase o;
    o.baro = false;
    o.v0 = v0;
    o.t_open = t_open;
    o.t_end = t_end;
    o.sky.from_s = 39.0;
    o.sky.keep = keep;
    o.sky.off = off;
    o.sky.late = late;
    RawGnssShadow::Config c = guarded(true);
    c.ekf.reject_persist = c.ekf.reject_persist_rr = 30;
    return flyOpening(o, c);
}
}  // namespace

// A release can take a fit with the wrong satellite in it: a parachute's opening
// with four satellites or five, then more. The filter is then tens or hundreds of
// m/s off, the next epochs' fits leave the wrong one out and are right, and the
// ones it was wrong with still agree with it. The right fit holds one more than
// that, which is enough: soon after the release, and however long after one of
// four (the third to the fifth of these) or five (the seventh to the ninth), which
// nothing had checked. It is still in doubt where six agree with it by chance: the
// fit keeps five (the tenth), or is far off the filter's vertical, as where three
// come back at once (the last three).
TEST(RawGnssShadow, AWrongReleaseIsNotKeptAgainstTheNextFit)
{
    for (const OpeningRun& a :
         {openingWith(62.9, 0.7, {1, 5, 7, 8, 10, 12}, {{10, -26.6}}, {{5, 47.1}, {8, 46.9}}),
          openingWith(57.5, 0.41, {1, 2, 3, 5, 10, 13}, {{2, 44.8}}, {{10, 44.1}, {3, 46.9}}),
          openingWith(67.9, 0.40, {2, 8, 9, 10, 12, 13}, {{2, -56.8}}, {{9, 50.2}, {8, 52.4}}),
          openingWith(83.8, 0.65, {2, 4, 8, 9, 10, 13}, {{2, -35.2}}, {{8, 51.1}, {4, 52.8}}),
          openingWith(30.7, 0.48, {1, 5, 7, 8, 13, 14}, {{1, 43.4}}, {{7, 52.8}, {14, 50.3}}),
          openingWith(56.7, 0.72, {0, 1, 3, 4, 8, 13, 14}, {{8, 58.1}}, {{1, 45.7}, {13, 46.2}}),
          openingWith(53.3, 0.64, {3, 6, 7, 9, 10, 11, 13}, {{3, -48.6}}, {{11, 53.6}, {9, 53.7}}, 70.0),
          openingWith(79.1, 0.95, {0, 1, 3, 4, 8, 10, 11}, {{8, 47.2}}, {{0, 54.7}, {11, 52.5}}, 70.0),
          openingWith(62.9, 0.98, {0, 2, 3, 6, 8, 10, 13}, {{6, 56.3}}, {{2, 52.0}, {3, 56.9}}, 70.0),
          openingWith(83.5, 0.59, {0, 2, 4, 5, 7, 8, 11, 14}, {{7, 30.1}}, {{5, 52.7}, {4, 43.6}, {2, 52.5}}, 70.0),
          openingWith(54.2, 0.96, {2, 4, 5, 6, 7, 12, 13, 14}, {{7, -41.1}}, {{13, 45.9}, {4, 45.9}, {6, 45.9}}),
          openingWith(34.8, 0.70, {2, 3, 7, 8, 9, 10, 11, 13}, {{11, 25.2}}, {{2, 48.0}, {9, 48.0}, {3, 48.0}}),
          openingWith(51.9, 0.66, {0, 3, 4, 5, 6, 9, 11, 14}, {{6, 26.9}}, {{0, 43.6}, {11, 43.6}, {3, 43.6}})})
    {
        EXPECT_GT(a.err_max_event, 40.0);
        EXPECT_EQ(a.st.vert_imu_free_releases + a.st.vert_coast_releases, 2u);
        EXPECT_LT(a.err_end, 3.0);
    }
    // the release's own fit had left one out, or was of six, and was wrong all the
    // same (two wrong, or a good one left out for the wrong one): in doubt for
    // kVertDoubtS, whatever agrees with the filter by then (the last two: six do)
    for (const OpeningRun& a :
         {openingWith(72.0, 0.93, {2, 3, 4, 6, 8, 9, 10, 11}, {{3, -59.4}}, {{8, 46.3}, {10, 45.9}}),
          openingWith(59.4, 0.83, {1, 7, 8, 10, 11, 12, 13, 14}, {{14, 55.9}, {11, 56.3}}, {{1, 45.8}}),
          openingWith(80.2, 0.41, {0, 2, 3, 4, 5, 8, 11, 13}, {{2, 21.8}, {0, -35.5}}, {{8, 46.5}}),
          openingWith(85.5, 0.75, {0, 1, 2, 4, 6, 7, 11, 13, 14}, {{14, -11.1}, {2, -14.6}}, {{1, 45.9}, {6, 45.9}}),
          openingWith(82.9, 0.85, {0, 2, 5, 6, 8, 9, 10, 11, 12, 13, 14}, {{12, -34.1}, {5, -34.9}, {0, -33.4}, {14, -33.8}},
                      {{10, 48.0}, {8, 49.7}, {13, 48.0}}),
          openingWith(79.6, 0.46, {1, 2, 3, 7, 9, 10, 12, 13, 14}, {{9, 46.3}, {2, 33.6}}, {{3, 50.1}, {10, 46.3}})})
    {
        EXPECT_GT(a.err_max_event, 40.0);
        EXPECT_EQ(a.st.vert_imu_free_releases + a.st.vert_coast_releases, 2u);
        EXPECT_LT(a.err_end, 3.0);
    }
}

// Nor is a right release doubted for good. Two satellites wrong 11-16 s after it
// bring the latch on over a right filter, and a fit with one of them left out and
// the other in it holds one more than agree with the filter:
//   - the release took four, all right, and two more came and agreed with it;
//   - or it took five of six and left the first wrong one out.
TEST(RawGnssShadow, ARightReleaseIsNotDoubtedForGood)
{
    for (const OpeningRun& a :
         {openingWith(74.9, 0.53, {2, 3, 4, 7, 10, 13}, {{7, -47.9, 54.9}, {2, -57.7, 55.7}}, {{10, 45.7}, {4, 43.9}}, 70.0),
          openingWith(77.5, 0.84, {0, 1, 7, 8, 13, 14}, {{14, 37.4, 54.6}, {0, -37.3, 56.3}}, {{14, 43.4}, {13, 45.5}}, 70.0),
          openingWith(79.6, 0.48, {2, 3, 6, 7, 10, 13}, {{13, -37.7, 56.4}, {10, -43.9, 56.9}}, {{10, 45.8}, {2, 43.6}}, 70.0),
          openingWith(87.8, 0.96, {0, 4, 5, 6, 11, 14}, {{0, -52.5}, {4, 31.2, 52.9}}, {}, 70.0),
          openingWith(65.2, 0.94, {0, 2, 6, 8, 10, 13}, {{8, 38.0}, {2, 59.2, 54.8}}, {}, 70.0),
          openingWith(89.4, 0.84, {0, 2, 6, 9, 12, 14}, {{2, 14.5}, {6, -40.8, 55.0}}, {}, 70.0)})
    {
        EXPECT_EQ(a.st.vert_imu_free_releases + a.st.vert_coast_releases, 1u);
        EXPECT_GE(a.st.vert_release_refused, 1u);
        EXPECT_LT(a.err_end, 3.0);
    }
}

// Nor does the doubt outlast the flight. The first ends in it, on four that
// nothing had checked; the shadow then starts over on the pad, and two wrong
// ones bring the latch on over a right filter: no release before, so one more is
// not enough (OneMoreIsEnoughOnlyInDoubt). Five in view until then: six that
// agree would end a doubt.
TEST(RawGnssShadow, TheDoubtDoesNotOutlastTheFlight)
{
    OpeningCase one;
    one.baro = false;
    one.v0 = 67.9;
    one.t_open = 0.40;
    one.t_end = 48.0;
    one.sky.from_s = 39.0;
    one.sky.keep = {2, 8, 9, 10, 12, 13};
    one.sky.off = {{2, -56.8}};
    one.sky.late = {{9, 1.0e9}, {8, 1.0e9}};
    for (const auto& scene :
         {std::make_pair(std::vector<int>{0, 1, 6, 8, 13, 14}, std::vector<SkyFault::Off>{{8, -15.6, 39.0}, {0, 59.2, 39.0}}),
          std::make_pair(std::vector<int>{2, 3, 6, 7, 11, 12}, std::vector<SkyFault::Off>{{12, -53.1, 39.0}, {7, 59.9, 39.0}})})
    {
        OpeningCase two;
        two.baro = false;
        two.t_dep = 1.0e9;                    // no opening: a steady descent
        two.t_end = 62.0;
        two.sky.keep = scene.first;
        two.sky.late = {{6, 39.0}};
        two.sky.off = scene.second;
        RawGnssShadow::Config c = guarded(true);
        c.ekf.reject_persist = c.ekf.reject_persist_rr = 30;
        c.descent_imu_free = true;
        c.meas.troposphere = false;
        RawGnssShadow sh(c);
        const RawGnssShadow::Stats a = flyOpening(one, c, &sh).st;
        const OpeningRun b = flyOpening(two, c, &sh, one.t_end + 5.0);
        EXPECT_EQ(a.vert_imu_free_releases + a.vert_coast_releases, 1u);
        EXPECT_EQ(b.st.stops, a.stops + 1);
        EXPECT_GT(b.st.vert_release_refused, a.vert_release_refused + 5);
        EXPECT_EQ(b.st.vert_imu_free_releases + b.st.vert_coast_releases, 1u);
        EXPECT_LT(b.err_end, 3.0);
    }
}

// The same in the coast, by its own release.
TEST(RawGnssShadow, AWrongReleaseInTheCoastIsNotKeptEither)
{
    const auto fly = [](double scale, const std::vector<int>& keep, int sat, double mps,
                        const std::vector<std::pair<int, double>>& late) {
        CoastCase o = coastWith(scale, keep, sat, mps);
        o.sky.late = late;
        o.t_end_after_bo = 20.5;
        RawGnssShadow::Config c = guarded(true);
        c.ekf.reject_persist = c.ekf.reject_persist_rr = 30;
        return flyCoast(o, c);
    };
    for (const CoastRun& a : {fly(0.783, {1, 2, 5, 6, 12, 13}, 13, 18.6, {{6, 20.5}, {5, 20.7}}),
                              fly(1.194, {1, 3, 5, 6, 10, 11}, 10, -58.6, {{6, 22.3}, {5, 19.7}})})
    {
        EXPECT_GT(a.verr_max_back, 30.0);
        EXPECT_EQ(a.st.vert_coast_releases, 2u);
        EXPECT_LT(a.verr_end, 3.0);
    }
}

// One more is enough only in doubt, and as many is not enough then either. The
// wrong satellites bring the latch on over a right filter:
//   - two wrong and no release before: a fit with one of the two left out and the
//     other in it can hold one more than agree with the filter, and taking it
//     moved the filter hundreds of m/s;
//   - the same over kVertDoubtS after a release that took the whole sky's fit;
//   - one wrong within kVertDoubtS of such a release: a fit round it that left a
//     good one out holds as many as agree with the filter.
TEST(RawGnssShadow, OneMoreIsEnoughOnlyInDoubt)
{
    const auto fly = [](double from_s, const std::vector<int>& keep, const std::vector<SkyFault::Off>& off, double v0 = 25.0,
                        double t_open = 0.0) {
        OpeningCase o;
        o.baro = false;
        o.v0 = v0;
        o.t_open = t_open;
        if (!(t_open > 0.0))
            o.t_dep = 1.0e9;                  // no opening: a steady descent
        o.t_end = 62.0;
        o.sky.from_s = from_s;                // the whole sky, all right, until then
        o.sky.keep = keep;
        o.sky.off = off;
        RawGnssShadow::Config c = guarded(true);
        c.ekf.reject_persist = c.ekf.reject_persist_rr = 30;
        return flyOpening(o, c);
    };
    for (const OpeningRun& a : {fly(39.0, {0, 1, 6, 8, 13, 14}, {{8, -15.6}, {0, 59.2}}),
                                fly(39.0, {1, 2, 5, 8, 12, 13}, {{13, 53.2}, {8, -26.1}}),
                                fly(39.0, {2, 3, 6, 7, 11, 12}, {{12, -53.1}, {7, 59.9}})})
    {
        EXPECT_GT(a.st.vert_release_refused, 5u);
        EXPECT_EQ(a.st.vert_imu_free_releases + a.st.vert_coast_releases, 0u);
        EXPECT_LT(a.err_end, 3.0);
    }
    for (const OpeningRun& a : {fly(51.3, {0, 2, 4, 5, 11, 14}, {{0, -31.4}, {11, -55.1}}, 74.6, 0.48),
                                fly(52.1, {0, 2, 4, 7, 10, 13}, {{10, 45.0}, {13, -34.1}}, 69.2, 0.75),
                                fly(45.1, {2, 3, 7, 10, 11, 13}, {{11, 55.8}}, 70.3, 0.50),
                                fly(43.7, {4, 5, 9, 11, 12, 14}, {{14, 53.1}}, 73.6, 0.51)})
    {
        EXPECT_GE(a.st.vert_release_refused, 1u);
        EXPECT_EQ(a.st.vert_imu_free_releases + a.st.vert_coast_releases, 1u);
        EXPECT_LT(a.err_end, 3.0);
    }
}

// Four satellites after an opening are too few and the release is refused; the
// IMU-free mode runs out with nothing fused. Two more come, one of them wrong,
// and the five kept lie close together: it is still the descent, and the fit is
// taken, as in the mode.
TEST(RawGnssShadow, OutOfTheImuFreeModeTheDescentIsNoCoast)
{
    OpeningCase o;
    o.baro = false;
    o.v0 = 62.91;
    o.t_open = 0.73;
    o.sky.from_s = 39.0;
    o.sky.keep = {0, 1, 6, 8, 10, 12};
    o.sky.off = {{10, 41.7}};
    o.sky.late = {{8, 45.1}, {10, 45.1}};
    const OpeningRun a = flyOpening(o, guarded(true));
    EXPECT_GE(a.st.imu_free_exits, 1u);
    EXPECT_GT(a.st.vert_release_refused, 5u);
    EXPECT_EQ(a.st.vert_coast_releases, 1u);
    EXPECT_LT(a.err_end, 3.0);
}

// GNSS lost from ignition to after the apogee call, and the boost left the filter
// over 20 m/s off: the first epoch back brings the latch on, so none is fused and
// the IMU-free mode has not begun when the release is due. It is the descent all
// the same, and the kept ones, close together, are taken.
TEST(RawGnssShadow, ADescentThatBeginsLatchedIsNoCoastEither)
{
    const auto fly = [](double scale, double back_s, const std::vector<int>& keep, int sat, double mps) {
        CoastCase o = coastWith(scale, keep, sat, mps);
        o.gnss_back_s = back_s;
        o.call_after_bo = 20.8;
        o.t_end_after_bo = back_s + 18.0;
        RawGnssShadow::Config c = guarded(true);
        c.descent_imu_free = true;
        c.ekf.reject_persist = c.ekf.reject_persist_rr = 30;
        return flyCoast(o, c);
    };
    for (const CoastRun& a : {fly(0.825, 22.71, {4, 5, 9, 10, 11, 12}, 4, -39.8),
                              fly(1.170, 21.74, {4, 5, 9, 10, 11, 12}, 11, 30.8),
                              fly(1.165, 23.82, {0, 2, 3, 4, 10, 11, 12, 14}, 2, 53.3)})
    {
        EXPECT_GT(a.verr_max_back, 20.0);
        EXPECT_EQ(a.st.vert_coast_releases, 1u);
        EXPECT_LT(a.verr_end, 3.0);
    }
}

// With no satellite wrong and the sky whole, the guard changes nothing.
TEST(RawGnssShadow, TheGuardChangesNothingWithNoSatelliteWrong)
{
    CoastCase restore;
    restore.accel_scale = 1.0;
    restore.restore_after_bo = 3.0;
    for (const CoastCase& o : {CoastCase{}, restore})
    {
        const CoastRun b = flyCoast(o, guarded(false)), a = flyCoast(o, guarded(true));
        EXPECT_EQ(a.st.vert_coast_releases, 1u);
        EXPECT_EQ(a.st.vert_release_refused, 0u);
        EXPECT_EQ(a.st.vert_dropped, b.st.vert_dropped);
        EXPECT_EQ(a.st.epochs_applied, b.st.epochs_applied);
        EXPECT_EQ(a.back_s, b.back_s);
        EXPECT_EQ(a.verr_end, b.verr_end);
    }
}


// ── Roll control after a reboot in the boost (#1769) ──

namespace
{

// main.cpp's restore hold (flight_computer/main/restore_control_policy.h):
// the fins neutral past the 500 ms settle until the filter's velocity is
// trusted, by the EKF row's own EKF_VEL_VAR_OK.
constexpr float kRestoreVarOk = 4.0f;          // config::EKF_VEL_VAR_OK
constexpr double kRestorePosSigmaM = 100.0;    // config::RAW_RESTORE_POS_SIGMA_M
constexpr double kRestoreVelSigmaMps = 20.0;   // config::RAW_RESTORE_VEL_SIGMA_MPS
constexpr double kRestoreAttSigmaDeg = 15.0;   // config::RAW_RESTORE_ATT_SIGMA_DEG

// The gain schedule's scale at a speed: TR_ServoControl::applyGainSchedule
// with config.h's V_REF 50 and V_MIN 25, capped at 3 (measured on the real
// controller in test_restore_control_policy.cpp).
double scheduleScale(double v)
{
    const double r = 50.0 / std::max(std::fabs(v), 25.0);
    return std::min(r * r, 3.0);
}

struct BoostRestoreCase
{
    double t_launch = 6.0;
    double boost_mps2 = 40.0;       // up, for burn_s: 200 m/s at burnout
    double burn_s = 5.0;
    double restore_after_launch_s = 5.0;   // the reboot's restore: at burnout (the review's first case)
    double gap_s = 3.0;             // the snapshot that old: 80 m/s against 200
    double gnss_back_s = 4.0;       // after the restore: the receiver's velocity back (< 0: never)
    double t_end_after_restore = 14.0;
};

struct BoostRestoreRun
{
    double restored_at = -1.0;
    double release_s = -1.0;            // after the restore: the hold's release (-1: never)
    double err_at_release = -1.0;       // |filter speed - true| there
    double err_max_after = 0.0;         //   and the largest from then on
    double gain_lo_after = 1e9, gain_hi_after = 0.0;   // the scheduled gain over the true speed's, from then on
    double gain_hi_before_fix = 0.0;    // the old rule's: from the settle, on any healthy state
    double gain_hi_before_fix_s = -1.0;
    uint32_t baro_fused = 0;
    double vert_trusted_s = -1.0;       // after the restore: the vertical variance alone first under the bound
    double vd_err_max_from_6s = 0.0;    // the largest climb-rate error from 6 s after the restore on
};

// The pad to t_launch (GNSS, a barometer at the true height ten a second);
// a boost of boost_mps2 with drag (16 m/s^2 at 200 m/s, the review's harness)
// and GNSS lost from ignition; at restore_after_launch_s a reboot: a new
// filter restored from the snapshot gap_s old, its height the barometer's
// now (as main.cpp rebases it); a coast with drag; GNSS back gnss_back_s
// after the restore. Body = NED, level, as flyCoast.
BoostRestoreRun flyBoostRestore(const BoostRestoreCase& o, RawGnssShadow::Config cfg)
{
    double lat, lon, h;
    ecef_to_geo(kGoldenRmRx, &lat, &lon, &h);
    double r0[3];
    geo_to_ecef(lat, lon, h, r0);
    const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
    auto nedToEcefVec = [&](const double n[3], double out[3]) {
        const double e[3] = {n[1], n[0], -n[2]};
        out[0] = -so * e[0] - sl * co * e[1] + cl * co * e[2];
        out[1] = co * e[0] - sl * so * e[1] + cl * so * e[2];
        out[2] = cl * e[1] + sl * e[2];
    };
    cfg.meas.troposphere = false;
    cfg.restore_pos_sigma_m = kRestorePosSigmaM;
    cfg.restore_vel_sigma_mps = kRestoreVelSigmaMps;
    cfg.restore_att_sigma_deg = kRestoreAttSigmaDeg;
    cfg.restore_seed_bias = true;
    auto make = [&]() {
        auto p = std::make_unique<RawGnssShadow>(cfg);
        for (int i = 0; i < kGoldenRmEphN; ++i)
            p->onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
        return p;
    };
    std::unique_ptr<RawGnssShadow> shp = make();
    SynthSky sky(cfg.meas);
    shp->onSeed(padSeed(kT0, lat, lon, h));
    const double tow0 = goldenEpochs()[0].epoch.tow_s;
    const double dt = 0.002, t_launch = o.t_launch, t_bo = t_launch + o.burn_s;
    const double t_restore = t_launch + o.restore_after_launch_s;
    const double t_back = o.gnss_back_s >= 0.0 ? t_restore + o.gnss_back_s : 1.0e9;
    const double t_end = t_restore + o.t_end_after_restore;
    const int gap_steps = static_cast<int>(std::lround(o.gap_s / dt));
    double p_ned[3] = {}, v_ned[3] = {};
    std::vector<double> hist_vd, hist_pd;   // the truth each step: the snapshot's, gap_s back
    std::vector<TimedRawEpoch> due;
    int next_epoch = 1;
    BoostRestoreRun run;
    bool released = false;
    for (double t = dt; t <= t_end + 1e-9; t += dt)
    {
        double a_n[3] = {0.0, 0.0, 0.0};
        if (t > t_launch)
        {
            const double drag = 16.0 * (v_ned[2] / 200.0) * (v_ned[2] / 200.0);   // against the climb: down
            a_n[2] = (t <= t_bo ? -o.boost_mps2 : kG) + (v_ned[2] < 0.0 ? drag : -drag);
        }
        for (int i = 0; i < 3; ++i)
        {
            p_ned[i] += v_ned[i] * dt + 0.5 * a_n[i] * dt * dt;
            v_ned[i] += a_n[i] * dt;
        }
        hist_vd.push_back(v_ned[2]);
        hist_pd.push_back(p_ned[2]);
        const int64_t t64 = kT0 + static_cast<int64_t>(std::llround(t * 1e6));
        if (t >= t_restore && run.restored_at < 0.0)
        {
            // the reboot: a new filter, restored from the snapshot gap_s old
            const size_t k = hist_vd.size() > static_cast<size_t>(gap_steps) ? hist_vd.size() - 1 - gap_steps : 0;
            double dr[3], r[3], la, lo, hh;
            nedToEcefVec(p_ned, dr);
            for (int i = 0; i < 3; ++i)
                r[i] = r0[i] + dr[i];
            ecef_to_geo(r, &la, &lo, &hh);   // the barometer's height now (rebaseRestoreHeight)
            ShadowSeed seed{};
            seed.time_us = static_cast<uint32_t>(t64);
            seed.lla[0] = la;
            seed.lla[1] = lo;
            seed.lla[2] = hh;
            seed.vel_ned[2] = static_cast<float>(hist_vd[k]);
            seed.quat[0] = 1.0f;
            seed.restore = 1;
            shp = make();
            shp->onSeed(seed);
            run.restored_at = t;
        }
        RawGnssShadow& sh = *shp;
        if (std::lround(t / dt) % 50 == 25)
            sh.onBaro(gnss_raw::ShadowBaro{static_cast<uint32_t>(t64), static_cast<float>(-p_ned[2])});
        ShadowImu s{};
        s.time_us = static_cast<uint32_t>(t64);
        s.acc[2] = static_cast<float>(a_n[2] - kG);   // body = NED (level): f = a - g
        s.flags = t < t_launch ? gnss_raw::kShadowLevel : gnss_raw::kShadowInFlight;
        sh.onImu(s, t64);
        if (t + 1e-9 >= next_epoch * 0.1)
        {
            const bool lost = t >= t_launch && t < t_back;
            if (!lost)
            {
                double dr[3], r[3], v_e[3];
                nedToEcefVec(p_ned, dr);
                nedToEcefVec(v_ned, v_e);
                for (int i = 0; i < 3; ++i)
                    r[i] = r0[i] + dr[i];
                TimedRawEpoch e;
                e.epoch = sky.epoch(tow0 + next_epoch * 0.1, r, v_e);
                e.mcu_us = t64;
                e.gps_week = kGoldenWeek;
                due.push_back(e);
            }
            next_epoch++;
        }
        while (!due.empty() && t64 - due.front().mcu_us >= 200000)
        {
            sh.onEpoch(due.front());
            due.erase(due.begin());
        }
        if (run.restored_at < 0.0)
            continue;

        // what main.cpp reads: the published state, as RawNavAdapter answers it
        gnss_raw::ShadowNav n{};
        sh.navState(n);
        bool healthy = n.running != 0;
        for (int i = 0; i < 3; ++i)
            healthy = healthy && std::isfinite(n.vel_ned[i]);
        const float var_vel[3] = {n.var[3], n.var[4], n.var[5]};
        const bool trusted = RestoreControlPolicy::velocityTrusted(healthy, var_vel, kRestoreVarOk);
        const double since_ms = (t - run.restored_at) * 1000.0;
        const double v_true = std::fabs(v_ned[2]);
        const double v_filt = std::sqrt(double(n.vel_ned[0]) * n.vel_ned[0] + double(n.vel_ned[1]) * n.vel_ned[1] +
                                        double(n.vel_ned[2]) * n.vel_ned[2]);
        const double gain = scheduleScale(v_filt) / scheduleScale(v_true);
        // before #1769: the settle, then the schedule on any healthy state
        if (since_ms >= 500.0 && healthy && gain > run.gain_hi_before_fix)
        {
            run.gain_hi_before_fix = gain;
            run.gain_hi_before_fix_s = t - run.restored_at;
        }
        if (!released && !RestoreControlPolicy::holdFins(static_cast<uint32_t>(since_ms), 500, true, trusted))
        {
            released = true;
            run.release_s = t - run.restored_at;
            run.err_at_release = std::fabs(v_filt - v_true);
        }
        if (run.vert_trusted_s < 0.0 && since_ms >= 500.0 && healthy && n.var[5] >= 0.0f &&
            n.var[5] < kRestoreVarOk)
            run.vert_trusted_s = t - run.restored_at;
        if (t - run.restored_at >= 6.0)
            run.vd_err_max_from_6s = std::max(run.vd_err_max_from_6s, std::fabs(double(n.vel_ned[2]) - v_ned[2]));
        if (released && healthy)
        {
            run.err_max_after = std::max(run.err_max_after, std::fabs(v_filt - v_true));
            run.gain_lo_after = std::min(run.gain_lo_after, gain);
            run.gain_hi_after = std::max(run.gain_hi_after, gain);
        }
    }
    run.baro_fused = shp->stats().baro_fused;
    return run;
}

}  // namespace

// #1769: the review's two cases, each with GNSS back 4 s after the restore:
// a reboot at burnout, restored from a snapshot 3 s old (80 m/s against
// 200); and one with 2 s of burn left, from a snapshot 2 s old (40 against
// 120). Before the fix the schedule ran on the restored speed from the settle
// on; now the fins hold neutral until the filter's velocity is trusted, and
// from then on the gain is the true speed's. Every receiver's flight
// safeguards.
TEST(RawGnssShadow, TheRestoreHoldWaitsForATrustedSpeed)
{
    const char* names[] = {"mosaic-G5", "gnss-sdr-dev", "PX1105R"};
    BoostRestoreCase in_burn;
    in_burn.restore_after_launch_s = 3.0;
    in_burn.gap_s = 2.0;
    const BoostRestoreCase cases[] = {BoostRestoreCase{}, in_burn};
    const char* case_names[] = {"at burnout", "2 s of burn left"};
    for (int c = 0; c < 2; ++c)
        for (int rx = 0; rx < 3; ++rx)
        {
            const BoostRestoreRun a = flyBoostRestore(cases[c], safeguarded(rx));
            std::printf("boost restore %s, %s: before #1769 the gain up to %.1fx (%.1f s after); now held %.2f s, "
                        "%.2f m/s off there, at most %.2f after, the gain %.3f-%.3fx\n",
                        case_names[c], names[rx], a.gain_hi_before_fix, a.gain_hi_before_fix_s, a.release_s,
                        a.err_at_release, a.err_max_after, a.gain_lo_after, a.gain_hi_after);
            ASSERT_GE(a.restored_at, 0.0) << names[rx];
            EXPECT_GT(a.gain_hi_before_fix, 3.0) << case_names[c] << ", " << names[rx];
            ASSERT_GT(a.release_s, cases[c].gnss_back_s) << case_names[c] << ", " << names[rx]
                                                         << ": not before GNSS is back";
            EXPECT_LT(a.err_max_after, 3.0) << case_names[c] << ", " << names[rx];
            EXPECT_GT(a.gain_lo_after, 0.9) << case_names[c] << ", " << names[rx];
            EXPECT_LT(a.gain_hi_after, 1.1) << case_names[c] << ", " << names[rx];
        }
}

// #1769: the same reboot with GNSS never back. On the barometer alone the
// horizontal velocity stays the restore's 20 m/s unsure, and grows: the fins
// hold neutral to the end. That is the worst-axis test's choice, not the
// vertical's: here the barometer has the climb rate right again (1.05 m/s
// off 6 s after, 0.56 with the 0.1 g of accelerometer bias a restored filter
// started with before 2026-12-14: the height moves the velocity as far as
// that doubt says the IMU may be off) well before the vertical variance
// falls under the bound, which it does only late in the coast, and a flight
// that is not straight up has a
// horizontal velocity the snapshot left as stale as its climb.
TEST(RawGnssShadow, TheRestoreHoldHoldsOnTheBarometerAlone)
{
    BoostRestoreCase o;
    o.gnss_back_s = -1.0;
    const char* names[] = {"mosaic-G5", "gnss-sdr-dev", "PX1105R"};
    for (int rx = 0; rx < 3; ++rx)
    {
        const BoostRestoreRun a = flyBoostRestore(o, safeguarded(rx));
        std::printf("boost restore, no GNSS, %s: before #1769 the gain up to %.1fx; barometer samples fused %u; "
                    "the climb rate within %.2f m/s from 6 s on, its variance under the bound %.2f s after; "
                    "released %.2f s after\n",
                    names[rx], a.gain_hi_before_fix, a.baro_fused, a.vd_err_max_from_6s, a.vert_trusted_s,
                    a.release_s);
        ASSERT_GE(a.restored_at, 0.0) << names[rx];
        EXPECT_GT(a.gain_hi_before_fix, 10.0) << names[rx];
        EXPECT_LT(a.release_s, 0.0) << names[rx];
        // what the vertical alone would have done: right from 6 s, trusted only late in the coast (past 10 s)
        EXPECT_LT(a.vd_err_max_from_6s, 1.5) << names[rx];
        EXPECT_GT(a.vert_trusted_s, 10.0) << names[rx];
    }
}

// ---- a pad calibration's gyro offsets, under the running filter (gyroOffsets) ----
//
// The gyro's zero-rate offsets change while the filter runs: every tick reads
// lower by the step from then on. Given the change before its first tick, the
// filter's bias moves by the step and its attitude is the one of the same pad
// with no step; a filter started from a seed takes exactly the changes the
// seed's bias had not.
namespace
{

const float kGyroStep[3] = {0.0024f, -0.0049f, 0.0073f};   // rad/s: one, two and three offset counts
const float kGyroBias[3] = {0.004f, 0.002f, -0.003f};

ShadowSeed biasedSeed(int64_t t_us, const float wb[3])
{
    ShadowSeed s = padSeed(t_us);
    for (int i = 0; i < 3; ++i)
        s.gyro_bias[i] = wb[i];
    s.gyro_bias_still = 1;
    return s;
}

// still ticks at 200 Hz reading `gyro`, t0 (inclusive) to t1 (exclusive)
void feedGyro(RawGnssShadow& sh, int64_t t0, int64_t t1, const float gyro[3])
{
    for (int64_t t = t0; t < t1; t += 5000)
    {
        ShadowImu s = still(t);
        for (int i = 0; i < 3; ++i)
            s.gyro[i] = gyro[i];
        sh.onImu(s, t);
    }
}

double quatAngleDeg(const RawGnssShadow& a, const RawGnssShadow& b)
{
    double d = 0.0;
    for (int i = 0; i < 4; ++i)
        d += static_cast<double>(a.filter().quat()[i]) * b.filter().quat()[i];
    return 2.0 * std::acos(std::min(1.0, std::fabs(d))) * 180.0 / kPi;
}

}  // namespace

TEST(RawGnssShadow, ToldAGyroOffsetChangeItsBiasMovesAndItsAttitudeDoesNot)
{
    float after[3];
    for (int i = 0; i < 3; ++i)
        after[i] = kGyroBias[i] - kGyroStep[i];
    const int64_t t_step = kT0 + 10000000, t_end = kT0 + 20000000;

    RawGnssShadow flown(everyTick()), told(everyTick()), untold(everyTick());
    for (RawGnssShadow* sh : {&flown, &told, &untold})
    {
        sh->onSeed(biasedSeed(kT0, kGyroBias));
        feedGyro(*sh, kT0, t_step, kGyroBias);
        ASSERT_TRUE(sh->running());
    }
    feedGyro(flown, t_step, t_end, kGyroBias);
    told.gyroOffsets(1, kGyroStep);
    feedGyro(told, t_step, t_end, after);
    feedGyro(untold, t_step, t_end, after);
    ASSERT_TRUE(told.running());
    ASSERT_TRUE(untold.running());

    for (int i = 0; i < 3; ++i)
        EXPECT_NEAR(told.filter().gyroBias()[i] - flown.filter().gyroBias()[i], -kGyroStep[i], 2e-6) << "axis " << i;
    EXPECT_LT(quatAngleDeg(told, flown), 0.01);
    // the test can see a change that is not handed over: 10 s of the step as a rate
    EXPECT_GT(quatAngleDeg(untold, flown), 0.5);
}

TEST(RawGnssShadow, AFilterStartedFromALaterSeedDoesNotTakeTheChangeTwice)
{
    float after[3];
    for (int i = 0; i < 3; ++i)
        after[i] = kGyroBias[i] - kGyroStep[i];
    // the pad as it would be had the offsets always been the new ones
    RawGnssShadow ref(everyTick());
    ref.onSeed(biasedSeed(kT0, after));
    feedGyro(ref, kT0, kT0 + 5000000, after);
    ASSERT_TRUE(ref.running());

    // the change, then a seed made after it (its bias in the new offsets' terms)
    RawGnssShadow sh(everyTick());
    sh.gyroOffsets(1, kGyroStep);
    ShadowSeed s = biasedSeed(kT0, after);
    s.gyro_shift_n = 1;
    for (int i = 0; i < 3; ++i)
        s.gyro_shift_total[i] = kGyroStep[i];
    sh.onSeed(s);
    feedGyro(sh, kT0, kT0 + 5000000, after);
    ASSERT_TRUE(sh.running());
    for (int i = 0; i < 3; ++i)
        EXPECT_NEAR(sh.filter().gyroBias()[i], ref.filter().gyroBias()[i], 1e-7) << "axis " << i;
    EXPECT_LT(quatAngleDeg(sh, ref), 1e-4);
}

TEST(RawGnssShadow, AFilterStartedFromAnOlderSeedTakesTheChange)
{
    float after[3];
    for (int i = 0; i < 3; ++i)
        after[i] = kGyroBias[i] - kGyroStep[i];
    RawGnssShadow ref(everyTick());
    ref.onSeed(biasedSeed(kT0, after));
    feedGyro(ref, kT0, kT0 + 5000000, after);
    ASSERT_TRUE(ref.running());

    // the seed was made before the change; the filter starts from it after
    RawGnssShadow sh(everyTick());
    sh.onSeed(biasedSeed(kT0, kGyroBias));
    sh.gyroOffsets(1, kGyroStep);
    feedGyro(sh, kT0, kT0 + 5000000, after);
    ASSERT_TRUE(sh.running());
    for (int i = 0; i < 3; ++i)
        EXPECT_NEAR(sh.filter().gyroBias()[i], ref.filter().gyroBias()[i], 2e-6) << "axis " << i;
    EXPECT_LT(quatAngleDeg(sh, ref), 0.01);
}

TEST(RawGnssShadow, TwoGyroOffsetChangesAddUp)
{
    float mid[3], after[3], total[3];
    for (int i = 0; i < 3; ++i)
    {
        mid[i] = kGyroBias[i] - kGyroStep[i];
        total[i] = kGyroStep[i] + 0.5f * kGyroStep[i];
        after[i] = kGyroBias[i] - total[i];
    }
    RawGnssShadow flown(everyTick()), sh(everyTick());
    for (RawGnssShadow* p : {&flown, &sh})
    {
        p->onSeed(biasedSeed(kT0, kGyroBias));
        feedGyro(*p, kT0, kT0 + 4000000, kGyroBias);
    }
    feedGyro(flown, kT0 + 4000000, kT0 + 12000000, kGyroBias);
    sh.gyroOffsets(1, kGyroStep);
    feedGyro(sh, kT0 + 4000000, kT0 + 8000000, mid);
    sh.gyroOffsets(2, total);
    feedGyro(sh, kT0 + 8000000, kT0 + 12000000, after);
    for (int i = 0; i < 3; ++i)
        EXPECT_NEAR(sh.filter().gyroBias()[i] - flown.filter().gyroBias()[i], -total[i], 3e-6) << "axis " << i;
    EXPECT_LT(quatAngleDeg(sh, flown), 0.01);
}

// The GNSS page's Navigation Filter section (navStatus): not running, all
// zero and no residuals; running through the golden epochs, the last epoch's
// counts as its log record has them, a residual RMS for each kind it fused,
// and the state's 1-sigmas.
TEST(RawGnssShadow, TheNavStatusSaysWhatTheLastEpochFusedAndHowWellItAgreed)
{
    RawGnssShadow::Config cfg = goldenStill();
    cfg.primary = true;
    cfg.min_step_s = 0.01;
    RawGnssShadow sh(cfg);
    RawNavStatusData ns;
    sh.navStatus(ns);
    EXPECT_EQ(ns.flags, 0);
    EXPECT_EQ(ns.used_pr, 0);
    EXPECT_EQ(ns.pr_resid_cm, RNS_NO_RESID);
    EXPECT_EQ(ns.rr_resid_mmps, RNS_NO_RESID);

    std::vector<TimedRawEpoch> epochs = goldenEpochs();
    g_fake_us = 0;
    sh.setClock(fakeClock);
    for (int i = 0; i < kGoldenRmEphN; ++i)
        sh.onEphemeris(kGoldenRmEph[i].bytes, static_cast<size_t>(kGoldenRmEph[i].len));
    sh.onSeed(goldenSeed(kT0, false));
    feedStill(sh, kT0, kT0 + 1000000);
    ASSERT_TRUE(sh.running());
    sh.navStatus(ns);
    EXPECT_EQ(ns.flags & RNS_RUNNING, RNS_RUNNING);
    EXPECT_EQ(ns.flags & RNS_AIDED, 0) << "no epoch yet";
    int64_t t = kT0 + 1000000;
    for (const TimedRawEpoch& e : epochs)
    {
        feedStill(sh, t, e.mcu_us + 20000);
        t = e.mcu_us + 20000;
        sh.onEpoch(e);
    }
    feedStill(sh, t, t + 100000);
    ASSERT_GE(sh.stats().epochs_applied, 1u);
    sh.navStatus(ns);
    EXPECT_EQ(ns.flags & RNS_AIDED, RNS_AIDED);
    const gnss_raw::RawGnssStats& last = sh.stats().last;
    EXPECT_EQ(ns.used_pr, last.used_pr);
    EXPECT_EQ(ns.rejected_pr, last.rejected_pr);
    EXPECT_EQ(ns.used_rr, last.used_rr);
    EXPECT_EQ(ns.rejected_rr, last.rejected_rr);
    ASSERT_GT(last.used_pr, 0);
    EXPECT_NEAR(ns.pr_resid_cm, std::sqrt(last.pr_y2 / last.used_pr) * 100.0, 0.5);
    if (last.used_rr > 0)
        EXPECT_NEAR(ns.rr_resid_mmps, std::sqrt(last.rr_y2 / last.used_rr) * 1000.0, 0.5);
    else
        EXPECT_EQ(ns.rr_resid_mmps, RNS_NO_RESID);
    double p2 = 0.0;
    for (int i = 0; i < 3; ++i)
        p2 += std::pow(static_cast<double>(sh.filter().sigma(gnss_raw::RawGnssEKF<float>::kPos + i)), 2);
    EXPECT_NEAR(ns.pos_sigma_cm, std::sqrt(p2) * 100.0, 0.5);
    EXPECT_GT(ns.vel_sigma_mmps, 0);
    EXPECT_GT(ns.hdg_sigma_cdeg, 0);
    std::printf("nav status: pr %u fused %u refused, rms %.2f m; rr %u fused %u refused, rms %.3f m/s; "
                "pos %.2f m vel %.3f m/s hdg %.1f deg\n",
                ns.used_pr, ns.rejected_pr, ns.pr_resid_cm / 100.0, ns.used_rr, ns.rejected_rr,
                ns.rr_resid_mmps == RNS_NO_RESID ? -1.0 : ns.rr_resid_mmps / 1000.0, ns.pos_sigma_cm / 100.0,
                ns.vel_sigma_mmps / 1000.0, ns.hdg_sigma_cdeg / 100.0);
}
