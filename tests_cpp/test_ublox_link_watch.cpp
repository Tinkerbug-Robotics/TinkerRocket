// #1787: a u-blox that goes silent is set up again
// (TR_GNSSReceiverUBlox_Serial/ublox_link_watch.h).
//
// The driver set the SAM-M10Q up once, in begin(). Its carrier leaves V_BCKP
// open, so a blip of the receiver's supply with the FC up would bring it back
// at its factory rate with NMEA only, and the FC would fly the rest of the
// flight with no GNSS (traced in the code, not benched). The driver now
// watches for a NAV-PVT silence and relinks.
//
// These tests run the watch, and a model of the GNSS poll task (a poll every
// 27 ms, NAV-PVT at 18 Hz) with a receiver whose supply blips. The relink
// itself (the library and the UART) is not host-built; the model gives it the
// time the driver's arithmetic gives a relink, not a measured one.

#include <gtest/gtest.h>

#include <cstdint>

#include "ublox_link_watch.h"

namespace {

using ublox_link::kPollGapMs;
using ublox_link::kRetryMs;
using ublox_link::kSilenceMs;

TEST(UbloxLinkWatch, nothingBeforeBeginBringsTheReceiverUp)
{
    ublox_link::Watch w;
    for (uint32_t t = 0; t < 60000; t += 27) ublox_link::polled(w, t);
    EXPECT_FALSE(ublox_link::relinkDue(w, 60000)) << "begin() failed: no stream to watch";
}

TEST(UbloxLinkWatch, threeSecondsOfSilenceMakeARelinkDue)
{
    ublox_link::Watch w;
    ublox_link::start(w, 1000);
    ublox_link::frame(w, 2000);
    for (uint32_t t = 2000; t < 2000 + kSilenceMs; t += 20) ublox_link::polled(w, t);
    ublox_link::polled(w, 2000 + kSilenceMs - 1);
    EXPECT_FALSE(ublox_link::relinkDue(w, 2000 + kSilenceMs - 1));
    ublox_link::polled(w, 2000 + kSilenceMs);
    EXPECT_TRUE(ublox_link::relinkDue(w, 2000 + kSilenceMs));
}

TEST(UbloxLinkWatch, aFrameRestartsTheSilence)
{
    ublox_link::Watch w;
    ublox_link::start(w, 0);
    for (uint32_t t = 0; t <= 2900; t += 20) ublox_link::polled(w, t);
    ublox_link::frame(w, 2900);
    for (uint32_t t = 2900; t <= 5800; t += 20) ublox_link::polled(w, t);
    EXPECT_FALSE(ublox_link::relinkDue(w, 5800));
}

TEST(UbloxLinkWatch, aFailedRelinkWaitsLongerThanASuccessfulOne)
{
    ublox_link::Watch w;
    ublox_link::start(w, 0);
    ublox_link::attempted(w, 10000, false);
    EXPECT_FALSE(ublox_link::relinkDue(w, 10000 + kRetryMs - 1));
    EXPECT_TRUE(ublox_link::relinkDue(w, 10000 + kRetryMs));
    ublox_link::attempted(w, 20000, true);
    EXPECT_FALSE(ublox_link::relinkDue(w, 20000 + kSilenceMs - 1));
    EXPECT_TRUE(ublox_link::relinkDue(w, 20000 + kSilenceMs)) << "set up again, and still silent";
    EXPECT_EQ(w.relinks, 1u);
    EXPECT_EQ(w.failed, 1u);
    ublox_link::attempted(w, 30000, false);
    ublox_link::frame(w, 31000);
    EXPECT_FALSE(w.retrying) << "a frame ends the retries";
    EXPECT_TRUE(ublox_link::relinkDue(w, 31000 + kSilenceMs));
}

TEST(UbloxLinkWatch, aStarvedPollTaskIsNotASilentReceiver)
{
    ublox_link::Watch w;
    ublox_link::start(w, 0);
    ublox_link::frame(w, 500);
    ublox_link::polled(w, 500);
    ublox_link::polled(w, 500 + kPollGapMs);   // no poll for a second: the stream was not watched
    EXPECT_FALSE(ublox_link::relinkDue(w, 500 + kPollGapMs + kSilenceMs - 1));
    EXPECT_TRUE(ublox_link::relinkDue(w, 500 + kPollGapMs + kSilenceMs));

    ublox_link::Watch v;
    ublox_link::start(v, 0);
    for (uint32_t t = 0; t <= kSilenceMs; t += kPollGapMs - 1) ublox_link::polled(v, t);
    EXPECT_TRUE(ublox_link::relinkDue(v, kSilenceMs)) << "polls just under a second apart still watch it";
}

TEST(UbloxLinkWatch, theMillisecondWrap)
{
    // started 256 ms before the wrap: the silence ends after it
    constexpr uint32_t kT0 = 0xFFFFFF00u;
    ublox_link::Watch w;
    ublox_link::start(w, kT0);
    for (uint32_t k = 0; k < 200; ++k) ublox_link::polled(w, kT0 + k * 20u);
    ASSERT_LT(kT0 + kSilenceMs, kT0) << "the check is past the wrap";
    EXPECT_TRUE(ublox_link::relinkDue(w, kT0 + kSilenceMs));
    EXPECT_FALSE(ublox_link::relinkDue(w, kT0 + kSilenceMs - 1));
}

// The GNSS poll task, a receiver, and its supply. The receiver streams NAV-PVT
// at 18 Hz only while powered and set up; a supply blip leaves it at its
// factory rate, not set up. A relink sets up a powered receiver.
struct PollTask
{
    explicit PollTask(bool watch) : watching(watch) {}

    bool     watching;
    ublox_link::Watch w;
    uint32_t t = 0;
    bool     set_up = true;
    uint32_t off_from = 0, off_until = 0;   // the supply's blip
    uint32_t frames = 0, last_frame = 0;

    // a relink, from the driver's arithmetic: 80 ms + the library's three
    // 600 ms tries for each rate that does not answer; a rate that answers,
    // the switch to 460800 and the configuration, about 1.5 s
    static constexpr uint32_t kMissMs = 80 + 3 * 600;
    static constexpr uint32_t kFoundMs = kMissMs + 1500;   // one rate missed first
    static constexpr uint32_t kNothingMs = 4 * kMissMs;    // every rate, no answer

    bool powered(uint32_t at) const { return !(at >= off_from && at < off_until); }

    void run(uint32_t until)
    {
        for (; t < until; t += 27)
        {
            if (!powered(t)) set_up = false;   // back at its factory rate, NMEA only
            ublox_link::polled(w, t);
            const bool pvt = powered(t) && set_up && (t / 55) != ((t - 27) / 55);   // ~18 Hz
            if (pvt)
            {
                ublox_link::frame(w, t);
                frames++;
                last_frame = t;
            }
            else if (watching && ublox_link::relinkDue(w, t))
            {
                const bool ok = powered(t) && powered(t + kFoundMs);
                t += ok ? kFoundMs : kNothingMs;
                if (ok) set_up = true;
                ublox_link::attempted(w, t, ok);
            }
        }
    }
};

TEST(UbloxLinkWatch, aSupplyBlipNoLongerEndsGnssForTheFlight)
{
    for (bool watching : {false, true})
    {
        PollTask p(watching);
        ublox_link::start(p.w, 0);
        p.off_from = 20000;
        p.off_until = 20270;   // a 0.27 s pack bounce the supercap rides
        p.run(120000);
        if (watching)
        {
            EXPECT_EQ(p.w.relinks, 1u);
            EXPECT_EQ(p.w.failed, 0u);
            EXPECT_GT(p.last_frame, 119000u) << "streaming to the end";
            // the silence, then the relink, then the first epoch
            EXPECT_GT(p.frames, 18u * 100u * 9u / 10u);
        }
        else
        {
            EXPECT_LT(p.last_frame, 20000u) << "before: no NAV-PVT after the blip";
        }
    }
}

TEST(UbloxLinkWatch, aLongOutageIsRetriedUntilTheSupplyReturns)
{
    PollTask p(true);
    ublox_link::start(p.w, 0);
    p.off_from = 20000;
    p.off_until = 40000;   // 20 s dark: an eFuse retrying, a lost contact
    p.run(120000);
    EXPECT_GE(p.w.failed, 1u);
    EXPECT_EQ(p.w.relinks, 1u) << "set up once, after the supply came back";
    EXPECT_GT(p.last_frame, 119000u);
}

TEST(UbloxLinkWatch, aSteadyStreamNeverRelinks)
{
    PollTask p(true);
    ublox_link::start(p.w, 0);
    p.run(600000);
    EXPECT_EQ(p.w.relinks + p.w.failed, 0u);
}

}  // namespace
