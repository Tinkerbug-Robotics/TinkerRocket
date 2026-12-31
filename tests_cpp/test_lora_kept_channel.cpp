// The channel an event assigned, saved through power-off (LoraKeptChannel.h).
#include <gtest/gtest.h>

#include <cmath>
#include <cstring>

#include "LoraKeptChannel.h"

namespace {
uint8_t codeOf(const char* id)
{
    for (const auto& p : kLoraRegionProfiles)
        if (std::strcmp(p.id, id) == 0) return p.code;
    return LORA_REGION_NONE;
}
const uint8_t IC = codeOf("IC");
const uint8_t US = codeOf("US");

class LoraKept : public ::testing::Test
{
protected:
    void SetUp() override { loraSetActiveRegion(IC); }
    void TearDown() override { loraSetActiveRegion(LORA_REGION_NONE); }
};
}  // namespace

TEST_F(LoraKept, OnlyIrecKeepsAChannel)
{
    for (const auto& p : kLoraRegionProfiles) EXPECT_EQ(p.keep_channel, p.code == IC) << p.id;
}

TEST_F(LoraKept, StartsOnThePitChannelUntilOneIsSaved)
{
    LoraKeptChannel k;
    EXPECT_FALSE(loraKeptInForce(k));
    LoraStartPreset s = loraStartPreset(k);
    EXPECT_FLOAT_EQ(s.mhz, 912.6f);
    EXPECT_FLOAT_EQ(s.bw_khz, 500.0f);
    EXPECT_EQ(s.sf, LORA_FACTORY_RENDEZVOUS_SF);
    // Hearing each other on the pit channel saves nothing.
    EXPECT_FALSE(loraKeepSession(k, 912.6f, 8, 500.0f, 5));

    EXPECT_TRUE(loraKeepSession(k, 918.2f, 9, 500.0f, 5));
    EXPECT_FALSE(loraKeepSession(k, 918.2f, 9, 500.0f, 5)) << "one NVS write, not one per uplink";
    s = loraStartPreset(k);
    EXPECT_FLOAT_EQ(s.mhz, 918.2f);
    EXPECT_FLOAT_EQ(s.bw_khz, 500.0f);
    EXPECT_EQ(s.sf, 9);
    EXPECT_EQ(s.cr, 5);
    EXPECT_EQ(s.tx_dbm, 22) << "the power starts at the region's default";
}

TEST_F(LoraKept, SurvivesTheNvsBlob)
{
    LoraKeptChannel k, back;
    ASSERT_TRUE(loraKeepSession(k, 918.2f, 8, 500.0f, 5));
    uint8_t blob[sizeof(k)];
    std::memcpy(blob, &k, sizeof(k));
    std::memcpy(&back, blob, sizeof(back));
    EXPECT_TRUE(loraKeptInForce(back));
    EXPECT_TRUE(loraKeptIs(back, 918.2f, 8, 500.0f, 5));
}

TEST_F(LoraKept, ADifferentAssignedChannelReplacesIt)
{
    LoraKeptChannel k;
    ASSERT_TRUE(loraKeepSession(k, 918.2f, 8, 500.0f, 5));
    EXPECT_TRUE(loraKeepSession(k, 920.6f, 8, 500.0f, 5));
    EXPECT_FLOAT_EQ(loraStartPreset(k).mhz, 920.6f);
    // Back to the pit channel is a pick like any other.
    EXPECT_TRUE(loraKeepSession(k, 912.6f, 8, 500.0f, 5));
    EXPECT_FLOAT_EQ(loraStartPreset(k).mhz, 912.6f);
}

TEST_F(LoraKept, NoOtherRegionSavesOrUsesOne)
{
    LoraKeptChannel k;
    for (const auto& p : kLoraRegionProfiles)
    {
        if (p.code == IC) continue;
        loraSetActiveRegion(p.code);
        const float mhz = (p.fixed_bands[0].lo_mhz + p.fixed_bands[0].hi_mhz) * 0.5f;
        EXPECT_FALSE(loraKeepSession(k, mhz, 8, 125.0f, 5)) << p.id;
    }
    loraSetActiveRegion(IC);
    ASSERT_TRUE(loraKeepSession(k, 918.2f, 8, 500.0f, 5));
    // In force only in its own region: every other one starts on its rendezvous.
    for (const auto& p : kLoraRegionProfiles)
    {
        if (p.code == IC) continue;
        loraSetActiveRegion(p.code);
        EXPECT_FALSE(loraKeptInForce(k)) << p.id;
        EXPECT_FLOAT_EQ(loraStartPreset(k).mhz, p.rendezvous_mhz) << p.id;
    }
    loraSetActiveRegion(LORA_REGION_NONE);
    EXPECT_FALSE(loraKeptInForce(k));
    EXPECT_FLOAT_EQ(loraStartPreset(k).mhz, LORA_FACTORY_RENDEZVOUS_MHZ);
}

TEST_F(LoraKept, RefusesAChannelIrecDoesNotAllow)
{
    LoraKeptChannel k;
    EXPECT_FALSE(loraKeepSession(k, 926.8f, 8, 500.0f, 5));
    EXPECT_FALSE(loraKeepSession(k, 918.2f, 8, 250.0f, 5));
    EXPECT_FALSE(loraKeepSession(k, NAN, 8, 500.0f, 5));
    EXPECT_EQ(k.in_use, 0);
}

TEST_F(LoraKept, GarbageFromNvsStartsOnThePitChannel)
{
    LoraKeptChannel k;
    std::memset(&k, 0xFF, sizeof(k));
    EXPECT_FALSE(loraKeptInForce(k));
    LoraKeptChannel good;
    ASSERT_TRUE(loraKeepSession(good, 918.2f, 8, 500.0f, 5));
    k = good; k.region = US;     EXPECT_FALSE(loraKeptInForce(k));
    k = good; k.mhz = 868.3f;    EXPECT_FALSE(loraKeptInForce(k));
    k = good; k.mhz = NAN;       EXPECT_FALSE(loraKeptInForce(k));
    k = good; k.sf = 0;          EXPECT_FALSE(loraKeptInForce(k));
    k = good; k.cr = 9;          EXPECT_FALSE(loraKeptInForce(k));
    k = good; k.in_use = 0;      EXPECT_FALSE(loraKeptInForce(k));
    EXPECT_FLOAT_EQ(loraStartPreset(k).mhz, 912.6f);
}

TEST_F(LoraKept, LeavingIrecForgetsItButTheSweepStillKnowsIt)
{
    LoraKeptChannel k;
    ASSERT_TRUE(loraKeepSession(k, 918.2f, 8, 500.0f, 5));
    EXPECT_FALSE(loraKeptOnUserRegion(k, IC)) << "IREC again changes nothing";
    EXPECT_TRUE(loraKeptInForce(k));
    EXPECT_TRUE(loraKeptOnUserRegion(k, LORA_REGION_NONE));
    EXPECT_FALSE(loraKeptOnUserRegion(k, US)) << "already forgotten: no second write";
    EXPECT_FALSE(loraKeptInForce(k));
    EXPECT_FLOAT_EQ(loraStartPreset(k).mhz, 912.6f);
    EXPECT_TRUE(loraKeptValid(k));
    // The base station found a rocket there: it is the saved channel again.
    EXPECT_TRUE(loraKeepSession(k, 918.2f, 8, 500.0f, 5));
    EXPECT_TRUE(loraKeptInForce(k));
}

TEST_F(LoraKept, TheRocketLeavesItsChannelOnlyUntilItIsConfirmed)
{
    LoraKeptChannel k;
    // A cmd 10 put it on 918.2: not confirmed, so it visits the rendezvous.
    EXPECT_FALSE(rocketStaysOnKeptChannel(k, 918.2f, 8, 500.0f, 5));
    // What does not confirm: a visit, a region change under way, flight.
    EXPECT_FALSE(rocketUplinkConfirmsChannel(true, false, false));
    EXPECT_FALSE(rocketUplinkConfirmsChannel(false, true, false));
    EXPECT_FALSE(rocketUplinkConfirmsChannel(false, false, true));
    EXPECT_TRUE(rocketUplinkConfirmsChannel(false, false, false));
    ASSERT_TRUE(loraKeepSession(k, 918.2f, 8, 500.0f, 5));
    EXPECT_TRUE(rocketStaysOnKeptChannel(k, 918.2f, 8, 500.0f, 5));
    // Moved again: not on the saved channel until the new one is confirmed.
    EXPECT_FALSE(rocketStaysOnKeptChannel(k, 920.6f, 8, 500.0f, 5));
    EXPECT_FALSE(rocketStaysOnKeptChannel(k, 918.2f, 9, 500.0f, 5));
    loraSetActiveRegion(US);
    EXPECT_FALSE(rocketStaysOnKeptChannel(k, 918.2f, 8, 500.0f, 5));
}

TEST(LoraKeptRecovery, ElsewhereTheRuleIsAsBefore)
{
    EXPECT_FALSE(bsRecoveryMayStart(false, 9999, 10000, false, 0));
    EXPECT_TRUE(bsRecoveryMayStart(false, 10000, 10000, false, 0));
    EXPECT_TRUE(bsRecoveryMayStart(false, 60000, 10000, true, 0)) << "straight back, as before";
}

namespace {
// Is the silent base station looking on the rendezvous at t (ms)? Stepped with
// the firmware's rule.
struct BsSim
{
    bool away = false, has_ended = false;
    uint32_t start = 0, end = 0;
    bool step(uint32_t t)
    {
        if (away && t - start >= BS_KEPT_DWELL_MS) { away = false; has_ended = true; end = t; }
        else if (!away && bsRecoveryMayStart(true, t, 10000, has_ended, t - end)) { away = true; start = t; }
        return away;
    }
};
}  // namespace

// The rocket never comes to the rendezvous, so a silent base station has to be
// home most of the time, and never away longer than one dwell.
TEST(LoraKeptRecovery, TheSilentBaseStationIsMostlyHome)
{
    BsSim bs;
    uint32_t away_ms = 0, run = 0, longest = 0;
    const uint32_t total = 3600000;
    for (uint32_t t = 0; t < total; t += 100)
    {
        const bool away = bs.step(t);
        away_ms += away ? 100 : 0;
        run = away ? run + 100 : 0;
        if (run > longest) longest = run;
    }
    EXPECT_LE(longest, BS_KEPT_DWELL_MS);
    EXPECT_LE(away_ms * 100ull / total, 25u);
    EXPECT_GE(away_ms * 100ull / total, 20u);
}

// A rocket that was moved but never confirmed visits the rendezvous 10 s of
// every 30 s. At any phase between the two, one look within three cycles sees
// it for at least 5 s (its beacon comes every 2 s or so).
TEST(LoraKeptRecovery, FindsARocketThatOnlyVisits)
{
    for (uint32_t phase = 0; phase < 30000; phase += 500)
    {
        BsSim bs;
        uint32_t overlap = 0, best = 0;
        for (uint32_t t = 0; t < 30000 + 3 * 40000; t += 100)
        {
            const bool both = bs.step(t) && ((t + phase) % 30000) < 10000;
            overlap = both ? overlap + 100 : 0;
            if (overlap > best) best = overlap;
        }
        EXPECT_GE(best, 4900u) << "phase " << phase;
    }
}
