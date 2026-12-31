// LoRa band by region (LoraRegion.h, the generated LoraRegionTable.h and
// LoraRegionGrid.h, and the region-aware parts of RocketComputerTypes.h).
//
// The figures checked here are the generated table's, which come from
// tools/lora_regions/regions.json; the grid cases are places whose region is
// not in doubt, plus border towns. Nothing here was measured on a board.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <set>
#include <string>
#include <vector>

#include "RocketComputerTypes.h"
#include "LoraRegionGrid.h"

namespace {

uint8_t codeOf(const char* id)
{
    for (const auto& p : kLoraRegionProfiles)
        if (std::strcmp(p.id, id) == 0) return p.code;
    ADD_FAILURE() << "no region " << id;
    return 0;
}

const LoraRegionProfile* prof(const char* id) { return loraRegionProfile(codeOf(id)); }

uint8_t lookup(double lat, double lon)
{
    return loraRegionGridLookup(kLoraRegionGrid, kLoraRegionGridLen, lat, lon);
}

// Every test that changes the active region puts it back, so the rest of the
// host suite keeps seeing the no-region (US 902-928 MHz) channel table.
class ActiveRegion : public ::testing::Test
{
protected:
    void TearDown() override { loraSetActiveRegion(LORA_REGION_NONE); }
};

}  // namespace

// ---------------------------------------------------------------------------
// The table
// ---------------------------------------------------------------------------

TEST(LoraRegionTable, CodesRunOneToNAndIdsAreUnique)
{
    std::set<std::string> ids;
    for (uint8_t i = 0; i < LORA_REGION_COUNT; i++)
    {
        EXPECT_EQ(kLoraRegionProfiles[i].code, i + 1);
        EXPECT_EQ(std::strlen(kLoraRegionProfiles[i].id), 2u);
        EXPECT_TRUE(ids.insert(kLoraRegionProfiles[i].id).second) << kLoraRegionProfiles[i].id;
    }
    EXPECT_EQ(LORA_REGION_COUNT, 23);
    EXPECT_EQ(loraRegionProfile(LORA_REGION_NONE), nullptr);
    EXPECT_EQ(loraRegionProfile(LORA_REGION_BORDER), nullptr);
    EXPECT_EQ(loraRegionProfile(LORA_REGION_COUNT + 1), nullptr);   // a newer build's region
    EXPECT_STREQ(loraRegionId(LORA_REGION_NONE), "--");
    EXPECT_STREQ(loraRegionId(LORA_REGION_BORDER), "XB");
    EXPECT_STREQ(loraRegionId(codeOf("JP")), "JP");
}

TEST(LoraRegionTable, EveryRendezvousIsAFixedChannelTheRegionAllows)
{
    for (const auto& p : kLoraRegionProfiles)
    {
        EXPECT_TRUE(loraRegionChannelAllowed(&p, p.rendezvous_mhz, p.rendezvous_bw_khz)) << p.id;
        EXPECT_GE(p.fixed_default_dbm, LORA_REGION_MODULE_MIN_DBM) << p.id;
        EXPECT_LE(p.fixed_default_dbm, LORA_REGION_MODULE_MAX_DBM) << p.id;
        if (p.n_hop_bands)
        {
            EXPECT_GE(p.hop_default_dbm, LORA_REGION_MODULE_MIN_DBM) << p.id;
            EXPECT_LE(p.hop_default_dbm, LORA_REGION_MODULE_MAX_DBM) << p.id;
        }
    }
}

TEST(LoraRegionTable, EightRendezvousChannels)
{
    std::set<float> ch;
    for (const auto& p : kLoraRegionProfiles) ch.insert(p.rendezvous_mhz);
    EXPECT_EQ(ch, (std::set<float>{922.5f, 919.75f, 916.0f, 912.6f, 869.525f, 868.95f, 868.3f, 866.5f}));
}

TEST(LoraRegionTable, PowerFiguresForA2dBiAntenna)
{
    // 0.75 mW EIRP (50 mV/m at 3 m) - 2.15 dBi = -3.4 dBm, rounded down.
    EXPECT_EQ(prof("US")->fixed_limit_dbm, -4);
    EXPECT_EQ(prof("US")->fixed_default_dbm, -4);
    EXPECT_EQ(prof("US")->hop_default_dbm, 22);          // 1 W conducted, capped at the module
    EXPECT_EQ(prof("CA")->fixed_default_dbm, -4);
    // Mexico's fixed limit is below anything the module can send.
    EXPECT_LT(prof("MX")->fixed_limit_dbm, LORA_REGION_MODULE_MIN_DBM);
    EXPECT_EQ(prof("MX")->fixed_default_dbm, LORA_REGION_MODULE_MIN_DBM);
    EXPECT_TRUE(loraRegionTxAboveLimit(prof("MX"), false, LORA_REGION_MODULE_MIN_DBM));
    EXPECT_FALSE(loraRegionTxAboveLimit(prof("MX"), true, 22));
    // 500 mW ERP in Europe's 869.4-869.65 MHz band: the module's 22 dBm.
    EXPECT_EQ(prof("EU")->fixed_default_dbm, 22);
    EXPECT_EQ(prof("EU")->duty_permille, 100);
    // 25 mW ERP = 13.98 dBm ERP = 13.98 dBm conducted at 2.15 dBi -> 13.
    EXPECT_EQ(prof("RU")->fixed_default_dbm, 13);
    // Japan: 20 mW conducted (13.01 dBm) and 16 dBm EIRP (13.85 conducted).
    EXPECT_EQ(prof("JP")->fixed_default_dbm, 13);
    EXPECT_EQ(prof("JP")->lbt_threshold_dbm, -80);
    EXPECT_EQ(prof("JP")->max_send_ms, 200);
    // Korea: 25 mW EIRP - 2.15 dBi = 11.83 dBm.
    EXPECT_EQ(prof("KR")->fixed_default_dbm, 11);
    EXPECT_EQ(prof("KR")->lbt_threshold_dbm, -65);
    // China: 5 mW ERP = 6.99 dBm -> 6.
    EXPECT_EQ(prof("CN")->fixed_default_dbm, 6);
    EXPECT_EQ(prof("CN")->duty_permille, 10);
    EXPECT_EQ(prof("IN")->duty_permille, 25);
    // The UK row copies the EU's figures; the Ofcom text was not read.
    EXPECT_FALSE(prof("UK")->verified);
    EXPECT_TRUE(prof("EU")->verified);
    // Above the limit is the user's choice; the app warns.
    EXPECT_TRUE(loraRegionTxAboveLimit(prof("US"), false, 12));
    EXPECT_FALSE(loraRegionTxAboveLimit(prof("US"), false, -4));
    EXPECT_FALSE(loraRegionTxAboveLimit(nullptr, false, 22));
    EXPECT_EQ(loraRegionDefaultTxDbm(prof("US"), true), 22);
    EXPECT_EQ(loraRegionDefaultTxDbm(prof("AU"), true), 22);    // no hopping there: the fixed figure
}

// ---------------------------------------------------------------------------
// Power by link mode (decided 2026-12-11: "board should raise power to the max
// available, and the user should be able to manually exceed limits with a
// warning")
// ---------------------------------------------------------------------------

TEST(LoraHopPower, StartsAtTheMostEachHoppingRegionAllows)
{
    int hopping_regions = 0;
    for (const auto& p : kLoraRegionProfiles)
    {
        if (p.n_hop_bands == 0) continue;
        hopping_regions++;
        // No pick: the region's hopping limit, clamped to the module.
        const int want = std::min<int>(std::max<int>(p.hop_limit_dbm, LORA_REGION_MODULE_MIN_DBM),
                                       LORA_REGION_MODULE_MAX_DBM);
        EXPECT_EQ(loraHopTxDbm(&p, false, -9), want) << p.id;
        EXPECT_FALSE(loraRegionTxAboveLimit(&p, true, loraHopTxDbm(&p, false, -9))) << p.id;
        // Never below the one-channel default it replaces on hop channels.
        EXPECT_GE(loraHopTxDbm(&p, false, -9), p.fixed_default_dbm) << p.id;
    }
    EXPECT_GE(hopping_regions, 7);   // US, CA, MX, BR, AR, TW, HK
    // The regions the website guide names: 22 dBm, up from -4 (10 in Hong Kong).
    for (const char* id : {"US", "CA", "BR", "TW"})
    {
        EXPECT_EQ(prof(id)->fixed_default_dbm, -4) << id;
        EXPECT_EQ(loraHopTxDbm(prof(id), false, 0), 22) << id;
    }
    EXPECT_EQ(prof("HK")->fixed_default_dbm, 10);
    EXPECT_EQ(loraHopTxDbm(prof("HK"), false, 0), 22);
}

TEST(LoraHopPower, APickReplacesTheMaximumEvenAboveTheLimit)
{
    EXPECT_EQ(loraHopTxDbm(prof("US"), true, 10), 10);
    EXPECT_EQ(loraHopTxDbm(prof("US"), true, -9), -9);
    // No hopping region in the table has a hopping limit under the module's
    // 22 dBm, so a made-up one checks the warning case: the pick stands, and
    // the limit check flags it.
    LoraRegionProfile low = *prof("US");
    low.hop_limit_dbm   = 14;
    low.hop_default_dbm = 14;
    EXPECT_EQ(loraHopTxDbm(&low, false, 0), 14);
    EXPECT_EQ(loraHopTxDbm(&low, true, 20), 20);
    EXPECT_TRUE(loraRegionTxAboveLimit(&low, true, loraHopTxDbm(&low, true, 20)));
    EXPECT_FALSE(loraRegionTxAboveLimit(&low, true, loraHopTxDbm(&low, true, 14)));
}

TEST(LoraHopPower, APickOffTheAirIsMovedIntoTheModuleRange)
{
    EXPECT_EQ(loraTxPickClamp(INT8_MIN), LORA_REGION_MODULE_MIN_DBM);
    EXPECT_EQ(loraTxPickClamp(-10), LORA_REGION_MODULE_MIN_DBM);
    EXPECT_EQ(loraTxPickClamp(-9), -9);
    EXPECT_EQ(loraTxPickClamp(5), 5);
    EXPECT_EQ(loraTxPickClamp(22), 22);
    EXPECT_EQ(loraTxPickClamp(23), LORA_REGION_MODULE_MAX_DBM);
    EXPECT_EQ(loraTxPickClamp(INT8_MAX), LORA_REGION_MODULE_MAX_DBM);
}

TEST(LoraFramePower, FixedChannelUsesTheFixedPowerOnEveryFrame)
{
    // The user's Fixed Channel power, above the limit too (the apps warn).
    EXPECT_EQ(loraFrameTxDbm(prof("US"), false, false, -4, 22), -4);
    EXPECT_EQ(loraFrameTxDbm(prof("US"), false, false, 12, 22), 12);
    EXPECT_TRUE(loraRegionTxAboveLimit(prof("US"), false, 12));
    // "On a hop channel" cannot happen on Fixed Channel; the fixed power holds.
    EXPECT_EQ(loraFrameTxDbm(prof("US"), false, true, 12, 22), 12);
    // A region that cannot hop runs Fixed Channel whatever the stored pick.
    EXPECT_EQ(loraFrameTxDbm(prof("AU"), false, false, 22, 5), 22);
}

TEST(LoraFramePower, HoppingUsesTheHoppingPowerOnHopChannels)
{
    EXPECT_EQ(loraFrameTxDbm(prof("US"), true, true, -4, 22), 22);
    EXPECT_EQ(loraFrameTxDbm(prof("US"), true, true, -4, 10), 10);   // a pick
    // The Fixed Channel power does not reach hop channels, high or low.
    EXPECT_EQ(loraFrameTxDbm(prof("US"), true, true, -9, 22), 22);
    EXPECT_EQ(loraFrameTxDbm(prof("US"), true, true, 22, 5), 5);
}

TEST(LoraFramePower, OneChannelNeverGetsMoreThanItsDefaultWhileHopping)
{
    // Before hopping starts, READY, a scan pause, an uplink to a rocket not
    // hopping: the one-channel default, not the hopping power.
    EXPECT_EQ(loraFrameTxDbm(prof("US"), true, false, -4, 22), -4);
    EXPECT_EQ(loraFrameTxDbm(prof("HK"), true, false, 10, 22), 10);
    // A Fixed Channel power the user raised does not leak into the hop mode.
    EXPECT_EQ(loraFrameTxDbm(prof("US"), true, false, 22, 22), -4);
    // A hopping pick below the default lowers these frames too.
    EXPECT_EQ(loraFrameTxDbm(prof("US"), true, false, -4, -9), -9);
    for (const auto& p : kLoraRegionProfiles)
    {
        if (p.n_hop_bands == 0) continue;
        for (int pick = LORA_REGION_MODULE_MIN_DBM; pick <= LORA_REGION_MODULE_MAX_DBM; pick++)
        {
            const int8_t one = loraFrameTxDbm(&p, true, false, LORA_REGION_MODULE_MAX_DBM,
                                              loraHopTxDbm(&p, true, (int8_t)pick));
            EXPECT_LE(one, p.fixed_default_dbm) << p.id << " pick " << pick;
            EXPECT_LE(one, pick) << p.id << " pick " << pick;
        }
    }
}

// ---------------------------------------------------------------------------
// Fixed channels
// ---------------------------------------------------------------------------

TEST(LoraRegionChannel, EuropeHoldsOneBw250Channel)
{
    const auto* eu = prof("EU");
    EXPECT_TRUE(loraRegionChannelAllowed(eu, 869.525f, 250.0f));
    EXPECT_TRUE(loraRegionChannelAllowed(eu, 869.525f, 125.0f));
    EXPECT_FALSE(loraRegionChannelAllowed(eu, 869.55f, 250.0f));    // past 869.65 MHz
    EXPECT_FALSE(loraRegionChannelAllowed(eu, 869.525f, 500.0f));
    EXPECT_FALSE(loraRegionChannelAllowed(eu, 915.0f, 250.0f));     // today's channel
}

// IREC (2026-12-28): the 2027 band plan's Mode A, one fixed 500 kHz channel,
// never hopping, whole inside one of its three ranges.
TEST(LoraRegionChannel, IrecIsOneFixed500kHzChannelInsideOneRange)
{
    const auto* ic = prof("IC");
    ASSERT_NE(ic, nullptr);
    EXPECT_EQ(ic->n_hop_bands, 0);
    EXPECT_EQ(ic->fixed_default_dbm, 22);
    // Starts on the Pit channel, the only one allowed before one is assigned.
    EXPECT_FLOAT_EQ(ic->rendezvous_mhz, 912.6f);
    EXPECT_FLOAT_EQ(ic->rendezvous_bw_khz, 500.0f);
    // Table 3-3: every COTS GPS channel, 913.4 to 924.6 MHz in 0.8 MHz steps.
    for (int i = 0; i <= 14; i++)
        EXPECT_TRUE(loraRegionChannelAllowed(ic, 913.4f + 0.8f * (float)i, 500.0f)) << i;
    EXPECT_TRUE(loraRegionChannelAllowed(ic, 902.25f, 500.0f));     // the SRAD range's ends
    EXPECT_TRUE(loraRegionChannelAllowed(ic, 911.75f, 500.0f));
    EXPECT_FALSE(loraRegionChannelAllowed(ic, 912.0f, 500.0f));     // across SRAD and Pit
    EXPECT_FALSE(loraRegionChannelAllowed(ic, 913.0f, 500.0f));     // across Pit and COTS GPS
    EXPECT_FALSE(loraRegionChannelAllowed(ic, 925.0f, 500.0f));     // into Featherweight's own
    EXPECT_FALSE(loraRegionChannelAllowed(ic, 925.6f, 500.0f));
    EXPECT_FALSE(loraRegionChannelAllowed(ic, 926.8f, 500.0f));
    // Narrower than 500 kHz needs a ham licence there.
    EXPECT_FALSE(loraRegionChannelAllowed(ic, 918.2f, 250.0f));
    EXPECT_FALSE(loraRegionChannelAllowed(ic, 918.2f, 125.0f));
    // The other rows still take any bandwidth up to their widest.
    for (const auto& p : kLoraRegionProfiles)
        if (p.code != ic->code) EXPECT_EQ(p.min_bw_khz, 0) << p.id;
}

// No place on Earth is IREC: only the user picks it, and it holds against the
// rocket's own fix in Texas until the user sets Automatic again.
TEST(LoraRegionGrid, NoCellIsIrecAndTheOverrideHoldsAgainstAFix)
{
    const uint8_t ic = codeOf("IC");
    for (double lat = -89.95; lat < 90.0; lat += 0.5)
        for (double lon = -179.95; lon < 180.0; lon += 0.5)
            ASSERT_NE(lookup(lat, lon), ic) << lat << ", " << lon;
    const uint8_t us = lookup(31.05, -103.55);
    EXPECT_EQ(us, codeOf("US"));

    LoraRegionLatch l;
    loraRegionLatchBoot(l, us, ic);
    LoraRegionSource src = LoraRegionSource::None;
    for (uint32_t t = 0; t <= 2 * LORA_REGION_FIX_SPAN_MS; t += 1000)
        (void)loraRegionLatchOnFix(l, us, 1000 + t, false, false);
    EXPECT_EQ(loraRegionEffective(l, &src), ic);
    EXPECT_EQ(src, LoraRegionSource::Override);
    ASSERT_TRUE(loraRegionLatchSetOverride(l, LORA_REGION_NONE, false));
    EXPECT_EQ(loraRegionEffective(l, &src), us);
}

TEST(LoraRegionChannel, JapanAndKoreaChannelGrids)
{
    const auto* jp = prof("JP");
    EXPECT_TRUE(loraRegionChannelAllowed(jp, 922.5f, 250.0f));      // units 33 + 34
    EXPECT_TRUE(loraRegionChannelAllowed(jp, 927.9f, 250.0f));
    EXPECT_FALSE(loraRegionChannelAllowed(jp, 922.6f, 250.0f));     // off the unit grid
    EXPECT_FALSE(loraRegionChannelAllowed(jp, 922.3f, 250.0f));     // would bundle unit 32 with 33
    EXPECT_FALSE(loraRegionChannelAllowed(jp, 928.1f, 250.0f));
    const auto* kr = prof("KR");
    EXPECT_TRUE(loraRegionChannelAllowed(kr, 922.1f, 250.0f));      // channel 26
    EXPECT_TRUE(loraRegionChannelAllowed(kr, 922.5f, 250.0f));      // channel 28
    EXPECT_TRUE(loraRegionChannelAllowed(kr, 923.3f, 250.0f));      // channel 32
    EXPECT_FALSE(loraRegionChannelAllowed(kr, 921.9f, 250.0f));     // channel 25: 10 mW only
    EXPECT_FALSE(loraRegionChannelAllowed(kr, 922.4f, 250.0f));     // not a table channel
}

TEST(LoraRegionChannel, NarrowBandRegionsAndSplitBands)
{
    EXPECT_TRUE(loraRegionChannelAllowed(prof("IL"), 916.0f, 125.0f));
    EXPECT_FALSE(loraRegionChannelAllowed(prof("IL"), 916.0f, 250.0f));   // 200 kHz limit
    EXPECT_TRUE(loraRegionChannelAllowed(prof("IN"), 866.5f, 125.0f));
    EXPECT_FALSE(loraRegionChannelAllowed(prof("IN"), 866.5f, 250.0f));
    EXPECT_TRUE(loraRegionChannelAllowed(prof("BR"), 905.0f, 250.0f));
    EXPECT_FALSE(loraRegionChannelAllowed(prof("BR"), 910.0f, 250.0f));   // the 907.5-915 gap
    EXPECT_TRUE(loraRegionChannelAllowed(prof("BR"), 915.125f, 250.0f));
    EXPECT_FALSE(loraRegionChannelAllowed(prof("BR"), 915.0f, 250.0f));   // half below 915
    EXPECT_TRUE(loraRegionChannelAllowed(prof("HK"), 919.75f, 250.0f));
    EXPECT_FALSE(loraRegionChannelAllowed(prof("HK"), 922.5f, 250.0f));   // 920-925: hopping only
}

TEST(LoraRegionChannel, RefusesGarbageAndNoRegion)
{
    EXPECT_FALSE(loraRegionChannelAllowed(nullptr, 922.5f, 250.0f));
    EXPECT_FALSE(loraRegionChannelAllowed(prof("AU"), NAN, 250.0f));
    EXPECT_FALSE(loraRegionChannelAllowed(prof("AU"), 922.5f, NAN));
    EXPECT_FALSE(loraRegionChannelAllowed(prof("AU"), 922.5f, 0.0f));
    EXPECT_FALSE(loraRegionChannelAllowed(prof("AU"), 922.5f, -250.0f));
    EXPECT_FALSE(loraRegionChannelAllowed(prof("AU"), INFINITY, 250.0f));
}

// ---------------------------------------------------------------------------
// The grid
// ---------------------------------------------------------------------------

TEST(LoraRegionGrid, LaunchSitesAndCities)
{
    struct P { const char* name; double lat, lon; const char* id; };
    const P pts[] = {
        {"Black Rock Desert", 40.85, -119.1, "US"},   {"Spaceport America", 32.99, -106.97, "US"},
        {"Cape Canaveral", 28.4, -80.6, "US"},        {"Honolulu", 21.3, -157.85, "US"},
        {"San Juan", 18.45, -66.1, "US"},             {"Ottawa", 45.42, -75.7, "CA"},
        {"Mexico City", 19.43, -99.13, "MX"},         {"Sao Paulo", -23.55, -46.63, "BR"},
        {"Buenos Aires", -34.6, -58.4, "AR"},         {"Santiago", -33.45, -70.67, "CL"},
        {"Woomera", -31.2, 136.8, "AU"},              {"Auckland", -36.85, 174.76, "NZ"},
        {"Chatham Islands", -43.95, -176.55, "NZ"},   {"Berlin", 52.52, 13.4, "EU"},
        {"Tenerife", 28.3, -16.5, "EU"},              {"Esrange", 67.89, 21.1, "EU"},
        {"London", 51.5, -0.12, "UK"},                {"Moscow", 55.75, 37.6, "RU"},
        {"Tel Aviv", 32.08, 34.78, "IL"},             {"Johannesburg", -26.2, 28.05, "ZA"},
        {"New Delhi", 28.6, 77.2, "IN"},              {"Beijing", 39.9, 116.4, "CN"},
        {"Tanegashima", 30.4, 130.97, "JP"},          {"Seoul", 37.57, 126.98, "KR"},
        {"Taipei", 25.03, 121.56, "TW"},              {"Hong Kong", 22.32, 114.17, "HK"},
        {"Singapore", 1.35, 103.82, "SG"},            {"Kuala Lumpur", 3.14, 101.69, "MY"},
        {"Bangkok", 13.75, 100.5, "TH"},
    };
    for (const auto& p : pts)
        EXPECT_STREQ(loraRegionId(lookup(p.lat, p.lon)), p.id) << p.name;
}

TEST(LoraRegionGrid, BordersAndUnlistedCountries)
{
    // Different link settings on either side: border cells.
    EXPECT_EQ(lookup(31.76, -106.49), LORA_REGION_BORDER);   // El Paso / Ciudad Juarez
    EXPECT_EQ(lookup(46.2, 6.14), LORA_REGION_BORDER);       // Geneva (EU / Switzerland)
    EXPECT_EQ(lookup(-29.31, 27.48), LORA_REGION_BORDER);    // Maseru (South Africa / Lesotho)
    // Countries not in the table, open sea and EU territory outside Europe.
    EXPECT_EQ(lookup(47.37, 8.54), LORA_REGION_NONE);        // Zurich
    EXPECT_EQ(lookup(59.9, 10.75), LORA_REGION_NONE);        // Oslo
    EXPECT_EQ(lookup(30.0, -40.0), LORA_REGION_NONE);        // mid Atlantic
    EXPECT_EQ(lookup(5.16, -52.65), LORA_REGION_NONE);       // Kourou, French Guiana
    // Same settings either side: no border. The US and Canada share one
    // profile, so a site near their border is simply in one of them.
    const uint8_t windsor = lookup(42.31, -83.03);
    EXPECT_TRUE(windsor == codeOf("US") || windsor == codeOf("CA"));
}

TEST(LoraRegionGrid, EdgesWrapAndGarbage)
{
    EXPECT_EQ(lookup(NAN, 0.0), LORA_REGION_NONE);
    EXPECT_EQ(lookup(0.0, NAN), LORA_REGION_NONE);
    EXPECT_EQ(lookup(91.0, 0.0), LORA_REGION_NONE);
    EXPECT_EQ(lookup(0.0, 181.0), LORA_REGION_NONE);
    (void)lookup(90.0, 180.0);    // the corners answer something without reading past the grid
    (void)lookup(-90.0, -180.0);
    // 180 E and 180 W are the same meridian: the same column.
    EXPECT_EQ(lookup(-16.5, 180.0), lookup(-16.5, -180.0));

    EXPECT_EQ(loraRegionGridLookup(nullptr, 0, 0.0, 0.0), LORA_REGION_NONE);
    const uint8_t bad_magic[16] = {'X', 'R', 'G', '1'};
    EXPECT_EQ(loraRegionGridLookup(bad_magic, sizeof bad_magic, 52.5, 13.4), LORA_REGION_NONE);
    // Every truncation of the real grid answers without reading past its end.
    for (size_t cut : {size_t(16), size_t(100), size_t(7216), kLoraRegionGridLen / 2, kLoraRegionGridLen - 1})
        (void)loraRegionGridLookup(kLoraRegionGrid, cut, 52.52, 13.4);
}

// ---------------------------------------------------------------------------
// Once per power-on
// ---------------------------------------------------------------------------

TEST(LoraRegionLatch, BootsOnTheSavedRegionAndTheFirstGoodFixSetsIt)
{
    LoraRegionLatch l;
    loraRegionLatchBoot(l, codeOf("EU"), LORA_REGION_NONE);
    LoraRegionSource src;
    EXPECT_EQ(loraRegionEffective(l, &src), codeOf("EU"));
    EXPECT_EQ(src, LoraRegionSource::Saved);

    const uint8_t uk = codeOf("UK");
    EXPECT_FALSE(loraRegionLatchOnFix(l, uk, 1000, false));
    EXPECT_FALSE(loraRegionLatchOnFix(l, uk, 31000, false));
    EXPECT_FALSE(loraRegionLatchOnFix(l, uk, 60999, false));   // third fix, but under 60 s
    EXPECT_EQ(loraRegionEffective(l), codeOf("EU"));
    EXPECT_TRUE(loraRegionLatchOnFix(l, uk, 61000, false));
    EXPECT_EQ(loraRegionEffective(l, &src), uk);
    EXPECT_EQ(src, LoraRegionSource::Fix);

    // Held until power-off: a later fix elsewhere changes nothing.
    for (uint32_t t = 70000; t < 400000; t += 10000)
        EXPECT_FALSE(loraRegionLatchOnFix(l, codeOf("EU"), t, false));
    EXPECT_EQ(loraRegionEffective(l), uk);
    EXPECT_EQ(l.last_lookup, codeOf("EU"));      // still shown in the app
}

TEST(LoraRegionLatch, BorderCellsNeverCountAndBreakARun)
{
    LoraRegionLatch l;
    loraRegionLatchBoot(l, LORA_REGION_NONE, LORA_REGION_NONE);
    const uint8_t us = codeOf("US");
    loraRegionLatchOnFix(l, us, 0, false);
    loraRegionLatchOnFix(l, us, 30000, false);
    loraRegionLatchOnFix(l, LORA_REGION_BORDER, 45000, false);
    EXPECT_FALSE(loraRegionLatchOnFix(l, us, 60000, false));   // the run restarted
    EXPECT_EQ(loraRegionEffective(l), LORA_REGION_NONE);       // silent: nothing saved
    for (uint32_t t = 0; t < 600000; t += 10000)
        EXPECT_FALSE(loraRegionLatchOnFix(l, LORA_REGION_BORDER, 100000 + t, false));
    EXPECT_EQ(loraRegionEffective(l), LORA_REGION_NONE);
}

TEST(LoraRegionLatch, AConfirmedFixOutsideTheTableTurnsTheTransmitterOff)
{
    LoraRegionLatch l;
    loraRegionLatchBoot(l, codeOf("EU"), LORA_REGION_NONE);
    loraRegionLatchOnFix(l, LORA_REGION_NONE, 0, false);        // Switzerland
    loraRegionLatchOnFix(l, LORA_REGION_NONE, 30000, false);
    EXPECT_TRUE(loraRegionLatchOnFix(l, LORA_REGION_NONE, 60000, false));
    LoraRegionSource src;
    EXPECT_EQ(loraRegionEffective(l, &src), LORA_REGION_NONE);
    EXPECT_EQ(src, LoraRegionSource::None);
    // Only the user's pick brings it back.
    EXPECT_TRUE(loraRegionLatchSetOverride(l, codeOf("EU"), false));
    EXPECT_EQ(loraRegionEffective(l, &src), codeOf("EU"));
    EXPECT_EQ(src, LoraRegionSource::Override);
}

TEST(LoraRegionLatch, NothingChangesInFlight)
{
    LoraRegionLatch l;
    loraRegionLatchBoot(l, codeOf("AU"), LORA_REGION_NONE);
    for (uint32_t t = 0; t <= 120000; t += 10000)
        EXPECT_FALSE(loraRegionLatchOnFix(l, codeOf("NZ"), t, true));
    EXPECT_EQ(loraRegionEffective(l), codeOf("AU"));
    EXPECT_FALSE(loraRegionLatchSetOverride(l, codeOf("NZ"), true));
    loraRegionLatchSetPhone(l, codeOf("NZ"), true);
    EXPECT_EQ(loraRegionEffective(l), codeOf("AU"));
}

TEST(LoraRegionLatch, PhoneOnlyUntilTheRocketHasAFix)
{
    LoraRegionLatch l;
    loraRegionLatchBoot(l, LORA_REGION_NONE, LORA_REGION_NONE);
    EXPECT_EQ(loraRegionEffective(l), LORA_REGION_NONE);
    loraRegionLatchSetPhone(l, codeOf("JP"), false);
    LoraRegionSource src;
    EXPECT_EQ(loraRegionEffective(l, &src), codeOf("JP"));
    EXPECT_EQ(src, LoraRegionSource::Phone);
    loraRegionLatchOnFix(l, codeOf("KR"), 0, false);
    loraRegionLatchOnFix(l, codeOf("KR"), 30000, false);
    loraRegionLatchOnFix(l, codeOf("KR"), 60000, false);
    EXPECT_EQ(loraRegionEffective(l, &src), codeOf("KR"));
    EXPECT_EQ(src, LoraRegionSource::Fix);
    loraRegionLatchSetPhone(l, codeOf("JP"), false);
    EXPECT_EQ(loraRegionEffective(l), codeOf("KR"));
}

// #2019: armed (PRELAUNCH), the fix never moves a rocket from one region to
// another; the run is kept and latches once the rocket is back in READY.
TEST(LoraRegionLatch, ArmedTheFixNeverMovesTheRocketToAnotherRegion)
{
    LoraRegionLatch l;
    loraRegionLatchBoot(l, codeOf("EU"), LORA_REGION_NONE);
    const uint8_t uk = codeOf("UK");
    EXPECT_FALSE(loraRegionLatchOnFix(l, uk, 0, false, /*armed=*/true));
    EXPECT_FALSE(loraRegionLatchOnFix(l, uk, 30000, false, true));
    EXPECT_FALSE(loraRegionLatchOnFix(l, uk, 60000, false, true));
    EXPECT_TRUE(l.armed_hold);
    EXPECT_EQ(loraRegionEffective(l), codeOf("EU"));
    // Nor to none (a fix outside the table).
    LoraRegionLatch n;
    loraRegionLatchBoot(n, codeOf("EU"), LORA_REGION_NONE);
    for (uint32_t t = 0; t <= 60000; t += 30000)
        EXPECT_FALSE(loraRegionLatchOnFix(n, LORA_REGION_NONE, t, false, true));
    EXPECT_EQ(loraRegionEffective(n), codeOf("EU"));
    // Back in READY: the next fix of the run latches.
    EXPECT_TRUE(loraRegionLatchOnFix(l, uk, 61000, false, /*armed=*/false));
    EXPECT_EQ(loraRegionEffective(l), uk);
    EXPECT_FALSE(l.armed_hold);
}

TEST(LoraRegionLatch, ArmedTheFixStillGivesARocketWithNoRegionItsFirst)
{
    LoraRegionLatch l;
    loraRegionLatchBoot(l, LORA_REGION_NONE, LORA_REGION_NONE);
    const uint8_t us = codeOf("US");
    loraRegionLatchOnFix(l, us, 0, false, true);
    loraRegionLatchOnFix(l, us, 30000, false, true);
    EXPECT_TRUE(loraRegionLatchOnFix(l, us, 60000, false, true));
    EXPECT_EQ(loraRegionEffective(l), us);
    // And the region it already has is no move.
    LoraRegionLatch s;
    loraRegionLatchBoot(s, us, LORA_REGION_NONE);
    loraRegionLatchOnFix(s, us, 0, false, true);
    loraRegionLatchOnFix(s, us, 30000, false, true);
    EXPECT_TRUE(loraRegionLatchOnFix(s, us, 60000, false, true));
    LoraRegionSource src;
    EXPECT_EQ(loraRegionEffective(s, &src), us);
    EXPECT_EQ(src, LoraRegionSource::Fix);
}

TEST(LoraRegionLatch, ArmedThePhoneNeverMovesTheRocketToAnotherRegion)
{
    LoraRegionLatch l;
    loraRegionLatchBoot(l, codeOf("AU"), LORA_REGION_NONE);
    loraRegionLatchSetPhone(l, codeOf("NZ"), false, /*armed=*/true);
    EXPECT_EQ(loraRegionEffective(l), codeOf("AU"));
    // A rocket with no region takes the phone's as its first.
    LoraRegionLatch n;
    loraRegionLatchBoot(n, LORA_REGION_NONE, LORA_REGION_NONE);
    loraRegionLatchSetPhone(n, codeOf("NZ"), false, true);
    EXPECT_EQ(loraRegionEffective(n), codeOf("NZ"));
    // On the ground it moves as before.
    loraRegionLatchSetPhone(l, codeOf("NZ"), false, false);
    EXPECT_EQ(loraRegionEffective(l), codeOf("NZ"));
}

// #2020: a run of fixes that began before launch must not latch after landing:
// at sea or in a country outside the table it set "no region" and turned the
// transmitter off just when the rocket had to be found.
TEST(LoraRegionLatch, AfterTheFlightTheRegionStaysTheOneItFlewWith)
{
    LoraRegionLatch l;
    loraRegionLatchBoot(l, codeOf("US"), LORA_REGION_NONE);
    loraRegionLatchOnFix(l, LORA_REGION_NONE, 0, false);        // on the pad, by the sea
    loraRegionLatchOnFix(l, LORA_REGION_NONE, 20000, false);
    loraRegionLatchMarkFlown(l);                                 // launched at 30 s
    for (uint32_t t = 40000; t <= 400000; t += 10000)            // landed in the water
        EXPECT_FALSE(loraRegionLatchOnFix(l, LORA_REGION_NONE, t, false));
    EXPECT_EQ(loraRegionEffective(l), codeOf("US"));
    loraRegionLatchSetPhone(l, codeOf("CA"), false);
    EXPECT_EQ(loraRegionEffective(l), codeOf("US"));
    // The user's own pick still applies on the ground.
    EXPECT_TRUE(loraRegionLatchSetOverride(l, codeOf("CA"), false));
    EXPECT_EQ(loraRegionEffective(l), codeOf("CA"));
}

TEST(LoraRegionLatch, OverrideBeatsEverythingUntilAutomatic)
{
    LoraRegionLatch l;
    loraRegionLatchBoot(l, codeOf("US"), codeOf("CA"));
    EXPECT_EQ(loraRegionEffective(l), codeOf("CA"));
    EXPECT_FALSE(loraRegionLatchSetOverride(l, 200, false));   // unknown code refused
    EXPECT_EQ(loraRegionEffective(l), codeOf("CA"));
    EXPECT_TRUE(loraRegionLatchSetOverride(l, LORA_REGION_NONE, false));   // Automatic
    EXPECT_EQ(loraRegionEffective(l), codeOf("US"));

    LoraRegionLatch u;
    loraRegionLatchBoot(u, 99, 77);                            // garbage in NVS
    EXPECT_EQ(loraRegionEffective(u), LORA_REGION_NONE);
}

// ---------------------------------------------------------------------------
// Hourly airtime
// ---------------------------------------------------------------------------

TEST(LoraAirtime, NoLimitAlwaysAllows)
{
    LoraAirtimeMeter m;
    loraAirtimeConfigure(m, 0);
    uint32_t gap = 99;
    for (uint32_t t = 0; t < 7200000; t += 500)
    {
        EXPECT_TRUE(loraAirtimeAllow(m, t, 102, false, 0, &gap));
        loraAirtimeRecord(m, t, 102);
    }
    EXPECT_EQ(gap, 0u);
}

TEST(LoraAirtime, TenPercentPadPacingKeepsTheFlightReserve)
{
    // EU at SF8/BW250: 94.8 ms per frame on average, 2 Hz in flight -> 190 ms/s.
    LoraAirtimeMeter m;
    loraAirtimeConfigure(m, 100);
    EXPECT_EQ(m.budget_ms, 360000u);
    const uint32_t reserve = loraAirtimeFlightReserveMs(m.budget_ms, 190);
    EXPECT_EQ(reserve, 57000u);

    // An hour on the pad, sending whenever the meter and the gap allow.
    uint32_t last = 0, sent_ms = 0;
    bool first = true;
    for (uint32_t t = 0; t < 3600000; t += 100)
    {
        uint32_t gap = 0;
        if (loraAirtimeAllow(m, t, 95, false, reserve, &gap) && (first || t - last >= gap))
        {
            loraAirtimeRecord(m, t, 95);
            sent_ms += 95;
            last = t;
            first = false;
        }
    }
    EXPECT_LE(sent_ms, 360000u - reserve);
    EXPECT_GT(sent_ms, 270000u);                 // the pad still gets most of its share (~0.85 Hz)
    // Then a five-minute flight at 2 Hz fits in what is left.
    uint32_t flight_ok = 0;
    for (uint32_t t = 3600000; t < 3600000 + 300000; t += 500)
    {
        if (loraAirtimeAllow(m, t, 95, true, reserve))
        {
            loraAirtimeRecord(m, t, 95);
            flight_ok++;
        }
    }
    EXPECT_EQ(flight_ok, 600u);
    EXPECT_LE(loraAirtimeUsedMs(m, 3900000), 360000u + 95u);
}

// User decision 2026-12-10: the rocket never sends slower in flight. Israel
// (1 %, BW125: 378 ms of airtime a second at 2 Hz) spends its whole hour in
// about 95 s; every frame still goes, and the meter still counts them.
TEST(LoraAirtime, RocketNeverHoldsAFrameInFlight)
{
    LoraAirtimeMeter m;
    loraAirtimeConfigure(m, 10);                 // 1%: 36 s per hour
    const uint32_t reserve = loraAirtimeFlightReserveMs(m.budget_ms, 378);
    EXPECT_EQ(reserve, 27000u);                  // capped at three quarters of the budget
    uint32_t sent = 0;
    for (uint32_t t = 0; t < 600000; t += 500)   // a ten-minute flight
    {
        uint32_t gap = 99;
        ASSERT_TRUE(loraTelemetryAirtimeAllow(m, t, 203, /*in_flight=*/true, /*landed=*/false, /*pad_full=*/false, reserve, &gap));
        EXPECT_EQ(gap, 0u);
        loraAirtimeRecord(m, t, 203);
        sent++;
    }
    EXPECT_EQ(sent, 1200u);
    EXPECT_GT(loraAirtimeUsedMs(m, 600000), m.budget_ms);   // above the hour's budget, and counted

    // Before a flight (READY, not landed) a spent hour holds every frame.
    uint32_t gap = 0;
    EXPECT_FALSE(loraTelemetryAirtimeAllow(m, 600500, 203, false, false, false, reserve, &gap));
    // Landed (user decision 2026-12-10): the hour is spent, but a frame still
    // goes every 10 s, so the rocket stays findable.
    EXPECT_TRUE(loraTelemetryAirtimeAllow(m, 600500, 203, false, /*landed=*/true, false, reserve, &gap));
    EXPECT_EQ(gap, LORA_LANDED_MAX_GAP_MS);
}

// Landed with the hour's budget left: the pad's spacing, or 10 s if that is
// longer (Israel's pad spacing is 81 s at BW125; the EU's is 1.2 s).
TEST(LoraAirtime, LandedNeverWaitsMoreThanTenSeconds)
{
    LoraAirtimeMeter il, eu;
    loraAirtimeConfigure(il, 10);                // 1%
    loraAirtimeConfigure(eu, 100);               // 10%
    uint32_t gap = 0;
    EXPECT_TRUE(loraTelemetryAirtimeAllow(il, 1000, 203, false, true, false,
                                          loraAirtimeFlightReserveMs(il.budget_ms, 378), &gap));
    EXPECT_EQ(gap, LORA_LANDED_MAX_GAP_MS);
    EXPECT_TRUE(loraTelemetryAirtimeAllow(eu, 1000, 102, false, true, false,
                                          loraAirtimeFlightReserveMs(eu.budget_ms, 190), &gap));
    EXPECT_EQ(gap, 1211u);

    // Ten landed minutes in Israel after a flight that spent the hour: one
    // frame every 10 s, never a longer silence.
    const uint32_t reserve = loraAirtimeFlightReserveMs(il.budget_ms, 378);
    for (uint32_t t = 0; t < 120000; t += 500) loraAirtimeRecord(il, t, 203);   // the flight
    uint32_t last = 0, sent = 0, longest = 0;
    bool first = true;
    for (uint32_t t = 120000; t < 720000; t += 500)
    {
        if (loraTelemetryAirtimeAllow(il, t, 203, false, true, false, reserve, &gap) &&
            (first || t - last >= gap))
        {
            if (!first && t - last > longest) longest = t - last;
            loraAirtimeRecord(il, t, 203);
            last = t;
            sent++;
            first = false;
        }
    }
    EXPECT_EQ(sent, 60u);
    EXPECT_EQ(longest, LORA_LANDED_MAX_GAP_MS);
}

// The user's pad override (cmd 87): every frame on the pad, the hourly limit
// not applied there. Automatic on the same meter holds frames.
TEST(LoraAirtime, PadFullRateSendsEveryFrame)
{
    LoraAirtimeMeter full, autom;
    loraAirtimeConfigure(full, 100);             // 10%: 360 s per hour
    loraAirtimeConfigure(autom, 100);
    const uint32_t reserve = loraAirtimeFlightReserveMs(full.budget_ms, 190);
    uint32_t sent_full = 0, sent_auto = 0, last_auto = 0;
    bool first_auto = true;
    for (uint32_t t = 0; t < 3600000; t += 500)  // an hour on the pad at 2 Hz
    {
        uint32_t gap = 99;
        ASSERT_TRUE(loraTelemetryAirtimeAllow(full, t, 102, false, false, /*pad_full=*/true, reserve, &gap));
        EXPECT_EQ(gap, 0u);
        loraAirtimeRecord(full, t, 102);
        sent_full++;
        if (loraTelemetryAirtimeAllow(autom, t, 102, false, false, false, reserve, &gap) &&
            (first_auto || t - last_auto >= gap))
        {
            loraAirtimeRecord(autom, t, 102);
            sent_auto++;
            last_auto = t;
            first_auto = false;
        }
    }
    EXPECT_EQ(sent_full, 7200u);
    EXPECT_GT(loraAirtimeUsedMs(full, 3599999), full.budget_ms);
    EXPECT_LE(loraAirtimeUsedMs(autom, 3599999), autom.budget_ms - reserve);
    EXPECT_LT(sent_auto, 3000u);                 // about one frame every 1.2 s
}

TEST(LoraAirtime, NeverMoreThanTheBudgetInAnyHour)
{
    LoraAirtimeMeter m;
    loraAirtimeConfigure(m, 10);                 // 1%: 36 s per hour
    std::vector<std::pair<uint32_t, uint32_t>> sends;
    for (uint32_t t = 0; t < 3 * 3600000u; t += 250)
    {
        if (loraAirtimeAllow(m, t, 190, true, 0))
        {
            loraAirtimeRecord(m, t, 190);
            sends.push_back({t, 190});
        }
    }
    // Slide an exact one-hour window over every send.
    size_t j = 0;
    uint64_t in_window = 0;
    for (size_t i = 0; i < sends.size(); i++)
    {
        in_window += sends[i].second;
        while (sends[i].first - sends[j].first >= 3600000u) { in_window -= sends[j].second; j++; }
        EXPECT_LE(in_window, 36000u) << "at " << sends[i].first;
    }
    EXPECT_GT(sends.size(), 2 * 180u);           // and it does send again each hour
}

TEST(LoraAirtime, ReserveNeverTakesTheWholeBudget)
{
    EXPECT_EQ(loraAirtimeFlightReserveMs(36000, 190), 27000u);   // 1%: three quarters
    EXPECT_EQ(loraAirtimeFlightReserveMs(360000, 190), 57000u);
}

// ---------------------------------------------------------------------------
// The region's hop table and rendezvous
// ---------------------------------------------------------------------------

TEST_F(ActiveRegion, NoRegionKeepsTheUsTable)
{
    EXPECT_EQ(loraChannelCount(250.0f), 69);
    EXPECT_EQ(loraChannelCount(125.0f), 139);
    EXPECT_EQ(loraChannelCount(500.0f), 35);
    EXPECT_FLOAT_EQ(loraRendezvousMHz(), 915.0f);
    EXPECT_FLOAT_EQ(loraRendezvousBwKHz(), 250.0f);
    EXPECT_EQ(loraRendezvousTxDbm(), 12);
}

TEST_F(ActiveRegion, HopTablesByRegion)
{
    loraSetActiveRegion(codeOf("US"));
    EXPECT_EQ(loraChannelCount(250.0f), 69);
    EXPECT_GT(loraHopDwellForLink(8, 250.0f, SIZE_OF_LORA_BUDGET, 5), 0);
    EXPECT_FLOAT_EQ(loraRendezvousMHz(), 922.5f);
    EXPECT_EQ(loraRendezvousTxDbm(), -4);

    loraSetActiveRegion(codeOf("BR"));                       // 902-907.5 + 915-928
    EXPECT_EQ(loraChannelCount(250.0f), 50);
    EXPECT_FLOAT_EQ(loraChannelMHz(250.0f, 0), 902.125f);
    EXPECT_FLOAT_EQ(loraChannelMHz(250.0f, 14), 907.375f);     // 15 below 907.5 MHz
    EXPECT_FLOAT_EQ(loraChannelMHz(250.0f, 15), 915.125f);     // 35 above 915 MHz
    EXPECT_FLOAT_EQ(loraChannelMHz(250.0f, 49), 927.875f);
    EXPECT_EQ(loraChannelMHz(250.0f, 50), 0.0f);
    EXPECT_EQ(loraFhssMinChannels(250.0f), 35);
    EXPECT_GT(loraHopDwellForLink(8, 250.0f, SIZE_OF_LORA_BUDGET, 5), 0);

    loraSetActiveRegion(codeOf("AR"));                       // 915-928, 50+ at BW <= 250
    EXPECT_EQ(loraChannelCount(250.0f), 35);
    EXPECT_EQ(loraFhssMinChannels(250.0f), 50);
    EXPECT_EQ(loraHopDwellForLink(8, 250.0f, SIZE_OF_LORA_BUDGET, 5), 0);   // 35 < 50: no hopping
    EXPECT_EQ(loraChannelCount(125.0f), 69);
    EXPECT_GT(loraHopDwellForLink(8, 125.0f, SIZE_OF_LORA_BUDGET, 5), 0);
    EXPECT_EQ(loraFhssMinChannels(500.0f), 25);

    loraSetActiveRegion(codeOf("TW"));                       // 920-925, 10+ channels
    EXPECT_EQ(loraChannelCount(250.0f), 13);
    EXPECT_GT(loraHopDwellForLink(8, 250.0f, SIZE_OF_LORA_BUDGET, 5), 0);
    EXPECT_EQ(loraChannelCount(500.0f), 7);
    EXPECT_EQ(loraHopDwellForLink(7, 500.0f, SIZE_OF_LORA_BUDGET, 5), 0);   // 7 < 10: no hopping

    loraSetActiveRegion(codeOf("HK"));
    EXPECT_FLOAT_EQ(loraRendezvousMHz(), 919.75f);
    EXPECT_EQ(loraChannelCount(250.0f), 13);

    loraSetActiveRegion(codeOf("AU"));                       // fixed-channel region
    EXPECT_EQ(loraChannelCount(250.0f), 0);
    EXPECT_EQ(loraHopDwellForLink(8, 250.0f, SIZE_OF_LORA_BUDGET, 5), 0);
    EXPECT_EQ(loraRendezvousTxDbm(), 22);

    loraSetActiveRegion(codeOf("IL"));
    EXPECT_FLOAT_EQ(loraRendezvousMHz(), 916.0f);
    EXPECT_FLOAT_EQ(loraRendezvousBwKHz(), 125.0f);
    EXPECT_TRUE(loraIsRendezvousPreset(916.0f, 8, 125.0f, 5));
    EXPECT_FALSE(loraIsRendezvousPreset(915.0f, 8, 250.0f, 5));

    loraSetActiveRegion(200);                                // unknown: no region
    EXPECT_EQ(g_lora_active_region, LORA_REGION_NONE);
}

// #2023: a channel's airtime in any window stays inside the budget in every
// hop region, counting every visit the window can hold at the fewest channels
// the skip mask may leave. (The old bound held only the US table, where a full
// cycle outlasts the window.)
TEST_F(ActiveRegion, HopAirtimePerWindowFitsEveryRegion)
{
    for (uint8_t i = 0; i < LORA_REGION_COUNT; i++)
    {
        const LoraRegionProfile& p = kLoraRegionProfiles[i];
        if (p.n_hop_bands == 0) continue;
        loraSetActiveRegion(p.code);
        for (float bw : {125.0f, 250.0f, 500.0f})
        {
            for (uint8_t sf = 6; sf <= 12; sf++)
            {
                const uint8_t d = loraHopDwellForLink(sf, bw, SIZE_OF_LORA_BUDGET, 5);
                if (d == 0) continue;
                const uint32_t toa = loraTimeOnAirMs(SIZE_OF_LORA_BUDGET, sf, bw, 5,
                                                     LORA_TELEM_PREAMBLE_SYMS);
                const uint32_t visits = loraHopVisitsPerWindow(loraFhssMinChannels(bw), d, bw);
                EXPECT_LE(visits * d * toa, LORA_HOP_DWELL_BUDGET_MS)
                    << p.id << " SF" << (int)sf << "/BW" << bw;
            }
        }
    }
}

TEST_F(ActiveRegion, HopRefusedWhereTheWindowHoldsTooManyVisits)
{
    // A window of W over a cycle of n x 500 ms holds ceil(W / cycle) visits.
    EXPECT_EQ(loraHopVisitsPerWindow(50, 1, 250.0f), 1u);    // 25 s cycle, 10 s window
    EXPECT_EQ(loraHopVisitsPerWindow(20, 1, 250.0f), 1u);    // 10 s: exactly one
    EXPECT_EQ(loraHopVisitsPerWindow(10, 1, 250.0f), 2u);    // 5 s
    EXPECT_EQ(loraHopVisitsPerWindow(35, 1, 125.0f), 2u);    // 17.5 s, 20 s window
    EXPECT_EQ(loraHopVisitsPerWindow(10, 1, 125.0f), 4u);

    loraSetActiveRegion(codeOf("TW"));                       // 13 channels, 10 at the floor
    EXPECT_GT(loraHopDwellForLink(8, 250.0f, SIZE_OF_LORA_BUDGET, 5), 0);    // 2 x 102 ms
    EXPECT_GT(loraHopDwellForLink(9, 250.0f, SIZE_OF_LORA_BUDGET, 5), 0);    // 2 x 183 ms
    EXPECT_EQ(loraHopDwellForLink(10, 250.0f, SIZE_OF_LORA_BUDGET, 5), 0);   // 2 x 386 ms
    EXPECT_EQ(loraHopDwellForLink(8, 125.0f, SIZE_OF_LORA_BUDGET, 5), 0);    // 4 x 203 ms
    loraSetActiveRegion(codeOf("HK"));
    EXPECT_GT(loraHopDwellForLink(8, 250.0f, SIZE_OF_LORA_BUDGET, 5), 0);
    EXPECT_EQ(loraHopDwellForLink(10, 250.0f, SIZE_OF_LORA_BUDGET, 5), 0);

    loraSetActiveRegion(codeOf("BR"));                       // BW125: 35 at the floor
    EXPECT_GT(loraHopDwellForLink(7, 125.0f, SIZE_OF_LORA_BUDGET, 5), 0);    // 2 x 112 ms
    EXPECT_EQ(loraHopDwellForLink(8, 125.0f, SIZE_OF_LORA_BUDGET, 5), 0);    // 2 x 203 ms
    EXPECT_GT(loraHopDwellForLink(8, 250.0f, SIZE_OF_LORA_BUDGET, 5), 0);    // its default

    // Where a cycle outlasts the window nothing changes: the long-range rung.
    loraSetActiveRegion(codeOf("US"));
    EXPECT_GT(loraHopDwellForLink(10, 250.0f, SIZE_OF_LORA_BUDGET, 5), 0);
    EXPECT_GT(loraHopDwellForLink(9, 125.0f, SIZE_OF_LORA_BUDGET, 5), 0);
}

// ---------------------------------------------------------------------------
// The SLOW frame's region byte (v7), and the frame's length (v8)
// ---------------------------------------------------------------------------

TEST(LoraRegionWire, SlowFrameCarriesTheRegion)
{
    EXPECT_EQ(SIZE_OF_LORA_SLOW, 27u);
    EXPECT_EQ(SIZE_OF_LORA_SLOW_V7, 24u);
    EXPECT_EQ(SIZE_OF_LORA_SLOW_V6, 23u);
    EXPECT_EQ(SIZE_OF_LORA_SLOW_V5, 22u);
    EXPECT_EQ(offsetof(LoRaSlowData, region), 23u);
    EXPECT_TRUE(loraTelemetryLenOk(8, LORA_FRAME_SLOW, 27));
    EXPECT_TRUE(loraTelemetryLenOk(7, LORA_FRAME_SLOW, 24));
    EXPECT_TRUE(loraTelemetryLenOk(6, LORA_FRAME_SLOW, 23));
    EXPECT_TRUE(loraTelemetryLenOk(5, LORA_FRAME_SLOW, 22));
    EXPECT_FALSE(loraTelemetryLenOk(7, LORA_FRAME_SLOW, 23));
    EXPECT_FALSE(loraTelemetryLenOk(6, LORA_FRAME_SLOW, 24));
    EXPECT_TRUE(loraTelemetryLenOk(7, LORA_FRAME_FAST, 55));
    EXPECT_FALSE(loraTelemetryLenOk(9, LORA_FRAME_FAST, 55));
    // A name beacon never lands on any telemetry length.
    for (size_t len = 3; len < 64; len++)
    {
        const size_t padded = len + loraBeaconPadBytes(len);
        EXPECT_NE(padded, SIZE_OF_LORA_FAST);
        EXPECT_NE(padded, SIZE_OF_LORA_SLOW);
        EXPECT_NE(padded, SIZE_OF_LORA_SLOW_V7);
        EXPECT_NE(padded, SIZE_OF_LORA_SLOW_V6);
        EXPECT_NE(padded, SIZE_OF_LORA_SLOW_V5);
    }
    // 23 -> 24 bytes costs no airtime at SF8/BW250 (same symbol count).
    EXPECT_EQ(loraTimeOnAirMs(24, 8, 250.0f, 5, LORA_TELEM_PREAMBLE_SYMS),
              loraTimeOnAirMs(23, 8, 250.0f, 5, LORA_TELEM_PREAMBLE_SYMS));
    // v8's 27 (#2210: the pyro byte and the flight ID) takes one more block of
    // five symbols there, 61 -> 66 ms once in six frames, and nothing at
    // SF10/BW250, where the low data rate mode packs fewer bits to a symbol.
    EXPECT_EQ(loraTimeOnAirMs(24, 8, 250.0f, 5, LORA_TELEM_PREAMBLE_SYMS), 61u);
    EXPECT_EQ(loraTimeOnAirMs(SIZE_OF_LORA_SLOW, 8, 250.0f, 5, LORA_TELEM_PREAMBLE_SYMS), 66u);
    EXPECT_EQ(loraTimeOnAirMs(24, 10, 250.0f, 5, LORA_TELEM_PREAMBLE_SYMS), 243u);
    EXPECT_EQ(loraTimeOnAirMs(SIZE_OF_LORA_SLOW, 10, 250.0f, 5, LORA_TELEM_PREAMBLE_SYMS), 243u);
}

// What the latch counts as a fix: 3D (or GNSS + dead reckoning), five
// satellites, an accuracy reported and within 50 m, and a real position.
TEST(LoraRegionFix, OnlyAGoodFixCounts) {
    EXPECT_TRUE(loraRegionFixIsGood(3, 9, 2.5f, 39.08, -76.98));
    EXPECT_TRUE(loraRegionFixIsGood(4, 5, 50.0f, -33.9, 151.2));
    EXPECT_FALSE(loraRegionFixIsGood(2, 9, 2.5f, 39.08, -76.98));    // 2D
    EXPECT_FALSE(loraRegionFixIsGood(5, 9, 2.5f, 39.08, -76.98));    // time only
    EXPECT_FALSE(loraRegionFixIsGood(3, 4, 2.5f, 39.08, -76.98));    // four satellites
    EXPECT_FALSE(loraRegionFixIsGood(3, 9, 50.5f, 39.08, -76.98));   // too coarse
    EXPECT_FALSE(loraRegionFixIsGood(3, 9, 0.0f, 39.08, -76.98));    // no accuracy reported
    EXPECT_FALSE(loraRegionFixIsGood(3, 9, NAN, 39.08, -76.98));
    EXPECT_FALSE(loraRegionFixIsGood(3, 9, 2.5f, NAN, -76.98));
    EXPECT_FALSE(loraRegionFixIsGood(3, 9, 2.5f, 91.0, 0.5));
    EXPECT_FALSE(loraRegionFixIsGood(3, 9, 2.5f, 10.0, 180.5));
    EXPECT_FALSE(loraRegionFixIsGood(3, 9, 2.5f, 0.0, 0.0));         // null island
}

// The base station's sweep list: the eight rendezvous channels the regions use,
// once each, then the channel a rocket from before regions is on.
TEST(LoraRendezvousPresets, EightRegionChannelsAndTheOldOne) {
    LoraRendezvousPreset ps[LORA_RENDEZVOUS_PRESETS_MAX];
    const uint8_t n = loraRendezvousPresets(ps, LORA_RENDEZVOUS_PRESETS_MAX);
    ASSERT_EQ(n, 9u);
    std::set<std::pair<int, int>> got;
    for (uint8_t i = 0; i < n; i++)
        got.insert({(int)lround(ps[i].mhz * 1000.0), (int)lround(ps[i].bw_khz)});
    const std::set<std::pair<int, int>> want = {
        {922500, 250}, {919750, 250}, {916000, 125}, {869525, 250},
        {868950, 250}, {868300, 250}, {866500, 125}, {912600, 500}, {915000, 250}};
    EXPECT_EQ(got, want);
    EXPECT_FLOAT_EQ(ps[n - 1].mhz, 915.0f);   // the no-region channel last
    // A short buffer is never overrun.
    LoraRendezvousPreset two[2];
    EXPECT_EQ(loraRendezvousPresets(two, 2), 2u);
}

// Japan's longest single send is 200 ms and Korea's 4 s: at SF8/BW250 the 55 B
// frame (~102 ms) fits both; SF10/BW125 (~600 ms) fits Korea only.
TEST(LoraRegionSendTime, JapanAndKoreaCapASingleSend) {
    const LoraRegionProfile* jp = loraRegionProfile(16);
    const LoraRegionProfile* kr = loraRegionProfile(17);
    const LoraRegionProfile* us = loraRegionProfile(1);
    ASSERT_NE(jp, nullptr); ASSERT_NE(kr, nullptr); ASSERT_NE(us, nullptr);
    const uint32_t fast_sf8  = loraTimeOnAirMs(SIZE_OF_LORA_FAST, 8, 250.0f, 5, 12);
    const uint32_t fast_sf10 = loraTimeOnAirMs(SIZE_OF_LORA_FAST, 10, 125.0f, 5, 12);
    EXPECT_TRUE(loraRegionSendTimeOk(jp, fast_sf8));
    EXPECT_FALSE(loraRegionSendTimeOk(jp, fast_sf10));
    EXPECT_TRUE(loraRegionSendTimeOk(kr, fast_sf10));
    EXPECT_TRUE(loraRegionSendTimeOk(us, 5000));          // no cap
    EXPECT_FALSE(loraRegionSendTimeOk(nullptr, 1));       // no region: nothing
    EXPECT_EQ(jp->lbt_threshold_dbm, -80);
    EXPECT_EQ(kr->lbt_threshold_dbm, -65);
    EXPECT_EQ(us->lbt_threshold_dbm, 0);
}

// The pad's frame gap the base station allows for before it calls a rocket
// lost: none without a limit, about a second at 10 %, about 40 s at 1 %.
TEST(LoraRegionPadGap, TenPercentAndOnePercent) {
    const uint32_t fast = loraTimeOnAirMs(SIZE_OF_LORA_FAST, 8, 250.0f, 5, 12);
    const uint32_t slow = loraTimeOnAirMs(SIZE_OF_LORA_SLOW, 8, 250.0f, 5, 12);
    LoraRegionProfile p = *loraRegionProfile(1);   // US: no limit
    EXPECT_EQ(loraRegionPadGapMs(&p, fast, slow, 2), 0u);
    p.duty_permille = 100;                         // 10 %
    const uint32_t g10 = loraRegionPadGapMs(&p, fast, slow, 2);
    EXPECT_GT(g10, 500u);  EXPECT_LT(g10, 3000u);
    p.duty_permille = 10;                          // 1 %
    const uint32_t g1 = loraRegionPadGapMs(&p, fast, slow, 2);
    EXPECT_GT(g1, 20000u); EXPECT_LT(g1, 80000u);
    // It matches the meter's own pacing for the same frame and reserve.
    LoraAirtimeMeter m; loraAirtimeConfigure(m, 10);
    uint32_t gap = 0;
    const uint32_t per_s = (5u * fast + slow) * 2u / 6u;
    (void)loraAirtimeAllow(m, 1000, fast, false, loraAirtimeFlightReserveMs(m.budget_ms, per_s), &gap);
    EXPECT_EQ(g1, gap);
    EXPECT_EQ(loraRegionPadGapMs(nullptr, fast, slow, 2), 0u);
}

// ---------------------------------------------------------------------------
// #2027: the channel a base station sends on while following hopping rockets
// is checked against the region's hop bands.  Every channel of every hop
// region's table must pass, at every bandwidth the region allows, or the
// check would drop the base station's own uplinks.
// ---------------------------------------------------------------------------

TEST_F(ActiveRegion, EveryHopChannelIsInsideItsRegionsHopBands)
{
    int checked = 0;
    for (uint8_t i = 0; i < LORA_REGION_COUNT; i++)
    {
        const LoraRegionProfile& p = kLoraRegionProfiles[i];
        if (p.n_hop_bands == 0) continue;
        loraSetActiveRegion(p.code);
        for (float bw : {125.0f, 250.0f, 500.0f})
        {
            if (bw > (float)p.max_bw_khz + 0.5f) continue;
            const uint8_t n = loraChannelCount(bw);
            for (uint8_t ch = 0; ch < n; ch++)
            {
                const float f = loraChannelMHz(bw, ch);
                EXPECT_TRUE(loraRegionHopChannelInside(&p, f, bw))
                    << p.id << " BW" << bw << " ch " << (int)ch << " " << f;
                checked++;
            }
        }
    }
    EXPECT_GT(checked, 100);
}

// While hopping, the base station also sends on its region's rendezvous (a
// rocket parked there); at the hop bandwidth that must pass the check too.
TEST(LoraRegionHop, TheRendezvousPassesAtEveryHopBandwidth)
{
    for (uint8_t i = 0; i < LORA_REGION_COUNT; i++)
    {
        const LoraRegionProfile& p = kLoraRegionProfiles[i];
        if (p.n_hop_bands == 0) continue;
        for (float bw : {125.0f, 250.0f, 500.0f})
        {
            if (bw > (float)p.max_bw_khz + 0.5f) continue;
            EXPECT_TRUE(loraRegionChannelAllowed(&p, p.rendezvous_mhz, bw) ||
                        loraRegionHopChannelInside(&p, p.rendezvous_mhz, bw))
                << p.id << " BW" << bw;
        }
    }
}

TEST(LoraRegionHop, AChannelOutsideTheHopBandsFails)
{
    const LoraRegionProfile* us = prof("US");
    ASSERT_NE(us, nullptr);
    EXPECT_FALSE(loraRegionHopChannelInside(us, 868.1f, 125.0f));
    EXPECT_FALSE(loraRegionHopChannelInside(us, 902.0f, 250.0f));    // half of it below 902
    EXPECT_FALSE(loraRegionHopChannelInside(nullptr, 915.0f, 250.0f));
    EXPECT_FALSE(loraRegionHopChannelInside(prof("EU"), 868.1f, 125.0f));   // no hop bands
}

// ---------------------------------------------------------------------------
// #2033: the base station's heartbeats under an hourly airtime limit.
// ---------------------------------------------------------------------------

TEST(LoraHeartbeat, NoLimitKeepsTwoAttemptsEveryTenSeconds)
{
    EXPECT_EQ(loraHeartbeatIntervalMs(0, 70), LORA_HEARTBEAT_INTERVAL_MS);
    EXPECT_EQ(loraHeartbeatAttempts(0), 2u);
    EXPECT_EQ(loraHeartbeatReserveMs(0), 0u);
}

TEST(LoraHeartbeat, UnderALimitHeartbeatsFitHalfTheHour)
{
    const uint32_t one_pct = 10u * 3600u;   // 36 000 ms an hour
    EXPECT_EQ(loraHeartbeatAttempts(one_pct), 1u);
    EXPECT_EQ(loraHeartbeatReserveMs(one_pct), one_pct / 2u);
    EXPECT_EQ(loraHeartbeatIntervalMs(one_pct, 50), 10000u);   // 50 ms: 18 s/h at 10 s
    EXPECT_EQ(loraHeartbeatIntervalMs(one_pct, 60), 12000u);
    EXPECT_EQ(loraHeartbeatIntervalMs(one_pct, 70), 14000u);
    // Never past the rocket's 15 s quiet trigger: the meter's reserve then
    // keeps them inside half the hour.
    EXPECT_EQ(loraHeartbeatIntervalMs(one_pct, 250), LORA_HEARTBEAT_MAX_INTERVAL_MS);
    EXPECT_LT(LORA_HEARTBEAT_MAX_INTERVAL_MS, 15000u);
}

TEST(LoraHeartbeat, EveryLimitedRegionAtItsRendezvousFitsUnlessCapped)
{
    for (uint8_t i = 0; i < LORA_REGION_COUNT; i++)
    {
        const LoraRegionProfile& p = kLoraRegionProfiles[i];
        if (p.duty_permille == 0) continue;
        const uint32_t budget = (uint32_t)p.duty_permille * 3600u;
        for (uint8_t sf : {7, 8, 9})
        {
            const uint32_t toa = loraTimeOnAirMs(6, sf, p.rendezvous_bw_khz, 5, LORA_TELEM_PREAMBLE_SYMS);
            const uint32_t iv  = loraHeartbeatIntervalMs(budget, toa);
            EXPECT_GE(iv, LORA_HEARTBEAT_INTERVAL_MS) << p.id;
            EXPECT_LE(iv, LORA_HEARTBEAT_MAX_INTERVAL_MS) << p.id;
            const uint64_t per_hour = 3600000ull / iv * loraHeartbeatAttempts(budget) * toa;
            if (iv < LORA_HEARTBEAT_MAX_INTERVAL_MS)
                EXPECT_LE(per_hour, budget / 2u) << p.id << " SF" << (int)sf;
        }
    }
}

TEST(LoraHeartbeat, AHeartbeatNeverTakesTheCommandsHalf)
{
    LoraAirtimeMeter m;
    loraAirtimeConfigure(m, 10);   // 1 %: 36 000 ms
    const uint32_t reserve = loraHeartbeatReserveMs(m.budget_ms);
    loraAirtimeRecord(m, 1000, m.budget_ms / 2u - 30u);
    EXPECT_FALSE(loraAirtimeAllow(m, 1000, 70, false, reserve));   // a heartbeat: dropped
    EXPECT_TRUE(loraAirtimeAllow(m, 1000, 70, true, 0));           // a command: goes
}
