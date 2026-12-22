// Image calibration on the hop path (LoRaImageCalPolicy.h): one calibration on
// the first hop into a band, none after, and one more only when something else
// has taken the radio out of that band.
//
// The band table is checked against the figures of RadioLib's
// SX126x::calibrateImage(float) as vendored (7.5.0); the hop bands are the
// generated region table's. Nothing here was measured on a board.

#include <gtest/gtest.h>

#include <cstdint>
#include <limits>

#include <LoRaImageCalPolicy.h>

#include "LoraHopSchedule.h"
#include "RocketComputerTypes.h"

using lora_image_cal::Band;
using lora_image_cal::HopAction;
using lora_image_cal::afterRadioLibRetune;
using lora_image_cal::bandOf;
using lora_image_cal::hopAction;

namespace {

// The driver's hop, as hopToFrequencyMHz() runs it. Returns whether it
// calibrated.
bool hop(Band& known, float mhz)
{
    switch (hopAction(known, mhz))
    {
        case HopAction::SetOnly:
            return false;
        case HopAction::CalibrateFirst:
            known = bandOf(mhz);
            return true;
        case HopAction::RadioLibRule:
            known = afterRadioLibRetune(known, mhz);
            return false;
    }
    return false;
}

}  // namespace

TEST(LoRaImageCalPolicy, BandTableIsRadioLibs)
{
    // RadioLib takes the integer part of the frequency, so a band runs to just
    // under the megahertz after its last one.
    EXPECT_EQ(bandOf(901.99f), Band::None);
    EXPECT_EQ(bandOf(902.0f),  Band::Mhz902);
    EXPECT_EQ(bandOf(928.99f), Band::Mhz902);
    EXPECT_EQ(bandOf(929.0f),  Band::None);

    EXPECT_EQ(bandOf(862.99f), Band::None);
    EXPECT_EQ(bandOf(863.0f),  Band::Mhz863);
    EXPECT_EQ(bandOf(870.99f), Band::Mhz863);
    EXPECT_EQ(bandOf(871.0f),  Band::None);

    EXPECT_EQ(bandOf(779.0f),  Band::Mhz779);
    EXPECT_EQ(bandOf(787.99f), Band::Mhz779);
    EXPECT_EQ(bandOf(788.0f),  Band::None);
    EXPECT_EQ(bandOf(470.0f),  Band::Mhz470);
    EXPECT_EQ(bandOf(510.99f), Band::Mhz470);
    EXPECT_EQ(bandOf(511.0f),  Band::None);
    EXPECT_EQ(bandOf(430.0f),  Band::Mhz430);
    EXPECT_EQ(bandOf(440.99f), Band::Mhz430);
    EXPECT_EQ(bandOf(441.0f),  Band::None);

    // Between the two bands the module reaches (850-930 MHz).
    EXPECT_EQ(bandOf(880.0f), Band::None);
}

TEST(LoRaImageCalPolicy, NonsenseFrequencyIsNoBand)
{
    EXPECT_EQ(bandOf(0.0f), Band::None);
    EXPECT_EQ(bandOf(-915.0f), Band::None);
    EXPECT_EQ(bandOf(1.0e12f), Band::None);
    EXPECT_EQ(bandOf(std::numeric_limits<float>::quiet_NaN()), Band::None);
    EXPECT_EQ(bandOf(std::numeric_limits<float>::infinity()), Band::None);
}

// What the skip rests on: no region hops across two calibration bands, and a
// hopping region's session channel is in the band it hops in, so going between
// the two never needs a calibration either.
TEST(LoRaImageCalPolicy, EveryRegionHopsInsideOneCalibrationBand)
{
    EXPECT_EQ(bandOf(LORA_BAND_LO_MHZ), Band::Mhz902);   // no region: the US table
    EXPECT_EQ(bandOf(LORA_BAND_HI_MHZ), Band::Mhz902);

    int hopping = 0;
    for (const auto& p : kLoraRegionProfiles)
    {
        if (p.n_hop_bands == 0) continue;
        hopping++;
        for (uint8_t b = 0; b < p.n_hop_bands; b++)
        {
            EXPECT_EQ(bandOf(p.hop_bands[b].lo_mhz), Band::Mhz902) << p.id << " hop band " << (int)b;
            EXPECT_EQ(bandOf(p.hop_bands[b].hi_mhz), Band::Mhz902) << p.id << " hop band " << (int)b;
        }
        for (uint8_t b = 0; b < p.n_fixed_bands; b++)
        {
            EXPECT_EQ(bandOf(p.fixed_bands[b].lo_mhz), Band::Mhz902) << p.id << " fixed band " << (int)b;
            EXPECT_EQ(bandOf(p.fixed_bands[b].hi_mhz), Band::Mhz902) << p.id << " fixed band " << (int)b;
        }
    }
    EXPECT_GT(hopping, 0);
}

TEST(LoRaImageCalPolicy, FirstHopCalibratesAndTheRestOnlySetTheFrequency)
{
    Band known = Band::None;   // as begin() leaves it
    EXPECT_EQ(hopAction(known, 915.0f), HopAction::CalibrateFirst);
    EXPECT_TRUE(hop(known, 915.0f));
    EXPECT_EQ(known, Band::Mhz902);

    // The jumps RadioLib's rule recalibrated on: 20 MHz or more, either way.
    EXPECT_EQ(hopAction(known, 902.125f), HopAction::SetOnly);
    EXPECT_FALSE(hop(known, 902.125f));
    EXPECT_FALSE(hop(known, 927.625f));
    EXPECT_FALSE(hop(known, 903.0f));
    EXPECT_EQ(known, Band::Mhz902);
}

// The whole schedule, every network: one calibration, however long it hops.
TEST(LoRaImageCalPolicy, AHopSessionCalibratesOnce)
{
    for (float bw : {125.0f, 250.0f, 500.0f})
    {
        const uint8_t n = loraChannelCount(bw);
        ASSERT_GT(n, 0) << "BW " << bw;
        for (int id = 0; id < 256; id++)
        {
            LoraHopOrder o;
            loraHopOrderBuild(&o, (uint8_t)id, n, nullptr);
            Band known = Band::None;
            int calibrations = 0;
            for (uint32_t step = 0; step < 3u * o.n_active; step++)
            {
                const float f = loraChannelMHz(bw, loraHopOrderChannel(&o, step));
                ASSERT_NE(hopAction(known, f), HopAction::RadioLibRule) << "BW " << bw << " id " << id;
                if (hop(known, f)) calibrations++;
            }
            EXPECT_EQ(calibrations, 1) << "BW " << bw << " id " << id;
        }
    }
}

// The base station changes power in place around an uplink (a reconfigure on
// the frequency it is on), and a rendezvous visit in these regions stays in
// 902-928 MHz: neither costs the next hop a calibration.
TEST(LoRaImageCalPolicy, ARadioLibRetuneInsideTheBandKeepsIt)
{
    Band known = Band::Mhz902;
    known = afterRadioLibRetune(known, 915.0f);
    EXPECT_EQ(known, Band::Mhz902);
    known = afterRadioLibRetune(known, 922.5f);    // the rendezvous channel
    EXPECT_EQ(known, Band::Mhz902);
    EXPECT_EQ(hopAction(known, 903.125f), HopAction::SetOnly);

    // A scan of the band itself.
    for (float f = 902.0f; f <= 928.0f; f += 0.5f) known = afterRadioLibRetune(known, f);
    EXPECT_EQ(known, Band::Mhz902);
}

TEST(LoRaImageCalPolicy, NothingKnownStaysUnknownThroughRadioLibRetunes)
{
    // RadioLib may not have calibrated at all (a move of under 20 MHz), so
    // landing in a band proves nothing about it.
    EXPECT_EQ(afterRadioLibRetune(Band::None, 915.0f), Band::None);
    EXPECT_EQ(afterRadioLibRetune(Band::None, 869.525f), Band::None);
}

// The case RadioLib's 20 MHz rule misses: a scan that leaves the band
// recalibrates for where it went, and a restore of under 20 MHz does not
// calibrate back. The next hop does.
TEST(LoRaImageCalPolicy, AScanOutsideTheBandCostsTheNextHopOneCalibration)
{
    Band known = Band::Mhz902;
    for (float f = 850.0f; f <= 930.0f; f += 0.5f) known = afterRadioLibRetune(known, f);
    known = afterRadioLibRetune(known, 915.0f);   // finishScan's restore, 15 MHz from 930
    EXPECT_EQ(known, Band::None);

    EXPECT_TRUE(hop(known, 915.5f));
    EXPECT_EQ(known, Band::Mhz902);
    EXPECT_FALSE(hop(known, 926.0f));
}

TEST(LoRaImageCalPolicy, ARegionMoveForgetsTheBand)
{
    // A reconfigure to another region's channel: RadioLib calibrates for it
    // (the bands are more than 20 MHz apart), and the driver stops vouching
    // for the old band.
    Band known = Band::Mhz902;
    known = afterRadioLibRetune(known, 869.525f);
    EXPECT_EQ(known, Band::None);
    EXPECT_EQ(hopAction(known, 915.0f), HopAction::CalibrateFirst);
}

// The radio board takes HOP_FREQ from its host as sent. A hop across bands
// calibrates for the new one; one outside the table is RadioLib's to judge.
TEST(LoRaImageCalPolicy, AHopOutOfTheKnownBand)
{
    Band known = Band::Mhz902;
    EXPECT_EQ(hopAction(known, 869.525f), HopAction::CalibrateFirst);
    EXPECT_TRUE(hop(known, 869.525f));
    EXPECT_EQ(known, Band::Mhz863);
    EXPECT_FALSE(hop(known, 868.3f));

    EXPECT_EQ(hopAction(known, 880.0f), HopAction::RadioLibRule);
    EXPECT_FALSE(hop(known, 880.0f));
    EXPECT_EQ(known, Band::None);
    EXPECT_EQ(hopAction(known, 868.3f), HopAction::CalibrateFirst);
}
