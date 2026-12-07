// #1143 item 1: the IDENTITY band edges are reported by the modem and were
// enforced by neither end.
//
// The E220-900MM22S is matched for 850-930 MHz and says so in every IDENTITY
// frame; README.md states the contract ("Hosts clamp their radio config to the
// reported capabilities") and radio_board/config.h calls reporting them "the
// whole point of IDENTITY". A repo-wide grep before this change found the two
// fields written once and read only into an ESP_LOGI. Meanwhile the bare
// LLCC68 die accepts 150-960 MHz, so an uplinked frequency was applied, acked
// APPLIED, echoed in STATUS, agreed with by modem_config_ack::accepted(), and
// written to NVS — leaving a rocket transmitting into an unmatched network and
// still doing so after a reboot.

#include <gtest/gtest.h>

#include <cmath>

#include "RocketComputerTypes.h"

TEST(LoraBand, TheOperatingFrequenciesAreInBand) {
    EXPECT_TRUE(loraFreqInBand(LORA_FACTORY_RENDEZVOUS_MHZ));   // 915
    EXPECT_TRUE(loraFreqInBand(902.0f));
    EXPECT_TRUE(loraFreqInBand(928.0f));
}

TEST(LoraBand, TheEdgesThemselvesAreLegal) {
    // Inclusive: these are the module's own stated limits, not a margin.
    EXPECT_TRUE(loraFreqInBand(LORA_BAND_MIN_MHZ));
    EXPECT_TRUE(loraFreqInBand(LORA_BAND_MAX_MHZ));
    EXPECT_FALSE(loraFreqInBand(std::nextafter(LORA_BAND_MIN_MHZ, 0.0f)));
    EXPECT_FALSE(loraFreqInBand(std::nextafter(LORA_BAND_MAX_MHZ, 2000.0f)));
}

TEST(LoraBand, TheRangeTheBareDieWouldHaveAcceptedIsRefused) {
    // SX126x::setFrequency accepts 150-960 MHz. Everything in that range but
    // outside the matching network used to be applied and persisted.
    for (float f : {150.0f, 433.0f, 849.9f, 930.1f, 960.0f}) {
        EXPECT_FALSE(loraFreqInBand(f)) << f << " MHz";
    }
}

TEST(LoraBand, NanIsOutOfBandRatherThanPassedThrough) {
    // A NaN fails both comparisons, which is the answer we want — but state it,
    // because "not less than the minimum" is how a NaN sneaks through a check
    // written the other way round.
    EXPECT_FALSE(loraFreqInBand(std::nanf("")));
    EXPECT_FALSE(loraFreqInBand(INFINITY));
    EXPECT_FALSE(loraFreqInBand(-INFINITY));
}

TEST(LoraBand, ZeroAndNegativeAreRefused) {
    // cmd 10 memcpy's a float straight off the air; a corrupt frame is as
    // likely to produce 0 or a negative as anything else.
    EXPECT_FALSE(loraFreqInBand(0.0f));
    EXPECT_FALSE(loraFreqInBand(-915.0f));
}

// ---------------------------------------------------------------------------
// loraChannelInIsmBand: the base station's cmd-10 gate. A fixed channel must
// keep its whole bandwidth inside 902-928 MHz, the same edges the hop table
// is built from. The iOS and Android ScanChannelPick tests pin the same cases,
// so a channel the app offers is never one the base station refuses.
// ---------------------------------------------------------------------------

TEST(LoraIsmChannel, CentreRangeKeepsTheWholeBandwidthInside) {
    // BW250: 902.125 .. 927.875 MHz.
    EXPECT_FALSE(loraChannelInIsmBand(902.0f, 250.0f));     // half below 902
    EXPECT_TRUE(loraChannelInIsmBand(902.125f, 250.0f));    // edge exactly
    EXPECT_TRUE(loraChannelInIsmBand(915.0f, 250.0f));
    EXPECT_TRUE(loraChannelInIsmBand(927.875f, 250.0f));
    EXPECT_FALSE(loraChannelInIsmBand(927.9f, 250.0f));
    EXPECT_FALSE(loraChannelInIsmBand(928.0f, 250.0f));
    // BW125: 902.0625 .. 927.9375; BW500: 902.25 .. 927.75.
    EXPECT_TRUE(loraChannelInIsmBand(902.0625f, 125.0f));
    EXPECT_FALSE(loraChannelInIsmBand(902.05f, 125.0f));
    EXPECT_TRUE(loraChannelInIsmBand(927.9375f, 125.0f));
    EXPECT_TRUE(loraChannelInIsmBand(902.25f, 500.0f));
    EXPECT_FALSE(loraChannelInIsmBand(902.125f, 500.0f));
    EXPECT_TRUE(loraChannelInIsmBand(927.75f, 500.0f));
    EXPECT_FALSE(loraChannelInIsmBand(927.875f, 500.0f));
}

TEST(LoraIsmChannel, TheFactoryRendezvousPasses) {
    EXPECT_TRUE(loraChannelInIsmBand(LORA_FACTORY_RENDEZVOUS_MHZ,
                                     LORA_FACTORY_RENDEZVOUS_BW_KHZ));
}

TEST(LoraIsmChannel, EveryHopTableChannelPasses) {
    // The hop table and a hand-picked channel obey the same edges.
    for (float bw : {125.0f, 250.0f, 500.0f}) {
        const uint8_t n = loraChannelCount(bw);
        ASSERT_GT(n, 0) << bw;
        for (uint8_t i = 0; i < n; i++) {
            EXPECT_TRUE(loraChannelInIsmBand(loraChannelMHz(bw, i), bw))
                << "BW" << bw << " channel " << (int)i;
        }
    }
}

TEST(LoraIsmChannel, AScanGridPointBuiltInFloatHoldsTheEdge) {
    // 902.0 + 125 kHz * 1 / 1000, in float, as the scan frame builds it.
    const float edge = 902.0f + (125.0f * 1.0f) / 1000.0f;
    EXPECT_TRUE(loraChannelInIsmBand(edge, 250.0f));
}

TEST(LoraIsmChannel, StricterThanTheMatchingNetwork) {
    // In the 850-930 MHz matching network but not in the ISM band: the out
    // computer would accept these, the base station no longer sends them.
    for (float f : {868.0f, 901.9f, 928.5f, 929.9f}) {
        EXPECT_TRUE(loraFreqInBand(f)) << f;
        EXPECT_FALSE(loraChannelInIsmBand(f, 250.0f)) << f;
    }
    // And everything the ISM rule accepts, the out computer accepts.
    for (float f = 902.125f; f <= 927.875f; f += 0.25f) {
        ASSERT_TRUE(loraChannelInIsmBand(f, 250.0f)) << f;
        EXPECT_TRUE(loraFreqInBand(f)) << f;
    }
}

TEST(LoraIsmChannel, CorruptValuesAreRefused) {
    // cmd 10 is memcpy'd from a BLE payload; garbage must not pass.
    EXPECT_FALSE(loraChannelInIsmBand(std::nanf(""), 250.0f));
    EXPECT_FALSE(loraChannelInIsmBand(915.0f, std::nanf("")));
    EXPECT_FALSE(loraChannelInIsmBand(INFINITY, 250.0f));
    EXPECT_FALSE(loraChannelInIsmBand(-INFINITY, 250.0f));
    EXPECT_FALSE(loraChannelInIsmBand(915.0f, INFINITY));
    EXPECT_FALSE(loraChannelInIsmBand(915.0f, 0.0f));
    EXPECT_FALSE(loraChannelInIsmBand(915.0f, -250.0f));
    EXPECT_FALSE(loraChannelInIsmBand(0.0f, 250.0f));
    EXPECT_FALSE(loraChannelInIsmBand(-915.0f, 250.0f));
    // Wider than the whole band.
    EXPECT_FALSE(loraChannelInIsmBand(915.0f, 30000.0f));
}
