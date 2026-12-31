// The transmitter's current limit, on every path that touches the radio.
//
// The LLCC68 draws 118 mA to put out 22 dBm at 868/915 MHz (Semtech LLCC68 data
// sheet rev 1.1, Table 3-6) and sets its own over-current limit to 140 mA for
// that amplifier each time it is given a PA size. RadioLib takes that back:
// SX126x::begin() writes 60 mA, and setOutputPower() reads the register before
// SetPaConfig and writes the old value back after. TR_LoRa_Comms never set a
// limit, so every board was held to 60 mA at every power.
//
// This runs the real TR_LoRa_Comms.cpp over the real vendored RadioLib, against
// a chip model (fakes/llcc68_host/fake_llcc68.h) that keeps the registers the
// way the data sheet says. It pins what the chip is told. What that does to the
// power on the air is for the bench (docs/plans/2157-lora-tx-power-bench.md).

#include <gtest/gtest.h>

#include <cstdint>
#include <string>

#include "TR_LoRa_Comms.h"
#include "fake_llcc68.h"

namespace {

constexpr int RST_PIN = 7;

FakeLlcc68& chip() { return FakeLlcc68::instance(); }

TR_LoRa_Comms::Config configAt(int8_t dbm)
{
    TR_LoRa_Comms::Config c;
    c.enabled = true;
    c.cs_pin = 1;
    c.dio1_pin = 2;
    c.busy_pin = 3;
    c.rst_pin = RST_PIN;
    c.rxen_pin = 4;
    c.spi_sck = 5;
    c.spi_miso = 6;
    c.spi_mosi = 8;
    c.tx_power_dbm = dbm;
    return c;
}

// The E220 modules answer "SX1261"; a chip straight from Semtech may answer
// "LLCC68". RadioLib runs its begin() twice for the first.
class LoRaTxCurrentLimit : public ::testing::TestWithParam<const char*>
{
protected:
    void SetUp() override
    {
        setMockMillis(1000);
        chip().powerUp(RST_PIN, GetParam());
    }

    // Send one frame and finish it the way the main loop does when the
    // transmit interrupt never arrives, so the driver is idle again.
    void sendOne()
    {
        const uint8_t frame[] = {1, 2, 3, 4};
        ASSERT_TRUE(radio.send(frame, sizeof(frame)));
        setMockMillis(millis() + 3001);
        radio.serviceTxWatchdog();
        ASSERT_TRUE(radio.canSend());
    }

    TR_LoRa_Comms radio;
};

}  // namespace

TEST_P(LoRaTxCurrentLimit, BeginLeavesTheChipsOwnLimitInForce)
{
    ASSERT_TRUE(radio.begin(configAt(22)));
    EXPECT_EQ(chip().ocp(), FakeLlcc68::OCP_CHIP) << chip().ocpMilliamps() << " mA";
    // 22 dBm is the full-size amplifier, the only setting the data sheet gives
    // 22 dBm for (Table 13-21).
    EXPECT_EQ(chip().pa().duty_cycle, 4);
    EXPECT_EQ(chip().pa().hp_max, 7);
    EXPECT_EQ(chip().pa().power, 22);
}

// The radio board runs a full begin() again on a SET_CONFIG while its radio is
// down, and begin() starts by resetting the chip.
TEST_P(LoRaTxCurrentLimit, ASecondBeginSetsItAgain)
{
    ASSERT_TRUE(radio.begin(configAt(22)));
    const int resets = chip().resets;
    ASSERT_TRUE(radio.begin(configAt(12)));
    EXPECT_GT(chip().resets, resets);
    EXPECT_EQ(chip().ocp(), FakeLlcc68::OCP_CHIP) << chip().ocpMilliamps() << " mA";
}

// setOutputPower() rewrites the register at every power, from a value it read
// back from the chip.
TEST_P(LoRaTxCurrentLimit, EveryPowerThroughReconfigureKeepsIt)
{
    ASSERT_TRUE(radio.begin(configAt(12)));
    for (int dbm = -9; dbm <= 22; dbm++)
    {
        const int before = chip().pa_configs;
        ASSERT_TRUE(radio.reconfigure(915.0f, 8, 250.0f, 7, (int8_t)dbm)) << dbm << " dBm";
        EXPECT_GT(chip().pa_configs, before) << dbm << " dBm";
        EXPECT_EQ(chip().ocp(), FakeLlcc68::OCP_CHIP) << dbm << " dBm: " << chip().ocpMilliamps() << " mA";
    }
}

TEST_P(LoRaTxCurrentLimit, ARolledBackReconfigureKeepsIt)
{
    ASSERT_TRUE(radio.begin(configAt(22)));
    EXPECT_FALSE(radio.reconfigure(920.0f, 9, 125.0f, 5, 30));   // no such power
    EXPECT_EQ(radio.currentTxPowerDbm(), 22);
    EXPECT_EQ(chip().ocp(), FakeLlcc68::OCP_CHIP) << chip().ocpMilliamps() << " mA";
}

// Every frame of a hopping flight, with the base station's change of power
// around an uplink in the middle, and the transmit watchdog's recovery after
// each one (sendOne).
TEST_P(LoRaTxCurrentLimit, EveryFrameOfAHoppingSessionGoesOutWithIt)
{
    ASSERT_TRUE(radio.begin(configAt(22)));
    for (int hop = 0; hop < 60; hop++)
    {
        const float mhz = 902.5f + 0.5f * (float)((hop * 17) % 50);
        ASSERT_TRUE(radio.hopToFrequencyMHz(mhz)) << mhz;
        if (hop == 30 || hop == 31)
        {
            ASSERT_TRUE(radio.reconfigure(mhz, 8, 250.0f, 7, hop == 30 ? 12 : 22));
        }
        sendOne();
    }
    ASSERT_EQ(chip().sent.size(), 60u);
    for (size_t i = 0; i < chip().sent.size(); i++)
    {
        EXPECT_EQ(chip().sent[i].ocp, FakeLlcc68::OCP_CHIP)
            << "frame " << i << ": " << chip().sent[i].ocp * 2.5f << " mA";
        if (i != 30)
        {
            EXPECT_EQ(chip().sent[i].power, 22) << "frame " << i;
        }
    }
}

TEST_P(LoRaTxCurrentLimit, AFrequencyScanAndNewFrameSettingsKeepIt)
{
    ASSERT_TRUE(radio.begin(configAt(22)));
    ASSERT_TRUE(radio.startScan(902.0f, 928.0f, 1000, 10));
    for (int pass = 0; pass < 200 && radio.isScanActive(); pass++)
    {
        setMockMillis(millis() + 11);
        radio.serviceScan();
    }
    ASSERT_TRUE(radio.isScanDone());
    radio.consumeScanDone();
    EXPECT_EQ(chip().ocp(), FakeLlcc68::OCP_CHIP) << "after a scan";

    ASSERT_TRUE(radio.applyFrameParams(12, true, true, true));
    EXPECT_EQ(chip().ocp(), FakeLlcc68::OCP_CHIP) << "after new frame settings";

    sendOne();
    EXPECT_EQ(chip().sent.back().ocp, FakeLlcc68::OCP_CHIP);
}

INSTANTIATE_TEST_SUITE_P(ChipNames, LoRaTxCurrentLimit,
                         ::testing::Values("SX1261 V2D 2D02", "LLCC68 V2D 2D02"),
                         [](const auto& i) { return std::string(i.param).substr(0, 6); });
