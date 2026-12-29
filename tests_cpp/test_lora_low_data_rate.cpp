// LoRa's low data rate mode: on at SF10/BW250, off at every other setting.
//
// A receiver set the other way than the transmitter hears the frames and
// decodes none of them, so what counts is that the chip always has the mode its
// setting asks for, whichever way it got there. This runs the real
// TR_LoRa_Comms.cpp over the real vendored RadioLib against the chip model in
// fakes/llcc68_host/. Whether the mode cures the damaged frames is for the bench
// (docs/plans/app-bench-checks.md, "Commands to a hopping rocket at the slowest
// settings").

#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "LoraHopSchedule.h"
#include "LoraLowDataRate.h"
#include "RocketComputerTypes.h"
#include "TR_LoRa_Comms.h"
#include "bs_uplink_txwin.h"
#include "fake_llcc68.h"
#include "lora_modulation_policy.h"

namespace {

constexpr int RST_PIN = 7;

struct Setting
{
    uint8_t sf;
    float   bw;
};

// Every pair the LLCC68 takes.
std::vector<Setting> allSettings()
{
    std::vector<Setting> v;
    for (float bw : {125.0f, 250.0f, 500.0f})
        for (uint8_t sf = 5; sf <= 12; sf++)
            if (LoraModulationPolicy::isLegalPair(bw, sf)) v.push_back({sf, bw});
    return v;
}

// Written out, not taken from the rule under test.
bool expectOn(const Setting& s)
{
    return s.sf == 10 && s.bw == 250.0f;
}

uint8_t bwCode(float bw) { return bw == 125.0f ? 0x04 : bw == 250.0f ? 0x05 : 0x06; }

FakeLlcc68& chip() { return FakeLlcc68::instance(); }

::testing::AssertionResult chipHas(const Setting& s)
{
    const auto m = chip().modulation();
    if (m.sf == s.sf && m.bw == bwCode(s.bw) && m.ldro == (expectOn(s) ? 1 : 0))
        return ::testing::AssertionSuccess();
    return ::testing::AssertionFailure()
           << "want SF" << (int)s.sf << "/BW" << s.bw << " mode " << expectOn(s) << ", chip has SF"
           << (int)m.sf << " bw code " << (int)m.bw << " mode " << (int)m.ldro;
}

class LoRaLowDataRate : public ::testing::Test
{
protected:
    void SetUp() override
    {
        setMockMillis(1000);
        chip().powerUp(RST_PIN, "SX1261 V2D 2D02");
    }

    static TR_LoRa_Comms::Config configAt(const Setting& s)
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
        c.tx_power_dbm = 10;
        c.spreading_factor = s.sf;
        c.bandwidth_khz = s.bw;
        c.coding_rate = 5;
        return c;
    }

    bool go(const Setting& s, int8_t dbm = 10) { return radio.reconfigure(915.0f, s.sf, s.bw, 5, dbm); }

    TR_LoRa_Comms radio;
};

}  // namespace

TEST_F(LoRaLowDataRate, BeginSetsItForEverySetting)
{
    ASSERT_EQ(allSettings().size(), 18u);
    for (const Setting& s : allSettings())
    {
        ASSERT_TRUE(radio.begin(configAt(s))) << "SF" << (int)s.sf << "/BW" << s.bw;
        EXPECT_TRUE(chipHas(s));
    }
}

TEST_F(LoRaLowDataRate, EveryChangeOfSettingSwitchesIt)
{
    ASSERT_TRUE(radio.begin(configAt({8, 250.0f})));
    for (const Setting& from : allSettings())
        for (const Setting& to : allSettings())
        {
            ASSERT_TRUE(go(from));
            ASSERT_TRUE(go(to));
            EXPECT_TRUE(chipHas(to)) << "from SF" << (int)from.sf << "/BW" << from.bw;
        }
}

// The last step of a change fails (no such power): the setting from before is
// back, and its mode with it.
TEST_F(LoRaLowDataRate, ARollbackPutsItBack)
{
    ASSERT_TRUE(radio.begin(configAt({8, 250.0f})));
    for (const Setting& from : allSettings())
        for (const Setting& to : allSettings())
        {
            ASSERT_TRUE(go(from));
            ASSERT_FALSE(go(to, 30));
            EXPECT_TRUE(chipHas(from)) << "after a refused SF" << (int)to.sf << "/BW" << to.bw;
            EXPECT_EQ(radio.currentSpreadingFactor(), from.sf);
        }
}

// The chip refuses one of the three commands of a change: bandwidth, spreading
// factor, mode. The third is the new one: by then the chip has the new
// spreading factor.
TEST_F(LoRaLowDataRate, ARefusedStepLeavesTheOldSetting)
{
    const Setting a{8, 250.0f}, b{10, 250.0f};
    ASSERT_TRUE(radio.begin(configAt(a)));
    for (int step = 1; step <= 3; step++)
    {
        ASSERT_TRUE(go(a));
        chip().refuse_modulation_in = step;
        EXPECT_FALSE(go(b)) << "step " << step;
        EXPECT_EQ(chip().refuse_modulation_in, 0) << "step " << step;
        EXPECT_TRUE(chipHas(a)) << "step " << step;

        ASSERT_TRUE(go(b));
        chip().refuse_modulation_in = step;
        EXPECT_FALSE(go(a)) << "step " << step;
        EXPECT_TRUE(chipHas(b)) << "step " << step;
    }
}

// Hops, a change of power around an uplink and a scan: every frame goes out in
// the mode.
TEST_F(LoRaLowDataRate, EveryFrameOfAHoppingSessionGoesOutInIt)
{
    const Setting s{10, 250.0f};
    ASSERT_TRUE(radio.begin(configAt({8, 250.0f})));
    ASSERT_TRUE(go(s));
    for (int hop = 0; hop < 40; hop++)
    {
        const float mhz = 902.5f + 0.5f * (float)((hop * 17) % 50);
        ASSERT_TRUE(radio.hopToFrequencyMHz(mhz));
        if (hop % 10 == 5) ASSERT_TRUE(radio.reconfigure(mhz, s.sf, s.bw, 5, hop == 5 ? 22 : 10));
        if (hop == 20)
        {
            ASSERT_TRUE(radio.startScan(902.0f, 928.0f, 1000, 10));
            for (int pass = 0; pass < 200 && radio.isScanActive(); pass++)
            {
                setMockMillis(millis() + 11);
                radio.serviceScan();
            }
            ASSERT_TRUE(radio.isScanDone());
            radio.consumeScanDone();
        }
        const uint8_t frame[] = {1, 2, 3, 4};
        ASSERT_TRUE(radio.send(frame, sizeof(frame)));
        setMockMillis(millis() + 3001);
        radio.serviceTxWatchdog();
        ASSERT_TRUE(radio.canSend());
    }
    ASSERT_EQ(chip().sent.size(), 40u);
    for (size_t i = 0; i < chip().sent.size(); i++)
    {
        EXPECT_EQ(chip().sent[i].mod.sf, 10) << "frame " << i;
        EXPECT_EQ(chip().sent[i].mod.ldro, 1) << "frame " << i;
    }
}

// The airtime the hopping rules count, against RadioLib's own formula for the
// mode the chip really has. Without this the frames could be longer on the air
// than the 390 ms rule thinks.
TEST_F(LoRaLowDataRate, TheAirtimeCountedIsTheOneSent)
{
    Module mod(nullptr, 1, 2, 3, 4);   // never talked to: only its formula is used
    LLCC68 lib(&mod);
    ASSERT_TRUE(radio.begin(configAt({8, 250.0f})));
    for (const Setting& s : allSettings())
    {
        if (s.sf < 7) continue;   // SF5 and SF6 have another preamble, and no one uses them
        ASSERT_TRUE(go(s));
        DataRate_t dr = {};
        dr.lora = {s.sf, s.bw, 5};
        PacketConfig_t pc = {};
        pc.lora.preambleLength = LORA_TELEM_PREAMBLE_SYMS;
        pc.lora.crcEnabled = true;
        pc.lora.ldrOptimize = chip().modulation().ldro != 0;
        for (size_t len = 1; len <= 80; len++)
        {
            const float theirs = (float)lib.calculateTimeOnAir(RADIOLIB_MODEM_LORA, dr, pc, len) / 1000.0f;
            EXPECT_NEAR((float)loraTimeOnAirMs(len, s.sf, s.bw, 5, LORA_TELEM_PREAMBLE_SYMS), theirs, 0.6f)
                << "SF" << (int)s.sf << "/BW" << s.bw << " " << len << " bytes";
        }
    }
}

TEST(LoRaLowDataRateRule, WhereItIsOn)
{
    for (const Setting& s : allSettings())
        EXPECT_EQ(loraLowDataRate(s.sf, s.bw), expectOn(s)) << "SF" << (int)s.sf << "/BW" << s.bw;
    // Hopping survives it there, and the rocket still takes listening turns.
    EXPECT_GT(loraHopDwellForLink(10, 250.0f, SIZE_OF_LORA_BUDGET, 5), 0);
    EXPECT_TRUE(loraHopNeedsListenTurns(10, 250.0f, 5));
    // The bandwidth is a float from the wire.
    EXPECT_TRUE(loraLowDataRate(10, 250.1f));
    EXPECT_FALSE(loraLowDataRate(10, 0.0f));
    // The chip maker's own rule, for a radio that has such settings.
    EXPECT_TRUE(loraLowDataRate(11, 125.0f));
    EXPECT_TRUE(loraLowDataRate(12, 250.0f));
    EXPECT_FALSE(loraLowDataRate(10, 125.0f));
}

// Why SF11/BW500 does without: on one channel the base station's heartbeat goes
// into the pause between two frames, and with the mode's 366 ms frame there
// would be none long enough. IREC allows this bandwidth only, and never hops.
TEST(LoRaLowDataRateRule, AHeartbeatFitsBetweenTwoFramesAtSf11Bw500)
{
    const uint32_t frame = loraTimeOnAirMs(SIZE_OF_LORA_FAST, 11, 500.0f, 5, LORA_TELEM_PREAMBLE_SYMS);
    const uint32_t beat  = loraTimeOnAirMs(6, 11, 500.0f, 5, LORA_TELEM_PREAMBLE_SYMS);
    EXPECT_LE(frame + beat + 2u * bs_uplink_txwin::kGapMarginMs, LORA_HOP_TX_PERIOD_MS);
}
