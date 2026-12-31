// How a 2S pack is judged, per battery type (BatteryType.h), against the table
// both apps are tested with (fixtures/app_behavior/battery_types.json), and the
// charge field's trip through every carrier it has.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

#include "BatteryType.h"
#include "TR_Sensor_Data_Converter.h"

namespace
{

// The number (or quoted word) after "key": in a fixture line.
double num(const std::string& line, const char* key)
{
    const std::string k = std::string("\"") + key + "\": ";
    const size_t at = line.find(k);
    EXPECT_NE(at, std::string::npos) << key << " missing: " << line;
    return at == std::string::npos ? NAN : std::strtod(line.c_str() + at + k.size(), nullptr);
}

std::string word(const std::string& line, const char* key)
{
    const std::string k = std::string("\"") + key + "\": \"";
    const size_t at = line.find(k);
    EXPECT_NE(at, std::string::npos) << key << " missing: " << line;
    if (at == std::string::npos) return "";
    const size_t from = at + k.size();
    return line.substr(from, line.find('"', from) - from);
}

// The one-line cases of a block.
std::vector<std::string> block(const char* name)
{
    std::ifstream in(TR_BATTERY_TYPES_FIXTURE);
    EXPECT_TRUE(in) << TR_BATTERY_TYPES_FIXTURE;
    std::vector<std::string> out;
    bool inside = false;
    for (std::string line; std::getline(in, line);)
    {
        if (line.rfind(std::string("  \"") + name + "\": [", 0) == 0) { inside = true; continue; }
        if (inside && line.rfind("  ]", 0) == 0) break;
        if (inside) out.push_back(line);
    }
    return out;
}

const char* stateName(SensorHealthState s)
{
    return s == SH_OK ? "OK" : s == SH_DEGRADED ? "DEGRADED" : s == SH_BAD ? "BAD" : "NA";
}

}  // namespace

TEST(BatteryType, TheLimitsAndNamesAreTheTable)
{
    const auto types = block("types");
    ASSERT_EQ(types.size(), 2u);
    EXPECT_EQ(num(types[0], "type"), battery::LIPO);
    EXPECT_EQ(word(types[0], "name"), battery::name(battery::LIPO));
    EXPECT_EQ(num(types[1], "type"), battery::LIFEPO4);
    EXPECT_EQ(word(types[1], "name"), battery::name(battery::LIFEPO4));
    EXPECT_FLOAT_EQ((float)num(types[1], "ready"), battery::kLfpReadyV);
    EXPECT_FLOAT_EQ((float)num(types[1], "min"), battery::kLfpMinV);
    EXPECT_FLOAT_EQ((float)num(types[1], "check_type"), battery::kLfpCheckTypeV);
    // The LiPo's are shBatteryState's own lines.
    const float ready = (float)num(types[0], "ready"), min = (float)num(types[0], "min");
    EXPECT_EQ(shBatteryState(ready), SH_OK);
    EXPECT_EQ(shBatteryState(ready - 0.001f), SH_DEGRADED);
    EXPECT_EQ(shBatteryState(min), SH_DEGRADED);
    EXPECT_EQ(shBatteryState(min - 0.001f), SH_BAD);
}

TEST(BatteryType, EveryStateInTheTable)
{
    const auto cases = block("states");
    ASSERT_GE(cases.size(), 23u);
    for (const std::string& c : cases)
    {
        const uint8_t type = (uint8_t)num(c, "type");
        const float volts = (float)num(c, "volts"), on = (float)num(c, "pack_on");
        EXPECT_EQ(stateName(battery::state(type, volts, on)), word(c, "state")) << c;
        EXPECT_EQ(battery::codeOf(battery::chargeField(type, volts, on)), (uint8_t)num(c, "code")) << c;
    }
}

TEST(BatteryType, TheLiPoChargeIsUnchanged)
{
    const auto cases = block("percent");
    ASSERT_GE(cases.size(), 11u);
    for (const std::string& c : cases)
        EXPECT_NEAR(battery::chargeField(battery::LIPO, (float)num(c, "volts"), 6.96f), num(c, "percent"), 0.001) << c;
}

// The default is what every board did before the setting, whatever the board:
// nothing a LiPo shows may depend on the new constants.
TEST(BatteryType, ALiPoIsJudgedAsBeforeOnEveryBoard)
{
    for (float on : {0.0f, 6.26f, 6.91f, 6.96f})
        for (float v = 0.0f; v < 10.0f; v += 0.01f)
        {
            EXPECT_EQ(battery::state(battery::LIPO, v, on), shBatteryState(v)) << v;
            EXPECT_EQ(battery::chargeField(battery::LIPO, v, on), battery::lipoPercent(v)) << v;
        }
}

TEST(BatteryType, NoReadingIsNoVerdict)
{
    const float nan = std::numeric_limits<float>::quiet_NaN();
    for (uint8_t type : {battery::LIPO, battery::LIFEPO4})
        for (float on : {0.0f, 6.26f, 6.96f})
        {
            EXPECT_EQ(battery::state(type, nan, on), SH_NA);
            EXPECT_EQ(battery::state(type, 0.0f, on), SH_NA);
        }
    EXPECT_EQ(battery::codeOf(nan), battery::CODE_NONE);
}

TEST(BatteryType, OnlyTheTwoTypesAreValid)
{
    EXPECT_TRUE(battery::valid(0));
    EXPECT_TRUE(battery::valid(1));
    for (int t = 2; t < 256; ++t) EXPECT_FALSE(battery::valid((uint8_t)t));
}

// A percentage never reads as a code, over the field's whole range.
TEST(BatteryType, NoPercentageReadsAsACode)
{
    for (float soc = -25.0f; soc <= 125.0f; soc += 0.5f) EXPECT_EQ(battery::codeOf(soc), battery::CODE_NONE) << soc;
}

// The charge field through the log record and the radio frame, there and back.
TEST(BatteryTypeCarriers, TheFlightLogKeepsTheCode)
{
    SensorConverter conv;
    for (uint8_t code : {battery::CODE_LIFEPO4, battery::CODE_LIFEPO4_UNFIT})
    {
        POWERDataSI in = {};
        in.voltage = 6.6f;
        in.soc = battery::socForCode(code);
        POWERData raw = {};
        conv.packPowerData(in, raw);
        EXPECT_EQ(raw.soc_raw, -(int16_t)code) << "a raw value no percentage uses";
        POWERDataSI out = {};
        conv.convertPowerData(raw, out);
        EXPECT_FLOAT_EQ(out.soc, in.soc);
        EXPECT_EQ(battery::codeOf(out.soc), code);
        EXPECT_NEAR(out.voltage, 6.6f, 0.001f);
    }
}

TEST(BatteryTypeCarriers, TheRadioKeepsTheCode)
{
    SensorConverter conv;
    for (uint8_t code : {battery::CODE_LIFEPO4, battery::CODE_LIFEPO4_UNFIT})
    {
        LoRaDataSI in = {};
        in.voltage = 6.6f;
        in.soc = battery::socForCode(code);
        LoRaSlowData raw = {};
        conv.packLoRaSlow(in, raw);
        LoRaDataSI out = {};
        conv.unpackLoRaSlow(raw, out);
        EXPECT_FLOAT_EQ(out.soc, in.soc);
        EXPECT_EQ(battery::codeOf(out.soc), code);
    }
}

// A percentage is packed as before: clamped, never into the codes.
TEST(BatteryTypeCarriers, APercentageIsPackedAsBefore)
{
    SensorConverter conv;
    for (float soc : {-90.0f, -25.0f, 0.0f, 50.0f, 100.0f, 125.0f, 300.0f})
    {
        POWERDataSI in = {};
        in.soc = soc;
        POWERData raw = {};
        conv.packPowerData(in, raw);
        EXPECT_GE(raw.soc_raw, 0) << soc;
        LoRaDataSI lin = {};
        lin.soc = soc;
        LoRaSlowData slow = {};
        conv.packLoRaSlow(lin, slow);
        EXPECT_GE(slow.soc_i8, -25) << soc;
    }
}
