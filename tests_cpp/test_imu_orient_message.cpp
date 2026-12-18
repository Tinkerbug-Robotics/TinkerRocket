// imu_orient_message.h -- the "imu_orient" config message the OC sends the
// app: the FC's mounting code, mode, name and setting, and since 2026-12-18
// the rotation itself, "q", so the app can turn the rocket-frame lx/ly/lz back
// into the board's frame on AUTO-exact (the six-face calibration's 45-degree
// poses). Re-sent when the code, the mode or the rotation changes.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>

#include "TR_Orientation.h"
#include "imu_orient_message.h"

namespace
{
std::string format(uint8_t code, uint8_t mode, const char* name, uint8_t set, const int16_t q[4])
{
    char buf[ImuOrientMessage::kBufLen];
    const int n = ImuOrientMessage::format(buf, sizeof(buf), code, mode, name, set, q);
    EXPECT_GT(n, 0);
    EXPECT_LT((size_t)n, sizeof(buf));
    return buf;
}

// The wire quaternion the FC sends for a code (TR_Orientation, x10000).
void wireQuat(uint8_t code, int16_t q[4])
{
    float f[4];
    orientCodeToQuat(code, f);
    for (int i = 0; i < 4; i++) q[i] = (int16_t)lroundf(f[i] * ORIENT_QUAT_WIRE_SCALE);
}
}  // namespace

TEST(ImuOrientMessage, CarriesTheRotationBesideTheCode)
{
    const int16_t identity[4] = {10000, 0, 0, 0};
    EXPECT_EQ(format(0, ORIENT_MODE_AUTO_SNAP, "+X", 0xFF, identity),
              "{\"type\":\"imu_orient\",\"code\":0,\"mode\":2,\"name\":\"+X\",\"set\":255,"
              "\"q\":[1.0000,0.0000,0.0000,0.0000]}");
    // AUTO-exact for a board in the +X +Y 45-degree pose: +X and +Y up, so the
    // rotation turns (1, 1, 0)/sqrt 2 into rocket +X, 45 deg about board Z.
    const int16_t pose[4] = {9239, 0, 0, -3827};
    EXPECT_EQ(format(0, ORIENT_MODE_AUTO_EXACT, "+X", 0xFF, pose),
              "{\"type\":\"imu_orient\",\"code\":0,\"mode\":3,\"name\":\"+X\",\"set\":255,"
              "\"q\":[0.9239,0.0000,0.0000,-0.3827]}");
}

TEST(ImuOrientMessage, ComponentsAreExactDecimals)
{
    char c[12];
    const struct { int16_t v; const char* s; } cases[] = {
        {10000, "1.0000"}, {-10000, "-1.0000"}, {7071, "0.7071"}, {-7071, "-0.7071"},
        {5, "0.0005"},     {-5, "-0.0005"},     {0, "0.0000"},    {-1, "-0.0001"},
    };
    for (const auto& k : cases)
    {
        ImuOrientMessage::formatComponent(c, sizeof(c), k.v);
        EXPECT_STREQ(c, k.s) << k.v;
    }
}

TEST(ImuOrientMessage, TheLongestFitsTheBufferAndTheNotify)
{
    // Every code with the longest components: well inside kBufLen, and inside
    // the 182 bytes a 185 MTU gives a notify (sendConfigJSON skips longer).
    const int16_t worst[4] = {-10000, -10000, -10000, -10000};
    size_t longest = 0;
    for (uint8_t code = 0; code < ORIENT_CODE_COUNT; code++)
    {
        const std::string m = format(code, ORIENT_MODE_AUTO_EXACT, orientCodeName(code), 0xFF, worst);
        longest = std::max(longest, m.size());
    }
    EXPECT_LT(longest + 1, ImuOrientMessage::kBufLen);
    EXPECT_LE(longest, 182u);
}

TEST(ImuOrientMessage, TheRotationOfEveryCodeIsTheOneTheConversionsApply)
{
    // The message's q, read back as the app does, is the matrix the FC's and
    // the OC's conversions build from the same wire quaternion.
    for (uint8_t code = 0; code < ORIENT_CODE_COUNT; code++)
    {
        int16_t q[4];
        wireQuat(code, q);
        const std::string m = format(code, ORIENT_MODE_MANUAL, orientCodeName(code), code, q);
        const size_t at = m.find("\"q\":[");
        ASSERT_NE(at, std::string::npos);
        float back[4];
        ASSERT_EQ(sscanf(m.c_str() + at, "\"q\":[%f,%f,%f,%f]", &back[0], &back[1], &back[2], &back[3]), 4);
        float wire[4];
        for (int i = 0; i < 4; i++) wire[i] = (float)q[i] / ORIENT_QUAT_WIRE_SCALE;
        float Rm[9], Rw[9], Rc[9];
        orientQuatToMatrix(back, Rm);
        orientQuatToMatrix(wire, Rw);
        orientCodeToMatrix(code, Rc);
        for (int i = 0; i < 9; i++)
        {
            EXPECT_FLOAT_EQ(Rm[i], Rw[i]) << "code " << (int)code;
            EXPECT_NEAR(Rm[i], Rc[i], 2e-4f) << "code " << (int)code;
        }
    }
}

TEST(ImuOrientMessage, ResentWhenTheCodeTheModeOrTheRotationChanges)
{
    const int16_t a[4] = {9239, 0, 0, -3827};
    const int16_t b[4] = {9239, 0, 0, -3826};   // one wire count: AUTO-exact re-derived
    ImuOrientMessage::Published never;
    EXPECT_TRUE(ImuOrientMessage::changed(never, 0, ORIENT_MODE_AUTO_EXACT, a)) << "nothing sent yet";
    const ImuOrientMessage::Published sent = ImuOrientMessage::published(0, ORIENT_MODE_AUTO_EXACT, a);
    EXPECT_FALSE(ImuOrientMessage::changed(sent, 0, ORIENT_MODE_AUTO_EXACT, a));
    EXPECT_TRUE(ImuOrientMessage::changed(sent, 0, ORIENT_MODE_AUTO_EXACT, b)) << "same code, new rotation";
    EXPECT_TRUE(ImuOrientMessage::changed(sent, 0, ORIENT_MODE_AUTO_SNAP, a));
    EXPECT_TRUE(ImuOrientMessage::changed(sent, 4, ORIENT_MODE_AUTO_EXACT, a));
}
