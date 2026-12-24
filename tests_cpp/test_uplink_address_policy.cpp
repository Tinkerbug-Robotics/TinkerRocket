// #1724: the pyro continuity test (35) and test fire (36) must name one rocket.
#include <gtest/gtest.h>
#include "UplinkAddressPolicy.h"

using namespace UplinkAddressPolicy;

TEST(UplinkAddressPolicy, OnlyThePyroTestsMustNameOneRocket)
{
    for (int cmd = 0; cmd < 256; ++cmd)
        EXPECT_EQ(mustNameOneRocket((uint8_t)cmd), cmd == 35 || cmd == 36) << cmd;
}

TEST(UplinkAddressPolicy, TheRocketRunsAPyroTestOnlyWhenNamed)
{
    const uint8_t own = 3;
    for (uint8_t cmd : {35, 36}) {
        EXPECT_FALSE(refuseOnRocket(cmd, own, own)) << (int)cmd;
        EXPECT_TRUE(refuseOnRocket(cmd, kBroadcastRid, own)) << "broadcast " << (int)cmd;
        EXPECT_TRUE(refuseOnRocket(cmd, 2, own)) << "another rocket " << (int)cmd;
    }
}

TEST(UplinkAddressPolicy, EveryOtherCommandStillTakesABroadcast)
{
    // A camera toggle (1), a hop enable (17), a flight stabilization point (28): the
    // broadcast is how the base station reaches every rocket at once.
    for (uint8_t cmd : {1, 7, 10, 17, 28}) {
        EXPECT_FALSE(refuseOnRocket(cmd, kBroadcastRid, 3)) << (int)cmd;
        EXPECT_FALSE(refuseRelay(cmd, kBroadcastRid)) << (int)cmd;
    }
}

TEST(UplinkAddressPolicy, TheBaseStationRelaysAPyroTestToOneRocketOnly)
{
    for (uint8_t cmd : {35, 36}) {
        EXPECT_TRUE(refuseRelay(cmd, kBroadcastRid)) << (int)cmd;
        EXPECT_TRUE(refuseRelay(cmd, 0)) << "no rocket " << (int)cmd;
        for (int rid = 1; rid < 0xFF; ++rid)
            EXPECT_FALSE(refuseRelay(cmd, (uint8_t)rid)) << (int)cmd << " to " << rid;
    }
}
