// #1715: on a restore boot the LoRa radio comes up after the FC is heard.
#include <gtest/gtest.h>
#include "restore_radio_defer_policy.h"

using namespace RestoreRadioDefer;

TEST(RestoreRadioDefer, TheRadioWaitsForTheFc)
{
    EXPECT_FALSE(due(/*fc_heard=*/false, 0));
    EXPECT_FALSE(due(false, kMaxDeferMs - 1));
    EXPECT_TRUE(due(true, 0)) << "the FC's first frame: consent has had its chance";
    EXPECT_TRUE(due(true, 1));
}

TEST(RestoreRadioDefer, ASilentFcCannotKeepTheDownlinkOff)
{
    EXPECT_TRUE(due(false, kMaxDeferMs));
    EXPECT_TRUE(due(false, 60000));
}

TEST(RestoreRadioDefer, TheBoundIsShorterThanAnFcReboot)
{
    // An FC that rebooted too spends ~10 s in setup_fc before its first frame;
    // the downlink comes back long before that.
    EXPECT_LT(kMaxDeferMs, 10000u);
}
