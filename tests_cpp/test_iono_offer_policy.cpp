// The broadcast ionosphere on its own (BLE 84 -> IONO_SET_PENDING): when the
// flight computer stores the set the app offers (iono_offer_policy.h).

#include <gtest/gtest.h>

#include "iono_offer_policy.h"

using IonoOfferPolicy::refusal;

TEST(IonoOfferPolicy, StoresANewerSetOnTheGround)
{
    EXPECT_EQ(refusal(READY, false, 2400, 0), nullptr) << "none stored yet";
    EXPECT_EQ(refusal(READY, false, 2400, 2399), nullptr);
    EXPECT_EQ(refusal(PRELAUNCH, false, 2400, 2390), nullptr);
    EXPECT_EQ(refusal(LANDED, false, 2400, 2390), nullptr) << "for the next flight";
}

TEST(IonoOfferPolicy, NeverOnceLaunched)
{
    EXPECT_STREQ(refusal(INFLIGHT, true, 2400, 2390), "launched");
    EXPECT_STREQ(refusal(INFLIGHT, false, 2400, 2390), "launched");
    EXPECT_STREQ(refusal(PRELAUNCH, true, 2400, 2390), "launched")
        << "launch detected before the state moved";
    EXPECT_STREQ(refusal(LANDED, true, 2400, 2390), "launched")
        << "a launch flag still set after landing";
}

TEST(IonoOfferPolicy, NeverAnOlderOrTheSameSet)
{
    EXPECT_STREQ(refusal(READY, false, 2400, 2400), "not newer than the stored set");
    EXPECT_STREQ(refusal(READY, false, 2399, 2400), "not newer than the stored set");
}

TEST(IonoOfferPolicy, NeverAnEmptyOffer)
{
    EXPECT_STREQ(refusal(READY, false, 0, 0), "no set offered");
    EXPECT_STREQ(refusal(READY, false, 0, 2400), "no set offered");
}
