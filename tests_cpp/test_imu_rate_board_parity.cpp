// #1485: the FC and the OC on one board must agree on the fastest IMU rate it
// flies, and on the link rate. Built once per board; each side is compiled
// against its own project's config.h (imu_rate_cap_fc.cpp / _oc.cpp).

#include <gtest/gtest.h>
#include <stdint.h>

#include <cstring>

#include "RocketComputerTypes.h"
#include "gnss_type_view.h"

uint16_t fcImuRateMaxHz();
const GnssTypeView& fcGnssTypeView();
const GnssTypeView& ocGnssTypeView();
uint32_t fcI2sSampleRate();
bool fcIsm6FifoCapture();
uint16_t ocImuRateMaxHz();
uint32_t ocI2sSampleRate();

TEST(ImuRateBoardParity, FcAndOcStateTheSameLimit) {
    // The OC refuses settings above its number and reports it as "irmax";
    // the FC refuses settings above its own. Different numbers means one side
    // accepts what the other refuses, and the app shows a rate nobody flies.
    EXPECT_EQ(fcImuRateMaxHz(), ocImuRateMaxHz());
}

TEST(ImuRateBoardParity, TheLimitIsAnOdrStepEveryDefaultFits) {
    EXPECT_TRUE(imuRateValid(fcImuRateMaxHz()));
    EXPECT_TRUE(imuRateSettingValid(IMU_RATE_DYNAMIC, fcImuRateMaxHz()));
    EXPECT_GE(fcImuRateMaxHz(), IMU_RATE_BASELINE_MAX_HZ);
}

TEST(ImuRateBoardParity, SevenKiloHertzOnlyWithFifoCapture) {
    // One read per data-ready edge cannot keep up with a 130 us period.
    if (fcImuRateMaxHz() > IMU_RATE_BASELINE_MAX_HZ) {
        EXPECT_TRUE(fcIsm6FifoCapture());
    }
}

TEST(ImuRateBoardParity, BothEndsRunTheSharedLinkRate) {
    EXPECT_EQ(fcI2sSampleRate(), I2S_LINK_SAMPLE_RATE_HZ);
    EXPECT_EQ(ocI2sSampleRate(), I2S_LINK_SAMPLE_RATE_HZ);
}

// #1797: the OC names the FC's receiver from the FC's identity push, and
// reports the IMU limit that receiver sets ("irmax") and the setting clamped
// to it ("irate"). Built as each side is, with its own project's defines, the
// two must read every receiver alike: the PX1105R's name and limit were
// compiled only into the images that drive one, so the V10 board's OC named
// the one image's PX1105R carrier "none" and offered 8k rates the FC flies at
// 3840 Hz.
TEST(ImuRateBoardParity, FcAndOcNameEveryReceiverAlike) {
    const GnssTypeView& fc = fcGnssTypeView();
    const GnssTypeView& oc = ocGnssTypeView();
    EXPECT_EQ(fc.last_named, oc.last_named);
    for (int t = 0; t < GnssTypeView::kTypes; ++t)
        EXPECT_STREQ(fc.name[t], oc.name[t]) << "type " << t;
    for (int i = 0; i < GnssTypeView::kNames; ++i)
        EXPECT_EQ(fc.from_name[i], oc.from_name[i]) << kGnssNameList[i];
}

TEST(ImuRateBoardParity, EveryNameAnFcSendsReadsBackOnTheOc) {
    const GnssTypeView& oc = ocGnssTypeView();
    for (int i = 0; i < GnssTypeView::kNames; ++i)
    {
        EXPECT_NE(oc.from_name[i], GNSS_TYPE_NONE) << kGnssNameList[i];
        EXPECT_STREQ(oc.name[oc.from_name[i]], kGnssNameList[i]);
    }
    EXPECT_EQ(oc.from_name[4], GNSS_TYPE_PX1105R);
}

TEST(ImuRateBoardParity, FcAndOcLimitEveryReceiverAlike) {
    const GnssTypeView& fc = fcGnssTypeView();
    const GnssTypeView& oc = ocGnssTypeView();
    for (int t = 0; t < GnssTypeView::kTypes; ++t)
        for (int l = 0; l < GnssTypeView::kLogs; ++l)
            EXPECT_EQ(fc.limit[t][l], oc.limit[t][l]) << "type " << t << ", log " << int(kGnssLogList[l]);
    // the PX1105R with the detailed log stops at 3840 Hz on a board that
    // flies 7680 (imuRateMaxForGnss), on the OC as on the FC
    if (fcImuRateMaxHz() > IMU_RATE_MAX_HZ_MOSAIC)
        EXPECT_EQ(oc.limit[GNSS_TYPE_PX1105R][0], IMU_RATE_MAX_HZ_MOSAIC);
}
