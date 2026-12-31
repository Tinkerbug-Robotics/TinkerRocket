// roll_tuning_bounds.h — the bounds the FC takes the app's roll-control and
// flight stabilization tuning values within, asked by the config frames and (#1727) by
// the boot's NVS load alike. The values are the frames' bounds as they were;
// what is new is that a stored value outside them is refused at boot too.

#include <gtest/gtest.h>

#include <limits>

#include "roll_tuning_bounds.h"

namespace
{
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kInf = std::numeric_limits<float>::infinity();

// The bound's edges, both sides, and the non-finite values.
void expectBounds(bool (*ok)(float), float lo, bool lo_in, float hi, const char* name)
{
    EXPECT_EQ(ok(lo), lo_in) << name << " at its low edge " << lo;
    EXPECT_FALSE(ok(lo - 0.001f)) << name << " under " << lo;
    EXPECT_TRUE(ok(hi)) << name << " at its high edge " << hi;
    EXPECT_FALSE(ok(hi + 0.01f)) << name << " over " << hi;
    EXPECT_TRUE(ok(0.5f * (lo + hi))) << name << " mid-range";
    EXPECT_FALSE(ok(kNaN)) << name << " NaN";
    EXPECT_FALSE(ok(kInf)) << name << " +inf";
    EXPECT_FALSE(ok(-kInf)) << name << " -inf";
}
}  // namespace

TEST(RollTuningBounds, TheAngleLoopBounds)
{
    expectBounds(roll_tuning::rateCapOk, 0.0f, false, 2000.0f, "rate cap");
    expectBounds(roll_tuning::kpAngleOk, 0.0f, false, 100.0f, "kp angle");
    expectBounds(roll_tuning::integralSepOk, 0.0f, true, 2000.0f, "integral separation");   // 0 turns it off
}

TEST(RollTuningBounds, TheFlightStabilizationBounds)
{
    expectBounds(roll_tuning::navGainOk, 0.0f, false, 20.0f, "nav gain");
    expectBounds(roll_tuning::maxAccelOk, 0.0f, false, 200.0f, "max accel");
    expectBounds(roll_tuning::accelToFinOk, 0.0f, false, 100.0f, "accel to fin");
    expectBounds(roll_tuning::maxFinOk, 0.0f, false, 60.0f, "max fin");
    expectBounds(roll_tuning::minSpeedOk, 0.0f, true, 200.0f, "min speed");   // 0: no speed hold
    expectBounds(roll_tuning::kpPosOk, 0.0f, false, 10.0f, "station-keep kp");
    expectBounds(roll_tuning::kdVelOk, 0.0f, false, 10.0f, "station-keep kd");   // 0 refused: undamped
}

// The additions to the guided fin command: 0 is "off", so it is taken.
TEST(RollTuningBounds, TheRateTiltBounds)
{
    expectBounds(roll_tuning::gainFallSpeedOk, 20.0f, true, 400.0f, "gain fall speed");
    EXPECT_TRUE(roll_tuning::gainFallSpeedOk(0.0f));    // off
    EXPECT_FALSE(roll_tuning::gainFallSpeedOk(5.0f));   // would leave no gain at all in flight
    EXPECT_FALSE(roll_tuning::gainFallSpeedOk(-80.0f));
    expectBounds(roll_tuning::rateDampOk, 0.0f, true, 200.0f, "rate damping");
    expectBounds(roll_tuning::boostTiltOk, 0.0f, true, 200.0f, "boost tilt hold");
    expectBounds(roll_tuning::finPulseOk, 0.0f, true, 15.0f, "fin pulse");
}
