// PidConfigGate.h — the roll PID config (cmd 13, PIDConfigData) acceptance
// policy shared by the FC (which applies the gains to both roll PIDs and saves
// them) and the OC (which caches them for the readback both apps adopt).
//
// #1727: the FC took kp, ki, kd, min_cmd and max_cmd with no check, from the
// config frame and from NVS at every boot. A sign slip in the limits (min
// above max) or a NaN pins all four fins from the first INFLIGHT control tick.

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "PidConfigGate.h"

namespace
{
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kInf = std::numeric_limits<float>::infinity();
}  // namespace

TEST(PidConfigGate, TheFlightDefaultsAndOrdinaryTunesPass)
{
    EXPECT_EQ(pidConfigRc(0.12f, 0.01f, 0.0f, -20.0f, 20.0f), PID_CONFIG_OK);   // config.h
    EXPECT_EQ(pidConfigRc(0.04f, 0.001f, 0.0003f, -20.0f, 20.0f), PID_CONFIG_OK);  // the OC's cache default
    EXPECT_EQ(pidConfigRc(1.5f, 0.2f, 0.05f, -8.0f, 12.0f), PID_CONFIG_OK);   // asymmetric limits
    EXPECT_TRUE(pidConfigSane(0.12f, 0.01f, 0.0f, -20.0f, 20.0f));
}

TEST(PidConfigGate, ZeroGainsPass)
{
    // ki = kd = 0 are ordinary tunes, and all three at 0 hold the fins
    // neutral without turning roll control off.
    EXPECT_EQ(pidConfigRc(0.0f, 0.0f, 0.0f, -20.0f, 20.0f), PID_CONFIG_OK);
    EXPECT_EQ(pidConfigRc(0.1f, 0.0f, 0.0f, -20.0f, 20.0f), PID_CONFIG_OK);
}

TEST(PidConfigGate, ANonFiniteValueAnywhereIsRefusedAndNamed)
{
    const float vals[5] = {0.12f, 0.01f, 0.0f, -20.0f, 20.0f};
    for (int i = 0; i < 5; ++i)
    {
        for (float bad : {kNaN, kInf, -kInf})
        {
            float v[5] = {vals[0], vals[1], vals[2], vals[3], vals[4]};
            v[i] = bad;
            EXPECT_EQ(pidConfigRc(v[0], v[1], v[2], v[3], v[4]), PID_CONFIG_REJ_NONFINITE)
                << "field " << i << " = " << bad;
        }
    }
}

TEST(PidConfigGate, ANegativeGainIsRefused)
{
    EXPECT_EQ(pidConfigRc(-0.12f, 0.01f, 0.0f, -20.0f, 20.0f), PID_CONFIG_REJ_NEGATIVE);
    EXPECT_EQ(pidConfigRc(0.12f, -0.01f, 0.0f, -20.0f, 20.0f), PID_CONFIG_REJ_NEGATIVE);
    EXPECT_EQ(pidConfigRc(0.12f, 0.01f, -0.001f, -20.0f, 20.0f), PID_CONFIG_REJ_NEGATIVE);
}

TEST(PidConfigGate, LimitsMustStraddleZero)
{
    // The issue's sign slip: min 20, max -20. constrain() then returns 20
    // for every input, a fixed deflection on all four fins.
    EXPECT_EQ(pidConfigRc(0.12f, 0.01f, 0.0f, 20.0f, -20.0f), PID_CONFIG_REJ_LIMITS);
    // Both one side of zero: a standing deflection the loop cannot take back.
    EXPECT_EQ(pidConfigRc(0.12f, 0.01f, 0.0f, 5.0f, 20.0f), PID_CONFIG_REJ_LIMITS);
    EXPECT_EQ(pidConfigRc(0.12f, 0.01f, 0.0f, -20.0f, -5.0f), PID_CONFIG_REJ_LIMITS);
    // An edge at zero: the loop can push one way only.
    EXPECT_EQ(pidConfigRc(0.12f, 0.01f, 0.0f, 0.0f, 20.0f), PID_CONFIG_REJ_LIMITS);
    EXPECT_EQ(pidConfigRc(0.12f, 0.01f, 0.0f, -20.0f, 0.0f), PID_CONFIG_REJ_LIMITS);
    EXPECT_EQ(pidConfigRc(0.12f, 0.01f, 0.0f, 0.0f, 0.0f), PID_CONFIG_REJ_LIMITS);
}

TEST(PidConfigGate, ALimitPastAQuarterTurnIsRefusedAndOneAtItPasses)
{
    EXPECT_EQ(pidConfigRc(0.12f, 0.01f, 0.0f, -PID_CMD_LIMIT_MAX_DEG, PID_CMD_LIMIT_MAX_DEG),
              PID_CONFIG_OK);
    EXPECT_EQ(pidConfigRc(0.12f, 0.01f, 0.0f, -90.5f, 20.0f), PID_CONFIG_REJ_LIMITS);
    EXPECT_EQ(pidConfigRc(0.12f, 0.01f, 0.0f, -20.0f, 1500.0f), PID_CONFIG_REJ_LIMITS);  // a pulse in the deg field
}

TEST(PidConfigGate, NonFiniteIsNamedBeforeTheOtherRules)
{
    // A NaN fails every comparison, so without the first test it would be
    // reported as a limit or gain problem.
    EXPECT_EQ(pidConfigRc(-1.0f, 0.0f, 0.0f, kNaN, 20.0f), PID_CONFIG_REJ_NONFINITE);
    EXPECT_EQ(pidConfigRc(kNaN, 0.0f, 0.0f, 20.0f, -20.0f), PID_CONFIG_REJ_NONFINITE);
}

TEST(PidConfigGate, EveryCodeHasAName)
{
    EXPECT_STREQ(pidConfigRcName(PID_CONFIG_OK), "ok");
    EXPECT_STREQ(pidConfigRcName(PID_CONFIG_REJ_NONFINITE), "non-finite value");
    EXPECT_STREQ(pidConfigRcName(PID_CONFIG_REJ_NEGATIVE), "negative gain");
    EXPECT_STRNE(pidConfigRcName(PID_CONFIG_REJ_LIMITS), "unknown");
    EXPECT_STREQ(pidConfigRcName(static_cast<PidConfigRc>(99)), "unknown");
}
