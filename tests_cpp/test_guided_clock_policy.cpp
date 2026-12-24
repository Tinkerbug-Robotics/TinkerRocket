// #1786: when flight stabilization comes back after a drop-out, the guided branch's step
// starts over (flight_computer/main/guided_clock_policy.h), for the flight stabilization
// law and the roll PID alike.
//
// The guided branch of the INFLIGHT servo block took the flight stabilization law's step
// from the time since its last pass, and its roll PID took its own from the
// time since its last call. The first guided pass after a drop-out (an
// unhealthy filter, a stale IMU) stepped by the whole outage, so the roll
// PID's I term jumped by Ki * error * outage and kept it.
//
// These tests run the rule, and a model of the guided branch, in main.cpp's
// order, with the real TR_PID at the flight settings (config.h: KP 0.12, KI
// 0.01, KD 0, +/-20 deg, integral separation 200 deg/s, D filter 10 Hz) and
// the flight loop's 1 kHz.

#include <gtest/gtest.h>
#include <Arduino.h>  // host shim: setMockMicros()

#include <cstdint>

#include "TR_PID.h"
#include "guided_clock_policy.h"

namespace {

constexpr float kLoopS = 0.001f;        // config::FLIGHT_LOOP_UPDATE_RATE 1000
constexpr uint32_t kLoopUs = 1000;

TR_PID flightPid(float kd = 0.0f)
{
    TR_PID p(0.12f, 0.01f, kd, 20.0f, -20.0f);
    p.setIntegralSeparationThreshold(200.0f);
    p.setDerivativeFilterCutoffHz(10.0f);
    return p;
}

TEST(GuidedClock, theStepIsTheTimeSinceTheLastGuidedPass)
{
    EXPECT_FLOAT_EQ(GuidedClock::stepS(true, 2001000, 2000000, kLoopS), 0.001f);
    EXPECT_FLOAT_EQ(GuidedClock::stepS(true, 2001250, 2000000, kLoopS), 0.00125f) << "a slow pass, as it ran";
}

TEST(GuidedClock, theLoopsPeriodWhenTheLastPassWasNotGuided)
{
    EXPECT_FLOAT_EQ(GuidedClock::stepS(false, 5000000, 2000000, kLoopS), kLoopS) << "after a 3 s drop-out";
    EXPECT_FLOAT_EQ(GuidedClock::stepS(false, 5000000, 0, kLoopS), kLoopS) << "the first guided pass";
}

TEST(GuidedClock, theMicrosecondWrap)
{
    EXPECT_FLOAT_EQ(GuidedClock::stepS(true, 0u, 0xFFFFFC18u, kLoopS), 0.001f);
}

// main.cpp's guided branch, either way: `fixed` is this PR's, else the code
// before it (the step since the last guided pass, whatever came between, and
// the roll PID on its own clock).
struct Guided
{
    explicit Guided(bool fix, float kd = 0.0f) : fixed(fix), pid(flightPid(kd)) {}

    bool     fixed;
    TR_PID   pid;
    bool     flight_stabilization_active = false;
    uint32_t prev_us = 0;
    uint32_t now_us = 1000000;
    float    last_step_s = 0.0f;   // what flight_stabilization.update() got
    float    last_roll_cmd = 0.0f;

    void guidedPass(float roll_rate_dps)
    {
        now_us += kLoopUs;
        if (fixed)
        {
            const bool resumed = !flight_stabilization_active;
            last_step_s = GuidedClock::stepS(flight_stabilization_active, now_us, prev_us, kLoopS);
            prev_us = now_us;
            if (resumed) pid.restartDerivative(-roll_rate_dps);
            last_roll_cmd = pid.computePID(0.0f, -roll_rate_dps, last_step_s);
        }
        else
        {
            last_step_s = (prev_us > 0) ? static_cast<float>(now_us - prev_us) / 1e6f : 0.002f;
            prev_us = now_us;
            setMockMicros(now_us);
            last_roll_cmd = pid.computePID(0.0f, -roll_rate_dps);
        }
        flight_stabilization_active = true;
    }
    // the roll-only branch, the stale-IMU branch, the restore hold, servo
    // control off: no guided pass, and flight_stabilization_active cleared
    void otherPass()
    {
        now_us += kLoopUs;
        flight_stabilization_active = false;
    }
    void dropOut(double seconds)
    {
        for (int i = 0; i < static_cast<int>(seconds * 1000.0 + 0.5); ++i) otherPass();
    }
};

// steady guided coast at 10 deg/s of roll: the I term holds about 0.2 deg
void coast(Guided& g, int passes = 2000)
{
    for (int i = 0; i < passes; ++i) g.guidedPass(10.0f);
}

TEST(GuidedClock, aDropOutNoLongerStepsTheRollFin)
{
    // a stale IMU for 3 s, the airframe rolling at 100 deg/s at the return
    for (bool fixed : {false, true})
    {
        Guided g(fixed);
        coast(g);
        // the same PID, stepped by one loop period: what a 1 ms step gives
        TR_PID ref = g.pid;
        g.dropOut(3.0);
        g.guidedPass(100.0f);
        const float one_step = ref.computePID(0.0f, -100.0f, kLoopS);
        if (fixed)
        {
            EXPECT_NEAR(g.last_roll_cmd, one_step, 1e-4f) << "the return steps by 1 ms";
        }
        else
        {
            // KI * 100 deg/s * 3 s: the issue's +3 deg
            EXPECT_NEAR(g.last_roll_cmd - one_step, 0.01f * 100.0f * 3.0f, 0.01f) << "before";
        }
    }
}

TEST(GuidedClock, theTrimIsKeptAcrossTheDropOut)
{
    Guided g(true);
    coast(g, 5000);
    const float before = g.last_roll_cmd;   // P 1.2 + I about 0.5 at 10 deg/s
    g.dropOut(3.0);
    g.guidedPass(10.0f);
    EXPECT_NEAR(g.last_roll_cmd, before, 2e-4f) << "the same rate returns the same command";
}

TEST(GuidedClock, theFlightStabilizationLawStepsByTheLoopsPeriodOnTheReturn)
{
    for (bool fixed : {false, true})
    {
        Guided g(fixed);
        coast(g);
        g.dropOut(0.3);   // a raw filter's restart
        g.guidedPass(10.0f);
        if (fixed)
            EXPECT_FLOAT_EQ(g.last_step_s, kLoopS);
        else
            EXPECT_NEAR(g.last_step_s, 0.301f, 1e-6f) << "before: the whole outage";
        g.guidedPass(10.0f);
        EXPECT_FLOAT_EQ(g.last_step_s, kLoopS) << "then the true step";
    }
}

TEST(GuidedClock, aDerivativeSetFromTheAppDoesNotKickOnTheReturn)
{
    // KD is 0 by default, but the app sets it. A 1 ms step on a derivative
    // memory from before the drop-out would read the whole change in rate
    // over the gap as one millisecond's.
    constexpr float kKd = 0.002f;
    Guided g(true, kKd);
    coast(g);
    TR_PID no_restart = g.pid;   // the 1 ms step without the derivative's restart
    TR_PID ref = g.pid;
    g.dropOut(3.0);
    g.guidedPass(100.0f);
    ref.restartDerivative(-100.0f);
    EXPECT_NEAR(g.last_roll_cmd, ref.computePID(0.0f, -100.0f, kLoopS), 1e-4f);
    const float kicked = no_restart.computePID(0.0f, -100.0f, kLoopS);
    EXPECT_GT(kicked - g.last_roll_cmd, 5.0f)
        << "without it: Kd * 90 deg/s / 1 ms through the 10 Hz filter, about 10.6 deg of D, "
           "which pins the command at the 20 deg clamp, about 8 deg more";
}

TEST(GuidedClock, aSimEarlierInThePowerCycleLeavesNoStaleStep)
{
    // flight stabilization engaged in a sim; the sim's reset and the launch clear
    // flight_stabilization_active and reset the PID; ten minutes on the pad
    for (bool fixed : {false, true})
    {
        Guided g(fixed);
        coast(g);
        g.flight_stabilization_active = false;   // resetFlightStateForSim(), enterInflight()
        g.pid.reset();               // enterInflight()
        g.now_us += 600u * 1000000u;
        g.guidedPass(10.0f);
        if (fixed)
            EXPECT_FLOAT_EQ(g.last_step_s, kLoopS);
        else
            EXPECT_NEAR(g.last_step_s, 600.001f, 0.01f) << "before: the pad wait";
        EXPECT_EQ(g.last_roll_cmd, 0.0f) << "a fresh PID's first call, either way";
    }
}

}  // namespace
