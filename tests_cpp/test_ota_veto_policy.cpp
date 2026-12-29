// May an update start or finish now? In flight and with the pyro arm line up:
// no. On the bench with the rocket on: yes, or no update could ever run.

#include <gtest/gtest.h>
#include <string>

#include "ota_veto_policy.h"

using namespace OtaVetoPolicy;

TEST(OtaVetoPolicy, ARocketThatIsOnAtTheBenchTakesTheUpdate) {
    Inputs in;
    in.fc_frame_fresh = true;
    EXPECT_EQ(decide(in), Refusal::None);
    EXPECT_EQ(token(decide(in)), nullptr);
}

TEST(OtaVetoPolicy, ABoardWithItsFlightComputerOffTakesTheUpdate) {
    EXPECT_EQ(decide(Inputs{}), Refusal::None);
}

TEST(OtaVetoPolicy, InFlightRefuses) {
    Inputs in;
    in.inflight_hold = true;
    EXPECT_EQ(decide(in), Refusal::InFlight);
    in = Inputs{};
    in.restore_wait = true;   // restarted in flight, flight computer not heard yet
    EXPECT_EQ(decide(in), Refusal::InFlight);
    // Both apps' tests know this token (#1106).
    EXPECT_EQ(std::string(token(Refusal::InFlight)), "inflight_refused");
}

TEST(OtaVetoPolicy, TheArmLineRefuses) {
    Inputs in;
    in.fc_frame_fresh = true;
    in.fc_says_armed  = true;
    EXPECT_EQ(decide(in), Refusal::PyroArmed);
    EXPECT_EQ(std::string(token(Refusal::PyroArmed)), "pyro_armed");
}

TEST(OtaVetoPolicy, ATestFireRefusesBeforeTheFlightComputerReportsIt) {
    // Consent goes up the moment the fire is staged; the flight computer's
    // frame that shows the arm line comes later.
    Inputs in;
    in.fc_frame_fresh = true;
    in.consent_up     = true;
    EXPECT_EQ(decide(in), Refusal::PyroArmed);
}

TEST(OtaVetoPolicy, AnOldArmedFrameDoesNotLockTheUpdateOut) {
    // A flight computer that stopped talking may need exactly this update.
    Inputs in;
    in.fc_frame_fresh = false;
    in.fc_says_armed  = true;
    EXPECT_EQ(decide(in), Refusal::None);
}

TEST(OtaVetoPolicy, InFlightIsTheReasonGivenWhenBothHold) {
    Inputs in;
    in.inflight_hold = in.fc_frame_fresh = in.fc_says_armed = in.consent_up = true;
    EXPECT_EQ(decide(in), Refusal::InFlight);
}
