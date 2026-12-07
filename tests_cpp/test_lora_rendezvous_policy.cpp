// Fixed Channel after a one-sided restart.
//
// Both ends start every power-on on the rendezvous preset (#136); a channel
// picked after a Frequency Scan (cmd 10) lasts until one of them restarts.
// Before these rules, in Fixed Channel:
//   * a rocket restarted alone came up on rendezvous while the base station
//     stayed on the picked channel with its silence recovery switched off, so
//     the link stayed down until the base station restarted too;
//   * a base station restarted alone came up on rendezvous; the rocket found
//     it there on its slow-rendezvous visit, but the uplink sent it straight
//     back to the picked channel, so the link came and went every 30 s.
// The rules live in RocketComputerTypes.h; main.cpp on each end only wires
// them to its state, so the decisions are tested here.

#include <gtest/gtest.h>

#include <cmath>

#include "RocketComputerTypes.h"

namespace {

constexpr float   kPickedMHz = 911.5f;   // a channel picked after a scan
constexpr uint8_t kHeartbeat = LORA_CMD_HEARTBEAT;

bool sessionIsRendezvous(float f, uint8_t sf = LORA_FACTORY_RENDEZVOUS_SF,
                         float bw = LORA_FACTORY_RENDEZVOUS_BW_KHZ,
                         uint8_t cr = LORA_FACTORY_RENDEZVOUS_CR)
{
    return loraIsRendezvousPreset(f, sf, bw, cr);
}

}  // namespace

// ---------------------------------------------------------------------------
// loraIsRendezvousPreset
// ---------------------------------------------------------------------------

TEST(LoraRendezvousPreset, TheFactoryPresetIsRendezvous) {
    EXPECT_TRUE(loraIsRendezvousPreset(LORA_FACTORY_RENDEZVOUS_MHZ,
                                       LORA_FACTORY_RENDEZVOUS_SF,
                                       LORA_FACTORY_RENDEZVOUS_BW_KHZ,
                                       LORA_FACTORY_RENDEZVOUS_CR));
}

TEST(LoraRendezvousPreset, A915BuiltFromTheScanGridStillCounts) {
    // The app builds a pick as start + i * step in Float; 902 + 26 * 0.5.
    const float f = 902.0f + 26.0f * 0.5f;
    EXPECT_TRUE(sessionIsRendezvous(f));
}

TEST(LoraRendezvousPreset, AnyOtherChannelOrModulationIsNot) {
    EXPECT_FALSE(sessionIsRendezvous(kPickedMHz));
    EXPECT_FALSE(sessionIsRendezvous(915.125f));        // the next 250 kHz channel
    EXPECT_FALSE(sessionIsRendezvous(915.0f, 9));       // SF differs
    EXPECT_FALSE(sessionIsRendezvous(915.0f, 8, 125.0f));
    EXPECT_FALSE(sessionIsRendezvous(915.0f, 8, 250.0f, 6));
}

TEST(LoraRendezvousPreset, CorruptValuesAreNeverRendezvous) {
    EXPECT_FALSE(sessionIsRendezvous(NAN));
    EXPECT_FALSE(sessionIsRendezvous(915.0f, 8, NAN));
    EXPECT_FALSE(sessionIsRendezvous(INFINITY));
}

// ---------------------------------------------------------------------------
// bsSilenceRecoveryAllowed
// ---------------------------------------------------------------------------

TEST(BsSilenceRecovery, HoppingAlwaysRecoversAsBefore) {
    EXPECT_TRUE(bsSilenceRecoveryAllowed(/*hop_disabled=*/false, /*on_rdv=*/true));
    EXPECT_TRUE(bsSilenceRecoveryAllowed(false, false));
}

TEST(BsSilenceRecovery, FixedChannelOnRendezvousStaysOff) {
    // #136/#150: a restarted rocket is already where the base station is.
    EXPECT_FALSE(bsSilenceRecoveryAllowed(/*hop_disabled=*/true, /*on_rdv=*/true));
}

TEST(BsSilenceRecovery, FixedChannelOnAPickedChannelLooksOnRendezvous) {
    EXPECT_TRUE(bsSilenceRecoveryAllowed(true, sessionIsRendezvous(kPickedMHz)));
    // A changed SF on 915 also leaves a restarted rocket unheard.
    EXPECT_TRUE(bsSilenceRecoveryAllowed(true, sessionIsRendezvous(915.0f, 9)));
}

// ---------------------------------------------------------------------------
// rocketAdoptRendezvousOnUplink
// ---------------------------------------------------------------------------

TEST(RocketRendezvousAdopt, AHeartbeatDuringAVisitKeepsTheRocketThere) {
    EXPECT_TRUE(rocketAdoptRendezvousOnUplink(/*visit=*/true,
                                              sessionIsRendezvous(kPickedMHz),
                                              kHeartbeat,
                                              /*locked=*/false, /*hopping=*/false));
}

TEST(RocketRendezvousAdopt, EveryUplinkButCmd10Counts) {
    for (int cmd = 0; cmd <= 255; ++cmd)
    {
        const bool adopt = rocketAdoptRendezvousOnUplink(true, false, (uint8_t)cmd,
                                                         false, false);
        EXPECT_EQ(adopt, cmd != LORA_CMD_RECONFIGURE) << "cmd " << cmd;
    }
}

TEST(RocketRendezvousAdopt, ACmd10NamesItsOwnChannel) {
    // The base station's recovery moves a restarted rocket home with a cmd 10
    // sent on rendezvous; adopting rendezvous then would undo it.
    EXPECT_FALSE(rocketAdoptRendezvousOnUplink(true, false, LORA_CMD_RECONFIGURE,
                                               false, false));
}

TEST(RocketRendezvousAdopt, HeardOnTheSavedChannelChangesNothing) {
    EXPECT_FALSE(rocketAdoptRendezvousOnUplink(/*visit=*/false, false, kHeartbeat,
                                               false, false));
}

TEST(RocketRendezvousAdopt, AlreadyOnRendezvousNeedsNoAdoption) {
    EXPECT_FALSE(rocketAdoptRendezvousOnUplink(true, /*saved_is_rdv=*/true,
                                               kHeartbeat, false, false));
}

TEST(RocketRendezvousAdopt, NeverInFlightOrWhileHopping) {
    EXPECT_FALSE(rocketAdoptRendezvousOnUplink(true, false, kHeartbeat,
                                               /*locked=*/true, false));
    EXPECT_FALSE(rocketAdoptRendezvousOnUplink(true, false, kHeartbeat,
                                               false, /*hopping=*/true));
}

// ---------------------------------------------------------------------------
// The restart cases, end to end at the decision level
// ---------------------------------------------------------------------------

TEST(FixedChannelRestart, RocketRestartedAloneIsFoundAndMovedBack) {
    // Base station: session on the picked channel, hears nothing -> recovery
    // runs, Phase A on rendezvous, and its push home is a cmd 10.
    const bool bs_on_rdv = sessionIsRendezvous(kPickedMHz);
    ASSERT_TRUE(bsSilenceRecoveryAllowed(/*hop_disabled=*/true, bs_on_rdv));
    // Rocket: booted onto rendezvous, so its saved channel IS rendezvous and
    // it is not visiting; it applies the cmd 10 and adopts nothing.
    EXPECT_FALSE(rocketAdoptRendezvousOnUplink(false, true, LORA_CMD_RECONFIGURE,
                                               false, false));
}

TEST(FixedChannelRestart, BaseStationRestartedAloneKeepsTheRocketOnRendezvous) {
    // Base station: booted onto rendezvous, so recovery stays off; it just
    // listens and heartbeats the rocket once it hears it.
    ASSERT_FALSE(bsSilenceRecoveryAllowed(true, sessionIsRendezvous(915.0f)));
    // Rocket: still on the picked channel, visits rendezvous after 15 s with
    // no uplink and hears the heartbeat there -> stays.
    ASSERT_TRUE(rocketAdoptRendezvousOnUplink(true, sessionIsRendezvous(kPickedMHz),
                                              kHeartbeat, false, false));
    // After adopting, its saved channel is rendezvous: nothing more moves.
    EXPECT_FALSE(rocketAdoptRendezvousOnUplink(true, sessionIsRendezvous(915.0f),
                                               kHeartbeat, false, false));
}

TEST(FixedChannelRestart, BothOnRendezvousIsTheOldSteadyState) {
    EXPECT_FALSE(bsSilenceRecoveryAllowed(true, sessionIsRendezvous(915.0f)));
    EXPECT_FALSE(rocketAdoptRendezvousOnUplink(false, true, kHeartbeat, false, false));
}
