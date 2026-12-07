#pragma once
#include <stdint.h>

// #1715: on a restore boot, when the LoRa radio comes up.
//
// After an OC reset in flight, the OC releases OC_ARM_EN (in series with the
// FC's arm) and raises it again only from loop_oc's serviceArmConsent(), once
// it has parsed an INFLIGHT frame. The FC cannot sense consent: a charge it
// fires while consent is low meets an open arm stage, and the channel is
// latched Done with no retry. The likeliest cause of an OC reset in flight is
// the primary charge's current or shock, so the backup fired a second or two
// later was the one lost.
//
// initPeripherals() runs on loop_oc and used to bring up the logger, then the
// LoRa radio, and only then the I2S parser. The radio's begin alone can hold
// the task for up to 2.5 s (the UART modem's probe). So on a restore boot the
// parser starts before the radio, and the radio waits until loop_oc has heard
// the FC and serviced consent, or until kMaxDeferMs, so a silent FC (one that
// rebooted too) cannot keep the downlink off.
//
// What this does not change: consent still waits for the FC's own INFLIGHT
// (owner's decision, 2026-12-01: nothing raises it from the OC's memory of the
// flight), and the boot delay and the NAND re-seed still come before the
// parser. The boot log stamps "FC heard" and the radio's start, which is how a
// bench restore measures the window that is left.
//
// Pure, so tests_cpp/test_restore_radio_defer_policy.cpp pins it.
namespace RestoreRadioDefer {

inline constexpr uint32_t kMaxDeferMs = 3000;

inline bool due(bool fc_heard, uint32_t deferred_ms)
{
    return fc_heard || deferred_ms >= kMaxDeferMs;
}

}  // namespace RestoreRadioDefer
