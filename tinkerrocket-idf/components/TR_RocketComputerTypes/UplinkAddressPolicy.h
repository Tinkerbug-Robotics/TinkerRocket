#pragma once
#include <stdint.h>

// #1724: the uplink commands that act on one rocket's pyro channels are never
// for every rocket.
//
// An uplink is addressed to one rocket id or to the broadcast id 0xFF, and the
// out computer accepts both (serviceLoRaUplink). For most commands a broadcast
// is the point: a camera toggle, a channel hop. For the pyro continuity test
// (35, a momentary arm, read and disarm) and the stand-back test fire (36) it
// is never wanted: several rockets can share one base-station network (the
// three-rocket setup), and a 36 sent to 0xFF queues that channel to fire on
// every one of them that has its rail on. The apps never send these as a
// broadcast, but neither the base station's relay (BLE cmd 50, which passes
// the app's target through) nor the out computer checked, so a bug upstream
// was all it took. Both now refuse:
//   - the out computer runs 35/36 only when the uplink names its own id;
//   - the base station relays 35/36 only to a single rocket's id.
//
// The BLE path to the out computer has no address (the phone is connected to
// one rocket) and is unchanged.
//
// Pure, so tests_cpp/test_uplink_address_policy.cpp pins it.
namespace UplinkAddressPolicy {

inline constexpr uint8_t kBroadcastRid = 0xFF;

// The commands that must name one rocket.
inline bool mustNameOneRocket(uint8_t cmd)
{
    return cmd == 35 || cmd == 36;
}

// The out computer: refuse `cmd` unless the uplink named this rocket.
inline bool refuseOnRocket(uint8_t cmd, uint8_t target_rid, uint8_t own_rid)
{
    return mustNameOneRocket(cmd) && target_rid != own_rid;
}

// The base station: refuse to relay `cmd` to anything but one rocket's id
// (0 is no rocket; 0xFF is every rocket).
inline bool refuseRelay(uint8_t cmd, uint8_t target_rid)
{
    return mustNameOneRocket(cmd) && (target_rid == 0 || target_rid == kBroadcastRid);
}

}  // namespace UplinkAddressPolicy
