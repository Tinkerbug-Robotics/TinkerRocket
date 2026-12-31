#pragma once

#include <stddef.h>
#include <stdint.h>

#include "RocketComputerTypes.h"

// The owner's mark on a command sent by radio (#2157): four bytes behind the
// payload, made from the owner code (OwnerGate.h, radioMark).
//
//   [0xCA][network][rocket][next channel][command][length][payload...][mark 4]
//
// It stops accidents: a base station that happens to share the network ID does
// not move this rocket's channel or test its pyros. It is the same four bytes
// every time, so it does not stop somebody who records and repeats it.
//
//   - A rocket without a mark takes every command on its network, as before.
//     Bytes behind the payload have always been ignored, so an older rocket
//     takes a marked command too.
//   - A rocket with a mark drops a command without that mark before it counts as
//     heard. It then behaves as if no base station were there: on the ground it
//     goes looking for one at the meeting point.
//
// The base station's half is Queue::push in bs_uplink_queue.h.
// Pure: tests_cpp/test_lora_uplink_mark.cpp.

namespace lora_uplink_mark {

inline constexpr size_t kHeaderBytes = 6;

enum class Verdict : uint8_t
{
    Ok,
    Short,        // less than its own length byte says: a broken frame
    OtherOwner,   // no mark behind it, or not ours
};

// A frame of this rocket's network, addressed to it. mark 0 = this rocket has
// none.
inline Verdict check(const uint8_t* rx, size_t rx_len, uint32_t mark)
{
    if (rx == nullptr || rx_len < kHeaderBytes) return Verdict::Short;
    const size_t end = kHeaderBytes + rx[5];
    if (rx_len < end) return Verdict::Short;
    if (mark == 0) return Verdict::Ok;
    if (rx_len < end + LORA_UPLINK_MARK_BYTES) return Verdict::OtherOwner;
    uint32_t got = 0;
    for (size_t i = 0; i < LORA_UPLINK_MARK_BYTES; ++i) got |= (uint32_t)rx[end + i] << (8 * i);
    return got == mark ? Verdict::Ok : Verdict::OtherOwner;
}

}  // namespace lora_uplink_mark
