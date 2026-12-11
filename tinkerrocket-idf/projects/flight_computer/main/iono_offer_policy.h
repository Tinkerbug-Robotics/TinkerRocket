#pragma once

#include <stdint.h>

#include "RocketComputerTypes.h"

// The broadcast ionosphere on its own (BLE 84 -> IONO_SET_PENDING).
//
// The app reads the GPS broadcast (Klobuchar) ionosphere from NOAA's daily
// navigation file. It used to reach the rocket only inside a pad calibration
// (BLE 75), so a rocket whose owner calibrated the gyro at home, or not at
// all, flew with an old set or none, and the raw-GNSS filter fell back to its
// pad survey. Now the app offers the set it holds whenever the rocket's 0xD0
// status shows an older one, and the flight computer stores it here without
// opening the gyro/accel window or restarting the pad average.
//
// Stored only:
//   - on the ground: never once launch is detected or in flight. The NVS
//     write and the raw filter's switch of ionosphere have no place there;
//   - when the offered set is newer than the one stored, by its file's date.
//     A second phone holding an older file never replaces a newer set, and a
//     repeated offer of the same day costs no NVS write.
// A pad calibration (BLE 75) still stores whatever set it carries, as before.
//
// Pure so it is host-testable (tests_cpp/test_iono_offer_policy.cpp).
namespace IonoOfferPolicy {

// Why an offered set is not stored, or nullptr to store it. Days are the
// navigation file's date, days since 1980-01-06; 0 is "no set".
inline const char* refusal(RocketState state, bool launch_flag,
                           uint16_t offered_day, uint16_t stored_day)
{
    if (launch_flag || state == INFLIGHT) return "launched";
    if (offered_day == 0)                 return "no set offered";
    if (offered_day <= stored_day)        return "not newer than the stored set";
    return nullptr;
}

}  // namespace IonoOfferPolicy
