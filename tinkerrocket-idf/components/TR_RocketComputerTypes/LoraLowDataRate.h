#pragma once

#include <stdint.h>

// When the radios use LoRa's low data rate mode ("low data rate optimisation").
//
// In this mode a symbol carries two bits fewer and the receiver puts up with
// far more frequency drift inside a frame. The frames get longer. Both ends must
// agree: a receiver set the other way hears the frame, and its CRC fails.
//
// The chip maker asks for it from 16 ms a symbol. The LLCC68 has no such
// setting; its longest symbol is 4.1 ms, at SF9/BW125, SF10/BW250 and
// SF11/BW500. A hopping rocket takes listening turns there (LoraHopSchedule.h),
// and the turns are what makes the drift show: the transmitters cool down in a
// turn and warm up again in the frame after it. On the bench on 2026-12-29 at
// SF10/BW250 and 22 dBm on both ends, 109 of 639 frames came in damaged, 108 of
// them the first after a turn, and the further off frequency the more often. At
// 10 dBm it was 0 of 322.
//
// So the mode is on at SF10/BW250 too: with it, 0 of 642 at 22 dBm the same
// day, and the drift was no smaller. The FAST frame then takes 386 ms, just
// under the 390 a channel may carry (LORA_HOP_DWELL_BUDGET_MS): one byte more in
// that frame and hopping is gone at this setting.
//
// Not at the other two, where the same damage is likely but not measured:
//   SF9/BW125   the frame would take 427 ms, and hopping would be gone.
//   SF11/BW500  hopping would do (366 ms), but on one channel the pause between
//               two frames would shrink from 196 to 134 ms, and the shortest
//               command takes 140: the base station's heartbeats, which get
//               through there today, would not.
// SF9/BW250 in Taiwan and Hong Kong has listening turns as well, and no room.
//
// One rule for the radio (TR_LoRa_Comms) and for the airtime (loraTimeOnAirMs).
// The apps and Data_Analysis/analyze_bs_multi_rocket.py carry copies of it.
static inline bool loraLowDataRate(uint8_t sf, float bw_khz)
{
    if (bw_khz <= 0.0f) return false;
    if ((float)(1u << sf) / bw_khz >= 16.0f) return true;
    // With a tolerance: the bandwidth comes as a float from the wire.
    return sf == 10 && bw_khz > 249.5f && bw_khz < 250.5f;
}
