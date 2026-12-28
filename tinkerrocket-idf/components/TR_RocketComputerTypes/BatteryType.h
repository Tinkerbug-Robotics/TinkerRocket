#pragma once

#include <math.h>
#include <stdint.h>

#include "RocketComputerTypes.h"

// What the 2S pack is, and how each kind is judged (#2157, owner 2026-12-28).
//
// The out computer measures the pack, so the setting (BLE cmd 88, a rocket's
// setting like the others) lives there and nowhere else. The limits are kept
// three times, here and in each app (BatteryType.swift, BatteryType.kt), and
// each copy is tested against tests_cpp/fixtures/app_behavior/battery_types.json.
//
// LiPo or Li-ion is the default and is judged as it always was: the percentage
// from the resting voltage, green from 7.2 V, "Do not fly" under 7.0 V.
//
// A 2S LiFePO4 pack rests near 6.6 V for most of its charge:
//   - Green from 6.5 V, amber from 6.4 V, "Do not fly" under it. 6.5 V because
//     a pack switch that opens in a firing sag has to come back on by itself:
//     the Beetle V4's is set for 6.26 V, 6.47 V at the worst of its tolerance.
//     The LiPo's 7.0 V has the same reason behind it (6.955 V on the V3).
//   - No percentage. Across the flat part of the curve a few millivolts are
//     tens of percent, less than the current monitor itself may be off by.
//   - Over 7.4 V it is no LiFePO4 pack (7.3 V straight off the charger at the
//     most) but a LiPo with the wrong setting: amber, "check battery type".
//     Under 7.4 V that mix-up cannot be seen.
//   - On a board that needs more than 6.5 V to switch on (PACK_ON_V in the out
//     computer's board headers) it is always red: a pack fresh off the charger
//     can start such a board and then not start it again after a dip.
namespace battery {

static constexpr uint8_t LIPO    = 0;   // LiPo or Li-ion (the default)
static constexpr uint8_t LIFEPO4 = 1;

constexpr bool valid(uint8_t type) { return type == LIPO || type == LIFEPO4; }

constexpr const char* name(uint8_t type)
{
    return type == LIPO ? "LiPo or Li-ion" : type == LIFEPO4 ? "LiFePO4" : "?";
}

static constexpr float kLfpReadyV     = 6.5f;   // green from here
static constexpr float kLfpMinV       = 6.4f;   // "Do not fly" under it
static constexpr float kLfpCheckTypeV = 7.4f;   // over it, no LiFePO4 pack

// Does a board whose pack switch turns on at `pack_on_v` start on a LiFePO4
// pack at rest? 0 = the board's voltage is not on record: not counted on.
constexpr bool startsOnLiFePO4(float pack_on_v)
{
    return pack_on_v > 0.0f && pack_on_v <= kLfpReadyV;
}

// The battery's health for both downlinks.
static inline SensorHealthState state(uint8_t type, float volts, float pack_on_v)
{
    if (type != LIFEPO4) return shBatteryState(volts);
    if (!(volts == volts) || volts < 1.0f) return SH_NA;   // as shBatteryState
    if (!startsOnLiFePO4(pack_on_v)) return SH_BAD;
    if (volts > kLfpCheckTypeV) return SH_DEGRADED;
    if (volts >= kLfpReadyV)    return SH_OK;
    if (volts >= kLfpMinV)      return SH_DEGRADED;
    return SH_BAD;
}

// 2S LiPo voltage-to-charge lookup (linear between points).
static inline float lipoPercent(float volts)
{
    constexpr float V[] = { 6.60f, 7.00f, 7.40f, 7.60f, 7.80f, 8.40f };
    constexpr float P[] = { 0.0f,  10.0f, 25.0f, 50.0f, 75.0f, 100.0f };
    if (volts <= V[0]) return P[0];
    if (volts >= V[5]) return P[5];
    for (int i = 0; i < 5; i++)
        if (volts <= V[i + 1])
            return P[i] + (volts - V[i]) / (V[i + 1] - V[i]) * (P[i + 1] - P[i]);
    return P[5];
}

// ── The charge field ────────────────────────────────────────────────────────
//
// Every carrier of the pack's reading (the flight log's POWERData, the radio's
// slow frame, POWERDataSI / LoRaDataSI in between) has one charge field. A
// LiFePO4 pack has no percentage to put in it, so the field carries one of two
// values no percentage reaches (they run -25..125), and no frame changes size.
// Bluetooth has room for a key of its own: "btp" with the code below, and no
// "soc". A base station from before this passes the value on as "soc":-100.0;
// the apps read that as the same thing.
static constexpr float   kSocLiFePO4       = -100.0f;   // a LiFePO4 pack
static constexpr float   kSocLiFePO4Unfit  = -101.0f;   // ... on a board that does not start on one

static constexpr uint8_t CODE_NONE         = 0;   // LiPo or Li-ion, or firmware from before this
static constexpr uint8_t CODE_LIFEPO4      = 1;
static constexpr uint8_t CODE_LIFEPO4_UNFIT = 2;

static inline float chargeField(uint8_t type, float volts, float pack_on_v)
{
    if (type != LIFEPO4) return lipoPercent(volts);
    return startsOnLiFePO4(pack_on_v) ? kSocLiFePO4 : kSocLiFePO4Unfit;
}

// What a charge field says about the pack.
static inline uint8_t codeOf(float soc)
{
    if (!(soc == soc) || soc > -99.5f) return CODE_NONE;
    return soc > -100.5f ? CODE_LIFEPO4 : CODE_LIFEPO4_UNFIT;
}

static inline float socForCode(uint8_t code)
{
    return code == CODE_LIFEPO4 ? kSocLiFePO4 : kSocLiFePO4Unfit;
}

} // namespace battery
