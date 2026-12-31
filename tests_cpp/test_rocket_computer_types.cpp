#include <gtest/gtest.h>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <initializer_list>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>
#include "RocketComputerTypes.h"
#include "LoraHopSchedule.h"
#include "FlightStabilizationPointGate.h"
#include "RollProfileGate.h"

// Verify packed struct sizes match the SIZE_OF_* constants.
// These must stay in sync because the I2S framing, binary log parser,
// and iOS app all depend on exact byte counts.

TEST(RocketComputerTypes, StructSizes_MatchConstants) {
    EXPECT_EQ(SIZE_OF_GNSS_DATA,       sizeof(GNSSData));
    EXPECT_EQ(SIZE_OF_BMP585_DATA,     sizeof(BMP585Data));
    EXPECT_EQ(SIZE_OF_ISM6HG256_DATA,  sizeof(ISM6HG256Data));
    EXPECT_EQ(SIZE_OF_MMC5983MA_DATA,  sizeof(MMC5983MAData));
    EXPECT_EQ(SIZE_OF_POWER_DATA,      sizeof(POWERData));
    EXPECT_EQ(SIZE_OF_NON_SENSOR_DATA, sizeof(NonSensorData));
    EXPECT_EQ(SIZE_OF_LORA_FAST,       sizeof(LoRaFastData));
    EXPECT_EQ(SIZE_OF_LORA_SLOW,       sizeof(LoRaSlowData));
    // The airtime budget is the LARGER frame, always (#850).
    EXPECT_EQ(SIZE_OF_LORA_BUDGET,     SIZE_OF_LORA_FAST);
}

TEST(RocketComputerTypes, KnownSizes) {
    // Hard-coded expected sizes from the wire protocol spec.
    // If any of these change, the iOS app and analysis scripts must update too.
    EXPECT_EQ(sizeof(GNSSData),       42u);
    EXPECT_EQ(sizeof(BMP585Data),     12u);
    EXPECT_EQ(sizeof(ISM6HG256Data),  22u);
    EXPECT_EQ(sizeof(MMC5983MAData),  16u);
    EXPECT_EQ(sizeof(POWERData),      14u);  // #850: v2, +cam_ma +servo_ma
    // v1 stays pinned: it is the length decoders must still accept for logs
    // written before #850, and Data_Analysis dispatches POWER on exactly these
    // two sizes.
    EXPECT_EQ(SIZE_OF_POWER_DATA_V1,  10u);
    EXPECT_EQ(sizeof(NonSensorData),  52u);  // #1190: +uint16 shock_gate_trips (2 B) after #529's ekf_ticks
    // #1154 item 4: the FC's own camera truth, 5 Hz on FC_STATUS_MSG.
    // Deliberately NOT a byte in NonSensorData — see FcStatusData.
    // #1409: v2 appends the V10's hold-up cap voltage; v1 (5 B) stays the
    // length decoders and the out computer must still accept.
    // #1800: v3 appends the FC's own log losses (four u32 counts); v2 (7 B)
    // stays a length decoders and the out computer must still accept.
    // v4 appends why the GNSS IMU dot is not green (one byte); v3 (23 B)
    // stays a length decoders and the out computer must still accept.
    // v5 appends what the receiver tracks, fix or no fix (two bytes: its
    // satellites with a signal, and the strongest signal); v4 (24 B) stays
    // a length decoders and the out computer must still accept.
    // v6 appends the barometer's restarts (two counts and the chip ID the
    // last one read back); v5 (26 B) stays a length decoders and the out
    // computer must still accept.
    // v7 appends why the navigation filter started without GNSS (one byte);
    // v6 (31 B) stays a length decoders and the out computer must still accept.
    EXPECT_EQ(sizeof(FcStatusData),    32u);
    EXPECT_EQ(FC_STATUS_V1_SIZE,       5u);
    EXPECT_EQ(FC_STATUS_V2_SIZE,       7u);
    EXPECT_EQ(FC_STATUS_V3_SIZE,       23u);
    EXPECT_EQ(FC_STATUS_V4_SIZE,       24u);
    EXPECT_EQ(FC_STATUS_V5_SIZE,       26u);
    EXPECT_EQ(FC_STATUS_V6_SIZE,       31u);
    EXPECT_EQ(FC_STATUS_V7_SIZE,       32u);
    EXPECT_EQ(offsetof(FcStatusData, time_us), 0u);
    EXPECT_EQ(offsetof(FcStatusData, flags),   4u);
    EXPECT_EQ(offsetof(FcStatusData, scap_mv), 5u);
    EXPECT_EQ(offsetof(FcStatusData, i2s_drops), 7u);
    EXPECT_EQ(offsetof(FcStatusData, i2s_send_fails), 11u);
    EXPECT_EQ(offsetof(FcStatusData, gnss_frame_drops), 15u);
    EXPECT_EQ(offsetof(FcStatusData, raw_rec_drops), 19u);
    EXPECT_EQ(offsetof(FcStatusData, gnss_imu_why), 23u);
    EXPECT_EQ(offsetof(FcStatusData, gnss_tracked), 24u);
    EXPECT_EQ(offsetof(FcStatusData, gnss_cn0_max), 25u);
    EXPECT_EQ(offsetof(FcStatusData, baro_restarts), 26u);
    EXPECT_EQ(offsetof(FcStatusData, baro_restarts_ok), 28u);
    EXPECT_EQ(offsetof(FcStatusData, baro_chip_id), 30u);
    EXPECT_EQ(offsetof(FcStatusData, no_gnss_why), 31u);
    EXPECT_EQ(sizeof(LoRaFrameHeader), 7u);   // #850: shared prefix, both frames
    EXPECT_EQ(sizeof(LoRaFastData),   55u);  // #850: 5-of-6 slots
    EXPECT_EQ(sizeof(LoRaSlowData),   27u);  // #850: 1-of-6 slots; v6: + status; v7: + region; v8: + pyro, + flight ID (#2210)
    EXPECT_EQ(sizeof(LoRaUplinkData), 13u);  // uplink RSSI/SNR log record (0xF9)
    EXPECT_EQ(sizeof(PyroFaultTripData), 13u);  // #1553 fault-current trip log record (0x94)
    EXPECT_EQ(sizeof(SupplyStatusData), 42u);   // #1409 supply status log record (0x70)
    // #1658: the computer that wrote the log (0x87); the apps and Python read
    // the strings by these offsets
    EXPECT_EQ(sizeof(OcIdentityData), 68u);
    EXPECT_EQ(offsetof(OcIdentityData, unit_id), 8u);
    EXPECT_EQ(offsetof(OcIdentityData, unit_name), 16u);
    EXPECT_EQ(offsetof(OcIdentityData, fw_version), 36u);
    EXPECT_EQ(sizeof(GnssRtcmHeader), 5u);      // raw RTCM3 frame record header (0x95)
    // #1600: the raw-GNSS shadow filter's 10 Hz record (0x96); time_us first,
    // as every FC stream, and the fields the ground decoder reads by offset
    EXPECT_EQ(sizeof(RawGnssEkfData), 90u);
    EXPECT_EQ(offsetof(RawGnssEkfData, time_us), 0u);
    EXPECT_EQ(offsetof(RawGnssEkfData, lat_e7), 4u);
    EXPECT_EQ(offsetof(RawGnssEkfData, vel_ned), 16u);
    EXPECT_EQ(offsetof(RawGnssEkfData, quat), 28u);
    EXPECT_EQ(offsetof(RawGnssEkfData, clk_bias_m), 44u);
    EXPECT_EQ(offsetof(RawGnssEkfData, pos_sigma_cm), 60u);
    EXPECT_EQ(offsetof(RawGnssEkfData, epoch_tow_ms), 72u);
    EXPECT_EQ(offsetof(RawGnssEkfData, flags), 83u);
    EXPECT_EQ(offsetof(RawGnssEkfData, prop_us), 88u);
    // #1600 phase 5: the pad calibration's ionosphere (0x98) and its progress
    // (0x99, relayed to the app behind 0xD0: both apps decode it by offset)
    EXPECT_EQ(sizeof(PadCalConfigData), 10u);
    EXPECT_EQ(offsetof(PadCalConfigData, iono_gps_day), 8u);
    EXPECT_EQ(sizeof(PadCalStatusData), 40u);
    EXPECT_EQ(offsetof(PadCalStatusData, cal_state), 4u);
    EXPECT_EQ(offsetof(PadCalStatusData, cal_gravity_mg), 6u);
    EXPECT_EQ(offsetof(PadCalStatusData, sats_tracked), 8u);
    EXPECT_EQ(offsetof(PadCalStatusData, corr_rms_cm), 12u);
    EXPECT_EQ(offsetof(PadCalStatusData, iono_source), 14u);
    EXPECT_EQ(offsetof(PadCalStatusData, flags), 15u);
    EXPECT_EQ(offsetof(PadCalStatusData, iono_gps_day), 16u);
    EXPECT_EQ(offsetof(PadCalStatusData, iono_age_days), 18u);
    EXPECT_EQ(offsetof(PadCalStatusData, pad_fixes), 20u);
    EXPECT_EQ(offsetof(PadCalStatusData, pad_scatter_cm), 24u);
    EXPECT_EQ(offsetof(PadCalStatusData, pad_lat_e7), 26u);
    EXPECT_EQ(offsetof(PadCalStatusData, pad_alt_mm), 34u);
    EXPECT_EQ(offsetof(PadCalStatusData, pos_sigma_cm), 38u);
    // #1508: the physics checks on the GNSS (0x9A), log-only
    EXPECT_EQ(sizeof(GnssCheckData), 24u);
    EXPECT_EQ(offsetof(GnssCheckData, verdict), 4u);
    EXPECT_EQ(offsetof(GnssCheckData, span_ms), 6u);
    EXPECT_EQ(offsetof(GnssCheckData, pos_err_m), 8u);
    EXPECT_EQ(offsetof(GnssCheckData, vel_tol_mps), 20u);
    // the raw-GNSS filter's attitude 1-sigma and IMU biases (0x9B), beside 0x96
    EXPECT_EQ(sizeof(RawGnssAttData), 46u);
    EXPECT_EQ(offsetof(RawGnssAttData, time_us), 0u);
    EXPECT_EQ(offsetof(RawGnssAttData, acc_bias_mps2), 10u);
    EXPECT_EQ(offsetof(RawGnssAttData, acc_bias_sigma_mmps2), 34u);
    // the IMU's die temperature (0x9C), 1 Hz
    EXPECT_EQ(sizeof(Ism6TempData), 6u);
    EXPECT_EQ(offsetof(Ism6TempData, temp_raw), 4u);
    // the GPS-to-MCU clock line (0x9D), ~1 Hz on LC86G boards
    EXPECT_EQ(sizeof(GnssClockData), 68u);
    EXPECT_EQ(offsetof(GnssClockData, gps0_s), 8u);
    EXPECT_EQ(offsetof(GnssClockData, mcu0_us), 12u);
    EXPECT_EQ(offsetof(GnssClockData, latency_s), 44u);
    EXPECT_EQ(offsetof(GnssClockData, flags), 67u);
    // the heading from thrust (0x9F), each fit (~1 Hz in flight)
    EXPECT_EQ(sizeof(HeadingFitData), 32u);
    EXPECT_EQ(offsetof(HeadingFitData, psi_cdeg), 4u);
    EXPECT_EQ(offsetof(HeadingFitData, bias_mmps2), 12u);
    EXPECT_EQ(offsetof(HeadingFitData, n), 22u);
    EXPECT_EQ(offsetof(HeadingFitData, flags), 25u);
    EXPECT_EQ(offsetof(HeadingFitData, seed_ms), 30u);
    EXPECT_EQ(sizeof(FcBootStatusData), 4u); // FC->OC boot progress (0xFA)
    EXPECT_EQ(sizeof(i24le_t),         3u);
    EXPECT_EQ(sizeof(Vec3i16),         6u);
}

// FC boot progress: the app renders a step name and a stall from these, so the
// enum ordering and the degraded bits are wire contract, not implementation
// detail.  Append-only — the apps map an unknown step to a generic message.
// #1409: FcStatusData.scap_mv, the V10/V11's hold-up cap voltage from the
// flight computer to the out computer.
TEST(FcStatusScap1409, FlagBitsDoNotOverlap) {
    EXPECT_EQ(FCS_CAMERA_ENGAGED & FCS_RAW_VOTES_WITHHELD, 0);
    EXPECT_EQ(FCS_SCAP_SENSE & (FCS_CAMERA_ENGAGED | FCS_RAW_VOTES_WITHHELD), 0);
    EXPECT_EQ(FCS_SCAP_SENSE, 0x04);
    EXPECT_EQ(FCS_SCAP_NO_READING, 0xFFFFu);
}

TEST(FcStatusScap1409, VoltsToFieldRoundsAndNeverReachesTheSentinel) {
    EXPECT_EQ(fcStatusScapMv(2.5f),    2500u);
    EXPECT_EQ(fcStatusScapMv(2.2004f), 2200u);
    EXPECT_EQ(fcStatusScapMv(2.2006f), 2201u);   // rounded, not truncated
    EXPECT_EQ(fcStatusScapMv(0.0f),    0u);      // an empty cap is a reading
    EXPECT_EQ(fcStatusScapMv(-0.01f),  0u);
    EXPECT_EQ(fcStatusScapMv(NAN),     FCS_SCAP_NO_READING);
    EXPECT_EQ(fcStatusScapMv(70.0f),   FCS_SCAP_NO_READING - 1u);   // clamped under it
    EXPECT_EQ(fcStatusScapMv(65.535f), FCS_SCAP_NO_READING - 1u);
}

namespace {
std::vector<uint8_t> fcStatusBytes(uint8_t flags, uint16_t scap_mv)
{
    FcStatusData d{};
    d.time_us = 123456u;
    d.flags   = flags;
    d.scap_mv = scap_mv;
    std::vector<uint8_t> b(sizeof d);
    memcpy(b.data(), &d, sizeof d);
    return b;
}
}  // namespace

TEST(FcStatusScap1409, ReportReadsTheV10Reading) {
    const auto b = fcStatusBytes(FCS_SCAP_SENSE | FCS_CAMERA_ENGAGED, 2487);
    uint16_t mv = 0;
    EXPECT_EQ(fcStatusScapReport(b.data(), b.size(), &mv), FC_SCAP_VOLTS);
    EXPECT_EQ(mv, 2487u);
    // An empty cap reads 0 mV, a voltage, not "no reading".
    const auto z = fcStatusBytes(FCS_SCAP_SENSE, 0);
    mv = 99;
    EXPECT_EQ(fcStatusScapReport(z.data(), z.size(), &mv), FC_SCAP_VOLTS);
    EXPECT_EQ(mv, 0u);
}

TEST(FcStatusScap1409, ASenseWithNoReadingIsNotAVoltage) {
    const auto b = fcStatusBytes(FCS_SCAP_SENSE, FCS_SCAP_NO_READING);
    uint16_t mv = 1234;
    EXPECT_EQ(fcStatusScapReport(b.data(), b.size(), &mv), FC_SCAP_NO_READING);
    EXPECT_EQ(mv, 1234u);   // untouched
}

TEST(FcStatusScap1409, NoSenseOrAV1FrameSaysNothing) {
    // Every board but the V10/V11: the flag is clear, whatever the field holds.
    const auto v9 = fcStatusBytes(FCS_CAMERA_ENGAGED, FCS_SCAP_NO_READING);
    EXPECT_EQ(fcStatusScapReport(v9.data(), v9.size(), nullptr), FC_SCAP_ABSENT);
    const auto stray = fcStatusBytes(0, 2500);
    EXPECT_EQ(fcStatusScapReport(stray.data(), stray.size(), nullptr), FC_SCAP_ABSENT);
    // A v1 frame (an FC image older than #1409) is five bytes: no voltage,
    // whatever its flags say.
    const auto v1 = fcStatusBytes(FCS_SCAP_SENSE, 2500);
    EXPECT_EQ(fcStatusScapReport(v1.data(), FC_STATUS_V1_SIZE, nullptr), FC_SCAP_ABSENT);
    EXPECT_EQ(fcStatusScapReport(nullptr, sizeof(FcStatusData), nullptr), FC_SCAP_ABSENT);
}

TEST(FcStatusScap1409, AV2FrameStillCarriesItsReading) {
    // #1800: a v2 frame (an FC image from before the drop counts) is 7 bytes,
    // and its V_SCAP is read as before
    const auto b = fcStatusBytes(FCS_SCAP_SENSE, 2487);
    uint16_t mv = 0;
    EXPECT_EQ(fcStatusScapReport(b.data(), FC_STATUS_V2_SIZE, &mv), FC_SCAP_VOLTS);
    EXPECT_EQ(mv, 2487u);
    EXPECT_EQ(fcStatusScapReport(b.data(), FC_STATUS_V2_SIZE - 1, &mv), FC_SCAP_ABSENT);
}

// #1800: the FC's own log losses, counts since its boot, in v3
TEST(FcStatusDrops1800, AV3FrameCarriesTheCounts) {
    FcStatusData d{};
    d.time_us = 7u;
    d.flags = FCS_CAMERA_ENGAGED;
    d.i2s_drops = 70000u;          // past 16 bits
    d.i2s_send_fails = 9u;
    d.gnss_frame_drops = 3u;
    d.raw_rec_drops = 0x01020304u;
    std::vector<uint8_t> b(sizeof d);
    memcpy(b.data(), &d, sizeof d);
    FcStatusDrops out;
    ASSERT_TRUE(fcStatusDrops(b.data(), b.size(), &out));
    EXPECT_EQ(out.i2s, 70000u);
    EXPECT_EQ(out.i2s_send, 9u);
    EXPECT_EQ(out.gnss_frames, 3u);
    EXPECT_EQ(out.raw_recs, 0x01020304u);
    // the bytes as the wire has them: little-endian, packed after scap_mv
    EXPECT_EQ(b[7], 0x70);
    EXPECT_EQ(b[8], 0x11);
    EXPECT_EQ(b[9], 0x01);
    EXPECT_EQ(b[11], 0x09);
    EXPECT_EQ(b[15], 0x03);
    EXPECT_EQ(b[19], 0x04);
    EXPECT_EQ(b[22], 0x01);
    // a later version that appends still reads here
    b.push_back(0xAA);
    FcStatusDrops later;
    ASSERT_TRUE(fcStatusDrops(b.data(), b.size(), &later));
    EXPECT_EQ(later.raw_recs, 0x01020304u);
}

TEST(FcStatusDrops1800, AV1OrV2FrameHasNone) {
    const auto b = fcStatusBytes(FCS_CAMERA_ENGAGED, 2487);
    FcStatusDrops out;
    out.i2s = 99;
    EXPECT_FALSE(fcStatusDrops(b.data(), FC_STATUS_V2_SIZE, &out));
    EXPECT_FALSE(fcStatusDrops(b.data(), FC_STATUS_V3_SIZE - 1, &out));
    EXPECT_FALSE(fcStatusDrops(b.data(), FC_STATUS_V1_SIZE, &out));
    EXPECT_FALSE(fcStatusDrops(nullptr, sizeof(FcStatusData), &out));
    EXPECT_EQ(out.i2s, 99u);   // untouched
    EXPECT_TRUE(fcStatusDrops(b.data(), sizeof(FcStatusData), nullptr));
}

// The gnss-sdr-dev board's IMU aiding (FCS_GNSS_IMU_*, a SensorHealthState in
// bits 3-4), the apps' "GNSS IMU" dot.
TEST(FcStatusGnssImu, BitsSitAboveTheOthers) {
    EXPECT_EQ(FCS_GNSS_IMU_MASK, 0x18);
    EXPECT_EQ(FCS_GNSS_IMU_MASK & (FCS_CAMERA_ENGAGED | FCS_RAW_VOTES_WITHHELD | FCS_SCAP_SENSE), 0);
}

TEST(FcStatusGnssImu, SetLeavesTheOtherFlags) {
    const uint8_t others = FCS_CAMERA_ENGAGED | FCS_RAW_VOTES_WITHHELD | FCS_SCAP_SENSE | 0xE0;
    for (uint8_t st : {SH_NA, SH_OK, SH_DEGRADED, SH_BAD})
    {
        const uint8_t f = fcStatusWithGnssImu(others, st);
        EXPECT_EQ(f & (uint8_t)~FCS_GNSS_IMU_MASK, others);
        const auto b = fcStatusBytes(f, 2500);
        EXPECT_EQ(fcStatusGnssImu(b.data(), b.size()), st);
        EXPECT_EQ(fcStatusGnssImu(b.data(), FC_STATUS_V1_SIZE), st);   // in v1's flags too
    }
    // a new state replaces the old, and only two bits are taken
    EXPECT_EQ(fcStatusWithGnssImu(fcStatusWithGnssImu(0, SH_BAD), SH_OK), (uint8_t)(SH_OK << FCS_GNSS_IMU_SHIFT));
    EXPECT_EQ(fcStatusWithGnssImu(0, 0xFF), FCS_GNSS_IMU_MASK);
}

TEST(FcStatusGnssImu, AnOlderImageOrNoFrameSaysNoBoard) {
    // An FC image from before this leaves the bits 0: SH_NA, not sent to the apps.
    const auto old = fcStatusBytes(FCS_CAMERA_ENGAGED | FCS_SCAP_SENSE, 2500);
    EXPECT_EQ(fcStatusGnssImu(old.data(), old.size()), SH_NA);
    EXPECT_EQ(fcStatusGnssImu(old.data(), FC_STATUS_V1_SIZE - 1), SH_NA);
    EXPECT_EQ(fcStatusGnssImu(nullptr, sizeof(FcStatusData)), SH_NA);
}

// #1755: an AUTO mounting's pad confirmation (FCS_MOUNT_*, a SensorHealthState
// in bits 5-6), the apps' "Mounting" dot.
TEST(FcStatusMount, BitsSitAboveTheOthers) {
    EXPECT_EQ(FCS_MOUNT_SHIFT, 5);
    EXPECT_EQ(FCS_MOUNT_MASK, 0x60);
    EXPECT_EQ(FCS_MOUNT_MASK & (FCS_CAMERA_ENGAGED | FCS_RAW_VOTES_WITHHELD | FCS_SCAP_SENSE
                                | FCS_GNSS_IMU_MASK), 0);
}

TEST(FcStatusMount, SetLeavesTheOtherFlagsAndTheGnssImu) {
    // every other bit set, bit 7 (the board's attitude withheld) included
    const uint8_t others = (uint8_t)(FCS_CAMERA_ENGAGED | FCS_RAW_VOTES_WITHHELD | FCS_SCAP_SENSE
                                     | FCS_GNSS_IMU_MASK | FCS_SDR_ATT_WITHHELD);
    for (uint8_t gi : {SH_NA, SH_OK, SH_DEGRADED, SH_BAD})
    {
        for (uint8_t st : {SH_NA, SH_OK, SH_DEGRADED, SH_BAD})
        {
            const uint8_t base = fcStatusWithGnssImu(others, gi);
            const uint8_t f = fcStatusWithMount(base, st);
            EXPECT_EQ(f & (uint8_t)~FCS_MOUNT_MASK, base);
            const auto b = fcStatusBytes(f, 2500);
            EXPECT_EQ(fcStatusMount(b.data(), b.size()), st);
            EXPECT_EQ(fcStatusMount(b.data(), FC_STATUS_V1_SIZE), st);   // in v1's flags too
            EXPECT_EQ(fcStatusGnssImu(b.data(), b.size()), gi);         // gi bits untouched
            // and the other way round: setting gi leaves the mounting
            EXPECT_EQ(fcStatusMount(fcStatusBytes(fcStatusWithGnssImu(f, (uint8_t)(3 - gi)), 0).data(),
                                    sizeof(FcStatusData)), st);
        }
    }
    // a new state replaces the old, and only two bits are taken
    EXPECT_EQ(fcStatusWithMount(fcStatusWithMount(0, SH_BAD), SH_OK), (uint8_t)(SH_OK << FCS_MOUNT_SHIFT));
    EXPECT_EQ(fcStatusWithMount(0, 0xFF), FCS_MOUNT_MASK);
}

// The attitude the gnss-sdr-dev board is sent, withheld for an unset heading
// (sdr_aid_policy.h): bit 7, the last spare, apart from every other field, and
// left alone by the two-bit setters.
TEST(FcStatusSdrAttWithheld, Bit7ApartFromTheOthers) {
    EXPECT_EQ(FCS_SDR_ATT_WITHHELD, 0x80);
    EXPECT_EQ(FCS_SDR_ATT_WITHHELD & (FCS_CAMERA_ENGAGED | FCS_RAW_VOTES_WITHHELD | FCS_SCAP_SENSE
                                      | FCS_GNSS_IMU_MASK | FCS_MOUNT_MASK), 0);
    for (uint8_t st : {SH_NA, SH_OK, SH_DEGRADED, SH_BAD})
    {
        EXPECT_EQ(fcStatusWithGnssImu(FCS_SDR_ATT_WITHHELD, st) & FCS_SDR_ATT_WITHHELD, FCS_SDR_ATT_WITHHELD);
        EXPECT_EQ(fcStatusWithMount(FCS_SDR_ATT_WITHHELD, st) & FCS_SDR_ATT_WITHHELD, FCS_SDR_ATT_WITHHELD);
        EXPECT_EQ(fcStatusWithGnssImu(0, st) & FCS_SDR_ATT_WITHHELD, 0);
    }
    const auto b = fcStatusBytes((uint8_t)(FCS_SDR_ATT_WITHHELD | (SH_DEGRADED << FCS_GNSS_IMU_SHIFT)), 2500);
    EXPECT_EQ(b[offsetof(FcStatusData, flags)] & FCS_SDR_ATT_WITHHELD, FCS_SDR_ATT_WITHHELD);
    EXPECT_EQ(fcStatusGnssImu(b.data(), b.size()), SH_DEGRADED);
    EXPECT_EQ(fcStatusMount(b.data(), b.size()), SH_NA);
}

TEST(FcStatusMount, AnOlderImageOrNoFrameSaysNotApplicable) {
    // An FC image from before this leaves the bits 0: SH_NA, not sent to the
    // apps -- never a false OK or a false amber.
    const auto old = fcStatusBytes((uint8_t)(FCS_CAMERA_ENGAGED | FCS_SCAP_SENSE | (SH_BAD << FCS_GNSS_IMU_SHIFT)), 2500);
    EXPECT_EQ(fcStatusMount(old.data(), old.size()), SH_NA);
    EXPECT_EQ(fcStatusMount(old.data(), FC_STATUS_V1_SIZE - 1), SH_NA);
    EXPECT_EQ(fcStatusMount(nullptr, sizeof(FcStatusData)), SH_NA);
}

TEST(FcStatusScap1409, FieldRoundTripsThroughTheReport) {
    for (float v : {0.05f, 1.0f, 2.2f, 2.5f, 2.7f})
    {
        const auto b = fcStatusBytes(FCS_SCAP_SENSE, fcStatusScapMv(v));
        uint16_t mv = 0;
        ASSERT_EQ(fcStatusScapReport(b.data(), b.size(), &mv), FC_SCAP_VOLTS) << v;
        EXPECT_NEAR(mv * 0.001f, v, 0.0005f) << v;
    }
}

TEST(RocketComputerTypes, FcBootStepContract) {
    EXPECT_EQ(FCB_LINKS,      0u);
    EXPECT_EQ(FCB_NVS,        1u);
    EXPECT_EQ(FCB_SENSORS,    2u);
    EXPECT_EQ(FCB_GNSS,       3u);
    EXPECT_EQ(FCB_SERVOS,     4u);
    EXPECT_EQ(FCB_COMPLETE,   5u);
    EXPECT_EQ(FCB_STEP_COUNT, 6u);
    // Rescue mode is a state, not a step: outside the progress range, and the
    // apps key their rescue wording on this exact value.
    EXPECT_EQ(FCB_RESCUE,     64u);
    EXPECT_GT(FCB_RESCUE, FCB_STEP_COUNT);
    // So is "no flight loop" (the flight task was never created), and the
    // apps key their "not running" wording on it the same way.
    EXPECT_EQ(FCB_NO_FLIGHT_LOOP, 65u);
    EXPECT_GT(FCB_NO_FLIGHT_LOOP, FCB_STEP_COUNT);
    // Degraded bits are independent — a boot can finish with several set.
    EXPECT_EQ(FCB_DEG_SENSORS, 0x01u);
    EXPECT_EQ(FCB_DEG_GNSS,    0x02u);
    EXPECT_EQ(FCB_DEG_SERVOS,  0x04u);
    EXPECT_EQ(FCB_DEG_NVS,     0x08u);
    const uint8_t all = FCB_DEG_SENSORS | FCB_DEG_GNSS | FCB_DEG_SERVOS | FCB_DEG_NVS;
    EXPECT_EQ(all, 0x0Fu) << "degraded bits must not overlap";
}

// #1105: the one-shot actuating set both ends consult at an FC session
// boundary (FC: oc_cmd_session_gate.h refuses one served before this boot's
// first idle poll; OC: cmd_queue_session_policy.h retires them when the FC
// reports a boot). Pinned by value so a command id cannot silently join or
// leave the set.
TEST(RocketComputerTypes, OneShotActuatingSet) {
    const uint8_t in_set[] = {PYRO_FIRE_TEST, PYRO_CONT_TEST, SERVO_TEST_PENDING,
                              SERVO_REPLAY_PENDING, GROUND_TEST_START, SIM_START_CMD};
    for (uint8_t c : in_set) {
        EXPECT_TRUE(cmdIsOneShotActuating(c)) << "cmd 0x" << std::hex << (unsigned)c;
    }
    // Stops must never be refused; configs, desired states and cal/OTA session
    // steps are idempotent to deliver twice; 0 is the idle slot.
    const uint8_t not_in_set[] = {0, SERVO_TEST_STOP, SERVO_REPLAY_STOP, GROUND_TEST_STOP,
                                  SIM_STOP_CMD, SERVO_CONFIG_PENDING, PID_CONFIG_PENDING,
                                  SIM_CONFIG_PENDING, PYRO_CONFIG_PENDING, ROLL_PROFILE_PENDING,
                                  CAMERA_START, CAMERA_STOP, GYRO_CAL_CMD,
                                  MAG_CAL_START, OTA_BEGIN_PENDING, RECOVERY_END_PENDING};
    for (uint8_t c : not_in_set) {
        EXPECT_FALSE(cmdIsOneShotActuating(c)) << "cmd 0x" << std::hex << (unsigned)c;
    }
    int members = 0;
    for (int c = 0; c < 256; c++) {
        if (cmdIsOneShotActuating((uint8_t)c)) members++;
    }
    EXPECT_EQ(members, 6) << "a new one-shot must be added here deliberately";
}

// #281/#278: the flight-log storage verdict the OC folds into sensor_health.  A
// full/failing NAND silently dropped the 2026-06-25 guided flight; these pin the
// thresholds and the bit slot so the pre-launch go/no-go can trust them.
TEST(RocketComputerTypes, StorageHealthVerdict) {
    constexpr uint32_t PA = 256;  // prealloc_blocks — one flight's reservation
    EXPECT_EQ(shStorageState(/*free=*/988, PA, /*write_fail=*/0), SH_OK);
    EXPECT_EQ(shStorageState(2 * PA,       PA, 0), SH_OK);
    EXPECT_EQ(shStorageState(2 * PA - 1,   PA, 0), SH_DEGRADED);  // room for <2 flights
    EXPECT_EQ(shStorageState(PA,           PA, 0), SH_DEGRADED);
    EXPECT_EQ(shStorageState(PA - 1,       PA, 0), SH_BAD);       // no room for next flight
    EXPECT_EQ(shStorageState(0,            PA, 0), SH_BAD);
    // A NAND write failure is BAD regardless of free space (full mid-flight /
    // bad-block run) — even with the whole chip nominally free.
    EXPECT_EQ(shStorageState(988,          PA, /*write_fail=*/1), SH_BAD);
    EXPECT_EQ(shStorageState(0, /*prealloc=*/0, 0), SH_NA);       // logger not configured
}

// #1029: the battery verdict the OC folds into sensor_health.  The eFuse UVLO
// re-enables only above ~6.96 V (mini) / 6.91 V (V10), so a pack that trips it
// on a pyro sag while resting below that stays off for the rest of the flight.
// Red starts at 7.0 V — where a trip can no longer clear — and green needs
// 7.2 V (3.6 V/cell).  Nothing gates ARM on this verdict, so the colour IS the
// warning; these pin the lines so a "harmless" retune cannot quietly reopen the
// 6.6–6.96 V band that used to show only amber.
TEST(RocketComputerTypes, BatteryHealthVerdict) {
    EXPECT_EQ(shBatteryState(8.40f), SH_OK);        // full 2S pack
    EXPECT_EQ(shBatteryState(7.20f), SH_OK);        // green from 7.2 V
    EXPECT_EQ(shBatteryState(7.19f), SH_DEGRADED);
    EXPECT_EQ(shBatteryState(7.00f), SH_DEGRADED);  // amber band 7.0–7.2 V
    EXPECT_EQ(shBatteryState(6.99f), SH_BAD);       // below the eFuse re-enable point
    EXPECT_EQ(shBatteryState(6.96f), SH_BAD);       // the mini's re-enable voltage itself
    EXPECT_EQ(shBatteryState(6.60f), SH_BAD);       // the old red line — still red
    EXPECT_EQ(shBatteryState(6.38f), SH_BAD);       // the eFuse trip voltage
    EXPECT_EQ(shBatteryState(0.99f), SH_NA);        // no plausible reading
    EXPECT_EQ(shBatteryState(0.0f),  SH_NA);
    EXPECT_EQ(shBatteryState(std::numeric_limits<float>::quiet_NaN()), SH_NA);
}

TEST(RocketComputerTypes, StorageHealth_BitPosition) {
    EXPECT_EQ(SH_STORAGE_SHIFT, 20u);
    for (uint8_t other : {SH_BARO_SHIFT, SH_IMU_SHIFT, SH_EKF_SHIFT, SH_MAG_SHIFT,
                          SH_GNSS_SHIFT, SH_BATT_SHIFT, SH_PYRO_SHIFT[0],
                          SH_PYRO_SHIFT[1], SH_PYRO_SHIFT[2], SH_PYRO_SHIFT[3]}) {
        EXPECT_NE(SH_STORAGE_SHIFT, other);   // clear of every other field
    }
    uint32_t f = shSet(0u, SH_STORAGE_SHIFT, SH_BAD);
    EXPECT_EQ(shGet(f, SH_STORAGE_SHIFT), SH_BAD);
    f = shSet(f, SH_PYRO_SHIFT[3], SH_OK);    // neighbouring field (shift 18) — no bleed
    EXPECT_EQ(shGet(f, SH_STORAGE_SHIFT), SH_BAD);
    EXPECT_EQ(shGet(f, SH_PYRO_SHIFT[3]), SH_OK);
}

// #557: the GNSS-absent degraded-flight slot rides sensor_health to the app on
// both the direct-BLE and LoRa/BS-relay paths.  Pin its slot clear of every
// existing item (esp. the neighbouring SH_STORAGE at 20 and the real SH_GNSS
// fix-health at 8) so the degraded-mode banner can never alias another verdict.
TEST(RocketComputerTypes, GnssAbsent_BitPosition) {
    EXPECT_EQ(SH_GNSS_ABSENT_SHIFT, 22u);
    for (uint8_t other : {SH_BARO_SHIFT, SH_IMU_SHIFT, SH_EKF_SHIFT, SH_MAG_SHIFT,
                          SH_GNSS_SHIFT, SH_BATT_SHIFT, SH_STORAGE_SHIFT,
                          SH_PYRO_SHIFT[0], SH_PYRO_SHIFT[1], SH_PYRO_SHIFT[2],
                          SH_PYRO_SHIFT[3]}) {
        EXPECT_NE(SH_GNSS_ABSENT_SHIFT, other);   // clear of every other field
    }
    // Slot fits inside the 32-bit field.
    EXPECT_LT(SH_GNSS_ABSENT_SHIFT + 2u, 32u);
    uint32_t f = shSet(0u, SH_GNSS_ABSENT_SHIFT, SH_BAD);  // degraded mode active
    EXPECT_EQ(shGet(f, SH_GNSS_ABSENT_SHIFT), SH_BAD);
    // Neighbouring SH_STORAGE (shift 20) and the real SH_GNSS (shift 8) don't bleed.
    f = shSet(f, SH_STORAGE_SHIFT, SH_OK);
    f = shSet(f, SH_GNSS_SHIFT,    SH_DEGRADED);
    EXPECT_EQ(shGet(f, SH_GNSS_ABSENT_SHIFT), SH_BAD);
    EXPECT_EQ(shGet(f, SH_STORAGE_SHIFT),     SH_OK);
    EXPECT_EQ(shGet(f, SH_GNSS_SHIFT),        SH_DEGRADED);
}

TEST(RocketComputerTypes, NSF_FlagBits_NoOverlap) {
    // bits 0-6 used; bit 7 reserved post per-fire-arming refactor.
    uint8_t all = NSF_ALT_LANDED | NSF_ALT_APOGEE | NSF_VEL_APOGEE |
                  NSF_LAUNCH | NSF_BURNOUT | NSF_FLIGHT_STABILIZATION |
                  NSF_PYRO_ARMED;
    EXPECT_EQ(all, 0x7F);
    EXPECT_EQ(__builtin_popcount(NSF_PYRO_ARMED), 1);
    EXPECT_EQ(NSF_PYRO_ARMED, 1u << 6);
}

TEST(RocketComputerTypes, NSF2_ApogeeFlagBits_NoOverlap) {
    // apogee_flags byte: 3 apogee detector bits + 2 relocated signals
    // (reboot_recovery, flight_stabilization_enabled) that used to live in pyro_status,
    // plus the orientation-mismatch flag (bit 5), the #474 FC IMU-drop
    // witness (bit 6), and the deployment latch (bit 7).  The byte is now
    // FULL — a new signal needs a new field, not a bit.
    uint8_t all = NSF2_GPS_APOGEE | NSF2_PITCH_APOGEE | NSF2_MASTER_APOGEE |
                  NSF2_REBOOT_RECOVERY | NSF2_FLIGHT_STABILIZATION_ENABLED |
                  NSF2_ORIENT_THRUST_MISMATCH | NSF2_FC_IMU_DROP |
                  NSF2_DEPLOYED;
    EXPECT_EQ(all, 0xFF);  // bits 0-7 used, none overlapping
    EXPECT_EQ(__builtin_popcount(NSF2_GPS_APOGEE),            1);
    EXPECT_EQ(__builtin_popcount(NSF2_PITCH_APOGEE),          1);
    EXPECT_EQ(__builtin_popcount(NSF2_MASTER_APOGEE),         1);
    EXPECT_EQ(__builtin_popcount(NSF2_REBOOT_RECOVERY),       1);
    EXPECT_EQ(__builtin_popcount(NSF2_FLIGHT_STABILIZATION_ENABLED),      1);
    EXPECT_EQ(__builtin_popcount(NSF2_ORIENT_THRUST_MISMATCH), 1);
    EXPECT_EQ(__builtin_popcount(NSF2_FC_IMU_DROP),           1);
    EXPECT_EQ(__builtin_popcount(NSF2_DEPLOYED),              1);
    EXPECT_EQ(NSF2_DEPLOYED, 1u << 7);
}

TEST(RocketComputerTypes, PSF_FlagBits_NoOverlap) {
    // pyro_status is now exclusively pyro: 4 channels × (cont, fired).
    uint8_t all = PSF_CH1_CONT | PSF_CH1_FIRED |
                  PSF_CH2_CONT | PSF_CH2_FIRED |
                  PSF_CH3_CONT | PSF_CH3_FIRED |
                  PSF_CH4_CONT | PSF_CH4_FIRED;
    EXPECT_EQ(all, 0xFF);  // all 8 bits used, none overlapping
    EXPECT_EQ(__builtin_popcount(PSF_CH1_CONT),  1);
    EXPECT_EQ(__builtin_popcount(PSF_CH1_FIRED), 1);
    EXPECT_EQ(__builtin_popcount(PSF_CH2_CONT),  1);
    EXPECT_EQ(__builtin_popcount(PSF_CH2_FIRED), 1);
    EXPECT_EQ(__builtin_popcount(PSF_CH3_CONT),  1);
    EXPECT_EQ(__builtin_popcount(PSF_CH3_FIRED), 1);
    EXPECT_EQ(__builtin_popcount(PSF_CH4_CONT),  1);
    EXPECT_EQ(__builtin_popcount(PSF_CH4_FIRED), 1);
}

TEST(RocketComputerTypes, PyroConfigData_FourChannelLayout) {
    // 4 channels × (1 enabled + 1 mode + 4 value) = 24 bytes.
    EXPECT_EQ(sizeof(PyroConfigData), 24u);
    EXPECT_EQ(offsetof(PyroConfigData, ch1_enabled),       0u);
    EXPECT_EQ(offsetof(PyroConfigData, ch1_trigger_mode),  1u);
    EXPECT_EQ(offsetof(PyroConfigData, ch1_trigger_value), 2u);
    EXPECT_EQ(offsetof(PyroConfigData, ch2_enabled),       6u);
    EXPECT_EQ(offsetof(PyroConfigData, ch3_enabled),       12u);
    EXPECT_EQ(offsetof(PyroConfigData, ch4_enabled),       18u);
    EXPECT_EQ(offsetof(PyroConfigData, ch4_trigger_value), 20u);
}

TEST(RocketComputerTypes, FlightStabilizationConfigData_Layout) {
    // v1 prefix: 8 floats (32) + u16 coast_delay (2) + 2 u8 (2) = 36.
    // #534 appended: 2 floats (8) + u8 flight_stabilization_law (1) = 45.
    // The append deliberately breaks the "floats first" ordering so that the
    // offsets 0..35 below stay FROZEN — that is what lets a 36-byte-era peer
    // parse a 45-byte frame's prefix instead of misparsing it.  Do not
    // "tidy" this by moving kp/kd up with the other floats.
    EXPECT_EQ(sizeof(FlightStabilizationConfigData), 45u);
    EXPECT_EQ(offsetof(FlightStabilizationConfigData, nav_gain),         0u);
    EXPECT_EQ(offsetof(FlightStabilizationConfigData, max_accel_mps2),   4u);
    EXPECT_EQ(offsetof(FlightStabilizationConfigData, accel_to_fin_deg), 8u);
    EXPECT_EQ(offsetof(FlightStabilizationConfigData, max_fin_deg),      12u);
    EXPECT_EQ(offsetof(FlightStabilizationConfigData, min_speed_mps),    16u);
    EXPECT_EQ(offsetof(FlightStabilizationConfigData, target_e_m),       20u);
    EXPECT_EQ(offsetof(FlightStabilizationConfigData, target_n_m),       24u);
    EXPECT_EQ(offsetof(FlightStabilizationConfigData, target_alt_m),     28u);
    EXPECT_EQ(offsetof(FlightStabilizationConfigData, coast_delay_ms),   32u);
    EXPECT_EQ(offsetof(FlightStabilizationConfigData, enable),           34u);
    EXPECT_EQ(offsetof(FlightStabilizationConfigData, target_mode),      35u);
    EXPECT_EQ(offsetof(FlightStabilizationConfigData, kp_pos_per_s2),    36u);
    EXPECT_EQ(offsetof(FlightStabilizationConfigData, kd_vel_per_s),     40u);
    EXPECT_EQ(offsetof(FlightStabilizationConfigData, flight_stabilization_law),     44u);
    // The 45-byte frame must still fit the OC->FC combined-read window:
    // framed = 4 (sync/hdr) + 1 (type) + 1 (len) + 45 + 2 (crc) = 53, staged
    // after a 10-byte status response inside FC_COMBINED_READ_SIZE (96).
    EXPECT_LE(10u + 4u + 1u + 1u + sizeof(FlightStabilizationConfigData) + 2u, 96u);
}

TEST(RocketComputerTypes, FlightStabilizationConfigFrame_Layout) {
    // cmd 65 v3: the 45-byte FlightStabilizationConfigData, then the tilt limits
    // appended at 45 — unaligned, and that is the point: the v2 frame stays
    // a byte-exact prefix.
    EXPECT_EQ(sizeof(FlightStabilizationTiltLimitData), 8u);
    EXPECT_EQ(offsetof(FlightStabilizationTiltLimitData, tilt_limit_boost_deg), 0u);
    EXPECT_EQ(offsetof(FlightStabilizationTiltLimitData, tilt_limit_coast_deg), 4u);
    // v4: the rate and tilt terms appended at 53, for the same reason.
    EXPECT_EQ(sizeof(FlightStabilizationRateTiltData), 17u);
    EXPECT_EQ(offsetof(FlightStabilizationRateTiltData, gain_fall_speed_mps),    0u);
    EXPECT_EQ(offsetof(FlightStabilizationRateTiltData, rate_damp_deg_per_rps),  4u);
    EXPECT_EQ(offsetof(FlightStabilizationRateTiltData, boost_tilt_deg_per_rad), 8u);
    EXPECT_EQ(offsetof(FlightStabilizationRateTiltData, fin_pulse_deg),         12u);
    EXPECT_EQ(offsetof(FlightStabilizationRateTiltData, present),               16u);
    EXPECT_EQ(sizeof(FlightStabilizationConfigFrame), 70u);
    EXPECT_EQ(offsetof(FlightStabilizationConfigFrame, config),     0u);
    EXPECT_EQ(offsetof(FlightStabilizationConfigFrame, tilt),      45u);
    EXPECT_EQ(offsetof(FlightStabilizationConfigFrame, rate_tilt), 53u);
    // Still fits the OC->FC combined-read window: 10 + 4 + 1 + 1 + 70 + 2 = 88.
    EXPECT_LE(10u + 4u + 1u + 1u + sizeof(FlightStabilizationConfigFrame) + 2u, 96u);

    // A 45-byte frame from an older app, as the OC relays it: copied into a
    // zeroed frame, the config intact and both limits 0 ("keep yours").
    FlightStabilizationConfigData g{};
    g.nav_gain = 4.0f; g.kd_vel_per_s = 1.5f; g.flight_stabilization_law = GUIDE_LAW_STATION_KEEP;
    uint8_t frame[sizeof(FlightStabilizationConfigFrame)] = {};
    memcpy(frame, &g, sizeof(g));
    FlightStabilizationConfigFrame f;
    memcpy(&f, frame, sizeof(f));
    EXPECT_FLOAT_EQ(f.config.nav_gain, 4.0f);
    EXPECT_FLOAT_EQ(f.config.kd_vel_per_s, 1.5f);
    EXPECT_EQ((unsigned)f.config.flight_stabilization_law, (unsigned)GUIDE_LAW_STATION_KEEP);
    EXPECT_EQ(f.tilt.tilt_limit_boost_deg, 0.0f);
    EXPECT_EQ(f.tilt.tilt_limit_coast_deg, 0.0f);
    EXPECT_EQ((unsigned)f.rate_tilt.present, 0u);

    // A 53-byte frame from an app that knows the tilt limits but not the rate
    // and tilt terms: `present` 0 says so, or their zeros would read as "off"
    // and an older app would switch off what a newer one set.
    FlightStabilizationTiltLimitData t{};
    t.tilt_limit_boost_deg = 25.0f; t.tilt_limit_coast_deg = 32.5f;
    memcpy(frame + sizeof(g), &t, sizeof(t));
    memcpy(&f, frame, sizeof(f));
    EXPECT_FLOAT_EQ(f.tilt.tilt_limit_boost_deg, 25.0f);
    EXPECT_FLOAT_EQ(f.tilt.tilt_limit_coast_deg, 32.5f);
    EXPECT_EQ((unsigned)f.rate_tilt.present, 0u);
}

TEST(RocketComputerTypes, PyroConfigFrame_Layout) {
    // cmd 34 / PYRO_CONFIG_MSG since the ascent modes: the 24-byte
    // PyroConfigData, then the tilt when it fires, one byte per channel at
    // 24, then the rest of the ascent limits at 28 (since-launch tilt, min
    // height, min climb, delay until), so the 24- and 28-byte frames stay
    // byte-exact prefixes.
    EXPECT_EQ(sizeof(PyroAscentConfigData), 4u);
    EXPECT_EQ(sizeof(PyroAscentLimitsData), 48u);
    EXPECT_EQ(sizeof(PyroConfigFrame), 76u);
    EXPECT_EQ(offsetof(PyroConfigFrame, config), 0u);
    EXPECT_EQ(offsetof(PyroConfigFrame, ascent), 24u);
    EXPECT_EQ(offsetof(PyroConfigFrame, limits), 28u);
    // Fits the OC->FC combined-read window: 10 + 4 + 1 + 1 + 76 + 2 = 94.
    EXPECT_LE(10u + 4u + 1u + 1u + sizeof(PyroConfigFrame) + 2u, 96u);

    // A 24-byte frame from an older app, as the OC relays it: copied into a
    // zeroed frame, the config intact and every tilt lockout 0 ("not set").
    PyroConfigData c{};
    c.ch2_enabled = 1; c.ch2_trigger_mode = PYRO_TRIGGER_ALTITUDE_ON_DESCENT; c.ch2_trigger_value = 150.0f;
    uint8_t buf[sizeof(PyroConfigFrame)] = {};
    memcpy(buf, &c, sizeof(c));
    PyroConfigFrame f;
    memcpy(&f, buf, sizeof(f));
    EXPECT_EQ(f.config.ch2_enabled, 1u);
    EXPECT_FLOAT_EQ(f.config.ch2_trigger_value, 150.0f);
    for (int i = 0; i < 4; ++i) EXPECT_EQ(f.ascent.max_tilt_deg[i], 0u) << i;
    // And every ascent limit 0 ("not given": flies as before them).
    for (int i = 0; i < 4; ++i)
    {
        EXPECT_EQ(f.limits.max_tilt_ever_deg[i], 0u) << i;
        EXPECT_EQ(f.limits.min_height_m[i], 0.0f) << i;
        EXPECT_EQ(f.limits.min_climb_mps[i], 0.0f) << i;
        EXPECT_EQ(f.limits.until_tilt_deg[i], 0u) << i;   // delay until off
    }

    // The trigger modes are wire values.
    EXPECT_EQ(PYRO_TRIGGER_TIME_AFTER_APOGEE, 0u);
    EXPECT_EQ(PYRO_TRIGGER_ALTITUDE_ON_DESCENT, 1u);
    EXPECT_EQ(PYRO_TRIGGER_TIME_AFTER_LAUNCH, 2u);
    EXPECT_EQ(PYRO_TRIGGER_TIME_AFTER_BURNOUT, 3u);
}

TEST(RocketComputerTypes, FlightStabilizationLawCodes_MatchFlightStabilizationLibrary) {
    // Wire codes mirror TR_FlightStabilization::Mode by value.  The library is not
    // linked into the host test build, so this pins the wire side only; the
    // FC pins the pair with a static_assert at each configure site.
    EXPECT_EQ(GUIDE_LAW_PN,           0u);
    EXPECT_EQ(GUIDE_LAW_STATION_KEEP, 1u);
    EXPECT_EQ(GUIDE_LAW_MAX,          GUIDE_LAW_STATION_KEEP);
}

TEST(RocketComputerTypes, FlightStabilizationTelemData_Layout) {
    // Logged as FLIGHT_STABILIZATION_TELEM_MSG (0xCA): u32 + 7 i16 + u8 = 19, packed.
    EXPECT_EQ(sizeof(FlightStabilizationTelemData), 19u);
    EXPECT_EQ(offsetof(FlightStabilizationTelemData, time_us),            0u);
    EXPECT_EQ(offsetof(FlightStabilizationTelemData, accel_cmd_n_cmps2),  4u);
    EXPECT_EQ(offsetof(FlightStabilizationTelemData, accel_cmd_e_cmps2),  6u);
    EXPECT_EQ(offsetof(FlightStabilizationTelemData, lateral_offset_cm),  8u);
    EXPECT_EQ(offsetof(FlightStabilizationTelemData, los_angle_cdeg),     10u);
    EXPECT_EQ(offsetof(FlightStabilizationTelemData, closing_vel_cmps),   12u);
    EXPECT_EQ(offsetof(FlightStabilizationTelemData, pitch_fin_cmd_cdeg), 14u);
    EXPECT_EQ(offsetof(FlightStabilizationTelemData, yaw_fin_cmd_cdeg),   16u);
    EXPECT_EQ(offsetof(FlightStabilizationTelemData, guid_flags),         18u);
}

TEST(RocketComputerTypes, FinStatusData_Layout) {
    // Logged as FIN_STATUS_MSG (0x76): u32 + 4 i16 commands + 4 u16 pulses +
    // u8 flags + u8 version = 22, packed.
    EXPECT_EQ(sizeof(FinStatusData), 22u);
    EXPECT_EQ(offsetof(FinStatusData, time_us),        0u);
    EXPECT_EQ(offsetof(FinStatusData, fin_cmd_cdeg),   4u);
    EXPECT_EQ(offsetof(FinStatusData, fin_pulse_us),   12u);
    EXPECT_EQ(offsetof(FinStatusData, flags),          20u);
    EXPECT_EQ(offsetof(FinStatusData, version),        21u);
    EXPECT_EQ(FIN_STATUS_VERSION, 1u);
    EXPECT_EQ(FIN_STATUS_FLAG_FLIGHT_STABILIZATION_ACTIVE, 1u);
    EXPECT_EQ(FIN_STATUS_FLAG_SERVO_ENABLED,   2u);
    EXPECT_EQ(FIN_STATUS_FLAG_OUTPUTS_LOCKED,  4u);
    EXPECT_EQ(FIN_STATUS_FLAG_PHYSICAL_SAT,    8u);
    EXPECT_EQ(FIN_STATUS_MIXER_SAT_SHIFT,      4u);
}

TEST(RocketComputerTypes, FlightStabilizationIdData_Layout) {
    // FLIGHT_STABILIZATION_ID_MSG (0x77): u32 + u16 + 8 i16 + 4 i16 + 4 u16 + u16 +
    // 2 i16 + u8 + u16 + u8 = 44, packed.
    EXPECT_EQ(sizeof(FlightStabilizationIdData), 44u);
    EXPECT_EQ(offsetof(FlightStabilizationIdData, time_us),        0u);
    EXPECT_EQ(offsetof(FlightStabilizationIdData, qbar_pa),        4u);
    EXPECT_EQ(offsetof(FlightStabilizationIdData, v_total_cmps),   6u);
    EXPECT_EQ(offsetof(FlightStabilizationIdData, alpha_cdeg),     8u);
    EXPECT_EQ(offsetof(FlightStabilizationIdData, beta_cdeg),      10u);
    EXPECT_EQ(offsetof(FlightStabilizationIdData, p_ddps),         12u);
    EXPECT_EQ(offsetof(FlightStabilizationIdData, q_ddps),         14u);
    EXPECT_EQ(offsetof(FlightStabilizationIdData, r_ddps),         16u);
    EXPECT_EQ(offsetof(FlightStabilizationIdData, fin_cmd_cdeg),   18u);
    EXPECT_EQ(offsetof(FlightStabilizationIdData, fin_pulse_us),   26u);
    EXPECT_EQ(offsetof(FlightStabilizationIdData, accel_to_fin_x1000), 34u);
    EXPECT_EQ(offsetof(FlightStabilizationIdData, target_e_cm),    36u);
    EXPECT_EQ(offsetof(FlightStabilizationIdData, target_n_cm),    38u);
    EXPECT_EQ(offsetof(FlightStabilizationIdData, law),            40u);
    EXPECT_EQ(offsetof(FlightStabilizationIdData, flags),          41u);
    EXPECT_EQ(offsetof(FlightStabilizationIdData, version),        43u);
    EXPECT_EQ(FLIGHT_STABILIZATION_ID_VERSION, 1u);
    EXPECT_EQ(FLIGHT_STABILIZATION_ID_FLAG_ACTIVE, 1u);
    EXPECT_EQ(FLIGHT_STABILIZATION_ID_FLAG_ROLL_ONLY, 4u);
    EXPECT_EQ(FLIGHT_STABILIZATION_ID_FLAG_PHYS_SAT, 512u);
    EXPECT_EQ(FLIGHT_STABILIZATION_ID_FLAG_EKF_INVALID, 2048u);
}

TEST(RocketComputerTypes, FinConfigData_Layout) {
    // Wire struct relayed app→OC→BS→FC; size is hardcoded in the relay paths.
    EXPECT_EQ(sizeof(FinConfigData), 18u);
    EXPECT_EQ(offsetof(FinConfigData, azimuth_deg),       0u);
    EXPECT_EQ(offsetof(FinConfigData, reverse_mask),      16u);
    EXPECT_EQ(offsetof(FinConfigData, roll_reverse_mask), 17u);
}

TEST(RocketComputerTypes, MaxPayload_CoversAllTypes) {
    // MAX_PAYLOAD must be >= every packed struct that can be a frame payload
    EXPECT_GE(MAX_PAYLOAD, sizeof(GNSSData));
    EXPECT_GE(MAX_PAYLOAD, sizeof(BMP585Data));
    EXPECT_GE(MAX_PAYLOAD, sizeof(ISM6HG256Data));
    EXPECT_GE(MAX_PAYLOAD, sizeof(MMC5983MAData));
    EXPECT_GE(MAX_PAYLOAD, sizeof(POWERData));
    EXPECT_GE(MAX_PAYLOAD, sizeof(NonSensorData));
    EXPECT_GE(MAX_PAYLOAD, sizeof(LoRaFastData));
    EXPECT_GE(MAX_PAYLOAD, sizeof(LoRaSlowData));
    EXPECT_GE(MAX_PAYLOAD, sizeof(RollProfileData));

    // MAX_FRAME = 4 (preamble) + 1 (type) + 1 (len) + MAX_PAYLOAD + 2 (CRC16)
    EXPECT_EQ(MAX_FRAME, 4u + 1u + 1u + MAX_PAYLOAD + 2u);
}

TEST(RocketComputerTypes, LoRaFlagEncoding) {
    // Verify LORA_* constants are consistent
    EXPECT_EQ(LORA_LAUNCH,     1u << 0);
    EXPECT_EQ(LORA_VEL_APOGEE, 1u << 1);
    EXPECT_EQ(LORA_ALT_APOGEE, 1u << 2);
    EXPECT_EQ(LORA_ALT_LANDED, 1u << 3);
    EXPECT_EQ(LORA_STATE_SHIFT, 4u);
    EXPECT_EQ(LORA_CAMERA_REC, 1u << 7);

    // Rocket state fits in 3 bits (values 0-4)
    for (uint8_t s = 0; s <= 4; s++) {
        uint8_t encoded = (s << LORA_STATE_SHIFT);
        uint8_t decoded = (encoded >> LORA_STATE_SHIFT) & 0x07;
        EXPECT_EQ(decoded, s);
    }
}

// ============================================================================
// Issues #40 / #41 phase 3: channel-set selection from scan
// ============================================================================

TEST(LoraNextActiveChannel, BasicWraparoundNoMask) {
    // Empty mask → just (idx + 1) mod n.
    uint8_t mask[LORA_SKIP_MASK_MAX_BYTES] = {0};
    EXPECT_EQ(loraNextActiveChannelIdx(0,  mask, 10), 1);
    EXPECT_EQ(loraNextActiveChannelIdx(9,  mask, 10), 0);  // wrap
    EXPECT_EQ(loraNextActiveChannelIdx(5,  mask, 10), 6);
}

TEST(LoraNextActiveChannel, SkipsMaskedChannels) {
    uint8_t mask[LORA_SKIP_MASK_MAX_BYTES] = {0};
    // Skip channels 1, 2, 3 — from idx 0 we should jump to idx 4.
    loraSkipMaskSet(mask, 1);
    loraSkipMaskSet(mask, 2);
    loraSkipMaskSet(mask, 3);
    EXPECT_EQ(loraNextActiveChannelIdx(0, mask, 10), 4);
    // From the last unmasked we should wrap past masked back to 0.
    EXPECT_EQ(loraNextActiveChannelIdx(9, mask, 10), 0);
}

TEST(LoraNextActiveChannel, SkipsAcrossWrap) {
    uint8_t mask[LORA_SKIP_MASK_MAX_BYTES] = {0};
    // Skip 9 (last) — from 8, wrap should go to 0, not 9.
    loraSkipMaskSet(mask, 9);
    EXPECT_EQ(loraNextActiveChannelIdx(8, mask, 10), 0);
}

TEST(LoraNextActiveChannel, AllMaskedDegenerateSafe) {
    // Defensive — should never happen in practice (FCC floor prevents
    // it), but loraNextActiveChannelIdx must still make progress.
    uint8_t mask[LORA_SKIP_MASK_MAX_BYTES];
    for (size_t i = 0; i < LORA_SKIP_MASK_MAX_BYTES; i++) mask[i] = 0xFF;
    const uint8_t next = loraNextActiveChannelIdx(0, mask, 10);
    EXPECT_LT(next, 10);  // Some valid index in range; just don't crash.
}

TEST(LoraSelectChannelSet, NoScanResultsLeavesEmptyMask) {
    // No scan input: skip-mask all-zero, n_channels reflects the BW table.
    // Rendezvous freq is no longer computed by this function (it's
    // compile-time hardcoded — see LORA_FACTORY_RENDEZVOUS_MHZ).
    LoRaChannelSetSelection out{};
    loraSelectChannelSet(nullptr, nullptr, 0, /*bw_khz=*/250.0f, &out);
    EXPECT_EQ(out.n_channels, loraChannelCount(250.0f));
    for (size_t i = 0; i < LORA_SKIP_MASK_MAX_BYTES; i++)
        EXPECT_EQ(out.skip_mask[i], 0u) << "byte " << i;
}

TEST(LoraSelectChannelSet, NoiseAboveThresholdGetsSkipped) {
    // Build a synthetic scan that covers the BW=125 hop table (139
    // channels, FCC floor 50).  Every grid point quiet at -110 dBm
    // except a couple loud spikes well above median + 15.  Loud
    // channels should be skipped while the floor stays satisfied.
    const uint8_t n_chan = loraChannelCount(125.0f);
    const size_t  N      = n_chan;
    float  freqs[160];   // > LORA_SKIP_MASK_MAX_BYTES * 8 for safety
    int8_t rssi[160];
    for (size_t i = 0; i < N; i++) {
        freqs[i] = loraChannelMHz(125.0f, (uint8_t)i);
        rssi[i]  = -110;
    }
    rssi[10] = -60;   // very loud
    rssi[55] = -50;   // very loud
    LoRaChannelSetSelection out{};
    loraSelectChannelSet(freqs, rssi, N, 125.0f, &out);

    EXPECT_EQ(out.n_channels, n_chan);
    EXPECT_TRUE (loraSkipMaskTest(out.skip_mask, 10));
    EXPECT_TRUE (loraSkipMaskTest(out.skip_mask, 55));
    EXPECT_FALSE(loraSkipMaskTest(out.skip_mask, 11));
    EXPECT_FALSE(loraSkipMaskTest(out.skip_mask, 0));
}

TEST(LoraSelectChannelSet, FccFloorEnforced_BW250) {
    // BW=250 → fhss_min=50.  If the relative threshold would skip more
    // than (n - 50), enforce the floor by keeping the K quietest active.
    const uint8_t n = loraChannelCount(250.0f);
    ASSERT_GE(n, 50u);

    constexpr size_t M = 70;  // assume n ≥ 50; build at-channel-rate scan
    ASSERT_GE(n, M / 2);
    float  freqs[M];
    int8_t rssi[M];
    for (size_t i = 0; i < M; i++) {
        freqs[i] = 902.125f + (float)i * 0.375f;
        // Make almost every channel "loud" — this would naively skip
        // them all.  A handful are quiet.
        rssi[i] = (i % 5 == 0) ? -100 : -50;
    }
    LoRaChannelSetSelection out{};
    loraSelectChannelSet(freqs, rssi, M, 250.0f, &out);

    // Count active (non-skipped).  Must be ≥ fhss_min = 50.
    uint8_t active = 0;
    for (uint8_t i = 0; i < out.n_channels; i++)
        if (!loraSkipMaskTest(out.skip_mask, i)) active++;
    EXPECT_GE(active, loraFhssMinChannels(250.0f));
}

TEST(LoraSelectChannelSet, AllQuietSkipsNothing) {
    // If every scan point is roughly the same RSSI, no channel exceeds
    // median+15 and the mask stays empty.
    constexpr size_t N = 53;
    float  freqs[N];
    int8_t rssi[N];
    for (size_t i = 0; i < N; i++) {
        freqs[i] = 902.0f + (float)i * 0.5f;
        rssi[i]  = -105 + (int8_t)(i % 3);  // tiny variation
    }
    LoRaChannelSetSelection out{};
    loraSelectChannelSet(freqs, rssi, N, 250.0f, &out);

    for (uint8_t i = 0; i < out.n_channels; i++)
        EXPECT_FALSE(loraSkipMaskTest(out.skip_mask, i)) << "channel " << (int)i;
}

TEST(LoraFhssMinChannels, BoundaryValues) {
    EXPECT_EQ(loraFhssMinChannels(125.0f), 50u);  // narrow → strict
    EXPECT_EQ(loraFhssMinChannels(250.0f), 50u);  // exactly 250 — at boundary
    EXPECT_EQ(loraFhssMinChannels(500.0f), 25u);  // wide → relaxed
}

// ============================================================================
// Issue #136: BS auto-acquire single-channel picker
// ============================================================================

TEST(LoraPickQuietestChannel, EmptyScanFallsBackToRendezvous) {
    EXPECT_FLOAT_EQ(loraPickQuietestChannelMHz(nullptr, nullptr, 0, 250.0f),
                    LORA_FACTORY_RENDEZVOUS_MHZ);
}

TEST(LoraPickQuietestChannel, PicksLowestRssiChannel) {
    // Use the channel table itself as the scan grid so every channel
    // maps to exactly one scan bin (no aliasing).  Then drop one bin's
    // RSSI far below the rest and verify the picker snaps to it.
    constexpr float BW = 250.0f;
    const uint8_t n = loraChannelCount(BW);
    ASSERT_GT(n, 5u);

    const uint8_t target_idx = (uint8_t)(n / 3);
    const float target_mhz = loraChannelMHz(BW, target_idx);

    float  freqs[256];
    int8_t rssi[256];
    for (uint8_t i = 0; i < n; i++) {
        freqs[i] = loraChannelMHz(BW, i);
        rssi[i]  = -80;
    }
    rssi[target_idx] = -120;  // clear winner

    const float picked = loraPickQuietestChannelMHz(freqs, rssi, n, BW);
    EXPECT_NEAR(picked, target_mhz, 0.01f);
}

TEST(LoraPickQuietestChannel, TiesFavorLowerIndex) {
    // When all bins are equal, the picker walks the channel table in
    // order and keeps the first one (lowest index = lowest freq, since
    // loraChannelMHz is monotonic).
    constexpr float BW = 250.0f;
    constexpr size_t N = 53;
    float  freqs[N];
    int8_t rssi[N];
    for (size_t i = 0; i < N; i++) {
        freqs[i] = 902.0f + (float)i * 0.5f;
        rssi[i]  = -95;
    }
    const float picked = loraPickQuietestChannelMHz(freqs, rssi, N, BW);
    EXPECT_FLOAT_EQ(picked, loraChannelMHz(BW, 0));
}

// ============================================================================
// Issues #40 / #41: per-packet channel hopping — state gate
// ============================================================================

TEST(ShouldHopInState, TelemetryStatesHopGroundSetupStatesDont) {
    // #150: every state that streams full-rate (2 Hz) telemetry hops —
    // that's what keeps per-frequency airtime under the FCC 15.247 FHSS
    // occupancy bound.  LANDED transmits just as hard as INFLIGHT, so it
    // hops too (parking 2 Hz on one channel is ~2.1 s per 10 s, 5x the
    // 0.4 s bound).  Ground setup states (INIT/READY/MAG_CAL) stay on
    // the static channel so config and the initial handshake stay simple.
    EXPECT_FALSE(shouldHopInState(INITIALIZATION));
    EXPECT_FALSE(shouldHopInState(READY));
    EXPECT_TRUE (shouldHopInState(PRELAUNCH));
    EXPECT_TRUE (shouldHopInState(INFLIGHT));
    EXPECT_TRUE (shouldHopInState(LANDED));
    EXPECT_FALSE(shouldHopInState(MAG_CALIBRATION));
}

TEST(ShouldHopInState, Uint8OverloadMatchesEnum) {
    // The BS receives state numerically from the LoRa downlink, so the
    // uint8_t overload must agree bit-for-bit with the enum overload.
    for (uint8_t s = 0; s <= 5; s++)
    {
        EXPECT_EQ(shouldHopInState(s),
                  shouldHopInState((RocketState)s)) << "state=" << (int)s;
    }
}

// ============================================================================
// Issues #40 / #41: channel-set helpers
// ============================================================================

TEST(LoRaChannelSet, FastPreset_BW500) {
    // BW=500 kHz at 1.5× spacing covers 902-928 MHz with ~35 channels.
    // Channel 0 sits half a BW above 902.0 (=902.25); channels never
    // straddle either band edge.
    const float bw_khz = 500.0f;
    const uint8_t n = loraChannelCount(bw_khz);
    EXPECT_GE(n, 25);  // FCC FHSS minimum for BW > 250 kHz
    EXPECT_LE(n, 60);  // sanity ceiling

    EXPECT_NEAR(loraChannelMHz(bw_khz, 0), 902.25f, 1e-3f);
    // First channel's lower edge must not cross the band low edge.
    EXPECT_GE(loraChannelMHz(bw_khz, 0) - bw_khz / 2000.0f, LORA_BAND_LO_MHZ);
    // Last channel's upper edge must not cross the band high edge.
    EXPECT_LE(loraChannelMHz(bw_khz, n - 1) + bw_khz / 2000.0f, LORA_BAND_HI_MHZ);
    // Out-of-range index returns 0.0 sentinel.
    EXPECT_FLOAT_EQ(loraChannelMHz(bw_khz, n), 0.0f);
}

TEST(LoRaChannelSet, StandardPreset_BW250) {
    const uint8_t n = loraChannelCount(250.0f);
    EXPECT_GE(n, 50);  // FCC FHSS minimum for BW ≤ 250 kHz
    EXPECT_NEAR(loraChannelMHz(250.0f, 0), 902.125f, 1e-3f);
    EXPECT_LE(loraChannelMHz(250.0f, n - 1) + 0.125f, LORA_BAND_HI_MHZ);
}

TEST(LoRaChannelSet, MaxRangePreset_BW125) {
    const uint8_t n = loraChannelCount(125.0f);
    EXPECT_GE(n, 100);  // narrow BW packs many channels
    EXPECT_LE(loraChannelMHz(125.0f, n - 1) + 0.0625f, LORA_BAND_HI_MHZ);
}

TEST(LoRaChannelSet, ChannelsAreEvenlySpaced) {
    // Adjacent centres differ by exactly 1.5 × BW.
    const float bw_khz = 250.0f;
    const float expected_step_mhz = (bw_khz / 1000.0f) * LORA_CHANNEL_SPACING_X;
    EXPECT_NEAR(loraChannelMHz(bw_khz, 1) - loraChannelMHz(bw_khz, 0),
                expected_step_mhz, 1e-4f);
    EXPECT_NEAR(loraChannelMHz(bw_khz, 10) - loraChannelMHz(bw_khz, 9),
                expected_step_mhz, 1e-4f);
}

TEST(LoRaChannelSet, ZeroOrNegativeBwReturnsZero) {
    // Defensive: callers shouldn't hit this, but we don't want UB.
    EXPECT_EQ(loraChannelCount(0.0f),  0);
    EXPECT_EQ(loraChannelCount(-1.0f), 0);
}

// ============================================================================
// Issue #71: rendezvous protocol & lock-for-flight helpers
// ============================================================================

TEST(RocketComputerTypes, RocketState_NumericValues) {
    // The wire protocol depends on these exact values — both ends must
    // agree, and the host-side BS firmware decodes uint8_t state directly.
    // If the enum order changes, the BS's freq-lock logic + everything
    // downstream breaks silently.
    EXPECT_EQ(static_cast<uint8_t>(INITIALIZATION), 0u);
    EXPECT_EQ(static_cast<uint8_t>(READY),          1u);
    EXPECT_EQ(static_cast<uint8_t>(PRELAUNCH),      2u);
    EXPECT_EQ(static_cast<uint8_t>(INFLIGHT),       3u);
    EXPECT_EQ(static_cast<uint8_t>(LANDED),         4u);
}

TEST(RocketComputerTypes, LoRaCmdHeartbeat_DoesNotCollide) {
    // The heartbeat cmd must not collide with any of the existing command
    // bytes the rocket / base station already use.  Existing commands
    // span 1..60 today; 0xFE was chosen as deliberately out-of-band so
    // we have headroom for new low-numbered commands.
    EXPECT_EQ(LORA_CMD_HEARTBEAT, 0xFE);
    EXPECT_NE(LORA_CMD_HEARTBEAT, LORA_BEACON_SYNC);
    // Above the highest currently-used command byte (60 = freq scan)
    EXPECT_GT(LORA_CMD_HEARTBEAT, 60);
}

// ============================================================================
// "LoRa off" — the transmit mute (BLE cmd 68 / uplink cmd 68)
// ============================================================================

TEST(LoraCmdSetTxDisabled, IdIsStableAndCollidesWithNothing) {
    // ONE number for two transports: the app's BLE command to a rocket and
    // the base station's relayed uplink command are the same byte, so a
    // renumber here is a coordinated firmware + both-apps change.
    EXPECT_EQ(LORA_CMD_SET_TX_DISABLED, 68u);
    // Must not land on any other LoRa uplink command.
    EXPECT_NE(LORA_CMD_SET_TX_DISABLED, LORA_CMD_CHANNEL_SET);
    EXPECT_NE(LORA_CMD_SET_TX_DISABLED, LORA_CMD_HOP_PAUSE);
    EXPECT_NE(LORA_CMD_SET_TX_DISABLED, LORA_CMD_SET_HOP_DISABLED);
    EXPECT_NE(LORA_CMD_SET_TX_DISABLED, LORA_CMD_HEARTBEAT);
    // Nor on the beacon discriminator, which shares the same air.
    EXPECT_NE(LORA_CMD_SET_TX_DISABLED, LORA_BEACON_SYNC);
}

TEST(LoraTxMuteChangeAllowed, MuteRefusedOnlyInFlight) {
    // Muting an airborne rocket throws away the only link that says where it
    // is, and nothing on the ground would notice until it landed somewhere
    // unknown.  Every other state may be muted — the pad states are the whole
    // point of the feature, and LANDED is where a recovered rocket gets shut
    // up before the drive home.
    EXPECT_FALSE(loraTxMuteChangeAllowed(true, INFLIGHT));
    EXPECT_TRUE(loraTxMuteChangeAllowed(true, INITIALIZATION));
    EXPECT_TRUE(loraTxMuteChangeAllowed(true, READY));
    EXPECT_TRUE(loraTxMuteChangeAllowed(true, PRELAUNCH));
    EXPECT_TRUE(loraTxMuteChangeAllowed(true, LANDED));
}

TEST(LoraTxMuteChangeAllowed, UnmuteAllowedEverywhere) {
    // The asymmetry is the point.  Un-muting can only ADD telemetry, and a
    // rocket that took off muted must stay recoverable — refusing this in
    // flight would close the one door left open by keeping the receiver up.
    for (uint8_t st = 0; st <= (uint8_t)LANDED; ++st)
    {
        EXPECT_TRUE(loraTxMuteChangeAllowed(false, (RocketState)st))
            << "un-mute refused in state " << (unsigned)st;
    }
}

TEST(LoraTxMuteChangeAllowed, MatchesTheUint8Overload) {
    // The uplink handler has the state as a raw wire byte; the BLE handler has
    // the enum.  Both must decide identically or the same command would mean
    // different things over the two transports.
    for (uint8_t st = 0; st <= (uint8_t)LANDED; ++st)
    {
        EXPECT_EQ(loraTxMuteChangeAllowed(true,  st),
                  loraTxMuteChangeAllowed(true,  (RocketState)st));
        EXPECT_EQ(loraTxMuteChangeAllowed(false, st),
                  loraTxMuteChangeAllowed(false, (RocketState)st));
    }
}

TEST(FreqLockForFlight, InflightLatchesOn) {
    // Any state transition into INFLIGHT must set the lock, regardless
    // of the previous value.
    EXPECT_TRUE(computeFreqLockForFlight(false, INFLIGHT));
    EXPECT_TRUE(computeFreqLockForFlight(true,  INFLIGHT));
}

TEST(FreqLockForFlight, ReadyClearsLock) {
    // Returning to READY (e.g. user reset between flights) clears the
    // lock so recovery / config changes are allowed again.
    EXPECT_FALSE(computeFreqLockForFlight(true,  READY));
    EXPECT_FALSE(computeFreqLockForFlight(false, READY));
}

TEST(FreqLockForFlight, LandedClearsLock) {
    // Critical post-flight transition: rocket lands, state goes
    // INFLIGHT → LANDED.  The lock must clear so silence recovery is
    // available again to relocate a rocket that drifted to a field 800m
    // away.  Symmetrical with READY for clearing.
    EXPECT_FALSE(computeFreqLockForFlight(true,  LANDED));
    EXPECT_FALSE(computeFreqLockForFlight(false, LANDED));
}

TEST(FreqLockForFlight, PrelaunchPreservesLock) {
    // PRELAUNCH must NOT clear the lock.  The "rocket regains GPS lock
    // on the ground after a flight" path goes LANDED → PRELAUNCH on
    // the FlightComputer; if PRELAUNCH cleared the lock we'd have
    // already cleared it on LANDED, but this guarantees the same
    // input-output if e.g. the FC briefly oscillates LANDED↔PRELAUNCH
    // around the boundary.
    EXPECT_TRUE(computeFreqLockForFlight(true,  PRELAUNCH));
    EXPECT_FALSE(computeFreqLockForFlight(false, PRELAUNCH));
}

TEST(FreqLockForFlight, InitializationPreservesLock) {
    // INITIALIZATION shouldn't toggle the lock either way — the rocket
    // is just booting and we don't have enough info to make a call.
    EXPECT_TRUE(computeFreqLockForFlight(true,  INITIALIZATION));
    EXPECT_FALSE(computeFreqLockForFlight(false, INITIALIZATION));
}

TEST(FreqLockForFlight, FullFlightSequence) {
    // Walk a typical flight start-to-finish and verify the lock is on
    // exactly during INFLIGHT (and stays on through any LANDED→PRELAUNCH
    // glitch — though here we go straight LANDED → READY for the next
    // flight prep, which clears it).
    bool locked = false;

    locked = computeFreqLockForFlight(locked, INITIALIZATION);
    EXPECT_FALSE(locked);
    locked = computeFreqLockForFlight(locked, READY);
    EXPECT_FALSE(locked);
    locked = computeFreqLockForFlight(locked, PRELAUNCH);
    EXPECT_FALSE(locked);  // unchanged from previous unlocked state
    locked = computeFreqLockForFlight(locked, INFLIGHT);
    EXPECT_TRUE(locked);   // latch on
    locked = computeFreqLockForFlight(locked, LANDED);
    EXPECT_FALSE(locked);  // post-flight clear
    locked = computeFreqLockForFlight(locked, PRELAUNCH);
    EXPECT_FALSE(locked);  // next flight: prelaunch keeps unlocked
    locked = computeFreqLockForFlight(locked, INFLIGHT);
    EXPECT_TRUE(locked);   // and re-locks for the next flight
}

TEST(FreqLockForFlight, Uint8Overload_MatchesEnumOverload) {
    // The base station receives state numerically over LoRa.  The two
    // overloads must produce identical output for every valid state.
    for (uint8_t s = 0; s <= 4; ++s) {
        for (bool prev : {false, true}) {
            EXPECT_EQ(computeFreqLockForFlight(prev, s),
                      computeFreqLockForFlight(prev, static_cast<RocketState>(s)))
                << "state=" << (int)s << " prev=" << prev;
        }
    }
}

TEST(ShouldBeaconInState, AllowsAllExceptInflight) {
    // Beaconing during INITIALIZATION is the key fix that lets the BS
    // find a rocket whose FC hasn't booted yet.  Suppressed only in
    // INFLIGHT to give telemetry every available slot.
    EXPECT_TRUE(shouldBeaconInState(INITIALIZATION));
    EXPECT_TRUE(shouldBeaconInState(READY));
    EXPECT_TRUE(shouldBeaconInState(PRELAUNCH));
    EXPECT_FALSE(shouldBeaconInState(INFLIGHT));
    EXPECT_TRUE(shouldBeaconInState(LANDED));
}

// ============================================================================
// Issue #90: coordinated hop pause (cmd 16)
// ============================================================================

TEST(LoraCmdHopPause, IdAndCapAreStable) {
    // Wire constants pinned by the BS-rocket protocol.  Bumping either
    // requires a coordinated firmware update on both sides + iOS app.
    EXPECT_EQ(LORA_CMD_HOP_PAUSE, 16u);
    EXPECT_GT(LORA_HOP_PAUSE_MAX_MS, 0u);
    EXPECT_LE(LORA_HOP_PAUSE_MAX_MS, 65535u);  // must fit u16 wire field
    // Cmd-15 and cmd-16 must not collide.
    EXPECT_NE(LORA_CMD_CHANNEL_SET, LORA_CMD_HOP_PAUSE);
}

TEST(LoraCmdHopPause, WireFormatRoundtrip) {
    // BS-side encode (mirrors startCoordinatedScan in base_station/main.cpp):
    //   payload[0..1] = duration_ms little-endian.
    // Rocket-side decode (mirrors processUplinkCommand cmd 16 arm):
    //   memcpy(&dur, payload, 2).
    for (uint16_t dur : {(uint16_t)1, (uint16_t)100, (uint16_t)12000,
                         (uint16_t)LORA_HOP_PAUSE_MAX_MS, (uint16_t)65535})
    {
        uint8_t payload[2];
        std::memcpy(payload, &dur, 2);
        // Independently verify little-endian byte order so a host with
        // a hypothetical big-endian compiler would catch a regression.
        EXPECT_EQ(payload[0], (uint8_t)(dur & 0xFF));
        EXPECT_EQ(payload[1], (uint8_t)((dur >> 8) & 0xFF));

        uint16_t decoded;
        std::memcpy(&decoded, payload, 2);
        EXPECT_EQ(decoded, dur);
    }
}

TEST(RocketLikelyHopping, HopActiveAlwaysWins) {
    // hop_active=true short-circuits — recency / state irrelevant.
    EXPECT_TRUE(rocketLikelyHopping(/*hop_active=*/true,
                                     /*last_packet_ms=*/0,
                                     /*now_ms=*/100000,
                                     /*last_rocket_state=*/READY,
                                     /*recent_threshold_ms=*/10000));
}

TEST(RocketLikelyHopping, NeverRxFalse) {
    // Fresh boot, never received a packet → not presumed hopping.
    EXPECT_FALSE(rocketLikelyHopping(false, /*last_packet_ms=*/0,
                                      100000, PRELAUNCH, 10000));
}

TEST(RocketLikelyHopping, RecentHopStateTrue) {
    // The #90 case: hop_active false (e.g., last packet had NO_HOP), but
    // we caught it 5 s ago in PRELAUNCH.  Treat as hopping for cmd 60.
    EXPECT_TRUE (rocketLikelyHopping(false, /*last_packet_ms=*/95000,
                                      100000, PRELAUNCH, 10000));
    EXPECT_TRUE (rocketLikelyHopping(false,  95000, 100000, INFLIGHT, 10000));
}

TEST(RocketLikelyHopping, RecentNonHopStateFalse) {
    // Recent RX but in READY/INIT — direct scan path is correct.
    EXPECT_FALSE(rocketLikelyHopping(false, 95000, 100000, READY,         10000));
    EXPECT_FALSE(rocketLikelyHopping(false, 95000, 100000, INITIALIZATION,10000));
    // #150: LANDED hops now (2 Hz telemetry continues after landing), so a
    // recent LANDED packet means a scan must take the coordinated-pause
    // path — a direct scan would drop the link mid-schedule.
    EXPECT_TRUE (rocketLikelyHopping(false, 95000, 100000, LANDED,        10000));
}

// ============================================================================
// Issue #105: observed-loss attribution from the per-TX seq counter
// ============================================================================

// #2008: the gap read against the time between the two frames (500 ms period).
TEST(LoraClassifySeqGap, FirstContactAndDuplicatesAreNotGaps) {
    EXPECT_FALSE(loraClassifySeqGap(-1, 0, 500, 500).valid);
    EXPECT_FALSE(loraClassifySeqGap(7, 7, 500, 500).valid);
    EXPECT_FALSE(loraClassifySeqGap(7, 8, 500, 0).valid);   // no period: nothing to read against
}

TEST(LoraClassifySeqGap, ShortGapsAreLoss) {
    LoraSeqGap g = loraClassifySeqGap(10, 11, 500, 500);
    EXPECT_TRUE(g.valid); EXPECT_FALSE(g.restart); EXPECT_EQ(g.lost, 0u); EXPECT_EQ(g.outage, 0u);
    g = loraClassifySeqGap(10, 13, 1500, 500);
    EXPECT_EQ(g.lost, 2u); EXPECT_EQ(g.outage, 0u); EXPECT_FALSE(g.restart);
    // Early frames (an adjust's half period, a random phase) still fit the slack.
    g = loraClassifySeqGap(10, 11, 110, 500);
    EXPECT_FALSE(g.restart);
    g = loraClassifySeqGap(10, 13, 1250, 500);
    EXPECT_FALSE(g.restart); EXPECT_EQ(g.lost, 2u);
    // Across the 16-bit wrap.
    g = loraClassifySeqGap(65534, 1, 1500, 500);
    EXPECT_FALSE(g.restart); EXPECT_EQ(g.lost, 2u);
}

TEST(LoraClassifySeqGap, LongGapsAreAnOutageAtAnyLength) {
    // 10 s and up: an outage, kept apart from the loss.
    LoraSeqGap g = loraClassifySeqGap(100, 120, 10000, 500);
    EXPECT_FALSE(g.restart); EXPECT_EQ(g.lost, 0u); EXPECT_EQ(g.outage, 19u);
    // 12 minutes: 1,440 frames, past the old 1,000-frame cap, still counted.
    g = loraClassifySeqGap(100, 100 + 1440, 720000, 500);
    EXPECT_FALSE(g.restart); EXPECT_EQ(g.outage, 1439u);
}

TEST(LoraClassifySeqGap, ARestartCountsNothing) {
    // The seq restarts at 0: backwards...
    LoraSeqGap g = loraClassifySeqGap(5000, 0, 8000, 500);
    EXPECT_TRUE(g.valid); EXPECT_TRUE(g.restart); EXPECT_EQ(g.lost + g.outage, 0u);
    // ...or forward across the wrap, further than 8 s of frames: the old rule
    // counted this one as 335 lost frames.
    g = loraClassifySeqGap(65200, 0, 8000, 500);
    EXPECT_TRUE(g.restart); EXPECT_EQ(g.lost + g.outage, 0u);
    // A silence past what 16 bits can tell (9.1 h at 2 Hz) counts nothing.
    g = loraClassifySeqGap(100, 200, 65536u * 500u, 500);
    EXPECT_TRUE(g.restart);
}

TEST(LoraComputeObservedLoss, FirstContactReturnsUnknown) {
    // No prior packet → BS can't compute loss; -1 means "unknown".
    EXPECT_EQ(loraComputeObservedLoss(/*prev_seq=*/-1, /*curr=*/0),    -1);
    EXPECT_EQ(loraComputeObservedLoss(/*prev_seq=*/-1, /*curr=*/200),  -1);
}

TEST(LoraComputeObservedLoss, ConsecutivePacketsHaveZeroLoss) {
    // Healthy link: every TX gets through, gap=0.
    EXPECT_EQ(loraComputeObservedLoss(0, 1),         0);
    EXPECT_EQ(loraComputeObservedLoss(50, 51),       0);
    EXPECT_EQ(loraComputeObservedLoss(65534, 65535), 0);
}

TEST(LoraComputeObservedLoss, SmallForwardJumpsReportRealLoss) {
    // delta=N → (N-1) packets lost between RXes.
    EXPECT_EQ(loraComputeObservedLoss(0, 2),     1);   // missed seq 1
    EXPECT_EQ(loraComputeObservedLoss(0, 11),   10);   // missed 1..10
    EXPECT_EQ(loraComputeObservedLoss(95, 100),  4);   // missed 96..99
    EXPECT_EQ(loraComputeObservedLoss(0, 500), 499);   // far inside default 1000 cap
}

TEST(LoraComputeObservedLoss, WrapAroundIsSeenAsForward) {
    // 16-bit wrap (proto v4): prev near top of u16, curr just past wrap.
    EXPECT_EQ(loraComputeObservedLoss(65530, 5),  10);  // delta=11, loss=10
    EXPECT_EQ(loraComputeObservedLoss(65535, 0),   0);  // exact wrap, no loss
    EXPECT_EQ(loraComputeObservedLoss(65000, 99), 634); // delta=635, loss=634 (still inside cap)
}

TEST(LoraComputeObservedLoss, ImplausibleDeltaReturnsUnknown) {
    // 16-bit math: a "backward" jump only looks implausible once the
    // wrap-forward distance exceeds the threshold.  A reboot near a
    // multiple of 65536 of the prior seq looks like a small forward run
    // — known limitation; cross-check rocket_state to disambiguate.
    EXPECT_EQ(loraComputeObservedLoss(/*prev=*/100, /*curr=*/99),  -1);  // delta=65535
    EXPECT_EQ(loraComputeObservedLoss(/*prev=*/500, /*curr=*/0),   -1);  // delta=65036
    // Threshold is 1000 by default; delta=1001 must trip it.
    EXPECT_EQ(loraComputeObservedLoss(0, 1001),                    -1);
    // delta=1000 is right at the threshold — should still report.
    EXPECT_EQ(loraComputeObservedLoss(0, 1000),                   999);
}

TEST(LoraComputeObservedLoss, AmbiguousRebootIsCountedAsLoss) {
    // Reboot blind spot from proto v3 is GONE for the common case: with
    // 16-bit seq, a rocket that rebooted from seq=200 to seq=0 now has
    // modular delta=65336 (way past the 1000 threshold) and is correctly
    // flagged unknown.  Documenting here so the regression doesn't
    // sneak back in if someone narrows seq again.
    EXPECT_EQ(loraComputeObservedLoss(200, 0),    -1);
    EXPECT_EQ(loraComputeObservedLoss(50000, 0),  -1);
    // The remaining blind spot: a reboot that lands within the
    // plausibility window still looks like real loss.  Operator should
    // disambiguate via rocket_state (INITIALIZATION on fresh boot).
    EXPECT_EQ(loraComputeObservedLoss(/*prev=*/0, /*curr=*/100), 99);
}

TEST(LoraComputeObservedLoss, DuplicateSeqIsAnomaly) {
    // Same seq twice in a row: protocol violation (duplicate or replay).
    // We don't try to be clever — flag as unknown so the operator sees it.
    EXPECT_EQ(loraComputeObservedLoss(7,   7),     -1);
    EXPECT_EQ(loraComputeObservedLoss(65535, 65535), -1);
}

TEST(LoraComputeObservedLoss, CustomThresholdHonoured) {
    // A test or operator can dial the plausibility cap.  At threshold=10
    // a delta of 50 is rejected even though it'd be accepted at default.
    EXPECT_EQ(loraComputeObservedLoss(0, 50, /*plausibility_max=*/10), -1);
    EXPECT_EQ(loraComputeObservedLoss(0,  9, /*plausibility_max=*/10),  8);
    EXPECT_EQ(loraComputeObservedLoss(0, 10, /*plausibility_max=*/10),  9);
}

// The seq-anchored linear schedule these tests covered was replaced on
// 2026-12-10 by the per-network order in LoraHopSchedule.h; its tests are in
// test_lora_hop_schedule.cpp.

TEST(RocketLikelyHopping, StaleRxFalseEvenInHopState) {
    // Same recency window: ON the boundary should still pass; one ms
    // past it should fail.  Keeps the threshold intent unambiguous.
    EXPECT_TRUE (rocketLikelyHopping(false, /*last_packet_ms=*/90000,
                                      100000, PRELAUNCH, 10000));   // exactly 10 s — inclusive
    EXPECT_FALSE(rocketLikelyHopping(false, /*last_packet_ms=*/89999,
                                      100000, PRELAUNCH, 10000));   // 10001 ms ago — too stale
}

// ============================================================================
// LoRa RX SNR floor (#90 follow-up)
// ============================================================================

TEST(LoraMinValidSnrDb, MatchesPerSfTheoreticalFloor) {
    // Per-SF demod-floor − 2 dB margin.  Pinned so a typo in the formula
    // is caught immediately.
    EXPECT_FLOAT_EQ(loraMinValidSnrDb(6),   -7.0f);
    EXPECT_FLOAT_EQ(loraMinValidSnrDb(7),   -9.5f);
    EXPECT_FLOAT_EQ(loraMinValidSnrDb(8),  -12.0f);
    EXPECT_FLOAT_EQ(loraMinValidSnrDb(9),  -14.5f);
    EXPECT_FLOAT_EQ(loraMinValidSnrDb(10), -17.0f);
    EXPECT_FLOAT_EQ(loraMinValidSnrDb(11), -19.5f);
    EXPECT_FLOAT_EQ(loraMinValidSnrDb(12), -22.0f);
}

TEST(LoraMinValidSnrDb, ClampsOutOfRange) {
    // Defensive: a stale SF reading (e.g., uninitialised radio) shouldn't
    // produce a NaN threshold or wrap into a positive number.
    EXPECT_FLOAT_EQ(loraMinValidSnrDb(0),   loraMinValidSnrDb(6));
    EXPECT_FLOAT_EQ(loraMinValidSnrDb(5),   loraMinValidSnrDb(6));
    EXPECT_FLOAT_EQ(loraMinValidSnrDb(13),  loraMinValidSnrDb(12));
    EXPECT_FLOAT_EQ(loraMinValidSnrDb(255), loraMinValidSnrDb(12));
}

TEST(LoraMinValidSnrDb, RejectsFieldLogFalsePositive) {
    // The motivating case: 2026-04-29 field log saw a CRC-passing
    // decode at SNR=-12.8 dB on SF8 that was clearly garbage (zeroed
    // payload, RSSI=-110 dBm).  Threshold for SF8 must reject it.
    constexpr float field_log_snr = -12.8f;
    EXPECT_LT(field_log_snr, loraMinValidSnrDb(8));
}

TEST(LoraMinValidSnrDb, AcceptsGenuineBorderlinePackets) {
    // Conversely, a genuine packet at the SF8 sensitivity floor (-10 dB)
    // must pass, plus a small margin for noise on the SNR estimate.
    EXPECT_GE(-10.0f, loraMinValidSnrDb(8));   // sensitivity floor passes
    EXPECT_GE(-11.0f, loraMinValidSnrDb(8));   // 1 dB below sensitivity still passes
    // SF12 at sensitivity (-20 dB) must also pass.
    EXPECT_GE(-20.0f, loraMinValidSnrDb(12));
}

// --- Full config report (#915) ---
// The OC parses this by memcpy of the whole struct and turns it into readback
// JSON, so a member reordered on the FC side silently reinterprets every
// field after it — and the app would then display the result as VERIFIED,
// which is worse than the "cannot verify" state this frame exists to remove.
TEST(RocketComputerTypes, ConfigReportData_Layout) {
    // v6: v5's 209 bytes (v4's 201 + the 8-byte flight stabilization tilt limits) + the
    // 4-byte ascent tilt lockouts = 213, + #1708's 1-byte roll-control flags
    // = 214, + the 8-byte rate and tilt terms = 222, both still version 6
    // (told apart by length).
    EXPECT_EQ(ConfigReportData::VERSION, 6u);
    EXPECT_EQ(sizeof(ConfigReportData), 222u);
    // Rides the same I2S frame path as everything else FC→OC.
    EXPECT_LE(sizeof(ConfigReportData), MAX_PAYLOAD);

    // time_us first, so the generic frame parser's "timestamp = first 4
    // payload bytes" convention still holds for this type.
    EXPECT_EQ(offsetof(ConfigReportData, time_us),            0u);
    EXPECT_EQ(offsetof(ConfigReportData, version),            4u);
    EXPECT_EQ(offsetof(ConfigReportData, imu_orient_setting), 5u);
    EXPECT_EQ(offsetof(ConfigReportData, flags),              6u);

    // Composed from the structs the app writes; their own offsetof pins guard
    // the internals, these pin where each one starts.
    EXPECT_EQ(offsetof(ConfigReportData, servo),              8u);
    EXPECT_EQ(offsetof(ConfigReportData, fin),               30u);
    EXPECT_EQ(offsetof(ConfigReportData, flight_stabilization),          48u);
    EXPECT_EQ(offsetof(ConfigReportData, roll),              93u);
    // #1231: appended AFTER roll, so a v1 report is a byte-exact prefix of
    // v2 — the OC copies a v1 frame by exactly this many bytes and serves
    // it without a pyro block.  Move it and a v1 sender is misparsed.
    EXPECT_EQ(offsetof(ConfigReportData, pyro),             169u);
    // #1472: appended AFTER pyro, so a v2 report is a byte-exact prefix of
    // v3 — the OC copies a v2 frame by exactly this many bytes and serves
    // the OC's cached camera type for it.  Move it and a v2 sender is
    // misparsed, and a v2 FC's zero would read as CAM_TYPE_NONE.
    EXPECT_EQ(offsetof(ConfigReportData, camera_type),      193u);
    EXPECT_EQ(offsetof(ConfigReportData, pyro) + sizeof(PyroConfigData),
              offsetof(ConfigReportData, camera_type));
    // v4: appended AFTER camera_type, so a v3 report is a byte-exact prefix
    // of v4 — the OC copies a v3 frame by exactly this many bytes and serves
    // the OC's cached antenna offset for it.  Move it and a v3 sender is
    // misparsed, and a v3 FC's zero would read as "unknown".
    EXPECT_EQ(offsetof(ConfigReportData, antenna),          194u);
    EXPECT_EQ(offsetof(ConfigReportData, camera_type) + sizeof(uint8_t),
              offsetof(ConfigReportData, antenna));
    EXPECT_EQ(offsetof(ConfigReportData, antenna) + sizeof(AntennaOffsetConfigData),
              offsetof(ConfigReportData, flight_stabilization_tilt));
    // v5: appended AFTER antenna, so a v4 report is a byte-exact prefix of
    // v5 — the OC copies a v4 frame by exactly this many bytes and serves no
    // config_tilt for it.
    EXPECT_EQ(offsetof(ConfigReportData, flight_stabilization_tilt),    201u);
    EXPECT_EQ(offsetof(ConfigReportData, flight_stabilization_tilt) + sizeof(FlightStabilizationTiltLimitData),
              offsetof(ConfigReportData, pyro_ascent));
    // v6: appended AFTER flight_stabilization_tilt, so a v5 report is a byte-exact prefix
    // of v6 — the OC copies a v5 frame by exactly this many bytes and serves
    // no tilt lockouts for it (such an FC refuses the ascent modes).
    EXPECT_EQ(offsetof(ConfigReportData, pyro_ascent),      209u);
    EXPECT_EQ(offsetof(ConfigReportData, pyro_ascent) + sizeof(PyroAscentConfigData),
              offsetof(ConfigReportData, roll_ctrl));
    // #1708: appended AFTER pyro_ascent, so a 213-byte v6 report is a
    // byte-exact prefix — the OC copies such a frame by exactly this many
    // bytes and serves its own cache for "sen" and "gs", and an OC from
    // before #1708 reads a 214-byte frame's first 213 bytes as it always did.
    EXPECT_EQ(offsetof(ConfigReportData, roll_ctrl),        213u);
    EXPECT_EQ(offsetof(ConfigReportData, roll_ctrl) + sizeof(uint8_t),
              offsetof(ConfigReportData, rate_tilt));
    // The rate and tilt terms, in tenths, appended the same way: an OC from
    // before them reads a 222-byte frame's first 214 bytes.
    EXPECT_EQ(offsetof(ConfigReportData, rate_tilt),        214u);
    EXPECT_EQ(offsetof(ConfigReportData, rate_tilt) + sizeof(FlightStabilizationRateTiltReport),
              sizeof(ConfigReportData));
    EXPECT_EQ(offsetof(FlightStabilizationRateTiltReport, gain_fall_speed_x10), 0u);
    EXPECT_EQ(offsetof(FlightStabilizationRateTiltReport, rate_damp_x10),       2u);
    EXPECT_EQ(offsetof(FlightStabilizationRateTiltReport, boost_tilt_x10),      4u);
    EXPECT_EQ(offsetof(FlightStabilizationRateTiltReport, fin_pulse_x10),       6u);

    // The starts are the running sum of the nested sizes — spelled out so a
    // nested struct that grows fails HERE, naming itself, instead of only
    // tripping the total-size check above.
    EXPECT_EQ(sizeof(ServoConfigData),    22u);
    EXPECT_EQ(sizeof(FinConfigData),      18u);
    EXPECT_EQ(sizeof(FlightStabilizationConfigData), 45u);
    EXPECT_EQ(sizeof(RollProfileData),    76u);
    EXPECT_EQ(sizeof(PyroConfigData),     24u);
    EXPECT_EQ(sizeof(AntennaOffsetConfigData), 7u);
    EXPECT_EQ(sizeof(FlightStabilizationTiltLimitData), 8u);
    EXPECT_EQ(sizeof(PyroAscentConfigData), 4u);

    // Flag bits are wire ABI: the OC reads F_ORIENT_FROM_NVS to decide
    // whether to leave the FC's orientation alone or re-push its own, and
    // relays F_PYRO_FROM_NVS to the app as "fnv" so an all-disabled report
    // can be told apart from a board that has never been configured, and
    // F_CAMERA_FROM_NVS (#1472) as "camfnv" for the same reason; and reads
    // F_ANTENNA_FROM_NVS (v4) to re-send its antenna offset to an FC with
    // none of its own, as it does the orientation.
    // Bit 0 was F_SOUNDS; retired with the piezo and left unassigned.
    EXPECT_EQ(ConfigReportData::F_ORIENT_FROM_NVS,  1u);
    EXPECT_EQ(ConfigReportData::F_PYRO_FROM_NVS,    2u);
    EXPECT_EQ(ConfigReportData::F_CAMERA_FROM_NVS,  3u);
    EXPECT_EQ(ConfigReportData::F_ANTENNA_FROM_NVS, 4u);
    // Still 6 with #1708's roll_ctrl: an OC from before it takes a version-6
    // frame of 213 bytes or more, so an FC flashed alone still reports to it.
    EXPECT_EQ(ConfigReportData::VERSION,            6u);
    // #1708: the roll_ctrl byte's bits, which the OC reads for "sen" and "gs".
    EXPECT_EQ(ConfigReportData::RC_SERVO_ENABLED,   0u);
    EXPECT_EQ(ConfigReportData::RC_GAIN_SCHED,      1u);
}

// The OC accepts every older report by copying the length that version
// implies (its CONFIG_REPORT_MSG handler): each is the whole of the next
// version's prefix, and a v6 report copied whole carries the antenna, the
// tilt limits and the ascent tilt lockouts at the offsets the FC wrote them,
// and a 214-byte one the roll byte (#1708), and a 222-byte one the rate and
// tilt terms.
TEST(RocketComputerTypes, ConfigReportData_V5PrefixRoundTrip) {
    ConfigReportData r;
    memset(&r, 0, sizeof(r));
    r.version     = ConfigReportData::VERSION;
    r.camera_type = CAM_TYPE_GOPRO;
    r.flags       = (uint8_t)(1U << ConfigReportData::F_ANTENNA_FROM_NVS);
    r.antenna.known = 1;
    r.antenna.x_mm  = -12;
    r.antenna.y_mm  = 34;
    r.antenna.z_mm  = 2000;
    r.flight_stabilization_tilt.tilt_limit_boost_deg = 25.0f;
    r.flight_stabilization_tilt.tilt_limit_coast_deg = 32.5f;
    r.pyro_ascent.max_tilt_deg[2] = 25;
    r.pyro_ascent.max_tilt_deg[3] = 15;
    r.roll_ctrl = (uint8_t)(1U << ConfigReportData::RC_GAIN_SCHED);   // roll control off, gain schedule on
    r.rate_tilt = {800, 450, 600, 80};   // 80 m/s, 45 deg per rad/s, 60 deg per rad, 8 deg
    uint8_t wire[sizeof(ConfigReportData)];
    memcpy(wire, &r, sizeof(r));

    // a 214-byte v6 frame, or an OC from before the rate and tilt terms: the
    // roll byte arrives, the terms stay the zeros the OC never serves
    ConfigReportData roll_only = {};
    memcpy(&roll_only, wire, offsetof(ConfigReportData, rate_tilt));
    EXPECT_EQ((unsigned)roll_only.roll_ctrl, 2u);
    EXPECT_EQ((unsigned)roll_only.rate_tilt.rate_damp_x10, 0u);

    // an OC reading the whole 222-byte frame
    ConfigReportData full = {};
    memcpy(&full, wire, sizeof(full));
    EXPECT_EQ(full.pyro_ascent.max_tilt_deg[2], 25u);
    EXPECT_EQ(full.pyro_ascent.max_tilt_deg[3], 15u);
    EXPECT_EQ((unsigned)full.roll_ctrl, 2u);
    EXPECT_EQ((unsigned)full.rate_tilt.gain_fall_speed_x10, 800u);
    EXPECT_EQ((unsigned)full.rate_tilt.rate_damp_x10,       450u);
    EXPECT_EQ((unsigned)full.rate_tilt.boost_tilt_x10,      600u);
    EXPECT_EQ((unsigned)full.rate_tilt.fin_pulse_x10,        80u);

    // a 213-byte v6 frame (an FC from before #1708), or an OC from before it
    // reading a 214-byte one's first 213: the ascent tilt lockouts arrive,
    // the roll byte stays the zero this OC never serves
    ConfigReportData v6only = {};
    memcpy(&v6only, wire, offsetof(ConfigReportData, roll_ctrl));
    EXPECT_EQ(v6only.pyro_ascent.max_tilt_deg[2], 25u);
    EXPECT_EQ(v6only.pyro_ascent.max_tilt_deg[3], 15u);
    EXPECT_EQ((unsigned)v6only.roll_ctrl, 0u);

    // a v5 sender's frame, copied by v5's length: the flight stabilization tilt limits
    // arrive, the ascent tilt lockouts stay the zeros the OC never serves
    ConfigReportData v5 = {};
    memcpy(&v5, wire, offsetof(ConfigReportData, pyro_ascent));
    EXPECT_FLOAT_EQ(v5.flight_stabilization_tilt.tilt_limit_boost_deg, 25.0f);
    EXPECT_FLOAT_EQ(v5.flight_stabilization_tilt.tilt_limit_coast_deg, 32.5f);
    for (int i = 0; i < 4; ++i) EXPECT_EQ(v5.pyro_ascent.max_tilt_deg[i], 0u) << i;

    // a v4 sender's frame, copied by v4's length: the antenna arrives, the
    // tilt limits stay the zeros the OC never serves
    ConfigReportData v4 = {};
    memcpy(&v4, wire, offsetof(ConfigReportData, flight_stabilization_tilt));
    EXPECT_EQ(v4.flight_stabilization_tilt.tilt_limit_boost_deg, 0.0f);
    EXPECT_EQ(v4.flight_stabilization_tilt.tilt_limit_coast_deg, 0.0f);
    EXPECT_EQ((unsigned)v4.antenna.known, 1u);
    EXPECT_EQ((int)v4.antenna.x_mm, -12);
    EXPECT_EQ((int)v4.antenna.y_mm, 34);
    EXPECT_EQ((int)v4.antenna.z_mm, 2000);
    EXPECT_TRUE(antennaOffsetValid(v4.antenna));
    EXPECT_EQ((unsigned)v4.camera_type, (unsigned)CAM_TYPE_GOPRO);

    // a v3 sender's frame, copied by v3's length: the camera type arrives,
    // the antenna stays the zero the OC never serves
    ConfigReportData v3 = {};
    memcpy(&v3, wire, offsetof(ConfigReportData, antenna));
    EXPECT_EQ((unsigned)v3.camera_type, (unsigned)CAM_TYPE_GOPRO);
    EXPECT_EQ((unsigned)v3.antenna.known, 0u);
    EXPECT_EQ((int)v3.antenna.z_mm, 0);
}

// --- Flight settings snapshot (#165) ---
// The settings frame is decoded by the iOS app (SensorTypes.swift) and built
// by the FC (flight_computer/main.cpp) at byte-exact offsets. Lock the layout
// here so a struct edit can't silently desync the cross-language decode.
TEST(RocketComputerTypes, FlightSettingsData_Layout) {
    // v2: +12 b2r orientation; v3: +8 fin cal; v5: +2 imu rate;
    // v6: +9 flown flight stabilization target (#435).
    EXPECT_EQ(sizeof(FlightSettingsData), 223u);
    // 219 <= MAX_PAYLOAD (224, FlightSnapshotData-bound) — the v6 tail was
    // deliberately E/N+src, not lat/lon+E/N, to stay under this ceiling
    // WITHOUT growing the I2S frame bound.
    EXPECT_LE(sizeof(FlightSettingsData), MAX_PAYLOAD);

    // v7 (#837 item 6): GNSS OTP state.
    EXPECT_EQ(offsetof(FlightSettingsData, gnss_otp_state),     219u);
    // v8: roll-control speed gate is the tail, 0.1 m/s units.
    EXPECT_EQ(offsetof(FlightSettingsData, roll_min_speed_dmps), 220u);
    // #413: the v9 tail. One byte, and the struct still fits MAX_PAYLOAD.
    EXPECT_EQ(offsetof(FlightSettingsData, board_rev_code),     222u);
    EXPECT_EQ(FlightSettingsData::VERSION,                      9u);
    EXPECT_EQ(offsetof(FlightSettingsData, time_us),            0u);
    EXPECT_EQ(offsetof(FlightSettingsData, version),            4u);
    EXPECT_EQ(offsetof(FlightSettingsData, flags),              5u);
    EXPECT_EQ(offsetof(FlightSettingsData, roll_delay_ms),      6u);
    EXPECT_EQ(offsetof(FlightSettingsData, kp),                 8u);
    EXPECT_EQ(offsetof(FlightSettingsData, min_cmd_deg),        24u);
    EXPECT_EQ(offsetof(FlightSettingsData, kp_angle),           32u);
    EXPECT_EQ(offsetof(FlightSettingsData, gs_v_ref),           40u);
    EXPECT_EQ(offsetof(FlightSettingsData, roll_rate_set_point), 52u);
    EXPECT_EQ(offsetof(FlightSettingsData, ism6_low_g_fs_g),    56u);
    EXPECT_EQ(offsetof(FlightSettingsData, ism6_high_g_fs_g),   57u);
    EXPECT_EQ(offsetof(FlightSettingsData, ism6_gyro_fs_dps),   59u);
    EXPECT_EQ(offsetof(FlightSettingsData, servo_bias_us),      61u);
    EXPECT_EQ(offsetof(FlightSettingsData, servo_hz),           69u);
    EXPECT_EQ(offsetof(FlightSettingsData, servo_min_us),       71u);
    EXPECT_EQ(offsetof(FlightSettingsData, servo_max_us),       73u);
    EXPECT_EQ(offsetof(FlightSettingsData, camera_type),        75u);
    EXPECT_EQ(offsetof(FlightSettingsData, pyro),               76u);
    EXPECT_EQ(offsetof(FlightSettingsData, fw_git_sha),         100u);  // 76 + 24
    EXPECT_EQ(offsetof(FlightSettingsData, roll_profile),       112u);

    // Embedded PyroConfigData reaches the right absolute offsets.
    EXPECT_EQ(offsetof(FlightSettingsData, pyro) + offsetof(PyroConfigData, ch1_trigger_value), 78u);
    EXPECT_EQ(offsetof(FlightSettingsData, pyro) + offsetof(PyroConfigData, ch2_enabled),       82u);
    EXPECT_EQ(offsetof(FlightSettingsData, pyro) + offsetof(PyroConfigData, ch2_trigger_value), 84u);
    EXPECT_EQ(offsetof(FlightSettingsData, pyro) + offsetof(PyroConfigData, ch3_enabled),       88u);
    EXPECT_EQ(offsetof(FlightSettingsData, pyro) + offsetof(PyroConfigData, ch4_enabled),       94u);
    EXPECT_EQ(offsetof(FlightSettingsData, pyro) + offsetof(PyroConfigData, ch4_trigger_value), 96u);

    // Roll profile waypoints start (RollProfileData @ 112, after num+pad).
    EXPECT_EQ(offsetof(FlightSettingsData, roll_profile) + offsetof(RollProfileData, waypoints), 116u);

    // v2 board→rocket orientation tail — appended after the full v1 layout
    // (188 bytes) so v1 parsers still decode their prefix unchanged.
    EXPECT_EQ(offsetof(FlightSettingsData, b2r_code),          188u);
    EXPECT_EQ(offsetof(FlightSettingsData, b2r_mode),          189u);
    EXPECT_EQ(offsetof(FlightSettingsData, b2r_residual_cdeg), 190u);
    EXPECT_EQ(offsetof(FlightSettingsData, b2r_q),             192u);

    // v3 fin-angle calibration tail (#267) — appended after b2r_q (192 + 8 = 200)
    // so v1/v2 parsers decode their prefix unchanged.
    EXPECT_EQ(offsetof(FlightSettingsData, fin_min_deg),       200u);
    EXPECT_EQ(offsetof(FlightSettingsData, fin_max_deg),       204u);
    EXPECT_EQ(offsetof(FlightSettingsData, ism6_update_rate_hz), 208u);

    // v6 flown-flight-stabilization-target tail (#435) — appended after
    // ism6_update_rate_hz (208 + 2 = 210) so v1-v5 parsers decode their
    // prefix unchanged.
    EXPECT_EQ(offsetof(FlightSettingsData, guid_tgt_e_m),      210u);
    EXPECT_EQ(offsetof(FlightSettingsData, guid_tgt_n_m),      214u);
    EXPECT_EQ(offsetof(FlightSettingsData, guid_tgt_src),      218u);
}

// --- Flight snapshot (crash recovery) ---
// The snapshot is built and re-parsed at byte-exact offsets by the FC
// (I2S→OC MRAM→I2C round trip) and the mini (NAND log stream tail-scan).
// Lock the layout so a struct edit can't silently desync the two ends —
// especially sim_flight (v4), the byte that keeps a mid-sim reboot from
// restoring to LIVE INFLIGHT with bench igniters connected.
TEST(RocketComputerTypes, FlightSnapshotData_Layout) {
    // 224 = one I2S frame, one I2C TX response, and the OC MRAM slot bound.
    EXPECT_EQ(sizeof(FlightSnapshotData), 224u);
    EXPECT_EQ(sizeof(FlightSnapshotData), (size_t)MAX_PAYLOAD);
    // v4: sim_flight reclaimed from the header pad.  Restore paths refuse
    // any other version — a v3 frame can't prove it wasn't a sim flight.
    // v5 (#1154 item 9): max_alt_m + max_speed_mps reclaimed from ekf_euler,
    // IN PLACE. The size and every other offset below are unchanged on
    // purpose — growing this struct would move MAX_PAYLOAD and ripple the
    // I2S frame size across FC + OC + mini. Exact-equality version gates in
    // both restore paths mean a v4 frame is refused, which is required here:
    // the same twelve bytes mean something different now.
    // v6 (#1626 K11): the layout is v5's; ekf_pos_rrm[2] is the raw-GNSS
    // filter's height above the ellipsoid where it is the navigation filter.
    // The same gates refuse a v5 frame an older image left in the OC.
    EXPECT_EQ(FlightSnapshotData::VERSION, 6u);

    EXPECT_EQ(offsetof(FlightSnapshotData, magic),               0u);
    EXPECT_EQ(offsetof(FlightSnapshotData, version),             4u);
    EXPECT_EQ(offsetof(FlightSnapshotData, rocket_state),        5u);
    EXPECT_EQ(offsetof(FlightSnapshotData, sim_flight),          6u);
    // GnssAscentGate: reclaimed from pad[1] — same offset, same size, so no
    // VERSION bump; 0 (every older writer) reads "not recorded" = requalify.
    EXPECT_EQ(offsetof(FlightSnapshotData, gnss_admission),      7u);
    EXPECT_EQ(sizeof(FlightSnapshotData::gnss_admission),        1u);
    EXPECT_EQ(offsetof(FlightSnapshotData, flight_elapsed_ms),   8u);
    EXPECT_EQ(offsetof(FlightSnapshotData, apogee_elapsed_ms),  12u);
    EXPECT_EQ(offsetof(FlightSnapshotData, burnout_elapsed_ms), 16u);
    EXPECT_EQ(offsetof(FlightSnapshotData, pyro_apogee_detected), 20u);
    EXPECT_EQ(offsetof(FlightSnapshotData, pyro1_fired),        21u);
    EXPECT_EQ(offsetof(FlightSnapshotData, pyro4_fired),        24u);
    EXPECT_EQ(offsetof(FlightSnapshotData, b2r_code),           25u);
    EXPECT_EQ(offsetof(FlightSnapshotData, b2r_mode),           26u);
    // #834 item 4: reclaimed from pad2[1] — same offset, same struct size, so
    // no VERSION bump. 0 (every older writer's value) means "pad datum not
    // known to be converged", which disables the GNSS main-deploy backstop.
    EXPECT_EQ(offsetof(FlightSnapshotData, ref_datum_converged), 27u);
    EXPECT_EQ(sizeof(FlightSnapshotData::ref_datum_converged),    1u);
    EXPECT_EQ(offsetof(FlightSnapshotData, ground_pressure_pa), 28u);
    EXPECT_EQ(offsetof(FlightSnapshotData, ref_lat_rad),        32u);
    EXPECT_EQ(offsetof(FlightSnapshotData, ref_alt_m),          48u);
    EXPECT_EQ(offsetof(FlightSnapshotData, ekf_initialized),    56u);
    EXPECT_EQ(offsetof(FlightSnapshotData, ekf_pos_rrm),        60u);
    EXPECT_EQ(offsetof(FlightSnapshotData, ekf_vel_ned_mps),    84u);
    EXPECT_EQ(offsetof(FlightSnapshotData, ekf_quat),           96u);
    EXPECT_EQ(offsetof(FlightSnapshotData, ekf_P_diag),        136u);
    EXPECT_EQ(offsetof(FlightSnapshotData, ekf_t_prev_us),     196u);
    // v5: these three occupy ekf_euler's exact 12 bytes (200..211), which is
    // what keeps b2r_q, crc32 and sizeof below identical to v4.
    EXPECT_EQ(offsetof(FlightSnapshotData, max_alt_m),         200u);
    EXPECT_EQ(offsetof(FlightSnapshotData, max_speed_mps),     204u);
    EXPECT_EQ(offsetof(FlightSnapshotData, reserved_v5),       208u);
    EXPECT_EQ(offsetof(FlightSnapshotData, b2r_q),             212u);
    // CRC32 covers everything before it — both computeSnapshotCRC()
    // implementations hash [0, offsetof(crc32)).
    EXPECT_EQ(offsetof(FlightSnapshotData, crc32),             220u);
}

TEST(RocketComputerTypes, FlightSettings_FlagBits_NoOverlap) {
    uint8_t all = (uint8_t)((1u << FlightSettingsData::F_USE_ANGLE_CONTROL) |
                            (1u << FlightSettingsData::F_GAIN_SCHEDULE) |
                            (1u << FlightSettingsData::F_FLIGHT_STABILIZATION) |
                            (1u << FlightSettingsData::F_SERVO_ENABLED) |
                            (1u << FlightSettingsData::F_FW_DIRTY) |
                            (1u << 5) |   // retired F_SOUNDS, still reserved
                            (1u << FlightSettingsData::F_FLIGHT_STABILIZATION_STATION_KEEP) |
                            (1u << FlightSettingsData::F_IMU_RATE_DYNAMIC));
    EXPECT_EQ(all, 0xFFu);  // bits 0-7, no overlap — the flags byte is now FULL
}

// ============================================================================
// Dynamic IMU logging rate (BLE cmd 67, IMU_RATE_DYNAMIC / IMU_RATE_DYNAMIC_8K)
// ============================================================================
// The dynamic sentinels ride in the existing 2-byte rate_hz field. Two
// validators exist on purpose and must NOT be conflated: imuRateValid() gates
// what may be programmed as a chip ODR, imuRateSettingValid() gates what a
// user may select — on a board that carries at most max_hz.
TEST(RocketComputerTypes, ImuRate_DynamicSentinels_AreNotProgrammableOdrs) {
    for (uint16_t mode : {IMU_RATE_DYNAMIC, IMU_RATE_DYNAMIC_8K}) {
        EXPECT_TRUE(imuRateIsDynamic(mode)) << mode;
        EXPECT_TRUE(imuRateSettingValid(mode, IMU_RATE_TOP_HZ)) << mode;
        // Must stay false: SensorCollector::setIsm6Rate() is guarded by this,
        // and handing it a mode sentinel would try to program a 0 or 1 Hz ODR.
        EXPECT_FALSE(imuRateValid(mode)) << mode;
        // Below every ODR step, so no sentinel can be mistaken for a rate.
        EXPECT_LT(mode, IMU_RATE_OPTIONS_HZ[0]) << mode;
    }
    EXPECT_NE(IMU_RATE_DYNAMIC, IMU_RATE_DYNAMIC_8K);

    for (uint16_t hz : IMU_RATE_OPTIONS_HZ) {
        EXPECT_TRUE(imuRateValid(hz)) << hz;
        EXPECT_TRUE(imuRateSettingValid(hz, IMU_RATE_TOP_HZ)) << hz;
        EXPECT_FALSE(imuRateIsDynamic(hz)) << hz;
    }

    for (uint16_t hz : {2u, 500u, 1000u, 4000u, 8000u, 65535u}) {
        EXPECT_FALSE(imuRateValid((uint16_t)hz)) << hz;
        EXPECT_FALSE(imuRateSettingValid((uint16_t)hz, IMU_RATE_TOP_HZ)) << hz;
        EXPECT_EQ(imuRatePeakHz((uint16_t)hz), 0u) << hz;
    }
}

// The dynamic endpoints must be real whitelist steps: the FC programs them
// straight into the ODR ladder, so a value the chip cannot reach would leave
// the collector at whatever it was and the mode would silently do nothing.
TEST(RocketComputerTypes, ImuRate_DynamicEndpoints_AreProgrammable) {
    EXPECT_TRUE(imuRateValid(IMU_RATE_DYNAMIC_BOOST_HZ));
    EXPECT_TRUE(imuRateValid(IMU_RATE_DYNAMIC_8K_BOOST_HZ));
    EXPECT_TRUE(imuRateValid(IMU_RATE_DYNAMIC_POST_HZ));
    EXPECT_GT(IMU_RATE_DYNAMIC_BOOST_HZ, IMU_RATE_DYNAMIC_POST_HZ);
    EXPECT_GT(IMU_RATE_DYNAMIC_8K_BOOST_HZ, IMU_RATE_DYNAMIC_BOOST_HZ);
    EXPECT_EQ(IMU_RATE_DYNAMIC_8K_BOOST_HZ, IMU_RATE_TOP_HZ);
}

TEST(RocketComputerTypes, ImuRate_Resolve) {
    // Dynamic: the mode's boost rate until deployment latches, post rate after.
    EXPECT_EQ(imuRateResolve(IMU_RATE_DYNAMIC, false), IMU_RATE_DYNAMIC_BOOST_HZ);
    EXPECT_EQ(imuRateResolve(IMU_RATE_DYNAMIC, true),  IMU_RATE_DYNAMIC_POST_HZ);
    EXPECT_EQ(imuRateResolve(IMU_RATE_DYNAMIC_8K, false), IMU_RATE_DYNAMIC_8K_BOOST_HZ);
    EXPECT_EQ(imuRateResolve(IMU_RATE_DYNAMIC_8K, true),  IMU_RATE_DYNAMIC_POST_HZ);
    // Fixed: the deployment latch must not move the rate.
    for (uint16_t hz : IMU_RATE_OPTIONS_HZ) {
        EXPECT_EQ(imuRateResolve(hz, false), hz);
        EXPECT_EQ(imuRateResolve(hz, true),  hz);
    }
}

// #1485: 7680 Hz — fixed or as 8k Dynamic's boost — needs a board that says
// it can carry it. The default limit is where every board was before 7680
// existed, so a caller that forgets to pass its board's limit refuses the 8k
// settings rather than flying them on hardware that drops samples.
TEST(RocketComputerTypes, ImuRate_BoardLimitGatesTheEightKSettings) {
    for (uint16_t setting : {(uint16_t)7680u, IMU_RATE_DYNAMIC_8K}) {
        EXPECT_FALSE(imuRateSettingValid(setting)) << setting;
        EXPECT_FALSE(imuRateSettingValid(setting, IMU_RATE_BASELINE_MAX_HZ)) << setting;
        EXPECT_TRUE(imuRateSettingValid(setting, IMU_RATE_TOP_HZ)) << setting;
        EXPECT_EQ(imuRatePeakHz(setting), IMU_RATE_TOP_HZ) << setting;
    }
    // Everything that existed before 7680 stays valid on every board.
    for (uint16_t setting : {IMU_RATE_DYNAMIC, (uint16_t)960u, (uint16_t)1920u, (uint16_t)3840u}) {
        EXPECT_TRUE(imuRateSettingValid(setting)) << setting;
        EXPECT_TRUE(imuRateSettingValid(setting, IMU_RATE_BASELINE_MAX_HZ)) << setting;
    }
    EXPECT_EQ(imuRatePeakHz(IMU_RATE_DYNAMIC), IMU_RATE_DYNAMIC_BOOST_HZ);
    // The two limits a board can declare are themselves ODR steps.
    EXPECT_TRUE(imuRateValid(IMU_RATE_BASELINE_MAX_HZ));
    EXPECT_TRUE(imuRateValid(IMU_RATE_TOP_HZ));
}

// ============================================================================
// #435: Drift-Cast flight stabilization point (BLE cmd 28)
// ============================================================================
// The 20-byte FlightStabilizationPointData must be byte-for-byte the payload the iOS app
// builds in BLEDevice.sendFlightStabilizationPoint ({lat f64, lon f64, alt f32} LE) —
// there is no version field, so the layout IS the contract.
TEST(RocketComputerTypes, FlightStabilizationPointData_Layout) {
    EXPECT_EQ(sizeof(FlightStabilizationPointData), 20u);
    EXPECT_EQ(offsetof(FlightStabilizationPointData, lat_deg), 0u);
    EXPECT_EQ(offsetof(FlightStabilizationPointData, lon_deg), 8u);
    EXPECT_EQ(offsetof(FlightStabilizationPointData, alt_m),   16u);
}

// OutStatusQueryData current tail: the authoritative sizeof/offsetof
// static_asserts live in RocketComputerTypes.h itself (this test target
// recompiles the header, so they fire in CI); pin the version semantics here
// so a format bump can't ship without a conscious edit.
// #1188: byte 0 of OUT_STATUS_RESPONSE grew a second bit. Every FC firmware
// ever shipped reads that byte as `!= 0` meaning ready, so the encoder must
// never set the new bit without the ready bit — pin both values and the
// invariant, not just the values.
TEST(RocketComputerTypes, OutStatusByte_TokenPoweredNeverWithoutReady) {
    EXPECT_EQ(OUT_STATUS_READY_BIT,         0x01u);
    EXPECT_EQ(OUT_STATUS_TOKEN_POWERED_BIT, 0x02u);
    EXPECT_EQ(outStatusByte(false, false), 0u);
    EXPECT_EQ(outStatusByte(false, true),  0u);     // not ready: the cue bit waits
    EXPECT_EQ(outStatusByte(true,  false), 0x01u);  // byte-identical to every older OC
    EXPECT_EQ(outStatusByte(true,  true),  0x03u);
    for (bool ready : {false, true}) {
        for (bool tok : {false, true}) {
            EXPECT_EQ(outStatusByte(ready, tok) != 0, ready);   // `!= 0` is still exactly "ready"
        }
    }
    EXPECT_NE(outStatusByte(true, true)  & OUT_STATUS_TOKEN_POWERED_BIT, 0);
    EXPECT_EQ(outStatusByte(true, false) & OUT_STATUS_TOKEN_POWERED_BIT, 0);
}

// CENJARS 2026-11-01: bits 2-3 carry the OC's camera-rail verdict. Same rule as
// #1188's bit (never without ready), plus DRAWING never without MONITORED: an
// FC must not read "running" from an OC that cannot see the rail.
TEST(RocketComputerTypes, OutStatusByte_CameraBits) {
    EXPECT_EQ(OUT_STATUS_CAM_MONITORED_BIT, 0x04u);
    EXPECT_EQ(OUT_STATUS_CAM_DRAWING_BIT,   0x08u);
    // The two-argument form is unchanged: byte-identical to every older OC.
    EXPECT_EQ(outStatusByte(true, false), 0x01u);
    EXPECT_EQ(outStatusByte(true, true),  0x03u);
    EXPECT_EQ(outStatusByte(true, false, true,  false), 0x05u);   // monitored, dark
    EXPECT_EQ(outStatusByte(true, false, true,  true),  0x0Du);   // monitored, running
    EXPECT_EQ(outStatusByte(true, true,  true,  true),  0x0Fu);
    EXPECT_EQ(outStatusByte(true, false, false, true),  0x01u);   // drawing without a monitor drops
    for (bool tok : {false, true})
        for (bool mon : {false, true})
            for (bool draw : {false, true}) {
                EXPECT_EQ(outStatusByte(false, tok, mon, draw), 0u);        // never without ready
                EXPECT_NE(outStatusByte(true,  tok, mon, draw), 0u);        // `!= 0` is still "ready"
                const uint8_t b = outStatusByte(true, tok, mon, draw);
                EXPECT_EQ((b & OUT_STATUS_CAM_DRAWING_BIT) != 0, mon && draw);
                EXPECT_EQ((b & OUT_STATUS_TOKEN_POWERED_BIT) != 0, tok);    // independent of the camera
            }
}

// 2026-12-04: bit 4, a GoPro's recording draw (cam_draw_policy.h), for the
// FC's GoPro start and stop. Never without DRAWING, so never without MONITORED
// or READY; the four-argument form is unchanged.
TEST(RocketComputerTypes, OutStatusByte_CameraRecordingDrawBit) {
    EXPECT_EQ(OUT_STATUS_CAM_REC_DRAW_BIT, 0x10u);
    EXPECT_EQ(outStatusByte(true, false, true, true),        0x0Du);
    EXPECT_EQ(outStatusByte(true, false, true, true, false), 0x0Du);
    EXPECT_EQ(outStatusByte(true, false, true, true, true),  0x1Du);
    EXPECT_EQ(outStatusByte(true, true,  true, true, true),  0x1Fu);
    EXPECT_EQ(outStatusByte(true, false, true, false, true), 0x05u);   // not drawing: drops
    EXPECT_EQ(outStatusByte(true, false, false, true, true), 0x01u);   // no monitor: drops
    for (bool tok : {false, true})
        for (bool mon : {false, true})
            for (bool draw : {false, true})
                for (bool rec : {false, true}) {
                    EXPECT_EQ(outStatusByte(false, tok, mon, draw, rec), 0u);
                    const uint8_t b = outStatusByte(true, tok, mon, draw, rec);
                    EXPECT_EQ((b & OUT_STATUS_CAM_REC_DRAW_BIT) != 0, mon && draw && rec);
                    EXPECT_EQ((b & OUT_STATUS_CAM_DRAWING_BIT) != 0, mon && draw);
                    EXPECT_NE(b, 0u);
                }
    // The bit does not collide with the others.
    EXPECT_EQ(OUT_STATUS_CAM_REC_DRAW_BIT &
                  (OUT_STATUS_READY_BIT | OUT_STATUS_TOKEN_POWERED_BIT |
                   OUT_STATUS_CAM_MONITORED_BIT | OUT_STATUS_CAM_DRAWING_BIT), 0);
}

TEST(RocketComputerTypes, OutStatusQuery_MagType_V6) {
    EXPECT_EQ(sizeof(OutStatusQueryData), 42u);  // v6: +mag_type (v5 was 41: #435)
    // The zeroed default must decode as the big board's chip — every pre-v6
    // reader assumption and every zero-initialized builder then agree.
    EXPECT_EQ(MAG_TYPE_IIS2MDC, 0);
    EXPECT_EQ(MAG_TYPE_QMC5883P, 1);
}

TEST(RocketComputerTypes, MagTypeScales) {
    // #1312: the one firmware copy of the two count scales, and the reader
    // convention for a value nobody defined — it decodes as the big board.
    EXPECT_DOUBLE_EQ(MAG_UT_PER_LSB_IIS2MDC, 0.15);
    EXPECT_DOUBLE_EQ(MAG_UT_PER_LSB_QMC5883P, 100.0 / 3750.0);
    EXPECT_DOUBLE_EQ(magTypeUtPerLsb(MAG_TYPE_IIS2MDC), 0.15);
    EXPECT_DOUBLE_EQ(magTypeUtPerLsb(MAG_TYPE_QMC5883P), 100.0 / 3750.0);
    EXPECT_DOUBLE_EQ(magTypeUtPerLsb(0xFF), 0.15);
    // The double is what SensorConverter multiplies by — 3750 IIS2MDC counts
    // must still come out as exactly the 562.5 µT the old constant gave.
    EXPECT_EQ(3750.0 * magTypeUtPerLsb(MAG_TYPE_IIS2MDC), 3750.0 * 0.15);
    static_assert(magTypeUtPerLsb(MAG_TYPE_QMC5883P) < magTypeUtPerLsb(MAG_TYPE_IIS2MDC),
                  "usable in constant expressions (the collector static_asserts on it)");
}

// The FC's cmd-28 acceptance gate (FlightStabilizationPointGate.h) as a pure function —
// each reject path, the gate ORDER, and the radius boundary are pinned here
// (MramDirtyPolicy precedent: policy-as-pure-function, host-tested).
namespace {
constexpr float kMaxR = 100.0f;  // config::FLIGHT_STABILIZATION_MAX_AIM_RADIUS_M

// All-pass baseline; individual tests break one input at a time.
uint8_t gateWith(bool ready_or_prelaunch = true, bool lockout = false,
                 uint8_t law = GUIDE_LAW_STATION_KEEP, bool have_ref = true,
                 double lat = 38.0, double lon = -122.0, float alt = 250.0f,
                 float r = 15.0f, float max_r = kMaxR) {
    return flightStabilizationPointRc(ready_or_prelaunch, lockout, law, have_ref,
                           lat, lon, alt, r, max_r);
}
}  // namespace

TEST(FlightStabilizationPointGate, AcceptsBaseline) {
    EXPECT_EQ(gateWith(), GUID_RC_ACCEPTED);
}

TEST(FlightStabilizationPointGate, RejectsWrongStateAndLockout) {
    EXPECT_EQ(gateWith(/*ready_or_prelaunch=*/false), GUID_RC_REJ_STATE);
    EXPECT_EQ(gateWith(true, /*lockout=*/true),       GUID_RC_REJ_STATE);
    // Both wrong: still STATE (single code for the whole class).
    EXPECT_EQ(gateWith(false, true),                  GUID_RC_REJ_STATE);
}

TEST(FlightStabilizationPointGate, RejectsBadValues) {
    EXPECT_EQ(gateWith(true, false, GUIDE_LAW_STATION_KEEP, true,
                       NAN, -122.0),                     GUID_RC_REJ_BADVAL);
    EXPECT_EQ(gateWith(true, false, GUIDE_LAW_STATION_KEEP, true,
                       38.0, INFINITY),                  GUID_RC_REJ_BADVAL);
    EXPECT_EQ(gateWith(true, false, GUIDE_LAW_STATION_KEEP, true,
                       38.0, -122.0, NAN),               GUID_RC_REJ_BADVAL);
    // alt has NO range bound, so isfinite is the ONLY check standing between
    // an infinite altitude and (int16_t)lround(INFINITY) in the echo —
    // infinities pass isnan-only mutants, hence pinned explicitly.
    EXPECT_EQ(gateWith(true, false, GUIDE_LAW_STATION_KEEP, true,
                       38.0, -122.0, INFINITY),          GUID_RC_REJ_BADVAL);
    EXPECT_EQ(gateWith(true, false, GUIDE_LAW_STATION_KEEP, true,
                       38.0, -122.0, -INFINITY),         GUID_RC_REJ_BADVAL);
    EXPECT_EQ(gateWith(true, false, GUIDE_LAW_STATION_KEEP, true,
                       90.001, -122.0),                  GUID_RC_REJ_BADVAL);
    EXPECT_EQ(gateWith(true, false, GUIDE_LAW_STATION_KEEP, true,
                       -90.001, -122.0),                 GUID_RC_REJ_BADVAL);
    EXPECT_EQ(gateWith(true, false, GUIDE_LAW_STATION_KEEP, true,
                       38.0, 180.001),                   GUID_RC_REJ_BADVAL);
    EXPECT_EQ(gateWith(true, false, GUIDE_LAW_STATION_KEEP, true,
                       38.0, -180.001),                  GUID_RC_REJ_BADVAL);
    // Boundary coordinates are valid.
    EXPECT_EQ(gateWith(true, false, GUIDE_LAW_STATION_KEEP, true,
                       90.0, 180.0),                     GUID_RC_ACCEPTED);
    EXPECT_EQ(gateWith(true, false, GUIDE_LAW_STATION_KEEP, true,
                       -90.0, -180.0),                   GUID_RC_ACCEPTED);
}

TEST(FlightStabilizationPointGate, RejectsPnLaw) {
    // Accepting a point PN silently ignores would recreate the #376 lie.
    EXPECT_EQ(gateWith(true, false, GUIDE_LAW_PN), GUID_RC_REJ_LAW);
}

TEST(FlightStabilizationPointGate, RejectsNoReference) {
    EXPECT_EQ(gateWith(true, false, GUIDE_LAW_STATION_KEEP,
                       /*have_ref=*/false),        GUID_RC_REJ_NOREF);
}

TEST(FlightStabilizationPointGate, RadiusBoundary_RejectNeverClamp) {
    // <= max accepts: the 100.0 m boundary point is valid.
    EXPECT_EQ(gateWith(true, false, GUIDE_LAW_STATION_KEEP, true,
                       38.0, -122.0, 250.0f, 100.0f),  GUID_RC_ACCEPTED);
    EXPECT_EQ(gateWith(true, false, GUIDE_LAW_STATION_KEEP, true,
                       38.0, -122.0, 250.0f, 100.01f), GUID_RC_REJ_RADIUS);
    // A non-finite radius (garbage conversion) must reject, not accept.
    EXPECT_EQ(gateWith(true, false, GUIDE_LAW_STATION_KEEP, true,
                       38.0, -122.0, 250.0f, NAN),     GUID_RC_REJ_RADIUS);
    EXPECT_EQ(gateWith(true, false, GUIDE_LAW_STATION_KEEP, true,
                       38.0, -122.0, 250.0f, INFINITY), GUID_RC_REJ_RADIUS);
}

TEST(FlightStabilizationPointGate, GateOrder_StateBeatsBadvalBeatsLawBeatsNorefBeatsRadius) {
    // Everything wrong at once: STATE wins.
    EXPECT_EQ(gateWith(false, true, GUIDE_LAW_PN, false,
                       NAN, 999.0, NAN, 1e9f),            GUID_RC_REJ_STATE);
    // State ok, rest wrong: BADVAL wins.
    EXPECT_EQ(gateWith(true, false, GUIDE_LAW_PN, false,
                       NAN, 999.0, NAN, 1e9f),            GUID_RC_REJ_BADVAL);
    // Values ok too: LAW wins over NOREF and RADIUS.
    EXPECT_EQ(gateWith(true, false, GUIDE_LAW_PN, false,
                       38.0, -122.0, 250.0f, 1e9f),       GUID_RC_REJ_LAW);
    // Law ok: NOREF wins over RADIUS (r is meaningless without a reference).
    EXPECT_EQ(gateWith(true, false, GUIDE_LAW_STATION_KEEP, false,
                       38.0, -122.0, 250.0f, 1e9f),       GUID_RC_REJ_NOREF);
    // Only the radius left: RADIUS.
    EXPECT_EQ(gateWith(true, false, GUIDE_LAW_STATION_KEEP, true,
                       38.0, -122.0, 250.0f, 1e9f),       GUID_RC_REJ_RADIUS);
}

// ============================================================================
// flightStabilizationLlaToEnu (FlightStabilizationPointGate.h) — the ONLY conversion on the cmd-28
// flight path (receipt + launch re-convert).  An E/N transpose is exactly
// radius-invariant (r is symmetric in e/n) so no runtime gate can see it, and
// a degrees-as-radians slip only fails at runtime via the 100 m gate — both
// mutations must die HERE, pinned against hand-computed flat-earth geodesy.
namespace {
constexpr double kRefLatDeg = 38.0;
constexpr double kRefLonDeg = -122.0;
constexpr double kDeg2Rad   = 0.017453292519943295;
constexpr double kRefLatRad = kRefLatDeg * kDeg2Rad;
constexpr double kRefLonRad = kRefLonDeg * kDeg2Rad;
// 1e-4 deg of latitude on the R=6378137 sphere:
//   N = 1e-4 * pi/180 * 6378137 = 11.131949 m
// and the same arc of longitude scales by cos(38 deg) = 0.788011:
//   E = 11.131949 * cos(38 deg) = 8.772097 m
constexpr double kArcPerLatTick = 11.131949;   // m per 1e-4 deg, ref_alt = 0
constexpr double kArcPerLonTick = 8.772097;    // m per 1e-4 deg at 38N
}  // namespace

TEST(FlightStabilizationLlaToEnu, NorthOffsetMapsToNOnly) {
    float e = -1.0f, n = -1.0f;
    flightStabilizationLlaToEnu(kRefLatDeg + 1e-4, kRefLonDeg,
                     kRefLatRad, kRefLonRad, 0.0, e, n);
    EXPECT_NEAR(n, kArcPerLatTick, 2e-3);
    EXPECT_NEAR(e, 0.0, 1e-6);
}

TEST(FlightStabilizationLlaToEnu, EastOffsetMapsToEOnly_CosLatScaled) {
    float e = -1.0f, n = -1.0f;
    flightStabilizationLlaToEnu(kRefLatDeg, kRefLonDeg + 1e-4,
                     kRefLatRad, kRefLonRad, 0.0, e, n);
    EXPECT_NEAR(e, kArcPerLonTick, 2e-3);   // cos(lat)-scaled — kills E/N swap
    EXPECT_NEAR(n, 0.0, 1e-6);
}

TEST(FlightStabilizationLlaToEnu, SignsFollowSouthAndWest) {
    float e = 0.0f, n = 0.0f;
    flightStabilizationLlaToEnu(kRefLatDeg - 1e-4, kRefLonDeg - 1e-4,
                     kRefLatRad, kRefLonRad, 0.0, e, n);
    EXPECT_NEAR(n, -kArcPerLatTick, 2e-3);
    EXPECT_NEAR(e, -kArcPerLonTick, 2e-3);
}

TEST(FlightStabilizationLlaToEnu, RefPointIsOrigin) {
    float e = 99.0f, n = 99.0f;
    flightStabilizationLlaToEnu(kRefLatDeg, kRefLonDeg, kRefLatRad, kRefLonRad, 250.0, e, n);
    EXPECT_EQ(e, 0.0f);
    EXPECT_EQ(n, 0.0f);
}

TEST(FlightStabilizationLlaToEnu, RefAltitudeGrowsTheSphere) {
    // The EKF formula scales by (R_EARTH + ref_alt): 1000 m of pad altitude
    // stretches the arc by 1 + 1000/6378137 = 1.5678e-4.
    float e = 0.0f, n = 0.0f;
    flightStabilizationLlaToEnu(kRefLatDeg + 1e-4, kRefLonDeg,
                     kRefLatRad, kRefLonRad, 1000.0, e, n);
    EXPECT_NEAR(n, kArcPerLatTick * (1.0 + 1000.0 / 6378137.0), 2e-3);
}

TEST(FlightStabilizationLlaToEnu, RadiansContract_DegreesInputWouldExplode) {
    // Passing DEGREES where the formula multiplies by the earth radius gives
    // km-scale garbage; the pinned metre-scale values above already kill that
    // mutant, but pin the magnitude bound explicitly too.
    float e = 0.0f, n = 0.0f;
    flightStabilizationLlaToEnu(kRefLatDeg + 1e-4, kRefLonDeg + 1e-4,
                     kRefLatRad, kRefLonRad, 0.0, e, n);
    EXPECT_LT(std::hypot(e, n), 20.0f);
}

// ============================================================================
// flightStabilizationLaunchReconvert (FlightStabilizationPointGate.h) — the launch-time keep-vs-wipe
// policy.  A comparison flip here silently flies overhead on every Drift-Cast
// flight while the pre-flight echo stays green, so keep/wipe/boundary are
// host-pinned like the receipt gate.
TEST(FlightStabilizationLaunchReconvert, KeepsInRangePoint) {
    const auto lt = flightStabilizationLaunchReconvert(kRefLatDeg + 1e-4, kRefLonDeg,
                                            kRefLatRad, kRefLonRad, 0.0, 100.0f);
    EXPECT_TRUE(lt.point_kept);
    EXPECT_NEAR(lt.n_m, kArcPerLatTick, 2e-3);
    EXPECT_NEAR(lt.e_m, 0.0, 1e-6);
}

TEST(FlightStabilizationLaunchReconvert, WipesOutOfRangePointToOverhead) {
    // ~1113 m north — e.g. a point accepted against a REAL pad reference,
    // re-converted after a sim reset rebuilt a synthetic one.
    const auto lt = flightStabilizationLaunchReconvert(kRefLatDeg + 1e-2, kRefLonDeg,
                                            kRefLatRad, kRefLonRad, 0.0, 100.0f);
    EXPECT_FALSE(lt.point_kept);
    EXPECT_EQ(lt.e_m, 0.0f);
    EXPECT_EQ(lt.n_m, 0.0f);
}

TEST(FlightStabilizationLaunchReconvert, BoundaryRadiusKeeps_RejectNeverClamp) {
    // <= accepts: compute the exact converted radius, then use it as max_r.
    float e = 0.0f, n = 0.0f;
    flightStabilizationLlaToEnu(kRefLatDeg + 1e-4, kRefLonDeg + 1e-4,
                     kRefLatRad, kRefLonRad, 0.0, e, n);
    const float r = std::sqrt(e * e + n * n);
    EXPECT_TRUE(flightStabilizationLaunchReconvert(kRefLatDeg + 1e-4, kRefLonDeg + 1e-4,
                                        kRefLatRad, kRefLonRad, 0.0, r)
                    .point_kept);
    EXPECT_FALSE(flightStabilizationLaunchReconvert(kRefLatDeg + 1e-4, kRefLonDeg + 1e-4,
                                         kRefLatRad, kRefLonRad, 0.0,
                                         r * 0.999f)
                     .point_kept);
}

// ============================================================================
// Flight-stabilization-target echo transitions (FlightStabilizationPointGate.h) — the cmd-28 handler
// wiring rules: honor the gate verdict (a reject NEVER applies the point),
// bump seq on rejects too, leave the still-active display unchanged on
// reject, and supersede-bumps only on real content changes.
namespace {
OutStatusQueryData echoWithAcceptedPoint() {
    OutStatusQueryData q{};
    EXPECT_TRUE(flightStabilizationPointEchoApply(q, GUID_RC_ACCEPTED, 38.1, -122.2, 249.6f));
    return q;
}
}  // namespace

TEST(GuidTargetEchoApply, AcceptUpdatesDisplayAndSeqAndRc) {
    const OutStatusQueryData q = echoWithAcceptedPoint();
    EXPECT_EQ(q.tgt_status, GUID_TGT_GEO_ACTIVE);
    EXPECT_FLOAT_EQ(q.tgt_lat_deg, 38.1f);
    EXPECT_FLOAT_EQ(q.tgt_lon_deg, -122.2f);
    EXPECT_EQ(q.tgt_alt_m, 250);   // rounded, not truncated
    EXPECT_EQ(q.tgt_seq, 1);
    EXPECT_EQ(q.tgt_last_rc, GUID_RC_ACCEPTED);
}

TEST(GuidTargetEchoApply, RejectBumpsSeqButNeverAppliesOrTouchesDisplay) {
    for (uint8_t rc : {GUID_RC_REJ_RADIUS, GUID_RC_REJ_STATE, GUID_RC_REJ_LAW,
                       GUID_RC_REJ_NOREF, GUID_RC_REJ_BADVAL}) {
        OutStatusQueryData q = echoWithAcceptedPoint();
        // Returns false -> the caller must NOT move the flight target (the
        // inverted-#376 lie: app shows "rejected" while the target moved).
        EXPECT_FALSE(flightStabilizationPointEchoApply(q, rc, 40.0, -100.0, 10.0f))
            << "rc=" << (int)rc;
        // Display = the still-active PREVIOUS point, seq/rc = the verdict.
        EXPECT_EQ(q.tgt_status, GUID_TGT_GEO_ACTIVE);
        EXPECT_FLOAT_EQ(q.tgt_lat_deg, 38.1f);
        EXPECT_FLOAT_EQ(q.tgt_lon_deg, -122.2f);
        EXPECT_EQ(q.tgt_alt_m, 250);
        EXPECT_EQ(q.tgt_seq, 2);
        EXPECT_EQ(q.tgt_last_rc, rc);
    }
}

TEST(GuidTargetEchoSupersede, WipesDisplayBumpsSeqKeepsRc) {
    OutStatusQueryData q = echoWithAcceptedPoint();
    EXPECT_TRUE(flightStabilizationTargetEchoSupersede(q, GUID_TGT_EN_ACTIVE));
    EXPECT_EQ(q.tgt_status, GUID_TGT_EN_ACTIVE);
    EXPECT_EQ(q.tgt_lat_deg, 0.0f);
    EXPECT_EQ(q.tgt_lon_deg, 0.0f);
    EXPECT_EQ(q.tgt_alt_m, 0);
    EXPECT_EQ(q.tgt_seq, 2);
    // rc is "result of the LAST processed cmd 28" — a supersede isn't one.
    EXPECT_EQ(q.tgt_last_rc, GUID_RC_ACCEPTED);
}

TEST(GuidTargetEchoSupersede, NoOpDoesNotChurnSeq) {
    // Connect-time profile push with no cmd-28 point in play: seq must NOT
    // move, or every reconnect would shift the app's send baseline.
    OutStatusQueryData q{};
    q.tgt_status = GUID_TGT_NONE;
    EXPECT_FALSE(flightStabilizationTargetEchoSupersede(q, GUID_TGT_NONE));
    EXPECT_EQ(q.tgt_seq, 0);
    // Same status twice in a row after a real wipe: second one is a no-op.
    OutStatusQueryData g = echoWithAcceptedPoint();
    EXPECT_TRUE(flightStabilizationTargetEchoSupersede(g, GUID_TGT_NONE));
    EXPECT_FALSE(flightStabilizationTargetEchoSupersede(g, GUID_TGT_NONE));
    EXPECT_EQ(g.tgt_seq, 2);
}

TEST(GuidTargetEchoSupersede, StatusChangeAloneBumps) {
    // Sim-reset / cmd-65 path where only the status differs (display already
    // clear): the app still needs to SEE the transition.
    OutStatusQueryData q{};
    q.tgt_status = GUID_TGT_EN_ACTIVE;
    EXPECT_TRUE(flightStabilizationTargetEchoSupersede(q, GUID_TGT_NONE));
    EXPECT_EQ(q.tgt_seq, 1);
}

TEST(GuidFlownTargetSrc, GeoWinsThenModeDecides) {
    EXPECT_EQ(flightStabilizationFlownTargetSrc(true,  GUIDE_TARGET_OVERHEAD), GUID_TGT_GEO_ACTIVE);
    EXPECT_EQ(flightStabilizationFlownTargetSrc(true,  GUIDE_TARGET_POINT),    GUID_TGT_GEO_ACTIVE);
    EXPECT_EQ(flightStabilizationFlownTargetSrc(false, GUIDE_TARGET_POINT),    GUID_TGT_EN_ACTIVE);
    EXPECT_EQ(flightStabilizationFlownTargetSrc(false, GUIDE_TARGET_OVERHEAD), GUID_TGT_NONE);
}

// ============================================================================
// Wire-code uniqueness guard: OC<->FC I2C message types (#132 / #148)
// ============================================================================
// The "### Message Types from In ESP32 ###" block in RocketComputerTypes.h is
// a hand-assigned 8-bit code space (~0xA0-0xF1).  Both the OC and the FC
// dispatch on these with flat if/else-if chains that take the FIRST matching
// branch, so two constants sharing a value silently turn the later handler
// into dead code -- no compiler error, no link error, no test failure.
//
// That is exactly how #132 (rocket-profile sensor-cal sync) and #148 (mag-cal
// user-verify) collided: SENSOR_CAL_APPLY_PENDING/MSG/READ were assigned
// 0xDD/0xDE/0xDF, aliasing MAG_CAL_VERIFY_DONE/RESET/FORCE_APPLY, and a
// connect-time SENSOR_CAL_READ was silently handled as MAG_CAL_FORCE_APPLY
// ("force_apply refused: not in MAG_CALIBRATION session" -- bench 2026-05-29).
//
// This test makes that class of bug a hard failure: every message-type
// constant is listed once below and the values must be pairwise distinct.
// The list IS the registry -- when you add a message type to that header
// block, add it here too (and bump the count tripwire at the end).
//
// NOTE on scope: the REG_* read addresses (0x00-0x08) and the LoRa-namespace
// constants (LORA_BEACON_SYNC=0xBE, LORA_CMD_*, ...) are SEPARATE code spaces
// and are intentionally NOT included -- e.g. LORA_BEACON_SYNC=0xBE deliberately
// coincides with SERVO_TEST_MSG=0xBE and that overlap is harmless.  Only the
// OC<->FC message-type block must be internally unique.
TEST(RocketComputerTypes, MessageTypeCodes_AllUnique) {
    struct MsgType { uint8_t value; const char* name; };
#define MT(c) MsgType{ (c), #c }
    const MsgType codes[] = {
        MT(OUT_STATUS_QUERY),         MT(GNSS_MSG),
        MT(ISM6HG256_MSG),            MT(BMP585_MSG),
        MT(MMC5983MA_MSG),            MT(NON_SENSOR_MSG),
        MT(POWER_MSG),                MT(START_LOGGING),
        MT(END_FLIGHT),               MT(OUT_STATUS_RESPONSE),
        MT(CAMERA_START),             MT(CAMERA_STOP),
        // Retired with the piezo; kept here so neither code is reassigned
        // while a down-level OC can still serve them.
        MsgType{ 0xAC, "SOUNDS_ENABLE (retired)" },
        MsgType{ 0xAD, "SOUNDS_DISABLE (retired)" },
        MT(SERVO_CONFIG_PENDING),     MT(PID_CONFIG_PENDING),
        MT(SERVO_CONFIG_MSG),         MT(PID_CONFIG_MSG),
        MT(SERVO_CTRL_ENABLE),        MT(SERVO_CTRL_DISABLE),
        MT(SIM_CONFIG_PENDING),       MT(SIM_CONFIG_MSG),
        MT(SIM_START_CMD),            MT(SIM_STOP_CMD),
        MT(GROUND_TEST_START),        MT(GROUND_TEST_STOP),
        MT(GYRO_CAL_CMD),             MT(GAIN_SCHED_ENABLE),
        MT(GAIN_SCHED_DISABLE),       MT(SERVO_TEST_PENDING),
        MT(SERVO_TEST_MSG),           MT(SERVO_TEST_STOP),
        MT(ROLL_PROFILE_PENDING),     MT(ROLL_PROFILE_MSG),
        MT(ROLL_PROFILE_CLEAR),       MT(SERVO_REPLAY_PENDING),
        MT(SERVO_REPLAY_MSG),         MT(SERVO_REPLAY_STOP),
        MT(ROLL_CTRL_CONFIG_PENDING), MT(ROLL_CTRL_CONFIG_MSG),
        MT(FLIGHT_STABILIZATION_ENABLE),          MT(FLIGHT_STABILIZATION_DISABLE),
        MT(FLIGHT_STABILIZATION_TELEM_MSG),       MT(FIN_STATUS_MSG),
        MT(FLIGHT_STABILIZATION_ID_MSG),
        MT(CAMERA_CONFIG_PENDING),
        MT(CAMERA_CONFIG_MSG),        MT(PYRO_CONFIG_PENDING),
        MT(PYRO_CONFIG_MSG),          MT(PYRO_CONT_TEST),
        MT(PYRO_FIRE_TEST),           MT(IIS2MDC_MSG),
        MT(SNAPSHOT_MSG),             MT(GET_FLIGHT_SNAPSHOT),
        MT(MAG_CAL_START),            MT(MAG_CAL_ABORT),
        MT(MAG_CAL_ACCEPT),           MT(MAG_CAL_RETRY),
        MT(MAG_CAL_STATUS_MSG),       MT(MAG_CAL_COMPUTE_FIT),
        MT(MAG_CAL_VERIFY_DONE),      MT(MAG_CAL_VERIFY_RESET),
        MT(MAG_CAL_FORCE_APPLY),      MT(MAG_CAL_APPLY_PENDING),
        MT(MAG_CAL_APPLY_MSG),        MT(MAG_CAL_READ),
        MT(SENSOR_CAL_APPLY_PENDING), MT(SENSOR_CAL_APPLY_MSG),
        MT(SENSOR_CAL_READ),          MT(SENSOR_CAL_STATUS_MSG),
        MT(FLIGHT_SETTINGS_MSG),      MT(LOG_BUFFER_STATS_MSG),
        MT(OC_IDENTITY_MSG),          // #1658: OC→self, the computer that wrote the log
        // OTA relay control block (#8 Phase 4): OC->FC control over I2C
        // (0xE3-0xE6), FC->OC status over I2S (OTA_STATUS_MSG=0xE7).  The
        // sensor-cal block was deliberately moved to 0xE8+ to keep 0xE3-0xE7
        // free for these (see RocketComputerTypes.h).
        MT(OTA_BEGIN_PENDING),        MT(OTA_BEGIN_MSG),
        MT(OTA_FINISH_CMD),           MT(OTA_ABORT_CMD),
        MT(OTA_STATUS_MSG),           MT(OTA_DATA_CHUNK),
        // FC->OC firmware-version push, relayed to the app for OTA verify (#8 P4).
        MT(FC_IDENTITY),
        // Board->rocket mounting orientation setting (app->OC->FC).
        MT(ORIENT_CONFIG_PENDING),    MT(ORIENT_CONFIG_MSG),
        MT(LORA_MSG),
        // Flight stabilization + fin-layout config (were missing from this registry —
        // the pre-flight review's #386 gap; a colliding new code would have
        // passed the guard silently).
        MT(FLIGHT_STABILIZATION_CONFIG_PENDING),  MT(FLIGHT_STABILIZATION_CONFIG_MSG),
        MT(FIN_CONFIG_PENDING),       MT(FIN_CONFIG_MSG),
        // IMU logging rate config (BLE cmd 67).
        MT(IMU_RATE_CONFIG_PENDING),  MT(IMU_RATE_CONFIG_MSG),
        // #435 Drift-Cast flight stabilization point (BLE cmd 28).
        MT(FLIGHT_STABILIZATION_POINT_PENDING),   MT(FLIGHT_STABILIZATION_POINT_MSG),
        // #402: FC->OC slave TX-ring desync recovery trigger.
        MT(I2C_TX_RESYNC),
        // OC-self-emitted uplink RX record — the rocket's only RF measurement.
        MT(LORA_UPLINK_MSG),
        // FC->OC boot progress during setup_fc, before the I2S stream exists.
        MT(FC_BOOT_STATUS_MSG),
        // FC->OC full config report (#915) — what the app readback can't see.
        MT(CONFIG_REPORT_MSG),
        // FC->OC per-satellite GNSS report, log-only. First code in the 0x90
        // block: 0xA0-0xFD is full (see RocketComputerTypes.h).
        MT(GNSS_SAT_MSG),
        MT(RECOVERY_END_PENDING),
        // #1485: FC->OC IMU batch, unpacked by the OC into ISM6HG256_MSG frames.
        MT(ISM6_BATCH_MSG),
        // #1156 item 7: the base station's own log records. They share the
        // one 8-bit `type` space and the same packMessage framing, and they
        // are what took 0xFC/0xFD — but they were never in this registry, so
        // a new FC<->OC code assigned to either value passed every guard.
        MT(BS_LORA_RX_MSG),
        MT(BS_EVENT_MSG),
        // #1553: OC-self-emitted fault-current trip record, third in the 0x90 block.
        MT(PYRO_FAULT_TRIP_MSG),
        // FC->OC raw RTCM3 frames from the GNSS receiver (LC86G MSM7), log-only.
        MT(GNSS_RTCM_MSG),
        // FC->OC the raw-GNSS shadow filter's state (#1600), log-only.
        MT(RAW_GNSS_EKF_MSG),
        // #1600 phase 5: the pad calibration (BLE cmd 75) and its progress.
        MT(PAD_CAL_PENDING),
        MT(PAD_CAL_CONFIG_MSG),
        MT(PAD_CAL_STATUS_MSG),
        // how GNSS feeds the raw-GNSS filter, to the app behind 0xD5.
        MT(RAW_NAV_STATUS_MSG),
        // #1508: the receiver's fix and raw measurements against the IMU, log-only.
        MT(GNSS_CHECK_MSG),
        // the raw-GNSS filter's attitude 1-sigma and IMU biases, log-only.
        MT(RAW_GNSS_ATT_MSG),
        // the IMU's die temperature, log-only.
        MT(IMU_TEMP_MSG),
        // the GPS-to-MCU clock line, log-only.
        MT(GNSS_CLOCK_MSG),
        // what a replay needs from the pad, once after launch, log-only.
        MT(PAD_CONTEXT_MSG),
        // the heading from thrust, each fit, log-only.
        MT(HEADING_FIT_MSG),
        // the low-g accelerometer's six-face hand calibration (#1629): the
        // apply pair, the read, the face window and the FC's status reply --
        // the 0x80 block's first codes.
        MT(ACC_CAL_APPLY_PENDING),    MT(ACC_CAL_APPLY_MSG),
        MT(ACC_CAL_READ),             MT(ACC_CAL_STATUS_MSG),
        MT(ACC_FACE_PENDING),
        // the high-g's six-face alignment to the low-g: the apply pair (BLE 80).
        MT(HG_CAL_APPLY_PENDING),     MT(HG_CAL_APPLY_MSG),
        // GNSS log setting (BLE cmd 79): two codes from the top of the 0x80
        // block.
        MT(GNSS_LOG_CONFIG_PENDING),  MT(GNSS_LOG_CONFIG_MSG),
        // GNSS antenna offset (BLE cmd 81): the pair below the GNSS log's.
        MT(ANTENNA_CONFIG_PENDING),   MT(ANTENNA_CONFIG_MSG),
        // the gnss-sdr-dev board's IMU on its flight board (BLE cmd 83): the
        // FC's relay of the board's report and the command pair, after
        // OC_IDENTITY_MSG.
        MT(SDR_ALIGN_STATUS_MSG),
        MT(SDR_ALIGN_CMD_PENDING),    MT(SDR_ALIGN_CMD_MSG),
        // the broadcast ionosphere on its own (BLE cmd 84), the 0x80 block's
        // last free code; its payload rides PAD_CAL_CONFIG_MSG.
        MT(IONO_SET_PENDING),
        // #1409: OC-self-emitted supply status record, the 0x70 block's first.
        MT(SUPPLY_STATUS_MSG),
        // the ascent channels (staging, air start): the flight record's trace
        // and settings, and the FC's report of the limits it holds (0x71-0x73).
        MT(PYRO_ASCENT_TRACE_MSG),    MT(PYRO_ASCENT_SETTINGS_MSG),
        MT(PYRO_ASCENT_REPORT_MSG),
        // a raw receiver's L5-band satellite record, after the ascent ones (0x74).
        MT(GNSS_SAT_L5_MSG),
    };
#undef MT

    std::map<uint8_t, const char*> seen;
    for (const auto& c : codes) {
        auto result = seen.emplace(c.value, c.name);
        const bool inserted = result.second;
        const char* first   = result.first->second;
        EXPECT_TRUE(inserted)
            << "Duplicate OC<->FC message-type code 0x" << std::hex
            << std::uppercase << (int)c.value << std::dec << ": " << c.name
            << " collides with " << first << ". Flat if/else-if dispatch on "
               "both ends takes the first match, so one of these handlers is "
               "silently dead. Reassign one to a free value.";
    }

    // Tripwire: keep the registry above exhaustive.  If you add or remove a
    // message type in RocketComputerTypes.h, update this list AND this count
    // -- the uniqueness check is only as strong as the list it walks.
    // 87 = 80 prior + flight stabilization/fin config pair codes (were missing, #386 gap)
    //    + I2C_TX_RESYNC (#402) + IMU rate config pair (BLE cmd 67).
    // 89 = 87 + Drift-Cast flight stabilization point pair (#435, BLE cmd 28).
    // 90 = 89 + LORA_UPLINK_MSG (OC-self-emitted uplink RSSI/SNR record).
    // 91 = 90 + FC_BOOT_STATUS_MSG (FC->OC boot progress during setup_fc).
    // 92 = 91 + CONFIG_REPORT_MSG (#915 full config report).  This left
    //      exactly TWO free codes in the space (0xFC, 0xFD), since taken by
    //      the base station's own log records.
    // 93 = 92 + GNSS_SAT_MSG (per-satellite GNSS record).  0xA0-0xFD being
    //      full, it opens the 0x90-0x9F block — see RocketComputerTypes.h.
    // 94 = 93 + RECOVERY_END_PENDING (#1176 step 6), the second code in that
    //      same 0x90 block.
    // 96 = 94 + BS_LORA_RX_MSG (0xFC) + BS_EVENT_MSG (0xFD), the base-station
    //      log records that had taken "the last two free codes" without being
    //      registered (#1156 item 7). The 0xA0-0xFD space is FULL; new codes
    //      go in the 0x90 block.
    // 98 = 97 + PYRO_FAULT_TRIP_MSG (0x94, #1553 fault-current trip record).
    // 99 = 98 + GNSS_RTCM_MSG (0x95, the LC86G's raw RTCM3 frames).
    // 100 = 99 + RAW_GNSS_EKF_MSG (0x96, the raw-GNSS shadow filter, #1600).
    // 103 = 100 + the pad calibration's PAD_CAL_PENDING / PAD_CAL_CONFIG_MSG /
    //       PAD_CAL_STATUS_MSG (0x97-0x99, #1600 phase 5).
    // 104 = 103 + GNSS_CHECK_MSG (0x9A, the physics checks on the GNSS, #1508).
    // 105 = 104 + RAW_GNSS_ATT_MSG (0x9B, the raw-GNSS filter's attitude 1-sigma).
    // 106 = 105 + IMU_TEMP_MSG (0x9C, the IMU's die temperature).
    // 107 = 106 + GNSS_CLOCK_MSG (0x9D, the GPS-to-MCU clock line).
    // 108 = 107 + PAD_CONTEXT_MSG (0x9E, the pad, written once after launch).
    // 109 = 108 + HEADING_FIT_MSG (0x9F, the heading from thrust): the 0x90
    //       block is full; new codes go in 0x09-0x8F.
    // 114 = 109 + the low-g hand calibration's ACC_CAL_APPLY_PENDING /
    //       ACC_CAL_APPLY_MSG / ACC_CAL_READ / ACC_CAL_STATUS_MSG /
    //       ACC_FACE_PENDING (0x80-0x84, #1629).
    // 116 = 114 + the GNSS log setting pair GNSS_LOG_CONFIG_PENDING /
    //       GNSS_LOG_CONFIG_MSG (0x8E/0x8F, BLE cmd 79), from the top of
    //       the 0x80 block.
    // 118 = 116 + the high-g alignment's HG_CAL_APPLY_PENDING /
    //       HG_CAL_APPLY_MSG (0x85/0x86, BLE cmd 80).
    // 120 = 118 + the GNSS antenna offset pair ANTENNA_CONFIG_PENDING /
    //       ANTENNA_CONFIG_MSG (0x8C/0x8D, BLE cmd 81), below the GNSS log's.
    // 121 = 120 + OC_IDENTITY_MSG (0x87, #1658), the OC's own record of which
    //       computer wrote the log, after the high-g pair.
    // 124 = 121 + the gnss-sdr-dev board's IMU: SDR_ALIGN_STATUS_MSG /
    //       SDR_ALIGN_CMD_PENDING / SDR_ALIGN_CMD_MSG (0x88-0x8A, BLE cmd 83).
    // 125 = 124 + IONO_SET_PENDING (0x8B, BLE cmd 84), the broadcast
    //       ionosphere on its own. The 0x80 block is full.
    // 126 = 125 + SUPPLY_STATUS_MSG (0x70, #1409), the OC's supply record,
    //       which opens the 0x70 block.
    // 129 = 126 + the ascent records: PYRO_ASCENT_TRACE_MSG /
    //       PYRO_ASCENT_SETTINGS_MSG (0x71/0x72) and PYRO_ASCENT_REPORT_MSG
    //       (0x73, the FC's report of the ascent limits it holds).
    // 130 = 129 + GNSS_SAT_L5_MSG (0x74), a raw receiver's L5 band.
    // 131 = 130 + RAW_NAV_STATUS_MSG (0x75), how GNSS feeds the raw-GNSS
    //       filter, for the GNSS page.
    // 132 = 131 + FIN_STATUS_MSG (0x76), the 5 Hz final-actuator record.
    // 133 = 132 + FLIGHT_STABILIZATION_ID_MSG (0x77), the high-rate system-ID record.
    EXPECT_EQ(sizeof(codes) / sizeof(codes[0]), 133u)
        << "Message-type count changed: update the registry in this test to "
           "match the '### Message Types from In ESP32 ###' header block.";
}

// ============================================================================
// Issue #150: adaptive FCC hop dwell — airtime-derived, compliance-bounded
// ============================================================================
// FCC 15.247 FHSS binds accumulated TRANSMIT AIRTIME on any single
// frequency: < 0.4 s per 10 s window at channel BW >= 250 kHz, per 20 s
// window below.  The schedule satisfies it per-visit (`dwell` packets on
// one channel) as long as one full cycle outlasts the window, so a channel
// is never revisited inside it.  Both halves are pinned here against the
// shared airtime formula that the OC scheduler and BS follower use.

namespace fhss150 {
// Production telemetry frame: sizeof(LoRaData), pinned at 65 by the
// header's static_asserts (#191 repack: 65 B is airtime-identical to the
// 66 B frame these numbers were derived at — LoRa symbol-block
// quantization).  Growing the frame has a real regulatory cost — at 56 B
// the SF10/BW250 long-range rung crosses the FCC 400 ms occupancy line —
// so the table below fails deliberately if it changes.
// #850: budget against the LARGER of the two frames. Sizing the schedule
// on the slow one would under-count every fast frame and walk the link
// straight into the occupancy limit.
constexpr size_t  kTelemFrameLen = SIZE_OF_LORA_BUDGET;
constexpr uint8_t kCr            = LORA_FACTORY_RENDEZVOUS_CR;  // 4/5 on both ends
// = out_computer config.h LORA_TX_RATE_HZ.  Telemetry is an unconditional
// 2 Hz in every transmitting state.  If the rate ever rises, re-derive the
// revisit bound below — BW125 hopping stops being legal near 4 Hz.
constexpr float   kTxRateHz      = 2.0f;
// Current name-beacon frame (sync + id + name).  Update if it grows.
constexpr size_t  kBeaconLen     = 23;

inline uint32_t telemToaMs(uint8_t sf, float bw_khz) {
    return loraTimeOnAirMs(kTelemFrameLen, sf, bw_khz, kCr,
                           LORA_TELEM_PREAMBLE_SYMS);
}
inline uint32_t fccWindowSec(float bw_khz) {
    return (bw_khz >= 250.0f) ? 10u : 20u;
}
}  // namespace fhss150

TEST(LoraTimeOnAir, PinsTheNumbersTheDwellTableRestsOn) {
    using namespace fhss150;
    // Semtech AN1200.13 at the production FAST frame (55 B since #850 split
    // the downlink; was 65 B, and the pinned numbers below dropped with it).
    EXPECT_NEAR(telemToaMs(8,  250.0f), 102.0, 2.0);   // was 112
    EXPECT_NEAR(telemToaMs(9,  250.0f), 183.0, 2.0);   // was 203
    // The long-range rung. This is the number the whole frame budget exists to
    // protect: at 65 B it was 386 ms against a 390 ms dwell budget — 4 ms of
    // margin, which is why the #150 doc says frame growth "breaks this first".
    // The two-frame split bought back 41 ms, and the low data rate mode
    // (LoraLowDataRate.h) spends them: 345 ms without it. At 56 B it is over.
    EXPECT_EQ(telemToaMs(10, 250.0f), 386u);
    EXPECT_GT(loraTimeOnAirMs(kTelemFrameLen + 1, 10, 250.0f, kCr, LORA_TELEM_PREAMBLE_SYMS),
              LORA_HOP_DWELL_BUDGET_MS);
    EXPECT_EQ(telemToaMs(11, 500.0f), 304u);   // not on here: it would be 366
    EXPECT_EQ(telemToaMs(9, 125.0f), 366u);    // nor here: 427
    // SF11 @ BW250 still cannot fit even one packet in the budget.
    EXPECT_GT(telemToaMs(11, 250.0f), LORA_HOP_DWELL_BUDGET_MS);
}

TEST(LoraHopDwell, AdaptiveTable) {
    using namespace fhss150;
    // The ladder the iOS picker exposes (0 = hopping unavailable, GUI
    // greys the option).  Since 2026-12-10 every hopping rocket dwells one
    // frame per channel (several-rocket hopping, LoraHopSchedule.h), so the
    // only question left per row is whether one frame fits the budget.
    // Derived, not designed — if a row flips, the frame grew or someone
    // touched the budget: both are regulatory decisions.
    struct Row { uint8_t sf; float bw; uint8_t dwell; };
    const Row rows[] = {
        // Before 2026-12-10 these were 4, 3, 2, 1 at BW250; 3, 1, 1 at
        // BW125; 4, 4, 4, 2, 1 at BW500.  The 0 rows are unchanged.
        {7,  250.0f, 1}, {8,  250.0f, 1}, {9,  250.0f, 1},
        {10, 250.0f, 1},                       // the +5 dB long-range rung
        {11, 250.0f, 0}, {12, 250.0f, 0},
        {7,  125.0f, 1}, {8,  125.0f, 1}, {9,  125.0f, 1}, {10, 125.0f, 0},
        {7,  500.0f, 1}, {8,  500.0f, 1}, {9,  500.0f, 1},
        {10, 500.0f, 1}, {11, 500.0f, 1}, {12, 500.0f, 0},
    };
    for (const auto& r : rows) {
        EXPECT_EQ(loraHopDwellForConfig(r.sf, r.bw, kTelemFrameLen, kCr),
                  r.dwell)
            << "SF" << (int)r.sf << "/BW" << r.bw
            << " toa=" << telemToaMs(r.sf, r.bw) << " ms";
    }
}

TEST(LoraHopDwell, ComplianceInvariant) {
    using namespace fhss150;
    // The binding check: for EVERY modulation the firmware can be
    // configured into, either hopping is refused (dwell 0) or a full
    // dwell visit stays under the FCC 400 ms occupancy line.
    const float bws[] = {125.0f, 250.0f, 500.0f};
    for (uint8_t sf = 6; sf <= 12; sf++) {
        for (float bw : bws) {
            const uint8_t d = loraHopDwellForConfig(sf, bw, kTelemFrameLen, kCr);
            if (d == 0) continue;
            EXPECT_LE(d * telemToaMs(sf, bw), 400u)
                << "SF" << (int)sf << "/BW" << bw << " dwell=" << (int)d;
        }
    }
}

TEST(LoraHopDwell, FullCycleRevisitOutlastsTheFccWindow) {
    using namespace fhss150;
    // Per-visit occupancy is only sufficient if a channel is never
    // revisited inside the window.  Worst case is the FCC floor channel
    // count (skip-mask at its most aggressive) at the production TX rate.
    const float bws[] = {125.0f, 250.0f, 500.0f};
    for (uint8_t sf = 6; sf <= 12; sf++) {
        for (float bw : bws) {
            const uint8_t d = loraHopDwellForConfig(sf, bw, kTelemFrameLen, kCr);
            if (d == 0) continue;
            const float cycle_s =
                (float)loraFhssMinChannels(bw) * (float)d / kTxRateHz;
            EXPECT_GE(cycle_s, (float)fccWindowSec(bw))
                << "SF" << (int)sf << "/BW" << bw << " dwell=" << (int)d;
        }
    }
}

// ---- Link-mode default: hopping (2026-12-10), loraHopDefaultMigrate ----
// A stand-in for the "lora" Preferences namespace: absent keys read the
// caller's default, as Arduino Preferences does.
namespace {
struct FakeLoraPrefs {
    std::map<std::string, uint8_t> keys;
    int writes = 0;
    uint8_t getUChar(const char* k, uint8_t def) const {
        const auto it = keys.find(k);
        return it == keys.end() ? def : it->second;
    }
    size_t putUChar(const char* k, uint8_t v) { keys[k] = v; writes++; return 1; }
    // What the firmware does right after the move: read "hopdis", default 0.
    bool hopDisabled() const { return getUChar("hopdis", 0) != 0; }
};
}  // namespace

TEST(LoraHopDefault, NewBoardHops) {
    FakeLoraPrefs p;   // erased NVS, or a schema wipe
    EXPECT_FALSE(loraHopDefaultMigrate(p));   // nothing moved off Fixed
    EXPECT_FALSE(p.hopDisabled());
    EXPECT_EQ(p.getUChar("hopdef", 0), LORA_HOP_DEFAULT_VERSION);
}

TEST(LoraHopDefault, BoardOnTheOldFixedDefaultMovesToHoppingOnce) {
    FakeLoraPrefs p;
    p.keys["hopdis"] = 1;   // seeded by the #150 first boot, no "hopdef"
    EXPECT_TRUE(loraHopDefaultMigrate(p));
    EXPECT_FALSE(p.hopDisabled());
    EXPECT_EQ(p.getUChar("hopdef", 0), LORA_HOP_DEFAULT_VERSION);
}

TEST(LoraHopDefault, BoardAlreadyHoppingStaysHopping) {
    FakeLoraPrefs p;
    p.keys["hopdis"] = 0;   // picked Hopping in the app before the change
    EXPECT_FALSE(loraHopDefaultMigrate(p));
    EXPECT_FALSE(p.hopDisabled());
}

TEST(LoraHopDefault, FixedPickedAfterTheMoveSticksAcrossBoots) {
    FakeLoraPrefs p;
    p.keys["hopdis"] = 1;
    ASSERT_TRUE(loraHopDefaultMigrate(p));   // first boot on the new build
    p.keys["hopdis"] = 1;                    // the user picks Fixed Channel (cmd 17)
    const int writes = p.writes;
    for (int boot = 0; boot < 3; boot++) {
        EXPECT_FALSE(loraHopDefaultMigrate(p));
        EXPECT_TRUE(p.hopDisabled());
    }
    EXPECT_EQ(p.writes, writes);   // no NVS writes once moved
}

TEST(LoraHopDefault, SecondCallInOneBootDoesNothing) {
    // The rocket runs it at the early NVS load and again in initPeripherals.
    FakeLoraPrefs p;
    p.keys["hopdis"] = 1;
    EXPECT_TRUE(loraHopDefaultMigrate(p));
    const int writes = p.writes;
    EXPECT_FALSE(loraHopDefaultMigrate(p));
    EXPECT_EQ(p.writes, writes);
}

TEST(LoraHopDefault, ALaterVersionMovesBoardsAgain) {
    // A future default change bumps LORA_HOP_DEFAULT_VERSION; a board stored
    // at an older version takes the move again.
    FakeLoraPrefs p;
    p.keys["hopdis"] = 1;
    p.keys["hopdef"] = (uint8_t)(LORA_HOP_DEFAULT_VERSION - 1);
    EXPECT_TRUE(loraHopDefaultMigrate(p));
    EXPECT_FALSE(p.hopDisabled());
}

TEST(LoraHopDwell, BeaconSuppressionDuringHopIsLoadBearing) {
    using namespace fhss150;
    // Name beacons transmit every 2 s in non-INFLIGHT states.  If one
    // rode a hop-dwell channel visit at the long-range rung, the visit
    // would blow the occupancy line — which is exactly why the OC
    // suppresses beacons while hop_active_ (they'd ride hop channels the
    // BS already follows, so they add nothing either).
    const uint8_t d10 = loraHopDwellForConfig(10, 250.0f, kTelemFrameLen, kCr);
    ASSERT_GT(d10, 0);
    const uint32_t beacon_toa =
        loraTimeOnAirMs(kBeaconLen, 10, 250.0f, kCr, LORA_TELEM_PREAMBLE_SYMS);
    EXPECT_GT(d10 * telemToaMs(10, 250.0f) + beacon_toa, 400u)
        << "if this passes, beacon suppression stopped being load-bearing";
    // At SF8 a beacon on top of three rockets' frames on one channel (dwell
    // 1, LoraHopSchedule.h) would leave little margin: 3 x 102 + 61 = 367.
    const uint32_t beacon8 =
        loraTimeOnAirMs(kBeaconLen, 8, 250.0f, kCr, LORA_TELEM_PREAMBLE_SYMS);
    EXPECT_LE(3 * telemToaMs(8, 250.0f) + beacon8, 400u);
}

TEST(LoraHopSchedule, ManualScanHandoffKeepsFloorAndCoverage) {
    using namespace fhss150;
    // The pure-function path a user's manual Frequency Scan takes while
    // hopping (#150, settled decision 3): hostile scan → channel-set
    // selection enforces the FCC floor → the seq schedule then cycles
    // EXACTLY the surviving active set.
    const uint8_t n = loraChannelCount(250.0f);
    ASSERT_GE(n, 50u);
    float  freqs[139];
    int8_t rssi[139];
    for (uint8_t i = 0; i < n; i++) {
        freqs[i] = loraChannelMHz(250.0f, i);
        rssi[i]  = (i % 5 == 0) ? -100 : -50;   // most channels loud
    }
    LoRaChannelSetSelection out{};
    loraSelectChannelSet(freqs, rssi, n, 250.0f, &out);

    uint16_t n_active = 0;
    for (uint8_t i = 0; i < out.n_channels; i++) {
        if (!loraSkipMaskTest(out.skip_mask, i)) n_active++;
    }
    ASSERT_GE(n_active, loraFhssMinChannels(250.0f));

    const uint8_t dwell = loraHopDwellForConfig(8, 250.0f, kTelemFrameLen, kCr);
    ASSERT_EQ(dwell, 1);
    LoraHopOrder order;
    loraHopOrderBuild(&order, /*network_id=*/7, out.n_channels, out.skip_mask);
    ASSERT_EQ(order.n_active, n_active);
    uint32_t counts[256] = {0};
    for (uint32_t s = 0; s < n_active; s++) {
        counts[loraHopOrderChannel(&order, s)]++;
    }
    for (uint8_t c = 0; c < out.n_channels; c++) {
        if (loraSkipMaskTest(out.skip_mask, c)) {
            EXPECT_EQ(counts[c], 0u) << "masked ch " << (int)c;
        } else {
            EXPECT_EQ(counts[c], 1u) << "active ch " << (int)c;
        }
    }
}

// ============================================================================
// Issue #150 review fixes: CR link gate, home-channel skip, 0xFE sentinel
// ============================================================================

TEST(LoraHopDwell, LinkGateRefusesNonFactoryCr) {
    using namespace fhss150;
    // CR-only cmd-10 changes are unverifiable over the air (explicit-header
    // RX decodes any payload CR, so the transaction's commit criterion is
    // CR-blind) — a one-sided CR commit would give the two ends different
    // dwells with no heal short of reboot.  The link gate refuses hopping
    // at any CR but the factory one, so no packet-loss pattern can split
    // the schedule.
    EXPECT_EQ(loraHopDwellForLink(8, 250.0f, kTelemFrameLen,
                                  LORA_FACTORY_RENDEZVOUS_CR),
              loraHopDwellForConfig(8, 250.0f, kTelemFrameLen,
                                    LORA_FACTORY_RENDEZVOUS_CR));
    for (uint8_t cr = 6; cr <= 8; cr++) {
        EXPECT_EQ(loraHopDwellForLink(8, 250.0f, kTelemFrameLen, cr), 0)
            << "cr=" << (int)cr;
    }
}

TEST(LoraHomeChannelSkip, OffGridFactoryRendezvousIsNoOp) {
    // 915.0 sits between BW250 grid channels (902.125 + 0.375k), so the
    // factory default never coincides and the skip is a no-op there.
    EXPECT_EQ(loraGridIndexOfFreq(250.0f, LORA_FACTORY_RENDEZVOUS_MHZ), -1);
    uint8_t mask[LORA_SKIP_MASK_MAX_BYTES] = {0};
    EXPECT_FALSE(loraApplyHomeChannelSkip(mask, 250.0f,
                                          LORA_FACTORY_RENDEZVOUS_MHZ));
    for (size_t i = 0; i < LORA_SKIP_MASK_MAX_BYTES; i++) {
        EXPECT_EQ(mask[i], 0u);
    }
}

TEST(LoraHomeChannelSkip, OnGridHomeIsExcludedFromTheSchedule) {
    // A scan-applied operating frequency CAN land exactly on a grid
    // channel; hop-session transition packets transmit on it outside the
    // schedule, so the coincident slot is implicitly skipped on both ends
    // — otherwise a transition packet plus a scheduled dwell visit could
    // stack past the FCC 400 ms occupancy line in one window.
    const float home = loraChannelMHz(250.0f, 34);   // 914.875 MHz, on-grid
    EXPECT_EQ(loraGridIndexOfFreq(250.0f, home), 34);
    uint8_t mask[LORA_SKIP_MASK_MAX_BYTES] = {0};
    ASSERT_TRUE(loraApplyHomeChannelSkip(mask, 250.0f, home));
    EXPECT_TRUE(loraSkipMaskTest(mask, 34));
    const uint8_t n = loraChannelCount(250.0f);
    LoraHopOrder order;
    loraHopOrderBuild(&order, /*network_id=*/1, n, mask);
    for (uint32_t s = 0; s < (uint32_t)(4 * n); s++) {
        EXPECT_NE(loraHopOrderChannel(&order, s), 34) << "step=" << s;
    }
}

TEST(LoraHomeChannelSkip, WithheldAtTheFccFloor) {
    // The implicit skip must never take the active count below the FCC
    // floor — in that corner the coincidence risk is accepted and the
    // floor wins.
    const uint8_t n     = loraChannelCount(250.0f);
    const uint8_t floor_ = loraFhssMinChannels(250.0f);
    ASSERT_GT(n, floor_);
    uint8_t mask[LORA_SKIP_MASK_MAX_BYTES] = {0};
    uint8_t masked = 0;
    for (uint8_t i = 0; i < n && masked < (uint8_t)(n - floor_); i++) {
        if (i == 34) continue;              // keep the home channel active
        loraSkipMaskSet(mask, i);
        masked++;
    }
    // Exactly `floor_` channels remain active; the skip must be withheld.
    EXPECT_FALSE(loraApplyHomeChannelSkip(mask, 250.0f,
                                          loraChannelMHz(250.0f, 34)));
    EXPECT_FALSE(loraSkipMaskTest(mask, 34));
}

TEST(LoraHopSentinels, OffScheduleMarkerCannotCollideWithChannelIndices) {
    // 0xFE ("hopping, momentarily off-schedule") and 0xFF ("not hopping")
    // must stay clear of every real channel index at every bandwidth —
    // loraChannelCount caps at 253 to guarantee it.
    EXPECT_NE(LORA_NEXT_CH_HOP_OFFSCHEDULE, LORA_NEXT_CH_NO_HOP);
    EXPECT_LE(loraChannelCount(125.0f), 253);
    EXPECT_LE(loraChannelCount(250.0f), 253);
    EXPECT_LE(loraChannelCount(500.0f), 253);
    EXPECT_GT((int)LORA_NEXT_CH_HOP_OFFSCHEDULE,
              (int)loraChannelCount(125.0f));
}


// ---------------------------------------------------------------------------
// GNSS per-satellite record (GNSS_SAT_MSG / GNSSSatData)
//
// Variable-length on the wire (10 + 6 * num_blocks), packed by gnssSatSelect()
// with a tracked-first policy so truncation only ever drops satellites the
// receiver is merely searching for.  These pin the layout the Python decoder
// and the COCOM flight-log converter read, and the selection policy.
// ---------------------------------------------------------------------------
TEST(RocketComputerTypes, GnssSatRecord_WireLayout) {
    EXPECT_EQ(sizeof(GNSSSatBlock), 6u);
    EXPECT_EQ(GNSS_SAT_HEADER_BYTES, 10u);
    EXPECT_EQ(sizeof(GNSSSatData), GNSS_SAT_HEADER_BYTES + 6u * GNSS_SAT_MAX_BLOCKS);
    EXPECT_LE(sizeof(GNSSSatData), MAX_PAYLOAD);
    EXPECT_EQ(gnssSatWireSize(0), 10u);
    EXPECT_EQ(gnssSatWireSize(12), 82u);
    EXPECT_EQ(gnssSatWireSize(GNSS_SAT_MAX_BLOCKS), sizeof(GNSSSatData));
    // An over-count clamps to the struct rather than reading past it.
    EXPECT_EQ(gnssSatWireSize(255), sizeof(GNSSSatData));
    EXPECT_EQ(GNSS_SAT_MSG, 0x90);
}

TEST(RocketComputerTypes, GnssSatFlags_PackFieldsWithoutSmearing) {
    const uint8_t f = gnssSatFlags(true, 7, 1, true, false);
    EXPECT_TRUE(f & GNSS_SAT_F_USED);
    EXPECT_EQ((f & GNSS_SAT_F_QUAL_MASK) >> GNSS_SAT_F_QUAL_SHIFT, 7);
    EXPECT_EQ((f & GNSS_SAT_F_HEALTH_MASK) >> GNSS_SAT_F_HEALTH_SHIFT, 1);
    EXPECT_TRUE(f & GNSS_SAT_F_EPH);
    EXPECT_FALSE(f & GNSS_SAT_F_ALM);

    // Out-of-range inputs are masked, never carried into a neighbouring field.
    const uint8_t g = gnssSatFlags(false, 0xFF, 0xFF, false, true);
    EXPECT_FALSE(g & GNSS_SAT_F_USED);
    EXPECT_EQ((g & GNSS_SAT_F_QUAL_MASK) >> GNSS_SAT_F_QUAL_SHIFT, 7);
    EXPECT_EQ((g & GNSS_SAT_F_HEALTH_MASK) >> GNSS_SAT_F_HEALTH_SHIFT, 3);
    EXPECT_FALSE(g & GNSS_SAT_F_EPH);
    EXPECT_TRUE(g & GNSS_SAT_F_ALM);
}

static GNSSSatBlock gnssSatTestBlock(uint8_t sv, uint8_t cno) {
    GNSSSatBlock b{};
    b.gnss_id = 0;
    b.sv_id = sv;
    b.cno_dbhz = cno;
    return b;
}

TEST(RocketComputerTypes, GnssSatSelect_TrackedFirstReceiverOrderWithin) {
    const GNSSSatBlock all[5] = {
        gnssSatTestBlock(1, 40), gnssSatTestBlock(2, 0), gnssSatTestBlock(3, 35),
        gnssSatTestBlock(4, 0),  gnssSatTestBlock(5, 20),
    };
    GNSSSatData out{};
    gnssSatSelect(all, 5, out);
    EXPECT_EQ(out.num_svs, 5);
    EXPECT_EQ(out.num_blocks, 5);
    EXPECT_EQ(out.sat[0].sv_id, 1);
    EXPECT_EQ(out.sat[1].sv_id, 3);
    EXPECT_EQ(out.sat[2].sv_id, 5);
    EXPECT_EQ(out.sat[3].sv_id, 2);
    EXPECT_EQ(out.sat[4].sv_id, 4);
}

TEST(RocketComputerTypes, GnssSatSelect_TruncationDropsOnlySilentEntries) {
    // 48 in the receiver's table: tracked entries scattered among searching ones.
    GNSSSatBlock all[48];
    int tracked = 0;
    for (int i = 0; i < 48; i++) {
        const bool t = (i % 5 == 0) || (i % 7 == 0);
        all[i] = gnssSatTestBlock((uint8_t)(i + 1), t ? 30 : 0);
        tracked += t ? 1 : 0;
    }
    ASSERT_LT(tracked, (int)GNSS_SAT_MAX_BLOCKS);   // the second pass must run

    GNSSSatData out{};
    gnssSatSelect(all, 48, out);
    EXPECT_EQ(out.num_svs, 48);
    EXPECT_EQ(out.num_blocks, GNSS_SAT_MAX_BLOCKS);
    int kept_tracked = 0;
    for (int i = 0; i < out.num_blocks; i++) {
        const bool t = out.sat[i].cno_dbhz > 0;
        kept_tracked += t ? 1 : 0;
        // Every tracked entry precedes every silent one.
        EXPECT_EQ(t, i < tracked) << "block " << i;
    }
    EXPECT_EQ(kept_tracked, tracked);   // nothing with a signal was dropped
}

TEST(RocketComputerTypes, GnssSatSelect_MoreTrackedThanFitKeepsTheFirstN) {
    GNSSSatBlock all[40];
    for (int i = 0; i < 40; i++) all[i] = gnssSatTestBlock((uint8_t)(i + 1), 30);
    GNSSSatData out{};
    gnssSatSelect(all, 40, out);
    EXPECT_EQ(out.num_svs, 40);
    EXPECT_EQ(out.num_blocks, GNSS_SAT_MAX_BLOCKS);
    for (int i = 0; i < GNSS_SAT_MAX_BLOCKS; i++) EXPECT_EQ(out.sat[i].sv_id, i + 1);
}

TEST(RocketComputerTypes, GnssSatSelect_EmptyLeavesHeaderTimesAlone) {
    GNSSSatData out{};
    out.time_us = 7;
    out.itow_ms = 9;
    gnssSatSelect(nullptr, 0, out);
    EXPECT_EQ(out.num_svs, 0);
    EXPECT_EQ(out.num_blocks, 0);
    EXPECT_EQ(out.time_us, 7u);
    EXPECT_EQ(out.itow_ms, 9u);
}


// ==========================================================================
// #1115 — roll-profile acceptance gate and the degree wrap (RollProfileGate.h)
// ==========================================================================
//
// wrap180f() used to be two unbounded while-loops.  It runs on the FC's
// highest-priority ~1 kHz flight task, under a 5 s panic-on-expiry task WDT,
// on a target taken verbatim from an unvalidated BLE waypoint — so the
// TERMINATION tests below are the point of this block, not a formality: every
// one of them hung forever against the old implementation, which meant an
// in-flight reboot loop for the rest of the flight.
//
// gtest has no "this call returned" assertion, so termination is pinned the
// only way it can be: the test calls the function.  A regression does not
// fail these tests, it hangs the suite, and CI kills it.

TEST(RollProfileGate, Wrap180_TerminatesAndBoundsHugeAndNonFinite) {
    // Every value here made ZERO progress in the old loop (ulp > 720 above
    // 2^33 ≈ 8.59e9, so `a -= 360.0f` rounds straight back to `a`), or, for
    // 1e8, took ~278k iterations inside a 1 ms budget.
    const float huge[] = {
        8.59e9f, 1e10f, 1e30f, 3.4e38f,
        -8.59e9f, -1e10f, -1e30f, -3.4e38f,
        1e8f, -1e8f,
    };
    for (float a : huge) {
        const float w = wrap180f(a);
        EXPECT_TRUE(std::isfinite(w)) << a;
        EXPECT_GE(w, -180.0f) << a;
        EXPECT_LE(w,  180.0f) << a;
    }
    // Non-finite → 0 (the safe target / zero rate error), never a hang.
    EXPECT_EQ(wrap180f(std::numeric_limits<float>::infinity()),  0.0f);
    EXPECT_EQ(wrap180f(-std::numeric_limits<float>::infinity()), 0.0f);
    EXPECT_EQ(wrap180f(std::numeric_limits<float>::quiet_NaN()), 0.0f);
}

TEST(RollProfileGate, Wrap180_InRangeIsBitPreserved) {
    // fmodf is exact, so the identity path must not perturb a value that is
    // already in range — including the ±180 endpoints, which the old loops
    // also left alone (they tested strict > / <).  A target that drifted by an
    // ulp per tick would be a silent behaviour change on every flight.
    const float same[] = {0.0f, -0.0f, 1.0f, -1.0f, 179.9f, -179.9f,
                          180.0f, -180.0f, 0.1f, 123.456f, -123.456f};
    for (float a : same) {
        EXPECT_FLOAT_EQ(wrap180f(a), a) << a;
    }
}

TEST(RollProfileGate, Wrap180_WrapsToTheEquivalentAngle) {
    EXPECT_FLOAT_EQ(wrap180f(190.0f),  -170.0f);
    EXPECT_FLOAT_EQ(wrap180f(-190.0f),  170.0f);
    EXPECT_FLOAT_EQ(wrap180f(360.0f),     0.0f);
    EXPECT_FLOAT_EQ(wrap180f(-360.0f),   -0.0f);
    EXPECT_FLOAT_EQ(wrap180f(540.0f),   180.0f);
    EXPECT_FLOAT_EQ(wrap180f(720.0f),     0.0f);
    // The bound of what the gate accepts still wraps to a sane target.
    EXPECT_FLOAT_EQ(wrap180f(-720.0f),   -0.0f);
    // A wrapped value is congruent mod 360 with its input.
    for (float a = -1000.0f; a <= 1000.0f; a += 7.5f) {
        const float w = wrap180f(a);
        EXPECT_NEAR(std::remainder(a - w, 360.0f), 0.0f, 1e-3f) << a;
        EXPECT_GE(w, -180.0f) << a;
        EXPECT_LE(w,  180.0f) << a;
    }
}

// --- rollProfileRc / rollProfileSane ---

static RollProfileData rollProfileOf(
    std::initializer_list<std::pair<float, float>> wps) {
    RollProfileData p{};
    p.num_waypoints = (uint8_t)wps.size();
    uint8_t i = 0;
    for (const auto &w : wps) {
        p.waypoints[i].time_s    = w.first;
        p.waypoints[i].angle_deg = w.second;
        p.waypoints[i].mode      = ROLL_SEG_ANGLE;
        ++i;
    }
    return p;
}

TEST(RollProfileGate, Sane_AcceptsAnOrdinaryProfile) {
    EXPECT_TRUE(rollProfileSane(rollProfileOf({{0.0f, 0.0f},
                                               {1.5f, 90.0f},
                                               {3.0f, -45.0f}})));
    // Equal times are legal: that is how the target steps discontinuously.
    EXPECT_TRUE(rollProfileSane(rollProfileOf({{1.0f, 0.0f}, {1.0f, 90.0f}})));
    // The accepted bounds themselves are accepted (reject is > , not >=).
    EXPECT_TRUE(rollProfileSane(rollProfileOf({{0.0f, ROLL_WP_MAX_ABS_ANGLE_DEG},
                                               {ROLL_WP_MAX_TIME_S,
                                                -ROLL_WP_MAX_ABS_ANGLE_DEG}})));
}

TEST(RollProfileGate, Sane_EmptyProfileIsValidRateOnly) {
    // num_waypoints == 0 is the documented empty profile AND the fail-safe
    // both callers fall back to, so it must never itself be a rejection —
    // otherwise the NVS gate would reject its own replacement.
    RollProfileData p{};
    EXPECT_TRUE(rollProfileSane(p));
    EXPECT_EQ(rollProfileRc(p), ROLL_PROF_OK);
}

TEST(RollProfileGate, Sane_RejectsTheAnglesThatHungTheFlightLoop) {
    const float inf = std::numeric_limits<float>::infinity();
    const float nan = std::numeric_limits<float>::quiet_NaN();
    // The reachable operator typo: ten digits on the numeric keypad.
    EXPECT_EQ(rollProfileRc(rollProfileOf({{0.0f, 9999999999.0f}})),
              ROLL_PROF_REJ_ANGLE);
    // A pasted "1e30" / "inf" — both parse in the iOS field, neither clamps.
    EXPECT_EQ(rollProfileRc(rollProfileOf({{0.0f, 1e30f}})), ROLL_PROF_REJ_ANGLE);
    EXPECT_EQ(rollProfileRc(rollProfileOf({{0.0f, inf}})),   ROLL_PROF_REJ_ANGLE);
    EXPECT_EQ(rollProfileRc(rollProfileOf({{0.0f, -inf}})),  ROLL_PROF_REJ_ANGLE);
    // NaN never hung, but propagated as the commanded roll target through the
    // PID for the whole flight, which is worse than a refusal.
    EXPECT_EQ(rollProfileRc(rollProfileOf({{0.0f, nan}})),   ROLL_PROF_REJ_ANGLE);
    // Just past the bound.
    EXPECT_EQ(rollProfileRc(rollProfileOf({{0.0f, 720.5f}})),  ROLL_PROF_REJ_ANGLE);
    EXPECT_EQ(rollProfileRc(rollProfileOf({{0.0f, -720.5f}})), ROLL_PROF_REJ_ANGLE);
    // A bad angle anywhere in the profile sinks the whole frame, not just
    // that waypoint — a partially-applied profile is a shape nobody drew.
    EXPECT_EQ(rollProfileRc(rollProfileOf({{0.0f, 0.0f},
                                           {1.0f, 45.0f},
                                           {2.0f, inf}})), ROLL_PROF_REJ_ANGLE);
}

TEST(RollProfileGate, Sane_RejectsBadTimes) {
    const float inf = std::numeric_limits<float>::infinity();
    const float nan = std::numeric_limits<float>::quiet_NaN();
    EXPECT_EQ(rollProfileRc(rollProfileOf({{-1.0f, 0.0f}})), ROLL_PROF_REJ_TIME);
    EXPECT_EQ(rollProfileRc(rollProfileOf({{inf, 0.0f}})),   ROLL_PROF_REJ_TIME);
    EXPECT_EQ(rollProfileRc(rollProfileOf({{nan, 0.0f}})),   ROLL_PROF_REJ_TIME);
    // Milliseconds sent as seconds — the unit error the bound exists for.
    EXPECT_EQ(rollProfileRc(rollProfileOf({{2500.0f, 0.0f}})), ROLL_PROF_REJ_TIME);
    EXPECT_EQ(rollProfileRc(rollProfileOf({{ROLL_WP_MAX_TIME_S + 1.0f, 0.0f}})),
              ROLL_PROF_REJ_TIME);
}

TEST(RollProfileGate, Sane_RejectsOutOfOrderTimes) {
    // roll_profile_query() walks waypoints in order and takes the first
    // segment ending ahead of t_flight, so a descending pair silently skips
    // waypoints instead of flying them.
    EXPECT_EQ(rollProfileRc(rollProfileOf({{0.0f, 0.0f},
                                           {3.0f, 45.0f},
                                           {1.0f, 90.0f}})), ROLL_PROF_REJ_ORDER);
}

TEST(RollProfileGate, Sane_RejectsAnImpossibleWaypointCount) {
    RollProfileData p{};
    p.num_waypoints = MAX_ROLL_WAYPOINTS + 1;
    EXPECT_EQ(rollProfileRc(p), ROLL_PROF_REJ_COUNT);
    p.num_waypoints = 255;
    EXPECT_EQ(rollProfileRc(p), ROLL_PROF_REJ_COUNT);
}

TEST(RollProfileGate, Sane_IgnoresTheUnusedWaypointTail) {
    // The wire frame is fixed-size: 8 waypoint slots always ride, and the
    // query never reads past num_waypoints.  A stale float left in the tail by
    // a previous, longer profile must not sink a good short one.
    RollProfileData p = rollProfileOf({{0.0f, 0.0f}, {1.0f, 90.0f}});
    for (uint8_t i = 2; i < MAX_ROLL_WAYPOINTS; ++i) {
        p.waypoints[i].time_s    = std::numeric_limits<float>::quiet_NaN();
        p.waypoints[i].angle_deg = 1e30f;
    }
    EXPECT_TRUE(rollProfileSane(p));
}

TEST(RollProfileGate, RcNames_AreDistinctAndNonEmpty) {
    // The log line names the failing rule; a duplicated or empty tag would
    // make a field report unactionable.
    const RollProfileRc all[] = {ROLL_PROF_OK, ROLL_PROF_REJ_COUNT,
                                 ROLL_PROF_REJ_TIME, ROLL_PROF_REJ_ORDER,
                                 ROLL_PROF_REJ_ANGLE};
    std::set<std::string> seen;
    for (RollProfileRc rc : all) {
        const std::string n = rollProfileRcName(rc);
        EXPECT_FALSE(n.empty());
        EXPECT_TRUE(seen.insert(n).second) << n;
    }
}

// ── #1147 item 5: the in-flight frequency lock has to cover cmd 17 too ──

TEST(LoraHopChangeAllowed, EnableRefusedOnceLockedForFlight) {
    // cmd 10 (retune) and the rendezvous cycle both stop at the flight lock;
    // cmd 17 did not, so a hop-enable moved an AIRBORNE rocket off its
    // operating channel onto a per-packet schedule 1.5 s later.
    EXPECT_FALSE(loraHopChangeAllowed(/*want_disabled=*/false, /*locked=*/true));
    EXPECT_TRUE(loraHopChangeAllowed(/*want_disabled=*/false, /*locked=*/false));
}

TEST(LoraHopChangeAllowed, DisableAllowedEvenLocked) {
    // The same asymmetry as the mute rule, for the same reason.  A disable
    // pins the rocket to the channel it is already transmitting on -- it can
    // never move it somewhere the base station is not listening -- and
    // refusing it would strand a rocket that took off hopping.
    EXPECT_TRUE(loraHopChangeAllowed(/*want_disabled=*/true, /*locked=*/true));
    EXPECT_TRUE(loraHopChangeAllowed(/*want_disabled=*/true, /*locked=*/false));
}

TEST(LoraHopChangeAllowed, OnlyTheEnableUnderLockIsRefused) {
    // Exhaustive over the 2x2: exactly one cell is a refusal.  Stated as a
    // whole table because the failure being fixed was a MISSING cell, not a
    // wrong one.
    int refusals = 0;
    for (int wd = 0; wd < 2; ++wd)
        for (int lk = 0; lk < 2; ++lk)
            if (!loraHopChangeAllowed(wd != 0, lk != 0)) refusals++;
    EXPECT_EQ(refusals, 1);
}

TEST(LoraHopChangeAllowed, AgreesWithTheFreqLockLatchItGuards) {
    // The lock this consults is computeFreqLockForFlight's latch, so walk a
    // realistic flight and confirm the enable is refused exactly across the
    // locked span -- INFLIGHT onwards, until LANDED or READY clears it.
    const RocketState flight[] = {INITIALIZATION, READY, PRELAUNCH, INFLIGHT,
                                  INFLIGHT, LANDED};
    const bool want_enable_allowed[] = {true, true, true, false, false, true};
    bool locked = false;
    for (size_t i = 0; i < sizeof(flight) / sizeof(flight[0]); ++i)
    {
        locked = computeFreqLockForFlight(locked, flight[i]);
        EXPECT_EQ(loraHopChangeAllowed(false, locked), want_enable_allowed[i])
            << "at step " << i << " state " << (unsigned)flight[i];
        // A disable is allowed at every step, locked or not.
        EXPECT_TRUE(loraHopChangeAllowed(true, locked)) << "at step " << i;
    }
}

TEST(LoraHopChangeAllowed, PrelaunchStillAllowsAnEnable) {
    // The lock latches on INFLIGHT, not on PRELAUNCH -- configuring the link
    // mode on the pad is the normal workflow and must keep working.
    bool locked = false;
    locked = computeFreqLockForFlight(locked, PRELAUNCH);
    ASSERT_FALSE(locked);
    EXPECT_TRUE(loraHopChangeAllowed(false, locked));
}

// ── #2014: a channel list the rocket already holds costs no NVS write ──

namespace {
void maskOff(uint8_t* m, std::initializer_list<uint8_t> idx)
{
    for (uint8_t i : idx) loraSkipMaskSet(m, i);
}
}  // namespace

TEST(LoraChannelSetVerdict, TheSameListAgainIsUnchanged) {
    uint8_t cur[LORA_SKIP_MASK_MAX_BYTES] = {0};
    uint8_t now[LORA_SKIP_MASK_MAX_BYTES] = {0};
    maskOff(cur, {3, 17, 40});
    maskOff(now, {3, 17, 40});
    EXPECT_EQ(loraChannelSetVerdict(cur, 69, 250.0f, now, 69, 250.0f, 50),
              LoraChannelSetVerdict::Unchanged);
}

TEST(LoraChannelSetVerdict, ADifferentListIsTaken) {
    uint8_t cur[LORA_SKIP_MASK_MAX_BYTES] = {0};
    uint8_t now[LORA_SKIP_MASK_MAX_BYTES] = {0};
    maskOff(cur, {3, 17});
    maskOff(now, {3, 18});
    EXPECT_EQ(loraChannelSetVerdict(cur, 69, 250.0f, now, 69, 250.0f, 50),
              LoraChannelSetVerdict::Apply);
    // No list held yet (n 0): every list is new, even "all on".
    uint8_t none[LORA_SKIP_MASK_MAX_BYTES] = {0};
    uint8_t all[LORA_SKIP_MASK_MAX_BYTES] = {0};
    EXPECT_EQ(loraChannelSetVerdict(none, 0, 0.0f, all, 69, 250.0f, 50),
              LoraChannelSetVerdict::Apply);
    // Same bits, other bandwidth: another table, so taken.
    EXPECT_EQ(loraChannelSetVerdict(cur, 69, 125.0f, cur, 69, 250.0f, 50),
              LoraChannelSetVerdict::Apply);
}

TEST(LoraChannelSetVerdict, BitsPastTheTableDoNotCount) {
    // A byte's spare high bits after channel n-1 are not channels.
    uint8_t cur[LORA_SKIP_MASK_MAX_BYTES] = {0};
    uint8_t now[LORA_SKIP_MASK_MAX_BYTES] = {0};
    now[(69 >> 3)] |= (uint8_t)(1u << 7);   // bit 71: past channel 68
    EXPECT_EQ(loraChannelSetVerdict(cur, 69, 250.0f, now, 69, 250.0f, 50),
              LoraChannelSetVerdict::Unchanged);
}

TEST(LoraChannelSetVerdict, TooFewChannelsLeftIsRefused) {
    uint8_t cur[LORA_SKIP_MASK_MAX_BYTES] = {0};
    uint8_t now[LORA_SKIP_MASK_MAX_BYTES] = {0};
    for (uint8_t i = 0; i < 20; i++) loraSkipMaskSet(now, i);   // 49 of 69 on
    EXPECT_EQ(loraChannelSetVerdict(cur, 69, 250.0f, now, 69, 250.0f, 50),
              LoraChannelSetVerdict::TooFewChannels);
    // One back on: exactly the minimum, taken.
    uint8_t ok[LORA_SKIP_MASK_MAX_BYTES] = {0};
    for (uint8_t i = 0; i < 19; i++) loraSkipMaskSet(ok, i);    // 50 of 69 on
    EXPECT_EQ(loraChannelSetVerdict(cur, 69, 250.0f, ok, 69, 250.0f, 50),
              LoraChannelSetVerdict::Apply);
}

// ── #2016: the base station sends no link-mode change while one is in flight ──

TEST(LoraHopModeSendAllowed, NeitherChangeGoesOutWhileARocketIsInFlight) {
    // cmd 17 is a broadcast: a disable for a rocket on the pad reached an
    // airborne one too, which takes a disable in any state.
    EXPECT_FALSE(loraHopModeSendAllowed(/*any_rocket_locked_for_flight=*/true));
    EXPECT_TRUE(loraHopModeSendAllowed(/*any_rocket_locked_for_flight=*/false));
}

TEST(LoraHopModeSendAllowed, TheBaseIsNeverLooserThanTheRocket) {
    // Whatever the base station sends, the rocket takes: nothing goes out that
    // an airborne rocket would refuse, so the two ends cannot disagree.
    for (int wd = 0; wd < 2; ++wd)
        for (int lk = 0; lk < 2; ++lk)
            if (loraHopModeSendAllowed(lk != 0))
                EXPECT_TRUE(loraHopChangeAllowed(wd != 0, lk != 0))
                    << "want_disabled=" << wd << " locked=" << lk;
}

// ── #1147 item 4: a name beacon must never look like a telemetry frame ──
//
// The beacon carries no length field, and the base station disambiguates
// beacon from telemetry PURELY by length. SIZE_OF_LORA_SLOW was 22 (v5), and
// the beacon is 3 + strlen(name), so a 19-character rocket name produced
// exactly 22 bytes: the beacon fell through to the telemetry branch, read
// ver_type from unit_name[2], failed the protocol-version check and was logged
// as a firmware mismatch. That rocket never appeared in the BS's list. Since
// v6 (SLOW 23 B, v5's 22 still read) both slow sizes are padded around, since
// v7 (SLOW 24 B) all three, and since v8 (SLOW 27 B) that one too: 25 and 26
// are no frame's length (#2210), so a beacon of either goes out as it is.

TEST(LoraBeaconPadBytes, NineteenCharacterNameIsThePathologicalCase) {
    // 3 + 19 == SIZE_OF_LORA_SLOW_V5: the exact reported collision; 3 + 20 is
    // v6's and 3 + 21 v7's, so all three step past all three.
    ASSERT_EQ(SIZE_OF_LORA_SLOW_V5, 22u);
    ASSERT_EQ(SIZE_OF_LORA_SLOW_V6, 23u);
    ASSERT_EQ(SIZE_OF_LORA_SLOW_V7, 24u);
    ASSERT_EQ(SIZE_OF_LORA_SLOW, 27u);
    EXPECT_EQ(loraBeaconPadBytes(3 + 19), 3u);
    EXPECT_EQ(loraBeaconPadBytes(3 + 20), 2u);
    EXPECT_EQ(loraBeaconPadBytes(3 + 21), 1u);
    for (size_t n = 19; n <= 21; ++n) EXPECT_EQ(3 + n + loraBeaconPadBytes(3 + n), 25u) << n;
    // 25 and 26 are free, and v8's own length steps past itself alone.
    EXPECT_EQ(loraBeaconPadBytes(25), 0u);
    EXPECT_EQ(loraBeaconPadBytes(26), 0u);
    EXPECT_EQ(loraBeaconPadBytes(SIZE_OF_LORA_SLOW), 1u);
}

TEST(LoraBeaconPadBytes, OrdinaryNamesAreNotPadded) {
    // Padding costs a byte of airtime, so it must apply only where needed.
    for (size_t name_len = 1; name_len <= 20; ++name_len) {
        const size_t len = 3 + name_len;
        if (loraIsTelemetryLen(len)) continue;
        EXPECT_EQ(loraBeaconPadBytes(len), 0u) << "padded a safe name_len "
                                               << name_len;
    }
}

TEST(LoraBeaconPadBytes, NoReachableNameLengthCanCollideAfterPadding) {
    // The property that actually matters. unit_name is char[24], so an old
    // NVS value can be up to 23 characters; walk every reachable length.
    for (size_t name_len = 0; name_len <= 23; ++name_len) {
        const size_t len = 3 + name_len + loraBeaconPadBytes(3 + name_len);
        EXPECT_NE(len, SIZE_OF_LORA_FAST) << "name_len " << name_len;
        EXPECT_NE(len, SIZE_OF_LORA_SLOW) << "name_len " << name_len;
        EXPECT_NE(len, SIZE_OF_LORA_SLOW_V7) << "name_len " << name_len;
        EXPECT_NE(len, SIZE_OF_LORA_SLOW_V6) << "name_len " << name_len;
        EXPECT_NE(len, SIZE_OF_LORA_SLOW_V5) << "name_len " << name_len;
    }
}

TEST(LoraBeaconPadBytes, PaddingWouldStepPastTwoAdjacentFrameSizes) {
    // The loop is not decoration: if a future frame size ever landed one byte
    // above another, a flat "+1" would move the collision rather than remove
    // it. Verified by construction against the current sizes -- padding a
    // length that is already SIZE_OF_LORA_FAST must clear BOTH.
    const size_t len = SIZE_OF_LORA_FAST + loraBeaconPadBytes(SIZE_OF_LORA_FAST);
    EXPECT_NE(len, SIZE_OF_LORA_FAST);
    EXPECT_NE(len, SIZE_OF_LORA_SLOW);
    // The three older slow sizes ARE adjacent: a v5-slow-length beacon clears
    // all three, and stops there: v8's length is two further on.
    EXPECT_EQ(SIZE_OF_LORA_SLOW_V5 + loraBeaconPadBytes(SIZE_OF_LORA_SLOW_V5), SIZE_OF_LORA_SLOW_V7 + 1);
    EXPECT_LT(SIZE_OF_LORA_SLOW_V7 + 1, SIZE_OF_LORA_SLOW);
}

TEST(LoraBeaconPadBytes, TheBaseStationStillReadsTheSameName) {
    // The reason NUL is the pad byte. The BS copies rx_len - 3 bytes and
    // NUL-terminates, so an embedded NUL ends the C string one byte early and
    // every base station already in the field displays the unchanged name.
    const char name[] = "RollyPollyTheThird";   // 18 chars
    char nineteen[20];
    snprintf(nineteen, sizeof(nineteen), "%s!", name);   // 19 chars
    ASSERT_EQ(strlen(nineteen), 19u);

    uint8_t beacon[32] = {};
    beacon[0] = LORA_BEACON_SYNC;
    beacon[1] = 0;
    beacon[2] = 7;
    memcpy(&beacon[3], nineteen, 19);
    size_t len = 3 + 19;
    len += loraBeaconPadBytes(len);          // the OC's padding, verbatim
    ASSERT_EQ(len, 25u);

    // The base station's extraction, verbatim.
    char received[24] = {};
    size_t name_len = len - 3;
    if (name_len >= sizeof(received)) name_len = sizeof(received) - 1;
    memcpy(received, &beacon[3], name_len);
    received[name_len] = '\0';

    EXPECT_STREQ(received, nineteen);
}

// ── The name beacon's unit ID (2026-12-24) ──
// Behind the name and a NUL: a tag and the board's four ID bytes, so a base
// station can tell the apps which board a rocket number is. No air-format
// break: a base station from before this reads the name it always read.

namespace {

// How every base station build before this one reads a beacon's name (its
// receive branch, verbatim: rx_len - 3 bytes, cut to 23, a NUL behind them).
std::string nameAsAnOlderBaseStationReadsIt(const uint8_t* beacon, size_t len)
{
    char received[24] = {};
    size_t name_len = len - 3;
    if (name_len >= sizeof(received)) name_len = sizeof(received) - 1;
    memcpy(received, &beacon[3], name_len);
    received[name_len] = '\0';
    return std::string(received);
}

// A beacon as rocket firmware before this built it: the name, then the pad.
size_t olderRocketsBeacon(uint8_t* beacon, size_t cap, const char* name)
{
    beacon[0] = LORA_BEACON_SYNC;
    beacon[1] = 0;
    beacon[2] = 1;
    size_t name_len = strlen(name);
    if (name_len > cap - 3) name_len = cap - 3;
    memcpy(&beacon[3], name, name_len);
    size_t len = 3 + name_len;
    const size_t pad = loraBeaconPadBytes(len);
    for (size_t i = 0; i < pad && len < cap; ++i) beacon[len++] = 0;
    return len;
}

const uint8_t kUid[LORA_BEACON_UID_BYTES] = {0xA1, 0xB2, 0x00, 0xD4};   // a zero byte inside

}  // namespace

TEST(LoraBeaconUid, EveryNameLengthRoundTripsAndFitsTheBuffer) {
    EXPECT_EQ(LORA_BEACON_MAX_LEN, 32u);
    for (size_t n = 0; n <= LORA_BEACON_NAME_MAX; n++)
    {
        const std::string name(n, 'x');
        uint8_t beacon[LORA_BEACON_MAX_LEN] = {};
        const size_t len = loraBeaconBuild(beacon, sizeof(beacon), 42, 7, name.c_str(), kUid);
        ASSERT_GE(len, 3 + n + 2 + LORA_BEACON_UID_BYTES) << n;
        ASSERT_LE(len, sizeof(beacon)) << n;
        // Never a telemetry length (the base station tells them apart by it).
        EXPECT_NE(len, SIZE_OF_LORA_FAST) << n;
        EXPECT_NE(len, SIZE_OF_LORA_SLOW) << n;
        EXPECT_NE(len, SIZE_OF_LORA_SLOW_V7) << n;
        EXPECT_NE(len, SIZE_OF_LORA_SLOW_V6) << n;
        EXPECT_NE(len, SIZE_OF_LORA_SLOW_V5) << n;

        LoraBeaconFields f;
        ASSERT_TRUE(loraBeaconParse(beacon, len, f)) << n;
        EXPECT_EQ(std::string(f.name), name) << n;
        ASSERT_TRUE(f.has_uid) << n;
        EXPECT_EQ(memcmp(f.uid, kUid, sizeof(kUid)), 0) << n;
        EXPECT_EQ(beacon[1], 42u);
        EXPECT_EQ(beacon[2], 7u);
    }
}

TEST(LoraBeaconUid, AnOlderBaseStationReadsTheSameName) {
    // Every name length, with the ID behind it: the name an older base station
    // shows is the name the rocket has.
    for (size_t n = 1; n <= LORA_BEACON_NAME_MAX; n++)
    {
        const std::string name(n, 'x');
        uint8_t beacon[LORA_BEACON_MAX_LEN] = {};
        const size_t len = loraBeaconBuild(beacon, sizeof(beacon), 0, 1, name.c_str(), kUid);
        EXPECT_EQ(nameAsAnOlderBaseStationReadsIt(beacon, len), name) << n;
        // And it takes the beacon branch: not a telemetry frame by its length.
        const uint8_t vt = beacon[offsetof(LoRaFrameHeader, ver_type)];
        EXPECT_FALSE(len >= sizeof(LoRaFrameHeader)
                     && loraTelemetryLenOk(loraFrameVersion(vt), loraFrameType(vt), len)) << n;
    }
}

TEST(LoraBeaconUid, AnOlderRocketsBeaconCarriesNone) {
    // Its pad is at most four NULs, three of them behind the first: never the
    // five bytes an ID takes, whatever the name is.
    for (size_t n = 1; n <= LORA_BEACON_NAME_MAX; n++)
    {
        const std::string name(n, 'U');   // 0x55, the tag's own value, as the name
        uint8_t beacon[LORA_BEACON_MAX_LEN] = {};
        const size_t len = olderRocketsBeacon(beacon, sizeof(beacon), name.c_str());
        LoraBeaconFields f;
        ASSERT_TRUE(loraBeaconParse(beacon, len, f)) << n;
        EXPECT_EQ(std::string(f.name), name) << n;
        EXPECT_FALSE(f.has_uid) << n;
    }
}

TEST(LoraBeaconUid, WithoutAnIdTheBeaconIsTheOldOne) {
    // No ID to send (before the identity load): byte for byte what the rocket
    // sent before, pad included.
    for (size_t n = 0; n <= LORA_BEACON_NAME_MAX; n++)
    {
        const std::string name(n, 'x');
        uint8_t was[LORA_BEACON_MAX_LEN] = {};
        uint8_t now[LORA_BEACON_MAX_LEN] = {};
        const size_t was_len = olderRocketsBeacon(was, sizeof(was), name.c_str());
        const size_t now_len = loraBeaconBuild(now, sizeof(now), 0, 1, name.c_str(), nullptr);
        ASSERT_EQ(now_len, was_len) << n;
        EXPECT_EQ(memcmp(now, was, was_len), 0) << n;
    }
}

TEST(LoraBeaconUid, ThePadGoesBehindTheId) {
    // A 13-character name with its ID is 22 bytes, v5's SLOW length: padded to
    // 25, and the ID is still found, from the name's NUL and not from the end.
    uint8_t beacon[LORA_BEACON_MAX_LEN] = {};
    const size_t len = loraBeaconBuild(beacon, sizeof(beacon), 0, 1, "ThirteenChars", kUid);
    EXPECT_EQ(len, 25u);
    EXPECT_EQ(beacon[3 + 13], 0u);
    EXPECT_EQ(beacon[3 + 13 + 1], LORA_BEACON_UID_TAG);
    for (size_t i = 22; i < 25; ++i) EXPECT_EQ(beacon[i], 0u) << i;
    LoraBeaconFields f;
    ASSERT_TRUE(loraBeaconParse(beacon, len, f));
    EXPECT_STREQ(f.name, "ThirteenChars");
    ASSERT_TRUE(f.has_uid);
    EXPECT_EQ(memcmp(f.uid, kUid, sizeof(kUid)), 0);
}

TEST(LoraBeaconUid, AnEighteenCharacterNameStepsPastTheV8SlowLength) {
    // #2210: with its ID that name is 27 bytes, v8's SLOW length. One NUL
    // behind the ID, and both are read as before.
    uint8_t beacon[LORA_BEACON_MAX_LEN] = {};
    const size_t len = loraBeaconBuild(beacon, sizeof(beacon), 0, 1, "RollyPollyTheThird", kUid);
    ASSERT_EQ(3u + 18 + 2 + LORA_BEACON_UID_BYTES, SIZE_OF_LORA_SLOW);
    EXPECT_EQ(len, SIZE_OF_LORA_SLOW + 1);
    EXPECT_EQ(beacon[len - 1], 0u);
    LoraBeaconFields f;
    ASSERT_TRUE(loraBeaconParse(beacon, len, f));
    EXPECT_STREQ(f.name, "RollyPollyTheThird");
    ASSERT_TRUE(f.has_uid);
    EXPECT_EQ(memcmp(f.uid, kUid, sizeof(kUid)), 0);
}

TEST(LoraBeaconUid, ATruncatedOrOddTailIsNoId) {
    uint8_t beacon[LORA_BEACON_MAX_LEN] = {};
    const size_t len = loraBeaconBuild(beacon, sizeof(beacon), 0, 1, "Atlas", kUid);
    ASSERT_EQ(len, 3u + 5 + 2 + LORA_BEACON_UID_BYTES);
    LoraBeaconFields f;
    // One ID byte short.
    ASSERT_TRUE(loraBeaconParse(beacon, len - 1, f));
    EXPECT_STREQ(f.name, "Atlas");
    EXPECT_FALSE(f.has_uid);
    // Another tag: a later firmware's field this build does not know.
    beacon[3 + 5 + 1] = 0x56;
    ASSERT_TRUE(loraBeaconParse(beacon, len, f));
    EXPECT_STREQ(f.name, "Atlas");
    EXPECT_FALSE(f.has_uid);
    // Not a beacon at all.
    beacon[0] = 0x00;
    EXPECT_FALSE(loraBeaconParse(beacon, len, f));
    EXPECT_FALSE(loraBeaconParse(beacon, 2, f));
}

TEST(LoraBeaconUid, ABufferTooSmallForTheIdKeepsTheName) {
    uint8_t beacon[LORA_BEACON_MAX_LEN] = {};
    const size_t len = loraBeaconBuild(beacon, 3 + 5 + 3, 0, 1, "Atlas", kUid);
    EXPECT_EQ(len, 3u + 5);
    LoraBeaconFields f;
    ASSERT_TRUE(loraBeaconParse(beacon, len, f));
    EXPECT_STREQ(f.name, "Atlas");
    EXPECT_FALSE(f.has_uid);
    EXPECT_EQ(loraBeaconBuild(beacon, 3 + 4, 0, 1, "Atlas", kUid), 0u);   // not even the name
}

TEST(LoraBeaconUid, WhatTheIdCostsOnTheAir) {
    // "TinkerRocket", the name a skipped setup leaves: 15 B -> 21 B, 50 -> 56 ms
    // at SF8/BW250. The longest beacon is 71 ms, which the transmit slot's
    // beacon rule already budgets (test_lora_slot_follow_policy).
    uint8_t beacon[LORA_BEACON_MAX_LEN] = {};
    const size_t len = loraBeaconBuild(beacon, sizeof(beacon), 0, 1, "TinkerRocket", kUid);
    EXPECT_EQ(len, 21u);
    EXPECT_EQ(loraTimeOnAirMs(15, 8, 250.0f, 5, LORA_TELEM_PREAMBLE_SYMS), 50u);
    EXPECT_EQ(loraTimeOnAirMs(21, 8, 250.0f, 5, LORA_TELEM_PREAMBLE_SYMS), 56u);
    EXPECT_EQ(loraTimeOnAirMs(LORA_BEACON_MAX_LEN, 8, 250.0f, 5, LORA_TELEM_PREAMBLE_SYMS), 71u);
}

// ── LoRa v8: which frames the base station reads as telemetry ──
// v8 frames, a v7 rocket's (the SLOW one without its pyro byte and flight ID),
// a v6 rocket's (without its region byte too) and a v5 rocket's (without its
// status byte too); every other combination is a beacon, corrupt, or another
// build.
TEST(LoraTelemetryLenOk, V8V7V6AndV5FramesAndNothingElse) {
    EXPECT_EQ(LORA_PROTO_VERSION, 8u);
    EXPECT_EQ(LORA_PROTO_VERSION_FAST, 7u);
    EXPECT_EQ(LORA_PROTO_VERSION_V7, 7u);
    EXPECT_EQ(LORA_PROTO_VERSION_V6, 6u);
    EXPECT_EQ(LORA_PROTO_VERSION_V5, 5u);
    EXPECT_TRUE(loraTelemetryLenOk(8, LORA_FRAME_SLOW, 27));
    EXPECT_FALSE(loraTelemetryLenOk(8, LORA_FRAME_SLOW, 24));   // v8 always sends the pyro byte
    EXPECT_FALSE(loraTelemetryLenOk(8, LORA_FRAME_SLOW, 25));   // and the flight ID: #2175's 25-byte
    EXPECT_FALSE(loraTelemetryLenOk(8, LORA_FRAME_SLOW, 26));   // v8, bench boards only, is not read
    EXPECT_FALSE(loraTelemetryLenOk(7, LORA_FRAME_SLOW, 27));
    EXPECT_TRUE(loraTelemetryLenOk(7, LORA_FRAME_FAST, 55));
    EXPECT_TRUE(loraTelemetryLenOk(7, LORA_FRAME_SLOW, 24));
    EXPECT_FALSE(loraTelemetryLenOk(7, LORA_FRAME_SLOW, 23));   // v7 always sends the region
    EXPECT_FALSE(loraTelemetryLenOk(6, LORA_FRAME_SLOW, 24));
    EXPECT_TRUE(loraTelemetryLenOk(6, LORA_FRAME_FAST, 55));
    EXPECT_TRUE(loraTelemetryLenOk(6, LORA_FRAME_SLOW, 23));
    EXPECT_TRUE(loraTelemetryLenOk(5, LORA_FRAME_FAST, 55));
    EXPECT_TRUE(loraTelemetryLenOk(5, LORA_FRAME_SLOW, 22));
    EXPECT_FALSE(loraTelemetryLenOk(6, LORA_FRAME_SLOW, 22));   // v6 always sends the byte
    EXPECT_FALSE(loraTelemetryLenOk(5, LORA_FRAME_SLOW, 23));   // v5 never had it
    EXPECT_FALSE(loraTelemetryLenOk(6, LORA_FRAME_SLOW, 55));   // type and length disagree
    EXPECT_FALSE(loraTelemetryLenOk(6, LORA_FRAME_FAST, 23));
    EXPECT_FALSE(loraTelemetryLenOk(4, LORA_FRAME_FAST, 55));   // another build's
    EXPECT_FALSE(loraTelemetryLenOk(9, LORA_FRAME_SLOW, 27));
    EXPECT_FALSE(loraTelemetryLenOk(9, LORA_FRAME_FAST, 55));
    EXPECT_FALSE(loraTelemetryLenOk(6, 2, 23));                 // no such frame type
}

// loraIsTelemetryLen: exactly the lengths some version sends.
TEST(LoraTelemetryLenOk, TheTelemetryLengths) {
    for (size_t len = 0; len <= 80; ++len) {
        bool some_version = false;
        for (uint8_t v = 0; v < 16; ++v)
            for (uint8_t t : {LORA_FRAME_FAST, LORA_FRAME_SLOW})
                some_version = some_version || loraTelemetryLenOk(v, t, len);
        EXPECT_EQ(loraIsTelemetryLen(len), some_version) << len;
    }
    // #2210: by name, since they stopped being one run of lengths.
    for (size_t len = 0; len <= 80; ++len)
        EXPECT_EQ(loraIsTelemetryLen(len), len == 22 || len == 23 || len == 24 || len == 27 || len == 55) << len;
}

TEST(LoraTelemetryLenOk, AnOlderRocketsBeaconIsNotAV8SlowFrame) {
    // A rocket from before #2210 sends an 18-character name with its unit ID
    // as exactly 27 bytes, v8's SLOW length, which it does not pad around. The
    // byte where a frame has its version is the name's third letter there, and
    // none that starts a letter reads as version 8, type SLOW.
    uint8_t beacon[27] = {};
    ASSERT_EQ(sizeof(beacon), SIZE_OF_LORA_SLOW);
    beacon[0] = LORA_BEACON_SYNC;
    beacon[2] = 7;
    memcpy(&beacon[3], "RollyPollyTheThird", 18);
    beacon[3 + 18 + 1] = LORA_BEACON_UID_TAG;
    memcpy(&beacon[3 + 18 + 2], kUid, LORA_BEACON_UID_BYTES);
    for (int c = 0; c < 256; ++c) {
        beacon[5] = (uint8_t)c;
        const uint8_t vt = beacon[offsetof(LoRaFrameHeader, ver_type)];
        const bool telemetry = loraTelemetryLenOk(loraFrameVersion(vt), loraFrameType(vt), sizeof(beacon));
        EXPECT_EQ(telemetry, c == 0x81) << c;   // the second half of a letter like A with an accent
    }
}

TEST(LoraTelemetryLenOk, AV5RocketsLongNameBeaconIsNotTelemetry) {
    // A v5 rocket pads its beacon only around 22 and 55, so a 20-character
    // name sends 23 bytes: v6's SLOW length. Its "ver_type" is unit_name[2].
    uint8_t beacon[32] = {};
    beacon[0] = LORA_BEACON_SYNC;
    beacon[2] = 7;
    memcpy(&beacon[3], "TwentyCharacterNameX", 20);
    const uint8_t vt = beacon[offsetof(LoRaFrameHeader, ver_type)];
    EXPECT_FALSE(loraTelemetryLenOk(loraFrameVersion(vt), loraFrameType(vt), 23));
}

TEST(LoraSlowStatus, TheGnssImuBitsOnly) {
    EXPECT_EQ(LORA_SLOW_GNSS_IMU_MASK, 0x03u);
    EXPECT_EQ(SIZE_OF_LORA_SLOW_V5, offsetof(LoRaSlowData, status));
}

// #1755: bits 2-3 the mounting's pad confirmation, beside the GNSS IMU's and
// without a version change (the frame size was v6's; v7 appended the region).
TEST(LoraSlowStatus, TheMountBitsSitAboveTheGnssImu) {
    EXPECT_EQ(LORA_SLOW_MOUNT_SHIFT, 2u);
    EXPECT_EQ(LORA_SLOW_MOUNT_MASK, 0x0Cu);
    EXPECT_EQ(LORA_SLOW_MOUNT_MASK & LORA_SLOW_GNSS_IMU_MASK, 0u);
    EXPECT_EQ(offsetof(LoRaSlowData, status), 22u);
    EXPECT_EQ(SIZE_OF_LORA_SLOW_V6, 23u);
}

// Bits 4-5 why the navigation filter started without GNSS, above both and, as
// they were, without a version change.
TEST(LoraSlowStatus, TheNoGnssBitsSitAboveTheMount) {
    EXPECT_EQ(LORA_SLOW_NO_GNSS_SHIFT, 4u);
    EXPECT_EQ(LORA_SLOW_NO_GNSS_MASK, 0x30u);
    EXPECT_EQ(LORA_SLOW_NO_GNSS_MASK & (LORA_SLOW_GNSS_IMU_MASK | LORA_SLOW_MOUNT_MASK), 0u);
    EXPECT_LE(FCS_NO_GNSS_WHY_COUNT, 4u);   // every code fits the two bits
}

// v8 (#2157): the pyro byte, behind everything v7 sends.
TEST(LoraSlowPyro, TheByteFollowsV7AndItsBitsDoNotOverlap) {
    EXPECT_EQ(offsetof(LoRaSlowData, pyro), 24u);
    EXPECT_EQ(SIZE_OF_LORA_SLOW_V7, 24u);
    EXPECT_EQ(LORA_PYRO_FIRED_MASK, 0x0Fu);
    EXPECT_EQ(LORA_PYRO_FC_CURRENT, 0x10u);
    EXPECT_EQ(LORA_PYRO_FAULT_TRIP, 0x20u);
}

// v8 (#2210): the flight ID, two bytes behind the pyro byte and the frame's
// last, low byte first as every other field.
TEST(LoraSlowFlightId, TheLastTwoBytes) {
    EXPECT_EQ(offsetof(LoRaSlowData, flight_id), 25u);
    EXPECT_EQ(sizeof(LoRaSlowData::flight_id), 2u);
    EXPECT_EQ(offsetof(LoRaSlowData, flight_id) + sizeof(LoRaSlowData::flight_id), SIZE_OF_LORA_SLOW);
    LoRaSlowData f{};
    f.flight_id = 0x1234;
    uint8_t bytes[sizeof(f)];
    memcpy(bytes, &f, sizeof(f));
    EXPECT_EQ(bytes[25], 0x34u);
    EXPECT_EQ(bytes[26], 0x12u);
}

// Bit 6 that the rocket takes listening turns (LoraHopSchedule.h), the same way.
TEST(LoraSlowStatus, TheListeningBitSitsAboveTheNoGnssBits) {
    EXPECT_EQ(LORA_SLOW_LISTENS_MASK, 0x40u);
    EXPECT_EQ(LORA_SLOW_LISTENS_MASK &
              (LORA_SLOW_GNSS_IMU_MASK | LORA_SLOW_MOUNT_MASK | LORA_SLOW_NO_GNSS_MASK), 0u);
}

// ============================================================================
// GNSS_RTCM_MSG (0x95): raw RTCM3 frames split into I2S-sized parts
// ============================================================================
// The FC sends a frame longer than one payload as consecutive parts and every
// reader joins them, so the chunk size and the part count are wire format.

TEST(GnssRtcmRecord, ChunkIsWhatAPayloadHoldsAfterTheHeader)
{
    EXPECT_EQ(GNSS_RTCM_MAX_CHUNK, MAX_PAYLOAD - 5u);
    EXPECT_EQ(GNSS_RTCM_MAX_CHUNK, 219u);
    EXPECT_EQ(GNSS_RTCM_MAX_FRAME, 1029u);
}

TEST(GnssRtcmRecord, PartsCoverTheFrame)
{
    EXPECT_EQ(gnssRtcmParts(0), 0u);
    EXPECT_EQ(gnssRtcmParts(22 + 6), 1u);       // an empty MSM7 (QZSS, nothing tracked)
    EXPECT_EQ(gnssRtcmParts(219), 1u);
    EXPECT_EQ(gnssRtcmParts(220), 2u);          // 14 satellites of one constellation
    EXPECT_EQ(gnssRtcmParts(GNSS_RTCM_MAX_FRAME), 5u);
}

// ============================================================================
// PAD_CONTEXT_MSG (0x9E): the pad, written once after launch
// ============================================================================
// A header, then one kind's body; the covariance and the pad survey in parts.
// The decoders read these offsets and sizes.

TEST(PadContextRecord, TheKindsAreTheSizesTheDecodersRead)
{
    EXPECT_EQ(sizeof(PadContextHeader), 7u);
    EXPECT_EQ(offsetof(PadContextHeader, kind), 4u);
    EXPECT_EQ(offsetof(PadContextHeader, parts), 6u);
    EXPECT_EQ(sizeof(PadContextCal), 41u);
    EXPECT_EQ(offsetof(PadContextCal, hg_bias_mps2), 6u);
    EXPECT_EQ(offsetof(PadContextCal, mag_offset_lsb), 18u);
    EXPECT_EQ(offsetof(PadContextCal, mag_offset_set), 24u);
    EXPECT_EQ(offsetof(PadContextCal, cal_gravity_mps2), 25u);
    EXPECT_EQ(offsetof(PadContextCal, mmc_offset_counts), 29u);
    EXPECT_EQ(sizeof(PadContextNav), 135u);
    EXPECT_EQ(offsetof(PadContextNav, lla), 4u);
    EXPECT_EQ(offsetof(PadContextNav, quat), 40u);
    EXPECT_EQ(offsetof(PadContextNav, clk_bias_m), 80u);
    EXPECT_EQ(offsetof(PadContextNav, field_ut), 108u);
    EXPECT_EQ(offsetof(PadContextNav, iono), 112u);
    EXPECT_EQ(offsetof(PadContextNav, iono_gps_day), 120u);
    EXPECT_EQ(offsetof(PadContextNav, flags), 123u);
    // #1626 K6: after flags, so a log from before ends there (PCX_NAV_V1_SIZE)
    EXPECT_EQ(offsetof(PadContextNav, state_time_us), PCX_NAV_V1_SIZE);
    EXPECT_EQ(offsetof(PadContextNav, epoch_tow_ms), 128u);
    EXPECT_EQ(offsetof(PadContextNav, epoch_meas), 132u);
    EXPECT_EQ(offsetof(PadContextNav, epoch_fused), 133u);
    EXPECT_EQ(offsetof(PadContextNav, epoch_stage), 134u);
    // the flag is a bit of its own, and the stages in the order the work goes
    for (uint8_t b : {PCN_RUNNING, PCN_CLOCK, PCN_BARO, PCN_IONO, PCN_DECLINATION, PCN_PRIMARY})
        EXPECT_EQ(PCN_MID_EPOCH & b, 0) << int(b);
    EXPECT_EQ(PCE_NONE, 0);
    EXPECT_LT(PCE_CLOCK, PCE_FUSING);
    EXPECT_LT(PCE_FUSING, PCE_CARRIER);
    EXPECT_LT(PCE_CARRIER, PCE_CLOSING);
    EXPECT_EQ(sizeof(PadSurveyEntry), 6u);
    EXPECT_EQ(offsetof(PadContextSurvey, rms_m), 4u);
    EXPECT_EQ(offsetof(PadContextSurvey, n), 12u);
    EXPECT_EQ(offsetof(PadContextSurvey, e), 13u);
}

TEST(PadContextRecord, ThePartsCoverTheCovarianceAndFitAFrame)
{
    EXPECT_EQ(PCX_COV_VALUES, 190);            // 19 error states' upper triangle
    EXPECT_EQ(padContextCovWireSize(PCX_COV_PER_PART), sizeof(PadContextCov));
    EXPECT_EQ(padContextCovWireSize(190 - 3 * 48), 188u);   // the last of four parts: 46 values
    EXPECT_EQ(padContextSurveyWireSize(PCX_SURVEY_PER_PART), sizeof(PadContextSurvey));
    EXPECT_EQ(padContextSurveyWireSize(0), 13u);            // the summary alone
    EXPECT_LE(sizeof(PadContextHeader) + sizeof(PadContextNav), MAX_PAYLOAD);
    EXPECT_LE(sizeof(PadContextHeader) + sizeof(PadContextCov), MAX_PAYLOAD);
    EXPECT_LE(sizeof(PadContextHeader) + sizeof(PadContextSurvey), MAX_PAYLOAD);
    EXPECT_LE(sizeof(PadContextHeader) + PCX_EPH_MAX_FRAME, MAX_PAYLOAD);
}

// #1629: the low-g accelerometer's hand calibration rides the OC<->FC link and
// BLE byte for byte -- tools/accel_cal_six_face.py packs and unpacks these.
TEST(RocketComputerTypes, AccelCalStructsKeepTheirWireSizes) {
    EXPECT_EQ(sizeof(AccelCalApplyData), 12u);
    EXPECT_EQ(sizeof(AccelCalStatusData), 40u);
    EXPECT_EQ(sizeof(PadContextAcc), 13u);
    EXPECT_EQ(offsetof(AccelCalStatusData, offset_mps2), 2u);
    EXPECT_EQ(offsetof(AccelCalStatusData, face_mean_mps2), 14u);
    EXPECT_EQ(offsetof(AccelCalStatusData, face_sd_mps2), 26u);
    EXPECT_EQ(offsetof(AccelCalStatusData, face_n), 38u);
    EXPECT_NE(PCX_ACC, PCX_CAL);
    EXPECT_NE(PCX_ACC, PCX_EPH);
}

// The gnss-sdr-dev board's IMU on its flight board: the FC's relay of the
// board's report (0xD2 on file-ops) and the command payload (BLE 83) -- both
// apps unpack and pack these byte for byte.
TEST(RocketComputerTypes, SdrAlignStructsKeepTheirWireSizes) {
    EXPECT_EQ(sizeof(SdrAlignCmdData), 2u);
    EXPECT_EQ(offsetof(SdrAlignCmdData, id), 1u);
    EXPECT_EQ(sizeof(SdrAlignStatusData), 111u);
    EXPECT_EQ(offsetof(SdrAlignStatusData, flags), 1u);
    EXPECT_EQ(offsetof(SdrAlignStatusData, cal_axes), 7u);
    EXPECT_EQ(offsetof(SdrAlignStatusData, cmd_id), 12u);
    EXPECT_EQ(offsetof(SdrAlignStatusData, fc_cmd_state), 15u);
    EXPECT_EQ(offsetof(SdrAlignStatusData, rests_sent), 18u);
    EXPECT_EQ(offsetof(SdrAlignStatusData, rest_age_ds), 19u);
    EXPECT_EQ(offsetof(SdrAlignStatusData, board_age_ds), 21u);
    EXPECT_EQ(offsetof(SdrAlignStatusData, spread_deg), 23u);
    EXPECT_EQ(offsetof(SdrAlignStatusData, q), 35u);
    EXPECT_EQ(offsetof(SdrAlignStatusData, scale), 51u);
    EXPECT_EQ(offsetof(SdrAlignStatusData, bias_mps2), 63u);
    EXPECT_EQ(offsetof(SdrAlignStatusData, pose_dir), 75u);
    EXPECT_EQ(offsetof(SdrAlignStatusData, pose_pairs), 99u);
    EXPECT_EQ(offsetof(SdrAlignStatusData, moved_deg), 107u);
    EXPECT_LE(sizeof(SdrAlignStatusData), MAX_PAYLOAD);
}

// The high-g's six-face alignment: its apply payload (BLE 80), the high-g
// part an FC sends after AccelCalStatusData, and its pad-context record --
// the apps and tools/accel_cal_six_face.py pack and unpack these byte for byte.
TEST(RocketComputerTypes, HighGCalStructsKeepTheirWireSizes) {
    EXPECT_EQ(sizeof(HighGCalApplyData), 49u);
    EXPECT_EQ(offsetof(HighGCalApplyData, matrix), 1u);
    EXPECT_EQ(offsetof(HighGCalApplyData, bias_mps2), 37u);
    EXPECT_EQ(sizeof(AccelCalHighGStatus), 74u);
    EXPECT_EQ(offsetof(AccelCalHighGStatus, face_hg_sd_mps2), 12u);
    EXPECT_EQ(offsetof(AccelCalHighGStatus, hg_flags), 24u);
    EXPECT_EQ(offsetof(AccelCalHighGStatus, hg_bias_src), 25u);
    EXPECT_EQ(offsetof(AccelCalHighGStatus, hg_matrix), 26u);
    EXPECT_EQ(offsetof(AccelCalHighGStatus, hg_bias_mps2), 62u);
    // the low-g's 40 bytes first, unchanged, so an older app or out computer
    // reads (or relays) them as before
    EXPECT_EQ(sizeof(AccelCalStatusFrame), 114u);
    EXPECT_EQ(offsetof(AccelCalStatusFrame, lg), 0u);
    EXPECT_EQ(offsetof(AccelCalStatusFrame, hg), sizeof(AccelCalStatusData));
    EXPECT_LE(sizeof(AccelCalStatusFrame), MAX_PAYLOAD);
    EXPECT_EQ(sizeof(PadContextHg), 37u);
    EXPECT_LE(sizeof(PadContextHeader) + sizeof(PadContextHg), MAX_PAYLOAD);
    EXPECT_NE(PCX_HG, PCX_ACC);
    EXPECT_NE(PCX_HG, PCX_EPH);
    // the GNSS antenna's offset beside them (BLE cmd 81): the setting, the
    // filter's frame, whether the filter used it, and the one it flew with
    EXPECT_EQ(sizeof(PadContextAnt), 33u);
    EXPECT_EQ(offsetof(PadContextAnt, board_mm), 1u);
    EXPECT_EQ(offsetof(PadContextAnt, body_m), 7u);
    EXPECT_EQ(offsetof(PadContextAnt, used), 19u);
    EXPECT_EQ(offsetof(PadContextAnt, applied_known), 20u);
    EXPECT_EQ(offsetof(PadContextAnt, applied_body_m), 21u);
    EXPECT_LE(sizeof(PadContextHeader) + sizeof(PadContextAnt), MAX_PAYLOAD);
    EXPECT_NE(PCX_ANT, PCX_HG);
    EXPECT_NE(PCX_ANT, PCX_EPH);
    // the clock line in force at launch (#1626 T9): GNSS_CLOCK_MSG's record as it is
    EXPECT_EQ(PCX_CLOCK, 9u);
    for (uint8_t k : {PCX_CAL, PCX_NAV, PCX_COV, PCX_SURVEY, PCX_EPH, PCX_ACC, PCX_HG, PCX_ANT})
        EXPECT_NE(PCX_CLOCK, k);
    EXPECT_LE(sizeof(PadContextHeader) + sizeof(GnssClockData), MAX_PAYLOAD);
    // the OC stages config payloads behind its status frame in one 96-byte read
    EXPECT_LE(sizeof(HighGCalApplyData), 76u);
}

// v4: why the GNSS IMU dot is not green, read only from a frame long enough to
// carry it (an FC image from before v4 says nothing: 0).
TEST(RocketComputerTypes, FcStatusGnssImuWhy)
{
    FcStatusData fcs{};
    fcs.flags = fcStatusWithGnssImu(0, SH_BAD);
    fcs.gnss_imu_why = FCS_GNSS_IMU_WHY_IMU_OFF;
    uint8_t buf[sizeof(FcStatusData)];
    memcpy(buf, &fcs, sizeof(buf));
    EXPECT_EQ(fcStatusGnssImu(buf, sizeof(buf)), SH_BAD);
    EXPECT_EQ(fcStatusGnssImuWhy(buf, sizeof(buf)), FCS_GNSS_IMU_WHY_IMU_OFF);
    EXPECT_EQ(fcStatusGnssImuWhy(buf, FC_STATUS_V3_SIZE), 0u);
    EXPECT_EQ(fcStatusGnssImuWhy(buf, FC_STATUS_V1_SIZE), 0u);
    EXPECT_EQ(fcStatusGnssImuWhy(nullptr, sizeof(buf)), 0u);
    EXPECT_EQ(fcStatusGnssImu(buf, FC_STATUS_V3_SIZE), SH_BAD);   // the colour from any version
    EXPECT_LE(FCS_GNSS_IMU_WHY_COUNT, 64u);   // the codes stay small (the apps' tables)
    // The numbers are the wire's ("gw"): both apps' tables and the log parser key on them, so a
    // code is only ever appended, never inserted or renumbered
    EXPECT_EQ(FCS_GNSS_IMU_WHY_NONE, 0u);
    EXPECT_EQ(FCS_GNSS_IMU_WHY_NO_WORD, 1u);
    EXPECT_EQ(FCS_GNSS_IMU_WHY_STARTING, 2u);
    EXPECT_EQ(FCS_GNSS_IMU_WHY_NO_FIX, 3u);
    EXPECT_EQ(FCS_GNSS_IMU_WHY_SETTLING, 4u);
    EXPECT_EQ(FCS_GNSS_IMU_WHY_NO_MOUNT, 5u);
    EXPECT_EQ(FCS_GNSS_IMU_WHY_NO_ATT, 6u);
    EXPECT_EQ(FCS_GNSS_IMU_WHY_MATCHING, 7u);
    EXPECT_EQ(FCS_GNSS_IMU_WHY_DISAGREE, 8u);
    EXPECT_EQ(FCS_GNSS_IMU_WHY_IMU_OFF, 9u);
    EXPECT_EQ(FCS_GNSS_IMU_WHY_WATCH_ONLY, 10u);
    EXPECT_EQ(FCS_GNSS_IMU_WHY_PAD_CHECK, 11u);
    EXPECT_EQ(FCS_GNSS_IMU_WHY_DROPPED, 12u);
    EXPECT_EQ(FCS_GNSS_IMU_WHY_COUNT, 13u);
}

// v7: why the navigation filter started without GNSS, read only from a frame
// long enough to carry it (an FC image from before v7 says nothing: 0) and only
// as a code the two bits onward can hold.
TEST(RocketComputerTypes, FcStatusNoGnssWhy)
{
    for (uint8_t why : {uint8_t{FCS_NO_GNSS_WHY_NONE}, uint8_t{FCS_NO_GNSS_WHY_NO_ANSWER},
                        uint8_t{FCS_NO_GNSS_WHY_NO_FIX}, uint8_t{FCS_NO_GNSS_WHY_LEFT_OUT}})
    {
        FcStatusData fcs{};
        fcs.baro_chip_id = 0x50;
        fcs.no_gnss_why  = why;
        uint8_t buf[sizeof(FcStatusData)];
        memcpy(buf, &fcs, sizeof(buf));
        EXPECT_EQ(buf[FC_STATUS_V6_SIZE], why);              // v7 is v6 and this byte
        EXPECT_EQ(fcStatusNoGnssWhy(buf, sizeof(buf)), why);
        // an older image's frame, none
        for (size_t len : {FC_STATUS_V6_SIZE, FC_STATUS_V5_SIZE, FC_STATUS_V4_SIZE, FC_STATUS_V3_SIZE,
                           FC_STATUS_V2_SIZE, FC_STATUS_V1_SIZE, size_t{0}})
            EXPECT_EQ(fcStatusNoGnssWhy(buf, len), FCS_NO_GNSS_WHY_NONE) << len;
        EXPECT_EQ(fcStatusNoGnssWhy(nullptr, sizeof(buf)), FCS_NO_GNSS_WHY_NONE);
        // a later version that appends still reads here
        uint8_t longer[sizeof(FcStatusData) + 4] = {};
        memcpy(longer, buf, sizeof(buf));
        EXPECT_EQ(fcStatusNoGnssWhy(longer, sizeof(longer)), why);
    }
    // a code from a newer FC that the two bits onward cannot hold says nothing,
    // rather than wrap into another reason
    for (uint8_t why : {uint8_t{FCS_NO_GNSS_WHY_COUNT}, uint8_t{5}, uint8_t{0xFF}})
    {
        FcStatusData fcs{};
        fcs.no_gnss_why = why;
        uint8_t buf[sizeof(FcStatusData)];
        memcpy(buf, &fcs, sizeof(buf));
        EXPECT_EQ(fcStatusNoGnssWhy(buf, sizeof(buf)), FCS_NO_GNSS_WHY_NONE) << int(why);
    }
    // The numbers are the wire's (LoRa status bits 4-5, Bluetooth "fs" bits
    // 11-12): both apps and the log readers key on them, so they never change.
    EXPECT_EQ(FCS_NO_GNSS_WHY_NONE, 0u);
    EXPECT_EQ(FCS_NO_GNSS_WHY_NO_ANSWER, 1u);
    EXPECT_EQ(FCS_NO_GNSS_WHY_NO_FIX, 2u);
    EXPECT_EQ(FCS_NO_GNSS_WHY_LEFT_OUT, 3u);
    EXPECT_EQ(FCS_NO_GNSS_WHY_COUNT, 4u);
}

// v5: what the receiver tracks, fix or no fix, read only from a frame long
// enough to carry it (an FC image from before v5 says nothing: unknown), and
// never from a count of 255 (a receiver whose driver gives none).
TEST(RocketComputerTypes, FcStatusGnssTrack)
{
    FcStatusData fcs{};
    fcs.gnss_imu_why = FCS_GNSS_IMU_WHY_NO_FIX;
    fcs.gnss_tracked = 7;      // the PX100 of 2026-12-12, 73 s after its start: seven satellites,
    fcs.gnss_cn0_max = 42;     // the strongest at 42 dB-Hz, none in a fix yet
    uint8_t buf[sizeof(FcStatusData)];
    memcpy(buf, &fcs, sizeof(buf));
    const uint16_t w = fcStatusGnssTrack(buf, sizeof(buf));
    EXPECT_TRUE(gnssTrackKnown(w));
    EXPECT_EQ(gnssTrackSats(w), 7u);
    EXPECT_EQ(gnssTrackCn0(w), 42u);
    EXPECT_EQ(w, 7u | (42u << 8));                       // the apps' "gt": the count low, the signal high
    // the two bytes on the wire are that word, little-endian
    EXPECT_EQ(buf[FC_STATUS_V4_SIZE], 7u);
    EXPECT_EQ(buf[FC_STATUS_V4_SIZE + 1], 42u);
    // an older image's frame, a cut one, none
    EXPECT_EQ(fcStatusGnssTrack(buf, FC_STATUS_V4_SIZE), GNSS_TRACK_UNKNOWN);
    EXPECT_EQ(fcStatusGnssTrack(buf, FC_STATUS_V5_SIZE - 1), GNSS_TRACK_UNKNOWN);
    EXPECT_EQ(fcStatusGnssTrack(buf, FC_STATUS_V1_SIZE), GNSS_TRACK_UNKNOWN);
    EXPECT_EQ(fcStatusGnssTrack(nullptr, sizeof(buf)), GNSS_TRACK_UNKNOWN);
    // a later version that appends still reads here
    uint8_t longer[sizeof(FcStatusData) + 4] = {};
    memcpy(longer, buf, sizeof(buf));
    EXPECT_EQ(fcStatusGnssTrack(longer, sizeof(longer)), w);
    // v4's reason is still where it was
    EXPECT_EQ(fcStatusGnssImuWhy(buf, sizeof(buf)), FCS_GNSS_IMU_WHY_NO_FIX);

    // the flight computer writes the unknown word's two bytes: no count
    fcs.gnss_tracked = gnssTrackSats(GNSS_TRACK_UNKNOWN);
    fcs.gnss_cn0_max = gnssTrackCn0(GNSS_TRACK_UNKNOWN);
    memcpy(buf, &fcs, sizeof(buf));
    EXPECT_EQ(buf[FC_STATUS_V4_SIZE], 0xFFu);
    EXPECT_EQ(fcStatusGnssTrack(buf, sizeof(buf)), GNSS_TRACK_UNKNOWN);
    // a count of 255 is unknown whatever the signal byte holds
    fcs.gnss_cn0_max = 40;
    memcpy(buf, &fcs, sizeof(buf));
    EXPECT_EQ(fcStatusGnssTrack(buf, sizeof(buf)), GNSS_TRACK_UNKNOWN);

    // tracking nothing is a count, not unknown: the receiver hears no satellite
    fcs.gnss_tracked = 0;
    fcs.gnss_cn0_max = 0;
    memcpy(buf, &fcs, sizeof(buf));
    EXPECT_EQ(fcStatusGnssTrack(buf, sizeof(buf)), 0u);
    EXPECT_TRUE(gnssTrackKnown(fcStatusGnssTrack(buf, sizeof(buf))));
}
