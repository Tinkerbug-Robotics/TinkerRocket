#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
plot_flight_data_mini.py

Parses binary log files from the TinkerRocket Mini (OutComputer) flight computer
and generates flight data plots.

Sensors: ISM6HG256 (low-g + high-g accel + gyro), BMP585 (baro),
         MMC5983MA / IIS2MDC / QMC5883P (magnetometer: old PCB / new PCB /
         rocket-computer-mini — the latter two share the IIS2MDC-named
         stream, scale auto-selected per log), GNSS, Power ADC

Frame format: [0xAA][0x55][0xAA][0x55] + type(1) + length(1) + payload(N) + CRC16(2)
CRC-16: poly=0x8001, init=0x0000, no reflection, big-endian CRC bytes
CRC computed over [type, length, payload]

Data types defined in tinkerrocket-idf/components/TR_RocketComputerTypes/RocketComputerTypes.h

Usage:
    1. Set BINARY_FILE, OUTPUT_DIR, SHOW_PLOTS, and PLOTS near the bottom
    2. Run:  python plot_flight_data_mini.py
"""

import sys
import struct
import zlib
import binascii
import os
import math
import numpy as np
import matplotlib.pyplot as plt

# ---------- User settings ----------
DOT_SIZE = 18
FIGURE_DPI = 150
# ------------------------------------

# ---------- Sensor conversion constants ----------
# ISM6HG256: configurable full-scale.  Defaults match FlightComputer config.h
# Sensitivity: accel = raw * (full_scale / 32768).  Gyro is DIFFERENT — ST uses
# a fixed per-FS sensitivity (140 mdps/LSB @ ±4000, = FS*0.035), NOT FS/32768 (#369).
G_MS2 = 9.80665

# Default full-scale settings (updated from OUT_STATUS_QUERY if present)
ISM6_LOW_G_FS_G   = 16     # ±16 g
ISM6_HIGH_G_FS_G  = 256    # ±256 g
ISM6_GYRO_FS_DPS  = 4000   # ±4000 dps
ISM6_ROT_Z_DEG    = -45.0  # sensor → board frame rotation about +Z

# #1190 shock-gate thresholds, mirroring the firmware exactly
# (imu_drain_window.h gyroFsFractionLsb / accelFsFractionLsb, with
# config::EKF_SHOCK_GYRO_RAIL_FRAC = EKF_SHOCK_ACCEL_RAIL_FRAC = 0.95).
#
# The gyro does NOT map its full scale onto the int16 span — a fixed
# 0.035 mdps/LSB per dps of FS (#369) — so the SPECIFIED ±4000 dps range is
# ±28571 LSB, and the int16 word keeps going to ±32767 (114.7% of it).
#
# So a saturation test keyed on 32767 never fires: the 2026-08-29 bursts logged
# 32086 and 31480 LSB on a single sensor axis (verified on the raw frames with
# no scaling or rotation applied). Those counts are ABOVE the specified range,
# where the part's accuracy is unspecified — which is the point. The gate trips
# just BELOW the spec limit, at 0.95 of it, because a reading out there is not
# a rate, it is a sensor that has stopped measuring.
#
# The accelerometers DO map FS onto the span, so their fraction is of 32768.
EKF_SHOCK_RAIL_FRAC   = 0.95
ISM6_GYRO_RAIL_LSB    = int(EKF_SHOCK_RAIL_FRAC * (1.0 / 0.035e-3))   # 27142
ISM6_ACCEL_RAIL_LSB   = int(EKF_SHOCK_RAIL_FRAC * 32768.0)            # 31129

# #1191: the flight loop's low-g -> high-g switch, mirroring imu_drain_window.h
# nearRailLsb(fs, 0.5): the configured full scale less 0.5 g, in LSB (31744 =
# 15.5 g at ±16 g), tested per SENSOR axis on the raw counts with a strict ">"
# (anyAbove).  Like the shock-gate flags it can only be judged here: the chip
# sits at 45 deg to the thrust axis, so a body-frame component reaches sqrt(2)x
# a sensor axis without anything railing, while one railed axis reads 0.71x on
# two body axes.  Not a fraction of the word: on 2026-06-24 (54 mm RP) a shock
# read 15.66 g (97.9% of FS) on low-g sensor Y while high-g read 28.75 g.
ISM6_LOW_G_RAIL_MARGIN_G = 0.5

MMC_ROT_Z_DEG     = 180.0  # sensor → board frame rotation about +Z (old-PCB MMC5983MA)
IIS2MDC_ROT_Z_DEG = 90.0   # sensor → board frame rotation about +Z (new-PCB IIS2MDC, #204)

def ism6_scales(low_g_fs=ISM6_LOW_G_FS_G, high_g_fs=ISM6_HIGH_G_FS_G,
                gyro_fs=ISM6_GYRO_FS_DPS):
    """Compute m/s² per LSB and dps per LSB for ISM6HG256."""
    denom = 32768.0
    acc_low  = (low_g_fs  * 1000.0 / denom) * 1e-3 * G_MS2
    acc_high = (high_g_fs * 1000.0 / denom) * 1e-3 * G_MS2
    gyro     = (gyro_fs   * 0.035) * 1e-3  # #369: FS*0.035 mdps/LSB, NOT FS/32768
    return acc_low, acc_high, gyro


def low_g_near_rail_lsb(low_g_fs_g):
    """The low-g near-rail bar in raw LSB for a configured full scale in g."""
    fs = float(low_g_fs_g or ISM6_LOW_G_FS_G)
    return int(((fs - ISM6_LOW_G_RAIL_MARGIN_G) / fs) * 32768.0)

# MMC5983MA: 18-bit centered, Gauss = centered * (8 / 131072), uT = Gauss * 100
MMC_UT_PER_COUNT = (8.0 * 100.0) / 131072.0  # ≈ 0.006104

# I2C-mag stream (log type IIS2MDC): signed 16-bit raw counts whose scale
# depends on which board wrote the log.  OUT_STATUS_QUERY v6+ stamps the
# chip (mag_type below) and the scale is auto-selected from it; logs older
# than v6 carry no field and are assumed to be the big board's IIS2MDC.
#   Big board V8 (IIS2MDC):                0.15 µT/LSB (ST datasheet 9.13)
#   rocket-computer-mini (QMC5883P, #797): 100/3750 µT/LSB (±8 G, QST Table 2)
# QMC5883P logs from before the driver released its soft reset (#1590 scale)
# were counted at ±30 G, 1000 LSB/G: read here, their |B| is 3.75x small and
# their directions are right.  Nothing in the log marks them; none is a flight.
IIS2MDC_UT_PER_LSB  = 0.15
QMC5883P_UT_PER_LSB = 100.0 / 3750.0

# OutStatusQueryData.mag_type values (MAG_TYPE_* in RocketComputerTypes.h).
# An unknown value falls back to the IIS2MDC scale — same as a pre-v6 log.
MAG_TYPE_NAMES = {0: "IIS2MDC", 1: "QMC5883P"}
MAG_UT_PER_LSB_BY_TYPE = {0: IIS2MDC_UT_PER_LSB, 1: QMC5883P_UT_PER_LSB}


def mag_type_chip_signs(mag_type):
    """Per-axis signs that carry the I2C-mag chip's own axes into its
    normalized frame — right-handed, Z out of the top — before the Z
    rotation (magTypeChipSign in RocketComputerTypes.h).
      IIS2MDC  (-1, +1, +1): ST's axes are left-handed; without this every
               IIS2MDC board vector has board y reversed (#1589).
      QMC5883P (+1, -1, -1): as TR_QMC5883P configures it, Z points into the
               board; without this a flat Beetle reads the field pointing
               up (#1590).
    Logs hold raw chip counts, so this applies to every log, whichever
    firmware wrote it.  None (a pre-v6 log) and unknown values are the
    IIS2MDC, as for the scale.
    """
    return (1.0, -1.0, -1.0) if mag_type == 1 else (-1.0, 1.0, 1.0)


# The QMC5883P rotation the Beetle (and the single-MCU mini on the same
# board) stamped before #1590: the V8/V9 IIS2MDC's +90, shared through one
# config constant.  No QMC5883P board sits at +90 in the normalized frame
# (Beetle -90, V10 180), so a QMC log stamped +90 is a pre-fix Beetle log and
# is read at the Beetle's true -90.
QMC5883P_PRE_1590_STAMP_DEG = 90.0
QMC5883P_BEETLE_ROT_Z_DEG = -90.0


def mag_rot_z_deg(config):
    """The I2C-mag sensor→board rotation to apply to this log's counts."""
    rot = config["iis2mdc_rot_z_deg"]
    if config.get("mag_type") == 1 and abs(rot - QMC5883P_PRE_1590_STAMP_DEG) < 1e-6:
        return QMC5883P_BEETLE_ROT_Z_DEG
    return rot

# BMP585: temp in Q16 (degC * 65536), pressure in Q6 (Pa * 64)
# ------------------------------------

# ---------- Message type IDs (Mini) ----------
MSG_OUT_STATUS_QUERY  = 0xA0
MSG_GNSS              = 0xA1
MSG_GNSS_SAT          = 0x90  # GNSSSatData: per-satellite C/N0 at every GNSS epoch,
                              # variable length 10 + 6*n (first code of the 0x90 block)
MSG_GNSS_RTCM         = 0x95  # GnssRtcmHeader + one of the receiver's own frames, verbatim (or one
                              # part of it): RTCM3 (LC86G) or an SBF block (mosaic-G5);
                              # variable length 5 + up to 219
MSG_RAW_GNSS_EKF      = 0x96  # RawGnssEkfData: the raw-GNSS shadow filter, 10 Hz (#1600)
MSG_PAD_CAL_STATUS    = 0x99  # PadCalStatusData: the pad calibration's progress, 1 Hz on the ground (#1600 phase 5)
MSG_GNSS_CHECK        = 0x9A  # GnssCheckData: each receiver fix against the IMU, 10 Hz (#1508)
MSG_RAW_GNSS_ATT      = 0x9B  # RawGnssAttData: the raw-GNSS filter's attitude 1-sigma and IMU biases, 10 Hz
MSG_IMU_TEMP          = 0x9C  # Ism6TempData: the IMU's die temperature, 1 Hz
MSG_GNSS_CLOCK        = 0x9D  # GnssClockData: the GPS-to-MCU clock line each time it moves, ~1 Hz
MSG_PAD_CONTEXT       = 0x9E  # PadContextHeader + its kind's body: what a replay needs from the pad,
                              # once after launch; variable length 7 + up to 196
MSG_HEADING_FIT       = 0x9F  # HeadingFitData: the heading from thrust, each fit, ~1 Hz in flight
MSG_ISM6HG256         = 0xA2
MSG_BMP585            = 0xA3
MSG_MMC5983MA         = 0xA4
MSG_FC_STATUS         = 0x92  # FcStatusData: the FC's own camera truth, 5 Hz (#1154 item 4)
# FcStatusData v2 (#1409): scap_mv carries V_SCAP when FCS_SCAP_SENSE is set
# (the V10/V11 flight computer reads the hold-up cap); 0xFFFF = no reading.
FCS_SCAP_SENSE        = 0x04
FCS_SCAP_NO_READING   = 0xFFFF
# Bits 3-4: the gnss-sdr-dev board's IMU aiding, a SensorHealthState
# (0 no board on J1 or an image from before it, 1 fully aiding, 2 not yet or
# not fully aiding: the vertical only, 3 will not aid: off, watched only,
# refused or dropped), in every version's frames alike.
FCS_GNSS_IMU_SHIFT    = 3
FCS_GNSS_IMU_MASK     = 0x18
# Bits 5-6 (#1755): on AUTO mounting, whether a still pad window confirmed the
# frame lately, a SensorHealthState (0 a manual code, off the pad, or an image
# from before it; 1 a window in the last 30 s; 2 none).
FCS_MOUNT_SHIFT       = 5
FCS_MOUNT_MASK        = 0x60
# Bit 7: the attitude sent to the gnss-sdr-dev board is withheld, the raw-GNSS
# filter's heading unset (no magnetometer heading since it started, none
# handed over): the board aids the vertical only until its own heading fit.
FCS_SDR_ATT_WITHHELD  = 0x80
MSG_NON_SENSOR        = 0xA5
MSG_POWER             = 0xA6
MSG_START_LOGGING     = 0xA7
MSG_END_FLIGHT        = 0xA8
MSG_IIS2MDC           = 0xD1  # new-PCB IIS2MDC magnetometer raw frame
MSG_SNAPSHOT          = 0xD2  # FlightSnapshotData: FC crash-recovery state, 10 Hz during INFLIGHT
MSG_LOG_BUFFER_STATS  = 0xE2  # OC self-emitted ring-buffer snapshot (~1 Hz)
MSG_LORA              = 0xF1
MSG_LORA_UPLINK       = 0xF9  # OC-self-emitted uplink RSSI/SNR record
MSG_PYRO_FAULT_TRIP   = 0x94  # OC-self-emitted pyro fault-current trip, two per trip (#1553)
MSG_OC_IDENTITY       = 0x87  # OC-self-emitted identity of the computer that wrote the log (#1658)
MSG_SUPPLY_STATUS     = 0x70  # OC-self-emitted supply lines + hold-up cap, 1 Hz and on a change (#1409)
MSG_PYRO_ASCENT_TRACE    = 0x71  # PyroAscentTraceData: the ascent channels' record, 10 Hz launch to apogee + each phase change
MSG_PYRO_ASCENT_SETTINGS = 0x72  # PyroAscentSettingsData: what the ascent channels fly with, at launch
MSG_RAW_NAV_STATUS    = 0x75  # RawNavStatusData: how GNSS feeds the raw-GNSS filter, 1 Hz on the ground
MSG_FIN_STATUS        = 0x76  # FinStatusData: final per-fin command/pulse + saturation, 5 Hz in flight
MSG_FLIGHT_STABILIZATION_ID       = 0x77  # FlightStabilizationIdData: high-rate system-ID state/commands, 500 Hz for IMU <= 3840
MSG_GNSS_SAT_L5       = 0x74  # GNSSSatData again: a raw receiver's L5 band (its 0x90 holds the L1 band's),
                              # 1 Hz on the ground only; variable length 10 + 6*n
MSG_FLIGHT_STABILIZATION_TELEM    = 0xCA  # FlightStabilizationTelemData, ~10 Hz during guided coast
MSG_FLIGHT_SETTINGS   = 0xE1  # FlightSettingsData, once at PRELAUNCH->INFLIGHT
MSG_CONFIG_REPORT     = 0xFB  # ConfigReportData, logged once at launch (flight snapshot)

# FlightSettingsData v7 gnss_otp_state (#837 item 6) — whether the GNSS
# receiver was running the high-performance clock on this flight.  Before
# v7 the FC determined this at every boot and logged it only to serial, so
# no flight record could say which modules were programmed — which is
# exactly why "what does the OTP clock buy" was unanswerable from data.
GNSS_OTP_STATES = {
    0: "UNKNOWN",      # not evaluated, or a pre-v7 log
    1: "NOT_M10",      # not an M10 — never eligible
    2: "VERIFIED",     # high clock was already programmed
    3: "PARTIAL",      # something in OTP, but not our config
    4: "BLANK",        # unprogrammed, left that way
    5: "BLOCKLISTED",  # BLANK but on kOtpNeverProgram
    6: "PROGRAMMED",   # written THIS boot and verified
    7: "WRITE_FAILED", # written this boot, verify still failed
    8: "READ_FAILED",  # #1136: the poll failed — contents UNKNOWN, not blank
}

MSG_NAMES = {
    MSG_OUT_STATUS_QUERY: "OUT_STATUS_QUERY",
    MSG_GNSS:             "GNSS",
    MSG_GNSS_SAT:         "GNSS_SAT",
    MSG_GNSS_SAT_L5:      "GNSS_SAT_L5",
    MSG_RAW_NAV_STATUS:   "RawNavStatus",
    MSG_FIN_STATUS:       "FinStatus",
    MSG_FLIGHT_STABILIZATION_ID:      "FlightStabilizationID",
    MSG_GNSS_RTCM:        "GNSS_RTCM",
    MSG_RAW_GNSS_EKF:     "RawGnssEkf",
    MSG_PAD_CAL_STATUS:   "PadCalStatus",
    MSG_GNSS_CHECK:       "GnssCheck",
    MSG_RAW_GNSS_ATT:     "RawGnssAtt",
    MSG_IMU_TEMP:         "ImuTemp",
    MSG_GNSS_CLOCK:       "GnssClock",
    MSG_PAD_CONTEXT:      "PadContext",
    MSG_HEADING_FIT:      "HeadingFit",
    MSG_PYRO_ASCENT_TRACE:    "PyroAscentTrace",
    MSG_PYRO_ASCENT_SETTINGS: "PyroAscentSettings",
    MSG_ISM6HG256:        "ISM6HG256",
    MSG_BMP585:           "BMP585",
    MSG_MMC5983MA:        "MMC5983MA",
    MSG_IIS2MDC:          "IIS2MDC",
    MSG_SNAPSHOT:         "Snapshot",
    MSG_FLIGHT_SETTINGS:  "FlightSettings",
    MSG_CONFIG_REPORT:    "ConfigReport",
    MSG_FC_STATUS:        "FcStatus",
    MSG_NON_SENSOR:       "NonSensor",
    MSG_POWER:            "POWER",
    MSG_START_LOGGING:    "StartLogging",
    MSG_END_FLIGHT:       "EndFlight",
    MSG_LOG_BUFFER_STATS: "LogBufferStats",
    MSG_LORA:             "LoRa",
    MSG_LORA_UPLINK:      "LoRaUplink",
    MSG_PYRO_FAULT_TRIP:  "PyroFaultTrip",
    MSG_OC_IDENTITY:      "OcIdentity",
    MSG_SUPPLY_STATUS:    "SupplyStatus",
    MSG_FLIGHT_STABILIZATION_TELEM:   "FlightStabilization",
}

# Expected payload sizes for validation.  A tuple lists every valid size
# (wire structs grow by appending version-gated fields).
MSG_EXPECTED_LEN = {
    MSG_OUT_STATUS_QUERY:  (16, 26, 28, 41, 42),  # OutStatusQueryData v2 / v3 (+b2r) / v4 (+iis2mdc rot) / v5 (+guid target echo, #435) / v6 (+mag_type)
    MSG_GNSS:              42,
    MSG_GNSS_SAT:          None,  # 10 + 6*n (n <= 32); the shape is checked where it is decoded
    MSG_GNSS_SAT_L5:       None,  # the same
    MSG_GNSS_RTCM:         None,  # 5 + 1..219; checked in decode_gnss_rtcm
    MSG_RAW_GNSS_EKF:      90,    # sizeof(RawGnssEkfData)
    MSG_PAD_CAL_STATUS:    40,    # sizeof(PadCalStatusData)
    MSG_RAW_NAV_STATUS:    20,    # sizeof(RawNavStatusData)
    MSG_GNSS_CHECK:        24,    # sizeof(GnssCheckData)
    MSG_RAW_GNSS_ATT:      46,    # sizeof(RawGnssAttData)
    MSG_IMU_TEMP:           6,    # sizeof(Ism6TempData)
    MSG_GNSS_CLOCK:        68,    # sizeof(GnssClockData)
    MSG_PAD_CONTEXT:       None,  # 7 + its kind's body; checked in decode_pad_context
    MSG_HEADING_FIT:       32,    # sizeof(HeadingFitData)
    MSG_PYRO_ASCENT_TRACE:    46,  # sizeof(PyroAscentTraceData)
    MSG_PYRO_ASCENT_SETTINGS: 93,  # sizeof(PyroAscentSettingsData)
    MSG_ISM6HG256:         22,
    MSG_BMP585:            12,
    MSG_MMC5983MA:         16,
    MSG_IIS2MDC:           10,   # IIS2MDCData (new PCB rev)
    MSG_SNAPSHOT:          224,  # FlightSnapshotData (v2-v5 are all 224 B; version gates meaning, not size)
    MSG_FC_STATUS:        (5, 7, 23, 24, 26, 31, 32),  # FcStatusData v1: u32 time_us + u8 flags (#1154 item 4) / v2: + u16 scap_mv (#1409) / v3: + 4 x u32 drop counts (#1800) / v4: + u8 gnss_imu_why / v5: + u8 gnss_tracked, u8 gnss_cn0_max / v6: + u16 baro_restarts, u16 baro_restarts_ok, u8 baro_chip_id / v7: + u8 no_gnss_why
    MSG_NON_SENSOR:        None,  # 42 (legacy) or 43 (with pyro_status byte)
    MSG_POWER:            (10, 14),  # #850: v2 appends cam_ma + servo_ma
    MSG_START_LOGGING:     None,  # variable / no payload
    MSG_END_FLIGHT:        None,
    MSG_LOG_BUFFER_STATS:  (28, 52),  # LogBufferStatsData v1 / v2 (#1659: +I2S link receive health)
    MSG_LORA_UPLINK:       13,   # sizeof(LoRaUplinkData)
    MSG_PYRO_FAULT_TRIP:   13,   # sizeof(PyroFaultTripData)
    MSG_OC_IDENTITY:       68,   # sizeof(OcIdentityData)
    MSG_SUPPLY_STATUS:     42,   # sizeof(SupplyStatusData)
    MSG_LORA:              (22, 23, 24, 25, 27, 55),  # #850: SLOW (LoRa v5 to v8; 25 was v8 on bench boards before #2210) / FAST frames; sweep on struct-size changes (#227)
    MSG_FLIGHT_STABILIZATION_TELEM:    (15, 19),  # legacy (mislabeled) / current (+fin cmds)
    MSG_FIN_STATUS:        22,        # FinStatusData version 1
    MSG_FLIGHT_STABILIZATION_ID: 44,  # FlightStabilizationIdData version 1
    # ConfigReportData v1..v6: 169 / 193 / 194 / 201 / 209 / 213 / 214.  The
    # launch snapshot is the current 214-byte v6; older lengths are accepted
    # because the struct is prefix-versioned.
    MSG_CONFIG_REPORT:      (169, 193, 194, 201, 209, 213, 214),
}

# Struct formats (little-endian, packed)
# GNSSData: 42 bytes
FMT_GNSS = '<I HBB BBB H BBB iii iii BB'
# GNSSSatData: 10-byte header (time_us, itow_ms, num_svs, num_blocks) then
# num_blocks x 6-byte GNSSSatBlock (gnss_id, sv_id, cno, elev, azim/2, flags)
FMT_GNSS_SAT_HDR = '<I I B B'
FMT_GNSS_SAT_BLK = '<B B B b B B'
GNSS_SAT_HDR_LEN = struct.calcsize(FMT_GNSS_SAT_HDR)
GNSS_SAT_BLK_LEN = struct.calcsize(FMT_GNSS_SAT_BLK)
# UBX gnssId -> constellation, as u-blox numbers them.
GNSS_ID_NAMES = {0: "GPS", 1: "SBAS", 2: "Galileo", 3: "BeiDou", 4: "IMES",
                 5: "QZSS", 6: "GLONASS", 7: "NavIC"}
# GNSSSatBlock.flags — mirrors GNSS_SAT_F_* in RocketComputerTypes.h.
GNSS_SAT_F_USED = 0x01
GNSS_SAT_F_QUAL_SHIFT, GNSS_SAT_F_QUAL_MASK = 1, 0x0E
GNSS_SAT_F_HEALTH_SHIFT, GNSS_SAT_F_HEALTH_MASK = 4, 0x30
GNSS_SAT_F_EPH = 0x40
GNSS_SAT_F_ALM = 0x80


def decode_gnss_sat(payload):
    """GNSSSatData payload -> record dict, or None if the shape is wrong.

    The nested `sats` list carries one dict per satellite; the flat summary
    fields beside it exist so the stream plots and catalogs like any other
    (the report's field catalog ignores non-numeric values).  num_blocks may
    be < num_svs: the firmware keeps tracked satellites first and truncates at
    32, so a truncated epoch still holds every satellite with a signal.
    """
    if len(payload) < GNSS_SAT_HDR_LEN:
        return None
    if (len(payload) - GNSS_SAT_HDR_LEN) % GNSS_SAT_BLK_LEN != 0:
        return None
    time_us, itow_ms, num_svs, num_blocks = struct.unpack_from(FMT_GNSS_SAT_HDR, payload, 0)
    n_on_wire = (len(payload) - GNSS_SAT_HDR_LEN) // GNSS_SAT_BLK_LEN
    if num_blocks != n_on_wire:
        return None
    sats = []
    for i in range(num_blocks):
        off = GNSS_SAT_HDR_LEN + i * GNSS_SAT_BLK_LEN
        gnss_id, sv_id, cno, elev, azim2, flags = struct.unpack_from(FMT_GNSS_SAT_BLK, payload, off)
        sats.append({
            "gnss_id":  gnss_id,
            "gnss":     GNSS_ID_NAMES.get(gnss_id, f"?{gnss_id}"),
            "sv_id":    sv_id,
            "cno_dbhz": cno,
            "elev_deg": elev,
            "azim_deg": azim2 * 2,
            "used":     bool(flags & GNSS_SAT_F_USED),
            "quality":  (flags & GNSS_SAT_F_QUAL_MASK) >> GNSS_SAT_F_QUAL_SHIFT,
            "health":   (flags & GNSS_SAT_F_HEALTH_MASK) >> GNSS_SAT_F_HEALTH_SHIFT,
            "eph":      bool(flags & GNSS_SAT_F_EPH),
            "alm":      bool(flags & GNSS_SAT_F_ALM),
        })
    tracked = [s for s in sats if s["cno_dbhz"] > 0]
    used = [s for s in sats if s["used"]]
    return {
        "time_us":       time_us,
        "itow_ms":       itow_ms,
        "num_svs":       num_svs,
        "num_blocks":    num_blocks,
        "n_tracked":     len(tracked),
        "n_used":        len(used),
        "cno_max":       max((s["cno_dbhz"] for s in tracked), default=0),
        "cno_mean_used": (sum(s["cno_dbhz"] for s in used) / len(used)) if used else 0.0,
        "sats":          sats,
    }
# GNSS_RTCM_MSG: GnssRtcmHeader (time_us u32, part u8: index << 4 | count),
# then the frame bytes: the receiver's own frames, verbatim -- RTCM3 frames
# from the Beetle's LC86G, SBF blocks from the V9's mosaic-G5. A frame longer
# than one record goes as consecutive parts with the same time_us
# (RocketComputerTypes.h, gnssRtcmParts); join_gnss_rtcm() puts them back
# together and split_gnss_raw_frames() tells the two kinds apart.
FMT_GNSS_RTCM_HDR = '<I B'
GNSS_RTCM_HDR_LEN = struct.calcsize(FMT_GNSS_RTCM_HDR)


def decode_gnss_rtcm(payload):
    """GNSS_RTCM_MSG payload -> {time_us, part, parts, data}, or None if malformed."""
    if len(payload) <= GNSS_RTCM_HDR_LEN:
        return None
    time_us, part = struct.unpack_from(FMT_GNSS_RTCM_HDR, payload, 0)
    index, count = part >> 4, part & 0x0F
    if count == 0 or index >= count:
        return None
    return {"time_us": time_us, "part": index, "parts": count,
            "data": bytes(payload[GNSS_RTCM_HDR_LEN:])}


def join_gnss_rtcm(recs):
    """GNSS_RTCM records in log order -> ([(time_us, frame bytes)], dropped).

    Parts of one frame are consecutive and share time_us; a frame missing any
    part (a record lost on the link) is dropped whole and counted once -- the
    later parts of a frame already counted are not counted again (an SBF
    MeasEpoch is seven records) -- so every frame returned is exactly one the
    receiver sent: an RTCM3 frame or an SBF block (split_gnss_raw_frames()).
    """
    frames, dropped = [], 0
    pending = None                     # (time_us, parts, [chunks])
    lost = None                        # (time_us, parts, part) last seen of a frame counted dropped
    for r in recs:
        if r["part"] == 0:
            if pending is not None:
                dropped += 1           # the previous frame never finished
            pending = (r["time_us"], r["parts"], [r["data"]])
        elif (pending is not None and r["time_us"] == pending[0]
              and r["parts"] == pending[1] and r["part"] == len(pending[2])):
            pending[2].append(r["data"])
        else:
            if pending is not None:
                dropped += 1
                lost = (pending[0], pending[1], len(pending[2]) - 1)
            pending = None
            if (lost is None or lost[:2] != (r["time_us"], r["parts"])
                    or r["part"] <= lost[2]):
                dropped += 1           # a part with no frame to belong to
            lost = (r["time_us"], r["parts"], r["part"])
            continue
        if pending is not None and len(pending[2]) == pending[1]:
            frames.append((pending[0], b"".join(pending[2])))
            pending = None
    if pending is not None:
        dropped += 1
    return frames, dropped


# SBF, Septentrio Binary Format: the mosaic-G5's own output, logged block by
# block in GNSS_RTCM_MSG. A block is "$@", CRC (u16), ID (u16: the block number
# in bits 0-12, its revision in 13-15), Length (u16: the whole block, header
# included, a multiple of 4), then the body, which starts with the receiver's
# time stamp: TOW (u32, ms into the GPS week) and WNc (u16, GPS weeks, not
# modulo 1024). All little-endian. The CRC is CRC-CCITT (0x1021, seed 0, no
# reflection) from ID to the end: binascii.crc_hqx. Joined in log order the
# blocks are a standard .sbf file (extract_gnss_sbf.py).
SBF_SYNC = b"$@"
FMT_SBF_HDR = '<2s H H H'                    # sync, CRC, ID, Length
SBF_HDR_LEN = struct.calcsize(FMT_SBF_HDR)   # 8
SBF_TOW_DNU = 4294967295                     # do-not-use: the receiver has no time yet
SBF_WNC_DNU = 65535
SBF_WEEK_MS = 604800000

# The blocks the V9's firmware streams, by block number (the names are the SBF
# reference guide's).
SBF_BLOCK_NAMES = {
    # measurements and the receiver's own fix, 20 Hz
    4027: "MeasEpoch", 4000: "MeasExtra", 4007: "PVTGeodetic",
    # the receiver's status, 1 Hz
    4014: "ReceiverStatus", 4082: "QualityInd", 4092: "RFStatus", 4012: "SatVisibility",
    4013: "ChannelStatus", 4001: "DOP", 5914: "ReceiverTime", 4059: "DiskStatus",
    5911: "xPPSOffset",
    # navigation messages: ephemerides, then ionosphere, UTC and system time offsets
    5891: "GPSNav", 4042: "GPSCNav", 4002: "GALNav", 4081: "BDSNav", 4251: "BDSCNav1",
    4004: "GLONav", 4095: "QZSNav",
    5893: "GPSIon", 5894: "GPSUtc", 4030: "GALIon", 4031: "GALUtc", 4032: "GALGstGps",
    4120: "BDSIon", 4121: "BDSUtc", 4036: "GLOTime",
    # how the receiver is set up, the commands it took and the messages it logged
    5902: "ReceiverSetup", 4015: "Commands", 4103: "RxMessage",
}
SBF_MEAS_EPOCH = 4027


def sbf_block_ok(block):
    """A whole SBF block: its sync, a Length that is its own length and a
    multiple of 4, and its CRC."""
    if len(block) < SBF_HDR_LEN or block[:2] != SBF_SYNC:
        return False
    _sync, crc, _id, length = struct.unpack_from(FMT_SBF_HDR, block, 0)
    if length != len(block) or length % 4:
        return False
    return binascii.crc_hqx(block[4:], 0) == crc


def sbf_block_number(block):
    """The block number: the ID's low 13 bits."""
    return struct.unpack_from('<H', block, 4)[0] & 0x1FFF


def sbf_block_revision(block):
    """The block's revision: the ID's top 3 bits."""
    return struct.unpack_from('<H', block, 4)[0] >> 13


def sbf_block_name(block):
    """The block's name from SBF_BLOCK_NAMES, or "block <number>" for one not in it."""
    n = sbf_block_number(block)
    return SBF_BLOCK_NAMES.get(n, f"block {n}")


def sbf_tow_wnc(block):
    """(TOW ms, WNc) of the block's time stamp. Each is None where the receiver
    says do-not-use (no time yet), both where the block is too short to carry one."""
    if len(block) < SBF_HDR_LEN + 6:
        return None, None
    tow, wnc = struct.unpack_from('<I H', block, SBF_HDR_LEN)
    return (None if tow == SBF_TOW_DNU else tow,
            None if wnc == SBF_WNC_DNU else wnc)


def sbf_gps_ms(block):
    """The block's time stamp as ms since the GPS epoch (WNc weeks + TOW), or
    None while either is do-not-use."""
    tow, wnc = sbf_tow_wnc(block)
    if tow is None or wnc is None:
        return None
    return wnc * SBF_WEEK_MS + tow


def sbf_epoch_rate(blocks, number=SBF_MEAS_EPOCH):
    """[(time_us, block)] -> (epochs, span_s, rate_hz) of one block number by
    the receiver's own time stamps (MeasEpoch's by default: one block an
    epoch): how many distinct stamps, first to last, and (epochs - 1) / span.
    span_s and rate_hz are None under two epochs."""
    stamps = sorted({sbf_gps_ms(b) for _, b in blocks if sbf_block_number(b) == number}
                    - {None})
    if len(stamps) < 2:
        return len(stamps), None, None
    span_s = (stamps[-1] - stamps[0]) / 1000.0
    return len(stamps), span_s, (len(stamps) - 1) / span_s


# SkyTraq binary, the V9 PX1105R image's (TR_GNSSReceiverPX1105R_Serial):
# each frame logged whole, A0 A1, the body's length (u16 big-endian), the body
# (its first byte the message ID), the XOR of the body, 0D 0A. Numbers in the
# bodies are big-endian. The ones the image streams at 20 Hz: 0xE5 raw
# measurements (body [3..4] the receiver's GPS week, [5..8] its time of week,
# ms, [9..10] the measurement period, ms) and 0xDF its navigation state; 0xE7 /
# 0xE8 channel status at 1 Hz; the navigation subframes 0xE0 (GPS), 0xE2
# (BeiDou D1), 0xE6 (Galileo I/NAV); 0x83 / 0x84 ACK / NACK and the replies to
# the setup's queries.
SKYTRAQ_MSG_NAMES = {
    0xE5: "ext raw meas (E5)", 0xDF: "nav state (DF)", 0xE7: "channel status (E7)",
    0xE8: "elev/azimuth (E8)", 0xE0: "GPS subframe (E0)", 0xE1: "GLONASS string (E1)", 0xE2: "BDS D1 subframe (E2)",
    0xE6: "GAL I/NAV page (E6)", 0x83: "ACK", 0x84: "NACK", 0x80: "sw version (80)",
}
SKYTRAQ_EXT_RAW = 0xE5


def skytraq_frame_body(frame):
    """A whole SkyTraq frame's body (from its message ID), or None if the
    frame does not check: its sync, its length, its XOR and its 0D 0A."""
    if len(frame) < 8 or frame[:2] != b"\xa0\xa1":
        return None
    n = (frame[2] << 8) | frame[3]
    if n == 0 or len(frame) != n + 7 or frame[-2:] != b"\r\n":
        return None
    body = frame[4:4 + n]
    cs = 0
    for x in body:
        cs ^= x
    return body if cs == frame[4 + n] else None


def skytraq_e5_rate(frames):
    """[(time_us, frame)] -> (epochs, span_s, rate_hz) of 0xE5 by the
    receiver's own time stamps (week and time of week), as sbf_epoch_rate."""
    stamps = set()
    for _, f in frames:
        b = skytraq_frame_body(f)
        if b is not None and b[0] == SKYTRAQ_EXT_RAW and len(b) >= 14:
            week, tow = struct.unpack_from(">HI", b, 3)
            stamps.add(week * SBF_WEEK_MS + tow)
    stamps = sorted(stamps)
    if len(stamps) < 2:
        return len(stamps), None, None
    span_s = (stamps[-1] - stamps[0]) / 1000.0
    return len(stamps), span_s, (len(stamps) - 1) / span_s


def split_gnss_raw_frames(frames):
    """join_gnss_rtcm()'s frames -> {"rtcm3": [(time_us, frame)],
    "sbf": [(time_us, block)], "skytraq": [(time_us, frame)], "bad": count},
    each list in log order.

    A frame that starts 0xD3 is RTCM3 (its CRC-24Q is the RTCM3 reader's to
    check: extract_gnss_rtcm.frame_ok); one that starts "$@" and checks
    (sbf_block_ok) is an SBF block; one that starts A0 A1 and checks
    (skytraq_frame_body) is a SkyTraq frame. Anything else, an SBF block or a
    SkyTraq frame that fails included, is counted as bad.
    """
    out = {"rtcm3": [], "sbf": [], "skytraq": [], "bad": 0}
    for t, f in frames:
        if f[:1] == b"\xd3":
            out["rtcm3"].append((t, f))
        elif sbf_block_ok(f):
            out["sbf"].append((t, f))
        elif skytraq_frame_body(f) is not None:
            out["skytraq"].append((t, f))
        else:
            out["bad"] += 1
    return out


def print_gnss_skytraq_summary(recs):
    """Print what a log's GNSS_RTCM records hold as SkyTraq frames (the V9
    PX1105R image's): the messages by ID, 0xE5's rate over the receiver's own
    time stamps, and what the link lost. Prints nothing for a log without them."""
    frames, dropped = join_gnss_rtcm(recs)
    raw = split_gnss_raw_frames(frames)
    if not raw["skytraq"]:
        return
    counts = {}
    for _, f in raw["skytraq"]:
        mid = f[4]
        name = SKYTRAQ_MSG_NAMES.get(mid, f"message 0x{mid:02X}")
        counts[name] = counts.get(name, 0) + 1
    print("  GNSS receiver frames (SkyTraq, PX1105R):")
    print(f"    {len(recs):,} records -> {len(raw['skytraq']):,} frames")
    print(f"    Dropped: {dropped:,} incomplete (a record lost), "
          f"{raw['bad']:,} bad (sync, length, XOR or end)")
    for name, n in sorted(counts.items(), key=lambda x: (-x[1], x[0])):
        print(f"    {name:<24s} {n:>8,}")
    epochs, span_s, rate_hz = skytraq_e5_rate(raw["skytraq"])
    if rate_hz is None:
        print(f"    0xE5: {epochs} epochs, too few for a rate")
    else:
        print(f"    0xE5: {epochs:,} epochs over {span_s:.2f} s of receiver time -> {rate_hz:.2f} Hz")
    print()


def print_gnss_sbf_summary(recs):
    """Print what a log's GNSS_RTCM records hold as SBF blocks: the blocks by
    name, MeasEpoch's rate over the receiver's own time stamps, and what the
    link lost. Prints nothing for a log without SBF (the LC86G's RTCM3)."""
    frames, dropped = join_gnss_rtcm(recs)
    raw = split_gnss_raw_frames(frames)
    if not raw["sbf"]:
        return
    counts = {}
    for _, b in raw["sbf"]:
        name = sbf_block_name(b)
        counts[name] = counts.get(name, 0) + 1
    rtcm3 = f", {len(raw['rtcm3']):,} RTCM3 frames" if raw["rtcm3"] else ""
    print("  GNSS receiver blocks (SBF, mosaic-G5):")
    print(f"    {len(recs):,} records -> {len(raw['sbf']):,} blocks{rtcm3}")
    print(f"    Dropped: {dropped:,} incomplete (a record lost), "
          f"{raw['bad']:,} bad (sync, Length or CRC)")
    for name, n in sorted(counts.items(), key=lambda x: (-x[1], x[0])):
        print(f"    {name:<24s} {n:>8,}")
    epochs, span_s, rate_hz = sbf_epoch_rate(raw["sbf"])
    if rate_hz is None:
        print(f"    MeasEpoch: {epochs} epochs, too few for a rate")
    else:
        print(f"    MeasEpoch: {epochs:,} epochs over {span_s:.2f} s of receiver time "
              f"-> {rate_hz:.2f} Hz")
    print()


# ISM6HG256Data: 22 bytes (time_us + 3×Vec3i16)
FMT_ISM6 = '<I hhh hhh hhh'
# BMP585Data: 12 bytes (time_us, temp_q16:i32, press_q6:u32)
FMT_BMP585 = '<I i I'
# MMC5983MAData: 16 bytes (time_us, mag_x/y/z:u32)
FMT_MMC = '<I III'
# IIS2MDCData: 10 bytes (time_us, mag_x/y/z:i16) — new PCB rev
FMT_IIS2MDC = '<I hhh'
# POWERData: 10 bytes (time_us, voltage_raw:u16, current_raw:i16, soc_raw:i16)
FMT_POWER    = '<I Hhh'     # v1, 10 B (pre-#850)
FMT_POWER_V2 = '<I HhhHH'   # v2, 14 B (+cam_ma, +servo_ma)
# NonSensorData: 42 bytes (q0-q3 as int16*10000, roll_cmd centideg)
FMT_NONSENSOR_42 = '<I hhhhh iii iii BB h'     # legacy (no pyro_status)
FMT_NONSENSOR_43 = '<I hhhhh iii iii BB h B'  # +pyro_status byte (#34)
FMT_NONSENSOR_44 = '<I hhhhh iii iii BB h B B'  # +apogee_flags byte (#142/#143)
FMT_NONSENSOR_48 = '<I hhhhh iii iii BB h B B I'  # +uint32 sensor_health (#303)
FMT_NONSENSOR_50 = '<I hhhhh iii iii BB h B B I H'  # +uint16 ekf_ticks (#529)
FMT_NONSENSOR_52 = '<I hhhhh iii iii BB h B B I H H'  # +uint16 shock_gate_trips (#1190)
# #296: lengths we know how to decode. An unrecognized NonSensor length means the
# struct grew without updating this parser — warn loudly (once each) below instead
# of silently dropping every record (the #227 failure shape). Add the new length
# + a FMT_NONSENSOR_<len> when NonSensorData grows.
NONSENSOR_KNOWN_LENS = (42, 43, 44, 48, 50, 52)
_warned_nonsensor_lens = set()
# OutStatusQueryData: 16 bytes (v2) / 26 bytes (v3, +b2r orientation)
FMT_STATUS_QUERY = '<B H H hh B hhh'
FMT_STATUS_QUERY_B2R = '<BB hhhh'  # b2r_code, b2r_mode, quat×10000 (payload[16:26])
# LogBufferStatsData: 28 bytes (time_us + 6× uint32 ring counters)
FMT_LOG_BUFFER_STATS = '<I IIIIII'
# v2, 52 bytes (#1659): + rx_peak, rx_overflow_bytes, rx_bad_crc,
# rx_resync_bytes, parser_max_us, flash_stall_max_us — the FC->OC link's
# receive side and the longest flash stall the RX ISR rode through.
FMT_LOG_BUFFER_STATS_V2 = '<I IIIIII IIIIII'
LOG_BUFFER_STATS_V2_FIELDS = ("rx_peak", "rx_overflow_bytes", "rx_bad_crc",
                              "rx_resync_bytes", "parser_max_us",
                              "flash_stall_max_us")

# RawGnssEkfData (RAW_GNSS_EKF_MSG 0x96), 90 bytes packed (#1600 phase 4): the
# raw-GNSS shadow filter -- a tightly coupled GNSS/INS filter run beside the
# flight filter on its own IMU input and the LC86G's raw MSM7, never acted on --
# at 10 Hz: its position (deg x 1e7, mm), NED velocity, attitude, receiver
# clock and Galileo/BeiDou offsets, 1-sigma position (cm) and velocity (mm/s),
# what its last raw epoch did (GPS time of week, how late it was applied, the
# pseudoranges and range rates used and refused), the satellites with an
# ephemeris, RGE_* flags, and what that epoch and the IMU steps cost core 0.
FMT_RAW_GNSS_EKF = '<I iii 3f 4f 4f 3H 3H I h BBBB B B HHH'
SIZE_OF_RAW_GNSS_EKF = struct.calcsize(FMT_RAW_GNSS_EKF)  # 90
RAW_GNSS_EKF_FLAGS = {"running": 0x01, "clock_set": 0x02, "timed": 0x04, "clock_step": 0x08,
                      "stale_epoch": 0x10, "levelling": 0x20, "in_flight": 0x40, "pad_resync": 0x80}


def decode_raw_gnss_ekf(payload):
    """RawGnssEkfData payload -> record dict in SI units, or None if the size is wrong."""
    if len(payload) != SIZE_OF_RAW_GNSS_EKF:
        return None
    f = struct.unpack(FMT_RAW_GNSS_EKF, payload)
    rec = {
        "time_us":       f[0],
        "lat_deg":       f[1] * 1e-7,
        "lon_deg":       f[2] * 1e-7,
        "alt_m":         f[3] * 1e-3,
        "vel_n":         f[4],
        "vel_e":         f[5],
        "vel_d":         f[6],
        "q0": f[7], "q1": f[8], "q2": f[9], "q3": f[10],
        "clk_bias_m":    f[11],
        "clk_drift_mps": f[12],
        "isb_gal_m":     f[13],
        "isb_bds_m":     f[14],
        "pos_sigma_n":   f[15] * 1e-2,
        "pos_sigma_e":   f[16] * 1e-2,
        "pos_sigma_d":   f[17] * 1e-2,
        "vel_sigma_n":   f[18] * 1e-3,
        "vel_sigma_e":   f[19] * 1e-3,
        "vel_sigma_d":   f[20] * 1e-3,
        "epoch_tow_s":   f[21] * 1e-3,
        "epoch_age_s":   f[22] * 1e-3,
        "used_pr":       f[23],
        "used_rr":       f[24],
        "rejected_pr":   f[25],
        "rejected_rr":   f[26],
        "eph_sats":      f[27],
        "flags":         f[28],
        "build_us":      f[29],
        "update_us":     f[30],
        "prop_us":       f[31],
    }
    for name, bit in RAW_GNSS_EKF_FLAGS.items():
        rec[name] = bool(f[28] & bit)
    return rec


# PadCalStatusData (PAD_CAL_STATUS_MSG 0x99), 40 bytes packed (#1600 phase 5):
# the pad calibration, once a second on the ground -- the gyro/accel window's
# state, progress and gravity; the raw-GNSS filter's satellites (tracked,
# without an ephemeris, settling, with a pad correction) and the corrections'
# spread; what takes the ionosphere out (none / broadcast / pad survey) and the
# broadcast set's file date (GPS day) and age; the pad average (fixes, span,
# scatter, position, ellipsoidal) and the filter's position sigma; PCS_* flags.
FMT_PAD_CAL_STATUS = '<I BBH BBBB H BB H h HHH iii H'
SIZE_OF_PAD_CAL_STATUS = struct.calcsize(FMT_PAD_CAL_STATUS)  # 40
PAD_CAL_STATES = {0: "idle", 1: "running", 2: "done", 3: "rejected", 4: "refused"}
PAD_IONO_SOURCES = {0: "none", 1: "broadcast", 2: "pad survey"}
PAD_CAL_FLAGS = {"raw_gnss": 0x01, "filter_running": 0x02, "iono_age_known": 0x04,
                 "pad_valid": 0x08, "pad_frozen": 0x10, "pad_mismatch": 0x20,
                 "fix_suspect": 0x40, "iono_from_rx": 0x80}


def decode_ref_datum_byte(b):
    """The snapshot's ref_datum_converged byte -> (converged, backstop datum split m or None).

    Bit 0 the verdict; bits 1-7 the GNSS backstop's own height datum less ref_alt_m, signed whole meters
    (flight_computer/main/pad_datum_floor.h snapshotByte). Every older writer wrote 0 or 1.
    """
    if not b & 1:
        return False, None
    steps = (b >> 1) & 0x7F
    if steps & 0x40:
        steps -= 0x80
    return True, float(steps)


# RawNavStatusData (RocketComputerTypes.h): how GNSS feeds the raw-GNSS filter.
FMT_RAW_NAV_STATUS = "<IBBBBBBHHHHH"
SIZE_OF_RAW_NAV_STATUS = struct.calcsize(FMT_RAW_NAV_STATUS)   # 20
RNS_NO_RESID = 0xFFFF


def decode_raw_nav_status(payload):
    """RawNavStatusData payload -> record dict in SI units, or None if the size is wrong."""
    if len(payload) != SIZE_OF_RAW_NAV_STATUS:
        return None
    f = struct.unpack(FMT_RAW_NAV_STATUS, payload)
    return {
        "time_us":          f[0],
        "running":          bool(f[1] & 0x01),
        "aided":            bool(f[1] & 0x02),
        "heading_unset":    bool(f[1] & 0x04),
        "used_pr":          f[2],
        "rejected_pr":      f[3],
        "used_rr":          f[4],
        "rejected_rr":      f[5],
        "pos_sigma_m":      f[7] * 1e-2,
        "vel_sigma_mps":    f[8] * 1e-3,
        "hdg_sigma_deg":    f[9] * 1e-2,
        "pr_resid_rms_m":   None if f[10] == RNS_NO_RESID else f[10] * 1e-2,
        "rr_resid_rms_mps": None if f[11] == RNS_NO_RESID else f[11] * 1e-3,
    }


def decode_pad_cal_status(payload):
    """PadCalStatusData payload -> record dict in SI units, or None if the size is wrong."""
    if len(payload) != SIZE_OF_PAD_CAL_STATUS:
        return None
    f = struct.unpack(FMT_PAD_CAL_STATUS, payload)
    rec = {
        "time_us":        f[0],
        "cal_state":      PAD_CAL_STATES.get(f[1], str(f[1])),
        "cal_progress":   f[2],
        "cal_gravity_g":  f[3] * 1e-3,
        "sats_tracked":   f[4],
        "sats_no_eph":    f[5],
        "sats_settling":  f[6],
        "sats_corrected": f[7],
        "corr_rms_m":     f[8] * 1e-2,
        "iono_source":    PAD_IONO_SOURCES.get(f[9], str(f[9])),
        "flags":          f[10],
        "iono_gps_day":   f[11],
        "iono_age_days":  f[12] if f[10] & 0x04 else None,
        "pad_fixes":      f[13],
        "pad_secs":       f[14],
        "pad_scatter_m":  f[15] * 1e-2,
        "pad_lat_deg":    f[16] * 1e-7,
        "pad_lon_deg":    f[17] * 1e-7,
        "pad_alt_m":      f[18] * 1e-3,
        "pos_sigma_m":    f[19] * 1e-2,
    }
    for name, bit in PAD_CAL_FLAGS.items():
        rec[name] = bool(f[10] & bit)
    return rec


# RawGnssAttData (RAW_GNSS_ATT_MSG 0x9B), 46 bytes packed: beside each
# RawGnssEkfData record, with its time_us, what that record leaves out of the
# raw-GNSS filter -- its attitude 1-sigma about north, east and down (down is
# the heading, and on a rocket near vertical the roll; centi-deg on the wire),
# and its accelerometer (m/s^2) and gyro (deg/s) bias estimates, body FRD, with
# their 1-sigma (mm/s^2, milli-deg/s on the wire).
FMT_RAW_GNSS_ATT = '<I 3H 3f 3f 3H 3H'
SIZE_OF_RAW_GNSS_ATT = struct.calcsize(FMT_RAW_GNSS_ATT)  # 46


def decode_raw_gnss_att(payload):
    """RawGnssAttData payload -> record dict in SI units (angles in deg), or None if the size is wrong."""
    if len(payload) != SIZE_OF_RAW_GNSS_ATT:
        return None
    f = struct.unpack(FMT_RAW_GNSS_ATT, payload)
    return {
        "time_us":            f[0],
        "att_sigma_n_deg":    f[1] * 1e-2,
        "att_sigma_e_deg":    f[2] * 1e-2,
        "heading_sigma_deg":  f[3] * 1e-2,
        "acc_bias_x":         f[4],
        "acc_bias_y":         f[5],
        "acc_bias_z":         f[6],
        "gyro_bias_x_dps":    f[7],
        "gyro_bias_y_dps":    f[8],
        "gyro_bias_z_dps":    f[9],
        "acc_bias_sigma_x":   f[10] * 1e-3,
        "acc_bias_sigma_y":   f[11] * 1e-3,
        "acc_bias_sigma_z":   f[12] * 1e-3,
        "gyro_bias_sigma_x_dps": f[13] * 1e-3,
        "gyro_bias_sigma_y_dps": f[14] * 1e-3,
        "gyro_bias_sigma_z_dps": f[15] * 1e-3,
    }


# Ism6TempData (IMU_TEMP_MSG 0x9C), 6 bytes packed: the ISM6HG256X's die
# temperature once a second, as the chip gives it -- 256 LSB per degC, 0 at
# 25 degC -- for the gyro's bias and scale against temperature.
FMT_IMU_TEMP = '<I h'
SIZE_OF_IMU_TEMP = struct.calcsize(FMT_IMU_TEMP)  # 6


def decode_imu_temp(payload):
    """Ism6TempData payload -> record dict (temp_c in degC), or None if the size is wrong."""
    if len(payload) != SIZE_OF_IMU_TEMP:
        return None
    t, raw = struct.unpack(FMT_IMU_TEMP, payload)
    return {"time_us": t, "temp_raw": raw, "temp_c": 25.0 + raw / 256.0}


# GnssClockData (GNSS_CLOCK_MSG 0x9D), 68 bytes packed: the MCU clock against
# GPS time as the LC86G driver's GnssTimeSync holds it (no 1PPS on the Beetle:
# a line fitted to when each $PQTMPVT arrived), each time the line moves -- a
# new GPS second filed, or a restart. A record flagged "pps" was fitted to the
# receiver's 1PPS edges instead (the V9's mosaic-G5). Every raw epoch and fix
# the flight placed on the IMU's clock went through it, so the line in force
# when an epoch's last frame arrived places it exactly as the flight did.
# Two traps (#1626 T9):
#   - "In force" is the latest record by time_us, not by log order. The flight
#     loop takes up to 8 GNSS frames a pass before it drains the clock queue,
#     and a backlog of frames waits for the link, so a line can be logged
#     after frames that arrived after it took effect.
#   - mcu0_us is esp_timer's full 64 bits; every record's time_us is its low
#     32. They part by 2**32 us once the flight computer has been up 71.6 min
#     (a long wait on the pad), and the line is never re-referenced while it
#     runs, so a line started at boot carries the boot's mcu0_us. Compare with
#     the log's stamps through gnss_clock_logged_us(), not gnss_clock_mcu_us().
FMT_GNSS_CLOCK = '<I I I q d d d d f f I H B B'
SIZE_OF_GNSS_CLOCK = struct.calcsize(FMT_GNSS_CLOCK)  # 68
# GCL_* in RocketComputerTypes.h. "pps" (GCL_PPS): the line was fitted to the
# receiver's 1PPS edges captured on the V9's GPIO2, not to sentence arrival
# times -- such a record's time_us is that edge's FC time, and its latency_s is 0.
GNSS_CLOCK_FLAGS = {"valid": 0x01, "started": 0x02, "pps": 0x04}


def decode_gnss_clock(payload):
    """GnssClockData payload -> record dict, or None if the size is wrong."""
    if len(payload) != SIZE_OF_GNSS_CLOCK:
        return None
    f = struct.unpack(FMT_GNSS_CLOCK, payload)
    rec = {
        "time_us":    f[0],
        "seq":        f[1],
        "gps0_s":     f[2],
        "mcu0_us":    f[3],
        "a_s":        f[4],
        "t_ref_s":    f[5],
        "drift":      f[6],
        "drift_ppm":  f[6] * 1e6,
        "latency_s":  f[7],
        "env_rms_ms": f[8],
        "late90_ms":  f[9],
        "samples":    f[10],
        "restarts":   f[11],
        "bins":       f[12],
        "flags":      f[13],
    }
    for name, bit in GNSS_CLOCK_FLAGS.items():
        rec[name] = bool(f[13] & bit)
    return rec


def gnss_clock_mcu_us(rec, gps_s):
    """The MCU micros of a GPS instant (week * 604800 + time of week, s) on a
    decoded GnssClockData line, as GnssTimeSync::mcuAt computes it (C's llround:
    half away from zero): esp_timer's full 64 bits, as the line's mcu0_us. None
    if the line was not valid yet. Against the log's stamps, which are 32 bits:
    gnss_clock_logged_us()."""
    if not rec["valid"]:
        return None
    t = gps_s - float(rec["gps0_s"])
    rel = t + (rec["a_s"] + rec["drift"] * (t - rec["t_ref_s"])) - rec["latency_s"]
    x = rel * 1.0e6
    return rec["mcu0_us"] + int(math.copysign(math.floor(abs(x) + 0.5), x))


def gnss_clock_wraps(rec):
    """How many times esp_timer's low 32 bits (every record's time_us) had
    wrapped against the line's mcu0_us (all 64 bits) when this record was
    logged: mcu0_us - wraps * 2**32 is on the log's clock. The line's anchor
    (its newest second, t_ref_s) is within seconds of the record, so the
    record's own 64-bit time is the time_us + k * 2**32 nearest it. 0 for a
    line not started (its references are 0)."""
    if not rec["started"]:
        return 0
    anchor_us = rec["mcu0_us"] + (rec["t_ref_s"] + rec["a_s"] - rec["latency_s"]) * 1.0e6
    return round((anchor_us - rec["time_us"]) / FC_TIME_WRAP_US)


def gnss_clock_logged_us(rec, gps_s):
    """gnss_clock_mcu_us() on the log's clock: the low 32 bits of esp_timer
    that every record's time_us is, unwrapped about this record's own time_us
    (so near a wrap it can be just under 0 or past 2**32). What to compare
    with the log's stamps: an epoch's arrival, a fix's time_us. None if the
    line was not valid yet."""
    mcu = gnss_clock_mcu_us(rec, gps_s)
    return None if mcu is None else mcu - gnss_clock_wraps(rec) * FC_TIME_WRAP_US


# PAD_CONTEXT_MSG (0x9E): the pad, written once after launch -- the log's
# pre-launch ring keeps 1.5-2 s before INFLIGHT, and none of this
# changes in flight. A 7-byte header (time_us when written, kind, part, parts)
# then one kind's body: "cal", the calibrations the flight flew with that the
# logged counts do not carry (the flight loop, launch + 5 s); from + 6 s the
# raw-GNSS filter at the launch tick -- "nav" its state and what it took from
# the pad (the state at the filter's last step before that tick, and part-way
# through an epoch where it was working one: #1626 K6), "cov" its covariance (the upper triangle of its 19 error states, in
# four parts), "survey" the pad survey's corrections (in parts) -- and "eph",
# each broadcast ephemeris it held as a whole RTCM3 frame, one a record; "acc",
# beside "cal", the low-g accelerometer's hand-calibrated offset (#1629), which
# the converter takes off the low-g and high-g after the log; "hg", beside it,
# the high-g's six-face alignment to the low-g (HG_CAL_*), which the converter
# applies to the high-g after the log, before its bias and that offset; "ant",
# beside them, the GNSS antenna's offset from the IMU (BLE cmd 81) set on the
# flight, in the board's frame and in the filter's, whether the navigation
# filter flew with it, and the offset that filter did fly with (an earlier one
# while a setting sent just before launch waits for the ground in it); "clock",
# beside them, the GPS-to-MCU line (GnssClockData) in force when the flight
# loop went in flight, which the log's pre-launch ring can miss (#1626 T9).
# join_pad_context() puts a launch's records back together.
FMT_PAD_CONTEXT_HDR = '<I B B B'
PAD_CONTEXT_HDR_LEN = struct.calcsize(FMT_PAD_CONTEXT_HDR)   # 7
PAD_CONTEXT_KINDS = {1: "cal", 2: "nav", 3: "cov", 4: "survey", 5: "eph", 6: "acc", 7: "hg", 8: "ant",
                     9: "clock", 10: "gnss"}
FMT_PCX_CAL = '<3h 3f 3h B f 3i'
SIZE_OF_PCX_CAL = struct.calcsize(FMT_PCX_CAL)               # 41
FMT_PCX_ACC = '<B 3f'
SIZE_OF_PCX_ACC = struct.calcsize(FMT_PCX_ACC)               # 13
FMT_PCX_HG = '<B 9f'
SIZE_OF_PCX_HG = struct.calcsize(FMT_PCX_HG)                 # 37
FMT_PCX_ANT = '<B 3h 3f B B 3f'
SIZE_OF_PCX_ANT = struct.calcsize(FMT_PCX_ANT)               # 33
FMT_PCX_GNSS = '<B 40s'                                      # which receiver + firmware flew (PadContextGnss)
SIZE_OF_PCX_GNSS = struct.calcsize(FMT_PCX_GNSS)             # 41
# gnssTypeName() (RocketComputerTypes.h): the receiver model behind gnss_type.
PCX_GNSS_TYPES = {0: "none", 1: "u-blox", 2: "mosaic-G5", 3: "LC86G", 4: "gnss-sdr-dev", 5: "PX1105R"}
FMT_PCX_NAV_V1 = '<I 3d 3f 4f 3f 3f d 6f 8b H B B'
SIZE_OF_PCX_NAV_V1 = struct.calcsize(FMT_PCX_NAV_V1)         # 124: a log from before #1626 K6
FMT_PCX_NAV = FMT_PCX_NAV_V1 + ' I I B B B'
SIZE_OF_PCX_NAV = struct.calcsize(FMT_PCX_NAV)               # 135
PCX_NAV_FLAGS = {"running": 0x01, "clock_set": 0x02, "has_baro": 0x04, "has_iono": 0x08,
                 "has_declination": 0x10, "primary": 0x20, "mid_epoch": 0x40,
                 "earth_rate": 0x80}   # #1529: the filter modelled the Earth's rotation (its gyro bias is without it)
# epoch_stage (PCE_*): how far the filter's work on the epoch in its state had gone at the launch tick
PCX_EPOCH_STAGES = {0: "none", 1: "clock", 2: "fusing", 3: "carrier", 4: "closing"}
PCX_IONO_SOURCES = {0: "none", 1: "broadcast", 2: "pad survey"}
PCX_COV_N = 19                                               # position, velocity, attitude
PCX_COV_VALUES = PCX_COV_N * (PCX_COV_N + 1) // 2            # half-angle, biases, clock, ISBs: 190
FMT_PCX_COV_HDR = '<H B B'                                   # first, n, reserved; then n float32
FMT_PCX_SURVEY_HDR = '<4B 2f B'                              # 13; then n of the entry below
FMT_PCX_SURVEY_ENTRY = '<B B f'                              # sys (0 GPS, 1 Galileo, 2 BeiDou), prn, corr_m


def decode_pad_context(payload):
    """PAD_CONTEXT_MSG payload -> {time_us, kind, part, parts} and its kind's
    fields, or None if malformed."""
    if len(payload) < PAD_CONTEXT_HDR_LEN:
        return None
    time_us, kind, part, parts = struct.unpack_from(FMT_PAD_CONTEXT_HDR, payload, 0)
    name = PAD_CONTEXT_KINDS.get(kind)
    if name is None or parts == 0 or part >= parts:
        return None
    body = bytes(payload[PAD_CONTEXT_HDR_LEN:])
    rec = {"time_us": time_us, "kind": name, "part": part, "parts": parts}
    if name == "cal":
        if len(body) != SIZE_OF_PCX_CAL:
            return None
        f = struct.unpack(FMT_PCX_CAL, body)
        rec.update({
            "gyro_offset_lsb":  f[0:3],      # subtracted before the log: ISM6HG256's gyro counts are after it
            "hg_bias_mps2":     f[3:6],      # high-g less low-g, body frame: applied after the log
            "mag_offset_lsb":   f[6:9],      # in the magnetometer's OFFSET registers: IIS2MDC's counts are after it
            "mag_offset_set":   bool(f[9]),
            "cal_gravity_mps2": f[10],
            "mmc_offset_counts": f[11:14],   # the MMC5983MA's: subtracted after the log, before scaling
        })
    elif name == "acc":
        if len(body) != SIZE_OF_PCX_ACC:
            return None
        f = struct.unpack(FMT_PCX_ACC, body)
        rec.update({
            "applied":     bool(f[0]),    # the converter took it off this flight (stored, not in sim)
            "offset_mps2": f[1:4],        # board frame: off the low-g and the high-g, after the log
        })
    elif name == "hg":
        if len(body) != SIZE_OF_PCX_HG:
            return None
        f = struct.unpack(FMT_PCX_HG, body)
        rec.update({
            "applied": bool(f[0]),        # the converter applied it this flight (stored, not in sim)
            "matrix":  f[1:10],           # row-major, board frame: high = M h - bias - offset, after the log
        })
    elif name == "ant":
        if len(body) != SIZE_OF_PCX_ANT:
            return None
        f = struct.unpack(FMT_PCX_ANT, body)
        rec.update({
            "known":          bool(f[0]),   # measured (BLE cmd 81); unknown: the rest 0
            "board_mm":       f[1:4],       # the setting: board FLU, the IMU to the antenna's phase centre
            "body_m":         f[4:7],       # the same in body FRD by the mounting
            "used":           bool(f[7]),   # the navigation filter flew with this offset (predicted at the antenna)
            "applied_known":  bool(f[8]),   # the navigation filter started and had a known offset on
            "applied_body_m": f[9:12],      # that offset, the one it flew with: body FRD (unknown: 0)
        })
    elif name == "clock":
        line = decode_gnss_clock(body)    # its own time_us: when the line took effect
        if line is None:
            return None
        rec["line"] = line
    elif name == "gnss":
        if len(body) != SIZE_OF_PCX_GNSS:
            return None
        gnss_type, ver = struct.unpack(FMT_PCX_GNSS, body)
        rec.update({
            "gnss_type": gnss_type,
            "model":     PCX_GNSS_TYPES.get(gnss_type, str(gnss_type)),   # gnssTypeName()
            # the receiver's own version string (NUL-terminated; empty if none):
            # the PX1105R/PX100's SkyTraq "kernel ODM date", e.g. "3.6.0 1.7.33 230831"
            "version":   ver.split(b"\x00", 1)[0].decode("ascii", "replace"),
        })
    elif name == "nav":
        if len(body) not in (SIZE_OF_PCX_NAV, SIZE_OF_PCX_NAV_V1):
            return None
        f = struct.unpack(FMT_PCX_NAV if len(body) == SIZE_OF_PCX_NAV else FMT_PCX_NAV_V1, body)
        rec.update({
            "filter_time_us":  f[0],          # the launch tick (RawGnssEkf's clock)
            "lat_rad":         f[1],
            "lon_rad":         f[2],
            "height_m":        f[3],          # above the ellipsoid
            "vel_ned":         f[4:7],
            "quat":            f[7:11],       # body -> NED, scalar first
            "acc_bias_mps2":   f[11:14],
            "gyro_bias_rps":   f[14:17],
            "clk_bias_m":      f[17],
            "clk_drift_mps":   f[18],
            "isb_gal_m":       f[19],
            "isb_bds_m":       f[20],
            "baro_offset_m":   f[21],
            "declination_rad": f[22],
            "field_ut":        f[23],
            "iono":            f[24:32],      # GPS broadcast Klobuchar bytes: alpha0..3, beta0..3
            "iono_gps_day":    f[32],
            "iono_source":     PCX_IONO_SOURCES.get(f[33], str(f[33])),
            "flags":           f[34],
        })
        for flag, bit in PCX_NAV_FLAGS.items():
            rec[flag] = bool(f[34] & bit)
        # #1626 K6: the state's own instant, and the epoch it held part of. A log from before them: None (not
        # known: its state may have been part-way through one too)
        if len(f) > 35:
            rec.update({
                "state_time_us": f[35],       # the filter's last step, at or before filter_time_us (0: not running)
                "epoch_tow_ms":  f[36],       # with mid_epoch: that epoch's GPS time of week, ms
                "epoch_meas":    f[37],       #   its measurements as built
                "epoch_fused":   f[38],       #   of them in the state (the first, in the filter's own order)
                "epoch_stage":   PCX_EPOCH_STAGES.get(f[39], str(f[39])),
            })
        else:
            rec.update({"state_time_us": None, "epoch_tow_ms": None, "epoch_meas": None, "epoch_fused": None,
                        "epoch_stage": None, "mid_epoch": None})
    elif name == "cov":
        hdr = struct.calcsize(FMT_PCX_COV_HDR)
        if len(body) < hdr:
            return None
        first, n, _ = struct.unpack_from(FMT_PCX_COV_HDR, body, 0)
        if len(body) != hdr + 4 * n or first + n > PCX_COV_VALUES:
            return None
        rec.update({"first": first, "values": struct.unpack_from(f"<{n}f", body, hdr)})
    elif name == "survey":
        hdr = struct.calcsize(FMT_PCX_SURVEY_HDR)
        esz = struct.calcsize(FMT_PCX_SURVEY_ENTRY)
        if len(body) < hdr:
            return None
        tracked, settling, corrected, pad_ok, rms_m, pad_offset_m, n = \
            struct.unpack_from(FMT_PCX_SURVEY_HDR, body, 0)
        if len(body) != hdr + esz * n:
            return None
        rec.update({
            "tracked": tracked, "settling": settling, "corrected": corrected,
            "pad_ok": bool(pad_ok), "rms_m": rms_m, "pad_offset_m": pad_offset_m,
            "corrections": [struct.unpack_from(FMT_PCX_SURVEY_ENTRY, body, hdr + esz * i)
                            for i in range(n)],
        })
    else:                                     # eph: 0xD3, 6 bits zero, 10 of length, payload, CRC-24Q
        if len(body) < 6 or body[0] != 0xD3 or (((body[1] & 0x03) << 8) | body[2]) + 6 != len(body):
            return None
        rec["frame"] = body
    return rec


def join_pad_context(recs, launch=0):
    """The decoded PadContext records of a log -> its launch-th launch's pad
    context (from 0), or None if there is no such launch.

    {"cal", "acc", "hg", "ant", "gnss", "clock", "nav", "cov", "survey", "eph_frames", "missing"}: "gnss" the
    receiver model+version this flight flew (PadContextGnss, or None pre-#this); "clock" the
    decoded GnssClockData in force at launch (its record's "line"); "cov" the 19x19
    covariance (symmetric, nested lists) and "survey" the summary with every
    correction, each None unless all its parts arrived (a part of one is not
    it); "eph_frames" each ephemeris that arrived, a whole RTCM3 frame, for a
    replay's RTCM3 parser before the flight's own GNSS_RTCM frames; "missing"
    the kinds not (all) there. A launch's "cal" comes a second before its "nav"
    and the rest after it, so a "cal", or a "nav" where there is one already,
    starts the next launch's.
    """
    launches = []
    for r in recs:
        k = r["kind"]
        if not launches or k == "cal" or (k == "nav" and launches[-1]["nav"] is not None):
            launches.append({"cal": None, "acc": None, "hg": None, "ant": None, "gnss": None, "clock": None,
                             "nav": None, "cov": {}, "survey": {}, "eph": [], "parts": {}})
        cur = launches[-1]
        if k in ("cal", "nav", "acc", "hg", "ant", "gnss"):
            cur[k] = r
        elif k == "clock":
            cur[k] = r["line"]
        elif k == "eph":
            cur["eph"].append(r)
        else:
            cur[k][r["part"]] = r
            cur["parts"][k] = r["parts"]
    if not 0 <= launch < len(launches):
        return None
    cur = launches[launch]
    cov = None
    if cur["cov"] and len(cur["cov"]) == cur["parts"]["cov"]:
        tri = [None] * PCX_COV_VALUES
        for r in cur["cov"].values():
            tri[r["first"]:r["first"] + len(r["values"])] = r["values"]
        if None not in tri and len(tri) == PCX_COV_VALUES:
            cov = [[0.0] * PCX_COV_N for _ in range(PCX_COV_N)]
            k = 0
            for i in range(PCX_COV_N):
                for j in range(i, PCX_COV_N):
                    cov[i][j] = cov[j][i] = tri[k]
                    k += 1
    survey = None
    if cur["survey"] and len(cur["survey"]) == cur["parts"]["survey"]:
        s0 = cur["survey"][0]
        survey = {k: s0[k] for k in ("tracked", "settling", "corrected", "pad_ok", "rms_m", "pad_offset_m")}
        survey["corrections"] = [c for p in sorted(cur["survey"]) for c in cur["survey"][p]["corrections"]]
    out = {"cal": cur["cal"], "acc": cur["acc"], "hg": cur["hg"], "ant": cur["ant"], "gnss": cur["gnss"],
           "clock": cur["clock"], "nav": cur["nav"], "cov": cov, "survey": survey,
           "eph_frames": [r["frame"] for r in cur["eph"]]}
    out["missing"] = [k for k in ("cal", "nav", "cov", "survey") if out[k] is None]
    if cur["eph"] and len(cur["eph"]) < cur["eph"][0]["parts"]:
        out["missing"].append("eph")
    return out


# HeadingFitData (HEADING_FIT_MSG 0x9F), 32 bytes packed: the raw-GNSS filter's
# batch fit of the pad's heading against the GNSS velocity, once for each raw
# epoch it takes in flight (RawGnssShadow, HeadingFit.h). psi_deg is the turn
# about vertical that rights the pad's heading (the pad's heading error is
# -psi_deg); filt_deg the filter's heading less the fit's before any turn; in
# act mode (the "act" flag) the epoch that handed the heading over carries the
# turn it applied (turn_deg, "handed_now"); "rival": another heading far off
# fitted nearly as well, so none was handed over.
FMT_HEADING_FIT = '<I h H h h 2h H H H B B B B H H H'
SIZE_OF_HEADING_FIT = struct.calcsize(FMT_HEADING_FIT)  # 32
HEADING_FIT_FLAGS = {"act": 0x01, "solved": 0x02, "handed_now": 0x04, "handed": 0x08, "rival": 0x10}
HEADING_FIT_NO_SIGMA = 0xFFFF


# The ascent channels' flight record (staging, air start; owner 2026-12-06),
# RocketComputerTypes.h PyroAscentTraceData / PyroAscentSettingsData and
# PyroAscentPolicy.h. Times are the FC's: time_us its micros clock,
# since_launch_ms / since_burnout_ms the flight's as the policy reads them.
#
# PyroAscentTraceData (PYRO_ASCENT_TRACE_MSG 0x71), 46 bytes packed: every
# 100 ms from launch to apogee, and on every pass a channel's phase changes
# ("event"): the IMU's tilt, climb and height, the drag the forecast holds,
# the tilt predicted 3 s ahead (None when not predicted), the largest tilt
# since launch, and each channel's phase and why it ended.
FMT_PYRO_ASCENT_TRACE = '<B I I I B 6f 4B 4B'
SIZE_OF_PYRO_ASCENT_TRACE = struct.calcsize(FMT_PYRO_ASCENT_TRACE)  # 46
PYRO_ASCENT_TRACE_FLAGS = {"imu_healthy": 0x01, "burnout": 0x02, "apogee": 0x04,
                           "restored": 0x08, "event": 0x10}
PYRO_ASCENT_PHASES = {0: "off", 1: "delay", 2: "wait_tilt", 3: "firing", 4: "fired", 5: "locked_out"}
PYRO_ASCENT_CAUSES = {0: None, 1: "delay", 2: "predicted_tilt", 3: "max_delay"}
PYRO_ASCENT_LOCKOUTS = {0: None, 1: "restored_flight", 2: "apogee", 3: "no_attitude",
                        4: "tilt_since_launch", 5: "min_height", 6: "min_climb",
                        7: "config", 8: "tilt_when_it_fires"}


def _finite_or_none(x):
    return None if x != x or x in (float("inf"), float("-inf")) else x


def decode_pyro_ascent_trace(payload):
    """PyroAscentTraceData payload -> record dict, or None if the size or version is wrong.

    "channels" is four dicts: {"phase", "cause" (what made it due, once fired or
    firing), "lockout" (once locked out)}.
    """
    if len(payload) != SIZE_OF_PYRO_ASCENT_TRACE or payload[0] != 1:
        return None
    f = struct.unpack(FMT_PYRO_ASCENT_TRACE, payload)
    flags = f[4]
    rec = {
        "time_us":          f[1],
        "since_launch_ms":  f[2],
        "since_burnout_ms": f[3] if flags & PYRO_ASCENT_TRACE_FLAGS["burnout"] else None,
        "flags":            flags,
        "tilt_deg":         f[5],
        "pred_tilt_deg":    _finite_or_none(f[6]),
        "climb_mps":        f[7],
        "height_m":         f[8],
        "drag_mps2":        f[9],
        "max_tilt_deg":     f[10],
    }
    for name, bit in PYRO_ASCENT_TRACE_FLAGS.items():
        rec[name] = bool(flags & bit)
    phases, whys = f[11:15], f[15:19]
    rec["channels"] = []
    for ph, why in zip(phases, whys):
        name = PYRO_ASCENT_PHASES.get(ph, "unknown")
        rec["channels"].append({
            "phase":   name,
            "cause":   PYRO_ASCENT_CAUSES.get(why) if name in ("firing", "fired") else None,
            "lockout": PYRO_ASCENT_LOCKOUTS.get(why, "unknown") if name == "locked_out" else None,
        })
    return rec


# PyroAscentSettingsData (PYRO_ASCENT_SETTINGS_MSG 0x72), 93 bytes packed, at
# launch (four copies, as the flight settings): the whole PyroConfigFrame the
# FC flies and the forecast's constants. Per channel: enabled, mode, delay_s
# (its trigger value), the tilt when it fires, the since-launch tilt, the
# floors (0 = not given: the firmware then flies its defaults) and delay until
# (until_tilt_deg 0 = off).
FMT_PYRO_ASCENT_SETTINGS = '<B I' + 'BBf' * 4 + '4B' + '4B 4f 4f 4B 4H' + ' 3f'
SIZE_OF_PYRO_ASCENT_SETTINGS = struct.calcsize(FMT_PYRO_ASCENT_SETTINGS)  # 93


def decode_pyro_ascent_settings(payload):
    """PyroAscentSettingsData payload -> {"time_us", "channels": [4 dicts], "forecast_s",
    "forecast_step_s", "drag_tau_s"}, or None if the size or version is wrong."""
    if len(payload) != SIZE_OF_PYRO_ASCENT_SETTINGS or payload[0] != 1:
        return None
    f = struct.unpack(FMT_PYRO_ASCENT_SETTINGS, payload)
    cfg = f[2:14]
    tilt = f[14:18]
    ever = f[18:22]
    minh = f[22:26]
    minc = f[26:30]
    until_tilt = f[30:34]
    until_ms = f[34:38]
    channels = []
    for i in range(4):
        channels.append({
            "channel":           i + 1,
            "enabled":           bool(cfg[3 * i]),
            "mode":              cfg[3 * i + 1],
            "delay_s":           cfg[3 * i + 2],
            "max_tilt_deg":      tilt[i],
            "max_tilt_ever_deg": ever[i],
            "min_height_m":      minh[i],
            "min_climb_mps":     minc[i],
            "until_tilt_deg":    until_tilt[i],
            "until_max_s":       until_ms[i] / 1000.0 if until_tilt[i] else None,
        })
    return {"time_us": f[1], "channels": channels,
            "forecast_s": f[38], "forecast_step_s": f[39], "drag_tau_s": f[40]}


def decode_heading_fit(payload):
    """HeadingFitData payload -> record dict (degrees, m/s^2, m/s), or None if the size is wrong."""
    if len(payload) != SIZE_OF_HEADING_FIT:
        return None
    f = struct.unpack(FMT_HEADING_FIT, payload)
    rec = {
        "time_us":       f[0],
        "psi_deg":       f[1] / 100.0,
        "sigma_deg":     None if f[2] == HEADING_FIT_NO_SIGMA else f[2] / 100.0,
        "filt_deg":      f[3] / 100.0,
        "turn_deg":      f[4] / 100.0,
        "bias_mps2":     (f[5] / 1000.0, f[6] / 1000.0),
        "speed_mps":     f[7] / 100.0,
        "vel_sigma_mps": f[8] / 1000.0,
        "rms":           f[9] / 100.0,
        "n":             f[10],
        "n_cut":         f[11],
        "sats":          f[12],
        "flags":         f[13],
        "vel_us":        f[14],
        "solve_us":      f[15],
        "seed_ms":       f[16],
    }
    for name, bit in HEADING_FIT_FLAGS.items():
        rec[name] = bool(f[13] & bit)
    return rec


# GnssCheckData (GNSS_CHECK_MSG 0x9A), 24 bytes packed (#1508): each receiver
# fix the raw-GNSS shadow judged against the IMU -- from the last fix that
# passed, the IMU's own motion predicts this one; flagged when it is further
# off than its tolerance (the fixes' noise and timing, the IMU's error growing
# with the span). Also: satellites the last raw epoch took as having jumped.
# time_us is the fix's GPS instant on the MCU clock. Report-only on the FC.
FMT_GNSS_CHECK = '<I BBH ffff'
SIZE_OF_GNSS_CHECK = struct.calcsize(FMT_GNSS_CHECK)  # 24
GNSS_CHECK_VERDICTS = {0: "unjudged", 1: "pass", 2: "flagged"}


def decode_gnss_check(payload):
    """GnssCheckData payload -> record dict, or None if the size is wrong."""
    if len(payload) != SIZE_OF_GNSS_CHECK:
        return None
    f = struct.unpack(FMT_GNSS_CHECK, payload)
    return {
        "time_us":     f[0],
        "verdict":     GNSS_CHECK_VERDICTS.get(f[1], str(f[1])),
        "sats_jumped": f[2],
        "span_s":      f[3] * 1e-3,
        "pos_err_m":   f[4],
        "pos_tol_m":   f[5],
        "vel_err_mps": f[6],
        "vel_tol_mps": f[7],
    }


# PyroFaultTripData (PYRO_FAULT_TRIP_MSG 0x94), 13 bytes packed (#1553): time_us
# (OC esp_timer, the LORA_UPLINK_MSG clock — NOT the flight clock), peak_counts
# (INA230 shunt register), trip_index (1-based this boot), held_ms (0 in phase
# 1), reason, source, phase.  Two records per trip: phase 1 when the OC drops
# arm consent, phase 2 when it releases, carrying the peak over the whole hold.
FMT_PYRO_FAULT_TRIP = '<IhHHBBB'
SIZE_OF_PYRO_FAULT_TRIP = struct.calcsize(FMT_PYRO_FAULT_TRIP)  # 13

# OcIdentityData (#1658), 68 bytes: which out computer wrote the log, written
# by the OC itself ~1 Hz while logging. Strings are fixed fields, NUL-padded,
# and not NUL-terminated when full. board_rev_code is board_identity's byte,
# as in FlightSettingsData (flight_report.flight_settings.board_rev_name).
FMT_OC_IDENTITY = '<I BBBB 8s 20s 32s'
SIZE_OF_OC_IDENTITY = struct.calcsize(FMT_OC_IDENTITY)  # 68


def _fixed_str(raw):
    return raw.split(b"\0", 1)[0].decode("utf-8", errors="replace")


def decode_oc_identity(payload):
    """OcIdentityData payload -> dict, or None if the size is wrong.

    Kept out of `records` like the pyro trips: it is on the OC clock and says
    the same thing every second, so it lands in config["oc_identity"] (the
    last one in the log).
    """
    if len(payload) != SIZE_OF_OC_IDENTITY:
        return None
    (time_us, version, network_id, rocket_id, board_rev_code,
     unit_id, unit_name, fw_version) = struct.unpack(FMT_OC_IDENTITY, payload)
    return {
        "time_us":        time_us,
        "version":        version,
        "network_id":     network_id,
        "rocket_id":      rocket_id,
        "board_rev_code": board_rev_code,
        "unit_id":        _fixed_str(unit_id),
        "unit_name":      _fixed_str(unit_name),
        "fw_version":     _fixed_str(fw_version),
    }
# INA230 shunt LSB 2.5 uV across R72 (2 mOhm) = 1.25 mA/count = 800 counts/A.
PYRO_FAULT_COUNTS_PER_A = 800.0
# The shunt register saturates at INT16_MAX: the real current was at least this.
PYRO_FAULT_CLIPPED_COUNTS = 32767
PYRO_FAULT_PHASE_TRIP, PYRO_FAULT_PHASE_RELEASE = 1, 2
PYRO_FAULT_REASONS = {1: "fire test", 2: "flight"}           # ArmConsentPolicy::Reason
PYRO_FAULT_SOURCES = {1: "shunt poll", 2: "INA_ALERT edge", 3: "shunt poll (sustained current)"}
PYRO_FAULT_PHASES = {PYRO_FAULT_PHASE_TRIP: "trip", PYRO_FAULT_PHASE_RELEASE: "release"}


def decode_pyro_fault_trip(payload):
    """PyroFaultTripData payload -> record dict, or None if the size is wrong.

    Kept out of `records`: it is a handful of discrete events on the OC clock,
    not a series on the flight clock, so it lands in config["pyro_fault_trips"]
    and the health section reports it.
    """
    if len(payload) != SIZE_OF_PYRO_FAULT_TRIP:
        return None
    (time_us, peak_counts, trip_index, held_ms,
     reason, source, phase) = struct.unpack(FMT_PYRO_FAULT_TRIP, payload)
    return {
        "time_us":     time_us,
        "peak_counts": peak_counts,
        "peak_a":      peak_counts / PYRO_FAULT_COUNTS_PER_A,
        "clipped":     peak_counts >= PYRO_FAULT_CLIPPED_COUNTS,
        "trip_index":  trip_index,
        "held_ms":     held_ms,
        "reason":      reason,
        "reason_name": PYRO_FAULT_REASONS.get(reason, f"?{reason}"),
        "source":      source,
        "source_name": PYRO_FAULT_SOURCES.get(source, f"?{source}"),
        "phase":       phase,
        "phase_name":  PYRO_FAULT_PHASES.get(phase, f"?{phase}"),
    }

# SupplyStatusData (SUPPLY_STATUS_MSG 0x70), 42 bytes packed (#1409), written by
# the out computer once a second and at once when PG_RAIL or VBUCK_OK changes.
# time_us is the OC clock (the LORA_UPLINK_MSG one), not the flight clock. The
# prev_* fields are the run before this boot, from the RTC latch, and repeat in
# every record of the boot; prev_flags bit 7 says they are real.
FMT_SUPPLY_STATUS = '<I BBBB H HH BB IIIII HHH'
SIZE_OF_SUPPLY_STATUS = struct.calcsize(FMT_SUPPLY_STATUS)  # 42
SUPPLY_STATUS_FIELDS = (
    "time_us", "version", "cause", "lines", "holdup_state", "scap_mv",
    "pg_rail_falls", "vbuck_ok_falls", "reset_reason", "prev_flags",
    "pg_rail_fall_age_ms", "vbuck_ok_fall_age_ms", "prev_run_ms",
    "prev_pg_rail_lead_ms", "prev_vbuck_ok_lead_ms",
    "prev_pg_rail_falls", "prev_vbuck_ok_falls", "prev_scap_mv",
)
SUPPLY_SCAP_NONE = 0xFFFF
SUPPLY_MS_NONE = 0xFFFFFFFF
SUPPLY_CAUSE_PG_RAIL, SUPPLY_CAUSE_VBUCK_OK = 1 << 0, 1 << 1
SUP_PG_RAIL_WIRED, SUP_PG_RAIL_HIGH = 1 << 0, 1 << 1
SUP_VBUCK_OK_WIRED, SUP_VBUCK_OK_HIGH = 1 << 2, 1 << 3
SUP_SCAP_SENSE, SUP_SCAP_FROM_FC = 1 << 4, 1 << 5
SUP_PREV_VALID = 1 << 7
# The hold-up verdict (holdup_policy::State, the BLE "hu" value).
HOLDUP_STATES = {0: "none", 1: "charging", 2: "charged", 3: "NOT CHARGING",
                 4: "no reading", 5: "NOT FITTED"}
# esp_reset_reason_t (ESP-IDF esp_system.h): how the run before the boot ended.
ESP_RESET_REASONS = {0: "unknown", 1: "power-on", 2: "external pin", 3: "software restart",
                     4: "panic", 5: "interrupt watchdog", 6: "task watchdog",
                     7: "watchdog", 8: "deep sleep", 9: "brownout", 10: "SDIO",
                     11: "USB", 12: "JTAG", 13: "eFuse error", 14: "power glitch",
                     15: "CPU lock-up"}


def _ms_or_none(v):
    return None if v == SUPPLY_MS_NONE else v


def _scap_v(mv):
    return None if mv == SUPPLY_SCAP_NONE else mv / 1000.0


def decode_supply_status(payload):
    """SupplyStatusData payload -> record dict, or None if the size is wrong.

    Kept out of `records` like the pyro trips: it is on the OC clock, so it
    lands in config["supply_status"] and the health section reports it. A
    line the board does not wire reads None, not low; ages and leads with no
    fall behind them read None.
    """
    if len(payload) != SIZE_OF_SUPPLY_STATUS:
        return None
    f = dict(zip(SUPPLY_STATUS_FIELDS, struct.unpack(FMT_SUPPLY_STATUS, payload)))
    lines, prev = f["lines"], f["prev_flags"]
    prev_valid = bool(prev & SUP_PREV_VALID)

    def level(bits, wired, high):
        return bool(bits & high) if bits & wired else None

    rec = {
        "time_us":         f["time_us"],
        "version":         f["version"],
        "cause":           f["cause"],
        "pg_rail_changed":  bool(f["cause"] & SUPPLY_CAUSE_PG_RAIL),
        "vbuck_ok_changed": bool(f["cause"] & SUPPLY_CAUSE_VBUCK_OK),
        "lines":           lines,
        "pg_rail_high":    level(lines, SUP_PG_RAIL_WIRED, SUP_PG_RAIL_HIGH),
        "vbuck_ok_high":   level(lines, SUP_VBUCK_OK_WIRED, SUP_VBUCK_OK_HIGH),
        "scap_sensed":     bool(lines & SUP_SCAP_SENSE),
        "scap_from_fc":    bool(lines & SUP_SCAP_FROM_FC),
        "scap_v":          _scap_v(f["scap_mv"]),
        "holdup_state":    f["holdup_state"],
        "holdup_name":     HOLDUP_STATES.get(f["holdup_state"], f"?{f['holdup_state']}"),
        "pg_rail_falls":   f["pg_rail_falls"],
        "vbuck_ok_falls":  f["vbuck_ok_falls"],
        "pg_rail_fall_age_ms":  _ms_or_none(f["pg_rail_fall_age_ms"]),
        "vbuck_ok_fall_age_ms": _ms_or_none(f["vbuck_ok_fall_age_ms"]),
        "reset_reason":    f["reset_reason"],
        "reset_name":      ESP_RESET_REASONS.get(f["reset_reason"], f"?{f['reset_reason']}"),
        "prev_valid":      prev_valid,
        "prev":            None,
    }
    if prev_valid:
        rec["prev"] = {
            "run_ms":           f["prev_run_ms"],
            "pg_rail_high":     level(prev, SUP_PG_RAIL_WIRED, SUP_PG_RAIL_HIGH),
            "vbuck_ok_high":    level(prev, SUP_VBUCK_OK_WIRED, SUP_VBUCK_OK_HIGH),
            "pg_rail_wired":    bool(prev & SUP_PG_RAIL_WIRED),
            "vbuck_ok_wired":   bool(prev & SUP_VBUCK_OK_WIRED),
            "pg_rail_falls":    f["prev_pg_rail_falls"],
            "vbuck_ok_falls":   f["prev_vbuck_ok_falls"],
            "pg_rail_lead_ms":  _ms_or_none(f["prev_pg_rail_lead_ms"]),
            "vbuck_ok_lead_ms": _ms_or_none(f["prev_vbuck_ok_lead_ms"]),
            "scap_v":           _scap_v(f["prev_scap_mv"]),
        }
    return rec


# FlightSnapshotData (SNAPSHOT_MSG 0xD2), 224 bytes packed — the FC's periodic
# crash-recovery state, sent to the OC at 10 Hz through INFLIGHT and logged.
# RocketComputerTypes.h:3297.  Every shipped version is 224 bytes: v3 reclaimed
# two pad bytes for the board->rocket orientation, v4 reclaimed a third for
# sim_flight, and v5 reclaimed ekf_euler's twelve bytes IN PLACE for the flight
# maxima (#1154 item 9) — so `version` gates MEANING, not layout, and older
# frames are decoded with the reclaimed fields as None rather than as zeros.
# The struct is deliberately never grown: sizeof(FlightSnapshotData) IS
# MAX_PAYLOAD on the wire, so a bigger snapshot would move the I2S frame size
# on every board at once.
FMT_SNAPSHOT = ('<I BBBB III BBBBB BBB f ddd BBBB 3d 3f 4f 3f 3f 15f I 3f 4h I')
SNAPSHOT_LEN = 224
SNAPSHOT_MAGIC = 0xF1A75A7E
# FlightSnapshotData.gnss_admission low nibble (GnssAscentGate.h): whether GNSS
# altitude + vertical velocity were feeding the EKF (and GNSS the apogee vote)
# at this snapshot and, once admitted, on what evidence.  Horizontal GNSS is
# always fused.
SNAPSHOT_GNSS_ADMISSION = {
    1: "pad",
    2: "held_out",
    3: "admitted_baro_agreed",
    4: "admitted_filter_agreed",
    5: "admitted_baro_stuck",
    6: "admitted_above_baro",    # the barometer lost to altitude (#1707)
    7: "admitted_imu_agreed",    # agreed with the IMU's own height (#1707)
    8: "admitted_no_reference",  # barometer dead, IMU failed: taken as is (#1707)
}
# The EKF's 15 error states, in P_diag order (TR_GpsInsEKF.cpp:96-108): position,
# velocity, attitude, accel bias, gyro bias — three each.  Named here so the
# covariance diagonal arrives as fifteen meaningful channels rather than p[0..14].
SNAPSHOT_P_NAMES = (
    "p_pos_n", "p_pos_e", "p_pos_d",
    "p_vel_n", "p_vel_e", "p_vel_d",
    "p_att_x", "p_att_y", "p_att_z",
    "p_abias_x", "p_abias_y", "p_abias_z",
    "p_gbias_x", "p_gbias_y", "p_gbias_z",
)
# FlightStabilizationTelemData (FLIGHT_STABILIZATION_TELEM_MSG 0xCA). Current 19-byte layout:
#   time_us, accel_cmd_n/e (m/s² ×100), lateral_offset (cm), los_angle (deg ×100),
#   closing_vel (m/s ×100), pitch_fin_cmd/yaw_fin_cmd (deg ×100), guid_flags.
# Legacy 15-byte logs have the same first five i16 (under misleading old names)
# but NO fin-command fields — they are decoded as None.
FMT_FLIGHT_STABILIZATION_19 = '<I hhhhhhh B'
FMT_FLIGHT_STABILIZATION_15 = '<I hhhhh B'  # legacy: time, accel_n, accel_e, lateral, los, closing, flags
FMT_FIN_STATUS = '<I hhhh HHHH B B'  # time, 4 fin cmds, 4 pulses, flags, version
FMT_FLIGHT_STABILIZATION_ID = '<I H hhhhhh 4h 4H H hh B H B'  # time, qbar, v/alpha/beta/p/q/r, fins, pulses, gain, target, law, flags, version
GUID_FLAG_ACTIVE  = (1 << 0)
GUID_FLAG_BURNOUT = (1 << 1)
# On ACTIVE frames bits 2-7 are saturation state, not the reason bits:
#   bits 2-5 fin 1..4 mixer clamp mask, bit 6 accel command at max, bit 7 any
#   physical servo/fin stop.  On non-active status frames bits 2-7 are the
#   GF_* reasons below; the two streams are disjoint.
GUID_FLAG_ACTIVE_FIN_SAT_SHIFT = 2
GUID_FLAG_ACTIVE_ACCEL_SAT = (1 << 6)
GUID_FLAG_ACTIVE_PHYS_SAT = (1 << 7)
# Why flight stabilization is not steering (GF_* in flight_computer/main/flight_stabilization_gate_policy.h).
# Frames with ACTIVE clear are the ~10 Hz status stream sent while flight stabilization is
# enabled in flight but not steering; their command fields are 0.  Older logs
# never set these bits and never sent status frames.
GUID_FLAG_REASONS = {
    "tilt_latched": (1 << 2),   # tilt-limit latch tripped (for the flight)
    "too_slow":     (1 << 3),   # speed at or below the flight stabilization floor
    "ekf_not_ok":   (1 << 4),   # filter never initialised, or not healthy
    "no_origin":    (1 << 5),   # no datum, or no launch origin (e.g. after a reboot)
    "no_heading":   (1 << 6),   # heading or frame not trusted at launch (for the flight): the magnetometer
                                #   not healthy, or AUTO's exact rotation (a mount off its axis, a rail past 20 deg, #1785)
    "fins_held":    (1 << 7),   # roll delay, speed gate, reboot settle, stale IMU, or past the eject
}

SYNC = b'\xAA\x55\xAA\x55'

# Rocket state names
ROCKET_STATES = {
    0: "INIT",
    1: "READY",
    2: "PRELAUNCH",
    3: "INFLIGHT",
    4: "LANDED",
}

# NonSensor flags — keep in sync with TR_RocketComputerTypes/RocketComputerTypes.h
# (NSF_* constants).  Bit 7 is currently unused on the firmware side; an old
# Python-only NSF_PYRO2_ARMED definition mapped there was stale (the new-PCB
# wire format has a single global PYRO_ARM bit at 6 + per-channel state in
# the pyro_status byte).
NSF_ALT_LANDED  = (1 << 0)
NSF_ALT_APOGEE  = (1 << 1)
NSF_VEL_APOGEE  = (1 << 2)
NSF_LAUNCH      = (1 << 3)
NSF_BURNOUT     = (1 << 4)
NSF_FLIGHT_STABILIZATION    = (1 << 5)
NSF_PYRO_ARMED  = (1 << 6)

# apogee_flags byte (NonSensorData, #142/#143)
NSF2_GPS_APOGEE       = (1 << 0)
NSF2_PITCH_APOGEE     = (1 << 1)
NSF2_MASTER_APOGEE    = (1 << 2)
NSF2_REBOOT_RECOVERY  = (1 << 3)
NSF2_FLIGHT_STABILIZATION_ENABLED = (1 << 4)
NSF2_ORIENT_THRUST_MISMATCH = (1 << 5)
NSF2_FC_IMU_DROP      = (1 << 6)  # #474: FC loop stalled -> ISM6 queue overflow (sticky)
NSF2_DEPLOYED         = (1 << 7)  # recovery deployment detected (sticky)

# Pyro status byte bits — paired (CONT, FIRED) per channel.  Layout must match
# the PSF_* constants in TR_RocketComputerTypes/RocketComputerTypes.h.  An
# older Python definition grouped all CONTs and FIREDs by type (PSF_CH2_CONT
# = 1<<1, PSF_CH1_FIRED = 1<<2, …) which is the opposite of the firmware:
# pyro1_fired showed up as pyro2_cont in reports and pyro1_fired stayed False
# even though the FC had fired the channel.  Fixed.
PSF_CH1_CONT  = (1 << 0)
PSF_CH1_FIRED = (1 << 1)
PSF_CH2_CONT  = (1 << 2)
PSF_CH2_FIRED = (1 << 3)
PSF_CH3_CONT  = (1 << 4)
PSF_CH3_FIRED = (1 << 5)
PSF_CH4_CONT  = (1 << 6)
PSF_CH4_FIRED = (1 << 7)

# ---------- Sensor health scorecard (#303) ----------
# 2 bits per subsystem (SensorHealthState) inside the uint32
# NonSensorData.sensor_health, carried from the 48-byte wire format on.  Keep the
# shifts in sync with SH_*_SHIFT in
# tinkerrocket-idf/components/TR_RocketComputerTypes/RocketComputerTypes.h:1716-1757.
#
# The word was decoded off the wire from the day the 48-byte format landed and then
# dropped on the floor: it is field index 17 of FMT_NONSENSOR_48/_50/_52 and the
# unpack below read 15, 16, 18 and 19 straight past it.  It is the flight
# computer's own verdict on every subsystem — the one field that says what the FC
# *thought* was wrong — so it is split out here rather than left for each caller to
# shift by hand.
SH_NA, SH_OK, SH_DEGRADED, SH_BAD = 0, 1, 2, 3
SH_STATE_NAMES = {SH_NA: "n/a", SH_OK: "ok", SH_DEGRADED: "degraded", SH_BAD: "bad"}
# record-dict key -> bit shift.  Order is the firmware's, so anything walking this
# dict lists the subsystems the way the operator's pre-launch card does.
SH_FIELDS = {
    "health_baro":    0,
    "health_imu":     2,
    "health_ekf":     4,   # init + isHealthy + covariance converged
    "health_mag":     6,
    "health_gnss":    8,   # fix health
    "health_batt":   10,   # OC-owned, from POWERData
    # Config-GATED: SH_NA = channel not configured for this flight.  OK =
    # continuity present, DEGRADED = configured but not yet tested, BAD =
    # configured, tested, open.  This is the set that feeds the operator's
    # go/no-go, which is why an unconfigured channel reads n/a rather than open.
    "health_pyro1":  12,
    "health_pyro2":  14,
    "health_pyro3":  16,
    "health_pyro4":  18,
    # #281/#278 — BAD means the NAND will not record the flight.
    "health_storage": 20,
    # #557: DISTINCT from health_gnss.  This reports that the FC committed to the
    # baro+IMU-only EKF path, so there is no absolute position at all.  SH_BAD =
    # degraded mode active, SH_NA = normal.  It does not say why: the module failed
    # bring-up, or (since #1762) a working one gave no usable fix.
    # FcStatus.no_gnss_why does.
    "health_gnss_absent": 22,
    # Bench 2026-08-17: MEASURED continuity, reported for every channel whether or
    # not it is configured — the ungated twin of health_pyroN above.  SH_NA = never
    # tested this session, OK = continuity, BAD = tested and open; DEGRADED unused.
    # All four n/a together means the log predates the field, in which case fall
    # back to health_pyroN.  Do NOT rewrite one from the other: the gated pair
    # answers "is this flight's deployment train ready", these answer "what did the
    # wire actually measure".
    "health_pyro1_meas": 24,
    "health_pyro2_meas": 26,
    "health_pyro3_meas": 28,
    "health_pyro4_meas": 30,
}


def sh_get(word, shift):
    """One 2-bit SensorHealthState out of a sensor_health word."""
    return (word >> shift) & 0x3


# ---------- Board→rocket orientation ----------
# Names for the 24 discrete mounting codes (TR_Orientation): which board
# axis points at the nose + quarter-turn clocking about the nose.
def b2r_code_name(code):
    if code is None:
        return "+X (default)"
    axes = ["+X", "-X", "+Y", "-Y", "+Z", "-Z"]
    if not (0 <= code < 24):
        return f"? ({code})"
    name = axes[code // 4]
    clock = (code % 4) * 90
    return name if clock == 0 else f"{name} r{clock}"


def quat_to_matrix(q):
    """Scalar-first unit quaternion → row-major 3x3 rotation (list of rows)."""
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-9:
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    w, x, y, z = w / n, x / n, y / n, z / n
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ]


# ---------- CRC-16 (Rob Tillaart CRC library defaults) ----------
def _build_crc16_table(poly=0x8001):
    table = []
    for i in range(256):
        crc = i << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = (crc << 1) ^ poly
            else:
                crc = crc << 1
            crc &= 0xFFFF
        table.append(crc)
    return table

_CRC16_TABLE = _build_crc16_table()

def crc16(data: bytes, init=0x0000) -> int:
    """CRC-16: poly=0x8001, init=0x0000, no reflection. Table-accelerated."""
    crc = init
    for byte in data:
        crc = _CRC16_TABLE[((crc >> 8) ^ byte) & 0xFF] ^ ((crc << 8) & 0xFFFF)
    return crc


# ---------- Sensor decoding helpers ----------

def decode_bmp585_pressure(press_q6):
    """Decode BMP585 pressure from Q6 uint32 to Pa."""
    return float(press_q6) / 64.0

def decode_bmp585_temp(temp_q16):
    """Decode BMP585 temperature from Q16 int32 to °C."""
    return float(temp_q16) / 65536.0

def decode_mmc_centered(raw_u32, offset_counts=0):
    """Center an 18-bit MMC5983MA raw reading, take off its hard-iron offset
    (centered counts, the flight's PCX_CAL mmc_offset_counts) and convert to
    µT, as SensorConverter::convertMMC5983MAData does."""
    raw18 = raw_u32 & 0x3FFFF
    centered = raw18 - 131072 - offset_counts
    return centered * MMC_UT_PER_COUNT

def decode_voltage(raw_u16):
    """Decode battery voltage from uint16 to V."""
    return (float(raw_u16) / 65535.0) * 10.0

def decode_current(raw_i16):
    """Decode battery current from int16 to mA."""
    return (float(raw_i16) / 32767.0) * 10000.0

def is_lifepo4(raw_i16):
    """A negative raw charge says the pack is a LiFePO4 one (BatteryType.h):
    -1, or -2 on a board that does not start on one."""
    return raw_i16 < 0

def decode_soc(raw_i16):
    """Decode battery SOC from int16 to %. A LiFePO4 pack logs none: NaN."""
    if is_lifepo4(raw_i16):
        return float("nan")
    return (float(raw_i16) * 150.0 / 32767.0) - 25.0

def pressure_to_altitude(p_pa, p0=101325.0):
    """Barometric altitude from pressure (Pa) using ISA model. Returns m."""
    if p_pa <= 0 or p0 <= 0:
        return 0.0
    return 44330.0 * (1.0 - (p_pa / p0) ** (1.0 / 5.255))


# ---------- Binary parser ----------
# #1800: FcStatus v3's counts, each since the flight computer's boot
FC_DROP_FIELDS = (
    ("i2s_drops", "records the I2S queue refused"),
    ("i2s_send_fails", "records the I2S sender failed to write"),
    ("gnss_frame_drops", "GNSS frames the receiver's driver lost"),
    ("raw_rec_drops", "raw-GNSS filter records the queue refused"),
)
FC_TIME_WRAP_US = 1 << 32


def fc_log_loss_steps(rows, merge_s=1.0):
    """Where FcStatus v3's drop counts step: (t0_us, t1_us, field, before, after), one per run of steps of
    a field no more than merge_s apart. before is None for a count already above 0 at the log's first frame
    (lost before it). The flight computer's reboot starts its counts over: its time going back (other than
    the uint32 wrap, ~71.6 min after its boot) or a count going down. After one, a count above 0 is a step
    from 0, and no run continues across it. v1 and v2 rows (no counts) are skipped."""
    steps = []
    last = {}
    open_run = {}   # field -> index in steps of its run still open
    last_t = None
    for r in rows:
        t = r["time_us"]
        rebooted = False
        if last_t is not None and t < last_t:
            # back in time: the uint32 wrap if it was near the top and is now near 0, else a reboot
            rebooted = not (last_t > FC_TIME_WRAP_US * 3 // 4 and t < FC_TIME_WRAP_US // 4)
        wrapped = last_t is not None and t < last_t and not rebooted
        last_t = t
        if rebooted:
            open_run.clear()
        for field, _ in FC_DROP_FIELDS:
            v = r.get(field)
            if v is None:
                continue
            p = last.get(field)
            last[field] = v
            if p is None:
                if v:
                    steps.append([t, t, field, None, v])
                open_run.pop(field, None)
                continue
            if rebooted or v < p:   # the FC rebooted: its counts start over
                p = 0
                open_run.pop(field, None)
            if v == p:
                continue
            i = open_run.get(field)
            if (i is not None and steps[i][3] is not None and not wrapped and t >= steps[i][1]
                    and (t - steps[i][1]) * 1e-6 <= merge_s):
                steps[i][1] = t
                steps[i][4] = v
            else:
                steps.append([t, t, field, p, v])
                open_run[field] = len(steps) - 1
    return [tuple(s) for s in steps]


def print_fc_log_losses(rows):
    have = [r for r in rows if r.get("i2s_drops") is not None]
    if not have:
        return
    names = dict(FC_DROP_FIELDS)
    steps = fc_log_loss_steps(have)
    print("  Flight computer log losses (FcStatus v3, #1800):")
    if not steps:
        print("    none: no record or GNSS frame lost on the flight computer's side")
    for t0, t1, field, before, after in steps:
        if before is None:
            print(f"    {t0 * 1e-6:10.3f} s  {names[field]}: {after:,} before the log's first status frame")
        else:
            span = f"{t0 * 1e-6:10.3f} s" if t1 == t0 else f"{t0 * 1e-6:10.3f}-{t1 * 1e-6:.3f} s"
            print(f"    {span}  {names[field]}: +{after - before:,} ({after:,} since boot)")
    print()


def parse_binary_file(filepath):
    """
    Parse a binary log file from the TinkerRocket Mini (OutComputer).

    Returns:
        records: dict mapping sensor name to list of parsed dicts
        stats:   dict with parsing statistics
        config:  dict with sensor configuration from OUT_STATUS_QUERY
    """
    with open(filepath, 'rb') as f:
        data = f.read()

    file_size = len(data)
    records = {
        "GNSS":           [],
        "GNSS_SAT":       [],
        "GNSS_SAT_L5":    [],   # 0x74 a raw receiver's L5 band, 1 Hz on the ground (GNSS_SAT then holds its L1 band)
        "GNSS_RTCM":      [],   # 0x95 the receiver's raw frame parts (RTCM3 or SBF); join_gnss_rtcm() reassembles
        "RawGnssEkf":     [],   # 0x96 the raw-GNSS shadow filter, 10 Hz (#1600)
        "PadCalStatus":   [],   # 0x99 the pad calibration's progress, 1 Hz on the ground (#1600 phase 5)
        "RawNavStatus":   [],   # 0x75 how GNSS feeds the raw-GNSS filter, 1 Hz on the ground
        "GnssCheck":      [],   # 0x9A each receiver fix against the IMU, 10 Hz (#1508)
        "RawGnssAtt":     [],   # 0x9B the raw-GNSS filter's attitude 1-sigma and IMU biases, 10 Hz
        "ImuTemp":        [],   # 0x9C the IMU's die temperature, 1 Hz
        "GnssClock":      [],   # 0x9D the GPS-to-MCU clock line each time it moves, ~1 Hz
        "PadContext":     [],   # 0x9E the pad, once after launch; join_pad_context() puts a launch's together
        "HeadingFit":     [],   # 0x9F the heading from thrust, each fit, ~1 Hz in flight
        "PyroAscentTrace": [],  # 0x71 the ascent channels' record, 10 Hz launch to apogee + each phase change
        "FcStatus":       [],   # 0x92 FcStatusData (#1154 item 4) — appended below; was never initialised
        "ISM6HG256":      [],
        "BMP585":         [],
        "MMC5983MA":      [],
        "IIS2MDC":        [],
        "NonSensor":      [],
        "POWER":          [],
        "LogBufferStats": [],
        "FlightStabilization":       [],
        "FinStatus":      [],
        "FlightStabilizationID": [],
        "Snapshot":       [],
    }

    config = {
        "low_g_fs_g":    ISM6_LOW_G_FS_G,
        "high_g_fs_g":   ISM6_HIGH_G_FS_G,
        "gyro_fs_dps":   ISM6_GYRO_FS_DPS,
        "ism6_rot_z_deg": ISM6_ROT_Z_DEG,
        "mmc_rot_z_deg":  MMC_ROT_Z_DEG,
        "iis2mdc_rot_z_deg": IIS2MDC_ROT_Z_DEG,
        # I2C-mag count scale.  None = pre-v6 log, which never says its chip;
        # the big board's IIS2MDC is assumed (every pre-v6 log came from one).
        "mag_type": None,
        "mag_ut_per_lsb": IIS2MDC_UT_PER_LSB,
        "hg_bias": (0.0, 0.0, 0.0),
        # Board→rocket mounting orientation (OutStatusQueryData v3+).
        # None = identity (board +X toward the nose, pre-v3 logs).
        "b2r_code": None,
        # #837 item 6: GNSS high-perf-clock OTP state (FlightSettingsData
        # v7+).  None on older logs — the state existed at boot and was
        # never written down, which is what made the question unanswerable.
        "gnss_otp_state": None,
        "gnss_otp_state_name": None,
        # Roll-control speed gate that flew, m/s (FlightSettingsData v8+).
        # None on older logs, which had no speed gate at all — so None and 0.0
        # mean the same thing for those flights.
        "roll_min_speed_mps": None,
        "b2r_mode": None,
        "b2r_quat": None,
        # Every FlightSettingsData payload, verbatim and in log order.
        # flight_report/flight_settings.py decodes the whole struct (all
        # versions) for the report's Settings section: the frame is the log's
        # own record of what the vehicle was told to do, and the sidecar .json
        # is only the app's rendering of this same frame.
        "flight_settings_frames": [],
        # The launch ConfigReportData snapshot(s), verbatim.  Logged by the out
        # computer at the launch-logging edge; it carries the fin layout and the
        # full FlightStabilizationConfigData that FlightSettingsData does not.  Decoded by
        # flight_report/config_report.py.  Empty on logs before this record.
        "config_report_frames": [],
        # #2210: every radio frame the rocket recorded as sent (LORA_MSG),
        # verbatim and in log order.  Their headers say which rocket on which
        # network this is, and a v8 SLOW frame its flight ID, which is how the
        # report tells which base station log is of this flight
        # (flight_report/radio_logs.py).  Empty on logs before the record.
        "lora_frames": [],
        # #1553: decoded PYRO_FAULT_TRIP_MSG records, in log order (OC clock).
        "pyro_fault_trips": [],
        # Staging / air start: what the ascent channels flew with (the first
        # PYRO_ASCENT_SETTINGS_MSG record), or None on a flight with none.
        "pyro_ascent_settings": None,
        # #1658: the out computer that wrote the log (the last OC_IDENTITY_MSG),
        # or None for a log written before the firmware recorded it.
        "oc_identity": None,
        # #2054: decoded PCX_GNSS records (the receiver that flew), in log order:
        # a restart in flight writes another, and starts the FC clock again, so
        # the time-sorted PadContext records can put the later one first.
        "gnss_receivers": [],
        # #1409: decoded SUPPLY_STATUS_MSG records, in log order (OC clock).
        "supply_status": [],
    }

    stats = {
        "file_size": file_size,
        "total_frames": 0,
        "good_crc": 0,
        "bad_crc": 0,
        "type_counts": {},
        # #752: snapshot frames refused by the magic or CRC gate, and frames
        # whose length no shipped version matches. Per file, in stats, rather
        # than a module counter — the CLI parses a directory in one process and
        # a global would attribute one flight's corruption to the next.
        "snapshot_rejects": {"magic": 0, "crc": 0, "len": 0},
    }

    # We'll collect raw ISM6 data and apply conversion after parsing,
    # because the full-scale config may appear in an OUT_STATUS_QUERY frame.
    ism6_raw = []
    config_seen = False

    pos = 0
    while pos < file_size - 8:
        idx = data.find(SYNC, pos)
        if idx == -1:
            break
        pos = idx + 4

        if pos + 2 > file_size:
            break

        msg_type = data[pos]
        msg_len = data[pos + 1]
        pos += 2

        # Validate known types (int = exact size, tuple = any listed size)
        if msg_type in MSG_EXPECTED_LEN:
            expected = MSG_EXPECTED_LEN[msg_type]
            if expected is not None:
                valid = expected if isinstance(expected, tuple) else (expected,)
                if msg_len not in valid:
                    pos -= 1
                    continue

        if pos + msg_len + 2 > file_size:
            break

        payload = data[pos:pos + msg_len]

        # CRC (big-endian)
        crc_hi = data[pos + msg_len]
        crc_lo = data[pos + msg_len + 1]
        crc_received = (crc_hi << 8) | crc_lo
        crc_data = bytes([msg_type, msg_len]) + payload
        crc_computed = crc16(crc_data)

        stats["total_frames"] += 1

        if crc_received != crc_computed:
            stats["bad_crc"] += 1
            continue

        stats["good_crc"] += 1
        type_name = MSG_NAMES.get(msg_type, f"0x{msg_type:02X}")
        stats["type_counts"][type_name] = stats["type_counts"].get(type_name, 0) + 1

        # FlightSettingsData: pull the one field post-flight analysis needs from
        # it directly (#837 item 6).  The frame is not otherwise decoded here —
        # the apps own that — but the GNSS OTP clock state is a per-flight FACT
        # that until v7 existed nowhere in the record.  version @4, state @219.
        if msg_type == MSG_FLIGHT_SETTINGS:
            config["flight_settings_frames"].append(bytes(payload))
        if msg_type == MSG_CONFIG_REPORT:
            config["config_report_frames"].append(bytes(payload))
        if msg_type == MSG_LORA:
            config["lora_frames"].append(bytes(payload))
        if msg_type == MSG_FLIGHT_SETTINGS and msg_len >= 220:
            fs_version = payload[4]
            if fs_version >= 7:
                config["gnss_otp_state"] = payload[219]
                config["gnss_otp_state_name"] = GNSS_OTP_STATES.get(
                    payload[219], f"?{payload[219]}")
            # v8 roll-control speed gate @220, deci-m/s.  Same reason as the OTP
            # state: it decides whether the fins were allowed to move at all
            # early in the flight, and pre-v8 it existed nowhere in the record.
            if fs_version >= 8 and msg_len >= 222:
                config["roll_min_speed_mps"] = (
                    int.from_bytes(payload[220:222], "little") / 10.0)

        pos += msg_len + 2

        try:
            if msg_type == MSG_OUT_STATUS_QUERY:
                if msg_len >= 16:
                    fields = struct.unpack(FMT_STATUS_QUERY, payload[:16])
                    config["low_g_fs_g"]  = fields[0]
                    config["high_g_fs_g"] = fields[1]
                    config["gyro_fs_dps"] = fields[2]
                    config["ism6_rot_z_deg"] = fields[3] / 100.0
                    config["mmc_rot_z_deg"]  = fields[4] / 100.0
                    fmt_ver = fields[5]
                    if fmt_ver >= 2:
                        config["hg_bias"] = (
                            fields[6] / 100.0,
                            fields[7] / 100.0,
                            fields[8] / 100.0,
                        )
                    if fmt_ver >= 3 and msg_len >= 26:
                        b2r = struct.unpack(FMT_STATUS_QUERY_B2R, payload[16:26])
                        config["b2r_code"] = b2r[0]
                        config["b2r_mode"] = b2r[1]
                        config["b2r_quat"] = (b2r[2] / 10000.0, b2r[3] / 10000.0,
                                              b2r[4] / 10000.0, b2r[5] / 10000.0)
                    if fmt_ver >= 4 and msg_len >= 28:
                        # v4 (#204): per-chip IIS2MDC sensor→board rotation
                        config["iis2mdc_rot_z_deg"] = struct.unpack("<h", payload[26:28])[0] / 100.0
                    if fmt_ver >= 6 and msg_len >= 42:
                        # v6: which chip is behind the IIS2MDC-named stream —
                        # keys the count→µT scale (bytes 28..40 are the v5
                        # flight-stabilization-target echo, not parsed here)
                        config["mag_type"] = payload[41]
                        config["mag_ut_per_lsb"] = MAG_UT_PER_LSB_BY_TYPE.get(
                            payload[41], IIS2MDC_UT_PER_LSB)
                    config_seen = True

            elif msg_type == MSG_GNSS:
                fields = struct.unpack(FMT_GNSS, payload)
                records["GNSS"].append({
                    "time_us":   fields[0],
                    "year":      fields[1],
                    "month":     fields[2],
                    "day":       fields[3],
                    "hour":      fields[4],
                    "minute":    fields[5],
                    "second":    fields[6],
                    "milli_sec": fields[7],
                    "fix_mode":  fields[8],
                    "num_sats":  fields[9],
                    "pdop":      fields[10] / 10.0,
                    "lat":       fields[11] * 1e-7,
                    "lon":       fields[12] * 1e-7,
                    "alt_m":     fields[13] / 1000.0,
                    "vel_e":     fields[14] / 1000.0,
                    "vel_n":     fields[15] / 1000.0,
                    "vel_u":     fields[16] / 1000.0,
                    "h_acc_m":   fields[17],
                    "v_acc_m":   fields[18],
                })

            elif msg_type == MSG_GNSS_SAT or msg_type == MSG_GNSS_SAT_L5:
                rec = decode_gnss_sat(payload)
                if rec is not None:
                    records["GNSS_SAT_L5" if msg_type == MSG_GNSS_SAT_L5 else "GNSS_SAT"].append(rec)

            elif msg_type == MSG_GNSS_RTCM:
                rec = decode_gnss_rtcm(payload)
                if rec is not None:
                    records["GNSS_RTCM"].append(rec)

            elif msg_type == MSG_RAW_GNSS_EKF:
                rec = decode_raw_gnss_ekf(payload)
                if rec is not None:
                    records["RawGnssEkf"].append(rec)

            elif msg_type == MSG_RAW_NAV_STATUS:
                rec = decode_raw_nav_status(payload)
                if rec is not None:
                    records["RawNavStatus"].append(rec)

            elif msg_type == MSG_PAD_CAL_STATUS:
                rec = decode_pad_cal_status(payload)
                if rec is not None:
                    records["PadCalStatus"].append(rec)

            elif msg_type == MSG_GNSS_CHECK:
                rec = decode_gnss_check(payload)
                if rec is not None:
                    records["GnssCheck"].append(rec)

            elif msg_type == MSG_RAW_GNSS_ATT:
                rec = decode_raw_gnss_att(payload)
                if rec is not None:
                    records["RawGnssAtt"].append(rec)

            elif msg_type == MSG_IMU_TEMP:
                rec = decode_imu_temp(payload)
                if rec is not None:
                    records["ImuTemp"].append(rec)

            elif msg_type == MSG_GNSS_CLOCK:
                rec = decode_gnss_clock(payload)
                if rec is not None:
                    records["GnssClock"].append(rec)

            elif msg_type == MSG_PAD_CONTEXT:
                rec = decode_pad_context(payload)
                if rec is not None:
                    records["PadContext"].append(rec)
                    if rec["kind"] == "gnss":
                        config["gnss_receivers"].append(rec)

            elif msg_type == MSG_HEADING_FIT:
                rec = decode_heading_fit(payload)
                if rec is not None:
                    records["HeadingFit"].append(rec)

            elif msg_type == MSG_PYRO_ASCENT_TRACE:
                rec = decode_pyro_ascent_trace(payload)
                if rec is not None:
                    records["PyroAscentTrace"].append(rec)

            elif msg_type == MSG_PYRO_ASCENT_SETTINGS:
                # Four copies at launch, all alike: the first is kept.
                rec = decode_pyro_ascent_settings(payload)
                if rec is not None and config["pyro_ascent_settings"] is None:
                    config["pyro_ascent_settings"] = rec

            elif msg_type == MSG_ISM6HG256:
                fields = struct.unpack(FMT_ISM6, payload)
                # Store raw int16 values; convert after parsing to use final config
                ism6_raw.append({
                    "time_us": fields[0],
                    "lg_x": fields[1], "lg_y": fields[2], "lg_z": fields[3],
                    "hg_x": fields[4], "hg_y": fields[5], "hg_z": fields[6],
                    "gy_x": fields[7], "gy_y": fields[8], "gy_z": fields[9],
                })

            elif msg_type == MSG_BMP585:
                fields = struct.unpack(FMT_BMP585, payload)
                records["BMP585"].append({
                    "time_us":     fields[0],
                    "temperature": decode_bmp585_temp(fields[1]),
                    "pressure_pa": decode_bmp585_pressure(fields[2]),
                })

            elif msg_type == MSG_MMC5983MA:
                fields = struct.unpack(FMT_MMC, payload)
                # Store raw; will rotate after parsing when we have config
                records["MMC5983MA"].append({
                    "time_us":  fields[0],
                    "raw_x":    fields[1],
                    "raw_y":    fields[2],
                    "raw_z":    fields[3],
                })

            elif msg_type == MSG_IIS2MDC:
                fields = struct.unpack(FMT_IIS2MDC, payload)
                # Store raw int16; scale + rotate after parsing (see post-process)
                records["IIS2MDC"].append({
                    "time_us":  fields[0],
                    "raw_x":    fields[1],
                    "raw_y":    fields[2],
                    "raw_z":    fields[3],
                })

            elif msg_type == MSG_NON_SENSOR and msg_len in NONSENSOR_KNOWN_LENS:
                # apogee_flags_b is None (not 0) when the log predates the
                # apogee_flags byte — lets consumers distinguish "voted False"
                # from "never recorded" (#529 replay gate fallback).
                ekf_ticks = None
                shock_gate_trips = None
                # None (not 0) on logs predating the 48-byte format: SH_NA is a
                # real verdict ("not configured"), so a zero word would read as a
                # scorecard of sixteen deliberate n/a rather than no scorecard.
                sensor_health = None
                if msg_len == 52:
                    fields = struct.unpack(FMT_NONSENSOR_52, payload)
                    pyro_status = fields[15]
                    apogee_flags_b = fields[16]
                    sensor_health = fields[17]
                    ekf_ticks = fields[18]
                    shock_gate_trips = fields[19]
                elif msg_len == 50:
                    fields = struct.unpack(FMT_NONSENSOR_50, payload)
                    pyro_status = fields[15]
                    apogee_flags_b = fields[16]
                    sensor_health = fields[17]
                    ekf_ticks = fields[18]
                elif msg_len == 48:
                    fields = struct.unpack(FMT_NONSENSOR_48, payload)
                    pyro_status = fields[15]
                    apogee_flags_b = fields[16]
                    sensor_health = fields[17]
                elif msg_len == 44:
                    fields = struct.unpack(FMT_NONSENSOR_44, payload)
                    pyro_status = fields[15]
                    apogee_flags_b = fields[16]
                elif msg_len == 43:
                    fields = struct.unpack(FMT_NONSENSOR_43, payload)
                    pyro_status = fields[15]
                    apogee_flags_b = None
                else:
                    fields = struct.unpack(FMT_NONSENSOR_42, payload)
                    pyro_status = 0
                    apogee_flags_b = None
                has_apogee_flags = apogee_flags_b is not None
                if apogee_flags_b is None:
                    apogee_flags_b = 0
                q0 = fields[1] / 10000.0
                q1 = fields[2] / 10000.0
                q2 = fields[3] / 10000.0
                q3 = fields[4] / 10000.0
                # Derive Euler angles from quaternion (ZYX convention).
                #
                # #514 — WARNING, these are NOT the same "roll" the iOS app exports.
                # Here `roll` is the ZYX-EULER roll, so roll/pitch/yaw below ARE a
                # consistent triple. The app's CSV instead writes the BODY-Z AZIMUTH
                # as "Roll" (SensorConverter.swift: -atan2(z_east, z_north), chosen to
                # match the FC roll controller and avoid gimbal lock) while keeping
                # ZYX pitch/yaw — so the app's Roll/Pitch/Yaw is NOT a valid Euler
                # triple, and its "Roll" column will not match this one.
                #
                # Never compare this roll against the CSV's, and never mix the two.
                # For anything attitude-critical use q0..q3, which are carried through
                # below and are unambiguous.
                import math as _m
                roll  = _m.atan2(2*(q0*q1 + q2*q3), 1 - 2*(q1*q1 + q2*q2))
                pitch = _m.asin(max(-1, min(1, 2*(q0*q2 - q3*q1))))
                yaw   = _m.atan2(2*(q0*q3 + q1*q2), 1 - 2*(q2*q2 + q3*q3))
                flags = fields[12]
                records["NonSensor"].append({
                    "time_us":       fields[0],
                    "q0":            q0,
                    "q1":            q1,
                    "q2":            q2,
                    "q3":            q3,
                    "roll":          _m.degrees(roll),
                    "pitch":         _m.degrees(pitch),
                    "yaw":           _m.degrees(yaw),
                    "roll_cmd":      fields[5] / 100.0,
                    "e_pos":         fields[6] / 100.0,  # cm → m
                    "n_pos":         fields[7] / 100.0,
                    "u_pos":         fields[8] / 100.0,
                    "e_vel":         fields[9] / 100.0,  # cm/s → m/s
                    "n_vel":         fields[10] / 100.0,
                    "u_vel":         fields[11] / 100.0,
                    "flags":         flags,
                    "rocket_state":  fields[13],
                    "baro_alt_rate": fields[14] * 0.1,  # dm/s → m/s
                    "alt_landed":    bool(flags & NSF_ALT_LANDED),
                    "alt_apogee":    bool(flags & NSF_ALT_APOGEE),
                    "vel_apogee":    bool(flags & NSF_VEL_APOGEE),
                    "launch":        bool(flags & NSF_LAUNCH),
                    "burnout":       bool(flags & NSF_BURNOUT),
                    "flight_stabilization":      bool(flags & NSF_FLIGHT_STABILIZATION),
                    "pyro_armed":    bool(flags & NSF_PYRO_ARMED),
                    # Per-channel CONT/FIRED bits in the pyro_status byte
                    # (4 channels on the new PCB, 2 channels on legacy).
                    "pyro1_cont":    bool(pyro_status & PSF_CH1_CONT),
                    "pyro1_fired":   bool(pyro_status & PSF_CH1_FIRED),
                    "pyro2_cont":    bool(pyro_status & PSF_CH2_CONT),
                    "pyro2_fired":   bool(pyro_status & PSF_CH2_FIRED),
                    "pyro3_cont":    bool(pyro_status & PSF_CH3_CONT),
                    "pyro3_fired":   bool(pyro_status & PSF_CH3_FIRED),
                    "pyro4_cont":    bool(pyro_status & PSF_CH4_CONT),
                    "pyro4_fired":   bool(pyro_status & PSF_CH4_FIRED),
                    # Back-compat aliases for any downstream code that
                    # still reads the old NSF_PYRO[12]_ARMED keys.  These
                    # map to the single global PYRO_ARM line on the new
                    # PCB — both will report the same value.
                    "pyro1_armed":   bool(flags & NSF_PYRO_ARMED),
                    "pyro2_armed":   bool(flags & NSF_PYRO_ARMED),
                    # #142/#143: full apogee detector set + master vote.
                    # Legacy 42/43-byte logs decode all three as False and
                    # has_apogee_flags as False (byte never recorded).
                    "has_apogee_flags":   has_apogee_flags,
                    "gps_apogee":         bool(apogee_flags_b & NSF2_GPS_APOGEE),
                    "pitch_apogee":       bool(apogee_flags_b & NSF2_PITCH_APOGEE),
                    "apogee_flag":        bool(apogee_flags_b & NSF2_MASTER_APOGEE),
                    "reboot_recovery":    bool(apogee_flags_b & NSF2_REBOOT_RECOVERY),
                    "flight_stabilization_enabled":   bool(apogee_flags_b & NSF2_FLIGHT_STABILIZATION_ENABLED),
                    "fc_imu_drop":        bool(apogee_flags_b & NSF2_FC_IMU_DROP),
                    # Recovery deployment detected.  False on logs predating
                    # the detector — check has_apogee_flags to tell "flight
                    # never deployed" from "firmware never reported it".
                    "deployed":           bool(apogee_flags_b & NSF2_DEPLOYED),
                    # #529: free-running EKF update-tick counter (uint16 wrap);
                    # None on logs that predate the field.  The replay derives
                    # the achieved EKF rate from this instead of a constant.
                    "ekf_ticks":          ekf_ticks,
                    # #1190: EKF shock-gate trips — update ticks behind which
                    # a raw IMU sample had a gyro or accelerometer axis at its
                    # rail, and whose attitude was held.  A tick count (uint16 wrap): the delta between
                    # consecutive records places each trip to ~2 ms.  None on
                    # logs that predate the 52-byte layout.
                    "shock_gate_trips":   shock_gate_trips,
                    # #303: the FC's own scorecard.  Carried raw *and* split into
                    # one 0-3 state per subsystem, because the whole point of the
                    # field is per-subsystem: a caller asking "when did the baro go
                    # bad" should not have to know the bit layout.  All None
                    # together on pre-48-byte logs (see sensor_health above).
                    "sensor_health":      sensor_health,
                    **{
                        name: (None if sensor_health is None
                               else sh_get(sensor_health, shift))
                        for name, shift in SH_FIELDS.items()
                    },
                })

            elif msg_type == MSG_NON_SENSOR:
                # #296: NonSensor frame with an unrecognized length — the struct
                # grew and NONSENSOR_KNOWN_LENS / FMT_NONSENSOR_* weren't updated.
                # Warn loudly (once per length) rather than silently dropping every
                # record like #227.
                if msg_len not in _warned_nonsensor_lens:
                    _warned_nonsensor_lens.add(msg_len)
                    sys.stderr.write(
                        f"WARNING: NonSensor frame length {msg_len} B not in "
                        f"{NONSENSOR_KNOWN_LENS} — records dropped. Update "
                        f"NONSENSOR_KNOWN_LENS + add FMT_NONSENSOR_{msg_len} after a "
                        f"NonSensorData struct change.\n")

            elif msg_type == MSG_POWER:
                # #850: dispatch on length. v1 logs (10 B) predate the rail
                # current monitors and report them as None, NOT 0 -- "not
                # measured" and "measured zero" are different facts and a plot
                # must not draw a flat 0 A line for a board that never had the
                # hardware.
                v2 = (len(payload) == 14)
                fields = struct.unpack(FMT_POWER_V2 if v2 else FMT_POWER, payload)
                if fields[0] != 0 or fields[1] != 0 or fields[2] != 0 or fields[3] != 0:
                    records["POWER"].append({
                        "time_us":  fields[0],
                        "voltage":  decode_voltage(fields[1]),
                        "current":  decode_current(fields[2]),
                        "soc":      decode_soc(fields[3]),
                        "lifepo4":  is_lifepo4(fields[3]),
                        "cam_a":    (fields[4] / 1000.0) if v2 else None,
                        "servo_a":  (fields[5] / 1000.0) if v2 else None,
                    })

            elif msg_type == MSG_FC_STATUS and msg_len in (5, 7, 23, 24, 26, 31, 32):
                # #1154 item 4: the FC's ACTUAL camera state, as distinct from
                # the out computer's camera_recording_requested, which is only
                # what it last asked for. The two disagreeing is the whole
                # reason this message exists — the FC can stop the camera on
                # its own and, before this, said so to nobody.
                t_us, fcs_flags = struct.unpack_from('<I B', payload, 0)
                scap_v = None
                if msg_len >= 7:
                    # #1409 (v2): the hold-up supercap voltage where the sense
                    # line is the flight computer's (Tinker-Mantis V10/V11),
                    # read once a second and repeated in every frame. Only
                    # with FCS_SCAP_SENSE (0x04), and 0xFFFF = its ADC did not
                    # answer. None on v1 frames and on every other board.
                    (scap_mv,) = struct.unpack_from('<H', payload, 5)
                    if (fcs_flags & FCS_SCAP_SENSE) and scap_mv != FCS_SCAP_NO_READING:
                        scap_v = scap_mv / 1000.0
                # #1800 (v3): the FC's own log losses, each a count since its
                # boot: records the I2S queue refused, records its sender
                # failed to write, GNSS frames its driver lost, raw-GNSS
                # filter records the queue refused. None on v1 and v2 frames.
                drops = (struct.unpack_from('<IIII', payload, 7) if msg_len >= 23
                         else (None, None, None, None))
                # v5: what the receiver tracks, fix or no fix: its satellites
                # with a signal and the strongest signal's C/N0 (dB-Hz). The
                # fix record's num_sats is the satellites in the fix, 0 until
                # the first one. A count of 255: no count (a receiver whose
                # driver gives none), so both None, as on v1-v4 frames.
                gnss_tracked = gnss_cn0_max = None
                if msg_len >= 26 and payload[24] != 0xFF:
                    gnss_tracked, gnss_cn0_max = payload[24], payload[25]
                # v6: the barometer's restarts since boot -- soft resets sent a
                # BMP585 that stopped converting (50 ms silent, then every
                # 0.5 s), those it answered and took its configuration, and
                # the chip ID the last one read back. None on v1-v5 frames.
                baro_restarts = baro_restarts_ok = baro_chip_id = None
                if msg_len >= 31:
                    baro_restarts, baro_restarts_ok, baro_chip_id = struct.unpack_from('<HHB', payload, 26)
                records["FcStatus"].append({
                    "time_us": t_us,
                    # "Engaged" is wider than "recording": true from the moment
                    # the camera rail comes up, several hundred ms before a
                    # GoPro or RunCam actually rolls.
                    "fc_camera_engaged": bool(fcs_flags & 0x01),
                    # FCS_RAW_VOTES_WITHHELD: the mosaic-only image's raw vote
                    # guard latched -- the raw-GNSS filter read >10 m/s below
                    # the barometer's climb for 1 s after burnout, and its
                    # velocity and pitch apogee votes are withheld until the
                    # next launch. Always False on every other image.
                    "fc_raw_votes_withheld": bool(fcs_flags & 0x02),
                    "scap_v": scap_v,
                    # the gnss-sdr-dev board's IMU aiding (FCS_GNSS_IMU_*): 0
                    # none reported, 1 fully aiding, 2 not yet or not fully
                    # (the vertical only), 3 will not aid (off, watched only,
                    # refused/dropped)
                    "gnss_imu": (fcs_flags & FCS_GNSS_IMU_MASK) >> FCS_GNSS_IMU_SHIFT,
                    # an AUTO mounting's pad confirmation (FCS_MOUNT_*): 0 not
                    # reported, 1 a still window in the last 30 s, 2 none
                    "mount": (fcs_flags & FCS_MOUNT_MASK) >> FCS_MOUNT_SHIFT,
                    # FCS_SDR_ATT_WITHHELD: the attitude sent to the
                    # gnss-sdr-dev board withheld, the raw filter's heading
                    # unset. Always False with no board or an older image.
                    "sdr_att_withheld": bool(fcs_flags & FCS_SDR_ATT_WITHHELD),
                    "i2s_drops": drops[0],
                    "i2s_send_fails": drops[1],
                    "gnss_frame_drops": drops[2],
                    "raw_rec_drops": drops[3],
                    # v4: why the GNSS IMU dot is not green (FCS_GNSS_IMU_WHY_*,
                    # 0 none); None on v1-v3 frames
                    "gnss_imu_why": payload[23] if msg_len >= 24 else None,
                    # v5: satellites the receiver tracks and its strongest
                    # signal, dB-Hz; None on v1-v4 frames and with no count
                    "gnss_tracked": gnss_tracked,
                    "gnss_cn0_max": gnss_cn0_max,
                    # v6: the barometer's restarts; the BMP585 frames after
                    # one say whether it converts again, the chip ID whether
                    # it answered at all (0x50/0x51 a BMP585, 0 none yet)
                    "baro_restarts": baro_restarts,
                    "baro_restarts_ok": baro_restarts_ok,
                    "baro_chip_id": baro_chip_id,
                    # v7: why the navigation filter started without GNSS
                    # (FCS_NO_GNSS_WHY_*), beside NonSensor.health_gnss_absent:
                    # 0 it did not or not known yet, 1 the receiver does not
                    # answer, 2 it answers with no usable fix, 3 left out of
                    # this boot. None on v1-v6 frames
                    "no_gnss_why": payload[31] if msg_len >= 32 else None,
                })
            elif msg_type == MSG_SNAPSHOT and msg_len == SNAPSHOT_LEN:
                # #752: the FC's crash-recovery snapshot, 10 Hz through INFLIGHT.
                # 774 frames sat in the example log with no decoder, showing up in
                # the parser table as a bare "0xD2" row.
                #
                # Two integrity gates before anything is believed, because this
                # frame is the one the FC restores ITSELF from after a reboot: a
                # frame that fails either is not a data point, it is corruption,
                # and averaging it into a covariance trace would be worse than
                # dropping it.  Counted so the report can say how many went.
                f = struct.unpack(FMT_SNAPSHOT, payload)
                if f[0] != SNAPSHOT_MAGIC:
                    stats["snapshot_rejects"]["magic"] += 1
                elif (zlib.crc32(payload[:220]) & 0xFFFFFFFF) != f[63]:
                    stats["snapshot_rejects"]["crc"] += 1
                else:
                    version = f[1]
                    # v3 reclaimed the orientation bytes and v4 reclaimed
                    # sim_flight, both from pad.  On an older frame those bytes
                    # are padding zeros, and reporting 0 would assert a fact the
                    # firmware itself refuses to conclude — its restore path
                    # rejects a v3 frame outright precisely because it "can't
                    # prove it wasn't a sim flight".  None, not 0.
                    sim_flight = f[3] if version >= 4 else None
                    b2r_code = f[13] if version >= 3 else None
                    # #1755: b2r_mode's low nibble is the mode; bit 7 says the
                    # boost thrust axis disproved this AUTO frame and bits 4-6
                    # name that axis (1-6 = +X, -X, +Y, -Y, +Z, -Z), which a
                    # restore flies.  Older writers left the high bits 0.
                    b2r_mode = (f[14] & 0x0F) if version >= 3 else None
                    thrust_disproved = bool(f[14] & 0x80) if version >= 3 else None
                    thrust_axis = ({1: "+X", 2: "-X", 3: "+Y", 4: "-Y", 5: "+Z", 6: "-Z"}
                                   .get((f[14] >> 4) & 0x07) if thrust_disproved else None)
                    b2r_q = ([f[59 + i] / 10000.0 for i in range(4)]
                             if version >= 3 else [None] * 4)
                    # v5 (#1154 item 9) reclaimed ekf_euler's three floats IN
                    # PLACE for the flight maxima.  Those twelve bytes mean
                    # different things either side of the version line while the
                    # frame size never moved — which is precisely why the format
                    # string above is still one fixed 224-byte layout and every
                    # other index here is untouched.  Euler was only ever a
                    # cache of the quaternion (still at f[30..33]), so nothing
                    # is lost: a v5 log's attitude is recoverable from ekf_q*.
                    # The third reclaimed float (reserved_v5) is the receiver's
                    # geoid separation on the mosaic-only image, whose raw-GNSS
                    # filter keeps ekf_alt_m above the ELLIPSOID; 0 means not
                    # recorded (every other image), so None.
                    if version >= 5:
                        ekf_roll = ekf_pitch = ekf_yaw = None
                        snap_max_alt_m     = f[56]
                        snap_max_speed_mps = f[57]
                        snap_geoid_sep_m   = f[58] if f[58] != 0.0 else None
                    else:
                        ekf_roll  = math.degrees(f[56])
                        ekf_pitch = math.degrees(f[57])
                        ekf_yaw   = math.degrees(f[58])
                        snap_max_alt_m = snap_max_speed_mps = snap_geoid_sep_m = None
                    # GnssAscentGate (reclaimed from pad, no version bump): 0 is
                    # every older writer's padding and means "not recorded" —
                    # None, not "held out".  See SNAPSHOT_GNSS_ADMISSION below.
                    gnss_code = f[4]
                    records["Snapshot"].append({
                        # ekf_t_prev_us, the EKF's last time-update stamp. Verified
                        # against this log's NonSensor span: same micros() origin as
                        # every other FC stream, so snapshots overlay the sensor
                        # traces directly. The frame carries no other absolute time —
                        # flight_elapsed_ms is relative to launch detect.
                        "time_us":              f[55],
                        "version":              version,
                        "rocket_state":         f[2],
                        "sim_flight":           sim_flight,
                        "gnss_admission":       (SNAPSHOT_GNSS_ADMISSION.get(gnss_code & 0x0F, "unknown")
                                                 if gnss_code else None),
                        "gnss_baro_stuck":      (bool(gnss_code & 0x80) if gnss_code else None),
                        # #1764: judged stuck at any time this flight: no apogee vote
                        "gnss_baro_stuck_seen": (bool(gnss_code & 0x40) if gnss_code else None),
                        "flight_elapsed_ms":    f[5],
                        "apogee_elapsed_ms":    f[6],
                        "burnout_elapsed_ms":   f[7],
                        "pyro_apogee_detected": bool(f[8]),
                        # #1760: 1 fired, 2 started (mid-fire); both are spent
                        # on a restore, so "fired" here means "will not fire again".
                        "snap_pyro1_fired":     bool(f[9]),
                        "snap_pyro2_fired":     bool(f[10]),
                        "snap_pyro3_fired":     bool(f[11]),
                        "snap_pyro4_fired":     bool(f[12]),
                        "snap_pyro1_mid_fire":  f[9] == 2,
                        "snap_pyro2_mid_fire":  f[10] == 2,
                        "snap_pyro3_mid_fire":  f[11] == 2,
                        "snap_pyro4_mid_fire":  f[12] == 2,
                        "b2r_code":             b2r_code,
                        "b2r_mode":             b2r_mode,
                        "thrust_axis_disproved": thrust_disproved,
                        "thrust_axis":          thrust_axis,
                        # bit 0 the verdict, bits 1-7 the backstop's own
                        # height datum less ref_alt_m (decode_ref_datum_byte)
                        "ref_datum_converged":  decode_ref_datum_byte(f[15])[0],
                        "backstop_datum_split_m": decode_ref_datum_byte(f[15])[1],
                        "ground_pressure_pa":   f[16],
                        # Reference datum: radians on the wire, degrees here to
                        # match the GNSS stream — a lat channel that reads 0.66
                        # beside one that reads 37.9 is a trap, not a feature.
                        "ref_lat":              math.degrees(f[17]),
                        "ref_lon":              math.degrees(f[18]),
                        "ref_alt_m":            f[19],
                        "ekf_initialized":      bool(f[20]),
                        # #1762: bit 1, the filter's start was degraded (the
                        # IMU and the barometer, GNSS held out)
                        "snap_nav_without_gnss": bool(f[20] & 0x01) and bool(f[20] & 0x02),
                        "snap_flight_stabilization_enabled": bool(f[21]),
                        "snap_burnout_detected": bool(f[22]),
                        "servo_enabled":        bool(f[23] & 0x01),
                        # #1768: bit 1, the eject had cut the fins' pulses and rail
                        "snap_fins_cut":        bool(f[23] & 0x02),
                        "ekf_lat":              math.degrees(f[24]),
                        "ekf_lon":              math.degrees(f[25]),
                        "ekf_alt_m":            f[26],
                        "ekf_vel_n":            f[27],
                        "ekf_vel_e":            f[28],
                        "ekf_vel_d":            f[29],
                        "ekf_q0":               f[30],
                        "ekf_q1":               f[31],
                        "ekf_q2":               f[32],
                        "ekf_q3":               f[33],
                        "ekf_accel_bias_x":     f[34],
                        "ekf_accel_bias_y":     f[35],
                        "ekf_accel_bias_z":     f[36],
                        # rad/s on the wire; degrees/s here, because every other
                        # gyro channel in this parser is dps and a bias that has to
                        # be unit-converted before it can be compared against the
                        # rate it corrects is a bias nobody will check.
                        "ekf_gyro_bias_x":      math.degrees(f[37]),
                        "ekf_gyro_bias_y":      math.degrees(f[38]),
                        "ekf_gyro_bias_z":      math.degrees(f[39]),
                        # Covariance DIAGONAL only (the full 15x15 does not fit one
                        # I2S frame). Variances, so sqrt() for a 1-sigma.
                        **{name: f[40 + i] for i, name in enumerate(SNAPSHOT_P_NAMES)},
                        "ekf_roll":             ekf_roll,
                        "ekf_pitch":            ekf_pitch,
                        "ekf_yaw":              ekf_yaw,
                        # v5+: the flight maxima the FC restores after an
                        # in-flight reboot.  None on v4 and older, where the
                        # firmware did not carry them at all.
                        "snap_max_alt_m":       snap_max_alt_m,
                        "snap_max_speed_mps":   snap_max_speed_mps,
                        "snap_geoid_sep_m":     snap_geoid_sep_m,
                        "b2r_q0":               b2r_q[0],
                        "b2r_q1":               b2r_q[1],
                        "b2r_q2":               b2r_q[2],
                        "b2r_q3":               b2r_q[3],
                    })

            elif msg_type == MSG_SNAPSHOT:
                # Wrong length for every shipped version — the struct changed
                # without this parser. Warn rather than drop silently (#296).
                stats["snapshot_rejects"]["len"] += 1
                if "snapshot_len" not in _warned_nonsensor_lens:
                    _warned_nonsensor_lens.add("snapshot_len")
                    sys.stderr.write(
                        f"WARNING: Snapshot frame length {msg_len} B, expected "
                        f"{SNAPSHOT_LEN} — records dropped. Update FMT_SNAPSHOT "
                        f"after a FlightSnapshotData change.\n")

            elif msg_type == MSG_LOG_BUFFER_STATS:
                # OC self-emitted ring snapshot, ~1 Hz while logging.
                # See LogBufferStatsData in RocketComputerTypes.h. #1659:
                # dispatch on length; a v1 (28 B) record reports the link
                # fields as None, NOT 0 -- that firmware never measured them.
                v2 = (len(payload) == 52)
                fields = struct.unpack(
                    FMT_LOG_BUFFER_STATS_V2 if v2 else FMT_LOG_BUFFER_STATS, payload)
                rec = {
                    "time_us":                fields[0],
                    "ring_size":              fields[1],
                    "ring_fill":              fields[2],
                    "ring_highwater":         fields[3],
                    "ring_overruns":          fields[4],
                    "ring_drop_oldest_bytes": fields[5],
                    "ring_bad_sof_clears":    fields[6],
                }
                for i, name in enumerate(LOG_BUFFER_STATS_V2_FIELDS):
                    rec[name] = fields[7 + i] if v2 else None
                records["LogBufferStats"].append(rec)

            elif msg_type == MSG_PYRO_FAULT_TRIP:
                # OC self-emitted fault-current trip (#1553). OC clock, so it
                # goes to config rather than a time-sorted records stream.
                rec = decode_pyro_fault_trip(payload)
                if rec is not None:
                    config["pyro_fault_trips"].append(rec)

            elif msg_type == MSG_OC_IDENTITY:
                # #1658: the computer that wrote this log; OC clock, repeated
                # ~1 Hz, so the last one is kept.
                rec = decode_oc_identity(payload)
                if rec is not None:
                    config["oc_identity"] = rec

            elif msg_type == MSG_SUPPLY_STATUS:
                # #1409: the supply lines and the hold-up cap; OC clock, so it
                # goes to config rather than a time-sorted records stream.
                rec = decode_supply_status(payload)
                if rec is not None:
                    config["supply_status"].append(rec)

            elif msg_type == MSG_FLIGHT_STABILIZATION_TELEM and msg_len in (15, 19):
                # Flight stabilization telemetry: 250 Hz while steering, 10 Hz status
                # frames while enabled but not steering.
                # See FlightStabilizationTelemData in RocketComputerTypes.h.
                if msg_len == 19:
                    fields = struct.unpack(FMT_FLIGHT_STABILIZATION_19, payload)
                    pitch_fin_cmd = fields[6] / 100.0  # deg
                    yaw_fin_cmd   = fields[7] / 100.0  # deg
                    gflags        = fields[8]
                else:  # 15-byte legacy log (no fin-command fields)
                    fields = struct.unpack(FMT_FLIGHT_STABILIZATION_15, payload)
                    pitch_fin_cmd = None
                    yaw_fin_cmd   = None
                    gflags        = fields[6]
                active = bool(gflags & GUID_FLAG_ACTIVE)
                if active:
                    fin_sat_mask = ((gflags >> GUID_FLAG_ACTIVE_FIN_SAT_SHIFT) & 0x0F)
                    accel_sat = bool(gflags & GUID_FLAG_ACTIVE_ACCEL_SAT)
                    phys_sat = bool(gflags & GUID_FLAG_ACTIVE_PHYS_SAT)
                    reasons = {k: False for k in GUID_FLAG_REASONS}
                else:
                    fin_sat_mask = 0
                    accel_sat = False
                    phys_sat = False
                    reasons = {k: bool(gflags & b) for k, b in GUID_FLAG_REASONS.items()}
                records["FlightStabilization"].append({
                    "time_us":        fields[0],
                    "accel_cmd_n":    fields[1] / 100.0,  # m/s²
                    "accel_cmd_e":    fields[2] / 100.0,  # m/s²
                    "lateral_offset": fields[3] / 100.0,  # cm → m
                    "los_angle":      fields[4] / 100.0,  # deg
                    "closing_vel":    fields[5] / 100.0,  # m/s
                    "pitch_fin_cmd":  pitch_fin_cmd,      # deg (None on legacy)
                    "yaw_fin_cmd":    yaw_fin_cmd,        # deg (None on legacy)
                    "active":         active,
                    "burnout":        bool(gflags & GUID_FLAG_BURNOUT),
                    "fin_sat_mask":   fin_sat_mask,
                    "accel_sat":      accel_sat,
                    "phys_sat":       phys_sat,
                    **reasons,
                })

            elif msg_type == MSG_FIN_STATUS and msg_len == 22:
                fields = struct.unpack(FMT_FIN_STATUS, payload)
                fflags = fields[9]
                records["FinStatus"].append({
                    "time_us":          fields[0],
                    "fin_cmd":          [fields[i] / 100.0 for i in range(1, 5)],
                    "fin_pulse_us":     list(fields[5:9]),
                    "flight_stabilization_active":  bool(fflags & 0x01),
                    "servo_enabled":    bool(fflags & 0x02),
                    "outputs_locked":   bool(fflags & 0x04),
                    "phys_sat":         bool(fflags & 0x08),
                    "mixer_sat_mask":   (fflags >> 4) & 0x0F,
                    "version":          fields[10],
                })

            elif msg_type == MSG_FLIGHT_STABILIZATION_ID and msg_len == 44:
                fields = struct.unpack(FMT_FLIGHT_STABILIZATION_ID, payload)
                idf = fields[20]
                records["FlightStabilizationID"].append({
                    "time_us":          fields[0],
                    "qbar_pa":          fields[1],
                    "v_total":          fields[2] / 100.0,
                    "alpha":            fields[3] / 100.0,
                    "beta":             fields[4] / 100.0,
                    "p":                fields[5] / 10.0,
                    "q":                fields[6] / 10.0,
                    "r":                fields[7] / 10.0,
                    "fin_cmd":          [fields[i] / 100.0 for i in range(8, 12)],
                    "fin_pulse_us":     list(fields[12:16]),
                    "accel_to_fin":     fields[16] / 1000.0,
                    "target_e":         fields[17] / 100.0,
                    "target_n":         fields[18] / 100.0,
                    "law":              fields[19],
                    "active":           bool(idf & 0x001),
                    "burnout":          bool(idf & 0x002),
                    "roll_only":        bool(idf & 0x004),
                    "outputs_locked":   bool(idf & 0x008),
                    "mixer_sat_mask":   (idf >> 4) & 0x0F,
                    "accel_sat":        bool(idf & 0x100),
                    "phys_sat":         bool(idf & 0x200),
                    "servo_enabled":    bool(idf & 0x400),
                    "ekf_invalid":      bool(idf & 0x800),
                    "fin_pulse":        bool(idf & 0x1000),
                    "version":          fields[21],
                })

        except struct.error:
            pass

    # --- Post-process ISM6 raw data with final config ---
    acc_low_scale, acc_high_scale, gyro_scale = ism6_scales(
        config["low_g_fs_g"], config["high_g_fs_g"], config["gyro_fs_dps"])

    rot_rad = math.radians(config["ism6_rot_z_deg"])
    c_rot, s_rot = math.cos(rot_rad), math.sin(rot_rad)
    hg_bx, hg_by, hg_bz = config["hg_bias"]
    # #1629: the low-g's hand-calibrated offset, board frame, off the low-g and
    # the high-g as SensorConverter takes it -- the flight's PCX_ACC record (a
    # log without one: none, as before the calibration existed)
    lg_ox = lg_oy = lg_oz = 0.0
    for pr in records["PadContext"]:
        if pr.get("kind") == "acc" and pr.get("applied"):
            lg_ox, lg_oy, lg_oz = pr["offset_mps2"]
    config["lg_offset"] = (lg_ox, lg_oy, lg_oz)
    # the high-g's six-face alignment to the low-g, board frame, before its
    # bias: the flight's PCX_HG record (a log without one: none, identity)
    hg_m = None
    for pr in records["PadContext"]:
        if pr.get("kind") == "hg" and pr.get("applied"):
            hg_m = pr["matrix"]
    config["hg_matrix"] = hg_m
    low_g_rail_lsb = low_g_near_rail_lsb(config["low_g_fs_g"])

    # Board→rocket mounting rotation (matches SensorConverter: applied LAST,
    # after the chip Z rotation and bias subtraction).  Identity when absent.
    b2r = quat_to_matrix(config["b2r_quat"]) if config["b2r_quat"] else None

    def apply_b2r(x, y, z):
        if b2r is None:
            return x, y, z
        return (b2r[0][0] * x + b2r[0][1] * y + b2r[0][2] * z,
                b2r[1][0] * x + b2r[1][1] * y + b2r[1][2] * z,
                b2r[2][0] * x + b2r[2][1] * y + b2r[2][2] * z)

    for r in ism6_raw:
        # Low-g accel → m/s², rotate to board frame
        lg_x = r["lg_x"] * acc_low_scale
        lg_y = r["lg_y"] * acc_low_scale
        lg_z = r["lg_z"] * acc_low_scale
        # High-g accel → m/s², rotate, subtract bias
        hg_x = r["hg_x"] * acc_high_scale
        hg_y = r["hg_y"] * acc_high_scale
        hg_z = r["hg_z"] * acc_high_scale
        # Gyro → dps, rotate
        gy_x = r["gy_x"] * gyro_scale
        gy_y = r["gy_y"] * gyro_scale
        gy_z = r["gy_z"] * gyro_scale

        low = apply_b2r(lg_x * c_rot - lg_y * s_rot - lg_ox,
                        lg_x * s_rot + lg_y * c_rot - lg_oy,
                        lg_z - lg_oz)
        hb_x, hb_y, hb_z = hg_x * c_rot - hg_y * s_rot, hg_x * s_rot + hg_y * c_rot, hg_z
        if hg_m is not None:
            hb_x, hb_y, hb_z = (hg_m[0] * hb_x + hg_m[1] * hb_y + hg_m[2] * hb_z,
                                hg_m[3] * hb_x + hg_m[4] * hb_y + hg_m[5] * hb_z,
                                hg_m[6] * hb_x + hg_m[7] * hb_y + hg_m[8] * hb_z)
        high = apply_b2r(hb_x - hg_bx - lg_ox,
                         hb_y - hg_by - lg_oy,
                         hb_z - hg_bz - lg_oz)
        gyro = apply_b2r(gy_x * c_rot - gy_y * s_rot,
                         gy_x * s_rot + gy_y * c_rot,
                         gy_z)

        # #1190 / #552: the shock gate's saturation verdicts, from the RAW
        # counts.  It has to be done here, and per SENSOR axis: the rotations
        # applied above mix axes, so a rotated component reaches sqrt(2)x the
        # per-axis rail and reads as "4407 dps" against a 4000 dps full scale.
        # Testing saturation on a rotated value is therefore meaningless.
        # Without this the replay runs a filter with the shock gate
        # permanently OFF -- i.e. not the firmware that flew.
        gyro_railed = (abs(r["gy_x"]) >= ISM6_GYRO_RAIL_LSB or
                       abs(r["gy_y"]) >= ISM6_GYRO_RAIL_LSB or
                       abs(r["gy_z"]) >= ISM6_GYRO_RAIL_LSB)
        accel_railed = (abs(r["hg_x"]) >= ISM6_ACCEL_RAIL_LSB or
                        abs(r["hg_y"]) >= ISM6_ACCEL_RAIL_LSB or
                        abs(r["hg_z"]) >= ISM6_ACCEL_RAIL_LSB)
        # #1191: the same per-sensor-axis verdict for the low-g -> high-g
        # switch (see ISM6_LOW_G_RAIL_MARGIN_G); firmware_accel_xyz reads it.
        low_g_near_rail = (abs(r["lg_x"]) > low_g_rail_lsb or
                           abs(r["lg_y"]) > low_g_rail_lsb or
                           abs(r["lg_z"]) > low_g_rail_lsb)

        records["ISM6HG256"].append({
            "time_us":     r["time_us"],
            "gyro_railed":  gyro_railed,
            "accel_railed": accel_railed,
            "low_g_near_rail": low_g_near_rail,
            "low_acc_x":   low[0],
            "low_acc_y":   low[1],
            "low_acc_z":   low[2],
            "high_acc_x":  high[0],
            "high_acc_y":  high[1],
            "high_acc_z":  high[2],
            "gyro_x":      gyro[0],
            "gyro_y":      gyro[1],
            "gyro_z":      gyro[2],
        })

    # --- Post-process MMC raw data with rotation ---
    mmc_rad = math.radians(config["mmc_rot_z_deg"])
    c_mmc, s_mmc = math.cos(mmc_rad), math.sin(mmc_rad)
    # The MMC5983MA's hard-iron offset, centered counts: the MMC has no offset
    # register, so its logged counts carry the board's hard iron and the
    # converter takes it off after the log -- the flight's PCX_CAL record (a
    # log without one: none, as before the MMC was calibrated)
    mmc_ox = mmc_oy = mmc_oz = 0
    for pr in records["PadContext"]:
        if pr.get("kind") == "cal":
            mmc_ox, mmc_oy, mmc_oz = pr["mmc_offset_counts"]
    config["mmc_offset_counts"] = (mmc_ox, mmc_oy, mmc_oz)
    for rec in records["MMC5983MA"]:
        mx = decode_mmc_centered(rec.pop("raw_x"), mmc_ox)
        my = decode_mmc_centered(rec.pop("raw_y"), mmc_oy)
        mz = decode_mmc_centered(rec.pop("raw_z"), mmc_oz)
        mag = apply_b2r(mx * c_mmc - my * s_mmc,
                        mx * s_mmc + my * c_mmc,
                        mz)
        rec["mag_x"] = mag[0]
        rec["mag_y"] = mag[1]
        rec["mag_z"] = mag[2]

    # --- Post-process I2C-mag raw data: scale (per-board, from the v6
    #     mag_type stamp), the chip's axis signs, chip-Z rotate, then
    #     board→rocket (matches SensorConverter::convertIIS2MDCData) ---
    iis_rad = math.radians(mag_rot_z_deg(config))
    c_iis, s_iis = math.cos(iis_rad), math.sin(iis_rad)
    mag_ut_per_lsb = config["mag_ut_per_lsb"]
    sx, sy, sz = mag_type_chip_signs(config["mag_type"])
    for rec in records["IIS2MDC"]:
        mx = sx * rec.pop("raw_x") * mag_ut_per_lsb
        my = sy * rec.pop("raw_y") * mag_ut_per_lsb
        mz = sz * rec.pop("raw_z") * mag_ut_per_lsb
        mag = apply_b2r(mx * c_iis - my * s_iis,
                        mx * s_iis + my * c_iis,
                        mz)
        rec["mag_x"] = mag[0]
        rec["mag_y"] = mag[1]
        rec["mag_z"] = mag[2]

    # Sort each sensor type by timestamp so MRAM ring-buffer drain
    # (which can interleave older pre-launch frames with newer ones)
    # doesn't produce backward time jumps in plots or analysis.
    for key in records:
        records[key].sort(key=lambda r: r["time_us"])

    return records, stats, config


# ---------- Plotting helpers ----------

def filter_records_by_time(records, t0_global, t_start, t_end):
    """Return a new records dict with only samples inside [t_start, t_end] (seconds)."""
    us_start = t0_global + t_start * 1e6
    us_end   = t0_global + t_end   * 1e6
    filtered = {}
    for name, recs in records.items():
        if recs and "time_us" in recs[0]:
            filtered[name] = [r for r in recs if us_start <= r["time_us"] <= us_end]
        else:
            filtered[name] = recs
    return filtered


def get_array(record_list, key):
    """Extract array of a single key from record list."""
    return np.array([r[key] for r in record_list])


def firmware_accel_xyz(rec):
    """Body-frame specific force (m/s²) the flight loop would pick for one
    ISM6HG256 record: the high-g channel while the low-g part is near its
    rail (`low_g_near_rail`, per sensor axis on raw counts), else the low-g."""
    if rec["low_g_near_rail"]:
        return rec["high_acc_x"], rec["high_acc_y"], rec["high_acc_z"]
    return rec["low_acc_x"], rec["low_acc_y"], rec["low_acc_z"]


def firmware_accel_norm(rec):
    """|a| of firmware_accel_xyz — the flight loop's accel_norm (m/s²)."""
    ax, ay, az = firmware_accel_xyz(rec)
    return math.sqrt(ax * ax + ay * ay + az * az)


def mark_endpoints(ax, x, y):
    """Mark start and end points."""
    if len(x) == 0:
        return
    ax.scatter([x[0]], [y[0]], s=48, marker='o', color='g', zorder=5)
    ax.scatter([x[-1]], [y[-1]], s=48, marker='o', color='r', zorder=5)


def mark_endpoints_3d(ax, x, y, z):
    """Mark start and end points on a 3D axis."""
    if len(x) == 0:
        return
    ax.scatter([x[0]], [y[0]], [z[0]], s=48, marker='o', color='g', zorder=5, label='Start')
    ax.scatter([x[-1]], [y[-1]], [z[-1]], s=48, marker='o', color='r', zorder=5, label='End')


def lla_to_ecef(lat_deg, lon_deg, h_m):
    """Convert lat/lon (deg) + height (m) arrays to ECEF X,Y,Z (m). WGS84."""
    a  = 6378137.0
    f  = 1.0 / 298.257223563
    e2 = f * (2.0 - f)
    lat = np.deg2rad(lat_deg)
    lon = np.deg2rad(lon_deg)
    sin_lat, cos_lat = np.sin(lat), np.cos(lat)
    sin_lon, cos_lon = np.sin(lon), np.cos(lon)
    N = a / np.sqrt(1.0 - e2 * sin_lat**2)
    x = (N + h_m) * cos_lat * cos_lon
    y = (N + h_m) * cos_lat * sin_lon
    z = ((1.0 - e2) * N + h_m) * sin_lat
    return x, y, z


def gnss_to_enu(gnss_records):
    """Convert GNSS lat/lon/alt to local ENU (m) relative to first valid fix."""
    if not gnss_records:
        return np.array([]), np.array([]), np.array([])

    lat = get_array(gnss_records, "lat")
    lon = get_array(gnss_records, "lon")
    alt = get_array(gnss_records, "alt_m")

    valid = (lat != 0) & (lon != 0) & np.isfinite(lat) & np.isfinite(lon) & np.isfinite(alt)
    if not np.any(valid):
        return np.array([]), np.array([]), np.array([])

    x, y, z = lla_to_ecef(lat, lon, alt)

    i0 = int(np.argmax(valid))
    dx, dy, dz = x - x[i0], y - y[i0], z - z[i0]

    # Rotate the ECEF delta into the local ENU frame at the reference fix.
    # WITHOUT this rotation the raw ECEF X/Y/Z deltas are not E/N/U — most
    # visibly, vertical motion (apogee altitude) leaks into the horizontal
    # ground track, manufacturing a bogus 100 m+ excursion.
    lat0 = np.deg2rad(lat[i0])
    lon0 = np.deg2rad(lon[i0])
    sla, cla = np.sin(lat0), np.cos(lat0)
    slo, clo = np.sin(lon0), np.cos(lon0)
    E = -slo * dx + clo * dy
    N = -sla * clo * dx - sla * slo * dy + cla * dz
    U = cla * clo * dx + cla * slo * dy + sla * dz

    E[~valid] = np.nan
    N[~valid] = np.nan
    U[~valid] = np.nan

    return E, N, U


# ---------- Plot functions ----------

def plot_acc_sats(records, t0_global):
    """ISM6 low-g acceleration X and GPS satellite count."""
    imu = records["ISM6HG256"]
    gnss = records["GNSS"]
    if not imu and not gnss:
        return None

    fig, ax1 = plt.subplots(figsize=(12, 5))

    if imu:
        t_imu = (get_array(imu, "time_us") - t0_global) / 1e6
        acc_x = get_array(imu, "low_acc_x")
        ax1.scatter(t_imu, acc_x, s=DOT_SIZE, alpha=0.6, label="Low-G Acc X (m/s²)")
        ax1.set_ylabel("Acceleration (m/s²)", color='tab:blue')
        ax1.tick_params(axis='y', labelcolor='tab:blue')

    if gnss:
        ax2 = ax1.twinx()
        t_gnss = (get_array(gnss, "time_us") - t0_global) / 1e6
        sats = get_array(gnss, "num_sats")
        ax2.scatter(t_gnss, sats, s=DOT_SIZE, color='tab:orange', alpha=0.6, label="Satellites")
        ax2.set_ylabel("Satellite Count", color='tab:orange')
        ax2.tick_params(axis='y', labelcolor='tab:orange')

    ax1.set_xlabel("Time (s)")
    ax1.set_title("ISM6HG256 Low-G Accel & GPS Satellites")
    ax1.grid(True, alpha=0.3)

    lines1, labels1 = ax1.get_legend_handles_labels()
    if gnss:
        lines2, labels2 = ax2.get_legend_handles_labels()
        ax1.legend(lines1 + lines2, labels1 + labels2, loc='upper right')
    else:
        ax1.legend()

    fig.tight_layout()
    return fig


def plot_acc_low_g(records, t0_global):
    """ISM6HG256 low-g accelerometer X/Y/Z."""
    imu = records["ISM6HG256"]
    if not imu:
        return None

    t = (get_array(imu, "time_us") - t0_global) / 1e6
    fig, ax = plt.subplots(figsize=(12, 5))

    for axis, color in [("x", "tab:blue"), ("y", "tab:orange"), ("z", "tab:green")]:
        vals = get_array(imu, f"low_acc_{axis}")
        ax.scatter(t, vals, s=8, alpha=0.4, color=color, label=f"Low-G {axis.upper()}")

    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Acceleration (m/s²)")
    ax.set_title("ISM6HG256 Low-G Accelerometer")
    ax.legend()
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    return fig


def plot_acc_high_g(records, t0_global):
    """ISM6HG256 high-g accelerometer X/Y/Z."""
    imu = records["ISM6HG256"]
    if not imu:
        return None

    t = (get_array(imu, "time_us") - t0_global) / 1e6
    fig, ax = plt.subplots(figsize=(12, 5))

    for axis, color in [("x", "tab:blue"), ("y", "tab:orange"), ("z", "tab:green")]:
        vals = get_array(imu, f"high_acc_{axis}")
        ax.scatter(t, vals, s=8, alpha=0.4, color=color, label=f"High-G {axis.upper()}")

    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Acceleration (m/s²)")
    ax.set_title("ISM6HG256 High-G Accelerometer")
    ax.legend()
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    return fig


def plot_acc_overlay(records, t0_global):
    """Low-G vs High-G acceleration overlay (X axis)."""
    imu = records["ISM6HG256"]
    if not imu:
        return None

    t = (get_array(imu, "time_us") - t0_global) / 1e6
    fig, ax = plt.subplots(figsize=(12, 5))

    ax.scatter(t, get_array(imu, "low_acc_x"), s=8, alpha=0.4,
               color='tab:blue', label="Low-G X")
    ax.scatter(t, get_array(imu, "high_acc_x"), s=8, alpha=0.4,
               color='tab:red', label="High-G X")

    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Acceleration (m/s²)")
    ax.set_title("Low-G vs High-G Accel (X axis)")
    ax.legend()
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    return fig


def plot_gyro_xyz(records, t0_global):
    """ISM6HG256 gyroscope X/Y/Z."""
    imu = records["ISM6HG256"]
    if not imu:
        return None

    t = (get_array(imu, "time_us") - t0_global) / 1e6
    fig, ax = plt.subplots(figsize=(12, 5))

    for axis, color in [("x", "tab:blue"), ("y", "tab:orange"), ("z", "tab:green")]:
        vals = get_array(imu, f"gyro_{axis}")
        ax.scatter(t, vals, s=8, alpha=0.4, color=color, label=f"Gyro {axis.upper()}")

    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Angular Rate (deg/s)")
    ax.set_title("ISM6HG256 Gyroscope")
    ax.legend()
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    return fig


def plot_pressure(records, t0_global):
    """BMP585 pressure and derived barometric altitude."""
    baro = records["BMP585"]
    if not baro:
        return None

    t = (get_array(baro, "time_us") - t0_global) / 1e6
    p = get_array(baro, "pressure_pa")

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 8), sharex=True)

    ax1.scatter(t, p / 100.0, s=DOT_SIZE, alpha=0.5)  # Pa → hPa
    ax1.set_ylabel("Pressure (hPa)")
    ax1.set_title("BMP585 Pressure")
    ax1.grid(True, alpha=0.3)

    # Derive altitude using first sample as ground reference
    p0 = float(p[0]) if p[0] > 0 else 101325.0
    alt = np.array([pressure_to_altitude(pp, p0) for pp in p])
    ax2.scatter(t, alt, s=DOT_SIZE, alpha=0.5, color='tab:orange')
    ax2.set_xlabel("Time (s)")
    ax2.set_ylabel("Baro Altitude (m AGL)")
    ax2.set_title("BMP585 Derived Altitude")
    ax2.grid(True, alpha=0.3)

    fig.tight_layout()
    return fig


def plot_temperature(records, t0_global):
    """BMP585 temperature."""
    baro = records["BMP585"]
    if not baro:
        return None

    t = (get_array(baro, "time_us") - t0_global) / 1e6
    temp = get_array(baro, "temperature")

    fig, ax = plt.subplots(figsize=(12, 4))
    ax.scatter(t, temp, s=DOT_SIZE, alpha=0.5)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Temperature (°C)")
    ax.set_title("BMP585 Temperature")
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    return fig


def plot_magnetometer(records, t0_global):
    """Magnetometer X/Y/Z in µT.

    Plots whichever mag the board logged: MMC5983MA (old PCB, msg 0xA4) or
    IIS2MDC (new PCB, msg 0xD1).  The two are mutually exclusive per board
    revision, but if both streams are present they're shown stacked.
    """
    sources = [(name, records.get(name))
               for name in ("IIS2MDC", "MMC5983MA")
               if records.get(name)]
    if not sources:
        return None

    fig, axes = plt.subplots(len(sources), 1, figsize=(12, 5 * len(sources)),
                             squeeze=False)
    for ax, (name, mag) in zip(axes[:, 0], sources):
        t = (get_array(mag, "time_us") - t0_global) / 1e6
        for axis, color in [("x", "tab:blue"), ("y", "tab:orange"), ("z", "tab:green")]:
            vals = get_array(mag, f"mag_{axis}")
            ax.scatter(t, vals, s=8, alpha=0.4, color=color, label=f"Mag {axis.upper()}")
        ax.set_xlabel("Time (s)")
        ax.set_ylabel("Magnetic Field (µT)")
        ax.set_title(f"{name} Magnetometer")
        ax.legend()
        ax.grid(True, alpha=0.3)

    fig.tight_layout()
    return fig


def plot_voltage(records, t0_global):
    """Battery voltage."""
    pwr = records["POWER"]
    if not pwr:
        return None

    t = (get_array(pwr, "time_us") - t0_global) / 1e6
    fig, ax = plt.subplots(figsize=(12, 4))
    ax.scatter(t, get_array(pwr, "voltage"), s=DOT_SIZE, alpha=0.5)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Voltage (V)")
    ax.set_title("Battery Voltage")
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    return fig


def plot_current(records, t0_global):
    """Battery current."""
    pwr = records["POWER"]
    if not pwr:
        return None

    t = (get_array(pwr, "time_us") - t0_global) / 1e6
    fig, ax = plt.subplots(figsize=(12, 4))
    ax.scatter(t, get_array(pwr, "current"), s=DOT_SIZE, alpha=0.5, color='tab:red')
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Current (mA)")
    ax.set_title("Battery Current")
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    return fig


def plot_soc(records, t0_global):
    """Battery state of charge."""
    pwr = records["POWER"]
    if not pwr:
        return None

    t = (get_array(pwr, "time_us") - t0_global) / 1e6
    fig, ax = plt.subplots(figsize=(12, 4))
    ax.scatter(t, get_array(pwr, "soc"), s=DOT_SIZE, alpha=0.5, color='tab:green')
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("State of Charge (%)")
    ax.set_title("Battery SOC")
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    return fig


def plot_gps_altitude(records, t0_global):
    """GPS altitude and accuracy bands."""
    gnss = records["GNSS"]
    if not gnss:
        return None

    t = (get_array(gnss, "time_us") - t0_global) / 1e6
    alt = get_array(gnss, "alt_m")
    v_acc = get_array(gnss, "v_acc_m")

    fig, ax = plt.subplots(figsize=(12, 5))
    ax.scatter(t, alt, s=DOT_SIZE, alpha=0.5, label="Alt")
    ax.fill_between(t, alt - v_acc, alt + v_acc, alpha=0.15, label="±v_acc")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Altitude (m)")
    ax.set_title("GPS Altitude")
    ax.legend()
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    return fig


def plot_gps_alt_annotated(records, t0_global):
    """GPS altitude with apogee/landing annotations."""
    gnss = records["GNSS"]
    ns = records["NonSensor"]
    if not gnss:
        return None

    t_gnss = (get_array(gnss, "time_us") - t0_global) / 1e6
    alt = get_array(gnss, "alt_m")

    fig, ax = plt.subplots(figsize=(12, 5))
    ax.scatter(t_gnss, alt, s=DOT_SIZE, alpha=0.5, label="GPS Alt")

    # Annotate apogee / landing from nav filter
    if ns:
        t_ns = (get_array(ns, "time_us") - t0_global) / 1e6
        for i, rec in enumerate(ns):
            if rec.get("alt_apogee") and i > 0 and not ns[i - 1].get("alt_apogee"):
                ax.axvline(t_ns[i], color='tab:red', linestyle='--', alpha=0.6,
                           label='Alt Apogee')
            if rec.get("alt_landed") and i > 0 and not ns[i - 1].get("alt_landed"):
                ax.axvline(t_ns[i], color='tab:green', linestyle='--', alpha=0.6,
                           label='Landed')
            if rec.get("launch") and i > 0 and not ns[i - 1].get("launch"):
                ax.axvline(t_ns[i], color='tab:orange', linestyle='--', alpha=0.6,
                           label='Launch')

    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Altitude (m)")
    ax.set_title("GPS Altitude (Annotated)")
    # De-duplicate legend entries
    handles, labels = ax.get_legend_handles_labels()
    by_label = dict(zip(labels, handles))
    ax.legend(by_label.values(), by_label.keys())
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    return fig


def plot_gps_velocity(records, t0_global):
    """GPS velocity components (E/N/U) and speed."""
    gnss = records["GNSS"]
    if not gnss:
        return None

    t = (get_array(gnss, "time_us") - t0_global) / 1e6
    ve = get_array(gnss, "vel_e")
    vn = get_array(gnss, "vel_n")
    vu = get_array(gnss, "vel_u")
    spd = np.sqrt(ve**2 + vn**2 + vu**2)

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 8), sharex=True)

    ax1.scatter(t, ve, s=8, alpha=0.5, label="East")
    ax1.scatter(t, vn, s=8, alpha=0.5, label="North")
    ax1.scatter(t, vu, s=8, alpha=0.5, label="Up")
    ax1.set_ylabel("Velocity (m/s)")
    ax1.set_title("GPS Velocity Components")
    ax1.legend()
    ax1.grid(True, alpha=0.3)

    ax2.scatter(t, spd, s=DOT_SIZE, alpha=0.5, color='tab:purple')
    ax2.set_xlabel("Time (s)")
    ax2.set_ylabel("Speed (m/s)")
    ax2.set_title("GPS Speed")
    ax2.grid(True, alpha=0.3)

    fig.tight_layout()
    return fig


def plot_gps_ground_track(records):
    """2D ground track from GPS."""
    gnss = records["GNSS"]
    E, N, U = gnss_to_enu(gnss)
    if E.size == 0:
        return None

    valid = np.isfinite(E) & np.isfinite(N)
    if not np.any(valid):
        return None

    fig, ax = plt.subplots(figsize=(8, 8))
    ax.scatter(E[valid], N[valid], s=DOT_SIZE, alpha=0.5)
    mark_endpoints(ax, E[valid], N[valid])
    ax.set_xlabel("East (m)")
    ax.set_ylabel("North (m)")
    ax.set_title("GPS Ground Track")
    ax.set_aspect('equal')
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    return fig


def plot_gps_enu_3d(records):
    """3D ENU trajectory from GPS."""
    from mpl_toolkits.mplot3d import Axes3D  # noqa: F401

    gnss = records["GNSS"]
    E, N, U = gnss_to_enu(gnss)
    if E.size == 0:
        return None

    valid = np.isfinite(E) & np.isfinite(N) & np.isfinite(U)
    if not np.any(valid):
        return None

    fig = plt.figure(figsize=(9, 9))
    ax = fig.add_subplot(111, projection='3d')
    ax.scatter(E[valid], N[valid], U[valid], s=12, alpha=0.5, label='Path')
    mark_endpoints_3d(ax, E[valid], N[valid], U[valid])
    ax.set_xlabel("East (m)")
    ax.set_ylabel("North (m)")
    ax.set_zlabel("Up (m)")
    ax.set_title("GPS ENU Trajectory (3D)")
    try:
        ax.set_box_aspect((1, 1, 1))
    except Exception:
        pass
    ax.legend()
    fig.tight_layout()
    return fig


def plot_gps_enu_2d(records):
    """2D ENU views from GPS: East-Up, North-Up, East-North."""
    gnss = records["GNSS"]
    E, N, U = gnss_to_enu(gnss)
    if E.size == 0:
        return None

    valid = np.isfinite(E) & np.isfinite(N) & np.isfinite(U)
    if not np.any(valid):
        return None
    Ev, Nv, Uv = E[valid], N[valid], U[valid]

    fig, axes = plt.subplots(1, 3, figsize=(18, 6))
    titles = ["East vs Up", "North vs Up", "East vs North"]
    pairs = [(Ev, Uv), (Nv, Uv), (Ev, Nv)]
    xlabs = ["East (m)", "North (m)", "East (m)"]
    ylabs = ["Up (m)", "Up (m)", "North (m)"]

    for ax, title, (px, py), xl, yl in zip(axes, titles, pairs, xlabs, ylabs):
        ax.scatter(px, py, s=12, alpha=0.5)
        ax.axhline(0, linewidth=0.6, color='k')
        ax.axvline(0, linewidth=0.6, color='k')
        ax.set_aspect('equal', adjustable='box')
        ax.set_xlabel(xl)
        ax.set_ylabel(yl)
        ax.set_title(title)
        ax.grid(True, alpha=0.3)

    fig.suptitle("GPS ENU Views", fontsize=13)
    fig.tight_layout()
    return fig


def plot_attitude(records, t0_global):
    """Roll, Pitch, Yaw from nav filter."""
    ns = records["NonSensor"]
    if not ns:
        return None

    t = (get_array(ns, "time_us") - t0_global) / 1e6
    fig, ax = plt.subplots(figsize=(12, 5))

    ax.scatter(t, get_array(ns, "roll"), s=8, alpha=0.5, color='tab:blue', label="Roll")
    ax.scatter(t, get_array(ns, "pitch"), s=8, alpha=0.5, color='tab:orange', label="Pitch")
    ax.scatter(t, get_array(ns, "yaw"), s=8, alpha=0.5, color='tab:green', label="Yaw")

    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Angle (deg)")
    ax.set_title("Attitude (Roll / Pitch / Yaw)")
    ax.legend()
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    return fig


def plot_roll_cmd_gyro(records, t0_global):
    """Overlay: Roll, Roll Command, and Gyro X."""
    ns  = records["NonSensor"]
    imu = records["ISM6HG256"]
    if not ns and not imu:
        return None

    fig, ax1 = plt.subplots(figsize=(12, 5))

    lines, labels = [], []

    if ns:
        t_ns = (get_array(ns, "time_us") - t0_global) / 1e6
        l1 = ax1.scatter(t_ns, get_array(ns, "roll"), s=DOT_SIZE, alpha=0.5,
                         color='tab:blue', label="Roll (deg)")
        lines.append(l1)
        labels.append("Roll (deg)")

    if imu:
        t_imu = (get_array(imu, "time_us") - t0_global) / 1e6
        l2 = ax1.scatter(t_imu, get_array(imu, "gyro_x"), s=12, alpha=0.3,
                         color='tab:green', label="Gyro X (dps)")
        lines.append(l2)
        labels.append("Gyro X (dps)")

    ax1.set_xlabel("Time (s)")
    ax1.set_ylabel("Roll / Gyro X (deg, deg/s)", color='tab:blue')
    ax1.tick_params(axis='y', labelcolor='tab:blue')
    ax1.grid(True, alpha=0.3)

    # Roll command on separate right-hand axis with zero-aligned Y axes
    if ns:
        ax2 = ax1.twinx()
        roll_cmd = get_array(ns, "roll_cmd")
        l3 = ax2.scatter(t_ns, roll_cmd, s=DOT_SIZE, alpha=0.5,
                         color='tab:orange', label="Roll Command (deg)")

        cmd_min, cmd_max = float(np.nanmin(roll_cmd)), float(np.nanmax(roll_cmd))
        margin = max(0.5, (cmd_max - cmd_min) * 0.1)
        cmd_lo, cmd_hi = cmd_min - margin, cmd_max + margin

        ax1_lo, ax1_hi = ax1.get_ylim()

        # Fraction where 0 sits in each range
        f1 = -ax1_lo / (ax1_hi - ax1_lo) if ax1_hi != ax1_lo else 0.5
        f2 = -cmd_lo / (cmd_hi - cmd_lo) if cmd_hi != cmd_lo else 0.5

        f = max(f1, f2)
        f = max(0.05, min(0.95, f))

        # Scale each axis so 0 is at fraction f from the bottom
        ax1_range = max(abs(ax1_lo / f) if f > 0 else ax1_hi,
                        abs(ax1_hi / (1 - f)) if f < 1 else -ax1_lo)
        ax1.set_ylim(-f * ax1_range, (1 - f) * ax1_range)

        cmd_range = max(abs(cmd_lo / f) if f > 0 else cmd_hi,
                        abs(cmd_hi / (1 - f)) if f < 1 else -cmd_lo)
        ax2.set_ylim(-f * cmd_range, (1 - f) * cmd_range)

        ax2.set_ylabel("Roll Command (deg)", color='tab:orange')
        ax2.tick_params(axis='y', labelcolor='tab:orange')
        lines.append(l3)
        labels.append("Roll Command (deg)")

    ax1.legend(lines, labels, loc='upper right')
    ax1.set_title("Roll / Roll Cmd / Gyro X")
    fig.tight_layout()
    return fig


def plot_flight_stabilization(records, t0_global):
    """Flight stabilization telemetry (FLIGHT_STABILIZATION_TELEM_MSG, ~10 Hz during guided coast).

    Top: commanded pre-mix fin deflections (pitch/yaw) — the flight stabilization analogue
    of roll_cmd — plus the roll command from NonSensor for context.
    Bottom: flight stabilization internals (LOS angle, lateral offset, closing velocity).
    """
    # Steering frames only: the status frames sent while flight stabilization is enabled
    # but not steering carry no commands.
    g = [r for r in records["FlightStabilization"] if r["active"]]
    if not g:
        return None

    t = (get_array(g, "time_us") - t0_global) / 1e6
    has_fin = g[0].get("pitch_fin_cmd") is not None

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 9), sharex=True)

    # --- Top: commanded fin deflections ---
    if has_fin:
        ax1.scatter(t, get_array(g, "pitch_fin_cmd"), s=DOT_SIZE, alpha=0.6,
                    color='tab:red', label="Pitch fin cmd (deg)")
        ax1.scatter(t, get_array(g, "yaw_fin_cmd"), s=DOT_SIZE, alpha=0.6,
                    color='tab:green', label="Yaw fin cmd (deg)")
    else:
        ax1.text(0.5, 0.5, "No fin-command fields (legacy 15-byte log)",
                 transform=ax1.transAxes, ha='center', va='center',
                 color='gray', fontsize=11)
    ns = records["NonSensor"]
    if ns:
        t_ns = (get_array(ns, "time_us") - t0_global) / 1e6
        ax1.scatter(t_ns, get_array(ns, "roll_cmd"), s=8, alpha=0.3,
                    color='tab:orange', label="Roll cmd (deg)")
    ax1.set_ylabel("Commanded deflection (deg)")
    ax1.set_title("Flight stabilization commanded fin deflections")
    ax1.legend(loc='upper right')
    ax1.grid(True, alpha=0.3)

    # --- Bottom: flight stabilization internals ---
    ax2.scatter(t, get_array(g, "los_angle"), s=DOT_SIZE, alpha=0.6,
                color='tab:blue', label="LOS angle (deg)")
    ax2.scatter(t, get_array(g, "lateral_offset"), s=DOT_SIZE, alpha=0.6,
                color='tab:purple', label="Lateral offset (m)")
    ax2.set_xlabel("Time (s)")
    ax2.set_ylabel("LOS angle (deg) / offset (m)")
    ax2.grid(True, alpha=0.3)
    # Closing velocity on a separate right-hand axis (different scale).
    ax2b = ax2.twinx()
    ax2b.scatter(t, get_array(g, "closing_vel"), s=8, alpha=0.3,
                 color='tab:gray', label="Closing vel (m/s)")
    ax2b.set_ylabel("Closing velocity (m/s)", color='tab:gray')
    ax2b.tick_params(axis='y', labelcolor='tab:gray')
    l1, lab1 = ax2.get_legend_handles_labels()
    l2, lab2 = ax2b.get_legend_handles_labels()
    ax2.legend(l1 + l2, lab1 + lab2, loc='upper right')
    ax2.set_title("Flight stabilization internals (LOS / offset / closing velocity)")

    fig.tight_layout()
    return fig


def plot_nav_altitude(records, t0_global):
    """Nav filter altitude (u_pos) and baro alt rate."""
    ns = records["NonSensor"]
    if not ns:
        return None

    t = (get_array(ns, "time_us") - t0_global) / 1e6
    u_pos = get_array(ns, "u_pos")
    alt_rate = get_array(ns, "baro_alt_rate")

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 8), sharex=True)

    ax1.scatter(t, u_pos, s=DOT_SIZE, alpha=0.5)
    ax1.set_ylabel("Up Position (m)")
    ax1.set_title("Nav Filter Altitude")
    ax1.grid(True, alpha=0.3)

    ax2.scatter(t, alt_rate, s=DOT_SIZE, alpha=0.5, color='tab:orange')
    ax2.set_xlabel("Time (s)")
    ax2.set_ylabel("Alt Rate (m/s)")
    ax2.set_title("Barometric Altitude Rate")
    ax2.grid(True, alpha=0.3)

    fig.tight_layout()
    return fig


def plot_nav_velocity(records, t0_global):
    """Nav filter velocity (E/N/U)."""
    ns = records["NonSensor"]
    if not ns:
        return None

    t = (get_array(ns, "time_us") - t0_global) / 1e6
    fig, ax = plt.subplots(figsize=(12, 5))

    ax.scatter(t, get_array(ns, "e_vel"), s=8, alpha=0.5, color='tab:blue', label="East")
    ax.scatter(t, get_array(ns, "n_vel"), s=8, alpha=0.5, color='tab:orange', label="North")
    ax.scatter(t, get_array(ns, "u_vel"), s=8, alpha=0.5, color='tab:green', label="Up")

    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Velocity (m/s)")
    ax.set_title("Nav Filter Velocity (ENU)")
    ax.legend()
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    return fig


def plot_rocket_state(records, t0_global):
    """Rocket state over time."""
    ns = records["NonSensor"]
    if not ns:
        return None

    t = (get_array(ns, "time_us") - t0_global) / 1e6
    states = get_array(ns, "rocket_state")

    fig, ax = plt.subplots(figsize=(12, 3))
    ax.scatter(t, states, s=DOT_SIZE, alpha=0.6)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("State")
    ax.set_title("Rocket State")
    ax.set_yticks(list(ROCKET_STATES.keys()))
    ax.set_yticklabels(list(ROCKET_STATES.values()))
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    return fig


def plot_nav_pos_3d(records, t0_global):
    """3D nav filter position (ENU)."""
    from mpl_toolkits.mplot3d import Axes3D  # noqa: F401

    ns = records["NonSensor"]
    if not ns:
        return None

    e = get_array(ns, "e_pos")
    n = get_array(ns, "n_pos")
    u = get_array(ns, "u_pos")

    fig = plt.figure(figsize=(9, 9))
    ax = fig.add_subplot(111, projection='3d')
    ax.scatter(e, n, u, s=8, alpha=0.4, label='Nav Path')
    mark_endpoints_3d(ax, e, n, u)
    ax.set_xlabel("East (m)")
    ax.set_ylabel("North (m)")
    ax.set_zlabel("Up (m)")
    ax.set_title("Nav Filter Position (3D)")
    try:
        ax.set_box_aspect((1, 1, 1))
    except Exception:
        pass
    ax.legend()
    fig.tight_layout()
    return fig


def plot_nav_pos_2d(records, t0_global):
    """2D nav filter position views: East-Up, North-Up, East-North."""
    ns = records["NonSensor"]
    if not ns:
        return None

    e = get_array(ns, "e_pos")
    n = get_array(ns, "n_pos")
    u = get_array(ns, "u_pos")

    fig, axes = plt.subplots(1, 3, figsize=(18, 6))
    titles = ["East vs Up", "North vs Up", "East vs North"]
    pairs = [(e, u), (n, u), (e, n)]
    xlabs = ["East (m)", "North (m)", "East (m)"]
    ylabs = ["Up (m)", "Up (m)", "North (m)"]

    for ax, title, (px, py), xl, yl in zip(axes, titles, pairs, xlabs, ylabs):
        ax.scatter(px, py, s=12, alpha=0.5, color='tab:blue')
        ax.axhline(0, linewidth=0.6, color='k')
        ax.axvline(0, linewidth=0.6, color='k')
        ax.set_aspect('equal', adjustable='box')
        ax.set_xlabel(xl)
        ax.set_ylabel(yl)
        ax.set_title(title)
        ax.grid(True, alpha=0.3)

    fig.suptitle("Nav Filter Position (ENU)", fontsize=13)
    fig.tight_layout()
    return fig


def plot_press_vs_gps_alt(records, t0_global):
    """Overlay: BMP585-derived altitude vs GPS altitude."""
    baro = records["BMP585"]
    gnss = records["GNSS"]
    if not baro and not gnss:
        return None

    fig, ax = plt.subplots(figsize=(12, 5))

    if baro:
        t_b = (get_array(baro, "time_us") - t0_global) / 1e6
        p = get_array(baro, "pressure_pa")
        p0 = float(p[0]) if p[0] > 0 else 101325.0
        alt_baro = np.array([pressure_to_altitude(pp, p0) for pp in p])
        ax.scatter(t_b, alt_baro, s=8, alpha=0.5, color='tab:blue', label="Baro Alt (m)")

    if gnss:
        t_g = (get_array(gnss, "time_us") - t0_global) / 1e6
        alt_gps = get_array(gnss, "alt_m")
        # Offset GPS alt to start at ~0 like baro
        valid = np.isfinite(alt_gps) & (alt_gps != 0)
        if np.any(valid):
            alt_gps_rel = alt_gps - alt_gps[np.argmax(valid)]
            ax.scatter(t_g, alt_gps_rel, s=8, alpha=0.5, color='tab:orange',
                       label="GPS Alt (m, rel)")

    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Altitude (m)")
    ax.set_title("Baro vs GPS Altitude")
    ax.legend()
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    return fig


def plot_nav_vs_gps_pos(records, t0_global):
    """Nav filter position vs GPS-derived ENU in 2D views."""
    gnss = records["GNSS"]
    ns = records["NonSensor"]
    if not gnss and not ns:
        return None

    gE, gN, gU = gnss_to_enu(gnss)
    nE = get_array(ns, "e_pos") if ns else np.array([])
    nN = get_array(ns, "n_pos") if ns else np.array([])
    nU = get_array(ns, "u_pos") if ns else np.array([])

    fig, axes = plt.subplots(1, 3, figsize=(18, 6))
    titles = ["East vs Up", "North vs Up", "East vs North"]
    g_pairs = [(gE, gU), (gN, gU), (gE, gN)]
    n_pairs = [(nE, nU), (nN, nU), (nE, nN)]
    x_labs = ["East (m)", "North (m)", "East (m)"]
    y_labs = ["Up (m)", "Up (m)", "North (m)"]

    for ax, title, (gx, gy), (nx, ny), xl, yl in zip(
            axes, titles, g_pairs, n_pairs, x_labs, y_labs):
        if gx.size > 0:
            ax.scatter(gx, gy, s=12, alpha=0.4, color='tab:orange', label='GPS ENU')
        if nx.size > 0:
            ax.scatter(nx, ny, s=12, alpha=0.4, color='tab:blue', label='Nav Filter')
        ax.axhline(0, linewidth=0.6, color='k')
        ax.axvline(0, linewidth=0.6, color='k')
        ax.set_aspect('equal', adjustable='box')
        ax.set_xlabel(xl)
        ax.set_ylabel(yl)
        ax.set_title(title)
        ax.grid(True, alpha=0.3)
        ax.legend()

    fig.suptitle("Nav Filter vs GPS-derived Position", fontsize=13)
    fig.tight_layout()
    return fig


# ---------- User Input Variables ----------
# Set these before running the script:

#BINARY_FILE = "/Users/christianpedersen/Documents/Hobbies/Model Rockets/TestFlights/2026_03_08/Raw Downloads/Goblin Flight 2 F52/flight_20260308_190239.bin"
#BINARY_FILE = "/Users/christianpedersen/Downloads/flight_20260309_233258.bin"
BINARY_FILE = "/Users/christianpedersen/Downloads/flight_20260331_192916.bin"
OUTPUT_DIR  = "/Users/christianpedersen/Downloads/simflight_20260331_analysis"
SHOW_PLOTS  = False    # True = show interactive matplotlib windows
TIME_WINDOW = None     # (t_start, t_end) in seconds, or None for all data

# ---------- Plot chooser (True = generate, False = skip) ----------
PLOTS = {
    # Sensor data
    "acc_sats":          True,
    "acc_low_g":         True,
    "acc_high_g":        True,
    "acc_overlay":       True,
    "gyro":              True,
    "pressure":          True,
    "temperature":       True,
    "magnetometer":      False,   # X axis broken
    # Power
    "voltage":           True,
    "current":           True,
    "soc":               True,
    # GPS
    "gps_altitude":      True,
    "gps_alt_annotated": True,
    "gps_velocity":      True,
    "ground_track":      True,
    "gps_enu_3d":        True,
    "gps_enu_2d":        True,
    # Nav filter
    "attitude":          True,
    "roll_cmd_gyro":     True,
    "nav_altitude":      True,
    "nav_velocity":      True,
    "rocket_state":      True,
    "nav_pos_3d":        True,
    "nav_pos_2d":        True,
    # Comparisons
    "press_vs_gps_alt":  True,
    "nav_vs_gps_pos":    True,
}
# ------------------------------------------


# ---------- Main ----------

def main(filepath=BINARY_FILE, output_dir=OUTPUT_DIR, show_plots=SHOW_PLOTS,
         time_window=TIME_WINDOW, plots=PLOTS):
    if not os.path.isfile(filepath):
        print(f"Error: File not found: {filepath}")
        sys.exit(1)

    print(f"Parsing: {filepath}")
    print(f"File size: {os.path.getsize(filepath):,} bytes")
    print()

    records, stats, config = parse_binary_file(filepath)

    # Print stats
    print("=" * 60)
    print("PARSING STATISTICS")
    print("=" * 60)
    print(f"  File size:     {stats['file_size']:>12,} bytes")
    print(f"  Total frames:  {stats['total_frames']:>12,}")
    print(f"  Good CRC:      {stats['good_crc']:>12,}")
    print(f"  Bad CRC:       {stats['bad_crc']:>12,}")
    if stats['total_frames'] > 0:
        pct = 100.0 * stats['good_crc'] / stats['total_frames']
        print(f"  CRC pass rate: {pct:>11.1f}%")
    print()
    print("  Message counts:")
    for name, count in sorted(stats["type_counts"].items(), key=lambda x: -x[1]):
        print(f"    {name:<24s} {count:>8,}")
    print()
    # The mosaic-G5's SBF blocks, if this log has them (nothing otherwise)
    print_gnss_sbf_summary(records["GNSS_RTCM"])
    # The PX1105R's SkyTraq frames, the same way
    print_gnss_skytraq_summary(records["GNSS_RTCM"])
    # #1800: where the flight computer lost records or GNSS frames of its own
    print_fc_log_losses(records["FcStatus"])

    # Print sensor configuration
    print("  Sensor configuration:")
    print(f"    Low-G FS:      ±{config['low_g_fs_g']}g")
    print(f"    High-G FS:     ±{config['high_g_fs_g']}g")
    print(f"    Gyro FS:       ±{config['gyro_fs_dps']} dps")
    print(f"    ISM6 rot Z:    {config['ism6_rot_z_deg']:.1f}°")
    print(f"    MMC rot Z:     {config['mmc_rot_z_deg']:.1f}°")
    print(f"    HG bias:       ({config['hg_bias'][0]:.2f}, "
          f"{config['hg_bias'][1]:.2f}, {config['hg_bias'][2]:.2f}) m/s²")
    mode_names = {0: "default", 1: "manual", 2: "auto-snap", 3: "auto-exact"}
    mode = mode_names.get(config["b2r_mode"], "pre-v3 log")
    print(f"    Board→rocket:  {b2r_code_name(config['b2r_code'])} ({mode})")
    if config["mag_type"] is None:
        mag_desc = "pre-v6 log — assuming IIS2MDC"
    else:
        mag_desc = MAG_TYPE_NAMES.get(config["mag_type"],
                                      f"unknown ({config['mag_type']}) — assuming IIS2MDC")
    print(f"    I2C mag:       {mag_desc} ({config['mag_ut_per_lsb']:.4f} µT/LSB)")
    print()

    # Determine global t0 (earliest timestamp)
    all_t0 = []
    for recs in records.values():
        if recs and "time_us" in recs[0]:
            all_t0.append(recs[0]["time_us"])
    if not all_t0:
        print("No data to plot!")
        sys.exit(0)
    t0_global = min(all_t0)

    # Apply time window filter
    if time_window is not None:
        tw_start, tw_end = time_window
        records = filter_records_by_time(records, t0_global, tw_start, tw_end)
        print(f"  Time window:   [{tw_start:.1f}, {tw_end:.1f}] s")

    # Print data summaries
    for name, recs in records.items():
        if recs:
            t_start = (recs[0].get("time_us", 0) - t0_global) / 1e6
            t_end = (recs[-1].get("time_us", 0) - t0_global) / 1e6
            dur = t_end - t_start
            print(f"  {name:<12s}: {len(recs):>8,} samples, "
                  f"t=[{t_start:.1f}, {t_end:.1f}] s  ({dur:.1f}s)")
    print()

    # Output directory
    if output_dir:
        out_dir = output_dir
    else:
        out_dir = os.path.dirname(os.path.abspath(filepath))
    os.makedirs(out_dir, exist_ok=True)

    base_name = os.path.splitext(os.path.basename(filepath))[0]
    if time_window is not None:
        base_name += f"_t{time_window[0]:.0f}-{time_window[1]:.0f}s"

    # Generate all plots
    plot_funcs = [
        # --- Sensor data ---
        ("acc_sats",         lambda: plot_acc_sats(records, t0_global)),
        ("acc_low_g",        lambda: plot_acc_low_g(records, t0_global)),
        ("acc_high_g",       lambda: plot_acc_high_g(records, t0_global)),
        ("acc_overlay",      lambda: plot_acc_overlay(records, t0_global)),
        ("gyro",             lambda: plot_gyro_xyz(records, t0_global)),
        ("pressure",         lambda: plot_pressure(records, t0_global)),
        ("temperature",      lambda: plot_temperature(records, t0_global)),
        ("magnetometer",     lambda: plot_magnetometer(records, t0_global)),
        # --- Power ---
        ("voltage",          lambda: plot_voltage(records, t0_global)),
        ("current",          lambda: plot_current(records, t0_global)),
        ("soc",              lambda: plot_soc(records, t0_global)),
        # --- GPS ---
        ("gps_altitude",     lambda: plot_gps_altitude(records, t0_global)),
        ("gps_alt_annotated",lambda: plot_gps_alt_annotated(records, t0_global)),
        ("gps_velocity",     lambda: plot_gps_velocity(records, t0_global)),
        ("ground_track",     lambda: plot_gps_ground_track(records)),
        ("gps_enu_3d",       lambda: plot_gps_enu_3d(records)),
        ("gps_enu_2d",       lambda: plot_gps_enu_2d(records)),
        # --- Nav filter ---
        ("attitude",         lambda: plot_attitude(records, t0_global)),
        ("roll_cmd_gyro",    lambda: plot_roll_cmd_gyro(records, t0_global)),
        ("flight_stabilization",         lambda: plot_flight_stabilization(records, t0_global)),
        ("nav_altitude",     lambda: plot_nav_altitude(records, t0_global)),
        ("nav_velocity",     lambda: plot_nav_velocity(records, t0_global)),
        ("rocket_state",     lambda: plot_rocket_state(records, t0_global)),
        ("nav_pos_3d",       lambda: plot_nav_pos_3d(records, t0_global)),
        ("nav_pos_2d",       lambda: plot_nav_pos_2d(records, t0_global)),
        # --- Comparisons ---
        ("press_vs_gps_alt", lambda: plot_press_vs_gps_alt(records, t0_global)),
        ("nav_vs_gps_pos",   lambda: plot_nav_vs_gps_pos(records, t0_global)),
    ]

    # Filter to enabled plots
    total = len(plot_funcs)
    plot_funcs = [(n, f) for n, f in plot_funcs if plots.get(n, True)]
    print(f"  Generating {len(plot_funcs)} of {total} plots")
    print()

    saved = 0
    for name, func in plot_funcs:
        fig = func()
        if fig is not None:
            png_path = os.path.join(out_dir, f"{base_name}_{name}.png")
            fig.savefig(png_path, dpi=FIGURE_DPI, bbox_inches='tight')
            print(f"  Saved: {png_path}")
            saved += 1
            if not show_plots:
                plt.close(fig)

    print(f"\n{saved} plots saved to {out_dir}")

    if show_plots:
        plt.show(block=True)
        plt.close('all')


if __name__ == "__main__":
    main()
