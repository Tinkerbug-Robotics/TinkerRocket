"""The flight computer's status record (FC_STATUS_MSG, 0x92), v1 to v7.

v2 (#1409) appends scap_mv: the hold-up supercap voltage the Tinker-Mantis
V10/V11 flight computer reads on its GPIO17, valid with FCS_SCAP_SENSE (0x04),
0xFFFF when its ADC did not answer. No log in the repo carries the record, so
the frames here are synthesised with the framing the out computer writes:
[AA 55 AA 55][type][len][payload][CRC16 BE]. The 7-byte layout and the 5-byte
v1 prefix are pinned on the firmware side by static_asserts in
RocketComputerTypes.h (and test_rocket_computer_types); this pins the Python
reading of both lengths.
"""

from __future__ import annotations

import struct
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
if str(REPO_ROOT / "Data_Analysis") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "Data_Analysis"))

import plot_flight_data_mini as pfd  # noqa: E402

PREAMBLE = bytes([0xAA, 0x55, 0xAA, 0x55])
CAMERA, VOTES, SENSE = 0x01, 0x02, 0x04


def frame(payload: bytes) -> bytes:
    body = bytes([0x92, len(payload)]) + payload
    crc = pfd.crc16(body)
    return PREAMBLE + body + bytes([crc >> 8, crc & 0xFF])


def v1(time_us: int, flags: int) -> bytes:
    return struct.pack("<IB", time_us, flags)


def v2(time_us: int, flags: int, scap_mv: int) -> bytes:
    return struct.pack("<IBH", time_us, flags, scap_mv)


def v3(time_us: int, flags: int, scap_mv: int, i2s: int, gnss: int, raw: int, send: int = 0) -> bytes:
    return struct.pack("<IBHIIII", time_us, flags, scap_mv, i2s, send, gnss, raw)


def test_registered_with_every_firmware_size():
    assert pfd.MSG_FC_STATUS == 0x92
    assert pfd.MSG_EXPECTED_LEN[0x92] == (5, 7, 23, 24, 26, 31, 32)
    assert pfd.FCS_SCAP_SENSE == SENSE
    assert pfd.FCS_SCAP_NO_READING == 0xFFFF


def test_v1_and_v2_in_one_log(tmp_path):
    p = tmp_path / "flight_fcs.bin"
    p.write_bytes(
        frame(v1(1_000_000, CAMERA))              # an FC image from before #1409
        + frame(v2(1_200_000, SENSE, 2487))       # a V10 with its cap charged
        + frame(v2(1_400_000, SENSE | VOTES, 0))  # an empty cap: a reading of 0 V
        + frame(v2(1_600_000, SENSE, 0xFFFF))     # a V10 whose ADC did not answer
        + frame(v2(1_800_000, CAMERA, 0xFFFF))    # any other board: no sense line
        + frame(v2(2_000_000, 0, 2500))           # a stray field without the flag
        + frame(b"\x00" * 6)                      # neither length: skipped
        + b"\x00" * 16)
    records, _stats, _config = pfd.parse_binary_file(str(p))
    rows = records["FcStatus"]
    assert [r["time_us"] for r in rows] == [1_000_000, 1_200_000, 1_400_000,
                                            1_600_000, 1_800_000, 2_000_000]

    old = rows[0]
    assert old["fc_camera_engaged"] is True and old["fc_raw_votes_withheld"] is False
    assert old["scap_v"] is None          # v1 never carried it

    assert rows[1]["scap_v"] == 2.487
    assert rows[1]["fc_camera_engaged"] is False
    assert rows[2]["scap_v"] == 0.0 and rows[2]["fc_raw_votes_withheld"] is True
    assert rows[3]["scap_v"] is None      # the sense, but no reading
    assert rows[4]["scap_v"] is None and rows[4]["fc_camera_engaged"] is True
    assert rows[5]["scap_v"] is None      # the flag gates the field
    assert all(r["gnss_imu"] == 0 for r in rows)   # no board reported in any
    assert all(r["mount"] == 0 for r in rows)      # nor a mounting state


def test_gnss_imu_aiding_bits(tmp_path):
    # Bits 3-4: the gnss-sdr-dev board's IMU aiding, beside the other flags
    p = tmp_path / "flight_fcs_gi.bin"
    p.write_bytes(
        frame(v2(1_000_000, SENSE | (1 << 3), 2487))           # aiding
        + frame(v2(1_200_000, CAMERA | (2 << 3), 0xFFFF))     # not aiding
        + frame(v1(1_400_000, VOTES | (3 << 3)))              # refused, in a v1 frame
        + b"\x00" * 16)
    records, _stats, _config = pfd.parse_binary_file(str(p))
    rows = records["FcStatus"]
    assert pfd.FCS_GNSS_IMU_MASK == 0x18 and pfd.FCS_GNSS_IMU_SHIFT == 3
    assert [r["gnss_imu"] for r in rows] == [1, 2, 3]
    assert rows[0]["scap_v"] == 2.487                  # the other flags are untouched
    assert rows[1]["fc_camera_engaged"] is True
    assert rows[2]["fc_raw_votes_withheld"] is True


def test_mount_bits(tmp_path):
    # Bits 5-6 (#1755): an AUTO mounting's pad confirmation, beside the GNSS
    # IMU's bits 3-4 and the other flags
    p = tmp_path / "flight_fcs_mo.bin"
    p.write_bytes(
        frame(v2(1_000_000, SENSE | (1 << 5), 2487))                  # confirmed lately
        + frame(v2(1_200_000, CAMERA | (2 << 5) | (1 << 3), 0xFFFF))  # not, with the board aiding
        + frame(v1(1_400_000, VOTES | (3 << 3)))                      # a manual code: none
        + frame(v1(1_600_000, 0xFF))                                  # every bit set
        + b"\x00" * 16)
    records, _stats, _config = pfd.parse_binary_file(str(p))
    rows = records["FcStatus"]
    assert pfd.FCS_MOUNT_MASK == 0x60 and pfd.FCS_MOUNT_SHIFT == 5
    assert pfd.FCS_MOUNT_MASK & pfd.FCS_GNSS_IMU_MASK == 0
    assert [r["mount"] for r in rows] == [1, 2, 0, 3]
    assert [r["gnss_imu"] for r in rows] == [0, 1, 3, 3]   # the GNSS IMU's bits untouched
    assert rows[0]["scap_v"] == 2.487
    assert rows[1]["fc_camera_engaged"] is True
    assert rows[2]["fc_raw_votes_withheld"] is True
    # bit 7: the attitude sent to the gnss-sdr-dev board withheld (its heading unset)
    assert pfd.FCS_SDR_ATT_WITHHELD == 0x80
    assert [r["sdr_att_withheld"] for r in rows] == [False, False, False, True]


def test_v3_carries_the_flight_computers_log_losses(tmp_path):
    # #1800: four counts since the FC's boot, after v2's scap_mv; v1 and v2
    # frames have none
    p = tmp_path / "flight_fcs_v3.bin"
    p.write_bytes(
        frame(v2(1_000_000, SENSE, 2487))                       # an FC from before #1800
        + frame(v3(1_200_000, SENSE, 2487, 0, 0, 0))
        + frame(v3(1_400_000, CAMERA, 0xFFFF, 70_000, 3, 0x01020304, send=9))
        + b"\x00" * 16)
    records, _stats, _config = pfd.parse_binary_file(str(p))
    rows = records["FcStatus"]
    assert [r["time_us"] for r in rows] == [1_000_000, 1_200_000, 1_400_000]
    assert all(rows[0][f] is None for f in ("i2s_drops", "i2s_send_fails", "gnss_frame_drops", "raw_rec_drops"))
    assert rows[0]["scap_v"] == 2.487
    assert rows[1]["scap_v"] == 2.487                          # v3 keeps v2's reading
    assert (rows[1]["i2s_drops"], rows[1]["i2s_send_fails"], rows[1]["gnss_frame_drops"], rows[1]["raw_rec_drops"]) == (0, 0, 0, 0)
    assert (rows[2]["i2s_drops"], rows[2]["i2s_send_fails"], rows[2]["gnss_frame_drops"],
            rows[2]["raw_rec_drops"]) == (70_000, 9, 3, 0x01020304)
    assert rows[2]["fc_camera_engaged"] is True


def v4(time_us: int, flags: int, why: int) -> bytes:
    return v3(time_us, flags, 0xFFFF, 0, 0, 0) + bytes([why])


def test_v4_says_why_the_gnss_imu_is_not_green(tmp_path):
    # v4 appends one byte: FCS_GNSS_IMU_WHY_*, 0 none; v1-v3 frames have none
    p = tmp_path / "flight_fcs_v4.bin"
    p.write_bytes(
        frame(v3(1_000_000, 2 << 3, 0xFFFF, 0, 0, 0))     # an FC from before v4: amber, no reason
        + frame(v4(1_200_000, 2 << 3, 6))                 # amber: the vertical only, no attitude sent
        + frame(v4(1_400_000, 3 << 3, 9))                 # red: its IMU off
        + frame(v4(1_600_000, 1 << 3, 0))                 # green: none
        + b"\x00" * 16)
    records, _stats, _config = pfd.parse_binary_file(str(p))
    rows = records["FcStatus"]
    assert [r["time_us"] for r in rows] == [1_000_000, 1_200_000, 1_400_000, 1_600_000]
    assert [r["gnss_imu"] for r in rows] == [2, 2, 3, 1]
    assert [r["gnss_imu_why"] for r in rows] == [None, 6, 9, 0]
    assert rows[1]["i2s_drops"] == 0                       # v4 keeps v3's counts


def v5(time_us: int, flags: int, why: int, tracked: int, cn0_max: int) -> bytes:
    return v4(time_us, flags, why) + bytes([tracked, cn0_max])


def test_v5_says_what_the_receiver_tracks(tmp_path):
    # v5 appends two bytes: the satellites the receiver tracks with a signal,
    # fix or no fix, and the strongest signal (dB-Hz); 255 in the first is "no
    # count" (a receiver whose driver gives none). v1-v4 frames have neither.
    p = tmp_path / "flight_fcs_v5.bin"
    p.write_bytes(
        frame(v4(1_000_000, 0, 0))                        # an FC from before v5
        + frame(v5(1_200_000, 0, 0, 7, 42))               # the PX100 of 2026-12-12: 7 tracked, none in a fix
        + frame(v5(1_400_000, 0, 0, 0, 0))                # a receiver that hears nothing: a count of 0
        + frame(v5(1_600_000, 0, 0, 255, 255))            # the mosaic-G5, the gnss-sdr-dev board: no count
        + frame(v5(1_800_000, 0, 0, 255, 40))             # no count, whatever the signal byte holds
        + frame(v5(2_000_000, 2 << 3, 3, 254, 255))       # both at their limits, beside v4's reason
        + frame(v4(2_200_000, 0, 0) + b"\x07")            # 25 bytes: no version, skipped
        + b"\x00" * 16)
    records, _stats, _config = pfd.parse_binary_file(str(p))
    rows = records["FcStatus"]
    assert [r["time_us"] for r in rows] == [1_000_000, 1_200_000, 1_400_000, 1_600_000, 1_800_000, 2_000_000]
    assert [r["gnss_tracked"] for r in rows] == [None, 7, 0, None, None, 254]
    assert [r["gnss_cn0_max"] for r in rows] == [None, 42, 0, None, None, 255]
    assert rows[5]["gnss_imu"] == 2 and rows[5]["gnss_imu_why"] == 3   # v5 keeps v4's reason
    assert rows[1]["i2s_drops"] == 0                                    # and v3's counts


def v6(time_us: int, restarts: int, restarts_ok: int, chip_id: int) -> bytes:
    return v5(time_us, 0, 0, 7, 42) + struct.pack("<HHB", restarts, restarts_ok, chip_id)


def test_v6_counts_the_barometers_restarts(tmp_path):
    # v6 appends the barometer's restarts since boot: soft resets sent a BMP585
    # that stopped converting, those it answered, and the chip ID the last one
    # read back. Monarch's (BARC 2026-12-13) went silent and the log could not
    # say whether the chip was dead; v1-v5 frames carry none.
    p = tmp_path / "flight_fcs_v6.bin"
    p.write_bytes(
        frame(v5(1_000_000, 0, 0, 7, 42))                 # an FC from before v6
        + frame(v6(1_200_000, 0, 0, 0))                   # no restart yet
        + frame(v6(1_400_000, 1, 1, 0x50))                # silent once, it answered and came back
        + frame(v6(1_600_000, 9, 1, 0xFF))                # silent again: eight more, no chip talking
        + frame(v6(1_800_000, 65535, 65535, 0x51))        # both counts saturated
        + frame(v6(2_000_000, 1, 1, 0x50)[:30])           # 30 bytes: no version, skipped
        + b"\x00" * 16)
    records, _stats, _config = pfd.parse_binary_file(str(p))
    rows = records["FcStatus"]
    assert [r["time_us"] for r in rows] == [1_000_000, 1_200_000, 1_400_000, 1_600_000, 1_800_000]
    assert [r["baro_restarts"] for r in rows] == [None, 0, 1, 9, 65535]
    assert [r["baro_restarts_ok"] for r in rows] == [None, 0, 1, 1, 65535]
    assert [r["baro_chip_id"] for r in rows] == [None, 0, 0x50, 0xFF, 0x51]
    assert rows[2]["gnss_tracked"] == 7 and rows[2]["gnss_cn0_max"] == 42   # v6 keeps v5's tracking


def v7(time_us: int, no_gnss_why: int) -> bytes:
    return v6(time_us, 1, 1, 0x50) + bytes([no_gnss_why])


def test_v7_says_why_the_filter_started_without_gnss(tmp_path):
    # v7 appends one byte: FCS_NO_GNSS_WHY_*. The health word's GNSS-absent bit
    # says only that it did, and since #1762 a working receiver indoors gets that
    # bit as a dead one does; v1-v6 frames carry no reason.
    p = tmp_path / "flight_fcs_v7.bin"
    p.write_bytes(
        frame(v6(1_000_000, 0, 0, 0))                     # an FC from before v7
        + frame(v7(1_200_000, 0))                         # started on a fix, or not started yet
        + frame(v7(1_400_000, 1))                         # the receiver does not answer
        + frame(v7(1_600_000, 2))                         # it answers, with no usable fix
        + frame(v7(1_800_000, 3))                         # left out of this boot
        + b"\x00" * 16)
    records, _stats, _config = pfd.parse_binary_file(str(p))
    rows = records["FcStatus"]
    assert [r["time_us"] for r in rows] == [1_000_000, 1_200_000, 1_400_000, 1_600_000, 1_800_000]
    assert [r["no_gnss_why"] for r in rows] == [None, 0, 1, 2, 3]
    assert rows[1]["baro_chip_id"] == 0x50 and rows[1]["baro_restarts"] == 1   # v7 keeps v6's counts
    assert rows[1]["gnss_tracked"] == 7                                         # and v5's tracking


def test_older_frames_have_no_tracking(tmp_path):
    p = tmp_path / "flight_fcs_old.bin"
    p.write_bytes(
        frame(v1(1_000_000, CAMERA))
        + frame(v2(1_200_000, SENSE, 2487))
        + frame(v3(1_400_000, 0, 0xFFFF, 0, 0, 0))
        + frame(v4(1_600_000, 0, 0))
        + b"\x00" * 16)
    records, _stats, _config = pfd.parse_binary_file(str(p))
    rows = records["FcStatus"]
    assert len(rows) == 4
    assert all(r["gnss_tracked"] is None and r["gnss_cn0_max"] is None for r in rows)
    assert all(r["baro_restarts"] is None and r["baro_chip_id"] is None for r in rows)
    assert all(r["no_gnss_why"] is None for r in rows)


def row(t_s, i2s, gnss=0, raw=0, send=0):
    return {"time_us": int(t_s * 1e6), "i2s_drops": i2s, "i2s_send_fails": send, "gnss_frame_drops": gnss,
            "raw_rec_drops": raw}


def test_the_steps_are_where_the_counts_move():
    rows = [row(10.0, 0), row(10.2, 0), row(10.4, 5), row(10.6, 9), row(10.8, 9),   # one run: +9
            row(15.0, 12, gnss=2),                                                    # later: +3, and 2 frames
            row(15.2, 12, gnss=2)]
    assert pfd.fc_log_loss_steps(rows) == [
        (10_400_000, 10_600_000, "i2s_drops", 0, 9),
        (15_000_000, 15_000_000, "i2s_drops", 9, 12),
        (15_000_000, 15_000_000, "gnss_frame_drops", 0, 2),
    ]


def test_counts_from_before_the_log_and_a_reboot():
    # the log begins after the FC lost 4 records; the FC then reboots (its
    # counts start over) and loses 2 more
    rows = [row(1.0, 4), row(1.2, 4), row(30.0, 0), row(30.2, 2)]
    assert pfd.fc_log_loss_steps(rows) == [
        (1_000_000, 1_000_000, "i2s_drops", None, 4),
        (30_200_000, 30_200_000, "i2s_drops", 0, 2),
    ]
    assert pfd.fc_log_loss_steps([row(1.0, 0), row(2.0, 0)]) == []
    # a reboot whose first frame already counts losses: a step from 0 to them
    assert pfd.fc_log_loss_steps([row(1.0, 4), row(30.0, 3)]) == [
        (1_000_000, 1_000_000, "i2s_drops", None, 4),
        (30_000_000, 30_000_000, "i2s_drops", 0, 3),
    ]


def test_a_reboot_is_the_time_going_back():
    # #1800's review: the new boot can count as many losses as the old, or
    # more (a backlog at its boot): its time going back is the reboot, and no
    # run is merged across it
    rows = [row(1.0, 0), row(1.2, 2), row(0.5, 5)]
    assert pfd.fc_log_loss_steps(rows) == [
        (1_200_000, 1_200_000, "i2s_drops", 0, 2),
        (500_000, 500_000, "i2s_drops", 0, 5),     # 7 in all, not +3
    ]
    # the same count after a reboot is a step too
    assert pfd.fc_log_loss_steps([row(10.0, 2), row(1.0, 2)]) == [
        (10_000_000, 10_000_000, "i2s_drops", None, 2),
        (1_000_000, 1_000_000, "i2s_drops", 0, 2),
    ]


def test_the_clock_wrap_is_no_reboot():
    # time_us is the FC's micros() in a uint32: it wraps ~71.6 min after its
    # boot, and the counts go on
    top = (1 << 32) - 200_000
    rows = [{"time_us": top, "i2s_drops": 3, "i2s_send_fails": 0, "gnss_frame_drops": 0, "raw_rec_drops": 0},
            {"time_us": 100_000, "i2s_drops": 5, "i2s_send_fails": 0, "gnss_frame_drops": 0, "raw_rec_drops": 0}]
    assert pfd.fc_log_loss_steps(rows) == [
        (top, top, "i2s_drops", None, 3),
        (100_000, 100_000, "i2s_drops", 3, 5),     # a step of 2, not a reboot's 5
    ]
    # a run open before the wrap does not take a step after it, even with a
    # quiet frame on the wrap between them: a run never ends before it starts
    def at(t, v):
        return {"time_us": t, "i2s_drops": v, "i2s_send_fails": 0, "gnss_frame_drops": 0, "raw_rec_drops": 0}
    rows = [at(top - 100_000, 0), at(top, 3), at(50_000, 3), at(250_000, 6)]
    assert pfd.fc_log_loss_steps(rows) == [
        (top, top, "i2s_drops", 0, 3),
        (250_000, 250_000, "i2s_drops", 3, 6),
    ]


def test_the_sender_s_failures_are_their_own_count():
    rows = [row(1.0, 0), row(1.2, 0, send=4)]
    assert pfd.fc_log_loss_steps(rows) == [(1_200_000, 1_200_000, "i2s_send_fails", 0, 4)]
