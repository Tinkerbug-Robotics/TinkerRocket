#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Guards for Data_Analysis/bs_log.py — the base-station log reader (#850).

Two different things are checked here, and the second is the one that matters:

1. The reader round-trips a log it built itself (self-consistency).
2. The offsets it reads at agree with the C structs, taken from the
   `static_assert(offsetof(...) == N)` lines in RocketComputerTypes.h.

(2) is the real guard.  A pure round-trip test would happily agree with itself
while disagreeing with the firmware, which is exactly how a wire-format reader
goes silently wrong — the parser and the producer drift and nothing notices
until a flight log decodes to nonsense.
"""

import pathlib
import re
import struct
import sys

import pytest

REPO = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'Data_Analysis'))

import bs_log  # noqa: E402

TYPES_H = (REPO / 'tinkerrocket-idf' / 'components' / 'TR_RocketComputerTypes'
           / 'RocketComputerTypes.h')


def c_offsets(struct_name):
    """Pull {field: offset} out of the header's offsetof static_asserts."""
    text = TYPES_H.read_text()
    pat = re.compile(
        r'static_assert\(offsetof\(' + struct_name + r',\s*(\w+)\)\s*==\s*(\d+)')
    return {m.group(1): int(m.group(2)) for m in pat.finditer(text)}


def c_sizeof(struct_name):
    text = TYPES_H.read_text()
    m = re.search(r'static_assert\(sizeof\(' + struct_name + r'\)\s*==\s*(\d+)', text)
    assert m, f'no sizeof static_assert for {struct_name}'
    return int(m.group(1))


# --------------------------------------------------------------------------
# (2) the reader's constants must match the firmware's structs
# --------------------------------------------------------------------------

def test_frame_sizes_match_the_header():
    assert bs_log.SIZE_OF_LORA_FAST == c_sizeof('LoRaFastData')
    assert bs_log.SIZE_OF_LORA_SLOW == c_sizeof('LoRaSlowData')
    assert bs_log.LORA_HDR_LEN == c_sizeof('LoRaFrameHeader')
    assert bs_log.BS_RX_HDR_LEN == c_sizeof('BsLoRaRxHeader')
    assert bs_log.BS_EVT_HDR_LEN == c_sizeof('BsEventHeader')


def test_struct_format_widths_match_the_header():
    assert struct.calcsize(bs_log.FMT_LORA_HDR) == c_sizeof('LoRaFrameHeader')
    assert struct.calcsize(bs_log.FMT_BS_RX_HDR) == c_sizeof('BsLoRaRxHeader')
    assert struct.calcsize(bs_log.FMT_BS_EVT_HDR) == c_sizeof('BsEventHeader')


def test_fast_frame_offsets_match_the_header():
    """Every offset the fast unpacker reads at, against the C struct."""
    off = c_offsets('LoRaFastData')
    o = bs_log.LORA_HDR_LEN
    expected = {
        'num_sats': o, 'pdop_u8': o + 1, 'hacc_u8': o + 2,
        'ecef_x_m': o + 3, 'ecef_y_m': o + 6, 'ecef_z_m': o + 9,
        'acc_x_x10': o + 12, 'acc_y_x10': o + 14, 'acc_z_x10': o + 16,
        'gyro_x_x10': o + 18, 'gyro_y_x10': o + 20, 'gyro_z_x10': o + 22,
        'q0': o + 24, 'q1': o + 26, 'q2': o + 28, 'q3': o + 30,
        'pressure_alt_m': o + 32, 'altitude_rate': o + 35,
        'vel_e_dms': o + 37, 'vel_n_dms': o + 39, 'vel_u_dms': o + 41,
        'sensor_health': o + 43, 'flags2': o + 47,
    }
    for field, want in expected.items():
        assert off[field] == want, (
            f'LoRaFastData.{field} is at {off[field]} in the header but the '
            f'reader parses it at {want}')


def test_slow_frame_offsets_match_the_header():
    off = c_offsets('LoRaSlowData')
    o = bs_log.LORA_HDR_LEN
    expected = {
        'max_alt_m': o, 'max_speed': o + 3, 'temp_x10': o + 5,
        'voltage_u8': o + 7, 'current_ma': o + 8, 'soc_i8': o + 10,
        'cam_ma': o + 11, 'servo_ma': o + 13, 'status': o + 15,
    }
    for field, want in expected.items():
        assert off[field] == want, (
            f'LoRaSlowData.{field} is at {off[field]} in the header but the '
            f'reader parses it at {want}')


# --------------------------------------------------------------------------
# helpers that build a log the way the firmware would
# --------------------------------------------------------------------------

def _crc_stub():
    return b'\x00\x00'          # the reader is length-driven, not CRC-driven


def _framed(mtype, payload):
    return bs_log.PREAMBLE + bytes([mtype, len(payload)]) + payload + _crc_stub()


def _lora_hdr(seq, ftype, rocket_id=1, network_id=0, next_ch=0xFF, flags_state=0x10,
              version=bs_log.LORA_PROTO_VERSION_V7):   # what a v8 rocket stamps on FAST too
    ver_type = (version << 4) | ftype
    return struct.pack(bs_log.FMT_LORA_HDR, network_id, rocket_id, next_ch,
                       seq, ver_type, flags_state)


def _fast_frame(seq, *, palt=1234, sats=11):
    b = bytearray(bs_log.SIZE_OF_LORA_FAST)
    b[0:7] = _lora_hdr(seq, bs_log.LORA_FRAME_FAST)
    o = 7
    b[o] = sats
    b[o + 1] = 2           # pdop
    b[o + 2] = 5           # hacc
    b[o + 3:o + 6] = (1000).to_bytes(3, 'little')     # ecef x
    b[o + 32:o + 35] = int(palt).to_bytes(3, 'little')
    struct.pack_into('<3h', b, o + 37, 10, -20, 30)   # vel e/n/u dm/s
    return bytes(b)


def _slow_frame(seq, *, cam_ma=1480, servo_ma=340, volt_u8=187, gnss_imu=0, mount=0, no_gnss_why=0,
                region=1, pyro=0x10, flight_id=0, soc=79, v5=False, v6=False, v7=False):
    size = (bs_log.SIZE_OF_LORA_SLOW_V5 if v5 else
            bs_log.SIZE_OF_LORA_SLOW_V6 if v6 else
            bs_log.SIZE_OF_LORA_SLOW_V7 if v7 else bs_log.SIZE_OF_LORA_SLOW)
    version = (bs_log.LORA_PROTO_VERSION_V5 if v5 else
               bs_log.LORA_PROTO_VERSION_V6 if v6 else
               bs_log.LORA_PROTO_VERSION_V7 if v7 else bs_log.LORA_PROTO_VERSION)
    b = bytearray(size)
    b[0:7] = _lora_hdr(seq, bs_log.LORA_FRAME_SLOW, version=version)
    if not v5:
        b[7 + 15] = gnss_imu | (mount << 2) | (no_gnss_why << 4)   # v6 status
    if not v5 and not v6:
        b[7 + 16] = region                            # v7 region
    if not v5 and not v6 and not v7:
        b[7 + 17] = pyro                              # v8 pyro
        struct.pack_into('<H', b, 7 + 18, flight_id)  # v8 flight ID (#2210)
    o = 7
    b[o:o + 3] = (2500).to_bytes(3, 'little')         # max_alt
    struct.pack_into('<h', b, o + 3, 120)             # max_speed
    struct.pack_into('<h', b, o + 5, 215)             # temp x10
    b[o + 7] = volt_u8
    struct.pack_into('<h', b, o + 8, -450)            # current mA
    struct.pack_into('<b', b, o + 10, soc)            # soc
    struct.pack_into('<2H', b, o + 11, cam_ma, servo_ma)
    return bytes(b)


def _rx_record(t_ms, frame, rssi_x10=-410, snr_x10=120, freq_hz=915_000_000):
    hdr = struct.pack(bs_log.FMT_BS_RX_HDR, t_ms, rssi_x10, snr_x10, freq_hz)
    return _framed(bs_log.BS_LORA_RX_MSG, hdr + frame)


def _write_log(path, records):
    blob = bs_log.BS_LOG_MAGIC + bytes([bs_log.BS_LOG_FORMAT_VERSION])
    path.write_bytes(blob + b''.join(records))


# --------------------------------------------------------------------------
# (1) behaviour
# --------------------------------------------------------------------------

def test_reads_both_frame_types(tmp_path):
    p = tmp_path / 'lora_001.bin'
    _write_log(p, [_rx_record(100, _fast_frame(0)),
                   _rx_record(600, _slow_frame(1))])

    rows, events, fmt = bs_log.read_bs_log(p)
    assert fmt == 'bin'
    assert [r['frame'] for r in rows] == ['fast', 'slow']
    assert rows[0]['pressure_alt'] == 1234
    assert rows[1]['cam_a'] == pytest.approx(1.48)
    assert rows[1]['servo_a'] == pytest.approx(0.34)


def test_forward_fill_across_frame_types(tmp_path):
    """The property the whole format rests on.

    A slow frame must not blank the position, and a following fast frame must
    not blank the battery — otherwise the rows alternate half-empty and the
    generated CSV is useless.
    """
    p = tmp_path / 'lora_002.bin'
    _write_log(p, [_rx_record(100, _fast_frame(0, palt=1234)),
                   _rx_record(600, _slow_frame(1)),
                   _rx_record(1100, _fast_frame(2, palt=1500))])

    rows, _, _ = bs_log.read_bs_log(p)
    assert len(rows) == 3

    # slow row keeps the position from the preceding fast frame
    assert rows[1]['pressure_alt'] == 1234
    assert rows[1]['num_sats'] == 11

    # the next fast row keeps the battery from the preceding slow frame
    assert rows[2]['pressure_alt'] == 1500
    assert rows[2]['cam_a'] == pytest.approx(1.48)
    assert rows[2]['soc'] == 79


@pytest.mark.parametrize('soc', [-100, -101])
def test_a_lifepo4_pack_leaves_the_charge_empty(tmp_path, soc):
    """It has no percentage: the frame says what the pack is instead (BatteryType.h)."""
    p = tmp_path / 'lora_soc.bin'
    _write_log(p, [_rx_record(100, _slow_frame(0, soc=soc))])
    rows, _, _ = bs_log.read_bs_log(p)
    assert rows[0]['soc'] is None
    header, line = bs_log.rows_to_csv(rows).splitlines()[:2]
    assert dict(zip(header.split(','), line.split(',')))['soc'] == ''


def test_gap_is_computed_from_seq(tmp_path):
    p = tmp_path / 'lora_003.bin'
    _write_log(p, [_rx_record(100, _fast_frame(10)),
                   _rx_record(600, _fast_frame(11)),
                   _rx_record(1100, _fast_frame(15))])   # 3 missed
    rows, _, _ = bs_log.read_bs_log(p)
    assert [r['gap'] for r in rows] == [-1, 0, 3]


def test_unknown_rssi_is_nan_not_zero(tmp_path):
    """0 dBm is a legal reading; "no reading" must not masquerade as one."""
    p = tmp_path / 'lora_004.bin'
    _write_log(p, [_rx_record(100, _fast_frame(0),
                              rssi_x10=bs_log.BS_RSSI_UNKNOWN,
                              snr_x10=bs_log.BS_RSSI_UNKNOWN)])
    rows, _, _ = bs_log.read_bs_log(p)
    assert rows[0]['rssi'] != rows[0]['rssi']     # NaN
    assert rows[0]['snr'] != rows[0]['snr']


def test_events_are_read(tmp_path):
    p = tmp_path / 'lora_005.bin'
    text = b'hop start'
    evt = struct.pack(bs_log.FMT_BS_EVT_HDR, 4200, 915_500_000, len(text)) + text
    _write_log(p, [_rx_record(100, _fast_frame(0)),
                   _framed(bs_log.BS_EVENT_MSG, evt)])
    rows, events, _ = bs_log.read_bs_log(p)
    assert len(rows) == 1
    assert len(events) == 1
    assert events[0]['event'] == 'hop start'
    assert events[0]['rx_freq_mhz'] == pytest.approx(915.5)


def test_wrong_proto_version_is_skipped(tmp_path):
    p = tmp_path / 'lora_006.bin'
    bad = bytearray(_fast_frame(0))
    bad[5] = (4 << 4) | bs_log.LORA_FRAME_FAST      # pretend to be v4
    _write_log(p, [_rx_record(100, bytes(bad)),
                   _rx_record(600, _fast_frame(1))])
    rows, _, _ = bs_log.read_bs_log(p)
    assert len(rows) == 1
    assert rows[0]['seq'] == 1


def test_v6_slow_frame_carries_the_gnss_imu_and_v5_reads_as_none(tmp_path):
    p = tmp_path / 'lora_008.bin'
    _write_log(p, [_rx_record(100, _slow_frame(0, gnss_imu=2)),
                   _rx_record(600, _fast_frame(1)),
                   _rx_record(1100, _slow_frame(2, gnss_imu=0x0F)),   # spare bits: not read
                   _rx_record(1600, _slow_frame(3, v5=True, cam_ma=900))])
    rows, _, _ = bs_log.read_bs_log(p)
    assert [r['frame'] for r in rows] == ['slow', 'fast', 'slow', 'slow']
    assert [r['gnss_imu'] for r in rows] == [2, 2, 3, 0]   # forward-filled across the fast frame
    assert [r['frame_len'] for r in rows] == [27, 55, 27, 22]
    assert [r['lora_proto'] for r in rows] == [8, 7, 8, 5]
    assert rows[3]['cam_a'] == pytest.approx(0.9)          # every v5 field still read


def test_the_mount_bits_ride_beside_the_gnss_imu(tmp_path):
    # #1755: status bits 2-3, an AUTO mounting's pad confirmation; 0 from a v5
    # rocket and from a v6 one that predates the bits
    p = tmp_path / 'lora_011.bin'
    _write_log(p, [_rx_record(100, _slow_frame(0, gnss_imu=1, mount=2)),
                   _rx_record(600, _fast_frame(1)),
                   _rx_record(1100, _slow_frame(2, gnss_imu=3, mount=1)),
                   _rx_record(1600, _slow_frame(3, gnss_imu=2)),        # before #1755: 0
                   _rx_record(2100, _slow_frame(4, v5=True))])
    rows, _, _ = bs_log.read_bs_log(p)
    assert bs_log.LORA_SLOW_MOUNT_MASK == 0x0C and bs_log.LORA_SLOW_MOUNT_SHIFT == 2
    assert [r['mount'] for r in rows] == [2, 2, 1, 0, 0]       # forward-filled across the fast frame
    assert [r['gnss_imu'] for r in rows] == [1, 1, 3, 2, 0]    # untouched by the mount bits


def test_the_no_gnss_bits_ride_above_the_mount(tmp_path):
    # status bits 4-5, why the navigation filter started without GNSS; 0 from a
    # rocket that predates them and from a v5 one
    p = tmp_path / 'lora_013.bin'
    _write_log(p, [_rx_record(100, _slow_frame(0, gnss_imu=1, mount=2, no_gnss_why=2)),
                   _rx_record(600, _fast_frame(1)),
                   _rx_record(1100, _slow_frame(2, mount=1, no_gnss_why=1)),
                   _rx_record(1600, _slow_frame(3, v6=True, no_gnss_why=3)),
                   _rx_record(2100, _slow_frame(4, gnss_imu=3, mount=3)),   # before it: 0
                   _rx_record(2600, _slow_frame(5, v5=True))])
    rows, _, _ = bs_log.read_bs_log(p)
    assert bs_log.LORA_SLOW_NO_GNSS_MASK == 0x30 and bs_log.LORA_SLOW_NO_GNSS_SHIFT == 4
    assert [r['no_gnss_why'] for r in rows] == [2, 2, 1, 3, 0, 0]   # forward-filled across the fast frame
    assert [r['mount'] for r in rows] == [2, 2, 1, 0, 3, 0]         # untouched by the bits above
    assert [r['gnss_imu'] for r in rows] == [1, 1, 0, 0, 3, 0]


def test_v7_slow_frame_carries_the_region_and_v6_reads_as_none(tmp_path):
    p = tmp_path / 'lora_012.bin'
    _write_log(p, [_rx_record(100, _slow_frame(0, region=9)),
                   _rx_record(600, _fast_frame(1)),
                   _rx_record(1100, _slow_frame(2, v6=True, gnss_imu=1))])
    rows, _, _ = bs_log.read_bs_log(p)
    assert [r['region'] for r in rows] == [9, 9, 0]       # forward-filled; a v6 frame: none
    assert [r['frame_len'] for r in rows] == [27, 55, 23]
    assert [r['lora_proto'] for r in rows] == [8, 7, 6]
    assert rows[2]['gnss_imu'] == 1                       # v6 status still read


def test_v8_slow_frame_says_which_charges_fired_and_v7_reads_as_not_reported(tmp_path):
    # #2157: None, not 0, from a rocket that does not say: "none fired" is a
    # statement, and an older rocket makes none
    p = tmp_path / 'lora_014.bin'
    _write_log(p, [_rx_record(50, _fast_frame(0)),
                   _rx_record(100, _slow_frame(1, pyro=0x35, region=9)),
                   _rx_record(600, _fast_frame(2)),
                   _rx_record(1100, _slow_frame(3, pyro=0)),
                   _rx_record(1600, _slow_frame(4, v7=True, region=4, cam_ma=900))])
    rows, _, _ = bs_log.read_bs_log(p)
    assert [r.get('pyro') for r in rows] == [None, 0x35, 0x35, 0, None]   # forward-filled
    assert [r['lora_proto'] for r in rows] == [7, 8, 7, 8, 7]
    assert rows[1]['pyro'] & bs_log.LORA_PYRO_FIRED_MASK == 0b0101        # CH1 and CH3
    assert rows[1]['pyro'] & bs_log.LORA_PYRO_FC_CURRENT
    assert rows[1]['pyro'] & bs_log.LORA_PYRO_FAULT_TRIP
    assert rows[4]['region'] == 4 and rows[4]['cam_a'] == pytest.approx(0.9)   # all v7 sends is read


def test_v8_slow_frame_carries_the_flight_id_and_older_frames_read_as_none(tmp_path):
    # #2210: two bytes behind the pyro byte, low byte first; 0 is "none", from
    # a rocket that has prepared no flight log and from every older frame
    p = tmp_path / 'lora_015.bin'
    _write_log(p, [_rx_record(50, _fast_frame(0)),
                   _rx_record(100, _slow_frame(1, flight_id=0x0211)),
                   _rx_record(600, _fast_frame(2)),
                   _rx_record(1100, _slow_frame(3, flight_id=65535, pyro=0x35)),
                   _rx_record(1600, _slow_frame(4, flight_id=0)),
                   _rx_record(2100, _slow_frame(5, v7=True, region=4, cam_ma=900)),
                   _rx_record(2600, _slow_frame(6, v6=True)),
                   _rx_record(3100, _slow_frame(7, v5=True))])
    rows, _, _ = bs_log.read_bs_log(p)
    assert [r.get('flight_id') for r in rows] == [None, 529, 529, 65535, 0, 0, 0, 0]   # forward-filled
    assert rows[3]['pyro'] == 0x35                                   # the byte before it is its own
    assert rows[5]['region'] == 4 and rows[5]['cam_a'] == pytest.approx(0.9)   # all v7 sends is read


def test_the_flight_id_sits_where_the_firmware_puts_it():
    off = c_offsets('LoRaSlowData')
    assert off['flight_id'] == bs_log.LORA_HDR_LEN + 18
    assert off['pyro'] == bs_log.LORA_HDR_LEN + 17
    assert bs_log.SIZE_OF_LORA_SLOW == off['flight_id'] + 2
    assert bs_log.SIZE_OF_LORA_SLOW_V7 == off['pyro']


def test_the_25_byte_v8_of_the_bench_boards_is_not_read(tmp_path):
    # #2175's v8 SLOW frame (pyro, no flight ID) ran on bench boards for two
    # days and in no release; the base station drops it, and so does this
    p = tmp_path / 'lora_016.bin'
    bench = _slow_frame(1)[:25]
    _write_log(p, [_rx_record(50, _fast_frame(0)), _rx_record(100, bench),
                   _rx_record(600, _fast_frame(2))])
    rows, _, _ = bs_log.read_bs_log(p)
    assert [r['seq'] for r in rows] == [0, 2]
    assert not bs_log.telemetry_len_ok(8, bs_log.LORA_FRAME_SLOW, 25)
    assert not bs_log.telemetry_len_ok(8, bs_log.LORA_FRAME_SLOW, 26)
    assert bs_log.telemetry_len_ok(8, bs_log.LORA_FRAME_SLOW, 27)
    assert sorted(bs_log.TELEMETRY_LENS) == [22, 23, 24, 27, 55]


def test_the_pyro_bits_are_the_firmware_s():
    hdr = (REPO / 'tinkerrocket-idf' / 'components' / 'TR_RocketComputerTypes'
           / 'RocketComputerTypes.h').read_text()
    assert 'LORA_PYRO_FIRED_MASK = 0x0Fu' in hdr and bs_log.LORA_PYRO_FIRED_MASK == 0x0F
    assert 'LORA_PYRO_FC_CURRENT = (1u << 4)' in hdr and bs_log.LORA_PYRO_FC_CURRENT == 1 << 4
    assert 'LORA_PYRO_FAULT_TRIP = (1u << 5)' in hdr and bs_log.LORA_PYRO_FAULT_TRIP == 1 << 5


def test_a_slow_frame_whose_length_disagrees_with_its_version_is_skipped(tmp_path):
    p = tmp_path / 'lora_009.bin'
    v8_short = _slow_frame(4)[:bs_log.SIZE_OF_LORA_SLOW_V7]      # v8 header, 24 B
    v7_short = _slow_frame(0, v7=True)[:bs_log.SIZE_OF_LORA_SLOW_V6]   # v7 header, 23 B
    v6_short = _slow_frame(3, v6=True)[:bs_log.SIZE_OF_LORA_SLOW_V5]   # v6 header, 22 B
    v5_long = _slow_frame(1, v5=True) + b'\x00'                 # v5 header, 23 B
    _write_log(p, [_rx_record(50, v8_short),
                   _rx_record(100, v7_short), _rx_record(350, v6_short),
                   _rx_record(600, v5_long), _rx_record(1100, _fast_frame(2))])
    rows, _, _ = bs_log.read_bs_log(p)
    assert [r['seq'] for r in rows] == [2]
    assert bs_log.telemetry_len_ok(5, bs_log.LORA_FRAME_FAST, 55)
    assert not bs_log.telemetry_len_ok(4, bs_log.LORA_FRAME_FAST, 55)


def test_camera_bit_is_bit_7_not_the_state(tmp_path):
    # flags_state: bits 0-3 flags, 4-6 the state, 7 the camera
    p = tmp_path / 'lora_010.bin'
    fast = bytearray(_fast_frame(0))
    fast[6] = (3 << bs_log.LORA_STATE_SHIFT)             # INFLIGHT, camera off
    fast2 = bytearray(_fast_frame(1))
    fast2[6] = (2 << bs_log.LORA_STATE_SHIFT) | 0x80    # PRELAUNCH, camera on
    _write_log(p, [_rx_record(100, bytes(fast)), _rx_record(600, bytes(fast2))])
    rows, _, _ = bs_log.read_bs_log(p)
    assert [(r['state'], r['camera_rec']) for r in rows] == [('INFLIGHT', 0), ('PRELAUNCH', 1)]


def test_the_v8_and_v5_goldens_read_alike():
    # Both built by the firmware's own packers (tests_cpp/wire_fixtures_lib.cpp)
    wire = REPO / 'tests_cpp' / 'fixtures' / 'wire' / 'csv'
    v8_rows, v8_events, _ = bs_log.read_bs_log(wire / 'bs_tiny.bin')
    v5_rows, v5_events, _ = bs_log.read_bs_log(wire / 'bs_tiny_v5.bin')
    assert len(v8_rows) == len(v5_rows) == 12
    assert v8_events == v5_events
    assert {r['gnss_imu'] for r in v8_rows if r['frame'] == 'slow'} == {1}
    assert all(r.get('gnss_imu', 0) == 0 for r in v5_rows)
    assert {r['mount'] for r in v8_rows if r['frame'] == 'slow'} == {2}   # #1755
    assert all(r.get('mount', 0) == 0 for r in v5_rows)
    assert {r['no_gnss_why'] for r in v8_rows if r['frame'] == 'slow'} == {2}   # no usable fix
    assert all(r.get('no_gnss_why', 0) == 0 for r in v5_rows)
    assert {r['region'] for r in v8_rows if r['frame'] == 'slow'} == {1}  # v7: United States
    assert all(r.get('region', 0) == 0 for r in v5_rows)
    assert {r['pyro'] for r in v8_rows if r['frame'] == 'slow'} == {0x35}   # v8: CH1 and CH3 fired
    assert all(r.get('pyro') is None for r in v5_rows)
    assert {r['flight_id'] for r in v8_rows if r['frame'] == 'slow'} == {529}   # v8 (#2210)
    assert all(r.get('flight_id', 0) == 0 for r in v5_rows)
    skip = {'gnss_imu', 'mount', 'no_gnss_why', 'region', 'pyro', 'flight_id', 'frame_len',
            'lora_proto'}

    def same(r):   # NaN (an unknown RSSI) compares equal to itself here
        return {k: ('nan' if isinstance(v, float) and v != v else v)
                for k, v in r.items() if k not in skip}
    for a, b in zip(v8_rows, v5_rows):
        assert same(a) == same(b)
    assert bs_log.rows_to_csv(v8_rows, v8_events) == bs_log.rows_to_csv(v5_rows, v5_events)


def test_bad_magic_is_refused(tmp_path):
    p = tmp_path / 'not_a_log.bin'
    p.write_bytes(b'\x00' * 64)
    with pytest.raises(ValueError, match='magic'):
        bs_log.read_bs_bin(p)


def test_legacy_csv_still_reads():
    """The committed example flight must keep working — CSV cannot be
    regenerated from binary, so dropping this reader would strand it."""
    legacy = REPO / 'examples' / 'flights' / 'lora_20260705_173025.csv'
    if not legacy.exists():
        pytest.skip('example flight not present')
    rows, events, fmt = bs_log.read_bs_log(legacy)
    assert fmt == 'csv'
    assert len(rows) > 100
    assert all('seq' in r for r in rows[:10])


def test_format_detection_is_by_content_not_extension(tmp_path):
    """A renamed file must still read correctly."""
    src = REPO / 'examples' / 'flights' / 'lora_20260705_173025.csv'
    if not src.exists():
        pytest.skip('example flight not present')
    misnamed = tmp_path / 'lora_007.bin'      # CSV content, .bin name
    misnamed.write_bytes(src.read_bytes())
    _, _, fmt = bs_log.read_bs_log(misnamed)
    assert fmt == 'csv'


# --------------------------------------------------------------------------
# type parity between the two readers
# --------------------------------------------------------------------------
# bs_log's contract is that callers get the same row dicts whichever format the
# file was in.  It did not hold: read_bs_csv coerced six fields and left the
# rest as the strings csv.DictReader produced, so `lat` stayed a str.  A
# consumer doing d["lat"].abs() then died with "bad operand type for abs():
# 'str'" — which is exactly how the hosted report's Lora Link section crashed
# the moment a legacy CSV sat in the same directory as a binary log.
#
# Types are the contract here, not just values.

NUMERIC_COLUMNS = bs_log._CSV_FLOAT_COLUMNS + bs_log._CSV_INT_COLUMNS


def _numeric_offenders(rows):
    bad = {}
    for r in rows:
        for k in NUMERIC_COLUMNS:
            if k in r and isinstance(r[k], str):
                bad.setdefault(k, r[k])
    return bad


def test_binary_reader_yields_numbers_for_numeric_columns(tmp_path):
    p = tmp_path / 'lora_100.bin'
    _write_log(p, [_rx_record(100, _fast_frame(0)),
                   _rx_record(600, _slow_frame(1))])
    rows, _, _ = bs_log.read_bs_log(p)
    assert not _numeric_offenders(rows)


def test_csv_reader_yields_numbers_for_numeric_columns():
    legacy = REPO / 'examples' / 'flights' / 'lora_20260705_173025.csv'
    if not legacy.exists():
        pytest.skip('example flight not present')
    rows, _, fmt = bs_log.read_bs_log(legacy)
    assert fmt == 'csv'
    offenders = _numeric_offenders(rows)
    assert not offenders, (
        'these columns came back as strings, so arithmetic on them raises: '
        f'{offenders}')


def test_both_readers_agree_on_types_column_by_column(tmp_path):
    """The property the module docstring claims. Pin it."""
    legacy = REPO / 'examples' / 'flights' / 'lora_20260705_173025.csv'
    if not legacy.exists():
        pytest.skip('example flight not present')

    p = tmp_path / 'lora_101.bin'
    _write_log(p, [_rx_record(100, _fast_frame(0)),
                   _rx_record(600, _slow_frame(1))])

    bin_rows, _, _ = bs_log.read_bs_log(p)
    csv_rows, _, _ = bs_log.read_bs_log(legacy)

    for col in NUMERIC_COLUMNS:
        b = next((r[col] for r in bin_rows if col in r), None)
        c = next((r[col] for r in csv_rows if col in r), None)
        if b is None or c is None:
            continue
        assert isinstance(b, (int, float)), f'{col}: binary gave {type(b).__name__}'
        assert isinstance(c, (int, float)), f'{col}: csv gave {type(c).__name__}'


def test_the_expression_that_crashed_the_hosted_report():
    """d["lat"].abs() over a CSV+binary concatenation — the actual failure."""
    pd = pytest.importorskip('pandas')
    legacy = REPO / 'examples' / 'flights' / 'lora_20260705_173025.csv'
    if not legacy.exists():
        pytest.skip('example flight not present')
    rows, _, _ = bs_log.read_bs_log(legacy)
    df = pd.DataFrame(rows)
    filtered = df[(df['lat'].abs() > 0.001) & (df['lon'].abs() > 0.001)]
    assert len(filtered) > 0
