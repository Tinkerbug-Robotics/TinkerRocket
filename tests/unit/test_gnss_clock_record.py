"""The GPS-to-MCU clock line (GNSS_CLOCK_MSG, 0x9D).

No flight log carries it yet, so the .bin under test is synthesised with the
framing the out computer writes: [AA 55 AA 55][type][len][payload][CRC16 BE].
The 68-byte wire layout is pinned on the firmware side by a static_assert and
the host gtest's offsets (tests_cpp/test_rocket_computer_types.cpp), and the
firmware's own mcuAt against a logged line by tests_cpp/test_gnss_time_sync.cpp;
this pins the Python reading of it, the replay's placement of an epoch on the
line, and that the parser files it as a stream.
"""

from __future__ import annotations

import math
import struct
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
if str(REPO_ROOT / "Data_Analysis") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "Data_Analysis"))

import plot_flight_data_mini as pfd  # noqa: E402

PREAMBLE = bytes([0xAA, 0x55, 0xAA, 0x55])
FMT = "<IIIqddddffIHBB"
GPS0 = 2440 * 604800 + 345600          # a whole GPS second (week 2440, Wednesday)
MCU0 = 5_123_456_789                   # esp_timer, us: past 32 bits, as a flight a while after boot is


def frame(msg_type: int, payload: bytes) -> bytes:
    body = bytes([msg_type, len(payload)]) + payload
    crc = pfd.crc16(body)
    return PREAMBLE + body + bytes([crc >> 8, crc & 0xFF])


def record(time_us=91_234_567, seq=42, flags=0x03, latency_s=0.0) -> bytes:
    return struct.pack(FMT, time_us, seq, GPS0, MCU0,
                       0.0831,         # a_s: the envelope's MCU - GPS, s
                       40.0,           # t_ref_s
                       30e-6,          # drift: 30 ppm
                       latency_s,
                       0.25, 4.5,      # env_rms_ms, late90_ms
                       600, 1, 41, flags)


def test_registered_with_the_firmware_size():
    assert pfd.MSG_GNSS_CLOCK == 0x9D
    assert pfd.MSG_NAMES[0x9D] == "GnssClock"
    assert pfd.MSG_EXPECTED_LEN[0x9D] == 68
    assert pfd.SIZE_OF_GNSS_CLOCK == 68
    assert struct.unpack(pfd.FMT_GNSS_CLOCK, record()) == struct.unpack(FMT, record())


def test_decode_synthetic_payload():
    rec = pfd.decode_gnss_clock(record())
    assert rec["time_us"] == 91_234_567
    assert rec["seq"] == 42
    assert (rec["gps0_s"], rec["mcu0_us"]) == (GPS0, MCU0)
    assert (rec["a_s"], rec["t_ref_s"], rec["latency_s"]) == (0.0831, 40.0, 0.0)
    assert abs(rec["drift_ppm"] - 30.0) < 1e-9
    assert (rec["samples"], rec["restarts"], rec["bins"]) == (600, 1, 41)
    assert rec["valid"] and rec["started"]
    assert not pfd.decode_gnss_clock(record(flags=0x02))["valid"]


def test_the_line_places_an_epoch_as_mcuat_does():
    rec = pfd.decode_gnss_clock(record(latency_s=0.083))
    for t in (0.0, 1.0, 40.0, 59.9, 61.5):
        line = 0.0831 + 30e-6 * (t - 40.0)
        x = (t + line - 0.083) * 1e6
        want = MCU0 + int(math.copysign(math.floor(abs(x) + 0.5), x))
        assert pfd.gnss_clock_mcu_us(rec, GPS0 + t) == want
    # half a microsecond rounds away from zero, as C's llround (not Python's round)
    half = pfd.decode_gnss_clock(struct.pack(FMT, 1, 1, GPS0, MCU0, 0.5e-6, 0.0, 0.0, 0.0,
                                             0.0, 0.0, 1, 0, 1, 0x03))
    assert pfd.gnss_clock_mcu_us(half, float(GPS0)) == MCU0 + 1
    assert pfd.gnss_clock_mcu_us(pfd.decode_gnss_clock(record(flags=0x02)), GPS0 + 1.0) is None


def test_pps_flag_decodes():
    # GCL_PPS: the V9's line, fitted to the mosaic-G5's 1PPS edges on GPIO2
    # rather than to when sentences arrived, so it takes out no latency
    assert pfd.GNSS_CLOCK_FLAGS["pps"] == 0x04
    rec = pfd.decode_gnss_clock(record(flags=0x07))
    assert rec["pps"] and rec["valid"] and rec["started"] and rec["latency_s"] == 0.0
    assert not pfd.decode_gnss_clock(record())["pps"]     # the LC86G's, fitted to $PQTMPVT


def test_wrong_size_is_not_decoded():
    assert pfd.decode_gnss_clock(b"\x00" * 67) is None
    assert pfd.decode_gnss_clock(b"\x00" * 69) is None


def test_parser_files_it_as_a_stream(tmp_path):
    frames = [frame(0x9D, record(time_us=1_000_000 * (k + 1), seq=k)) for k in range(6)]
    frames.append(frame(0x9D, b"\x00" * 12))     # a wrong-length one is skipped
    p = tmp_path / "flight_gnss_clock.bin"
    p.write_bytes(b"".join(frames) + b"\x00" * 16)
    records, stats, _config = pfd.parse_binary_file(str(p))
    recs = records["GnssClock"]
    assert [r["seq"] for r in recs] == list(range(6))
    assert stats["type_counts"]["GnssClock"] >= 6


# #1626 T9: a line's mcu0_us is esp_timer's full 64 bits, every record's time_us its low 32. The line keeps the
# reference it started with (a line that never restarted: from boot), so past 71.6 min of uptime the two part.
WRAP = 1 << 32


def line(mcu0_us, t_ref_s, time_us, a_s=0.012, drift=8e-6, latency_s=0.0, flags=0x03, seq=900, gps0=GPS0):
    """A decoded record whose newest second is t_ref_s after its references, logged at time_us (32 bits)."""
    return pfd.decode_gnss_clock(struct.pack(FMT, time_us, seq, gps0, mcu0_us, a_s, t_ref_s, drift, latency_s,
                                             0.2, 3.0, 4000, 0, 64, flags))


def logged(rec_64_us):
    """A 64-bit esp_timer instant as a record stamps it."""
    return rec_64_us % WRAP


def test_a_line_from_boot_lands_on_the_logs_clock_past_the_wrap():
    # started 36 s after boot, launched 75 min after: the record's own 64-bit time is past 2**32
    mcu0, t_ref = 36_000_000, 4_464.0
    at_64 = mcu0 + int((t_ref + 0.012) * 1e6) + 3_000       # the record: its newest second, stamped 3 ms late
    assert at_64 > WRAP
    rec = line(mcu0, t_ref, logged(at_64))
    assert pfd.gnss_clock_wraps(rec) == 1
    for dt in (-30.0, 0.0, 0.7):
        g = GPS0 + t_ref + dt
        full = pfd.gnss_clock_mcu_us(rec, g)
        assert full > WRAP                                    # the firmware's mcuAt: all 64 bits
        assert pfd.gnss_clock_logged_us(rec, g) == full - WRAP
    # on the log's clock the line's newest second is where the record says
    assert abs(pfd.gnss_clock_logged_us(rec, GPS0 + t_ref) - rec["time_us"]) < 10_000


def test_under_the_wrap_nothing_moves():
    rec = line(36_000_000, 1_300.0, logged(36_000_000 + 1_300_012_000 + 2_000))
    assert pfd.gnss_clock_wraps(rec) == 0
    assert pfd.gnss_clock_logged_us(rec, GPS0 + 1_299.5) == pfd.gnss_clock_mcu_us(rec, GPS0 + 1_299.5)


def test_any_number_of_wraps_and_a_line_started_after_one():
    for wraps in (1, 2, 3):
        mcu0 = wraps * WRAP + 250_000_000                     # the line restarted after the wraps
        rec = line(mcu0, 41.0, logged(mcu0 + 41_012_000 + 1_000))
        assert pfd.gnss_clock_wraps(rec) == wraps
        assert abs(pfd.gnss_clock_logged_us(rec, GPS0 + 41.0) - rec["time_us"]) < 10_000
    # from boot, 160 min up: two wraps between the reference and the record
    mcu0, t_ref = 20_000_000, 9_600.0
    rec = line(mcu0, t_ref, logged(mcu0 + int((t_ref + 0.012) * 1e6)))
    assert pfd.gnss_clock_wraps(rec) == 2


def test_at_the_wrap_it_stays_about_the_records_own_stamp():
    # the record stamped just before the wrap, its newest second just after it: the line answers past 2**32 there,
    # about the record's stamp, rather than near 0
    mcu0 = 36_000_000
    t_ref = (WRAP + 200_000 - mcu0) / 1e6 - 0.012           # the anchor 0.2 s past the wrap
    rec = line(mcu0, t_ref, WRAP - 300_000)                  # the record 0.3 s before it
    assert pfd.gnss_clock_wraps(rec) == 0
    assert pfd.gnss_clock_logged_us(rec, GPS0 + t_ref) == WRAP + 200_000
    # and the other way about: the record just after, the anchor just before
    t_ref = (WRAP - 200_000 - mcu0) / 1e6 - 0.012
    rec = line(mcu0, t_ref, 300_000)
    assert pfd.gnss_clock_wraps(rec) == 1
    assert pfd.gnss_clock_logged_us(rec, GPS0 + t_ref) == -200_000


def test_a_line_not_started_has_no_wraps():
    rec = line(0, 0.0, 3_000_000_000, a_s=0.0, drift=0.0, flags=0x00)
    assert pfd.gnss_clock_wraps(rec) == 0
    assert pfd.gnss_clock_logged_us(rec, GPS0) is None


def _extract():
    import importlib.util
    spec = importlib.util.spec_from_file_location(
        "raw_replay_extract", REPO_ROOT / "tools" / "raw_replay" / "extract.py")
    ex = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(ex)
    return ex


def _k(text):
    f = text.split()
    assert f[0] == "K"
    return {"at": int(f[1]), "gps0_s": float(f[2]), "mcu0_us": int(f[3]), "a_s": float(f[4]), "t_ref_s": float(f[5]),
            "drift": float(f[6]), "latency_s": float(f[7]), "valid": f[8] == "1", "seq": int(f[9])}


def _k_mcu(k, gps_s):
    """raw_replay's ClockLine::mcuAt on a K line."""
    t = gps_s - k["gps0_s"]
    x = (t + k["a_s"] + k["drift"] * (t - k["t_ref_s"]) - k["latency_s"]) * 1e6
    return k["mcu0_us"] + int(math.copysign(math.floor(abs(x) + 0.5), x))


def test_the_replay_extractor_puts_each_line_on_the_logs_clock():
    # tools/raw_replay/extract.py: a K line's reference on the same clock as its own time and the R frames' (the log's
    # stamps unwrapped about its first IMU sample), so an epoch lands at its arrival less the receiver's delay, not
    # 71.6 min away
    ex = _extract()
    mcu0, t_ref = 36_000_000, 4_464.0
    recs = []
    for k in range(3):                                       # a line a second, from boot, past the wrap
        tr = t_ref + k
        recs.append(line(mcu0, tr, logged(mcu0 + int((tr + 0.012) * 1e6) + 2_000), seq=900 + k))
    t_ref_log = recs[0]["time_us"] - 800_000                 # the log's first IMU sample
    ev = ex.clock_events({"GnssClock": recs}, t_ref_log)
    assert len(ev) == 3
    for (at, prio, text), r in zip(ev, recs):
        k = _k(text)
        assert prio == 4 and at == k["at"] == r["time_us"]
        assert k["mcu0_us"] == mcu0 - WRAP
        # the line's newest second on the log's clock: where the record was stamped, less its 2 ms
        assert _k_mcu(k, GPS0 + k["t_ref_s"]) == r["time_us"] - 2_000
    # the log itself wrapping: the records after it unwrap past 2**32, and their references with them
    late = line(mcu0, (2 * WRAP + 1_000_000 - mcu0) / 1e6 - 0.012, 1_002_000, seq=950)   # 1 s past the second wrap
    k = _k(ex.clock_events({"GnssClock": [late]}, WRAP - 5_000_000)[0][2])
    assert k["at"] == WRAP + 1_002_000
    assert _k_mcu(k, GPS0 + k["t_ref_s"]) == WRAP + 1_000_000


def test_the_replay_extractor_takes_the_line_in_force_at_launch_where_the_log_lost_it():
    ex = _extract()
    mcu0 = 36_000_000
    first = line(mcu0, 700.0, 736_014_000, seq=700)
    pad = line(mcu0, 699.0, 735_014_000, seq=699)            # in force at launch, before the log's first
    t_ref_log = 735_600_000
    ev = ex.clock_events({"GnssClock": [first]}, t_ref_log, {"clock": pad})
    assert [_k(t)["seq"] for _a, _p, t in sorted(ev)] == [699, 700]
    at, _p, text = min(ev)
    assert at == t_ref_log - 1                               # older than the log: from just before its first sample
    assert _k(text)["at"] == t_ref_log - 1
    assert _k_mcu(_k(text), GPS0 + 699.0) == 735_012_000      # placed by its own reference, not by the clamp
    # its own time, where that is inside the log
    ev = ex.clock_events({"GnssClock": [first]}, 734_000_000, {"clock": pad})
    assert min(ev)[0] == 735_014_000
    # the log has it: nothing added; an invalid one: nothing (it would read as the log having a line)
    assert len(ex.clock_events({"GnssClock": [pad, first]}, t_ref_log, {"clock": pad})) == 2
    assert len(ex.clock_events({"GnssClock": [first]}, t_ref_log, {"clock": line(mcu0, 699.0, 735_014_000,
                                                                                 flags=0x02, seq=699)})) == 1
    # a log from before PCX_CLOCK, or none at all
    assert len(ex.clock_events({"GnssClock": [first]}, t_ref_log, {"clock": None})) == 1
    assert len(ex.clock_events({"GnssClock": [first]}, t_ref_log, None)) == 1
    assert ex.clock_events({}, t_ref_log, {"clock": pad})[0][0] == t_ref_log - 1
