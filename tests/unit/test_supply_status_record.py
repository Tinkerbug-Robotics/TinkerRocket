"""Supply status record (SUPPLY_STATUS_MSG, 0x70, #1409).

No flight log carries the record yet (it is new), so the .bin under test is
synthesised with the framing the out computer writes:
[AA 55 AA 55][type][len][payload][CRC16 BE].  The 42-byte wire layout is pinned
on the firmware side by a static_assert and the host gtest; this pins the
Python reading of it, that the parser registers the type, and what the health
section makes of a V10 board's lines and a Beetle's cap.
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
FMT = "<IBBBBHHHBBIIIIIHHH"
NONE_MS = 0xFFFFFFFF
NONE_MV = 0xFFFF

# SUP_* bits (RocketComputerTypes.h)
PG_WIRED, PG_HIGH, VB_WIRED, VB_HIGH, SCAP, SCAP_FC, PREV_VALID = 1, 2, 4, 8, 16, 32, 128
V10_ALL_UP = PG_WIRED | PG_HIGH | VB_WIRED | VB_HIGH | SCAP | SCAP_FC


def frame(msg_type: int, payload: bytes) -> bytes:
    body = bytes([msg_type, len(payload)]) + payload
    crc = pfd.crc16(body)
    return PREAMBLE + body + bytes([crc >> 8, crc & 0xFF])


def supply(time_us, *, cause=0, lines=V10_ALL_UP, holdup=2, scap_mv=2480,
           pg_falls=0, vb_falls=0, reset=1, prev_flags=0,
           pg_age=NONE_MS, vb_age=NONE_MS, prev_run=0,
           prev_pg_lead=NONE_MS, prev_vb_lead=NONE_MS,
           prev_pg_falls=0, prev_vb_falls=0, prev_scap=NONE_MV) -> bytes:
    return struct.pack(FMT, time_us, 1, cause, lines, holdup, scap_mv, pg_falls, vb_falls,
                       reset, prev_flags, pg_age, vb_age, prev_run, prev_pg_lead, prev_vb_lead,
                       prev_pg_falls, prev_vb_falls, prev_scap)


def parse(tmp_path: Path, payloads) -> dict:
    p = tmp_path / "flight_supply.bin"
    p.write_bytes(b"".join(frame(0x70, x) for x in payloads) + b"\x00" * 16)
    _records, _stats, config = pfd.parse_binary_file(str(p))
    return config


def test_registered_with_the_firmware_size():
    assert pfd.MSG_SUPPLY_STATUS == 0x70
    assert pfd.MSG_NAMES[0x70] == "SupplyStatus"
    assert pfd.MSG_EXPECTED_LEN[0x70] == 42
    assert struct.calcsize(pfd.FMT_SUPPLY_STATUS) == 42
    assert pfd.FMT_SUPPLY_STATUS.replace(" ", "") == FMT


def test_decode_a_v10_record_with_the_run_before():
    rec = pfd.decode_supply_status(supply(
        5_000_000, cause=1, lines=V10_ALL_UP & ~PG_HIGH, pg_falls=1, pg_age=12, reset=9,
        prev_flags=PREV_VALID | V10_ALL_UP, prev_run=813_800, prev_pg_lead=1800,
        prev_pg_falls=1, prev_scap=1120))
    assert rec["pg_rail_changed"] is True and rec["vbuck_ok_changed"] is False
    assert rec["pg_rail_high"] is False      # VBATT off now
    assert rec["vbuck_ok_high"] is True
    assert rec["scap_v"] == 2.48 and rec["scap_from_fc"] is True
    assert rec["holdup_name"] == "charged"
    assert (rec["pg_rail_falls"], rec["pg_rail_fall_age_ms"]) == (1, 12)
    assert rec["vbuck_ok_fall_age_ms"] is None
    assert rec["reset_name"] == "brownout"
    prev = rec["prev"]
    assert prev["run_ms"] == 813_800
    assert (prev["pg_rail_falls"], prev["pg_rail_lead_ms"]) == (1, 1800)
    assert prev["vbuck_ok_lead_ms"] is None
    assert prev["scap_v"] == 1.12
    assert pfd.decode_supply_status(b"\x00" * 41) is None


def test_decode_a_beetle_record():
    # No PG_RAIL, and the Beetle's VBUCK_OK is on the flight computer: not wired
    # reads None, never "low". A power-on boot has no run before it.
    rec = pfd.decode_supply_status(supply(1_000_000, lines=SCAP, scap_mv=NONE_MV, holdup=4))
    assert rec["pg_rail_high"] is None and rec["vbuck_ok_high"] is None
    assert rec["scap_sensed"] is True and rec["scap_from_fc"] is False
    assert rec["scap_v"] is None
    assert rec["holdup_name"] == "no reading"
    assert rec["reset_name"] == "power-on"
    assert rec["prev_valid"] is False and rec["prev"] is None


def test_parser_collects_records_into_config(tmp_path):
    config = parse(tmp_path, [supply(1_000_000), supply(2_000_000),
                              b"\x00" * 40])   # a wrong length is skipped
    assert [r["time_us"] for r in config["supply_status"]] == [1_000_000, 2_000_000]


def test_health_ok_when_nothing_fell(tmp_path):
    from flight_report.modules import health

    config = parse(tmp_path, [supply(1_000_000, scap_mv=2470), supply(2_000_000, scap_mv=2490)])
    v = health._supply(config)
    assert v["status"] == health.OK
    assert v["detail"] == "V_SCAP 2.47-2.49 V, PG_RAIL and VBUCK_OK never fell"

    beetle = parse(tmp_path, [supply(1_000_000, lines=SCAP, scap_mv=2480)])
    assert health._supply(beetle)["detail"] == (
        "V_SCAP 2.48 V, no supply line on this board's out computer")


def test_health_problem_when_vbatt_went_off_in_the_log(tmp_path):
    from flight_report.modules import health

    config = parse(tmp_path, [
        supply(100_000_000),
        # The edge record: PG_RAIL fell 3 ms before it, at OC uptime 100.497 s.
        supply(100_500_000, cause=1, lines=V10_ALL_UP & ~PG_HIGH, pg_falls=1, pg_age=3),
        supply(101_000_000, lines=V10_ALL_UP & ~PG_HIGH, pg_falls=1, pg_age=503),
    ])
    v = health._supply(config)
    assert v["status"] == health.PROBLEM
    assert "VBATT went off 1 time while the log was recording, PG_RAIL (OC uptime 100.497 s)" in v["detail"]


def test_health_check_for_pad_falls_and_cap_advisories(tmp_path):
    from flight_report.modules import health

    # VBATT went off twice on the pad before the log began; the cap never charged.
    config = parse(tmp_path, [supply(900_000_000, pg_falls=2, pg_age=60_000, holdup=3),
                              supply(901_000_000, pg_falls=2, pg_age=61_000, holdup=3)])
    v = health._supply(config)
    assert v["status"] == health.CHECK
    assert "VBATT went off 2 times before the log began, PG_RAIL" in v["detail"]
    assert "hold-up cap NOT CHARGING" in v["detail"]


def test_health_reports_a_reset_inside_the_log(tmp_path):
    from flight_report.modules import health

    # Boot 1 records, then the OC browns out: boot 2's clock restarts, and its
    # records carry the run before (VBATT fell 1.8 s before it ended).
    after = dict(reset=9, prev_flags=PREV_VALID | V10_ALL_UP, prev_run=813_800,
                 prev_pg_lead=1800, prev_pg_falls=1, prev_scap=1120)
    config = parse(tmp_path, [supply(812_000_000), supply(813_000_000),
                              supply(2_500_000, **after), supply(3_500_000, **after)])
    v = health._supply(config)
    assert v["status"] == health.PROBLEM
    assert ("the out computer's run before this boot (813.8 s) ended in a brownout reset; "
            "VBATT went off (PG_RAIL) 1.8 s before it ended, V_SCAP last 1.12 V") in v["detail"]

    # The same run before, but the log starts after the reboot: it happened
    # outside this log, so it is a CHECK.
    only_after = parse(tmp_path, [supply(2_500_000, **after)])
    assert health._supply(only_after)["status"] == health.CHECK

    # A reset inside the log with no supply line down before it.
    plain = dict(reset=4, prev_flags=PREV_VALID | V10_ALL_UP, prev_run=50_000)
    v = health._supply(parse(tmp_path, [supply(50_000_000), supply(2_000_000, **plain)]))
    assert v["status"] == health.CHECK
    assert "the out computer reset inside the log (panic); no supply line fell before it" in v["detail"]


def test_a_clock_wrap_is_not_a_reset():
    from flight_report.modules import health

    recs = [pfd.decode_supply_status(supply(t)) for t in (0xFFFF_0000, 0x000E_0000)]
    assert len(health._supply_boots(recs)) == 1
    recs = [pfd.decode_supply_status(supply(t)) for t in (500_000_000, 2_000_000)]
    assert len(health._supply_boots(recs)) == 2


def test_health_omits_the_check_without_records():
    from flight_report.modules import health

    assert health._supply({"supply_status": []}) is None
    assert health._supply({}) is None
