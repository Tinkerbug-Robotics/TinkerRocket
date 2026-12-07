"""The ascent channels' flight record (staging, air start; owner 2026-12-06).

PYRO_ASCENT_TRACE_MSG (0x71, PyroAscentTraceData) and PYRO_ASCENT_SETTINGS_MSG
(0x72, PyroAscentSettingsData) are new, so no flight log carries them yet: the
.bin under test is synthesised with the framing the out computer writes,
[AA 55 AA 55][type][len][payload][CRC16 BE]. The wire layouts are pinned on the
firmware side by static_asserts and the host gtest (test_pyro_ascent_policy);
this pins the Python reading of them, that the parser registers both types,
and what the flight report makes of them.
"""

from __future__ import annotations

import math
import re
import struct
import sys
from pathlib import Path
from types import SimpleNamespace

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
if str(REPO_ROOT / "Data_Analysis") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "Data_Analysis"))

import plot_flight_data_mini as pfd  # noqa: E402

TYPES_H = (REPO_ROOT / "tinkerrocket-idf/components/TR_RocketComputerTypes/RocketComputerTypes.h").read_text()
FIXTURE = REPO_ROOT / "tests_cpp/fixtures/wire/commands/cmd34_pyro_76.bin"
PREAMBLE = bytes([0xAA, 0x55, 0xAA, 0x55])
NAN = float("nan")


def frame(msg_type: int, payload: bytes) -> bytes:
    body = bytes([msg_type, len(payload)]) + payload
    crc = pfd.crc16(body)
    return PREAMBLE + body + bytes([crc >> 8, crc & 0xFF])


def static_size(name: str) -> int:
    return int(re.search(r"static_assert\(sizeof\(%s\) == (\d+)" % name, TYPES_H).group(1))


def trace(time_us, since_launch_ms, flags, tilt, pred, phases, whys,
          since_burnout_ms=0, climb=80.0, height=300.0, drag=12.0, max_tilt=None) -> bytes:
    return struct.pack(pfd.FMT_PYRO_ASCENT_TRACE, 1, time_us, since_launch_ms, since_burnout_ms, flags,
                       tilt, pred, climb, height, drag, tilt if max_tilt is None else max_tilt,
                       *phases, *whys)


def settings_payload(time_us: int = 5_000_000) -> bytes:
    pyro_frame = FIXTURE.read_bytes()[1:]   # the fixture is [cmd 34][76-byte frame]
    assert len(pyro_frame) == 76
    return struct.pack("<BI", 1, time_us) + pyro_frame + struct.pack("<3f", 3.0, 0.1, 0.2)


def test_the_records_are_the_firmwares_sizes_and_codes():
    assert pfd.SIZE_OF_PYRO_ASCENT_TRACE == static_size("PyroAscentTraceData") == 46
    assert pfd.SIZE_OF_PYRO_ASCENT_SETTINGS == static_size("PyroAscentSettingsData") == 93
    assert re.search(r"PYRO_ASCENT_TRACE_MSG\s*=\s*0x71;", TYPES_H)
    assert re.search(r"PYRO_ASCENT_SETTINGS_MSG\s*=\s*0x72;", TYPES_H)
    assert pfd.MSG_PYRO_ASCENT_TRACE == 0x71 and pfd.MSG_PYRO_ASCENT_SETTINGS == 0x72
    assert pfd.MSG_NAMES[0x71] == "PyroAscentTrace" and pfd.MSG_NAMES[0x72] == "PyroAscentSettings"
    assert pfd.MSG_EXPECTED_LEN[0x71] == 46 and pfd.MSG_EXPECTED_LEN[0x72] == 93


def test_a_trace_record_decodes():
    rec = pfd.decode_pyro_ascent_trace(
        trace(9_000_000, 4100, 0x01 | 0x02 | 0x10, 4.2, 10.3, (0, 0, 3, 5), (0, 0, 2, 4), since_burnout_ms=2100))
    assert rec["since_launch_ms"] == 4100 and rec["since_burnout_ms"] == 2100
    assert rec["imu_healthy"] and rec["burnout"] and rec["event"] and not rec["apogee"]
    assert math.isclose(rec["tilt_deg"], 4.2, rel_tol=1e-6)
    assert math.isclose(rec["pred_tilt_deg"], 10.3, rel_tol=1e-6)
    assert [c["phase"] for c in rec["channels"]] == ["off", "off", "firing", "locked_out"]
    assert rec["channels"][2]["cause"] == "predicted_tilt" and rec["channels"][2]["lockout"] is None
    assert rec["channels"][3]["lockout"] == "tilt_since_launch" and rec["channels"][3]["cause"] is None


def test_no_forecast_and_no_burnout_read_as_none():
    rec = pfd.decode_pyro_ascent_trace(trace(1, 0, 0x01, 0.5, NAN, (1, 0, 0, 0), (0, 0, 0, 0), since_burnout_ms=0))
    assert rec["pred_tilt_deg"] is None and rec["since_burnout_ms"] is None
    assert pfd.decode_pyro_ascent_trace(b"\x00" * 45) is None
    assert pfd.decode_pyro_ascent_trace(b"\x02" + b"\x00" * 45) is None   # a version this reader does not know


def test_the_settings_record_reads_the_frame_the_fc_flies():
    rec = pfd.decode_pyro_ascent_settings(settings_payload())
    ch = rec["channels"]
    assert (ch[2]["mode"], ch[2]["delay_s"], ch[2]["max_tilt_deg"]) == (3, 1.25, 25)
    assert (ch[2]["until_tilt_deg"], ch[2]["until_max_s"]) == (10, 10.0)
    assert ch[3]["until_tilt_deg"] == 0 and ch[3]["until_max_s"] is None
    assert ch[3]["max_tilt_ever_deg"] == 45 and math.isclose(ch[3]["min_height_m"], 30.5, rel_tol=1e-6)
    assert (rec["forecast_s"], round(rec["forecast_step_s"], 6), round(rec["drag_tau_s"], 6)) == (3.0, 0.1, 0.2)


def log_frames() -> list[bytes]:
    return [
        frame(0x72, settings_payload()),
        frame(0x72, settings_payload(5_100_000)),   # a later copy: the first is kept
        frame(0x71, trace(5_000_000, 0, 0x01 | 0x10, 1.0, 1.1, (0, 0, 1, 1), (0, 0, 0, 0))),
        frame(0x71, trace(8_500_000, 3500, 0x01 | 0x02 | 0x10, 3.0, 6.0, (0, 0, 2, 3), (0, 0, 0, 1),
                          since_burnout_ms=1500)),
        frame(0x71, trace(10_000_000, 5000, 0x01 | 0x02 | 0x10, 4.4, 10.1, (0, 0, 3, 4), (0, 0, 2, 1),
                          since_burnout_ms=3000)),
        frame(0x71, b"\x01" + b"\x00" * 44),   # wrong length: skipped
    ]


def build_log(tmp_path: Path) -> Path:
    p = tmp_path / "flight_ascent_trace.bin"
    p.write_bytes(b"".join(log_frames()) + b"\x00" * 16)
    return p


def test_the_parser_collects_both(tmp_path):
    records, stats, config = pfd.parse_binary_file(str(build_log(tmp_path)))
    assert [r["since_launch_ms"] for r in records["PyroAscentTrace"]] == [0, 3500, 5000]
    assert config["pyro_ascent_settings"]["time_us"] == 5_000_000
    assert stats["type_counts"]["PyroAscentTrace"] == 3
    assert stats["type_counts"]["PyroAscentSettings"] == 2


def test_the_report_names_what_decided_each_channel(tmp_path):
    from flight_report.events import ascent_trace
    from flight_report.modules import deployment

    records, _stats, config = pfd.parse_binary_file(str(build_log(tmp_path)))
    flight = SimpleNamespace(records=records, config=config, t0_us=5_000_000)
    tr = ascent_trace(flight)
    assert set(tr) == {3, 4}
    assert tr[3]["waited_s"] == 3.5 and tr[3]["decided_s"] == 5.0 and tr[3]["cause"] == "predicted_tilt"
    assert math.isclose(tr[3]["pred_tilt_deg"], 10.1, rel_tol=1e-6)
    assert tr[4]["cause"] == "delay" and tr[4]["waited_s"] is None

    a = {"kind": "staging", "mode": 3, "set_s": 1.25, "until": {"tilt_deg": 10, "max_s": 10.0}, "trace": tr[3]}
    assert deployment._ascent_line(a) == \
        "staging, set for 1.25 s after burnout, then until a predicted tilt of 10° or 10.00 s"
    assert deployment._ascent_decision(a) == "; due at 5.00 s by the predicted tilt (tilt 4.4°, predicted 10.1°)"
    # A log from before the record says what it always said.
    assert deployment._ascent_decision({"trace": None}) == ""


# --------------------------------------------------------------- the section
# Staging and Air Start (flight_report/modules/staging.py): the forecast
# against the tilt that followed, and what each channel did. The trace is
# logged on every flight (owner 2026-12-06), so the section must work with no
# staging or air-start channel too.

G = 9.80665


def predict_tilt_deg(tilt, climb, drag, g=G, horizon=3.0):
    """PyroAscentPolicy.h predictTiltDeg(), line for line, for the synthetic flights."""
    tilt = max(tilt, 0.0)
    if tilt >= 89.0 or climb <= 0.0:
        return tilt if tilt > 90.0 else 90.0
    th = math.radians(tilt)
    vz, vh, v0 = climb, climb * math.tan(th), climb / math.cos(th)
    k = drag / (v0 * v0) if drag > 0.0 and v0 > 0.0 else 0.0
    n = round(horizon / 0.1)
    dt = horizon / n
    for _ in range(n):
        v = math.hypot(vh, vz)
        slow = 1.0 + k * v * dt
        vh = vh / slow
        vz = vz / slow - G * dt
    return math.degrees(math.atan2(vh, vz))


def coast_trace(bias_deg=0.0, phases=lambda t: (0, 0, 0, 0), whys=lambda t: (0, 0, 0, 0)) -> list[bytes]:
    """A flight that flies the forecast's own physics: 2 s of boost, then a coast
    under gravity and k v^2 drag with the nose along the path, to apogee.
    Records every 0.1 s as the flight computer writes them; `bias_deg` is added
    to every forecast."""
    k, burnout_s, v_b, tilt_b = 0.0006, 2.0, 160.0, 4.0
    out = []
    vh, vz = v_b * math.sin(math.radians(tilt_b)), v_b * math.cos(math.radians(tilt_b))
    t, dt, next_rec = burnout_s, 0.001, 0.0
    # The boost: the nose held at the burnout tilt, climbing; no forecast checked.
    while next_rec < burnout_s - 1e-9:
        climb = v_b * next_rec / burnout_s
        out.append(frame(0x71, trace(5_000_000 + round(next_rec * 1e6), round(next_rec * 1e3), 0x01,
                                     tilt_b, predict_tilt_deg(tilt_b, climb, 0.0), phases(next_rec),
                                     whys(next_rec), climb=climb)))
        next_rec = round(next_rec + 0.1, 6)
    while vz > 0.0:
        if t >= next_rec - 1e-9:
            v = math.hypot(vh, vz)
            tilt = math.degrees(math.atan2(vh, vz))
            pred = predict_tilt_deg(tilt, vz, k * v * v) + bias_deg
            out.append(frame(0x71, trace(5_000_000 + round(t * 1e6), round(t * 1e3), 0x01 | 0x02, tilt, pred,
                                         phases(t), whys(t), since_burnout_ms=round((t - burnout_s) * 1e3),
                                         climb=vz, drag=k * v * v)))
            next_rec = round(next_rec + 0.1, 6)
        v = math.hypot(vh, vz)
        vh -= k * v * vh * dt
        vz -= (k * v * vz + G) * dt
        t += dt
    return out


def staging_report(tmp_path, frames, name="flight_staging.bin"):
    from flight_report.flight import Flight
    from flight_report.modules import staging

    p = tmp_path / name
    p.write_bytes(b"".join(frames) + b"\x00" * 16)
    return staging.analyze(Flight.from_bin(p))


def test_a_right_forecast_lies_on_the_tilt_three_seconds_later(tmp_path):
    from flight_report.modules import staging

    res = staging_report(tmp_path, coast_trace())
    m = res.metrics
    assert abs(m["Forecast minus tilt, mean"].value) < 0.5, m
    assert abs(m["Forecast minus tilt, RMS"].value) < 1.0, m
    lead = m["Forecast lead at 10° (the apps' default)"]
    secs = float(re.search(r": (-?[\d.]+) s ahead", lead).group(1))
    assert abs(secs - 3.0) < 0.2, lead
    assert not res.warnings, res.warnings
    # No channel set for staging or air start: the check alone.
    assert [c["id"] for c in res.charts] == ["chart-tilt-forecast"] and not res.groups
    assert "every flight" in res.note and staging.DEFAULT_HORIZON_S == 3.0


def test_a_forecast_that_runs_behind_is_flagged(tmp_path):
    res = staging_report(tmp_path, coast_trace(bias_deg=-5.0))
    assert res.metrics["Forecast minus tilt, mean"].value < -4.0
    assert any("ran behind at 10°" in w for w in res.warnings), res.warnings


def test_each_channel_shows_what_decided_it(tmp_path):
    res = staging_report(tmp_path, log_frames())
    groups = {g["name"]: dict(g["rows"]) for g in res.groups}
    assert set(groups) == {"Pyro 3: Staging", "Pyro 4: Air Start"}
    p3, p4 = groups["Pyro 3: Staging"], groups["Pyro 4: Air Start"]
    assert p3["Min time"] == "1.25 s after burnout" and p3["Max delay"] == "10.00 s after burnout"
    assert p3["Min time reached"] == "3.50 s"
    assert p3["Came due"] == "5.00 s, by the predicted tilt"
    assert round(p3["Forecast when it came due"].value, 1) == 10.1
    assert p4["Delay"] == "0.75 s after launch" and p4["Came due"] == "3.50 s, by its delay"
    assert "Min time" not in p4 and round(p4["Min height above pad"].value, 1) == 30.5
    # The decisions chart marks each channel's call and draws the predicted-tilt setting.
    ascent = next(c for c in res.charts if c["id"] == "chart-ascent-tilt")
    labels = {a["text"] for a in ascent["layout"]["annotations"]}
    assert {"Pyro 3 due", "Pyro 4 due"} <= labels
    assert any(t["name"] == "Pyro 3 predicted tilt" for t in ascent["traces"])


def test_a_lockout_names_its_reason(tmp_path):
    frames = [
        frame(0x72, settings_payload()),
        frame(0x71, trace(5_000_000, 0, 0x01 | 0x10, 1.0, 1.1, (0, 0, 1, 1), (0, 0, 0, 0))),
        frame(0x71, trace(7_000_000, 2000, 0x01 | 0x10, 31.0, 40.0, (0, 0, 1, 5), (0, 0, 0, 4),
                          height=120.0, climb=60.0)),
    ]
    res = staging_report(tmp_path, frames)
    p4 = {g["name"]: dict(g["rows"]) for g in res.groups}["Pyro 4: Air Start"]
    assert p4["Locked out"] == "2.00 s: the nose passed its max tilt since launch"
    assert round(p4["Tilt when it locked out"].value) == 31 and "Fired" not in p4
    assert "Pyro 4 locked out" in {a["text"] for a in
                                   next(c for c in res.charts if c["id"] == "chart-ascent-tilt")["layout"]["annotations"]}


def test_a_log_without_the_trace_has_no_section(tmp_path):
    res = staging_report(tmp_path, [frame(0x72, settings_payload())])
    assert not (res.metrics or res.charts or res.groups or res.warnings or res.note)


def test_the_section_follows_stability_and_owns_the_tilt_chart():
    from flight_report import registry
    from flight_report.modules import deployment

    names = [n for n, _fn, _lvl in registry.MODULES]
    assert names[names.index("stability") + 1] == "staging"
    # The decisions chart moved here from Deployment and Recovery.
    assert "chart-ascent-tilt" not in Path(deployment.__file__).read_text()
