"""Flight Replay: the spec it ships, the OpenRocket reader, and how the report
carries the viewer.

The viewer itself is WebGL and is checked by eye; what can go wrong without a
screen is here — a spec the viewer cannot read, a headline number that differs
from the one the replay shows at that moment, a design file that will not
parse, or a report that inlines three.js twice or not at all.
"""

from __future__ import annotations

import base64
import gzip
import io
import json
import re
import sys
import zipfile
from pathlib import Path

import numpy as np
import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
SAMPLE_BIN = REPO_ROOT / "examples" / "flights" / "flight_20260705_174532.bin"
GOLDEN_BIN = REPO_ROOT / "tests" / "test_data" / "flight_20260615_170318.bin"

if str(REPO_ROOT / "Data_Analysis") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "Data_Analysis"))


@pytest.fixture(scope="module")
def sample_spec() -> dict:
    from flight_report.flight import Flight
    from flight_report.modules.replay import build_replay
    return build_replay(Flight.from_bin(SAMPLE_BIN), ork=None)


def _at(ts: list, ys: list, t: float) -> float:
    return float(np.interp(t, np.asarray(ts, float), np.asarray(ys, float)))


# ---------------------------------------------------------------------------
# the spec

def test_spec_is_well_formed(sample_spec: dict) -> None:
    nav = sample_spec["nav"]
    n = len(nav["t"])
    assert n > 100
    for k in ("e", "n", "u", "ve", "vn", "vu", "qw", "qx", "qy", "qz", "roll", "state"):
        assert len(nav[k]) == n, f"nav.{k} has {len(nav[k])} rows, nav.t has {n}"
    for k in ("e", "n", "u", "qw", "qx", "qy", "qz"):
        assert None not in nav[k], f"nav.{k} carries a NaN"
    assert nav["t"] == sorted(nav["t"]), "nav rows are not in time order"
    w0, w1 = sample_spec["window"]
    assert w0 <= nav["t"][0] and nav["t"][-1] <= w1 + 1e-6
    norms = np.sqrt(sum(np.asarray(nav[k]) ** 2 for k in ("qw", "qx", "qy", "qz")))
    assert np.allclose(norms, 1.0, atol=2e-3), "attitude quaternions are not unit"
    if "bridged" in nav:
        assert len(nav["bridged"]) == n


def test_events_run_in_order(sample_spec: dict) -> None:
    events = sample_spec["events"]
    keys = [e["key"] for e in events]
    times = [e["t"] for e in events]
    assert times == sorted(times)
    assert keys[0] == "launch" and keys[-1] == "landed", keys
    assert "apogee" in keys and "burnout" in keys
    assert any(e.get("chute") for e in events), "no canopy event on a flight that deployed"


def test_apogee_marker_shows_the_headline_apogee(sample_spec: dict) -> None:
    """Jumping to "Apogee" must show the figure the replay quotes as the apogee."""
    alt, summary = sample_spec["alt"], sample_spec["summary"]
    t_apo = next(e["t"] for e in sample_spec["events"] if e["key"] == "apogee")
    assert _at(alt["t"], alt["m"], t_apo) == pytest.approx(summary["apogeeM"], abs=0.05)
    assert max(alt["m"]) == pytest.approx(summary["apogeeM"], abs=0.05)
    # The card's raw maximum can only sit at or above the pulse-free one.
    assert summary["apogeeM"] <= summary["reportApogeeM"] + 1e-6


def test_max_speed_is_a_sample_the_replay_shows(sample_spec: dict) -> None:
    nav, summary = sample_spec["nav"], sample_spec["summary"]
    bridged = nav.get("bridged") or [0] * len(nav["t"])
    shown = max(float(np.hypot(np.hypot(e, n), u)) for e, n, u, b
                in zip(nav["ve"], nav["vn"], nav["vu"], bridged) if not b)
    assert shown == pytest.approx(summary["maxSpeedMps"], abs=0.05)
    assert summary["maxSpeedMps"] <= summary["reportMaxSpeedMps"] + 1e-6


def test_repeated_gnss_fixes_do_not_judge_the_filter() -> None:
    """The golden log's receiver re-sends one position (38, -122) for the whole
    flight. Held against that, the filter "disagrees" by 600 m and the replay
    would fly a vertical line; a repeated fix is not a new one."""
    from flight_report.flight import Flight
    from flight_report.modules.replay import build_replay
    spec = build_replay(Flight.from_bin(GOLDEN_BIN), ork=None)
    assert "nav" in spec
    assert "bridged" not in spec
    assert not any("GNSS" in w for w in spec["warnings"]), spec["warnings"]


def test_a_deployment_charge_is_not_altitude() -> None:
    """A charge's pressure pulse reads as altitude (Monarch, 2026-12-13: 1340 m
    against ~1090 m). The replay's barometer skips it; the peak survives."""
    from flight_report.summary import clean_baro_agl

    rate = 500.0
    t = np.arange(0.0, 20.0, 1.0 / rate)
    # On the pad for 2 s, then a parabola that tops out at 300 m at t = 10 s.
    h = np.where(t < 2.0, 0.0, np.maximum(0.0, 300.0 - 0.5 * 9.375 * (t - 10.0) ** 2))
    pulse = (t >= 10.02) & (t < 10.4)
    h_read = h + np.where(pulse, 150.0, 0.0)
    p0 = 101325.0
    p = p0 * (1.0 - h_read / 44330.0) ** 5.255
    records = {"BMP585": [{"time_us": int(round(ti * 1e6)), "pressure_pa": float(pi)}
                          for ti, pi in zip(t, p)]}

    _, alt = clean_baro_agl(records, 0, charges=[10.0])
    assert max(alt) == pytest.approx(300.0, abs=1.0)
    _, kept = clean_baro_agl(records, 0, charges=[])
    assert max(kept) > 400.0, "without the charge time the pulse should still be there"


# ---------------------------------------------------------------------------
# OpenRocket designs

ORK_XML = b"""<?xml version='1.0' encoding='utf-8'?>
<openrocket version="1.9" creator="test">
  <rocket>
    <name>Test Rocket</name>
    <subcomponents>
      <stage>
        <name>Sustainer</name>
        <subcomponents>
          <nosecone>
            <name>Nose</name>
            <length>0.2</length>
            <shape>ogive</shape>
            <shapeparameter>1.0</shapeparameter>
            <aftradius>0.025</aftradius>
            <appearance><paint red="255" green="0" blue="0"/></appearance>
          </nosecone>
          <bodytube>
            <name>Body</name>
            <length>0.6</length>
            <radius>auto 0.025</radius>
            <subcomponents>
              <trapezoidfinset>
                <name>Fins</name>
                <axialoffset method="bottom">0.0</axialoffset>
                <fincount>3</fincount>
                <rootchord>0.08</rootchord>
                <tipchord>0.04</tipchord>
                <sweeplength>0.03</sweeplength>
                <height>0.05</height>
                <thickness>0.003</thickness>
              </trapezoidfinset>
              <launchlug>
                <name>Lug</name>
                <axialoffset method="middle">0.0</axialoffset>
                <radius>0.004</radius>
                <length>0.05</length>
                <radialdirection>30</radialdirection>
              </launchlug>
              <parachute>
                <name>Chute</name>
                <diameter>0.6</diameter>
              </parachute>
            </subcomponents>
          </bodytube>
        </subcomponents>
      </stage>
    </subcomponents>
  </rocket>
</openrocket>
"""


def _zipped(xml: bytes) -> bytes:
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w") as z:
        z.writestr("rocket.ork", xml)
    return buf.getvalue()


@pytest.mark.parametrize("packing", ["zip", "gzip", "plain"])
def test_reads_an_openrocket_design(packing: str) -> None:
    from flight_report.openrocket import read_ork
    data = {"zip": _zipped, "gzip": gzip.compress, "plain": lambda b: b}[packing](ORK_XML)
    m = read_ork(data, name="test.ork")

    assert m["name"] == "Test Rocket" and m["file"] == "test.ork"
    assert m["length"] == pytest.approx(0.8)
    assert m["diameter"] == pytest.approx(0.05)
    nose, body = m["profile"]
    assert nose["part"] == "nosecone" and nose["points"][0] == [0.0, 0.0]
    assert nose["points"][-1] == pytest.approx([0.2, 0.025])
    assert nose["color"] == [1.0, 0.0, 0.0]
    assert body["points"][0] == pytest.approx([0.2, 0.025])   # "auto" radius resolved
    assert body["points"][-1] == pytest.approx([0.8, 0.025])
    (fins,) = m["fins"]
    assert fins["count"] == 3
    assert fins["x"] == pytest.approx(0.72)                    # flush with the aft end
    assert max(p[1] for p in fins["points"]) == pytest.approx(0.05)
    (lug,) = m["lugs"]
    assert lug["kind"] == "lug" and lug["angle"] == 30.0
    assert lug["x"] == pytest.approx(0.475)                    # centred on the tube
    assert [c["diameter"] for c in m["parachutes"]] == [0.6]
    assert m["warnings"] == []


def test_a_design_that_will_not_parse_costs_only_the_model(tmp_path: Path) -> None:
    from flight_report.flight import Flight
    from flight_report.modules.replay import build_replay
    bad = tmp_path / "broken.ork"
    bad.write_bytes(b"PK\x03\x04 not really a zip")
    spec = build_replay(Flight.from_bin(SAMPLE_BIN), ork=bad)
    assert "nav" in spec and spec["rocketModel"] is None
    assert any("broken.ork" in w and "generic model" in w for w in spec["warnings"])


def test_finds_the_design_kept_with_the_log(tmp_path: Path) -> None:
    from flight_report.openrocket import find_ork_for
    log = tmp_path / "flight_20260101_120000.bin"
    log.write_bytes(b"")
    assert find_ork_for(log) is None
    (tmp_path / "Rocket.ork").write_bytes(ORK_XML)
    assert find_ork_for(log) == tmp_path / "Rocket.ork"           # the only one
    (tmp_path / "Other.ork").write_bytes(ORK_XML)
    assert find_ork_for(log) is None                               # which one? none
    (tmp_path / "flight_20260101_120000.ork").write_bytes(ORK_XML)
    assert find_ork_for(log) == tmp_path / "flight_20260101_120000.ork"  # named for it


def test_the_attached_design_reaches_the_spec(tmp_path: Path) -> None:
    from flight_report.flight import Flight
    from flight_report.modules.replay import analyze
    flight = Flight.from_bin(SAMPLE_BIN)
    design = tmp_path / "Test.ork"
    design.write_bytes(_zipped(ORK_XML))
    flight.metadata["ork_path"] = str(design)
    result = analyze(flight)
    (spec,) = result.replays
    assert spec["rocketModel"]["file"] == "Test.ork"
    assert "Test.ork" in result.note


# ---------------------------------------------------------------------------
# the report

def _render(modules: list[str]) -> str:
    from flight_report.flight import Flight
    from flight_report.registry import LEVEL_FLIGHT, MODULES, run_module
    from flight_report.render import render_report
    flight = Flight.from_bin(SAMPLE_BIN)
    flight.load()
    results = [run_module(name, fn, flight) for name, fn, _ in MODULES if name in modules]
    return render_report(flight, results, level=LEVEL_FLIGHT)


@pytest.fixture(scope="module")
def replay_html() -> str:
    return _render(["replay"])


def _replay_specs(html: str) -> list[dict]:
    out = []
    for tag, body in re.findall(
        r'<script type="application/json" class="replay-spec"([^>]*)>(.*?)</script>', html, re.S
    ):
        if 'data-encoding="gzip+base64"' in tag:
            raw = gzip.decompress(base64.b64decode(body.strip())).decode("utf-8")
        else:
            raw = body.replace("\\u003c", "<")
        out.append(json.loads(raw))
    return out


def test_report_carries_the_replay(replay_html: str) -> None:
    assert 'id="replay"' in replay_html
    (spec,) = _replay_specs(replay_html)
    assert spec["id"] == "replay-flight"
    assert len(spec["nav"]["t"]) > 100
    assert f'id="{spec["id"]}"' in replay_html, "no element for the viewer to mount in"


def test_viewer_and_three_are_inlined_once_in_order(replay_html: str) -> None:
    three = replay_html.count("globalThis.TRThree={THREE:")
    viewer = replay_html.count("globalThis.FlightReplay = { mount };")
    assert three == 1, f"three.js inlined {three} times"
    assert viewer == 1, f"the viewer inlined {viewer} times"
    assert replay_html.index("globalThis.TRThree={THREE:") < replay_html.index("globalThis.FlightReplay")


def test_a_refused_full_screen_says_so(replay_html: str) -> None:
    """The full screen button answers when the browser refuses the request.

    A frame without allowfullscreen rejects it and an iPhone has no such call
    at all. Either way the button used to do nothing, with the rejection left
    unhandled in the console.
    """
    assert "root.requestFullscreen()?.catch(refused)" in replay_html
    assert "Full screen is not available here" in replay_html


def test_a_report_without_a_replay_carries_no_three() -> None:
    html = _render(["timing"])
    assert "TRThree" not in html and "FlightReplay" not in html
