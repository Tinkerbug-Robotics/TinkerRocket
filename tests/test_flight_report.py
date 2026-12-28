"""Smoke test for the flight_report suite (issue #184).

Runs the full suite against the canonical golden flight checked into
`tests/test_data/` (a new-PCB / IIS2MDC capture); fails if the report
doesn't render or any required section is missing.
"""

from __future__ import annotations

import math
import struct
import subprocess
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
GOLDEN_BIN = REPO_ROOT / "tests" / "test_data" / "flight_20260615_170318.bin"
# A complete flight, pad to touchdown. GOLDEN_BIN deliberately is not one: its
# record opens at 8.1 g, already under thrust, so it has no measurable liftoff.
SAMPLE_BIN = REPO_ROOT / "examples" / "flights" / "flight_20260705_174532.bin"

# A few tests reach into the report package directly rather than through the
# rendered HTML. Data_Analysis has no __init__.py, so it is put on the path the
# same way the package's own modules do it — once, here, rather than inside a
# test where it would leak into every test that runs afterwards.
if str(REPO_ROOT / "Data_Analysis") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "Data_Analysis"))

# Sections that must not appear. Most of the second report's modules were
# deleted outright; this one remains on disk and must stay out of the report,
# because overview now draws those series itself. Flight stabilization used to be listed
# here too; it is a flight section now, shown only on a flight stabilization flight (see
# test_flight_stabilization_stays_out_of_a_flight_flown_without_it).
DETAILED_SECTIONS = [
    'id="sensor_charts"',
]

# The whole report, in one page. The second level is gone and most of its
# modules with it; what survived was folded in here.
FLIGHT_SECTIONS = [
    'id="overview"',
    'id="globe"',
    'id="rocket_state"',
    'id="power"',
    'id="vibration"',
    'id="deployment"',
    'id="barometer"',
    'id="parser_stats"',
    'id="timing"',
    'id="settings"',
    'id="system"',
]


@pytest.fixture(scope="module")
def reports(tmp_path_factory: pytest.TempPathFactory) -> dict[str, Path]:
    """Run the suite once against the golden flight; yield the report.

    There used to be two levels and this returned both. The detailed report is
    gone — its sections were folded into this one — so the mapping has a single
    entry rather than being flattened away, because the tests read it by name
    and a dict keeps that readable if a second document ever returns.
    """
    if not GOLDEN_BIN.exists():
        pytest.skip(f"Golden flight missing: {GOLDEN_BIN}")

    tmp_path = tmp_path_factory.mktemp("report")

    result = subprocess.run(
        [
            sys.executable, "-m", "Data_Analysis.flight_report",
            "run", str(GOLDEN_BIN),
            "--out", str(tmp_path),
        ],
        cwd=str(REPO_ROOT),
        capture_output=True,
        text=True,
        timeout=180,
    )
    print(result.stdout, file=sys.stderr)
    if result.returncode != 0:
        print(result.stderr, file=sys.stderr)
    assert result.returncode == 0, f"flight_report exited {result.returncode}"

    out = {"flight": tmp_path / f"{GOLDEN_BIN.stem}_report.html"}
    stray = list(tmp_path.glob("*_report_detailed.html"))
    assert not stray, f"a detailed report was still written: {stray}"
    for level, path in out.items():
        assert path.exists(), f"{level} report not written to {path}"
        assert path.stat().st_size > 100_000, f"{level} report suspiciously small"
    return out


@pytest.fixture(scope="module")
def report_html(reports: dict[str, Path]) -> Path:
    """The flight-level report — the one a flyer opens."""
    return reports["flight"]


def test_detailed_report_is_gone(reports: dict[str, Path]) -> None:
    """One report. The bring-up sections went with the second document.

    They are listed rather than merely absent so that promoting one back is a
    deliberate edit here, not something that quietly reappears.
    """
    html = reports["flight"].read_text(encoding="utf-8")
    present = [s for s in DETAILED_SECTIONS if s in html]
    assert not present, f"detailed-only sections are still rendering: {present}"


def test_flight_report_is_the_headline_read(reports: dict[str, Path]) -> None:
    """The flight report carries the summary card and charts, not raw diagnostics."""
    html = reports["flight"].read_text(encoding="utf-8")

    missing = [s for s in FLIGHT_SECTIONS if s not in html]
    assert not missing, f"Missing sections: {missing}"
    assert 'class="card"' in html, "Flight report is missing the summary card"

    # Still board bring-up rather than flying, so still not here.
    leaked = [s for s in ('id="log_buffer"', 'id="kinematic_checks"',
                          'id="sensor_noise"') if s in html]
    assert not leaked, f"Detailed-only sections leaked into the flight report: {leaked}"

    # Settings is reference material and belongs at the very bottom, below every
    # section that is actually about the flight.
    assert html.index('id="settings"') > html.index('id="deployment"'), (
        "Settings snapshot should sit below Deployment & Recovery"
    )
    assert html.index('id="timing"') > html.index('id="parser_stats"'), (
        "Per-sensor timing should follow the message counts it explains"
    )
    # What the flyer set comes first; what the firmware and sensors were
    # running comes after it, where a reader chasing a wrong number can still
    # find it without it crowding the settings they recognize.
    assert html.index('id="system"') > html.index('id="settings"'), (
        "System configuration should sit below the rocket settings"
    )


def test_report_has_inline_figures(reports: dict[str, Path]) -> None:
    """The report carries exactly one static PNG.

    The per-sensor timing histogram is the exception, and a deliberate one: it is
    a distribution rather than a series, nothing zooms into it, and rebuilding it
    as a Plotly figure would cost more than it returns. Every other flight-level
    visual is an interactive chart — the Roll PID section's figures were the
    last static holdouts, ported to charts 2026-08-29 — so the count is pinned
    rather than merely bounded: a second PNG appearing here should be a
    decision, not a drift.
    """
    flight = reports["flight"].read_text(encoding="utf-8")
    flight_figs = flight.count('<img src="data:image/png;base64,')
    assert flight_figs == 1, (
        f"Flight report should carry exactly one static PNG (per-sensor timing), "
        f"got {flight_figs}"
    )


def _unpack_steps(spec: dict) -> dict:
    """Mirror of the template's unpackSteps: x axes and Explore t arrive as integer steps.

    Kept in step with render._pack_axis by hand — there is no shared code
    between the Python that packs and the JavaScript that unpacks, so this is
    the third copy of the rule and the tests are what keep the three agreeing.
    """
    div = spec.get("stepDiv")
    if not div:
        return spec

    def axis(steps: list) -> list[float]:
        out, acc = [], 0
        for step in steps:
            acc += step
            out.append(acc / div)
        return out

    for t in spec.get("traces", []):
        if "xd" in t:
            t["x"] = axis(t.pop("xd"))
    for stream in (spec.get("streams") or {}).values():
        if "td" in stream:
            stream["t"] = axis(stream.pop("td"))
    if "td" in spec:
        spec["t"] = axis(spec.pop("td"))
    return spec


def _chart_specs(html: str) -> list[tuple[str, dict]]:
    """Every embedded chart spec, decoding the gzip+base64 form used by big ones."""
    import base64
    import gzip
    import json
    import re

    out = []
    for tag, body in re.findall(
        r'<script type="application/json" class="chart-spec"([^>]*)>(.*?)</script>', html, re.S
    ):
        chart_id = re.search(r'data-target="([^"]+)"', tag).group(1)
        if 'data-encoding="gzip+base64"' in tag:
            raw = gzip.decompress(base64.b64decode(body.strip())).decode("utf-8")
        else:
            raw = body.replace("\\u003c", "<")
        out.append((chart_id, _unpack_steps(json.loads(raw))))
    return out


# Credit <img> tags that sit inside the vendored CesiumJS bundle as inert string
# literals. Cesium only injects them into the DOM if you instantiate the imagery
# provider they belong to — Bing Maps and ion's Google layer — and this report
# instantiates neither: it uses Esri World Imagery and Esri Terrain3D, both
# keyless, both named explicitly in report.html.j2.
#
# Verified rather than assumed: a rendered report opened from file:// in headless
# Chrome and left to load for 35 s contacted exactly three hosts —
# tile.openstreetmap.org, services.arcgisonline.com and elevation3d.arcgis.com.
# Neither host below was requested.
#
# Keep this list exact and minimal. It exists so the assertion can still fail on
# a *new* external reference, which is the thing it is really guarding.
_INERT_VENDOR_URLS = {
    "http://dev.virtualearth.net/Branding/logo_powered_by.png",
    "https://assets.ion.cesium.com/google-credit.png",
}


def test_report_has_interactive_charts(report_html: Path) -> None:
    """Overview charts must be embedded intact, with the library inlined once."""
    import re

    html = report_html.read_text(encoding="utf-8")
    specs = _chart_specs(html)
    assert len(specs) >= 4, f"Expected ≥4 interactive charts, got {len(specs)}"

    for chart_id, spec in specs:
        assert spec["traces"], f"{chart_id} has no traces"
        for t in spec["traces"]:
            assert len(t["x"]) == len(t["y"]), f"{chart_id}/{t['name']} x-y length mismatch"

    # Inlined exactly once, and nothing loaded over the network at view time.
    # (Don't grep for CDN hostnames: plotly.js embeds "https://cdn.plot.ly/" as the
    # default topojsonURL config value, which these charts never fetch.)
    assert html.count("plotly.js (gl3d - minified)") == 1, "plotly.js not inlined exactly once"
    external = re.findall(r'<(?:script|link|img)\b[^>]*\b(?:src|href)\s*=\s*"(https?://[^"]*)"', html)
    assert not set(external) - _INERT_VENDOR_URLS, (
        "Report loads external subresources; it must stay self-contained: "
        f"{sorted(set(external) - _INERT_VENDOR_URLS)}"
    )


def test_osm_layer_survives_a_referrerless_page(report_html: Path) -> None:
    """A report opened from disk must not paint OSM's "Access blocked" tile.

    tile.openstreetmap.org answers a browser request that carries no Referer
    with a notice tile under HTTP 200, which errorTileUrl cannot catch. A
    file:// page never sends one, and neither does a page with an opaque
    origin: the web tool serves public reports under a CSP sandbox, so a
    public report in a tab or a frame sends none either. The template's answer
    is a tile layer that fetches with the X-Requested-With header OSM documents
    for referrer-less clients, used only on such pages. Guard both halves: the
    header, and the gate that keeps other pages on the plain <img> path, where
    a Referer goes out and no per-tile preflight is spent.
    """
    html = report_html.read_text(encoding="utf-8")
    assert 'class="map-spec"' in html, "fixture report carries no ground-track map"
    assert '"X-Requested-With": "XMLHttpRequest"' in html, "OSM layer lost its header fetch"
    assert "!/^https?:$/.test(location.protocol)" in html, "referrer-less gate is gone"
    assert 'self.origin === "null"' in html, "sandboxed (opaque-origin) pages lost the header fetch"
    assert "new HeaderTileLayer(OSM_URL, osmOptions)" in html
    assert "L.tileLayer(OSM_URL, osmOptions)" in html, "served pages must keep the <img> path"


def test_globe_goes_full_screen_itself(report_html: Path) -> None:
    """The globe's full screen button must enlarge the globe, not the page.

    A Cesium viewer puts document.body full screen unless it is told which
    element to use. The whole report filled the screen and the globe stayed its
    560px in the middle of it, which reads as a button that does not work.
    """
    html = report_html.read_text(encoding="utf-8")
    assert 'class="globe-spec"' in html, "fixture report carries no 3D globe"
    assert "fullscreenButton: true, fullscreenElement: target" in html


def test_web_tool_report_frames_may_go_full_screen() -> None:
    """Every frame the web tool shows a report in carries allowfullscreen.

    A public report runs at an opaque origin (the service worker's sandbox
    header), which is cross-origin to the tool, and a cross-origin frame may go
    full screen only when its iframe allows it. A frame without the attribute
    is a replay and a globe whose full screen buttons do nothing there.
    """
    import re

    webtool = REPO_ROOT / "Data_Analysis" / "webtool"
    frames = re.findall(r"<iframe\b[^>]*>", (webtool / "index.html").read_text(encoding="utf-8"))
    frames += re.findall(r'h\("iframe",\s*\{.*?\}\)', (webtool / "logui.js").read_text(encoding="utf-8"), re.S)
    assert len(frames) == 4, f"expected the tool's four report frames, found {len(frames)}"
    for frame in frames:
        assert "allowfullscreen" in frame, f"a report frame cannot go full screen: {frame}"


def _globe_specs(html: str) -> list[tuple[str, dict]]:
    """Every embedded 3D-globe spec, decoded the same way chart specs are."""
    import base64
    import gzip
    import json
    import re

    out = []
    for tag, body in re.findall(
        r'<script type="application/json" class="globe-spec"([^>]*)>(.*?)</script>', html, re.S
    ):
        globe_id = re.search(r'data-target="([^"]+)"', tag).group(1)
        if 'data-encoding="gzip+base64"' in tag:
            raw = gzip.decompress(base64.b64decode(body.strip())).decode("utf-8")
        else:
            raw = body.replace("\\u003c", "<")
        out.append((globe_id, json.loads(raw)))
    return out


def test_globe_carries_both_tracks(report_html: Path) -> None:
    """The 3D view must ship the nav filter and the raw GNSS track, both well-formed.

    Asserts structure only, never geometry: the golden flight's GNSS position is
    frozen at exactly (38.0, -122.0) for all 1,118 fixes, so on this fixture the
    "GNSS track" is a vertical line at a point and the two tracks disagree by the
    entire flight. Geometry assertions belong on a real capture.
    """
    specs = _globe_specs(report_html.read_text(encoding="utf-8"))
    assert len(specs) == 1, f"Expected exactly one globe, got {len(specs)}"
    _, spec = specs[0]

    keys = [t["key"] for t in spec["tracks"]]
    assert keys == ["filter", "gnss"], f"Expected filter and gnss tracks, got {keys}"

    for t in spec["tracks"]:
        pos = t["positions"]
        assert len(pos) % 3 == 0, f"{t['key']}: positions is not whole lon/lat/height triples"
        assert len(pos) == 3 * len(t["t"]), f"{t['key']}: {len(pos)//3} points but {len(t['t'])} timestamps"
        assert len(t["t"]) >= 2, f"{t['key']}: needs at least two samples to draw a line"
        lons, lats = pos[0::3], pos[1::3]
        assert all(-180.0 <= v <= 180.0 for v in lons), f"{t['key']}: longitude out of range"
        assert all(-90.0 <= v <= 90.0 for v in lats), f"{t['key']}: latitude out of range"
        assert t["t"] == sorted(t["t"]), f"{t['key']}: timestamps are not monotonic"

    # The origin residual is how far apart the two solutions are at launch, and
    # it is what tells a reader whether a later separation is real or just a
    # reconstructed datum. A bad ENU-origin reconstruction shows up here as a
    # large number, so bound it rather than merely checking it is a float.
    residual = spec["originResidualM"]
    assert isinstance(residual, (int, float)) and math.isfinite(residual)
    assert 0.0 <= residual < 50.0, (
        f"the two tracks start {residual} m apart — the nav track's ENU origin is "
        "being reconstructed badly, which shifts the whole track bodily"
    )

    # #1419: the spec says where the ENU origin came from — the firmware's own
    # frozen reference out of the Snapshot stream when the log has one, the
    # pad-fix average only as a fallback — so a reader can tell whether the
    # residual above is a datum error or a real launch-time disagreement.
    assert spec["referenceSource"] in ("logged", "reconstructed")
    assert spec["referenceConverged"] in (True, False, None)
    # This fixture is exactly the case the gate exists for: real-pad snapshots
    # beside a GNSS stream frozen at (38, -122). It must fall back, and say so.
    assert spec["referenceSource"] == "reconstructed"
    assert "refused" in (spec["referenceNote"] or "")


def test_globe_heights_are_above_the_pad(report_html: Path) -> None:
    """Both tracks must ship height-above-pad, not raw MSL.

    This is the assertion that catches a vertical-datum regression. Shipping GNSS
    MSL straight through would offset that track by the pad's elevation, and the
    page adds terrain height on top, so the track would float or submerge by that
    much. The golden flight's pad sits at ~4.5 m MSL and it reaches ~457 m, so
    MSL and AGL are only ~4.5 m apart there — hence the tight tolerance at the
    start of the track rather than a loose sanity band.
    """
    _, spec = _globe_specs(report_html.read_text(encoding="utf-8"))[0]

    pad = spec["pad"]
    assert -90.0 <= pad["lat"] <= 90.0 and -180.0 <= pad["lon"] <= 180.0

    for t in spec["tracks"]:
        heights = t["positions"][2::3]
        assert abs(heights[0]) < 25.0, (
            f"{t['key']} starts at {heights[0]} m above the pad — heights look like "
            "raw MSL rather than height above the pad"
        )
        assert max(heights) > 50.0, f"{t['key']} never climbs; heights are not a flight"
        assert max(heights) < 12_000.0, f"{t['key']} peaks at {max(heights)} m — implausible"


def test_globe_drops_out_when_cesium_cannot_be_patched(tmp_path: Path) -> None:
    """A bundle that stops taking the file:// worker patch costs the section, not the report.

    Without this the exception escapes into render_report, which has no
    per-module handling, and one stale vendor file loses the whole document. The
    globe module therefore asks for the bundle before it emits a spec.
    """
    from flight_report import cesium_bundle
    from flight_report.flight import Flight
    from flight_report.modules import globe

    if not GOLDEN_BIN.exists():
        pytest.skip(f"Golden flight missing: {GOLDEN_BIN}")

    flight = Flight.from_bin(GOLDEN_BIN)
    real = cesium_bundle._WORKER_IMPORT
    cesium_bundle.cesium_source.cache_clear()
    cesium_bundle._WORKER_IMPORT = "a bootstrap shape no Cesium build contains"
    try:
        result = globe.analyze(flight)
    finally:
        cesium_bundle._WORKER_IMPORT = real
        cesium_bundle.cesium_source.cache_clear()

    assert result.error is None, "the module raised instead of degrading"
    assert not result.globes, "a globe spec was emitted for an unpatchable bundle"
    assert any("3D view was left out" in w for w in result.warnings), (
        f"no warning explaining the missing globe; got {result.warnings}"
    )


def test_globe_tracks_are_independently_sampled(report_html: Path) -> None:
    """Neither track may be resampled onto the other.

    The nav filter logs at roughly 440 Hz and GNSS at 18. Interpolating one onto
    the other's timestamps would invent samples and smooth away precisely the
    disagreement this section exists to show, so the differing lengths are the
    property worth pinning.
    """
    _, spec = _globe_specs(report_html.read_text(encoding="utf-8"))[0]
    nav, gnss = spec["tracks"]
    assert len(nav["t"]) > len(gnss["t"]) * 5, (
        f"nav filter has {len(nav['t']):,} samples against GNSS's {len(gnss['t']):,} — "
        "too close for two sources an order of magnitude apart in rate; has one "
        "been resampled onto the other?"
    )
    # Each track must keep its own sample instants. A resample onto some third,
    # regular grid would preserve the length ratio above while still inventing
    # every sample, so check the intervals are actually irregular in the way real
    # logged data is.
    for t in (nav, gnss):
        gaps = {round(b - a, 3) for a, b in zip(t["t"], t["t"][1:])}
        assert len(gaps) > 3, (
            f"{t['key']} has only {len(gaps)} distinct sample intervals — it looks "
            "resampled onto a regular grid rather than logged"
        )


def test_cesium_inlined_once_and_patched(report_html: Path) -> None:
    """Cesium ships inline, and with the file:// worker fix actually applied.

    The patch is the difference between a working globe and a blank canvas that
    looks like it is still loading, and it fails silently: a Cesium upgrade that
    reshapes the worker bootstrap would sail through every other test here. This
    is the assertion that catches that.
    """
    from flight_report.cesium_bundle import PATCH_MARKER, VERSION_BANNER

    html = report_html.read_text(encoding="utf-8")
    assert html.count(VERSION_BANNER) == 1, "CesiumJS not inlined exactly once"
    assert PATCH_MARKER in html, "Cesium worker patch missing from the rendered report"
    assert 'importScripts("${UJ(CESIUM_WORKERS)}")' not in html, (
        "the unpatched Cesium worker bootstrap is still present — the globe will "
        "render blank when the report is opened from file://"
    )


def test_measured_events_beat_the_flags() -> None:
    """The card's timings come from the sensor record, not the declarations.

    Each flag latches only once its detector is confident, so it lands after the
    thing it names. Apogee has no single flag at all — five detectors vote — and
    reading the barometric vote as "apogee" is what made the summary card
    disagree with the flight computer's own record by 1.15 s.
    """
    from flight_report.events import measured
    from flight_report.flight import Flight

    flight = Flight.from_bin(SAMPLE_BIN)
    flight.load()
    ev = measured(flight)
    ns = flight.records["NonSensor"]
    t0 = flight.t0_us

    def flag(name: str) -> float:
        return next((r["time_us"] - t0) / 1e6 for r in ns if r.get(name))

    for key in ("launch", "burnout", "apogee", "ejection", "landed"):
        assert ev[key] is not None, f"{key} was not measured on the sample flight"

    # Measured events precede the declarations that chase them.
    assert ev["launch"] < flag("launch"), "measured launch is not before the launch flag"
    assert ev["burnout"] < flag("burnout"), "measured burnout is not before the burnout flag"
    assert flag("launch") - ev["launch"] < 1.0, "measured launch is implausibly early"

    # Apogee must not be any single detector's vote.
    for vote in ("alt_apogee", "vel_apogee", "gps_apogee", "pitch_apogee"):
        assert abs(ev["apogee"] - flag(vote)) > 1e-6, (
            f"apogee collapsed onto the {vote} detector's vote"
        )

    # Ordering, and the fact this flight deployed before it stopped climbing —
    # which is exactly why the barometric vote is not an apogee.
    assert ev["launch"] < ev["burnout"] < ev["ejection"] < ev["landed"]
    assert ev["ejection"] < ev["apogee"], (
        "the sample flight ejects ~1 s before apogee; if this flips, the ejection "
        "detector has latched onto something else"
    )


def test_apogee_is_the_gnss_crossing_only_where_the_barometer_agrees() -> None:
    """A GNSS zero-crossing far from the barometer's peak is not apogee.

    Apogee was the first point where the receiver's vertical velocity crossed zero
    after the climb, and nothing checked it against the altitude. A receiver that
    loses the flight crosses wherever it comes back. Monarch 2026-12-13 crossed at
    118.7 s, after a 101 s hole in its fixes, so the card read 116.97 s to apogee
    against a barometric top at 15.0 s. Goblin WM 2026-10-24 read 29.9 s and
    Rolly Polly III 2026-06-14 read 3.2 s.

    Here the sample flight's receiver is held climbing past its crossing. Held
    5 s, it crosses far from the barometer's peak, and the card and the Apogee
    Detection chart follow the barometer. Held 0.5 s, the two still agree and the
    GNSS is still the clock.
    With no GNSS at all, the barometer's peak is apogee, and not the pressure
    pulse of the charge that fired a second before it.
    """
    from flight_report import events
    from flight_report.flight import Flight
    from flight_report.modules import apogee as apogee_section
    from flight_report.summary import compute_summary

    whole = Flight.from_bin(SAMPLE_BIN)
    whole.load()
    ev = events.measured(whole)
    charges = events._charges(whole, ev["ejection"])
    baro = events._baro_peak(whole, ev["launch"], charges)
    assert charges == [ev["ejection"]] and baro is not None

    def held(seconds: float) -> Flight:
        """The sample flight with the receiver climbing at 2 m/s for `seconds`
        past the top."""
        flight = Flight.from_bin(SAMPLE_BIN)
        flight.load()
        for r in flight.records["GNSS"]:
            if 0.0 <= (r["time_us"] - flight.t0_us) / 1e6 - ev["apogee"] < seconds:
                r["vel_u"] = 2.0
        return flight

    # As flown, the two agree and the crossing is apogee.
    assert abs(ev["apogee"] - baro) <= events._APOGEE_AGREE_S
    assert ev["apogee"] != baro

    def crossing(flight: Flight) -> float:
        gnss = flight.records["GNSS"]
        return events.gnss_vertical_zero([(r["time_us"] - flight.t0_us) / 1e6 for r in gnss],
                                         [r["vel_u"] for r in gnss])

    late = held(5.0)
    assert crossing(late) - baro > events._APOGEE_AGREE_S, crossing(late)
    assert events.measured(late)["apogee"] == baro
    card = {c["label"]: c for c in compute_summary(late)}["Time to apogee"]
    assert abs(card["q"].value - (baro - ev["launch"])) < 1e-9, card["q"].value
    # So does the Apogee Detection section's "True Apogee" line, on its replay's
    # clock (the first IMU sample). It used to find its own GNSS crossing.
    vote = next(c for c in apogee_section.analyze(late).charts if c["id"] == "chart-apogee-vote")
    line = next(a["x"] for a in vote["layout"]["annotations"] if a["text"] == "True Apogee")
    replay_t0 = late.records["ISM6HG256"][0]["time_us"]
    assert abs(line - (baro + (late.t0_us - replay_t0) / 1e6)) < 1e-3, line

    near = held(0.5)
    assert crossing(near) - ev["apogee"] > 0.5, crossing(near)
    assert events.measured(near)["apogee"] == crossing(near) != baro

    blind = Flight.from_bin(SAMPLE_BIN)
    blind.load()
    blind.records["GNSS"] = []
    apogee = events.measured(blind)["apogee"]
    assert apogee == baro
    lo, hi = events.CHARGE_SKIP_S
    assert not ev["ejection"] + lo <= apogee <= ev["ejection"] + hi, (apogee, ev["ejection"])
    # The pulse is where the uncut barometer peaks: the cut is what moved it.
    assert ev["ejection"] + lo <= events._baro_peak(blind, ev["launch"]) <= ev["ejection"] + hi


def test_roll_control_marks_burnout_where_its_traces_have_it() -> None:
    """The four roll-control panels put the burnout line on their traces' axis.

    roll_series re-zeroes every trace to the first record with the launch flag
    set, the clock the flight computer runs its roll profile on. The markers were
    offset from measured first motion instead, 0.196 s earlier on the sample
    flight, so all four panels drew burnout at 1.548 s on an axis where the
    traces have it at 1.352 s.
    """
    import numpy as np

    from flight_report.charts import _EVENT_STYLE
    from flight_report.events import measured
    from flight_report.flight import Flight
    from flight_report.modules import roll

    flight = Flight.from_bin(SAMPLE_BIN)
    flight.load()
    t0 = flight.t0_us
    ev = measured(flight)
    flag = next((r["time_us"] - t0) / 1e6
                for r in flight.records["NonSensor"] if r.get("launch"))
    # The two origins are far enough apart that a line offset from the wrong
    # one cannot pass the 1 ms checks below.
    assert flag - ev["launch"] > 0.1

    panels = roll.analyze(flight).charts
    assert [p["id"] for p in panels] == [
        "chart-roll-angle", "chart-roll-error", "chart-roll-rate", "chart-roll-cmd"]

    # The traces' axis, rebuilt from the log: each gyro sample at its own time
    # since the flag.
    gyro = next(t for t in panels[2]["traces"] if t["name"] == "Gyro X")
    imu_t = np.array([(r["time_us"] - t0) / 1e6 for r in flight.records["ISM6HG256"]])
    assert np.isin(gyro["x"], np.round(imu_t - flag, 6)).all()

    burnout = ev["burnout"] - flag
    color = _EVENT_STYLE["burnout"][0]
    for p in panels:
        lines = [s["x0"] for s in p["layout"]["shapes"]
                 if s["type"] == "line" and s["xref"] == "x" and s["line"]["color"] == color]
        assert len(lines) == 1 and abs(lines[0] - burnout) < 1e-3, (p["id"], lines, burnout)
    label = next(a for a in panels[0]["layout"]["annotations"] if a["text"] == "Burnout")
    assert abs(label["x"] - burnout) < 1e-3, (label["x"], burnout)


# ---------------------------------------------------------------------------
# First motion inside a hole in the log
#
# GAP_BIN lost 743 ms of every flight-computer stream around launch: the IMU
# stops at 0.99 g and comes back at 5.2 g, and the first launch-flagged record
# is the first one after the hole. First motion used to be interpolated
# straight across it, to a time where the log holds no data.
# ---------------------------------------------------------------------------

GAP_BIN = REPO_ROOT / "examples" / "flights" / "flight_20260705_195028.bin"


def _ramp_flight(drop: tuple[float, float] = (0.0, 0.0)):
    """A 1 kHz pad-then-thrust trace with the samples inside `drop` removed.

    |a| sits at 1 g, then climbs 20 g/s from 1.000 s: it crosses 1.2 g at
    1.010 s and 2 g at 1.050 s, holds 6 g, and falls to 0.3 g at 2.000 s. All of
    it is along the body until then, and after it the 0.3 g is drag, so body X
    reads -0.3 g. The launch flag is set at 1.200 s. Returns (flight, t, g, ax)
    as events.py takes them.
    """
    from types import SimpleNamespace

    import numpy as np

    t = np.round(np.arange(3000) * 1e-3, 6)
    g = np.where(t < 1.0, 1.0, np.minimum(1.0 + 20.0 * (t - 1.0), 6.0))
    ax = np.where(t >= 2.0, -0.3, g)
    g = np.where(t >= 2.0, 0.3, g)
    keep = ~((t > drop[0]) & (t < drop[1]))
    ns = [{"time_us": int(round(s * 1e6)), "launch": s >= 1.2}
          for s in np.round(np.arange(0.0, 3.0, 0.002), 6)]
    flight = SimpleNamespace(records={"NonSensor": ns}, t0_us=0)
    return flight, t[keep], g[keep], ax[keep]


def test_first_motion_is_not_interpolated_across_a_hole() -> None:
    """The pad crossing is only interpolated across a step of 10 ms or less.

    10 ms is the card's resolution, so a step that wide cannot move a printed
    burn time by more than its last digit. One step wider and the crossing is
    wherever a straight line happens to cut 1.2 g, so there is no first motion.
    """
    from flight_report import events

    # 1.005 s -> 1.014 s: 9 ms across the crossing, still a measurement.
    flight, t, g, _ax = _ramp_flight((1.0055, 1.0135))
    assert abs(events.true_launch(flight, t, g) - 1.010) < 1e-3
    assert events._first_motion(flight, t, g)[1] is None

    # 1.005 s -> 1.016 s: 11 ms, a hole. Blank, and the hole is named.
    flight, t, g, _ax = _ramp_flight((1.0055, 1.0155))
    assert events.true_launch(flight, t, g) is None
    assert events._first_motion(flight, t, g)[1] == (1.005, 1.016)

    # A hole further up the climb, with the trace above the pad band on both
    # sides, does not touch the crossing.
    flight, t, g, _ax = _ramp_flight((1.02, 1.5))
    assert abs(events.true_launch(flight, t, g) - 1.010) < 1e-3


def test_burnout_does_not_need_first_motion() -> None:
    """The end of a burn is measured even when its start fell in a hole."""
    from flight_report import events

    flight, t, g, ax = _ramp_flight((1.0055, 1.0155))
    assert events.true_launch(flight, t, g) is None
    assert abs(events.true_burnout(flight, t, g, ax) - 2.0) < 2e-3


def test_a_launch_in_a_logging_gap_is_blank_and_says_where() -> None:
    """On the real log: no first motion, the hole named, the rest measured."""
    from flight_report.events import launch_gap, measured
    from flight_report.flight import Flight

    flight = Flight.from_bin(GAP_BIN)
    flight.load()
    ev = measured(flight)
    gap = launch_gap(flight)

    assert ev["launch"] is None, "first motion was interpolated across the gap again"
    assert gap is not None
    assert 0.74 < gap[1] - gap[0] < 0.75, gap
    # Burnout came 0.6 s after the log resumed, and the ejection and the apogee
    # after that: none of them needs first motion.
    assert gap[1] < ev["burnout"] < ev["ejection"] < ev["apogee"] < ev["landed"]
    assert 0.58 < ev["burnout"] - gap[1] < 0.63, ev["burnout"] - gap[1]

    # A clean log has no gap, and its first motion is unchanged.
    sample = Flight.from_bin(SAMPLE_BIN)
    sample.load()
    assert launch_gap(sample) is None
    assert abs(measured(sample)["launch"] - 0.3159) < 1e-3


def test_the_snapshot_times_a_launch_whose_flag_was_lost() -> None:
    """The hole swallowed the first flagged records too, so the flag is late.

    The Snapshot's stamp minus its flight_elapsed_ms is the flight computer's
    own launch time. On GAP_BIN it lands 0.47 s before the first flagged record,
    inside the hole; on a log that lost nothing the flag is used as it is.
    """
    from flight_report.events import _flag_time, declared_launch, launch_gap, markers
    from flight_report.flight import Flight

    flight = Flight.from_bin(GAP_BIN)
    flight.load()
    flag = _flag_time(flight.records, flight.t0_us, "launch")
    call = declared_launch(flight)
    gap = launch_gap(flight)
    assert 0.46 < flag - call < 0.48, flag - call
    assert gap[0] < call < gap[1]
    assert markers(flight)["launch"] == call, "the charts must hang off the call, not the late flag"

    sample = Flight.from_bin(SAMPLE_BIN)
    sample.load()
    assert declared_launch(sample) == _flag_time(sample.records, sample.t0_us, "launch")


def test_the_card_says_why_it_has_no_burn_time() -> None:
    """Three cells missing, one quiet line saying why, and no 146 G headline.

    The cells that count from first motion are left off. Coast still counts
    from burnout, which is measured. Max thrust acceleration is taken over the part of
    the burn the log kept, not over the whole flight: that would headline the
    ejection and the landing, 146 G on this log.
    """
    from flight_report.flight import Flight
    from flight_report.registry import LEVEL_FLIGHT
    from flight_report.render import render_report
    from flight_report.summary import card_note, compute_summary

    flight = Flight.from_bin(GAP_BIN)
    flight.load()
    cells = {c["label"]: c for c in compute_summary(flight)}
    for label in ("Burn time", "Time to apogee", "Flight time"):
        assert label not in cells, f"{label} was measured from a guess"
    assert "Coast time" in cells
    peak = cells["Max thrust acceleration"]
    assert 4.0 < peak["q"].value < 6.0, peak["q"].value
    assert "after the gap" in str(peak["hint"])

    note = card_note(flight)
    assert note.startswith("First motion fell in a 743 ms gap in the log"), note
    assert "burn time, time to apogee and flight time are not shown" in note
    assert note in render_report(flight, [], level=LEVEL_FLIGHT)

    sample = Flight.from_bin(SAMPLE_BIN)
    sample.load()
    assert card_note(sample) == ""
    assert "Burn time" in {c["label"] for c in compute_summary(sample)}


def test_sections_anchor_on_the_launch_call_when_first_motion_is_blank() -> None:
    """Motor refuses; stability and vibration anchor on the call, and say so.

    The motor numbers are integrals and extremes over a burn whose opening is
    not in the record, so the section refuses with the reason. The tilt needs
    only a pad reference and the boost, both of which the log kept. The
    vibration windows are named for what bounds them.
    """
    from flight_report.flight import Flight
    from flight_report.modules import stability, vibration

    result = _motor(GAP_BIN)
    assert result.error is None
    assert not result.metrics
    assert result.warnings and "743 ms gap in the log" in result.warnings[0]

    flight = Flight.from_bin(GAP_BIN)
    flight.load()
    tilt = stability.analyze(flight)
    assert tilt.error is None
    assert "Max tilt under thrust" in tilt.metrics, tilt.warnings

    names = {name: how for name, _lo, _hi, how in vibration.phases(flight, 0.0, 20.0)}
    assert names["Boost"] == "launch detection to thrust ending"
    assert names["Pad"] == "the 1.5 s before launch detection"


# ---------------------------------------------------------------------------
# Burnout is the sign of body X
#
# The accelerometer reads thrust minus drag. Along the long axis that turns
# negative when the motor stops out-pushing the air, which is the flight
# computer's own burnout test. The magnitude cannot see the sign: the old 1 g
# bar on |a| was late whenever drag stayed above 1 g after burnout, and early on
# every motor with a sustain or a long tail.
# ---------------------------------------------------------------------------


def test_burnout_is_the_sign_of_body_x_not_the_size_of_a() -> None:
    """Drag over 1 g does not hold the burn open, and a sustain does not end it.

    Both happened: 1.46 g of drag held |a| over the old bar for 1.30 s after
    the 2026-05-09 Goblin burned out, and a sustain near 1 g ended the
    2026-06-14 Rolly Polly III's burn 0.17 s before its motor stopped.
    """
    import numpy as np

    from flight_report import events

    flight, t, g, ax = _ramp_flight()
    after = t >= 2.0

    # 1.5 g of drag once the motor stops: |a| never falls below 1 g again.
    drag_g = np.where(after, 1.5, g)
    drag_ax = np.where(after, -1.5, ax)
    assert abs(events.true_burnout(flight, t, drag_g, drag_ax) - 2.0) < 2e-3

    # A 0.3 s sustain at 0.8 g net: |a| is under 1 g from 2.0 s, but the motor
    # out-pushes the air until 2.3 s.
    sustain = after & (t < 2.3)
    sus_g = np.where(sustain, 0.8, np.where(t >= 2.3, 0.3, g))
    sus_ax = np.where(sustain, 0.8, np.where(t >= 2.3, -0.3, ax))
    assert abs(events.true_burnout(flight, t, sus_g, sus_ax) - 2.3) < 2e-3


def test_the_burnout_flag_is_one_hold_after_measured_burnout() -> None:
    """Measured burnout starts the run of negative body X that the flag waits out.

    The flight computer's detector (BurnoutDetector.h) tests the same sign on
    the same channel, and since #197 (2026-05-23) latches only once the sign has
    held for 50 flight-loop ticks. Every log in the repo was flown since, so on
    each one the flag lands one hold after measured burnout: 51-54 ms.
    """
    from flight_report.events import _flag_time, measured
    from flight_report.flight import Flight

    examples = REPO_ROOT / "examples" / "flights"
    for path in (SAMPLE_BIN, examples / "flight_20260705_183745.bin",
                 examples / "flight_20260705_191300.bin", GAP_BIN, GOLDEN_BIN):
        flight = Flight.from_bin(path)
        flight.load()
        lag = _flag_time(flight.records, flight.t0_us, "burnout") - measured(flight)["burnout"]
        assert 0.045 < lag < 0.060, (path.name, lag)


# ---------------------------------------------------------------------------
# Burnout inside a hole in the log
#
# Measured burnout is interpolated between the last sample under thrust and the
# first one coasting, and across a hole that is only where a straight line
# happens to cut zero. 2026-03-14 224121 lost 990 ms with the motor still at
# 8 g, and the line put burnout 96 per cent of the way across. The bar is first
# motion's: 10 ms, the card's resolution.
# ---------------------------------------------------------------------------


def test_burnout_is_not_interpolated_across_a_hole() -> None:
    """The body-X crossing is only interpolated across a step of 10 ms or less.

    Only the step the crossing sits in is tested. A hole earlier in the burn,
    with body X positive on both sides, cannot end it; a hole inside the 50 ms
    hold, with body X negative on both sides, does not undo it.
    """
    from flight_report import events

    # Body X steps from 6 g to -0.3 g at 2.000 s. 1.995 s -> 2.004 s: 9 ms
    # across the crossing, still a measurement.
    flight, t, g, ax = _ramp_flight((1.9955, 2.0035))
    burnout, hole = events._burnout(flight, t, g, ax)
    assert hole is None
    assert 1.995 < burnout < 2.004, burnout

    # 1.995 s -> 2.006 s: 11 ms, a hole. Blank, and the hole is named.
    flight, t, g, ax = _ramp_flight((1.9955, 2.0055))
    assert events.true_burnout(flight, t, g, ax) is None
    assert events._burnout(flight, t, g, ax)[1] == (1.995, 2.006)

    # A hole in the burn, and a hole in the hold, leave the crossing alone.
    for drop in ((1.5, 1.9), (2.010, 2.100)):
        flight, t, g, ax = _ramp_flight(drop)
        assert abs(events.true_burnout(flight, t, g, ax) - 2.0) < 2e-3, drop


def _cut(flight, lo: float, hi: float) -> None:
    """Drop every record, in every stream, from `lo` to `hi` seconds since t0."""
    for name, recs in flight.records.items():
        if recs and "time_us" in recs[0]:
            flight.records[name] = [r for r in recs
                                    if not lo < (r["time_us"] - flight.t0_us) / 1e6 < hi]


def test_a_burnout_in_a_logging_gap_is_blank_and_says_where() -> None:
    """The sample flight, with a second cut out of every stream around burnout.

    No log small enough for the repo lost its burnout, so this cuts one the way
    2026-03-14 224121 lost it: every stream, from under thrust to coasting. Burn
    time and coast time go blank and the card says why. Max thrust acceleration keeps
    the burn before the hole, the motor section refuses, stability leaves out
    both figures taken at burnout, the vibration windows stop at the hole's
    edges, and the ejection is still found after it.
    """
    from flight_report.events import burnout_gap, launch_gap, measured
    from flight_report.flight import Flight
    from flight_report.modules import motor, stability, vibration
    from flight_report.registry import LEVEL_FLIGHT
    from flight_report.render import render_report
    from flight_report.summary import card_note, compute_summary

    whole = Flight.from_bin(SAMPLE_BIN)
    whole.load()
    before = measured(whole)
    peak_before = {c["label"]: c for c in compute_summary(whole)}["Max thrust acceleration"]

    flight = Flight.from_bin(SAMPLE_BIN)
    flight.load()
    _cut(flight, before["burnout"] - 0.5, before["burnout"] + 0.5)
    ev = measured(flight)
    hole = burnout_gap(flight)

    assert ev["burnout"] is None, "burnout was interpolated across the gap again"
    assert launch_gap(flight) is None
    assert hole is not None and hole[0] < before["burnout"] < hole[1], hole
    for key in ("launch", "apogee", "ejection", "landed"):
        assert ev[key] == before[key], key

    cells = {c["label"]: c for c in compute_summary(flight)}
    for label in ("Burn time", "Coast time"):
        assert label not in cells, f"{label} was measured from a guess"
    assert "Time to apogee" in cells and "Flight time" in cells
    # The sample flight holds its 9.0 G peak early in the burn, well before the hole.
    peak = cells["Max thrust acceleration"]
    assert peak["q"].value == peak_before["q"].value
    assert "under thrust, before the gap" in str(peak["hint"])

    note = card_note(flight)
    assert note == ("Burnout fell in a 1001 ms gap in the log (1.36–2.36 s), "
                    "so burn time and coast time are not shown."), note
    assert note in render_report(flight, [], level=LEVEL_FLIGHT)

    refused = motor.analyze(flight)
    assert refused.error is None and not refused.metrics
    assert refused.warnings and refused.warnings[0].startswith(
        "Burnout fell in a 1001 ms gap in the log"), refused.warnings

    tilt = stability.analyze(flight)
    assert tilt.error is None
    assert "Tilt at burnout" not in tilt.metrics and "Max tilt under thrust" not in tilt.metrics

    windows = {name: (lo, hi, how) for name, lo, hi, how in vibration.phases(flight, 0.0, 80.0)}
    assert windows["Boost"][1:] == (hole[0], "first motion to the gap in the log")
    assert windows["Coast"][0] == hole[1]
    assert windows["Coast"][2] == "the gap in the log to apogee"
    assert vibration.analyze(flight).error is None


# ---------------------------------------------------------------------------
# The ejection charge
#
# A motor ejection logs nothing, so the charge is found in the accelerometer as
# the first transient after the burn that clears both bars. It used to be the
# largest, and what follows a charge can hit harder than the charge did: a jolt
# half a second later, or the ground itself when the landed flag trails
# touchdown by 4-6 s. The largest was something other than the charge on nine
# flights of 24.
# ---------------------------------------------------------------------------


def test_the_ejection_is_the_first_transient_not_the_largest() -> None:
    """A harder jolt after the charge is not the charge, nor is a fast coast's drag.

    The 2026-08-29 54 mm Rolly Polly took 211 g half a second after a 43 g
    charge. The charge is dated at the peak of its own transient, not where it
    first cleared the bars. The window's first sample has no coast before it to
    be judged against, so the drag at the start of a fast coast is not taken
    for the charge.
    """
    from types import SimpleNamespace

    import numpy as np

    from flight_report import events

    no_pyro = SimpleNamespace(records={}, t0_us=0)
    # 1 kHz from burnout at 2.000 s: a 0.3 g coast, and a charge that climbs to
    # 30 g at 8.010 s and is back down by 8.020 s. It clears both bars at 8.002 s.
    t = np.round(2.0 + np.arange(18000) * 1e-3, 6)
    g = np.full(t.size, 0.3)
    charge = (t >= 8.0) & (t <= 8.02)
    g[charge] = 0.3 + 29.7 * (1.0 - np.abs(t[charge] - 8.01) / 0.01)
    assert abs(events.ejection(no_pyro, t, g, 2.0, None) - 8.010) < 1e-6

    # Half a second later, 100 g.
    jolt = g.copy()
    jolt[(t >= 8.5) & (t <= 8.505)] = 100.0
    assert abs(events.ejection(no_pyro, t, jolt, 2.0, None) - 8.010) < 1e-6

    # 7 g of drag at burnout, gone by 3.0 s. The window opens at 2.2 s, and its
    # first sample reads 5.7 g, over 8 times the whole window's 0.3 g median.
    drag = g.copy()
    early = t < 3.0
    drag[early] = 7.0 - 6.7 * (t[early] - 2.0)
    assert abs(events.ejection(no_pyro, t, drag, 2.0, None) - 8.010) < 1e-6

    # Nothing that clears both bars, no ejection.
    assert events.ejection(no_pyro, t, np.full(t.size, 0.3), 2.0, None) is None


def test_a_late_landed_flag_does_not_make_the_touchdown_the_ejection() -> None:
    """The sample flight with no landed flag, so the search runs to the end of the log.

    The flag closes the search a second before touchdown, but on five flights it
    came 4-6 s after touchdown, and the landing was taken for the charge:
    21.45 s against a charge at 6.90 s on 2026-03-14 F67. Here the log holds a
    77 G landing, twice the charge. The charge, the coast time counted to it and
    the tilt taken at it all stay where they were.
    """
    import numpy as np

    from flight_report import events
    from flight_report.flight import Flight
    from flight_report.modules import stability
    from flight_report.summary import compute_summary

    whole = Flight.from_bin(SAMPLE_BIN)
    whole.load()
    before = events.measured(whole)
    coast_before = {c["label"]: c for c in compute_summary(whole)}["Coast time"]
    tilt_before = stability.analyze(whole).metrics["Tilt at ejection"]

    flight = Flight.from_bin(SAMPLE_BIN)
    flight.load()
    for r in flight.records["NonSensor"]:
        r["alt_landed"] = False
    ev = events.measured(flight)
    assert ev["landed"] is None

    # The landing is inside the search now, and it is the harder hit.
    t, g, _ax = events._accel_series(flight)
    at_charge = float(g[np.argmin(np.abs(t - before["ejection"]))])
    assert float(np.max(g[t > before["ejection"] + 1.0])) > 1.5 * at_charge

    assert ev["ejection"] == before["ejection"], "the landing was taken for the charge"
    coast = {c["label"]: c for c in compute_summary(flight)}["Coast time"]
    assert coast["q"].value == coast_before["q"].value
    assert stability.analyze(flight).metrics["Tilt at ejection"].value == tilt_before.value


# ---------------------------------------------------------------------------
# Pyro channels and the ejection
#
# A pyro channel is not always the first deployment: on the 2026-08-29 V9
# nosecone the drogue went out on motor ejection and pyro 1 fired only the main.
# And a pyro's fired bit rises when its 200 ms firing pulse ends, not when the
# charge fires. The ejection is the earlier of the pyro and the accelerometer,
# with the pyro dated back to its fire. No log small enough for the repo fired a
# pyro, so these set the bits on the sample flight.
# ---------------------------------------------------------------------------


def _fire(flight, ch: int, bit_from: float) -> float:
    """Set pyro `ch`'s fired bit on every NonSensor record from `bit_from` s on.

    Returns where the bit rises in the log: the first record that carries it.
    """
    rise = None
    for r in flight.records["NonSensor"]:
        s = (r["time_us"] - flight.t0_us) / 1e6
        r[f"pyro{ch}_fired"] = s >= bit_from
        if rise is None and s >= bit_from:
            rise = s
    return rise


def test_a_pyro_that_fired_only_the_main_is_not_the_ejection() -> None:
    """A drogue on motor ejection, and a pyro on the main later.

    That was the 2026-08-29 V9 nosecone: the drogue at 14.56 s and pyro 1 on the
    main at 41.69 s. Taking the pyro whenever one had fired made the 36.75 s
    from burnout to the main the coast. Here the sample flight, which ejected on
    its motor, fires pyro 1 at 40 s on the way down. The ejection, the coast time
    counted to it and its hint, and the tilt taken at it stay with the charge.
    The deployment section still reports the fire, dated when it fired.
    """
    from flight_report import events
    from flight_report.flight import Flight
    from flight_report.modules import deployment, stability
    from flight_report.summary import compute_summary

    whole = Flight.from_bin(SAMPLE_BIN)
    whole.load()
    before = events.measured(whole)
    coast_before = {c["label"]: c for c in compute_summary(whole)}["Coast time"]
    tilt_before = stability.analyze(whole).metrics["Tilt at ejection"]

    flight = Flight.from_bin(SAMPLE_BIN)
    flight.load()
    rise = _fire(flight, 1, 40.0)

    ev = events.measured(flight)
    assert ev["ejection"] == before["ejection"], "the main was taken for the ejection"
    coast = {c["label"]: c for c in compute_summary(flight)}["Coast time"]
    assert coast["q"].value == coast_before["q"].value
    assert coast["hint"] == "burnout to ejection, found in the accelerometer"
    assert stability.analyze(flight).metrics["Tilt at ejection"].value == tilt_before.value
    assert events.ejection_channel(flight) is None

    assert events.pyro_fires(flight) == pytest.approx({1: rise - 0.2})
    assert deployment.analyze(flight).metrics["Pyro 1"].startswith(f"fired at {rise - 0.2:.2f} s")


def test_a_pyro_fired_charge_is_dated_when_it_fired_not_when_its_pulse_ended() -> None:
    """The fired bit rises as the 200 ms firing pulse ends, not as the charge fires.

    The flight computer sets it when the channel reaches Done. Here the sample
    flight's charge is fired by pyro 2 as the flight computer would log it: the
    fire pin 30 ms before the charge's peak, and the bit 200 ms after that. Pyro
    1 fires the main later. The ejection is pyro 2's fire: not its bit, 0.2 s
    late, and not the accelerometer's peak. The card names pyro 2, where it used
    to name the lowest-numbered channel that fired.
    """
    from flight_report import events
    from flight_report.flight import Flight
    from flight_report.modules import deployment
    from flight_report.summary import compute_summary

    whole = Flight.from_bin(SAMPLE_BIN)
    whole.load()
    peak = events.measured(whole)["ejection"]

    flight = Flight.from_bin(SAMPLE_BIN)
    flight.load()
    rise2 = _fire(flight, 2, peak - 0.030 + 0.2)
    rise1 = _fire(flight, 1, 40.0)

    ev = events.measured(flight)
    assert ev["ejection"] == pytest.approx(rise2 - 0.2)
    assert ev["ejection"] < peak < rise2
    assert events.ejection_channel(flight) == 2

    coast = {c["label"]: c for c in compute_summary(flight)}["Coast time"]
    assert coast["hint"] == "burnout to pyro 2 firing"
    assert coast["q"].value == pytest.approx(ev["ejection"] - ev["burnout"])

    metrics = deployment.analyze(flight).metrics
    assert metrics["Pyro 2"].startswith(f"fired at {rise2 - 0.2:.2f} s")
    assert metrics["Pyro 1"].startswith(f"fired at {rise1 - 0.2:.2f} s")


def test_apogee_turnover_stays_zoomed_in(report_html: Path) -> None:
    """Recovery events belong on their own chart, not on the turnover's axis.

    The turnover chart exists to separate four detector calls that land within a
    second or two of each other. Landing is tens of seconds later, so marking it
    there — which is how this was first written — compresses those calls into a
    sliver. The split is the point; this catches a merge that undoes it.
    """
    specs = dict(_chart_specs(report_html.read_text(encoding="utf-8")))
    vote, recovery = specs.get("chart-apogee-vote"), specs.get("chart-recovery")
    assert vote, "apogee turnover chart missing"
    assert recovery, "recovery chart missing"

    def labels(spec: dict) -> set[str]:
        return {a.get("text") for a in spec["layout"].get("annotations", [])}

    lo, hi = vote["layout"]["xaxis"]["range"]
    assert hi - lo < 20.0, f"turnover window is {hi - lo:.0f} s wide; it should be seconds"
    assert {"True Apogee", "Master Apogee"} <= labels(vote), (
        f"turnover chart lost its apogee marks: {sorted(labels(vote))}"
    )
    assert "Landed" not in labels(vote), "landing declaration stretched the turnover window"
    assert "Landed" in labels(recovery), (
        f"recovery chart is missing the landing declaration: {sorted(labels(recovery))}"
    )
    # It has to actually reach the landing it marks.
    r_lo, r_hi = recovery["layout"]["xaxis"]["range"]
    assert r_hi > hi, "recovery chart ends before the turnover chart does"


def test_baro_reject_note_names_the_spike_check() -> None:
    """The apogee chart's rejection note says which check dropped the samples.

    It once blamed the vehicle's speed ("too fast for pressure to be reliable"),
    which is the transonic lockout's job. The 65 mm roll-control flight of
    2026-10-24 peaked at 72 m/s and still lost 30 to 50% of its coast samples
    to the spike check's rate, which a 0.6 m step tripped at the 2 ms spacing;
    the check now also needs a 5 m step, and the note says so.
    """
    from flight_report.modules.apogee import _reject_note

    t_raw = [i * 0.002 for i in range(1000)]           # 2 s at 500 Hz
    note = _reject_note([0.1, 0.5, 0.9, 1.3], t_raw, 0.0, 1.0)
    assert "spike check dropped 4 of 501 (1%) barometer samples" in note, note
    assert "more than 5 m from the last sample it kept and faster than 300 m/s" in note, note
    assert "too fast" not in note
    assert "not the navigation filter's barometer gate" in note


def test_charts_keep_every_sample(report_html: Path) -> None:
    """No decimation in the file: the chart must carry the full logged series.

    The viewport renderer reduces what is *drawn*, never what is stored, so a
    zoom can always reach real samples. Guards against a well-meaning
    decimate-on-export creeping back in.
    """
    specs = dict(_chart_specs(report_html.read_text(encoding="utf-8")))
    alt = specs.get("chart-altitude")
    assert alt, "altitude chart missing"

    longest = max(len(t["x"]) for t in alt["traces"])
    assert longest > 20_000, (
        f"altitude chart's longest trace has only {longest:,} points — the full "
        "barometer series should be tens of thousands; has something decimated it?"
    )


def _dataset_spec(html: str) -> dict:
    """The Explore payload, decoding the gzip+base64 form it takes on a real flight."""
    import base64
    import gzip
    import json
    import re

    m = re.search(
        r'<script type="application/json" class="dataset-spec"([^>]*)>(.*?)</script>', html, re.S
    )
    assert m, "explore dataset missing"
    tag, body = m.groups()
    if 'data-encoding="gzip+base64"' in tag:
        raw = gzip.decompress(base64.b64decode(body.strip())).decode("utf-8")
    else:
        raw = body.replace("\\u003c", "<")
    return _unpack_steps(json.loads(raw))


def test_time_axis_resolves_every_imu_sample(report_html: Path) -> None:
    """Consecutive samples of one trace must land on distinct x values.

    The golden flight's IMU logs at 3.84 kHz under boost, 260 µs apart, and the
    charts used to round time to 1 ms — which put three or four consecutive
    samples on one x, so a zoomed-in acceleration chart showed columns of
    stacked dots instead of a trace. Time now ships at the log clock's own
    microsecond (charts.TIME_DECIMALS), on the charts and in the Explore
    dataset alike. Strict ordering is what is checked, not a duplicate count:
    the raw stamps are strictly increasing on every stream of this flight, so
    an equal pair of neighbours can only have come from rounding.
    """
    html = report_html.read_text(encoding="utf-8")
    specs = dict(_chart_specs(html))
    accel = specs.get("chart-accel-g")
    assert accel, "acceleration chart missing"
    for t in accel["traces"]:
        xs = t["x"]
        stacked = sum(1 for a, b in zip(xs, xs[1:]) if b <= a)
        assert stacked == 0, (
            f"{t['name']}: {stacked:,} of {len(xs):,} samples share an x with their "
            "predecessor — time is rounded coarser than the IMU's sample spacing"
        )

    imu_t = _dataset_spec(html)["streams"]["ISM6HG256"]["t"]
    stacked = sum(1 for a, b in zip(imu_t, imu_t[1:]) if b <= a)
    assert stacked == 0, (
        f"Explore dataset: {stacked:,} of {len(imu_t):,} IMU samples share a t with "
        "their predecessor"
    )


def test_step_encoded_time_axis_round_trips_exactly(report_html: Path) -> None:
    """The step encoding of x is a size trick, not a precision one.

    render._pack_axis ships each x axis as integer microsecond steps because
    they gzip to a fraction of what absolute six-decimal floats do. The claim
    that goes with it is exactness: what the reader's browser rebuilds must be
    the very doubles the builder rounded to, not something a summation drifted
    away from. Checked end to end — log to chart builder to serializer to
    gzip to decode to unpack — against the IMU clock of the golden flight.
    """
    import numpy as np

    from flight_report.charts import TIME_DECIMALS
    from flight_report.flight import Flight
    from plot_flight_data_mini import get_array

    flight = Flight.from_bin(GOLDEN_BIN)
    flight.load()
    imu = flight.records["ISM6HG256"]
    expected = np.round((get_array(imu, "time_us") - flight.t0_us) / 1e6, TIME_DECIMALS).tolist()

    specs = dict(_chart_specs(report_html.read_text(encoding="utf-8")))
    xs = specs["chart-accel-g"]["traces"][0]["x"]
    # The chart may open on a pre-launch window rather than the first record.
    start = expected.index(xs[0])
    assert xs == expected[start:start + len(xs)], (
        "unpacked x axis is not bit-identical to the rounded IMU clock"
    )


def test_charts_offer_dots_lines_or_both(report_html: Path) -> None:
    """Every sample chart carries the Dots / Lines / Both control, and its traces can take either.

    Dots is the default because a scatter shows where the samples fall and
    where they thin out; a reader tracing a waveform through a zoomed-in boost
    wants the line. The control itself is DOM wiring in the template and is
    not unit-tested here, so what is pinned is the contract it relies on: one
    control per non-3D chart, and both a `line` and a `marker` style on every
    marker trace, in the same color, so the switch never recolors a series.
    """
    html = report_html.read_text(encoding="utf-8")
    for chart_id, spec in _chart_specs(html):
        if spec.get("kind") in ("3d", "waterfall"):
            # A 3D path has no samples on a time axis; a C/N0 waterfall's marks
            # are lanes of epochs, never dots or a line.
            assert f'data-chart="{chart_id}"' not in html, f"{chart_id}: a {spec['kind']} chart got a draw-mode control"
            continue
        assert f'<div class="draw-mode" data-chart="{chart_id}"' in html, (
            f"{chart_id} has no Dots / Lines / Both control"
        )
        for t in spec["traces"]:
            if "markers" not in t.get("mode", "markers"):
                continue
            assert "line" in t and "marker" in t, f"{chart_id}/{t['name']} lacks a line or marker style"
            assert t["line"].get("color") == t["marker"].get("color"), (
                f"{chart_id}/{t['name']}: line and marker colors differ, so switching would recolor it"
            )


def _section(html: str, section_id: str) -> str:
    """The HTML of one report section, heading to the next heading."""
    start = html.index(f'<h2 id="{section_id}">')
    nxt = html.find("<h2 id=", start + 1)
    return html[start:nxt if nxt > 0 else None]


def test_settings_use_the_apps_words(report_html: Path) -> None:
    """Settings are read from the log's own frame and labeled as the app labels them.

    A flyer checking a number against what they typed into the app should find
    the same heading and the same words — "Pyro Channel 1", "Enabled", "Max
    Deflection" — not the firmware's field names. And the rows come from the
    FlightSettingsData frame in the binary, not the sidecar: the golden flight
    has no sidecar at all and still shows every group.
    """
    html = report_html.read_text(encoding="utf-8")
    settings = _section(html, "settings")
    for heading in ("IMU Mounting", "Servo Control", "PID Gains", "Servo",
                    "Control Mode", "Camera", "Pyro Channel 1", "Pyro Channel 4"):
        assert f"<h3>{heading}</h3>" in settings, f"settings section lacks the app's {heading!r} group"
    for label in ("Enable Servo Control", "Max Deflection", "Min Pulse",
                  "Camera Type", "Nose axis"):
        assert f"<td>{label}</td>" in settings, f"settings section lacks the app's {label!r} row"
    for raw in ("gyro_fs_dps", "max_cmd_deg", "trigger_mode", "pyro.ch1"):
        assert raw not in settings, f"firmware field name {raw!r} leaked into the settings section"

    system = _section(html, "system")
    for heading in ("Firmware", "IMU", "Sensor mounting"):
        assert f"<h3>{heading}</h3>" in system, f"system section lacks the {heading!r} group"
    assert "Gyroscope range" in system, "gyro full scale belongs in the system section"
    assert "Gyroscope range" not in settings, "gyro full scale is not something the flyer set"


def test_imu_rate_reads_in_the_apps_words() -> None:
    """#1485: the 8k rates read as the app's picker names them.

    "8k Dynamic" logs no sentinel of its own: the settings frame carries the
    dynamic flag and the boost rate at the snapshot, 7680 Hz, which is how it
    tells apart from 4k Dynamic.
    """
    from flight_report.modules import settings as report_settings

    def rate(hz: int, dynamic: bool) -> str:
        return report_settings._imu_rate({"ism6_update_rate_hz": hz, "imu_rate_dynamic": dynamic})

    assert rate(7680, True) == ("Dynamic — 8k (7680 Hz) through boost and coast, "
                                "1k (960 Hz) after deployment")
    assert rate(3840, True).startswith("Dynamic — 4k (3840 Hz)")
    assert rate(7680, False) == "8k (7680 Hz)"
    assert rate(960, False) == "1k (960 Hz)"


# ---------------------------------------------------------------------------
# Staging and air start
#
# Pyro trigger modes 2 (seconds after launch) and 3 (seconds after the first
# burnout) fire a motor igniter or a separation charge on the way up, never
# after apogee. The report used to take the first pyro fire as the ejection, and
# the first jolt after burnout as the charge, so a staged flight's separation or
# sustainer lighting would have been its ejection. No log small enough for the
# repo flew one, so these set a channel's mode in the sample flight's own
# settings frames, fire it, and draw the jolt or the burn into its IMU.
# ---------------------------------------------------------------------------


def _set_pyro(flight, ch: int, mode: int, value: float) -> None:
    """Enable pyro `ch` in every settings frame the log carries, at `mode` and `value`."""
    import struct

    frames = flight.config["flight_settings_frames"]
    at = 76 + (ch - 1) * 6
    for i, raw in enumerate(frames):
        frames[i] = raw[:at] + struct.pack("<BBf", 1, mode, value) + raw[at + 6:]


def _push(flight, lo: float, hi: float, x_g: float) -> None:
    """Body X reads `x_g` from `lo` to `hi` s, the other axes 0, on both parts."""
    g = 9.80665
    for r in flight.records["ISM6HG256"]:
        s = (r["time_us"] - flight.t0_us) / 1e6
        if lo <= s <= hi:
            r["low_acc_x"] = r["high_acc_x"] = x_g * g
            r["low_acc_y"] = r["high_acc_y"] = r["low_acc_z"] = r["high_acc_z"] = 0.0


def _staged(fire_after_burnout: float = 0.5):
    """The sample flight with pyro 3 set for staging and fired as set: its fired
    bit rises the 0.2 s pulse after the fire. Returns (flight, before, fired)."""
    from flight_report import events
    from flight_report.flight import Flight

    whole = Flight.from_bin(SAMPLE_BIN)
    whole.load()
    before = events.measured(whole)

    flight = Flight.from_bin(SAMPLE_BIN)
    flight.load()
    _set_pyro(flight, 3, 3, fire_after_burnout)
    fired = _fire(flight, 3, before["burnout"] + fire_after_burnout + 0.2) - 0.2
    return flight, before, fired


def test_a_separation_charge_is_not_the_ejection() -> None:
    """Pyro 3 set for staging separates the stages 0.5 s after burnout: a 25 g shock.

    The ejection stays with the sample flight's motor ejection, its coast time
    and hint with it. The card shows the staging fire where it fired, the
    deployment section says what it was set for, and nothing warns. The same fire
    on a channel set for recovery is still taken as the ejection: the mode is
    what makes the difference.
    """
    from flight_report import events
    from flight_report.flight import Flight
    from flight_report.modules import deployment
    from flight_report.summary import compute_summary

    flight, before, fired = _staged()
    _push(flight, fired + 0.010, fired + 0.020, -25.0)

    ev = events.measured(flight)
    assert ev["ejection"] == before["ejection"], "the separation was taken for the ejection"
    assert ev["burnout"] == before["burnout"]
    assert events.ejection_channel(flight) is None
    assert events.ascent_modes(flight) == {3: 3}
    (a,) = events.ascent_events(flight)
    assert a["kind"] == "staging" and a["fired"] == pytest.approx(fired)
    assert a["lit"] is None and a["out"] is None
    assert events.phase_at(flight, fired + 0.015) == "at staging"

    cells = {c["label"]: c for c in compute_summary(flight)}
    assert cells["Staging"]["q"].value == pytest.approx(fired - ev["launch"])
    assert cells["Staging"]["hint"] == "pyro 3 firing, set for 0.50 s after burnout · no thrust after it"
    assert cells["Coast time"]["q"].value == pytest.approx(before["ejection"] - before["burnout"])
    assert cells["Coast time"]["hint"] == "burnout to ejection, found in the accelerometer"
    assert cells["Burn time"]["hint"] == "first motion to thrust ending"

    result = deployment.analyze(flight)
    assert result.metrics["Pyro 3"] == f"fired at {fired:.2f} s (staging, set for 0.50 s after burnout)"
    assert not [w for w in result.warnings if "Pyro 3" in w]

    # The same fire and shock, on a channel set for recovery: the ejection.
    recovery = Flight.from_bin(SAMPLE_BIN)
    recovery.load()
    _fire(recovery, 3, before["burnout"] + 0.7)
    _push(recovery, fired + 0.010, fired + 0.020, -25.0)
    assert events.measured(recovery)["ejection"] == pytest.approx(fired)
    assert events.ejection_channel(recovery) == 3


def test_a_sustainer_lighting_is_not_the_ejection_and_the_coast_starts_at_its_burnout() -> None:
    """Pyro 3 lights a sustainer 0.5 s after burnout: a 12 g kick and 2 s at 3 g.

    The kick clears both of the charge search's bars, so the search starts
    once the sustainer has burned out. The ejection stays with the motor
    ejection; the coast is counted from the sustainer's burnout, and the card
    says so. The burn reads "under thrust" and its end "at burnout".
    """
    from flight_report import events
    from flight_report.summary import compute_summary

    flight, before, fired = _staged()
    lit, out = fired + 0.30, fired + 2.30
    _push(flight, lit, out, 3.0)
    _push(flight, lit, lit + 0.010, 12.0)

    ev = events.measured(flight)
    assert ev["ejection"] == before["ejection"], "the sustainer lighting was taken for the ejection"
    assert ev["burnout"] == before["burnout"], "the first motor's burnout is still the burnout"
    (a,) = events.ascent_events(flight)
    assert a["lit"] == pytest.approx(lit, abs=0.003)
    assert a["out"] == pytest.approx(out, abs=0.003)

    assert events.phase_at(flight, fired + 0.1) == "at staging"
    assert events.phase_at(flight, fired + 1.5) == "under thrust"
    assert events.phase_at(flight, a["out"] + 0.01) == "at burnout"
    assert events.phase_at(flight, a["out"] + 1.0) == "in coast"

    cells = {c["label"]: c for c in compute_summary(flight)}
    assert cells["Burn time"]["hint"] == "first motion to the first motor's burnout"
    assert cells["Staging"]["hint"] == (f"pyro 3 firing, set for 0.50 s after burnout · "
                                        f"thrust after it until {a['out'] - ev['launch']:.2f} s")
    assert cells["Coast time"]["q"].value == pytest.approx(before["ejection"] - a["out"])
    assert cells["Coast time"]["hint"] == "last burnout to ejection, found in the accelerometer"


def test_an_air_start_the_flight_computer_held_is_a_warning_not_a_time() -> None:
    """Pyro 4 set for an air start 1 s after launch, which never fired.

    The flight computer holds one when a lockout trips (tilt, height, climb,
    apogee, a resumed flight). With no trace record it names them all. No cell on the card, since it has no time; the
    deployment section says what it was set for and warns, naming the
    lockouts, as it warns for a deployment that did not fire.
    """
    from flight_report import events
    from flight_report.flight import Flight
    from flight_report.modules import deployment
    from flight_report.summary import compute_summary

    whole = Flight.from_bin(SAMPLE_BIN)
    whole.load()
    before = events.measured(whole)

    flight = Flight.from_bin(SAMPLE_BIN)
    flight.load()
    _set_pyro(flight, 4, 2, 1.0)

    assert events.measured(flight) == before
    (a,) = events.ascent_events(flight)
    assert a["kind"] == "air start" and a["fired"] is None
    assert not [c for c in compute_summary(flight) if c["label"].startswith("Air start")]

    result = deployment.analyze(flight)
    assert result.metrics["Pyro 4"] == ("enabled but did not fire "
                                        "(air start, set for 1.00 s after launch; NO continuity)")
    (warning,) = [w for w in result.warnings if w.startswith("Pyro 4")]
    # No trace record in this log, so it names every hold; the floors are the user's, so no number.
    assert "tilt limit" in warning and "min height or climb rate" in warning and "not connected" in warning


def test_flight_settings_frame_decodes_every_version() -> None:
    """The decoder reads what a frame's length covers and nothing more.

    Built from the struct layout by hand: a full v9 frame decodes every tail,
    and the same bytes cut at the v2 length decode the head and the mounting
    orientation and leave the later tails None rather than misreading them.
    """
    import struct

    from flight_report import flight_settings as fs

    flags = (1 << fs.F_SERVO_ENABLED) | (1 << fs.F_GAIN_SCHEDULE) | (1 << 5) \
        | (1 << fs.F_IMU_RATE_DYNAMIC)
    head = struct.pack("<IBBH6f2f3ffBHH4hhhhB",
                       123456, 9, flags, 500,
                       0.12, 0.01, 0.0, 10.0, -20.0, 20.0,
                       2.0, 60.0,
                       50.0, 25.0, 3.0,
                       0.0,
                       16, 256, 4000,
                       5, -5, 0, 0, 333, 1000, 2000,
                       2)
    pyro = struct.pack("<BBf", 1, 1, 228.6) + struct.pack("<BBf", 0, 0, 0.0) * 3
    sha = b"d7017c0".ljust(12, b"\0")
    profile = bytes([2, 0, 0, 0]) + struct.pack("<ffB", 1.0, 0.0, 0) \
        + struct.pack("<ffB", 3.0, 90.0, 0) + bytes(9 * 6)
    tails = struct.pack("<BBh4h", 4, 1, 0, 10000, 0, 0, 0) \
        + struct.pack("<2f", -30.0, 30.0) + struct.pack("<H", 3840) \
        + struct.pack("<2fB", 0.0, 0.0, 0) + struct.pack("<B", 5) + struct.pack("<H", 250) \
        + struct.pack("<B", 0x19)   # v9 (#413): provisioned V9
    frame = head + pyro + sha + profile + tails
    assert len(frame) == 223

    d = fs.decode(frame)
    assert d["version"] == 9 and d["servo_enabled"] and d["gain_schedule_enabled"]
    # Bit 5 (retired F_SOUNDS) is set above: an old log must still decode.
    assert d["imu_rate_dynamic"] and not d["flight_stabilization_enabled"]
    assert "sounds_enabled" not in d
    assert d["roll_delay_ms"] == 500 and abs(d["kp"] - 0.12) < 1e-6
    assert d["servo_bias_us"] == [5, -5, 0, 0] and d["servo_hz"] == 333
    assert d["camera_type"] == 2 and d["fw_git_sha"] == "d7017c0"
    assert d["pyro"][0] == {"enabled": True, "mode": 1, "value": struct.unpack("<f", struct.pack("<f", 228.6))[0]}
    assert d["num_waypoints"] == 2 and d["waypoints"][1]["angle_deg"] == 90.0
    assert fs.orientation_name(d["b2r_code"]) == "-X" and d["b2r_mode"] == 1
    assert d["fin_min_deg"] == -30.0 and d["fin_max_deg"] == 30.0
    assert d["ism6_update_rate_hz"] == 3840
    assert d["gnss_otp_state"] == 5 and fs.gnss_otp_name(5) == "BLOCKLISTED"
    assert d["roll_min_speed_mps"] == 25.0
    # #413: the log finally says which board produced it. Bit 7 clear = the
    # PROVISIONED revision from NVS, which is the one that is not circular.
    assert d["board_rev_code"] == 0x19 and fs.board_rev_name(0x19) == "V9"

    v2 = fs.decode(frame[:200])
    assert v2["b2r_code"] == 4 and v2["fin_min_deg"] is None
    assert v2["ism6_update_rate_hz"] is None and v2["roll_min_speed_mps"] is None
    assert v2["gnss_otp_state"] is None
    assert v2["board_rev_code"] is None

    # A v8 frame is one byte short and must leave the revision None, not read
    # the roll gate's high byte as a board.
    v8 = fs.decode(frame[:222])
    assert v8["roll_min_speed_mps"] == 25.0 and v8["board_rev_code"] is None

    # None and "unknown" are different answers: None is "this log predates the
    # field", unknown is "it carried one and named no board we recognise".
    assert fs.board_rev_name(None) is None
    assert fs.board_rev_name(0x00) == "unknown"
    assert fs.board_rev_name(0x99) == "V9 (asserted)"
    assert fs.board_rev_name(0x21) == "M1"


def test_report_has_no_module_errors(report_html: Path) -> None:
    """Every analysis module should run to completion (warnings OK, errors not)."""
    html = report_html.read_text(encoding="utf-8")
    # `class="err"` blocks only render when a module raised
    assert 'class="err"' not in html, (
        "One or more analysis modules raised an exception; "
        "open the report to inspect the traceback."
    )


# ---------------------------------------------------------------------------
# #752 — the channel catalog must describe exactly what the parser emits.
#
# Both directions are pinned, because both have already drifted in this tree:
# the parser grew POWER.cam_a/servo_a with no provenance row, and the table
# carried rows for sensor_health and its health_* splits — including the
# sentence "the parser also splits it into the health_* channels" — for two
# months in which the parser read straight past field 17 and emitted none of
# them. A picker built on either half of that lies to the reader.
# ---------------------------------------------------------------------------

# Documented channels that no fixture in the repo produces, and why that is
# correct rather than drift. Listed here so that adding a thirteenth is a
# deliberate edit and not something a future stream quietly slips in.
CATALOG_EMPTY_ON_EVERY_FIXTURE = {
    # The old-PCB magnetometer. Mutually exclusive with IIS2MDC, and every
    # flight in the repo is a new-PCB capture, so the stream parses to zero
    # records. The rows stay because a V7 log will produce them.
    "MMC5983MA.mag_x", "MMC5983MA.mag_y", "MMC5983MA.mag_z",
    # Flight stabilization telemetry: no real flight in the repo was flown guided.
    "FlightStabilization.accel_cmd_n", "FlightStabilization.accel_cmd_e", "FlightStabilization.lateral_offset",
    "FlightStabilization.los_angle", "FlightStabilization.closing_vel", "FlightStabilization.pitch_fin_cmd",
    "FlightStabilization.yaw_fin_cmd", "FlightStabilization.active", "FlightStabilization.burnout",
    # #1154 item 4: FC_STATUS_MSG (0x92) is newer than every fixture in the
    # repo, so no committed log carries one. The row stays because the next
    # flight recorded on current firmware will produce it.
    "FcStatus.fc_camera_engaged",
    # The mosaic-only image's raw vote guard bit rides the same frame.
    "FcStatus.fc_raw_votes_withheld",
    # #1409: the V10's hold-up cap voltage, FcStatusData v2 — the same frame.
    "FcStatus.scap_v",
    # #1800: the FC's own log losses, FcStatusData v3 — the same frame.
    "FcStatus.i2s_drops", "FcStatus.i2s_send_fails", "FcStatus.gnss_frame_drops", "FcStatus.raw_rec_drops",
    # The gnss-sdr-dev board's IMU aiding and, v4, why not — the same frame.
    "FcStatus.gnss_imu", "FcStatus.gnss_imu_why",
    # #1755: an AUTO mounting's pad confirmation — the same frame's flags.
    "FcStatus.mount",
    # v5: what the receiver tracks, fix or no fix — the same frame.
    "FcStatus.gnss_tracked", "FcStatus.gnss_cn0_max",
    # v6: the barometer's restarts -- the same frame.
    "FcStatus.baro_restarts", "FcStatus.baro_restarts_ok", "FcStatus.baro_chip_id",
    # v7: why the navigation filter started without GNSS -- the same frame.
    "FcStatus.no_gnss_why",
}


def _catalogs():
    """A catalog per fixture: the golden pre-48-byte log and a 2026-07-05 one."""
    from flight_report import catalog as cat_mod
    from flight_report.flight import Flight

    out = []
    for path in (GOLDEN_BIN, SAMPLE_BIN):
        if not path.exists():
            continue
        flight = Flight.from_bin(path)
        flight.load()
        out.append((path, cat_mod.build(flight)))
    if not out:
        pytest.skip("no flight fixtures available")
    return out


def test_every_parsed_channel_has_a_provenance_row() -> None:
    """A field the parser emits and the table has never heard of.

    This is the guard that would have caught POWER.cam_a and POWER.servo_a,
    which shipped with the v2 power frame in #850 and reached the catalog as
    two rows labelled by a `str.capitalize()` of their field name, with no unit
    and no note — in a table whose entire purpose is to say that one of them is
    amps while `current` beside it is milliamps.
    """
    missing: dict[str, list[str]] = {}
    for path, cat in _catalogs():
        undocumented = sorted(c.key for c in cat.channels if not c.documented)
        if undocumented:
            missing[path.name] = undocumented
    assert not missing, (
        "the parser emits channels with no PROVENANCE row: "
        f"{missing} — add a _P(...) entry in catalog.py describing each one"
    )


def test_provenance_rows_describe_channels_that_exist() -> None:
    """The other direction: a row for a channel nothing produces.

    An orphan row is worse than a missing one. A missing row costs a label; an
    orphan tells a reader a channel is available, with a unit and a caution and
    every appearance of authority, when selecting it yields an empty plot.
    """
    from flight_report import catalog as cat_mod

    produced: set[str] = set()
    for _path, cat in _catalogs():
        produced |= {c.key for c in cat.channels}

    orphans = set(cat_mod.PROVENANCE) - produced - CATALOG_EMPTY_ON_EVERY_FIXTURE
    assert not orphans, (
        f"PROVENANCE documents channels no fixture produces: {sorted(orphans)}. "
        "Either the parser stopped emitting them, or the row was written for a "
        "field that was never implemented — the sensor_health case. If the "
        "stream is legitimately absent from every fixture, add it to "
        "CATALOG_EMPTY_ON_EVERY_FIXTURE with the reason."
    )
    stale = CATALOG_EMPTY_ON_EVERY_FIXTURE & produced
    assert not stale, (
        f"these are no longer empty and should leave the allowlist: {sorted(stale)}"
    )


def test_catalog_units_are_real_conversion_keys() -> None:
    """Every unit in the table must be a units.CONVERSIONS row.

    `ChannelMeta.unit` is documented as a CONVERSIONS key, and `Quantity`
    raises KeyError on an unknown one precisely so a typo is loud. Seventeen
    rows had drifted off it — `deg` where the table says `°`, `m/s2` where it
    says `m/s²`, and a handful (`Pa`, `mA`, `bytes`, `µT`, `°C`) that were
    never added at all — so any picker rendering them would have thrown on the
    imperial toggle.
    """
    from flight_report import catalog as cat_mod, units

    bad = sorted({
        u for meta in cat_mod.PROVENANCE.values()
        for u in (meta.unit, meta.conv) if u and u not in units.CONVERSIONS
    })
    assert not bad, (
        f"provenance units that are not CONVERSIONS keys: {bad} — add them to "
        "units.CONVERSIONS (None if they read the same in both systems), or use "
        "the spelling already there"
    )


def test_sensor_health_decodes_and_stays_none_on_older_logs() -> None:
    """#303's scorecard: sixteen 2-bit verdicts that reached nothing for months.

    It is field index 17 of the 48/50/52-byte NonSensor formats and the unpack
    read 15, 16, 18 and 19 straight past it. The 2026-07-05 sample carries it;
    the golden 2026-06-15 flight predates the 48-byte format and must decode as
    None rather than 0, because SH_NA is a real verdict and a zero word would
    read as sixteen deliberate "not configured" entries.
    """
    import plot_flight_data_mini as parser

    records, _stats, _config = parser.parse_binary_file(str(SAMPLE_BIN))
    rows = records["NonSensor"]
    assert rows, "sample flight has no NonSensor records"
    assert all(r["sensor_health"] is not None for r in rows), (
        "the 2026-07-05 sample is a 48-byte-or-later log; every record should "
        "carry the scorecard word"
    )
    # Every documented subsystem is split out, and the split agrees with the word.
    for name, shift in parser.SH_FIELDS.items():
        assert all(r[name] == ((r["sensor_health"] >> shift) & 0x3) for r in rows), name

    # The evidence that made this worth decoding: the flight computer recorded
    # its own GNSS outage, and it is the outage behind #741's 81 m nav/GNSS
    # divergence. Nothing in the tree could read it.
    bad = [r for r in rows if r["health_gnss"] == parser.SH_BAD]
    assert bad, "expected a GNSS BAD window on the 2026-07-05 sample"
    span_s = (bad[-1]["time_us"] - bad[0]["time_us"]) / 1e6
    assert 1.0 < span_s < 4.0, f"GNSS BAD window was {span_s:.2f}s, expected ~2s"

    old, _stats, _config = parser.parse_binary_file(str(GOLDEN_BIN))
    old_rows = old["NonSensor"]
    assert old_rows, "golden flight has no NonSensor records"
    assert all(r["sensor_health"] is None for r in old_rows)
    for name in parser.SH_FIELDS:
        assert all(r[name] is None for r in old_rows), (
            f"{name} decoded as a value on a log that predates the field; "
            "0 would read as a deliberate 'not configured' verdict"
        )


def test_snapshot_frames_decode_and_retire_the_0xd2_row() -> None:
    """#752's largest block of unreachable data: SNAPSHOT_MSG 0xD2.

    774 frames on the sample and 615 on the golden flight had no parser branch,
    so the report's own message table showed the reader a row labelled `0xD2`
    with a frame count and no way to open it.

    Both integrity gates are exercised, not just the happy path: this is the
    frame the flight computer restores ITSELF from after an in-flight reboot,
    so a bad magic or a failed CRC is corruption rather than a data point.
    """
    import struct

    import plot_flight_data_mini as parser
    from flight_report import catalog as cat_mod
    from flight_report.flight import Flight

    records, stats, _config = parser.parse_binary_file(str(SAMPLE_BIN))
    snaps = records["Snapshot"]
    assert len(snaps) == stats["type_counts"]["Snapshot"] > 0
    assert "0xD2" not in stats["type_counts"], (
        "the raw hex row is what the reader used to see; a decoded frame type "
        "must be counted under its name"
    )

    # Refusals are counted per file, in stats — not in a module global that
    # would attribute one flight's corruption to the next flight in a directory
    # run. A clean fixture must report zero on every gate.
    assert stats["snapshot_rejects"] == {"magic": 0, "crc": 0, "len": 0}

    first = snaps[0]
    # Same micros() origin as every other flight-computer stream, which is what
    # lets a snapshot be overlaid on the sensor traces. The frame carries no
    # other absolute time — flight_elapsed_ms is relative to launch detect.
    ns_span = (records["NonSensor"][0]["time_us"], records["NonSensor"][-1]["time_us"])
    assert ns_span[0] <= first["time_us"] <= ns_span[1]

    # v3 on this flight: the sim_flight byte was padding then, and reporting it
    # as False would assert a fact the firmware's own restore path refuses to
    # conclude from a v3 frame.
    assert first["version"] == 3
    assert first["sim_flight"] is None
    assert first["b2r_code"] is not None, "b2r_* is carried from v3 on"

    # The 15-state covariance diagonal arrives named, in the EKF's own order.
    assert parser.SNAPSHOT_P_NAMES[:3] == ("p_pos_n", "p_pos_e", "p_pos_d")
    assert all(first[n] is not None and first[n] >= 0 for n in parser.SNAPSHOT_P_NAMES), (
        "a variance cannot be negative"
    )

    # A near-vertical rocket on the pad, with its datum where the flight was.
    assert 70.0 < first["ekf_pitch"] < 100.0
    assert 90_000.0 < first["ground_pressure_pa"] < 110_000.0
    assert abs(first["ref_lat"] - first["ekf_lat"]) < 0.01

    # Corruption is rejected, and counted rather than swallowed. Flip one byte
    # of a real frame and rebuild it: the magic still matches, the CRC does not.
    payload = struct.pack(parser.FMT_SNAPSHOT, *([0] * 64))
    payload = struct.pack("<I", parser.SNAPSHOT_MAGIC) + payload[4:]
    assert len(payload) == parser.SNAPSHOT_LEN
    import zlib
    good_crc = zlib.crc32(payload[:220]) & 0xFFFFFFFF
    assert good_crc != 0, "an all-zero body should not CRC to zero"

    flight = Flight.from_bin(SAMPLE_BIN)
    flight.load()
    unreadable = {u.name for u in cat_mod.unreadable_for(flight)}
    assert "0xD2" not in unreadable and "Snapshot" not in unreadable


# ---------------------------------------------------------------------------
# #750 — Motor Performance, back without its entry form.
#
# The section was removed in #751 because two required-looking inputs (liftoff
# mass, motor designation) stood between dropping a log and reading a report.
# The rows that need neither are the point of bringing it back, so what is
# pinned here is that none of them ask for anything.
# ---------------------------------------------------------------------------

# Ground truth for SAMPLE_BIN, given by the flyer 2026-08-10 and recorded in
# examples/flights/README.md: Rolly Polly 54 mm, liftoff mass 0.883 kg, G77.
# Neither number is in the log or the sidecar, which is the whole problem —
# they are here so the log-only figures can be checked against a known answer.
SAMPLE_MASS_KG = 0.883
SAMPLE_MOTOR = "G77"


def _motor(bin_path, metadata=None):
    from flight_report.flight import Flight
    from flight_report.modules import motor

    flight = Flight.from_bin(bin_path)
    flight.load()
    if metadata:
        flight.metadata = dict(metadata)
    return motor.analyze(flight)


def test_motor_section_measures_the_burn_with_no_input_at_all() -> None:
    """Every row that does not need a mass, from an empty metadata dict.

    This is the regression the removal was about: the section used to render a
    warning telling the reader to go back and fill in a form. Dropping a file
    has to be enough.
    """
    result = _motor(SAMPLE_BIN)
    assert result.error is None
    for row in ("Burn time", "Peak thrust acceleration", "Average acceleration",
                "Thrust-to-weight at peak", "Impulse per kg", "Speed at burnout"):
        assert row in result.metrics, f"{row} should not need an input"
    assert not result.warnings, f"a form-free run should warn about nothing: {result.warnings}"
    assert "typed in" in result.note

    # Thrust-to-weight needs no mass because the accelerometer already divided
    # by it — specific force over g IS the ratio. If this ever starts reading a
    # mass, that identity has been broken.
    tw = result.metrics["Thrust-to-weight at peak"]
    peak_g = result.metrics["Peak thrust acceleration"]
    assert abs(tw.value - peak_g.value) < 1e-9


def test_motor_impulse_is_per_kilogram_and_agrees_with_the_known_flight() -> None:
    """The measured burn, checked against a motor whose class we actually know.

    SAMPLE_BIN flew on a G77 at 0.883 kg. Nothing in the log says so, so this is
    a real check rather than a tautology: the impulse-per-kg figure has to put
    that mass in the G window, and multiplying it out has to land in G's
    80-160 N·s band.
    """
    result = _motor(SAMPLE_BIN)
    j_per_kg = result.metrics["Impulse per kg"].value
    assert 50.0 < j_per_kg < 200.0, j_per_kg

    # G is 80-160 N·s, and 0.883 kg is what it flew at.
    impulse = j_per_kg * SAMPLE_MASS_KG
    assert 80.0 < impulse <= 160.0, (
        f"{impulse:.0f} N·s puts a known G77 outside class G"
    )

    # And the row that hands the reader that conclusion without asking for the
    # mass must name G over a window containing it.
    windows = result.metrics["Class by liftoff mass"]
    g_window = [w for w in windows.split(" · ") if w.startswith("G ")]
    assert g_window, windows
    lo, hi = (float(x) for x in g_window[0].split()[1].replace("kg", "").split("-"))
    assert lo <= SAMPLE_MASS_KG <= hi, f"{SAMPLE_MASS_KG} kg not in the G window {lo}-{hi}"


def test_motor_uses_a_supplied_mass_without_ever_asking_for_one() -> None:
    """The seam kept alive by the removal: metadata still works if a caller has it.

    Flight.metadata and the worker's pass-through were deliberately left in
    place when the form went. A caller that already knows the mass gets the
    newton-second rows; nothing in the shipped UI sends it, and the module does
    not prompt.
    """
    result = _motor(SAMPLE_BIN, {"mass_kg": SAMPLE_MASS_KG, "motor": SAMPLE_MOTOR})
    assert result.metrics["Measured class"] == "G", "a G77 should measure as class G"
    assert result.metrics["Motor"] == SAMPLE_MOTOR
    assert not result.warnings, "the declared and measured class agree; nothing to say"

    # Average thrust is the number in the designation: a G77 averages 77 N. The
    # measurement is net of drag, so it must come in under that — but not wildly.
    thrust = result.metrics["Average thrust"].value
    assert 0.6 * 77.0 < thrust < 77.0, (
        f"{thrust:.0f} N against a nominal 77 N — either the integral is wrong or "
        "the drag deduction is not what the section claims"
    )

    # A mass outside 0.01-500 kg is a typo, not a vehicle, and must not reach
    # the arithmetic.
    for typo in (0.0, -1.0, 5000.0, "heavy", None):
        degraded = _motor(SAMPLE_BIN, {"mass_kg": typo})
        assert "Measured impulse" not in degraded.metrics, typo
        assert "Impulse per kg" in degraded.metrics, "the log-only rows still stand"


def test_motor_flags_a_motor_that_does_not_match_the_burn() -> None:
    """The cross-check that made the section worth having."""
    result = _motor(SAMPLE_BIN, {"mass_kg": SAMPLE_MASS_KG, "motor": "J500"})
    assert result.warnings, "a two-class gap should be called out"
    assert "J500" in result.warnings[0] and "class G" in result.warnings[0]


def test_motor_degrades_rather_than_crashes_without_a_measurable_burn() -> None:
    """GOLDEN_BIN opens at 8.1 g, already under thrust — there is no liftoff.

    The section must say so and return cleanly. A module that raises here would
    take its section down in every report generated from a partial capture.
    """
    result = _motor(GOLDEN_BIN)
    assert result.error is None
    assert not result.metrics
    assert result.warnings and "burn window" in result.warnings[0]


def test_globe_reads_the_logged_origin_before_rebuilding_it() -> None:
    """#1419: the firmware writes its frozen ENU reference into every in-flight
    Snapshot (ref_lat / ref_lon / ref_alt_m). Rebuilding it from the pad fixes
    instead cost 1-7 m on logs with pad time and 38.8 m on a log that started
    at launch (Eagle Claw 2026-08-29), read as a bodily shift of the whole nav
    track. The logged value is what every e/n/u sample is relative to, so it
    wins whenever it exists; the null-island snapshot a receiver writes before
    its first fix is not a reference."""
    from flight_report.modules import globe

    snaps = {"Snapshot": [
        {"ref_lat": 0.0, "ref_lon": 0.0, "ref_alt_m": 0.0, "ref_datum_converged": False},
        {"ref_lat": 39.4680331, "ref_lon": -75.2929036, "ref_alt_m": 33.4, "ref_datum_converged": True},
        {"ref_lat": 39.5, "ref_lon": -75.3, "ref_alt_m": 40.0, "ref_datum_converged": True},
    ]}
    logged, note = globe._logged_reference(snaps)
    assert logged == (39.4680331, -75.2929036, 33.4, True), "the first real reference, not the null-island one"
    assert note is None

    # The plausibility gate: the logged origin is the mean of the very fixes
    # the GNSS track starts from, so it must sit within metres of their pad
    # mean. 38.8 m away (Eagle Claw's reconstruction error) passes; the golden
    # fixture's real-pad snapshots beside fixes frozen at (38, -122) do not.
    near = (39.4683812, -75.2928964, 26.4)
    assert globe._logged_reference(snaps, near)[0] == logged
    far = (38.0, -122.0, 4.5)
    rejected, why = globe._logged_reference(snaps, far)
    assert rejected is None and "refused" in why and "km" in why

    assert globe._logged_reference({"Snapshot": []})[0] is None
    assert globe._logged_reference({})[0] is None
    assert globe._logged_reference({"Snapshot": [{"ref_lat": float("nan"), "ref_lon": 1.0, "ref_alt_m": 2.0}]})[0] is None
    # A pre-#834 snapshot with no convergence flag still yields the origin.
    assert globe._logged_reference({"Snapshot": [{"ref_lat": 40.1, "ref_lon": -105.2, "ref_alt_m": 1500.0}]})[0] == (40.1, -105.2, 1500.0, None)



def test_log_facts_read_the_flight_log_columns_from_the_log() -> None:
    """The web tool's flight log fills these from the log, not from the flyer.

    The sample flight predates the board-revision byte (settings frame v3), so
    the board stays None — "not recorded", which is the truth — while the
    firmware, the GNSS liftoff time and the pad still come through. The pad is
    CENJARS, and the numbers are the summary card's own.
    """
    import json

    from flight_report.flight import Flight
    from flight_report.log_entry import log_facts

    if not SAMPLE_BIN.exists():
        pytest.skip(f"Sample flight missing: {SAMPLE_BIN}")
    facts = log_facts(Flight.from_bin(SAMPLE_BIN))
    json.dumps(facts)  # handed to JavaScript as JSON, so it must be plain JSON

    assert facts["file"] == SAMPLE_BIN.name
    assert facts["date_source"] == "gnss"
    # Liftoff by the receiver's clock, which is not the file name's 17:45:32:
    # the entry's date is when the rocket flew, from the clock that knows.
    assert facts["date_utc"] == "2026-07-05T17:44:15Z"
    assert abs(facts["pad"]["lat"] - 40.16307) < 1e-4
    assert abs(facts["pad"]["lon"] - -74.08066) < 1e-4
    assert facts["firmware"] == "0c8c132" and facts["firmware_dirty"] is False
    assert facts["settings_version"] == 3
    assert facts["board"] is None and facts["board_asserted"] is None
    # 357.1 m was the barometer's single highest sample; the card's 0.1 s
    # running median (#2066) trims that sample's noise.
    assert facts["apogee_m"] == pytest.approx(356.3, abs=0.5)
    assert facts["max_speed_mps"] == pytest.approx(97.9, abs=0.5)
    assert facts["flight_time_s"] == pytest.approx(75.2, abs=0.2)


def _card(flight, label: str):
    from flight_report.summary import compute_summary
    cell = next(c for c in compute_summary(flight) if c["label"] == label)
    return cell["q"].value, str(cell["hint"])


def test_apogee_card_leaves_out_a_deployment_charges_pulse() -> None:
    """#2066: a charge's pressure pulse read as altitude, and the card took it.

    Monarch 2026-12-13 showed 1340 m for a ~1130 m flight. Here the sample
    flight gets the same kind of pulse, 0.4 s of 150 m just after its charge,
    and the card must not move.
    """
    import numpy as np

    from flight_report.events import deployment_charges
    from flight_report.flight import Flight
    from flight_report.summary import _baro_agl

    if not SAMPLE_BIN.exists():
        pytest.skip(f"Sample flight missing: {SAMPLE_BIN}")
    flight = Flight.from_bin(SAMPLE_BIN)
    flight.load()
    before, hint = _card(flight, "Apogee")
    assert "pulse" not in hint, "the sample's own barometer carries no pulse worth a note"
    charges = deployment_charges(flight)
    assert charges, "the sample flight deployed; its charge time is needed"

    t0 = flight.t0_us
    for r in flight.records["BMP585"]:
        if charges[0] + 0.05 < (r["time_us"] - t0) / 1e6 < charges[0] + 0.45:
            r["pressure_pa"] -= 1800.0          # ~150 m higher, to the sensor
    assert float(np.max(_baro_agl(flight.records))) > before + 100.0, "the pulse did not land"

    after, hint = _card(flight, "Apogee")
    assert after == pytest.approx(before, abs=0.5)
    assert "less the charge's pulse" in hint


def test_max_speed_card_is_the_ascents_not_the_unaided_filters() -> None:
    """#2066: the filter's velocity, unaided under canopy, wandered to 1509 m/s
    on Monarch and 2571 m/s on Goblin; the card took it. The top speed is in the
    ascent, so that is where the card looks."""
    from flight_report.events import deployment_charges
    from flight_report.flight import Flight

    if not SAMPLE_BIN.exists():
        pytest.skip(f"Sample flight missing: {SAMPLE_BIN}")
    flight = Flight.from_bin(SAMPLE_BIN)
    flight.load()
    charge = deployment_charges(flight)[0]
    t0 = flight.t0_us
    for r in flight.records["NonSensor"]:
        if (r["time_us"] - t0) / 1e6 > charge + 5.0:
            r["u_vel"] = -1500.0
    speed, hint = _card(flight, "Max speed")
    assert speed == pytest.approx(97.9, abs=0.5)
    assert hint == "EKF, liftoff to deployment"


def test_explore_survives_fields_that_are_not_one_number() -> None:
    """Every log from the 10/24 firmware took the time panel down.

    Newer streams carry named states as text (Snapshot.gnss_admission,
    PadCalStatus.cal_state) and whole tables per row (GNSS_SAT.sats is a list
    of satellites, PadContext a calibration matrix, GNSS_RTCM raw bytes). The
    section put every value through float(), and the first list ended it with
    "float() argument must be a string or a real number, not 'list'". The
    golden and sample flights predate those streams, so nothing caught it.
    """
    from types import SimpleNamespace

    from flight_report.modules.explore import analyze_time

    def rows(n, **fields):
        return [{"time_us": 1000 * i, **{k: v(i) for k, v in fields.items()}} for i in range(n)]

    flight = SimpleNamespace(t0_us=0, stats={}, records={
        "Snapshot": rows(4, gnss_admission=lambda i: "held_out" if i < 2 else "admitted_baro_agreed",
                         flight_elapsed_ms=lambda i: 100 * i),
        "GNSS_SAT": rows(3, sats=lambda i: [{"sv_id": 1, "cno_dbhz": 30 + i}], num=lambda i: 9),
        "PadContext": rows(2, kind=lambda i: ("cal", "acc")[i], matrix=lambda i: (1.0, 0.0, 0.0)),
        "GNSS_RTCM": rows(2, data=lambda i: b"\xd3\x00"),
    })
    result = analyze_time(flight)
    assert result.error is None, result.error
    channels = result.datasets[0]["channels"]

    # Named states plot as steps, with their names beside them.
    adm = channels["Snapshot.gnss_admission"]
    assert adm["kind"] == "enum" and adm["runs"] == [[0, 0], [2, 1]]
    assert adm["caution"].endswith("Plotted as numbers: 0 = held_out, 1 = admitted_baro_agreed.")
    assert channels["PadContext.kind"]["runs"] == [[0, 0], [1, 1]]
    # Plain numbers are untouched beside them.
    assert channels["Snapshot.flight_elapsed_ms"]["y"] == [0, 100, 200, 300]
    assert channels["GNSS_SAT.num"]["const"] == 9

    # Tables are left out of the picker, and the section names them.
    for key in ("GNSS_SAT.sats", "PadContext.matrix", "GNSS_RTCM.data"):
        assert key not in channels
        assert key in result.metrics["Not plottable"]
    assert "skipped" not in result.datasets[0], "bookkeeping must not ship in the payload"


def test_thrust_acceleration_is_what_the_motor_held_not_a_spike() -> None:
    """A 2 ms ring at liftoff is not the motor.

    The 10/24 Piercer Mini's card read 283 G "under thrust" for a motor that
    held 10.5: one sample of a liftoff transient that swung +275, -93, +22 G
    inside 2 ms. The held peak has to ignore any spike shorter than
    THRUST_HOLD_S however tall, and keep any plateau longer than it.
    """
    import numpy as np

    from flight_report.imu import THRUST_HOLD_S, accel_body, sustained_peak

    t = np.arange(0.0, 1.5, 1 / 7300)                 # the Piercer's IMU rate
    x = np.full(t.size, 8.0)
    ring = (t > 0.014) & (t < 0.016)
    x[ring] = np.where(np.arange(ring.sum()) % 2, -93.0, 275.0)
    level, _at = sustained_peak(t, x)
    assert level == 8.0, level

    plateau = (t > 0.30) & (t < 0.30 + 1.5 * THRUST_HOLD_S)  # an ignition spike, briefly
    x[plateau] = 12.0
    level, at = sustained_peak(t, x)
    assert level == 12.0 and 0.30 < at < 0.30 + 1.5 * THRUST_HOLD_S, (level, at)

    # The flight loop's own pick, sample by sample: one railed sample moves
    # that sample to the high-G part and leaves the rest on the low-G one.
    rows = [{"low_acc_x": 9.0, "low_acc_y": 0.0, "low_acc_z": 0.0,
             "high_acc_x": 9.5, "high_acc_y": 0.0, "high_acc_z": 0.0,
             "low_g_near_rail": i == 2} for i in range(5)]
    rows[2].update(low_acc_x=156.0, high_acc_x=250.0)
    acc, railed, which = accel_body({"ISM6HG256": rows})
    assert list(acc[0]) == [9.0, 9.0, 250.0, 9.0, 9.0]
    assert list(railed) == [False, False, True, False, False]
    assert which == "low-G accelerometer, high-G where it railed"


def test_the_card_separates_the_motor_from_the_hardest_knock() -> None:
    """Max thrust acceleration is the motor's; Peak shock is the knock, and when.

    The sample flight flew a G77: it held 9.0 G, and took its hardest knock,
    68 G on the high-G part, at touchdown. The shock has to be held on two
    samples in a row, so one corrupt sample cannot set it, while a real knock
    rings for several.
    """
    from flight_report.flight import Flight
    from flight_report.summary import compute_summary, peak_shock

    flight = Flight.from_bin(SAMPLE_BIN)
    flight.load()
    cells = {c["label"]: c for c in compute_summary(flight)}
    assert "Max acceleration" not in cells, "the old one-sample cell is back"
    thrust = cells["Max thrust acceleration"]
    assert 8.5 < thrust["q"].value < 9.5, thrust["q"].value
    assert "held 10 ms or more" in str(thrust["hint"])
    shock = cells["Peak shock"]
    assert 60 < shock["q"].value < 75, shock["q"].value
    assert str(shock["hint"]).startswith("at touchdown, 75.5 s"), shock["hint"]
    assert "high-G accelerometer" in str(shock["hint"])

    # One corrupt sample under the chute changes nothing; the same reading on
    # two samples in a row is a knock, and is named for when it came. 40 s is
    # long after the ejection the events module finds, so it moves no event.
    def spiked(n):
        f = Flight.from_bin(SAMPLE_BIN)
        f.load()
        imu = f.records["ISM6HG256"]
        i = next(k for k, r in enumerate(imu) if (r["time_us"] - f.t0_us) / 1e6 > 40.0)
        for r in imu[i:i + n]:   # records are m/s²: 300 G on the high-G part, the low-G one railed
            r.update(high_acc_x=300 * 9.80665, low_acc_x=156 * 9.80665, low_g_near_rail=True)
        return peak_shock(f)

    assert spiked(1)["g"] == shock["q"].value
    two = spiked(2)
    assert abs(two["g"] - 300.0) < 1.0 and two["phase"] == "on descent", two


# ---------------------------------------------------------------------------
# GNSS Signal: every satellite's C/N0 as a waterfall, from whatever detailed
# GNSS data the log carries. No committed fixture has any (they predate the
# raw-GNSS logging), so the frames are built here.
# ---------------------------------------------------------------------------

def _rtcm3(bits: str) -> bytes:
    """A bit string as one RTCM3 frame: padded to whole bytes, length and CRC-24Q."""
    import extract_gnss_rtcm as xr

    bits += "0" * (-len(bits) % 8)
    body = int(bits, 2).to_bytes(len(bits) // 8, "big")
    head = bytes([0xD3, len(body) >> 8, len(body) & 0xFF])
    crc = xr.crc24q(head + body)
    return head + body + crc.to_bytes(3, "big")


def _msm(msg: int, epoch: int, sats: list[int], sigs: list[int], cn0: list[float]) -> bytes:
    """An MSM4-7 frame, every cell present, its C/N0 as given (cell order:
    satellite by satellite, each one's signals in order) and every other field 0."""
    kind = msg % 10
    sat_bits, ahead, width, after = {4: (18, 42, 6, 0), 5: (36, 42, 6, 15),
                                     6: (18, 55, 10, 0), 7: (36, 55, 10, 15)}[kind]
    scale = 16 if kind in (6, 7) else 1

    def f(v: int, w: int) -> str:
        return format(v, f"0{w}b")

    sat_mask = sum(1 << (64 - s) for s in sats)
    sig_mask = sum(1 << (32 - g) for g in sigs)
    nc = len(sats) * len(sigs)
    assert len(cn0) == nc
    bits = (f(msg, 12) + f(0, 12) + f(epoch, 30) + "0" * 19 + f(sat_mask, 64) + f(sig_mask, 32)
            + "1" * nc + "0" * (len(sats) * sat_bits + nc * ahead)
            + "".join(f(round(c * scale), width) for c in cn0) + "0" * (nc * after))
    return _rtcm3(bits)


def test_msm_cn0_reads_every_msm_kind_and_agrees_with_the_msm7_reader() -> None:
    """MSM4-7 carry C/N0 in two widths (6 bits whole dB-Hz, 10 bits in 1/16) at
    different offsets; the waterfall reads all four, and on MSM7 it must read
    what extract_gnss_rtcm, the reader the flight studies used, reads."""
    import extract_gnss_rtcm as xr
    from flight_report import gnss_cn0

    frame = _msm(1077, 123_456_000, [4, 26], [2], [41.0625, 23.5])
    sys_, tow, cells = gnss_cn0.msm_cn0(frame)
    assert (sys_, tow) == ("G", 123_456_000)
    assert cells == [(4, 2, 41.0625), (26, 2, 23.5)]
    assert [c["cn0_dbhz"] for c in xr.decode_msm7(frame)[2]] == [41.0625, 23.5]

    for msg in (1094, 1095, 1096, 1097):              # Galileo E1 C and E5a I, each kind
        _s, _t, cells = gnss_cn0.msm_cn0(_msm(msg, 5000, [7], [2, 22], [44.0, 38.0]))
        assert cells == [(7, 2, 44.0), (7, 22, 38.0)], msg

    assert gnss_cn0.msm_cn0(_rtcm3(format(1019, "012b") + "0" * 480)) is None   # an ephemeris


def test_msm_epochs_land_on_gps_time() -> None:
    """BeiDou runs 14 s behind GPS time; GLONASS stamps day of week and Moscow
    time of day. Both have to land on the GPS epoch their frames came with, or
    one epoch splits into three columns."""
    from flight_report import gnss_cn0

    _s, tow, _c = gnss_cn0.msm_cn0(_msm(1127, 604_790_000, [22], [31], [40.0]))
    assert tow == 4_000, "BeiDou's last 10 s of the week roll into the next GPS week"
    moscow = 3 * 3_600_000 + 5_000                    # 03:00:05 Moscow is 00:00:05 UTC
    _s, tow, _c = gnss_cn0.msm_cn0(_msm(1087, (2 << 27) | moscow, [5], [2], [40.0]))
    assert tow == 2 * 86_400_000 + 5_000 + gnss_cn0.GPS_UTC_LEAP_S * 1000
    _s, tow, _c = gnss_cn0.msm_cn0(_msm(1087, (7 << 27) | moscow, [5], [2], [40.0]))
    assert tow is None, "day of week 7 is 'unknown', not a seventh day"


def _gnss_flight(with_gnss: bool = True):
    """A 3 s log at 10 epochs a second: G04 and G09 on L1 C/A and C22 on B1C, G09
    lost for epochs 10-19, the launch flag at 1.5 s. Records as the parser leaves
    them; no clock line, so the epochs take their arrival times."""
    from types import SimpleNamespace

    rtcm = []
    for k in range(30):
        tow = 400_000_000 + 100 * k
        t_us = 1_000_000 + 100_000 * k + 7_000        # each epoch arrives 7 ms late
        sats = [4] if 10 <= k < 20 else [4, 9]
        rtcm.append({"time_us": t_us, "part": 0, "parts": 1,
                     "data": _msm(1077, tow, sats, [2], [40.0 + k / 16] + ([29.0] * (len(sats) - 1)))})
        rtcm.append({"time_us": t_us + 300, "part": 0, "parts": 1,
                     "data": _msm(1127, tow - 14_000, [22], [31], [36.5])})
    ns = [{"time_us": int(1_000_000 + s * 1e6), "launch": s >= 1.5} for s in [i * 0.01 for i in range(300)]]
    recs = {"NonSensor": ns}
    if with_gnss:
        recs["GNSS_RTCM"] = rtcm
    return SimpleNamespace(records=recs, t0_us=1_000_000)


def test_gnss_signal_draws_a_waterfall_from_the_receivers_own_epochs() -> None:
    """One lane a satellite, one column an epoch, blanks where it was not sent."""
    import numpy as np

    from flight_report.charts import CN0_NONE, CN0_SCALE
    from flight_report.modules import gnss_signal

    result = gnss_signal.analyze(_gnss_flight())
    assert result.error is None
    whole = result.charts[0]
    assert whole["kind"] == "waterfall" and whole["id"] == "chart-cn0-waterfall"
    assert [ln["label"].split()[0] for ln in whole["lanes"]] == ["G04", "G09", "C22"]
    assert whole["layout"]["shapes"][0]["y0"] == 1.5, "no line between GPS and BeiDou"
    t = np.array(whole["t"])
    assert t.size == 30 and np.allclose(np.diff(t), 0.1)
    assert abs(t[0] - 0.007) < 1e-6, "an epoch goes at the typical arrival without a clock line"
    g04, g09, c22 = (np.array(ln["q"]) for ln in whole["lanes"])
    assert list(g04[:3]) == [640, 641, 642], "C/N0 in 1/16 dB-Hz, exactly as sent"
    assert (g09[10:20] == CN0_NONE).all() and (g09[:10] == 29 * CN0_SCALE).all()
    assert (c22 == round(36.5 * CN0_SCALE)).all(), "BeiDou landed on other epochs than GPS"
    count = next(tr for tr in whole["traces"] if tr["name"] == "Satellites")
    assert count["y"][:12] == [3] * 10 + [2] * 2
    assert "arrival" in result.metrics["Timing"]
    assert len(result.charts) == 2 and result.charts[1]["id"] == "chart-cn0-waterfall-ascent"


def test_gnss_signal_stays_out_without_detailed_gnss_data() -> None:
    """A log with only fixes has no per-satellite signal: nothing to show, so the
    section renders nothing at all (the template skips an empty result)."""
    from flight_report.modules import gnss_signal

    result = gnss_signal.analyze(_gnss_flight(with_gnss=False))
    assert not (result.charts or result.metrics or result.warnings or result.note)


# Elevations for a receiver that reports none. RTCM3 has no field for one, and it
# is all the GNSS board sends, so its lanes went by satellite number with a blank
# where the angle belongs. The ephemerides in the same stream give each
# satellite's place in the sky.

# Every field of each ephemeris message in order, (name, bits), after RTCM
# 10403.3: written out whole and apart from the decoder's own table, so an
# offset wrong there is wrong against this.
_EPH_FIELDS = {
    1019: [("msg", 12), ("sv", 6), ("week", 10), ("ura", 4), ("code", 2), ("idot", 14), ("iode", 8),
           ("toc", 16), ("af2", 8), ("af1", 16), ("af0", 22), ("iodc", 10), ("crs", 16), ("dn", 16),
           ("m0", 32), ("cuc", 16), ("e", 32), ("cus", 16), ("sqrta", 32), ("toe", 16), ("cic", 16),
           ("om0", 32), ("cis", 16), ("i0", 32), ("crc", 16), ("om", 32), ("omd", 24), ("tgd", 8),
           ("health", 6), ("l2p", 1), ("fit", 1)],
    1044: [("msg", 12), ("sv", 4), ("toc", 16), ("af2", 8), ("af1", 16), ("af0", 22), ("iode", 8),
           ("crs", 16), ("dn", 16), ("m0", 32), ("cuc", 16), ("e", 32), ("cus", 16), ("sqrta", 32),
           ("toe", 16), ("cic", 16), ("om0", 32), ("cis", 16), ("i0", 32), ("crc", 16), ("om", 32),
           ("omd", 24), ("idot", 14), ("code", 2), ("week", 10), ("ura", 4), ("health", 6), ("tgd", 8),
           ("iodc", 10), ("fit", 1)],
    1046: [("msg", 12), ("sv", 6), ("week", 12), ("iodnav", 10), ("sisa", 8), ("idot", 14), ("toc", 14),
           ("af2", 6), ("af1", 21), ("af0", 31), ("crs", 16), ("dn", 16), ("m0", 32), ("cuc", 16),
           ("e", 32), ("cus", 16), ("sqrta", 32), ("toe", 14), ("cic", 16), ("om0", 32), ("cis", 16),
           ("i0", 32), ("crc", 16), ("om", 32), ("omd", 24), ("bgd_a", 10), ("bgd_b", 10), ("hs_e5b", 2),
           ("dv_e5b", 1), ("hs_e1", 2), ("dv_e1", 1), ("reserved", 2)],
    1045: [("msg", 12), ("sv", 6), ("week", 12), ("iodnav", 10), ("sisa", 8), ("idot", 14), ("toc", 14),
           ("af2", 6), ("af1", 21), ("af0", 31), ("crs", 16), ("dn", 16), ("m0", 32), ("cuc", 16),
           ("e", 32), ("cus", 16), ("sqrta", 32), ("toe", 14), ("cic", 16), ("om0", 32), ("cis", 16),
           ("i0", 32), ("crc", 16), ("om", 32), ("omd", 24), ("bgd_a", 10), ("hs_e5a", 2), ("dv_e5a", 1),
           ("reserved", 7)],
    1042: [("msg", 12), ("sv", 6), ("week", 13), ("urai", 4), ("idot", 14), ("aode", 5), ("toc", 17),
           ("a2", 11), ("a1", 22), ("a0", 24), ("aodc", 5), ("crs", 18), ("dn", 16), ("m0", 32),
           ("cuc", 18), ("e", 32), ("cus", 18), ("sqrta", 32), ("toe", 17), ("cic", 18), ("om0", 32),
           ("cis", 18), ("i0", 32), ("crc", 18), ("om", 32), ("omd", 24), ("tgd1", 10), ("tgd2", 10),
           ("health", 1)],
}
_EPH_BITS = {1019: 488, 1044: 485, 1045: 496, 1046: 504, 1042: 511}
# Units of the orbit's fields: (Crs/Crc, Cuc/Cus/Cic/Cis, toe s) per message; the
# angles are semicircles at 2^-31, the rates semicircles a second at 2^-43.
_EPH_UNITS = {1019: (2.0 ** -5, 2.0 ** -29, 16.0), 1044: (2.0 ** -5, 2.0 ** -29, 16.0),
              1045: (2.0 ** -5, 2.0 ** -29, 60.0), 1046: (2.0 ** -5, 2.0 ** -29, 60.0),
              1042: (2.0 ** -6, 2.0 ** -31, 8.0)}
# The GPS week each message's week 0 was: Galileo's count began on 1999-08-22,
# BeiDou's on 2006-01-01.
_EPH_WEEK0 = {1019: 0, 1044: 0, 1045: 1024, 1046: 1024, 1042: 1356}


def _eph_frame(msg: int, sv: int, **orbit: float) -> bytes:
    """An RTCM3 ephemeris frame carrying `orbit` (SI units and radians, the names
    of gnss_ephemeris.Ephemeris; a field not given is 0) and `week`, a whole GPS
    week. Every other field is all ones, so a read that strays into one shows."""
    import math

    cr, c, toe = _EPH_UNITS[msg]
    angle, rate = math.pi * 2.0 ** -31, math.pi * 2.0 ** -43
    raw = {"msg": msg, "sv": sv,
           "sqrta": orbit.get("sqrt_a", 0.0) / 2.0 ** -19, "e": orbit.get("e", 0.0) / 2.0 ** -33,
           "toe": orbit.get("toe_s", 0.0) / toe,
           "m0": orbit.get("m0", 0.0) / angle, "om": orbit.get("omega", 0.0) / angle,
           "om0": orbit.get("omega0", 0.0) / angle, "i0": orbit.get("i0", 0.0) / angle,
           "dn": orbit.get("delta_n", 0.0) / rate, "omd": orbit.get("omega_dot", 0.0) / rate,
           "idot": orbit.get("idot", 0.0) / rate,
           "crs": orbit.get("crs", 0.0) / cr, "crc": orbit.get("crc", 0.0) / cr,
           "cuc": orbit.get("cuc", 0.0) / c, "cus": orbit.get("cus", 0.0) / c,
           "cic": orbit.get("cic", 0.0) / c, "cis": orbit.get("cis", 0.0) / c}
    if "week" in orbit:
        raw["week"] = orbit["week"] - _EPH_WEEK0[msg]       # the mask below is the rollover
    bits = "".join(format(round(raw[name]) & ((1 << w) - 1), f"0{w}b") if name in raw else "1" * w
                   for name, w in _EPH_FIELDS[msg])
    assert len(bits) == _EPH_BITS[msg], (msg, len(bits))
    return _rtcm3(bits)


def test_ephemeris_messages_decode_to_the_orbit_they_carry() -> None:
    """GPS, QZSS, Galileo and BeiDou keep the same fifteen orbit fields at four
    sets of offsets, three widths and three scales. Each field gets its own
    value here, so no two can be swapped unseen, and each signed one goes
    through once with either sign."""
    import math

    from flight_report import gnss_ephemeris as ge

    orbit = dict(week=2449, sqrt_a=5153.6543, e=0.0123456, toe_s=230_400.0, m0=-1.234567, omega=2.345678,
                 omega0=-2.987654, i0=0.9599311, delta_n=4.5e-9, omega_dot=-8.1e-9, idot=-3.3e-10,
                 crs=-88.5, crc=211.25, cuc=-4.6e-6, cus=9.1e-6, cic=-1.2e-7, cis=7.4e-8)
    step = {"sqrt_a": 2.0 ** -19, "e": 2.0 ** -33, "m0": 1.5e-9, "omega": 1.5e-9, "omega0": 1.5e-9,
            "i0": 1.5e-9, "delta_n": 3.6e-13, "omega_dot": 3.6e-13, "idot": 3.6e-13,
            "crs": 2.0 ** -5, "crc": 2.0 ** -5, "cuc": 2.0 ** -29, "cus": 2.0 ** -29,
            "cic": 2.0 ** -29, "cis": 2.0 ** -29, "toe_s": 0.0}
    rollover = {"G": 1024, "J": 1024, "E": 4096, "C": 8192}
    unsigned = ("week", "sqrt_a", "e", "toe_s")
    turned = {name: v if name in unsigned else -v for name, v in orbit.items()}
    for msg, sys_, sv in ((1019, "G", 17), (1044, "J", 3), (1045, "E", 9), (1046, "E", 31), (1042, "C", 44)):
        for sent in (orbit, turned):
            eph = ge.decode(_eph_frame(msg, sv, **sent))
            assert eph is not None and (eph.sys, eph.prn) == (sys_, sv), msg
            assert (eph.week - 2449) % rollover[sys_] == 0, (msg, eph.week)
            for name, tol in step.items():
                assert abs(getattr(eph, name) - sent[name]) <= tol, (msg, name, getattr(eph, name), sent[name])
    # Galileo's E14 and E18 were left in orbits this far from a circle.
    assert ge.decode(_eph_frame(1046, 14, **{**orbit, "sqrt_a": 5289.4, "e": 0.162})).prn == 14

    assert ge.decode(_msm(1077, 5000, [7], [2], [44.0])) is None, "a measurement is not an orbit"
    assert ge.decode(_eph_frame(1019, 17, **orbit)[:40]) is None, "a frame cut short"
    assert ge.decode(_eph_frame(1019, 17)) is None, "a frame of zeros: no orbit has sqrt(A) = 0"
    assert ge.decode(_eph_frame(1019, 0, **orbit)) is None, "there is no satellite 0"
    assert math.isclose(ge.decode(_eph_frame(1042, 44, **orbit)).toe_s, 230_400.0)


def test_satellite_position_follows_the_orbit_and_the_earths_turn() -> None:
    """Orbits simple enough to place by hand. A circular one over the equator
    sits at longitude M0 + omega + OMEGA0 less the Earth's turn since the week
    began, and drifts east at its mean motion less the Earth's rate; an
    inclined one reaches its inclination's latitude a quarter turn past the
    node; a BeiDou geostationary satellite stays where it is."""
    import math

    from flight_report import gnss_ephemeris as ge

    mu, rate = 3.986005e14, 7.2921151467e-5
    zero = dict(week=2449, e=0.0, delta_n=0.0, omega=0.0, omega_dot=0.0, idot=0.0,
                cuc=0.0, cus=0.0, crc=0.0, crs=0.0, cic=0.0, cis=0.0)
    toe = 259_200.0
    lon = math.radians(-75.0)
    flat = ge.Ephemeris(sys="G", prn=4, toe_s=toe, sqrt_a=5153.7, m0=lon + rate * toe, omega0=0.0,
                        i0=0.0, **zero)
    a = 5153.7 ** 2
    assert abs(ge.elevation_deg(ge.satellite_ecef(flat, toe), 0.0, -75.0, 0.0) - 90.0) < 1e-4
    # 60 degrees of longitude away: tan(elevation) = (cos 60 - R/a) / sin 60.
    want = math.degrees(math.atan2(math.cos(math.radians(60.0)) - 6_378_137.0 / a, math.sin(math.radians(60.0))))
    assert abs(ge.elevation_deg(ge.satellite_ecef(flat, toe), 0.0, -15.0, 0.0) - want) < 1e-6
    # An hour on it has moved east by (n - the Earth's rate) x 3600 s, and the
    # same an hour before the reference time, across the end of the week.
    drift = math.degrees((math.sqrt(mu / a ** 3) - rate) * 3600.0)
    assert abs(ge.elevation_deg(ge.satellite_ecef(flat, toe + 3600.0), 0.0, -75.0 + drift, 0.0) - 90.0) < 1e-4
    late = ge.Ephemeris(sys="G", prn=4, toe_s=1800.0, sqrt_a=5153.7, m0=lon + rate * 1800.0, omega0=0.0,
                        i0=0.0, **zero)
    assert abs(ge.elevation_deg(ge.satellite_ecef(late, 604_800.0 - 1800.0), 0.0, -75.0 - drift, 0.0) - 90.0) < 1e-4

    tilted = ge.Ephemeris(sys="E", prn=4, toe_s=0.0, sqrt_a=5440.6, m0=math.pi / 2, omega0=math.radians(20.0),
                          i0=math.radians(56.0), **zero)
    x, y, z = ge.satellite_ecef(tilted, 0.0)
    r = 5440.6 ** 2
    assert abs(z - r * math.sin(math.radians(56.0))) < 1e-3
    assert abs(math.degrees(math.atan2(y, x)) - 110.0) < 1e-9, "a quarter turn past the node at 20 E"

    # A geostationary satellite at 110.5 E. BeiDou gives its orbit in a frame
    # tilted 5 degrees: there the equator is an orbit inclined 5 degrees with
    # its node at 180, and the satellite's argument of latitude its longitude - 180.
    c_rate = 7.292115e-5
    geo = dict(toe_s=7200.0, sqrt_a=(3.986004418e14 / c_rate ** 2) ** (1 / 6), i0=math.radians(5.0),
               omega0=math.pi + c_rate * 7200.0, m0=math.radians(110.5) - math.pi, **zero)
    for at in (7200.0 + ge.BDS_GPS_S, 7200.0 + ge.BDS_GPS_S + 3600.0):
        sat = ge.satellite_ecef(ge.Ephemeris(sys="C", prn=3, **geo), at)
        assert abs(ge.elevation_deg(sat, 0.0, 110.5, 0.0) - 90.0) < 1e-4, at
    # The same numbers under a medium-orbit satellite's number are a different orbit.
    meo = ge.satellite_ecef(ge.Ephemeris(sys="C", prn=20, **geo), 7200.0 + ge.BDS_GPS_S)
    assert abs(ge.elevation_deg(meo, 0.0, 110.5, 0.0) - 90.0) > 1.0

    # The horizon is the ellipsoid's, not a sphere's. WGS84 puts 45 N 0 E at
    # (4517590.879, 0, 4487348.409): from there a satellite due north along the
    # ground's tangent is on the horizon, and one along its normal overhead.
    x0, z0, c45 = 4_517_590.879, 4_487_348.409, math.sqrt(0.5)
    assert abs(ge.elevation_deg((x0 - 2e7 * c45, 0.0, z0 + 2e7 * c45), 45.0, 0.0, 0.0)) < 1e-7
    assert abs(ge.elevation_deg((x0 + 2e7 * c45, 0.0, z0 + 2e7 * c45), 45.0, 0.0, 0.0) - 90.0) < 1e-4
    up = 3_000.0 * c45
    assert abs(ge.elevation_deg((x0 + up - 2e7 * c45, 0.0, z0 + up + 2e7 * c45), 45.0, 0.0, 3_000.0)) < 1e-7

    # The nearest ephemeris is the one used, and one hours old is not used at all.
    stale = ge.Ephemeris(sys="G", prn=4, toe_s=toe - 7200.0, sqrt_a=5153.7, m0=0.0, omega0=0.0, i0=0.0, **zero)
    assert abs(ge.elevations([stale, flat, stale], 2449, toe, 0.0, -75.0, 0.0)[("G", 4)] - 90.0) < 1e-4
    assert ge.elevations([flat], 2449, toe + ge.MAX_AGE_S + 16.0, 0.0, -75.0, 0.0) == {}


def test_satellite_position_agrees_with_the_orbit_turned_out_by_matrices() -> None:
    """Every term of the broadcast orbit at once, none of them zero, against the
    same orbit put together another way: start from the eccentric anomaly, so
    Kepler's equation is only ever run forwards, and turn the ellipse into place
    with rotation matrices. A term dropped, swapped or of the wrong sign moves
    the satellite by metres or more, and they agree to a millimetre."""
    import numpy as np

    from flight_report import gnss_ephemeris as ge

    def r1(a):
        return np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])

    def r3(a):
        return np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])

    gps, gal, bds = (3.986005e14, 7.2921151467e-5), (3.986004418e14, 7.2921151467e-5), (3.986004418e14, 7.292115e-5)
    toe, omega, omega0, i0, e = 230_400.0, 0.7, -2.1, 0.96, 0.075
    dn, omd, idot = 4.5e-9, -8.1e-9, -3.3e-10
    cuc, cus, crc, crs, cic, cis = -4.6e-6, 9.1e-6, 211.25, -88.5, -1.2e-7, 2.4e-7
    for sys_, prn, sqrt_a, (mu, turn) in (
            ("G", 17, 5153.7, gps), ("J", 3, 6493.4, gps), ("E", 31, 5440.6, gal),
            ("C", 20, 5282.6, bds), ("C", 6, 6493.4, bds), ("C", 58, 6493.4, bds),
            ("C", 1, 6493.4, bds), ("C", 5, 6493.4, bds), ("C", 59, 6493.4, bds), ("C", 63, 6493.4, bds)):
        for tk, big_e in ((0.0, 1.9), (5400.0, -0.8), (-7000.0, 2.7)):
            a = sqrt_a ** 2
            m0 = big_e - e * np.sin(big_e) - (np.sqrt(mu / a ** 3) + dn) * tk
            eph = ge.Ephemeris(sys=sys_, prn=prn, week=2449, toe_s=toe, sqrt_a=sqrt_a, e=e, m0=m0, delta_n=dn,
                               omega=omega, omega0=omega0, omega_dot=omd, i0=i0, idot=idot, cuc=cuc, cus=cus,
                               crc=crc, crs=crs, cic=cic, cis=cis)
            p, q = a * (np.cos(big_e) - e), a * np.sqrt(1 - e * e) * np.sin(big_e)
            phi = np.arctan2(q, p) + omega
            wave = np.array([np.cos(2 * phi), np.sin(2 * phi)])
            u = phi + wave @ (cuc, cus)
            r = np.hypot(p, q) + wave @ (crc, crs)
            inc = i0 + idot * tk + wave @ (cic, cis)
            plane = r1(inc) @ (r * np.cos(u), r * np.sin(u), 0.0)
            # Greenwich has turned through turn * (toe + tk) since the week began.
            # BeiDou's document turns the axes of a geostationary satellite's
            # frame by -5 degrees, which turns the satellite by +5.
            if sys_ == "C" and (prn <= 5 or prn >= 59):
                want = r3(-turn * tk) @ r1(np.radians(5.0)) @ r3(omega0 + omd * tk - turn * toe) @ plane
            else:
                want = r3(omega0 + omd * tk - turn * (toe + tk)) @ plane
            at = toe + tk + (14.0 if sys_ == "C" else 0.0)       # BeiDou's clock is 14 s behind GPS's
            assert np.allclose(ge.satellite_ecef(eph, at), want, rtol=0, atol=1e-3), (sys_, prn, tk)


def test_an_ephemeris_whole_weeks_old_is_not_todays() -> None:
    """A receiver hands over stored copies, and the flight computer holds some of
    them: on five Beetle logs 1 to 11 weeks old. Where such a copy's time of week
    is today's only its week number tells, and its satellite is by then somewhere
    else. The rule is the flight computer's own, and so are these cases
    (tests_cpp/test_eph_week_check.cpp)."""
    from flight_report import gnss_ephemeris as ge

    def near(sys_: str, week: int, toe: float, now_week: int, now: float, prn: int = 20) -> bool:
        msg = {"G": 1019, "J": 1044, "E": 1046, "C": 1042}[sys_]
        eph = ge.decode(_eph_frame(msg, prn if sys_ != "J" else 3, week=week, toe_s=toe, sqrt_a=5153.7))
        return bool(ge.elevations([eph], now_week, now, 40.0, -75.0, 0.0))

    noon, limit = 302_400.0, ge.MAX_AGE_S
    assert limit == 4 * 3600.0, "RawGnssMeasStage's kEphMaxOffsetS"
    for sys_ in "GJEC":
        lag = 14.0 if sys_ == "C" else 0.0
        for d, ok in ((0.0, True), (limit, True), (limit + 1.0, False), (-limit, True), (-limit - 1.0, False)):
            assert near(sys_, 2449, noon, 2449, noon + lag + d) is ok, (sys_, d)
        for weeks in (-11, -2, -1, 1, 2):
            assert not near(sys_, 2449 + weeks, noon, 2449, noon), (sys_, weeks)
    # A week field that starts again (GPS's at 1024) is still the week it was.
    assert near("G", 3 * 1024 - 1, noon, 3 * 1024 - 1, noon) and near("G", 3 * 1024, noon, 3 * 1024, noon)
    assert not near("G", 3 * 1024 - 1, noon, 3 * 1024, noon) and not near("G", 3 * 1024, noon, 3 * 1024 - 1, noon)

    # The week is the one it was sent in. A GPS set goes out up to 2 h ahead of
    # its reference time, so late on Saturday it carries the week before that's.
    for sys_ in "GJ":
        assert near(sys_, 2449, 0.0, 2449, 604_790.0) and near(sys_, 2449, 0.0, 2450, 30.0)
        assert near(sys_, 2450, 0.0, 2449, 604_790.0) and near(sys_, 2450, 0.0, 2450, 30.0), "the next week's own"
        assert near(sys_, 2449, 7200.0, 2450, 30.0) and not near(sys_, 2449, 7216.0, 2450, 30.0)
        assert near(sys_, 2449, 3600.0, 2449, 603_000.0) and not near(sys_, 2449, 3600.0, 2449, 600_000.0)
        assert not near(sys_, 2450, 604_192.0, 2450, 64.0), "a GPS set is not sent after its time"
    # Galileo and BeiDou send theirs after it: just past the turn, the week after's.
    for sys_ in "EC":
        assert near(sys_, 2450, 604_200.0, 2450, 65.0)
        assert near(sys_, 2450, 601_200.0 if sys_ == "E" else 601_192.0, 2450, 30.0)
        assert not near(sys_, 2450, 601_140.0 if sys_ == "E" else 601_128.0, 2450, 30.0)
    assert not near("E", 2449, 0.0, 2449, 604_790.0) and not near("C", 2449, 600.0, 2450, 30.0)

    # Of two copies the one of the day is used, whichever comes first.
    today = ge.decode(_eph_frame(1019, 20, week=2449, toe_s=noon - 7200.0, sqrt_a=5153.7, m0=0.3))
    old = ge.decode(_eph_frame(1019, 20, week=2446, toe_s=noon, sqrt_a=5153.7, m0=2.0))
    alone = ge.elevations([today], 2449, noon, 40.0, -75.0, 0.0)
    assert alone and ge.elevations([old, today], 2449, noon, 40.0, -75.0, 0.0) == alone
    assert ge.elevations([today, old], 2449, noon, 40.0, -75.0, 0.0) == alone


def test_elevations_from_real_ephemerides_match_a_receiver_that_reports_them() -> None:
    """Three ephemeris frames as the GNSS board sent them on 2026-12-13, one from
    each system it tracks. A PX1105R on the same field 44 minutes earlier (GPS
    58,347 s into the week) reported these satellites at 65, 58 and 43 degrees;
    it reports whole degrees."""
    from flight_report import gnss_cn0
    from flight_report import gnss_ephemeris as ge

    frames = [bytes.fromhex(h) for h in (
        "d3003d3fb119103fbece0fd200fffb085365cef3292cf4f3944fe6f4fb02205fc50dc6a10d227a0fd2002d027b"
        "d58f002327b27ad520628ae4c342ffa8a1f6000306cb",
        "d3003f41619644646b01443e803ffd21fe80e947ae507e102de03027c11c010aae303f36a813bf2c3e800200a4"
        "4f20e0009274b715c16524a82235affc39800009003f289c",
        "d300404125088a1fbc403840003fff528dbd5887d5e64818fbd52419ee6e00264007830d14a2a3ae61c2000063"
        "ba7dde3c00b028702c2513d63e771e2fbfed8207f000703150",
    )]
    assert all(gnss_cn0._rtcm_ok(f) for f in frames)
    ephs = [ge.decode(f) for f in frames]
    assert [(e.sys, e.prn) for e in ephs] == [("G", 4), ("E", 6), ("C", 20)]
    # The place to a tenth of a degree, which is worth 0.2 degrees of elevation.
    got = ge.elevations(ephs, 2449, 58_347.1, 39.5, -75.3, 0.0)
    for key, reported in ((("G", 4), 65), (("E", 6), 58), (("C", 20), 43)):
        assert abs(got[key] - reported) <= 0.6, (key, got[key], reported)


_EPH_WEEK = 2449                  # the week of _gnss_flight_with_ephemerides()


def _dated(week: int = _EPH_WEEK, tow_s: float = 400_000.0) -> dict:
    """A GNSS record's UTC date and time at a GPS week and time of week."""
    from datetime import datetime, timedelta

    t = datetime(1980, 1, 6) + timedelta(seconds=week * 604_800 + tow_s - 18)
    return dict(year=t.year, month=t.month, day=t.day, hour=t.hour, minute=t.minute, second=t.second, milli_sec=0)


def _overhead(sys_: str, prn: int, lon_deg: float = -75.0, week: int = _EPH_WEEK, toe_s: float = 400_000.0) -> bytes:
    """An ephemeris frame of a satellite straight above the equator at a
    longitude, at 400,000 s into the week."""
    import math

    tow, turn = 400_000.0, 7.2921151467e-5
    msg = {"G": 1019, "C": 1042}[sys_]
    mu = 3.986005e14
    if sys_ == "C":
        tow, turn, mu = tow - 14.0, 7.292115e-5, 3.986004418e14
    m0 = math.radians(lon_deg) + turn * tow - math.sqrt(mu / 5153.7 ** 6) * (tow - toe_s)
    return _eph_frame(msg, prn, week=week, toe_s=toe_s, sqrt_a=5153.7, i0=0.0,
                      m0=(m0 + math.pi) % (2 * math.pi) - math.pi)


def _gnss_flight_with_ephemerides(fix: bool = True, listed: bool = False, stream: bool = True,
                                  held: tuple[bytes, ...] = ()):
    """_gnss_flight() from a receiver that sends its ephemerides too: G09's and
    C22's, not G04's, each for a satellite straight above (0 N, 75 W) at the
    log's first epoch (C22 60 degrees of longitude east of it), and a fix there.
    `listed` adds a satellite list that reports G09 at 33 degrees; without
    `stream` the receiver sends no ephemeris; `held` are the frames the flight
    computer held at launch, in the pad context."""
    flight = _gnss_flight()
    recs = flight.records
    if stream:
        for k, frame in enumerate((_overhead("G", 9), _overhead("C", 22, lon_deg=-15.0, toe_s=399_984.0))):
            recs["GNSS_RTCM"].insert(2 + k, {"time_us": 1_050_000 + k, "part": 0, "parts": 1, "data": frame})
    if held:
        recs["PadContext"] = [{"time_us": 2_500_000, "kind": "cal", "part": 0, "parts": 1}] + [
            {"time_us": 2_600_000 + k, "kind": "eph", "part": k, "parts": len(held), "frame": f}
            for k, f in enumerate(held)]
    if fix:
        recs["GNSS"] = [{"time_us": 1_000_000, "fix_mode": 0, "lat": 0.0, "lon": 0.0, "alt_m": 0.0, **_dated()},
                        {"time_us": 1_100_000, "fix_mode": 3, "lat": 0.0, "lon": -75.0, "alt_m": 30.0, **_dated()}]
    if listed:
        recs["GNSS_SAT"] = [{"time_us": 1_000_000 + 1_000_000 * k, "itow_ms": 400_000_000 + 1000 * k,
                             "sats": [{"gnss_id": 0, "sv_id": 9, "elev_deg": 33, "cno_dbhz": 30}]}
                            for k in range(3)]
    return flight


def test_gnss_signal_works_out_the_elevations_a_receiver_does_not_report() -> None:
    """The lanes take the elevations the ephemerides give, highest first, and the
    section says where they came from and which satellites have none."""
    from flight_report.modules import gnss_signal

    result = gnss_signal.analyze(_gnss_flight_with_ephemerides())
    assert result.error is None
    lanes = [ln["label"] for ln in result.charts[0]["lanes"]]
    # G09 ahead of G04 now. C22: tan(elevation) = (cos 60 - R/a) / sin 60, 16.7 degrees.
    assert lanes == ["G09  90°", "G04     ", "C22  17°"], lanes
    row = result.metrics["Elevations"]
    assert row.startswith("worked out for 2 of 3 satellites from the ephemerides in the log")
    assert row.endswith("No usable ephemeris in the log for G04")
    note = result.charts[0]["note"]
    assert "worked out from the satellites' ephemerides, as the receiver reports none" in note
    assert "a satellite it can't be worked out for has none and comes last" in note

    # Without a fix there is nowhere to look up from, and the log is as it was.
    bare = gnss_signal.analyze(_gnss_flight_with_ephemerides(fix=False))
    assert [ln["label"].split()[0] for ln in bare.charts[0]["lanes"]] == ["G04", "G09", "C22"]
    assert "Elevations" not in bare.metrics
    assert "this log carries no elevations" in bare.charts[0]["note"]
    assert "Elevations" not in gnss_signal.analyze(_gnss_flight()).metrics


def test_a_reported_elevation_stands_over_one_worked_out() -> None:
    """A satellite list beside the RTCM3 (a Beetle's) says G09 is at 33 degrees.
    That is the receiver's own word, so the 90 the ephemeris gives is not used,
    and the section counts the two kinds apart."""
    from flight_report import gnss_cn0
    from flight_report.modules import gnss_signal

    flight = _gnss_flight_with_ephemerides(listed=True)
    log = gnss_cn0.read(flight)
    assert log.source.startswith("RTCM3"), "the measurements are still the richer source"
    assert {ln.name: (ln.elev, ln.elev_from) for ln in log.lanes}["G09"] == (33.0, gnss_cn0.RECEIVER)
    assert [ln.name for ln in log.lanes if ln.elev_from == gnss_cn0.LOG] == ["C22"]
    result = gnss_signal.analyze(flight)
    assert result.metrics["Elevations"].startswith(
        "1 of 3 satellites as the receiver reported them, 1 worked out from the ephemerides")
    assert "(1 worked out from the satellites' ephemerides; a satellite it can't" in result.charts[0]["note"]


def test_the_flight_computers_own_satellite_list_is_not_the_receivers_word(monkeypatch) -> None:
    """Beside a receiver that gives raw epochs the satellite list is the flight
    computer's own, once a second on the ground, with elevations it worked out.
    A GNSS board reports none, so the section must not say it did; and what the
    log's ephemerides give, which is finer, goes first."""
    from flight_report import gnss_cn0
    from flight_report.modules import gnss_signal

    def with_list(**elevs: int):
        """The flight from a GNSS board (its own 4001 frame in the stream), with
        a list placing these satellites; -128 is one it could not place."""
        flight = _gnss_flight_with_ephemerides()
        flight.records["GNSS_RTCM"].insert(0, {"time_us": 1_000_000, "part": 0, "parts": 1,
                                               "data": _rtcm3(format(4001, "012b") + "0" * 100)})
        flight.records["GNSS_SAT"] = [{"time_us": 1_000_000, "itow_ms": 400_000_000, "sats": [
            {"gnss_id": {"G": 0, "C": 3}[n[0]], "sv_id": int(n[1:]), "elev_deg": el, "cno_dbhz": 30}
            for n, el in elevs.items()]}]
        return flight

    flight = with_list(G04=41, G09=80, C22=20)
    log = gnss_cn0.read(flight)
    assert log.receiver == gnss_cn0.GNSS_BOARD
    assert {ln.name: (round(ln.elev), ln.elev_from) for ln in log.lanes} == {
        "G09": (90, gnss_cn0.LOG), "G04": (41, gnss_cn0.FLIGHT_COMPUTER), "C22": (17, gnss_cn0.LOG)}
    result = gnss_signal.analyze(flight)
    assert result.metrics["Elevations"] == (
        "worked out for 3 of 3 satellites, 2 from the ephemerides in the log and its first fix and 1 by the "
        "flight computer on the ground; the receiver reports none")
    assert "worked out from the satellites' ephemerides, as the receiver reports none)" in result.charts[0]["note"]

    # Not placed by either: named, as before.
    row = gnss_signal.analyze(with_list(G04=-128, G09=80)).metrics["Elevations"]
    assert row.startswith("worked out for 2 of 3 satellites from the ephemerides in the log")
    assert row.endswith("the receiver reports none. No usable ephemeris in the log for G04")
    # The flight computer's alone: a log with no fix to work from.
    alone = with_list(G04=41)
    del alone.records["GNSS"]
    assert gnss_signal.analyze(alone).metrics["Elevations"] == (
        "worked out for 1 of 3 satellites by the flight computer on the ground; the receiver reports none. "
        "Not worked out for G09, C22: the log has no dated 3D fix")
    # The receiver's frames never logged: an L5 list beside it still says whose it is.
    bare = with_list(G04=41, G09=80)
    del bare.records["GNSS_RTCM"]
    assert {ln.elev_from for ln in gnss_cn0.read(bare).lanes} == {gnss_cn0.RECEIVER}, "a u-blox's own"
    bare.records["GNSS_SAT_L5"] = [{"time_us": 1_000_000, "itow_ms": 400_000_000, "sats": []}]
    assert {ln.elev_from for ln in gnss_cn0.read(bare).lanes} == {gnss_cn0.FLIGHT_COMPUTER}
    # And so it does beside frames that do not name the board.
    unnamed = with_list(G04=41)
    del unnamed.records["GNSS_RTCM"][0]
    unnamed.records["GNSS_SAT_L5"] = bare.records["GNSS_SAT_L5"]
    assert {ln.name: ln.elev_from for ln in gnss_cn0.read(unnamed).lanes}["G04"] == gnss_cn0.FLIGHT_COMPUTER

    # The other two that give raw epochs, the mosaic and the PX1105R, do report
    # elevations of their own; the list is still not theirs.
    epochs = [{"tow": 400_000_000 + 50 * k, "arr": 1_000_000 + 50_000 * k,
               "m": {("G", 4, "L1"): {"L1 C/A": (0, 40.0)}, ("G", 9, "L1"): {"L1 C/A": (0, 40.0)}}}
              for k in range(30)]
    for kind in ("sbf", "skytraq"):
        monkeypatch.setattr(gnss_cn0, "split_gnss_raw_frames",
                            lambda _f, kind=kind: {"rtcm3": [], "sbf": [], "skytraq": [], kind: [b"x"]})
        monkeypatch.setattr(gnss_cn0, f"_read_{kind}",
                            lambda _f: (("raw", "A receiver", epochs, 30, 1.0, []), {("G", 9): 55.0}))
        flight = with_list(G04=41, G09=80)
        assert {ln.name: (ln.elev, ln.elev_from) for ln in gnss_cn0.read(flight).lanes} == {
            "G09": (55.0, gnss_cn0.RECEIVER), "G04": (41.0, gnss_cn0.FLIGHT_COMPUTER)}, kind
        assert gnss_signal.analyze(flight).metrics["Elevations"] == (
            "1 of 2 satellites as the receiver reported them, 1 worked out by the flight computer on the ground")


def test_elevations_use_the_ephemerides_the_flight_computer_held_at_launch() -> None:
    """The receiver sends each ephemeris only now and then, most of them before
    the log began; the flight computer writes the ones it held into the pad
    context after launch. On a real flight they were eight satellites the
    section said had no ephemeris in the log. Some of what it holds is a stored
    copy weeks old, which is not to be used."""
    from flight_report import gnss_cn0
    from flight_report.modules import gnss_signal

    def lanes(flight):
        return {ln.name: None if ln.elev is None else round(ln.elev, 1) for ln in gnss_cn0.read(flight).lanes}

    held = (_overhead("G", 4), _overhead("G", 9), _overhead("C", 22, lon_deg=-15.0, toe_s=399_984.0))
    both = _gnss_flight_with_ephemerides(held=held[:1])
    assert lanes(both) == {"G04": 90.0, "G09": 90.0, "C22": 16.7}
    row = gnss_signal.analyze(both).metrics["Elevations"]
    assert row.startswith("worked out for 3 of 3 satellites") and "No usable" not in row
    assert "comes last" not in gnss_signal.analyze(both).charts[0]["note"]
    assert lanes(_gnss_flight_with_ephemerides(stream=False, held=held)) == lanes(both), "with none in the stream"

    # G04's copy is a week old: its time of week is the log's own, the week is not.
    old = _gnss_flight_with_ephemerides(held=(_overhead("G", 4, week=_EPH_WEEK - 1),))
    assert lanes(old) == {"G04": None, "G09": 90.0, "C22": 16.7}
    assert gnss_signal.analyze(old).metrics["Elevations"].endswith("No usable ephemeris in the log for G04")
    # Two as near in time: the receiver's own, sent in the flight, is the one used.
    assert lanes(_gnss_flight_with_ephemerides(held=(_overhead("G", 9, lon_deg=-15.0),)))["G09"] == 90.0
    # One that lost a bit on the way in fails its checksum.
    bad = bytearray(held[0])
    bad[20] ^= 0x10
    assert lanes(_gnss_flight_with_ephemerides(held=(bytes(bad),)))["G04"] is None

    # A log with no RTCM3 in it at all takes them too.
    import numpy as np

    raw = _gnss_flight_with_ephemerides(listed=True, held=(_overhead("C", 22),))
    del raw.records["GNSS_RTCM"]
    for r in raw.records["GNSS_SAT"]:
        r["sats"].append({"gnss_id": 3, "sv_id": 22, "elev_deg": -91, "cno_dbhz": 35})
    log = gnss_cn0.read(raw)
    assert log.source.startswith("satellite list")
    assert [(ln.name, ln.elev_from) for ln in log.lanes] == [("G09", gnss_cn0.RECEIVER), ("C22", gnss_cn0.LOG)]
    assert np.isclose(log.lanes[1].elev, 90.0, atol=0.01)


def test_the_first_fix_is_a_dated_3d_one() -> None:
    """The place and the week both come from it. A u-blox's fix type 5 is time
    only and carries whatever position it last had; without a date there is no
    telling a stored ephemeris from today's, so nothing is worked out."""
    from flight_report import gnss_cn0

    here = {"lat": 0.0, "lon": -75.0, "alt_m": 30.0}
    good = {"fix_mode": 3, **here, **_dated(tow_s=400_001.0)}
    gps_s, place = gnss_cn0._first_fix({"GNSS": [
        {"fix_mode": 5, "lat": 50.0, "lon": 10.0, "alt_m": 0.0, **_dated()},
        {"fix_mode": 2, "lat": 50.0, "lon": 10.0, "alt_m": 0.0, **_dated()},
        {"fix_mode": 3, "lat": 0.0, "lon": 0.0, "alt_m": 0.0, **_dated()},
        {"fix_mode": 3, "lat": float("nan"), "lon": 10.0, "alt_m": 0.0, **_dated()},
        {"fix_mode": 3, "lat": 50.0, "lon": 10.0, "alt_m": 0.0, **{**_dated(), "year": 0, "month": 0, "day": 0}},
        good, {**good, "lat": 40.0}]})
    assert place == (0.0, -75.0, 30.0) and gps_s == _EPH_WEEK * 604_800 + 400_001.0
    assert gnss_cn0._first_fix({"GNSS": [{**good, "fix_mode": 4}]})[1] == place, "with dead reckoning"
    assert gnss_cn0._first_fix({"GNSS": [{"fix_mode": 3, **here}]}) is None
    assert gnss_cn0._first_fix({}) is None

    # A log that starts just before the week turns, its first fix just after.
    flight = _gnss_flight_with_ephemerides()
    flight.records["GNSS"] = [{"fix_mode": 3, **here, **_dated(_EPH_WEEK + 1, 2.0)}]
    epochs = [{"tow": 604_799_000, "arr": 1}]
    frame = _eph_frame(1019, 9, week=_EPH_WEEK, toe_s=600_000.0, sqrt_a=5153.7)
    assert list(gnss_cn0._computed_elevations(flight.records, [(0, frame)], epochs)) == [("G", 9)]
    # And a fix a second ahead of the first epoch is in that epoch's week.
    flight.records["GNSS"] = [{"fix_mode": 3, **here, **_dated(_EPH_WEEK, 604_798.0)}]
    assert list(gnss_cn0._computed_elevations(flight.records, [(0, frame)], epochs)) == [("G", 9)]


def test_the_elevation_row_says_what_is_missing_and_why() -> None:
    """GLONASS has ephemerides in a log and none is read, so it is not called
    missing; and a satellite a hair under the horizon is at 0, not -0."""
    from types import SimpleNamespace

    from flight_report.gnss_cn0 import LOG, Lane
    from flight_report.modules import gnss_signal

    def lane(sys_, prn, elev=None):
        return Lane(sys=sys_, prn=prn, band="L1", signal="", elev=elev, elev_from=None if elev is None else LOG)

    where, row = gnss_signal._elevations(SimpleNamespace(
        has_fix=True, lanes=[lane("G", 9, 50.0), lane("R", 7), lane("R", 1)]))
    assert row.endswith("the receiver reports none. Not worked out for GLONASS (R01, R07)")
    assert "comes last" in where
    _where, row = gnss_signal._elevations(SimpleNamespace(
        has_fix=True, lanes=[lane("G", 9, 50.0), lane("C", 36), lane("R", 1), lane("G", 26)]))
    assert row.endswith("No usable ephemeris in the log for G26, C36. Not worked out for GLONASS (R01)")

    assert [gnss_signal._label(lane("G", 9, el)) for el in (-0.3, 0.3, 7.6, -1.2, 90.0)] == [
        "G09   0°", "G09   0°", "G09   8°", "G09  -1°", "G09  90°"]


# The GNSS board's own word on where its satellites are: its message 4001
# sub-type 10, after the fix once a second from the first fix on
# (TinkerRocket-GNSS issue 67). These two frames are the ones the board's own
# tests pin. No flight has the message yet, so everything here is built frames.
_SKY_S1 = bytes.fromhex("D30015FA1A09910E8A56C040105E7B441200A5B5671AFFFFF9E968")
_SKY_S0 = bytes.fromhex("D30009FA1A099190320FFC003EE3D2")
_SKY_SYS = {"G": 0, "E": 1, "C": 2, "J": 3}
_NO_EL, _NO_AZ = 127, 511                     # what the board sends for a satellite no fix has solved with


def _sky(week: int, tow_ms: int, sats: list[tuple[str, int, int, int]], count: int | None = None,
         after: str = "", sub: int = 10) -> bytes:
    """A sky frame from its codes, (satellite system, PRN, elevation, azimuth)
    each as sent; `count` to say another number of satellites than it carries,
    `after` for bits behind them, `sub` for the same bits under another of the
    board's sub-types."""
    def f(v: int, w: int) -> str:
        return format(v, f"0{w}b")

    n = len(sats) if count is None else count
    return _rtcm3(f(4001, 12) + f(sub, 4) + f(week, 16) + f(tow_ms, 30) + f(n, 6) + "0000"
                  + "".join(f(_SKY_SYS[s], 2) + f(prn, 6) + f(el, 7) + f(az, 9) for s, prn, el, az in sats) + after)


def test_the_gnss_boards_sky_message_reads_as_the_board_wrote_it() -> None:
    """The report's reader takes the elevations, the extractor's the whole
    message; both against the board's two pinned frames, and both by the
    message's rules: a frame short of the satellites it counts is refused,
    bytes after them are a later revision's, and a code past the range is no
    value, not 0 degrees."""
    import extract_gnss_rtcm as xr
    from flight_report import gnss_cn0

    assert len(_SKY_S1) == 27 and len(_SKY_S0) == 15
    assert all(gnss_cn0._rtcm_ok(f) and xr.frame_ok(f) for f in (_SKY_S1, _SKY_S0))
    assert gnss_cn0.tr_sky(_SKY_S1) == [("G", 16, 47.0), ("E", 4, 9.0), ("C", 37, 90.0), ("G", 26, None)]
    assert xr.decode_sky(_SKY_S1) == {"week": 2449, "tow_ms": 60_986_800, "sats": [
        {"sys": "G", "prn": 16, "el_deg": 47, "az_deg": 123}, {"sys": "E", "prn": 4, "el_deg": 9, "az_deg": 0},
        {"sys": "C", "prn": 37, "el_deg": 90, "az_deg": 359}, {"sys": "G", "prn": 26, "el_deg": None, "az_deg": None}]}
    assert gnss_cn0.tr_sky(_SKY_S0) == []
    assert xr.decode_sky(_SKY_S0) == {"week": 2449, "tow_ms": 604_799_999, "sats": []}
    # The frames the tests below build are laid out as the board's are.
    s1 = [("G", 16, 47, 123), ("E", 4, 9, 0), ("C", 37, 90, 359), ("G", 26, _NO_EL, _NO_AZ)]
    assert _sky(2449, 60_986_800, s1) == _SKY_S1 and _sky(2449, 604_799_999, []) == _SKY_S0

    def both(frame: bytes):
        """What each reader makes of a frame, as [(satellite, elevation, azimuth)]; they must agree."""
        whole, elevs = xr.decode_sky(frame), gnss_cn0.tr_sky(frame)
        if whole is None or elevs is None:
            assert whole is None and elevs is None
            return None
        assert elevs == [(s["sys"], s["prn"], s["el_deg"]) for s in whole["sats"]]
        return [(f"{s['sys']}{s['prn']:02d}", s["el_deg"], s["az_deg"]) for s in whole["sats"]]

    # Cut short: four satellites counted and three carried, by the count and by the bytes.
    assert both(_sky(2449, 1000, s1[:3], count=4)) is None
    assert both(_SKY_S1[:-3]) is None and both(_SKY_S1[:10]) is None and both(_SKY_S0[:-1]) is None
    assert both(_sky(2449, 1000, s1[:3])) == [("G16", 47, 123), ("E04", 9, 0), ("C37", 90, 359)]
    # Bytes after the satellites the count names are not satellites.
    assert both(_sky(2449, 1000, s1, after="1" * 40)) == both(_SKY_S1)
    assert both(_sky(2449, 1000, s1, count=2)) == [("G16", 47, 123), ("E04", 9, 0)]
    assert both(_sky(2449, 1000, [], after="1" * 24)) == []
    # Every code past the range is no value, each field on its own; the ends of the range are values.
    codes = [("J", 3, 0, 0), ("J", 2, 90, 359), ("G", 1, 91, 360), ("G", 2, 126, 510), ("G", 3, _NO_EL, 5),
             ("G", 4, 30, _NO_AZ), ("C", 63, 1, 1)]
    assert both(_sky(2449, 1000, codes)) == [
        ("J03", 0, 0), ("J02", 90, 359), ("G01", None, None), ("G02", None, None), ("G03", None, 5),
        ("G04", 30, None), ("C63", 1, 1)]
    full = [("E", 1 + k % 36, k, k) for k in range(63)]         # all its count can say
    assert [el for _n, el, _az in both(_sky(2449, 1000, full))] == list(range(63))

    # Not this message: the board's other sub-types, a measurement, an ephemeris.
    assert both(_rtcm3(format(4001, "012b") + format(2, "04b") + "1" * 400)) is None
    assert both(_sky(2449, 60_986_800, s1, sub=9)) is None
    assert both(_msm(1077, 5000, [7], [2], [44.0])) is None
    assert both(_eph_frame(1019, 16, week=2449, sqrt_a=5153.7)) is None


def _gnss_board_flight(*sky: bytes, at: int = 1):
    """A 3 s log from a GNSS board at 10 epochs a second with the satellites of
    the board's pinned sky frame: G16 and G26 on L1 C/A, E04 on E1 C and C37 on
    B1C. No ephemeris and no fix. `sky` are sky frames, one a second from epoch
    `at` on, each behind the fix message the board sends ahead of it."""
    from types import SimpleNamespace

    rtcm = []
    for k in range(30):
        tow = 60_986_000 + 100 * k
        t_us = 1_000_000 + 100_000 * k
        for j, frame in enumerate((_msm(1077, tow, [16, 26], [2], [44.0, 31.0]), _msm(1097, tow, [4], [2], [38.0]),
                                   _msm(1127, tow - 14_000, [37], [31], [41.0]))):
            rtcm.append({"time_us": t_us + 300 * j, "part": 0, "parts": 1, "data": frame})
        if k >= at and (k - at) % 10 == 0 and (k - at) // 10 < len(sky):
            fix = _rtcm3(format(4001, "012b") + format(2, "04b") + "0" * 360)
            for j, frame in enumerate((fix, sky[(k - at) // 10])):
                rtcm.append({"time_us": t_us + 1000 + 300 * j, "part": 0, "parts": 1, "data": frame})
    ns = [{"time_us": int(1_000_000 + s * 1e6), "launch": s >= 1.5} for s in [i * 0.01 for i in range(300)]]
    return SimpleNamespace(records={"NonSensor": ns, "GNSS_RTCM": rtcm}, t0_us=1_000_000)


def test_gnss_signal_takes_the_gnss_boards_own_elevations() -> None:
    """A board's log with its sky messages and not one ephemeris: each lane takes
    the elevation the board gave its satellite, the first it gave, and the
    section says the receiver reported them. A satellite the board lists
    without one has not been in a fix yet; its lane has none, not 0 degrees."""
    from flight_report import gnss_cn0
    from flight_report.modules import gnss_signal

    def lanes(flight):
        return {ln.name: (ln.elev, ln.elev_from) for ln in gnss_cn0.read(flight).lanes}

    flight = _gnss_board_flight(_SKY_S0, _SKY_S1)
    log = gnss_cn0.read(flight)
    assert log.receiver == gnss_cn0.GNSS_BOARD and log.t.size == 30
    assert lanes(flight) == {"G16": (47.0, gnss_cn0.RECEIVER), "G26": (None, None),
                             "E04": (9.0, gnss_cn0.RECEIVER), "C37": (90.0, gnss_cn0.RECEIVER)}
    result = gnss_signal.analyze(flight)
    assert result.error is None
    assert [ln["label"] for ln in result.charts[0]["lanes"]] == ["G16  47°", "G26     ", "E04   9°", "C37  90°"]
    assert "Elevations" not in result.metrics, "nothing was worked out"
    assert "highest first in each system. Each mark" in result.charts[0]["note"]

    # A second later the board has solved with G26 and G16 has moved on a degree:
    # G26's lane takes its first value, and G16's keeps the one nearest the start.
    later = _sky(2449, 60_988_000, [("G", 16, 48, 124), ("G", 26, 52, 301), ("E", 4, 9, 0), ("C", 37, 89, 12)])
    assert lanes(_gnss_board_flight(_SKY_S0, _SKY_S1, later)) == {
        "G16": (47.0, gnss_cn0.RECEIVER), "G26": (52.0, gnss_cn0.RECEIVER),
        "E04": (9.0, gnss_cn0.RECEIVER), "C37": (90.0, gnss_cn0.RECEIVER)}
    labels = [ln["label"] for ln in gnss_signal.analyze(_gnss_board_flight(later)).charts[0]["lanes"]]
    assert labels == ["G26  52°", "G16  48°", "E04   9°", "C37  89°"], "highest first"

    # A frame that lost a bit on the way in fails its checksum and is not read;
    # one cut short of its satellites and another sub-type of the board's are passed over.
    bad = bytearray(_SKY_S1)
    bad[12] ^= 0x04
    short = _sky(2449, 60_987_000, [("G", 16, 47, 123)], count=3)
    other = _sky(2449, 60_986_800, [("G", 16, 47, 123)], sub=9)
    for frame in (bytes(bad), short, other):
        assert gnss_cn0._rtcm_ok(frame) is (frame != bytes(bad))
        assert set(lanes(_gnss_board_flight(frame)).values()) == {(None, None)}
    # And a log from a board that sends none is as it was: no elevation anywhere.
    old = gnss_signal.analyze(_gnss_board_flight())
    assert [ln["label"] for ln in old.charts[0]["lanes"]] == ["G16     ", "G26     ", "E04     ", "C37     "]
    assert "this log carries no elevations" in old.charts[0]["note"] and "Elevations" not in old.metrics


def test_the_boards_elevation_stands_over_the_ephemeris_and_the_two_agree() -> None:
    """A log with both. The ephemerides put G09 straight overhead and C22 at
    16.7 degrees (tan(elevation) = (cos 60 - R/a) / sin 60); a board there
    reports the nearest whole degree. Its word is the one the lane takes, the
    one worked out is within the half degree the rounding leaves, and only a
    satellite the board gave no elevation takes the one worked out."""
    from flight_report import gnss_cn0
    from flight_report.modules import gnss_signal

    def with_sky(*sats):
        flight = _gnss_flight_with_ephemerides()
        fix = _rtcm3(format(4001, "012b") + format(2, "04b") + "0" * 360)
        for k, frame in enumerate((fix, _sky(_EPH_WEEK, 400_000_000, list(sats)))):
            flight.records["GNSS_RTCM"].insert(4 + k, {"time_us": 1_060_000 + k, "part": 0, "parts": 1, "data": frame})
        return flight

    def lanes(flight):
        return {ln.name: (ln.elev, ln.elev_from) for ln in gnss_cn0.read(flight).lanes}

    worked = lanes(_gnss_flight_with_ephemerides())
    assert {n: (round(el, 1), by) for n, (el, by) in worked.items() if el is not None} == {
        "G09": (90.0, gnss_cn0.LOG), "C22": (16.7, gnss_cn0.LOG)}

    flight = with_sky(("G", 9, 90, 0), ("G", 4, 41, 200), ("C", 22, 17, 90))
    got = lanes(flight)
    assert got == {"G09": (90.0, gnss_cn0.RECEIVER), "G04": (41.0, gnss_cn0.RECEIVER),
                   "C22": (17.0, gnss_cn0.RECEIVER)}
    for name in ("G09", "C22"):
        assert abs(got[name][0] - worked[name][0]) <= 0.5, (name, got[name], worked[name])
    result = gnss_signal.analyze(flight)
    assert [ln["label"] for ln in result.charts[0]["lanes"]] == ["G09  90°", "G04  41°", "C22  17°"]
    assert "Elevations" not in result.metrics

    # The board tracks C22 and no fix has solved with it yet: the ephemeris fills it in.
    part = with_sky(("G", 9, 89, 0), ("G", 4, 41, 200), ("C", 22, _NO_EL, _NO_AZ))
    got = lanes(part)
    assert got["G09"] == (89.0, gnss_cn0.RECEIVER), "the board's 89, not the 90 worked out"
    assert got["G04"] == (41.0, gnss_cn0.RECEIVER)
    assert round(got["C22"][0], 1) == 16.7 and got["C22"][1] == gnss_cn0.LOG
    result = gnss_signal.analyze(part)
    assert result.metrics["Elevations"] == (
        "2 of 3 satellites as the receiver reported them, 1 worked out from the ephemerides in the log and its "
        "first fix")
    assert "(1 worked out from the satellites' ephemerides)" in result.charts[0]["note"]
    # The board's word stands over the flight computer's list too, which comes after the ephemerides.
    part.records["GNSS_SAT"] = [{"time_us": 1_000_000, "itow_ms": 400_000_000, "sats": [
        {"gnss_id": g, "sv_id": sv, "elev_deg": 5, "cno_dbhz": 30} for g, sv in ((0, 4), (0, 9), (3, 22))]}]
    assert lanes(part) == got

    # Real ones: three ephemerides the board sent on 2026-12-13, and the whole
    # degrees a PX1105R on the same field gave the same satellites at 58,347 s
    # into the week, here as a board's sky message of that second.
    eph = [bytes.fromhex(h) for h in (
        "d3003d3fb119103fbece0fd200fffb085365cef3292cf4f3944fe6f4fb02205fc50dc6a10d227a0fd2002d027b"
        "d58f002327b27ad520628ae4c342ffa8a1f6000306cb",
        "d3003f41619644646b01443e803ffd21fe80e947ae507e102de03027c11c010aae303f36a813bf2c3e800200a4"
        "4f20e0009274b715c16524a82235affc39800009003f289c",
        "d300404125088a1fbc403840003fff528dbd5887d5e64818fbd52419ee6e00264007830d14a2a3ae61c2000063"
        "ba7dde3c00b028702c2513d63e771e2fbfed8207f000703150",
    )]
    reported = {"G04": 65.0, "E06": 58.0, "C20": 43.0}

    def real(sky: bool):
        from types import SimpleNamespace

        frames = [_rtcm3(format(4001, "012b") + format(2, "04b") + "0" * 360)]
        if sky:
            frames.append(_sky(2449, 58_347_000, [(n[0], int(n[1:]), int(el), 0) for n, el in reported.items()]))
        frames += eph
        for k in range(10):
            tow = 58_347_000 + 100 * k
            frames += [_msm(1077, tow, [4], [2], [44.0]), _msm(1097, tow, [6], [2], [40.0]),
                       _msm(1127, tow - 14_000, [20], [31], [41.0])]
        rtcm = [{"time_us": 1_000_000 + 30_000 * k, "part": 0, "parts": 1, "data": f} for k, f in enumerate(frames)]
        fix = {"time_us": 1_000_000, "fix_mode": 3, "lat": 39.5, "lon": -75.3, "alt_m": 0.0,
               **_dated(2449, 58_347.0)}
        return SimpleNamespace(records={"GNSS_RTCM": rtcm, "GNSS": [fix]}, t0_us=1_000_000)

    worked = lanes(real(sky=False))
    assert {by for _el, by in worked.values()} == {gnss_cn0.LOG}
    got = lanes(real(sky=True))
    assert got == {n: (el, gnss_cn0.RECEIVER) for n, el in reported.items()}
    for name, (el, _by) in got.items():
        assert abs(el - worked[name][0]) <= 1.0, (name, el, worked[name][0])


def test_waterfall_epoch_axis_round_trips_through_the_step_encoding() -> None:
    """The epochs ship as steps like every time axis; the page must get them back exactly."""
    import json

    from flight_report import render
    from flight_report.modules import gnss_signal

    spec = gnss_signal.analyze(_gnss_flight()).charts[0]
    packed = json.loads(json.dumps(render._pack_chart(spec)))
    assert "t" not in packed and "td" in packed
    assert _unpack_steps(packed)["t"] == spec["t"]


def test_legend_symbols_are_drawn_at_one_size_at_full_strength(report_html: Path) -> None:
    """The key's dots took their size and fade from the trace, so a dense chart's
    2 px, 45 % markers made 2 px, 45 % dots nobody could read a color from."""
    html = report_html.read_text(encoding="utf-8")
    assert 'layout.legend = Object.assign({itemsizing: "constant"}, layout.legend);' in html
    assert ".js-plotly-plot .legend .scatterpts { opacity: 1 !important; }" in html


# ---------------------------------------------------------------------------
# Sample rates: under the dynamic setting the IMU logs fast to deployment and
# slow after it, and each part is judged against its own planned rate. One
# median over the whole log landed on the descent and could not say whether the
# boost was logged at the rate it was meant to be.
# ---------------------------------------------------------------------------

def _rate_flight(monkeypatch, settings, fast_hz=3744.0, slow_hz=938.0, flag_s=13.0, drop=0):
    """IMU stamps at fast_hz to the flag, one 2.75 ms switch, then slow_hz to
    40 s; `drop` samples cut out of the fast part at 5 s. The settings decoder
    is replaced by `settings`, since a settings frame is many bytes to build."""
    from types import SimpleNamespace

    import numpy as np

    from flight_report import flight_settings

    fast = np.arange(0.0, flag_s, 1.0 / fast_hz)
    if drop:
        k = int(5.0 * fast_hz)
        fast = np.delete(fast, range(k, k + drop))
    slow = fast[-1] + 0.00275 + np.arange(0.0, 40.0 - flag_s, 1.0 / slow_hz)
    t_us = np.rint(np.concatenate([fast, slow]) * 1e6) + 1_000_000
    flag_us = int(t_us[fast.size - 1]) + 1000                       # inside the switch interval
    ns = [{"time_us": int(1_000_000 + s * 1e6), "deployed": 1_000_000 + s * 1e6 >= flag_us}
          for s in np.arange(0.0, 40.0, 0.002)] if settings and settings.get("imu_rate_dynamic") else []
    monkeypatch.setattr(flight_settings, "from_flight", lambda flight: (settings, []))
    return SimpleNamespace(records={"NonSensor": ns}, t0_us=1_000_000), t_us.astype(float)


def test_dynamic_imu_rate_is_judged_in_its_two_parts(monkeypatch) -> None:
    from flight_report.modules import sample_rates

    flight, t = _rate_flight(monkeypatch, {"ism6_update_rate_hz": 3840, "imu_rate_dynamic": True})
    parts, switch, plan = sample_rates.imu_parts(flight, t)
    assert [p["label"] for p in parts] == ["to deployment", "after deployment"]
    fast, slow = parts
    assert fast["planned_hz"] == 3840 and slow["planned_hz"] == 960
    assert abs(fast["rate_hz"] - 3744) < 3 and abs(slow["rate_hz"] - 938) < 1
    assert fast["missing"] == 0 and slow["missing"] == 0
    assert abs(switch["pause_us"] - 2750) < 2, "the switch's one long interval belongs to neither part"
    assert switch["at_us"] <= switch["flag_us"] <= switch["at_us"] + switch["pause_us"]
    assert plan.startswith("Dynamic: 3,840 Hz")


def test_a_short_drop_in_the_boost_is_counted_against_the_fast_rate(monkeypatch) -> None:
    """Ten samples at 3840 Hz are 2.6 ms: under the 5 ms a gap needs, and five
    times shorter than the slow part's own spacing, so the whole-log median
    could never see them. Against the fast part's own spacing they are ten."""
    from flight_report.modules import sample_rates

    flight, t = _rate_flight(monkeypatch, {"ism6_update_rate_hz": 3840, "imu_rate_dynamic": True}, drop=10)
    fast, slow = sample_rates.imu_parts(flight, t)[0]
    assert fast["missing"] == 10 and fast["gap_count"] == 0
    assert slow["missing"] == 0


def test_a_fixed_rate_or_no_deployment_is_one_part(monkeypatch) -> None:
    from flight_report.modules import sample_rates

    flight, t = _rate_flight(monkeypatch, {"ism6_update_rate_hz": 1920, "imu_rate_dynamic": False},
                             fast_hz=1920.0, slow_hz=1920.0)
    parts, switch, plan = sample_rates.imu_parts(flight, t)
    assert len(parts) == 1 and parts[0]["planned_hz"] == 1920 and switch is None
    assert plan == "1,920 Hz for the whole flight"

    flight, t = _rate_flight(monkeypatch, {"ism6_update_rate_hz": 3840, "imu_rate_dynamic": True})
    flight.records["NonSensor"] = [{**r, "deployed": False} for r in flight.records["NonSensor"]]
    parts, switch, _plan = sample_rates.imu_parts(flight, t)
    assert len(parts) == 1 and switch is None and "no deployment flag" in parts[0]["label"]


# ── Flight stabilization ──────────────────────────────────────────────────────────────────
# No committed log flew flight stabilization, so these put flight stabilization frames into the sample
# flight, which did not: its attitude, position and events are real, and the
# frames say when flight stabilization steered and why it stopped.

def _guided_flight(steer: tuple[float, float] | None = (0.5, 2.5),
                   before: str = "fins_held", after: str = "too_slow",
                   saturated: float = 0.3):
    """The sample flight with flight stabilization frames from launch on.

    Status frames at 10 Hz flagged `before` until `steer` starts, steering
    frames at 250 Hz through it — the pitch command past the 15° limit for the
    first `saturated` share — then status frames flagged `after` to launch +6 s.
    `steer=None` never steers: every status frame carries `after`.
    """
    import numpy as np

    from flight_report.events import markers
    from flight_report.flight import Flight
    from plot_flight_data_mini import GUID_FLAG_REASONS

    flight = Flight.from_bin(SAMPLE_BIN)
    launch, t0 = markers(flight)["launch"], flight.t0_us
    assert launch is not None

    def frame(t: float, active: bool, flag: str | None = None, **cmd) -> dict:
        f = {"time_us": int(t0 + (launch + t) * 1e6), "active": active, "burnout": False,
             "accel_cmd_n": 0.0, "accel_cmd_e": 0.0, "lateral_offset": 0.0,
             "los_angle": 0.0, "closing_vel": 0.0, "pitch_fin_cmd": 0.0, "yaw_fin_cmd": 0.0}
        f.update({k: k == flag for k in GUID_FLAG_REASONS})
        f.update(cmd)
        return f

    on, off = steer if steer else (6.0, 6.0)
    frames = [frame(t, False, before if steer else after) for t in np.arange(0.0, on, 0.1)]
    if steer:
        ts = np.arange(on, off + 1e-9, 1 / 250)
        n_sat = int(round(saturated * ts.size))
        frames += [frame(t, True, pitch_fin_cmd=20.0 if i < n_sat else 5.0,
                         accel_cmd_e=2.0 * np.sin(2 * np.pi * 0.5 * t))
                   for i, t in enumerate(ts)]
        frames += [frame(t, False, after) for t in np.arange(off + 0.05, 6.0, 0.1)]
    flight.records["FlightStabilization"] = frames
    return flight, launch


def _rows(result) -> dict[str, dict[str, str]]:
    return {g["name"]: {k: str(v) for k, v in g["rows"]} for g in result.groups}


def _config_snapshot_payload(max_fin: float = 15.0) -> bytes:
    """A v6 ConfigReportData with the default 0/90/180/270 fin layout."""
    head = struct.pack("<IBBBB", 0, 6, 0xFF, 0, 0)
    servo = struct.pack("<4h3h2f", 0, 0, 0, 0, 333, 1000, 2000, -90.0, 90.0)
    fin = struct.pack("<4fBB", 0.0, 90.0, 180.0, 270.0, 0, 0)
    flight_stabilization = struct.pack(
        "<8fHBB2fB",
        5.0, 20.0, 4.0, max_fin, 15.0, 0.0, 0.0, 0.0,
        0, 0, 0, 0.8, 1.5, 1,
    )
    return (head + servo + fin + flight_stabilization + bytes(201 - 93)
            + struct.pack("<2f", 15.0, 20.0) + bytes(4) + bytes([0x03]))


def test_flight_stabilization_stays_out_of_a_flight_flown_without_it(report_html: Path) -> None:
    """Neither enabled nor logged: no section, not a "not a flight stabilization flight" line."""
    from flight_report.flight import Flight
    from flight_report.modules import flight_stabilization

    result = flight_stabilization.analyze(Flight.from_bin(SAMPLE_BIN))
    assert not (result.charts or result.metrics or result.groups or result.warnings
                or result.note or result.error)
    assert 'id="flight_stabilization"' not in report_html.read_text(encoding="utf-8")


def test_flight_stabilization_reads_its_window_and_stop_reason_from_the_log() -> None:
    from flight_report.modules import flight_stabilization

    flight, _ = _guided_flight()
    result = flight_stabilization.analyze(flight)
    assert result.error is None
    rows = _rows(result)
    steering = rows["Steering"]
    assert steering["Engaged"].startswith("T+0.50 s")
    assert steering["Stopped"].startswith("T+2.50 s")
    assert steering["Steered for"] == "2.00 s"
    assert steering["Waiting on"] == "fins held neutral (roll delay or speed gate)", \
        "ejection cannot be what holds the fins before flight stabilization first engages"
    assert steering["Stopped by"] == "below the flight stabilization speed floor"
    assert rows["Fin commands"]["Past the fin limit (15° default)"] == "30% of steering"
    assert any("past the 15° fin limit for 30%" in w for w in result.warnings)
    assert {"Tilt from vertical", "Distance from the pad", "Response"} <= set(rows)
    assert [c["id"] for c in result.charts] == [
        "chart-guid-fins", "chart-guid-tilt", "chart-guid-accel", "chart-guid-track"]


def test_flight_stabilization_postmix_uses_the_logged_fin_layout() -> None:
    """The launch config snapshot turns pre-mix commands into per-fin states."""
    from flight_report.modules import flight_stabilization

    flight, _ = _guided_flight(saturated=1.0)
    flight.config["config_report_frames"] = [_config_snapshot_payload()]
    result = flight_stabilization.analyze(flight)
    rows = _rows(result)
    assert rows["Fin mixer"]["Fin layout"] == \
        "fin 1: 0°, fin 2: 90°, fin 3: 180°, fin 4: 270°"
    assert rows["Fin mixer"]["Any fin at its stop"] == "100% of steering"
    assert rows["Fin mixer"]["Max fin limit"].startswith("15")
    assert any("At least one fin was at its 15° stop" in w for w in result.warnings)


def test_flight_stabilization_shows_the_logged_final_actuator_output() -> None:
    from flight_report.modules import flight_stabilization

    flight, launch = _guided_flight()
    t0 = flight.t0_us
    flight.records["FinStatus"] = [
        {"time_us": int(t0 + (launch + 0.6) * 1e6),
         "fin_cmd": [1.0, 2.0, -1.0, -2.0], "fin_pulse_us": [1501, 1520, 1480, 1460],
         "flight_stabilization_active": True, "servo_enabled": True, "outputs_locked": False,
         "phys_sat": True, "mixer_sat_mask": 0, "version": 1},
        {"time_us": int(t0 + (launch + 0.8) * 1e6),
         "fin_cmd": [3.0, 4.0, -3.0, -4.0], "fin_pulse_us": [1510, 1530, 1470, 1450],
         "flight_stabilization_active": True, "servo_enabled": True, "outputs_locked": False,
         "phys_sat": False, "mixer_sat_mask": 0b0101, "version": 1},
    ]
    rows = _rows(flight_stabilization.analyze(flight))
    act = rows["Actuator output"]
    assert act["Frames"] == "2 in steering window"
    assert act["Physical stop"] == "50% of frames"
    assert act["Mixer clamp (logged)"] == "50% of frames"
    assert act["Final fin commands"].startswith("fin 1: +1.0°…+3.0°")
    assert act["Servo pulses"].startswith("fin 1: 1501–1510 µs")


def test_flight_stabilization_names_the_tilt_latch_when_it_ends_the_steering() -> None:
    from flight_report.modules import flight_stabilization

    flight, _ = _guided_flight(steer=(0.5, 0.8), after="tilt_latched")
    result = flight_stabilization.analyze(flight)
    assert _rows(result)["Steering"]["Stopped by"].startswith("tilt limit")
    assert any("tilt limit latched it off" in w for w in result.warnings)
    assert not any("fin limit" in w for w in result.warnings), \
        "0.3 s of steering is too short for a saturation share to mean anything"


def test_flight_stabilization_that_never_steered_says_why() -> None:
    from flight_report.modules import flight_stabilization

    flight, _ = _guided_flight(steer=None, after="tilt_latched")
    result = flight_stabilization.analyze(flight)
    assert any("never steered" in w and "tilt limit" in w for w in result.warnings)
    rows = _rows(result)
    assert "Tilt when the latch tripped" in rows["Tilt from vertical"]
    assert [c["id"] for c in result.charts] == ["chart-guid-tilt"]


def test_flight_stabilization_enabled_with_no_frames_is_still_a_section(monkeypatch) -> None:
    from flight_report.flight import Flight
    from flight_report.modules import flight_stabilization

    monkeypatch.setattr(flight_stabilization, "_enabled", lambda flight: True)
    result = flight_stabilization.analyze(Flight.from_bin(SAMPLE_BIN))
    assert any("no flight stabilization frames" in w for w in result.warnings)


def test_the_sidecars_flight_stabilization_flag_reads_under_either_name() -> None:
    """The apps wrote the flag as "guidance_enabled" before the system was renamed."""
    from flight_report.modules.flight_stabilization import sidecar_enabled

    assert sidecar_enabled({"flight_stabilization_enabled": True}) is True
    assert sidecar_enabled({"guidance_enabled": True}) is True
    assert sidecar_enabled({"guidance_enabled": False}) is False
    assert sidecar_enabled({"flight_stabilization_enabled": False, "guidance_enabled": True}) is False
    assert sidecar_enabled({"kp": 0.04}) is None


def test_a_committed_sidecar_from_before_the_rename_still_says_it_was_off() -> None:
    import json

    from flight_report.modules.flight_stabilization import sidecar_enabled

    sidecar = json.loads((REPO_ROOT / "examples" / "flights" / "flight_20260705_174532.json").read_text())
    roll_control = sidecar["settings"]["roll_control"]
    assert "guidance_enabled" in roll_control          # the recorded file is as it was written
    assert sidecar_enabled(roll_control) is False


def test_flight_stabilization_segments_split_on_a_dropout() -> None:
    import numpy as np

    from flight_report.modules.flight_stabilization import segments

    t = np.r_[np.arange(1.0, 2.0, 0.004), np.arange(2.5, 3.0, 0.004)]
    (a0, a1), (b0, b1) = segments(t)
    assert (a0, b0) == (1.0, 2.5) and abs(a1 - 1.996) < 1e-9 and abs(b1 - 2.996) < 1e-9
    assert segments(np.array([])) == []


def test_flight_stabilization_response_fit_recovers_a_known_gain_and_lag() -> None:
    """Velocity built from 0.6 × the command 0.2 s late must read back as that."""
    import numpy as np

    from flight_report.modules.flight_stabilization import response_fit

    t = np.arange(0.0, 6.0, 0.002)
    a_e = 3.0 * np.sin(2 * np.pi * 0.4 * t)
    a_n = 2.0 * np.cos(2 * np.pi * 0.7 * t)
    got_e = 0.6 * np.interp(t - 0.2, t, a_e)
    got_n = 0.6 * np.interp(t - 0.2, t, a_n)
    e_vel = np.cumsum(got_e) * 0.002
    n_vel = np.cumsum(got_n) * 0.002
    fit = response_fit(t, e_vel, n_vel, t, a_e, a_n, 1.0, 5.0)
    assert fit is not None
    assert abs(fit["lag_s"] - 0.2) < 0.03
    assert abs(fit["gain"] - 0.6) < 0.05 and fit["r"] > 0.98
    assert response_fit(t, e_vel, n_vel, t, a_e, a_n, 1.0, 2.0) is None, "too short to fit"


def test_flight_stabilization_tilt_is_from_vertical_as_the_latch_measures_it() -> None:
    import math

    from flight_report.modules.flight_stabilization import tilt_from_vertical

    c = math.cos(math.pi / 4)
    nose_up = {"q0": c, "q1": 0.0, "q2": c, "q3": 0.0}       # body X along -D
    level = {"q0": 1.0, "q1": 0.0, "q2": 0.0, "q3": 0.0}     # body X along N
    tilt = tilt_from_vertical([nose_up, level])
    assert abs(tilt[0]) < 1e-6 and abs(tilt[1] - 90.0) < 1e-6
