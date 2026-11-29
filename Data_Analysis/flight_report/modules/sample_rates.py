"""How fast each sensor actually logged.

A rate well below what a sensor is configured for means samples were dropped,
and everything downstream — apogee timing, the filter, the peak acceleration
figure — is reading a thinner record than it appears to. Worth a glance on any
flight, which is why it is here and not only in the detailed report.

The rates come from `gaps._per_sensor_summary`, the same function the detailed
report's table and figure use, so the two cannot disagree about what a sensor
managed.

The IMU is the exception, because its rate is planned to change. Under the
dynamic logging setting (the default) it logs fast (3840 or 7680 Hz) from the
pad to the deployment the flight computer detects, then 960 Hz to the end. One
median over the whole log lands on whichever part is longer — the descent, on
any real flight — and says nothing about whether the boost was logged at the
rate it was meant to be. So the IMU is measured in its parts, each against its
own planned rate: the fast rate from the launch settings snapshot, 960 Hz after
the first record carrying the deployment flag, where the firmware switches.
"""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Any, Optional

_PARENT = Path(__file__).resolve().parent.parent.parent
if str(_PARENT) not in sys.path:
    sys.path.insert(0, str(_PARENT))

import numpy as np  # noqa: E402

from analyze_gaps import GAP_MULTIPLIER, MIN_GAP_US, extract_per_sensor_timestamps, find_gaps  # noqa: E402

from .. import flight_settings as fsd
from ..flight import Flight
from ..registry import AnalysisResult
from .gaps import _per_sensor_summary

IMU = "ISM6HG256"
_PLAN_COLOR = "#222"
# An interval this many times the part's own median is a skipped sample: the
# IMU's intervals sit within a few percent of their median when nothing is lost.
_SKIP_FACTOR = 1.5
# How far either side of the deployment flag to look for the actual switch: the
# firmware stages the new rate for the next data-ready, so it lands within a
# sample or two of the flag; anything further is worth saying.
_SWITCH_SEARCH_S = 0.5
# The deployment flag rides a record logged every 2 ms, so a switch this close
# to it is "at the flag": a finer offset would be the flag's own record spacing.
_AT_FLAG_US = 5000

# Bars, so the comparison between sensors is a length rather than a number to be
# read off, matching the figure in the detailed report.
#
# Each bar is a two-point horizontal line with a thick stroke, not a bar trace:
# the vendored Plotly build is the gl3d bundle, whose trace set is cone,
# isosurface, mesh3d, scatter, scatter3d, streamtube, surface and volume. There
# is no `bar` module in it, so a `{"type": "bar"}` spec silently renders as a
# scatter — which is what put a row of dots here. The apogee lane chart draws its
# spans the same way for the same reason.
_BAR_COLOR = "#1f77b4"
_BAR_GAPPY = "#d62728"

# Chart geometry. The bar stroke is a pixel width, so it has to be derived from
# how much vertical room a row actually got; hard-coding it overflows the row on
# a short log, where _per_sensor_summary can return one or two sensors.
_ROW_PX = 34
_MARGIN = {"l": 130, "r": 70, "t": 40, "b": 45}
_MIN_HEIGHT = 170
_BAR_FRACTION = 0.62


def _part(times: np.ndarray, planned: Optional[int], label: str) -> Optional[dict[str, Any]]:
    """One stretch of the IMU record measured against the rate it was meant to log at."""
    if times.size < 3:
        return None
    dt = np.diff(times)
    med = float(np.median(dt))
    if med <= 0:
        return None
    long = dt > _SKIP_FACTOR * med
    gaps = find_gaps([(t, IMU) for t in times], med, GAP_MULTIPLIER, MIN_GAP_US)
    return {
        "label": label,
        "planned_hz": planned,
        "rate_hz": 1e6 / med,
        "t0_us": float(times[0]),
        "t1_us": float(times[-1]),
        "n": int(times.size),
        "missing": int(np.sum(np.rint(dt[long] / med) - 1)),
        "max_dt_us": float(dt.max()),
        "gap_count": len(gaps),
    }


def imu_parts(flight: Flight, times: np.ndarray) -> tuple[list[dict[str, Any]], Optional[dict[str, Any]], str]:
    """The IMU record in the parts its planned rate divides it into.

    Returns (parts, switch, plan): each part measured against its planned rate
    (None where the log does not say); the step-down when there was one —
    {"flag_us", "at_us", "pause_us"}, where the rate actually changed and the
    one interval it took; and the plan in words.
    """
    fs, _ = fsd.from_flight(flight)
    planned = fs.get("ism6_update_rate_hz") if fs else None
    dynamic = bool(fs and fs.get("imu_rate_dynamic"))
    post = fsd.IMU_RATE_DYNAMIC_POST_HZ
    if not dynamic:
        plan = f"{planned:,} Hz for the whole flight" if planned else "Not recorded in this log"
        part = _part(times, planned, "whole log")
        return ([part] if part else []), None, plan

    plan = f"Dynamic: {planned:,} Hz from the pad to deployment, then {post:,} Hz"
    flag = next((r["time_us"] for r in flight.records.get("NonSensor") or [] if r.get("deployed")), None)
    if flag is None or not (times[0] < flag < times[-1]):
        part = _part(times, planned, "whole log (no deployment flag, so no step-down)")
        return ([part] if part else []), None, plan

    # Where the rate actually changed: the first interval near the flag longer
    # than the fast part's own spacing. The switch takes one long interval (the
    # IMU pauses while it changes rate); the flag's own sample is the fallback.
    k = int(np.searchsorted(times, flag))
    dt = np.diff(times)
    fast_med = float(np.median(dt[max(0, k - 2000):max(1, k - 1)])) if k > 2 else float(np.median(dt))
    lo = int(np.searchsorted(times, flag - _SWITCH_SEARCH_S * 1e6))
    hi = int(np.searchsorted(times, flag + _SWITCH_SEARCH_S * 1e6))
    near = np.flatnonzero(dt[lo:hi] > _SKIP_FACTOR * fast_med)
    j = lo + int(near[0]) if near.size else max(k - 1, 0)        # dt[j] spans the switch
    switch = {"flag_us": float(flag), "at_us": float(times[j]), "pause_us": float(dt[j])}
    parts = [_part(times[:j + 1], planned, "to deployment"), _part(times[j + 1:], post, "after deployment")]
    return [p for p in parts if p], switch, plan


def _pct(rate: float, planned: Optional[int]) -> str:
    return f"{100.0 * (rate - planned) / planned:+.1f} %" if planned else ""


def _part_text(p: dict[str, Any], t0: float) -> str:
    span = f"{(p['t0_us'] - t0) / 1e6:.2f} to {(p['t1_us'] - t0) / 1e6:.2f} s"
    logged = f"logged {p['rate_hz']:,.0f} Hz"
    if p["planned_hz"]:
        logged = f"planned {p['planned_hz']:,} Hz, {logged} ({_pct(p['rate_hz'], p['planned_hz'])})"
    lost = ("no samples missing" if not p["missing"]
            else f"{p['missing']:,} sample{'' if p['missing'] == 1 else 's'} missing")
    longest = f"longest interval {p['max_dt_us'] / 1000:.2f} ms"
    return f"{logged}; {lost}, {longest} ({span})"


def _chart(summary: dict[str, dict[str, float]], parts: Optional[list[dict[str, Any]]] = None
           ) -> Optional[dict[str, Any]]:
    from ..charts import chart, trace

    if not summary:
        return None
    # One row per sensor, but the IMU as its parts when its rate was planned to
    # change, each with the rate it was meant to log at.
    rows: dict[str, dict[str, Any]] = {
        n: {"rate_hz": v["rate_hz"], "gap_count": int(v["gap_count"]), "planned_hz": None}
        for n, v in summary.items()}
    if parts and len(parts) > 1 and IMU in rows:
        del rows[IMU]
        for p in parts:
            rows[f"{IMU} {p['label']}"] = p
    elif parts and IMU in rows:
        rows[IMU]["planned_hz"] = parts[0]["planned_hz"]
    # Ascending, so row 0 is the slowest sensor at the bottom and the fastest
    # ends up on top. Sorted by rate rather than by name: the bar lengths then
    # run monotonically and the outliers sit at the ends.
    names = sorted(rows, key=lambda n: rows[n]["rate_hz"])
    rates = [rows[n]["rate_hz"] for n in names]
    gaps = [int(rows[n]["gap_count"]) for n in names]
    plans = [rows[n]["planned_hz"] for n in names]

    height = max(_MIN_HEIGHT, 60 + _ROW_PX * len(names))
    plot_px = height - _MARGIN["t"] - _MARGIN["b"]
    bar_px = round(min(20.0, max(4.0, _BAR_FRACTION * plot_px / len(names))))

    traces, labels = [], []
    for row, (name, rate, gap, plan) in enumerate(zip(names, rates, gaps, plans)):
        # A sensor that dropped samples is colored rather than annotated: the
        # point of the chart is that one bar is not like the others.
        color = _BAR_GAPPY if gap else _BAR_COLOR
        t = trace([0.0, rate], [row, row], name, color, mode="lines", width=bar_px)
        if not t:
            continue
        t["hovertemplate"] = f"{name}: {rate:,.0f} Hz<extra></extra>"
        traces.append(t)
        # The value goes on as an annotation, not the trace's own `text`: the
        # viewport renderer restyles x and y on zoom and never carries text
        # through, so a trace label would vanish on the first interaction.
        text = f"{rate:,.0f} Hz"
        if plan:
            # The plan as a tick across the bar, so a part that fell short of
            # its rate reads as a bar that stops before its mark.
            mark = trace([plan, plan], [row - 0.42, row + 0.42], f"{name} planned", _PLAN_COLOR,
                         mode="lines", width=2.5)
            if mark:
                mark["hovertemplate"] = f"{name}: planned {plan:,} Hz<extra></extra>"
                traces.append(mark)
            text += f"  (planned {plan:,}, {_pct(rate, plan)})"
        labels.append({
            "x": max(rate, plan or 0), "y": row, "text": text,
            "showarrow": False, "xanchor": "left", "xshift": 6,
            "font": {"size": 11, "color": "#333"},
        })

    if not traces:
        return None

    spec = chart("chart-sample-rates", "Per-sensor sample rate", traces,
                 x_title="Median rate (Hz)", y_title="", height=height,
                 y_ticks=(list(range(len(names))), names))
    if not spec:
        return None
    layout = spec["layout"]
    # Load-bearing, not belt-and-braces: chart() turns the legend on for more
    # than one trace, and there is now one trace per sensor.
    layout["showlegend"] = False
    # Wide enough for the longest row name: "ISM6HG256 after deployment" is
    # twice a sensor's name, and a clipped label hides which part is which.
    layout["margin"] = dict(_MARGIN, l=max(_MARGIN["l"], 16 + 7 * max(len(n) for n in names)))
    layout["annotations"] = labels
    layout["xaxis"]["range"] = [0, max(rates + [p for p in plans if p]) * 1.32]
    layout["yaxis"]["range"] = [-0.6, len(names) - 0.4]
    layout["yaxis"]["showgrid"] = False
    # A two-point line only hovers near its endpoints under "closest", which
    # would leave the middle of every bar dead. Unified hover picks the row.
    layout["hovermode"] = "y unified"

    dropped = [n for n, g in zip(names, gaps) if g]
    note = "Median logged rate for each sensor, measured from the timestamps themselves."
    if any(plans):
        note += (" The black tick on an IMU bar is the rate the settings planned for it; under "
                 "the dynamic setting the IMU is shown in its two parts, each against its own plan.")
    if dropped:
        note += (" Red marks a sensor with a gap in its record: "
                 + ", ".join(f"{n} ({summary[n]['gap_count']})" for n in dropped) + ".")
    spec["note"] = note
    return spec


def analyze(flight: Flight) -> AnalysisResult:
    result = AnalysisResult(name="sample_rates", title="Sensor Sample Rates")

    per_sensor = extract_per_sensor_timestamps(flight.records)
    if not per_sensor:
        result.warnings.append("No per-sensor timestamps, so sample rates cannot be measured.")
        return result

    summary, _ = _per_sensor_summary(per_sensor)
    parts, switch, plan = [], None, None
    if IMU in per_sensor:
        parts, switch, plan = imu_parts(flight, per_sensor[IMU])
    spec = _chart(summary, parts)
    if spec is None:
        result.warnings.append("Not enough samples to measure a rate for any sensor.")
        return result
    result.charts = [spec]

    if parts:
        t0 = flight.t0_us or 0
        result.metric_headers = ("IMU logging rate", "Planned and logged")
        result.metrics["Planned"] = plan
        for p in parts:
            result.metrics[p["label"][0].upper() + p["label"][1:]] = _part_text(p, t0)
        if switch:
            start, end = switch["at_us"], switch["at_us"] + switch["pause_us"]
            if start - _AT_FLAG_US <= switch["flag_us"] <= end + _AT_FLAG_US:
                when = "at the deployment flag"
            else:
                off_ms = (start - switch["flag_us"]) / 1000.0 if start > switch["flag_us"] \
                    else (end - switch["flag_us"]) / 1000.0
                when = f"{abs(off_ms):.1f} ms {'after' if off_ms > 0 else 'before'} the deployment flag"
            result.metrics["Step-down"] = (
                f"{when} ({(switch['flag_us'] - t0) / 1e6:.3f} s), in one {switch['pause_us'] / 1000:.2f} ms "
                f"interval while the IMU changed rate")
        off = [p for p in parts if p["planned_hz"]]
        if len(off) == 2 and not any(p["missing"] for p in off):
            a, b = (100.0 * (p["rate_hz"] - p["planned_hz"]) / p["planned_hz"] for p in off)
            if abs(a) > 0.5 and abs(a - b) < 0.5:
                result.note = (
                    f"The IMU ran {abs(a):.1f} % {'under' if a < 0 else 'over'} its planned rate in both "
                    f"parts, with no samples missing in either. The same proportion at both rates points to "
                    f"the IMU's own clock rather than lost data.")
    return result
