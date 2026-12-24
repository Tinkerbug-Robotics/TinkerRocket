"""GNSS signal: each satellite's C/N0 through the flight, as a waterfall.

Only for a log with detailed GNSS data: a receiver's own measurement epochs
(RTCM3 MSM, Septentrio SBF, SkyTraq 0xE5) or a u-blox satellite list. A log
with only fixes has no per-satellite signal, and the section stays out.

Each lane names its satellite's elevation at the start of the log. Where the
receiver reports none (RTCM3 has no message for one: an LC86G sends none, and
the GNSS board only from the firmware that added its own, and then not for a
satellite no fix has solved with) the elevation is worked out from the
ephemerides in the log, or is the one the flight computer worked out, and the
section says which it did.

The format is the RF rig's C/N0 waterfall laid out for a flight: one lane a
satellite, one mark a measurement epoch, colored on a fixed scale (red weak,
gray 30-33 dB-Hz, blue strong), with the barometric height, the acceleration and
the number of satellites measured above it on the same clock. A blank stretch in
a lane is an epoch the receiver sent without that satellite. Two charts, as the
figures have been made: the whole log, then the ascent close up, where a boost
usually costs a receiver most of its satellites in the first second.
"""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Any, Optional

import numpy as np

_PARENT = Path(__file__).resolve().parent.parent.parent
if str(_PARENT) not in sys.path:
    sys.path.insert(0, str(_PARENT))

from plot_flight_data_mini import get_array, pressure_to_altitude  # noqa: E402

from .. import gnss_cn0
from ..charts import cn0_waterfall
from ..events import markers
from ..flight import Flight
from ..imu import G, accel_magnitude
from ..registry import AnalysisResult

ACC_BIN_S = 0.01          # the acceleration panel: the largest |a| in each 10 ms
ACC_CUT_G = 30.0          # drawn to here; a deployment's spike above is written in
ZOOM_BEFORE_S = 2.0       # the ascent chart: launch - 2 s ...
ZOOM_AFTER_S = 2.5        # ... to the ejection (or apogee) + 2.5 s
ZOOM_NO_EVENT_S = 15.0    # ... or launch + 15 s with neither


def _height(flight: Flight) -> Optional[dict[str, Any]]:
    """Barometric height above the pad, the same reference as the altitude chart."""
    baro = flight.records.get("BMP585") or []
    if not baro or flight.t0_us is None:
        return None
    p = get_array(baro, "pressure_pa")
    if p.size < 20:
        return None
    t = (get_array(baro, "time_us") - flight.t0_us) / 1e6
    ground = float(np.mean(p[: min(200, p.size)]))
    h = np.array([pressure_to_altitude(float(v), ground) for v in p])
    # An ejection's pressure spike would flatten the rest of the flight.
    lo, hi = np.percentile(h, [0.2, 99.8])
    span = max(hi - lo, 1.0)
    return {"title": "Height", "unit": "m", "x": t, "y": np.round(h, 1), "px": 90,
            "range": [float(min(lo, 0.0) - 0.05 * span), float(hi + 0.12 * span)]}


def _acceleration(flight: Flight) -> Optional[dict[str, Any]]:
    """The largest |a| in each 10 ms, g, drawn to 30 g with the bigger peaks written in."""
    imu = flight.records.get("ISM6HG256") or []
    if not imu or flight.t0_us is None:
        return None
    mag, _which = accel_magnitude(flight.records, None)
    t = (get_array(imu, "time_us") - flight.t0_us) / 1e6
    if mag is None or mag.size != t.size or t.size < 2:
        return None
    a = mag / G
    ok = np.isfinite(a) & np.isfinite(t)
    t, a = t[ok], a[ok]
    k = np.floor((t - t[0]) / ACC_BIN_S).astype(int)
    peak = np.full(k.max() + 1, -np.inf)
    np.maximum.at(peak, k, a)
    have = np.isfinite(peak)
    tb = t[0] + ACC_BIN_S * (np.flatnonzero(have) + 0.5)
    pb = peak[have]
    peaks = []
    over = np.flatnonzero(pb > ACC_CUT_G)
    if over.size:
        for grp in np.split(over, np.flatnonzero(np.diff(tb[over]) > 1.0) + 1):
            j = grp[int(np.argmax(pb[grp]))]
            peaks.append((float(tb[j]), f" {pb[j]:.0f} g"))
    return {"title": "Accel (g)", "x": tb, "y": np.round(np.minimum(pb, ACC_CUT_G), 2), "px": 64,
            "range": [0.0, ACC_CUT_G + 4.0], "ticks": [0, 10, 20, 30], "peaks": peaks}


def _satellites(log: gnss_cn0.Cn0Log) -> np.ndarray:
    """Satellites with a measurement in each epoch: on any band drawn, counted once."""
    sats = sorted({(ln.sys, ln.prn) for ln in log.lanes})
    seen = np.zeros((len(sats), log.t.size), dtype=bool)
    row = {s: j for j, s in enumerate(sats)}
    for ln, vals in zip(log.lanes, log.cn0):
        seen[row[(ln.sys, ln.prn)]] |= np.isfinite(vals)
    return seen.sum(axis=0)


def _label(ln: gnss_cn0.Lane) -> str:
    band = "" if ln.band == "L1" else f" {ln.band}"
    el = f"{round(ln.elev):3d}°" if ln.elev is not None else "    "
    return f"{ln.name}{band} {el}"


def _separators(log: gnss_cn0.Cn0Log) -> list[int]:
    return [k for k in range(1, len(log.lanes))
            if (log.lanes[k].sys, log.lanes[k].band) != (log.lanes[k - 1].sys, log.lanes[k - 1].band)]


def _phases(ev: dict[str, Optional[float]], end: float) -> list[tuple[str, float, float]]:
    """(name, from, to) for the phases the log measured."""
    launch, burnout, landed = ev.get("launch"), ev.get("burnout"), ev.get("landed")
    top = ev.get("ejection") or ev.get("apogee")
    out = []
    if launch is not None:
        out.append(("On the pad", -np.inf, launch))
        if burnout is not None and burnout > launch:
            out.append(("Boost", launch, burnout))
            if top is not None and top > burnout:
                out.append(("Coast", burnout, top))
        if top is not None:
            stop = landed if landed is not None and landed > top else end
            if stop > top + 1.0:
                out.append(("Descent", top + 1.0, stop))
    return out


def _phase_rows(log: gnss_cn0.Cn0Log, count: np.ndarray, ev) -> dict[str, str]:
    rows = {}
    l1 = np.array([ln.band == "L1" for ln in log.lanes])
    for name, a, b in _phases(ev, float(log.t[-1])):
        m = (log.t >= a) & (log.t < b)
        if not m.any():
            continue
        v = log.cn0[l1][:, m]
        v = v[np.isfinite(v)]
        n = count[m]
        cn0 = f"median {np.median(v):.1f} dB-Hz" if v.size else "no measurements"
        rows[name] = (f"{np.median(n):.0f} satellites (fewest {n.min()}, most {n.max()}); "
                      f"L1-band C/N0 {cn0}")
    return rows


def _elevations(log: gnss_cn0.Cn0Log) -> tuple[str, Optional[str]]:
    """How the key says the lanes are ordered, and the table's row on the
    elevations that were worked out (None when none were)."""
    sats = {(ln.sys, ln.prn): ln for ln in log.lanes}     # a satellite's two bands share one
    whose = [ln.elev_from for ln in sats.values()]
    reported, by_log, by_fc = (whose.count(w) for w in (
        gnss_cn0.RECEIVER, gnss_cn0.LOG, gnss_cn0.FLIGHT_COMPUTER))
    worked = by_log + by_fc
    without = [sats[k].name for k in sorted(sats, key=lambda k: (gnss_cn0.SYSTEMS.index(k[0]), k[1]))
               if sats[k].elev is None]
    if not worked and not reported:
        return "by number in each system (this log carries no elevations)", None
    where = "with its elevation at the start of the log beside it, highest first in each system"
    if not worked:
        return where, None
    last = "; a satellite it can't be worked out for has none and comes last" if without else ""
    how_log = "from the ephemerides in the log and its first fix"
    how_fc = "by the flight computer on the ground"
    how = (f", {by_log} {how_log} and {by_fc} {how_fc}" if by_log and by_fc
           else f" {how_log if by_log else how_fc}")
    if reported:
        where += f" ({worked} worked out from the satellites' ephemerides{last})"
        row = f"{reported} of {len(sats)} satellites as the receiver reported them, {worked} worked out{how}"
    else:
        where += f" (worked out from the satellites' ephemerides, as the receiver reports none{last})"
        row = f"worked out for {worked} of {len(sats)} satellites{how}; the receiver reports none"
    glonass = [n for n in without if n.startswith("R")]      # gnss_ephemeris leaves GLONASS out
    others = [n for n in without if n not in glonass]
    if others:
        row += (f". No usable ephemeris in the log for {', '.join(others)}" if log.has_fix
                else f". Not worked out for {', '.join(others)}: the log has no dated 3D fix")
    if glonass:
        row += f". Not worked out for GLONASS ({', '.join(glonass)})"
    return where, row


def _key(log: gnss_cn0.Cn0Log) -> str:
    bands = sorted({ln.band for ln in log.lanes}, key=gnss_cn0.BANDS.index)
    signals: dict[str, set[str]] = {}
    for ln in log.lanes:
        signals.setdefault(gnss_cn0.SYSTEM_NAMES[ln.sys], set()).add(ln.signal)
    sig = "; ".join(f"{k} {', '.join(sorted(v))}" for k, v in signals.items())
    where, _row = _elevations(log)
    band_txt = ("L1 band, then the L5 band below it" if len(bands) > 1 else f"{bands[0]} band")
    return (f"Each lane is one satellite on one signal ({band_txt}: {sig}), {where}. Each mark "
            f"is one epoch in which the receiver reported that satellite, colored by its C/N0: "
            f"red weak, gray 30-33 dB-Hz, blue strong. A blank stretch means the receiver sent "
            f"the epoch without the satellite: it was not tracking it. Where an epoch is narrower "
            f"than a pixel, each pixel shows the median of the epochs in it; zoom in to see every "
            f"epoch, and hover for its value. Above: barometric height, the largest acceleration "
            f"in each 10 ms (drawn to 30 g, bigger peaks written in) and the satellites measured "
            f"in each epoch.")


def analyze(flight: Flight) -> AnalysisResult:
    result = AnalysisResult(name="gnss_signal", title="GNSS Signal")
    log = gnss_cn0.read(flight)
    if log is None:
        return result                     # no detailed GNSS data: the section stays out

    ev = {k: round(v, 3) for k, v in markers(flight).items() if v is not None}
    count = _satellites(log)
    labels = [_label(ln) for ln in log.lanes]
    lanes = list(zip(labels, log.cn0))
    seps = _separators(log)
    panels = [p for p in (_height(flight), _acceleration(flight)) if p]
    panels.append({"title": "Satellites", "x": log.t, "y": count, "px": 64, "kind": "step",
                   "color": "#2a78d6", "range": [0, float(count.max()) + 3]})

    rate = 1.0 / log.step_s
    whole = cn0_waterfall(
        "chart-cn0-waterfall",
        f"C/N0 of every satellite, the whole log ({rate:.3g} epochs a second)",
        log.t, log.step_s, lanes, seps, panels, ev, note=_key(log))
    result.charts = [c for c in (whole,) if c]

    launch = ev.get("launch")
    if launch is not None:
        ends = [(ev[k], k) for k in ("ejection", "apogee") if k in ev and ev[k] > launch]
        if ends:
            top, what = max(ends)
            a, b = launch - ZOOM_BEFORE_S, top + ZOOM_AFTER_S
            span = f"launch {-ZOOM_BEFORE_S:.0f} s to {what} +{ZOOM_AFTER_S:g} s"
        else:
            a, b = launch - ZOOM_BEFORE_S, launch + ZOOM_NO_EVENT_S
            span = f"launch {-ZOOM_BEFORE_S:.0f} s to +{ZOOM_NO_EVENT_S:g} s"
        m = (log.t >= a - 1.0) & (log.t <= b + 1.0)
        if m.sum() >= 2:
            zoom = cn0_waterfall(
                "chart-cn0-waterfall-ascent", f"C/N0 through the ascent: {span}",
                log.t[m], log.step_s, [(lb, v[m]) for lb, v in lanes], seps, [], ev,
                x_range=(a, b),
                note="The same lanes close up, from the pad through the boost to the top.")
            if zoom:
                result.charts.append(zoom)

    result.metrics = {**gnss_cn0.summary_rows(log), **_phase_rows(log, count, ev)}
    _where, elevations = _elevations(log)
    if elevations:
        result.metrics["Elevations"] = elevations
    result.metrics["Timing"] = (
        "each epoch at its GPS time, through the flight computer's logged clock line"
        if log.timed_by_clock else
        "each epoch at its typical arrival (the log has no GPS clock line), so up to a "
        "few tens of ms late")
    if log.not_drawn:
        result.metrics["In the log, not drawn"] = ", ".join(log.not_drawn)
    if log.dropped:
        many = log.dropped != 1
        result.warnings.append(
            f"{log.dropped:,} receiver frame{'s' if many else ''} lost a part on the way into the "
            f"log and {'were' if many else 'was'} left out; an epoch shows blank where nothing "
            f"else carried it.")
    result.note = (f"Each satellite's signal strength, epoch by epoch, as the receiver measured it. "
                   f"{log.receiver}: {log.source}.")
    return result
