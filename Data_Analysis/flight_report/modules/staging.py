"""Staging and Air Start — the tilt forecast against the tilt that followed, and
what each staging or air-start channel did.

The flight computer logs PYRO_ASCENT_TRACE_MSG (0x71) from launch to apogee on
EVERY flight, with or without a staging or air-start channel (owner
2026-12-06), so the forecast that "Delay until predicted tilt" fires on can be
checked on ordinary flights before a flight relies on it. Logs from firmware
before the record have no trace, and this section is then empty.

Measured: the tilt, climb and height are the board IMU's own (InertialVertical:
gyro and accelerometer, levelled on the pad), the same readings the channels'
limits use. Assumed by the forecast (PyroAscentPolicy.h predictTiltDeg): the
nose points along the flight path and no motor is burning. So the check runs
over the coast only, and it checks the forecast against the IMU's tilt, not
against an outside reference.
"""

from __future__ import annotations

from typing import Any, Optional

import numpy as np

from ..charts import COLORS, chart, trace
from ..events import ASCENT_MODES, ascent_events, markers, pyro_fires
from ..flight import Flight
from ..registry import AnalysisResult
from ..units import q
from .deployment import _CAUSE_WORDS, _LOCKOUT_WORDS

# PYRO_ASCENT_FORECAST_S. The settings record carries the one the flight flew.
DEFAULT_HORIZON_S = 3.0
# The apps' default predicted tilt: where the lead is quoted on a flight with
# no channel set to delay until.
DEFAULT_LEVEL_DEG = 10.0
# Periodic records are 0.1 s apart. A forecast whose target falls between two
# records further apart than this lands in a hole, and is not checked.
_MAX_SPAN_S = 0.25
# The lead is quoted against the horizon; under it by more than this, the
# forecast ran behind and a channel fired nearer its tilt than planned.
LEAD_SHORT_WARN_S = 1.0
# The decision chart's axis stops here: the forecast runs past 90° (the path
# pointing down) in the seconds before apogee, and those would flatten the
# rest. Autoscale shows them.
_Y_CAP_DEG = 95.0


def _series(flight) -> Optional[dict[str, Any]]:
    """The trace as arrays on the report's clock (seconds since t0), in time order."""
    recs = (getattr(flight, "records", None) or {}).get("PyroAscentTrace") or []
    t0 = getattr(flight, "t0_us", None)
    if not recs or t0 is None:
        return None
    recs = sorted(recs, key=lambda r: r["time_us"])
    # The apogee record is the last periodic one; phase changes after it are
    # logged too, but the largest tilt is quoted to apogee.
    upto = next((i for i, r in enumerate(recs) if r["apogee"]), len(recs) - 1)
    return {
        "recs": recs,
        "t": np.array([(r["time_us"] - t0) / 1e6 for r in recs]),
        "tilt": np.array([r["tilt_deg"] for r in recs], dtype=float),
        "pred": np.array([np.nan if r["pred_tilt_deg"] is None else r["pred_tilt_deg"] for r in recs],
                         dtype=float),
        "healthy": np.array([bool(r["imu_healthy"]) for r in recs]),
        "coast": np.array([bool(r["burnout"]) for r in recs]),
        "max_tilt": max(float(r["max_tilt_deg"]) for r in recs[:upto + 1]),
    }


def _burns(flight, fired: dict[int, float], channels) -> list[tuple[float, float]]:
    """(lit, out) for each motor a staging or air-start fire lit: no forecast made
    while one burns, or reaching into one, is checked. A fire whose motor the
    report cannot find (a log without the settings that name it) is taken to
    have lit one that burns to the end of the trace."""
    out: list[tuple[float, float]] = []
    found = {a["channel"]: a for a in ascent_events(flight)} if hasattr(flight, "__dict__") else {}
    for ch in channels:
        a = found.get(ch)
        if a is not None:
            if a["lit"] is not None:
                out.append((a["lit"], a["out"] if a["out"] is not None else float("inf")))
        elif fired.get(ch) is not None:
            out.append((fired[ch], float("inf")))
    return out


def forecast_check(t, tilt, pred, healthy, coast, horizon_s, burns=()) -> dict[str, np.ndarray]:
    """Each coast forecast against the IMU's tilt `horizon_s` after it was made.

    {"made": when each checked forecast was made, "pred": what it said,
    "actual": the tilt at made + horizon (linear between the records either
    side), "err": pred - actual}. A forecast is checked when the IMU was
    healthy, the flight computer had called burnout, its target has healthy
    records within _MAX_SPAN_S either side (so not past the trace's end at
    apogee), and neither it nor its target falls in a burn, or at or after the
    ejection (`burns` carries it as a window that never ends).
    """
    t, tilt, pred = np.asarray(t, float), np.asarray(tilt, float), np.asarray(pred, float)
    healthy, coast = np.asarray(healthy, bool), np.asarray(coast, bool)
    empty = {k: np.array([]) for k in ("made", "pred", "actual", "err")}
    th, yh = t[healthy], tilt[healthy]
    if th.size < 2:
        return empty
    target = t + horizon_s
    ok = healthy & coast & np.isfinite(pred) & (target >= th[0]) & (target <= th[-1])
    for lo, hi in burns:
        ok &= ~((t <= hi) & (target >= lo))
    idx = np.clip(np.searchsorted(th, target), 1, th.size - 1)
    ok &= (th[idx] - th[idx - 1]) <= _MAX_SPAN_S
    if not ok.any():
        return empty
    actual = np.interp(target[ok], th, yh)
    return {"made": t[ok], "pred": pred[ok], "actual": actual, "err": pred[ok] - actual}


def crossing(t, y, level: float, mask) -> tuple[Optional[float], bool]:
    """(when y first reached `level` among the masked samples, linear between
    samples; whether it was already there at the first one). (None, False)
    when it never did."""
    idx = np.flatnonzero(np.asarray(mask, bool) & np.isfinite(y))
    if not idx.size:
        return None, False
    ts, ys = np.asarray(t, float)[idx], np.asarray(y, float)[idx]
    hit = np.flatnonzero(ys >= level)
    if not hit.size:
        return None, False
    k = int(hit[0])
    if k == 0:
        return float(ts[0]), True
    y0, y1, t0, t1 = ys[k - 1], ys[k], ts[k - 1], ts[k]
    return float(t0 + (level - y0) / (y1 - y0) * (t1 - t0)), False


def _lead(s, level: float, horizon_s: float, burns, ejection: Optional[float],
          result: AnalysisResult) -> str:
    """How far ahead the forecast reached `level` of the tilt itself, in words."""
    t, coast, healthy = s["t"], s["coast"], s["healthy"]
    made = healthy & coast & np.isfinite(s["pred"])
    for lo, hi in burns:
        made &= ~((t <= hi) & (t + horizon_s >= lo))
    flying = healthy & coast
    if ejection is not None:
        flying &= t < ejection
    tf, f_already = crossing(t, s["pred"], level, made)
    tt, t_already = crossing(t, s["tilt"], level, flying)
    if tf is None:
        return f"the forecast stayed under {level:g}° in the coast"
    if t_already:
        return f"the tilt was already past {level:g}° at burnout"
    at_f = "at burnout already" if f_already else f"at {tf:.2f} s"
    if tt is None:
        end = float(t[flying][-1]) if flying.any() else tf
        until = "the ejection" if ejection is not None and ejection <= float(t[-1]) else "apogee"
        return (f"forecast {at_f}; the tilt stayed under it to {until}, "
                f"over {end - tf:.2f} s later")
    lead = tt - tf
    if not f_already and lead < horizon_s - LEAD_SHORT_WARN_S:
        result.warnings.append(
            f"The forecast ran behind at {level:g}°: the tilt got there {lead:.2f} s after the "
            f"forecast did, not {horizon_s:g} s. A channel set to it would have fired closer to "
            "that tilt than planned. Check this before a flight relies on Delay until predicted tilt."
        )
    return f"forecast {at_f}, tilt at {tt:.2f} s: {lead:.2f} s ahead ({horizon_s:g} s is exact)"


def _timeline(s, ch: int) -> list[tuple[float, str, dict]]:
    """(when, phase, the record) each time channel `ch` changed phase."""
    out: list[tuple[float, str, dict]] = []
    prev = None
    for when, r in zip(s["t"], s["recs"]):
        ph = r["channels"][ch - 1]["phase"]
        if ph != prev:
            out.append((float(when), ph, r))
            prev = ph
    return out


def _then(rows: list, r: dict, what: str) -> None:
    """What the flight computer read on the pass that decided."""
    rows.append((f"Tilt when it {what}", q(r["tilt_deg"], "°", 1)))
    if r["pred_tilt_deg"] is not None:
        rows.append((f"Forecast when it {what}", q(r["pred_tilt_deg"], "°", 1)))
    rows.append((f"Height when it {what}", q(r["height_m"], "m", 0)))
    rows.append((f"Climb when it {what}", q(r["climb_mps"], "m/s", 0, conv="m/s:fps")))


def _channel_group(s, ch: int, cfg: Optional[dict], fired: Optional[float]) -> dict[str, Any]:
    """One channel's table: what it was set for, and what it did when."""
    kind = ASCENT_MODES.get(cfg["mode"]) if cfg else None
    rows: list[tuple[str, Any]] = []
    if cfg:
        after = "launch" if cfg["mode"] == 2 else "burnout"
        if cfg.get("until_tilt_deg"):
            rows.append(("Min time", f"{cfg['delay_s']:.2f} s after {after}"))
            rows.append(("Predicted tilt", q(cfg["until_tilt_deg"], "°", 0)))
            rows.append(("Max delay", f"{cfg['until_max_s']:.2f} s after {after}"))
        else:
            rows.append(("Delay", f"{cfg['delay_s']:.2f} s after {after}"))
        for label, key, unit, places, conv in (
            ("Max tilt since launch", "max_tilt_ever_deg", "°", 0, None),
            ("Max tilt when it fires", "max_tilt_deg", "°", 0, None),
            ("Min height above pad", "min_height_m", "m", 0, None),
            ("Min climb rate", "min_climb_mps", "m/s", 0, "m/s:fps"),
        ):
            v = cfg.get(key)
            rows.append((label, q(v, unit, places, conv=conv) if v else "not set (firmware default)"))
    decided = False
    for when, ph, r in _timeline(s, ch):
        if ph == "wait_tilt":
            rows.append(("Min time reached", f"{when:.2f} s"))
        elif ph == "firing" and not decided:
            cause = r["channels"][ch - 1]["cause"]
            rows.append(("Came due", f"{when:.2f} s, by {_CAUSE_WORDS.get(cause, cause or 'its delay')}"))
            _then(rows, r, "came due")
            decided = True
        elif ph == "locked_out":
            why = r["channels"][ch - 1]["lockout"]
            rows.append(("Locked out", f"{when:.2f} s: {_LOCKOUT_WORDS.get(why, why or 'unknown')}"))
            if not decided:
                _then(rows, r, "locked out")
                decided = True
    if fired is not None:
        rows.append(("Fired", f"{fired:.2f} s"))
    elif not decided:
        rows.append(("Outcome", "neither came due nor locked out before apogee"))
    name = f"Pyro {ch}: {kind.title()}" if kind else f"Pyro {ch}"
    return {"name": name, "rows": rows}


def analyze(flight: Flight) -> AnalysisResult:
    result = AnalysisResult(name="staging", title="Staging and Air Start")
    s = _series(flight)
    if s is None:
        return result   # firmware before the record: nothing to show

    flown = (getattr(flight, "config", None) or {}).get("pyro_ascent_settings") or {}
    horizon = float(flown.get("forecast_s") or DEFAULT_HORIZON_S)
    cfgs = {c["channel"]: c for c in flown.get("channels") or []
            if c["enabled"] and c["mode"] in ASCENT_MODES}
    traced = {ch for ch in (1, 2, 3, 4)
              if any(r["channels"][ch - 1]["phase"] != "off" for r in s["recs"])}
    channels = sorted(set(cfgs) | traced)
    fires = pyro_fires(flight) if channels else {}
    burns = _burns(flight, fires, channels)
    ev = markers(flight) if hasattr(flight, "__dict__") else {}
    # A recovery deployed before apogee (a short motor delay, or a deployment
    # channel set early) ends the coast the forecast is about.
    ejection = ev.get("ejection")
    if ejection is not None:
        burns.append((ejection, float("inf")))

    result.note = (
        f"The flight computer logs its tilt forecast on every flight, from launch to apogee. Tilt is "
        f"the board IMU's own. The forecast looks {horizon:g} s ahead and assumes the nose points "
        "along the flight path with no motor burning, so it is checked over the coast only."
    )

    metrics: dict[str, Any] = {}
    if not s["healthy"].any():
        result.warnings.append(
            "The IMU's tilt was out for the whole trace (no still pad moment before launch, an IMU "
            "gap, or a resumed flight), so the flight computer forecast nothing and its staging and "
            "air-start channels could not fire."
        )
    check = forecast_check(s["t"], s["tilt"], s["pred"], s["healthy"], s["coast"], horizon, burns)
    n = check["err"].size
    if n:
        err = check["err"]
        k = int(np.argmax(np.abs(err)))
        metrics["Forecasts checked"] = (f"{n}, made from {check['made'][0]:.2f} s "
                                        f"to {check['made'][-1]:.2f} s")
        metrics["Forecast minus tilt, mean"] = q(float(np.mean(err)), "°", 1,
                                                 suffix=" (+ = forecast ahead of the tilt)")
        metrics["Forecast minus tilt, RMS"] = q(float(np.sqrt(np.mean(err ** 2))), "°", 1)
        metrics["Forecast minus tilt, largest"] = q(float(err[k]), "°", 1,
                                                    suffix=f", forecast made at {check['made'][k]:.2f} s")
    else:
        metrics["Forecasts checked"] = ("none: no coast forecast had a tilt "
                                        f"{horizon:g} s later before apogee")
    levels = sorted({float(c["until_tilt_deg"]) for c in cfgs.values() if c.get("until_tilt_deg")})
    for level in levels or [DEFAULT_LEVEL_DEG]:
        label = f"Forecast lead at {level:g}°" + ("" if levels else " (the apps' default)")
        metrics[label] = _lead(s, level, horizon, burns, ejection, result)
    metrics["Largest tilt before apogee"] = q(s["max_tilt"], "°", 1)
    result.metrics = metrics

    for ch in channels:
        result.groups.append(_channel_group(s, ch, cfgs.get(ch), fires.get(ch)))

    flight_events = {k: v for k, v in ev.items()
                     if k in ("launch", "burnout", "ejection", "apogee") and v is not None}
    h = s["healthy"]

    # --- The check: each forecast drawn where it was aimed ------------------
    if n:
        spec = chart(
            "chart-tilt-forecast", "Tilt Forecast Check",
            [trace(s["t"][h], s["tilt"][h], "Tilt (board IMU)", COLORS[0]),
             trace(check["made"] + horizon, check["pred"],
                   f"Forecast, drawn {horizon:g} s after it was made", COLORS[1])],
            y_title="Tilt from vertical", y_unit="°", events=flight_events,
        )
        if spec:
            spec["note"] = (f"Each coast forecast sits at the time it was aimed at, so it lies on the "
                            f"tilt when the forecast was right. {spec.get('note', '')}").strip()
            result.charts.append(spec)

    # --- What the channels decided on ---------------------------------------
    if channels:
        decided: dict[str, float] = {}
        for ch in channels:
            for when, ph, _r in _timeline(s, ch):
                if ph == "firing" and f"Pyro {ch} due" not in decided:
                    decided[f"Pyro {ch} due"] = when
                elif ph == "locked_out":
                    decided[f"Pyro {ch} locked out"] = when
        made = h & np.isfinite(s["pred"])
        traces = [trace(s["t"][h], s["tilt"][h], "Tilt (board IMU)", COLORS[0]),
                  trace(s["t"][made], s["pred"][made], f"Tilt forecast {horizon:g} s ahead", COLORS[1])]
        for k, ch in enumerate(c for c in channels if cfgs.get(c, {}).get("until_tilt_deg")):
            traces.append(trace([s["t"][0], s["t"][-1]], [cfgs[ch]["until_tilt_deg"]] * 2,
                                f"Pyro {ch} predicted tilt", COLORS[2 + k], mode="lines"))
        spec = chart(
            "chart-ascent-tilt", "Staging and Air Start Decisions", traces,
            y_title="Tilt from vertical", y_unit="°", events={**flight_events, **decided},
        )
        if spec:
            notes = ["The forecast as the channels read it, when it was made."]
            if made.any() and float(np.max(s["pred"][made])) > _Y_CAP_DEG:
                spec["layout"]["yaxis"]["range"] = [0.0, _Y_CAP_DEG]
                notes.append(f"Axis stops at {_Y_CAP_DEG:g}°; Autoscale shows every forecast.")
            spec["note"] = " ".join(notes + [spec.get("note", "")]).strip()
            result.charts.append(spec)
    return result
