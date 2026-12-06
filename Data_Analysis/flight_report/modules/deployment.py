"""Deployment and recovery — did the chute come out on time, and come down safely?

Three questions, in the order a flyer asks them:

1. Did the flight computer call apogee at the right moment? Measured as the lag
   between the true altitude peak and the `alt_apogee` flag, plus how much
   altitude was already lost by then. A late call is what puts an ejection
   charge into a rocket that is already moving downwards fast.
2. Did the pyro channels do what they were configured to do? An enabled channel
   that never fired, or one that lost continuity, is the failure a flyer needs
   to see. Channels configured off are reported as motor-ejection, not as a
   fault.
3. Did it come down at a survivable rate? Mean descent rate, a drogue-to-main
   transition when there is one, and the touchdown rate.
"""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Optional

import numpy as np

_PARENT = Path(__file__).resolve().parent.parent.parent
if str(_PARENT) not in sys.path:
    sys.path.insert(0, str(_PARENT))

from plot_flight_data_mini import get_array, pressure_to_altitude  # noqa: E402

from ..charts import COLORS, chart, trace
from ..events import ascent_events, markers, pyro_fires
from ..flight import Flight
from ..maps import track_map
from ..registry import AnalysisResult
from ..units import Quantity, q

# A descent this fast under a deployed canopy is a partial or failed recovery.
HARD_DESCENT_MPS = 10.0
# Apogee called later than this leaves the vehicle meaningfully nose-down.
APOGEE_LAG_WARN_S = 1.0
# Late-phase rate must drop to this fraction of the early rate before we call it
# a main deployment rather than ordinary drag variation.
MAIN_TRANSITION_RATIO = 0.6


def _smooth(alt, k: int = 25):
    """Median-filtered altitude. The ejection charge is a pressure event, not a
    height, and an unfiltered argmax or interpolation will happily return it."""
    if alt is None or alt.size <= k:
        return alt
    pad = k // 2
    padded = np.concatenate([np.full(pad, alt[0]), alt, np.full(pad, alt[-1])])
    return np.array([np.median(padded[i:i + k]) for i in range(alt.size)])


def _flag_apogee(ns, t0_us) -> Optional[float]:
    """When the barometric detector voted, which is what section 1 is about.

    Everything else here uses the measured events. This section's first question
    is "did the flight computer call it at the right moment", and that question
    needs the declaration on one side of the comparison — but only that question:
    the descent numbers and the chart are about the flight, not about the vote.
    """
    for r in ns:
        if r.get("alt_apogee"):
            return (r["time_us"] - t0_us) / 1e6
    return None


def _baro_profile(recs, t0_us):
    """(time_s, altitude_agl_m) from the barometer, or (None, None)."""
    baro = recs.get("BMP585") or []
    if not baro:
        return None, None
    p = get_array(baro, "pressure_pa")
    if not p.size:
        return None, None
    p0 = float(np.mean(p[: min(200, p.size)]))
    alt = np.array([pressure_to_altitude(float(v), p0) for v in p])
    return (get_array(baro, "time_us") - t0_us) / 1e6, alt


def _descent_rate(t, alt, lo, hi) -> Optional[float]:
    """Least-squares vertical rate over [lo, hi] seconds. Negative = descending."""
    m = (t >= lo) & (t <= hi)
    if m.sum() < 10:
        return None
    return float(np.polyfit(t[m], alt[m], 1)[0])


def _pyro_config(sidecar) -> dict[int, bool]:
    """Which channels the flight computer was configured to fire, from the sidecar."""
    cfg = ((sidecar or {}).get("settings") or {}).get("pyro") or {}
    enabled = {}
    for ch in (1, 2, 3, 4):
        entry = cfg.get(f"ch{ch}")
        if isinstance(entry, dict) and "enabled" in entry:
            enabled[ch] = bool(entry["enabled"])
    return enabled


_CAUSE_WORDS = {
    "delay": "its delay",
    "predicted_tilt": "the predicted tilt",
    "max_delay": "the max delay",
}
_LOCKOUT_WORDS = {
    "restored_flight": "the flight was resumed after a reboot",
    "apogee": "apogee came first",
    "no_attitude": "the IMU had no attitude",
    "tilt_since_launch": "the nose passed its max tilt since launch",
    "min_height": "it was under its min height above the pad",
    "min_climb": "it was climbing slower than its min climb rate",
    "config": "its settings failed the flight computer's check",
    "tilt_when_it_fires": "the nose was over its max tilt when it fires",
}


def _ascent_line(a: dict) -> str:
    """What a staging or air-start channel was set for, in the flyer's words."""
    line = f"{a['kind']}, set for {a['set_s']:.2f} s after {'launch' if a['mode'] == 2 else 'burnout'}"
    until = a.get("until")
    if until:
        line += f", then until a predicted tilt of {until['tilt_deg']}° or {until['max_s']:.2f} s"
    return line


def _ascent_decision(a: dict) -> str:
    """What the flight computer logged deciding, or "" for a log without its record."""
    tr = a.get("trace")
    if not tr or tr["decided_s"] is None:
        return ""
    if tr["cause"]:
        pred = f", predicted {tr['pred_tilt_deg']:.1f}°" if tr["pred_tilt_deg"] is not None else ""
        return (f"; due at {tr['decided_s']:.2f} s by {_CAUSE_WORDS.get(tr['cause'], tr['cause'])} "
                f"(tilt {tr['tilt_deg']:.1f}°{pred})")
    return ""


def _pyro_report(ns, fires, apogee_s, sidecar, result, ascent=None) -> dict[str, str]:
    """Per-channel fire time and continuity, with warnings for real faults.

    Only an *enabled* channel that failed to fire is a fault. Disabled channels
    mean the vehicle recovers on motor ejection, which is the normal case for
    smaller rockets — warning about it would train people to ignore warnings.

    `fires` is events.pyro_fires(): each channel's charge dated when it was
    fired, not when the log's fired bit rose at the end of the 0.2 s firing
    pulse. The card's coast time ends at the same instant when a pyro was the
    ejection, so the two cannot disagree by the pulse.

    `ascent` is events.ascent_events(), keyed by channel: the channels set for
    staging or air start. Theirs fire on the way up, so a fire is said against
    what it was set for rather than against apogee. One that never fired was
    held by the flight computer's lockouts, which is a warning, but a
    different one from a deployment that did not fire.
    """
    ascent = ascent or {}
    out: dict[str, str] = {}
    if not ns:
        return out

    enabled = _pyro_config(sidecar)
    fired_any = False
    for ch in (1, 2, 3, 4):
        fired_key, cont_key = f"pyro{ch}_fired", f"pyro{ch}_cont"
        if fired_key not in ns[0]:
            continue

        fire_t = fires.get(ch)
        had_continuity = any(bool(r.get(cont_key)) for r in ns)
        is_on = enabled.get(ch)

        a = ascent.get(ch)
        if fire_t is not None and a is not None:
            fired_any = True
            out[f"Pyro {ch}"] = f"fired at {fire_t:.2f} s ({_ascent_line(a)}{_ascent_decision(a)})"
            if not had_continuity:
                result.warnings.append(
                    f"Pyro {ch} ({a['kind']}) fired but never reported continuity — check the "
                    "igniter and its wiring; it may not have lit."
                )
        elif a is not None:
            state = "continuity present" if had_continuity else "NO continuity"
            out[f"Pyro {ch}"] = f"enabled but did not fire ({_ascent_line(a)}; {state})"
            tr = a.get("trace") or {}
            why = _LOCKOUT_WORDS.get(tr.get("lockout"))
            if why:
                at = f" at {tr['decided_s']:.2f} s" if tr.get("decided_s") is not None else ""
                held = (f"The flight computer held it{at}: {why} "
                        f"(tilt {tr['tilt_deg']:.1f}°, height {tr['height_m']:.1f} m, "
                        f"climb {tr['climb_mps']:.1f} m/s).")
            else:
                held = ("The flight computer holds a staging or air-start channel when the nose "
                        "passes a tilt limit, the rocket is under its min height or climb rate when "
                        "it comes due, apogee comes first, or the flight was resumed after a reboot; "
                        "its console log names which.")
            result.warnings.append(
                f"Pyro {ch} ({a['kind']}) was enabled but never fired. " + held
                + ("" if had_continuity else
                   " It also never reported continuity — the igniter was probably not connected.")
            )
        elif fire_t is not None:
            fired_any = True
            rel = f" ({fire_t - apogee_s:+.2f} s vs apogee)" if apogee_s is not None else ""
            out[f"Pyro {ch}"] = f"fired at {fire_t:.2f} s{rel}"
            if not had_continuity:
                result.warnings.append(
                    f"Pyro {ch} fired but never reported continuity — check the igniter "
                    "and its wiring; the charge may not have lit."
                )
        elif is_on is False:
            out[f"Pyro {ch}"] = "disabled"
        else:
            state = "continuity present" if had_continuity else "NO continuity"
            out[f"Pyro {ch}"] = f"enabled but did not fire ({state})"
            result.warnings.append(
                f"Pyro {ch} was enabled but never fired"
                + ("." if had_continuity
                   else " and never reported continuity — the igniter was probably "
                        "not connected.")
            )

    if out and not fired_any and enabled and not any(enabled.values()):
        out["Deployment"] = "motor ejection (no pyro channels enabled)"
    return out


def analyze(flight: Flight) -> AnalysisResult:
    result = AnalysisResult(name="deployment", title="Deployment & Recovery")
    recs = flight.records
    t0 = flight.t0_us
    if t0 is None:
        result.warnings.append("No timestamped records — nothing to analyze.")
        return result

    ns = recs.get("NonSensor") or []
    ev = markers(flight)
    flag_apogee = _flag_apogee(ns, t0)
    t, alt = _baro_profile(recs, t0)

    metrics: dict[str, object] = {}

    # --- 1. Was apogee called on time? --------------------------------------
    if t is not None and flag_apogee is not None:
        peak_i = int(np.argmax(_smooth(alt)))
        peak_t, peak_alt = float(t[peak_i]), float(alt[peak_i])
        lag = flag_apogee - peak_t
        # Named for the sensor, not "True apogee": the Apogee Detection section
        # already uses that phrase for the GNSS Doppler velocity crossing, which
        # is a different instant (7.66 s vs 8.34 s on the sample flight, because
        # the ejection charge lands on the pressure peak the barometer is being
        # asked to find).
        metrics["Peak barometric altitude"] = q(peak_alt, "m", 1,
                                                suffix=f" at {peak_t:.2f} s")

        # How far below the peak the vehicle was when the flag went up. Stated in
        # both directions: still climbing if the call was early, already falling
        # if it was late. (Not "altitude lost" — that would be wrong by sign for
        # an early call, which is the safer and more common tuning.)
        # Interpolate the SMOOTHED trace: the charge drives the raw pressure to
        # absurd values for a few samples, and on a short flight the vote lands
        # on that spike — reading it raw once reported 651 m below the peak of a
        # 74 m flight.
        at_flag = float(np.interp(flag_apogee, t, _smooth(alt)))
        below = peak_alt - at_flag
        when = "early" if lag < 0 else "late"
        still = "still climbing" if lag < 0 else "already descending"
        metrics["Apogee call"] = f"{abs(lag):.2f} s {when}"
        metrics["Altitude below peak when called"] = q(below, "m", 1, suffix=f", {still}")

        if lag > APOGEE_LAG_WARN_S:
            result.warnings.append(
                f"Apogee was detected {lag:.2f} s after the true peak, by which point "
                f"the rocket had descended {peak_alt - at_flag:.1f} m. Anything ejecting "
                "on that signal fires nose-down and faster than intended."
            )
        elif lag < -APOGEE_LAG_WARN_S:
            result.warnings.append(
                f"Apogee was declared {-lag:.2f} s before the true peak, {peak_alt - at_flag:.1f} m "
                "below it — an early ejection happens while the vehicle is still climbing."
            )

    # --- 2. What did the pyro channels do? ----------------------------------
    ascent = {a["channel"]: a for a in ascent_events(flight)}
    metrics.update(_pyro_report(ns, pyro_fires(flight), ev["apogee"], flight.sidecar, result, ascent))

    # --- 3. How did it come down? -------------------------------------------
    if t is not None and ev["apogee"] is not None and ev["landed"] is not None:
        ap, land = ev["apogee"], ev["landed"]
        span = land - ap
        metrics["Descent time"] = q(span, "s", 1)

        if span > 4:
            # Skip the first second: the ejection transient is not a descent rate.
            overall = _descent_rate(t, alt, ap + 1.0, land - 0.5)
            early = _descent_rate(t, alt, ap + 1.0, ap + span / 2)
            late = _descent_rate(t, alt, ap + span / 2, land - 0.5)

            if overall is not None:
                metrics["Mean descent rate"] = q(abs(overall), "m/s", 2, conv="m/s:fps")

            two_stage = (
                early is not None and late is not None
                and early < 0 and late < 0
                and abs(late) < abs(early) * MAIN_TRANSITION_RATIO
            )
            if two_stage:
                mid = ap + span / 2
                metrics["Recovery"] = "two-stage (drogue, then main)"
                metrics["Under drogue"] = q(abs(early), "m/s", 2, conv="m/s:fps")
                metrics["Under main"] = q(abs(late), "m/s", 2, conv="m/s:fps")
                metrics["Main deployed near"] = q(float(np.interp(mid, t, alt)), "m", 0)
            else:
                metrics["Recovery"] = "single-stage"

            touchdown = _descent_rate(t, alt, max(ap, land - 2.0), land)
            if touchdown is not None:
                metrics["Touchdown rate"] = q(abs(touchdown), "m/s", 2, conv="m/s:fps")

            final = abs(late if two_stage else (overall or 0.0))
            if final > HARD_DESCENT_MPS:
                result.warnings.append(
                    f"Final descent rate was {final:.1f} m/s. Above about "
                    f"{HARD_DESCENT_MPS:.0f} m/s a landing is hard enough to damage "
                    "airframes and electronics — check for a tangled or undersized canopy."
                )

    result.metrics = metrics

    # --- Descent profile chart ----------------------------------------------
    if t is not None and ev["apogee"] is not None and ev["landed"] is not None:
        m = (t >= ev["apogee"] - 1.0) & (t <= ev["landed"] + 1.0)
        if m.sum() > 10:
            spec = chart(
                "chart-descent", "Descent profile",
                [trace(t[m], alt[m], "Barometric altitude", COLORS[0])],
                y_title="Altitude AGL", y_unit="m",
                events={k: v for k, v in ev.items()
                        if k in ("apogee", "ejection", "landed") and v is not None},
                clip_spikes=True,  # the ejection charge throws the barometer hard
            )
            if spec:
                result.charts.append(spec)

    # --- Where to go looking for it -----------------------------------------
    gnss = recs.get("GNSS") or []
    if gnss and all(k in gnss[0] for k in ("lat", "lon")):
        spec = track_map(
            "map-track", "Ground track",
            get_array(gnss, "lat"), get_array(gnss, "lon"),
            note="Green marks the pad, red the last GNSS fix before touchdown.",
            alt=get_array(gnss, "alt_m") if "alt_m" in gnss[0] else None,
            # flight.name already carries the rocket name.
            name=flight.name,
        )
        if spec:
            result.maps.append(spec)

    if not metrics:
        result.warnings.append(
            "Not enough data to assess deployment (needs barometer plus apogee "
            "and landing detection)."
        )
    return result
