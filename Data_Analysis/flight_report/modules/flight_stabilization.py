"""Flight stabilization — when coast flight stabilization steered, what it asked for, and why it stopped.

Only on a flight that flew with flight stabilization enabled (the log's own settings frame,
or the sidecar's copy of it, says so) or that carries flight stabilization frames. Any other
flight gets no section at all: the result comes back empty and the report omits
it, as Radio Link does on a flight with no ground station.

The flight computer logs FlightStabilizationTelemData (0xCA) two ways. While flight stabilization
steers, a frame every control tick with the acceleration command and the pitch
and yaw fin commands it became. While flight stabilization is enabled in flight but not
steering, a status frame at ~10 Hz whose flags say why not
(flight_stabilization_gate_policy.h). So the steering window and the reason it ended are
read from the log rather than inferred from speed and timing, which is how the
offline version of this module labelled a tilt-latch cutoff at 34 m/s as "CPA /
other".

Tilt is from vertical, computed as the firmware's tilt latch computes it, so the
number here is the one the latch compared against its limit. Stability measures
from the pad attitude instead, and the two differ by the rail angle.

Position is from the pad: the filter's position at launch is subtracted, as
flight stabilization does (its origin is the launch point), because the logged position is
relative to a datum that can be tens of metres away at the prep table.

Limits the log does not record — the fin limit, the tilt limits, the speed
floor — are app-tunable and absent from the older FlightSettingsData frame.
Since the launch ConfigReportData snapshot they are in the log; where they are
absent (older flights), the firmware default is used and the row says so.
"""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Any, Optional

import numpy as np

_PARENT = Path(__file__).resolve().parent.parent.parent
if str(_PARENT) not in sys.path:
    sys.path.insert(0, str(_PARENT))

from plot_flight_data_mini import get_array  # noqa: E402

from .. import config_report
from .. import fin_mixer
from .. import flight_settings
from ..charts import COLORS, chart, trace
from ..events import markers, phase_at
from ..flight import Flight
from ..registry import AnalysisResult
from ..units import q

# config::PN_MAX_FIN_DEG. The logged pitch and yaw commands are taken before the
# mixer clamps each fin to this, so a command past it is a fin at its stop.
DEFAULT_FIN_LIMIT_DEG = 15.0

# Why flight stabilization was not steering, from the status frames' flags, in the order a
# flyer should read them when a frame carries several: a latch that holds for
# the whole flight explains more than a momentary speed dip does.
_REASONS = (
    ("tilt_latched", "tilt limit (latched off for the rest of the flight)"),
    ("no_heading", "heading or board frame not trusted at launch"),
    ("no_origin", "no launch origin"),
    ("ekf_not_ok", "navigation filter not healthy"),
    ("too_slow", "below the flight stabilization speed floor"),
    ("fins_held", "fins held neutral (roll delay, speed gate, or ejection)"),
)
# Before flight stabilization first engages the fins can only be held for the roll delay or
# the speed gate; ejection is not yet a possibility, so the row does not say it.
_BEFORE_ENGAGE = {"fins_held": "fins held neutral (roll delay or speed gate)"}
# A status frame with no reason set: proportional navigation passed its closest
# approach to the aim point and stops on its own.
_PAST_CPA = "past closest approach to the aim point"

# Steering frames arrive every control tick (~250 Hz). A gap longer than this
# is flight stabilization dropping out and coming back, not a late frame.
_SEGMENT_GAP_S = 0.1

# Commanded vs achieved acceleration. Fitted over coast only: under thrust a
# tilted motor pushes the rocket sideways whatever the fins do. The command is
# shifted by up to _LAG_MAX_S to find the response delay, and the fit window
# starts that far into coast steering so every shift stays inside it.
_FIT_MIN_S = 1.0
_LAG_MAX_S = 0.5
_LAG_STEP_S = 0.02
_GRID_DT_S = 0.01
_SMOOTH_S = 0.05
# Below this the command barely moves and a fit is noise.
_FIT_MIN_CMD_STD = 0.3   # m/s²
# A correlation below this is reported as no clear response rather than a gain.
_FIT_MIN_R = 0.3

# Worth a warning: the fins at their stops for this share of the steering (when
# it steered long enough for the share to mean something), or the rocket
# already this far over before flight stabilization had a chance to act.
_SAT_WARN_FRAC = 0.25
_SAT_WARN_MIN_S = 0.5
_TILT_BEFORE_WARN_DEG = 10.0


def sidecar_enabled(roll_control: dict[str, Any]) -> Optional[bool]:
    """The sidecar's flight stabilization flag; None when it holds none.

    The apps write it as "flight_stabilization_enabled". A sidecar from before
    the system was renamed from guidance holds it as "guidance_enabled".
    """
    for key in ("flight_stabilization_enabled", "guidance_enabled"):
        if key in roll_control:
            return roll_control[key]
    return None


def _enabled(flight: Flight) -> Optional[bool]:
    """Whether the flight flew with flight stabilization enabled; None when nothing says."""
    settings, _ = flight_settings.from_flight(flight)
    if settings is not None:
        return bool(settings.get("flight_stabilization_enabled"))
    rc = ((flight.sidecar or {}).get("settings") or {}).get("roll_control") or {}
    flag = sidecar_enabled(rc)
    return None if flag is None else bool(flag)


def tilt_from_vertical(ns: list[dict[str, Any]]) -> np.ndarray:
    """Nose angle from vertical, degrees, as the firmware's tilt latch computes it.

    cos(tilt) is the nose's up component: the attitude frame is NED, so it is
    minus the third row of the body-X column (main.cpp, the flight stabilization tilt gate).
    """
    q0, q1, q2, q3 = (get_array(ns, k) for k in ("q0", "q1", "q2", "q3"))
    nose_up = np.clip(-2.0 * (q1 * q3 - q0 * q2), -1.0, 1.0)
    return np.degrees(np.arccos(nose_up))


def reasons(frame: dict[str, Any], before_engage: bool = False) -> list[str]:
    """A status frame's reasons, in words, most explanatory first."""
    words = {**dict(_REASONS), **(_BEFORE_ENGAGE if before_engage else {})}
    return [words[key] for key, _ in _REASONS if frame.get(key)]


def segments(t: np.ndarray, gap_s: float = _SEGMENT_GAP_S) -> list[tuple[float, float]]:
    """(start, end) of each unbroken run of steering frames."""
    if t.size == 0:
        return []
    breaks = np.flatnonzero(np.diff(t) > gap_s)
    starts = np.r_[0, breaks + 1]
    ends = np.r_[breaks, t.size - 1]
    return [(float(t[a]), float(t[b])) for a, b in zip(starts, ends)]


def achieved_accel(t: np.ndarray, v: np.ndarray, grid: np.ndarray) -> np.ndarray:
    """Acceleration along one axis on `grid` (uniform, _GRID_DT_S apart), from
    velocity smoothed over _SMOOTH_S.

    Smoothed on a grid padded past both ends and then trimmed, so the moving
    average never runs off the end of the data: a zero-padded edge reads as a
    sudden step in velocity, and differentiating it puts a spike at each end.
    """
    k = max(1, int(round(_SMOOTH_S / _GRID_DT_S)))
    padded = np.r_[grid[0] - _GRID_DT_S * np.arange(k, 0, -1), grid,
                   grid[-1] + _GRID_DT_S * np.arange(1, k + 1)]
    vs = np.convolve(np.interp(padded, t, v), np.ones(k) / k, mode="same")
    return np.gradient(vs, padded)[k:-k]


def response_fit(t_ns, e_vel, n_vel, tg, a_e, a_n, start: float, end: float
                 ) -> Optional[dict[str, float]]:
    """How the rocket's horizontal acceleration followed the command.

    Both axes are fitted together, each about its own mean: drag on the
    horizontal velocity is a slow offset, not a response. Returns the lag with
    the best correlation, the achieved/commanded gain at that lag, and r; or
    None when the window is too short or the command too flat to fit.
    """
    start += _LAG_MAX_S
    if end - start < _FIT_MIN_S:
        return None
    pad = 3 * _SMOOTH_S
    grid = np.arange(start - pad, end + pad, _GRID_DT_S)
    inside = (grid >= start) & (grid <= end)
    got_e = achieved_accel(t_ns, e_vel, grid)[inside]
    got_n = achieved_accel(t_ns, n_vel, grid)[inside]
    got = np.r_[got_e - got_e.mean(), got_n - got_n.mean()]
    best: Optional[dict[str, float]] = None
    for lag in np.arange(0.0, _LAG_MAX_S + 1e-9, _LAG_STEP_S):
        ce = np.interp(grid[inside] - lag, tg, a_e)
        cn = np.interp(grid[inside] - lag, tg, a_n)
        cmd = np.r_[ce - ce.mean(), cn - cn.mean()]
        if np.std(cmd) < _FIT_MIN_CMD_STD or np.std(got) == 0:
            continue
        r = float(np.corrcoef(cmd, got)[0, 1])
        if best is None or r > best["r"]:
            best = {"lag_s": float(lag), "gain": float(cmd @ got / (cmd @ cmd)), "r": r,
                    "window_s": float(end - start)}
    return best


def _hline(y: float) -> dict[str, Any]:
    return {"type": "line", "xref": "paper", "x0": 0, "x1": 1, "yref": "y",
            "y0": y, "y1": y, "line": {"color": "#999", "width": 1, "dash": "dot"}}


def _band(x0: float, x1: float) -> dict[str, Any]:
    """The steering window, shaded behind the data."""
    return {"type": "rect", "xref": "x", "yref": "paper", "x0": x0, "x1": x1,
            "y0": 0, "y1": 1, "fillcolor": COLORS[2], "opacity": 0.08,
            "line": {"width": 0}, "layer": "below"}


def _add_shapes(spec: Optional[dict], shapes: list[dict]) -> None:
    if spec:
        spec["layout"].setdefault("shapes", []).extend(shapes)


def _at(t_query: float, t: np.ndarray, y: np.ndarray) -> float:
    return float(np.interp(t_query, t, y))


def _when(flight: Flight, t: float, launch: float) -> str:
    phase = phase_at(flight, t)
    return f"T+{t - launch:.2f} s" + (f", {phase}" if phase else "")


def analyze(flight: Flight) -> AnalysisResult:
    result = AnalysisResult(name="flight_stabilization", title="Flight Stabilization")
    frames = flight.records.get("FlightStabilization") or []
    enabled = _enabled(flight)
    if not frames and not enabled:
        return result   # not a flight stabilization flight: no section

    t0 = flight.t0_us
    ns = flight.records.get("NonSensor") or []
    if not frames:
        result.warnings.append(
            "Flight stabilization was enabled, but the log holds no flight stabilization frames: it never "
            "steered, and nothing in the log says why. Firmware that streams the "
            "flight stabilization status frames records the reason.")
        return result
    if t0 is None or not ns or "q0" not in ns[0]:
        result.warnings.append("No attitude or position records to align flight stabilization with.")
        return result

    ev = markers(flight)
    launch = ev["launch"]
    if launch is None:
        result.warnings.append("No launch in the log, so nothing to measure flight stabilization from.")
        return result

    # ── Series ──
    tg_all = (get_array(frames, "time_us") - t0) / 1e6
    order = np.argsort(tg_all, kind="stable")
    frames = [frames[i] for i in order]
    tg_all = tg_all[order]
    active = np.array([bool(f.get("active", True)) for f in frames])
    steer = [f for f, a in zip(frames, active) if a]
    status = [(t, f) for t, f, a in zip(tg_all, frames, active) if not a]
    tg = tg_all[active]

    t_ns = (get_array(ns, "time_us") - t0) / 1e6
    o = np.argsort(t_ns, kind="stable")
    ns = [ns[i] for i in o]
    t_ns = t_ns[o]
    tilt = tilt_from_vertical(ns)
    e_vel, n_vel, u_vel = (get_array(ns, k) for k in ("e_vel", "n_vel", "u_vel"))
    speed = np.sqrt(e_vel ** 2 + n_vel ** 2 + u_vel ** 2)
    h_speed = np.hypot(e_vel, n_vel)
    e_pos = get_array(ns, "e_pos") - _at(launch, t_ns, get_array(ns, "e_pos"))
    n_pos = get_array(ns, "n_pos") - _at(launch, t_ns, get_array(ns, "n_pos"))
    height = get_array(ns, "u_pos") - _at(launch, t_ns, get_array(ns, "u_pos"))
    dist = np.hypot(e_pos, n_pos)

    settings, _ = flight_settings.from_flight(flight)
    settings = settings or {}
    cfg_snapshot, _ = config_report.from_flight(flight)
    station_keep = bool(settings.get("flight_stabilization_station_keep"))
    tgt_src = settings.get("guid_tgt_src")
    aim = (0.0, 0.0)
    if tgt_src not in (None, 0):
        aim = (float(settings.get("guid_tgt_e_m") or 0.0), float(settings.get("guid_tgt_n_m") or 0.0))
    if station_keep:
        mode = "Station-keeping over the pad"
    elif aim == (0.0, 0.0):
        mode = "Proportional navigation, aim point over the pad"
    else:
        src = flight_settings.FLIGHT_STABILIZATION_TARGET_SOURCES.get(tgt_src, f"source {tgt_src}")
        mode = (f"Proportional navigation, aim point {aim[0]:+.0f} m E, {aim[1]:+.0f} m N "
                f"of the pad ({src.replace('_', ' ')})")

    # Status frames from launch on: on the pad they say only "not launched".
    flown = [(t, f) for t, f in status if t >= launch - 0.05]
    end_of_interest = next((ev[k] for k in ("ejection", "apogee") if ev.get(k) is not None),
                           float(t_ns[-1]))

    steering: list[tuple[str, Any]] = [("Mode", mode)]
    attitude: list[tuple[str, Any]] = []
    fins: list[tuple[str, Any]] = []
    position: list[tuple[str, Any]] = []
    response: list[tuple[str, Any]] = []

    if not steer:
        seen = []
        for _, f in flown:
            for r in reasons(f):
                if r not in seen:
                    seen.append(r)
        result.warnings.append(
            "Flight stabilization was enabled but never steered. Reasons the flight computer gave: "
            + (", ".join(seen) if seen else "none flagged") + ".")
        boost_end = ev["burnout"] if ev["burnout"] is not None else launch + 1.0
        boost = (t_ns >= launch) & (t_ns <= boost_end)
        if boost.any():
            attitude.append(("Max tilt under thrust", q(float(tilt[boost].max()), "°", 1)))
        latched = next((t for t, f in flown if f.get("tilt_latched")), None)
        if latched is not None:
            steering.append(("Tilt latch tripped", _when(flight, latched, launch)))
            attitude.append(("Tilt when the latch tripped", q(_at(latched, t_ns, tilt), "°", 1)))
        result.groups = [g for g in (
            {"name": "Steering", "rows": steering},
            {"name": "Tilt from vertical", "rows": attitude},
        ) if g["rows"]]
        _charts_no_steer(result, t_ns, tilt, launch, end_of_interest, ev)
        return result

    # ── Steering window ──
    segs = segments(tg)
    t_on, t_off = segs[0][0], segs[-1][1]
    steered_s = sum(b - a for a, b in segs)
    steering.append(("Engaged", _when(flight, t_on, launch)))
    steering.append(("Stopped", _when(flight, t_off, launch)))
    steering.append(("Steered for", q(steered_s, "s", 2,
                                      suffix=f" in {len(segs)} stretches" if len(segs) > 1 else "")))

    before = [r for t, f in flown if t < t_on for r in reasons(f)]
    if before:
        # The last reason before engaging is what it was waiting on.
        last = next(reasons(f, before_engage=True) for t, f in reversed(flown)
                    if t < t_on and reasons(f))
        steering.append(("Waiting on", ", ".join(last)))
    after = next((f for t, f in flown if t > t_off), None)
    if after is None:
        stop_reason = "not logged (firmware before the status frames)"
    else:
        rs = reasons(after)
        stop_reason = rs[0] if rs else (_PAST_CPA if not station_keep else "none flagged")
    steering.append(("Stopped by", stop_reason))
    steering.append(("Speed at engage", q(_at(t_on, t_ns, speed), "m/s", 1)))
    steering.append(("Speed at stop", q(_at(t_off, t_ns, speed), "m/s", 1)))
    steering.append(("Height at stop", q(_at(t_off, t_ns, height), "m", 1)))

    # ── Tilt from vertical ──
    pre = (t_ns >= launch) & (t_ns <= t_on)
    during = (t_ns >= t_on) & (t_ns <= t_off)
    tilt_pre = float(tilt[pre].max()) if pre.any() else None
    tilt_on = _at(t_on, t_ns, tilt)
    tilt_off = _at(t_off, t_ns, tilt)
    if tilt_pre is not None:
        attitude.append(("Max before engaging", q(tilt_pre, "°", 1)))
    attitude.append(("At engage", q(tilt_on, "°", 1)))
    if during.any():
        attitude.append(("Max while steering", q(float(tilt[during].max()), "°", 1)))
    attitude.append(("At stop", q(tilt_off, "°", 1)))

    # ── Fin commands ──
    has_fin = steer[0].get("pitch_fin_cmd") is not None
    a_e = get_array(steer, "accel_cmd_e")
    a_n = get_array(steer, "accel_cmd_n")
    a_mag = np.hypot(a_e, a_n)
    pitch = yaw = None
    sat_frac = None
    fin_limit = (float(cfg_snapshot["flight_stabilization"]["max_fin_deg"])
                 if cfg_snapshot is not None else DEFAULT_FIN_LIMIT_DEG)
    if has_fin:
        pitch = get_array(steer, "pitch_fin_cmd")
        yaw = get_array(steer, "yaw_fin_cmd")
        fins.append(("Pitch command", f"{pitch.min():+.1f}° to {pitch.max():+.1f}°"))
        fins.append(("Yaw command", f"{yaw.min():+.1f}° to {yaw.max():+.1f}°"))
        beyond = np.maximum(np.abs(pitch), np.abs(yaw)) > fin_limit
        sat_frac = float(beyond.mean())
        # Older logs do not record the limit; the launch config snapshot does.
        suffix = "" if cfg_snapshot is not None else " default"
        fins.append((f"Past the fin limit ({fin_limit:.0f}°{suffix})",
                     f"{100 * sat_frac:.0f}% of steering"))
    else:
        fins.append(("Pitch and yaw commands", "not logged (15-byte flight stabilization frames)"))
    fins.append(("Peak acceleration command", q(float(a_mag.max()), "m/s²", 1)))
    fins.append(("Mean acceleration command", q(float(a_mag.mean()), "m/s²", 1)))

    # Post-mix per-fin commands are recoverable only when the launch config
    # snapshot logged the fin layout and max_fin, and when the roll command is
    # present.  Older logs keep the pre-mix rows above and no Fin mixer group.
    mix = fin_mixer.reconstruct(flight) if cfg_snapshot is not None else None
    post_sat_frac = None
    fin_mixer_rows: list[tuple[str, str]] = []
    if mix is not None and mix["active"].any():
        active = mix["active"]
        post_sat_frac = float(mix["any_saturated"][active].mean())
        peaks = np.max(np.abs(mix["clamped_deg"][:, active]), axis=1)
        layout = ", ".join(
            f"fin {i + 1}: {az:g}°" for i, az in enumerate(mix["fin_azimuth_deg"]))
        fin_mixer_rows = [
            ("Fin layout", layout),
            ("Max fin limit", q(mix["max_fin_deg"], "°", 1)),
            ("Any fin at its stop", f"{100 * post_sat_frac:.0f}% of steering"),
            ("Peak per fin", ", ".join(f"fin {i + 1}: {p:.1f}°"
                                       for i, p in enumerate(peaks))),
        ]

    # ── Final actuator output (FIN_STATUS_MSG, 5 Hz) ──
    # The high-rate per-fin commands are reconstructed above from the pre-mix
    # commands + roll command + launch config snapshot.  This block shows the
    # explicit final stage the flight actually wrote: physical-clamped logical
    # command and servo pulse, plus the logged physical/mixer stop flags.
    actuator_rows: list[tuple[str, str]] = []
    fin_status = flight.records.get("FinStatus") or []
    if fin_status:
        frames = []
        for r in fin_status:
            t_fs = (r.get("time_us", 0) - t0) / 1e6
            if (t_on - 0.05 <= t_fs <= t_off + 0.05
                    and r.get("flight_stabilization_active")):
                frames.append(r)
        if frames:
            def _fin_range(i: int) -> str:
                vals = [r["fin_cmd"][i] for r in frames]
                return f"{min(vals):+.1f}°…{max(vals):+.1f}°"

            def _pulse_range(i: int) -> str:
                vals = [r["fin_pulse_us"][i] for r in frames]
                return f"{min(vals)}–{max(vals)} µs"

            phys = sum(1 for r in frames if r.get("phys_sat"))
            mixed = sum(1 for r in frames if r.get("mixer_sat_mask"))
            actuator_rows = [
                ("Frames", f"{len(frames)} in steering window"),
                ("Final fin commands",
                 ", ".join(f"fin {i + 1}: {_fin_range(i)}" for i in range(4))),
                ("Servo pulses",
                 ", ".join(f"fin {i + 1}: {_pulse_range(i)}" for i in range(4))),
                ("Physical stop", f"{100 * phys / len(frames):.0f}% of frames"),
                ("Mixer clamp (logged)", f"{100 * mixed / len(frames):.0f}% of frames"),
            ]

    # ── Position from the pad ──
    position.append(("At engage", q(_at(t_on, t_ns, dist), "m", 1)))
    if during.any():
        position.append(("Max while steering", q(float(dist[during].max()), "m", 1)))
    position.append(("At stop", q(_at(t_off, t_ns, dist), "m", 1)))
    if ev["apogee"] is not None:
        position.append(("At apogee", q(_at(ev["apogee"], t_ns, dist), "m", 1)))
    if aim != (0.0, 0.0):
        d_aim = np.hypot(e_pos - aim[0], n_pos - aim[1])
        position.append(("From the aim point at stop", q(_at(t_off, t_ns, d_aim), "m", 1)))
        if ev["apogee"] is not None:
            position.append(("From the aim point at apogee", q(_at(ev["apogee"], t_ns, d_aim), "m", 1)))
    position.append(("Drift speed at engage", q(_at(t_on, t_ns, h_speed), "m/s", 1)))
    position.append(("Drift speed at stop", q(_at(t_off, t_ns, h_speed), "m/s", 1)))

    # ── Response: commanded vs achieved horizontal acceleration, in coast ──
    coast_from = max(t_on, ev["burnout"]) if ev["burnout"] is not None else None
    fit = None
    if coast_from is not None:
        fit = response_fit(t_ns, e_vel, n_vel, tg, a_e, a_n, coast_from, t_off)
    if coast_from is None:
        response.append(("Fit", "no burnout measured, so no coast to fit"))
    elif t_off <= coast_from:
        response.append(("Fit", "no coast steering: all of it was under thrust"))
    elif fit is None:
        response.append(("Fit", f"needs {_FIT_MIN_S + _LAG_MAX_S:.1f} s of coast steering, "
                                f"had {t_off - coast_from:.1f} s"))
    elif fit["r"] < _FIT_MIN_R:
        response.append(("Fit", f"no clear response (r = {fit['r']:.2f})"))
    else:
        response.append(("Achieved ÷ commanded", f"{fit['gain']:.2f}"))
        response.append(("Lag", q(fit["lag_s"], "s", 2)))
        response.append(("Correlation", f"r = {fit['r']:.2f}"))
        response.append(("Fitted over", q(fit["window_s"], "s", 1, suffix=" of coast steering")))

    result.groups = [g for g in (
        {"name": "Steering", "rows": steering},
        {"name": "Tilt from vertical", "rows": attitude},
        {"name": "Fin commands", "rows": fins},
        {"name": "Fin mixer", "rows": fin_mixer_rows},
        {"name": "Actuator output", "rows": actuator_rows},
        {"name": "Distance from the pad", "rows": position},
        {"name": "Response", "rows": response},
    ) if g["rows"]]

    # ── Warnings ──
    if tilt_pre is not None and tilt_pre > _TILT_BEFORE_WARN_DEG:
        result.warnings.append(
            f"The rocket had tilted {tilt_pre:.0f}° from vertical before flight stabilization engaged "
            f"at T+{t_on - launch:.2f} s. Until then the fins are held neutral, so nothing "
            "corrects the turn off the rail.")
    if after is not None and after.get("tilt_latched"):
        result.warnings.append(
            f"Flight stabilization stopped at T+{t_off - launch:.2f} s when the tilt reached about "
            f"{tilt_off:.0f}° and the tilt limit latched it off for the rest of the flight.")
    warning_frac = post_sat_frac if post_sat_frac is not None else sat_frac
    if (warning_frac is not None and warning_frac >= _SAT_WARN_FRAC
            and steered_s >= _SAT_WARN_MIN_S):
        if post_sat_frac is not None:
            result.warnings.append(
                f"At least one fin was at its {fin_limit:.0f}° stop for "
                f"{100 * post_sat_frac:.0f}% of the steering, so flight stabilization got less than it "
                "asked for.")
        else:
            result.warnings.append(
                f"The pitch or yaw command was past the {fin_limit:.0f}° fin limit for "
                f"{100 * sat_frac:.0f}% of the steering, so the fins were at their stops and "
                "flight stabilization got less than it asked for.")
    if (stop_reason == _PAST_CPA and ev["apogee"] is not None and t_off < ev["apogee"] - 1.0):
        result.warnings.append(
            f"Proportional navigation passed its closest approach at T+{t_off - launch:.2f} s, "
            f"{ev['apogee'] - t_off:.1f} s before apogee. An aim point below apogee ends "
            "flight stabilization early, and the command grows sharply as the range closes.")
    rc_cmd = get_array(ns, "roll_cmd")
    if during.any() and np.all(rc_cmd[during] == 0):
        result.warnings.append(
            "The roll command reads 0 for the whole steering window. That is the log, not "
            "the fins: firmware before #1948 did not record the roll command flight stabilization flies, "
            "so the Roll section's command trace is blank here.")

    result.note = ("From the flight stabilization frames the flight computer logs while flight stabilization is enabled "
                   "in flight. The shaded band on each chart is the steering window.")

    # ── Charts ──
    x0 = launch - 0.2
    x1 = max(end_of_interest, t_off + 0.5)
    events = {k: round(v - launch, 3) for k, v in ev.items()
              if v is not None and k in ("launch", "burnout", "ejection", "apogee") and v <= x1}
    win = (t_ns >= x0) & (t_ns <= x1)
    band = _band(t_on - launch, t_off - launch)
    xs = t_ns - launch

    if has_fin:
        spec = chart(
            "chart-guid-fins", "Flight stabilization fin commands (before the mixer)",
            [trace(tg - launch, pitch, "Pitch", COLORS[3]),
             trace(tg - launch, yaw, "Yaw", COLORS[0])],
            x_title="Time since launch (s)", y_title="Fin command", y_unit="°",
            events=events, height=320)
        _add_shapes(spec, [band, _hline(DEFAULT_FIN_LIMIT_DEG), _hline(-DEFAULT_FIN_LIMIT_DEG)])
        if spec:
            spec["note"] = f"Dotted lines: the {DEFAULT_FIN_LIMIT_DEG:.0f}° default fin limit."
            result.charts.append(spec)

    spec = chart(
        "chart-guid-tilt", "Tilt from vertical",
        [trace(xs[win], tilt[win], "Tilt", COLORS[7])],
        x_title="Time since launch (s)", y_title="Tilt", y_unit="°",
        events=events, height=300)
    _add_shapes(spec, [band])
    if spec:
        result.charts.append(spec)

    # Coast steering when there is enough of it to read; under thrust the motor's
    # sideways push swamps the response and sets the axis scale.
    coast_charted = coast_from is not None and t_off - coast_from >= 0.5
    lo = coast_from - 0.1 if coast_charted else t_on - 0.2
    hi = t_off + 0.2
    grid = np.arange(lo, hi, _GRID_DT_S)
    in_cmd = (tg >= lo) & (tg <= hi)
    if grid.size > 10:
        got_e = achieved_accel(t_ns, e_vel, grid)
        got_n = achieved_accel(t_ns, n_vel, grid)
        spec = chart(
            "chart-guid-accel", "Horizontal acceleration: commanded vs achieved"
            + (", in coast" if coast_charted else ""),
            [trace(tg[in_cmd] - launch, a_e[in_cmd], "East, commanded", COLORS[0]),
             trace(grid - launch, got_e, "East, achieved", COLORS[9]),
             trace(tg[in_cmd] - launch, a_n[in_cmd], "North, commanded", COLORS[1]),
             trace(grid - launch, got_n, "North, achieved", COLORS[8])],
            x_title="Time since launch (s)", y_title="Acceleration", y_unit="m/s²",
            events={k: v for k, v in events.items() if lo - launch <= v <= hi - launch},
            height=340)
        _add_shapes(spec, [band])
        if spec:
            spec["note"] = (
                "Achieved is the filter's horizontal velocity, differentiated. "
                + ("Coast only: under thrust a tilted motor also pushes the rocket sideways."
                   if coast_charted else
                   "All of this steering was under thrust, where a tilted motor also pushes "
                   "the rocket sideways, so achieved is not a response to the command alone."))
            result.charts.append(spec)

    track = (t_ns >= launch) & (t_ns <= end_of_interest)
    seg_pre = track & (t_ns <= t_on)
    seg_on = track & during
    seg_post = track & (t_ns >= t_off)
    traces = [
        trace(e_pos[seg_pre], n_pos[seg_pre], "Before steering", COLORS[7]),
        trace(e_pos[seg_on], n_pos[seg_on], "Steering", COLORS[2]),
        trace(e_pos[seg_post], n_pos[seg_post], "After steering", COLORS[1]),
        trace([0.0], [0.0], "Pad", "#000", size=10),
    ]
    if aim != (0.0, 0.0):
        traces.append(trace([aim[0]], [aim[1]], "Aim point", COLORS[3], size=10))
    for tr in traces:
        if tr:
            tr["hovertemplate"] = f"{tr['name']}<br>E %{{x:.1f}} m, N %{{y:.1f}} m<extra></extra>"
    spec = chart(
        "chart-guid-track", "Ground track from the pad, launch to "
        + ("ejection" if ev.get("ejection") is not None else "apogee"),
        traces, x_title="East", y_title="North", x_unit="m", y_unit="m",
        equal_aspect=True, height=420)
    if spec:
        result.charts.append(spec)

    return result


def _charts_no_steer(result: AnalysisResult, t_ns, tilt, launch, end, ev) -> None:
    """A flight that never steered still has the tilt that stopped it."""
    win = (t_ns >= launch - 0.2) & (t_ns <= end)
    events = {k: round(v - launch, 3) for k, v in ev.items()
              if v is not None and k in ("launch", "burnout", "ejection", "apogee") and v <= end}
    spec = chart(
        "chart-guid-tilt", "Tilt from vertical",
        [trace(t_ns[win] - launch, tilt[win], "Tilt", COLORS[7])],
        x_title="Time since launch (s)", y_title="Tilt", y_unit="°",
        events=events, height=300)
    if spec:
        result.charts.append(spec)
