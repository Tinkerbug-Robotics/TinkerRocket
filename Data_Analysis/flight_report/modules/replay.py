"""Flight Replay: a 3D re-creation of the flight, played back from the log.

The rocket flies the navigation filter's track with its logged attitude, over
satellite imagery of the field, with the motor, smoke, canopies and a live
telemetry readout. This module builds the replay's data ("spec"); the viewer is
static/flight-replay.js on three.js (vendor/three-replay.js), and the template
mounts it when the section scrolls into view.

Everything it knows about events, the ENU origin and the IMU comes from the
helpers the rest of the report uses, so the replay cannot disagree with the
page about when the rocket left the pad or where the pad was.

What it ships, and in which frame
---------------------------------
* ``nav`` — the onboard navigation filter, decimated but never resampled: every
  row is a logged sample. Position and velocity are ENU metres from the
  firmware's own frozen origin (the same one the globe section reads), and the
  attitude is the logged quaternion, body -> NED, nose on body +X. The viewer
  converts to its scene frame; this file does not reinterpret the log.
* ``alt`` — the altitude the readout shows: the barometer on the report's own
  reference, with each deployment charge's pressure pulse cut out, and the
  flown track where the barometer logged nothing (``src`` 1).
* ``accel`` — |a| and body-X specific force in G from the IMU, averaged into
  20 ms bins (the readout and the motor flame use it).
* ``gnss`` — raw receiver fixes in the same ENU frame.
* ``events`` — measured events (events.markers) plus the recovery pyro fires,
  each tagged with what the viewer should do at that moment.
* ``summary`` — apogee and max speed as the replay shows them, beside the raw
  maxima the summary card takes (#2066).
* ``rocketModel`` — the rocket's outline from its OpenRocket design, when one
  is attached (see openrocket.py); the viewer draws a generic rocket without.

Trust
-----
A nav filter that loses both the barometer and GNSS dead-reckons on the IMU and
leaves the planet within a minute (2026-12-13 Monarch: -94 km by 120 s), and
older firmware let east/north run kilometres away from GNSS while the height
stayed right. The replay must not fly that. Each nav sample is checked against
the barometer and GNSS; a run with no aiding for longer than UNAIDED_MAX_S, one
that disagrees with the barometer for longer than DISAGREE_MIN_S, or one that
sits away from the GNSS fixes for longer than HORIZ_DISAGREE_MIN_S is *not
trusted*. Its position follows the GNSS fixes and the barometer instead (a
straight line where neither logged), and ``nav.bridged`` marks those rows — the
viewer draws those stretches dashed rather than passing them off as data.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import Any, Optional

import numpy as np

_PARENT = Path(__file__).resolve().parent.parent.parent
if str(_PARENT) not in sys.path:
    sys.path.insert(0, str(_PARENT))

from plot_flight_data_mini import get_array  # noqa: E402

from ..events import _accel_series, _recovery_fires, markers
from ..flight import Flight
from ..openrocket import find_ork_for, read_ork
from ..registry import AnalysisResult
from ..summary import _baro_agl
from .globe import R_EARTH_M, _logged_reference, _pad_reference, _valid_fix

SPEC_VERSION = 1

# Replay window around the flight.
PRE_LAUNCH_S = 4.0
POST_LANDING_S = 4.0

# Decimation: keep a logged sample no closer than this to the previous kept one.
DENSE_DT_S = 0.010     # boost, coast and deployment: attitude changes fast
SPARSE_DT_S = 0.040    # on the pad and under canopy
DENSE_AFTER_DEPLOY_S = 3.0

ACCEL_BIN_S = 0.020
BARO_DT_S = 0.050

# Trust thresholds (see module docstring).
UNAIDED_MAX_S = 3.0
DISAGREE_MIN_S = 0.5
HORIZ_DISAGREE_MIN_S = 1.0
GNSS_HOLD_S = 6.0
BARO_GAP_S = 0.25
GNSS_GAP_S = 1.6

# A deployment charge's pressure pulse reads as altitude on the barometer: one
# 2 ms sample at +36 m (V9 nose, 2026-11-21), up to a second of +/-150 m
# (Monarch, 2026-12-13: 1340 m against ~1090 m just before the charge). The
# report's Apogee card takes the raw maximum, so it can be off by that much.
# The replay skips the barometer from just before each charge to a second
# after it, bridges the gap, and takes a short running median to drop single
# stray samples. A real apogee is seconds broad (falling 1 m takes 0.45 s), so
# neither costs it anything measurable.
CHARGE_SKIP_S = (-0.3, 1.0)   # the ejection marker can trail the pulse by 0.25 s
BARO_MEDIAN_S = 0.1
ALT_DT_S = 0.050

# A log that stops this soon after liftoff (a recovered fragment, a logger
# that died) has nothing to replay.
MIN_FLIGHT_S = 2.5


# ---------------------------------------------------------------------------
# small helpers

def _r(a, nd):
    """Round an array (or scalar) for JSON, NaN -> None."""
    if np.isscalar(a):
        return None if not np.isfinite(a) else round(float(a), nd)
    return [None if not np.isfinite(v) else round(float(v), nd) for v in a]


def _near(t_query: np.ndarray, t_have: np.ndarray, within: float) -> np.ndarray:
    """True where some sample of `t_have` lies within `within` s of `t_query`."""
    if t_have.size == 0:
        return np.zeros(t_query.shape, dtype=bool)
    i = np.clip(np.searchsorted(t_have, t_query), 1, t_have.size - 1)
    d = np.minimum(np.abs(t_have[i] - t_query), np.abs(t_have[i - 1] - t_query))
    if t_have.size == 1:
        d = np.abs(t_have[0] - t_query)
    return d <= within


def _runs(mask: np.ndarray) -> list[tuple[int, int]]:
    """[start, end) index pairs of each True run."""
    if not mask.any():
        return []
    m = np.concatenate(([False], mask, [False])).astype(np.int8)
    d = np.diff(m)
    return list(zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1)))


def _sustained(mask: np.ndarray, t: np.ndarray, min_s: float) -> np.ndarray:
    """Keep only True runs lasting at least `min_s` seconds."""
    out = np.zeros_like(mask)
    for a, b in _runs(mask):
        if t[b - 1] - t[a] >= min_s:
            out[a:b] = True
    return out


def _decimate(t: np.ndarray, dense: np.ndarray) -> np.ndarray:
    """Indices of logged samples to keep: spacing DENSE_DT_S where `dense`,
    SPARSE_DT_S elsewhere. First and last are always kept."""
    keep = [0]
    last = t[0]
    for i in range(1, t.size - 1):
        dt = DENSE_DT_S if dense[i] else SPARSE_DT_S
        if t[i] - last >= dt - 1e-6:
            keep.append(i)
            last = t[i]
    keep.append(t.size - 1)
    return np.asarray(keep)


def _bin_mean(t: np.ndarray, y: np.ndarray, t0: float, t1: float, dt: float):
    edges = np.arange(t0, t1 + dt, dt)
    idx = np.digitize(t, edges) - 1
    ok = (idx >= 0) & (idx < edges.size - 1) & np.isfinite(y)
    sums = np.bincount(idx[ok], weights=y[ok], minlength=edges.size - 1)
    cnts = np.bincount(idx[ok], minlength=edges.size - 1)
    with np.errstate(invalid="ignore", divide="ignore"):
        mean = sums / cnts
    centers = edges[:-1] + dt / 2
    has = cnts > 0
    return centers[has], mean[has]


def _running_median(y: np.ndarray, t: np.ndarray, width_s: float) -> np.ndarray:
    """Centred running median over about `width_s` seconds of samples."""
    if y.size < 3:
        return y.copy()
    dt = float(np.median(np.diff(t))) if t.size > 1 else 0.002
    k = max(1, int(round(width_s / max(dt, 1e-4)))) | 1
    if k <= 1 or y.size < k:
        return y.copy()
    padded = np.pad(y, k // 2, mode="edge")
    return np.median(np.lib.stride_tricks.sliding_window_view(padded, k), axis=1)


def clean_baro_agl(records, t0_us, charges, agl=None) -> Optional[tuple[np.ndarray, np.ndarray]]:
    """Barometric altitude on the report's reference (summary._baro_agl: above
    the mean of the log's first 200 samples), with each deployment charge's
    pressure pulse cut out (see CHARGE_SKIP_S) and stray samples median-filtered.
    (t, alt) sorted by t, or None without a barometer. `agl`: _baro_agl(records),
    if the caller already has it."""
    if agl is None:
        agl = _baro_agl(records)
    baro = records.get("BMP585") or []
    if agl is None or not np.size(agl) or not baro:
        return None
    rt = (get_array(baro, "time_us") - t0_us) / 1e6
    agl = np.asarray(agl, float)
    o = np.argsort(rt, kind="stable")
    rt, agl = rt[o], agl[o]
    ok = np.isfinite(agl)
    for c in charges:
        ok &= ~((rt >= c + CHARGE_SKIP_S[0]) & (rt <= c + CHARGE_SKIP_S[1]))
    if ok.sum() < 3:
        return None
    rt, agl = rt[ok], agl[ok]
    return rt, _running_median(agl, rt, BARO_MEDIAN_S)


def _roll_rate_dps(t, q0, q1, q2, q3) -> np.ndarray:
    """Rate about the body long axis (deg/s) from consecutive logged attitudes.

    omega_body = 2 * conj(q_i) (x) q_{i+1} / dt, x component. Taken from the
    filter's own quaternion so it is in the body frame by construction — no
    IMU mounting rotation to get wrong. Smoothed over ~25 ms because the log
    repeats samples (logged faster than recomputed), which differentiates to
    alternating zeros and spikes.
    """
    n = t.size
    out = np.zeros(n)
    if n < 3:
        return out
    # conj(a) * b, x component and w component
    aw, ax, ay, az = q0[:-1], -q1[:-1], -q2[:-1], -q3[:-1]
    bw, bx, by, bz = q0[1:], q1[1:], q2[1:], q3[1:]
    dw = aw * bw - ax * bx - ay * by - az * bz
    dx = aw * bx + ax * bw + ay * bz - az * by
    sign = np.where(dw < 0, -1.0, 1.0)              # shortest path
    ang = 2.0 * np.arctan2(dx * sign, np.abs(dw))   # rotation about body x
    dt = np.diff(t)
    rate = np.where(dt > 0, np.degrees(ang) / np.where(dt > 0, dt, 1), 0.0)
    mid = np.concatenate(([rate[0]], 0.5 * (rate[:-1] + rate[1:]), [rate[-1]]))
    # ~25 ms centred moving average, in samples
    med_dt = float(np.median(dt[dt > 0])) if (dt > 0).any() else 0.002
    w = max(1, int(round(0.025 / med_dt)))
    if w > 1:
        k = np.ones(w) / w
        mid = np.convolve(mid, k, mode="same")
    return mid


# ---------------------------------------------------------------------------

def build_replay(flight, ork: Any = "auto") -> dict[str, Any]:
    """The replay spec for one flight, or a spec with only `warnings` if the
    log cannot be replayed.

    `ork` is the rocket's OpenRocket design: a path or the file's bytes,
    "auto" for the one attached to the log (see ork_model.find_ork_for), or
    None for the generic model.
    """
    recs, t0 = flight.records, flight.t0_us
    warnings: list[str] = []
    spec: dict[str, Any] = {"version": SPEC_VERSION, "warnings": warnings}

    ns = recs.get("NonSensor") or []
    if t0 is None or len(ns) < 10 or not all(k in ns[0] for k in ("e_pos", "q0")):
        warnings.append("The log carries no navigation solution to replay.")
        return spec

    ev = markers(flight)
    launch = ev.get("launch")
    if launch is None:
        warnings.append("No launch in this log, so there is no flight to replay.")
        return spec

    fires_by_ch = _recovery_fires(flight)
    charges = sorted({float(c) for c in [ev.get("ejection"), *fires_by_ch.values()] if c is not None})

    t = (get_array(ns, "time_us") - t0) / 1e6
    order = np.argsort(t, kind="stable")
    t = t[order]

    def col(k):
        return get_array(ns, k)[order].astype(float)

    e, n, u = col("e_pos"), col("n_pos"), col("u_pos")
    ve, vn, vu = col("e_vel"), col("n_vel"), col("u_vel")
    q0, q1, q2, q3 = col("q0"), col("q1"), col("q2"), col("q3")
    state = col("rocket_state") if "rocket_state" in ns[0] else np.full(t.shape, np.nan)

    landed = ev.get("landed")
    if landed is not None and landed <= launch:
        landed = None                   # a "landing" before liftoff is noise
    covered = (landed if landed is not None else float(t[-1])) - launch
    if covered < MIN_FLIGHT_S:
        warnings.append(f"The log covers only {max(covered, 0):.1f} s after liftoff, "
                        "too little to replay.")
        return spec
    t_start = max(float(t[0]), launch - PRE_LAUNCH_S)
    t_end = float(t[-1]) if landed is None else min(float(t[-1]), landed + POST_LANDING_S)

    # ---- pad origin (same rules as the globe section) ----------------------
    gnss = recs.get("GNSS") or []
    t_g_all = (get_array(gnss, "time_us") - t0) / 1e6 if gnss else np.zeros(0)
    rebuilt = _pad_reference(gnss, t_g_all, launch)
    logged, ref_note = _logged_reference(recs, rebuilt)
    pad = logged[:3] if logged is not None else rebuilt
    ref_source = "logged" if logged is not None else ("reconstructed" if pad else None)

    # ---- GNSS in the nav frame -------------------------------------------
    g_t = g_e = g_n = g_u = np.zeros(0)
    if gnss and pad is not None:
        lat, lon, alt = (get_array(gnss, k).astype(float) for k in ("lat", "lon", "alt_m"))
        fix = get_array(gnss, "fix_mode") if "fix_mode" in gnss[0] else np.full(lat.shape, 3)
        ok = _valid_fix(lat, lon, alt, fix)
        radius = R_EARTH_M + pad[2]
        g_t = t_g_all[ok]
        g_n = np.radians(lat[ok] - pad[0]) * radius
        g_e = np.radians(lon[ok] - pad[1]) * radius * math.cos(math.radians(pad[0]))
        g_u = alt[ok] - pad[2]
        o = np.argsort(g_t)
        g_t, g_e, g_n, g_u = g_t[o], g_e[o], g_n[o], g_u[o]
        # A position repeated to the last digit is a receiver re-sending its
        # last solution, not a new one (#1763; the golden test log sits at
        # exactly 38, -122 throughout). It neither aids nor judges the filter.
        if g_t.size > 1:
            fresh = np.concatenate(([True], (np.diff(g_e) != 0) | (np.diff(g_n) != 0)))
            g_t, g_e, g_n, g_u = g_t[fresh], g_e[fresh], g_n[fresh], g_u[fresh]

    # ---- barometer, AGL from the pad's own pressure -----------------------
    b_t = b_alt = np.zeros(0)
    baro = recs.get("BMP585") or []
    if baro and "pressure_pa" in baro[0]:
        bt = (get_array(baro, "time_us") - t0) / 1e6
        p = get_array(baro, "pressure_pa").astype(float)
        o = np.argsort(bt)
        bt, p = bt[o], p[o]
        padwin = (bt > launch - 2.0) & (bt < launch - 0.2) & (p > 0)
        if not padwin.any():
            padwin = (bt < launch + 0.05) & (p > 0)
        if padwin.any():
            p0 = float(np.median(p[padwin]))
            good = p > 0
            for c in charges:           # deployment-charge pulses are not altitude
                good &= ~((bt >= c + CHARGE_SKIP_S[0]) & (bt <= c + CHARGE_SKIP_S[1]))
            b_t = bt[good]
            b_alt = _running_median(44330.0 * (1.0 - (p[good] / p0) ** (1.0 / 5.255)), b_t, BARO_MEDIAN_S)

    # ---- trust ------------------------------------------------------------
    has_baro = _near(t, b_t, BARO_GAP_S)
    has_gnss = _near(t, g_t, GNSS_GAP_S)
    unaided = ~has_baro & ~has_gnss
    unaided[t < launch] = False     # sitting on the pad is not "lost"
    untrusted = _sustained(unaided, t, UNAIDED_MAX_S)
    reasons: list[str] = []
    if untrusted.any():
        reasons.append("lost its barometer and GNSS aiding")

    if b_t.size:
        b_interp = np.interp(t, b_t, b_alt)
        flight_max = float(np.max(b_alt[(b_t >= launch) & (b_t <= t_end)], initial=0.0))
        thr = max(30.0, 0.15 * flight_max)
        disagree = _sustained(has_baro & (np.abs(u - b_interp) > thr) & (t >= launch), t, DISAGREE_MIN_S)
        if (disagree & ~untrusted).any():
            reasons.append("disagreed with the barometer")
        untrusted |= disagree
    if g_t.size:
        gu_interp = np.interp(t, g_t, g_u)
        gross = _sustained(~has_baro & has_gnss & (np.abs(u - gu_interp) > 150.0) & (t >= launch),
                           t, DISAGREE_MIN_S)
        if (gross & ~untrusted).any():
            reasons.append("disagreed with GNSS altitude")
        untrusted |= gross
    if g_t.size >= 3:
        # Horizontal: older firmware let the filter's east/north run away from
        # GNSS by kilometres (2026-03-22 Goblin: 59 km), sometimes before
        # liftoff (2026-05-09 Goblin: 30 km on the pad). Judge the filter at
        # each GNSS fix, allowing for GNSS noise, its lag at speed and its
        # scatter far from the pad; a sample between fixes takes the verdict of
        # the fixes on either side that are within GNSS_HOLD_S of it.
        ne_g, nn_g = np.interp(g_t, t, e), np.interp(g_t, t, n)
        dh_g = np.hypot(ne_g - g_e, nn_g - g_n)
        spd_g = np.interp(g_t, t, np.hypot(ve, vn))
        off_g = dh_g > np.maximum(60.0, 0.25 * np.hypot(g_e, g_n)) + 0.3 * np.minimum(spd_g, 150.0)
        nxt = np.clip(np.searchsorted(g_t, t), 0, g_t.size - 1)
        prv = np.clip(nxt - 1, 0, g_t.size - 1)
        prv = np.where(g_t[nxt] <= t, nxt, prv)
        off = ((off_g[prv] & (np.abs(t - g_t[prv]) <= GNSS_HOLD_S)) |
               (off_g[nxt] & (np.abs(g_t[nxt] - t) <= GNSS_HOLD_S)))
        off = _sustained(off, t, HORIZ_DISAGREE_MIN_S)
        if (off & ~untrusted).any():
            worst = float(np.max(dh_g[off_g]))
            reasons.append("disagreed with GNSS position by up to "
                           + (f"{worst / 1000:.1f} km" if worst >= 1000 else f"{worst:.0f} m"))
        untrusted |= off

    used_gnss = False
    if untrusted.any():
        e, n, u = e.copy(), n.copy(), u.copy()
        for a, b in _runs(untrusted):
            # Anchors: the trusted nav sample before, GNSS fixes inside, the
            # trusted nav sample after.
            at, ae, an, au = [], [], [], []
            if a > 0:
                at.append(t[a - 1]); ae.append(e[a - 1]); an.append(n[a - 1]); au.append(u[a - 1])
            inside = (g_t > t[a]) & (g_t < t[b - 1]) if g_t.size else np.zeros(0, bool)
            if inside.any():
                used_gnss = True
                at += list(g_t[inside]); ae += list(g_e[inside]); an += list(g_n[inside]); au += list(g_u[inside])
            if b < t.size:
                at.append(t[b]); ae.append(e[b]); an.append(n[b]); au.append(u[b])
            if not at:
                continue
            seg = slice(a, b)
            e[seg] = np.interp(t[seg], at, ae)
            n[seg] = np.interp(t[seg], at, an)
            # The barometer, where it still logs, beats any straight line.
            bu = np.interp(t[seg], at, au)
            if b_t.size:
                hb = has_baro[seg]
                bu[hb] = np.interp(t[seg][hb], b_t, b_alt)
            u[seg] = bu
        # Velocities on the bridged stretches follow the bridged positions.
        for a, b in _runs(untrusted):
            if b - a >= 2:
                seg = slice(a, b)
                ve[seg] = np.gradient(e[seg], t[seg])
                vn[seg] = np.gradient(n[seg], t[seg])
                vu[seg] = np.gradient(u[seg], t[seg])
        spans = [(round(max(float(t[a]), t_start), 2), round(min(float(t[b - 1]), t_end), 2))
                 for a, b in _runs(untrusted) if t[b - 1] >= t_start and t[a] <= t_end]
        if spans:
            spec["bridged"] = [{"from": s, "to": f} for s, f in spans]
            total = sum(f - s for s, f in spans)
            why = " and ".join(reasons) or "drifted"
            how = ("follow the GNSS fixes and the barometer instead" if used_gnss else
                   "are bridged with straight lines between the last trusted position and the next one")
            warnings.append(
                f"The navigation filter {why}, so {total:.0f} s of this flight {how}. "
                "Those stretches are drawn dashed; the rocket's exact position there is not known."
            )

    roll_rate = _roll_rate_dps(t, q0, q1, q2, q3)

    # ---- events -------------------------------------------------------------
    burnout, apogee, eject = ev.get("burnout"), ev.get("apogee"), ev.get("ejection")
    in_win = (t >= t_start) & (t <= t_end)
    # Judged on the track the replay flies: where a stretch was bridged, that is
    # the barometer and GNSS, not the filter's runaway.
    flown = in_win & (t >= launch)
    if flown.any():
        i_max = int(np.argmax(np.where(flown, u, -np.inf)))
        t_max, u_max = float(t[i_max]), float(u[i_max])
        if apogee is None or not (launch < apogee < t_end) or \
                abs(float(np.interp(apogee, t, u)) - u_max) > max(10.0, 0.1 * u_max):
            if apogee is not None:
                warnings.append(
                    f"The apogee event ({apogee:.1f} s) is not where the track "
                    f"peaks ({t_max:.1f} s); the replay marks the peak instead.")
            apogee = t_max

    events: list[dict[str, Any]] = [{"key": "launch", "label": "Liftoff", "t": launch}]
    if burnout is not None:
        events.append({"key": "burnout", "label": "Burnout", "t": burnout})
    if apogee is not None:
        events.append({"key": "apogee", "label": "Apogee", "t": apogee})

    fires = sorted((at, ch) for ch, at in fires_by_ch.items()
                   if t_start <= at <= t_end)
    if len(fires) >= 2:
        events.append({"key": "drogue", "label": f"Drogue (pyro {fires[0][1]})",
                       "t": fires[0][0], "chute": "drogue"})
        events.append({"key": "main", "label": f"Main (pyro {fires[1][1]})",
                       "t": fires[1][0], "chute": "main"})
        for at, ch in fires[2:]:
            events.append({"key": f"pyro{ch}", "label": f"Pyro {ch}", "t": at})
    elif len(fires) == 1:
        events.append({"key": "deploy", "label": f"Deploy (pyro {fires[0][1]})",
                       "t": fires[0][0], "chute": "main"})
    elif eject is not None:
        events.append({"key": "deploy", "label": "Ejection", "t": eject, "chute": "main"})
    if landed is not None:
        events.append({"key": "landed", "label": "Landing", "t": landed})
    for evd in events:
        evd["t"] = round(float(evd["t"]), 3)
    events.sort(key=lambda d: d["t"])

    # ---- decimate nav --------------------------------------------------------
    first_deploy = min((d["t"] for d in events if d.get("chute")), default=apogee or t_end)
    dense_end = max(first_deploy, apogee or first_deploy) + DENSE_AFTER_DEPLOY_S
    dense = (t >= launch - 0.5) & (t <= dense_end)
    for d in events:
        if d.get("chute"):
            dense |= (t >= d["t"] - 0.3) & (t <= d["t"] + DENSE_AFTER_DEPLOY_S)
    widx = np.flatnonzero(in_win)
    keep = widx[_decimate(t[widx], dense[widx])]
    # Keep the samples the report's headline numbers come from, so scrubbing
    # to the peak shows the same figure.
    spd = np.where(untrusted, 0.0, np.hypot(np.hypot(ve, vn), vu))
    peaks = [int(widx[np.argmax(spd[widx])]), int(widx[np.argmax(u[widx])])]
    keep = np.unique(np.concatenate([keep, peaks]))

    nav = {
        "t": _r(t[keep], 3),
        "e": _r(e[keep], 2), "n": _r(n[keep], 2), "u": _r(u[keep], 2),
        "ve": _r(ve[keep], 2), "vn": _r(vn[keep], 2), "vu": _r(vu[keep], 2),
        "qw": _r(q0[keep], 4), "qx": _r(q1[keep], 4), "qy": _r(q2[keep], 4), "qz": _r(q3[keep], 4),
        "roll": _r(roll_rate[keep], 1),
        "state": [None if not np.isfinite(s) else int(s) for s in state[keep]],
    }
    if untrusted.any():
        nav["bridged"] = [1 if untrusted[i] else 0 for i in keep]

    # ---- accel ---------------------------------------------------------------
    accel = None
    ta, g, axl = _accel_series(flight)
    if ta is not None:
        ct, cg = _bin_mean(ta, g, t_start, t_end, ACCEL_BIN_S)
        accel = {"t": _r(ct, 3), "g": _r(cg, 2)}
        if axl is not None:
            _, cax = _bin_mean(ta, axl, t_start, t_end, ACCEL_BIN_S)
            if len(cax) == len(cg):
                accel["axial"] = _r(cax, 2)

    # ---- altitude: what the HUD reads and the headline apogee -----------------
    # The barometer on the report's reference, charge pulses cut out; where the
    # barometer stops logging (Monarch, after 15.6 s), the flown track.
    summary: dict[str, Any] = {}
    raw = _baro_agl(recs)
    cb = clean_baro_agl(recs, t0, charges, agl=raw)
    if raw is not None and np.size(raw) and np.isfinite(raw).any():
        summary["reportApogeeM"] = round(float(np.nanmax(raw)), 2)
    at_ = np.arange(t_start, t_end + ALT_DT_S / 2, ALT_DT_S)
    u_launch = float(np.interp(launch, t, u))
    alt_m = np.interp(at_, t, u) - u_launch
    alt_src = np.ones(at_.shape, dtype=int)            # 1 = flown track
    if cb is not None:
        bt_c, ba_c = cb
        live = _near(at_, bt_c, BARO_GAP_S)
        # inside a cut-out charge window the barometer is bridged, not replaced
        for c in charges:
            live |= (at_ >= c + CHARGE_SKIP_S[0]) & (at_ <= c + CHARGE_SKIP_S[1]) & \
                    (at_ >= bt_c[0]) & (at_ <= bt_c[-1])
        alt_m = np.where(live, np.interp(at_, bt_c, ba_c), alt_m)
        alt_src = np.where(live, 0, alt_src)
        # the peak sample itself, not a resampled neighbour
        w = (bt_c >= t_start) & (bt_c <= t_end)
        if w.any():
            j = int(np.flatnonzero(w)[np.argmax(ba_c[w])])
            k = int(np.argmin(np.abs(at_ - bt_c[j])))
            if alt_src[k] == 0 and ba_c[j] >= alt_m[k]:
                at_[k], alt_m[k] = bt_c[j], ba_c[j]
    flown_alt = at_ >= launch
    j = int(np.argmax(np.where(flown_alt, alt_m, -np.inf)))
    summary.update(apogeeM=round(float(alt_m[j]), 2), apogeeT=round(float(at_[j]), 3),
                   apogeeSource="barometer" if alt_src[j] == 0 else "track")
    alt_out = {"t": _r(at_, 3), "m": _r(alt_m, 2)}
    if alt_src.any():
        alt_out["src"] = [int(v) for v in alt_src]
    # "Apogee" marks the top of this altitude, so jumping to it shows the headline.
    for evd in events:
        if evd["key"] == "apogee" and abs(evd["t"] - summary["apogeeT"]) < 0.5 * (t_end - launch):
            evd["t"] = summary["apogeeT"]
    events.sort(key=lambda d: d["t"])
    if "apogeeM" not in summary and gnss and "alt_m" in gnss[0]:
        ga = get_array(gnss, "alt_m").astype(float)
        if ga.size:
            summary.update(apogeeM=round(float(np.max(ga) - ga[0]), 2), apogeeSource="gnss")
    # Max speed over the flight on the trusted track. The report's card takes
    # the whole log, which picks up an unaided filter's drift (Monarch: 1509 m/s
    # under canopy against 215 m/s at burnout).
    spd_all = np.sqrt(ve ** 2 + vn ** 2 + vu ** 2)
    flying = (t >= launch) & (t <= (landed if landed is not None else t_end)) & ~untrusted
    if flying.any():
        summary["maxSpeedMps"] = round(float(np.max(spd_all[flying])), 2)
    rv = np.sqrt(sum(get_array(ns, k).astype(float) ** 2 for k in ("e_vel", "n_vel", "u_vel")))
    if rv.size:
        summary["reportMaxSpeedMps"] = round(float(np.max(rv)), 2)

    gnss_out = None
    if g_t.size:
        w = (g_t >= t_start) & (g_t <= t_end)
        if w.sum() >= 2:
            gnss_out = {"t": _r(g_t[w], 3), "e": _r(g_e[w], 2), "n": _r(g_n[w], 2), "u": _r(g_u[w], 2)}

    # ---- the rocket's outline, from an attached OpenRocket design ------------
    model = None
    if ork is not None:
        src = find_ork_for(flight.bin_path) if ork == "auto" else ork
        if src is not None:
            try:
                model = read_ork(src)
            except Exception as exc:     # a bad design must not cost the replay
                name = getattr(src, "name", None) or "the OpenRocket file"
                warnings.append(f"Could not read {name} ({exc}); the generic model is shown.")

    date = flight.date
    spec.update({
        "flight": {
            "file": flight.bin_path.stem,
            "rocket": flight.rocket_name,
            "date": date.isoformat() if date else None,
        },
        "pad": None if pad is None else {
            "lat": round(pad[0], 7), "lon": round(pad[1], 7), "mslM": round(pad[2], 1),
            "referenceSource": ref_source, "referenceNote": ref_note,
        },
        "window": [round(t_start, 3), round(t_end, 3)],
        "events": events,
        "nav": nav,
        "accel": accel,
        "alt": alt_out,
        "gnss": gnss_out,
        "summary": summary,
        "rocketModel": model,
        "frames": {
            "position": "ENU metres from the pad origin",
            "attitude": "quaternion body->NED (w,x,y,z), nose on body +X",
            "time": "seconds since the log's first record",
        },
    })
    return spec


def analyze(flight: Flight) -> AnalysisResult:
    result = AnalysisResult(name="replay", title="Flight Replay")
    # The design: one named for this flight (the CLI's --ork), else one kept
    # with the log's files.
    ork = flight.metadata.get("ork_path") or "auto"
    spec = build_replay(flight, ork=ork)
    result.warnings.extend(spec.get("warnings") or [])
    if "nav" not in spec:
        return result
    spec["id"] = "replay-flight"
    result.replays.append(spec)
    model = spec.get("rocketModel")
    if model:
        result.note = (f"The rocket is drawn from {model['file']}. Click the replay to "
                       "use the keyboard: space plays, the arrow keys step.")
    else:
        result.note = ("Drawn as a generic rocket. Keep the rocket's OpenRocket design "
                       "(.ork) with the flight's files to draw the real one. Click the "
                       "replay to use the keyboard: space plays, the arrow keys step.")
    return result
