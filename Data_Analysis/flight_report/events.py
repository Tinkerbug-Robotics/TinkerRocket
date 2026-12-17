"""Measured flight events — what the vehicle did, not what it declared.

The flight computer's flags are *declarations*. Each one latches only after its
detector is confident, so it lands a little after the thing it names: on the
sample flight the launch flag is 0.20 s after the motor lit and the burnout flag
is 0.05 s after thrust ended. That lag is correct for firing a charge and wrong
for a report that quotes a burn time — a fifth of a second on a 1.5 s burn is 13
per cent.

Apogee is worse than late, because there is no single apogee flag to be late.
The log carries five: one vote each from the barometric, velocity, pitch and
GNSS detectors, plus the master that latches from them and fires the charge. The
report used to read the barometric vote — the earliest of the four — and call it
"apogee", which is how the summary card came to disagree with the flight
computer's own record by 1.15 s.

So every event here is measured from the sensor record, and every module that
needs one calls the same function. Two sections cannot then disagree about when
the rocket left the pad.

Where a flag is genuinely the best available answer it is still used, and said
so: touchdown has no distinctive signature in the accelerometer once the vehicle
is down, so `landed` is the declaration.

Everything returned is seconds since `flight.t0_us`, or None when the flight
does not contain the event. None is normal — a bench log has no launch — and
callers must render a blank rather than a guess. A launch or a burnout the log
lost is None too: a motor can light, or burn out, inside a hole in the record,
and launch_gap() and burnout_gap() say where the hole was so the blank can carry
its reason.
"""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Any, Optional

import numpy as np

_PARENT = Path(__file__).resolve().parent.parent
if str(_PARENT) not in sys.path:
    sys.path.insert(0, str(_PARENT))

from plot_flight_data_mini import get_array, pressure_to_altitude  # noqa: E402

from .imu import accel_magnitude

G = 9.80665

# Sitting on the pad the accelerometer reads 1 g plus noise. Above this it is
# being pushed by something.
_PAD_G = 1.2
# Unambiguously under thrust — used only to find the burn, never as the launch
# instant itself, which is walked back to from here.
_IGNITION_G = 2.0
# Thrust has ended when the specific force along the body's long axis turns
# negative: the air is pushing back harder than the motor pushes. The flight
# computer's burnout detector watches the same sign (BurnoutDetector.h).
_COAST_AXIAL_G = 0.0
# ...and stays there. A momentary dip mid-burn (chuffing, a stager) is not
# burnout. The flight computer waits the same 50 ms, as 50 flight-loop ticks.
_COAST_HOLD_S = 0.05
# Search the launch flag's neighbourhood rather than the whole log, so handling
# the rocket on the pad cannot be mistaken for ignition.
_LAUNCH_SEARCH_BEFORE_S = 3.0
_LAUNCH_SEARCH_AFTER_S = 1.0
# Two consecutive records further apart than this have a hole between them, not
# a sample step. First motion is interpolated between the last pad sample and
# the first one off the pad, and across a hole that is wherever a straight line
# happens to cut 1.2 g: on 2026-07-05 195028 the motor lit inside a 743 ms gap,
# and the line put first motion 37 ms after the last pad sample, where the log
# holds nothing at all. 10 ms is the card's resolution (burn time prints to
# 0.01 s), so a step up to that wide cannot move a printed figure by more than
# its last digit. The widest step a clean walk-back crosses in the flight
# archive is 4.2 ms; the two launches that fell in a gap sit in holes of 743
# and 746 ms.
#
# Burnout is interpolated the same way, between the last sample under thrust
# and the first one coasting, and holds to the same bar. On 2026-03-14 224121
# the log lost 990 ms with body X still at 8.2 g and came back at -0.35 g, and
# the line put burnout 96 per cent of the way across. The widest step a clean
# burnout crosses is 3.1 ms. The March 2026 logs also stall for 10-20 ms at a
# time, and some for longer, dozens to thousands of times a log. Those are
# holes by this bar too, but only the step a crossing sits in is tested, and no
# crossing in the archive sits in one.
_GAP_S = 0.010
# Snapshot frames read for the flight computer's own launch time. The median of
# a few, because each frame's stamp and count are taken a few ms apart.
_SNAPSHOTS_READ = 5

# An ejection charge is impulsive and violent: 38 g against a 0.2 g coast on the
# sample flight. Both bars must be cleared — an absolute floor so ordinary
# tumbling under a canopy cannot qualify, and a ratio so a quiet log cannot have
# its own noise promoted to an event.
_EJECT_MIN_G = 4.0
_EJECT_MIN_RATIO = 8.0
# The charge is dated at the peak of its own transient: the largest sample this
# soon after the first one over both bars. That peak comes 0-27 ms after it on
# every flight in the archive, and nothing larger follows for 164 ms, so any
# span from 30 to 160 ms dates every one of them the same.
_EJECT_PEAK_S = 0.05
# The charge cannot fire into the burn, and the touchdown impact is not an
# ejection. The landed flag that bounds the far end can trail touchdown by 4-6 s,
# though, so this bound alone does not keep the landing out; taking the first
# transient rather than the largest does.
_EJECT_AFTER_BURNOUT_S = 0.2
_EJECT_BEFORE_LANDING_S = 1.0
# A pyro channel's fired bit rises when its firing pulse ends, this long after
# the fire pin went high: PYRO_FIRE_DURATION_MS in the flight computer's
# config.h, 200 ms since the first firmware. See pyro_fires().
_PYRO_PULSE_S = 0.200

# Staging and air start. Pyro trigger modes 2 (seconds after launch: air start)
# and 3 (seconds after the first burnout: staging) fire a motor igniter or a
# separation charge on the way up, never after apogee (the flight computer's
# PyroAscentPolicy.h). The log's FlightSettingsData says which mode each channel
# flew. Neither is the recovery ejection, and the jolt each leaves is not the
# charge the accelerometer search looks for: a separation charge's shock clears
# both of its bars, and so does a sustainer lighting.
ASCENT_MODES = {2: "air start", 3: "staging"}
# A motor the fire lit pushes along the rocket within this long. An igniter
# lights a motor well inside it; a channel that only separates a stage, or an
# igniter that failed, never pushes at all.
_ASCENT_LIGHT_S = 2.0
# Pushing: body X over this, held this long. Under it is drag and noise, and the
# separation charge's own spike is over in well under the hold.
_ASCENT_LIT_G = 0.5
_ASCENT_LIT_HOLD_S = 0.1
# With no motor lit, the fire's own shock is over this long after it. A charge's
# transient peaks within 27 ms and rings out inside 164 ms on every flight in
# the archive (see _EJECT_PEAK_S); this is margin.
_ASCENT_SETTLE_S = 0.5

# Below this the barometer is looking at weather, not a flight. Guards the
# fallback peak: a log recorded on a bench has an argmax like any other, and
# without this it is reported as an apogee.
_MIN_FLIGHT_ALT_M = 20.0

_CACHE_KEY = "_measured_events"
_GAP_CACHE_KEY = "_launch_gap"
_BURNOUT_GAP_CACHE_KEY = "_burnout_gap"
_EJECTION_CHANNEL_KEY = "_ejection_channel"
_ASCENT_MODES_KEY = "_ascent_modes"
_ASCENT_EVENTS_KEY = "_ascent_events"
_ASCENT_TRACE_KEY = "_ascent_trace"


def _flags(recs) -> list:
    return recs.get("NonSensor") or []


def _flag_time(recs, t0_us, name: str) -> Optional[float]:
    """Seconds since t0 for the first record with `name` set."""
    for r in _flags(recs):
        if r.get(name):
            return (r["time_us"] - t0_us) / 1e6
    return None


def _snapshot_launch(recs, t0_us) -> Optional[float]:
    """The flight computer's own launch time, from its Snapshot frames.

    A Snapshot carries `flight_elapsed_ms`, counted from the moment the flight
    computer declared launch, beside a stamp on the same clock as every other
    stream. Stamp minus count is the declaration itself. It lands within 3 ms of
    the launch flag on the logs that lost nothing.
    """
    snaps = [s for s in recs.get("Snapshot") or []
             if s.get("flight_elapsed_ms") and s.get("time_us") is not None]
    if not snaps:
        return None
    return float(np.median([(s["time_us"] - t0_us) / 1e6 - s["flight_elapsed_ms"] / 1e3
                            for s in snaps[:_SNAPSHOTS_READ]]))


def declared_launch(flight) -> Optional[float]:
    """When the flight computer declared launch, in seconds since t0.

    Normally the first record with the launch flag set. But records can be lost
    on their way into the log, and when the first flagged ones are, the flag in
    the log is late by however long the hole lasted. 2026-07-05 195028 lost
    745 ms of every flight-computer stream, launch included: its first flagged
    record comes 0.47 s after the flight computer called launch, by which time
    the rocket was 7 m up and doing 24 m/s.

    So when a hole sits right before the first flagged record and the
    Snapshot's time falls inside it, the Snapshot is the answer. Everywhere else
    it is the flag: no hole, no Snapshot (firmware before it had one), or a
    Snapshot that disagrees with the log around it.
    """
    t0_us = flight.t0_us
    if t0_us is None:
        return None
    ns = _flags(flight.records)
    k = next((i for i, r in enumerate(ns) if r.get("launch")), None)
    if k is None:
        return None
    flag = (ns[k]["time_us"] - t0_us) / 1e6
    if k == 0:
        return flag
    before = (ns[k - 1]["time_us"] - t0_us) / 1e6
    if flag - before <= _GAP_S:
        return flag
    snap = _snapshot_launch(flight.records, t0_us)
    if snap is not None and before < snap < flag:
        return snap
    return flag


def _accel_series(flight) -> tuple[Optional[np.ndarray], Optional[np.ndarray], Optional[np.ndarray]]:
    """(seconds since t0, |a| in g, body X in g) from the IMU.

    |a| is the low-G part's unless that saturated anywhere in the log. Body X is
    always the low-G part's, for the reasons true_burnout gives.
    """
    recs = flight.records
    imu = recs.get("ISM6HG256") or []
    if not imu or flight.t0_us is None:
        return None, None, None
    t = (get_array(imu, "time_us") - flight.t0_us) / 1e6
    mag, _which = accel_magnitude(recs, None)
    if mag is None or not mag.size or mag.size != t.size:
        return None, None, None
    ax = get_array(imu, "low_acc_x") / G if "low_acc_x" in imu[0] else None
    return t, mag / G, ax


def _cross(t, y, i, level) -> float:
    """Time at which y crosses `level` between samples i-1 and i."""
    y0, y1 = float(y[i - 1]), float(y[i])
    if y1 == y0:
        return float(t[i])
    f = (level - y0) / (y1 - y0)
    return float(t[i - 1] + f * (float(t[i]) - float(t[i - 1])))


def _first_thrust(flight, t, g) -> Optional[int]:
    """Index of the first unambiguous thrust sample near the launch call."""
    if t is None:
        return None
    call = declared_launch(flight)
    if call is not None:
        window = (t >= call - _LAUNCH_SEARCH_BEFORE_S) & (t <= call + _LAUNCH_SEARCH_AFTER_S)
    else:
        window = np.ones(t.size, dtype=bool)
    idx = np.flatnonzero(window & (g > _IGNITION_G))
    return int(idx[0]) if idx.size else None


def _first_motion(flight, t, g) -> tuple[Optional[float], Optional[tuple[float, float]]]:
    """(first motion, the hole it fell in). At most one of the two is set."""
    i = _first_thrust(flight, t, g)
    if i is None:
        return None, None
    while i > 0 and g[i] > _PAD_G:
        i -= 1
    # Walked all the way to the start of the record and never found the pad: the
    # log begins with the vehicle already under thrust, so first motion happened
    # before anything was written down and cannot be measured. One of the bench
    # logs is like this, opening at 8.1 g.
    if i == 0 and g[0] > _PAD_G:
        return None, None
    if i + 1 >= t.size:
        return None, None
    # The pad band was left inside a hole in the log. Only this step matters: a
    # hole further up the climb, with the trace above the band on both sides,
    # does not move the crossing.
    if t[i + 1] - t[i] > _GAP_S:
        return None, (float(t[i]), float(t[i + 1]))
    return _cross(t, g, i + 1, _PAD_G), None


def true_launch(flight, t, g) -> Optional[float]:
    """First motion: the moment the accelerometer leaves the pad band.

    Found by locating an unambiguous thrust sample and walking *back* to where
    the trace left 1 g, which is the instant the motor started pushing rather
    than the instant it became obvious.

    None when the log cannot say: it opens already under thrust, or the trace
    left the pad band inside a hole in the log (see launch_gap).
    """
    return _first_motion(flight, t, g)[0]


def _burnout(flight, t, g, ax) -> tuple[Optional[float], Optional[tuple[float, float]]]:
    """(burnout, the hole it fell in). At most one of the two is set."""
    if ax is None:
        return None, None
    i0 = _first_thrust(flight, t, g)
    if i0 is None:
        return None, None
    idx = np.flatnonzero((t > t[i0]) & (ax < _COAST_AXIAL_G))
    for i in idx:
        i = int(i)
        if i == 0:
            continue
        held = (t >= t[i]) & (t <= t[i] + _COAST_HOLD_S)
        if held.any() and float(np.max(ax[held])) < _COAST_AXIAL_G:
            # Body X turned negative inside a hole in the log. Only this step
            # matters, as for first motion. A hole inside the hold is not
            # tested: the crossing before it is still a measurement, and on the
            # two logs that have one (50 ms on 224121, 71 ms on 2026-05-03
            # RolyPoly flight_recovered_4) body X is negative on both sides.
            if t[i] - t[i - 1] > _GAP_S:
                return None, (float(t[i - 1]), float(t[i]))
            return _cross(t, ax, i, _COAST_AXIAL_G), None
    return None, None


def true_burnout(flight, t, g, ax) -> Optional[float]:
    """Thrust ends: the specific force along the body's long axis turns negative
    and stays there.

    The accelerometer reads thrust minus drag, over the mass. Along the long
    axis that is positive while the motor out-pushes the air and negative once
    it does not. The flight computer's burnout detector watches exactly this,
    the low-G part's body X below zero, so the two answer one question and
    differ only in when they say so. The flag waits until the sign has held: for
    50 flight-loop ticks since #197 (2026-05-23), which puts it 40-54 ms after
    this crossing on every flight in the archive since; before that, for one
    negative sample, which puts it within 6 ms of the crossing on ten flights of
    eleven. The eleventh, 2026-05-09 Journey 75, hovered at zero for 0.1 s at
    the end of a long tail, and the flag took the first dip.

    The magnitude |a| used to be the test, against a 1 g bar, and it cannot see
    the sign. After burnout it reads drag, and drag above 1 g held it over the
    bar for seconds: 1.30 s late on the 2026-05-09 Goblin. It read a sideways
    force as thrust: 3 g across the airframe as it swung at burnout put the
    2026-05-17 54 mm Rolly Polly 0.28 s late. It read the high-G part's offset,
    and |a| comes from the high-G part on most logs: 0.43 g on X put the
    2026-05-17 65 mm RIM-66 2.81 s late. And it cut short every burn with a
    sustain or a long tail, while the motor still pushed up to 1 g net: by
    0.16-0.44 s on eight flights.

    The low-G part, never the high-G: it is the finer instrument, a sign change
    is nowhere near its rail, and the high-G part's X offset can be as large as
    the drag on a slow coast.

    Walking forward from the burn rather than back from its peak, because the
    largest accelerations in a flight are the ejection charge and the landing,
    not the motor — 38 g and 77 g against 9 g on the sample flight.

    Walking from the first unambiguous thrust sample, not from first motion,
    because the end of a burn can be in the log when its start is not:
    2026-07-05 195028 lit its motor inside a 743 ms hole and burned out 0.6 s
    after the log came back. Nothing between the two can end a burn — that
    stretch is the thrust building to 2 g — so where both are known the answer
    is the same.

    None when the log cannot say: body X turned negative inside a hole in the
    log (see burnout_gap). 2026-03-14 224121 lost 990 ms with the motor still
    at 8 g and came back coasting, so the burn ended somewhere in that second,
    and a crossing drawn across it is only where a straight line happens to
    cut zero.
    """
    return _burnout(flight, t, g, ax)[0]


def pyro_fires(flight) -> dict[int, float]:
    """{channel: when its charge was fired}, in seconds since t0, for each pyro
    channel that fired.

    Not when the log's fired bit rose. The flight computer sets that bit when
    the channel reaches Done, and it gets there only when the firing pulse ends:
    ARM goes high, FIRE follows 10 ms later and is held for 200 ms
    (servicePyroChannels in the flight computer's main.cpp). So the charge was
    fired _PYRO_PULSE_S before the bit rose. The 2026-08-29 V9 nosecone's pyro 1
    shows every step: ARM high at 41.676 s, the fire pin at 41.687 s as its
    continuity dropped, the nosecone's first jolt at 41.697 s, the charge's
    pressure on the barometer from 41.73 s, and the bit at 41.887 s.
    """
    ns = _flags(flight.records)
    if flight.t0_us is None or not ns:
        return {}
    fires: dict[int, float] = {}
    for ch in (1, 2, 3, 4):
        key = f"pyro{ch}_fired"
        if key in ns[0]:
            done = _flag_time(flight.records, flight.t0_us, key)
            if done is not None:
                fires[ch] = done - _PYRO_PULSE_S
    return fires


def ascent_modes(flight) -> dict[int, int]:
    """{channel: trigger mode} for each pyro channel the flight flew set for an
    ascent event (staging, air start), from the settings the log recorded.

    Empty when the log has no settings frame (older firmware, a bench capture)
    or no channel in an ascent mode, which leaves every other answer here as it
    was before the ascent modes existed. Cached per flight.
    """
    cached = getattr(flight, "__dict__", {}).get(_ASCENT_MODES_KEY)
    if cached is not None:
        return cached
    modes: dict[int, int] = {}
    if getattr(flight, "config", None) is not None and getattr(flight, "t0_us", None) is not None:
        from .flight_settings import from_flight

        settings, _warnings = from_flight(flight)
        for i, ch in enumerate((settings or {}).get("pyro") or []):
            if ch.get("enabled") and ch.get("mode") in ASCENT_MODES:
                modes[i + 1] = int(ch["mode"])
    if hasattr(flight, "__dict__"):
        flight.__dict__[_ASCENT_MODES_KEY] = modes
    return modes


def _recovery_fires(flight) -> dict[int, float]:
    """pyro_fires(), less the channels set for staging or air start."""
    ascent = ascent_modes(flight)
    return {ch: at for ch, at in pyro_fires(flight).items() if ch not in ascent}


def _ascent_burn(t, ax, fired: float) -> tuple[Optional[float], Optional[float]]:
    """(lit, out) for a motor an ascent fire at `fired` lit: when body X first held
    over _ASCENT_LIT_G within _ASCENT_LIGHT_S of the fire, and when it turned
    negative and held there, as true_burnout() finds the first motor's end.

    (None, None) when nothing pushed: a separation charge, or an igniter that
    did not light its motor. (lit, None) when the log ends, or loses the end in
    a hole, still under thrust. An air start fired during the first motor's burn
    reads as lit at once, and out is then the end of everything burning.
    """
    if t is None or ax is None:
        return None, None
    lit = None
    for i in np.flatnonzero((t > fired) & (t <= fired + _ASCENT_LIGHT_S) & (ax > _ASCENT_LIT_G)):
        held = (t >= t[i]) & (t <= t[i] + _ASCENT_LIT_HOLD_S)
        if float(np.min(ax[held])) > _ASCENT_LIT_G:
            lit = int(i)
            break
    if lit is None:
        return None, None
    for i in np.flatnonzero((t > t[lit]) & (ax < _COAST_AXIAL_G)):
        i = int(i)
        held = (t >= t[i]) & (t <= t[i] + _COAST_HOLD_S)
        if held.any() and float(np.max(ax[held])) < _COAST_AXIAL_G:
            if t[i] - t[i - 1] > _GAP_S:
                return float(t[lit]), None
            return float(t[lit]), _cross(t, ax, i, _COAST_AXIAL_G)
    return float(t[lit]), None


def ascent_trace(flight) -> dict[int, dict[str, Any]]:
    """What the flight computer read and decided for each staging or air-start
    channel, from the log's PyroAscentTrace records (PYRO_ASCENT_TRACE_MSG).

    {channel: {"waited_s" (when delay until began to wait, or None),
    "decided_s" (the pass it came due or was locked out), "cause"
    ("delay", "predicted_tilt", "max_delay"; None if never due), "lockout"
    (None, or the reason it never fired), "tilt_deg", "pred_tilt_deg",
    "height_m", "climb_mps" (what it read on that pass)}} for each channel
    the records show as an ascent channel. Seconds since t0. Empty for a log
    without the records (firmware before them). Cached per flight.
    """
    cached = getattr(flight, "__dict__", {}).get(_ASCENT_TRACE_KEY)
    if cached is not None:
        return cached
    out: dict[int, dict[str, Any]] = {}
    recs = (getattr(flight, "records", None) or {}).get("PyroAscentTrace") or []
    t0 = getattr(flight, "t0_us", None)
    if recs and t0 is not None:
        for r in recs:
            t = (r["time_us"] - t0) / 1e6
            for i, ch in enumerate(r["channels"]):
                if ch["phase"] == "off":
                    continue
                e = out.setdefault(i + 1, {"waited_s": None, "decided_s": None, "cause": None,
                                           "lockout": None, "tilt_deg": None, "pred_tilt_deg": None,
                                           "height_m": None, "climb_mps": None})
                if ch["phase"] == "wait_tilt" and e["waited_s"] is None:
                    e["waited_s"] = t
                if e["decided_s"] is None and ch["phase"] in ("firing", "fired", "locked_out"):
                    e.update(decided_s=t, cause=ch["cause"], lockout=ch["lockout"],
                             tilt_deg=r["tilt_deg"], pred_tilt_deg=r["pred_tilt_deg"],
                             height_m=r["height_m"], climb_mps=r["climb_mps"])
                # A channel that came due and was then locked out while it
                # waited its turn keeps its cause and takes the lockout.
                elif ch["phase"] == "locked_out" and e["lockout"] is None:
                    e["lockout"] = ch["lockout"]
    if hasattr(flight, "__dict__"):
        flight.__dict__[_ASCENT_TRACE_KEY] = out
    return out


def ascent_events(flight) -> list[dict[str, Any]]:
    """Each channel the flight flew set for staging or air start, in channel order.

    {"channel", "mode", "kind" ("staging" or "air start"), "set_s" (its delay),
    "fired" (dated as pyro_fires() dates it, or None: the flight computer held
    it), "lit" and "out" (a motor it lit, from _ascent_burn; None when nothing
    pushed), "until" (delay until as flown: {"tilt_deg", "max_s"}, or None when
    off or not logged), "trace" (ascent_trace()'s entry, or None)}. Seconds
    since t0. Empty on a flight with no ascent channel. Cached per flight.
    """
    cached = flight.__dict__.get(_ASCENT_EVENTS_KEY)
    if cached is not None:
        return cached
    modes = ascent_modes(flight)
    out: list[dict[str, Any]] = []
    if modes:
        from .flight_settings import from_flight

        settings, _warnings = from_flight(flight)
        fires = pyro_fires(flight)
        t, _g, ax = _accel_series(flight)
        flown = ((getattr(flight, "config", None) or {}).get("pyro_ascent_settings") or {}).get("channels")
        traced = ascent_trace(flight)
        for ch, mode in sorted(modes.items()):
            fired = fires.get(ch)
            lit, burned_out = _ascent_burn(t, ax, fired) if fired is not None else (None, None)
            until = None
            if flown and flown[ch - 1].get("until_tilt_deg"):
                until = {"tilt_deg": flown[ch - 1]["until_tilt_deg"], "max_s": flown[ch - 1]["until_max_s"]}
            out.append({
                "channel": ch, "mode": mode, "kind": ASCENT_MODES[mode],
                "set_s": float(settings["pyro"][ch - 1]["value"]),
                "fired": fired, "lit": lit, "out": burned_out,
                "until": until, "trace": traced.get(ch),
            })
    flight.__dict__[_ASCENT_EVENTS_KEY] = out
    return out


def _ascent_clear(flight, t, ax) -> Optional[float]:
    """When the last ascent event's jolts are over, or None with none fired.

    After a motor it lit burns out, or _ASCENT_SETTLE_S after a fire that lit
    nothing. A motor still burning when the log ends (or whose end fell in a
    hole) leaves nothing after it to search: infinity.
    """
    fires = [at for ch, at in pyro_fires(flight).items() if ch in ascent_modes(flight)]
    if not fires:
        return None
    clear = None
    for fired in fires:
        lit, burned_out = _ascent_burn(t, ax, fired)
        end = fired + _ASCENT_SETTLE_S if lit is None else (burned_out if burned_out is not None else float("inf"))
        clear = end if clear is None else max(clear, end)
    return clear


def ejection(flight, t, g, burnout: Optional[float], landed: Optional[float]) -> Optional[float]:
    """When the recovery system was first deployed: the earlier of the first pyro
    channel to fire and the charge the accelerometer finds.

    Both are looked for on every flight, because a pyro channel is not always
    the first deployment. On the 2026-08-29 V9 nosecone the drogue went out on
    motor ejection at 14.56 s, and pyro 1 fired only the main, at 41.69 s and
    229 m. Taken whenever one had fired, the pyro made the 36.75 s from burnout
    to the main a coast, and took the tilt at ejection with the airframe hanging
    under the drogue. A pyro fire is dated when its charge was fired (see
    pyro_fires), and ejection_channel() says which channel it was, when it was
    one.

    A motor ejection logs nothing, so its charge is found in the accelerometer:
    the first transient between burnout and touchdown that clears both bars.

    A channel set for staging or air start is neither (ascent_modes): its fire
    is not the ejection, and the search starts only once its jolts are over,
    after a motor it lit has burned out (_ascent_clear).

    The first, not the largest. What follows a charge can hit the airframe
    harder than the charge did: 211 g half a second after a 43 g charge on the
    2026-08-29 54 mm Rolly Polly, 63 g three seconds after a 33 g one on the
    2026-05-09 67 mm GTV, and 47-53 g twice, 12-17 m up on the way down, after a
    46 g one on the 2026-03-14 F67. The ground hits hardest of all, and the
    landed flag that closes the search can trail touchdown by 4-6 s: on five
    flights the landing was the largest transient left inside it. Taken as the
    largest, the ejection was something other than the charge on nine flights
    of 24. Taken first, it lands within 22 ms of the pressure pulse the charge
    puts on the barometer on all 23 flights that show one, and within 9 ms of
    the flight computer's own deployment flag on the three that carry it.
    """
    return _ejection(flight, t, g, burnout, landed)[0]


def _ejection(flight, t, g, burnout, landed, ax=None) -> tuple[Optional[float], Optional[int]]:
    """(ejection, the pyro channel it was, or None when the accelerometer found it).

    `ax` is body X on `t`, for finding a motor a staging or air-start fire lit;
    without it such a fire's jolts are taken to be over _ASCENT_SETTLE_S after it.
    """
    fires = _recovery_fires(flight)
    if burnout is not None:
        clear = _ascent_clear(flight, t, ax)
        if clear is not None:
            burnout = max(burnout, clear)
    charge = _charge(t, g, burnout, landed)
    if fires:
        ch = min(fires, key=fires.get)
        if charge is None or fires[ch] <= charge:
            return fires[ch], ch
    return charge, None


def _charge(t, g, burnout, landed) -> Optional[float]:
    """The first transient between burnout and touchdown that clears both bars."""
    if t is None or burnout is None:
        return None
    hi = (landed - _EJECT_BEFORE_LANDING_S) if landed is not None else float(t[-1])
    window = (t > burnout + _EJECT_AFTER_BURNOUT_S) & (t < hi)
    if not window.any():
        return None

    tw, gw = t[window], g[window]
    # Each sample over the floor is judged against the coast before it, which is
    # the quiet part; a background taken after would include the canopy ringing
    # the charge itself caused. The window's first sample has no coast before it,
    # so it is not judged at all. Against the whole window's median instead, the
    # drag at the start of a fast coast, over 4 g, could pass for the charge.
    for i in np.flatnonzero(gw >= _EJECT_MIN_G):
        i = int(i)
        if i == 0:
            continue
        background = float(np.median(gw[:i]))
        if gw[i] >= _EJECT_MIN_RATIO * max(background, 0.05):
            transient = np.flatnonzero((tw >= tw[i]) & (tw <= tw[i] + _EJECT_PEAK_S))
            return float(tw[transient[int(np.argmax(gw[transient]))]])
    return None


def gnss_vertical_zero(t, vu) -> Optional[float]:
    """Apogee from the GNSS Doppler vertical velocity crossing zero downwards.

    Gated to after the vehicle clearly ascended (vu > 10 m/s) so on-pad noise is
    skipped, with a 5-sample median to de-spike vu first.

    The finer clock of the two apogee sources when it is sane, but nothing here
    checks that it is: true_apogee holds it to the barometer's peak.
    """
    if t is None or len(t) < 6:
        return None
    half = 2
    sm = [sorted(vu[max(0, i - half):min(len(vu), i + half + 1)])[
              (min(len(vu), i + half + 1) - max(0, i - half)) // 2]
          for i in range(len(vu))]
    ascended = False
    for i in range(1, len(sm)):
        if sm[i - 1] > 10.0:
            ascended = True
        if ascended and sm[i - 1] >= 0.0 and sm[i] < 0.0:
            denom = sm[i - 1] - sm[i]
            f = (sm[i - 1] / denom) if denom else 0.0
            return float(t[i - 1] + f * (t[i] - t[i - 1]))
    return None


# A deployment charge's pressure pulse reads as altitude on the barometer: one
# 2 ms sample at +36 m (V9 nose, 2026-11-21), up to a second of +/-150 m
# (Monarch, 2026-12-13: 1340 m against ~1090 m just before the charge). Every
# use of the barometer's top skips it, from this far around each charge
# (deployment_charges): the apogee time here, the Apogee card and the Flight
# Replay (summary.clean_baro_agl, #2066).
#
# The start: the ejection marker can trail the pulse by 0.25 s. The end: most
# pulses are over within a second, but 01 Goblin WM 4in (2026-10-24) rings for
# 1.23 s and read 822 m at +1.0 s for an 811 m top. Longer costs flights whose
# charge fired before the top: at +2.0 s, Piercer Mini (2026-10-24) loses 14 m.
# Monarch's 25-sample median peaked at 13.48 s, on its charge's pulse, 1.5 s
# before the top. A top inside the cut cannot be timed by the barometer:
# Goblin WM's was flat at 14.4 s, and under its canopy the barometer came back
# 2.5 m above that at 16.4 s, so its peak comes out 2 s late.
CHARGE_SKIP_S = (-0.3, 1.25)

# How far the GNSS crossing may sit from the barometric peak and still be
# apogee. Of the 43 archived flights with both, the two agree within 0.99 s on
# 37. The GNSS falls on either side, median +0.10 s, so on these logs the
# barometer does not lag it. The other six are 1.85 s off or more, and on
# each one the GNSS is wrong. On three (V2 2026-11-01, 65 mm Roll Control
# 2026-11-21, RIM66 1.6in 2026-10-24) the crossing comes 1.4-3.2 s after the
# charge, 8-14 m below the barometer's top, while the nav filter's own
# zero-crossing agrees with the barometer within 0.12 s. On the other three
# the receiver lost the flight. Rolly Polly III 2026-06-14 read -38 m/s under
# boost and crossed at 3.2 s. Goblin WM 2026-10-24 crossed at 29.9 s. Monarch
# 2026-12-13 crossed at 118.7 s, after a 101 s hole in its fixes.
# 1.55 s is the width of the charge cut: a top hidden inside it comes out on
# one of its edges, up to that far from the truth. Widen the cut and this
# with it, but not past the bad crossings at 1.85 s.
_APOGEE_AGREE_S = 1.55


def _charges(flight, ejection: Optional[float]) -> list[float]:
    """The deployment charges, in seconds since t0, sorted.

    The measured ejection and each recovery channel's fire, merged. They are
    usually the same moment seen twice, and a dual-deploy flight has two.
    Staging and air-start fires are not recovery and are left out.
    """
    found = [ejection, *_recovery_fires(flight).values()]
    return sorted({float(c) for c in found if c is not None})


def _baro_peak(flight, launch: Optional[float], charges=()) -> Optional[float]:
    """Time of maximum barometric altitude after `launch`, with each charge's
    pulse cut out (CHARGE_SKIP_S around each of `charges`) and the rest
    median-filtered against single stray samples.

    None without a barometer, or when it saw less than _MIN_FLIGHT_ALT_M.
    """
    recs = flight.records
    baro = recs.get("BMP585") or []
    if not baro or flight.t0_us is None:
        return None
    p = get_array(baro, "pressure_pa")
    tb = (get_array(baro, "time_us") - flight.t0_us) / 1e6
    if p.size < 20:
        return None
    ground = float(np.mean(p[: min(200, p.size)]))
    alt = np.array([pressure_to_altitude(float(v), ground) for v in p])

    keep = np.ones(tb.size, dtype=bool)
    for c in charges:
        keep &= ~((tb >= c + CHARGE_SKIP_S[0]) & (tb <= c + CHARGE_SKIP_S[1]))
    tb, alt = tb[keep], alt[keep]

    k = 25
    if alt.size > k:
        pad = k // 2
        padded = np.concatenate([np.full(pad, alt[0]), alt, np.full(pad, alt[-1])])
        alt = np.array([np.median(padded[i:i + k]) for i in range(alt.size)])
    if not alt.size or float(np.max(alt)) < _MIN_FLIGHT_ALT_M:
        return None

    mask = tb > launch if launch is not None else np.ones(tb.size, dtype=bool)
    if not mask.any():
        return None
    return float(tb[mask][int(np.argmax(alt[mask]))])


def true_apogee(flight, launch: Optional[float], charges=()) -> Optional[float]:
    """The top of the trajectory, measured rather than declared.

    The GNSS Doppler's zero-crossing (gnss_vertical_zero) when it agrees with
    the barometer's peak (_baro_peak, the charges in `charges` cut out) within
    _APOGEE_AGREE_S. Otherwise it is the barometer's peak. With only one of the
    two, that one.
    """
    baro = _baro_peak(flight, launch, charges)
    gnss = flight.records.get("GNSS") or []
    if gnss and flight.t0_us is not None and "vel_u" in gnss[0]:
        tg = list((get_array(gnss, "time_us") - flight.t0_us) / 1e6)
        vu = list(get_array(gnss, "vel_u"))
        found = gnss_vertical_zero(tg, vu)
        if found is not None and (baro is None or abs(found - baro) <= _APOGEE_AGREE_S):
            return found
    return baro


def measured(flight) -> dict[str, Optional[float]]:
    """Every event this module can find, in seconds since t0. Cached per flight.

    Keys: launch, burnout, apogee, ejection, landed. A value of None means the
    flight does not contain that event — render nothing rather than a guess.
    Launch and burnout are also None when they fell in a hole in the log;
    launch_gap() and burnout_gap() say where. ejection_channel() says which pyro
    channel the ejection was, when it was one.
    """
    cached = flight.__dict__.get(_CACHE_KEY)
    if cached is not None:
        return cached

    out: dict[str, Optional[float]] = {
        "launch": None, "burnout": None, "apogee": None,
        "ejection": None, "landed": None,
    }
    if flight.t0_us is None:
        flight.__dict__[_CACHE_KEY] = out
        return out

    t, g, ax = _accel_series(flight)
    out["landed"] = _flag_time(flight.records, flight.t0_us, "alt_landed")
    out["launch"], gap = _first_motion(flight, t, g)
    out["burnout"], burnout_hole = _burnout(flight, t, g, ax)
    # A burn that ended inside a hole was over by the time the log came back, so
    # the charge is looked for from there.
    coasting = out["burnout"] if burnout_hole is None else burnout_hole[1]
    out["ejection"], channel = _ejection(flight, t, g, coasting, out["landed"], ax)
    out["apogee"] = true_apogee(flight, out["launch"], _charges(flight, out["ejection"]))

    flight.__dict__[_GAP_CACHE_KEY] = gap
    flight.__dict__[_BURNOUT_GAP_CACHE_KEY] = burnout_hole
    flight.__dict__[_EJECTION_CHANNEL_KEY] = channel
    flight.__dict__[_CACHE_KEY] = out
    return out


# How near an event a moment has to be to be called "at" it, in seconds
# (before, after). Liftoff and burnout are instants; an ejection's shock
# continues through the deployment that follows. The FC's landed flag usually
# sits on the touchdown impact itself (within 0.1 s on 16 archived flights),
# but not always: 2026-05-17 V2 flagged landed at 7.6 s and took its hardest
# knock 9.5 s later. So the touchdown window is generous, and a knock far from
# every event is called "on descent" or "after landing", never guessed at.
_AT_LIFTOFF = (0.05, 0.10)
_AT_BURNOUT = (0.05, 0.05)
_AT_EJECTION = (0.10, 1.0)
_AT_TOUCHDOWN = (3.0, 2.0)
# A staging or air-start fire: a separation charge's shock, or a motor lighting.
_AT_ASCENT_FIRE = (0.05, 0.5)


def phase_at(flight, t: float) -> Optional[str]:
    """What the rocket was doing at `t` seconds, in words a flyer uses.

    "on the pad", "at liftoff", "under thrust", "at burnout", "in coast",
    "at staging", "at air start", "at ejection", "on descent", "at touchdown"
    or "after landing" — or None when the log measured too few events to say.
    For naming where the flight's hardest knock came from: on the archived
    flights it is the touchdown or the ejection far more often than the motor.

    A flight with staging or air-start channels (ascent_events) also has their
    fires, and the burn of any motor they lit is "under thrust" with its end
    "at burnout", as the first motor's is.
    """
    ev = measured(flight)
    launch, burnout, eject, landed = ev["launch"], ev["burnout"], ev["ejection"], ev["landed"]

    def near(event, span):
        return event is not None and event - span[0] <= t <= event + span[1]

    if launch is not None and t < launch - _AT_LIFTOFF[0]:
        return "on the pad"
    if near(launch, _AT_LIFTOFF):
        return "at liftoff"
    if burnout is not None and launch is not None and t < burnout - _AT_BURNOUT[0]:
        return "under thrust"
    if near(burnout, _AT_BURNOUT):
        return "at burnout"
    for a in ascent_events(flight):
        if near(a["fired"], _AT_ASCENT_FIRE):
            return f"at {a['kind']}"
        if a["lit"] is not None and a["lit"] <= t and (a["out"] is None or t < a["out"] - _AT_BURNOUT[0]):
            return "under thrust"
        if near(a["out"], _AT_BURNOUT):
            return "at burnout"
    if near(eject, _AT_EJECTION):
        return "at ejection"
    if near(landed, _AT_TOUCHDOWN):
        return "at touchdown"
    if landed is not None and t > landed:
        return "after landing"
    if eject is not None and t > eject:
        return "on descent"
    if burnout is not None and t > burnout:
        return "in coast"
    return None


def launch_gap(flight) -> Optional[tuple[float, float]]:
    """The hole in the log that first motion fell in, or None if there was none.

    (last sample on the pad, first sample off it), in seconds since t0. When it
    is set, measured() has no launch and every figure that counts from first
    motion is blank. This is what lets a caller say why, rather than leave the
    reader to wonder what the report forgot.
    """
    measured(flight)
    return flight.__dict__.get(_GAP_CACHE_KEY)


def burnout_gap(flight) -> Optional[tuple[float, float]]:
    """The hole in the log that burnout fell in, or None if there was none.

    (last sample under thrust, first sample coasting), in seconds since t0. When
    it is set, measured() has no burnout, and burn time and coast time are
    blank. Sections that bound a window by burnout stop it at the hole's edge
    instead.
    """
    measured(flight)
    return flight.__dict__.get(_BURNOUT_GAP_CACHE_KEY)


def ejection_channel(flight) -> Optional[int]:
    """The pyro channel whose fire measured() took as the ejection, or None.

    None when the charge was found in the accelerometer, or no ejection was
    found. A channel that fired is not always the one: a pyro that fired only
    the main, after a drogue on motor ejection, is not the ejection. This is
    what lets the card say where its coast time ends.
    """
    measured(flight)
    return flight.__dict__.get(_EJECTION_CHANNEL_KEY)


def markers(flight) -> dict[str, Optional[float]]:
    """Measured events, but with the flight computer's launch call standing in
    when first motion cannot be measured.

    For anchoring, not for quoting. Chart windows and the globe's pad reference
    are all pinned to launch, and a log that opens mid-boost has no measurable
    one — which would silently widen every window to the whole record and take
    the pad datum from a second of powered flight. At chart scale the call's
    fifth of a second does not show, so it is the right answer there.

    The call is declared_launch(), not simply the first flagged record. Where
    records were lost ahead of the flag, the flag in the log is late by the
    whole hole, and on 2026-07-05 195028 it would pin every window 0.47 s into
    the boost.

    The summary card must NOT use this: a burn time started from a flag 0.2 s
    late is wrong by 13 per cent, which is the whole reason events.py exists.
    """
    out = dict(measured(flight))
    if out["launch"] is None:
        out["launch"] = declared_launch(flight)
    return out


def deployment_charges(flight) -> list[float]:
    """Every recovery charge the log shows, in seconds since t0, sorted.

    The measured ejection and each recovery channel's fire, merged: they are
    usually the same moment seen twice, and a dual-deploy flight has two.
    Staging and air-start fires are not recovery and are left out. Each one
    puts a pressure pulse on the barometer (summary.clean_baro_agl), and the
    first ends the ascent the top speed is looked for in (#2066).
    """
    return _charges(flight, measured(flight).get("ejection"))


def span(events: dict[str, Optional[float]], a: str, b: str) -> Optional[float]:
    """Seconds from event `a` to event `b`, or None if either is missing.

    Negative spans are returned as-is: a rocket really can eject before apogee,
    and hiding that would be the opposite of useful.
    """
    ta, tb = events.get(a), events.get(b)
    if ta is None or tb is None:
        return None
    return tb - ta
