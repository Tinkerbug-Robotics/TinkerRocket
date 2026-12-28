"""Vehicle health — one verdict per subsystem, so the detail stays optional.

The detailed report already dissects battery, GNSS, logging and radio at
length. A flyer needs only to know whether anything needs attention before the
next flight, so each subsystem reduces to OK / CHECK / PROBLEM with the number
that decided it. Anything worse than OK also raises a warning, which surfaces in
the report's table of contents.
"""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Any, Optional

import numpy as np

_PARENT = Path(__file__).resolve().parent.parent.parent
if str(_PARENT) not in sys.path:
    sys.path.insert(0, str(_PARENT))

from plot_flight_data_mini import (  # noqa: E402
    PYRO_FAULT_CLIPPED_COUNTS,
    PYRO_FAULT_COUNTS_PER_A,
    PYRO_FAULT_PHASE_RELEASE,
    PYRO_FAULT_PHASE_TRIP,
    get_array,
)

from ..flight import Flight
from ..registry import AnalysisResult
from .power import chatter_in_flight

OK, CHECK, PROBLEM = "OK", "CHECK", "PROBLEM"

# A 2S LiPo or Li-ion pack: 7.4 V nominal, 6.0 V is empty and unhealthy under load.
BATT_LOW_V = 7.0
BATT_CRITICAL_V = 6.6
# A 2S LiFePO4 pack rests near 6.6 V. Low is the app's own "Do not fly" line
# (BatteryType.h, kLfpMinV); critical is where a Beetle V4's pack switch opens
# (calculated, not measured on a board).
LIFEPO4_LOW_V = 6.4
LIFEPO4_CRITICAL_V = 5.74
# Below this many satellites a fix is not trustworthy for recovery.
SATS_MIN = 6
PDOP_MAX = 5.0


def _verdict(status: str, detail: str) -> dict[str, Any]:
    return {"status": status, "detail": detail}


def _battery(recs, flight: Optional[Flight] = None) -> Optional[dict[str, Any]]:
    pw = recs.get("POWER") or []
    if not pw or "voltage" not in pw[0]:
        return None
    v = get_array(pw, "voltage")
    v = v[np.isfinite(v) & (v > 1.0)]  # drop pre-init zeros
    if not v.size:
        return None

    low = float(np.min(v))
    detail = f"{low:.2f} V lowest, {float(v[-1]):.2f} V at the end"
    # The log says when the pack is a LiFePO4 one, which has no percentage.
    lifepo4 = bool(pw[-1].get("lifepo4"))
    soc = get_array(pw, "soc")
    if lifepo4:
        detail += " · LiFePO4"
    elif soc.size:
        detail += f" · {float(soc[-1]):.0f}% charge remaining"

    if low < (LIFEPO4_CRITICAL_V if lifepo4 else BATT_CRITICAL_V):
        return _verdict(PROBLEM, detail + " — the pack sagged below a safe level under load")
    if low < (LIFEPO4_LOW_V if lifepo4 else BATT_LOW_V):
        return _verdict(CHECK, detail + " — charge before the next flight")

    # A pack can be full and still be about to disconnect. A single-sample
    # drop with no change in load is a connector losing contact under
    # vibration, which is how the 2026-08-29 av-bay computer went dark 0.45 s
    # into boost with 7.8 V on the last sample. The pack section has the
    # detail; the verdict only needs to say "look".
    if flight is not None:
        hits = chatter_in_flight(flight)
        if hits:
            worst = min(hits, key=lambda h: h["v"] - h["around"])
            return _verdict(CHECK, detail + (
                f" — but the bus dropped for a single sample {len(hits)} time"
                f"{'s' if len(hits) != 1 else ''} in flight with no load change "
                f"(to {worst['v']:.2f} V at {worst['t']:.2f} s): check the pack connector and harness"))
    return _verdict(OK, detail)


def _gnss(recs) -> Optional[dict[str, Any]]:
    g = recs.get("GNSS") or []
    if not g or "num_sats" not in g[0]:
        return None
    sats = get_array(g, "num_sats")
    fixed = sats >= SATS_MIN
    pct = 100.0 * float(np.mean(fixed)) if sats.size else 0.0

    detail = f"{int(np.max(sats))} satellites at best, usable fix for {pct:.0f}% of the log"
    if "pdop" in g[0]:
        pdop = get_array(g, "pdop")
        good = pdop[(pdop > 0) & np.isfinite(pdop)]
        if good.size:
            detail += f" · best PDOP {float(np.min(good)):.1f}"

    if pct < 50:
        return _verdict(PROBLEM, detail + " — recovery coordinates may be unreliable")
    if pct < 85:
        return _verdict(CHECK, detail)
    return _verdict(OK, detail)


def _logging(recs, stats) -> Optional[dict[str, Any]]:
    total = int(stats.get("total_frames", 0) or 0)
    if not total:
        return None
    bad = int(stats.get("bad_crc", 0) or 0)
    detail = f"{total:,} frames recorded, {bad} with a bad checksum"

    # ring_overruns is monotonic since boot and is dominated by the rolling
    # prelaunch window dropping its oldest frame on every push while the ring
    # sits at the pad cap — by design, not data loss. Only the delta after
    # logging activation means live flight frames were discarded, so measure
    # from the second sample onwards. This is the only place that reads the ring
    # counters now; the module that also did has gone, because its headline
    # "peak fill" restated a firmware constant rather than measuring anything.
    lb = recs.get("LogBufferStats") or []
    inflight_overruns = 0
    if len(lb) > 1 and "ring_overruns" in lb[0]:
        inflight_overruns = max(0, int(lb[-1]["ring_overruns"]) - int(lb[1]["ring_overruns"]))
        if inflight_overruns:
            detail += f" · {inflight_overruns:,} frames dropped in flight"

    # A handful of bad frames in a hundred thousand is flash and radio being
    # ordinary; an in-flight overrun is not.
    if inflight_overruns > 0:
        return _verdict(CHECK, detail + " — the log buffer could not keep up")
    if bad > total * 0.001:
        return _verdict(CHECK, detail + " — more corrupt frames than usual")
    return _verdict(OK, detail)


def _radio(flight) -> Optional[dict[str, Any]]:
    # #850: ground-station logs are binary now; older ones are CSV. Globbing
    # only .csv reported "no ground-station log" for every post-#850 flight —
    # a missing check that looks exactly like a check that passed.
    logs = sorted(list(flight.bin_path.parent.glob("lora_*.bin"))
                  + list(flight.bin_path.parent.glob("lora_*.csv")))
    if not logs:
        return None
    return _verdict(OK, f"telemetry captured in {len(logs)} ground-station log"
                        f"{'s' if len(logs) != 1 else ''}")


def _pyro_trips(trip_records) -> list[dict[str, Any]]:
    """Pair PYRO_FAULT_TRIP_MSG records into one entry per trip, in log order.

    Phase 1 opens a trip and phase 2 with the same trip_index closes it. A
    phase 1 with no release means the log ended (or the OC lost power) with
    consent still held low; a lone phase 2 means the opening record was lost.
    trip_index restarts at 1 every boot, so a repeated index after a release is
    a new trip, not the same one.
    """
    trips: list[dict[str, Any]] = []
    open_by_index: dict[int, dict[str, Any]] = {}
    for r in trip_records:
        idx = r["trip_index"]
        if r["phase"] == PYRO_FAULT_PHASE_TRIP:
            t = {"index": idx, "trip": r, "release": None}
            trips.append(t)
            open_by_index[idx] = t
        elif r["phase"] == PYRO_FAULT_PHASE_RELEASE:
            t = open_by_index.pop(idx, None)
            if t is None:
                t = {"index": idx, "trip": None, "release": r}
                trips.append(t)
            else:
                t["release"] = r
    return trips


def _describe_trip(t: dict[str, Any]) -> str:
    first = t["trip"] or t["release"]
    # The release carries the peak over the whole hold; the trip record only
    # the reading that crossed the limit.
    final = t["release"] or t["trip"]
    counts = max(r["peak_counts"] for r in (t["trip"], t["release"]) if r)
    if counts >= PYRO_FAULT_CLIPPED_COUNTS:
        peak = f"peak >= {PYRO_FAULT_CLIPPED_COUNTS / PYRO_FAULT_COUNTS_PER_A:.2f} A (shunt clipped)"
    else:
        peak = f"peak {counts / PYRO_FAULT_COUNTS_PER_A:.2f} A"
    # time_us is the OC's esp_timer, not the flight clock, so it cannot be
    # placed on the report's T axis; say which clock it is.
    text = (f"fault-current trip #{t['index']} at OC uptime "
            f"{first['time_us'] / 1e6:.3f} s, {peak}, during "
            f"{first['reason_name']}, detected by {first['source_name']}")
    if t["release"] is not None:
        text += f", consent held low {final['held_ms']} ms"
    else:
        text += ", no release record (consent still held low when the log ended)"
    if t["trip"] is None:
        text += " (trip record missing; release only)"
    return text


def _pyro_fault(config) -> Optional[dict[str, Any]]:
    """#1553: the OC dropped arm consent on an over-current pack draw.

    A shorted e-match or harness mid-pulse. The channel it cut off may have
    done nothing in flight, and this record is the only trace of why — so any
    trip is a PROBLEM. No records means none were logged, which on firmware
    older than #1553 proves nothing, so the check is then omitted rather than
    passed.
    """
    trips = _pyro_trips((config or {}).get("pyro_fault_trips") or [])
    if not trips:
        return None
    detail = (f"{len(trips)} pyro fault-current trip{'s' if len(trips) != 1 else ''}: "
              + "; ".join(_describe_trip(t) for t in trips)
              + " — inspect the e-matches and pyro harness for a short before the next flight")
    return _verdict(PROBLEM, detail)


# The hold-up verdicts that are advisories (holdup_policy.h): never charged,
# no reading from the sense, or a sense line that moves faster than a cap can.
HOLDUP_ADVISORY = {3, 4, 5}
# OC esp_timer is 32 bits of microseconds: it wraps every ~71.6 minutes. A
# record on the out computer's clock earlier than the one before it is a wrap
# only when the two straddle the top of the range; otherwise the OC reset.
_OC_CLOCK_SPAN = 1 << 32
_WRAP_SLACK_US = 10_000_000


def _supply_boots(recs) -> list[list[dict[str, Any]]]:
    """Split SUPPLY_STATUS_MSG records into one list per out-computer boot."""
    boots: list[list[dict[str, Any]]] = []
    prev_t = None
    for r in recs:
        t = r["time_us"]
        if prev_t is None or (t < prev_t and prev_t - t < _OC_CLOCK_SPAN - _WRAP_SLACK_US):
            boots.append([])
        boots[-1].append(r)
        prev_t = t
    return boots


def _lead(ms) -> str:
    return "just before" if ms is None else f"{ms / 1000:.1f} s before"


def _previous_run(r: dict[str, Any]) -> Optional[str]:
    """The run before a boot, if a supply line fell in it, as one sentence."""
    p = r.get("prev")
    if not p or not (p["pg_rail_falls"] or p["vbuck_ok_falls"]):
        return None
    parts = []
    if p["pg_rail_falls"]:
        parts.append(f"VBATT went off (PG_RAIL) {_lead(p['pg_rail_lead_ms'])} it ended")
    if p["vbuck_ok_falls"]:
        parts.append(f"the buck dropped (VBUCK_OK) {_lead(p['vbuck_ok_lead_ms'])} it ended")
    cap = f", V_SCAP last {p['scap_v']:.2f} V" if p["scap_v"] is not None else ""
    return (f"the out computer's run before this boot ({p['run_ms'] / 1000:.1f} s) ended in a "
            f"{r['reset_name']} reset; " + " and ".join(parts) + cap)


def _supply(config) -> Optional[dict[str, Any]]:
    """#1409: the supply lines and the hold-up cap, as the out computer logged them.

    PROBLEM when VBATT or the buck went away while the log was recording, or
    the out computer reset inside the log after a supply line fell. CHECK when
    a line fell earlier in the boot (before the log began), when the run before
    the log ended after a supply line fell, or when the hold-up verdict was an
    advisory. No records: a log from before #1409, so the check is omitted.

    The record is on the out computer's clock, so times are its uptime, not T.
    """
    recs = (config or {}).get("supply_status") or []
    if not recs:
        return None
    problems: list[str] = []
    checks: list[str] = []
    for i, boot in enumerate(_supply_boots(recs)):
        first, last = boot[0], boot[-1]
        for line, name, what in (("pg_rail", "PG_RAIL", "VBATT went off"),
                                 ("vbuck_ok", "VBUCK_OK", "the buck dropped out (running on the hold-up cap)")):
            before = first[f"{line}_falls"]
            during = last[f"{line}_falls"] - before
            if during > 0:
                at = [f"{(r['time_us'] - r[f'{line}_fall_age_ms'] * 1000) / 1e6:.3f} s"
                      for r in boot if r[f"{line}_changed"] and r[f"{line}_fall_age_ms"] is not None
                      and r[f"{line}_fall_age_ms"] < 1000]
                when = f" (OC uptime {', '.join(dict.fromkeys(at))})" if at else ""
                problems.append(f"{what} {during} time{'s' if during != 1 else ''} while the log "
                                f"was recording, {name}{when}")
            if before > 0:
                checks.append(f"{what} {before} time{'s' if before != 1 else ''} before the log "
                              f"began, {name}")
        run_before = _previous_run(first)
        if run_before is not None:
            # The first boot's run before it ended outside this log; a later
            # boot's ended inside it, mid-log.
            (problems if i > 0 else checks).append(run_before)
        elif i > 0:
            checks.append(f"the out computer reset inside the log ({first['reset_name']}); no "
                          f"supply line fell before it")
    advisories = sorted({r["holdup_name"] for r in recs if r["holdup_state"] in HOLDUP_ADVISORY})
    if advisories:
        checks.append("hold-up cap " + ", ".join(advisories))

    caps = [r["scap_v"] for r in recs if r["scap_v"] is not None]
    if caps:
        lo, hi = min(caps), max(caps)
        summary = f"V_SCAP {lo:.2f} V" if hi - lo < 0.005 else f"V_SCAP {lo:.2f}-{hi:.2f} V"
    elif any(r["scap_sensed"] for r in recs):
        summary = "no V_SCAP reading"
    else:
        summary = "no hold-up cap sense"
    wired = [n for n, k in (("PG_RAIL", "pg_rail_high"), ("VBUCK_OK", "vbuck_ok_high"))
             if recs[-1][k] is not None]
    if problems:
        return _verdict(PROBLEM, "; ".join(problems + checks) + f"; {summary}")
    if checks:
        return _verdict(CHECK, "; ".join(checks) + f"; {summary}")
    lines = (f"{' and '.join(wired)} never fell" if wired
             else "no supply line on this board's out computer")
    return _verdict(OK, f"{summary}, {lines}")


def analyze(flight: Flight) -> AnalysisResult:
    result = AnalysisResult(name="health", title="Vehicle Health")
    recs = flight.records

    checks = [
        ("Battery", _battery(recs, flight)),
        ("GNSS", _gnss(recs)),
        ("Data logging", _logging(recs, flight.stats)),
        ("Radio link", _radio(flight)),
        ("Pyro fault current", _pyro_fault(flight.config)),
        ("Supply", _supply(flight.config)),
    ]

    metrics: dict[str, str] = {}
    for name, verdict in checks:
        if verdict is None:
            continue
        metrics[name] = f"{verdict['status']} — {verdict['detail']}"
        if verdict["status"] == PROBLEM:
            result.warnings.append(f"{name}: {verdict['detail']}")
        elif verdict["status"] == CHECK:
            result.warnings.append(f"{name} needs a look: {verdict['detail']}")

    if not metrics:
        result.warnings.append("No health telemetry in this log.")
    result.metrics = metrics
    return result
