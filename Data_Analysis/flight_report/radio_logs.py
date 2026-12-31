"""Which base station logs are of this flight, and which of their rows (#2210).

A base station names its log for when it began, holds every rocket it heard,
and may hold several flights of one rocket. So a log beside a flight is not
that flight's until something says so. In order:

1. A flight file names its base station logs. The app put them together (by
   the radio frames in both logs, the flight ID, the times, or a person's own
   choice), and nothing here second-guesses it.
2. Loose files, beside a `.bin` or beside a flight file: the flight ID. A rocket from #2210 on sends a count of its own
   flights in every SLOW frame, logs the frames it sends, and the base station
   logs the frames it hears. A log with frames of this rocket carrying this
   flight's ID is this flight's; one whose frames of this rocket all carry
   other IDs is not.
3. Loose files with no ID on either side: the highest altitude the log heard
   of this rocket against the flight's own, which is what told them apart
   before there was an ID.

Whichever way a log got here, only this rocket's rows of it are charted, and
only this flight's where the rows say which flight they are of.

This flight's rows are a stretch of the log, from the pad the rocket left to
the last row of it in flight or landed, and the ID finds the stretch. The ID
alone does not say which rows: the rocket takes a flight's ID when it gets
ready to fly and sends it with its next SLOW frame, so until then its rows
carry the ID of the flight before, or none, and after the flight they keep
this one until the next. Where liftoff follows at once, as a simulated
flight's does, the pad rows and the first rows of the flight carry the earlier
ID. Taken by ID, flight 50 of 2026-12-31 lost its first five packets, and
flight 51, left with one pad row, was ranged from the middle of its own
flight: 213 m where it flew 406 m.
"""

from __future__ import annotations

import struct
import sys
from collections import Counter
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Optional

_PARENT = Path(__file__).resolve().parent.parent
if str(_PARENT) not in sys.path:
    sys.path.insert(0, str(_PARENT))

# How far the telemetered peak may sit from the flight's own before the log is
# judged to be of another flight. Generous, because telemetry is lossy and may
# simply miss the top: the failure being prevented is a log of another flight
# entirely, which is off by hundreds of metres, not tens.
ALTITUDE_MATCH_FRACTION = 0.35
ALTITUDE_MATCH_FLOOR_M = 30.0

# How a flight file says a log came to be on the flight (flight_file.BASES),
# and how this module says it for loose files.
# What a rocket reports once it has left the pad. Anything else is the pad.
_FLOWN = ("INFLIGHT", "LANDED")

# Pad rows that do not carry the flight's ID are its own this long before its
# liftoff. They are where the rocket stood, which the radio section measures
# range from, and a base station left on holds hours of them.
PAD_LEAD_S = 60.0

# The ID goes out with every SLOW frame, so the base station has it seconds
# after the rocket takes it. Rows in flight longer than this before the first
# one with the ID are an earlier flight's.
ID_LAG_S = 60.0

BASIS_TEXT = {
    "frames": "the app found the same radio frames in both logs",
    "id": "by the flight ID the rocket sent",
    "times": "the app put them together by when each was recorded",
    "hand": "added to the flight by hand in the app",
    "altitude": "by the altitude it heard, since neither log has a flight ID",
}


def _bs_log():
    """The shared base station log reader, imported when first needed:
    flight_report is imported from several entry points whose sys.path differs."""
    import importlib
    return importlib.import_module("bs_log")


@dataclass(frozen=True)
class Identity:
    """Whose flight this is on the radio. None and empty: not known."""

    network_id: Optional[int] = None
    rocket_id: Optional[int] = None
    flight_ids: frozenset = frozenset()
    source: str = ""                  # "log", "flight file", "summary" or ""

    @property
    def known(self) -> bool:
        return self.rocket_id is not None


@dataclass(frozen=True)
class BaseLog:
    path: Path
    basis: str                        # a key of BASIS_TEXT


def _whole(v: Any) -> Optional[int]:
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        return None
    return int(v) if v == int(v) else None


def _from_frames(frames: list[bytes]) -> Identity:
    """From the frames the rocket recorded as sent."""
    bs = _bs_log()
    who: Counter = Counter()
    ids: set[int] = set()
    for f in frames:
        if len(f) < bs.LORA_HDR_LEN:
            continue
        nid, rid, _nch, _seq, ver_type, _flags = struct.unpack_from(bs.FMT_LORA_HDR, f, 0)
        version, kind = ver_type >> 4, ver_type & 0x0F
        if not bs.telemetry_len_ok(version, kind, len(f)):
            continue
        who[(nid, rid)] += 1
        if kind == bs.LORA_FRAME_SLOW and len(f) == bs.SIZE_OF_LORA_SLOW:
            (fid,) = struct.unpack_from("<H", f, bs.LORA_HDR_LEN + 18)
            if fid:
                ids.add(fid)
    if not who:
        return Identity()
    (nid, rid), _ = who.most_common(1)[0]
    return Identity(network_id=nid, rocket_id=rid, flight_ids=frozenset(ids), source="log")


def _from_summary(sidecar: dict[str, Any]) -> Identity:
    """From the app's summary of the flight (`radio` is its reading of the
    frames, `source` what the rocket's own list said of the file)."""
    radio = sidecar.get("radio") if isinstance(sidecar.get("radio"), dict) else {}
    source = sidecar.get("source") if isinstance(sidecar.get("source"), dict) else {}
    ids = {i for i in (_whole(v) for v in (radio.get("flight_ids") or [])) if i}
    listed = _whole(source.get("flight_id"))
    if listed:
        ids.add(listed)
    nid = _whole(radio.get("network_id"))
    rid = _whole(radio.get("rocket_id"))
    if nid is None:
        nid = _whole(source.get("network_id"))
    if rid is None:
        rid = _whole(source.get("rocket_id"))
    if nid is None and rid is None and not ids:
        return Identity()
    return Identity(network_id=nid, rocket_id=rid, flight_ids=frozenset(ids), source="summary")


def _from_package(manifest: Optional[dict[str, Any]]) -> Identity:
    flight = (manifest or {}).get("flight")
    if not isinstance(flight, dict):
        return Identity()
    nid, rid, fid = (_whole(flight.get(k)) for k in ("network_id", "rocket_id", "flight_id"))
    if nid is None and rid is None and not fid:
        return Identity()
    return Identity(network_id=nid, rocket_id=rid,
                    flight_ids=frozenset({fid} if fid else ()), source="flight file")


def identity(flight) -> Identity:
    """Which rocket, on which network, on which flight of its own.

    The log's own frames first: the file is the record, and the flight file
    and the summary are the app's reading of it. They fill in what a log from
    before the frames were recorded cannot say.
    """
    cached = flight.cache.get("radio_identity")
    if cached is not None:
        return cached
    found = _from_frames(flight.config.get("lora_frames") or [])
    for other in (_from_package(flight.package), _from_summary(flight.sidecar)):
        if not other.source:
            continue
        found = Identity(
            network_id=found.network_id if found.network_id is not None else other.network_id,
            rocket_id=found.rocket_id if found.rocket_id is not None else other.rocket_id,
            flight_ids=found.flight_ids or other.flight_ids,
            source=found.source or other.source)
    flight.cache["radio_identity"] = found
    return found


def _rows(flight, path: Path) -> Optional[list[dict[str, Any]]]:
    """A base station log's rows, read once for a flight. None: unreadable."""
    store = flight.cache.setdefault("base_log_rows", {})
    if path not in store:
        try:
            # #850: through bs_log, NOT pd.read_csv. Base station logs are
            # binary, and read_csv on one throws.
            rows, _events, _fmt = _bs_log().read_bs_log(path)
            store[path] = rows
        except Exception:
            store[path] = None
    return store[path]


def _num(row: dict[str, Any], key: str) -> Optional[int]:
    v = row.get(key)
    try:
        return None if v is None or v == "" else int(v)
    except (TypeError, ValueError):
        return None


def _of_rocket(rows: list[dict[str, Any]], who: Identity) -> Optional[list[dict[str, Any]]]:
    """This rocket's rows. None: the rows do not say which rocket they are of
    (a log from before the column), or the flight does not say which it is."""
    if not who.known or not any(_num(r, "rocket_id") is not None for r in rows):
        return None
    out = []
    for r in rows:
        if _num(r, "rocket_id") != who.rocket_id:
            continue
        nid = _num(r, "network_id")
        if who.network_id is not None and nid is not None and nid != who.network_id:
            continue
        out.append(r)
    return out


def _time_s(row: dict[str, Any]) -> Optional[float]:
    """When the base station heard the row, on its own clock."""
    v = row.get("time_ms")
    try:
        return None if v is None or v == "" else float(v) / 1000.0
    except (TypeError, ValueError):
        return None


def _within(earlier: Optional[float], later: Optional[float], limit_s: float) -> bool:
    """No more than `limit_s` apart. A row with no time is not."""
    return earlier is not None and later is not None and later - earlier <= limit_s


def _of_flight(mine: list[dict[str, Any]], ids: frozenset) -> Optional[list[dict[str, Any]]]:
    """This flight's rows of this rocket's: each stretch of the log in which it
    was heard in flight or landed under one of `ids`, from the pad it left to
    the last such row. None: no row carries one of `ids`.

    A stretch is the rows on the pad and then the rows in flight or landed,
    up to the next row on the pad. Of the stretch a flight was heard in:

    - the pad rows that carry its ID, and those of the last PAD_LEAD_S before
      liftoff whatever they carry;
    - the rows in flight from the liftoff on, where the liftoff was heard (a
      pad row comes straight before) and the ID came within ID_LAG_S of it.
      Otherwise from the first row with the ID: two flights with nothing
      heard between them are told apart by the ID alone;
    - up to the last row in flight or landed with its ID. The pad rows after
      that are the next flight's, though they still carry this ID.

    A flight heard under its ID on the pad only keeps the rows with its ID.
    """
    named = {i for i, r in enumerate(mine) if _num(r, "flight_id") in ids}
    if not named:
        return None
    flown = [r.get("state") in _FLOWN for r in mine]
    keep: list[int] = []
    i, n = 0, len(mine)
    while i < n:
        pad_from = i
        while i < n and not flown[i]:
            i += 1
        air_from = i
        while i < n and flown[i]:
            i += 1
        of_it = [k for k in range(air_from, i) if k in named]
        if not of_it:
            continue
        start = of_it[0]
        liftoff = _time_s(mine[air_from])
        if start > air_from and air_from > pad_from and _within(liftoff, _time_s(mine[start]), ID_LAG_S):
            start = air_from
        from_liftoff = start == air_from
        keep += [k for k in range(pad_from, air_from)
                 if k in named or (from_liftoff and _within(_time_s(mine[k]), liftoff, PAD_LEAD_S))]
        keep += range(start, of_it[-1] + 1)
    return [mine[k] for k in (keep or sorted(named))]


def _altitude_agrees(rows: list[dict[str, Any]], own_peak_m: Optional[float]) -> bool:
    if own_peak_m is None:
        return True
    heard = [float(r["pressure_alt"]) for r in rows if r.get("pressure_alt") is not None]
    if not heard:
        return True
    slack = max(ALTITUDE_MATCH_FLOOR_M, ALTITUDE_MATCH_FRACTION * own_peak_m)
    return abs(max(heard) - own_peak_m) <= slack


def own_peak_m(flight) -> Optional[float]:
    """The flight's own barometric peak above the pad."""
    import numpy as np
    baro = flight.records.get("BMP585") or []
    if not baro:
        return None
    from plot_flight_data_mini import get_array, pressure_to_altitude
    p = get_array(baro, "pressure_pa")
    if not p.size:
        return None
    ground = float(np.mean(p[: min(200, p.size)]))
    return float(max(pressure_to_altitude(float(v), ground) for v in p))


def judge(rows: Optional[list[dict[str, Any]]], who: Identity,
          own_peak: Optional[float]) -> Optional[str]:
    """Whether a loose base station log is of this flight: the basis, or None
    where it is another flight's or another rocket's.

    The receiver names its file for when it began, not for the flight, and a
    field box ends the day with several flights and several logs in one
    folder. Matching on the folder alone showed every flight in
    examples/flights/ the same 150 packets from the one log beside them.
    """
    if not rows:
        return None                      # unreadable, or it heard nothing
    mine = _of_rocket(rows, who)
    if mine is None:
        return "altitude" if _altitude_agrees(rows, own_peak) else None
    if not mine:
        return None                      # it never heard this rocket
    heard_ids = {i for i in (_num(r, "flight_id") for r in mine) if i}
    if who.flight_ids and heard_ids:
        same = [r for r in mine if _num(r, "flight_id") in who.flight_ids]
        # The ID counts from 1 again on a wiped chip and wraps at 65,535, so
        # the altitude can still say no.
        return "id" if same and _altitude_agrees(same, own_peak) else None
    return "altitude" if _altitude_agrees(mine, own_peak) else None


def base_logs(flight) -> list[BaseLog]:
    """The base station logs of this flight, and how each came to be one."""
    cached = flight.cache.get("base_logs")
    if cached is not None:
        return cached
    out = []
    for entry in (flight.package or {}).get("base_logs") or []:
        path = flight.bin_path.parent / str(entry.get("log"))
        if path.is_file():
            basis = entry.get("basis")
            out.append(BaseLog(path, basis if basis in BASIS_TEXT else "hand"))
    # Loose logs, beside whichever file the reader gave. A flight file may
    # have been shared before the base station's log was fetched, and a person
    # who drops that log onto the page with it means both. One the flight file
    # already holds is not read twice.
    held = {log.path.name for log in out}
    folder = flight.source_path.parent
    # #850: base station logs are binary; older ones are CSV and still read.
    candidates = [p for p in sorted(list(folder.glob("lora_*.bin")) + list(folder.glob("lora_*.csv")))
                  if p.is_file() and p.name not in held]
    who = identity(flight)
    peak = own_peak_m(flight) if candidates else None
    for path in candidates:
        basis = judge(_rows(flight, path), who, peak)
        if basis is not None:
            out.append(BaseLog(path, basis))
    flight.cache["base_logs"] = out
    return out


def rows_of_flight(flight) -> tuple[list[dict[str, Any]], list[str]]:
    """Every row the base station logs hold of this flight, and what to tell
    the reader about how they were picked."""
    who = identity(flight)
    rows: list[dict[str, Any]] = []
    notes: list[str] = []
    for log in base_logs(flight):
        got = _rows(flight, log.path)
        if not got:
            continue
        mine = _of_rocket(got, who)
        if mine is None:
            rows += got                  # the caller keeps the rocket heard most
            continue
        if not mine:
            notes.append(
                f"{log.path.name} holds no frames from rocket {who.rocket_id}"
                + (f" on network {who.network_id}" if who.network_id is not None else "")
                + ", so the rocket it heard most is shown.")
            rows += got
            continue
        others = sorted({i for i in (_num(r, "rocket_id") for r in got)
                         if i is not None and i != who.rocket_id})
        if others:
            notes.append(
                f"{log.path.name} also heard rocket{'s' if len(others) != 1 else ''} "
                f"{', '.join(str(i) for i in others)}. These charts are of rocket "
                f"{who.rocket_id}, which this flight log is from.")
        if who.flight_ids:
            same = _of_flight(mine, who.flight_ids)
            if same is not None:
                mine = same
        rows += mine
    return rows, notes


def describe(flight) -> Optional[str]:
    """One line on which logs these are and why, or None with no log."""
    logs = base_logs(flight)
    if not logs:
        return None
    return "; ".join(f"{log.path.name} ({BASIS_TEXT[log.basis]})" for log in logs)
