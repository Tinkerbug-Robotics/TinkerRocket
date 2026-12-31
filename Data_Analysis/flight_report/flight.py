"""Flight data container.

Holds the file-trio (`.bin` / `.csv` / `.json`) for one flight and lazily
parses the binary on first access via `plot_flight_data_mini.parse_binary_file`.

A flight file (`.trflight`, #2210) is the same flight in one file, with its
base station logs: `Flight.from_path` unpacks one into a folder of its own and
goes on from the `.bin` in it, so everything that reads a flight reads either.
"""

from __future__ import annotations

import json
import os
import re
import sys
import tempfile
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any, Optional

# Reuse the canonical parser
_PARENT = Path(__file__).resolve().parent.parent
if str(_PARENT) not in sys.path:
    sys.path.insert(0, str(_PARENT))
from plot_flight_data_mini import parse_binary_file  # noqa: E402

from . import flight_file  # noqa: E402


# The phone apps cache a flight under the board's name plus its unit ID
# ("flight_20261024_161431__a1cae150.bin") so two boards' same-named logs stay
# apart; a file shared from a phone carries it.
_FLIGHT_STEM_RE = re.compile(r"^flight_(?:(\d{8})_(\d{6})|recovered_(\d+))(?:__[0-9a-fA-F]{1,16})?$")


# Streams timestamped against something other than the flight clock. They are
# still parsed and still charted on their own axis; they just cannot take part
# in "how long was the flight".
_FOREIGN_CLOCKS = frozenset({"LogBufferStats"})


@dataclass
class Flight:
    """One flight's on-disk artifacts + parsed records (lazy)."""

    bin_path: Path
    csv_path: Optional[Path] = None
    json_path: Optional[Path] = None

    # Facts the log cannot know, keyed by name. Nothing reads it today — its one
    # consumer, the Motor Performance section, was removed along with the entry
    # form that fed it (#750). Kept because it is the whole cost of bringing that
    # section back: the web tool's worker still populates it, so a module that
    # wants a mass has somewhere to look for one.
    metadata: dict[str, Any] = field(default_factory=dict)

    # #2210: the manifest of the flight file this flight came in, or None for
    # a loose `.bin`. It names the base station logs that are of this flight
    # and whose flight it is (radio_logs.py).
    package: Optional[dict[str, Any]] = None
    # What the reader was given: the flight file, or None for a loose `.bin`.
    # Reports and names go by it, since `bin_path` is then in a folder made to
    # unpack into.
    package_path: Optional[Path] = None
    # The rocket's name where something better than the folder's says it.
    rocket_label: Optional[str] = None
    # Things worked out once for this flight and read by more than one section.
    cache: dict[str, Any] = field(default_factory=dict, repr=False)

    # Cached parse results (populated by .load())
    _records: Optional[dict[str, list[dict[str, Any]]]] = field(default=None, repr=False)
    _stats: Optional[dict[str, Any]] = field(default=None, repr=False)
    _config: Optional[dict[str, Any]] = field(default=None, repr=False)
    _sidecar: Optional[dict[str, Any]] = field(default=None, repr=False)
    _t0_us: Optional[int] = field(default=None, repr=False)
    # Keeps the folder a flight file was unpacked into for as long as the flight.
    _unpacked: Any = field(default=None, repr=False)

    @classmethod
    def from_bin(cls, bin_path: os.PathLike[str] | str) -> "Flight":
        """Build a Flight from a .bin path; pair with .csv / .json sidecars by stem."""
        bin_path = Path(bin_path).resolve()
        stem = bin_path.stem
        parent = bin_path.parent
        csv = parent / f"{stem}.csv"
        js = parent / f"{stem}.json"
        return cls(
            bin_path=bin_path,
            csv_path=csv if csv.exists() else None,
            json_path=js if js.exists() else None,
        )

    @classmethod
    def from_package(cls, path: os.PathLike[str] | str) -> "Flight":
        """Build a Flight from a flight file (FlightFileError where it is not one).

        Its logs are written into a folder of their own, so the base station
        logs beside the `.bin` are this flight's and no other file can be
        taken for one. The rocket's design is still looked for beside the
        flight file: `<stem>.ork`, else the only `.ork` in its folder.
        """
        from .openrocket import find_ork_for

        path = Path(path).resolve()
        held = flight_file.read(path)
        folder = tempfile.TemporaryDirectory(prefix="trflight_")
        into = Path(folder.name)
        for name, data in held.files.items():
            (into / name).write_bytes(data)
        flight = cls.from_bin(into / held.log_name)
        flight.package = held.manifest
        flight.package_path = path
        flight.rocket_label = held.rocket
        flight._unpacked = folder
        ork = find_ork_for(path)
        if ork is not None:
            flight.metadata["ork_path"] = str(ork)
        return flight

    @classmethod
    def from_path(cls, path: os.PathLike[str] | str) -> "Flight":
        """A Flight from either kind of file a flight comes in."""
        return cls.from_package(path) if flight_file.is_flight_file(path) else cls.from_bin(path)

    # ---- Identity ----------------------------------------------------------
    @property
    def source_path(self) -> Path:
        """The file the reader gave: the flight file, else the `.bin`."""
        return self.package_path or self.bin_path

    @property
    def name(self) -> str:
        """Human-readable name: the rocket + filename stem."""
        return f"{self.rocket_name} / {self.bin_path.stem}"

    @property
    def rocket_name(self) -> str:
        """The rocket's name: what the flight file or the reader said, else
        the folder the flight is in."""
        if self.rocket_label and self.rocket_label.strip():
            return self.rocket_label.strip()
        return self.source_path.parent.name.strip()

    @property
    def date(self) -> Optional[datetime]:
        """Parse flight datetime from `flight_YYYYMMDD_HHMMSS.bin` filename, else None."""
        m = _FLIGHT_STEM_RE.match(self.bin_path.stem)
        if not m:
            return None
        ymd, hms, _recov = m.groups()
        if ymd and hms:
            try:
                return datetime.strptime(f"{ymd}_{hms}", "%Y%m%d_%H%M%S")
            except ValueError:
                return None
        return None

    # ---- Lazy parse --------------------------------------------------------
    def load(self) -> None:
        """Parse the binary and load the JSON sidecar (idempotent)."""
        if self._records is not None:
            return
        self._records, self._stats, self._config = parse_binary_file(str(self.bin_path))
        self._t0_us = self._compute_t0()
        if self.json_path and self.json_path.exists():
            try:
                with self.json_path.open() as f:
                    self._sidecar = json.load(f)
            except (OSError, json.JSONDecodeError) as e:
                self._sidecar = {"_parse_error": str(e)}
        else:
            self._sidecar = {}

    def _compute_t0(self) -> Optional[int]:
        if not self._records:
            return None
        t0s = []
        for recs in self._records.values():
            if recs and "time_us" in recs[0]:
                t0s.append(recs[0]["time_us"])
        return min(t0s) if t0s else None

    # ---- Accessors (auto-load) --------------------------------------------
    @property
    def records(self) -> dict[str, list[dict[str, Any]]]:
        self.load()
        assert self._records is not None
        return self._records

    @property
    def stats(self) -> dict[str, Any]:
        self.load()
        assert self._stats is not None
        return self._stats

    @property
    def config(self) -> dict[str, Any]:
        self.load()
        assert self._config is not None
        return self._config

    @property
    def sidecar(self) -> dict[str, Any]:
        """Parsed `.json` sidecar (may only contain summary metrics for older flights)."""
        self.load()
        assert self._sidecar is not None
        return self._sidecar

    @property
    def t0_us(self) -> Optional[int]:
        self.load()
        return self._t0_us

    @property
    def duration_s(self) -> Optional[float]:
        """How long the recording ran, from the sensor streams alone.

        LogBufferStats is excluded because it is not on the same clock: the out
        computer emits it against its own uptime, which on the sample flight
        runs 809-886 s while every sensor sits inside 0-78 s. Taking max-minus-min
        across all streams therefore reported 886 s for a 78-second flight — an
        eleven-fold overstatement of the headline duration.
        """
        recs = self.records
        ts = [
            r["time_us"]
            for name, sensor in recs.items()
            if name not in _FOREIGN_CLOCKS
            for r in sensor
            if "time_us" in r
        ]
        if not ts:
            return None
        return (max(ts) - min(ts)) / 1e6
