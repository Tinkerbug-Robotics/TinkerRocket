"""Find flights under a path: flight_*.bin files (and their sidecars) and
flight files (.trflight, #2210)."""

from __future__ import annotations

from pathlib import Path
from typing import Iterable

from . import flight_file
from .flight import Flight


DEFAULT_DISCOVERY_ROOT = Path.home() / "Documents" / "Hobbies" / "ModelRockets" / "TestFlights"


def discover(path: Path | str | None = None) -> list[Flight]:
    """
    Walk `path` (or DEFAULT_DISCOVERY_ROOT) for `flight_*.bin` files and
    flight files.

    If `path` is a single .bin or flight file, returns a one-element list.
    Returns Flights sorted by path. A flight file whose log also lies loose
    beside it is the same flight twice, and the loose one is taken.

    Raises flight_file.FlightFileError for a single file that is not the
    flight file its name says; in a folder such a file is left out.
    """
    if path is None:
        root = DEFAULT_DISCOVERY_ROOT
    else:
        root = Path(path).expanduser().resolve()

    if not root.exists():
        return []

    if root.is_file() and flight_file.is_flight_file(root):
        return [Flight.from_package(root)]
    if root.is_file() and root.suffix == ".bin":
        return [Flight.from_bin(root)]

    found = [(p, None) for p in root.rglob("flight_*.bin") if p.is_file()]
    loose = {p for p, _ in found}
    for p in root.rglob(f"*{flight_file.EXTENSION}"):
        if not p.is_file():
            continue
        try:
            flight = Flight.from_package(p)
        except flight_file.FlightFileError:
            continue
        if p.with_name(flight.bin_path.name) not in loose:
            found.append((p, flight))
    return [flight or Flight.from_bin(p) for p, flight in sorted(found, key=lambda f: f[0])]


def filter_flights(
    flights: Iterable[Flight],
    min_size_bytes: int = 1024,
) -> list[Flight]:
    """Drop obvious junk: empty / truncated files. Reports only what was kept."""
    out = []
    for f in flights:
        try:
            if f.bin_path.stat().st_size < min_size_bytes:
                continue
        except OSError:
            continue
        out.append(f)
    return out
