"""A flight file (.trflight): one flight's logs in one file (#2210).

A zip with NO compression holding `manifest.json`, the rocket's log, its
summary where there is one, and the base station log or logs of the flight,
in that order. The apps write it when a flight is shared (FlightFile.swift,
FlightFile.kt); the analysis page and `flight_report` read it wherever they
take a `.bin`. Anyone can open one on a computer by naming it `.zip`.

The manifest says which file is which and whose flight it is:

    {
      "format": "tinkerrocket.flight",
      "version": 1,
      "made_by": "TinkerRocket iOS 1.4 (212)",
      "flight": {
        "log": "flight_20261230_101500__a1cae150.bin",
        "summary": "flight_20261230_101500__a1cae150.json",
        "rocket": "Rolly Polly",
        "network_id": 7,
        "rocket_id": 2,
        "flight_id": 41
      },
      "base_logs": [
        {"log": "lora_20261230_101000.bin", "basis": "frames"}
      ]
    }

`summary`, `rocket` and the three IDs are null where the app does not know
them. `basis` is how the app came to put the log on the flight: "frames" (the
same radio frames in both logs), "id" (the flight ID, with nothing against
it), "times", or "hand" (a person added it).

A reader takes any version whose keys it knows: later versions only add. A
change an older reader must not read gets another `format`.

`write` is the reference the apps' writers are checked against, byte for byte
(tests_cpp/fixtures/app_behavior/flight_file.json): the same flight makes the
same file on either phone, so the file a flyer gets back from the page is the
one they gave it.
"""

from __future__ import annotations

import io
import json
import struct
import zipfile
import zlib
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable, Optional, Union

EXTENSION = ".trflight"
FORMAT = "tinkerrocket.flight"
VERSION = 1
MANIFEST_NAME = "manifest.json"
BASES = ("frames", "id", "times", "hand")

# 1980-01-01 00:00:00, the earliest a zip can say: the file's bytes then
# depend on what is in it and on nothing else.
_DOS_TIME = 0
_DOS_DATE = (0 << 9) | (1 << 5) | 1
_MADE_BY = (3 << 8) | 20          # Unix, zip 2.0
_NEEDS = 20
_MODE = 0o644 << 16


class FlightFileError(ValueError):
    """Why a file is not a flight file this reader can use. `code` is the
    shared case table's; `str()` is what a flyer is told."""

    MESSAGES = {
        "not_flight_file": "This is not a flight file (.trflight), or it was cut short on the way.",
        "no_manifest": "This file has no list of what is in it that this reader knows. "
                       "It may need a newer version.",
        "missing_file": "A file this flight file lists is not in it.",
        "damaged": "A file in this flight file does not match its checksum: the file is damaged. "
                   "Share the flight again.",
    }

    def __init__(self, code: str, detail: str = ""):
        self.code = code
        text = self.MESSAGES[code]
        super().__init__(f"{text} ({detail})" if detail else text)


def is_flight_file(path: Union[str, Path]) -> bool:
    """Told by the name alone, as a `.bin` is."""
    return str(path).lower().endswith(EXTENSION)


def plain_name(name: Any) -> bool:
    """A file name and nothing else: ASCII, no folder, not hidden."""
    if not isinstance(name, str) or not name or len(name) > 200:
        return False
    if name.startswith(".") or name == MANIFEST_NAME:
        return False
    return all(0x20 <= ord(c) < 0x7F and c not in '/\\:*?"<>|' for c in name)


# ---- writing ----------------------------------------------------------------

def _json_string(text: str) -> str:
    out = ['"']
    for ch in text:
        if ch == '"':
            out.append('\\"')
        elif ch == "\\":
            out.append("\\\\")
        elif ord(ch) < 0x20:
            out.append("\\u%04x" % ord(ch))
        else:
            out.append(ch)
    out.append('"')
    return "".join(out)


def _json_value(v: Union[str, int, None]) -> str:
    if v is None:
        return "null"
    if isinstance(v, str):
        return _json_string(v)
    return str(int(v))


def manifest_text(*, made_by: str, log: str, summary: Optional[str] = None,
                  rocket: Optional[str] = None, network_id: Optional[int] = None,
                  rocket_id: Optional[int] = None, flight_id: Optional[int] = None,
                  base_logs: Iterable[tuple[str, str]] = ()) -> str:
    """The manifest, written the one way every writer writes it."""
    lines = [
        "{",
        f'  "format": {_json_string(FORMAT)},',
        f'  "version": {VERSION},',
        f'  "made_by": {_json_string(made_by)},',
        '  "flight": {',
        f'    "log": {_json_string(log)},',
        f'    "summary": {_json_value(summary)},',
        f'    "rocket": {_json_value(rocket)},',
        f'    "network_id": {_json_value(network_id)},',
        f'    "rocket_id": {_json_value(rocket_id)},',
        f'    "flight_id": {_json_value(flight_id)}',
        "  },",
    ]
    logs = list(base_logs)
    if not logs:
        lines.append('  "base_logs": []')
    else:
        lines.append('  "base_logs": [')
        for i, (name, basis) in enumerate(logs):
            comma = "," if i + 1 < len(logs) else ""
            lines.append(f'    {{"log": {_json_string(name)}, "basis": {_json_string(basis)}}}{comma}')
        lines.append("  ]")
    lines.append("}")
    return "\n".join(lines) + "\n"


def stored_zip(entries: Iterable[tuple[str, bytes]]) -> bytes:
    """A zip of these entries, in this order, none compressed."""
    out = bytearray()
    central = bytearray()
    count = 0
    for name, data in entries:
        raw = name.encode("ascii")
        crc = zlib.crc32(data) & 0xFFFFFFFF
        offset = len(out)
        if len(data) >= 0xFFFFFFFF or offset >= 0xFFFFFFFF:
            raise ValueError("too large for a flight file")
        out += struct.pack("<IHHHHHIIIHH", 0x04034B50, _NEEDS, 0, 0, _DOS_TIME, _DOS_DATE,
                           crc, len(data), len(data), len(raw), 0)
        out += raw
        out += data
        central += struct.pack("<IHHHHHHIIIHHHHHII", 0x02014B50, _MADE_BY, _NEEDS, 0, 0,
                               _DOS_TIME, _DOS_DATE, crc, len(data), len(data), len(raw),
                               0, 0, 0, 0, _MODE, offset)
        central += raw
        count += 1
    if count > 0xFFFE or len(out) >= 0xFFFFFFFF:
        raise ValueError("too large for a flight file")
    start = len(out)
    out += central
    out += struct.pack("<IHHHHIIH", 0x06054B50, 0, 0, count, count, len(central), start, 0)
    return bytes(out)


def write(*, made_by: str, log: tuple[str, bytes], summary: Optional[tuple[str, bytes]] = None,
          rocket: Optional[str] = None, network_id: Optional[int] = None,
          rocket_id: Optional[int] = None, flight_id: Optional[int] = None,
          base_logs: Iterable[tuple[str, str, bytes]] = ()) -> bytes:
    """The flight file of these logs. Each log is (name, bytes); a base
    station log is (name, basis, bytes). ValueError where a name is not a
    plain one, two files have one name, or a basis is not one of BASES."""
    logs = list(base_logs)
    names = [log[0]] + ([summary[0]] if summary else []) + [b[0] for b in logs]
    for n in names:
        if not plain_name(n):
            raise ValueError(f"not a plain file name: {n!r}")
    if len(set(names)) != len(names):
        raise ValueError("two files with one name")
    for _, basis, _ in logs:
        if basis not in BASES:
            raise ValueError(f"not a basis: {basis!r}")
    text = manifest_text(made_by=made_by, log=log[0], summary=summary[0] if summary else None,
                         rocket=rocket, network_id=network_id, rocket_id=rocket_id,
                         flight_id=flight_id, base_logs=[(n, b) for n, b, _ in logs])
    entries = [(MANIFEST_NAME, text.encode("utf-8")), log]
    if summary:
        entries.append(summary)
    entries += [(n, d) for n, _, d in logs]
    return stored_zip(entries)


# ---- reading ----------------------------------------------------------------

def _whole(v: Any) -> Optional[int]:
    """A whole number from the manifest, or None. True is not 1."""
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        return None
    return int(v) if v == int(v) else None


@dataclass
class FlightFile:
    """What a flight file holds."""

    manifest: dict[str, Any]
    files: dict[str, bytes]          # the files the manifest names, by name

    @property
    def _flight(self) -> dict[str, Any]:
        return self.manifest["flight"]

    @property
    def log_name(self) -> str:
        return self._flight["log"]

    @property
    def summary_name(self) -> Optional[str]:
        return self._flight.get("summary")

    @property
    def rocket(self) -> Optional[str]:
        name = self._flight.get("rocket")
        return name.strip() or None if isinstance(name, str) else None

    @property
    def network_id(self) -> Optional[int]:
        return _whole(self._flight.get("network_id"))

    @property
    def rocket_id(self) -> Optional[int]:
        return _whole(self._flight.get("rocket_id"))

    @property
    def flight_id(self) -> Optional[int]:
        return _whole(self._flight.get("flight_id"))

    @property
    def base_logs(self) -> list[tuple[str, Optional[str]]]:
        """(name, basis) of each base station log, in the manifest's order."""
        return [(b["log"], b.get("basis") if isinstance(b.get("basis"), str) else None)
                for b in self.manifest["base_logs"]]


def read(source: Union[str, Path, bytes]) -> FlightFile:
    """Read a flight file from a path or from its bytes, or FlightFileError.

    A file somebody zipped again with compression is read too: only the apps'
    own small readers need it stored. Files the manifest does not name are
    left alone.
    """
    try:
        z = zipfile.ZipFile(io.BytesIO(source) if isinstance(source, bytes) else source)
    except (zipfile.BadZipFile, OSError) as e:
        raise FlightFileError("not_flight_file", str(e)) from e
    with z:
        inside = set(z.namelist())
        if MANIFEST_NAME not in inside:
            raise FlightFileError("no_manifest")

        def member(name: str) -> bytes:
            try:
                return z.read(name)
            except (zipfile.BadZipFile, zlib.error, EOFError) as e:
                raise FlightFileError("damaged", name) from e
            except (RuntimeError, NotImplementedError) as e:
                # Locked with a password, or packed in a way no reader here
                # knows: nothing an app writes.
                raise FlightFileError("not_flight_file", name) from e

        try:
            manifest = json.loads(member(MANIFEST_NAME).decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as e:
            raise FlightFileError("no_manifest", str(e)) from e
        flight = manifest.get("flight") if isinstance(manifest, dict) else None
        version = _whole(manifest.get("version")) if isinstance(manifest, dict) else None
        if (not isinstance(flight, dict) or manifest.get("format") != FORMAT
                or version is None or version < 1 or not plain_name(flight.get("log"))):
            raise FlightFileError("no_manifest")
        logs = manifest.get("base_logs")
        if logs is None:
            logs = []
        if not isinstance(logs, list) or not all(
                isinstance(b, dict) and plain_name(b.get("log")) for b in logs):
            raise FlightFileError("no_manifest")
        summary = flight.get("summary")
        if summary is not None and not plain_name(summary):
            raise FlightFileError("no_manifest")
        manifest = {**manifest, "base_logs": logs}

        wanted = [flight["log"]] + ([summary] if summary else []) + [b["log"] for b in logs]
        files = {}
        for name in wanted:
            if name not in inside:
                raise FlightFileError("missing_file", name)
            files[name] = member(name)
    return FlightFile(manifest=manifest, files=files)


def unpack(source: Union[str, Path, bytes], into: Union[str, Path]) -> FlightFile:
    """Write a flight file's logs into the folder `into`, as if they had been
    copied there one by one, and return what it held."""
    held = read(source)
    folder = Path(into)
    folder.mkdir(parents=True, exist_ok=True)
    for name, data in held.files.items():
        (folder / name).write_bytes(data)
    return held
