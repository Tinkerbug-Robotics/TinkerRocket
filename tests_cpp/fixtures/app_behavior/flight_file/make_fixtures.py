#!/usr/bin/env python3
"""Write the case table and the files every flight file writer and reader is
tested against (#2210).

Writes ../flight_file.json and the .trflight files beside this script, from
the cases below and the reference in Data_Analysis/flight_report/flight_file.py.
tests/unit/test_flight_file.py checks that the committed files still match
what this script writes, so the table is changed here and nowhere else.

Run from anywhere:  python3 make_fixtures.py
"""
from __future__ import annotations

import hashlib
import importlib.util
import io
import json
import sys
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
TABLE = HERE.parent / "flight_file.json"

_spec = importlib.util.spec_from_file_location(
    "flight_file", REPO / "Data_Analysis" / "flight_report" / "flight_file.py")
flight_file = importlib.util.module_from_spec(_spec)
sys.modules["flight_file"] = flight_file      # dataclasses look the module up by name
_spec.loader.exec_module(flight_file)

COMMENT = [
    "One flight file for a flight's logs (#2210 part 3): a zip with no compression holding",
    "manifest.json, the rocket's log, its summary and the base station logs. Consumed by:",
    "  iOS     TinkerRocketAppTests/FlightFileTests.swift       (FlightFile)",
    "  Android core/protocol  FlightFileTest.kt                 (FlightFile)",
    "  Python  tests/unit/test_flight_file.py                   (flight_report.flight_file)",
    "  Page    tests/js/flightfile.test.mjs                     (webtool/flightfile.js)",
    "Written by flight_file/make_fixtures.py: change the cases there, not here.",
    "",
    "write: what a writer makes of a flight. `files` are the files in the order they go in",
    "after manifest.json; a file's bytes are `text` as UTF-8, or `size` bytes where byte i is",
    "(start + i * step) & 0xFF. `manifest` is the exact text of manifest.json. `sha256` is of",
    "the whole .trflight, which is also in flight_file/ under `file`: both apps and the",
    "reference make the same bytes. Unknown values are null. A case with `refused` makes no",
    "file: the name is not a plain file name, or two files have one name.",
    "",
    "read: what a reader makes of each file in flight_file/. `ok` has the manifest's values",
    "and the names of the files it lists; `error` is the reason it is not a flight file.",
    "`stored` false: somebody zipped it again with compression. flight_report reads it all",
    "the same; the page's own small reader cannot show what is in it before the analysis.",
]

FLIGHT = "flight_20261230_101500__a1cae150"

WRITE = [
    {
        "name": "a flight with its summary and one base station log",
        "made_by": "TinkerRocket test 1",
        "flight": {"log": FLIGHT + ".bin", "summary": FLIGHT + ".json", "rocket": "Rolly Polly",
                   "network_id": 7, "rocket_id": 2, "flight_id": 41},
        "base_logs": [{"log": "lora_20261230_101000.bin", "basis": "frames"}],
        "files": [
            {"name": FLIGHT + ".bin", "size": 600, "start": 3, "step": 7},
            {"name": FLIGHT + ".json", "text": "{\"summary_version\": 4}\n"},
            {"name": "lora_20261230_101000.bin", "size": 211, "start": 9, "step": 5},
        ],
        "file": "one_base_log.trflight",
    },
    {
        "name": "a flight alone, with nothing known of it",
        "made_by": "TinkerRocket test 1",
        "flight": {"log": "flight_7.bin", "summary": None, "rocket": None,
                   "network_id": None, "rocket_id": None, "flight_id": None},
        "base_logs": [],
        "files": [{"name": "flight_7.bin", "size": 64, "start": 0, "step": 1}],
        "file": "alone.trflight",
    },
    {
        "name": "two base station logs, one of them added by hand and one a CSV from before #850",
        "made_by": "TinkerRocket test 1",
        "flight": {"log": FLIGHT + ".bin", "summary": FLIGHT + ".json", "rocket": "Monarch",
                   "network_id": 0, "rocket_id": 1, "flight_id": None},
        "base_logs": [{"log": "lora_20261230_101000.bin", "basis": "times"},
                      {"log": "lora_20261230_094500.csv", "basis": "hand"}],
        "files": [
            {"name": FLIGHT + ".bin", "size": 300, "start": 1, "step": 3},
            {"name": FLIGHT + ".json", "text": "{}"},
            {"name": "lora_20261230_101000.bin", "size": 90, "start": 2, "step": 11},
            {"name": "lora_20261230_094500.csv", "text": "time_ms,rssi\n1000,-71.0\n"},
        ],
        "file": "two_base_logs.trflight",
    },
    {
        # The rocket (U+1F680) is two units of a Kotlin or JavaScript string
        # and one character here; U+001F is written with a small f.
        "name": "a rocket's name with a quote, a backslash, control characters and letters outside ASCII",
        "made_by": "TinkerRocket test 1",
        "flight": {"log": "flight_recovered_3.bin", "summary": None,
                   "rocket": "Röd \"Raket\" \\ 火箭\t2 \U0001F680\x1f\x7f", "network_id": 255, "rocket_id": 254,
                   "flight_id": 65535},
        "base_logs": [{"log": "lora_00012.bin", "basis": "id"}],
        "files": [
            {"name": "flight_recovered_3.bin", "size": 40, "start": 200, "step": 13},
            {"name": "lora_00012.bin", "size": 0, "start": 0, "step": 0},
        ],
        "file": "name_escaped.trflight",
    },
    {
        "name": "a log's name with a folder in it",
        "made_by": "TinkerRocket test 1",
        "flight": {"log": "old/flight_7.bin", "summary": None, "rocket": None,
                   "network_id": None, "rocket_id": None, "flight_id": None},
        "base_logs": [],
        "files": [{"name": "old/flight_7.bin", "size": 8, "start": 0, "step": 1}],
        "refused": True,
    },
    {
        "name": "a base station log with the flight log's own name",
        "made_by": "TinkerRocket test 1",
        "flight": {"log": "flight_7.bin", "summary": None, "rocket": None,
                   "network_id": None, "rocket_id": None, "flight_id": None},
        "base_logs": [{"log": "flight_7.bin", "basis": "hand"}],
        "files": [{"name": "flight_7.bin", "size": 8, "start": 0, "step": 1},
                  {"name": "flight_7.bin", "size": 8, "start": 0, "step": 1}],
        "refused": True,
    },
    {
        "name": "a file called manifest.json",
        "made_by": "TinkerRocket test 1",
        "flight": {"log": "flight_7.bin", "summary": "manifest.json", "rocket": None,
                   "network_id": None, "rocket_id": None, "flight_id": None},
        "base_logs": [],
        "files": [{"name": "flight_7.bin", "size": 8, "start": 0, "step": 1},
                  {"name": "manifest.json", "text": "{}"}],
        "refused": True,
    },
]


def content(f: dict) -> bytes:
    if "text" in f:
        return f["text"].encode("utf-8")
    return bytes((f["start"] + i * f["step"]) & 0xFF for i in range(f["size"]))


def build(case: dict) -> bytes:
    """The reference's file for a write case (ValueError where it is refused)."""
    files = {f["name"]: content(f) for f in case["files"]}
    fl = case["flight"]
    return flight_file.write(
        made_by=case["made_by"],
        log=(fl["log"], files[fl["log"]]),
        summary=(fl["summary"], files[fl["summary"]]) if fl["summary"] else None,
        rocket=fl["rocket"], network_id=fl["network_id"], rocket_id=fl["rocket_id"],
        flight_id=fl["flight_id"],
        base_logs=[(b["log"], b["basis"], files[b["log"]]) for b in case["base_logs"]])


def manifest_of(case: dict) -> str:
    fl = case["flight"]
    return flight_file.manifest_text(
        made_by=case["made_by"], log=fl["log"], summary=fl["summary"], rocket=fl["rocket"],
        network_id=fl["network_id"], rocket_id=fl["rocket_id"], flight_id=fl["flight_id"],
        base_logs=[(b["log"], b["basis"]) for b in case["base_logs"]])


def _zip(entries: list[tuple[str, bytes]], compression: int = zipfile.ZIP_STORED) -> bytes:
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", compression=compression) as z:
        for name, data in entries:
            info = zipfile.ZipInfo(name, date_time=(1980, 1, 1, 0, 0, 0))
            info.compress_type = compression
            info.create_system = 3
            info.external_attr = 0o644 << 16
            z.writestr(info, data)
    return buf.getvalue()


def _entries(case: dict) -> list[tuple[str, bytes]]:
    return ([("manifest.json", manifest_of(case).encode("utf-8"))]
            + [(f["name"], content(f)) for f in case["files"]])


def _ok(case: dict, stored: bool = True) -> dict:
    return {"flight": case["flight"], "base_logs": case["base_logs"],
            "files": [f["name"] for f in case["files"]], "stored": stored}


def bad_files() -> list[tuple[str, bytes, dict]]:
    """(file, bytes, what it reads as): each one fault a real file could have,
    and what a reader must still take."""
    one = WRITE[0]
    good = build(one)
    entries = _entries(one)
    out = []

    out.append(("compressed.trflight", _zip(entries, zipfile.ZIP_DEFLATED), {"ok": _ok(one, stored=False)}))
    out.append(("not_a_zip.trflight", content(one["files"][0]), {"error": "not_flight_file"}))
    out.append(("truncated.trflight", good[: len(good) - 60], {"error": "not_flight_file"}))
    out.append(("no_manifest.trflight", _zip(entries[1:]), {"error": "no_manifest"}))

    other = manifest_of(one).replace("tinkerrocket.flight", "tinkerrocket.firmware")
    out.append(("other_format.trflight", _zip([("manifest.json", other.encode())] + entries[1:]),
                {"error": "no_manifest"}))
    out.append(("manifest_not_json.trflight",
                _zip([("manifest.json", b"flight_7.bin\n")] + entries[1:]), {"error": "no_manifest"}))
    path = manifest_of(one).replace('"log": "flight_', '"log": "../flight_', 1)
    out.append(("log_in_a_folder.trflight", _zip([("manifest.json", path.encode())] + entries[1:]),
                {"error": "no_manifest"}))

    out.append(("missing_base_log.trflight", _zip(entries[:-1]), {"error": "missing_file"}))

    # One byte of the flight log changed, its checksum left as it was.
    damaged = bytearray(good)
    at = good.index(content(one["files"][0])) + 100
    damaged[at] ^= 0xFF
    out.append(("damaged.trflight", bytes(damaged), {"error": "damaged"}))

    # A later version adds keys and a file; this reader takes what it knows.
    later = json.loads(manifest_of(one))
    later["version"] = 2
    later["flight"]["video"] = "onboard.mp4"
    later["notes"] = "added by a later app"
    out.append(("later_version.trflight",
                _zip([("manifest.json", (json.dumps(later, indent=2) + "\n").encode())]
                     + entries[1:] + [("onboard.mp4", b"\x00\x01\x02")]),
                {"ok": _ok(one)}))
    return out


def outputs() -> dict[str, bytes]:
    """Every file this script writes, by its path under app_behavior/."""
    files: dict[str, bytes] = {}
    write_cases = []
    read_cases = []
    for case in WRITE:
        c = dict(case)
        if case.get("refused"):
            try:
                build(case)
            except ValueError:
                pass
            else:
                raise SystemExit(f"the reference did not refuse: {case['name']}")
            write_cases.append(c)
            continue
        data = build(case)
        # The reference's bytes are what Python's own zipfile writes, so the
        # reference cannot drift into a zip of its own kind.
        assert data == _zip(_entries(case)), case["name"]
        files[f"flight_file/{case['file']}"] = data
        c["manifest"] = manifest_of(case)
        c["sha256"] = hashlib.sha256(data).hexdigest()
        write_cases.append(c)
        read_cases.append({"file": case["file"], "ok": _ok(case)})
    for name, data, verdict in bad_files():
        files[f"flight_file/{name}"] = data
        read_cases.append({"file": name, **verdict})
    table = {"_comment": COMMENT, "write": write_cases, "read": read_cases}
    files["flight_file.json"] = (json.dumps(table, indent=2, ensure_ascii=False) + "\n").encode("utf-8")
    return files


def main() -> None:
    for old in HERE.glob("*.trflight"):
        old.unlink()
    for rel, data in outputs().items():
        path = HERE.parent / rel
        path.write_bytes(data)
        print(f"{rel}: {len(data)} B")


if __name__ == "__main__":
    main()
