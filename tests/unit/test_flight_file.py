"""#2210 part 3: one flight file (.trflight) for a flight's logs.

Three things are held here:

* the format's reference (flight_report/flight_file.py) against the shared
  case table both apps' writers are tested with, and the committed fixture
  files against the script that writes them;
* flight_report taking a flight file wherever it takes a `.bin`;
* which base station logs are of a flight, and which of their rows
  (flight_report/radio_logs.py): the flight file's word, else the flight ID,
  else the altitude.
"""
from __future__ import annotations

import hashlib
import importlib.util
import json
import struct
import sys
import zipfile
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
FIXTURES = REPO / "tests_cpp" / "fixtures" / "app_behavior"
sys.path.insert(0, str(REPO / "Data_Analysis"))

import bs_log  # noqa: E402
import plot_flight_data_mini as mini  # noqa: E402
from flight_report import cli, flight_file, radio_logs  # noqa: E402
from flight_report.discover import discover  # noqa: E402
from flight_report.flight import Flight  # noqa: E402

# The script that writes the shared cases, loaded by its path under a name of
# its own: rocket_package/ has a make_fixtures.py too, and test_make_trfw
# imports that one by name in the same run.
_spec = importlib.util.spec_from_file_location(
    "flight_file_fixtures", FIXTURES / "flight_file" / "make_fixtures.py")
make_fixtures = importlib.util.module_from_spec(_spec)
sys.modules[_spec.name] = make_fixtures
_spec.loader.exec_module(make_fixtures)

TABLE = json.loads((FIXTURES / "flight_file.json").read_text(encoding="utf-8"))
WRITE = TABLE["write"]
READ = TABLE["read"]


# --------------------------------------------------------------------------
# the format
# --------------------------------------------------------------------------

def test_the_committed_fixtures_are_what_their_script_writes():
    for rel, data in make_fixtures.outputs().items():
        assert (FIXTURES / rel).read_bytes() == data, f"{rel}: run flight_file/make_fixtures.py"
    committed = {p.name for p in (FIXTURES / "flight_file").glob("*.trflight")}
    written = {Path(rel).name for rel in make_fixtures.outputs() if rel.endswith(".trflight")}
    assert committed == written


@pytest.mark.parametrize("case", [c for c in WRITE if not c.get("refused")], ids=lambda c: c["name"])
def test_a_flight_makes_the_file_the_table_says(case):
    data = make_fixtures.build(case)
    assert hashlib.sha256(data).hexdigest() == case["sha256"]
    assert data == (FIXTURES / "flight_file" / case["file"]).read_bytes()
    with zipfile.ZipFile(FIXTURES / "flight_file" / case["file"]) as z:
        infos = z.infolist()
        assert [i.filename for i in infos] == ["manifest.json"] + [f["name"] for f in case["files"]]
        assert all(i.compress_type == zipfile.ZIP_STORED for i in infos)
        assert all(not (i.flag_bits & 0x08) for i in infos), "no data descriptors"
        assert z.read("manifest.json").decode("utf-8") == case["manifest"]
        assert z.testzip() is None
    # The manifest is JSON any reader takes, and says what the case says.
    m = json.loads(case["manifest"])
    assert m["format"] == "tinkerrocket.flight" and m["version"] == 1
    assert m["flight"] == case["flight"]
    assert m["base_logs"] == case["base_logs"]


@pytest.mark.parametrize("case", [c for c in WRITE if c.get("refused")], ids=lambda c: c["name"])
def test_a_flight_that_cannot_be_one_file_is_refused(case):
    with pytest.raises(ValueError):
        make_fixtures.build(case)


def test_the_table_has_a_case_of_each_kind():
    assert sum(1 for c in WRITE if not c.get("refused")) >= 4
    assert sum(1 for c in WRITE if c.get("refused")) >= 3
    assert {c.get("error") for c in READ} >= {None, "not_flight_file", "no_manifest",
                                              "missing_file", "damaged"}
    assert any(c.get("ok", {}).get("stored") is False for c in READ)


@pytest.mark.parametrize("case", READ, ids=lambda c: c["file"])
def test_a_file_reads_as_the_table_says(case):
    path = FIXTURES / "flight_file" / case["file"]
    if "error" in case:
        with pytest.raises(flight_file.FlightFileError) as e:
            flight_file.read(path)
        assert e.value.code == case["error"]
        # From its bytes too, which is how the page hands it over.
        with pytest.raises(flight_file.FlightFileError) as e:
            flight_file.read(path.read_bytes())
        assert e.value.code == case["error"]
        return
    ok = case["ok"]
    for held in (flight_file.read(path), flight_file.read(path.read_bytes())):
        assert held.log_name == ok["flight"]["log"]
        assert held.summary_name == ok["flight"]["summary"]
        assert held.rocket == ok["flight"]["rocket"]
        assert held.network_id == ok["flight"]["network_id"]
        assert held.rocket_id == ok["flight"]["rocket_id"]
        assert held.flight_id == ok["flight"]["flight_id"]
        assert held.base_logs == [(b["log"], b["basis"]) for b in ok["base_logs"]]
        assert list(held.files) == ok["files"]


def test_a_file_the_manifest_does_not_name_is_left_alone():
    held = flight_file.read(FIXTURES / "flight_file" / "later_version.trflight")
    assert "onboard.mp4" not in held.files
    assert held.manifest["version"] == 2


def test_unpacking_writes_the_logs_and_nothing_else(tmp_path):
    held = flight_file.unpack(FIXTURES / "flight_file" / "one_base_log.trflight", tmp_path / "out")
    assert sorted(p.name for p in (tmp_path / "out").iterdir()) == sorted(held.files)
    for name, data in held.files.items():
        assert (tmp_path / "out" / name).read_bytes() == data


@pytest.mark.parametrize("name,plain", [
    ("flight_20261230_101500__a1cae150.bin", True), ("lora_00012.bin", True), ("a b.csv", True),
    ("", False), (".hidden", False), ("a/b.bin", False), ("a\\b.bin", False), ("..", False),
    ("manifest.json", False), ("flüg.bin", False), ("a\nb", False), ("x" * 201, False),
    (None, False), (7, False),
])
def test_only_a_plain_file_name_goes_in(name, plain):
    assert flight_file.plain_name(name) is plain


# --------------------------------------------------------------------------
# logs built the way the firmware would
# --------------------------------------------------------------------------

def _record(mtype: int, payload: bytes) -> bytes:
    body = bytes([mtype, len(payload)]) + payload
    return b"\xAA\x55\xAA\x55" + body + struct.pack(">H", mini.crc16(body))


def _baro(t_us: int, alt_m: float) -> bytes:
    pa = 101325.0 * (1.0 - alt_m / 44330.0) ** 5.255
    return _record(mini.MSG_BMP585, struct.pack(mini.FMT_BMP585, t_us, 0, int(pa * 64)))


READY, PRELAUNCH, INFLIGHT, LANDED = (bs_log.STATE_NAMES.index(s)
                                      for s in ("READY", "PRELAUNCH", "INFLIGHT", "LANDED"))


def _hdr(seq, kind, rocket, network, version, state=INFLIGHT):
    return struct.pack(bs_log.FMT_LORA_HDR, network, rocket, 0xFF, seq, (version << 4) | kind,
                       state << bs_log.LORA_STATE_SHIFT)


def _fast(seq, alt_m, rocket=2, network=7, state=INFLIGHT, ecef=None):
    b = bytearray(bs_log.SIZE_OF_LORA_FAST)
    b[0:7] = _hdr(seq, bs_log.LORA_FRAME_FAST, rocket, network, bs_log.LORA_PROTO_VERSION_V7, state)
    b[7] = 11
    for k, v in enumerate(ecef or ()):
        b[10 + 3 * k:13 + 3 * k] = int(v).to_bytes(3, "little", signed=True)
    b[7 + 32:7 + 35] = int(alt_m).to_bytes(3, "little")
    return bytes(b)


def _slow(seq, flight_id, rocket=2, network=7, v7=False, state=INFLIGHT):
    b = bytearray(bs_log.SIZE_OF_LORA_SLOW_V7 if v7 else bs_log.SIZE_OF_LORA_SLOW)
    b[0:7] = _hdr(seq, bs_log.LORA_FRAME_SLOW, rocket, network,
                  bs_log.LORA_PROTO_VERSION_V7 if v7 else bs_log.LORA_PROTO_VERSION, state)
    if not v7:
        struct.pack_into("<H", b, 7 + 18, flight_id)
    return bytes(b)


def _frames(peak_m, flight_id, rocket=2, network=7, seq0=0, v7=False):
    """A flight as the radio saw it: up to the peak and down, a SLOW frame
    first and after every five FAST ones."""
    out, seq = [], seq0
    profile = [0, 0, peak_m * 0.4, peak_m * 0.8, peak_m, peak_m * 0.7, peak_m * 0.3, 0, 0, 0]
    for i, alt in enumerate(profile):
        if i % 5 == 0:
            out.append(_slow(seq, flight_id, rocket, network, v7))
            seq += 1
        out.append(_fast(seq, alt, rocket, network))
        seq += 1
    return out


def _rocket_log(path: Path, peak_m: float, frames=()) -> Path:
    blob = b"".join(_baro(1000 * i, 0.0) for i in range(250))
    climb = [peak_m * k / 20 for k in range(21)] + [peak_m * k / 20 for k in range(20, -1, -1)]
    blob += b"".join(_baro(300_000 + 50_000 * i, a) for i, a in enumerate(climb))
    blob += b"".join(_record(mini.MSG_LORA, f) for f in frames)
    path.write_bytes(blob)
    return path


def _base_log(path: Path, frames, t0_ms=1000, every_ms=200) -> Path:
    blob = bs_log.BS_LOG_MAGIC + bytes([bs_log.BS_LOG_FORMAT_VERSION])
    for i, f in enumerate(frames):
        rx = struct.pack(bs_log.FMT_BS_RX_HDR, t0_ms + every_ms * i, -410, 120, 915_000_000)
        blob += bs_log.PREAMBLE + bytes([bs_log.BS_LORA_RX_MSG, len(rx) + len(f)]) + rx + f + b"\x00\x00"
    path.write_bytes(blob)
    return path


def _logs(flight) -> list[tuple[str, str]]:
    return [(b.path.name, b.basis) for b in radio_logs.base_logs(flight)]


# --------------------------------------------------------------------------
# whose flight it is
# --------------------------------------------------------------------------

def test_the_log_says_whose_flight_it_is(tmp_path):
    flight = Flight.from_bin(_rocket_log(tmp_path / "flight_7.bin", 300, _frames(300, 41)))
    who = radio_logs.identity(flight)
    assert (who.network_id, who.rocket_id, who.flight_ids, who.source) == (7, 2, frozenset({41}), "log")


def test_a_log_from_before_the_frames_were_recorded_says_nothing(tmp_path):
    flight = Flight.from_bin(_rocket_log(tmp_path / "flight_7.bin", 300))
    assert radio_logs.identity(flight) == radio_logs.Identity()
    assert not radio_logs.identity(flight).known


def test_the_summary_says_it_where_the_log_cannot(tmp_path):
    _rocket_log(tmp_path / "flight_7.bin", 300)
    (tmp_path / "flight_7.json").write_text(json.dumps({
        "radio": {"network_id": 7, "rocket_id": 2, "flight_ids": [41], "frames": []},
        "source": {"network_id": 9, "rocket_id": 9, "flight_id": 42}}))
    who = radio_logs.identity(Flight.from_bin(tmp_path / "flight_7.bin"))
    assert (who.network_id, who.rocket_id, who.flight_ids, who.source) == (7, 2, frozenset({41, 42}), "summary")


def test_the_log_stands_over_the_flight_file_and_the_summary(tmp_path):
    log = _rocket_log(tmp_path / "flight_7.bin", 300, _frames(300, 41)).read_bytes()
    pkg = tmp_path / "flight_7.trflight"
    pkg.write_bytes(flight_file.write(made_by="t", log=("flight_7.bin", log), network_id=1,
                                      rocket_id=1, flight_id=99))
    who = radio_logs.identity(Flight.from_package(pkg))
    assert (who.network_id, who.rocket_id, who.flight_ids, who.source) == (7, 2, frozenset({41}), "log")


def test_the_flight_file_says_it_where_the_log_cannot(tmp_path):
    log = _rocket_log(tmp_path / "flight_7.bin", 300).read_bytes()
    pkg = tmp_path / "x" / "flight_7.trflight"
    pkg.parent.mkdir()
    pkg.write_bytes(flight_file.write(made_by="t", log=("flight_7.bin", log), network_id=7,
                                      rocket_id=2, flight_id=41))
    who = radio_logs.identity(Flight.from_package(pkg))
    assert (who.network_id, who.rocket_id, who.flight_ids, who.source) == (7, 2, frozenset({41}), "flight file")


# --------------------------------------------------------------------------
# which base station logs are of a flight: loose files
# --------------------------------------------------------------------------

def test_a_log_with_this_flights_id_is_this_flights(tmp_path):
    _base_log(tmp_path / "lora_1.bin", _frames(300, 41))
    flight = Flight.from_bin(_rocket_log(tmp_path / "flight_7.bin", 300, _frames(300, 41)))
    assert _logs(flight) == [("lora_1.bin", "id")]


def test_a_log_of_the_same_rockets_other_flight_is_not(tmp_path):
    # The same altitude, which is all that told them apart before the ID.
    _base_log(tmp_path / "lora_1.bin", _frames(300, 40))
    flight = Flight.from_bin(_rocket_log(tmp_path / "flight_7.bin", 300, _frames(300, 41)))
    assert _logs(flight) == []


def test_a_log_of_another_rocket_is_not(tmp_path):
    _base_log(tmp_path / "lora_1.bin", _frames(300, 41, rocket=3))
    _base_log(tmp_path / "lora_2.bin", _frames(300, 41, network=8))
    flight = Flight.from_bin(_rocket_log(tmp_path / "flight_7.bin", 300, _frames(300, 41)))
    assert _logs(flight) == []


def test_an_id_that_came_round_again_is_refused_by_the_altitude(tmp_path):
    _base_log(tmp_path / "lora_1.bin", _frames(2500, 41))
    flight = Flight.from_bin(_rocket_log(tmp_path / "flight_7.bin", 300, _frames(300, 41)))
    assert _logs(flight) == []


def test_with_no_id_on_either_side_this_rockets_altitude_decides(tmp_path):
    # Rocket 3 flew to 300 m in the same log; rocket 2, whose flight this is,
    # to 900 m. Before, the log's highest altitude was compared, whoever's.
    _base_log(tmp_path / "lora_1.bin", _frames(900, 0, v7=True) + _frames(300, 0, rocket=3, v7=True))
    flight = Flight.from_bin(_rocket_log(tmp_path / "flight_7.bin", 300, _frames(300, 0, v7=True)))
    assert _logs(flight) == []
    _base_log(tmp_path / "lora_2.bin", _frames(310, 0, v7=True))
    flight = Flight.from_bin(tmp_path / "flight_7.bin")
    assert _logs(flight) == [("lora_2.bin", "altitude")]


def test_a_flight_that_does_not_say_whose_it_is_goes_by_the_altitude(tmp_path):
    _base_log(tmp_path / "lora_1.bin", _frames(310, 41))
    _base_log(tmp_path / "lora_2.bin", _frames(900, 41))
    flight = Flight.from_bin(_rocket_log(tmp_path / "flight_7.bin", 300))
    assert _logs(flight) == [("lora_1.bin", "altitude")]


def test_a_log_that_heard_nothing_or_cannot_be_read_is_no_flights(tmp_path):
    (tmp_path / "lora_1.bin").write_bytes(b"not a base station log")
    _base_log(tmp_path / "lora_2.bin", [])
    (tmp_path / "lora_3.bin").write_bytes(bs_log.BS_LOG_MAGIC + bytes([99]))
    flight = Flight.from_bin(_rocket_log(tmp_path / "flight_7.bin", 300, _frames(300, 41)))
    assert _logs(flight) == []


def test_the_health_check_counts_this_flights_logs_only(tmp_path):
    from flight_report.modules import health
    _base_log(tmp_path / "lora_1.bin", _frames(300, 40))
    flight = Flight.from_bin(_rocket_log(tmp_path / "flight_7.bin", 300, _frames(300, 41)))
    assert health._radio(flight) is None
    _base_log(tmp_path / "lora_2.bin", _frames(300, 41))
    flight = Flight.from_bin(tmp_path / "flight_7.bin")
    assert "1 ground-station log" in health._radio(flight)["detail"]


# --------------------------------------------------------------------------
# which rows
# --------------------------------------------------------------------------

def test_only_this_flights_rows_of_a_shared_log_are_charted(tmp_path):
    # One base station log: this rocket's flight 40, then its flight 41, and
    # another rocket in between.
    heard = _frames(900, 40) + _frames(500, 77, rocket=3, seq0=100) + _frames(300, 41, seq0=200)
    _base_log(tmp_path / "lora_1.bin", heard)
    flight = Flight.from_bin(_rocket_log(tmp_path / "flight_7.bin", 300, _frames(300, 41, seq0=200)))
    rows, notes = radio_logs.rows_of_flight(flight)
    assert {r["rocket_id"] for r in rows} == {2}
    assert {r["flight_id"] for r in rows} == {41}
    assert max(r["pressure_alt"] for r in rows if r.get("pressure_alt") is not None) == 300
    assert len(notes) == 1 and "also heard rocket 3" in notes[0]
    assert "lora_1.bin (by the flight ID the rocket sent)" == radio_logs.describe(flight)


def test_rows_with_no_flight_id_are_this_rockets(tmp_path):
    _base_log(tmp_path / "lora_1.bin", _frames(300, 0, v7=True) + _frames(900, 0, rocket=3, v7=True))
    flight = Flight.from_bin(_rocket_log(tmp_path / "flight_7.bin", 300, _frames(300, 0, v7=True)))
    rows, _notes = radio_logs.rows_of_flight(flight)
    assert rows and {r["rocket_id"] for r in rows} == {2}


def _heard(*steps, at=None, rocket=2, network=7):
    """Frames as a base station hears one rocket. A step is (state, flight ID):
    the SLOW frame that carries the ID; or (state, altitudes): a FAST frame for
    each. `at` gives a FAST frame's position (ECEF metres) from its altitude."""
    out = []
    for state, what in steps:
        if isinstance(what, int):
            out.append(_slow(len(out), what, rocket, network, state=state))
        else:
            out += [_fast(len(out) + k, alt, rocket, network, state=state, ecef=at(alt) if at else None)
                    for k, alt in enumerate(what)]
    return out


def _rows_of(tmp_path, flight_id, heard, every_ms=200):
    _base_log(tmp_path / "lora_1.bin", heard, every_ms=every_ms)
    log = _rocket_log(tmp_path / f"flight_{flight_id}.bin", 300, _frames(300, flight_id))
    return radio_logs.rows_of_flight(Flight.from_bin(log))[0]


def test_the_first_rows_of_a_flight_come_before_its_id(tmp_path):
    # The rocket took flight 41's ID as it got ready, a moment before liftoff,
    # and the SLOW frame that carries it went out three FAST frames into the
    # flight. Until then its rows carry flight 40's: the first five packets of
    # flight 50 on 2026-12-31 were left out of its report.
    heard = _heard((READY, 40), (READY, [0] * 6), (INFLIGHT, [60, 140, 220]),
                   (INFLIGHT, 41), (INFLIGHT, [300, 200, 100, 20]), (LANDED, [0, 0]))
    flying = [r for r in _rows_of(tmp_path, 41, heard) if r["state"] == "INFLIGHT"]
    assert [r["flight_id"] for r in flying] == [40, 40, 40, 41, 41, 41, 41, 41]
    assert [r["pressure_alt"] for r in flying if r["frame"] == "fast"] == [60, 140, 220, 300, 200, 100, 20]


def test_the_pad_a_flight_left_is_with_its_rows_and_the_next_pad_is_not(tmp_path):
    # A row a second. Flight 40; two minutes on the pad, still under its ID;
    # flight 41, whose ID came a second before liftoff; the pad again.
    heard = _heard((INFLIGHT, 40), (INFLIGHT, [100, 300, 100]), (LANDED, [0]),
                   (READY, [0] * 120), (PRELAUNCH, 41),
                   (INFLIGHT, [100, 300, 100]), (LANDED, [0]), (READY, [0] * 30))
    rows = _rows_of(tmp_path, 41, heard, every_ms=1000)
    pad = [r for r in rows if r["state"] in ("READY", "PRELAUNCH")]
    liftoff = min(r["time_ms"] for r in rows if r["state"] == "INFLIGHT")
    assert len(pad) == 60, "the last minute before liftoff, whatever ID it carries"
    assert all(liftoff - 60_000 <= r["time_ms"] < liftoff for r in pad)
    assert {r["flight_id"] for r in rows if r["state"] in ("INFLIGHT", "LANDED")} == {41}
    assert rows[-1]["state"] == "LANDED", "the pad after a flight is the next flight's"

    # Flight 40 has no pad of its own in this log. The two minutes after it
    # carry its ID, and are where flight 41 stood.
    rows = _rows_of(tmp_path, 40, heard, every_ms=1000)
    assert {r["state"] for r in rows} == {"INFLIGHT", "LANDED"}
    assert {r["flight_id"] for r in rows} == {40}


def test_rows_in_flight_long_before_the_id_are_an_earlier_flights(tmp_path):
    # Flight 40 was heard from the pad and for a minute and a half in the air,
    # then lost. Flight 41 was first heard in the air. Nothing from the pad
    # between them, so the ID alone tells them apart.
    heard = _heard((READY, 40), (READY, [0] * 5), (INFLIGHT, [100] * 90),
                   (INFLIGHT, 41), (INFLIGHT, [300, 150]), (LANDED, [0]))
    rows = _rows_of(tmp_path, 41, heard, every_ms=1000)
    assert {r["flight_id"] for r in rows} == {41}
    assert [r["state"] for r in rows] == ["INFLIGHT"] * 3 + ["LANDED"]


def test_a_flight_heard_under_its_id_on_the_pad_only_keeps_those_rows(tmp_path):
    heard = _heard((INFLIGHT, 40), (INFLIGHT, [300]), (LANDED, [0]), (READY, [0] * 3),
                   (PRELAUNCH, 41), (PRELAUNCH, [300, 300]))
    rows = _rows_of(tmp_path, 41, heard)
    assert [(r["state"], r["flight_id"]) for r in rows] == [("PRELAUNCH", 41)] * 3


def _above_the_pad(alt_m):
    """ECEF metres of a point straight above a pad at 45 N, 90 E."""
    up = alt_m * 0.7071
    return (0, 4517591 + up, 4487348 + up)


def test_the_radio_section_ranges_a_flight_from_the_pad_it_left(tmp_path):
    from flight_report.modules import lora_link
    # Flight 41's ID reached the radio two FAST frames into the flight, so the
    # pad rows carry flight 40's. With too few pad rows the pad was taken from
    # the middle of the flight: flight 51 on 2026-12-31 read 213 m for 406 m.
    heard = _heard((READY, 40), (READY, [0] * 8), (INFLIGHT, [100, 200]), (INFLIGHT, 41),
                   (INFLIGHT, [300, 250, 150, 50]), (LANDED, [0]), at=_above_the_pad)
    _base_log(tmp_path / "lora_1.bin", heard)
    flight = Flight.from_bin(_rocket_log(tmp_path / "flight_7.bin", 300, _frames(300, 41)))
    result = lora_link.analyze(flight)
    assert result.error is None
    assert result.metrics["Packets in flight"] == "7"
    assert round(result.metrics["Longest range"].value) == 300
    assert "Below 10° elevation" not in result.metrics


# --------------------------------------------------------------------------
# a flight file, wherever a .bin is taken
# --------------------------------------------------------------------------

def _package(tmp_path, *, base=(), rocket="Rolly Polly", peak=300, flight_id=41, folder="shared"):
    log = _rocket_log(tmp_path / "flight_7.bin", peak, _frames(peak, flight_id)).read_bytes()
    (tmp_path / "flight_7.bin").unlink()
    out = tmp_path / folder / "flight_7.trflight"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_bytes(flight_file.write(
        made_by="t", log=("flight_7.bin", log), summary=("flight_7.json", b'{"summary_version": 4}'),
        rocket=rocket, network_id=7, rocket_id=2, flight_id=flight_id, base_logs=base))
    return out


def test_a_flight_file_is_a_flight(tmp_path):
    pkg = _package(tmp_path)
    flight = Flight.from_path(pkg)
    assert flight.package["flight"]["log"] == "flight_7.bin"
    assert flight.source_path == pkg.resolve()
    assert flight.bin_path.name == "flight_7.bin" and flight.bin_path.is_file()
    assert flight.sidecar == {"summary_version": 4}
    assert flight.rocket_name == "Rolly Polly"
    assert flight.name == "Rolly Polly / flight_7"
    assert flight.records["BMP585"], "the log in it is parsed as any other"
    assert Flight.from_path(flight.bin_path).package is None


def test_a_flight_file_with_no_name_for_its_rocket_takes_its_folders(tmp_path):
    flight = Flight.from_path(_package(tmp_path, rocket=None, folder="Monarch"))
    assert flight.rocket_name == "Monarch"
    flight.rocket_label = "Typed by the reader"
    assert flight.rocket_name == "Typed by the reader"


def test_the_design_beside_a_flight_file_is_found(tmp_path):
    pkg = _package(tmp_path)
    assert "ork_path" not in Flight.from_path(pkg).metadata
    (pkg.parent / "rocket.ork").write_bytes(b"x")
    assert Flight.from_path(pkg).metadata["ork_path"] == str((pkg.parent / "rocket.ork").resolve())


def test_a_flight_files_logs_are_taken_at_its_word(tmp_path):
    # Another flight's ID and an altitude far off: a loose log like these
    # would be refused. The app, or a person, put them on this flight.
    odd = _base_log(tmp_path / "lora_1.bin", _frames(2500, 40)).read_bytes()
    other = _base_log(tmp_path / "lora_2.bin", _frames(300, 41, rocket=3)).read_bytes()
    pkg = _package(tmp_path, base=[("lora_1.bin", "frames", odd), ("lora_2.bin", "hand", other)])
    flight = Flight.from_path(pkg)
    assert _logs(flight) == [("lora_1.bin", "frames"), ("lora_2.bin", "hand")]
    rows, notes = radio_logs.rows_of_flight(flight)
    # lora_1 holds this rocket, lora_2 does not and is shown as heard.
    assert any("lora_2.bin holds no frames from rocket 2 on network 7" in n for n in notes)
    assert {r["rocket_id"] for r in rows} == {2, 3}
    assert radio_logs.describe(flight) == (
        "lora_1.bin (the app found the same radio frames in both logs); "
        "lora_2.bin (added to the flight by hand in the app)")


def test_a_loose_log_beside_a_flight_file_is_judged_as_beside_a_bin(tmp_path):
    # The flight file was shared before the base station's log was fetched,
    # and both were dropped onto the page.
    inside = _base_log(tmp_path / "lora_1.bin", _frames(300, 41)).read_bytes()
    pkg = _package(tmp_path, base=[("lora_1.bin", "frames", inside)])
    _base_log(pkg.parent / "lora_1.bin", _frames(300, 41))      # the one it holds, unpacked
    _base_log(pkg.parent / "lora_5.bin", _frames(300, 41, seq0=500))
    _base_log(pkg.parent / "lora_6.bin", _frames(300, 40))      # the flight before
    _base_log(pkg.parent / "lora_7.bin", _frames(300, 41, rocket=3))
    flight = Flight.from_path(pkg)
    assert _logs(flight) == [("lora_1.bin", "frames"), ("lora_5.bin", "id")]
    assert [b.path.parent == flight.bin_path.parent for b in radio_logs.base_logs(flight)] == [True, False]


def test_the_radio_section_charts_a_flight_files_log(tmp_path):
    from flight_report.modules import lora_link
    heard = _base_log(tmp_path / "lora_1.bin", _frames(300, 41) + _frames(900, 41, rocket=3)).read_bytes()
    flight = Flight.from_path(_package(tmp_path, base=[("lora_1.bin", "id", heard)]))
    result = lora_link.analyze(flight)
    assert result.error is None
    assert result.metrics["Base station log"] == "lora_1.bin (by the flight ID the rocket sent)"
    assert any(c["id"] == "chart-lora-alt" for c in result.charts)
    assert any("also heard rocket 3" in w for w in result.warnings)
    assert not any("Showing rocket" in w for w in result.warnings), "no guess at which rocket"


def test_a_folder_gives_each_flight_once(tmp_path):
    pkg = _package(tmp_path, folder="a")
    # The same flight loose beside its flight file, and a file that only
    # claims to be a flight file.
    flight_file.unpack(pkg, pkg.parent)
    (tmp_path / "b").mkdir()
    (tmp_path / "b" / "flight_8.trflight").write_bytes(pkg.read_bytes())
    (tmp_path / "b" / "junk.trflight").write_bytes(b"junk")
    found = discover(tmp_path)
    assert [f.source_path.relative_to(tmp_path.resolve()).as_posix() for f in found] == [
        "a/flight_7.bin", "b/flight_8.trflight"]
    assert [f.package is None for f in found] == [True, False]


def test_one_file_that_is_not_a_flight_file_says_so(tmp_path):
    (tmp_path / "junk.trflight").write_bytes(b"junk")
    with pytest.raises(flight_file.FlightFileError):
        discover(tmp_path / "junk.trflight")
    assert cli.main(["run", str(tmp_path / "junk.trflight")]) == 1
    assert cli.main(["fields", str(tmp_path / "junk.trflight")]) == 1


def test_a_flight_files_report_goes_beside_it(tmp_path):
    pkg = _package(tmp_path)
    flight = Flight.from_path(pkg)
    assert cli._out_path_for(flight, None, cli.LEVEL_FLIGHT) == pkg.resolve().with_name("flight_7_report.html")
    assert cli._out_path_for(flight, tmp_path, cli.LEVEL_FLIGHT) == tmp_path / "flight_7_report.html"


def test_the_pages_worker_hands_a_flight_file_to_the_report():
    worker = (REPO / "Data_Analysis" / "webtool" / "worker.js").read_text()
    assert "Flight.from_path(bin_path)" in worker
    assert "flight.metadata.update(" in worker, "a design found beside the flight file is kept"
    assert "flight.rocket_label = rocket_name" in worker
