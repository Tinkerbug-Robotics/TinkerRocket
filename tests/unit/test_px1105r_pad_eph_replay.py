"""A PX1105R flight log replays by itself: its pad context's ephemerides reach the replay through extract.py.

The PX1105R sends navigation subframes, not RTCM3, so until the GNSS task encoded them (PadEphRelay.h) its flight
logs held no ephemerides and a replay fused no satellite without a broadcast file (raw_replay --rinex). This runs
the whole chain on a synthetic flight, end to end, with the tools themselves:

1. tools/raw_replay/px_synth_log writes a session's sensor records as an OC log holds them: the IMU, the flight
   loop's state, the barometer and the receiver's SkyTraq frames (0xE5 and 0xDF at 20 Hz, and in its first seconds
   the navigation subframes of the satellites in view), from power-on to 8 s after ignition, for a made-up pad
   (30 N, 40 W). Its measurements are computed for that pad from the navigation frame fixture's satellites
   (tests_cpp/fixtures/skytraq_nav_frames.h); nothing in it is a recording.
2. raw_replay_mosaic --receiver px1105r --cold-start --records-out stands in for the flight computer: the firmware's
   own driver code, GNSS task hand-off (the mirror of main.cpp's, under RAW_REPLAY_PADEPH) and filter run over that
   session, and it writes the records the filter's task would have logged, the pad context among them. (No host
   build compiles main.cpp; tests/unit/test_px1105r_pad_eph_wiring.py pins its side of the hand-off.)
3. The flight log is the session from 4 s before ignition on (a flight computer's log starts 2-4 s before launch)
   with those records in it. In that span the receiver sent no navigation frame, so the pad context's PCX_EPH
   records are the only orbits the log holds.
4. tools/raw_replay/extract.py (its own main, as a flight log's) writes the events file.
5. raw_replay_mosaic --receiver px1105r replays it with no --rinex, the way a V10 flight log is replayed
   (--px-tag line, --px-seed-locks 1).

The control is the same log with the PCX_EPH records left out: a log from before this build. It fuses nothing.

The C++ side of each step is pinned in tests_cpp/test_pad_eph_relay.cpp (the encoder is exact, the relay loses
nothing, the pad context's records round-trip). Needs cmake and a C++17 compiler: skipped where there is none,
except on CI. RAW_REPLAY_TEST_BUILD names a build folder to keep between runs.
"""
from __future__ import annotations

import csv
import importlib.util
import math
import os
import shutil
import struct
import subprocess
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
RAW_REPLAY = REPO_ROOT / "tools" / "raw_replay"
if str(REPO_ROOT / "Data_Analysis") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "Data_Analysis"))

import extract_gnss_rtcm as rtcm  # noqa: E402
import plot_flight_data_mini as pfd  # noqa: E402

PREAMBLE = bytes([0xAA, 0x55, 0xAA, 0x55])
MSG_GNSS_RTCM, MSG_PAD_CONTEXT = 0x95, 0x9E
PCX_EPH = 5
NAV_IDS = (0xE0, 0xE2, 0xE6)       # SkyTraq navigation subframes: GPS, BeiDou D1, Galileo I/NAV
PRELAUNCH_S = 4.0                  # the flight log's start before ignition
SNAPSHOT_TIME_OFFSET = 196         # FlightSnapshotData.ekf_t_prev_us: the one record here not led by its time


def run(cmd, **kw):
    proc = subprocess.run([str(c) for c in cmd], capture_output=True, text=True, **kw)
    assert proc.returncode == 0, (f"{' '.join(str(c) for c in cmd)} exited {proc.returncode}:\n"
                                  f"{proc.stdout[-3000:]}\n{proc.stderr[-3000:]}")
    return proc


def load_extract():
    """tools/raw_replay/extract.py as a module, for the helpers its own receivers' cold starts use."""
    spec = importlib.util.spec_from_file_location("raw_replay_extract", RAW_REPLAY / "extract.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def records(path: Path):
    """An OC log's records, in file order: (message type, payload)."""
    raw = path.read_bytes()
    i = 0
    while i < len(raw):
        assert raw[i:i + 4] == PREAMBLE, f"{path.name}: no record at byte {i}"
        n = raw[i + 5]
        yield raw[i + 4], raw[i + 6:i + 6 + n]
        i += 8 + n


def frame(msg_type: int, payload: bytes) -> bytes:
    body = bytes([msg_type, len(payload)]) + payload
    return PREAMBLE + body + struct.pack(">H", pfd.crc16(body))


def record_time(msg_type: int, payload: bytes) -> int:
    return struct.unpack_from("<I", payload, SNAPSHOT_TIME_OFFSET if msg_type == pfd.MSG_SNAPSHOT else 0)[0]


def cold_start_events(session: Path, out: Path) -> None:
    """The session as raw_replay's events for a cold start on the pad: what extract.py --sbf and --sdr write for
    their receivers (the loop's IMU ticks and flags, the barometer, the receiver's frames), with the PX1105R's
    frames. T+0 is the loop's in-flight edge."""
    ex = load_extract()
    recs, _stats, config = ex.P.parse_binary_file(str(session))
    t_ref = int(recs["ISM6HG256"][0]["time_us"])
    ns = recs["NonSensor"]
    nt = ex.unwrap([r["time_us"] for r in ns], t_ref)
    ticks = sum((b["ekf_ticks"] - a["ekf_ticks"]) % 65536 for a, b in zip(ns, ns[1:]))
    ekf_rate = ticks / ((int(nt[-1]) - int(nt[0])) * 1e-6)
    in_flight = [r["rocket_state"] == ex.INFLIGHT for r in ns]
    t_inflight = int(nt[in_flight.index(True)])
    lines = [f"# cold start of {session.name}", f"META ekf_rate {ekf_rate:.3f}",
             f"META t_base_s {-t_inflight * 1e-6!r}", f"META t_inflight_us {t_inflight}",
             "META t_apogee_flag_us -1", "META t_landed_flag_us -1", "META ground_pressure_pa -1"]
    events, _n = ex.common_events(recs, config, ekf_rate, t_ref, lambda _tu, k: in_flight[k])
    frames, dropped = ex.P.join_gnss_rtcm(recs["GNSS_RTCM"])
    assert dropped == 0
    for tu32, fr in frames:
        tu = int(ex.unwrap([tu32], t_ref)[0])
        events.append((tu, 5, f"R {tu} {bytes(fr).hex()}"))
    events.sort(key=lambda e: (e[0], e[1]))
    out.write_text("\n".join(lines + [e[2] for e in events]) + "\n")


def flight_log(session: Path, filter_records: Path, out: Path, t_start_us: int, ephemerides: bool = True) -> None:
    """The log a flight computer would have written: the session's records from t_start_us on and, in time order
    among them, the filter's (raw_replay --records-out) from then on. ephemerides False leaves the pad context's
    PCX_EPH records out, as a build before PadEphRelay wrote none."""
    recs = [(record_time(t, p), 0, frame(t, p)) for t, p in records(session) if record_time(t, p) >= t_start_us]
    for line in filter_records.read_text().split("\n"):
        if not line:
            continue
        type_hex, payload_hex = line.split()
        t, p = int(type_hex, 16), bytes.fromhex(payload_hex)
        if record_time(t, p) < t_start_us:
            continue
        if not ephemerides and t == MSG_PAD_CONTEXT and p[4] == PCX_EPH:
            continue
        recs.append((record_time(t, p), 1, frame(t, p)))
    recs.sort(key=lambda r: (r[0], r[1]))
    out.write_bytes(b"".join(r[2] for r in recs))


def skytraq_ids(log: Path):
    """The message ID of each SkyTraq frame the log's GNSS_RTCM_MSG records hold."""
    recs, _stats, _config = pfd.parse_binary_file(str(log))
    frames, dropped = pfd.join_gnss_rtcm(recs.get("GNSS_RTCM") or [])
    assert dropped == 0
    return [bytes(f)[4] for _t, f in frames if bytes(f)[:2] == b"\xA0\xA1"]


def satellite(frame_bytes: bytes) -> str:
    """An RTCM3 ephemeris frame's satellite, as px_synth_log names them (G23, E11, C41)."""
    assert rtcm.frame_ok(frame_bytes), "the frame's CRC-24Q"
    e = rtcm.decode_eph(frame_bytes)
    assert e is not None, f"message {rtcm.message_type(frame_bytes)} is not an ephemeris"
    system = {1019: "G", 1046: "E", 1042: "C"}[rtcm.message_type(frame_bytes)]
    return f"{system}{e['sv']:02d}"


class Flight:
    """The synthetic truth (px_synth_log --truth): the pad, and the rocket straight up from it."""

    def __init__(self, path: Path):
        self.raw = dict(line.split(None, 1) for line in path.read_text().splitlines())
        self.lat, self.lon, self.height = (float(self.raw[k]) for k in ("pad_lat_deg", "pad_lon_deg", "pad_height_m"))
        self.ignition_us = int(self.raw["ignition_us"])
        self.in_view = sorted(s.split(":")[0] for s in self.raw["in_view"].split())

    def up(self, t_mcu_s: float):
        """Height above the pad (m) and climb rate (m/s) at an MCU time."""
        g, acc, burn = (float(self.raw[k]) for k in ("gravity_mps2", "burn_acc_mps2", "burn_s"))
        dt = t_mcu_s - self.ignition_us * 1e-6
        if dt < 0.0:
            return 0.0, 0.0
        if dt < burn:
            return 0.5 * acc * dt * dt, acc * dt
        vb, hb, dt = acc * burn, 0.5 * acc * burn * burn, dt - burn
        return hb + vb * dt - 0.5 * g * dt * dt, vb - g * dt


class Replay:
    """One raw_replay run's CSV and summary."""

    def __init__(self, csv_path: Path, stderr: str):
        with open(csv_path) as fh:
            self.rows = list(csv.DictReader(fh))
        self.stderr = stderr
        # the rows on which the filter closed an epoch: its counts are that epoch's
        self.epochs = [b for a, b in zip(self.rows, self.rows[1:]) if a["epochs"] != b["epochs"]]

    def total(self, col: str) -> int:
        return sum(int(r[col]) for r in self.epochs)

    def errors(self, flight: Flight):
        """The worst horizontal (m), height (m) and climb-rate (m/s) error against the truth, over every row."""
        worst = [0.0, 0.0, 0.0]
        for r in self.rows:
            h, v = flight.up(float(r["t_mcu_s"]))
            north = math.radians(float(r["lat_deg"]) - flight.lat) * 6371000.0
            east = math.radians(float(r["lon_deg"]) - flight.lon) * 6371000.0 * math.cos(math.radians(flight.lat))
            worst[0] = max(worst[0], math.hypot(north, east))
            worst[1] = max(worst[1], abs(float(r["h_m"]) - (flight.height + h)))
            worst[2] = max(worst[2], abs(-float(r["vd"]) - v))
        return worst


@pytest.fixture(scope="module")
def chain(tmp_path_factory):
    compilers = [os.environ.get("CXX"), "c++", "g++", "clang++"]
    missing = [name for name, found in (("cmake", shutil.which("cmake")),
                                        ("a C++ compiler", any(c and shutil.which(c) for c in compilers)))
               if not found]
    if missing:
        what = f"{' and '.join(missing)} not found: the replay harness cannot be built"
        if os.environ.get("CI"):
            pytest.fail(what + " on this CI runner")
        pytest.skip(what + " here")
    build = Path(os.environ.get("RAW_REPLAY_TEST_BUILD") or tmp_path_factory.mktemp("raw_replay_build"))
    work = tmp_path_factory.mktemp("px1105r_pad_eph")
    run(["cmake", "-S", RAW_REPLAY, "-B", build, "-DCMAKE_BUILD_TYPE=Release"])
    run(["cmake", "--build", build, "--target", "raw_replay_mosaic", "px_synth_log", "-j", os.cpu_count() or 2])
    replay, synth = build / "raw_replay_mosaic", build / "px_synth_log"

    # 1. the synthetic session
    session, truth = work / "session.bin", work / "truth.txt"
    run([synth, "--out", session, "--truth", truth])
    flight = Flight(truth)

    # 2. the stand-in for the flight computer: the firmware's filter over the session, and its records
    cold_start_events(session, work / "session.events")
    onboard = run([replay, "--receiver", "px1105r", "--cold-start", "--in", work / "session.events",
                   "--out", work / "onboard.csv", "--records-out", work / "onboard.rec"])

    # 3-5. the flight log, extract.py, and the replay with no --rinex; then the control without PCX_EPH
    t_start = flight.ignition_us - int(PRELAUNCH_S * 1e6)
    out = {"flight": flight, "work": work, "session": session,
           "onboard": Replay(work / "onboard.csv", onboard.stderr), "onboard_rec": work / "onboard.rec"}
    for name, ephemerides in (("log", True), ("control", False)):
        log, events = work / f"{name}.bin", work / f"{name}.events"
        flight_log(session, work / "onboard.rec", log, t_start, ephemerides)
        run([sys.executable, RAW_REPLAY / "extract.py", log, events, "--blob", "none"])
        proc = run([replay, "--receiver", "px1105r", "--in", events, "--out", work / f"{name}.csv",
                    "--px-tag", "line", "--px-seed-locks", "1"])
        out[name] = {"bin": log, "events": events.read_text().split("\n"),
                     "replay": Replay(work / f"{name}.csv", proc.stderr)}
    return out


def test_the_session_has_gps_galileo_and_beidou_in_view(chain):
    flight = chain["flight"]
    assert len(flight.in_view) >= 5, flight.in_view
    assert {s[0] for s in flight.in_view} == {"G", "E", "C"}, flight.in_view
    # the receiver sent their navigation frames once, well before the flight log's span
    ids = skytraq_ids(chain["session"])
    assert sum(1 for i in ids if i in NAV_IDS) == int(flight.raw["nav_frames"]) > 0
    assert ids.count(0xE5) == ids.count(0xDF) == int(flight.raw["epochs"])


def test_the_stand_in_flight_fuses_the_satellites_it_decoded(chain):
    flight, onboard = chain["flight"], chain["onboard"]
    n = len(flight.in_view)
    assert f"ephemerides 0 pad + {n} in flight" in onboard.stderr, onboard.stderr[-2000:]
    assert max(int(r["eph_sats"]) for r in onboard.rows) == n
    assert onboard.total("used_pr") >= 10 * (n - 1) and onboard.total("used_rr") >= 100 * (n - 1)
    # a consistent flight: the filter's own estimate stays on the truth
    horizontal, height, climb = onboard.errors(flight)
    assert horizontal < 3.0 and height < 3.0 and climb < 1.0, (horizontal, height, climb)


def test_the_pad_context_holds_each_satellites_ephemeris_as_rtcm3(chain):
    flight = chain["flight"]
    pcx = [bytes.fromhex(line.split()[1]) for line in chain["onboard_rec"].read_text().split("\n")
           if line.startswith("9e ")]
    eph = [p[7:] for p in pcx if p[4] == PCX_EPH]
    assert sorted(satellite(f) for f in eph) == flight.in_view
    # numbered as a launch's records are, and each within the record's room
    assert [p[5] for p in pcx if p[4] == PCX_EPH] == list(range(len(eph)))
    assert all(p[6] == len(eph) for p in pcx if p[4] == PCX_EPH)
    assert all(len(f) <= 78 for f in eph)   # PCX_EPH_MAX_FRAME


def test_the_flight_log_holds_no_orbit_but_the_pad_contexts(chain):
    for name in ("log", "control"):
        ids = skytraq_ids(chain[name]["bin"])
        assert ids.count(0xE5) >= 100 and not [i for i in ids if i in NAV_IDS], name
    recs, _stats, _config = pfd.parse_binary_file(str(chain["log"]["bin"]))
    ctx = pfd.join_pad_context(recs["PadContext"])
    assert sorted(satellite(bytes(f)) for f in ctx["eph_frames"]) == chain["flight"].in_view
    assert "eph" not in ctx["missing"] and "nav" not in ctx["missing"] and "cov" not in ctx["missing"]


def test_extract_passes_every_ephemeris_on(chain):
    events = chain["log"]["events"]
    peph = [bytes.fromhex(line.split()[1]) for line in events if line.startswith("PEPH ")]
    assert sorted(satellite(f) for f in peph) == chain["flight"].in_view
    # the frames the filter's task wrote, byte for byte
    wrote = [bytes.fromhex(line.split()[1])[7:] for line in chain["onboard_rec"].read_text().split("\n")
             if line.startswith("9e ") and bytes.fromhex(line.split()[1])[4] == PCX_EPH]
    assert peph == wrote
    assert sum(1 for line in events if line.startswith("S ")) == 1      # the filter's own state as the start
    assert not [line for line in events if line.startswith("R ") and line.split()[2][8:10] in ("e0", "e2", "e6")]


def test_the_log_replays_with_no_rinex_and_fuses_its_satellites(chain):
    flight, replay = chain["flight"], chain["log"]["replay"]
    n = len(flight.in_view)
    assert f"ephemerides {n} pad + 0 in flight" in replay.stderr, replay.stderr[-2000:]
    assert max(int(r["eph_sats"]) for r in replay.rows) == n
    # nearly every epoch fuses every satellite's Doppler, the once-a-second ones its pseudorange too
    full_rr = [r for r in replay.epochs if int(r["used_rr"]) >= n - 1]
    full_pr = [r for r in replay.epochs if int(r["used_pr"]) >= n - 1]
    assert len(replay.epochs) >= 100 and len(full_rr) >= 0.9 * len(replay.epochs), (len(full_rr), len(replay.epochs))
    assert len(full_pr) >= 8, len(full_pr)
    # in flight too, and none of them refused: the orbits are the ones the measurements were made with
    assert [r for r in full_rr if r["in_flight"] == "1"] and [r for r in full_pr if r["in_flight"] == "1"]
    assert replay.total("rej_pr") + replay.total("rej_rr") <= 0.02 * (replay.total("used_pr") + replay.total("used_rr"))
    horizontal, height, climb = replay.errors(flight)
    assert horizontal < 3.0 and height < 3.0 and climb < 1.0, (horizontal, height, climb)


def test_without_the_pad_contexts_ephemerides_the_same_log_fuses_nothing(chain):
    control = chain["control"]
    assert not [line for line in control["events"] if line.startswith("PEPH ")]
    replay = control["replay"]
    assert "ephemerides 0 pad + 0 in flight" in replay.stderr, replay.stderr[-2000:]
    assert max(int(r["eph_sats"]) for r in replay.rows) == 0
    assert len(replay.epochs) >= 100      # the same epochs reach the filter
    assert replay.total("used_pr") == 0 and replay.total("used_rr") == 0
