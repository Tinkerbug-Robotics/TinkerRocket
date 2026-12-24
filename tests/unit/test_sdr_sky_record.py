"""The gnss-sdr-dev board's sky in a flight log: its 4001 sub-type 10, in the extractor and in the flight report.

RTCM3 has no message for where a satellite is in the sky, so the board says
it in one of its own, after the fix message once a second from its first fix:
every satellite an L1 channel tracks, with the elevation and azimuth of the
last fix that solved with it, or none while no fix has (TinkerRocket-GNSS
issue 67). The flight computer logs the frame among the board's. S1 and S0
are the frames the board's own tests pin. No flight has the message yet, so
the log here is the board's recorded stream (test_sdr_rtcm_record.py's
fixture, of 2026-11-02) with sky frames put in behind its fix.
"""

from __future__ import annotations

import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
if str(REPO_ROOT / "Data_Analysis") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "Data_Analysis"))
if str(Path(__file__).resolve().parent) not in sys.path:
    sys.path.insert(0, str(Path(__file__).resolve().parent))

import extract_gnss_rtcm as ext              # noqa: E402
from flight_report import gnss_cn0           # noqa: E402
from flight_report.flight import Flight      # noqa: E402
from test_gnss_rtcm_record import rtcm_frame                     # noqa: E402
from test_sdr_rtcm_record import build_log, frames_of, stream    # noqa: E402

# Week 2449, 60,986.8 s: G16 at 47 deg, azimuth 123; E04 at 9 and 0; C37 at 90 and 359; G26 tracked, in no fix yet.
S1 = bytes.fromhex("D30015FA1A09910E8A56C040105E7B441200A5B5671AFFFFF9E968")
# The last millisecond of the same week, no satellites.
S0 = bytes.fromhex("D30009FA1A099190320FFC003EE3D2")
# The satellites of the fixture's ten epochs.
FIXTURE_SATS = [("G", 4), ("G", 16), ("G", 26), ("G", 27), ("G", 31),
                ("E", 2), ("E", 3), ("E", 5), ("E", 8), ("E", 16), ("E", 25),
                ("C", 13), ("C", 20), ("C", 23), ("C", 28), ("C", 32), ("C", 37), ("C", 38)]


def sky_frame(week: int, tow_ms: int, sats, count=None, after: bytes = b"") -> bytes:
    """A sky frame from its codes: (system, PRN, elevation, azimuth) a satellite, as sent."""
    n = len(sats) if count is None else count
    v = (4001 << 60) | (10 << 56) | (week << 40) | (tow_ms << 10) | (n << 4)
    pay = v.to_bytes(9, "big")
    for sys_, prn, el, az in sats:
        pay += ((("GECJ".index(sys_) << 6 | prn) << 16) | (el << 9) | az).to_bytes(3, "big")
    return rtcm_frame(pay + after)


def test_the_goldens_are_good_frames():
    assert len(S1) == 27 and len(S0) == 15
    for f in (S1, S0):
        assert ext.frame_ok(f) and ext.message_type(f) == 4001 and f[4] & 0x0F == ext.TR_SKY
    assert sky_frame(2449, 60_986_800, [("G", 16, 47, 123), ("E", 4, 9, 0), ("C", 37, 90, 359),
                                        ("G", 26, 127, 511)]) == S1
    assert sky_frame(2449, 604_799_999, []) == S0


def test_decodes_the_boards_sky():
    s = ext.decode_sky(S1)
    assert (s["week"], s["tow_ms"]) == (2449, 60_986_800)
    assert [(x["sys"], x["prn"], x["el_deg"], x["az_deg"]) for x in s["sats"]] == [
        ("G", 16, 47, 123), ("E", 4, 9, 0), ("C", 37, 90, 359), ("G", 26, None, None)]
    assert ext.decode_sky(S0) == {"week": 2449, "tow_ms": 604_799_999, "sats": []}
    assert ext.sky_lines(s) == ["GPS     G16 47/123, G26 -", "Galileo E04 9/0", "BeiDou  C37 90/359"]


def test_a_frame_short_of_its_satellites_is_refused_and_bytes_after_them_are_left():
    sats = [("G", 16, 47, 123), ("J", 2, 9, 0), ("C", 37, 90, 359)]
    assert ext.decode_sky(sky_frame(2449, 1000, sats, count=4)) is None       # 9 + 3 * 4 bytes are not there
    assert ext.decode_sky(S1[:-3]) is None and ext.decode_sky(S0[:-1]) is None and ext.decode_sky(b"") is None
    whole = ext.decode_sky(sky_frame(2449, 1000, sats))
    assert [x["sys"] for x in whole["sats"]] == ["G", "J", "C"]
    assert ext.decode_sky(sky_frame(2449, 1000, sats, after=b"\xff" * 7)) == whole   # a later revision's bytes
    assert len(ext.decode_sky(sky_frame(2449, 1000, sats, count=2))["sats"]) == 2
    assert ext.decode_sky(frames_of(stream())[0]) is None                     # the board's fix, sub-type 2
    assert ext.decode_sky(frames_of(stream())[5]) is None                     # a 1077


def test_a_code_past_the_range_is_no_value():
    """127 and 511 are what the board sends for a satellite no fix has solved with; the codes between are no more a
    place in the sky than they are."""
    codes = [("G", 1, 0, 0), ("G", 2, 90, 359), ("G", 3, 91, 360), ("G", 4, 126, 510), ("G", 5, 127, 511),
             ("G", 6, 127, 45), ("G", 7, 30, 511)]
    got = [(x["el_deg"], x["az_deg"]) for x in ext.decode_sky(sky_frame(2449, 1000, codes))["sats"]]
    assert got == [(0, 0), (90, 359), (None, None), (None, None), (None, None), (None, 45), (30, None)]
    assert ext.sky_lines(ext.decode_sky(sky_frame(2449, 1000, codes[4:]))) == ["GPS     G05 -, G06 -/45, G07 30/-"]


def test_the_extractor_lists_the_last_sky(tmp_path, capsys):
    fr = frames_of(stream())
    log = build_log(tmp_path, [fr[0], S0] + fr[1:9] + [S1] + fr[9:])
    assert ext.main([str(log)]) == 0
    out = capsys.readouterr().out
    assert "0 incomplete, 0 bad CRC" in out and "4001 x13" in out
    assert ("  the board's sky (2 messages; the last, GPS week 2449, 60986.8 s): 4 satellites tracked, "
            "3 placed by a fix (elevation/azimuth, deg; - until a fix has solved with it)\n"
            "    GPS     G16 47/123, G26 -\n"
            "    Galileo E04 9/0\n"
            "    BeiDou  C37 90/359\n") in out
    assert "TinkerRocket 4001 (gnss-sdr-dev): 10 epochs, 1 fixes (1 valid)" in out   # the other sub-types as before
    es = ext.epoch_summary(ext.extract(log)[0])
    assert es["tr_sky"] == 2 and es["sky"] == ext.decode_sky(S1)
    assert S1 in (tmp_path / "flight.rtcm3").read_bytes()                     # still in the stream it writes

    # One that says nothing is said in one line, and a log without the message says nothing of it.
    assert ext.main([str(build_log(tmp_path, [fr[0], S0] + fr[5:]))]) == 0
    out = capsys.readouterr().out
    assert "the board's sky (1 message; the last, GPS week 2449, 604800.0 s): 0 satellites tracked" in out
    assert ext.main([str(build_log(tmp_path, fr))]) == 0
    assert "sky" not in capsys.readouterr().out


def lanes(log: Path) -> dict:
    got = gnss_cn0.read(Flight.from_bin(log))
    assert got.receiver == gnss_cn0.GNSS_BOARD
    return {ln.name: (ln.elev, ln.elev_from) for ln in got.lanes}


def test_the_reports_lanes_take_the_boards_elevations(tmp_path):
    """The board's recorded epochs with no ephemeris among them: a lane has the elevation the board's sky message gave
    its satellite, and only that."""
    fr = frames_of(stream())
    epochs = fr[5:]                                                           # ten of 1077, 1097, 1127 and a 4001
    names = [f"{s}{p:02d}" for s, p in FIXTURE_SATS]

    before = lanes(build_log(tmp_path, [fr[0]] + epochs))
    assert sorted(before) == sorted(names) and set(before.values()) == {(None, None)}

    # The pinned frame lists three of these satellites, one of them without an elevation, and E04, which the epochs
    # do not have: no lane is made for it.
    got = lanes(build_log(tmp_path, [fr[0], S0, S1] + epochs))
    assert got == {**before, "G16": (47.0, gnss_cn0.RECEIVER), "C37": (90.0, gnss_cn0.RECEIVER)}

    # Every satellite of the epochs listed: every lane has the board's elevation for it, whichever second it came in.
    sats = [(s, p, 5 + 4 * k, (20 * k) % 360) for k, (s, p) in enumerate(FIXTURE_SATS)]
    first = sky_frame(2443, 156_619_277, sats[:12] + [(s, p, 127, 511) for s, p, _el, _az in sats[12:]])
    second = sky_frame(2443, 156_620_277, [(s, p, el + 1, az) for s, p, el, az in sats])
    got = lanes(build_log(tmp_path, [fr[0], first] + epochs[:20] + [fr[0], second] + epochs[20:]))
    want = {f"{s}{p:02d}": (float(el + (k >= 12)), gnss_cn0.RECEIVER) for k, (s, p, el, _az) in enumerate(sats)}
    assert got == want

    # With the stream's own ephemerides in it and no fix from the flight computer, nothing is worked out beside them.
    assert lanes(build_log(tmp_path, [fr[0], S1] + fr[1:])) == {
        **before, "G16": (47.0, gnss_cn0.RECEIVER), "C37": (90.0, gnss_cn0.RECEIVER)}
