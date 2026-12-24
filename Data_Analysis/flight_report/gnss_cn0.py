"""Per-satellite C/N0 from whatever detailed GNSS data a log carries.

The waterfall in the GNSS Signal section needs one thing from a log: for each
measurement epoch the receiver sent, which satellites it reported and how strong
each one was. Four kinds of record carry that, and a log has at most one or two:

  RTCM3 MSM4-7   in GNSS_RTCM records: the TinkerRocket GNSS board on a Mantis
                 V10 (MSM7 at 100 epochs a second), the LC86G on a Beetle (1 a
                 second)
  SBF MeasEpoch  in GNSS_RTCM records: the Septentrio mosaic-G5 on a V9 (20 a
                 second, every band)
  SkyTraq 0xE5   in GNSS_RTCM records: the PX1105R and PX100 (20 a second)
  GNSS_SAT       its own record (0x90): a u-blox receiver's satellite list, one
                 C/N0 a satellite each fix

Nothing is interpolated or resampled: a column of the matrix is one epoch the
receiver sent, a row one satellite on one signal, and a cell is empty where the
receiver sent the epoch without that satellite.

Elevations. A lane carries its satellite's elevation at the start of the log,
and the lanes of a system go highest first. Three of the four sources report
one (SBF SatVisibility, SkyTraq 0xE8, the satellite list). RTCM3 has no message
for it, so the GNSS board says it in one of its own, 4001 sub-type 10 (tr_sky),
once a second from its first fix: a board whose firmware is older than that
message sends none, nor does the LC86G. As everywhere here, the first value the
log gives for a satellite is the one its lane takes. For a satellite no source
reports (on the board: one no fix has solved with yet), the
elevation is worked out from its broadcast ephemeris (gnss_ephemeris) where the
RTCM3 or the pad context (PadContext, 0x9E: the ones the flight computer held at
launch) holds one of the day, as seen from the log's first fix at its first
epoch. Beside a receiver that gives raw epochs (the GNSS board, the mosaic, the
PX1105R and PX100) the satellite list is the flight computer's own (gnss_sat_from_raw.h,
once a second on the ground), its elevations worked out there: those come last,
for a satellite the log has no ephemeris for. Lane.elev_from says which a lane
has; a satellite with none of them has none.

Time. Each epoch carries the receiver's own GPS time stamp. Where the log has
the flight computer's GPS-to-MCU clock line (GnssClock, 0x9D) the stamp goes
through it, the same mapping the firmware uses, on the log's 32-bit clock
(gnss_clock_logged_us: the line's own reference is 64 bits, #1626 T9), so an
epoch sits on the log clock where the receiver measured it rather than where its
bytes arrived. Without a line the epochs keep their own spacing and take the median
arrival offset, which leaves them late by the link's typical latency (tens of ms)
but never reorders or bunches them.
"""

from __future__ import annotations

import math
import struct
import sys
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any, Optional

import numpy as np

_PARENT = Path(__file__).resolve().parent.parent
if str(_PARENT) not in sys.path:
    sys.path.insert(0, str(_PARENT))

from plot_flight_data_mini import (  # noqa: E402
    gnss_clock_logged_us,
    join_gnss_rtcm,
    sbf_block_number,
    skytraq_frame_body,
    split_gnss_raw_frames,
)

from . import gnss_ephemeris  # noqa: E402

WEEK_MS = 604_800_000
DAY_MS = 86_400_000
# GPS - UTC. GLONASS stamps its MSM epochs in Moscow time (UTC + 3 h), so its
# epochs need this to land on the GPS ones; 18 s since 2017-01-01 and no change
# announced.
GPS_UTC_LEAP_S = 18
BDS_GPS_S = 14                    # BeiDou time runs 14 s behind GPS time

# The systems drawn, and the order the lanes go in: GPS, Galileo, BeiDou, then
# GLONASS and QZSS. SBAS and NavIC are left out.
SYSTEMS = "GECRJ"
SYSTEM_NAMES = {"G": "GPS", "E": "Galileo", "C": "BeiDou", "R": "GLONASS", "J": "QZSS"}
BANDS = ("L1", "L5")

# Where a lane's elevation comes from: the receiver's own word, worked out here
# from an ephemeris in the log, or worked out by the flight computer.
RECEIVER, LOG, FLIGHT_COMPUTER = "receiver", "log", "flight computer"

GNSS_BOARD = "The TinkerRocket GNSS board"

@dataclass
class Lane:
    """One row of the waterfall: a satellite on one band."""

    sys: str
    prn: int
    band: str
    signal: str                   # the signal drawn, e.g. "L1 C/A", "B1C P"
    elev: Optional[float] = None  # degrees, the first the log reports, or worked out
    elev_from: Optional[str] = None   # whose it is: RECEIVER, LOG or FLIGHT_COMPUTER

    @property
    def name(self) -> str:
        return f"{self.sys}{self.prn:02d}"


@dataclass
class Cn0Log:
    """Every epoch's C/N0 for every satellite drawn, on the report's clock."""

    source: str                   # "RTCM3 MSM7", "SBF MeasEpoch", "raw measurements (0xE5)", ...
    receiver: str                 # what sent it, as far as the log says, capitalized
    t: np.ndarray                 # epoch times, s since flight.t0_us
    step_s: float                 # the receiver's epoch spacing (median)
    lanes: list[Lane]
    cn0: np.ndarray               # [lane, epoch] dB-Hz; NaN where no measurement
    resolution_dbhz: float        # the step the receiver reports C/N0 in
    timed_by_clock: bool          # True: GPS time through the clock line
    frames: int = 0               # source frames read (records for GNSS_SAT)
    dropped: int = 0              # frames lost on the link (a part missing)
    not_drawn: list[str] = field(default_factory=list)  # signals in the log left out
    has_fix: bool = True          # a dated 3D fix, without which no elevation is worked out here


# --------------------------------------------------------------------- epochs
# Each reader returns (epochs, frames, dropped, resolution, receiver, signals not
# drawn) where an epoch is {"tow": GPS ms into the week, "arr": arrival time_us,
# "m": {(sys, prn, band): {signal name: (preference, cn0)}}}.

def _put(meas: dict, key, name: str, pref: int, cn0: float) -> None:
    """Every signal a satellite reports on a band; _build keeps one per lane."""
    meas.setdefault(key, {})[name] = (pref, cn0)


# RTCM3 MSM. Message number // 10 -> system; % 10 -> MSM kind. Per kind: bits of
# satellite data per satellite, bits of signal data per cell ahead of the CNR
# field, the CNR field's width and its scale (RTCM 10403.3, DF397-DF420).
_MSM_SYS = {107: "G", 108: "R", 109: "E", 111: "J", 112: "C"}
_MSM_LAYOUT = {4: (18, 42, 6, 1.0), 5: (36, 42, 6, 1.0), 6: (18, 55, 10, 1 / 16), 7: (36, 55, 10, 1 / 16)}
# Signal ID -> (band, name, preference: lower is drawn first) per system.
_L1C = {2: ("L1", "L1 C/A", 0), 31: ("L1", "L1C P", 1), 32: ("L1", "L1C D+P", 2), 30: ("L1", "L1C D", 3),
        4: ("L1", "L1 Z", 4), 3: ("L1", "L1 P", 5),
        23: ("L5", "L5 Q", 0), 24: ("L5", "L5 I+Q", 1), 22: ("L5", "L5 I", 2)}
_MSM_SIGNALS = {
    "G": _L1C, "J": _L1C,
    "R": {2: ("L1", "L1 C/A", 0), 3: ("L1", "L1 P", 1)},
    "E": {2: ("L1", "E1 C", 0), 5: ("L1", "E1 B+C", 1), 4: ("L1", "E1 B", 2), 6: ("L1", "E1 A+B+C", 3),
          3: ("L1", "E1 A", 4), 23: ("L5", "E5a Q", 0), 24: ("L5", "E5a I+Q", 1), 22: ("L5", "E5a I", 2)},
    "C": {31: ("L1", "B1C P", 0), 32: ("L1", "B1C D+P", 1), 30: ("L1", "B1C D", 2), 2: ("L1", "B1I", 3),
          4: ("L1", "B1 I+Q", 4), 3: ("L1", "B1Q", 5),
          23: ("L5", "B2a P", 0), 24: ("L5", "B2a D+P", 1), 22: ("L5", "B2a D", 2)},
}
RTCM_TR_MESSAGE = 4001            # the GNSS board's own frame: present means the board sent the MSM
RTCM_TR_SKY = 10                  # its sub-type that says where each tracked satellite is in the sky
_TR_SKY_SYS = "GECJ"              # the sky message's 2-bit system


def _rtcm_type(frame: bytes) -> int:
    return (frame[3] << 4) | (frame[4] >> 4)


def _crc24q_table() -> list[int]:
    table = []
    for i in range(256):
        crc = i << 16
        for _ in range(8):
            crc <<= 1
            if crc & 0x1000000:
                crc ^= 0x1864CFB
        table.append(crc & 0xFFFFFF)
    return table


_CRC24Q = _crc24q_table()


def _crc24q(data: bytes) -> int:
    """CRC-24Q a byte at a time: the same value as extract_gnss_rtcm.crc24q's bit
    loop, about eight times faster, which is most of this section's time on a
    100-epoch-a-second log (and more again in the browser)."""
    crc = 0
    table = _CRC24Q
    for b in data:
        crc = ((crc << 8) & 0xFFFFFF) ^ table[(crc >> 16) ^ b]
    return crc


def _rtcm_ok(frame: bytes) -> bool:
    """A whole RTCM3 frame: its length and its CRC-24Q (extract_gnss_rtcm.frame_ok)."""
    if len(frame) < 6 or frame[0] != 0xD3 or frame[1] & 0xFC:
        return False
    if len(frame) != ((frame[1] & 0x03) << 8 | frame[2]) + 6:
        return False
    return _crc24q(frame[:-3]) == int.from_bytes(frame[-3:], "big")


def msm_cn0(frame: bytes) -> Optional[tuple[str, Optional[int], list[tuple[int, int, float]]]]:
    """(system, GPS ms into the week or None, [(prn, signal id, C/N0 dB-Hz)]) of an
    MSM4-7 frame, None for anything else.

    BeiDou's epoch is moved onto GPS time; GLONASS's (day of week and Moscow
    time of day) too, unless it says its day is unknown, which leaves None.
    """
    mt = _rtcm_type(frame)
    sys_ = _MSM_SYS.get(mt // 10)
    kind = mt % 10
    if sys_ is None or kind not in _MSM_LAYOUT:
        return None
    body = frame[3:-3]
    n = 8 * len(body)
    v = int.from_bytes(body, "big")

    def get(pos: int, w: int) -> int:
        return (v >> (n - pos - w)) & ((1 << w) - 1)

    if n < 169:
        return None
    epoch = get(24, 30)
    sat_mask, sig_mask = get(73, 64), get(137, 32)
    sats = [i + 1 for i in range(64) if sat_mask >> (63 - i) & 1]
    sigs = [i + 1 for i in range(32) if sig_mask >> (31 - i) & 1]
    ncell = len(sats) * len(sigs)
    if ncell > 64 or 169 + ncell > n:
        return None
    cell_mask = get(169, ncell)
    cells = [(s, g) for k, (s, g) in enumerate((s, g) for s in sats for g in sigs)
             if cell_mask >> (ncell - 1 - k) & 1]
    sat_bits, ahead, width, scale = _MSM_LAYOUT[kind]
    pos = 169 + ncell + len(sats) * sat_bits + len(cells) * ahead
    if pos + len(cells) * width > n:
        return None
    out = [(s, g, get(pos + i * width, width) * scale) for i, (s, g) in enumerate(cells)]

    if sys_ == "C":
        tow: Optional[int] = (epoch + BDS_GPS_S * 1000) % WEEK_MS
    elif sys_ == "R":
        dow, tod = epoch >> 27, epoch & 0x7FFFFFF
        tow = None if dow > 6 else (dow * DAY_MS + tod - 3 * 3_600_000 + GPS_UTC_LEAP_S * 1000) % WEEK_MS
    else:
        tow = epoch
    return sys_, tow, out


def tr_sky(frame: bytes) -> Optional[list[tuple[str, int, Optional[float]]]]:
    """[(system, PRN, elevation deg or None)] of the GNSS board's sky message, a
    whole 4001 sub-type 10 frame (header and CRC still on it, the CRC the
    caller's to check); None for any other frame and for one cut short of the
    satellites it counts.

    Every satellite an L1 channel tracks, with where the last fix that solved
    with it put it. After the message number and sub-type: the fix's GPS week
    (16 bits) and ms into it (30), the count (6), 4 bits kept back, then 24 bits
    a satellite: system (2: GPS, Galileo, BeiDou, QZSS), PRN (6), elevation (7,
    whole degrees) and azimuth (9, not drawn here; extract_gnss_rtcm.decode_sky
    reads the whole message). An elevation code past 90 is none (the board
    sends 127): the board tracks the satellite and no fix has solved with it
    yet, which is not a satellite on the horizon. Bytes after the satellites are
    a later revision's and are left alone.
    """
    body = frame[3:-3]
    if len(body) < 9 or _rtcm_type(frame) != RTCM_TR_MESSAGE or body[1] & 0x0F != RTCM_TR_SKY:
        return None
    n = (body[7] & 0x03) << 4 | body[8] >> 4
    if len(body) < 9 + 3 * n:
        return None
    out = []
    for k in range(9, 9 + 3 * n, 3):
        el = body[k + 1] >> 1
        out.append((_TR_SKY_SYS[body[k] >> 6], body[k] & 0x3F, float(el) if el <= 90 else None))
    return out


def _read_rtcm(frames) -> Optional[tuple]:
    epochs: dict[int, dict] = {}
    elev: dict[tuple[str, int], float] = {}
    n_frames = 0
    board = False
    not_drawn: set[str] = set()
    kinds: set[int] = set()
    for t_us, f in frames:
        if not _rtcm_ok(f):
            continue
        mt = _rtcm_type(f)
        if mt == RTCM_TR_MESSAGE:
            board = True
            for sys_, prn, el in tr_sky(f) or ():
                if el is not None:
                    elev.setdefault((sys_, prn), el)
            continue
        got = msm_cn0(f)
        if got is None:
            continue
        sys_, tow, cells = got
        n_frames += 1
        if tow is None or sys_ not in SYSTEMS:
            continue
        kinds.add(mt % 10)
        ep = epochs.setdefault(tow, {"tow": tow, "arr": t_us, "m": {}})
        ep["arr"] = min(ep["arr"], t_us)
        table = _MSM_SIGNALS[sys_]
        for prn, sig, cn0 in cells:
            info = table.get(sig)
            if info is None:
                not_drawn.add(f"{SYSTEM_NAMES[sys_]} signal {sig}")
                continue
            band, name, pref = info
            _put(ep["m"], (sys_, prn, band), name, pref, cn0)
    if not epochs:
        return None
    msm = "/".join(f"MSM{k}" for k in sorted(kinds))
    res = 1 / 16 if kinds <= {6, 7} else 1.0
    receiver = GNSS_BOARD if board else "An RTCM3 receiver (the Beetle's LC86G sends this)"
    return (f"RTCM3 {msm}", receiver, list(epochs.values()), n_frames, res, sorted(not_drawn)), elev


# SBF MeasEpoch (4027) and SatVisibility (4012), from the SBF reference guide.
SBF_MEAS_EPOCH, SBF_SAT_VISIBILITY = 4027, 4012
# Signal number -> (band, name, preference) per system; the rest (L2, E6, E5b,
# B2I, B3, L-band) are not drawn.
_SBF_SIGNALS = {
    0: ("G", "L1", "L1 C/A", 0), 5: ("G", "L1", "L1C", 1), 1: ("G", "L1", "L1 P(Y)", 2),
    4: ("G", "L5", "L5", 0),
    8: ("R", "L1", "L1 C/A", 0), 9: ("R", "L1", "L1 P", 1),
    17: ("E", "L1", "E1", 0), 20: ("E", "L5", "E5a", 0),
    13: ("C", "L1", "B1C", 0), 28: ("C", "L1", "B1I", 1), 14: ("C", "L5", "B2a", 0),
    6: ("J", "L1", "L1 C/A", 0), 32: ("J", "L1", "L1C", 1), 38: ("J", "L1", "L1C/B", 2), 33: ("J", "L1", "L1S", 3),
    26: ("J", "L5", "L5", 0),
}
_SBF_SIGNAL_NAMES = {2: "GPS L2P", 3: "GPS L2C", 10: "GLONASS L2P", 11: "GLONASS L2 C/A", 12: "GLONASS L3",
                     19: "Galileo E6", 21: "Galileo E5b", 22: "Galileo E5 AltBOC", 29: "BeiDou B2I",
                     30: "BeiDou B3I", 34: "BeiDou B2b", 7: "QZSS L2C", 27: "QZSS L6"}


def sbf_satellite(svid: int) -> Optional[tuple[str, int]]:
    """(system, PRN) of an SBF SVID, None for SBAS, NavIC and the unknown."""
    if 1 <= svid <= 37:
        return "G", svid
    if 38 <= svid <= 61:
        return "R", svid - 37
    if 63 <= svid <= 68:
        return "R", svid - 38
    if 71 <= svid <= 106:
        return "E", svid - 70
    if 141 <= svid <= 180:
        return "C", svid - 140
    if 223 <= svid <= 245:
        return "C", svid - 182
    if 181 <= svid <= 190:
        return "J", svid - 180
    return None


def _sbf_signal(type_byte: int, obs_info: int) -> int:
    lo = type_byte & 0x1F
    return (obs_info >> 3) + 32 if lo == 31 else lo


def _sbf_cn0(raw: int, sig: int) -> Optional[float]:
    if raw == 255:
        return None
    return raw * 0.25 + (0.0 if sig in (1, 2) else 10.0)


def sbf_meas_epoch_cn0(block: bytes) -> Optional[tuple[int, list[tuple[str, int, int, float]]]]:
    """(TOW ms, [(system, PRN, signal number, C/N0 dB-Hz)]) of a MeasEpoch block."""
    if len(block) < 20:
        return None
    tow = struct.unpack_from("<I", block, 8)[0]
    if tow == 0xFFFFFFFF:
        return None
    n1, sb1, sb2 = block[14], block[15], block[16]
    out = []
    p = 20
    for _ in range(n1):
        if p + 20 > len(block) or sb1 < 20:
            break
        typ, svid, cn0, obs, n2 = block[p + 1], block[p + 2], block[p + 15], block[p + 18], block[p + 19]
        sat = sbf_satellite(svid)
        sig = _sbf_signal(typ, obs)
        c = _sbf_cn0(cn0, sig)
        if sat is not None and c is not None:
            out.append((sat[0], sat[1], sig, c))
        q = p + sb1
        for _ in range(n2):
            if q + 12 > len(block) or sb2 < 12:
                break
            sig2 = _sbf_signal(block[q], block[q + 5])
            c2 = _sbf_cn0(block[q + 2], sig2)
            if sat is not None and c2 is not None:
                out.append((sat[0], sat[1], sig2, c2))
            q += sb2
        p = q
    return tow, out


def sbf_elevations(block: bytes) -> dict[tuple[str, int], float]:
    """{(system, PRN): elevation deg} from a SatVisibility block."""
    out: dict[tuple[str, int], float] = {}
    if len(block) < 16:
        return out
    n, sbl = block[14], block[15]
    for k in range(n):
        p = 16 + k * sbl
        if p + 6 > len(block) or sbl < 6:
            break
        svid = block[p]
        el = struct.unpack_from("<h", block, p + 4)[0]
        sat = sbf_satellite(svid)
        if sat is not None and el != -32768:
            out.setdefault(sat, el / 100.0)
    return out


def _read_sbf(blocks) -> Optional[tuple]:
    epochs: dict[int, dict] = {}
    elev: dict[tuple[str, int], float] = {}
    n_frames = 0
    not_drawn: set[str] = set()
    for t_us, b in blocks:
        num = sbf_block_number(b)
        if num == SBF_SAT_VISIBILITY:
            for k, e in sbf_elevations(b).items():
                elev.setdefault(k, e)
            continue
        if num != SBF_MEAS_EPOCH:
            continue
        got = sbf_meas_epoch_cn0(b)
        if got is None:
            continue
        n_frames += 1
        tow, meas = got
        ep = epochs.setdefault(tow, {"tow": tow, "arr": t_us, "m": {}})
        ep["arr"] = min(ep["arr"], t_us)
        for sys_, prn, sig, cn0 in meas:
            info = _SBF_SIGNALS.get(sig)
            if info is None or info[0] != sys_:
                not_drawn.add(_SBF_SIGNAL_NAMES.get(sig, f"signal {sig}"))
                continue
            _s, band, name, pref = info
            _put(ep["m"], (sys_, prn, band), name, pref, cn0)
    if not epochs:
        return None
    return ("SBF MeasEpoch", "A Septentrio receiver (mosaic)", list(epochs.values()), n_frames, 0.25,
            sorted(not_drawn)), elev


# SkyTraq binary (TR_GNSSReceiverPX1105R_Serial/SkyTraqBinary.h). 0xE5: version,
# IOD, week (u16), TOW ms (u32), period, indicator, reserved, count, then 31-byte
# entries: type (system in the low nibble, signal type in the high), SVID, -,
# C/N0 (u8, dB-Hz), ..., channel indicator (u16 at 27; its low 3 bits say which
# of pseudorange, Doppler and carrier the entry carries). 0xE8: elevation and
# azimuth, 6-byte entries: type, SVID, elevation (i16), azimuth (u16).
_SKY_SYS = {0: "G", 2: "R", 3: "E", 4: "J", 5: "C"}
_SKY_SIGNALS = {   # (system, signal type) -> (band, name)
    ("G", 0): ("L1", "L1 C/A"), ("R", 0): ("L1", "L1 C/A"), ("E", 0): ("L1", "E1"), ("C", 0): ("L1", "B1I"),
    ("J", 0): ("L1", "L1 C/A"),
    ("G", 4): ("L5", "L5"), ("E", 4): ("L5", "E5a"), ("C", 4): ("L5", "B2a"), ("J", 4): ("L5", "L5"),
}


def _sky_prn(sys_: str, svid: int) -> int:
    return svid - 192 if sys_ == "J" and svid > 192 else svid


def skytraq_e5_cn0(body: bytes) -> Optional[tuple[int, int, list[tuple[str, int, str, str, float]]]]:
    """(week, TOW ms, [(system, PRN, band, signal, C/N0)]) of a 0xE5 body."""
    if len(body) < 14 or body[0] != 0xE5:
        return None
    week, tow = struct.unpack_from(">HI", body, 3)
    out = []
    for q in range(min(body[13], (len(body) - 14) // 31)):
        c = body[14 + 31 * q: 45 + 31 * q]
        sys_ = _SKY_SYS.get(c[0] & 0x0F)
        if sys_ is None:
            continue
        info = _SKY_SIGNALS.get((sys_, c[0] >> 4))
        ind = struct.unpack_from(">H", c, 27)[0]
        if info is None or not ind & 0x0007 or c[3] == 0:
            continue
        out.append((sys_, _sky_prn(sys_, c[1]), info[0], info[1], float(c[3])))
    return week, tow, out


def skytraq_elevations(body: bytes) -> dict[tuple[str, int], float]:
    out: dict[tuple[str, int], float] = {}
    if len(body) < 4 or body[0] != 0xE8:
        return out
    for q in range(min(body[3], (len(body) - 4) // 6)):
        r = body[4 + 6 * q: 10 + 6 * q]
        sys_ = _SKY_SYS.get(r[0] & 0x0F)
        el = struct.unpack_from(">h", r, 2)[0]
        if sys_ is not None and -90 <= el <= 90:
            out.setdefault((sys_, _sky_prn(sys_, r[1])), float(el))
    return out


def _read_skytraq(frames) -> Optional[tuple]:
    epochs: dict[int, dict] = {}
    elev: dict[tuple[str, int], float] = {}
    n_frames = 0
    for t_us, f in frames:
        body = skytraq_frame_body(f)
        if body is None:
            continue
        if body[0] == 0xE8:
            for k, e in skytraq_elevations(body).items():
                elev.setdefault(k, e)
            continue
        got = skytraq_e5_cn0(body)
        if got is None:
            continue
        n_frames += 1
        _week, tow, meas = got
        ep = epochs.setdefault(tow, {"tow": tow, "arr": t_us, "m": {}})
        ep["arr"] = min(ep["arr"], t_us)
        for sys_, prn, band, name, cn0 in meas:
            _put(ep["m"], (sys_, prn, band), name, 0, cn0)
    if not epochs:
        return None
    return ("raw measurements (0xE5)", "A SkyTraq receiver (PX1105R or PX100)", list(epochs.values()), n_frames,
            1.0, []), elev


# GNSS_SAT: u-blox gnssId -> system.
_UBX_SYS = {0: "G", 2: "E", 3: "C", 5: "J", 6: "R"}


def _read_gnss_sat(recs) -> Optional[tuple]:
    epochs: dict[int, dict] = {}
    elev: dict[tuple[str, int], float] = {}
    for r in recs:
        ep = epochs.setdefault(r["itow_ms"], {"tow": r["itow_ms"], "arr": r["time_us"], "m": {}})
        ep["arr"] = min(ep["arr"], r["time_us"])
        for s in r.get("sats") or []:
            sys_ = _UBX_SYS.get(s["gnss_id"])
            if sys_ is None:
                continue
            key = (sys_, s["sv_id"])
            if -90 <= s["elev_deg"] <= 90:
                elev.setdefault(key, float(s["elev_deg"]))
            if s["cno_dbhz"] > 0:
                _put(ep["m"], (sys_, s["sv_id"], "L1"), "C/N0 as listed", 0, float(s["cno_dbhz"]))
    if not epochs:
        return None
    return ("satellite list (GNSS_SAT)", "A u-blox receiver", list(epochs.values()), len(recs), 1.0, []), elev


# ----------------------------------------------------------------- elevations
def _gps_s(r) -> Optional[float]:
    """GPS seconds (weeks counted) of a fix's own UTC date and time, or None
    before the receiver has the date."""
    try:
        if r["year"] < 2020:
            return None
        utc = datetime(r["year"], r["month"], r["day"], r["hour"], r["minute"], r["second"])
    except (KeyError, ValueError, TypeError):
        return None
    return (utc - datetime(1980, 1, 6)).total_seconds() + (r.get("milli_sec") or 0) / 1000.0 + GPS_UTC_LEAP_S


def _first_fix(recs) -> Optional[tuple[float, tuple[float, float, float]]]:
    """(GPS seconds, (latitude deg, longitude deg, height m)) of the log's first
    dated 3D fix, or None.

    Any fix of the flight would do: a kilometre on the ground is about a
    hundredth of a degree of elevation.
    """
    for r in recs.get("GNSS") or []:
        lat, lon, alt, gps_s = r.get("lat"), r.get("lon"), r.get("alt_m"), _gps_s(r)
        # 3 is a 3D fix, 4 a u-blox's with dead reckoning; its 5 is time only.
        if r.get("fix_mode") not in (3, 4) or lat is None or lon is None or alt is None or gps_s is None:
            continue
        if not (math.isfinite(lat) and math.isfinite(lon) and math.isfinite(alt)) or abs(lat) > 90.0:
            continue
        if abs(lat) <= 1e-9 and abs(lon) <= 1e-9:         # the receiver's (0, 0) before a fix
            continue
        return gps_s, (float(lat), float(lon), float(alt))
    return None


def _computed_elevations(recs, frames, epochs) -> dict[tuple[str, int], float]:
    """{(system, PRN): elevation deg} for each satellite with an ephemeris of the
    day among the log's RTCM3 frames or in its pad context, seen from its first
    fix at its first epoch; {} when the log has no ephemeris or no dated fix.

    The pad context's are the ones the flight computer held at launch, most of
    them sent before the log began. Some receivers hand over stored copies weeks
    old, which it may hold too; the fix's date tells them apart."""
    held = [r["frame"] for r in recs.get("PadContext") or [] if r["kind"] == "eph"]
    ephs = []
    for f in [f for _t, f in frames] + held:
        # The message number first: about one frame in a thousand of the GNSS
        # board's stream is an ephemeris, and only those get the CRC here.
        if len(f) < 6 or _rtcm_type(f) not in gnss_ephemeris.MESSAGES or not _rtcm_ok(f):
            continue
        eph = gnss_ephemeris.decode(f)
        if eph is not None:
            ephs.append(eph)
    fix = _first_fix(recs) if ephs and epochs else None
    if fix is None:
        return {}
    gps_s, here = fix
    tow_s = min(epochs, key=lambda e: e["arr"])["tow"] / 1000.0
    week = round((gps_s - tow_s) / gnss_ephemeris.WEEK_S)
    return gnss_ephemeris.elevations(ephs, week, tow_s, *here)


# --------------------------------------------------------------------- the log
def _unwrap(tow: np.ndarray) -> np.ndarray:
    """Times of week in arrival order -> one increasing count across a week roll."""
    out = tow.astype(np.int64).copy()
    jumps = np.diff(out)
    out[1:] += np.cumsum(np.where(jumps < -WEEK_MS // 2, WEEK_MS, 0)
                         - np.where(jumps > WEEK_MS // 2, WEEK_MS, 0))
    return out


def _clock_times(lines: list[dict], key_ms: np.ndarray, arr_us: np.ndarray) -> Optional[np.ndarray]:
    """MCU micros of each epoch through the clock line in force when it arrived, or
    None when there is no valid line or the lines disagree with the arrivals by
    more than a second (a line from another receiver, or none fitted yet)."""
    lines = sorted((r for r in lines if r.get("valid")), key=lambda r: r["time_us"])
    if not lines:
        return None
    at = np.array([r["time_us"] for r in lines], dtype=np.int64)
    pick = np.clip(np.searchsorted(at, arr_us, side="right") - 1, 0, len(lines) - 1)
    out = np.empty(key_ms.size, dtype=np.int64)
    for i, (k, j) in enumerate(zip(key_ms, pick)):
        line = lines[j]
        tow_s = k / 1000.0
        week = round((float(line["gps0_s"]) - tow_s) / 604800.0)
        mcu = gnss_clock_logged_us(line, week * 604800.0 + tow_s)
        if mcu is None:
            return None
        out[i] = mcu
    if abs(float(np.median(arr_us - out))) > 1e6:
        return None
    return out


def _build(flight, source: tuple, elev: dict, elev_from: dict, dropped: int) -> Optional[Cn0Log]:
    name, receiver, epochs, n_frames, res, not_drawn = source
    epochs = sorted(epochs, key=lambda e: e["arr"])
    tow = np.array([e["tow"] for e in epochs], dtype=np.int64)
    key = _unwrap(tow)
    order = np.argsort(key, kind="stable")
    epochs = [epochs[i] for i in order]
    key = key[order]
    arr = np.array([e["arr"] for e in epochs], dtype=np.int64)

    mcu = _clock_times(flight.records.get("GnssClock") or [], key, arr)
    by_clock = mcu is not None
    if mcu is None:
        mcu = key * 1000 + int(np.median(arr - key * 1000))
    t = (mcu - int(flight.t0_us)) / 1e6

    # One signal a lane for the whole log: the most preferred the satellite sent
    # at all. Taking the best one epoch by epoch would mix two signals in one
    # lane, and a B1C that dropped would hide behind the B1I still tracked.
    seen: dict[tuple[str, int, str], dict[str, tuple[int, int]]] = {}
    for e in epochs:
        for k, sigs in e["m"].items():
            for sig, (pref, _c) in sigs.items():
                p_, n_ = seen.setdefault(k, {}).get(sig, (pref, 0))
                seen[k][sig] = (p_, n_ + 1)
    if not seen:
        return None
    sats = {k: min(v, key=lambda s: (v[s][0], -v[s][1])) for k, v in seen.items()}

    def order_key(k):
        sys_, prn, band = k
        el = elev.get((sys_, prn))
        return (BANDS.index(band), SYSTEMS.index(sys_), -(el if el is not None else -999.0), prn)

    keys = sorted(sats, key=order_key)
    row = {k: j for j, k in enumerate(keys)}
    cn0 = np.full((len(keys), len(epochs)), np.nan, dtype=np.float32)
    for i, e in enumerate(epochs):
        for k, sigs in e["m"].items():
            got = sigs.get(sats[k])
            if got is not None:
                cn0[row[k], i] = got[1]
    lanes = [Lane(sys=k[0], prn=k[1], band=k[2], signal=sats[k], elev=elev.get((k[0], k[1])),
                  elev_from=elev_from.get((k[0], k[1]))) for k in keys]
    d = np.diff(key)
    step_s = float(np.median(d[d > 0])) / 1000.0 if (d > 0).any() else 1.0
    return Cn0Log(source=name, receiver=receiver, t=t, step_s=step_s, lanes=lanes, cn0=cn0,
                  resolution_dbhz=res, timed_by_clock=by_clock, frames=n_frames, dropped=dropped,
                  not_drawn=not_drawn, has_fix=_first_fix(flight.records) is not None)


def read(flight) -> Optional[Cn0Log]:
    """The log's per-satellite C/N0, from its richest source; None without one.

    "Richest" is the most epochs: a Beetle logs the LC86G's MSM7 and a satellite
    list at the same once a second, and then the raw measurements win the tie.
    """
    recs = flight.records
    if flight.t0_us is None:
        return None
    elev: dict[tuple[str, int], float] = {}
    candidates: list[tuple[int, int, tuple, int]] = []       # (epochs, rank, source, dropped)

    rtcm3: list = []
    # A receiver that gives raw epochs and no satellite list. Its frames say so
    # below, and so does an L5 list, which only the flight computer makes.
    raw_epochs = bool(recs.get("GNSS_SAT_L5"))
    raw_recs = recs.get("GNSS_RTCM") or []
    if raw_recs:
        frames, dropped = join_gnss_rtcm(raw_recs)
        raw = split_gnss_raw_frames(frames)
        rtcm3 = raw["rtcm3"]
        got = _read_rtcm(rtcm3) if rtcm3 else None
        if got:
            src, e = got
            elev.update({k: v for k, v in e.items() if k not in elev})
            raw_epochs |= src[1] == GNSS_BOARD
            candidates.append((len(src[2]), 0, src, dropped))
        got = _read_sbf(raw["sbf"]) if raw["sbf"] else None
        if got:
            src, e = got
            elev.update({k: v for k, v in e.items() if k not in elev})
            raw_epochs = True
            candidates.append((len(src[2]), 0, src, dropped))
        got = _read_skytraq(raw["skytraq"]) if raw["skytraq"] else None
        if got:
            src, e = got
            elev.update({k: v for k, v in e.items() if k not in elev})
            raw_epochs = True
            candidates.append((len(src[2]), 0, src, dropped))

    by_fc: dict[tuple[str, int], float] = {}
    sat_recs = recs.get("GNSS_SAT") or []
    if sat_recs:
        got = _read_gnss_sat(sat_recs)
        if got:
            src, e = got
            # The satellite list's elevations serve any source: the RTCM3 a
            # Beetle logs beside it carries none of its own. Beside raw epochs
            # the list is not the receiver's: the flight computer made it.
            if raw_epochs:
                by_fc = e
            else:
                elev.update({k: v for k, v in e.items() if k not in elev})
            candidates.append((len(src[2]), 1, src, 0))

    if not candidates:
        return None
    _n, _rank, source, dropped = max(candidates, key=lambda c: (c[0], -c[1]))
    # What the receiver reported stands; the ephemerides fill in the rest, then
    # what the flight computer worked out.
    elev_from = dict.fromkeys(elev, RECEIVER)
    for more, whose in ((_computed_elevations(recs, rtcm3, source[2]), LOG), (by_fc, FLIGHT_COMPUTER)):
        for k, v in more.items():
            if k not in elev:
                elev[k], elev_from[k] = v, whose
    return _build(flight, source, elev, elev_from, dropped)


def summary_rows(log: Cn0Log) -> dict[str, Any]:
    """A few plain facts about the source, for the section's table."""
    n_meas = int(np.isfinite(log.cn0).sum())
    sats = sorted({(ln.sys, ln.prn) for ln in log.lanes})
    rate = 1.0 / log.step_s if log.step_s > 0 else float("nan")
    systems = ", ".join(SYSTEM_NAMES[s] for s in SYSTEMS if any(ln.sys == s for ln in log.lanes))
    return {
        "Source": f"{log.receiver}: {log.source}",
        "Epochs": f"{log.t.size:,} at {rate:.3g} a second, {log.t[0]:.2f} to {log.t[-1]:.2f} s",
        "Satellites": f"{len(sats)} ({systems})",
        "Measurements drawn": f"{n_meas:,}",
    }
