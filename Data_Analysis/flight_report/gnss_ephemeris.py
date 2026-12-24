"""A satellite's elevation from the broadcast ephemeris a log carries.

Some receivers say where each satellite is in the sky (a SkyTraq 0xE8, a
Septentrio SatVisibility, a u-blox satellite list). RTCM3 measurements do not:
an MSM frame is pseudoranges, phases and C/N0, and nothing about azimuth or
elevation. The TinkerRocket GNSS board sends only RTCM3. A board with the sky
message (its own 4001 sub-type 10, gnss_cn0.tr_sky) says there where each
satellite a fix has solved with is, and what it reports stands over what is
worked out here; a board from before that message never says.

What such a log does carry is the ephemerides the receiver decoded, as RTCM3
1019 (GPS), 1042 (BeiDou), 1044 (QZSS) and 1045/1046 (Galileo F/NAV and I/NAV).
An ephemeris gives the satellite's position at any time near it, and with the
receiver's own position that is an elevation. They come two ways: in the
receiver's stream while the log was recording (a receiver sends each only now
and then, and a flight log is a couple of minutes long), and in the pad context,
the ones the flight computer's filter held at launch, whenever they were sent.

GLONASS (1020) is left out: its ephemeris is a position and velocity to
integrate, not an orbit, and the GNSS board does not track GLONASS.

The orbit is IS-GPS-200's (Table 20-IV), which Galileo and BeiDou share but for
their constants and BeiDou's geostationary satellites (BDS-SIS-ICD-2.0, 5.2.4.12).
Signal travel time and the Earth's turn during it are left out: they move a
satellite a few hundred metres, a thousandth of a degree from the ground.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, Optional

WEEK_S = 604_800.0
BDS_GPS_S = 14.0                  # BeiDou time runs 14 s behind GPS time
# An ephemeris is fitted to a few hours around its reference time, and past this
# it is no longer the one the satellite is broadcasting. The flight computer's
# own limit (RawGnssMeasStage's kEphMaxOffsetS).
MAX_AGE_S = 4 * 3600.0
# How far a set is sent ahead of its reference time (GPS, QZSS) or behind it at
# the turn of a week (Galileo, BeiDou): _offset_s.
LEAD_S = 7200.0
LAG_S = 3600.0

# WGS84, and each system's own gravitational constant and Earth rate.
_WGS84_A = 6_378_137.0
_WGS84_E2 = 6.694379990141e-3
_MU = {"G": 3.986005e14, "J": 3.986005e14, "E": 3.986004418e14, "C": 3.986004418e14}
_OMEGA_E = {"G": 7.2921151467e-5, "J": 7.2921151467e-5, "E": 7.2921151467e-5, "C": 7.292115e-5}
_BDS_GEO_TILT = math.radians(-5.0)


@dataclass(frozen=True)
class Ephemeris:
    """One satellite's broadcast orbit, in SI units and radians."""

    sys: str                      # "G", "E", "C" or "J"
    prn: int
    week: int                     # week sent, counted as GPS weeks are, less whole rollovers
    toe_s: float                  # reference time, s into the system's own week
    sqrt_a: float
    e: float
    m0: float
    delta_n: float
    omega: float                  # argument of perigee
    omega0: float                 # longitude of the ascending node at the week's start
    omega_dot: float
    i0: float
    idot: float
    cuc: float
    cus: float
    crc: float
    crs: float
    cic: float
    cis: float


# Where each message keeps its orbit, as bit offsets after the 3-byte frame
# header (the 12-bit message number is bits 0-11). The fifteen orbit fields run
# in one order in all four -- Crs, delta n, M0, Cuc, e, Cus, sqrt(A), toe, Cic,
# OMEGA0, Cis, i0, Crc, omega, OMEGA-dot -- and differ only in three widths and
# scales: (system, satellite (offset, width), week (offset, width), IDOT's offset,
# the block's offset, Crs/Crc (width, scale), Cuc/Cus/Cic/Cis (width, scale),
# toe (width, s)).
# RTCM 10403.3's ephemeris messages; the offsets of the satellite, sqrt(A) and
# toe are the ones extract_gnss_rtcm.EPH_LAYOUT reads (1045 is laid out as 1046
# through the orbit).
_LAYOUT = {
    1019: ("G", (12, 6), (18, 10), 34, 128, (16, 2.0 ** -5), (16, 2.0 ** -29), (16, 16.0)),
    1044: ("J", (12, 4), (446, 10), 430, 86, (16, 2.0 ** -5), (16, 2.0 ** -29), (16, 16.0)),
    1045: ("E", (12, 6), (18, 12), 48, 134, (16, 2.0 ** -5), (16, 2.0 ** -29), (14, 60.0)),
    1046: ("E", (12, 6), (18, 12), 48, 134, (16, 2.0 ** -5), (16, 2.0 ** -29), (14, 60.0)),
    1042: ("C", (12, 6), (18, 13), 35, 133, (18, 2.0 ** -6), (18, 2.0 ** -31), (17, 8.0)),
}
MESSAGES = frozenset(_LAYOUT)
# The GPS week each system's week 0 was, and how many weeks its field counts
# before it starts again.
_WEEK0 = {"G": 0, "J": 0, "E": 1024, "C": 1356}
_ROLLOVER = {"G": 1 << 10, "J": 1 << 10, "E": 1 << 12, "C": 1 << 13}

_SEMICIRCLE_31 = math.pi * 2.0 ** -31        # an angle in 2^-31 semicircles
_SEMICIRCLE_43 = math.pi * 2.0 ** -43        # a rate in 2^-43 semicircles a second


def message_type(frame: bytes) -> int:
    return (frame[3] << 4) | (frame[4] >> 4)


def decode(frame: bytes) -> Optional[Ephemeris]:
    """The orbit in a whole RTCM3 ephemeris frame (header and CRC still on it), or
    None: another message, one cut short, or an orbit no satellite flies.

    The CRC is the caller's to check; this reads the bits it is given.
    """
    if len(frame) < 6:
        return None
    layout = _LAYOUT.get(message_type(frame))
    if layout is None:
        return None
    sys_, (sv_at, sv_w), (wk_at, wk_w), idot_at, at, (cr_w, cr_s), (c_w, c_s), (toe_w, toe_s) = layout
    body = frame[3:-3]
    n = 8 * len(body)
    v = int.from_bytes(body, "big")

    def u(pos: int, w: int) -> int:
        return (v >> (n - pos - w)) & ((1 << w) - 1)

    def s(pos: int, w: int) -> int:
        x = u(pos, w)
        return x - (1 << w) if x >> (w - 1) else x

    widths = (cr_w, 16, 32, c_w, 32, c_w, 32, toe_w, c_w, 32, c_w, 32, cr_w, 32, 24)
    if n < max(at + sum(widths), idot_at + 14, wk_at + wk_w):
        return None
    pos = [at]
    for w in widths[:-1]:
        pos.append(pos[-1] + w)
    crs, dn, m0, cuc, e, cus, sqrt_a, toe, cic, om0, cis, i0, crc, om, omd = pos

    eph = Ephemeris(
        sys=sys_, prn=u(sv_at, sv_w),
        week=u(wk_at, wk_w) + _WEEK0[sys_],
        toe_s=u(toe, toe_w) * toe_s,
        sqrt_a=u(sqrt_a, 32) * 2.0 ** -19,
        e=u(e, 32) * 2.0 ** -33,
        m0=s(m0, 32) * _SEMICIRCLE_31,
        delta_n=s(dn, 16) * _SEMICIRCLE_43,
        omega=s(om, 32) * _SEMICIRCLE_31,
        omega0=s(om0, 32) * _SEMICIRCLE_31,
        omega_dot=s(omd, 24) * _SEMICIRCLE_43,
        i0=s(i0, 32) * _SEMICIRCLE_31,
        idot=s(idot_at, 14) * _SEMICIRCLE_43,
        cuc=s(cuc, c_w) * c_s, cus=s(cus, c_w) * c_s,
        crc=s(crc, cr_w) * cr_s, crs=s(crs, cr_w) * cr_s,
        cic=s(cic, c_w) * c_s, cis=s(cis, c_w) * c_s,
    )
    # A frame of zeros, or one from a receiver that sends the message before it
    # has the orbit, decodes to a satellite at the Earth's centre. A navigation
    # satellite's orbit has a semi-major axis of 25,500 to 42,200 km, and is
    # close to a circle but for QZSS's (0.075) and those of Galileo's E14 and
    # E18, launched into the wrong orbit (about 0.16).
    if eph.prn == 0 or not 4500.0 <= eph.sqrt_a <= 6600.0 or eph.e >= 0.2 or eph.toe_s >= WEEK_S:
        return None
    return eph


def _age_s(eph: Ephemeris, gps_tow_s: float) -> float:
    """Seconds from the ephemeris's reference time to a GPS time of week, across a
    week's end. By time of week alone, so whole weeks do not show: _offset_s."""
    t = gps_tow_s - (BDS_GPS_S if eph.sys == "C" else 0.0)
    return (t - eph.toe_s + WEEK_S / 2) % WEEK_S - WEEK_S / 2


def _offset_s(eph: Ephemeris, gps_week: int, gps_tow_s: float) -> float:
    """How far the ephemeris's reference time is from a GPS week and time of week,
    seconds either way, its own week counted.

    A receiver can send, and the flight computer hold, a stored copy weeks old
    whose time of week is today's. The rule is the flight computer's own
    (EphWeek::offsetS, TR_RawGnssShadow/eph_week_check.h): the week in the
    message is the week it was sent, so
      - a GPS or QZSS set, sent up to two hours before its reference time, can
        carry the week before that time's;
      - a Galileo or BeiDou set, sent after its reference time, can carry the
        week after it.
    So for a few hours around a week's turn a copy exactly a week old can still
    pass, as it can there.
    """
    toe = eph.toe_s + (BDS_GPS_S if eph.sys == "C" else 0.0)
    span = _ROLLOVER[eph.sys]
    weeks = (eph.week - gps_week + span // 2) % span - span // 2
    d = weeks * WEEK_S + toe - gps_tow_s
    best = abs(d)
    if eph.sys in "GJ" and toe <= LEAD_S and d + WEEK_S <= LEAD_S:
        best = min(best, abs(d + WEEK_S))
    if eph.sys in "EC" and toe >= WEEK_S - LAG_S:
        best = min(best, abs(d - WEEK_S))
    return best


def satellite_ecef(eph: Ephemeris, gps_tow_s: float) -> tuple[float, float, float]:
    """Where the satellite is, Earth-fixed metres, at a GPS time of week."""
    mu, omega_e = _MU[eph.sys], _OMEGA_E[eph.sys]
    tk = _age_s(eph, gps_tow_s)
    a = eph.sqrt_a ** 2
    m = eph.m0 + (math.sqrt(mu / a ** 3) + eph.delta_n) * tk
    ecc = m
    for _ in range(12):                                   # Kepler's equation, by Newton
        step = (ecc - eph.e * math.sin(ecc) - m) / (1.0 - eph.e * math.cos(ecc))
        ecc -= step
        if abs(step) < 1e-13:
            break
    phi = math.atan2(math.sqrt(1.0 - eph.e ** 2) * math.sin(ecc), math.cos(ecc) - eph.e) + eph.omega
    s2, c2 = math.sin(2.0 * phi), math.cos(2.0 * phi)
    lat = phi + eph.cus * s2 + eph.cuc * c2               # argument of latitude
    r = a * (1.0 - eph.e * math.cos(ecc)) + eph.crs * s2 + eph.crc * c2
    inc = eph.i0 + eph.idot * tk + eph.cis * s2 + eph.cic * c2
    x, y = r * math.cos(lat), r * math.sin(lat)

    if eph.sys == "C" and (eph.prn <= 5 or eph.prn >= 59):
        # A BeiDou geostationary satellite's elements are given in a frame
        # tilted 5 degrees, so that its near-zero inclination stays well
        # defined: place it in that frame without the Earth's turn, then turn
        # and tilt it back.
        node = eph.omega0 + eph.omega_dot * tk - omega_e * eph.toe_s
        xg = x * math.cos(node) - y * math.cos(inc) * math.sin(node)
        yg = x * math.sin(node) + y * math.cos(inc) * math.cos(node)
        zg = y * math.sin(inc)
        st, ct = math.sin(omega_e * tk), math.cos(omega_e * tk)
        s5, c5 = math.sin(_BDS_GEO_TILT), math.cos(_BDS_GEO_TILT)
        return (xg * ct + yg * st * c5 + zg * st * s5,
                -xg * st + yg * ct * c5 + zg * ct * s5,
                -yg * s5 + zg * c5)

    node = eph.omega0 + (eph.omega_dot - omega_e) * tk - omega_e * eph.toe_s
    return (x * math.cos(node) - y * math.cos(inc) * math.sin(node),
            x * math.sin(node) + y * math.cos(inc) * math.cos(node),
            y * math.sin(inc))


def elevation_deg(sat: tuple[float, float, float], lat_deg: float, lon_deg: float, height_m: float) -> float:
    """A satellite's angle above the horizon of a place on the WGS84 ellipsoid."""
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    up = (math.cos(lat) * math.cos(lon), math.cos(lat) * math.sin(lon), math.sin(lat))
    nu = _WGS84_A / math.sqrt(1.0 - _WGS84_E2 * math.sin(lat) ** 2)
    here = ((nu + height_m) * up[0], (nu + height_m) * up[1], (nu * (1.0 - _WGS84_E2) + height_m) * up[2])
    d = tuple(s - h for s, h in zip(sat, here))
    rng = math.sqrt(sum(c * c for c in d))
    # Straight overhead the ratio is 1 but for rounding, which can leave it a hair past.
    return math.degrees(math.asin(max(-1.0, min(1.0, sum(c * k for c, k in zip(d, up)) / rng))))


def elevations(ephemerides: Iterable[Ephemeris], gps_week: int, gps_tow_s: float,
               lat_deg: float, lon_deg: float, height_m: float) -> dict[tuple[str, int], float]:
    """{(system, PRN): elevation deg} at a GPS week and time of week, seen from a place.

    A satellite sent more than once takes the ephemeris nearest the time, the
    first given of two as near; one whose nearest is more than MAX_AGE_S away is
    left out.
    """
    best: dict[tuple[str, int], tuple[float, Ephemeris]] = {}
    for eph in ephemerides:
        key, off = (eph.sys, eph.prn), _offset_s(eph, gps_week, gps_tow_s)
        if off <= MAX_AGE_S and (key not in best or off < best[key][0]):
            best[key] = (off, eph)
    return {key: elevation_deg(satellite_ecef(eph, gps_tow_s), lat_deg, lon_deg, height_m)
            for key, (_off, eph) in best.items()}
