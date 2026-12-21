#!/usr/bin/env python3
"""A recording of the gnss-sdr-dev board from before it sent its BeiDou ephemerides' B-CNAV1 rates, with them added.

The board sends each B1C (B-CNAV1) ephemeris as RTCM 1042, which has no field for the semi-major axis's rate (Adot)
or the mean motion difference's (delta-n dot), and since 2026-12-20 the two behind it in its own message, 4001
sub-type 9 (RtcmEphemeris.h decodeBdsRates; the gnss repo's RTCM_TR_BDS_RATES). The flight computer fuses a BeiDou
pseudorange only by an ephemeris that has them (sdrDevProfile's pr_needs_eph_rates), so a recording from an older
board replays with no BeiDou range. This writes the stream again with the frame the newer board would have sent
behind each 1042, the rates from where the recording's satellites got them:

  --zero         the RF rig's SignalSim files made from a RINEX 3 navigation file: its B-CNAV1 sets are the
                 file's D1 records, whose rates are 0 (SignalSim's Rinex.cpp), so 0 is what the board decoded;
  --rinex NAV    a RINEX 4 navigation file of the recording's day (BKG's or the IGS's BRD4: its CNV1 records),
                 for a recording under the sky. Each 1042 takes the record of its satellite with its toe, the low
                 5 bits of its IODE and its semi-major axis (within 0.1 m: the proof the record is the set the
                 board decoded); a 1042 with no such record gets no frame, and its range stays out.

    bds_rates_inject.py IN.rtcm3 OUT.rtcm3 (--zero | --rinex NAV.rnx[.gz])

Then as any recording: sdr_rig_events.py CONFIG.json OUT.rtcm3 run.events, raw_replay_mosaic --receiver sdr.
"""
import argparse
import gzip
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "Data_Analysis"))
import extract_gnss_rtcm as XR  # noqa: E402

PI_ICD = 3.1415926535898
ADOT_LSB = 2.0 ** -21            # m/s
DNDOT_LSB = PI_ICD * 2.0 ** -57  # rad/s^2


def bits(frame, pos, n):
    """n bits of a frame's message from bit pos (0: the message number's first), unsigned."""
    v = int.from_bytes(frame[3:-3], "big")
    return (v >> (len(frame[3:-3]) * 8 - pos - n)) & ((1 << n) - 1)


def eph_1042(frame):
    """What says which set a 1042 is: PRN, BDT week, toe (s), AODE (5 bits), A (m)."""
    return {"prn": bits(frame, 12, 6), "week": bits(frame, 18, 13), "toe": bits(frame, 299, 17) * 8.0,
            "iode5": bits(frame, 49, 5), "a": (bits(frame, 267, 32) * 2.0 ** -19) ** 2}


def rates_frame(prn, week, toe, iode, adot, dndot):
    """The board's 4001 sub-type 9: 12 number, 4 sub-type, 6 PRN, 13 week, 17 toe (8 s), 8 IODE, 25 Adot, 23
    delta-n dot (both signed), 4 reserved; framed."""
    def signed(x, lsb, n):
        lim = (1 << (n - 1)) - 1
        return max(-lim, min(lim, int(round(x / lsb)))) & ((1 << n) - 1)
    v = 0
    for val, n in ((4001, 12), (XR.TR_BDS_RATES, 4), (prn, 6), (week, 13), (int(round(toe / 8.0)), 17), (iode, 8),
                   (signed(adot, ADOT_LSB, 25), 25), (signed(dndot, DNDOT_LSB, 23), 23), (0, 4)):
        v = (v << n) | (val & ((1 << n) - 1))
    body = bytes([0xD3, 0x00, 14]) + v.to_bytes(14, "big")
    return body + XR.crc24q(body).to_bytes(3, "big")


def read_cnv1(path):
    """A RINEX 4 navigation file's BeiDou CNV1 records: (prn, toe) -> [{a, iode, adot, dndot}]. RINEX 4.00 table
    A14, BDS CNAV-1: the epoch line's clock, then ORBIT 1 Adot, Crs, Delta n0, M0; 2 Cuc, e, Cus, sqrtA; 3 toe, Cic,
    OMEGA0, Cis; 4 i0, Crc, omega, OMEGA DOT; 5 IDOT, Delta n0 dot, SatType, t_op; 6 the SISAIs; 7 the ISC and
    TGDs; 8 SISMAI, health, integrity flags, IODC; 9 t_tm, two spares, IODE."""
    op = gzip.open if path.endswith(".gz") else open
    with op(path, "rt", errors="replace") as fh:
        lines = fh.read().splitlines()
    if not lines or not lines[0].lstrip().startswith("4"):
        raise SystemExit(f"{path}: not a RINEX 4 file (its first line: {lines[0][:20] if lines else ''!r}); CNV1 "
                         "records are RINEX 4's")

    def four(line):
        return [float(line[4 + 19 * k:23 + 19 * k].replace("D", "E").replace("d", "e").strip() or "nan") for k in range(4)]
    out = {}
    i = 0
    while i < len(lines):
        ln = lines[i]
        i += 1
        if not (ln.startswith("> EPH C") and ln.split()[3:4] == ["CNV1"]):
            continue
        rec = lines[i:i + 10]
        i += 10
        if len(rec) < 10:
            break
        try:
            prn = int(rec[0][1:3])
            o = [four(r) for r in rec[1:]]
        except ValueError:
            continue
        out.setdefault((prn, o[2][0]), []).append(
            {"a": o[1][3] ** 2, "iode": int(o[8][3]), "adot": o[0][0], "dndot": o[4][1]})
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("inp")
    ap.add_argument("out")
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--zero", action="store_true", help="every set's rates 0 (a SignalSim file from a RINEX 3 nav)")
    g.add_argument("--rinex", help="a RINEX 4 navigation file of the day: its CNV1 records' rates")
    a = ap.parse_args()
    cnv1 = read_cnv1(a.rinex) if a.rinex else None
    data = open(a.inp, "rb").read()
    out = bytearray()
    i = n_1042 = n_made = n_had = 0
    missed, worst = set(), 0.0
    made = {}
    while i < len(data):
        n = (((data[i + 1] & 3) << 8) | data[i + 2]) if data[i] == 0xD3 and i + 6 <= len(data) else -1
        f = data[i:i + 6 + n] if n >= 0 else b""
        if n < 0 or len(f) != 6 + n or not XR.frame_ok(f):
            out.append(data[i])      # not a frame: kept as it is
            i += 1
            continue
        i += 6 + n
        out += f
        if XR.message_type(f) == XR.TR_MESSAGE and XR.sdr_nav_frame(f):
            n_had += 1
        if XR.message_type(f) != 1042:
            continue
        e = eph_1042(f)
        if e["prn"] <= 5 or e["prn"] >= 59:
            continue                 # a GEO: the flight computer places none
        n_1042 += 1
        key = (e["prn"], e["toe"], e["iode5"])
        if key not in made:
            if cnv1 is None:
                made[key] = rates_frame(e["prn"], e["week"], e["toe"], e["iode5"], 0.0, 0.0)
            else:
                hit = [r for r in cnv1.get((e["prn"], e["toe"]), [])
                       if (r["iode"] & 31) == e["iode5"] and abs(r["a"] - e["a"]) < 0.1]
                made[key] = (rates_frame(e["prn"], e["week"], e["toe"], hit[0]["iode"], hit[0]["adot"],
                                         hit[0]["dndot"]) if hit else None)
                if hit:
                    worst = max(worst, abs(hit[0]["adot"]) * 7200.0)
                else:
                    missed.add(key)
        if made[key] is not None:
            out += made[key]
            n_made += 1
    if n_had:
        raise SystemExit(f"{a.inp}: already carries {n_had} rates frames (a board that sends them): nothing written")
    with open(a.out, "wb") as fh:
        fh.write(out)
    sets = sum(1 for v in made.values() if v is not None)
    print(f"{os.path.basename(a.inp)}: {n_1042} BeiDou 1042 frames of {len(made)} sets; {n_made} rates frames "
          f"written for {sets} of them ({'all 0' if cnv1 is None else os.path.basename(a.rinex)})"
          + (f"; the largest Adot is {worst:.1f} m of radius at 2 h" if cnv1 is not None and sets else "")
          + (f"; NO record for {len(missed)} sets (their ranges stay out): "
             + ", ".join(f"C{p:02d} toe {int(t)} iode {d}" for p, t, d in sorted(missed)) if missed else ""))
    return 0 if math.isfinite(worst) else 1


if __name__ == "__main__":
    sys.exit(main())
