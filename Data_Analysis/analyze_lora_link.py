#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
analyze_lora_link.py

Measures the real downlink packet loss of a flight by joining the two halves
of the record:

  * the rocket's flight log (.bin) — LORA_MSG (0xF1) records, one per frame the
    OC actually radiated, each carrying the `seq` that went on the air;
  * the base station's lora_*.csv — one row per frame it decoded, with `seq`,
    `rssi` and `snr`.

Loss = the seq values the rocket logged that never show up on the ground.  That
is the only honest number: the base station alone cannot distinguish "the
rocket skipped a slot" from "the packet did not make it", and the rocket alone
cannot tell you whether anything was heard.

Either side may be given on its own.  With only the base station, gaps in the
received seq run are *assumed* to be losses (the rocket is presumed to have
transmitted continuously) and the report says so — that assumption is exactly
what the 0xF1 records exist to remove.

Usage:
    analyze_lora_link.py --bin flight_YYYYmmdd_HHMMSS.bin \\
                         --bs  lora_YYYYmmdd_HHMMSS.csv
    analyze_lora_link.py --bs lora_*.csv          # ground side only
    analyze_lora_link.py --bin flight_*.bin       # rocket side only
"""

import argparse
import csv
import struct
import sys
from collections import Counter

# ── Wire format (see RocketComputerTypes.h) ─────────────────────────────────

import bs_log   # shared base-station log reader (binary + legacy CSV)

PREAMBLE = b'\xAA\x55\xAA\x55'
MSG_LORA = 0xF1
MSG_LORA_UPLINK = 0xF9        # OC-self-emitted uplink RX record
MSG_ISM6HG256 = 0xA2          # carries FC time_us; dates neighbouring records
# #850: the downlink is two interleaved frames. Both open with the same
# 7-byte header, so seq — the whole point of this tool — is readable from
# either without knowing which one arrived.
# LoRa v7 (SLOW 24 B), v6 (23 B) and v5 (22 B): bs_log.telemetry_len_ok.
SIZE_OF_LORA_FAST = bs_log.SIZE_OF_LORA_FAST
SIZE_OF_LORA_SLOW = bs_log.SIZE_OF_LORA_SLOW
SIZE_OF_LORA_SLOW_V6 = bs_log.SIZE_OF_LORA_SLOW_V6
SIZE_OF_LORA_SLOW_V5 = bs_log.SIZE_OF_LORA_SLOW_V5
LORA_PROTO_VERSION = bs_log.LORA_PROTO_VERSION
LORA_FRAME_FAST = 0x0
LORA_FRAME_SLOW = 0x1
SIZE_OF_LORA_UPLINK = 13

# LoRaUplinkData: time_us, rssi*10, snr*10, (MHz-900)*1000, sf, cmd, flags
FMT_LORA_UPLINK = '<IhhHBBB'
UL_FLAGS = [(1 << 0, 'accepted'), (1 << 1, 'snr_drop'), (1 << 2, 'nid_drop'),
            (1 << 3, 'not_for_us'), (1 << 4, 'malformed'), (1 << 5, 'owner_drop')]
LORA_CMD_HEARTBEAT = 0xFE

# LoRaData prefix — the routing header plus the two fields worth reporting.
# Offsets are pinned by static_asserts in RocketComputerTypes.h.
# #850: the shared 7-byte LoRaFrameHeader, identical in both frames.
FMT_LORA_HDR  = '<BBBHBB'     # network_id, rocket_id, next_channel_idx, seq,
                              # ver_type, flags_state
LORA_LOGGING_BIT = 0x80       # packed into the MSB of num_sats


def iter_frames(path):
    """Yield (type, payload) for every CRC-length-plausible frame in a .bin."""
    blob = open(path, 'rb').read()
    i = 0
    while True:
        p = blob.find(PREAMBLE, i)
        if p < 0:
            return
        j = p + len(PREAMBLE)
        if j + 3 >= len(blob):
            return
        mtype, length = blob[j], blob[j + 1]
        j += 2
        if j + length + 2 > len(blob):
            return
        yield mtype, blob[j:j + length]
        i = j + length + 2


def read_rocket_bin(path):
    """Extract the transmitted-seq record from a rocket flight log.

    Returns (rows, imu_frames) where rows is a list of dicts in log order.
    `t_s` is the FC timestamp of the most recent IMU frame — LoRaData has no
    time field of its own, and its position in the stream dates it to the IMU
    interval (~256 us), which beats a second clock domain.
    """
    rows, imu_frames, t_last = [], 0, None
    uplinks = []
    for mtype, payload in iter_frames(path):
        if mtype == MSG_ISM6HG256 and len(payload) >= 4:
            t_last = struct.unpack_from('<I', payload, 0)[0] / 1e6
            imu_frames += 1
        elif mtype == MSG_LORA_UPLINK:
            if len(payload) != SIZE_OF_LORA_UPLINK:
                continue
            tus, rssi, snr, fkhz, sf, cmd, fl = struct.unpack(FMT_LORA_UPLINK, payload)
            uplinks.append(dict(t_s=t_last, oc_t_s=tus / 1e6, rssi=rssi / 10.0,
                                snr=snr / 10.0, freq_mhz=900.0 + fkhz / 1000.0,
                                sf=sf, cmd=cmd, flags=fl,
                                disp=next((n for b, n in UL_FLAGS if fl & b), 'unknown')))
        elif mtype == MSG_LORA:
            if len(payload) not in (SIZE_OF_LORA_FAST, SIZE_OF_LORA_SLOW, SIZE_OF_LORA_SLOW_V6,
                                    SIZE_OF_LORA_SLOW_V5):
                print(f"  ! 0xF1 record with {len(payload)} B payload, expected "
                      f"{SIZE_OF_LORA_FAST} (fast) or {SIZE_OF_LORA_SLOW} "
                      f"({SIZE_OF_LORA_SLOW_V6} at v6, {SIZE_OF_LORA_SLOW_V5} at v5) (slow) "
                      f"— the LoRa frames changed size and this parser was not "
                      f"swept (#227)", file=sys.stderr)
                continue
            nid, rid, nch, seq, ver_type, _flags = struct.unpack_from(
                FMT_LORA_HDR, payload, 0)
            ver, ftype = ver_type >> 4, ver_type & 0x0F
            if not bs_log.telemetry_len_ok(ver, ftype, len(payload)):
                print(f"  ! 0xF1 record at proto v{ver} with {len(payload)} B, this "
                      f"parser speaks v{LORA_PROTO_VERSION}, v6 and v5", file=sys.stderr)
                continue
            # num_sats / pdop ride the FAST frame only. Slow frames still count
            # for loss measurement — seq is in the shared header — so they are
            # recorded with those two fields absent rather than dropped, which
            # would inflate the apparent loss by 1-in-6.
            if ftype == LORA_FRAME_FAST:
                sats, pdop = struct.unpack_from('<BB', payload, 7)
                num_sats = sats & ~LORA_LOGGING_BIT
                logging_on = bool(sats & LORA_LOGGING_BIT)
                pdop_val = pdop / 10.0
            else:
                num_sats, logging_on, pdop_val = None, None, None
            rows.append(dict(seq=seq, t_s=t_last, network_id=nid, rocket_id=rid,
                             next_ch=nch, num_sats=num_sats,
                             logging=logging_on, pdop=pdop_val,
                             frame='slow' if ftype == LORA_FRAME_SLOW else 'fast'))
    return rows, imu_frames, uplinks


def read_bs_log_rows(path):
    """Read a base-station log — binary since #850, CSV for anything older.

    Delegates to Data_Analysis/bs_log.py, which detects the format by content
    rather than extension, so a renamed file still reads correctly and the
    repo's committed CSV example keeps working.
    """
    rows, _events, fmt = bs_log.read_bs_log(path)
    out = []
    for r in rows:
        try:
            out.append(dict(seq=int(r['seq']),
                            t_s=float(r['t_s']),
                            rssi=float(r.get('rssi', float('nan'))),
                            snr=float(r.get('snr', float('nan'))),
                            rocket_id=r.get('rocket_id'),
                            next_ch=r.get('next_ch')))
        except (TypeError, ValueError, KeyError):
            continue        # truncated final record
    if fmt == 'csv':
        print(f"  (legacy CSV base-station log: {path})", file=sys.stderr)
    return out

def pct(n, d):
    return f"{100.0 * n / d:.1f}%" if d else "n/a"


def describe(name, vals):
    if not vals:
        return f"  {name}: none"
    vals = sorted(vals)
    n = len(vals)
    q = lambda f: vals[min(n - 1, int(f * n))]
    return (f"  {name}: median {q(.5):.1f}  p10 {q(.1):.1f}  p90 {q(.9):.1f}  "
            f"min {vals[0]:.1f}  max {vals[-1]:.1f}")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--bin', dest='binpath', help='rocket flight log (.bin)')
    ap.add_argument('--bs', dest='bspath', help='base-station lora_*.csv')
    args = ap.parse_args()
    if not args.binpath and not args.bspath:
        ap.error('give --bin, --bs, or both')

    tx, rx = [], []

    if args.binpath:
        tx, imu, ul = read_rocket_bin(args.binpath)
        print(f"rocket log  {args.binpath}")
        if not tx:
            print(f"  no 0xF1 LORA_MSG records ({imu} IMU frames present).")
            print("  Firmware predating the 0xF1 restore does not log what it "
                  "transmitted — loss below is ground-side inference only.")
        else:
            spread = tx[-1]['seq'] - tx[0]['seq'] + 1
            print(f"  {len(tx)} transmitted frames, seq {tx[0]['seq']}..{tx[-1]['seq']}")
            if spread != len(tx):
                print(f"  ! {spread - len(tx)} seq values missing from the rocket's "
                      f"own log — ring overrun, not RF loss")
            ids = Counter((r['network_id'], r['rocket_id']) for r in tx)
            print(f"  network/rocket id: {dict(ids)}")
            hop = Counter(r['next_ch'] for r in tx)
            print(f"  next_channel_idx: {dict(hop)}"
                  + ("   (0xFF=255 => not hopping, fixed channel)" if 255 in hop else ""))
            if tx[0]['t_s'] is not None and tx[-1]['t_s'] is not None:
                print(f"  spans FC t = {tx[0]['t_s']:.3f}..{tx[-1]['t_s']:.3f} s")

        # Uplink RX (0xF9) — the rocket's own measurement of the RF path.
        if ul:
            acc = [u for u in ul if u['disp'] == 'accepted']
            print(f"\n  uplink decodes heard by the rocket: {len(ul)}")
            by = {}
            for u in ul:
                by[u['disp']] = by.get(u['disp'], 0) + 1
            print(f"    disposition: {by}")
            print(describe('    rssi (dBm)', [u['rssi'] for u in ul]))
            print(describe('    snr  (dB) ', [u['snr'] for u in ul]))
            if acc and len(acc) != len(ul):
                print(describe('    rssi, accepted only', [u['rssi'] for u in acc]))
            hb = sum(1 for u in ul if u['cmd'] == LORA_CMD_HEARTBEAT)
            print(f"    {hb} were base-station heartbeats (cmd 0xFE)")
            sfs = sorted({u['sf'] for u in ul}); fs = sorted({round(u['freq_mhz'], 3) for u in ul})
            print(f"    SF {sfs}   freq {fs} MHz")
        else:
            print("  no 0xF9 uplink records — the rocket heard nothing from the "
                  "base station, or predates uplink RX logging")

    if args.bspath:
        rx = read_bs_log_rows(args.bspath)
        print(f"\nbase station  {args.bspath}")
        if not rx:
            print("  no decodable rows")
        else:
            print(f"  {len(rx)} received frames, seq {rx[0]['seq']}..{rx[-1]['seq']}, "
                  f"{(rx[-1]['t_s'] - rx[0]['t_s']) / 60:.1f} min")
            print(describe('rssi (dBm)', [r['rssi'] for r in rx]))
            print(describe('snr  (dB) ', [r['snr'] for r in rx]))

    print("\n" + "=" * 62)
    if tx and rx:
        sent = {r['seq'] for r in tx}
        heard = {r['seq'] for r in rx}
        lost = sent - heard
        extra = heard - sent          # BS heard a seq the rocket never logged
        print(f"TRUE downlink loss (rocket-logged seq vs base-station seq)")
        print(f"  transmitted {len(sent)}   received {len(sent & heard)}   "
              f"lost {len(lost)}  ({pct(len(lost), len(sent))})")
        if extra:
            print(f"  ! {len(extra)} received seq never logged as transmitted — "
                  f"overlapping sessions, a second rocket, or a dropped log record")
        if lost:
            runs, cur = [], None
            for s in sorted(lost):
                if cur and s == cur[1] + 1:
                    cur[1] = s
                else:
                    cur = [s, s]
                    runs.append(cur)
            worst = max(runs, key=lambda r: r[1] - r[0])
            print(f"  {len(runs)} loss bursts, longest {worst[1] - worst[0] + 1} "
                  f"consecutive frames (seq {worst[0]}..{worst[1]})")
    elif rx:
        # A set, not a list: the receiver logs a retransmitted or duplicated
        # sequence number more than once, and counting those as separate slots
        # hides real losses. On the sample session 1,606 rows carry only 1,594
        # distinct seq, so the list form reported 20 missing (1.2%) where the
        # truth is 32 (2.0%).
        seqs = sorted({r['seq'] for r in rx})
        span = seqs[-1] - seqs[0] + 1
        missing = span - len(seqs)
        dupes = len(rx) - len(seqs)
        print("Ground-side inference only (no 0xF1 records to compare against)")
        print(f"  seq run {seqs[0]}..{seqs[-1]} = {span} slots, "
              f"{len(seqs)} decoded, {missing} missing ({pct(missing, span)})"
              + (f", {dupes} duplicate row(s)" if dupes else ""))
        print("  Assumes the rocket transmitted every slot. Fly firmware that "
              "logs 0xF1 to replace this with a measurement.")
    elif tx:
        print("Rocket side only — what was transmitted is known, what was heard "
              "is not. Pair with the base station's lora_*.csv.")


if __name__ == '__main__':
    main()
