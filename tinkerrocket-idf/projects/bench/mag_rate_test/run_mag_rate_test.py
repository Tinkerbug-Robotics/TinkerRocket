#!/usr/bin/env python3
"""Load mag_rate_test into a Tinker-Beetle flight computer's RAM, capture one round, print the table.

    run_mag_rate_test.py --mac 44:7B:30:D6:F5:14 --out mag_run1.txt
    run_mag_rate_test.py --read mag_run1.txt          (table again from a saved capture)

Run it with ESP-IDF's Python (it needs esptool 5 and pyserial). Nothing is written to flash. The port is
picked by the USB serial number, which is the chip's MAC, so another board is never opened. The same open
port is used to load and to listen: closing it in between can reset the chip and lose the test.
"""

import argparse
import math
import statistics
import sys
import time
from pathlib import Path

MG_PER_COUNT = 1000.0 / 16384.0   # datasheet: 16384 counts per gauss at 18 bits
MAINS_HZ = 60.0


def find_port(mac):
    from serial.tools import list_ports

    ports = [p for p in list_ports.comports() if p.serial_number]
    hits = [p.device for p in ports if p.serial_number.upper() == mac.upper()]
    if len(hits) == 1:
        return hits[0]
    seen = ", ".join(f"{p.device} = {p.serial_number}" for p in ports) or "none"
    sys.exit(f"No USB port with serial number {mac}. Ports seen: {seen}")


def load_and_capture(mac, image, out, seconds):
    from esptool.cmds import detect_chip, load_ram

    port = find_port(mac)
    esp = detect_chip(port, connect_mode="default-reset")
    if esp.CHIP_NAME != "ESP32-S3":
        sys.exit(f"{port} is an {esp.CHIP_NAME}, not the Beetle's ESP32-S3")
    chip_mac = ":".join(f"{b:02X}" for b in esp.read_mac())
    if chip_mac != mac.upper():
        sys.exit(f"{port} reads MAC {chip_mac}, expected {mac}")
    load_ram(esp, str(image))

    link = esp._port   # left open: see the module text
    link.timeout = 0.2
    end = time.time() + seconds
    text = b""
    with open(out, "wb") as f:
        while time.time() < end:
            try:
                got = link.read(4096)
            except OSError as e:   # pyserial's SerialException too: the board left the bus
                print(f"The board dropped off USB before the round ended: {e}", file=sys.stderr)
                break
            f.write(got)
            text += got
            if b"\nROUND,1" in text[-20000:]:
                break
        else:
            print(f"Stopped after {seconds} s without the end of the round", file=sys.stderr)
    return text.decode("ascii", "replace")


def mains_removed(t, v):
    """Standard deviation of v after taking out a mean, a slope and a 60 Hz tone (least squares)."""
    w = 2 * math.pi * MAINS_HZ
    mid = (t[0] + t[-1]) / 2
    rows = [(1.0, s - mid, math.cos(w * s), math.sin(w * s)) for s in t]
    n = 4
    a = [[sum(r[i] * r[j] for r in rows) for j in range(n)] + [sum(r[i] * y for r, y in zip(rows, v))] for i in range(n)]
    for i in range(n):
        p = max(range(i, n), key=lambda k: abs(a[k][i]))
        a[i], a[p] = a[p], a[i]
        if abs(a[i][i]) < 1e-12:
            return statistics.pstdev(v), 0.0
        for k in range(n):
            if k != i:
                f = a[k][i] / a[i][i]
                a[k] = [x - f * y for x, y in zip(a[k], a[i])]
    c = [a[i][n] / a[i][i] for i in range(n)]
    left = [y - sum(ci * ri for ci, ri in zip(c, r)) for r, y in zip(rows, v)]
    return math.sqrt(sum(x * x for x in left) / max(1, len(left) - n)), math.hypot(c[2], c[3])


def parse(text):
    """The first complete round, one dict per setting."""
    out = {}
    for line in text.replace("\r", "").split("\n"):
        f = line.split(",")
        try:
            if f[0] == "CFG":
                out[int(f[1])] = {"bw": int(f[2]), "cm": int(f[3]), "sr": f[4] == "1", "d": [], "err": []}
            elif f[0] == "WATCH":
                out[int(f[1])]["watch"] = tuple(map(int, f[2:6]))
            elif f[0] == "FAST":
                out[int(f[1])]["fast"] = tuple(map(int, f[2:5]))
            elif f[0] == "FLIGHT":
                out[int(f[1])]["flight"] = tuple(map(int, f[2:6]))
            elif f[0] == "D":
                out[int(f[1])]["d"].append(tuple(map(int, f[2:6])))
            elif f[0] == "ERR":
                out[int(f[1])]["err"].append(",".join(f[2:]))
            elif f[0] == "ROUND":
                break
        except (ValueError, IndexError, KeyError):
            print(f"Skipped a damaged line: {line[:60]!r}", file=sys.stderr)
    return out


def rate(n, span_us):
    return (n - 1) * 1e6 / span_us if n > 1 and span_us > 0 else 0.0


def table(rounds):
    print(f"{'Bandwidth':>9} {'Set to':>7} {'Auto':>5} {'Chip':>8} {'Interval ms':>18} {'Flight':>8} {'Caught':>7}"
          f" {'Done bit ms':>13} {'Noise mG':>17} {'60 Hz':>6}  {'Mean field mG'}")
    print(f"{'':>9} {'Hz':>7} {'S/R':>5} {'Hz':>8} {'min / mid / max':>18} {'poll Hz':>8} {'%':>7}"
          f" {'up / down':>13} {'x / y / z':>17} {'mG':>6}  {'x / y / z'}")
    for i in sorted(rounds):
        r = rounds[i]
        head = f"{r['bw']:>9} {r['cm']:>7} {'on' if r['sr'] else 'off':>5}"
        for e in r["err"]:
            print(f"{head} {e}")
        if "fast" not in r or "flight" not in r or len(r["d"]) < 20:
            print(f"{head} incomplete: {len(r['d'])} samples")
            continue
        n, span, gap = r["fast"]
        if len(r["d"]) != n:
            print(f"{head} only {len(r['d'])} of {n} sample lines arrived; the noise uses those", file=sys.stderr)
        t = [d[0] / 1e6 for d in r["d"]]
        gaps = sorted((b - a) * 1e3 for a, b in zip(t, t[1:]))
        noise, mains, mean = [], [], []
        for axis in (1, 2, 3):
            v = [(d[axis] - 131072) * MG_PER_COUNT for d in r["d"]]
            s, m = mains_removed(t, v)
            noise.append(s)
            mains.append(m)
            mean.append(statistics.fmean(v))
        fast_hz = rate(n, span)
        fl_hz = rate(r["flight"][0], r["flight"][1])
        w = r.get("watch", (0, 0, 0, 0))
        spread = f"{gaps[0]:.2f} / {gaps[len(gaps) // 2]:.2f} / {gaps[-1]:.2f}"
        bit = "stays up" if w[0] == 0 else f"{w[1] / 1e3:.2f} / {w[2] / 1e3:.2f}"
        print(f"{head} {fast_hz:>8.1f} {spread:>18} {fl_hz:>8.1f} {100 * fl_hz / fast_hz if fast_hz else 0:>7.1f}"
              f" {bit:>13} {' / '.join(f'{x:.2f}' for x in noise):>17} {max(mains):>6.2f}"
              f"  {' / '.join(f'{x:.1f}' for x in mean)}")
        if gap > 500:
            print(f"{'':>23} longest pause between fast polls {gap} us", file=sys.stderr)


def main():
    here = Path(__file__).resolve().parent
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mac", help="the flight computer's MAC = its USB serial number")
    ap.add_argument("--image", type=Path, default=here / "build_m2" / "mag_rate_test.bin")
    ap.add_argument("--out", type=Path, help="where to save the raw capture (must not exist)")
    ap.add_argument("--seconds", type=int, default=180, help="give up after this long")
    ap.add_argument("--read", type=Path, help="print the table from a saved capture; no board needed")
    a = ap.parse_args()
    if a.read:
        text = a.read.read_text(errors="replace")
    else:
        if not a.mac or not a.out:
            ap.error("--mac and --out are both needed to run on a board")
        if a.out.exists():
            ap.error(f"{a.out} exists; pick another name")
        text = load_and_capture(a.mac, a.image, a.out, a.seconds)
    rounds = parse(text)
    if not rounds:
        sys.exit("The test never answered: no result lines in the capture")
    table(rounds)


if __name__ == "__main__":
    main()
