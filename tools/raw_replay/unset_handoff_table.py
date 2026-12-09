#!/usr/bin/env python3
"""unset_handoff_table.py OUT_DIR [--burnout-s S] [--within-deg D] -- unset_handoff_sweep.sh's table and checks.

Per run (OUT_DIR/before and OUT_DIR/after; pP_X<X> and pP_mag), from the replay's own outputs, no truth:
  handed   the heading fit's hand-off, when (s after launch), and L where the change check's latch held the
           Dopplers then (heading_handoff_latched)
  fit took epochs and Dopplers the fit took from the latch (heading_fit_latched_epochs, _rr)
  latch    the change check's latches / releases, and the Dopplers it held over the flight
  boost    Dopplers fused / held from launch to the burnout (--burnout-s: 2.37 s on 2026-11-21, the bay's)
  vs X0    the heading's difference from the same phase and arm's X = 0 run (the flown pad heading) at the log's
           apogee flag, and the time from which it stays within 20 deg of it ('never': not by the flag)
  att      where the replay writes the heading gate's column (hdg_unset: the flight computer withholds the V10
           board's attitude from the GNSS board while it is 1, sdr_aid_policy.h), when it stops withholding it (s
           after launch; 'pad': not withheld at launch; 'never': withheld to the apogee flag)
Then each seed's spread over the four phases, before and after.

The checks (exit 1 if one fails): every run exited 0; after, every run with no magnetometer handed over and ended
within --within-deg (10) of its phase's X = 0 at the apogee flag; the MAG-fused arm and X = 0, +-45 and +90 flew the
same bytes before and after (as measured on 2026-12-08: only an unset heading the latch starved changes).
"""
import argparse
import bisect
import csv
import filecmp
import glob
import json
import math
import os
import re
import sys

ap = argparse.ArgumentParser()
ap.add_argument("out")
ap.add_argument("--burnout-s", type=float, default=2.37)
ap.add_argument("--within-deg", type=float, default=10.0)
a = ap.parse_args()
ARMS = ("before", "after")
SAME = ("X0", "X45", "X-45", "X90", "mag")


def run_name(p):
    return os.path.basename(p)[: -len(".csv")]


def seed_key(r):
    s = r.split("_", 1)[1]
    return (1, 0) if s == "mag" else (0, abs(int(s[1:])), -int(s[1:]))


def heading_between(q, r):
    # HeadingFit's headingBetween: the twist about down of q conj(r), deg
    b1, b2, b3 = -r[1], -r[2], -r[3]
    r0 = q[0] * r[0] - q[1] * b1 - q[2] * b2 - q[3] * b3
    r3 = q[0] * b3 + q[1] * b2 - q[2] * b1 + q[3] * r[0]
    h = math.degrees(2.0 * math.atan2(r3, r0))
    return (h + 180.0) % 360.0 - 180.0


def apogee_s(cmd):
    m = re.search(r'--in (?:"([^"]+)"|(\S+))', open(cmd).read())
    evf = m.group(1) or m.group(2)
    meta = {}
    for ln in open(evf):
        if ln.startswith("META"):
            p = ln.split()
            meta[p[1]] = p[2]
        elif not ln.startswith("#"):
            break
    return (float(meta["t_apogee_flag_us"]) - float(meta["t_inflight_us"])) * 1e-6


def track(csv_path, t_end):
    # the in-flight attitude to t_end: times and quaternions, the hand-offs, and when the heading gate stopped
    # withholding the attitude (None: no hdg_unset column)
    t, q, h = [], [], []
    att = None
    with open(csv_path) as f:
        rd = csv.reader(f)
        hd = next(rd)
        it, iq, ih = hd.index("t_s"), hd.index("qw"), hd.index("hdg_handoffs")
        iu = hd.index("hdg_unset") if "hdg_unset" in hd else None
        for row in rd:
            ts = float(row[it])
            if ts < 0.0:
                continue
            if ts > t_end + 0.5:
                break
            t.append(ts)
            q.append([float(row[iq + k]) for k in range(4)])
            h.append(int(float(row[ih])))
            if iu is not None and att is None and ts <= t_end and int(float(row[iu])) == 0:
                att = "pad" if len(t) == 1 else ts
    if iu is not None and att is None:
        att = "never"
    return t, q, h, att


def boost(epochs_path):
    used = held = 0
    with open(epochs_path) as f:
        for row in csv.DictReader(f):
            ts = float(row["t_s"])
            if 0.0 <= ts <= a.burnout_s:
                used += int(row["used_rr"])
                held += int(row["dv_held_rr"])
    return used, held


R = {}
fails = []
for arm in ARMS:
    for c in sorted(glob.glob(os.path.join(a.out, arm, "p?_*.csv.cmd"))):
        p = c[: -len(".cmd")]
        rn = run_name(p)
        ex = open(p + ".exit").read().strip() if os.path.exists(p + ".exit") else "?"
        if ex != "0":
            fails.append("%s/%s exited %s" % (arm, rn, ex))
            continue
        t_apo = apogee_s(c)
        ev = json.load(open(p + ".events.json"))
        fl, dv = ev.get("fit_latched") or {}, ev.get("dv") or {}
        t, q, h, att = track(p, t_apo)
        ho = next((t[i] for i in range(len(h)) if h[i] > 0), None)
        R[arm, rn] = dict(t=t, q=q, t_apo=t_apo, handoffs=h[-1] if h else 0, att=att,
                          handoff_s=fl.get("handoff_s") or ho, latched=fl.get("handoffs", 0),
                          fit=(fl.get("epochs", 0), fl.get("rr", 0)),
                          dv=(dv.get("latches", 0), dv.get("latch_releases", 0), dv.get("held_rr", 0)),
                          boost=boost(p + ".epochs.csv"))

# each run against its phase's X0 in the same arm
for (arm, rn), r in R.items():
    ref = R.get((arm, rn.split("_")[0] + "_X0"))
    r["apo"] = r["within20"] = None
    if ref is None or not r["t"]:
        continue
    d = []
    for ts, qq in zip(r["t"], r["q"]):
        k = min(bisect.bisect_left(ref["t"], ts), len(ref["t"]) - 1)
        d.append((ts, abs(heading_between(qq, ref["q"][k]))))
    at = [x for x in d if x[0] <= r["t_apo"]]
    r["apo"] = at[-1][1] if at else None
    out = [i for i, x in enumerate(at) if x[1] >= 20.0]
    r["within20"] = at[0][0] if not out else (at[out[-1] + 1][0] if out[-1] + 1 < len(at) else "never")

fmt = "%-6s %-9s | %-11s | %-9s | %-12s | %-9s | %-6s %-6s | %-6s"
print(fmt % ("arm", "run", "handed (s)", "fit took", "latch l/r/h", "boost u/h", "vsX0", "<20 at", "att"))


def att_str(v):
    return "-" if v is None else (v if isinstance(v, str) else "%.2f" % v)


for arm in ARMS:
    for rn in sorted({k[1] for k in R if k[0] == arm}, key=lambda s: (s[:2], seed_key(s))):
        r = R[arm, rn]
        hs = ("%.2f%s" % (r["handoff_s"], " L" if r["latched"] else "")) if r["handoffs"] else "none"
        w = r["within20"]
        print(fmt % (arm, rn, hs, "%d ep %d" % r["fit"], "%d/%d/%d" % r["dv"], "%d/%d" % r["boost"],
                     "-" if r["apo"] is None else "%.1f" % r["apo"],
                     "-" if w is None else (w if isinstance(w, str) else "%.2f" % w), att_str(r["att"])))


def span(v, f="%.1f"):
    v = [x for x in v if x is not None]
    if not v:
        return "-"
    lo, hi = min(v), max(v)
    return f % lo if f % lo == f % hi else (f % lo) + "-" + (f % hi)


print("\nper seed, over the phases (handed: n of 4; times in s after launch; vs X0 in deg at the apogee flag; att:"
      " the attitude no longer withheld)")
print("%-6s %-6s | %-6s %-11s | %-9s | %-17s | %-11s | %s" % ("seed", "arm", "handed", "at", "fit rr", "boost u/h",
                                                               "vs X0", "att"))


def att_span(rs):
    v = [r["att"] for r in rs]
    if all(x is None for x in v):
        return "-"
    nums = [x for x in v if isinstance(x, float)]
    words = ["%d %s" % (sum(1 for x in v if x == w), w) for w in ("pad", "never") if w in v]
    return ", ".join(([span(nums, "%.2f")] if nums else []) + words)


for s in sorted({k[1].split("_", 1)[1] for k in R}, key=lambda s: seed_key("p_" + s)):
    for arm in ARMS:
        rs = [R[k] for k in R if k[0] == arm and k[1].split("_", 1)[1] == s]
        print("%-6s %-6s | %d/%d    %-11s | %-9s | %-17s | %-11s | %s" % (
            s, arm, sum(1 for r in rs if r["handoffs"]), len(rs),
            span([r["handoff_s"] for r in rs if r["handoffs"]], "%.2f"), span([r["fit"][1] for r in rs], "%d"),
            span([r["boost"][0] for r in rs], "%d") + " / " + span([r["boost"][1] for r in rs], "%d"),
            span([r["apo"] for r in rs]), att_span(rs)))

diff = []
for rn in sorted({k[1] for k in R}):
    pb, pa = (os.path.join(a.out, arm, rn + ".csv") for arm in ARMS)
    if os.path.exists(pb) and os.path.exists(pa) and not filecmp.cmp(pb, pa, shallow=False):
        diff.append(rn)
print("\nbefore and after differ: %s" % (" ".join(diff) or "none"))

for (arm, rn), r in sorted(R.items()):
    if arm != "after" or rn.endswith("_mag"):
        continue
    if not r["handoffs"]:
        fails.append("after/%s: no hand-off" % rn)
    elif r["apo"] is None or r["apo"] > a.within_deg:
        fails.append("after/%s: %s deg from X0 at the apogee flag" % (rn, r["apo"]))
for rn in diff:
    if rn.split("_", 1)[1] in SAME:
        fails.append("%s: before and after differ" % rn)
print("\n" + ("\n".join("FAIL " + f for f in fails) if fails else "PASS"))
sys.exit(1 if fails else 0)
