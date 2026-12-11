#!/usr/bin/env bash
# unset_handoff_sweep.sh BIN EVENTS_DIR OUT_DIR -- a launch with no magnetometer heading, handed over under the
# Doppler change check's latch (RawGnssShadow::Config::heading_fit_latched) or not, on the V10's 2026-11-21 flight.
#
# EVENTS_DIR holds pA_s60.events .. pD_s60.events: that flight's log (extract.py --sdr) in four IMU phases, its pad
# lengthened to 60 s with the GNSS board's own recording spliced in (README: "An unset launch heading under the
# change check's latch"). Each phase is replayed with the magnetometer refused (--mag-flags 0) from pad headings
# X = 0, +-45, +-90, +-135 and 180 deg off the flown one (--seed-heading-error-deg -18.57 + X: the flown pad heading
# was 18.57 deg off, measured), and as logged (the MAG-fused arm, pP_mag), each with --fit-latched 0 (OUT_DIR/before)
# and 1 (OUT_DIR/after). unset_handoff_table.py OUT_DIR then prints the table and checks it; its exit is this
# script's.
#
# BIN is raw_replay_mosaic built with RAW_REPLAY_FITLATCH on (the default where the tree has heading_fit_latched;
# without it --fit-latched is ignored, with a warning, and the two arms are one). JOBS replays run at once (default:
# the machine's CPUs).
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BIN=$1; EV=$2; OUT=$3
JOBS=${JOBS:-$(sysctl -n hw.ncpu 2>/dev/null || nproc)}
E=18.57
mkdir -p "$OUT/before" "$OUT/after"
for P in A B C D; do
    # the pad's gyro bias each phase's own still pad gives (deg/s)
    case $P in
        A) SGD="0.299,0.0656,-0.2248";;
        B) SGD="0.2926,0.0495,-0.2208";;
        C) SGD="0.3026,0.0596,-0.2276";;
        D) SGD="0.2966,0.06,-0.2191";;
    esac
    EVF="$EV/p${P}_s60.events"
    [ -f "$EVF" ] || { echo "missing $EVF" >&2; exit 2; }
    for ARM in before after; do
        FL=0; [ $ARM = after ] && FL=1
        for X in 0 45 -45 90 -90 135 -135 180; do
            D=$(python3 -c "print(round(-$E + $X, 2))")
            O="$OUT/$ARM/p${P}_X${X}.csv"
            echo "\"$BIN\" --in \"$EVF\" --out \"$O\" --receiver sdr --mag-flags 0 --seed-heading-error-deg $D" \
                 "--seed-gyro-dps $SGD --fit-latched $FL" > "$O.cmd"
        done
        O="$OUT/$ARM/p${P}_mag.csv"
        echo "\"$BIN\" --in \"$EVF\" --out \"$O\" --receiver sdr --seed-gyro-dps $SGD --fit-latched $FL" > "$O.cmd"
    done
done
ls "$OUT"/before/*.cmd "$OUT"/after/*.cmd | xargs -P "$JOBS" -I{} bash -c \
    'c="{}"; o="${c%.cmd}"; bash "$c" > "$o.stdout" 2> "$o.stderr"; echo "$?" > "$o.exit"'
python3 "$HERE/unset_handoff_table.py" "$OUT"
