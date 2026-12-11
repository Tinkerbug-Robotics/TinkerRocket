#!/usr/bin/env bash
# Plot a board's gerbers + drill files with git provenance recorded alongside.
#
# The source .kicad_pcb is never modified. The board's marketing version lives in
# its title block as (rev "V3") and reaches the silkscreen through ${REVISION};
# this script only checks that it agrees with the git tag, and writes the full
# descriptor into a README.txt beside the gerbers.
#
#   tools/plot_gerbers.sh <board> [--allow-dirty] [--outdir DIR] [--aux-origin]
#
# --aux-origin plots the gerbers and the drill file from the board's drill/place (aux) origin instead of KiCad's
# page origin, so they share one frame with a placement (CPL) file exported from that origin, as a JLC
# assembly order expects. Without it, the output is unchanged.
#
# The gerbers are plotted with --check-zones: kicad-cli refills any out-of-date copper pour in memory
# first, so a board saved with stale fills (a pour still merged into a fiducial, say) plots as DRC
# sees it. The .kicad_pcb on disk is still not changed.
#
# Only the fab layers are plotted: every copper layer the board has, both pastes, silkscreens and
# masks, and Edge.Cuts, as .gbr files with X2 attributes. A bare `pcb export gerbers` also writes the
# Fab, courtyard, User and Margin layers (31 files on the Tinker-Beetle, whose User.Drawings carries a
# copy of its fab notes), and a bare `pcb export drill` mixes NPTH holes into one file. The drill
# files are split PTH / NPTH, in mm, with Gerber X2 drill maps, as the JLCPCB packages are.
#
# <board> is a folder under hardware/: a product-line board (tinker-mantis) or a
# retired one under hardware/legacy/ (legacy/base-station, or just base-station).
#
# See docs/board-versioning.md for what major/minor/patch mean for a PCB.
set -euo pipefail

KICAD_CLI="${KICAD_CLI:-/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli}"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

board="${1:-}"; shift || true
allow_dirty=0; outdir=""; aux_origin=0
while [ $# -gt 0 ]; do
  case "$1" in
    --allow-dirty) allow_dirty=1 ;;
    --outdir) outdir="$2"; shift ;;
    --aux-origin) aux_origin=1 ;;
    *) echo "unknown option: $1" >&2; exit 2 ;;
  esac; shift
done

if [ -z "$board" ]; then
  echo "usage: $(basename "$0") <board> [--allow-dirty] [--outdir DIR] [--aux-origin]" >&2
  echo "boards:" >&2
  for d in "$REPO"/hardware/*/ "$REPO"/hardware/legacy/*/; do
    d="${d%/}"; n="$(basename "$d")"
    [ -f "$d/$n.kicad_pcb" ] && echo "  ${d#"$REPO/hardware/"}" >&2
  done
  exit 2
fi

# A retired board can be named without its legacy/ prefix.
board="${board%/}"
if [ ! -d "$REPO/hardware/$board" ] && [ -d "$REPO/hardware/legacy/$board" ]; then
  board="legacy/$board"
fi
name="$(basename "$board")"
pcb="$REPO/hardware/$board/$name.kicad_pcb"
[ -f "$pcb" ] || { echo "no such board: $board" >&2; exit 2; }
[ -x "$KICAD_CLI" ] || { echo "kicad-cli not found at $KICAD_CLI" >&2; exit 2; }
outdir="${outdir:-$REPO/hardware/$board/gerbers}"

# Tags are <name>-v<semver>. The product-line boards were renamed on 2026-09-24
# and their earlier revisions stay tagged under the old name, so provenance
# searches both: rocket-computer-v9.0.0 is the V9 of what is now tinker-mantis.
case "$name" in
  tinker-mantis) prefixes="tinker-mantis rocket-computer" ;;
  tinker-beetle) prefixes="tinker-beetle rocket-computer-mini" ;;
  tinker-base)   prefixes="tinker-base base-station-mini" ;;
  *)             prefixes="$name" ;;
esac
match=()
for p in $prefixes; do match+=(--match "${p}-v*"); done

cd "$REPO"

# ---- provenance ------------------------------------------------------------
dirty=""
if ! git diff --quiet -- "hardware/$board" || ! git diff --cached --quiet -- "hardware/$board"; then
  dirty="-dirty"
fi
describe="$(git describe --tags "${match[@]}" --always --dirty 2>/dev/null || git rev-parse --short HEAD)"
commit="$(git rev-parse HEAD)"
tag_ver="$(git describe --tags "${match[@]}" --abbrev=0 2>/dev/null || echo '<untagged>')"

if [ -n "$dirty" ] && [ "$allow_dirty" -eq 0 ]; then
  echo "REFUSING: hardware/$board has uncommitted changes." >&2
  echo "  Gerbers plotted now could not be reproduced from any commit." >&2
  echo "  Commit first, or re-run with --allow-dirty to plot anyway." >&2
  exit 1
fi

# ---- silkscreen version vs tag --------------------------------------------
rev="$(sed -n 's/.*(rev "\([^"]*\)").*/\1/p' "$pcb" | head -1)"
if [ -z "$rev" ]; then
  echo "WARNING: $board has no (rev \"...\") in its title block — silkscreen \${REVISION} will be blank." >&2
elif [ "$tag_ver" != "<untagged>" ]; then
  # tag  <board>-v3.1.0  should agree with rev  V3.1  (or V3)
  semver="$tag_ver"
  for p in $prefixes; do
    case "$tag_ver" in "${p}-v"*) semver="${tag_ver#"${p}"-v}" ;; esac
  done
  major="${semver%%.*}"; rest="${semver#*.}"; minor="${rest%%.*}"
  if [ "$rev" != "V${major}" ] && [ "$rev" != "V${major}.${minor}" ]; then
    echo "WARNING: title-block rev '$rev' disagrees with tag '$tag_ver'." >&2
    echo "  The silkscreen will read '$rev'. Fix one of them before fabricating." >&2
  fi
fi

# ---- plot ------------------------------------------------------------------
mkdir -p "$outdir"
echo "plotting $board  rev=${rev:-<none>}  $describe"
origin="KiCad page origin"
gerber_opts=(); drill_opts=()
if [ "$aux_origin" -eq 1 ]; then
  origin="board drill/place (aux) origin"
  gerber_opts=(--use-drill-file-origin); drill_opts=(--drill-origin plot)
fi
# the ${a[@]+"${a[@]}"} form keeps an empty array legal under set -u in macOS's bash 3.2
# the board's copper layers, in stack order, from its (layers ...) table
cu_layers="$(sed -n '/^	(layers/,/^	)/p' "$pcb" | sed -n 's/^		([0-9]* "\([A-Za-z0-9]*\.Cu\)".*/\1/p' | paste -sd, -)"
[ -n "$cu_layers" ] || { echo "could not read the copper layers of $pcb" >&2; exit 1; }
fab_layers="$cu_layers,F.Paste,B.Paste,F.SilkS,B.SilkS,F.Mask,B.Mask,Edge.Cuts"
"$KICAD_CLI" pcb export gerbers --check-zones --no-protel-ext --layers "$fab_layers" \
  ${gerber_opts[@]+"${gerber_opts[@]}"} --output "$outdir/" "$pcb" >/dev/null
"$KICAD_CLI" pcb export drill --format excellon --excellon-units mm --excellon-zeros-format decimal \
  --excellon-oval-format alternate --excellon-separate-th --generate-map --map-format gerberx2 \
  ${drill_opts[@]+"${drill_opts[@]}"} --output "$outdir/" "$pcb" >/dev/null

# ---- provenance record -----------------------------------------------------
cat > "$outdir/README.txt" <<EOF
TinkerRocket — $board
Silkscreen revision : ${rev:-<none>}
Git tag             : $tag_ver
Git describe        : $describe
Commit              : $commit
Plotted             : $(date -u '+%Y-%m-%dT%H:%M:%SZ')
Coordinates from    : $origin
Copper pours        : refilled before plotting where out of date (--check-zones)
Tool                : $("$KICAD_CLI" --version 2>/dev/null | head -1)
$( [ -n "$dirty" ] && echo "
WARNING: plotted from a DIRTY working tree. These files do not correspond
to any commit and cannot be reproduced. Do not fabricate from this set." )
EOF

echo "wrote $(ls -1 "$outdir" | wc -l | tr -d ' ') files to $outdir"
[ -n "$dirty" ] && echo "NOTE: dirty tree — see the warning in README.txt" >&2
exit 0
