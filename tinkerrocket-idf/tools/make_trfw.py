#!/usr/bin/env python3
"""Pack a rocket's two firmware images into one .trfw file for the apps.

A .trfw is a zip with NO compression holding `manifest.json` and the two
images: the out computer's and the flight computer's, from the same commit,
for one rocket board. The manifest has the release manifest's schema
(image_info.py --manifest) with exactly one entry in `bundles`. Anyone can
open it on a Mac; the apps read it with a small reader of their own, which is
why nothing in it may be compressed. Plan: docs/plans/rocket-firmware-bundle.md.

The pair must be one bundles.json lists (a Tinker-Mantis V11 out computer goes
with the V10 flight computer image, for example) and both images must come from
the same commit, or nothing is written.

Usage:
    python3 make_trfw.py <folder>              # the folder's two .bin files
    python3 make_trfw.py <oc.bin> <fc.bin>     # in either order
Options:
    -o, --output PATH   where to write (default: <product>-<board>-<commit>.trfw)
    --tag TAG           the manifest's tag (default: local-<commit>)
"""
from __future__ import annotations

import argparse
import json
import sys
import zipfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import image_info  # noqa: E402

BUNDLES_JSON = Path(__file__).resolve().parent / "bundles.json"
# A fixed timestamp, so the same two images always make the same file.
ZIP_TIME = (1980, 1, 1, 0, 0, 0)


class PackageError(ValueError):
    """The images cannot be packed as one rocket's pair."""


def package_manifest(paths: list[Path], tag: str | None = None,
                     pairs: list[dict] | None = None) -> dict:
    """The manifest for a package of these two images, or PackageError."""
    if len(paths) != 2:
        raise PackageError(f"a package holds two images, not {len(paths)}")
    if paths[0].name == paths[1].name:
        raise PackageError(f"both images are named {paths[0].name}")
    pairs = pairs if pairs is not None else image_info.load_pairs(BUNDLES_JSON)
    infos = []
    for p in paths:
        info = image_info.parse(p)
        info["board"] = image_info.board_of(info["version"])
        infos.append(info)
    projects = sorted(i["project"] for i in infos)
    if projects != sorted([image_info.PROJECT_OC, image_info.PROJECT_FC]):
        raise PackageError("a package holds one out_computer and one flight_computer image, "
                           f"not {' and '.join(projects)}")
    oc = next(i for i in infos if i["project"] == image_info.PROJECT_OC)
    fc = next(i for i in infos if i["project"] == image_info.PROJECT_FC)
    pair = next((p for p in pairs if p["board"] == oc["board"]), None)
    if pair is None:
        raise PackageError(f"no rocket in bundles.json has an out computer on board "
                           f"{oc['board'] or '(none)'} ({oc['file']}, {oc['version']})")
    if fc["board"] != pair["fc_board"]:
        raise PackageError(f"a {pair['product']} {pair['board']} flies the "
                           f"{pair['fc_board']} flight computer image, not "
                           f"{fc['board'] or '(none)'} ({fc['file']})")
    m = image_info.manifest(tag or f"local-{image_info.commit_of(oc['version'])}",
                            [str(p) for p in paths], [pair])
    if len(m["bundles"]) != 1:   # bundles() raises first; this is a backstop
        raise PackageError("the two images do not make one pair")
    return m


def write_package(paths: list[Path], out: Path, tag: str | None = None,
                  pairs: list[dict] | None = None,
                  compression: int = zipfile.ZIP_STORED) -> dict:
    """Write the package and return its manifest. `compression` is a test
    hook: the apps refuse anything but ZIP_STORED."""
    m = package_manifest(paths, tag, pairs)
    with zipfile.ZipFile(out, "w", compression=compression) as z:
        def add(name: str, data: bytes) -> None:
            info = zipfile.ZipInfo(name, date_time=ZIP_TIME)
            info.compress_type = compression
            info.external_attr = 0o644 << 16
            z.writestr(info, data)
        add("manifest.json", (json.dumps(m, indent=2) + "\n").encode())
        for p in paths:
            add(p.name, p.read_bytes())
    return m


def _inputs(args: list[str]) -> list[Path]:
    if len(args) == 1 and Path(args[0]).is_dir():
        return sorted(Path(args[0]).glob("*.bin"))
    return [Path(a) for a in args]


def main(argv: list[str]) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("inputs", nargs="+", help="a folder, or the two .bin files")
    ap.add_argument("-o", "--output")
    ap.add_argument("--tag")
    a = ap.parse_args(argv[1:])
    paths = _inputs(a.inputs)
    try:
        m = package_manifest(paths, a.tag)
        b = m["bundles"][0]
        out = Path(a.output) if a.output else Path(
            f"{b['product']}-{b['board']}-"
            f"{image_info.commit_of(m['images'][0]['version'])}.trfw")
        write_package(paths, out, a.tag)
    except (image_info.NotAnEspImage, image_info.BundleError, PackageError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 1
    for i in m["images"]:
        print(f"  {i['project']:16} {i['version']}  ({i['file']}, {i['size']} B)")
    print(f"wrote {out}: {b['product']} {b['board']}, tag {m['tag']}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
