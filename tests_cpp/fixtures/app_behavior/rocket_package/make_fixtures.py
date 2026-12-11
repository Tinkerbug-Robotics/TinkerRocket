#!/usr/bin/env python3
"""Write the .trfw files both apps' package readers are tested against.

The case table beside this folder, ../rocket_package.json, says what each file
must read as. The good ones come from make_trfw.py itself; the bad ones are
each one fault a real file could have. tests/unit/test_make_trfw.py checks
that the committed files still match what this script writes.

Run from anywhere:  python3 make_fixtures.py
"""
from __future__ import annotations

import json
import struct
import sys
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
sys.path.insert(0, str(REPO / "tinkerrocket-idf" / "tools"))
import image_info  # noqa: E402
import make_trfw  # noqa: E402

ZIP_TIME = make_trfw.ZIP_TIME


def esp_image(project: str, version: str, chip_id: int, size: int = 1024) -> bytes:
    """A minimal ESP-IDF app image: what image_info.parse and both apps'
    EspImage.parse read, and nothing more."""
    b = bytearray((i * 7) % 251 for i in range(size))
    b[0] = 0xE9
    struct.pack_into("<H", b, 12, chip_id)
    struct.pack_into("<I", b, 32, 0xABCD5432)
    for off, text, n in ((48, version, 32), (80, project, 32)):
        raw = text.encode()[: n - 1]
        b[off:off + n] = raw + bytes(n - len(raw))
    return bytes(b)


IMAGES = {
    "oc-v10.bin": esp_image("out_computer", "c0ffee12-v10+20261211-1200", 0x0009),
    "fc-v10.bin": esp_image("flight_computer", "c0ffee12-v10+20261211-1201", 0x0012),
    "oc-v11.bin": esp_image("out_computer", "c0ffee12-v11+20261211-1202", 0x0009),
}


def _zip(out: Path, entries: list[tuple[str, bytes]],
         compression: int = zipfile.ZIP_STORED) -> None:
    with zipfile.ZipFile(out, "w", compression=compression) as z:
        for name, data in entries:
            info = zipfile.ZipInfo(name, date_time=ZIP_TIME)
            info.compress_type = compression
            info.external_attr = 0o644 << 16
            z.writestr(info, data)


def _manifest_bytes(m: dict) -> bytes:
    return (json.dumps(m, indent=2) + "\n").encode()


def write_all(dest: Path) -> None:
    dest.mkdir(parents=True, exist_ok=True)
    src = dest / "_images"
    src.mkdir(exist_ok=True)
    for name, data in IMAGES.items():
        (src / name).write_bytes(data)
    oc, fc, oc11 = src / "oc-v10.bin", src / "fc-v10.bin", src / "oc-v11.bin"

    # Good: a Tinker-Mantis V10 pair, and a V11, whose flight computer runs
    # the V10 image.
    m = make_trfw.write_package([oc, fc], dest / "ok.trfw")
    make_trfw.write_package([oc11, fc], dest / "v11.trfw")

    # Compressed: what a Mac's "Compress" makes. The apps read stored zips only.
    make_trfw.write_package([oc, fc], dest / "compressed.trfw",
                            compression=zipfile.ZIP_DEFLATED)

    # Not a zip at all, and a good file cut short (no end-of-archive record).
    (dest / "not_a_zip.trfw").write_bytes(IMAGES["oc-v10.bin"])
    good = (dest / "ok.trfw").read_bytes()
    (dest / "truncated.trfw").write_bytes(good[: len(good) // 2])

    # The two images with no manifest.
    _zip(dest / "no_manifest.trfw",
         [("oc-v10.bin", IMAGES["oc-v10.bin"]), ("fc-v10.bin", IMAGES["fc-v10.bin"])])

    # A manifest with no bundle, and one with two.
    no_bundle = dict(m)
    no_bundle.pop("bundles")
    _zip(dest / "no_bundle.trfw",
         [("manifest.json", _manifest_bytes(no_bundle)),
          ("oc-v10.bin", IMAGES["oc-v10.bin"]), ("fc-v10.bin", IMAGES["fc-v10.bin"])])
    two = dict(m, bundles=m["bundles"] * 2)
    _zip(dest / "two_bundles.trfw",
         [("manifest.json", _manifest_bytes(two)),
          ("oc-v10.bin", IMAGES["oc-v10.bin"]), ("fc-v10.bin", IMAGES["fc-v10.bin"])])

    # The manifest names an image the archive does not hold.
    _zip(dest / "missing_image.trfw",
         [("manifest.json", _manifest_bytes(m)), ("oc-v10.bin", IMAGES["oc-v10.bin"])])

    # One byte of the flight computer image changed after the manifest was
    # written: the size matches, the SHA-256 does not.
    bad = bytearray(IMAGES["fc-v10.bin"])
    bad[600] ^= 0xFF
    _zip(dest / "damaged.trfw",
         [("manifest.json", _manifest_bytes(m)),
          ("oc-v10.bin", IMAGES["oc-v10.bin"]), ("fc-v10.bin", bytes(bad))])

    for p in src.iterdir():
        p.unlink()
    src.rmdir()


if __name__ == "__main__":
    write_all(HERE)
    print(f"wrote {sorted(p.name for p in HERE.glob('*.trfw'))}")
