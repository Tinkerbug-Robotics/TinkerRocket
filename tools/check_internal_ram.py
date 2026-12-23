#!/usr/bin/env python3
"""Fail when an ESP-IDF image leaves less internal RAM than it needs to start.

What an image leaves of its internal RAM at link time is all the heap its
tasks' stacks and its buffers come from. The Tinker-Beetle V3's flight computer
(ESP32-S3) starts its one navigation filter only if enough of it is left at the
end of setup (main.cpp startRawShadow, config.h RAW_NAV_*), so growth that
builds cleanly can leave the board with no navigation. This makes CI say so
(.github/workflows/firmware-build.yml, the row's min_internal_free).

    idf.py -B build_m2 size --format json2 --output-file size.json
    python3 tools/check_internal_ram.py size.json --min-free 136000
"""
import argparse
import json
import sys


def internal_ram(size):
    """(used, free) of the image's internal data RAM: the ESP32-S3's DIRAM, by esp-idf-size's json2."""
    for region in size.get("layout", []):
        if region["name"] == "DIRAM":
            return region["used"], region["free"]
    raise KeyError("no DIRAM region in this size report: " + ", ".join(r["name"] for r in size.get("layout", [])))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("size_json", help="idf.py size --format json2 --output-file")
    ap.add_argument("--min-free", type=int, required=True, help="bytes of internal RAM the image has to leave")
    a = ap.parse_args(argv)
    with open(a.size_json) as fh:
        used, free = internal_ram(json.load(fh))
    print(f"internal RAM: {used:,} B used by the image, {free:,} B left, {a.min_free:,} B needed")
    if free >= a.min_free:
        return 0
    print(f"{a.min_free - free:,} B short: this image may not start its navigation filter. Move buffers to PSRAM or "
          "code to flash (main/raw_gnss_iram.lf); lower the floor only with a boot log that shows the room "
          "(the two '[RAWGNSS] memory' lines).", file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
