"""The flight log parser reads the snapshot's ref_datum_converged byte as the flight computer writes it.

flight_computer/main/pad_datum_floor.h snapshotByte packs the verdict in bit 0 and the GNSS backstop's own height
datum less ref_alt_m in bits 1-7 (signed whole meters, -64..+63); tests_cpp/test_pad_datum_floor.cpp pins it on the
C++. Data_Analysis/plot_flight_data_mini.py decode_ref_datum_byte is its reader: this re-encodes every split as the
header does and reads it back, and checks the header's range is the one assumed here.
"""
import os
import re
import sys

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
DA = os.path.join(ROOT, "Data_Analysis")
HEADER = os.path.join(ROOT, "tinkerrocket-idf", "projects", "flight_computer", "main", "pad_datum_floor.h")
sys.path.insert(0, DA)

from plot_flight_data_mini import decode_ref_datum_byte  # noqa: E402


def encode(converged, split_m):
    """snapshotByte, as pad_datum_floor.h writes it (round half away from zero, as std::round)."""
    m = int(abs(split_m) + 0.5) * (1 if split_m >= 0 else -1)
    if not converged or m < -64 or m > 63:
        return 0
    return 1 | ((m & 0x7F) << 1)


def test_the_headers_range_and_layout():
    src = open(HEADER).read()
    assert re.search(r"kSplitMinM = -64;", src) and re.search(r"kSplitMaxM = 63;", src)
    assert "1u | ((static_cast<unsigned>(steps) & 0x7Fu) << 1)" in src
    assert "int steps = static_cast<int>((b >> 1) & 0x7Fu);" in src and "if (steps & 0x40) steps -= 0x80;" in src


def test_every_split_reads_back():
    for m in range(-64, 64):
        assert decode_ref_datum_byte(encode(True, m)) == (True, float(m)), m


def test_older_logs_and_the_flight_of_2026_11_21():
    assert decode_ref_datum_byte(0) == (False, None)
    assert decode_ref_datum_byte(1) == (True, 0.0)
    # the board's pad fix -0.33 m under a datum of 10.64 m
    assert decode_ref_datum_byte(encode(True, -0.33 - 10.64)) == (True, -11.0)
    assert decode_ref_datum_byte(0xEB) == (True, -11.0)


def test_bit_zero_is_the_verdict():
    for b in range(256):
        converged, split = decode_ref_datum_byte(b)
        assert converged == bool(b & 1)
        assert (split is None) == (not b & 1)
