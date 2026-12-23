"""#1796: the Tinker-Beetle V2 runs the cheaper epoch build from internal RAM.

The Beetle V2 (TR_BOARD_M2) took the Beetle V1's link fragment, raw_gnss_iram.lf, which kept the measurement builder
in internal RAM but its cheaper build (RawMeasBuilderLite) in flash: the V1's LC86G profile never ran it. The V2
flies the PX1105R image's profile, whose build_lite is on, ten epochs a second, so every epoch it built came from
flash through the instruction cache core 1's flight loop keeps full. The fragment is ESP-IDF's (ldgen), not host-
built, so these tests read it.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
FC = os.path.join(ROOT, "tinkerrocket-idf", "projects", "flight_computer")
FRAGMENT = os.path.join(FC, "main", "raw_gnss_iram.lf")
MAIN_CMAKE = os.path.join(FC, "main", "CMakeLists.txt")
PROFILE_APPLY = os.path.join(ROOT, "tinkerrocket-idf", "components", "TR_RawGnssShadow", "ReceiverProfileApply.h")


def read(path):
    with open(path) as fh:
        return fh.read()


def mapping(text, archive):
    """The entries of the [mapping] for one archive: {object: scheme}, comments dropped."""
    blocks = re.split(r"^\[mapping:[^\]]+\]\s*$", text, flags=re.M)
    for b in blocks:
        if re.search(r"^archive:\s*%s\s*$" % re.escape(archive), b, flags=re.M):
            entries = {}
            for line in b.splitlines():
                line = line.split("#", 1)[0].strip()
                m = re.match(r"^(\S+)\s+\((\w+)\)$", line)
                if m:
                    entries[m.group(1)] = m.group(2)
            return entries
    raise AssertionError("no mapping for %s" % archive)


def test_the_builder_and_its_cheaper_build_run_from_internal_ram():
    m = mapping(read(FRAGMENT), "libTR_GNSSRaw.a")
    assert m.get("*") == "noflash"
    # neither builder is sent back to flash
    assert "RawMeasBuilderLite" not in m, "the cheaper build the Beetle V2 runs is mapped %r" % m["RawMeasBuilderLite"]
    assert "RawMeasBuilder" not in m


def test_what_runs_once_an_ephemeris_or_a_satellite_stays_in_flash():
    m = mapping(read(FRAGMENT), "libTR_GNSSRaw.a")
    assert m.get("RtcmEphemeris") == "default"
    assert m.get("RawMeasCarrier") == "default"


def test_the_beetle_v2_takes_the_fragment():
    text = read(MAIN_CMAKE)
    m = re.search(r"if\(([^)]*)\)\s*\n\s*list\(APPEND _ldfrags \"raw_gnss_iram\.lf\"\)", text)
    assert m, "raw_gnss_iram.lf is not added to the link"
    assert "TR_BOARD_M2" in m.group(1)


def test_the_profile_the_beetle_v2_flies_builds_lite():
    # what makes the placement right: the PX1105R image's flight profile, the
    # Beetle V2's, is the mosaic's set, with the cheaper build on
    text = read(PROFILE_APPLY)
    px = re.search(r"inline void applyPx1105rFlightProfile\([^)]*\)\s*\{(.*?)\n\}", text, flags=re.S)
    assert px and "applyMosaicFlightProfile(p);" in px.group(1)
    mosaic = re.search(r"inline void applyMosaicFlightProfile\([^)]*\)\s*\{(.*?)\n\}", text, flags=re.S)
    assert mosaic and re.search(r"p\.build_lite\s*=\s*true;", mosaic.group(1))


def test_the_epoch_units_the_beetle_v3_never_runs_are_in_flash():
    # by their mangled names, which ldgen matches as text: a changed name,
    # parameter or class leaves the entry matching nothing, and 3.5 KB of the
    # internal RAM the filter's start needs gone with no message
    m = mapping(read(FRAGMENT), "libTR_RawGnssEKF.a")
    begin = "_ZN8gnss_raw10RawGnssEKFIfE14beginGnssRawAsILb0EEEbPKNS_7RawMeasEidRNS_12RawGnssStatsE"
    part = "_ZN8gnss_raw10RawGnssEKFIfE19updateGnssRawPartAsILb0EEEvPKNS_7RawMeasEiidRNS_12RawGnssStatsE"
    assert m.get("TR_RawGnssEKF:" + begin) == "default"
    assert m.get("TR_RawGnssEKF:" + part) == "default"
    # on the Beetle's chip alone: a P4 bench image with share_los off runs them
    assert re.search(r"^    if IDF_TARGET_ESP32S3 = y:\n        TR_RawGnssEKF:%s \(default\)\n        TR_RawGnssEKF:%s "
                     r"\(default\)\n(?!        )" % (begin, part), read(FRAGMENT), flags=re.M)
    # what those names encode, as declared
    text = read(os.path.join(ROOT, "tinkerrocket-idf", "components", "TR_RawGnssEKF", "TR_RawGnssEKF.h"))
    squeezed = re.sub(r"\s+", " ", text)
    assert ("template <bool kShare> bool beginGnssRawAs(const RawMeas* m, int n, double age_s, RawGnssStats& st);"
            in squeezed)
    assert ("template <bool kShare> void updateGnssRawPartAs(const RawMeas* m, int i0, int i1, double age_s, "
            "RawGnssStats& st);" in squeezed)
    assert re.search(r"^namespace gnss_raw\b", text, flags=re.M)
    assert re.search(r"template <typename \w+>\s*class RawGnssEKF\b", text)
