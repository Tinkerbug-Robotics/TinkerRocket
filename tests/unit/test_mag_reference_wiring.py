"""#1788: the magnetometer's reference field is the model's at the pad datum, or none.

A start with no fix has no pad datum, and the filter's start took the model at the datum's zeros, 0 N 0 E: a calibrated
magnetometer at a mid-latitude site then failed every sample, and the pad card's Mag went amber. The rule is
mag_reference_policy.h's (host-tested with the real GpsInsEKF in tests_cpp/test_mag_reference_policy.cpp, and the raw
filter's no-model window in tests_cpp/test_raw_gnss_shadow.cpp). These tests check that main.cpp hands every start the
rule's field, at the pad datum or none, and nothing else. main.cpp is not host-built, so they read the source.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
MAIN_CPP = os.path.join(ROOT, "tinkerrocket-idf", "projects", "flight_computer", "main", "main.cpp")


def code():
    """main.cpp without its comments, each whitespace run collapsed to one space."""
    with open(MAIN_CPP) as fh:
        src = fh.read()
    src = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
    src = re.sub(r"//[^\n]*", "", src)
    return re.sub(r"\s+", " ", src)


def block_after(src, head, start=0):
    i = src.index(head, start)
    j = src.index("{", i + len(head) - 1)
    depth, k = 0, j
    while True:
        depth += (src[k] == "{") - (src[k] == "}")
        k += 1
        if depth == 0:
            return src[j:k]


# the statement before it, so the block is not under a condition or in one start's branch only
BEFORE = ('ESP_LOGI(TAG, "[EKF] Declination %.2f deg (WMM2025, %u-%02u-%02u)", (double)decl_deg, '
          "gnss_latest_si.year, gnss_latest_si.month, gnss_latest_si.day); ")
REF = ("{ const double dy = (yr >= 2020 && yr <= 2035) ? decimal_year_for_wmm : (double)TR_GeoMag::WMM_EPOCH; "
       "float ref_ned_uT[3]; MagReference::atPad(have_ref_pos, ref_lat_rad, ref_lon_rad, ref_alt_m, dy, ref_ned_uT); "
       "ekf.setMagReference(ref_ned_uT);")


def test_every_start_hands_on_the_rules_field():
    src = code()
    assert '#include "mag_reference_policy.h"' in src
    start = block_after(src, "if (!frame_hold && (normal_init || degraded_init)) {")
    assert start.count(BEFORE + REF) == 1
    # after the filter's start, in its own block: not under a condition, so with no pad datum the zeros clear a
    # reference an earlier start set
    assert start.index("ekf.init(ekf_imu, init_gnss, ekf_mag);") < start.index(REF)
    assert "ekf.setDeclination(decl_deg * ((float)M_PI / 180.0f)); ESP_LOGI(" in start
    assert start.index("ekf.setDeclination(") < start.index(REF)


def test_the_model_is_taken_only_through_the_rule():
    src = code()
    assert "TR_GeoMag::fieldNED_uT(" not in src, "the model's field is the rule's alone"
    assert src.count("ekf.setMagReference(") == 1
    assert src.count("MagReference::atPad(") == 1


def test_the_declination_is_at_the_site_only_with_a_pad_datum():
    """Already so: with no pad datum the configured declination, as the field is none."""
    start = block_after(code(), "if (!frame_hold && (normal_init || degraded_init)) {")
    assert "float decl_deg = config::MAGNETIC_DECLINATION_DEG;" in start
    assert "if (have_ref_pos && yr >= 2020 && yr <= 2035) {" in start


def test_the_pad_cards_amber_is_the_filters_verdict():
    """With a model, its size; with none, the calibration (the review's: the legacy window passes most of an
    uncalibrated magnetometer's attitudes)."""
    assert "if (mag_st == SH_OK && ekf.getMagCalSuspect()) {" in code()


def test_every_build_hands_the_filter_the_calibration():
    """#1788: GpsInsEKF takes it too (with no reference it is its test), so it is no longer the raw images' alone."""
    src = code()
    call = "ekf.setMagCalibration(magHardIronApplied(), sensor_collector.isSimActive());"
    assert src.count(call) == 1
    i = src.index(call)
    assert not src[:i].rstrip().endswith("RAW_NAV_WHEN(RAW_ON)")
    # not under #if TR_RAW_GNSS_PRIMARY: the preprocessor lines survive code(), so the nearest #if/#endif before
    # each is not an open TR_RAW_GNSS_PRIMARY
    for anchor in (call, "static bool magHardIronApplied() {"):
        before = src[:src.index(anchor)]
        last_if = before.rfind("#if TR_RAW_GNSS_PRIMARY")
        assert last_if < 0 or before.rfind("#endif") > last_if, anchor
    with open(os.path.join(os.path.dirname(MAIN_CPP), "raw_nav_auto.h")) as fh:
        auto = fh.read()
    assert "TR_NAV_BOTH(setMagCalibration)" in auto and "TR_NAV_RAW(setMagCalibration)" not in auto
