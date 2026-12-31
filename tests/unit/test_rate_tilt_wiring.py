"""The additions to the guided fin command, as main.cpp wires them.

The gain that falls with speed, the rate damping, the boost tilt hold and the coast's fin pulses are host-tested in
rate_tilt_policy.h and tab_pulse_policy.h (tests_cpp/test_rate_tilt_policy.cpp, test_tab_pulse_policy.cpp). main.cpp is
not host-built, so these tests read its source: that both the flight and the fin ground test use the one function, that
the order is gain, terms, pulse, that the settings come from and go to the same keys, that an older app's frame changes
nothing, and that every one of them starts at 0.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
IDF = os.path.join(ROOT, "tinkerrocket-idf")
FC = os.path.join(IDF, "projects", "flight_computer", "main")
OC_CPP = os.path.join(IDF, "projects", "out_computer", "main", "main.cpp")


def code(path):
    """A source file without its comments, each whitespace run collapsed to one space."""
    with open(path) as fh:
        src = fh.read()
    src = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
    src = re.sub(r"//[^\n]*", "", src)
    return re.sub(r"\s+", " ", src)


def block(src, head):
    """The braces that follow the one place `head` stands."""
    assert src.count(head) == 1, (head, src.count(head))
    j = src.index("{", src.index(head) + len(head) - 1)
    depth, k = 0, j
    while True:
        depth += (src[k] == "{") - (src[k] == "}")
        k += 1
        if depth == 0:
            return src[j:k]


def in_order(src, *parts):
    at = -1
    for part in parts:
        assert src.count(part) == 1, (part, src.count(part))
        assert src.index(part) > at, part
        at = src.index(part)


def test_every_addition_is_off_as_shipped():
    cfg = code(os.path.join(FC, "config.h"))
    for name in ("PN_GAIN_FALL_SPEED_MPS", "PN_RATE_DAMP_DEG_PER_RPS", "PN_BOOST_TILT_DEG_PER_RAD", "PN_FIN_PULSE_DEG"):
        assert re.search(r"%s ?= ?0\.0f;" % name, cfg), name


def test_the_guided_branch_applies_the_gain_then_the_terms_then_a_pulse():
    guided = block(code(os.path.join(FC, "main.cpp")), "if (coast_flight_stabilization_active) {")
    in_order(
        guided,
        "float accel_to_fin_deg = RateTilt::accelToFin(pn_accel_to_fin, pn_rate_tilt, speed, rho);",
        "pn_last_accel_to_fin = accel_to_fin_deg;",
        "float pitch_fin = accel_to_fin_deg * pitch_accel;",
        "float yaw_fin = accel_to_fin_deg * yaw_accel;",
        "ekf.getRotRateEst(body_rates_rps);",
        "RateTilt::addTerms( {pitch_fin, yaw_fin}, pn_rate_tilt, quat, body_rates_rps, speed, rho, !burnout_detected);",
        "pitch_fin = fins.pitch_deg; yaw_fin = fins.yaw_deg;",
        "fin_pulses.step( {pn_fin_pulse_deg, burnout_detected, (uint32_t)(now_ms - launch_time_millis), speed, lean_deg});",
        "if (pulse.axis == TabPulse::Axis::Pitch) pitch_fin = pulse.deg; "
        "else if (pulse.axis == TabPulse::Axis::Yaw) yaw_fin = pulse.deg;",
        "pn_last_pitch_fin_deg = pitch_fin; pn_last_yaw_fin_deg = yaw_fin;",
    )


def test_the_fin_ground_test_runs_the_flights_own_terms_and_no_pulse():
    src = code(os.path.join(FC, "main.cpp"))
    assert src.count("RateTilt::addTerms(") == 2
    ground = src.index("float accel_to_fin = config::GROUND_TEST_ACCEL_TO_FIN;")
    call = src.index("RateTilt::addTerms( {pitch_fin, yaw_fin}, pn_rate_tilt, quat, w, "
                     "RateTilt::RATE_REF_SPEED_MPS, RateTilt::RHO_REF_KG_M3, true);")
    assert 0 < call - ground < 1500
    assert src.count("fin_pulses.step(") == 1
    # each flight starts the pulses over: at launch, and where the servos start over on the pad
    assert src.count("flight_stabilization_tilt_inhibited = false; fin_pulses.reset();") == 2


def test_the_settings_are_loaded_checked_and_saved_under_the_same_keys():
    src = code(os.path.join(FC, "main.cpp"))
    frame = block(src, "else if (out_pending_command == FLIGHT_STABILIZATION_CONFIG_PENDING)")
    for key, var, dflt, ok, field in (
        ("gfs", "pn_rate_tilt.gain_fall_speed_mps", "PN_GAIN_FALL_SPEED_MPS", "gainFallSpeedOk", "gain_fall_speed_mps"),
        ("grd", "pn_rate_tilt.rate_deg_per_rps", "PN_RATE_DAMP_DEG_PER_RPS", "rateDampOk", "rate_damp_deg_per_rps"),
        ("gbt", "pn_rate_tilt.boost_tilt_deg_per_rad", "PN_BOOST_TILT_DEG_PER_RAD", "boostTiltOk", "boost_tilt_deg_per_rad"),
        ("gpl", "pn_fin_pulse_deg", "PN_FIN_PULSE_DEG", "finPulseOk", "fin_pulse_deg"),
    ):
        assert src.count('%s = nvsTuning(prefs, "%s", config::%s, roll_tuning::%s);' % (var, key, dflt, ok)) == 1, key
        assert frame.count('prefs.putFloat("%s", %s);' % (key, var)) == 1, key
        assert re.search(r'take\("[a-z ]+", rt\.%s, roll_tuning::%s, %s\);' % (field, ok, re.escape(var)), frame), key
        assert len(key) <= 15


def test_an_older_apps_frame_keeps_what_the_flight_computer_holds():
    frame = block(code(os.path.join(FC, "main.cpp")),
                  "else if (out_pending_command == FLIGHT_STABILIZATION_CONFIG_PENDING)")
    older = frame.index("if (rt.present == 0U) {")
    taken = frame.index("} else {", older)
    assert "take(" not in frame[:taken] and "pn_rate_tilt" not in frame[older:taken]


def test_the_500_hz_record_carries_the_gain_that_was_flown_and_the_pulse():
    src = code(os.path.join(FC, "main.cpp"))
    assert "fminf((flight_stabilization_active ? pn_last_accel_to_fin : pn_accel_to_fin) * 1000.0f, 65535.0f)" in src
    assert "if (pn_last_fin_pulse) id_flags |= FLIGHT_STABILIZATION_ID_FLAG_FIN_PULSE;" in src


def test_the_out_computer_reports_them_only_from_a_flight_computer_that_has_them():
    src = code(OC_CPP)
    for key in ("gfs", "grd", "gbt", "gpl"):
        assert src.count('\\"%s\\":' % key) == 1, key
    # the 8th slot, behind the roll byte's
    assert src.count("&has_flight_stabilization_tilt, nullptr, nullptr, &has_rate_tilt);") == 1
    sent = block(src, "if (has_rate_tilt) {")
    assert all('\\"%s\\":' % key in sent for key in ("gfs", "grd", "gbt", "gpl"))


def test_every_navigation_filter_answers_for_the_body_rate():
    # `ekf` is one of three types, by image: GpsInsEKF, the raw-GNSS filter's adapter, or both behind NavFilterAuto
    call = "void getRotRateEst(float (&r)[3]) const"
    assert call in code(os.path.join(IDF, "components", "TR_GpsInsEKF", "TR_GpsInsEKF.h"))
    assert call in code(os.path.join(FC, "raw_nav_adapter.h"))
    assert "TR_NAV_BOTH(getRotRateEst)" in code(os.path.join(FC, "raw_nav_auto.h"))
