"""The raw-GNSS filter's height above the pad gets a height datum of its own when its ionosphere changes on the pad.

Where the raw filter navigates, the pad datum is its own position, averaged for 2 minutes and then frozen until launch,
and nothing moved it when the filter's ionosphere changed (its source: none, the broadcast set, the pad survey's
corrections; or its model chosen anew): the filter's height above the pad carried the change. The rule and the height
datum are pad_datum_iono_policy.h's (host-tested in tests_cpp/test_pad_datum_iono_policy.cpp). These tests check that
main.cpp runs the rule each fix on the pad with the source and the choice count from the filter's pad status, starts the
height datum only once the pad datum is the filter's own, measures imu_pos's up alone from it, and leaves the pad datum,
its count and every height taken from the receiver's own fix (the GNSS backstop's, the GNSS ascent gate's) as they
were, and turns the height datum off wherever the filter is seeded at the pad datum's height.
main.cpp is not host-built, so they read the source.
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


def block_after(src, head):
    i = src.index(head)
    j = src.index("{", i + len(head) - 1)
    depth, k = 0, j
    while True:
        depth += (src[k] == "{") - (src[k] == "}")
        k += 1
        if depth == 0:
            return src[j:k]


STEP = ("const bool on_pad = rocket_state != INFLIGHT && rocket_state != LANDED; PadDatumIono::Iono iono; "
        "const PadDatumIono::Restart again = (on_pad && rawIono(iono)) ? PadDatumIono::step(datum_iono, iono, now_ms) "
        ": PadDatumIono::Restart::None; if (again != PadDatumIono::Restart::None && ref_from_nav) { "
        "PadDatumIono::restart(nav_height); double lla_now[3]; ekf.getPosEst(lla_now); ESP_LOGI(")
TAKE = ("if (on_pad && ref_from_nav && gnss_gate3_init && ref_take) { double nav_lla[3]; float nav_vel[3]; "
        "ekf.getPosEst(nav_lla); ekf.getVelEst(nav_vel); const float nav_speed = sqrtf(nav_vel[0] * nav_vel[0] + "
        "nav_vel[1] * nav_vel[1] + nav_vel[2] * nav_vel[2]); if (nav_speed < config::GNSS_MAX_VEL_INIT_MPS) "
        "PadDatumIono::take(nav_height, nav_lla[2], now_ms); }")
UP = ("#if TR_RAW_GNSS_PRIMARY double dalt = pos_lla[2] - PadDatumIono::upDatum(nav_height, ref_alt_m); "
      "#else double dalt = pos_lla[2] - ref_alt_m; #endif")


def test_the_rule_and_the_height_datum_where_the_raw_filter_navigates():
    src = code()
    assert '#include "pad_datum_iono_policy.h"' in src
    assert ("#if TR_RAW_GNSS_PRIMARY static PadDatumIono::State datum_iono; "
            "static PadDatumIono::NavHeight nav_height; #endif") in src


def test_the_ionosphere_is_the_filters_pad_status():
    src = code()
    assert "#if TR_RAW_GNSS_PRIMARY static bool rawIono(PadDatumIono::Iono& out) {" in src
    assert block_after(src, "static bool rawIono(PadDatumIono::Iono& out) {") == (
        "{ gnss_raw::ShadowPadStatus ps; uint32_t seq = 0; "
        "if (raw_shadow == nullptr || !raw_shadow_link.pad.read(ps, seq)) return false; "
        "out.source = ps.iono_source; out.changes = ps.iono_changes; return true; }")


def test_the_rule_runs_on_the_pad_and_acts_once_the_datum_is_the_filters_own():
    src = code()
    assert src.count(STEP) == 1 and src.count(TAKE) == 1
    assert src.count("PadDatumIono::step(") == 1
    assert src.count("PadDatumIono::restart(") == 1 and src.count("PadDatumIono::take(") == 1
    take = src.index("const bool ref_take = (!ref_from_nav || ref_nav_now) && !degraded_flying;")
    step, add = src.index(STEP), src.index(TAKE)
    other = src.index("#else const bool ref_take = !degraded_flying; #endif")
    assert take < step < add < other, "after the pad datum's take condition, in the raw filter's branch"


def test_only_imu_pos_up_reads_the_height_datum():
    src = code()
    assert src.count(UP) == 1
    assert src.count("PadDatumIono::upDatum(") == 1
    # east and north from the pad datum, as before
    assert "imu_pos[0] = (float)(dlon * (R_EARTH + ref_alt_m) * cos_lat);" in src
    assert "imu_pos[1] = (float)(dlat * (R_EARTH + ref_alt_m));" in src


def test_the_receivers_heights_keep_the_pad_datum():
    """The GNSS backstop's AGL and the ascent gate's: the receiver's fix does not move with the raw filter's ionosphere.

    Both measure from the receiver's own pad height (ref_rx_alt_m, pad_datum_floor.h; its floor and wiring are in
    tests/unit/test_pad_datum_floor_wiring.py), never from the filter's height datum."""
    src = code()
    assert "ga.gnss_agl_m = (float)(gnss_latest_si.alt - ref_rx_alt_m);" in src
    assert "g.gnss_agl_m = (float)(gnss_latest_si.alt - ref_rx_alt_m) +" in src
    assert "padDatumConverged() &&" in src
    assert "nav_height" not in block_after(src, "static bool padDatumConverged() {")


def test_the_pad_datum_is_as_it_was():
    """Nothing new zeroes, unfreezes or re-divides it; its count is the backstop's, as before."""
    src = code()
    assert src.count("ref_lat_sum = ref_lon_sum = ref_alt_sum = 0.0;") == 2, "the switch and a sim's reset"
    assert len(re.findall(r"(?<!static bool )ref_pos_frozen = false;", src)) == 1, "a sim's reset"
    assert len(re.findall(r"(?<!static uint32_t )ref_pos_count = 0;", src)) == 2, "the switch and a sim's reset"
    add = block_after(src, "if (!ref_pos_frozen && gnss_gate3_init && ref_take) {")
    assert ("ref_pos_count++; ref_pos_last_time_ms = now_ms; ref_lat_rad = ref_lat_sum / ref_pos_count; "
            "ref_lon_rad = ref_lon_sum / ref_pos_count; ref_alt_m = ref_alt_sum / ref_pos_count; "
            "ref_rx_alt_m = ref_rx_alt_sum / ref_pos_count;") in add
    assert "PadDatumIono" not in add


def test_the_height_datum_turns_off_wherever_the_pad_datum_starts_over():
    src = code()
    switch = block_after(src, "if (ref_nav_now && !ref_from_nav && !ref_pos_frozen && gnss_gate3_init) {")
    assert switch.startswith("{ ref_from_nav = true; ref_lat_sum = ref_lon_sum = ref_alt_sum = 0.0; ref_rx_alt_sum = 0.0; "
                             "ref_pos_count = 0; PadDatumIono::clear(nav_height);"), switch[:200]
    assert "PadDatumIono::reset(" not in switch, "the rule keeps watching through the switch"
    reset = block_after(src, "static void resetFlightStateForSim(const char* edge) {")
    assert ("ref_from_nav = false; #if TR_RAW_GNSS_PRIMARY PadDatumIono::reset(datum_iono); "
            "PadDatumIono::clear(nav_height); #endif") in reset
    assert src.count("PadDatumIono::reset(") == 1 and src.count("PadDatumIono::clear(") == 3


def test_a_degraded_start_seeded_at_the_pad_datum_turns_the_height_datum_off():
    """Seeded at the barometer plus the pad datum, the filter's height above the pad is the pad datum's again."""
    src = code()
    seed = ("init_gnss.alt_m = (double)pressure_altitude_m + ref_alt_m; init_gnss.vel_n_mps = 0.0f; "
            "init_gnss.vel_e_mps = 0.0f; init_gnss.vel_d_mps = 0.0f; "
            "#if TR_RAW_GNSS_PRIMARY PadDatumIono::clear(nav_height); #endif")
    assert src.count(seed) == 1
