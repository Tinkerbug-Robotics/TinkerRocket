"""#834 item 4: main.cpp's floor on the pad datum the GNSS main-deploy backstop measures from.

The rule (flight_computer/main/pad_datum_floor.h: 300 fixes, or 30 spanning 30 s from a receiver whose fix comes once
a second) is host-tested in tests_cpp/test_pad_datum_floor.cpp, against a model of main.cpp's 2-minute datum. main.cpp
is not host-built, so these tests read the source:
- the backstop's gnss_ok and the snapshot's ref_datum_converged both go through padDatumConverged(), on every image
  (no preprocessor branch around either), and nothing else compares the count with the floor;
- padDatumConverged() hands the rule the datum's count, its span (first fix to latest) and gnssFixOnceASecond(), with
  config.h's three numbers in the Floor's order;
- gnssFixOnceASecond() is the GNSS board, found or (one image) remembered, and it is the test the GPS voter's
  freshness and the ascent gate's fix gap use;
- the datum's latest-fix time is set on every fix it takes and cleared with its first-fix time;
- the backstop measures from its own height datum, ref_rx_alt_m: the receiver's fix heights over the same fixes as
  the datum, started over wherever the datum's sums are, kept across a reboot in the snapshot's byte;
- the 2-minute freeze and the restore's re-seed are what the host test models.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
MAIN_CPP = os.path.join(ROOT, "tinkerrocket-idf", "projects", "flight_computer", "main", "main.cpp")
CONFIG_H = os.path.join(ROOT, "tinkerrocket-idf", "projects", "flight_computer", "main", "config.h")


def read(path=MAIN_CPP):
    with open(path) as fh:
        return fh.read()


def code(text):
    """The source without // comments."""
    return "\n".join(line.split("//", 1)[0] for line in text.splitlines())


def flat(text):
    return re.sub(r"\s+", " ", text).strip()


def pp_stack(src, pos):
    """The preprocessor conditions open at pos."""
    stack = []
    for line in src[:pos].splitlines():
        t = line.strip()
        if re.match(r"#\s*if", t):
            stack.append(t)
        elif re.match(r"#\s*(else|elif)", t):
            stack[-1] = "!" + stack[-1].lstrip("!")
        elif re.match(r"#\s*endif", t):
            stack.pop()
    return stack


def receiver_branches(src, pos):
    return [c for c in pp_stack(src, pos)
            if re.search(r"TR_RAW_NAV_|TR_RAW_GNSS_|TR_GNSS_|RAW_IS_|RAW_ON|TR_BOARD_", c)]


def function_body(src, signature):
    i = src.index(signature)
    j = src.index("{", i)
    depth, k = 1, j + 1
    while depth:
        depth += {"{": 1, "}": -1}.get(src[k], 0)
        k += 1
    return src[j + 1:k - 1]


def test_the_backstop_takes_the_floor():
    src = code(read())
    step = src.index("MainDeployGate::step(main_deploy_state, g);")
    block = src[src.rindex("MainDeployGate::Inputs& g = main_deploy_in;", 0, step):step]
    m = re.search(r"g\.gnss_ok\s*=([^;]*);", block)
    assert m, "the backstop's gnss_ok"
    ok = flat(m.group(1))
    assert ok.startswith("have_gnss_si && have_ref_pos && padDatumConverged() &&"), ok
    assert "ref_pos_count" not in ok, "the count alone no longer decides"
    assert receiver_branches(src, src.index(m.group(0))) == []


def test_the_snapshot_records_the_same_verdict():
    src = code(read())
    body = function_body(src, "static void buildFlightSnapshot(")
    m = re.search(r"snap\.ref_datum_converged\s*=([^;]*);", body)
    assert m and flat(m.group(1)) == "pad_datum_floor::snapshotByte(padDatumConverged(), ref_rx_alt_m - ref_alt_m)", \
        m and m.group(1)
    assert receiver_branches(body, body.index(m.group(0))) == []


def test_nothing_else_compares_the_count_with_the_floor():
    src = code(read())
    assert not re.search(r"ref_pos_count\s*>=", src)
    assert not re.search(r"MAIN_DEPLOY_REF_MIN_FIXES\s*(<=|>|<)", src)
    # the floor is named in padDatumConverged, the restore's re-seed, and the raw datum's console line only
    uses = [m.start() for m in re.finditer(r"config::MAIN_DEPLOY_REF_MIN_FIXES\b", src)]
    assert len(uses) == 3, len(uses)


def test_the_rule_is_handed_the_count_the_span_and_the_receiver():
    src = code(read())
    body = flat(function_body(src, "static bool padDatumConverged()"))
    assert ("static constexpr pad_datum_floor::Floor kFloor = {config::MAIN_DEPLOY_REF_MIN_FIXES, "
            "config::MAIN_DEPLOY_REF_MIN_FIXES_1HZ, config::MAIN_DEPLOY_REF_MIN_SPAN_MS_1HZ};") in body, body
    assert ("return pad_datum_floor::converged( ref_pos_count, pad_datum_floor::spanMs(ref_pos_count, "
            "ref_pos_first_time_ms, ref_pos_last_time_ms), gnssFixOnceASecond(), kFloor);") in body, body
    assert receiver_branches(src, src.index("static bool padDatumConverged()")) == []


def test_once_a_second_is_the_gnss_board_and_one_test_everywhere():
    raw = read()
    src = code(raw)
    body = function_body(raw, "static bool gnssFixOnceASecond()")
    lines = [l.strip() for l in code(body).splitlines() if l.strip()]
    assert lines == ["return sensor_collector_hw.gnssType() == GNSS_TYPE_SDR", "#if TR_RAW_NAV_AUTO",
                     "|| RAW_IS_SDR", "#endif", ";"], lines
    # the voter's freshness and count and the ascent gate's gap read the same function
    assert re.search(r"const bool gnss_fix_once_a_second = gnssFixOnceASecond\(\);", src)
    assert len(re.findall(r"gnssType\(\) == GNSS_TYPE_SDR\s*\n\s*#if TR_RAW_NAV_AUTO", raw)) == 1
    assert re.search(r"kinematics\.setGpsApogeeFreshMs\(gnss_fix_once_a_second \? 1500u : 500u\);", src)
    assert re.search(r"if \(gnss_fix_once_a_second\) ga_cfg\.max_fix_gap_ms = 1500;", src)


def test_every_fix_the_datum_takes_moves_its_latest_time():
    src = code(read())
    incs = [m.start() for m in re.finditer(r"ref_pos_count\+\+;", src)]
    assert len(incs) == 1, "one place takes a fix"
    i = incs[0]
    assert re.match(r"ref_pos_count\+\+;\s*ref_pos_last_time_ms = now_ms;", src[i:]), src[i:i + 120]
    # and its first-fix time in the same block, on the first fix
    head = src[src.rindex("if (!ref_pos_frozen && gnss_gate3_init && ref_take)", 0, i):i]
    assert re.search(r"if \(ref_pos_count == 0\) \{\s*ref_pos_first_time_ms = now_ms;\s*\}", head)
    assert len(re.findall(r"^\s*ref_pos_last_time_ms\s*=", src, re.M)) == 2, "the take and the sim's reset"


def test_the_raw_filters_restart_starts_the_span_over():
    """The datum's restart onto the raw filter's own position zeroes the count, which is what restarts the span:
    the next fix re-sets the first-fix time (count 0), and spanMs is 0 below two fixes."""
    src = code(read())
    i = src.index("ref_from_nav = true;")
    block = src[i:src.index("}", i)]
    assert re.search(r"ref_lat_sum = ref_lon_sum = ref_alt_sum = 0\.0;\s*ref_rx_alt_sum = 0\.0;\s*ref_pos_count = 0;",
                     block), block


def test_the_sims_reset_clears_the_span_with_the_count():
    src = code(read())
    m = re.search(r"ref_lat_sum = ref_lon_sum = ref_alt_sum = 0\.0;\s*ref_rx_alt_sum = 0\.0;\s*ref_rx_alt_m = 0\.0;\s*"
                  r"ref_pos_count = 0;\s*ref_pos_first_time_ms = 0;\s*ref_pos_last_time_ms = 0;\s*ref_from_nav = false;",
                  src)
    assert m, "resetFlightStateForSim"


def test_what_the_host_test_models():
    src = code(read())
    assert re.search(r"static constexpr uint32_t REF_POS_MAX_AGE_MS = 120000;", src)
    assert re.search(r"if \(\(now_ms - ref_pos_first_time_ms\) >= REF_POS_MAX_AGE_MS\) \{\s*ref_pos_frozen = true;", src)
    assert re.search(r"ref_pos_count = pad_datum_floor::snapshotConverged\(snap\.ref_datum_converged\)\s*"
                     r"\?\s*config::MAIN_DEPLOY_REF_MIN_FIXES : 0;", src)
    cfg = code(read(CONFIG_H))
    assert re.search(r"MAIN_DEPLOY_REF_MIN_FIXES\s*=\s*300;", cfg)
    assert re.search(r"MAIN_DEPLOY_REF_MIN_FIXES_1HZ\s*=\s*30;", cfg)
    assert re.search(r"MAIN_DEPLOY_REF_MIN_SPAN_MS_1HZ\s*=\s*30000;", cfg)
    assert "#include \"pad_datum_floor.h\"" in src


def test_the_backstop_measures_from_the_receivers_own_height():
    src = code(read())
    step = src.index("MainDeployGate::step(main_deploy_state, g);")
    block = src[src.rindex("MainDeployGate::Inputs& g = main_deploy_in;", 0, step):step]
    assert re.search(r"g\.gnss_agl_m = \(float\)\(gnss_latest_si\.alt - ref_rx_alt_m\) \+", block)
    assert "ref_alt_m" not in block.replace("ref_rx_alt_m", ""), "no other datum in the backstop's inputs"
    assert receiver_branches(src, src.index("g.gnss_agl_m =")) == []


def test_its_datum_is_the_receivers_heights_over_the_same_fixes():
    src = code(read())
    i = src.index("ref_pos_count++;")
    take = src[src.rindex("if (!ref_pos_frozen && gnss_gate3_init && ref_take)", 0, i):src.index("ref_pos_frozen = true;", i)]
    # the receiver's own height (the record the backstop subtracts from: ekf_gnss is gnss_latest_si's, EkfGnssFeed.h),
    # added with the datum's sums, whoever's position those take
    assert re.search(r"ref_alt_sum \+= ref_add\[2\];\s*ref_rx_alt_sum \+= ekf_gnss\.alt_m;", take), take
    assert re.search(r"ref_alt_m\s*= ref_alt_sum / ref_pos_count;\s*ref_rx_alt_m = ref_rx_alt_sum / ref_pos_count;", take)
    # before the raw filter leads, the datum's height is that same receiver height
    assert re.search(r"double ref_add\[3\] = \{ekf_gnss\.lat_rad, ekf_gnss\.lon_rad, ekf_gnss\.alt_m\};", take)
    assert receiver_branches(src, src.index("ref_rx_alt_sum += ekf_gnss.alt_m;")) == []


def test_it_starts_over_wherever_the_datum_does():
    src = code(read())
    zeroings = [m.start() for m in re.finditer(r"ref_lat_sum = ref_lon_sum = ref_alt_sum = 0\.0;", src)]
    assert len(zeroings) == 2, "the raw filter's restart and the sim's reset"
    for z in zeroings:
        assert re.match(r"ref_lat_sum = ref_lon_sum = ref_alt_sum = 0\.0;\s*ref_rx_alt_sum = 0\.0;", src[z:]), src[z:z + 80]
    assert len(re.findall(r"^\s*ref_rx_alt_sum\s*(\+)?=", src, re.M)) == 3, "the take and the two zeroings"
    # its mean is set by the take, the sim's reset and the restore, nowhere else
    assert len(re.findall(r"^\s*ref_rx_alt_m\s*=", src, re.M)) == 3


def test_a_reboot_keeps_it():
    src = code(read())
    i = src.index("ref_alt_m   = snap.ref_alt_m;")
    assert re.match(r"ref_alt_m   = snap\.ref_alt_m;\s*ref_rx_alt_m = snap\.ref_alt_m \+ "
                    r"pad_datum_floor::snapshotSplitM\(snap\.ref_datum_converged\);", src[i:]), src[i:i + 160]


def test_every_zeroing_of_the_count_zeroes_the_receivers_sum():
    """A restart that zeroed ref_pos_count but not ref_rx_alt_sum would leave the old fixes' heights in the
    receiver's datum, divided by the new count: with 121 old fixes at -23 m and 30 new, ~93 m low."""
    src = code(read())
    zeroes = [m.start() for m in re.finditer(r"^\s*ref_pos_count\s*=\s*0\s*;", src, re.M)]
    assert len(zeroes) == 2, "the raw filter's restart and the sim's reset"
    for z in zeroes:
        before = src[src.rfind(";", 0, src.rfind(";", 0, src.rfind(";", 0, z))):z]   # the three statements before
        assert "ref_rx_alt_sum = 0.0;" in before, src[z - 200:z + 30]
    # no other assignment to the count than those, the take's ++ and the restore's re-seed
    others = [m.group(0) for m in re.finditer(r"^\s*ref_pos_count\s*=[^=][^;]*;", src, re.M)]
    assert len(others) == 3, others   # the two zeroings and the restore's re-seed (the take is ++)


def test_the_ascent_gate_takes_the_receivers_own_height_too():
    src = code(read())
    assert re.search(r"ga\.gnss_agl_m\s*= \(float\)\(gnss_latest_si\.alt - ref_rx_alt_m\);", src)
    # it compares the filter's own height only where there is no raw-GNSS filter
    assert re.search(r"#if TR_RAW_NAV_AUTO\s*ga\.ekf_valid\s*= !RAW_ON && ekf_healthy;\s*#elif TR_RAW_NAV_P4\s*"
                     r"ga\.ekf_valid\s*= false;\s*#else\s*ga\.ekf_valid\s*= ekf_healthy;\s*#endif", src)


def test_the_ascent_gate_takes_the_imus_own_height_after_the_filters():
    # #1707: InertialVertical's height above the pad, the same zero as the
    # barometer's, on every image (the gate takes it after the filter's)
    src = code(read())
    assert re.search(r"ga\.ekf_agl_m\s*= imu_pos\[2\];\s*ga\.imu_valid\s*= inertial_vert\.healthy\(\);\s*"
                     r"ga\.imu_agl_m\s*= inertial_vert\.heightM\(\);", src)
    assert len(re.findall(r"ga\.imu_valid\s*=", src)) == 1, "one wiring, under no build switch"


def test_the_offline_replay_mirrors_it():
    votes = code(read(os.path.join(ROOT, "tools", "raw_replay", "flight_votes.h")))
    assert re.search(r"ref_sum_ = 0\.0;\s*ref_rx_sum_ = 0\.0;\s*ref_n_ = 0;", votes)
    assert re.search(r"ref_sum_ \+= ref_from_nav_ \? pos_alt_ : fix_\.alt_m;\s*ref_rx_sum_ \+= fix_\.alt_m;\s*ref_n_\+\+;"
                     r"\s*ref_alt_ = ref_sum_ / ref_n_;\s*ref_rx_alt_ = ref_rx_sum_ / ref_n_;", votes)
    assert re.search(r"ga\.gnss_agl_m = static_cast<float>\(fix_\.alt_m - ref_rx_alt_\);", votes)
