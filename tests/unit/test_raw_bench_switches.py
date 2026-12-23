"""The V9 mosaic image's bench switches for more GNSS data (the bench integration, exp/v9-moredata-bench), where they
meet in one firmware and one harness: the cheaper epoch build, the epoch's shared geometry, the Dopplers in pairs and
the satellite cap's governor. Each was merged from its own branch into lists and blocks the others also touch: the
flight computer's CMakeLists (the mosaic-only refusal and the compile definitions), main.cpp's startRawShadow (one
#ifdef block a switch, each setting its own profile field), and tools/raw_replay (its option, its compile definition,
its command-line flag setting the same profile field, its block in the events JSON). A union that dropped a side, or
a block that swallowed its neighbour, builds and runs with that switch silently off; these tests read the sources
and check that each switch keeps its own path end to end, and that none sets another's field."""
import os
import re

import pytest

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
FC_CMAKE = os.path.join(ROOT, "tinkerrocket-idf", "projects", "flight_computer", "CMakeLists.txt")
MAIN_CPP = os.path.join(ROOT, "tinkerrocket-idf", "projects", "flight_computer", "main", "main.cpp")
RR_CMAKE = os.path.join(ROOT, "tools", "raw_replay", "CMakeLists.txt")
RR_CPP = os.path.join(ROOT, "tools", "raw_replay", "raw_replay.cpp")

# define: (the profile fields its block sets, the harness's flag, the harness's build option, the events JSON key)
SWITCHES = {
    "TR_BENCH_RAW_BUILD_LITE": (("build_lite",), "--build-lite", "RAW_REPLAY_BUILD_LITE", '\\"build_lite\\"'),
    "TR_BENCH_RAW_SHARE_LOS": (("share_los", "rr_float"), "--share-los", "RAW_REPLAY_SHARELOS", '\\"share_los\\"'),
    "TR_BENCH_RAW_DOP_AVG": (("rr_pair_avg",), "--rr-pair-avg", "RAW_REPLAY_DOPAVG", '\\"pairs\\"'),
    "TR_BENCH_RAW_CAP_MAX": (("sat_cap_max",), "--cap-max", "RAW_REPLAY_CAPGOV", '\\"cap_gov\\"'),
    "TR_BENCH_RAW_SLICE_US": (("epoch_slice_us",), "--slice-us", "RAW_REPLAY_CAPGOV", None),
}
# defines that set no profile field of their own (TR_BENCH_RAW_CAP_PAD: the PRELAUNCH hold, main.cpp's ticks)
OTHER = ("TR_BENCH_RAW_CAP_PAD",)


def read(path):
    with open(path) as fh:
        return fh.read()


def code_only(text):
    """text without its // comments, its trailing blanks and its empty lines."""
    text = re.sub(r"[ \t]*//[^\n]*", "", text)
    return re.sub(r"\n\s*\n+", "\n", re.sub(r"[ \t]+\n", "\n", text))


def foreach_lists(cmake):
    """The flight computer's two foreach lists of bench defines: the mosaic-only refusal's and the definitions'."""
    out = []
    for m in re.finditer(r"foreach\(_v ([^)]*)\)\s*\n(.*?)endforeach\(\)", cmake, re.S):
        names = set(m.group(1).split())
        body = m.group(2)
        if "TR_BENCH_RAW_FUSE_MS" in names:
            out.append((names, body))
    return out


def ifdef_block(src, define, start=0):
    """The text between '#ifdef define' and its own '#endif' (nested #if counted), from start."""
    i = src.index("#ifdef " + define + "\n", start)
    depth = 0
    pos = i
    for line in src[i:].splitlines(keepends=True):
        s = line.strip()
        if s.startswith("#if"):
            depth += 1
        elif s.startswith("#endif"):
            depth -= 1
            if depth == 0:
                return src[i:pos + len(line)]
        pos += len(line)
    raise AssertionError("no #endif for " + define)


def if_block(src, cond):
    """The '#if cond' branch (to its #else or #endif) of the harness's profile settings."""
    i = src.index("#if " + cond + "\n    if (a.")
    depth = 0
    pos = i
    for line in src[i:].splitlines(keepends=True):
        s = line.strip()
        if s.startswith("#if"):
            depth += 1
        elif s.startswith("#endif") or (s.startswith("#else") and depth == 1):
            if depth == 1:
                return src[i:pos]
            if s.startswith("#endif"):
                depth -= 1
        pos += len(line)
    raise AssertionError("no end for #if " + cond)


def test_each_define_is_refused_off_the_mosaic_image_and_passed_on_it():
    lists = foreach_lists(read(FC_CMAKE))
    assert len(lists) == 2
    refuse = [n for n, body in lists if "FATAL_ERROR" in body]
    define = [n for n, body in lists if "add_compile_definitions" in body]
    assert len(refuse) == 1 and len(define) == 1
    for d in list(SWITCHES) + list(OTHER):
        assert d in refuse[0], d + " is not refused outside the mosaic-only image"
        assert d in define[0], d + " is not passed to the compiler"


def test_each_define_sets_only_its_own_profile_fields_in_startRawShadow():
    main = read(MAIN_CPP)
    start = main.index("static void startRawShadow()")
    end = main.index("gnss_raw::applyReceiverProfile(rx, cfg);", start)
    body = main[start:end]
    all_fields = {f for fields, *_ in SWITCHES.values() for f in fields}
    for d, (fields, *_rest) in SWITCHES.items():
        blk = ifdef_block(body, d)
        for f in fields:
            assert re.search(r"\brx\." + f + r"\s*=", blk), d + " does not set rx." + f
        for other in all_fields - set(fields):
            assert not re.search(r"\brx\." + other + r"\s*=", blk), d + " sets another switch's rx." + other
        # its own block: no other bench define opens inside it
        for o in SWITCHES:
            if o != d:
                assert "#ifdef " + o not in blk, o + " opens inside " + d + "'s block"
    # the pairs' driver is set up after every bench override, from what they left
    assert body.index("rawPairsStart(rx)") > max(body.index("#ifdef " + d) for d in SWITCHES)


@pytest.mark.parametrize("define", sorted(SWITCHES))
def test_the_harness_flag_sets_the_same_profile_field_in_its_own_build_option(define):
    fields, flag, option, key = SWITCHES[define]
    rr = read(RR_CPP)
    cm = read(RR_CMAKE)
    # the option and its compile definition
    assert re.search(r"option\(" + option + r"\b", cm), option
    assert re.search(option + r"=\$<BOOL:\$\{" + option + r"\}>", cm), option + " is not defined for the target"
    # the flag is parsed
    assert 'k == "' + flag + '"' in rr, flag
    # in its option's block, the flag's profile fields, named for the firmware's define
    blk = if_block(rr, option)
    for f in fields:
        assert re.search(r"\brx\." + f + r"\s*=", blk), flag + " does not set rx." + f + " under " + option
    assert "// " + define in blk, option + "'s block does not name " + define
    # the events JSON says what the run had
    if key is not None:
        assert key in rr, "the events JSON has no " + key


def test_no_harness_block_sets_another_switchs_field():
    rr = read(RR_CPP)
    all_fields = {f for fields, *_ in SWITCHES.values() for f in fields}
    for define, (fields, flag, option, key) in SWITCHES.items():
        blk = if_block(rr, option)
        mine = {f for d, (fs, _, o, _) in SWITCHES.items() if o == option for f in fs}
        for other in all_fields - mine:
            assert not re.search(r"\brx\." + other + r"\s*=", blk), option + " sets rx." + other


# the stage's limits, whose harness flags need no build option: define: (profile field, flag)
LIMITS = {
    "TR_BENCH_RAW_FUSE_MS": ("fuse_epoch_period_s", "--fuse-ms"),
    "TR_BENCH_RAW_SAT_CAP": ("sat_cap", "--sat-cap"),
    "TR_BENCH_RAW_ROW_CAP": ("row_cap", "--row-cap"),
}


@pytest.mark.parametrize("define", sorted(LIMITS))
def test_each_limit_keeps_its_own_path(define):
    field, flag = LIMITS[define]
    for names, _body in foreach_lists(read(FC_CMAKE)):
        assert define in names
    main = read(MAIN_CPP)
    start = main.index("static void startRawShadow()")
    body = main[start:main.index("gnss_raw::applyReceiverProfile(rx, cfg);", start)]
    blk = ifdef_block(body, define)
    assert re.search(r"\brx\." + field + r"\s*=", blk)
    for other, (f, _flag) in LIMITS.items():
        if other != define:
            assert not re.search(r"\brx\." + f + r"\s*=", blk), define + " sets another's rx." + f
    rr = read(RR_CPP)
    assert 'k == "' + flag + '"' in rr
    assert re.search(r"\brx\." + field + r"\s*=[^;]*;\s*// " + define, rr)


def test_the_beetle_v3_takes_the_switches_and_its_own_profile():
    """The Beetle V3 is the PX1105R image by -DTR_BOARD_M2=1 alone: its CMake selects the receiver before the bench
    switches ask which image this is, and startRawShadow and the harness give it its own flight profile."""
    cm = read(FC_CMAKE)
    pick = cm.index("set(TR_GNSS_PX1105R ON)")
    assert cm.count("set(TR_GNSS_PX1105R ON)") == 1
    assert cm.rindex("if(TR_BOARD_M2)", 0, pick) > 0
    assert pick < cm.index("foreach(_v TR_BENCH_RAW_FUSE_MS")
    main = read(MAIN_CPP)
    start = main.index("static void startRawShadow()")
    body = main[start:main.index("gnss_raw::applyReceiverProfile(rx, cfg);", start)]
    beetle = body.index("applyBeetlePx100FlightProfile(rx)")
    # the Beetle's profile on the Beetle, the PX1105R image's on every other board that takes this path
    assert ("#if defined(TR_BOARD_M2) && TR_BOARD_M2\n    gnss_raw::applyBeetlePx100FlightProfile(rx);\n#else\n"
            "    gnss_raw::applyPx1105rFlightProfile(rx);\n#endif\n") in code_only(body)
    assert beetle < body.index("#ifdef TR_BENCH_RAW_FUSE_MS")
    assert "applyBeetlePx100FlightProfile(rx)" in read(RR_CPP)


def test_the_l5_bands_two_rules_are_set_where_they_should_be_and_reach_the_driver():
    """l5_slip_hold and rr_pair_l1_decides: applyPx1105rFlightProfile alone turns the first on (the V9's, the V10's and,
    through it, the Beetle's), applyBeetlePx100FlightProfile alone the second, every other image is as without them, and
    each goes the whole way to where it acts, or a board would fly without it unsaid. None of main.cpp, the collector or
    the driver is in a host build, so this reads them."""
    comp = os.path.join(ROOT, "tinkerrocket-idf", "components")
    fc_main = os.path.dirname(MAIN_CPP)
    src = {}
    for top in (comp, fc_main, os.path.dirname(RR_CPP)):
        for d, _dirs, files in os.walk(top):
            for f in files:
                if f.endswith((".h", ".cpp", ".inc")):
                    p = os.path.join(d, f)
                    with open(p, encoding="utf-8", errors="replace") as fh:
                        text = fh.read()
                    if re.search(r"l5_slip_hold|l1_decides|L5SlipHold|hold_l5_slips", text):
                        src[os.path.basename(p)] = code_only(text)

    # every place a setting is given a value, whatever the value
    def sets(name):
        return {f: [m.strip() for m in re.findall(r"\b" + name + r"\s*(?:=(?!=)|\{)\s*([^;}]*)", c)]
                for f, c in src.items() if re.search(r"\b" + name + r"\s*(?:=(?!=)|\{)", c)}

    assert sets("rr_pair_l1_decides") == {"ReceiverProfile.h": ["false"], "ReceiverProfileApply.h": ["true"]}
    assert sets("l5_slip_hold") == {"ReceiverProfile.h": ["false"], "ReceiverProfileApply.h": ["true"],
                                    "TR_GNSSReceiverPX1105R_Serial.h": ["false"],
                                    "skytraq_feed.h": ["false"], "raw_replay.cpp": ["rx.l5_slip_hold"]}
    assert sets("l1_decides") == {"MosaicRawEpoch.h": ["false"], "main.cpp": ["rx.rr_pair_l1_decides"],
                                  "raw_replay.cpp": ["rx.rr_pair_l1_decides"]}
    def body_of(fn):
        s = src["ReceiverProfileApply.h"]
        s = s[s.index("inline void " + fn + "("):]
        return s[:s.index("\n}\n")]

    assert "p.l5_slip_hold = true;" in body_of("applyPx1105rFlightProfile")
    beetle = body_of("applyBeetlePx100FlightProfile")
    assert "applyPx1105rFlightProfile(p);" in beetle and "p.rr_pair_l1_decides = true;" in beetle

    # the pairs: set before the driver takes them
    main = src["main.cpp"]
    pairs = main[main.index("rawPairsStart(const gnss_raw::GnssReceiverProfile& rx)"):]
    assert pairs.index("pc.l1_decides = rx.rr_pair_l1_decides;") < pairs.index("setGNSSRawDopplerPairing(pc)")
    # the slip hold: startRawShadow, in every image with the PX1105R's filter, before the filter's task...
    call = ("#if TR_RAW_NAV_PX1105R\n    RAW_NAV_WHEN(RAW_IS_PX)\n"
            "    sensor_collector.setGNSSL5SlipHold(rx.l5_slip_hold);\n#endif\n")
    start = main[main.index("static void startRawShadow()"):]
    assert start.index(call) < start.index("xTaskCreatePinnedToCore(rawShadowTask")
    assert main.count("setGNSSL5SlipHold(") == 1
    # ...the collectors and the one image's driver...
    assert src["TR_Sensor_Collector.cpp"].count(
        "void SensorCollector::setGNSSL5SlipHold(bool on)\n{\n    gnss_receiver.setL5SlipHold(on);\n}\n") == 2
    assert src["TR_Sensor_Collector.cpp"].count("setGNSSL5SlipHold(") == 2
    assert src["TR_Sensor_Collector_Sim.h"].count(
        "void setGNSSL5SlipHold(bool on) { real_.setGNSSL5SlipHold(on); }") == 2
    assert ("void TR_GNSSAuto::setL5SlipHold(bool on)\n{\n    if (px_ != nullptr) px().setL5SlipHold(on);\n}\n"
            in src["gnss_auto_driver.cpp"])
    # ...to the driver's own epochs
    drv = src["TR_GNSSReceiverPX1105R_Serial.cpp"]
    assert ("void TR_GNSSReceiverPX1105RSerial::setL5SlipHold(bool on)\n{\n    if (raw_ == nullptr) return;\n"
            "    raw_->l5_slip_hold.store(on, std::memory_order_relaxed);\n}\n") in drv
    assert drv.count("l5_slip_hold") == 2
    assert re.search(r"rawEpochFromE5\(r\.e5, r\.lock, e\.epoch, TR_RAW_GLONASS != 0, TR_RAW_L5 != 0,\s*"
                     r"r\.l5_slip_hold\.load\(std::memory_order_relaxed\)\);", drv)
    assert "cfg_.glonass, cfg_.l5, cfg_.l5_slip_hold);" in src["skytraq_feed.h"]


def test_the_beetle_v3_refuses_the_placement_switch():
    """Its image has the filter in internal RAM whatever TR_RAW_GNSS_IRAM says (main/CMakeLists.txt), so its CMake
    refuses the switch rather than build an image that ignores it."""
    cm = read(FC_CMAKE)
    blk = cm[cm.index("\nif(DEFINED TR_RAW_GNSS_IRAM)"):]
    blk = blk[:blk.index("add_compile_definitions(TR_RAW_GNSS_IRAM")]
    assert re.search(r"if\(TR_BOARD_M2\)\s*message\(FATAL_ERROR", blk)


def test_the_two_caps_are_settled_before_the_profile_is_applied():
    """A row budget needs a satellite cap and is never under it: startRawShadow and the harness settle both the same
    way, so the console and the events JSON name the rows that are built."""
    main = read(MAIN_CPP)
    start = main.index("static void startRawShadow()")
    body = main[start:main.index("gnss_raw::applyReceiverProfile(rx, cfg);", start)]
    for text in (body, read(RR_CPP)):
        text = re.sub(r"//[^\n]*", "", text)
        assert re.search(r"rx\.row_cap > 0 && rx\.sat_cap <= 0\)[^}]*?rx\.row_cap = 0;", text)
        assert re.search(r"rx\.row_cap > 0 && rx\.row_cap < rx\.sat_cap\)[^}]*?rx\.row_cap = rx\.sat_cap;", text)
        # after both are set
        settle = text.index("rx.row_cap > 0 && rx.sat_cap <= 0")
        for field in ("sat_cap", "row_cap"):
            sets = [m.start() for m in re.finditer(r"rx\." + field + r" = (?:TR_BENCH_RAW_\w+|a\.\w+);", text)]
            assert len(sets) == 1 and sets[0] < settle, field
    # wherever either is given, and before the governor's block reads them
    settle = body.index("rx.row_cap > 0 && rx.sat_cap <= 0")
    guard = body[body.rindex("\n#if", 0, settle) + 1:]
    assert guard.startswith("#if defined(TR_BENCH_RAW_ROW_CAP) || defined(TR_BENCH_RAW_SAT_CAP)\n")
    assert settle < body.index("#ifdef TR_BENCH_RAW_CAP_MAX")
