"""#1775: the pyro channel config is checked before either computer applies or saves it.

The check (TR_RocketComputerTypes/PyroConfigGate.h) is host-tested in tests_cpp/test_pyro_config_gate.cpp, with
the FC's own deploy gate showing what the refused altitudes would do. The FC and OC main.cpp are not host-built,
and the apps' copies of the rule live in Swift and Kotlin, so these tests read the source:
- the FC's PYRO_CONFIG_PENDING handler checks the frame before it adopts or saves it, and a refusal keeps the
  config held and re-sends the report; that handler and the boot load are the only writes of pyro_config;
- the FC's boot load checks the stored record and holds it as stored, and the pad health bit is the shared
  pyroChannelHealth (BAD for an enabled channel that fails, whatever its continuity);
- the OC's command 34 checks the frame before its cache, its NVS and the FC see it, and a refusal re-sends the
  readback; its boot load checks the stored record;
- the apps' bounds equal the firmware's, a pyro channel's page saves neither an unparseable field nor a trigger the
  rocket would refuse (owner, 2026-12-28: nothing before Save), no screen of either app sends a pyro config (they edit
  the rocket's settings, and the settings sync sends them), and the sync holds back one the rocket would refuse and
  says so.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
IDF = os.path.join(ROOT, "tinkerrocket-idf")
GATE = os.path.join(IDF, "components", "TR_RocketComputerTypes", "PyroConfigGate.h")
TYPES_H = os.path.join(IDF, "components", "TR_RocketComputerTypes", "RocketComputerTypes.h")
FC_MAIN = os.path.join(IDF, "projects", "flight_computer", "main", "main.cpp")
OC_MAIN = os.path.join(IDF, "projects", "out_computer", "main", "main.cpp")
IOS = os.path.join(ROOT, "TinkerRocketApp", "TinkerRocketApp")
IOS_RULE = os.path.join(IOS, "Models", "PyroTriggerRule.swift")
IOS_BLE = os.path.join(IOS, "Models", "BLEDevice.swift")
IOS_DRAFT = os.path.join(IOS, "Models", "PyroChannelDraft.swift")
IOS_PAGE = os.path.join(IOS, "Views", "PyroChannelView.swift")
IOS_SYNCER = os.path.join(IOS, "Models", "ActiveRocketSyncer.swift")
IOS_LIMITS = os.path.join(IOS, "Models", "SettingsLimits.swift")
KT = os.path.join(ROOT, "TinkerRocketAndroid")
KT_RULE = os.path.join(KT, "core", "protocol", "src", "main", "kotlin", "com", "tinkerbug", "tinkerrocket",
                       "protocol", "PyroTriggerRule.kt")
KT_SYNCER = os.path.join(KT, "core", "session", "src", "main", "kotlin", "com", "tinkerbug", "tinkerrocket",
                         "session", "ActiveRocketSyncer.kt")
KT_GROUPS = os.path.join(os.path.dirname(KT_SYNCER), "ConfigGroups.kt")
KT_LIMITS = os.path.join(os.path.dirname(KT_SYNCER), "SettingsLimits.kt")
KT_MAIN = [os.path.join(KT, "app", "src", "main"), os.path.join(KT, "core")]
KT_DRAFT = os.path.join(os.path.dirname(KT_SYNCER), "PyroChannelDraft.kt")
KT_PAGE = os.path.join(KT, "app", "src", "main", "kotlin", "com", "tinkerbug", "tinkerrocket", "app",
                       "PyroChannelScreen.kt")


def read(path):
    with open(path) as fh:
        return fh.read()


def code(text):
    """The source without // and /* */ comments, whitespace collapsed to one space, none just inside a parenthesis."""
    text = re.sub(r"/\*.*?\*/", " ", text, flags=re.S)
    text = "\n".join(line.split("//", 1)[0] for line in text.splitlines())
    text = re.sub(r"\s+", " ", text)
    return re.sub(r"\s+\)", ")", re.sub(r"\(\s+", "(", text))


def braced(src, at):
    """The braced block that opens at the first '{' at or after index `at`, braces included."""
    i = src.index("{", at)
    depth = 0
    for j in range(i, len(src)):
        if src[j] == "{":
            depth += 1
        elif src[j] == "}":
            depth -= 1
            if depth == 0:
                return src[i:j + 1]
    raise AssertionError("unbalanced braces")


def calls(roots, suffix, call):
    """The source files under `roots`, tests aside, that have `call` in their code, by name."""
    found = []
    for root in roots:
        for folder, dirs, names in os.walk(root):
            dirs[:] = [d for d in dirs if d not in ("test", "androidTest", "build")]
            found += [n for n in names if n.endswith(suffix) and call in code(read(os.path.join(folder, n)))]
    return sorted(found)


def between(src, start, end):
    i = src.index(start)
    return src[i:src.index(end, i)]


def branches(block, condition):
    """The if-body for `condition` in `block`, and the else-body that follows it."""
    i = block.index(condition)
    then = braced(block, i)
    rest = block[block.index(then, i) + len(then):]
    assert rest.lstrip().startswith("else"), condition
    return then, braced(rest, 0)


def c_float(src, name):
    m = re.search(r"inline constexpr float " + name + r"\s*=\s*([0-9.]+)f;", src)
    assert m, name
    return float(m.group(1))


FC = code(read(FC_MAIN))
OC = code(read(OC_MAIN))
GATE_SRC = read(GATE)
FC_HANDLER = between(FC, "else if (out_pending_command == PYRO_CONFIG_PENDING)",
                     "else if (out_pending_command == PYRO_CONT_TEST)")
OC_HANDLER = between(OC, "else if (ble_cmd == 34)", "else if (ble_cmd == 35)")


def test_the_fc_checks_a_frame_before_it_adopts_or_saves_it():
    assert "#include <PyroConfigGate.h>" in read(FC_MAIN)
    # The whole PyroConfigFrame: the 24-byte config and the ascent tilt lockouts, checked together.
    assert ("readConfigFrame(PYRO_CONFIG_MSG, sizeof(PyroConfigFrame), cfg_payload, sizeof(cfg_payload), cfg_len)"
            in FC_HANDLER)
    check = FC_HANDLER.index("const PyroConfigVerdict pyro_verdict = pyroConfigCheck(incoming_frame);")
    assert FC_HANDLER.index("memcpy(&incoming_frame, cfg_payload, sizeof(PyroConfigFrame));") < check
    refuse, accept = branches(FC_HANDLER, "if (pyro_verdict.rc != PYRO_CFG_OK)")
    # Refused: nothing adopted or saved, and the report re-sent so the tiles show what the FC holds.
    for forbidden in ("pyro_config", "pyro_ascent_config", "putBytes", "pyro_config_from_nvs"):
        assert forbidden not in refuse, forbidden
    assert "config_report_dirty = true;" in refuse
    assert "pyroConfigRcName(pyro_verdict.rc)" in refuse
    # Accepted: adopted from the checked copy, then saved: "cfg" stays the 24-byte record older firmware reads.
    adopt = accept.index("memcpy(&pyro_config, &incoming, sizeof(PyroConfigData));")
    adopt_asc = accept.index("memcpy(&pyro_ascent_config, &incoming_frame.ascent, sizeof(PyroAscentConfigData));")
    save = accept.index('prefs.putBytes("cfg", &pyro_config, sizeof(pyro_config));')
    save_asc = accept.index('prefs.putBytes("asc", &pyro_ascent_config, sizeof(pyro_ascent_config));')
    assert adopt < save and adopt_asc < save_asc
    # The rest of the ascent limits in a key of their own, so "asc" stays what firmware from before them reads.
    adopt_lim = accept.index("memcpy(&pyro_ascent_limits_config, &incoming_frame.limits, sizeof(PyroAscentLimitsData));")
    save_lim = accept.index('prefs.putBytes("ascl", &pyro_ascent_limits_config, sizeof(pyro_ascent_limits_config));')
    assert adopt_lim < save_lim
    assert "pyro_ascent_limits_config" not in refuse
    assert "config_report_dirty = true;" in accept


def test_the_fc_writes_pyro_config_only_from_the_checked_frame_and_the_boot_load():
    writes = re.findall(r"memcpy\(&pyro_config\b[^;]*;|getBytes\(\"cfg\", &pyro_config[^;]*;|"
                        r"\bpyro_config\s*=[^=][^;]*;|\bpyro_config\.\w+\s*=[^=][^;]*;", FC)
    assert writes == [
        "pyro_config = {};",   # the declaration: zeroed, all four disabled
        'getBytes("cfg", &pyro_config, sizeof(pyro_config));',
        "memcpy(&pyro_config, &incoming, sizeof(PyroConfigData));",
    ], writes
    # And the ascent tilt lockouts beside it, from the same two places.
    asc = re.findall(r"memcpy\(&pyro_ascent_config\b[^;]*;|getBytes\(\"asc\", &pyro_ascent_config[^;]*;|"
                     r"\bpyro_ascent_config\s*=[^=][^;]*;|\bpyro_ascent_config\.\w+(?:\[[^]]*\])?\s*=[^=][^;]*;", FC)
    assert asc == [
        "pyro_ascent_config = {};",
        'getBytes("asc", &pyro_ascent_config, sizeof(pyro_ascent_config));',
        "memcpy(&pyro_ascent_config, &incoming_frame.ascent, sizeof(PyroAscentConfigData));",
    ], asc
    lim = re.findall(r"memcpy\(&pyro_ascent_limits_config\b[^;]*;|getBytes\(\"ascl\", &pyro_ascent_limits_config[^;]*;|"
                     r"\bpyro_ascent_limits_config\s*=[^=][^;]*;|"
                     r"\bpyro_ascent_limits_config\.\w+(?:\[[^]]*\])?\s*=[^=][^;]*;", FC)
    assert lim == [
        "pyro_ascent_limits_config = {};",
        'getBytes("ascl", &pyro_ascent_limits_config, sizeof(pyro_ascent_limits_config));',
        "memcpy(&pyro_ascent_limits_config, &incoming_frame.limits, sizeof(PyroAscentLimitsData));",
    ], lim


def test_the_fc_boot_load_checks_the_record_and_holds_it():
    load = between(FC, 'size_t pyro_cfg_sz = prefs.getBytesLength("cfg");', "prefs.end();")
    got = load.index('prefs.getBytes("cfg", &pyro_config, sizeof(pyro_config));')
    got_asc = load.index('prefs.getBytes("asc", &pyro_ascent_config, sizeof(pyro_ascent_config));')
    check = load.index("const PyroConfigVerdict pyro_nvs_verdict = pyroConfigCheck(pyro_nvs_frame);")
    assert got < check and got_asc < check
    assert load.index("pyro_nvs_frame.ascent = pyro_ascent_config;") < check
    got_lim = load.index('prefs.getBytes("ascl", &pyro_ascent_limits_config, sizeof(pyro_ascent_limits_config));')
    assert got_lim < check and load.index("pyro_nvs_frame.limits = pyro_ascent_limits_config;") < check
    # Held as stored: dropping it would disable all four, whose health bits then read NA.
    assert "pyro_config = {}" not in load and "memset(&pyro_config" not in load


def test_the_pad_health_bit_is_the_shared_rule():
    # pyroChannelHealth (host-tested) reads BAD for an enabled channel whose trigger fails, whatever its
    # continuity; an ascent channel's limits are part of its trigger.
    loop = between(FC, "for (int i = 0; i < 4; ++i) { const SensorHealthState pst =",
                   "sh = shSet(sh, SH_PYRO_SHIFT[i], pst);")
    assert ("pyroChannelHealth(pyroChEnabled(i), pyroChMode(i), pyroChValue(i), cont_known[i], cont_state[i], "
            "pyroChLimits(i));" in loop)
    assert ("return pyroAscentLimits(pyro_ascent_config, pyro_ascent_limits_config, ch_idx);"
            in braced(FC, FC.index("static inline PyroAscentLimits pyroChLimits(int ch_idx)")))
    assert FC.count("SH_PYRO_SHIFT[i]") == 1


def test_the_oc_checks_command_34_before_its_cache_its_nvs_and_the_fc_see_it():
    assert "#include <PyroConfigGate.h>" in read(OC_MAIN)
    # A 24- or 28-byte frame from an older app is zero-filled to the 64-byte PyroConfigFrame before the check.
    assert "PyroConfigFrame frame = {};" in OC_HANDLER
    copy = OC_HANDLER.index("memcpy(&frame, payload, plen < sizeof(frame) ? plen : sizeof(frame));")
    assert copy < OC_HANDLER.index("const PyroConfigVerdict verdict = pyroConfigCheck(frame);")
    refuse, accept = branches(OC_HANDLER, "if (verdict.rc != PYRO_CFG_OK)")
    for forbidden in ("cfg_pyro_", "setPendingCommandWithConfig", "putBytes"):
        assert forbidden not in refuse, forbidden
    assert "sendPyroConfigReadback();" in refuse
    for needed in ("cfg_pyro_enabled[i] = en[i];",
                   "cfg_pyro_max_tilt[i] = frame.ascent.max_tilt_deg[i];",
                   "setPendingCommandWithConfig(PYRO_CONFIG_PENDING, PYRO_CONFIG_MSG, &frame, sizeof(frame));",
                   'prefs.putBytes("cfg", &pcfg, sizeof(pcfg));',
                   'prefs.putBytes("asc", &frame.ascent, sizeof(frame.ascent));',
                   "cfg_pyro_limits = frame.limits;",
                   'prefs.putBytes("ascl", &frame.limits, sizeof(frame.limits));'):
        assert needed in accept, needed
    assert accept.index("cfg_pyro_limits = frame.limits;") < accept.index("setPendingCommandWithConfig(")
    # The only relay of a pyro config to the FC, and the only writes of the cache outside the boot load.
    assert OC.count("setPendingCommandWithConfig(PYRO_CONFIG_PENDING") == 1
    assert len(re.findall(r"cfg_pyro_trigger_value\[i\]\s*=", OC)) == 2
    assert len(re.findall(r"cfg_pyro_max_tilt\[i\]\s*=", OC)) == 2
    assert re.findall(r"\bcfg_pyro_limits\s*=[^=][^;]*;", OC) == [
        "cfg_pyro_limits = {};", "cfg_pyro_limits = nvs_frame.limits;", "cfg_pyro_limits = frame.limits;"]


def test_the_oc_boot_load_checks_the_record():
    load = between(OC, 'size_t pyro_sz = prefs.getBytesLength("cfg");', "prefs.end();")
    assert load.index('prefs.getBytes("cfg", &pcfg, sizeof(pcfg));') < \
        load.index('prefs.getBytes("asc", &nvs_frame.ascent, sizeof(nvs_frame.ascent));') < \
        load.index('prefs.getBytes("ascl", &nvs_frame.limits, sizeof(nvs_frame.limits));') < \
        load.index("const PyroConfigVerdict nvs_verdict = pyroConfigCheck(nvs_frame);")


# ---------------------------------------------------------------------------------------------------------------
# Staging / air start (PyroAscentPolicy.h, host-tested in tests_cpp/test_pyro_ascent_policy.cpp): how the FC wires
# an ascent channel into the flight.
# ---------------------------------------------------------------------------------------------------------------

SERVICE = braced(FC, FC.index("static void servicePyroChannels(uint32_t now_ms)"))


def test_an_ascent_channel_leaves_idle_only_through_the_policy_and_the_restore_barrier():
    idle = SERVICE[SERVICE.index("if (ch.state == PyroChState::Idle && pyroChEnabled(i) &&"):]
    idle = braced(idle, 0)
    assert "(!recovery_gate_active || RecoveryArmGate::armingPermitted(recovery_arm_state))" in \
        SERVICE[SERVICE.index("if (ch.state == PyroChState::Idle && pyroChEnabled(i) &&"):][:200]
    branch = idle[idle.index("} else if (pyroTriggerIsAscent(mode)) {"):]
    assert ("if (PyroAscent::step(pyro_ascent_ch[i], mode, val, pyroChLimits(i), ascent_in) == "
            "PyroAscent::Verdict::Fire) { should_fire = true; }") in branch
    # And while it waits its turn, the same limits (the since-launch and when-it-fires tilts).
    assert "PyroAscent::queued(pyro_ascent_ch[i], pyroChLimits(i), ascent_in) == PyroAscent::Verdict::LockedOut" \
        in SERVICE


def test_the_ascent_lockouts_read_the_imus_own_estimate_and_never_a_restored_flight():
    inputs = between(SERVICE, "PyroAscent::Inputs ascent_in;", "portENTER_CRITICAL(&pyro_spinlock);")
    for needed in ("ascent_in.restored_flight = recovery_gate_active;",
                   "ascent_in.apogee = pyro_apogee_detected || kinematics.apogee_flag;",
                   "ascent_in.imu_healthy = inertial_vert.healthy() && !orient_frame_disproved;",
                   "ascent_in.tilt_deg = PyroAscent::tiltFromPitchDeg(inertial_vert.pitchRad());",
                   "ascent_in.speed_up_mps = inertial_vert.vzUp();",
                   "ascent_in.height_m = inertial_vert.heightM();"):
        assert needed in inputs, needed


def test_an_ascent_fire_is_not_the_eject():
    # #1768: the fins' power is cut at the eject; a staging or air-start fire is not one.
    fired = SERVICE[SERVICE.index("if (just_fired[i] && pyroChAscent(i)) {"):]
    ascent, other = branches(fired, "if (just_fired[i] && pyroChAscent(i))")
    assert "pyro_charge_fired" not in ascent
    assert "pyro_charge_fired = true;" in other
    assert FC.count("pyro_charge_fired = true;") == 1


def test_the_deployment_detector_waits_for_apogee_on_a_flight_with_an_ascent_channel():
    # #1881; and on every other flight, for a quiet coast (#1733). tr::deploymentWatching is host-tested in
    # tests_cpp/test_deployment_detector.cpp.
    assert "const bool apogee_called = kinematics.apogee_flag || pyro_apogee_detected;" in FC
    assert ("const bool deploy_watch = tr::deploymentWatching(deployment_state, kDeployCfg, t_since_launch, burnout_detected, "
            "apogee_called, pyroAnyAscentEnabled(), accel_norm);") in FC
    assert ("config::DEPLOY_LAUNCH_LOCKOUT_MS, config::DEPLOY_COAST_QUIET_MS2, "
            "config::DEPLOY_COAST_QUIET_HOLD_MS, };") in FC
    assert FC.count("tr::deploymentDetectStep(") == 1


def test_the_descent_collapse_path_arms_only_from_the_apogee_call():
    # #1896: the same apogee call goes to the detector itself, whose slow path arms only from it
    # (host-tested in tests_cpp/test_deployment_detector.cpp), so the baro dip at burnout cannot arm it.
    step = FC[FC.index("if (tr::deploymentDetectStep(deployment_state, kDeployCfg,"):]
    assert step[:step.index("))") + 2].endswith("kinematics.d_alt_est_, deploy_watch, apogee_called))")
    assert FC.count("const bool apogee_called = ") == 1


def test_an_idle_ascent_channel_never_holds_the_flight_timeout():
    assert ("FlightTimeoutPolicy::owed(pyroChEnabled(i) && !pyroChAscent(i), "
            "pyroTimeoutChannel(pyro_ch[i].state))") in FC


def test_the_ascent_latches_reset_at_launch():
    enter = braced(FC, FC.index("static void enterInflight(uint32_t now_ms, const char* from_state)"))
    assert "PyroAscent::reset(pyro_ascent_ch[i]); pyro_ascent_logged[i] = false;" in enter


def test_the_readback_carries_an_ascent_channels_tilt():
    rb = braced(OC, OC.index("static void sendPyroConfigReadback()"))
    assert 'static const char* PT_KEYS[4] = { "p1t", "p2t", "p3t", "p4t" };' in rb
    assert "if (ascent) { p += \",\\\"\"; p += PT_KEYS[i]; p += \"\\\":\"; p += itos(a.max_tilt_deg[i]); }" in rb


def test_the_fc_reports_its_ascent_limits_with_each_config_report():
    send = braced(FC, FC.index("static void sendConfigReport()"))
    assert send.index("(void)enqueueI2STx(CONFIG_REPORT_MSG,") < send.index("sendPyroAscentReport();")
    report = braced(FC, FC.index("static void sendPyroAscentReport()"))
    for needed in ("a.version = PyroAscentReportData::VERSION;", "a.limits = pyro_ascent_limits_config;",
                   "(void)enqueueI2STx(PYRO_ASCENT_REPORT_MSG,"):
        assert needed in report, needed


def test_the_oc_serves_the_fcs_ascent_limits_in_their_own_frame():
    known = braced(OC, OC.index("static bool isKnownMessageType(uint8_t type)"))
    assert "case PYRO_ASCENT_REPORT_MSG:" in known
    handler = braced(OC, OC.index("if (type == PYRO_ASCENT_REPORT_MSG)"))
    assert "payload[0] != PyroAscentReportData::VERSION" in handler
    # Stored under the report's lock, the readback re-sent when it moves, and never into the log or the cache.
    assert handler.index("portENTER_CRITICAL(&fc_config_report_mux);") < \
        handler.index("fc_pyro_limits = incoming.limits;") < handler.index("portEXIT_CRITICAL(&fc_config_report_mux);")
    assert "if (changed) fc_config_report_dirty = true;" in handler
    assert "cfg_pyro_limits =" not in handler and "return;" in handler
    rb = braced(OC, OC.index("static void sendPyroConfigReadback()"))
    lim = rb[rb.index("bool lim_known = !from_fc;"):]
    for needed in ("const PyroAscentLimitsData lim = from_fc ? snapshotFcPyroLimits(&lim_known) : cfg_pyro_limits;",
                   'String q = "{\\"type\\":\\"config_pyro_lim\\"";',
                   "if (!pyroTriggerIsAscent(mode[i])) continue;",
                   "const PyroAscentLimits L = pyroAscentLimits(a, lim, i);",
                   "q += itos(pyroAscentEverLimit(L));",
                   "q += fmtf(pyroAscentMinHeight(L), 1);",
                   "q += fmtf(pyroAscentMinClimb(L), 1);",
                   "if (any_ascent && lim_known) { enqueueConfigReadback(q);"):
        assert needed in lim, needed
    # Its own frame: the config_pyro frame carries none of the three.
    head = rb[:rb.index("bool lim_known = !from_fc;")]
    for key in ('"p1te"', '"p1h"', '"p1c"'):
        assert key not in head, key


def test_the_apps_bounds_are_the_firmwares():
    max_delay = c_float(GATE_SRC, "PYRO_TRIGGER_MAX_DELAY_S")
    min_alt = c_float(GATE_SRC, "PYRO_TRIGGER_MIN_ALTITUDE_M")
    assert (max_delay, min_alt) == (120.0, 30.0)
    swift = read(IOS_RULE)
    assert float(re.search(r"static let maxDelaySeconds: Float = ([0-9.]+)", swift).group(1)) == max_delay
    assert float(re.search(r"static let minAltitudeMeters: Float = ([0-9.]+)", swift).group(1)) == min_alt
    kotlin = read(KT_RULE)
    assert float(re.search(r"const val MAX_DELAY_S: Float = ([0-9.]+)f", kotlin).group(1)) == max_delay
    assert float(re.search(r"const val MIN_ALTITUDE_M: Float = ([0-9.]+)f", kotlin).group(1)) == min_alt
    # The log's rule names say the same numbers.
    assert '"delay outside 0-%d s"' % max_delay in GATE_SRC
    assert '"altitude below %d m"' % min_alt in GATE_SRC


def test_the_apps_ascent_bounds_are_the_firmwares():
    # Staging / air start: the delay, both tilt limits and the height / climb floors the apps check before
    # sending are the firmware's (PyroConfigGate.h), and the floors' defaults are the firmware's old fixed
    # floors (what a channel with no floors given flies).
    def c_u8(name):
        return int(re.search(r"inline constexpr uint8_t %s\s*=\s*([0-9]+);" % name, GATE_SRC).group(1))
    max_delay = c_float(GATE_SRC, "PYRO_ASCENT_MAX_DELAY_S")
    max_tilt = c_u8("PYRO_ASCENT_MAX_TILT_DEG")
    max_tilt_ever = c_u8("PYRO_ASCENT_MAX_TILT_EVER_DEG")
    def_height = c_float(GATE_SRC, "PYRO_ASCENT_MIN_HEIGHT_M")
    def_climb = c_float(GATE_SRC, "PYRO_ASCENT_MIN_SPEED_UP_MPS")
    height = (c_float(GATE_SRC, "PYRO_ASCENT_MIN_HEIGHT_LOW_M"), c_float(GATE_SRC, "PYRO_ASCENT_MIN_HEIGHT_HIGH_M"))
    climb = (c_float(GATE_SRC, "PYRO_ASCENT_MIN_SPEED_UP_LOW_MPS"), c_float(GATE_SRC, "PYRO_ASCENT_MIN_SPEED_UP_HIGH_MPS"))
    assert (max_delay, max_tilt, max_tilt_ever, def_height, def_climb) == (60.0, 45, 90, 15.0, 15.0)
    assert (height, climb) == ((3.0, 10000.0), (3.0, 1000.0))

    swift = read(IOS_RULE)
    def sw(name, kind="Float"):
        return float(re.search(r"static let %s: %s = ([0-9.]+)" % (name, kind), swift).group(1))
    assert sw("maxAscentDelaySeconds") == max_delay
    assert sw("maxTiltDegrees", "UInt8") == max_tilt
    assert sw("maxTiltEverDegrees", "UInt8") == max_tilt_ever
    assert sw("defaultMaxTiltEverDeg", "UInt8") == 60
    assert (sw("defaultAscentMinHeightM"), sw("defaultAscentMinClimbMps")) == (def_height, def_climb)
    assert (sw("ascentMinHeightLowM"), sw("ascentMinHeightHighM")) == height
    assert (sw("ascentMinClimbLowMps"), sw("ascentMinClimbHighMps")) == climb

    kotlin = read(KT_RULE)
    def kt(name, kind="Float"):
        suffix = "f" if kind == "Float" else ""
        return float(re.search(r"const val %s: %s = ([0-9.]+)%s\b" % (name, kind, suffix), kotlin).group(1))
    assert kt("MAX_ASCENT_DELAY_S") == max_delay
    assert kt("MAX_TILT_DEG", "Int") == max_tilt
    assert kt("MAX_TILT_EVER_DEG", "Int") == max_tilt_ever
    assert kt("DEFAULT_MAX_TILT_EVER_DEG", "Int") == 60
    assert (kt("DEFAULT_ASCENT_MIN_HEIGHT_M"), kt("DEFAULT_ASCENT_MIN_CLIMB_MPS")) == (def_height, def_climb)
    assert (kt("MIN_ASCENT_HEIGHT_M"), kt("MAX_ASCENT_HEIGHT_M")) == height
    assert (kt("MIN_ASCENT_CLIMB_MPS"), kt("MAX_ASCENT_CLIMB_MPS")) == climb

    assert '"ascent delay outside 0-%d s"' % max_delay in GATE_SRC
    assert '"tilt when it fires not 1-%d deg"' % max_tilt in GATE_SRC
    assert '"since-launch tilt under the tilt when it fires, or over %d deg"' % max_tilt_ever in GATE_SRC
    assert '"min height outside %d-%d m"' % height in GATE_SRC
    assert '"min climb outside %d-%d m/s"' % climb in GATE_SRC


def test_ios_never_sends_an_unparseable_field_as_zero_nor_a_refused_config():
    # The page: what it would store is nothing while a field is no number, or while the rocket would refuse it.
    draft = code(read(IOS_DRAFT))
    channel = braced(draft, draft.index("var channel: PyroChannelConfig?"))
    assert "??" not in channel
    assert channel.index("guard enabled else { return c }") < \
        channel.index("guard let value = valueToSend else { return nil }") < channel.index("c.value = value")
    assert channel.endswith("return PyroTriggerRule.accepts(c) ? c : nil }")
    assert "{ channel != nil && (hasChanges || !isSet) }" == braced(draft, draft.index("var canSave: Bool"))
    # Only Save stores it.
    page = code(read(IOS_PAGE))
    save = braced(page, page.index("private func save()"))
    assert save.index("let draft, draft.canSave, let edited = draft.channel, var channels else { return }") < \
        save.index("channels[channel - 1] = edited") < \
        save.index("store.edit(rocketId, own: [.pyro]) { $0.setPyroChannels(channels) }")
    assert calls([os.path.join(IOS, "Views")], ".swift", ".setPyroChannels(") == ["PyroChannelView.swift"]
    assert page.count(".setPyroChannels(") == 1
    rule = code(read(IOS_RULE))
    assert '.replacingOccurrences(of: ",", with: ".")' in braced(rule, rule.index("static func valueToSend("))
    ble = code(read(IOS_BLE))
    send = braced(ble, ble.index("func sendPyroConfig(channels:"))
    assert send.index("guard !PyroTriggerRule.anyRefused(channels) else { return false }") < \
        send.index("sendRawCommand(34, payload: payload)")
    # Only the settings sync calls it.
    assert calls([IOS], ".swift", ".sendPyroConfig(") == ["ActiveRocketSyncer.swift"]
    sync = code(read(IOS_SYNCER))
    assert sync.count(".sendPyroConfig(") == 1
    packs = braced(sync, sync.index("static func send(_ group: ConfigGroup"))
    assert "case .pyro: device.sendPyroConfig(channels: pyroChannels(profile))" in packs
    # A refused group is skipped and stays owed...
    owed = braced(sync, sync.index("private func send(_ applying: Set<ConfigGroup>"))
    assert owed.index("if SettingsLimits.refuses(g, rocket) { continue }") < \
        owed.index("Self.send(g, profile: rocket, to: device)") < owed.index("deliver(done, to: device, store: store)")
    # ...and that, pyro before the rest, is the first thing the state says.
    state = braced(sync, sync.index("private func state("))
    assert state.index("if let refused = SettingsLimits.notSent(owed, rocket).first { "
                       "return .failed(refused.why) }") < \
        state.index("return .failed(Self.heldText)") < state.index("return .waitingForPower(groups)") < \
        state.index("return owed.isEmpty ? .synced : .sending(groups)")
    limits = code(read(IOS_LIMITS))
    refused = braced(limits, limits.index("static func notSent("))
    assert refused.index("ordered(groups.intersection([.pyro])) + ConfigGroup.ordered(groups.subtracting([.pyro]))") < \
        refused.index("notSentText(group, settings).map { NotSent(group: group, why: $0) }")
    assert "{ notSentText(group, settings) != nil }" == braced(limits, limits.index("static func refuses("))
    assert ("if group == .pyro { return PyroTriggerRule.firstRefused(ActiveRocketSyncer.pyroChannels(settings)) "
            ".map { PyroTriggerRule.notSentText(channel: $0) } }") in \
        braced(limits, limits.index("static func notSentText("))


def test_android_never_stores_a_nan_entry_nor_sends_a_refused_config():
    # One function packs every settings group, and has no frame for one the rocket would refuse.
    assert calls(KT_MAIN, ".kt", "Commands.pyroConfig(") == ["ConfigGroups.kt"]
    groups = code(read(KT_GROUPS))
    assert ("fun frame(g: ConfigGroup, p: RocketProfile): ByteArray? = "
            "if (SettingsLimits.refuses(g, p)) null else command(g, p)") in groups
    pack = braced(groups, groups.index("private fun command(g: ConfigGroup, p: RocketProfile): ByteArray? = when (g)"))
    assert "ConfigGroup.PYRO -> Commands.pyroConfig(p.pyroChannels)" in pack
    assert groups.count("Commands.pyroConfig(") == 1 and groups.count("command(g") == 2
    limits = code(read(KT_LIMITS))
    assert "PyroTriggerRule.firstRefused(settings.pyroChannels)?.let(PyroTriggerRule::notSentText)" in \
        braced(limits, limits.index("fun notSentText("))
    # A group without a frame is skipped and stays owed...
    syncer = code(read(KT_SYNCER))
    send = braced(syncer, syncer.index("private fun send("))
    assert send.index("val frame = ConfigGroups.frame(g, settings) ?: continue") < \
        send.index("s.sendSettings(g, settings, frame)") < send.index("s.mirrorPyroConfig(settings.pyroChannels)")
    # ...and that, pyro before the rest, is the first thing the state says.
    state = braced(syncer, syncer.index("private fun stateOf("))
    assert state.index("SettingsLimits.notSent(owed, settings).firstOrNull()"
                       "?.let { return SyncState.Failed(it.why) }") < \
        state.index("return SyncState.Failed(HELD_TEXT)") < state.index("SyncState.Synced")
    assert ("(setOf(ConfigGroup.PYRO) + ConfigGroup.entries).filter { it in groups } "
            ".mapNotNull { g -> notSentText(g, settings)?.let { NotSent(g, it) } }") in \
        limits[limits.index("fun notSent("):]
    # The page: what it would store is nothing while a field is no number, or while the rocket would refuse it.
    draft = code(read(KT_DRAFT))
    channel = braced(draft, draft.index("public val channel: PyroChannelConfig?"))
    assert "value = valueToSend ?: return null)" in channel
    assert channel.count("?:") == channel.count("?: return null") and "toFloatOrNull" not in draft
    assert channel.endswith("return c.takeIf(PyroTriggerRule::accepts) }")
    assert "public val canSave: Boolean get() = channel != null && (hasChanges || !isSet)" in draft
    # Only Save stores it.
    page = code(read(KT_PAGE))
    save = braced(page, page.index("fun save()"))
    assert save.index("it.canSave }?.channel ?: return") < \
        save.index("store.edit(rocket, own = setOf(ConfigGroup.PYRO))") < save.index("s.withPyroChannels(")
    assert calls([KT_MAIN[0]], ".kt", ".withPyroChannels(") == ["PyroChannelScreen.kt"]
    assert page.count(".withPyroChannels(") == 1
    assert ".replace(',', '.')" in read(KT_RULE)


def test_the_apps_delay_until_bounds_are_the_firmwares():
    # Delay until (owner, 2026-12-06): the predicted tilt from 1 to the tilt when it fires, the max delay from the
    # delay to the ascent delay's 60 s, the forecast 3 s ahead; the apps default to 10 deg and 10 s (the owner's
    # example: "fire when future tilt goes above 10 degrees or 10 seconds since previous stage burnout").
    low = int(re.search(r"inline constexpr uint8_t PYRO_ASCENT_UNTIL_TILT_LOW_DEG\s*=\s*([0-9]+);", GATE_SRC).group(1))
    types = read(TYPES_H)
    forecast = float(re.search(r"inline constexpr float PYRO_ASCENT_FORECAST_S\s*=\s*([0-9.]+)f;", types).group(1))
    assert (low, forecast) == (1, 3.0)
    assert '"delay until\'s predicted tilt over the tilt when it fires"' in GATE_SRC
    assert '"delay until\'s max delay before the delay, or over %d s"' % c_float(GATE_SRC, "PYRO_ASCENT_MAX_DELAY_S") \
        in GATE_SRC

    swift = read(IOS_RULE)
    def sw(name, kind):
        return float(re.search(r"static let %s: %s = ([0-9.]+)" % (name, kind), swift).group(1))
    assert sw("untilTiltLowDeg", "UInt8") == low
    assert sw("defaultUntilTiltDeg", "UInt8") == 10
    assert sw("defaultUntilMaxDelaySeconds", "Float") == 10.0
    assert sw("forecastSeconds", "Float") == forecast

    kotlin = read(KT_RULE)
    def kt(name, kind):
        suffix = "f" if kind == "Float" else ""
        return float(re.search(r"const val %s: %s = ([0-9.]+)%s\b" % (name, kind, suffix), kotlin).group(1))
    assert kt("MIN_UNTIL_TILT_DEG", "Int") == low
    assert kt("DEFAULT_UNTIL_TILT_DEG", "Int") == 10
    assert kt("DEFAULT_UNTIL_MAX_DELAY_S", "Float") == 10.0
    assert kt("FORECAST_S", "Float") == forecast


def test_the_readback_carries_delay_until():
    rb = braced(OC, OC.index("static void sendPyroConfigReadback()"))
    lim = rb[rb.index("bool lim_known = !from_fc;"):]
    for needed in ('static const char* PUT_KEYS[4] = { "p1ut", "p2ut", "p3ut", "p4ut" };',
                   'static const char* PUM_KEYS[4] = { "p1um", "p2um", "p3um", "p4um" };',
                   "q += itos(L.until_tilt_deg);",
                   "q += fmtf((float)L.until_max_ms * 1e-3f, 2);"):
        assert needed in lim, needed


def test_the_fc_logs_the_ascent_record_and_the_oc_writes_it():
    service = braced(FC, FC.index("static void servicePyroChannels(uint32_t now_ms)"))
    # The forecast is the policy's input, made before the channels are stepped.
    assert service.index("ascent_in.pred_tilt_deg = PyroAscent::predictTiltDeg(") < \
        service.index("portENTER_CRITICAL(&pyro_spinlock);")
    # Every flight logs the forecast (owner 2026-12-06), not only one with an ascent channel.
    assert service.rstrip().endswith("sendPyroAscentTrace(now_ms, ascent_in); }")
    assert "if (any_ascent) sendPyroAscentTrace(" not in service
    assert "if ((any_ascent || pyroAscentTraceDue(now_ms)) && ascent_in.imu_healthy && !ascent_in.apogee)" in service
    trace = braced(FC, FC.index("static void sendPyroAscentTrace("))
    assert "enqueueI2STx(PYRO_ASCENT_TRACE_MSG," in trace and "PYRO_ASCENT_TRACE_MS" in trace
    settings = braced(FC, FC.index("static void sendPyroAscentSettings()"))
    assert "enqueueI2STx(PYRO_ASCENT_SETTINGS_MSG," in settings
    assert "pyroAnyAscentEnabled()" not in settings
    assert FC.count("sendPyroAscentSettings();") == 2   # beside both flight-settings sends
    # The drag the forecast holds is fed from the same IMU sample as the IMU's own vertical.
    feed = FC[FC.index("inertial_vert.update(ism6_latest_si.time_us, f_b, w_b, ism6_gyro_rail_pending,"):][:360]
    assert "pyro_ascent_drag.update(ism6_latest_si.time_us, f_b[0]);" in feed
    known = braced(OC, OC.index("static bool isKnownMessageType(uint8_t type)"))
    assert "case PYRO_ASCENT_TRACE_MSG:" in known and "case PYRO_ASCENT_SETTINGS_MSG:" in known
    assert "type == PYRO_ASCENT_TRACE_MSG ||" in OC and "type == PYRO_ASCENT_SETTINGS_MSG ||" in OC
