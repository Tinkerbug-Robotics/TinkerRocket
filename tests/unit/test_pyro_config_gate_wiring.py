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
- the apps' bounds equal the firmware's, the iOS dashboard sheet no longer sends an unparseable field as 0,
  neither app sends a config the rocket would refuse, and the whole-profile push says so when it held one back.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
IDF = os.path.join(ROOT, "tinkerrocket-idf")
GATE = os.path.join(IDF, "components", "TR_RocketComputerTypes", "PyroConfigGate.h")
FC_MAIN = os.path.join(IDF, "projects", "flight_computer", "main", "main.cpp")
OC_MAIN = os.path.join(IDF, "projects", "out_computer", "main", "main.cpp")
IOS = os.path.join(ROOT, "TinkerRocketApp", "TinkerRocketApp")
IOS_RULE = os.path.join(IOS, "Models", "PyroTriggerRule.swift")
IOS_BLE = os.path.join(IOS, "Models", "BLEDevice.swift")
IOS_DASH = os.path.join(IOS, "Views", "DashboardView.swift")
IOS_SETTINGS = os.path.join(IOS, "Views", "SettingsView.swift")
IOS_SYNCER = os.path.join(IOS, "Models", "ActiveRocketSyncer.swift")
KT = os.path.join(ROOT, "TinkerRocketAndroid")
KT_RULE = os.path.join(KT, "core", "protocol", "src", "main", "kotlin", "com", "tinkerbug", "tinkerrocket",
                       "protocol", "PyroTriggerRule.kt")
KT_SYNCER = os.path.join(KT, "core", "session", "src", "main", "kotlin", "com", "tinkerbug", "tinkerrocket",
                         "session", "ActiveRocketSyncer.kt")
KT_SETTINGS = os.path.join(KT, "app", "src", "main", "kotlin", "com", "tinkerbug", "tinkerrocket", "app",
                           "SettingsScreen.kt")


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


def test_the_fc_boot_load_checks_the_record_and_holds_it():
    load = between(FC, 'size_t pyro_cfg_sz = prefs.getBytesLength("cfg");', "prefs.end();")
    got = load.index('prefs.getBytes("cfg", &pyro_config, sizeof(pyro_config));')
    got_asc = load.index('prefs.getBytes("asc", &pyro_ascent_config, sizeof(pyro_ascent_config));')
    check = load.index("const PyroConfigVerdict pyro_nvs_verdict = pyroConfigCheck(pyro_nvs_frame);")
    assert got < check and got_asc < check
    assert load.index("pyro_nvs_frame.ascent = pyro_ascent_config;") < check
    # Held as stored: dropping it would disable all four, whose health bits then read NA.
    assert "pyro_config = {}" not in load and "memset(&pyro_config" not in load


def test_the_pad_health_bit_is_the_shared_rule():
    # pyroChannelHealth (host-tested) reads BAD for an enabled channel whose trigger fails, whatever its
    # continuity; an ascent channel's tilt lockout is part of its trigger.
    loop = between(FC, "for (int i = 0; i < 4; ++i) { const SensorHealthState pst =",
                   "sh = shSet(sh, SH_PYRO_SHIFT[i], pst);")
    assert ("pyroChannelHealth(pyroChEnabled(i), pyroChMode(i), pyroChValue(i), cont_known[i], cont_state[i], "
            "pyroChTilt(i));" in loop)
    assert FC.count("SH_PYRO_SHIFT[i]") == 1


def test_the_oc_checks_command_34_before_its_cache_its_nvs_and_the_fc_see_it():
    assert "#include <PyroConfigGate.h>" in read(OC_MAIN)
    # A 24-byte frame from an older app is zero-filled to the 28-byte PyroConfigFrame before the check.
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
                   'prefs.putBytes("asc", &frame.ascent, sizeof(frame.ascent));'):
        assert needed in accept, needed
    # The only relay of a pyro config to the FC, and the only writes of the cache outside the boot load.
    assert OC.count("setPendingCommandWithConfig(PYRO_CONFIG_PENDING") == 1
    assert len(re.findall(r"cfg_pyro_trigger_value\[i\]\s*=", OC)) == 2
    assert len(re.findall(r"cfg_pyro_max_tilt\[i\]\s*=", OC)) == 2


def test_the_oc_boot_load_checks_the_record():
    load = between(OC, 'size_t pyro_sz = prefs.getBytesLength("cfg");', "prefs.end();")
    assert load.index('prefs.getBytes("cfg", &pcfg, sizeof(pcfg));') < \
        load.index('prefs.getBytes("asc", &nvs_frame.ascent, sizeof(nvs_frame.ascent));') < \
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
    assert ("if (PyroAscent::step(pyro_ascent_ch[i], mode, val, pyroChTilt(i), ascent_in) == "
            "PyroAscent::Verdict::Fire) { should_fire = true; }") in branch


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
    assert ("const bool deploy_watch = tr::deploymentWatching(deployment_state, kDeployCfg, burnout_detected, "
            "apogee_called, pyroAnyAscentEnabled(), accel_norm);") in FC
    assert ("config::DEPLOY_LAUNCH_LOCKOUT_MS, config::DEPLOY_COAST_QUIET_MS2, "
            "config::DEPLOY_COAST_QUIET_COUNT, };") in FC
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
    # Staging / air start: the delay and tilt-lockout bounds the apps check before sending, and the hard floors
    # (not settings) their help text states, are the firmware's (PyroConfigGate.h).
    max_delay = c_float(GATE_SRC, "PYRO_ASCENT_MAX_DELAY_S")
    min_height = c_float(GATE_SRC, "PYRO_ASCENT_MIN_HEIGHT_M")
    min_climb = c_float(GATE_SRC, "PYRO_ASCENT_MIN_SPEED_UP_MPS")
    max_tilt = int(re.search(r"inline constexpr uint8_t PYRO_ASCENT_MAX_TILT_DEG\s*=\s*([0-9]+);", GATE_SRC).group(1))
    assert (max_delay, max_tilt, min_height, min_climb) == (60.0, 45, 15.0, 15.0)
    swift = read(IOS_RULE)
    assert float(re.search(r"static let maxAscentDelaySeconds: Float = ([0-9.]+)", swift).group(1)) == max_delay
    assert int(re.search(r"static let maxTiltDegrees: UInt8 = ([0-9]+)", swift).group(1)) == max_tilt
    assert float(re.search(r"static let ascentMinHeightMeters: Float = ([0-9.]+)", swift).group(1)) == min_height
    assert float(re.search(r"static let ascentMinClimbMps: Float = ([0-9.]+)", swift).group(1)) == min_climb
    kotlin = read(KT_RULE)
    assert float(re.search(r"const val MAX_ASCENT_DELAY_S: Float = ([0-9.]+)f", kotlin).group(1)) == max_delay
    assert int(re.search(r"const val MAX_TILT_DEG: Int = ([0-9]+)", kotlin).group(1)) == max_tilt
    assert float(re.search(r"const val ASCENT_MIN_HEIGHT_M: Float = ([0-9.]+)f", kotlin).group(1)) == min_height
    assert float(re.search(r"const val ASCENT_MIN_CLIMB_MPS: Float = ([0-9.]+)f", kotlin).group(1)) == min_climb
    assert '"ascent delay outside 0-%d s"' % max_delay in GATE_SRC
    assert '"tilt lockout not 1-%d deg"' % max_tilt in GATE_SRC


def test_ios_never_sends_an_unparseable_field_as_zero_nor_a_refused_config():
    dash = code(read(IOS_DASH))
    sheet = braced(dash, dash.index("struct PyroConfigSheet: View"))
    assert "?? 0" not in sheet and "parseTriggerValue" not in sheet
    assert 'Button("Save") { saveAndSend(); dismiss() } .disabled(!canSave)' in sheet
    save = braced(sheet, sheet.index("func saveAndSend()"))
    assert save.index("guard canSave else { return }") < save.index("let val = pendingValue ?? loadedValue")
    settings = code(read(IOS_SETTINGS))
    parse = braced(settings, settings.index("private func parsePyroValue("))
    # Not a finite number: the stored value stays. A finite one the rocket refuses is stored, and held back below.
    assert "PyroTriggerRule.valueToSend(" in parse and "?? fallback" in parse and "accepts" not in parse
    apply = braced(settings, settings.index("private func applyPyroConfig()"))
    stored = apply.index("updateProfile {")
    assert stored < apply.index("reloadPyroValueStrings()") < \
        apply.index("guard !PyroTriggerRule.anyRefused(channels) else { return }") < apply.index("showApplied($pyroApplied)")
    rule = code(read(IOS_RULE))
    assert '.replacingOccurrences(of: ",", with: ".")' in braced(rule, rule.index("static func valueToSend("))
    ble = code(read(IOS_BLE))
    send = braced(ble, ble.index("func sendPyroConfig(channels:"))
    assert send.index("guard !PyroTriggerRule.anyRefused(channels) else { return false }") < \
        send.index("sendRawCommand(34, payload: payload)")
    # The whole-profile push sends group by group (ActiveRocketSyncer.send, whose pyro case is the one
    # sendPyroConfig and says whether it went), and says the pyro config did not go, rather than
    # "Profile matches this rocket".
    sync = code(read(IOS_SYNCER))
    group_send = braced(sync, sync.index("static func send(_ group: ConfigGroup"))
    assert "case .pyro: return device.sendPyroConfig(channels: pyroChannels(profile))" in group_send
    assert sync.count("device.sendPyroConfig(") == 1
    push = braced(sync, sync.index("func pushProfileToRocket()"))
    held = push.index("if !pyroSent, let ch = PyroTriggerRule.firstRefused(pyro) { "
                      "syncState = .failed(PyroTriggerRule.notSentText(channel: ch)) return }")
    sent = push.index("for g in ConfigGroup.allCases where !Self.send(g, profile: profile, to: device) { "
                      "if g == .pyro { pyroSent = false } }")
    assert push.index("let pyro = Self.pyroChannels(profile)") < sent < held < push.index("self.syncState = .synced")
    # The offline queue sent at connect (the rockets-and-devices branch) holds a refused pyro config back
    # too: it stays owed and the state says it did not go.
    queue = sync[sync.index("var heldPyroChannel: Int? = nil"):]
    assert queue.index("let held = pending.filter { !Self.send($0, profile: probe, to: device) }") < \
        queue.index("store.update(profile.id) { $0.pendingGroups = held.map(\\.rawValue) }") < \
        queue.index("if let ch = heldPyroChannel { syncState = .failed(PyroTriggerRule.notSentText(channel: ch)) }")


def test_android_never_stores_a_nan_entry_nor_sends_a_refused_config():
    syncer = code(read(KT_SYNCER))
    push = syncer[syncer.index("ConfigGroup.PYRO -> {"):]
    hold = push.index("if (!PyroTriggerRule.anyRefused(channels)) {")
    assert hold < push.index("s.sendCommandFrame(Commands.pyroConfig(channels))") < \
        push.index("s.mirrorPyroConfig(channels)")
    assert syncer.count("Commands.pyroConfig(") == 1
    whole = syncer[syncer.index("public fun pushProfileToRocket()"):]
    held = whole.index("PyroTriggerRule.firstRefused(pyroChannels(profile))?.let { "
                       "_syncState.value = SyncState.Failed(PyroTriggerRule.notSentText(it)) return }")
    assert held < whole.index("_syncState.value = SyncState.Synced")
    # The offline queue sent at connect holds a refused pyro config back, keeps it owed, and says so.
    queue = syncer[syncer.index("var heldPyroChannel: Int? = null"):]
    assert queue.index("heldPyroChannel = PyroTriggerRule.firstRefused(pyroChannels(sendFrom))") < \
        queue.index("st.update(profile.id) { it.copy(pendingGroups = listOf(ConfigGroup.PYRO.name)) }") < \
        queue.index("heldPyroChannel?.let { _syncState.value = SyncState.Failed(PyroTriggerRule.notSentText(it)) }")
    settings = code(read(KT_SETTINGS))
    field = settings[settings.index('NumField(if (isTime) "Delay" else "Altitude"'):]
    field = field[:field.index("Text(")]
    # Not a finite number: nothing stored. A finite one the rocket refuses is stored, and held back by the push.
    assert "toFloatOrNull" not in field and "PyroTriggerRule.entry(s)?.let" in field and "accepts" not in field
    assert ".replace(',', '.')" in read(KT_RULE)
