"""#1727 and #1708: how the FC and OC main.cpp use the roll-command rules.

The rules are pure and host-tested (tests_cpp/test_pid_config_gate.cpp,
test_roll_tuning_bounds.cpp, test_cmd_queue_dedupe_policy.cpp; the servo
driver's neutral for a non-finite command in test_servo_control.cpp). They hold
only if:
  - #1727: the FC asks PidConfigGate.h before it applies or saves a PID config
    frame, and before it applies the PID gains it loads from NVS at boot; the
    boot loads every roll and flight stabilization tuning value through the bounds its
    config frame uses (roll_tuning_bounds.h); the OC relays, caches and loads
    back only a PID config the FC would take, and its cache starts from the
    FC's compiled gains;
  - #1708: the OC queue takes an on/off setting's queued tap out and appends
    the new one, and refuses a camera start while a power-off or reboot waits
    for the camera to close its file (a start would otherwise replace their
    stop).
Neither main.cpp is host-built, so these tests read the source.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
IDF = os.path.join(ROOT, "tinkerrocket-idf")
FC_CPP = os.path.join(IDF, "projects", "flight_computer", "main", "main.cpp")
FC_CONFIG = os.path.join(IDF, "projects", "flight_computer", "main", "config.h")
OC_CPP = os.path.join(IDF, "projects", "out_computer", "main", "main.cpp")


def read(path):
    with open(path) as fh:
        return fh.read()


def code(src):
    src = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
    return re.sub(r"//[^\n]*", "", src)


def flat(s):
    return re.sub(r"\s+", " ", s).strip()


def body(src, signature, start=0):
    """The braced body that follows `signature` (braces matched)."""
    i = src.index(signature, start)
    j = src.index("{", i)
    depth = 0
    for k in range(j, len(src)):
        if src[k] == "{":
            depth += 1
        elif src[k] == "}":
            depth -= 1
            if depth == 0:
                return src[j + 1:k]
    raise AssertionError("unbalanced " + signature)


# ---------------------------------------------------------------- FC, #1727

def test_the_fc_pid_frame_is_gated_before_it_is_applied_or_saved():
    src = code(read(FC_CPP))
    branch = flat(body(src, "else if (out_pending_command == PID_CONFIG_PENDING)"))
    gate = branch.index("const PidConfigRc pid_rc = pidConfigRc(cfg.kp, cfg.ki, cfg.kd, cfg.min_cmd, cfg.max_cmd);")
    refuse = branch.index("if (pid_rc != PID_CONFIG_OK)")
    apply_ = branch.index("applyRollPidGains(cfg.kp, cfg.ki, cfg.kd, cfg.min_cmd, cfg.max_cmd);")
    save = branch.index('prefs.putFloat("kp", cfg.kp);')
    assert gate < refuse < apply_ < save
    # the apply and the save sit in the else of the refusal
    refused = branch[refuse:branch.index("else", refuse)]
    assert "applyRollPidGains" not in refused and "putFloat" not in refused
    # and no other path applies roll PID gains
    assert flat(src).count("applyRollPidGains(") == 3   # the definition, the frame, the boot load


def test_the_fc_boot_load_gates_the_stored_pid_gains():
    src = code(read(FC_CPP))
    blk = flat(body(src, 'if (prefs.isKey("kp"))'))
    gate = blk.index("const PidConfigRc pid_rc = pidConfigRc(kp, ki, kd, mincmd, maxcmd);")
    ok = blk.index("if (pid_rc == PID_CONFIG_OK)")
    apply_ = blk.index("applyRollPidGains(kp, ki, kd, mincmd, maxcmd);")
    assert gate < ok < apply_
    assert apply_ < blk.index("else")


def test_the_fc_boot_loads_every_tuning_value_through_its_frames_bounds():
    src = flat(code(read(FC_CPP)))
    want = {
        "rcap": "rateCapOk", "kpang": "kpAngleOk", "iwind": "integralSepOk",
        "gng": "navGainOk", "gma": "maxAccelOk", "gaf": "accelToFinOk",
        "gmf": "maxFinOk", "gms": "minSpeedOk", "gkp": "kpPosOk", "gkd": "kdVelOk",
    }
    for key, pred in want.items():
        assert re.search(r'nvsTuning\(prefs, "%s", config::\w+, ?roll_tuning::%s\)' % (key, pred), src), key
        assert 'prefs.getFloat("%s"' % key not in src, key + " still read unchecked"
    helper = flat(body(code(read(FC_CPP)), "static float nvsTuning("))
    assert helper.startswith("const float v = p.getFloat(key, dflt); if (ok(v)) return v;")
    assert helper.endswith("return dflt;")


def test_the_fc_config_frames_use_the_same_bounds():
    src = code(read(FC_CPP))
    roll = flat(body(src, "else if (out_pending_command == ROLL_CTRL_CONFIG_PENDING)"))
    for call in ("roll_tuning::rateCapOk(rc.kp_angle_rate_cap_dps)",
                 "roll_tuning::kpAngleOk(rc.kp_angle)",
                 "roll_tuning::integralSepOk(rc.integral_sep_threshold_dps)"):
        assert call in roll, call
    guid = flat(body(src, "else if (out_pending_command == FLIGHT_STABILIZATION_CONFIG_PENDING)"))
    for call in ("roll_tuning::navGainOk(g.nav_gain)", "roll_tuning::maxAccelOk(g.max_accel_mps2)",
                 "roll_tuning::accelToFinOk(g.accel_to_fin_deg)", "roll_tuning::maxFinOk(g.max_fin_deg)",
                 "roll_tuning::minSpeedOk(g.min_speed_mps)", "roll_tuning::kpPosOk(g.kp_pos_per_s2)",
                 "roll_tuning::kdVelOk(g.kd_vel_per_s)"):
        assert call in guid, call


# ---------------------------------------------------------------- OC, #1727

def test_the_oc_relays_and_caches_only_a_pid_config_the_fc_would_take():
    src = code(read(OC_CPP))
    fn = flat(body(src, "static bool cachePIDConfig(const uint8_t* payload, size_t len)"))
    gate = fn.index("const PidConfigRc rc = pidConfigRc(pc.kp, pc.ki, pc.kd, pc.min_cmd, pc.max_cmd);")
    refuse = fn.index("if (rc != PID_CONFIG_OK)")
    ret = fn.index("return false;", refuse)
    assign = fn.index("cfg_pid_kp = pc.kp;")
    save = fn.index('prefs.putFloat("kp", pc.kp);')
    assert gate < refuse < ret < assign < save
    assert fn.endswith("return true;")
    whole = flat(src)
    # both cmd-13 paths relay only what was cached
    relays = [m.start() for m in re.finditer(
        r"setPendingCommandWithConfig\(PID_CONFIG_PENDING, PID_CONFIG_MSG, payload, 20\);", whole)]
    assert len(relays) == 2, relays
    for at in relays:
        before = whole[max(0, at - 200):at]
        assert re.search(r"if \(cachePIDConfig\(payload, (payload_len|plen)\)\) \{ $", before), before
    # BLE: a refusal sends the readback again
    ble_at = [a for a in relays if "cachePIDConfig(payload, plen)" in whole[a - 200:a]]
    assert len(ble_at) == 1
    assert "else { config_readback_dirty = true; }" in whole[ble_at[0]:ble_at[0] + 400]
    load = flat(body(src, "static void loadPidCache()"))
    assert load.index("const PidConfigRc rc = pidConfigRc(kp, ki, kd, mn, mx);") < load.index("cfg_pid_kp = kp;")
    assert load.index("if (rc == PID_CONFIG_OK)") < load.index("cfg_pid_kp = kp;")
    # both boot paths go through it; nothing else reads the cached gains
    whole = flat(src)
    assert whole.count("loadPidCache();") == 2
    assert whole.count('prefs.getFloat("kp"') == 1


def test_the_oc_pid_cache_starts_from_the_fcs_compiled_gains():
    cfg = flat(code(read(FC_CONFIG)))
    oc = flat(code(read(OC_CPP)))
    for fc_name, oc_name in (("KP", "cfg_pid_kp"), ("KI", "cfg_pid_ki"), ("KD", "cfg_pid_kd"),
                             ("MIN_CMD", "cfg_pid_min"), ("MAX_CMD", "cfg_pid_max")):
        fc = re.search(r"static constexpr float %s = (-?[0-9.]+)f;" % fc_name, cfg)
        ocv = re.search(r"static float %s = (-?[0-9.]+)f;" % oc_name, oc)
        assert fc and ocv, fc_name
        assert float(fc.group(1)) == float(ocv.group(1)), (fc_name, fc.group(1), ocv.group(1))


# ---------------------------------------------------------------- OC, #1708

def test_an_on_off_tap_takes_the_queued_one_out_and_goes_last():
    src = code(read(OC_CPP))
    fn = flat(body(src, "static void setPendingCommandWithConfig("))
    match = fn.index("if (cmdQueueSameOperation(q.cmd, q_sel, entry.cmd, entry_sel))")
    pair = fn.index("if (cmdQueueIsOnOffSetting(entry.cmd)) { "
                    "cmdQueueRemoveAt(cmd_queue, cmd_queue_head, cmd_queue_count, i); break; }", match)
    inplace = fn.index("q.cfg_type = entry.cfg_type;", match)
    assert match < pair < inplace
    # after the scan: admitted, then appended at the tail (no pair is front-priority)
    append = fn.index("cmd_queue[(cmd_queue_head + cmd_queue_count) % CMD_QUEUE_DEPTH] = entry;")
    assert fn.index("if (!cmdQueueAdmits(cmd, cmd_queue_count, CMD_QUEUE_DEPTH))") < append
    assert pair < append


def test_a_camera_start_waits_out_a_camera_closing_power_off_or_reboot():
    src = code(read(OC_CPP))
    definition = re.search(r"static bool cameraCloseHeld\(\)\s*\{", src).start()   # not the declaration
    held = flat(body(src, "static bool cameraCloseHeld()", definition))
    assert held == "return power_off_after_camera || ota_camera_hold;"
    whole = flat(src)
    # each camera command handler refuses a start first, then queues
    sites = [m.start() for m in re.finditer(r"setPendingCommand\(want_on \? CAMERA_START : CAMERA_STOP\);", whole)]
    assert len(sites) == 2, sites
    for site in sites:
        before = whole[max(0, site - 900):site]
        assert "else if (want_on && cameraCloseHeld())" in before or \
            "if (want_on && cameraCloseHeld())" in before, before[-300:]
        refuse = before.rindex("cameraCloseHeld())")
        assert "want_on != camera_recording_requested" in before[refuse:], "the refusal comes first"
