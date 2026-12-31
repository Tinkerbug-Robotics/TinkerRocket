"""#1708: roll control ("sen") and the gain schedule ("gs") in the readback.

The rule is pure and host-tested (tests_cpp/test_roll_readback_policy.cpp;
the report's layout in test_rocket_computer_types.cpp). It holds only if:
  - the FC puts its live servo_enabled and gain_sched_enabled in the config
    report's roll_ctrl byte, and sends a report when either changes;
  - the OC takes roll_ctrl from a version-6 report of 214 bytes or more, and
    serves nothing of it from a 213-byte one; the policy is included on every
    board (the Beetle's OC builds without the antenna offset);
  - every cmd 14 / cmd 22 the OC relays is staged (enqueued, then marked
    unconfirmed), and the report's handler settles them (the policy's
    settle, with the serving slot and the command still on its way) before
    it compares and re-sends the readback when what it says moves;
  - the queue marks a command as still on its way from its last delivery to
    the poll after the idle gap;
  - the readback's "sen"/"gs" and "sensrc"/"gssrc" come from rollReadback,
    which reads the unconfirmed flag before the report.
Neither main.cpp is host-built, so these tests read the source.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
IDF = os.path.join(ROOT, "tinkerrocket-idf")
FC_CPP = os.path.join(IDF, "projects", "flight_computer", "main", "main.cpp")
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


def test_the_fc_reports_its_live_settings_and_sends_when_they_change():
    src = code(read(FC_CPP))
    build = flat(body(src, "static void buildConfigReport(ConfigReportData &r)"))
    assert "if (servo_enabled) r.roll_ctrl |= (1U << ConfigReportData::RC_SERVO_ENABLED);" in build
    assert "if (gain_sched_enabled) r.roll_ctrl |= (1U << ConfigReportData::RC_GAIN_SCHED);" in build
    for cmd in ("SERVO_CTRL_ENABLE", "SERVO_CTRL_DISABLE", "GAIN_SCHED_ENABLE", "GAIN_SCHED_DISABLE"):
        branch = flat(body(src, "else if (out_pending_command == %s)" % cmd))
        assert "config_report_dirty = true;" in branch, cmd
    # a board with no servo pins refuses the ENABLE, and says so in a report
    enable = flat(body(src, "else if (out_pending_command == SERVO_CTRL_ENABLE)"))
    refused = enable[enable.index("if (!servoPinsValid())"):enable.index("else")]
    assert "config_report_dirty = true;" in refused


def test_the_oc_takes_the_byte_by_the_reports_length():
    raw = code(read(OC_CPP))
    src = flat(raw)
    v6 = src.index("if (ver == ConfigReportData::VERSION && payload_len >= kV6Bytes)")
    v5 = src.index("else if (ver == 5U && payload_len >= kV5Bytes)")
    seg = src[v6:v5]
    # three lengths: without the byte (213), with it (214), and with the rate and tilt terms behind it (222)
    assert "has_roll_ctrl = payload_len >= kV6RollBytes;" in seg
    assert "has_rate_tilt = payload_len >= sizeof(ConfigReportData);" in seg
    assert ("memcpy(&incoming, payload, has_rate_tilt ? sizeof(incoming) "
            ": has_roll_ctrl ? kV6RollBytes : kV6Bytes);") in seg
    assert seg.index("has_roll_ctrl = payload_len") < seg.index("memcpy(")
    assert seg.index("has_rate_tilt = payload_len") < seg.index("memcpy(")
    assert "has_roll_ctrl = true" not in src and "has_rate_tilt = true" not in src, "only the length sets them"
    assert "constexpr size_t kV6Bytes = offsetof(ConfigReportData, roll_ctrl);" in src
    assert "constexpr size_t kV6RollBytes = offsetof(ConfigReportData, rate_tilt);" in src
    assert "fc_config_report_has_roll_ctrl = has_roll_ctrl;" in src
    assert "fc_config_report_has_rate_tilt = has_rate_tilt;" in src
    # the version stays 6, so an OC from before #1708 still reads the report
    types = flat(code(read(os.path.join(IDF, "components", "TR_RocketComputerTypes", "RocketComputerTypes.h"))))
    assert "static constexpr uint8_t VERSION = 6;" in types
    # the policy is included on every board, not only with the antenna offset
    lines = read(OC_CPP).splitlines()
    at = next(i for i, l in enumerate(lines) if '#include "roll_readback_policy.h"' in l)
    depth = 0
    for l in lines[:at]:
        if re.match(r"\s*#\s*if", l):
            depth += 1
        elif re.match(r"\s*#\s*endif", l):
            depth -= 1
    assert depth == 0, "roll_readback_policy.h is included under a conditional"


def test_every_cmd_14_and_22_is_staged():
    src = flat(code(read(OC_CPP)))
    assert src.count("stageRollSetting(ROLL_SET_SERVO, enabled);") == 2        # BLE, LoRa
    assert src.count("stageRollSetting(ROLL_SET_GAIN_SCHED, enabled);") == 2
    for half in ("SERVO_CTRL_ENABLE", "SERVO_CTRL_DISABLE", "GAIN_SCHED_ENABLE", "GAIN_SCHED_DISABLE"):
        assert not re.search(r"setPendingCommand\([^;]*\b%s\b" % half, src), half + " relayed unstaged"
    stage = flat(body(code(read(OC_CPP)), "static void stageRollSetting(RollSettingId id, bool on)"))
    enq = stage.index("setPendingCommand(on ? st.on_cmd : st.off_cmd);")
    mark = stage.index("st.unconfirmed = true;")
    assert enq < stage.index("portENTER_CRITICAL(&cmd_queue_mux);") < mark, "marked after the enqueue"


def test_the_report_settles_then_compares_and_resends():
    src = code(read(OC_CPP))
    handler = flat(src[src.index("if (type == CONFIG_REPORT_MSG)"):])
    was = handler.index("const RollReadback servo_was = rollReadback(ROLL_SET_SERVO);")
    store = handler.index("fc_config_report_has_roll_ctrl = has_roll_ctrl;")
    settle = handler.index("const uint8_t gave_up = settleStagedRoll(incoming.roll_ctrl);")
    now = handler.index("const RollReadback servo_now = rollReadback(ROLL_SET_SERVO);")
    dirty = handler.index("if (servo_now.on != servo_was.on || servo_now.from_fc != servo_was.from_fc || "
                          "gs_now.on != gs_was.on || gs_now.from_fc != gs_was.from_fc) "
                          "config_readback_dirty = true;", now)
    assert was < store < settle < now < dirty
    assert handler.index("if (has_roll_ctrl)") < settle
    fn = flat(body(src, "static uint8_t settleStagedRoll(uint8_t reported)"))
    assert ("RollReadbackPolicy::settle(roll_stage[id], reported, cmd_queue, cmd_queue_head, "
            "cmd_queue_count, pending_out_command, retiring_out_command) "
            "== RollReadbackPolicy::Settle::GAVE_UP") in fn
    assert fn.index("portENTER_CRITICAL(&cmd_queue_mux);") < fn.index("RollReadbackPolicy::settle(")


def test_a_command_is_on_its_way_until_the_poll_after_the_idle_gap():
    src = code(read(OC_CPP))
    fn = flat(body(src, "static void queueOutStatusResponse(bool ready)"))
    gap = fn.index("if (cmd_idle_gap_pending) { cmd_idle_gap_pending = false; } else {")
    clear = fn.index("retiring_out_command = 0U;", gap)
    assert clear < fn.index("portENTER_CRITICAL(&cmd_queue_mux);", gap)
    mark = fn.index("retiring_out_command = cmd;")
    assert mark < fn.index("pending_out_command = 0U;", mark), "marked before the slot clears"
    assert fn.count("retiring_out_command = ") == 2


def test_the_readback_serves_roll_readback():
    src = code(read(OC_CPP))
    cfg = flat(body(src, "static void sendCurrentConfig()"))
    assert "const RollReadback rb_servo = rollReadback(ROLL_SET_SERVO);" in cfg
    assert "const RollReadback rb_gs = rollReadback(ROLL_SET_GAIN_SCHED);" in cfg
    assert 'j += ",\\"sen\\":"; j += rb_servo.on ? "true" : "false";' in cfg
    assert 'j += ",\\"sensrc\\":"; j += rb_servo.from_fc ? "\\"fc\\"" : "\\"oc\\"";' in cfg
    assert 'j += ",\\"gs\\":"; j += rb_gs.on ? "true" : "false";' in cfg
    assert 'j += ",\\"gssrc\\":"; j += rb_gs.from_fc ? "\\"fc\\"" : "\\"oc\\"";' in cfg
    rb = flat(body(src, "static RollReadback rollReadback(RollSettingId id)"))
    assert rb.index("in.staged_unconfirmed = rollUnconfirmed(id);") < rb.index("snapshotConfigReport(")
    # has_roll in the roll slot (the 7th), not the pyro-ascent slot before it
    assert "snapshotConfigReport(&valid, nullptr, nullptr, nullptr, nullptr, nullptr, &has_roll);" in rb
    sig = flat(src[src.index("static inline ConfigReportData snapshotConfigReport("):])
    sig = sig[:sig.index(")")]
    assert sig.endswith("bool* has_pyro_ascent_out = nullptr, bool* has_roll_ctrl_out = nullptr, "
                        "bool* has_rate_tilt_out = nullptr"), sig
    assert "rb.from_fc = RollReadbackPolicy::serveFc(in);" in rb
    assert "in.rail_on = pwr_pin_on;" in rb


def test_each_setting_reads_its_own_bit_and_cache():
    src = flat(code(read(OC_CPP)))
    assert ('{SERVO_CTRL_ENABLE, SERVO_CTRL_DISABLE, ConfigReportData::RC_SERVO_ENABLED, '
            '"roll control", false, false}') in src
    assert ('{GAIN_SCHED_ENABLE, GAIN_SCHED_DISABLE, ConfigReportData::RC_GAIN_SCHED, '
            '"gain schedule", false, false}') in src
    assert "enum RollSettingId : uint8_t { ROLL_SET_SERVO = 0, ROLL_SET_GAIN_SCHED = 1, ROLL_SET_COUNT = 2 };" in src
    rb = flat(body(code(read(OC_CPP)), "static RollReadback rollReadback(RollSettingId id)"))
    assert "const bool cache = (id == ROLL_SET_SERVO) ? cfg_servo_enabled : cfg_gain_sched;" in rb
    assert "rb.on = rb.from_fc ? RollReadbackPolicy::reportedOn(r.roll_ctrl, roll_stage[id].bit) : cache;" in rb
