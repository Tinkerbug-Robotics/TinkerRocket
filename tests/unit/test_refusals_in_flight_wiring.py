"""What the boards refuse in flight or with the pyro arm line up, and the fix the base station keeps (#2157).

GAP-U2, GAP-U18 and C4. The rules are host-tested (tests_cpp/test_ota_veto_policy.cpp, test_bs_log_policy.cpp,
test_bs_last_fix.cpp). TR_BLE_To_APP.cpp and the boards' main.cpp files are not host-built, so this reads the places
where the rules are asked.
"""
import os
import re

IDF = os.path.join(os.path.dirname(__file__), "..", "..", "tinkerrocket-idf")


def code(*path):
    with open(os.path.join(IDF, *path)) as fh:
        text = fh.read()
    text = re.sub(r"/\*.*?\*/", " ", text, flags=re.S)
    text = "\n".join(line.split("//", 1)[0] for line in text.splitlines())
    text = re.sub(r"\s+", " ", text)
    return re.sub(r"\s+\)", ")", re.sub(r"\(\s+", "(", text))


OC = code("projects", "out_computer", "main", "main.cpp")
BS = code("projects", "base_station", "main", "main.cpp")
BLE = code("components", "TR_BLE_To_APP", "TR_BLE_To_APP.cpp")


def between(text, start, end):
    i = text.index(start)
    return text[i:text.index(end, i + len(start))]


# ---- updates ----


def test_both_kinds_of_begin_ask_before_a_session_is_open():
    begin = between(BLE, "void TR_BLE_To_APP::handleOtaBegin(", "void TR_BLE_To_APP::handleOtaFinish(")
    relayed, own = begin[:begin.index("if (target != 0)")], begin[begin.index("if (target != 0)"):]
    assert relayed.index("ota_relay_begin_cb_ ? otaVeto() : nullptr") < relayed.index("ota_relay_active_ = true;")
    assert relayed.index("if (veto)") < relayed.index("else if (ota_relay_begin_cb_)")
    assert own.index("if (const char* veto = otaVeto())") < own.index("ota_session_active_ = true;")
    assert begin.count('sendOtaStatusJSON("verify_failed", veto, 0, nullptr);') == 2


def test_the_finish_asks_again_before_the_boot_partition_changes():
    finish = between(BLE, "void TR_BLE_To_APP::handleOtaFinish()", "void TR_BLE_To_APP::handleOtaAbort()")
    assert finish.index("if (const char* veto = otaVeto())") < finish.index("ota_receiver_.finish()")


def test_the_out_computer_reads_the_flight_the_arm_line_and_its_own_consent():
    veto = between(OC, "static const char* ocOtaVeto(void*) {", "static volatile bool")
    assert "in.inflight_hold = hold.refuse;" in veto
    assert "nsFlagSet(latest_non_sensor.flags, NSF_PYRO_ARMED);" in veto
    assert "in.consent_up = arm_consent_reason != ArmConsentPolicy::Reason::None;" in veto
    assert "return OtaVetoPolicy::token(refusal);" in veto


def test_the_base_station_takes_no_update_with_a_rocket_in_flight():
    veto = between(BS, "static const char* bsOtaVeto(void*) {", "static ")
    assert "if (!freqLockedForRetune()) return nullptr;" in veto
    assert 'return "inflight_refused";' in veto
    assert BS.index("ble_app.setOtaVetoCallback(bsOtaVeto, nullptr);") < BS.index("if (!ble_app.begin())")


# ---- the frequency scan ----


def test_a_scan_asked_for_in_flight_is_refused_and_answered():
    scan = between(BS, "else if (ble_cmd == BLE_BS_CMD_FREQ_SCAN) {", "else if (ble_cmd == ")
    refuse = scan.index("if (freqLockedForRetune()) {")
    assert refuse < scan.index("ble_app.sendStartRefusal(BLE_BS_CMD_FREQ_SCAN, 2);") < scan.index("else if (plen >= 12)")
    assert refuse < scan.index("startNoiseScan(") and refuse < scan.index("startCoordinatedScan(")


# ---- the last fix ----


def test_every_frame_about_a_rocket_can_carry_its_last_fix():
    assert "bs_last_fix::onPacket(tracked_rockets[slot].last_fix, lat_deg, lon_deg, (int)decoded.num_sats, millis());" in BS
    # One place for each: a packet just received, and the repeat every second.
    assert "addLastFix(tracked_rockets[slot].last_fix, ble_telem);" in BS
    assert "addLastFix(tr.last_fix, ble_telem);" in BS
    for key in ('"fla"', '"flo"', '"fag"'):
        assert BLE.count(key) == 1
