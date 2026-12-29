"""A board with an owner answers only a phone that has the owner's code (#2157).

The rules are in OwnerGate.h, host-tested in tests_cpp/test_owner_gate.cpp. TR_BLE_To_APP.cpp and the boards'
main.cpp files are not host-built, so this reads them: every way in and every way out has to pass the gate.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
IDF = os.path.join(ROOT, "tinkerrocket-idf")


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
BLE_H = code("components", "TR_BLE_To_APP", "TR_BLE_To_APP.h")
GATE = code("components", "TR_BLE_To_APP", "OwnerGate.h")


def between(text, start, end):
    i = text.index(start)
    return text[i:text.index(end, i + len(start))]


# ---- the ways in ----


def test_a_command_meets_the_gate_before_anything_else_looks_at_it():
    write = between(BLE, "void TR_BLE_To_APP::onCommandWrite(", "cmd_ring_.push(")
    gate = write.index("switch (owner_gate_.admit(cmd))")
    assert gate < write.index("if (cmd == 2")
    before = write[:gate]
    assert "cmd ==" not in before
    refuse = between(write, "case tr_owner::Gate::Write::Refuse:", "}")
    assert "return;" in refuse


def test_file_transfer_writes_meet_it_too():
    write = between(BLE, "else if (attr_handle == self->file_transfer_val_handle_)", "self->onFileTransferWrite(")
    assert write.index("if (!self->owner_gate_.open()) return 0;") < write.index("ble_hs_mbuf_to_flat(")


def test_there_is_no_third_way_in():
    access = between(BLE, "int TR_BLE_To_APP::gatt_svc_access_cb(", "default:")
    assert access.count("attr_handle ==") == 2
    assert BLE.count("->onCommandWrite(") == 1
    assert BLE.count("->onFileTransferWrite(") == 1


# ---- the ways out ----


def test_only_three_places_hand_a_frame_to_the_stack():
    # notify_data (behind the gate), the hello (the one frame a closed link gets) and the download's abort.
    assert BLE.count("ble_gatts_notify_custom(") == 3
    assert "ble_gatts_indicate" not in BLE and "ble_gatts_chr_updated" not in BLE
    for board in (OC, BS):
        assert "ble_gatts_" not in board


def test_the_sender_asks_the_gate_at_every_try():
    body = between(BLE, "static int notify_data(", "void TR_BLE_To_APP::sendTelemetry(")
    loop = body.index("for (int attempt = 0;")
    ask = body.index("if (!TR_BLE_To_APP::phoneMayHear()) return BLE_HS_ENOTCONN;")
    assert loop < ask < body.index("ble_gatts_notify_custom(")
    assert "s_instance_->phone_open_" in between(BLE_H, "static bool phoneMayHear()", "}")


def test_every_sender_goes_by_the_open_link_and_not_by_the_raw_one():
    senders = BLE[BLE.index("void TR_BLE_To_APP::sendTelemetry("):]
    assert "device_connected_" not in senders
    names = re.findall(r"(?:void|bool) TR_BLE_To_APP::((?:send|trySend)\w+)\(", senders)
    assert len(names) >= 18
    for name in names:
        body = senders[senders.index(f"TR_BLE_To_APP::{name}("):][:700]
        assert "!phone_open_" in body, name


def test_the_boards_see_only_a_phone_that_got_in():
    assert "bool TR_BLE_To_APP::isConnected() const { return phone_open_; }" in BLE
    assert "return phone_open_ && effectiveMtu() > 23 && telem_notify_subscribed_;" in BLE_H


# ---- the link ----


def test_a_link_starts_as_the_gate_says_and_ends_closed():
    on = between(BLE, "void TR_BLE_To_APP::onConnect(", "void TR_BLE_To_APP::")
    assert (on.index("esp_fill_random(nonce, sizeof(nonce));") < on.index("owner_gate_.connect(nonce);")
            < on.index("phone_open_ = owner_gate_.open();"))
    off = between(BLE, "void TR_BLE_To_APP::onDisconnect(", "startAdvertising();")
    assert off.index("phone_open_ = false;") < off.index("device_connected_ = false;")
    assert "owner_gate_.disconnect();" in off


def test_the_hello_goes_out_when_the_app_subscribes():
    sub = between(BLE, "case BLE_GAP_EVENT_SUBSCRIBE:", "break;")
    assert re.search(r"file_ops_val_handle_ && event->subscribe\.cur_notify\) self->sendHello\(\);", sub)


def test_a_wrong_code_and_no_code_both_end_the_link():
    assert 'case Gate::Proof::Wrong: dropLink("wrong code");' in BLE
    service = between(BLE, "void TR_BLE_To_APP::serviceOwner()", "if (owner_stored_busy_) return;")
    assert "device_connected_ && !phone_open_" in service and "dropLink(" in service
    assert "serviceOwner();" in between(BLE, "void TR_BLE_To_APP::loop()", "void TR_BLE_To_APP::logStatus(")


# ---- naming an owner ----


def test_an_owner_is_written_and_read_back_before_the_gate_takes_it():
    # The host task asks, the loop task writes, the host task changes the gate.
    assert BLE.count("owner_gate_.setOwner(") == 1 and BLE.count("owner_gate_.removeOwner(") == 1
    stored = between(BLE, "void TR_BLE_To_APP::onOwnerStored()", "sendHello();")
    assert stored.index("if (!done.ok)") < stored.index("owner_gate_.setOwner(done.key);")
    store = between(BLE, "bool TR_BLE_To_APP::storeOwner(", "void TR_BLE_To_APP::")
    assert store.index("store.putBytes(") < store.index("readOwnerRecord(back)")


def test_no_owner_change_is_written_in_flight():
    store = between(BLE, "bool TR_BLE_To_APP::storeOwner(", "void TR_BLE_To_APP::")
    assert store.index("if (!otaSelfFlashPermitted())") < store.index("store.begin(")
    assert "ble_app.setOtaPermitCallback(ocOtaSelfFlashPermitted, nullptr);" in OC


def test_the_event_is_made_after_the_stack_that_holds_it():
    # Before nimble_port_init() there is no pool for it, and the board would not start.
    begin = between(BLE, "bool TR_BLE_To_APP::begin()", "nimble_port_freertos_init(")
    assert begin.index("nimble_port_init()") < begin.index("ble_npl_event_init(")


def test_the_key_is_never_printed():
    for text in (BLE, GATE):
        for call in re.findall(r"ESP_LOG\w\([^;]*;", text):
            assert not re.search(r"\bkey_?\b|\.key|nonce|\brec\b", call), call


# ---- what goes by a connected phone ----


def test_new_firmware_is_confirmed_only_with_a_phone_that_got_in():
    # An image whose owner check is broken must not confirm itself: the old one has to come back.
    calls = [m.start() for m in re.finditer(r"maybeMarkOtaValid\(\)", BS)]
    assert len(calls) == 3   # its definition and two uses
    assert BS.count("if (ble_app.isConnected()) maybeMarkOtaValid();") == 1
    push = between(BS, "if (ble_app.isConnected()) { TR_BLE_To_APP::TelemetryData ble_telem = {};", "now_bs")
    assert "maybeMarkOtaValid();" in push
    assert "if (ble_app.isConnected() && maybeMarkOtaValid())" in OC


def test_the_numbers_are_the_components_own():
    numbers = {name: int(value) for name, value in re.findall(r"uint8_t (kCmd\w+) = (\d+);", GATE)}
    assert numbers == {"kCmdProof": 89, "kCmdSetOwner": 90, "kCmdRemoveOwner": 91}
    for board in (OC, BS):
        for number in numbers.values():
            assert not re.search(rf"ble_cmd == {number}\b", board)


def test_the_hellos_marker_is_nobody_elses():
    # The frames on file ops share their first byte's space, and no tool checks it.
    assert "kHelloMarker = 0xD7;" in GATE
    assert "0xD7" not in BLE
