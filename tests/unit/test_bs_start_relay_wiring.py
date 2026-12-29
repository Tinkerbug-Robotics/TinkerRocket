"""The base station sends no servo test or simulation late, and loses no stop of one.

The rules are in bs_start_relay.h and bs_uplink_queue.h, host-tested in tests_cpp/. main.cpp is not host-built, so this
reads it for the calls. The rocket's own limit: test_start_command_age_wiring.py. The pyro tests:
test_pyro_test_age_wiring.py.
"""
import os
import re

MAIN = os.path.join(os.path.dirname(__file__), "..", "..", "tinkerrocket-idf", "projects", "base_station", "main", "main.cpp")


def code(path):
    with open(path) as fh:
        text = fh.read()
    text = re.sub(r"/\*.*?\*/", " ", text, flags=re.S)
    text = "\n".join(line.split("//", 1)[0] for line in text.splitlines())
    text = re.sub(r"\s+", " ", text)
    return re.sub(r"\s+\)", ")", re.sub(r"\(\s+", "(", text))


BS = code(MAIN)


def between(text, start, end):
    i = text.index(start)
    return text[i:text.index(end, i + len(start))]


BUILD = between(BS, "static bool buildUplinkPacket(", "static void popUplinkHead() {")
SERVICE = BS[BS.index("static void serviceUplink() {"):]


# ---- into the queue ----


def test_every_start_comes_with_the_time_it_has_waited():
    calls = {int(cmd): args for cmd, args in re.findall(r"buildUplinkPacket\((\d+), ([^;]*)\);", BS)}
    for cmd in (5, 6, 24):
        assert calls[cmd].endswith("focusTargetRid(), config::UPLINK_RETRIES, ble_app.getCommandAgeMs()"), cmd
    # The ones an app wraps for a rocket (command 50), which is how both send a simulation.
    relay = between(BS, "else if (ble_cmd == BLE_BS_CMD_RELAY_TO_ROCKET) {", "else if (ble_cmd == BLE_BS_CMD_FREQ_SCAN)")
    assert relay.index("const uint32_t age_ms = ble_app.getCommandAgeMs();") < relay.index(
        "buildUplinkPacket(inner_cmd, inner_payload, inner_len, target_rid, config::UPLINK_RETRIES, age_ms);")


def test_every_command_passes_the_rules_on_its_way_in():
    assert BS.count("uplink_q.push(") == 1
    steps = [
        "if (bs_start_relay::refuseOnArrival(sim_gate, cmd, target_rid, age_ms)) {",
        "return false;",
        # Before the older ones are taken out: a queue that only held those is not idle, so the next transmission
        # keeps its distance from the last.
        "const bool was_idle = uplink_q.empty();",
        "if (payload_len <= bs_uplink_queue::kMaxPayload && "
        "bs_start_relay::takeOut(uplink_q, sim_gate, cmd, target_rid)) { startUplinkHead(); }",
        "if (bs_start_relay::renewStop(uplink_q, cmd, target_rid, retries)) {",
        "return true;",
        "const auto res = uplink_q.push(",
        "sim_gate.offered(cmd, target_rid, res == bs_uplink_queue::PushResult::Queued);",
        "switch (res)",
    ]
    at = 0
    for step in steps:
        at = BUILD.index(step, at) + len(step)


# ---- out of the queue ----


def test_a_config_that_leaves_the_queue_is_noted():
    assert BS.count("uplink_q.pop();") == 1
    assert "sim_gate.leaves(*tx); uplink_q.pop();" in between(BS, "static void popUplinkHead() {", "startUplinkHead();")
    # The other way out takes a pyro test, a start, or what a rocket in flight refuses.
    assert BS.count("uplink_q.removeAt(") == 3
    assert "uplink_q.removeAt(" in between(BS, "static void dropOldPyroTests() {", "static void dropLateStarts() {")


def test_a_late_start_is_dropped_before_the_next_transmission():
    assert BS.count("dropLateStarts();") == 1
    assert SERVICE.index("dropLateStarts();") < SERVICE.index("uplink_q.head();") < SERVICE.index("lora_comms.send(")
    drop = between(BS, "static void dropLateStarts() {", "static void dropRefusedInFlight(")
    assert ("(i = bs_start_relay::firstToDrop(uplink_q, sim_gate, now, uplink_moved_ms)) < uplink_q.size();" in drop)
    assert "if (i == 0) popUplinkHead(); else { sim_gate.leaves(e); uplink_q.removeAt(i); }" in drop
    # Not the pyro tests' message (0xCE): both apps take one with a command other than 35 for a refused test fire.
    assert "sendPyroTestRefusal" not in drop and "sendPyroTestRefusal" not in BUILD


def test_the_queue_knows_when_it_last_moved():
    assert re.findall(r"uplink_moved_ms = [^;]*;", BS) == [
        "uplink_moved_ms = 0;",
        "uplink_moved_ms = now;",
        "uplink_moved_ms = moved_before;",
        "uplink_moved_ms = now;",
    ]
    # A scan, the radio and the region's airtime hold the queue still. The waits behind them are for the rockets' own
    # frames, the pace of a healthy link, unless the radio failed the last time.
    moved = SERVICE.index("if (!uplink_tx_failed) uplink_moved_ms = now;")
    assert SERVICE.index("bs_uplink_policy::mayTransmitUplink(") < SERVICE.index("bsRegionTxVerdict(") < moved
    trying = SERVICE.index("uplink_tx_failed = true;")
    for wait in ("if (plan.hold) {", "if (!go) {", "if (lora_comms.rxFrameInProgress()) {"):
        assert moved < SERVICE.index(wait) < trying
    # But a rocket that takes no listening turns now (LoraHopSchedule.h: in flight) is no such wait: the queue has stood
    # still, so a start is too late for it when it lands. Only there, and before anything is sent.
    before = SERVICE.index("const uint32_t moved_before = uplink_moved_ms;")
    assert before < moved
    hold = SERVICE[SERVICE.index("if (plan.hold) {"):SERVICE.index("if (!go) {")]
    no_turns = hold[hold.index("if (plan.no_turns) {"):hold.index("return;")]
    assert "uplink_moved_ms = moved_before;" in no_turns
    # What the rocket refuses in flight goes then, wherever it waits in the queue.
    assert BS.count("dropRefusedInFlight(") == 2
    assert ("const TrackedRocket& held = tracked_rockets[plan.idx]; "
            "if (held.last_data.rocket_state == INFLIGHT) dropRefusedInFlight(held.rocket_id);") in no_turns
    drop = between(BS, "static void dropRefusedInFlight(uint8_t rid) {", "static uint32_t chanKey(")
    assert "(i = bs_start_relay::firstToDropInFlight(uplink_q, rid)) < uplink_q.size();" in drop
    assert "if (i == 0) popUplinkHead(); else { sim_gate.leaves(e); uplink_q.removeAt(i); }" in drop
    # Whatever fails from there on, only a transmission ends it.
    send = SERVICE.index("if (lora_comms.send(tx->buf, tx->len)) {")
    assert trying < SERVICE.index("if (!hopTxRetune(plan)) {") < SERVICE.index("lora_comms.reconfigure(") < send
    assert "uplink_moved_ms = now; uplink_tx_failed = false;" in SERVICE[send:].split("else {", 1)[0]
    assert re.findall(r"uplink_tx_failed = (\w+);", BS) == ["false", "true", "false"]
