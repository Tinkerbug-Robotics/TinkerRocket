"""A servo test, a ground test or a simulation that waited too long on the out computer is not started.

The out computer's loop takes no command while it streams a flight file, so a start sent meanwhile used to run when the
file was over. The rules are in start_command_age_policy.h and cmd_queue_session_policy.h, host-tested in tests_cpp/.
main.cpp is not host-built, so this reads it for the calls. The pyro tests: test_pyro_test_age_wiring.py.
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
RULE = code("projects", "out_computer", "main", "start_command_age_policy.h")
TYPES = code("components", "TR_RocketComputerTypes", "RocketComputerTypes.h")


def between(text, start, end):
    i = text.index(start)
    return text[i:text.index(end, i + len(start))]


BLE_DISPATCH = between(OC, "uint8_t ble_cmd = ble_app.getCommand();", 'extern "C" void app_main(void)')
UPLINK = between(OC, "static void processUplinkCommand(", "static void serviceLoRaUplink() {")


# ---- both ways in ----


def test_no_bluetooth_command_gets_past_the_gate():
    assert OC.count("ble_app.getCommand()") == 1
    gate, rest = BLE_DISPATCH.split("}", 1)
    assert gate.startswith(
        "uint8_t ble_cmd = ble_app.getCommand(); const uint32_t ble_cmd_age_ms = ble_app.getCommandAgeMs(); "
        "if (start_command_gate.refuseBle(ble_cmd, ble_cmd_age_ms)) {")
    # The two chains below go by ble_cmd, so 0 keeps a refused command from both.
    assert gate.rstrip().endswith("ble_cmd = 0;")
    assert rest.lstrip().startswith("if (ble_cmd != 0) {")


def test_no_relayed_command_gets_past_the_gate():
    gate = UPLINK.index("if (start_command_gate.refuseUplink(cmd, age_ms)) {")
    assert UPLINK[gate:].split("}", 1)[0].rstrip().endswith("return;")
    assert gate < UPLINK.index("if (cmd == 1)")
    # A config refused in flight must not open the way for a start.
    assert UPLINK.index("InflightRefusalPolicy::refusedInflight(cmd)") < gate


def test_both_ways_share_one_gate():
    # A simulation whose config was refused on one must not start on the other.
    assert re.findall(r"StartCommandAgePolicy::Gate\b[^;]*;", OC) == ["StartCommandAgePolicy::Gate start_command_gate;"]
    assert OC.count("start_command_gate.") == 2


# ---- the lists ----


def starts_in_the_rule(function):
    number = dict(re.findall(r"constexpr uint8_t (k\w+) = (\d+);", RULE))
    body = between(RULE, f"constexpr bool {function}(uint8_t cmd) {{", "}")
    return {int(number[name]) for name in re.findall(r"cmd == (k\w+)", body)}


def one_shots_queued(chain, var):
    """The commands whose branch queues something that moves, starts or fires (cmdIsOneShotActuating)."""
    one_shot = set(re.findall(r"cmd == (\w+)", between(TYPES, "constexpr bool cmdIsOneShotActuating(uint8_t cmd) {", "}")))
    assert {"SERVO_TEST_PENDING", "GROUND_TEST_START", "SIM_START_CMD"} <= one_shot
    branches = re.split(rf"if \({var} == (\d+)\b", chain)
    return {int(cmd) for cmd, branch in zip(branches[1::2], branches[2::2])
            if one_shot & set(re.findall(r"setPendingCommand(?:WithConfig)?\((\w+)", branch))}


def test_every_command_that_starts_something_is_in_a_rule():
    # A new one has to join, here or with the pyro tests (35, 36). 5 only sets up the start behind it.
    assert one_shots_queued(BLE_DISPATCH, "ble_cmd") == {6, 15, 24, 29, 35, 36}
    assert starts_in_the_rule("isBleStart") == {5, 6, 15, 24, 29}
    assert one_shots_queued(UPLINK, "cmd") == {6, 24, 35, 36}
    assert starts_in_the_rule("isUplinkStart") == {5, 6, 24}


# ---- the queue for the flight computer ----


def test_the_queue_knows_when_it_last_moved():
    serve = OC[OC.index("static void queueOutStatusResponse(bool ready) {"):]
    dropped = serve.index("if (staged != (int)I2C_TX_SIZE) {")
    noted = serve.index("staged_at_ms = millis();")
    # A dropped stage hands nothing to the flight computer, so the queue did not move.
    assert dropped < serve.index("return; }", dropped) < noted < serve.index("cmd_delivery_count++;")
    assert re.findall(r"staged_at_ms = [^;]*;", OC) == ["staged_at_ms = 0;", "staged_at_ms = millis();"]


def test_a_start_that_stood_still_goes_from_the_slot_the_queue_and_the_staged_answer():
    retire = between(OC, "static void retireLateCommands() {", "static bool camera_recording_requested")
    assert ("if (cmdTooLateForFc(pending_out_command, now_ms - serving_arrived_ms, now_ms - staged_at_ms)) {"
            in retire)
    assert "cmdQueueRetireLate(cmd_queue, cmd_queue_head, cmd_queue_count, now_ms, staged_at_ms, dropped," in retire
    back = between(OC, "static void takeBackLateCommand() {", "taken back:")
    assert "if (!cmdTooLateForFc(cmd, now_ms - staged_arrived_ms, now_ms - staged_at_ms)) return;" in back


def test_it_goes_before_the_next_answer_and_on_every_pass():
    serve = between(OC, "static void queueOutStatusResponse(bool ready) {", "const uint8_t cmd = pending_out_command;")
    assert serve.index("retireLateCommands();") < serve.index("if (pending_out_command == 0U)")
    loop = OC[OC.index("static void loop_oc() {"):]
    assert (loop.index("retireLateCommands();") < loop.index("takeBackLateCommand();")
            < loop.index("if (pwr_pin_on) {"))


def test_the_app_is_not_told_that_a_pyro_test_was_refused():
    # The only refusal frame there is. Both apps take one with a command other than 35 for a refused test fire.
    refuse = between(OC, "static void refuseLateCommand(", "static void retireLateCommands() {")
    assert refuse.index("if (PyroTestAgePolicy::isFcPyroTest(late.cmd)) {") < refuse.index("ble_app.")
    gate = BLE_DISPATCH.split("}", 1)[0]
    assert "ble_app." not in gate[gate.index("{"):]
