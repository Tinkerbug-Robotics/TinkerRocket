"""A pyro continuity test or test fire that waited too long is refused, wherever it waited.

The out computer's loop takes no command while it streams a flight file, so a test fire sent meanwhile used to run
when the file was over. The rules are in PyroTestAgePolicy.h, BleCommandRing.h and cmd_queue_session_policy.h,
host-tested in tests_cpp/. The boards' main.cpp files are not host-built, so this reads them for the calls.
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
FC = code("projects", "flight_computer", "main", "main.cpp")
BS = code("projects", "base_station", "main", "main.cpp")
BLE = code("components", "TR_BLE_To_APP", "TR_BLE_To_APP.cpp")


def between(text, start, end):
    i = text.index(start)
    return text[i:text.index(end, i + len(start))]


# ---- the out computer: Bluetooth ----


def test_a_command_is_stamped_when_it_arrives_not_when_it_is_taken():
    write = between(BLE, "void TR_BLE_To_APP::onCommandWrite(", "cmd_ring_.push(")
    assert "entry.arrived_ms = millis();" in write


def test_the_out_computer_refuses_an_old_test_before_anything_else():
    for cmd, end in ((35, "else if (ble_cmd == 36)"), (36, "else if (ble_cmd == 40)")):
        handler = between(OC, f"else if (ble_cmd == {cmd})", end)
        age = handler.index("const uint32_t age_ms = ble_app.getCommandAgeMs();")
        refuse = handler.index(f"else if (PyroTestAgePolicy::refuseOnArrival({cmd}, age_ms)) {{")
        answer = handler.index(f"ble_app.sendPyroTestRefusal({cmd}, ch, PyroTestAgePolicy::kRefusalTooOld);")
        assert age < refuse < answer
        assert answer < handler.index("inflightHold().refuse") < handler.index("setPendingCommandWithConfig(")


def test_every_pyro_test_enters_the_queue_with_the_time_it_has_waited():
    calls = re.findall(r"setPendingCommandWithConfig\(PYRO_(?:FIRE|CONT)_TEST,[^;]*;", OC)
    assert len(calls) == 4   # Bluetooth and LoRa, two commands each
    for call in calls:
        assert call.endswith("&ch, 1, age_ms);"), call


# ---- the out computer: the queue for the flight computer ----


def test_the_queue_keeps_the_arrival_time():
    enqueue = between(OC, "static void setPendingCommandWithConfig(", "static void setPendingCommand(uint8_t cmd)")
    assert "entry.arrived_ms = millis() - age_ms;" in enqueue
    assert "q.arrived_ms = entry.arrived_ms;" in enqueue   # a repeated tap takes the queued one's place
    serve = between(OC, "static void queueOutStatusResponse(bool ready) {", "const uint8_t cmd = pending_out_command;")
    assert "serving_arrived_ms = q.arrived_ms;" in serve


def test_an_old_test_is_retired_before_every_answer_and_on_every_pass():
    serve = between(OC, "static void queueOutStatusResponse(bool ready) {", "const uint8_t cmd = pending_out_command;")
    assert serve.index("retireStalePyroTests();") < serve.index("if (pending_out_command == 0U)")
    loop = OC[OC.index("static void loop_oc() {"):]
    assert (loop.index("retireStalePyroTests();") < loop.index("takeBackStalePyroTest();")
            < loop.index("if (pwr_pin_on) {"))


def test_a_staged_test_the_flight_computer_did_not_fetch_is_taken_back():
    back = between(OC, "static void takeBackStalePyroTest() {", "taken back:")
    # Too old by the staged command's own arrival, whatever is in the serving slot now.
    assert ("const uint8_t cmd = staged_out_command; if (!PyroTestAgePolicy::refuseInFcQueue(cmd, "
            "millis() - staged_arrived_ms)) return;") in back
    # The new answer carries no command: it must not hand out the next one, which no query asked for.
    assert ("if (pending_out_command == 0U) cmd_idle_gap_pending = true; queueOutStatusResponse(true);") in back


def test_the_out_computer_knows_what_is_staged():
    serve = OC[OC.index("static void queueOutStatusResponse(bool ready) {"):]
    dropped = serve.index("if (staged != (int)I2C_TX_SIZE) {")
    noted = serve.index("staged_out_command = cmd; staged_arrived_ms = serving_arrived_ms;")
    # A dropped stage leaves the old answer where it is.
    assert dropped < serve.index("return; }", dropped) < noted < serve.index("cmd_delivery_count++;")
    # A snapshot takes the place of the staged answer. Every other way to stage one would need the same.
    stages = re.findall(r"[^;{}]*i2c_interface\.writeToSlave\([^;]*;", OC)
    assert len(stages) == 3
    snapshots = [s.strip() for s in stages if "tx_buf" not in s]
    assert len(snapshots) == 2
    for s in snapshots:
        assert re.fullmatch(r"(?:case SnapshotAnswerPolicy::Reply::Serve: )?"
                            r"if \(i2c_interface\.writeToSlave\(.*, 0\) > 0\) staged_out_command = 0U;", s), s


def test_the_clock_is_read_inside_the_lock():
    # An entry another task queued between the two would be newer than now, and look 49 days old.
    retire = between(OC, "static void retireStalePyroTests() {", "static bool camera_recording_requested")
    lock = retire.index("portENTER_CRITICAL(&cmd_queue_mux);")
    clock = retire.index("const uint32_t now_ms = millis();")
    unlock = retire.index("portEXIT_CRITICAL(&cmd_queue_mux);")
    assert lock < clock < retire.index("PyroTestAgePolicy::refuseInFcQueue(pending_out_command, "
                                       "now_ms - serving_arrived_ms)") < unlock
    assert clock < retire.index("cmdQueueRetireStalePyroTests(") < unlock
    # Nothing slow, and no Bluetooth, under the lock.
    assert "ESP_LOG" not in retire[lock:unlock] and "refuseOldPyroTest" not in retire[lock:unlock]


def test_the_app_hears_of_a_test_the_flight_computer_never_got():
    refuse = between(OC, "static void refuseOldPyroTest(", "static void retireStalePyroTests() {")
    assert ("ble_app.sendPyroTestRefusal(PyroTestAgePolicy::bleCmdOf(test.cmd), test.sel, "
            "PyroTestAgePolicy::kRefusalTooOld);") in refuse
    # Not of one that was staged: the flight computer may have run it.
    retire = between(OC, "static void retireStalePyroTests() {", "static bool camera_recording_requested")
    staged = between(retire, "if (serving.cmd != 0U && serving_staged > 0U) {", "}")
    assert "refuseOldPyroTest" not in staged
    assert "} else if (serving.cmd != 0U) { refuseOldPyroTest(serving); }" in retire


# ---- the out computer: LoRa ----


def test_the_rocket_knows_how_long_an_uplink_can_have_waited():
    service = between(OC, "static void serviceLoRaUplink() {", "lora_comms.readPacket(")
    drain = service.index("lora_comms.service();")
    mark = service.index("if (!lora_comms.rxWaiting()) uplink_inbox.mark(inbox_ms);")
    age = service.index("const uint32_t uplink_age_ms = uplink_inbox.ageMs(inbox_ms);")
    # After the modem's UART is emptied into the inbox, and before any early return.
    assert drain < mark < age < service.index("if (!lora_comms.canSend()) return;")
    # And the command gets it.
    assert re.findall(r"(?<!void )processUplinkCommand\([^;]*;", OC) == [
        "processUplinkCommand(cmd, &rx_buf[6], payload_len, pkt_rid, uplink_age_ms);"]


def test_the_rocket_refuses_an_old_uplink_before_it_opens_the_duplicate_window():
    uplink = OC[OC.index("static void processUplinkCommand("):]
    gate = uplink.index("if (PyroTestAgePolicy::refuseOnArrival(cmd, age_ms)) {")
    assert uplink[gate:].split("}", 1)[0].rstrip().endswith("return;")
    assert gate < uplink.index("if (cmd == 1)")
    assert gate < uplink.index("last_fire_uplink_ms = millis();")


# ---- the flight computer: the answer staged for its poll ----


def test_the_flight_computer_times_its_answers():
    read = FC[FC.index("i2c_interface.masterRead(combined_buf, COMBINED_READ_SIZE, 50);"):]
    block = between(read, "if (query_ok) { const uint32_t answer_ms = time_ms();", "}")
    # The gap before this answer first, then the new mark.
    assert (block.index("oc_answer_gap_ms = oc_last_answer.ageMs(answer_ms);")
            < block.index("oc_last_answer.mark(answer_ms);"))
    assert FC.count("oc_last_answer.mark(") == 1
    # Until there was one, the age is unknown, and that is too old.
    assert "static uint32_t oc_answer_gap_ms = UINT32_MAX;" in FC


def test_the_flight_computer_refuses_a_test_that_may_have_waited():
    chain = FC[FC.index("if (oc_cmd_dedup.take(oc_polled, out_pending_command, out_pending_epoch) != 0U) {"):]
    gate = chain.index("else if (PyroTestAgePolicy::refuseOnFlightComputer(out_pending_command, "
                       "oc_answer_gap_ms)) {")
    assert "ESP_LOGW(" in chain[gate:].split("else if", 2)[1]
    assert chain.index("if (!oc_cmd_gate.admits(out_pending_command))") < gate
    for cmd in ("PYRO_CONT_TEST", "PYRO_FIRE_TEST"):
        assert gate < chain.index(f"else if (out_pending_command == {cmd})")
        assert FC.count(f"out_pending_command == {cmd}") == 1   # no second way in


# ---- the base station: its Bluetooth ring and its uplink queue ----


def test_the_base_station_refuses_an_old_relay():
    relay = between(BS, "else if (ble_cmd == BLE_BS_CMD_RELAY_TO_ROCKET) {",
                    "else if (ble_cmd == BLE_BS_CMD_FREQ_SCAN)")
    age = relay.index("const uint32_t age_ms = ble_app.getCommandAgeMs();")
    refuse = relay.index("else if (PyroTestAgePolicy::refuseOnArrival(inner_cmd, age_ms)) {")
    answer = relay.index("ble_app.sendPyroTestRefusal(inner_cmd, ch, PyroTestAgePolicy::kRefusalTooOld);")
    # One young enough still enters the queue with the time it has waited.
    assert age < refuse < answer < relay.index("buildUplinkPacket(inner_cmd, inner_payload, inner_len, target_rid, "
                                               "config::UPLINK_RETRIES, age_ms);")


def test_the_uplink_queue_keeps_the_arrival_time():
    build = between(BS, "static bool buildUplinkPacket(", "switch (res)")
    assert "cmd, payload, payload_len, retries, millis() - age_ms);" in build


def test_the_base_station_sends_no_test_that_waited_too_long():
    service = BS[BS.index("static void serviceUplink() {"):]
    assert service.index("dropOldPyroTests();") < service.index("uplink_q.head();") < service.index("lora_comms.send(")
    drop = between(BS, "static void dropOldPyroTests() {", "static uint32_t chanKey(")
    assert "(i = bs_pyro_relay::firstTooOld(uplink_q, now)) < uplink_q.size();" in drop
    assert "if (i == 0) popUplinkHead(); else uplink_q.removeAt(i);" in drop
    # The app hears of one that never went on air, not of one the rocket may have run.
    assert "if (sent == 0) ble_app.sendPyroTestRefusal(cmd, ch, PyroTestAgePolicy::kRefusalTooOld);" in drop
    assert "tx->sent++;" in service[service.index("if (lora_comms.send(tx->buf, tx->len)) {"):].split("else {", 1)[0]


def test_a_relayed_test_does_not_wait_behind_the_log_command():
    build = between(BS, "static bool buildUplinkPacket(", "static void popUplinkHead() {")
    # After the push, and only in a queue that was not empty. A new head starts its own clocks.
    assert (build.index("uplink_q.push(") < build.index("if (was_idle) {")
            < build.index("else if (bs_pyro_relay::place(uplink_q)) { startUplinkHead(); }"))
    assert BS.count("bs_pyro_relay::place(") == 1   # a second call would swallow the news of a new head
    head = between(BS, "static void startUplinkHead() {", "}")
    assert "uplink_defer_start_ms = 0;" in head and "uplink_gap_budget.reset();" in head


def test_continuity_tests_take_turns_after_each_transmission():
    service = BS[BS.index("static void serviceUplink() {"):]
    sent = service[service.index("if (lora_comms.send(tx->buf, tx->len)) {"):].split("else {", 1)[0]
    turn = sent.index("(void)bs_pyro_relay::takeTurns(uplink_q);")
    assert sent.index("tx->sent++;") < turn
    assert "tx->" not in sent[turn:]   # it may be another command's place now
