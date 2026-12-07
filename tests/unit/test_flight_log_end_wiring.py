"""#1782: the OC ends a flight's log only if the flight logged.

The OC prepares the next flight at PRELAUNCH and starts logging at launch. A sim Stop (BLE and LoRa cmd 7) on the pad,
or END_FLIGHT, called logger.endLogging(); flightlogEndFlight(); with no logging test, so it finalized the prepared
flight with the last closed session's byte count over erased blocks. flightlogEndIfLogged() carries the rule
(FlightLogEnd::endsLog: logging, or pages written; host-tested in tests_cpp/test_flight_log_end_policy.cpp), and every
end of a flight's log has to go through it or test isLoggingActive() itself. main.cpp is not host-built, so these tests read the source.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
MAIN_CPP = os.path.join(ROOT, "tinkerrocket-idf", "projects", "out_computer", "main", "main.cpp")


def code():
    """main.cpp without its comments, each whitespace run collapsed to one space."""
    with open(MAIN_CPP) as fh:
        src = fh.read()
    src = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
    src = re.sub(r"//[^\n]*", "", src)
    return re.sub(r"\s+", " ", src)


def block_at(src, j):
    """The balanced {...} block opening at src[j]."""
    depth, k = 0, j
    while True:
        c = src[k]
        depth += (c == "{") - (c == "}")
        k += 1
        if depth == 0:
            return src[j:k]


def block_after(src, head):
    i = src.index(head)
    return block_at(src, src.index("{", i + len(head) - 1))


def test_the_helper_ends_the_log_only_if_the_flight_logged():
    body = block_after(code(), "static void flightlogEndIfLogged(const char* why) {")
    pages = "const uint32_t pages = flightlog.isFlightActive() ? flightlog.activePagesWritten() : 0;"
    ends = ("if (FlightLogEnd::endsLog(logger.isLoggingActive(), pages)) { logger.endLogging(); flightlogEndFlight(); "
            "return; }")
    assert body.startswith("{ " + pages + " " + ends), body[:240]
    assert body.count("flightlogEndFlight();") == 1 and body.count("logger.endLogging();") == 1


def test_every_end_of_a_flights_log_tests_that_it_is_logging():
    """The helper, and the two cmd 23 log toggles, which test isLoggingActive() themselves."""
    src = code()
    pair = "logger.endLogging(); flightlogEndFlight();"
    assert src.count(pair) == 3, src.count(pair)
    assert src.count("flightlogEndFlight();") == 3, "no flightlogEndFlight() without its endLogging()"
    assert src.count("logger.endLogging();") == 3
    lora = block_after(src, "else if (cmd == 23) {")
    assert "else if (!want_on && logger.isLoggingActive()) { " + pair in lora
    ble = src[src.index("const bool logging_now = logger.isLoggingActive();"):]
    ble = ble[:ble.index('ESP_LOGI("OC_CMD", "Logging STOPPED (manual)");')]
    # want_on == logging_now is answered "already", so the stop branch runs only while logging.
    assert ble.index("if (want_on == logging_now) {") < ble.index("else if (!want_on) {") < ble.index(pair), \
        "the BLE stop runs only while logging"


def test_both_sim_stops_go_through_the_helper_and_still_reach_the_fc():
    src = code()
    lora = block_after(src, "else if (cmd == 7) {")
    assert lora.startswith('{ flightlogEndIfLogged("uplink sim Stop"); setPendingCommand(SIM_STOP_CMD);'), lora[:160]
    ble = block_after(src, "else if (ble_cmd == 7) {")
    refused, applied = ble.split("} else {", 1)
    assert "if (simStopIsStrayInflight())" in refused and "flightlogEndIfLogged" not in refused
    assert applied.lstrip().startswith('flightlogEndIfLogged("SIM Stop"); setPendingCommand(SIM_STOP_CMD);'), \
        applied[:160]


def test_end_flight_and_the_storage_quiesce_go_through_the_helper():
    src = code()
    end_flight = block_after(src, "else if (type == END_FLIGHT) {")
    assert end_flight.count('flightlogEndIfLogged("END_FLIGHT");') == 1
    quiesce = block_after(src, "static void quiesceStorageForRestart(const char* why) {")
    assert quiesce.count("flightlogEndIfLogged(why);") == 1, "the power-off and the OTA reboot"
    assert src.count("flightlogEndIfLogged(") == 5   # the definition and four callers
