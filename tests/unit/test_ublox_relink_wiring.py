"""#1787: a u-blox that goes silent is set up again.

The driver set the SAM-M10Q up once, in begin(); a blip of the receiver's supply with the FC up brought it back at its
factory rate with NMEA only, and nothing set it up again. The watch is ublox_link_watch.h's (host-tested in
tests_cpp/test_ublox_link_watch.cpp). These tests check that the driver arms it when begin() brings the receiver up,
feeds it every poll and every NAV-PVT, relinks when it is due, and that the relink probes the rates on the pins that
worked and sends begin()'s own configuration, with none of begin()'s boot-only steps. The driver is not host-built
(the u-blox library and the UART), so they read the source.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
COMP = os.path.join(ROOT, "tinkerrocket-idf", "components")
DRIVER = os.path.join(COMP, "TR_GNSSReceiverUBlox_Serial", "TR_GNSSReceiverUBlox_Serial.cpp")
HEADER = os.path.join(COMP, "TR_GNSSReceiverUBlox_Serial", "TR_GNSSReceiverUBlox_Serial.h")
AUTO = os.path.join(COMP, "TR_Sensor_Collector", "gnss_auto_driver.cpp")
COLLECTOR = os.path.join(COMP, "TR_Sensor_Collector", "TR_Sensor_Collector.cpp")


def code(path):
    """The file without its comments, each whitespace run collapsed to one space."""
    with open(path) as fh:
        src = fh.read()
    src = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
    src = re.sub(r"//[^\n]*", "", src)
    return re.sub(r"\s+", " ", src)


def body(src, head):
    i = src.index(head)
    j = src.index("{", i + len(head) - 1)
    depth, k = 0, j
    while True:
        depth += (src[k] == "{") - (src[k] == "}")
        k += 1
        if depth == 0:
            return src[j:k]


def without_lambdas(src):
    """src with each lambda's body taken out: their returns are not the function's."""
    while True:
        m = re.search(r"= \[[^\]]*\]\([^)]*\)( -> \w+)? \{", src)
        if not m:
            return src
        lam = body(src[m.start():], "{")
        src = src[:m.start()] + "= LAMBDA" + src[m.start() + src[m.start():].index("{") + len(lam):]


def test_every_poll_feeds_the_watch_and_a_silence_relinks():
    poll = body(code(DRIVER), "bool TR_GNSSReceiverUBloxSerial::pollNewPVT(GNSSData &gnss_data) {")
    assert poll.startswith("{ const uint32_t now_ms = millis(); ublox_link::polled(watch_, now_ms); gnss.checkUblox(); "
                           "if (!gnss.getPVT(0)) { if (ublox_link::relinkDue(watch_, now_ms)) {")
    silent = body(poll, "if (!gnss.getPVT(0)) {")
    due = body(silent, "if (ublox_link::relinkDue(watch_, now_ms)) {")
    assert "const bool ok = relink(); ublox_link::attempted(watch_, millis(), ok);" in due
    assert silent.endswith("return false; }")
    assert poll.endswith("ublox_link::frame(watch_, now_ms); getGNSSData(gnss_data); return true; }")


def test_begin_arms_the_watch_once_the_receiver_is_up():
    src = code(DRIVER)
    begin = body(src, "bool TR_GNSSReceiverUBloxSerial::begin(uint8_t update_rate_hz_in, uint8_t GNSS_RX, uint8_t GNSS_TX, "
                      "int8_t reset_n_pin, int8_t safeboot_n_pin) {")
    assert begin.endswith('ESP_LOGI(TAG, "Configuration complete."); delay(100); '
                          "ublox_link::start(watch_, millis()); return true; }")
    assert without_lambdas(begin).count("return true;") == 1, (
        "its one success; the recursive begin() after the OTP reset arms it there too")
    assert "saveLastLink(connected_baud, active_rx, active_tx); found_baud_ = connected_baud;" in begin
    assert src.count("ublox_link::start(") == 1
    assert "const uint32_t preferred_baud = kRunBaud;" in begin


def test_the_relink_probes_the_rates_on_the_pins_that_worked():
    src = code(DRIVER)
    relink = body(src, "bool TR_GNSSReceiverUBloxSerial::relink() {")
    assert "begin_deadline_ms_ = millis() + kRelinkTimeoutMs;" in relink
    assert "const uint32_t rates[] = {found_baud_, 38400U, 9600U, kRunBaud};" in relink
    assert "for (size_t k = 0; k < n_rates && at == 0 && !beginDeadlineExpired(); k++) {" in relink
    assert "if (!uartRerate(rates[k])) return false; delay(80); if (gnss.begin(_uartPort, kProbeWaitMs)) at = rates[k];" \
        in relink
    # found nothing: back to the run rate until the next try
    assert "if (at == 0U) { (void)uartRerate(kRunBaud); return false; }" in relink
    # standardized to the run rate under the deadline, then begin()'s own configuration
    assert ("for (uint8_t n = 0; n < 3 && !beginDeadlineExpired() && !gnss.setSerialRate(kRunBaud, COM_PORT_UART1, "
            "VAL_LAYER_RAM_BBR, kProbeWaitMs); n++) delay(60); if (!uartRerate(kRunBaud)) return false;") in relink
    assert relink.endswith("return !beginDeadlineExpired() && configureReceiver(); }")
    # the installed driver re-rated, never reinstalled (no allocation, no ESP_ERROR_CHECK abort in flight), and none
    # of begin()'s boot-only steps
    for boot_only in ("uartBegin", "uartEnd", "factoryDefault", "hardReset", "ensureHighPerformanceClock",
                      "saveLastLink", "pulseReset", "TR_UBLOX_MAY_SWAP", "GNSS_RX", "GNSS_TX"):
        assert boot_only not in relink, boot_only
    rerate = body(src, "bool TR_GNSSReceiverUBloxSerial::uartRerate(uint32_t baud) {")
    assert rerate == ("{ if (!uart_is_driver_installed(_uartPort) || uart_set_baudrate(_uartPort, baud) != ESP_OK) "
                      "return false; uart_flush_input(_uartPort); return true; }")


def test_begin_and_the_relink_send_one_configuration():
    src = code(DRIVER)
    assert "auto configureReceiver" not in src
    assert src.count("bool TR_GNSSReceiverUBloxSerial::configureReceiver() {") == 1
    begin = body(src, "bool TR_GNSSReceiverUBloxSerial::begin(uint8_t update_rate_hz_in,")
    assert begin.count("configureReceiver()") == 2
    assert "bool configureReceiver();" in code(HEADER) and "bool relink();" in code(HEADER)


def test_both_images_poll_through_the_drivers_watch():
    """The u-blox images' collector holds the driver itself; the one image's holds TR_GNSSAuto, which hands it on."""
    assert "if (type_ == GNSS_TYPE_UBLOX) return ublox_.pollNewPVT(data);" in code(AUTO)
    task = body(code(COLLECTOR), "void SensorCollector::pollGNSSdata(void* parameter) {")
    assert "const bool have_new = self->gnss_receiver.pollNewPVT(gnss_sample);" in task
