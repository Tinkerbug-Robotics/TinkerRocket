"""#1771: the Beetle V2's PX100 1PPS, as the PX1105R driver, the collector and config.h wire it.

The PX100's 1PPS reaches GPIO47 on the Beetle V2 (board_m2.h). Each rising edge measures how far behind GPS time the
driver's arrival line sits, and the line's latency is set to that delay as the line moves (Px1105rPps.h, host-tested
in tests_cpp/test_px1105r_epoch_tag.cpp). That holds only if:
  - the M2 build hands the driver GPIO47, and the V9's and V10's PX1105R carrier never gets a pin (there J1 pin 5 is
    the receiver's RXD2, an input);
  - the collector passes the pin on to the PX1105R driver, and the one image's auto driver only to the mosaic's;
  - the driver sets the pin up in begin(), and after every time-sync sample takes the edges and sets the latency
    only if that sample moved the line, before the epoch is placed and before the clock record is logged.
The driver and main.cpp are not host-built, so these tests read the source.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
IDF = os.path.join(ROOT, "tinkerrocket-idf")
CONFIG_H = os.path.join(IDF, "projects", "flight_computer", "main", "config.h")
BOARD_M2 = os.path.join(IDF, "projects", "flight_computer", "main", "board", "board_m2.h")
COLLECTOR_CPP = os.path.join(IDF, "components", "TR_Sensor_Collector", "TR_Sensor_Collector.cpp")
AUTO_CPP = os.path.join(IDF, "components", "TR_Sensor_Collector", "gnss_auto_driver.cpp")
DRV = os.path.join(IDF, "components", "TR_GNSSReceiverPX1105R_Serial")
DRV_H = os.path.join(DRV, "TR_GNSSReceiverPX1105R_Serial.h")
DRV_CPP = os.path.join(DRV, "TR_GNSSReceiverPX1105R_Serial.cpp")
REPLAY = os.path.join(ROOT, "tools", "raw_replay", "raw_replay.cpp")


def read(path):
    with open(path) as fh:
        return fh.read()


def code(src):
    src = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
    return re.sub(r"//[^\n]*", "", src)


def flat(s):
    return re.sub(r"\s+", " ", s).strip()


def body(src, signature):
    """The body of the function whose definition starts with `signature` (braces matched)."""
    i = src.index(signature)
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


def test_only_the_beetle_v2_gives_the_px1105r_a_pin():
    src = flat(code(read(CONFIG_H)))
    m2 = ("#elif defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R && defined(TR_BOARD_M2) && TR_BOARD_M2 "
          "static constexpr int8_t GNSS_PPS_PIN = board_pins::GNSS_PPS_PAD;")
    carrier = ("#elif defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R "
               "static constexpr int8_t GNSS_PPS_PIN = -1;")
    assert m2 in src
    assert carrier in src
    assert src.index(m2) < src.index(carrier), "the carrier's -1 would be taken first on the M2"
    # and the build refuses a pin for the carrier, whatever the branches' order
    guard = ("#if defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R && !(defined(TR_BOARD_M2) && TR_BOARD_M2) "
             "static_assert(GNSS_PPS_PIN < 0,")
    assert guard in src
    assert src.index(carrier) < src.index(guard)
    assert "static constexpr int GNSS_PPS_PAD = 47;" in code(read(BOARD_M2))


def test_the_collector_passes_the_pin_to_the_px1105r_driver():
    src = read(COLLECTOR_CPP)
    fn = body(src, "void SensorCollector::setGNSSPpsPin(int8_t pin)")
    guard = flat(code(fn)).split("gnss_receiver.setPpsPin(pin);")[0]
    assert "TR_GNSS_DRIVER_PX1105R" in guard, guard


def test_the_auto_driver_gives_the_pin_only_to_the_mosaic():
    src = code(read(AUTO_CPP))
    calls = re.findall(r"(\w+)\s*(?:->|\.)\s*setPpsPin\(", src)
    assert calls and set(calls) == {"mosaic_"}, calls


def test_the_driver_keeps_the_pin_and_sets_it_up_in_begin():
    h = flat(code(read(DRV_H)))
    assert "void setPpsPin(int8_t pin) { pps_pin_ = pin; }" in h
    cpp = read(DRV_CPP)
    begin = flat(code(body(cpp, "bool TR_GNSSReceiverPX1105RSerial::begin(")))
    assert "setupPps();" in begin
    assert begin.index("setupPps();") < begin.index("if (!begin_wait_)"), "set up before begin() can return early"
    setup = flat(code(body(cpp, "void TR_GNSSReceiverPX1105RSerial::setupPps()")))
    assert "if (pps_pin_ < 0 || pps_set_up_) return;" in setup
    assert "io.intr_type = GPIO_INTR_POSEDGE;" in setup
    assert "gpio_isr_handler_add(static_cast<gpio_num_t>(pps_pin_), &ppsIsr, this)" in setup
    assert setup.index("gpio_isr_handler_add(") < setup.index("pps_set_up_ = true;")
    assert "IRAM_ATTR TR_GNSSReceiverPX1105RSerial::ppsIsr" in cpp
    poll = flat(code(body(cpp, "bool TR_GNSSReceiverPX1105RSerial::pollNewPVT(")))
    assert "ppsUnmute();" in poll


def test_every_sample_takes_the_edges_and_moves_the_latency_only_with_the_line():
    cpp = read(DRV_CPP)
    # rawE5: the sample, then the edges and the latency, then the epoch placed
    raw = flat(code(body(cpp, "void TR_GNSSReceiverPX1105RSerial::rawE5(")))
    seq = raw.index("const uint32_t seq0 = time_sync_.lineSeq();")
    add = raw.index("if (biased) time_sync_.addSample(")
    note = raw.index("notePps(time_sync_.lineSeq() != seq0);")
    place = raw.index("time_sync_.mcuAt(gps_s, mcu)")
    assert seq < add < note < place, (seq, add, note, place)
    # without the raw outputs (GNSS_CLOCK_MSG only): the same, before the clock record
    frame = flat(code(body(cpp, "void TR_GNSSReceiverPX1105RSerial::onFrame(")))
    branch = frame[frame.index("if (raw_ != nullptr) rawE5(body, len, end_us);"):]
    seq = branch.index("const uint32_t seq0 = time_sync_.lineSeq();")
    add = branch.index("time_sync_.addSample(")
    note = branch.index("notePps(time_sync_.lineSeq() != seq0);")
    record = branch.index("time_sync_.snapshot(snap);")
    assert seq < add < note < record, (seq, add, note, record)
    assert frame.count("notePps(") == 1
    # notePps: every edge named against the line, then the latency only as the line moved
    fn = flat(code(body(cpp, "void TR_GNSSReceiverPX1105RSerial::notePps(bool line_moved)")))
    assert "if (!pps_set_up_) return;" in fn
    # the slot the interrupt writes next is never read: a full ring drops its oldest
    assert "if (head - pps_tail_ >= kPpsRing) pps_tail_ = head - kPpsRing + 1;" in fn
    assert "pps_.noteEdge(time_sync_, fix, pps_edges_[pps_tail_ % kPpsRing]);" in fn
    assert "pps_.apply(time_sync_, line_moved);" in fn
    assert fn.index("pps_.noteEdge(") < fn.index("pps_.apply(")
    assert "const bool fix = clk_.have_fix && clk_.carry && clk_.fix;" in fn
    # nothing else sets the line's latency
    assert flat(code(cpp)).count("time_sync_.setConfig(") == 1   # setEpochLatencyS, which has no caller


def test_the_replay_warns_of_a_logged_latency_it_does_not_take():
    src = flat(code(read(REPLAY)))
    warn = src.index('if (px && a.px_latency_ms < 0.0 && a.px_tag == "sync")')
    assert "if (e.kind == 'K' && e.v[5] != 0.0)" in src[warn:warn + 600]
    assert "give --px-latency-ms" in src[warn:warn + 1200]
