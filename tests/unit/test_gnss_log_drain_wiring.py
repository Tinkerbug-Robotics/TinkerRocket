"""#1801 and #1800: the flight loop's GNSS log drain and the FC's log-loss counts, as main.cpp wires them.

The GNSS receiver's log frames come off its driver's ring 8 a pass, and (#1801) only while fewer than
GnssLogDrain::kMaxQueued records wait in the I2S queue (gnss_log_drain_policy.h): a full ring dumped at once
filled the queue ahead of the IMU's records. The test of the queue's depth (tests_cpp/test_i2s_link_budget.cpp,
I2SQueueDepth) holds only if the loop asks before it takes a frame, and mirrors the drivers' ring sizes. The FC's own
log losses (#1800) ride FcStatusData v3: each count must come from the counter that counts it. main.cpp and the
drivers are not host-built, so these tests read the source.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
IDF = os.path.join(ROOT, "tinkerrocket-idf")
MAIN_CPP = os.path.join(IDF, "projects", "flight_computer", "main", "main.cpp")
COLLECTOR_CPP = os.path.join(IDF, "components", "TR_Sensor_Collector", "TR_Sensor_Collector.cpp")
AUTO_CPP = os.path.join(IDF, "components", "TR_Sensor_Collector", "gnss_auto_driver.cpp")
LINK_BUDGET = os.path.join(ROOT, "tests_cpp", "test_i2s_link_budget.cpp")


def read(path):
    with open(path) as fh:
        return fh.read()


def code(src):
    src = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
    return re.sub(r"//[^\n]*", "", src)


def flat(s):
    return re.sub(r"\s+", " ", s).strip()


def test_the_drain_asks_the_queue_before_it_takes_a_frame():
    src = flat(code(read(MAIN_CPP)))
    loops = re.findall(r"for \(int i = 0; (.*?); i\+\+\)", src)
    drains = [l for l in loops if "getGNSSRtcmFrame(" in l]
    assert len(drains) == 1, drains
    cond = drains[0]
    assert cond.startswith("i < GnssLogDrain::kFramesPerPass &&"), cond
    ask = cond.index("GnssLogDrain::mayTake(")
    take = cond.index("sensor_collector.getGNSSRtcmFrame(")
    assert ask < take, "the frame would leave the ring before the queue is asked: " + cond
    assert "uxQueueMessagesWaiting(i2s_tx_queue)" in cond[ask:take]


def test_the_link_budget_mirrors_the_drivers_rings():
    budget = read(LINK_BUDGET)
    for name, header in (
        ("kSdrRingBytes", "TR_GNSSReceiverSdr_Serial/TR_GNSSReceiverSdr_Serial.h"),
        ("kPx1105rRingBytes", "TR_GNSSReceiverPX1105R_Serial/TR_GNSSReceiverPX1105R_Serial.h"),
        ("kMosaicRingBytes", "TR_GNSSReceiverMosaic_Serial/TR_GNSSReceiverMosaic_Serial.h"),
    ):
        drv = read(os.path.join(IDF, "components", header))
        (driver_bytes,) = re.findall(r"static constexpr size_t kRingBytes = (\d+);", drv)
        (test_bytes,) = re.findall(r"constexpr double %s = (\d+)\.0;" % name, budget)
        assert driver_bytes == test_bytes, (name, driver_bytes, test_bytes)


def test_the_status_frame_carries_each_count_from_its_counter():
    src = flat(code(read(MAIN_CPP)))
    assert "fc_status.i2s_drops = i2s_tx_enqueue_drop.load(std::memory_order_relaxed);" in src
    assert "fc_status.i2s_send_fails = i2s_tx_fail.load(std::memory_order_relaxed);" in src
    assert "fc_status.gnss_frame_drops = sensor_collector_hw.getGNSSFramesDropped();" in src
    assert "fc_status.raw_rec_drops = raw_rec_drops.load(std::memory_order_relaxed);" in src
    # set before the frame is copied out
    fill = src.index("fc_status.raw_rec_drops =")
    copy = src.index("memcpy(fc_status_buf, &fc_status, sizeof(fc_status_buf));")
    assert fill < copy


def test_the_counts_are_atomic_and_every_drop_is_counted():
    src = flat(code(read(MAIN_CPP)))
    assert "std::atomic<uint32_t> i2s_tx_enqueue_drop{0};" in src
    assert "std::atomic<uint32_t> i2s_tx_enqueue_ok{0};" in src
    assert "static std::atomic<uint32_t> raw_rec_drops{0};" in src
    assert "std::atomic<uint32_t> i2s_tx_fail{0};" in src
    # no plain increment left on any: both cores call enqueueI2STx, and the
    # sender's failures are read by the flight loop
    assert not re.search(r"i2s_tx_enqueue_(drop|ok)\s*\+\+", src)
    assert not re.search(r"i2s_tx_fail\s*\+\+", src)
    send = src[src.index("static inline esp_err_t i2sSendWithStats("):]
    send = send[: send.index("return err; }")]
    assert send.count("i2s_tx_fail.fetch_add(1, std::memory_order_relaxed);") == 1
    body = src[src.index("static inline bool enqueueI2STx(uint8_t type, const uint8_t *payload, size_t len) {"):]
    body = body[: body.index("return false; }", body.index("xQueueSend(")) + len("return false; }")]
    assert body.count("i2s_tx_enqueue_drop.fetch_add(1, std::memory_order_relaxed);") == 2   # too long, and full
    # the raw filter task's refused records, each one
    assert "rec_drops++" not in src
    assert src.count("else raw_rec_drops.fetch_add(1, std::memory_order_relaxed);") == 5


def test_the_driver_count_is_the_draining_drivers():
    col = flat(code(read(COLLECTOR_CPP)))
    fn = col[col.index("uint32_t SensorCollector::getGNSSFramesDropped() const"):]
    fn = fn[: fn.index("void SensorCollector::setGNSSPpsPin")]
    assert "return gnss_receiver.rawFramesDropped();" in fn
    auto = flat(code(read(AUTO_CPP)))
    fn = auto[auto.index("uint32_t TR_GNSSAuto::rawFramesDropped() const"):]
    fn = fn[: fn.index("bool TR_GNSSAuto::takeClockLine")]
    for want in ("if (type_ == GNSS_TYPE_SDR) return sdr().rawFramesDropped();",
                 "if (type_ == GNSS_TYPE_PX1105R) return px().rawFramesDropped();",
                 "return type_ == GNSS_TYPE_MOSAIC ? mosaic().rawFramesDropped() : 0u;"):
        assert want in fn, want
