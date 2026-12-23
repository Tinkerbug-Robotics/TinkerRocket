"""The barometer's restart, as the firmware wires it.

The schedule is pure and host-tested (tests_cpp/test_baro_restart_policy.cpp),
but the sensor task that runs it, the driver's two halves and the FC_STATUS
frame that logs it are code no host test builds. Monarch (BARC 2026-12-13)
lost its barometer 2.2 s after the apogee charge: the chip stopped pulsing and
the sensor task, which reads it only on a pulse, never asked it anything again.
A merge that drops one side of this would still compile, so these tests read
the source.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
IDF = os.path.join(ROOT, "tinkerrocket-idf")
COLLECTOR_CPP = os.path.join(IDF, "components", "TR_Sensor_Collector", "TR_Sensor_Collector.cpp")
COLLECTOR_H = os.path.join(IDF, "components", "TR_Sensor_Collector", "TR_Sensor_Collector.h")
BMP_CPP = os.path.join(IDF, "components", "TR_BMP585", "TR_BMP585.cpp")
FC_MAIN = os.path.join(IDF, "projects", "flight_computer", "main", "main.cpp")


def read(path):
    with open(path) as fh:
        return fh.read()


def code(src):
    src = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
    return re.sub(r"//[^\n]*", "", src)


def flat(s):
    return re.sub(r"\s+", " ", s).strip()


def body(src, signature):
    i = src.index(signature)
    j = src.index("{", i)
    depth = 0
    for k in range(j, len(src)):
        if src[k] == "{":
            depth += 1
        elif src[k] == "}":
            depth -= 1
            if depth == 0:
                return src[j:k + 1]
    raise AssertionError("unbalanced body: " + signature)


def bmp_block():
    """The sensor task's barometer block, from its read to the magnetometer's."""
    src = flat(code(read(COLLECTOR_CPP)))
    i = src.index("if (self->use_bmp585)")
    j = src.index("if (self->use_mmc5983ma && !self->iis2mdc_active)", i)
    return src[i:j]


def test_a_read_frame_ends_the_silence_and_nothing_is_read_mid_reset():
    blk = bmp_block()
    guard = blk.index("if (!baro_restart::resetting(self->bmp_restart_))")
    read_at = blk.index("self->bmp585.readCompFrame(f)", guard)
    heard = blk.index("baro_restart::heard(self->bmp_restart_, f.t_us);", read_at)
    assert guard < read_at < heard
    assert blk.count("readCompFrame(") == 1


def test_the_restart_steps_after_the_read_and_only_for_a_barometer_that_came_up():
    blk = bmp_block()
    read_at = blk.index("self->bmp585.readCompFrame(f)")
    gate = blk.index("if (self->bmp585_online_)")
    step = blk.index("baro_restart::step(self->bmp_restart_, rs_t0)", gate)
    assert read_at < gate < step, "read first: a pulse banked while the task was away ends the silence"
    reset = blk[step:]
    assert "self->bmp585_restarts_++; (void)self->bmp585.restartBegin();" in reset
    assert ("const bool ok = self->bmp585.restartFinish() && self->configureBmp585_(); "
            "self->bmp585_restart_id_ = self->bmp585.readChipIdCached(); "
            "if (ok) self->bmp585_restarts_ok_++;") in reset


def test_boot_and_restart_configure_the_chip_alike():
    src = flat(code(read(COLLECTOR_CPP)))
    assert src.count("configureBmp585_()") == 3   # its definition, boot, restart
    assert "bmp_ok = bmp_ok && configureBmp585_();" in src
    cfg = flat(body(code(read(COLLECTOR_CPP)), "bool SensorCollector::configureBmp585_()"))
    for call in ("setTemperatureOversampling(TR_BMP585::Oversampling::x1)",
                 "setPressureOversampling(TR_BMP585::Oversampling::x1)",
                 "setIirFilter(TR_BMP585::IirCoeff::Bypass, TR_BMP585::IirCoeff::Bypass)",
                 "enableDataReadyInterrupt(true, false, true, false)",
                 "setPowerMode(TR_BMP585::PowerMode::Continuous)"):
        assert call in cfg, call
    # the configuration lives in one place: no second copy beside it
    assert src.count("setPowerMode(TR_BMP585::PowerMode::Continuous)") == 1


def test_the_drivers_halves_hold_no_wait_and_share_begins_init():
    src = code(read(BMP_CPP))
    begin_half = flat(body(src, "bool TR_BMP585::restartBegin()"))
    assert "spiDummyRead_(); sendSoftResetCmd_();" in begin_half
    assert "delay" not in begin_half
    finish = flat(body(src, "bool TR_BMP585::restartFinish()"))
    assert "if (initAfterReset_()) return true;" in finish
    assert "delay" not in finish
    assert "return initAfterReset_();" in flat(body(src, "bool TR_BMP585::begin()"))
    assert "delay" not in flat(body(src, "void TR_BMP585::sendSoftResetCmd_()"))


def test_the_flight_computer_logs_the_restarts_in_its_status_frame():
    src = flat(code(read(FC_MAIN)))
    assert src.count("getBaroRestartStats()") == 1
    assert "const SensorCollector::BaroRestartStats br = sensor_collector_hw.getBaroRestartStats();" in src
    for line in ("fc_status.baro_restarts = (uint16_t)(br.restarts > 0xFFFFu ? 0xFFFFu : br.restarts);",
                 "fc_status.baro_restarts_ok = (uint16_t)(br.restarts_ok > 0xFFFFu ? 0xFFFFu : br.restarts_ok);",
                 "fc_status.baro_chip_id = br.chip_id;"):
        assert line in src, line
    fill = src.index("fc_status.baro_chip_id = br.chip_id;")
    send = src.index("(void)enqueueI2STx(FC_STATUS_MSG,", fill)
    assert send - fill < 400, "filled in the frame that is sent"


def test_the_collector_header_offers_the_counts():
    src = flat(code(read(COLLECTOR_H)))
    assert '#include "baro_restart_policy.h"' in flat(read(COLLECTOR_H))
    assert "return {bmp585_restarts_, bmp585_restarts_ok_, bmp585_restart_id_};" in src
