"""#1790: every raw receiver's driver gives the geoid separation its heights take, and the collector passes it on.

The pad average drops a fix whose receiver gives no separation. The PX1105R and the gnss-sdr-dev board give heights on
the ellipsoid, and their drivers said they had none, so on the Beetle V2 and the V10 board with either the average
never filled and the raw filter's pad survey never ran. The rule is gnss_geoid_policy.h's (host-tested in
tests_cpp/test_gnss_geoid_policy.cpp): the mosaic-G5's own, a known 0 for the PX1105R and the board, none for the rest.
These tests check that both drivers' getters, the one image's auto driver and the collector in every raw-receiver
build go through it. None of these files is host-built, so they read the source.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
COMP = os.path.join(ROOT, "tinkerrocket-idf", "components")
PX = os.path.join(COMP, "TR_GNSSReceiverPX1105R_Serial", "TR_GNSSReceiverPX1105R_Serial.h")
SDR = os.path.join(COMP, "TR_GNSSReceiverSdr_Serial", "TR_GNSSReceiverSdr_Serial.h")
AUTO = os.path.join(COMP, "TR_Sensor_Collector", "gnss_auto_driver.cpp")
COLLECTOR = os.path.join(COMP, "TR_Sensor_Collector", "TR_Sensor_Collector.cpp")
COLLECTOR_H = os.path.join(COMP, "TR_Sensor_Collector", "TR_Sensor_Collector.h")


def code(path):
    """The file without its comments, each whitespace run collapsed to one space."""
    with open(path) as fh:
        src = fh.read()
    src = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
    src = re.sub(r"//[^\n]*", "", src)
    return re.sub(r"\s+", " ", src)


def block_after(src, head):
    i = src.index(head)
    j = src.index("{", i + len(head) - 1)
    depth, k = 0, j
    while True:
        depth += (src[k] == "{") - (src[k] == "}")
        k += 1
        if depth == 0:
            return src[j:k]


GETTER = "bool geoidSeparationM(float& sep_m) const {"


def test_the_px1105r_gives_a_known_zero_through_the_rule():
    src = code(PX)
    assert "#include <gnss_geoid_policy.h>" in src
    assert block_after(src, GETTER) == "{ return gnss_geoid::separationM(GNSS_TYPE_PX1105R, false, 0.0f, sep_m); }"


def test_the_gnss_board_gives_a_known_zero_through_the_rule():
    src = code(SDR)
    assert "#include <gnss_geoid_policy.h>" in src
    assert block_after(src, GETTER) == "{ return gnss_geoid::separationM(GNSS_TYPE_SDR, false, 0.0f, sep_m); }"


def test_the_auto_driver_gives_each_receivers_through_the_rule():
    src = code(AUTO)
    assert "#include <gnss_geoid_policy.h>" in src
    body = block_after(src, "bool TR_GNSSAuto::geoidSeparationM(float& sep_m) const {")
    assert body == ("{ float own = 0.0f; "
                    "const bool reported = type_ == GNSS_TYPE_MOSAIC && mosaic().geoidSeparationM(own); "
                    "return gnss_geoid::separationM(type_, reported, own, sep_m); }"), body


def test_the_collector_passes_it_on_in_every_raw_receiver_build():
    with open(COLLECTOR) as fh:
        raw = fh.read()
    i = raw.index("bool SensorCollector::getGNSSGeoidSeparation(float& sep_m) const")
    lines = raw[i:raw.index("\n}\n", i)].split("\n")
    k = next(n for n, line in enumerate(lines) if line.startswith("#if"))
    cond = lines[k]
    while cond.endswith("\\"):   # the condition's continued lines
        k += 1
        cond = cond[:-1] + lines[k]
    for driver in ("TR_GNSS_DRIVER_MOSAIC", "TR_GNSS_DRIVER_AUTO", "TR_GNSS_DRIVER_PX1105R", "TR_GNSS_DRIVER_SDR"):
        assert f"(defined({driver}) && {driver})" in cond, (driver, cond)
    body = code(COLLECTOR)
    body = block_after(body, "bool SensorCollector::getGNSSGeoidSeparation(float& sep_m) const {")
    assert "if (!use_gnss || !gnss_online_) return false; return gnss_receiver.geoidSeparationM(sep_m);" in body


def test_the_collector_holds_one_of_those_drivers_in_each_of_those_builds():
    """The slot's type in each build, so the forward reaches the getter checked above."""
    src = code(COLLECTOR_H)
    for driver, cls in (("TR_GNSS_DRIVER_MOSAIC", "TR_GNSSReceiverMosaicSerial"),
                        ("TR_GNSS_DRIVER_SDR", "TR_GNSSReceiverSdrSerial"),
                        ("TR_GNSS_DRIVER_PX1105R", "TR_GNSSReceiverPX1105RSerial"),
                        ("TR_GNSS_DRIVER_AUTO", "TR_GNSSAuto")):
        assert re.search(r"if defined\(" + driver + r"\) && " + driver + r" " + cls + r" gnss_receiver;", src), driver


def test_no_raw_receiver_driver_says_it_has_none():
    for path in (PX, SDR):
        assert "sep_m = 0.0f; return false;" not in code(path), path
