"""Why the navigation filter started without GNSS (FC_STATUS v7's no_gnss_why, "fs" bits 11-12), as it is wired.

The reason is decided in a pure, host-tested policy (tests_cpp/test_nav_start_policy.cpp, NavStartWhy) and its LoRa
bits round-trip in tests_cpp/test_lora_roundtrip.cpp, but it reaches the apps through code no host test builds: the
flight computer's, out computer's and base station's main.cpp and the BLE telemetry builder. A layer that drops it
still compiles, and the apps then say what they say of firmware from before it, so these tests read the source.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
IDF = os.path.join(ROOT, "tinkerrocket-idf")
FC_MAIN = os.path.join(IDF, "projects", "flight_computer", "main", "main.cpp")
OC_MAIN = os.path.join(IDF, "projects", "out_computer", "main", "main.cpp")
BS_MAIN = os.path.join(IDF, "projects", "base_station", "main", "main.cpp")
BLE_CPP = os.path.join(IDF, "components", "TR_BLE_To_APP", "TR_BLE_To_APP.cpp")
BLE_H = os.path.join(IDF, "components", "TR_BLE_To_APP", "TR_BLE_To_APP.h")
TYPES_H = os.path.join(IDF, "components", "TR_RocketComputerTypes", "RocketComputerTypes.h")
SWIFT = os.path.join(ROOT, "TinkerRocketApp", "TinkerRocketApp", "Models", "TelemetryData.swift")
KOTLIN = os.path.join(ROOT, "TinkerRocketAndroid", "core", "protocol", "src", "main", "kotlin", "com", "tinkerbug",
                      "tinkerrocket", "protocol", "TelemetryData.kt")


def read(path):
    with open(path) as fh:
        return fh.read()


def code(src):
    src = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
    return re.sub(r"//[^\n]*", "", src)


def flat(s):
    return re.sub(r"\s+", " ", s).strip()


def body(src, signature):
    """The flattened body of the one function whose definition starts with `signature`."""
    start = src.index(signature)
    open_brace = src.index("{", start)
    depth = 0
    for i in range(open_brace, len(src)):
        if src[i] == "{":
            depth += 1
        elif src[i] == "}":
            depth -= 1
            if depth == 0:
                return flat(src[open_brace + 1:i])
    raise AssertionError("no end to " + signature)


def test_the_health_word_says_bad_whatever_the_reason():
    # an app already installed reads only BAD of this field: a softer value for
    # a working receiver would take its banner away
    src = flat(code(read(FC_MAIN)))
    assert src.count("SH_GNSS_ABSENT_SHIFT") == 1
    assert "sh = shSet(sh, SH_GNSS_ABSENT_SHIFT, gnss_absent_flight ? SH_BAD : SH_NA);" in src


def test_the_status_frame_carries_the_policys_reason():
    src = flat(code(read(FC_MAIN)))
    blocks = re.findall(r"FcStatusData fc_status\{\};(.*?)memcpy\(fc_status_buf, &fc_status, sizeof\(fc_status_buf\)\);",
                        src)
    assert len(blocks) == 1, len(blocks)
    # the receiver's own state (sensor_collector_hw), never the sim's stand-in
    assert ("fc_status.no_gnss_why = nav_start::noGnssWhy( gnss_absent_flight, gnss_absent_mode, "
            "sensor_collector_hw.isGnssOnline(), sensor_collector_hw.gnssWantedThisBoot(), gnss_heard_ms, "
            "millis());") in blocks[0], blocks[0]


def test_the_receiver_is_heard_from_its_fix_record_and_its_raw_frames():
    src = code(read(FC_MAIN))
    one = flat(src)
    # every epoch's record, fix or not, but not one a sim made
    fix = one.index("sensor_converter.convertGNSSData(gnss_data, gnss_latest_si); have_gnss_si = true;")
    assert one[fix:].split("have_gnss_si = true; ", 1)[1].startswith(
        "if (!sensor_collector.isSimActive()) noteGnssHeard();")
    # and any raw frame: all the gnss-sdr-dev board sends while it has no fix
    loop = re.search(r"getGNSSRtcmFrame\(rtcm_frame, sizeof\(rtcm_frame\), frame_len, frame_us\); i\+\+\) \{ (\S+)", one)
    assert loop and loop.group(1) == "noteGnssHeard();", loop
    assert one.count("noteGnssHeard()") == 3, "its definition and the two above"
    assert len(re.findall(r"\bgnss_heard_ms = ", one)) == 2, "its declaration and noteGnssHeard's stamp"
    assert body(src, "static void noteGnssHeard()") == "const uint32_t m = millis(); gnss_heard_ms = m ? m : 1u;"


def test_the_out_computer_keeps_it_and_sends_it_on_both_links():
    raw = code(read(OC_MAIN))
    src = flat(raw)
    assert src.count("fc_no_gnss_why.store(fcStatusNoGnssWhy(payload, payload_len), std::memory_order_relaxed);") == 1
    # only from a recent FC_STATUS, as every other state it carries
    assert body(raw, "static uint8_t fcNoGnssWhyNow()") == (
        "if ((millis() - fc_status_last_ms) >= 1500U) return FCS_NO_GNSS_WHY_NONE; "
        "return fc_no_gnss_why.load(std::memory_order_relaxed);")
    assert src.count("lora.no_gnss_why = fcNoGnssWhyNow();") == 1
    assert src.count("ble_telem.no_gnss_why = fcNoGnssWhyNow();") == 1


def test_the_base_station_relays_it():
    src = flat(code(read(BS_MAIN)))
    assert src.count("out.no_gnss_why = lora.no_gnss_why;") == 1


def test_the_ble_frame_sends_it_in_fs_bits_11_and_12_and_never_bit_10():
    src = flat(code(read(BLE_CPP)))
    m = re.search(r"uint16_t fs = (.*?); addInt\(\"fs\", fs\);", src)
    assert m, "the fs builder"
    terms = m.group(1).split(" | ")
    assert terms.count("((data.no_gnss_why & 0x3u) << 11)") == 1, terms
    flags = [t for t in terms if "no_gnss_why" not in t]
    # the ten flags, one bit each from bit 0, then the two above the reason: 10 is missing, and 15 is free
    bits = [int(re.search(r"\? (0x[0-9A-Fa-f]+) : 0\)", t).group(1), 16) for t in flags]
    assert bits == [1 << i for i in [*range(10), 13, 14]], bits
    # 0x400 is both apps' own latch: one that reads it set takes the flight for past apogee
    assert "static let pastApogeeBit = 0x400" in read(SWIFT)
    assert "PAST_APOGEE_BIT: Int = 0x400" in read(KOTLIN)
    # 0 unless a builder sets it
    assert "uint8_t no_gnss_why = 0;" in flat(code(read(BLE_H)))


def test_the_ble_frame_says_a_board_that_switched_itself_on_in_bit_13_and_a_restored_flight_in_bit_14():
    fs = re.search(r"uint16_t fs = (.*?); addInt\(\"fs\", fs\);", flat(code(read(BLE_CPP)))).group(1)
    assert "(data.self_powered ? 0x2000 : 0)" in fs
    assert "(data.restored_flight ? 0x4000 : 0)" in fs
    # not said unless a builder sets it
    header = flat(code(read(BLE_H)))
    assert "bool self_powered = false;" in header
    assert "bool restored_flight = false;" in header
    oc = flat(code(read(OC_MAIN)))
    assert oc.count("ble_telem.self_powered = boot_token_powered;") == 1
    assert oc.count("ble_telem.restored_flight = restoredFlightInProgress();") == 1
    # what the app offers command 69 for is what command 69 goes by
    assert "else if (!restoredFlightInProgress())" in oc


def test_both_apps_read_the_same_bits_and_numbers():
    types = code(read(TYPES_H))
    codes = {name: int(re.search(r"\bFCS_NO_GNSS_WHY_%s\s*=\s*(\d+)" % name, types).group(1))
             for name in ("NONE", "NO_ANSWER", "NO_FIX", "LEFT_OUT")}
    assert codes == {"NONE": 0, "NO_ANSWER": 1, "NO_FIX": 2, "LEFT_OUT": 3}
    swift, kotlin = flat(code(read(SWIFT))), flat(code(read(KOTLIN)))
    reasons = swift[swift.index("enum NoGnssReason: Int {"):]
    assert re.findall(r"\bcase (\w+) = (\d+)", reasons[:reasons.index("}")]) == \
        [("noAnswer", "1"), ("noFix", "2"), ("leftOut", "3")]
    assert "gnssAbsentMode ? NoGnssReason(rawValue: (flight_status_bits >> 11) & 0x3) : nil" in swift
    reasons = kotlin[kotlin.index("enum class NoGnssReason("):]
    assert re.findall(r"\b([A-Z_]+)\((\d+),", reasons[:reasons.index("}")]) == \
        [("NO_ANSWER", "1"), ("NO_FIX", "2"), ("LEFT_OUT", "3")]
    assert "if (!gnssAbsentMode) return null val raw = (flightStatusBits shr 11) and 0x3" in kotlin
