"""Why the GNSS board's IMU dot is not green (FC_STATUS v4's gnss_imu_why, "gw"), as the firmware wires it.

The reason is decided in a pure, host-tested policy (tests_cpp/test_sdr_imu_status.cpp), but it reaches the apps
through code no host test builds: the flight computer's main.cpp (the one FC-side fact, a valid attitude sent to the
board lately, and the FC_STATUS frame), the out computer's main.cpp and the BLE telemetry builder. A merge that keeps
one side of the FC_STATUS block (the heading-gate branch edits the same lines) would still compile and leave every
other test green, so these tests read the source.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
IDF = os.path.join(ROOT, "tinkerrocket-idf")
FC_MAIN = os.path.join(IDF, "projects", "flight_computer", "main", "main.cpp")
OC_MAIN = os.path.join(IDF, "projects", "out_computer", "main", "main.cpp")
BLE_CPP = os.path.join(IDF, "components", "TR_BLE_To_APP", "TR_BLE_To_APP.cpp")
BLE_H = os.path.join(IDF, "components", "TR_BLE_To_APP", "TR_BLE_To_APP.h")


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


def test_the_flight_computer_notes_only_a_valid_attitude_it_sent():
    # att_live picks NO_ATT (the board sent no valid attitude: the heading gate holding it) from MATCHING:
    # an attitude frame sent with att_valid 0 must not count
    src = code(read(FC_MAIN))
    assert "static int64_t sdr_att_sent_us = INT64_MIN / 2;" in flat(src)
    step = body(src, "static void sdrAidStep()")
    stamp = ("if (sdr_aid::fcSubType(frame, len) == sdr_aid::kAttitude) { sdr_aid::Attitude att; "
             "if (sdr_aid::decode(frame, len, att) && att.att_valid) sdr_att_sent_us = now_us; }")
    assert stamp in step, step
    assert step.index("sdr_aid_sender.sent(now_us);") < step.index(stamp)   # only a frame that went out
    # stamped nowhere else
    assert len(re.findall(r"\bsdr_att_sent_us = ", flat(src))) == 2   # the declaration and the stamp


def test_the_status_frame_takes_the_dot_and_its_reason_from_one_verdict():
    src = flat(code(read(FC_MAIN)))
    blocks = re.findall(r"FcStatusData fc_status\{\};(.*?)memcpy\(fc_status_buf, &fc_status, sizeof\(fc_status_buf\)\);",
                        src)
    assert len(blocks) == 1, len(blocks)
    block = blocks[0]
    verdict = ("const sdr_imu_status::Verdict v = sdr_imu_tracker.verdict( sensor_collector_hw.gnssType() == "
               "GNSS_TYPE_SDR, t_us - sdr_att_sent_us < sdr_imu_status::Tracker::kAttLiveUs, t_us);")
    assert verdict in block, block
    flags = "fc_status.flags = fcStatusWithGnssImu(fc_status.flags, v.state);"
    why = "fc_status.gnss_imu_why = v.why;"
    assert block.index(verdict) < block.index(flags) < block.index(why)
    # the colour and the reason from the same verdict, never a second read of the tracker
    assert "sdr_imu_tracker.state(" not in block


def test_the_out_computer_keeps_the_reason_beside_the_dot_and_sends_it_from_both_builders():
    src = flat(code(read(OC_MAIN)))
    store = ("fc_gnss_imu.store(fcStatusGnssImu(payload, payload_len), std::memory_order_relaxed); "
             "fc_gnss_imu_why.store(fcStatusGnssImuWhy(payload, payload_len), std::memory_order_relaxed);")
    assert src.count(store) == 1
    # a reason only with an amber or red dot from a recent FC_STATUS (fcGnssImuNow's staleness)
    why_now = body(code(read(OC_MAIN)), "static uint8_t fcGnssImuWhyNow()")
    assert why_now == ("const uint8_t gi = fcGnssImuNow(); if (gi != SH_DEGRADED && gi != SH_BAD) return 0; "
                       "return fc_gnss_imu_why.load(std::memory_order_relaxed);"), why_now
    # the OFF builder and the main one
    assert src.count("ble_telem.gnss_imu = fcGnssImuNow(); ble_telem.gnss_imu_why = fcGnssImuWhyNow();") == 2
    assert src.count("gnss_imu_why = ") == 2


def test_the_ble_frame_sends_the_reason_after_the_dot_only_while_amber_or_red():
    src = flat(code(read(BLE_CPP)))
    gi_gw = ('if (data.gnss_imu != 0) { addUint("gi", data.gnss_imu); } '
             'if (data.gnss_imu >= 2 && data.gnss_imu_why != 0) { addUint("gw", data.gnss_imu_why); }')
    assert gi_gw in src
    assert src.count('"gw"') == 1
    # an empty "af" is left out (its 8 B keep a V10's pad frame whole with "gw"); the apps read it absent as ""
    assert src.count('addString("af"') == 1
    assert 'if (data.active_file && data.active_file[0]) { addString("af", data.active_file); }' in src
    # 0 unless a builder sets it: the base station's builders never send "gw"
    assert "uint8_t gnss_imu_why = 0;" in flat(code(read(BLE_H)))
