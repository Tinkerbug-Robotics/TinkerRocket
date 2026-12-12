"""What the receiver tracks before its first fix (FC_STATUS v5's gnss_tracked and gnss_cn0_max, "gt"), as the firmware
wires it.

The word and its rules are pure and host-tested (tests_cpp/test_gnss_tracking.cpp, test_rocket_computer_types.cpp,
test_telemetry_json_packer.cpp), but they reach the apps through code no host test builds: the PX1105R driver's
frame handler, the flight computer's main.cpp (the per-satellite table and the FC_STATUS frame), the out computer's
main.cpp and the BLE telemetry builder. A merge that keeps one side of any of those blocks would still compile and
leave every other test green, so these tests read the source.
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
PX_CPP = os.path.join(IDF, "components", "TR_GNSSReceiverPX1105R_Serial", "TR_GNSSReceiverPX1105R_Serial.cpp")
AUTO_CPP = os.path.join(IDF, "components", "TR_Sensor_Collector", "gnss_auto_driver.cpp")
COLLECTOR_CPP = os.path.join(IDF, "components", "TR_Sensor_Collector", "TR_Sensor_Collector.cpp")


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


def test_the_px1105r_driver_keeps_the_word_of_every_channel_list():
    # the receiver sends 0xE7 once a second with or without a fix: the word and its time from each one that decodes
    src = flat(code(read(PX_CPP)))
    handler = ("case skytraq::MSG_SV_CH_STATUS: if (skytraq::decodeSvChStatus(body, len, channels_)) { "
               "have_channels_ = true; "
               "track_ms_.store(static_cast<uint32_t>(nowUs() / 1000), std::memory_order_relaxed); "
               "track_word_.store(gnssTrackWord(channels_.tracked, channels_.cn0_max), std::memory_order_relaxed);")
    assert handler in src
    assert src.count("track_word_.store(") == 1
    # nothing before the first report, and nothing once the reports stop (a silent link): never a stale count.
    # The report's time is read before the clock: the other way round, a report that came between the two
    # would be newer than "now", its age would wrap, and a fresh count would read as none.
    tracking = body(code(read(PX_CPP)), "uint16_t TR_GNSSReceiverPX1105RSerial::tracking() const")
    assert tracking == (
        "const uint32_t at_ms = track_ms_.load(std::memory_order_relaxed); "
        "const uint32_t word = track_word_.load(std::memory_order_relaxed); "
        "const uint32_t age_ms = static_cast<uint32_t>(nowUs() / 1000) - at_ms; "
        "return (word == GNSS_TRACK_UNKNOWN || age_ms > kTrackStaleMs) ? GNSS_TRACK_UNKNOWN "
        ": static_cast<uint16_t>(word);"), tracking


def test_only_the_px1105r_answers_through_the_auto_driver():
    # the mosaic-G5 and the gnss-sdr-dev board give no count, and a u-blox's comes from its per-satellite table
    auto = body(code(read(AUTO_CPP)), "uint16_t TR_GNSSAuto::tracking() const")
    assert auto == ("#if defined(TR_GNSS_AUTO_RAW) && TR_GNSS_AUTO_RAW "
                    "if (type_ == GNSS_TYPE_PX1105R) return px().tracking(); "
                    "#endif return GNSS_TRACK_UNKNOWN;"), auto
    collector = body(code(read(COLLECTOR_CPP)), "uint16_t SensorCollector::getGNSSTracking() const")
    assert collector == (
        "#if (defined(TR_GNSS_DRIVER_AUTO) && TR_GNSS_DRIVER_AUTO) || "
        "(defined(TR_GNSS_DRIVER_PX1105R) && TR_GNSS_DRIVER_PX1105R) "
        "return gnss_receiver.tracking(); #else return GNSS_TRACK_UNKNOWN; #endif"), collector


def test_the_flight_computer_notes_the_table_it_already_takes_and_nothing_else():
    # no new poll of any receiver: the per-satellite table is noted where the flight loop takes it for the log
    src = flat(code(read(FC_MAIN)))
    assert "static gnss_track::SatTable gnss_sat_track;" in src
    take = ("if (sensor_collector.getGNSSSatData(gnss_sat_data)) { "
            "gnss_sat_track.note(gnss_sat_data, esp_timer_get_time()); "
            "(void)enqueueI2STx(GNSS_SAT_MSG,")
    assert take in src
    assert src.count("gnss_sat_track.note(") == 1
    assert src.count("getGNSSSatData(") == 1


def test_the_status_frame_carries_the_drivers_word_or_the_tables():
    src = flat(code(read(FC_MAIN)))
    blocks = re.findall(r"FcStatusData fc_status\{\};(.*?)memcpy\(fc_status_buf, &fc_status, sizeof\(fc_status_buf\)\);",
                        src)
    assert len(blocks) == 1, len(blocks)
    block = blocks[0]
    fill = ("const uint16_t track = gnss_track::pick(sensor_collector_hw.getGNSSTracking(), "
            "gnss_sat_track.now(esp_timer_get_time())); "
            "fc_status.gnss_tracked = gnssTrackSats(track); fc_status.gnss_cn0_max = gnssTrackCn0(track);")
    assert fill in block, block
    # both bytes from the one word, set once
    assert src.count("fc_status.gnss_tracked =") == 1 and src.count("fc_status.gnss_cn0_max =") == 1
    # the whole record goes out: v5's bytes are its last two
    assert "uint8_t fc_status_buf[sizeof(FcStatusData)];" in src


def test_the_out_computer_keeps_the_word_and_sends_it_only_without_a_fix():
    raw = code(read(OC_MAIN))
    src = flat(raw)
    assert "static std::atomic<uint16_t> fc_gnss_track{GNSS_TRACK_UNKNOWN};" in src
    store = "fc_gnss_track.store(fcStatusGnssTrack(payload, payload_len), std::memory_order_relaxed);"
    assert src.count(store) == 1
    # read only from a recent FC_STATUS (the same 1.5 s as the GNSS IMU dot's), and only without a fix
    now = body(raw, "static uint16_t fcGnssTrackNow(bool have_fix)")
    assert now == ("if ((millis() - fc_status_last_ms) >= 1500U) return GNSS_TRACK_UNKNOWN; "
                   "return gnssTrackForApps(fc_gnss_track.load(std::memory_order_relaxed), have_fix);"), now
    assert src.count("fc_gnss_track") == 3   # the word, its store, its one reader
    # the OFF builder (no fix record there) and the main one (the fix record's own fix_mode)
    assert src.count("ble_telem.gnss_track = fcGnssTrackNow(false);") == 1
    assert src.count("ble_telem.gnss_track = "
                     "fcGnssTrackNow(latest_gnss_valid && gnssTrackHaveFix(gnss.fix_mode));") == 1
    assert src.count("gnss_track = ") == 2
    # "nsat" is still the satellites in the fix, from the fix record alone
    assert src.count("ble_telem.num_sats = (int)gnss.num_sats;") == 1


def test_the_lora_frame_and_the_base_station_are_untouched():
    # LoRa has no room (its satellite field has 6 bits): a base station's relay sends no "gt", and the apps then
    # show what they showed before
    assert "gnss_track" not in read(BS_MAIN)
    oc = flat(code(read(OC_MAIN)))
    assert "lora.gnss_track" not in oc and "lora.gnss_tracked" not in oc
    # 0xFFFF unless a builder sets it: the base station's builders never do
    assert "uint16_t gnss_track = 0xFFFF;" in flat(code(read(BLE_H)))
    # the BLE component does not include RocketComputerTypes.h, so its "not sent" is the literal: the same value
    assert "static constexpr uint16_t GNSS_TRACK_UNKNOWN = 0xFFFFu;" in flat(code(read(TYPES_H)))


def test_the_ble_frame_sends_it_last_and_only_where_there_is_room():
    src = flat(code(read(BLE_CPP)))
    tail = ('if (data.active_file && data.active_file[0]) { addString("af", data.active_file); } '
            'if (data.gnss_track != 0xFFFF) { pk.addUintIfRoom("gt", data.gnss_track); } '
            "pk.finish();")
    # after every field the frame owes and straight before the frame closes: it takes only the room they left,
    # so a frame that was whole without "gt" never gets a "tr":1 for it
    assert tail in src
    assert src.count('"gt"') == 1
    assert src.count("addUintIfRoom(") == 1
    # "nsat" keeps its meaning and its place
    assert src.count('addInt("nsat", data.num_sats);') == 1
