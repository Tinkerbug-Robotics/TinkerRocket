"""The flight loop sends its 500 Hz record by RecordSchedule (host-tested in tests_cpp/test_record_schedule.cpp).

main.cpp is not host-built (ESP-IDF), so this reads its source: the schedule decides, on the pass's own clock, and no
second timer counted from the send is left beside it. The console reports the rate the link took.
"""
import os
import re

MAIN = os.path.join(os.path.dirname(__file__), "..", "..", "tinkerrocket-idf", "projects", "flight_computer", "main",
                    "main.cpp")


def source():
    with open(MAIN) as fh:
        return re.sub(r"\s+", " ", re.sub(r"//[^\n]*", "", fh.read()))


def test_the_record_goes_out_when_the_schedule_says():
    src = source()
    assert src.count("non_sensor_schedule.due(") == 1
    i = src.index("if (non_sensor_schedule.due(logic_now_us, non_sensor_tx_period_us)) {")
    assert "enqueueI2STx(NON_SENSOR_MSG," in src[i:i + 300]
    assert src.count("enqueueI2STx(NON_SENSOR_MSG,") == 1
    assert "last_non_sensor_tx_time_us" not in src


def test_the_console_reports_the_records_the_link_took():
    src = source()
    assert "lt_records = i2s_tx_ns_ok - lt_records_seen;" in src
    assert src.count("loop: cnt=%lu/s records=%lu/s") == 2
