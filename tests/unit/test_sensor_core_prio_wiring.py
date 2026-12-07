"""#1798: every task the FC creates on its sensor core takes its priority from sensor_core_prio.h.

The raw-GNSS filter's epoch builder ran at priority 0, in one ready list with core 0's idle task, and so got about
half of the core's spare time. It now runs one level above idle, and every task above it moved up one level with it
(TR_Sensor_Collector/sensor_core_prio.h, host-tested in tests_cpp/test_sensor_core_prio.cpp). That order holds only
if each creation takes its level from the header: one task left at a literal level would sit beside a task it was
never meant to time-slice with. main.cpp and TR_Sensor_Collector.cpp are not host-built, so these tests read the
source.
"""
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
MAIN_CPP = os.path.join(ROOT, "tinkerrocket-idf", "projects", "flight_computer", "main", "main.cpp")
COLLECTOR_CPP = os.path.join(ROOT, "tinkerrocket-idf", "components", "TR_Sensor_Collector", "TR_Sensor_Collector.cpp")
I2S_MONITOR_H = os.path.join(ROOT, "tinkerrocket-idf", "projects", "flight_computer", "main", "i2s_tx_monitor.h")


def read(path):
    with open(path) as fh:
        return fh.read()


def strip_comments(src):
    src = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
    return re.sub(r"//[^\n]*", "", src)


def creations(src):
    """Each xTaskCreatePinnedToCore(...) call: its seven arguments, comments stripped."""
    code = strip_comments(src)
    out = []
    for m in re.finditer(r"\bxTaskCreatePinnedToCore\s*\(", code):
        depth, i = 1, m.end()
        while depth:
            c = code[i]
            depth += c == "("
            depth -= c == ")"
            i += 1
        body = code[m.end() : i - 1]
        args, depth, cur = [], 0, ""
        for c in body:
            if c in "([{":
                depth += 1
            elif c in ")]}":
                depth -= 1
            if c == "," and depth == 0:
                args.append(cur.strip())
                cur = ""
            else:
                cur += c
        args.append(cur.strip())
        out.append(args)
    return out


def by_name(calls, name):
    return [a for a in calls if len(a) == 7 and a[1] == '"%s"' % name]


def test_main_cpp_creates_each_sensor_core_task_at_its_named_level():
    calls = creations(read(MAIN_CPP))
    want = {
        "Raw GNSS": "SensorCorePrio::kRawFilter",
        "GNSS meas": "SensorCorePrio::kRawMeas",
        "I2S Sender": "SensorCorePrio::kI2sSender",
        "V_SCAP": "SensorCorePrio::kScapSense",
    }
    for name, prio in want.items():
        found = by_name(calls, name)
        assert found, "no creation of %r in main.cpp" % name
        for args in found:
            assert args[4] == prio, "%r is created at %r, not %s" % (name, args[4], prio)


def test_the_builder_has_both_of_its_creations_at_its_level():
    # one for the P4 images' larger stack, one for the others
    assert len(by_name(creations(read(MAIN_CPP)), "GNSS meas")) == 2


def test_the_collector_creates_its_polls_at_their_named_levels():
    calls = creations(read(COLLECTOR_CPP))
    want = {
        "Poll IMU Data": "SensorCorePrio::kImuPoll",
        "Poll GNSS Data": "SensorCorePrio::kGnssPoll",
        "Poll Mag Data": "SensorCorePrio::kMagPoll",
    }
    for name, prio in want.items():
        found = by_name(calls, name)
        assert len(found) == 1, "expected one creation of %r, found %d" % (name, len(found))
        assert found[0][4] == prio, "%r is created at %r, not %s" % (name, found[0][4], prio)
    assert len(calls) == 3, "a task the collector creates that this test does not know: %r" % [a[1] for a in calls]


def test_the_bench_tasks_on_the_sensor_core_keep_their_company():
    # never for flight, but a bench that time-slices with the I2S sender
    # measures a core it changed: mb_bench at the GNSS poll's level, as it was,
    # and the I2S monitor at the filter's
    (bench,) = by_name(creations(read(MAIN_CPP)), "mb_bench")
    assert bench[4] == "SensorCorePrio::kGnssPoll"
    (mon,) = by_name(creations(read(I2S_MONITOR_H)), "I2S Mon")
    assert mon[4] == "SensorCorePrio::kRawFilter"


def test_no_task_on_the_sensor_core_takes_a_literal_level():
    # every creation pinned to the sensor core names its level, the bench's too
    for path in (MAIN_CPP, COLLECTOR_CPP, I2S_MONITOR_H):
        for args in creations(read(path)):
            core = args[6]
            on_sensor_core = core in ("config::SENSOR_CORE", "i2s_sender_core", "imu_execution_core", "core", "0")
            if not on_sensor_core:
                continue
            assert args[4].startswith("SensorCorePrio::"), "%s: %r on the sensor core at %r" % (
                os.path.basename(path),
                args[1],
                args[4],
            )
