#pragma once
// sensor_core_prio.h — the FC's task priorities on its sensor core (core 0,
// config::SENSOR_CORE), highest first. One place, so the order holds as a
// whole: the collector's polls (TR_Sensor_Collector.cpp) and main.cpp's I2S
// sender, V_SCAP sense and raw-GNSS tasks all take theirs from here.
//
// #1798: the raw-GNSS filter's epoch builder ("GNSS meas") ran at priority 0,
// tskIDLE_PRIORITY, in one ready list with the idle task. With time slicing on
// and the idle task never yielding (IDF v6.0: configUSE_TIME_SLICING 1,
// configIDLE_SHOULD_YIELD 0), the two alternate every tick, so the builder had
// about half of the time core 0 had left and its build_us read twice its CPU
// time. It now sits one level above idle and still below the filter, which
// preempts it: the builder runs only while the filter sleeps, as designed.
// That took one more level, and every task above moved up one with it, so each
// keeps its old order and its old company:
//   - the I2S sender stays above the filter and alone at its level: beside a
//     task it time-slices with, its queue overflowed once (main.cpp, the
//     sender's creation);
//   - V_SCAP's few hundred us a second stay beside the filter;
//   - the GNSS and magnetometer polls stay together, under the IMU poll.
// The main task (ESP_TASK_MAIN_PRIO, 1) runs setup_fc() on core 0 and then
// returns. From startRawShadow() to its end (a restored flight's recovery, the
// flight task's creation) it now sits below the filter, which preempts it,
// and beside the builder, which takes every other tick while it has an epoch
// to build: before, it time-sliced with the filter and the builder waited for
// it. Both raw tasks sleep between passes (4 and 5 ms); what it costs a
// recovery boot is not measured. The two bench tasks on this core take a level
// from here too: mb_bench the GNSS poll's, I2S Mon the filter's.
//
// Host-tested in tests_cpp/test_sensor_core_prio.cpp; the creations are
// checked by tests/unit/test_sensor_core_prio_wiring.py.

#include <stdint.h>

namespace SensorCorePrio
{

constexpr uint8_t kIdle      = 0;   // tskIDLE_PRIORITY: core 0's idle task
constexpr uint8_t kRawMeas   = 1;   // "GNSS meas": the raw filter's epoch builder
constexpr uint8_t kRawFilter = 2;   // "Raw GNSS": the raw-GNSS filter
constexpr uint8_t kScapSense = 2;   // "V_SCAP": the V10's hold-up cap sense, beside the filter
constexpr uint8_t kI2sSender = 3;   // "I2S Sender": the FC->OC stream
constexpr uint8_t kGnssPoll  = 4;   // "Poll GNSS Data"
constexpr uint8_t kMagPoll   = 4;   // "Poll Mag Data"
constexpr uint8_t kImuPoll   = 5;   // "Poll IMU Data"

static_assert(kRawMeas > kIdle, "the builder above idle, or it shares every tick with it (#1798)");
static_assert(kRawMeas < kRawFilter, "the builder below the filter, which preempts it");
static_assert(kScapSense == kRawFilter, "V_SCAP beside the filter, as it was");
static_assert(kRawFilter < kI2sSender, "the I2S sender above the filter");
static_assert(kI2sSender < kGnssPoll && kI2sSender < kMagPoll, "and alone at its level, under the polls");
static_assert(kGnssPoll == kMagPoll, "the GNSS and magnetometer polls together");
static_assert(kGnssPoll < kImuPoll, "the IMU poll above everything else on the core");

}  // namespace SensorCorePrio
