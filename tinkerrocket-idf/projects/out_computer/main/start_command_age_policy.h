#pragma once
#include <stdint.h>

#include "PyroTestAgePolicy.h"
#include "RocketComputerTypes.h"

// A command that moves or starts something is not run late.
//
// The out computer's loop takes no command while it streams a flight file to a
// phone (up to minutes, and nothing cancels a download), while it recovers a
// log after power-on, and while it deletes or lists files. A start that came in
// meanwhile used to run when that was over: the fins moved, or a simulated
// flight began, minutes after the operator had asked for it. None of these can
// ignite anything, because a simulated flight keeps the ARM rail and the fire
// lines low. The pyro tests have a rule of their own (PyroTestAgePolicy.h).
//
// A refused start is gone: the operator sends it again, and the app says so
// (Refusals, below). A stop is never refused for its age, because it still stops
// what is running.
//
// Pure, so tests_cpp/test_start_command_age_policy.cpp pins it.
namespace StartCommandAgePolicy {

// How long a start may wait for this board's loop, and how long it may stand
// still in the queue for the flight computer. The pyro tests' limit, for the
// same reasons: a healthy loop is through a full ring of 16 in 0.3 s. So a servo
// test slider, which sends a command at every step, is never refused.
inline constexpr uint32_t kMaxAgeMs = PyroTestAgePolicy::kMaxAgeMs;

inline constexpr uint8_t kSimConfig      = 5;
inline constexpr uint8_t kSimStart       = 6;
inline constexpr uint8_t kSimStop        = 7;
inline constexpr uint8_t kGroundTest     = 15;
inline constexpr uint8_t kGroundTestStop = 16;
inline constexpr uint8_t kServoTest      = 24;
inline constexpr uint8_t kServoTestStop  = 25;
inline constexpr uint8_t kServoReplay    = 29;   // no app sends it; its stop is 30

// The starts by their number on Bluetooth.
inline constexpr bool isBleStart(uint8_t cmd)
{
    return cmd == kSimConfig || cmd == kSimStart || cmd == kGroundTest ||
           cmd == kServoTest || cmd == kServoReplay;
}

// The ones a base station can relay. On the LoRa uplink 15 is the list of radio
// channels instead, and that has to get through however late it is.
inline constexpr bool isUplinkStart(uint8_t cmd)
{
    return cmd == kSimConfig || cmd == kSimStart || cmd == kServoTest;
}

// Every command from the Bluetooth ring and from the LoRa inbox passes here
// before it runs. One gate for both: they start the same simulation.
//
// The apps send a simulation as its config (5) and, 0.3 to 1 s later, its start
// (6). If the loop comes back between the two limits, the config is too old and
// the start is not, and the start alone would fly the config of the simulation
// before. So after a refused config no simulation starts until a new config has
// come. The same after a refused start: a base station sends each of the two up
// to 8 times, and the radio keeps only the last frame for a busy loop, so all
// the configs may be lost when a late repeat of the start is read.
class Gate
{
public:
    // True: the command must not run.
    bool refuseBle(uint8_t cmd, uint32_t age_ms) { return isBleStart(cmd) && refuse(cmd, age_ms); }
    bool refuseUplink(uint8_t cmd, uint32_t age_ms) { return isUplinkStart(cmd) && refuse(cmd, age_ms); }

private:
    bool refuse(uint8_t cmd, uint32_t age_ms)
    {
        const bool too_old = age_ms > kMaxAgeMs;
        if (cmd == kSimConfig) needs_sim_config_ = too_old;
        if (cmd == kSimStart && too_old) needs_sim_config_ = true;
        return too_old || (cmd == kSimStart && needs_sim_config_);
    }

    bool needs_sim_config_ = false;
};

// In the queue for the flight computer, in the slot it is served from, and in
// the answer staged for the next poll.
//
// No limit on the age here. Each command takes a second (three deliveries and an
// idle poll), so a servo test opened right after connecting waits up to 15 s
// behind the app's settings, and 20 s behind a full queue, with nothing wrong.
// What must not happen is that a start stands still in a queue that does not
// move, and runs when it moves again: the flight computer hung, or this board's
// loop went off to stream a file. So a start goes once no answer has been staged
// for kMaxAgeMs while it waited. A healthy flight computer asks every 250 ms,
// and holds its polls for at most 1 s while a launch detector counts.
//
// The simulation's config stays: it starts nothing, and the next simulation
// brings its own.
//
// waited_ms: since it was queued. since_answer_ms: since this board last staged
// an answer for a poll.
inline constexpr bool refuseInFcQueue(uint8_t fc_cmd, uint32_t waited_ms, uint32_t since_answer_ms)
{
    return cmdIsOneShotActuating(fc_cmd) && !PyroTestAgePolicy::isFcPyroTest(fc_cmd) &&
           waited_ms > kMaxAgeMs && since_answer_ms > kMaxAgeMs;
}

// The start a Bluetooth command belongs to: 6, 15 or 24. 0 for all others, and
// for the servo replay, because no app waits for one.
inline constexpr uint8_t startOf(uint8_t cmd)
{
    return (cmd == kSimConfig || cmd == kSimStart || cmd == kSimStop) ? kSimStart
         : (cmd == kGroundTest || cmd == kGroundTestStop)             ? kGroundTest
         : (cmd == kServoTest || cmd == kServoTestStop)               ? kServoTest
         : 0;
}

// The same for the number the out computer gives a start for the flight computer.
inline constexpr uint8_t startOfFcCommand(uint8_t fc_cmd)
{
    return (fc_cmd == SIM_START_CMD)      ? kSimStart
         : (fc_cmd == GROUND_TEST_START)  ? kGroundTest
         : (fc_cmd == SERVO_TEST_PENDING) ? kServoTest
         : 0;
}

// The refused starts the app has yet to hear of (TR_BLE_To_APP
// sendStartRefusal). Without that it goes on showing the simulation or the
// ground test it asked for.
//
// It hears of them once the Bluetooth ring is empty, not at each refusal. So a
// ring full of late slider steps gives one message, and a start gives none when
// its stop or a newer start was behind it in the ring: the app would take the
// message for the test that is running.
class Refusals
{
public:
    void refused(uint8_t cmd) { waiting_ |= bit(startOf(cmd)); }

    // A start or a stop that was not refused, or the app has been told.
    void settled(uint8_t cmd) { waiting_ &= ~bit(startOf(cmd)); }

    // The next one to tell: 6, 15 or 24. 0: none.
    uint8_t next() const
    {
        return (waiting_ & bit(kSimStart))   ? kSimStart
             : (waiting_ & bit(kGroundTest)) ? kGroundTest
             : (waiting_ & bit(kServoTest))  ? kServoTest
             : 0;
    }

private:
    static constexpr uint32_t bit(uint8_t start) { return (start == 0) ? 0U : (1UL << start); }

    uint32_t waiting_ = 0;
};

}  // namespace StartCommandAgePolicy
