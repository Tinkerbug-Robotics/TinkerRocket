#pragma once
#include <stdint.h>

#include "RocketComputerTypes.h"
#include "UplinkAddressPolicy.h"

// How old a pyro ground-test command may be when a board acts on it.
//
// A continuity test (command 35 on Bluetooth and on the LoRa uplink, a
// momentary arm) and a test fire (36) mean "now". Every stop on the way can
// hold one back, though, and what it held used to run as soon as the way was
// clear: long after the operator's countdown, perhaps with somebody at the
// rocket. The stops:
//
//   the out computer's Bluetooth ring   its loop takes no command while it
//                                       streams a flight file (up to minutes,
//                                       and nothing cancels a download), while
//                                       it recovers a log after power-on, and
//                                       while it deletes or lists files
//   its LoRa inbox                      the same loop
//   its queue for the flight computer   moves only when the flight computer
//                                       polls
//   the answer staged for that poll     the flight computer itself was stuck
//   the base station's uplink queue     waits for a frequency scan, for the
//                                       rocket to listen, or for the region's
//                                       hourly airtime
//
// So each stop refuses a pyro test it has had for too long. A refused command
// is gone. Nothing keeps it for later: the operator starts the test again.
//
// Pure, so tests_cpp/test_pyro_test_age_policy.cpp pins it.
namespace PyroTestAgePolicy {

// From the command's arrival at a board to the moment that board acts on it.
//
// Long enough for everything a healthy board does. A pass of the out
// computer's loop takes about 1 ms (20 ms with the rail off), so a full ring of
// 16 is through in 0.3 s; the longest stall seen on the bench was 745 ms. A
// test fire that finds the flight computer busy with another queued command
// reaches it 1.25 s after it arrived (five polls of 250 ms), and its last repeat
// 0.5 s later.
//
// Short enough for the operator: the apps ask them to stay back for 5 s after a
// fire, and call a rocket silent after 3 s.
inline constexpr uint32_t kMaxAgeMs = 2000;

// The same for a continuity test in the queue for the flight computer. Each
// command there takes a second (three deliveries and an idle poll), so the
// fourth of four channels tapped in a row is delivered 3 to 4.5 s after it
// arrived. A test fire never waits behind them: the apps count down 10 s first.
inline constexpr uint32_t kContTestQueueMaxAgeMs = 5000;

// The same for the base station's uplink queue, up to the last transmission.
// The rocket answers nothing, so a command goes out 8 times, in the gaps
// between the rockets' own frames. Simulated with the real gate rules
// (bs_uplink_txwin.h) at SF8/BW250, the 8 take 1 to 1.8 s with one to three
// rockets on one channel. A hopping rocket takes one a frame, so 6 of the 8
// fit. With the rocket's own limit on top, a relayed fire still falls inside
// the 5 s the apps ask for.
inline constexpr uint32_t kRelayMaxAgeMs = 3000;

// The reason byte of the refusal the app gets (TR_BLE_To_APP
// sendPyroTestRefusal). 1 to 3 are the rail, the flight and the pack.
inline constexpr uint8_t kRefusalTooOld = 4;

// The two commands by their number on Bluetooth and the LoRa uplink ...
inline bool isPyroTest(uint8_t ble_cmd)
{
    return UplinkAddressPolicy::mustNameOneRocket(ble_cmd);
}

// ... and by the number the out computer gives them for the flight computer.
inline constexpr bool isFcPyroTest(uint8_t fc_cmd)
{
    return fc_cmd == PYRO_CONT_TEST || fc_cmd == PYRO_FIRE_TEST;
}

// The Bluetooth number of the flight computer's PYRO_* command, for the
// refusal frame.
inline constexpr uint8_t bleCmdOf(uint8_t fc_cmd)
{
    return (fc_cmd == PYRO_FIRE_TEST) ? 36 : 35;
}

// A command just taken from the Bluetooth ring or the LoRa inbox.
inline bool refuseOnArrival(uint8_t ble_cmd, uint32_t age_ms)
{
    return isPyroTest(ble_cmd) && age_ms > kMaxAgeMs;
}

// A command in the out computer's queue for the flight computer, or in the slot
// it is delivered from. The age counts from its arrival at the out computer.
inline constexpr bool refuseInFcQueue(uint8_t fc_cmd, uint32_t age_ms)
{
    return (fc_cmd == PYRO_FIRE_TEST) ? age_ms > kMaxAgeMs
         : (fc_cmd == PYRO_CONT_TEST) ? age_ms > kContTestQueueMaxAgeMs
         : false;
}

// A command the flight computer has just read from the out computer.
inline constexpr bool refuseOnFlightComputer(uint8_t fc_cmd, uint32_t age_ms)
{
    return isFcPyroTest(fc_cmd) && age_ms > kMaxAgeMs;
}

// A command in the base station's uplink queue.
inline bool refuseInRelayQueue(uint8_t ble_cmd, uint32_t age_ms)
{
    return isPyroTest(ble_cmd) && age_ms > kRelayMaxAgeMs;
}

// For a stop that cannot tell when a command arrived, only when it last knew
// that none was waiting: a command found now is at most that old.
//
//   the LoRa inbox        last found empty (the radio's own receive time runs
//                         late when the interrupt was missed, and the UART
//                         modem has none)
//   the flight computer   last good answer from the out computer: a command it
//                         sees for the first time now was staged after that
//
// Before the first mark() the age is unknown and counts as too old.
struct LastClear
{
    bool     seen  = false;
    uint32_t at_ms = 0;

    void mark(uint32_t now_ms)
    {
        seen  = true;
        at_ms = now_ms;
    }

    uint32_t ageMs(uint32_t now_ms) const
    {
        return seen ? now_ms - at_ms : UINT32_MAX;
    }
};

}  // namespace PyroTestAgePolicy
