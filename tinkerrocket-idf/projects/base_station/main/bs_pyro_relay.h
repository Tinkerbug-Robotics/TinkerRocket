#pragma once

// A relayed pyro test (35 continuity test, 36 test fire) in the uplink queue.
//
// It may wait there for 3 s and no longer (PyroTestAgePolicy.h). But a command
// goes out 8 times, and a hopping rocket takes one a frame, so each command
// ahead of it holds the queue for 4 s, or for 8 s with three hopping rockets in
// slots on a Base V3. In plain order that refused tests with nothing wrong:
//
//   the fire          the apps start the rocket's log at T-5 (command 23), and
//                     that was still going out at T-0
//   the test after    the apps stop the log at T+5 and test the continuity right
//   the fire          behind that. The test was dropped before its first
//                     transmission, and the app went on showing the reading from
//                     before the fire: "continuity still present", after every
//                     good fire
//   several channels  tapped one after the other: the first test held the queue
//                     until the others were too old
//
// So a pyro test goes ahead of a logging command, and of a heartbeat, which
// gives way to every command anyway (serviceHeartbeat). Continuity tests take
// turns. Nothing else changes places. A command that moves the radio (channel,
// hopping, region, slot) has to finish first, or the test goes out where the
// rocket no longer listens. And a fire keeps the operator's order: it does not
// pass a continuity test they sent before it (#1149 on the out computer).
//
// Pure, like bs_uplink_queue.h: tests_cpp/test_bs_pyro_relay.cpp.

#include <cstddef>
#include <cstdint>

#include "PyroTestAgePolicy.h"
#include "bs_uplink_queue.h"

namespace bs_pyro_relay {

inline constexpr uint8_t kCmdLogging  = 23;  // the rocket's log on or off
inline constexpr uint8_t kCmdContTest = 35;

// It changes nothing a pyro test depends on, and loses nothing by 3 s more.
inline bool givesWay(uint8_t cmd)
{
    return cmd == kCmdLogging || cmd == LORA_CMD_HEARTBEAT;
}

// Continuity tests at the head of the queue take turns: next goes the one with
// the fewest transmissions so far, the oldest of those first. Call it after a
// transmission. True when another command is at the head now.
inline bool takeTurns(bs_uplink_queue::Queue& q)
{
    size_t next = 0;
    for (size_t i = 0; i < q.size() && q.at(i).cmd() == kCmdContTest; i++)
    {
        const bs_uplink_queue::Entry& a = q.at(i);
        const bs_uplink_queue::Entry& b = q.at(next);
        const bool older = (int32_t)(a.arrived_ms - b.arrived_ms) < 0;
        if (a.sent < b.sent || (a.sent == b.sent && older)) next = i;
    }
    if (next == 0) return false;
    q.bringForward(next, 0);
    return true;
}

// Call it after every push. A pyro test goes ahead of the commands right in
// front of it that give way; any other command stays where it is. True when
// another command is at the head now.
inline bool place(bs_uplink_queue::Queue& q)
{
    if (q.empty() || !PyroTestAgePolicy::isPyroTest(q.at(q.size() - 1).cmd())) return false;
    const size_t last = q.size() - 1;
    size_t to = last;
    while (to > 0 && givesWay(q.at(to - 1).cmd())) to--;
    q.bringForward(last, to);
    const bool turned = takeTurns(q);
    return turned || (to == 0 && last > 0);
}

// The first pyro test that has waited too long, or size() when there is none.
// One with no transmission left does not count: it is over like any other
// command.
inline size_t firstTooOld(const bs_uplink_queue::Queue& q, uint32_t now_ms)
{
    size_t i = 0;
    for (; i < q.size(); i++)
    {
        const bs_uplink_queue::Entry& e = q.at(i);
        if (e.retries_left > 0 &&
            PyroTestAgePolicy::refuseInRelayQueue(e.cmd(), now_ms - e.arrived_ms)) break;
    }
    return i;
}

}  // namespace bs_pyro_relay
