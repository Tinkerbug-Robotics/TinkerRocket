#pragma once

// A relayed servo test (24, its stop 25) or simulation (config 5, start 6, stop
// 7) in the uplink queue. The rocket takes whatever it hears for a new command,
// so one that this board sends late moves the fins, or starts a simulated
// flight, late. Neither can ignite anything. What went wrong here:
//
//   the slider     both apps send the angles at every half degree. One drag of a
//                  second filled the queue, the rest of it was dropped, and the
//                  fins followed for up to 14 s and stopped short
//   the stop       waited behind those angles, or was dropped as well
//   a standstill   a frequency scan holds the queue for 9 s, the region's hourly
//                  airtime for much longer. What waited went out afterwards
//
// So newer angles take out the ones that still wait, a newer simulation takes
// out the older one, and a stop what it stops. A stop always gets in
// (bs_uplink_queue.h, kStopDepth) and is never too old. A start that waited too
// long is not sent, and neither is a simulation whose config was not.
//
// Pure, like bs_uplink_queue.h: tests_cpp/test_bs_start_relay.cpp.

#include <bitset>
#include <cstddef>
#include <cstdint>

#include "PyroTestAgePolicy.h"
#include "RocketComputerTypes.h"
#include "bs_uplink_queue.h"

namespace bs_start_relay {

using bs_uplink_queue::Entry;
using bs_uplink_queue::Queue;

inline constexpr uint8_t kEveryone = 0xFF;   // the address every rocket takes

static_assert(bs_uplink_queue::isStop(BLE_BS_CMD_SIM_STOP) &&
              bs_uplink_queue::isStop(BLE_BS_CMD_SERVO_TEST_STOP));
// Both, to each rocket a base station follows and to everyone.
static_assert(bs_uplink_queue::kStopDepth >= 2 * (LORA_TX_SLOT_COUNT + 1));

// The commands that must not go out late. The simulation's config is one of
// them: it belongs to the start behind it.
inline constexpr bool isStart(uint8_t cmd)
{
    return cmd == BLE_BS_CMD_SIM_CONFIG || cmd == BLE_BS_CMD_SIM_START ||
           cmd == BLE_BS_CMD_SERVO_TEST_ANGLES;
}

// How long a start may have waited in this board's Bluetooth ring for its loop.
// The pyro tests' limit, for the same reasons.
inline constexpr uint32_t kMaxRingMs = PyroTestAgePolicy::kMaxAgeMs;

// How long a start may wait in the queue while the queue cannot move.
//
// Its age says nothing there. Each command goes out 8 times and the config goes
// before the start, so with nothing wrong the last repeat of a start is out 2 to
// 5 s after it came on one channel, 8 s with a hopping rocket, 16 s with three of
// them in slots, and 24 s with those on a Base V3. A scan that has to be caught
// holds the queue for only 9 s. Nor does the time since the last transmission:
// the airtime a channel allows can hold a hopping rocket's commands for 8 s, when
// another rocket's went out on the same channels before.
//
// What tells them apart is why the queue waits. A gap between the rockets' own
// frames is the healthy link's pace and does not count (moved_ms). A scan, the
// region's airtime, a radio that cannot send and a loop that hangs count. On a
// healthy link only this board's own transmission does that, for 0.1 s, and for
// 2.1 s with the longest command at the slowest setting (SF12/BW125).
//
// (Simulated with the real gate rules, bs_uplink_txwin.h and bs_hop_follow.h, at
// SF8/BW250 with one to three rockets.)
inline constexpr uint32_t kMaxStandstillMs = 3000;

// And in all, however the queue moved: after two minutes nobody expects it any
// more. Behind a full queue, the slowest of those links needs 96 s.
inline constexpr uint32_t kMaxWaitMs = 120000;

// The start has waited too long: it is dropped, with the repeats it has left. The
// rocket may have missed the ones that went out, and would run a late one. One
// with no transmission left is over like any other command.
//
// moved_ms: when the queue last moved, or waited for nothing but a gap between
// the rockets' frames.
inline bool tooLate(const Entry& e, uint32_t now_ms, uint32_t moved_ms)
{
    if (!isStart(e.cmd()) || e.retries_left == 0) return false;
    const uint32_t waited = now_ms - e.arrived_ms;
    const uint32_t stood  = now_ms - moved_ms;
    return waited > kMaxWaitMs || (waited > kMaxStandstillMs && stood > kMaxStandstillMs);
}

// Commands a rocket in flight refuses (the rocket's InflightRefusalPolicy). At a
// setting with listening turns (LoraHopSchedule.h) none reaches it before it has
// landed. Held until then they would be carried out at touchdown: the camera
// switched, the log stopped, a simulation started. So they are dropped, like the
// rocket does with them at every other setting. A pyro test is on the rocket's
// list too, but has its own limit here, which tells the app (bs_pyro_relay.h).
inline constexpr bool dropInFlight(uint8_t cmd)
{
    return cmd == 1 || cmd == BLE_BS_CMD_SIM_CONFIG || cmd == BLE_BS_CMD_SIM_START ||
           cmd == 23 || cmd == 28;
}

// The first of them that waits for this rocket, or size() when there is none.
// Wherever it waits, not only at the head: a heartbeat is held in front of the
// others for the whole flight (bench 2026-12-29: Camera pressed in flight went
// out two seconds after touchdown).
inline size_t firstToDropInFlight(const Queue& q, uint8_t rid)
{
    size_t i = 0;
    while (i < q.size() && !(dropInFlight(q.at(i).cmd()) &&
                             (q.at(i).buf[2] == rid || q.at(i).buf[2] == kEveryone)))
    {
        i++;
    }
    return i;
}

// The rockets whose last simulation config was refused, or left the queue before
// it was out in full. Their start would fly the config of the simulation before,
// so none goes out until a newer config is queued.
class SimGate
{
public:
    // The queue took a command, or refused it.
    void offered(uint8_t cmd, uint8_t rid, bool queued)
    {
        if (cmd != BLE_BS_CMD_SIM_CONFIG) return;
        if (rid != kEveryone) lost_[rid] = !queued;
        else if (queued)      lost_.reset();
        else                  lost_.set();
    }
    // A command is about to leave the queue.
    void leaves(const Entry& e)
    {
        if (e.retries_left != 0) offered(e.cmd(), e.buf[2], false);
    }
    bool refuses(uint8_t cmd, uint8_t rid) const
    {
        return cmd == BLE_BS_CMD_SIM_START && (rid == kEveryone ? lost_.any() : lost_[rid]);
    }

private:
    std::bitset<256> lost_;   // by rocket id
};

// A command just taken from the Bluetooth ring. True: it waited there too long
// and is not queued.
inline bool refuseOnArrival(SimGate& gate, uint8_t cmd, uint8_t rid, uint32_t age_ms)
{
    if (!isStart(cmd) || age_ms <= kMaxRingMs) return false;
    gate.offered(cmd, rid, false);
    return true;
}

// Does a new command to rid take out this one? A command to every rocket and one
// to a single rocket meet: the apps send to everyone until a rocket is in focus.
inline bool takesOut(uint8_t cmd, uint8_t rid, const Entry& e)
{
    const uint8_t to = e.buf[2];
    if (to != rid && to != kEveryone && rid != kEveryone) return false;
    if (e.cmd() == BLE_BS_CMD_SERVO_TEST_ANGLES)
        return cmd == BLE_BS_CMD_SERVO_TEST_ANGLES || cmd == BLE_BS_CMD_SERVO_TEST_STOP;
    return isStart(e.cmd()) && (cmd == BLE_BS_CMD_SIM_CONFIG || cmd == BLE_BS_CMD_SIM_STOP);
}

// Take out what a new command replaces or stops, with the repeats it has left.
// Call it before the push. The new command goes to the end of the queue like any
// other: angles that kept the old place would hold up what waits behind it, a
// pyro test above all, for as long as the slider moves.
//
// True when another command is at the head now. Angles that follow angles there
// do not count: they go on with the wait of the older ones. A slider would start
// it anew at every step otherwise, and nothing would go out while it moves.
inline bool takeOut(Queue& q, SimGate& gate, uint8_t cmd, uint8_t rid)
{
    bool head_out = false;
    for (size_t i = q.size(); i-- > 0;)
    {
        if (!takesOut(cmd, rid, q.at(i))) continue;
        gate.leaves(q.at(i));
        q.removeAt(i);
        if (i == 0) head_out = true;
    }
    return head_out && !(q.empty() && cmd == BLE_BS_CMD_SERVO_TEST_ANGLES);
}

// The same stop for the same rocket still waits: it starts over where it is. A
// second one would wait behind whatever came in between. True: do not queue it.
inline bool renewStop(Queue& q, uint8_t cmd, uint8_t rid, uint8_t retries)
{
    if (!bs_uplink_queue::isStop(cmd)) return false;
    for (size_t i = 0; i < q.size(); i++)
    {
        if (q.at(i).cmd() != cmd || q.at(i).buf[2] != rid) continue;
        if (i == 0) q.head()->retries_left = retries;   // only the head has used any
        return true;
    }
    return false;
}

// The first command that must not be sent, or size() when there is none.
inline size_t firstToDrop(const Queue& q, const SimGate& gate, uint32_t now_ms, uint32_t moved_ms)
{
    size_t i = 0;
    while (i < q.size() && !tooLate(q.at(i), now_ms, moved_ms) &&
           !gate.refuses(q.at(i).cmd(), q.at(i).buf[2]))
    {
        i++;
    }
    return i;
}

}  // namespace bs_start_relay
