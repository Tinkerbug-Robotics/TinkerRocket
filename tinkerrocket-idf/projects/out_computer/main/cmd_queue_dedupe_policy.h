#pragma once

#include <cstddef>
#include <cstdint>

#include "RocketComputerTypes.h"

// #837 item 11: decide whether a newly-arriving FC command is the SAME
// OPERATION as one already sitting in the OC's relay queue, and may
// therefore replace it in place ("latest value wins") rather than taking a
// slot of its own.
//
// The queue dedupes so a self-applying settings slider cannot flood it: drag
// a servo trim and the app emits a stream of SERVO_CONFIG_PENDING, of which
// only the final value matters. For those commands the payload IS the
// command, so matching on the command id alone is exactly right.
//
// It is wrong for PYRO_CONT_TEST and PYRO_FIRE_TEST. Their payload is a
// single CHANNEL byte (main.cpp passes `&ch, 1`), so "test channel 1" and
// "test channel 2" are two distinct operations that happen to share one
// command id. Keying on the id alone merged them: the queued entry's channel
// byte was overwritten 1 -> 2 and channel 1's test ceased to exist. Nothing
// reported it — no ack is sent for a QUEUED pyro test, and the LoRa uplink
// has no feedback channel at all (#285) — while the iOS per-channel "TESTING"
// indicator (#411) went on asserting for the full 2.5 s / 8 s relay window
// that the swallowed test was in flight, then reverted to the stale cached
// reading that #411 exists to suppress. An operator checking all four
// channels before walking back from the pad got one real measurement and
// three stale ones, with nothing to distinguish them.
//
// The rule below keeps the flood protection where it belongs — a repeated tap
// on the SAME channel still collapses — while giving different channels
// different slots.
//
// Pure header (the only dependency is the shared command-id constants) so the
// host suite can exercise it; the caller owns the queue and the locking.

// True for commands whose payload's first byte selects WHICH instance of the
// operation this is, rather than carrying the operation's whole value. For
// these, equal command ids are not sufficient for a dedupe match.
//
// Every other enqueue site passes a complete config struct (ServoConfigData,
// RollProfileData, MagCalApplyData, ...) where replacing the payload wholesale
// is the intended behaviour, so this list is exactly the two pyro tests.
inline constexpr bool cmdQueueKeyIncludesSelector(uint8_t cmd)
{
    return cmd == PYRO_CONT_TEST || cmd == PYRO_FIRE_TEST;
}

// #1708: the two halves of one on/off setting are ONE operation. Each half has
// its own command id, so keyed on the id alone a later DISABLE replaced an
// earlier queued DISABLE in that earlier slot, AHEAD of the ENABLE queued
// between them: taps OFF, ON, OFF with the FC rail off (the queue holds) gave
// [DISABLE, ENABLE], and the FC applied ENABLE last and saved it to its NVS,
// while the OC's readback ("sen") showed OFF. (The 11-18 review's host model
// of this queue; not run on a board.)
//
// Keyed on the setting instead, a tap takes the queued tap of that setting,
// whichever half it was, OUT of its slot, and is appended as the newest
// command (main.cpp: cmdQueueRemoveAt, then the normal append), so the FC gets
// the last choice, once, and after everything queued before it. The last part
// matters for flight stabilization: FLIGHT_STABILIZATION_CONFIG (cmd 65) carries an enable byte too,
// so a tap left in an earlier slot would run before a config queued after
// that slot, and the config's older enable would win.
//
// Only the settings the FC takes as a state, where the last choice is all
// that matters: roll control, the gain schedule, flight stabilization, and the camera's
// desired state. NOT the start/stop of a sequence (the sim, the ground test,
// a servo test or replay): their start is a one-shot that moves hardware
// (cmdIsOneShotActuating), and a stop must reach the sequence already running.
inline constexpr bool cmdQueueIsOnOffSetting(uint8_t cmd)
{
    return cmd == SERVO_CTRL_ENABLE || cmd == SERVO_CTRL_DISABLE ||
           cmd == GAIN_SCHED_ENABLE || cmd == GAIN_SCHED_DISABLE ||
           cmd == FLIGHT_STABILIZATION_ENABLE   || cmd == FLIGHT_STABILIZATION_DISABLE   ||
           cmd == CAMERA_START      || cmd == CAMERA_STOP;
}

// The id that names the operation: the ENABLE / START half of an on/off
// setting, any other command's own id.
inline constexpr uint8_t cmdQueueOperationId(uint8_t cmd)
{
    return (cmd == SERVO_CTRL_DISABLE) ? SERVO_CTRL_ENABLE
         : (cmd == GAIN_SCHED_DISABLE) ? GAIN_SCHED_ENABLE
         : (cmd == FLIGHT_STABILIZATION_DISABLE)   ? FLIGHT_STABILIZATION_ENABLE
         : (cmd == CAMERA_STOP)        ? CAMERA_START
         : cmd;
}

// Takes the entry `i` places from the head out of the ring, closing the gap
// (the entries after it move up one, in order). The caller holds the lock.
template <typename Entry, size_t N>
inline void cmdQueueRemoveAt(Entry (&ring)[N], size_t head, size_t& count, size_t i)
{
    if (i >= count) return;
    for (size_t k = i; k + 1 < count; k++)
    {
        ring[(head + k) % N] = ring[(head + k + 1) % N];
    }
    count--;
}

// The dedupe predicate. `queued_sel` / `new_sel` are the first payload byte
// (pass 0 when the entry carries no payload — selector-keyed commands always
// carry one, so the value is never consulted for the command-only case).
// A match means the new entry replaces the queued one: in its slot for a
// payload command (latest value wins, position kept), or by taking it out
// and going to the tail for an on/off setting (#1708, above).
inline constexpr bool cmdQueueSameOperation(uint8_t queued_cmd, uint8_t queued_sel,
                                            uint8_t new_cmd, uint8_t new_sel)
{
    if (cmdQueueOperationId(queued_cmd) != cmdQueueOperationId(new_cmd))
    {
        return false;
    }
    if (cmdQueueKeyIncludesSelector(new_cmd))
    {
        return queued_sel == new_sel;
    }
    return true;
}
