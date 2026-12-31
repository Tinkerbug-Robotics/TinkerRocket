#pragma once
// Roll control ("sen", BLE / LoRa cmd 14) and the gain schedule ("gs",
// cmd 22) in the OC's config readback: which copy it serves, the FC's own
// from its config report (ConfigReportData::roll_ctrl) or the OC's cache of
// the last command the phone or base station sent, and which one it is
// ("sensrc", "gssrc": "fc" or "oc").
//
// #1708. The readback used to be the cache alone, so an FC that never got a
// command, applied one other than the operator's last (the queue's
// reordering, #1708), or lost its setting to an NVS erase, still read as the
// operator's choice, and both apps took it into the rocket's settings when
// they connected. The FC's copy is what it flies, so it is served whenever it
// can be trusted to be current, and the apps take only that one.
//
// It cannot be while a command the OC staged for that setting is still on its
// way: the FC sends a report before it takes a command queued with its rail
// off, so that report still holds the old value, and a connect then would
// take the old value into the settings. A staged command is settled only once
// no command for that setting is left with the OC (none queued, none being
// served, and the last one served not still on its way: the FC reads each
// response one poll late) and a report arrives. Its value then either is the
// one staged (confirmed) or is not (given up: the FC refused it, as a board
// with no servo pins does, or never got it, or a later command in the queue
// put it back). Either way the FC's copy is served from then on. The antenna
// offset's rule (antenna_readback_policy.h), stricter in one way: a report
// that already carries the value staged settles nothing while a command for
// the setting is still queued, so it does not rely on the queue holding one
// command per setting (the OC's held both halves of a tap pair while they were
// separate operations, #1708).
//
// Nothing is sent back to an FC that holds no record of its own: its default
// is what it will fly, and the readback shows it.
//
// Without a report that carries the byte (none since the OC booted, or an FC
// older than #1708, whose report ends before it), or with the FC's rail off,
// there is nothing of the FC's to serve.
//
// Pure so the rule is host-testable (tests_cpp/test_roll_readback_policy.cpp);
// main.cpp (rollReadback, settleStagedRoll, stageRollSetting) gathers the
// inputs and owns the locking.

#include <cstddef>
#include <cstdint>

namespace RollReadbackPolicy {

struct Inputs
{
    bool rail_on            = false;  // the FC's rail is on (pwr_pin_on)
    bool report_valid       = false;  // a config report has arrived since the OC booted
    bool report_has_roll    = false;  // and it carries roll_ctrl
    bool staged_unconfirmed = false;  // a command the OC staged for this setting is not yet settled
};

// True: serve the FC's report ("fc"). False: serve the OC's cache ("oc").
inline bool serveFc(const Inputs& in)
{
    return in.rail_on && in.report_valid && in.report_has_roll && !in.staged_unconfirmed;
}

// A setting's bit in the report's roll_ctrl byte.
inline bool reportedOn(uint8_t roll_ctrl, uint8_t bit)
{
    return ((roll_ctrl >> bit) & 1U) != 0U;
}

// Is a command for the setting whose halves are `on_cmd` / `off_cmd` still
// with the OC: anywhere in the ring of `count` entries from `head`, in the
// serving slot (`serving_cmd`), or the last one served and not yet read by
// the FC (`retiring_cmd`, 0 for none)? The caller holds the queue's lock.
template <typename Entry, size_t N>
inline bool settingStillQueued(const Entry (&ring)[N], size_t head, size_t count,
                               uint8_t serving_cmd, uint8_t retiring_cmd,
                               uint8_t on_cmd, uint8_t off_cmd)
{
    if (serving_cmd == on_cmd || serving_cmd == off_cmd) return true;
    if (retiring_cmd == on_cmd || retiring_cmd == off_cmd) return true;
    for (size_t i = 0; i < count && i < N; i++)
    {
        const uint8_t c = ring[(head + i) % N].cmd;
        if (c == on_cmd || c == off_cmd) return true;
    }
    return false;
}

// One setting's staged command.
struct Stage
{
    uint8_t     on_cmd;
    uint8_t     off_cmd;
    uint8_t     bit;           // ConfigReportData::RC_*
    const char* name;
    bool        unconfirmed;
    bool        staged;        // the value the OC staged
};

enum class Settle : uint8_t
{
    NONE,        // nothing staged, or a command for it still with the OC
    CONFIRMED,   // the report holds the value staged
    GAVE_UP,     // it does not: the FC refused it, never got it, or a later command undid it
};

// A report that carries roll_ctrl (`reported`), against one setting's staged
// command: settled once no command for the setting is left with the OC.
template <typename Entry, size_t N>
inline Settle settle(Stage& st, uint8_t reported, const Entry (&ring)[N], size_t head, size_t count,
                     uint8_t serving_cmd, uint8_t retiring_cmd)
{
    if (!st.unconfirmed) return Settle::NONE;
    if (settingStillQueued(ring, head, count, serving_cmd, retiring_cmd, st.on_cmd, st.off_cmd))
        return Settle::NONE;
    st.unconfirmed = false;
    return reportedOn(reported, st.bit) == st.staged ? Settle::CONFIRMED : Settle::GAVE_UP;
}

}  // namespace RollReadbackPolicy
