#pragma once
#include <math.h>
#include <stdint.h>

#include "modem_config_ack.h"   // kFreqEpsilonMhz

// #1709 — is the daughterboard still on the config this host gave it, and is
// it still answering?
//
// The modem announces a reboot with ONE unacknowledged BOOT frame
// (radio_board main.cpp: sendIdentity(MSG_BOOT)).  UartModemBackend's
// re-push after a BOOT is durable, but only once that frame arrives: lose it
// to a UART CRC error, a resync or an overrun of the host's RX ring, and the
// modem runs its boot defaults (915 MHz, SF8, BW250) while the host keeps
// transmitting on a channel the base station is not listening to, and keeps
// counting each TX as a success.  A lost HOP_FREQ (fire-and-forget) splits the
// pair the same way.  And a modem that hangs without rebooting kept
// modem_alive_ true for the rest of the session: the power-cycle re-attach
// only ran after a failed begin().
//
// The host already polls GET_STATUS every 2 s.  This judges each reply:
//
//   * REBOOTED: the modem's uptime went backwards, or grew by much less than
//     the host's clock since the last reply (a second reboot inside one poll
//     interval).  Handled as the BOOT would have been.  The modem's
//     config_ok cannot say this: it starts at "applied" on every boot.
//   * OFF ITS CONFIG: the on-air frequency or SF differs from the host's
//     on two judged replies in a row.  Re-push.  A reply is not judged while
//     it cannot be compared: inside a SET_CONFIG ack wait or a scan, with a
//     re-push already pending, or when a HOP_FREQ went out after the
//     GET_STATUS it answers (the modem took the poll first and reports the
//     frequency before the hop).
//   * SILENT: kMissedPollsToCycle polls in a row with no STATUS reply at all
//     (10 s).  Power-cycle it through the existing re-attach, the #412 hammer.
//     Only a reply to our own poll proves both directions of the link, which
//     is why other traffic does not count.
//
// The re-push and the re-attach are UartModemBackend's existing durable
// paths; this only decides when to ask for them.  Pure and host-tested
// (tests_cpp/test_modem_status_watch.cpp), like modem_config_ack.h.
namespace modem_status_watch
{

static constexpr uint8_t  kMismatchesToRepush   = 2;     // judged replies in a row
static constexpr uint8_t  kMissedPollsToCycle   = 5;     // at 2 s a poll: 10 s
// The modem's uptime must grow with the host's clock between two replies.  A
// reply held in the host's RX path by a loop stall shortens nothing, it only
// lengthens the host's interval, so the slack is the longest stall tolerated
// before a reply reads as a reboot.
static constexpr uint32_t kRebootSlackMs        = 1500;

enum class Action : uint8_t
{
    None,
    Rebooted,     // as a BOOT: its queue is empty and it is on its defaults --
                  // drop the in-flight TX, fail a scan, queue the re-push
    Repush,       // off the config, still running: queue the re-push
    PowerCycle,   // silent: drop the rail and re-attach
};

struct State
{
    bool     have_status    = false;
    uint32_t last_uptime_ms = 0;    // the modem's, at its last reply
    uint32_t last_rx_ms     = 0;    // the host's, when that reply arrived
    uint8_t  mismatches     = 0;
    uint8_t  missed_polls   = 0;
    bool     reply_due      = false;   // a GET_STATUS is out, unanswered
    bool     hop_since_poll = false;   // a HOP_FREQ went out after it
};

// A new link (begin, a re-attach) or a BOOT: start over.  After a BOOT the
// next reply's uptime is lower than the last, and that reboot is handled.
inline void reset(State& s) { s = State{}; }

// A GET_STATUS is going out now.  Counts the previous one if it went
// unanswered; PowerCycle once kMissedPollsToCycle in a row have.
inline Action onPoll(State& s)
{
    if (s.reply_due && s.missed_polls < 255) ++s.missed_polls;
    s.reply_due      = true;
    s.hop_since_poll = false;
    if (s.missed_polls >= kMissedPollsToCycle)
    {
        s.missed_polls = 0;
        s.reply_due    = false;
        return Action::PowerCycle;
    }
    return Action::None;
}

// A HOP_FREQ went out.
inline void onHop(State& s) { s.hop_since_poll = true; }

// The host's config changed (a SET_CONFIG acked): a run of mismatches against
// the old one means nothing now.
inline void onConfigApplied(State& s) { s.mismatches = 0; }

struct Reply
{
    uint32_t uptime_ms;        // ModemStatusData::uptime_ms
    float    on_air_freq_mhz;  // ModemStatusData::current_freq_mhz
    uint8_t  on_air_sf;        // ModemStatusData::current_sf
};

struct Want
{
    float   freq_mhz;
    uint8_t sf;
};

// A STATUS reply arrived at host time now_ms.  `comparable` is false inside a
// SET_CONFIG ack wait or a scan, or with a re-push already pending.
inline Action onStatus(State& s, const Reply& r, const Want& want,
                       uint32_t now_ms, bool comparable)
{
    s.missed_polls = 0;
    s.reply_due    = false;

    bool rebooted = false;
    if (s.have_status)
    {
        const uint32_t grew    = r.uptime_ms - s.last_uptime_ms;
        const uint32_t elapsed = now_ms - s.last_rx_ms;
        // Backwards (signed, so the modem's 49.7-day wrap is not a reboot),
        // or a fresh boot inside the interval.
        rebooted = (int32_t)grew < 0 ||
                   (elapsed > kRebootSlackMs && grew < elapsed - kRebootSlackMs);
    }
    s.have_status    = true;
    s.last_uptime_ms = r.uptime_ms;
    s.last_rx_ms     = now_ms;
    if (rebooted)
    {
        s.mismatches = 0;
        return Action::Rebooted;
    }

    if (!comparable || s.hop_since_poll) return Action::None;   // the count stands
    const bool off = !(fabsf(r.on_air_freq_mhz - want.freq_mhz) <=
                       modem_config_ack::kFreqEpsilonMhz) ||
                     r.on_air_sf != want.sf;
    if (!off)
    {
        s.mismatches = 0;
        return Action::None;
    }
    if (++s.mismatches < kMismatchesToRepush) return Action::None;
    s.mismatches = 0;
    return Action::Repush;
}

}  // namespace modem_status_watch
