#pragma once
// #1787: a u-blox that goes silent is set up again.
//
// The driver configures the SAM-M10Q once, in begin(): 460800 baud, UBX-only
// output, auto NAV-PVT and NAV-SAT. Its carrier leaves V_BCKP open, so none
// of that survives a loss of the receiver's supply. A blip of the receiver's
// supply with the FC up (a pack bounce the supercap rides, a J1 contact)
// would bring it back at its factory rate with NMEA only, and nothing set it
// up again: the FC would fly the rest of the flight with no GNSS. Traced in
// the code; the blip itself has not been seen on a bench.
//
// The PX1105R and mosaic links already go back to probing after a silence
// (SkyTraqLink, MosaicLink). This is the u-blox's watch for the same event:
// once begin() has brought the receiver up, a NAV-PVT silence of kSilenceMs
// makes a relink due; a failed relink waits kRetryMs before the next. The
// silence counts only while the driver is polled: polls kPollGapMs or more
// apart restart it, so a starved poll task is not taken for a silent
// receiver. Pure, so it is host-tested (tests_cpp/test_ublox_link_watch.cpp).

#include <cstdint>

namespace ublox_link {

// NAV-PVT comes every epoch, with a fix or without, so at 18 Hz this is about
// 54 missed epochs. The PX1105R link's silence_ms.
inline constexpr uint32_t kSilenceMs = 3000;
// After a relink that found nothing (a receiver still unpowered, or gone).
inline constexpr uint32_t kRetryMs = 5000;
// Polls this far apart did not watch the stream between them.
inline constexpr uint32_t kPollGapMs = 1000;

struct Watch
{
    bool     armed = false;      // begin() brought the receiver up
    bool     retrying = false;   // the last relink found nothing
    uint32_t since_ms = 0;       // the last NAV-PVT, the last relink's end, or the watch's start
    uint32_t last_poll_ms = 0;
    uint32_t relinks = 0;        // relinks that set the receiver up again
    uint32_t failed = 0;         // relinks that did not
};

// begin() succeeded: the stream is up from here.
inline void start(Watch& w, uint32_t now_ms)
{
    w.armed = true;
    w.retrying = false;
    w.since_ms = now_ms;
    w.last_poll_ms = now_ms;
}

// Each poll, before it parses: a gap since the last poll restarts the silence.
inline void polled(Watch& w, uint32_t now_ms)
{
    if (w.armed && static_cast<uint32_t>(now_ms - w.last_poll_ms) >= kPollGapMs) w.since_ms = now_ms;
    w.last_poll_ms = now_ms;
}

// A NAV-PVT arrived.
inline void frame(Watch& w, uint32_t now_ms)
{
    w.since_ms = now_ms;
    w.retrying = false;
}

inline bool relinkDue(const Watch& w, uint32_t now_ms)
{
    return w.armed && static_cast<uint32_t>(now_ms - w.since_ms) >= (w.retrying ? kRetryMs : kSilenceMs);
}

// A relink ended at now_ms; ok when it set the receiver up again. A receiver
// set up again has kSilenceMs to send its first NAV-PVT.
inline void attempted(Watch& w, uint32_t now_ms, bool ok)
{
    w.since_ms = now_ms;
    w.last_poll_ms = now_ms;
    w.retrying = !ok;
    if (ok)
        w.relinks++;
    else
        w.failed++;
}

}  // namespace ublox_link
