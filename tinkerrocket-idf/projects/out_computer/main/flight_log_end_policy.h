#pragma once

#include <stdint.h>

// #1782: a request to end the flight's log ends it only if the flight logged:
// the logger is logging, or the flight has pages written.
//
// On reaching PRELAUNCH the OC prepares the next flight
// (logger.prepareLogFile(); flightlogBeginFlight()). The flush task opens the
// session and erases the 80-block pre-allocation, and isFlightActive() turns
// true. Logging starts only at launch, so no page is written before it.
//
// A request to end the log while that prepared flight had not logged
// finalized it anyway. endLogging() does nothing on a session that is not
// logging (#1148), but flightlogEndFlight() checks only isFlightActive(), and
// its deferred finalize stamps the entry with logger.lastClosedSessionBytes():
// the size of the last session closed since the OC booted, an earlier sim's
// for one, or 0. The index then held a flight of that size over erased blocks:
//   - it lists in the apps and downloads as erased bytes (0xFF);
//   - its blocks are in the index, so boot recovery never frees them;
//   - it is the newest entry, so auto-evict takes real flights before it;
//   - on a real pad, the launch had no prepared flight left, and prepared one
//     (the erase, and any auto-evict) at liftoff.
//
// The requests that can reach a prepared flight:
//   - a sim Stop (BLE and LoRa cmd 7) on the pad: before the sim lifts off, or
//     a stray one on a real pad (#1113 refuses a stray Stop only in INFLIGHT);
//   - END_FLIGHT from the FC. It is sent only at a flight's end, but #1780's
//     review found two narrow ways for one to reach a flight prepared at
//     PRELAUNCH: a give-up on the tick the FC latched launch, and an END_FLIGHT
//     that a give-up owed, still unsent when a Stop ended the sim's log, that
//     reaches the flight the next PRELAUNCH prepared;
//   - the power-off and the OTA reboot, whose storage quiesce already tested
//     isLoggingActive().
//
// So each ends the log only if the flight logged. isLoggingActive() is true
// while the logger logs and while a stop already requested drains. The logger
// stops logging only when an end is requested (closeLogSession, after the
// drain), so a flight that holds data is still logging when the first request
// comes. The pages written cover a flight whose logger has closed but whose
// finalize failed: the next request finalizes it again, with its own session's
// bytes, as it did before. A prepared flight with neither stays open, and the
// next launch logs into it as it is: that is what it was prepared for.
//
// Not covered, as before:
//   - startLogging() only requests the start, and the flush task activates it
//     on its next pass. An end request in that pass finds the logger not
//     logging and no page written. It is skipped, as the logger's own #1148
//     guard always skipped it, and the log then runs on until the next end.
//   - The give-up on the tick the FC latched launch: if the OC saw the launch,
//     its END_FLIGHT can be handled (on the parse task) before loop_oc starts
//     the log. It now leaves no entry, but the log still starts after it and
//     stays open, the case #1780 accepted.
//
// Pure so tests_cpp/test_flight_log_end_policy.cpp can run it against the real
// TR_FlightLog.

namespace FlightLogEnd {

// Whether a request to end the flight's log (a sim Stop, END_FLIGHT, the
// storage quiesce) should end the session and finalize the flight.
// pages_written: the active flight's (TR_FlightLog::activePagesWritten()),
// 0 with no flight active.
inline constexpr bool endsLog(bool logging_active, uint32_t pages_written)
{
    return logging_active || pages_written > 0;
}

}  // namespace FlightLogEnd
