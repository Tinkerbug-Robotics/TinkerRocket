//
//  LinkLoss.swift
//  TinkerRocketApp
//
//  What the app does by itself when a board's link drops, and the words the
//  dashboard and the voice have for it (owner, 2026-12-28, #2157).
//
//  A board that dropped stays down until the flier connects to it again
//  (owner, 2026-12-04), with two exceptions: the restart that a confirmed Power
//  Off causes, and the base station on the dashboard.  Both end by themselves.
//
//  Android twin: LinkLoss.kt.  Both apps run the cases in
//  tests_cpp/fixtures/app_behavior/pinned_rows.json ("linkLoss" and
//  "linkWords"), words included.
//

import Foundation

enum LinkLoss {
    /// From the drop, not from the tap: closing the flight log can take 10 s
    /// before the board restarts.
    static let powerOffSec: TimeInterval = 30
    static let baseStationSec: TimeInterval = 120
    /// A flaky base station is left alone at its third drop in this time.
    static let dropsWithinSec: TimeInterval = 300
    static let dropsThatEndIt = 3

    /// How long the app looks by itself for a board whose link has just
    /// dropped; nil: it waits for the Reconnect button.
    ///
    /// - Parameters:
    ///   - onDashboard: it is the base station of the page.
    ///   - poweringOff: Power Off was confirmed, and what came of it was not
    ///     seen before the link went.
    ///   - earlierDrops: how long ago this board dropped before, in seconds.
    static func looksFor(isBaseStation: Bool, onDashboard: Bool, poweringOff: Bool,
                         earlierDrops: [TimeInterval]) -> TimeInterval? {
        guard isBaseStation else { return poweringOff ? powerOffSec : nil }
        let drops = earlierDrops.filter { $0 < dropsWithinSec }.count + 1
        return onDashboard && drops < dropsThatEndIt ? baseStationSec : nil
    }

    // MARK: - Words

    static func lostText(_ sec: TimeInterval) -> String { "Lost \(RocketFreshness.ageText(max(0, sec)))" }
    static let looking = "Looking…"
    static let reconnect = "Reconnect"
    static let stop = "Stop"

    static let powerOffSent = "Power Off Sent"
    /// Under "Pyro NOT KNOWN", while nobody has seen the flight computer off.
    static let notSeenOff = "The board restarts to power off, which ends the connection."
        + " The app has not seen the flight computer off yet."
    static let treatAsArmed = "Treat as armed."
    /// Under "Pyro SAFE", from live Bluetooth data only.
    static let safe = "The flight computer is off, so no channel can fire. The battery is still connected."

    static let baseStationLostSpoken = "Base station disconnected"
    static let baseStationBackSpoken = "Base station connected"
}

/// A board whose link dropped by itself. The dashboard keeps what it said last,
/// with its true age. Nothing can be sent to it.
struct LostLink: Identifiable {
    enum Looking: Equatable {
        case no
        /// By itself, up to then.
        case until(Date)
        /// Reconnect was tapped: until it connects or the flier stops it.
        case untilFound
        /// It looked and stopped. A connect that still comes through is too late.
        case ended
    }

    let id: UUID
    /// The instance that had the link, as the drop left it.
    let device: BLEDevice
    let droppedAt: Date
    /// Power Off was confirmed, and nobody has seen what came of it.
    let poweringOff: Bool
    var looking = Looking.no

    var isLooking: Bool {
        switch looking {
        case .until, .untilFound: return true
        case .no, .ended:         return false
        }
    }

    /// Whether a connect that comes through at `now` is one nobody waits for
    /// any more. iOS holds a pending connect while the app sleeps, past any
    /// timer of the app's.
    func isTooLate(at now: Date) -> Bool {
        switch looking {
        case .until(let limit): return now >= limit
        case .ended:            return true
        case .no, .untilFound:  return false
        }
    }
}
