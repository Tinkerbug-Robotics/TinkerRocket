//
//  ScanStart.swift
//  TinkerRocketApp
//
//  Whether a base station hears a rocket in flight, and what that means for a
//  frequency scan (#2157, GAP-U18): the base station hears no rocket while it
//  scans, so a scan may not start during a flight. The update of a base
//  station asks HeardFlight too (RocketUpdatePlan.computerStartRefusal).
//  Android twin: core/session ScanStart.kt. Both suites run the same cases,
//  tests_cpp/fixtures/app_behavior/update_and_scan_checks.json, so change the
//  two together.
//

import Foundation

/// Does a base station hear a rocket in flight?
nonisolated enum HeardFlight {

    /// How long a rocket last heard in flight still counts. The base station
    /// keeps its own lock for as long (`LOG_INFLIGHT_SAFETY_MS`): a rocket
    /// that flew out of range is most likely still in the air.
    static let window: TimeInterval = 20 * 60

    /// `age` is how long ago that rocket's last packet came. A simulated
    /// flight counts, as it does for the boards: they refuse by the state
    /// alone.
    static func inFlight(_ rockets: [(state: String, age: TimeInterval)]) -> Bool {
        rockets.contains { $0.state == "INFLIGHT" && $0.age <= window }
    }
}

extension BLEDevice {
    /// Whether this base station hears a rocket in flight now. The app cannot
    /// see every case the base station counts (a rocket that restarted in
    /// flight keeps it locked): `ScanStart.refused` and
    /// `RocketUpdateText.boardRefusal` say what it answers then.
    func hearsRocketInFlight(now: Date = Date()) -> Bool {
        HeardFlight.inFlight(remoteRockets.map {
            (state: $0.telemetry.state, age: now.timeIntervalSince($0.lastSeen))
        })
    }
}

/// Why Start Scan is off. The raw value is the case table's name for it.
nonisolated enum ScanStartRefusal: String, Equatable {
    case notConnected
    case heardInFlight

    /// Stands under the gray button.
    var message: String {
        switch self {
        case .notConnected:  return "Connect to the base station first."
        case .heardInFlight: return "A rocket the base station hears is in flight."
        }
    }
}

nonisolated enum ScanStart {

    /// The command that starts a scan, and the "start" byte of the base
    /// station's refusal of it, `[0xD6][60][reason]`.
    static let command: UInt8 = 60

    /// Why a scan may not start now, or nil when it may.
    static func refusal(isConnected: Bool, heardInFlight: Bool) -> ScanStartRefusal? {
        guard isConnected else { return .notConnected }
        if heardInFlight { return .heardInFlight }
        return nil
    }

    /// The card over Start Scan: what a scan is for, and what it costs.
    static let introTitle = "Find the noisy channels here"
    static func intro(channels: Int, dwellMs: Double) -> String {
        guard let time = duration(channels: channels, dwellMs: dwellMs) else {
            return "The base station hears no rocket until a scan ends."
        }
        return "The scan takes \(time). " + deaf
    }

    private static let deaf = "The base station hears no rocket until it ends."

    /// The base station goes over the channels this often, and is on each for
    /// the dwell time and about 2 ms more. It takes a dwell of 5 to 500 ms.
    static let passes = 5
    static func seconds(channels: Int, dwellMs: Double) -> Double {
        Double(passes * channels) * (min(max(dwellMs, 5), 500) + 2) / 1000
    }

    /// How long a scan takes, as it stands in a row: "about 9 s". Nil without
    /// a channel to scan.
    static func duration(channels: Int, dwellMs: Double) -> String? {
        guard channels > 0 else { return nil }
        let s = seconds(channels: channels, dwellMs: dwellMs)
        return s < 120 ? "about \(Int(s.rounded(.up))) s" : "about \(Int((s / 60).rounded(.up))) min"
    }

    /// In the place of Start Scan while one runs. `secondsLeft` is the base
    /// station's own count ("bscn").
    static let runningTitle = "Scanning…"
    static func running(secondsLeft: Int?) -> String {
        guard let s = secondsLeft, s > 0 else { return deaf }
        return "About \(s) s left. " + deaf
    }

    /// How long to wait for a result before it counts as lost: half as long
    /// again as the scan, and what the base station needs to pause a hopping
    /// rocket first.
    static func resultWait(channels: Int, dwellMs: Double) -> TimeInterval {
        max(75, seconds(channels: channels, dwellMs: dwellMs) * 1.5 + 30)
    }

    /// How far it is, 0 to 1, by that count and the scan that was started; nil
    /// before the base station has sent one.
    static func done(secondsLeft: Int?, channels: Int, dwellMs: Double) -> Double? {
        let whole = seconds(channels: channels, dwellMs: dwellMs)
        guard let s = secondsLeft, s > 0, whole > 0 else { return nil }
        return max(0, 1 - Double(s) / whole)
    }

    /// The wait for a result ran out. The base station sends nothing when it
    /// drops a scan for another reason than a flight (busy, a range it does
    /// not take).
    static let noResult = "The base station sent no scan result. Nothing was changed. Start the scan again."

    /// The base station said that it did not start the scan. `reason` is from
    /// the list of the pyro refusals (docs/architecture/protocols.md); it
    /// sends 2 only.
    static func refused(reason: UInt8) -> String {
        let what = "The base station did not start the scan"
        switch reason {
        case 2:
            // It holds on to a rocket that restarted in flight too, so this
            // does not say "is in flight".
            return what + ": a rocket it heard in flight has not reported landing. "
                + "Scan after the rocket has landed."
        case 4:
            return what + ": the command waited too long. Start the scan again."
        default:
            return what + " (reason \(reason)). Start the scan again."
        }
    }
}
