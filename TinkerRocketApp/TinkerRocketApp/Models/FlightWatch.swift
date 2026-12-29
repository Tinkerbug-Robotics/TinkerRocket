//
//  FlightWatch.swift
//  TinkerRocketApp
//
//  What the Flight card says of a flight beyond the rocket's own numbers
//  (#2157 `T07-S8`): the clock from launch, each parachute the app saw open,
//  and about when the rocket is down. Android twin: FlightWatch.kt; the cases
//  are in tests_cpp/fixtures/app_behavior/flight_watch.json.
//

import Foundation

/// One rocket's flight as seen from here, and the words for it.
struct FlightSeen: Equatable {
    struct Canopy: Equatable {
        let kind: DeploymentKind
        let altAglM: Double
        let at: Date
    }

    /// By the phone's clock, good to about a second. nil when the app did not
    /// see the rocket leave the pad.
    var launchedAt: Date?
    var hasLanded = false
    /// nil while it flies, and when the landing was only heard of later: the
    /// link usually dies at touchdown and is back on the walk.
    var landedAt: Date?
    var canopies: [Canopy] = []
    var touchdownAt: Date?
    /// When it should be down, with nothing heard since (`TouchdownPredictor`).
    var overdueAt: Date?

    private func isOverdue(_ now: Date) -> Bool { !hasLanded && overdueAt.map { now >= $0 } ?? false }

    /// "T+43 s", "T+2:05"; after the landing the time it took. Not once nobody
    /// knows whether the rocket still flies.
    func clock(now: Date) -> String? {
        guard let launchedAt, !isOverdue(now), !hasLanded || landedAt != nil else { return nil }
        let s = (landedAt ?? now).timeIntervalSince(launchedAt)
        return s < 3600 ? Self.clock(s) : nil
    }

    private static func clock(_ seconds: TimeInterval) -> String {
        let s = max(0, Int(seconds))
        return s < 60 ? "T+\(s) s" : String(format: "T+%d:%02d", s / 60, s % 60)
    }

    /// "Drogue Seen T+23 s at 1562 ft". "Seen", because it is worked out from
    /// how fast the rocket falls: the rocket itself does not say.
    func canopyLines(system: UnitSystem) -> [String] {
        canopies.map { canopy in
            let name = switch canopy.kind {
            case .drogue: "Drogue"
            case .main:   "Main"
            case .chute:  "Chute"
            }
            let when = launchedAt.map { Self.clock(canopy.at.timeIntervalSince($0)) + " " } ?? ""
            return "\(name) Seen \(when)at \(UnitFormatter.altitude(canopy.altAglM, system: system))"
        }
    }

    /// "Touchdown in About 45 s".
    func touchdown(now: Date) -> String? {
        guard !hasLanded, let touchdownAt else { return nil }
        if isOverdue(now) { return "Should Be Down by Now" }
        let left = touchdownAt.timeIntervalSince(now)
        if left < 10 { return "Touchdown in a Few Seconds" }
        let s = Int((left / 5).rounded()) * 5
        return "Touchdown in About " + (s < 120 ? "\(s) s" : "\(Int((left / 60).rounded())) min")
    }
}

/// Feeds a rocket's packets to the same two detectors as the voice
/// (`FlightAnnouncer`), so the card and the voice say the same; but always,
/// with the voice off too, and for every rocket.
struct FlightWatch {
    private(set) var seen = FlightSeen()

    /// Heard this close together, nothing was missed in between.
    private static let gap: TimeInterval = 3

    private let deployment = DeploymentWatcher()
    private let touchdown = TouchdownPredictor()
    private var isFlying = false
    /// A first packet in flight by then came right after the launch.
    private var padUntil: Date?
    private var lastHeardAt: Date?

    /// - Parameters:
    ///   - padGapMs: how far apart the rocket spaces its packets on the pad
    ///     (`LoraPadPacing`); in flight it sends twice a second everywhere.
    ///   - recovery: the recovery settings of this rocket, nil when it is not
    ///     known which one it is.
    mutating func note(_ t: TelemetryData, now: Date, padGapMs: () -> Int = { 0 },
                       recovery: () -> RecoveryProfile? = { nil }) {
        guard t.data_status == .live else { return }
        let landed = t.landed_flag || t.state == "LANDED"
        let launched = landed || t.launch_flag || t.state == "INFLIGHT"
        // Bluetooth and the radio are heard by turns, one a little behind.
        if launched, !landed, seen.hasLanded, let lastHeardAt, now.timeIntervalSince(lastHeardAt) <= Self.gap { return }
        // On the pad again, or up again with nothing heard from the pad.
        if !launched || (seen.hasLanded && !landed) { startOver() }
        guard launched else {
            padUntil = now.addingTimeInterval(Double(padGapMs()) / 1000 + Self.gap)
            return
        }
        if !isFlying {
            isFlying = true
            if let padUntil, now <= padUntil { seen.launchedAt = now }
            padUntil = nil
        }
        if landed, !seen.hasLanded {
            seen.hasLanded = true
            if let lastHeardAt, now.timeIntervalSince(lastHeardAt) <= Self.gap { seen.landedAt = now }
        }
        lastHeardAt = now

        guard t.past_apogee, !landed else { return }
        let recovery = recovery()
        if case let .deployed(kind, altAglM) = deployment.step(
            now: now, altitudeRateMps: t.altitude_rate, altAglM: t.pressure_alt,
            afterApogee: true, landed: false, profile: recovery) {
            seen.canopies.append(.init(kind: kind, altAglM: altAglM, at: now))
        }
        guard t.state == "INFLIGHT" else { return }
        touchdown.observe(now: now, altAglM: t.pressure_alt, altitudeRateMps: t.altitude_rate, profile: recovery)
        seen.touchdownAt = touchdown.predictedTouchdownAt
        seen.overdueAt = touchdown.callDueAt
    }

    private mutating func startOver() {
        seen = FlightSeen()
        deployment.reset()
        touchdown.reset()
        isFlying = false
        padUntil = nil
        lastHeardAt = nil
    }
}
