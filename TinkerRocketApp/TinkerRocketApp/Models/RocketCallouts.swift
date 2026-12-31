//
//  RocketCallouts.swift
//  TinkerRocketApp
//
//  What the app says of a rocket outside a flight's own callouts (#2157
//  `T01-S6`, `T05-S6`, `GAP-E5`).  For every rocket on the dashboard; the
//  flight's callouts stay one rocket's (`FlightAnnouncer`).
//
//  Two things only, by the owner's rule of 2026-12-29 that on the pad the
//  voice is kept for what means "do not fly":
//
//  - a rocket that was Ready to fly and turned red: "Do not fly", with why;
//  - the radio no longer hearing a rocket, and hearing it again.
//
//  Never said: "Ready to fly", an orange "Not ready", a rocket that came good
//  again, and a Bluetooth link that dropped or came back, a base station's or
//  a rocket's (that one was spoken for a few hours and was very annoying).
//  "Rocket link" is the radio, between a rocket and a base station.
//
//  Pure rules: the fleet hands them each rocket's row once a second
//  (`FleetAlerts`) and speaks what comes back.  Android twin:
//  RocketCallouts.kt.  Both apps run the cases in
//  tests_cpp/fixtures/app_behavior/voice_alerts.json ("rockets").
//

import Foundation

struct RocketCallouts {

    /// One rocket as its row has it.
    struct Facts: Equatable {
        enum Phase: String {
            /// On the ground before a flight, starting and calibrating too.
            case pad
            case flight
            /// Landed, or its landing was called from the prediction.
            case landed
            /// The flight computer is off, or a Power Off is on its way.
            case off
        }

        /// The same for as long as it is the same rocket.
        let id: String
        /// The rocket its board flies in.
        let name: String
        let phase: Phase
        /// The verdict's colour and its words (`PadVerdict`). `neutral` where
        /// it says nothing of readiness, as while it is held.
        let level: StatusLevel
        let headline: String
        /// Seconds since a base station last heard it over the radio. nil when
        /// none has: a rocket on its own Bluetooth link alone has no radio
        /// link to lose.
        var radioSilentSec: TimeInterval?
        /// From when a rocket on the pad counts as lost: a minute, more where
        /// a region spaces the frames on the pad (`LoraPadPacing`).
        var lostAfterSec: TimeInterval = RocketFreshness.lostAfter
        /// The flight's callouts are this rocket's.
        var isVoice = false
        /// The base station that hears it has no Bluetooth link to the phone
        /// just now: nobody can say whether the radio still hears the rocket.
        var baseDown = false
    }

    /// One thing to say.
    struct Line: Equatable {
        let rocket: String
        /// As the voice says it, with the rocket in front where more than one
        /// is on the dashboard: "Atlas. Do not fly. Channel 2 open."
        let spoken: String
    }

    /// A red verdict has to stand this long before it is said: a reading that
    /// comes and goes says nothing.
    static let holdSec: TimeInterval = 5
    /// The same sentence about the same rocket, at most this often.
    static let repeatSec: TimeInterval = 60
    /// In flight the rocket sends twice a second, so this much silence is a
    /// lost link. On the pad it is the row's own minute.
    static let flightLostSec: TimeInterval = 5

    private struct Memory {
        /// It stood Ready to fly on this stay on the pad, and nothing was said
        /// against it since. A rocket that is still being set up never was, so
        /// what it lacks is on the screen only.
        var wasReady = false
        /// Since when it is red.
        var stopSince: Date?
        var lostSaid = false
        var baseDown = false
        /// When its base station came back: the silence before that proves
        /// nothing of the radio.
        var baseBackAt: Date?
        var saidAt: [String: Date] = [:]
    }

    private var memory: [String: Memory] = [:]

    /// - Parameter rockets: every rocket on the dashboard, in its order.
    /// - Returns: what to say now, in that order. Nothing is ever said twice
    ///   for one change.
    mutating func note(_ rockets: [Facts], now: Date) -> [Line] {
        let names = Set(rockets.map(\.name)).count > 1
        var lines: [Line] = []
        var next: [String: Memory] = [:]
        for rocket in rockets {
            var m = memory[rocket.id] ?? Memory()
            if let spoken = step(rocket, &m, now: now) {
                lines.append(Line(rocket: rocket.id, spoken: VoiceWords.named(names ? rocket.name : nil, spoken)))
            }
            next[rocket.id] = m
        }
        // A rocket that left the dashboard is forgotten: the flier took it off.
        memory = next
        return lines
    }

    /// Whether the radio has lost it. After the landing it goes quiet for
    /// whoever is not standing next to it, which is no news.
    private static func isLost(_ r: Facts, silent: TimeInterval) -> Bool {
        switch r.phase {
        case .pad:           return silent >= r.lostAfterSec
        case .flight:        return r.isVoice && silent >= flightLostSec
        case .landed, .off:  return false
        }
    }

    private func step(_ r: Facts, _ m: inout Memory, now: Date) -> String? {
        func free(_ sentence: String) -> Bool {
            m.saidAt[sentence].map { now.timeIntervalSince($0) >= Self.repeatSec } ?? true
        }
        if m.baseDown, !r.baseDown { m.baseBackAt = now }
        m.baseDown = r.baseDown

        if !r.baseDown, let heard = r.radioSilentSec {
            let silent = min(heard, m.baseBackAt.map { now.timeIntervalSince($0) } ?? heard)
            if Self.isLost(r, silent: silent) {
                guard !m.lostSaid, free(VoiceWords.rocketLinkLost) else { return nil }
                m.lostSaid = true
                m.saidAt[VoiceWords.rocketLinkLost] = now
                return VoiceWords.rocketLinkLost
            }
            // Heard again, and not only believed to be.
            if m.lostSaid, heard < Self.flightLostSec {
                m.lostSaid = false
                return VoiceWords.rocketLinkBack
            }
        }

        guard r.phase == .pad else {
            // The flight has its own callouts, and what comes after it is a new
            // stay on the pad.
            m.wasReady = false
            m.stopSince = nil
            return nil
        }
        switch r.level {
        case .ok:
            m.wasReady = true
            m.stopSince = nil
            return nil
        case .caution, .neutral:
            m.stopSince = nil
            return nil
        case .stop:
            guard m.wasReady else { return nil }
            let since = m.stopSince ?? now
            m.stopSince = since
            guard now.timeIntervalSince(since) >= Self.holdSec else { return nil }
            let spoken = VoiceWords.verdict(r.headline)
            // Said a moment ago, of the same fault coming and going: it waits.
            guard free(spoken) else { return nil }
            m.wasReady = false
            m.stopSince = nil
            m.saidAt[spoken] = now
            return spoken
        }
    }
}
