//
//  VoiceWords.swift
//  TinkerRocketApp
//
//  The words of the callouts and alerts that came with #2157's "Voice and
//  alerts in one pass": liftoff, a rocket's link, a rocket on the pad, which
//  rocket is meant, where it landed, and a launch nobody detected.
//
//  Android twin: VoiceWords.kt.  Both apps run the cases in
//  tests_cpp/fixtures/app_behavior/voice_alerts.json, words included.
//

import Foundation

enum VoiceWords {
    static let liftoff = "Liftoff"
    static let rocketLinkLost = "Rocket link lost"
    static let rocketLinkBack = "Rocket link back"
    static let landed = "Landed"
    static let predictedLanding = "Predicted landing"
    static let launchNotDetected = "Launch not detected. No deployment."

    /// The voice moved to another rocket.
    static func nowCalling(_ name: String) -> String { "Now calling \(name)" }

    /// A callout with the rocket it is about in front; `name` is nil while
    /// only one rocket is shown.
    static func named(_ name: String?, _ callout: String) -> String {
        guard let name, !name.isEmpty else { return callout }
        return "\(name). \(callout)"
    }

    /// A verdict as it is spoken: "Do not fly — CH2 open" is said as
    /// "Do not fly. Channel 2 open."
    static func verdict(_ headline: String) -> String {
        let parts = headline.components(separatedBy: " — ")
        guard parts.count > 1 else { return headline }
        let reason = parts.dropFirst().joined(separator: ", ")
            .replacingOccurrences(of: #"CH(\d)"#, with: "channel $1", options: .regularExpression)
            .replacingOccurrences(of: #"(\d) V\b"#, with: "$1 volts", options: .regularExpression)
        return "\(parts[0]). \(reason.prefix(1).uppercased())\(reason.dropFirst())."
    }

    // MARK: - Where it landed

    static let points = ["north", "north-east", "east", "south-east", "south", "south-west", "west", "north-west"]

    /// The nearest of eight compass points.
    static func point(bearingDeg: Double) -> String {
        let turn = (bearingDeg.truncatingRemainder(dividingBy: 360) + 360).truncatingRemainder(dividingBy: 360)
        return points[Int((turn / 45).rounded()) % 8]
    }

    /// Nearer than this a direction is the position's own noise.
    static let nearPadM = 20.0

    /// "1900 feet north-east of the pad": how far and which way, seen from
    /// where the rocket left. Right beside it, "12 feet from the pad".
    static func fromPad(distanceM: Double, bearingDeg: Double, system: UnitSystem) -> String {
        let far = UnitFormatter.spokenDistance(distanceM, system: system)
        guard distanceM >= nearPadM else { return "\(far) from the pad" }
        return "\(far) \(point(bearingDeg: bearingDeg)) of the pad"
    }

    /// "Landed. 1900 feet north-east of the pad", or the bare word where the
    /// pad or the rocket has no position.
    static func landing(_ word: String, fromPad: String?) -> String {
        fromPad.map { "\(word). \($0)" } ?? "\(word)."
    }

    // MARK: - A launch nobody detected

    static let launchNotDetectedTitle = "Launch Not Detected"
    /// What the app can see, and what follows from it. It reads the rocket's
    /// height, not its engine: the words say so.
    static func launchNotDetectedText(_ name: String) -> String {
        "\(name) is in the air, but its flight computer still reads ON PAD. It fires no charge and records nothing"
            + " while it does. Watch for it coming down without a parachute."
    }
}
