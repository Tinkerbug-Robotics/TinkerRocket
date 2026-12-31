import Foundation

/// What a pyro channel's tile and its page say of the charge circuit. The
/// flight computer reads all four channels once a second on the pad and after
/// landing, so the reading is always there and nobody has to ask for it (owner,
/// 2026-12-28). Words: docs/glossary.md. Android twin: PyroReading.kt. Both apps
/// run the cases in tests_cpp/fixtures/app_behavior/pinned_rows.json ("tiles").
struct PyroReading: Equatable {
    enum Tone: String { case good, bad, caution, quiet }

    let text: String
    let tone: Tone
    /// A circuit that was measured: its dot is filled.
    let measured: Bool

    static let closed = "CONT"
    static let open = "OPEN"
    static let notRead = "Not Read"
    static let needsBattery = "Needs Battery"

    /// nil where the board does not read: with the flight computer off, and in
    /// flight, where the last reading of a channel is from before its pulse.
    /// - Parameters:
    ///   - continuity: what the link can say, `.noData` once its frames are old.
    ///   - enabled: by the settings the app shows, for firmware that sends no
    ///     health word.
    static func of(_ t: TelemetryData, channel: Int, continuity: BLEDevice.PyroContinuity, relayed: Bool,
                   enabled: Bool) -> PyroReading? {
        // Whether the flight computer is on is not sent over LoRa.
        if t.state == "INFLIGHT" || (!relayed && !t.pwr_pin_on) { return nil }
        let enabled = t.hasSensorHealth ? t.pyroHealth(channel: channel) != .na : enabled
        let landed = t.state == "LANDED"
        switch continuity {
        case .noData:
            return PyroReading(text: notRead, tone: .quiet, measured: false)
        case .untested:
            return PyroReading(text: notRead, tone: enabled ? .caution : .quiet, measured: false)
        case .present where PadVerdict.noFlightBattery(t):
            return PyroReading(text: needsBattery, tone: enabled ? .caution : .quiet, measured: false)
        case .present:
            // After landing, a charge that may still go off, whether or not its
            // channel fired: green would read as good. Red where the verdict is,
            // for a charge that nothing will fire: a trigger the board does not
            // accept, or a channel that is not enabled.
            let wrong = t.pyroHealth(channel: channel) == .bad || PadVerdict.wiredNotEnabled(t, channel: channel)
            let tone: Tone = landed ? .caution : wrong ? .bad : enabled ? .good : .quiet
            return PyroReading(text: closed, tone: tone, measured: true)
        case .open:
            return PyroReading(text: open, tone: enabled && !landed ? .bad : .quiet, measured: true)
        }
    }
}

extension BLEDevice {
    func pyroReading(channel: Int, enabled: Bool) -> PyroReading? {
        PyroReading.of(telemetry, channel: channel, continuity: pyroContinuity(channel: channel),
                       relayed: isBaseStation, enabled: enabled)
    }
}
