//
//  PowerOffPrompt.swift
//  TinkerRocketApp
//
//  What Power Off asks first, every time (user, 2026-12-28), when it cannot be
//  used, and what is said when the board stayed on.
//
//  The question must always open and always work, on old data too: a link that
//  has gone quiet must not keep anyone from making the rocket safe. The board
//  has the last word: it refuses in flight, and says so to nobody.
//
//  Android twin: PowerOffPrompt.kt.  Both apps run the cases in
//  tests_cpp/fixtures/app_behavior/pinned_rows.json ("powerOff" and
//  "powerOffWatch"), words included.
//

import Foundation

struct PowerOffPrompt: Equatable {
    let title: String
    let lines: [String]

    var message: String { lines.joined(separator: "\n\n") }

    /// - Parameters:
    ///   - t: the newest frame of the board's own link.
    ///   - staleAgeSec: its age while the stream is not live, else nil.
    ///   - transferring: a file is on its way, and the board does nothing else
    ///     until that ends (`BLEDevice.isBusyWithFile`).
    init(name: String, _ t: TelemetryData, staleAgeSec: TimeInterval?, transferring: Bool) {
        title = "Power off \(name)?"

        // First whatever else there is to say: a charge that is still live.
        let unfired = PadVerdict.unfiredChannels(t, relayed: false)
        var lines: [String] = []
        if !unfired.isEmpty {
            lines.append("\(Self.list(unfired)) did not fire. Treat \(unfired.count == 1 ? "its charge" : "their charges")"
                         + " as live, also with the power off.")
        }
        if transferring {
            self.lines = lines + ["A flight is being downloaded. The board powers off when that ends.",
                                  "Stay connected: if the link drops first, the rocket stays on."]
            return
        }

        let phase = DisplayPhase.of(t, relayed: false)
        if let staleAgeSec, staleAgeSec.isFinite {
            lines.append("Last heard \(RocketFreshness.ageText(staleAgeSec)) ago: \(Self.lastState(t, phase)).")
            if phase.inFlight { lines.append("The board may keep the power on, for up to 30 minutes after launch.") }
        } else if t.data_status != .live {
            lines.append("It is on.")
        } else if let now = Self.liveState(t, phase, unfired: unfired) {
            lines.append(now)
        }
        self.lines = lines + [phase == .landed && !t.sim_active
            ? "The flight log stays on the board. With the power off it can no longer be tracked."
            : "With the power off it cannot deploy, record or be tracked."]
    }

    /// Why Power Off cannot be used, line by line; nil while it can. Only on a
    /// live frame: an old one that says "in flight" may be of a rocket that has
    /// long since landed, and then the board decides.
    static func greyed(_ t: TelemetryData, staleAgeSec: TimeInterval?) -> [String]? {
        guard staleAgeSec == nil, t.data_status == .live, DisplayPhase.of(t, relayed: false).inFlight else { return nil }
        if t.sim_active { return ["A simulated flight is running. Stop it first."] }
        return ["In flight. The board keeps its power on until it has landed.",
                "On the ground by mistake? Keep clear. The board ends the flight by itself, at the latest 30 minutes"
                    + " after launch."]
    }

    /// The board was asked, and stayed on (`PowerOffWatch`).
    static func refused(_ t: TelemetryData, staleAgeSec: TimeInterval?) -> String {
        "The rocket did not power off. "
            + (staleAgeSec != nil && DisplayPhase.of(t, relayed: false).inFlight
                ? "Its flight computer went quiet in flight, so the board keeps the power on for up to 30 minutes."
                : "It is still on. Wait a few seconds and try again.")
    }

    // MARK: - The words

    private static func liveState(_ t: TelemetryData, _ phase: DisplayPhase, unfired: [Int]) -> String? {
        switch phase {
        case .onPad:
            let connected = connectedChannels(t)
            if !connected.isEmpty { return "It is on and waiting for launch, with \(list(connected)) connected." }
            // Only when each of the four was read: a charge can hang on a
            // channel that is not enabled.
            let allRead = (1...4).allSatisfy { t.pyroMeasuredContinuity(channel: $0) == .bad }
            return allRead ? "It is on and waiting for launch, with no charge connected."
                           : "It is on and waiting for launch."
        case .landed:
            if t.sim_active {
                return "The simulated flight has landed. A simulation fires nothing, so treat every charge as live."
            }
            guard unfired.isEmpty else { return nil }   // said already
            let fired = PadVerdict.enabledChannels(t)
            if !fired.isEmpty { return "It has landed and locked its channels. \(list(fired)) fired." }
            return t.hasSensorHealth ? "It has landed. No pyro channel was enabled for this flight."
                                     : "It has landed and locked its channels."
        case .boost, .coast, .descent:
            return t.sim_active ? "A simulated flight is running." : "It is in flight."
        case .waiting, .off, .starting, .calibrating, .unknown, .powerOffSent:
            return "It is on."
        }
    }

    private static func lastState(_ t: TelemetryData, _ phase: DisplayPhase) -> String {
        let sim = t.sim_active ? " (simulation)" : ""
        switch phase {
        case .onPad:                             return "on and waiting for launch"
        case .landed:                            return "landed" + sim
        case .boost, .coast, .descent:           return "in flight" + sim
        case .starting:                          return "starting"
        case .calibrating:                       return "calibrating"
        case .waiting, .off, .unknown, .powerOffSent: return "on"
        }
    }

    /// The channels with a charge on them. Older firmware measures only the
    /// enabled ones.
    private static func connectedChannels(_ t: TelemetryData) -> [Int] {
        (1...4).filter { (t.pyroMeasuredContinuity(channel: $0) ?? t.pyroHealth(channel: $0)) == .ok }
    }

    /// "CH1", "CH1 and CH2", "CH1, CH2 and CH3".
    private static func list(_ channels: [Int]) -> String {
        let names = channels.map { "CH\($0)" }
        guard names.count > 1, let last = names.last else { return names.first ?? "" }
        return names.dropLast().joined(separator: ", ") + " and " + last
    }
}

/// Whether the board did what Power Off asked. It answers the command and says
/// nothing when it refuses, so its telemetry tells: a frame that still has the
/// power on, once the board has had the time to act.
struct PowerOffWatch: Equatable {
    enum State: String { case idle, waiting, refused }

    /// The board acts within a pass of its loop.
    static let actsWithin: TimeInterval = 3
    /// It first waits for a camera to write its file (POWER_OFF_CAMERA_WAIT_MS
    /// in the out computer, 42 s).
    static let cameraWithin: TimeInterval = 45
    /// Frames come every second. After a longer gap the board was busy (a file
    /// list, a delete, closing its log) and gets to the command only now.
    static let busyGap: TimeInterval = 2.5
    /// Nothing heard for so long: the button is there again.
    static let givesUpAfter: TimeInterval = 60

    private var state = State.idle
    /// The board has had the command since; nil: it is not there yet.
    private var countsFrom: Date?
    /// The last sign of life: the question, or a frame.
    private var lastSign = Date.distantPast
    private var camera = false

    /// Whether frames and answers are of interest.
    var isOpen: Bool { state != .idle }

    func state(at now: Date, transferring: Bool) -> State {
        guard state == .waiting, !transferring, now.timeIntervalSince(lastSign) >= Self.givesUpAfter else { return state }
        return .idle
    }

    mutating func ask(at now: Date) {
        self = PowerOffWatch()
        state = .waiting
        lastSign = now
    }

    /// The write of the command was answered, or failed.
    mutating func answered(failed: Bool, at now: Date) {
        guard state == .waiting else { return }
        if failed { state = .refused } else { countsFrom = now }
    }

    mutating func frame(_ t: TelemetryData, transferring: Bool, at now: Date) {
        guard t.pwr_pin_on else { return self = PowerOffWatch() }
        guard state == .waiting else { return }
        let gap = now.timeIntervalSince(lastSign)
        lastSign = now
        camera = camera || t.camera_recording
        guard let since = countsFrom else { return }
        if transferring || gap > Self.busyGap {
            countsFrom = now
        } else if now.timeIntervalSince(since) >= (camera ? Self.cameraWithin : Self.actsWithin) {
            state = .refused
        }
    }
}
