//
//  PyroLadder.swift
//  TinkerRocketApp
//
//  What the dashboard's pyro card says of the board (#2157): which of the five
//  state lines of docs/glossary.md holds, the sentence under it, what is known
//  of the charges once the rocket has landed, the mark beside each channel's
//  name, and what a base station's radio does not carry.  Pure rules, no
//  views: `PyroChannelsView` only draws them.
//
//  Through a base station the charges are the rocket's own report
//  (`RadioPyroReport`).  Nothing may read as "not fired" for want of one: that
//  takes a report from after the landing.
//
//  Exactly one state shows wherever the card does.  A wrong SAFE is worse than
//  no word, so SAFE is said only of live Bluetooth data that has the flight
//  computer off, and never while a Power On is on its way.  Everything else
//  that cannot be told reads NOT KNOWN.
//
//  Android twin: PyroLadder.kt.  Both apps run the cases in
//  tests_cpp/fixtures/app_behavior/pyro_card.json, words included.
//

import Foundation

struct PyroLadder: Equatable {

    /// docs/glossary.md, "The board's pyro state".
    enum State: String, CaseIterable {
        case safe = "SAFE"
        case armed = "ARMED"
        case firing = "FIRING"
        case locked = "LOCKED"
        case notKnown = "NOT KNOWN"

        var word: String { rawValue }
    }

    /// `level`: plain grey, orange or red.
    struct Line: Equatable {
        let text: String
        let level: StatusLevel
        init(_ text: String, _ level: StatusLevel = .neutral) {
            self.text = text
            self.level = level
        }
    }

    enum Mark: String {
        /// The flight computer sent the channel's pulse.
        case fired = "FIRED"
        /// Enabled, and the flight ended without its pulse: its charge is live.
        case notFired = "Not Fired"
        /// Through a base station: the rocket has not said whether it fired.
        case notReported = "Not Reported"
        /// A simulated flight ran its pulse dry: nothing was sent to the charge.
        case sim = "Sim"

        var text: String { rawValue }
    }

    let state: State
    /// Under the title, in order.
    let lines: [Line]
    /// CH1 to CH4: what stands beside the channel's name on its tile.
    let marks: [Mark?]
    /// Under the tiles of a relayed rocket: what its radio does not carry.
    let footer: String?

    var title: String { "Pyro \(state.word)" }

    func mark(channel: Int) -> Mark? { marks.indices.contains(channel - 1) ? marks[channel - 1] : nil }

    // MARK: - Words

    static let armedOn = "The flight computer is on. It fires its enabled channels by itself in flight,"
        + " and a test can fire any channel."
    static let armedStarting = "Power On was sent, and the flight computer is starting."
    static let armedInFlight = "In flight the flight computer fires its enabled channels by itself."
    static let firing = "A channel is getting its firing pulse now."
    static let locked = "The rocket has landed, and the flight computer fires nothing until it is restarted."
    static let lockedSim = "The simulated flight has landed, and the flight computer fires nothing until the"
        + " simulation is stopped."
    static let noFreshData = "The app has no fresh data from the rocket."

    static let firedUnknown = "Cannot tell which charges fired. Treat all as live."
    static let noneEnabled = "No pyro channel was enabled for this flight."
    static let simFiresNothing = "A simulation fires nothing, so treat every charge as live."
    static let firedMeans = "FIRED means that the pulse was sent, not that the charge burned."

    static let radioNoPowerOff = "The radio does not carry Power Off. It needs Bluetooth at the rocket."
    /// From launch on. The rocket is found through the base station, so nothing
    /// here sends anybody to Bluetooth (owner, 2026-12-28).
    static let radioNoPowerOffFlown = "Power Off does not work over the radio."

    // MARK: - The rule

    /// - Parameters:
    ///   - freshness: how old `t` is on the link it came by
    ///   - powerOffSent: the link dropped after a confirmed Power Off, and
    ///     nobody has seen what came of it
    ///   - poweringOn: Power On was tapped and the board has not answered yet
    ///   - linkDown: the Bluetooth link `t` came by has dropped
    static func of(_ t: TelemetryData, relayed: Bool, freshness: RocketFreshness, now: Date = Date(),
                   powerOffSent: Bool = false, poweringOn: Bool = false, linkDown: Bool = false) -> PyroLadder {
        let phase = powerOffSent ? DisplayPhase.powerOffSent : DisplayPhase.of(t, relayed: relayed)
        let live = !linkDown && freshness.staleAgeSec(now: now) == nil
        var lost = false
        if case .lost = freshness { lost = true }
        let state = state(t, phase: phase, relayed: relayed, live: live, lost: lost, poweringOn: poweringOn)
        let charges = t.state == "LANDED" ? chargeLines(t, relayed: relayed, lost: lost) : []
        // What to keep clear of comes first: red, then orange, then the rest as it stands.
        let all = stateLines(state, phase: phase, sim: t.sim_active) + charges
        let lines = [StatusLevel.stop, .caution].flatMap { level in all.filter { $0.level == level } }
            + all.filter { $0.level != .stop && $0.level != .caution }
        return PyroLadder(
            state: state, lines: lines,
            // Nobody has seen the board since Power Off: its card has no tiles.
            marks: powerOffSent ? [nil, nil, nil, nil] : marks(t, phase: phase, relayed: relayed, lost: lost),
            footer: !relayed ? nil : phase.inFlight || phase == .landed ? radioNoPowerOffFlown : radioNoPowerOff)
    }

    private static func state(_ t: TelemetryData, phase: DisplayPhase, relayed: Bool, live: Bool, lost: Bool,
                              poweringOn: Bool) -> State {
        if phase == .powerOffSent { return .notKnown }
        // ARMED starts at the Power On tap (docs/glossary.md, ruling 1).
        if phase == .off { return poweringOn ? .armed : live ? .safe : .notKnown }
        if lost { return .notKnown }
        // No state yet: only its own link's flags say that the flight computer is on.
        if phase == .waiting { return !relayed && t.pwr_pin_on ? .armed : .notKnown }
        if phase == .landed { return .locked }
        // The pulse bit is not sent over the radio, and an old one is over.
        return !relayed && live && t.pyro_armed ? .firing : .armed
    }

    private static func stateLines(_ state: State, phase: DisplayPhase, sim: Bool) -> [Line] {
        switch state {
        case .safe:   return [Line(LinkLoss.safe)]
        case .armed:  return [Line(phase == .off ? armedStarting : phase.inFlight ? armedInFlight : armedOn)]
        case .firing: return [Line(firing)]
        case .locked: return [Line(sim ? lockedSim : locked)]
        case .notKnown:
            return [Line(LinkLoss.treatAsArmed, .caution),
                    Line(phase == .powerOffSent ? LinkLoss.notSeenOff : noFreshData)]
        }
    }

    /// What the last frame of a landed rocket says of its charges.  LOCKED
    /// says nothing of a charge that was not fired, so these always stand with
    /// it (docs/glossary.md).  Red only for a charge that is known to be live,
    /// orange where nobody can tell.
    private static func chargeLines(_ t: TelemetryData, relayed: Bool, lost: Bool) -> [Line] {
        if t.sim_active { return [Line(simFiresNothing)] }
        let fired = PadVerdict.firedChannels(t, relayed: relayed)
        let unfired = PadVerdict.unfiredChannels(t, relayed: relayed)
        let unknown = PadVerdict.firedUnknown(t, relayed: relayed, lost: lost)
        // It fired and its circuit is still closed: the charge may not have burned.
        let closed = PadVerdict.noFlightBattery(t) ? [] : fired.filter { t.pyroMeasuredContinuity(channel: $0) == .ok }
        var lines: [Line] = []
        if !unfired.isEmpty {
            lines.append(Line("\(list(unfired)) \(unfired.count == 1 ? "was" : "were") not fired. \(treat(unfired)).", .stop))
        }
        if !unknown.isEmpty {
            lines.append(Line(fired.isEmpty ? firedUnknown
                              : "Cannot tell whether \(list(unknown)) fired. \(treat(unknown)).", .caution))
        }
        if !closed.isEmpty {
            lines.append(Line("\(list(closed)) FIRED but still \(closed.count == 1 ? "reads" : "read") CONT."
                              + " \(treat(closed)).", .caution))
        }
        if !fired.isEmpty {
            lines.append(Line("\(list(fired)) FIRED."))
            lines.append(Line(firedMeans))
        } else if unfired.isEmpty && unknown.isEmpty && t.hasSensorHealth {
            lines.append(Line(noneEnabled))
        }
        return lines
    }

    private static func treat(_ channels: [Int]) -> String {
        "Treat \(channels.count == 1 ? "its charge" : "their charges") as live"
    }

    private static func marks(_ t: TelemetryData, phase: DisplayPhase, relayed: Bool, lost: Bool) -> [Mark?] {
        if phase == .off || phase == .waiting { return [nil, nil, nil, nil] }
        let flown = phase.inFlight || phase == .landed
        let fired = PadVerdict.firedChannels(t, relayed: relayed)
        let unfired = PadVerdict.unfiredChannels(t, relayed: relayed)
        let unknown = flown ? PadVerdict.firedUnknown(t, relayed: relayed, lost: lost) : []
        return (1...4).map { channel in
            if fired.contains(channel) { return t.sim_active && flown ? .sim : .fired }
            return unfired.contains(channel) ? .notFired : unknown.contains(channel) ? .notReported : nil
        }
    }

    /// "CH1", "CH1 and CH2", "CH1, CH2 and CH3", as Power Off's question has them.
    private static func list(_ channels: [Int]) -> String {
        let names = channels.map { "CH\($0)" }
        guard names.count > 1 else { return names.joined() }
        return names.dropLast().joined(separator: ", ") + " and " + names[names.count - 1]
    }
}

/// What stands under the Power On button (#2157): that it arms, and how long it
/// takes.  The start itself is measured (25.4 s to the end of the flight
/// computer's start-up); before it the out computer can be busy with a flight
/// log for up to about 90 s.
///
/// Android twin: PowerOnText in PyroLadder.kt.
enum PowerOnText {
    static let caption = "Starts the flight computer and arms the pyro channels. The start takes about 25 seconds."
    static let busyCaption = "Usually a few seconds. Up to 90 seconds while the board saves a flight log."
}
