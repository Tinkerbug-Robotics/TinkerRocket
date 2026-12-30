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
        /// The radio does not carry whether it fired.
        case notSent = "Not Sent"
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
    static let radioNoFired = "The radio does not carry which charges fired, or Power Off."
        + " Both need Bluetooth at the rocket."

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
        let charges = t.state == "LANDED" ? chargeLines(t, relayed: relayed) : []
        // What to keep clear of comes first: red, then orange, then the rest as it stands.
        let all = stateLines(state, phase: phase, sim: t.sim_active) + charges
        let lines = [StatusLevel.stop, .caution].flatMap { level in all.filter { $0.level == level } }
            + all.filter { $0.level != .stop && $0.level != .caution }
        return PyroLadder(
            state: state, lines: lines,
            // Nobody has seen the board since Power Off: its card has no tiles.
            marks: (1...4).map { powerOffSent ? nil : mark(t, channel: $0, phase: phase, relayed: relayed) },
            footer: relayed ? footer(t, phase: phase) : nil)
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
    private static func chargeLines(_ t: TelemetryData, relayed: Bool) -> [Line] {
        if t.sim_active { return [Line(simFiresNothing)] }
        if PadVerdict.firedUnknown(t, relayed: relayed) { return [Line(firedUnknown, .caution)] }
        if relayed { return [Line(noneEnabled)] }
        let fired = (1...4).filter { t.pyroFired(channel: $0) }
        let unfired = PadVerdict.unfiredChannels(t, relayed: false)
        var lines: [Line] = []
        if !unfired.isEmpty {
            let (were, charges) = unfired.count == 1 ? ("was", "its charge") : ("were", "their charges")
            lines.append(Line("\(list(unfired)) \(were) not fired. Treat \(charges) as live.", .stop))
        }
        if !fired.isEmpty {
            lines.append(Line("\(list(fired)) FIRED."))
            lines.append(Line(firedMeans))
        } else if unfired.isEmpty && t.hasSensorHealth {
            lines.append(Line(noneEnabled))
        }
        return lines
    }

    private static func mark(_ t: TelemetryData, channel: Int, phase: DisplayPhase, relayed: Bool) -> Mark? {
        let flown = phase.inFlight || phase == .landed
        if relayed {
            // Without a health word nobody knows which channels are enabled.
            let enabled = !t.hasSensorHealth || PadVerdict.enabledChannels(t).contains(channel)
            return flown && enabled && !t.sim_active ? .notSent : nil
        }
        if phase == .off || phase == .waiting { return nil }
        if t.pyroFired(channel: channel) { return t.sim_active && flown ? .sim : .fired }
        return PadVerdict.unfiredChannels(t, relayed: false).contains(channel) ? .notFired : nil
    }

    /// Power Off is never sent over the radio; which charges fired matters once it has launched.
    private static func footer(_ t: TelemetryData, phase: DisplayPhase) -> String {
        let flown = phase.inFlight || phase == .landed
        return flown && PadVerdict.firedUnknown(t, relayed: true) ? radioNoFired : radioNoPowerOff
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
