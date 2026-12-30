import Foundation

/// What is typed on a pyro channel's page. Nothing of it reaches the rocket
/// before Save (owner, 2026-12-28; docs/design-language.md, "Commit
/// discipline"). Android: `PyroChannelDraft.kt`. The cases both apps are tested
/// against: tests_cpp/fixtures/app_behavior/pyro_channel.json.
nonisolated struct PyroChannelDraft {
    /// The rocket's channel, as the page was filled from it.
    let stored: PyroChannelConfig
    /// Whether the rocket's channels are its own. While nobody has set them
    /// they are only the default, and Save makes them the rocket's as shown.
    let isSet: Bool

    var enabled: Bool
    private(set) var mode: UInt8
    private(set) var units: UnitSystem
    var value = ""
    var tilt = ""
    var tiltEver = ""
    var minHeight = ""
    var minClimb = ""
    private(set) var untilOn: Bool
    var untilTilt = ""
    var untilMax = ""
    /// The max delay its field stands for while it is as the app filled it.
    private var untilMaxHeld: Float

    init(_ stored: PyroChannelConfig, isSet: Bool, units: UnitSystem) {
        self.stored = stored
        self.isSet = isSet
        self.units = units
        enabled = stored.enabled
        mode = stored.mode
        untilOn = stored.untilOn
        untilMaxHeld = stored.untilMaxDelayS
        value = storedValueText
        tilt = String(stored.maxTiltDeg)
        tiltEver = String(stored.maxTiltEverDeg)
        minHeight = storedMinHeightText
        minClimb = storedMinClimbText
        untilTilt = String(stored.untilTiltDeg)
        untilMax = PyroTriggerRule.untilMaxDelayText(untilMaxHeld)
    }

    var isAscent: Bool { PyroTriggerRule.isAscent(mode) }

    // MARK: - Edits

    /// Another trigger empties the number: read in its unit, 300 ft would be
    /// 91 s. Back at the rocket's own trigger its number is there again.
    mutating func pick(_ mode: UInt8) {
        guard mode != self.mode else { return }
        self.mode = mode
        value = mode == stored.mode ? storedValueText : ""
    }

    /// Switched on, the max delay starts at the one held (10 s unless changed),
    /// or at the delay entered when that is later.
    mutating func setUntil(_ on: Bool) {
        untilOn = on
        guard on, let delay = valueToSend else { return }
        let held = untilMaxToSend ?? untilMaxHeld
        let start = PyroTriggerRule.untilMaxDelayStart(held, delay: delay)
        guard start != held else { return }
        untilMaxHeld = start
        untilMax = PyroTriggerRule.untilMaxDelayText(start)
    }

    /// The same numbers in the other unit. What is as it was filled stays so,
    /// and what is no number stays on screen.
    mutating func show(in units: UnitSystem) {
        guard units != self.units else { return }
        let was = self
        self.units = units
        if PyroTriggerRule.isAltitude(mode) {
            value = was.value == was.storedValueText ? storedValueText
                : was.valueToSend.map { Self.valueText($0, mode: mode, units) } ?? value
        }
        minHeight = was.minHeight == was.storedMinHeightText ? storedMinHeightText
            : was.minHeightToSend.map { PyroTriggerRule.minHeightText($0, unitSystem: units) } ?? minHeight
        minClimb = was.minClimb == was.storedMinClimbText ? storedMinClimbText
            : was.minClimbToSend.map { PyroTriggerRule.minClimbText($0, unitSystem: units) } ?? minClimb
    }

    // MARK: - What Save does

    /// The channel as Save would store it, nil while the rocket would refuse
    /// it. Switched off, only that changes: the rocket's trigger is kept, and a
    /// half typed one goes. So do the limits of a channel that no longer fires
    /// on the way up, which has none on the page.
    var channel: PyroChannelConfig? {
        var c = stored
        c.enabled = enabled
        guard enabled else { return c }
        guard let value = valueToSend else { return nil }
        c.mode = mode
        c.value = value
        if isAscent {
            guard let tilt = PyroTriggerRule.tiltToSend(text: tilt), let ever = PyroTriggerRule.tiltToSend(text: tiltEver),
                  let height = minHeightToSend, let climb = minClimbToSend else { return nil }
            c.maxTiltDeg = tilt
            c.maxTiltEverDeg = ever
            c.minHeightM = height
            c.minClimbMps = climb
            c.untilOn = untilOn
            if untilOn {
                guard let predicted = PyroTriggerRule.tiltToSend(text: untilTilt), let max = untilMaxToSend else { return nil }
                c.untilTiltDeg = predicted
                c.untilMaxDelayS = max
            }
        }
        return PyroTriggerRule.accepts(c) ? c : nil
    }

    /// Whether leaving the page would lose something.
    var hasChanges: Bool {
        guard let channel else {
            let was = PyroChannelDraft(stored, isSet: isSet, units: units)
            return enabled != was.enabled || mode != was.mode || value != was.value
                || (isAscent && limits != was.limits)
        }
        return !Self.same(channel, stored)
    }

    var canSave: Bool { channel != nil && (hasChanges || !isSet) }

    private var limits: [String] {
        [tilt, tiltEver, minHeight, minClimb, String(untilOn)] + (untilOn ? [untilTilt, untilMax] : [])
    }

    // MARK: - Under the fields

    /// A range the rocket accepts, and whether the entry is in it.
    struct RangeLine {
        let text: String
        let accepted: Bool
    }

    var valueRange: RangeLine {
        let text = PyroTriggerRule.rangeText(mode: mode, unitSystem: units)
        guard let value = valueToSend else { return RangeLine(text: "Enter a number. " + text, accepted: false) }
        return RangeLine(text: text, accepted: PyroTriggerRule.acceptsValue(mode: mode, value: value))
    }

    var tiltRange: RangeLine {
        RangeLine(text: PyroTriggerRule.tiltRangeText,
              accepted: PyroTriggerRule.tiltToSend(text: tilt).map(PyroTriggerRule.acceptsTilt) ?? false)
    }

    var tiltEverRange: RangeLine {
        let whenItFires = PyroTriggerRule.tiltToSend(text: tilt)
        return RangeLine(text: PyroTriggerRule.tiltEverRangeText(whenItFires: whenItFires),
                     accepted: PyroTriggerRule.tiltToSend(text: tiltEver).map {
                         PyroTriggerRule.acceptsTiltEver($0, whenItFires: whenItFires ?? PyroTriggerRule.minTiltDegrees)
                     } ?? false)
    }

    var minHeightRange: RangeLine {
        RangeLine(text: PyroTriggerRule.minHeightRangeText(unitSystem: units),
              accepted: minHeightToSend.map(PyroTriggerRule.acceptsMinHeight) ?? false)
    }

    var minClimbRange: RangeLine {
        RangeLine(text: PyroTriggerRule.minClimbRangeText(unitSystem: units),
              accepted: minClimbToSend.map(PyroTriggerRule.acceptsMinClimb) ?? false)
    }

    var untilTiltRange: RangeLine {
        let whenItFires = PyroTriggerRule.tiltToSend(text: tilt)
        return RangeLine(text: PyroTriggerRule.untilTiltRangeText(whenItFires: whenItFires),
                     accepted: PyroTriggerRule.tiltToSend(text: untilTilt).map {
                         PyroTriggerRule.acceptsUntilTilt($0, whenItFires: whenItFires ?? PyroTriggerRule.maxTiltDegrees)
                     } ?? false)
    }

    var untilMaxRange: RangeLine {
        let delay = valueToSend
        return RangeLine(text: PyroTriggerRule.untilMaxDelayRangeText(delay: delay),
                     accepted: untilMaxToSend.map {
                         PyroTriggerRule.acceptsUntilMaxDelay($0, delay: delay ?? 0)
                     } ?? false)
    }

    // MARK: - Text and number

    /// Time after apogee is `PyroTriggerRule.delayText`; an ascent delay has two
    /// decimals, as the rocket reads it back; an altitude is stored in meters
    /// and shown whole in the display unit (#160).
    private static func valueText(_ value: Float, mode: UInt8, _ units: UnitSystem) -> String {
        if PyroTriggerRule.isAscent(mode) { return String(format: "%.2f", value) }
        if !PyroTriggerRule.isAltitude(mode) { return PyroTriggerRule.delayText(value) }
        return String(format: "%.0f", UnitFormatter.metersToDisplay(Double(value), system: units))
    }

    private var storedValueText: String { Self.valueText(stored.value, mode: stored.mode, units) }
    private var storedMinHeightText: String { PyroTriggerRule.minHeightText(stored.minHeightM, unitSystem: units) }
    private var storedMinClimbText: String { PyroTriggerRule.minClimbText(stored.minClimbMps, unitSystem: units) }

    // #1775 (PyroTriggerRule's `...ToSend`): a number left as it was filled
    // keeps the stored one, which has digits the field does not show.

    private var valueToSend: Float? {
        PyroTriggerRule.valueToSend(text: value, mode: mode, unitSystem: units, loadedText: storedValueText,
                                    loadedMode: stored.mode, loadedValue: stored.value)
    }

    private var minHeightToSend: Float? {
        PyroTriggerRule.minHeightToSend(text: minHeight, unitSystem: units, loadedText: storedMinHeightText,
                                        loadedValue: stored.minHeightM)
    }

    private var minClimbToSend: Float? {
        PyroTriggerRule.minClimbToSend(text: minClimb, unitSystem: units, loadedText: storedMinClimbText,
                                       loadedValue: stored.minClimbMps)
    }

    private var untilMaxToSend: Float? {
        PyroTriggerRule.untilMaxDelayToSend(text: untilMax, loadedText: PyroTriggerRule.untilMaxDelayText(untilMaxHeld),
                                            loadedValue: untilMaxHeld)
    }

    /// Swift compares no tuple of this size.
    private static func same(_ a: PyroChannelConfig, _ b: PyroChannelConfig) -> Bool {
        a.enabled == b.enabled && a.mode == b.mode && a.value == b.value
            && a.maxTiltDeg == b.maxTiltDeg && a.maxTiltEverDeg == b.maxTiltEverDeg
            && a.minHeightM == b.minHeightM && a.minClimbMps == b.minClimbMps
            && a.untilOn == b.untilOn && a.untilTiltDeg == b.untilTiltDeg && a.untilMaxDelayS == b.untilMaxDelayS
    }
}

/// What the flight computer has for a pyro channel, as far as the app knows.
/// Only its own report counts: what the app sent is not what the board holds.
nonisolated enum PyroHeld: Equatable {
    /// The trigger, or "Disabled".
    case holds(String)
    /// The flight computer is off.
    case lastReported(String)
    case notConfirmed
    case noneStored

    /// `trigger` is the channel's by the board's report.
    init(source: PyroConfigSource, stored: Bool?, poweredOn: Bool, enabled: Bool, trigger: String) {
        let has = enabled ? trigger : Self.disabled
        switch source {
        case .flightComputer where stored == false: self = .noneStored
        case .flightComputer: self = poweredOn ? .holds(has) : .lastReported(has)
        case .outComputerCache where !poweredOn: self = .lastReported(has)
        case .outComputerCache, .unknown: self = .notConfirmed
        }
    }

    static let disabled = "Disabled"

    /// Under the channel's settings.
    var line: String {
        switch self {
        case .holds(let has): return "The flight computer holds: \(has)."
        case .lastReported(let has): return "The flight computer is off. It last reported: \(has)."
        case .notConfirmed: return "Not confirmed by the flight computer."
        case .noneStored: return "The flight computer has no pyro settings stored."
        }
    }
}

/// The words of a pyro channel's page, the same on Android.
nonisolated enum PyroChannelText {
    static func title(_ channel: Int) -> String { "CH\(channel)" }

    /// The question before a change is lost.
    static func leaveTitle(_ channel: Int) -> String { "Save changes to \(title(channel))?" }
    /// There is nothing to save while the entry is not one the rocket accepts.
    static func discardTitle(_ channel: Int) -> String { "Discard changes to \(title(channel))?" }
    static let save = "Save"
    static let discard = "Discard"
    static let keepEditing = "Keep Editing"
    static let test = "Test This Channel…"
    /// Under the four channels in Settings.
    static let sharedSwitch = "One switch shared by all four channels closes briefly for each firing pulse. "
        + "Check continuity and test-fire before flight."

    static func leaveMessage(_ channel: Int, held: PyroHeld?) -> String {
        switch held {
        case .holds(PyroHeld.disabled): return "The flight computer still has \(title(channel)) disabled."
        case .holds(let has): return "The flight computer still has \(has)."
        case .lastReported, .notConfirmed, .noneStored, nil: return "They are not saved yet."
        }
    }

    /// On the page while its board is not connected.
    static func notConnected(_ board: String) -> String {
        "\(board) is not connected. Save keeps a change on this phone, and it is sent the next time \(board) is "
            + "connected and powered on."
    }

    /// All four channels go in one message, and the rocket refuses it whole.
    static func otherRefused(_ channel: Int) -> String {
        "Nothing is sent until \(title(channel)) is changed too: its trigger is outside what the rocket accepts."
    }
}

/// Where the rocket's pyro settings are on the way to its board.
nonisolated enum PyroDelivery: Equatable {
    /// The flight computer has reported them back.
    case onBoard
    case sending
    /// They wait on this phone, and for what.
    case waiting(String)
    /// The rocket would refuse them: they are not sent before that is changed.
    case refused(String)

    var text: String {
        switch self {
        case .onBoard: return "On the Flight Computer"
        case .sending: return "Sending to the flight computer…"
        case .waiting(let why), .refused(let why): return why
        }
    }

    static func saved(for boards: [String]) -> String {
        let one = boards.count == 1
        return "Saved on this phone. Sent to \(BoardText.listed(boards)) the next time "
            + "\(one ? "it is" : "each is") connected and powered on."
    }
}
