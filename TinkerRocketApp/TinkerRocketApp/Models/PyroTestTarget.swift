import Foundation

/// Why no channel can be test fired now. The button stays then, gray, with the
/// reason (owner, 2026-12-28): the rocket refuses such a test, and over the radio
/// it cannot say so. Android twin: PyroTestTarget.kt; both apps run the cases in
/// tests_cpp/fixtures/app_behavior/pyro_test.json.
nonisolated enum PyroTestBlock: Equatable {
    case notConnected
    /// The rocket is on its own link: see `PyroPathBlock`.
    case path(PyroPathBlock)
    case powerOff
    /// Through a base station: it no longer follows the rocket the test is for.
    case otherRocket
    /// Two boards answer to the rocket's ID, and both would fire.
    case sharedID
    case notHeard
    case firing
    case inFlight
    /// Nothing fires after a landing until the flight computer is restarted.
    case landed(simulated: Bool)
    case magCalibration

    /// - Parameters:
    ///   - follows: whether the base station follows the rocket the test is for.
    ///   - heard: whether that rocket's frames arrive.
    ///   - railOn: whether the flight computer is on, which the radio does not say.
    static func of(connected: Bool, relayed: Bool, path: PyroPathBlock?, railOn: Bool, follows: Bool, idShared: Bool,
                   heard: Bool, firing: Bool, state: String, simulated: Bool) -> PyroTestBlock? {
        if !connected { return .notConnected }
        if relayed {
            if !follows { return .otherRocket }
            if idShared { return .sharedID }
            if !heard { return .notHeard }
        } else {
            if let path { return .path(path) }
            if !railOn { return .powerOff }
            if firing { return .firing }
        }
        switch state {
        case "INFLIGHT": return .inFlight
        case "LANDED": return .landed(simulated: simulated)
        case "MAG_CAL": return .magCalibration
        default: return nil
        }
    }

    /// Under the gray button.
    var text: String {
        switch self {
        case .sharedID: return "Two boards may be using this board ID — pyro testing is blocked"
        case .landed(simulated: false): return "\(what). Restart the flight computer to test."
        case .landed(simulated: true): return "\(what). Stop the simulation to test."
        default: return what
        }
    }

    /// When it stops the fire at zero.
    var noFireText: String { "\(what) — no fire command sent" }

    private var what: String {
        switch self {
        case .notConnected: return "Not connected"
        case .path(let block): return block.text
        case .powerOff: return "The flight computer is off"
        case .otherRocket: return "The base station now follows another rocket"
        case .sharedID: return "Two boards may be using this board ID"
        case .notHeard: return "The base station does not hear this rocket now"
        case .firing: return "A channel is firing now"
        case .inFlight: return "The rocket is in flight"
        case .landed(simulated: false): return "The rocket has landed"
        case .landed(simulated: true): return "The simulated flight has landed"
        case .magCalibration: return "The magnetometer is being calibrated"
        }
    }
}

/// The rocket whose channels are shown or tested. A page keeps it as it was when
/// it was opened: a base station can come to follow another one meanwhile, and
/// what the page says must stay true of the one it names.
struct PyroRocket {
    /// What its row on the dashboard calls it.
    let name: String
    /// The ID a base station follows it by, nil on its own link.
    let boardID: UInt8?
    /// nil while the app does not know what is set; `note` says what to do.
    let channels: [PyroChannelConfig]?
    var note: String?
    /// `note` stands out: the board would fire by other settings than its rocket's.
    var noteWarns = false

    /// A board that has none stored gives its rocket none, however often it is
    /// connected: they must be set there.
    static let unknownNote =
        "Trigger settings unknown. Connect to this rocket over Bluetooth once to load them, "
        + "or set them in its settings."

    /// A change of them waits on this phone (#2157 GAP-B2).
    static let owedNote =
        "The board does not have this rocket's new pyro settings yet, so it would fire by its old ones. "
        + "To send them, connect to it over Bluetooth with the flight computer on."

    func target(_ channel: Int, _ units: UnitSystem) -> PyroTestTarget {
        PyroTestTarget(channel: channel, rocket: name, boardID: boardID,
                       setting: PyroTestText.setting(channels?[channel - 1], units))
    }
}

/// What a test fire is for, kept from the tap that opened it.
struct PyroTestTarget {
    let channel: Int
    let rocket: String
    let boardID: UInt8?
    /// What the channel is set to do in flight.
    let setting: String

    var heading: String { "\(rocket), \(PyroChannelText.title(channel))" }
}

/// What the test screen says after a fire: whether the flight computer says that
/// it fired the channel. It refuses a fire without a word, and the
/// screen then said only that the command was sent.
///
/// FIRED means that the pulse went out, not that the charge burned, so it takes
/// the continuity to say more. Only `fired` is green; all others say to treat the
/// charge as live. A base station whose rocket reports nothing of its charges:
/// `PyroFireVerdict`.
nonisolated enum PyroDirectResult: Equatable {
    /// CONT right before the fire, OPEN after it.
    case fired
    case stillCont
    case notContBefore
    case noReading
    case notReported
    /// The channel showed FIRED before this fire. It does until the flight
    /// computer restarts, so that says nothing of this one.
    case firedEarlier
    case noData

    /// - Parameters:
    ///   - was: whether the channel showed FIRED during the countdown.
    ///   - now: whether it does after the fire.
    ///   - before: its continuity right before the fire.
    ///   - after: its continuity now, `.noData` once the link is gone or silent.
    static func of(was: Bool, now: Bool, before: BLEDevice.PyroContinuity,
                   after: BLEDevice.PyroContinuity) -> PyroDirectResult {
        if after == .noData { return .noData }
        if !now { return .notReported }
        if before == .present, after == .open { return .fired }
        if was { return .firedEarlier }
        switch after {
        case .present: return .stillCont
        case .open: return .notContBefore
        default: return .noReading
        }
    }

    /// The same through a base station, by the rocket's last word over the
    /// radio; nil when it said nothing, where continuity alone must judge. Ask
    /// only while that rocket's frames arrive.
    static func relayed(channel: Int, was: Bool, report: RadioPyroReport?, before: BLEDevice.PyroContinuity,
                        after: BLEDevice.PyroContinuity) -> PyroDirectResult? {
        guard let report, report.isCurrent else { return nil }
        return of(was: was, now: report.fired(channel: channel), before: before,
                  after: after == .noData ? .untested : after)
    }

    func text(_ channel: Int) -> String {
        let ch = PyroChannelText.title(channel)
        switch self {
        case .fired: return "\(ch) fired and now reads OPEN."
        case .stillCont: return "\(ch) fired but still reads CONT. The charge may not have burned: treat it as live."
        case .notContBefore:
            return "\(ch) fired, but it did not read CONT before the fire. "
                + "The charge may not have been connected: treat it as live."
        case .noReading:
            return "\(ch) fired, but there is no continuity reading after it. Treat the charge as live."
        case .notReported:
            return "The flight computer did not report \(ch) as fired. Treat the charge as live."
        case .firedEarlier:
            return "\(ch) was already FIRED before this test, so the app cannot tell if it fired again. "
                + "Treat the charge as live."
        case .noData:
            return "No data from the board, so the app cannot tell if \(ch) fired. Treat the charge as live."
        }
    }
}

/// The words of a test and of a channel's page through a base station, the same
/// on Android.
nonisolated enum PyroTestText {
    /// Under the tiles.
    static let button = "Test Pyro Channel…"
    /// Of the page it opens.
    static let title = "Test Pyro Channel"
    static let standBack = "Works over the radio: stand back."
    static let toChange = "To change this, connect to the rocket over Bluetooth."
    static let unknown = "Trigger unknown"
    /// At zero, for a rocket that spaces its frames out on the pad.
    static let tooLongAgo = "The base station did not hear the rocket in the last 3 s — no fire command sent"

    /// The countdown runs only while its stop button can be seen and tapped.
    static let covered = "The app was covered or left, so the countdown stopped — no fire command sent"

    /// Which board fires, for two in one rocket or two rockets of one name; nil
    /// while that is not known. A board that nobody gave an ID has 0.
    /// - Parameters:
    ///   - followed: the ID the base station follows, `own` that of the board on this link.
    static func board(relayed: Bool, followed: UInt8?, own: UInt8) -> String? {
        let id = relayed ? followed ?? 0 : own
        return id > 0 ? "Board ID \(id)" : nil
    }

    /// Beside the board that fires, through a base station. No block: a team
    /// shares its rockets, and the owner code keeps strangers out (#2157 T10-S1).
    static let unknownBoard = "This board is not in My Devices on this phone. Check that it is your rocket."

    /// - Parameters:
    ///   - relayedID: the hardware ID the base station has for it, "" while it
    ///     does not know, nil from an older one: then nothing is said.
    ///   - known: whether My Devices has a board with that ID.
    ///   - shared: two boards may be on its board ID, which says so itself.
    static func isUnknown(relayedID: String?, known: Bool, shared: Bool) -> Bool {
        relayedID?.isEmpty == false && !known && !shared
    }

    /// As on its tile.
    static func trigger(_ c: PyroChannelConfig?, _ units: UnitSystem) -> String {
        guard let c else { return unknown }
        return c.enabled ? PyroTriggerRule.triggerDescription(mode: c.mode, value: c.value, unitSystem: units)
            : PyroHeld.disabled
    }

    /// On the test screen.
    static func setting(_ c: PyroChannelConfig?, _ units: UnitSystem) -> String {
        guard let c else { return unknown }
        return c.enabled ? "Set to \(trigger(c, units))" : "\(PyroHeld.disabled). The test fires it anyway."
    }

    /// The settings of a channel that cannot be changed here.
    static func rows(_ c: PyroChannelConfig, _ units: UnitSystem) -> [(label: String, value: String)] {
        guard c.enabled else { return [("Enabled", "No")] }
        let draft = PyroChannelDraft(c, isSet: true, units: units)
        let height = UnitFormatter.altitudeUnit(units)
        var rows = [("Enabled", "Yes"), ("Trigger", PyroTriggerRule.modeNames[Int(c.mode)]),
                    (PyroTriggerRule.valueLabel(mode: c.mode, untilOn: c.untilOn),
                     "\(draft.value) \(PyroTriggerRule.isAltitude(c.mode) ? height : "s")")]
        guard draft.isAscent else { return rows }
        rows += [("Max tilt since launch", "\(draft.tiltEver)°"), ("Max tilt when it fires", "\(draft.tilt)°"),
                 ("Min height AGL", "\(draft.minHeight) \(height)"),
                 ("Min climb rate", "\(draft.minClimb) \(UnitFormatter.speedUnit(units))")]
        if c.untilOn {
            rows += [("Predicted tilt", "\(draft.untilTilt)°"), ("Max delay", "\(draft.untilMax) s")]
        }
        return rows
    }
}

extension BLEFleet {
    /// The rocket that `device`, a base station, follows is a board that this
    /// phone's My Devices does not have.
    func followsUnknownBoard(_ device: BLEDevice, now: Date = Date()) -> Bool {
        guard device.isBaseStation, let boardID = device.focusRocketID,
              let remote = device.remoteRockets.first(where: { $0.rocketID == boardID }) else { return false }
        return PyroTestText.isUnknown(relayedID: remote.relayedUnitID,
                                      known: knownDevices.device(for: remote.relayedUnitID ?? "") != nil,
                                      shared: device.isDuplicateIDSuspected(rocketID: boardID, now: now))
    }

    /// The rocket on this link: its channels as the board reports them, or
    /// through a base station the settings of its own that its board has. (The
    /// active rocket is whichever was last connected over Bluetooth, with three
    /// on one base station usually another one.)
    func pyroRocket(on device: BLEDevice, store: RocketProfileStore, syncer: ActiveRocketSyncer,
                    now: Date = Date()) -> PyroRocket {
        let id = rocket(on: device)?.id
        let name = namedRows(store: store, syncer: syncer, phone: nil, now: now).first { $0.rocket.id == id }?.shortName
            ?? device.displayName
        guard device.isBaseStation else {
            // The limits of a channel come apart, and nothing here shows them.
            let new = ActiveRocketSyncer.pyroChannels(RocketProfile(name: ""))[0]
            return PyroRocket(name: name, boardID: nil,
                              channels: (device.rocketConfig ?? device.configBeforeDrop)?.pyroChannels { _ in new })
        }
        let settings = { store.profile(ofBoardFollowedBy: device, knownDevices: self.knownDevices, holding: $0) }
        let followed = device.focusRocketID
        if let held = settings(.pyro) {
            return PyroRocket(name: name, boardID: followed, channels: ActiveRocketSyncer.pyroChannels(held))
        }
        // The rocket has some of its own, so its board is owed them.
        guard let waiting = settings(nil), waiting.owned.contains(.pyro) else {
            return PyroRocket(name: name, boardID: followed, channels: nil, note: PyroRocket.unknownNote)
        }
        return PyroRocket(
            name: name, boardID: followed, channels: nil,
            // Connecting to the board does not help while the rocket would refuse them.
            note: SettingsLimits.notSentText(.pyro, waiting) ?? PyroRocket.owedNote,
            // As the pad verdict has it: with no channel on in either, nothing is missing (owner, 2026-12-28).
            noteWarns: !PreflightChecklist.enabledPyroChannels(waiting).isEmpty
                || !PadVerdict.enabledChannels(device.telemetry).isEmpty)
    }
}

extension BLEDevice {
    /// Whether a command for the rocket on this link goes to the one a page was
    /// opened for.
    func reaches(_ boardID: UInt8?) -> Bool { !isBaseStation || focusRocketID == boardID }

    /// Why the rocket on this link cannot be tested now, nil when it can.
    /// - Parameter boardID: on a base station, the rocket the test is for.
    ///
    /// A rocket that spaces its frames out on the pad counts as heard between
    /// them, as it does on the dashboard. Whether the fire goes out is up to
    /// `pyroCommandPathReady`, which takes a frame of the last 3 s.
    func pyroTestBlock(of boardID: UInt8?) -> PyroTestBlock? {
        let remote = boardID.flatMap { id in remoteRockets.first { $0.rocketID == id } }
        let heard = remote.map {
            Int(Date().timeIntervalSince($0.lastSeen) * 1000)
                <= LoraPadPacing.staleAfterMs(gapMs: $0.padGapMs(baseStation: rocketConfig))
        }
        return .of(connected: isConnected, relayed: isBaseStation, path: pyroPathBlock, railOn: telemetry.pwr_pin_on,
                   follows: reaches(boardID), idShared: focusedRocketIDShared, heard: heard ?? false,
                   firing: telemetry.pyro_armed, state: telemetry.state, simulated: telemetry.sim_active)
    }

    /// Why no fire goes out at zero, nil when it does.
    func pyroNoFireText(for boardID: UInt8?) -> String? {
        pyroTestBlock(of: boardID)?.noFireText ?? (pyroCommandPathReady ? nil : PyroTestText.tooLongAgo)
    }
}
