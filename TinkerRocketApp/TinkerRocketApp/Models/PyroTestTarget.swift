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

    /// A board that has none stored gives its rocket none, however often it is
    /// connected: they must be set there.
    static let unknownNote =
        "Trigger settings unknown. Connect to this rocket over Bluetooth once to load them, "
        + "or set them in its settings."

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
                 ("Min height above pad", "\(draft.minHeight) \(height)"),
                 ("Min climb rate", "\(draft.minClimb) \(UnitFormatter.speedUnit(units))")]
        if c.untilOn {
            rows += [("Predicted tilt", "\(draft.untilTilt)°"), ("Max delay", "\(draft.untilMax) s")]
        }
        return rows
    }
}

extension BLEFleet {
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
        let held = settings(.pyro)
        // Connecting to the board does not help while the rocket would refuse them.
        let notSent = settings(nil).flatMap { $0.owned.contains(.pyro) ? SettingsLimits.notSentText(.pyro, $0) : nil }
        return PyroRocket(name: name, boardID: device.focusRocketID, channels: held.map(ActiveRocketSyncer.pyroChannels),
                          note: held == nil ? notSent ?? PyroRocket.unknownNote : nil)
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
