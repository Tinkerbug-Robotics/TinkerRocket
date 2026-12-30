//
//  PreflightLink.swift
//  TinkerRocketApp
//
//  Which board a connected link speaks for, in which rocket, and what the
//  pre-flight checklist may read through it.
//
//  Each board in a rocket has a checklist, and the auto steps tick and
//  un-tick its run from live telemetry.  So the first question on every
//  screen is whose telemetry this is.  It is NOT "the active rocket's": the
//  active rocket is that of the board whose settings are synced, and the link
//  in hand may be another board of it, another rocket's, a board in no rocket,
//  one of the boards a base station hears, or the Virtual Rocket.  Read as the
//  active rocket's, each of those would tick, un-tick or freeze a list that is
//  not theirs.
//

import Foundation

/// One board as a connected device gives it: the device itself, or one of the
/// boards that a base station hears.
struct BoardLink {
    let device: BLEDevice
    /// The Board ID a base station relays it under.  nil on a board's own
    /// link, and for a base station that follows nothing yet.
    let boardID: UInt8?

    /// `boardID` left out: the board that a base station follows.
    init(_ device: BLEDevice, boardID: UInt8? = nil) {
        self.device = device
        self.boardID = device.isBaseStation ? boardID ?? device.focusRocketID : nil
    }

    /// What the base station relays of it.
    var remote: RemoteRocket? {
        boardID.flatMap { id in device.remoteRockets.first { $0.rocketID == id } }
    }

    /// Two boards in range seem to share the Board ID.
    var isShared: Bool { boardID.map { device.isDuplicateIDSuspected(rocketID: $0) } ?? false }
}

/// The board a link's telemetry speaks for right now, and its rocket.
struct FlownRocket: Equatable {
    let rocketId: UUID
    /// The board heard on the link: the connected board itself, or one that a
    /// base station hears.
    let unitID: String
    /// The rocket's settings.
    let settings: RocketProfile

    /// The checklist it ticks.
    var list: ChecklistID { ChecklistID(rocketId: rocketId, unitID: unitID) }
}

extension RocketProfileStore {

    /// The rocket a link with these facts speaks for, or nil when it speaks
    /// for none the app can name:
    ///
    /// - the Virtual Rocket, whose scripted flights are nobody's;
    /// - a link whose identity is not read yet (`unitID` empty: role and
    ///   network are not final either);
    /// - a board that is in no rocket;
    /// - a base station that has not heard `boardID` on this connection
    ///   (`heard`), or hears a board there that My Devices does not have (the
    ///   hardware ID the base station relays, `relayedID`, is none of its
    ///   boards') or cannot tell from another: two boards on the Board ID, and
    ///   neither the relayed hardware ID nor, where none is sent, the relayed
    ///   name (`name`) picks one;
    /// - a Board ID that two boards in range seem to share (`shared`): the base
    ///   station folds both into one, so a frame may be the other board's or a
    ///   blend.  The pyro commands refuse on the same flag.
    ///
    /// The board's record is the only authority, on both kinds of link: the
    /// rocket a board was in last does not count.
    func flownRocket(unitID: String, isBaseStation: Bool, networkID: UInt8,
                     boardID: UInt8?, heard: Bool, name: String?,
                     relayedID: String? = nil, shared: Bool,
                     knownDevices: KnownDeviceStore?, isVirtual: Bool) -> FlownRocket? {
        guard !isBaseStation || !shared else { return nil }
        return rocketNamed(unitID: unitID, isBaseStation: isBaseStation, networkID: networkID,
                           boardID: boardID, heard: heard, name: name,
                           relayedID: relayedID, shared: false,
                           knownDevices: knownDevices, isVirtual: isVirtual)
    }

    private func rocketNamed(unitID: String, isBaseStation: Bool, networkID: UInt8,
                             boardID: UInt8?, heard: Bool, name: String?,
                             relayedID: String?, shared: Bool,
                             knownDevices: KnownDeviceStore?, isVirtual: Bool) -> FlownRocket? {
        guard !isVirtual, !unitID.isEmpty else { return nil }
        let board: String
        if isBaseStation {
            guard let boardID, heard,
                  let record = knownDevices?.rocket(networkID: networkID, rocketID: boardID, name: name,
                                                    relayedID: relayedID, shared: shared)
            else { return nil }
            board = record.unitID
        } else {
            board = unitID
        }
        guard !board.isEmpty, let rocketId = rocketOfBoard(board),
              rocket(rocketId) != nil, let settings = settings(of: rocketId)
        else { return nil }
        return FlownRocket(rocketId: rocketId, unitID: board, settings: settings)
    }

    /// What `link` speaks for as it stands now.  Re-resolve on every render: a
    /// base station can hear another board on the Board ID.
    func flownRocket(by link: BoardLink, in fleet: BLEFleet) -> FlownRocket? {
        link.isShared ? nil : rocketNamed(by: link, in: fleet)
    }

    /// The board and rocket `link` names, whether or not its frames may be read
    /// for that board now.  The dashboard's line shows and opens this board's
    /// checklist, so while its auto steps are paused the list is still there
    /// to tick by hand, and to say why (`BLEFleet.checklistPause`).  Nothing
    /// is read or recorded through it: that goes by `BLEFleet.link(to:in:)`.
    ///
    /// It is `flownRocket(by:in:)` without the shared-ID guard: on a shared
    /// Board ID it is the one board in My Devices on that ID, and none with two
    /// or more on it, or the line would flip between two boards' checklists
    /// (`KnownDeviceStore.rocket`).
    func rocketNamed(by link: BoardLink, in fleet: BLEFleet) -> FlownRocket? {
        let device = link.device, remote = link.remote
        guard device.deviceType != .unknown else { return nil }
        return rocketNamed(unitID: device.unitID, isBaseStation: device.isBaseStation,
                           networkID: device.networkID, boardID: link.boardID,
                           heard: remote != nil, name: remote?.unitName,
                           relayedID: remote?.relayedUnitID, shared: link.isShared,
                           knownDevices: fleet.knownDevices,
                           isVirtual: fleet.isVirtualRocket(device))
    }
}

extension KnownDeviceStore {
    /// Which board of My Devices `baseStation` hears as `boardID`:
    /// `rocket(networkID:rocketID:…)` for what it relays of that ID.  Every
    /// screen that shows something of a relayed board asks this or
    /// `heardBoard(_:now:)`, so they all mean the same one.  Android twin:
    /// `KnownDeviceStore.heardBoard`.
    func heardBoard(boardID: UInt8, by baseStation: BLEDevice, now: Date = Date()) -> KnownDevice? {
        let remote = baseStation.remoteRockets.first { $0.rocketID == boardID }
        return rocket(networkID: baseStation.networkID, rocketID: boardID, name: remote?.unitName,
                      relayedID: remote?.relayedUnitID,
                      shared: baseStation.isDuplicateIDSuspected(rocketID: boardID, now: now))
    }

    /// The same for one of the dashboard's rockets: by the base station that
    /// heard it last.  Android twin: `FirmwareStamp.record`.
    func heardBoard(_ subject: RocketSubject, now: Date = Date()) -> KnownDevice? {
        guard let key = subject.key else { return nil }
        let remote = subject.freshestRelay?.remote
        return rocket(networkID: key.networkID, rocketID: key.rocketID, name: remote?.unitName,
                      relayedID: remote?.relayedUnitID,
                      shared: subject.relays.contains { $0.remote.duplicateIDSuspected(now: now) })
    }

    /// The board that `baseStation` follows: its rocket is said on the
    /// dashboard's strip and in the base station's settings. nil when it is
    /// not one board's for sure. Android twin: `rememberFollowedBoard`.
    func followedBoard(of baseStation: BLEDevice, now: Date = Date()) -> KnownDevice? {
        baseStation.focusRocketID.flatMap { heardBoard(boardID: $0, by: baseStation, now: now) }
    }

    /// What the board of a checklist is yet to be sent of its rocket's
    /// settings, in words, or nil.  A board that has left the rocket is sent
    /// none of them.
    func owedSettings(for list: ChecklistID, rockets: RocketProfileStore) -> String? {
        guard let unitID = list.unitID, rockets.rocketOfBoard(unitID) == list.rocketId else { return nil }
        return waitingToSend(unitID, rockets: rockets)
    }
}

extension BLEFleet {
    /// Every board that a connected device could speak for: its own, or each
    /// one a base station hears.
    private var boardLinks: [BoardLink] {
        devices.filter(\.isConnected).flatMap { device in
            device.isBaseStation
                ? device.remoteRockets.map { BoardLink(device, boardID: $0.rocketID) }
                : [BoardLink(device)]
        }
    }

    /// The one link that reads the board of `list`, or nil: the board's own
    /// before a base station that hears it (settings and pyro arming never ride
    /// LoRa), and of those the one heard last: a board that was given another
    /// ID stays on the base station's list under the old one, too.  Every
    /// screen reads and records through this one, so two links to one board
    /// cannot write its run against each other.  A rocket's own list, from
    /// before a board was put in it, has none.
    func link(to list: ChecklistID, in store: RocketProfileStore) -> BoardLink? {
        guard list.unitID != nil else { return nil }
        let links = boardLinks.filter { store.flownRocket(by: $0, in: self)?.list == list }
        return links.first { !$0.device.isBaseStation }
            ?? links.max { ($0.remote?.lastSeen ?? .distantPast) < ($1.remote?.lastSeen ?? .distantPast) }
    }

    /// Why no link reads the auto steps of `list` although a connected base
    /// station hears its board's ID, or nil (`boardsNotRead`).  Without this
    /// line the rows say "Not connected" beside a base station that is plainly
    /// connected and hears the board.  On a shared ID it goes by the boards on
    /// the ID, never by the relayed name or hardware ID, so it does not come
    /// and go as two boards on one ID take turns naming it.
    func checklistPause(for list: ChecklistID, in store: RocketProfileStore) -> String? {
        guard let unitID = list.unitID, store.rocketOfBoard(unitID) == list.rocketId,
              link(to: list, in: store) == nil else { return nil }
        return boardLinks.lazy.compactMap(boardsNotRead)
            .first { unread in unread.boards.contains { $0.unitID == unitID } }?.why
    }

    /// For the dashboard's line of a board that a base station hears and that
    /// names no checklist (`RocketProfileStore.rocketNamed(by:in:)`): the
    /// sentence to show there when the reason is two or more boards it cannot
    /// choose between, one of them with a checklist (`hasChecklist`).  The
    /// checklist cannot be opened from there then (which board's?), so this
    /// is where the person learns why the line is missing.  With no
    /// checklist on any of them no line is missing, and the slot stays
    /// empty, as it does for a named board without one.
    ///
    /// On a shared Board ID it is a sentence of its own about the missing
    /// line (`sharedNumberNoLine`): "auto steps are paused" would be said of
    /// lists that may have no auto step, or that are flown already.
    ///
    /// One board is enough when the base station hears a board My Devices does
    /// not have: the line is missing then too, and nothing else on the screen
    /// says that the board heard is not this phone's.
    func checklistCannotTell(for link: BoardLink, in store: RocketProfileStore,
                             hasChecklist: (ChecklistID) -> Bool) -> String? {
        guard let unread = boardsNotRead(by: link), unread.boards.count > 1 || unread.foreign,
              unread.boards.contains(where: { board in
                  guard let id = store.rocketOfBoard(board.unitID),
                        store.rocket(id) != nil else { return false }
                  return hasChecklist(ChecklistID(rocketId: id, unitID: board.unitID))
              })
        else { return nil }
        return unread.shared
            ? PreflightChecklist.sharedNumberNoLine(rocketID: unread.rocketID) : unread.why
    }

    /// The boards in My Devices on the Board ID of `link` that its base station
    /// has heard, when it reads none of them, with the sentence that says why:
    ///
    /// - the ID looks shared by two boards in range: every board on it;
    /// - the base station says which board it hears (the hardware ID it relays)
    ///   and My Devices has no such board (`foreign`): every board on the ID;
    /// - two or more boards are on it and nothing picks one: the base station
    ///   relays hardware IDs and cannot say which right now, or it relays none
    ///   and the relayed name picks none (no name heard yet on this
    ///   connection, since the roster starts empty and a full frame can leave
    ///   the name out, or a name that none or several of them have).
    private func boardsNotRead(by link: BoardLink)
        -> (rocketID: Int, shared: Bool, foreign: Bool, boards: [KnownDevice], why: String)? {
        let device = link.device
        guard device.isConnected, device.isBaseStation, !device.unitID.isEmpty,
              !isVirtualRocket(device),
              let rid = link.boardID, let remote = link.remote
        else { return nil }
        let boards = knownDevices.boards(networkID: device.networkID, rocketID: rid)
        guard !boards.isEmpty else { return nil }
        if link.isShared {
            return (Int(rid), true, false, boards, PreflightChecklist.pausedSharedNumber(rocketID: Int(rid)))
        }
        guard knownDevices.heardBoard(boardID: rid, by: device) == nil else { return nil }
        let relayed = remote.relayedUnitID
        if let relayed, !relayed.isEmpty {
            return (Int(rid), false, true, boards, PreflightChecklist.boardNotInMyDevices(rocketID: Int(rid)))
        }
        // "Hasn't said yet": a base station that relays hardware IDs and has
        // none for the board ID now, or one that sends none and has relayed no
        // name.
        let notSaidYet = relayed != nil || remote.unitName.isEmpty
        return (Int(rid), false, false, boards, notSaidYet
                ? PreflightChecklist.nameNotHeard(rocketID: Int(rid))
                : PreflightChecklist.pausedTwoBoards(rocketID: Int(rid)))
    }
}

/// What the dashboard says of the checklist of a board on it.
enum PreflightLine: Equatable {
    /// Its progress, and a tap opens it.
    case list(ChecklistID)
    /// Why it has no line (`BLEFleet.checklistCannotTell`).
    case cannotTell(String)
}

extension BLEFleet {
    /// The line for `link`, or nil: it names no board in a rocket, or no board
    /// of that rocket has a checklist.  Where one has, a board without steps
    /// says so: a second board in the rocket gets no list by itself.
    func checklistLine(for link: BoardLink, in store: RocketProfileStore,
                       preflight: PreflightStore) -> PreflightLine? {
        if let list = store.rocketNamed(by: link, in: self)?.list {
            return preflight.hasSteps(list)
                || preflight.configs.keys.contains { $0.rocketId == list.rocketId && preflight.hasSteps($0) }
                ? .list(list) : nil
        }
        return checklistCannotTell(for: link, in: store, hasChecklist: preflight.hasSteps)
            .map(PreflightLine.cannotTell)
    }
}

extension PreflightAutoContext {
    /// What the auto steps can see of the board `flown` through `link`, the
    /// one that speaks for it (`BLEFleet.link(to:in:)`), with what the board is
    /// yet to be sent.
    static func live(link: BoardLink, flown: FlownRocket, fleet: BLEFleet,
                     syncer: ActiveRocketSyncer,
                     owedSettings: String?) -> PreflightAutoContext {
        let device = link.device
        var frame = device.telemetry
        var heard = device.hasReceivedTelemetry
        if device.isBaseStation {
            // The board's own frames, followed or not: the base station's
            // telemetry is only the followed one's.
            frame = link.remote?.telemetry ?? TelemetryData()
            heard = link.remote != nil
            // Its "live" can outlast the board's signal (#390).
            frame.data_status = link.remote?.effectiveDataStatus() ?? .stale
        } else if frame.data_status == .live, device.isSilent {
            // Connected and silent (a file download holds telemetry back):
            // the last frame is not the rocket's word now.
            frame.data_status = .stale
        }
        let settings = flown.settings
        let features = boardFeatures(of: flown, through: device, fleet: fleet)
        return PreflightAutoContext(
            isConnected: device.isConnected,
            hasTelemetry: heard,
            isRelay: device.isBaseStation,
            telemetry: frame,
            // This board's, and said of this rocket: the syncer follows one
            // board, and what it has done there says nothing about another
            // one, nor about the next rocket of a board that is moved.
            syncState: syncer.state(of: device, in: flown.rocketId),
            // Which firmware each computer runs is only known on its own link.
            firmware: device.isBaseStation ? nil : syncer.firmware(of: device),
            owedSettings: owedSettings,
            profile: settings,
            pyroNotStored: !device.isBaseStation && device.rocketConfig?.pyroStoredOnFlightComputer == false,
            // Not before the rocket has the setting: what stands there is a
            // default that nobody set.
            flightStabilization: features.finControl && settings.owned.contains(.flightStabilization)
                ? FlightStabilizationStateCheck.evaluate(
                    profile: settings, config: device.rocketConfig,
                    isConnected: device.isConnected,
                    isBaseStation: device.isBaseStation)
                : .notApplicable,
            cameraAvailable: features.camera,
            rocketConfigRead: !device.isBaseStation && device.rocketConfig != nil,
            loraRegion: device.isBaseStation ? nil : device.rocketConfig?.loraRegion)
    }

    /// What the board has (a camera port, fins).  On its own link it says so
    /// itself; through a base station it is the board's family as it last reported over Bluetooth (My Devices), never the base
    /// station's own, which names no flight computer.  Unknown reads as a
    /// board that has everything, as it does on a direct link.
    private static func boardFeatures(of flown: FlownRocket, through device: BLEDevice,
                                      fleet: BLEFleet) -> AppFeatures {
        guard device.isBaseStation else { return device.features }
        let rec = fleet.knownDevices.device(for: flown.unitID)
        return AppFeatures(board: BoardFamily.of(fcBoard: rec?.fcBoard, ocBoard: rec?.ocBoard,
                                                 fcFirmware: rec?.fcFirmware,
                                                 ocFirmware: rec?.ocFirmware))
    }
}

/// A checklist as the screens read it now: the link that speaks for its board,
/// what the auto steps see through it, and what that adds to the run.  With no
/// such link the steps see one thing, a setting that the board is yet to be
/// sent.
struct PreflightReading {
    var ctx = PreflightAutoContext()
    /// The rocket's settings, while a link speaks for the board.
    var profile: RocketProfile? = nil
    var seen = PreflightObservation()
    /// Why the auto steps are not being read although a base station hears
    /// the board's ID (`BLEFleet.checklistPause`), for the screen to say.
    var pause: String? = nil

    static func now(list: ChecklistID, fleet: BLEFleet, profileStore: RocketProfileStore,
                    preflight: PreflightStore, syncer: ActiveRocketSyncer) -> PreflightReading {
        var reading = PreflightReading()
        let owed = fleet.knownDevices.owedSettings(for: list, rockets: profileStore)
        if let link = fleet.link(to: list, in: profileStore),
           let flown = profileStore.flownRocket(by: link, in: fleet) {
            reading.ctx = .live(link: link, flown: flown, fleet: fleet, syncer: syncer,
                                owedSettings: owed)
            reading.ctx.known = profileStore.padKnown(
                of: flown.unitID, frame: reading.ctx.telemetry, direct: link.device.isBaseStation ? nil : link.device,
                registry: fleet.knownDevices, syncer: syncer)
            reading.profile = flown.settings
        } else {
            reading.ctx = PreflightAutoContext(owedSettings: owed)
            reading.pause = fleet.checklistPause(for: list, in: profileStore)
        }
        reading.seen = PreflightChecklist.observe(items: preflight.effectiveItems(for: list),
                                                  config: preflight.config(for: list),
                                                  ctx: reading.ctx)
        return reading
    }
}
