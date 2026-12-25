//
//  PreflightLink.swift
//  TinkerRocketApp
//
//  Which rocket a connected link speaks for, and what the pre-flight
//  checklist may read through it.
//
//  A checklist's run is kept per rocket, and the auto steps tick and un-tick
//  it from live telemetry.  So the first question on every screen is whose
//  telemetry this is.  It is NOT "the active rocket's": the active rocket is
//  that of the board whose settings are synced, and the link in hand may be
//  another rocket's board, a board in no rocket, a base station following some
//  other board, or the Virtual Rocket.  Read as the active rocket's, each of
//  those would tick, un-tick or freeze a list that is not theirs.
//

import Foundation

/// The rocket a link's telemetry speaks for right now.
struct FlownRocket: Equatable {
    /// The rocket, as its checklist is keyed.
    let rocketId: UUID
    /// The board heard on the link: the connected board itself, or the one a
    /// base station is following.
    let unitID: String
    /// The rocket's settings.
    let settings: RocketProfile
}

extension RocketProfileStore {

    /// The rocket a link with these facts speaks for, or nil when it speaks
    /// for none the app can name:
    ///
    /// - the Virtual Rocket, whose scripted flights are nobody's;
    /// - a link whose identity is not read yet (`unitID` empty: role and
    ///   network are not final either);
    /// - a board that is in no rocket;
    /// - a base station following nothing, or a board it has not heard on
    ///   this connection (its last frame is then empty or the last board's),
    ///   or one My Devices cannot tell from another: two boards on the
    ///   board ID, and the relayed name (`focusName`) picks neither;
    /// - a base station following a board ID that two boards in range seem to
    ///   share (`focusShared`): it folds both into one, so a frame may be the
    ///   other board's or a blend.  The pyro commands refuse on the same flag.
    ///
    /// The board's record is the only authority, on both kinds of link: the
    /// rocket a board was in last does not count.
    func flownRocket(unitID: String, isBaseStation: Bool, networkID: UInt8,
                     focusRocketID: UInt8?, focusHeard: Bool, focusName: String?,
                     focusShared: Bool,
                     knownDevices: KnownDeviceStore?, isVirtual: Bool) -> FlownRocket? {
        guard !isVirtual, !unitID.isEmpty else { return nil }
        let board: String
        if isBaseStation {
            guard let rid = focusRocketID, focusHeard, !focusShared,
                  let record = knownDevices?.rocket(networkID: networkID, rocketID: rid,
                                                    name: focusName)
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

    /// The rocket `device` speaks for as it stands now.  Re-resolve on every
    /// render: a base station's answer moves with the board it follows.
    func flownRocket(by device: BLEDevice, in fleet: BLEFleet) -> FlownRocket? {
        rocket(of: device, in: fleet, shared: device.focusedRocketIDShared)
    }

    /// The rocket `device` names, whether or not its frames may be read for
    /// that rocket now.  The dashboard's line shows and opens this rocket's
    /// checklist, so while its auto steps are paused the list is still there
    /// to tick by hand, and to say why (`BLEFleet.checklistPause`).  Nothing
    /// is read or recorded through it: that goes by `BLEFleet.link(flying:in:)`.
    ///
    /// It is `flownRocket(by:in:)` without the shared-ID guard, with one
    /// exception: a shared board ID that two or more boards in My Devices are
    /// on names none (`KnownDeviceStore.nameAlternates`), or the line would
    /// flip between two rockets' checklists.
    func rocketNamed(by device: BLEDevice, in fleet: BLEFleet) -> FlownRocket? {
        if device.isBaseStation, let rid = device.focusRocketID,
           fleet.knownDevices.nameAlternates(boardID: rid, heardBy: device) {
            return nil
        }
        return rocket(of: device, in: fleet, shared: false)
    }

    private func rocket(of device: BLEDevice, in fleet: BLEFleet, shared: Bool) -> FlownRocket? {
        guard device.deviceType != .unknown else { return nil }
        let focus = device.focusRocketID
        let remote = focus.flatMap { rid in device.remoteRockets.first { $0.rocketID == rid } }
        return flownRocket(unitID: device.unitID, isBaseStation: device.isBaseStation,
                           networkID: device.networkID, focusRocketID: focus,
                           focusHeard: remote != nil, focusName: remote?.unitName,
                           focusShared: shared,
                           knownDevices: fleet.knownDevices,
                           isVirtual: fleet.isVirtualRocket(device))
    }
}

extension KnownDeviceStore {
    /// Whether the name a base station relays for `boardID` cannot say which
    /// of this phone's boards it hears: the ID looks shared, and two or more
    /// of them are on it.  They are then the likely pair, and the name
    /// alternates between them about once a second.
    func nameAlternates(boardID: UInt8, heardBy baseStation: BLEDevice, now: Date = Date()) -> Bool {
        baseStation.isDuplicateIDSuspected(rocketID: boardID, now: now)
            && boards(networkID: baseStation.networkID, rocketID: boardID).count > 1
    }

    /// The board that `baseStation` follows, by the name it relays: its rocket
    /// is said on the dashboard's strip and in the base station's settings. nil
    /// when it is not one board's for sure, and while that name alternates
    /// between two of this phone's boards, or what is said would flip between
    /// their rockets. Android twin: `rememberFollowedBoard`.
    func followedBoard(of baseStation: BLEDevice, now: Date = Date()) -> KnownDevice? {
        guard let focus = baseStation.focusRocketID,
              !nameAlternates(boardID: focus, heardBy: baseStation, now: now) else { return nil }
        return rocket(networkID: baseStation.networkID, rocketID: focus,
                      name: baseStation.remoteRockets.first { $0.rocketID == focus }?.unitName)
    }

    /// What the boards in a rocket are yet to be sent, in words, or nil. Of
    /// several boards, by name.
    func owedSettings(in rocketId: UUID, rockets: RocketProfileStore) -> String? {
        let boards = rockets.boards(in: rocketId)
        if boards.count == 1 { return waitingToSend(boards[0], rockets: rockets) }
        let lines = boardsWaiting(in: rocketId, rockets: rockets)
        return lines.isEmpty ? nil : lines.joined(separator: " ")
    }
}

extension BLEFleet {
    /// The one connected link that speaks for `rocketId`, or nil: a board of
    /// its own before a base station following one (settings and pyro arming
    /// never ride LoRa).  Of several boards the one whose settings are synced,
    /// or "Board settings confirmed" could not be read, else the first
    /// connected.  Every screen reads and records through this one, so two
    /// links to one rocket cannot write its run against each other.
    func link(flying rocketId: UUID, in store: RocketProfileStore) -> BLEDevice? {
        let links = devices.filter {
            $0.isConnected && store.flownRocket(by: $0, in: self)?.rocketId == rocketId
        }
        return links.first { $0 === directRocket }
            ?? links.first { !$0.isBaseStation } ?? links.first
    }
}

extension BLEFleet {
    /// Why no link reads `rocketId`'s auto steps although a connected base
    /// station hears its board's ID, or nil (`boardsNotRead`).  Without this
    /// line the rows say "Not connected" beside a base station that is plainly
    /// connected and following the rocket.  It goes by the boards on the ID,
    /// never by the relayed name, so it does not come and go as two boards on
    /// one ID take turns naming it.
    func checklistPause(for rocketId: UUID, in store: RocketProfileStore) -> String? {
        guard link(flying: rocketId, in: store) == nil else { return nil }
        for device in devices {
            if let unread = boardsNotRead(by: device),
               unread.boards.contains(where: { store.rocketOfBoard($0.unitID) == rocketId }) {
                return unread.why
            }
        }
        return nil
    }

    /// For the dashboard's line under a base station that names no rocket
    /// (`RocketProfileStore.rocketNamed(by:in:)`): the sentence to show there
    /// when the reason is two or more boards it cannot choose between, one
    /// of them in a rocket that has a checklist (`hasChecklist`).  The
    /// checklist cannot be opened from there then (which rocket's?), so this
    /// is where the person learns why the line is missing.  With no
    /// checklist on any of them no line is missing, and the slot stays
    /// empty, as it does for a named rocket without one.
    ///
    /// On a shared board ID it is a sentence of its own about the missing
    /// line (`sharedNumberNoLine`): "auto steps are paused" would be said of
    /// lists that may have no auto step, or that are flown already.
    func checklistCannotTell(for device: BLEDevice, in store: RocketProfileStore,
                             hasChecklist: (UUID) -> Bool) -> String? {
        guard let unread = boardsNotRead(by: device), unread.boards.count > 1,
              unread.boards.contains(where: { board in
                  guard let id = store.rocketOfBoard(board.unitID),
                        store.rocket(id) != nil else { return false }
                  return hasChecklist(id)
              })
        else { return nil }
        return unread.shared
            ? PreflightChecklist.sharedNumberNoLine(rocketID: unread.rocketID) : unread.why
    }

    /// The boards in My Devices on the board ID `device` follows and has
    /// heard, when it reads none of them, with the sentence that says why:
    ///
    /// - the ID looks shared by two boards in range: every board on it;
    /// - two or more boards are on it and the relayed name picks none: no
    ///   name heard yet on this connection (the roster starts empty, and a
    ///   full frame can leave the name out), or a name that none or several
    ///   of them have.
    private func boardsNotRead(by device: BLEDevice)
        -> (rocketID: Int, shared: Bool, boards: [KnownDevice], why: String)? {
        guard device.isConnected, device.isBaseStation, !device.unitID.isEmpty,
              !isVirtualRocket(device),
              let rid = device.focusRocketID,
              let remote = device.remoteRockets.first(where: { $0.rocketID == rid })
        else { return nil }
        let boards = knownDevices.boards(networkID: device.networkID, rocketID: rid)
        if device.focusedRocketIDShared {
            return boards.isEmpty ? nil
                : (Int(rid), true, boards, PreflightChecklist.pausedSharedNumber(rocketID: Int(rid)))
        }
        guard boards.count > 1,
              knownDevices.rocket(networkID: device.networkID, rocketID: rid,
                                  name: remote.unitName) == nil
        else { return nil }
        return (Int(rid), false, boards, remote.unitName.isEmpty
                ? PreflightChecklist.nameNotHeard(rocketID: Int(rid))
                : PreflightChecklist.pausedTwoBoards(rocketID: Int(rid)))
    }
}

extension PreflightAutoContext {
    /// What the auto steps can see of the rocket `flown` through `device`,
    /// the link that speaks for it (`BLEFleet.link(flying:in:)`), with what
    /// its boards are yet to be sent.
    static func live(device: BLEDevice, flown: FlownRocket, fleet: BLEFleet,
                     syncer: ActiveRocketSyncer,
                     owedSettings: String?) -> PreflightAutoContext {
        var frame = device.telemetry
        var heard = device.hasReceivedTelemetry
        if device.isBaseStation {
            // A base station's last frame is this rocket's only when it names
            // the board being followed.  Its own placeholder names none, and
            // right after a change of board it is still the last one's.
            let focus = device.focusRocketID.map { Int($0) }
            heard = heard && focus != nil && frame.source_rocket_id == focus
            // And its "live" can outlast the rocket's signal (#390).
            frame.data_status = device.effectiveDataStatus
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
            // This link's, and said of this rocket: the syncer follows one
            // board, and what it has done there says nothing about another
            // one, nor about the next rocket of a board that is moved.
            syncState: syncer.state(of: device, in: flown.rocketId),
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

    /// What the rocket's board has (a camera port, fins).  On its own link
    /// the board says; through a base station it is the followed board's
    /// family as it last reported over Bluetooth (My Devices), never the base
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

/// A rocket's checklist as the screens read it now: the link that speaks for
/// the rocket, what the auto steps see through it, and what that adds to the
/// run.  With no such link the steps see one thing, a setting that one of the
/// rocket's boards is yet to be sent.
struct PreflightReading {
    var ctx = PreflightAutoContext()
    /// The rocket's settings, while a link speaks for it.
    var profile: RocketProfile? = nil
    var seen = PreflightObservation()
    /// Why the auto steps are not being read although a base station hears
    /// the ID of this rocket's board (`BLEFleet.checklistPause`), for the
    /// screen to say.
    var pause: String? = nil

    static func now(rocketId: UUID, fleet: BLEFleet, profileStore: RocketProfileStore,
                    preflight: PreflightStore, syncer: ActiveRocketSyncer) -> PreflightReading {
        var reading = PreflightReading()
        let owed = fleet.knownDevices.owedSettings(in: rocketId, rockets: profileStore)
        if let link = fleet.link(flying: rocketId, in: profileStore),
           let flown = profileStore.flownRocket(by: link, in: fleet),
           flown.rocketId == rocketId {
            reading.ctx = .live(device: link, flown: flown, fleet: fleet, syncer: syncer,
                                owedSettings: owed)
            reading.profile = flown.settings
        } else {
            reading.ctx = PreflightAutoContext(owedSettings: owed)
            reading.pause = fleet.checklistPause(for: rocketId, in: profileStore)
        }
        reading.seen = PreflightChecklist.observe(items: preflight.effectiveItems(for: rocketId),
                                                  config: preflight.config(for: rocketId),
                                                  ctx: reading.ctx)
        return reading
    }
}
