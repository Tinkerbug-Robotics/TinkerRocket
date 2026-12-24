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
//  the last board the app bound settings to, and the link in hand may be
//  another rocket's board, a board in no rocket, a base station following
//  some other rocket, or the Virtual Rocket.  Read as the active rocket's,
//  each of those would tick, un-tick or freeze a list that is not theirs.
//

import Foundation

/// The rocket a link's telemetry speaks for right now.
struct FlownRocket: Equatable {
    /// The rocket, as its checklist is keyed.
    let rocketId: UUID
    /// The board heard on the link: the connected board itself, or the one a
    /// base station is following.
    let unitID: String
    /// That board's settings in the rocket, when it has any yet.
    let settings: RocketProfile?
}

extension RocketProfileStore {

    /// The rocket a link with these facts speaks for, or nil when it speaks
    /// for none the app can name:
    ///
    /// - the Virtual Rocket, whose scripted flights are nobody's;
    /// - a link whose identity is not read yet (`unitID` empty: role and
    ///   network are not final either);
    /// - a board that is in no rocket;
    /// - a base station following nothing, or a rocket it has not heard on
    ///   this connection (its last frame is then empty or the last rocket's),
    ///   or a rocket number more than one board in My Devices is on.  The
    ///   name a base station relays cannot pick between them here: it is the
    ///   last one it heard for that number, and for the first seconds after
    ///   one board is switched off and the other on it is still the first's;
    /// - a base station following a rocket number that two rockets in range
    ///   seem to share (`focusShared`): it folds both into one, so a frame may
    ///   be the other rocket's or a blend.  The pyro commands refuse on the
    ///   same flag.
    ///
    /// The board-to-rocket map is the only authority, on both kinds of link:
    /// the settings a board last flew with do not put it in a rocket.
    func flownRocket(unitID: String, isBaseStation: Bool, networkID: UInt8,
                     focusRocketID: UInt8?, focusHeard: Bool, focusShared: Bool,
                     knownDevices: KnownDeviceStore?, isVirtual: Bool) -> FlownRocket? {
        guard !isVirtual, !unitID.isEmpty else { return nil }
        let board: String
        if isBaseStation {
            guard let rid = focusRocketID, focusHeard, !focusShared,
                  let record = knownDevices?.rocket(networkID: networkID, rocketID: rid)
            else { return nil }
            board = record.unitID
        } else {
            board = unitID
        }
        guard !board.isEmpty, let rocketId = rocketOfBoardMap[board],
              rocket(rocketId) != nil
        else { return nil }
        return FlownRocket(rocketId: rocketId, unitID: board,
                           settings: settings(rocketId: rocketId, unitID: board))
    }

    /// The rocket `device` speaks for as it stands now.  Re-resolve on every
    /// render: a base station's answer moves with the rocket it follows.
    func flownRocket(by device: BLEDevice, in fleet: BLEFleet) -> FlownRocket? {
        guard device.deviceType != .unknown else { return nil }
        let focus = device.focusRocketID
        let remote = focus.flatMap { rid in device.remoteRockets.first { $0.rocketID == rid } }
        return flownRocket(unitID: device.unitID, isBaseStation: device.isBaseStation,
                           networkID: device.networkID, focusRocketID: focus,
                           focusHeard: remote != nil,
                           focusShared: device.focusedRocketIDShared,
                           knownDevices: fleet.knownDevices,
                           isVirtual: fleet.isVirtualRocket(device))
    }
}

extension BLEFleet {
    /// The one connected link that speaks for `rocketId`, or nil: its own
    /// board before a base station following it (settings and pyro arming
    /// never ride LoRa), and the first connected of several.  Every screen
    /// reads and records through this one, so two links to one rocket cannot
    /// write its run against each other.
    func link(flying rocketId: UUID, in store: RocketProfileStore) -> BLEDevice? {
        let links = devices.filter {
            $0.isConnected && store.flownRocket(by: $0, in: self)?.rocketId == rocketId
        }
        return links.first { !$0.isBaseStation } ?? links.first
    }
}

extension BLEFleet {
    /// Why no link reads `rocketId`'s auto steps although a connected base
    /// station hears its rocket number, or nil: the number is one two rockets
    /// in range seem to share, or one two boards in My Devices are on.
    /// Without this line the rows say "Not connected" beside a base station
    /// that is plainly connected and following the rocket.
    func checklistPause(for rocketId: UUID, in store: RocketProfileStore) -> String? {
        guard link(flying: rocketId, in: store) == nil else { return nil }
        for device in devices where device.isConnected && device.isBaseStation
            && !device.unitID.isEmpty && !isVirtualRocket(device) {
            guard let rid = device.focusRocketID,
                  device.remoteRockets.contains(where: { $0.rocketID == rid })
            else { continue }
            let onNumber = knownDevices.devices.filter {
                $0.deviceType != .baseStation && $0.networkID == device.networkID
                    && $0.rocketID == rid
            }
            guard onNumber.contains(where: { store.rocketOfBoardMap[$0.unitID] == rocketId })
            else { continue }
            if onNumber.count > 1 {
                return PreflightChecklist.pausedTwoBoards(rocketID: Int(rid))
            }
            if device.focusedRocketIDShared {
                return PreflightChecklist.pausedSharedNumber(rocketID: Int(rid))
            }
        }
        return nil
    }
}

extension PreflightAutoContext {
    /// What the auto steps can see of the rocket `flown` through `device`,
    /// the link that speaks for it (`BLEFleet.link(flying:in:)`).
    static func live(device: BLEDevice, flown: FlownRocket, fleet: BLEFleet,
                     syncer: ActiveRocketSyncer,
                     activeProfileID: UUID?) -> PreflightAutoContext {
        var frame = device.telemetry
        var heard = device.hasReceivedTelemetry
        if device.isBaseStation {
            // A base station's last frame is this rocket's only when it names
            // the rocket being followed.  Its own placeholder names none, and
            // right after a change of rocket it is still the last one's.
            let focus = device.focusRocketID.map { Int($0) }
            heard = heard && focus != nil && frame.source_rocket_id == focus
            // And its "live" can outlast the rocket's signal (#390).
            frame.data_status = device.effectiveDataStatus
        } else if frame.data_status == .live, !device.heardTelemetryLately {
            // Connected and silent (a file download holds telemetry back):
            // the last frame is not the rocket's word now.
            frame.data_status = .stale
        }
        let profile = flown.settings
        // The syncer follows one board, the first directly connected rocket,
        // with the active settings.  Its state is this rocket's only then.
        let syncerIsHere = device === fleet.directRocket
            && profile != nil && profile?.id == activeProfileID
        let features = boardFeatures(of: flown, through: device, fleet: fleet)
        return PreflightAutoContext(
            isConnected: device.isConnected,
            hasTelemetry: heard,
            isRelay: device.isBaseStation,
            telemetry: frame,
            syncState: syncerIsHere ? syncer.syncState : .idle,
            profile: profile,
            guidance: features.finControl
                ? GuidanceStateCheck.evaluate(
                    profile: profile, config: device.rocketConfig,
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
    /// station's own, which names no rocket board.  Unknown reads as a board
    /// that has everything, as it does on a direct link.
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
/// run.  With no such link the steps see nothing and nothing is recorded.
struct PreflightReading {
    var ctx = PreflightAutoContext()
    var profile: RocketProfile? = nil
    var seen = PreflightObservation()
    /// Why the auto steps are not being read although a base station hears
    /// this rocket's number (`BLEFleet.checklistPause`), for the screen to say.
    var pause: String? = nil

    static func now(rocketId: UUID, fleet: BLEFleet, profileStore: RocketProfileStore,
                    preflight: PreflightStore, syncer: ActiveRocketSyncer) -> PreflightReading {
        guard let link = fleet.link(flying: rocketId, in: profileStore),
              let flown = profileStore.flownRocket(by: link, in: fleet),
              flown.rocketId == rocketId
        else {
            return PreflightReading(pause: fleet.checklistPause(for: rocketId, in: profileStore))
        }
        let ctx = PreflightAutoContext.live(device: link, flown: flown, fleet: fleet,
                                            syncer: syncer,
                                            activeProfileID: profileStore.activeProfile?.id)
        let seen = PreflightChecklist.observe(items: preflight.effectiveItems(for: rocketId),
                                              config: preflight.config(for: rocketId),
                                              ctx: ctx)
        return PreflightReading(ctx: ctx, profile: flown.settings, seen: seen)
    }
}
