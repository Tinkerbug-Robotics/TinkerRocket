//
//  PreflightLinkTests.swift
//  TinkerRocketAppTests
//
//  Whose telemetry a link carries, for the pre-flight checklist.  A rocket's
//  run is ticked, un-ticked and frozen by live telemetry, so reading a link
//  as the wrong rocket's writes into the wrong rocket's record.  These pin
//  the one rule every checklist screen goes through
//  (Models/PreflightLink.swift).
//

import XCTest
@testable import TinkerRocketApp

final class PreflightLinkTests: XCTestCase {

    private var tempDir: URL!
    private var suiteName: String!
    private var defaults: UserDefaults!
    private var store: RocketProfileStore!
    private var known: KnownDeviceStore!
    private var fleet: BLEFleet!
    private var preflight: PreflightStore!
    private var syncer: ActiveRocketSyncer!

    override func setUpWithError() throws {
        tempDir = FileManager.default.temporaryDirectory
            .appendingPathComponent("preflight-link-\(UUID().uuidString)", isDirectory: true)
        suiteName = "preflight-link-tests-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suiteName)
        store = RocketProfileStore(directory: tempDir.appendingPathComponent("rockets"),
                                   defaults: defaults)
        known = KnownDeviceStore(defaults: defaults)
        fleet = BLEFleet(knownDevices: known)
        preflight = PreflightStore(directory: tempDir.appendingPathComponent("preflight"))
        syncer = ActiveRocketSyncer()
    }

    override func tearDownWithError() throws {
        fleet.disconnectAll()
        defaults.removePersistentDomain(forName: suiteName)
        try? FileManager.default.removeItem(at: tempDir)
    }

    // MARK: - Fixtures

    /// A rocket with one board in it.
    private func rocket(_ name: String, board unit: String) -> Rocket {
        let r = store.addRocket(name: name)
        store.moveBoard(unit, to: r.id)
        return r
    }

    /// A directly connected flight computer, in the fleet.
    private func direct(_ unit: String, connected: Bool = true) -> BLEDevice {
        let d = BLEDevice(peripheral: nil, name: "TR-R-Test")
        d.isConnected = connected
        d.unitID = unit
        fleet.devices.append(d)
        return d
    }

    /// A connected base station on network `nid`, in the fleet.
    private func baseStation(nid: UInt8 = 7) -> BLEDevice {
        let d = BLEDevice(peripheral: nil, name: "TR-B-Test")
        d.isConnected = true
        d.unitID = "base0001"
        d.networkID = nid
        fleet.devices.append(d)
        return d
    }

    /// A directly connected flight computer on a link of its own, so that it
    /// can be made the active one: the board whose settings are synced.
    private func linked(_ unit: String) -> BLEDevice {
        let d = FirmwareUpdateLiveDeviceTests.LinkedDevice(UUID())
        d.commandTap = { _, _ in }
        fleet.linkDidConnect(d, link: d.peripheralID!, name: "TR-R-Test")
        d.unitID = unit
        return d
    }

    /// My Devices knows `unit` by board ID `rid` on network `nid`.
    private func register(_ unit: String, nid: UInt8 = 7, rid: UInt8, name: String = "R") {
        known.deviceDidReportIdentity(unitID: unit, name: name, deviceType: .rocket,
                                      networkID: nid, rocketID: rid, pusher: nil)
    }

    private func frame(_ body: String) -> Data { "{\(body)}".data(using: .utf8)! }

    /// A whole relayed frame from board ID `rid`: logging, health word in.
    /// `extra` is more keys, each led by its comma.
    private func relayed(rid: Int, state: String = "READY", fs: Int = 0x40,
                         name: String = "R", extra: String = "") -> Data {
        frame(#""rid":\#(rid),"run":"\#(name)","st":"\#(state)","fs":\#(fs),"h":1"# + extra)
    }

    /// Of a base station the board on `boardID`, else the one it follows.
    private func flown(_ d: BLEDevice, _ boardID: UInt8? = nil) -> FlownRocket? {
        store.flownRocket(by: BoardLink(d, boardID: boardID), in: fleet)
    }

    /// The sentence the dashboard's slot under `d` shows, every board
    /// having a checklist unless `has` says otherwise of its rocket.
    private func cannotTell(_ d: BLEDevice, _ boardID: UInt8? = nil,
                            has: (UUID) -> Bool = { _ in true }) -> String? {
        fleet.checklistCannotTell(for: BoardLink(d, boardID: boardID), in: store) { has($0.rocketId) }
    }

    /// The checklist of `unit` in a rocket, or of its one board (the first, by
    /// hardware ID).
    private func list(_ rocketId: UUID, _ unit: String? = nil) -> ChecklistID {
        ChecklistID(rocketId: rocketId, unitID: unit ?? store.boards(in: rocketId).first)
    }

    private func link(_ rocketId: UUID, _ unit: String? = nil) -> BLEDevice? {
        fleet.link(to: list(rocketId, unit), in: store)?.device
    }

    private func reading(_ rocketId: UUID, _ unit: String? = nil) -> PreflightReading {
        PreflightReading.now(list: list(rocketId, unit), fleet: fleet, profileStore: store,
                             preflight: preflight, syncer: syncer)
    }

    /// What the steps see of `flown` through `d` now.
    private func live(_ d: BLEDevice, _ flown: FlownRocket, _ boardID: UInt8? = nil) -> PreflightAutoContext {
        PreflightAutoContext.live(link: BoardLink(d, boardID: boardID), flown: flown, fleet: fleet, syncer: syncer,
                                  owedSettings: known.owedSettings(for: flown.list, rockets: store))
    }

    /// The row of a step on `rocketId`'s checklist now.
    private func row(_ step: PreflightItem, of rocketId: UUID, _ unit: String? = nil) -> PreflightAutoState? {
        PreflightChecklist.autoState(step, in: reading(rocketId, unit).ctx,
                                     config: preflight.config(for: list(rocketId, unit)))
    }

    // MARK: - Which rocket a link speaks for

    func testABoardSpeaksForTheRocketItIsIn() {
        let a = rocket("Alpha", board: "aaaa1111")
        let d = direct("aaaa1111")
        XCTAssertEqual(flown(d)?.rocketId, a.id)
        XCTAssertEqual(flown(d)?.unitID, "aaaa1111")
        XCTAssertEqual(flown(d)?.settings.id, a.id)
        // The rocket's settings as they are now.
        store.edit(a.id) { $0.pyro1Enabled = true }
        XCTAssertEqual(flown(d)?.settings.pyro1Enabled, true)
        // Another board in it speaks for the same rocket, with the same
        // settings: they are the rocket's.
        store.moveBoard("aaaa2222", to: a.id)
        let second = flown(direct("aaaa2222"))
        XCTAssertEqual(second?.rocketId, a.id)
        XCTAssertEqual(second?.unitID, "aaaa2222")
        XCTAssertEqual(second?.settings, flown(d)?.settings)
    }

    /// Before the identity readback the link has no unit id, and a board
    /// that is in no rocket has no rocket: neither speaks for one, whatever
    /// the active rocket is.
    func testALinkWithNoRocketSpeaksForNone() {
        let a = rocket("Alpha", board: "aaaa1111")
        store.setActive(a.id)
        XCTAssertNil(flown(direct("")))
        XCTAssertNil(flown(direct("ffff0000")))
        // A link whose kind is not known yet is not a rocket's either.
        let unclear = direct("aaaa1111")
        XCTAssertEqual(flown(unclear)?.rocketId, a.id)
        unclear.deviceType = .unknown
        XCTAssertNil(flown(unclear))
        // A record is kept for a board that is in no rocket, too (its
        // calibrations): it speaks for none.
        store.saveMagCal(MagCalData(offsetX: 1, offsetY: 2, offsetZ: 3, fieldR_uT: 48, residualUT: 0.5,
                                    calibratedOnUnitID: "bbbb2222", calibratedAt: Date()), for: "bbbb2222")
        XCTAssertNotNil(store.boards["bbbb2222"])
        XCTAssertNil(flown(direct("bbbb2222")))
        // Taken out of its rocket, a board stops speaking for it, though the
        // rocket it was last in is kept.
        let d = direct("aaaa1111")
        XCTAssertEqual(flown(d)?.rocketId, a.id)
        store.unassignBoard("aaaa1111")
        XCTAssertEqual(store.lastRocket(of: "aaaa1111"), a.id)
        XCTAssertNil(flown(d))
        // In another rocket now, it speaks for that one, until that is deleted.
        let b = rocket("Bravo", board: "aaaa1111")
        XCTAssertEqual(flown(d)?.rocketId, b.id)
        store.deleteRocket(b.id)
        XCTAssertNil(flown(d))
    }

    /// The defect: the dashboard read every link as the ACTIVE rocket's.
    /// With Alpha active and Bravo's board connected, Bravo's telemetry
    /// ticked and un-ticked Alpha's list.
    func testAnotherRocketsBoardIsNotReadAsTheActiveRockets() {
        let a = rocket("Alpha", board: "aaaa1111")
        let b = rocket("Bravo", board: "bbbb2222")
        store.setActive(a.id)
        let log = preflight.addStep(PreflightItem.auto(.loggingActive), to: list(a.id))
        preflight.assign(log.id, to: list(b.id))

        let d = direct("bbbb2222")
        d.parseTelemetryData(frame(#""st":"READY","fs":64"#))      // logging
        XCTAssertEqual(flown(d)?.rocketId, b.id)

        // Alpha: nothing connected speaks for it.
        XCTAssertNil(link(a.id))
        XCTAssertFalse(reading(a.id).ctx.isConnected)
        XCTAssertTrue(reading(a.id).seen.isEmpty)
        // Bravo: its own board does.
        XCTAssertTrue(link(b.id) === d)
        XCTAssertTrue(reading(b.id).ctx.isConnected)
        XCTAssertFalse(reading(b.id).seen.verified.isEmpty)
    }

    func testABaseStationSpeaksForTheRocketItFollowsOnceHeard() {
        let a = rocket("Alpha", board: "aaaa1111")
        register("aaaa1111", rid: 1)
        let bs = baseStation()
        XCTAssertNil(flown(bs), "following nothing")

        // Re-seeded on reconnect, before the board is heard on this
        // connection: the last frame is empty, not this board's.
        bs.focusRocketID = 1
        XCTAssertNil(flown(bs))

        bs.parseTelemetryData(relayed(rid: 1))
        XCTAssertEqual(flown(bs)?.rocketId, a.id)
        XCTAssertEqual(flown(bs)?.unitID, "aaaa1111")

        // It moves on to a board My Devices does not know.
        bs.parseTelemetryData(relayed(rid: 2))
        bs.focusRocketID = 2
        XCTAssertNil(flown(bs))
    }

    /// Two boards in My Devices on one board ID: the name the base station
    /// relays picks between them.  When it picks neither (neither has the
    /// name, or both do, as two boards set up with Skip, or none has been
    /// relayed yet) the base station names no rocket, and both checklists and
    /// the dashboard's line say why: nothing else on screen would.
    func testTwoBoardsOnOneBoardIDAreToldApartByTheRelayedName() {
        let atlas = rocket("Atlas", board: "aaaa1111")
        let zeus = rocket("Zeus", board: "bbbb2222")
        let other = rocket("Other", board: "cccc3333")
        register("aaaa1111", rid: 1, name: "Atlas FC")
        register("bbbb2222", rid: 1, name: "Zeus FC")
        let bs = baseStation()

        // No name relayed yet (the roster starts empty with every
        // connection, and a full frame can leave the name out): its own
        // sentence, since "give one a different name" is no advice here.
        let waiting = PreflightChecklist.nameNotHeard(rocketID: 1)
        bs.parseTelemetryData(frame(#""rid":1,"st":"READY","fs":64,"h":1"#))
        XCTAssertEqual(bs.remoteRockets.first?.unitName, "")
        XCTAssertNil(flown(bs))
        XCTAssertNil(store.rocketNamed(by: BoardLink(bs), in: fleet))
        XCTAssertEqual(reading(atlas.id).pause, waiting)
        XCTAssertEqual(reading(zeus.id).pause, waiting)
        XCTAssertNil(reading(other.id).pause)
        XCTAssertEqual(cannotTell(bs), waiting)

        bs.parseTelemetryData(relayed(rid: 1, name: "Zeus FC"))
        XCTAssertEqual(flown(bs)?.rocketId, zeus.id)
        XCTAssertEqual(store.rocketNamed(by: BoardLink(bs), in: fleet)?.rocketId, zeus.id)
        XCTAssertTrue(link(zeus.id) === bs)
        XCTAssertNil(reading(zeus.id).pause)
        // Atlas is simply not on the air: "Not connected" is the whole truth.
        XCTAssertNil(reading(atlas.id).pause)
        XCTAssertNil(cannotTell(bs))

        // A name neither board has.
        let why = PreflightChecklist.pausedTwoBoards(rocketID: 1)
        bs.parseTelemetryData(relayed(rid: 1, name: "TinkerRocket"))
        XCTAssertFalse(bs.focusedRocketIDShared)
        XCTAssertNil(flown(bs))
        XCTAssertNil(store.rocketNamed(by: BoardLink(bs), in: fleet))
        XCTAssertTrue(reading(zeus.id).seen.isEmpty)
        XCTAssertEqual(reading(atlas.id).pause, why)
        XCTAssertEqual(reading(zeus.id).pause, why)
        XCTAssertNil(reading(other.id).pause)
        XCTAssertEqual(cannotTell(bs), why)

        // Only where a checklist line is missing: with no checklist on
        // either rocket the slot stays empty, as it does under a link that
        // names a rocket with no steps.
        XCTAssertNil(cannotTell(bs) { _ in false })
        XCTAssertNil(cannotTell(bs) { $0 == other.id })
        XCTAssertEqual(cannotTell(bs) { $0 == atlas.id }, why)

        // A base station that is gone explains nothing.
        bs.isConnected = false
        XCTAssertNil(cannotTell(bs))
        XCTAssertNil(reading(atlas.id).pause)
        bs.isConnected = true

        // Both boards under that one name.
        register("aaaa1111", rid: 1, name: "TinkerRocket")
        register("bbbb2222", rid: 1, name: "TinkerRocket")
        XCTAssertNil(flown(bs))
        XCTAssertEqual(reading(atlas.id).pause, why)
        XCTAssertEqual(cannotTell(bs), why)

        // Its own board connected: that link reads the rocket, nothing is
        // paused for it.
        let own = direct("bbbb2222")
        XCTAssertTrue(link(zeus.id) === own)
        XCTAssertNil(reading(zeus.id).pause)
        XCTAssertEqual(reading(atlas.id).pause, why)

        // Neither board in a rocket: nobody's checklist is missing a line.
        store.unassignBoard("aaaa1111")
        store.unassignBoard("bbbb2222")
        XCTAssertNil(cannotTell(bs))
    }

    /// The usual way a person's own board ID gets flagged: two of their boards
    /// on it, both switched on.  The relayed name then alternates about once
    /// a second, so nothing here may go by it: the link names no rocket;
    /// both checklists hold the paused sentence and the dashboard's slot its
    /// own, whatever name is relayed.
    func testASharedBoardIDTwoOfYourBoardsAreOnNamesNeitherWhateverTheRelayedName() {
        let atlas = rocket("Atlas", board: "aaaa1111")
        let zeus = rocket("Zeus", board: "bbbb2222")
        let other = rocket("Other", board: "cccc3333")
        register("aaaa1111", rid: 1, name: "Atlas FC")
        register("bbbb2222", rid: 1, name: "Zeus FC")
        let log = preflight.addStep(PreflightItem.auto(.loggingActive), to: list(atlas.id))
        preflight.assign(log.id, to: list(zeus.id))
        let bs = baseStation()
        let why = PreflightChecklist.pausedSharedNumber(rocketID: 1)
        for name in ["Atlas FC", "Zeus FC", "Atlas FC", "Zeus FC"] {
            bs.parseTelemetryData(relayed(rid: 1, name: name, extra: #","dup":1"#))
            XCTAssertTrue(bs.focusedRocketIDShared, name)
            XCTAssertNil(flown(bs), name)
            XCTAssertNil(store.rocketNamed(by: BoardLink(bs), in: fleet), name)
            XCTAssertEqual(reading(atlas.id).pause, why, name)
            XCTAssertEqual(reading(zeus.id).pause, why, name)
            XCTAssertNil(reading(other.id).pause, name)
            XCTAssertTrue(reading(atlas.id).seen.isEmpty, name)
            XCTAssertTrue(reading(zeus.id).seen.isEmpty, name)
            // The slot speaks of the missing line, not of auto steps: the
            // lists may have none, or be flown already.
            XCTAssertEqual(cannotTell(bs), PreflightChecklist.sharedNumberNoLine(rocketID: 1), name)
            XCTAssertNil(cannotTell(bs) { _ in false }, name)
            XCTAssertNil(known.followedBoard(of: bs), name)
        }
        // One board of the phone on it: that one, or somebody else's.
        register("bbbb2222", rid: 2, name: "Zeus FC")
        XCTAssertEqual(known.followedBoard(of: bs)?.unitID, "aaaa1111")
        XCTAssertEqual(known.heardBoard(boardID: 2, by: bs)?.unitID, "bbbb2222")
    }

    /// An older base station does not flag a shared ID: the name it relays
    /// alternates, and that counts the same for half a minute after the last
    /// change.  A steady name again is the board's word.
    func testARelayedNameThatAlternatesNamesNeitherBoard() throws {
        let atlas = rocket("Atlas", board: "aaaa1111")
        let zeus = rocket("Zeus", board: "bbbb2222")
        register("aaaa1111", rid: 1, name: "Atlas FC")
        register("bbbb2222", rid: 1, name: "Zeus FC")
        let bs = baseStation()
        bs.parseTelemetryData(relayed(rid: 1, name: "Atlas FC"))
        bs.parseTelemetryData(relayed(rid: 1, name: "Zeus FC"))
        XCTAssertEqual(known.followedBoard(of: bs)?.unitID, "bbbb2222", "one change is a rename")
        XCTAssertEqual(flown(bs)?.rocketId, zeus.id)

        bs.parseTelemetryData(relayed(rid: 1, name: "Atlas FC"))
        let seen = try XCTUnwrap(bs.remoteRockets.first?.nameAlternationSeenAt)
        XCTAssertNil(bs.telemetry.duplicate_id)
        XCTAssertTrue(bs.focusedRocketIDShared)
        XCTAssertNil(flown(bs))
        XCTAssertNil(store.rocketNamed(by: BoardLink(bs), in: fleet))
        for id in [atlas.id, zeus.id] {
            XCTAssertEqual(reading(id).pause, PreflightChecklist.pausedSharedNumber(rocketID: 1))
        }
        XCTAssertEqual(cannotTell(bs), PreflightChecklist.sharedNumberNoLine(rocketID: 1))
        XCTAssertNil(known.followedBoard(of: bs, now: seen.addingTimeInterval(30)))
        XCTAssertEqual(known.followedBoard(of: bs, now: seen.addingTimeInterval(30.001))?.unitID, "aaaa1111")

        // Board IDs are per network, and only flight computers' count.
        bs.networkID = 8
        XCTAssertNil(known.followedBoard(of: bs))
        bs.networkID = 7
        known.deviceDidReportIdentity(unitID: "cccc3333", name: "Base", deviceType: .baseStation,
                                      networkID: 7, rocketID: 1, pusher: nil)
        known.forget("bbbb2222")
        XCTAssertEqual(known.followedBoard(of: bs)?.unitID, "aaaa1111")
    }

    /// Why a base station is not read is said of the rockets the boards on the
    /// ID are in, not of the one a board was last in: that rocket's checklist
    /// is not paused by a board that was taken out of it, and misses no line.
    func testTheRocketABoardWasLastInIsNotSaidToBeUnread() {
        register("aaaa1111", rid: 1, name: "TinkerRocket")
        register("bbbb2222", rid: 1, name: "TinkerRocket")
        let bs = baseStation()
        for shared in [false, true] {
            let atlas = rocket("Atlas", board: "aaaa1111").id, zeus = rocket("Zeus", board: "bbbb2222").id
            bs.parseTelemetryData(relayed(rid: 1, name: "TinkerRocket", extra: shared ? #","dup":1"# : ""))
            XCTAssertEqual(bs.focusedRocketIDShared, shared)
            for id in [atlas, zeus] {
                XCTAssertNotNil(reading(id).pause, "shared \(shared)")
                XCTAssertNotNil(cannotTell(bs) { $0 == id }, "shared \(shared)")
            }

            store.unassignBoard("aaaa1111")
            XCTAssertEqual(store.lastRocket(of: "aaaa1111"), atlas)
            XCTAssertNil(reading(atlas).pause, "shared \(shared)")
            XCTAssertNil(cannotTell(bs) { $0 == atlas }, "shared \(shared)")
            // The other board on the ID is still in its rocket.
            XCTAssertNotNil(reading(zeus).pause, "shared \(shared)")
            XCTAssertNotNil(cannotTell(bs) { $0 == zeus }, "shared \(shared)")
        }
    }

    // MARK: - The board the base station names ("rui")

    /// A relayed frame from a base station that says which board it hears:
    /// `board` is its hardware ID, "" for "cannot say right now".
    private func relayed(rid: Int, board: String, name: String = "R", extra: String = "") -> Data {
        relayed(rid: rid, name: name, extra: #","rui":"\#(board)""# + extra)
    }

    /// The case the name could never settle: two boards set up with Skip,
    /// both "TinkerRocket" on board ID 1.  The hardware ID the base station
    /// relays picks the board; "" takes that back (the board restarted, or
    /// the other was switched on in its place), and then the name is not
    /// asked, since it is still the last board's.
    func testTwoBoardsWithOneNameAreToldApartByTheRelayedHardwareID() {
        let atlas = rocket("Atlas", board: "aaaa1111")
        let zeus = rocket("Zeus", board: "bbbb2222")
        let other = rocket("Other", board: "cccc3333")
        register("aaaa1111", rid: 1, name: "TinkerRocket")
        register("bbbb2222", rid: 1, name: "TinkerRocket")
        let log = preflight.addStep(PreflightItem.auto(.loggingActive), to: list(atlas.id))
        preflight.assign(log.id, to: list(zeus.id))
        let bs = baseStation()

        bs.parseTelemetryData(relayed(rid: 1, board: "bbbb2222", name: "TinkerRocket"))
        XCTAssertEqual(bs.remoteRockets.first?.relayedUnitID, "bbbb2222")
        XCTAssertEqual(flown(bs)?.rocketId, zeus.id)
        XCTAssertEqual(flown(bs)?.unitID, "bbbb2222")
        XCTAssertEqual(store.rocketNamed(by: BoardLink(bs), in: fleet)?.rocketId, zeus.id)
        XCTAssertTrue(link(zeus.id) === bs)
        XCTAssertEqual(reading(zeus.id).seen, PreflightObservation(verified: [log.id]))
        XCTAssertTrue(reading(atlas.id).seen.isEmpty, "Atlas is not the board on the air")
        XCTAssertNil(reading(zeus.id).pause)
        XCTAssertNil(reading(atlas.id).pause)
        XCTAssertNil(cannotTell(bs))

        // The other board switched on in its place, and its beacon heard.
        bs.parseTelemetryData(relayed(rid: 1, board: "aaaa1111", name: "TinkerRocket"))
        XCTAssertEqual(flown(bs)?.rocketId, atlas.id)
        XCTAssertTrue(link(atlas.id) === bs)
        XCTAssertNil(link(zeus.id))

        // Between the swap and that beacon the base station says "": neither.
        let waiting = PreflightChecklist.nameNotHeard(rocketID: 1)
        bs.parseTelemetryData(relayed(rid: 1, board: "", name: "TinkerRocket"))
        XCTAssertEqual(bs.remoteRockets.first?.relayedUnitID, "")
        XCTAssertNil(flown(bs))
        XCTAssertNil(store.rocketNamed(by: BoardLink(bs), in: fleet))
        XCTAssertEqual(reading(atlas.id).pause, waiting)
        XCTAssertEqual(reading(zeus.id).pause, waiting)
        XCTAssertNil(reading(other.id).pause)
        XCTAssertEqual(cannotTell(bs), waiting)
        XCTAssertNil(cannotTell(bs) { _ in false })

        // Told apart by name as well: the name is still not asked.  It is the
        // one the LAST board said, and that board may be the one swapped out.
        register("aaaa1111", rid: 1, name: "Atlas FC")
        register("bbbb2222", rid: 1, name: "Zeus FC")
        bs.parseTelemetryData(relayed(rid: 1, board: "", name: "Zeus FC"))
        XCTAssertNil(flown(bs))
        XCTAssertEqual(reading(zeus.id).pause, waiting)
        XCTAssertEqual(cannotTell(bs), waiting)

        // A frame with no "rui" at all (an older board's beacon): the name.
        bs.parseTelemetryData(relayed(rid: 1, name: "Zeus FC"))
        XCTAssertNil(bs.remoteRockets.first?.relayedUnitID)
        XCTAssertEqual(flown(bs)?.rocketId, zeus.id)
        XCTAssertNil(cannotTell(bs))
    }

    /// With one board on the board ID "" changes nothing: the board ID is
    /// enough, as it was.  Only a hardware ID says the board on the air is not it.
    func testOneBoardOnTheIDIsReadWhileTheBaseStationCannotSayWhichBoard() {
        let a = rocket("Alpha", board: "aaaa1111")
        register("aaaa1111", rid: 1)
        let bs = baseStation()
        bs.parseTelemetryData(relayed(rid: 1, board: ""))
        XCTAssertEqual(flown(bs)?.rocketId, a.id)
        XCTAssertNil(reading(a.id).pause)
        XCTAssertNil(cannotTell(bs))
    }

    /// Another flyer's board on the same network and board ID, or one this
    /// phone has never connected to: the base station names a board My Devices
    /// does not have.  It was read as this phone's board on that ID; now it is
    /// nobody's, and the checklist and the dashboard
    /// say so, since nothing else on the screen would.
    func testABoardMyDevicesDoesNotHaveIsNotReadAsTheBoardOnItsID() {
        let a = rocket("Alpha", board: "aaaa1111")
        let other = rocket("Other", board: "cccc3333")
        register("aaaa1111", rid: 1)
        let log = preflight.addStep(PreflightItem.auto(.loggingActive), to: list(a.id))
        let bs = baseStation()
        let why = PreflightChecklist.boardNotInMyDevices(rocketID: 1)

        bs.parseTelemetryData(relayed(rid: 1, board: "ffff9999"))
        XCTAssertNil(flown(bs))
        XCTAssertNil(store.rocketNamed(by: BoardLink(bs), in: fleet))
        XCTAssertNil(link(a.id))
        XCTAssertTrue(reading(a.id).seen.isEmpty, "the stranger's logging is not Alpha's")
        XCTAssertEqual(reading(a.id).pause, why)
        XCTAssertNil(reading(other.id).pause)
        XCTAssertEqual(cannotTell(bs), why)
        // Only where a checklist line is missing.
        XCTAssertNil(cannotTell(bs) { _ in false })
        XCTAssertNil(cannotTell(bs) { $0 == other.id })

        // Alpha's own board on that ID: read.
        bs.parseTelemetryData(relayed(rid: 1, board: "aaaa1111"))
        XCTAssertEqual(flown(bs)?.rocketId, a.id)
        XCTAssertEqual(reading(a.id).seen, PreflightObservation(verified: [log.id]))
        XCTAssertNil(reading(a.id).pause)
        XCTAssertNil(cannotTell(bs))

        // A stranger on an ID none of this phone's boards is on: nobody's
        // checklist is missing a line, so nothing is said.
        bs.parseTelemetryData(relayed(rid: 2, board: "ffff9999"))
        bs.focusRocketID = 2
        XCTAssertNil(flown(bs))
        XCTAssertNil(reading(a.id).pause)
        XCTAssertNil(cannotTell(bs))
    }

    /// A board given a new board ID from another phone: My Devices here still
    /// has the old one.  The relayed hardware ID finds it; the board ID alone
    /// (a base station that relays none) does not.
    func testABoardRenumberedElsewhereIsFoundByTheRelayedHardwareID() {
        let a = rocket("Alpha", board: "aaaa1111")
        register("aaaa1111", rid: 1)
        let bs = baseStation()

        bs.parseTelemetryData(relayed(rid: 4))
        bs.focusRocketID = 4
        XCTAssertNil(flown(bs))

        bs.parseTelemetryData(relayed(rid: 4, board: "aaaa1111"))
        XCTAssertEqual(flown(bs)?.rocketId, a.id)
        XCTAssertEqual(flown(bs)?.unitID, "aaaa1111")
        XCTAssertTrue(link(a.id) === bs)
        XCTAssertNil(cannotTell(bs))
    }

    /// The relayed hardware ID does not undo the shared-ID flag: while two
    /// boards seem to be on the board ID a frame may be either's, whichever the
    /// last beacon named.
    func testASharedBoardIDNamesNeitherWhateverTheRelayedHardwareID() {
        let atlas = rocket("Atlas", board: "aaaa1111")
        let zeus = rocket("Zeus", board: "bbbb2222")
        register("aaaa1111", rid: 1, name: "TinkerRocket")
        register("bbbb2222", rid: 1, name: "TinkerRocket")
        let bs = baseStation()
        let why = PreflightChecklist.pausedSharedNumber(rocketID: 1)
        for board in ["aaaa1111", "bbbb2222", "", "ffff9999"] {
            bs.parseTelemetryData(relayed(rid: 1, board: board, name: "TinkerRocket",
                                          extra: #","dup":1"#))
            XCTAssertNil(flown(bs), board)
            XCTAssertEqual(reading(atlas.id).pause, why, board)
            XCTAssertEqual(reading(zeus.id).pause, why, board)
            XCTAssertEqual(cannotTell(bs), PreflightChecklist.sharedNumberNoLine(rocketID: 1), board)
        }
    }

    /// One of this phone's boards and somebody else's on one board ID: the
    /// relayed hardware ID alternates between them with their beacons.  The
    /// dashboard's line still names the rocket of the one board on the ID,
    /// steadily, so its checklist opens and says why it is paused;
    /// nothing is read through it.
    func testASharedBoardIDWithOneBoardOnItKeepsItsLineWhateverTheRelayedHardwareID() {
        let a = rocket("Alpha", board: "aaaa1111")
        register("aaaa1111", rid: 1)
        let bs = baseStation()
        for board in ["aaaa1111", "ffff9999", "", "aaaa1111", "ffff9999"] {
            bs.parseTelemetryData(relayed(rid: 1, board: board, extra: #","dup":1"#))
            XCTAssertNil(flown(bs), board)
            XCTAssertNil(link(a.id), board)
            XCTAssertEqual(store.rocketNamed(by: BoardLink(bs), in: fleet)?.rocketId, a.id, board)
            XCTAssertEqual(reading(a.id).pause, PreflightChecklist.pausedSharedNumber(rocketID: 1), board)
            XCTAssertNil(cannotTell(bs), board)
        }
    }

    /// A relayed board that is in no rocket speaks for none.
    func testARelayedBoardInNoRocketSpeaksForNone() {
        _ = rocket("Alpha", board: "aaaa1111")
        register("aaaa1111", rid: 1)
        store.unassignBoard("aaaa1111")
        let bs = baseStation()
        bs.parseTelemetryData(relayed(rid: 1))
        XCTAssertNil(flown(bs))
    }

    /// The Virtual Rocket's network and board ID can match a real board's, and
    /// its flights carry no "simulated" flag.
    func testTheVirtualRocketSpeaksForNone() {
        let a = rocket("Alpha", board: "aaaa1111")
        func ask(virtual: Bool) -> FlownRocket? {
            register("aaaa1111", rid: 1)
            return store.flownRocket(unitID: "virtual1", isBaseStation: true, networkID: 7,
                                     boardID: 1, heard: true, name: "R",
                                     shared: false,
                                     knownDevices: known, isVirtual: virtual)
        }
        XCTAssertEqual(ask(virtual: false)?.rocketId, a.id)
        XCTAssertNil(ask(virtual: true))
    }

    /// Two boards in range set to one board ID reach the base station as one:
    /// a frame may be either's, or a blend.  It then speaks for no rocket.  A
    /// board on its own link is nobody else's, whatever the flag.
    func testABaseStationFollowingASharedBoardIDSpeaksForNone() {
        let a = rocket("Alpha", board: "aaaa1111")
        register("aaaa1111", rid: 1)
        func ask(base: Bool, shared: Bool) -> FlownRocket? {
            store.flownRocket(unitID: base ? "base0001" : "aaaa1111", isBaseStation: base,
                              networkID: 7, boardID: base ? 1 : nil,
                              heard: base, name: base ? "R" : nil,
                              shared: shared,
                              knownDevices: known, isVirtual: false)
        }
        XCTAssertEqual(ask(base: true, shared: false)?.rocketId, a.id)
        XCTAssertNil(ask(base: true, shared: true))
        XCTAssertEqual(ask(base: false, shared: false)?.rocketId, a.id)
        XCTAssertEqual(ask(base: false, shared: true)?.rocketId, a.id)
    }

    /// The same through the link itself.  The base station says "dup" on the
    /// followed board's frames while it suspects two boards, and leaves the
    /// key out once it clears.  While it is there nothing is read or recorded
    /// for the rocket: a tick stays on, and none is added.
    func testABaseStationThatHearsTwoBoardsAsOneRecordsNothing() {
        let a = rocket("Alpha", board: "aaaa1111")
        register("aaaa1111", rid: 1)
        let log = preflight.addStep(PreflightItem.auto(.loggingActive), to: list(a.id))
        let bs = baseStation()
        bs.parseTelemetryData(relayed(rid: 1))
        XCTAssertFalse(bs.focusedRocketIDShared)
        XCTAssertEqual(flown(bs)?.rocketId, a.id)
        XCTAssertEqual(reading(a.id).seen, PreflightObservation(verified: [log.id]))
        XCTAssertNil(reading(a.id).pause)

        // Shared, and logging: no tick, and the screen is told why.
        bs.parseTelemetryData(relayed(rid: 1, extra: #","dup":1"#))
        XCTAssertTrue(bs.focusedRocketIDShared)
        XCTAssertNil(flown(bs))
        XCTAssertNil(link(a.id))
        XCTAssertFalse(reading(a.id).ctx.isConnected)
        XCTAssertTrue(reading(a.id).seen.isEmpty)
        XCTAssertEqual(reading(a.id).pause, PreflightChecklist.pausedSharedNumber(rocketID: 1))
        // The link still names its rocket, so the dashboard keeps the line
        // and its checklist opens; one board on the ID is no "can't tell".
        XCTAssertEqual(store.rocketNamed(by: BoardLink(bs), in: fleet)?.rocketId, a.id)
        XCTAssertNil(cannotTell(bs))

        // Shared, and not logging: a tick the run holds is not taken off.
        preflight.record(PreflightObservation(verified: [log.id]), for: list(a.id))
        bs.parseTelemetryData(relayed(rid: 1, fs: 0, extra: #","dup":1"#))
        XCTAssertTrue(reading(a.id).seen.isEmpty)

        // The flag clears: the same frame is the rocket's word again.
        bs.parseTelemetryData(relayed(rid: 1, fs: 0))
        XCTAssertEqual(flown(bs)?.rocketId, a.id)
        XCTAssertEqual(reading(a.id).seen, PreflightObservation(lapsed: [log.id]))
    }

    /// The fleet knows its virtual base station from a real one, and with a
    /// real board registered on the virtual rocket's own numbers (network 7,
    /// board ID 1) the virtual link still speaks for no rocket.  Async and on
    /// the main actor, like MultiRocketWireTests: the driver must not be
    /// released inside a synchronous test (swiftlang/swift#87316).
    @MainActor
    func testTheFleetsVirtualBaseStationSpeaksForNone() async throws {
        let a = rocket("Alpha", board: "aaaa1111")
        register("aaaa1111", rid: 1, name: "Booster")
        fleet.startVirtualRocket()
        defer { fleet.disconnectAll() }
        let virtual = try XCTUnwrap(fleet.devices.first { fleet.isVirtualRocket($0) })
        XCTAssertFalse(fleet.isVirtualRocket(direct("aaaa1111")))

        let deadline = Date().addingTimeInterval(5)
        while virtual.focusRocketID == nil, Date() < deadline {
            try await Task.sleep(nanoseconds: 10_000_000)
        }
        XCTAssertEqual(virtual.focusRocketID, 1, "the virtual rocket is being relayed")
        XCTAssertEqual(virtual.networkID, 7)
        XCTAssertNil(flown(virtual))
        // Nor does it explain a missing line: with two real boards on its
        // numbers that no name tells apart, the slot under it stays empty.
        _ = rocket("Bravo", board: "bbbb2222")
        register("aaaa1111", rid: 1, name: "TinkerRocket")
        register("bbbb2222", rid: 1, name: "TinkerRocket")
        XCTAssertNil(store.rocketNamed(by: BoardLink(virtual), in: fleet))
        XCTAssertNil(cannotTell(virtual))
        register("bbbb2222", rid: 2, name: "TinkerRocket")
        // The real board on those numbers is unaffected.
        XCTAssertTrue(link(a.id) === fleet.devices.first { $0.unitID == "aaaa1111" })
    }

    // MARK: - The one link per board

    func testABoardsOwnLinkIsReadBeforeABaseStation() {
        let a = rocket("Alpha", board: "aaaa1111")
        register("aaaa1111", rid: 1)
        let bs = baseStation()
        bs.parseTelemetryData(relayed(rid: 1))
        XCTAssertTrue(link(a.id) === bs)

        let d = direct("aaaa1111")
        XCTAssertTrue(link(a.id) === d)
        // A link that has dropped speaks for nothing.
        d.isConnected = false
        XCTAssertTrue(link(a.id) === bs)
    }

    /// Two boards of one rocket, both connected: each is read for its own list,
    /// whichever connected first and whichever has its settings synced.
    func testEachOfTwoBoardsInOneRocketIsReadForItsOwnList() {
        let a = rocket("Alpha", board: "aaaa1111")
        store.moveBoard("aaaa2222", to: a.id)
        let log = preflight.addStep(PreflightItem.auto(.loggingActive), to: list(a.id, "aaaa1111"))
        preflight.assign(log.id, to: list(a.id, "aaaa2222"))
        let first = linked("aaaa1111"), second = linked("aaaa2222")
        first.receive(#"{"st":"READY","fs":0}"#)
        second.receive(#"{"st":"READY","fs":64}"#)          // logging

        for active in [first, second] {
            fleet.makeActive(active)
            XCTAssertTrue(fleet.directRocket === active)
            XCTAssertTrue(link(a.id, "aaaa1111") === first)
            XCTAssertTrue(link(a.id, "aaaa2222") === second)
            XCTAssertTrue(reading(a.id, "aaaa1111").seen.isEmpty)
            XCTAssertEqual(reading(a.id, "aaaa2222").seen, PreflightObservation(verified: [log.id]))
        }

        // One drops: nothing else reads its list.
        fleet.linkDidDrop(second.peripheralID!, name: "TR-R-Test") {}
        XCTAssertNil(link(a.id, "aaaa2222"))
        XCTAssertTrue(link(a.id, "aaaa1111") === first)
        XCTAssertTrue(reading(a.id, "aaaa2222").seen.isEmpty)
    }

    /// The case this is for: one base station hears both boards of a rocket.
    /// Each list has its own line, steps, readings and ticks, the followed
    /// board's and the other one's.
    func testABaseStationThatHearsBothBoardsOfARocketReadsEachForItsOwnList() {
        let a = rocket("Alpha", board: "aaaa1111")
        store.moveBoard("aaaa2222", to: a.id)
        register("aaaa1111", rid: 1, name: "Main")
        register("aaaa2222", rid: 2, name: "Backup")
        let main = list(a.id, "aaaa1111"), backup = list(a.id, "aaaa2222")
        let log = preflight.addStep(PreflightItem.auto(.loggingActive), to: main)
        preflight.assign(log.id, to: backup)
        let wadding = preflight.addStep(PreflightItem(title: "Wadding"), to: main)
        let bs = baseStation()
        bs.parseTelemetryData(relayed(rid: 1, name: "Main"))
        bs.parseTelemetryData(relayed(rid: 2, fs: 0, name: "Backup"))
        XCTAssertEqual(bs.focusRocketID, 1)

        XCTAssertEqual(fleet.checklistLine(for: BoardLink(bs, boardID: 1), in: store, preflight: preflight), .list(main))
        XCTAssertEqual(fleet.checklistLine(for: BoardLink(bs, boardID: 2), in: store, preflight: preflight), .list(backup))
        for (unit, boardID) in [("aaaa1111", UInt8(1)), ("aaaa2222", 2)] {
            let link = fleet.link(to: list(a.id, unit), in: store)
            XCTAssertTrue(link?.device === bs)
            XCTAssertEqual(link?.boardID, boardID)
        }
        // The followed one logs, the other does not.
        XCTAssertEqual(reading(a.id, "aaaa1111").seen, PreflightObservation(verified: [log.id]))
        XCTAssertTrue(reading(a.id, "aaaa2222").seen.isEmpty)
        XCTAssertTrue(reading(a.id, "aaaa2222").ctx.hasTelemetry)
        XCTAssertEqual(row(log, of: a.id, "aaaa2222"), .pending("Not logging"))
        preflight.record(reading(a.id, "aaaa1111").seen, for: main)
        preflight.setChecked(wadding.id, checked: true, for: main)
        XCTAssertFalse(preflight.hasRunState(for: backup))

        // It logs now, and still nobody follows it.
        bs.parseTelemetryData(relayed(rid: 2, name: "Backup"))
        XCTAssertEqual(bs.focusRocketID, 1)
        XCTAssertEqual(reading(a.id, "aaaa2222").seen, PreflightObservation(verified: [log.id]))
        preflight.record(reading(a.id, "aaaa2222").seen, for: backup)
        // Its liftoff is its own list's, too.
        bs.parseTelemetryData(relayed(rid: 2, state: "INFLIGHT", name: "Backup"))
        XCTAssertTrue(reading(a.id, "aaaa2222").seen.launched)
        XCTAssertFalse(reading(a.id, "aaaa1111").seen.launched)
    }

    /// A board that was given another ID is on the base station's list twice:
    /// the entry it is heard under now is the one that is read.
    func testABoardOnTwoIDsIsReadWhereItWasHeardLast() {
        let a = rocket("Alpha", board: "aaaa1111")
        register("aaaa1111", rid: 1)
        let bs = baseStation()
        let id = #","rui":"aaaa1111""#
        bs.parseTelemetryData(relayed(rid: 1, extra: id))
        bs.parseTelemetryData(relayed(rid: 4, extra: id))
        bs.remoteRockets[0].lastSeen = Date().addingTimeInterval(-60)
        XCTAssertEqual(fleet.link(to: list(a.id), in: store)?.boardID, 4)
        bs.remoteRockets[1].lastSeen = Date().addingTimeInterval(-90)
        XCTAssertEqual(fleet.link(to: list(a.id), in: store)?.boardID, 1)
    }

    /// A list is of a board in a rocket.  Moved to another rocket, the board is
    /// read for its list there, and the old one waits; the rocket's own list,
    /// from before it had a board, is nobody's to read.
    func testAListIsReadWhileItsBoardIsInItsRocket() {
        let a = rocket("Alpha", board: "aaaa1111"), b = store.addRocket(name: "Bravo")
        let d = direct("aaaa1111")
        XCTAssertTrue(link(a.id, "aaaa1111") === d)
        XCTAssertNil(fleet.link(to: ChecklistID(rocketId: a.id), in: store))
        store.edit(a.id) { $0.pyro1Enabled = true }
        XCTAssertNotNil(reading(a.id, "aaaa1111").ctx.owedSettings)
        XCTAssertNil(PreflightReading.now(list: ChecklistID(rocketId: a.id), fleet: fleet, profileStore: store,
                                          preflight: preflight, syncer: syncer).ctx.owedSettings)

        store.moveBoard("aaaa1111", to: b.id)
        XCTAssertNil(link(a.id, "aaaa1111"))
        XCTAssertNil(reading(a.id, "aaaa1111").ctx.owedSettings)
        XCTAssertTrue(link(b.id, "aaaa1111") === d)
    }

    // MARK: - The dashboard's line

    /// A board without steps says so only beside another list of its rocket.
    func testABoardWithNoStepsHasALineOnlyWhereItsRocketHasAChecklist() {
        preflight.migrateToStepMenu(rocketIds: [])
        let a = rocket("Alpha", board: "aaaa1111"), b = rocket("Bravo", board: "bbbb2222")
        store.moveBoard("aaaa2222", to: a.id)
        func line(_ unit: String) -> PreflightLine? {
            let d = fleet.devices.first { $0.unitID == unit } ?? direct(unit)
            return fleet.checklistLine(for: BoardLink(d), in: store, preflight: preflight)
        }
        XCTAssertNil(line("aaaa1111"))
        preflight.addStep(.heading("At the pad"), to: list(a.id, "aaaa1111"))
        XCTAssertNil(line("aaaa1111"), "headings alone are no checklist")
        XCTAssertNil(line("aaaa2222"))
        preflight.addStep(PreflightItem(title: "Wadding"), to: list(a.id, "aaaa1111"))
        XCTAssertEqual(line("aaaa1111"), .list(list(a.id, "aaaa1111")))
        XCTAssertEqual(line("aaaa2222"), .list(list(a.id, "aaaa2222")))
        XCTAssertNil(line("bbbb2222"))
        XCTAssertNil(line("cccc3333"), "in no rocket")
        XCTAssertEqual(b.name, "Bravo")
    }

    // MARK: - What the steps may read
    // MARK: - What the steps may read

    /// Right after the base station is told to follow another board its own
    /// last frame is still the old one's.  The board is read from what was
    /// heard of it.
    func testABoardIsReadFromItsOwnFramesWhicheverOneIsFollowed() throws {
        let a = rocket("Alpha", board: "aaaa1111")
        let b = rocket("Bravo", board: "bbbb2222")
        register("aaaa1111", rid: 1, name: "A")
        register("bbbb2222", rid: 2, name: "B")
        let bs = baseStation()
        bs.parseTelemetryData(relayed(rid: 1, state: "INFLIGHT", name: "A"))
        bs.parseTelemetryData(relayed(rid: 2, name: "B"))
        bs.focusRocketID = 2                        // the mirror still holds board 1
        XCTAssertEqual(bs.telemetry.source_rocket_id, 1)

        let now = try XCTUnwrap(flown(bs))
        XCTAssertEqual(now.rocketId, b.id)
        let ctx = live(bs, now)
        XCTAssertTrue(ctx.hasTelemetry)
        XCTAssertTrue(ctx.isRelay)
        XCTAssertFalse(PreflightChecklist.showsFlight(ctx),
                       "board 1's flight is not Bravo's liftoff")
        let left = try XCTUnwrap(flown(bs, 1))
        XCTAssertEqual(left.rocketId, a.id)
        XCTAssertTrue(PreflightChecklist.showsFlight(live(bs, left, 1)))

        // A board it has not heard has no frames, and names no rocket.
        XCTAssertNil(flown(bs, 3))
        XCTAssertFalse(live(bs, now, 3).hasTelemetry)
    }

    /// The board that is not followed any more is still read, from its own
    /// frames: the mirror holds the other board's last one at once, and that
    /// says "not logging".
    func testTheBoardThatWasLeftIsStillReadFromItsOwnFrames() {
        let a = rocket("Alpha", board: "aaaa1111")
        let b = rocket("Bravo", board: "bbbb2222")
        register("aaaa1111", rid: 1, name: "A")
        register("bbbb2222", rid: 2, name: "B")
        let log = preflight.addStep(PreflightItem.auto(.loggingActive), to: list(a.id))
        let bs = baseStation()
        bs.parseTelemetryData(relayed(rid: 1, name: "A"))
        bs.parseTelemetryData(relayed(rid: 2, fs: 0, name: "B"))
        let seen = Date(timeIntervalSinceReferenceDate: 790_000_000)
        XCTAssertEqual(reading(a.id).seen, PreflightObservation(verified: [log.id]))
        preflight.record(reading(a.id).seen, for: list(a.id), at: seen)

        fleet.setFocus(baseStation: bs, rocketID: 2)
        XCTAssertEqual(bs.telemetry.source_rocket_id, 2)
        XCTAssertTrue(link(b.id) === bs)
        XCTAssertTrue(link(a.id) === bs)
        XCTAssertEqual(row(log, of: a.id), .good(since: seen))
        XCTAssertTrue(reading(a.id).seen.isEmpty)
    }

    /// Connected is not the same as talking: a direct link that has gone
    /// quiet (a file download holds telemetry back) still holds a last
    /// frame marked live.
    func testAQuietDirectLinksLastFrameIsNotLive() throws {
        _ = rocket("Alpha", board: "aaaa1111")
        let d = direct("aaaa1111")
        d.parseTelemetryData(frame(#""st":"READY","fs":64"#))
        let now = try XCTUnwrap(flown(d))
        func ctx() -> PreflightAutoContext { live(d, now) }
        XCTAssertEqual(ctx().telemetry.data_status, .live)
        XCTAssertEqual(PreflightChecklist.autoStatus(.loggingActive, in: ctx()), .satisfied)

        d.nowProvider = { Date().addingTimeInterval(10) }
        XCTAssertEqual(ctx().telemetry.data_status, .stale)
        XCTAssertEqual(PreflightChecklist.autoStatus(.loggingActive, in: ctx()),
                       .waiting("Waiting for telemetry"))
    }

    /// A base station goes on marking its last frame live after the board has
    /// gone silent (#390).  The steps read how long ago the board was heard,
    /// not the frame's word.
    func testABaseStationsLastFrameIsNotLiveOnceTheBoardIsSilent() throws {
        _ = rocket("Alpha", board: "aaaa1111")
        register("aaaa1111", rid: 1)
        let bs = baseStation()
        bs.parseTelemetryData(relayed(rid: 1))
        let now = try XCTUnwrap(flown(bs))
        XCTAssertEqual(live(bs, now).telemetry.data_status, .live)
        XCTAssertEqual(PreflightChecklist.autoStatus(.loggingActive, in: live(bs, now)), .satisfied)

        // Heard within the threshold: still live.
        bs.remoteRockets[0].lastSeen = Date().addingTimeInterval(-1)
        XCTAssertEqual(live(bs, now).telemetry.data_status, .live)

        // Ten seconds of silence, and the frame itself still says live.
        bs.remoteRockets[0].lastSeen = Date().addingTimeInterval(-10)
        XCTAssertEqual(bs.remoteRockets[0].telemetry.data_status, .live)
        XCTAssertEqual(live(bs, now).telemetry.data_status, .stale)
        XCTAssertEqual(PreflightChecklist.autoStatus(.loggingActive, in: live(bs, now)),
                       .waiting("Waiting for telemetry"))
    }

    /// A base station on firmware from before "tr":2 (2026-12-17) marks every
    /// relayed frame of a board with a fix "tr":1, with all the vital keys in
    /// it.  Through it the list ticks, a tick comes off when the board says
    /// so, and INFLIGHT is a liftoff.
    func testAnOlderBaseStationsFramesTickAndUntickTheList() {
        let a = rocket("Alpha", board: "aaaa1111")
        register("aaaa1111", rid: 1)
        let steps = [PreflightItemKind.connected, .loraRegion, .gnssFix, .loggingActive]
            .map { preflight.addStep(PreflightItem.auto($0), to: list(a.id)) }
        let log = steps[3]
        let bs = baseStation()
        let fix = #","nsat":11,"lat":38.5,"lon":-77.5,"tr":1"#

        bs.parseTelemetryData(relayed(rid: 1, extra: fix))
        XCTAssertTrue(bs.telemetry.tier1_trimmed)
        XCTAssertEqual(reading(a.id).seen, PreflightObservation(verified: steps.map(\.id)))
        preflight.record(reading(a.id).seen, for: list(a.id))

        // A frame that lost its flags and its fix says nothing against them.
        bs.parseTelemetryData(frame(#""rid":1,"run":"R","st":"READY","h":1,"tr":1"#))
        XCTAssertTrue(reading(a.id).seen.isEmpty)

        // Logging stops, said with the flags key: the tick comes off.
        bs.parseTelemetryData(relayed(rid: 1, fs: 0, extra: fix))
        XCTAssertEqual(reading(a.id).seen, PreflightObservation(lapsed: [log.id]))
        preflight.record(reading(a.id).seen, for: list(a.id))

        bs.parseTelemetryData(relayed(rid: 1, state: "INFLIGHT", fs: 0x41, extra: fix))
        XCTAssertTrue(PreflightChecklist.showsFlight(reading(a.id).ctx))
        XCTAssertEqual(reading(a.id).seen, PreflightObservation(launched: true))
    }

    /// Heard through a base station alone, "Board settings confirmed" is
    /// recorded as a step that link cannot check, and counts.  Then the
    /// rocket's board connects directly: it is the link read, its settings are
    /// not read yet, and the record goes so the step is back on the list.
    func testTheRocketsOwnBoardPutsSettingsBackOnTheListAfterABaseStation() {
        let a = rocket("Alpha", board: "aaaa1111")
        register("aaaa1111", rid: 1)
        let sync = preflight.addStep(PreflightItem.auto(.settingsSynced), to: list(a.id))
        func row() -> PreflightAutoState? { self.row(sync, of: a.id) }
        let cannot = PreflightChecklist.needsDirectLink

        let bs = baseStation()
        bs.parseTelemetryData(relayed(rid: 1))
        XCTAssertEqual(reading(a.id).seen, PreflightObservation(notApplicable: [sync.id: cannot]))
        preflight.record(reading(a.id).seen, for: list(a.id))
        XCTAssertTrue(reading(a.id).seen.isEmpty)
        XCTAssertEqual(row(), .notApplicable(cannot))

        let d = direct("aaaa1111")
        XCTAssertTrue(link(a.id) === d)
        XCTAssertEqual(row(), .pending(ActiveRocketSyncer.readingText))
        XCTAssertEqual(reading(a.id).seen, PreflightObservation(applicable: [sync.id]))
        preflight.record(reading(a.id).seen, for: list(a.id))
        XCTAssertEqual(preflight.config(for: list(a.id))?.notApplicable, [:])
        XCTAssertTrue(reading(a.id).seen.isEmpty)
    }

    /// A board's settings are its own rocket's, whichever rocket is the active
    /// one.
    func testTheStepsReadTheLinksOwnSettings() throws {
        let a = rocket("Alpha", board: "aaaa1111")
        let b = rocket("Bravo", board: "bbbb2222")
        store.edit(a.id, own: [.pyro]) { _ in }     // set, and all four are off
        store.edit(b.id) { $0.pyro1Enabled = true }
        store.setActive(b.id)
        let d = direct("aaaa1111")
        let ctx = live(d, try XCTUnwrap(flown(d)))
        XCTAssertEqual(ctx.profile?.id, a.id)
        XCTAssertFalse(ctx.isRelay)
        // Bravo's pyro channel is not Alpha's.
        XCTAssertEqual(PreflightChecklist.autoStatus(.pyroContinuity, in: ctx),
                       .notApplicable("No pyro channels enabled"))
    }

    /// Nobody has set Alpha's pyro channels, and no board brought any: the
    /// steps wait, whatever another rocket has, on either link.  The first
    /// edit of a channel sets them.
    func testThePyroStepsWaitForARocketWhosePyroSettingsAreNotSet() throws {
        let a = rocket("Alpha", board: "aaaa1111")
        register("aaaa1111", rid: 1)
        let steps = [PreflightItemKind.pyroContinuity]
            .map { preflight.addStep(PreflightItem.auto($0), to: list(a.id)) }
        func wait(on device: BLEDevice, _ why: String = PreflightChecklist.pyroNotKnown) {
            XCTAssertTrue(link(a.id) === device)
            for step in steps {
                XCTAssertEqual(row(step, of: a.id), .pending(why))
            }
            XCTAssertTrue(reading(a.id).seen.isEmpty)
        }
        let bs = baseStation()
        bs.parseTelemetryData(relayed(rid: 1, extra: #","ps":0"#))
        wait(on: bs)
        let d = direct("aaaa1111")
        d.receive(#"{"st":"READY","fs":16}"#)
        wait(on: d)
        // The out computer's copy says nothing of what the flight computer has.
        // Once that has said that it has none, only the person can set them.
        d.receive(report: "config_pyro", ["src": "oc", "fnv": nil])
        wait(on: d)
        d.receive(report: "config_pyro", ["fnv": false])
        wait(on: d, PreflightChecklist.pyroNotSet)
        store.edit(a.id) { $0.pyro1Enabled = true }
        store.edit(a.id) { $0.pyro1Enabled = false }
        for step in steps {
            XCTAssertEqual(row(step, of: a.id), .notApplicable("No pyro channels enabled"))
        }
    }

    /// The syncer follows one board.  Only that board's steps read its state:
    /// of another one, of whatever rocket, nobody knows yet what it holds, and
    /// its step waits with the name of the one that is synced.
    @MainActor
    func testTheSyncersStateIsReadOnlyForTheBoardItFollows() throws {
        let a = rocket("Alpha", board: "aaaa1111")
        _ = rocket("Bravo", board: "bbbb2222")
        let d = direct("aaaa1111")
        let other = direct("bbbb2222")
        XCTAssertTrue(fleet.directRocket === d)

        // The connect-time readback: the board holds what its rocket has.
        syncer.attach(device: d, store: store)
        report(d)
        XCTAssertEqual(store.activeRocket?.id, a.id)
        XCTAssertEqual(syncer.syncState, .synced)

        let here = live(d, try XCTUnwrap(flown(d)))
        XCTAssertEqual(here.syncState, .synced)
        XCTAssertEqual(PreflightChecklist.autoStatus(.settingsSynced, in: here), .satisfied)

        let there = live(other, try XCTUnwrap(flown(other)))
        XCTAssertEqual(there.profile?.name, "Bravo")
        XCTAssertEqual(there.syncState, .otherBoard("Board A"))
        XCTAssertEqual(PreflightChecklist.autoStatus(.settingsSynced, in: there),
                       .waiting(BoardText.notSynced(board: "Board A")))

        // Neither is read once the syncer is let go.
        syncer.detach()
        XCTAssertEqual(live(d, try XCTUnwrap(flown(d))).syncState, .reading)
        XCTAssertEqual(live(other, try XCTUnwrap(flown(other))).syncState, .reading)
    }

    /// The syncer gets to a board that was moved a moment after the phone has
    /// it in its next rocket.  What it says until then is of the last one, and
    /// ticks nothing on the next one's list.
    @MainActor
    func testASyncWithTheBoardsLastRocketTicksNothingOnItsNextOnes() {
        let alpha = rocket("Alpha", board: "aaaa1111")
        let bravo = store.addRocket(name: "Bravo")          // no settings yet: none are owed
        let sync = preflight.addStep(PreflightItem.auto(.settingsSynced), to: list(bravo.id))
        let d = direct("aaaa1111")
        syncer.attach(device: d, store: store)
        report(d)
        XCTAssertEqual(syncer.state(of: d, in: alpha.id), .synced)

        store.moveBoard("aaaa1111", to: bravo.id)
        XCTAssertEqual(syncer.syncState, .synced, "it says so of Alpha")
        XCTAssertNil(known.owedSettings(for: list(bravo.id), rockets: store))
        XCTAssertTrue(link(bravo.id) === d)
        XCTAssertEqual(row(sync, of: bravo.id), .pending(ActiveRocketSyncer.readingText))
        XCTAssertTrue(reading(bravo.id).seen.isEmpty)

        settleMainQueue()
        XCTAssertEqual(syncer.state(of: d, in: bravo.id), .synced)
        XCTAssertEqual(reading(bravo.id).seen, PreflightObservation(verified: [sync.id]))
    }

    /// Nor does what it says of the last one take a tick off there: that the
    /// board was yet to be sent something of Alpha's, or was in no rocket.
    @MainActor
    func testWhatTheSyncSaysOfTheBoardsLastRocketTakesNoTickOffItsNextOnes() {
        let rig = BoardRig(unitID: "aaaa1111")
        let alpha = rig.rocket("Alpha", own: [.pid], delivered: true)
        let bravo = rig.store.addRocket(name: "Bravo").id       // no settings yet: none are owed
        let theirs = ChecklistID(rocketId: bravo, unitID: "aaaa1111")
        let sync = preflight.addStep(PreflightItem.auto(.settingsSynced), to: theirs)
        let seen = Date(timeIntervalSinceReferenceDate: 790_000_000)
        preflight.record(PreflightObservation(verified: [sync.id]), for: theirs, at: seen)
        /// The board is in Bravo, and the syncer has not got to it.
        func standsWhileItIsRead(_ said: ActiveRocketSyncer.SyncState, line: UInt = #line) {
            XCTAssertEqual(rig.syncer.syncState, said, line: line)
            let now = PreflightReading.now(list: theirs, fleet: fleet, profileStore: rig.store,
                                           preflight: preflight, syncer: rig.syncer)
            XCTAssertTrue(now.ctx.isConnected, line: line)
            XCTAssertNil(now.ctx.owedSettings, line: line)
            XCTAssertEqual(PreflightChecklist.autoState(sync, in: now.ctx, config: preflight.config(for: theirs)),
                           .held(since: seen, note: ActiveRocketSyncer.readingText), line: line)
            XCTAssertTrue(now.seen.isEmpty, line: line)
        }
        rig.connectAndReport(answersWrites: false)
        fleet.devices.append(rig.device)
        rig.edit { $0.pidKp = 0.5 }
        XCTAssertEqual(rig.syncer.state(of: rig.device, in: alpha), .sending([.pid]))
        rig.store.moveBoard("aaaa1111", to: bravo)
        standsWhileItIsRead(.sending([.pid]))

        rig.store.unassignBoard("aaaa1111")
        settleMainQueue()
        rig.store.moveBoard("aaaa1111", to: bravo)
        standsWhileItIsRead(.needsRocket(nil))
        rig.disconnect()
    }

    /// The whole connect-time report of a board with factory settings, its
    /// flight computer running.
    @MainActor
    private func report(_ d: BLEDevice) {
        d.commandTap = { _, _ in }
        d.receive(BoardPower.on.rawValue)
        for type in ["config", "config_pyro", "imu_orient", "config_servo", "config_guid", "config_tilt",
                     "config_roll"] { d.receive(report: type) }
        d.receive(report: "config_identity", ["uid": d.unitID])
        settleMainQueue()
    }

    // MARK: - Settings a board is yet to be sent

    /// A run with "Board settings confirmed" and "Logging active" ticked, on
    /// a rocket with `boards` in it that have all its settings.
    private func ticked(_ name: String, boards: [String])
        -> (rocketId: UUID, sync: PreflightItem, log: PreflightItem) {
        let id = store.addRocket(name: name).id
        for unit in boards { store.moveBoard(unit, to: id) }
        let sync = preflight.addMasterItem(PreflightItem.auto(.settingsSynced))
        let log = preflight.addMasterItem(PreflightItem.auto(.loggingActive))
        for unit in boards {
            preflight.assign(sync.id, to: list(id, unit))
            preflight.assign(log.id, to: list(id, unit))
            preflight.record(PreflightObservation(verified: [sync.id, log.id]), for: list(id, unit))
        }
        return (id, sync, log)
    }

    /// What its own board is owed, and of that only what the board has: a Beetle
    /// is never sent fins or a camera.
    func testWhatAListsBoardIsYetToBeSentInWords() {
        let id = rocket("Alpha", board: "aaaa1111").id
        register("aaaa1111", rid: 1, name: "Alpha FC")
        func words(_ unit: String = "aaaa1111") -> String? { known.owedSettings(for: list(id, unit), rockets: store) }
        XCTAssertNil(words())
        store.edit(id) { $0.pyro1Enabled = true; $0.pidKp = 0.4 }
        XCTAssertEqual(words(), "Waiting to send: PID gains, Pyro.")

        // The next board put in the rocket is owed all of it.
        register("cccc3333", rid: 3, name: "Spare FC")
        store.moveBoard("cccc3333", to: id)
        store.delivered([.pyro], to: "aaaa1111")
        XCTAssertEqual(words(), "Waiting to send: PID gains.")
        XCTAssertEqual(words("cccc3333"), "Waiting to send: PID gains, Pyro.")
        for board in ["aaaa1111", "cccc3333"] {
            known.deviceDidReportFlightComputer(unitID: board, fcFirmware: "", fcBoard: "M3", ocBoard: nil)
        }
        XCTAssertNil(words())
        XCTAssertEqual(words("cccc3333"), "Waiting to send: Pyro.")
        store.delivered([.pyro], to: "cccc3333")
        XCTAssertNil(words("cccc3333"))

        // Out of the rocket, a board says nothing of it.
        store.edit(id) { $0.pyro1Enabled = false }
        XCTAssertEqual(words("cccc3333"), "Waiting to send: Pyro.")
        store.unassignBoard("cccc3333")
        XCTAssertNil(words("cccc3333"))
        XCTAssertEqual(words(), "Waiting to send: Pyro.")
    }

    /// A setting the rocket would refuse waits for the user, not for a board:
    /// it says why, and once for all of the rocket's boards. A board that is
    /// owed nothing else has no line of its own.
    func testWhatTheRocketWouldRefuseSaysWhyOnce() {
        let id = rocket("Alpha", board: "aaaa1111").id
        register("aaaa1111", rid: 1, name: "Alpha FC")
        let why = "Pyro settings not sent: channel 1's trigger is outside what the rocket accepts. Change it in the "
            + "rocket's settings."
        store.edit(id) { $0.pyro1Enabled = true; $0.pyro1TriggerValue = 200; $0.pidKp = 0.4 }
        XCTAssertEqual(known.owedSettings(for: list(id), rockets: store), "Waiting to send: PID gains. " + why)
        store.delivered([.pid], to: "aaaa1111")
        XCTAssertEqual(known.owedSettings(for: list(id), rockets: store), why)
        XCTAssertEqual(known.waitingToSend("aaaa1111", rockets: store), why)

        register("cccc3333", rid: 3, name: "Spare FC")
        store.moveBoard("cccc3333", to: id)
        XCTAssertEqual(known.boardsWaiting(in: id, rockets: store), ["Spare FC: waiting to send PID gains.", why])
        XCTAssertEqual(known.waitingToSend("cccc3333", rockets: store), "Waiting to send: PID gains. " + why)
        // The first board has it: the rocket read it there.
        store.delivered([.pyro], to: "aaaa1111")
        XCTAssertEqual(known.boardsWaiting(in: id, rockets: store), ["Spare FC: waiting to send PID gains.", why])
        XCTAssertNil(known.waitingToSend("aaaa1111", rockets: store))
        store.edit(id) { $0.pyro1TriggerValue = 2 }
        XCTAssertEqual(known.boardsWaiting(in: id, rockets: store),
                       ["Alpha FC: waiting to send Pyro.", "Spare FC: waiting to send PID gains, Pyro."])
    }

    /// A board is called by the end of its hardware ID while it has no name:
    /// while it has no record in My Devices, and with one that says neither a
    /// name nor what it is.
    func testABoardWithNoNameIsCalledByItsHardwareID() {
        let id = rocket("Alpha", board: "aaaa1111").id
        store.moveBoard("bbbb2222", to: id)
        store.edit(id) { $0.pyro1Enabled = true }
        known.deviceDidReportFlightComputer(unitID: "bbbb2222", fcFirmware: "", fcBoard: nil, ocBoard: nil)
        XCTAssertEqual(known.devices.map(\.unitID), ["bbbb2222"])
        XCTAssertEqual(known.devices.map(\.deviceType), [.unknown])
        XCTAssertEqual(known.boardsWaiting(in: id, rockets: store),
                       ["Board 1111: waiting to send Pyro.", "Board 2222: waiting to send Pyro."])
    }

    /// The rocket's settings are edited with nothing connected.  No board has
    /// the new value, so the tick goes at once, and that is all that is
    /// written: not a tick, not a liftoff, and no other record goes.
    func testAnEditWithNothingConnectedTakesTheSettingsTickOff() throws {
        let (id, sync, log) = ticked("Alpha", boards: ["aaaa1111"])
        let hand = preflight.addStep(PreflightItem(title: "igniter"), to: list(id))
        preflight.setChecked(hand.id, checked: true, for: list(id))
        let cont = preflight.addStep(PreflightItem.auto(.pyroContinuity), to: list(id))
        preflight.record(PreflightObservation(notApplicable: [cont.id: "No pyro channels enabled"]), for: list(id))
        XCTAssertNil(known.owedSettings(for: list(id), rockets: store))
        XCTAssertNil(reading(id).ctx.owedSettings)
        XCTAssertTrue(reading(id).seen.isEmpty)
        let before = try XCTUnwrap(preflight.config(for: list(id)))

        store.edit(id) { $0.pyro1Enabled = true }
        let now = reading(id)
        XCTAssertEqual(now.ctx.owedSettings, "Waiting to send: Pyro.")
        XCTAssertFalse(now.ctx.isConnected)
        XCTAssertNil(now.ctx.profile)
        XCTAssertNil(now.profile)
        XCTAssertNil(now.pause)
        XCTAssertEqual(now.seen, PreflightObservation(lapsed: [sync.id]))
        preflight.record(now.seen, for: list(id))
        XCTAssertTrue(reading(id).seen.isEmpty, "written once")

        let after = try XCTUnwrap(preflight.config(for: list(id)))
        XCTAssertEqual(after.lapsed, [sync.id.uuidString: before.verified[sync.id.uuidString]])
        XCTAssertEqual(after.verified, before.verified.filter { $0.key == log.id.uuidString })
        XCTAssertEqual(after.checked, before.checked)
        XCTAssertEqual(after.notApplicable, before.notApplicable)
        XCTAssertNil(after.launchedAt)
        guard case .lapsed(_, let reason)? = row(sync, of: id) else { return XCTFail("not lapsed") }
        XCTAssertEqual(reason, "Waiting to send: Pyro.")

        // The board gets it, and nothing is connected any more: nobody has
        // seen the step good since.
        store.delivered([.pyro], to: "aaaa1111")
        XCTAssertTrue(reading(id).seen.isEmpty)
        guard case .lapsed(_, let since)? = row(sync, of: id) else { return XCTFail("not lapsed") }
        XCTAssertEqual(since, PreflightChecklist.notGoodWhenLastSeen)
    }

    /// Through a base station that hears the board it is the same: the edit
    /// has not reached it.
    func testAnEditWithTheBoardOnABaseStationTakesTheSettingsTickOff() {
        let (id, sync, _) = ticked("Alpha", boards: ["aaaa1111"])
        register("aaaa1111", rid: 1)
        let bs = baseStation()
        bs.parseTelemetryData(relayed(rid: 1))
        XCTAssertTrue(link(id) === bs)
        XCTAssertTrue(reading(id).seen.isEmpty, "a base station can't check the step: the tick stands")

        store.edit(id) { $0.pidKp = 0.4 }
        XCTAssertEqual(reading(id).ctx.owedSettings, "Waiting to send: PID gains.")
        XCTAssertEqual(reading(id).seen, PreflightObservation(lapsed: [sync.id]))
    }

    /// A second board of the rocket is yet to be sent something, while the one
    /// connected is synced: that is the second one's list to say, and only what
    /// a board has counts.
    @MainActor
    func testASecondBoardThatIsYetToBeSentSomethingTakesItsOwnTickOff() {
        let (id, sync, _) = ticked("Alpha", boards: ["aaaa1111", "bbbb2222"])
        register("aaaa1111", rid: 1, name: "Main")
        register("bbbb2222", rid: 2, name: "Backup")
        let d = direct("aaaa1111")
        syncer.attach(device: d, store: store)
        report(d)
        d.receive(#"{"st":"READY","fs":80}"#)               // logging
        XCTAssertEqual(syncer.syncState, .synced)
        // What was read from the one board is what the other is sent.
        XCTAssertEqual(store.owed(to: "bbbb2222"), store.owned(by: id))
        store.delivered(Set(ConfigGroup.allCases), to: "bbbb2222")
        settleMainQueue()
        for unit in ["aaaa1111", "bbbb2222"] {
            XCTAssertNil(known.owedSettings(for: list(id, unit), rockets: store))
            XCTAssertTrue(reading(id, unit).seen.isEmpty)
        }
        XCTAssertEqual(PreflightChecklist.autoStatus(.settingsSynced, in: reading(id, "aaaa1111").ctx), .satisfied)

        store.owe([.pyro, .pid], to: "bbbb2222")
        settleMainQueue()
        XCTAssertEqual(syncer.syncState, .synced)
        XCTAssertNil(reading(id, "aaaa1111").ctx.owedSettings)
        XCTAssertTrue(reading(id, "aaaa1111").seen.isEmpty)
        XCTAssertEqual(reading(id, "bbbb2222").ctx.owedSettings, "Waiting to send: PID gains, Pyro.")
        XCTAssertEqual(reading(id, "bbbb2222").seen, PreflightObservation(lapsed: [sync.id]))

        // A Beetle has no fins: those it is never sent.
        known.deviceDidReportFlightComputer(unitID: "bbbb2222", fcFirmware: "", fcBoard: "M3", ocBoard: nil)
        XCTAssertEqual(known.owedSettings(for: list(id, "bbbb2222"), rockets: store), "Waiting to send: Pyro.")
    }

    /// Two rockets' boards on the desk, and Bravo's is the one being synced.
    /// Alpha's board is connected and nobody has read it: its tick stands
    /// through that, but not through a setting it is yet to be sent.
    @MainActor
    func testTheLinkedBoardWhileAnotherOneIsSynced() {
        let (id, sync, _) = ticked("Alpha", boards: ["aaaa1111"])
        _ = rocket("Bravo", board: "bbbb2222")
        let theirs = linked("bbbb2222"), mine = linked("aaaa1111")
        syncer.attach(device: theirs, store: store)
        report(theirs)
        XCTAssertEqual(syncer.syncState, .synced)
        XCTAssertTrue(link(id) === mine)
        XCTAssertEqual(PreflightChecklist.autoStatus(.settingsSynced, in: reading(id).ctx),
                       .waiting(BoardText.notSynced(board: "Board A")))
        XCTAssertTrue(reading(id).seen.isEmpty)

        store.edit(id) { $0.pyro1Enabled = true }
        XCTAssertEqual(PreflightChecklist.autoStatus(.settingsSynced, in: reading(id).ctx),
                       .pending("Waiting to send: Pyro."))
        XCTAssertEqual(reading(id).seen, PreflightObservation(lapsed: [sync.id]))
    }

    /// The list of a flight stands as it stood at liftoff, though the rocket
    /// is edited for the next one.
    func testAnEditAfterTheFlightLeavesTheFlownListAlone() {
        let (id, sync, _) = ticked("Alpha", boards: ["aaaa1111"])
        preflight.record(PreflightObservation(launched: true), for: list(id))
        store.edit(id) { $0.pyro1Enabled = true }
        XCTAssertEqual(reading(id).ctx.owedSettings, "Waiting to send: Pyro.")
        XCTAssertTrue(reading(id).seen.isEmpty)
        guard case .held(_, nil)? = row(sync, of: id) else { return XCTFail("it stood at liftoff") }

        // Reset: the next flight's list waits for the setting.
        preflight.resetRun(for: list(id))
        XCTAssertEqual(row(sync, of: id), .pending("Waiting to send: Pyro."))
        XCTAssertTrue(reading(id).seen.isEmpty)
    }

    /// The whole way over a direct link: the edit takes the tick off, and it
    /// is back once the flight computer has the setting.
    @MainActor
    func testTheTickComesBackOnceTheSettingIsSent() {
        let rig = BoardRig(unitID: "aaaa1111")
        let id = rig.rocket("Alpha", own: [.pid], delivered: true)
        let list = ChecklistID(rocketId: id, unitID: "aaaa1111")
        let sync = preflight.addStep(PreflightItem.auto(.settingsSynced), to: list)
        func now() -> PreflightReading {
            PreflightReading.now(list: list, fleet: fleet, profileStore: rig.store,
                                 preflight: preflight, syncer: rig.syncer)
        }
        rig.connectAndReport(answersWrites: false)
        fleet.devices.append(rig.device)
        XCTAssertEqual(now().seen, PreflightObservation(verified: [sync.id]))
        preflight.record(now().seen, for: list)

        rig.edit { $0.pidKp = 0.5 }
        XCTAssertEqual(rig.owed, [.pid])
        XCTAssertEqual(PreflightChecklist.autoStatus(.settingsSynced, in: now().ctx),
                       .pending("Sending the rocket's settings to this board: PID gains..."))
        XCTAssertEqual(now().seen, PreflightObservation(lapsed: [sync.id]))
        preflight.record(now().seen, for: list)
        XCTAssertTrue(now().seen.isEmpty)

        rig.answerAndTakeWrites()
        XCTAssertEqual(rig.owed, [])
        XCTAssertEqual(now().seen, PreflightObservation(verified: [sync.id]))
        rig.disconnect()
    }

    /// Through a base station the camera port is the followed board's, as My
    /// Devices last knew it.  A Beetle has none, so "Camera recording" stands
    /// aside for it.  The base station's own firmware names a base station
    /// board ("-v5"), which is no rocket's.
    func testThroughABaseStationTheCameraIsTheFollowedBoards() throws {
        XCTAssertEqual(AppEdition.current, .dev, "the camera rule below is the dev edition's")
        _ = rocket("Alpha", board: "aaaa1111")
        register("aaaa1111", rid: 1)
        let bs = baseStation()
        bs.firmwareVersion = "e1a4bee4-v5+20261210-1112"
        known.deviceDidReportIdentity(unitID: "base0001", name: "Base", deviceType: .baseStation,
                                      networkID: 7, rocketID: 0,
                                      firmware: "e1a4bee4-v5+20261210-1112", pusher: nil)
        bs.parseTelemetryData(relayed(rid: 1, fs: 0))
        let now = try XCTUnwrap(flown(bs))
        func board(_ fcBoard: String?) {
            known.deviceDidReportFlightComputer(unitID: "aaaa1111", fcFirmware: "",
                                                fcBoard: fcBoard, ocBoard: nil)
        }

        // Nothing known of the board: it reads as one that has everything.
        XCTAssertTrue(live(bs, now).cameraAvailable)

        // A Beetle (M3).
        board("M3")
        XCTAssertFalse(live(bs, now).cameraAvailable)
        XCTAssertEqual(PreflightChecklist.autoStatus(.cameraRecording, in: live(bs, now)),
                       .notApplicable("No camera on this board"))

        // A Mantis (V10): the step is back, and reads the frame.
        board("V10")
        XCTAssertTrue(live(bs, now).cameraAvailable)
        XCTAssertEqual(PreflightChecklist.autoStatus(.cameraRecording, in: live(bs, now)),
                       .pending("Not recording"))

        // A board from before provisioned revisions: its firmware names it.
        board(nil)
        known.deviceDidReportIdentity(unitID: "aaaa1111", name: "R", deviceType: .rocket,
                                      networkID: 7, rocketID: 1,
                                      firmware: "f204e64-m2+20261210-1230", pusher: nil)
        XCTAssertFalse(live(bs, now).cameraAvailable)
    }

    /// On its own link the board says what it is, and My Devices is not asked.
    func testOnItsOwnLinkTheBoardSaysWhetherItHasACamera() throws {
        XCTAssertEqual(AppEdition.current, .dev, "the camera rule below is the dev edition's")
        _ = rocket("Alpha", board: "aaaa1111")
        register("aaaa1111", rid: 1)
        func remembered(_ fcBoard: String) {
            known.deviceDidReportFlightComputer(unitID: "aaaa1111", fcFirmware: "",
                                                fcBoard: fcBoard, ocBoard: nil)
        }
        let d = direct("aaaa1111")
        let now = try XCTUnwrap(flown(d))

        remembered("M3")
        d.fcBoardRev = "V10"
        XCTAssertTrue(live(d, now).cameraAvailable)

        remembered("V10")
        d.fcBoardRev = "M3"
        XCTAssertFalse(live(d, now).cameraAvailable)
    }

    /// What the flight computer says of its flight stabilization is held against the
    /// rocket's once the rocket has that setting: before, what stands there is a
    /// default that nobody chose.  And not on a Beetle, which has no fins.
    func testTheBoardsFlightStabilizationIsHeldAgainstTheRocketsOnceItIsSet() {
        XCTAssertEqual(AppEdition.current, .dev, "the flight stabilization rule below is the dev edition's")
        let a = rocket("Alpha", board: "aaaa1111")
        let sync = preflight.addStep(PreflightItem.auto(.settingsSynced), to: list(a.id))
        let d = direct("aaaa1111")
        d.receive(report: "config")
        d.receive(report: "config_guid", ["gen": true])
        XCTAssertEqual(reading(a.id).ctx.flightStabilization, .notApplicable)
        XCTAssertEqual(row(sync, of: a.id), .pending(ActiveRocketSyncer.readingText))

        store.edit(a.id, own: [.flightStabilization]) { _ in }     // set, and it is off
        XCTAssertEqual(reading(a.id).ctx.flightStabilization, .rocketOn)
        XCTAssertEqual(row(sync, of: a.id),
                       .pending("Flight stabilization is ON on this board, OFF in the rocket's settings"))

        d.fcBoardRev = "M3"
        XCTAssertEqual(reading(a.id).ctx.flightStabilization, .notApplicable)
    }
}
