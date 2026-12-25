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

    /// My Devices knows `unit` as rocket number `rid` on network `nid`.
    private func register(_ unit: String, nid: UInt8 = 7, rid: UInt8, name: String = "R") {
        known.deviceDidReportIdentity(unitID: unit, name: name, deviceType: .rocket,
                                      networkID: nid, rocketID: rid, pusher: nil)
    }

    private func frame(_ body: String) -> Data { "{\(body)}".data(using: .utf8)! }

    /// A whole relayed frame from rocket number `rid`: logging, health word
    /// in.  `extra` is more keys, each led by its comma.
    private func relayed(rid: Int, state: String = "READY", fs: Int = 0x40,
                         name: String = "R", extra: String = "") -> Data {
        frame(#""rid":\#(rid),"run":"\#(name)","st":"\#(state)","fs":\#(fs),"h":1"# + extra)
    }

    private func flown(_ d: BLEDevice) -> FlownRocket? { store.flownRocket(by: d, in: fleet) }

    /// The sentence the dashboard's slot under `d` shows, every rocket
    /// having a checklist unless `has` says otherwise.
    private func cannotTell(_ d: BLEDevice, has: (UUID) -> Bool = { _ in true }) -> String? {
        fleet.checklistCannotTell(for: d, in: store, hasChecklist: has)
    }

    private func reading(_ rocketId: UUID) -> PreflightReading {
        PreflightReading.now(rocketId: rocketId, fleet: fleet, profileStore: store,
                             preflight: preflight, syncer: syncer)
    }

    /// What the steps see of `flown` through `d` now.
    private func live(_ d: BLEDevice, _ flown: FlownRocket,
                      active: UUID? = nil) -> PreflightAutoContext {
        PreflightAutoContext.live(device: d, flown: flown, fleet: fleet, syncer: syncer,
                                  activeProfileID: active)
    }

    /// Let queued main-queue work run: the syncer's readback trigger hops
    /// through `.receive(on: .main)` (ActiveRocketSyncerLifecycleTests).
    private func settleMainQueue(_ turns: Int = 5) {
        for _ in 0..<turns {
            let exp = expectation(description: "main-queue turn")
            DispatchQueue.main.async { exp.fulfill() }
            wait(for: [exp], timeout: 1)
        }
    }

    // MARK: - Which rocket a link speaks for

    func testABoardSpeaksForTheRocketItIsIn() {
        let a = rocket("Alpha", board: "aaaa1111")
        let d = direct("aaaa1111")
        XCTAssertEqual(flown(d)?.rocketId, a.id)
        XCTAssertEqual(flown(d)?.unitID, "aaaa1111")
        XCTAssertEqual(flown(d)?.settings?.id,
                       store.settings(rocketId: a.id, unitID: "aaaa1111")?.id)
    }

    /// Before the identity readback the link has no unit id, and a board
    /// that is in no rocket has no rocket: neither speaks for one, whatever
    /// the active rocket is.
    func testALinkWithNoRocketSpeaksForNone() {
        let a = rocket("Alpha", board: "aaaa1111")
        store.setActive(store.settings(rocketId: a.id, unitID: "aaaa1111")?.id)
        XCTAssertNil(flown(direct("")))
        XCTAssertNil(flown(direct("ffff0000")))
        // Taken out of its rocket, a board stops speaking for it.
        let d = direct("aaaa1111")
        XCTAssertEqual(flown(d)?.rocketId, a.id)
        store.removeBoard("aaaa1111", from: a.id)
        XCTAssertNil(flown(d))
    }

    /// The defect: the dashboard read every link as the ACTIVE rocket's.
    /// With Alpha active and Bravo's board connected, Bravo's telemetry
    /// ticked and un-ticked Alpha's list.
    func testAnotherRocketsBoardIsNotReadAsTheActiveRockets() {
        let a = rocket("Alpha", board: "aaaa1111")
        let b = rocket("Bravo", board: "bbbb2222")
        store.setActive(store.settings(rocketId: a.id, unitID: "aaaa1111")?.id)
        let log = preflight.addStep(PreflightItem.auto(.loggingActive), to: a.id)
        preflight.assign(log.id, to: b.id)

        let d = direct("bbbb2222")
        d.parseTelemetryData(frame(#""st":"READY","fs":64"#))      // logging
        XCTAssertEqual(flown(d)?.rocketId, b.id)

        // Alpha: nothing connected speaks for it.
        XCTAssertNil(fleet.link(flying: a.id, in: store))
        XCTAssertFalse(reading(a.id).ctx.isConnected)
        XCTAssertTrue(reading(a.id).seen.isEmpty)
        // Bravo: its own board does.
        XCTAssertTrue(fleet.link(flying: b.id, in: store) === d)
        XCTAssertTrue(reading(b.id).ctx.isConnected)
        XCTAssertFalse(reading(b.id).seen.verified.isEmpty)
    }

    func testABaseStationSpeaksForTheRocketItFollowsOnceHeard() {
        let a = rocket("Alpha", board: "aaaa1111")
        register("aaaa1111", rid: 1)
        let bs = baseStation()
        XCTAssertNil(flown(bs), "following nothing")

        // Re-seeded on reconnect, before the rocket is heard on this
        // connection: the last frame is empty, not this rocket's.
        bs.focusRocketID = 1
        XCTAssertNil(flown(bs))

        bs.parseTelemetryData(relayed(rid: 1))
        XCTAssertEqual(flown(bs)?.rocketId, a.id)
        XCTAssertEqual(flown(bs)?.unitID, "aaaa1111")

        // It moves on to a rocket My Devices does not know.
        bs.parseTelemetryData(relayed(rid: 2))
        bs.focusRocketID = 2
        XCTAssertNil(flown(bs))
    }

    /// Two boards in My Devices on one rocket number: the name the base
    /// station relays picks between them.  When it picks neither (neither
    /// has the name, or both do, as two boards set up with Skip, or none has
    /// been relayed yet) the base station names no rocket, and both
    /// checklists and the dashboard's line say why: nothing else on screen
    /// would.
    func testTwoBoardsOnOneRocketNumberAreToldApartByTheRelayedName() {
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
        XCTAssertNil(store.rocketNamed(by: bs, in: fleet))
        XCTAssertEqual(reading(atlas.id).pause, waiting)
        XCTAssertEqual(reading(zeus.id).pause, waiting)
        XCTAssertNil(reading(other.id).pause)
        XCTAssertEqual(cannotTell(bs), waiting)

        bs.parseTelemetryData(relayed(rid: 1, name: "Zeus FC"))
        XCTAssertEqual(flown(bs)?.rocketId, zeus.id)
        XCTAssertEqual(store.rocketNamed(by: bs, in: fleet)?.rocketId, zeus.id)
        XCTAssertTrue(fleet.link(flying: zeus.id, in: store) === bs)
        XCTAssertNil(reading(zeus.id).pause)
        // Atlas is simply not on the air: "Not connected" is the whole truth.
        XCTAssertNil(reading(atlas.id).pause)
        XCTAssertNil(cannotTell(bs))

        // A name neither board has.
        let why = PreflightChecklist.pausedTwoBoards(rocketID: 1)
        bs.parseTelemetryData(relayed(rid: 1, name: "TinkerRocket"))
        XCTAssertFalse(bs.focusedRocketIDShared)
        XCTAssertNil(flown(bs))
        XCTAssertNil(store.rocketNamed(by: bs, in: fleet))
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
        XCTAssertTrue(fleet.link(flying: zeus.id, in: store) === own)
        XCTAssertNil(reading(zeus.id).pause)
        XCTAssertEqual(reading(atlas.id).pause, why)

        // Neither board in a rocket: nobody's checklist is missing a line.
        store.removeBoard("aaaa1111", from: atlas.id)
        store.removeBoard("bbbb2222", from: zeus.id)
        XCTAssertNil(cannotTell(bs))
    }

    /// The usual way a person's own number gets flagged: two of their boards
    /// on it, both switched on.  The relayed name then alternates about once
    /// a second, so nothing here may go by it: the link names no rocket;
    /// both checklists hold the paused sentence and the dashboard's slot its
    /// own, whatever name is relayed.
    func testASharedRocketNumberTwoOfYourBoardsAreOnNamesNeitherWhateverTheRelayedName() {
        let atlas = rocket("Atlas", board: "aaaa1111")
        let zeus = rocket("Zeus", board: "bbbb2222")
        let other = rocket("Other", board: "cccc3333")
        register("aaaa1111", rid: 1, name: "Atlas FC")
        register("bbbb2222", rid: 1, name: "Zeus FC")
        let log = preflight.addStep(PreflightItem.auto(.loggingActive), to: atlas.id)
        preflight.assign(log.id, to: zeus.id)
        let bs = baseStation()
        let why = PreflightChecklist.pausedSharedNumber(rocketID: 1)
        for name in ["Atlas FC", "Zeus FC", "Atlas FC", "Zeus FC"] {
            bs.parseTelemetryData(relayed(rid: 1, name: name, extra: #","dup":1"#))
            XCTAssertTrue(bs.focusedRocketIDShared, name)
            XCTAssertNil(flown(bs), name)
            XCTAssertNil(store.rocketNamed(by: bs, in: fleet), name)
            XCTAssertEqual(reading(atlas.id).pause, why, name)
            XCTAssertEqual(reading(zeus.id).pause, why, name)
            XCTAssertNil(reading(other.id).pause, name)
            XCTAssertTrue(reading(atlas.id).seen.isEmpty, name)
            XCTAssertTrue(reading(zeus.id).seen.isEmpty, name)
            // The slot speaks of the missing line, not of auto steps: the
            // lists may have none, or be flown already.
            XCTAssertEqual(cannotTell(bs), PreflightChecklist.sharedNumberNoLine(rocketID: 1), name)
            XCTAssertNil(cannotTell(bs) { _ in false }, name)
        }
    }

    // MARK: - The board the base station names ("rui")

    /// A relayed frame from a base station that says which board it hears:
    /// `board` is its unit ID, "" for "cannot say right now".
    private func relayed(rid: Int, board: String, name: String = "R", extra: String = "") -> Data {
        relayed(rid: rid, name: name, extra: #","rui":"\#(board)""# + extra)
    }

    /// The case the name could never settle: two boards set up with Skip,
    /// both "TinkerRocket" on rocket number 1.  The unit ID the base station
    /// relays picks the board; "" takes that back (the board restarted, or
    /// the other was switched on in its place), and then the name is not
    /// asked, since it is still the last board's.
    func testTwoBoardsWithOneNameAreToldApartByTheRelayedBoardID() {
        let atlas = rocket("Atlas", board: "aaaa1111")
        let zeus = rocket("Zeus", board: "bbbb2222")
        let other = rocket("Other", board: "cccc3333")
        register("aaaa1111", rid: 1, name: "TinkerRocket")
        register("bbbb2222", rid: 1, name: "TinkerRocket")
        let log = preflight.addStep(PreflightItem.auto(.loggingActive), to: atlas.id)
        preflight.assign(log.id, to: zeus.id)
        let bs = baseStation()

        bs.parseTelemetryData(relayed(rid: 1, board: "bbbb2222", name: "TinkerRocket"))
        XCTAssertEqual(bs.remoteRockets.first?.relayedUnitID, "bbbb2222")
        XCTAssertEqual(flown(bs)?.rocketId, zeus.id)
        XCTAssertEqual(flown(bs)?.unitID, "bbbb2222")
        XCTAssertEqual(store.rocketNamed(by: bs, in: fleet)?.rocketId, zeus.id)
        XCTAssertTrue(fleet.link(flying: zeus.id, in: store) === bs)
        XCTAssertEqual(reading(zeus.id).seen, PreflightObservation(verified: [log.id]))
        XCTAssertTrue(reading(atlas.id).seen.isEmpty, "Atlas is not the board on the air")
        XCTAssertNil(reading(zeus.id).pause)
        XCTAssertNil(reading(atlas.id).pause)
        XCTAssertNil(cannotTell(bs))

        // The other board switched on in its place, and its beacon heard.
        bs.parseTelemetryData(relayed(rid: 1, board: "aaaa1111", name: "TinkerRocket"))
        XCTAssertEqual(flown(bs)?.rocketId, atlas.id)
        XCTAssertTrue(fleet.link(flying: atlas.id, in: store) === bs)
        XCTAssertNil(fleet.link(flying: zeus.id, in: store))

        // Between the swap and that beacon the base station says "": neither.
        let waiting = PreflightChecklist.nameNotHeard(rocketID: 1)
        bs.parseTelemetryData(relayed(rid: 1, board: "", name: "TinkerRocket"))
        XCTAssertEqual(bs.remoteRockets.first?.relayedUnitID, "")
        XCTAssertNil(flown(bs))
        XCTAssertNil(store.rocketNamed(by: bs, in: fleet))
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

        // A frame with no "rui" at all (an older rocket's beacon): the name.
        bs.parseTelemetryData(relayed(rid: 1, name: "Zeus FC"))
        XCTAssertNil(bs.remoteRockets.first?.relayedUnitID)
        XCTAssertEqual(flown(bs)?.rocketId, zeus.id)
        XCTAssertNil(cannotTell(bs))
    }

    /// With one board on the number "" changes nothing: the number is enough,
    /// as it was.  An ID is what can say the board on the air is not it.
    func testOneBoardOnTheNumberIsReadWhileTheBaseStationCannotSayWhichBoard() {
        let a = rocket("Alpha", board: "aaaa1111")
        register("aaaa1111", rid: 1)
        let bs = baseStation()
        bs.parseTelemetryData(relayed(rid: 1, board: ""))
        XCTAssertEqual(flown(bs)?.rocketId, a.id)
        XCTAssertNil(reading(a.id).pause)
        XCTAssertNil(cannotTell(bs))
    }

    /// Another flyer's rocket on the same network and rocket number, or a
    /// board this phone has never connected to: the base station names a
    /// board My Devices does not have.  It was read as this phone's board on
    /// that number; now it is nobody's, and the checklist and the dashboard
    /// say so, since nothing else on the screen would.
    func testABoardMyDevicesDoesNotHaveIsNotReadAsTheBoardOnItsNumber() {
        let a = rocket("Alpha", board: "aaaa1111")
        let other = rocket("Other", board: "cccc3333")
        register("aaaa1111", rid: 1)
        let log = preflight.addStep(PreflightItem.auto(.loggingActive), to: a.id)
        let bs = baseStation()
        let why = PreflightChecklist.boardNotInMyDevices(rocketID: 1)

        bs.parseTelemetryData(relayed(rid: 1, board: "ffff9999"))
        XCTAssertNil(flown(bs))
        XCTAssertNil(store.rocketNamed(by: bs, in: fleet))
        XCTAssertNil(fleet.link(flying: a.id, in: store))
        XCTAssertTrue(reading(a.id).seen.isEmpty, "the stranger's logging is not Alpha's")
        XCTAssertEqual(reading(a.id).pause, why)
        XCTAssertNil(reading(other.id).pause)
        XCTAssertEqual(cannotTell(bs), why)
        // Only where a checklist line is missing.
        XCTAssertNil(cannotTell(bs) { _ in false })
        XCTAssertNil(cannotTell(bs) { $0 == other.id })

        // Alpha's own board on that number: read.
        bs.parseTelemetryData(relayed(rid: 1, board: "aaaa1111"))
        XCTAssertEqual(flown(bs)?.rocketId, a.id)
        XCTAssertEqual(reading(a.id).seen, PreflightObservation(verified: [log.id]))
        XCTAssertNil(reading(a.id).pause)
        XCTAssertNil(cannotTell(bs))

        // A stranger on a number none of this phone's boards is on: nobody's
        // checklist is missing a line, so nothing is said.
        bs.parseTelemetryData(relayed(rid: 2, board: "ffff9999"))
        bs.focusRocketID = 2
        XCTAssertNil(flown(bs))
        XCTAssertNil(reading(a.id).pause)
        XCTAssertNil(cannotTell(bs))
    }

    /// A board given a new rocket number from another phone: My Devices here
    /// still has the old one.  The relayed ID finds it; the number alone
    /// (a base station from before the ID) does not.
    func testABoardRenumberedElsewhereIsFoundByTheRelayedBoardID() {
        let a = rocket("Alpha", board: "aaaa1111")
        register("aaaa1111", rid: 1)
        let bs = baseStation()

        bs.parseTelemetryData(relayed(rid: 4))
        bs.focusRocketID = 4
        XCTAssertNil(flown(bs))

        bs.parseTelemetryData(relayed(rid: 4, board: "aaaa1111"))
        XCTAssertEqual(flown(bs)?.rocketId, a.id)
        XCTAssertEqual(flown(bs)?.unitID, "aaaa1111")
        XCTAssertTrue(fleet.link(flying: a.id, in: store) === bs)
        XCTAssertNil(cannotTell(bs))
    }

    /// The relayed ID does not undo the shared-number flag: while two
    /// rockets seem to be on the number a frame may be either's, whichever
    /// board the last beacon named.
    func testASharedRocketNumberNamesNeitherWhateverTheRelayedBoardID() {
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

    /// One of this phone's boards and somebody else's on one number: the
    /// relayed ID alternates between them with their beacons.  The
    /// dashboard's line still names the rocket of the one board on the
    /// number, steadily, so its checklist opens and says why it is paused;
    /// nothing is read through it.
    func testASharedRocketNumberWithOneBoardOnItKeepsItsLineWhateverTheRelayedBoardID() {
        let a = rocket("Alpha", board: "aaaa1111")
        register("aaaa1111", rid: 1)
        let bs = baseStation()
        for board in ["aaaa1111", "ffff9999", "", "aaaa1111", "ffff9999"] {
            bs.parseTelemetryData(relayed(rid: 1, board: board, extra: #","dup":1"#))
            XCTAssertNil(flown(bs), board)
            XCTAssertNil(fleet.link(flying: a.id, in: store), board)
            XCTAssertEqual(store.rocketNamed(by: bs, in: fleet)?.rocketId, a.id, board)
            XCTAssertEqual(reading(a.id).pause, PreflightChecklist.pausedSharedNumber(rocketID: 1), board)
            XCTAssertNil(cannotTell(bs), board)
        }
    }

    /// A relayed rocket's board that is in no rocket speaks for none.
    func testARelayedBoardInNoRocketSpeaksForNone() {
        let a = rocket("Alpha", board: "aaaa1111")
        register("aaaa1111", rid: 1)
        store.removeBoard("aaaa1111", from: a.id)
        let bs = baseStation()
        bs.parseTelemetryData(relayed(rid: 1))
        XCTAssertNil(flown(bs))
    }

    /// The Virtual Rocket's network and rocket numbers can match a real
    /// board's, and its flights carry no "simulated" flag.
    func testTheVirtualRocketSpeaksForNone() {
        let a = rocket("Alpha", board: "aaaa1111")
        func ask(virtual: Bool) -> FlownRocket? {
            register("aaaa1111", rid: 1)
            return store.flownRocket(unitID: "virtual1", isBaseStation: true, networkID: 7,
                                     focusRocketID: 1, focusHeard: true, focusName: "R",
                                     focusShared: false,
                                     knownDevices: known, isVirtual: virtual)
        }
        XCTAssertEqual(ask(virtual: false)?.rocketId, a.id)
        XCTAssertNil(ask(virtual: true))
    }

    /// Two rockets in range set to one rocket number reach the base station
    /// as one rocket: a frame may be either's, or a blend.  It then speaks
    /// for no rocket.  A board on its own link is nobody else's, whatever
    /// the flag.
    func testABaseStationFollowingASharedRocketNumberSpeaksForNone() {
        let a = rocket("Alpha", board: "aaaa1111")
        register("aaaa1111", rid: 1)
        func ask(base: Bool, shared: Bool) -> FlownRocket? {
            store.flownRocket(unitID: base ? "base0001" : "aaaa1111", isBaseStation: base,
                              networkID: 7, focusRocketID: base ? 1 : nil,
                              focusHeard: base, focusName: base ? "R" : nil,
                              focusShared: shared,
                              knownDevices: known, isVirtual: false)
        }
        XCTAssertEqual(ask(base: true, shared: false)?.rocketId, a.id)
        XCTAssertNil(ask(base: true, shared: true))
        XCTAssertEqual(ask(base: false, shared: false)?.rocketId, a.id)
        XCTAssertEqual(ask(base: false, shared: true)?.rocketId, a.id)
    }

    /// The same through the link itself.  The base station says "dup" on the
    /// followed rocket's frames while it suspects two rockets, and leaves the
    /// key out once it clears.  While it is there nothing is read or recorded
    /// for the rocket: a tick stays on, and none is added.
    func testABaseStationThatHearsTwoRocketsAsOneRecordsNothing() {
        let a = rocket("Alpha", board: "aaaa1111")
        register("aaaa1111", rid: 1)
        let log = preflight.addStep(PreflightItem.auto(.loggingActive), to: a.id)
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
        XCTAssertNil(fleet.link(flying: a.id, in: store))
        XCTAssertFalse(reading(a.id).ctx.isConnected)
        XCTAssertTrue(reading(a.id).seen.isEmpty)
        XCTAssertEqual(reading(a.id).pause, PreflightChecklist.pausedSharedNumber(rocketID: 1))
        // The link still names its rocket, so the dashboard keeps the line
        // and its checklist opens; one board on the number is no "can't tell".
        XCTAssertEqual(store.rocketNamed(by: bs, in: fleet)?.rocketId, a.id)
        XCTAssertNil(cannotTell(bs))

        // Shared, and not logging: a tick the run holds is not taken off.
        preflight.record(PreflightObservation(verified: [log.id]), for: a.id)
        bs.parseTelemetryData(relayed(rid: 1, fs: 0, extra: #","dup":1"#))
        XCTAssertTrue(reading(a.id).seen.isEmpty)

        // The flag clears: the same frame is the rocket's word again.
        bs.parseTelemetryData(relayed(rid: 1, fs: 0))
        XCTAssertEqual(flown(bs)?.rocketId, a.id)
        XCTAssertEqual(reading(a.id).seen, PreflightObservation(lapsed: [log.id]))
    }

    /// The fleet knows its virtual base station from a real one, and with a
    /// real board registered on the virtual rocket's own numbers (network 7,
    /// rocket 1) the virtual link still speaks for no rocket.  Async and on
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
        XCTAssertNil(store.rocketNamed(by: virtual, in: fleet))
        XCTAssertNil(cannotTell(virtual))
        register("bbbb2222", rid: 2, name: "TinkerRocket")
        // The real board on those numbers is unaffected.
        XCTAssertTrue(fleet.link(flying: a.id, in: store) === fleet.devices.first { $0.unitID == "aaaa1111" })
    }

    // MARK: - The one link per rocket

    func testARocketsOwnBoardIsReadBeforeABaseStation() {
        let a = rocket("Alpha", board: "aaaa1111")
        register("aaaa1111", rid: 1)
        let bs = baseStation()
        bs.parseTelemetryData(relayed(rid: 1))
        XCTAssertTrue(fleet.link(flying: a.id, in: store) === bs)

        let d = direct("aaaa1111")
        XCTAssertTrue(fleet.link(flying: a.id, in: store) === d)
        // A link that has dropped speaks for nothing.
        d.isConnected = false
        XCTAssertTrue(fleet.link(flying: a.id, in: store) === bs)
    }

    // MARK: - What the steps may read

    /// Right after the base station is told to follow another rocket its
    /// last frame is still the old one's.
    func testABaseStationsFrameIsReadOnlyWhenItNamesTheFollowedRocket() throws {
        _ = rocket("Alpha", board: "aaaa1111")
        let b = rocket("Bravo", board: "bbbb2222")
        register("aaaa1111", rid: 1, name: "A")
        register("bbbb2222", rid: 2, name: "B")
        let bs = baseStation()
        bs.parseTelemetryData(relayed(rid: 1, state: "INFLIGHT"))
        bs.parseTelemetryData(relayed(rid: 2))
        bs.focusRocketID = 2                        // the mirror still holds rocket 1
        XCTAssertEqual(bs.telemetry.source_rocket_id, 1)

        let now = try XCTUnwrap(flown(bs))
        XCTAssertEqual(now.rocketId, b.id)
        let ctx = PreflightAutoContext.live(device: bs, flown: now, fleet: fleet,
                                            syncer: syncer, activeProfileID: nil)
        XCTAssertFalse(ctx.hasTelemetry)
        XCTAssertFalse(PreflightChecklist.showsFlight(ctx),
                       "rocket 1's flight is not rocket 2's liftoff")

        bs.parseTelemetryData(relayed(rid: 2))
        let after = PreflightAutoContext.live(device: bs, flown: now, fleet: fleet,
                                              syncer: syncer, activeProfileID: nil)
        XCTAssertTrue(after.hasTelemetry)
        XCTAssertTrue(after.isRelay)
    }

    /// Connected is not the same as talking: a direct link that has gone
    /// quiet (a file download holds telemetry back) still holds a last
    /// frame marked live.
    func testAQuietDirectLinksLastFrameIsNotLive() throws {
        _ = rocket("Alpha", board: "aaaa1111")
        let d = direct("aaaa1111")
        d.parseTelemetryData(frame(#""st":"READY","fs":64"#))
        let now = try XCTUnwrap(flown(d))
        func ctx() -> PreflightAutoContext {
            PreflightAutoContext.live(device: d, flown: now, fleet: fleet,
                                      syncer: syncer, activeProfileID: nil)
        }
        XCTAssertEqual(ctx().telemetry.data_status, .live)
        XCTAssertEqual(PreflightChecklist.autoStatus(.loggingActive, in: ctx()), .satisfied)

        d.nowProvider = { Date().addingTimeInterval(10) }
        XCTAssertEqual(ctx().telemetry.data_status, .stale)
        XCTAssertEqual(PreflightChecklist.autoStatus(.loggingActive, in: ctx()),
                       .waiting("Waiting for telemetry"))
    }

    /// A base station goes on marking its last frame live after the rocket
    /// has gone silent (#390).  The steps read the link's own count of how
    /// long ago the followed rocket was heard, not the frame's word.
    func testABaseStationsLastFrameIsNotLiveOnceTheRocketIsSilent() throws {
        _ = rocket("Alpha", board: "aaaa1111")
        register("aaaa1111", rid: 1)
        let bs = baseStation()
        bs.parseTelemetryData(relayed(rid: 1))
        let now = try XCTUnwrap(flown(bs))
        XCTAssertEqual(live(bs, now).telemetry.data_status, .live)
        XCTAssertEqual(PreflightChecklist.autoStatus(.loggingActive, in: live(bs, now)), .satisfied)

        // Heard within the threshold: still live.
        bs.refreshFocusedRelayFreshness(now: Date().addingTimeInterval(1))
        XCTAssertEqual(live(bs, now).telemetry.data_status, .live)

        // Ten seconds of silence, and the frame itself still says live.
        bs.refreshFocusedRelayFreshness(now: Date().addingTimeInterval(10))
        XCTAssertEqual(bs.telemetry.data_status, .live)
        XCTAssertGreaterThan(try XCTUnwrap(bs.focusedRelayAgeMs), BLEDevice.relayStaleThresholdMs)
        XCTAssertEqual(live(bs, now).telemetry.data_status, .stale)
        XCTAssertEqual(PreflightChecklist.autoStatus(.loggingActive, in: live(bs, now)),
                       .waiting("Waiting for telemetry"))
    }

    /// A base station on firmware from before "tr":2 (2026-12-17) marks every
    /// relayed frame of a rocket with a fix "tr":1, with all the vital keys
    /// in it.  Through it the list ticks, a tick comes off when the rocket
    /// says so, and INFLIGHT is a liftoff.
    func testAnOlderBaseStationsFramesTickAndUntickTheList() {
        let a = rocket("Alpha", board: "aaaa1111")
        register("aaaa1111", rid: 1)
        let steps = [PreflightItemKind.connected, .loraRegion, .gnssFix, .loggingActive]
            .map { preflight.addStep(PreflightItem.auto($0), to: a.id) }
        let log = steps[3]
        let bs = baseStation()
        let fix = #","nsat":11,"lat":38.5,"lon":-77.5,"tr":1"#

        bs.parseTelemetryData(relayed(rid: 1, extra: fix))
        XCTAssertTrue(bs.telemetry.tier1_trimmed)
        XCTAssertEqual(reading(a.id).seen, PreflightObservation(verified: steps.map(\.id)))
        preflight.record(reading(a.id).seen, for: a.id)

        // A frame that lost its flags and its fix says nothing against them.
        bs.parseTelemetryData(frame(#""rid":1,"run":"R","st":"READY","h":1,"tr":1"#))
        XCTAssertTrue(reading(a.id).seen.isEmpty)

        // Logging stops, said with the flags key: the tick comes off.
        bs.parseTelemetryData(relayed(rid: 1, fs: 0, extra: fix))
        XCTAssertEqual(reading(a.id).seen, PreflightObservation(lapsed: [log.id]))
        preflight.record(reading(a.id).seen, for: a.id)

        bs.parseTelemetryData(relayed(rid: 1, state: "INFLIGHT", fs: 0x41, extra: fix))
        XCTAssertTrue(PreflightChecklist.showsFlight(reading(a.id).ctx))
        XCTAssertEqual(reading(a.id).seen, PreflightObservation(launched: true))
    }

    /// Heard through a base station alone, "Rocket settings confirmed" is
    /// recorded as a step that link cannot check, and counts.  Then the
    /// rocket's own board connects: it is the link read, its settings are
    /// not read yet, and the record goes so the step is back on the list.
    func testTheRocketsOwnBoardPutsSettingsBackOnTheListAfterABaseStation() {
        let a = rocket("Alpha", board: "aaaa1111")
        register("aaaa1111", rid: 1)
        let sync = preflight.addStep(PreflightItem.auto(.settingsSynced), to: a.id)
        func row() -> PreflightAutoState? {
            PreflightChecklist.autoState(sync, in: reading(a.id).ctx,
                                         config: preflight.config(for: a.id))
        }
        let cannot = PreflightChecklist.needsDirectLink

        let bs = baseStation()
        bs.parseTelemetryData(relayed(rid: 1))
        XCTAssertEqual(reading(a.id).seen, PreflightObservation(notApplicable: [sync.id: cannot]))
        preflight.record(reading(a.id).seen, for: a.id)
        XCTAssertTrue(reading(a.id).seen.isEmpty)
        XCTAssertEqual(row(), .notApplicable(cannot))

        let d = direct("aaaa1111")
        XCTAssertTrue(fleet.link(flying: a.id, in: store) === d)
        XCTAssertEqual(row(), .pending("Rocket settings not read yet"))
        XCTAssertEqual(reading(a.id).seen, PreflightObservation(applicable: [sync.id]))
        preflight.record(reading(a.id).seen, for: a.id)
        XCTAssertEqual(preflight.config(for: a.id)?.notApplicable, [:])
        XCTAssertTrue(reading(a.id).seen.isEmpty)
    }

    /// A board's settings are its own rocket's, whichever settings are the
    /// active ones.
    func testTheStepsReadTheLinksOwnSettings() throws {
        let a = rocket("Alpha", board: "aaaa1111")
        let b = rocket("Bravo", board: "bbbb2222")
        let mine = try XCTUnwrap(store.settings(rocketId: a.id, unitID: "aaaa1111"))
        let theirs = try XCTUnwrap(store.settings(rocketId: b.id, unitID: "bbbb2222"))
        store.update(theirs.id) { $0.pyro1Enabled = true }
        store.setActive(theirs.id)
        let d = direct("aaaa1111")
        let ctx = live(d, try XCTUnwrap(flown(d)), active: theirs.id)
        XCTAssertEqual(ctx.profile?.id, mine.id)
        XCTAssertFalse(ctx.isRelay)
        // Bravo's pyro channel is not Alpha's.
        XCTAssertEqual(PreflightChecklist.autoStatus(.pyroArmed, in: ctx),
                       .notApplicable("No pyro channels enabled"))
    }

    /// The syncer follows one board, the first directly connected rocket,
    /// with the active settings.  Only that board's steps read its state: for
    /// another board, or for other active settings, it is not theirs.
    func testTheSyncersStateIsReadOnlyForTheBoardItFollows() throws {
        let a = rocket("Alpha", board: "aaaa1111")
        let b = rocket("Bravo", board: "bbbb2222")
        let d = direct("aaaa1111")
        let other = direct("bbbb2222")
        XCTAssertTrue(fleet.directRocket === d)

        // The connect-time readback: the syncer binds the board's settings in
        // its rocket and makes them the active ones.
        syncer.attach(device: d, store: store)
        d.rocketConfig = RocketConfig()
        settleMainQueue()
        let mine = try XCTUnwrap(store.settings(rocketId: a.id, unitID: "aaaa1111"))
        let theirs = try XCTUnwrap(store.settings(rocketId: b.id, unitID: "bbbb2222"))
        XCTAssertEqual(store.activeProfile?.id, mine.id)
        XCTAssertEqual(syncer.syncState, .synced)

        // The board it follows, with the active settings: the syncer's state.
        let here = live(d, try XCTUnwrap(flown(d)), active: mine.id)
        XCTAssertEqual(here.syncState, .synced)
        XCTAssertEqual(PreflightChecklist.autoStatus(.settingsSynced, in: here), .satisfied)

        // Another board, though its own settings were the active ones.
        let there = live(other, try XCTUnwrap(flown(other)), active: theirs.id)
        XCTAssertEqual(there.profile?.id, theirs.id)
        XCTAssertEqual(there.syncState, .idle)
        XCTAssertEqual(PreflightChecklist.autoStatus(.settingsSynced, in: there),
                       .waiting("Rocket settings not read yet"))

        // The same board while other settings are the active ones, or none.
        XCTAssertEqual(live(d, try XCTUnwrap(flown(d)), active: theirs.id).syncState, .idle)
        XCTAssertEqual(live(d, try XCTUnwrap(flown(d)), active: nil).syncState, .idle)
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
}
