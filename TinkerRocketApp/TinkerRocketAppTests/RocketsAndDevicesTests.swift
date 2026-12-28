import XCTest
@testable import TinkerRocketApp

/// Rockets and devices (docs/plans/rockets-and-devices.md): the store's
/// rockets and their one set of settings, which rocket a board is in, the
/// migration from the records before rockets, config groups and the connect
/// flow. Android twin: RocketsAndDevicesTest.kt.
@MainActor
final class RocketsAndDevicesTests: XCTestCase {

    private var tempDir: URL!
    private var defaults: UserDefaults!
    private var suiteName: String!

    override func setUp() async throws {
        tempDir = FileManager.default.temporaryDirectory
            .appendingPathComponent(UUID().uuidString, isDirectory: true)
        suiteName = "rockets-tests-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suiteName)
    }

    override func tearDown() async throws {
        try? FileManager.default.removeItem(at: tempDir)
        defaults.removePersistentDomain(forName: suiteName)
    }

    private func makeStore() -> RocketProfileStore {
        RocketProfileStore(directory: tempDir, defaults: defaults)
    }

    /// A profile file written by a build from before rockets.
    private func writeLegacyProfile(_ p: RocketProfile, board: String? = nil) throws {
        try FileManager.default.createDirectory(at: tempDir, withIntermediateDirectories: true)
        var json = try json(p)
        json["ownedGroups"] = nil
        json["lastUsedUnitID"] = board
        try JSONSerialization.data(withJSONObject: json)
            .write(to: tempDir.appendingPathComponent("\(p.id.uuidString).json"))
    }

    // MARK: - Migration

    func testABoundProfileBecomesARocketWithThatBoard() throws {
        var p = RocketProfile.makeDefault(name: "Atlas")
        p.pidKp = 0.42
        p.drogueRateFps = 75
        try writeLegacyProfile(p, board: "BOARD1")

        let store = makeStore()
        let rocket = try XCTUnwrap(store.rocket(p.id), "the rocket keeps the profile's id")
        XCTAssertEqual(rocket.name, "Atlas")
        XCTAssertEqual(rocket.drogueRateFps, 75)
        XCTAssertEqual(store.rocketOfBoard("BOARD1"), p.id)
        let s = try XCTUnwrap(store.settings(of: p.id))
        XCTAssertEqual(s.pidKp, 0.42)
        XCTAssertEqual(s.drogueRateFps, 75)
        XCTAssertEqual(s.owned, [.pid], "what somebody set")
        XCTAssertEqual(store.owed(to: "BOARD1"), [], "a bound profile was read from its board")
    }

    /// (They were kept as the rocket's starting settings, for its first board.)
    func testAnUnboundProfileBecomesTheRocketsSettings() throws {
        var p = RocketProfile.makeDefault(name: "Spare airframe")
        p.pyro1Enabled = true
        try writeLegacyProfile(p)

        let store = makeStore()
        XCTAssertNotNil(store.rocket(p.id))
        XCTAssertTrue(store.boards(in: p.id).isEmpty)
        let s = try XCTUnwrap(store.settings(of: p.id))
        XCTAssertTrue(s.pyro1Enabled)
        XCTAssertEqual(s.owned, [.pyro])
    }

    /// Both keep their settings, but a board is in one rocket at a time: the
    /// newest profile's. (It used to stay a board of both.)
    func testOfTwoClaimantsTheNewestHasTheBoard() throws {
        var older = RocketProfile.makeDefault(name: "Older")
        older.pidKp = 0.3
        older.updatedAt = Date(timeIntervalSince1970: 1_000)
        var newer = RocketProfile.makeDefault(name: "Newer")
        newer.pidKp = 0.4
        newer.updatedAt = Date(timeIntervalSince1970: 2_000)
        try writeLegacyProfile(older, board: "BOARD1")
        try writeLegacyProfile(newer, board: "BOARD1")

        let store = makeStore()
        XCTAssertEqual(store.rocketOfBoard("BOARD1"), newer.id)
        XCTAssertEqual(store.boards(in: older.id), [])
        XCTAssertEqual(store.profile(boundToUnitID: "BOARD1")?.pidKp, 0.4)
        XCTAssertEqual(store.settings(of: older.id)?.pidKp, 0.3)
        XCTAssertEqual(store.owned(by: older.id), [.pid])
    }

    func testMigrationRunsOnce() throws {
        try writeLegacyProfile(.makeDefault(name: "Atlas"), board: "BOARD1")
        _ = makeStore()
        let again = makeStore()
        XCTAssertEqual(again.rockets.count, 1)
        XCTAssertEqual(again.profiles.count, 1)
    }

    // MARK: - Boards in rockets

    /// A rocket nobody set anything in has nothing to send: the board is read.
    /// (The board got a set of defaults of its own, marked as never read.)
    func testABoardPutInANewRocketIsOwedNothing() throws {
        let store = makeStore()
        let r = store.addRocket(name: "Atlas")
        store.moveBoard("BOARD1", to: r.id)
        XCTAssertEqual(store.rocketOfBoard("BOARD1"), r.id)
        XCTAssertEqual(store.owed(to: "BOARD1"), [])
        XCTAssertEqual(store.profile(boundToUnitID: "BOARD1")?.id, r.id)
        XCTAssertEqual(store.owned(by: r.id), [])
    }

    /// (A rocket's starting settings went to the first board only; a second
    /// one started from the defaults.)
    func testEveryBoardPutInARocketIsOwedItsSettings() throws {
        let store = makeStore()
        let rid = store.addRocket(name: "Atlas").id
        store.edit(rid) { $0.pidKp = 0.77 }

        for board in ["BOARD1", "BOARD2"] {
            store.moveBoard(board, to: rid)
            XCTAssertEqual(store.profile(boundToUnitID: board)?.pidKp, 0.77)
            XCTAssertEqual(store.owed(to: board), [.pid], "what the rocket owns; the board is read for the rest")
            XCTAssertNil(store.calibrations(of: board).mag, "a calibration is the board's it was taken on")
        }
        XCTAssertEqual(store.boards(in: rid), ["BOARD1", "BOARD2"])
    }

    func testMovingABoardOwesItTheNewRocketsSettings() throws {
        let store = makeStore()
        let a = store.addRocket(name: "A")
        let b = store.addRocket(name: "B")
        store.edit(b.id) { $0.pidKd = 0.9; $0.pyro1Enabled = true }
        store.moveBoard("BOARD1", to: a.id)
        XCTAssertEqual(store.rocketOfBoard("BOARD1"), a.id)
        XCTAssertEqual(store.owed(to: "BOARD1"), [], "read from the board, nothing owed")

        store.moveBoard("BOARD1", to: b.id)
        XCTAssertEqual(store.rocketOfBoard("BOARD1"), b.id)
        XCTAssertEqual(store.owed(to: "BOARD1"), [.pid, .pyro])
        XCTAssertEqual(store.profile(boundToUnitID: "BOARD1")?.id, b.id)
    }

    func testRemovingABoardClearsItsRocket() throws {
        let store = makeStore()
        let a = store.addRocket(name: "A")
        store.moveBoard("BOARD1", to: a.id)
        store.unassignBoard("BOARD1")
        XCTAssertNil(store.profile(boundToUnitID: "BOARD1"))
        XCTAssertNil(store.rocketOfBoard("BOARD1"))
    }

    func testDeletingARocketDeletesItsSettingsAndFreesItsBoards() throws {
        let store = makeStore()
        let a = store.addRocket(name: "A")
        let b = store.addRocket(name: "B")
        store.moveBoard("BOARD1", to: a.id)
        store.moveBoard("BOARD2", to: b.id)
        store.setActive(a.id)

        store.deleteRocket(a.id)
        XCTAssertNil(store.rocket(a.id))
        XCTAssertNil(store.settings(of: a.id))
        XCTAssertNil(store.rocketOfBoard("BOARD1"), "asked again at its next connection")
        XCTAssertNotNil(store.settings(of: b.id), "B keeps its settings")
        XCTAssertEqual(store.rocketOfBoard("BOARD2"), b.id)
        XCTAssertNil(store.activeId, "no fallback to another rocket's settings (#1043)")
        XCTAssertNil(makeStore().rocket(a.id), "deleted on disk too")
    }

    func testRenamingARocketRenamesItsSettings() throws {
        let store = makeStore()
        let a = store.addRocket(name: "A")
        store.moveBoard("BOARD1", to: a.id)
        store.updateRocket(a.id) { $0.name = "Atlas"; $0.mainRateFps = 20 }
        for s in [store, makeStore()] {
            let settings = try XCTUnwrap(s.settings(of: a.id))
            XCTAssertEqual(settings.name, "Atlas")
            XCTAssertEqual(settings.mainRateFps, 20, "the settings carry the rocket's recovery")
            XCTAssertEqual(settings.owned, [])
            XCTAssertEqual(s.owed(to: "BOARD1"), [], "neither is anything a board is sent")
        }
    }

    func testDuplicatingARocketCopiesSettingsWithoutBoards() throws {
        let store = makeStore()
        let a = store.addRocket(name: "A")
        store.moveBoard("BOARD1", to: a.id)
        store.edit(a.id) { $0.pidKd = 0.3 }
        let copy = try XCTUnwrap(store.duplicateRocket(a.id))
        XCTAssertEqual(copy.name, "A copy")
        XCTAssertTrue(store.boards(in: copy.id).isEmpty)
        XCTAssertEqual(store.settings(of: copy.id)?.pidKd, 0.3)
    }

    /// The first board put in a duplicate is owed its settings, and so is every
    /// one after it. They are the copy's own from then on.
    func testADuplicatesSettingsAreOwedToEveryBoardPutInIt() throws {
        let store = makeStore()
        let kit = store.addRocket(name: "Kit")
        store.moveBoard("OLD", to: kit.id)
        store.edit(kit.id) { $0.pidKp = 0.4; $0.cameraType = 1 }
        let copy = try XCTUnwrap(store.duplicateRocket(kit.id))
        store.moveBoard("BOARD1", to: copy.id)
        store.moveBoard("BOARD2", to: copy.id)
        for s in [store, makeStore()] {
            XCTAssertEqual(s.settings(of: copy.id)?.pidKp, 0.4)
            XCTAssertEqual(s.settings(of: copy.id)?.cameraType, 1)
            XCTAssertEqual(s.owned(by: copy.id), [.pid, .camera])
            for board in ["BOARD1", "BOARD2"] { XCTAssertEqual(s.owed(to: board), [.pid, .camera], board) }
            XCTAssertEqual(s.boards(in: kit.id), ["OLD"])
        }
        store.edit(copy.id) { $0.pidKp = 0.1 }
        XCTAssertEqual(store.settings(of: kit.id)?.pidKp, 0.4)
        XCTAssertNil(store.duplicateRocket(UUID()))
    }

    func testOfflineEditsQueueOnlyTheGroupsTheyChange() throws {
        let store = makeStore()
        let a = store.addRocket(name: "A")
        store.moveBoard("BOARD1", to: a.id)
        store.edit(a.id) { $0.pidKp = 0.5; $0.pyro2Enabled = true }
        store.edit(a.id) { $0.pidKi = 0.1 }
        store.edit(a.id) { $0.notes = "not a board setting" }
        XCTAssertEqual(store.owed(to: "BOARD1"), [.pid, .pyro])
    }

    // MARK: - Config groups

    /// Every board setting belongs to a group: copying every group from B
    /// into A leaves A equal to B on everything but identity and recovery. A
    /// field added to RocketProfile and to no group fails here.
    func testTheGroupsCoverEveryBoardSetting() throws {
        let a = RocketProfile.makeDefault(name: "A")
        let b = try XCTUnwrap(everyBoardFieldChanged(from: a))
        var copied = a
        for g in ConfigGroup.allCases { g.copy(from: b, into: &copied) }
        let notBoard: Set<String> = ["id", "name", "notes", "createdAt", "updatedAt", "ownedGroups",
                                     "drogueRateFps", "mainRateFps", "mainDeployAltAglFt", "hasDrogue"]
        let left = try json(copied), right = try json(b), base = try json(a)
        for key in Set(right.keys).subtracting(notBoard) {
            XCTAssertNotEqual(base[key] as? NSObject, right[key] as? NSObject,
                              "the fixture must change \(key)")
            XCTAssertEqual(left[key] as? NSObject, right[key] as? NSObject,
                           "\(key) is in no config group")
        }
    }

    func testChangedNamesOnlyTheGroupsThatDiffer() {
        let a = RocketProfile.makeDefault(name: "A")
        var b = a
        b.cameraType = a.cameraType == 0 ? 1 : 0
        b.rollWaypoints = [RollWaypoint(timeSeconds: 1, angleDeg: 90, mode: .angle)]
        XCTAssertEqual(ConfigGroup.changed(from: a, to: b), [.rollProfile, .camera])
        XCTAssertTrue(ConfigGroup.camera.same(a, a))
    }

    // MARK: - Connecting

    func testABoardInNoRocketWaitsAndNothingIsSent() {
        let rig = BoardRig(unitID: "NEWBOARD")
        rig.connectAndReport(["config": ["kp": 0.3]])

        XCTAssertEqual(rig.syncer.syncState, .needsRocket(nil))
        XCTAssertTrue(rig.store.rockets.isEmpty, "no rocket is made behind the user's back")
        XCTAssertNil(rig.store.activeId)
        XCTAssertTrue(rig.sent.isEmpty)

        // The user picks a rocket: the board's settings are read, nothing sent.
        let r = rig.rocket("Atlas")
        XCTAssertEqual(rig.syncer.syncState, .synced)
        XCTAssertEqual(rig.store.activeId, r)
        XCTAssertEqual(rig.store.activeProfile?.pidKp, 0.3)
        XCTAssertTrue(rig.syncer.isFirstRead)
        XCTAssertTrue(rig.sent.isEmpty, "a new board's settings are read, not overwritten (#915)")
    }

    func testOfflineEditsAreSentAndKeptAgainstTheReadback() throws {
        let rig = BoardRig(unitID: "BOARD1")
        rig.rocket("Atlas", own: Set(ConfigGroup.allCases), delivered: true)
        rig.edit { $0.pidKp = 0.55 }

        // The board still holds its old gain.
        rig.connectAndReport(["config": ["kp": 0.11]])

        XCTAssertEqual(rig.settings.pidKp, 0.55, "the offline edit wins over the board's copy")
        XCTAssertEqual(rig.sent, [.pid], "only the PID frame is sent")
        rig.takeWrites()
        XCTAssertEqual(rig.owed, [], "the flight computer has it, so nothing is owed")
        XCTAssertEqual(rig.syncer.sentGroups, [.pid])
    }

    /// #1775 meets the offline queue: a pyro config the rocket would refuse
    /// (an altitude trigger under 30 m) is not sent at connect, stays owed,
    /// and the state says so; the rest of the queue goes.
    func testAQueuedPyroConfigTheRocketWouldRefuseStaysQueued() throws {
        let rig = BoardRig(unitID: "BOARD1")
        rig.rocket("Atlas", own: Set(ConfigGroup.allCases), delivered: true)
        rig.edit {
            $0.pidKp = 0.55
            $0.pyro2Enabled = true
            $0.pyro2TriggerMode = 1      // altitude on descent
            $0.pyro2TriggerValue = 10    // under the 30 m the rocket accepts
        }
        rig.connectAndReport()

        XCTAssertEqual(rig.sent, [.pid], "the PID frame only: the pyro config is held back")
        rig.takeWrites()
        XCTAssertEqual(rig.owed, [.pyro], "still owed")
        XCTAssertEqual(rig.settings.pyro2TriggerValue, 10, "the edit is kept, not replaced by the board's")
        XCTAssertEqual(rig.syncer.sentGroups, [.pid])
        let ch = try XCTUnwrap(PyroTriggerRule.firstRefused(ActiveRocketSyncer.pyroChannels(rig.settings)))
        XCTAssertEqual(rig.syncer.syncState, .failed(PyroTriggerRule.notSentText(channel: ch)))
    }

    /// A whole-rocket firmware update holds every send while the two
    /// computers may disagree (docs/plans/rocket-firmware-bundle.md): the
    /// offline edits stay owed, Send All sends nothing, the state says why,
    /// and once the update has finished the held edits go out. (Send All
    /// pressed meanwhile now goes out with them; it was dropped.)
    func testAFirmwareUpdateHoldsOfflineEditsUntilItFinishes() throws {
        let rig = BoardRig(unitID: "BOARD1")
        rig.rocket("Atlas", own: Set(ConfigGroup.allCases), delivered: true)
        rig.edit { $0.pidKp = 0.55 }
        rig.held = true
        rig.connectAndReport(["config": ["kp": 0.11]])

        XCTAssertTrue(rig.sent.isEmpty, "nothing is sent while held")
        XCTAssertEqual(rig.settings.pidKp, 0.55, "the edit is kept, not replaced by the board's")
        XCTAssertEqual(rig.owed, [.pid], "still owed")
        XCTAssertEqual(rig.syncer.syncState, .failed(ActiveRocketSyncer.heldText))

        rig.held = false
        rig.syncer.refresh()
        settleMainQueue()
        XCTAssertEqual(rig.sent, [.pid], "the held PID edit goes out")
        rig.takeWrites()
        XCTAssertEqual(rig.owed, [])
        XCTAssertEqual(rig.syncer.syncState, .synced)

        rig.held = true
        rig.syncer.sendAllSettings()
        settleMainQueue()
        XCTAssertEqual(rig.sent, [.pid], "Send All sends nothing while held")
        XCTAssertEqual(rig.syncer.syncState, .failed(ActiveRocketSyncer.heldText))
        rig.held = false
        rig.syncer.refresh()
        settleMainQueue()
        XCTAssertEqual(rig.sent, [.pid] + ConfigGroup.allCases)
    }

    func testMovingAConnectedBoardSendsTheNewRocketsSettings() throws {
        let rig = BoardRig(unitID: "BOARD1")
        let a = rig.rocket("A")
        let b = rig.store.addRocket(name: "B").id
        rig.store.edit(b, own: [.pyro]) { $0.pidKd = 0.9 }
        rig.connectAndReport()
        XCTAssertEqual(rig.store.activeId, a)
        XCTAssertEqual(rig.sent, [])

        rig.store.moveBoard("BOARD1", to: b)
        settleMainQueue()
        XCTAssertEqual(rig.store.activeId, b, "the board now flies B's settings")
        XCTAssertEqual(rig.sent, [.pid, .pyro], "what B owns, whatever the board reports")
        XCTAssertEqual(rig.settings.pidKd, 0.9, "B's values survive the board's older readback")
        XCTAssertEqual(rig.store.settings(of: a)?.pidKd, 0, "and stay out of the rocket it left")
    }

    /// A group sent earlier in this connection is the board's value now, but
    /// its readback still holds the older one: a rocket that owns nothing, and
    /// that the board moves to, takes the sent value.
    func testMovingToARocketThatOwnsNothingKeepsWhatWasSentThisConnection() throws {
        let rig = BoardRig(unitID: "BOARD1")
        rig.rocket("A", own: Set(ConfigGroup.allCases), delivered: true)
        rig.edit { $0.pidKp = 0.66 }   // sent at connect
        rig.connectAndReport(["config": ["kp": 0.11]])
        rig.takeWrites()
        XCTAssertEqual(rig.syncer.sentGroups, [.pid])

        let b = rig.rocket("B")
        XCTAssertEqual(rig.store.activeId, b)
        XCTAssertEqual(rig.store.activeProfile?.pidKp, 0.66,
                       "B reads what the board holds now, not its stale readback")
    }

    // MARK: - Fixtures

    private func json(_ p: RocketProfile) throws -> [String: Any] {
        let data = try JSONEncoder().encode(p)
        return try XCTUnwrap(JSONSerialization.jsonObject(with: data) as? [String: Any])
    }

    /// `base` with every board setting moved off its value, through the same
    /// JSON the store writes, so a new field is changed here automatically.
    private func everyBoardFieldChanged(from base: RocketProfile) throws -> RocketProfile? {
        var d = try json(base)
        for (key, value) in d {
            switch key {
            case "gnssLogSetting", "batteryType":
                d[key] = (value as? Int) == 0 ? 1 : 0
            case "antennaOffsetKnown":
                d[key] = true
                d["antennaXMm"] = 12; d["antennaYMm"] = -34; d["antennaZMm"] = 56
            case "antennaXMm", "antennaYMm", "antennaZMm":
                continue
            case "rollWaypoints":
                d[key] = [["id": UUID().uuidString, "timeSeconds": 1.5, "angleDeg": 45.0, "mode": 0]]
            default:
                if let b = value as? Bool, CFGetTypeID(value as CFTypeRef) == CFBooleanGetTypeID() {
                    d[key] = !b
                } else if let arr = value as? [Bool] {
                    d[key] = arr.map { !$0 }
                } else if let arr = value as? [Int] {
                    d[key] = arr.reversed() == arr ? arr.map { $0 + 1 } : Array(arr.reversed())
                } else if let n = value as? Double {
                    // Stay in range: a UInt8 at 255 must not become 256.
                    d[key] = n == n.rounded() ? (n == 0 ? 1 : n - 1) : n * 0.5
                }
            }
        }
        let data = try JSONSerialization.data(withJSONObject: d)
        do {
            return try JSONDecoder().decode(RocketProfile.self, from: data)
        } catch {
            XCTFail("fixture JSON did not decode (\(error)): \(String(decoding: data, as: UTF8.self))")
            return nil
        }
    }
}
