import XCTest
@testable import TinkerRocketApp

/// Rockets and devices (docs/plans/rockets-and-devices.md): the store's
/// rockets, the board → rocket map, the migration from profiles, config groups
/// and the connect flow. Android twin: RocketsAndDevicesTest.kt.
final class RocketsAndDevicesTests: XCTestCase {

    private var tempDir: URL!
    private var defaults: UserDefaults!

    override func setUp() {
        super.setUp()
        tempDir = FileManager.default.temporaryDirectory
            .appendingPathComponent(UUID().uuidString, isDirectory: true)
        defaults = UserDefaults(suiteName: "rockets-tests-\(UUID().uuidString)")
    }

    override func tearDown() {
        try? FileManager.default.removeItem(at: tempDir)
        super.tearDown()
    }

    private func makeStore() -> RocketProfileStore {
        RocketProfileStore(directory: tempDir, defaults: defaults)
    }

    /// A profile file written by a build from before rockets.
    private func writeLegacyProfile(_ p: RocketProfile) throws {
        try FileManager.default.createDirectory(at: tempDir, withIntermediateDirectories: true)
        var legacy = p
        legacy.rocketId = nil
        let data = try JSONEncoder().encode(legacy)
        try data.write(to: tempDir.appendingPathComponent("\(p.id.uuidString).json"))
    }

    // MARK: - Migration

    func testABoundProfileBecomesARocketWithThatBoard() throws {
        var p = RocketProfile.makeDefault(name: "Atlas")
        p.lastUsedUnitID = "BOARD1"
        p.pidKp = 0.42
        p.drogueRateFps = 75
        try writeLegacyProfile(p)

        let store = makeStore()
        let rocket = try XCTUnwrap(store.rocket(p.id), "the rocket keeps the profile's id")
        XCTAssertEqual(rocket.name, "Atlas")
        XCTAssertEqual(rocket.drogueRateFps, 75)
        XCTAssertEqual(store.rocketOfBoard("BOARD1"), p.id)
        let s = try XCTUnwrap(store.settings(rocketId: p.id, unitID: "BOARD1"))
        XCTAssertEqual(s.pidKp, 0.42)
        XCTAssertNotNil(s.boardReadAt, "a bound profile was read from its board")
        XCTAssertTrue(s.pendingGroups.isEmpty)
    }

    func testAnUnboundProfileBecomesStartingSettings() throws {
        var p = RocketProfile.makeDefault(name: "Spare airframe")
        p.pyro1Enabled = true
        try writeLegacyProfile(p)

        let store = makeStore()
        XCTAssertNotNil(store.rocket(p.id))
        XCTAssertTrue(store.boardSettings(in: p.id).isEmpty)
        let start = try XCTUnwrap(store.startingSettings(of: p.id))
        XCTAssertTrue(start.pyro1Enabled)
    }

    func testTwoClaimantsBothKeepTheBoardAndTheNewestFlies() throws {
        var older = RocketProfile.makeDefault(name: "Older")
        older.lastUsedUnitID = "BOARD1"
        older.updatedAt = Date(timeIntervalSince1970: 1_000)
        var newer = RocketProfile.makeDefault(name: "Newer")
        newer.lastUsedUnitID = "BOARD1"
        newer.updatedAt = Date(timeIntervalSince1970: 2_000)
        try writeLegacyProfile(older)
        try writeLegacyProfile(newer)

        let store = makeStore()
        XCTAssertEqual(store.rocketOfBoard("BOARD1"), newer.id)
        XCTAssertEqual(Set(store.rockets(containing: "BOARD1").map(\.id)), [older.id, newer.id])
        XCTAssertEqual(store.profile(boundToUnitID: "BOARD1")?.id, newer.id)
    }

    func testMigrationRunsOnce() throws {
        var p = RocketProfile.makeDefault(name: "Atlas")
        p.lastUsedUnitID = "BOARD1"
        try writeLegacyProfile(p)
        _ = makeStore()
        let again = makeStore()
        XCTAssertEqual(again.rockets.count, 1)
        XCTAssertEqual(again.profiles.count, 1)
    }

    // MARK: - Boards in rockets

    func testAddingABoardGivesItDefaultsNeverRead() throws {
        let store = makeStore()
        let r = store.addRocket(name: "Atlas")
        let s = try XCTUnwrap(store.addBoard("BOARD1", to: r.id))
        XCTAssertEqual(s.lastUsedUnitID, "BOARD1")
        XCTAssertNil(s.boardReadAt)
        XCTAssertTrue(s.pendingGroups.isEmpty)
        XCTAssertNil(store.rocketOfBoard("BOARD1"), "adding does not move the board")
        XCTAssertEqual(store.addBoard("BOARD1", to: r.id)?.id, s.id, "one set per board per rocket")
    }

    func testStartingSettingsGoToTheFirstBoardOnly() throws {
        let store = makeStore()
        let start = store.add(name: "Atlas")   // a rocket with starting settings
        let rid = try XCTUnwrap(start.rocketId)
        store.update(start.id) { $0.pidKp = 0.77; $0.magCal = MagCalData(
            offsetX: 1, offsetY: 2, offsetZ: 3, fieldR_uT: 50, residualUT: 1,
            calibratedOnUnitID: "ELSEWHERE", calibratedAt: Date()) }

        let first = try XCTUnwrap(store.addBoard("BOARD1", to: rid))
        XCTAssertEqual(first.id, start.id)
        XCTAssertEqual(first.pidKp, 0.77)
        XCTAssertNil(first.magCal, "a calibration is the board's it was taken on")
        XCTAssertEqual(Set(first.pendingGroups), Set(ConfigGroup.allCases.map(\.rawValue)),
                       "the board is owed every group")
        XCTAssertNil(store.startingSettings(of: rid))

        let second = try XCTUnwrap(store.addBoard("BOARD2", to: rid))
        XCTAssertNotEqual(second.pidKp, 0.77, "the second board starts from defaults")
    }

    func testMovingABoardOwesItTheNewRocketsSettings() throws {
        let store = makeStore()
        let a = store.addRocket(name: "A")
        let b = store.addRocket(name: "B")
        store.moveBoard("BOARD1", to: a.id)
        XCTAssertEqual(store.rocketOfBoard("BOARD1"), a.id)
        let inA = try XCTUnwrap(store.settings(rocketId: a.id, unitID: "BOARD1"))
        XCTAssertTrue(inA.pendingGroups.isEmpty, "never read: read from the board, nothing owed")

        // B's settings for the board were read before: moving there owes all.
        let inB = try XCTUnwrap(store.addBoard("BOARD1", to: b.id))
        store.markSyncedWithBoard(inB.id)
        store.moveBoard("BOARD1", to: b.id)
        XCTAssertEqual(store.rocketOfBoard("BOARD1"), b.id)
        XCTAssertEqual(store.settings(rocketId: b.id, unitID: "BOARD1")?.pendingGroups.count,
                       ConfigGroup.allCases.count)
        XCTAssertEqual(store.profile(boundToUnitID: "BOARD1")?.rocketId, b.id)
    }

    func testRemovingABoardClearsItsRocket() throws {
        let store = makeStore()
        let a = store.addRocket(name: "A")
        store.moveBoard("BOARD1", to: a.id)
        store.removeBoard("BOARD1", from: a.id)
        XCTAssertNil(store.settings(rocketId: a.id, unitID: "BOARD1"))
        XCTAssertNil(store.rocketOfBoard("BOARD1"))
    }

    func testDeletingARocketDeletesItsSettingsAndFreesItsBoards() throws {
        let store = makeStore()
        let a = store.addRocket(name: "A")
        let b = store.addRocket(name: "B")
        store.moveBoard("BOARD1", to: a.id)
        store.addBoard("BOARD1", to: b.id)
        let s = try XCTUnwrap(store.settings(rocketId: a.id, unitID: "BOARD1"))
        store.setActive(s.id)

        store.deleteRocket(a.id)
        XCTAssertNil(store.rocket(a.id))
        XCTAssertNil(store.settings(rocketId: a.id, unitID: "BOARD1"))
        XCTAssertNil(store.rocketOfBoard("BOARD1"), "asked again at its next connection")
        XCTAssertNotNil(store.settings(rocketId: b.id, unitID: "BOARD1"), "B keeps its settings")
        XCTAssertNil(store.activeId, "no fallback to another rocket's settings (#1043)")
        XCTAssertNil(makeStore().rocket(a.id), "deleted on disk too")
    }

    func testRenamingARocketRenamesItsSettings() throws {
        let store = makeStore()
        let a = store.addRocket(name: "A")
        store.moveBoard("BOARD1", to: a.id)
        store.updateRocket(a.id) { $0.name = "Atlas"; $0.mainRateFps = 20 }
        let s = try XCTUnwrap(store.settings(rocketId: a.id, unitID: "BOARD1"))
        XCTAssertEqual(s.name, "Atlas")
        XCTAssertEqual(s.mainRateFps, 20, "board settings carry the rocket's recovery")
    }

    func testDuplicatingARocketCopiesSettingsWithoutBoards() throws {
        let store = makeStore()
        let a = store.addRocket(name: "A")
        let s = try XCTUnwrap(store.addBoard("BOARD1", to: a.id))
        store.update(s.id) { $0.pidKd = 0.3 }
        let copy = try XCTUnwrap(store.duplicateRocket(a.id))
        XCTAssertEqual(copy.name, "A copy")
        XCTAssertTrue(store.boardSettings(in: copy.id).isEmpty)
        XCTAssertEqual(store.startingSettings(of: copy.id)?.pidKd, 0.3)
    }

    func testOfflineEditsQueueOnlyTheGroupsTheyChange() throws {
        let store = makeStore()
        let a = store.addRocket(name: "A")
        let s = try XCTUnwrap(store.addBoard("BOARD1", to: a.id))
        store.updateOffline(s.id) { $0.pidKp = 0.5; $0.pyro2Enabled = true }
        store.updateOffline(s.id) { $0.pidKi = 0.1 }
        store.updateOffline(s.id) { $0.notes = "not a board setting" }
        XCTAssertEqual(Set(store.profiles.first { $0.id == s.id }?.pendingGroups ?? []),
                       ["PID", "PYRO"])
    }

    // MARK: - Config groups

    /// Every board setting belongs to a group: copying every group from B
    /// into A leaves A equal to B on everything but identity, recovery and
    /// calibrations. A field added to RocketProfile and to no group fails here.
    func testTheGroupsCoverEveryBoardSetting() throws {
        let a = RocketProfile.makeDefault(name: "A")
        let b = try XCTUnwrap(everyBoardFieldChanged(from: a))
        var copied = a
        for g in ConfigGroup.allCases { g.copy(from: b, into: &copied) }
        let notBoard: Set<String> = ["id", "name", "notes", "createdAt", "updatedAt",
                                     "lastUsedUnitID", "rocketId", "pendingGroups", "boardReadAt",
                                     "drogueRateFps", "mainRateFps", "mainDeployAltAglFt",
                                     "magCal", "sensorCal"]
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

    func testEveryAdoptLabelHasAGroup() {
        let labels = [ActiveRocketSyncer.groupServoTrim, ActiveRocketSyncer.groupServoTiming,
                      ActiveRocketSyncer.groupPidGains, ActiveRocketSyncer.groupServoControl,
                      ActiveRocketSyncer.groupGainSchedule, ActiveRocketSyncer.groupRollControl,
                      ActiveRocketSyncer.groupFlightStabilizationEnable, ActiveRocketSyncer.groupCamera,
                      ActiveRocketSyncer.groupImuOrientation, ActiveRocketSyncer.groupImuRate,
                      ActiveRocketSyncer.groupGnssLog, ActiveRocketSyncer.groupAntennaOffset,
                      ActiveRocketSyncer.groupServoTrim24, ActiveRocketSyncer.groupFinTravel,
                      ActiveRocketSyncer.groupFinLayout, ActiveRocketSyncer.groupFlightStabilizationParams,
                      ActiveRocketSyncer.groupRollProfile, "Pyro 1", "Pyro 4"]
        for l in labels {
            XCTAssertNotNil(ActiveRocketSyncer.configGroup(forAdoptLabel: l), l)
        }
    }

    // MARK: - Connecting

    /// The configuration commands, one or two per group (flight stabilization is 32 + 65).
    /// Calibration reads on connect use other commands and are not counted.
    private static let configCommands: Set<UInt8> = [12, 13, 14, 22, 31, 26, 32, 65, 66,
                                                     33, 64, 67, 79, 81, 34]

    private func makeRocketDevice(_ sent: @escaping (UInt8) -> Void) -> BLEDevice {
        let d = BLEDevice(peripheral: nil, name: "TR-R-Test")
        d.isConnected = true
        d.commandTap = { cmd, _ in
            if Self.configCommands.contains(cmd) { sent(cmd) }
        }
        return d
    }

    private func settleMainQueue(_ turns: Int = 6) {
        for _ in 0..<turns {
            let exp = expectation(description: "main-queue turn")
            DispatchQueue.main.async { exp.fulfill() }
            wait(for: [exp], timeout: 1)
        }
    }

    func testABoardInNoRocketWaitsAndNothingIsSent() {
        let store = makeStore()
        var sent: [UInt8] = []
        let device = makeRocketDevice { sent.append($0) }
        let syncer = ActiveRocketSyncer()
        syncer.attach(device: device, store: store)
        device.rocketConfig = RocketConfig()
        device.unitID = "NEWBOARD"
        settleMainQueue()

        XCTAssertEqual(syncer.syncState, .needsRocket)
        XCTAssertTrue(store.rockets.isEmpty, "no rocket is made behind the user's back")
        XCTAssertTrue(sent.isEmpty)

        // The user picks a rocket: the board's settings are read, nothing sent.
        let r = store.addRocket(name: "Atlas")
        store.moveBoard("NEWBOARD", to: r.id)
        settleMainQueue()
        XCTAssertNotEqual(syncer.syncState, .needsRocket)
        XCTAssertEqual(store.activeProfile?.rocketId, r.id)
        XCTAssertNotNil(store.activeProfile?.boardReadAt)
        XCTAssertTrue(sent.isEmpty, "a new board's settings are read, not overwritten (#915)")
    }

    func testOfflineEditsAreSentAndKeptAgainstTheReadback() throws {
        let store = makeStore()
        let r = store.addRocket(name: "Atlas")
        store.moveBoard("BOARD1", to: r.id)
        let s = try XCTUnwrap(store.settings(rocketId: r.id, unitID: "BOARD1"))
        store.markSyncedWithBoard(s.id)
        store.updateOffline(s.id) { $0.pidKp = 0.55 }

        var sent: [UInt8] = []
        let device = makeRocketDevice { sent.append($0) }
        let syncer = ActiveRocketSyncer()
        syncer.attach(device: device, store: store)
        var cfg = RocketConfig()
        cfg.pidKp = 0.11                     // the board still holds its old gain
        device.rocketConfig = cfg
        device.unitID = "BOARD1"
        settleMainQueue()

        let after = try XCTUnwrap(store.settings(rocketId: r.id, unitID: "BOARD1"))
        XCTAssertEqual(after.pidKp, 0.55, "the offline edit wins over the board's copy")
        XCTAssertTrue(after.pendingGroups.isEmpty, "sent, so nothing is owed")
        XCTAssertEqual(sent, [13], "only the PID frame is sent")
        XCTAssertEqual(syncer.sentOfflineGroups, [ConfigGroup.pid.label])
    }

    /// #1775 meets the offline queue: a pyro config the rocket would refuse
    /// (an altitude trigger under 30 m) is not sent at connect, stays owed,
    /// and the state says so; the rest of the queue goes.
    func testAQueuedPyroConfigTheRocketWouldRefuseStaysQueued() throws {
        let store = makeStore()
        let r = store.addRocket(name: "Atlas")
        store.moveBoard("BOARD1", to: r.id)
        let s = try XCTUnwrap(store.settings(rocketId: r.id, unitID: "BOARD1"))
        store.markSyncedWithBoard(s.id)
        store.updateOffline(s.id) {
            $0.pidKp = 0.55
            $0.pyro2Enabled = true
            $0.pyro2TriggerMode = 1      // altitude on descent
            $0.pyro2TriggerValue = 10    // under the 30 m the rocket accepts
        }

        var sent: [UInt8] = []
        let device = makeRocketDevice { sent.append($0) }
        let syncer = ActiveRocketSyncer()
        syncer.attach(device: device, store: store)
        device.rocketConfig = RocketConfig()
        device.unitID = "BOARD1"
        settleMainQueue()

        let after = try XCTUnwrap(store.settings(rocketId: r.id, unitID: "BOARD1"))
        XCTAssertEqual(sent, [13], "the PID frame only: the pyro config is held back")
        XCTAssertEqual(after.pendingGroups, [ConfigGroup.pyro.rawValue], "still owed")
        XCTAssertEqual(after.pyro2TriggerValue, 10, "the edit is kept, not replaced by the board's")
        XCTAssertEqual(syncer.sentOfflineGroups, [ConfigGroup.pid.label])
        let ch = try XCTUnwrap(PyroTriggerRule.firstRefused(ActiveRocketSyncer.pyroChannels(after)))
        XCTAssertEqual(syncer.syncState, .failed(PyroTriggerRule.notSentText(channel: ch)))
    }

    /// A whole-rocket firmware update holds every send while the two
    /// computers may disagree (docs/plans/rocket-firmware-bundle.md): the
    /// offline edits stay owed, Send All sends nothing, the state says why,
    /// and once the update has finished the held edits go out.
    func testAFirmwareUpdateHoldsOfflineEditsUntilItFinishes() throws {
        let store = makeStore()
        let r = store.addRocket(name: "Atlas")
        store.moveBoard("BOARD1", to: r.id)
        let s = try XCTUnwrap(store.settings(rocketId: r.id, unitID: "BOARD1"))
        store.markSyncedWithBoard(s.id)
        store.updateOffline(s.id) { $0.pidKp = 0.55 }

        var sent: [UInt8] = []
        let device = makeRocketDevice { sent.append($0) }
        let syncer = ActiveRocketSyncer()
        var held = true
        syncer.settingsHold = { _ in held }
        syncer.attach(device: device, store: store)
        var cfg = RocketConfig()
        cfg.pidKp = 0.11
        device.rocketConfig = cfg
        device.unitID = "BOARD1"
        settleMainQueue()

        XCTAssertTrue(sent.isEmpty, "nothing is sent while held")
        let during = try XCTUnwrap(store.settings(rocketId: r.id, unitID: "BOARD1"))
        XCTAssertEqual(during.pidKp, 0.55, "the edit is kept, not replaced by the board's")
        XCTAssertEqual(during.pendingGroups, [ConfigGroup.pid.rawValue], "still owed")
        XCTAssertEqual(syncer.syncState, .failed(ActiveRocketSyncer.heldText))

        syncer.pushProfileToRocket()
        XCTAssertTrue(sent.isEmpty, "Send All sends nothing while held")
        XCTAssertEqual(syncer.syncState, .failed(ActiveRocketSyncer.heldText))

        held = false
        syncer.resumeAfterHold(unitID: "BOARD1")
        settleMainQueue()
        XCTAssertEqual(sent, [13], "the held PID edit goes out")
        XCTAssertTrue(try XCTUnwrap(store.settings(rocketId: r.id, unitID: "BOARD1"))
                        .pendingGroups.isEmpty)
        XCTAssertNotEqual(syncer.syncState, .failed(ActiveRocketSyncer.heldText))
    }

    func testMovingAConnectedBoardSendsTheNewRocketsSettings() throws {
        let store = makeStore()
        let a = store.addRocket(name: "A")
        let b = store.addRocket(name: "B")
        store.moveBoard("BOARD1", to: a.id)
        let inB = try XCTUnwrap(store.addBoard("BOARD1", to: b.id))
        store.update(inB.id) { $0.pidKd = 0.9 }
        store.markSyncedWithBoard(inB.id)

        var sent: [UInt8] = []
        let device = makeRocketDevice { sent.append($0) }
        let syncer = ActiveRocketSyncer()
        syncer.attach(device: device, store: store)
        device.rocketConfig = RocketConfig()
        device.unitID = "BOARD1"
        settleMainQueue()
        XCTAssertEqual(store.activeProfile?.rocketId, a.id)
        sent.removeAll()

        store.moveBoard("BOARD1", to: b.id)
        settleMainQueue()
        XCTAssertEqual(store.activeProfile?.id, inB.id, "the board now flies B's settings")
        XCTAssertTrue(sent.contains(13) && sent.contains(34),
                      "every group is sent, PID and pyro included")
        XCTAssertEqual(store.settings(rocketId: b.id, unitID: "BOARD1")?.pidKd, 0.9,
                       "B's values survive the board's older readback")
    }

    /// A group sent earlier in this connection is the board's value now, but
    /// its readback still holds the older one: a never-read set in the rocket
    /// the board moves to takes the sent value from the set it left.
    func testMovingToANeverReadSetKeepsWhatWasSentThisConnection() throws {
        let store = makeStore()
        let a = store.addRocket(name: "A")
        let b = store.addRocket(name: "B")
        store.moveBoard("BOARD1", to: a.id)
        let inA = try XCTUnwrap(store.settings(rocketId: a.id, unitID: "BOARD1"))
        store.markSyncedWithBoard(inA.id)
        store.updateOffline(inA.id) { $0.pidKp = 0.66 }   // sent at connect

        let device = makeRocketDevice { _ in }
        let syncer = ActiveRocketSyncer()
        syncer.attach(device: device, store: store)
        var cfg = RocketConfig()
        cfg.pidKp = 0.11
        device.rocketConfig = cfg
        device.unitID = "BOARD1"
        settleMainQueue()
        XCTAssertEqual(syncer.sentOfflineGroups, [ConfigGroup.pid.label])

        store.addBoard("BOARD1", to: b.id)                 // never read
        store.moveBoard("BOARD1", to: b.id)
        settleMainQueue()
        XCTAssertEqual(store.activeProfile?.rocketId, b.id)
        XCTAssertEqual(store.activeProfile?.pidKp, 0.66,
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
            case "gnssLogSetting":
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
