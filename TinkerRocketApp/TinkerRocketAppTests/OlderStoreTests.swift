import XCTest
@testable import TinkerRocketApp

/// The files of the builds before one settings set per rocket, a record for
/// each board in each rocket it flew in, become a rocket's one set
/// (docs/plans/rockets-and-devices.md, "Stores from an older build"): what the
/// shared cases of an older build (RocketSettingsCasesTests) do not show.
/// The still older ones, from before rockets and before profiles:
/// RocketsAndDevicesTests and RocketProfileStoreTests.
@MainActor
final class OlderStoreTests: XCTestCase {

    private var directory: URL!
    private var suite: String!
    private var defaults: UserDefaults!

    override func setUp() async throws {
        directory = FileManager.default.temporaryDirectory
            .appendingPathComponent("OlderStore-\(UUID().uuidString)", isDirectory: true)
        suite = "OlderStore-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suite)
        defaults.set(true, forKey: "rocketProfilesMigratedV1")
        defaults.set(true, forKey: "rocketsMigratedV2")
        try FileManager.default.createDirectory(at: directory.appendingPathComponent("Rockets"),
                                                withIntermediateDirectories: true)
    }

    override func tearDown() async throws {
        try? FileManager.default.removeItem(at: directory)
        defaults.removePersistentDomain(forName: suite)
    }

    // MARK: - What the older build left

    /// A rocket, as its own file says it.
    private func rocket(_ name: String, _ edit: (inout Rocket) -> Void = { _ in }) throws -> UUID {
        var rocket = Rocket(name: name)
        edit(&rocket)
        try JSONEncoder().encode(rocket)
            .write(to: directory.appendingPathComponent("Rockets/\(rocket.id.uuidString).json"))
        return rocket.id
    }

    /// One record of a rocket: the settings of a board in it, or without one
    /// its starting settings. Times are seconds; `readAt` nil: never read.
    /// Returns its file's name.
    @discardableResult
    private func record(_ rocket: UUID?, _ board: String? = nil, readAt: Double? = nil, queue: [ConfigGroup] = [],
                        updatedAt: Double = 0, id: UUID = UUID(), mag: MagCalData? = nil, sensor: SensorCalData? = nil,
                        _ edit: (inout RocketProfile) -> Void = { _ in }) throws -> String {
        var values = RocketProfile.makeDefault(name: "Record")
        values.id = id
        edit(&values)
        func json<T: Encodable>(_ value: T) throws -> Any {
            try JSONSerialization.jsonObject(with: JSONEncoder().encode(value))
        }
        var file = try XCTUnwrap(json(values) as? [String: Any])
        file["ownedGroups"] = nil
        file["updatedAt"] = updatedAt
        file["rocketId"] = rocket?.uuidString
        file["lastUsedUnitID"] = board
        file["pendingGroups"] = queue.map(\.rawValue)
        file["boardReadAt"] = readAt
        file["magCal"] = try mag.map(json)
        file["sensorCal"] = try sensor.map(json)
        let name = "\(id.uuidString).json"
        try JSONSerialization.data(withJSONObject: file).write(to: directory.appendingPathComponent(name))
        return name
    }

    /// Its map of which rocket each board was last put in.
    private func map(_ rockets: [String: UUID]) {
        defaults.set(rockets.mapValues(\.uuidString), forKey: "rocketOfBoard.v1")
    }

    /// This build starts. `families`: what My Devices says of the boards.
    private func open(_ families: [String: BoardFamily] = [:]) -> RocketProfileStore {
        RocketProfileStore(directory: directory, defaults: defaults, boardFamily: { families[$0] })
    }

    // MARK: - Which settings become the rocket's

    /// Every copy of a roll profile has its own waypoint ids, and a board
    /// reports a gain to four decimals: neither is a difference.
    func testBoardsWithTheSameSettingsBothStay() throws {
        let r = try rocket("R")
        for (board, kp) in [("A", Float(0.2)), ("B", 0.20001)] {
            try record(r, board, readAt: 100) {
                $0.pidKp = kp
                $0.rollWaypoints = [RollWaypoint(timeSeconds: 1, angleDeg: 90)]
            }
        }
        map(["A": r, "B": r])
        let store = open()
        XCTAssertEqual(store.boards(in: r), ["A", "B"])
        XCTAssertEqual(store.owned(by: r), [.pid, .rollProfile])
        XCTAssertEqual(store.owed(to: "A"), [])
        XCTAssertEqual(store.owed(to: "B"), [])
    }

    /// Renaming a rocket saved every one of its records again, so of a board
    /// that was read `updatedAt` says nothing.
    func testTheBoardLastSeenSetsTheRocketAndTheOtherLeavesIt() throws {
        let r = try rocket("R")
        try record(r, "A", readAt: 100, updatedAt: 900) { $0.pidKp = 0.2 }
        try record(r, "B", readAt: 200, updatedAt: 200) { $0.pidKp = 0.3 }
        map(["A": r, "B": r])
        let store = open()
        XCTAssertEqual(store.settings(of: r)?.pidKp, 0.3)
        XCTAssertEqual(store.boards(in: r), ["B"])
        XCTAssertNil(store.rocketOfBoard("A"))
        XCTAssertEqual(store.lastRocket(of: "A"), r)
        XCTAssertEqual(store.unassignReason(of: "A"), .differed)
        XCTAssertNil(store.unassignReason(of: "B"))

        let restarted = open()
        XCTAssertEqual(restarted.boards, store.boards)
        XCTAssertNil(restarted.unassignReason(of: "A"), "said until the app is closed")
    }

    /// The first board's settings are the factory's, so the rocket owns none.
    /// The other board would be read, and change the first one's.
    func testABoardThatDiffersInWhatTheRocketDoesNotOwnLeavesIt() throws {
        let r = try rocket("R")
        try record(r, "A", readAt: 200)
        try record(r, "B", readAt: 100) { $0.pidKp = 0.3 }
        map(["A": r, "B": r])
        let store = open()
        XCTAssertEqual(store.owned(by: r), [])
        XCTAssertEqual(store.settings(of: r)?.pidKp, 0.12)
        XCTAssertEqual(store.boards(in: r), ["A"])
        XCTAssertEqual(store.lastRocket(of: "B"), r)
        XCTAssertEqual(store.unassignReason(of: "B"), .differed)
    }

    /// With an edit waiting for its board, `updatedAt` is when that was made.
    func testAnEditWaitingForItsBoardCountsFromWhenItWasMade() throws {
        let r = try rocket("R")
        try record(r, "A", readAt: 100, queue: [.pid], updatedAt: 900) { $0.pidKp = 0.2 }
        try record(r, "B", readAt: 200) { $0.pidKp = 0.3 }
        map(["A": r, "B": r])
        let store = open()
        XCTAssertEqual(store.settings(of: r)?.pidKp, 0.2)
        XCTAssertEqual(store.boards(in: r), ["A"])
        XCTAssertEqual(store.owed(to: "A"), [.pid])
        XCTAssertEqual(store.unassignReason(of: "B"), .differed)
    }

    func testOfTwoSeenAtTheSameTimeTheSmallestIdSetsTheRocket() throws {
        let ids = [UUID(), UUID()].sorted { $0.uuidString < $1.uuidString }
        for boards in [["A", "B"], ["B", "A"]] {
            let r = try rocket(boards.joined())
            for (id, (board, kp)) in zip(ids, zip(boards, [Float(0.2), 0.3])) {
                try record(r, board, readAt: 100, id: id) { $0.pidKp = kp }
            }
            map(["A": r, "B": r])
            XCTAssertEqual(open().settings(of: r)?.pidKp, 0.2)
            try FileManager.default.removeItem(at: directory.appendingPathComponent("Boards.json"))
        }
    }

    /// The settings of a board that has since moved to another rocket count
    /// only for what no board in the rocket has a value for.
    func testABoardThatHasMovedOnComesLast() throws {
        let r = try rocket("R"), s = try rocket("S")
        try record(r, "GONE", readAt: 900) { $0.pidKp = 0.9; $0.cameraType = 1; $0.imuRateHz = 960 }
        try record(r, "BEETLE", readAt: 100) { $0.imuRateHz = 3840 }
        map(["GONE": s, "BEETLE": r])
        let store = open(["GONE": .mantis, "BEETLE": .beetle])
        XCTAssertEqual(store.settings(of: r)?.imuRateHz, 3840, "the board in it")
        XCTAssertEqual(store.settings(of: r)?.pidKp, 0.9, "nobody else has one: a Beetle has no fins")
        XCTAssertEqual(store.settings(of: r)?.cameraType, 1)
        XCTAssertEqual(store.owned(by: r), [.imuRate, .pid, .camera])
        XCTAssertEqual(store.boards(in: r), ["BEETLE"])
        XCTAssertEqual(store.owed(to: "BEETLE"), [])
        XCTAssertEqual(store.boards(in: s), ["GONE"], "it has no record there, and S owns nothing")
    }

    /// What a board of unknown family says of its fins counts, and so does a
    /// difference in it. Known to be Beetles, the same two boards agree.
    func testABoardOfUnknownFamilyHasEveryGroup() throws {
        let known = try rocket("Known"), unknown = try rocket("Unknown")
        for (r, boards) in [(known, ["B1", "B2"]), (unknown, ["U1", "U2"])] {
            try record(r, boards[0], readAt: 100) { $0.pidKp = 0.2; $0.imuRateHz = 960 }
            try record(r, boards[1], readAt: 200) { $0.pidKp = 0.3; $0.imuRateHz = 960 }
        }
        map(["B1": known, "B2": known, "U1": unknown, "U2": unknown])
        let store = open(["B1": .beetle, "B2": .beetle])
        XCTAssertEqual(store.boards(in: known), ["B1", "B2"])
        XCTAssertEqual(store.owned(by: known), [.imuRate])
        XCTAssertEqual(store.settings(of: known)?.pidKp, 0.12, "a Beetle's gain is nobody's")
        XCTAssertEqual(store.boards(in: unknown), ["U2"])
        XCTAssertEqual(store.owned(by: unknown), [.pid, .imuRate])
        XCTAssertEqual(store.settings(of: unknown)?.pidKp, 0.3)
    }

    /// Four channels off are the default, whatever their triggers say.
    func testPyroChannelsThatAreOffAreNobodysChoice() throws {
        let r = try rocket("R"), s = try rocket("S")
        try record(r, "A", readAt: 100) { $0.pyro1TriggerValue = 5 }
        try record(s, "B", readAt: 100, queue: [.pyro]) { $0.pyro1TriggerValue = 5 }
        map(["A": r, "B": s])
        let store = open()
        XCTAssertEqual(store.settings(of: r)?.pyro1TriggerValue, 5, "shown")
        XCTAssertEqual(store.owned(by: r), [])
        XCTAssertEqual(store.owned(by: s), [.pyro], "switched off by hand, and not sent yet")
        XCTAssertEqual(store.owed(to: "B"), [.pyro])
    }

    /// The rocket refuses this config, so the board never got it, though
    /// nothing says that it waits: owed, the app says why it is not sent.
    func testAPyroConfigTheRocketWouldRefuseStaysOwed() throws {
        let r = try rocket("R"), s = try rocket("S")
        for (rocket, board, delay) in [(r, "A", PyroTriggerRule.maxAscentDelaySeconds + 1), (s, "B", 5)] {
            try record(rocket, board, readAt: 100) {
                $0.pidKp = 0.2
                $0.pyro1Enabled = true
                $0.pyro1TriggerMode = PyroTriggerRule.modeTimeAfterLaunch
                $0.pyro1TriggerValue = delay
            }
        }
        map(["A": r, "B": s])
        let store = open()
        XCTAssertEqual(store.owned(by: r), [.pid, .pyro])
        XCTAssertEqual(store.owed(to: "A"), [.pyro])
        XCTAssertEqual(store.owed(to: "B"), [], "a config it accepts")
    }

    /// So does any other value outside the rocket's limits, whichever group it
    /// is in, and only that group.
    func testAnyValueTheRocketWouldRefuseStaysOwed() throws {
        let refused: [(ConfigGroup, (inout RocketProfile) -> Void)] = [
            (.servo, { $0.servoHz = 30 }), (.pid, { $0.pidMaxCmd = 91 }), (.rollControl, { $0.kpAngle = 101 }),
            (.rollProfile, { $0.rollWaypoints = [RollWaypoint(timeSeconds: 1, angleDeg: 721)] }),
            (.flightStabilization, { $0.pnMaxFinDeg = 61 }),
        ]
        var rockets: [UUID] = []
        for (n, (_, change)) in refused.enumerated() {
            rockets.append(try rocket("R\(n)"))
            try record(rockets[n], "BOARD\(n)", readAt: 100) { $0.cameraType = 1; change(&$0) }
        }
        map(Dictionary(uniqueKeysWithValues: rockets.enumerated().map { ("BOARD\($0)", $1) }))
        let store = open()
        for (n, (group, _)) in refused.enumerated() {
            XCTAssertEqual(store.owned(by: rockets[n]), [.camera, group])
            XCTAssertEqual(store.rocketOfBoard("BOARD\(n)"), rockets[n])
            XCTAssertEqual(store.owed(to: "BOARD\(n)"), [group])
        }
    }

    // MARK: - Boards that were never read

    /// What is set for a board that has not connected since is in its queue.
    /// The rest of its record is what nobody set.
    func testOfANeverReadRecordOnlyWhatWaitsForItsBoardCounts() throws {
        let r = try rocket("R")
        try record(r, "A", queue: [.pid, .camera, .pyro]) { $0.pidKp = 0.2; $0.imuRateHz = 960 }
        map(["A": r])
        let store = open()
        XCTAssertEqual(store.settings(of: r)?.pidKp, 0.2)
        XCTAssertEqual(store.settings(of: r)?.imuRateHz, RocketProfile.makeDefault(name: "").imuRateHz)
        XCTAssertEqual(store.owned(by: r), [.pid], "the queue's factory defaults are nobody's choice")
        XCTAssertEqual(store.boards(in: r), ["A"])
        XCTAssertEqual(store.owed(to: "A"), [.pid])
    }

    func testANeverReadFactoryDefaultNeverSuppliesAValue() throws {
        let r = try rocket("R")
        try record(r, "A", queue: ConfigGroup.allCases, updatedAt: 900) { $0.pidKp = 0.2 }
        try record(r) { $0.cameraType = 1; $0.pidKp = 0.7 }   // the starting settings
        map(["A": r])
        let store = open()
        XCTAssertEqual(store.settings(of: r)?.pidKp, 0.2, "the board's record comes first")
        XCTAssertEqual(store.settings(of: r)?.cameraType, 1, "but its camera is only the default")
        XCTAssertEqual(store.owned(by: r), [.pid, .camera])
        XCTAssertNil(store.rocketOfBoard("A"), "another camera waited for it")
        XCTAssertEqual(store.unassignReason(of: "A"), .differed)
    }

    /// It would be sent a setting that did not wait for it.
    func testANeverReadBoardStaysOnlyIfAllTheRocketOwnsWaitedForIt() throws {
        for (queue, stays) in [([ConfigGroup.pid], false), ([.pid, .camera, .imuRate], true)] {
            let r = try rocket("R\(queue.count)")
            try record(r, "READ", readAt: 100) { $0.pidKp = 0.2; $0.cameraType = 1 }
            try record(r, "NEW", queue: queue) { $0.pidKp = 0.2; $0.cameraType = 1 }
            map(["READ": r, "NEW": r])
            let store = open()
            XCTAssertEqual(store.owned(by: r), [.pid, .camera])
            XCTAssertEqual(store.rocketOfBoard("NEW"), stays ? r : nil)
            XCTAssertEqual(store.owed(to: "NEW"), stays ? [.pid, .camera] : [])
            XCTAssertEqual(store.rocketOfBoard("READ"), r)
            try FileManager.default.removeItem(at: directory.appendingPathComponent("Boards.json"))
        }
    }

    /// Put in the rocket and never connected since, so without a record.
    func testABoardWithoutARecordStaysInARocketThatOwnsNothing() throws {
        let empty = try rocket("Empty"), full = try rocket("Full")
        try record(full, "OTHER", readAt: 100) { $0.pidKp = 0.2 }
        map(["A": empty, "B": full, "C": UUID()])
        let store = open()
        XCTAssertEqual(store.rocketOfBoard("A"), empty)
        XCTAssertNil(store.rocketOfBoard("B"))
        XCTAssertEqual(store.lastRocket(of: "B"), full)
        XCTAssertEqual(store.unassignReason(of: "B"), .differed)
        XCTAssertNil(store.rocketOfBoard("C"), "its rocket is not there")
        XCTAssertNil(store.lastRocket(of: "C"))
        XCTAssertNil(store.unassignReason(of: "C"))
    }

    // MARK: - The rest of the store

    func testTheRocketsOwnFileHasTheSayAboutItsNameAndRecovery() throws {
        let r = try rocket("Atlas") { $0.mainRateFps = 20 }
        try record(r, "A", readAt: 100) { $0.name = "Old name"; $0.mainRateFps = 8 }
        map(["A": r])
        XCTAssertEqual(open().settings(of: r)?.name, "Atlas")
        XCTAssertEqual(open().settings(of: r)?.mainRateFps, 20)
    }

    private func magCal(on board: String, at seconds: Double, x: Int16) -> MagCalData {
        MagCalData(offsetX: x, offsetY: 0, offsetZ: 0, fieldR_uT: 48, residualUT: 1, calibratedOnUnitID: board,
                   calibratedAt: Date(timeIntervalSinceReferenceDate: seconds))
    }

    private func sensorCal(on board: String, at seconds: Double, x: Int16) -> SensorCalData {
        SensorCalData(gyroX: x, gyroY: 0, gyroZ: 0, hgX: 0, hgY: 0, hgZ: 0, calibratedOnUnitID: board,
                      calibratedAt: Date(timeIntervalSinceReferenceDate: seconds))
    }

    /// Whichever record it was in: copying settings copied it to other boards'.
    /// The magnetometer's goes with the rocket of that record.
    func testTheNewestCalibrationGoesToTheBoardItWasMadeOn() throws {
        let r = try rocket("R"), s = try rocket("S")
        try record(r, "A", readAt: 900, mag: magCal(on: "A", at: 10, x: 1), sensor: sensorCal(on: "A", at: 40, x: 4))
        try record(s, "A", readAt: 100, mag: magCal(on: "A", at: 30, x: 3), sensor: sensorCal(on: "B", at: 5, x: 5))
        try record(s, "B", readAt: 100, mag: magCal(on: "A", at: 20, x: 2))
        try record(s, mag: magCal(on: "C", at: 1, x: 6), sensor: sensorCal(on: "", at: 99, x: 7))
        map(["A": r, "B": s])
        let store = open()
        for one in [store, open()] {
            XCTAssertEqual(one.calibrations(of: "A").mag?.offsetX, 3)
            XCTAssertEqual(one.calibrations(of: "A").mag?.rocketId, s, "not the one it is in now")
            XCTAssertEqual(one.calibrations(of: "A").sensor?.gyroX, 4)
            XCTAssertNil(one.calibrations(of: "B").mag, "not its own")
            XCTAssertEqual(one.calibrations(of: "B").sensor?.gyroX, 5)
            XCTAssertEqual(one.calibrations(of: "C").mag?.offsetX, 6, "in no rocket, and still kept")
            XCTAssertEqual(one.calibrations(of: "C").mag?.rocketId, s)
            XCTAssertNil(one.rocketOfBoard("C"))
            XCTAssertEqual(Set(one.boards.keys), ["A", "B", "C"])
        }
    }

    func testTheOldActiveProfilesRocketIsTheActiveOne() throws {
        let r = try rocket("R")
        _ = try rocket("Another")
        let id = UUID()
        try record(r, "A", readAt: 100, id: id)
        map(["A": r])
        defaults.set(id.uuidString, forKey: "activeRocketProfileId")
        XCTAssertEqual(open().activeId, r)
        XCTAssertEqual(open().activeId, r, "its record is put away by now")
    }

    /// One start from the oldest profiles to a rocket with its board.
    func testAStoreFromBeforeRocketsIsConvertedInOneStart() throws {
        defaults.set(false, forKey: "rocketsMigratedV2")
        let id = UUID()
        let file = try record(nil, "A", updatedAt: 500, id: id, mag: magCal(on: "A", at: 10, x: 1)) {
            $0.name = "Atlas"
            $0.pidKp = 0.2
        }
        defaults.set(id.uuidString, forKey: "activeRocketProfileId")
        let store = open()
        for one in [store, open()] {
            XCTAssertEqual(one.rockets.map(\.name), ["Atlas"])
            XCTAssertEqual(one.rocketOfBoard("A"), id, "the rocket keeps the profile's id")
            XCTAssertEqual(one.owned(by: id), [.pid])
            XCTAssertEqual(one.owed(to: "A"), [])
            XCTAssertEqual(one.calibrations(of: "A").mag?.offsetX, 1)
            XCTAssertEqual(one.activeId, id)
        }
        XCTAssertNil(try filesOnDisk(in: directory)[file])
    }

    // MARK: - The files

    func testTheOldRecordsArePutAwayAndASecondStartChangesNothing() throws {
        let r = try rocket("R")
        let files = [try record(r, "A", readAt: 100) { $0.pidKp = 0.2 },
                     try record(r, "B", readAt: 200) { $0.pidKp = 0.3 },
                     try record(r) { $0.cameraType = 1 }]
        let contents = try filesOnDisk(in: directory)
        map(["A": r, "B": r])

        let store = open()
        let after = try filesOnDisk(in: directory)
        XCTAssertEqual(Set(after.keys), Set(files.map { "Before 2026-12-22/" + $0 }
            + ["Rockets/\(r.uuidString).json", "RocketSettings/\(r.uuidString).json", "Boards.json"]))
        for file in files {
            XCTAssertEqual(after["Before 2026-12-22/" + file], contents[file], "as it was")
        }

        let again = open()
        XCTAssertEqual(try filesOnDisk(in: directory), after)
        XCTAssertEqual(again.profiles, store.profiles)
        XCTAssertEqual(again.boards, store.boards)
    }

    /// A phone goes back to an older build for a while. That finds its rockets
    /// and no records, and keeps new ones for what it does.
    func testWhatAnOlderBuildAddsLaterIsConvertedToo() throws {
        let r = try rocket("R")
        try record(r, "A", readAt: 100) { $0.pidKp = 0.2 }
        map(["A": r])
        _ = open()

        let s = try rocket("S")
        try record(s, "NEW", readAt: 300) { $0.cameraType = 1 }
        try record(r, "ADDED", readAt: 300) { $0.pidKp = 0.9 }
        try record(s, "A", readAt: 300) { $0.cameraType = 1 }
        map(["A": s, "NEW": s, "ADDED": r])
        let store = open()
        XCTAssertEqual(store.owned(by: s), [.camera])
        XCTAssertEqual(store.rocketOfBoard("NEW"), s)
        XCTAssertNil(store.rocketOfBoard("ADDED"), "a rocket that has its settings is not converted again")
        XCTAssertEqual(store.lastRocket(of: "ADDED"), r)
        XCTAssertNil(store.unassignReason(of: "ADDED"))
        XCTAssertEqual(store.settings(of: r)?.pidKp, 0.2)
        XCTAssertNil(store.rocketOfBoard("A"), "read as another rocket's there")
        XCTAssertEqual(store.lastRocket(of: "A"), s)
        XCTAssertNil(store.unassignReason(of: "A"))
        XCTAssertEqual(store.owed(to: "A"), [])
    }

    /// The board may hold the other rocket's settings by now. So it is in no
    /// rocket until somebody says which, and those of the rocket it was in stay
    /// as they are. That is once: the older build's record is put away.
    func testABoardMovedByAnOlderBuildIsAskedAbout() throws {
        let r = try rocket("R"), s = try rocket("S")
        try record(r, "A", readAt: 100) { $0.pidKp = 0.2 }
        try record(s, "B", readAt: 100) { $0.pidKp = 0.3 }
        map(["A": r, "B": s])
        let before = open()
        before.saveMagCal(magCal(on: "A", at: 10, x: 1), for: "A")
        before.edit(r) { $0.cameraType = 1 }
        XCTAssertEqual(before.owed(to: "A"), [.camera])

        try record(s, "A", readAt: 300) { $0.pidKp = 0.9 }
        map(["A": s, "B": s])
        let store = open()
        XCTAssertNil(store.rocketOfBoard("A"))
        XCTAssertEqual(store.lastRocket(of: "A"), s)
        XCTAssertEqual(store.owed(to: "A"), [])
        XCTAssertEqual(store.calibrations(of: "A").mag?.offsetX, 1)
        XCTAssertEqual(store.settings(of: r), before.settings(of: r))
        XCTAssertEqual(store.settings(of: s)?.pidKp, 0.3)
        XCTAssertEqual(store.rocketOfBoard("B"), s)

        store.moveBoard("A", to: r)
        for _ in 0..<2 { XCTAssertEqual(open().rocketOfBoard("A"), r) }
    }

    /// The older build's map stays as that left it. It says nothing of a board
    /// moved since, and nor does a record of a rocket it does not name for the
    /// board.
    func testAnOldMapThatWasLeftBehindMovesNoBoard() throws {
        let r = try rocket("R"), s = try rocket("S")
        try record(r, "A", readAt: 100) { $0.pidKp = 0.2 }
        map(["A": r])
        open().moveBoard("A", to: s)
        for _ in 0..<2 { XCTAssertEqual(open().rocketOfBoard("A"), s) }

        try record(r, "A", readAt: 300)
        map(["A": s])
        XCTAssertEqual(open().rocketOfBoard("A"), s)
    }

    // MARK: - A board that was forgotten

    /// My Devices has a record of these boards.
    private func myDevices(_ boards: String...) {
        let known = KnownDeviceStore(defaults: defaults)
        boards.forEach(known.markProvisioned)
    }

    /// Forget in an older build left the board in its rocket, where no screen
    /// lists it now. It leaves, with that rocket as its last; the rocket keeps
    /// the settings it has from it, and nothing waits for it.
    func testAForgottenBoardLeavesItsRocketWhichKeepsItsSettings() throws {
        let atlas = try rocket("Atlas"), borealis = try rocket("Borealis")
        try record(atlas, "GONE", readAt: 100) { $0.pidKp = 0.2 }
        try record(atlas, "IN USE", readAt: 200) { $0.pidKp = 0.2 }
        try record(borealis, "LOST", readAt: 100) { $0.pyro1Enabled = true }
        map(["GONE": atlas, "IN USE": atlas, "LOST": borealis])
        myDevices("IN USE")
        for start in 1...2 {
            let store = open()
            XCTAssertEqual(store.boards(in: atlas), ["IN USE"], "start \(start)")
            XCTAssertEqual(store.boards(in: borealis), [], "start \(start)")
            XCTAssertEqual(store.owned(by: atlas), [.pid])
            XCTAssertEqual(store.owned(by: borealis), [.pyro])
            XCTAssertEqual(store.lastRocket(of: "GONE"), atlas)
            XCTAssertEqual(store.lastRocket(of: "LOST"), borealis)
            XCTAssertNil(store.unassignReason(of: "GONE"), "its settings did not differ")
            store.edit(atlas) { $0.pidKp = 0.2 + Float(start) / 10 }
            XCTAssertEqual(store.owed(to: "IN USE"), [.pid])
            XCTAssertEqual(store.owed(to: "GONE"), [])
        }
    }

    /// The rocket goes by the board in use: a forgotten one's settings, a pyro
    /// channel that is on included, do not become the rocket's and put the board
    /// in use out of it.
    func testAForgottenBoardsPyroChannelsDoNotPutOutTheBoardInUse() throws {
        let atlas = try rocket("Atlas")
        try record(atlas, "GONE", readAt: 900) { $0.pyro1Enabled = true; $0.pidKp = 0.9 }
        try record(atlas, "IN USE", readAt: 200) { $0.pidKp = 0.2 }
        map(["GONE": atlas, "IN USE": atlas])
        myDevices("IN USE")
        let store = open()
        XCTAssertEqual(store.boards(in: atlas), ["IN USE"])
        XCTAssertEqual(store.settings(of: atlas)?.pidKp, 0.2)
        XCTAssertEqual(store.settings(of: atlas)?.pyro1Enabled, false)
        XCTAssertEqual(store.owned(by: atlas), [.pid])
        XCTAssertNil(store.unassignReason(of: "IN USE"))
    }

    /// An older build that is run in between forgets a board of this build's
    /// store the same way.
    func testABoardForgottenByAnOlderBuildSinceLeavesItsRocket() throws {
        let atlas = try rocket("Atlas")
        try record(atlas, "A", readAt: 100) { $0.pidKp = 0.2 }
        map(["A": atlas])
        myDevices("A")
        XCTAssertEqual(open().boards(in: atlas), ["A"])
        let known = KnownDeviceStore(defaults: defaults)
        known.markProvisioned("B")
        known.forget("A")
        let store = open()
        XCTAssertEqual(store.boards(in: atlas), [])
        XCTAssertEqual(store.lastRocket(of: "A"), atlas)
        XCTAssertEqual(store.settings(of: atlas)?.pidKp, 0.2)
    }

    /// A list that is not there or cannot be read says nothing of any board. One
    /// with the hardware IDs from before it does not either of those: they may
    /// not be taken over yet.
    func testOnlyAListThatIsReadTakesABoardOut() throws {
        let atlas = try rocket("Atlas")
        try record(atlas, "A", readAt: 100) { $0.pidKp = 0.2 }
        map(["A": atlas])
        XCTAssertEqual(open().boards(in: atlas), ["A"], "no list")
        defaults.set(Data("not a list".utf8), forKey: "knownDevices.v1")
        XCTAssertEqual(open().boards(in: atlas), ["A"], "one that cannot be read")
        myDevices("B")
        defaults.set(["A"], forKey: "knownDeviceIDs")
        XCTAssertEqual(open().boards(in: atlas), ["A"], "it is in the older one")
        defaults.removeObject(forKey: "knownDeviceIDs")
        XCTAssertEqual(open().boards(in: atlas), [])
    }

    // MARK: - The rest

    /// The record is left where it is: another build may read it.
    func testACorruptRecordIsSkippedAndLeft() throws {
        let r = try rocket("R"), s = try rocket("S")
        let bad = "\(UUID().uuidString).json"
        try Data("not json".utf8).write(to: directory.appendingPathComponent(bad))
        try record(s, "B", readAt: 100) { $0.pidKp = 0.2 }
        map(["A": r, "B": s])
        for store in [open(), open()] {
            XCTAssertEqual(store.owned(by: r), [])
            XCTAssertEqual(store.rocketOfBoard("A"), r, "without a record: read at its next connect")
            XCTAssertEqual(store.owned(by: s), [.pid])
            XCTAssertEqual(store.rocketOfBoard("B"), s)
        }
        XCTAssertEqual(try filesOnDisk(in: directory)[bad], Data("not json".utf8))
    }

    /// A rocket whose own file cannot be read is not there. Its records are no
    /// settings of any rocket then, and stay for the start that finds it.
    func testTheRecordsOfARocketThatIsNotThereStayUntilItIs() throws {
        let r = try rocket("R"), s = try rocket("S")
        let file = directory.appendingPathComponent("Rockets/\(r.uuidString).json")
        let readable = try Data(contentsOf: file)
        try Data("not json".utf8).write(to: file)
        let left = try record(r, "A", readAt: 100, mag: magCal(on: "A", at: 10, x: 1)) { $0.pidKp = 0.2 }
        let converted = try record(s, "B", readAt: 100) { $0.pidKp = 0.3 }
        map(["A": r, "B": s])

        XCTAssertEqual(open().rockets.map(\.name), ["S"])
        let files = try filesOnDisk(in: directory)
        XCTAssertNotNil(files[left])
        XCTAssertNil(files[converted])
        XCTAssertNil(open().rocketOfBoard("A"))
        XCTAssertEqual(open().calibrations(of: "A").mag?.offsetX, 1, "the board's, wherever it is")
        XCTAssertEqual(try filesOnDisk(in: directory), files, "another start changes nothing")

        try readable.write(to: file)
        let store = open()
        XCTAssertEqual(store.settings(of: r)?.pidKp, 0.2)
        XCTAssertEqual(store.owned(by: r), [.pid])
        XCTAssertEqual(store.settings(of: s)?.pidKp, 0.3)
        XCTAssertNil(try filesOnDisk(in: directory)[left])
    }

    /// A settings file that could not be written is written at the next change.
    func testWhatTheConversionCouldNotWriteIsWrittenAtTheNextChange() throws {
        let r = try rocket("R")
        try record(r, "A", readAt: 100) { $0.pidKp = 0.2 }
        map(["A": r])
        let settings = directory.appendingPathComponent("RocketSettings")
        try FileManager.default.createDirectory(at: settings, withIntermediateDirectories: true)
        try FileManager.default.setAttributes([.posixPermissions: 0o500], ofItemAtPath: settings.path)
        let store = open()
        try FileManager.default.setAttributes([.posixPermissions: 0o700], ofItemAtPath: settings.path)
        XCTAssertNil(try filesOnDisk(in: directory)["RocketSettings/\(r.uuidString).json"])
        XCTAssertTrue(store.changesUnsaved)

        store.saveMagCal(magCal(on: "A", at: 10, x: 1), for: "A")
        XCTAssertNotNil(try filesOnDisk(in: directory)["RocketSettings/\(r.uuidString).json"])
        XCTAssertEqual(open().settings(of: r)?.pidKp, 0.2)
        XCTAssertEqual(open().rocketOfBoard("A"), r)
    }

    /// The store says so from its start, with no board in the rocket either.
    func testAConversionThatCouldNotBeWrittenIsSaid() throws {
        let r = try rocket("R")
        try record(r) { $0.pidKp = 0.2 }
        let settings = directory.appendingPathComponent("RocketSettings")
        try FileManager.default.createDirectory(at: settings, withIntermediateDirectories: true)
        try FileManager.default.setAttributes([.posixPermissions: 0o500], ofItemAtPath: settings.path)
        let store = open()
        try FileManager.default.setAttributes([.posixPermissions: 0o700], ofItemAtPath: settings.path)
        XCTAssertTrue(store.changesUnsaved)
        XCTAssertEqual(store.settings(of: r)?.pidKp, 0.2)

        store.saveAgain()
        XCTAssertFalse(store.changesUnsaved)
        XCTAssertFalse(open().changesUnsaved)
        XCTAssertEqual(open().settings(of: r)?.pidKp, 0.2)
    }

    /// An older build's records are put away only once what they became is
    /// written.
    func testOldRecordsStayUntilTheNewFilesAreWritten() throws {
        let r = try rocket("R")
        let old = try record(r, "A", readAt: 100, mag: magCal(on: "A", at: 10, x: 1)) { $0.pidKp = 0.2 }
        map(["A": r])
        let settings = directory.appendingPathComponent("RocketSettings")
        try FileManager.default.createDirectory(at: settings, withIntermediateDirectories: true)
        try FileManager.default.setAttributes([.posixPermissions: 0o500], ofItemAtPath: settings.path)
        XCTAssertEqual(open().settings(of: r)?.pidKp, 0.2)
        XCTAssertNotNil(try filesOnDisk(in: directory)[old])
        try FileManager.default.setAttributes([.posixPermissions: 0o700], ofItemAtPath: settings.path)

        // Nor when only the boards could not be written. The rocket has its
        // settings then, so its board is asked about; nothing is lost.
        let boards = directory.appendingPathComponent("Boards.json")
        try? FileManager.default.removeItem(at: boards)
        try FileManager.default.createDirectory(at: boards, withIntermediateDirectories: true)
        XCTAssertEqual(open().rocketOfBoard("A"), r)
        XCTAssertNotNil(try filesOnDisk(in: directory)[old])
        try FileManager.default.removeItem(at: boards)

        for store in [open(), open()] {
            XCTAssertEqual(store.settings(of: r)?.pidKp, 0.2)
            XCTAssertEqual(store.owned(by: r), [.pid])
            XCTAssertNil(store.rocketOfBoard("A"))
            XCTAssertEqual(store.lastRocket(of: "A"), r)
            XCTAssertEqual(store.calibrations(of: "A").mag?.offsetX, 1)
            XCTAssertNil(try filesOnDisk(in: directory)[old])
        }
    }

    /// No room for the files of one folder, or room again.
    private func folder(_ name: String, isFull: Bool) throws {
        let folder = directory.appendingPathComponent(name)
        try FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
        try FileManager.default.setAttributes([.posixPermissions: isFull ? 0o500 : 0o700], ofItemAtPath: folder.path)
    }

    /// Nothing is written of a board whose rocket's settings could not be, and
    /// it is sent nothing. A boards file would have the next start convert the
    /// rocket as one without boards, and its starting settings go before the
    /// board's then.
    func testNoBoardIsSavedBeforeItsRocketsSettings() throws {
        let r = try rocket("R")
        try record(r, "A", readAt: 100, queue: [.pid]) { $0.pidKp = 0.2 }
        try record(r) { $0.pidKp = 0.3 }
        map(["A": r])
        try folder("RocketSettings", isFull: true)
        XCTAssertTrue(open().boardsUnsaved)
        XCTAssertNil(try filesOnDisk(in: directory)["Boards.json"])

        try folder("RocketSettings", isFull: false)
        let store = open()
        XCTAssertFalse(store.boardsUnsaved)
        XCTAssertEqual(store.settings(of: r)?.pidKp, 0.2)
        XCTAssertEqual(store.rocketOfBoard("A"), r)
        XCTAssertEqual(store.owed(to: "A"), [.pid])
    }

    /// There is room again while the app runs. The old records go then: at the
    /// next start they would say that an older build had put the board there.
    func testTheOldRecordsArePutAwayAsSoonAsAllIsWritten() throws {
        let r = try rocket("R"), s = try rocket("S")
        let old = try record(r, "A", readAt: 100) { $0.pidKp = 0.2 }
        map(["A": r])
        try folder("RocketSettings", isFull: true)
        let store = open()
        XCTAssertNotNil(try filesOnDisk(in: directory)[old])

        try folder("RocketSettings", isFull: false)
        store.saveAgain()
        XCTAssertNil(try filesOnDisk(in: directory)[old])
        store.moveBoard("A", to: s)
        XCTAssertEqual(open().rocketOfBoard("A"), s)
    }

    /// The file of a rocket that an old profile became could not be written. It
    /// is said and tried again, and the profile stays until then.
    func testARocketFromAnOldProfileThatCouldNotBeWrittenIsWrittenLater() throws {
        defaults.set(false, forKey: "rocketsMigratedV2")
        let old = try record(nil, "A") {
            $0.name = "Atlas"
            $0.pidKp = 0.2
        }
        try folder("Rockets", isFull: true)
        let store = open()
        XCTAssertTrue(store.changesUnsaved)
        XCTAssertNotNil(try filesOnDisk(in: directory)[old])

        try folder("Rockets", isFull: false)
        store.saveAgain()
        XCTAssertFalse(store.changesUnsaved)
        XCTAssertNil(try filesOnDisk(in: directory)[old])
        XCTAssertEqual(open().rockets.map(\.name), ["Atlas"])
    }
}
