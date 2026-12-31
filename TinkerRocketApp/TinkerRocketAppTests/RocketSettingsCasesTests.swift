import XCTest
@testable import TinkerRocketApp

/// The shared cases of a board's settings (docs/plans/rockets-and-devices.md,
/// "Shared cases"): which rocket a board is in, what is read from it, sent to
/// it and shown, played step by step against the real store (files in a
/// temporary folder), the real syncer and a real BLEDevice that is fed the out
/// computer's JSON. The Android suite plays the same file
/// (RocketSettingsCasesTest.kt).
///
/// Everything is compared after every step, not only what the case names: a
/// step's `expect` is what changes, and the rest must be as it was. The file's
/// own `_comment` describes the steps.
@MainActor
final class RocketSettingsCasesTests: XCTestCase {

    private static let sharedCases: URL = {
        var url = URL(fileURLWithPath: #filePath)
        url.deleteLastPathComponent()   // RocketSettingsCasesTests.swift
        url.deleteLastPathComponent()   // TinkerRocketAppTests
        url.deleteLastPathComponent()   // TinkerRocketApp
        return url.appendingPathComponent("tests_cpp/fixtures/app_behavior/rocket_settings_sync.json")
    }()

    func testTheSharedCases() throws {
        let played = try play(Self.sharedCases)
        XCTAssertGreaterThanOrEqual(played, 88, "the fixture lost its cases")
    }

    /// Any other file in the format, such as a long random run of the
    /// simulation: `TEST_RUNNER_ROCKET_SETTINGS_CASES=/its/path xcodebuild test`.
    /// Without one there is nothing to play.
    func testTheCasesOfTheEnvironment() throws {
        guard let path = ProcessInfo.processInfo.environment["ROCKET_SETTINGS_CASES"] else { return }
        let played = try play(URL(fileURLWithPath: path))
        XCTAssertGreaterThan(played, 0, "no cases in \(path)")
    }

    /// Plays every case and returns how many. A case stops at its first step
    /// that differs: what follows would only repeat it.
    private func play(_ url: URL) throws -> Int {
        let file = try CasesFile(url)
        var steps = 0
        var failures: [String] = []
        for one in file.cases {
            autoreleasepool {
                let player = CasePlayer(file)
                if let failure = player.play(one) { failures.append(failure) }
                steps += player.stepsPlayed
            }
        }
        print("\(url.lastPathComponent): \(file.cases.count) cases, \(steps) steps, \(failures.count) failed")
        for failure in failures.prefix(25) { XCTFail(failure) }
        XCTAssertTrue(failures.isEmpty, "\(failures.count) of \(file.cases.count) cases failed")
        return file.cases.count
    }
}

// MARK: - The file

private typealias JSON = [String: Any]

private struct CasesFile {
    struct Case {
        let name: String
        let steps: [JSON]
    }
    struct Board {
        let unitID: String
        let family: BoardFamily
        let identity: Data
    }

    let cases: [Case]
    let boards: [String: Board]
    let telemetry: [String: Data]
    let frames: [String: Data]
    /// Group, then the content's key, then its fields in the settings file.
    private let values: [String: [String: JSON]]

    init(_ url: URL) throws {
        let file = try XCTUnwrap(try JSONSerialization.jsonObject(with: Data(contentsOf: url)) as? JSON)
        func data(_ any: Any?) throws -> Data { try JSONSerialization.data(withJSONObject: XCTUnwrap(any)) }
        cases = try XCTUnwrap(file["cases"] as? [JSON]).map {
            Case(name: try XCTUnwrap($0["name"] as? String), steps: try XCTUnwrap($0["steps"] as? [JSON]))
        }
        boards = try XCTUnwrap(file["boards"] as? [String: JSON]).mapValues {
            Board(unitID: try XCTUnwrap($0["unitID"] as? String),
                  family: try XCTUnwrap(["beetle": .beetle, "mantis": .mantis][$0["family"] as? String ?? ""]),
                  identity: try data($0["identity"]))
        }
        telemetry = try XCTUnwrap(file["telemetry"] as? [String: JSON]).mapValues { try data($0) }
        frames = try XCTUnwrap(file["frames"] as? [String: JSON]).mapValues { try data($0) }
        values = try XCTUnwrap(file["values"] as? [String: [String: JSON]])
    }

    func fields(_ group: ConfigGroup, _ key: String) -> JSON {
        guard let fields = values[group.rawValue]?[key] else { fatalError("no value \(key) of \(group.rawValue)") }
        return fields
    }

    /// The factory default's key: `D` for every part.
    func defaultKey(_ group: ConfigGroup) -> String {
        values[group.rawValue]?["D/D"] == nil ? "D" : "D/D"
    }
}

// MARK: - One case

@MainActor
private final class CasePlayer {
    private struct Difference: Error { let text: String }

    private struct Write {
        let group: ConfigGroup
        let payload: Data
    }

    private struct ExpectedBoard: Equatable {
        var rocket = "none"
        var last = "none"
        var owed: [String] = []
    }

    private struct ExpectedRocket {
        var owned: Set<ConfigGroup> = []
        var keys: [ConfigGroup: String]
        /// The settings the app holds when they were last found right.
        var checked: RocketProfile?
    }

    private let file: CasesFile
    private let directory = FileManager.default.temporaryDirectory
        .appendingPathComponent("RocketSettingsCases-\(UUID().uuidString)", isDirectory: true)
    private let suite = "RocketSettingsCases"
    private let defaults: UserDefaults
    private(set) var stepsPlayed = 0

    private var store: RocketProfileStore!
    private var syncer: ActiveRocketSyncer!
    private var device: BLEDevice?
    private var board: CasesFile.Board?
    private var held = false
    /// What the boards' connections left open, as the fleet keeps it.
    private var leftOpen = LeftOpenSettings()
    /// The app's clock: it goes on only in a "pass" step.
    private var now = Date(timeIntervalSinceReferenceDate: 800_000_000)
    /// The board's last telemetry frame.
    private var telemetry: Data?
    /// The settings written on this connection.
    private var writes: [Write] = []
    /// How many commands of this connection the case has a number for: the
    /// settings, and those of a "command" step.
    private var numbered = 0
    /// The commands the board has not answered yet, oldest first: each one's
    /// number, nil for one that has none.
    private var unanswered: [Int?] = []
    /// How many times the app has asked for the readback on this connection.
    private var asks = 0

    /// The app's id of each of the case's rockets.
    private var rocketIds: [String: UUID] = [:]
    private var expectedState = "idle"
    private var expectedBoards: [String: ExpectedBoard] = [:]
    private var expectedRockets: [String: ExpectedRocket] = [:]

    init(_ file: CasesFile) {
        self.file = file
        defaults = UserDefaults(suiteName: suite)!
        defaults.removePersistentDomain(forName: suite)
        startApp()
    }

    deinit {
        try? FileManager.default.removeItem(at: directory)
        defaults.removePersistentDomain(forName: suite)
    }

    /// The first step that differs, and in what. nil: the case holds.
    func play(_ one: CasesFile.Case) -> String? {
        for (index, step) in one.steps.enumerated() {
            stepsPlayed += 1
            // A connection counts its writes from 1.
            let isNew = step["do"] as? String == "connect"
            let before = isNew ? (writes: 0, asks: 0) : (writes: writes.count, asks: asks)
            do {
                try take(step)
                settleMainQueue()
                expect(step["expect"] as? JSON ?? [:])
                try compare(sent: Array(writes.dropFirst(before.writes)), asks: asks - before.asks,
                            step["expect"] as? JSON ?? [:])
            } catch {
                let what = (error as? Difference)?.text ?? "\(error)"
                return "\"\(one.name)\", step \(index + 1) of \(one.steps.count), \(describe(step)): \(what)"
            }
        }
        return nil
    }

    private func describe(_ step: JSON) -> String {
        let details = step.filter { $0.key != "do" && $0.key != "expect" && $0.key != "records" }
            .sorted { $0.key < $1.key }.map { "\($0.key) \($0.value)" }
        return ([step["do"] as? String ?? "?"] + details).joined(separator: " ")
            .replacingOccurrences(of: "\n", with: "")
    }

    // MARK: Steps

    private func startApp() {
        let family = Dictionary(uniqueKeysWithValues: file.boards.values.map { ($0.unitID, $0.family) })
        store = RocketProfileStore(directory: directory, defaults: defaults, boardFamily: { family[$0] })
        syncer = ActiveRocketSyncer()
        syncer.settingsHold = { [unowned self] _ in held }
        leftOpen = LeftOpenSettings()
    }

    private func take(_ step: JSON) throws {
        func text(_ key: String) throws -> String { try XCTUnwrap(step[key] as? String) }
        func rocket(_ key: String = "rocket") throws -> UUID { try XCTUnwrap(rocketIds[try text(key)]) }
        func unitID() throws -> String { try XCTUnwrap(file.boards[try text("board")]).unitID }

        switch try text("do") {
        case "addRocket":
            rocketIds[try text("rocket")] = store.addRocket(name: try text("rocket")).id
        case "deleteRocket":
            store.deleteRocket(try rocket())
        case "duplicateRocket":
            rocketIds[try text("copy")] = try XCTUnwrap(store.duplicateRocket(try rocket())).id
        case "move":
            store.moveBoard(try unitID(), to: try rocket())
        case "unassign":
            store.unassignBoard(try unitID())
        case "edit":
            let id = try rocket()
            let group = try XCTUnwrap(ConfigGroup(rawValue: try text("group")))
            let own = ConfigGroup.parse(step["own"] as? [String] ?? [])
            let edited = try settings(try XCTUnwrap(store.settings(of: id)),
                                      with: [file.fields(group, try text("value"))])
            store.edit(id, own: Set(own)) { $0 = edited }
        case "sendAll":
            syncer.sendAllSettings()
            device?.settingsLink.calibrationsSynced = true
        case "connect":
            connect(try XCTUnwrap(file.boards[try text("board")]), hold: step["hold"] as? Bool ?? false)
        case "identity":
            device?.parseTelemetryData(board?.identity)
        case "telemetry":
            telemetry = try XCTUnwrap(file.telemetry[try text("power")])
            device?.parseTelemetryData(telemetry)
        case "frames":
            for frame in try XCTUnwrap(step["frames"] as? [String]) {
                device?.parseTelemetryData(try XCTUnwrap(file.frames[frame]))
            }
        case "command":
            device?.sendRawCommand(UInt8(try XCTUnwrap(step["id"] as? Int)), payload: Data([1]))
        case "ack":
            let write = try XCTUnwrap(step["write"] as? Int)
            let failed = step["failed"] as? Bool ?? false
            guard let device, unanswered.contains(write) else { throw Difference(text: "no write \(write) to answer") }
            while let next = unanswered.first, unanswered.contains(write) || next == nil {
                unanswered.removeFirst()
                device.commandWriteAnswered(failed: failed && next == write)
            }
        case "pass":
            let silent = step["silent"] as? Bool ?? false
            let ms = try XCTUnwrap(step["ms"] as? Int)
            guard ms > 0, ms % 1250 == 0 else { throw Difference(text: "\(ms) ms is no whole number of steps") }
            for _ in 0..<(ms / 1250) {
                now += 1.25
                if !silent, let telemetry { device?.parseTelemetryData(telemetry) }
                settleMainQueue()
            }
        case "hold":
            held = try XCTUnwrap(step["on"] as? Bool)
            syncer.refresh()
        case "download":
            device?.isDownloading = try XCTUnwrap(step["on"] as? Bool)
        case "answer":
            guard syncer.pyroQuestion != nil else { throw Difference(text: "nothing is asked") }
            syncer.answerPyro(keepBoards: try text("keep") == "board")
        case "disconnect":
            device?.onDisconnect()
            syncer.detach()
            device = nil
        case "restart":
            startApp()
        case "olderBuild":
            try leaveOlderBuild(step)
            startApp()
        case let other:
            throw Difference(text: "unknown step \(other)")
        }
    }

    private func connect(_ board: CasesFile.Board, hold: Bool) {
        self.board = board
        held = hold
        telemetry = nil
        writes = []
        numbered = 0
        unanswered = []
        asks = 0
        let device = BLEDevice(peripheral: nil, name: "TR-R-Board")
        device.nowProvider = { [weak self] in self?.now ?? .distantPast }
        device.leftOpenSettings = leftOpen
        // Calibrations are not in the cases, and their commands would take the
        // board's time.
        device.readsCalibration = false
        device.settingsLink.calibrationsSynced = true
        device.tapAnswersWrites = false
        device.commandTap = { [weak self] command, payload in
            guard let self else { return }
            let group = ConfigGroup.ofCommand[command]
            if let group { writes.append(Write(group: group, payload: payload)) }
            if command == 20 { asks += 1 }
            let hasNumber = group != nil || command == 24 || command == 35
            if hasNumber { numbered += 1 }
            unanswered.append(hasNumber ? numbered : nil)
        }
        device.isConnected = true
        self.device = device
        syncer.attach(device: device, store: store)
    }

    /// The files the build before one-settings-per-rocket left: a record per
    /// board and rocket, the rockets, and its board map and migration marks.
    private func leaveOlderBuild(_ step: JSON) throws {
        func seconds(_ any: Any?) -> TimeInterval? { (any as? NSNumber)?.doubleValue }
        try? FileManager.default.removeItem(at: directory)
        let rocketsDir = directory.appendingPathComponent("Rockets", isDirectory: true)
        try FileManager.default.createDirectory(at: rocketsDir, withIntermediateDirectories: true)
        for name in try XCTUnwrap(step["rockets"] as? [String]) {
            let rocket = Rocket(name: name)
            rocketIds[name] = rocket.id
            try JSONEncoder().encode(rocket)
                .write(to: rocketsDir.appendingPathComponent("\(rocket.id.uuidString).json"))
        }
        let records = try XCTUnwrap(step["records"] as? [JSON])
        for record in records {
            let id = try XCTUnwrap(record["id"] as? String)
            var json = try self.json(RocketProfile.makeDefault(name: try XCTUnwrap(record["name"] as? String)))
            json["ownedGroups"] = nil
            json["id"] = id
            json["rocketId"] = rocketIds[try XCTUnwrap(record["rocket"] as? String)]?.uuidString
            json["lastUsedUnitID"] = (record["board"] as? String).flatMap { file.boards[$0]?.unitID }
            json["pendingGroups"] = record["queue"]
            json["boardReadAt"] = seconds(record["readAt"])
            json["createdAt"] = 0
            json["updatedAt"] = seconds(record["updatedAt"])
            for (group, key) in try XCTUnwrap(record["values"] as? [String: String]) {
                json.merge(file.fields(try XCTUnwrap(ConfigGroup(rawValue: group)), key)) { $1 }
            }
            try JSONSerialization.data(withJSONObject: json, options: [.prettyPrinted, .sortedKeys])
                .write(to: directory.appendingPathComponent("\(id).json"))
        }
        defaults.removePersistentDomain(forName: suite)
        defaults.set(true, forKey: "rocketProfilesMigratedV1")
        defaults.set(true, forKey: "rocketsMigratedV2")
        defaults.set(records.first?["id"], forKey: "activeRocketProfileId")
        let map = try XCTUnwrap(step["map"] as? [String: String])
        defaults.set(Dictionary(uniqueKeysWithValues: try map.map {
            (try XCTUnwrap(file.boards[$0.key]).unitID, try XCTUnwrap(rocketIds[$0.value]).uuidString)
        }), forKey: "rocketOfBoard.v1")
    }

    // MARK: What it must be

    /// The step's `expect`, on top of what was so before it.
    private func expect(_ expect: JSON) {
        if let state = expect["state"] as? String { expectedState = state }
        for (name, change) in expect["boards"] as? [String: JSON] ?? [:] {
            var board = expectedBoards[name] ?? ExpectedBoard()
            if let rocket = change["rocket"] as? String { board.rocket = rocket }
            if let last = change["last"] as? String { board.last = last }
            if let owed = change["owed"] as? [String] { board.owed = owed }
            expectedBoards[name] = board
        }
        for (name, change) in expect["rockets"] as? JSON ?? [:] {
            guard let change = change as? JSON else {   // "deleted"
                expectedRockets[name] = nil
                continue
            }
            var rocket = expectedRockets[name] ?? ExpectedRocket(
                keys: Dictionary(uniqueKeysWithValues: ConfigGroup.allCases.map { ($0, file.defaultKey($0)) }))
            rocket.owned.formUnion(ConfigGroup.parse(change["own"] as? [String] ?? []))
            for (group, key) in change["set"] as? [String: String] ?? [:] {
                rocket.keys[ConfigGroup(rawValue: group)!] = key
            }
            rocket.checked = nil
            expectedRockets[name] = rocket
        }
    }

    private func compare(sent: [Write], asks: Int, _ expect: JSON) throws {
        var differs: [String] = []

        let groups = sent.map(\.group.rawValue)
        let expectedGroups = expect["sent"] as? [String] ?? []
        if groups != expectedGroups { differs.append("sent \(groups), expected \(expectedGroups)") }
        let expectedAsks = expect["asks"] as? Int ?? 0
        if asks != expectedAsks { differs.append("asked \(asks) times, expected \(expectedAsks)") }

        let state = try name(of: syncer.syncState)
        if state != expectedState { differs.append("state \(state), expected \(expectedState)") }

        for (name, board) in file.boards.sorted(by: { $0.key < $1.key }) {
            let is_ = ExpectedBoard(rocket: rocketName(store.rocketOfBoard(board.unitID)),
                                    last: rocketName(store.lastRocket(of: board.unitID)),
                                    owed: ConfigGroup.ordered(store.owed(to: board.unitID)).map(\.rawValue))
            let must = expectedBoards[name] ?? ExpectedBoard()
            if is_ != must { differs.append("board \(name) \(is_), expected \(must)") }
        }

        let rockets = Set(store.rockets.map { rocketName($0.id) })
        if rockets != Set(expectedRockets.keys) {
            differs.append("rockets \(rockets.sorted()), expected \(expectedRockets.keys.sorted())")
        }
        for (name, must) in expectedRockets.sorted(by: { $0.key < $1.key }) {
            guard let settings = store.settings(of: rocketIds[name]) else {
                differs.append("rocket \(name) has no settings")
                continue
            }
            if settings == must.checked { continue }
            if settings.owned != must.owned {
                differs.append("rocket \(name) owns \(ConfigGroup.ordered(settings.owned).map(\.rawValue)), "
                               + "expected \(ConfigGroup.ordered(must.owned).map(\.rawValue))")
            }
            let json = try self.json(settings)
            for group in ConfigGroup.allCases {
                for (field, value) in file.fields(group, must.keys[group]!).sorted(by: { $0.key < $1.key })
                where !same(json[field], value) {
                    differs.append("rocket \(name) \(field) \(json[field] ?? "missing"), expected \(value) "
                                   + "(\(group.rawValue) \(must.keys[group]!))")
                }
            }
            expectedRockets[name]?.checked = settings
        }

        // Each write carries the value the board's rocket has.
        if let must = board.flatMap({ board in expectedBoards.first { file.boards[$0.key]?.unitID == board.unitID } })
            .flatMap({ expectedRockets[$0.value.rocket] }) {
            let settings = try expectedSettings(must)
            for write in sent {
                let payload = payload(of: write.group, settings)
                if write.payload != payload {
                    differs.append("\(write.group.rawValue) sent as \(hex(write.payload)), expected \(hex(payload))")
                }
            }
        } else if !sent.isEmpty {
            differs.append("sent to a board in no rocket")
        }

        if !differs.isEmpty { throw Difference(text: differs.joined(separator: "; ")) }
    }

    private func rocketName(_ id: UUID?) -> String {
        guard let id else { return "none" }
        return rocketIds.first { $0.value == id }?.key ?? "unknown \(id)"
    }

    /// The state as the cases write it: with the groups its text names, and for
    /// a failure which one it is, by its whole text.
    private func name(of state: ActiveRocketSyncer.SyncState) throws -> String {
        func list(_ groups: [ConfigGroup]) -> String { groups.map(\.rawValue).joined(separator: ",") }
        switch state {
        case .idle: return "idle"
        case .reading: return "reading"
        case .otherBoard(let name): return "otherBoard:" + name
        case .needsRocket(let reason):
            switch reason {
            case nil: return "needsRocket"
            case .erased: return "needsRocket:erased"
            case .differed: return "needsRocket:differed"
            }
        case .waitingForPower(let groups): return "waitingForPower:" + list(groups)
        case .waitingInFlight(let groups): return "waitingInFlight:" + list(groups)
        case .waitingForDownload(let groups): return "waitingForDownload:" + list(groups)
        case .sending(let groups): return "sending:" + list(groups)
        case .confirmingPyro: return "confirming:PYRO"
        case .asksPyro: return "asks:PYRO"
        case .synced: return "synced"
        case .failed(ActiveRocketSyncer.heldText): return "failed:held"
        case .failed(let text): return failure(text)
        }
    }

    /// The values that a rocket would refuse in the cases, by what the app says
    /// of them.
    private static let refused: [String: ConfigGroup] = [
        "Servo not sent: Fin Travel must be at least 2°. Change it in the rocket's settings.": .servo,
        "PID gains not sent: Min Deflection must be below 0 and Max Deflection above 0, up to 90° each way. "
            + "Change it in the rocket's settings.": .pid,
        "Roll control not sent: Angle Gain must be above 0, up to 100. Change it in the rocket's settings.": .rollControl,
        "Roll profile not sent: each Angle must be within 720° either way. Change it in the rocket's settings.": .rollProfile,
        "Flight stabilization not sent: Max Fin must be above 0, up to 60°. "
            + "Change it in the rocket's settings.": .flightStabilization,
        "Pyro settings not sent: channel 2's trigger is outside what the rocket accepts. "
            + "Change it in the rocket's settings.": .pyro,
        "Pyro settings not sent: channel 3's trigger is outside what the rocket accepts. "
            + "Change it in the rocket's settings.": .pyro,
    ]

    /// Which failure it is, by its whole text: a refused value, or groups whose
    /// write failed.
    private func failure(_ text: String) -> String {
        if let group = Self.refused[text] { return "failed:refused:" + group.rawValue }
        let labels = text.replacingOccurrences(of: "The board did not take: ", with: "")
            .replacingOccurrences(of: ". They are sent again at the next connect, or with Send All Settings to Board.",
                                  with: "").components(separatedBy: ", ")
        let groups = ConfigGroup.allCases.filter { labels.contains($0.label) }
        let whole = "The board did not take: " + groups.map(\.label).joined(separator: ", ")
            + ". They are sent again at the next connect, or with Send All Settings to Board."
        return text == whole ? "failed:notTaken:" + groups.map(\.rawValue).joined(separator: ",") : "failed(\(text))"
    }

    // MARK: Values

    private func json<T: Encodable>(_ value: T) throws -> JSON {
        try XCTUnwrap(try JSONSerialization.jsonObject(with: JSONEncoder().encode(value)) as? JSON)
    }

    /// `settings` with `fields` of its file changed.
    private func settings(_ settings: RocketProfile, with fields: [JSON]) throws -> RocketProfile {
        var json = try self.json(settings)
        for one in fields { json.merge(one) { $1 } }
        return try JSONDecoder().decode(RocketProfile.self, from: JSONSerialization.data(withJSONObject: json))
    }

    private func expectedSettings(_ rocket: ExpectedRocket) throws -> RocketProfile {
        try settings(.makeDefault(name: ""), with: rocket.keys.map { file.fields($0.key, $0.value) })
    }

    /// What the app's own encoder makes of the group.
    private func payload(of group: ConfigGroup, _ settings: RocketProfile) -> Data {
        var made = Data()
        let probe = BLEDevice(peripheral: nil, name: "TR-R-Probe")
        probe.isConnected = true
        probe.tapAnswersWrites = false
        probe.commandTap = { command, payload in if ConfigGroup.ofCommand[command] == group { made = payload } }
        ActiveRocketSyncer.send(group, profile: settings, to: probe)
        return made
    }

    /// The same value of a settings file: numbers within 0.0001 (30.48 is not
    /// 30.5), and a waypoint's id is no value.
    private func same(_ a: Any?, _ b: Any?) -> Bool {
        switch (a, b) {
        case let (a as NSNumber, b as NSNumber):
            let isBool = CFGetTypeID(a) == CFBooleanGetTypeID()
            guard isBool == (CFGetTypeID(b) == CFBooleanGetTypeID()) else { return false }
            return isBool ? a.boolValue == b.boolValue : abs(a.doubleValue - b.doubleValue) <= 0.0001
        case let (a as [Any], b as [Any]):
            return a.count == b.count && zip(a, b).allSatisfy { same($0, $1) }
        case let (a as JSON, b as JSON):
            return Set(a.keys).union(b.keys).subtracting(["id"]).allSatisfy { same(a[$0], b[$0]) }
        default:
            return false
        }
    }

    private func hex(_ data: Data) -> String { data.map { String(format: "%02x", $0) }.joined() }
}
