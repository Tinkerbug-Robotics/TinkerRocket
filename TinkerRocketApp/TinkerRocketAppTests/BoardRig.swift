import CoreBluetooth
import XCTest
@testable import TinkerRocketApp

/// Let the main queue run: the syncer works at its next turn, and what that
/// changes asks for another.
@MainActor
func settleMainQueue(_ turns: Int = 6) {
    for _ in 0..<turns {
        var turned = false
        DispatchQueue.main.async { turned = true }
        while !turned { RunLoop.main.run(mode: .default, before: .distantFuture) }
    }
}

/// Every file under `directory`, by its path in it: to see that nothing was
/// written.
func filesOnDisk(in directory: URL) throws -> [String: Data] {
    var files: [String: Data] = [:]
    let paths = FileManager.default.enumerator(atPath: directory.path)?.allObjects as? [String] ?? []
    for path in paths {
        let url = directory.appendingPathComponent(path)
        guard !url.hasDirectoryPath, path.hasSuffix(".json") else { continue }
        files[path] = try Data(contentsOf: url)
    }
    return files
}

extension ConfigGroup {
    /// The group each config command writes.
    static let ofCommand: [UInt8: ConfigGroup] = [
        12: .servo, 13: .pid, 14: .servoEnable, 22: .gainSchedule, 31: .rollControl, 26: .rollProfile,
        65: .flightStabilization, 66: .finLayout, 33: .camera, 64: .imuOrient, 67: .imuRate, 79: .gnssLog,
        81: .antennaOffset, 88: .battery, 34: .pyro,
    ]
}

/// What a board's telemetry says of its flight computer.
enum BoardPower: String {
    case off = #"{"st":"INITIALIZATION","fs":0}"#
    case starting = #"{"st":"INITIALIZATION","fs":16,"bs":3}"#
    case on = #"{"st":"READY","fs":16}"#
    /// It ran, and has not been heard since: the out computer repeats the last.
    case stale = #"{"st":"READY","fs":16,"ds":1,"age":5000}"#
    case inFlight = #"{"st":"INFLIGHT","fs":17}"#
    /// In a simulated flight.
    case inSimulatedFlight = #"{"st":"INFLIGHT","fs":273}"#
}

extension BLEDevice {
    /// The reports of a board with factory settings, by their "type".
    private static let factoryReports: [String: [String: Any]] = [
        "config": ["sb1": 0, "shz": 333, "smn": 1000, "smx": 2000, "kp": 0.12, "ki": 0.01, "kd": 0.0, "pmn": -20.0,
                   "pmx": 20.0, "sen": true, "gs": true, "sensrc": "fc", "gssrc": "fc", "ac": false, "rdly": 0,
                   "rmspd": 0.0, "rcap": 60.0, "kpang": 2.0, "iwind": 200.0, "ge": false, "camt": 2, "irate": 0,
                   "irmax": 7680, "glog": 0, "antk": 0, "antx": 0, "anty": 0, "antz": 0, "antsrc": "fc"],
        "config_pyro": ["p1e": false, "p1m": 0, "p1v": 1.0, "p2e": false, "p2m": 0, "p2v": 100.0, "p3e": false,
                        "p3m": 0, "p3v": 0.0, "p4e": false, "p4m": 0, "p4v": 0.0, "src": "fc", "fnv": true,
                        "camt": 2, "camsrc": "fc"],
        "config_pyro_lim": ["p1te": 60, "p1h": 15.0, "p1c": 15.0, "p1ut": 0, "p1um": 10.0, "src": "fc"],
        "config_identity": ["un": "Board A", "nid": 5, "rid": 1, "dt": "R"],
        // Its battery type is not in `reportAll`: the tests that are about it
        // report it, to all others the board has firmware from before it.
        "config_region": ["lrg": 0, "lrs": 0, "lro": 0, "lra": false, "lrd": 0, "bty": -1],
        "imu_orient": ["code": 0, "mode": 0, "name": "+X", "set": 255],
        "config_servo": ["sb2": 0, "sb3": 0, "sb4": 0, "fmn": -60.0, "fmx": 60.0, "faz": [0.0, 90.0, 180.0, 270.0],
                         "frv": 0, "frrv": 0],
        "config_guid": ["gng": 5.0, "gma": 20.0, "gaf": 4.0, "gmf": 15.0, "gms": 15.0, "gcd": 0, "gtm": 0, "gte": 0.0,
                        "gtn": 0.0, "gta": 600.0, "gkp": 0.8, "gkd": 1.5, "glw": 0, "gen": false],
        "config_tilt": ["gtlb": 15.0, "gtlc": 20.0, "gfs": 0.0, "grd": 0.0, "gbt": 0.0, "gpl": 0.0],
        "config_roll": ["n": 0, "wp": [Any]()],
    ]

    /// One frame of the out computer, through the app's own parser.
    func receive(_ frame: String) { parseTelemetryData(frame.data(using: .utf8)) }

    /// The report of this type from a board with factory settings, but for
    /// `changes`; nil there leaves the key out.
    func receive(report type: String, _ changes: [String: Any?] = [:]) {
        var frame = Self.factoryReports[type]!
        frame["type"] = type
        for (key, value) in changes { frame[key] = value }
        parseTelemetryData(try! JSONSerialization.data(withJSONObject: frame))
    }
}

/// Takes a board's command writes in place of its CBPeripheral, for the tests
/// of the writes themselves, and answers each at the next main-queue turn.
@MainActor
final class StandInPeripheral: CommandPeripheral {
    let characteristic = CBMutableCharacteristic(type: CBUUID(string: "cba1d466-344c-4be3-ab3f-189f80dd7518"),
                                                 properties: .write, value: nil, permissions: .writeable)
    weak var device: BLEDevice?
    /// The commands whose write fails.
    var refused: Set<UInt8> = []
    /// Every frame written, in order.
    private(set) var written: [Data] = []

    nonisolated func writeValue(_ data: Data, for characteristic: CBCharacteristic, type: CBCharacteristicWriteType) {
        XCTAssertEqual(type, .withResponse)
        MainActor.assumeIsolated { take(data) }
    }

    private func take(_ data: Data) {
        written.append(data)
        let error = refused.contains(data[0]) ? CBATTError(.insufficientResources) : nil
        DispatchQueue.main.async { [self] in device?.didWrite(to: characteristic, error: error) }
    }

    func count(of command: UInt8) -> Int { written.filter { $0.first == command }.count }
}

/// A board and the app around it, for the tests of the settings sync: the real
/// store over files in a temporary folder, the real syncer, and a BLEDevice
/// that is fed what the board's out computer sends and notes what it is
/// written. The next main-queue turns are played after each step, and time
/// goes by only with `pass`, on the device's own clock.
@MainActor
final class BoardRig {
    let unitID: String
    let directory = FileManager.default.temporaryDirectory
        .appendingPathComponent("BoardRig-\(UUID().uuidString)", isDirectory: true)
    let defaults: UserDefaults
    /// Where the app hears that it is left, or comes back.
    let notifications = NotificationCenter()
    private let suite = "BoardRig-\(UUID().uuidString)"
    private(set) var store: RocketProfileStore!
    private(set) var syncer: ActiveRocketSyncer!
    /// The connection last made.
    private(set) var device: BLEDevice!
    /// Every command written on it, in order.
    private(set) var commands: [(command: UInt8, payload: Data)] = []
    /// A firmware update is holding the settings. Followed by a `refresh`.
    var held = false
    /// What the boards' connections left open, as the fleet keeps it.
    private var leftOpen = LeftOpenSettings()
    private(set) var now = Date(timeIntervalSinceReferenceDate: 800_000_000)
    /// The telemetry frame the board sent last on this connection.
    private var telemetry: String?

    init(unitID: String = "A1000001") {
        self.unitID = unitID
        defaults = UserDefaults(suiteName: suite)!
        openApp()
    }

    deinit {
        try? FileManager.default.removeItem(at: directory)
        defaults.removePersistentDomain(forName: suite)
    }

    /// The app is started: again, after `init`, which drops everything it only
    /// had in memory.
    func openApp() {
        store = RocketProfileStore(directory: directory, defaults: defaults, notifications: notifications)
        syncer = ActiveRocketSyncer()
        syncer.settingsHold = { [weak self] _ in self?.held ?? false }
        leftOpen = LeftOpenSettings()
    }

    /// Whether the phone's storage is full: what is kept for the boards can't
    /// be written then, or only the files of `folder`.
    func phoneIsFull(_ full: Bool, folder: String = "") {
        try! FileManager.default.setAttributes([.posixPermissions: full ? 0o500 : 0o700],
                                               ofItemAtPath: directory.appendingPathComponent(folder).path)
    }

    // MARK: The link

    /// A new link to the board. Nothing has arrived on it yet. With
    /// `answersWrites` off the test plays the answers to writes (`answer`).
    /// `peripheral`: it takes the writes, and answers them.
    func connect(answersWrites: Bool = true, peripheral: StandInPeripheral? = nil) {
        let device = BLEDevice(peripheral: nil, name: "TR-R-Test")
        if let peripheral {
            peripheral.device = device
            device.writeForTesting(to: peripheral, peripheral.characteristic)
        }
        device.tapAnswersWrites = answersWrites
        device.nowProvider = { [weak self] in self?.now ?? .distantPast }
        device.leftOpenSettings = leftOpen
        commands = []
        telemetry = nil
        device.commandTap = { [weak self] command, payload in self?.commands.append((command, payload)) }
        device.isConnected = true
        self.device = device
        syncer.attach(device: device, store: store)
        settleMainQueue()
    }

    func power(_ power: BoardPower) {
        telemetry = power.rawValue
        feed(power.rawValue)
    }

    func identify() { report("config_identity", ["uid": unitID]) }

    func report(_ type: String, _ changes: [String: Any?] = [:]) {
        device.receive(report: type, changes)
        settleMainQueue()
    }

    func feed(_ frame: String) {
        device.receive(frame)
        settleMainQueue()
    }

    /// Connects, with the flight computer running and everything reported, in
    /// the out computer's order. `changes`: by report, what is not as the
    /// factory set it.
    func connectAndReport(_ changes: [String: [String: Any?]] = [:], answersWrites: Bool = true,
                          peripheral: StandInPeripheral? = nil) {
        connect(answersWrites: answersWrites, peripheral: peripheral)
        power(.on)
        reportAll(changes)
    }

    func reportAll(_ changes: [String: [String: Any?]] = [:]) {
        for type in ["config", "config_pyro", "config_identity", "imu_orient", "config_servo", "config_guid",
                     "config_tilt", "config_roll"] {
            var own = changes[type] ?? [:]
            if type == "config_identity" { own["uid"] = unitID }
            report(type, own)
        }
    }

    /// The board answers every write it has not answered yet, and `failing`
    /// are the groups whose last write it does not take.
    func answer(failing: Set<ConfigGroup> = []) {
        while device.settingsLink.acknowledged < device.settingsLink.writes {
            let link = device.settingsLink
            device.commandWriteAnswered(failed: failing.contains { link.sent[$0]?.write == link.acknowledged + 1 })
        }
        settleMainQueue()
    }

    /// Time goes by. The board sends its last telemetry frame again every
    /// `period`, unless it is `silent`.
    func pass(_ seconds: TimeInterval, every period: TimeInterval = 1.25, silent: Bool = false) {
        let end = now + seconds
        while now < end {
            now = min(now + period, end)
            if !silent, let telemetry { device.receive(telemetry) }
            settleMainQueue()
        }
    }

    /// Time goes by until the flight computer has taken every write the board
    /// acknowledged.
    func takeWrites(file: StaticString = #filePath, line: UInt = #line) {
        while device.settingsLink.taken < device.settingsLink.acknowledged {
            let before = device.settingsLink.taken
            pass(1.25)
            if device.settingsLink.taken == before {
                return XCTFail("the board takes nothing now", file: file, line: line)
            }
        }
    }

    /// The board answers every write, and its flight computer takes them.
    func answerAndTakeWrites(file: StaticString = #filePath, line: UInt = #line) {
        answer()
        takeWrites(file: file, line: line)
    }

    /// The flight computer has not reported what the app waits for, and it
    /// never will.
    func waitRunsOut() { pass(3.75) }

    func disconnect() {
        device.onDisconnect()
        syncer.detach()
        settleMainQueue()
    }

    // MARK: What it did

    /// The config groups written on this connection, in order.
    var sent: [ConfigGroup] { commands.compactMap { ConfigGroup.ofCommand[$0.command] } }

    /// The payloads of one command, in order.
    func payloads(of command: UInt8) -> [Data] { commands.filter { $0.command == command }.map(\.payload) }

    /// How often the board was asked for its readback.
    var timesAsked: Int { payloads(of: 20).count }

    // MARK: The board's rocket

    /// Puts the board in a new rocket, which owns `own` and what `edit`
    /// changes. The board is owed all of it, or with `delivered` nothing: it
    /// is known to hold it.
    @discardableResult
    func rocket(_ name: String = "Atlas", own: Set<ConfigGroup> = [], delivered: Bool = false,
                _ edit: (inout RocketProfile) -> Void = { _ in }) -> UUID {
        let id = store.addRocket(name: name).id
        store.edit(id, own: own, edit)
        store.moveBoard(unitID, to: id)
        if delivered { store.delivered(Set(ConfigGroup.allCases), to: unitID) }
        settleMainQueue()
        return id
    }

    /// The settings of the rocket the board is in.
    var settings: RocketProfile! { store.settings(of: store.rocketOfBoard(unitID)) }

    var owned: Set<ConfigGroup> { settings?.owned ?? [] }

    var owed: [ConfigGroup] { ConfigGroup.ordered(store.owed(to: unitID)) }

    /// Edits the board's rocket, on any screen.
    func edit(own: Set<ConfigGroup> = [], _ mutate: (inout RocketProfile) -> Void) {
        store.edit(store.rocketOfBoard(unitID)!, own: own, mutate)
        settleMainQueue()
    }

    // MARK: One readback

    /// Read a board that reports `report` into a rocket that has `settings`,
    /// owns every group and owes the board nothing. Returns the groups the
    /// syncer says the rocket took, and leaves the values in `settings`.
    static func read(_ settings: inout RocketProfile, from report: RocketConfig) -> [ConfigGroup] {
        let rig = BoardRig()
        let before = settings
        rig.rocket(own: Set(ConfigGroup.allCases), delivered: true) { $0 = before }
        rig.connect()
        rig.power(.on)
        rig.device.settingsLink.noteReport { $0 = report }
        rig.device.settingsLink.noteMainReport()
        rig.device.settingsLink.notePyroReport()
        if report.pyroLimitsSource != nil { rig.device.settingsLink.notePyroLimitsReport() }
        rig.device.unitID = rig.unitID
        settleMainQueue()
        XCTAssertEqual(rig.sent, [], "a board that is owed nothing is only read")
        XCTAssertEqual(rig.owned, Set(ConfigGroup.allCases))
        for g in ConfigGroup.allCases { g.copy(from: rig.settings, into: &settings) }
        return rig.syncer.readGroups
    }
}
