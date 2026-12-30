import SwiftUI
import XCTest
@testable import TinkerRocketApp

/// One download for both logs of a flight (#2210): which of the base station's
/// logs comes with a rocket's flight, and the words. Android's
/// JointDownloadTest plays the same cases from
/// tests_cpp/fixtures/app_behavior/joint_download.json.
final class JointDownloadTests: XCTestCase {

    private func fixture() throws -> [String: Any] {
        let url = URL(fileURLWithPath: #filePath)
            .deletingLastPathComponent().deletingLastPathComponent().deletingLastPathComponent()
            .appendingPathComponent("tests_cpp/fixtures/app_behavior/joint_download.json")
        return try XCTUnwrap(JSONSerialization.jsonObject(with: Data(contentsOf: url)) as? [String: Any])
    }

    private func text(_ pick: JointDownload.Pick) -> String {
        switch pick {
        case .log(let name): return name
        case .nextPage: return "nextPage"
        case .noLog: return "noLog"
        case .cannotTell: return "cannotTell"
        }
    }

    func testWhichLogComesWithAFlight() throws {
        let cases = try XCTUnwrap(try fixture()["pick"] as? [[String: Any]])
        XCTAssertGreaterThanOrEqual(cases.count, 21, "pick lost its cases")
        for c in cases {
            let pick = JointDownload.pick(flight: try XCTUnwrap(c["flight"] as? String),
                                          logs: try XCTUnwrap(c["logs"] as? [String]),
                                          more: try XCTUnwrap(c["more"] as? Bool))
            XCTAssertEqual(text(pick), c["expect"] as? String, c["name"] as? String ?? "")
        }
    }

    func testTheTimeInAName() throws {
        let cases = try XCTUnwrap(try fixture()["time"] as? [[String: Any]])
        XCTAssertGreaterThanOrEqual(cases.count, 13, "time lost its cases")
        for c in cases {
            let name = try XCTUnwrap(c["name"] as? String)
            XCTAssertEqual(JointDownload.time(inName: name), (c["expect"] as? NSNumber)?.doubleValue, name)
        }
    }

    func testTheWords() throws {
        let texts = try XCTUnwrap(try fixture()["texts"] as? [String: Any])
        XCTAssertEqual(JointDownload.before, texts["before"] as? String)
        XCTAssertEqual(JointDownload.getting, texts["getting"] as? String)
        let outcomes = try XCTUnwrap(texts["outcome"] as? [String: Any])
        XCTAssertEqual(Set(outcomes.keys), Set(JointDownload.Outcome.allCases.map(\.rawValue)))
        for outcome in JointDownload.Outcome.allCases {
            XCTAssertEqual(JointDownload.text(outcome), outcomes[outcome.rawValue] as? String, outcome.rawValue)
        }
    }
}

/// The joint download itself, against a stand-in rocket and base station: the
/// base station's log first, then the flight, whatever came of the log.
@MainActor
final class JointDownloadFlowTests: XCTestCase {

    private var rig: BoardRig!
    private var rocket: StandInPeripheral!
    private var base: BLEDevice!
    private var station: StandInPeripheral!
    private var tempDir: URL!
    private var window: UIWindow?
    private var automationWas: Int32?

    private static let flight = "flight_20261230_101500.bin"
    private static let log = "lora_20261230_100000.bin"

    override func setUpWithError() throws {
        automationWas = try XCTUnwrap(AccessibilityAutomation.get(), "no accessibility automation setting")
        AccessibilityAutomation.set(1)
        tempDir = FileManager.default.temporaryDirectory.appendingPathComponent("joint-\(UUID().uuidString)")
        try FileManager.default.createDirectory(at: tempDir, withIntermediateDirectories: true)
        rig = BoardRig()
        rocket = StandInPeripheral()
        rig.rocket(own: [.pid], delivered: true)
        rig.connectAndReport(peripheral: rocket)
        rig.takeWrites()

        base = BLEDevice(peripheral: nil, name: "TR-B-Test")
        station = StandInPeripheral()
        station.device = base
        base.writeForTesting(to: station, station.characteristic)
        base.deviceType = .baseStation
        base.isConnected = true
    }

    override func tearDown() async throws {
        window?.isHidden = true
        window = nil
        if let was = automationWas { AccessibilityAutomation.set(was) }
        automationWas = nil
        for name in DownloadFailures.shared.reasons.keys { DownloadFailures.shared.note(nil, of: name) }
        try? FileManager.default.removeItem(at: tempDir)
        rig = nil
        rocket = nil
        base = nil
        station = nil
    }

    private func piece(_ bytes: Data, last: Bool) -> Data {
        withUnsafeBytes(of: UInt32(0).littleEndian) { Data($0) }
            + withUnsafeBytes(of: UInt16(bytes.count).littleEndian) { Data($0) }
            + Data([last ? 1 : 0]) + bytes
    }

    /// The names the base station was asked to send.
    private var logsAskedFor: [String] {
        station.written.filter { $0.first == 4 }.map { String(decoding: $0.dropFirst(), as: UTF8.self) }
    }

    // MARK: - The fetch

    /// The list is asked for, the log picked from it and downloaded, and only
    /// then is the flight's turn.
    func testTheLogIsPickedFromTheListAndSaved() async throws {
        let fetch = BaseLogFetch()
        let cache = FileCache(documentsURL: tempDir)
        var turns = 0
        fetch.get(for: Self.flight, from: base, cache: cache) { turns += 1 }
        XCTAssertEqual(fetch.flight, Self.flight)
        XCTAssertEqual(station.count(of: 2), 1, "the list")
        XCTAssertEqual(station.count(of: 4), 0)

        base.files = [FileInfo(name: "lora_20261230_113000.bin", size: 900), FileInfo(name: Self.log, size: 878)]
        await settle()
        XCTAssertEqual(logsAskedFor, [Self.log])
        XCTAssertEqual(turns, 0, "not before the log is here")
        XCTAssertTrue(fetch.isBusy)

        base.handleFileChunkForTesting(piece(WireFixtures.data("csv/bs_tiny.bin"), last: true))
        await settle(1)
        XCTAssertEqual(turns, 1)
        XCTAssertFalse(fetch.isBusy)
        XCTAssertEqual(fetch.outcomes[Self.flight], .downloaded)
        XCTAssertNotNil(cache.savedFlight(named: "lora_20261230_100000.csv"))
    }

    /// Nothing old enough on the first page: the next one is asked for.
    func testTheNextPageIsAskedFor() async throws {
        let fetch = BaseLogFetch()
        var turns = 0
        fetch.get(for: Self.flight, from: base) { turns += 1 }
        // A full page of later logs, as the base station serves it.
        base.hasMoreFiles = true
        base.files = (0..<5).map { FileInfo(name: "lora_20261230_1\($0)3000.bin", size: 900) }
        await settle()
        XCTAssertEqual(station.written.filter { $0.first == 2 }.map { $0[1] }.suffix(1), [1])
        XCTAssertEqual(turns, 0)

        base.hasMoreFiles = false
        base.files = [FileInfo(name: "lora_20261229_120000.bin", size: 900)]
        await settle()
        XCTAssertEqual(turns, 1)
        XCTAssertEqual(fetch.outcomes[Self.flight], .noLog)
        XCTAssertEqual(station.count(of: 4), 0)
        XCTAssertEqual(station.written.last?.prefix(2), Data([2, 0]), "the base station's own screen starts at page 1")
    }

    /// A base station that says nothing does not hold the flight up for long.
    func testABaseStationThatDoesNotAnswer() async throws {
        let fetch = BaseLogFetch()
        fetch.answerWithin = 0.2
        var turns = 0
        fetch.get(for: Self.flight, from: base) { turns += 1 }
        await settle(0.6)
        XCTAssertEqual(turns, 1)
        XCTAssertEqual(fetch.outcomes[Self.flight], .failed)
        // A list that comes after all starts nothing.
        base.files = [FileInfo(name: Self.log, size: 878)]
        await settle()
        XCTAssertEqual(station.count(of: 4), 0)
        XCTAssertEqual(turns, 1)
    }

    func testAFlightWithNoTimeAndABusyBaseStation() async throws {
        let fetch = BaseLogFetch()
        var turns = 0
        fetch.get(for: "flight_12.bin", from: base) { turns += 1 }
        XCTAssertEqual(turns, 1)
        XCTAssertEqual(fetch.outcomes["flight_12.bin"], .cannotTell)
        XCTAssertEqual(station.count(of: 2), 0, "nothing to look for")

        base.isDownloading = true
        fetch.get(for: Self.flight, from: base) { turns += 1 }
        XCTAssertEqual(turns, 2)
        XCTAssertEqual(fetch.outcomes[Self.flight], .failed)
    }

    /// A link to the base station that drops while its log comes.
    func testADroppedBaseStationLetsTheFlightGoOn() async throws {
        let fetch = BaseLogFetch()
        var turns = 0
        fetch.get(for: Self.flight, from: base, cache: FileCache(documentsURL: tempDir)) { turns += 1 }
        base.files = [FileInfo(name: Self.log, size: 878)]
        await settle()
        XCTAssertEqual(logsAskedFor, [Self.log])
        base.onDisconnect()
        await settle()
        XCTAssertEqual(turns, 1)
        XCTAssertEqual(fetch.outcomes[Self.flight], .failed)
    }

    // MARK: - The files screen

    private func open(baseStation: BLEDevice?) async throws -> UIViewController {
        rig.device.fcBoardRev = "V9"
        rig.device.rocketStorage = RocketStorageStats.decode([UInt8](repeating: 0, count: 14) + [0x09])
        rig.device.files = [FileInfo(name: Self.flight, size: 4_000_000)]
        let root = UIHostingController(rootView: NavigationStack {
            FileManagerView(device: rig.device, baseStation: { baseStation })
        }.environmentObject(rig.store))
        let scene = try XCTUnwrap(UIApplication.shared.connectedScenes.first as? UIWindowScene)
        let window = UIWindow(windowScene: scene)
        window.rootViewController = root
        window.makeKeyAndVisible()
        self.window = window
        await settle(0.5)
        return root
    }

    /// With a base station connected the screen says so beforehand, gets the
    /// log first, and the flight after it.
    func testWithABaseStationItsLogComesFirst() async throws {
        let root = try await open(baseStation: base)
        XCTAssertTrue(root.labels.contains(JointDownload.before), "\(root.labels)")
        XCTAssertFalse(root.labels.contains(FilesText.cannotStop(baseStation: false, started: false)))

        try await root.tap("Download")
        XCTAssertEqual(station.count(of: 2), 1)
        XCTAssertEqual(rocket.count(of: 4), 0, "the flight waits")
        XCTAssertTrue(root.labels.contains(JointDownload.getting), "\(root.labels)")

        base.files = [FileInfo(name: "lora_20261229_120000.bin", size: 900)]
        await settle()
        XCTAssertEqual(station.count(of: 4), 0)
        XCTAssertEqual(rocket.count(of: 4), 1, "and then goes on")
        XCTAssertTrue(root.labels.contains(try XCTUnwrap(JointDownload.text(.noLog))), "\(root.labels)")
        XCTAssertFalse(root.labels.contains(JointDownload.getting))
    }

    /// With the rocket alone, or with the base station's link gone, a download
    /// is what it was.
    func testWithoutABaseStationTheFlightComesAtOnce() async throws {
        base.isConnected = false
        let root = try await open(baseStation: base)
        XCTAssertTrue(root.labels.contains(FilesText.cannotStop(baseStation: false, started: false)), "\(root.labels)")
        try await root.tap("Download")
        XCTAssertEqual(station.count(of: 2), 0)
        XCTAssertEqual(rocket.count(of: 4), 1)
    }
}
