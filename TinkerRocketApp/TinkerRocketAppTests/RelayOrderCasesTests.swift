import XCTest
@testable import TinkerRocketApp

/// Whether the rocket took an order sent through a base station, against the
/// cases both apps share (tests_cpp/fixtures/app_behavior/relay_commands.json,
/// whose `_comment` is the format). Android twin: RelayOrderCasesTest.kt.
@MainActor
final class RelayOrderCasesTests: XCTestCase {

    private typealias Object = [String: Any]

    private func fixture() throws -> Object {
        var url = URL(fileURLWithPath: #filePath)
        for _ in 0..<3 { url.deleteLastPathComponent() }   // this file, TinkerRocketAppTests, TinkerRocketApp
        url.appendPathComponent("tests_cpp/fixtures/app_behavior/relay_commands.json")
        return try XCTUnwrap(JSONSerialization.jsonObject(with: Data(contentsOf: url)) as? Object)
    }

    private func line(_ line: RelayOrder.Line?) -> [String]? { line.map { [$0.text, $0.level.rawValue] } }

    func testTheSharedCases() throws {
        let cases = try XCTUnwrap(fixture()["cases"] as? [Object])
        XCTAssertGreaterThanOrEqual(cases.count, 19, "the file lost its cases")
        let sent = Date(timeIntervalSince1970: 2_000_000)
        for one in cases {
            let name = try XCTUnwrap(one["name"] as? String)
            let order = RelayOrder(
                kind: try XCTUnwrap(RelayOrder.Kind(rawValue: XCTUnwrap(one["kind"] as? String)), name),
                on: try XCTUnwrap(one["on"] as? Bool), rocketID: 1, sentAt: sent, gapMs: one["gapMs"] as? Int ?? 0)
            let outcome = order.outcome(
                says: try XCTUnwrap(one["says"] as? Bool),
                heardAt: (one["heard"] as? Double).map(sent.addingTimeInterval),
                now: sent.addingTimeInterval(try XCTUnwrap(one["at"] as? Double)))
            XCTAssertEqual(String(describing: outcome), one["outcome"] as? String, name)
            XCTAssertEqual(line(order.line(outcome)), (one["text"] as? [String]), name)
        }
    }

    func testTheWaitFollowsTheGapBetweenFrames() throws {
        for pair in try XCTUnwrap(fixture()["waits"] as? [[Double]]) {
            XCTAssertEqual(RelayOrder.waitSec(gapMs: Int(pair[0])), pair[1], "\(pair)")
        }
    }

    func testTheSimulationBannerSaysThatItWasOnlySent() throws {
        let outcomes = ["waiting": RelayOrder.Outcome.waiting, "noAnswer": .noAnswer]
        for one in try XCTUnwrap(fixture()["banner"] as? [Object]) {
            let open = RelayOrder.Open(
                order: RelayOrder(kind: .simulation, on: try XCTUnwrap(one["on"] as? Bool), rocketID: 1, sentAt: Date(), gapMs: 0),
                outcome: try XCTUnwrap(outcomes[one["outcome"] as? String ?? ""]))
            let finished = try XCTUnwrap(one["finished"] as? Bool)
            XCTAssertEqual([SimBanner.title(finished: finished, order: open), SimBanner.detail(finished: finished, order: open)],
                           one["words"] as? [String], "\(one)")
        }
    }

    // MARK: - On a base station's link

    private var sent: [(UInt8, Data)] = []

    private func baseStation(_ now: @escaping () -> Date) -> BLEDevice {
        let station = BLEDevice(peripheral: nil, name: "TR-B-Test")
        station.commandTap = { [weak self] command, payload in self?.sent.append((command, payload)) }
        station.nowProvider = now
        hears(station, fs: 16)
        return station
    }

    private func hears(_ station: BLEDevice, rid: Int = 1, fs: Int) {
        station.parseTelemetryData(Data(#"{"rid":\#(rid),"run":"Board A","st":"PRELAUNCH","fs":\#(fs)}"#.utf8))
    }

    /// The order goes to the followed rocket, and its next frame is the answer.
    func testTheRocketsNextFrameAnswersAnOrder() throws {
        var now = Date()
        let station = baseStation { now }
        station.setRocketLog(on: true)
        XCTAssertEqual(sent.last?.0, 50)
        XCTAssertEqual(sent.last?.1, Data([1, 23, 1]))
        XCTAssertEqual(station.relayOrders[.rocketLog]?.outcome, .waiting)
        hears(station, fs: 16)
        XCTAssertEqual(station.relayOrders[.rocketLog]?.outcome, .waiting, "a frame from before the order")
        hears(station, fs: 16 | 64)
        XCTAssertTrue(station.relayOrders.isEmpty)

        // Silence.
        station.setRocketLog(on: false)
        now += 9
        station.refreshRelayOrders()
        XCTAssertEqual(station.relayOrders[.rocketLog]?.outcome, .noAnswer)
        // Heard since, and still recording.
        try XCTUnwrap(station.remoteRockets.first).lastSeen = now
        station.refreshRelayOrders()
        XCTAssertEqual(station.relayOrders[.rocketLog]?.outcome, .notDone)
        // Late is still done.
        hears(station, fs: 16)
        XCTAssertTrue(station.relayOrders.isEmpty)
    }

    /// The banner of a simulation the rocket never started must not stay up.
    func testASimulationTheRocketDidNotTakeIsNotSaidToRun() {
        var now = Date()
        let station = baseStation { now }
        station.markSimLaunched()
        station.noteRelayOrder(.simulation, on: true)
        XCTAssertTrue(station.simLaunched)
        now += 9
        station.refreshRelayOrders()
        XCTAssertFalse(station.simLaunched)
        XCTAssertEqual(station.relayOrders[.simulation]?.outcome, .noAnswer)
        // It did start, only late.
        hears(station, fs: 16 | 256)
        XCTAssertTrue(station.relayOrders.isEmpty)

        station.stopSimulation()
        XCTAssertEqual(sent.last?.1, Data([1, 7]))
        XCTAssertEqual(station.relayOrders[.simulation]?.outcome, .waiting)
        now += 9
        station.refreshRelayOrders()
        XCTAssertEqual(station.relayOrders[.simulation]?.line?.text, "No answer from the rocket. Press Stop again.")
        station.forgetRelayOrder(.simulation)
        XCTAssertTrue(station.relayOrders.isEmpty)
    }

    /// The answer would stand under another rocket's buttons.
    func testAnotherRocketOnScreenDropsTheOrder() {
        let now = Date()
        let station = baseStation { now }
        hears(station, rid: 2, fs: 16)
        station.setCamera(on: true)
        XCTAssertEqual(sent.last?.1, Data([1, 1, 1]))
        XCTAssertEqual(station.relayOrders.count, 1)
        station.focusRocketID = 2
        station.refreshRelayOrders()
        XCTAssertTrue(station.relayOrders.isEmpty)
    }

    /// On its own link the frames answer at once, and nothing waits.
    func testNothingIsWatchedOnADirectLink() {
        let rocket = BLEDevice(peripheral: nil, name: "TR-R-Test")
        rocket.commandTap = { [weak self] command, payload in self?.sent.append((command, payload)) }
        rocket.setRocketLog(on: true)
        rocket.setCamera(on: false)
        XCTAssertEqual(sent.map(\.0), [23, 1])
        XCTAssertEqual(sent.map(\.1), [Data([1]), Data([0])])
        rocket.stopSimulation()
        XCTAssertEqual(sent.last?.0, 7)
        XCTAssertTrue(rocket.relayOrders.isEmpty)
    }
}
