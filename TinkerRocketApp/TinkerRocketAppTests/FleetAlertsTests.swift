import XCTest
@testable import TinkerRocketApp

/// What reaches the voice and the pop-up from boards that are connected,
/// through the fleet: the rules themselves are VoiceAlertCasesTests'. Android
/// twin: FleetAlertsTest.kt.
@MainActor
final class FleetAlertsTests: XCTestCase {

    private final class Voice: TelemetryAnnouncer {
        var said: [String] = []
        var landingCalled = false
        var streamRocketID: UInt8?
        var voiceRocket: () -> VoiceRocket? = { nil }
        func processTelemetry(_ telemetry: TelemetryData) {}
        func reset() {}
        func followStream(baseline: TelemetryData?) {}
        func say(_ text: String) { said.append(text) }
        func sayNow(_ text: String) { said.append("now: \(text)") }
    }

    private static let good = 0x100555        // every check it has is OK
    private static let noImu = 0x10055D       // the IMU's is BAD

    private var suiteName: String!
    private var defaults: UserDefaults!
    private var fleet: BLEFleet!
    private var voice: Voice!
    private var later: TimeInterval = 0
    private var canShow = true
    private var notices: [MissedLaunchNotice] = []
    private var vibrations = 0

    override func setUp() async throws {
        suiteName = "FleetAlertsTests-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suiteName)
        fleet = BLEFleet(knownDevices: KnownDeviceStore(defaults: defaults))
        fleet.nowProvider = { [unowned self] in Date().addingTimeInterval(self.later) }
        fleet.requestLink = { _ in }
        fleet.cancelLink = { _ in }
        voice = Voice()
        fleet.flightAnnouncer = voice
        let store = RocketProfileStore(directory: FileManager.default.temporaryDirectory
            .appendingPathComponent(suiteName, isDirectory: true), defaults: defaults)
        // The rows' own ages go by the phone's clock, not by the tests' one.
        fleet.alerts.rows = { [unowned self] _ in
            self.fleet.namedRows(store: store, syncer: ActiveRocketSyncer(), phone: nil, now: Date())
        }
        fleet.alerts.present = { [unowned self] in
            if self.canShow { self.notices.append($0) }
            return self.canShow
        }
        fleet.alerts.vibrate = { [unowned self] in self.vibrations += 1 }
    }

    override func tearDown() async throws {
        fleet.nowProvider = { Date() }
        fleet.disconnectAll()
        defaults.removePersistentDomain(forName: suiteName)
    }

    // MARK: - Setup

    private func connect(_ link: UUID, _ name: String) -> BLEDevice {
        let device = FirmwareUpdateLiveDeviceTests.LinkedDevice(link, name: name)
        device.nowProvider = { [unowned self] in Date().addingTimeInterval(self.later) }
        fleet.linkDidConnect(device, link: link, name: name)
        return device
    }

    private func station(_ link: UUID = UUID()) -> BLEDevice {
        let bs = connect(link, "TR-B-Test")
        bs.receive(report: "config_identity", ["uid": "BASE5", "un": "Base", "nid": 5, "dt": "B"])
        bs.receive(report: "config", ["lsf": 8, "lbw": 250, "lcr": 5])
        fleet.routeDeviceBindings()
        return bs
    }

    private func hears(_ bs: BLEDevice, _ id: Int, _ state: String = "PRELAUNCH", health: Int = FleetAlertsTests.good,
                       height: Double = 0, rate: Double = 0, resent: Bool = false) {
        bs.receive(#"{"rid":\#(id),"run":"Board \#(id)","st":"\#(state)","fs":16,"vol":8.1,"nsat":12,"h":\#(health),"#
            + #""palt":\#(height),"arate":\#(rate)\#(resent ? #","ds":1"# : "")}"#)
    }

    /// One frame of each a second, for that long.
    private func forSeconds(_ n: Int, _ frame: () -> Void) {
        for _ in 0..<n { later += 1; frame() }
    }

    /// No frame at all, for that long: the look once a second.
    private func quiet(_ n: Int) {
        forSeconds(n) { fleet.alerts.look(now: fleet.nowProvider()) }
    }

    // MARK: - On the pad

    func testARocketThatTurnsRedOnThePadIsCalledOutOnce() {
        let bs = station()
        forSeconds(5) { hears(bs, 1) }
        XCTAssertEqual(voice.said, [], "ready to fly is on the screen only")
        forSeconds(20) { hears(bs, 1, health: Self.noImu) }
        XCTAssertEqual(voice.said, ["Do not fly. IMU failed."])
        forSeconds(20) { hears(bs, 1) }
        XCTAssertEqual(voice.said.count, 1, "and so is that it came good again")
    }

    func testOfTwoRocketsItSaysWhich() {
        let bs = station()
        forSeconds(5) { hears(bs, 1); hears(bs, 2) }
        forSeconds(10) { hears(bs, 1); hears(bs, 2, health: Self.noImu) }
        XCTAssertEqual(voice.said, ["Board 2. Do not fly. IMU failed."])
        XCTAssertEqual(voice.voiceRocket(), VoiceRocket(name: "Board 1", several: true))
    }

    func testARocketTakenOffTheDashboardSaysNothing() {
        let bs = station()
        forSeconds(5) { hears(bs, 1); hears(bs, 2) }
        fleet.hiddenRocketKeys.insert(RocketKey(networkID: 5, rocketID: 2))
        forSeconds(20) { hears(bs, 1); hears(bs, 2, health: Self.noImu, height: 200, rate: 90) }
        XCTAssertEqual(voice.said, [])
        XCTAssertEqual(voice.voiceRocket(), VoiceRocket(name: "Board 1", several: false))
        XCTAssertTrue(notices.isEmpty)
    }

    // MARK: - Links

    func testTheRadioLinkIsCalledOut() {
        let bs = station()
        forSeconds(3) { hears(bs, 1) }
        // The base station goes on re-sending the last frame it has.
        forSeconds(59) { hears(bs, 1, resent: true) }
        XCTAssertEqual(voice.said, [])
        forSeconds(2) { hears(bs, 1, resent: true) }
        XCTAssertEqual(voice.said, ["Rocket link lost"])
        forSeconds(3) { hears(bs, 1) }
        XCTAssertEqual(voice.said, ["Rocket link lost", "Rocket link back"])
    }

    func testARocketTheBaseStationHasNotHeardInThisRunIsNotLost() {
        let bs = station()
        forSeconds(90) { hears(bs, 1, resent: true) }
        XCTAssertEqual(voice.said, [])
    }

    func testInFlightFiveSecondsAreALostLinkUnlessItsLandingWasCalled() {
        let bs = station()
        forSeconds(3) { hears(bs, 1, "INFLIGHT", height: 300, rate: -20) }
        quiet(4)
        XCTAssertEqual(voice.said, [])
        quiet(2)
        XCTAssertEqual(voice.said, ["Rocket link lost"])

        forSeconds(65) { hears(bs, 1, "INFLIGHT", height: 40, rate: -5) }
        voice.said = []
        voice.landingCalled = true
        quiet(100)
        XCTAssertEqual(voice.said, [], "it is down, and out of range")
    }

    /// Owner, 2026-12-29: a Bluetooth link is never called out.
    func testABluetoothLinkIsNeverCalledOut() {
        let base = UUID(), own = UUID()
        let bs = station(base)
        let atlas = connect(own, "TR-R-Test")
        atlas.receive(report: "config_identity", ["uid": "BOARD2", "un": "Board 2", "nid": 5, "rid": 2])
        forSeconds(3) {
            hears(bs, 1)
            atlas.receive(#"{"st":"PRELAUNCH","fs":16,"vol":8.1,"nsat":12,"h":\#(Self.good)}"#)
        }
        fleet.linkDidDrop(own, name: "Board 2") {}
        forSeconds(100) { hears(bs, 1) }
        XCTAssertEqual(voice.said, [], "the rocket's own")

        fleet.linkDidDrop(base, name: "Base") {}
        quiet(100)
        XCTAssertEqual(voice.said, [], "the base station's")
        let back = station(base)
        forSeconds(100) { hears(back, 1) }
        XCTAssertEqual(voice.said, [], "and neither when it is back")
    }

    // MARK: - A launch nobody detected

    func testALaunchNobodyDetectedIsSaidAndShownOnce() {
        let bs = station()
        forSeconds(3) { hears(bs, 1) }
        forSeconds(8) { hears(bs, 1, height: 200, rate: 90) }
        XCTAssertEqual(voice.said, ["now: Launch not detected. No deployment."])
        XCTAssertEqual(notices, [MissedLaunchNotice(title: "Launch Not Detected",
                                                    text: VoiceWords.launchNotDetectedText("Board 1"))])
        XCTAssertEqual(vibrations, 1)
    }

    func testThePopUpWaitsUntilItCanBeShown() {
        let bs = station()
        canShow = false
        forSeconds(3) { hears(bs, 1); hears(bs, 2) }
        forSeconds(4) { hears(bs, 1); hears(bs, 2, height: 200, rate: 90) }
        XCTAssertEqual(voice.said, ["now: Board 2. Launch not detected. No deployment."])
        XCTAssertTrue(notices.isEmpty)
        XCTAssertEqual(vibrations, 0)
        canShow = true
        quiet(5)
        XCTAssertEqual(notices.count, 1)
        XCTAssertEqual(vibrations, 1)
    }

    func testTheVirtualRocketIsNotWatchedForOne() {
        let device = connect(VirtualRocketDriver.peripheralID, "Virtual")
        device.receive(report: "config_identity", ["uid": "V", "un": "Booster", "nid": 5, "rid": 1])
        forSeconds(5) { device.receive(#"{"st":"READY","fs":16,"palt":200,"arate":90,"h":\#(Self.good)}"#) }
        XCTAssertTrue(notices.isEmpty)
    }
}
