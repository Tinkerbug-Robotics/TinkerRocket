import XCTest
@testable import TinkerRocketApp

/// What is left on the dashboard after a link dropped by itself, and what the
/// app does to get it back (owner, 2026-12-28, `LinkLoss`): a rocket stays down
/// until the flier taps Reconnect, but for the restart a confirmed Power Off
/// causes; the base station on the dashboard is looked for, for two minutes.
///
/// The old rule for rockets is BLEFleetLinkDropTests'. Android twin:
/// LostLinkTest.kt.
@MainActor
final class LostLinkTests: XCTestCase {

    private final class SpyAnnouncer: TelemetryAnnouncer {
        var said: [String] = []
        var resets = 0, handovers = 0
        var streamRocketID: UInt8?
        func processTelemetry(_ telemetry: TelemetryData) {}
        func reset() { resets += 1 }
        func followStream(baseline: TelemetryData?) { handovers += 1 }
        func say(_ text: String) { said.append(text) }
        func sayNow(_ text: String) { said.append(text) }
    }

    private var suiteName: String!
    private var defaults: UserDefaults!
    private var fleet: BLEFleet!
    private var voice: SpyAnnouncer!
    /// Seconds the fleet's clock is ahead.
    private var later: TimeInterval = 0
    private var asked: [BLEDevice] = []
    private var cancelled: [BLEDevice] = []

    override func setUp() async throws {
        suiteName = "LostLinkTests-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suiteName)
        fleet = BLEFleet(knownDevices: KnownDeviceStore(defaults: defaults))
        fleet.nowProvider = { [unowned self] in Date().addingTimeInterval(self.later) }
        fleet.requestLink = { [unowned self] in self.asked.append($0) }
        fleet.cancelLink = { [unowned self] in self.cancelled.append($0) }
        voice = SpyAnnouncer()
        fleet.flightAnnouncer = voice
    }

    override func tearDown() async throws {
        fleet.requestLink = { _ in }
        fleet.cancelLink = { _ in }
        fleet.nowProvider = { Date() }
        fleet.disconnectAll()
        defaults.removePersistentDomain(forName: suiteName)
    }

    // MARK: - Setup

    @discardableResult
    private func connect(_ link: UUID, _ name: String) -> BLEDevice {
        let device = FirmwareUpdateLiveDeviceTests.LinkedDevice(link, name: name)
        fleet.linkDidConnect(device, link: link, name: name)
        return device
    }

    @discardableResult
    private func station(_ link: UUID, network: Int = 5) -> BLEDevice {
        let bs = connect(link, "TR-B-Test")
        bs.receive(report: "config_identity", ["uid": "BASE\(network)", "un": "Base", "nid": network, "dt": "B"])
        bs.receive(report: "config", ["lsf": 8, "lbw": 250, "lcr": 5])
        return bs
    }

    @discardableResult
    private func board(_ link: UUID, _ id: Int, power: BoardPower = .on) -> BLEDevice {
        let board = connect(link, "TR-R-Test")
        board.receive(power.rawValue)
        board.receive(report: "config_identity", ["uid": "BOARD\(id)", "un": "Board \(id)", "nid": 5, "rid": id])
        return board
    }

    private func hears(_ bs: BLEDevice, _ id: Int, _ state: String = "READY") {
        bs.receive(#"{"rid":\#(id),"run":"Board \#(id)","st":"\#(state)","fs":16,"h":1}"#)
    }

    private func drop(_ link: UUID, _ name: String = "Board") {
        fleet.linkDidDrop(link, name: name) { XCTFail("a reboot reconnect") }
    }

    private func row(_ id: UInt8) throws -> PinnedRow {
        let store = RocketProfileStore(directory: FileManager.default.temporaryDirectory
            .appendingPathComponent(suiteName, isDirectory: true), defaults: defaults)
        let rows = fleet.namedRows(store: store, syncer: ActiveRocketSyncer(), phone: nil, now: Date())
        return try XCTUnwrap(rows.first { $0.rocket.key?.rocketID == id }).row
    }

    private var shown: UInt8? { fleet.shownRocket?.key?.rocketID }

    // MARK: - A rocket

    func testADroppedRocketKeepsItsPageAndStaysDown() throws {
        let link = UUID()
        let atlas = board(link, 1)
        let speed = atlas.telemetry
        drop(link, "Atlas")

        XCTAssertFalse(fleet.isConnected)
        XCTAssertTrue(fleet.showsDashboard)
        XCTAssertEqual(fleet.statusMessage, "Disconnected from Atlas")
        XCTAssertTrue(fleet.shownRocket?.lost === atlas)
        XCTAssertNil(fleet.shownRocket?.direct)
        XCTAssertEqual(atlas.telemetry.state, speed.state)
        XCTAssertEqual(atlas.effectiveDataStatus, .stale)
        guard case .stale = try XCTUnwrap(fleet.shownRocket).shownFreshness(now: Date()) else {
            return XCTFail("the values of a dropped link are not live")
        }
        XCTAssertTrue(asked.isEmpty, "a rocket stays down")
        XCTAssertEqual(fleet.lostLinks.map(\.looking), [.no])
        XCTAssertTrue(fleet.pageIsFromLostLink)
        XCTAssertTrue(fleet.mapDevice === atlas)
        XCTAssertNil(fleet.shownRocket?.commandLink(), "nothing can be sent to it")
        XCTAssertTrue(voice.said.isEmpty, "a rocket's link drops at every launch")
    }

    func testReconnectLooksUntilItConnectsOrIsStopped() {
        let link = UUID()
        let atlas = board(link, 1)
        drop(link)

        fleet.look(for: link)
        XCTAssertEqual(fleet.lostLinks.map(\.looking), [.untilFound])
        XCTAssertTrue(asked.last === atlas)

        later = 3600
        fleet.endOverdueLooks(at: fleet.nowProvider())
        XCTAssertEqual(fleet.lostLinks.map(\.looking), [.untilFound], "no limit on what the flier asked for")

        fleet.stopLooking(for: link)
        XCTAssertTrue(cancelled.last === atlas)
        connect(link, "TR-R-Test")
        XCTAssertFalse(fleet.isConnected, "it came through after Stop")

        fleet.look(for: link)
        let back = board(link, 1)
        XCTAssertTrue(fleet.lostLinks.isEmpty)
        XCTAssertTrue(fleet.shownRocket?.direct === back)
        XCTAssertTrue(voice.said.isEmpty)
    }

    /// A failure of the pending connect does not end the looking.
    func testAFailedConnectIsAskedForAgain() {
        let link = UUID()
        board(link, 1)
        drop(link)
        fleet.look(for: link)
        let again = expectation(description: "asked again")
        fleet.requestLink = { _ in again.fulfill() }
        fleet.connectDidFail(link) { XCTFail("a reboot reconnect") }
        wait(for: [again], timeout: 20)
    }

    /// As at every launch: the base station hears it, and has the page.
    func testABaseStationThatHearsItTakesOver() {
        let base = UUID(), link = UUID()
        let bs = station(base)
        board(link, 1)
        fleet.activeDeviceID = link
        hears(bs, 1)
        drop(link)

        XCTAssertTrue(fleet.lostLinks.isEmpty)
        XCTAssertEqual(shown, 1)
        XCTAssertFalse(fleet.pageIsFromLostLink)
    }

    /// Not heard yet: its row says so until it is.
    func testABaseStationTakesOverOnceItHearsIt() throws {
        let base = UUID(), link = UUID()
        let bs = station(base)
        hears(bs, 2)
        board(link, 1)
        fleet.activeDeviceID = link
        drop(link)

        XCTAssertEqual(shown, 2, "the page falls to the board that is still connected")
        XCTAssertNotNil(fleet.scopedRockets.first { $0.key?.rocketID == 1 }?.lost)

        hears(bs, 1)
        let rocket = try XCTUnwrap(fleet.scopedRockets.first { $0.key?.rocketID == 1 })
        XCTAssertNil(rocket.lost)
        XCTAssertNil(fleet.lostLink(ofRow: rocket))

        // Its old values do not come back when the base station goes too.
        drop(base)
        XCTAssertEqual(fleet.lostLinks.map(\.id), [base])
    }

    /// While the app looks for it, Stop is there whoever hears it.
    func testStopIsThereWhileABaseStationHearsIt() throws {
        let base = UUID(), link = UUID()
        let bs = station(base)
        board(link, 1)
        drop(link)
        fleet.look(for: link)
        hears(bs, 1)

        let rocket = try XCTUnwrap(fleet.scopedRockets.first { $0.key?.rocketID == 1 })
        XCTAssertNil(rocket.lost)
        XCTAssertEqual(fleet.lostLink(ofRow: rocket)?.id, link)
        fleet.stopLooking(for: link)
        XCTAssertNil(fleet.lostLink(ofRow: rocket))
    }

    // MARK: - Power Off

    func testTheRestartOfAPowerOffIsWaitedForHalfAMinute() throws {
        let link = UUID()
        let atlas = board(link, 1)
        atlas.beginPowerOff()
        drop(link)

        XCTAssertTrue(asked.last === atlas)
        guard case .until(let limit)? = fleet.lostLinks.first?.looking else { return XCTFail("not looked for") }
        XCTAssertEqual(limit.timeIntervalSinceNow, 30, accuracy: 1)
        XCTAssertEqual(try row(1).verdict.headline, "Power Off Sent")
        XCTAssertEqual(try row(1).pyro, .init("Not Known", .caution))

        let back = board(link, 1, power: .off)
        XCTAssertTrue(fleet.shownRocket?.direct === back)
        XCTAssertEqual(try row(1).phase, .off)
        XCTAssertEqual(try row(1).pyro, .init("SAFE"))
        XCTAssertEqual(back.powerOff.state(at: Date(), transferring: false), .idle)
    }

    /// It comes back switched on: it did not do it.
    func testABoardThatComesBackOnIsSaidToHaveStayedOn() {
        let link = UUID()
        board(link, 1).beginPowerOff()
        drop(link)

        let back = connect(link, "TR-R-Test")
        var clock = Date()
        back.nowProvider = { clock }
        back.awaitPowerOff()
        for _ in 0..<5 {
            clock += 1
            back.receive(BoardPower.on.rawValue)
        }
        XCTAssertEqual(back.powerOff.state(at: clock, transferring: false), .refused)
    }

    func testItIsNotWaitedForAfterThatNorTwice() throws {
        let link = UUID()
        let atlas = board(link, 1)
        atlas.beginPowerOff()
        drop(link)
        later = 31
        fleet.endOverdueLooks(at: fleet.nowProvider())
        XCTAssertEqual(fleet.lostLinks.map(\.looking), [.ended])
        XCTAssertTrue(cancelled.last === atlas)
        XCTAssertEqual(try row(1).verdict.headline, "Power Off Sent", "still not known")
        XCTAssertTrue(fleet.pageIsFromLostLink)

        // By hand it is found, and what came of it is still to be seen.
        fleet.look(for: link)
        asked = []
        connect(link, "TR-R-Test")
        drop(link)
        XCTAssertEqual(fleet.lostLinks.map(\.poweringOff), [true])
        XCTAssertTrue(asked.isEmpty, "once, not at every drop")
    }

    /// What the radio brought just before the restart says nothing of it.
    func testAnOldRadioFrameDoesNotHideIt() throws {
        let base = UUID(), link = UUID()
        let bs = station(base)
        let atlas = board(link, 1)
        fleet.activeDeviceID = link
        hears(bs, 1)
        atlas.beginPowerOff()
        drop(link)
        XCTAssertEqual(try row(1).verdict.headline, "Power Off Sent")
        XCTAssertEqual(shown, 1)

        hears(bs, 1)
        XCTAssertNotEqual(try row(1).verdict.headline, "Power Off Sent", "it is on: heard since")
    }

    /// A restart nobody asked for is an ordinary drop.
    func testWithoutPowerOffItIsNotLookedFor() {
        let link = UUID()
        let atlas = board(link, 1)
        atlas.sendPowerState(railOn: false)   // as a firmware update does at its end
        drop(link)
        XCTAssertTrue(asked.isEmpty)
        XCTAssertEqual(fleet.lostLinks.map(\.poweringOff), [false])
    }

    // MARK: - The base station

    func testTheBaseStationOfThePageIsLookedForTwoMinutes() throws {
        let base = UUID()
        let bs = station(base)
        hears(bs, 1, "INFLIGHT")
        drop(base)

        XCTAssertEqual(shown, 1, "the flight stays on screen")
        XCTAssertTrue(fleet.shownBaseStation === bs)
        XCTAssertNil(fleet.foregroundBaseStation, "nothing is sent through it")
        XCTAssertTrue(fleet.mapDevice === bs)
        XCTAssertEqual(try row(1).phase, .boost)
        XCTAssertEqual(try row(1).age.level, .caution)
        XCTAssertNil(fleet.shownRocket?.commandLink())
        guard case .until(let limit)? = fleet.lostLinks.first?.looking else { return XCTFail("not looked for") }
        XCTAssertEqual(limit.timeIntervalSinceNow, 120, accuracy: 1)

        later = 119
        let back = station(base)
        XCTAssertTrue(fleet.foregroundBaseStation === back)
        XCTAssertTrue(fleet.lostLinks.isEmpty)
        XCTAssertTrue(voice.said.isEmpty, "a Bluetooth link is never called out, lost or back")
    }

    /// A disconnect of the user's ends the flight for the callouts; a drop does
    /// not.
    func testTheCalloutsGoOnWithTheFlight() throws {
        let base = UUID()
        func speaks() -> BLEDevice {
            let bs = station(base)
            fleet.routeDeviceBindings()
            XCTAssertTrue(bs.flightAnnouncer === voice)
            return bs
        }
        hears(speaks(), 1, "INFLIGHT")
        drop(base)
        XCTAssertEqual(voice.resets, 0)
        XCTAssertEqual(voice.streamRocketID, 1)

        hears(speaks(), 1, "INFLIGHT")
        XCTAssertEqual(voice.handovers, 0, "the same rocket")

        drop(base)
        let back = speaks()
        fleet.setFocus(baseStation: back, rocketID: 3)
        hears(back, 3)
        XCTAssertEqual(voice.handovers, 1, "another rocket")
        XCTAssertEqual(voice.resets, 0)

        fleet.userInitiatedDisconnects.mark(base)
        drop(base)
        XCTAssertEqual(voice.resets, 1, "the user's own")
        XCTAssertTrue(voice.said.isEmpty, "and none of it is spoken")
    }

    /// iOS holds the pending connect while the app sleeps, and wakes it with
    /// the link: too late is too late.
    func testALinkAfterTheTwoMinutesIsGivenBack() {
        let base = UUID()
        let bs = station(base)
        drop(base)
        later = 121
        connect(base, "TR-B-Test")

        XCTAssertFalse(fleet.isConnected)
        XCTAssertEqual(fleet.lostLinks.map(\.looking), [.ended])
        XCTAssertTrue(cancelled.last === bs)
        XCTAssertTrue(voice.said.isEmpty)
    }

    func testTheThirdDropInFiveMinutesEndsIt() {
        let base = UUID()
        station(base)
        drop(base)
        later = 60
        station(base)
        drop(base)
        XCTAssertEqual(asked.count, 2)
        later = 100
        station(base)
        drop(base)
        XCTAssertEqual(asked.count, 2)
        XCTAssertEqual(fleet.lostLinks.map(\.looking), [.no])
        XCTAssertTrue(fleet.showsDashboard)
    }

    /// Its name on the air need not say what it is: it is known by its link.
    func testARenamedBaseStationIsTheBaseStationAtOnce() {
        let base = UUID()
        station(base)
        drop(base)
        let back = connect(base, "Field Base")
        XCTAssertTrue(back.isBaseStation)
        XCTAssertTrue(voice.said.isEmpty)
    }

    func testABaseStationThatIsNotOnThePageIsNotLookedFor() {
        let first = UUID(), other = UUID()
        station(first)
        station(other, network: 6)
        drop(other)
        XCTAssertTrue(asked.isEmpty)
        XCTAssertTrue(voice.said.isEmpty)
        XCTAssertEqual(fleet.pairs.count, 2, "its pair is still there to look at")
    }

    /// Back, it has the screen only where it still had it.
    func testItNeverTakesTheScreenFromAnotherBoard() throws {
        let base = UUID(), link = UUID()
        let bs = station(base)
        hears(bs, 1)
        let two = board(link, 2)
        XCTAssertEqual(shown, 1)
        drop(base)
        XCTAssertEqual(shown, 1, "what it said last stays")
        XCTAssertTrue(fleet.pageIsFromLostLink)

        fleet.show(try XCTUnwrap(fleet.scopedRockets.first { $0.key?.rocketID == 2 }))
        XCTAssertEqual(shown, 2)
        XCTAssertTrue(fleet.mapDevice === two, "the map is not held to the lost one")
        station(base)
        XCTAssertEqual(fleet.activeDeviceID, link)
        XCTAssertEqual(shown, 2)
    }

    /// The rocket on its own link is on screen: the base station's drop leaves
    /// it, live map included.
    func testALiveRocketStaysOnScreenAndOnTheMap() {
        let base = UUID(), link = UUID()
        let bs = station(base)
        let atlas = board(link, 1)
        hears(bs, 1)
        fleet.activeDeviceID = link
        drop(base)
        XCTAssertTrue(fleet.shownRocket?.direct === atlas)
        XCTAssertFalse(fleet.pageIsFromLostLink)
        XCTAssertTrue(fleet.mapDevice === atlas)
        XCTAssertTrue(fleet.shownBaseStation === bs, "its line says that it is lost")
        XCTAssertEqual(asked.count, 1)
    }

    // MARK: - What is not a drop

    func testAFirmwareUpdatesRestartIsNotOne() {
        let base = UUID()
        station(base)
        fleet.rebootReconnectExpected = { _ in true }
        var reconnects = 0
        fleet.linkDidDrop(base, name: "Base") { reconnects += 1 }
        XCTAssertEqual(reconnects, 1)
        XCTAssertTrue(fleet.lostLinks.isEmpty)
        XCTAssertTrue(asked.isEmpty)
        XCTAssertTrue(voice.said.isEmpty)
    }

    /// The ✕ with every link gone closes the page, and nothing looks on.
    func testClosingThePageEndsTheLooking() {
        let base = UUID()
        let bs = station(base)
        drop(base)
        XCTAssertTrue(fleet.showsDashboard)
        fleet.forgetLostLinks()
        XCTAssertFalse(fleet.showsDashboard)
        XCTAssertNil(fleet.heldLinkID)
        XCTAssertTrue(cancelled.last === bs)
    }

    /// Bluetooth's own drop while the question of the ✕ stands.
    func testDisconnectingABoardThatHasDroppedForgetsIt() {
        let link = UUID()
        let atlas = board(link, 1)
        drop(link)
        fleet.disconnect(atlas)
        XCTAssertFalse(fleet.showsDashboard)
    }
}
