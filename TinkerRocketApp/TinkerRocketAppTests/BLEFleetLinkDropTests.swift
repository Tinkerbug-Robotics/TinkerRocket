import XCTest
@testable import TinkerRocketApp

/// Owner's rule, 2026-12-04: once a board's link drops, the board stays
/// disconnected until the user connects to it again by hand.
///
/// Before, every unexpected drop started a reconnect ladder (eight timed
/// attempts, then a parked connect plus a scan that never gave up). With one
/// board on a good link and another on an intermittent one, the flaky board
/// kept popping back. Now the only automatic reconnect left is the one a
/// firmware update of the board's own computer waits for after its reboot.
///
/// These drive the fleet's link events by identifier (`linkDidConnect`,
/// `linkDidDrop`, `connectDidFail`): the CoreBluetooth delegate calls them with
/// the real peripheral, and a CBPeripheral can't be built in a test. The
/// `reconnect` closure stands in for the reboot reconnect the delegate binds.
@MainActor
final class BLEFleetLinkDropTests: XCTestCase {

    /// A BLEDevice standing in for one on a real link: the peripheral
    /// identity is injected, as in FirmwareUpdateLiveDeviceTests.
    final class LinkedDevice: BLEDevice {
        private let linkID: UUID
        init(_ linkID: UUID, name: String) {
            self.linkID = linkID
            super.init(peripheral: nil, name: name)
        }
        override var peripheralID: UUID? { linkID }
    }

    private var suiteName: String!
    private var defaults: UserDefaults!

    override func setUpWithError() throws {
        suiteName = "BLEFleetLinkDropTests-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suiteName)
    }

    override func tearDownWithError() throws {
        defaults.removePersistentDomain(forName: suiteName)
    }

    private func makeFleet() -> BLEFleet {
        BLEFleet(knownDevices: KnownDeviceStore(defaults: defaults))
    }

    /// What `didConnect` does for `link`: a new BLEDevice, adopted.
    @discardableResult
    private func connect(_ link: UUID, _ name: String, to fleet: BLEFleet) -> BLEDevice {
        let device = LinkedDevice(link, name: name)
        fleet.linkDidConnect(device, link: link, name: name)
        return device
    }

    // MARK: - A drop stays dropped

    /// THE rule, stated directly.
    func testADrop_leavesTheBoardDisconnected_andNeverReconnects() {
        let fleet = makeFleet()
        let link = UUID()
        let board = connect(link, "TR-R-Flaky", to: fleet)
        XCTAssertEqual(fleet.activeDeviceID, link)

        var reconnects = 0
        fleet.linkDidDrop(link, name: "TR-R-Flaky") { reconnects += 1 }

        XCTAssertEqual(reconnects, 0, "a drop must not start a reconnect")
        XCTAssertTrue(fleet.devices.isEmpty)
        XCTAssertFalse(fleet.isConnected)
        XCTAssertFalse(board.isConnected, "the shown device reads disconnected")
        XCTAssertNil(fleet.activeDeviceID)
        XCTAssertEqual(fleet.statusMessage, "Disconnected from TR-R-Flaky",
                       "not 'Reconnecting (1/8)…'")
    }

    /// Every drop, not just the first: the old ladder restarted on each one.
    func testRepeatedDrops_neverReconnect() {
        let fleet = makeFleet()
        let link = UUID()
        var reconnects = 0
        for _ in 0..<3 {
            connect(link, "TR-R-Flaky", to: fleet)
            fleet.linkDidDrop(link, name: "TR-R-Flaky") { reconnects += 1 }
        }
        XCTAssertEqual(reconnects, 0)
        XCTAssertTrue(fleet.devices.isEmpty)
    }

    /// A failed connect is the user's to retry, not the fleet's.
    func testAFailedConnect_isNotRetried() {
        let fleet = makeFleet()
        let link = UUID()
        var retries = 0
        fleet.connectDidFail(link) { retries += 1 }
        XCTAssertEqual(retries, 0)
        XCTAssertEqual(fleet.statusMessage, "Connection failed")

        // Also after the board has been connected once (the old code left a
        // zeroed attempt count behind on every connect, so ANY later failed
        // connect took the ladder).
        connect(link, "TR-R-Flaky", to: fleet)
        fleet.linkDidDrop(link, name: "TR-R-Flaky") { retries += 1 }
        fleet.connectDidFail(link) { retries += 1 }
        XCTAssertEqual(retries, 0)
    }

    // MARK: - Two boards: one good link, one intermittent

    /// The case that prompted the rule: a drop on the flaky board leaves the
    /// good one connected, untouched and active.
    func testADropOnOneBoard_leavesTheActiveBoardAndTheOtherAlone() {
        let fleet = makeFleet()
        let good = UUID(), flaky = UUID()
        let goodBoard = connect(good, "TR-B-Ground", to: fleet)
        connect(flaky, "TR-R-Flaky", to: fleet)
        XCTAssertEqual(fleet.activeDeviceID, good, "first connected is active")

        var reconnects = 0
        fleet.linkDidDrop(flaky, name: "TR-R-Flaky") { reconnects += 1 }

        XCTAssertEqual(reconnects, 0)
        XCTAssertEqual(fleet.activeDeviceID, good, "the drop must not move the active board")
        XCTAssertTrue(fleet.activeDevice === goodBoard)
        XCTAssertEqual(fleet.devices.count, 1)
        XCTAssertTrue(fleet.devices.first === goodBoard, "same instance: not rebuilt or reordered")
        XCTAssertTrue(goodBoard.isConnected)
    }

    /// The flaky board comes back only by hand, and coming back does not take
    /// the dashboard from the board already on it.
    func testAManualConnectAfterADrop_doesNotTakeTheActiveBoard() {
        let fleet = makeFleet()
        let good = UUID(), flaky = UUID()
        connect(good, "TR-B-Ground", to: fleet)
        connect(flaky, "TR-R-Flaky", to: fleet)
        fleet.linkDidDrop(flaky, name: "TR-R-Flaky") {}

        let back = connect(flaky, "TR-R-Flaky", to: fleet)
        XCTAssertTrue(back.isConnected)
        XCTAssertEqual(fleet.devices.count, 2)
        XCTAssertEqual(fleet.activeDeviceID, good)
    }

    /// If the board on the dashboard is the one that drops, the dashboard
    /// falls to the board still connected; it does not wait on the dropped one.
    func testADropOfTheActiveBoard_fallsToTheBoardStillConnected() {
        let fleet = makeFleet()
        let first = UUID(), second = UUID()
        connect(first, "TR-B-Ground", to: fleet)
        let secondBoard = connect(second, "TR-R-Rocket", to: fleet)

        var reconnects = 0
        fleet.linkDidDrop(first, name: "TR-B-Ground") { reconnects += 1 }

        XCTAssertEqual(reconnects, 0)
        XCTAssertEqual(fleet.activeDeviceID, second)
        XCTAssertTrue(fleet.activeDevice === secondBoard)
        XCTAssertTrue(secondBoard.isConnected)
    }

    // MARK: - The manual connect still works

    func testAManualConnectAfterADrop_bringsTheBoardBack() {
        let fleet = makeFleet()
        let link = UUID()
        connect(link, "TR-R-Flaky", to: fleet)
        fleet.linkDidDrop(link, name: "TR-R-Flaky") {}
        XCTAssertNil(fleet.activeDeviceID)

        let back = connect(link, "TR-R-Flaky", to: fleet)

        XCTAssertTrue(back.isConnected)
        XCTAssertTrue(fleet.devices.first === back)
        XCTAssertEqual(fleet.activeDeviceID, link, "nothing else was active, so it is")
        XCTAssertEqual(fleet.statusMessage, "Connected to TR-R-Flaky")
    }

    // MARK: - The deliberate flow that keeps its reconnect

    /// A firmware update of the board's own computer reboots it and waits for
    /// it to come back. That drop, and only that one, reconnects.
    func testTheRebootAFirmwareUpdateWaitsFor_stillReconnects() {
        let fleet = makeFleet()
        let updating = UUID(), other = UUID()
        connect(updating, "TR-B-Ground", to: fleet)
        connect(other, "TR-R-Rocket", to: fleet)
        fleet.rebootReconnectExpected = { $0 == updating }

        var reconnects = 0
        fleet.linkDidDrop(updating, name: "TR-B-Ground") { reconnects += 1 }
        XCTAssertEqual(reconnects, 1)

        // The other board, with no update waiting on it, stays down.
        fleet.linkDidDrop(other, name: "TR-R-Rocket") { reconnects += 1 }
        XCTAssertEqual(reconnects, 1)
    }

    /// With no update session at all, the fleet's own answer is no.
    func testWithNoUpdateRunning_noRebootReconnectIsExpected() {
        let fleet = makeFleet()
        XCTAssertFalse(fleet.rebootReconnectExpected(UUID()))
        let link = UUID()
        let board = connect(link, "TR-B-Ground", to: fleet)
        _ = fleet.otaSession(for: board)   // idle: created, not flashing
        XCTAssertFalse(fleet.rebootReconnectExpected(link))
    }

    /// A pending connect that ends (one the reboot reconnect's watchdog
    /// cancelled, or one restored from before a relaunch) is not a drop: no
    /// status change and no second reconnect on top of the running one.
    func testAnEndedPendingConnect_isNotADrop() {
        let fleet = makeFleet()
        let link = UUID()
        fleet.rebootReconnectExpected = { _ in true }
        fleet.statusMessage = "Reconnecting (2/8)..."

        var reconnects = 0
        fleet.linkDidDrop(link, name: "TR-B-Ground") { reconnects += 1 }

        XCTAssertEqual(reconnects, 0)
        XCTAssertEqual(fleet.statusMessage, "Reconnecting (2/8)...")
    }
}
