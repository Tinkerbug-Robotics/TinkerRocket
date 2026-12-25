import XCTest
@testable import TinkerRocketApp

/// The settings syncer's half of the #989 defect: its binding to the live link
/// was also decided in `DashboardView.attachActiveDevice()`, so a reconnect
/// while the app was backgrounded left it attached to a dead `BLEDevice`.
///
/// Quieter than the voice bug — an unsynced rocket shows `.reading`
/// rather than going silent — but the same defect, and #375 exists precisely
/// because a rocket that never synced reached the pad.
///
/// Every test drives the binding the way the radio does: device state changes,
/// no view anywhere.
final class ProfileSyncRoutingTests: XCTestCase {

    /// Records what the fleet hands to the syncer, without building a real
    /// `ActiveRocketSyncer` and `RocketProfileStore`.
    final class BinderSpy {
        private(set) var bound: [BLEDevice?] = []
        var latest: BLEDevice?? { bound.last }
        func callback() -> (BLEDevice?) -> Void {
            { [weak self] device in self?.bound.append(device) }
        }
    }

    private typealias LinkedDevice = FirmwareUpdateLiveDeviceTests.LinkedDevice

    private func makeRocket() -> BLEDevice { BLEDevice(peripheral: nil, name: "TR-R-Test") }
    private func makeBaseStation() -> BLEDevice { BLEDevice(peripheral: nil, name: "TR-B-Test") }

    /// What `BLEFleet.adopt` does, minus CoreBluetooth.  Roster first, then
    /// the connect edge — that setter is what re-routes.
    private func join(_ device: BLEDevice, to fleet: BLEFleet, connected: Bool = true) {
        device.fleet = fleet
        fleet.devices.append(device)
        device.isConnected = connected
    }

    // MARK: - Tests

    /// THE regression: the link drops at launch and the syncer must let go,
    /// with nothing on screen to notice.
    func testDirectRocketDropping_UnbindsTheSyncer() {
        let fleet = BLEFleet()
        let spy = BinderSpy()
        let rocket = makeRocket()
        join(rocket, to: fleet)
        fleet.onDirectRocketChange = spy.callback()

        XCTAssertTrue(spy.latest ?? nil === rocket, "Binds the direct link while it is up")

        rocket.isConnected = false

        XCTAssertNil(spy.latest ?? nil,
                     "Must unbind on the drop, with no view update to trigger it")
    }

    /// `BLEFleet.didConnect` builds a fresh object on every reconnect (#375),
    /// and `attach` deliberately falls through to a full re-attach for one.
    func testReconnect_BindsTheNewDeviceObject() {
        let fleet = BLEFleet()
        let spy = BinderSpy()
        let rocket = makeRocket()
        join(rocket, to: fleet)
        fleet.onDirectRocketChange = spy.callback()

        rocket.isConnected = false
        fleet.devices.removeAll { $0 === rocket }
        let reconnected = makeRocket()
        join(reconnected, to: fleet)

        XCTAssertTrue(spy.latest ?? nil === reconnected,
                      "The replacement object must be bound, not the dead one")
    }

    /// A device joins as `.unknown` and only resolves when config_identity
    /// lands ~1 s later.  #375's "different door": a rocket first mis-read as
    /// a base station keeps the settings sync silently disabled all session.
    func testTypeResolvingAfterJoin_BindsOnceTheRoleIsKnown() {
        let fleet = BLEFleet()
        let spy = BinderSpy()
        let renamed = BLEDevice(peripheral: nil, name: "Atlas")   // no TR- prefix
        XCTAssertEqual(renamed.deviceType, .unknown)
        join(renamed, to: fleet)
        fleet.onDirectRocketChange = spy.callback()

        XCTAssertNil(spy.latest ?? nil, "An unresolved role does not bind")

        renamed.deviceType = .rocket    // config_identity "dt":"R"

        XCTAssertTrue(spy.latest ?? nil === renamed,
                      "The settings sync must start once the role resolves")
    }

    /// Two flight computers connected directly, a Mantis and a Beetle: one is
    /// read and sent, the one that was first. When it leaves it is the other's
    /// turn, and coming back does not take it away.
    func testOfTwoFlightComputersTheFirstIsBoundUntilItLeaves() {
        let fleet = BLEFleet()
        let spy = BinderSpy()
        let mantis = makeRocket(), beetle = makeRocket()
        join(mantis, to: fleet)
        fleet.onDirectRocketChange = spy.callback()
        join(beetle, to: fleet)
        XCTAssertTrue(spy.latest ?? nil === mantis)

        mantis.isConnected = false
        fleet.devices.removeAll { $0 === mantis }
        XCTAssertTrue(spy.latest ?? nil === beetle)

        join(makeRocket(), to: fleet)
        XCTAssertTrue(spy.latest ?? nil === beetle)
        XCTAssertFalse(spy.bound.contains { $0 == nil }, "one was connected all the time")
    }

    /// The active one of them comes first: the one whose settings or tools were
    /// opened last. A base station is not made active, and one that is active
    /// takes nothing from the one that is bound.
    @MainActor
    func testTheActiveFlightComputerIsBound() {
        let fleet = BLEFleet()
        let spy = BinderSpy()
        let mantis = LinkedDevice(UUID()), beetle = LinkedDevice(UUID())
        let station = LinkedDevice(UUID(), name: "TR-B-Test")
        fleet.onDirectRocketChange = spy.callback()
        for device in [mantis, beetle, station] {
            fleet.linkDidConnect(device, link: device.peripheralID!, name: "Test")
        }
        settleMainQueue()
        XCTAssertTrue(spy.latest ?? nil === mantis)

        fleet.makeActive(beetle)
        settleMainQueue()
        XCTAssertTrue(fleet.activeDevice === beetle)
        XCTAssertTrue(spy.latest ?? nil === beetle)
        fleet.makeActive(station)
        XCTAssertTrue(fleet.activeDevice === beetle)
        fleet.activeDeviceID = station.peripheralID
        settleMainQueue()
        XCTAssertTrue(spy.latest ?? nil === beetle)
        fleet.linkDidDrop(beetle.peripheralID!, name: "Test") {}
        XCTAssertTrue(spy.latest ?? nil === mantis)
        fleet.makeActive(beetle)
        XCTAssertTrue(fleet.activeDevice === station, "its link is gone")
    }

    /// A firmware update restarts a board with its settings open. Back again it
    /// is the one that is synced, though another took its place meanwhile. With
    /// the settings closed it takes nothing from that one.
    @MainActor
    func testTheBoardWhoseSettingsAreOpenIsBoundAgainAfterARestart() {
        let fleet = BLEFleet()
        let spy = BinderSpy()
        let mantis = LinkedDevice(UUID()), link = UUID()
        fleet.onDirectRocketChange = spy.callback()
        fleet.linkDidConnect(mantis, link: mantis.peripheralID!, name: "Test")
        func connect() -> BLEDevice {
            let beetle = LinkedDevice(link)
            fleet.linkDidConnect(beetle, link: link, name: "Test")
            settleMainQueue()
            return beetle
        }
        let opened = connect()
        fleet.openedLink = link
        settleMainQueue()
        XCTAssertTrue(spy.latest ?? nil === opened)

        fleet.linkDidDrop(link, name: "Test") {}
        XCTAssertTrue(spy.latest ?? nil === mantis)
        let restarted = connect()
        XCTAssertTrue(spy.latest ?? nil === restarted)

        fleet.openedLink = nil
        XCTAssertTrue(fleet.activeDevice === restarted)
        fleet.linkDidDrop(link, name: "Test") {}
        _ = connect()
        XCTAssertTrue(spy.latest ?? nil === mantis)
    }

    /// Every connection has a BLEDevice of its own, but the board's memory goes
    /// on: what was written on the last one and not taken yet is still the
    /// board's to hand on. The board is moved between the two connections, to
    /// a rocket with no gains of its own; its first report still has the old
    /// ones.
    @MainActor
    func testTheNextConnectionKnowsWhatTheLastLeftOpen() {
        let directory = FileManager.default.temporaryDirectory.appendingPathComponent("Routing-\(UUID().uuidString)")
        let suite = "Routing-\(UUID().uuidString)"
        let defaults = UserDefaults(suiteName: suite)!
        defer {
            try? FileManager.default.removeItem(at: directory)
            defaults.removePersistentDomain(forName: suite)
        }
        let store = RocketProfileStore(directory: directory, defaults: defaults)
        let atlas = store.addRocket(name: "Atlas").id, comet = store.addRocket(name: "Comet").id
        store.edit(atlas) { $0.pidKp = 0.3 }
        store.moveBoard("BOARD1", to: atlas)
        let syncer = ActiveRocketSyncer()
        let fleet = BLEFleet(knownDevices: KnownDeviceStore(defaults: defaults))
        fleet.onDirectRocketChange = { device in
            if let device { syncer.attach(device: device, store: store) } else { syncer.detach() }
        }
        let link = UUID()
        func connect() -> BLEDevice {
            let device = LinkedDevice(link)
            device.commandTap = { _, _ in }
            fleet.linkDidConnect(device, link: link, name: "Test")
            device.receive(BoardPower.on.rawValue)
            device.receive(report: "config")
            device.receive(report: "config_pyro")
            device.receive(report: "config_identity", ["uid": "BOARD1"])
            settleMainQueue()
            return device
        }

        let first = connect()
        XCTAssertEqual(first.settingsLink.sent[.pid]?.settings.pidKp, 0.3)
        XCTAssertEqual(store.owed(to: "BOARD1"), [.pid], "written, not taken yet")
        fleet.linkDidDrop(link, name: "Test") {}
        store.moveBoard("BOARD1", to: comet)
        settleMainQueue()

        _ = connect()
        XCTAssertEqual(store.settings(of: comet)?.pidKp, 0.3)
        syncer.detach()
    }

    /// Settings only go over a direct link — a base-station relay is a
    /// read-only display and never receives any.
    func testBaseStationOnly_NeverBinds() {
        let fleet = BLEFleet()
        let spy = BinderSpy()
        let bs = makeBaseStation()
        join(bs, to: fleet)
        fleet.onDirectRocketChange = spy.callback()

        XCTAssertNil(spy.latest ?? nil)
        XCTAssertNil(fleet.directRocket)
        XCTAssertTrue(fleet.voiceDevice === bs,
                      "Voice still follows the relay even though sync does not")
    }
}
