import XCTest
@testable import TinkerRocketApp

/// The dashboard's sheets after a reconnect. The firmware screen was the first
/// to be fixed (FirmwareUpdateLiveDeviceTests); the sheets themselves had the
/// same defect. Each one was handed the BLEDevice it was opened with
/// (`DashboardSheet`'s payload), and BLEFleet replaces that object on every
/// disconnect/reconnect, so after any reconnect an open sheet read a dead copy:
/// Settings kept the out computer's old firmware version with "Update
/// firmware…" disabled after an OC flash, and everything gated on
/// `isConnected` went nowhere until the sheet was closed and opened again.
///
/// The sheets now run on `DashboardSheet.live(in:)`. These tests drive the
/// fleet the way the radio does, no view anywhere.
@MainActor
final class DashboardSheetLiveDeviceTests: XCTestCase {

    /// A BLEDevice on a real link, by peripheral identity (a CBPeripheral
    /// can't be built in a test).
    private typealias LinkedDevice = FirmwareUpdateLiveDeviceTests.LinkedDevice

    /// What `BLEFleet.didConnect` does, minus CoreBluetooth.
    private func connect(_ device: BLEDevice, to fleet: BLEFleet) {
        fleet.devices.append(device)
        device.isConnected = true
    }

    /// What `BLEFleet.didDisconnectPeripheral` does: the instance goes dead and
    /// leaves the roster. The reconnect, if any, builds a new one.
    private func drop(_ device: BLEDevice, from fleet: BLEFleet) {
        device.isConnected = false
        fleet.devices.removeAll { $0 === device }
    }

    /// Every sheet that talks to a device, as the dashboard opens it.  The
    /// pre-flight checklist is not one: it is opened for a rocket, and finds
    /// that rocket's link itself on every render (PreflightLinkTests).
    private let deviceSheets: [(name: String, open: (BLEDevice) -> DashboardSheet)] = [
        ("settings", DashboardSheet.settings),
        ("simulator", DashboardSheet.simulator),
        ("servoTest", DashboardSheet.servoTest),
        ("frequencyScan", DashboardSheet.frequencyScan),
    ]

    private func device(of sheet: DashboardSheet) -> BLEDevice? {
        switch sheet {
        case .settings(let d), .simulator(let d), .servoTest(let d),
             .frequencyScan(let d):
            return d
        case .driftCast, .preflight:
            return nil
        }
    }

    // MARK: - Tests

    /// THE regression, for every sheet: open it, let the link drop and come
    /// back, and the sheet must run on the rebuilt, connected instance.
    func testEverySheetFollowsTheReconnect() {
        for (name, open) in deviceSheets {
            let fleet = BLEFleet()
            let link = UUID()
            let opened = LinkedDevice(link)
            connect(opened, to: fleet)
            let sheet = open(opened)
            XCTAssertTrue(device(of: sheet.live(in: fleet)) === opened, name)

            drop(opened, from: fleet)
            let rebuilt = LinkedDevice(link)
            connect(rebuilt, to: fleet)

            let live = sheet.live(in: fleet)
            XCTAssertTrue(device(of: live) === rebuilt,
                          "\(name): the sheet must follow the reconnect, not keep the dead copy")
            XCTAssertEqual(device(of: live)?.isConnected, true, name)
            XCTAssertFalse(opened.isConnected, "\(name): the opened instance never comes back")
        }
    }

    /// The sheet is identified by the link, not the instance. The dashboard
    /// keeps the opened case in `activeSheet` and resolves it on every render,
    /// so the id can't change on a swap -- and if a case were ever rebuilt from
    /// the live device, it must still name the same sheet, or SwiftUI would
    /// dismiss it and present it again.
    func testTheSheetIdNamesTheLinkNotTheInstance() {
        let link = UUID()
        let opened = LinkedDevice(link)
        let rebuilt = LinkedDevice(link)
        let other = LinkedDevice(UUID())
        for (name, open) in deviceSheets {
            XCTAssertEqual(open(opened).id, open(rebuilt).id, name)
            XCTAssertNotEqual(open(opened).id, open(other).id, name)
        }
        XCTAssertNotEqual(DashboardSheet.settings(opened).id, DashboardSheet.servoTest(opened).id)

        let fleet = BLEFleet()
        connect(opened, to: fleet)
        drop(opened, from: fleet)
        connect(rebuilt, to: fleet)
        let sheet = DashboardSheet.settings(opened)
        XCTAssertEqual(sheet.live(in: fleet).id, sheet.id)
    }

    /// The checklist sheet is a rocket's, not a link's.  Its id follows the
    /// rocket alone: the same for one rocket, different for another.  And
    /// resolving it against the fleet after a link has connected and dropped
    /// leaves it the same sheet on the same rocket.
    func testThePreflightSheetNamesARocketNotALink() {
        let rocket = UUID()
        let sheet = DashboardSheet.preflight(rocket)
        XCTAssertEqual(sheet.id, DashboardSheet.preflight(rocket).id)
        XCTAssertNotEqual(sheet.id, DashboardSheet.preflight(UUID()).id)

        let fleet = BLEFleet()
        let opened = LinkedDevice(UUID())
        connect(opened, to: fleet)
        drop(opened, from: fleet)
        guard case .preflight(let still) = sheet.live(in: fleet) else {
            return XCTFail("The checklist must stay the checklist")
        }
        XCTAssertEqual(still, rocket)
        XCTAssertEqual(sheet.live(in: fleet).id, sheet.id)
    }

    /// The reported case. After an out-computer flash the OC reboots; Settings
    /// must read the version the OC publishes after the reboot, and enable
    /// "Update firmware…" (disabled while `isConnected` reads false) for the
    /// flight-computer flash that follows.
    func testSettingsAfterAnOcFlash_readsTheRebootedOc() {
        let fleet = BLEFleet()
        let oc = UUID()
        let opened = LinkedDevice(oc)
        connect(opened, to: fleet)
        opened.firmwareVersion = "oc-before"
        let sheet = DashboardSheet.settings(opened)

        drop(opened, from: fleet)
        let rebuilt = LinkedDevice(oc)
        connect(rebuilt, to: fleet)
        rebuilt.firmwareVersion = "oc-after"

        guard case .settings(let live) = sheet.live(in: fleet) else {
            return XCTFail("Settings must stay Settings")
        }
        XCTAssertEqual(live.firmwareVersion, "oc-after", "The Version row")
        XCTAssertTrue(live.isConnected, "\"Update firmware…\" and every config push gate on this")
        XCTAssertEqual(opened.firmwareVersion, "oc-before", "What the sheet showed before")
    }

    /// Between the drop and the reconnect there is no live instance. The
    /// opened one, disconnected, is the honest answer: its buttons disable.
    func testBetweenTheDropAndTheReconnect_theSheetShowsTheLinkDown() {
        for (name, open) in deviceSheets {
            let fleet = BLEFleet()
            let opened = LinkedDevice(UUID())
            connect(opened, to: fleet)
            let sheet = open(opened)

            drop(opened, from: fleet)
            let live = sheet.live(in: fleet)
            XCTAssertTrue(device(of: live) === opened, name)
            XCTAssertEqual(device(of: live)?.isConnected, false, name)
        }
    }

    /// A base station and a rocket connected together: a sheet opened on the
    /// rocket never lands on the base station while the rocket is down, and
    /// follows the rocket when it is back.
    func testAnotherPeripheralIsNeverPickedUp() {
        let fleet = BLEFleet()
        let bs = LinkedDevice(UUID(), name: "TR-B-Test")
        let rocketLink = UUID()
        let rocket = LinkedDevice(rocketLink)
        connect(bs, to: fleet)
        connect(rocket, to: fleet)
        let onRocket = DashboardSheet.servoTest(rocket)
        let onBS = DashboardSheet.frequencyScan(bs)

        drop(rocket, from: fleet)
        XCTAssertTrue(device(of: onRocket.live(in: fleet)) === rocket,
                      "The base station must not stand in for the dropped rocket")
        XCTAssertTrue(device(of: onBS.live(in: fleet)) === bs)

        let rebuilt = LinkedDevice(rocketLink)
        connect(rebuilt, to: fleet)
        XCTAssertTrue(device(of: onRocket.live(in: fleet)) === rebuilt)
        XCTAssertTrue(device(of: onBS.live(in: fleet)) === bs)
    }

    // MARK: - The board an open sheet makes the active one

    /// A phone with nothing on it, and what is on it goes at the end of the
    /// test.
    private func phone() -> (fleet: BLEFleet, store: RocketProfileStore) {
        let directory = FileManager.default.temporaryDirectory
            .appendingPathComponent("dashboard-sheet-\(UUID().uuidString)", isDirectory: true)
        let suite = "dashboard-sheet-tests-\(UUID().uuidString)"
        let defaults = UserDefaults(suiteName: suite)!
        addTeardownBlock {
            defaults.removePersistentDomain(forName: suite)
            try? FileManager.default.removeItem(at: directory)
        }
        return (BLEFleet(knownDevices: KnownDeviceStore(defaults: defaults)),
                RocketProfileStore(directory: directory, defaults: defaults))
    }

    /// A flight computer that has said which board it is.
    private func board(_ unitID: String, link: UUID = UUID(), on fleet: BLEFleet) -> LinkedDevice {
        let d = LinkedDevice(link)
        d.commandTap = { _, _ in }
        fleet.linkDidConnect(d, link: link, name: "TR-R-Test")
        d.unitID = unitID
        return d
    }

    /// A sheet of a board keeps that board's link, also while the board is
    /// gone (a firmware update restarts it).  Drift Cast has none.
    func testTheLinkOfASheetOnABoardIsThatBoards() {
        let (fleet, store) = phone()
        let device = LinkedDevice(UUID())
        connect(device, to: fleet)
        for (name, open) in deviceSheets {
            XCTAssertEqual(open(device).link(in: fleet, store: store), device.peripheralID, name)
        }
        drop(device, from: fleet)
        for (name, open) in deviceSheets {
            XCTAssertEqual(open(device).link(in: fleet, store: store), device.peripheralID, name)
        }
        XCTAssertNil(DashboardSheet.driftCast.link(in: fleet, store: store))
    }

    /// The checklist's is the link that speaks for its rocket now: none, a
    /// base station that hears the board, the board itself, another of its
    /// boards, and the board again on a new connection.
    func testTheLinkOfAChecklistFollowsItsRocket() throws {
        let (fleet, store) = phone()
        let atlas = store.addRocket(name: "Atlas").id
        store.moveBoard("BOARD1", to: atlas)
        fleet.knownDevices.deviceDidReportIdentity(unitID: "BOARD1", name: "Board A", deviceType: .rocket,
                                                   networkID: 7, rocketID: 1, pusher: nil)
        let sheet = DashboardSheet.preflight(atlas)
        func link() -> UUID? { sheet.link(in: fleet, store: store) }
        XCTAssertNil(link())

        // Another rocket's board is not it.
        store.moveBoard("BOARD2", to: store.addRocket(name: "Borealis").id)
        let other = board("BOARD2", on: fleet)
        XCTAssertNil(link())

        let station = LinkedDevice(UUID(), name: "TR-B-Test")
        connect(station, to: fleet)
        station.unitID = "BASE1"
        station.networkID = 7
        station.receive(#"{"rid":1,"run":"Board A","st":"READY","fs":64,"h":1}"#)
        XCTAssertEqual(link(), station.peripheralID)

        let id = UUID()
        let first = board("BOARD1", link: id, on: fleet)
        XCTAssertEqual(link(), id)
        fleet.linkDidDrop(id, name: "Test") {}
        XCTAssertFalse(first.isConnected)
        XCTAssertEqual(link(), station.peripheralID)
        _ = board("BOARD1", link: id, on: fleet)
        XCTAssertEqual(link(), id)

        // The rocket's second board takes over when the first is gone.
        store.moveBoard("BOARD3", to: atlas)
        let second = board("BOARD3", on: fleet)
        XCTAssertEqual(link(), id)
        fleet.linkDidDrop(id, name: "Test") {}
        XCTAssertEqual(link(), second.peripheralID)
        // Taken out of the rocket, it speaks for it no more.
        store.unassignBoard("BOARD3")
        XCTAssertEqual(link(), station.peripheralID)
        XCTAssertTrue(other.isConnected)
    }

    /// Opened, a checklist makes its rocket's board the active one, as opening
    /// a board's settings does: its settings are then the ones synced, or
    /// "Board settings confirmed" would wait for ever.  So it is when that
    /// board connects with the checklist open already.
    func testAnOpenChecklistHasItsBoardsSettingsSynced() {
        let (fleet, store) = phone()
        let atlas = store.addRocket(name: "Atlas").id, borealis = store.addRocket(name: "Borealis").id
        store.moveBoard("BOARD1", to: atlas)
        store.moveBoard("BOARD2", to: borealis)
        /// What the dashboard does as the sheet's link changes.
        func open(_ sheet: DashboardSheet?) { fleet.openedLink = sheet?.link(in: fleet, store: store) }
        let first = board("BOARD1", on: fleet), second = board("BOARD2", on: fleet)
        XCTAssertTrue(fleet.directRocket === first)

        open(.preflight(borealis))
        XCTAssertTrue(fleet.directRocket === second)
        XCTAssertTrue(fleet.link(flying: borealis, in: store) === second)
        open(nil)
        XCTAssertTrue(fleet.directRocket === second, "closing it changes nothing")

        open(.preflight(atlas))
        XCTAssertTrue(fleet.directRocket === first)
        // Of two boards of the rocket the synced one stays it.
        store.moveBoard("BOARD2", to: atlas)
        open(.preflight(atlas))
        XCTAssertTrue(fleet.directRocket === first)
        XCTAssertTrue(fleet.link(flying: atlas, in: store) === first)

        // No board of the rocket connected: nothing changes until one is.
        store.moveBoard("BOARD3", to: borealis)
        open(.preflight(borealis))
        XCTAssertTrue(fleet.directRocket === first)
        let third = board("BOARD3", on: fleet)
        XCTAssertTrue(fleet.directRocket === first)
        open(.preflight(borealis))
        XCTAssertTrue(fleet.directRocket === third)
    }

    /// Drift Cast carries no device (it reads the active one itself).
    func testDriftCastStaysDriftCast() {
        let fleet = BLEFleet()
        guard case .driftCast = DashboardSheet.driftCast.live(in: fleet) else {
            return XCTFail("Drift Cast must stay Drift Cast")
        }
        XCTAssertEqual(DashboardSheet.driftCast.live(in: fleet).id, "driftCast")
    }
}
