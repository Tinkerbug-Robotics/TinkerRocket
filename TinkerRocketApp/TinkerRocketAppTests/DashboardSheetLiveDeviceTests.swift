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
        ("pyroChannel", { .pyroChannel(2, $0, unitID: "BOARD1") }),
        ("relayedPyroChannel", { .relayedPyroChannel(2, $0, PyroRocket(name: "Atlas", boardID: 1, channels: nil)) }),
        ("pyroTest", { .pyroTest($0, PyroRocket(name: "Atlas", boardID: 1, channels: nil)) }),
        ("files", DashboardSheet.files),
        ("simulator", DashboardSheet.simulator),
        ("servoTest", DashboardSheet.servoTest),
        ("frequencyScan", DashboardSheet.frequencyScan),
    ]

    private func device(of sheet: DashboardSheet) -> BLEDevice? {
        switch sheet {
        case .settings(let d), .pyroChannel(_, let d, _), .relayedPyroChannel(_, let d, _), .pyroTest(let d, _),
             .files(let d), .simulator(let d), .servoTest(let d), .frequencyScan(let d):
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

    /// The checklist sheet is a board's in a rocket, not a link's.  Its id
    /// follows the list alone: the same for one list, different for another
    /// rocket's or another board's.  And resolving it against the fleet after a
    /// link has connected and dropped leaves it the same sheet on the same list.
    func testThePreflightSheetNamesAListNotALink() {
        let list = ChecklistID(rocketId: UUID(), unitID: "BOARD1")
        let sheet = DashboardSheet.preflight(list)
        XCTAssertEqual(sheet.id, DashboardSheet.preflight(list).id)
        XCTAssertNotEqual(sheet.id, DashboardSheet.preflight(ChecklistID(rocketId: UUID(), unitID: "BOARD1")).id)
        XCTAssertNotEqual(sheet.id,
                          DashboardSheet.preflight(ChecklistID(rocketId: list.rocketId, unitID: "BOARD2")).id)
        XCTAssertNotEqual(sheet.id, DashboardSheet.preflight(ChecklistID(rocketId: list.rocketId)).id)

        let fleet = BLEFleet()
        let opened = LinkedDevice(UUID())
        connect(opened, to: fleet)
        drop(opened, from: fleet)
        guard case .preflight(let still) = sheet.live(in: fleet) else {
            return XCTFail("The checklist must stay the checklist")
        }
        XCTAssertEqual(still, list)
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
        XCTAssertNil(DashboardSheet.driftCast(rocket: nil).link(in: fleet, store: store))
        XCTAssertNil(DashboardSheet.driftCast(rocket: UUID()).link(in: fleet, store: store))
    }

    /// The checklist's is the link that speaks for its board now: none, a base
    /// station that hears it, the board itself, and the board again on a new
    /// connection.  Another board of the rocket is not it.
    func testTheLinkOfAChecklistFollowsItsBoard() throws {
        let (fleet, store) = phone()
        let atlas = store.addRocket(name: "Atlas").id
        store.moveBoard("BOARD1", to: atlas)
        fleet.knownDevices.deviceDidReportIdentity(unitID: "BOARD1", name: "Board A", deviceType: .rocket,
                                                   networkID: 7, rocketID: 1, pusher: nil)
        let sheet = DashboardSheet.preflight(ChecklistID(rocketId: atlas, unitID: "BOARD1"))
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

        // The rocket's second board has a list of its own.
        store.moveBoard("BOARD3", to: atlas)
        _ = board("BOARD3", on: fleet)
        XCTAssertEqual(link(), id)
        fleet.linkDidDrop(id, name: "Test") {}
        XCTAssertEqual(link(), station.peripheralID)
        // Taken out of the rocket, it speaks for it no more.
        store.unassignBoard("BOARD1")
        XCTAssertNil(link())
        XCTAssertTrue(other.isConnected)
    }

    /// Opened, a checklist makes its board the active one, as opening the
    /// board's settings does: its settings are then the ones synced, or
    /// "Board settings confirmed" would wait for ever.  So it is when that
    /// board connects with the checklist open already.
    func testAnOpenChecklistHasItsBoardsSettingsSynced() {
        let (fleet, store) = phone()
        let atlas = store.addRocket(name: "Atlas").id, borealis = store.addRocket(name: "Borealis").id
        store.moveBoard("BOARD1", to: atlas)
        store.moveBoard("BOARD2", to: borealis)
        /// What the dashboard does as the sheet's link changes.
        func open(_ sheet: DashboardSheet?) { fleet.openedLink = sheet?.link(in: fleet, store: store) }
        func list(_ rocket: UUID, _ unit: String) -> DashboardSheet {
            .preflight(ChecklistID(rocketId: rocket, unitID: unit))
        }
        let first = board("BOARD1", on: fleet), second = board("BOARD2", on: fleet)
        XCTAssertTrue(fleet.directRocket === first)

        open(list(borealis, "BOARD2"))
        XCTAssertTrue(fleet.directRocket === second)
        open(nil)
        XCTAssertTrue(fleet.directRocket === second, "closing it changes nothing")

        // Two boards of one rocket: each list has its own.
        store.moveBoard("BOARD2", to: atlas)
        open(list(atlas, "BOARD1"))
        XCTAssertTrue(fleet.directRocket === first)
        open(list(atlas, "BOARD2"))
        XCTAssertTrue(fleet.directRocket === second)

        // The list's board is not connected: nothing changes until it is.
        store.moveBoard("BOARD3", to: atlas)
        open(list(atlas, "BOARD3"))
        XCTAssertTrue(fleet.directRocket === second)
        let third = board("BOARD3", on: fleet)
        XCTAssertTrue(fleet.directRocket === second)
        open(list(atlas, "BOARD3"))
        XCTAssertTrue(fleet.directRocket === third)
    }

    /// Drift Prediction carries no device: a rocket to open on, or none.
    func testDriftCastStaysDriftCast() {
        let fleet = BLEFleet()
        let rocket = UUID()
        for opening in [nil, rocket] {
            guard case .driftCast(let kept) = DashboardSheet.driftCast(rocket: opening).live(in: fleet) else {
                return XCTFail("Drift Prediction must stay Drift Prediction")
            }
            XCTAssertEqual(kept, opening)
            XCTAssertEqual(DashboardSheet.driftCast(rocket: opening).live(in: fleet).id, "driftCast")
        }
    }
}
