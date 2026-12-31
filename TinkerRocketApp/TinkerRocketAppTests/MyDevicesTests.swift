//
//  MyDevicesTests.swift
//  TinkerRocketAppTests
//
//  My Devices (docs/plans/rockets-and-devices.md): the list says what a board
//  is and which rocket it flies in, and its page is where that is picked, each
//  change asked about first. Hosted, and async for the teardown (iOS 26.2, see
//  SettingsNavigationTests).
//

import SwiftUI
import XCTest
@testable import TinkerRocketApp

@MainActor
final class MyDevicesTests: XCTestCase {

    private var directory: URL!
    private var suiteName: String!
    private var defaults: UserDefaults!
    private var window: UIWindow?
    private var automationWas: Int32?
    private var rockets: RocketProfileStore!
    private var known: KnownDeviceStore!
    private var fleet: BLEFleet!
    private var atlas: UUID!
    private var borealis: UUID!

    /// Two rockets, and in Atlas a Beetle, "Bench 2".
    override func setUp() async throws {
        automationWas = try XCTUnwrap(AccessibilityAutomation.get(), "no accessibility automation setting")
        AccessibilityAutomation.set(1)
        directory = FileManager.default.temporaryDirectory
            .appendingPathComponent("MyDevicesTests-\(UUID().uuidString)", isDirectory: true)
        suiteName = "MyDevicesTests-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suiteName)
        rockets = RocketProfileStore(directory: directory, defaults: defaults)
        known = KnownDeviceStore(defaults: defaults)
        fleet = BLEFleet(knownDevices: known)
        atlas = rockets.addRocket(name: "Atlas").id
        borealis = rockets.addRocket(name: "Borealis").id
        board("a1b2c3d4", "Bench 2", "M2", boardID: 2)
        rockets.moveBoard("a1b2c3d4", to: atlas)
    }

    override func tearDown() async throws {
        fleet.disconnectAll()
        window?.rootViewController?.presentedViewController?.dismiss(animated: false)
        window?.isHidden = true
        window = nil
        if let was = automationWas { AccessibilityAutomation.set(was) }
        automationWas = nil
        try? FileManager.default.removeItem(at: directory)
        defaults.removePersistentDomain(forName: suiteName)
    }

    // MARK: - The list

    func testARowSaysWhatTheDeviceIsAndWhichRocketABoardFliesIn() async throws {
        board("5e6f7a8b", "Backup", "V10", boardID: 14)
        board("77aa10fe", "", nil, boardID: 0)
        baseStation()
        let root = await host(DeviceManagerView(fleet: fleet))
        let rows: Set = root.labels.filter { $0.contains("Network 5") }
        XCTAssertEqual(rows, [
            "Backup, Network 5, Mantis · Board ID 14 · 5e6f7a8b, Current Rocket: Unassigned, Calibration not read yet",
            "Bench 2, Network 5, Beetle · Board ID 2 · a1b2c3d4, Current Rocket: Atlas, Calibration not read yet",
            "Board 10fe, Network 5, Flight computer · 77aa10fe, Current Rocket: Unassigned, Calibration not read yet",
            "Ground, Network 5, Base Station · c0ffee01",
        ])

        rockets.moveBoard("5e6f7a8b", to: borealis)
        rockets.deleteRocket(atlas)
        await settle()
        let shown = root.labels.joined(separator: "\n")
        XCTAssertTrue(shown.contains("5e6f7a8b, Current Rocket: Borealis"), shown)
        XCTAssertTrue(shown.contains("a1b2c3d4, Current Rocket: Unassigned"), shown)
    }

    /// A board can be in a rocket without its setup having been finished. It is
    /// listed: here it can be moved, or taken out again.
    func testABoardInARocketIsListedThoughItWasNotSetUp() async throws {
        known.deviceDidReportIdentity(unitID: "5e6f7a8b", name: "Backup", deviceType: .rocket, networkID: 5,
                                      rocketID: 14, pusher: nil)
        let root = await host(DeviceManagerView(fleet: fleet))
        XCTAssertFalse(root.labels.contains { $0.contains("5e6f7a8b") }, "\(root.labels)")
        rockets.moveBoard("5e6f7a8b", to: borealis)
        await settle()
        XCTAssertTrue(root.labels.contains { $0.contains("5e6f7a8b, Current Rocket: Borealis") }, "\(root.labels)")
    }

    /// Which network a board is on is not known before it was read: nothing says
    /// that it is another one, nor offers to move it.
    func testABoardThatWasNeverReadIsNotSaidToBeOnAnotherNetwork() async throws {
        defaults.set(5, forKey: "networkID")
        defaults.removeObject(forKey: "knownDevices.v1")
        known = KnownDeviceStore(defaults: defaults)
        fleet = BLEFleet(knownDevices: known)
        known.keep(["a1b2c3d4"])
        for wasRead in [false, true] {
            if wasRead {
                known.deviceDidReportIdentity(unitID: "a1b2c3d4", name: "Bench 2", deviceType: .rocket, networkID: 0,
                                              rocketID: 2, pusher: nil)
            }
            var shown = await host(DeviceManagerView(fleet: fleet)).labels
            XCTAssertTrue(shown.contains { $0.contains("a1b2c3d4, Current Rocket: Atlas") }, "\(shown)")
            XCTAssertEqual(shown.contains { $0.contains("Different network ID") }, wasRead, "\(shown)")
            XCTAssertEqual(shown.contains("Move all devices to ID 5"), wasRead, "\(shown)")
            XCTAssertEqual(shown.contains { $0.hasPrefix("1 device is on a different network ID") }, wasRead, "\(shown)")
            shown = await host(page("a1b2c3d4")).labels
            XCTAssertTrue(shown.contains { $0.hasPrefix(NetworkCopy.yourNetwork) }, "\(shown)")
            XCTAssertEqual(shown.contains { $0.hasPrefix(NetworkCopy.deviceMismatchWarning) }, wasRead, "\(shown)")
        }
    }

    /// Behind Add Device is the scan list, and the scan begins with it. What is
    /// picked there connects, and the front page shows how that is getting on.
    func testADeviceIsAddedFromTheScanList() async throws {
        known.forget("a1b2c3d4")
        let root = await host(NavigationLink("My Devices") { DeviceManagerView(fleet: self.fleet) })
        try await root.tap("My Devices")
        await settle()
        XCTAssertTrue(root.labels.contains("No devices yet."), "\(root.labels)")
        // The simulator has no Bluetooth: a scan that is asked for only says so.
        fleet.statusMessage = "Not asked"
        try await root.tap("Add Device")
        await settle(0.5)
        XCTAssertNotEqual(fleet.statusMessage, "Not asked", "a scan")
        let sheet = try XCTUnwrap(root.presentedViewController)
        XCTAssertTrue(sheet.labels.isSuperset(of: ["Scan", "Available Devices", "Done"]), "\(sheet.labels)")

        try await sheet.tap("Done")
        await settle(0.5)
        XCTAssertNil(root.presentedViewController)
        XCTAssertTrue(root.labels.contains("Add Device"), "still in My Devices: \(root.labels)")

        try await root.tap("Add Device")
        await settle(0.5)
        try await XCTUnwrap(root.presentedViewController).tap("Virtual Rocket")
        await settle(0.75)
        XCTAssertTrue(fleet.virtualRocketActive)
        XCTAssertNil(root.presentedViewController)
        XCTAssertFalse(root.labels.contains("Add Device"), "back on the front page: \(root.labels)")
        XCTAssertTrue(root.labels.contains("My Devices"), "\(root.labels)")
    }

    func testForgettingABoardInTheListTakesItOutOfItsRocket() async throws {
        let root = await host(DeviceManagerView(fleet: fleet))
        for answer in ["Cancel", "Forget Device"] {
            XCTAssertNotNil(known.device(for: "a1b2c3d4"))
            XCTAssertEqual(rockets.rocketOfBoard("a1b2c3d4"), atlas)
            try await root.pick("Forget", bySwiping: "Bench 2")
            let question = try await root.alert()
            XCTAssertEqual(question.title, "Forget “Bench 2”?")
            XCTAssertEqual(question.message, "It leaves Atlas, which keeps its settings. The board is set up as new at"
                           + " its next connect.")
            try await question.press(answer)
        }
        XCTAssertNil(known.device(for: "a1b2c3d4"))
        XCTAssertNil(rockets.rocketOfBoard("a1b2c3d4"))
        XCTAssertTrue(root.labels.contains("No devices yet."), "\(root.labels)")
    }

    /// A record that renames its board says so once the board has the name:
    /// until then it advertises the one it has.
    func testAScanRowSaysWhatTheRecordOfThatNameDoes() async throws {
        board("5e6f7a8b", "Backup", "V10", boardID: 14)
        baseStation()
        known.setName("Bench 3", for: "a1b2c3d4", pusher: nil)
        let rows: [(name: String, type: BLEDeviceType, label: String, rocket: String?)] = [
            ("Bench 2", .rocket, "Beetle", "Current Rocket: Atlas"),
            ("Bench 3", .unknown, "TinkerRocket device", nil),
            ("Backup", .rocket, "Mantis", "Current Rocket: Unassigned"),
            ("Ground", .baseStation, "Base Station", nil),
            ("TR-R-9c0d", .rocket, "Flight computer", nil),
        ]
        for row in rows {
            XCTAssertEqual(known.scanRow(name: row.name, rockets: rockets),
                           BoardText.ScanRow(type: row.type, label: row.label, rocketLine: row.rocket), row.name)
        }

        let root = await host(Button {} label: {
            ScanRowView(name: "Bench 2", row: known.scanRow(name: "Bench 2", rockets: rockets), rssi: -45,
                        alreadyConnected: false)
        })
        XCTAssertEqual(root.labels, ["Bench 2, Beetle, Current Rocket: Atlas, Signal 4 of 4"])
    }

    /// Add Device stops its scan when it closes.
    func testAScanThatWasStoppedIsNotSaidToGoOn() {
        fleet.isScanning = true
        fleet.statusMessage = "Scanning..."
        fleet.stopScanning()
        XCTAssertFalse(fleet.isScanning)
        XCTAssertEqual(fleet.statusMessage, "Not connected")
    }

    // MARK: - The front page

    /// A line for each board that lost its rocket when an older build's store
    /// was converted, while the rocket is there. Not for one that was never set
    /// up: My Devices doesn't list it.
    func testTheFrontPageNamesABoardThatIsNoLongerInItsRocket() async throws {
        board("5e6f7a8b", "Backup", "V10", boardID: 14)
        rockets.moveBoard("5e6f7a8b", to: atlas)
        rockets.unassignBoard("5e6f7a8b", reason: .differed)
        rockets.unassignBoard("a1b2c3d4", reason: .erased)
        known.deviceDidReportIdentity(unitID: "77aa10fe", name: "New", deviceType: .rocket, networkID: 5, rocketID: 1,
                                      pusher: nil)
        rockets.moveBoard("77aa10fe", to: atlas)
        rockets.unassignBoard("77aa10fe", reason: .differed)
        let root = await host(VStack { LeftRocketLines(devices: known) })
        XCTAssertEqual(root.labels, ["Backup is no longer in Atlas: a rocket now has one set of settings, and this board's"
                                     + " were different. Pick its rocket in My Devices."])
        for change in [{ self.rockets.moveBoard("5e6f7a8b", to: self.borealis) },
                       { self.rockets.unassignBoard("5e6f7a8b", reason: .differed)
                         self.rockets.deleteRocket(self.borealis) }] {
            change()
            await settle()
            XCTAssertEqual(root.labels, [])
        }
    }

    // MARK: - A board's page

    func testABoardsPageSaysWhatItIsAndWhereItFlies() async throws {
        rockets.edit(atlas) { $0.imuRateHz = 960 }
        let root = await host(page("a1b2c3d4"))
        var shown = root.labels
        XCTAssertTrue(shown.isSuperset(of: [
            "Board ID", "Current Rocket", "Open Atlas", BoardText.rocketCaption(rocket: "Atlas"),
            "Waiting to send: IMU rate.", "Type", "Beetle",
        ]), "\(shown)")

        rockets.unassignBoard("a1b2c3d4")
        await settle()
        shown = root.labels
        XCTAssertTrue(shown.isSuperset(of: [BoardText.rocketCaption(rocket: nil), BoardText.lastIn(rocket: "Atlas")]),
                      "\(shown)")
        XCTAssertFalse(shown.contains { $0.hasPrefix("Open ") || $0.hasPrefix("Waiting to send") }, "\(shown)")

        baseStation()
        shown = await host(page("c0ffee01")).labels
        XCTAssertTrue(shown.contains("Hardware ID"), "\(shown)")
        XCTAssertTrue(shown.isDisjoint(with: ["Board ID", "Current Rocket", "Type"]), "\(shown)")
    }

    /// The base station and the transmit slots go by it, so it changes only on
    /// Save, and then once, not on every step to the number.
    func testABoardIDChangesOnlyOnSave() async throws {
        board("5e6f7a8b", "Backup", "V10", boardID: 14)
        let root = await host(page("a1b2c3d4"))
        XCTAssertTrue(root.labels.contains("ID: 2"), "\(root.labels)")
        try await root.tap(BoardIDText.change)
        var box = try await boardIDBox(over: root)
        XCTAssertEqual(box.fields, ["2"])
        try await box.tap("Save", disabled: true)
        try await box.type("14", over: "2", leave: false)
        XCTAssertTrue(box.labels.contains(BoardIDText.taken(14, by: ["Backup"])), "\(box.labels)")
        XCTAssertEqual(known.device(for: "a1b2c3d4")?.effectiveRocketID, 2)
        try await box.tap("Cancel")
        await root.waitForNoSheet()
        XCTAssertEqual(known.device(for: "a1b2c3d4")?.effectiveRocketID, 2)

        // The box has the board's own number again.
        try await root.tap(BoardIDText.change)
        box = try await boardIDBox(over: root)
        XCTAssertEqual(box.fields, ["2"])
        try await box.type("255", over: "2", leave: false)
        XCTAssertTrue(box.labels.contains(BoardIDText.range), "\(box.labels)")
        try await box.tap("Save", disabled: true)
        try await box.type("7", over: "255", leave: false)
        XCTAssertFalse(box.labels.contains { $0.contains("already has") }, "\(box.labels)")
        try await box.tap("Save")
        await root.waitForNoSheet()
        XCTAssertEqual(known.device(for: "a1b2c3d4")?.pendingRocketID, 7)
        XCTAssertTrue(root.labels.contains("ID: 7  (queued)"), "\(root.labels)")
    }

    func testABoardWithoutAnIDIsOfferedAFreeOne() async throws {
        board("5e6f7a8b", "Backup", "V10", boardID: 0)
        let root = await host(page("5e6f7a8b"))
        XCTAssertTrue(root.labels.contains("ID: not set"), "\(root.labels)")
        try await root.tap(BoardIDText.change)
        let box = try await boardIDBox(over: root)
        XCTAssertEqual(box.fields, ["1"])
        try await box.tap("Save")
        await root.waitForNoSheet()
        XCTAssertEqual(known.device(for: "5e6f7a8b")?.effectiveRocketID, 1)
    }

    private func boardIDBox(over root: UIViewController) async throws -> UIViewController {
        for _ in 0..<60 {
            if let box = root.topSheet, !box.isBeingPresented, !box.fields.isEmpty { return box }
            await settle(0.1)
        }
        return try XCTUnwrap(nil, "no box: \(root.topSheet?.labels ?? [])")
    }

    /// Its flight computer has no settings that it could keep, or that a new
    /// rocket could have.
    func testThePageOfABoardThatWasErasedSaysOnlyThat() async throws {
        rockets.unassignBoard("a1b2c3d4", reason: .erased)
        let root = await host(page("a1b2c3d4"))
        let others = [BoardText.rocketCaption(rocket: nil), BoardText.lastIn(rocket: "Atlas")]
        XCTAssertTrue(root.labels.contains(BoardText.erased(rocket: "Atlas")), "\(root.labels)")
        XCTAssertTrue(root.labels.isDisjoint(with: others), "\(root.labels)")
        rockets.deleteRocket(atlas)
        await settle()
        XCTAssertTrue(root.labels.contains(BoardText.erased(rocket: nil)), "\(root.labels)")
        XCTAssertTrue(root.labels.isDisjoint(with: others), "\(root.labels)")
        rockets.moveBoard("a1b2c3d4", to: borealis)
        await settle()
        XCTAssertTrue(root.labels.contains(BoardText.rocketCaption(rocket: "Borealis")), "\(root.labels)")
        XCTAssertFalse(root.labels.contains(BoardText.erased(rocket: nil)), "\(root.labels)")
    }

    func testPickingAnotherRocketAsksWithTheMoveMessage() async throws {
        board("5e6f7a8b", "Backup", "V10", boardID: 14)
        rockets.moveBoard("5e6f7a8b", to: borealis)
        rockets.edit(borealis) { $0.pyro2Enabled = true; $0.pyro2TriggerMode = 1; $0.pyro2TriggerValue = 150 }
        let root = await host(page("a1b2c3d4"))
        let menu = try await root.menuItems()
        XCTAssertEqual(menu.titles, ["Atlas", "Borealis", "Unassigned", "New Rocket"])
        XCTAssertEqual(menu.checked, ["Atlas"])

        try await root.pick("Borealis")
        var question = try await root.alert()
        XCTAssertEqual(question.title, "Fly Bench 2 in Borealis?")
        XCTAssertEqual(question.message, "Borealis's settings are sent to the board the next time it is connected and"
                       + " powered on: Pyro. Pyro: CH1 off, CH2 492ft AGL on descent, CH3 off, CH4 off."
                       + " Anything not set on Borealis is read from the board. Borealis already has a board."
                       + " The first one to connect sets what is not set yet, and the others are sent it.")
        try await question.press("Cancel")
        XCTAssertEqual(rockets.rocketOfBoard("a1b2c3d4"), atlas)

        try await root.pick("Borealis")
        question = try await root.alert()
        try await question.press("Fly Here")
        XCTAssertEqual(rockets.rocketOfBoard("a1b2c3d4"), borealis)
        let after = try await root.menuItems()
        XCTAssertEqual(after.checked, ["Borealis"])
    }

    /// It names what the board is sent. A Beetle has neither a camera nor fins.
    func testTheQuestionNamesOnlyWhatTheBoardHas() async throws {
        rockets.edit(borealis, own: [.camera, .pid, .imuRate]) { _ in }
        let root = await host(page("a1b2c3d4"))
        try await root.pick("Borealis")
        let question = try await root.alert()
        XCTAssertEqual(question.message, "Borealis's settings are sent to the board the next time it is connected and"
                       + " powered on: IMU rate. Pyro channels, and anything else not set on Borealis, are read from"
                       + " the board.")
    }

    func testTheQuestionIsInTheUsersUnits() async throws {
        defaults.set("metric", forKey: "unitSystem")
        rockets.edit(borealis) { $0.pyro2Enabled = true; $0.pyro2TriggerMode = 1; $0.pyro2TriggerValue = 150 }
        let root = await host(page("a1b2c3d4"))
        try await root.pick("Borealis")
        let question = try await root.alert()
        XCTAssertTrue(question.message?.contains("CH2 150m AGL on descent") ?? false, question.message ?? "")
    }

    /// The question can't change its words: when they no longer hold it closes,
    /// and the next one says it.
    func testAQuestionThatNoLongerHoldsCloses() async throws {
        let root = await host(page("a1b2c3d4"))
        try await root.pick("Borealis")
        _ = try await root.alert()
        rockets.edit(borealis) { $0.pyro1Enabled = true; $0.pyro1TriggerValue = 2 }
        await settle(0.5)
        XCTAssertNil(root.presentedViewController)
        XCTAssertEqual(rockets.rocketOfBoard("a1b2c3d4"), atlas)

        try await root.pick("Borealis")
        let question = try await root.alert()
        XCTAssertTrue(question.message?.contains("Pyro: CH1 2.0s after apogee, CH2 off") ?? false,
                      "\(question.message ?? "")")
        try await question.press("Fly Here")
        XCTAssertEqual(rockets.rocketOfBoard("a1b2c3d4"), borealis)
    }

    /// Said, not asked. Nothing is sent again.
    func testPickingTheRocketItFliesInChangesNothing() async throws {
        rockets.edit(atlas) { $0.imuRateHz = 960 }
        rockets.delivered([.imuRate], to: "a1b2c3d4")
        let root = await host(page("a1b2c3d4"))
        try await root.pick("Atlas")
        let answer = try await root.alert()
        XCTAssertEqual(answer.title, "Bench 2 flies in this rocket now.")
        XCTAssertEqual(answer.actions.map(\.title), ["OK"])
        try await answer.press("OK")
        XCTAssertEqual(rockets.rocketOfBoard("a1b2c3d4"), atlas)
        XCTAssertEqual(rockets.owed(to: "a1b2c3d4"), [])
    }

    func testPickingUnassignedAsksFirst() async throws {
        let root = await host(page("a1b2c3d4"))
        for answer in ["Cancel", "Unassign"] {
            try await root.pick("Unassigned")
            let question = try await root.alert()
            XCTAssertEqual(question.title, "Take Bench 2 out of Atlas?")
            XCTAssertEqual(question.message, BoardText.unassignMessage(rocket: "Atlas"))
            XCTAssertEqual(rockets.rocketOfBoard("a1b2c3d4"), atlas)
            try await question.press(answer)
        }
        XCTAssertNil(rockets.rocketOfBoard("a1b2c3d4"))
        XCTAssertEqual(rockets.lastRocket(of: "a1b2c3d4"), atlas)

        let menu = try await root.menuItems()
        XCTAssertEqual(menu.checked, ["Unassigned"])
        try await root.pick("Unassigned")
        let asked = await root.hasAlert()
        XCTAssertFalse(asked, "it is in none")
    }

    func testANewRocketIsNamedAndReadsTheBoard() async throws {
        let root = await host(page("a1b2c3d4"))
        try await root.pick("New Rocket")
        let question = try await root.alert()
        XCTAssertEqual(question.title, "New Rocket")
        XCTAssertEqual(question.message, "Name the rocket Bench 2 flies in. The board's settings, pyro channels included,"
                       + " are read into the new rocket the next time it is connected and powered on.")
        XCTAssertEqual(question.textFields?.first?.text, "Bench 2")
        try await question.press("Fly Here")
        let rocket = try XCTUnwrap(rockets.rocket(rockets.rocketOfBoard("a1b2c3d4")))
        XCTAssertEqual(rocket.name, "Bench 2")
        XCTAssertEqual(rockets.owned(by: rocket.id), [])
    }

    /// Not connected: the board gets its name at its next connect.
    func testABoardIsRenamedOnItsPage() async throws {
        let root = await host(page("a1b2c3d4"))
        try await root.tap("Rename…")
        let prompt = try await root.alert()
        XCTAssertEqual(prompt.title, "Rename Device")
        XCTAssertEqual(prompt.message, "The device is offline. The name applies at its next connect.")
        let field = try XCTUnwrap(prompt.textFields?.first)
        XCTAssertEqual(field.text, "Bench 2")
        field.text = "Bench 3"
        field.sendActions(for: .editingChanged)
        try await prompt.press("Save")
        XCTAssertEqual(known.device(for: "a1b2c3d4")?.pendingName, "Bench 3")
        XCTAssertTrue(root.labels.contains("Rename to “Bench 3” queued for the next connect."), "\(root.labels)")
    }

    func testForgettingABoardTakesItOutOfItsRocket() async throws {
        rockets.edit(atlas) { $0.imuRateHz = 960 }
        let root = await host(page("a1b2c3d4"))
        for answer in ["Cancel", "Forget Device"] {
            XCTAssertNotNil(known.device(for: "a1b2c3d4"))
            try await root.tap("Forget This Device")
            let question = try await root.alert()
            XCTAssertEqual(question.title, "Forget “Bench 2”?")
            XCTAssertEqual(question.message, "It leaves Atlas, which keeps its settings. The board is set up as new at"
                           + " its next connect.")
            XCTAssertEqual(rockets.rocketOfBoard("a1b2c3d4"), atlas)
            try await question.press(answer)
        }
        XCTAssertNil(known.device(for: "a1b2c3d4"))
        XCTAssertNil(rockets.rocketOfBoard("a1b2c3d4"))
        XCTAssertEqual(rockets.owned(by: atlas), [.imuRate])
    }

    /// A base station has no rocket to leave, and a board in none leaves none.
    func testWhatForgettingADeviceSays() throws {
        baseStation()
        let station = try XCTUnwrap(known.device(for: "c0ffee01"))
        XCTAssertEqual(station.forgetTitle, "Forget “Ground”?")
        XCTAssertNil(station.forgetMessage(rockets: rockets))
        rockets.unassignBoard("a1b2c3d4")
        XCTAssertEqual(try XCTUnwrap(known.device(for: "a1b2c3d4")).forgetMessage(rockets: rockets),
                       "The board is set up as new at its next connect.")
    }

    // MARK: - Setup

    /// A board that is set up, of the family its revision says.
    private func board(_ unitID: String, _ name: String, _ revision: String?, boardID: UInt8) {
        known.deviceDidReportIdentity(unitID: unitID, name: name, deviceType: .rocket, networkID: 5, rocketID: boardID,
                                      pusher: nil)
        if let revision {
            known.deviceDidReportFlightComputer(unitID: unitID, fcFirmware: "test", fcBoard: revision, ocBoard: revision)
        }
        known.markProvisioned(unitID)
    }

    private func baseStation() {
        known.deviceDidReportIdentity(unitID: "c0ffee01", name: "Ground", deviceType: .baseStation, networkID: 5,
                                      rocketID: 0, pusher: nil)
        known.markProvisioned("c0ffee01")
    }

    private func page(_ unitID: String) -> some View { KnownDeviceDetailView(unitID: unitID, fleet: fleet) }

    private func host<V: View>(_ view: V) async -> UIViewController {
        let scene = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first
        let w = scene.map { UIWindow(windowScene: $0) } ?? UIWindow()
        // High enough for a List to build every row.
        w.frame = CGRect(x: 0, y: 0, width: 390, height: 1600)
        let controller = UIHostingController(rootView: NavigationStack { view }
            .environmentObject(rockets)
            .environmentObject(fleet)
            .environmentObject(PreflightStore(directory: directory.appendingPathComponent("preflight")))
            .environmentObject(ActiveRocketSyncer())
            .defaultAppStorage(defaults))
        w.rootViewController = controller
        w.makeKeyAndVisible()
        window?.isHidden = true
        window = w
        await settle()
        return controller
    }
}
