//
//  NetworkViewTests.swift
//  TinkerRocketAppTests
//
//  The Network page as it is drawn (user 2026-12-27): the app's network, its
//  name and ID changed apart, every board's state against it, and the move of
//  all of them. And the two rows that open it: My Devices' and the one in a
//  connected device's Settings. Hosted, and async for the teardown (iOS 26.2,
//  see SettingsNavigationTests).
//

import SwiftUI
import XCTest
@testable import TinkerRocketApp

@MainActor
final class NetworkViewTests: XCTestCase {

    private var directory: URL!
    private var suiteName: String!
    private var defaults: UserDefaults!
    private var window: UIWindow?
    private var automationWas: Int32?
    private var rockets: RocketProfileStore!
    private var known: KnownDeviceStore!
    private var fleet: BLEFleet!

    /// Network "Test Field", ID 5, with a board ("Bench 2") and a base station
    /// ("Ground") on it.
    override func setUp() async throws {
        automationWas = try XCTUnwrap(AccessibilityAutomation.get(), "no accessibility automation setting")
        AccessibilityAutomation.set(1)
        directory = FileManager.default.temporaryDirectory
            .appendingPathComponent("NetworkViewTests-\(UUID().uuidString)", isDirectory: true)
        suiteName = "NetworkViewTests-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suiteName)
        defaults.set("Test Field", forKey: "networkName")
        defaults.set(5, forKey: "networkID")
        rockets = RocketProfileStore(directory: directory, defaults: defaults)
        known = KnownDeviceStore(defaults: defaults)
        fleet = BLEFleet(knownDevices: known)
        device("a1b2c3d4", "Bench 2", .rocket, on: 5)
        device("c0ffee01", "Ground", .baseStation, on: 5)
    }

    override func tearDown() async throws {
        fleet.devices.removeAll()
        window?.isHidden = true
        window = nil
        if let was = automationWas { AccessibilityAutomation.set(was) }
        automationWas = nil
        try? FileManager.default.removeItem(at: directory)
        defaults.removePersistentDomain(forName: suiteName)
    }

    // MARK: - The page

    func testThePageShowsTheNetworkAndWhereEachBoardStands() async throws {
        device("5e6f7a8b", "Backup", .rocket, on: 9)
        let root = await host(NetworkView(fleet: fleet))
        let shown = root.labels
        for text in ["Name, Test Field", "ID, 5", NetworkCopy.changeNameOrID,
                     NetworkCopy.networkFooter(savedID: 5, typedID: nil)] {
            XCTAssertTrue(shown.contains(text), "no \(text) in \(shown)")
        }
        XCTAssertTrue(row("Bench 2", in: shown).contains("On this network"), "\(shown)")
        XCTAssertTrue(row("Ground", in: shown).contains("On this network"), "\(shown)")
        XCTAssertTrue(row("Backup", in: shown).contains("On ID 9"), "\(shown)")
        XCTAssertTrue(root.buttons.contains("Move all devices to ID 5"), "\(root.buttons)")
        XCTAssertTrue(shown.contains(NetworkCopy.devicesFooter(toMove: 1, queued: 0, total: 3)), "\(shown)")
    }

    func testWithEveryBoardOnTheNetworkNothingIsOfferedToMove() async throws {
        let root = await host(NetworkView(fleet: fleet))
        XCTAssertFalse(root.buttons.contains { $0.hasPrefix("Move all devices") }, "\(root.buttons)")
        XCTAssertTrue(root.labels.contains("All your devices are on this network."), "\(root.labels)")
    }

    /// A device that connected once and was never set up is not in My Devices:
    /// neither screen lists it, counts it or offers to move it.
    func testADeviceThatWasNeverSetUpIsLeftAlone() async throws {
        known.deviceDidReportIdentity(unitID: "0ddba110", name: "Drawer", deviceType: .rocket, networkID: 9,
                                      rocketID: 3, pusher: nil)
        XCTAssertEqual(known.device(for: "0ddba110")?.isOffNetwork(5), true)

        var root = await host(NetworkView(fleet: fleet))
        XCTAssertFalse(root.labels.contains { $0.hasPrefix("Drawer") }, "\(root.labels)")
        XCTAssertFalse(root.buttons.contains { $0.hasPrefix("Move all devices") }, "\(root.buttons)")
        XCTAssertTrue(root.labels.contains("All your devices are on this network."), "\(root.labels)")

        root = await host(DeviceManagerView(fleet: fleet))
        XCTAssertFalse(root.labels.contains { $0.hasPrefix("Drawer") }, "\(root.labels)")
        XCTAssertFalse(root.buttons.contains { $0.hasPrefix("Move all devices") }, "\(root.buttons)")
        XCTAssertFalse(root.labels.contains { $0.contains("on a different network ID") }, "\(root.labels)")
    }

    /// The name is the app's label: the ID stays, and no board has to move.
    func testARenameKeepsTheID() async throws {
        XCTAssertNotEqual(networkIdForName("Club Field"), 5, "a name whose own ID is another one")
        let root = await host(NetworkView(fleet: fleet))
        try await root.tap(NetworkCopy.changeNameOrID)
        XCTAssertEqual(root.fields, ["Test Field", "5"])
        try await root.type("Club Field", over: "Test Field")
        try await root.tap("Save")

        XCTAssertEqual(defaults.string(forKey: "networkName"), "Club Field")
        XCTAssertEqual(defaults.integer(forKey: "networkID"), 5)
        XCTAssertTrue(root.labels.contains("Name, Club Field"), "\(root.labels)")
        XCTAssertTrue(root.fields.isEmpty, "the fields are put away")
        XCTAssertFalse(root.buttons.contains { $0.hasPrefix("Move all devices") }, "\(root.buttons)")
    }

    /// A typed ID changes the app only. The boards then stand on the old one,
    /// and "Move all devices" tells the connected one now and queues the other.
    func testATypedIDIsSavedAndTheBoardsFollowWithMoveAll() async throws {
        let board = BLEDevice(peripheral: nil, name: "TR-R-Bench 2")
        board.unitID = "a1b2c3d4"
        board.isConnected = true
        var sent: [Data] = []
        board.commandTap = { cmd, payload in sent.append(Data([cmd]) + payload) }
        fleet.devices.append(board)

        let root = await host(NetworkView(fleet: fleet))
        try await root.tap(NetworkCopy.changeNameOrID)
        try await root.type("77", over: "5")
        XCTAssertTrue(root.labels.contains(NetworkCopy.networkFooter(savedID: 5, typedID: 77)), "\(root.labels)")
        try await root.tap("Save")

        XCTAssertEqual(defaults.integer(forKey: "networkID"), 77)
        XCTAssertEqual(defaults.string(forKey: "networkName"), "Test Field")
        XCTAssertTrue(sent.isEmpty, "saving tells no board")
        var shown = root.labels
        XCTAssertTrue(row("Bench 2", in: shown).contains("On ID 5"), "\(shown)")
        XCTAssertTrue(row("Ground", in: shown).contains("On ID 5"), "\(shown)")
        XCTAssertTrue(shown.contains(NetworkCopy.devicesFooter(toMove: 2, queued: 0, total: 2)), "\(shown)")

        try await root.tap("Move all devices to ID 77")
        XCTAssertEqual(sent, [Data([41, 77])], "the connected board is told now")
        XCTAssertEqual(known.device(for: "a1b2c3d4")?.networkID, 77)
        XCTAssertEqual(known.device(for: "c0ffee01")?.networkID, 5, "the base station is not connected")
        XCTAssertEqual(known.device(for: "c0ffee01")?.pendingNetworkID, 77)
        shown = root.labels
        XCTAssertTrue(row("Bench 2", in: shown).contains("On this network"), "\(shown)")
        XCTAssertTrue(row("Ground", in: shown).contains("On ID 5 until its next Bluetooth connection"), "\(shown)")
        XCTAssertTrue(shown.contains(NetworkCopy.devicesFooter(toMove: 0, queued: 1, total: 2)), "\(shown)")
        XCTAssertFalse(root.buttons.contains { $0.hasPrefix("Move all devices") }, "\(root.buttons)")
    }

    func testAnIDThatIsNoIDIsNotSaved() async throws {
        let root = await host(NetworkView(fleet: fleet))
        try await root.tap(NetworkCopy.changeNameOrID)
        XCTAssertFalse(root.labels.contains(NetworkCopy.idInvalid), "\(root.labels)")
        var typed = "5"
        for bad in ["0", "256", "4x"] {
            try await root.type(bad, over: typed)
            typed = bad
            XCTAssertTrue(root.labels.contains(NetworkCopy.idInvalid), "\(bad): \(root.labels)")
            try await root.tap("Save", disabled: true)
            XCTAssertEqual(defaults.integer(forKey: "networkID"), 5, bad)
        }
        try await root.tap("Cancel")
        XCTAssertEqual(defaults.integer(forKey: "networkID"), 5)
        XCTAssertTrue(root.fields.isEmpty)
    }

    func testANameIsNeeded() async throws {
        let root = await host(NetworkView(fleet: fleet))
        try await root.tap(NetworkCopy.changeNameOrID)
        try await root.type("  ", over: "Test Field")
        try await root.tap("Save", disabled: true)
        XCTAssertEqual(defaults.string(forKey: "networkName"), "Test Field")
    }

    /// Each tap gives another ID: never the saved one, nor the one it shows.
    func testPickAnotherIDGivesAnotherOne() async throws {
        let root = await host(NetworkView(fleet: fleet))
        try await root.tap(NetworkCopy.changeNameOrID)
        var before = "5"
        for _ in 0..<12 {
            try await root.tap(NetworkCopy.pickAnotherID)
            let picked = try XCTUnwrap(root.fields.last)
            let id = try XCTUnwrap(AppNetwork.id(fromText: picked), picked)
            XCTAssertNotEqual(id, 5)
            XCTAssertNotEqual(picked, before)
            before = picked
        }
        XCTAssertEqual(defaults.integer(forKey: "networkID"), 5, "nothing is saved before Save")
    }

    // MARK: - Another owner's board, and a new one

    /// It is where its owner has it: neither screen marks it or moves it.
    func testAnotherOwnersBoardIsNotMoved() async throws {
        device("5e6f7a8b", "Backup", .rocket, on: 9)
        device("0ddba110", "Dana's", .rocket, on: 9)
        fleet.owners.note(BoardOwner(state: .code, label: "abcd"), for: "0ddba110")
        var root = await host(NetworkView(fleet: fleet))
        XCTAssertTrue(row("Dana's", in: root.labels).contains("On ID 9, its owner's network"), "\(root.labels)")
        try await root.tap("Move all devices to ID 5")
        XCTAssertEqual(["5e6f7a8b", "0ddba110"].map { known.device(for: $0)?.pendingNetworkID }, [5, nil])

        known.setNetworkID(9, for: "5e6f7a8b", pusher: nil)
        root = await host(DeviceManagerView(fleet: fleet))
        XCTAssertTrue(root.labels.contains(NetworkCopy.mismatchCount(1)), "\(root.labels)")
        try await root.tap("Move all devices to ID 5")
        XCTAssertEqual(["5e6f7a8b", "0ddba110"].map { known.device(for: $0)?.pendingNetworkID }, [5, nil])
    }

    /// Its base station and its owner's other boards are there: it is moved only
    /// when the user has said so, and Save waits for that. Its ID goes with the
    /// network, unless the user has typed one.
    func testANewBoardOnAnotherNetworkIsMovedOnlyWhenPicked() async throws {
        for moves in [false, true] {
            let unitID = moves ? "BOARD2" : "BOARD1"
            let board = BLEDevice(peripheral: nil, name: "TR-R-\(unitID)")
            // "Bench 2" has this ID on the app's network.
            board.receive(report: "config_identity", ["uid": unitID, "un": unitID, "nid": 7, "rid": 2, "dt": "R"])
            known.deviceDidReportIdentity(unitID: unitID, name: unitID, deviceType: .rocket, networkID: 7,
                                          rocketID: 2, pusher: nil)
            let root = await host(DeviceProvisioningSheet(device: board, store: known))
            XCTAssertTrue(root.labels.contains(NetworkCopy.moveFooter(isBaseStation: false, from: 7)), "\(root.labels)")
            try await root.pick("New rocket")
            try await root.tap("Save & Connect", disabled: true)
            // Changing one's mind about it leaves nothing behind.
            for pick in [!moves, moves] {
                try await root.pick(pick ? "Move to Test Field · 5" : "Stay on ID 7", menu: 1)
            }
            try await root.tap("Save & Connect")
            let rec = try XCTUnwrap(known.device(for: unitID))
            XCTAssertEqual(rec.effectiveNetworkID, moves ? 5 : 7)
            XCTAssertEqual(rec.effectiveRocketID, moves ? 1 : 2)
            XCTAssertTrue(rec.provisioned)
        }
    }

    // MARK: - The rows that open it

    func testMyDevicesShowsTheNetworkAndOpensThePage() async throws {
        let root = await host(DeviceManagerView(fleet: fleet))
        let shown = root.labels
        XCTAssertTrue(shown.contains("Name, Test Field"), "\(shown)")
        XCTAssertTrue(shown.contains("ID, 5"), "\(shown)")
        XCTAssertFalse(root.buttons.contains("Change network name…"), "\(root.buttons)")

        try await root.tap(NetworkCopy.changeNetwork)
        XCTAssertTrue(root.buttons.contains(NetworkCopy.changeNameOrID), "\(root.buttons)")
        XCTAssertTrue(root.labels.contains("All your devices are on this network."), "\(root.labels)")
    }

    /// Where a board's network problem shows, the row that leads to the fix is
    /// there too, problem or not.
    func testADevicesSettingsOpenThePage() async throws {
        let base = BLEDevice(peripheral: nil, name: "TR-B-Ground")
        base.isConnected = true
        fleet.devices.append(base)
        XCTAssertTrue(base.isBaseStation)
        base.receive(report: "config_identity", ["uid": "c0ffee01", "un": "Ground", "nid": 5, "rid": 0, "dt": "B"])

        let root = await host(SettingsView(device: base))
        let shown = root.labels
        XCTAssertTrue(shown.isSuperset(of: ["Your Network, Test Field · 5", "Base Station, 5"]), "\(shown)")
        XCTAssertTrue(shown.contains(NetworkCopy.settingsFooter(rocketIsOff: false, stationIsOff: false)), "\(shown)")
        XCTAssertFalse(root.buttons.contains { $0.hasPrefix("Set ") }, "\(root.buttons)")

        try await root.tap(NetworkCopy.changeNetwork)
        XCTAssertTrue(root.buttons.contains(NetworkCopy.changeNameOrID), "\(root.buttons)")
        XCTAssertTrue(row("Ground", in: root.labels).contains("On this network"), "\(root.labels)")
    }

    /// Its setup was skipped: it hears nobody, and My Devices is out of reach
    /// while it is connected.
    func testABaseStationOnNoNetworkIsPutOnTheApps() async throws {
        let base = connect("c0ffee01", "Ground", .baseStation, on: 0, boardID: 0)
        let root = await host(SettingsView(device: base))
        XCTAssertTrue(root.labels.contains(NetworkCopy.settingsFooter(rocketIsOff: false, stationIsOff: true)),
                      "\(root.labels)")
        try await root.tap(NetworkCopy.moveBoard("Base Station", to: "Test Field", id: 5))
        XCTAssertEqual(sent, [.init(41, [5])])
    }

    func testTheBoardsNameAndIDAreChangedWhileItIsConnected() async throws {
        let board = connect("a1b2c3d4", "Bench 2", .rocket, on: 5, boardID: 3)
        let root = await host(SettingsView(device: board))
        try await root.tap("\(NetworkCopy.nameAndBoardID), Bench 2 · 3")
        await settle(0.6)
        let shown = root.labels
        XCTAssertTrue(shown.isSuperset(of: ["Rename…", "ID: 3"]), "\(shown)")
        // Its rocket and its network are in Settings itself, and it is not
        // forgotten while it is connected.
        XCTAssertTrue(shown.isDisjoint(with: ["Current Rocket", "Forget This Device"]), "\(shown)")
        XCTAssertFalse(shown.contains { $0.hasPrefix(NetworkCopy.thisDevice) }, "\(shown)")

        try await root.tap("Rename…")
        let prompt = try await root.alert()
        prompt.textFields?.first?.text = "Atlas board"
        prompt.textFields?.first?.sendActions(for: .editingChanged)
        try await prompt.press("Save")
        XCTAssertEqual(sent, [.init(40, Array("Atlas board".utf8))])
        try await root.goBack()
        XCTAssertTrue(root.buttons.contains("\(NetworkCopy.nameAndBoardID), Atlas board · 3"), "\(root.buttons)")
    }

    /// It has no Board ID.
    func testTheBaseStationsPageHasItsNameOnly() async throws {
        let base = connect("c0ffee01", "Ground", .baseStation, on: 5, boardID: 0)
        let root = await host(SettingsView(device: base))
        XCTAssertFalse(root.buttons.contains { $0.hasPrefix(NetworkCopy.nameAndBoardID) }, "\(root.buttons)")
        try await root.tap("\(NetworkCopy.baseStationName), Ground")
        await settle(0.6)
        XCTAssertTrue(root.labels.contains("Rename…"), "\(root.labels)")
        XCTAssertFalse(root.labels.contains(BoardIDText.title), "\(root.labels)")
    }

    // MARK: - Setup

    private struct Command: Equatable {
        let id: UInt8
        let payload: [UInt8]
        init(_ id: UInt8, _ payload: [UInt8]) { self.id = id; self.payload = payload }
    }
    /// The commands that changed who a board is.
    private var sent: [Command] = []

    /// A device that is connected and has said who it is.
    private func connect(_ unitID: String, _ name: String, _ type: BLEDeviceType, on networkID: Int,
                         boardID: Int) -> BLEDevice {
        let isBase = type == .baseStation
        let board = BLEDevice(peripheral: nil, name: isBase ? "TR-B-Ground" : "TR-R-Bench")
        board.isConnected = true
        fleet.devices.append(board)
        board.fleet = fleet
        board.receive(report: "config_identity", ["uid": unitID, "un": name, "nid": networkID, "rid": boardID,
                                                  "dt": isBase ? "B" : "R"])
        board.commandTap = { [weak self] cmd, payload in
            if (40...42).contains(cmd) { self?.sent.append(Command(cmd, Array(payload))) }
        }
        return board
    }

    /// A device that is set up, as last read on this network ID.
    private func device(_ unitID: String, _ name: String, _ type: BLEDeviceType, on networkID: UInt8) {
        known.deviceDidReportIdentity(unitID: unitID, name: name, deviceType: type, networkID: networkID,
                                      rocketID: type == .rocket ? 2 : 0, pusher: nil)
        known.markProvisioned(unitID)
    }

    /// The label of the row that names this device.
    private func row(_ name: String, in labels: Set<String>) -> String {
        labels.first { $0.hasPrefix(name) } ?? ""
    }

    private func host<V: View>(_ view: V) async -> UIViewController {
        let scene = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first
        let w = scene.map { UIWindow(windowScene: $0) } ?? UIWindow()
        // High enough for a List to build every row.
        w.frame = CGRect(x: 0, y: 0, width: 390, height: 5000)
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
