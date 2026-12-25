//
//  RocketPickerTests.swift
//  TinkerRocketAppTests
//
//  With a board connected directly, the Rockets screen (the dashboard's
//  rocket button) is only a picker: the rockets, a check on the one the board
//  flies in, New Rocket, and Edit Rockets (user, 2026-12-05: "just let me pick
//  the rocket I want to fly this board in this time"). The sync status and
//  calibration prompts moved to Settings' General tab (RocketSyncSection).
//

import SwiftUI
import XCTest
@testable import TinkerRocketApp

@MainActor
final class RocketPickerTests: XCTestCase {

    private typealias LinkedDevice = FirmwareUpdateLiveDeviceTests.LinkedDevice

    private var tempDir: URL!
    private var suiteName: String!
    private var defaults: UserDefaults!
    private var window: UIWindow?
    /// The simulator's accessibility automation setting before setUp turned
    /// it on; put back in tearDown.
    private var automationWas: Int32?

    override func setUpWithError() throws {
        automationWas = try XCTUnwrap(AccessibilityAutomation.get(), "no accessibility automation setting")
        AccessibilityAutomation.set(1)
        tempDir = FileManager.default.temporaryDirectory
            .appendingPathComponent("RocketPickerTests-\(UUID().uuidString)", isDirectory: true)
        suiteName = "RocketPickerTests-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suiteName)
    }

    override func tearDown() async throws {
        if let presented = window?.rootViewController?.presentedViewController {
            presented.dismiss(animated: false)
        }
        window?.isHidden = true
        window = nil
        if let was = automationWas { AccessibilityAutomation.set(was) }
        automationWas = nil
        try? FileManager.default.removeItem(at: tempDir)
        defaults.removePersistentDomain(forName: suiteName)
    }

    // MARK: - Tests

    func testWithABoardConnectedTheScreenIsOnlyThePicker() async throws {
        let setup = makeBoardInRocket()
        let root = await host(RocketProfileView(device: setup.device), setup)
        let list = try XCTUnwrap(collectionViews(root.view).first, "no list drawn")

        XCTAssertEqual(list.numberOfSections, 2, "the rockets, then Edit Rockets: no sync section on top")
        XCTAssertEqual(list.numberOfItems(inSection: 0), 3, "Atlas, Borealis and New Rocket")
        XCTAssertEqual(list.numberOfItems(inSection: 1), 1, "Edit Rockets")
        XCTAssertEqual(navigation(root)?.topViewController?.navigationItem.title, "Choose Rocket")
        XCTAssertTrue(root.labels.contains("Its settings are in Settings once it is in a rocket."), "\(root.labels)")
    }

    func testTappingAnotherRocketAsksFirstThenFliesTheBoardThere() async throws {
        let setup = makeBoardInRocket()
        let root = await host(RocketProfileView(device: setup.device), setup)

        try await root.tap("Borealis")
        let dialog = try await root.alert()
        XCTAssertEqual(dialog.title, "Fly RC V9 in Borealis?")
        XCTAssertEqual(setup.store.rocketOfBoard("BOARD1"), setup.atlas.id, "nothing moves before the confirm")

        try await dialog.press("Fly Here")
        await settle()
        XCTAssertEqual(setup.store.rocketOfBoard("BOARD1"), setup.borealis.id)
    }

    func testCancellingLeavesTheBoardWhereItWas() async throws {
        let setup = makeBoardInRocket()
        let root = await host(RocketProfileView(device: setup.device), setup)

        try await root.tap("Borealis")
        let dialog = try await root.alert()
        try await dialog.press("Cancel")
        await settle()

        XCTAssertEqual(setup.store.rocketOfBoard("BOARD1"), setup.atlas.id)
    }

    func testTappingTheRocketItFliesInAsksNothingAndMovesNothing() async throws {
        let setup = makeBoardInRocket()
        let root = await host(RocketProfileView(device: setup.device), setup)

        try await root.tap("Atlas")
        let asked = await root.hasAlert()

        XCTAssertFalse(asked, "no question for the rocket it already flies in")
        XCTAssertEqual(setup.store.rocketOfBoard("BOARD1"), setup.atlas.id)
    }

    /// The move message for the rocket tapped: what it sends and reads, and
    /// whether that is now (the board's flight computer runs) or later.
    func testTheConfirmSaysWhatTheMoveDoes() async throws {
        let setup = makeBoardInRocket()
        let root = await host(RocketProfileView(device: setup.device), setup)
        try await root.tap("Borealis")
        var dialog = try await root.alert()
        XCTAssertEqual(dialog.message, "The board's settings, pyro channels included, are read into Borealis"
                       + " the next time it is connected and powered on.", "Borealis owns nothing")
        try await dialog.press("Cancel")
        await settle()

        setup.device.receive(BoardPower.on.rawValue)
        setup.store.edit(setup.borealis.id) { $0.pyro1Enabled = true; $0.pyro1TriggerValue = 2; $0.cameraType = 1 }
        await settle()
        try await root.tap("Borealis")
        dialog = try await root.alert()
        XCTAssertEqual(dialog.message, "Borealis's settings are sent to the board now: Camera, Pyro."
                       + " Pyro: CH1 2.0s after apogee, CH2 off, CH3 off, CH4 off."
                       + " Anything not set on Borealis is read from the board.")

        // Its battery is pulled while the question is up, which can't change its
        // words: it closes, and the next one says it.
        setup.device.receive(BoardPower.off.rawValue)
        await settle(0.5)
        XCTAssertNil(root.presentedViewController)
        XCTAssertEqual(setup.store.rocketOfBoard("BOARD1"), setup.atlas.id)
        try await root.tap("Borealis")
        dialog = try await root.alert()
        XCTAssertTrue(dialog.message?.hasPrefix("Borealis's settings are sent to the board the next time it is connected"
                                                + " and powered on: Camera, Pyro.") ?? false, "\(dialog.message ?? "")")
        try await dialog.press("Fly Here")
        await settle()
        XCTAssertEqual(setup.store.rocketOfBoard("BOARD1"), setup.borealis.id)
    }

    func testANewRocketIsNamedAndReadsTheBoard() async throws {
        let setup = makeBoardInRocket()
        let root = await host(RocketProfileView(device: setup.device), setup)
        try await root.tap("New Rocket")
        let prompt = try await root.alert()
        XCTAssertEqual(prompt.message, "Name the rocket RC V9 flies in. The board's settings, pyro channels included,"
                       + " are read into the new rocket the next time it is connected and powered on.")
        XCTAssertEqual(prompt.textFields?.first?.text, "RC V9")
        try await prompt.press("Fly Here")
        await settle()
        let rocket = try XCTUnwrap(setup.store.rocket(setup.store.rocketOfBoard("BOARD1")))
        XCTAssertEqual(rocket.name, "RC V9")
        XCTAssertEqual(setup.store.owed(to: "BOARD1"), [], "it owns nothing to send")
    }

    /// Before it has said which one it is, there is no board to put anywhere.
    func testTheRocketsWaitForTheBoardsIdentity() async throws {
        let setup = makeBoardInRocket(identified: false)
        let root = await host(RocketProfileView(device: setup.device), setup)
        XCTAssertTrue(root.labels.contains(BoardText.identifying), "\(root.labels)")
        for row in ["Borealis", "New Rocket"] {
            try await root.tap(row, disabled: true)
            let asked = await root.hasAlert()
            XCTAssertFalse(asked, row)
        }

        setup.device.unitID = "BOARD1"
        setup.device.unitName = "RC V9"
        await settle()
        XCTAssertFalse(root.labels.contains(BoardText.identifying), "\(root.labels)")
        try await root.tap("Borealis")
        let dialog = try await root.alert()
        XCTAssertEqual(dialog.title, "Fly RC V9 in Borealis?")
    }

    /// Two flight computers, and the link of the one that is asked about drops:
    /// the question goes with it, and the picker is the other's.
    func testAQuestionAboutOneBoardIsNotLeftForTheNext() async throws {
        struct Toolbar: View {
            @EnvironmentObject var fleet: BLEFleet
            var body: some View { RocketProfileView(device: fleet.toolbarDevice) }
        }
        let setup = makeBoardInRocket()
        let link = UUID(), other = LinkedDevice(link)
        setup.fleet.linkDidConnect(other, link: link, name: "TR-R-Test")
        other.unitID = "BOARD2"
        other.unitName = "RC V10"
        let root = await host(Toolbar(), setup)
        try await root.tap("Borealis")
        _ = try await root.alert()
        setup.fleet.linkDidDrop(try XCTUnwrap(setup.device.peripheralID), name: "TR-R-Test") {}
        let asked = await root.hasAlert()
        XCTAssertFalse(asked)
        XCTAssertTrue(root.labels.contains("Fly RC V10 in"), "\(root.labels)")
        XCTAssertEqual(setup.store.rocketOfBoard("BOARD1"), setup.atlas.id)
        XCTAssertNil(setup.store.rocketOfBoard("BOARD2"))
    }

    func testWithNothingConnectedItIsTheRocketsList() async throws {
        let setup = makeBoardInRocket()
        setup.device.isConnected = false
        let root = await host(RocketProfileView(device: nil), setup)
        let list = try XCTUnwrap(collectionViews(root.view).first, "no list drawn")

        XCTAssertEqual(list.numberOfSections, 1)
        XCTAssertEqual(list.numberOfItems(inSection: 0), 3, "Atlas, Borealis and Add Rocket")
        XCTAssertEqual(navigation(root)?.topViewController?.navigationItem.title, "Rockets")
    }

    // MARK: - Setup

    private struct Setup {
        let store: RocketProfileStore
        let fleet: BLEFleet
        let syncer = ActiveRocketSyncer()
        let device: BLEDevice
        let atlas: Rocket
        let borealis: Rocket
    }

    /// Two rockets; board BOARD1 ("RC V9") flies in Atlas and is connected.
    private func makeBoardInRocket(identified: Bool = true) -> Setup {
        let store = RocketProfileStore(directory: tempDir, defaults: defaults)
        let atlas = store.addRocket(name: "Atlas")
        let borealis = store.addRocket(name: "Borealis")
        store.moveBoard("BOARD1", to: atlas.id)
        let fleet = BLEFleet(knownDevices: KnownDeviceStore(defaults: defaults))
        let link = UUID()
        let device = LinkedDevice(link)
        fleet.linkDidConnect(device, link: link, name: "TR-R-Test")
        if identified {
            device.unitID = "BOARD1"
            device.unitName = "RC V9"
        }
        let setup = Setup(store: store, fleet: fleet, device: device, atlas: atlas, borealis: borealis)
        setup.syncer.attach(device: device, store: store)
        return setup
    }

    // MARK: - Helpers

    private func host<V: View>(_ view: V, _ setup: Setup) async -> UIViewController {
        let scene = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first
        let w = scene.map { UIWindow(windowScene: $0) } ?? UIWindow()
        w.frame = CGRect(x: 0, y: 0, width: 390, height: 844)
        let controller = UIHostingController(rootView: NavigationStack { view }
            .environmentObject(setup.store)
            .environmentObject(setup.fleet)
            .environmentObject(PreflightStore(directory: tempDir.appendingPathComponent("preflight")))
            .environmentObject(setup.syncer))
        w.rootViewController = controller
        w.makeKeyAndVisible()
        window = w
        await settle()
        return controller
    }

    private func navigation(_ root: UIViewController) -> UINavigationController? {
        controllers(root).compactMap { $0 as? UINavigationController }.first
    }

    private func controllers(_ vc: UIViewController) -> [UIViewController] {
        [vc] + vc.children.flatMap(controllers)
    }

    private func collectionViews(_ view: UIView) -> [UICollectionView] {
        (view as? UICollectionView).map { [$0] } ?? view.subviews.flatMap(collectionViews)
    }

    private func settle(_ seconds: TimeInterval = 0.25) async {
        try? await Task.sleep(nanoseconds: UInt64(seconds * 1_000_000_000))
    }
}
