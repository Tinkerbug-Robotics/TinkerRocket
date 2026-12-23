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
        // A test can't fire a SwiftUI Button row by selecting its cell; it
        // activates the row's accessibility element, as VoiceOver does, and
        // SwiftUI builds those only for an accessibility client.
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
    }

    func testTappingAnotherRocketAsksFirstThenFliesTheBoardThere() async throws {
        let setup = makeBoardInRocket()
        let root = await host(RocketProfileView(device: setup.device), setup)

        try await tap("Borealis", in: root)
        let shown = await presentedAlert(root)
        let dialog = try XCTUnwrap(shown, "picking a rocket asks first")
        XCTAssertEqual(dialog.title, "Fly RC V9 in Borealis?")
        XCTAssertEqual(setup.store.rocketOfBoard("BOARD1"), setup.atlas.id, "nothing moves before the confirm")

        try press("Fly Here", in: dialog)
        await settle()
        XCTAssertEqual(setup.store.rocketOfBoard("BOARD1"), setup.borealis.id)
    }

    func testCancellingLeavesTheBoardWhereItWas() async throws {
        let setup = makeBoardInRocket()
        let root = await host(RocketProfileView(device: setup.device), setup)

        try await tap("Borealis", in: root)
        let shown = await presentedAlert(root)
        let dialog = try XCTUnwrap(shown)
        try press("Cancel", in: dialog)
        await settle()

        XCTAssertEqual(setup.store.rocketOfBoard("BOARD1"), setup.atlas.id)
    }

    func testTappingTheRocketItFliesInAsksNothingAndMovesNothing() async throws {
        let setup = makeBoardInRocket()
        let root = await host(RocketProfileView(device: setup.device), setup)

        try await tap("Atlas", in: root)
        let dialog = await presentedAlert(root, waiting: 1)

        XCTAssertNil(dialog, "no question for the rocket it already flies in")
        XCTAssertEqual(setup.store.rocketOfBoard("BOARD1"), setup.atlas.id)
    }

    /// What is sent is what the rocket owns and the board can use. (It hung on
    /// whether the board had been read in this rocket before.)
    func testTheMessageSaysWhetherSettingsAreSentOrRead() async throws {
        let setup = makeBoardInRocket()
        let root = await host(RocketProfileView(device: setup.device), setup)
        try await tap("Borealis", in: root)
        var shown = await presentedAlert(root)
        var dialog = try XCTUnwrap(shown)
        XCTAssertEqual(dialog.message, "The board's settings, pyro channels included, are read into the rocket.",
                       "Borealis owns nothing")
        try press("Cancel", in: dialog)
        await settle()

        setup.store.edit(setup.borealis.id) { $0.pyro1Enabled = true; $0.cameraType = 1 }
        await settle()
        try await tap("Borealis", in: root)
        shown = await presentedAlert(root)
        dialog = try XCTUnwrap(shown)
        XCTAssertEqual(dialog.message, "The rocket's settings are sent to the board: Camera, Pyro."
                       + " Anything not set on the rocket is read from the board.")
        try press("Cancel", in: dialog)
        XCTAssertEqual(BoardMove(owned: [.camera, .pyro], family: .beetle).text,
                       "The rocket's settings are sent to the board: Pyro."
                       + " Anything not set on the rocket is read from the board.", "a Beetle has no camera port")
        XCTAssertEqual(BoardMove(owned: Set(ConfigGroup.allCases), family: .beetle).text,
                       "The rocket's settings are sent to the board: IMU mounting, IMU rate, GNSS log, Pyro.")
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
        let device: BLEDevice
        let atlas: Rocket
        let borealis: Rocket
    }

    /// Two rockets; board BOARD1 ("RC V9") flies in Atlas and is connected.
    private func makeBoardInRocket() -> Setup {
        let store = RocketProfileStore(directory: tempDir, defaults: defaults)
        let atlas = store.addRocket(name: "Atlas")
        let borealis = store.addRocket(name: "Borealis")
        store.moveBoard("BOARD1", to: atlas.id)
        let fleet = BLEFleet()
        let device = LinkedDevice(UUID())
        device.unitID = "BOARD1"
        device.unitName = "RC V9"
        fleet.devices.append(device)
        device.isConnected = true
        return Setup(store: store, fleet: fleet, device: device, atlas: atlas, borealis: borealis)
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
            .environmentObject(ActiveRocketSyncer()))
        w.rootViewController = controller
        w.makeKeyAndVisible()
        window = w
        await settle()
        return controller
    }

    /// Tap the picker's row for `rocket` as VoiceOver does: its accessibility
    /// element ("<name>, <boards>") is activated.
    private func tap(_ rocket: String, in root: UIViewController) async throws {
        let list = try XCTUnwrap(collectionViews(root.view).first, "no list drawn")
        let rows = (0..<list.numberOfItems(inSection: 0)).compactMap {
            list.cellForItem(at: IndexPath(item: $0, section: 0))
        }
        let element = try XCTUnwrap(rows.flatMap(accessibilityElements).first {
            ($0.accessibilityLabel ?? "").hasPrefix(rocket + ",")
        }, "no row for \(rocket)")
        XCTAssertTrue(element.accessibilityActivate(), "the \(rocket) row did not take the tap")
        await settle()
    }

    private func accessibilityElements(_ element: Any) -> [NSObject] {
        guard let o = element as? NSObject else { return [] }
        let children = (o.accessibilityElements ?? []) + ((o as? UIView)?.subviews ?? [])
        return (o.isAccessibilityElement ? [o] : []) + children.flatMap(accessibilityElements)
    }

    /// The confirm the screen put up, waiting up to `waiting` seconds for it.
    private func presentedAlert(_ root: UIViewController, waiting: TimeInterval = 3) async -> UIAlertController? {
        let deadline = Date().addingTimeInterval(waiting)
        repeat {
            var top = root.presentedViewController
            while let next = top?.presentedViewController { top = next }
            if let alert = top as? UIAlertController { return alert }
            await settle(0.1)
        } while Date() < deadline
        return nil
    }

    /// Run a dialog button's action as a tap does. UIAlertAction keeps its
    /// handler private; this reads it the way UI test helpers commonly do.
    private func press(_ title: String, in alert: UIAlertController) throws {
        let action = try XCTUnwrap(alert.actions.first { $0.title == title },
                                   "no \(title) in \(alert.actions.compactMap(\.title))")
        typealias Handler = @convention(block) (UIAlertAction) -> Void
        let block = try XCTUnwrap(action.value(forKey: "handler") as AnyObject?, "\(title) has no handler")
        let handler = unsafeBitCast(block, to: Handler.self)
        alert.dismiss(animated: false)
        handler(action)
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

    private func settle(_ seconds: TimeInterval = 0.5) async {
        try? await Task.sleep(nanoseconds: UInt64(seconds * 1_000_000_000))
    }
}
