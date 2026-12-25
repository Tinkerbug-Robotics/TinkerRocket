//
//  RollWaypointFieldsTests.swift
//  TinkerRocketAppTests
//
//  A roll waypoint's fields in the settings: what is typed there is the
//  waypoint's or changes nothing, and the waypoints stay in the order they are
//  shown in. (SettingsLimits holds back a list that is out of order and says
//  so.) Hosted, and async for the teardown (iOS 26.2, see
//  SettingsNavigationTests).
//

import SwiftUI
import XCTest
@testable import TinkerRocketApp

@MainActor
final class RollWaypointFieldsTests: XCTestCase {

    private var directory: URL!
    private var suiteName: String!
    private var defaults: UserDefaults!
    private var window: UIWindow?
    private var store: RocketProfileStore!
    private var atlas: UUID!

    override func setUp() async throws {
        directory = FileManager.default.temporaryDirectory
            .appendingPathComponent("RollWaypointFieldsTests-\(UUID().uuidString)", isDirectory: true)
        suiteName = "RollWaypointFieldsTests-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suiteName)
        store = RocketProfileStore(directory: directory, defaults: defaults)
        atlas = store.addRocket(name: "Atlas").id
        store.edit(atlas) {
            $0.useAngleControl = true
            $0.rollWaypoints = [RollWaypoint(timeSeconds: 1.25, angleDeg: 45),
                                RollWaypoint(timeSeconds: 3.75, angleDeg: 90)]
        }
    }

    override func tearDown() async throws {
        window?.isHidden = true
        window = nil
        try? FileManager.default.removeItem(at: directory)
        defaults.removePersistentDomain(forName: suiteName)
    }

    private var waypoints: [[Float]] {
        store.settings(of: atlas)!.rollWaypoints.map { [$0.timeSeconds, $0.angleDeg] }
    }

    /// The decimal pad has a comma in many countries.
    func testACommaIsADecimalPoint() async throws {
        let root = try await openControlTab()
        try await enter("5,5", over: "3.75", in: root)
        XCTAssertEqual(waypoints, [[1.25, 45], [5.5, 90]])
        try await enter("-12,5", over: "90", in: root)
        XCTAssertEqual(waypoints, [[1.25, 45], [5.5, -12.5]])
    }

    /// No number: the waypoint keeps its own, and the field shows it again.
    func testAFieldThatIsNoNumberChangesNothing() async throws {
        let root = try await openControlTab()
        for text in ["", "2.5.1", "nan"] {
            try await enter(text, over: "3.75", in: root)
            XCTAssertEqual(waypoints, [[1.25, 45], [3.75, 90]], text)
            XCTAssertNoThrow(try field("3.75", in: root), text)
        }
        try await enter("", over: "90", in: root)
        XCTAssertEqual(waypoints, [[1.25, 45], [3.75, 90]])
    }

    /// Put in order, the waypoints would be another profile than the one on the
    /// screen. It is kept, and not sent.
    func testATimeOutOfOrderStaysWhereItIs() async throws {
        let root = try await openControlTab()
        try await enter("0.5", over: "3.75", in: root)
        XCTAssertEqual(waypoints, [[1.25, 45], [0.5, 90]])
        let settings = try XCTUnwrap(store.settings(of: atlas))
        XCTAssertEqual(SettingsLimits.notSentText(.rollProfile, settings),
                       "Roll profile not sent: each Time must be 0 to 600 s, and not before the one above it. "
                           + "Change it in the rocket's settings.")
    }

    // MARK: - The screen

    /// The settings of Atlas with nothing connected, on the tab with the roll
    /// profile.
    private func openControlTab() async throws -> UIViewController {
        let scene = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first
        let w = scene.map { UIWindow(windowScene: $0) } ?? UIWindow()
        w.frame = CGRect(x: 0, y: 0, width: 390, height: 3200)
        let root = UIHostingController(rootView: SettingsView(
            device: BLEDevice(peripheral: nil, name: "TR-R-Test"), rocketId: atlas)
            .environmentObject(store)
            .environmentObject(ActiveRocketSyncer())
            .environmentObject(BLEFleet()))
        w.rootViewController = root
        w.makeKeyAndVisible()
        window = w
        await settle()
        let tabs = try XCTUnwrap(views(UISegmentedControl.self, in: root.view).first, "no tabs")
        tabs.selectedSegmentIndex = try XCTUnwrap((0..<tabs.numberOfSegments).first {
            tabs.titleForSegment(at: $0) == "Control"
        }, "no Control tab")
        tabs.sendActions(for: .valueChanged)
        await settle()
        return root
    }

    private func field(_ text: String, in root: UIViewController) throws -> UITextField {
        let shown = views(UITextField.self, in: root.view)
        return try XCTUnwrap(shown.first { $0.text == text }, "\(shown.map { $0.text ?? "" })")
    }

    /// Types over what the field with `text` holds, and leaves it.
    private func enter(_ new: String, over text: String, in root: UIViewController) async throws {
        let field = try field(text, in: root)
        field.becomeFirstResponder()
        await settle(0.3)
        field.selectedTextRange = field.textRange(from: field.beginningOfDocument, to: field.endOfDocument)
        if new.isEmpty { field.deleteBackward() } else { field.insertText(new) }
        await settle(0.3)
        field.resignFirstResponder()
        await settle(0.3)
    }

    /// Those shown: a list keeps the rows it took off the screen, hidden.
    private func views<T: UIView>(_ type: T.Type, in view: UIView) -> [T] {
        if view.isHidden { return [] }
        return ((view as? T).map { [$0] } ?? []) + view.subviews.flatMap { views(type, in: $0) }
    }

    private func settle(_ seconds: TimeInterval = 0.5) async {
        try? await Task.sleep(nanoseconds: UInt64(seconds * 1_000_000_000))
    }
}
