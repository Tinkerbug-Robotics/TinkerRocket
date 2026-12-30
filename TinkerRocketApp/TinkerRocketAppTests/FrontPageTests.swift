//
//  FrontPageTests.swift
//  TinkerRocketAppTests
//
//  The page with no board connected (#2157 `T10-S11`; the user approved the
//  drawing 2026-12-30): to find a board comes first, and the places that need
//  none stand under it, two across.  Android: FrontPageTest.kt.
//

import SwiftUI
import XCTest
@testable import TinkerRocketApp

@MainActor
final class FrontPageTests: XCTestCase {

    private let places = ["Rockets", "My Devices", "Saved Flights", "Saved Landings", "Preflight Checklist",
                          "Drift Prediction"]
    /// The smallest iPhone that the app runs on. All six buttons are on the first
    /// screen from 812 points on; here the last two want a short scroll.
    private let small = CGSize(width: 375, height: 667)

    private var directory: URL!
    private var suiteName: String!
    private var defaults: UserDefaults!
    private var window: UIWindow?
    private var automationWas: Int32?
    private var fleet: BLEFleet!

    override func setUp() async throws {
        automationWas = try XCTUnwrap(AccessibilityAutomation.get(), "no accessibility automation setting")
        AccessibilityAutomation.set(1)
        directory = FileManager.default.temporaryDirectory
            .appendingPathComponent("FrontPageTests-\(UUID().uuidString)", isDirectory: true)
        suiteName = "FrontPageTests-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suiteName)
        fleet = BLEFleet(knownDevices: KnownDeviceStore(defaults: defaults))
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

    func testScanLeadsAndTheButtonsStandTwoAcrossOnOneScreen() async throws {
        let height: CGFloat = 812
        let root = await host(height: height)
        fleet.bluetoothAvailability = .ready
        await settle()
        XCTAssertTrue(root.labels.contains("No devices found. Tap Scan to search."), "\(root.labels)")
        try assertInOrder(["Scan", "Available Devices", "Virtual Rocket", "Rockets", "Saved Flights",
                           "Preflight Checklist"], on: root)
        for i in stride(from: 0, to: places.count, by: 2) {
            let left = try frame(places[i], on: root), right = try frame(places[i + 1], on: root)
            XCTAssertEqual(left.minY, right.minY, accuracy: 1, places[i])
            XCTAssertEqual(left.height, right.height, accuracy: 1, places[i])
            XCTAssertEqual(left.width, right.width, accuracy: 1, places[i])
            XCTAssertLessThan(left.maxX, right.minX, places[i])
            XCTAssertGreaterThanOrEqual(left.height, 44, places[i])
        }
        XCTAssertLessThanOrEqual(try frame("Drift Prediction", on: root).maxY, height - 34, "no scrolling")
    }

    func testEachButtonOpensItsPlace() async throws {
        let root = await host()
        for place in places.dropLast() {
            try await root.tap(place)
            await settle(0.5)
            let pages = try XCTUnwrap(pages(of: root), "no pages")
            XCTAssertEqual(pages.viewControllers.count, 2, place)
            XCTAssertEqual(pages.topViewController?.navigationItem.title, place)
            try await root.goBack()
            await settle(0.5)
        }
        try await root.tap("Drift Prediction")
        for _ in 0..<60 where root.topSheet?.isBeingPresented != false { await settle(0.1) }
        XCTAssertEqual(root.topSheet.flatMap(pages)?.topViewController?.navigationItem.title, DriftPredictionView.title)
    }

    /// What the page has to say stands over the buttons, on the first screen of
    /// a small phone.
    func testTheLinesStandAboveTheButtons() async throws {
        let root = await host()
        fleet.ownerLine = .askToProtect
        fleet.bluetoothAvailability = .denied
        await settle(0.5)
        let advice = try XCTUnwrap(BluetoothAvailability.denied.advice)
        XCTAssertTrue(root.labels.contains("No devices — Bluetooth not authorized."), "\(root.labels)")
        try assertInOrder([OwnerCopy.protectTitle, "Scan", "Available Devices", "Rockets"], on: root)
        for line in [OwnerCopy.protect, advice, "Open Settings"] {
            let bottom = try frame(line, on: root).maxY
            XCTAssertLessThan(bottom, try frame("Rockets", on: root).minY, line)
            XCTAssertLessThanOrEqual(bottom, small.height, line)
        }
    }

    func testWithLargeTextTheButtonsStandOneBelowTheOther() async throws {
        let root = await host(.accessibility3, height: 3000)
        let all = try places.map { try frame($0, on: root) }
        for (above, below) in zip(all, all.dropFirst()) { XCTAssertLessThan(above.maxY, below.minY) }
        for one in all {
            XCTAssertEqual(one.minX, all[0].minX, accuracy: 1)
            XCTAssertEqual(one.maxX, all[0].maxX, accuracy: 1)
        }
    }

    // MARK: -

    private func frame(_ label: String, on root: UIViewController) throws -> CGRect {
        try root.element(label).accessibilityFrame
    }

    private func assertInOrder(_ labels: [String], on root: UIViewController, line: UInt = #line) throws {
        let tops = try labels.map { try frame($0, on: root).minY }
        XCTAssertEqual(tops, tops.sorted(), "\(labels)", line: line)
    }

    private func pages(of page: UIViewController) -> UINavigationController? {
        page as? UINavigationController ?? page.children.lazy.compactMap(pages).first
    }

    private func host(_ size: DynamicTypeSize = .large, height: CGFloat? = nil) async -> UIViewController {
        let scene = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first
        let w = scene.map { UIWindow(windowScene: $0) } ?? UIWindow()
        w.frame = CGRect(x: 0, y: 0, width: small.width, height: height ?? small.height)
        let preflight = PreflightStore(directory: directory.appendingPathComponent("preflight"))
        let controller = UIHostingController(rootView: DashboardView(fleet: self.fleet)
            .environmentObject(RocketProfileStore(directory: directory.appendingPathComponent("rockets"), defaults: defaults))
            .environmentObject(ActiveRocketSyncer())
            .environmentObject(preflight)
            .defaultAppStorage(defaults)
            .dynamicTypeSize(size))
        w.rootViewController = controller
        w.makeKeyAndVisible()
        window = w
        await settle(0.5)
        return controller
    }
}
