//
//  PyroTestScreenTests.swift
//  TinkerRocketAppTests
//
//  The test-fire screen on the rocket's own link, run in real time: what stops
//  its countdown, and what it says after the fire. There is no camera in a
//  simulator, so without video. Android twins: PyroTestFireTest.kt and
//  PyroChannelScreenTest.kt.
//

import SwiftUI
import XCTest
@testable import TinkerRocketApp

@MainActor
final class PyroTestScreenTests: XCTestCase {

    private var window: UIWindow?
    private var automationWas: Int32?
    private var device: BLEDevice!
    private var sent: [[UInt8]] = []
    /// The rocket's frame, which it sends five times a second.
    private var frame = ""
    private var telemetry: Task<Void, Never>?

    private static let cont = #"{"st":"READY","fs":16,"h":\#(1 << 26),"ps":8}"#
    private static let firedAndOpen = #"{"st":"READY","fs":16,"h":\#(3 << 26),"ps":16}"#

    override func setUp() async throws {
        automationWas = try XCTUnwrap(AccessibilityAutomation.get(), "no accessibility automation setting")
        AccessibilityAutomation.set(1)
        device = BLEDevice(peripheral: nil, name: "TR-R-Test")
        device.isConnected = true
        device.rocketID = 3
        device.commandTap = { [weak self] cmd, payload in self?.sent.append([cmd] + payload) }
        frame = Self.cont
        telemetry = Task { [weak self] in
            while !Task.isCancelled {
                if let self { self.device.parseTelemetryData(self.frame.data(using: .utf8)!) }
                try? await Task.sleep(nanoseconds: 200_000_000)
            }
        }
    }

    override func tearDown() async throws {
        telemetry?.cancel()
        window?.isHidden = true
        window?.rootViewController = nil
        window = nil
        device = nil
        if let was = automationWas { AccessibilityAutomation.set(was) }
    }

    private func open() async throws -> UIViewController {
        let scenes = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }
        let target = PyroTestTarget(channel: 2, rocket: "Atlas", boardID: nil, setting: PyroTestText.unknown)
        let controller = UIHostingController(rootView: PyroTestView(device: device, target: target))
        let w = UIWindow(windowScene: try XCTUnwrap(scenes.first))
        w.rootViewController = controller
        w.makeKeyAndVisible()
        window = w
        await settle(0.5)
        return controller
    }

    private func wait(_ seconds: TimeInterval, for what: String, _ done: () -> Bool) async {
        let deadline = Date().addingTimeInterval(seconds)
        while !done(), Date() < deadline { await settle(0.1) }
        XCTAssertTrue(done(), "no \(what)")
    }

    /// The lock screen, a call and Control Center all do this first.
    private func cover() async {
        NotificationCenter.default.post(name: UIApplication.willResignActiveNotification, object: UIApplication.shared)
        await settle()
    }

    private func commands(_ cmd: UInt8) -> [[UInt8]] { sent.filter { $0.first == cmd } }

    /// The countdown ran on behind them, with its stop button out of reach.
    func testACoveredScreenStopsTheCountdown() async throws {
        let screen = try await open()
        XCTAssertTrue(screen.labels.isSuperset(of: ["Atlas, CH2", "Board ID 3"]), "\(screen.labels)")
        await cover()
        XCTAssertFalse(screen.labels.contains(PyroTestText.covered), "nothing runs yet")

        try await screen.tap("FIRE")
        XCTAssertTrue(screen.buttons.contains("STOP"), "\(screen.labels)")
        await wait(12, for: "T-4") { screen.labels.contains("4") }
        XCTAssertEqual(commands(23), [[23, 1]], "the test logs from T-5")
        await cover()
        XCTAssertTrue(screen.labels.contains(PyroTestText.covered), "\(screen.labels)")
        XCTAssertTrue(screen.buttons.contains("FIRE") && !screen.buttons.contains("STOP"), "\(screen.buttons)")
        XCTAssertEqual(commands(23), [[23, 1], [23, 0]])

        await settle(5)
        XCTAssertEqual(commands(36), [], "it went on by itself")
        try await screen.tap("FIRE")
        // From the top, not on from the 4 it stopped at. How far it has come by
        // now is the machine's business: a busy one is seconds late to look.
        XCTAssertTrue(screen.labels.compactMap { Int($0) }.contains { (5...10).contains($0) }, "\(screen.labels)")
        XCTAssertFalse(screen.labels.contains(PyroTestText.covered))
        try await screen.tap("STOP")
        XCTAssertTrue(screen.buttons.contains("FIRE"))
    }

    /// A screen covered after the fire goes on to its answer.
    func testTheRocketSaysThatItFired() async throws {
        let screen = try await open()
        try await screen.tap("FIRE")
        await wait(15, for: "fire") { !self.commands(36).isEmpty }
        XCTAssertEqual(commands(36), [[36, 2]])
        frame = Self.firedAndOpen
        await cover()
        let fired = PyroDirectResult.fired.text(2)
        XCTAssertFalse(screen.labels.contains(fired), "the window runs first")
        await wait(10, for: "answer") { screen.labels.contains(fired) }
        XCTAssertFalse(screen.labels.contains(PyroTestText.covered), "\(screen.labels)")
        XCTAssertEqual(commands(35).count, 1, "only the one from opening the screen")

        telemetry?.cancel()
        let lost = PyroDirectResult.noData.text(2)
        await wait(10, for: "word on the silence") {
            self.device.refreshPyroPathBlock()   // the link's 2 s tick
            return screen.labels.contains(lost)
        }
        XCTAssertFalse(screen.labels.contains(fired))
    }
}
