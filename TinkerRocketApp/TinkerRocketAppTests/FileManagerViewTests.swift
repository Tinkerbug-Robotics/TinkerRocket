//
//  FileManagerViewTests.swift
//  TinkerRocketAppTests
//
//  The files screen on a board that would not hear a launch while it sends or
//  deletes a file (#2157 E5): it asks first. When it does, and the words, are
//  tested in TransferLaunchRiskTests. Android twin: BoardScreensTest.kt,
//  aBoardThatWouldNotHearALaunch_asksFirst and the two after it.
//

import SwiftUI
import XCTest
@testable import TinkerRocketApp

@MainActor
final class FileManagerViewTests: XCTestCase {

    private var rig: BoardRig!
    private var peripheral: StandInPeripheral!
    private var window: UIWindow?
    private var automationWas: Int32?

    /// A board that is on and in a rocket, with its settings on it. Not async,
    /// nor in a test: the rig waits for the main queue, which an async function
    /// holds up.
    override func setUpWithError() throws {
        automationWas = try XCTUnwrap(AccessibilityAutomation.get(), "no accessibility automation setting")
        AccessibilityAutomation.set(1)
        rig = BoardRig()
        peripheral = StandInPeripheral()
        rig.rocket(own: [.pid], delivered: true)
        rig.connectAndReport(peripheral: peripheral)
        rig.takeWrites()
    }

    override func tearDown() async throws {
        window?.isHidden = true
        window = nil
        if let was = automationWas { AccessibilityAutomation.set(was) }
        automationWas = nil
        rig = nil
        peripheral = nil
    }

    /// The board's files screen, with one flight on it. `flags`: of its storage
    /// frame. `board`: what its flight computer says it is.
    private func open(flags: UInt8, board: String) async throws -> UIViewController {
        rig.device.fcBoardRev = board
        rig.device.rocketStorage = RocketStorageStats.decode([UInt8](repeating: 0, count: 14) + [flags])
        rig.device.files = [FileInfo(name: "flight.bin", size: 4_000_000)]
        let root = UIHostingController(rootView: NavigationStack { FileManagerView(device: rig.device) }
            .environmentObject(rig.store))
        let scene = try XCTUnwrap(UIApplication.shared.connectedScenes.first as? UIWindowScene)
        let window = UIWindow(windowScene: scene)
        window.rootViewController = root
        window.makeKeyAndVisible()
        self.window = window
        await settle(0.5)
        return root
    }

    /// The row's buttons are pictures without a label, so they go by their names.
    private static let download = "Arrow Down Circle", delete = "Trash"

    private var downloads: Int { peripheral.count(of: 4) }

    func testABoardThatWouldNotHearALaunchAsksFirst() async throws {
        let root = try await open(flags: 0x01, board: "M3")
        try await root.tap(Self.download)
        var question = try await root.alert()
        XCTAssertEqual(question.title, TransferLaunchRisk.downloadTitle)
        XCTAssertEqual(question.message, TransferLaunchRisk.downloadText(armNeedsConsent: true))
        XCTAssertEqual(downloads, 0)
        try await question.press("Cancel")
        XCTAssertEqual(downloads, 0)

        try await root.tap(Self.delete)
        question = try await root.alert()
        XCTAssertTrue(question.message?.hasSuffix("\n\n" + TransferLaunchRisk.deleteText(armNeedsConsent: true)) == true,
                      question.message ?? "")
        try await question.press("Cancel")

        try await root.tap(Self.download)
        question = try await root.alert()
        try await question.press("Download")
        XCTAssertEqual(downloads, 1)
    }

    func testABoardThatHearsALaunchStartsTheDownloadAtOnce() async throws {
        let root = try await open(flags: 0x09, board: "M3")
        try await root.tap(Self.delete)
        let question = try await root.alert()
        XCTAssertEqual(question.message?.contains("Do not launch"), false, question.message ?? "")
        try await question.press("Cancel")
        try await root.tap(Self.download)
        XCTAssertEqual(downloads, 1)
        let asked = await root.hasAlert()
        XCTAssertFalse(asked)
    }

    /// The launch it did not hear (#1271): on a Beetle that was a flight
    /// without charges, too.
    func testALaunchThatWasNotHeardSaysWhatItCost() async throws {
        let root = try await open(flags: 0x05, board: "V9")
        XCTAssertTrue(root.labels.contains(TransferLaunchRisk.missedLaunchText(armNeedsConsent: false)), "\(root.labels)")
        rig.device.fcBoardRev = "M3"
        await settle()
        XCTAssertTrue(root.labels.contains(TransferLaunchRisk.missedLaunchText(armNeedsConsent: true)), "\(root.labels)")
    }
}
