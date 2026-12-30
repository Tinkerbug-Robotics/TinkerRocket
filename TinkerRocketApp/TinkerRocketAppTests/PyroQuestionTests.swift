//
//  PyroQuestionTests.swift
//  TinkerRocketAppTests
//
//  The question the sync asks before it sends a pyro change over pyro settings
//  on the board that this phone neither sent nor read
//  (docs/plans/rockets-and-devices.md, "Pyro settings the phone has not seen").
//  The rule is in the shared cases (RocketSettingsCasesTests) and its words in
//  BoardTextCasesTests; these are the screen, and that its buttons do what they
//  say.
//

import SwiftUI
import XCTest
@testable import TinkerRocketApp

@MainActor
final class PyroQuestionTests: XCTestCase {

    private var window: UIWindow?
    /// The simulator's accessibility automation setting before setUp turned
    /// it on; put back in tearDown.
    private var automationWas: Int32?
    /// A board the sync asks about, for the tests of the screen. Made here: the
    /// rig plays the main queue's turns itself, which a test that awaits can't.
    private var asking: BoardRig!

    override func setUpWithError() throws {
        automationWas = try XCTUnwrap(AccessibilityAutomation.get(), "no accessibility automation setting")
        AccessibilityAutomation.set(1)
        asking = rigThatAsks()
    }

    override func tearDown() async throws {
        asking = nil
        window?.isHidden = true
        window = nil
        if let was = automationWas { AccessibilityAutomation.set(was) }
        automationWas = nil
    }

    /// What another phone set on the board since this one last had it.
    private static let onBoard: [String: Any?] = ["p1e": true, "p1v": 3.0, "p2e": true, "p2m": 1, "p2v": 150.0]

    /// A board that had its rocket's pyro settings (channel 1, 1 s after
    /// apogee); a change to 2 s made with nothing connected; and at the next
    /// connect the board holds other settings.
    private func rigThatAsks() -> BoardRig {
        let rig = BoardRig()
        rig.rocket(own: [.pyro], delivered: true) { $0.pyro1Enabled = true; $0.pyro1TriggerValue = 1 }
        rig.edit { $0.pyro1TriggerValue = 2 }
        rig.connectAndReport(["config_pyro": Self.onBoard])
        return rig
    }

    // MARK: - The sync

    func testAChangeThatWaitedIsNotSentOverWhatAnotherPhoneSet() throws {
        let rig = rigThatAsks()
        XCTAssertEqual(rig.syncer.syncState, .asksPyro)
        XCTAssertEqual(rig.syncer.syncState.text, ActiveRocketSyncer.asksPyroText)
        let question = try XCTUnwrap(rig.syncer.pyroQuestion)
        XCTAssertEqual(question.onBoard.map(\.value), [3, 150, 0, 0])
        XCTAssertEqual(question.onBoard.map(\.enabled), [true, true, false, false])
        XCTAssertEqual(question.ofRocket.first?.value, 2)
        XCTAssertEqual(question.ofRocket.map(\.enabled), [true, false, false, false])

        // Nothing until a person chooses, however long that takes.
        rig.pass(30)
        XCTAssertEqual(rig.sent, [])
        XCTAssertEqual(rig.owed, [.pyro])
        XCTAssertEqual(rig.syncer.syncState, .asksPyro)
    }

    func testKeepingTheBoardsPutsThemInTheRocket() {
        let rig = rigThatAsks()
        rig.syncer.answerPyro(keepBoards: true)
        settleMainQueue()
        XCTAssertEqual(rig.settings.pyro1TriggerValue, 3)
        XCTAssertTrue(rig.settings.pyro2Enabled)
        XCTAssertEqual(rig.settings.pyro2TriggerValue, 150)
        XCTAssertEqual(rig.sent, [], "the board keeps what it has")
        XCTAssertEqual(rig.owed, [])
        XCTAssertNil(rig.syncer.pyroQuestion)
        XCTAssertEqual(rig.syncer.syncState, .synced)
    }

    func testSendingTheRocketsWritesThemAndTheBoardConfirms() {
        let rig = rigThatAsks()
        rig.syncer.answerPyro(keepBoards: false)
        settleMainQueue()
        XCTAssertEqual(rig.sent, [.pyro])
        XCTAssertNil(rig.syncer.pyroQuestion)
        rig.answerAndTakeWrites()
        rig.report("config_pyro", ["p1e": true, "p1v": 2.0])
        XCTAssertEqual(rig.owed, [])
        XCTAssertEqual(rig.syncer.syncState, .synced)
        XCTAssertEqual(rig.settings.pyro1TriggerValue, 2)
        XCTAssertFalse(rig.settings.pyro2Enabled)
    }

    /// One phone, and a change made with nothing connected: the board still
    /// has what this phone left on it, and nobody is asked.
    func testAChangeOverWhatThisPhoneLeftOnTheBoardIsSentWithoutAQuestion() {
        let rig = BoardRig()
        rig.rocket(own: [.pyro], delivered: true) { $0.pyro1Enabled = true; $0.pyro1TriggerValue = 1 }
        rig.edit { $0.pyro1TriggerValue = 2 }
        rig.connectAndReport(["config_pyro": ["p1e": true, "p1v": 1.0]])
        XCTAssertNil(rig.syncer.pyroQuestion)
        XCTAssertEqual(rig.sent, [.pyro])
    }

    // MARK: - The screen

    func testTheSheetShowsBothSetsAndSendsOnlyWhenTold() async throws {
        let rig: BoardRig = asking
        var putOff = false
        let root = await host(PyroQuestionSheet(device: rig.device, notNow: { putOff = true }), rig)
        let rows = BoardText.pyroQuestionRows(onBoard: try XCTUnwrap(rig.syncer.pyroQuestion).onBoard.map(\.config),
                                              ofRocket: ActiveRocketSyncer.pyroChannels(rig.settings),
                                              units: .current)
        XCTAssertEqual(rows.map(\.differs), [true, true, false, false])
        let said = root.labels.joined(separator: "\n")
        XCTAssertTrue(said.contains(BoardText.pyroQuestionTitle(board: rig.device.boardName)), said)
        XCTAssertTrue(said.contains(BoardText.pyroQuestionMessage(rocket: "Atlas")), said)
        for row in rows {
            XCTAssertTrue(root.labels.contains { $0.hasPrefix(row.channel) && $0.contains(row.onBoard) && $0.contains(row.ofRocket) },
                          "\(row) in \(said)")
        }
        XCTAssertTrue(root.buttons.isSuperset(of: ["Send Atlas's", BoardText.pyroKeepBoards, "Not Now"]), "\(root.buttons)")
        try picture("pyro_question")

        try await root.tap("Not Now")
        XCTAssertTrue(putOff)
        XCTAssertEqual(rig.sent, [], "putting it off sends nothing")
        XCTAssertNotNil(rig.syncer.pyroQuestion)

        try await root.tap("Send Atlas's")
        XCTAssertEqual(rig.sent, [.pyro])
        XCTAssertNil(rig.syncer.pyroQuestion)
    }

    func testKeepTheBoardsOnTheSheetChangesTheRocket() async throws {
        let rig: BoardRig = asking
        let root = await host(PyroQuestionSheet(device: rig.device, notNow: {}), rig)
        try await root.tap(BoardText.pyroKeepBoards)
        XCTAssertEqual(rig.settings.pyro1TriggerValue, 3)
        XCTAssertEqual(rig.sent, [])
        XCTAssertEqual(rig.syncer.syncState, .synced)
    }

    /// The way to it, and the only one: a button there while the sync asks, and
    /// gone with the question. The sheet is up for a tap on it, and not before.
    func testTheSettingsLineOffersTheQuestionWhileItIsAsked() async throws {
        let rig: BoardRig = asking
        let root = await host(Form { PyroQuestionLink(device: rig.device) }, rig)
        XCTAssertTrue(root.buttons.contains("Choose Pyro Settings"), "\(root.buttons)")
        XCTAssertNil(root.presentedViewController, "it opens nothing by itself")

        try await root.tap("Choose Pyro Settings")
        for _ in 0..<200 where root.presentedViewController?.buttons.contains("Not Now") != true { await settle() }
        try await XCTUnwrap(root.presentedViewController).tap("Not Now")
        for _ in 0..<200 where root.presentedViewController != nil { await settle() }
        XCTAssertNil(root.presentedViewController)
        XCTAssertEqual(rig.sent, [], "putting it off sends nothing")
        XCTAssertTrue(root.buttons.contains("Choose Pyro Settings"), "\(root.buttons)")

        rig.syncer.answerPyro(keepBoards: true)
        await settle()
        XCTAssertFalse(root.buttons.contains("Choose Pyro Settings"), "\(root.buttons)")
    }

    // MARK: - Helpers

    private func host<V: View>(_ view: V, _ rig: BoardRig) async -> UIViewController {
        let scene = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first
        let w = scene.map { UIWindow(windowScene: $0) } ?? UIWindow()
        w.frame = CGRect(x: 0, y: 0, width: 390, height: 844)
        let controller = UIHostingController(rootView: view
            .environmentObject(rig.store!)
            .environmentObject(rig.syncer!))
        w.rootViewController = controller
        w.makeKeyAndVisible()
        window = w
        await settle()
        return controller
    }

    /// The screen as it is drawn, to $TR_SCREENSHOT_DIR when that is set
    /// (xcodebuild: TEST_RUNNER_TR_SCREENSHOT_DIR=...).
    private func picture(_ name: String) throws {
        guard let dir = ProcessInfo.processInfo.environment["TR_SCREENSHOT_DIR"], let window else { return }
        let image = UIGraphicsImageRenderer(bounds: window.bounds).image { _ in
            window.drawHierarchy(in: window.bounds, afterScreenUpdates: true)
        }
        try XCTUnwrap(image.pngData()).write(to: URL(fileURLWithPath: dir).appendingPathComponent("\(name).png"))
    }
}
