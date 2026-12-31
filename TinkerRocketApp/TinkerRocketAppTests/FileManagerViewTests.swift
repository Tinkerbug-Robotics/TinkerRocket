//
//  FileManagerViewTests.swift
//  TinkerRocketAppTests
//
//  The files screen. On a board that would not hear a launch while it sends or
//  deletes a file it asks first (#2157 E5): when it does, and the words, are
//  tested in TransferLaunchRiskTests. With the flight computer off, on a
//  download that failed, and before a delete it says what is the matter
//  (T08-S1 to T08-S4): the words are tested in FilesTextTests. Android twins:
//  BoardScreensTest.kt, aBoardThatWouldNotHearALaunch_asksFirst and the two
//  after it, and FilesScreenTest.kt.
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
        for name in DownloadFailures.shared.reasons.keys { DownloadFailures.shared.note(nil, of: name) }
        rig = nil
        peripheral = nil
    }

    /// The board's files screen, with one flight on it. `flags`: of its storage
    /// frame. `board`: what its flight computer says it is.
    private func open(flags: UInt8, board: String,
                      files: [FileInfo] = [FileInfo(name: "flight.bin", size: 4_000_000)]) async throws
        -> UIViewController {
        rig.device.fcBoardRev = board
        rig.device.rocketStorage = RocketStorageStats.decode([UInt8](repeating: 0, count: 14) + [flags])
        rig.device.files = files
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

    /// What the row's two pictures are called.
    private static let download = "Download", delete = "Delete"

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

    // MARK: What the screen says of itself

    /// T08-S1: flights are on the flight computer's side, so with that off
    /// there are none to list. They come by themselves once it is on.
    func testWithTheFlightComputerOffItSaysSoAndListsOnceItIsOn() async throws {
        let root = try await open(flags: 0x08, board: "V9", files: [])
        rig.device.receive(BoardPower.off.rawValue)
        await settle()
        XCTAssertTrue(root.labels.contains(FilesText.emptyTitle(.off, baseStation: false)), "\(root.labels)")
        XCTAssertTrue(root.labels.contains(FilesText.emptyText(.off)!), "\(root.labels)")
        let lists = peripheral.count(of: 2)

        rig.device.receive(BoardPower.on.rawValue)
        rig.device.rocketStorage = RocketStorageStats.decode([UInt8](repeating: 0, count: 14) + [0x09])
        await settle()
        XCTAssertEqual(peripheral.count(of: 2), lists + 1)
        XCTAssertFalse(root.labels.contains(FilesText.emptyTitle(.off, baseStation: false)))
    }

    /// The piece of the file from its byte `offset` on. `flags`: 1 the last, 2
    /// the board gives up.
    private func piece(offset: UInt32, count: Int, flags: UInt8 = 0) -> Data {
        withUnsafeBytes(of: offset.littleEndian) { Data($0) }
            + withUnsafeBytes(of: UInt16(count).littleEndian) { Data($0) }
            + Data([flags]) + Data(repeating: 7, count: count)
    }

    /// T08-S2, T08-S4: how far it is, that it can't be stopped, and why it
    /// failed, for as long as it is not on the phone.
    func testADownloadShowsHowFarItIsAndWhyItFailed() async throws {
        let root = try await open(flags: 0x09, board: "V9")
        XCTAssertTrue(root.labels.contains(FilesText.cannotStop(baseStation: false, started: false)), "\(root.labels)")
        XCTAssertTrue(root.labels.contains { $0.contains("3.8 MB · about 2 min") }, "\(root.labels)")
        try await root.tap(Self.download)
        rig.device.handleFileChunkForTesting(piece(offset: 0, count: 60_000))
        await settle()
        XCTAssertTrue(root.labels.contains("0.1 of 3.8 MB"), "\(root.labels)")
        XCTAssertTrue(root.labels.contains(FilesText.cannotStop(baseStation: false, started: true)), "\(root.labels)")

        rig.device.handleFileChunkForTesting(piece(offset: 60_000, count: 0, flags: 3))
        await settle()
        func says(railOn: Bool) -> Bool {
            let text = FilesText.failure(.stopped, baseStation: false, hasReceivedTelemetry: true, railOn: railOn,
                                         state: "READY")
            return root.labels.contains { $0.contains(text) }
        }
        XCTAssertTrue(says(railOn: true), "\(root.labels)")
        XCTAssertTrue(root.labels.contains("Download failed. Tap to try again."), "\(root.labels)")
        // The board stops it because its flight computer was switched off, and
        // says that a moment later.
        rig.device.receive(BoardPower.off.rawValue)
        await settle()
        XCTAssertTrue(says(railOn: false), "\(root.labels)")
    }

    /// The page has no list then, and the row says it again after reconnecting.
    func testADroppedConnectionIsNamed() async throws {
        let root = try await open(flags: 0x09, board: "V9")
        try await root.tap(Self.download)
        rig.device.handleFileChunkForTesting(piece(offset: 0, count: 100))
        await settle()
        rig.device.onDisconnect()
        await settle()
        let text = FilesText.failure(.dropped, baseStation: false, hasReceivedTelemetry: false, railOn: false, state: "")
        XCTAssertTrue(root.labels.contains(text), "\(root.labels)")
    }

    /// T08-S3: a flight that is only on the board is gone when it is deleted.
    func testADeleteSaysWhatIsNotOnThisPhone() async throws {
        let files = [FileInfo(name: "flight_1.bin", size: 4_000_000), FileInfo(name: "flight_2.bin", size: 100)]
        let root = try await open(flags: 0x09, board: "V9", files: files)
        rig.device.downloadStates[files[0].name] = .completed
        await settle()
        try await root.tap("Select")
        await settle()
        XCTAssertTrue(root.labels.contains { $0.contains("Saved on this phone") }, "\(root.labels)")
        try await root.tap("Select all")
        try await root.tap("Delete (2)")
        let question = try await root.alert()
        XCTAssertEqual(question.message, FilesText.delete(title: "", saved: [true, false], baseStation: false))
    }
}
