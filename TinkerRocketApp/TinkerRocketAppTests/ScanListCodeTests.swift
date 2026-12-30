//
//  ScanListCodeTests.swift
//  TinkerRocketAppTests
//
//  A board of the scan list that needs a code was tapped: the page that asks for
//  it, and "Make It Mine" behind that, must outlive the list. The list goes away
//  when the board connects, and the dashboard's Add Device when the scan stops.
//  On the real pages, against the stand-in board of OwnerConnectionTests.
//

import CoreBluetooth
import SwiftUI
import XCTest
@testable import TinkerRocketApp

@MainActor
final class ScanListCodeTests: XCTestCase {
    private typealias Board = OwnerConnectionTests.Board

    /// A row of the scan list needs one. It can't be built, only allocated, and
    /// is never freed: that would need its central manager.
    private final class ScannedPeripheral: CBPeripheral {
        private static var all: [ScannedPeripheral] = []
        private static var ids: [ObjectIdentifier: UUID] = [:]
        override var identifier: UUID { Self.ids[ObjectIdentifier(self)]! }
        override var name: String? { nil }

        static func make(_ id: UUID) -> CBPeripheral {
            let made = class_createInstance(ScannedPeripheral.self, 0) as! ScannedPeripheral
            all.append(made)
            ids[ObjectIdentifier(made)] = id
            return made
        }
    }

    private var directory: URL!
    private var suite: String!
    private var defaults: UserDefaults!
    private var window: UIWindow?
    private var automationWas: Int32?
    private var store: RocketProfileStore!
    private var syncer: ActiveRocketSyncer!
    private var owners: OwnerCodeStore!
    private var fleet: BLEFleet!

    override func setUp() async throws {
        automationWas = try XCTUnwrap(AccessibilityAutomation.get(), "no accessibility automation setting")
        AccessibilityAutomation.set(1)
        directory = FileManager.default.temporaryDirectory
            .appendingPathComponent("ScanListCodeTests-\(UUID().uuidString)", isDirectory: true)
        suite = "ScanListCodeTests-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suite)
        syncer = ActiveRocketSyncer()
        store = RocketProfileStore(directory: directory.appendingPathComponent("rockets"), defaults: defaults)
        owners = OwnerCodeStore(storage: MemoryOwnerCodes(), defaults: defaults)
        fleet = BLEFleet(knownDevices: KnownDeviceStore(defaults: defaults), owners: owners)
        fleet.cancelLink = { _ in }
        XCTAssertNotNil(owners.makeOwn())
    }

    override func tearDown() async throws {
        syncer.detach()
        fleet.disconnectAll()
        broadcast = { _ in }
        window?.rootViewController?.presentedViewController?.dismiss(animated: false)
        window?.isHidden = true
        window = nil
        if let was = automationWas { AccessibilityAutomation.set(was) }
        automationWas = nil
        try? FileManager.default.removeItem(at: directory)
        defaults.removePersistentDomain(forName: suite)
    }

    func testMakeItMineFromTheFrontPage() async throws {
        let root = await host(), board = scanned("a1")
        await settle(0.5)
        try await root.tap("TR-R-a1")
        try await makeItMine(board, on: root)
    }

    /// With another board connected, as the user's own base station is at a field.
    func testMakeItMineFromTheDashboardsAdd() async throws {
        let base = Board("b1", owner: owners.own?.key)
        base.type = "B"
        fleet.knownDevices.markProvisioned("b1")
        owners.noteLink(base.link, label: base.owner?.scanLabel.hex)
        base.connect(fleet)
        base.identify()
        let root = await host()
        fleet.userInitiatedScan = true
        let list = try await page("Available Devices", on: root), board = scanned("a1")
        await settle(0.5)
        try await list.tap("TR-R-a1")
        try await makeItMine(board, on: root)
    }

    func testMakeItMineFromMyDevices() async throws {
        let root = await host()
        try await root.tap("My Devices")
        try await root.tap("Add Device")
        let list = try await page("Available Devices", on: root), board = scanned("a1")
        await settle(0.5)
        try await list.tap("TR-R-a1")
        try await makeItMine(board, on: root)
    }

    // MARK: - Helpers

    private let theirs = OwnerKey(code: "AAAA0000")

    /// A board of somebody else's, in the scan list.
    private func scanned(_ unitID: String) -> Board {
        let board = Board(unitID, owner: theirs)
        owners.noteLink(board.link, label: theirs.scanLabel.hex)
        fleet.knownDevices.markProvisioned(unitID)
        let peripheral = ScannedPeripheral.make(board.link)
        broadcast = { [unowned self] canTakeBack in
            fleet.centralManager(CBCentralManager(), didDiscover: peripheral, advertisementData: [
                CBAdvertisementDataLocalNameKey: "TR-R-\(unitID)",
                CBAdvertisementDataManufacturerDataKey: Data([0xFF, 0xFF, canTakeBack ? 0x13 : 0x11]) + theirs.scanLabel,
            ], rssi: -50)
        }
        broadcast(false)
        return board
    }

    /// One advertisement of the scanned board: can it be taken back?
    private var broadcast: (Bool) -> Void = { _ in }

    /// From the page that asks for its code to a board of the user's own. The
    /// board says hello a moment after the link is up, as a real one does: by
    /// then the front page has given way to the dashboard.
    private func makeItMine(_ board: Board, on root: UIViewController, line: UInt = #line) async throws {
        try await page(OwnerCopy.lostCode, on: root, line: line).tap(OwnerCopy.lostCode)
        await settle(1)
        board.takeBackSeconds = 100
        broadcast(true)
        try await page(OwnerCopy.lostReady, on: root, line: line).tap(OwnerCopy.makeItMine)
        // The radio's part of it; there is none in a test.
        fleet.takingBack = board.link
        board.connect(fleet, saysHello: false)
        await settle(1)
        board.hello()
        XCTAssertEqual(board.owner, owners.own?.key, "it was not taken", line: line)
        XCTAssertNil(fleet.takingBack, line: line)
        board.identify()
        await root.waitForNoSheet(line: line)
        XCTAssertNil(fleet.codeRequest, "asked for a code instead", line: line)
        XCTAssertNil(fleet.codeNeeded, line: line)
    }

    /// The page over the others, once it is up and says `text`.
    private func page(_ text: String, on root: UIViewController, line: UInt = #line) async throws -> UIViewController {
        for _ in 0..<120 {
            if let top = root.topSheet, !top.isBeingPresented, !top.isBeingDismissed, top.labels.contains(text) { return top }
            await settle(0.05)
        }
        return try XCTUnwrap(nil, "no page with \(text): \(root.topSheet?.labels ?? [])", line: line)
    }

    /// The field has one line: it takes the line breaks out of the message.
    func testAPastedMessageBringsItsSender() async throws {
        let root = await host(EnterOwnerCodeView(request: nil, fleet: fleet))
        func fields(_ view: UIView) -> [UITextField] { (view as? UITextField).map { [$0] } ?? view.subviews.flatMap(fields) }
        let code = try XCTUnwrap(fields(root.view).first)
        code.becomeFirstResponder()
        code.insertText(OwnerCopy.message(code: "K7QF2MRX", from: "Bob's Rockets"))
        await settle(0.5)
        XCTAssertEqual(fields(root.view).map(\.text), ["K7QF-2MRX", "Bob's Rockets"])
    }

    /// For a code entered by mistake: the boards keep it.
    func testForgettingTheCodeIsAskedAboutFirst() async throws {
        fleet.knownDevices.deviceDidReportIdentity(unitID: "a1", name: "Bench 2", deviceType: .rocket, networkID: 5,
                                                   rocketID: 1, pusher: nil)
        fleet.knownDevices.markProvisioned("a1")
        let root = await host(NavigationStack { ShareAccessView(fleet: fleet) }.environmentObject(store))
        XCTAssertTrue(root.labels.contains(OwnerCopy.boardsFooter), "\(root.labels)")
        for (answer, left) in [("Cancel", 1), (OwnerCopy.forgetConfirm, 0)] {
            try await root.tap(OwnerCopy.forgetCode)
            let question = try await root.alert()
            XCTAssertEqual(question.title, OwnerCopy.forgetQuestion)
            XCTAssertEqual(question.message, OwnerCopy.forgetWarning)
            try await question.press(answer)
            await root.waitForNoSheet()
            XCTAssertEqual(owners.codes.count, left, answer)
        }
        XCTAssertEqual(owners.mode, .undecided)
        XCTAssertTrue(root.buttons.contains(OwnerCopy.protectYourBoards), "\(root.buttons)")
        XCTAssertFalse(root.buttons.contains(OwnerCopy.forgetCode), "\(root.buttons)")
    }

    private func host() async -> UIViewController {
        await host(DashboardView(fleet: self.fleet)
            .environmentObject(store)
            .environmentObject(syncer)
            .environmentObject(PreflightStore(directory: directory.appendingPathComponent("preflight"))))
    }

    private func host<V: View>(_ view: V) async -> UIViewController {
        let scene = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first
        let w = scene.map { UIWindow(windowScene: $0) } ?? UIWindow()
        w.frame = CGRect(x: 0, y: 0, width: 390, height: 2400)
        let controller = UIHostingController(rootView: view.defaultAppStorage(defaults))
        w.rootViewController = controller
        w.makeKeyAndVisible()
        window = w
        await settle(0.5)
        return controller
    }
}
