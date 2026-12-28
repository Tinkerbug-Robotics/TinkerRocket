//
//  PyroChannelViewTests.swift
//  TinkerRocketAppTests
//
//  The page of one pyro channel, from its tile on the dashboard and from
//  Settings: nothing is the rocket's before Save, and a change is not lost
//  without a question. Hosted, and async for the teardown (iOS 26.2, see
//  SettingsNavigationTests).
//

import SwiftUI
import XCTest
@testable import TinkerRocketApp

@MainActor
final class PyroChannelViewTests: XCTestCase {

    private var directory: URL!
    private var suiteName: String!
    private var defaults: UserDefaults!
    private var window: UIWindow?
    private var automationWas: Int32?
    private var store: RocketProfileStore!
    private var preflight: PreflightStore!
    private var fleet: BLEFleet!
    private var syncer: ActiveRocketSyncer!
    private var atlas: UUID!
    private var now = Date()
    /// The channels on the flight computer.
    private var held: [String: Any?] = [:]

    override func setUp() async throws {
        automationWas = try XCTUnwrap(AccessibilityAutomation.get(), "no accessibility automation setting")
        AccessibilityAutomation.set(1)
        directory = FileManager.default.temporaryDirectory
            .appendingPathComponent("PyroChannelViewTests-\(UUID().uuidString)", isDirectory: true)
        suiteName = "PyroChannelViewTests-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suiteName)
        store = RocketProfileStore(directory: directory.appendingPathComponent("rockets"), defaults: defaults)
        preflight = PreflightStore(directory: directory.appendingPathComponent("preflight"))
        fleet = BLEFleet(knownDevices: KnownDeviceStore(defaults: defaults))
        syncer = ActiveRocketSyncer()
        // CH2 is a main at 300 ft, which the board has.
        atlas = store.addRocket(name: "Atlas").id
        fleet.knownDevices.deviceDidReportIdentity(unitID: "BOARD1", name: "Beetle", deviceType: .rocket, networkID: 5,
                                                   rocketID: 1, pusher: nil)
        fleet.knownDevices.markProvisioned("BOARD1")
        store.moveBoard("BOARD1", to: atlas)
        store.edit(atlas, own: [.pyro]) {
            $0.pyro2Enabled = true
            $0.pyro2TriggerMode = PyroTriggerRule.modeAltitudeOnDescent
            $0.pyro2TriggerValue = 91.44
        }
        store.delivered([.pyro], to: "BOARD1")
        holdTheRocketsChannels()
    }

    override func tearDown() async throws {
        syncer.detach()
        fleet.disconnectAll()
        window?.rootViewController?.dismiss(animated: false)
        window?.isHidden = true
        window = nil
        if let was = automationWas { AccessibilityAutomation.set(was) }
        automationWas = nil
        try? FileManager.default.removeItem(at: directory)
        defaults.removePersistentDomain(forName: suiteName)
    }

    // MARK: - From the tile

    /// The flight computer reads every channel by itself, so nothing asks for it
    /// (owner, 2026-12-28).
    func testTheReadingIsAlwaysThere() async throws {
        let board = connect()
        let root = await dashboard()
        // Battery good, CH2 in use. Closed, closed, open and not read.
        let word: (_ ch2: Int) -> Int = { 1 << 10 | $0 << 14 | 1 << 24 | $0 << 26 | 3 << 28 }
        board.receive(#"{"st":"READY","fs":16,"vol":7.9,"h":\#(word(1))}"#)
        await settle(0.5)
        XCTAssertTrue(root.labels.isSuperset(of: ["CH 1, CONT, Disabled", "CH 2, CONT, 300ft on descent",
                                                  "CH 3, OPEN, Disabled", "CH 4, Not Read, Disabled"]), "\(root.labels)")
        // The lead comes off after a test fire.
        board.receive(#"{"st":"READY","fs":16,"vol":7.9,"ps":16,"h":\#(word(3))}"#)
        await settle(0.5)
        XCTAssertTrue(root.labels.contains("CH 2, FIRED, OPEN, 300ft on descent"), "\(root.labels)")
        XCTAssertFalse(root.labels.contains("Test Continuity"), "\(root.labels)")

        board.receive(#"{"st":"READY","fs":16,"vol":7.9,"h":\#(word(1))}"#)
        await settle(0.5)
        let page = try await openTile(on: root)
        XCTAssertTrue(page.labels.isSuperset(of: ["Continuity, CONT", PyroChannelText.test]), "\(page.labels)")
        XCTAssertFalse(page.labels.contains("Test Continuity"), "\(page.labels)")
    }

    /// The case the page is for: another trigger, and the old number does not
    /// go to the rocket in the new unit.
    func testAnotherTriggerIsSentOnlyOnSave() async throws {
        let board = connect()
        let root = await dashboard()
        let page = try await openTile(on: root)
        XCTAssertTrue(page.labels.isSuperset(of: ["CH2, Atlas", "The flight computer holds: 300ft on descent."]), "\(page.labels)")
        XCTAssertEqual(page.fields, ["300"])

        try await page.pick("Time after apogee")
        XCTAssertEqual(page.fields, [""])
        XCTAssertTrue(page.labels.contains("Enter a number. The rocket accepts 0 to 120 s."), "\(page.labels)")
        try await page.tap("Save", disabled: true)
        try await page.type("1.5", over: "", leave: false)
        XCTAssertEqual(channel2.value, 91.44)
        XCTAssertEqual(store.owed(to: "BOARD1"), [])

        try await page.tap("Save")
        await window!.rootViewController!.waitForNoSheet()
        XCTAssertEqual(channel2.mode, PyroTriggerRule.modeTimeAfterApogee)
        XCTAssertEqual(channel2.value, 1.5)
        XCTAssertTrue(channel2.enabled)

        // The tile has the board's setting until the board reports the new one.
        XCTAssertTrue(root.labels.isSuperset(of: ["CH 2, Not Read, 300ft on descent", PyroDelivery.sending.text]), "\(root.labels)")
        await report(board)
        await settle(0.5)
        XCTAssertTrue(root.labels.contains("CH 2, Not Read, 1.5s after apogee"), "\(root.labels)")
        XCTAssertFalse(root.labels.contains(PyroDelivery.sending.text), "\(root.labels)")
    }

    func testAPageWithoutChangesClosesAtOnce() async throws {
        connect()
        let page = try await openTile(on: await dashboard())
        try await page.tap("Cancel")
        await window!.rootViewController!.waitForNoSheet()
    }

    func testCancelAsksWhenSomethingChanged() async throws {
        connect()
        let page = try await openTile(on: await dashboard())
        try await page.turn("Enabled", on: false)
        try await page.tap("Cancel")
        var question = try await page.alert()
        XCTAssertEqual(question.title, "Save changes to CH2?")
        XCTAssertEqual(question.message, "The flight computer still has 300ft on descent.")
        XCTAssertEqual(question.actions.compactMap(\.title), ["Save", "Discard", "Keep Editing"])
        try await question.press("Keep Editing")
        XCTAssertTrue(channel2.enabled)

        try await page.tap("Cancel")
        question = try await page.alert()
        try await question.press("Discard")
        await window!.rootViewController!.waitForNoSheet()
        XCTAssertTrue(channel2.enabled)
        XCTAssertEqual(store.owed(to: "BOARD1"), [])
    }

    func testTheQuestionSaves() async throws {
        connect()
        let page = try await openTile(on: await dashboard())
        try await page.turn("Enabled", on: false)
        try await page.tap("Cancel")
        try await page.alert().press("Save")
        await window!.rootViewController!.waitForNoSheet()
        XCTAssertFalse(channel2.enabled)
        XCTAssertEqual(channel2.value, 91.44)
    }

    /// There is nothing to save while the number is missing.
    func testAnUnfinishedChangeCanOnlyBeDiscarded() async throws {
        connect()
        let page = try await openTile(on: await dashboard())
        try await page.pick("Time after apogee")
        try await page.tap("Cancel")
        let question = try await page.alert()
        XCTAssertEqual(question.title, "Discard changes to CH2?")
        XCTAssertEqual(question.actions.compactMap(\.title), ["Discard", "Keep Editing"])
        try await question.press("Discard")
        await window!.rootViewController!.waitForNoSheet()
        XCTAssertEqual(channel2.value, 91.44)
    }

    /// A swipe down asks as Cancel does, and closes a page without changes.
    func testASwipeAsksToo() async throws {
        connect()
        let page = try await openTile(on: await dashboard())
        let sheet = try XCTUnwrap(page.presentationController), delegate = try XCTUnwrap(sheet.delegate)
        XCTAssertFalse(page.isModalInPresentation)
        XCTAssertNotEqual(delegate.presentationControllerShouldDismiss?(sheet), false)

        try await page.turn("Enabled", on: false)
        XCTAssertTrue(page.isModalInPresentation)
        delegate.presentationControllerDidAttemptToDismiss?(sheet)
        let question = try await page.alert()
        XCTAssertEqual(question.title, "Save changes to CH2?")
        try await question.press("Keep Editing")

        try await page.turn("Enabled", on: true)
        XCTAssertFalse(page.isModalInPresentation)
    }

    /// The link drops and comes back while the page is open: what is typed
    /// stays, and Save works in between.
    func testWhatIsTypedOutlivesTheLink() async throws {
        let board = connect(), link = try XCTUnwrap(board.peripheralID)
        let page = try await openTile(on: await dashboard())
        try await page.type("400", over: "300")
        fleet.linkDidDrop(link, name: "Beetle") {}
        await settle(0.5)
        XCTAssertEqual(page.fields, ["400"])
        XCTAssertTrue(page.labels.contains(PyroChannelText.notConnected("Beetle")), "\(page.labels)")
        XCTAssertFalse(page.labels.contains { $0.hasPrefix("The flight computer holds") }, "\(page.labels)")

        connect(link: link)
        await settle(0.5)
        XCTAssertEqual(page.fields, ["400"])
        XCTAssertTrue(page.labels.contains("The flight computer holds: 300ft on descent."), "\(page.labels)")

        fleet.linkDidDrop(link, name: "Beetle") {}
        await settle(0.5)
        try await page.tap("Save")
        await window!.rootViewController!.waitForNoSheet()
        XCTAssertEqual(channel2.value, 121.92, accuracy: 0.01)
        XCTAssertEqual(store.owed(to: "BOARD1"), [.pyro])
    }

    /// With two channels that the rocket refuses each would wait for the other.
    func testAChannelCanBeSavedWhileAnotherIsRefused() async throws {
        store.edit(atlas) {
            $0.pyro1Enabled = true; $0.pyro1TriggerMode = 0; $0.pyro1TriggerValue = 500
            $0.pyro2TriggerValue = 2
        }
        connect()
        let root = await dashboard()
        let page = try await openTile(on: root)
        XCTAssertTrue(page.labels.contains(PyroChannelText.otherRefused(1)), "\(page.labels)")
        try await page.type("300", over: "7")
        try await page.tap("Save")
        await window!.rootViewController!.waitForNoSheet()
        XCTAssertEqual(channel2.value, 91.44, accuracy: 0.01)
        XCTAssertTrue(root.labels.contains(PyroTriggerRule.notSentText(channel: 1)), "\(root.labels)")
    }

    // MARK: - From Settings

    func testTheRowsInSettings() async throws {
        let board = connect()
        let root = await host(SettingsView(device: board))
        try await root.open(.pyro)
        XCTAssertTrue(root.labels.isSuperset(of: ["CH1, Disabled", "CH2, 300ft on descent", "CH3, Disabled", "CH4, Disabled",
                                                  "On the Flight Computer"]), "\(root.labels)")
        let page = try await root.openChannel(2)
        try await page.type("400", over: "300")
        try await page.tap("Save")
        await window!.rootViewController!.waitForNoSheet()
        XCTAssertTrue(root.labels.isSuperset(of: ["CH2, 400ft on descent", PyroDelivery.sending.text]), "\(root.labels)")
        await report(board)
        await settle(0.5)
        XCTAssertTrue(root.labels.contains("On the Flight Computer"), "\(root.labels)")
    }

    /// A rocket's own settings, with no board connected.
    func testWithNoBoardConnected() async throws {
        let root = await host(RocketSettingsHost(rocketId: atlas))
        try await root.open(.pyro)
        XCTAssertFalse(root.labels.contains("On the Flight Computer"), "\(root.labels)")
        let page = try await root.openChannel(2)
        XCTAssertFalse(page.labels.contains(PyroChannelText.test), "\(page.labels)")
        try await page.turn("Enabled", on: false)
        try await page.tap("Save")
        await window!.rootViewController!.waitForNoSheet()
        XCTAssertFalse(channel2.enabled)
        XCTAssertTrue(root.labels.isSuperset(of: [
            "CH2, Disabled", "Saved on this phone. Sent to Beetle the next time it is connected and powered on.",
        ]), "\(root.labels)")
    }

    // MARK: - Setup

    private var channel2: PyroChannelConfig { ActiveRocketSyncer.pyroChannels(store.settings(of: atlas)!)[1] }

    /// The flight computer takes what it was sent, for which the app gives it
    /// 1.25 s a write, and reports the rocket's channels as its own.
    private func report(_ board: BLEDevice) async {
        for _ in 0..<20 where board.settingsLink.taken < board.settingsLink.acknowledged {
            now += 1.25
            board.receive(BoardPower.on.rawValue)
            await settle(0.05)
        }
        holdTheRocketsChannels()
        board.receive(report: "config_pyro", held)
    }

    private func holdTheRocketsChannels() {
        for (i, c) in ActiveRocketSyncer.pyroChannels(store.settings(of: atlas)!).enumerated() {
            held["p\(i + 1)e"] = c.enabled
            held["p\(i + 1)m"] = Int(c.mode)
            held["p\(i + 1)v"] = Double(c.value)
        }
    }

    /// The board runs, and reports the channels that it holds.
    @discardableResult
    private func connect(link: UUID = UUID()) -> BLEDevice {
        let board = FirmwareUpdateLiveDeviceTests.LinkedDevice(link, name: "Beetle")
        board.commandTap = { _, _ in }
        board.nowProvider = { [weak self] in self?.now ?? .distantPast }
        fleet.linkDidConnect(board, link: link, name: "Beetle")
        board.receive(BoardPower.on.rawValue)
        board.receive(report: "config")
        board.receive(report: "config_pyro", held)
        board.receive(report: "config_identity", ["uid": "BOARD1", "un": "Beetle", "rid": 1])
        return board
    }

    private func openTile(on root: UIViewController) async throws -> UIViewController {
        for _ in 0..<40 where !root.labels.contains(where: { $0.hasPrefix("CH 2") }) { await settle(0.1) }
        try await root.tap("CH 2")
        for _ in 0..<60 {
            if let page = root.topSheet, !page.isBeingPresented, page.labels.contains("Enabled") { return page }
            await settle(0.1)
        }
        return try XCTUnwrap(nil, "no page: \(root.topSheet?.labels ?? [])")
    }

    private func dashboard() async -> UIViewController { await host(DashboardView(fleet: self.fleet)) }

    private func host<V: View>(_ view: V) async -> UIViewController {
        if fleet.onDirectRocketChange == nil {
            fleet.onDirectRocketChange = { [syncer, store] device in
                if let device { syncer!.attach(device: device, store: store!) } else { syncer!.detach() }
            }
        }
        let scene = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first
        let w = scene.map { UIWindow(windowScene: $0) } ?? UIWindow()
        // High enough for a List to build every row.
        w.frame = CGRect(x: 0, y: 0, width: 390, height: 5000)
        let controller = UIHostingController(rootView: view
            .environmentObject(store)
            .environmentObject(syncer)
            .environmentObject(preflight)
            .environmentObject(fleet)
            .defaultAppStorage(defaults))
        w.rootViewController = controller
        w.makeKeyAndVisible()
        window = w
        await settle(0.5)
        return controller
    }
}
