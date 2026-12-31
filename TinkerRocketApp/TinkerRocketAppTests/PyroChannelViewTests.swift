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
    /// The rockets on the air, each by its last frame.
    private var onAir: [Int: String] = [:]
    private var radio: Timer?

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
        radio?.invalidate()
        radio = nil
        onAir = [:]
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
        XCTAssertTrue(root.labels.isSuperset(of: ["CH 1, CONT, Disabled", "CH 2, CONT, 300ft AGL on descent",
                                                  "CH 3, OPEN, Disabled", "CH 4, Not Read, Disabled"]), "\(root.labels)")
        // The lead comes off after a test fire.
        board.receive(#"{"st":"READY","fs":16,"vol":7.9,"ps":16,"h":\#(word(3))}"#)
        await settle(0.5)
        XCTAssertTrue(root.labels.contains("CH 2, FIRED, OPEN, 300ft AGL on descent"), "\(root.labels)")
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
        XCTAssertTrue(page.labels.isSuperset(of: ["CH2, Atlas", "The flight computer holds: 300ft AGL on descent."]), "\(page.labels)")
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
        XCTAssertTrue(root.labels.isSuperset(of: ["CH 2, Not Read, 300ft AGL on descent", PyroDelivery.sending.text]), "\(root.labels)")
        await report(board)
        await settle(0.5)
        XCTAssertTrue(root.labels.contains("CH 2, Not Read, 1.5s after apogee"), "\(root.labels)")
        XCTAssertFalse(root.labels.contains(PyroDelivery.sending.text), "\(root.labels)")
    }

    /// A main typed in the wrong unit would come out at the top. It is said,
    /// with where the other number is, and it holds up no Save.
    func testAMainAboveTheExpectedApogeeIsPointedOut() async throws {
        store.updateRocket(atlas) { $0.apogeeAglFt = 1000 }
        connect()
        let page = try await openTile(on: await dashboard())
        let line = try XCTUnwrap(AboveApogee.editorLine(channel(5000), apogeeFt: 1000, units: .imperial))
        XCTAssertFalse(page.labels.contains(line))
        try await page.type("5000", over: "300", leave: false)
        await settle(0.3)
        XCTAssertTrue(page.labels.contains(line), "\(page.labels)")
        try await page.type("900", over: "5000", leave: false)
        await settle(0.3)
        XCTAssertFalse(page.labels.contains(line), "\(page.labels)")
        try await page.type("5000", over: "900", leave: false)
        try await page.tap("Save")
        await window!.rootViewController!.waitForNoSheet()
        XCTAssertEqual(channel2.value, 1524, accuracy: 0.01)
    }

    private func channel(_ feet: Float) -> PyroChannelConfig {
        var channel = channel2
        channel.value = feet * 0.3048
        return channel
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
        XCTAssertEqual(question.message, "The flight computer still has 300ft AGL on descent.")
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
        XCTAssertTrue(page.labels.contains("The flight computer holds: 300ft AGL on descent."), "\(page.labels)")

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

    // MARK: - The test

    /// The button under the tiles asks which channel, and an unused one can be
    /// tested, too.
    func testTheButtonUnderTheTilesAsksWhichChannel() async throws {
        connect()
        let root = await dashboard()
        XCTAssertFalse(root.labels.contains(PyroTestText.standBack), "nobody stands back by radio: \(root.labels)")
        let list = try await page(from: root, PyroTestText.button, showing: "Test Pyro Channel, Atlas")
        XCTAssertTrue(list.labels.isSuperset(of: [
            "CH1, Not Read, Disabled, Test", "CH2, Not Read, 300ft AGL on descent, Test", "CH3, Not Read, Disabled, Test",
            "CH4, Not Read, Disabled, Test",
        ]), "\(list.labels)")
        let test = try await page(from: list, "CH3", showing: "Atlas, CH3")
        XCTAssertTrue(test.labels.contains("Disabled. The test fires it anyway."), "\(test.labels)")
        XCTAssertFalse(test.labels.contains("VIA LoRa"), "\(test.labels)")
        try await test.tap("Close")
        await list.waitForNoSheet()
        try await list.tap("Cancel")
        await root.waitForNoSheet()
    }

    /// The rocket refuses these. The button stays, gray, with the reason,
    /// wherever it is.
    func testATestThatCannotRunSaysWhy() async throws {
        let board = connect()
        let root = await dashboard()
        for (frame, why) in [
            (#"{"st":"READY","fs":0}"#, "The flight computer is off"),
            (#"{"st":"INFLIGHT","fs":16}"#, "The rocket is in flight"),
            (#"{"st":"LANDED","fs":16}"#, "The rocket has landed. Restart the flight computer to test."),
        ] {
            board.receive(frame)
            await settle(0.5)
            XCTAssertTrue(root.labels.contains(why), "\(root.labels)")
            try await root.tap(PyroTestText.button, disabled: true)
            let page = try await openTile(on: root)
            XCTAssertTrue(page.labels.contains(why), "\(page.labels)")
            try await page.tap(PyroChannelText.test, disabled: true)
            try await page.tap("Cancel")
            await root.waitForNoSheet()
        }
        board.receive(BoardPower.on.rawValue)
        await settle(0.5)
        XCTAssertFalse(try root.element(PyroTestText.button).accessibilityTraits.contains(.notEnabled))
    }

    /// The screen names what fires: what the board holds, not what is typed.
    func testTheTestNamesItsRocketAndChannel() async throws {
        connect()
        let page = try await openTile(on: await dashboard())
        try await page.type("400", over: "300")
        let test = try await self.page(from: page, PyroChannelText.test, showing: "Atlas, CH2")
        XCTAssertTrue(test.labels.contains("Set to 300ft AGL on descent"), "\(test.labels)")
        try await test.tap("Close")
        await page.waitForNoSheet()
        XCTAssertEqual(page.fields, ["400"])
    }

    // MARK: - Through a base station

    /// The tile looked like a setting, and opened a test fire (user, 2026-12-28).
    func testOverTheRadioTheTileOpensThePageToLookAt() async throws {
        overTheRadio()
        let root = await dashboard()
        var page = try await page(from: root, "CH 2", showing: "CH2, Atlas")
        XCTAssertTrue(page.labels.isSuperset(of: [
            "Enabled, Yes", "Trigger, Altitude on descent", "Altitude AGL, 300 ft", PyroTestText.toChange, PyroTestText.standBack,
        ]), "\(page.labels)")
        XCTAssertFalse(page.labels.contains("Save"), "\(page.labels)")
        XCTAssertEqual(page.fields, [])
        let test = try await self.page(from: page, PyroChannelText.test, showing: "Atlas, CH2")
        XCTAssertTrue(test.labels.isSuperset(of: ["Set to 300ft AGL on descent", "VIA LoRa"]), "\(test.labels)")
        try await test.tap("Close")
        await page.waitForNoSheet()
        try await page.tap("Done")
        await root.waitForNoSheet()

        page = try await self.page(from: root, "CH 3", showing: "CH3, Atlas")
        XCTAssertTrue(page.labels.contains("Enabled, No"), "\(page.labels)")
        XCTAssertFalse(page.labels.contains { $0.hasPrefix("Trigger") }, "\(page.labels)")
    }

    /// The app has not seen what the board of Big Blue holds, and says how it
    /// gets that.
    func testOverTheRadioSettingsTheAppHasNotSeenAreUnknown() async throws {
        let station = overTheRadio()
        hears(station, 2, "Backup")
        station.focusRocketID = 2
        let page = try await page(from: await dashboard(), "CH 1", showing: "CH1, Big Blue")
        XCTAssertTrue(page.labels.isSuperset(of: [PyroTestText.unknown, PyroRocket.unknownNote]), "\(page.labels)")
        XCTAssertFalse(page.labels.contains(PyroTestText.toChange), "\(page.labels)")
        let test = try await self.page(from: page, PyroChannelText.test, showing: "Big Blue, CH1")
        XCTAssertTrue(test.labels.contains(PyroTestText.unknown), "\(test.labels)")
    }

    /// The page and the test are of the rocket they were opened for, whichever
    /// the base station follows by then.
    func testOverTheRadioAPageStaysWithItsRocket() async throws {
        let station = overTheRadio(), moved = "The base station now follows another rocket"
        hears(station, 2, "Backup")
        station.focusRocketID = 1
        let page = try await page(from: await dashboard(), "CH 2", showing: "CH2, Atlas")
        station.focusRocketID = 2
        await settle(0.5)
        XCTAssertTrue(page.labels.isSuperset(of: ["CH2, Atlas", "Altitude AGL, 300 ft", moved]), "\(page.labels)")
        XCTAssertFalse(page.labels.contains { $0.hasPrefix("Continuity") }, "\(page.labels)")
        try await page.tap(PyroChannelText.test, disabled: true)

        station.focusRocketID = 1
        await settle(0.5)
        XCTAssertFalse(page.labels.contains(moved), "\(page.labels)")
        let test = try await self.page(from: page, PyroChannelText.test, showing: "Atlas, CH2")
        station.focusRocketID = 2
        await settle(0.5)
        XCTAssertTrue(test.labels.isSuperset(of: ["Atlas, CH2", moved]), "\(test.labels)")
        try await test.tap("FIRE", disabled: true)
    }

    func testOverTheRadioTheButtonUnderTheTiles() async throws {
        let station = overTheRadio()
        let root = await dashboard()
        XCTAssertTrue(root.labels.contains(PyroTestText.standBack), "\(root.labels)")
        let list = try await page(from: root, PyroTestText.button, showing: "Test Pyro Channel, Atlas")
        XCTAssertTrue(list.labels.contains(PyroTestText.standBack), "\(list.labels)")
        let test = try await page(from: list, "CH2", showing: "Atlas, CH2")
        XCTAssertTrue(test.labels.contains("VIA LoRa"), "\(test.labels)")
        try await test.tap("Close")
        await list.waitForNoSheet()
        try await list.tap("Cancel")
        await root.waitForNoSheet()

        hears(station, 1, "Beetle", more: #","dup":1"#)
        await settle(0.5)
        XCTAssertTrue(root.labels.contains("Two boards may be using this board ID — pyro testing is blocked"), "\(root.labels)")
        try await root.tap(PyroTestText.button, disabled: true)
    }

    // MARK: - From Settings

    func testTheRowsInSettings() async throws {
        let board = connect()
        let root = await host(SettingsView(device: board))
        try await root.open(.pyro)
        XCTAssertTrue(root.labels.isSuperset(of: ["CH1, Disabled", "CH2, 300ft AGL on descent", "CH3, Disabled", "CH4, Disabled",
                                                  "On the Flight Computer"]), "\(root.labels)")
        let page = try await root.openChannel(2)
        try await page.type("400", over: "300")
        try await page.tap("Save")
        await window!.rootViewController!.waitForNoSheet()
        XCTAssertTrue(root.labels.isSuperset(of: ["CH2, 400ft AGL on descent", PyroDelivery.sending.text]), "\(root.labels)")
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

    /// A base station that hears Atlas's board, and follows it. The phone knows
    /// Big Blue's, too.
    @discardableResult
    private func overTheRadio() -> BLEDevice {
        store.moveBoard("BOARD2", to: store.addRocket(name: "Big Blue").id)
        fleet.knownDevices.deviceDidReportIdentity(unitID: "BOARD2", name: "Backup", deviceType: .rocket, networkID: 5,
                                                   rocketID: 2, pusher: nil)
        let link = UUID(), station = FirmwareUpdateLiveDeviceTests.LinkedDevice(link, name: "TR-B-Test")
        station.commandTap = { _, _ in }
        fleet.linkDidConnect(station, link: link, name: "TR-B-Test")
        station.receive(report: "config_identity", ["uid": "BASE1", "dt": "B", "nid": 5])
        hears(station, 1, "Beetle")
        return station
    }

    /// From now on, twice a second as from a rocket: 3 s after its last frame it
    /// is not heard any more, and a slow Mac takes longer to open a page.
    private func hears(_ station: BLEDevice, _ boardID: Int, _ name: String, more: String = "") {
        let frame = #"{"rid":\#(boardID),"st":"READY","run":"\#(name)"\#(more)}"#
        onAir[boardID] = frame
        station.receive(frame)
        guard radio == nil else { return }
        radio = Timer.scheduledTimer(withTimeInterval: 0.5, repeats: true) { [weak self] _ in
            MainActor.assumeIsolated { self?.onAir.values.forEach { station.receive($0) } }
        }
    }

    /// What `button` opens over `screen`, once it is up and says `label`.
    private func page(from screen: UIViewController, _ button: String, showing label: String) async throws -> UIViewController {
        for _ in 0..<40 where !screen.labels.contains(where: { $0.hasPrefix(button) }) { await settle(0.1) }
        try await screen.tap(button)
        for _ in 0..<60 {
            if let page = screen.topSheet, !page.isBeingPresented, page.labels.contains(label) { return page }
            await settle(0.1)
        }
        return try XCTUnwrap(nil, "no \(label): \(screen.topSheet?.labels ?? [])")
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
