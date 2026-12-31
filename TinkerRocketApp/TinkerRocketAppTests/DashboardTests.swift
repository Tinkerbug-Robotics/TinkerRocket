//
//  DashboardTests.swift
//  TinkerRocketAppTests
//
//  The whole dashboard, over a fleet that the test connects boards to. What its
//  parts do is tested with each of them; here is that the dashboard has them and
//  joins them up: the lines of the front page, the questions about a board that
//  connects, the settings sync, and whose settings and checklist it opens.
//  Hosted, and async for the teardown (iOS 26.2, see SettingsNavigationTests).
//

import SwiftUI
import XCTest
@testable import TinkerRocketApp

@MainActor
final class DashboardTests: XCTestCase {

    private var directory: URL!
    private var suiteName: String!
    private var defaults: UserDefaults!
    private var window: UIWindow?
    private var automationWas: Int32?
    private var store: RocketProfileStore!
    private var preflight: PreflightStore!
    private var syncer: ActiveRocketSyncer!
    private var fleet: BLEFleet!

    override func setUp() async throws {
        automationWas = try XCTUnwrap(AccessibilityAutomation.get(), "no accessibility automation setting")
        AccessibilityAutomation.set(1)
        directory = FileManager.default.temporaryDirectory
            .appendingPathComponent("DashboardTests-\(UUID().uuidString)", isDirectory: true)
        suiteName = "DashboardTests-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suiteName)
        preflight = PreflightStore(directory: directory.appendingPathComponent("preflight"))
        syncer = ActiveRocketSyncer()
        openApp()
    }

    /// The app is started. A second time it knows of the boards and their
    /// rockets what it wrote down before.
    private func openApp() {
        syncer.detach()
        store = RocketProfileStore(directory: directory.appendingPathComponent("rockets"), defaults: defaults)
        fleet = BLEFleet(knownDevices: KnownDeviceStore(defaults: defaults))
    }

    override func tearDown() async throws {
        RocketUpdateStore.shared.setRunning("BOARD1", false)
        syncer.detach()
        fleet.disconnectAll()
        window?.rootViewController?.presentedViewController?.dismiss(animated: false)
        window?.isHidden = true
        window = nil
        if let was = automationWas { AccessibilityAutomation.set(was) }
        automationWas = nil
        try? FileManager.default.removeItem(at: directory)
        defaults.removePersistentDomain(forName: suiteName)
    }

    func testTheFrontPageSaysWhichBoardLeftItsRocket() async throws {
        provision("BOARD1", in: rocket("Atlas"))
        fleet.knownDevices.deviceDidReportIdentity(unitID: "BOARD1", name: "Board A", deviceType: .rocket, networkID: 5,
                                                   rocketID: 1, pusher: nil)
        store.unassignBoard("BOARD1", reason: .differed)
        let root = await host()
        XCTAssertTrue(root.labels.contains(BoardText.leftRocket(board: "Board A", rocket: "Atlas")), "\(root.labels)")
    }

    func testABoardThatConnectsIsAskedAbout() async throws {
        let root = await host()
        report(connect("TR-R-Test"))
        await waitForSheet("Hardware ID: BOARD1", on: root)
    }

    func testABoardIsSyncedAndItsRocketIsOnTheDashboard() async throws {
        let atlas = rocket("Atlas")
        provision("BOARD1", in: atlas)
        store.edit(atlas) { $0.pidKp = 0.55 }
        let root = await host()
        let board = connect("TR-R-Test")
        var sent: [UInt8] = []
        board.commandTap = { command, _ in sent.append(command) }
        report(board)
        await settle(0.5)
        XCTAssertTrue(syncer.isAttached(board))
        XCTAssertTrue(sent.contains(13), "its PID gains: \(sent)")
        XCTAssertTrue(root.labels.contains { $0.hasPrefix("Atlas, Board A, On Pad, Now") }, "\(root.labels)")
    }

    /// While a firmware update runs on the board it is sent nothing. The board
    /// sends no word of that, so it is the dashboard that has the sync look
    /// again: its line says why the change waits.
    func testTheSyncLooksAgainWhenAnUpdateRuns() async throws {
        let atlas = rocket("Atlas")
        provision("BOARD1", in: atlas)
        let root = await host()
        let board = connect("TR-R-Test")
        board.tapAnswersWrites = false
        board.commandTap = { _, _ in }
        report(board)
        store.edit(atlas) { $0.pidKp = 0.55 }
        await settle()
        XCTAssertEqual(syncer.syncState, .sending([.pid]))
        RocketUpdateStore.shared.setRunning("BOARD1", true)
        await settle()
        XCTAssertEqual(syncer.syncState, .failed(ActiveRocketSyncer.heldText))
        XCTAssertTrue(root.labels.contains { $0.contains(ActiveRocketSyncer.heldText) }, "\(root.labels)")
    }

    /// My Devices is gone, or can't be read. The boards that are in rockets are
    /// in it again, all of them. With the one alone that connects first, the
    /// next start would take the others for forgotten, and out of their rockets.
    func testTheBoardsInRocketsAreInMyDevicesAgainWhenItCannotBeRead() async throws {
        for stored in [nil, Data("[{}]".utf8)] {
            let atlas = rocket("Atlas"), borealis = rocket("Borealis")
            provision("BOARD1", in: atlas)
            provision("BOARD2", in: borealis)
            fleet.knownDevices.markProvisioned("BOARD3")
            store.moveBoard("BOARD3", to: atlas)
            store.unassignBoard("BOARD3")
            defaults.set(stored, forKey: "knownDevices.v1")
            openApp()
            _ = await host()
            report(connect("TR-R-Test"))
            await settle()

            openApp()
            XCTAssertEqual(store.rocketOfBoard("BOARD1"), atlas)
            XCTAssertEqual(store.rocketOfBoard("BOARD2"), borealis)
            XCTAssertEqual(fleet.knownDevices.devices.map(\.unitID).sorted(), ["BOARD1", "BOARD2"])
            XCTAssertTrue(fleet.knownDevices.devices.allSatisfy { $0.provisioned && $0.deviceType == .rocket })

            fleet.knownDevices.forget("BOARD2")
            openApp()
            XCTAssertNil(store.rocketOfBoard("BOARD2"), "forgotten")
            XCTAssertEqual(store.rocketOfBoard("BOARD1"), atlas)
        }
    }

    /// The bar's icons are those of the rocket on screen, also beside a base
    /// station (user, 2026-12-28, who could not find the rocket's settings).
    func testTheBoardsSettingsOpenBesideABaseStation() async throws {
        provision("BOARD1", in: rocket("Atlas"))
        let root = await host()
        let board = connect("TR-R-Test")
        report(board)
        await settle()
        XCTAssertTrue(fleet.barDevice === board)

        let station = connect("TR-B-Test")
        station.receive(report: "config_identity", ["uid": "BASE1", "dt": "B"])
        await settle()
        XCTAssertTrue(fleet.barDevice === board)
        XCTAssertTrue(fleet.mapDevice === station)
        try await root.tap("Settings")
        await waitForSheet("Send All Settings to Board", on: root)
        let sheet = try XCTUnwrap(root.presentedViewController)
        XCTAssertTrue(sheet.labels.isSuperset(of: ["Board", "Calibration", "Network", "Radio Link",
                                                      "Rocket, Not Reported", "Base Station, Not Reported"]), "\(sheet.labels)")
        XCTAssertEqual(fleet.openedLink, board.peripheralID)
    }

    /// Its own open from its line's name, whatever rocket is on screen.
    func testTheBaseStationsNameOpensItsOwn() async throws {
        provision("BOARD1", in: rocket("Atlas"))
        fleet.knownDevices.markProvisioned("BASE1")
        let root = await host()
        report(connect("TR-R-Test"))
        let station = connect("TR-B-Test")
        station.receive(report: "config_identity", ["uid": "BASE1", "un": "Field Base", "dt": "B"])
        await settle()
        // The menu is the system's, in a view of its own over the page.
        func texts(_ view: UIView) -> [String] {
            ((view as? UILabel)?.text).map { [$0] } ?? view.subviews.flatMap(texts)
        }
        func menu(_ log: String) -> Bool {
            let all = Set((window?.windowScene?.windows ?? []).flatMap(texts))
            return all.isSuperset(of: ["Settings", "LoRa Logs", log])
        }
        XCTAssertFalse(menu("Start Base Stn Log"))
        try await root.tap("Field Base")
        for _ in 0..<60 where !menu("Start Base Stn Log") { await settle(0.05) }
        XCTAssertTrue(menu("Start Base Stn Log"))
        // The rocket's page has a button for the rocket's log only.
        XCTAssertTrue(root.buttons.contains("Start Rocket Log"))
        XCTAssertFalse(root.buttons.contains("Start Base Stn Log"))
    }

    /// The menu's word is the state the base station reported last.
    func testTheMenuStopsALogThatRuns() async throws {
        provision("BOARD1", in: rocket("Atlas"))
        fleet.knownDevices.markProvisioned("BASE1")
        let root = await host()
        report(connect("TR-R-Test"))
        let station = connect("TR-B-Test")
        station.receive(report: "config_identity", ["uid": "BASE1", "un": "Field Base", "dt": "B"])
        station.receive(#"{"soc":-1,"fs":128}"#)
        await settle()
        func texts(_ view: UIView) -> [String] {
            ((view as? UILabel)?.text).map { [$0] } ?? view.subviews.flatMap(texts)
        }
        func menu() -> [String] {
            (window?.windowScene?.windows ?? []).flatMap(texts).filter { $0.hasSuffix("Base Stn Log") }
        }
        try await root.tap("Field Base")
        for _ in 0..<60 where menu().isEmpty { await settle(0.05) }
        XCTAssertEqual(menu(), ["Stop Base Stn Log"])
    }

    /// Of a rocket that is only on the radio the files do not open, and never the
    /// base station's in their place: it says why, and offers both. The settings
    /// are one page for the two, with what is connected.
    func testARocketOnTheRadioAsksToBeConnected() async throws {
        provision("BOARD1", in: rocket("Atlas"))
        fleet.knownDevices.deviceDidReportIdentity(unitID: "BOARD1", name: "Board A", deviceType: .rocket, networkID: 5,
                                                   rocketID: 1, pusher: nil)
        fleet.knownDevices.markProvisioned("BASE1")
        let root = await host()
        let station = connect("TR-B-Test")
        station.receive(report: "config_identity", ["uid": "BASE1", "un": "Field Base", "dt": "B"])
        await settle()
        XCTAssertTrue(fleet.barDevice === station, "no rocket is on screen")

        station.receive(#"{"rid":1,"run":"Board A","st":"READY","fs":64,"h":1}"#)
        await settle()
        XCTAssertNil(fleet.barDevice)
        try await root.tap("Files")
        let question = try await root.alert()
        XCTAssertEqual(question.title, "Connect to Atlas?")
        XCTAssertEqual(question.message?.contains("Its flights open once"), true, question.message ?? "nil")
        XCTAssertEqual(question.actions.map(\.title).filter { $0 != RadioOnlyPrompt.connect }, ["Base Station Logs", "Cancel"])
        try await question.press("Base Station Logs")
        await waitForSheet("LoRa Logs", on: root)
        try await XCTUnwrap(root.presentedViewController).tap("Done")
        for _ in 0..<100 where root.presentedViewController != nil { await settle(0.05) }

        try await root.tap("Settings")
        await waitForSheet(SettingsCopy.notConnected(heard: true), on: root)
        XCTAssertTrue(try XCTUnwrap(root.presentedViewController).labels.contains("Base Station, Not Reported"))
    }

    /// Of two boards connected directly the one on screen is synced, and the
    /// toolbar and the checklist are its own, also when both are in one rocket.
    func testATapOnARowBringsThatBoard() async throws {
        preflight.addMasterItem(.auto(.loggingActive))
        let atlas = rocket("Atlas")
        for unit in ["BOARD1", "BOARD2"] { provision(unit, in: atlas) }
        let root = await host()
        let first = connect("TR-R-Test"), second = connect("TR-R-Test")
        // The first one has yet to report its settings. Only the second one logs.
        first.receive(BoardPower.on.rawValue)
        first.receive(report: "config_identity", ["uid": "BOARD1"])
        report(second, uid: "BOARD2", name: "Board B", id: 2)
        second.receive(#"{"st":"READY","fs":80}"#)
        await settle()
        XCTAssertTrue(syncer.isAttached(first))
        XCTAssertTrue(fleet.barDevice === first)

        XCTAssertTrue(root.labels.contains("Checklist 0/1"), "\(root.labels)")
        try await root.tap("Atlas, Board B")
        XCTAssertTrue(fleet.barDevice === second)
        try await root.tap("Checklist complete")
        await waitForSheet("All 1 steps complete", on: root)
        XCTAssertTrue(syncer.isAttached(second))
        XCTAssertEqual(fleet.openedLink, second.peripheralID)
        try await XCTUnwrap(root.presentedViewController).tap("Close")
        await settle(0.5)
        XCTAssertNil(root.presentedViewController)
        XCTAssertTrue(fleet.barDevice === second, "it stays the active one")

        try await root.tap("Atlas, Board A")
        XCTAssertTrue(syncer.isAttached(first))
        XCTAssertTrue(fleet.barDevice === first)
    }

    // MARK: - Drift Prediction from a connected page (user, 2026-12-27)

    /// The toolbar's wind icon opens Drift Prediction on the rocket that the
    /// connected board flies in, whichever rocket was used there last.
    func testDriftPredictionOpensOnTheConnectedBoardsRocket() async throws {
        let atlas = rocket("Atlas"), zeus = rocket("Zeus")
        provision("BOARD1", in: atlas)
        defaults.set(zeus.uuidString, forKey: "dp_rocketId")
        let root = await host()
        XCTAssertEqual(root.buttons.filter { $0 == DriftPredictionView.title }.count, 1, "the front page's: \(root.buttons)")
        report(connect("TR-R-Test"))
        await settle()
        XCTAssertEqual(fleet.driftPredictionRocket(in: store), atlas)

        try await root.tap(DriftPredictionView.title)
        await waitForSheet("Forecast winds, up to 16 days ahead.", on: root)
        let sheet = try XCTUnwrap(root.presentedViewController)
        XCTAssertTrue(sheet.buttons.contains("Rocket, Atlas"), "\(sheet.buttons)")
        XCTAssertEqual(defaults.string(forKey: "dp_rocketId"), atlas.uuidString, "the rocket used there from now on")
    }

    /// From a base station's page it is the rocket of the board it follows.
    /// Where the app cannot name that one, the active rocket.
    func testDriftPredictionOpensOnTheRocketABaseStationFollows() async throws {
        let atlas = rocket("Atlas"), zeus = rocket("Zeus")
        provision("BOARD1", in: zeus)
        fleet.knownDevices.deviceDidReportIdentity(unitID: "BOARD1", name: "Board A", deviceType: .rocket, networkID: 5,
                                                   rocketID: 1, pusher: nil)
        fleet.knownDevices.markProvisioned("BASE1")
        store.setActive(atlas)
        defaults.set(atlas.uuidString, forKey: "dp_rocketId")
        let root = await host()
        let station = connect("TR-B-Test")
        station.receive(report: "config_identity", ["uid": "BASE1", "dt": "B"])
        await settle()
        XCTAssertTrue(fleet.barDevice === station)
        XCTAssertEqual(fleet.driftPredictionRocket(in: store), atlas, "it has heard no board yet")

        station.receive(#"{"rid":1,"run":"Board A","st":"READY","fs":64,"h":1}"#)
        await settle()
        XCTAssertEqual(fleet.driftPredictionRocket(in: store), zeus)
        try await root.tap(DriftPredictionView.title)
        await waitForSheet("Forecast winds, up to 16 days ahead.", on: root)
        XCTAssertTrue(try XCTUnwrap(root.presentedViewController).buttons.contains("Rocket, Zeus"))
        XCTAssertEqual(defaults.string(forKey: "dp_rocketId"), zeus.uuidString)
    }

    /// With neither it opens as it does from the front page: nothing is chosen for it.
    func testDriftPredictionIsGivenNoRocketWhereNoneIsActive() async throws {
        _ = rocket("Atlas")
        fleet.knownDevices.markProvisioned("BASE1")
        _ = await host()
        let station = connect("TR-B-Test")
        station.receive(report: "config_identity", ["uid": "BASE1", "dt": "B"])
        await settle()
        XCTAssertNil(store.activeRocket)
        XCTAssertNil(fleet.driftPredictionRocket(in: store))
    }

    /// The ✕ is where a back arrow would be: a tap on it drops nothing yet.
    func testTheCrossAsksWhichBoardToDisconnect() async throws {
        fleet.knownDevices.markProvisioned("BASE1")
        let root = await host()
        fleet.startVirtualRocket()
        await settle()
        let rocket = try XCTUnwrap(fleet.devices.first)
        try await root.tap("Disconnect")
        var question = try await root.alert()
        XCTAssertEqual(question.title, "Disconnect \(rocket.displayName)?")
        XCTAssertEqual(question.actions.map(\.title), ["Disconnect", "Cancel"])
        try await question.press("Cancel")
        XCTAssertTrue(fleet.devices.contains { $0 === rocket })

        let station = connect("TR-B-Test")
        station.receive(report: "config_identity", ["uid": "BASE1", "un": "Field Base", "dt": "B"])
        await settle()
        try await root.tap("Disconnect")
        question = try await root.alert()
        let one = "Disconnect \(rocket.displayName)"
        XCTAssertEqual(question.title, "Disconnect?")
        XCTAssertEqual(question.actions.map(\.title), [one, "Disconnect Field Base", "Disconnect all", "Cancel"])
        try await question.press(one)
        XCTAssertEqual(fleet.devices.count, 1)
        XCTAssertTrue(fleet.devices.first === station, "the other one stays")
    }

    /// The "+1" of the verdict (user, 2026-12-28): a tap on it opens every
    /// reason right there, however far down the page is, and the next closes them.
    func testATapOnTheVerdictOpensItsReasons() async throws {
        provision("BOARD1", in: rocket("Atlas"))
        let root = await host()
        window?.frame.size.height = 760
        let board = connect("TR-R-Test")
        board.commandTap = { _, _ in }
        report(board)
        // No battery reading, and the EKF not settled yet. Old data has no
        // reasons, so it keeps coming.
        func says() { board.receive(#"{"st":"READY","fs":16,"nsat":12,"h":\#(0x100165)}"#) }
        says()
        await settle(0.5)
        let reasons = PadVerdict.of(board.telemetry, relayed: false).reasons.map(\.long)
        XCTAssertEqual(reasons.count, 2, "\(reasons)")
        func said() -> [Bool] { reasons.map { reason in root.labels.contains { $0.contains(reason) } } }
        XCTAssertTrue(root.labels.contains("Readiness"), "\(root.labels)")
        XCTAssertEqual(said(), [false, false], "\(root.labels)")

        func scroll(_ view: UIView) -> UIScrollView? {
            if let page = view as? UIScrollView, page.contentSize.height > page.bounds.height + 100 { return page }
            return view.subviews.lazy.compactMap(scroll).first
        }
        let page = try XCTUnwrap(scroll(root.view))
        let down = page.contentSize.height - page.bounds.height
        page.setContentOffset(CGPoint(x: 0, y: down), animated: false)
        says()
        await settle()
        func row() -> [Bool] {
            let spoken = root.labels.first { $0.hasPrefix("Atlas") && $0.contains("Not ready") } ?? ""
            return reasons.map(spoken.contains)
        }
        XCTAssertEqual(row(), [false, false], "\(root.labels)")
        for open in [true, false] {
            try await root.tap("Atlas")
            for _ in 0..<100 where row() != [open, open] { says(); await settle(0.05) }
            XCTAssertEqual(row(), [open, open], "\(root.labels)")
            XCTAssertGreaterThan(page.contentOffset.y, down / 2, "the page stays where it was")
        }
    }

    /// The banner over the cards says why there is no GNSS where the rocket
    /// does, in the air as well.
    func testTheNoGnssBannerSaysWhy() async throws {
        provision("BOARD1", in: rocket("Atlas"))
        let root = await host()
        let board = connect("TR-R-Test")
        report(board)
        for (why, says) in [(0, ""), (1, "The GNSS module does not answer. "), (2, "There was no GNSS fix in time. "),
                            (3, "The flight computer started without its GNSS module. ")] {
            for (state, fs) in [("PRELAUNCH", 16), ("INFLIGHT", 17)] {
                let banner = says + "No position, landing prediction or flight stabilization. Apogee, deployment and"
                    + " landing detection still work."
                let frame = #"{"st":"\#(state)","fs":\#(fs | why << 11),"nsat":0,"h":\#(3 << 8 | 3 << 22)}"#
                for _ in 0..<40 where !root.labels.contains(banner) { board.receive(frame); await settle(0.05) }
                XCTAssertTrue(root.labels.contains(banner), "\(state) \(why): \(root.labels)")
            }
        }
    }

    /// What the battery's color does not say of a pack by its type
    /// (`BatteryText.advisory`): once, wherever it is seen.
    func testAPackOfTheWrongTypeIsSaidWhereverItIsSeen() async throws {
        provision("BOARD1", in: rocket("Atlas"))
        let root = await host()
        let board = connect("TR-R-Test")
        report(board)
        board.fcBoardRev = "M3"
        func count(_ text: String) -> Int { root.labels.filter { $0.contains(text) }.count }
        func says(_ json: String) async { board.receive(json); await settle(0.5) }

        await says(#"{"st":"READY","fs":0,"h":0,"vol":6.6,"btp":2}"#)
        let unfit = "This Beetle needs about 7.0 V to start"
        XCTAssertEqual(count(unfit), 1, "\(root.labels)")
        await says(#"{"st":"READY","fs":16,"h":\#(3 << 10),"vol":6.6,"btp":2}"#)
        XCTAssertEqual(count(unfit), 0, "\(root.labels)")
        XCTAssertEqual(count("Do not fly — wrong battery type"), 1, "\(root.labels)")

        // With the flight computer off nothing judges the pack: the app does.
        await says(#"{"st":"READY","fs":0,"h":0,"vol":6.97,"soc":10}"#)
        XCTAssertEqual(count("Battery 6.9 V is low. Charge it or unplug it."), 1, "\(root.labels)")
        // Why the board was gone, also once it is on with a full pack.
        for fs in [0, 16] {
            await says(#"{"st":"READY","fs":\#(fs),"h":\#(1 << 10),"vol":8.3,"soc":98,"slp":1}"#)
            XCTAssertEqual(count(BatteryText.slept), 1, "fs \(fs): \(root.labels)")
        }
    }

    /// A tap on a dot that is not green says why, and what it means for the
    /// flight. The page follows the dot (user, 2026-12-28).
    func testATapOnADotSaysWhy() async throws {
        provision("BOARD1", in: rocket("Atlas"))
        let root = await host()
        let board = connect("TR-R-Test")
        board.commandTap = { _, _ in }
        report(board)
        // Everything green but the Mag.
        func says(mag: Int) { board.receive(#"{"st":"PRELAUNCH","fs":16,"vol":7.9,"nsat":12,"h":\#(0x101515 | mag << 6)}"#) }
        says(mag: 2)
        await settle(0.5)
        XCTAssertTrue(root.buttons.contains("Mag"), "\(root.buttons)")
        XCTAssertFalse(root.buttons.contains("Baro"), "a green dot has nothing to say")
        try await root.tap("Mag")
        await waitForSheet(DotDetail.whyTitle, on: root)
        let sheet = try XCTUnwrap(root.presentedViewController)
        func page() -> DotDetail {
            let row = board.telemetry.sensorHealthRows.first { $0.name == "Mag" }!
            return DotDetail.of(row, in: board.telemetry, relayed: false, known: .init(steers: true))
        }
        let orange = page()
        for text in [orange.why, orange.fix, "If You Fly Anyway", "Magnetometer, Orange"] {
            XCTAssertTrue(sheet.labels.contains(text), "no \(text) in \(sheet.labels)")
        }
        XCTAssertTrue(sheet.labels.contains { $0.hasPrefix("You can fly like this") }, "\(sheet.labels)")
        for _ in 0..<100 where !sheet.labels.contains("It is good now.") { says(mag: 1); await settle(0.05) }
        XCTAssertTrue(sheet.labels.contains("Magnetometer, Good"), "\(sheet.labels)")
        XCTAssertFalse(sheet.labels.contains("If You Fly Anyway"))
        try await sheet.tap("Done")
        for _ in 0..<100 where root.presentedViewController != nil { await settle(0.05) }
        XCTAssertFalse(root.buttons.contains("Mag"), "\(root.buttons)")
    }

    /// The radio is what is left of a rocket once the phone is out of Bluetooth
    /// range, so its Signal tile has it as soon as a base station is connected
    /// (user, 2026-12-28).
    func testWithABaseStationTheSignalTileHasTheRadioOfTheRocketOnScreen() async throws {
        let root = await host()
        window?.frame.size.height = 1200
        let board = connect("TR-R-Test")
        board.commandTap = { _, _ in }
        report(board)
        func shows(_ texts: [String]) async -> [Bool] {
            var has: [Bool] = []
            for _ in 0..<30 {
                board.receive(#"{"st":"READY","fs":16,"vol":8.1,"nsat":12,"h":\#(0x100555)}"#)
                await settle(0.05)
                has = texts.map(root.labels.contains)
                if !has.contains(false) { break }
            }
            return has
        }
        var has = await shows(["Bluetooth", "LoRa"])
        XCTAssertEqual(has, [true, false], "\(root.labels)")

        let station = connect("TR-B-Test")
        station.receive(report: "config_identity", ["uid": "BASE1", "un": "Field Base", "dt": "B"])
        has = await shows(["Bluetooth", "LoRa", "Not Connected"])
        XCTAssertEqual(has, [true, true, true], "\(root.labels)")
        station.receive(#"{"rid":2,"run":"Board B","st":"READY","rssi":-88}"#)
        station.receive(#"{"rid":1,"run":"Board A","st":"READY","rssi":-71}"#)
        has = await shows(["Bluetooth", "LoRa", "-71 dBm"])
        XCTAssertEqual(has, [true, true, true], "\(root.labels)")
        XCTAssertFalse(root.labels.contains("-88 dBm"), "another rocket's")
    }

    /// While a base station is connected Readiness has a LoRa dot: whether that
    /// hears the rocket on screen (user, 2026-12-28). It never changes the
    /// verdict, and its page stays right when the base station goes.
    func testWithABaseStationReadinessHasALoraDot() async throws {
        provision("BOARD1", in: rocket("Atlas"))
        let root = await host()
        window?.frame.size.height = 1200
        let board = connect("TR-R-Test")
        board.commandTap = { _, _ in }
        report(board)
        /// Everything green, over the rocket's own link.
        func shows(_ what: () -> Bool) async -> Bool {
            for _ in 0..<60 {
                board.receive(#"{"st":"PRELAUNCH","fs":16,"vol":7.9,"nsat":12,"h":\#(0x101555)}"#)
                await settle(0.05)
                if what() { return true }
            }
            return false
        }
        func ready() -> Bool { root.labels.contains { $0.contains("Ready to fly") } }
        var ok = await shows { ready() && root.labels.contains("GNSS") }
        XCTAssertTrue(ok, "\(root.labels)")
        // Neither the dot nor the Signal card's bar of that name.
        XCTAssertFalse(root.labels.contains("LoRa"), "no base station: \(root.labels)")

        let station = connect("TR-B-Test")
        station.receive(report: "config_identity", ["uid": "BASE1", "un": "Field Base", "dt": "B"])
        ok = await shows { root.buttons.contains("LoRa") }
        XCTAssertTrue(ok, "it is not heard: \(root.buttons)")
        XCTAssertTrue(ready(), "\(root.labels)")
        // Another rocket's frames are not this one's.
        station.receive(#"{"rid":2,"run":"Board B","st":"READY","rssi":-88}"#)
        ok = await shows { root.labels.contains { $0.hasPrefix("Board B, ") } }
        XCTAssertTrue(ok, "\(root.labels)")
        XCTAssertTrue(root.buttons.contains("LoRa"), "\(root.buttons)")
        XCTAssertFalse(root.labels.contains("-88"), "\(root.labels)")

        try await root.tap("LoRa")
        await waitForSheet(DotDetail.whyTitle, on: root)
        let sheet = try XCTUnwrap(root.presentedViewController)
        let never = LoraDot.neverHeard.detail
        for text in [never.why, never.fix, "If You Fly Anyway", never.flight, "Radio Link, Orange"] {
            XCTAssertTrue(sheet.labels.contains(text), "no \(text) in \(sheet.labels)")
        }
        ok = await shows {
            station.receive(#"{"rid":1,"run":"Board A","st":"PRELAUNCH","rssi":-71}"#)
            return sheet.labels.contains("Radio Link, Good")
        }
        XCTAssertTrue(ok, "\(sheet.labels)")
        XCTAssertFalse(root.buttons.contains("LoRa"), "a green dot has nothing to say")
        // Not "good now" of a link nobody can see.
        fleet.linkDidDrop(station.peripheralID!, name: "Field Base") {}
        ok = await shows { sheet.labels.contains(LoraDot.noBaseStation.detail.why) }
        XCTAssertTrue(ok, "\(sheet.labels)")
        try await sheet.tap("Done")
        ok = await shows { root.presentedViewController == nil && !root.labels.contains("LoRa") }
        XCTAssertTrue(ok, "\(root.labels)")
        XCTAssertTrue(ready(), "\(root.labels)")
    }

    /// Over the radio, beside a green verdict, Readiness says what nobody can
    /// check there. With a reason there is something else to see to first.
    func testOverTheRadioWhatIsNotCheckedIsSaid() async throws {
        let root = await host()
        window?.frame.size.height = 900
        let station = connect("TR-B-Test")
        station.receive(report: "config_identity", ["uid": "BASE1", "un": "Field Base", "dt": "B"])
        func hears(_ more: String = "") {
            station.receive(#"{"rid":1,"run":"Board A","st":"PRELAUNCH","vol":8.1,"nsat":12,"h":\#(0x100555)\#(more)}"#)
        }
        func said(_ text: String) -> Bool { root.labels.contains { $0.contains(text) } }
        let notOverRadio = PadVerdict.notOverRadio(TelemetryData())
        hears()
        for _ in 0..<100 where !said(notOverRadio) { hears(); await settle(0.05) }
        XCTAssertTrue(said("Ready to fly") && said(notOverRadio), "\(root.labels)")
        for _ in 0..<100 where !said("two boards, one ID") { hears(#","dup":1"#); await settle(0.05) }
        XCTAssertTrue(said("two boards, one ID"), "\(root.labels)")
        XCTAssertFalse(said(notOverRadio), "\(root.labels)")
    }

    /// Power Off sends nothing until the question is answered, and the question
    /// names the rocket and what it is doing.
    func testPowerOffAsksFirst() async throws {
        provision("BOARD1", in: rocket("Atlas"))
        let root = await host()
        let board = connect("TR-R-Test")
        var sent: [Data] = []
        board.commandTap = { command, payload in if command == 8 { sent.append(payload) } }
        report(board)
        await settle()
        func question(_ first: String, line: UInt = #line) async throws -> UIAlertController {
            try await root.tap("Power Off")
            let question = try await root.alert()
            XCTAssertEqual(question.title, "Power off Atlas?", line: line)
            XCTAssertEqual(question.message?.hasPrefix(first), true, question.message ?? "nil", line: line)
            XCTAssertEqual(question.actions.map(\.title), ["Power Off", "Cancel"], line: line)
            XCTAssertEqual(question.actions.map(\.style), [.destructive, .cancel], line: line)
            return question
        }

        try await question("It is on and waiting for launch.").press("Cancel")
        XCTAssertEqual(sent, [])
        // It is asked on old data too, also when that says "in flight".
        board.receive(#"{"st":"INFLIGHT","fs":17,"ds":1,"age":12000}"#)
        await settle()
        try await question("Last heard 12 s ago: in flight.").press("Cancel")
        board.receive(#"{"st":"LANDED","fs":1617,"h":\#(0x5000)}"#)
        await settle()
        try await question("CH1 and CH2 did not fire.").press("Power Off")
        XCTAssertEqual(sent, [Data([0])])
        XCTAssertTrue(root.labels.contains("Powering off…"), "\(root.labels)")
    }

    /// On its own link the card's title is one of the five state words of
    /// docs/glossary.md, from the Power On tap to the landing (#2157).
    func testThePyroCardSaysOneStateAtATime() async throws {
        provision("BOARD1", in: rocket("Atlas"))
        let root = await host()
        let board = connect("TR-R-Test")
        var sent: [Data] = []
        board.commandTap = { command, payload in if command == 8 { sent.append(payload) } }
        report(board)
        let states = PyroLadder.State.allCases.map { "Pyro \($0.word)" }
        var labels: Set<String> = []
        /// The board says `frame` until the card has `title` and every one of `lines`.
        func shows(_ frame: String, _ title: String, _ lines: [String], line: UInt = #line) async {
            for _ in 0..<60 {
                board.receive(frame)
                await settle(0.05)
                labels = root.labels
                if labels.contains(title) && lines.allSatisfy(labels.contains) { break }
            }
            XCTAssertEqual(states.filter(labels.contains), [title], "\(labels)", line: line)
            XCTAssertEqual(lines.filter { !labels.contains($0) }, [], "\(labels)", line: line)
        }
        /// What stands beside the names of CH1 and CH2.
        func marks() -> [String?] {
            (1...2).map { ch in
                let tile = labels.first { $0.hasPrefix("CH \(ch)") } ?? ""
                return ["FIRED", "Not Fired", "Not Reported", "Sim"].first { tile.hasPrefix("CH \(ch), \($0)") }
            }
        }
        let twoCharges = 5 << 12
        let off = #"{"st":"READY","fs":0}"#
        await shows(off, "Pyro SAFE", [LinkLoss.safe, PowerOnText.caption])

        // Armed from the tap, before the board has answered.
        try await root.tap("Power On")
        await shows(off, "Pyro ARMED", [PyroLadder.armedStarting, PowerOnText.busyCaption])
        XCTAssertEqual(sent, [Data([1])])
        XCTAssertFalse(labels.contains(PowerOnText.caption), "\(labels)")

        await shows(#"{"st":"PRELAUNCH","fs":16,"h":\#(twoCharges)}"#, "Pyro ARMED", [PyroLadder.armedOn])
        XCTAssertFalse(labels.contains(PowerOnText.busyCaption), "\(labels)")
        await shows(#"{"st":"PRELAUNCH","fs":16,"ps":1,"h":\#(twoCharges)}"#, "Pyro FIRING", [PyroLadder.firing])
        await shows(#"{"st":"INFLIGHT","fs":1617,"ps":4,"h":\#(twoCharges)}"#, "Pyro ARMED", [PyroLadder.armedInFlight])
        XCTAssertEqual(marks(), ["FIRED", nil], "\(labels)")

        // A charge that got no pulse is said first, and on its tile.
        await shows(#"{"st":"LANDED","fs":1617,"ps":4,"h":\#(twoCharges)}"#, "Pyro LOCKED",
                    ["CH2 was not fired. Treat its charge as live.", PyroLadder.locked, "CH1 FIRED.", PyroLadder.firedMeans])
        XCTAssertEqual(marks(), ["FIRED", "Not Fired"], "\(labels)")

        // A simulation's pulses are dry: no tile says FIRED of them.
        await shows(#"{"st":"LANDED","fs":1873,"ps":20,"h":\#(twoCharges)}"#, "Pyro LOCKED",
                    [PyroLadder.lockedSim, PyroLadder.simFiresNothing])
        XCTAssertEqual(marks(), ["Sim", "Sim"], "\(labels)")
    }

    /// In flight the board keeps its power on: the button says why.
    func testPowerOffIsGreyedInFlight() async throws {
        provision("BOARD1", in: rocket("Atlas"))
        let root = await host()
        let board = connect("TR-R-Test")
        var sent = 0
        board.commandTap = { command, _ in if command == 8 { sent += 1 } }
        report(board)
        await settle()
        try await root.tap("Power Off")
        let asked = try await root.alert()

        // Launched while the question stood.
        board.receive(BoardPower.inFlight.rawValue)
        try await asked.press("Power Off")
        XCTAssertEqual(sent, 0)
        try await root.tap("Power Off", disabled: true)
        XCTAssertTrue(root.labels.contains("In flight. The board keeps its power on until it has landed."), "\(root.labels)")
        board.receive(BoardPower.inSimulatedFlight.rawValue)
        await settle()
        try await root.tap("Power Off", disabled: true)
        XCTAssertTrue(root.labels.contains("A simulated flight is running. Stop it first."), "\(root.labels)")
    }

    /// The link is gone by the time of the answer: nothing is sent, not even to
    /// the board that is on screen by then.
    func testPowerOffOfABoardThatDropped() async throws {
        provision("BOARD1", in: rocket("Atlas"))
        let root = await host()
        let board = connect("TR-R-Test")
        report(board)
        let other = connect("TR-R-Other")
        report(other, uid: "BOARD2", name: "Board B", id: 2)
        var sent = 0
        for one in [board, other] { one.commandTap = { command, _ in if command == 8 { sent += 1 } } }
        await settle()
        fleet.show(try XCTUnwrap(fleet.rocket(on: board)))
        await settle()
        try await root.tap("Power Off")
        let asked = try await root.alert()
        XCTAssertEqual(asked.title, "Power off Atlas?")
        fleet.linkDidDrop(try XCTUnwrap(board.peripheralID), name: "TR-R-Test") {}
        await settle()
        try await asked.press("Power Off")
        XCTAssertEqual(sent, 0)
    }

    /// The board stayed on, and the button is there for another try.
    func testPowerOffThatDidNotHappen() async throws {
        let root = await host()
        let board = connect("TR-R-Test")
        var now = Date()
        board.nowProvider = { now }
        board.commandTap = { _, _ in }
        report(board)
        await settle()
        try await root.tap("Power Off")
        try await root.alert().press("Power Off")
        for _ in 0..<4 {
            now += 1
            board.receive(BoardPower.on.rawValue)
        }
        await settle()
        XCTAssertTrue(root.labels.contains { $0.hasPrefix("The rocket did not power off. It is still on.") }, "\(root.labels)")
        try await root.tap("Power Off")
        try await root.alert().press("Cancel")
    }

    /// "+ Add" is under the rows whether or not a base station is connected.
    func testAddStaysAtTheTop() async throws {
        provision("BOARD1", in: rocket("Atlas"))
        fleet.knownDevices.markProvisioned("BASE1")
        let root = await host()
        report(connect("TR-R-Test"))
        await settle()
        func addIsUnderTheRow(_ what: String, line: UInt = #line) throws {
            let row = try root.element("Atlas").accessibilityFrame, add = try root.element("Add").accessibilityFrame
            XCTAssertTrue((0..<24).contains(add.minY - row.maxY), "\(what): \(row), \(add)", line: line)
        }
        XCTAssertTrue(root.labels.contains("No base station connected"), "\(root.labels)")
        try addIsUnderTheRow("a board alone")

        let station = connect("TR-B-Test")
        station.receive(report: "config_identity", ["uid": "BASE1", "un": "Field Base", "dt": "B"])
        await settle()
        XCTAssertFalse(root.labels.contains("No base station connected"))
        XCTAssertTrue(root.labels.isSuperset(of: ["Field Base", "Not Connected"]), "\(root.labels)")
        try addIsUnderTheRow("beside a base station")
    }

    /// Every icon is out, whole, and wide enough to tap, on every phone and at
    /// every text size. In the navigation bar iOS folded them into a "…" that
    /// opened nothing (user, 2026-12-28).
    func testTheBarsIconsAreAllOutOnEveryPhone() async throws {
        provision("BOARD1", in: rocket("Atlas"))
        fleet.knownDevices.markProvisioned("BASE1")
        let root = await host()
        let board = connect("TR-R-Test")
        report(board)
        await settle()
        func check(_ names: [String], line: UInt = #line) async throws {
            for (width, text): (CGFloat, UIContentSizeCategory) in [
                (375, .large), (440, .large), (440, .extraLarge), (402, .extraExtraExtraLarge),
                (375, .accessibilityExtraExtraExtraLarge),
            ] {
                let window = try XCTUnwrap(window)
                window.frame = CGRect(x: 0, y: 0, width: width, height: 2400)
                window.traitOverrides.preferredContentSizeCategory = text
                await settle(0.3)
                let frames = try names.map { try root.element($0).accessibilityFrame }
                for (i, frame) in frames.enumerated() {
                    XCTAssertTrue(frame.minX >= 15.5 && frame.maxX <= width - 15.5 && frame.width >= 40 && frame.height >= 44,
                                  "\(names[i]) at \(width) pt, \(text.rawValue): \(frame)", line: line)
                    if i > 0 { XCTAssertLessThanOrEqual(frames[i - 1].maxX, frame.minX + 0.5, names[i], line: line) }
                }
            }
        }
        // As this simulator's last test left it.
        let voice = root.buttons.contains("Voice on") ? "Voice on" : "Voice off"
        let screens = ["Files", "Map", DriftPredictionView.title, voice, "Settings"]
        try await check(["Disconnect", "Rockets"] + screens)

        let station = connect("TR-B-Test")
        station.receive(report: "config_identity", ["uid": "BASE1", "dt": "B"])
        await settle()
        try await check(["Disconnect", "Rockets"] + screens)
        fleet.linkDidDrop(try XCTUnwrap(board.peripheralID), name: "TR-R-Test") {}
        await settle()
        // Greyed: they are the dropped board's, until its page is left.
        XCTAssertTrue(fleet.pageIsFromLostLink)
        XCTAssertFalse(root.buttons.contains("Rockets"))
        try await check(["Disconnect"] + screens)
        fleet.forgetLostLinks()
        await settle()
        XCTAssertTrue(fleet.barDevice === station)
        XCTAssertFalse(root.buttons.contains("Rockets"))
        try await check(["Disconnect"] + screens)
    }

    func testTheBarsIconsShareTheWidth() {
        XCTAssertEqual(DashboardBar.slot(icons: 6, width: 440 - 32), 60)
        XCTAssertEqual(DashboardBar.slot(icons: 7, width: 440 - 32), 400 / 7)
        XCTAssertEqual(DashboardBar.slot(icons: 7, width: 375 - 32), 335 / 7)
        XCTAssertEqual(DashboardBar.slot(icons: 7, width: 0), 0)
    }

    /// The dashboard's own bar takes the place of the navigation bar there only:
    /// a page opened from it has its Back button.
    func testAPageOpenedFromTheBarHasItsBackButton() async throws {
        provision("BOARD1", in: rocket("Atlas"))
        let root = await host()
        func bar() -> UINavigationController? {
            func find(_ c: UIViewController) -> UINavigationController? {
                c as? UINavigationController ?? c.children.lazy.compactMap(find).first
            }
            return find(root)
        }
        XCTAssertEqual(bar()?.isNavigationBarHidden, false, "the front page")
        report(connect("TR-R-Test"))
        await settle()
        XCTAssertEqual(bar()?.isNavigationBarHidden, true)
        try await root.tap("Files")
        await settle(0.6)
        XCTAssertEqual(bar()?.viewControllers.count, 2)
        XCTAssertEqual(bar()?.isNavigationBarHidden, false)
        try await root.goBack()
        XCTAssertEqual(bar()?.isNavigationBarHidden, true)
    }

    /// Voltage, charge and current of the rocket and of the base station that is
    /// connected, whichever link the rocket is on (user, 2026-12-28, whose
    /// base station's current was nowhere beside a rocket on Bluetooth).
    func testTheBatteryCardHasTheRocketsCurrentAndTheBaseStations() async throws {
        provision("BOARD1", in: rocket("Atlas"))
        fleet.knownDevices.markProvisioned("BASE1")
        let root = await host()
        let board = connect("TR-R-Test")
        report(board)
        board.receive(#"{"st":"READY","fs":16,"soc":88,"vol":8.12,"cur":231}"#)
        await settle()
        let rocket = "Voltage 8.12 V, OK, charge 88%, current 231 mA"
        XCTAssertEqual(root.values["Rocket"], rocket)
        // The colour says it all: the word is for VoiceOver, and no limits stand there (owner, 2026-12-30).
        XCTAssertFalse(root.labels.contains { $0 == "OK" || $0.hasPrefix("Minimum to fly") }, "\(root.labels)")
        XCTAssertNil(root.values["Base Stn"], "none is connected")

        let station = connect("TR-B-Test")
        station.receive(report: "config_identity", ["uid": "BASE1", "un": "Field Base", "dt": "B"])
        station.receive(#"{"fs":128,"bsoc":96.4,"bvol":4.11}"#)
        await settle()
        XCTAssertEqual(root.values["Rocket"], rocket)
        XCTAssertEqual(root.values["Base Stn"], "Voltage 4.11 V, OK, charge 96%, current —",
                       "a board that does not measure it")
        station.receive(#"{"fs":128,"bsoc":96.4,"bvol":4.11,"bcur":412}"#)
        await settle()
        XCTAssertEqual(root.values["Base Stn"], "Voltage 4.11 V, OK, charge 96%, current 412 mA")

        // The Details page has the charge to a tenth.
        try await root.tap("Details")
        await settle(0.6)
        XCTAssertTrue(root.labels.contains("Link and firmware"))
        XCTAssertEqual(root.values["Rocket"], "Voltage 8.12 V, OK, charge 88.0%, current 231 mA")
        XCTAssertEqual(root.values["Base Stn"], "Voltage 4.11 V, OK, charge 96.4%, current 412 mA")
        try await root.goBack()

        // Its link drops, and with it the row.
        fleet.linkDidDrop(try XCTUnwrap(station.peripheralID), name: "TR-B-Test") {}
        await settle()
        XCTAssertEqual(root.values["Rocket"], rocket)
        XCTAssertNil(root.values["Base Stn"])
    }

    /// Before it hears a rocket, and once it does.
    func testTheBaseStationsCurrentIsThereWithoutARocket() async throws {
        fleet.knownDevices.markProvisioned("BASE1")
        let root = await host()
        let station = connect("TR-B-Test")
        station.receive(report: "config_identity", ["uid": "BASE1", "un": "Field Base", "dt": "B"])
        station.receive(#"{"fs":128,"soc":0,"vol":0,"cur":0,"bsoc":96.4,"bvol":4.11,"bcur":412}"#)
        await settle()
        let base = "Voltage 4.11 V, OK, charge 96%, current 412 mA"
        XCTAssertEqual(root.values["Base Stn"], base)
        XCTAssertNil(root.values["Rocket"])

        station.receive(#"{"rid":1,"run":"Atlas","st":"READY","soc":77,"vol":7.91,"cur":198,"bsoc":96.4,"bvol":4.11,"bcur":412}"#)
        await settle()
        XCTAssertEqual(root.values["Base Stn"], base)
        XCTAssertEqual(root.values["Rocket"], "Voltage 7.91 V, OK, charge 77%, current 198 mA")
    }

    /// A base station that runs out of battery takes the radio link with it, so
    /// its line and its row say so: from the second frame, and also from a frame
    /// about a rocket that is not followed (#2157, T11-S6).
    func testALowBaseStationBatteryIsSaidUnderItsLine() async throws {
        fleet.knownDevices.markProvisioned("BASE1")
        let root = await host()
        let station = connect("TR-B-Test")
        station.receive(report: "config_identity", ["uid": "BASE1", "un": "Field Base", "dt": "B"])
        station.receive(#"{"rid":1,"run":"Atlas","st":"READY","bsoc":18,"bvol":3.62,"bcur":-90}"#)
        await settle()
        func said() -> [String] { root.labels.filter { $0.contains("Base station battery") } }
        XCTAssertEqual(said(), [], "one reading is not enough")
        station.receive(#"{"rid":2,"run":"Dart","st":"READY","bsoc":18,"bvol":3.62,"bcur":-90}"#)
        await settle()
        XCTAssertEqual(said(), ["Base station battery low, 18%. Charge it or plug in USB power."])
        XCTAssertEqual(root.values["Base Stn"], "Voltage 3.62 V, Low, charge 18%, current -90 mA")
        // It is on USB power now.
        station.receive(#"{"rid":1,"run":"Atlas","st":"READY","bsoc":18,"bvol":3.70,"bcur":400}"#)
        await settle()
        XCTAssertEqual(said(), [])
    }

    /// The clock from launch is beside "Flight", and a position that the newest
    /// packet does not have any more says how old it is (#2157 `T07-S8`, `T06-S8`).
    func testInFlightTheCardsHaveTheClockAndTheAgeOfTheFix() async throws {
        let root = await host()
        window?.frame.size.height = 1600
        let station = connect("TR-B-Test")
        var now = Date()
        station.nowProvider = { now }
        station.receive(report: "config_identity", ["uid": "BASE1", "un": "Field Base", "dt": "B"])
        station.receive(#"{"rid":1,"run":"Atlas","st":"PRELAUNCH","fs":16}"#)
        await settle()
        XCTAssertFalse(root.labels.contains { $0.hasPrefix("T+") }, "\(root.labels)")
        now += 1
        station.receive(#"{"rid":1,"run":"Atlas","st":"INFLIGHT","fs":17,"palt":120,"arate":80,"lat":39.0,"lon":-76.1,"nsat":9}"#)
        await settle()
        func said(_ prefix: String) -> Bool { root.labels.contains { $0.hasPrefix(prefix) } }
        XCTAssertTrue(said("T+"), "\(root.labels)")
        XCTAssertFalse(said("Last Fix"), "the packet has one: \(root.labels)")
        XCTAssertTrue(said("39.000000, -76.100000"), "\(root.labels)")

        station.receive(#"{"rid":1,"run":"Atlas","st":"INFLIGHT","fs":17,"palt":200,"arate":80}"#)
        await settle()
        XCTAssertTrue(said("Last Fix"), "\(root.labels)")
        XCTAssertTrue(said("39.000000, -76.100000"), "it stands: \(root.labels)")
    }

    // MARK: - Setup

    private func rocket(_ name: String) -> UUID { store.addRocket(name: name).id }

    /// A flight computer that this phone has set up.
    private func provision(_ unitID: String, in rocket: UUID) {
        fleet.knownDevices.markProvisioned(unitID)
        store.moveBoard(unitID, to: rocket)
    }

    /// A link that came up, through the fleet. Its clock runs an hour ahead of the
    /// dashboard's: what the board sent counts as old after 3 s, and GitHub's Mac
    /// can stall for longer than that between the frame and the check. A test
    /// that wants old data says so in the frame ("age").
    private func connect(_ name: String) -> BLEDevice {
        let link = UUID()
        let device = FirmwareUpdateLiveDeviceTests.LinkedDevice(link, name: name)
        device.nowProvider = { Date().addingTimeInterval(3600) }
        fleet.linkDidConnect(device, link: link, name: name)
        return device
    }

    /// The board runs and reports the settings of a factory-new one.
    private func report(_ board: BLEDevice, uid: String = "BOARD1", name: String = "Board A", id: UInt8 = 1) {
        board.receive(BoardPower.on.rawValue)
        board.receive(report: "config")
        board.receive(report: "config_pyro")
        board.receive(report: "config_identity", ["uid": uid, "un": name, "rid": id])
    }

    /// Waits until the sheet over `root` is up and says `text`.
    private func waitForSheet(_ text: String, on root: UIViewController, line: UInt = #line) async {
        for _ in 0..<200 {
            if let sheet = root.presentedViewController, !sheet.isBeingPresented, sheet.labels.contains(text) { return }
            await settle(0.05)
        }
        XCTFail("\(root.presentedViewController?.labels ?? [])", line: line)
    }

    private func host() async -> UIViewController {
        let scene = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first
        let w = scene.map { UIWindow(windowScene: $0) } ?? UIWindow()
        w.frame = CGRect(x: 0, y: 0, width: 390, height: 2400)
        let controller = UIHostingController(rootView: DashboardView(fleet: self.fleet)
            .environmentObject(store)
            .environmentObject(syncer)
            .environmentObject(preflight)
            .defaultAppStorage(defaults))
        w.rootViewController = controller
        w.makeKeyAndVisible()
        window = w
        await settle(0.5)
        return controller
    }
}
