//
//  PadWarningScreenTests.swift
//  TinkerRocketAppTests
//
//  What the dashboard and the checklist say of a pad warning, of a board whose
//  two computers run different firmware, and of a simulated flight (#2157
//  T01-S4, GAP-U6, T07-S2). The rules and the words are both apps'
//  (PadWarningCasesTests); these are the screens that show them. Hosted, and
//  async for the teardown (iOS 26.2, see SettingsNavigationTests).
//  Android twin: PadWarningsScreenTest.kt.
//

import SwiftUI
import XCTest
@testable import TinkerRocketApp

@MainActor
final class PadWarningScreenTests: XCTestCase {

    private var directory: URL!
    private var suiteName: String!
    private var defaults: UserDefaults!
    private var window: UIWindow?
    private var automationWas: Int32?
    private var store: RocketProfileStore!
    private var preflight: PreflightStore!
    private var syncer: ActiveRocketSyncer!
    private var fleet: BLEFleet!

    /// Every sensor good, a pack, a fix, and no pyro channel enabled.
    private static let good = #""vol":8.1,"nsat":12,"h":\#(0x100555)"#
    private static let oneCommit = ("eb631a18-v10+20261209-1141", "eb631a18-fc+20261209-1140")
    private static let twoCommits = ("eb631a18-v10+20261209-1141", "0d60c322-fc+20261201-0900")

    override func setUp() async throws {
        automationWas = try XCTUnwrap(AccessibilityAutomation.get(), "no accessibility automation setting")
        AccessibilityAutomation.set(1)
        directory = FileManager.default.temporaryDirectory
            .appendingPathComponent("PadWarningScreenTests-\(UUID().uuidString)", isDirectory: true)
        suiteName = "PadWarningScreenTests-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suiteName)
        preflight = PreflightStore(directory: directory.appendingPathComponent("preflight"))
        syncer = ActiveRocketSyncer()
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

    // MARK: - A simulated flight

    /// The banner before every card, the tag in the rocket's row, and after
    /// the landing that Stop is what makes the rocket ready again.
    func testASimulatedFlightIsSaidInTheBannerAndInTheRow() async throws {
        provision("BOARD1", in: store.addRocket(name: "Atlas").id)
        let root = await host()
        let board = connect("TR-R-Test")
        var sent: [UInt8] = []
        board.commandTap = { command, _ in sent.append(command) }
        report(board)
        func row() -> String { root.labels.first { $0.hasPrefix("Atlas") } ?? "" }

        try await says(board, #"{"st":"PRELAUNCH","fs":16,\#(Self.good)}"#, on: root) { row().contains("Ready to fly") }
        XCTAssertFalse(root.labels.contains("SIM MODE"), "\(root.labels)")
        XCTAssertFalse(row().contains(SimBanner.tagSpoken), row())

        try await says(board, #"{"st":"PRELAUNCH","fs":272,\#(Self.good)}"#, on: root) { root.labels.contains("SIM MODE") }
        XCTAssertTrue(root.labels.contains("Simulated flight. The rocket is not moving."), "\(root.labels)")
        XCTAssertTrue(root.buttons.contains(SimBanner.stopSpoken), "\(root.buttons)")
        XCTAssertTrue(row().contains(SimBanner.tagSpoken), row())
        // Before every card.
        let banner = try root.element("SIM MODE").accessibilityFrame
        let card = try root.element("Readiness").accessibilityFrame
        XCTAssertLessThanOrEqual(banner.maxY, card.minY)

        try await says(board, #"{"st":"INFLIGHT","fs":337,\#(Self.good)}"#, on: root) { row().contains("Boost") }
        XCTAssertTrue(root.labels.contains("SIM MODE"), "\(root.labels)")
        XCTAssertTrue(row().contains(SimBanner.tagSpoken), row())

        try await says(board, #"{"st":"LANDED","fs":1873,\#(Self.good)}"#, on: root) { root.labels.contains("SIM FINISHED") }
        XCTAssertTrue(root.labels.contains("The simulated flight has landed. Press Stop before you fly."), "\(root.labels)")
        XCTAssertFalse(root.labels.contains("SIM MODE"), "\(root.labels)")

        try await root.tap(SimBanner.stopSpoken)
        XCTAssertEqual(sent.filter { $0 == 7 }.count, 1, "\(sent)")
        try await says(board, #"{"st":"READY","fs":16,\#(Self.good)}"#, on: root) { !root.labels.contains("SIM FINISHED") }
        XCTAssertFalse(root.labels.contains("SIM MODE"), "\(root.labels)")
    }

    // MARK: - An order through a base station

    /// The radio brings no answer, so the buttons say what the rocket reports
    /// afterwards (#2157 T11-S5).
    func testOverTheRadioTheLogButtonAndTheSimBannerSayWhetherTheRocketTookIt() async throws {
        let station = connect("TR-B-Test")
        station.commandTap = { _, _ in }
        func hears(_ fs: Int) -> String { #"{"rid":1,"run":"Board A","st":"READY","fs":\#(fs),\#(Self.good)}"# }
        station.receive(hears(0))
        let root = await host()
        let sent = "Sent. Waiting for the rocket."
        try await says(station, hears(0), on: root) { root.buttons.contains("Start Rocket Log") }
        XCTAssertFalse(root.labels.contains(sent), "\(root.labels)")
        try await root.tap("Start Rocket Log")
        try await says(station, hears(0), on: root) { root.labels.contains(sent) }
        try await says(station, hears(64), on: root) { root.buttons.contains("Stop Rocket Log") }
        XCTAssertFalse(root.labels.contains(sent), "done: \(root.labels)")

        station.markSimLaunched()
        station.noteRelayOrder(.simulation, on: true)
        try await says(station, hears(64), on: root) { root.labels.contains(RelayOrder.simSent) }
        XCTAssertTrue(root.labels.contains(sent), "\(root.labels)")
        try await says(station, hears(320), on: root) { root.labels.contains("SIM MODE") }
        XCTAssertFalse(root.labels.contains(RelayOrder.simSent) || root.labels.contains(sent), "\(root.labels)")
    }

    /// Nothing is blocked: the phone says that it does not know the board
    /// (#2157 T10-S1).
    func testATestOverTheRadioNamesABoardThatIsNotInMyDevices() async throws {
        let station = connect("TR-B-Test")
        station.commandTap = { _, _ in }
        func hears(_ uid: String) -> String { #"{"rid":7,"run":"Loaner","rui":"\#(uid)","st":"READY","fs":0}"# }
        station.receive(hears(""))
        let target = PyroTestTarget(channel: 1, rocket: "Loaner", boardID: 7, setting: PyroTestText.unknown)
        let root = UIHostingController(rootView: PyroTestView(device: station, target: target))
        let scene = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first
        let w = UIWindow(windowScene: try XCTUnwrap(scene))
        w.rootViewController = root
        w.makeKeyAndVisible()
        window = w
        try await says(station, hears(""), on: root) { root.labels.contains("Loaner, CH1") }
        XCTAssertFalse(root.labels.contains(PyroTestText.unknownBoard), "its ID is not known yet: \(root.labels)")
        try await says(station, hears("BOARD9"), on: root) { root.labels.contains(PyroTestText.unknownBoard) }
        XCTAssertTrue(root.buttons.contains("FIRE"), "\(root.buttons)")
        fleet.knownDevices.markProvisioned("BOARD9")
        try await says(station, hears("BOARD9"), on: root) { !root.labels.contains(PyroTestText.unknownBoard) }
    }

    // MARK: - A flight taken up again after a restart

    /// The card before every other, the question after its button, and the
    /// line that is left once the flight has ended.
    func testARestoredFlightHasItsCardAndAsksBeforeItEnds() async throws {
        provision("BOARD1", in: store.addRocket(name: "Atlas").id)
        let root = await host()
        let board = connect("TR-R-Test")
        var sent: [UInt8] = []
        board.commandTap = { command, _ in sent.append(command) }
        report(board)

        try await says(board, #"{"st":"INFLIGHT","fs":81,\#(Self.good)}"#, on: root) {
            root.labels.contains { $0.hasPrefix("Atlas") && $0.contains("Boost") }
        }
        XCTAssertFalse(root.buttons.contains(RestoredFlight.button), "a real flight: \(root.buttons)")

        try await says(board, #"{"st":"INFLIGHT","fs":24657,\#(Self.good)}"#, on: root) {
            root.buttons.contains(RestoredFlight.button)
        }
        XCTAssertTrue(root.labels.contains { $0.contains(RestoredFlight.why) }, "\(root.labels)")
        try await root.tap(RestoredFlight.button)
        XCTAssertFalse(sent.contains(RestoredFlight.command), "only asked so far")

        try await says(board, #"{"st":"LANDED","fs":9873,\#(Self.good)}"#, on: root) {
            !root.buttons.contains(RestoredFlight.button)
        }
        XCTAssertTrue(root.labels.contains { $0.contains(RestoredFlight.why + " " + RestoredFlight.fix) }, "\(root.labels)")
    }

    // MARK: - A board whose two computers run different firmware

    /// On the pad it is a reason of the verdict; with the flight computer off,
    /// a line of the Attention list.
    func testTwoComputersOnDifferentFirmwareAreNotReady() async throws {
        provision("BOARD1", in: store.addRocket(name: "Atlas").id)
        let root = await host()
        let board = connect("TR-R-Test")
        board.commandTap = { _, _ in }
        report(board)
        (board.firmwareVersion, board.fcFirmwareVersion) = Self.oneCommit
        func row() -> String { root.labels.first { $0.hasPrefix("Atlas") } ?? "" }
        func count(_ text: String) -> Int { root.labels.filter { $0.contains(text) }.count }
        let pad = #"{"st":"PRELAUNCH","fs":16,\#(Self.good)}"#

        try await says(board, pad, on: root) { row().contains("Ready to fly") }
        (board.firmwareVersion, board.fcFirmwareVersion) = Self.twoCommits
        try await says(board, pad, on: root) { row().contains("Not ready — \(BoardFirmware.differs.short)") }
        // Not said twice: it is under the row.
        XCTAssertEqual(count(BoardFirmware.differs.text), 0, "\(root.labels)")

        try await says(board, #"{"st":"READY","fs":0}"#, on: root) { count(BoardFirmware.differs.text) == 1 }
        XCTAssertTrue(row().contains("Flight computer off"), row())

        // An update that this phone left unfinished comes first, whatever the board says it runs.
        RocketUpdateStore.shared.setRunning("BOARD1", true)
        try await says(board, #"{"st":"READY","fs":0}"#, on: root) { count(BoardFirmware.unfinished.text) == 1 }
        XCTAssertEqual(count(BoardFirmware.differs.text), 0, "\(root.labels)")
        try await says(board, pad, on: root) { row().contains("Not ready — \(BoardFirmware.unfinished.short)") }
        RocketUpdateStore.shared.setRunning("BOARD1", false)

        (board.firmwareVersion, board.fcFirmwareVersion) = Self.oneCommit
        try await says(board, pad, on: root) { row().contains("Ready to fly") }
        XCTAssertEqual(count(BoardFirmware.differs.text), 0, "\(root.labels)")
    }

    /// "Board settings confirmed" stays open, though every setting is on the
    /// board (GAP-U6).
    func testTwoComputersOnDifferentFirmwareKeepTheSettingsStepOpen() async throws {
        let atlas = store.addRocket(name: "Atlas").id
        provision("BOARD1", in: atlas)
        _ = await host()
        let board = connect("TR-R-Test")
        board.commandTap = { _, _ in }
        report(board)
        (board.firmwareVersion, board.fcFirmwareVersion) = Self.oneCommit
        for _ in 0..<40 where syncer.state(of: board, in: atlas) != .synced { await settle(0.05) }
        XCTAssertEqual(syncer.state(of: board, in: atlas), .synced)

        func step() throws -> PreflightAutoStatus? {
            let link = BoardLink(board)
            let flown = try XCTUnwrap(store.flownRocket(by: link, in: fleet))
            let ctx = PreflightAutoContext.live(link: link, flown: flown, fleet: fleet, syncer: syncer,
                                                owedSettings: nil)
            return PreflightChecklist.autoStatus(.settingsSynced, in: ctx)
        }
        XCTAssertEqual(try step(), .satisfied)
        (board.firmwareVersion, board.fcFirmwareVersion) = Self.twoCommits
        XCTAssertEqual(try step(), .pending(BoardFirmware.differs.text))
        (board.firmwareVersion, board.fcFirmwareVersion) = Self.oneCommit
        RocketUpdateStore.shared.setRunning("BOARD1", true)
        XCTAssertEqual(try step(), .pending(BoardFirmware.unfinished.text))
        RocketUpdateStore.shared.setRunning("BOARD1", false)
        XCTAssertEqual(try step(), .satisfied)
    }

    // MARK: - The Attention list

    /// Each line says what to do, and a line that Settings mends opens it.
    func testTheLinesOfTheListSayWhatToDo() async throws {
        provision("BOARD1", in: store.addRocket(name: "Atlas").id)
        let root = await host()
        let board = connect("TR-R-Test")
        board.commandTap = { _, _ in }
        report(board)
        board.receive(report: "config", ["ltxd": true])
        let radioOff = LoraDot.switchedOff.detail.why + " " + LoraDot.switchedOff.detail.fix
        let frame = #"{"st":"PRELAUNCH","fs":16,"hu":3,"scap":0.42,"mst":2,\#(Self.good)}"#
        try await says(board, frame, on: root) { root.labels.contains(radioOff) }
        for line in ["Hold-up capacitor not detected. " + PadNotes.holdupFix,
                     "Radio daughterboard not answering — no LoRa. " + PadNotes.radioBoardFix] {
            XCTAssertTrue(root.labels.contains(line), "\(line): \(root.labels)")
        }
        // Orange under a green verdict: none of them is a reason of it.
        XCTAssertTrue(root.labels.contains { $0.hasPrefix("Atlas") && $0.contains("Ready to fly") }, "\(root.labels)")
        XCTAssertTrue(root.buttons.contains(radioOff), "it opens Settings: \(root.buttons)")
        XCTAssertFalse(root.buttons.contains { $0.hasPrefix("Hold-up capacitor") }, "nothing in Settings mends it")
    }

    /// `T10-S6`: a new rocket has no LoRa region, and its radio is off until it
    /// gets one. The list says so and opens Settings; with a region it is gone.
    func testARocketWithNoRegionSaysThatItsRadioIsOff() async throws {
        provision("BOARD1", in: store.addRocket(name: "Atlas").id)
        let root = await host()
        let board = connect("TR-R-Test")
        board.commandTap = { _, _ in }
        report(board)
        let line = LoraDot.noRegion.detail.why + " " + LoraDot.noRegion.detail.fix
        let frame = #"{"st":"PRELAUNCH","fs":16,\#(Self.good)}"#
        board.receive(report: "config_region", ["lrg": 0])
        try await says(board, frame, on: root) { root.labels.contains(line) }
        XCTAssertTrue(root.buttons.contains(line), "it opens Settings: \(root.buttons)")
        board.receive(report: "config_region", ["lrg": 1])
        try await says(board, frame, on: root) { !root.labels.contains(line) }
    }

    // MARK: - Setup

    /// The frame, again until the screen shows what it brings: old data has
    /// no verdict, and the machine can stall between a frame and its check.
    private func says(_ board: BLEDevice, _ frame: String, on root: UIViewController,
                      until shown: () -> Bool, line: UInt = #line) async throws {
        for _ in 0..<60 {
            board.receive(frame)
            await settle(0.05)
            if shown() { return }
        }
        XCTFail("\(frame): \(root.labels)", line: line)
    }

    /// A flight computer that this phone has set up.
    private func provision(_ unitID: String, in rocket: UUID) {
        fleet.knownDevices.markProvisioned(unitID)
        store.moveBoard(unitID, to: rocket)
    }

    /// A link that came up, through the fleet. Its clock runs an hour ahead of
    /// the dashboard's, so that what it sent does not go old while the machine
    /// stalls (DashboardTests).
    private func connect(_ name: String) -> BLEDevice {
        let link = UUID()
        let device = FirmwareUpdateLiveDeviceTests.LinkedDevice(link, name: name)
        device.nowProvider = { Date().addingTimeInterval(3600) }
        fleet.linkDidConnect(device, link: link, name: name)
        return device
    }

    /// The board runs and reports the settings of a factory-new one.
    private func report(_ board: BLEDevice) {
        board.receive(BoardPower.on.rawValue)
        board.receive(report: "config")
        board.receive(report: "config_pyro")
        board.receive(report: "config_identity", ["uid": "BOARD1", "un": "Board A", "rid": UInt8(1)])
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
