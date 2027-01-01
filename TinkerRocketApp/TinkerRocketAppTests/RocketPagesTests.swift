//
//  RocketPagesTests.swift
//  TinkerRocketAppTests
//
//  Rockets, a rocket's page and its settings (docs/plans/rockets-and-devices.md):
//  what is changed there is the rocket's, whatever is connected, and goes to the
//  boards in it. None of them puts a board in a rocket. Hosted, and async for
//  the teardown (iOS 26.2, see SettingsNavigationTests).
//

import SwiftUI
import XCTest
@testable import TinkerRocketApp

@MainActor
final class RocketPagesTests: XCTestCase {

    private var directory: URL!
    private var suiteName: String!
    private var defaults: UserDefaults!
    private var window: UIWindow?
    private var automationWas: Int32?
    private var rockets: RocketProfileStore!
    private var preflight: PreflightStore!
    private var known: KnownDeviceStore!
    private var fleet: BLEFleet!
    private var syncer: ActiveRocketSyncer!
    private var atlas: UUID!
    private var borealis: UUID!
    /// The Beetle in Atlas, and the Mantis in Borealis.
    private let bench = "a1b2c3d4", backup = "5e6f7a8b"

    override func setUp() async throws {
        automationWas = try XCTUnwrap(AccessibilityAutomation.get(), "no accessibility automation setting")
        AccessibilityAutomation.set(1)
        directory = FileManager.default.temporaryDirectory
            .appendingPathComponent("RocketPagesTests-\(UUID().uuidString)", isDirectory: true)
        suiteName = "RocketPagesTests-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suiteName)
        rockets = RocketProfileStore(directory: directory.appendingPathComponent("rockets"), defaults: defaults)
        preflight = PreflightStore(directory: directory.appendingPathComponent("preflight"))
        known = KnownDeviceStore(defaults: defaults)
        fleet = BLEFleet(knownDevices: known)
        syncer = ActiveRocketSyncer()
        fleet.onDirectRocketChange = { [syncer, rockets] device in
            if let device { syncer!.attach(device: device, store: rockets!) } else { syncer!.detach() }
        }
        atlas = rockets.addRocket(name: "Atlas").id
        borealis = rockets.addRocket(name: "Borealis").id
        board(bench, "Bench 2", "M2", in: atlas)
        board(backup, "Backup", "V10", in: borealis)
    }

    override func tearDown() async throws {
        syncer.detach()
        window?.rootViewController?.presentedViewController?.dismiss(animated: false)
        window?.isHidden = true
        window = nil
        if let was = automationWas { AccessibilityAutomation.set(was) }
        automationWas = nil
        try? FileManager.default.removeItem(at: directory)
        defaults.removePersistentDomain(forName: suiteName)
    }

    // MARK: - The list

    func testARowSaysWhichBoardsFlyInTheRocket() async throws {
        rockets.moveBoard(backup, to: atlas)
        let root = await host(RocketProfileView(device: nil))
        XCTAssertTrue(root.labels.isSuperset(of: [
            "Atlas, Backup, Bench 2", "Borealis, No boards", "Add Rocket",
            "Each rocket keeps its settings, recovery numbers and checklists.",
        ]), "\(root.labels)")

        // As Edit Rockets shows it.
        connect(bench, "Bench 2")
        await settle()
        XCTAssertTrue(root.labels.isSuperset(of: [
            "Atlas, Backup, Bench 2, The connected board flies in this rocket", "Borealis, No boards",
        ]), "\(root.labels)")
    }

    func testARocketIsAdded() async throws {
        let root = await host(RocketProfileView(device: nil))
        try await root.tap("Add Rocket")
        let prompt = try await root.alert()
        XCTAssertEqual(prompt.title, "New Rocket")
        XCTAssertEqual(prompt.message, "Name this airframe (e.g. \u{201C}Big Bertha\u{201D}).")
        try name("Comet", in: prompt)
        try await prompt.press("Add")
        let comet = try XCTUnwrap(rockets.rockets.first { $0.name == "Comet" })
        XCTAssertEqual(rockets.owned(by: comet.id), [])
        XCTAssertEqual(rockets.rockets.count, 3)
        XCTAssertTrue(root.labels.contains("Comet, No boards"), "\(root.labels)")
    }

    func testARocketIsRenamed() async throws {
        let root = await host(RocketProfileView(device: nil))
        try await root.pick("Rename", inTheMenuOf: "Atlas")
        let prompt = try await root.alert()
        XCTAssertEqual(prompt.title, "Rename Rocket")
        XCTAssertEqual(prompt.textFields?.first?.text, "Atlas")
        try name("Atlas II", in: prompt)
        try await prompt.press("Save")
        XCTAssertEqual(rockets.rockets.map(\.name), ["Atlas II", "Borealis"])
        XCTAssertEqual(rockets.rocketOfBoard(bench), atlas)
        XCTAssertTrue(root.labels.contains("Atlas II, Bench 2"), "\(root.labels)")
    }

    func testARocketIsDuplicatedWithoutItsBoards() async throws {
        rockets.edit(atlas) { $0.imuRateHz = 960 }
        let root = await host(RocketProfileView(device: nil))
        try await root.pick("Duplicate", inTheMenuOf: "Atlas")
        let copy = try XCTUnwrap(rockets.rockets.first { $0.name == "Atlas copy" })
        XCTAssertEqual(rockets.settings(of: copy.id)?.imuRateHz, 960)
        XCTAssertTrue(root.labels.isSuperset(of: ["Atlas, Bench 2", "Atlas copy, No boards"]), "\(root.labels)")
    }

    /// Its checklist goes along, with the order it has and none of its ticks:
    /// the copy's run is its own.
    func testADuplicatedRocketHasTheSameChecklist() async throws {
        let steps = ["Wadding", "Igniter", "Rail buttons"].map { preflight.addMasterItem(PreflightItem(title: $0)) }
        preflight.migrateToStepMenu(rocketIds: [])
        for step in [steps[2], steps[0]] { preflight.assign(step.id, to: atlas) }
        preflight.setChecked(steps[0].id, checked: true, for: atlas)
        let root = await host(RocketProfileView(device: nil))
        try await root.pick("Duplicate", inTheMenuOf: "Atlas")
        let copy = try XCTUnwrap(rockets.rockets.first { $0.name == "Atlas copy" }).id
        XCTAssertEqual(preflight.effectiveItems(for: copy).map(\.title), ["Rail buttons", "Wadding"])
        XCTAssertFalse(preflight.hasRunState(for: copy))
        XCTAssertTrue(preflight.isChecked(steps[0].id, for: atlas))
        preflight.unassign(steps[0].id, from: copy)
        XCTAssertEqual(preflight.effectiveItems(for: atlas).map(\.title), ["Rail buttons", "Wadding"])

        // One with no steps makes one with none.
        try await root.pick("Duplicate", inTheMenuOf: "Borealis")
        let empty = try XCTUnwrap(rockets.rockets.first { $0.name == "Borealis copy" }).id
        XCTAssertEqual(preflight.effectiveItems(for: empty), [])
    }

    /// It takes its checklists along, and leaves its boards as they are.
    func testDeletingARocketAsksFirst() async throws {
        let step = preflight.addMasterItem(.auto(.settingsSynced))
        for rocket in [atlas!, borealis!] { preflight.assign(step.id, to: rocket) }
        rockets.edit(atlas) { $0.imuRateHz = 960 }
        let root = await host(RocketProfileView(device: nil))
        for answer in ["Cancel", "Delete"] {
            XCTAssertNotNil(rockets.rocket(atlas))
            try await root.pick("Delete", inTheMenuOf: "Atlas")
            let question = try await root.alert()
            XCTAssertEqual(question.title, "Delete \u{201C}Atlas\u{201D}?")
            XCTAssertEqual(question.message, "Deletes its settings and its checklists. Its boards become unassigned; "
                           + "nothing on them changes. This can't be undone.")
            XCTAssertEqual(rockets.rocketOfBoard(bench), atlas)
            try await question.press(answer)
        }
        XCTAssertEqual(rockets.rockets.map(\.id), [borealis])
        XCTAssertNil(rockets.rocketOfBoard(bench))
        XCTAssertEqual(rockets.owed(to: bench), [])
        XCTAssertNotNil(known.device(for: bench))
        XCTAssertNil(preflight.config(for: atlas))
        XCTAssertNotNil(preflight.config(for: borealis))
        XCTAssertEqual(rockets.rocketOfBoard(backup), borealis)
    }

    func testDeletingARocketByASwipeAsksFirst() async throws {
        let root = await host(RocketProfileView(device: nil))
        try await root.pick("Delete", bySwiping: "Atlas")
        let question = try await root.alert()
        XCTAssertEqual(question.title, "Delete \u{201C}Atlas\u{201D}?")
        XCTAssertNotNil(rockets.rocket(atlas))
    }

    // MARK: - A rocket's page

    /// What is typed there is the opened rocket's, and not the active one's. Its
    /// name is saved with Return, or when the page is left.
    func testWhatIsTypedOnARocketsPageIsThatRockets() async throws {
        connect(backup, "Backup", "V10")
        await settle()
        XCTAssertEqual(rockets.activeRocket?.id, borealis)
        rockets.updateRocket(atlas) { $0.notes = "38 mm"; $0.apogeeAglFt = 1234 }
        let other = rockets.rocket(borealis)
        let root = await host(NavigationLink("Open") { RocketDetailView(rocketId: self.atlas) })
        try await root.tap("Open")
        await settle()

        try await root.type("54 mm", over: "38 mm", leave: false)
        XCTAssertEqual(rockets.rocket(atlas)?.notes, "54 mm")
        try await root.type("1500", over: RecoveryNumberField.format(1234))
        XCTAssertEqual(rockets.rocket(atlas)?.apogeeAglFt, 1500)
        try await root.type("Atlas II", over: "Atlas", leave: false)
        try await root.submit()
        XCTAssertEqual(rockets.rocket(atlas)?.name, "Atlas II")
        for typed in ["Borealis", "  "] {
            try await root.type(typed, over: try XCTUnwrap(rockets.rocket(atlas)?.name), leave: false)
            try await root.submit()
            XCTAssertTrue(root.fields.contains("Borealis 2"), "the field says what it got: \(root.fields)")
            XCTAssertEqual(rockets.rocket(atlas)?.name, "Borealis 2")
        }
        try await root.type("Atlas II", over: "Borealis 2", leave: false)
        try await root.submit()
        try await root.type("Atlas III", over: "Atlas II", leave: false)
        XCTAssertEqual(rockets.rocket(atlas)?.name, "Atlas II")
        try await root.goBack()
        XCTAssertEqual(rockets.rocket(atlas)?.name, "Atlas III")
        XCTAssertEqual(rockets.rocket(borealis), other)
    }

    /// Which boards fly in it and what they wait for: a Beetle, for nothing that
    /// only a Mantis has. The rows open nothing, and no board is put in it,
    /// moved or taken out here.
    func testARocketsPageShowsItsBoardsAndAssignsNone() async throws {
        rockets.edit(atlas, own: [.camera]) { $0.imuRateHz = 960 }
        rockets.moveBoard(backup, to: atlas)
        let root = await host(RocketDetailView(rocketId: atlas))
        XCTAssertTrue(root.labels.isSuperset(of: [
            "Bench 2, Beetle, Waiting to send: IMU rate.", "Backup, Mantis, Waiting to send: Camera, IMU rate.",
            BoardText.settingsCaption(owned: [.camera, .imuRate], families: [.beetle, .mantis]),
            "A board's rocket is picked on its page in My Devices, or from the dashboard while it is connected.",
        ]), "\(root.labels)")
        XCTAssertEqual(root.buttons.sorted(), ["Airframe", RecoveryFields.drogueLabel,
                                               "Preflight Checklist, Backup, 0 steps",
                                               "Preflight Checklist, Bench 2, 0 steps", "Rocket Settings"])

        connect(bench, "Bench 2")
        await settle()
        XCTAssertTrue(root.labels.contains { $0.hasPrefix("Bench 2, Connected, Beetle") }, "\(root.labels)")
        rockets.delivered(Set(ConfigGroup.allCases), to: backup)
        await settle()
        XCTAssertTrue(root.labels.contains("Backup, Mantis"), "\(root.labels)")
    }

    /// One board is synced at a time: another that is connected says why it does
    /// not get what it waits for, and how it would.
    func testAConnectedBoardThatIsNotSyncedSaysWhyItWaits() async throws {
        rockets.moveBoard(backup, to: atlas)
        let first = connect(bench, "Bench 2"), second = connect(backup, "Backup", "V10")
        for board in [first, second] { board.receive(BoardPower.off.rawValue) }
        await settle()
        for unit in [bench, backup] { rockets.delivered(Set(ConfigGroup.allCases), to: unit) }
        let root = await host(RocketDetailView(rocketId: atlas))
        XCTAssertTrue(syncer.isAttached(first))
        XCTAssertTrue(root.labels.isSuperset(of: ["Bench 2, Connected, Beetle", "Backup, Connected, Mantis"]),
                      "\(root.labels)")

        rockets.edit(atlas) { $0.imuRateHz = 960 }
        await settle()
        let waits = "Waiting to send: IMU rate."
        func why(_ synced: String) -> String {
            "Not synced while \(synced) is. Tap this board's rocket on the dashboard to sync it."
        }
        XCTAssertTrue(root.labels.isSuperset(of: [
            "Bench 2, Connected, Beetle, \(waits)", "Backup, Connected, Mantis, \(waits), \(why("Bench 2"))",
        ]), "\(root.labels)")
        fleet.makeActive(second)
        await settle()
        XCTAssertTrue(root.labels.isSuperset(of: [
            "Bench 2, Connected, Beetle, \(waits), \(why("Backup"))", "Backup, Connected, Mantis, \(waits)",
        ]), "\(root.labels)")
        known.setName("Second", for: backup, pusher: nil)
        await settle()
        XCTAssertTrue(root.labels.contains("Bench 2, Connected, Beetle, \(waits), \(why("Second"))"), "\(root.labels)")
    }

    func testTheRocketSettingsCaptionGoesByTheRocketsBoards() async throws {
        let comet = rockets.addRocket(name: "Comet").id
        var root = await host(RocketDetailView(rocketId: comet))
        XCTAssertTrue(root.labels.isSuperset(of: [
            "No boards fly in this rocket yet.",
            "Not set yet. They are read from the next board that connects in this rocket.",
        ]), "\(root.labels)")

        // What only a Mantis has is not missing for a Beetle.
        rockets.edit(atlas, own: ConfigGroup.applying(to: .beetle)) { _ in }
        root = await host(RocketDetailView(rocketId: atlas))
        XCTAssertTrue(root.labels.contains("What a board in this rocket is sent."), "\(root.labels)")
        rockets.moveBoard(backup, to: atlas)
        await settle()
        XCTAssertTrue(root.labels.contains(BoardText.settingsCaption(owned: ConfigGroup.applying(to: .beetle),
                                                                     families: [.beetle, .mantis])), "\(root.labels)")
        XCTAssertFalse(root.labels.contains("What a board in this rocket is sent."), "\(root.labels)")
    }

    /// To read back before a flight: each channel in the words of its tile. They
    /// are changed in the settings (#2157).
    func testARocketsPageListsItsPyroChannels() async throws {
        let root = await host(RocketDetailView(rocketId: atlas))
        XCTAssertTrue(root.labels.contains(BoardText.pyroNotSet), "\(root.labels)")
        XCTAssertFalse(root.labels.contains { $0.hasPrefix("CH1") }, "\(root.labels)")
        rockets.edit(atlas) {
            $0.pyro1Enabled = true
            $0.pyro1TriggerMode = 0
            $0.pyro1TriggerValue = 1
            $0.pyro2Enabled = true
            $0.pyro2TriggerMode = 1
            $0.pyro2TriggerValue = 150
        }
        await settle()
        XCTAssertTrue(root.labels.isSuperset(of: ["CH1, 1.0s after apogee", "CH2, 492ft AGL on descent", "CH3, Disabled",
                                                  "CH4, Disabled"]), "\(root.labels)")
        XCTAssertFalse(root.labels.contains(BoardText.pyroNotSet), "\(root.labels)")
        XCTAssertFalse(root.buttons.contains { $0.hasPrefix("CH") }, "\(root.buttons)")
    }

    // MARK: - Its airframe

    /// A Beetle has no fins to steer: its rocket has no gains to work out.
    func testTheAirframeIsThereForARocketThatSteers() async throws {
        for (rocket, steers) in [(atlas!, false), (borealis!, true)] {
            let root = await host(RocketDetailView(rocketId: rocket))
            XCTAssertEqual(root.buttons.contains("Airframe"), steers, "\(root.buttons)")
            XCTAssertEqual(root.labels.contains(AirframeView.caption), steers, "\(root.labels)")
        }
    }

    /// The gains follow the numbers and the rocket's settings, and go in the
    /// settings with the button, which is there while they are not in them.
    func testAnAirframesGainsGoInTheRocketsSettings() async throws {
        let one = try AirframeCases.named("a new rocket's settings")
        let lines = try XCTUnwrap(one.expect.motorLines)
        let use = "Use These Gains", used = "These are in the rocket's settings."
        let root = await host(NavigationLink("Open") { RocketDetailView(rocketId: self.borealis) })
        try await root.tap("Open")
        await settle()
        try await root.tap("Airframe")
        await show(AirframeGains.Message.missing.text, on: root)
        XCTAssertFalse(root.labels.contains(use), "\(root.labels)")

        rockets.updateRocket(borealis) { $0.airframe = one.airframe }
        await show(use, on: root)
        XCTAssertTrue(root.labels.isSuperset(of: lines + [
            "Accel→Fin, 2.5", "Gain Falls Above, 79 m/s", "Rate Damping, 34", "Boost Tilt Hold, 34", "Max Fin, 15°",
        ]), "\(root.labels)")
        XCTAssertEqual(rockets.owed(to: backup), [])

        try await root.tap(use)
        await show(used, on: root)
        XCTAssertFalse(root.labels.contains(use), "\(root.labels)")
        XCTAssertEqual(rockets.settings(of: borealis)?.pnRateDamp, 34)
        XCTAssertEqual(rockets.owed(to: backup), [.flightStabilization])

        // A stronger tab takes less.
        try await root.type("6.5", over: RecoveryNumberField.format(3.304))
        XCTAssertEqual(rockets.rocket(borealis)?.airframe?.tabForceN, 6.5)
        await show(use, on: root)
        XCTAssertFalse(root.labels.contains(used), "\(root.labels)")
        XCTAssertEqual(rockets.settings(of: borealis)?.pnRateDamp, 34)

        // A servo this slow can't steer it: no gains, and the reason.
        rockets.updateRocket(borealis) { $0.airframe?.servoLagMs = 400 }
        await show(AirframeGains.Message.nonePass.text, on: root)
        XCTAssertFalse(root.labels.contains { $0 == use || $0.hasPrefix("Accel→Fin") }, "\(root.labels)")
    }

    /// A number that is typed in a motor that is removed goes with it.
    func testRemovingAMotorLeavesTheOthersAlone() async throws {
        let airframe = try AirframeCases.named("3 in testbed").airframe
        rockets.updateRocket(borealis) { $0.airframe = airframe }
        let root = await host(AirframeView(rocketId: borealis))
        XCTAssertTrue(root.fields.contains("J350"), "\(root.fields)")
        let mass = RecoveryNumberField.format(airframe.motors[1].massLaunchG)
        try await root.type("9", over: mass, leave: false)
        try await root.tap("Remove Motor", last: true)
        XCTAssertEqual(rockets.rocket(borealis)?.airframe?.motors, [airframe.motors[0]])
        XCTAssertFalse(root.fields.contains("J350"), "\(root.fields)")

        try await root.tap("Add Motor")
        XCTAssertEqual(rockets.rocket(borealis)?.airframe?.motors, [airframe.motors[0], Airframe.Motor()])
        await show(AirframeGains.Message.motorMissing.text, on: root)
    }

    /// The gains are worked out beside the screen: waits for what comes of them.
    private func show(_ text: String, on root: UIViewController, line: UInt = #line) async {
        for _ in 0..<150 where !root.labels.contains(text) { await settle(0.1) }
        XCTAssertTrue(root.labels.contains(text), "no \(text) in \(root.labels)", line: line)
    }

    // MARK: - Rocket Settings

    /// Another rocket's board is connected, and synced. Nothing changed here is
    /// its, and nothing is sent to it.
    func testRocketSettingsAreTheOpenedRocketsWhateverIsConnected() async throws {
        rockets.edit(atlas, own: [.pyro]) { $0.pyro1Enabled = true }
        rockets.delivered([.pyro], to: bench)
        let connected = connect(backup, "Backup", "V10")
        var written: [UInt8] = []
        connected.commandTap = { command, _ in written.append(command) }
        await settle()
        XCTAssertEqual(rockets.activeRocket?.id, borealis)
        let others = rockets.settings(of: borealis)
        let page = await host(RocketDetailView(rocketId: atlas))
        try await page.tap("Rocket Settings")
        await settle(0.5)
        let root = try XCTUnwrap(page.presentedViewController)
        XCTAssertTrue(root.labels.isSuperset(of: [
            "Changes are saved to the rocket and sent to its boards the next time each one is connected and powered on.",
            "Calibration, radio, network ID and firmware belong to a board. Connect the board to change them.",
        ]), "\(root.labels)")

        try await root.open(.pyro)
        let channel = try await root.openChannel(1)
        try await channel.turn("Enabled", on: false)
        XCTAssertEqual(rockets.settings(of: atlas)?.pyro1Enabled, true)
        try await channel.tap("Save")
        await root.waitForNoSheet()
        XCTAssertTrue(root.labels.contains(PyroDelivery.saved(for: ["Bench 2"])), "\(root.labels)")
        let settings = try XCTUnwrap(rockets.settings(of: atlas))
        XCTAssertFalse(settings.pyro1Enabled)
        XCTAssertEqual(rockets.owed(to: bench), [.pyro])
        try await root.goBack()
        XCTAssertTrue(root.labels.contains("Bench 2: waiting to send Pyro."), "\(root.labels)")
        XCTAssertEqual(rockets.settings(of: borealis), others)
        XCTAssertEqual(rockets.owed(to: backup), [])
        XCTAssertFalse(written.contains { ConfigGroup.ofCommand[$0] != nil }, "\(written)")
    }

    /// Its own board is connected: the change goes out now, and the screen says
    /// so, or why not yet.
    func testRocketSettingsSayWhereAChangeGoes() async throws {
        let connected = connect(bench, "Bench 2")
        var written: [UInt8] = []
        connected.commandTap = { command, _ in written.append(command) }
        await settle()
        let root = await host(RocketSettingsHost(rocketId: atlas))
        XCTAssertTrue(root.labels.contains("Bench 2 is connected: changes are sent to it now."), "\(root.labels)")
        try await root.open(.pyro)
        let channel = try await root.openChannel(1)
        try await channel.turn("Enabled", on: true)
        XCTAssertFalse(written.contains(34), "\(written)")
        try await channel.tap("Save")
        await root.waitForNoSheet()
        XCTAssertTrue(written.contains(34), "\(written)")
        XCTAssertTrue(root.labels.contains(PyroDelivery.sending.text), "\(root.labels)")

        try await root.goBack()
        connected.receive(BoardPower.off.rawValue)
        await settle()
        XCTAssertTrue(root.labels.contains("Bench 2 is connected but can't take changes yet. They are sent as soon as"
                                           + " it can."), "\(root.labels)")
        // Another board of the rocket connects, and stays unsynced.
        rockets.moveBoard(backup, to: atlas)
        let other = connect(backup, "Backup", "V10")
        await settle()
        XCTAssertTrue(root.labels.contains("Bench 2 is connected but can't take changes yet. They are sent as soon as"
                                           + " it can. Backup is connected but not synced: changes are sent to it once"
                                           + " you tap its rocket on the dashboard."), "\(root.labels)")
        fleet.linkDidDrop(other.peripheralID!, name: "Test") {}
        fleet.linkDidDrop(connected.peripheralID!, name: "Test") {}
        await settle()
        XCTAssertTrue(root.labels.contains("Changes are saved to the rocket and sent to its boards the next time each"
                                           + " one is connected and powered on."), "\(root.labels)")
    }

    /// The cursor is still in the field when they do.
    func testANumberThatIsTypedWhenTheSettingsCloseIsSaved() async throws {
        let page = await host(RocketDetailView(rocketId: borealis))
        try await page.tap("Rocket Settings")
        await settle(0.5)
        let root = try XCTUnwrap(page.presentedViewController)
        try await root.open(.control)
        try await root.type("100", over: "333", leave: false)
        XCTAssertEqual(rockets.settings(of: borealis)?.servoHz, 333)
        root.dismiss(animated: false)
        await settle(0.5)
        XCTAssertNil(page.presentedViewController)
        XCTAssertEqual(rockets.settings(of: borealis)?.servoHz, 100)
    }

    /// So is a recovery number, with another rocket active.
    func testARecoveryNumberIsTheOpenedRockets() async throws {
        connect(backup, "Backup", "V10")
        await settle()
        XCTAssertEqual(rockets.activeRocket?.id, borealis)
        rockets.updateRocket(atlas) { $0.apogeeAglFt = 1234 }
        let other = rockets.rocket(borealis)
        let root = await host(RocketSettingsHost(rocketId: atlas))
        try await root.open(.recovery)
        try await root.type("1500", over: "1234")
        XCTAssertEqual(rockets.rocket(atlas)?.apogeeAglFt, 1500)
        XCTAssertEqual(rockets.rocket(borealis), other)
    }

    /// A rocket with one chute has no drogue: the switch hides the drogue's
    /// rate and the main deploy altitude, on the rocket's page and in its
    /// settings, and keeps them for when it is back on.
    func testTheDrogueSwitchLeavesOneRate() async throws {
        rockets.updateRocket(atlas) { $0.drogueRateFps = 71; $0.mainDeployAltAglFt = 650; $0.mainRateFps = 17 }
        let page = await host(NavigationLink("Open") { RocketDetailView(rocketId: self.atlas) })
        try await page.tap("Open")
        await settle()
        XCTAssertTrue(Set(page.fields).isSuperset(of: ["71", "650", "17"]), "\(page.fields)")

        try await page.turn(RecoveryFields.drogueLabel, on: false)
        XCTAssertEqual(rockets.rocket(atlas)?.hasDrogue, false)
        XCTAssertEqual(rockets.settings(of: atlas)?.hasDrogue, false, "the callouts and the live prediction read it there")
        XCTAssertTrue(page.fields.contains("17"), "\(page.fields)")
        XCTAssertTrue(Set(page.fields).isDisjoint(with: ["71", "650"]), "\(page.fields)")
        XCTAssertEqual(rockets.rocket(atlas)?.drogueRateFps, 71)
        XCTAssertEqual(rockets.rocket(atlas)?.mainDeployAltAglFt, 650)

        // Its settings show the same, and the switch there turns it back on.
        let root = await host(RocketSettingsHost(rocketId: atlas))
        try await root.open(.recovery)
        XCTAssertTrue(root.fields.contains("17"), "\(root.fields)")
        XCTAssertTrue(Set(root.fields).isDisjoint(with: ["71", "650"]), "\(root.fields)")
        try await root.turn(RecoveryFields.drogueLabel, on: true)
        XCTAssertEqual(rockets.rocket(atlas)?.hasDrogue, true)
        XCTAssertTrue(Set(root.fields).isSuperset(of: ["71", "650", "17"]), "\(root.fields)")
    }

    /// IMU Mounting shows the board's axes beside the nose axis, as the
    /// six-face screen does: the Beetle's as its picture, another board's in a
    /// line. Pad auto-detect has no axis to pick, and shows neither.
    func testImuMountingShowsTheBoardsAxes() async throws {
        let picture = AccelSixFace.beetleAxesDescription, line = AccelSixFace.boardAxesText
        // Atlas flies the Beetle, Borealis the Mantis.
        for (rocket, shown, other) in [(atlas!, picture, line), (borealis!, line, picture)] {
            let root = await host(RocketSettingsHost(rocketId: rocket))
            try await root.open(.sensors)
            XCTAssertTrue(root.labels.contains(MountingCopy.caption(manual: false, finControl: rocket == borealis)),
                          "\(root.labels)")
            XCTAssertTrue(root.labels.isDisjoint(with: [picture, line]), "\(root.labels)")

            rockets.edit(rocket) { $0.imuOrientSetting = 0 }   // Manual, nose +X
            await settle()
            XCTAssertTrue(root.labels.contains(shown), "\(root.labels)")
            XCTAssertFalse(root.labels.contains(other), "\(root.labels)")
        }
    }

    /// Reverse Drift Cast there is for the opened rocket, not the active one.
    func testReverseDriftCastIsForTheOpenedRocket() async throws {
        rockets.setActive(atlas)
        rockets.edit(borealis) { $0.flightStabilizationEnabled = true }
        let root = await host(RocketSettingsHost(rocketId: borealis))
        try await root.open(.control)
        try await root.tap("Reverse Drift Cast")
        await settle(0.5)
        let cast = try XCTUnwrap(root.presentedViewController)
        XCTAssertEqual(cast.labels.filter { $0.contains("edits save to the rocket") },
                       ["From “Borealis”; edits save to the rocket."])
    }

    func testOpeningRocketSettingsChangesNothing() async throws {
        let before = try filesOnDisk(in: directory)
        XCTAssertFalse(before.isEmpty)
        for rocket in [atlas!, borealis!] {
            let root = await host(RocketSettingsHost(rocketId: rocket))
            for group in root.groups { try await root.open(group) }
            _ = await host(Color.clear)
        }
        XCTAssertEqual(try filesOnDisk(in: directory), before)
        XCTAssertEqual(rockets.owned(by: borealis), [])
    }

    /// A Mantis has what a Beetle lacks, and so may the board of a rocket that
    /// has none yet. The calibrations are a board's own.
    func testThePagesFollowTheBoards() async throws {
        let all: [RocketSettingsGroup] = [.pyro, .recovery, .battery, .sensors, .control, .camera]
        let comet = rockets.addRocket(name: "Comet").id
        let empty = await host(RocketSettingsHost(rocketId: comet))
        XCTAssertEqual(empty.groups, all)
        XCTAssertTrue(empty.labels.contains("No board flies in this rocket yet. Changes are saved to the rocket and"
                                            + " sent to the board you put in it."), "\(empty.labels)")

        let root = await host(RocketSettingsHost(rocketId: atlas))
        XCTAssertEqual(root.groups, [.pyro, .recovery, .battery, .sensors])
        rockets.moveBoard(backup, to: atlas)
        await settle()
        XCTAssertEqual(root.groups, all)
    }

    /// Four channels off can be what nobody set. The rocket's boards get them
    /// once one is changed, or as they are with the button.
    func testPyroChannelsNobodySet() async throws {
        rockets.moveBoard(bench, to: borealis)
        let note = "Not set yet: the next board keeps its own channels. Changing one channel sets all four as shown."
        let root = await host(RocketSettingsHost(rocketId: borealis))
        try await root.open(.pyro)
        XCTAssertTrue(root.labels.isSuperset(of: [note, "Use These Pyro Settings"]), "\(root.labels)")
        XCTAssertEqual(rockets.owed(to: bench), [])
        try await root.tap("Use These Pyro Settings")
        XCTAssertEqual(rockets.owned(by: borealis), [.pyro])
        XCTAssertEqual(rockets.owed(to: bench), [.pyro])
        XCTAssertEqual(rockets.owed(to: backup), [.pyro])
        XCTAssertTrue(root.labels.isDisjoint(with: [note, "Use These Pyro Settings"]), "\(root.labels)")

        let other = await host(RocketSettingsHost(rocketId: atlas))
        try await other.open(.pyro)
        XCTAssertTrue(other.labels.contains(note), "\(other.labels)")
        let page = try await other.openChannel(1)
        try await page.tap("Save")
        await other.waitForNoSheet()
        XCTAssertEqual(rockets.owned(by: atlas), [.pyro])
        XCTAssertFalse(other.labels.contains(note), "\(other.labels)")
    }

    /// What acts on a board is on the connected board's screen alone.
    func testRocketSettingsHaveNothingOfTheConnectedBoard() async throws {
        let connected = connect(backup, "Backup", "V10")
        rockets.edit(borealis) { $0.flightStabilizationEnabled = true }
        await settle()
        let flightStabilization = try XCTUnwrap(FlightStabilizationStateCheck.rocketOff.message)
        for (view, isTheBoards) in [(AnyView(SettingsView(device: connected)), true),
                                    (AnyView(RocketSettingsHost(rocketId: borealis)), false)] {
            let root = await host(view)
            for text in ["Calibration", "Radio Link", "Network", "Firmware"] {
                XCTAssertEqual(root.labels.contains(text), isTheBoards, text)
            }
            try await root.open(.control)
            XCTAssertEqual(root.labels.contains("Jog servo 1 to confirm direction"), isTheBoards)
            XCTAssertEqual(root.labels.contains(flightStabilization), isTheBoards)
            XCTAssertFalse(root.labels.contains { $0.contains("unverified") }, "\(root.labels)")
            try await root.open(.pyro)
            let page = try await root.openChannel(1)
            XCTAssertEqual(page.labels.contains(PyroChannelText.test), isTheBoards)
            page.dismiss(animated: false)
            await root.waitForNoSheet()
        }
    }

    func testTheSettingsOfADeletedRocket() async throws {
        let root = await host(RocketSettingsHost(rocketId: atlas))
        rockets.deleteRocket(atlas)
        await settle()
        XCTAssertTrue(root.labels.contains("This rocket was deleted."), "\(root.labels)")
        XCTAssertEqual(root.groups, [])
        XCTAssertEqual(root.buttons, ["Done"])
    }

    /// Opened again, a delay after apogee shows as it was typed.
    func testADelayWithTwoDecimalsShowsBoth() async throws {
        let root = await host(RocketSettingsHost(rocketId: borealis))
        try await root.open(.pyro)
        var page = try await root.openChannel(1)
        try await page.turn("Enabled", on: true)
        try await page.type("0.25", over: "1.0")
        try await page.tap("Save")
        await root.waitForNoSheet()
        XCTAssertEqual(rockets.settings(of: borealis)?.pyro1TriggerValue, 0.25)
        XCTAssertTrue(root.labels.contains("CH1, 0.25s after apogee"), "\(root.labels)")
        page = try await root.openChannel(1)
        XCTAssertEqual(page.fields, ["0.25"])
    }

    // MARK: - What can't be saved

    /// Said in red at the top of the rocket's page and of its settings, until it
    /// is saved. The field that is typed in keeps the focus when the text comes
    /// and when it goes.
    func testAChangeThatIsNotSavedIsSaidAtTheTop() async throws {
        rockets.updateRocket(borealis) { $0.notes = "38 mm" }
        let unsaved = "The last change is not saved on this phone. Check its free storage."
        func phoneIsFull(_ full: Bool) {
            for folder in ["Rockets", "RocketSettings"] {
                try? FileManager.default.setAttributes(
                    [.posixPermissions: full ? 0o500 : 0o700],
                    ofItemAtPath: directory.appendingPathComponent("rockets/\(folder)").path)
            }
        }
        defer { phoneIsFull(false) }
        func top(of label: String, on root: UIViewController) throws -> CGFloat {
            try root.element(label).accessibilityFrame.minY
        }

        var root = await host(RocketDetailView(rocketId: borealis))
        XCTAssertFalse(root.labels.contains(unsaved), "\(root.labels)")
        phoneIsFull(true)
        try await root.type("54 mm", over: "38 mm", leave: false)
        XCTAssertLessThan(try top(of: unsaved, on: root), try top(of: "Rocket", on: root))
        XCTAssertEqual(root.focusedField, "54 mm")
        phoneIsFull(false)
        try await root.type("75 mm", over: "54 mm", leave: false)
        XCTAssertFalse(root.labels.contains(unsaved), "\(root.labels)")
        XCTAssertEqual(root.focusedField, "75 mm")

        // A number there is saved when its field is left, for the next one here.
        root = await host(RocketSettingsHost(rocketId: borealis))
        try await root.open(.control)
        XCTAssertFalse(root.labels.contains(unsaved), "\(root.labels)")
        for (full, rate, gain) in [(true, ("333", "100"), ("0.12", "0.3")), (false, ("100", "200"), ("0.3", "0.2"))] {
            phoneIsFull(full)
            try await root.type(rate.1, over: rate.0, leave: false)
            try await root.type(gain.1, over: gain.0, leave: false)
            XCTAssertEqual(rockets.settings(of: borealis)?.servoHz, Int16(rate.1))
            XCTAssertEqual(root.focusedField, gain.1)
            if full {
                XCTAssertLessThan(try top(of: unsaved, on: root), try top(of: "Enable Servo Control", on: root))
            } else {
                XCTAssertFalse(root.labels.contains(unsaved), "\(root.labels)")
            }
        }
    }

    /// A connected board is sent nothing while what is kept about the boards
    /// can't be saved. No screen says that it is, or that the change is saved.
    func testNothingIsSaidToBeSentOrSavedOnAFullPhone() async throws {
        board("77aa10fe", "Twin", "V10", in: borealis)
        let connected = connect(backup, "Backup", "V10")
        var written: [UInt8] = []
        connected.commandTap = { command, _ in written.append(command) }
        await settle()
        func phoneIsFull(_ full: Bool) {
            try? FileManager.default.setAttributes([.posixPermissions: full ? 0o500 : 0o700],
                                                   ofItemAtPath: directory.appendingPathComponent("rockets").path)
        }
        defer { phoneIsFull(false) }
        for (full, from, to) in [(true, "333", "100"), (false, "100", "120")] {
            phoneIsFull(full)
            let root = await host(SettingsView(device: connected))
            try await root.open(.control)
            let start = Date()
            try await root.type(to, over: from)
            let labels = root.labels
            XCTAssertEqual(rockets.boardsUnsaved, full)
            XCTAssertEqual(written.contains(12), !full, "\(written)")
            // It is shown for 2 s, and the machine can stall for longer.
            if full || Date().timeIntervalSince(start) < 2 {
                XCTAssertEqual(labels.contains("Sent"), !full, "\(labels)")
            }
            XCTAssertEqual(labels.contains("Saved to Borealis. Also sent to Twin when it next connects."), !full,
                           "\(labels)")
            XCTAssertEqual(labels.contains("Saved to this rocket and kept across reboots."), !full, "\(labels)")
            let settings = await host(RocketSettingsHost(rocketId: borealis))
            XCTAssertTrue(settings.labels.contains(
                full ? "Backup is connected but can't take changes yet. They are sent as soon as it can."
                    : "Backup is connected: changes are sent to it now."), "\(settings.labels)")
            let drift = await host(DriftPredictionView())
            XCTAssertEqual(drift.labels.contains("Saved to this rocket."), !full, "\(drift.labels)")
        }
    }

    // MARK: - What the rocket would refuse

    /// In red under the section's values, with a board connected or not, until
    /// it is changed there.
    func testValuesTheRocketWouldRefuseSaySo() async throws {
        let connected = connect(backup, "Backup", "V10")
        await settle()
        let refused = "Frequency must be 40 to 400 Hz. Not sent until it is changed."
        for view in [AnyView(RocketSettingsHost(rocketId: borealis)), AnyView(SettingsView(device: connected))] {
            let root = await host(view)
            try await root.open(.control)
            XCTAssertFalse(root.labels.contains(refused), "\(root.labels)")
            try await root.type("30", over: "333")
            XCTAssertEqual(rockets.settings(of: borealis)?.servoHz, 30)
            XCTAssertTrue(root.labels.contains(refused), "\(root.labels)")
            try await root.type("333", over: "30")
            XCTAssertFalse(root.labels.contains(refused), "\(root.labels)")
        }
    }

    /// Nor are they said to wait for a board: the rocket's page, its settings and
    /// the board's page say why they are not sent.
    func testValuesTheRocketWouldRefuseAreNotSaidToWait() async throws {
        rockets.edit(borealis) { $0.pyro1Enabled = true; $0.pyro1TriggerValue = 200; $0.imuRateHz = 960 }
        let why = "Pyro settings not sent: channel 1's trigger is outside what the rocket accepts. Change it in the "
            + "rocket's settings."
        let page = await host(RocketDetailView(rocketId: borealis)).labels
        XCTAssertTrue(page.contains("Backup, Mantis, Waiting to send: IMU rate. \(why)"), "\(page)")
        let settings = await host(RocketSettingsHost(rocketId: borealis)).labels
        XCTAssertTrue(settings.isSuperset(of: ["Backup: waiting to send IMU rate.", why]), "\(settings)")
        let board = await host(KnownDeviceDetailView(unitID: backup, fleet: fleet)).labels
        XCTAssertTrue(board.contains("Waiting to send: IMU rate. \(why)"), "\(board)")
    }

    /// Under each number of a channel that fires on the way up is the range that
    /// the rocket accepts. A channel it would refuse is said in Settings: none is
    /// sent then.
    func testAPyroValueTheRocketWouldRefuseSaysSo() async throws {
        rockets.edit(borealis) {
            $0.pyro1Enabled = true
            $0.pyro1TriggerMode = PyroTriggerRule.modeTimeAfterLaunch
            $0.pyro1TriggerValue = 5
            $0.pyro1UntilOn = true
        }
        let root = await host(RocketSettingsHost(rocketId: borealis))
        try await root.open(.pyro)
        let saved = PyroDelivery.saved(for: ["Backup"]), refused = PyroTriggerRule.notSentText(channel: 1)
        XCTAssertTrue(root.labels.contains(saved), "\(root.labels)")
        let page = try await root.openChannel(1)
        XCTAssertTrue(page.labels.isSuperset(of: [
            "The rocket accepts 0 to 60 s.", "The rocket accepts 20 to 90\u{00B0}.", "The rocket accepts 1 to 45\u{00B0}.",
            PyroTriggerRule.minHeightRangeText(unitSystem: .imperial), PyroTriggerRule.minClimbRangeText(unitSystem: .imperial),
            "The rocket accepts 1 to 20\u{00B0}.", "The rocket accepts 5.00 to 60.00 s.",
        ]), "\(page.labels)")
        try await page.type("61", over: "5.00")
        try await page.tap("Save", disabled: true)
        page.dismiss(animated: false)
        await root.waitForNoSheet()

        rockets.edit(borealis) { $0.pyro1TriggerValue = 61 }
        await settle()
        XCTAssertTrue(root.labels.contains(refused), "\(root.labels)")
        XCTAssertFalse(root.labels.contains(saved), "\(root.labels)")
    }

    /// The mode's section shows. The other's does while the rocket would refuse
    /// what is in it: that is not sent either, and has to be changed somewhere.
    func testTheOtherModesValuesShowWhileTheRocketWouldRefuseThem() async throws {
        rockets.edit(borealis) { $0.flightStabilizationEnabled = false; $0.pnMaxAccel = 0 }
        let root = await host(RocketSettingsHost(rocketId: borealis))
        try await root.open(.control)
        let flightStabilization = "Max Accel must be above 0, up to 200 m/s\u{00B2}. Not sent until it is changed."
        XCTAssertTrue(root.labels.isSuperset(of: ["Max Accel", flightStabilization, "Rate Cap"]), "\(root.labels)")
        rockets.edit(borealis) { $0.pnMaxAccel = 20 }
        await settle()
        XCTAssertTrue(root.labels.isDisjoint(with: ["Max Accel", flightStabilization]), "\(root.labels)")

        let roll = "Rate Cap must be above 0, up to 2000\u{00B0}/s. Not sent until it is changed."
        let profile = "Each Time must be 0 to 600 s, and not before the one above it. Not sent until it is changed."
        rockets.edit(borealis) {
            $0.flightStabilizationEnabled = true
            $0.rateCapDps = 0
            $0.rollWaypoints = [RollWaypoint(timeSeconds: 3, angleDeg: 0), RollWaypoint(timeSeconds: 1, angleDeg: 90)]
        }
        await settle()
        XCTAssertTrue(root.labels.isSuperset(of: ["Max Accel", "Rate Cap", roll, "Add Waypoint", profile]),
                      "\(root.labels)")
        rockets.edit(borealis) { $0.rateCapDps = 60; $0.rollWaypoints = [] }
        await settle()
        XCTAssertTrue(root.labels.isDisjoint(with: ["Rate Cap", roll, "Add Waypoint", profile]), "\(root.labels)")
    }

    /// With Servo Control off, what only moves the fins is locked. Not a section
    /// with a value the rocket would refuse: the red line asks for a change.
    func testAValueTheRocketWouldRefuseCanBeChangedWithServoControlOff() async throws {
        rockets.edit(borealis) { $0.servoControlEnabled = false }
        let root = await host(RocketSettingsHost(rocketId: borealis))
        try await root.open(.control)
        XCTAssertTrue(root.fields.contains("333"), "\(root.fields)")
        XCTAssertEqual(root.openFields, [])

        let refused = "Min Deflection must be below 0 and Max Deflection above 0, up to 90\u{00B0} each way. Not sent until"
            + " it is changed."
        rockets.edit(borealis) { $0.pidMinCmd = 21; $0.pidMaxCmd = -22 }
        await settle()
        XCTAssertTrue(root.labels.contains(refused), "\(root.labels)")
        XCTAssertEqual(Array(root.openFields.suffix(2)), ["21.0", "-22.0"])
        XCTAssertFalse(root.openFields.contains("333"), "the servos' stay locked: \(root.openFields)")
        try await root.type("-21", over: "21.0")
        XCTAssertTrue(root.labels.contains(refused), "\(root.labels)")
        try await root.type("22", over: "-22.0")
        XCTAssertFalse(root.labels.contains(refused), "\(root.labels)")
        XCTAssertEqual(root.openFields, [])
        XCTAssertEqual(rockets.settings(of: borealis)?.pidMinCmd, -21)
        XCTAssertEqual(rockets.settings(of: borealis)?.pidMaxCmd, 22)
    }

    /// Each section by itself, with Activation Speed where it is shown.
    func testEverySectionOpensForWhatTheRocketWouldRefuseInIt() async throws {
        let changes: [(String, (inout RocketProfile) -> Void)] = [
            ("500", { $0.servoHz = 500 }),
            ("2222", { $0.rateCapDps = 2222 }),
            ("333.5", { $0.rollMinSpeedMps = 333.5 }),
            ("777", { $0.rollWaypoints = [RollWaypoint(timeSeconds: 0, angleDeg: 777)] }),
            ("222.0", { $0.flightStabilizationEnabled = true; $0.pnMaxAccel = 222 }),
            ("333.5", { $0.flightStabilizationEnabled = true; $0.rollMinSpeedMps = 333.5 }),
        ]
        let plain = try XCTUnwrap(rockets.settings(of: borealis))
        let root = await host(RocketSettingsHost(rocketId: borealis))
        try await root.open(.control)
        for (text, change) in changes {
            rockets.edit(borealis) { $0 = plain; $0.servoControlEnabled = false; change(&$0) }
            await settle()
            XCTAssertTrue(root.openFields.contains(text), "\(text) in \(root.openFields) of \(root.fields)")
            XCTAssertLessThan(root.openFields.count, root.fields.count, text)
        }
    }

    // MARK: - Setup

    /// A board that is set up, of the family its revision says.
    private func board(_ unitID: String, _ name: String, _ revision: String, in rocket: UUID) {
        known.deviceDidReportIdentity(unitID: unitID, name: name, deviceType: .rocket, networkID: 5, rocketID: 1,
                                      pusher: nil)
        known.deviceDidReportFlightComputer(unitID: unitID, fcFirmware: "test", fcBoard: revision, ocBoard: revision)
        known.markProvisioned(unitID)
        rockets.moveBoard(unitID, to: rocket)
    }

    /// Its direct link, with the flight computer running and factory settings
    /// reported.
    @discardableResult
    private func connect(_ unitID: String, _ name: String, _ revision: String = "M2") -> BLEDevice {
        let link = UUID()
        let device = FirmwareUpdateLiveDeviceTests.LinkedDevice(link, name: name)
        fleet.linkDidConnect(device, link: link, name: name)
        device.fcBoardRev = revision
        device.ocBoardRev = revision
        device.receive(BoardPower.on.rawValue)
        for report in ["config", "config_pyro", "imu_orient", "config_servo", "config_guid", "config_tilt",
                       "config_roll"] {
            device.receive(report: report)
        }
        device.receive(report: "config_identity", ["uid": unitID, "un": name])
        return device
    }

    private func name(_ text: String, in prompt: UIAlertController) throws {
        let field = try XCTUnwrap(prompt.textFields?.first)
        field.text = text
        field.sendActions(for: .editingChanged)
    }

    private func host<V: View>(_ view: V) async -> UIViewController {
        let scene = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first
        let w = scene.map { UIWindow(windowScene: $0) } ?? UIWindow()
        // High enough for a List to build every row.
        w.frame = CGRect(x: 0, y: 0, width: 390, height: 5000)
        let controller = UIHostingController(rootView: NavigationStack { view }
            .environmentObject(rockets)
            .environmentObject(preflight)
            .environmentObject(fleet)
            .environmentObject(syncer)
            .defaultAppStorage(defaults))
        w.rootViewController = controller
        w.makeKeyAndVisible()
        window?.isHidden = true
        window = w
        await settle()
        return controller
    }
}
