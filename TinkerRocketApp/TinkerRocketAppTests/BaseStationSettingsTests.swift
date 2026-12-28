//
//  BaseStationSettingsTests.swift
//  TinkerRocketAppTests
//
//  The base station's settings as they are drawn (user 2026-12-28): the network
//  first, then the channel with a frequency that can be typed in, the power,
//  and the firmware. Which rocket is not shown there is in BoardScreensTests.
//

import SwiftUI
import XCTest
@testable import TinkerRocketApp

@MainActor
final class BaseStationSettingsTests: XCTestCase {

    private var suiteName: String!
    private var defaults: UserDefaults!
    private var directory: URL!
    private var window: UIWindow?
    private var automationWas: Int32?

    override func setUpWithError() throws {
        automationWas = try XCTUnwrap(AccessibilityAutomation.get(), "no accessibility automation setting")
        AccessibilityAutomation.set(1)
        suiteName = "BaseStationSettingsTests-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suiteName)
        directory = FileManager.default.temporaryDirectory.appendingPathComponent(suiteName, isDirectory: true)
    }

    override func tearDown() async throws {
        window?.isHidden = true
        window = nil
        if let was = automationWas { AccessibilityAutomation.set(was) }
        automationWas = nil
        defaults.removePersistentDomain(forName: suiteName)
        try? FileManager.default.removeItem(at: directory)
    }

    // MARK: - Tests

    /// The limits of the link mode on screen, each beside what it limits.
    func testTheChannelAndThePowerShowTheLimitsOfTheLinkMode() async throws {
        let station = station(region: "US")
        let root = await host(station)
        var shown = root.labels
        XCTAssertTrue(shown.isSuperset(of: ["Channel", "Region", "Link Mode", "Frequency, 915.00 MHz", "Frequency Scan",
                                            "Band", "902\u{2013}928 MHz", "Power", "Region Limit", "-4 dBm"]), "\(shown)")
        XCTAssertTrue(shown.isDisjoint(with: [LoraRegionText.rowInUse, LoraRegionText.rowStartsOn, "Power, one channel",
                                              "Power, hopping", LoraRegionText.frequencyHopping]), "\(shown)")

        report(station, #""lf":915.0,"lsf":8,"lbw":250.0,"lcr":5,"lpw":-4,"lhd":false"#)
        await settle()
        shown = root.labels
        XCTAssertTrue(shown.isSuperset(of: [LoraRegionText.frequencyHopping, "22 dBm"]), "\(shown)")
        XCTAssertFalse(root.buttons.contains { $0.hasPrefix("Frequency,") }, "no one frequency to change: \(root.buttons)")
    }

    /// Picked by Automatic, the region in use is another thing than the pick.
    func testTheRegionInUseIsNamedUnderAutomatic() async throws {
        let shown = await host(station(region: "US", automatic: true)).labels
        XCTAssertTrue(shown.isSuperset(of: [LoraRegionText.rowInUse, "United States"]), "\(shown)")
    }

    /// IREC keeps the channel through power-off, on both boards.
    func testIrecSaysWhereBothBoardsStart() async throws {
        let station = station(region: "IC", bwKHz: 500)
        let shown = await host(station).labels
        XCTAssertTrue(shown.isSuperset(of: ["Starts on", "912.60 MHz", LoraRegionText.startsOnBoth]), "\(shown)")
        let ic = try XCTUnwrap(LoraRegion.profile(code("IC")))
        XCTAssertFalse(shown.contains(LoraRegionText.startsOnNote(ic, keptMHz: nil)), "it says to go to this page")
    }

    func testAFrequencyIsTypedAndTheMoveIsFollowed() async throws {
        let station = station(region: "IC", bwKHz: 500)
        var sent: [Data] = []
        station.commandTap = { cmd, payload in if cmd == 10 { sent.append(payload) } }
        let root = await host(station)
        try await root.tap("Frequency, 915.00 MHz")
        XCTAssertTrue(root.labels.contains(ScanChannelPick.entryNote(bwKHz: 500, region: code("IC"))), "\(root.labels)")
        try await root.tap("Switch to 915.00 MHz", disabled: true)

        try await root.type("912", over: "915.00", leave: false)
        XCTAssertTrue(root.labels.contains("912.00 MHz can\u{2019}t be used in IREC."), "\(root.labels)")
        try await root.tap("Switch to 912.00 MHz", disabled: true)

        // What the board sends meanwhile leaves the field alone (#361).
        try await root.type("918,2", over: "912", leave: false)
        for n in 0..<20 {
            station.receive("{\"rid\":1,\"run\":\"Booster\",\"st\":\"READY\",\"rssi\":-\(60 + n),\"bsoc\":\(50 + n)}")
            report(station, #""lf":915.0,"lsf":8,"lbw":500.0,"lcr":5,"lpw":-4,"lhd":true,"lts":true"#)
            await settle(0.02)
        }
        XCTAssertEqual(root.focusedField, "918,2")
        try await root.tap("Switch to 918.20 MHz")
        await settle(0.8)
        XCTAssertEqual(sent.count, 1)
        XCTAssertTrue(root.labels.isSuperset(of: ["Channel", "Applying 918.20 MHz…"]), "back on the page: \(root.labels)")

        report(station, #""lf":918.2,"lsf":8,"lbw":500.0,"lcr":5,"lpw":12,"lhd":true"#)
        await settle()
        XCTAssertTrue(root.labels.contains("Frequency, 918.20 MHz"), "\(root.labels)")
        XCTAssertFalse(root.labels.contains("Applying 918.20 MHz…"), "\(root.labels)")
    }

    /// With no rocket heard there is nothing to move, and the page says so.
    func testWithNoRocketHeardTheFrequencyStays() async throws {
        let station = station(region: "US")
        station.remoteRockets = []
        let root = await host(station)
        try await root.tap("Frequency, 915.00 MHz")
        try await root.type("920.5", over: "915.00", leave: false)
        XCTAssertTrue(root.labels.contains(BLEDevice.AutoApplyRefusal.noRocketPresent.rawValue), "\(root.labels)")
        try await root.tap("Switch to 920.50 MHz", disabled: true)
    }

    // MARK: - Helpers

    private func code(_ id: String) -> UInt8 { LoraRegionTable.profiles.first { $0.id == id }!.code }

    /// A connected base station on a fixed channel that heard a rocket just now.
    private func station(region id: String, automatic: Bool = false, bwKHz: Double = 250) -> BLEDevice {
        let device = BLEDevice(peripheral: nil, name: "TR-B-Test")
        device.isConnected = true
        report(device, #""lf":915.0,"lsf":8,"lbw":\#(bwKHz),"lcr":5,"lpw":-4,"lhd":true,"lts":true"#)
        device.parseTelemetryData(#"{"type":"config_region","lrg":\#(code(id)),"lro":\#(automatic ? 0 : code(id))}"#
            .data(using: .utf8))
        let rocket = RemoteRocket(baseStationDeviceID: UUID(), rocketID: 1, unitName: "Booster")
        rocket.lastSeen = Date().addingTimeInterval(3600)   // heard all through the test
        device.remoteRockets = [rocket]
        XCTAssertNil(device.autoApplyRefusalReason())
        return device
    }

    private func report(_ device: BLEDevice, _ fields: String) {
        device.parseTelemetryData("{\"type\":\"config\",\(fields)}".data(using: .utf8))
    }

    private func host(_ device: BLEDevice) async -> UIViewController {
        let scene = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first
        let w = scene.map { UIWindow(windowScene: $0) } ?? UIWindow()
        // High enough for a List to build every row.
        w.frame = CGRect(x: 0, y: 0, width: 390, height: 2600)
        let controller = UIHostingController(rootView: SettingsView(device: device)
            .environmentObject(BLEFleet(knownDevices: KnownDeviceStore(defaults: defaults)))
            .environmentObject(RocketProfileStore(directory: directory, defaults: defaults))
            .environmentObject(ActiveRocketSyncer()))
        w.rootViewController = controller
        w.makeKeyAndVisible()
        window?.isHidden = true
        window = w
        await settle()
        return controller
    }
}
