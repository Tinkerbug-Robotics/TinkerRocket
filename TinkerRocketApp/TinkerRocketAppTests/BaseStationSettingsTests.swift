//
//  BaseStationSettingsTests.swift
//  TinkerRocketAppTests
//
//  Settings, Radio Link, as it is drawn with the base station connected (user
//  2026-12-28): the region, the link mode, a frequency that can be typed in and
//  the power. The page with both boards on it is in BoardScreensTests.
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

    /// Hopping there is no one frequency, and nothing to type.
    func testTheRowsFollowTheLinkMode() async throws {
        let station = station(region: "US")
        let root = await host(station)
        var shown = root.labels
        XCTAssertTrue(shown.isSuperset(of: ["Radio Link", "Region, United States", "Frequency, 915.00 MHz",
                                            "Frequency Scan", SettingsCopy.radioLinkFooter]), "\(shown)")
        XCTAssertTrue(shown.contains { $0.hasPrefix("Link Mode") }, "\(shown)")
        XCTAssertTrue(shown.isDisjoint(with: [LoraRegionText.rowBand, "LoRa Telemetry", SettingsCopy.connectBaseStation]),
                      "\(shown)")

        report(station, #""lf":915.0,"lsf":8,"lbw":250.0,"lcr":5,"lpw":-4,"lhd":false"#)
        await settle()
        shown = root.labels
        XCTAssertFalse(shown.contains("Frequency, 915.00 MHz"), "\(shown)")
        XCTAssertFalse(root.buttons.contains { $0.hasPrefix("Frequency,") }, "no one frequency to change: \(root.buttons)")
    }

    /// The limits are on the region's page, those of both link modes. Picked by
    /// Automatic, the region in use is named beside it.
    func testTheRegionsPageHasItsLimits() async throws {
        let root = await host(station(region: "US", automatic: true))
        try await root.tap("Region, Automatic (United States)")
        await settle(0.6)
        XCTAssertTrue(root.labels.contains { $0.contains("United States rules") }, "\(root.labels)")
        XCTAssertTrue(root.labels.isSuperset(of: ["Region, Automatic", "Band", "902\u{2013}928 MHz",
                                                  "Power, One Channel", "Up to -4 dBm", "Power, Hopping", "Up to 22 dBm"]),
                      "\(root.labels)")
    }

    /// The page opens with how the region stands, by what the base station
    /// says of itself and of the rocket it heard (`GAP-U22`).
    func testTheRegionsPageSaysHowItStands() async throws {
        let station = station(region: "US")
        let root = await host(station)
        try await root.tap("Region, United States")
        await settle(0.6)
        func says(_ title: String, _ detail: String, line: UInt = #line) {
            XCTAssertTrue(root.labels.contains { $0.contains(title) && $0.contains(detail) }, "\(root.labels)", line: line)
        }
        says("United States rules", "The base station uses this region.")
        station.parseTelemetryData(Data(#"{"type":"config_region","lrg":1,"lro":1,"lrr":2}"#.utf8))
        await settle()
        says("Two regions in use", "The base station uses United States and a rocket uses Canada.")
        station.parseTelemetryData(Data(#"{"type":"config_region","lrg":0,"lro":0,"lrr":0}"#.utf8))
        await settle()
        says(RegionStatus.off, "The base station has no region yet.")
        XCTAssertFalse(root.labels.contains(LoraRegionText.limitsTitle), "nothing is limited: \(root.labels)")
    }

    /// IREC keeps the channel through power-off, on both boards.
    func testIrecSaysWhereBothBoardsStart() async throws {
        let root = await host(station(region: "IC", bwKHz: 500))
        try await root.tap("Region, IREC")
        await settle(0.6)
        XCTAssertTrue(root.labels.isSuperset(of: ["Starts On", "912.6 MHz", LoraRegionText.startsOnBoth]), "\(root.labels)")
        let ic = try XCTUnwrap(LoraRegion.profile(code("IC")))
        XCTAssertFalse(root.labels.contains(LoraRegionText.startsOnNote(ic, keptMHz: nil)), "it is connected")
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
        XCTAssertTrue(root.labels.isSuperset(of: ["Radio Link", "Applying 918.20 MHz…"]), "back on the page: \(root.labels)")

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
