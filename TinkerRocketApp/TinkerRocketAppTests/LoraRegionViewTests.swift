//
//  LoraRegionViewTests.swift
//  TinkerRocketAppTests
//
//  The Region page of Settings as it is drawn: how the region stands
//  (`RegionStatus`), the limits of the region in use in place of which fix or
//  phone set it (user 2026-12-27), and the list of regions on a page of its own
//  (user 2026-12-30). As a menu the list went back to its top with every frame
//  the board sent, so the regions past the bottom of the screen could not be
//  reached.
//

import SwiftUI
import XCTest
@testable import TinkerRocketApp

@MainActor
final class LoraRegionViewTests: XCTestCase {

    private var suiteName: String!
    private var defaults: UserDefaults!
    private var window: UIWindow?
    private var automationWas: Int32?

    override func setUpWithError() throws {
        automationWas = try XCTUnwrap(AccessibilityAutomation.get(), "no accessibility automation setting")
        AccessibilityAutomation.set(1)
        suiteName = "LoraRegionViewTests-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suiteName)
    }

    override func tearDown() async throws {
        window?.isHidden = true
        window = nil
        if let was = automationWas { AccessibilityAutomation.set(was) }
        automationWas = nil
        defaults.removePersistentDomain(forName: suiteName)
    }

    // MARK: - Tests

    func testThePageListsTheLimitsOfTheRegionInUse() async throws {
        let shown = await host(rocket(region: "JP", dutyPermille: 100, airtimeUsedMs: 42_500)).labels
        XCTAssertTrue(shown.contains { $0.contains("Japan rules") && $0.contains("The radio is on.") }, "\(shown)")
        XCTAssertTrue(shown.contains("Region, Automatic"), "\(shown)")
        let limits = LoraRegionText.limits(try XCTUnwrap(LoraRegion.profile(code("JP"))), dutyPermille: 100)
        XCTAssertEqual(limits.count, 7, "the band, the bandwidth, the channels, the power, the airtime, the longest send, listening first")
        for limit in limits {
            XCTAssertTrue(shown.contains(limit.label), "no \(limit.label) in \(shown)")
            XCTAssertTrue(shown.contains(limit.value), "no \(limit.value) in \(shown)")
        }
        XCTAssertTrue(shown.contains(LoraRegionText.rowAirtime), "\(shown)")
        XCTAssertTrue(shown.contains("42 s of 360 s this hour"), "\(shown)")
        XCTAssertTrue(shown.contains(LoraRegionText.footer), "\(shown)")

        // Which fix or phone set the region is no longer listed.
        for gone in ["Set by", "Rocket\u{2019}s GNSS fix", "Rocket reports", "This phone", "No fix yet", "No location"] {
            XCTAssertFalse(shown.contains(gone), "\(gone) is still in \(shown)")
        }
    }

    func testARegionThatHopsHasAPowerLimitForEachLinkMode() async throws {
        let shown = await host(rocket(region: "US", dutyPermille: 0, airtimeUsedMs: 0)).labels
        for text in ["Band", "902\u{2013}928 MHz", "Bandwidth", "Up to 500 kHz",
                     "Power, One Channel", "Up to -4 dBm", "Power, Hopping", "Up to 22 dBm"] {
            XCTAssertTrue(shown.contains(text), "no \(text) in \(shown)")
        }
        // The region allows 30 dBm there; the radio sends 22 at most, and that is the limit shown.
        XCTAssertFalse(shown.contains("Up to 30 dBm"), "\(shown)")
        XCTAssertFalse(shown.contains("Airtime"), "no airtime limit there: \(shown)")
        XCTAssertFalse(shown.contains(LoraRegionText.rowAirtime), "\(shown)")
    }

    /// IREC keeps its channel through power-off: the page says which one.
    func testIrecShowsTheChannelTheBoardStartsOn() async throws {
        let device = rocket(region: "IC", dutyPermille: 0, airtimeUsedMs: 0)
        let ic = try XCTUnwrap(LoraRegion.profile(code("IC")))
        var shown = await host(device).labels
        for text in ["500 kHz", LoraRegionText.rowStartsOn, "912.6 MHz", LoraRegionText.startsOnNote(ic, keptMHz: nil)] {
            XCTAssertTrue(shown.contains(text), "no \(text) in \(shown)")
        }
        device.rocketConfig?.loraKeptMHz = 918.2
        shown = await host(device).labels
        for text in ["918.2 MHz", LoraRegionText.startsOnNote(ic, keptMHz: 918.2)] {
            XCTAssertTrue(shown.contains(text), "no \(text) in \(shown)")
        }
        let us = await host(rocket(region: "US", dutyPermille: 0, airtimeUsedMs: 0)).labels
        XCTAssertFalse(us.contains(LoraRegionText.rowStartsOn), "only where the channel is kept: \(us)")
    }

    func testWithNoRegionInUseThereAreNoLimits() async throws {
        let shown = await host(rocket(region: nil, dutyPermille: 0, airtimeUsedMs: 0)).labels
        XCTAssertTrue(shown.contains { $0.contains(RegionStatus.off) && $0.contains("The rocket has no region yet.") },
                      "\(shown)")
        for label in [LoraRegionText.limitsTitle, LoraRegionText.rowBand, LoraRegionText.rowBandwidth, LoraRegionText.rowPower] {
            XCTAssertFalse(shown.contains(label), "\(label) with no region: \(shown)")
        }
    }

    /// The regions are on a page, not in a menu, and the last one can be picked.
    /// The pick goes back to the region's page.
    func testTheLastRegionCanBePicked() async throws {
        let device = rocket(region: "EU", dutyPermille: 100, airtimeUsedMs: 0)
        var sent: [Data] = []
        device.commandTap = { cmd, payload in sent.append(Data([cmd]) + payload) }
        let root = await host(device)

        XCTAssertFalse(root.buttons.contains("Japan"), "not on the page itself: \(root.buttons)")
        try await root.tap("Region, Automatic")
        await settle(0.8)
        let page = root.buttons
        XCTAssertEqual(LoraRegion.pickerCodes.count, 24, "Automatic and 23 regions")
        for option in LoraRegion.pickerCodes.map(LoraRegionText.optionName) {
            XCTAssertTrue(page.contains(option), "no \(option) on the page: \(page)")
        }

        let last = try XCTUnwrap(LoraRegion.pickerCodes.last)
        try await root.tap(LoraRegionText.optionName(last))
        XCTAssertEqual(sent.filter { $0.first == 85 }, [Data([85, last])], "the pick goes to the board")
        XCTAssertEqual(device.rocketConfig?.loraRegionOverride, last)
        await settle(0.8)
        XCTAssertTrue(root.labels.contains("Region, \(LoraRegionText.optionName(last))"), "\(root.labels)")
        XCTAssertFalse(root.buttons.contains("Japan"), "back on the region's page: \(root.buttons)")
    }

    // MARK: - Helpers

    private func code(_ id: String) -> UInt8 { LoraRegionTable.profiles.first { $0.id == id }!.code }

    /// A connected rocket that reports this region in use, picked by Automatic.
    private func rocket(region id: String?, dutyPermille: Int, airtimeUsedMs: Int) -> BLEDevice {
        let device = BLEDevice(peripheral: nil, name: "TR-R-Test")
        device.isConnected = true
        let inUse = id.map(code) ?? LoraRegion.none
        // With no region the rocket has no fix yet either: no "lrf".
        let fix = id == nil ? "" : #""lrf":\#(inUse),"#
        device.parseTelemetryData(#"{"type":"config","sb1":42}"#.data(using: .utf8))
        device.parseTelemetryData("""
            {"type":"config_region","lrg":\(inUse),"lrs":\(id == nil ? 0 : 3),"lro":0,\(fix)"lrl":13,"lra":false,\
            "lrd":\(dutyPermille),"lru":\(airtimeUsedMs)}
            """.data(using: .utf8))
        XCTAssertEqual(device.rocketConfig?.loraRegion, inUse)
        return device
    }

    private func host(_ device: BLEDevice) async -> UIViewController {
        let scene = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first
        let w = scene.map { UIWindow(windowScene: $0) } ?? UIWindow()
        // High enough for a List to build every row.
        w.frame = CGRect(x: 0, y: 0, width: 390, height: 5000)
        let fleet = BLEFleet(knownDevices: KnownDeviceStore(defaults: defaults))
        let none = BLEDevice(peripheral: nil, name: "TR-B-Test")
        let controller = UIHostingController(rootView: NavigationStack {
            LoraRegionView(station: none, rocket: device, hasRocket: true, hasStation: false)
                .navigationDestination(for: SettingsScreen.self) { _ in
                    LoraRegionList(station: none, rocket: device, hasRocket: true, hasStation: false)
                }
        }
        .environmentObject(fleet))
        w.rootViewController = controller
        w.makeKeyAndVisible()
        window?.isHidden = true
        window = w
        await settle()
        return controller
    }
}
