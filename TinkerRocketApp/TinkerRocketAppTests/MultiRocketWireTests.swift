//
//  MultiRocketWireTests.swift
//  TinkerRocketAppTests
//
//  Three rockets, one base station — what the wire says: the firmware-stamp
//  comparison, the transmit-slot readback and command, and the three-rocket
//  demo.
//

import XCTest
@testable import TinkerRocketApp

final class MultiRocketWireTests: XCTestCase {

    // MARK: - Firmware stamps

    func testGitSha_isThePartBeforeDirtyBoardBenchAndDate() {
        XCTAssertEqual(FirmwareStamp.gitSha(of: "ee4fe786+20261019-1830"), "ee4fe786")
        XCTAssertEqual(FirmwareStamp.gitSha(of: "ee4fe786-dirty+20261019-1830"), "ee4fe786")
        XCTAssertEqual(FirmwareStamp.gitSha(of: "ee4fe786-dirty-v9-bench+20261019-1830"), "ee4fe786")
        XCTAssertEqual(FirmwareStamp.gitSha(of: "ee4fe786-m1+20261019-1830"), "ee4fe786")
        XCTAssertNil(FirmwareStamp.gitSha(of: ""))
        XCTAssertNil(FirmwareStamp.gitSha(of: "unknown"))
        XCTAssertNil(FirmwareStamp.gitSha(of: nil))
    }

    func testMismatchLine_onlyWhenCommitsDiffer() {
        let same: [FirmwareStamp.Unit] = [
            .init(label: "Base 1", version: "ee4fe786-v9+20261019-1830"),
            .init(label: "Booster", version: "ee4fe786-dirty-v9-bench+20261019-1900"),
            .init(label: "Dart", version: nil),
        ]
        XCTAssertNil(FirmwareStamp.mismatchLine(same), "dirty, board and bench suffixes are not a mismatch")

        let differ = same + [.init(label: "Pad Rocket", version: "ab12cd34-v7+20261001-0900")]
        // #2157, T10-S8: which units, and where; no commit. Booster's is a
        // developer's build, so nobody is called older (FirmwareMismatchTests
        // has the rest).
        XCTAssertEqual(FirmwareStamp.mismatchLine(differ),
                       "Firmware versions differ: Base 1, Booster, and Pad Rocket are not on the same release. "
                           + "Update them all in Settings › Firmware.")
    }

    func testIdentityLine_boardAndFirmware_neverWhenLastSeen() {
        var rec = KnownDevice(unitID: "aaa")
        XCTAssertNil(FirmwareStamp.identityLine(for: rec), "nothing known, nothing shown")

        let now = Date()
        rec.ocFirmware = "ee4fe786-v9+20261019-1830"
        rec.fcFirmware = "ee4fe786-v9+20261019-1830"
        rec.ocBoard = "v9"
        rec.fcBoard = "v9"
        rec.firmwareSeen = now.addingTimeInterval(-2 * 86_400)
        rec.lastSeen = rec.firmwareSeen
        // When it was last seen is the source line's to say, and only once the
        // rocket is lost (RocketSourceLineTests).
        XCTAssertEqual(FirmwareStamp.identityLine(for: rec), "Board v9 · fw ee4fe786")

        rec.fcFirmware = "ab12cd34-v9+20261001-0900"
        rec.ocBoard = nil   // unprovisioned OC: fall back to the image's board
        XCTAssertEqual(FirmwareStamp.identityLine(for: rec), "Board v9 · OC fw ee4fe786 / FC fw ab12cd34")
    }

    // MARK: - Transmit slots

    func testLtsReadback_hydratesTheBaseStationConfig() {
        let bs = BLEDevice(peripheral: nil, name: "TR-B-Test")
        bs.parseTelemetryData(#"{"type":"config","lf":915.0,"lsf":8,"lhd":true,"lts":true}"#
            .data(using: .utf8))
        XCTAssertEqual(bs.rocketConfig?.loraTxSlots, true)
        bs.parseTelemetryData(#"{"type":"config","lf":915.0,"lsf":8,"lhd":true,"lts":false}"#
            .data(using: .utf8))
        XCTAssertEqual(bs.rocketConfig?.loraTxSlots, false)
        bs.parseTelemetryData(#"{"type":"config","lf":915.0,"lsf":8,"lhd":true}"#.data(using: .utf8))
        XCTAssertNil(bs.rocketConfig?.loraTxSlots, "older firmware: unknown, so never sent the command")
    }

    /// Always on, with no switch (user 2026-12-28): a base station that reports
    /// them off is told to turn them on, once per connection.
    func testABaseStationWithItsSlotsOffIsTurnedOn() {
        let bs = BLEDevice(peripheral: nil, name: "TR-B-Test")
        var sent: [[UInt8]] = []
        bs.commandTap = { if $0 == 82 { sent.append([$0] + $1) } }
        func report(_ lts: String) {
            bs.parseTelemetryData(#"{"type":"config","lsf":8\#(lts)}"#.data(using: .utf8))
        }
        report("")
        report(#","lts":true"#)
        XCTAssertEqual(sent, [], "not to firmware from before them, nor where they are on")
        report(#","lts":false"#)
        XCTAssertEqual(sent, [[82, 1]], "BLE_BS_CMD_SET_TX_SLOTS — not 70, which is OTA_BEGIN")
        report(#","lts":false"#)
        XCTAssertEqual(sent.count, 1, "once: it did not take it")
        bs.onDisconnect()
        report(#","lts":false"#)
        XCTAssertEqual(sent.count, 2, "and again on the next connection")

        // Its name need not say what it is: its identity does, after its config.
        let unnamed = BLEDevice(peripheral: nil, name: "Unknown")
        unnamed.commandTap = { if $0 == 82 { sent.append([$0] + $1) } }
        unnamed.parseTelemetryData(#"{"type":"config","lsf":8,"lts":false}"#.data(using: .utf8))
        XCTAssertEqual(sent.count, 2)
        unnamed.parseTelemetryData(#"{"type":"config_identity","uid":"b5","un":"BS","nid":1,"dt":"B"}"#.data(using: .utf8))
        XCTAssertEqual(sent.count, 3)

        let rocket = BLEDevice(peripheral: nil, name: "TR-R-Test")
        rocket.commandTap = { cmd, _ in XCTAssertNotEqual(cmd, 82, "slots are the base station's to run") }
        rocket.parseTelemetryData(#"{"type":"config","lsf":8,"lts":false}"#.data(using: .utf8))
    }

    // MARK: - Demo: three rockets, wired into the fleet

    private func waitUntil(_ what: String, timeout: TimeInterval = 5,
                           _ predicate: () -> Bool) async throws {
        let deadline = Date().addingTimeInterval(timeout)
        while Date() < deadline {
            if predicate() { return }
            try await Task.sleep(nanoseconds: 10_000_000)
        }
        XCTFail("timed out waiting for \(what)")
    }

    @MainActor
    func testVirtualBaseStation_threeRocketsThreeFixes_focusAndSlots() async throws {
        let suite = "MultiRocketWireTests-\(UUID().uuidString)"
        let defaults = UserDefaults(suiteName: suite)!
        defer { defaults.removePersistentDomain(forName: suite) }
        let fleet = BLEFleet(knownDevices: KnownDeviceStore(defaults: defaults))
        fleet.startVirtualRocket()
        defer { fleet.disconnectAll() }
        let bs = try XCTUnwrap(fleet.devices.first)

        try await waitUntil("three relayed rockets") { bs.remoteRockets.count == 3 }
        XCTAssertEqual(bs.focusRocketID, 1, "the first rocket heard is the focus")
        XCTAssertTrue(bs.fleet === fleet, "adopt() wired the back-reference")

        try await waitUntil("a latched fix per rocket") {
            Set(fleet.lastValidRocketFixes.keys).isSuperset(of: [
                RocketKey(networkID: 7, rocketID: 1),
                RocketKey(networkID: 7, rocketID: 2),
                RocketKey(networkID: 7, rocketID: 3)])
        }
        // Hidden from the dashboard, a rocket keeps its pin.
        fleet.hiddenRocketKeys = [RocketKey(networkID: 7, rocketID: 3)]
        XCTAssertEqual(fleet.dashboardRockets.count, 2)
        let pins = MapView.rocketPins(for: fleet.scopedRockets, fixes: fleet.lastValidRocketFixes,
                                      focused: RocketKey(networkID: 7, rocketID: 1)) { _ in nil }
        XCTAssertEqual(pins.map(\.title).sorted(), ["Booster", "Dart", "Pad Rocket"])
        XCTAssertEqual(pins.filter(\.focused).map(\.title), ["Booster"])

        // The virtual base station has its slots on, and moves with its
        // rockets to another channel, like the firmware.
        XCTAssertEqual(bs.rocketConfig?.loraTxSlots, true)
        bs.sendLoRaHopDisabled(true)
        XCTAssertTrue(bs.autoApplyFrequency(920.5))
        XCTAssertEqual(bs.frequencyMove?.failed, false)
        try await waitUntil("the move") { bs.frequencyMove == nil }
        XCTAssertEqual(bs.rocketConfig?.loraFreqMHz, 920.5)
        XCTAssertEqual(bs.rocketConfig?.loraHopDisabled, true, "still a fixed channel")
    }
}
