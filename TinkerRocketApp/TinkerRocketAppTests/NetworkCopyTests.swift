import XCTest
@testable import TinkerRocketApp

/// The network-ID words (NetworkCopy): the base station's drop line on the
/// dashboard's Signal card and the footer of Settings ▸ Network.
///
/// 2026-12-11: a rocket on network ID 153 and a base station on 240. The line
/// said only "Network ID mismatch … Check Settings ▸ Network", and the fix sat
/// under the last LoRa section, so it now names the ID the base station hears
/// ("nidh"), its own, and the fix. The words are pinned verbatim here and in
/// Android NetidDropsLineTest: change both or neither.
final class NetworkCopyTests: XCTestCase {

    private func line(_ drops: Int?, heard: Int? = nil, baseID: Int = 0, appID: Int = 0,
                      trackingHealthy: Bool = false) -> (text: String, warn: Bool)? {
        NetworkCopy.dropLine(drops: drops, heard: heard, baseID: baseID, appID: appID,
                             trackingHealthy: trackingHealthy)
    }

    func testNothingDropped_NoLine() {
        XCTAssertNil(line(nil))
        XCTAssertNil(line(0, heard: 153, baseID: 240, appID: 240))
    }

    func testWhileTracking_ItIsInformation() throws {
        let l = try XCTUnwrap(line(4, trackingHealthy: true))
        XCTAssertFalse(l.warn)
        XCTAssertEqual(l.text, "Hearing 4 packets from other networks. Normal if another pair is nearby.")
    }

    func testWhileTracking_ItNamesTheNetworkItHears() throws {
        let l = try XCTUnwrap(line(1, heard: 77, baseID: 240, appID: 240, trackingHealthy: true))
        XCTAssertFalse(l.warn)
        XCTAssertEqual(l.text, "Hearing 1 packet from network ID 77. Normal if another pair is nearby.")
    }

    /// The 2026-12-11 bench, with the base station on the app's network.
    func testTheRocketIsOffTheNetwork_ConnectToIt() throws {
        let l = try XCTUnwrap(line(37, heard: 153, baseID: 240, appID: 240))
        XCTAssertTrue(l.warn)
        XCTAssertEqual(l.text,
            "Network ID mismatch: this base station is on ID 240 and dropped 37 packets from ID 153. "
            + "Connect to that rocket and tap \"Set device to …\" in its Settings ▸ Network, "
            + "or tap \"Move all devices to ID 240\" in My Devices.")
    }

    /// The same bench the other way round: the base station is the stray.
    func testTheBaseStationIsOffTheNetwork_MoveIt() throws {
        let l = try XCTUnwrap(line(37, heard: 153, baseID: 240, appID: 153))
        XCTAssertTrue(l.warn)
        XCTAssertEqual(l.text,
            "Network ID mismatch: this base station is on ID 240 and dropped 37 packets from ID 153. "
            + "To move this base station to ID 153, tap \"Set device to …\" in Settings ▸ Network, "
            + "or tap \"Move all devices to ID 153\" in My Devices.")
    }

    /// Older base station firmware sends the count without the ID.
    func testOlderFirmware_NoHeardID() throws {
        let l = try XCTUnwrap(line(4, baseID: 240, appID: 240))
        XCTAssertTrue(l.warn)
        XCTAssertEqual(l.text,
            "Network ID mismatch: 4 packets dropped. "
            + "Connect to the rocket and tap \"Set device to …\" in its Settings ▸ Network, "
            + "or tap \"Move all devices to ID 240\" in My Devices.")
    }

    /// No identity readback yet: say what it heard, not a guessed own ID.
    func testOwnIDNotReadYet() throws {
        let l = try XCTUnwrap(line(2, heard: 0, baseID: 0, appID: 240))
        XCTAssertEqual(l.text,
            "Network ID mismatch: this base station dropped 2 packets from ID 0. "
            + "Connect to that rocket and tap \"Set device to …\" in its Settings ▸ Network, "
            + "or tap \"Move all devices to ID 240\" in My Devices.")
    }

    func testNoAppNetwork_PointsAtMyDevices() throws {
        let l = try XCTUnwrap(line(5, heard: 153, baseID: 240, appID: 0))
        XCTAssertEqual(l.text,
            "Network ID mismatch: this base station is on ID 240 and dropped 5 packets from ID 153. "
            + "Give all your devices one network in My Devices.")
    }

    func testSettingsFooter_SameWordsAsAndroid() {
        XCTAssertEqual(NetworkCopy.settingsFooter(mismatch: true),
            "This device is on a different network ID and can't hear your other devices. "
            + "Tap \"Set device to …\" to move it to your network.")
        XCTAssertEqual(NetworkCopy.settingsFooter(mismatch: false),
            "Devices only hear each other on the same network ID. Rename your network in My Devices.")
    }

    // MARK: - Where Settings puts the section

    /// SettingsView.swift, read as text: SwiftUI gives a test no section order
    /// to inspect, so this pins the placement in the source instead.
    private func settingsSource() throws -> String {
        var url = URL(fileURLWithPath: #filePath)
        url.deleteLastPathComponent()   // NetworkCopyTests.swift
        url.deleteLastPathComponent()   // TinkerRocketAppTests
        url.appendPathComponent("TinkerRocketApp/Views/SettingsView.swift")
        return try String(contentsOf: url, encoding: .utf8)
    }

    /// The body of `private var <name>: some View { … }`, up to the next
    /// declaration at the same indent.
    private func body(of name: String, in src: String) throws -> Substring {
        let start = try XCTUnwrap(src.range(of: "private var \(name): some View {"), name)
        let rest = src[start.upperBound...]
        let end = rest.range(of: "\n    // MARK:")?.lowerBound
            ?? rest.range(of: "\n    private ")?.lowerBound
            ?? rest.endIndex
        let next = rest.range(of: "\n    @ViewBuilder")?.lowerBound ?? rest.endIndex
        return rest[..<min(end, next)]
    }

    private func assertOrder(_ parts: [String], in text: Substring, _ what: String,
                             file: StaticString = #filePath, line: UInt = #line) throws {
        var from = text.startIndex
        for p in parts {
            let r = try XCTUnwrap(text.range(of: p, range: from..<text.endIndex),
                                  "\(what): \(p) missing or out of order", file: file, line: line)
            from = r.upperBound
        }
    }

    /// Base station: Region, then Network, then Link Mode and the rest.
    func testBaseStation_NetworkFollowsTheRegion() throws {
        let lora = try body(of: "loRaSections", in: try settingsSource())
        try assertOrder(["LoraRegionSection(device: device)", "networkSection",
                         "Section(header: Text(\"Link Mode\")", "Section(header: Text(\"LoRa TX Power\")"],
                        in: lora, "loRaSections")
    }

    /// Rocket: the Radio switch, Region, then Network.
    func testRocket_NetworkFollowsTheRegion() throws {
        let radio = try body(of: "radioSection", in: try settingsSource())
        try assertOrder(["Toggle(\"LoRa Telemetry\"", "LoraRegionSection(device: device)",
                         "networkSection"], in: radio, "radioSection")
    }

    /// One Network section per layout: nothing else places it any more.
    func testNetworkSectionIsPlacedOnlyWithTheRadio() throws {
        let src = try settingsSource()
        let uses = src.components(separatedBy: "\n").filter {
            let t = $0.trimmingCharacters(in: .whitespaces)
            return t == "networkSection" || t.hasPrefix("if !offline { networkSection")
        }
        XCTAssertEqual(uses.count, 2, "networkSection belongs in loRaSections and radioSection only")
    }
}
