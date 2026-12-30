import XCTest
@testable import TinkerRocketApp

/// The lines that say two units run different firmware: which unit to update,
/// and where (#2157, `T10-S8`), against the cases both apps share
/// (tests_cpp/fixtures/app_behavior/firmware_mismatch.json; the Android suite
/// runs the same file, FirmwareMismatchTest.kt).
@MainActor
final class FirmwareMismatchTests: XCTestCase {

    private struct File: Decodable {
        struct Unit: Decodable { let label: String; let version, rocket: String? }
        struct Mismatch: Decodable { let name: String; let units: [Unit]; let expect: String? }
        struct Unread: Decodable { let count: Int; let expect: String }
        let `where`: String
        let mismatch: [Mismatch]
        let unreadPackets: [Unread]
    }

    private func file() throws -> File {
        var url = URL(fileURLWithPath: #filePath)
        for _ in 0..<3 { url.deleteLastPathComponent() }   // this file, TinkerRocketAppTests, TinkerRocketApp
        url.appendPathComponent("tests_cpp/fixtures/app_behavior/firmware_mismatch.json")
        return try JSONDecoder().decode(File.self, from: Data(contentsOf: url))
    }

    func testTheLineSaysWhichUnitToUpdateAndWhere() throws {
        let cases = try file().mismatch
        XCTAssertGreaterThanOrEqual(cases.count, 16, "the file lost its cases")
        for c in cases {
            let units = c.units.map { FirmwareStamp.Unit(label: $0.label, version: $0.version, rocket: $0.rocket) }
            let got = FirmwareStamp.mismatchLine(units)
            XCTAssertEqual(got, c.expect, c.name)
            // No commit in the line, and always the place.
            guard let got else { continue }
            XCTAssertTrue(got.hasSuffix(" in \(FirmwareStamp.whereToUpdate)."), got)
            for sha in units.compactMap({ FirmwareStamp.gitSha(of: $0.version) }) {
                XCTAssertFalse(got.contains(sha), "\(sha) in: \(got)")
            }
        }
    }

    func testPacketsThatCouldNotBeRead() throws {
        let cases = try file().unreadPackets
        XCTAssertGreaterThanOrEqual(cases.count, 2, "the file lost its cases")
        for c in cases { XCTAssertEqual(FirmwareStamp.unreadPacketsLine(c.count), c.expect) }
    }

    func testThePlaceIsTheOneThePinnedRowsName() throws {
        XCTAssertEqual(FirmwareStamp.whereToUpdate, try file().where)
    }

    /// A rocket on a direct link whose two computers differ is one rocket to
    /// fix, not two units on different releases.
    func testADirectRocketsOwnTwoComputers() {
        let suite = "FirmwareMismatchTests-\(UUID().uuidString)"
        defer { UserDefaults.standard.removePersistentDomain(forName: suite) }
        let known = KnownDeviceStore(defaults: UserDefaults(suiteName: suite)!)
        let rocket = BLEDevice(peripheral: nil, name: "TR-R-Dart")
        rocket.networkID = 5
        rocket.rocketID = 1
        rocket.isConnected = true
        rocket.firmwareVersion = "ee4fe786-m3+20261019-1832"
        rocket.fcFirmwareVersion = "ab12cd34-m3+20261001-0900"
        let subjects = RocketRoster.build(devices: [rocket], knownDevices: known)
        XCTAssertEqual(subjects.count, 1)
        let units = FirmwareMismatch.units(baseStation: nil, rockets: subjects, knownDevices: known)
        XCTAssertEqual(units.map(\.rocket), ["TR-R-Dart", "TR-R-Dart"])
        XCTAssertEqual(FirmwareStamp.mismatchLine(units),
                       "Firmware versions differ inside TR-R-Dart: run its firmware update again in "
                           + "Settings › Firmware.")
    }
}
