import XCTest
@testable import TinkerRocketApp

/// The OTA timing contract, checked two ways.
///
/// `testEveryRelayCrossingStageIsStretchedOnTheFCPath` is the one that matters:
/// it states the property the numbers have to satisfy rather than the numbers
/// themselves, so it catches a NEW stage added without an FC window as well as
/// the bug it was written for. Bench 2026-07-28 found `finish` flat at 15 s on
/// both paths — it expired while a live 591.7 kB FC flash was still running, so
/// the app declared failure on a transfer that then succeeded (#627). A plain
/// Swift↔Kotlin diff would NOT have caught that: both platforms said 15 s and
/// agreed with each other.
///
/// `testMatchesTheSharedFixture` is the anti-drift half — the Kotlin suite
/// asserts the same file, so changing one platform's table without the other
/// fails that platform's build.
final class OTATimeoutsTests: XCTestCase {

    /// tests_cpp/fixtures/app_behavior/, located the same way WireFixtures
    /// finds the wire corpus (#filePath — no bundle folder reference needed).
    private static let fixtureURL: URL = {
        var url = URL(fileURLWithPath: #filePath)
        url.deleteLastPathComponent()   // OTATimeoutsTests.swift
        url.deleteLastPathComponent()   // TinkerRocketAppTests
        url.deleteLastPathComponent()   // TinkerRocketApp
        return url.appendingPathComponent("tests_cpp/fixtures/app_behavior/ota_timeouts.json")
    }()

    func testEveryRelayCrossingStageIsStretchedOnTheFCPath() {
        for stage in OTAStage.allCases {
            let local = OTATimeouts.seconds(stage, targetIsFC: false)
            let fc = OTATimeouts.seconds(stage, targetIsFC: true)
            if stage.crossesRelay {
                XCTAssertGreaterThan(
                    fc, local,
                    "\(stage.rawValue) waits on the FC over the relay, so the FC "
                    + "window must exceed the local one (was fc=\(fc) local=\(local))")
            } else {
                XCTAssertEqual(
                    local, fc,
                    "\(stage.rawValue) is a local link event — the relay plays no "
                    + "part, so both paths must wait the same")
            }
        }
    }

    func testMatchesTheSharedFixture() throws {
        let data = try Data(contentsOf: Self.fixtureURL)
        let json = try XCTUnwrap(
            try JSONSerialization.jsonObject(with: data) as? [String: Any])
        let stages = try XCTUnwrap(json["stages"] as? [[String: Any]])

        XCTAssertEqual(stages.count, OTAStage.allCases.count,
                       "fixture lists \(stages.count) stages but Swift has "
                       + "\(OTAStage.allCases.count)")

        for entry in stages {
            let name = try XCTUnwrap(entry["name"] as? String)
            let stage = try XCTUnwrap(OTAStage(rawValue: name),
                                      "fixture stage '\(name)' has no Swift OTAStage")
            XCTAssertEqual(entry["crossesRelay"] as? Bool, stage.crossesRelay,
                           "\(name) crossesRelay disagrees with the fixture")
            XCTAssertEqual(try XCTUnwrap(entry["localMs"] as? Double) / 1000.0,
                           OTATimeouts.seconds(stage, targetIsFC: false),
                           "\(name) local window disagrees with the fixture")
            XCTAssertEqual(try XCTUnwrap(entry["fcMs"] as? Double) / 1000.0,
                           OTATimeouts.seconds(stage, targetIsFC: true),
                           "\(name) FC window disagrees with the fixture")
        }

        XCTAssertEqual(try XCTUnwrap(json["pollMs"] as? Double) / 1000.0,
                       OTATimeouts.pollSeconds)
        XCTAssertEqual(try XCTUnwrap(json["fcRelayMaxBytesPerSec"] as? Double),
                       OTATimeouts.fcRelayMaxBytesPerSec,
                       "#627 relay cap disagrees with the fixture")
    }

    /// The FC begin window grows with the image, as the fixture states it.
    /// Bench 2026-12-19: a 3,082,656 B image's erase and hand-over took 14.2 s
    /// of the flat 20 s window, and two tries of it ran out of it.
    func testFcBeginWindowMatchesTheSharedFixture() throws {
        let data = try Data(contentsOf: Self.fixtureURL)
        let json = try XCTUnwrap(
            try JSONSerialization.jsonObject(with: data) as? [String: Any])
        let fcBegin = try XCTUnwrap(json["fcBegin"] as? [String: Any])
        XCTAssertEqual(try XCTUnwrap(fcBegin["baseMs"] as? Double) / 1000.0,
                       OTATimeouts.fcBeginBaseSeconds)
        XCTAssertEqual(try XCTUnwrap(fcBegin["perBlockMs"] as? Double) / 1000.0,
                       OTATimeouts.fcBeginSecondsPerBlock)
        XCTAssertEqual(try XCTUnwrap(fcBegin["blockBytes"] as? Int),
                       OTATimeouts.fcEraseBlockBytes)
        let cases = try XCTUnwrap(fcBegin["cases"] as? [[String: Any]])
        XCTAssertFalse(cases.isEmpty)
        for c in cases {
            let fc = try XCTUnwrap(c["targetIsFc"] as? Bool)
            let bytes = try XCTUnwrap(c["imageBytes"] as? Int)
            XCTAssertEqual(OTATimeouts.beginSeconds(targetIsFC: fc, imageBytes: bytes),
                           try XCTUnwrap(c["ms"] as? Double) / 1000.0,
                           "begin window for \(bytes) B (fc=\(fc))")
        }
    }

    func testFcBeginWindowNeverDropsBelowTheFloorAndGrowsWithTheImage() {
        let floor = OTATimeouts.seconds(.begin, targetIsFC: true)
        var last = 0.0
        for bytes in stride(from: 64, through: 3 * 1_048_576, by: 4096) {
            let s = OTATimeouts.beginSeconds(targetIsFC: true, imageBytes: bytes)
            XCTAssertGreaterThanOrEqual(s, floor)
            XCTAssertGreaterThanOrEqual(s, last, "the window must not shrink as the image grows")
            last = s
        }
        // The measured image: 14.2 s to ready, so the window must clear it
        // with room for a slower erase.
        XCTAssertGreaterThanOrEqual(
            OTATimeouts.beginSeconds(targetIsFC: true, imageBytes: 3_082_656), 2 * 14.2)
        // A local OTA erases as written: its window does not move.
        XCTAssertEqual(OTATimeouts.beginSeconds(targetIsFC: false, imageBytes: 3_082_656),
                       OTATimeouts.seconds(.begin, targetIsFC: false))
    }

    func testFCRelayPacerHoldsTheCapAndCreditsElapsedTime() {
        let rate = OTATimeouts.fcRelayMaxBytesPerSec
        let oneSecond = Int(rate)

        // One second's worth of bytes, no time spent yet → wait the full second.
        XCTAssertEqual(
            OTATimeouts.fcRelayPaceDelay(bytesSent: oneSecond, elapsed: 0), 1.0,
            accuracy: 0.001)

        // Same bytes, but the writes already took 0.4 s — credit that rather
        // than adding to it, or the effective rate drifts under the cap.
        XCTAssertEqual(
            OTATimeouts.fcRelayPaceDelay(bytesSent: oneSecond, elapsed: 0.4), 0.6,
            accuracy: 0.001)

        // Already slower than the cap → never wait, never go backwards.
        XCTAssertEqual(
            OTATimeouts.fcRelayPaceDelay(bytesSent: oneSecond, elapsed: 1.0), 0)
        XCTAssertEqual(
            OTATimeouts.fcRelayPaceDelay(bytesSent: oneSecond, elapsed: 5.0), 0)

        // The cap has to stay under what the OC can drain, and the bench
        // measured where that is (#811, 2026-09-10, 647,472 B over the relay):
        //
        //   12 KB/s  53.0 s  qdepth peak 2                 clean
        //   20 KB/s  31.3 s  qdepth peak 3                 clean   <- shipped
        //   30 KB/s  20.7 s  qdepth 13 at startup only     clean
        //   40 KB/s  15.2 s  qdepth 16 sustained, 4 ACL alloc failures
        //
        // Lower bound: the rate iOS was already proven to run at, so this can
        // never regress below something known to work. Upper bound: where the
        // OC's 16-frame feed queue saturates and NimBLE starts failing ACL
        // allocations — the #627 wedge, reproduced deliberately at 40.
        XCTAssertTrue((11_000...30_000).contains(rate),
                      "cap must stay between iOS's proven-good rate and the measured "
                      + "point where the OC's feed queue saturates, was \(rate) B/s")
    }
}
