import XCTest
@testable import TinkerRocketApp

/// #1085 follow-up: the dashboard's "Blanks are not sensor failures" line is
/// for a frame that lost a Tier 1 field ("tr":1), not for one that lost only
/// attitude, IMU detail or diagnostics ("tr":2). A base station's relay of a
/// rocket with a fix is ~545 B against a 509 B window, so it trims the tail on
/// every frame: with "tr":1 for both, the advisory never came down.
/// Android twin: `DeviceSessionTrimAdvisoryTest`.
final class TrimAdvisoryTests: XCTestCase {

    private var now = Date(timeIntervalSince1970: 1_000_000)

    private func makeRocket() -> BLEDevice {
        let d = BLEDevice(peripheral: nil, name: "TR-R-Test")
        d.nowProvider = { [unowned self] in self.now }
        return d
    }

    private func frame(tr: Int?) -> Data {
        let flag = tr.map { #","tr":\#($0)"# } ?? ""
        return #"{"st":"READY","fs":16,"nsat":15\#(flag)}"#.data(using: .utf8)!
    }

    func testTailOnlyTrimStaysQuiet() {
        let r = makeRocket()
        r.parseTelemetryData(frame(tr: 2))
        XCTAssertTrue(r.telemetry.fields_trimmed)
        XCTAssertFalse(r.showTrimAdvisory)
    }

    func testTier1TrimShowsTheAdvisory() {
        let r = makeRocket()
        r.parseTelemetryData(frame(tr: 1))
        XCTAssertTrue(r.showTrimAdvisory)
    }

    func testWholeFrameShowsNothing() {
        let r = makeRocket()
        r.parseTelemetryData(frame(tr: nil))
        XCTAssertFalse(r.showTrimAdvisory)
    }

    /// Held 5 s past the last Tier 1 trim, then gone.
    func testTier1TrimHoldsFiveSeconds() {
        let r = makeRocket()
        r.parseTelemetryData(frame(tr: 1))
        // The stamp is the frame's wall-clock arrival; step the seam from it.
        now = Date()
        now = now.addingTimeInterval(4.5)
        XCTAssertTrue(r.showTrimAdvisory)
        now = now.addingTimeInterval(1.0)
        XCTAssertFalse(r.showTrimAdvisory)
    }
}
