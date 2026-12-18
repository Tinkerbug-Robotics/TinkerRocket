import XCTest
@testable import TinkerRocketApp

/// The GNSS page's Receiver section (GnssReadout). Android twin:
/// GnssReadoutTest, the same cases and words.
final class GnssReadoutTests: XCTestCase {

    private func rows(_ t: TelemetryData, receiver: String?) -> [String] {
        GnssReadout.receiverRows(t, receiver: receiver).map { "\($0.label): \($0.value)" }
    }

    func testWithAFixShowsTheCountAndGdop() {
        var t = TelemetryData()
        t.num_sats = 14
        t.gdop = 1.84
        XCTAssertEqual(rows(t, receiver: "mosaic-G5"),
                       ["Receiver: mosaic-G5", "In the fix: 14", "GDOP: 1.8"])
    }

    func testBeforeTheFirstFixShowsWhatItTracks() {
        var t = TelemetryData()
        t.num_sats = 0
        t.gnss_track = (42 << 8) | 7
        // The firmware zeroes GDOP without a fix: it is not shown.
        t.gdop = 0
        XCTAssertEqual(rows(t, receiver: "PX1105R"),
                       ["Receiver: PX1105R", "In the fix: 0", "Tracked: 7, strongest 42 dB-Hz"])
    }

    func testTrackingNothingNamesNoStrongestSignal() {
        var t = TelemetryData()
        t.gnss_track = 0
        XCTAssertEqual(rows(t, receiver: nil), ["In the fix: 0", "Tracked: 0"])
    }

    func testAnUnknownReceiverAndNoTrackingWordShowTheCountAlone() {
        var t = TelemetryData()
        t.num_sats = 9
        XCTAssertEqual(rows(t, receiver: ""), ["In the fix: 9"])
    }
}
