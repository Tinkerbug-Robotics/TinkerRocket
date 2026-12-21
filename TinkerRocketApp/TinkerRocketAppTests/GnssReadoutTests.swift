import XCTest
@testable import TinkerRocketApp

/// The GNSS page's Receiver section (GnssReadout). Android twin:
/// GnssReadoutTest, the same cases and words.
final class GnssReadoutTests: XCTestCase {

    private func rows(_ t: TelemetryData, receiver: String?) -> [String] {
        GnssReadout.receiverRows(t, receiver: receiver).map { "\($0.label): \($0.value)" }
    }

    func testWithAFixShowsTheGdop() {
        var t = TelemetryData()
        t.num_sats = 14
        t.gdop = 1.84
        XCTAssertEqual(rows(t, receiver: "mosaic-G5"),
                       ["Receiver: mosaic-G5", "GDOP: 1.8"])
    }

    func testBeforeTheFirstFixShowsWhatItTracks() {
        var t = TelemetryData()
        t.num_sats = 0
        t.gnss_track = (42 << 8) | 7
        // The firmware zeroes GDOP without a fix: it is not shown.
        t.gdop = 0
        XCTAssertEqual(rows(t, receiver: "PX1105R"),
                       ["Receiver: PX1105R", "Tracked: 7, strongest 42 dB-Hz"])
    }

    func testTrackingNothingNamesNoStrongestSignal() {
        var t = TelemetryData()
        t.gnss_track = 0
        XCTAssertEqual(rows(t, receiver: nil), ["Tracked: 0"])
    }

    func testTheSatellitesInTheReceiversOwnFixAreNotARow() {
        var t = TelemetryData()
        t.num_sats = 9
        XCTAssertEqual(rows(t, receiver: ""), [])
    }

    // MARK: - Navigation Filter (0xD5)

    private func nav(flags: UInt8 = RawNavStatus.flagRunning | RawNavStatus.flagAided,
                     pr: Double? = 1.31, rr: Double? = 0.052) -> RawNavStatus {
        RawNavStatus(timeUs: 1, flags: flags, usedRanges: 14, refusedRanges: 2,
                     usedDopplers: 15, refusedDopplers: 0,
                     positionSigmaM: 0.84, velocitySigmaMps: 0.052, headingSigmaDeg: 1.23,
                     rangeResidualM: pr, dopplerResidualMps: rr)
    }

    private func navRows(_ s: RawNavStatus) -> [String] {
        GnssReadout.navFilterRows(s).map { "\($0.label): \($0.value)" }
    }

    func testTheNavigationFilterSaysWhatGnssDoesToTheState() {
        XCTAssertEqual(navRows(nav()), [
            "Ranges: 14 fused, 2 refused", "Range residual RMS: 1.31 m",
            "Dopplers: 15 fused", "Doppler residual RMS: 0.052 m/s",
            "Position: ±0.84 m", "Velocity: ±0.052 m/s", "Heading: ±1.2°",
        ])
    }

    func testWithNoRecentEpochItSaysSoAndKeepsTheSigmas() {
        XCTAssertEqual(navRows(nav(flags: RawNavStatus.flagRunning)), [
            "GNSS: no epoch in the last 2 s", "Position: ±0.84 m", "Velocity: ±0.052 m/s", "Heading: ±1.2°",
        ])
    }

    func testAnUnsetHeadingAndNoResidualsAreSaid() {
        let rows = navRows(nav(flags: RawNavStatus.flagRunning | RawNavStatus.flagAided
                                   | RawNavStatus.flagHeadingUnset, pr: nil, rr: nil))
        XCTAssertEqual(rows[1], "Range residual RMS: none fused")
        XCTAssertEqual(rows[3], "Doppler residual RMS: none fused")
        XCTAssertEqual(rows.last, "Heading: not set yet")
    }

    func testAStoppedFilterIsOneRow() {
        XCTAssertEqual(navRows(nav(flags: 0)), ["Filter: not running"])
    }

    /// The 0xD5 golden through the device: every field the sidecar records.
    func testTheGoldenFrameReachesTheDevice() {
        let rel = "fileops/rawnav_0xD5_20.bin"
        let side = WireFixtures.sidecar(rel)
        let frame = WireFixtures.data(rel)
        XCTAssertEqual(frame.count, 21)
        XCTAssertEqual(frame.first, RawNavStatus.marker)
        let device = BLEDevice(peripheral: nil, name: "TR-R-Test")
        device.handleFileOpsFrame(frame)
        guard let s = device.rawNavStatus else { return XCTFail("no status") }
        XCTAssertEqual(Int(s.timeUs), side.int("time_us"))
        XCTAssertEqual(Int(s.flags), side.int("flags"))
        XCTAssertTrue(s.running && s.aided && !s.headingUnset)
        XCTAssertEqual(s.usedRanges, side.int("used_pr"))
        XCTAssertEqual(s.refusedRanges, side.int("rejected_pr"))
        XCTAssertEqual(s.usedDopplers, side.int("used_rr"))
        XCTAssertEqual(s.refusedDopplers, side.int("rejected_rr"))
        XCTAssertEqual(s.positionSigmaM, Double(side.int("pos_sigma_cm")) / 100, accuracy: 1e-9)
        XCTAssertEqual(s.velocitySigmaMps, Double(side.int("vel_sigma_mmps")) / 1000, accuracy: 1e-9)
        XCTAssertEqual(s.headingSigmaDeg, Double(side.int("hdg_sigma_cdeg")) / 100, accuracy: 1e-9)
        XCTAssertEqual(s.rangeResidualM ?? -1, Double(side.int("pr_resid_cm")) / 100, accuracy: 1e-9)
        XCTAssertEqual(side.int("rr_resid_mmps"), Int(RawNavStatus.noResidual))
        XCTAssertNil(s.dopplerResidualMps)
        // a cut frame is dropped
        let fresh = BLEDevice(peripheral: nil, name: "TR-R-Test")
        fresh.handleFileOpsFrame(frame.dropLast())
        XCTAssertNil(fresh.rawNavStatus)
    }
}
