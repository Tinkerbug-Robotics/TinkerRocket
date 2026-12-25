import XCTest
@testable import TinkerRocketApp

/// The GNSS page's satellites: the 0xD3 record against the golden the C++
/// emitter wrote from the real GNSSSatData, the minute of history the bars
/// draw (strongest first, a satellite that drops reading 0 until its window
/// empties), and what the page says around them. Android twin:
/// GnssSatReportTest.
@MainActor
final class GnssSatReportTests: XCTestCase {

    private let fixture = "fileops/gnsssat_0xD3_34.bin"

    // MARK: - The wire

    func testDecodesEveryFieldOfTheGolden() throws {
        let side = WireFixtures.sidecar(fixture)
        let frame = [UInt8](WireFixtures.data(fixture))
        XCTAssertEqual(frame.count, 35)
        XCTAssertEqual(frame.first, GnssSatReport.marker)
        let r = try XCTUnwrap(GnssSatReport.decode(Array(frame.dropFirst())))
        XCTAssertEqual(Int(r.timeUs), side.int("time_us"))
        XCTAssertEqual(Int(r.itowMs), side.int("itow_ms"))
        XCTAssertEqual(r.numSvs, side.int("num_svs"))
        XCTAssertEqual(r.sats.count, side.int("num_blocks"))
        XCTAssertEqual(Int(r.sats[0].gnssId), side.int("sat0_gnss_id"))
        XCTAssertEqual(Int(r.sats[0].svId), side.int("sat0_sv_id"))
        XCTAssertEqual(r.sats[0].cnoDbHz, side.int("sat0_cno"))
        XCTAssertEqual(r.sats[0].elevationDeg, side.int("sat0_elev"))
        XCTAssertEqual(r.sats[0].azimuthDeg, side.int("sat0_azim_2deg") * 2)
        XCTAssertEqual(Int(r.sats[0].flags), side.int("sat0_flags"))
        XCTAssertTrue(r.sats[0].usedInFix)
        XCTAssertEqual(r.sats[0].label, "G12")
        XCTAssertEqual(r.sats[1].elevationDeg, side.int("sat1_elev"))   // below the horizon
        XCTAssertEqual(Int(r.sats[1].flags), side.int("sat1_flags"))
        XCTAssertFalse(r.sats[1].usedInFix)
        XCTAssertEqual(r.sats[2].azimuthDeg, side.int("sat2_azim_2deg") * 2)
        // a GLONASS the raw receiver could not place
        XCTAssertEqual(Int(r.sats[3].gnssId), side.int("sat3_gnss_id"))
        XCTAssertEqual(r.sats[3].constellation, .glonass)
        XCTAssertEqual(side.int("sat3_elev"), -128)
        XCTAssertEqual(side.int("sat3_azim_2deg"), 255)
        XCTAssertNil(r.sats[3].elevationDeg)
        XCTAssertNil(r.sats[3].azimuthDeg)
        XCTAssertEqual(r.sats[3].label, "R05")
    }

    func testRefusesWhatIsNotAWholeRecord() {
        let p = Array([UInt8](WireFixtures.data(fixture)).dropFirst())
        XCTAssertNil(GnssSatReport.decode(Array(p.dropLast())))     // its last entry cut
        XCTAssertNil(GnssSatReport.decode(Array(p.prefix(9))))      // not even the header
        var tooMany = p
        tooMany[9] = 33
        XCTAssertNil(GnssSatReport.decode(tooMany))
        // the header alone is a record with nothing tracked
        var none = Array(p.prefix(10))
        none[9] = 0
        XCTAssertEqual(GnssSatReport.decode(none)?.sats, [])
    }

    func testTheDeviceKeepsTheFramesAndForgetsThemOnDisconnect() {
        let device = BLEDevice(peripheral: nil, name: "TR-R-Test")
        XCTAssertFalse(device.gnssSignals.hasReport)
        device.handleFileOpsFrame(WireFixtures.data(fixture))
        XCTAssertTrue(device.gnssSignals.hasReport)
        XCTAssertEqual(device.gnssSignals.rows.map(\.label), ["G12", "E07", "C23", "R05"])
        // a cut frame is dropped, the history kept
        device.handleFileOpsFrame(WireFixtures.data(fixture).dropLast())
        XCTAssertEqual(device.gnssSignals.rows.count, 4)
    }

    // MARK: - The minute of history

    private func report(_ sats: [(UInt8, UInt8, Int)], numSvs: Int = 20) -> GnssSatReport {
        GnssSatReport(timeUs: 0, itowMs: 0, numSvs: numSvs,
                      sats: sats.map { GnssSatReport.Sat(gnssId: $0.0, svId: $0.1, cnoDbHz: $0.2,
                                                         elevationDeg: nil, azimuthDeg: nil, flags: 0) })
    }

    /// The row shows the angle the latest record that placed the satellite
    /// gave: an unplaced record (no ephemeris yet) keeps the last one.
    func testTheRowKeepsTheLatestElevation() {
        func sat(_ cno: Int, _ elev: Int?) -> GnssSatReport {
            GnssSatReport(timeUs: 0, itowMs: 0, numSvs: 1,
                          sats: [GnssSatReport.Sat(gnssId: 0, svId: 12, cnoDbHz: cno, elevationDeg: elev,
                                                   azimuthDeg: nil, flags: 0)])
        }
        var h = GnssSignalHistory()
        h.add(sat(40, nil), at: 100)
        XCTAssertNil(h.rows.first?.elevationDeg)
        h.add(sat(41, 34), at: 101)
        XCTAssertEqual(h.rows.first?.elevationDeg, 34)
        h.add(sat(42, nil), at: 102)
        XCTAssertEqual(h.rows.first?.elevationDeg, 34)
        h.add(sat(42, 35), at: 103)
        XCTAssertEqual(h.rows.first?.elevationDeg, 35)
    }

    func testStrongestFirstThenByConstellation() {
        var h = GnssSignalHistory()
        h.add(report([(6, 5, 40), (0, 12, 44), (2, 7, 40), (0, 3, 40), (3, 23, 31)]), at: 100)
        // equal ones: GPS, Galileo, BeiDou, GLONASS
        XCTAssertEqual(h.rows.map(\.label), ["G12", "G03", "E07", "R05", "C23"])
        XCTAssertEqual(h.constellations, [.gps, .galileo, .beidou, .glonass])
        XCTAssertEqual(h.trackedNow, 5)
        XCTAssertEqual(h.latestNumSvs, 20)
    }

    func testADroppedSatelliteReadsZeroUntilItsMinuteHasNoSignal() {
        var h = GnssSignalHistory()
        h.add(report([(0, 12, 44), (0, 3, 30)]), at: 100)
        h.add(report([(0, 12, 45)]), at: 101)
        let g03 = try! XCTUnwrap(h.rows.first { $0.label == "G03" })
        XCTAssertEqual(g03.cno, 0)
        XCTAssertEqual(g03.trace.map(\.cno), [30, 0])
        XCTAssertEqual(h.rows.last?.label, "G03")   // sorted below the tracked
        XCTAssertEqual(h.trackedNow, 1)
        // still on the page at the ranking 60 s on (its 30 is in the window);
        // its row holds once the 30 leaves, until the next ranking drops it
        h.add(report([(0, 12, 45)]), at: 160)
        XCTAssertNotNil(h.rows.first { $0.label == "G03" })
        h.add(report([(0, 12, 45)]), at: 160.5)
        XCTAssertEqual(h.rows.map(\.label), ["G12", "G03"])
        XCTAssertEqual(h.rows.last?.trace.map(\.cno), [0, 0, 0])
        h.add(report([(0, 12, 45)]), at: 220)
        XCTAssertNil(h.rows.first { $0.label == "G03" })
        // the window holds a minute of G12
        let g12 = try! XCTUnwrap(h.rows.first { $0.label == "G12" })
        XCTAssertEqual(g12.trace.first?.t, 160)
        XCTAssertEqual(g12.trace.count, 3)
    }

    func testTheOrderHoldsForAMinuteThenRanksByTheMinute() {
        var h = GnssSignalHistory()
        h.add(report([(0, 12, 44), (0, 3, 40), (2, 7, 35)]), at: 100)
        XCTAssertEqual(h.rows.map(\.label), ["G12", "G03", "E07"])
        // E07 overtakes both and a new G05 comes: the order holds, G05 below
        h.add(report([(0, 12, 41), (0, 3, 40), (2, 7, 47), (0, 5, 46)]), at: 101)
        XCTAssertEqual(h.rows.map(\.label), ["G12", "G03", "E07", "G05"])
        XCTAssertEqual(h.rows.map(\.cno), [41, 40, 47, 46])   // the bars are live
        for t in stride(from: 102.0, to: 160, by: 1) {
            h.add(report([(0, 12, 41), (0, 3, 40), (2, 7, 47), (0, 5, 46)]), at: t)
        }
        XCTAssertEqual(h.rows.map(\.label), ["G12", "G03", "E07", "G05"])
        // a minute after the last ranking: strongest over the minute first
        h.add(report([(0, 12, 41), (0, 3, 40), (2, 7, 47), (0, 5, 46)]), at: 160)
        XCTAssertEqual(h.rows.map(\.label), ["E07", "G05", "G12", "G03"])
    }

    func testTheRankingGoesByTheMinuteNotTheLatestRecord() {
        var h = GnssSignalHistory()
        h.add(report([(0, 12, 45), (0, 3, 30)]), at: 100)
        for t in stride(from: 101.0, to: 160, by: 1) {
            h.add(report([(0, 12, 45), (0, 3, 30)]), at: t)
        }
        // one record with the order reversed: the minute still puts G12 first
        h.add(report([(0, 12, 20), (0, 3, 40)]), at: 160)
        XCTAssertEqual(h.rows.map(\.label), ["G12", "G03"])
    }

    func testLiveForFiveSecondsAfterTheLastRecord() {
        var h = GnssSignalHistory()
        XCTAssertFalse(h.isLive(now: 0))
        h.add(report([(0, 1, 40)]), at: 100)
        XCTAssertTrue(h.isLive(now: 105))
        XCTAssertFalse(h.isLive(now: 105.1))
    }

    // MARK: - The page's words and the bars' geometry

    func testThePageSaysWhatItHas() {
        var h = GnssSignalHistory()
        XCTAssertEqual(GnssReadout.satellitesHeader(h), "Satellites")
        XCTAssertEqual(GnssReadout.noSurveyText, "This board's receiver runs no raw-GNSS filter.")
        XCTAssertEqual(GnssReadout.satellitesWaitingText(hasReport: false), "No satellite report from the board yet.")
        XCTAssertNil(GnssReadout.satellitesStaleText(h, now: 50))
        h.add(report([(0, 12, 44), (2, 7, 38)]), at: 100)
        XCTAssertEqual(GnssReadout.satellitesHeader(h), "Satellites: 2")
        XCTAssertNil(GnssReadout.satellitesStaleText(h, now: 103))
        XCTAssertEqual(GnssReadout.satellitesStaleText(h, now: 112.4), "Last report 12 s ago.")
        XCTAssertEqual(GnssReadout.satellitesWaitingText(hasReport: true), "No satellite has a signal.")
    }

    func testTheBandsSplitOnceTheL5BandComes() {
        var l5 = GnssSignalHistory()
        XCTAssertFalse(GnssReadout.showsBands(l5: l5))
        XCTAssertEqual(GnssReadout.satellitesHeader(l5, title: GnssReadout.l5BandTitle), "L5 Band")
        l5.add(report([(0, 12, 40), (2, 7, 37), (3, 30, 0)]), at: 100)
        XCTAssertTrue(GnssReadout.showsBands(l5: l5))
        XCTAssertEqual(GnssReadout.satellitesHeader(l5, title: GnssReadout.l5BandTitle), "L5 Band: 2 Satellites")
        var l1 = GnssSignalHistory()
        l1.add(report([(0, 12, 44)]), at: 100)
        XCTAssertEqual(GnssReadout.satellitesHeader(l1, title: GnssReadout.l1BandTitle), "L1 Band: 1 Satellite")
        XCTAssertEqual(GnssReadout.satellitesFooter,
                       "Bar: C/N0 now, in dB-Hz. Line trace: the last minute of C/N0 history.")
    }

    // MARK: - The device

    /// 0xD3 fills gnssSignals and 0xD4, a raw receiver's L5 band,
    /// gnssSignalsL5, against the goldens; neither touches the other.
    func testEachBandGoesToItsOwnHistory() throws {
        let device = BLEDevice(peripheral: nil, name: "TR-R-Test")
        let l5Fixture = "fileops/gnsssatl5_0xD4_22.bin"
        let side = WireFixtures.sidecar(l5Fixture)
        let l5Frame = WireFixtures.data(l5Fixture)
        XCTAssertEqual(l5Frame.count, 23)
        XCTAssertEqual(l5Frame.first, GnssSatReport.l5Marker)
        device.handleFileOpsFrame(l5Frame)
        XCTAssertTrue(device.gnssSignalsL5.hasReport)
        XCTAssertFalse(device.gnssSignals.hasReport)
        XCTAssertEqual(device.gnssSignalsL5.trackedNow, side.int("num_blocks"))
        let rows = device.gnssSignalsL5.rows
        XCTAssertEqual(rows.map(\.label), ["G12", "E07"])
        XCTAssertEqual(rows.first?.cno, side.int("sat0_cno"))
        device.handleFileOpsFrame(WireFixtures.data(fixture))
        XCTAssertEqual(device.gnssSignals.trackedNow, 4)
        XCTAssertEqual(device.gnssSignalsL5.trackedNow, 2)
        // a cut L5 record is dropped
        device.handleFileOpsFrame(l5Frame.dropLast())
        XCTAssertEqual(device.gnssSignalsL5.trackedNow, 2)
    }

    func testThePhonesIonosphereWords() {
        let today = Klobuchar(raw: [1, 2, 3, 4, 5, 6, 7, 8], gpsDay: 17082)!
        let yesterday = Klobuchar(raw: [1, 2, 3, 4, 5, 6, 7, 8], gpsDay: 17081)!
        let d = PadCalStatus.day(17082), y = PadCalStatus.day(17081)
        XCTAssertEqual(GnssReadout.phoneIonosphereLabel, "This phone has")
        XCTAssertEqual(GnssReadout.phoneIonosphereText(nil), "none")
        XCTAssertEqual(GnssReadout.phoneIonosphereText(today), "set of \(d)")
        // offline, the section says it cannot get today's for none or an older set
        XCTAssertTrue(GnssReadout.ionosphereIsStale(nil, todayGpsDay: 17082))
        XCTAssertTrue(GnssReadout.ionosphereIsStale(yesterday, todayGpsDay: 17082))
        XCTAssertFalse(GnssReadout.ionosphereIsStale(today, todayGpsDay: 17082))
        XCTAssertEqual(GnssReadout.ionosphereDownloadTitle, "Download Ionosphere")
        XCTAssertEqual(GnssReadout.ionosphereOfflineText, "No internet: connect to download the newest set.")
        XCTAssertNil(GnssReadout.ionosphereDownloadText(nil, todayGpsDay: 17082))
        XCTAssertEqual(GnssReadout.ionosphereDownloadText(.got(gpsDay: 17082), todayGpsDay: 17082),
                       "Downloaded the set of \(d). A connected board gets it on its own.")
        XCTAssertEqual(GnssReadout.ionosphereDownloadText(.got(gpsDay: 17081), todayGpsDay: 17082),
                       "This phone has the newest set NOAA has posted, of \(y).")
        XCTAssertEqual(GnssReadout.ionosphereDownloadText(.failed, todayGpsDay: 17082),
                       "The download failed; the phone keeps the set it has.")
    }

    /// The Ionosphere section: the board's set in use, the one it stores
    /// and the phone's, from the 0xD0 golden (a stored set of GPS day 17082
    /// in use) and as the frame changes.
    func testTheIonosphereSectionsRows() throws {
        let golden = try XCTUnwrap(PadCalStatus.decode(Array(WireFixtures.data("fileops/padcal_0xD0_40.bin").dropFirst())))
        let phone = Klobuchar(raw: [1, 2, 3, 4, 5, 6, 7, 8], gpsDay: 17083)!
        let d = PadCalStatus.day(17082), p = PadCalStatus.day(17083)
        XCTAssertEqual(GnssReadout.ionosphereRows(golden, phone: phone).map { "\($0.label): \($0.value)" },
                       ["Board uses: stored set, 0 days old",
                        "Board stores: set of \(d)",
                        "This phone has: set of \(p)"])
        XCTAssertEqual(GnssReadout.ionosphereRows(golden, phone: nil).last?.value, "none")
        XCTAssertEqual(GnssReadout.ionosphereTitle, "Ionosphere")
        XCTAssertEqual(GnssReadout.setText(nil), "none")
    }

    func testBarsAndTraceScale() {
        XCTAssertEqual(GnssSignalBars.fraction(0), 0)
        XCTAssertEqual(GnssSignalBars.fraction(44), 0.8, accuracy: 1e-9)
        XCTAssertEqual(GnssSignalBars.fraction(60), 1)
        XCTAssertEqual(GnssSignalBars.traceY(cno: 10), 0)
        XCTAssertEqual(GnssSignalBars.traceY(cno: 35), 0.5, accuracy: 1e-9)
        XCTAssertEqual(GnssSignalBars.traceX(t: 100, now: 100), 1)
        XCTAssertEqual(GnssSignalBars.traceX(t: 70, now: 100), 0.5, accuracy: 1e-9)
        XCTAssertEqual(GnssSignalBars.traceX(t: 10, now: 100), 0)
        let row = GnssSignalHistory.Row(id: "2:7", label: "E07", constellation: .galileo, cno: 38,
                                        usedInFix: true, elevationDeg: nil, trace: [])
        XCTAssertEqual(GnssSignalBars.spoken(row), "Galileo 07, 38 dB-Hz")
        let placed = GnssSignalHistory.Row(id: "2:7", label: "E07", constellation: .galileo, cno: 38,
                                           usedInFix: true, elevationDeg: 67, trace: [])
        XCTAssertEqual(GnssSignalBars.spoken(placed), "Galileo 07, 38 dB-Hz, 67 degrees above the horizon")
        // beside the label: the angle, below the horizon too; a dash before it is known
        XCTAssertEqual(GnssSignalBars.elevationText(67), "67°")
        XCTAssertEqual(GnssSignalBars.elevationText(-3), "-3°")
        XCTAssertEqual(GnssSignalBars.elevationText(nil), "–")
    }
}
