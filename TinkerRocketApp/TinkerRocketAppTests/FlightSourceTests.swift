import XCTest
@testable import TinkerRocketApp

/// #1658: a downloaded flight records which rocket and computer it came from.
///
/// The summary gains a `source` block (filled at download) and
/// `settings.board` (from the log). Both are read back on their own, so a
/// sidecar written before either existed still lists with its headline
/// numbers, and an old flight's board can still be read from its log.
final class FlightSourceTests: XCTestCase {

    private var tempDir: URL!

    override func setUpWithError() throws {
        tempDir = FileManager.default.temporaryDirectory
            .appendingPathComponent("flight_source_\(UUID().uuidString)")
        try FileManager.default.createDirectory(at: tempDir, withIntermediateDirectories: true)
    }

    override func tearDownWithError() throws {
        try? FileManager.default.removeItem(at: tempDir)
    }

    private func encode<T: Encodable>(_ value: T) throws -> String {
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.prettyPrinted, .sortedKeys]
        return String(decoding: try encoder.encode(value), as: UTF8.self)
    }

    func testUnknownFieldsAreLeftOutNotNulled() throws {
        let json = try encode(FlightSource(unit_id: "a1cae150", unit_name: "Atlas",
                                           rocket_id: 2, oc_board: "V5"))
        XCTAssertTrue(json.contains("\"unit_id\" : \"a1cae150\""))
        XCTAssertTrue(json.contains("\"rocket_id\" : 2"))
        XCTAssertTrue(json.contains("\"oc_board\" : \"V5\""))
        XCTAssertFalse(json.contains("null"), "an unknown field must be absent, not null")
        XCTAssertFalse(json.contains("rocket_profile"))
        XCTAssertFalse(json.contains("fc_fw"))
    }

    func testSourceSortsAfterSettingsAndRoundTrips() throws {
        var summary = FlightSummary(max_altitude_m: 912, max_speed_mps: 173,
                                    burnout_time_s: 1.3, apogee_time_s: 8.9, settings: nil)
        XCTAssertFalse(try encode(summary).contains("source"),
                       "a summary with no source writes no key")
        summary.source = FlightSource(unit_id: "a1cae150", rocket_profile: "Piercer Mini",
                                      fc_fw: "41b2ab92", downloaded_at: "2026-10-24T18:03:00Z")
        let json = try encode(summary)
        let keys = ["apogee_time_s", "burnout_time_s", "max_altitude_m", "max_speed_mps", "source"]
            .compactMap { json.range(of: "\"\($0)\"")?.lowerBound }
        XCTAssertEqual(keys, keys.sorted(), "sorted keys, as Android writes them")
        let back = try JSONDecoder().decode(FlightSummary.self, from: Data(json.utf8))
        XCTAssertEqual(back.source, summary.source)
    }

    /// The cached-flight list reads the source and the board beside the headline.
    func testCachedFlightCarriesSourceAndBoard() throws {
        let cache = FileCache(documentsURL: tempDir)
        let csv = tempDir.appendingPathComponent("CSVCache/flight_20261024_161431.csv")
        try "t\n0\n".write(to: csv, atomically: true, encoding: .utf8)
        let summary = """
        {
          "max_altitude_m" : 912.4,
          "settings" : { "board" : "M1", "fw_git_sha" : "41b2ab92" },
          "source" : { "unit_id" : "9e8a1b2c", "unit_name" : "Beetle", "rocket_profile" : "RIM66",
                       "oc_board" : "M1", "fc_gnss" : "LC86G" }
        }
        """
        try summary.write(to: tempDir.appendingPathComponent("CSVCache/flight_20261024_161431.json"),
                          atomically: true, encoding: .utf8)

        let flight = try XCTUnwrap(cache.listCachedFlights().first)
        XCTAssertEqual(flight.figures.maxAltitudeM, 912.4)
        XCTAssertEqual(flight.source?.unit_name, "Beetle")
        XCTAssertEqual(flight.source?.fc_gnss, "LC86G")
        XCTAssertEqual(flight.fcBoard, "M1")
        XCTAssertEqual(flight.rocketLabel, "RIM66")
    }

    /// A sidecar from before #1658 (no source, no board) still lists, with
    /// its numbers; the list falls back to the unit name only when there is one.
    func testOldSidecarListsWithoutSource() throws {
        let cache = FileCache(documentsURL: tempDir)
        try "t\n0\n".write(to: tempDir.appendingPathComponent("CSVCache/flight_20260705_174532.csv"),
                           atomically: true, encoding: .utf8)
        try #"{ "max_altitude_m" : 311.0, "settings" : { "fw_git_sha" : "abc" } }"#
            .write(to: tempDir.appendingPathComponent("CSVCache/flight_20260705_174532.json"),
                   atomically: true, encoding: .utf8)

        let flight = try XCTUnwrap(cache.listCachedFlights().first)
        XCTAssertEqual(flight.figures.maxAltitudeM, 311.0)
        XCTAssertNil(flight.source)
        XCTAssertNil(flight.fcBoard)
        XCTAssertNil(flight.rocketLabel)
    }

    /// Opening a flight saved before some of the numbers works them out from the
    /// kept log, and keeps what the old summary says about its origin (T08-S8).
    func testAnOldSummaryIsWorkedOutAgainAndKeepsItsSource() throws {
        let cache = FileCache(documentsURL: tempDir)
        let name = "flight_20260705_174532"
        try FileManager.default.copyItem(at: WireFixtures.url("csv/tiny_flight.bin"),
                                         to: tempDir.appendingPathComponent("BinaryCache/\(name).bin"))
        try "t\n0\n".write(to: tempDir.appendingPathComponent("CSVCache/\(name).csv"), atomically: true, encoding: .utf8)
        let json = tempDir.appendingPathComponent("CSVCache/\(name).json")
        try #"{ "max_altitude_m" : 999.0, "source" : { "unit_name" : "Beetle", "rocket_profile" : "RIM66" } }"#
            .write(to: json, atomically: true, encoding: .utf8)

        let old = try XCTUnwrap(cache.listCachedFlights().first)
        XCTAssertTrue(old.needsNewSummary)
        XCTAssertTrue(cache.refreshSummary(of: old))
        let new = try XCTUnwrap(cache.savedFlight(named: old.name))
        XCTAssertFalse(new.needsNewSummary)
        XCTAssertEqual(new.source, old.source)
        XCTAssertEqual(new.figures.maxAltitudeM ?? 0, 459.6, accuracy: 0.1)
        XCTAssertNotNil(new.figures.pyroSettings)
        XCTAssertEqual(try String(contentsOf: new.csvURL, encoding: .utf8), "t\n0\n", "the CSV stays as it was")

        // Without the log there is nothing to work from.
        try FileManager.default.removeItem(at: try XCTUnwrap(old.binaryURL))
        try #"{ "max_altitude_m" : 999.0 }"#.write(to: json, atomically: true, encoding: .utf8)
        let bare = try XCTUnwrap(cache.listCachedFlights().first)
        XCTAssertFalse(bare.needsNewSummary)
        XCTAssertFalse(cache.refreshSummary(of: bare))
    }

    /// The board an old summary lacks comes from the log's first settings frame.
    func testBoardFromLogReadsTheSettingsFrame() throws {
        let bin = WireFixtures.url("csv/tiny_flight.bin")
        XCTAssertEqual(FileCache.boardFromLog(bin), "V9")

        let frame = try XCTUnwrap(MessageParser().firstFrame(
            ofType: MessageType.flightSettings.rawValue, in: bin))
        XCTAssertEqual(frame.type, MessageType.flightSettings.rawValue)
        // The early stop returns the same frame the full parse finds first.
        let all = try MessageParser().parseLogFile(bin)
        XCTAssertEqual(all.first { $0.type == frame.type }?.payload, frame.payload)
    }

    func testBoardFromLogIsNilWithoutALog() {
        XCTAssertNil(FileCache.boardFromLog(tempDir.appendingPathComponent("missing.bin")))
    }

    // MARK: - #2054: GNSS receiver + firmware from the log (PCX_GNSS)

    /// The firmware version rides the source and round-trips through the sidecar.
    func testGnssFirmwareRidesTheSource() throws {
        let source = FlightSource(fc_gnss: "PX1105R", fc_gnss_fw: "3.6.0 1.7.33 230831")
        let json = try encode(source)
        XCTAssertTrue(json.contains("\"fc_gnss_fw\" : \"3.6.0 1.7.33 230831\""))
        let back = try JSONDecoder().decode(FlightSource.self, from: Data(json.utf8))
        XCTAssertEqual(back, source)
    }

    /// The log carries both, so neither needs the link at download.
    func testGnssSurvivesADeadLink() {
        let log = FlightSource(fc_gnss: "PX1105R", fc_gnss_fw: "3.6.0 1.7.33 230831")
        let live = FlightSource(fc_gnss: "PX1105R", downloaded_at: "2026-12-13T00:00:00Z")
        let merged = FlightSource.merged(log: log, live: live)
        XCTAssertEqual(merged?.fc_gnss, "PX1105R")
        XCTAssertEqual(merged?.fc_gnss_fw, "3.6.0 1.7.33 230831", "firmware comes from the log")

        let deadLink = FlightSource.merged(
            log: log, live: FlightSource(downloaded_at: "2026-12-13T00:00:00Z"))
        XCTAssertEqual(deadLink?.fc_gnss, "PX1105R", "the model survives a dead link")
        XCTAssertEqual(deadLink?.fc_gnss_fw, "3.6.0 1.7.33 230831")
    }

    /// Flown with one receiver, downloaded with another fitted: the summary
    /// names the one that flew, and never one's model with another's firmware.
    func testTheReceiverThatFlewWinsOverTheOneFittedAtDownload() {
        let log = FlightSource(fc_gnss: "PX1105R", fc_gnss_fw: "3.6.0 1.7.33 230831")
        let swapped = FlightSource.merged(log: log, live: FlightSource(fc_gnss: "u-blox"))
        XCTAssertEqual(swapped?.fc_gnss, "PX1105R")
        XCTAssertEqual(swapped?.fc_gnss_fw, "3.6.0 1.7.33 230831")

        // A log without the record leaves the model to the link, as before.
        let old = FlightSource.merged(log: FlightSource(unit_name: "Atlas"),
                                      live: FlightSource(fc_gnss: "u-blox"))
        XCTAssertEqual(old?.fc_gnss, "u-blox")
        XCTAssertNil(old?.fc_gnss_fw)
    }

    /// The converter reads the receiver out of a whole log, picks the record
    /// that names one, and lets no later receiver stand in for "none".
    func testTheConverterReadsTheReceiverFromTheLog() throws {
        func source(_ records: [(type: UInt8, version: String)]) throws -> FlightSource {
            var log = try Data(contentsOf: WireFixtures.url("csv/tiny_flight.bin"))
            for r in records { log.append(gnssFrame(type: r.type, version: r.version)) }
            let bin = tempDir.appendingPathComponent("gnss_\(UUID().uuidString).bin")
            try log.write(to: bin)
            let summary = try CSVGenerator().generateCSV(from: bin, to: bin.appendingPathExtension("csv"))
            return try XCTUnwrap(summary.source)
        }
        let live = FlightSource(fc_gnss: "u-blox")

        let flown = try source([(5, "3.6.0 1.7.33 230831")])
        XCTAssertEqual(flown.fc_gnss, "PX1105R")
        XCTAssertEqual(flown.fc_gnss_fw, "3.6.0 1.7.33 230831")
        XCTAssertEqual(flown.unit_id, "9e8a1b2c", "beside the out computer's part")

        // A restart in flight writes again, here with no receiver up.
        let restarted = try source([(5, "3.6.0 1.7.33 230831"), (0, "")])
        XCTAssertEqual(restarted.fc_gnss, "PX1105R")
        XCTAssertEqual(restarted.fc_gnss_fw, "3.6.0 1.7.33 230831")
        XCTAssertEqual(try source([(2, ""), (5, "x")]).fc_gnss, "PX1105R", "of two named, the later")

        // No receiver running is an answer; so is one this app predates.
        XCTAssertEqual(FlightSource.merged(log: try source([(0, "")]), live: live)?.fc_gnss, "none")
        XCTAssertEqual(FlightSource.merged(log: try source([(99, "x")]), live: live)?.fc_gnss, "unknown (type 99)")

        // No record: the link's.
        XCTAssertNil(try source([]).fc_gnss)
        XCTAssertEqual(FlightSource.merged(log: try source([]), live: live)?.fc_gnss, "u-blox")
    }

    /// A PCX_GNSS record as it sits in a log: preamble, type, length, payload, CRC16.
    private func gnssFrame(type: UInt8, version: String) -> Data {
        var payload: [UInt8] = [0, 0, 0, 0, PadContextGnss.kind, 0, 1, type]
        payload += Array(version.utf8) + [UInt8](repeating: 0, count: 40 - version.utf8.count)
        let body = [MessageType.padContext.rawValue, UInt8(payload.count)] + payload
        var crc: UInt16 = 0
        for byte in body {
            crc ^= UInt16(byte) << 8
            for _ in 0..<8 { crc = crc & 0x8000 != 0 ? (crc << 1) ^ 0x8001 : crc << 1 }
        }
        return Data([0xAA, 0x55, 0xAA, 0x55] + body + [UInt8(crc >> 8), UInt8(crc & 0xFF)])
    }

    /// PadContextGnss decodes a well-formed PCX_GNSS record, and only that.
    func testPadContextGnssDecode() {
        func payload(kind: UInt8, gnssType: UInt8, version: String) -> Data {
            var body = [UInt8](repeating: 0, count: 41)
            body[0] = gnssType
            for (i, b) in Array(version.utf8).prefix(40).enumerated() { body[1 + i] = b }
            return Data([0, 0, 0, 0, kind, 0, 1] + body)   // time_us, kind, part, parts, body
        }
        let g = PadContextGnss(padContextPayload: payload(kind: 10, gnssType: 5, version: "3.6.0 1.7.33 230831"))
        XCTAssertEqual(g?.gnssType, 5)
        XCTAssertEqual(g?.modelName, "PX1105R")
        XCTAssertEqual(g?.firmwareVersion, "3.6.0 1.7.33 230831")

        // An empty version reads as none; the model still resolves.
        let none = PadContextGnss(padContextPayload: payload(kind: 10, gnssType: 2, version: ""))
        XCTAssertEqual(none?.modelName, "mosaic-G5")
        XCTAssertNil(none?.firmwareVersion)

        // A type this app predates has no model name (never a guess).
        let unknown = PadContextGnss(padContextPayload: payload(kind: 10, gnssType: 99, version: "x"))
        XCTAssertNil(unknown?.modelName)

        // Another pad-context kind is not a GNSS record; a short payload is rejected.
        XCTAssertNil(PadContextGnss(padContextPayload: payload(kind: 1, gnssType: 5, version: "x")))
        XCTAssertNil(PadContextGnss(padContextPayload: Data(repeating: 0, count: 47)))
    }
}
