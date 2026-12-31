import XCTest
@testable import TinkerRocketApp

/// One flight, both logs, in the phone's saved flights (#2210): a base
/// station's log is on the page of the flight it heard and no entry of its
/// own. Android's SavedFlightPairsTest has the same cases.
final class SavedFlightPairsTests: XCTestCase {

    private var tempDir: URL!
    private var cache: FileCache!

    override func setUpWithError() throws {
        tempDir = FileManager.default.temporaryDirectory.appendingPathComponent("pairs-\(UUID().uuidString)")
        try FileManager.default.createDirectory(at: tempDir, withIntermediateDirectories: true)
        cache = FileCache(documentsURL: tempDir)
    }

    override func tearDownWithError() throws {
        try? FileManager.default.removeItem(at: tempDir)
    }

    // MARK: - Logs as the boards write them

    /// The firmware's CRC16 over a record's type, length and payload.
    private func crc16(_ bytes: [UInt8]) -> UInt16 {
        var crc: UInt16 = 0
        for byte in bytes {
            crc ^= UInt16(byte) << 8
            for _ in 0..<8 { crc = (crc & 0x8000) != 0 ? (crc << 1) ^ 0x8001 : crc << 1 }
        }
        return crc
    }

    private func record(_ type: UInt8, _ payload: [UInt8]) -> [UInt8] {
        let body = [type, UInt8(payload.count)] + payload
        let crc = crc16(body)
        // Each part with its type: the CI's compiler (Xcode 26.3) gives up on
        // a long sum of array literals.
        let sync: [UInt8] = [0xAA, 0x55, 0xAA, 0x55]
        let check: [UInt8] = [UInt8(crc >> 8), UInt8(crc & 0xFF)]
        return sync + body + check
    }

    /// A telemetry frame of rocket 2 on network 3. Every sixth is a v8 SLOW
    /// frame with the flight ID; the rest are FAST. `flags`: 0x20 on the pad,
    /// 0x31 in the air, 0x49 landed.
    private func frame(seq: Int, flags: UInt8, flightID: Int, rocket: UInt8 = 2) -> [UInt8] {
        let header: [UInt8] = [3, rocket, 5, UInt8(seq & 0xFF), UInt8(seq >> 8)]
        /// `count` bytes that differ from frame to frame.
        func body(_ count: Int, step: Int) -> [UInt8] {
            var bytes: [UInt8] = []
            for i in 0..<count { bytes.append(UInt8((i * step + seq) & 0xFF)) }
            return bytes
        }
        if seq % 6 == 5 {
            let slow: [UInt8] = [0x81, flags]
            let id: [UInt8] = [UInt8(flightID & 0xFF), UInt8(flightID >> 8)]
            return header + slow + body(18, step: 7) + id
        }
        let fast: [UInt8] = [0x70, flags]
        return header + fast + body(48, step: 3)
    }

    /// A flight's frames in the order sent: 10 on the pad, `inAir` in the air,
    /// 6 landed. `first` keeps two flights' frames apart.
    private func flightFrames(first: Int, inAir: Int = 60, flightID: Int = 529, rocket: UInt8 = 2) -> [[UInt8]] {
        (0..<(16 + inAir)).map { i in
            frame(seq: first + i, flags: i < 10 ? 0x20 : i < 10 + inAir ? 0x31 : 0x49, flightID: flightID, rocket: rocket)
        }
    }

    /// The rocket's log: a short flight's records (the wire fixture, packed by
    /// the firmware's own packers), then each frame as sent (0xF1).
    private func rocketLog(_ frames: [[UInt8]]) -> [UInt8] {
        [UInt8](WireFixtures.data("csv/tiny_flight.bin")) + frames.flatMap { record(0xF1, $0) }
    }

    /// The base station's log: the frames it heard, two a second.
    private func baseLog(_ frames: [[UInt8]]) -> [UInt8] {
        var log: [UInt8] = Array("TRBSLOG".utf8) + [1]
        for (i, frame) in frames.enumerated() {
            let ms = UInt32(i * 500)
            let header: [UInt8] = [UInt8(ms & 0xFF), UInt8((ms >> 8) & 0xFF), UInt8((ms >> 16) & 0xFF), UInt8(ms >> 24),
                                   0x18, 0xFC, 0x50, 0x00, 0x00, 0x00, 0x00, 0x00]
            log += record(0xFC, header + frame)
        }
        return log
    }

    // MARK: - Saving them as a download does

    private func saveBaseLog(_ bytes: [UInt8], as name: String) throws {
        let src = tempDir.appendingPathComponent("download-\(name)")
        try Data(bytes).write(to: src)
        _ = try cache.cacheBinary(at: src, for: name)
        try cache.cacheBaseStationLogCSVs(bytes: bytes, binaryFilename: name)
    }

    /// The log, its summary as the converter writes it, and a CSV to list it by.
    private func saveRocketFlight(_ bytes: [UInt8], as name: String) throws {
        let src = tempDir.appendingPathComponent("download-\(name)")
        try Data(bytes).write(to: src)
        let bin = try cache.cacheBinary(at: src, for: name)
        let generator = CSVGenerator()
        let stem = String(name.dropLast(4))
        let csvDir = tempDir.appendingPathComponent("CSVCache")
        try generator.writeSummary(try generator.summary(of: bin), to: csvDir.appendingPathComponent(stem + ".json"))
        try Data("time\n".utf8).write(to: csvDir.appendingPathComponent(stem + ".csv"))
    }

    /// A flight or log saved by an app from before: a CSV and what its summary said.
    private func saveOld(_ stem: String, summary: [String: Any]?) throws {
        let csvDir = tempDir.appendingPathComponent("CSVCache")
        try Data("time\n".utf8).write(to: csvDir.appendingPathComponent(stem + ".csv"))
        if let summary {
            try JSONSerialization.data(withJSONObject: summary).write(to: csvDir.appendingPathComponent(stem + ".json"))
        }
    }

    private func listed() -> [String] { cache.listCachedFlights().filter(\.isListed).map(\.name) }
    private func flight(_ name: String) throws -> CachedFlight { try XCTUnwrap(cache.savedFlight(named: name)) }

    // MARK: - The cases

    /// The frames the rocket recorded as sent are the frames the base station
    /// heard: one entry, with the log on the flight's page.
    func testAFlightAndTheLogThatHeardItAreOneEntry() throws {
        let frames = flightFrames(first: 100)
        try saveBaseLog(baseLog(frames), as: "lora_20261230_101000.bin")
        try saveRocketFlight(rocketLog(frames), as: "flight_20261230_101500__a1cae150.bin")

        XCTAssertEqual(listed(), ["flight_20261230_101500__a1cae150.csv"])
        let saved = try flight("flight_20261230_101500__a1cae150.csv")
        XCTAssertEqual(saved.figures.radio?.flight_ids, [529])
        XCTAssertEqual(saved.figures.radio?.frames.count, 60)
        XCTAssertEqual(saved.baseLogs.map(\.log.name), ["lora_20261230_101000.csv"])
        XCTAssertEqual(saved.baseLogs.first?.basis, .frames)
        XCTAssertEqual(saved.baseLogs.first?.heard?.rocketID, 2)
        let log = try flight("lora_20261230_101000.csv")
        XCTAssertEqual(log.onFlights, [saved.name])
        XCTAssertEqual(log.radioFlights?.first?.radio?.flight_ids, [529])
        XCTAssertEqual(log.radioFlights?.first?.radio?.network_id, 3)

        // Sharing the flight sends both logs, each file once.
        XCTAssertEqual(Set(saved.files.map(\.lastPathComponent)),
                       ["flight_20261230_101500__a1cae150.csv", "flight_20261230_101500__a1cae150.bin",
                        "flight_20261230_101500__a1cae150.json", "lora_20261230_101000.csv",
                        "lora_20261230_101000.bin", "lora_20261230_101000.json"])
    }

    // MARK: - One flight file (#2210 part 3)

    /// Sharing a flight sends one file with both logs in it, and says in it
    /// whose flight it is and how the base station's log came to be on it.
    func testAFlightIsSharedAsOneFlightFile() throws {
        let frames = flightFrames(first: 100)
        let heard = baseLog(frames)
        let flown = rocketLog(frames)
        try saveBaseLog(heard, as: "lora_20261230_101000.bin")
        try saveRocketFlight(flown, as: "flight_20261230_101500__a1cae150.bin")
        let saved = try flight("flight_20261230_101500__a1cae150.csv")

        let parts = try XCTUnwrap(saved.flightFile)
        XCTAssertEqual(parts.files.map(\.lastPathComponent),
                       ["flight_20261230_101500__a1cae150.bin", "flight_20261230_101500__a1cae150.json",
                        "lora_20261230_101000.bin"],
                       "the logs and the summary; the CSVs are made from them")
        XCTAssertEqual(parts.baseLogs.map(\.basis), [.frames])
        XCTAssertEqual(parts.networkID, 3)
        XCTAssertEqual(parts.rocketID, 2)
        XCTAssertEqual(parts.flightID, 529)
        XCTAssertNil(parts.rocket, "this flight's summary names no rocket")

        let out = tempDir.appendingPathComponent(FlightFile.name(forLog: parts.log))
        XCTAssertEqual(out.lastPathComponent, "flight_20261230_101500__a1cae150.trflight")
        try FlightFile.write(parts, madeBy: "test", to: out)
        let entries = try StoredZip.entries(Data(contentsOf: out)).get()
        XCTAssertEqual(entries.count, 4)
        XCTAssertEqual(entries["flight_20261230_101500__a1cae150.bin"], Data(flown))
        XCTAssertEqual(entries["lora_20261230_101000.bin"], Data(heard))
        let manifest = try XCTUnwrap(entries[FlightFile.manifestName])
        let said = try XCTUnwrap(JSONSerialization.jsonObject(with: manifest) as? [String: Any])
        XCTAssertEqual(said["format"] as? String, "tinkerrocket.flight")
        let logs = try XCTUnwrap(said["base_logs"] as? [[String: Any]])
        XCTAssertEqual(logs.first?["log"] as? String, "lora_20261230_101000.bin")
        XCTAssertEqual(logs.first?["basis"] as? String, "frames")

        // The tables still go, by their own button.
        XCTAssertEqual(saved.tables.map(\.lastPathComponent),
                       ["flight_20261230_101500__a1cae150.csv", "lora_20261230_101000.csv"])
        // The base station's log alone is no flight: it goes as its files.
        XCTAssertNil(try flight("lora_20261230_101000.csv").flightFile)
    }

    /// A log of several rockets goes in whole, once: the report charts this
    /// flight's rocket from it. The table is this rocket's.
    func testALogOfSeveralRocketsGoesInWhole() throws {
        let two = flightFrames(first: 100), three = flightFrames(first: 5000, flightID: 7, rocket: 3)
        try saveBaseLog(baseLog(zip(two, three).flatMap { [$0, $1] }), as: "lora_20261230_101000.bin")
        try saveRocketFlight(rocketLog(two), as: "flight_20261230_101500__a1cae150.bin")
        let parts = try XCTUnwrap(try flight("flight_20261230_101500__a1cae150.csv").flightFile)
        XCTAssertEqual(parts.baseLogs.map(\.file.lastPathComponent), ["lora_20261230_101000.bin"])
        XCTAssertEqual(try flight("flight_20261230_101500__a1cae150.csv").tables.map(\.lastPathComponent),
                       ["flight_20261230_101500__a1cae150.csv", "lora_20261230_101000_rocket2.csv"])
    }

    /// A flight saved by an app from before it kept the log has no log to put
    /// in a flight file, and a base station's log from before #850 is its CSV.
    func testOlderFlightsAndLogsInAFlightFile() throws {
        try saveOld("flight_20260705_174532", summary: nil)
        try saveOld("lora_20260705_173025", summary: nil)
        XCTAssertNil(try flight("flight_20260705_174532.csv").flightFile, "it is shared as its files")

        try saveRocketFlight(rocketLog(flightFrames(first: 100)), as: "flight_20261230_101500__a1cae150.bin")
        XCTAssertTrue(cache.setBaseLog("lora_20260705_173025.csv", on: true, for: try flight("flight_20261230_101500__a1cae150.csv")))
        let parts = try XCTUnwrap(try flight("flight_20261230_101500__a1cae150.csv").flightFile)
        XCTAssertEqual(parts.baseLogs.map(\.file.lastPathComponent), ["lora_20260705_173025.csv"])
        XCTAssertEqual(parts.baseLogs.map(\.basis), [.hand])
    }

    /// The rocket's name and the flight ID its rocket listed it with, from
    /// the summary's `source`.
    func testTheFlightFileNamesTheRocket() throws {
        try saveRocketFlight(rocketLog([]), as: "flight_20261230_101500__a1cae150.bin")
        var saved = try flight("flight_20261230_101500__a1cae150.csv")
        XCTAssertNil(saved.flightFile?.flightID, "no frame sent, and nothing listed")
        var source = FlightSource()
        source.rocket_profile = "  Rolly Polly "
        source.network_id = 7
        source.rocket_id = 2
        source.flight_id = 41
        saved.source = source
        let parts = try XCTUnwrap(saved.flightFile)
        XCTAssertEqual(parts.rocket, "Rolly Polly")
        XCTAssertEqual(parts.networkID, 7)
        XCTAssertEqual(parts.rocketID, 2)
        XCTAssertEqual(parts.flightID, 41)
        source.rocket_profile = " "
        source.flight_id = 0
        saved.source = source
        XCTAssertNil(saved.flightFile?.rocket)
        XCTAssertNil(saved.flightFile?.flightID, "0 is no flight ID")
    }

    /// The same rocket and flight ID a month later, after its storage was
    /// cleared: the frames are others, so the log is not that flight's.
    func testTheSameFlightIDAgain_isNotTheSameFlight() throws {
        try saveBaseLog(baseLog(flightFrames(first: 100)), as: "lora_20261230_101000.bin")
        try saveRocketFlight(rocketLog(flightFrames(first: 9000)), as: "flight_20261130_101500__a1cae150.bin")

        XCTAssertEqual(listed(), ["lora_20261230_101000.csv", "flight_20261130_101500__a1cae150.csv"])
        let saved = try flight("flight_20261130_101500__a1cae150.csv")
        XCTAssertTrue(saved.baseLogs.isEmpty)
        XCTAssertEqual(saved.refusedBaseLogs.map(\.why), [.frames], "its page says why")
    }

    /// Taken off by hand it is an entry of its own again and stays off; put
    /// back, it is the flight's again.
    func testALogTakenOffByHandStaysOff() throws {
        let frames = flightFrames(first: 100)
        try saveBaseLog(baseLog(frames), as: "lora_20261230_101000.bin")
        try saveRocketFlight(rocketLog(frames), as: "flight_20261230_101500__a1cae150.bin")
        let name = "flight_20261230_101500__a1cae150.csv"

        XCTAssertTrue(cache.setBaseLog("lora_20261230_101000.bin", on: false, for: try flight(name)))
        XCTAssertEqual(listed(), ["flight_20261230_101500__a1cae150.csv", "lora_20261230_101000.csv"])
        XCTAssertTrue(try flight(name).baseLogs.isEmpty)
        XCTAssertEqual(try flight(name).figures.baseLogs.removed, ["lora_20261230_101000.bin"])
        XCTAssertEqual(try flight(name).figures.radio?.frames.count, 60, "the rest of the summary stays")

        XCTAssertTrue(cache.setBaseLog("lora_20261230_101000.bin", on: true, for: try flight(name)))
        XCTAssertEqual(listed(), [name])
        XCTAssertEqual(try flight(name).baseLogs.first?.basis, .frames, "the app's own reason, where it has one")
    }

    /// A summary this app reads again from the log keeps what was decided by hand.
    func testReadingTheSummaryAgainKeepsWhatWasDecided() throws {
        let frames = flightFrames(first: 100)
        try saveRocketFlight(rocketLog(frames), as: "flight_20261230_101500__a1cae150.bin")
        let name = "flight_20261230_101500__a1cae150.csv"
        XCTAssertTrue(cache.setBaseLog("lora_1.bin", on: false, for: try flight(name)))

        // As an older app left it: version 3, no radio block.
        let url = try XCTUnwrap(try flight(name).summaryURL)
        var object = try XCTUnwrap(JSONSerialization.jsonObject(with: Data(contentsOf: url)) as? [String: Any])
        object["summary_version"] = 3
        object["radio"] = nil
        try JSONSerialization.data(withJSONObject: object).write(to: url)
        XCTAssertTrue(try flight(name).needsNewSummary)
        XCTAssertNil(try flight(name).figures.radio)

        XCTAssertTrue(cache.refreshSummary(of: try flight(name)))
        XCTAssertEqual(try flight(name).figures.radio?.frames.count, 60)
        XCTAssertEqual(try flight(name).figures.baseLogs.removed, ["lora_1.bin"])
        XCTAssertFalse(try flight(name).needsNewSummary)
    }

    /// Reading a rocket's log again takes seconds, and the page began it with
    /// the flight as it was then. A log taken off meanwhile stays off, and a
    /// page that has not loaded again adds to what the file says, not to
    /// what it last showed.
    func testADecisionMadeWhileTheLogIsReadIsKept() throws {
        try saveRocketFlight(rocketLog(flightFrames(first: 100)), as: "flight_20261230_101500__a1cae150.bin")
        let name = "flight_20261230_101500__a1cae150.csv"
        let url = try XCTUnwrap(try flight(name).summaryURL)
        var object = try XCTUnwrap(JSONSerialization.jsonObject(with: Data(contentsOf: url)) as? [String: Any])
        object["summary_version"] = 3
        object["radio"] = nil
        try JSONSerialization.data(withJSONObject: object).write(to: url)
        let asThePageHasIt = try flight(name)
        XCTAssertTrue(asThePageHasIt.needsNewSummary)

        XCTAssertTrue(cache.setBaseLog("lora_1.bin", on: false, for: asThePageHasIt))
        XCTAssertTrue(cache.refreshSummary(of: asThePageHasIt))
        XCTAssertEqual(try flight(name).figures.baseLogs.removed, ["lora_1.bin"])

        XCTAssertTrue(cache.setBaseLog("lora_2.bin", on: true, for: asThePageHasIt))
        XCTAssertEqual(try flight(name).figures.baseLogs,
                       FlightBaseLogs(added: ["lora_2.bin"], removed: ["lora_1.bin"]))
    }

    /// Flights and a log from before either had a flight ID or frame marks, as
    /// in examples/flights: the times put the log on the one flight it heard.
    func testOlderFlightsGoByTheirTimes() throws {
        try saveOld("flight_20260705_174532", summary: ["summary_version": 3, "max_altitude_m": 356.26])
        try saveOld("flight_20260705_183745", summary: ["summary_version": 3, "max_altitude_m": 107.42])
        try saveOld("lora_20260705_173025", summary: ["summary_version": 4, "basis": "radio", "flights": [[
            "rocket_id": 1, "max_altitude_m": 356, "from_s": 830.9, "to_s": 907.5, "landed": true, "frames": [],
        ]]])

        XCTAssertEqual(listed(), ["flight_20260705_183745.csv", "flight_20260705_174532.csv"])
        XCTAssertEqual(try flight("flight_20260705_174532.csv").baseLogs.first?.basis, .times)
        XCTAssertTrue(try flight("flight_20260705_183745.csv").baseLogs.isEmpty)
    }

    /// A base station's log with no summary (it was a CSV on the board) can
    /// only be added by hand; the flight's summary file is made for it.
    func testALogAddedByHand() throws {
        try saveOld("flight_20260705_174532", summary: nil)
        try saveOld("lora_20260705_173025", summary: nil)
        XCTAssertEqual(listed().count, 2)

        XCTAssertTrue(cache.setBaseLog("lora_20260705_173025.csv", on: true, for: try flight("flight_20260705_174532.csv")))
        XCTAssertEqual(listed(), ["flight_20260705_174532.csv"])
        let saved = try flight("flight_20260705_174532.csv")
        XCTAssertEqual(saved.baseLogs.first?.basis, .hand)
        XCTAssertNil(saved.baseLogs.first?.heard)
    }

    /// Deleting a flight takes its log along; a log two flights share goes
    /// with the last of them.
    func testALogIsDeletedWithItsLastFlight() throws {
        let two = flightFrames(first: 100), three = flightFrames(first: 5000, flightID: 7, rocket: 3)
        // Both rockets in one log, their frames in turn.
        try saveBaseLog(baseLog(zip(two, three).flatMap { [$0, $1] }), as: "lora_20261230_101000.bin")
        try saveRocketFlight(rocketLog(two), as: "flight_20261230_101500__a1cae150.bin")
        try saveRocketFlight(rocketLog(three), as: "flight_20261230_101501__b2dbf261.bin")
        XCTAssertEqual(listed(), ["flight_20261230_101501__b2dbf261.csv", "flight_20261230_101500__a1cae150.csv"],
                       "the log and each rocket's CSV of it are on the flights")
        let first = try flight("flight_20261230_101500__a1cae150.csv")
        XCTAssertEqual(first.baseLogs.first?.heard?.rocketID, 2)
        XCTAssertEqual(first.baseLogs.first?.shown.name, "lora_20261230_101000_rocket2.csv",
                       "the flight's page opens its own rocket's part of the log")
        XCTAssertTrue(first.files.map(\.lastPathComponent).contains("lora_20261230_101000_rocket2.csv"))
        XCTAssertFalse(first.files.map(\.lastPathComponent).contains("lora_20261230_101000_rocket3.csv"))
        XCTAssertEqual(FileCache.logsGoing(with: [first]), 0, "the other flight has it too")
        XCTAssertEqual(FileCache.logsGoing(with: cache.listCachedFlights().filter { $0.type == .rocket }), 1)

        cache.deleteSavedFlights([first])
        XCTAssertEqual(listed(), ["flight_20261230_101501__b2dbf261.csv"])
        XCTAssertNotNil(cache.savedFlight(named: "lora_20261230_101000.csv"))
        XCTAssertNil(cache.savedFlight(named: "lora_20261230_101000_rocket2.csv"), "its rocket's CSV went with it")
        let last = try flight("flight_20261230_101501__b2dbf261.csv")
        XCTAssertEqual(last.baseLogs.first?.shown.name, "lora_20261230_101000_rocket3.csv")
        XCTAssertEqual(FileCache.logsGoing(with: [last]), 1)

        cache.deleteSavedFlights([last])
        XCTAssertTrue(cache.listCachedFlights().isEmpty, "the log, its CSVs and its summary went with it")
        XCTAssertNil(cache.getCachedBinary(for: "lora_20261230_101000.bin"))
    }

    /// A log of two rockets, and the flight of one of them only: that rocket's
    /// part is on its flight, the other rocket's is still an entry, and the log
    /// stays on the phone for it when the flight is deleted.
    func testAnotherRocketsPartOfTheLogStaysAnEntry() throws {
        let two = flightFrames(first: 100), three = flightFrames(first: 5000, flightID: 7, rocket: 3)
        try saveBaseLog(baseLog(zip(two, three).flatMap { [$0, $1] }), as: "lora_20261230_101000.bin")
        try saveRocketFlight(rocketLog(two), as: "flight_20261230_101500__a1cae150.bin")
        XCTAssertEqual(listed(), ["flight_20261230_101500__a1cae150.csv", "lora_20261230_101000_rocket3.csv"])
        let saved = try flight("flight_20261230_101500__a1cae150.csv")
        XCTAssertEqual(saved.baseLogs.first?.log.listedParts, ["lora_20261230_101000_rocket3.csv"])
        XCTAssertEqual(FileCache.logsGoing(with: [saved]), 0, "rocket 3's part is still an entry")

        cache.deleteSavedFlights([saved])
        XCTAssertEqual(listed(), ["lora_20261230_101000.csv", "lora_20261230_101000_rocket3.csv"],
                       "the log is an entry again, without the CSV of the rocket whose flight went")
        XCTAssertNotNil(cache.getCachedBinary(for: "lora_20261230_101000.bin"))
    }

    /// A rocket that flew twice while one log ran: its CSV of the log is the
    /// part both flights' pages open, so it stays with the second flight when
    /// the first is deleted.
    func testARocketsPartStaysWhileAnotherFlightOfItOpensIt() throws {
        let morning = flightFrames(first: 100), noon = flightFrames(first: 3000, flightID: 530)
        let three = flightFrames(first: 5000, flightID: 7, rocket: 3)
        try saveBaseLog(baseLog(zip(morning, three).flatMap { [$0, $1] } + noon), as: "lora_20261230_101000.bin")
        try saveRocketFlight(rocketLog(morning), as: "flight_20261230_101500__a1cae150.bin")
        try saveRocketFlight(rocketLog(noon), as: "flight_20261230_121500__a1cae150.bin")
        let part = "lora_20261230_101000_rocket2.csv"
        let first = try flight("flight_20261230_101500__a1cae150.csv")
        XCTAssertEqual(first.baseLogs.first?.shown.name, part)
        XCTAssertEqual(try flight("flight_20261230_121500__a1cae150.csv").baseLogs.first?.shown.name, part)
        XCTAssertEqual(try flight(part).onFlights.sorted(),
                       ["flight_20261230_101500__a1cae150.csv", "flight_20261230_121500__a1cae150.csv"])

        cache.deleteSavedFlights([first])
        XCTAssertEqual(try flight("flight_20261230_121500__a1cae150.csv").baseLogs.first?.shown.name, part,
                       "the other flight still opens it")

        cache.deleteSavedFlights([try flight("flight_20261230_121500__a1cae150.csv")])
        XCTAssertNil(cache.savedFlight(named: part), "with the last flight of that rocket")
        XCTAssertEqual(listed(), ["lora_20261230_101000.csv", "lora_20261230_101000_rocket3.csv"],
                       "rocket 3's part is still an entry, and the log stays for it")
    }

    /// Deleted together with the other rocket's entry, the log goes too.
    func testTheLogGoesWithTheFlightAndTheOtherRocketsEntry() throws {
        let two = flightFrames(first: 100), three = flightFrames(first: 5000, flightID: 7, rocket: 3)
        try saveBaseLog(baseLog(zip(two, three).flatMap { [$0, $1] }), as: "lora_20261230_101000.bin")
        try saveRocketFlight(rocketLog(two), as: "flight_20261230_101500__a1cae150.bin")
        let both = cache.listCachedFlights().filter(\.isListed)
        XCTAssertEqual(FileCache.logsGoing(with: both), 1)

        cache.deleteSavedFlights(both)
        XCTAssertTrue(cache.listCachedFlights().isEmpty)
        XCTAssertNil(cache.getCachedBinary(for: "lora_20261230_101000.bin"))
    }

    /// A log taken off a flight is not deleted with it.
    func testALogTakenOffIsNotDeletedWithTheFlight() throws {
        let frames = flightFrames(first: 100)
        try saveBaseLog(baseLog(frames), as: "lora_20261230_101000.bin")
        try saveRocketFlight(rocketLog(frames), as: "flight_20261230_101500__a1cae150.bin")
        let before = try flight("flight_20261230_101500__a1cae150.csv")
        XCTAssertTrue(cache.setBaseLog("lora_20261230_101000.bin", on: false, for: before))

        cache.deleteSavedFlights([before])   // as the list still has it, from before
        XCTAssertEqual(listed(), ["lora_20261230_101000.csv"])
    }

    /// A base station log saved by an app from before the marks is read again
    /// from its log, and then finds its flight.
    func testAnOlderLogsSummaryIsBroughtUpToDate() throws {
        let frames = flightFrames(first: 100)
        try saveBaseLog(baseLog(frames), as: "lora_20261230_101000.bin")
        try saveRocketFlight(rocketLog(frames), as: "flight_20261230_101500__a1cae150.bin")
        let url = try XCTUnwrap(try flight("lora_20261230_101000.csv").summaryURL)
        try JSONSerialization.data(withJSONObject: [
            "summary_version": 3, "basis": "radio", "flights": [["rocket_id": 2, "max_altitude_m": 12]],
        ]).write(to: url)
        XCTAssertEqual(listed().count, 2, "nothing to go by yet")

        XCTAssertTrue(cache.refreshBaseLogSummaries())
        XCTAssertEqual(listed(), ["flight_20261230_101500__a1cae150.csv"])
        XCTAssertFalse(cache.refreshBaseLogSummaries(), "once")
    }
}
