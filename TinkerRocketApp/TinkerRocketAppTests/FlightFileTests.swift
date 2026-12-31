import CryptoKit
import XCTest
@testable import TinkerRocketApp

/// One flight file for a flight's logs (#2210 part 3). The cases are the
/// shared table tests_cpp/fixtures/app_behavior/flight_file.json, which
/// Android's FlightFileTest, the report's reader and the page's reader are
/// tested with too: the same flight makes the same bytes everywhere.
final class FlightFileTests: XCTestCase {

    private typealias Object = [String: Any]

    private var folder: URL!

    override func setUpWithError() throws {
        folder = FileManager.default.temporaryDirectory.appendingPathComponent("flightfile-\(UUID().uuidString)")
        try FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
    }

    override func tearDownWithError() throws {
        try? FileManager.default.removeItem(at: folder)
    }

    // MARK: - The shared cases

    private var fixtures: URL {
        var url = URL(fileURLWithPath: #filePath)
        for _ in 0..<3 { url.deleteLastPathComponent() }   // this file, TinkerRocketAppTests, TinkerRocketApp
        return url.appendingPathComponent("tests_cpp/fixtures/app_behavior")
    }

    private func cases(_ key: String) throws -> [Object] {
        let table = try SharedCases.file("flight_file.json")
        return try XCTUnwrap(table[key] as? [Object])
    }

    /// A file's bytes as the table gives them: `text`, or `size` bytes where
    /// byte i is (start + i * step) & 0xFF.
    private func bytes(_ file: Object) -> Data {
        if let text = file["text"] as? String { return Data(text.utf8) }
        let size = (file["size"] as? NSNumber)?.intValue ?? 0
        let start = (file["start"] as? NSNumber)?.intValue ?? 0
        let step = (file["step"] as? NSNumber)?.intValue ?? 0
        var out: [UInt8] = []
        for i in 0..<size { out.append(UInt8((start + i * step) & 0xFF)) }
        return Data(out)
    }

    private func number(_ value: Any?) -> Int? { (value as? NSNumber)?.intValue }

    /// The case's files written in a folder of its own, and the flight of them.
    private func flight(of c: Object, in name: String) throws -> FlightFile.Flight {
        let dir = folder.appendingPathComponent(name)
        try FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
        let files = try XCTUnwrap(c["files"] as? [Object])
        for file in files {
            let fileName = try XCTUnwrap(file["name"] as? String)
            let url = dir.appendingPathComponent(fileName)
            try FileManager.default.createDirectory(at: url.deletingLastPathComponent(), withIntermediateDirectories: true)
            try bytes(file).write(to: url)
        }
        let said = try XCTUnwrap(c["flight"] as? Object)
        let log = try XCTUnwrap(said["log"] as? String)
        var flight = FlightFile.Flight(log: dir.appendingPathComponent(log))
        if let summary = said["summary"] as? String { flight.summary = dir.appendingPathComponent(summary) }
        flight.rocket = said["rocket"] as? String
        flight.networkID = number(said["network_id"])
        flight.rocketID = number(said["rocket_id"])
        flight.flightID = number(said["flight_id"])
        for base in try XCTUnwrap(c["base_logs"] as? [Object]) {
            let baseName = try XCTUnwrap(base["log"] as? String)
            let basis = try XCTUnwrap(FlightPairing.Basis(rawValue: try XCTUnwrap(base["basis"] as? String)))
            flight.baseLogs.append(FlightFile.BaseLog(file: dir.appendingPathComponent(baseName), basis: basis))
        }
        return flight
    }

    private func sha256(_ data: Data) -> String {
        SHA256.hash(data: data).map { String(format: "%02x", $0) }.joined()
    }

    func testAFlightMakesTheFileTheTableSays() throws {
        let good = try cases("write").filter { $0["refused"] == nil }
        XCTAssertGreaterThanOrEqual(good.count, 4)
        for (index, c) in good.enumerated() {
            let name = try XCTUnwrap(c["name"] as? String)
            let madeBy = try XCTUnwrap(c["made_by"] as? String)
            let flight = try flight(of: c, in: "case\(index)")

            XCTAssertEqual(FlightFile.manifestText(flight, madeBy: madeBy), c["manifest"] as? String, name)

            let out = folder.appendingPathComponent("case\(index).trflight")
            try FlightFile.write(flight, madeBy: madeBy, to: out)
            let made = try Data(contentsOf: out)
            XCTAssertEqual(sha256(made), c["sha256"] as? String, name)
            let file = try XCTUnwrap(c["file"] as? String)
            XCTAssertEqual(made, try Data(contentsOf: fixtures.appendingPathComponent("flight_file/\(file)")), name)

            // Any reader of a zip with no compression gets the files back.
            let entries = try StoredZip.entries(made).get()
            let files = try XCTUnwrap(c["files"] as? [Object])
            XCTAssertEqual(entries.count, files.count + 1, name)
            XCTAssertEqual(entries[FlightFile.manifestName], Data((c["manifest"] as? String ?? "").utf8), name)
            for f in files {
                let fileName = try XCTUnwrap(f["name"] as? String)
                XCTAssertEqual(entries[fileName], bytes(f), "\(name): \(fileName)")
            }
        }
    }

    func testAFlightThatCannotBeOneFileIsRefused() throws {
        let refused = try cases("write").filter { $0["refused"] != nil }
        XCTAssertGreaterThanOrEqual(refused.count, 3)
        for (index, c) in refused.enumerated() {
            let name = try XCTUnwrap(c["name"] as? String)
            let files = try XCTUnwrap(c["files"] as? [Object])
            let names = files.compactMap { $0["name"] as? String }
            // A name with a folder in it cannot reach the writer, which takes
            // each file's own name: the check that refuses it is this one.
            let notPlain = names.filter { !FlightFile.plainName($0) }
            if names.contains(where: { $0.contains("/") }) {
                XCTAssertFalse(notPlain.isEmpty, name)
                continue
            }
            let flight = try flight(of: c, in: "refused\(index)")
            let out = folder.appendingPathComponent("refused\(index).trflight")
            XCTAssertThrowsError(try FlightFile.write(flight, madeBy: "test", to: out), name) { error in
                XCTAssertTrue(error is FlightFile.Failure, name)
            }
            XCTAssertFalse(FileManager.default.fileExists(atPath: out.path), "\(name): nothing is left")
        }
    }

    func testEveryFileOfTheTableIsInTheRepository() throws {
        // What the readers are tested with is what this writer is held to.
        for c in try cases("read") {
            let file = try XCTUnwrap(c["file"] as? String)
            XCTAssertTrue(FileManager.default.fileExists(atPath: fixtures.appendingPathComponent("flight_file/\(file)").path), file)
        }
    }

    // MARK: - Names

    func testOnlyAPlainFileNameGoesIn() {
        let good = ["flight_20261230_101500__a1cae150.bin", "lora_00012.bin", "a b.csv"]
        for name in good { XCTAssertTrue(FlightFile.plainName(name), name) }
        let long = String(repeating: "x", count: 201)
        let bad = ["", ".hidden", "a/b.bin", "a\\b.bin", "..", "manifest.json", "flüg.bin", "a\nb", long]
        for name in bad { XCTAssertFalse(FlightFile.plainName(name), name) }
    }

    func testAFileWithANameThatIsNotPlainIsRefused() throws {
        let log = folder.appendingPathComponent("flüg.bin")
        try Data("log".utf8).write(to: log)
        let out = folder.appendingPathComponent("out.trflight")
        XCTAssertThrowsError(try FlightFile.write(FlightFile.Flight(log: log), madeBy: "test", to: out)) { error in
            XCTAssertEqual(error as? FlightFile.Failure, .name("flüg.bin"))
        }
        XCTAssertFalse(FileManager.default.fileExists(atPath: out.path))
    }

    func testALogThatIsNotThereLeavesNoFile() throws {
        let out = folder.appendingPathComponent("out.trflight")
        let flight = FlightFile.Flight(log: folder.appendingPathComponent("flight_gone.bin"))
        XCTAssertThrowsError(try FlightFile.write(flight, madeBy: "test", to: out))
        XCTAssertFalse(FileManager.default.fileExists(atPath: out.path))
    }

    func testTheFlightFileIsNamedForItsLog() {
        let log = URL(fileURLWithPath: "/x/BinaryCache/flight_20261230_101500__a1cae150.bin")
        XCTAssertEqual(FlightFile.name(forLog: log), "flight_20261230_101500__a1cae150.trflight")
    }

    // MARK: - The file is the same whenever it is written

    func testTheSameFlightMakesTheSameFileTwice() throws {
        let c = try XCTUnwrap(try cases("write").first)
        let flight = try flight(of: c, in: "twice")
        let first = folder.appendingPathComponent("first.trflight")
        let second = folder.appendingPathComponent("second.trflight")
        try FlightFile.write(flight, madeBy: "test", to: first)
        // A file's date is no part of it.
        let later = Date().addingTimeInterval(86_400)
        try FileManager.default.setAttributes([.modificationDate: later], ofItemAtPath: flight.log.path)
        try FlightFile.write(flight, madeBy: "test", to: second)
        XCTAssertEqual(try Data(contentsOf: first), try Data(contentsOf: second))
    }
}
