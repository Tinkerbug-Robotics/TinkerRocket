import UIKit
import XCTest
@testable import TinkerRocketApp

/// The app's working copies of flights: a download on its way to the cache, the
/// CSV of a conversion, what a share sheet hands out. They all stayed in the
/// temporary folder, for good: 1.8 GB of them on one phone.
@MainActor
final class TemporaryFlightFilesTests: XCTestCase {

    /// The test's own Documents, with a temporary folder in it for the clean-up.
    private var documents: URL!
    private var cache: FileCache!
    /// No other test has a flight of this name.
    private var flight = ""
    private var saved: String { flight + "__a1cae150" }
    /// The app's own temporary folder, which downloads and shares use.
    private let temporary = FileManager.default.temporaryDirectory
    private var before: Set<String> = []
    private var window: UIWindow?

    override func setUp() async throws {
        flight = "flight_\(UUID().uuidString.prefix(8))"
        documents = FileManager.default.urls(for: .cachesDirectory, in: .userDomainMask)[0]
            .appendingPathComponent("TemporaryFlightFilesTests-\(UUID().uuidString)")
        cache = FileCache(documentsURL: documents)
        before = Set(workingCopies())
    }

    override func tearDown() async throws {
        window?.isHidden = true
        window?.rootViewController = nil
        window = nil
        for path in workingCopies() { try? FileManager.default.removeItem(at: temporary.appendingPathComponent(path)) }
        for folder in ["BinaryCache", "CSVCache"] { try lock(folder, false) }
        try FileManager.default.removeItem(at: documents)
    }

    // MARK: - Downloads

    func testADownloadAndItsConversionLeaveNothingBehind() async throws {
        let bytes = WireFixtures.data("csv/tiny_flight.bin")
        let done = await download(flight + ".bin", bytes)
        XCTAssertTrue(done)
        XCTAssertEqual(try contents("BinaryCache/\(saved).bin"), bytes)
        XCTAssertEqual(try contents("CSVCache/\(saved).csv").split(separator: UInt8(ascii: "\n")).count, 162)
        XCTAssertNoThrow(try JSONSerialization.jsonObject(with: contents("CSVCache/\(saved).json")))
        // The conversion's folder goes just after the app hears that it is over.
        for _ in 0..<300 where !workingCopies().isEmpty { await settle(0.1) }
        XCTAssertEqual(workingCopies(), [])
    }

    /// A base station's log, and what an older base station sends: a CSV.
    func testABaseStationsLogLeavesNothingBehind() async throws {
        let bytes = WireFixtures.data("csv/bs_tiny.bin")
        var done = await download(flight + ".bin", bytes, baseStation: true)
        XCTAssertTrue(done)
        XCTAssertEqual(try contents("BinaryCache/\(flight).bin"), bytes)
        XCTAssertFalse(try contents("CSVCache/\(flight).csv").isEmpty)
        XCTAssertEqual(workingCopies(), [])

        done = await download(flight + "_2.csv", Data("time,rssi\n1,-40\n".utf8), baseStation: true)
        XCTAssertTrue(done)
        XCTAssertEqual(try text("CSVCache/\(flight)_2.csv"), "time,rssi\n1,-40\n")
        XCTAssertEqual(workingCopies(), [])
    }

    /// The temporary file is the only copy of the flight then. The saved one it
    /// was to replace stays as well.
    func testAFlightThatCannotBeSavedIsKept() async throws {
        try put("an older download", "BinaryCache/\(saved).bin")
        try lock("BinaryCache")
        let bytes = WireFixtures.data("csv/tiny_flight.bin")
        let done = await download(flight + ".bin", bytes)
        XCTAssertFalse(done)
        let kept = try XCTUnwrap(workingCopies().first { $0.hasSuffix("/\(flight).bin") }, "\(workingCopies())")
        XCTAssertEqual(try Data(contentsOf: temporary.appendingPathComponent(kept)), bytes)
        XCTAssertEqual(try text("BinaryCache/\(saved).bin"), "an older download")
    }

    func testACSVThatCannotBeSavedIsKept() async throws {
        try lock("CSVCache")
        let bytes = WireFixtures.data("csv/tiny_flight.bin")
        let done = await download(flight + ".bin", bytes)
        XCTAssertFalse(done)
        XCTAssertEqual(try contents("BinaryCache/\(saved).bin"), bytes)
        XCTAssertTrue(workingCopies().contains { $0.hasSuffix("/\(saved).csv") }, "\(workingCopies())")
    }

    // MARK: - Sharing

    /// iOS also reports a share as over when someone backs out of one way to
    /// share, with the sheet still up for another.
    func testTheCopiesToShareGoWithTheSheet() async throws {
        let sheet = try sheetForTheFlight()
        XCTAssertEqual(shared(), ["\(saved).bin", "\(saved).csv"])

        let page = UIViewController()
        let scene = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first
        window = UIWindow(windowScene: try XCTUnwrap(scene))
        window?.rootViewController = page
        window?.makeKeyAndVisible()
        page.present(sheet, animated: false)
        for _ in 0..<300 where sheet.presentingViewController == nil { await settle(0.1) }
        sheet.completionWithItemsHandler?(.mail, false, nil, nil)
        XCTAssertEqual(shared(), ["\(saved).bin", "\(saved).csv"])

        page.dismiss(animated: false)
        for _ in 0..<300 where sheet.presentingViewController != nil { await settle(0.1) }
        // From iOS 26.5 on, iOS has reported by now that nobody chose a way to
        // share, and has let go of the handler. Earlier versions report
        // nothing for a sheet that the app closes itself.
        sheet.completionWithItemsHandler?(nil, false, nil, nil)
        XCTAssertEqual(workingCopies(), [])
        XCTAssertEqual(try text("BinaryCache/\(saved).bin"), "flight")
        XCTAssertEqual(try text("CSVCache/\(saved).csv"), "table")
    }

    /// An AirDrop may still be sending them. iOS reports one as its sheet
    /// closes, and nothing after it: it calls a sheet's handler once.
    func testTheCopiesOfAnAirDropStay() throws {
        let sheet = try sheetForTheFlight()
        sheet.completionWithItemsHandler?(.airDrop, true, nil, nil)
        XCTAssertEqual(shared(), ["\(saved).bin", "\(saved).csv"])
    }

    /// #2210: a rocket's flight goes as one flight file, written for the
    /// share; a base station's log goes as the files it is.
    func testAFlightIsHandedOutAsOneFlightFile() throws {
        try put("flight", "BinaryCache/\(saved).bin")
        try put("table", "CSVCache/\(saved).csv")
        try put("heard", "BinaryCache/lora_\(flight).bin")
        try put("table", "CSVCache/lora_\(flight).csv")
        let flights = cache.listCachedFlights()
        XCTAssertEqual(flights.count, 2)

        _ = ShareHelper.sheet(forFlights: flights.filter { $0.type == .rocket })
        XCTAssertEqual(shared(), ["\(saved).trflight"])
        let folders = workingCopies().filter { $0.hasSuffix(".trflight") }
        let made = try Data(contentsOf: temporary.appendingPathComponent(try XCTUnwrap(folders.first)))
        let entries = try StoredZip.entries(made).get()
        XCTAssertEqual(entries["\(saved).bin"], Data("flight".utf8))
        XCTAssertNotNil(entries[FlightFile.manifestName])
        XCTAssertEqual(entries.count, 2)

        _ = ShareHelper.sheet(forFlights: flights.filter { $0.type == .loraLog })
        let all = workingCopies().map { ($0 as NSString).lastPathComponent }
        XCTAssertTrue(all.contains("lora_\(flight).bin"))
        XCTAssertTrue(all.contains("lora_\(flight).csv"))
        XCTAssertEqual(all.filter { $0.hasSuffix(".trflight") }.count, 1)
    }

    // MARK: - The clean-up at the start

    /// #2210: a flight file left by a share is made from the saved logs, so
    /// no saved file has its bytes. It goes when its flight is saved, and
    /// stays when it may be all there is of the flight.
    func testTheCleanUpRemovesAFlightFileOfASavedFlight() throws {
        try put("flight", "BinaryCache/flight_3__a1cae150.bin")
        try put("a zip", "tmp/Flights-1/share-1/flight_3__a1cae150.trflight")
        try put("a zip", "tmp/Flights-1/share-2/flight_4__a1cae150.trflight")
        try put("a zip", "tmp/Flights-1/download-1/flight_3__a1cae150.trflight")
        cleanUp()
        XCTAssertEqual(paths(in: documents.appendingPathComponent("tmp")), [
            "Flights-1",
            "Flights-1/download-1", "Flights-1/download-1/flight_3__a1cae150.trflight",
            "Flights-1/share-2", "Flights-1/share-2/flight_4__a1cae150.trflight",
        ])
    }

    /// What versions of the app from before left: straight in the temporary
    /// folder, a download under the board's name for it, which has no unit ID.
    func testTheCleanUpRemovesCopiesOfWhatIsSaved() throws {
        try put("flight", "BinaryCache/flight_3__a1cae150.bin")
        try put("table", "CSVCache/flight_3__a1cae150.csv")
        try put("numbers", "CSVCache/flight_3__a1cae150.json")
        try put("flight", "tmp/flight_3.bin")
        try put("flight", "tmp/flight_3__a1cae150.bin")
        try put("table", "tmp/flight_3__a1cae150.csv")
        try put("numbers", "tmp/flight_3__a1cae150.json")
        let files = paths(in: documents).filter { !$0.hasPrefix("tmp/") }
        cleanUp()
        XCTAssertEqual(paths(in: documents), files)
    }

    /// A copy whose flight is not saved may be the only one. A name says
    /// nothing: another board can have a flight_3.bin, of the same size, too.
    func testTheCleanUpKeepsWhatIsNotSaved() throws {
        try put("flight", "BinaryCache/flight_3__a1cae150.bin")
        try put("flight", "BinaryCache/flight_5.bin")
        try put("table", "CSVCache/flight_3__a1cae150.csv")
        try put("fl1ght", "tmp/flight_3.bin")
        try put("fligh", "tmp/flight_3__a1cae150.bin")
        try put("t4ble", "tmp/flight_3__a1cae150.csv")
        try put("the only one", "tmp/flight_4.bin")
        try put("fligh7", "tmp/flight_5.bin")
        try put("flight", "tmp/not the app's/flight_3.bin")
        let files = paths(in: documents)
        cleanUp()
        XCTAssertEqual(paths(in: documents), files)
    }

    /// The app was ended during a share, during two conversions, and when a
    /// flight could not be saved.
    func testTheCleanUpGoesThroughTheFoldersOfEarlierLaunches() throws {
        try put("flight", "BinaryCache/flight_3__a1cae150.bin")
        try put("flight", "tmp/Flights-1/share-1/flight_3__a1cae150.bin")
        try put("half a tab", "tmp/Flights-1/conversion-1/flight_3__a1cae150.csv")
        try put("half a tab", "tmp/Flights-2/conversion-1/flight_4__a1cae150.csv")
        try put("the only one", "tmp/Flights-2/download-1/flight_4.bin")
        try put("half a tab", "tmp/Flights-2/share-1/flight_3__a1cae150.csv")
        try put("flight", "tmp/Flights-2/share-2/flight_3__a1cae150.bin")
        cleanUp()
        XCTAssertEqual(paths(in: documents.appendingPathComponent("tmp")), [
            "Flights-2",
            "Flights-2/conversion-1", "Flights-2/conversion-1/flight_4__a1cae150.csv",
            "Flights-2/download-1", "Flights-2/download-1/flight_4.bin",
            "Flights-2/share-1", "Flights-2/share-1/flight_3__a1cae150.csv",
        ])
    }

    /// They are in use, or soon will be.
    func testTheCleanUpLeavesTheFilesOfThisLaunch() throws {
        try put("flight", "BinaryCache/flight_3__a1cae150.bin")
        let folder = documents.appendingPathComponent("tmp")
        for use in [TemporaryFlightFiles.Use.download, .conversion, .share] {
            let own = try TemporaryFlightFiles.makeFolder(for: use, in: folder)
            try Data("flight".utf8).write(to: own.appendingPathComponent("flight_3__a1cae150.bin"))
        }
        _ = try TemporaryFlightFiles.makeFolder(for: .download, in: folder)
        let files = paths(in: folder)
        cleanUp()
        XCTAssertEqual(paths(in: folder), files)
    }

    // MARK: - Helpers

    /// Downloads a file as the list of a board's files does, and waits for its
    /// conversion. Whether that worked.
    private func download(_ name: String, _ bytes: Data, baseStation: Bool = false) async -> Bool {
        let device = BLEDevice(peripheral: nil, name: baseStation ? "TR-B-Test" : "TR-R-Test")
        let peripheral = StandInPeripheral()
        peripheral.device = device
        device.writeForTesting(to: peripheral, peripheral.characteristic)
        device.isConnected = true
        device.unitID = "a1cae150"

        var result = false
        let over = expectation(description: "the download is over")
        device.downloadAndCacheFlight(name, cache: cache) { result = $0; over.fulfill() }
        // One piece: its offset, its length, and that it is the last.
        let length = withUnsafeBytes(of: UInt16(bytes.count).littleEndian) { Data($0) }
        device.handleFileChunkForTesting(Data(count: 4) + length + [1] + bytes)
        await fulfillment(of: [over], timeout: 30)
        return result
    }

    /// A share sheet for a saved flight and its table.
    private func sheetForTheFlight() throws -> UIActivityViewController {
        try put("flight", "BinaryCache/\(saved).bin")
        try put("table", "CSVCache/\(saved).csv")
        return ShareHelper.sheet(for: ["BinaryCache/\(saved).bin", "CSVCache/\(saved).csv"]
            .map(documents.appendingPathComponent))
    }

    /// The names of the copies that share sheets hand out.
    private func shared() -> [String] {
        workingCopies().map { ($0 as NSString).lastPathComponent }.filter { $0.hasPrefix(flight) }
    }

    private func cleanUp() {
        TemporaryFlightFiles.removeLeftovers(in: documents.appendingPathComponent("tmp"), savedIn: cache)
    }

    /// What the app's temporary folder has got since the test began: files of
    /// this flight, and the folders of their uses.
    private func workingCopies() -> [String] {
        let all = (try? FileManager.default.contentsOfDirectory(atPath: temporary.path)) ?? []
        return all.flatMap { name in
            name.hasPrefix("Flights-")
                ? paths(in: temporary.appendingPathComponent(name)).map { name + "/" + $0 }
                : name.contains(flight) ? [name] : []
        }.filter { !before.contains($0) }
    }

    /// Every file and folder in `folder`, by its path in it.
    private func paths(in folder: URL) -> [String] {
        (FileManager.default.enumerator(atPath: folder.path)?.allObjects as? [String] ?? []).sorted()
    }

    private func put(_ text: String, _ path: String) throws {
        let file = documents.appendingPathComponent(path)
        try FileManager.default.createDirectory(at: file.deletingLastPathComponent(), withIntermediateDirectories: true)
        try Data(text.utf8).write(to: file)
    }

    private func contents(_ path: String) throws -> Data {
        try Data(contentsOf: documents.appendingPathComponent(path))
    }

    private func text(_ path: String) throws -> String { String(decoding: try contents(path), as: UTF8.self) }

    /// Nothing can be saved in this folder of the cache.
    private func lock(_ folder: String, _ locked: Bool = true) throws {
        try FileManager.default.setAttributes([.posixPermissions: locked ? 0o500 : 0o700],
                                              ofItemAtPath: documents.appendingPathComponent(folder).path)
    }
}
