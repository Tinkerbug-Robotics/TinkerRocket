import XCTest
@testable import TinkerRocketApp

/// The words of the Flights / LoRa Logs screen (#2157, T08-S1 to T08-S5),
/// against the cases both apps share
/// (tests_cpp/fixtures/app_behavior/files_text.json; the Android suite runs
/// the same file, FilesTextTest.kt).
@MainActor
final class FilesTextTests: XCTestCase {

    private struct File: Decodable {
        let empty: [Empty]
        let emptyTexts: [EmptyText]
        let failure: [Failure]
        let delete: [Delete]
        let size: [Size]
        let estimate: [Estimate]
        let progress: [Progress]
        let cannotStop: [CannotStop]
        let storage: Storage
        let savedOnPhone: String
        let on: [On]
    }
    private struct Empty: Decodable {
        let name: String
        let baseStation, telemetry, railOn: Bool
        let expect: String
    }
    private struct EmptyText: Decodable {
        let state: String
        let baseStation: Bool
        let title: String
        let text: String?
    }
    private struct Failure: Decodable {
        let reason: String
        let baseStation, telemetry, railOn: Bool
        let state, expect: String
    }
    private struct Delete: Decodable {
        let name, title: String
        let saved: [Bool]
        let baseStation: Bool
        let expect: String
    }
    private struct Size: Decodable { let bytes: Int; let expect: String }
    private struct Estimate: Decodable { let bytes: Int; let expect: String? }
    private struct Progress: Decodable {
        let name: String
        let total: Int
        let samples: [[Double]]
        let expect: String
    }
    private struct CannotStop: Decodable { let baseStation, started: Bool; let expect: String }
    private struct Storage: Decodable { let rule, deleted: String }
    private struct On: Decodable { let unitName: String; let expect: String? }

    private func file() throws -> File {
        var url = URL(fileURLWithPath: #filePath)
        for _ in 0..<3 { url.deleteLastPathComponent() }   // this file, TinkerRocketAppTests, TinkerRocketApp
        url.appendPathComponent("tests_cpp/fixtures/app_behavior/files_text.json")
        return try JSONDecoder().decode(File.self, from: Data(contentsOf: url))
    }

    func testWhatStandsWhereTheListWouldBe() throws {
        let file = try file()
        XCTAssertGreaterThanOrEqual(file.empty.count, 5, "the file lost its cases")
        for c in file.empty {
            XCTAssertEqual(FilesText.emptyState(baseStation: c.baseStation, hasReceivedTelemetry: c.telemetry,
                                                railOn: c.railOn).rawValue, c.expect, c.name)
        }
        XCTAssertGreaterThanOrEqual(file.emptyTexts.count, 4, "the file lost its cases")
        for c in file.emptyTexts {
            let state = try XCTUnwrap(FilesText.EmptyState(rawValue: c.state))
            XCTAssertEqual(FilesText.emptyTitle(state, baseStation: c.baseStation), c.title)
            XCTAssertEqual(FilesText.emptyText(state), c.text)
        }
    }

    func testAFailedDownloadSaysWhatToDo() throws {
        let cases = try file().failure
        for c in cases {
            let reason = try XCTUnwrap(DownloadFailure(rawValue: c.reason))
            XCTAssertEqual(FilesText.failure(reason, baseStation: c.baseStation, hasReceivedTelemetry: c.telemetry,
                                             railOn: c.railOn, state: c.state), c.expect)
        }
        XCTAssertEqual(Set(cases.map(\.reason)), Set(DownloadFailure.allCases.map(\.rawValue)))
    }

    func testDeletingSaysWhatThePhoneHas() throws {
        let cases = try file().delete
        XCTAssertGreaterThanOrEqual(cases.count, 9, "the file lost its cases")
        for c in cases {
            XCTAssertEqual(FilesText.delete(title: c.title, saved: c.saved, baseStation: c.baseStation), c.expect, c.name)
        }
    }

    func testSizesAndTimes() throws {
        let file = try file()
        XCTAssertGreaterThanOrEqual(file.progress.count, 9, "the file lost its cases")
        for c in file.size { XCTAssertEqual(FilesText.size(c.bytes), c.expect) }
        for c in file.estimate { XCTAssertEqual(FilesText.estimate(c.bytes), c.expect) }
        for c in file.progress {
            var rate = TransferRate()
            for s in c.samples { rate.note(s[0], received: Int(s[1])) }
            let received = Int(try XCTUnwrap(c.samples.last)[1])
            XCTAssertEqual(FilesText.progress(received: received, total: c.total,
                                              secondsLeft: rate.secondsLeft(total: c.total)), c.expect, c.name)
        }
    }

    /// The next file starts from nothing: the last one's speed says nothing
    /// about it.
    func testTheNextFileIsMeasuredAnew() {
        var rate = TransferRate()
        rate.note(0, received: 0)
        rate.note(100, received: 4_000_000)
        rate.note(110, received: 0)
        rate.note(112, received: 70_000)
        XCTAssertNil(rate.secondsLeft(total: 1_000_000))
    }

    func testADownloadCannotBeStopped() throws {
        for c in try file().cannotStop {
            XCTAssertEqual(FilesText.cannotStop(baseStation: c.baseStation, started: c.started), c.expect)
        }
    }

    func testTheStorageCard() throws {
        let storage = try file().storage
        XCTAssertEqual(FilesText.storageRule, storage.rule)
        XCTAssertEqual(FilesText.storageDeleted, storage.deleted)
    }

    func testThePhonesOwnFlights_andWhoseListThisIs() throws {
        let file = try file()
        XCTAssertEqual(FilesText.savedOnPhone, file.savedOnPhone)
        for c in file.on { XCTAssertEqual(FilesText.on(c.unitName), c.expect) }
    }
}
