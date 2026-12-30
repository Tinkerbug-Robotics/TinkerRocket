import XCTest
@testable import TinkerRocketApp

/// A board's file list, a page at a time, and the flight ID in a rocket's
/// entries (#1144, #2210). Android's FileListPagingTest plays the same cases
/// from tests_cpp/fixtures/app_behavior/file_list_paging.json.
final class FileListPagingTests: XCTestCase {

    private struct PerPage: Decodable { let name: String; let budget: Int; let baseStation: Bool; let expect: Int }
    private struct Paging: Decodable {
        let name: String; let asked: Int; let served: [Int]; let full: [Int]; let more: [Bool]
        let flights: Int; let pages: Int
    }
    private struct Entries: Decodable { let name: String; let page: String; let names: [String]; let flightIds: [Int?] }
    private struct Fixture: Decodable { let perPage: [PerPage]; let paging: [Paging]; let entries: [Entries] }

    private func fixture() throws -> Fixture {
        let url = URL(fileURLWithPath: #filePath)
            .deletingLastPathComponent().deletingLastPathComponent().deletingLastPathComponent()
            .appendingPathComponent("tests_cpp/fixtures/app_behavior/file_list_paging.json")
        return try JSONDecoder().decode(Fixture.self, from: Data(contentsOf: url))
    }

    func testThePageSizeToAskFor() throws {
        let cases = try fixture().perPage
        XCTAssertGreaterThanOrEqual(cases.count, 11)
        for c in cases {
            XCTAssertEqual(FileListPaging.perPage(budgetBytes: c.budget, baseStation: c.baseStation), c.expect, c.name)
        }
    }

    func testAFullPageAndWhetherAnotherFollows() throws {
        let cases = try fixture().paging
        XCTAssertGreaterThanOrEqual(cases.count, 8)
        for c in cases {
            var largest = 0
            for (i, count) in c.served.enumerated() {
                largest = max(largest, count)
                let full = FileListPaging.fullPage(asked: c.asked, largestServed: largest)
                XCTAssertEqual(full, c.full[i], "\(c.name), page \(i + 1)")
                XCTAssertEqual(FileListPaging.hasMore(count: count, fullPage: full), c.more[i], "\(c.name), page \(i + 1)")
            }
            let full = FileListPaging.fullPage(asked: c.asked, largestServed: largest)
            XCTAssertEqual(FilePageNavigator.totalPages(forFileCount: c.flights, pageSize: full), c.pages, c.name)
        }
    }

    func testTheFlightIDInAnEntry() throws {
        let cases = try fixture().entries
        XCTAssertGreaterThanOrEqual(cases.count, 5)
        for c in cases {
            let files = try JSONDecoder().decode([FileInfo].self, from: Data(c.page.utf8))
            XCTAssertEqual(files.map(\.name), c.names, c.name)
            XCTAssertEqual(files.map { $0.flightID.map(Int.init) }, c.flightIds, c.name)
        }
    }

    /// A list the app cannot read is still refused whole: only the ID is forgiven.
    func testABadNameOrSizeStillFailsThePage() {
        for page in [#"[{"name":"a.bin","size":-1}]"#, #"[{"name":7,"size":1}]"#, #"[{"size":1}]"#] {
            XCTAssertThrowsError(try JSONDecoder().decode([FileInfo].self, from: Data(page.utf8)), page)
        }
    }
}
