import XCTest
@testable import TinkerRocketApp

/// The box a Board ID is changed in, against the cases both apps share
/// (tests_cpp/fixtures/app_behavior/board_id.json, whose `_comment` is the
/// format). Android twin: BoardIdDraftTest.kt. The box itself: MyDevicesTests.
final class BoardIDDraftTests: XCTestCase {

    private typealias Object = [String: Any]

    private func fixture() throws -> Object {
        var url = URL(fileURLWithPath: #filePath)
        for _ in 0..<3 { url.deleteLastPathComponent() }   // this file, TinkerRocketAppTests, TinkerRocketApp
        url.appendPathComponent("tests_cpp/fixtures/app_behavior/board_id.json")
        return try XCTUnwrap(JSONSerialization.jsonObject(with: Data(contentsOf: url)) as? Object)
    }

    func testTheSharedCases() throws {
        let others: [(id: UInt8, name: String)] = [(1, "Beetle"), (4, "Backup"), (4, "Spare")]
        let cases = try XCTUnwrap(fixture()["cases"] as? [Object])
        XCTAssertGreaterThanOrEqual(cases.count, 14, "the file lost its cases")
        for one in cases {
            let name = try XCTUnwrap(one["name"] as? String)
            var draft = BoardIDDraft(current: try XCTUnwrap(one["current"] as? UInt8), free: one["free"] as? UInt8 ?? 9)
            if let typed = one["type"] as? String { draft.text = typed }
            XCTAssertEqual(draft.text, one["shows"] as? String, name)
            XCTAssertEqual(draft.canSave ? draft.value : nil, one["saves"] as? UInt8, name)
            XCTAssertEqual(draft.caption(connected: true).refused, one["refused"] as? Bool, name)
            XCTAssertEqual(draft.taken(by: others), one["taken"] as? String, name)
        }
    }

    func testTheWords() throws {
        let draft = BoardIDDraft(current: 3, free: 1)
        var refused = draft
        refused.text = "0"
        XCTAssertEqual([
            "title": BoardIDText.title, "change": BoardIDText.change, "notSet": BoardIDText.label(0, queued: false),
            "set": BoardIDText.label(3, queued: false), "queued": BoardIDText.label(3, queued: true),
            "refused": refused.caption(connected: true).text, "connected": draft.caption(connected: true).text,
            "offline": draft.caption(connected: false).text,
        ], try fixture()["texts"] as? [String: String])
    }
}
