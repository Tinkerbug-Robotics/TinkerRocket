import XCTest
@testable import TinkerRocketApp

/// What an update of one computer says when it fails, while it runs and when
/// it ends (#2157, GAP-U7 and GAP-U8), against the cases both apps share
/// (tests_cpp/fixtures/app_behavior/update_failures.json; the Android suite
/// runs the same file, UpdateFailureTest.kt).
final class UpdateFailureTests: XCTestCase {

    private struct File: Decodable {
        let failures: [Failure]
        let iphoneOnly: [Failure]
        let boardUpdate: [Board]
        let screen: Screen
        let pairRefusal: [Pair]
        let notFirmware: String
    }
    private struct Failure: Decodable {
        let name, kind, unit, message: String
        let detail, err, error, before, after: String?
        let whileChecking: Bool?
        let bytes, took, total, sent, timeoutS: Int?
    }
    private struct Board: Decodable { let computer, message, expect: String; let detail: String? }
    private struct Pair: Decodable { let refusal, text: String }
    private struct Screen: Decodable {
        struct Unit: Decodable { let unit, text: String }
        struct Restart: Decodable { let unit, text: String; let reconnectS: Int }
        struct WentBack: Decodable { let unit, version, text: String }
        struct Flash: Decodable { let failed, targetIsFC: Bool; let name, text: String }
        let reading, sending, updated, wentBackTitle, notReportedTitle, failed: String
        let previous, nowRunning, versionNotReported: String
        let checking, notReported, keepNear, firmwareLabel: [Unit]
        let restarting: [Restart]
        let wentBack: [WentBack]
        let flash: [Flash]
    }

    private func file() throws -> File {
        var url = URL(fileURLWithPath: #filePath)
        for _ in 0..<3 { url.deleteLastPathComponent() }   // this file, TinkerRocketAppTests, TinkerRocketApp
        url.appendPathComponent("tests_cpp/fixtures/app_behavior/update_failures.json")
        return try JSONDecoder().decode(File.self, from: Data(contentsOf: url))
    }

    private func unit(_ raw: String) throws -> UpdateUnit {
        try XCTUnwrap(UpdateUnit(rawValue: raw), "no unit \(raw)")
    }

    private func failure(_ c: Failure) throws -> UpdateFailure {
        let u = try unit(c.unit)
        switch c.kind {
        case "cancelled":
            return UpdateFailureText.cancelled(u, whileChecking: try XCTUnwrap(c.whileChecking))
        case "fileTooSmall":
            return UpdateFailureText.fileTooSmall(u, bytes: try XCTUnwrap(c.bytes))
        case "fileUnreadable":
            return UpdateFailureText.fileUnreadable(u, error: try XCTUnwrap(c.error))
        case "fileChanged":
            return UpdateFailureText.fileChanged(u, before: try XCTUnwrap(c.before), after: try XCTUnwrap(c.after))
        case "notConnected":
            return UpdateFailureText.notConnected(u)
        case "startRefused":
            return UpdateFailureText.startRefused(u, err: c.err)
        case "startNotAnswered":
            return UpdateFailureText.startNotAnswered(u, timeoutS: try XCTUnwrap(c.timeoutS))
        case "transferRefused":
            return UpdateFailureText.transferRefused(u, err: c.err, took: try XCTUnwrap(c.took),
                                                     total: try XCTUnwrap(c.total))
        case "linkLost":
            return UpdateFailureText.linkLost(u, sent: try XCTUnwrap(c.sent), total: try XCTUnwrap(c.total))
        case "writeFailed":
            return UpdateFailureText.writeFailed(u, sent: try XCTUnwrap(c.sent), total: try XCTUnwrap(c.total),
                                                 error: c.error)
        case "checkFailed":
            return UpdateFailureText.checkFailed(u, err: c.err, took: try XCTUnwrap(c.took),
                                                 total: try XCTUnwrap(c.total))
        case "checkStalled":
            return UpdateFailureText.checkStalled(u, timeoutS: try XCTUnwrap(c.timeoutS))
        case "checkSilent":
            return UpdateFailureText.checkSilent(u, timeoutS: try XCTUnwrap(c.timeoutS))
        case "notBack":
            return UpdateFailureText.notBack(u, timeoutS: try XCTUnwrap(c.timeoutS))
        default:
            XCTFail("no failure of kind \(c.kind)")
            return UpdateFailure("")
        }
    }

    func testEveryFailureHasItsSentence() throws {
        let f = try file()
        XCTAssertGreaterThanOrEqual(f.failures.count, 35, "the file lost its cases")
        XCTAssertGreaterThanOrEqual(f.iphoneOnly.count, 2, "the file lost its cases")
        for c in f.failures + f.iphoneOnly {
            XCTAssertEqual(try failure(c), UpdateFailure(c.message, c.detail), c.name)
        }
        // Every kind this app can raise is in the file.
        XCTAssertEqual(Set((f.failures + f.iphoneOnly).map(\.kind)),
                       ["cancelled", "fileTooSmall", "fileUnreadable", "fileChanged", "notConnected",
                        "startRefused", "startNotAnswered", "transferRefused", "linkLost", "writeFailed",
                        "checkFailed", "checkStalled", "checkSilent", "notBack"])
    }

    /// No sentence of a failure says "device", a protocol word, or how to build firmware.
    func testNoSentenceUsesProtocolWords() throws {
        let f = try file()
        let banned = ["OTA", "SHA", "chunk", "offset", "Device", "device", "power-cycl", "reboot", "image"]
        for c in f.failures + f.iphoneOnly {
            for word in banned {
                XCTAssertFalse(c.message.contains(word), "\"\(word)\" in: \(c.message)")
            }
        }
    }

    func testAWholeBoardUpdateNamesTheComputerFirst() throws {
        let cases = try file().boardUpdate
        XCTAssertGreaterThanOrEqual(cases.count, 2, "the file lost its cases")
        for c in cases {
            XCTAssertEqual(UpdateFailureText.inBoardUpdate(computer: c.computer, UpdateFailure(c.message, c.detail)),
                           c.expect)
        }
    }

    func testTheScreensWords() throws {
        let s = try file().screen
        XCTAssertEqual(UpdateScreenText.reading, s.reading)
        XCTAssertEqual(UpdateScreenText.sending, s.sending)
        XCTAssertEqual(UpdateScreenText.updated, s.updated)
        XCTAssertEqual(UpdateScreenText.wentBackTitle, s.wentBackTitle)
        XCTAssertEqual(UpdateScreenText.notReportedTitle, s.notReportedTitle)
        XCTAssertEqual(UpdateScreenText.failed, s.failed)
        XCTAssertEqual(UpdateScreenText.previous, s.previous)
        XCTAssertEqual(UpdateScreenText.nowRunning, s.nowRunning)
        XCTAssertEqual(UpdateScreenText.versionNotReported, s.versionNotReported)
        for c in s.checking { XCTAssertEqual(UpdateScreenText.checking(try unit(c.unit)), c.text) }
        for c in s.restarting {
            XCTAssertEqual(UpdateScreenText.restarting(try unit(c.unit), reconnectS: c.reconnectS), c.text)
        }
        for c in s.wentBack {
            XCTAssertEqual(UpdateScreenText.wentBack(try unit(c.unit), version: c.version), c.text)
        }
        for c in s.notReported { XCTAssertEqual(UpdateScreenText.notReported(try unit(c.unit)), c.text) }
        for c in s.keepNear { XCTAssertEqual(UpdateScreenText.keepNear(try unit(c.unit)), c.text) }
        for c in s.firmwareLabel { XCTAssertEqual(UpdateScreenText.firmwareLabel(try unit(c.unit)), c.text) }
        XCTAssertGreaterThanOrEqual(s.flash.count, 4, "the file lost its cases")
        for c in s.flash {
            XCTAssertEqual(UpdateScreenText.flash(failed: c.failed, targetIsFC: c.targetIsFC, name: c.name), c.text)
        }
    }

    func testWhyTwoFilesAreNotAPair() throws {
        let cases = try file().pairRefusal
        XCTAssertEqual(cases.count, 5)
        for c in cases {
            XCTAssertEqual(try XCTUnwrap(RocketUpdatePairRefusal(rawValue: c.refusal)).message, c.text)
        }
    }

    func testAFileThatIsNotFirmware() throws {
        guard case .refuse(_, let why) = EspImage.check(Data(repeating: 0, count: 600),
                                                        expectedProject: EspImage.projectOC) else {
            return XCTFail("a file of zeros is not firmware")
        }
        XCTAssertEqual(why, try file().notFirmware)
    }

    func testABaseStationHasOneComputer() {
        XCTAssertEqual(UpdateUnit.of(targetIsFC: false, isBaseStation: true), .baseStation)
        XCTAssertEqual(UpdateUnit.of(targetIsFC: true, isBaseStation: true), .baseStation)
        XCTAssertEqual(UpdateUnit.of(targetIsFC: true, isBaseStation: false), .flightComputer)
        XCTAssertEqual(UpdateUnit.of(targetIsFC: false, isBaseStation: false), .outComputer)
    }
}
