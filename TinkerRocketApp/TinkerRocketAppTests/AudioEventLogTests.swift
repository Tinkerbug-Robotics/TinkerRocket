//
//  AudioEventLogTests.swift
//  TinkerRocketAppTests
//
//  The audio record (#2052): each event is one stamped line, the record
//  keeps only the newest lines, a burst of the same event takes one line,
//  and the lines survive a restart of the app.
//

import XCTest
@testable import TinkerRocketApp

final class AudioEventLogTests: XCTestCase {

    private var url: URL!
    private var clock = Date(timeIntervalSince1970: 1_800_000_000)
    private var state = "front"

    override func setUp() {
        super.setUp()
        url = FileManager.default.temporaryDirectory
            .appendingPathComponent("AudioEventLogTests-\(UUID().uuidString)")
            .appendingPathComponent("AudioEvents.log")
    }

    override func tearDown() {
        try? FileManager.default.removeItem(at: url.deletingLastPathComponent())
        super.tearDown()
    }

    private func makeLog() -> AudioEventLog {
        AudioEventLog(url: url, now: { self.clock }, appState: { self.state })
    }

    func testEventIsOneLineWithTimeAndAppState() {
        let log = makeLog()
        state = "background"
        log.record("interruption began: another audio session")

        XCTAssertEqual(log.lines.count, 1)
        let line = log.lines[0]
        XCTAssertTrue(line.hasSuffix(" [background] interruption began: another audio session"), line)
        // "yyyy-MM-dd HH:mm:ss.SSS" comes first.
        XCTAssertEqual(line.prefix(4), "2027")
        XCTAssertEqual(line.split(separator: " ")[1].count, 12)
    }

    func testKeepsOnlyTheNewestLines() {
        let log = makeLog()
        for i in 0..<(AudioEventLog.capacity + 25) {
            log.record("event \(i)")
        }
        XCTAssertEqual(log.lines.count, AudioEventLog.capacity)
        XCTAssertTrue(log.lines.first!.hasSuffix("event 25"))
        XCTAssertTrue(log.lines.last!.hasSuffix("event \(AudioEventLog.capacity + 24)"))
    }

    func testSameEventInARowTakesOneLine() {
        let log = makeLog()
        log.record("route change: category change")
        log.record("route change: category change")
        log.record("route change: category change")
        XCTAssertEqual(log.lines.count, 1)
        XCTAssertTrue(log.lines[0].hasSuffix("route change: category change (x3)"), log.lines[0])

        // Another event, or the same one from another app state, starts a line.
        log.record("session on (route change)")
        state = "background"
        log.record("session on (route change)")
        XCTAssertEqual(log.lines.count, 3)
    }

    func testLinesSurviveARestart() {
        let first = makeLog()
        first.record("app to background; flag on")
        first.record("interruption began: route disconnected")

        let second = makeLog()
        XCTAssertEqual(second.lines, first.lines)
        second.record("app coming to front; flag off")
        XCTAssertEqual(second.lines.count, 3)

        let onDisk = try? String(contentsOf: url, encoding: .utf8)
        XCTAssertEqual(onDisk, second.lines.joined(separator: "\n") + "\n")
    }

    func testNoFileMeansMemoryOnly() {
        let log = AudioEventLog(url: nil, now: { self.clock }, appState: { "front" })
        log.record("session on (app asked)")
        XCTAssertEqual(log.lines.count, 1)
        XCTAssertFalse(FileManager.default.fileExists(atPath: url.path))
    }

    func testInterruptionReasonNames() {
        XCTAssertEqual(AudioEventText.interruptionReason(nil), "not given")
        XCTAssertEqual(AudioEventText.interruptionReason(0), "another audio session")
        XCTAssertEqual(AudioEventText.interruptionReason(1), "app was suspended")
        XCTAssertEqual(AudioEventText.interruptionReason(2), "built-in mic muted")
        XCTAssertEqual(AudioEventText.interruptionReason(4), "route disconnected")
        XCTAssertEqual(AudioEventText.interruptionReason(9), "reason 9")
    }

    func testRouteChangeReasonNames() {
        XCTAssertEqual(AudioEventText.routeChangeReason(nil), "not given")
        XCTAssertEqual(AudioEventText.routeChangeReason(1), "new device available")
        XCTAssertEqual(AudioEventText.routeChangeReason(2), "old device unavailable")
        XCTAssertEqual(AudioEventText.routeChangeReason(3), "category change")
        XCTAssertEqual(AudioEventText.routeChangeReason(8), "route configuration change")
        XCTAssertEqual(AudioEventText.routeChangeReason(5), "reason 5")
    }
}
