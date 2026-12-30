import XCTest
@testable import TinkerRocketApp

/// What a frequency scan means and what it covers (#2157 `GAP-U21`), against
/// the cases both apps share (tests_cpp/fixtures/app_behavior/scan_answer.json;
/// the Android suite runs the same file, ScanAnswerTest.kt).
@MainActor
final class ScanAnswerTests: XCTestCase {

    private struct File: Decodable {
        struct Scan: Decodable { let start, step: Float; let count, level: Int; let at: [String: Int]? }
        struct Answer: Decodable {
            let name: String
            let scan: Scan
            let hopping: Bool
            let region: UInt8?
            let bw, current: Float?
            let own, others: Bool?
            let offers: Int?
            let expect: Expected?
            let moveTo: Float?
            let noisy: Int?
        }
        /// [it is a warning, title, detail]
        struct Expected: Decodable {
            let warns: Bool, title, detail: String
            init(from decoder: Decoder) throws {
                var list = try decoder.unkeyedContainer()
                warns = try list.decode(Bool.self)
                title = try list.decode(String.self)
                detail = try list.decode(String.self)
            }
        }
        struct Range: Decodable {
            let name: String
            let region: UInt8?
            let bw: Float?
            let hopping: Bool
            let range: [Double]
            let channels: Int
            let text: String
        }
        struct Problem: Decodable { let range: [Double]; let dwell: Double; let expect: String? }
        struct Typed: Decodable {
            let text: String, number: Double
            init(from decoder: Decoder) throws {
                var list = try decoder.unkeyedContainer()
                text = try list.decode(String.self)
                number = try list.decode(Double.self)
            }
        }
        struct Wait: Decodable { let channels: Int; let dwell, seconds: Double }
        struct Pick: Decodable { let name: String; let offer: [Float]; let pick, moveTo, current, expect: Float? }
        struct Card<Case: Decodable>: Decodable { let title: String; let cases: [Case] }
        struct Intro: Decodable { let channels: Int; let dwell: Double; let expect: String }
        struct Running: Decodable { let left: Int?; let channels: Int; let dwell: Double; let expect: String; let done: Double? }
        struct Row: Decodable { let mhz: Float; let quietest, now, noisy: Bool; let expect: String }
        struct Change: Decodable { let mhz: Float; let button, title, message: String }
        let answers: [Answer]
        let ranges: [Range]
        let problems: [Problem]
        let numbers: [Typed]
        let waits: [Wait]
        let picks: [Pick]
        let bars: [[Int]]
        let intro: Card<Intro>
        let running: Card<Running>
        let rows: [Row]
        let changes: [Change]
    }

    private func file() throws -> File {
        var url = URL(fileURLWithPath: #filePath)
        for _ in 0..<3 { url.deleteLastPathComponent() }   // this file, TinkerRocketAppTests, TinkerRocketApp
        url.appendPathComponent("tests_cpp/fixtures/app_behavior/scan_answer.json")
        return try JSONDecoder().decode(File.self, from: Data(contentsOf: url))
    }

    func testWhatAScanMeans() throws {
        let cases = try file().answers
        XCTAssertGreaterThanOrEqual(cases.count, 37, "the file lost its cases")
        for c in cases {
            let samples = (0..<c.scan.count).map { i in
                FrequencyScanSample(freqMHz: c.scan.start + (c.scan.step * Float(i)) / 1000,
                                    rssiDbm: c.scan.at?["\(i)"] ?? c.scan.level)
            }
            let got = ScanAnswer.of(samples, hopping: c.hopping, bwKHz: c.bw, region: c.region,
                                    currentMHz: c.current, ownHeard: c.own ?? false,
                                    othersHeard: c.others ?? false)
            guard let want = c.expect else {
                XCTAssertNil(got, c.name)
                continue
            }
            let answer = try XCTUnwrap(got, c.name)
            XCTAssertEqual(answer.warns, want.warns, c.name)
            XCTAssertEqual(answer.title, want.title, c.name)
            XCTAssertEqual(answer.detail, want.detail, c.name)
            XCTAssertTrue(c.moveTo.map { ScanChannelPick.sameChannel($0, answer.moveToMHz) } ?? (answer.moveToMHz == nil),
                          "\(c.name): \(String(describing: answer.moveToMHz))")
            XCTAssertEqual(answer.shown.filter { answer.isNoisy($0.rssiDbm) }.count, c.noisy, "\(c.name): orange bars")
            XCTAssertEqual(answer.shown.map(\.freqMHz), answer.shown.map(\.freqMHz).sorted(), c.name)
            if let offers = c.offers { XCTAssertEqual(answer.offer.count, offers, "\(c.name): channels to choose from") }
        }
    }

    private func range(_ three: [Double], dwell: Double = 30) -> ScanRange {
        ScanRange(startMHz: three[0], stopMHz: three[1], stepKHz: three[2], dwellMs: dwell)
    }

    func testWhatAScanCovers() throws {
        let f = try file()
        XCTAssertGreaterThanOrEqual(f.ranges.count, 15, "the file lost its cases")
        for c in f.ranges {
            let got = ScanRange.of(region: c.region, bwKHz: c.bw, hopping: c.hopping)
            XCTAssertEqual(got, range(c.range), c.name)
            XCTAssertEqual(got.channels, c.channels, c.name)
            XCTAssertEqual(got.text, c.text, c.name)
            XCTAssertNil(got.problem, c.name)
        }
        // Every region's own range holds a channel to change to.
        for p in LoraRegionTable.profiles {
            let bw = Float(p.rendezvousBwKHz)
            let r = ScanRange.of(region: p.code, bwKHz: bw, hopping: false)
            XCTAssertNil(r.problem, p.name)
            let samples = (0..<r.channels).map {
                FrequencyScanSample(freqMHz: Float(r.startMHz) + (Float(r.stepKHz) * Float($0)) / 1000, rssiDbm: -110)
            }
            XCTAssertFalse(ScanChannelPick.choices(samples, bwKHz: bw, region: p.code).isEmpty, p.name)
            // The base station counts them as many (firmware startScan, in Float).
            let span = (r.sentStopMHz - Float(r.startMHz)) * 1000
            XCTAssertEqual(Int(span / Float(r.stepKHz)) + 1, r.channels, p.name)
        }
        XCTAssertGreaterThanOrEqual(f.numbers.count, 9, "the file lost its cases")
        for c in f.numbers { XCTAssertEqual(ScanRange.number(c.text), c.number, c.text) }
        XCTAssertGreaterThanOrEqual(f.waits.count, 3, "the file lost its cases")
        for c in f.waits {
            XCTAssertEqual(ScanStart.resultWait(channels: c.channels, dwellMs: c.dwell), c.seconds, accuracy: 0.001)
        }
        XCTAssertGreaterThanOrEqual(f.problems.count, 8, "the file lost its cases")
        for c in f.problems { XCTAssertEqual(range(c.range, dwell: c.dwell).problem, c.expect, "\(c.range)") }
    }

    func testTheChannelThatThePageStandsOn() throws {
        let cases = try file().picks
        XCTAssertGreaterThanOrEqual(cases.count, 6, "the file lost its cases")
        for c in cases {
            let offer = c.offer.map { FrequencyScanSample(freqMHz: $0, rssiDbm: -110) }
            let answer = ScanAnswer(warns: false, title: "", detail: "", moveToMHz: c.moveTo, shown: offer,
                                    noisyAboveDbm: -95, offer: offer)
            XCTAssertEqual(answer.picked(c.pick, currentMHz: c.current), c.expect, c.name)
        }
    }

    func testTheWordsAndTheBars() throws {
        let f = try file()
        XCTAssertEqual(ScanStart.introTitle, f.intro.title)
        XCTAssertEqual(f.intro.cases.count, 2)
        for c in f.intro.cases { XCTAssertEqual(ScanStart.intro(channels: c.channels, dwellMs: c.dwell), c.expect) }
        XCTAssertEqual(ScanStart.runningTitle, f.running.title)
        XCTAssertGreaterThanOrEqual(f.running.cases.count, 5, "the file lost its cases")
        for c in f.running.cases {
            XCTAssertEqual(ScanStart.running(secondsLeft: c.left), c.expect)
            let done = ScanStart.done(secondsLeft: c.left, channels: c.channels, dwellMs: c.dwell)
            XCTAssertEqual(done == nil, c.done == nil, c.expect)
            if let done, let want = c.done { XCTAssertEqual(done, want, accuracy: 0.005, c.expect) }
        }
        XCTAssertGreaterThanOrEqual(f.bars.count, 6, "the file lost its cases")
        for pair in f.bars { XCTAssertEqual(ScanAnswer.barHeight(pair[0]), pair[1], "\(pair[0]) dBm") }
        XCTAssertGreaterThanOrEqual(f.rows.count, 4, "the file lost its cases")
        for c in f.rows {
            XCTAssertEqual(ScanChannelPick.rowText(freqMHz: c.mhz, isQuietest: c.quietest, isNow: c.now, isNoisy: c.noisy),
                           c.expect)
        }
        for c in f.changes {
            XCTAssertEqual(ScanChannelPick.changeLabel(c.mhz), c.button)
            XCTAssertEqual(ScanChannelPick.confirmTitle(c.mhz), c.title)
            XCTAssertEqual(ScanChannelPick.confirmMessage, c.message)
        }
    }
}
