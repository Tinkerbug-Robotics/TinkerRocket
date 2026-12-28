import XCTest
@testable import TinkerRocketApp

/// The base station and its rocket kept in one LoRa region (LoraRegionSync):
/// the shared cases (tests_cpp/fixtures/app_behavior/lora_region_sync.json,
/// played by Android's LoraRegionSyncTest too), then the syncer against real
/// BLEDevices fed the boards' own JSON.
@MainActor
final class LoraRegionSyncTests: XCTestCase {

    // MARK: - The shared cases

    private struct File: Decodable { let cases: [Case] }
    private struct Case: Decodable {
        struct Board: Decodable { let network: UInt8; let region: UInt8?; let pick: UInt8?; let state: String?; let heard: UInt8? }
        struct Tried: Decodable { let code: UInt8; let s: Double }
        struct Expect: Decodable {
            let `do`: String; let to: String?; let by: String?; let code: UInt8?
            let station: UInt8?; let rocket: UInt8?; let heard: UInt8?
        }
        let name: String; let station: Board; let rocket: Board?; let tried: Tried?; let expect: Expect
    }

    func testTheSharedCases() throws {
        var url = URL(fileURLWithPath: #filePath)
        for _ in 0..<3 { url.deleteLastPathComponent() }
        url.appendPathComponent("tests_cpp/fixtures/app_behavior/lora_region_sync.json")
        let file = try JSONDecoder().decode(File.self, from: Data(contentsOf: url))
        XCTAssertGreaterThanOrEqual(file.cases.count, 22, "the fixture lost its cases")
        func board(_ b: Case.Board) -> LoraRegionSync.Board {
            .init(network: b.network, region: b.region, pick: b.pick ?? 0, state: b.state ?? "", heard: b.heard)
        }
        func end(_ s: String?) throws -> LoraRegionSync.End { try XCTUnwrap(["station": .station, "rocket": .rocket][s ?? ""]) }
        for c in file.cases {
            let e = c.expect
            let want: LoraRegionSync.Step
            switch e.do {
            case "none": want = .none
            case "wait": want = .wait
            case "send": want = .send(to: try end(e.to), code: try XCTUnwrap(e.code))
            case "ask": want = .ask(station: try XCTUnwrap(e.station), rocket: try XCTUnwrap(e.rocket))
            case "refused": want = .refused(by: try end(e.by), code: try XCTUnwrap(e.code), rocket: try XCTUnwrap(e.rocket))
            case "relayed": want = .relayed(heard: try XCTUnwrap(e.heard))
            default: XCTFail("\(c.name): unknown \(e.do)"); continue
            }
            XCTAssertEqual(LoraRegionSync.step(station: board(c.station), rocket: c.rocket.map(board),
                                               tried: c.tried.map { .init(code: $0.code, seconds: $0.s) }),
                           want, c.name)
        }
    }

    // MARK: - The syncer, with the readbacks of 2026-12-28

    private var sent: [String: [Data]] = [:]
    private let t0 = Date(timeIntervalSince1970: 1_798_500_000)

    private func device(_ name: String, _ frames: [String]) -> BLEDevice {
        let d = BLEDevice(peripheral: nil, name: name)
        d.isConnected = true
        d.commandTap = { [weak self] cmd, payload in self?.sent[name, default: []].append(Data([cmd]) + payload) }
        frames.forEach { feed(d, $0) }
        sent[name] = []
        return d
    }
    private func feed(_ d: BLEDevice, _ json: String) { d.parseTelemetryData(Data(json.utf8)) }

    private func baseStation(region: Int = 23, pick: Int = 23, heard: Int = 0) -> BLEDevice {
        device("TR-B-Test", [
            #"{"type":"config","lf":912.600,"lsf":8,"lbw":500,"lcr":5,"lpw":22,"lhd":true,"lhdw":0,"lts":true,"lrg":\#(region),"lrs":4,"lro":\#(pick),"lrr":\#(heard),"lrl":30,"lra":false,"lrd":0}"#,
            #"{"type":"config_identity","uid":"30d6f510","un":"Base Station V2","nid":240,"dt":"B","fw":"64b6899ad-v5+20261228-1928"}"#])
    }
    private func mantis(network: Int = 240, state: String = "READY") -> BLEDevice {
        device("TR-R-Test", [
            #"{"type":"config","lf":922.500,"lsf":8,"lbw":250,"lcr":5,"lpw":-4,"lhd":false,"lhdw":1}"#,
            #"{"type":"config_region","lrg":1,"lrs":1,"lro":0,"lrp":false,"lrl":30,"lra":false,"lhp":22,"lhpa":true,"lrd":0}"#,
            #"{"type":"config_identity","uid":"9e28ab60","un":"Mantis V10.2","nid":\#(network),"rid":7,"dt":"R","fw":"3219a8df-v10+20261212-2237"}"#,
            #"{"st":"\#(state)","fs":16,"lrg":1}"#])
    }

    func testTheRocketIsMovedAndTheUserIsTold() {
        let bs = baseStation(), rocket = mantis(), sync = LoraRegionSyncer()
        sync.run([bs, rocket], now: t0)
        XCTAssertEqual(sent["TR-R-Test"], [Data([85, 23])])
        XCTAssertEqual(sent["TR-B-Test"], [], "the base station keeps the user's pick")
        sync.run([bs, rocket], now: t0 + 2)
        XCTAssertEqual(sent["TR-R-Test"]?.count, 1, "sent once")
        feed(rocket, #"{"type":"config_region","lrg":23,"lrs":4,"lro":23}"#)
        sync.run([bs, rocket], now: t0 + 4)
        XCTAssertEqual(sync.notices.map(\.text), ["Mantis V10.2 switched to the IREC region to match Base Station V2."])
        XCTAssertEqual(sync.notices.first?.warn, false)
        sync.run([bs, rocket], now: t0 + 40)
        XCTAssertEqual(sync.notices, [])
    }

    /// The Mantis's firmware of that day (3219a8df) had no IREC.
    func testAMantisWithoutTheRegionIsNamedAndOneTapFixesIt() throws {
        let bs = baseStation(), rocket = mantis(), sync = LoraRegionSyncer()
        sync.run([bs, rocket], now: t0)
        feed(rocket, #"{"type":"config_region","lrg":1,"lrs":1,"lro":0}"#)
        sync.run([bs, rocket], now: t0 + 2)
        XCTAssertEqual(sync.notices, [], "an answer may still be on its way")
        for s in stride(from: 8.0, to: 60, by: 2) { sync.run([bs, rocket], now: t0 + s) }
        XCTAssertEqual(sent["TR-R-Test"], [Data([85, 23])], "asked once, not over and over")
        let notice = try XCTUnwrap(sync.notices.first)
        XCTAssertEqual(notice.text, "Mantis V10.2 can\u{2019}t switch to the IREC region, so it can\u{2019}t hear Base Station V2. Update its firmware, or use one region both have.")
        XCTAssertEqual(notice.choices.map(\.title), ["Use United States"])
        sync.choose(try XCTUnwrap(notice.choices.first), [bs, rocket])
        XCTAssertEqual(sent["TR-B-Test"]?.first, Data([85, 0]), "back on Automatic")
        XCTAssertEqual(sent["TR-R-Test"]?.last, Data([85, 0]))
        feed(bs, #"{"type":"config","lf":922.5,"lsf":8,"lbw":250,"lrg":1,"lrs":1,"lro":0,"lrr":0}"#)
        feed(rocket, #"{"type":"config_region","lrg":1,"lrs":1,"lro":0}"#)
        sync.run([bs, rocket], now: t0 + 62)
        XCTAssertEqual(sync.notices, [])
    }

    func testAnAnswerThatNeverCameIsAskedForOnce() {
        let bs = baseStation(), rocket = mantis(), sync = LoraRegionSyncer()
        for s in stride(from: 0.0, to: 30, by: 2) { sync.run([bs, rocket], now: t0 + s) }
        XCTAssertEqual(sent["TR-R-Test"], [Data([85, 23]), Data([20])])
    }

    func testOnlyTheBaseStationIsConnected() {
        let bs = baseStation(heard: 1), sync = LoraRegionSyncer()
        sync.run([bs], now: t0)
        XCTAssertEqual(sent["TR-B-Test"], [], "a hand-picked region is not left by itself")
        XCTAssertEqual(sync.notices.first?.text, "A rocket is on the United States region and Base Station V2 on IREC, so they can\u{2019}t hear each other. Connect to the rocket too and the app matches them.")
        XCTAssertEqual(sync.notices.first?.choices, [.init(title: "Use United States", code: 0)])
    }

    func testNothingInFlightAndNothingAcrossNetworks() {
        let sync = LoraRegionSyncer()
        for rocket in [mantis(state: "INFLIGHT"), mantis(network: 153)] {
            let bs = baseStation()
            for s in stride(from: 0.0, to: 20, by: 2) { sync.run([bs, rocket], now: t0 + s) }
            XCTAssertEqual(sent["TR-R-Test"], []); XCTAssertEqual(sent["TR-B-Test"], [])
            XCTAssertEqual(sync.notices, [])
        }
    }

    func testTwoBaseStationsAreLeftAlone() {
        let sync = LoraRegionSyncer()
        sync.run([baseStation(), baseStation(region: 1, pick: 0), mantis()], now: t0)
        XCTAssertEqual(sent["TR-R-Test"], [])
    }
}
