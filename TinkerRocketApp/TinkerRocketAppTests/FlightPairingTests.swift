import XCTest
@testable import TinkerRocketApp

/// Which base station log is of which rocket flight (#2210). Android's
/// FlightPairingTest plays the same cases from
/// tests_cpp/fixtures/app_behavior/flight_pairing.json.
final class FlightPairingTests: XCTestCase {

    private func fixture() throws -> [String: Any] {
        let url = URL(fileURLWithPath: #filePath)
            .deletingLastPathComponent().deletingLastPathComponent().deletingLastPathComponent()
            .appendingPathComponent("tests_cpp/fixtures/app_behavior/flight_pairing.json")
        return try XCTUnwrap(JSONSerialization.jsonObject(with: Data(contentsOf: url)) as? [String: Any])
    }

    private func cases(_ list: String, atLeast: Int) throws -> [[String: Any]] {
        let cases = try XCTUnwrap(try fixture()[list] as? [[String: Any]])
        XCTAssertGreaterThanOrEqual(cases.count, atLeast, "\(list) lost its cases")
        return cases
    }

    // MARK: Reading a case

    private func int(_ o: [String: Any], _ k: String) -> Int? { (o[k] as? NSNumber)?.intValue }
    private func ints(_ o: [String: Any], _ k: String) -> [Int] { (o[k] as? [NSNumber] ?? []).map(\.intValue) }
    private func date(_ o: [String: Any], _ k: String) -> Date? {
        (o[k] as? NSNumber).map { Date(timeIntervalSince1970: $0.doubleValue) }
    }

    /// [[first, count], …] runs of marks; no key: the summary has none.
    private func frames(_ o: [String: Any]) -> Set<UInt32>? {
        guard let runs = o["frames"] as? [[NSNumber]] else { return nil }
        var marks: Set<UInt32> = []
        for run in runs { for i in 0..<run[1].intValue { marks.insert(UInt32(run[0].intValue + i)) } }
        return marks
    }

    private func landing(_ o: [String: Any]) -> FlightLanding? {
        guard let l = o["landing"] as? [Any], l.count == 3,
              let lat = l[0] as? NSNumber, let lon = l[1] as? NSNumber, let landed = l[2] as? Bool else { return nil }
        return FlightLanding(lat: lat.doubleValue, lon: lon.doubleValue, landed: landed)
    }

    private func rocket(_ o: [String: Any]) -> FlightPairing.Rocket {
        FlightPairing.Rocket(
            name: o["name"] as? String ?? "flight", networkID: int(o, "networkId"), rocketID: int(o, "rocketId"),
            flightIDs: ints(o, "flightIds"), frames: frames(o),
            maxAltitudeM: (o["maxAltitudeM"] as? NSNumber)?.doubleValue, landing: landing(o),
            endedAt: date(o, "endedAt"),
            added: o["added"] as? [String] ?? [], removed: o["removed"] as? [String] ?? [])
    }

    private func heard(_ o: [String: Any]) throws -> FlightPairing.Heard {
        FlightPairing.Heard(
            log: o["log"] as? String ?? "lora.bin", index: int(o, "index") ?? 0,
            networkID: int(o, "networkId"), rocketID: try XCTUnwrap(int(o, "rocketId")),
            flightIDs: ints(o, "flightIds"), frames: frames(o),
            maxAltitudeM: (o["maxAltitudeM"] as? NSNumber)?.doubleValue, landing: landing(o),
            landed: try XCTUnwrap(o["landed"] as? Bool), from: date(o, "from"), to: date(o, "to"))
    }

    private func text(_ v: FlightPairing.Verdict) -> String {
        switch v {
        case .same(let basis): return "same:\(basis.rawValue)"
        case .different(let why): return "different:\(why.rawValue)"
        case .unsure: return "unsure"
        }
    }

    // MARK: The cases

    func testTheVerdictOnOneFlightAndOneHeardFlight() throws {
        for c in try cases("verdicts", atLeast: 42) {
            let name = try XCTUnwrap(c["name"] as? String)
            let r = rocket(try XCTUnwrap(c["rocket"] as? [String: Any]))
            let h = try heard(try XCTUnwrap(c["heard"] as? [String: Any]))
            XCTAssertEqual(text(FlightPairing.verdict(r, h)), c["expect"] as? String, name)
            XCTAssertEqual(FlightPairing.sameNumbers(r, h), c["sameNumbers"] as? Bool, name)
        }
    }

    func testAWholePhone() throws {
        for c in try cases("pairs", atLeast: 15) {
            let name = try XCTUnwrap(c["name"] as? String)
            let rockets = try XCTUnwrap(c["rockets"] as? [[String: Any]]).map(rocket)
            let heard = try XCTUnwrap(c["heard"] as? [[String: Any]]).map(heard)
            let pairs = FlightPairing.pair(rockets: rockets, heard: heard, logs: try XCTUnwrap(c["logs"] as? [String]))

            let links = try XCTUnwrap(c["links"] as? [String: [[String: Any]]])
            XCTAssertEqual(Set(pairs.links.keys), Set(links.keys), name)
            for (flight, expected) in links {
                XCTAssertEqual(pairs.links[flight]?.map { "\($0.log) \($0.index.map(String.init) ?? "-") \($0.basis.rawValue)" },
                               expected.map { "\($0["log"] as? String ?? "") \(int($0, "index").map(String.init) ?? "-") \($0["by"] as? String ?? "")" },
                               "\(name): \(flight)")
            }
            let refused = try XCTUnwrap(c["refused"] as? [String: [[String: String]]])
            XCTAssertEqual(Set(pairs.refusals.keys), Set(refused.keys), name)
            for (flight, expected) in refused {
                XCTAssertEqual(pairs.refusals[flight]?.map { "\($0.log) \($0.why.rawValue)" },
                               expected.map { "\($0["log"] ?? "") \($0["why"] ?? "")" }, "\(name): \(flight)")
            }
        }
    }

    func testWhatAFrameSays() throws {
        for c in try cases("frame", atLeast: 9) {
            let name = try XCTUnwrap(c["name"] as? String)
            let hex = try XCTUnwrap(c["hex"] as? String)
            let bytes = stride(from: 0, to: hex.count, by: 2).map { i -> UInt8 in
                let a = hex.index(hex.startIndex, offsetBy: i)
                return UInt8(hex[a..<hex.index(a, offsetBy: 2)], radix: 16)!
            }
            let facts = BSLogCSVGenerator.facts(ofFrame: bytes)
            XCTAssertEqual(facts != nil, c["telemetry"] as? Bool, name)
            guard let facts else { continue }
            XCTAssertEqual(facts.networkID, int(c, "networkId"), name)
            XCTAssertEqual(facts.rocketID, int(c, "rocketId"), name)
            XCTAssertEqual(facts.inTheAir, c["inTheAir"] as? Bool, name)
            XCTAssertEqual(facts.flightID, int(c, "flightId"), name)
            XCTAssertEqual(RadioFrames.mark(bytes), (c["mark"] as? NSNumber)?.uint32Value, name)
        }
    }

    func testTheWords() throws {
        let texts = try XCTUnwrap(try fixture()["texts"] as? [String: Any])
        XCTAssertEqual(FlightPairing.sectionTitle, texts["section"] as? String)
        XCTAssertEqual(FlightPairing.addTitle, texts["add"] as? String)
        XCTAssertEqual(FlightPairing.addAnywayTitle, texts["addAnyway"] as? String)
        XCTAssertEqual(FlightPairing.removeTitle, texts["remove"] as? String)
        XCTAssertEqual(FlightPairing.removeNote, texts["removeNote"] as? String)
        let by = try XCTUnwrap(texts["by"] as? [String: String])
        XCTAssertEqual(by.count, 4)
        for (basis, expected) in by {
            XCTAssertEqual(FlightPairing.text(try XCTUnwrap(FlightPairing.Basis(rawValue: basis))), expected)
        }
        let refused = try XCTUnwrap(texts["refused"] as? [String: String])
        XCTAssertEqual(refused.count, 4)
        for (why, expected) in refused {
            XCTAssertEqual(FlightPairing.text(try XCTUnwrap(FlightPairing.Why(rawValue: why))), expected)
        }
        XCTAssertNil(FlightPairing.text(FlightPairing.Why.rocket))
        XCTAssertNil(FlightPairing.text(FlightPairing.Why.id))
        for c in try XCTUnwrap(texts["listLine"] as? [[String: Any]]) {
            XCTAssertEqual(FlightPairing.listLine(logs: try XCTUnwrap(int(c, "logs"))), c["expect"] as? String)
        }
        for c in try XCTUnwrap(texts["deleteNote"] as? [[String: Any]]) {
            XCTAssertEqual(FlightPairing.deleteNote(logsGoing: try XCTUnwrap(int(c, "logs")),
                                                    flights: try XCTUnwrap(int(c, "flights"))), c["expect"] as? String)
        }
    }

    /// The frames a rocket recorded as sent: the rocket they name, the flight
    /// IDs in them and a mark for each one sent in the air.
    func testWhatARocketsSentFramesSay() throws {
        let frames = try cases("frame", atLeast: 9).map { c -> [UInt8] in
            let hex = try XCTUnwrap(c["hex"] as? String)
            return stride(from: 0, to: hex.count, by: 2).map { i in
                let a = hex.index(hex.startIndex, offsetBy: i)
                return UInt8(hex[a..<hex.index(a, offsetBy: 2)], radix: 16)!
            }
        }
        let radio = RadioFrames.sent(frames)
        XCTAssertEqual(radio.network_id, 7, "the last telemetry frame's")
        XCTAssertEqual(radio.rocket_id, 9)
        XCTAssertEqual(radio.flight_ids, [529])
        XCTAssertEqual(radio.frames, [1372041631, 699924609, 2085403077, 4186708879])
        XCTAssertEqual(RadioFrames.sent([]), FlightRadio())
    }
}
