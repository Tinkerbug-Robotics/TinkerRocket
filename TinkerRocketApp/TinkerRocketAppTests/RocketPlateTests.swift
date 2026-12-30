import CoreLocation
import SwiftUI
import XCTest
@testable import TinkerRocketApp

/// The map's plate on the rocket it follows (#2157 `T06-S7`): the cases both
/// apps share (tests_cpp/fixtures/app_behavior/map_plate.json, Android
/// RocketPlateTextTest), and the plate on a screen.
@MainActor
final class RocketPlateTests: XCTestCase {
    private typealias Object = SharedCases.Object
    private var window: UIWindow?

    override func tearDown() async throws {
        window?.isHidden = true
        window?.rootViewController = nil
        window = nil
    }

    private func cases(_ key: String, count: Int = 3) throws -> [Object] {
        let all = try XCTUnwrap(SharedCases.file("map_plate.json")[key] as? [Object])
        XCTAssertEqual(all.count, count, "the fixture lost its cases")
        return all
    }

    private func number(_ o: Object, _ key: String) throws -> Double {
        try XCTUnwrap((o[key] as? NSNumber)?.doubleValue, key)
    }

    func testAFixIsAsOldAsItsPacket() throws {
        let now = Date()
        for c in try cases("heard") {
            let name = c["name"] as? String ?? "?"
            let packet = try JSONSerialization.data(withJSONObject: try XCTUnwrap(c["packet"]))
            let t = try JSONDecoder().decode(TelemetryData.self, from: packet)
            let fix = try XCTUnwrap(LastValidRocketFix.fromTelemetry(t, rocketID: 1, now: now), name)
            XCTAssertEqual(now.timeIntervalSince(fix.fixDate), try number(c, "agoS"), accuracy: 0.001, name)
        }
    }

    func testTheWordsOnThePlate() throws {
        for c in try cases("plate", count: 4) {
            let name = c["name"] as? String ?? "?"
            let system: UnitSystem = c["system"] as? String == "metric" ? .metric : .imperial
            XCTAssertEqual(RocketPlateText.lastFix(ageS: try number(c, "ageS"), sats: Int(try number(c, "sats"))),
                           c["fix"] as? String, name)
            let away = PinnedRow.Away(distanceM: try number(c, "distanceM"), bearingDeg: try number(c, "bearingDeg"))
            XCTAssertEqual(RocketPlateText.away(away, system: system), c["away"] as? String, name)
        }
        let p = try XCTUnwrap(SharedCases.file("map_plate.json")["position"] as? Object)
        let fix = LastValidRocketFix(rocketID: 1, latitude: try number(p, "lat"), longitude: try number(p, "lon"),
                                     numSats: 8, fixDate: Date())
        XCTAssertEqual(RocketPlateText.position(fix), p["text"] as? String)
    }

    /// #2157, T05-S1: the base station remembers a fix from before this phone
    /// was listening.
    func testTheFixTheBaseStationRemembers() throws {
        for c in try cases("kept", count: 10) {
            let name = c["name"] as? String ?? "?"
            let fleet = BLEFleet()
            let key = RocketKey(networkID: 5, rocketID: 1)
            if let b = c["before"] as? Object {
                var heard = TelemetryData()
                heard.latitude = try number(b, "lat")
                heard.longitude = try number(b, "lon")
                heard.num_sats = 9
                heard.data_status = .stale
                heard.data_age_ms = UInt32(try number(b, "agoS") * 1000)
                XCTAssertNotNil(fleet.recordRocketFix(from: heard, key: key), name)
            }
            let packet = try JSONSerialization.data(withJSONObject: try XCTUnwrap(c["packet"]))
            let t = try JSONDecoder().decode(TelemetryData.self, from: packet)
            let got = fleet.recordRocketFix(from: t, key: key)
            guard let expect = c["fix"] as? Object else {
                XCTAssertNil(got, name)
                continue
            }
            let fix = try XCTUnwrap(got, name)
            XCTAssertEqual(fix.latitude, try number(expect, "lat"), accuracy: 1e-9, name)
            XCTAssertEqual(fix.longitude, try number(expect, "lon"), accuracy: 1e-9, name)
            // The fleet reads the wall clock.  Half a second tells 90 from 91.
            XCTAssertEqual(-fix.fixDate.timeIntervalSinceNow, try number(expect, "agoS"), accuracy: 0.5, name)
        }
    }

    /// What records a flight frame by frame must not take it for where the
    /// rocket is now.
    func testTheRememberedFixIsNotThisPacketsPosition() throws {
        let json = #"{"rid":1,"st":"INFLIGHT","nsat":0,"fla":39.1,"flo":-76.2,"fag":90}"#
        let t = try JSONDecoder().decode(TelemetryData.self, from: Data(json.utf8))
        XCTAssertNil(t.latitude)
        XCTAssertNil(LastValidRocketFix.fromTelemetry(t, rocketID: 1))
    }

    func testTheColorOfAnAge() throws {
        for c in try cases("grade", count: 14) {
            let got = AgeGrade.of(ageS: try number(c, "ageS"), padGapMs: Int(try number(c, "gapS") * 1000))
            XCTAssertEqual(got.rawValue, c["grade"] as? String, "\(c)")
        }
    }

    /// Without the phone's own position it still says where the rocket is. The
    /// age goes on counting while nothing is heard.
    func testThePlateOnAScreen() async throws {
        let was = try XCTUnwrap(AccessibilityAutomation.get(), "no accessibility automation setting")
        AccessibilityAutomation.set(1)
        defer { AccessibilityAutomation.set(was) }
        let fix = LastValidRocketFix(rocketID: 1, latitude: 34.49612, longitude: -116.95904, numSats: 9,
                                     fixDate: Date(timeIntervalSinceNow: -42))
        let scene = try XCTUnwrap(UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first)
        for phone in [nil, CLLocationCoordinate2D(latitude: 34.48612, longitude: -116.95904)] {
            let controller = UIHostingController(rootView: RocketPlate(name: "Atlas", fix: fix, phone: phone))
            let w = UIWindow(windowScene: scene)
            w.frame = CGRect(x: 0, y: 0, width: 390, height: 400)
            w.rootViewController = controller
            w.makeKeyAndVisible()
            window?.isHidden = true
            window = w
            await settle(0.5)
            let said = controller.labels.joined(separator: " | ")
            for text in ["Atlas", "Last fix 4", " s ago, 9 sats", "34.496120, -116.959040"] {
                XCTAssertTrue(said.contains(text), "\(text) in \(said)")
            }
            XCTAssertEqual(said.contains(" N, 0°"), phone != nil, said)
            if phone == nil {
                let first = said
                await settle(2.2)
                XCTAssertNotEqual(controller.labels.joined(separator: " | "), first, "the age stands still")
            }
        }
    }
}
