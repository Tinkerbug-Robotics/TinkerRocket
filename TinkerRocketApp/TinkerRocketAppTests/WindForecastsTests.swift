//
//  WindForecastsTests.swift
//  TinkerRocketAppTests
//
//  The winds kept on the phone, the words of a prediction
//  (tests_cpp/fixtures/app_behavior/drift_prediction.json), and the screen at
//  a field with no signal. Android twins: WindForecastsTest.kt and
//  TinkerRocketAppTest.kt.
//

import CoreLocation
import SwiftUI
import MapKit
import XCTest
@testable import TinkerRocketApp

@MainActor
final class WindForecastsTests: XCTestCase {

    private typealias Object = SharedCases.Object

    private var file: URL!
    private var asked: [[String]] = []
    private var now = Date()
    private var online = true
    private var window: UIWindow?
    private var automationWas: Int32?

    override func setUp() async throws {
        file = FileManager.default.temporaryDirectory.appendingPathComponent("\(UUID().uuidString)/winds.json")
        now = date("2026-12-28T04:12Z")
    }

    override func tearDown() async throws {
        window?.isHidden = true
        window?.rootViewController = nil
        window = nil
        try? FileManager.default.removeItem(at: file.deletingLastPathComponent())
        if let was = automationWas { AccessibilityAutomation.set(was) }
    }

    private func cases(_ key: String, _ count: Int) throws -> [Object] {
        let all = try XCTUnwrap(SharedCases.file("drift_prediction.json")[key] as? [Object])
        XCTAssertEqual(all.count, count, "the file lost its cases")
        return all
    }

    private func date(_ text: String) -> Date {
        let f = DateFormatter()
        f.locale = Locale(identifier: "en_US_POSIX")
        f.timeZone = TimeZone(identifier: "UTC")
        f.dateFormat = "yyyy-MM-dd'T'HH:mm'Z'"
        return f.date(from: text)!
    }

    /// Hourly winds at one level whose speed is the hour's number in the
    /// answer, or the same all day.
    private func body(_ first: String, _ last: String, speed: Int? = nil) -> WindAnswer {
        let hours = Array(0..<(Int(date("\(last)T00:00Z").timeIntervalSince(date("\(first)T00:00Z")) / 3600) + 24))
        let json: [String: Any] = ["elevation": 0.0, "hourly": [
            "time": hours.map { "t\($0)" },
            "wind_speed_1000hPa": hours.map { speed ?? $0 },
            "wind_direction_1000hPa": hours.map { _ in 270 },
        ]]
        return .body(try! JSONSerialization.data(withJSONObject: json))
    }

    private func forecasts(_ zone: String = "America/Denver", speed: Int? = nil) -> WindForecasts {
        WindForecasts(file: file, clock: { self.now }, zone: { TimeZone(identifier: zone)! }) { _, _, first, last in
            self.asked.append([first, last])
            guard self.online else { throw URLError(.notConnectedToInternet) }
            return self.body(first, last, speed: speed)
        }
    }

    // MARK: - The winds

    func testTheWholeDayAtTheFieldIsAskedFor() async throws {
        for one in try cases("days", 3) {
            asked = []
            _ = try await forecasts(one["zone"] as! String).winds(lat: 40, lon: -105, at: date(one["launch"] as! String))
            XCTAssertEqual(asked, [[one["first"] as! String, one["last"] as! String]], one["name"] as! String)
        }
    }

    /// `GAP-U9`: made at home the evening before, and there at the field with no signal.
    func testASavedForecastIsUsedWithNoConnection() async throws {
        let at = date("2026-12-29T20:00Z")
        let home = try await forecasts().winds(lat: 40, lon: -105, at: at)
        XCTAssertEqual(home.layers.last?.speedKts, 20, "the 20th hour")
        XCTAssertEqual(home.hour, at)
        XCTAssertEqual(home.fetchedAt, now)

        online = false
        let fetchedAt = now
        now += 30 * 3600
        for one in try cases("kept", 6) {
            let name = one["name"] as! String
            let lon = -105 + (one["km"] as! Double) / 111.195 / cos(40 * Double.pi / 180)
            let launch = date(one["launch"] as! String)
            // A new one each time: from the file, as after a restart.
            let p = try? await forecasts().winds(lat: 40, lon: lon, at: launch)
            if one["uses"] as! Bool {
                XCTAssertEqual(p?.fetchedAt, fetchedAt, name)
                let hour = (launch.timeIntervalSince(date("2026-12-29T00:00Z")) / 3600).rounded(.down)
                XCTAssertEqual(p?.layers.last?.speedKts, hour, name)
            } else {
                XCTAssertNil(p, name)
            }
        }
    }

    func testANewForecastTakesThePlaceOfTheOldOne() async throws {
        func kept() throws -> Int { try JSONDecoder().decode([WindDays].self, from: Data(contentsOf: file)).count }
        let at = date("2026-12-29T20:00Z")
        _ = try await forecasts().winds(lat: 40, lon: -105, at: at)
        now += 3600
        _ = try await forecasts().winds(lat: 40.0001, lon: -105, at: at)
        XCTAssertEqual(forecasts().saved(lat: 40, lon: -105, at: at)?.fetchedAt, now)
        XCTAssertEqual(try kept(), 1)
        // Old days go.
        now = date("2027-02-01T00:00Z")
        _ = try await forecasts().winds(lat: 40, lon: -105, at: now)
        XCTAssertEqual(try kept(), 1)
        XCTAssertNil(forecasts().saved(lat: 40, lon: -105, at: at))
    }

    /// The last day of the forecast has no day after it.
    func testARefusalIsAskedAgainForTheOneDayAndIsSaidInItsOwnWords() async throws {
        let at = date("2026-12-30T03:00Z")
        let one = WindForecasts(file: nil, clock: { self.now }, zone: { TimeZone(identifier: "America/Denver")! }) {
            _, _, first, last in first == last ? self.body(first, last) : .refused("end_date is out of allowed range")
        }
        let p = try await one.winds(lat: 40, lon: -105, at: at)
        XCTAssertEqual(p.layers.last?.speedKts, 3)
        let none = WindForecasts(file: nil, clock: { self.now }, zone: { TimeZone(identifier: "UTC")! }) {
            _, _, _, _ in .refused("end_date is out of allowed range")
        }
        do {
            _ = try await none.winds(lat: 40, lon: -105, at: at)
            XCTFail("no error")
        } catch {
            XCTAssertEqual(error.localizedDescription, "Wind forecast: end_date is out of allowed range")
        }
    }

    // MARK: - The words

    func testTheWordsOnTheMap() throws {
        for one in try cases("live", 6) {
            let name = one["name"] as! String
            let system = try XCTUnwrap(UnitSystem(rawValue: one["system"] as! String))
            XCTAssertEqual(DriftPredictionText.title(radiusM: one["radiusM"] as! Double, system: system),
                           one["title"] as? String, name)
            XCTAssertEqual(DriftPredictionText.lines(ageS: one["ageS"] as! Int, landed: one["landed"] as! Bool,
                                                     rough: one["rough"] as! Bool,
                                                     winds: one["winds"] as! Bool), one["lines"] as? [String], name)
        }
    }

    func testTheWordsOfThePlan() throws {
        let s = try XCTUnwrap(SharedCases.file("drift_prediction.json")["share"] as? Object)
        let pad = s["pad"] as! [Double], landing = s["landing"] as! [Double]
        let p = DriftPrediction(
            launchLat: pad[0], launchLon: pad[1], landingLat: landing[0], landingLon: landing[1], track: [],
            windProfile: WindProfile(layers: [], groundElevFt: 0, location: (0, 0)),
            apogeeFt: s["apogeeFt"] as! Double, distanceM: s["distanceM"] as! Double,
            bearingDeg: s["bearingDeg"] as! Double, descentTimeS: s["descentS"] as! Double)
        for system in UnitSystem.allCases {
            let key = system.rawValue
            XCTAssertEqual(DriftPredictionText.share(p, rocket: s["rocket"] as! String, launch: s["launch"] as! String,
                                                     forecast: s["forecast"] as? String, system: system), s[key] as? String)
            for one in try cases("wind", 2) {
                XCTAssertEqual(DriftPredictionText.wind(knots: one["kt"] as! Double, system: system), one[key] as? String)
            }
            for one in try cases("padFar", 2) {
                XCTAssertEqual(DriftPredictionText.padFar(meters: one["m"] as! Double, system: system), one[key] as? String)
            }
        }
    }

    func testAPassedLaunchTimeIsNoPlan() throws {
        let suite = "WindForecastsTests", defaults = try XCTUnwrap(UserDefaults(suiteName: suite))
        defaults.removePersistentDomain(forName: suite)
        XCTAssertNil(DriftPredictionView.keptLaunchTime(now: now, defaults: defaults))
        defaults.set(now.timeIntervalSince1970, forKey: DriftPredictionView.launchTimeKey)
        XCTAssertEqual(DriftPredictionView.keptLaunchTime(now: now + 3599, defaults: defaults), now)
        XCTAssertNil(DriftPredictionView.keptLaunchTime(now: now + 3600, defaults: defaults))
    }

    // MARK: - The screen

    /// `GAP-U9`, `GAP-U11`: predicted at home, and there again at the field
    /// with no signal, with the pad where it was put.
    func testAPredictionMadeAtHomeIsThereAtTheField() async throws {
        automationWas = try XCTUnwrap(AccessibilityAutomation.get(), "no accessibility automation setting")
        AccessibilityAutomation.set(1)
        let defaults = UserDefaults.standard
        let keys = ["dp_launchLat", "dp_launchLon", "dp_rocketId", DriftPredictionView.launchTimeKey, "unitSystem"]
        let before = keys.map { defaults.object(forKey: $0) }
        defer { for (key, was) in zip(keys, before) { defaults.set(was, forKey: key) } }
        for key in keys { defaults.removeObject(forKey: key) }
        now = Date()

        let directory = file.deletingLastPathComponent().appendingPathComponent("rockets")
        let store = RocketProfileStore(directory: directory, defaults: try XCTUnwrap(UserDefaults(suiteName: "WindForecastsTests")))
        store.setActive(store.addRocket(name: "Atlas").id)
        var phone = LocationManager()
        func open(phoneAt lat: Double) async throws -> UIViewController {
            phone = LocationManager()
            phone.userLocation = CLLocationCoordinate2D(latitude: lat, longitude: -105.25)
            let controller = UIHostingController(
                rootView: DriftPredictionView(winds: forecasts(speed: 10), locationManager: phone).environmentObject(store))
            let scenes = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }
            let w = UIWindow(windowScene: try XCTUnwrap(scenes.first))
            // Tall: a list draws only the rows that are on the screen.
            w.frame = CGRect(x: 0, y: 0, width: 402, height: 2400)
            w.rootViewController = controller
            w.makeKeyAndVisible()
            window = w
            await settle(0.5)
            return controller
        }
        func has(_ c: UIViewController, _ text: String) -> Bool { c.labels.contains { $0.contains(text) } }
        func wait(_ c: UIViewController, for text: String) async {
            for _ in 0..<100 where !has(c, text) { await settle(0.1) }
            XCTAssertTrue(has(c, text), "no \(text) in \(c.labels)")
        }

        let home = try await open(phoneAt: 40.125)
        XCTAssertEqual(defaults.string(forKey: "dp_launchLat"), "40.125000", "the first pad is where the phone is")
        XCTAssertFalse(has(home, "Winds for"), "nothing was predicted yet")
        try await home.tap("Predict")
        await wait(home, for: "Winds for")
        XCTAssertTrue(has(home, "12 mph"), "the unit setting: \(home.labels)")

        // Every turn of the phone draws the screen again: the pins and the track
        // stay on the map as they are, or they blink (owner, 2026-12-30).
        func find(_ v: UIView) -> MKMapView? { (v as? MKMapView) ?? v.subviews.lazy.compactMap(find).first }
        let map = try XCTUnwrap(find(home.view))
        func drawn() -> Set<ObjectIdentifier> {
            Set(map.annotations.map { ObjectIdentifier($0) } + map.overlays.map { ObjectIdentifier($0) })
        }
        let shown = drawn()
        XCTAssertEqual(Set(map.annotations.map { $0.title ?? nil }), ["Launch Pad", "Predicted Landing"])
        XCTAssertEqual(map.overlays.count, 1, "the track")
        for heading in [90.0, 180, 270] {
            phone.heading = heading
            await settle(0.1)
            XCTAssertEqual(drawn(), shown, "at \(heading)°")
        }
        // Another map source goes under the track, which stays.
        let basemap = BasemapOverlayController()
        basemap.apply(.usgsImagery, to: map)
        XCTAssertEqual(map.overlays(in: .aboveLabels).map { $0 is MKTileOverlay }, [true, false])
        map.removeOverlay(try XCTUnwrap(basemap.overlay))

        online = false
        let field = try await open(phoneAt: 40.2)
        await wait(field, for: "Forecast from")
        XCTAssertEqual(defaults.string(forKey: "dp_launchLat"), "40.125000", "the pad stays")
        XCTAssertTrue(has(field, "The pad is 5.18 mi from this phone."), "\(field.labels)")
        XCTAssertTrue(field.buttons.contains("Share"), "\(field.buttons)")
        asked = []
        try await field.tap("Predict")
        for _ in 0..<100 where asked.isEmpty { await settle(0.1) }
        XCTAssertEqual(asked.count, 1, "it asks for a new forecast")
        await wait(field, for: "Forecast from")
    }
}
