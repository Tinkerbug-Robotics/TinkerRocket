import XCTest
@testable import TinkerRocketApp

/// Drift Prediction (docs/plans/rockets-and-devices.md): the forward descent
/// from apogee over the pad, drogue open at apogee; the rocket's apogee field;
/// and the labels. Android twin: DriftPredictionTest.kt.
final class DriftPredictionTests: XCTestCase {

    /// A wind of `kts` from `fromDeg` at every altitude.
    private func uniformWind(kts: Double, fromDeg: Double) -> WindProfile {
        WindProfile(layers: [WindLayer(altFt: 0, speedKts: kts, directionDeg: fromDeg),
                             WindLayer(altFt: 40_000, speedKts: kts, directionDeg: fromDeg)],
                    groundElevFt: 0, fetchTime: "2026-11-28T15:00Z", location: (38.0, -75.0))
    }

    private func predict(apogee: Double = 3000, wind: WindProfile? = nil) -> DriftPrediction {
        predictLanding(launchLat: 38.0, launchLon: -75.0, apogeeAglFt: apogee,
                       drogueRateFps: 60, mainRateFps: 12, mainDeployAglFt: 700,
                       windProfile: wind ?? uniformWind(kts: 10, fromDeg: 270))
    }

    // MARK: - The descent

    func testTheForwardTrackIsTheOldDriftCast() {
        let p = predict()
        // Drogue rate above the main deploy, main rate below.
        XCTAssertEqual(p.descentTimeS, 2300.0 / 60 + 700.0 / 12, accuracy: 1e-9)
        XCTAssertEqual(p.track.first?.altAglFt, 3000)
        XCTAssertEqual(p.track.last?.altAglFt, 0)
        let direct = simulateDescent(startLat: 38, startLon: -75, apogeeAglFt: 3000,
                                     drogueRateFps: 60, mainRateFps: 12, mainDeployAglFt: 700,
                                     windProfile: uniformWind(kts: 10, fromDeg: 270))
        XCTAssertEqual(p.track.map(\.timeS), direct.map(\.timeS))
        XCTAssertEqual(p.track.map(\.lat), direct.map(\.lat))
        XCTAssertTrue(p.track.contains { $0.altAglFt == 700 }, "a layer ends at the main deploy")
    }

    func testUniformWindDriftsWindSpeedTimesDescentTime() {
        let p = predict()
        XCTAssertEqual(p.distanceM, 10 * 0.514444 * p.descentTimeS, accuracy: p.distanceM * 0.002)
        XCTAssertEqual(p.bearingDeg, 90, accuracy: 0.5, "a west wind carries it east")
        XCTAssertEqual(compassLabel(p.bearingDeg), "E")
    }

    func testAHigherApogeeDriftsFarther() {
        XCTAssertGreaterThan(predict(apogee: 5000).distanceM, predict(apogee: 3000).distanceM)
    }

    // MARK: - The rocket's apogee

    func testAnOldRocketFileReadsTheDefaults() throws {
        let json = #"{"id":"6E1F8E0B-6A3C-4E43-9B47-2C4F7B1E2D10","name":"Atlas","drogueRateFps":55}"#
        let r = try JSONDecoder().decode(Rocket.self, from: Data(json.utf8))
        XCTAssertEqual(r.apogeeAglFt, 3000)
        XCTAssertEqual(r.drogueRateFps, 55)
    }

    func testAFileWithTheDroppedDrogueKeyStillDecodes() throws {
        let json = #"{"id":"6E1F8E0B-6A3C-4E43-9B47-2C4F7B1E2D10","name":"Atlas","apogeeAglFt":4200,"drogueDeployAltAglFt":1500}"#
        let r = try JSONDecoder().decode(Rocket.self, from: Data(json.utf8))
        XCTAssertEqual(r.apogeeAglFt, 4200)
        XCTAssertEqual(r.name, "Atlas")
    }

    func testFilesWithTheDroppedDragKStillDecode() throws {
        let rocketJSON = #"{"id":"6E1F8E0B-6A3C-4E43-9B47-2C4F7B1E2D10","name":"Atlas","ballisticDragK":0.0007,"mainRateFps":14}"#
        let r = try JSONDecoder().decode(Rocket.self, from: Data(rocketJSON.utf8))
        XCTAssertEqual(r.mainRateFps, 14)

        var settings = try XCTUnwrap(JSONSerialization.jsonObject(
            with: JSONEncoder().encode(RocketProfile.makeDefault(name: "Board"))) as? [String: Any])
        settings["ballisticDragK"] = 0.0007
        let p = try JSONDecoder().decode(RocketProfile.self,
                                         from: JSONSerialization.data(withJSONObject: settings))
        XCTAssertEqual(p.name, "Board")
        let back = try XCTUnwrap(JSONSerialization.jsonObject(with: JSONEncoder().encode(p)) as? [String: Any])
        XCTAssertNil(back["ballisticDragK"], "the dropped key is not written back")
    }

    func testTheLiveCoastUsesAFixedK() {
        XCTAssertEqual(coastDragK, 5e-4)
    }

    func testTheApogeeRoundTrips() throws {
        var r = Rocket(name: "Atlas")
        r.apogeeAglFt = 5200
        let back = try JSONDecoder().decode(Rocket.self, from: JSONEncoder().encode(r))
        XCTAssertEqual(back, r)
    }

    func testDuplicatingARocketCopiesTheApogee() throws {
        let dir = FileManager.default.temporaryDirectory
            .appendingPathComponent(UUID().uuidString, isDirectory: true)
        defer { try? FileManager.default.removeItem(at: dir) }
        let store = RocketProfileStore(directory: dir,
                                       defaults: UserDefaults(suiteName: "dp-\(UUID().uuidString)")!)
        let a = store.addRocket(name: "A")
        store.updateRocket(a.id) { $0.apogeeAglFt = 4500 }
        let copy = try XCTUnwrap(store.duplicateRocket(a.id))
        XCTAssertEqual(store.rocket(copy.id)?.apogeeAglFt, 4500)
    }

    // MARK: - No drogue

    /// A rocket with one chute, out at apogee: the main's rate all the way
    /// down. The drogue's rate and the main deploy altitude are kept, unused.
    func testARocketWithNoDrogueComesDownAtItsOneRate() {
        var r = Rocket(name: "Atlas")
        r.drogueRateFps = 60
        r.mainRateFps = 12
        XCTAssertEqual(r.rateAboveMainFps, 60)
        r.hasDrogue = false
        XCTAssertEqual(r.rateAboveMainFps, 12)
        XCTAssertEqual(r.drogueRateFps, 60)

        let wind = uniformWind(kts: 10, fromDeg: 270)
        let p = predictLanding(launchLat: 38.0, launchLon: -75.0, apogeeAglFt: 3000,
                               drogueRateFps: r.rateAboveMainFps, mainRateFps: r.mainRateFps,
                               mainDeployAglFt: r.mainDeployAltAglFt, windProfile: wind)
        XCTAssertEqual(p.descentTimeS, 3000.0 / 12, accuracy: 1e-9)
        XCTAssertGreaterThan(p.distanceM, predict(wind: wind).distanceM, "longer under the main, so farther")
    }

    func testTheDrogueSwitchRoundTripsAndAnOldFileHasADrogue() throws {
        let json = #"{"id":"6E1F8E0B-6A3C-4E43-9B47-2C4F7B1E2D10","name":"Atlas","drogueRateFps":55}"#
        var r = try JSONDecoder().decode(Rocket.self, from: Data(json.utf8))
        XCTAssertTrue(r.hasDrogue)

        r.hasDrogue = false
        let back = try JSONDecoder().decode(Rocket.self, from: JSONEncoder().encode(r))
        XCTAssertEqual(back, r)
        XCTAssertFalse(back.hasDrogue)
        XCTAssertEqual(back.drogueRateFps, 55, "the hidden number is kept")
        let written = try XCTUnwrap(JSONSerialization.jsonObject(with: JSONEncoder().encode(r)) as? [String: Any])
        XCTAssertEqual(written["hasDrogue"] as? Bool, false, "Android reads the same key")
    }

    /// The callouts and the live prediction read the rocket's settings, so
    /// the switch is copied there; a copy of the rocket has it too.
    func testTheDrogueSwitchReachesTheRocketsSettingsAndItsCopy() throws {
        let dir = FileManager.default.temporaryDirectory
            .appendingPathComponent(UUID().uuidString, isDirectory: true)
        defer { try? FileManager.default.removeItem(at: dir) }
        let store = RocketProfileStore(directory: dir,
                                       defaults: UserDefaults(suiteName: "dp-\(UUID().uuidString)")!)
        let a = store.addRocket(name: "A")
        XCTAssertEqual(store.settings(of: a.id)?.hasDrogue, true)
        store.updateRocket(a.id) { $0.hasDrogue = false }
        XCTAssertEqual(store.settings(of: a.id)?.hasDrogue, false)
        let copy = try XCTUnwrap(store.duplicateRocket(a.id))
        XCTAssertEqual(store.rocket(copy.id)?.hasDrogue, false)
        XCTAssertEqual(store.settings(of: copy.id)?.hasDrogue, false)
    }

    // MARK: - Labels

    func testCompassLabels() {
        XCTAssertEqual(compassLabel(0), "N")
        XCTAssertEqual(compassLabel(359), "N")
        XCTAssertEqual(compassLabel(62), "ENE")
        XCTAssertEqual(compassLabel(180), "S")
        XCTAssertEqual(compassLabel(247.5), "WSW")
        XCTAssertEqual(compassLabel(-45), "NW")
    }

    func testDurationLabel() {
        XCTAssertEqual(DriftPredictionView.durationLabel(48.4), "48 s")
        XCTAssertEqual(DriftPredictionView.durationLabel(155), "2 min 35 s")
    }
}
