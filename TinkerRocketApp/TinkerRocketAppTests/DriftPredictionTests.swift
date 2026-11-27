import XCTest
@testable import TinkerRocketApp

/// Drift Prediction (docs/plans/rockets-and-devices.md): the forward descent
/// with free fall before the drogue opens, the rocket's new recovery fields,
/// the live prediction's use of the drogue deploy, and the labels. Android twin: DriftPredictionTest.kt.
final class DriftPredictionTests: XCTestCase {

    private let g = 9.80665

    /// A wind of `kts` from `fromDeg` at every altitude.
    private func uniformWind(kts: Double, fromDeg: Double) -> WindProfile {
        WindProfile(layers: [WindLayer(altFt: 0, speedKts: kts, directionDeg: fromDeg),
                             WindLayer(altFt: 40_000, speedKts: kts, directionDeg: fromDeg)],
                    groundElevFt: 0, fetchTime: "2026-11-28T15:00Z", location: (38.0, -75.0))
    }

    private func predict(apogee: Double = 3000, drogueAt: Double? = nil, k: Double = 5e-4,
                         wind: WindProfile? = nil) -> DriftPrediction {
        predictLanding(launchLat: 38.0, launchLon: -75.0,
                       apogeeAglFt: apogee, drogueDeployAglFt: drogueAt,
                       drogueRateFps: 60, mainRateFps: 12, mainDeployAglFt: 700,
                       dragK: k, windProfile: wind ?? uniformWind(kts: 10, fromDeg: 270))
    }

    // MARK: - Free fall

    func testFreeFallWithoutDragIsHalfGTSquared() {
        XCTAssertEqual(freeFallTimeS(distanceM: 100, dragK: 0), (200 / g).squareRoot(), accuracy: 1e-12)
        XCTAssertEqual(freeFallTimeS(distanceM: 0, dragK: 5e-4), 0, accuracy: 1e-12)
    }

    func testFreeFallWithDragMatchesTheClosedForm() {
        for (s, k) in [(100.0, 5e-4), (600.0, 5e-4), (3000.0, 1e-3), (50.0, 0.02)] {
            let t = freeFallTimeS(distanceM: s, dragK: k)
            // s(t) = ln(cosh(t·√(g·k)))/k
            XCTAssertEqual(log(cosh(t * (g * k).squareRoot())) / k, s, accuracy: s * 1e-9)
            XCTAssertGreaterThan(t, freeFallTimeS(distanceM: s, dragK: 0), "drag slows the fall")
        }
    }

    func testFreeFallIsContinuousWhereTheFormulaSwitches() {
        let k = 0.01
        let below = freeFallTimeS(distanceM: 19.999 / k, dragK: k)
        let above = freeFallTimeS(distanceM: 20.001 / k, dragK: k)
        XCTAssertEqual(below, above, accuracy: 0.01)
        XCTAssertLessThan(below, above)
    }

    // MARK: - The descent

    func testDrogueAtApogeeIsTheOldForwardTrack() {
        let atApogee = predict(drogueAt: nil)
        let explicit = predict(drogueAt: 3000)
        let noDrag = predict(drogueAt: nil, k: 0)
        XCTAssertEqual(atApogee.track.map(\.timeS), explicit.track.map(\.timeS))
        XCTAssertEqual(atApogee.track.map(\.lat), noDrag.track.map(\.lat), "drag k only matters before the drogue")
        // The old model: drogue rate above the main deploy, main rate below.
        XCTAssertEqual(atApogee.descentTimeS, 2300.0 / 60 + 700.0 / 12, accuracy: 1e-9)
        XCTAssertEqual(atApogee.track.first?.altAglFt, 3000)
        XCTAssertEqual(atApogee.track.last?.altAglFt, 0)
    }

    func testUniformWindDriftsWindSpeedTimesDescentTime() {
        let p = predict()
        XCTAssertEqual(p.distanceM, 10 * 0.514444 * p.descentTimeS, accuracy: p.distanceM * 0.002)
        XCTAssertEqual(p.bearingDeg, 90, accuracy: 0.5, "a west wind carries it east")
        XCTAssertEqual(compassLabel(p.bearingDeg), "E")
    }

    func testALateDrogueFallsFreelyAndLandsNearer() {
        let early = predict()
        let late = predict(drogueAt: 1500)
        let freeFall = freeFallTimeS(distanceM: ftToM(1500), dragK: 5e-4)
        XCTAssertEqual(late.descentTimeS, freeFall + 800.0 / 60 + 700.0 / 12, accuracy: 1e-6)
        XCTAssertLessThan(late.descentTimeS, early.descentTimeS)
        XCTAssertLessThan(late.distanceM, early.distanceM)
        XCTAssertTrue(late.track.contains { $0.altAglFt == 1500 }, "a layer ends at the drogue deploy")
    }

    func testADrogueBelowTheMainDeployHasNoDroguePhase() {
        let p = predict(drogueAt: 300)
        let freeFall = freeFallTimeS(distanceM: ftToM(2300), dragK: 5e-4)
        XCTAssertEqual(p.descentTimeS, freeFall + 700.0 / 12, accuracy: 1e-6)
    }

    func testADrogueAboveApogeeIsClampedToApogee() {
        XCTAssertEqual(predict(drogueAt: 5000).track.map(\.timeS), predict(drogueAt: nil).track.map(\.timeS))
    }

    func testReverseUsesTheSameLayerTimes() {
        let wind = uniformWind(kts: 15, fromDeg: 200)
        let forward = simulateDescent(startLat: 38, startLon: -75, apogeeAglFt: 4000,
                                      drogueRateFps: 60, mainRateFps: 12, mainDeployAglFt: 700,
                                      windProfile: wind, direction: "forward",
                                      drogueDeployAglFt: 2000, dragK: 5e-4)
        let reverse = simulateDescent(startLat: 38, startLon: -75, apogeeAglFt: 4000,
                                      drogueRateFps: 60, mainRateFps: 12, mainDeployAglFt: 700,
                                      windProfile: wind, direction: "reverse",
                                      drogueDeployAglFt: 2000, dragK: 5e-4)
        XCTAssertEqual(forward.last!.timeS, reverse.last!.timeS, accuracy: 1e-9)
    }

    // MARK: - The rocket's fields

    func testAnOldRocketFileReadsTheDefaults() throws {
        let json = #"{"id":"6E1F8E0B-6A3C-4E43-9B47-2C4F7B1E2D10","name":"Atlas","drogueRateFps":55}"#
        let r = try JSONDecoder().decode(Rocket.self, from: Data(json.utf8))
        XCTAssertEqual(r.apogeeAglFt, 3000)
        XCTAssertNil(r.drogueDeployAltAglFt)
        XCTAssertEqual(r.drogueRateFps, 55)
    }

    func testTheNewFieldsRoundTrip() throws {
        var r = Rocket(name: "Atlas")
        r.apogeeAglFt = 5200
        r.drogueDeployAltAglFt = 1200
        let back = try JSONDecoder().decode(Rocket.self, from: JSONEncoder().encode(r))
        XCTAssertEqual(back, r)
    }

    func testDuplicatingARocketCopiesApogeeAndDrogueDeploy() throws {
        let dir = FileManager.default.temporaryDirectory
            .appendingPathComponent(UUID().uuidString, isDirectory: true)
        defer { try? FileManager.default.removeItem(at: dir) }
        let store = RocketProfileStore(directory: dir,
                                       defaults: UserDefaults(suiteName: "dp-\(UUID().uuidString)")!)
        let a = store.addRocket(name: "A")
        store.updateRocket(a.id) { $0.apogeeAglFt = 4500; $0.drogueDeployAltAglFt = 1000 }
        let copy = try XCTUnwrap(store.duplicateRocket(a.id))
        XCTAssertEqual(store.rocket(copy.id)?.apogeeAglFt, 4500)
        XCTAssertEqual(store.rocket(copy.id)?.drogueDeployAltAglFt, 1000)
    }

    func testALateDrogueStartsAtHalfTheApogee() {
        XCTAssertEqual(RecoveryFields.lateDrogueStart(apogeeFt: 3000), 1500)
        XCTAssertEqual(RecoveryFields.lateDrogueStart(apogeeFt: 2950), 1500)
        XCTAssertEqual(RecoveryFields.lateDrogueStart(apogeeFt: 1230), 600)
    }

    // MARK: - Live landing prediction

    private let k = 5e-4

    private func liveProfile() -> RocketProfile {
        var p = RocketProfile.makeDefault(name: "T")
        p.drogueRateFps = 60
        p.mainRateFps = 12
        p.mainDeployAltAglFt = 700
        p.ballisticDragK = 5e-4
        return p
    }

    private func live(alt: Double, vU: Double, drogueAt: Double?) -> [TrackPoint] {
        simulateDescentForLanding(startLat: 38, startLon: -75, currentAltAglFt: alt,
                                  observedVerticalRateMps: vU, profile: liveProfile(),
                                  wind: uniformWind(kts: 12, fromDeg: 300),
                                  drogueDeployAglFt: drogueAt, dragK: k)
    }

    func testWithNoDrogueDeployTheLiveDescentIsUnchanged() {
        // The observed rate stands in for the drogue rate above the main, as before.
        let fps = 20 * 3.28084
        XCTAssertEqual(live(alt: 2500, vU: -20, drogueAt: nil).last!.timeS,
                       1800 / fps + 700.0 / 12, accuracy: 1e-6)
        XCTAssertEqual(live(alt: 2500, vU: 0, drogueAt: nil).last!.timeS,
                       1800.0 / 60 + 700.0 / 12, accuracy: 1e-6)
    }

    func testAboveALateDrogueTheRocketKeepsFallingFree() {
        let fromRest = live(alt: 2500, vU: 0, drogueAt: 1500).last!.timeS
        XCTAssertEqual(fromRest, freeFallTimeS(distanceM: ftToM(1000), dragK: k) + 800.0 / 60 + 700.0 / 12,
                       accuracy: 1e-6)

        // Already falling at 40 m/s: the fall continues from the equivalent origin.
        let s0 = equivalentFreeFallFt(fallRateMps: 40, dragK: k)
        let fast = live(alt: 2500, vU: -40, drogueAt: 1500).last!.timeS
        let freeFall = freeFallTimeS(distanceM: ftToM(1000 + s0), dragK: k)
                     - freeFallTimeS(distanceM: ftToM(s0), dragK: k)
        XCTAssertEqual(fast, freeFall + 800.0 / 60 + 700.0 / 12, accuracy: 1e-6)
        XCTAssertLessThan(fast, fromRest)
    }

    func testBelowTheDrogueDeployTheObservedRateStillWins() {
        let fps = 20 * 3.28084
        XCTAssertEqual(live(alt: 1200, vU: -20, drogueAt: 1500).last!.timeS,
                       500 / fps + 700.0 / 12, accuracy: 1e-6)
    }

    func testTheEquivalentFallDistanceRoundTrips() {
        for v0 in [5.0, 40.0, 100.0] {
            let s = ftToM(equivalentFreeFallFt(fallRateMps: v0, dragK: k))
            XCTAssertEqual((g / k * (1 - exp(-2 * k * s))).squareRoot(), v0, accuracy: 1e-6)
        }
        XCTAssertEqual(ftToM(equivalentFreeFallFt(fallRateMps: 10, dragK: 0)), 100 / (2 * g), accuracy: 1e-9)
        XCTAssertEqual(equivalentFreeFallFt(fallRateMps: -5, dragK: k), 0)
        // At or past terminal speed (about 140 m/s at k = 0.0005) it is capped.
        let capped = equivalentFreeFallFt(fallRateMps: 500, dragK: k)
        XCTAssertTrue(capped.isFinite)
        XCTAssertEqual(capped, equivalentFreeFallFt(fallRateMps: (0.999 * g / k).squareRoot(), dragK: k),
                       accuracy: 1e-6)
    }

    func testCoastWithALateDrogueComesDownSooner() {
        func cast(_ drogueAt: Double?) -> (track: [TrackPoint], descent: [TrackPoint]) {
            simulateAscentThenDescent(startLat: 38, startLon: -75, currentAltAglFt: 1500,
                                      velocityENUMps: (e: 5, n: 0, u: 80), profile: liveProfile(),
                                      dragK: k, wind: uniformWind(kts: 12, fromDeg: 300),
                                      drogueDeployAglFt: drogueAt)
        }
        let atApogee = cast(nil)
        let apogee = atApogee.descent.first!.altAglFt
        XCTAssertGreaterThan(apogee, 1600, "the coast climbs past the late drogue")
        XCTAssertEqual(atApogee.descent.last!.timeS, (apogee - 700) / 60 + 700.0 / 12, accuracy: 1e-6,
                       "no drogue deploy: drogue rate from apogee, as before")
        let late = cast(1500)
        XCTAssertEqual(late.descent.first!.altAglFt, apogee)
        XCTAssertLessThan(late.descent.last!.timeS, atApogee.descent.last!.timeS)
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
