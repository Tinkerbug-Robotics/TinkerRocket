import XCTest
@testable import TinkerRocketApp

/// A rocket's airframe numbers: kept with the rocket and never sent, and the
/// gains worked out from them, which go in its settings as a typed edit does.
/// The calculation: AirframeGainsTests. The page: RocketPagesTests.
@MainActor
final class AirframeTests: XCTestCase {

    private var directory: URL!
    private var suiteName: String!
    private var defaults: UserDefaults!

    override func setUp() async throws {
        directory = FileManager.default.temporaryDirectory
            .appendingPathComponent("AirframeTests-\(UUID().uuidString)", isDirectory: true)
        suiteName = "AirframeTests-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suiteName)
    }

    override func tearDown() async throws {
        try? FileManager.default.removeItem(at: directory)
        defaults.removePersistentDomain(forName: suiteName)
    }

    private func makeStore() -> RocketProfileStore {
        RocketProfileStore(directory: directory, defaults: defaults)
    }

    private func rocketFile(_ id: UUID) -> URL {
        directory.appendingPathComponent("Rockets/\(id.uuidString).json")
    }

    private func json(_ data: Data) throws -> [String: Any] {
        try XCTUnwrap(JSONSerialization.jsonObject(with: data) as? [String: Any])
    }

    /// The store's file of a rocket with `airframe` in it, as it is or left out.
    private func write(_ airframe: Any?, in id: UUID) throws {
        var rocket = try json(Data(contentsOf: rocketFile(id)))
        rocket["airframe"] = airframe
        try JSONSerialization.data(withJSONObject: rocket).write(to: rocketFile(id))
    }

    // MARK: - Storage

    /// Under the keys of the shared cases, which Android stores too, and no others.
    func testItIsKeptWithTheRocket() throws {
        let store = makeStore(), id = store.addRocket(name: "Atlas").id
        XCTAssertNil(store.rocket(id)?.airframe)
        XCTAssertNil(try json(Data(contentsOf: rocketFile(id)))["airframe"], "none has no key")

        let airframe = try AirframeCases.named("3 in testbed").airframe
        store.updateRocket(id) { $0.airframe = airframe }
        XCTAssertEqual(makeStore().rocket(id)?.airframe, airframe)
        XCTAssertEqual(makeStore().rockets, store.rockets)

        let shared = try XCTUnwrap(json(Data(contentsOf: AirframeCases.file))["cases"] as? [[String: Any]])
        let kept = try json(Data(contentsOf: rocketFile(id)))["airframe"]
        XCTAssertEqual(kept as? NSDictionary, shared[0]["airframe"] as? NSDictionary)

        store.updateRocket(id) { $0.airframe = nil }
        XCTAssertNil(try json(Data(contentsOf: rocketFile(id)))["airframe"])
    }

    func testAFileFromBeforeItReads() throws {
        let id = makeStore().addRocket(name: "Atlas").id
        try write(nil, in: id)
        XCTAssertEqual(makeStore().rocket(id)?.name, "Atlas")
        XCTAssertNil(try XCTUnwrap(makeStore().rocket(id)).airframe)
    }

    func testAMissingNumberIsNotEnteredYet() throws {
        let id = makeStore().addRocket(name: "Atlas").id
        try write(["cfdSpeed": 80, "tabForceN": NSNull(), "motors": [["name": "H242", "thrustN": 153.5], [:]]], in: id)
        var want = Airframe()
        want.cfdSpeed = 80
        want.motors = [Airframe.Motor(), Airframe.Motor()]
        want.motors[0].name = "H242"
        want.motors[0].thrustN = 153.5
        XCTAssertEqual(makeStore().rocket(id)?.airframe, want)

        try write([:] as [String: Any], in: id)
        XCTAssertEqual(makeStore().rocket(id)?.airframe, Airframe())
    }

    func testAMalformedOneDoesNotLoseTheRocket() throws {
        let store = makeStore(), id = store.addRocket(name: "Atlas").id
        store.updateRocket(id) { $0.apogeeAglFt = 1234 }
        let malformed: [Any] = [5, "none", [1, 2], NSNull(), ["cfdSpeed": "fast"], ["motors": 2], ["motors": [3]],
                                ["cfdSpeed": 80, "motors": [["thrustN": [1]]]]]
        for one in malformed {
            try write(one, in: id)
            let read = try XCTUnwrap(makeStore().rocket(id), "\(one)")
            XCTAssertNil(read.airframe, "\(one)")
            XCTAssertEqual(read.name, "Atlas")
            XCTAssertEqual(read.apogeeAglFt, 1234)
        }
    }

    func testADuplicateTakesItAlong() throws {
        let store = makeStore(), id = store.addRocket(name: "Atlas").id
        let airframe = try AirframeCases.named("big rocket").airframe
        store.updateRocket(id) { $0.airframe = airframe }
        let copy = try XCTUnwrap(store.duplicateRocket(id)).id
        XCTAssertEqual(makeStore().rocket(copy)?.airframe, airframe)
        // Its own from now on.
        store.updateRocket(copy) { $0.airframe?.motors[0].thrustN = 1 }
        XCTAssertEqual(makeStore().rocket(id)?.airframe, airframe)
    }

    // MARK: - The settings

    /// The numbers are the app's own: no board is owed anything for them, and
    /// the settings stay as they are.
    func testChangingItOwesNothing() throws {
        let store = makeStore(), id = store.addRocket(name: "Atlas").id
        store.edit(id) { $0.pidKp = 0.2 }
        store.moveBoard("A", to: id)
        store.delivered([.pid], to: "A")
        let before = try filesOnDisk(in: directory), settings = store.settings(of: id)
        let airframe = try AirframeCases.named("3 in testbed").airframe
        store.updateRocket(id) { $0.airframe = airframe }
        store.updateRocket(id) { $0.airframe?.servoLagMs = 60 }
        XCTAssertEqual(store.settings(of: id), settings)
        XCTAssertEqual(store.owned(by: id), [.pid])
        XCTAssertEqual(store.owed(to: "A"), [])
        let after = try filesOnDisk(in: directory)
        XCTAssertEqual(Set(after.keys.filter { after[$0] != before[$0] }), ["Rockets/\(id.uuidString).json"])
    }

    /// The gains, and Max Fin when there is one: nothing else. Flight
    /// stabilization is not switched on by it.
    func testTheGainsGoInTheSettingsLikeATypedEdit() throws {
        let gains: Set<String> = ["pnAccelToFin", "pnGainFallSpeed", "pnRateDamp", "pnBoostTilt"]
        for (name, fields) in [("big rocket", gains.union(["pnMaxFinDeg"])), ("67 mm rocket", gains)] {
            let one = try AirframeCases.named(name)
            guard case .worked(let result) = AirframeGains.workOut(one.airframe, one.flight.inputs) else {
                return XCTFail(name)
            }
            let store = makeStore(), id = store.addRocket(name: name).id
            store.moveBoard(name, to: id)
            let before = try XCTUnwrap(store.settings(of: id))
            XCTAssertFalse(before.holds(result), name)

            store.edit(id) { $0.take(result) }
            let after = try XCTUnwrap(store.settings(of: id))
            XCTAssertTrue(after.holds(result), name)
            let old = try json(JSONEncoder().encode(before)), new = try json(JSONEncoder().encode(after))
            XCTAssertEqual(Set(new.keys.filter { new[$0] as? NSObject != old[$0] as? NSObject }),
                           fields.union(["ownedGroups", "updatedAt"]), name)
            XCTAssertEqual(after.pnAccelToFin, Float(result.gains.accelToFin))
            XCTAssertEqual(after.pnGainFallSpeed, Float(result.gains.gainFallSpeed))
            XCTAssertEqual(after.pnRateDamp, Float(result.gains.rateDamp))
            XCTAssertEqual(after.pnBoostTilt, Float(result.gains.boostTilt))
            XCTAssertEqual(after.pnMaxFinDeg, result.maxFin.map { Float($0) } ?? before.pnMaxFinDeg)
            XCTAssertEqual(store.owned(by: id), [.flightStabilization], name)
            XCTAssertEqual(store.owed(to: name), [.flightStabilization], name)

            // There already: no board is owed them again.
            store.delivered([.flightStabilization], to: name)
            store.edit(id) { $0.take(result) }
            XCTAssertEqual(store.owed(to: name), [], name)
        }
    }

    /// The rocket takes what the calculation gives it.
    func testNoGainsAreOutsideWhatTheRocketAccepts() throws {
        for one in try AirframeCases.read().cases {
            guard case .worked(let result) = AirframeGains.workOut(one.airframe, one.flight.inputs) else { continue }
            var settings = RocketProfile.makeDefault(name: "")
            settings.take(result)
            XCTAssertNil(SettingsLimits.refusal(.flightStabilization, settings), one.name)
        }
    }

    /// The check goes by the rocket's own settings: the delay in seconds.
    func testWhatTheCheckTakesFromTheSettings() {
        var settings = RocketProfile.makeDefault(name: "")
        settings.pnKpPos = 0.5
        settings.pnKdVel = 1.25
        settings.rollDelayMs = 250
        settings.rollMinSpeedMps = 25
        settings.pnMinSpeed = 12
        XCTAssertEqual(settings.airframeFlight, AirframeGains.Flight(posGain: 0.5, velGain: 1.25, startDelay: 0.25,
                                                                    startSpeed: 25, minSpeed: 12))
    }
}
