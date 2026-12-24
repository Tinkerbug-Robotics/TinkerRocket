//
//  RocketProfileStoreTests.swift
//  TinkerRocketAppTests
//
//  CRUD, persistence, legacy migration, and Codable round-trip for the
//  per-rocket profile store (issue #132).
//

import XCTest
@testable import TinkerRocketApp

final class RocketProfileStoreTests: XCTestCase {

    private var tempDir: URL!
    private var suiteName: String!
    private var defaults: UserDefaults!

    override func setUpWithError() throws {
        tempDir = FileManager.default.temporaryDirectory
            .appendingPathComponent("ProfileTests-\(UUID().uuidString)", isDirectory: true)
        suiteName = "ProfileTests-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suiteName)
    }

    override func tearDownWithError() throws {
        try? FileManager.default.removeItem(at: tempDir)
        defaults.removePersistentDomain(forName: suiteName)
    }

    private func makeStore() -> RocketProfileStore {
        RocketProfileStore(directory: tempDir, defaults: defaults)
    }

    // MARK: - CRUD

    func testAddCreatesProfileAndPersists() {
        let store = makeStore()
        XCTAssertTrue(store.profiles.isEmpty)

        let p = store.add(name: "Big Bertha")
        XCTAssertEqual(store.profiles.count, 1)
        XCTAssertEqual(p.name, "Big Bertha")
        // add() must not auto-activate.
        XCTAssertNil(store.activeId)

        // A fresh store over the same dir reloads it.
        let reloaded = makeStore()
        XCTAssertEqual(reloaded.profiles.count, 1)
        XCTAssertEqual(reloaded.profiles.first?.name, "Big Bertha")
    }

    func testAddDedupesNames() {
        let store = makeStore()
        store.add(name: "Arcas")
        store.add(name: "Arcas")
        store.add(name: "Arcas")
        let names = store.profiles.map { $0.name }.sorted()
        XCTAssertEqual(names, ["Arcas", "Arcas 2", "Arcas 3"])
    }

    func testDuplicateDropsMagCalAndRenames() {
        let store = makeStore()
        let src = store.add(name: "Source")
        store.update(src.id) {
            $0.pidKp = 0.42
            $0.magCal = MagCalData(offsetX: 1, offsetY: 2, offsetZ: 3,
                                   fieldR_uT: 48, residualUT: 2,
                                   calibratedOnUnitID: "ABC123",
                                   calibratedAt: Date())
            $0.sensorCal = SensorCalData(gyroX: 4, gyroY: 5, gyroZ: 6,
                                         hgX: 0.1, hgY: 0.2, hgZ: 0.3,
                                         calibratedOnUnitID: "ABC123",
                                         calibratedAt: Date())
        }

        let copy = store.duplicate(src.id)
        XCTAssertNotNil(copy)
        XCTAssertEqual(copy?.name, "Source copy")
        XCTAssertEqual(copy?.pidKp, 0.42)          // tuning copied
        XCTAssertNil(copy?.magCal)                  // cal NOT copied (board-specific)
        XCTAssertNil(copy?.sensorCal)               // sensor cal NOT copied either
        XCTAssertNil(copy?.lastUsedUnitID)
        XCTAssertNotEqual(copy?.id, src.id)
        XCTAssertEqual(store.profiles.count, 2)
    }

    func testRenamePersists() {
        let store = makeStore()
        let p = store.add(name: "Old")
        store.rename(p.id, to: "New")
        XCTAssertEqual(store.profiles.first?.name, "New")
        XCTAssertEqual(makeStore().profiles.first?.name, "New")
    }

    func testDeleteRemovesFileAndClearsActive() {
        let store = makeStore()
        let a = store.add(name: "A")
        store.setActive(a.id)
        XCTAssertEqual(store.activeId, a.id)

        store.delete(a.id)
        XCTAssertTrue(store.profiles.isEmpty)
        XCTAssertNil(store.activeId)
        // The on-disk file is gone too.
        XCTAssertTrue(makeStore().profiles.isEmpty)
    }

    func testDeleteActiveFallsBackToAnotherProfile() {
        let store = makeStore()
        let a = store.add(name: "A")
        let b = store.add(name: "B")
        store.setActive(a.id)
        store.delete(a.id)
        // Active falls back to a remaining profile rather than going nil.
        XCTAssertEqual(store.activeId, b.id)
    }

    // MARK: - #1043: the delete fallback is not a user choice

    /// `delete(_:)` keeps moving `activeId` to a survivor, but it now says so.
    /// `ActiveRocketSyncer` treats any `activeId` change as the explicit "make
    /// this rocket fly these settings" act and pushes 13 config frames plus
    /// calibration to a connected board — so without this marker, a swipe at
    /// the pad sent another airframe's PYRO TRIGGER MODES to the rocket and
    /// rebound the board to it.
    func testDeletingTheActiveProfileMarksTheFallback() {
        let store = makeStore()
        let a = store.add(name: "A")
        let b = store.add(name: "B")
        store.setActive(a.id)
        XCTAssertNil(store.deleteFallbackActiveId)

        store.delete(a.id)
        XCTAssertEqual(store.activeId, b.id)
        XCTAssertEqual(store.deleteFallbackActiveId, b.id,
                       "the successor must be flagged as a fallback, not a user choice")
    }

    /// Deleting a profile that is NOT active changes nothing about the active
    /// one, so there is no fallback to mark.
    func testDeletingAnInactiveProfileMarksNothing() {
        let store = makeStore()
        let a = store.add(name: "A")
        let b = store.add(name: "B")
        store.setActive(a.id)
        store.delete(b.id)
        XCTAssertEqual(store.activeId, a.id)
        XCTAssertNil(store.deleteFallbackActiveId)
    }

    /// Deleting the last profile leaves no successor — iOS then hits the same
    /// no-profile guard as Android and pushes nothing, which is why the
    /// divergence only ever appeared when a profile survived.
    func testDeletingTheLastProfileLeavesNoFallback() {
        let store = makeStore()
        let a = store.add(name: "A")
        store.setActive(a.id)
        store.delete(a.id)
        XCTAssertNil(store.activeId)
        XCTAssertNil(store.deleteFallbackActiveId)
    }

    /// An explicit pick IS a user choice, and must clear a stale marker so the
    /// next switch pushes normally.
    func testExplicitSetActiveClearsTheFallbackMarker() {
        let store = makeStore()
        let a = store.add(name: "A")
        let b = store.add(name: "B")
        let c = store.add(name: "C")
        store.setActive(a.id)
        store.delete(a.id)
        XCTAssertNotNil(store.deleteFallbackActiveId)

        store.setActive(c.id)
        XCTAssertNil(store.deleteFallbackActiveId,
                     "picking a profile by hand must not be mistaken for a delete fallback")
        XCTAssertEqual(store.activeId, c.id)
        _ = b
    }

    /// The marker is consumed once; a second read must not suppress a real
    /// later switch.
    func testClearingTheMarkerIsIdempotent() {
        let store = makeStore()
        let a = store.add(name: "A")
        _ = store.add(name: "B")
        store.setActive(a.id)
        store.delete(a.id)
        store.clearDeleteFallbackMarker()
        XCTAssertNil(store.deleteFallbackActiveId)
        store.clearDeleteFallbackMarker()
        XCTAssertNil(store.deleteFallbackActiveId)
    }

    func testSetActivePersistsAcrossReload() {
        let store = makeStore()
        store.add(name: "A")
        let b = store.add(name: "B")
        store.setActive(b.id)

        let reloaded = makeStore()
        XCTAssertEqual(reloaded.activeId, b.id)
        XCTAssertEqual(reloaded.activeProfile?.name, "B")
    }

    func testUpdateBumpsTimestamp() {
        let store = makeStore()
        let p = store.add(name: "A")
        let before = p.updatedAt
        // Ensure a measurable delta.
        Thread.sleep(forTimeInterval: 0.01)
        store.update(p.id) { $0.cameraType = 1 }
        let after = store.profiles.first!.updatedAt
        XCTAssertGreaterThan(after, before)
        XCTAssertEqual(store.profiles.first?.cameraType, 1)
    }

    // MARK: - Resilience

    func testCorruptFileSkippedOnLoad() throws {
        let store = makeStore()
        store.add(name: "Good")
        // Drop a garbage .json next to the real one.
        let junk = tempDir.appendingPathComponent("\(UUID().uuidString).json")
        try Data("not json".utf8).write(to: junk)

        let reloaded = makeStore()
        XCTAssertEqual(reloaded.profiles.count, 1)
        XCTAssertEqual(reloaded.profiles.first?.name, "Good")
    }

    func testDanglingActiveIdReconciled() {
        let store = makeStore()
        let a = store.add(name: "A")
        store.setActive(a.id)
        store.delete(a.id)
        // Manually point active at a now-nonexistent id, then reload.
        defaults.set(UUID().uuidString, forKey: "activeRocketProfileId")
        let reloaded = makeStore()
        XCTAssertNil(reloaded.activeId)
    }

    // MARK: - Codable round-trip

    func testProfileCodableRoundTrip() throws {
        var p = RocketProfile.makeDefault(name: "RT")
        p.notes = "4in glass, J motors"
        p.pidKp = 0.123
        p.servoBias2 = -17
        p.cameraType = 1
        p.rollWaypoints = [
            RollWaypoint(timeSeconds: 0, angleDeg: 0, mode: .nullRate),
            RollWaypoint(timeSeconds: 2.5, angleDeg: 90, mode: .angle),
        ]
        p.pyro2Enabled = true
        p.pyro2TriggerValue = 213
        // Recovery fields (#156) — non-default to prove they survive round-trip.
        p.drogueRateFps = 55.0
        p.mainRateFps = 14.0
        p.mainDeployAltAglFt = 600.0
        p.magCal = MagCalData(offsetX: -5, offsetY: 6, offsetZ: 7,
                              fieldR_uT: 49.5, residualUT: 1.5,
                              calibratedOnUnitID: "DEAD::BEEF",
                              calibratedAt: Date(timeIntervalSince1970: 1_700_000_000))
        p.sensorCal = SensorCalData(gyroX: -8, gyroY: 9, gyroZ: -10,
                                    hgX: 0.05, hgY: -0.06, hgZ: 9.81,
                                    calibratedOnUnitID: "DEAD::BEEF",
                                    calibratedAt: Date(timeIntervalSince1970: 1_700_000_500))

        let data = try JSONEncoder().encode(p)
        let back = try JSONDecoder().decode(RocketProfile.self, from: data)
        XCTAssertEqual(p, back)
    }

    /// Pre-#156 profile JSON (no recovery fields) must still load — the
    /// store does `try? decode(...)` and silently drops failures, so a
    /// regression here would erase saved profiles on app upgrade.  Also
    /// carries the retired "soundsEnabled" key, which must be ignored.
    func testLegacyProfileMissingRecoveryFieldsLoads() throws {
        let legacyJSON = """
        {
          "id": "11111111-2222-3333-4444-555555555555",
          "name": "Legacy",
          "createdAt": 1700000000.0,
          "updatedAt": 1700000000.0,
          "notes": "from before recovery fields",
          "soundsEnabled": false,
          "servoControlEnabled": true,
          "gainScheduleEnabled": true,
          "useAngleControl": false,
          "rollDelayMs": 0,
          "guidanceEnabled": false,
          "cameraType": 2,
          "servoBias1": 85, "servoBias2": 0, "servoBias3": 0, "servoBias4": 0,
          "servoHz": 333, "servoMinUs": 1250, "servoMaxUs": 1750,
          "pidKp": 0.08, "pidKi": 0.005, "pidKd": 0.003,
          "pidMinCmd": -10.0, "pidMaxCmd": 10.0,
          "rollWaypoints": [],
          "pyro1Enabled": false, "pyro1TriggerMode": 0, "pyro1TriggerValue": 1.0,
          "pyro2Enabled": false, "pyro2TriggerMode": 0, "pyro2TriggerValue": 100.0
        }
        """
        let data = legacyJSON.data(using: .utf8)!
        let p = try JSONDecoder().decode(RocketProfile.self, from: data)
        XCTAssertEqual(p.name, "Legacy")
        // Missing keys must fall back to RocketProfile's defaults.
        XCTAssertEqual(p.drogueRateFps, 60.0)
        XCTAssertEqual(p.mainRateFps, 12.0)
        XCTAssertEqual(p.mainDeployAltAglFt, 700.0)
    }

    // MARK: - Migration

    private func seedLegacyDefaults() {
        defaults.set(false, forKey: "servoControlEnabled")
        defaults.set(1, forKey: "cameraType")
        defaults.set(true, forKey: "useAngleControl")
        defaults.set(150.0, forKey: "rollDelayMs")
        defaults.set(90.0, forKey: "servoBias1")
        defaults.set(0.111, forKey: "pidKp")
        defaults.set(0.222, forKey: "pidKi")
        let roll = "[[\"0.0\",\"0\",\"1\"],[\"2.0\",\"45\",\"0\"]]"
        defaults.set(roll, forKey: "rollProfileJSON")
    }

    func testMigrationCreatesDefaultFromLegacyKeys() {
        seedLegacyDefaults()
        let store = makeStore()

        XCTAssertEqual(store.profiles.count, 1)
        let p = try! XCTUnwrap(store.activeProfile)
        XCTAssertEqual(p.name, "Default")
        XCTAssertFalse(p.servoControlEnabled)
        XCTAssertEqual(p.cameraType, 1)
        XCTAssertTrue(p.useAngleControl)
        XCTAssertEqual(p.rollDelayMs, 150)
        XCTAssertEqual(p.servoBias1, 90)
        XCTAssertEqual(p.pidKp, 0.111, accuracy: 1e-5)
        XCTAssertEqual(p.pidKi, 0.222, accuracy: 1e-5)
        XCTAssertEqual(p.rollWaypoints.count, 2)
        XCTAssertEqual(p.rollWaypoints[0].mode, .nullRate)
        XCTAssertEqual(p.rollWaypoints[1].angleDeg, 45)
    }

    func testMigrationRunsOnlyOnce() {
        seedLegacyDefaults()
        _ = makeStore()                 // first init migrates
        // Tamper: add another legacy key + re-init. Should NOT re-migrate.
        defaults.set(99.0, forKey: "servoBias2")
        let second = makeStore()
        XCTAssertEqual(second.profiles.count, 1)
    }

    // MARK: - Stored key names

    /// RocketProfile.CodingKeys is written out by hand, and a stored property
    /// without a case there is never saved.
    func testEveryStoredProfilePropertyHasAStoredKey() {
        let storedAs = ["flightStabilizationEnabled": "guidanceEnabled",
                        "pnFlightStabilizationLaw": "pnGuidanceLaw"]
        let properties = Mirror(reflecting: RocketProfile.makeDefault(name: "x"))
            .children.compactMap(\.label)
        XCTAssertEqual(Set(properties.map { storedAs[$0] ?? $0 }),
                       Set(RocketProfile.CodingKeys.allCases.map(\.stringValue)))
        XCTAssertEqual(properties.count, RocketProfile.CodingKeys.allCases.count)
    }

    /// The two fields renamed from guidance to flight stabilization keep the
    /// keys they were first saved under: a profile from a build before the
    /// rename reads as it was saved, and one from this build reads there.
    func testTheFlightStabilizationFieldsKeepTheirStoredKeys() throws {
        var p = RocketProfile.makeDefault(name: "x")
        p.flightStabilizationEnabled = true
        p.pnFlightStabilizationLaw = 1
        let json = try XCTUnwrap(
            JSONSerialization.jsonObject(with: JSONEncoder().encode(p)) as? [String: Any])
        XCTAssertEqual(json["guidanceEnabled"] as? Bool, true)
        XCTAssertEqual(json["pnGuidanceLaw"] as? Int, 1)
        XCTAssertNil(json["flightStabilizationEnabled"])
        XCTAssertNil(json["pnFlightStabilizationLaw"])

        let saved = #"{"name":"Old","guidanceEnabled":true,"pnGuidanceLaw":1}"#.data(using: .utf8)!
        let back = try JSONDecoder().decode(RocketProfile.self, from: saved)
        XCTAssertTrue(back.flightStabilizationEnabled)
        XCTAssertEqual(back.pnFlightStabilizationLaw, 1)
    }

    /// A queue of offline edits stores the group under "GUIDANCE".
    func testTheFlightStabilizationGroupKeepsItsStoredName() {
        XCTAssertEqual(ConfigGroup.flightStabilization.rawValue, "GUIDANCE")
        XCTAssertEqual(ConfigGroup.parse(["GUIDANCE"]), [.flightStabilization])
    }

    func testNoMigrationOnFreshInstall() {
        // No legacy keys seeded.
        let store = makeStore()
        XCTAssertTrue(store.profiles.isEmpty)
        XCTAssertNil(store.activeId)
        XCTAssertTrue(defaults.bool(forKey: "rocketProfilesMigratedV1"))
    }
}
