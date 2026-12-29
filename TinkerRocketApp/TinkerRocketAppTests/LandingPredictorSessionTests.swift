//
//  LandingPredictorSessionTests.swift
//  TinkerRocketAppTests
//
//  #1939: the landing predictor runs for the whole connected session, map
//  open or not.
//
//  It was the map screen's own @StateObject: `MapView` attached it in
//  `onAppear` and `detach()`ed it in `onDisappear`, and `detach()` cleared the
//  prediction and the wind profile.  Going back to the dashboard mid-flight
//  lost the pin, and a map never opened on the pad never fetched winds.  The
//  predictor is `BLEFleet.landingPredictor` now, routed onto the map's link by
//  the fleet's own bindings; the map only reads it.  These tests drive the
//  routing the way the radio does — device state changes and telemetry frames.
//

import XCTest
import SwiftUI
import MapKit
import Combine
@testable import TinkerRocketApp

@MainActor
final class LandingPredictorSessionTests: XCTestCase {

    /// A link with a peripheral identity, which a test cannot build a
    /// CBPeripheral for (same shape as BLEFleetLinkDropTests').
    final class LinkedDevice: BLEDevice {
        private let linkID: UUID
        init(_ linkID: UUID, name: String) {
            self.linkID = linkID
            super.init(peripheral: nil, name: name)
        }
        override var peripheralID: UUID? { linkID }
    }

    /// Lets a test take the map off screen, as the back button does.
    final class Screen: ObservableObject {
        @Published var showMap = true
    }

    private var tempDir: URL!
    private var defaults: UserDefaults!
    private var window: UIWindow?
    private let suite = "LandingPredictorSessionTests"

    override func setUp() async throws {
        tempDir = FileManager.default.temporaryDirectory
            .appendingPathComponent("lp-session-\(UUID().uuidString)")
        defaults = UserDefaults(suiteName: suite)
        defaults.removePersistentDomain(forName: suite)
    }

    // Async, so the hosted screen and the fleet are released inside a task
    // (the iOS 26.2 isolated-deinit rule).
    override func tearDown() async throws {
        window?.isHidden = true
        window?.rootViewController = nil
        window = nil
        try? FileManager.default.removeItem(at: tempDir)
        defaults.removePersistentDomain(forName: suite)
    }

    // MARK: - Setup

    private struct Rig {
        let fleet: BLEFleet
        let store: RocketProfileStore
        let rocket: BLEDevice
        let fetches: Counter
    }

    final class Counter { var n = 0 }

    private func wind() -> WindProfile {
        WindProfile(
            layers: [WindLayer(altFt: 0, speedKts: 10, directionDeg: 250),
                     WindLayer(altFt: 2000, speedKts: 15, directionDeg: 250)],
            groundElevFt: 0, location: (39.0, -76.1))
    }

    /// A fleet whose predictor has the dashboard's hand-off (the store) and a
    /// stub fetch, and a connected rocket.  No map anywhere.
    private func makeRig(link: UUID = UUID()) -> Rig {
        let fleet = BLEFleet(knownDevices: KnownDeviceStore(defaults: defaults))
        let store = RocketProfileStore(directory: tempDir, defaults: defaults)
        let rocketProfile = store.addRocket(name: "Follow")
        store.moveBoard("U1", to: rocketProfile.id)
        XCTAssertNotNil(store.profile(boundToUnitID: "U1"))

        let fetches = Counter()
        let w = wind()
        fleet.settingsOf = { store.profile(boundToUnitID: $0) }
        fleet.landingPredictor.windFetcher = { _, _, _ in fetches.n += 1; return w }

        let rocket = LinkedDevice(link, name: "TR-R-Follow")
        join(rocket, to: fleet)
        return Rig(fleet: fleet, store: store, rocket: rocket, fetches: fetches)
    }

    /// What `BLEFleet.adopt` does, minus CoreBluetooth: the `isConnected`
    /// edge is what re-routes (see AnnouncerRoutingTests).
    private func join(_ device: BLEDevice, to fleet: BLEFleet) {
        device.fleet = fleet
        device.unitID = "U1"
        fleet.devices.append(device)
        device.isConnected = true
    }

    private func padFrame() -> Data {
        #"{"st":"READY","lat":39.0,"lon":-76.1,"nsat":8}"#.data(using: .utf8)!
    }

    /// Under drogue: 300 m up, falling at 20 m/s.
    private func descentFrame(lat: Double) -> Data {
        #"{"st":"INFLIGHT","lat":\#(lat),"lon":-76.1,"nsat":8,"palt":300.0,"arate":-20.0}"#
            .data(using: .utf8)!
    }

    /// The predictor hears telemetry one main-queue hop after the frame, and
    /// the wind fetch is a Task: wait for `condition`, up to `seconds`.
    private func waitUntil(_ seconds: TimeInterval = 3, _ condition: () -> Bool) async {
        let deadline = Date().addingTimeInterval(seconds)
        while !condition(), Date() < deadline {
            try? await Task.sleep(nanoseconds: 20_000_000)
        }
    }

    private func mapViews(_ v: UIView) -> [MKMapView] {
        ((v as? MKMapView).map { [$0] } ?? []) + v.subviews.flatMap(mapViews)
    }

    // MARK: - Tests

    /// The map was never opened: the pad frame still fetches the winds, and
    /// the predictor still predicts.
    func testPadWindsAreFetchedWithTheMapClosed() async {
        let rig = makeRig()
        XCTAssertTrue(rig.fleet.landingPredictor.device === rig.rocket,
                      "the fleet attached the predictor on connect")

        rig.rocket.parseTelemetryData(padFrame())
        await waitUntil { rig.fleet.landingPredictor.windProfile != nil }

        XCTAssertEqual(rig.fetches.n, 1, "the pad frame fetched the winds with no map open")
        XCTAssertNotNil(rig.fleet.landingPredictor.windProfile)
        XCTAssertNotNil(rig.fleet.landingPredictor.prediction, "and it predicts (the pin at the pad)")
    }

    /// #2157 `T06-S3`, C6: offline it predicts with the winds saved at home and
    /// goes on asking for new ones; with none at all the map says so.
    func testSavedWindsAreUsedAndNoneAtAllIsSaid() async throws {
        let rig = makeRig()
        let predictor = rig.fleet.landingPredictor
        predictor.windFetcher = { _, _, _ in throw URLError(.notConnectedToInternet) }
        rig.rocket.parseTelemetryData(padFrame())
        await waitUntil { predictor.windFetchError != nil && predictor.prediction != nil }
        XCTAssertEqual(try XCTUnwrap(predictor.prediction).hasWinds, false)

        let other = makeRig()
        let second = other.fleet.landingPredictor
        var evening = wind()
        evening.fetchedAt = Date(timeIntervalSinceNow: -30 * 3600)
        second.windFetcher = { _, _, _ in evening }
        other.rocket.parseTelemetryData(padFrame())
        await waitUntil { second.windProfile != nil }
        XCTAssertNotNil(second.windRetryNotBefore, "an old forecast does not hold off a new one for an hour")
        other.rocket.parseTelemetryData(descentFrame(lat: 39.0))
        await waitUntil { (second.prediction?.snapshotAltAglFt ?? 0) > 100 }
        XCTAssertEqual(try XCTUnwrap(second.prediction).hasWinds, true)
    }

    /// The base station repeats a silent rocket's last packet every second: the
    /// prediction ages with it, and is not made again from each repeat.
    func testARepeatedPacketIsNoNewSample() async throws {
        let rig = makeRig()
        let predictor = rig.fleet.landingPredictor
        rig.rocket.parseTelemetryData(padFrame())
        await waitUntil { predictor.windProfile != nil }
        func falling(_ more: String = "", lat: Double = 39.0) -> Data {
            #"{"st":"INFLIGHT","lat":\#(lat),"lon":-76.1,"nsat":8,"palt":300.0,"arate":-20.0\#(more)}"#.data(using: .utf8)!
        }
        rig.rocket.parseTelemetryData(falling())
        await waitUntil { (predictor.prediction?.snapshotAltAglFt ?? 0) > 100 }
        let made = try XCTUnwrap(predictor.prediction)
        for age in [4000, 5000, 6000] {
            rig.rocket.parseTelemetryData(falling(#","ds":1,"age":\#(age)"#))
            await settle(0.1)
        }
        XCTAssertEqual(predictor.prediction, made)
        rig.rocket.parseTelemetryData(falling(lat: 39.01))
        await waitUntil { predictor.prediction != made }
        XCTAssertGreaterThan(try XCTUnwrap(predictor.prediction).sampleAt, made.sampleAt)

        // Opened while the rocket was silent already.
        let late = makeRig()
        late.rocket.parseTelemetryData(falling(#","ds":1,"age":30000"#))
        await waitUntil { late.fleet.landingPredictor.prediction != nil }
        let old = try XCTUnwrap(late.fleet.landingPredictor.prediction)
        XCTAssertEqual(-old.sampleAt.timeIntervalSinceNow, 30, accuracy: 3, "as old as it says")
    }

    /// THE regression: open the map, get a prediction, go back to the
    /// dashboard.  The prediction and the winds stay, and the predictor keeps
    /// following the flight with the map closed.
    func testPredictionSurvivesLeavingTheMap() async throws {
        let rig = makeRig()
        let predictor = rig.fleet.landingPredictor
        rig.rocket.parseTelemetryData(padFrame())
        await waitUntil { predictor.windProfile != nil }
        let padWinds = try XCTUnwrap(predictor.windProfile)

        // The map, as the dashboard's toolbar link builds it.
        let screen = Screen()
        let root = NavigationView {
            ScreenSwitch(screen: screen, rocket: rig.rocket, fleet: rig.fleet)
        }
        .navigationViewStyle(.stack)
        let scene = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first
        let w = scene.map { UIWindow(windowScene: $0) } ?? UIWindow()
        w.frame = CGRect(x: 0, y: 0, width: 390, height: 844)
        w.rootViewController = UIHostingController(rootView: root)
        w.makeKeyAndVisible()
        window = w
        await settle(0.5)
        XCTAssertFalse(mapViews(w).isEmpty, "the map is on screen")

        rig.rocket.parseTelemetryData(descentFrame(lat: 39.000))
        await waitUntil { (predictor.prediction?.snapshotAltAglFt ?? 0) > 100 }   // the descent frame, not the pad pin
        let pinned = try XCTUnwrap(predictor.prediction)
        // FROM 250° drifts it east; still air would land it straight below.
        XCTAssertGreaterThan(pinned.landing.longitude - pinned.snapshot.longitude, 0.001,
                             "cast with the pad winds")

        // Back to the dashboard.
        screen.showMap = false
        await settle(0.5)
        XCTAssertTrue(mapViews(w).isEmpty, "the map is gone")

        XCTAssertEqual(predictor.prediction, pinned, "leaving the map keeps the prediction")
        XCTAssertEqual(predictor.windProfile?.layers.map(\.speedKts), padWinds.layers.map(\.speedKts),
                       "and the pad winds")
        XCTAssertTrue(predictor.device === rig.rocket, "and stays attached")

        // The flight goes on with the map closed.
        rig.rocket.parseTelemetryData(descentFrame(lat: 39.001))
        await waitUntil { predictor.prediction?.snapshot.latitude == 39.001 }
        XCTAssertEqual(try XCTUnwrap(predictor.prediction).snapshot.latitude, 39.001, accuracy: 1e-9,
                       "it re-predicts with the map closed")
        XCTAssertEqual(rig.fetches.n, 1)
    }

    /// A link drop and a reconnect (a NEW BLEDevice for the same peripheral)
    /// keep the pin and the winds; another device resets them (#1056's rule).
    func testReconnectKeepsTheStateAndAnotherDeviceResetsIt() async throws {
        let link = UUID()
        let rig = makeRig(link: link)
        let predictor = rig.fleet.landingPredictor
        rig.rocket.parseTelemetryData(padFrame())
        await waitUntil { predictor.windProfile != nil }
        rig.rocket.parseTelemetryData(descentFrame(lat: 39.0))
        await waitUntil { (predictor.prediction?.snapshotAltAglFt ?? 0) > 100 }   // the descent frame, not the pad pin
        let pinned = try XCTUnwrap(predictor.prediction)

        // The link drops: the fleet drops the object.
        rig.rocket.isConnected = false
        rig.fleet.devices.removeAll { $0 === rig.rocket }
        await settle(0.1)
        XCTAssertNil(predictor.device, "nothing to follow")
        XCTAssertEqual(predictor.prediction, pinned, "the pin survives the drop")
        XCTAssertNotNil(predictor.windProfile)

        // Reconnect: a new object for the same peripheral.
        let again = LinkedDevice(link, name: "TR-R-Follow")
        join(again, to: rig.fleet)
        await settle(0.1)
        XCTAssertTrue(predictor.device === again)
        XCTAssertEqual(predictor.prediction, pinned, "a reconnect keeps the pin")
        XCTAssertNotNil(predictor.windProfile, "and the winds")
        again.parseTelemetryData(descentFrame(lat: 39.002))
        await waitUntil { predictor.prediction?.snapshot.latitude == 39.002 }
        XCTAssertEqual(try XCTUnwrap(predictor.prediction).snapshot.latitude, 39.002, accuracy: 1e-9)

        // Another rocket entirely.
        again.isConnected = false
        rig.fleet.devices.removeAll { $0 === again }
        join(LinkedDevice(UUID(), name: "TR-R-Other"), to: rig.fleet)
        await settle(0.1)
        XCTAssertNil(predictor.prediction, "another device starts clean")
        XCTAssertNil(predictor.windProfile)
    }

    /// Re-routing is constant (every roster change, every isConnected edge),
    /// so attaching the link already followed must not re-subscribe: that
    /// would replay the last frame through the casts each time.
    func testRerouteToTheSameLinkIsANoOp() async {
        let rig = makeRig()
        let predictor = rig.fleet.landingPredictor
        rig.rocket.parseTelemetryData(descentFrame(lat: 39.0))
        await waitUntil { predictor.prediction != nil }
        let first = predictor.prediction

        rig.fleet.routeDeviceBindings()
        rig.fleet.routeDeviceBindings()
        await settle(0.1)
        XCTAssertEqual(predictor.prediction, first, "no replayed frame re-predicted")
    }

    // MARK: - Whose recovery settings

    /// Atlas is the active rocket: its board is the one that was synced last.
    /// The base station follows Comet, and after it Atlas.
    func testOverTheBaseStation_thePredictionTakesTheFollowedRocketsSettings() async throws {
        let store = RocketProfileStore(directory: tempDir, defaults: defaults)
        let atlas = store.addRocket(name: "Atlas").id, comet = store.addRocket(name: "Comet").id
        // From 300 m at 20 m/s: 51 s under Atlas's two chutes, 15 s under Comet's one.
        store.updateRocket(atlas) { $0.mainRateFps = 15; $0.mainDeployAltAglFt = 700 }
        store.updateRocket(comet) { $0.hasDrogue = false; $0.mainRateFps = 30 }
        store.moveBoard("BOARD1", to: atlas)
        store.moveBoard("BOARD2", to: comet)
        store.setActive(atlas)

        let fleet = BLEFleet(knownDevices: KnownDeviceStore(defaults: defaults))
        defer { fleet.disconnectAll() }
        for (unit, rid) in [("BOARD1", UInt8(1)), ("BOARD2", 2)] {
            fleet.knownDevices.deviceDidReportIdentity(unitID: unit, name: "Board \(rid)", deviceType: .rocket,
                                                       networkID: 5, rocketID: rid, pusher: nil)
        }
        let predictor = fleet.landingPredictor
        fleet.settingsOf = { store.profile(boundToUnitID: $0) }
        predictor.windFetcher = { _, _, _ in throw URLError(.notConnectedToInternet) }
        let link = UUID()
        let station = LinkedDevice(link, name: "TR-B-Test")
        fleet.linkDidConnect(station, link: link, name: "TR-B-Test")
        fleet.routeDeviceBindings()
        station.receive(report: "config_identity", ["uid": "BASE1", "un": "Field Base", "dt": "B", "nid": 5])

        /// Falling at 20 m/s from 300 m: how long until it is down.
        func fall(_ rid: Int, lat: Double) async -> Double? {
            fleet.setFocus(baseStation: station, rocketID: UInt8(rid))
            station.receive(#"{"rid":\#(rid),"run":"Board \#(rid)","st":"INFLIGHT","fs":5,"lat":\#(lat),"lon":-76.1,"nsat":8,"palt":300.0,"arate":-20.0}"#)
            await waitUntil { predictor.prediction?.snapshot.latitude == lat }
            return predictor.prediction.flatMap { $0.snapshot.latitude == lat ? $0.descentTrack.last?.timeS : nil }
        }
        let followed = await fall(2, lat: 39.0)
        XCTAssertEqual(try XCTUnwrap(followed), 15, accuracy: 1, "Comet has one chute, and it is out")
        let active = await fall(1, lat: 39.1)
        XCTAssertEqual(try XCTUnwrap(active), 51, accuracy: 1, "slower under Atlas's main, from 700 ft")
        XCTAssertEqual(store.activeId, atlas)

        // A board that this phone does not know: not Atlas's landing, and none
        // made with Atlas's settings.  A rough one, at the rate it falls now.
        fleet.setFocus(baseStation: station, rocketID: 3)
        station.receive(#"{"rid":3,"run":"Board 3","st":"READY","fs":0,"lat":39.2,"lon":-76.1,"nsat":8,"palt":0.0}"#)
        await waitUntil { predictor.prediction == nil }
        XCTAssertNil(predictor.prediction, "none on the pad")
        let unknown = await fall(3, lat: 39.2)
        XCTAssertEqual(try XCTUnwrap(unknown), 15, accuracy: 1, "300 m at 20 m/s")
        XCTAssertEqual(predictor.prediction?.isRough, true)
        XCTAssertEqual(predictor.prediction?.uncertaintyMeters, 0, "it claims no radius")
    }

    /// The board on the link is in no rocket yet, or has not said which board
    /// it is: rough, and only once it falls.  Then the rocket is known, and the
    /// next frame says what it says for any rocket, a repeat of the last too.
    func testWithNoRocket_thePredictionIsRoughUntilTheRocketIsKnown() async throws {
        let rig = makeRig()
        let predictor = rig.fleet.landingPredictor
        rig.rocket.unitID = ""
        func frame(_ lat: Double, _ rest: String) {
            rig.rocket.parseTelemetryData(Data(
                #"{"st":"INFLIGHT","lat":\#(lat),"lon":-76.1,"nsat":8,"palt":300.0,\#(rest)}"#.utf8))
        }
        frame(39.0, #""fs":513,"arate":60.0,"ve":5.0,"vn":0.0,"vu":60.0"#)
        frame(39.1, #""fs":517,"arate":0.0"#)
        frame(39.2, #""fs":517,"arate":-20.0"#)
        await waitUntil { predictor.prediction != nil }
        let rough = try XCTUnwrap(predictor.prediction)
        XCTAssertEqual(rough.snapshot.latitude, 39.2, "none going up, and none before it falls")
        XCTAssertTrue(rough.isRough)

        rig.rocket.unitID = "U1"
        frame(39.2, #""fs":517,"arate":-20.0,"ds":1,"age":0"#)
        await waitUntil { predictor.prediction?.isRough == false }
        XCTAssertGreaterThan(try XCTUnwrap(predictor.prediction).uncertaintyMeters, 0)
    }

    /// The board on the link is in Follow; the active rocket is another, whose
    /// main is slow from 700 ft.
    func testOnADirectLink_theSettingsAreThoseOfTheRocketTheBoardIsIn() async throws {
        let rig = makeRig()
        rig.store.updateRocket(try XCTUnwrap(rig.store.rockets.first).id) { $0.hasDrogue = false; $0.mainRateFps = 30 }
        let active = rig.store.addRocket(name: "Atlas").id
        rig.store.updateRocket(active) { $0.mainRateFps = 15; $0.mainDeployAltAglFt = 700 }
        rig.store.setActive(active)
        rig.rocket.parseTelemetryData(descentFrame(lat: 39.0))
        await waitUntil { rig.fleet.landingPredictor.prediction != nil }
        let track = try XCTUnwrap(rig.fleet.landingPredictor.prediction).descentTrack
        XCTAssertEqual(try XCTUnwrap(track.last).timeS, 15, accuracy: 1)
    }
}

/// The dashboard ↔ map switch: the map built exactly as the toolbar link
/// builds it, removed when `showMap` goes false.
private struct ScreenSwitch: View {
    @ObservedObject var screen: LandingPredictorSessionTests.Screen
    let rocket: BLEDevice
    let fleet: BLEFleet
    @StateObject private var locationManager = LocationManager()

    var body: some View {
        if screen.showMap {
            MapView(device: rocket, locationManager: locationManager,
                    landingPredictor: fleet.landingPredictor, fleet: fleet,
                    landingLog: fleet.landingLog)
        } else {
            Text("Dashboard")
        }
    }
}
