//
//  LandingLogTests.swift
//  TinkerRocketAppTests
//
//  Saved landings: each flight's last position and prediction go to disk as
//  the flight goes, so an app that is closed or killed before the flyer
//  reaches the rocket can still show where it came down.  The tests drive the
//  log the way the fleet does (one call per rocket frame), read the file back
//  through a NEW log (what a relaunched app does), and draw the result with
//  no board connected.
//

import XCTest
import MapKit
import SwiftUI
@testable import TinkerRocketApp

@MainActor
final class LandingLogTests: XCTestCase {

    private var tempDir: URL!
    private var fileURL: URL { tempDir.appendingPathComponent("SavedLandings.json") }
    private var now = Date(timeIntervalSince1970: 1_800_000_000)
    private var window: UIWindow?

    override func setUp() async throws {
        tempDir = FileManager.default.temporaryDirectory
            .appendingPathComponent("landing-log-\(UUID().uuidString)")
        try FileManager.default.createDirectory(at: tempDir, withIntermediateDirectories: true)
    }

    override func tearDown() async throws {
        window?.isHidden = true
        window?.rootViewController = nil
        window = nil
        try? FileManager.default.removeItem(at: tempDir)
    }

    // MARK: - Frames

    private let key = RocketKey(networkID: 5, rocketID: 7)

    private func makeLog() -> LandingLog {
        LandingLog(fileURL: fileURL, clock: { [unowned self] in self.now })
    }

    private func frame(_ json: String) -> TelemetryData {
        try! JSONDecoder().decode(TelemetryData.self, from: json.data(using: .utf8)!)
    }

    private func pad(lat: Double = 39.0) -> TelemetryData {
        frame(#"{"st":"READY","lat":\#(lat),"lon":-76.1,"nsat":8}"#)
    }
    /// Launched, motor burning (fs: launch).
    private func boost(alt: Double) -> TelemetryData {
        frame(#"{"st":"INFLIGHT","fs":1,"lat":39.0,"lon":-76.1,"nsat":8,"palt":\#(alt),"arate":120.0}"#)
    }
    /// Under the parachutes (fs: launch | burnout | past apogee).
    private func descent(lat: Double, alt: Double) -> TelemetryData {
        frame(#"{"st":"INFLIGHT","fs":1537,"lat":\#(lat),"lon":-76.1,"nsat":8,"palt":\#(alt),"arate":-20.0}"#)
    }
    /// On the ground (fs: + landed).
    private func landed(lat: Double) -> TelemetryData {
        frame(#"{"st":"LANDED","fs":1545,"lat":\#(lat),"lon":-76.1,"nsat":8,"palt":1.0}"#)
    }

    private func prediction(lat: Double, radius: Double, fromFt: Double) -> LandingPrediction {
        LandingPrediction(
            landing: CLLocationCoordinate2D(latitude: lat, longitude: -76.09),
            descentTrack: [], snapshot: CLLocationCoordinate2D(latitude: 39.0, longitude: -76.1),
            snapshotAltAglFt: fromFt, snapshotSource: .gnss,
            computedAt: now, sampleAt: now, uncertaintyMeters: radius)
    }

    /// Fly one flight: pad, launch, descent to `lastLat`, then silence.
    private func fly(_ log: LandingLog, key: RocketKey? = nil, lastLat: Double = 39.004) {
        let k = key ?? self.key
        log.noteFrame(pad(), key: k)
        now += 1
        log.noteFrame(boost(alt: 50), key: k)
        now += 20
        log.noteFrame(descent(lat: 39.002, alt: 500), key: k)
        now += 20
        log.noteFrame(descent(lat: lastLat, alt: 120), key: k)
    }

    // MARK: - Tests

    /// T08-S11: the highest altitude and speed heard stay with the landing. The
    /// rocket sends nothing for them once it is off, and starts from zero when
    /// it gets ready for the next flight.
    func testTheHighestAltitudeAndSpeedHeardAreKept() throws {
        let log = makeLog()
        func peaks(_ st: String, _ fs: Int, _ rest: String) { log.noteFrame(frame(#"{"st":"\#(st)","fs":\#(fs)\#(rest)}"#), key: key) }
        log.noteFrame(pad(), key: key)
        peaks("INFLIGHT", 1, "")
        XCTAssertNil(log.landings.first?.maxAltitudeM, "not heard is not 0")
        for (alt, speed) in [(200.0, 90.0), (1126, 451.1), (900, 300)] {
            peaks("INFLIGHT", 1, ",\"malt\":\(alt),\"mspd\":\(speed)")
        }
        peaks("LANDED", 1545, ",\"malt\":0,\"mspd\":0")
        peaks("LANDED", 1545, "")
        log.flush()
        let saved = try XCTUnwrap(makeLog().landings.first)
        XCTAssertEqual(saved.maxAltitudeM ?? 0, 1126, accuracy: 0.01)
        XCTAssertEqual(saved.maxSpeedMps ?? 0, 451.1, accuracy: 0.01)
        XCTAssertEqual(SavedLandingMapContent.peakLine(saved, system: .imperial),
                       "Apogee 3694 ft · Max Speed 1480 ft/s (Mach 1.3), heard live")
    }

    /// #2210: the flight ID a base station relays stays with the landing. It
    /// comes on one frame in a few, and a frame without it changes nothing.
    func testTheFlightIDHeardIsKept() throws {
        let log = makeLog()
        // A second apart: a record is written once a frame has changed it.
        func heard(_ st: String, _ fs: Int, _ rest: String) {
            now += 1
            log.noteFrame(frame(#"{"st":"\#(st)","fs":\#(fs)\#(rest)}"#), key: key)
        }
        heard("READY", 0, ",\"fid\":528")
        heard("INFLIGHT", 1, "")
        heard("INFLIGHT", 1, "")
        log.flush()
        XCTAssertEqual(log.landings.count, 1)
        XCTAssertNil(try XCTUnwrap(log.landings.first).flightID, "the one heard on the pad was another record's")
        heard("INFLIGHT", 1, ",\"fid\":529")
        heard("INFLIGHT", 1, ",\"fid\":0")
        heard("INFLIGHT", 1, ",\"fid\":70000")
        heard("INFLIGHT", 1, ",\"fid\":1e30")
        heard("INFLIGHT", 1, "")
        log.flush()
        XCTAssertEqual(log.landings.first?.flightID, 529, "0, and a number that is no flight ID, are none")
        heard("LANDED", 1545, "")
        log.flush()
        XCTAssertEqual(try XCTUnwrap(makeLog().landings.first).flightID, 529)
    }

    /// An entry an older app saved has neither, and still loads.
    func testAnEntryFromAnOlderAppStillLoads() throws {
        let log = makeLog()
        fly(log)
        log.flush()
        var text = try String(contentsOf: fileURL, encoding: .utf8)
        XCTAssertFalse(text.contains("maxAltitudeM"))
        text = text.replacingOccurrences(of: "\"rocketName\"", with: "\"unknownKey\":1,\"rocketName\"")
        try text.write(to: fileURL, atomically: true, encoding: .utf8)
        let saved = try XCTUnwrap(makeLog().landings.first)
        XCTAssertNil(saved.maxAltitudeM)
        XCTAssertNil(saved.flightID)
        XCTAssertNil(SavedLandingMapContent.peakLine(saved, system: .imperial))
    }

    /// THE feature: the link drops under the parachutes, the app is killed,
    /// and a relaunched app still has the last position and the prediction.
    func testAFlightSurvivesTheAppBeingKilled() throws {
        let log = makeLog()
        fly(log)
        log.notePrediction(prediction(lat: 39.006, radius: 40, fromFt: 394),
                           from: descent(lat: 39.004, alt: 120), key: key)
        log.flush()   // what the one-second timer does after the last frame

        let relaunched = makeLog()
        let saved = try XCTUnwrap(relaunched.landings.first)
        XCTAssertEqual(relaunched.landings.count, 1)
        XCTAssertEqual(saved.rocketID, 7)
        XCTAssertEqual(saved.networkID, 5)
        let last = try XCTUnwrap(saved.lastPosition)
        XCTAssertEqual(last.latitude, 39.004, accuracy: 1e-9, "the last position heard")
        XCTAssertEqual(try XCTUnwrap(last.altitudeM), 120, accuracy: 1e-6, "with its altitude")
        XCTAssertEqual(last.heardAt, now, "and when it was heard")
        XCTAssertNil(saved.landedAt, "the link dropped before LANDED")
        let p = try XCTUnwrap(saved.prediction)
        XCTAssertEqual(p.latitude, 39.006, accuracy: 1e-9)
        XCTAssertEqual(p.radiusM, 40, accuracy: 1e-9, "the circle")
        XCTAssertEqual(SavedLandingMapContent.walkTarget(saved)?.latitude ?? 0, 39.006, accuracy: 1e-9,
                       "in the air when last heard: walk to the prediction")
    }

    /// Writes are at most once a second, but the frame before the link drops
    /// still reaches the disk with no frame after it.
    func testTheLastFrameIsWrittenWithNoFrameAfterIt() async throws {
        let log = makeLog()
        log.noteFrame(boost(alt: 50), key: key)   // opens the record: written at once
        for i in 1...5 {
            now += 0.05
            log.noteFrame(descent(lat: 39.0 + Double(i) * 0.001, alt: 300), key: key)
        }
        XCTAssertEqual(makeLog().landings.first?.lastPosition?.latitude, 39.0,
                       "inside the write interval the file still has the opening frame")
        try? await Task.sleep(nanoseconds: 1_400_000_000)
        let saved = try XCTUnwrap(makeLog().landings.first?.lastPosition)
        XCTAssertEqual(saved.latitude, 39.005, accuracy: 1e-9, "the timer wrote the last frame")
    }

    /// LANDED: the position settles for a minute, then freezes, so carrying
    /// the rocket back does not move its saved landing.
    func testLandedPositionFreezesAfterItSettles() throws {
        let log = makeLog()
        fly(log)
        now += 5
        log.noteFrame(landed(lat: 39.0050), key: key)
        now += 30
        log.noteFrame(landed(lat: 39.0051), key: key)   // still settling
        now += 60
        log.noteFrame(landed(lat: 39.0100), key: key)   // in the flyer's hand
        log.flush()

        let saved = try XCTUnwrap(makeLog().landings.first)
        XCTAssertNotNil(saved.landedAt)
        XCTAssertEqual(try XCTUnwrap(saved.lastPosition).latitude, 39.0051, accuracy: 1e-9)
        XCTAssertEqual(SavedLandingMapContent.walkTarget(saved)?.latitude ?? 0, 39.0051, accuracy: 1e-9,
                       "landed: walk to where it was heard")
    }

    /// A pad frame ends a flight; the next launch is a new record.  Only the
    /// last three are kept, newest first.
    func testEachFlightIsItsOwnRecordAndOnlyThreeAreKept() throws {
        let log = makeLog()
        for lat in [39.010, 39.011, 39.012, 39.013] {
            fly(log, lastLat: lat)
            now += 600
        }
        log.flush()

        let saved = makeLog().landings
        XCTAssertEqual(saved.count, 3)
        XCTAssertEqual(saved.map { $0.lastPosition?.latitude ?? 0 }, [39.013, 39.012, 39.011],
                       "newest first; the first flight dropped off")
    }

    /// A launched frame for a rocket whose saved flight already landed is a
    /// new flight even when the app never heard it on the pad.
    func testFlyingAgainAfterALandingIsANewFlight() {
        let log = makeLog()
        fly(log)
        log.noteFrame(landed(lat: 39.005), key: key)
        now += 600
        log.noteFrame(boost(alt: 80), key: key)
        log.flush()
        XCTAssertEqual(log.landings.count, 2)
    }

    /// After a restart, the same flight continues its record instead of
    /// opening a second one.
    func testARestartMidFlightContinuesTheSameRecord() throws {
        let first = makeLog()
        fly(first)
        first.flush()

        now += 120
        let relaunched = makeLog()
        relaunched.noteFrame(landed(lat: 39.0049), key: key)
        relaunched.flush()

        XCTAssertEqual(relaunched.landings.count, 1, "one flight, one record")
        let saved = try XCTUnwrap(relaunched.landings.first)
        XCTAssertNotNil(saved.landedAt)
        XCTAssertEqual(try XCTUnwrap(saved.lastPosition).latitude, 39.0049, accuracy: 1e-9)
    }

    /// The pad pin and boost-time casts are not a landing prediction.
    func testPredictionsBeforeBurnoutAreNotSaved() {
        let log = makeLog()
        log.noteFrame(pad(), key: key)
        log.notePrediction(prediction(lat: 39.0, radius: 3, fromFt: 0), from: pad(), key: key)
        log.noteFrame(boost(alt: 50), key: key)
        // The predictor is a main-queue hop behind: the pad pin can arrive
        // after the launch frame opened the flight.  Its own frame says pad.
        log.notePrediction(prediction(lat: 39.0, radius: 3, fromFt: 0), from: pad(), key: key)
        log.notePrediction(prediction(lat: 39.0, radius: 3, fromFt: 0), from: boost(alt: 50), key: key)
        log.flush()
        XCTAssertNil(log.landings.first?.prediction)

        log.noteFrame(descent(lat: 39.002, alt: 500), key: key)
        log.notePrediction(prediction(lat: 39.006, radius: 60, fromFt: 1640),
                           from: descent(lat: 39.002, alt: 500), key: key)
        log.flush()
        XCTAssertEqual(log.landings.first?.prediction?.radiusM, 60)
    }

    /// Frames heard before the identity readback come under network 0; they
    /// belong to the same flight, which takes the real network once known.
    func testNetworkZeroFramesJoinTheSameFlight() {
        let log = makeLog()
        log.noteFrame(boost(alt: 50), key: RocketKey(networkID: 0, rocketID: 7))
        now += 1
        log.noteFrame(descent(lat: 39.001, alt: 400), key: key)
        log.flush()
        XCTAssertEqual(log.landings.count, 1)
        XCTAssertEqual(log.landings.first?.networkID, 5)
    }

    func testSimulatedFlightsAreNotSaved() {
        let log = makeLog()
        // fs: launch | sim active
        log.noteFrame(frame(#"{"st":"INFLIGHT","fs":257,"lat":39.0,"lon":-76.1,"nsat":8,"palt":80}"#), key: key)
        log.flush()
        XCTAssertTrue(log.landings.isEmpty)
    }

    /// The fleet feeds it: a direct rocket's frames and the predictor's
    /// descent prediction land in the fleet's log with the rocket's name.
    func testTheFleetSavesAFlightAndItsPrediction() async throws {
        let defaults = UserDefaults(suiteName: "LandingLogTests")!
        defaults.removePersistentDomain(forName: "LandingLogTests")
        defer { defaults.removePersistentDomain(forName: "LandingLogTests") }
        let log = LandingLog(fileURL: fileURL)
        let fleet = BLEFleet(knownDevices: KnownDeviceStore(defaults: defaults), landingLog: log)
        let store = RocketProfileStore(directory: tempDir.appendingPathComponent("profiles"), defaults: defaults)
        let rocketProfile = store.addRocket(name: "Fleet")
        store.moveBoard("U1", to: rocketProfile.id)
        fleet.settingsOf = { store.profile(boundToUnitID: $0) }
        fleet.landingPredictor.windFetcher = { _, _, _ in throw URLError(.notConnectedToInternet) }

        let rocket = LandingPredictorSessionTests.LinkedDevice(UUID(), name: "TR-R-Saved")
        rocket.rocketID = 7
        rocket.unitID = "U1"
        rocket.fleet = fleet
        fleet.devices.append(rocket)
        rocket.isConnected = true

        rocket.parseTelemetryData(#"{"st":"READY","lat":39.0,"lon":-76.1,"nsat":8}"#.data(using: .utf8)!)
        rocket.parseTelemetryData(
            #"{"st":"INFLIGHT","fs":1537,"lat":39.002,"lon":-76.1,"nsat":8,"palt":300.0,"arate":-20.0}"#
                .data(using: .utf8)!)
        let deadline = Date().addingTimeInterval(3)
        while log.landings.first?.prediction == nil, Date() < deadline {
            try? await Task.sleep(nanoseconds: 50_000_000)
        }

        let saved = try XCTUnwrap(log.landings.first)
        XCTAssertEqual(saved.rocketID, 7)
        XCTAssertFalse(saved.rocketName.isEmpty)
        XCTAssertEqual(try XCTUnwrap(saved.lastPosition).latitude, 39.002, accuracy: 1e-9)
        let p = try XCTUnwrap(saved.prediction, "the predictor's descent cast")
        XCTAssertGreaterThan(p.fromAltitudeM, 250)
    }

    /// A record outlives what this phone has on the Board ID: until the board
    /// has sent its name, it is "Rocket 7" and not the name in My Devices.
    func testALandingIsNamedOnlyByWhatTheBoardSends() throws {
        let defaults = UserDefaults(suiteName: "LandingLogTests")!
        defaults.removePersistentDomain(forName: "LandingLogTests")
        defer { defaults.removePersistentDomain(forName: "LandingLogTests") }
        let known = KnownDeviceStore(defaults: defaults)
        known.deviceDidReportIdentity(unitID: "aaa", name: "Board A", deviceType: .rocket,
                                      networkID: 5, rocketID: 7, pusher: nil)
        let log = makeLog()
        let fleet = BLEFleet(knownDevices: known, landingLog: log)
        let station = BLEDevice(peripheral: nil, name: "TR-B-Base")
        station.networkID = 5
        station.isConnected = true
        station.fleet = fleet
        fleet.devices.append(station)
        func hears(_ fields: String) {
            station.parseTelemetryData(Data(#"{"rid":7,"lat":39.0,"lon":-76.1,"nsat":8,\#(fields)}"#.utf8))
        }
        hears(#""st":"READY""#)
        hears(#""st":"INFLIGHT","fs":1,"palt":50.0,"arate":120.0"#)
        log.flush()
        XCTAssertEqual(fleet.rockets.map(\.name), ["Board A"])
        XCTAssertEqual(log.landings.map(\.rocketName), ["Rocket 7"])
        now += 2
        hears(#""st":"INFLIGHT","fs":1,"palt":150.0,"arate":120.0,"run":"Booster""#)
        log.flush()
        XCTAssertEqual(log.landings.map(\.rocketName), ["Booster"])
    }

    /// The pins: the last position heard and the prediction, in feet.
    func testPinsAndRowsReadInFeet() throws {
        let log = makeLog()
        fly(log)
        log.notePrediction(prediction(lat: 39.006, radius: 30.48, fromFt: 394),
                           from: descent(lat: 39.004, alt: 120), key: key)
        log.flush()
        let pins = SavedLandingMapContent.pins(for: log.landings, system: .imperial)
        XCTAssertEqual(pins.count, 2)
        let heard = try XCTUnwrap(pins.first { !$0.predicted })
        let predicted = try XCTUnwrap(pins.first { $0.predicted })
        XCTAssertTrue(heard.subtitle?.contains("394 ft up") ?? false, heard.subtitle ?? "")
        XCTAssertEqual(predicted.subtitle, "±100 ft, predicted from 394 ft up")
        XCTAssertEqual(SavedLandingMapContent.circles(for: log.landings).count, 1)

        // A rough one claims no radius, and says so.
        log.notePrediction(prediction(lat: 39.006, radius: 0, fromFt: 394),
                           from: descent(lat: 39.004, alt: 120), key: key)
        log.flush()
        let rough = SavedLandingMapContent.pins(for: log.landings, system: .imperial).first { $0.predicted }
        XCTAssertEqual(rough?.subtitle, "Rough, predicted from 394 ft up")
        XCTAssertTrue(SavedLandingMapContent.circles(for: log.landings).isEmpty)

        let row = SavedLandingMapContent.heardLine(log.landings[0], now: now + 720,
                                                   from: nil, system: .imperial)
        XCTAssertEqual(row, "Last heard 12 min ago, 394 ft up")
    }

    /// Redrawn every second like the Rocket Map: the saved pins are updated
    /// in place, never removed and re-added (that would close a callout).
    func testSavedPinsAreNotTornDownOnEachTick() {
        let log = makeLog()
        fly(log)
        log.notePrediction(prediction(lat: 39.006, radius: 40, fromFt: 394),
                           from: descent(lat: 39.004, alt: 120), key: key)
        log.flush()
        let map = SavedLandingSurfaceSpy()
        let coordinator = RocketMapView.Coordinator(
            RocketMapView(tileSource: .constant(.appleStandard),
                          region: .constant(MKCoordinateRegion()), followRocket: .constant(false)))
        let pins = SavedLandingMapContent.pins(for: log.landings, system: .imperial)
        for _ in 0..<5 { coordinator.syncSavedLandings(on: map, pins) }
        XCTAssertEqual(map.added.count, 2)
        XCTAssertTrue(map.removed.isEmpty)

        coordinator.syncSavedLandings(on: map, [])
        XCTAssertEqual(map.removed.count, 2, "hiding them takes them off")
    }

    /// With no board connected: the Saved Landings screen draws the saved
    /// pins from the file alone.
    func testTheSavedLandingsScreenWorksWithNoBoard() async throws {
        let log = makeLog()
        fly(log)
        log.notePrediction(prediction(lat: 39.006, radius: 40, fromFt: 394),
                           from: descent(lat: 39.004, alt: 120), key: key)
        log.flush()
        let relaunched = makeLog()   // a fresh app: no fleet, no link

        let root = NavigationView {
            SavedLandingsMapView(landingLog: relaunched, locationManager: LocationManager())
        }
        .navigationViewStyle(.stack)
        let scene = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first
        let w = scene.map { UIWindow(windowScene: $0) } ?? UIWindow()
        w.frame = CGRect(x: 0, y: 0, width: 390, height: 844)
        w.rootViewController = UIHostingController(rootView: root)
        w.makeKeyAndVisible()
        window = w
        await settle(0.7)

        let map = try XCTUnwrap(mapViews(w).first, "the map is on screen")
        let titles = map.annotations.filter { !($0 is MKUserLocation) }.compactMap { $0.title ?? nil }
        XCTAssertEqual(Set(titles), ["Rocket 7", "Rocket 7 Predicted Landing"])
        XCTAssertEqual(map.overlays.filter { ($0 as? MKCircle)?.title == "saved-landing" }.count, 1)
        XCTAssertEqual(map.region.center.latitude, 39.006, accuracy: 0.001,
                       "it opens on the newest landing's walk target")
    }

    private func mapViews(_ v: UIView) -> [MKMapView] {
        ((v as? MKMapView).map { [$0] } ?? []) + v.subviews.flatMap(mapViews)
    }
}

private final class SavedLandingSurfaceSpy: RocketMapSurface {
    private(set) var added: [MKAnnotation] = []
    private(set) var removed: [MKAnnotation] = []
    private var overlays: [MKOverlay] = []
    var drawnOverlays: [MKOverlay] { overlays }
    func addAnnotation(_ annotation: MKAnnotation) { added.append(annotation) }
    func removeAnnotation(_ annotation: MKAnnotation) { removed.append(annotation) }
    func addOverlay(_ overlay: MKOverlay, level: MKOverlayLevel) { overlays.append(overlay) }
    func removeOverlays(_ overlays: [MKOverlay]) {
        self.overlays.removeAll { o in overlays.contains { $0 === o } }
    }
}
