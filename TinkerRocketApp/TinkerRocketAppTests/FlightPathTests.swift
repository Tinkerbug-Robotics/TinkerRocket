import MapKit
import SwiftUI
import XCTest
@testable import TinkerRocketApp

/// A saved flight's path screen (#2157, T08-S14): the offline maps under the
/// path, and where the rocket came down.
@MainActor
final class FlightPathTests: XCTestCase {
    private var window: UIWindow?
    private var automationWas: Int32?

    override func setUp() async throws {
        automationWas = try XCTUnwrap(AccessibilityAutomation.get(), "no accessibility automation setting")
        AccessibilityAutomation.set(1)
    }

    override func tearDown() async throws {
        if let was = automationWas { AccessibilityAutomation.set(was) }
        window?.isHidden = true
        window = nil
    }

    private func show(_ view: some View) throws -> UIViewController {
        let scene = try XCTUnwrap(UIApplication.shared.connectedScenes.first as? UIWindowScene)
        let window = self.window ?? UIWindow(windowScene: scene)
        let host = UIHostingController(rootView: AnyView(view))
        window.rootViewController = host
        window.makeKeyAndVisible()
        self.window = window
        return host
    }

    private func path(_ source: TileSource, points: Int = 3) -> FlightMapView {
        let track = (0..<points).map { TrackPoint(lat: 40.1 + Double($0) * 1e-4, lon: -74.1, altAglFt: 10, timeS: Double($0)) }
        return FlightMapView(trackPoints: track, launchPoint: track.first, apogeePoint: nil, landingPoint: track.last,
                             maxAltitudeM: 3, unitSystem: .metric, tileSource: source)
    }

    private func overlays(_ host: UIViewController, in level: MKOverlayLevel? = nil) throws -> [MKOverlay] {
        func find(_ v: UIView) -> MKMapView? { (v as? MKMapView) ?? v.subviews.lazy.compactMap(find).first }
        let map = try XCTUnwrap(find(host.view))
        return level.map { map.overlays(in: $0) } ?? map.overlays
    }

    /// The path is drawn again when it changes; the map under it has to stay.
    func testThePathMapDrawsTheSavedMapUnderThePath() async throws {
        let host = try XCTUnwrap(try show(path(.usgsTopo)) as? UIHostingController<AnyView>)
        await settle()
        XCTAssertEqual(try overlays(host).filter { $0 is CachingTileOverlay }.count, 1)
        // One level: the tiles hide whatever is on the level under theirs.
        XCTAssertEqual(try overlays(host, in: .aboveLabels).map { $0 is MKTileOverlay }, [true, false])

        host.rootView = AnyView(path(.usgsTopo, points: 5))
        await settle()
        XCTAssertEqual(try overlays(host).filter { $0 is CachingTileOverlay }.count, 1)
        XCTAssertEqual(try overlays(host).compactMap { $0 as? MKPolyline }.map(\.pointCount), [5])

        host.rootView = AnyView(path(.appleHybrid, points: 5))
        await settle()
        XCTAssertEqual(try overlays(host).filter { $0 is MKTileOverlay }.count, 0)
    }

    func testItSaysWhereTheRocketIs() async throws {
        let csv = FileManager.default.temporaryDirectory.appendingPathComponent("path-\(UUID().uuidString).csv")
        defer { try? FileManager.default.removeItem(at: csv) }
        try """
            Time (ms),Pressure Altitude (m),Latitude (deg),Longitude (deg)
            0,0,40.1,-74.1
            1000,50,40.1001,-74.1
            """.write(to: csv, atomically: true, encoding: .utf8)
        var flight = CachedFlight(name: csv.lastPathComponent, type: .rocket, csvURL: csv, binaryURL: nil,
                                  summaryURL: nil, size: 1, modificationDate: nil)
        flight.figures.landing = FlightLanding(lat: 40.164854, lon: -74.081162, landed: false)
        let host = try show(NavigationStack { FlightTrajectoryView(flight: flight) })
        for _ in 0..<100 where !host.labels.contains("Last Logged Position") { await settle(0.1) }
        XCTAssertTrue(host.labels.contains("Last Logged Position"), "\(host.labels)")
        XCTAssertTrue(host.labels.contains { $0.contains("40.164854") }, "\(host.labels)")
    }

    /// The layer picked on another map is this one's too (T06-S5).
    func testThePathOpensOnTheLayerPickedLast() async throws {
        let was = UserDefaults.standard.string(forKey: MapLayer.key)
        defer { UserDefaults.standard.set(was, forKey: MapLayer.key) }
        UserDefaults.standard.set(TileSource.usgsTopo.rawValue, forKey: MapLayer.key)
        let csv = FileManager.default.temporaryDirectory.appendingPathComponent("path-\(UUID().uuidString).csv")
        defer { try? FileManager.default.removeItem(at: csv) }
        try """
            Time (ms),Pressure Altitude (m),Latitude (deg),Longitude (deg)
            0,0,40.1,-74.1
            1000,50,40.1001,-74.1
            """.write(to: csv, atomically: true, encoding: .utf8)
        let flight = CachedFlight(name: csv.lastPathComponent, type: .rocket, csvURL: csv, binaryURL: nil,
                                  summaryURL: nil, size: 1, modificationDate: nil)
        let host = try show(NavigationStack { FlightTrajectoryView(flight: flight) })
        for _ in 0..<100 where !host.labels.contains("GNSS Points") { await settle(0.1) }
        await settle()
        XCTAssertEqual(try overlays(host).filter { $0 is CachingTileOverlay }.count, 1)
    }
}
