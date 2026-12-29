import XCTest
import Combine
import CoreLocation
@testable import TinkerRocketApp

/// The cases both apps share (tests_cpp/fixtures/app_behavior/map_layer.json),
/// and what one map does over a visit. Android twin: MapLayerTest.kt.
@MainActor
final class MapLayerTests: XCTestCase {

    private typealias Object = SharedCases.Object

    private func cases(_ key: String) throws -> [Object] {
        try XCTUnwrap(SharedCases.file("map_layer.json")[key] as? [Object])
    }

    /// "online" is any layer that cannot be saved.
    private func source(_ key: Any?) -> TileSource? {
        key as? String == "online" ? .appleHybrid : (key as? String).flatMap(TileSource.init(rawValue:))
    }

    private func area(_ name: String, _ source: String, lat: Double, lon: Double, km: Double = 5,
                      saved: Double = 1) -> OfflineRegion {
        OfflineRegion(name: name, lat: lat, lon: lon, radiusMeters: km * 1000, minZoom: 10, maxZoom: 16,
                      source: source, tileCount: 1, bytes: 1, savedAt: Date(timeIntervalSince1970: saved))
    }

    func testWhatAMapOpensOn() throws {
        let cases = try cases("opens")
        XCTAssertEqual(cases.count, 12, "the file lost its cases")
        for one in cases {
            let name = one["name"] as? String ?? ""
            let place = (one["place"] as? [Double]).map { CLLocationCoordinate2D(latitude: $0[0], longitude: $0[1]) }
            let areas = try XCTUnwrap(one["areas"] as? [Object]).map {
                area(try XCTUnwrap($0["name"] as? String), try XCTUnwrap($0["source"] as? String),
                     lat: try XCTUnwrap($0["lat"] as? Double), lon: try XCTUnwrap($0["lon"] as? Double),
                     km: try XCTUnwrap($0["km"] as? Double), saved: try XCTUnwrap($0["saved"] as? Double))
            }
            let opening = MapOpening.of(picked: try XCTUnwrap(source(one["picked"])),
                                        online: try XCTUnwrap(one["online"] as? Bool), place: place, areas: areas)
            XCTAssertEqual(opening.source, source(one["shows"]), name)
            XCTAssertEqual(opening.area?.name, one["center"] as? String, name)
        }
    }

    func testTheWords() throws {
        for one in try cases("missing") {
            XCTAssertEqual(OfflineAreaText.missing(failed: try XCTUnwrap(one["failed"] as? Int),
                                                   tiles: try XCTUnwrap(one["tiles"] as? Int)), one["text"] as? String)
        }
        XCTAssertEqual(["getMissing": OfflineAreaText.getMissing, "failed": OfflineAreaText.failed],
                       try SharedCases.file("map_layer.json")["texts"] as? [String: String])
    }

    // MARK: - One map over a visit

    private let here = CLLocationCoordinate2D(latitude: 40, longitude: -105)
    private let online = CurrentValueSubject<Bool, Never>(true)
    private lazy var pad = area("Pad", "usgsTopo", lat: 40, lon: -105)
    private lazy var areas = CurrentValueSubject<[OfflineRegion], Never>([pad])
    private let suite = "MapLayerTests"
    private lazy var defaults = UserDefaults(suiteName: suite)!

    override func setUp() async throws { defaults.removePersistentDomain(forName: suite) }

    private func map() -> MapLayer {
        MapLayer(defaults: defaults, online: online.eraseToAnyPublisher(), areas: areas.eraseToAnyPublisher())
    }

    func testASavedMapThatTookOverStaysForTheVisitAndIsNotThePick() {
        let layer = map()
        layer.isAbout(here)
        XCTAssertEqual(layer.source, .appleHybrid)
        online.send(false)
        XCTAssertEqual(layer.source, .usgsTopo)
        online.send(true)
        XCTAssertEqual(layer.source, .usgsTopo, "one bar that comes and goes")
        XCTAssertEqual(map().source, .appleHybrid, "the next map opens on the pick")
    }

    func testAPickIsKeptForEveryMapAndNothingSwapsItAfterThat() {
        let layer = map()
        layer.isAbout(here)
        layer.pick(.usgsImagery)
        online.send(false)
        XCTAssertEqual(layer.source, .usgsImagery)
        online.send(true)
        XCTAssertEqual(map().source, .usgsImagery)
    }

    /// The phone's fix comes after the map is up.
    func testTheFixDecidesOnceThereIsOne() {
        online.send(false)
        let layer = map()
        XCTAssertEqual(layer.source, .usgsTopo)
        XCTAssertEqual(layer.area, pad)
        layer.isAbout(CLLocationCoordinate2D(latitude: 41, longitude: -105))
        XCTAssertEqual(layer.source, .appleHybrid, "nothing is saved here")
        XCTAssertNil(layer.area)
        layer.isAbout(nil)
        XCTAssertEqual(layer.source, .appleHybrid, "a fix that is gone still says where the map is")
    }
}
