import XCTest
import CoreLocation
import UIKit
@testable import TinkerRocketApp

/// Walking to the rocket: the height under the arrow and what a saved landing
/// has to pass on. The cases both apps share are in
/// tests_cpp/fixtures/app_behavior/walk_to_rocket.json. Android twin:
/// WalkToRocketTest.kt.
@MainActor
final class WalkToRocketTests: XCTestCase {

    private typealias Object = SharedCases.Object

    private func cases(_ key: String, count: Int) throws -> [Object] {
        let cases = try XCTUnwrap(SharedCases.file("walk_to_rocket.json")[key] as? [Object])
        XCTAssertEqual(cases.count, count, "the file lost its cases")
        return cases
    }

    func testTheHeightUnderTheArrow() throws {
        for one in try cases("heights", count: 8) {
            let phone = (one["phoneM"] as? Double).map {
                PhoneHeight(aboveEllipsoidM: $0, accuracyM: one["accuracyM"] as? Double ?? 0)
            }
            XCTAssertEqual(ArrowText.height(rocketM: one["rocketM"] as? Double, phone: phone,
                                            system: SharedCases.units(one["system"])),
                           one["text"] as? String, one["name"] as? String ?? "")
        }
    }

    func testTheBearingBesideTheDistance() throws {
        let cases = try XCTUnwrap(SharedCases.file("walk_to_rocket.json")["bearings"] as? [[Any]])
        XCTAssertEqual(cases.count, 8)
        for one in cases {
            XCTAssertEqual(ArrowText.bearing(try XCTUnwrap(one[0] as? Double)), one[1] as? String)
        }
    }

    func testTheHeightAFixKeeps() throws {
        for one in try cases("fixHeights", count: 3) {
            let packet = try JSONSerialization.data(withJSONObject: try XCTUnwrap(one["packet"]))
            let fix = LastValidRocketFix.fromTelemetry(try JSONDecoder().decode(TelemetryData.self, from: packet), rocketID: 1)
            XCTAssertNotNil(fix)
            XCTAssertEqual(fix?.altitude?.aboveEllipsoidM, one["altitudeM"] as? Double, one["name"] as? String ?? "")
        }
    }

    /// On Bluetooth and on the radio at once, a rocket's packets come by turns,
    /// and only the radio's have a height.
    func testTheHeightStaysBetweenTheRadiosPackets() {
        func fix(at s: Double, height: Double? = nil) -> LastValidRocketFix {
            let heard = Date(timeIntervalSince1970: s)
            return LastValidRocketFix(rocketID: 1, latitude: 39, longitude: -76, numSats: 8, fixDate: heard,
                                      altitude: height.map { .init(aboveEllipsoidM: $0, heardAt: heard) })
        }
        let radio = fix(at: 100, height: 300)
        var last = radio
        for s in [101.0, 130, 160] {
            last = fix(at: s).keepingAltitude(of: last)
            XCTAssertEqual(last.altitude, radio.altitude, "\(s)")
        }
        XCTAssertNil(fix(at: 161).keepingAltitude(of: last).altitude, "it is a minute old")
        XCTAssertEqual(fix(at: 161, height: 310).keepingAltitude(of: last).altitude?.aboveEllipsoidM, 310)
        XCTAssertNil(fix(at: 161).keepingAltitude(of: nil).altitude)
    }

    /// Two heights of one phone, each for its own use: over the sea for the base
    /// station (cmd 47), over the ellipsoid for the arrow.
    func testThePhoneKeepsBothItsHeights() {
        let manager = LocationManager()
        func locate(vertical: Double) -> CLLocation {
            CLLocation(coordinate: CLLocationCoordinate2D(latitude: 39, longitude: -76), altitude: 120,
                       horizontalAccuracy: 5, verticalAccuracy: vertical, timestamp: Date())
        }
        let good = locate(vertical: 6)
        manager.locationManager(CLLocationManager(), didUpdateLocations: [good])
        XCTAssertEqual(manager.userAltitude, 120)
        XCTAssertEqual(manager.userHeight, PhoneHeight(aboveEllipsoidM: good.ellipsoidalAltitude, accuracyM: 6))
        manager.locationManager(CLLocationManager(), didUpdateLocations: [locate(vertical: -1)])
        XCTAssertNil(manager.userHeight, "it has none any more")
        XCTAssertNil(manager.userAltitude)
    }

    func testWhatASavedLandingPassesOn() throws {
        var utc = Date.FormatStyle(locale: Locale(identifier: "en_US"))
        utc.timeZone = try XCTUnwrap(TimeZone(identifier: "UTC"))
        for one in try cases("places", count: 5) {
            func at(_ key: String) throws -> (lat: Double, lon: Double, date: Date)? {
                guard let o = one[key] as? Object else { return nil }
                return (try XCTUnwrap(o["lat"] as? Double), try XCTUnwrap(o["lon"] as? Double),
                        Date(timeIntervalSince1970: try XCTUnwrap(o["ms"] as? Double) / 1000))
            }
            let launch = Date(timeIntervalSince1970: 1_796_566_000)
            var landing = SavedLanding(id: UUID(), rocketName: try XCTUnwrap(one["name"] as? String), networkID: 5,
                                       rocketID: 1, launchedAt: launch, lastHeardAt: launch)
            if one["landed"] as? Bool == true { landing.landedAt = Date(timeIntervalSince1970: 1_796_566_440) }
            landing.lastPosition = try at("heard").map {
                .init(latitude: $0.lat, longitude: $0.lon, altitudeM: nil, numSats: 8, heardAt: $0.date)
            }
            landing.prediction = try at("predicted").map {
                .init(latitude: $0.lat, longitude: $0.lon, radiusM: one["rough"] as? Bool == true ? 0 : 40,
                      fromAltitudeM: 100, madeAt: $0.date)
            }
            let places = SavedLandingMapContent.places(landing, date: utc)
            // The date is the phone's own way to write one: "Dec 6 at 2:14 PM",
            // with a narrow space before PM.
            XCTAssertEqual(places.map {
                [$0.title, $0.shared.replacingOccurrences(of: "\u{202f}", with: " ")
                    .replacingOccurrences(of: " at ", with: ", ")]
            }, one["places"] as? [[String]])
            XCTAssertTrue(places.allSatisfy { $0.shared.hasSuffix(": " + $0.position) })
        }
    }
}
