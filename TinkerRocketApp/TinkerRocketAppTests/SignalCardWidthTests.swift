import CoreLocation
import SwiftUI
import XCTest
@testable import TinkerRocketApp

/// The Signal card's values hold their width. The card's row of bars is centred,
/// so a value that gained a digit (-99 to -100 dBm, 9 to 10 satellites) moved
/// every bar sideways.
@MainActor
final class SignalCardWidthTests: XCTestCase {

    private func width(_ view: ThermometerIndicator) throws -> CGFloat {
        let renderer = ImageRenderer(content: view)
        renderer.scale = 3
        return try XCTUnwrap(renderer.uiImage, "rendered no image").size.width
    }

    /// A bar as the card draws it.
    private func radio(_ dbm: Float?) -> ThermometerIndicator {
        ThermometerIndicator(fillFraction: 0.5, fillColor: .green, label: "LoRa",
                             valueText: StrengthReading.text(dbm), minWidthText: StrengthReading.minWidth)
    }

    private func gnss(_ satellites: Int) -> ThermometerIndicator {
        var t = TelemetryData()
        t.num_sats = satellites
        return ThermometerIndicator(fillFraction: 0.5, fillColor: .green, label: "GNSS",
                                    valueText: GnssReading.bar(t), minWidthText: GnssReading.barMinWidth)
    }

    private func bare(_ text: String) -> ThermometerIndicator {
        ThermometerIndicator(fillFraction: 0.5, fillColor: .green, label: "LoRa", valueText: text)
    }

    func testWithoutAFloor_aDigitMoreIsWider() throws {
        // The measurement can see one character: the cases below mean something.
        XCTAssertLessThan(try width(bare("-99 dBm")), try width(bare("-100 dBm")))
    }

    func testAnyStrengthDrawsTheSameWidth() throws {
        let w = try width(radio(-100))
        for dbm: Float? in [-99, -45, -130, nil] { XCTAssertEqual(try width(radio(dbm)), w, "\(String(describing: dbm))") }
    }

    func testAnyNumberOfSatellitesDrawsTheSameWidth() throws {
        let w = try width(gnss(14))
        for n in [0, 1, 9, 35, 99] { XCTAssertEqual(try width(gnss(n)), w, "\(n)") }
    }

    /// The arrow, the three bars and the space between them on the narrowest
    /// phone: 375 points, less the page's and the card's margins.
    func testTheThreeBarsLeaveRoomForTheArrowOnTheNarrowestPhone() throws {
        let bars = try width(radio(-100)) * 2 + width(gnss(14))
        XCTAssertLessThanOrEqual(bars + 90 + 3 * 10, 311)
    }

    /// The whole card, with everything it can have in its row: the arrow with
    /// its three lines, the LoRa link, the GNSS bar and Bluetooth.
    private func card(_ size: DynamicTypeSize) -> some View {
        let phone = LocationManager(access: .allowed)
        phone.locationManager(CLLocationManager(), didUpdateLocations: [
            CLLocation(coordinate: .init(latitude: 38, longitude: -122), altitude: 100, horizontalAccuracy: 5,
                       verticalAccuracy: 5, timestamp: Date())])
        var frame = TelemetryData()
        frame.rssi = -101
        frame.num_sats = 14
        return SignalStrengthView(
            telemetry: frame, radio: frame, bleRSSI: -61, isBaseStation: true, locationManager: phone,
            rocketFix: LastValidRocketFix(rocketID: 1, latitude: 38.005, longitude: -122, numSats: 14, fixDate: Date()))
            .dynamicTypeSize(size)
    }

    private func height(_ size: DynamicTypeSize, width: CGFloat) -> CGFloat {
        UIHostingController(rootView: card(size)).sizeThatFits(in: CGSize(width: width, height: 2000)).height
    }

    /// The card of a 375 pt phone, and one text size up of a 440 pt one: as
    /// tall as with all the room there is, so no word of it is on a second line.
    func testTheWholeRowFitsTheNarrowestPhone() {
        XCTAssertEqual(height(.large, width: 343), height(.large, width: 700))
        XCTAssertEqual(height(.xLarge, width: 408), height(.xLarge, width: 700))
    }

    // MARK: In flight nothing moves (owner, 2026-12-30)

    private func height(_ view: some View) -> CGFloat {
        UIHostingController(rootView: view).sizeThatFits(in: CGSize(width: 343, height: 2000)).height
    }

    /// What the Flight card says in flight has its place before it is there.
    func testTheFlightCardIsAsHighFromTheLaunchToTheLanding() {
        let now = Date()
        let launched = now.addingTimeInterval(-26)
        var climbing = TelemetryData()
        climbing.pressure_alt = 120
        climbing.altitude_rate = 90
        var falling = climbing
        falling.altitude_rate = -20
        falling.max_alt_m = 866
        falling.max_speed_mps = 167
        let drogue = FlightSeen.Canopy(kind: .drogue, altAglM: 476, at: now.addingTimeInterval(-3))
        let main = FlightSeen.Canopy(kind: .main, altAglM: 210, at: now.addingTimeInterval(-1))
        let down = now.addingTimeInterval(45)
        let heights = [
            height(FlightCard(telemetry: climbing, phase: .boost, seen: nil, now: now)),
            height(FlightCard(telemetry: climbing, phase: .coast, seen: FlightSeen(launchedAt: launched), now: now)),
            height(FlightCard(telemetry: falling, phase: .descent,
                              seen: FlightSeen(launchedAt: launched, touchdownAt: down, overdueAt: down), now: now)),
            height(FlightCard(telemetry: falling, phase: .descent,
                              seen: FlightSeen(launchedAt: launched, canopies: [drogue, main], touchdownAt: down,
                                               overdueAt: down), now: now)),
        ]
        XCTAssertEqual(Set(heights).count, 1, "\(heights)")
    }

    /// Nor does the Signal card grow when the rocket climbs above the phone.
    func testTheHeightUnderTheArrowHasItsPlaceInFlight() {
        let phone = LocationManager(access: .allowed)
        phone.locationManager(CLLocationManager(), didUpdateLocations: [
            CLLocation(coordinate: .init(latitude: 38, longitude: -122), altitude: 100, horizontalAccuracy: 5,
                       verticalAccuracy: 5, timestamp: Date())])
        func card(altitude: Double?, holds: Bool = true) -> CGFloat {
            let fix = LastValidRocketFix(rocketID: 1, latitude: 38.005, longitude: -122, numSats: 14, fixDate: Date(),
                                         altitude: altitude.map { .init(aboveEllipsoidM: $0, heardAt: Date()) })
            return height(SignalStrengthView(telemetry: TelemetryData(), radio: TelemetryData(), bleRSSI: -61,
                                             isBaseStation: true, locationManager: phone, rocketFix: fix, holdsHeight: holds))
        }
        XCTAssertEqual(card(altitude: nil), card(altitude: 1732))
        XCTAssertEqual(card(altitude: nil), card(altitude: nil, holds: false), "its place makes the card no taller")
    }
}
