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
}
