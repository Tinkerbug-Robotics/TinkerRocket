import CoreLocation
import SwiftUI
import XCTest
@testable import TinkerRocketApp

/// The signal card's LoRa value holds its width while the base station hops.
/// The card's row of bars is centred, so a value that gained a digit (channel
/// 9 to 10, RSSI -99 to -100) moved every bar sideways on each hop.
@MainActor
final class SignalCardWidthTests: XCTestCase {

    private func width(_ view: ThermometerIndicator) throws -> CGFloat {
        let renderer = ImageRenderer(content: view)
        renderer.scale = 3
        return try XCTUnwrap(renderer.uiImage, "rendered no image").size.width
    }

    /// The LoRa bar as the card draws it.
    private func lora(_ rssi: Float?, _ channel: Int?) -> ThermometerIndicator {
        ThermometerIndicator(
            fillFraction: 0.5, fillColor: .green, label: "LoRa",
            valueText: SignalStrengthView.loraValueText(rssi: rssi, hopChannel: channel),
            minWidthText: SignalStrengthView.loraMinWidthText(hopping: channel != nil))
    }

    private func bare(_ text: String) -> ThermometerIndicator {
        ThermometerIndicator(fillFraction: 0.5, fillColor: .green, label: "LoRa", valueText: text)
    }

    func testText_isWhatItWas() {
        XCTAssertEqual(SignalStrengthView.loraValueText(rssi: -85, hopChannel: 7), "-85 ch7")
        XCTAssertEqual(SignalStrengthView.loraValueText(rssi: -85, hopChannel: 12), "-85 ch12")
        XCTAssertEqual(SignalStrengthView.loraValueText(rssi: -85.4, hopChannel: nil), "-85")
        XCTAssertEqual(SignalStrengthView.loraValueText(rssi: nil, hopChannel: 3), "--")
    }

    func testWithoutAFloor_aDigitMoreIsWider() throws {
        // The measurement can see one character: the cases below mean something.
        XCTAssertLessThan(try width(bare("-85 ch7")), try width(bare("-85 ch12")))
    }

    func testHopping_oneAndTwoDigitChannelsDrawTheSameWidth() throws {
        let w = try width(lora(-85, 12))
        XCTAssertEqual(try width(lora(-85, 7)), w)
        XCTAssertEqual(try width(lora(-100, 12)), w)
        XCTAssertEqual(try width(lora(-45, 3)), w)
    }

    func testNotHopping_minus99AndMinus100DrawTheSameWidth() throws {
        let w = try width(lora(-100, nil))
        XCTAssertEqual(try width(lora(-99, nil)), w)
        XCTAssertEqual(try width(lora(-45, nil)), w)
    }

    func testGnss_theCountNeverSetsTheWidth() throws {
        // The "GNSS" label is wider than any count, so 9 to 10 moves nothing
        // and the count needs no floor.  A bigger value font would change that.
        let gnss = { (n: String) in
            try self.width(ThermometerIndicator(fillFraction: 0.5, fillColor: .blue, label: "GNSS", valueText: n))
        }
        let w = try gnss("9")
        for n in ["0", "10", "35", "99"] { XCTAssertEqual(try gnss(n), w, n) }
    }

    /// The whole card, with everything it can have in its row: the arrow with
    /// its three lines, a hopping LoRa link, the GNSS bar and Bluetooth.
    private func card(_ size: DynamicTypeSize) -> some View {
        let phone = LocationManager()
        phone.locationManager(CLLocationManager(), didUpdateLocations: [
            CLLocation(coordinate: .init(latitude: 38, longitude: -122), altitude: 100, horizontalAccuracy: 5,
                       verticalAccuracy: 5, timestamp: Date())])
        var frame = TelemetryData()
        frame.rssi = -101
        frame.hop_channel = 12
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

    func testScratch() throws {
        for (size, name) in [(DynamicTypeSize.xLarge, "xl"), (.xxLarge, "xxl"), (.accessibility1, "ax1")] {
            for width in [CGFloat(343), 361] {
                let renderer = ImageRenderer(content: card(size).frame(width: width))
                renderer.scale = 2
                try XCTUnwrap(renderer.uiImage?.pngData()).write(to: URL(fileURLWithPath:
                    "/private/tmp/claude-501/s/907532171229/scratchpad/sig-\(name)-\(Int(width)).png"))
            }
        }
    }

    func testAValuePastTheFloor_widensTheBarRatherThanClipping() throws {
        // a three-digit channel (125 kHz) at -100 dBm or below
        XCTAssertGreaterThan(try width(lora(-100, 130)), try width(lora(-85, 12)))
    }
}
