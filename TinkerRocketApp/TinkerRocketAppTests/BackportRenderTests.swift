import SwiftUI
import XCTest
@testable import TinkerRocketApp

/// Render-smoke tests for the two Android → iOS back-ports (flag chips +
/// health dot row): construct synthetic telemetry, render each view with
/// ImageRenderer, and assert a real image came out.  Catches crashes and
/// zero-size layouts in view bodies that nothing else executes headlessly.
/// PNGs land in NSTemporaryDirectory()/tr_backport_previews for bench
/// eyeballing — a path that exists everywhere, so CI just ignores them.
@MainActor
final class BackportRenderTests: XCTestCase {

    private func render<V: View>(_ view: V, name: String) throws -> CGSize {
        let renderer = ImageRenderer(content: view.frame(width: 390).padding(12))
        renderer.scale = 3
        let image = try XCTUnwrap(renderer.uiImage, "\(name) rendered no image")
        XCTAssertGreaterThan(image.size.width, 10)
        XCTAssertGreaterThan(image.size.height, 10)

        // keepAlways attachment: the sim reclaims the test container the
        // moment the run ends, so a tmp-dir write is unreadable afterwards —
        // the result bundle is the only durable place for render output.
        let attachment = XCTAttachment(image: image)
        attachment.name = name
        attachment.lifetime = .keepAlways
        add(attachment)
        return image.size
    }

    private func readiness(_ t: TelemetryData) -> some View {
        ReadinessCard(telemetry: t, verdict: PadVerdict.of(t, relayed: true)) { EmptyView() } settings: { EmptyView() }
    }

    /// The "battery too high" advisory is one line on the narrowest phone
    /// (375 pt, less the dashboard's padding), and nothing at all otherwise.
    func testBatteryHighAdvisory_isOneLine() throws {
        var t = TelemetryData()
        t.state = "READY"
        t.voltage = 12.3
        t.sensor_health = 3 << 10
        let note = AttentionNote(text: try XCTUnwrap(t.batteryHighAdvisoryText))
        let renderer = ImageRenderer(content: AttentionCard(notes: [note]).frame(width: 343))
        renderer.scale = 3
        let image = try XCTUnwrap(renderer.uiImage)
        XCTAssertGreaterThan(image.size.height, 10 + 20)
        XCTAssertLessThan(image.size.height, 24 + 20, "wrapped to a second line")
        t.sensor_health = 1 << 10
        XCTAssertNil(t.batteryHighAdvisoryText)
        XCTAssertNil(ImageRenderer(content: AttentionCard(notes: [])).uiImage)
    }

    /// The big words grow with the phone's text size, on the narrowest phone too.
    func testTheTestBannersGrowWithTheTextSize() throws {
        func height(_ banner: some View, _ size: DynamicTypeSize, _ name: String) throws -> CGFloat {
            let renderer = ImageRenderer(content: banner.dynamicTypeSize(size).frame(width: 343).background(.white))
            renderer.scale = 2
            let image = try XCTUnwrap(renderer.uiImage)
            let attachment = XCTAttachment(image: image)
            attachment.name = "\(name)_\(size)"
            attachment.lifetime = .keepAlways
            add(attachment)
            return image.size.height
        }
        let banners: [(String, AnyView)] = [("sim", AnyView(SimModeBannerView {})),
                                            ("ground", AnyView(GroundTestBannerView {})),
                                            ("gnss", AnyView(GnssAbsentBannerView(reason: .noAnswer)))]
        for (name, banner) in banners {
            let sizes = [DynamicTypeSize.large, .xxxLarge, .accessibility1, .accessibility5]
            let heights = try sizes.map { try height(banner, $0, name) }
            for (smaller, larger) in zip(heights, heights.dropFirst()) { XCTAssertLessThan(smaller, larger, name) }
        }
    }

    func testFlagChips_renderAllStates() throws {
        var off = TelemetryData()
        off.flight_status_bits = 0
        _ = try render(FlightEventFlagsView(telemetry: off), name: "chips_all_off")

        var mid = TelemetryData()
        mid.flight_status_bits = 0x01 | 0x200   // LAUNCH + BURNOUT
        _ = try render(FlightEventFlagsView(telemetry: mid), name: "chips_mid_flight")

        var landed = TelemetryData()
        // logging bit (0x40) also set: no LOG chip may appear — the Status
        // card owns logging on iOS.
        landed.flight_status_bits = 0x01 | 0x200 | 0x04 | 0x08 | 0x40
        _ = try render(FlightEventFlagsView(telemetry: landed), name: "chips_landed")
    }

    func testHealthCard_dotRow_rendersMixedStates() throws {
        var t = TelemetryData()
        // baro OK, imu DEGRADED, ekf BAD, mag NA, gnss OK, batt OK,
        // pyro1 OK (shift 12), storage OK (shift 20).
        t.sensor_health = 1 | (2 << 2) | (3 << 4) | (0 << 6) | (1 << 8) |
            (1 << 10) | (1 << 12) | (1 << 20)

        // The row is rendered DIRECTLY: ImageRenderer draws ScrollView
        // children as empty (verified — the first cut rendered the card and
        // got a banner over blank space), so the card render below only
        // proves the banner, and this one proves the dots.
        _ = try render(HealthDotRow(rows: t.sensorHealthRows), name: "health_dot_row")
        _ = try render(readiness(t), name: "health_card_banner")

        XCTAssertEqual(
            t.sensorHealthRows.map(\.name),
            ["Pyro 1", "Battery", "Storage", "GNSS", "Mag", "EKF", "IMU", "Baro"],
            "row set drives the dot row; pin it so a rename shows up here"
        )
    }

    /// Bench, 2026-08-22: a rocket configured with TWO pyros produces nine
    /// dots, and the ninth was invisible — it sat off the right edge of a
    /// `showsIndicators: false` horizontal ScrollView, on a card whose banner
    /// read "Do not fly". The verdict was on screen; the dot explaining it
    /// was not.
    ///
    /// The row now wraps, so every configured sensor is always visible. Note
    /// this test could not have caught the original bug: it renders the row
    /// directly, which is precisely how it bypassed the clipping container.
    /// What it CAN pin is that no configured channel goes missing from the
    /// data, and that the wrapping row still renders.
    func testHealthCard_twoConfiguredPyros_bothRowsPresent() throws {
        var t = TelemetryData()
        // The bench frame: everything reporting, ch1 + ch2 configured and
        // awaiting a continuity test (DEGRADED at shifts 12 and 14).
        t.sensor_health = 1 | (1 << 2) | (1 << 4) | (1 << 6) | (1 << 8) |
            (1 << 10) | (2 << 12) | (2 << 14) | (1 << 20)

        let names = t.sensorHealthRows.map(\.name)
        XCTAssertEqual(
            names,
            ["Pyro 1", "Pyro 2", "Battery", "Storage", "GNSS", "Mag", "EKF", "IMU", "Baro"],
            "both configured pyros must produce a row"
        )
        XCTAssertEqual(names.count, 9, "nine dots — one more than fits a line")
        _ = try render(HealthDotRow(rows: t.sensorHealthRows), name: "health_dot_row_9")
    }

    /// All four pyros configured — the widest the row can get.
    func testHealthCard_fourConfiguredPyros_allRowsPresent() throws {
        var t = TelemetryData()
        t.sensor_health = 1 | (1 << 2) | (1 << 4) | (1 << 6) | (1 << 8) | (1 << 10) |
            (2 << 12) | (2 << 14) | (2 << 16) | (2 << 18) | (1 << 20)
        let names = t.sensorHealthRows.map(\.name)
        XCTAssertEqual(names.prefix(4), ["Pyro 1", "Pyro 2", "Pyro 3", "Pyro 4"])
        XCTAssertEqual(names.count, 11)
        _ = try render(HealthDotRow(rows: t.sensorHealthRows), name: "health_dot_row_11")
    }

    /// The GNSS board's IMU ("gi") adds the longest name, and with all four
    /// pyros the row is at its widest: twelve dots, six to a line.
    func testHealthCard_gnssImuWithFourPyros_rendersTwelveDots() throws {
        let h = 1 | (1 << 2) | (1 << 4) | (1 << 6) | (1 << 8) | (1 << 10) |
            (2 << 12) | (2 << 14) | (2 << 16) | (2 << 18) | (1 << 20)
        let t = try JSONDecoder().decode(
            TelemetryData.self, from: "{\"h\":\(h),\"gi\":2}".data(using: .utf8)!)
        let names = t.sensorHealthRows.map(\.name)
        XCTAssertEqual(names, ["Pyro 1", "Pyro 2", "Pyro 3", "Pyro 4", "Battery", "Storage",
                               "GNSS", "Mag", "EKF", "GNSS IMU", "IMU", "Baro"])
        _ = try render(HealthDotRow(rows: t.sensorHealthRows), name: "health_dot_row_12_gnss_imu")
        _ = try render(readiness(t), name: "health_card_gnss_imu")
    }

    /// #1755: the Mounting dot beside the GNSS board's IMU and all four pyros:
    /// thirteen dots, the most the row can hold, in three balanced lines.
    func testHealthCard_mountingWithGnssImuAndFourPyros_rendersThirteenDots() throws {
        let h = 1 | (1 << 2) | (1 << 4) | (1 << 6) | (1 << 8) | (1 << 10) |
            (2 << 12) | (2 << 14) | (2 << 16) | (2 << 18) | (1 << 20)
        let t = try JSONDecoder().decode(
            TelemetryData.self, from: "{\"h\":\(h),\"gi\":2,\"mo\":2}".data(using: .utf8)!)
        let names = t.sensorHealthRows.map(\.name)
        XCTAssertEqual(names, ["Pyro 1", "Pyro 2", "Pyro 3", "Pyro 4", "Battery", "Storage",
                               "GNSS", "Mag", "EKF", "Mounting", "GNSS IMU", "IMU", "Baro"])
        _ = try render(HealthDotRow(rows: t.sensorHealthRows), name: "health_dot_row_13_mounting")
        _ = try render(readiness(t), name: "health_card_mounting")
    }

    /// The LoRa dot on top of those: fourteen, the most there can be, still in
    /// three lines.
    func testHealthCard_withABaseStation_rendersFourteenDots() throws {
        let h = 1 | (1 << 2) | (1 << 4) | (1 << 6) | (1 << 8) | (1 << 10) |
            (2 << 12) | (2 << 14) | (2 << 16) | (2 << 18) | (1 << 20)
        let t = try JSONDecoder().decode(
            TelemetryData.self, from: "{\"h\":\(h),\"gi\":2,\"mo\":2}".data(using: .utf8)!)
        let rows = LoraDot.neverHeard.among(t.sensorHealthRows)
        XCTAssertEqual(rows.map(\.name), ["Pyro 1", "Pyro 2", "Pyro 3", "Pyro 4", "Battery", "Storage",
                                          "GNSS", "LoRa", "Mag", "EKF", "Mounting", "GNSS IMU", "IMU", "Baro"])
        let without = try render(HealthDotRow(rows: t.sensorHealthRows), name: "health_dot_row_13")
        let with = try render(HealthDotRow(rows: rows), name: "health_dot_row_14_lora")
        XCTAssertEqual(with.height, without.height, "a line more")
    }

    /// On a 320 pt phone every dot's name can be read whole at every text
    /// size, with the arrow of a dot that is not green: the fourteen dots, and
    /// the ten of a rocket with two pyros.
    func testHealthCard_everyNameFitsAtEveryTextSize() throws {
        let sizes: [(DynamicTypeSize, UIContentSizeCategory)] = [
            (.xSmall, .extraSmall), (.small, .small), (.medium, .medium), (.large, .large), (.xLarge, .extraLarge),
            (.xxLarge, .extraExtraLarge), (.xxxLarge, .extraExtraExtraLarge), (.accessibility1, .accessibilityMedium),
            (.accessibility2, .accessibilityLarge), (.accessibility3, .accessibilityExtraLarge),
            (.accessibility4, .accessibilityExtraExtraLarge), (.accessibility5, .accessibilityExtraExtraExtraLarge)]
        XCTAssertEqual(sizes.map(\.0), DynamicTypeSize.allCases)
        let most = ["Pyro 1", "Pyro 2", "Pyro 3", "Pyro 4", "Battery", "Storage", "GNSS", "LoRa", "Mag", "EKF",
                    "Mounting", "GNSS IMU", "IMU", "Baro"]
        let usual = ["Pyro 1", "Pyro 2", "Battery", "Storage", "GNSS", "LoRa", "Mag", "EKF", "IMU", "Baro"]
        let card: CGFloat = 320 - 4 * 16   // the page's edges and the card's
        for (size, category) in sizes {
            let font = UIFont.preferredFont(forTextStyle: .caption2,
                                            compatibleWith: UITraitCollection(preferredContentSizeCategory: category))
            for names in [most, usual] {
                for line in HealthDotRow.lines(names.map { .init(name: $0, state: .degraded) }, at: size) {
                    let room = (card - HealthDotRow.gap * CGFloat(line.count - 1)) / CGFloat(line.count)
                    for row in line {
                        let name = (row.name as NSString).size(withAttributes: [.font: font]).width
                        let needs = name * HealthDotRow.smallestScale(at: size) + 2 + 6   // and the arrow
                        XCTAssertLessThanOrEqual(needs, room, "\(row.name) at \(size), \(line.count) to a line")
                    }
                }
            }
        }
    }

    /// How tall `text` sets on its own in the reason line's caption style, at
    /// the card's inner width in `render`: 390 pt less the card's 16 pt
    /// padding each side.
    private func captionHeight(_ text: String) throws -> CGFloat {
        let renderer = ImageRenderer(content: Text(text).font(.caption)
            .fixedSize(horizontal: false, vertical: true).frame(width: 390 - 2 * 16))
        renderer.scale = 3
        return try XCTUnwrap(renderer.uiImage, "\"\(text)\" rendered no image").size.height
    }

    /// The GNSS board's IMU off ("gi" 3, "gw" 9): the card draws why, in one
    /// line under the dots. The same card with the dot green has no line, so
    /// the line is what makes the card taller, by the whole sentence.
    func testHealthCard_gnssImuReasonLine_rendersUnderTheDots() throws {
        let h = 1 | (1 << 2) | (1 << 4) | (1 << 6) | (1 << 8) | (1 << 10) | (1 << 20)
        let off = try JSONDecoder().decode(
            TelemetryData.self, from: "{\"h\":\(h),\"gi\":3,\"gw\":9}".data(using: .utf8)!)
        let line = try XCTUnwrap(off.gnssImuReasonLine)
        XCTAssertTrue(line.hasPrefix("The GNSS board's IMU is off or didn't start"), line)
        XCTAssertEqual(off.sensorHealthRows.first { $0.name == "GNSS IMU" }?.detail, line)
        let withLine = try render(readiness(off), name: "health_card_gnss_imu_reason")

        let green = try JSONDecoder().decode(
            TelemetryData.self, from: "{\"h\":\(h),\"gi\":1,\"gw\":9}".data(using: .utf8)!)
        XCTAssertNil(green.gnssImuReasonLine)
        XCTAssertEqual(green.sensorHealthRows.map(\.name), off.sensorHealthRows.map(\.name))
        let withoutLine = try render(readiness(green), name: "health_card_gnss_imu_green")
        XCTAssertGreaterThan(withLine.height, withoutLine.height)

        // Nothing of the line is cut: the card grows by the sentence's own
        // height plus the card's 8 pt spacing.  The sentence wraps at this
        // width, so a line limit on it would fail here.
        let lineHeight = try captionHeight(line)
        let oneLine = try captionHeight("GNSS")
        XCTAssertGreaterThan(lineHeight, 1.5 * oneLine, "the line wraps at this width")
        XCTAssertEqual(withLine.height - withoutLine.height, lineHeight + 8, accuracy: 1.0)
    }

    /// Before the first fix, where the rocket says what its receiver tracks
    /// ("gt"), the GPS row draws it in one line under the count. The same row
    /// without the key has no line, so the line is what makes the card taller,
    /// by the sentence's own height plus the row's 6 pt spacing.
    func testGpsRow_trackedSatellitesLine_rendersUnderTheCount() throws {
        let tracking = try JSONDecoder().decode(
            TelemetryData.self, from: Data(#"{"lat":0.0,"lon":0.0,"nsat":0,"gt":10759}"#.utf8))
        let line = try XCTUnwrap(tracking.gnssTrackingLine)
        XCTAssertEqual(line, "0 in the fix, 7 tracked, strongest 42 dB-Hz")
        let withLine = try render(GPSView(telemetry: tracking, compact: true, receiver: "PX100"),
                                  name: "gps_row_tracked_satellites")

        let plain = try JSONDecoder().decode(
            TelemetryData.self, from: Data(#"{"lat":0.0,"lon":0.0,"nsat":0}"#.utf8))
        XCTAssertNil(plain.gnssTrackingLine)
        let withoutLine = try render(GPSView(telemetry: plain, compact: true, receiver: "PX100"),
                                     name: "gps_row_no_tracking_word")
        XCTAssertGreaterThan(withLine.height, withoutLine.height)
        XCTAssertEqual(withLine.height - withoutLine.height, try captionHeight(line) + 6, accuracy: 1.0)
        XCTAssertEqual(withLine.width, withoutLine.width, accuracy: 0.5)

        // With a fix the firmware sends no word, and the row is the one it was.
        let fix = try JSONDecoder().decode(
            TelemetryData.self, from: Data(#"{"lat":34.1,"lon":-117.1,"nsat":14}"#.utf8))
        let fixRow = try render(GPSView(telemetry: fix, compact: true, receiver: "PX100"), name: "gps_row_fix")
        XCTAssertEqual(fixRow.height, withoutLine.height, accuracy: 1.0)
    }
}
