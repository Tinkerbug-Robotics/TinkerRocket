import XCTest
@testable import TinkerRocketApp

/// Staging / air start: pyro trigger modes 2 (time after launch) and 3 (time
/// after burnout), and each channel's ascent limits: the max tilt when it
/// fires, the max tilt since launch, the min height above the pad and the min
/// climb rate. The rule mirrors firmware PyroConfigGate.h; cmd 34 is the
/// 76-byte PyroConfigFrame (the tilts when they fire appended at offset 24,
/// the tilts since launch at 28, the heights at 32, the climbs at 48, delay
/// until's predicted tilts at 64 and max delays at 68); the config_pyro
/// readback carries "p<n>t" for an ascent channel, and its own
/// config_pyro_lim frame "p<n>te", "p<n>h", "p<n>c", "p<n>ut" and "p<n>um".
/// Delay until has its own tests in PyroDelayUntilTests.
final class PyroAscentModeTests: XCTestCase {

    private var tempDir: URL!
    private var defaults: UserDefaults!

    override func setUp() {
        super.setUp()
        tempDir = FileManager.default.temporaryDirectory
            .appendingPathComponent(UUID().uuidString, isDirectory: true)
        defaults = UserDefaults(suiteName: "pyro-ascent-tests-\(UUID().uuidString)")
    }

    private func makeRocket() -> BLEDevice {
        let d = BLEDevice(peripheral: nil, name: "TR-R-Test")
        d.isConnected = true
        return d
    }

    private func feed(_ rocket: BLEDevice, _ json: String) {
        rocket.parseTelemetryData(json.data(using: .utf8))
    }

    private func settleMainQueue(_ turns: Int = 5) {
        for _ in 0..<turns {
            let exp = expectation(description: "main-queue turn")
            DispatchQueue.main.async { exp.fulfill() }
            wait(for: [exp], timeout: 1)
        }
    }

    // MARK: - The rule

    /// An ascent channel's trigger with its four limits, the defaults unless given.
    private func ascentOK(_ mode: UInt8, _ value: Float = 1, tilt: UInt8 = 20, ever: UInt8 = 60,
                          height: Float = 15, climb: Float = 15) -> Bool {
        PyroTriggerRule.accepts(mode: mode, value: value, maxTiltDeg: tilt, maxTiltEverDeg: ever,
                                minHeightM: height, minClimbMps: climb)
    }

    func testAscentDelay_ZeroTo60SecondsWithATiltOf1To45() {
        for mode in [PyroTriggerRule.modeTimeAfterLaunch, PyroTriggerRule.modeTimeAfterBurnout] {
            for v: Float in [0, -0.0, 0.75, 1.25, 59.99, 60] {
                XCTAssertTrue(ascentOK(mode, v), "\(mode) \(v)")
            }
            for v: Float in [-0.001, -1, 60.001, 61, 120, 750, .nan, .infinity, -.infinity] {
                XCTAssertFalse(ascentOK(mode, v), "\(mode) \(v)")
            }
            for t: UInt8 in [1, 2, 20, 44, 45] {
                XCTAssertTrue(ascentOK(mode, tilt: t), "\(mode) \(t)")
            }
            // 0 is the "not set" an older app's frame carries
            for t: UInt8 in [0, 46, 90, 255] {
                XCTAssertFalse(ascentOK(mode, tilt: t, ever: 90), "\(mode) \(t)")
            }
            // a caller with no limits to give refuses an ascent channel, as the firmware's default does
            XCTAssertFalse(PyroTriggerRule.accepts(mode: mode, value: 1))
            // and an ascent channel needs all four: one without the rest is refused
            XCTAssertFalse(PyroTriggerRule.accepts(mode: mode, value: 1, maxTiltDeg: 20))
            XCTAssertFalse(PyroTriggerRule.accepts(mode: mode, value: 1, maxTiltDeg: 20, maxTiltEverDeg: 60))
            XCTAssertFalse(PyroTriggerRule.accepts(mode: mode, value: 1, maxTiltDeg: 20, maxTiltEverDeg: 60,
                                                   minHeightM: 15))
        }
    }

    /// The min height above the pad, 3 to 10000 m, and the min climb rate,
    /// 3 to 1000 m/s, finite (firmware PYRO_CFG_REJ_MIN_HEIGHT / _MIN_CLIMB).
    /// The firmware also takes 0 as "not given"; the app always sends one.
    func testMinHeightAndClimb_TheRangesAndDefaults() {
        XCTAssertEqual(PyroTriggerRule.defaultAscentMinHeightM, 15)
        XCTAssertEqual(PyroTriggerRule.defaultAscentMinClimbMps, 15)
        for h: Float in [3, 3.001, 15, 152.4, 9999.9, 10000] {
            XCTAssertTrue(PyroTriggerRule.acceptsMinHeight(h), "\(h)")
        }
        for h: Float in [0, -0.0, 2.999, -15, 10000.01, 20000, .nan, .infinity, -.infinity] {
            XCTAssertFalse(PyroTriggerRule.acceptsMinHeight(h), "\(h)")
        }
        for c: Float in [3, 15, 45.72, 999.9, 1000] {
            XCTAssertTrue(PyroTriggerRule.acceptsMinClimb(c), "\(c)")
        }
        for c: Float in [0, 2.99, -15, 1000.1, .nan, .infinity] {
            XCTAssertFalse(PyroTriggerRule.acceptsMinClimb(c), "\(c)")
        }
        for mode in [PyroTriggerRule.modeTimeAfterLaunch, PyroTriggerRule.modeTimeAfterBurnout] {
            XCTAssertTrue(ascentOK(mode, height: 3, climb: 1000))
            XCTAssertTrue(ascentOK(mode, height: 10000, climb: 3))
            XCTAssertFalse(ascentOK(mode, height: 0))
            XCTAssertFalse(ascentOK(mode, climb: 0))
            XCTAssertFalse(ascentOK(mode, height: 2.9))
            XCTAssertFalse(ascentOK(mode, climb: 1001))
            XCTAssertFalse(ascentOK(mode, height: .nan))
        }
        // a recovery channel never reads them
        XCTAssertTrue(PyroTriggerRule.accepts(mode: 0, value: 1, maxTiltDeg: 20, maxTiltEverDeg: 60,
                                              minHeightM: 0, minClimbMps: .nan))
    }

    /// The max tilt since launch: from the channel's own tilt when it fires
    /// up to 90 (firmware PYRO_CFG_REJ_TILT_EVER). The firmware also takes 0
    /// as "not given"; the app always sends one, so it refuses 0.
    func testTiltSinceLaunch_FromTheTiltWhenItFiresTo90() {
        XCTAssertTrue(PyroTriggerRule.acceptsTiltEver(20, whenItFires: 20), "equal")
        XCTAssertTrue(PyroTriggerRule.acceptsTiltEver(60, whenItFires: 20))
        XCTAssertTrue(PyroTriggerRule.acceptsTiltEver(90, whenItFires: 20), "90 is the nose level")
        XCTAssertTrue(PyroTriggerRule.acceptsTiltEver(90, whenItFires: 45))
        XCTAssertTrue(PyroTriggerRule.acceptsTiltEver(1, whenItFires: 1))
        XCTAssertFalse(PyroTriggerRule.acceptsTiltEver(19, whenItFires: 20), "below the tilt when it fires")
        XCTAssertFalse(PyroTriggerRule.acceptsTiltEver(44, whenItFires: 45))
        XCTAssertFalse(PyroTriggerRule.acceptsTiltEver(0, whenItFires: 20), "0 is never sent")
        XCTAssertFalse(PyroTriggerRule.acceptsTiltEver(0, whenItFires: 0))
        XCTAssertFalse(PyroTriggerRule.acceptsTiltEver(91, whenItFires: 20))
        XCTAssertFalse(PyroTriggerRule.acceptsTiltEver(255, whenItFires: 20))

        for mode in [PyroTriggerRule.modeTimeAfterLaunch, PyroTriggerRule.modeTimeAfterBurnout] {
            XCTAssertTrue(ascentOK(mode, tilt: 25, ever: 25))
            XCTAssertTrue(ascentOK(mode, tilt: 25, ever: 90))
            XCTAssertFalse(ascentOK(mode, tilt: 25, ever: 24))
            XCTAssertFalse(ascentOK(mode, tilt: 25, ever: 0))
            XCTAssertFalse(ascentOK(mode, tilt: 25, ever: 91))
            // a since-launch tilt in range does not rescue a tilt when it fires out of range
            XCTAssertFalse(ascentOK(mode, tilt: 46, ever: 60))
        }
        XCTAssertEqual(PyroTriggerRule.defaultMaxTiltEverDeg, 60)
        XCTAssertEqual(PyroTriggerRule.maxTiltEverDegrees, 90)
        XCTAssertTrue(PyroTriggerRule.acceptsTiltEver(PyroTriggerRule.defaultMaxTiltEverDeg,
                                                      whenItFires: PyroTriggerRule.maxTiltDegrees),
                      "the default passes with any tilt when it fires")
    }

    func testARecoveryChannelIgnoresItsTilt() {
        for t: UInt8 in [0, 20, 46, 255] {
            XCTAssertTrue(PyroTriggerRule.accepts(mode: 0, value: 1, maxTiltDeg: t))
            XCTAssertTrue(PyroTriggerRule.accepts(mode: 1, value: 150, maxTiltDeg: t))
            XCTAssertTrue(PyroTriggerRule.accepts(mode: 0, value: 1, maxTiltDeg: 20, maxTiltEverDeg: t))
            XCTAssertTrue(PyroTriggerRule.accepts(mode: 1, value: 150, maxTiltDeg: 20, maxTiltEverDeg: t))
        }
        // and the recovery bounds are unchanged
        XCTAssertTrue(PyroTriggerRule.accepts(mode: 0, value: 120, maxTiltDeg: 0))
        XCTAssertFalse(PyroTriggerRule.accepts(mode: 1, value: 29.9, maxTiltDeg: 20))
    }

    func testAcceptsValueLeavesTheTiltAside() {
        XCTAssertTrue(PyroTriggerRule.acceptsValue(mode: 3, value: 1.25))
        XCTAssertFalse(PyroTriggerRule.acceptsValue(mode: 3, value: 61))
        XCTAssertTrue(PyroTriggerRule.acceptsValue(mode: 0, value: 61), "the recovery delay is 120 s")
        XCTAssertFalse(PyroTriggerRule.acceptsValue(mode: 4, value: 1))
    }

    func testFirstRefused_CountsAnAscentChannelsTilt() {
        let good: [PyroChannelConfig] = [(true, 0, 2.5, 20, 60, 15, 15, false, 10, 10),
                                         (true, 1, 150, 20, 60, 15, 15, false, 10, 10),
                                         (true, 3, 1.25, 25, 60, 15, 15, false, 10, 10),
                                         (true, 2, 0.75, 15, 45, 15, 15, false, 10, 10)]
        XCTAssertNil(PyroTriggerRule.firstRefused(good))
        var bad = good
        bad[3].maxTiltDeg = 0
        XCTAssertEqual(PyroTriggerRule.firstRefused(bad), 4)
        bad[2].maxTiltDeg = 46
        XCTAssertEqual(PyroTriggerRule.firstRefused(bad), 3)
        // the since-launch tilt counts too
        var badEver = good
        badEver[3].maxTiltEverDeg = 14
        XCTAssertEqual(PyroTriggerRule.firstRefused(badEver), 4)
        badEver[2].maxTiltEverDeg = 91
        XCTAssertEqual(PyroTriggerRule.firstRefused(badEver), 3)
        // and the min height and climb
        var badFloor = good
        badFloor[3].minClimbMps = 0
        XCTAssertEqual(PyroTriggerRule.firstRefused(badFloor), 4)
        badFloor[2].minHeightM = 10001
        XCTAssertEqual(PyroTriggerRule.firstRefused(badFloor), 3)
        // a recovery channel's tilts are never read
        var recovery = good
        recovery[0].maxTiltDeg = 0
        recovery[1].maxTiltDeg = 200
        recovery[0].maxTiltEverDeg = 0
        recovery[1].maxTiltEverDeg = 5
        recovery[0].minHeightM = 0
        recovery[1].minClimbMps = .nan
        XCTAssertNil(PyroTriggerRule.firstRefused(recovery))
        // a disabled ascent channel is never checked
        bad[2].enabled = false; bad[3].enabled = false
        XCTAssertNil(PyroTriggerRule.firstRefused(bad))
    }

    /// The bounds are the firmware's own, read from PyroConfigGate.h (the
    /// python wiring test does the same for the recovery bounds).
    func testTheAscentBoundsAreTheFirmwares() throws {
        let gate = WireFixtures.root   // tests_cpp/fixtures/wire
            .deletingLastPathComponent().deletingLastPathComponent().deletingLastPathComponent()
            .appendingPathComponent("tinkerrocket-idf/components/TR_RocketComputerTypes/PyroConfigGate.h")
        let src = try String(contentsOf: gate, encoding: .utf8)
        func constant(_ name: String) -> Double? {
            let pattern = "inline constexpr (?:float|uint8_t) \(name)\\s*=\\s*([0-9.]+)f?;"
            guard let re = try? NSRegularExpression(pattern: pattern),
                  let m = re.firstMatch(in: src, range: NSRange(src.startIndex..., in: src)),
                  let r = Range(m.range(at: 1), in: src) else { return nil }
            return Double(src[r])
        }
        XCTAssertEqual(constant("PYRO_ASCENT_MAX_DELAY_S"), Double(PyroTriggerRule.maxAscentDelaySeconds))
        XCTAssertEqual(constant("PYRO_ASCENT_MAX_TILT_DEG"), Double(PyroTriggerRule.maxTiltDegrees))
        XCTAssertEqual(constant("PYRO_ASCENT_MAX_TILT_EVER_DEG"), Double(PyroTriggerRule.maxTiltEverDegrees))
        XCTAssertEqual(constant("PYRO_ASCENT_MIN_HEIGHT_M"), Double(PyroTriggerRule.defaultAscentMinHeightM))
        XCTAssertEqual(constant("PYRO_ASCENT_MIN_SPEED_UP_MPS"), Double(PyroTriggerRule.defaultAscentMinClimbMps))
        XCTAssertEqual(constant("PYRO_ASCENT_MIN_HEIGHT_LOW_M"), Double(PyroTriggerRule.ascentMinHeightLowM))
        XCTAssertEqual(constant("PYRO_ASCENT_MIN_HEIGHT_HIGH_M"), Double(PyroTriggerRule.ascentMinHeightHighM))
        XCTAssertEqual(constant("PYRO_ASCENT_MIN_SPEED_UP_LOW_MPS"), Double(PyroTriggerRule.ascentMinClimbLowMps))
        XCTAssertEqual(constant("PYRO_ASCENT_MIN_SPEED_UP_HIGH_MPS"), Double(PyroTriggerRule.ascentMinClimbHighMps))
        XCTAssertEqual(constant("PYRO_TRIGGER_MAX_DELAY_S"), Double(PyroTriggerRule.maxDelaySeconds))
    }

    // MARK: - Text

    func testRangeAndHelpText() {
        XCTAssertEqual(PyroTriggerRule.rangeText(mode: 2, unitSystem: .metric), "The rocket accepts 0 to 60 s.")
        XCTAssertEqual(PyroTriggerRule.rangeText(mode: 3, unitSystem: .imperial), "The rocket accepts 0 to 60 s.")
        XCTAssertEqual(PyroTriggerRule.tiltRangeText, "The rocket accepts 1 to 45\u{00B0}.")
        // The since-launch range starts at the tilt when it fires as entered;
        // 1 while that is not a number (and never under 1).
        XCTAssertEqual(PyroTriggerRule.tiltEverRangeText(whenItFires: 20), "The rocket accepts 20 to 90\u{00B0}.")
        XCTAssertEqual(PyroTriggerRule.tiltEverRangeText(whenItFires: 45), "The rocket accepts 45 to 90\u{00B0}.")
        XCTAssertEqual(PyroTriggerRule.tiltEverRangeText(whenItFires: nil), "The rocket accepts 1 to 90\u{00B0}.")
        XCTAssertEqual(PyroTriggerRule.tiltEverRangeText(whenItFires: 0), "The rocket accepts 1 to 90\u{00B0}.")
        XCTAssertEqual(PyroTriggerRule.tiltEverRangeText(whenItFires: PyroTriggerRule.tiltToSend(text: "abc")),
                       "The rocket accepts 1 to 90\u{00B0}.")
        // No numbers: the rows above it state them, so it cannot disagree.
        XCTAssertEqual(PyroTriggerRule.ascentHelpText,
                       "Fires only before apogee, and only if the rocket stays within every limit above.")
        XCTAssertNil(PyroTriggerRule.ascentHelpText.rangeOfCharacter(from: .decimalDigits))
    }

    /// Both numbers each caption shows are themselves accepted: the low end
    /// rounded up, the high end down, in the display unit.
    func testMinHeightAndClimbRangeText() {
        XCTAssertEqual(PyroTriggerRule.minHeightRangeText(unitSystem: .imperial),
                       "The rocket accepts 10 to 32808 ft.")
        XCTAssertEqual(PyroTriggerRule.minHeightRangeText(unitSystem: .metric),
                       "The rocket accepts 3 to 10000 m.")
        XCTAssertEqual(PyroTriggerRule.minClimbRangeText(unitSystem: .imperial),
                       "The rocket accepts 10 to 3280 ft/s.")
        XCTAssertEqual(PyroTriggerRule.minClimbRangeText(unitSystem: .metric),
                       "The rocket accepts 3 to 1000 m/s.")
        XCTAssertTrue(PyroTriggerRule.acceptsMinHeight(Float(UnitFormatter.displayToMeters(10, system: .imperial))))
        XCTAssertTrue(PyroTriggerRule.acceptsMinHeight(Float(UnitFormatter.displayToMeters(32808, system: .imperial))))
        XCTAssertTrue(PyroTriggerRule.acceptsMinClimb(Float(UnitFormatter.displayToMps(10, system: .imperial))))
        XCTAssertTrue(PyroTriggerRule.acceptsMinClimb(Float(UnitFormatter.displayToMps(3280, system: .imperial))))
        // the placeholders, from the defaults
        XCTAssertEqual(PyroTriggerRule.minHeightText(15, unitSystem: .imperial), "49")
        XCTAssertEqual(PyroTriggerRule.minHeightText(15, unitSystem: .metric), "15")
        XCTAssertEqual(PyroTriggerRule.minClimbText(15, unitSystem: .imperial), "49")
        XCTAssertEqual(PyroTriggerRule.minClimbText(15, unitSystem: .metric), "15")
    }

    /// 15 m shows as "49" ft; left as loaded it keeps 15 m, not 14.94.
    func testMinHeightAndClimbToSend_TextLeftAsLoadedKeepsTheStoredValue() {
        XCTAssertEqual(PyroTriggerRule.minHeightToSend(text: "49", unitSystem: .imperial,
                                                       loadedText: "49", loadedValue: 15), 15)
        XCTAssertEqual(PyroTriggerRule.minClimbToSend(text: "49", unitSystem: .imperial,
                                                      loadedText: "49", loadedValue: 15), 15)
        // changed text is converted from the display unit
        XCTAssertEqual(PyroTriggerRule.minHeightToSend(text: "100", unitSystem: .imperial,
                                                       loadedText: "49", loadedValue: 15)!, 30.48, accuracy: 0.001)
        XCTAssertEqual(PyroTriggerRule.minClimbToSend(text: "20,5", unitSystem: .metric,
                                                      loadedText: "15", loadedValue: 15), 20.5)
        // out of range is returned as entered (the caption turns red)
        XCTAssertEqual(PyroTriggerRule.minHeightToSend(text: "0", unitSystem: .metric,
                                                       loadedText: "15", loadedValue: 15), 0)
        // not a number: nil, the stored one stays
        for t in ["", "abc", "nan", "inf"] {
            XCTAssertNil(PyroTriggerRule.minHeightToSend(text: t, unitSystem: .metric,
                                                         loadedText: "15", loadedValue: 15), t)
            XCTAssertNil(PyroTriggerRule.minClimbToSend(text: t, unitSystem: .imperial,
                                                        loadedText: "49", loadedValue: 15), t)
        }
    }

    /// The tiles show an ascent channel's own trigger, never a deployment's.
    func testTriggerDescription() {
        XCTAssertEqual(PyroTriggerRule.triggerDescription(mode: 3, value: 1.25, unitSystem: .metric),
                       "1.25s after burnout")
        XCTAssertEqual(PyroTriggerRule.triggerDescription(mode: 2, value: 0.75, unitSystem: .imperial),
                       "0.75s after launch")
        XCTAssertEqual(PyroTriggerRule.triggerDescription(mode: 0, value: 1, unitSystem: .metric),
                       "1.0s after apogee")
        XCTAssertEqual(PyroTriggerRule.triggerDescription(mode: 1, value: 152.4, unitSystem: .imperial),
                       "500ft on descent")
    }

    // MARK: - The editors' parse

    func testAnAscentDelayIsSecondsInEitherUnitSystem() {
        XCTAssertEqual(PyroTriggerRule.valueToSend(text: "1.25", mode: 3, unitSystem: .imperial,
                                                   loadedText: "1.0", loadedMode: 0, loadedValue: 1), 1.25)
        XCTAssertEqual(PyroTriggerRule.valueToSend(text: "0,75", mode: 2, unitSystem: .imperial,
                                                   loadedText: "", loadedMode: 2, loadedValue: 0), 0.75)
    }

    func testTiltToSend() {
        XCTAssertEqual(PyroTriggerRule.tiltToSend(text: "25"), 25)
        XCTAssertEqual(PyroTriggerRule.tiltToSend(text: " 15 "), 15)
        XCTAssertEqual(PyroTriggerRule.tiltToSend(text: "20,4"), 20)
        XCTAssertEqual(PyroTriggerRule.tiltToSend(text: "44.6"), 45)
        // out of range is returned as entered (the caption turns red), held to a byte
        XCTAssertEqual(PyroTriggerRule.tiltToSend(text: "0"), 0)
        XCTAssertEqual(PyroTriggerRule.tiltToSend(text: "90"), 90)
        XCTAssertEqual(PyroTriggerRule.tiltToSend(text: "-5"), 0)
        XCTAssertEqual(PyroTriggerRule.tiltToSend(text: "1000"), 255)
        // not a number: the stored one stays
        for t in ["", "  ", "abc", "nan", "inf"] {
            XCTAssertNil(PyroTriggerRule.tiltToSend(text: t), t)
        }
    }

    // MARK: - cmd 34 on the wire

    /// Byte-for-byte against the C++ emitter's PyroConfigFrame.
    func testCmd34MatchesTheGoldenFixture() throws {
        let rel = "commands/cmd34_pyro_76.bin"
        let side = WireFixtures.sidecar(rel)
        let rows = try XCTUnwrap(side["channels"] as? [[String: Any]])
        XCTAssertEqual(rows.count, 4)
        // Delay until on the wire is the predicted tilt (0 = off) and the max
        // delay in ms; off, the editors' own values stand in (never sent).
        let channels: [PyroChannelConfig] = rows.map {
            let untilTilt = UInt8($0.int("until_tilt_deg"))
            return ($0.int("enabled") != 0, UInt8($0.int("mode")), $0.f32("value"),
                    UInt8($0.int("max_tilt_deg")), UInt8($0.int("max_tilt_ever_deg")),
                    $0.f32("min_height_m"), $0.f32("min_climb_mps"),
                    untilTilt != 0, untilTilt != 0 ? untilTilt : PyroTriggerRule.defaultUntilTiltDeg,
                    untilTilt != 0 ? Float($0.int("until_max_ms")) / 1000
                                   : PyroTriggerRule.defaultUntilMaxDelaySeconds)
        }
        // the fixture holds both ascent modes, with their own limits
        XCTAssertEqual(channels.map { $0.mode }, [0, 1, 3, 2])
        XCTAssertEqual(channels.map { $0.maxTiltDeg }, [20, 20, 25, 15])
        XCTAssertEqual(channels.map { $0.maxTiltEverDeg }, [60, 60, 60, 45])
        XCTAssertEqual(channels.map { $0.minHeightM }, [15, 15, 152.4, 30.5])
        XCTAssertEqual(channels.map { $0.minClimbMps }, [15, 15, 45.72, 20])
        // channel 3 (time after burnout, delay 1.25 s, tilt when it fires 25)
        // waits for a predicted 10 deg, up to 10 s; the rest have it off
        XCTAssertEqual(channels.map { $0.untilOn }, [false, false, true, false])
        XCTAssertEqual(channels[2].untilTiltDeg, 10)
        XCTAssertEqual(channels[2].untilMaxDelayS, 10)
        XCTAssertEqual(WireFixtures.data(rel).count, 77, "cmd byte + the 76-byte PyroConfigFrame")
        let rocket = makeRocket()
        var writes: [Data] = []
        rocket.commandTap = { cmd, payload in writes.append(Data([cmd]) + payload) }
        XCTAssertTrue(rocket.sendPyroConfig(channels: channels))
        XCTAssertEqual(writes, [WireFixtures.data(rel)])
    }

    func testTheAscentLimitsAreAppendedAt24() {
        let rocket = makeRocket()
        var sent: Data?
        rocket.commandTap = { _, payload in sent = payload }
        rocket.sendPyroConfig(channels: [(true, 0, 1, 7, 70, 1.5, 100, false, 10, 10),
                                         (false, 0, 0, 8, 80, 0, 0, false, 10, 10),
                                         (true, 2, 0.5, 9, 61, 15, 15, false, 10, 10),
                                         (false, 1, 150, 10, 0, 10000, 3, false, 10, 10)])
        guard let bytes = sent.map({ [UInt8]($0) }) else { return XCTFail("nothing sent") }
        XCTAssertEqual(bytes.count, 76)
        XCTAssertEqual(Array(bytes[64..<76]), [UInt8](repeating: 0, count: 12),
                       "delay until off on every channel: 0 and 0")
        XCTAssertEqual(Array(bytes[24..<28]), [7, 8, 9, 10],
                       "each channel's tilt when it fires, whatever its mode")
        XCTAssertEqual(Array(bytes[28..<32]), [70, 80, 61, 0],
                       "each channel's tilt since launch, whatever its mode")
        func f32(_ at: Int) -> Float {
            Float(bitPattern: UInt32(bytes[at]) | UInt32(bytes[at + 1]) << 8
                              | UInt32(bytes[at + 2]) << 16 | UInt32(bytes[at + 3]) << 24)
        }
        XCTAssertEqual([32, 36, 40, 44].map(f32), [1.5, 0, 15, 10000],
                       "each channel's min height, f32 LE meters, whatever its mode")
        XCTAssertEqual([48, 52, 56, 60].map(f32), [100, 0, 15, 3],
                       "each channel's min climb, f32 LE m/s, whatever its mode")
        XCTAssertEqual(Array(bytes[32..<36]), [0x00, 0x00, 0xC0, 0x3F], "1.5 little-endian")
        XCTAssertEqual(bytes[12], 1, "channel 3 enabled")
        XCTAssertEqual(bytes[13], 2, "channel 3 mode: time after launch")
    }

    func testARefusedTiltIsNotSent() {
        let rocket = makeRocket()
        var sent: [UInt8] = []
        rocket.commandTap = { cmd, _ in sent.append(cmd) }
        let rest: [PyroChannelConfig] = [(false, 0, 0, 20, 60, 15, 15, false, 10, 10),
                                         (false, 0, 0, 20, 60, 15, 15, false, 10, 10),
                                         (false, 0, 0, 20, 60, 15, 15, false, 10, 10)]
        XCTAssertFalse(rocket.sendPyroConfig(channels: [(true, 2, 1, 0, 60, 15, 15, false, 10, 10)] + rest))
        // a since-launch tilt under the tilt when it fires, 0, or over 90
        for ever: UInt8 in [19, 0, 91] {
            XCTAssertFalse(rocket.sendPyroConfig(channels: [(true, 3, 1, 20, ever, 15, 15, false, 10, 10)] + rest),
                           "\(ever)")
        }
        // a min height or climb outside its range, or 0
        for (h, c): (Float, Float) in [(0, 15), (15, 0), (2.9, 15), (15, 1000.5), (.nan, 15)] {
            XCTAssertFalse(rocket.sendPyroConfig(channels: [(true, 2, 1, 20, 60, h, c, false, 10, 10)] + rest),
                           "\(h) \(c)")
        }
        XCTAssertEqual(sent, [])
    }

    /// The #1078 mirror carries the tilts with the rest (the OC's cache: no echo to wait for).
    func testTheMirrorCarriesTheTilt() {
        let rocket = makeRocket()
        feed(rocket, #"{"type":"config_pyro","p1e":false,"p1m":0,"p1v":1.0,"src":"oc"}"#)
        rocket.sendPyroConfig(channels: [(true, 3, 1.25, 25, 50, 30.5, 20, false, 10, 10),
                                         (false, 0, 0, 20, 60, 15, 15, false, 10, 10),
                                         (false, 0, 0, 20, 60, 15, 15, false, 10, 10),
                                         (false, 0, 0, 30, 70, 15, 15, false, 10, 10)])
        XCTAssertEqual(rocket.rocketConfig?.pyro1TriggerMode, 3)
        XCTAssertEqual(rocket.rocketConfig?.pyro1MaxTiltDeg, 25)
        XCTAssertEqual(rocket.rocketConfig?.pyro4MaxTiltDeg, 30)
        XCTAssertEqual(rocket.rocketConfig?.pyro1MaxTiltEverDeg, 50)
        XCTAssertEqual(rocket.rocketConfig?.pyro4MaxTiltEverDeg, 70)
        XCTAssertEqual(rocket.rocketConfig?.pyro1AscentMinHeightM, 30.5)
        XCTAssertEqual(rocket.rocketConfig?.pyro1AscentMinClimbMps, 20)
    }

    // MARK: - config_pyro readback

    func testPtIsReadForAnAscentChannelAndKeptWhenAbsent() {
        let rocket = makeRocket()
        feed(rocket, #"{"type":"config_pyro","p1e":true,"p1m":0,"p1v":2.5,"p3e":true,"p3m":3,"p3v":1.25,"p3t":25,"p4e":true,"p4m":2,"p4v":0.75,"p4t":15,"src":"fc","fnv":true}"#)
        let cfg = rocket.rocketConfig
        XCTAssertEqual(cfg?.pyro3TriggerMode, 3)
        XCTAssertEqual(cfg?.pyro3TriggerValue, 1.25)
        XCTAssertEqual(cfg?.pyro3MaxTiltDeg, 25)
        XCTAssertEqual(cfg?.pyro4MaxTiltDeg, 15)
        XCTAssertNil(cfg?.pyro1MaxTiltDeg, "a recovery channel's is not reported")
        XCTAssertNil(cfg?.pyro2MaxTiltDeg)

        // Channel 3 back to a recovery mode: no p3t, and the held value stays
        // (never reset to 0).
        feed(rocket, #"{"type":"config_pyro","p3e":true,"p3m":0,"p3v":2.0,"src":"fc","fnv":true}"#)
        XCTAssertEqual(rocket.rocketConfig?.pyro3TriggerMode, 0)
        XCTAssertEqual(rocket.rocketConfig?.pyro3MaxTiltDeg, 25)
        XCTAssertEqual(rocket.rocketConfig?.pyro4MaxTiltDeg, 15)
    }

    /// The ascent limits past the tilt when it fires ride their own frame,
    /// config_pyro_lim, per channel in an ascent mode.
    func testConfigPyroLimIsReadForAnAscentChannelAndKeptWhenAbsent() {
        let rocket = makeRocket()
        feed(rocket, #"{"type":"config_pyro","p1e":true,"p1m":0,"p1v":2.5,"p3e":true,"p3m":3,"p3v":1.25,"p3t":25,"p4e":true,"p4m":2,"p4v":0.75,"p4t":15,"src":"fc","fnv":true}"#)
        XCTAssertNil(rocket.rocketConfig?.pyro3MaxTiltEverDeg, "config_pyro does not carry it")
        XCTAssertNil(rocket.rocketConfig?.pyro3AscentMinHeightM)
        XCTAssertTrue(rocket.rocketConfig?.pyroAscentLimitsMissing == true)
        feed(rocket, #"{"type":"config_pyro_lim","p3te":55,"p3h":152.4,"p3c":45.7,"p4te":90,"p4h":30.5,"p4c":20.0,"src":"fc"}"#)
        let cfg = rocket.rocketConfig
        XCTAssertEqual(cfg?.pyro3MaxTiltEverDeg, 55)
        XCTAssertEqual(cfg?.pyro4MaxTiltEverDeg, 90)
        XCTAssertEqual(cfg?.pyro3AscentMinHeightM, 152.4)
        XCTAssertEqual(cfg?.pyro3AscentMinClimbMps, 45.7)
        XCTAssertEqual(cfg?.pyro4AscentMinHeightM, 30.5)
        XCTAssertEqual(cfg?.pyro4AscentMinClimbMps, 20)
        XCTAssertEqual(cfg?.pyro3MaxTiltDeg, 25, "p<n>t stays config_pyro's")
        XCTAssertEqual(cfg?.pyro3TriggerMode, 3, "config_pyro_lim leaves the rest alone")
        XCTAssertNil(cfg?.pyro1MaxTiltEverDeg, "a recovery channel's is not reported")
        XCTAssertNil(cfg?.pyro1AscentMinHeightM)
        XCTAssertNil(cfg?.pyro2AscentMinClimbMps)
        XCTAssertTrue(cfg?.pyroAscentLimitsMissing == false)

        // A config_pyro on its own does not clear them...
        feed(rocket, #"{"type":"config_pyro","p3e":true,"p3m":0,"p3v":2.0,"p4e":true,"p4m":2,"p4v":0.75,"p4t":15,"src":"fc","fnv":true}"#)
        XCTAssertEqual(rocket.rocketConfig?.pyro3MaxTiltEverDeg, 55)
        XCTAssertEqual(rocket.rocketConfig?.pyro3AscentMinHeightM, 152.4)
        XCTAssertEqual(rocket.rocketConfig?.pyro4AscentMinClimbMps, 20)
        // ...and the next config_pyro_lim refreshes what it carries; a key
        // absent keeps the value held.
        feed(rocket, #"{"type":"config_pyro_lim","p4te":80,"p4h":15.0,"p4c":15.0,"src":"oc"}"#)
        XCTAssertEqual(rocket.rocketConfig?.pyro4MaxTiltEverDeg, 80)
        XCTAssertEqual(rocket.rocketConfig?.pyro4AscentMinHeightM, 15)
        XCTAssertEqual(rocket.rocketConfig?.pyro4AscentMinClimbMps, 15)
        XCTAssertEqual(rocket.rocketConfig?.pyro3MaxTiltEverDeg, 55)
        XCTAssertEqual(rocket.rocketConfig?.pyro3AscentMinHeightM, 152.4)
        XCTAssertEqual(rocket.rocketConfig?.pyroSource, .flightComputer,
                       "config_pyro's source stands: config_pyro_lim does not set it")
    }

    /// config_pyro_lim is a config frame, never a telemetry frame.
    func testConfigPyroLimIsNotTelemetry() {
        let rocket = makeRocket()
        feed(rocket, #"{"type":"config_pyro_lim","p3te":60,"p3h":15.0,"p3c":15.0,"src":"fc"}"#)
        XCTAssertFalse(rocket.hasReceivedTelemetry)
        XCTAssertNil(rocket.lastTelemetryAt)
        XCTAssertEqual(rocket.rocketConfig?.pyro3MaxTiltEverDeg, 60)
    }

    /// Firmware from before config_pyro_lim sends p<n>t but nothing else.
    func testFirmwareFromBeforeConfigPyroLimReportsNone() {
        let rocket = makeRocket()
        feed(rocket, #"{"type":"config_pyro","p2e":true,"p2m":2,"p2v":0.5,"p2t":30,"src":"fc","fnv":true}"#)
        XCTAssertEqual(rocket.rocketConfig?.pyro2MaxTiltDeg, 30)
        XCTAssertNil(rocket.rocketConfig?.pyro2MaxTiltEverDeg, "not reported: nil, never a default")
        XCTAssertNil(rocket.rocketConfig?.pyro2AscentMinHeightM)
        XCTAssertNil(rocket.rocketConfig?.pyro2AscentMinClimbMps)
        // and the held channels take the stand-ins for them
        let held = rocket.rocketConfig?.pyroChannels { _ in (false, 0, 0, 20, 66, 21, 22, false, 10, 10) }
        XCTAssertEqual(held?[1].maxTiltDeg, 30)
        XCTAssertEqual(held?[1].maxTiltEverDeg, 66)
        XCTAssertEqual(held?[1].minHeightM, 21)
        XCTAssertEqual(held?[1].minClimbMps, 22)
        XCTAssertEqual(held?[1].mode, 2, "the mode is always the rocket's")
    }

    /// Firmware from before the ascent modes sends no p<n>t at all.
    func testOlderFirmwareReportsNoTilt() {
        let rocket = makeRocket()
        feed(rocket, #"{"type":"config_pyro","p1e":true,"p1m":0,"p1v":1.0,"p2e":true,"p2m":1,"p2v":150.0,"src":"fc","fnv":true}"#)
        XCTAssertNil(rocket.rocketConfig?.pyro1MaxTiltDeg)
        XCTAssertNil(rocket.rocketConfig?.pyro2MaxTiltDeg)
        XCTAssertNil(rocket.rocketConfig?.pyro1MaxTiltEverDeg)
        XCTAssertNil(rocket.rocketConfig?.pyro2MaxTiltEverDeg)
    }

    /// A re-sent `config` frame rebuilds RocketConfig; the ascent limits must survive it.
    func testAConfigRebuildKeepsTheTilt() {
        let rocket = makeRocket()
        feed(rocket, #"{"type":"config_pyro","p2e":true,"p2m":2,"p2v":0.5,"p2t":30,"src":"fc","fnv":true}"#)
        feed(rocket, #"{"type":"config_pyro_lim","p2te":75,"p2h":40.0,"p2c":25.5,"src":"fc"}"#)
        feed(rocket, #"{"type":"config","shz":333}"#)
        XCTAssertEqual(rocket.rocketConfig?.pyro2MaxTiltDeg, 30)
        XCTAssertEqual(rocket.rocketConfig?.pyro2MaxTiltEverDeg, 75)
        XCTAssertEqual(rocket.rocketConfig?.pyro2AscentMinHeightM, 40)
        XCTAssertEqual(rocket.rocketConfig?.pyro2AscentMinClimbMps, 25.5)
        XCTAssertEqual(rocket.rocketConfig?.pyro2TriggerMode, 2)
    }

    // MARK: - Adoption into the profile

    /// A readback that agrees with the profile's defaults on every pyro field.
    private func matchingPyroConfig(_ p: RocketProfile) -> RocketConfig {
        var c = RocketConfig()
        let ch = ActiveRocketSyncer.pyroChannels(p)
        c.pyro1Enabled = ch[0].enabled; c.pyro1TriggerMode = ch[0].mode; c.pyro1TriggerValue = ch[0].value
        c.pyro2Enabled = ch[1].enabled; c.pyro2TriggerMode = ch[1].mode; c.pyro2TriggerValue = ch[1].value
        c.pyro3Enabled = ch[2].enabled; c.pyro3TriggerMode = ch[2].mode; c.pyro3TriggerValue = ch[2].value
        c.pyro4Enabled = ch[3].enabled; c.pyro4TriggerMode = ch[3].mode; c.pyro4TriggerValue = ch[3].value
        return c
    }

    private func pyroLabels(_ labels: [String]) -> [String] {
        labels.filter { $0.hasPrefix("Pyro ") }
    }

    func testAReportedTiltIsAdoptedForAnAscentChannel() {
        var p = RocketProfile.makeDefault(name: "x")
        var cfg = matchingPyroConfig(p)
        cfg.pyro3Enabled = true; cfg.pyro3TriggerMode = 3; cfg.pyro3TriggerValue = 1.25
        cfg.pyro3MaxTiltDeg = 25
        XCTAssertEqual(pyroLabels(ActiveRocketSyncer.adopt(&p, from: cfg)), ["Pyro 3"])
        XCTAssertEqual(p.pyro3TriggerMode, 3)
        XCTAssertEqual(p.pyro3TriggerValue, 1.25)
        XCTAssertEqual(p.pyro3MaxTiltDeg, 25)
        XCTAssertEqual(pyroLabels(ActiveRocketSyncer.adopt(&p, from: cfg)), [], "idempotent")

        // A tilt-only difference names the channel.
        p.pyro3MaxTiltDeg = 30
        XCTAssertEqual(pyroLabels(ActiveRocketSyncer.adopt(&p, from: cfg)), ["Pyro 3"])
        XCTAssertEqual(p.pyro3MaxTiltDeg, 25)
    }

    func testAReportedSinceLaunchTiltIsAdoptedForAnAscentChannel() {
        var p = RocketProfile.makeDefault(name: "x")
        p.pyro3Enabled = true; p.pyro3TriggerMode = 3; p.pyro3TriggerValue = 1.25
        var cfg = matchingPyroConfig(p)
        cfg.pyro3MaxTiltDeg = p.pyro3MaxTiltDeg
        cfg.pyro3MaxTiltEverDeg = 45
        XCTAssertEqual(pyroLabels(ActiveRocketSyncer.adopt(&p, from: cfg)), ["Pyro 3"],
                       "a since-launch-only difference names the channel")
        XCTAssertEqual(p.pyro3MaxTiltEverDeg, 45)
        XCTAssertEqual(p.pyro3MaxTiltDeg, PyroTriggerRule.defaultMaxTiltDeg)
        XCTAssertEqual(pyroLabels(ActiveRocketSyncer.adopt(&p, from: cfg)), [], "idempotent")
    }

    /// Where the rocket does not report a since-launch tilt (a recovery
    /// channel, or firmware from before it that still reports p<n>t), the
    /// profile keeps its own.
    func testAnUnreportedSinceLaunchTiltIsLeftAlone() {
        var p = RocketProfile.makeDefault(name: "x")
        p.pyro1MaxTiltEverDeg = 70
        p.pyro2MaxTiltEverDeg = 80
        p.pyro2TriggerMode = 2; p.pyro2TriggerValue = 1
        var cfg = matchingPyroConfig(p)
        cfg.pyro1MaxTiltEverDeg = 30   // the cache holds one, but channel 1 is a recovery channel
        cfg.pyro2MaxTiltDeg = p.pyro2MaxTiltDeg   // ascent: the tilt when it fires reported...
        cfg.pyro2MaxTiltEverDeg = nil  // ...but not the one since launch
        XCTAssertEqual(pyroLabels(ActiveRocketSyncer.adopt(&p, from: cfg)), [])
        XCTAssertEqual(p.pyro1MaxTiltEverDeg, 70)
        XCTAssertEqual(p.pyro2MaxTiltEverDeg, 80)
        XCTAssertEqual(p.pyro3MaxTiltEverDeg, PyroTriggerRule.defaultMaxTiltEverDeg)
    }

    func testAReportedMinHeightAndClimbAreAdoptedForAnAscentChannel() {
        var p = RocketProfile.makeDefault(name: "x")
        p.pyro2Enabled = true; p.pyro2TriggerMode = 2; p.pyro2TriggerValue = 0.5
        var cfg = matchingPyroConfig(p)
        cfg.pyro2AscentMinHeightM = 30.5
        cfg.pyro2AscentMinClimbMps = 20
        XCTAssertEqual(pyroLabels(ActiveRocketSyncer.adopt(&p, from: cfg)), ["Pyro 2"])
        XCTAssertEqual(p.pyro2AscentMinHeightM, 30.5)
        XCTAssertEqual(p.pyro2AscentMinClimbMps, 20)
        XCTAssertEqual(pyroLabels(ActiveRocketSyncer.adopt(&p, from: cfg)), [], "idempotent")

        // They cross the wire to 0.1: 30.54 is the 30.5 reported.
        p.pyro2AscentMinHeightM = 30.54
        XCTAssertEqual(pyroLabels(ActiveRocketSyncer.adopt(&p, from: cfg)), [])
        // A climb-only difference names the channel.
        p.pyro2AscentMinClimbMps = 20.2
        XCTAssertEqual(pyroLabels(ActiveRocketSyncer.adopt(&p, from: cfg)), ["Pyro 2"])
        XCTAssertEqual(p.pyro2AscentMinClimbMps, 20)
    }

    /// Not reported (no config_pyro_lim), or a recovery channel: the profile keeps its own.
    func testAnUnreportedMinHeightAndClimbAreLeftAlone() {
        var p = RocketProfile.makeDefault(name: "x")
        p.pyro1AscentMinHeightM = 40; p.pyro1AscentMinClimbMps = 41
        p.pyro2AscentMinHeightM = 50; p.pyro2AscentMinClimbMps = 51
        p.pyro2TriggerMode = 3; p.pyro2TriggerValue = 1
        var cfg = matchingPyroConfig(p)
        cfg.pyro1AscentMinHeightM = 15   // the cache holds them, but channel 1 is a recovery channel
        cfg.pyro1AscentMinClimbMps = 15
        cfg.pyro2AscentMinHeightM = nil  // ascent, not reported
        cfg.pyro2AscentMinClimbMps = nil
        XCTAssertEqual(pyroLabels(ActiveRocketSyncer.adopt(&p, from: cfg)), [])
        XCTAssertEqual([p.pyro1AscentMinHeightM, p.pyro1AscentMinClimbMps], [40, 41])
        XCTAssertEqual([p.pyro2AscentMinHeightM, p.pyro2AscentMinClimbMps], [50, 51])
    }

    /// Where the rocket does not report a lockout (a recovery channel, older
    /// firmware, or an ascent channel without the key), the profile keeps its own.
    func testAnUnreportedTiltIsLeftAlone() {
        var p = RocketProfile.makeDefault(name: "x")
        p.pyro1MaxTiltDeg = 33
        p.pyro2MaxTiltDeg = 34
        p.pyro2TriggerMode = 2; p.pyro2TriggerValue = 1
        var cfg = matchingPyroConfig(p)
        cfg.pyro1MaxTiltDeg = 20   // the cache holds one, but channel 1 is a recovery channel
        cfg.pyro2MaxTiltDeg = nil  // ascent, not reported
        XCTAssertEqual(pyroLabels(ActiveRocketSyncer.adopt(&p, from: cfg)), [])
        XCTAssertEqual(p.pyro1MaxTiltDeg, 33)
        XCTAssertEqual(p.pyro2MaxTiltDeg, 34)
        XCTAssertEqual(p.pyro3MaxTiltDeg, PyroTriggerRule.defaultMaxTiltDeg)
    }

    /// An ascent delay crosses the wire to 0.01 s, so 0.75 and 0.8 differ.
    func testAnAscentDelayComparesToTwoDecimals() {
        var p = RocketProfile.makeDefault(name: "x")
        p.pyro1Enabled = true; p.pyro1TriggerMode = 2; p.pyro1TriggerValue = 0.8
        var cfg = matchingPyroConfig(p)
        cfg.pyro1TriggerValue = 0.75
        cfg.pyro1MaxTiltDeg = p.pyro1MaxTiltDeg
        XCTAssertEqual(pyroLabels(ActiveRocketSyncer.adopt(&p, from: cfg)), ["Pyro 1"])
        XCTAssertEqual(p.pyro1TriggerValue, 0.75)
        // and 0.754 is the 0.75 on the wire
        p.pyro1TriggerValue = 0.754
        XCTAssertEqual(pyroLabels(ActiveRocketSyncer.adopt(&p, from: cfg)), [])
    }

    func testThePyroGroupCoversTheTilt() {
        let old = RocketProfile.makeDefault(name: "x")
        var new = old
        new.pyro4MaxTiltDeg = 40
        XCTAssertEqual(ConfigGroup.changed(from: old, to: new), [.pyro])
        var probe = old
        ConfigGroup.pyro.copy(from: new, into: &probe)
        XCTAssertEqual(probe.pyro4MaxTiltDeg, 40)

        var newEver = old
        newEver.pyro2MaxTiltEverDeg = 75
        newEver.pyro3AscentMinHeightM = 100
        newEver.pyro4AscentMinClimbMps = 30
        XCTAssertEqual(ConfigGroup.changed(from: old, to: newEver), [.pyro])
        var probeEver = old
        ConfigGroup.pyro.copy(from: newEver, into: &probeEver)
        XCTAssertEqual(probeEver.pyro2MaxTiltEverDeg, 75)
        XCTAssertEqual(probeEver.pyro3AscentMinHeightM, 100)
        XCTAssertEqual(probeEver.pyro4AscentMinClimbMps, 30)
    }

    // MARK: - Profile

    func testAProfileFromBeforeTheSettingLoadsWithTheDefault() throws {
        let old = #"{"name":"Old","pyro1Enabled":true,"pyro1TriggerMode":0,"pyro1TriggerValue":1.5}"#
            .data(using: .utf8)!
        let p = try JSONDecoder().decode(RocketProfile.self, from: old)
        XCTAssertEqual(p.pyro1TriggerValue, 1.5)
        XCTAssertEqual([p.pyro1MaxTiltDeg, p.pyro2MaxTiltDeg, p.pyro3MaxTiltDeg, p.pyro4MaxTiltDeg],
                       [20, 20, 20, 20])
        XCTAssertEqual(PyroTriggerRule.defaultMaxTiltDeg, 20)
        XCTAssertEqual([p.pyro1MaxTiltEverDeg, p.pyro2MaxTiltEverDeg, p.pyro3MaxTiltEverDeg,
                        p.pyro4MaxTiltEverDeg], [60, 60, 60, 60])
        XCTAssertEqual([p.pyro1AscentMinHeightM, p.pyro2AscentMinHeightM, p.pyro3AscentMinHeightM,
                        p.pyro4AscentMinHeightM], [15, 15, 15, 15])
        XCTAssertEqual([p.pyro1AscentMinClimbMps, p.pyro2AscentMinClimbMps, p.pyro3AscentMinClimbMps,
                        p.pyro4AscentMinClimbMps], [15, 15, 15, 15])
    }

    /// A profile saved with the one tilt (before the since-launch tilt and
    /// the height and climb settings) keeps that tilt as the tilt when it
    /// fires, loads the since-launch tilt as 60 and the height and climb as
    /// 15 m and 15 m/s.
    func testAProfileFromBeforeTheSinceLaunchTiltLoadsWith60() throws {
        let old = #"{"name":"Old","pyro3Enabled":true,"pyro3TriggerMode":3,"pyro3TriggerValue":1.25,"pyro3MaxTiltDeg":25}"#
            .data(using: .utf8)!
        let p = try JSONDecoder().decode(RocketProfile.self, from: old)
        XCTAssertEqual(p.pyro3MaxTiltDeg, 25)
        XCTAssertEqual([p.pyro1MaxTiltEverDeg, p.pyro2MaxTiltEverDeg, p.pyro3MaxTiltEverDeg,
                        p.pyro4MaxTiltEverDeg], [60, 60, 60, 60])
        XCTAssertEqual(p.pyro3AscentMinHeightM, 15)
        XCTAssertEqual(p.pyro3AscentMinClimbMps, 15)
        XCTAssertNil(PyroTriggerRule.firstRefused(ActiveRocketSyncer.pyroChannels(p)),
                     "it passes as loaded")
    }

    func testTheTiltRoundTrips() throws {
        var p = RocketProfile.makeDefault(name: "x")
        p.pyro2MaxTiltDeg = 12
        p.pyro3MaxTiltDeg = 45
        p.pyro2MaxTiltEverDeg = 30
        p.pyro4MaxTiltEverDeg = 90
        p.pyro1AscentMinHeightM = 152.4
        p.pyro4AscentMinClimbMps = 45.72
        let back = try JSONDecoder().decode(RocketProfile.self, from: JSONEncoder().encode(p))
        XCTAssertEqual(back.pyro2MaxTiltDeg, 12)
        XCTAssertEqual(back.pyro3MaxTiltDeg, 45)
        XCTAssertEqual(ActiveRocketSyncer.pyroChannels(back).map { $0.maxTiltDeg }, [20, 12, 45, 20])
        XCTAssertEqual(ActiveRocketSyncer.pyroChannels(back).map { $0.maxTiltEverDeg }, [60, 30, 60, 90])
        XCTAssertEqual(ActiveRocketSyncer.pyroChannels(back).map { $0.minHeightM }, [152.4, 15, 15, 15])
        XCTAssertEqual(ActiveRocketSyncer.pyroChannels(back).map { $0.minClimbMps }, [15, 15, 15, 45.72])
    }

    // MARK: - Connect burst, end to end

    private static let configFrame =
        #"{"type":"config","sb1":0,"shz":333,"smn":1000,"smx":2000,"kp":0.1200,"ki":0.0100,"kd":0.0000,"pmn":-20.0,"pmx":20.0,"sen":true,"gs":true,"ac":false,"rdly":0,"rcap":60.0,"kpang":2.00,"iwind":200.0,"ge":false,"camt":2,"irate":0}"#
    private static let identityFrame =
        #"{"type":"config_identity","uid":"boardA","un":"GTV","nid":5,"rid":1,"dt":"R","fw":"test"}"#

    /// The connect burst (config, config_pyro, then config_pyro_lim when
    /// given, then config_identity), then `lateFrames` after the connect-time
    /// adoption has run.
    private func connect(pyroFrame: String, limFrame: String? = nil,
                         lateFrames: [String] = []) -> RocketProfile? {
        let syncer = ActiveRocketSyncer()
        let store = RocketProfileStore(directory: tempDir, defaults: defaults)
        let mine = store.add(name: "GTV")
        store.update(mine.id) {
            $0.lastUsedUnitID = "boardA"
            $0.pyro3MaxTiltDeg = 30
            $0.pyro4MaxTiltDeg = 35
            $0.pyro3MaxTiltEverDeg = 70
            $0.pyro4MaxTiltEverDeg = 75
            $0.pyro3AscentMinHeightM = 20
            $0.pyro4AscentMinHeightM = 21
            $0.pyro3AscentMinClimbMps = 25
            $0.pyro4AscentMinClimbMps = 26
        }
        store.setActive(mine.id)

        let rocket = makeRocket()
        syncer.attach(device: rocket, store: store)
        feed(rocket, Self.configFrame)
        feed(rocket, pyroFrame)
        if let limFrame { feed(rocket, limFrame) }
        feed(rocket, Self.identityFrame)
        settleMainQueue()
        for frame in lateFrames { feed(rocket, frame) }
        if !lateFrames.isEmpty { settleMainQueue() }
        withExtendedLifetime(syncer) {}
        return store.activeProfile
    }

    private static let ascentChannel3 =
        #"{"type":"config_pyro","p1e":false,"p1m":0,"p1v":1.0,"p2e":false,"p2m":0,"p2v":100.0,"p3e":true,"p3m":3,"p3v":1.25,"p3t":25,"p4e":false,"p4m":0,"p4v":0.0,"src":"fc","fnv":true}"#

    func testTheRocketsAscentChannelIsAdoptedOnConnect() {
        let p = connect(pyroFrame: Self.ascentChannel3)
        XCTAssertEqual(p?.pyro3Enabled, true)
        XCTAssertEqual(p?.pyro3TriggerMode, 3)
        XCTAssertEqual(p?.pyro3TriggerValue, 1.25)
        XCTAssertEqual(p?.pyro3MaxTiltDeg, 25)
        XCTAssertEqual(p?.pyro4MaxTiltDeg, 35, "not reported: the profile's own")
        XCTAssertEqual(p?.pyro3MaxTiltEverDeg, 70, "no config_pyro_lim (older firmware): the profile's own")
        XCTAssertEqual(p?.pyro3AscentMinHeightM, 20)
        XCTAssertEqual(p?.pyro3AscentMinClimbMps, 25)
    }

    func testTheRocketsAscentLimitsAreAdoptedOnConnect() {
        let p = connect(pyroFrame: Self.ascentChannel3,
                        limFrame: #"{"type":"config_pyro_lim","p3te":50,"p3h":30.5,"p3c":18.0,"src":"fc"}"#)
        XCTAssertEqual(p?.pyro3MaxTiltDeg, 25)
        XCTAssertEqual(p?.pyro3MaxTiltEverDeg, 50)
        XCTAssertEqual(p?.pyro3AscentMinHeightM, 30.5)
        XCTAssertEqual(p?.pyro3AscentMinClimbMps, 18)
        XCTAssertEqual(p?.pyro4MaxTiltEverDeg, 75, "channel 4 is a recovery channel: the profile's own")
        XCTAssertEqual(p?.pyro4AscentMinHeightM, 21)
        XCTAssertEqual(p?.pyro4AscentMinClimbMps, 26)
    }

    /// config_pyro_lim landing after the connect-time adoption is adopted
    /// when it lands, on its own.
    func testALateConfigPyroLimIsAdopted() {
        let p = connect(pyroFrame: Self.ascentChannel3,
                        lateFrames: [#"{"type":"config_pyro_lim","p3te":45,"p3h":100.0,"p3c":40.0,"src":"fc"}"#])
        XCTAssertEqual(p?.pyro3MaxTiltDeg, 25)
        XCTAssertEqual(p?.pyro3MaxTiltEverDeg, 45)
        XCTAssertEqual(p?.pyro3AscentMinHeightM, 100)
        XCTAssertEqual(p?.pyro3AscentMinClimbMps, 40)
        XCTAssertEqual(p?.pyro4AscentMinHeightM, 21)
    }

    func testOlderFirmwareLeavesTheProfilesTiltAlone() {
        let p = connect(pyroFrame: #"{"type":"config_pyro","p1e":false,"p1m":0,"p1v":1.0,"p2e":false,"p2m":0,"p2v":100.0,"p3e":true,"p3m":0,"p3v":2.0,"p4e":false,"p4m":0,"p4v":0.0,"src":"fc","fnv":true}"#)
        XCTAssertEqual(p?.pyro3TriggerValue, 2.0)
        XCTAssertEqual(p?.pyro3MaxTiltDeg, 30)
        XCTAssertEqual(p?.pyro4MaxTiltDeg, 35)
        XCTAssertEqual(p?.pyro3MaxTiltEverDeg, 70)
        XCTAssertEqual(p?.pyro4MaxTiltEverDeg, 75)
        XCTAssertEqual(p?.pyro3AscentMinHeightM, 20)
        XCTAssertEqual(p?.pyro3AscentMinClimbMps, 25)
    }

    // MARK: - Not a deployment

    /// The landing predictor's main is the highest ALTITUDE channel; an
    /// ascent channel's value is seconds, never a main altitude.
    func testAnAscentChannelIsNotAMain() {
        var p = RocketProfile.makeDefault(name: "x")
        p.pyro1Enabled = true; p.pyro1TriggerMode = 2; p.pyro1TriggerValue = 45
        p.pyro2Enabled = true; p.pyro2TriggerMode = 3; p.pyro2TriggerValue = 50
        XCTAssertNil(RecoveryProfile(p).pyroMainAglM)
        p.pyro3Enabled = true; p.pyro3TriggerMode = 1; p.pyro3TriggerValue = 150
        XCTAssertEqual(RecoveryProfile(p).pyroMainAglM, 150)
    }

    func testTheFlightSummaryNamesTheAscentModes() {
        XCTAssertEqual(PyroChannelSettings(enabled: true, mode: 2, value: 0.75).trigger_mode, "time_after_launch")
        XCTAssertEqual(PyroChannelSettings(enabled: true, mode: 3, value: 1.25).trigger_mode, "time_after_burnout")
        XCTAssertEqual(PyroChannelSettings(enabled: true, mode: 0, value: 1).trigger_mode, "time_after_apogee")
        XCTAssertEqual(PyroChannelSettings(enabled: true, mode: 1, value: 150).trigger_mode, "altitude_on_descent")
    }
}
