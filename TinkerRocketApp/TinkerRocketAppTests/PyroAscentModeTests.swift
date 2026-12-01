import XCTest
@testable import TinkerRocketApp

/// Staging / air start: pyro trigger modes 2 (time after launch) and 3 (time
/// after burnout), and each channel's tilt lockout. The rule mirrors firmware
/// PyroConfigGate.h; cmd 34 becomes the 28-byte PyroConfigFrame (the tilt
/// lockouts appended at offset 24); the config_pyro readback carries
/// "p<n>t" for an ascent channel.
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

    func testAscentDelay_ZeroTo60SecondsWithATiltOf1To45() {
        for mode in [PyroTriggerRule.modeTimeAfterLaunch, PyroTriggerRule.modeTimeAfterBurnout] {
            for v: Float in [0, -0.0, 0.75, 1.25, 59.99, 60] {
                XCTAssertTrue(PyroTriggerRule.accepts(mode: mode, value: v, maxTiltDeg: 20), "\(mode) \(v)")
            }
            for v: Float in [-0.001, -1, 60.001, 61, 120, 750, .nan, .infinity, -.infinity] {
                XCTAssertFalse(PyroTriggerRule.accepts(mode: mode, value: v, maxTiltDeg: 20), "\(mode) \(v)")
            }
            for t: UInt8 in [1, 2, 20, 44, 45] {
                XCTAssertTrue(PyroTriggerRule.accepts(mode: mode, value: 1, maxTiltDeg: t), "\(mode) \(t)")
            }
            // 0 is the "not set" an older app's frame carries
            for t: UInt8 in [0, 46, 90, 255] {
                XCTAssertFalse(PyroTriggerRule.accepts(mode: mode, value: 1, maxTiltDeg: t), "\(mode) \(t)")
            }
            // a caller with no tilt to give refuses an ascent channel, as the firmware's default does
            XCTAssertFalse(PyroTriggerRule.accepts(mode: mode, value: 1))
        }
    }

    func testARecoveryChannelIgnoresItsTilt() {
        for t: UInt8 in [0, 20, 46, 255] {
            XCTAssertTrue(PyroTriggerRule.accepts(mode: 0, value: 1, maxTiltDeg: t))
            XCTAssertTrue(PyroTriggerRule.accepts(mode: 1, value: 150, maxTiltDeg: t))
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
        let good: [PyroChannelConfig] = [(true, 0, 2.5, 20), (true, 1, 150, 20),
                                         (true, 3, 1.25, 25), (true, 2, 0.75, 15)]
        XCTAssertNil(PyroTriggerRule.firstRefused(good))
        var bad = good
        bad[3].maxTiltDeg = 0
        XCTAssertEqual(PyroTriggerRule.firstRefused(bad), 4)
        bad[2].maxTiltDeg = 46
        XCTAssertEqual(PyroTriggerRule.firstRefused(bad), 3)
        // a recovery channel's tilt is never read
        var recovery = good
        recovery[0].maxTiltDeg = 0
        recovery[1].maxTiltDeg = 200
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
        XCTAssertEqual(constant("PYRO_ASCENT_MIN_HEIGHT_M"), Double(PyroTriggerRule.ascentMinHeightMeters))
        XCTAssertEqual(constant("PYRO_ASCENT_MIN_SPEED_UP_MPS"), Double(PyroTriggerRule.ascentMinClimbMps))
        XCTAssertEqual(constant("PYRO_TRIGGER_MAX_DELAY_S"), Double(PyroTriggerRule.maxDelaySeconds))
    }

    // MARK: - Text

    func testRangeAndHelpText() {
        XCTAssertEqual(PyroTriggerRule.rangeText(mode: 2, unitSystem: .metric), "The rocket accepts 0 to 60 s.")
        XCTAssertEqual(PyroTriggerRule.rangeText(mode: 3, unitSystem: .imperial), "The rocket accepts 0 to 60 s.")
        XCTAssertEqual(PyroTriggerRule.tiltRangeText, "The rocket accepts 1 to 45\u{00B0}.")
        XCTAssertEqual(PyroTriggerRule.ascentHelpText(unitSystem: .metric),
                       "Staging / air start. Fires only before apogee, and only if the rocket is at least "
                       + "15 m above the pad and climbing at 15 m/s or more when the delay runs out. If the "
                       + "nose tilts more than the max tilt from vertical at any time after launch, this "
                       + "channel will not fire this flight.")
        let imperial = PyroTriggerRule.ascentHelpText(unitSystem: .imperial)
        XCTAssertTrue(imperial.contains("at least 49 ft above the pad and climbing at 49 ft/s or more"),
                      imperial)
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
        let rel = "commands/cmd34_pyro_28.bin"
        let side = WireFixtures.sidecar(rel)
        let rows = try XCTUnwrap(side["channels"] as? [[String: Any]])
        XCTAssertEqual(rows.count, 4)
        let channels: [PyroChannelConfig] = rows.map {
            ($0.int("enabled") != 0, UInt8($0.int("mode")), $0.f32("value"), UInt8($0.int("max_tilt_deg")))
        }
        // the fixture holds both ascent modes, with their own tilt lockouts
        XCTAssertEqual(channels.map { $0.mode }, [0, 1, 3, 2])
        XCTAssertEqual(channels.map { $0.maxTiltDeg }, [20, 20, 25, 15])
        let rocket = makeRocket()
        var writes: [Data] = []
        rocket.commandTap = { cmd, payload in writes.append(Data([cmd]) + payload) }
        XCTAssertTrue(rocket.sendPyroConfig(channels: channels))
        XCTAssertEqual(writes, [WireFixtures.data(rel)])
    }

    func testTheTiltLockoutsAreAppendedAt24() {
        let rocket = makeRocket()
        var sent: Data?
        rocket.commandTap = { _, payload in sent = payload }
        rocket.sendPyroConfig(channels: [(true, 0, 1, 7), (false, 0, 0, 8),
                                         (true, 2, 0.5, 9), (false, 1, 150, 10)])
        guard let bytes = sent.map({ [UInt8]($0) }) else { return XCTFail("nothing sent") }
        XCTAssertEqual(bytes.count, 28)
        XCTAssertEqual(Array(bytes[24...]), [7, 8, 9, 10], "each channel's lockout, whatever its mode")
        XCTAssertEqual(bytes[12], 1, "channel 3 enabled")
        XCTAssertEqual(bytes[13], 2, "channel 3 mode: time after launch")
    }

    func testARefusedTiltIsNotSent() {
        let rocket = makeRocket()
        var sent: [UInt8] = []
        rocket.commandTap = { cmd, _ in sent.append(cmd) }
        XCTAssertFalse(rocket.sendPyroConfig(channels: [(true, 2, 1, 0), (false, 0, 0, 20),
                                                        (false, 0, 0, 20), (false, 0, 0, 20)]))
        XCTAssertEqual(sent, [])
    }

    /// The #1078 mirror carries the lockouts with the rest (the OC's cache: no echo to wait for).
    func testTheMirrorCarriesTheTilt() {
        let rocket = makeRocket()
        feed(rocket, #"{"type":"config_pyro","p1e":false,"p1m":0,"p1v":1.0,"src":"oc"}"#)
        rocket.sendPyroConfig(channels: [(true, 3, 1.25, 25), (false, 0, 0, 20),
                                         (false, 0, 0, 20), (false, 0, 0, 30)])
        XCTAssertEqual(rocket.rocketConfig?.pyro1TriggerMode, 3)
        XCTAssertEqual(rocket.rocketConfig?.pyro1MaxTiltDeg, 25)
        XCTAssertEqual(rocket.rocketConfig?.pyro4MaxTiltDeg, 30)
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

    /// Firmware from before the ascent modes sends no p<n>t at all.
    func testOlderFirmwareReportsNoTilt() {
        let rocket = makeRocket()
        feed(rocket, #"{"type":"config_pyro","p1e":true,"p1m":0,"p1v":1.0,"p2e":true,"p2m":1,"p2v":150.0,"src":"fc","fnv":true}"#)
        XCTAssertNil(rocket.rocketConfig?.pyro1MaxTiltDeg)
        XCTAssertNil(rocket.rocketConfig?.pyro2MaxTiltDeg)
    }

    /// A re-sent `config` frame rebuilds RocketConfig; the lockouts must survive it.
    func testAConfigRebuildKeepsTheTilt() {
        let rocket = makeRocket()
        feed(rocket, #"{"type":"config_pyro","p2e":true,"p2m":2,"p2v":0.5,"p2t":30,"src":"fc","fnv":true}"#)
        feed(rocket, #"{"type":"config","shz":333}"#)
        XCTAssertEqual(rocket.rocketConfig?.pyro2MaxTiltDeg, 30)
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
    }

    func testTheTiltRoundTrips() throws {
        var p = RocketProfile.makeDefault(name: "x")
        p.pyro2MaxTiltDeg = 12
        p.pyro3MaxTiltDeg = 45
        let back = try JSONDecoder().decode(RocketProfile.self, from: JSONEncoder().encode(p))
        XCTAssertEqual(back.pyro2MaxTiltDeg, 12)
        XCTAssertEqual(back.pyro3MaxTiltDeg, 45)
        XCTAssertEqual(ActiveRocketSyncer.pyroChannels(back).map { $0.maxTiltDeg }, [20, 12, 45, 20])
    }

    // MARK: - Connect burst, end to end

    private static let configFrame =
        #"{"type":"config","sb1":0,"shz":333,"smn":1000,"smx":2000,"kp":0.1200,"ki":0.0100,"kd":0.0000,"pmn":-20.0,"pmx":20.0,"sen":true,"gs":true,"ac":false,"rdly":0,"rcap":60.0,"kpang":2.00,"iwind":200.0,"ge":false,"camt":2,"irate":0}"#
    private static let identityFrame =
        #"{"type":"config_identity","uid":"boardA","un":"GTV","nid":5,"rid":1,"dt":"R","fw":"test"}"#

    private func connect(pyroFrame: String) -> RocketProfile? {
        let syncer = ActiveRocketSyncer()
        let store = RocketProfileStore(directory: tempDir, defaults: defaults)
        let mine = store.add(name: "GTV")
        store.update(mine.id) {
            $0.lastUsedUnitID = "boardA"
            $0.pyro3MaxTiltDeg = 30
            $0.pyro4MaxTiltDeg = 35
        }
        store.setActive(mine.id)

        let rocket = makeRocket()
        syncer.attach(device: rocket, store: store)
        feed(rocket, Self.configFrame)
        feed(rocket, pyroFrame)
        feed(rocket, Self.identityFrame)
        settleMainQueue()
        return store.activeProfile
    }

    func testTheRocketsAscentChannelIsAdoptedOnConnect() {
        let p = connect(pyroFrame: #"{"type":"config_pyro","p1e":false,"p1m":0,"p1v":1.0,"p2e":false,"p2m":0,"p2v":100.0,"p3e":true,"p3m":3,"p3v":1.25,"p3t":25,"p4e":false,"p4m":0,"p4v":0.0,"src":"fc","fnv":true}"#)
        XCTAssertEqual(p?.pyro3Enabled, true)
        XCTAssertEqual(p?.pyro3TriggerMode, 3)
        XCTAssertEqual(p?.pyro3TriggerValue, 1.25)
        XCTAssertEqual(p?.pyro3MaxTiltDeg, 25)
        XCTAssertEqual(p?.pyro4MaxTiltDeg, 35, "not reported: the profile's own")
    }

    func testOlderFirmwareLeavesTheProfilesTiltAlone() {
        let p = connect(pyroFrame: #"{"type":"config_pyro","p1e":false,"p1m":0,"p1v":1.0,"p2e":false,"p2m":0,"p2v":100.0,"p3e":true,"p3m":0,"p3v":2.0,"p4e":false,"p4m":0,"p4v":0.0,"src":"fc","fnv":true}"#)
        XCTAssertEqual(p?.pyro3TriggerValue, 2.0)
        XCTAssertEqual(p?.pyro3MaxTiltDeg, 30)
        XCTAssertEqual(p?.pyro4MaxTiltDeg, 35)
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
