import XCTest
@testable import TinkerRocketApp

/// Staging / air start: an ascent channel's "Delay until predicted tilt"
/// (owner, 2026-12-06). With it on, the channel's delay is the earliest it
/// fires; from then it waits until the tilt the rocket predicts 3 s ahead
/// reaches the predicted tilt, or until the max delay, whichever comes first.
/// The rule mirrors firmware PyroConfigGate.h (PYRO_CFG_REJ_UNTIL_TILT,
/// PYRO_CFG_REJ_UNTIL_MAX); cmd 34 carries it at offsets 64 (u8 tilt, 0 = off)
/// and 68 (u16 LE ms); config_pyro_lim reports it as "p<n>ut" and "p<n>um".
@MainActor
final class PyroDelayUntilTests: XCTestCase {

    private func makeRocket() -> BLEDevice {
        let d = BLEDevice(peripheral: nil, name: "TR-R-Test")
        d.isConnected = true
        return d
    }

    private func feed(_ rocket: BLEDevice, _ json: String) {
        rocket.parseTelemetryData(json.data(using: .utf8))
    }

    /// An ascent channel (time after burnout, delay 1.25 s, tilt when it
    /// fires 25) with delay until as given.
    private func ascent(on: Bool = true, tilt: UInt8 = 10, max: Float = 10, delay: Float = 1.25,
                        whenItFires: UInt8 = 25, mode: UInt8 = 3,
                        enabled: Bool = true) -> PyroChannelConfig {
        (enabled, mode, delay, whenItFires, 60, 15, 15, on, tilt, max)
    }

    private let off: PyroChannelConfig = (false, 0, 0, 20, 60, 15, 15, false, 10, 10)

    private func accepts(_ ch: PyroChannelConfig) -> Bool { PyroTriggerRule.accepts(ch) }

    // MARK: - Constants

    func testTheConstants() {
        XCTAssertEqual(PyroTriggerRule.defaultUntilTiltDeg, 10)
        XCTAssertEqual(PyroTriggerRule.untilTiltLowDeg, 1)
        XCTAssertEqual(PyroTriggerRule.defaultUntilMaxDelaySeconds, 10)
        XCTAssertEqual(PyroTriggerRule.forecastSeconds, 3)
    }

    /// The low tilt and the forecast are the firmware's own.
    func testTheConstantsAreTheFirmwares() throws {
        let types = WireFixtures.root   // tests_cpp/fixtures/wire
            .deletingLastPathComponent().deletingLastPathComponent().deletingLastPathComponent()
            .appendingPathComponent("tinkerrocket-idf/components/TR_RocketComputerTypes")
        let gate = try String(contentsOf: types.appendingPathComponent("PyroConfigGate.h"), encoding: .utf8)
        let rct = try String(contentsOf: types.appendingPathComponent("RocketComputerTypes.h"), encoding: .utf8)
        func constant(_ name: String, in src: String) -> Double? {
            let pattern = "inline constexpr (?:float|uint8_t) \(name)\\s*=\\s*([0-9.]+)f?;"
            guard let re = try? NSRegularExpression(pattern: pattern),
                  let m = re.firstMatch(in: src, range: NSRange(src.startIndex..., in: src)),
                  let r = Range(m.range(at: 1), in: src) else { return nil }
            return Double(src[r])
        }
        XCTAssertEqual(constant("PYRO_ASCENT_UNTIL_TILT_LOW_DEG", in: gate), Double(PyroTriggerRule.untilTiltLowDeg))
        XCTAssertEqual(constant("PYRO_ASCENT_FORECAST_S", in: rct), Double(PyroTriggerRule.forecastSeconds))
    }

    // MARK: - The rule

    /// The predicted tilt: 1 to the channel's own tilt when it fires.
    func testThePredictedTilt_From1ToTheTiltWhenItFires() {
        for t: UInt8 in [1, 2, 10, 24, 25] {
            XCTAssertTrue(PyroTriggerRule.acceptsUntilTilt(t, whenItFires: 25), "\(t)")
            XCTAssertTrue(accepts(ascent(tilt: t)), "\(t)")
        }
        for t: UInt8 in [0, 26, 45, 90, 255] {
            XCTAssertFalse(PyroTriggerRule.acceptsUntilTilt(t, whenItFires: 25), "\(t)")
            XCTAssertFalse(accepts(ascent(tilt: t)), "\(t)")
        }
        XCTAssertTrue(accepts(ascent(tilt: 45, whenItFires: 45)))
        XCTAssertTrue(accepts(ascent(tilt: 1, whenItFires: 1)))
        XCTAssertFalse(accepts(ascent(tilt: 2, whenItFires: 1)))
        // the default fits under the default tilt when it fires
        XCTAssertTrue(PyroTriggerRule.acceptsUntilTilt(PyroTriggerRule.defaultUntilTiltDeg,
                                                       whenItFires: PyroTriggerRule.defaultMaxTiltDeg))
    }

    /// The max delay: from the channel's delay to 60 s, in whole ms (lround).
    func testTheMaxDelay_FromTheDelayTo60Seconds() {
        for m: Float in [1.25, 1.2495, 10, 59.99, 60, 60.0004] {
            XCTAssertTrue(PyroTriggerRule.acceptsUntilMaxDelay(m, delay: 1.25), "\(m)")
            XCTAssertTrue(accepts(ascent(max: m)), "\(m)")
        }
        for m: Float in [1.2494, 1.24, 0, -1, 60.0006, 60.01, 61, 120, .nan, .infinity, -.infinity] {
            XCTAssertFalse(PyroTriggerRule.acceptsUntilMaxDelay(m, delay: 1.25), "\(m)")
            XCTAssertFalse(accepts(ascent(max: m)), "\(m)")
        }
        // the delay is the floor, whatever it is
        XCTAssertTrue(accepts(ascent(max: 0, delay: 0)))
        XCTAssertTrue(accepts(ascent(max: 0, delay: -0.0)))
        XCTAssertTrue(accepts(ascent(max: 15, delay: 15)))
        XCTAssertFalse(accepts(ascent(max: 14.99, delay: 15)))
        XCTAssertTrue(accepts(ascent(max: 60, delay: 60)))
        // both modes
        XCTAssertFalse(accepts(ascent(max: 1, mode: PyroTriggerRule.modeTimeAfterLaunch)))
        XCTAssertTrue(accepts(ascent(max: 30, mode: PyroTriggerRule.modeTimeAfterLaunch)))
    }

    /// Off, neither field is read (firmware: until_max_ms is not read).
    func testOffReadsNeither() {
        XCTAssertTrue(accepts(ascent(on: false, tilt: 0, max: .nan)))
        XCTAssertTrue(accepts(ascent(on: false, tilt: 200, max: -5)))
        XCTAssertTrue(accepts(ascent(on: false, tilt: 26, max: 0.5)))
        // and the caller that gives no delay until has it off
        XCTAssertTrue(PyroTriggerRule.accepts(mode: 3, value: 1.25, maxTiltDeg: 25, maxTiltEverDeg: 60,
                                              minHeightM: 15, minClimbMps: 15))
    }

    /// A recovery channel never reads it, on or off.
    func testARecoveryChannelNeverReadsIt() {
        XCTAssertTrue(accepts((true, 0, 1, 20, 60, 15, 15, true, 0, .nan)))
        XCTAssertTrue(accepts((true, 1, 150, 20, 60, 15, 15, true, 200, 500)))
        XCTAssertTrue(PyroTriggerRule.accepts(mode: 0, value: 2, untilOn: true, untilTiltDeg: 0, untilMaxDelayS: 0))
    }

    /// Delay until does not rescue another limit out of range.
    func testTheOtherLimitsStillCount() {
        XCTAssertFalse(accepts((true, 3, 1.25, 0, 60, 15, 15, true, 1, 10)), "no tilt when it fires")
        XCTAssertFalse(accepts((true, 3, 1.25, 25, 24, 15, 15, true, 10, 10)), "since launch under it")
        XCTAssertFalse(accepts((true, 3, 61, 25, 60, 15, 15, true, 10, 61)), "delay over 60 s")
    }

    func testFirstRefused_CountsDelayUntil() {
        let good: [PyroChannelConfig] = [off, ascent(), ascent(on: false, tilt: 0, max: .nan), off]
        XCTAssertNil(PyroTriggerRule.firstRefused(good))
        var bad = good
        bad[1].untilTiltDeg = 26
        XCTAssertEqual(PyroTriggerRule.firstRefused(bad), 2)
        bad[1].untilTiltDeg = 10
        bad[1].untilMaxDelayS = 1
        XCTAssertEqual(PyroTriggerRule.firstRefused(bad), 2)
        bad[2].untilOn = true   // channel 3's tilt 0 is now read
        bad[1].untilMaxDelayS = 10
        XCTAssertEqual(PyroTriggerRule.firstRefused(bad), 3)
        // a disabled channel is never checked
        bad[2].enabled = false
        XCTAssertNil(PyroTriggerRule.firstRefused(bad))
    }

    func testTheWireMillisecondsAndTheStart() {
        XCTAssertEqual(PyroTriggerRule.untilMaxDelayMs(10), 10000)
        XCTAssertEqual(PyroTriggerRule.untilMaxDelayMs(12.3456), 12346)
        XCTAssertEqual(PyroTriggerRule.untilMaxDelayMs(1.25), 1250)
        XCTAssertEqual(PyroTriggerRule.untilMaxDelayMs(60), 60000)
        XCTAssertEqual(PyroTriggerRule.untilMaxDelayMs(0), 0)
        XCTAssertEqual(PyroTriggerRule.untilMaxDelayMs(-1), 0, "never sent: held to the u16")
        XCTAssertEqual(PyroTriggerRule.untilMaxDelayMs(100), 65535)
        XCTAssertEqual(PyroTriggerRule.untilMaxDelayMs(.nan), 0)
        // switched on: 10 s, or the delay when that is later
        XCTAssertEqual(PyroTriggerRule.untilMaxDelayStart(10, delay: 1.25), 10)
        XCTAssertEqual(PyroTriggerRule.untilMaxDelayStart(10, delay: 10), 10)
        XCTAssertEqual(PyroTriggerRule.untilMaxDelayStart(10, delay: 15), 15)
        XCTAssertEqual(PyroTriggerRule.untilMaxDelayStart(10, delay: 10.004), 10.004)
        XCTAssertEqual(PyroTriggerRule.untilMaxDelayStart(20, delay: 15), 20, "one already later stays")
        XCTAssertTrue(PyroTriggerRule.acceptsUntilMaxDelay(PyroTriggerRule.untilMaxDelayStart(10, delay: 42.5),
                                                           delay: 42.5))
    }

    // MARK: - Text

    func testTheText() {
        XCTAssertEqual(PyroTriggerRule.untilTiltHelpText, "Fires once the tilt predicted 3 s ahead reaches this.")
        XCTAssertEqual(PyroTriggerRule.untilMaxDelayHelpText, "Fires at this time if the tilt never gets there.")
        // the predicted tilt's range ends at the tilt when it fires as entered
        XCTAssertEqual(PyroTriggerRule.untilTiltRangeText(whenItFires: 20), "The rocket accepts 1 to 20\u{00B0}.")
        XCTAssertEqual(PyroTriggerRule.untilTiltRangeText(whenItFires: 45), "The rocket accepts 1 to 45\u{00B0}.")
        XCTAssertEqual(PyroTriggerRule.untilTiltRangeText(whenItFires: nil), "The rocket accepts 1 to 45\u{00B0}.")
        XCTAssertEqual(PyroTriggerRule.untilTiltRangeText(whenItFires: 60), "The rocket accepts 1 to 45\u{00B0}.")
        XCTAssertEqual(PyroTriggerRule.untilTiltRangeText(whenItFires: 0), "The rocket accepts 1 to 1\u{00B0}.")
        // the max delay's starts at the delay as entered, in the Delay field's format
        XCTAssertEqual(PyroTriggerRule.untilMaxDelayRangeText(delay: 1), "The rocket accepts 1.00 to 60.00 s.")
        XCTAssertEqual(PyroTriggerRule.untilMaxDelayRangeText(delay: 1.25), "The rocket accepts 1.25 to 60.00 s.")
        XCTAssertEqual(PyroTriggerRule.untilMaxDelayRangeText(delay: nil), "The rocket accepts 0.00 to 60.00 s.")
        XCTAssertEqual(PyroTriggerRule.untilMaxDelayRangeText(delay: -0.0), "The rocket accepts 0.00 to 60.00 s.")
        XCTAssertEqual(PyroTriggerRule.untilMaxDelayRangeText(delay: .nan), "The rocket accepts 0.00 to 60.00 s.")
        XCTAssertEqual(PyroTriggerRule.untilMaxDelayRangeText(delay: 75), "The rocket accepts 60.00 to 60.00 s.")
        XCTAssertEqual(PyroTriggerRule.untilMaxDelayText(10), "10.00")
        XCTAssertEqual(PyroTriggerRule.untilMaxDelayText(1.25), "1.25")
        // the one line under the inputs is unchanged
        XCTAssertEqual(PyroTriggerRule.ascentHelpText,
                       "Fires only before apogee, and only if the rocket stays within every limit above.")
    }

    func testTheMaxDelayParse() {
        // text left as loaded keeps the stored value (shown to 0.01 s)
        XCTAssertEqual(PyroTriggerRule.untilMaxDelayToSend(text: "10.00", loadedText: "10.00",
                                                           loadedValue: 10.004), 10.004)
        XCTAssertEqual(PyroTriggerRule.untilMaxDelayToSend(text: "12,5", loadedText: "10.00",
                                                           loadedValue: 10), 12.5)
        XCTAssertEqual(PyroTriggerRule.untilMaxDelayToSend(text: " 15 ", loadedText: "10.00",
                                                           loadedValue: 10), 15)
        // out of range is returned as entered (the caption turns red)
        XCTAssertEqual(PyroTriggerRule.untilMaxDelayToSend(text: "70", loadedText: "10.00",
                                                           loadedValue: 10), 70)
        // not a number: nil, the stored one stays
        for t in ["", "abc", "nan", "inf"] {
            XCTAssertNil(PyroTriggerRule.untilMaxDelayToSend(text: t, loadedText: "10.00", loadedValue: 10), t)
        }
    }

    // MARK: - cmd 34 on the wire

    private func send(_ channels: [PyroChannelConfig]) -> [UInt8]? {
        let rocket = makeRocket()
        var sent: Data?
        rocket.commandTap = { cmd, payload in if cmd == 34 { sent = payload } }
        guard rocket.sendPyroConfig(channels: channels) else { return nil }
        return sent.map { [UInt8]($0) }
    }

    func testOnlyAnAscentChannelWithItOnSendsIt() throws {
        let bytes = try XCTUnwrap(send([
            (true, 2, 0.5, 20, 60, 15, 15, true, 12, 12.3456),   // on: sent
            (true, 3, 1.25, 25, 60, 15, 15, false, 12, 20),      // off: 0 and 0
            (true, 0, 1, 20, 60, 15, 15, true, 12, 20),          // recovery: 0 and 0
            (false, 3, 2, 20, 60, 15, 15, true, 20, 60),         // disabled ascent, on: sent as held
        ]))
        XCTAssertEqual(bytes.count, 76)
        XCTAssertEqual(Array(bytes[64..<68]), [12, 0, 0, 20], "the predicted tilts, u8, 0 = off")
        func u16(_ at: Int) -> UInt16 { UInt16(bytes[at]) | UInt16(bytes[at + 1]) << 8 }
        XCTAssertEqual([68, 70, 72, 74].map(u16), [12346, 0, 0, 60000], "the max delays, u16 LE ms")
        XCTAssertEqual(Array(bytes[68..<70]), [0x3A, 0x30], "12346 little-endian")
        // the 64 bytes before are the frame as it was
        XCTAssertEqual(Array(bytes[24..<28]), [20, 25, 20, 20])
        XCTAssertEqual(Array(bytes[28..<32]), [60, 60, 60, 60])
    }

    func testARefusedDelayUntilIsNotSent() {
        let rocket = makeRocket()
        var sent: [UInt8] = []
        rocket.commandTap = { cmd, _ in sent.append(cmd) }
        let rest = [off, off, off]
        for ch in [ascent(tilt: 0), ascent(tilt: 26), ascent(max: 1.2), ascent(max: 60.01), ascent(max: .nan)] {
            XCTAssertFalse(rocket.sendPyroConfig(channels: [ch] + rest), "\(ch)")
        }
        XCTAssertEqual(sent, [])
        XCTAssertTrue(rocket.sendPyroConfig(channels: [ascent()] + rest))
        XCTAssertEqual(sent, [34])
    }

    /// The #1078 mirror carries delay until as the readback does (0 = off).
    func testTheMirrorCarriesIt() {
        let rocket = makeRocket()
        feed(rocket, #"{"type":"config_pyro","p1e":false,"p1m":0,"p1v":1.0,"src":"oc"}"#)
        let channels: [PyroChannelConfig] = [ascent(tilt: 12, max: 15.5), ascent(on: false, tilt: 7, max: 8),
                                             off, (false, 0, 0, 20, 60, 15, 15, true, 9, 30)]
        XCTAssertTrue(rocket.sendPyroConfig(channels: channels))
        let cfg = rocket.rocketConfig
        XCTAssertEqual(cfg?.pyro1UntilTiltDeg, 12)
        XCTAssertEqual(cfg?.pyro1UntilMaxDelayS, 15.5)
        XCTAssertEqual(cfg?.pyro2UntilTiltDeg, 0, "off")
        XCTAssertEqual(cfg?.pyro4UntilTiltDeg, 9, "each channel's whatever its mode, as the other limits")
        // and the held channels read back what was sent
        let held = cfg?.pyroChannels { _ in self.off }
        XCTAssertEqual(held?.map { $0.untilOn }, [true, false, false, true])
        XCTAssertEqual(held?[0].untilTiltDeg, 12)
        XCTAssertEqual(held?[0].untilMaxDelayS, 15.5)
        XCTAssertEqual(held?[1].untilTiltDeg, 10, "off: the stand-in's")
    }

    // MARK: - config_pyro_lim readback

    func testUtAndUmAreReadAndKeptWhenAbsent() {
        let rocket = makeRocket()
        feed(rocket, #"{"type":"config_pyro","p3e":true,"p3m":3,"p3v":1.25,"p3t":25,"p4e":true,"p4m":2,"p4v":0.75,"p4t":15,"src":"fc","fnv":true}"#)
        XCTAssertNil(rocket.rocketConfig?.pyro3UntilTiltDeg, "config_pyro does not carry it")
        feed(rocket, #"{"type":"config_pyro_lim","p3te":60,"p3h":15.0,"p3c":15.0,"p3ut":12,"p3um":15.50,"p4te":45,"p4h":30.5,"p4c":20.0,"p4ut":0,"p4um":0.00,"src":"fc"}"#)
        var cfg = rocket.rocketConfig
        XCTAssertEqual(cfg?.pyro3UntilTiltDeg, 12)
        XCTAssertEqual(cfg?.pyro3UntilMaxDelayS, 15.5)
        XCTAssertEqual(cfg?.pyro4UntilTiltDeg, 0, "reported off")
        XCTAssertNil(cfg?.pyro1UntilTiltDeg, "a recovery channel's is not reported")
        XCTAssertNil(cfg?.pyro2UntilMaxDelayS)
        XCTAssertEqual(cfg?.pyro3MaxTiltEverDeg, 60, "the rest of the frame as before")

        // a frame without the keys keeps the values held
        feed(rocket, #"{"type":"config_pyro_lim","p3te":55,"p3h":15.0,"p3c":15.0,"src":"oc"}"#)
        cfg = rocket.rocketConfig
        XCTAssertEqual(cfg?.pyro3UntilTiltDeg, 12)
        XCTAssertEqual(cfg?.pyro3UntilMaxDelayS, 15.5)
        XCTAssertEqual(cfg?.pyro3MaxTiltEverDeg, 55)
        // and so does a config_pyro, and a config rebuild
        feed(rocket, #"{"type":"config_pyro","p3e":true,"p3m":3,"p3v":2.0,"p3t":25,"src":"fc","fnv":true}"#)
        feed(rocket, #"{"type":"config","shz":333}"#)
        XCTAssertEqual(rocket.rocketConfig?.pyro3UntilTiltDeg, 12)
        XCTAssertEqual(rocket.rocketConfig?.pyro3UntilMaxDelayS, 15.5)
        XCTAssertEqual(rocket.rocketConfig?.pyro4UntilTiltDeg, 0)
    }

    /// Reported on, the held channel is the rocket's; reported off, off with
    /// the stand-in's values; not reported, the stand-in's switch and values.
    func testTheHeldChannels() {
        let rocket = makeRocket()
        feed(rocket, #"{"type":"config_pyro","p1e":true,"p1m":2,"p1v":0.5,"p1t":20,"p2e":true,"p2m":3,"p2v":1.0,"p2t":20,"p3e":true,"p3m":3,"p3v":1.0,"p3t":20,"p4e":true,"p4m":2,"p4v":1.0,"p4t":20,"src":"fc","fnv":true}"#)
        feed(rocket, #"{"type":"config_pyro_lim","p1ut":14,"p1um":22.25,"p2ut":0,"p2um":0.00,"p3ut":9,"src":"fc"}"#)
        let standIn: PyroChannelConfig = (false, 0, 0, 20, 60, 15, 15, true, 7, 33)
        let held = rocket.rocketConfig?.pyroChannels { _ in standIn }
        XCTAssertEqual(held?.map { $0.untilOn }, [true, false, true, true])
        XCTAssertEqual(held?.map { $0.untilTiltDeg }, [14, 7, 9, 7])
        XCTAssertEqual(held?.map { $0.untilMaxDelayS }, [22.25, 33, 33, 33],
                       "on: the rocket's (the stand-in's when \"um\" is missing); off or not reported: the stand-in's")
    }

    /// Firmware from before delay until sends config_pyro_lim without the keys.
    func testFirmwareFromBeforeItReportsNone() {
        let rocket = makeRocket()
        feed(rocket, #"{"type":"config_pyro","p2e":true,"p2m":2,"p2v":0.5,"p2t":30,"src":"fc","fnv":true}"#)
        feed(rocket, #"{"type":"config_pyro_lim","p2te":75,"p2h":40.0,"p2c":25.5,"src":"fc"}"#)
        XCTAssertNil(rocket.rocketConfig?.pyro2UntilTiltDeg, "not reported: nil, never off")
        XCTAssertNil(rocket.rocketConfig?.pyro2UntilMaxDelayS)
        XCTAssertEqual(rocket.rocketConfig?.pyro2MaxTiltEverDeg, 75, "the other limits landed")
    }

    // MARK: - Read into the rocket

    /// A flight computer's readback that agrees with the settings on every pyro
    /// field it sets.
    private func matchingPyroConfig(_ p: RocketProfile) -> RocketConfig {
        var c = RocketConfig()
        let ch = ActiveRocketSyncer.pyroChannels(p)
        c.pyro1Enabled = ch[0].enabled; c.pyro1TriggerMode = ch[0].mode; c.pyro1TriggerValue = ch[0].value
        c.pyro2Enabled = ch[1].enabled; c.pyro2TriggerMode = ch[1].mode; c.pyro2TriggerValue = ch[1].value
        c.pyro3Enabled = ch[2].enabled; c.pyro3TriggerMode = ch[2].mode; c.pyro3TriggerValue = ch[2].value
        c.pyro4Enabled = ch[3].enabled; c.pyro4TriggerMode = ch[3].mode; c.pyro4TriggerValue = ch[3].value
        c.pyroSource = .flightComputer
        c.pyroStoredOnFlightComputer = true
        c.pyroLimitsSource = .flightComputer
        return c
    }

    /// Whether the rocket took the board's pyro config: the four channels are
    /// one group.
    private func readsPyro(_ p: inout RocketProfile, from cfg: RocketConfig) -> Bool {
        BoardRig.read(&p, from: cfg).contains(.pyro)
    }

    func testReportedOnIsAdopted() {
        var p = RocketProfile.makeDefault(name: "x")
        p.pyro3Enabled = true; p.pyro3TriggerMode = 3; p.pyro3TriggerValue = 1.25
        var cfg = matchingPyroConfig(p)
        cfg.pyro3UntilTiltDeg = 12
        cfg.pyro3UntilMaxDelayS = 15.5
        XCTAssertTrue(readsPyro(&p, from: cfg))
        XCTAssertTrue(p.pyro3UntilOn)
        XCTAssertEqual(p.pyro3UntilTiltDeg, 12)
        XCTAssertEqual(p.pyro3UntilMaxDelayS, 15.5)
        XCTAssertFalse(readsPyro(&p, from: cfg), "idempotent")

        // The max delay comes back to 0.01 s: 15.504 is the 15.50 reported.
        p.pyro3UntilMaxDelayS = 15.504
        XCTAssertFalse(readsPyro(&p, from: cfg))
        // A max-delay-only or tilt-only difference counts.
        p.pyro3UntilMaxDelayS = 15.52
        XCTAssertTrue(readsPyro(&p, from: cfg))
        XCTAssertEqual(p.pyro3UntilMaxDelayS, 15.5)
        p.pyro3UntilTiltDeg = 11
        XCTAssertTrue(readsPyro(&p, from: cfg))
        XCTAssertEqual(p.pyro3UntilTiltDeg, 12)
    }

    /// The rocket is sent whole milliseconds and works the seconds out from
    /// those, so a third decimal of 5 comes back rounded its own way: 15.405 s
    /// as 15.41. Whatever max delay it holds, what it reports is that one, and
    /// what it reports of 0.02 s more is not.
    func testEveryMaxDelayIsTheOneTheRocketReportsOfIt() {
        func reported(_ ms: Int) -> Float { Float(String(format: "%.2f", Float(ms) * 0.001))! }
        XCTAssertEqual(reported(15_405), 15.41)
        var own = RocketProfile.makeDefault(name: "x")
        own.pyro1Enabled = true; own.pyro1TriggerMode = 2; own.pyro1TriggerValue = 0
        own.pyro1UntilOn = true
        var read = own
        var wrong: [Int] = []
        for ms in 0...60_000 {
            own.pyro1UntilMaxDelayS = Float(ms) / 1000
            read.pyro1UntilMaxDelayS = reported(ms)
            let holds = ConfigGroup.pyro.sameOnWire(read, own)
            read.pyro1UntilMaxDelayS = reported(ms + 20)
            if !holds || ConfigGroup.pyro.sameOnWire(read, own) { wrong.append(ms) }
        }
        XCTAssertEqual(wrong, [])
    }

    func testReportedOffSwitchesItOffAndKeepsItsValues() {
        var p = RocketProfile.makeDefault(name: "x")
        p.pyro2Enabled = true; p.pyro2TriggerMode = 2; p.pyro2TriggerValue = 0.5
        p.pyro2UntilOn = true; p.pyro2UntilTiltDeg = 14; p.pyro2UntilMaxDelayS = 25
        var cfg = matchingPyroConfig(p)
        cfg.pyro2UntilTiltDeg = 0
        cfg.pyro2UntilMaxDelayS = 0
        XCTAssertTrue(readsPyro(&p, from: cfg))
        XCTAssertFalse(p.pyro2UntilOn)
        XCTAssertEqual(p.pyro2UntilTiltDeg, 14, "kept for when it is switched back on")
        XCTAssertEqual(p.pyro2UntilMaxDelayS, 25)
        // Both off: the values are not on the wire, so they never differ.
        p.pyro2UntilTiltDeg = 30; p.pyro2UntilMaxDelayS = 50
        XCTAssertFalse(readsPyro(&p, from: cfg))
        XCTAssertEqual(p.pyro2UntilTiltDeg, 30)
        XCTAssertEqual(p.pyro2UntilMaxDelayS, 50)
    }

    /// Not reported (older firmware, no config_pyro_lim yet), or a recovery
    /// channel: the rocket keeps its own.
    func testUnreportedOrRecoveryIsLeftAlone() {
        var p = RocketProfile.makeDefault(name: "x")
        p.pyro1UntilOn = true; p.pyro1UntilTiltDeg = 11; p.pyro1UntilMaxDelayS = 21
        p.pyro2TriggerMode = 3; p.pyro2TriggerValue = 1
        p.pyro2UntilOn = true; p.pyro2UntilTiltDeg = 12; p.pyro2UntilMaxDelayS = 22
        var cfg = matchingPyroConfig(p)
        cfg.pyro1UntilTiltDeg = 0      // the cache holds one, but channel 1 is a recovery channel
        cfg.pyro1UntilMaxDelayS = 5
        cfg.pyro2UntilTiltDeg = nil    // ascent, not reported
        for change in [Float(0), 5] {  // the second time channel 4 differs, for which all four are taken
            cfg.pyro4TriggerValue += change
            XCTAssertEqual(readsPyro(&p, from: cfg), change != 0)
            XCTAssertEqual([p.pyro1UntilOn, p.pyro2UntilOn], [true, true])
            XCTAssertEqual([p.pyro1UntilTiltDeg, p.pyro2UntilTiltDeg], [11, 12])
            XCTAssertEqual([p.pyro1UntilMaxDelayS, p.pyro2UntilMaxDelayS], [21, 22])
            XCTAssertFalse(p.pyro3UntilOn)
        }
    }

    // MARK: - Connect burst, end to end

    private static let configFrame =
        #"{"type":"config","sb1":0,"shz":333,"smn":1000,"smx":2000,"kp":0.1200,"ki":0.0100,"kd":0.0000,"pmn":-20.0,"pmx":20.0,"sen":true,"gs":true,"ac":false,"rdly":0,"rcap":60.0,"kpang":2.00,"iwind":200.0,"ge":false,"camt":2,"irate":0}"#
    private static let identityFrame =
        #"{"type":"config_identity","uid":"boardA","un":"GTV","nid":5,"rid":1,"dt":"R","fw":"test"}"#
    private static let ascentChannel3 =
        #"{"type":"config_pyro","p1e":false,"p1m":0,"p1v":1.0,"p2e":false,"p2m":0,"p2v":100.0,"p3e":true,"p3m":3,"p3v":1.25,"p3t":25,"p4e":false,"p4m":0,"p4v":0.0,"src":"fc","fnv":true}"#

    /// A board that is owed nothing, in a rocket with values of its own.
    private func connect(limFrame: String?, lateFrames: [String] = []) -> RocketProfile? {
        let rig = BoardRig(unitID: "boardA")
        rig.rocket("GTV", own: Set(ConfigGroup.allCases), delivered: true) {
            $0.pyro3UntilTiltDeg = 8; $0.pyro3UntilMaxDelayS = 18
            $0.pyro4UntilOn = true; $0.pyro4UntilTiltDeg = 9; $0.pyro4UntilMaxDelayS = 19
        }
        rig.connect()
        rig.power(.on)
        rig.feed(Self.configFrame)
        rig.feed(Self.ascentChannel3)
        if let limFrame { rig.feed(limFrame) }
        rig.feed(Self.identityFrame)
        for frame in lateFrames { rig.feed(frame) }
        XCTAssertEqual(rig.sent, [])
        XCTAssertEqual(rig.syncer.syncState, .synced)
        return rig.store.activeProfile
    }

    func testTheRocketsDelayUntilIsAdoptedOnConnect() {
        let p = connect(limFrame: #"{"type":"config_pyro_lim","p3te":60,"p3h":15.0,"p3c":15.0,"p3ut":12,"p3um":20.00,"src":"fc"}"#)
        XCTAssertEqual(p?.pyro3UntilOn, true)
        XCTAssertEqual(p?.pyro3UntilTiltDeg, 12)
        XCTAssertEqual(p?.pyro3UntilMaxDelayS, 20)
        XCTAssertEqual(p?.pyro4UntilOn, true, "channel 4 is a recovery channel: the rocket's own")
        XCTAssertEqual(p?.pyro4UntilTiltDeg, 9)
    }

    func testALateConfigPyroLimIsAdopted() {
        let p = connect(limFrame: nil,
                        lateFrames: [#"{"type":"config_pyro_lim","p3te":60,"p3h":15.0,"p3c":15.0,"p3ut":11,"p3um":30.50,"src":"fc"}"#])
        XCTAssertEqual(p?.pyro3UntilOn, true)
        XCTAssertEqual(p?.pyro3UntilTiltDeg, 11)
        XCTAssertEqual(p?.pyro3UntilMaxDelayS, 30.5)
    }

    func testFirmwareFromBeforeItLeavesTheRocketAlone() {
        let p = connect(limFrame: #"{"type":"config_pyro_lim","p3te":60,"p3h":15.0,"p3c":15.0,"src":"fc"}"#)
        XCTAssertEqual(p?.pyro3UntilOn, false)
        XCTAssertEqual(p?.pyro3UntilTiltDeg, 8)
        XCTAssertEqual(p?.pyro3UntilMaxDelayS, 18)
    }

    // MARK: - Profile

    func testAProfileFromBeforeTheSettingLoadsWithItOff() throws {
        let old = #"{"name":"Old","pyro3Enabled":true,"pyro3TriggerMode":3,"pyro3TriggerValue":1.25,"pyro3MaxTiltDeg":25,"pyro3MaxTiltEverDeg":60}"#
            .data(using: .utf8)!
        let p = try JSONDecoder().decode(RocketProfile.self, from: old)
        XCTAssertEqual([p.pyro1UntilOn, p.pyro2UntilOn, p.pyro3UntilOn, p.pyro4UntilOn],
                       [false, false, false, false])
        XCTAssertEqual([p.pyro1UntilTiltDeg, p.pyro2UntilTiltDeg, p.pyro3UntilTiltDeg, p.pyro4UntilTiltDeg],
                       [10, 10, 10, 10])
        XCTAssertEqual([p.pyro1UntilMaxDelayS, p.pyro2UntilMaxDelayS, p.pyro3UntilMaxDelayS,
                        p.pyro4UntilMaxDelayS], [10, 10, 10, 10])
        XCTAssertNil(PyroTriggerRule.firstRefused(ActiveRocketSyncer.pyroChannels(p)), "it passes as loaded")
        // and a new profile's defaults pass with it switched on
        var on = RocketProfile.makeDefault(name: "x")
        on.pyro1Enabled = true; on.pyro1TriggerMode = 2; on.pyro1TriggerValue = 1; on.pyro1UntilOn = true
        XCTAssertNil(PyroTriggerRule.firstRefused(ActiveRocketSyncer.pyroChannels(on)))
    }

    func testItRoundTripsAndRidesThePyroGroup() throws {
        var p = RocketProfile.makeDefault(name: "x")
        p.pyro2UntilOn = true
        p.pyro2UntilTiltDeg = 14
        p.pyro2UntilMaxDelayS = 22.75
        p.pyro4UntilTiltDeg = 3
        let back = try JSONDecoder().decode(RocketProfile.self, from: JSONEncoder().encode(p))
        let ch = ActiveRocketSyncer.pyroChannels(back)
        XCTAssertEqual(ch.map { $0.untilOn }, [false, true, false, false])
        XCTAssertEqual(ch.map { $0.untilTiltDeg }, [10, 14, 10, 3])
        XCTAssertEqual(ch.map { $0.untilMaxDelayS }, [10, 22.75, 10, 10])

        // Each of the three is a pyro-group change, and the group copy carries it.
        let old = RocketProfile.makeDefault(name: "x")
        let edits: [(inout RocketProfile) -> Void] = [{ $0.pyro1UntilOn = true },
                                                      { $0.pyro3UntilTiltDeg = 5 },
                                                      { $0.pyro4UntilMaxDelayS = 40 }]
        for edit in edits {
            var new = old
            edit(&new)
            XCTAssertEqual(ConfigGroup.changed(from: old, to: new), [.pyro])
            var probe = old
            ConfigGroup.pyro.copy(from: new, into: &probe)
            XCTAssertEqual(probe, new)
        }
    }

    /// Sending the rocket's pyro group sends its delay until, and holds a
    /// refused one back.
    func testSendingThePyroGroupSendsIt() throws {
        var p = RocketProfile.makeDefault(name: "x")
        p.pyro3Enabled = true; p.pyro3TriggerMode = 3; p.pyro3TriggerValue = 15; p.pyro3MaxTiltDeg = 25
        p.pyro3UntilOn = true; p.pyro3UntilTiltDeg = 12; p.pyro3UntilMaxDelayS = 20
        let rocket = makeRocket()
        var sent: Data?
        rocket.commandTap = { cmd, payload in if cmd == 34 { sent = payload } }
        ActiveRocketSyncer.send(.pyro, profile: p, to: rocket)
        let bytes = try XCTUnwrap(sent.map { [UInt8]($0) })
        XCTAssertEqual(Array(bytes[64..<68]), [0, 0, 12, 0])
        XCTAssertEqual(UInt16(bytes[72]) | UInt16(bytes[73]) << 8, 20000)

        sent = nil
        p.pyro3UntilMaxDelayS = 10   // under its 15 s delay
        XCTAssertEqual(PyroTriggerRule.firstRefused(ActiveRocketSyncer.pyroChannels(p)), 3)
        ActiveRocketSyncer.send(.pyro, profile: p, to: rocket)
        XCTAssertNil(sent)
    }

    /// Owner 2026-12-06: with delay until on, the delay is entered as a "Min
    /// time", and its line says the channel fires no sooner. Other triggers,
    /// and an ascent channel with it off, keep "Delay" / "Altitude".
    func testWithDelayUntilOnTheDelayIsAMinTime() {
        XCTAssertEqual(PyroTriggerRule.valueLabel(mode: PyroTriggerRule.modeTimeAfterBurnout, untilOn: true), "Min time")
        XCTAssertEqual(PyroTriggerRule.valueLabel(mode: PyroTriggerRule.modeTimeAfterLaunch, untilOn: true), "Min time")
        XCTAssertEqual(PyroTriggerRule.valueLabel(mode: PyroTriggerRule.modeTimeAfterBurnout, untilOn: false), "Delay")
        // A recovery channel never waits on the forecast, whatever its stored toggle says.
        XCTAssertEqual(PyroTriggerRule.valueLabel(mode: 0, untilOn: true), "Delay")
        XCTAssertEqual(PyroTriggerRule.valueLabel(mode: PyroTriggerRule.modeAltitudeOnDescent, untilOn: true), "Altitude AGL")

        XCTAssertEqual(PyroTriggerRule.triggerHelp(mode: PyroTriggerRule.modeTimeAfterBurnout, untilOn: true),
                       "Fires no sooner than this many seconds after the first burnout.")
        XCTAssertEqual(PyroTriggerRule.triggerHelp(mode: PyroTriggerRule.modeTimeAfterLaunch, untilOn: true),
                       "Fires no sooner than this many seconds after launch.")
        XCTAssertEqual(PyroTriggerRule.triggerHelp(mode: PyroTriggerRule.modeTimeAfterLaunch, untilOn: false),
                       "Fires this many seconds after launch.")
        XCTAssertEqual(PyroTriggerRule.triggerHelp(mode: 0, untilOn: true), "Fires this many seconds after apogee.")
        XCTAssertEqual(PyroTriggerRule.triggerHelp(mode: PyroTriggerRule.modeAltitudeOnDescent, untilOn: true),
                       "Fires when the rocket descends through this altitude (AGL).")
    }
}
