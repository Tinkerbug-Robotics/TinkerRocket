import XCTest
@testable import TinkerRocketApp

/// #1775: the app's copy of the rocket's pyro trigger check (firmware
/// PyroConfigGate.h), the pyro editors' value parse, and the send hold-back.
@MainActor
final class PyroTriggerRuleTests: XCTestCase {

    // MARK: - The rule

    func testDelay_ZeroTo120SecondsIsAccepted() {
        for v: Float in [0, -0.0, 0.5, 1.5, 100, 120] {
            XCTAssertTrue(PyroTriggerRule.accepts(mode: 0, value: v), "\(v)")
        }
        for v: Float in [-0.001, -1, 120.001, 121, 1500, .infinity, .nan] {
            XCTAssertFalse(PyroTriggerRule.accepts(mode: 0, value: v), "\(v)")
        }
    }

    func testAltitude_30MetersOrMoreIsAccepted() {
        for v: Float in [30, 30.48, 150, 3000] {
            XCTAssertTrue(PyroTriggerRule.accepts(mode: 1, value: v), "\(v)")
        }
        for v: Float in [29.99, 29.87, 0, -0.0, -5, .nan, -.infinity, .infinity] {
            XCTAssertFalse(PyroTriggerRule.accepts(mode: 1, value: v), "\(v)")
        }
    }

    func testOtherModesAreRefused() {
        for mode: UInt8 in [4, 7, 255] {
            XCTAssertFalse(PyroTriggerRule.accepts(mode: mode, value: 1, maxTiltDeg: 20), "\(mode)")
        }
    }

    func testFirstRefused_NamesTheFirstFailingEnabledChannel() {
        XCTAssertNil(PyroTriggerRule.firstRefused(
            [(true, 0, 0, 20, 60, 15, 15, false, 10, 10), (true, 1, 150, 20, 60, 15, 15, false, 10, 10),
             (false, 1, 0, 20, 60, 15, 15, false, 10, 10), (false, 0, 0, 20, 60, 15, 15, false, 10, 10)]))
        XCTAssertEqual(PyroTriggerRule.firstRefused(
            [(true, 0, 0, 20, 60, 15, 15, false, 10, 10), (false, 1, 0, 20, 60, 15, 15, false, 10, 10),
             (true, 1, 10, 20, 60, 15, 15, false, 10, 10), (true, 4, 1, 20, 60, 15, 15, false, 10, 10)]), 3)
        XCTAssertEqual(PyroTriggerRule.notSentText(channel: 3),
                       "Pyro settings not sent: channel 3's trigger is outside what the rocket "
                       + "accepts. Change it in the rocket's settings.")
    }

    func testAnyRefused_ChecksOnlyEnabledChannels() {
        XCTAssertFalse(PyroTriggerRule.anyRefused(
            [(true, 0, 0, 20, 60, 15, 15, false, 10, 10), (true, 1, 150, 0, 60, 15, 15, false, 10, 10),
             (false, 1, 0, 0, 60, 15, 15, false, 10, 10), (false, 7, .nan, 0, 60, 15, 15, false, 10, 10)]))
        XCTAssertTrue(PyroTriggerRule.anyRefused(
            [(true, 0, 0, 20, 60, 15, 15, false, 10, 10), (true, 1, 0, 20, 60, 15, 15, false, 10, 10),
             (false, 0, 0, 20, 60, 15, 15, false, 10, 10), (false, 0, 0, 20, 60, 15, 15, false, 10, 10)]))
    }

    func testTheProfileDefaultsPassEnabled() {
        let p = RocketProfile(name: "Test")
        XCTAssertFalse(PyroTriggerRule.anyRefused(ActiveRocketSyncer.pyroChannels(p).map {
            (true, $0.mode, $0.value, $0.maxTiltDeg, $0.maxTiltEverDeg, $0.minHeightM, $0.minClimbMps,
             $0.untilOn, $0.untilTiltDeg, $0.untilMaxDelayS)
        }))
    }

    // MARK: - The range text

    func testRangeText_TheAltitudeShownIsItselfAccepted() {
        XCTAssertEqual(PyroTriggerRule.rangeText(mode: 0, unitSystem: .metric),
                       "The rocket accepts 0 to 120 s.")
        XCTAssertEqual(PyroTriggerRule.rangeText(mode: 1, unitSystem: .metric),
                       "The rocket accepts 30 m or more.")
        // 30 m is 98.4 ft: 98 ft is under the floor, so the text says 99.
        XCTAssertEqual(PyroTriggerRule.rangeText(mode: 1, unitSystem: .imperial),
                       "The rocket accepts 99 ft or more.")
        XCTAssertTrue(PyroTriggerRule.accepts(
            mode: 1, value: Float(UnitFormatter.displayToMeters(99, system: .imperial))))
        XCTAssertFalse(PyroTriggerRule.accepts(
            mode: 1, value: Float(UnitFormatter.displayToMeters(98, system: .imperial))))
        XCTAssertEqual(PyroTriggerRule.rangeText(mode: 4, unitSystem: .metric), "Choose a trigger.")
    }

    /// A second decimal only where the delay has one.
    func testDelayText() {
        for (value, text) in [(0, "0.0"), (0.1, "0.1"), (0.25, "0.25"), (0.5, "0.5"), (1, "1.0"), (1.75, "1.75"),
                              (10, "10.0"), (12.05, "12.05"), (120, "120.0")] as [(Float, String)] {
            XCTAssertEqual(PyroTriggerRule.delayText(value), text)
        }
    }

    // MARK: - The editors' parse

    private func send(_ text: String, mode: UInt8 = 1, unit: UnitSystem = .metric,
                      loadedText: String = "150", loadedMode: UInt8 = 1,
                      loadedValue: Float = 150) -> Float? {
        PyroTriggerRule.valueToSend(text: text, mode: mode, unitSystem: unit,
                                    loadedText: loadedText, loadedMode: loadedMode,
                                    loadedValue: loadedValue)
    }

    func testValueToSend_AClearedOrUnparseableFieldIsNotSentAsZero() {
        // The dashboard sheet sent `Float(s) ?? 0` for these.
        XCTAssertNil(send(""))
        XCTAssertNil(send("  "))
        XCTAssertNil(send("abc"))
        XCTAssertNil(send("nan"))
        XCTAssertNil(send("inf"))
        XCTAssertNil(send("1e40"))  // overflows to infinity
    }

    func testValueToSend_ACommaIsTheDecimalPoint() {
        // A comma-decimal locale's decimal pad types "1,5"; Float() does not parse it.
        XCTAssertEqual(send("1,5", mode: 0, loadedText: "1.0", loadedMode: 0, loadedValue: 1), 1.5)
        XCTAssertEqual(send("152,5"), 152.5)
        XCTAssertNil(send("1,000.5"))
    }

    func testValueToSend_UnchangedTextKeepsTheStoredValue() {
        // 30 m shows as "98" ft; parsed back it would be 29.87 m, under the floor.
        XCTAssertEqual(send("98", unit: .imperial, loadedText: "98", loadedValue: 30), 30)
        // and 152.4 m (500 ft) shows as "152" m; parsed back it would move.
        XCTAssertEqual(send("152", loadedText: "152", loadedValue: 152.4), 152.4)
    }

    func testValueToSend_ChangedTextOrModeIsParsed() {
        XCTAssertEqual(send("200"), 200)
        XCTAssertEqual(send(" 200 "), 200)
        XCTAssertEqual(send("100", unit: .imperial)!, 30.48, accuracy: 0.001)
        // the same text in another mode is a new entry: channel 3's "0.0"
        // switched to altitude
        XCTAssertEqual(send("0.0", mode: 1, loadedText: "0.0", loadedMode: 0, loadedValue: 0), 0)
        XCTAssertFalse(PyroTriggerRule.accepts(mode: 1, value: 0))
        // a delay is not converted
        XCTAssertEqual(send("1.5", mode: 0, unit: .imperial, loadedText: "1.0", loadedMode: 0,
                            loadedValue: 1), 1.5)
    }

    // MARK: - The send hold-back

    private func feed(_ rocket: BLEDevice, _ json: String) {
        rocket.parseTelemetryData(json.data(using: .utf8))
    }

    func testSendPyroConfig_HoldsBackARefusedConfigAndDoesNotMirrorIt() {
        let rocket = BLEDevice(peripheral: nil, name: "TR-R-Test")
        // The OC's cache: the case where a sent config is mirrored at once.
        feed(rocket, #"{"type":"config_pyro","p2e":true,"p2m":1,"p2v":150.0,"src":"oc"}"#)
        let refused: [PyroChannelConfig] =
            [(true, 0, 0, 20, 60, 15, 15, false, 10, 10), (true, 1, 0, 20, 60, 15, 15, false, 10, 10),
             (false, 0, 0, 20, 60, 15, 15, false, 10, 10), (false, 0, 0, 20, 60, 15, 15, false, 10, 10)]
        XCTAssertFalse(rocket.sendPyroConfig(channels: refused))
        XCTAssertEqual(rocket.rocketConfig?.pyro2TriggerValue, 150,
                       "a held config never reaches the tiles")

        let good: [PyroChannelConfig] =
            [(true, 0, 0, 20, 60, 15, 15, false, 10, 10), (true, 1, 200, 20, 60, 15, 15, false, 10, 10),
             (false, 0, 0, 20, 60, 15, 15, false, 10, 10), (false, 0, 0, 20, 60, 15, 15, false, 10, 10)]
        XCTAssertTrue(rocket.sendPyroConfig(channels: good))
        XCTAssertEqual(rocket.rocketConfig?.pyro2TriggerValue, 200)
    }

    // MARK: - The sync

    /// A rocket holding a trigger the board refuses (a channel left mid-edit,
    /// or one from settings saved before the check): everything but the pyro
    /// config is sent and the app says so, rather than "This board has the
    /// rocket's settings". Send All holds it back, too. The board stays owed
    /// it: once corrected it goes by itself, and the board has the rocket's
    /// settings when its flight computer reports it.
    func testSendAll_HoldsBackARefusedPyroConfigAndSaysSo() {
        let rig = BoardRig(unitID: "boardA")
        rig.rocket("Atlas", own: [.camera]) {
            $0.pyro2Enabled = true; $0.pyro2TriggerMode = 1; $0.pyro2TriggerValue = 0
        }
        rig.connectAndReport()
        XCTAssertEqual(rig.sent, [.camera], "everything else still goes")
        XCTAssertEqual(rig.syncer.syncState, .failed(PyroTriggerRule.notSentText(channel: 2)))
        rig.takeWrites()
        XCTAssertEqual(rig.owed, [.pyro])

        rig.syncer.sendAllSettings()
        settleMainQueue()
        XCTAssertEqual(rig.payloads(of: 34), [], "no pyro config the rocket would refuse")
        XCTAssertEqual(rig.sent.count, 1 + ConfigGroup.allCases.count - 1)
        XCTAssertEqual(rig.syncer.syncState, .failed(PyroTriggerRule.notSentText(channel: 2)))

        rig.edit { $0.pyro2TriggerValue = 150 }
        XCTAssertEqual(rig.payloads(of: 34).count, 1)
        rig.takeWrites()
        XCTAssertEqual(rig.syncer.syncState, .confirmingPyro)
        rig.report("config_pyro", ["p2e": true, "p2m": 1, "p2v": 150.0])
        XCTAssertEqual(rig.syncer.syncState, .synced)
        XCTAssertEqual(rig.owed, [])
    }
}
