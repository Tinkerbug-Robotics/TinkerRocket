import XCTest
@testable import TinkerRocketApp

final class TelemetryDataTests: XCTestCase {

    // MARK: - JSON Decoding

    func testJSONDecode_NominalPayload() throws {
        // Uses the short keys defined in TelemetryData.CodingKeys
        // ("vol" for voltage, "st" for state, etc.) so the decoder wires
        // each field through decodeIfPresent.
        let json = """
        {
            "soc": 85.0,
            "vol": 3.85,
            "cur": 450.0,
            "lat": 33.7,
            "lon": -118.4,
            "st": "INFLIGHT",
            "nsat": 12,
            "gdop": 1.5,
            "q0": 0.707,
            "q1": 0.0,
            "q2": 0.0,
            "q3": 0.707
        }
        """.data(using: .utf8)!

        let telemetry = try JSONDecoder().decode(TelemetryData.self, from: json)

        let soc = try XCTUnwrap(telemetry.soc)
        let voltage = try XCTUnwrap(telemetry.voltage)
        let latitude = try XCTUnwrap(telemetry.latitude)
        XCTAssertEqual(soc, 85.0, accuracy: 0.1)
        XCTAssertEqual(voltage, 3.85, accuracy: 0.01)
        XCTAssertEqual(latitude, 33.7, accuracy: 1e-6)
        XCTAssertEqual(telemetry.state, "INFLIGHT")
    }

    /// #714: the flight-pack keys, and the one line the dashboards draw from them.
    func testJSONDecode_FlightPackFieldsAndTheirLine() throws {
        let t = try JSONDecoder().decode(TelemetryData.self, from: """
        {"bvol": 4.02, "pvol": 8.31, "pc1": 4.17, "pc2": 4.14}
        """.data(using: .utf8)!)
        XCTAssertEqual(try XCTUnwrap(t.pack_voltage), 8.31, accuracy: 0.001)
        XCTAssertEqual(try XCTUnwrap(t.pack_cell1), 4.17, accuracy: 0.001)
        XCTAssertEqual(t.packDisplay, "Flight pack 8.31 V · cells 4.17 / 4.14 V")

        // Cells more than 0.10 V apart earn a note; the row is never recoloured.
        let off = try JSONDecoder().decode(TelemetryData.self, from: """
        {"pvol": 7.90, "pc1": 4.15, "pc2": 3.75}
        """.data(using: .utf8)!)
        XCTAssertEqual(off.packDisplay, "Flight pack 7.90 V · cells 4.15 / 3.75 V · differ by 0.40 V")

        // A pack whose mid tap could not be read as a cell: the pack alone.
        let packOnly = try JSONDecoder().decode(TelemetryData.self, from: "{\"pvol\": 8.31}".data(using: .utf8)!)
        XCTAssertEqual(packOnly.packDisplay, "Flight pack 8.31 V")

        // No pack on the jack (the firmware omits the keys): nothing to draw.
        let none = try JSONDecoder().decode(TelemetryData.self, from: "{\"bvol\": 4.02}".data(using: .utf8)!)
        XCTAssertNil(none.packDisplay)
    }

    func testJSONDecode_IntFieldsTolerateFloatAndString() throws {
        // #571: completes the #293 hardening — EVERY integer key must survive
        // firmware-contract drift emitting it as a float or string. A strict
        // decode threw inside init(from:) and the caller's catch discarded the
        // WHOLE frame, so one off-type field (e.g. "rid" on a relayed frame)
        // made the rocket vanish from the BS dashboard instead of degrading a
        // single field.
        let json = """
        {"st":"INFLIGHT","nsat":7.0,"rid":"3","frx":"1000","fdr":2.0,
         "hch":"5","nidd":4.0,"h":"9","slrm":"120","ds":1.0}
        """.data(using: .utf8)!

        let t = try JSONDecoder().decode(TelemetryData.self, from: json)
        XCTAssertEqual(t.num_sats, 7)
        XCTAssertEqual(t.source_rocket_id, 3, "rid is the multi-rocket demux key")
        XCTAssertEqual(t.frames_rx, 1000)
        XCTAssertEqual(t.frames_drop, 2)
        XCTAssertEqual(t.hop_channel, 5)
        XCTAssertEqual(t.netid_drops, 4)
        XCTAssertNil(t.size_drops, "szd is absent from a healthy frame")
        XCTAssertEqual(t.sensor_health, 9)
        XCTAssertEqual(t.bs_log_silence_remaining_s, 120)
        XCTAssertEqual(t.data_status, .stale)
        XCTAssertEqual(t.state, "INFLIGHT", "frame must decode as a whole")
    }

    func testJSONDecode_HopStateKeys() throws {
        // #150: "hch" (current hop channel) and "nidd" (network-id
        // mismatch drops) ride the droppable tail of the telemetry JSON —
        // present only while hopping / after drops, so both decode paths
        // (present and absent) matter.
        let with = """
        {"st":"PRELAUNCH","hch":42,"nidd":7}
        """.data(using: .utf8)!
        let t1 = try JSONDecoder().decode(TelemetryData.self, from: with)
        XCTAssertEqual(t1.hop_channel, 42)
        XCTAssertEqual(t1.netid_drops, 7)

        let without = """
        {"st":"PRELAUNCH"}
        """.data(using: .utf8)!
        let t2 = try JSONDecoder().decode(TelemetryData.self, from: without)
        XCTAssertNil(t2.hop_channel, "fixed-mode frames omit hch entirely")
        XCTAssertNil(t2.netid_drops, "healthy-nid frames omit nidd entirely")
    }

    /// 2026-12-11: a rocket on 153, the base station on 240. The base station
    /// now sends the ID of the last frame it dropped ("nidh") with the count.
    func testJSONDecode_NetidHeard() throws {
        func decode(_ s: String) throws -> TelemetryData {
            try JSONDecoder().decode(TelemetryData.self, from: s.data(using: .utf8)!)
        }
        let t = try decode(#"{"st":"PRELAUNCH","nidd":37,"nidh":153}"#)
        XCTAssertEqual(t.netid_drops, 37)
        XCTAssertEqual(t.netid_heard, 153)
        XCTAssertEqual(try decode(#"{"st":"PRELAUNCH","nidd":2,"nidh":0}"#).netid_heard, 0,
                       "0 is a real ID (a device with no network set), not absent")
        XCTAssertNil(try decode(#"{"st":"PRELAUNCH","nidd":2}"#).netid_heard,
                     "older firmware sends the count alone")
        XCTAssertEqual(try decode(#"{"st":"PRELAUNCH","nidd":2,"nidh":"153"}"#).netid_heard, 153)
        let bogus = try decode(#"{"st":"PRELAUNCH","nidd":2,"nidh":"bogus"}"#)
        XCTAssertNil(bogus.netid_heard, "lenient like nidd")
        XCTAssertEqual(bogus.state, "PRELAUNCH", "an off-type nidh must not fail the frame")
    }

    /// 2026-12-11: the base station's noise scan (its boot scan, or one asked
    /// for) sends the seconds left ("bscn"); absent when no scan runs.
    func testJSONDecode_BaseScanSecondsLeft() throws {
        func decode(_ s: String) throws -> TelemetryData {
            try JSONDecoder().decode(TelemetryData.self, from: s.data(using: .utf8)!)
        }
        XCTAssertEqual(try decode(#"{"st":"READY","bscn":8}"#).bs_scan_s, 8)
        XCTAssertNil(try decode(#"{"st":"READY"}"#).bs_scan_s, "no scan, no key")
        XCTAssertEqual(try decode(#"{"st":"READY","bscn":"3"}"#).bs_scan_s, 3)
        let bogus = try decode(#"{"st":"READY","bscn":"bogus"}"#)
        XCTAssertNil(bogus.bs_scan_s)
        XCTAssertEqual(bogus.state, "READY", "an off-type bscn must not fail the frame")
    }

    /// 2026-12-24: the base station says which BOARD a relayed rocket number
    /// is ("rui", the unit ID from the rocket's name beacon).  The three
    /// cases stay three: an ID, "" for "cannot say right now", and no key.
    func testJSONDecode_RelayedBoardID() throws {
        func decode(_ s: String) throws -> TelemetryData {
            try JSONDecoder().decode(TelemetryData.self, from: s.data(using: .utf8)!)
        }
        XCTAssertEqual(try decode(#"{"rid":1,"rui":"a1b2c3d4","st":"READY"}"#).source_unit_id, "a1b2c3d4")
        XCTAssertEqual(try decode(#"{"rid":1,"rui":"","st":"READY"}"#).source_unit_id, "",
                       "empty is the base station taking its word back, not an absent key")
        XCTAssertNil(try decode(#"{"rid":1,"run":"Atlas","st":"READY"}"#).source_unit_id,
                     "an older base station or rocket sends no key")
        let bogus = try decode(#"{"rid":1,"rui":7,"st":"READY"}"#)
        XCTAssertNil(bogus.source_unit_id, "an off-type rui reads as not sent")
        XCTAssertEqual(bogus.state, "READY", "and must not fail the frame")
        XCTAssertEqual(bogus.source_rocket_id, 1)
    }

    func testJSONDecode_MissingOptionals_NoCrash() throws {
        let json = "{}".data(using: .utf8)!
        // Should not crash - optionals just nil, non-optionals fall back to
        // their defaults ("UNKNOWN", 0, false, …).
        let telemetry = try JSONDecoder().decode(TelemetryData.self, from: json)
        XCTAssertNil(telemetry.soc)
        XCTAssertNil(telemetry.latitude)
        XCTAssertEqual(telemetry.state, "UNKNOWN")
        XCTAssertEqual(telemetry.num_sats, 0)
    }

    // MARK: - Flight status bitfield (#138 MTU pack)

    /// "fs" packs 8 flags into one byte to keep the BLE notify under MTU.
    /// Bit layout must match TR_BLE_To_APP.cpp:buildTelemetryJSON.
    ///   b0=lnch b1=vapo b2=aapo b3=land
    ///   b4=pwr  b5=cam  b6=log  b7=bslog
    /// (b8 sim, b9 burnout, b10 this app's own latch, b11-12 noGnssReason, below)
    func testFlightStatusBits_AllBitsResolve() throws {
        // 0xFF — every flag should resolve true.
        let allSet = try JSONDecoder().decode(
            TelemetryData.self, from: #"{"fs":255}"#.data(using: .utf8)!)
        XCTAssertTrue(allSet.launch_flag)
        XCTAssertTrue(allSet.vel_apo)
        XCTAssertTrue(allSet.alt_apo)
        XCTAssertTrue(allSet.landed_flag)
        XCTAssertTrue(allSet.pwr_pin_on)
        XCTAssertTrue(allSet.camera_recording)
        XCTAssertTrue(allSet.logging_active)
        XCTAssertTrue(allSet.bs_logging_active)

        // 0x55 = 0b0101_0101 — even bits: lnch, aapo, pwr, log.
        // Verifies each computed property reads from its assigned bit
        // position (not e.g. an off-by-one bit-shift).
        let evenSet = try JSONDecoder().decode(
            TelemetryData.self, from: #"{"fs":85}"#.data(using: .utf8)!)
        XCTAssertTrue(evenSet.launch_flag)
        XCTAssertFalse(evenSet.vel_apo)
        XCTAssertTrue(evenSet.alt_apo)
        XCTAssertFalse(evenSet.landed_flag)
        XCTAssertTrue(evenSet.pwr_pin_on)
        XCTAssertFalse(evenSet.camera_recording)
        XCTAssertTrue(evenSet.logging_active)
        XCTAssertFalse(evenSet.bs_logging_active)
    }

    /// Missing "fs" key → all flags false (older firmware or BS-self frame
    /// with no flight context).  Must not crash.
    func testFlightStatusBits_MissingKey_AllFalse() throws {
        let json = "{}".data(using: .utf8)!
        let t = try JSONDecoder().decode(TelemetryData.self, from: json)
        XCTAssertEqual(t.flight_status_bits, 0)
        XCTAssertFalse(t.launch_flag)
        XCTAssertFalse(t.alt_apo)
        XCTAssertFalse(t.landed_flag)
        XCTAssertFalse(t.bs_logging_active)
    }

    // MARK: - Quaternion storage

    func testQuaternionToEuler_Identity() {
        // Identity quaternion: q=[1,0,0,0] -> roll/pitch/yaw = 0.
        // The roll/pitch/yaw computed properties reject near-zero norms so
        // we have to use a valid unit quaternion, not defaults.
        var telemetry = TelemetryData()
        telemetry.q0 = 1.0
        telemetry.q1 = 0.0
        telemetry.q2 = 0.0
        telemetry.q3 = 0.0

        XCTAssertEqual(try XCTUnwrap(telemetry.q0), 1.0, accuracy: 1e-6)
        XCTAssertEqual(try XCTUnwrap(telemetry.roll), 0.0, accuracy: 1e-3)
        XCTAssertEqual(try XCTUnwrap(telemetry.pitch), 0.0, accuracy: 1e-3)
        XCTAssertEqual(try XCTUnwrap(telemetry.yaw), 0.0, accuracy: 1e-3)
    }

    // MARK: - Sensor health scorecard (#303)

    /// Per-item state, matching firmware SensorHealthState (NA/OK/DEGRADED/BAD).
    private enum SH: Int { case na = 0, ok = 1, deg = 2, bad = 3 }

    /// Pack a "h" bitfield from per-item states.  Shifts mirror
    /// RocketComputerTypes.h SH_*_SHIFT (baro 0, imu 2, ekf 4, mag 6, gnss 8,
    /// batt 10, pyro1..4 at 12/14/16/18, storage 20).
    private func pack(baro: SH = .na, imu: SH = .na, ekf: SH = .na, mag: SH = .na,
                      gnss: SH = .na, batt: SH = .na, storage: SH = .na,
                      p1: SH = .na, p2: SH = .na, p3: SH = .na, p4: SH = .na) -> Int {
        baro.rawValue | (imu.rawValue << 2) | (ekf.rawValue << 4) | (mag.rawValue << 6)
            | (gnss.rawValue << 8) | (batt.rawValue << 10) | (storage.rawValue << 20)
            | (p1.rawValue << 12) | (p2.rawValue << 14) | (p3.rawValue << 16) | (p4.rawValue << 18)
    }
    private func decode(health: Int) throws -> TelemetryData {
        try JSONDecoder().decode(TelemetryData.self,
                                 from: "{\"h\":\(health)}".data(using: .utf8)!)
    }

    /// Raw-int bit positions, pinned independently of `pack` so a systematic
    /// shift error can't hide behind a matching bug in the test helper.
    func testSensorHealth_BitPositions() throws {
        XCTAssertEqual(try decode(health: 1 << 0).baroHealth, .ok)       // baro
        XCTAssertEqual(try decode(health: 1 << 2).imuHealth, .ok)        // imu
        XCTAssertEqual(try decode(health: 1 << 4).ekfHealth, .ok)        // ekf
        XCTAssertEqual(try decode(health: 1 << 6).magHealth, .ok)        // mag
        XCTAssertEqual(try decode(health: 1 << 8).gnssHealth, .ok)       // gnss
        XCTAssertEqual(try decode(health: 1 << 10).battHealth, .ok)      // battery
        XCTAssertEqual(try decode(health: 1 << 18).pyroHealth(channel: 4), .ok)  // pyro4
        XCTAssertEqual(try decode(health: 1 << 20).storageHealth, .ok)   // storage (#281/#278)
        // A single field set leaves everything else N/A (no bleed).
        let onlyGnss = try decode(health: 1 << 8)
        XCTAssertEqual(onlyGnss.baroHealth, .na)
        XCTAssertEqual(onlyGnss.pyroHealth(channel: 1), .na)
        // BAD encodes as 0b11 in-place (verifies the 2-bit mask).
        XCTAssertEqual(try decode(health: 3 << 4).ekfHealth, .bad)
        // #557: GNSS-absent degraded-flight flag at shift 22 (SH_BAD = active),
        // distinct from the gnss fix-health item at shift 8.
        XCTAssertTrue(try decode(health: 3 << 22).gnssAbsentMode)
        XCTAssertFalse(try decode(health: 1 << 8).gnssAbsentMode)   // fix health ≠ absent mode
        XCTAssertFalse(try decode(health: 0).gnssAbsentMode)
    }

    // MARK: - Why the navigation filter started without GNSS (fs bits 11-12)

    /// GNSS-absent mode as the firmware sends it: SH_BAD at shift 22.
    private static let absentHealth = 3 << 22

    private func decode(fs: Int, health: Int) throws -> TelemetryData {
        try JSONDecoder().decode(TelemetryData.self,
                                 from: "{\"fs\":\(fs),\"h\":\(health)}".data(using: .utf8)!)
    }

    /// The raw "fs" numbers of TR_BLE_To_APP.cpp (code << 11), pinned here apart
    /// from the shift in the code.  The same numbers are in the Android test and
    /// in tests/unit/test_no_gnss_why_wiring.py.
    func testNoGnssReason_EachCodeDecodes() throws {
        XCTAssertEqual(try decode(fs: 2048, health: Self.absentHealth).noGnssReason, .noAnswer)
        XCTAssertEqual(try decode(fs: 4096, health: Self.absentHealth).noGnssReason, .noFix)
        XCTAssertEqual(try decode(fs: 6144, health: Self.absentHealth).noGnssReason, .leftOut)
        // Beside every flag the firmware sends (bits 0-9), and the apps' own bit 10.
        XCTAssertEqual(try decode(fs: 4096 | 0x3FF, health: Self.absentHealth).noGnssReason, .noFix)
        XCTAssertEqual(try decode(fs: 4096 | 0x7FF, health: Self.absentHealth).noGnssReason, .noFix)
        XCTAssertNil(try decode(fs: 0x7FF, health: Self.absentHealth).noGnssReason)
    }

    /// Older firmware sends the mode and no reason, and the mode itself reads the
    /// same with every reason: an app that shows its banner on it goes on doing so.
    func testNoGnssReason_NilWithoutACodeAndTheModeStays() throws {
        let older = try decode(health: Self.absentHealth)      // no "fs" at all
        XCTAssertTrue(older.gnssAbsentMode)
        XCTAssertNil(older.noGnssReason)
        for fs in [0, 16, 2048, 4096, 6144] {
            XCTAssertTrue(try decode(fs: fs, health: Self.absentHealth).gnssAbsentMode, "fs \(fs)")
        }
    }

    /// The code means nothing outside the mode (a filter that started on a fix).
    func testNoGnssReason_NilOutsideTheMode() throws {
        for fs in [2048, 4096, 6144] {
            XCTAssertNil(try decode(fs: fs, health: 0).noGnssReason, "fs \(fs)")
            XCTAssertNil(try decode(fs: fs, health: 2 << 22).noGnssReason, "fs \(fs)")
        }
    }

    /// Bit 10 is this app's own past-apogee latch, and the flags keep their
    /// meaning beside a code.
    func testNoGnssReason_TouchesNoOtherFlag() throws {
        for fs in [2048, 4096, 6144] {
            let t = try decode(fs: fs, health: Self.absentHealth)
            XCTAssertFalse(t.past_apogee, "fs \(fs)")
            XCTAssertFalse(t.launch_flag || t.vel_apo || t.alt_apo || t.landed_flag || t.pwr_pin_on
                || t.camera_recording || t.logging_active || t.bs_logging_active
                || t.sim_active || t.burnout_flag, "fs \(fs)")
        }
    }

    // MARK: - Measured pyro continuity (SH_PYRO_MEAS_SHIFT, bits 24-30)

    /// The measured bits are UNGATED by pyro config, unlike pyroHealth — that
    /// asymmetry is the whole reason they exist (bench 2026-08-17: a ground
    /// test on a channel not armed for flight read CONT over direct BLE and
    /// "no reading" over LoRa, because only the LoRa carrier was config-gated).
    func testPyroMeasuredContinuity_BitPositionsAndStates() throws {
        // OK on ch1 (shift 24), BAD on ch4 (shift 30).
        XCTAssertEqual(try decode(health: 1 << 24).pyroMeasuredContinuity(channel: 1), .ok)
        XCTAssertEqual(try decode(health: 3 << 30).pyroMeasuredContinuity(channel: 4), .bad)
        // Reporting one channel leaves the others "not tested" (.na), NOT open.
        let onlyCh1 = try decode(health: 1 << 24)
        XCTAssertEqual(onlyCh1.pyroMeasuredContinuity(channel: 2), .na)
        // The measured field must not disturb the config-gated go/no-go bits:
        // a measured-open channel is NOT a "Do not fly" on its own.
        XCTAssertEqual(onlyCh1.pyroHealth(channel: 1), .na)
        XCTAssertNotEqual(try decode(health: 3 << 30).flightReadiness, .notReady)
    }

    /// Channel 4's measured bits are 30-31, and the firmware emits "h" through
    /// addInt — `snprintf("%d", (int)sensor_health)` — so a ch4 measured-open
    /// sets bit 31 and the JSON carries a NEGATIVE number. Swift decodes that
    /// into a negative Int and shifts it arithmetically; only the 2-bit mask
    /// keeps every channel correct. Pin it, because the day this silently
    /// breaks is the day a fired ch4 reports "not tested".
    func testPyroMeasuredContinuity_Channel4_NegativeWireValue() throws {
        // ch4 = BAD (0b11 << 30) = 0xC000_0000 -> int32 -1073741824
        let ch4Open = try JSONDecoder().decode(
            TelemetryData.self, from: #"{"h":-1073741824}"#.data(using: .utf8)!)
        XCTAssertEqual(ch4Open.pyroMeasuredContinuity(channel: 4), .bad)
        XCTAssertEqual(ch4Open.pyroMeasuredContinuity(channel: 1), .na)

        // ch1 = OK (0b01 << 24) alongside ch4 = BAD -> 0xC100_0000 = -1056964608.
        // The sign bit must not bleed into the lower channel's 2 bits.
        let both = try JSONDecoder().decode(
            TelemetryData.self, from: #"{"h":-1056964608}"#.data(using: .utf8)!)
        XCTAssertEqual(both.pyroMeasuredContinuity(channel: 1), .ok)
        XCTAssertEqual(both.pyroMeasuredContinuity(channel: 4), .bad)
        XCTAssertEqual(both.baroHealth, .na)      // low items unaffected
    }

    /// All-four-NA means the rocket predates the field: callers must fall back
    /// to pyroHealth rather than render "never tested" forever.
    func testPyroMeasuredContinuity_AbsentOnOlderFirmware_ReturnsNil() throws {
        // Config-gated pyro bits present, measured bits untouched.
        let legacy = try decode(health: 1 << 12)
        XCTAssertNil(legacy.pyroMeasuredContinuity(channel: 1))
        XCTAssertEqual(legacy.pyroHealth(channel: 1), .ok)
        // Out-of-range channels are nil even when the field is present.
        XCTAssertNil(try decode(health: 1 << 24).pyroMeasuredContinuity(channel: 5))
    }

    /// Missing "h" (older firmware / BS self-frame) → no scorecard, unknown.
    func testSensorHealth_MissingKey_Unknown() throws {
        let t = try JSONDecoder().decode(TelemetryData.self, from: "{}".data(using: .utf8)!)
        XCTAssertEqual(t.sensor_health, 0)
        XCTAssertFalse(t.hasSensorHealth)
        XCTAssertEqual(t.flightReadiness, .unknown)
    }

    /// Everything OK incl. EKF + GNSS, no pyros configured → green.
    func testReadiness_AllOK_Ready() throws {
        let t = try decode(health: pack(baro: .ok, imu: .ok, ekf: .ok, mag: .ok, gnss: .ok, batt: .ok))
        XCTAssertTrue(t.hasSensorHealth)
        XCTAssertEqual(t.flightReadiness, .ready)
        XCTAssertEqual(t.sensorHealthRows.count, 7)            // 6 core + Pyro, none enabled
    }

    /// #1766: readiness is judged on the sensors only on the pad (READY,
    /// PRELAUNCH, or no state received yet). LANDED says how to re-arm (a
    /// sim's: its Stop; a real flight's: a restart), INFLIGHT is "In
    /// flight", and anything else -- a state the firmware could not name
    /// included -- is "Do not fly", whatever the sensors say.
    func testReadiness_OffThePad_DoNotFly() throws {
        let allOK = pack(baro: .ok, imu: .ok, ekf: .ok, mag: .ok, gnss: .ok, batt: .ok)
        func at(_ st: String, h: Int? = nil, fs: Int = 0) throws -> TelemetryData {
            try JSONDecoder().decode(TelemetryData.self,
                                     from: "{\"h\":\(h ?? allOK),\"st\":\"\(st)\",\"fs\":\(fs)}".data(using: .utf8)!)
        }
        XCTAssertEqual(try at("READY").flightReadiness, .ready)
        XCTAssertEqual(try at("PRELAUNCH").flightReadiness, .ready)
        XCTAssertEqual(try decode(health: allOK).flightReadiness, .ready)   // no state received
        XCTAssertEqual(try at("UNKNOWN").flightReadiness, .notReady)        // received: not named
        let landed = try at("LANDED").flightReadiness
        XCTAssertEqual(landed, .landed)
        XCTAssertTrue(landed.label.hasPrefix("Do not fly") && landed.label.contains("restart"))
        let sim = try at("LANDED", fs: 0x100).flightReadiness              // NSF_SIM_ACTIVE
        XCTAssertEqual(sim, .landedSim)
        XCTAssertTrue(sim.label.hasPrefix("Do not fly") && sim.label.contains("Stop"))
        XCTAssertEqual(try at("INFLIGHT").flightReadiness, .inFlight)
        for st in ["INITIALIZATION", "INIT", "MAG_CAL", "SOMETHING_NEW"] {
            XCTAssertEqual(try at(st).flightReadiness, .notReady, st)
        }
        // the state is read before the sensors: LANDED with a hard fault is LANDED
        let bad = pack(baro: .bad, imu: .ok, ekf: .ok, gnss: .ok, batt: .ok)
        XCTAssertEqual(try at("LANDED", h: bad).flightReadiness, .landed)
        // a hard fault on the pad is still red, and no scorecard still waits
        XCTAssertEqual(try at("READY", h: bad).flightReadiness, .notReady)
        let none = try JSONDecoder().decode(TelemetryData.self, from: "{\"st\":\"LANDED\"}".data(using: .utf8)!)
        XCTAssertEqual(none.flightReadiness, .unknown)
    }

    /// Hard faults waiting won't fix → red "do not fly".
    func testReadiness_HardFaults_NotReady() throws {
        let baro = try decode(health: pack(baro: .bad, imu: .ok, ekf: .ok, gnss: .ok, batt: .ok))
        XCTAssertEqual(baro.flightReadiness, .notReady)
        let batt = try decode(health: pack(baro: .ok, imu: .ok, ekf: .ok, gnss: .ok, batt: .bad))
        XCTAssertEqual(batt.flightReadiness, .notReady)
        // A configured pyro with no continuity is a hard fault.
        let pyro = try decode(health: pack(baro: .ok, imu: .ok, ekf: .ok, gnss: .ok, batt: .ok, p1: .bad))
        XCTAssertEqual(pyro.pyroHealth(channel: 1), .bad)
        XCTAssertEqual(pyro.flightReadiness, .notReady)
    }

    /// EKF not converged or GNSS without a fix gate green down to amber, but
    /// aren't hard faults (you wait them out).
    func testReadiness_EkfOrGnssNotOK_Caution() throws {
        let ekf = try decode(health: pack(baro: .ok, imu: .ok, ekf: .deg, gnss: .ok, batt: .ok))
        XCTAssertEqual(ekf.flightReadiness, .caution)
        let gnss = try decode(health: pack(baro: .ok, imu: .ok, ekf: .ok, gnss: .bad, batt: .ok))
        XCTAssertEqual(gnss.flightReadiness, .caution)        // no fix → amber, not red
        // A configured-but-untested pyro is amber too.
        let pyro = try decode(health: pack(baro: .ok, imu: .ok, ekf: .ok, gnss: .ok, batt: .ok, p1: .deg))
        XCTAssertEqual(pyro.flightReadiness, .caution)
    }

    /// Flight-log storage (#281/#278): BAD (full/failing NAND) is a hard fault —
    /// the silent log-loss that motivated the verdict must read "do not fly".
    /// DEGRADED (low space) gates green down to amber; N/A (older firmware) is
    /// ignored so it can't strand the go/no-go.  A reported state adds a card row.
    func testReadiness_Storage() throws {
        let full = try decode(health: pack(baro: .ok, imu: .ok, ekf: .ok, gnss: .ok, batt: .ok, storage: .bad))
        XCTAssertEqual(full.storageHealth, .bad)
        XCTAssertEqual(full.flightReadiness, .notReady)
        let low = try decode(health: pack(baro: .ok, imu: .ok, ekf: .ok, gnss: .ok, batt: .ok, storage: .deg))
        XCTAssertEqual(low.flightReadiness, .caution)
        let ok = try decode(health: pack(baro: .ok, imu: .ok, ekf: .ok, mag: .ok, gnss: .ok, batt: .ok, storage: .ok))
        XCTAssertEqual(ok.flightReadiness, .ready)
        XCTAssertEqual(ok.sensorHealthRows.count, 8)         // 6 core + Pyro + Storage
        XCTAssertTrue(ok.sensorHealthRows.contains { $0.name == "Storage" })
        // N/A storage (older firmware / BS frame) is ignored: no row, still green.
        let naStor = try decode(health: pack(baro: .ok, imu: .ok, ekf: .ok, mag: .ok, gnss: .ok, batt: .ok))
        XCTAssertEqual(naStor.storageHealth, .na)
        XCTAssertEqual(naStor.flightReadiness, .ready)
        XCTAssertFalse(naStor.sensorHealthRows.contains { $0.name == "Storage" })
    }

    /// Mag is advisory — BAD mag with everything else OK still recommends fly.
    func testReadiness_MagAdvisory_DoesNotGate() throws {
        let t = try decode(health: pack(baro: .ok, imu: .ok, ekf: .ok, mag: .bad, gnss: .ok, batt: .ok))
        XCTAssertEqual(t.magHealth, .bad)
        XCTAssertEqual(t.flightReadiness, .ready)
    }

    // MARK: - GNSS board IMU ("gi")

    /// `"h"` plus an optional `"gi"`; a nil `gi` leaves the key out entirely,
    /// the way older firmware and a v5 rocket or base station send the frame.
    private func decode(health: Int, gi: String?) throws -> TelemetryData {
        let giPart = gi.map { ",\"gi\":\($0)" } ?? ""
        return try JSONDecoder().decode(TelemetryData.self,
                                        from: "{\"h\":\(health)\(giPart)}".data(using: .utf8)!)
    }

    /// `"h"` and `"gi"` plus an optional `"gw"`; nil leaves a key out entirely,
    /// the way a base station and older firmware on either board send the frame.
    private func decode(health: Int, gi: String?, gw: String?) throws -> TelemetryData {
        let giPart = gi.map { ",\"gi\":\($0)" } ?? ""
        let gwPart = gw.map { ",\"gw\":\($0)" } ?? ""
        return try JSONDecoder().decode(TelemetryData.self,
                                        from: "{\"h\":\(health)\(giPart)\(gwPart)}".data(using: .utf8)!)
    }

    /// The GNSS IMU dot's text, word for word, identical on Android
    /// (TelemetryDataTest): green's hint, the colour's own line when there is
    /// no reason ("gw" absent or unknown), and the line for each reason code.
    private static let gnssImuGreenLine = "The GNSS board's IMU is fully aiding its tracking loops."
    private static let gnssImuAmberLine = "The GNSS board's IMU isn't fully aiding yet."
    private static let gnssImuRedLine = "The GNSS board's IMU isn't aiding."
    private static let gnssImuReasonLines: [Int: String] = [
        1: "Waiting for the GNSS board to report on its IMU.",
        2: "The GNSS board's IMU is starting.",
        3: "The GNSS board's IMU starts aiding once the board has a fix.",
        4: "The GNSS board's IMU is getting ready to aid. Keep the rocket still.",
        5: "The GNSS board doesn't know how it's mounted, so its IMU can't fully aid. Run Accelerometer Calibration in Settings.",
        6: "The GNSS board's IMU aids the vertical only until the flight computer's attitude and heading are ready. Check the Nav and Mag dots.",
        7: "The GNSS board's IMU aids the vertical only while it checks the flight computer's attitude.",
        8: "The GNSS board's mounting doesn't match the flight computer's attitude, so its IMU aids the vertical only. If the board moved, rerun Accelerometer Calibration.",
        9: "The GNSS board's IMU is off or didn't start, so it won't aid. Restart the flight computer; if the dot stays red, check the GNSS board's settings.",
        10: "The GNSS board's IMU runs but won't aid: its settings keep it out, or it failed its at-rest check. Keep the rocket still and restart the flight computer; if the dot stays red, check the GNSS board's settings.",
        11: "The GNSS board's IMU failed its at-rest check, so it won't aid. Keep the rocket still and restart the flight computer; if the dot stays red, rerun Accelerometer Calibration before flying.",
        12: "The GNSS board stopped using its IMU when its data dropped out. If the dot stays red on the pad, restart the flight computer.",
    ]

    /// "gi" is a plain integer with the SensorHealth values, not a bitfield.
    /// Absent = not applicable; so is a value this build does not know.
    func testGnssImu_KeyDecodes() throws {
        let absent = try decode(health: 1, gi: nil)
        XCTAssertNil(absent.gnss_imu_state)
        XCTAssertEqual(absent.gnssImuHealth, .na)
        XCTAssertEqual(try decode(health: 1, gi: "0").gnssImuHealth, .na)
        XCTAssertEqual(try decode(health: 1, gi: "1").gnssImuHealth, .ok)
        XCTAssertEqual(try decode(health: 1, gi: "2").gnssImuHealth, .degraded)
        XCTAssertEqual(try decode(health: 1, gi: "3").gnssImuHealth, .bad)
        XCTAssertEqual(try decode(health: 1, gi: "3").gnss_imu_state, 3)
        // Out of range reads as N/A (hidden), not as a state it isn't.
        XCTAssertEqual(try decode(health: 1, gi: "4").gnssImuHealth, .na)
        XCTAssertEqual(try decode(health: 1, gi: "-1").gnssImuHealth, .na)
        // #571 tolerance: a float or string on the wire still decodes, and
        // never costs the rest of the frame.
        XCTAssertEqual(try decode(health: 1, gi: "2.0").gnssImuHealth, .degraded)
        let str = try decode(health: 1, gi: "\"1\"")
        XCTAssertEqual(str.gnssImuHealth, .ok)
        XCTAssertEqual(str.baroHealth, .ok)
        // "gi" lives outside "h": it must not leak into any bitfield item.
        let giOnly = try decode(health: 0, gi: "3")
        XCTAssertEqual(giOnly.sensor_health, 0)
        XCTAssertEqual(giOnly.magHealth, .na)
        XCTAssertFalse(giOnly.hasSensorHealth)
    }

    /// The row appears only when "gi" is present and not 0, right after Mag
    /// (its advisory sibling), with the matching state and plain-language line:
    /// with no "gw", amber and red get the colour's own line.
    func testGnssImu_RowOnlyWhenPresentAndNonZero() throws {
        let h = pack(baro: .ok, imu: .ok, ekf: .ok, mag: .ok, gnss: .ok, batt: .ok, storage: .ok)
        for gi in [nil, "0"] {
            let t = try decode(health: h, gi: gi)
            XCTAssertFalse(t.sensorHealthRows.contains { $0.name == "GNSS IMU" }, "gi \(gi ?? "absent")")
            XCTAssertEqual(t.sensorHealthRows.count, 8, "6 core + Pyro + Storage")
        }
        let expected: [(String, TelemetryData.SensorHealth, String)] = [
            ("1", .ok, Self.gnssImuGreenLine),
            ("2", .degraded, Self.gnssImuAmberLine),
            ("3", .bad, Self.gnssImuRedLine),
        ]
        for (gi, state, detail) in expected {
            let t = try decode(health: h, gi: gi)
            XCTAssertEqual(t.sensorHealthRows.map(\.name),
                           ["Pyro", "Battery", "Storage", "GNSS", "Mag", "Nav", "GNSS IMU", "IMU", "Baro"])
            let row = try XCTUnwrap(t.sensorHealthRows.first { $0.name == "GNSS IMU" })
            XCTAssertEqual(row.state, state)
            XCTAssertEqual(row.detail, detail)
        }
        // The other rows carry no line of their own.
        let t = try decode(health: h, gi: "1")
        XCTAssertTrue(t.sensorHealthRows.filter { $0.name != "GNSS IMU" }.allSatisfy { $0.detail == nil })
        XCTAssertNil(TelemetryData.gnssImuHealthDetail(.na))
    }

    /// Advisory only, like Mag: no "gi" value moves the go/no-go verdict, in
    /// any of its four outcomes, and neither does the reason beside it ("gw").
    func testGnssImu_NeverChangesReadiness() throws {
        let cases: [(Int, TelemetryData.FlightReadiness)] = [
            (pack(baro: .ok, imu: .ok, ekf: .ok, mag: .ok, gnss: .ok, batt: .ok, storage: .ok), .ready),
            (pack(baro: .ok, imu: .ok, ekf: .deg, mag: .ok, gnss: .ok, batt: .ok), .caution),
            (pack(baro: .ok, imu: .bad, ekf: .ok, mag: .ok, gnss: .ok, batt: .ok), .notReady),
            (0, .unknown),
        ]
        for (h, verdict) in cases {
            for gi in [nil, "0", "1", "2", "3", "4"] {
                XCTAssertEqual(try decode(health: h, gi: gi).flightReadiness, verdict,
                               "h \(h), gi \(gi ?? "absent")")
                for gw in ["1", "6", "9", "10", "11", "12", "13", "\"x\""] {
                    XCTAssertEqual(try decode(health: h, gi: gi, gw: gw).flightReadiness, verdict,
                                   "h \(h), gi \(gi ?? "absent"), gw \(gw)")
                }
            }
        }
    }

    // MARK: - Why the GNSS board's IMU dot is amber or red ("gw")

    /// "gw" is the flight computer's reason code (FCS_GNSS_IMU_WHY_*), a plain
    /// integer beside "gi".  Absent: no reason, so the colour's own line.  Each
    /// code 1-12 has its line; a code this build does not know (13 and up from
    /// a newer out computer, or 0, which is never sent) gets the colour's own
    /// line.
    func testGnssImu_ReasonKeyDecodes() throws {
        let absent = try decode(health: 1, gi: "2", gw: nil)
        XCTAssertNil(absent.gnss_imu_why)
        XCTAssertEqual(absent.gnssImuReasonLine, Self.gnssImuAmberLine)
        XCTAssertEqual(try decode(health: 1, gi: "3", gw: nil).gnssImuReasonLine, Self.gnssImuRedLine)

        XCTAssertEqual(Self.gnssImuReasonLines.keys.sorted(), Array(1...12))
        for (why, line) in Self.gnssImuReasonLines {
            for gi in ["2", "3"] {
                let t = try decode(health: 1, gi: gi, gw: "\(why)")
                XCTAssertEqual(t.gnss_imu_why, why)
                XCTAssertEqual(t.gnssImuReasonLine, line, "gi \(gi), gw \(why)")
            }
        }
        for gw in ["0", "13", "255", "-1"] {
            XCTAssertEqual(try decode(health: 1, gi: "2", gw: gw).gnssImuReasonLine,
                           Self.gnssImuAmberLine, "gw \(gw)")
            XCTAssertEqual(try decode(health: 1, gi: "3", gw: gw).gnssImuReasonLine,
                           Self.gnssImuRedLine, "gw \(gw)")
        }
        // #571 tolerance: a float or string on the wire still decodes, and
        // never costs the rest of the frame; one that is no number at all
        // reads as no reason.
        XCTAssertEqual(try decode(health: 1, gi: "3", gw: "9.0").gnssImuReasonLine,
                       Self.gnssImuReasonLines[9])
        let str = try decode(health: 1, gi: "2", gw: "\"6\"")
        XCTAssertEqual(str.gnss_imu_why, 6)
        XCTAssertEqual(str.gnssImuReasonLine, Self.gnssImuReasonLines[6])
        XCTAssertEqual(str.baroHealth, .ok)
        let junk = try decode(health: 1, gi: "2", gw: "\"x\"")
        XCTAssertNil(junk.gnss_imu_why)
        XCTAssertEqual(junk.gnssImuHealth, .degraded)
        XCTAssertEqual(junk.gnssImuReasonLine, Self.gnssImuAmberLine)
        // "gw" lives outside "h" and only explains "gi": it changes neither.
        let gwOnly = try decode(health: 0, gi: nil, gw: "9")
        XCTAssertEqual(gwOnly.sensor_health, 0)
        XCTAssertFalse(gwOnly.hasSensorHealth)
        XCTAssertEqual(gwOnly.gnssImuHealth, .na)
        XCTAssertNil(gwOnly.gnssImuReasonLine)
        XCTAssertEqual(try decode(health: 1, gi: "2", gw: "11").gnssImuHealth, .degraded)
        XCTAssertEqual(try decode(health: 1, gi: "1", gw: "9").gnssImuHealth, .ok)
    }

    /// The line under the dots shows only while the GNSS IMU dot is amber or
    /// red, and it is the dot's VoiceOver hint word for word.  Green keeps its
    /// own hint and no line, whatever "gw" says; no dot, no line.  A base
    /// station never sends "gw", so over one the colour's own line shows.
    func testGnssImu_ReasonLineOnlyWhenAmberOrRed() throws {
        let h = pack(baro: .ok, imu: .ok, ekf: .ok, mag: .ok, gnss: .ok, batt: .ok, storage: .ok)
        let green = try decode(health: h, gi: "1", gw: "9")
        XCTAssertNil(green.gnssImuReasonLine)
        XCTAssertEqual(green.sensorHealthRows.first { $0.name == "GNSS IMU" }?.detail, Self.gnssImuGreenLine)
        for gi in [nil, "0", "4"] {
            let t = try decode(health: h, gi: gi, gw: "9")
            XCTAssertNil(t.gnssImuReasonLine, "gi \(gi ?? "absent")")
            XCTAssertFalse(t.sensorHealthRows.contains { $0.name == "GNSS IMU" }, "gi \(gi ?? "absent")")
        }
        // The IMU off: red, its line, and the dot's hint is the same sentence.
        let off = try decode(health: h, gi: "3", gw: "9")
        XCTAssertEqual(off.gnssImuReasonLine, Self.gnssImuReasonLines[9])
        let row = try XCTUnwrap(off.sensorHealthRows.first { $0.name == "GNSS IMU" })
        XCTAssertEqual(row.state, .bad)
        XCTAssertEqual(row.detail, off.gnssImuReasonLine)
        // Amber or red, with a reason, an unknown one or none: the line is the hint.
        for gi in ["2", "3"] {
            for gw in [nil, "1", "6", "10", "13"] {
                let t = try decode(health: h, gi: gi, gw: gw)
                let line = try XCTUnwrap(t.gnssImuReasonLine, "gi \(gi), gw \(gw ?? "absent")")
                XCTAssertEqual(t.sensorHealthRows.first { $0.name == "GNSS IMU" }?.detail, line,
                               "gi \(gi), gw \(gw ?? "absent")")
            }
        }
        // A base-station link: "gi" every 3 s, never "gw".
        XCTAssertEqual(try decode(health: h, gi: "2", gw: nil).gnssImuReasonLine, Self.gnssImuAmberLine)
        XCTAssertEqual(try decode(health: h, gi: "3", gw: nil).gnssImuReasonLine, Self.gnssImuRedLine)
        // The sentence alone: a reason never changes green or N/A.
        XCTAssertEqual(TelemetryData.gnssImuHealthDetail(.ok, why: 9), Self.gnssImuGreenLine)
        XCTAssertNil(TelemetryData.gnssImuHealthDetail(.na, why: 9))
        XCTAssertEqual(TelemetryData.gnssImuHealthDetail(.degraded), Self.gnssImuAmberLine)
        XCTAssertEqual(TelemetryData.gnssImuHealthDetail(.bad), Self.gnssImuRedLine)
        XCTAssertEqual(TelemetryData.gnssImuHealthDetail(.bad, why: 12), Self.gnssImuReasonLines[12])
    }

    // MARK: - AUTO mounting confirmed on the pad ("mo", #1755)

    /// `"h"` plus optional `"gi"` and `"mo"`; nil leaves a key out entirely, the
    /// way older firmware, a manual code, a rocket off the pad and an older base
    /// station send the frame.
    private func decode(health: Int, gi: String? = nil, mo: String?) throws -> TelemetryData {
        let giPart = gi.map { ",\"gi\":\($0)" } ?? ""
        let moPart = mo.map { ",\"mo\":\($0)" } ?? ""
        return try JSONDecoder().decode(TelemetryData.self,
                                        from: "{\"h\":\(health)\(giPart)\(moPart)}".data(using: .utf8)!)
    }

    private static let mountOkDetail =
        "The board found which way its nose points from a still moment on the pad in the last 30 s."
    private static let mountDegradedDetail =
        "The AUTO mounting has not been confirmed by a still moment on the pad in the last 30 s:"
        + " let the rocket sit still on the rail, or set a manual mounting code."

    /// "mo" is a plain integer with the SensorHealth values, not a bitfield.
    /// Absent = not applicable; so is a value this build does not know.
    func testMount_KeyDecodes() throws {
        let absent = try decode(health: 1, mo: nil)
        XCTAssertNil(absent.mount_state)
        XCTAssertEqual(absent.mountHealth, .na)
        XCTAssertEqual(try decode(health: 1, mo: "0").mountHealth, .na)
        XCTAssertEqual(try decode(health: 1, mo: "1").mountHealth, .ok)
        XCTAssertEqual(try decode(health: 1, mo: "2").mountHealth, .degraded)
        XCTAssertEqual(try decode(health: 1, mo: "2").mount_state, 2)
        // Out of range reads as N/A (hidden), not as a state it isn't.
        XCTAssertEqual(try decode(health: 1, mo: "4").mountHealth, .na)
        XCTAssertEqual(try decode(health: 1, mo: "-1").mountHealth, .na)
        // #571 tolerance: a float or string on the wire still decodes, and
        // never costs the rest of the frame.
        XCTAssertEqual(try decode(health: 1, mo: "2.0").mountHealth, .degraded)
        let str = try decode(health: 1, mo: "\"1\"")
        XCTAssertEqual(str.mountHealth, .ok)
        XCTAssertEqual(str.baroHealth, .ok)
        // "mo" lives outside "h" and apart from "gi": neither leaks into the other.
        let both = try decode(health: 0, gi: "3", mo: "1")
        XCTAssertEqual(both.sensor_health, 0)
        XCTAssertEqual(both.gnssImuHealth, .bad)
        XCTAssertEqual(both.mountHealth, .ok)
        XCTAssertFalse(both.hasSensorHealth)
        XCTAssertEqual(try decode(health: 1, gi: "2", mo: nil).mountHealth, .na)
        XCTAssertEqual(try decode(health: 1, gi: nil, mo: "2").gnssImuHealth, .na)
    }

    /// The row appears only when "mo" is present and not 0, after the GNSS
    /// board's IMU and before Storage, with the plain-language line.
    func testMount_RowOnlyWhenPresentAndNonZero() throws {
        let h = pack(baro: .ok, imu: .ok, ekf: .ok, mag: .ok, gnss: .ok, batt: .ok, storage: .ok)
        for mo in [nil, "0"] {
            let t = try decode(health: h, mo: mo)
            XCTAssertFalse(t.sensorHealthRows.contains { $0.name == "Mounting" }, "mo \(mo ?? "absent")")
            XCTAssertEqual(t.sensorHealthRows.count, 8, "6 core + Pyro + Storage")
        }
        let expected: [(String, TelemetryData.SensorHealth, String)] = [
            ("1", .ok, Self.mountOkDetail),
            ("2", .degraded, Self.mountDegradedDetail),
        ]
        for (mo, state, detail) in expected {
            let t = try decode(health: h, mo: mo)
            XCTAssertEqual(t.sensorHealthRows.map(\.name),
                           ["Pyro", "Battery", "Storage", "GNSS", "Mag", "Nav", "Mounting", "IMU", "Baro"])
            let row = try XCTUnwrap(t.sensorHealthRows.first { $0.name == "Mounting" })
            XCTAssertEqual(row.state, state)
            XCTAssertEqual(row.detail, detail)
            let withGi = try decode(health: h, gi: "1", mo: mo)
            XCTAssertEqual(withGi.sensorHealthRows.map(\.name),
                           ["Pyro", "Battery", "Storage", "GNSS", "Mag", "Nav", "Mounting", "GNSS IMU", "IMU", "Baro"])
        }
        XCTAssertEqual(TelemetryData.mountHealthDetail(.ok), Self.mountOkDetail)
        XCTAssertEqual(TelemetryData.mountHealthDetail(.degraded), Self.mountDegradedDetail)
        XCTAssertNil(TelemetryData.mountHealthDetail(.na))
    }

    /// A mounting not confirmed lately holds "Ready to fly" to amber, never red;
    /// confirmed or N/A, it changes nothing.
    func testMount_DegradedGatesGreenToAmberNeverRed() throws {
        let allOK = pack(baro: .ok, imu: .ok, ekf: .ok, mag: .ok, gnss: .ok, batt: .ok, storage: .ok)
        XCTAssertEqual(try decode(health: allOK, mo: nil).flightReadiness, .ready)
        XCTAssertEqual(try decode(health: allOK, mo: "0").flightReadiness, .ready)
        XCTAssertEqual(try decode(health: allOK, mo: "1").flightReadiness, .ready)
        XCTAssertEqual(try decode(health: allOK, mo: "2").flightReadiness, .caution)
        // An unknown value reads N/A: ignored, not amber.
        XCTAssertEqual(try decode(health: allOK, mo: "4").flightReadiness, .ready)
        // Never red: even 3, a state the flight computer does not send, stays amber.
        XCTAssertEqual(try decode(health: allOK, mo: "3").flightReadiness, .caution)
        // It does not lift a verdict either: red stays red, amber stays amber,
        // and no scorecard stays unknown.
        let red = pack(baro: .ok, imu: .bad, ekf: .ok, mag: .ok, gnss: .ok, batt: .ok)
        let amber = pack(baro: .ok, imu: .ok, ekf: .deg, mag: .ok, gnss: .ok, batt: .ok)
        for mo in [nil, "0", "1", "2", "3"] {
            XCTAssertEqual(try decode(health: red, mo: mo).flightReadiness, .notReady, "mo \(mo ?? "absent")")
            XCTAssertEqual(try decode(health: amber, mo: mo).flightReadiness, .caution, "mo \(mo ?? "absent")")
            XCTAssertEqual(try decode(health: 0, mo: mo).flightReadiness, .unknown, "mo \(mo ?? "absent")")
        }
        // The GNSS board's IMU stays advisory beside it.
        XCTAssertEqual(try decode(health: allOK, gi: "3", mo: "1").flightReadiness, .ready)
    }

    /// Unconfigured pyros (N/A) are ignored; configured ones add a card row.
    func testSensorHealthRows_OnlyConfiguredPyros() throws {
        let none = try decode(health: pack(baro: .ok, imu: .ok))
        // One grey dot for the four of them, first (user, 2026-12-28).
        XCTAssertEqual(none.sensorHealthRows.first?.name, "Pyro")
        XCTAssertEqual(none.sensorHealthRows.first?.state, .na)
        XCTAssertEqual(none.sensorHealthRows.count, 1 + 6)
        let two = try decode(health: pack(baro: .ok, imu: .ok, p1: .ok, p3: .bad))
        XCTAssertEqual(two.sensorHealthRows.count, 6 + 2)
        XCTAssertTrue(two.sensorHealthRows.contains { $0.name == "Pyro 1" })
        XCTAssertTrue(two.sensorHealthRows.contains { $0.name == "Pyro 3" })
        XCTAssertFalse(two.sensorHealthRows.contains { $0.name == "Pyro 2" || $0.name == "Pyro" })
    }

    // MARK: - MTU trim flag (#282)

    /// The base station sets "tr":1 when a worst-case in-flight frame was
    /// trimmed to fit the BLE MTU window.  Absent "tr" must read as not-trimmed
    /// (older firmware never emits it); a present "tr":1 flips the flag without
    /// disturbing the fields that did make it through.
    func testTrimFlag_DecodesAndDefaultsFalse() throws {
        let plain = try JSONDecoder().decode(
            TelemetryData.self, from: #"{"st":"INFLIGHT"}"#.data(using: .utf8)!)
        XCTAssertFalse(plain.fields_trimmed)

        let trimmed = try JSONDecoder().decode(
            TelemetryData.self, from: #"{"st":"INFLIGHT","fs":7,"tr":1}"#.data(using: .utf8)!)
        XCTAssertTrue(trimmed.fields_trimmed)
        XCTAssertEqual(trimmed.state, "INFLIGHT")
        XCTAssertTrue(trimmed.launch_flag)   // tail trim must not corrupt earlier fields
    }

    /// "tr":1 says a Tier 1 field was left out (and is all older firmware
    /// sends); "tr":2 says Tier 1 arrived whole and only the tail went. Both
    /// are trimmed frames; only 1 is a Tier 1 trim. A value this app predates
    /// reads as the vital case, not the quiet one.
    func testTrimFlag_TwoMeansTier1Whole() throws {
        func decode(_ json: String) throws -> TelemetryData {
            try JSONDecoder().decode(TelemetryData.self, from: json.data(using: .utf8)!)
        }
        let plain = try decode(#"{"st":"READY"}"#)
        XCTAssertFalse(plain.tier1_trimmed)

        let vital = try decode(#"{"st":"READY","tr":1}"#)
        XCTAssertTrue(vital.fields_trimmed)
        XCTAssertTrue(vital.tier1_trimmed)

        let tail = try decode(#"{"st":"READY","nsat":15,"tr":2}"#)
        XCTAssertTrue(tail.fields_trimmed)
        XCTAssertFalse(tail.tier1_trimmed)
        XCTAssertEqual(tail.num_sats, 15)

        let future = try decode(#"{"st":"READY","tr":3}"#)
        XCTAssertTrue(future.fields_trimmed)
        XCTAssertTrue(future.tier1_trimmed)
    }

    /// On a frame marked "tr":1 the pre-flight checklist judges the flags and
    /// the satellite count only when their own keys came, so the decoder says
    /// whether "fs" and "nsat" were in the frame.  A zero that was sent is
    /// not a key that did not fit.
    func testTheFlagsAndSatelliteKeysAreMarkedWhenTheyCome() throws {
        func decode(_ json: String) throws -> TelemetryData {
            try JSONDecoder().decode(TelemetryData.self, from: json.data(using: .utf8)!)
        }
        let sent = try decode(#"{"st":"READY","fs":0,"nsat":0,"tr":1}"#)
        XCTAssertTrue(sent.flags_received)
        XCTAssertTrue(sent.num_sats_received)
        XCTAssertEqual(sent.flight_status_bits, 0)
        XCTAssertEqual(sent.num_sats, 0)

        // Neither fit: the same zeros, and neither is marked.
        let cut = try decode(#"{"st":"READY","tr":1}"#)
        XCTAssertFalse(cut.flags_received)
        XCTAssertFalse(cut.num_sats_received)
        XCTAssertEqual(cut.flight_status_bits, 0)
        XCTAssertEqual(cut.num_sats, 0)

        // Each key marks its own value only.
        let flagsOnly = try decode(#"{"st":"READY","fs":64,"tr":1}"#)
        XCTAssertTrue(flagsOnly.flags_received)
        XCTAssertFalse(flagsOnly.num_sats_received)
        let satsOnly = try decode(#"{"st":"READY","nsat":9,"tr":1}"#)
        XCTAssertFalse(satsOnly.flags_received)
        XCTAssertTrue(satsOnly.num_sats_received)

        // Sent as a float or a string (#571), the key still came.
        let drift = try decode(#"{"st":"READY","fs":"64","nsat":9.0}"#)
        XCTAssertTrue(drift.flags_received)
        XCTAssertTrue(drift.num_sats_received)
        XCTAssertTrue(drift.logging_active)
        XCTAssertEqual(drift.num_sats, 9)
    }

    /// #95: only the base station's periodic re-push and a rocket that is not
    /// live send "ds".  A frame without the key is live, as every frame from
    /// older firmware is.
    func testAFrameWithNoStatusKeyDecodesAsLive() throws {
        func decode(_ json: String) throws -> TelemetryData {
            try JSONDecoder().decode(TelemetryData.self, from: json.data(using: .utf8)!)
        }
        XCTAssertEqual(try decode(#"{"st":"READY","fs":64}"#).data_status, .live)
        XCTAssertEqual(try decode(#"{"st":"READY","fs":64,"ds":0}"#).data_status, .live)
        // The key, when it comes, is read.
        XCTAssertEqual(try decode(#"{"st":"READY","fs":64,"ds":1}"#).data_status, .stale)
        XCTAssertEqual(try decode(#"{"st":"READY","fs":64,"ds":2}"#).data_status, .syncing)
    }

    // MARK: - Relayed IMU orientation (#390: "imo" = (mode << 5) | code)

    private func decodeIMO(_ imo: Int?) throws -> TelemetryData {
        let body = imo.map { "\"imo\": \($0)," } ?? ""
        let json = "{ \(body) \"st\": \"PRELAUNCH\" }".data(using: .utf8)!
        return try JSONDecoder().decode(TelemetryData.self, from: json)
    }

    func testRelayedOrientation_AutoSnapCode() throws {
        // mode 3 (auto), code 21 = -Z r90: (3 << 5) | 21 = 117
        let t = try decodeIMO(117)
        XCTAssertEqual(t.relayedOrientationMode, .autoSnap)
        XCTAssertEqual(t.relayedOrientationName, "-Z r90")
    }

    func testRelayedOrientation_ManualAndDefault() throws {
        let manual = try decodeIMO((2 << 5) | 0)     // manual, +X
        XCTAssertEqual(manual.relayedOrientationMode, .manual)
        XCTAssertEqual(manual.relayedOrientationName, "+X")

        let def = try decodeIMO((1 << 5) | 0)        // default mounting
        XCTAssertEqual(def.relayedOrientationMode, .defaultMounting)
        XCTAssertEqual(def.relayedOrientationName, "+X")
    }

    func testRelayedOrientation_AutoExactSentinel() throws {
        // Code 31 = auto-exact, no discrete code — must still produce a
        // non-empty name (the IMU card's line gates on it), not "?" or "".
        let t = try decodeIMO((3 << 5) | 31)
        XCTAssertEqual(t.relayedOrientationMode, .autoExact)
        XCTAssertEqual(t.relayedOrientationName, "custom")
    }

    func testRelayedOrientation_AbsentOrLegacyIsUnknown() throws {
        // Missing key (pre-#390 rocket firmware / trimmed tail) → unknown,
        // empty name → the BS view renders no orientation line at all.
        let absent = try decodeIMO(nil)
        XCTAssertEqual(absent.relayedOrientationMode, .unknown)
        XCTAssertEqual(absent.relayedOrientationName, "")

        // Wire mode 0 should never be emitted, but a zero must not render
        // as a confident "+X default".
        let zero = try decodeIMO(0)
        XCTAssertEqual(zero.relayedOrientationMode, .unknown)
        XCTAssertEqual(zero.relayedOrientationName, "")
    }

    func testSocDisplayNeverShowsANegativePercent() {
        // A rocket on USB sits below the 2S curve, so the OC clamps SOC to 0
        // before packing. The i16 spans -25...125% for headroom, so an exact
        // 0% comes back as -0.00077 and printed as "-0.0%" on the dashboard.
        func display(_ soc: Float?) -> String {
            var t = TelemetryData()
            t.soc = soc
            return t.socDisplay
        }

        // The one that actually shipped: the OC prints SOC to one decimal,
        // so an exact 0% arrives as the literal -0.0, which is == 0 and so
        // survives any clamp untouched.
        XCTAssertEqual(display(-0.0), "0.0%")
        XCTAssertEqual(display(-0.00077), "0.0%")
        XCTAssertEqual(display(-25), "0.0%")
        XCTAssertEqual(display(125), "100.0%")
        // In-range values are untouched, and absent stays absent.
        XCTAssertEqual(display(42.5), "42.5%")
        XCTAssertEqual(display(nil), "—")
    }

    // MARK: - #552 GNSS horizontal accuracy

    /// The field that says when to distrust a velocity derived by differencing
    /// successive GNSS fixes.
    func testGnssHorizontalAccuracyDecodesAndDistinguishesAbsentFromGood() throws {
        let bad = try JSONDecoder().decode(TelemetryData.self, from: Data(#"{"nsat":4,"hacc":29}"#.utf8))
        XCTAssertEqual(bad.gnss_h_acc_m, 29)
        let good = try JSONDecoder().decode(TelemetryData.self, from: Data(#"{"nsat":19,"hacc":0}"#.utf8))
        XCTAssertEqual(good.gnss_h_acc_m, 0)
        // Absent is NOT zero. The firmware omits the key when the receiver has
        // no equivalent, and a consumer reading that as 0 m would treat the
        // least trustworthy fixes as the most trustworthy ones.
        let absent = try JSONDecoder().decode(TelemetryData.self, from: Data(#"{"nsat":19}"#.utf8))
        XCTAssertNil(absent.gnss_h_acc_m)
    }

    // MARK: - What the receiver tracks before its first fix ("gt")

    private func decodeTracking(_ json: String) throws -> TelemetryData {
        try JSONDecoder().decode(TelemetryData.self, from: Data(json.utf8))
    }

    /// "nsat" is the satellites IN THE FIX: 0 until the first one. "gt" is
    /// what the receiver tracks meanwhile, packed: the satellites in the low
    /// byte, the strongest signal (dB-Hz) in the high byte. The frame is the
    /// 2026-12-12 one: a PX100 on a new antenna, seven satellites tracked, the
    /// strongest at 42 dB-Hz, none in a fix, and "0 sats" on the dashboard.
    func testTrackedSatellitesDecodeFromThePackedWord() throws {
        let t = try decodeTracking(#"{"nsat":0,"gt":10759}"#)
        XCTAssertEqual(t.gnss_track, 10759)
        XCTAssertEqual(t.gnssTracking?.sats, 7)
        XCTAssertEqual(t.gnssTracking?.strongestDbHz, 42)
        XCTAssertEqual(t.gnssTrackingLine, "0 in the fix, 7 tracked, strongest 42 dB-Hz")
        XCTAssertEqual(t.satsNoFixText, "0 in the fix, 7 tracked, strongest 42 dB-Hz")
        XCTAssertEqual(t.num_sats, 0, "the count of satellites in the fix is still the fix's")
    }

    /// Without "gt" (a fix, older firmware, a base-station link, a receiver
    /// whose driver gives no count) nothing changes: the count alone.
    func testWithoutTheKeyTheCountShowsAlone() throws {
        let noFix = try decodeTracking(#"{"nsat":0}"#)
        XCTAssertNil(noFix.gnss_track)
        XCTAssertNil(noFix.gnssTracking)
        XCTAssertNil(noFix.gnssTrackingLine)
        XCTAssertEqual(noFix.satsNoFixText, "0 sats")
        let fix = try decodeTracking(#"{"nsat":14,"lat":34.1,"lon":-117.1}"#)
        XCTAssertNil(fix.gnssTrackingLine)
        XCTAssertEqual(fix.satsNoFixText, "14 sats")
        XCTAssertNil(TelemetryData().gnssTrackingLine)
    }

    /// A receiver that hears nothing says so: a count of 0 is an answer, and
    /// there is no strongest signal to name.
    func testTrackingNothingIsACountNotAnAbsence() throws {
        let t = try decodeTracking(#"{"nsat":0,"gt":0}"#)
        XCTAssertEqual(t.gnssTracking?.sats, 0)
        XCTAssertEqual(t.gnssTrackingLine, "0 in the fix, 0 tracked")
        XCTAssertEqual(t.satsNoFixText, "0 in the fix, 0 tracked")
    }

    /// The count beside it is the frame's own "nsat": a receiver with a few
    /// satellites in a solution that is not yet a fix shows both.
    func testTheLineCarriesTheFramesOwnCount() throws {
        let t = try decodeTracking(#"{"nsat":3,"gt":10249}"#)   // 9 tracked, strongest 40
        XCTAssertEqual(t.gnssTrackingLine, "3 in the fix, 9 tracked, strongest 40 dB-Hz")
        // one satellite: the words do not change with the count
        XCTAssertEqual(try decodeTracking(#"{"nsat":0,"gt":7681}"#).gnssTrackingLine,
                       "0 in the fix, 1 tracked, strongest 30 dB-Hz")
        // both bytes at their limits (254 satellites, 255 dB-Hz)
        XCTAssertEqual(try decodeTracking(#"{"nsat":0,"gt":65534}"#).gnssTrackingLine,
                       "0 in the fix, 254 tracked, strongest 255 dB-Hz")
    }

    /// A low byte of 255 is the firmware's "no count", which it never sends;
    /// a value outside 16 bits is not the word. Both read as absent, and the
    /// frame still decodes.
    func testAWordThatIsNotACountReadsAsAbsent() throws {
        for gt in ["65535", "10495", "255", "-1", "65536", "1000000", "\"x\"", "null"] {
            let t = try decodeTracking("{\"nsat\":5,\"gt\":\(gt)}")
            XCTAssertNil(t.gnssTracking, "gt \(gt)")
            XCTAssertNil(t.gnssTrackingLine, "gt \(gt)")
            XCTAssertEqual(t.satsNoFixText, "5 sats", "gt \(gt)")
            XCTAssertEqual(t.num_sats, 5, "gt \(gt): the rest of the frame is kept")
        }
    }

    /// One field sent as a float or a string must not cost the frame (#293):
    /// "gt" reads through the same tolerant path as every integer key.
    func testTheWordToleratesAFloatOrAString() throws {
        for gt in ["10759", "10759.0", "\"10759\""] {
            let t = try decodeTracking("{\"nsat\":0,\"gt\":\(gt)}")
            XCTAssertEqual(t.gnssTracking?.sats, 7, "gt \(gt)")
            XCTAssertEqual(t.gnssTracking?.strongestDbHz, 42, "gt \(gt)")
        }
    }

    /// And it is NOT substitutable by satellite count, which is the whole
    /// reason the field had to be added. These are the real 2026-08-29
    /// flights: Rolly Polly 54 mm was healthy at 5 satellites, Rolly Polly V
    /// was not at 4 with 29 m accuracy. No satellite threshold separates them.
    func testSatelliteCountAloneCannotSeparateTheHealthyFlightFromTheBadOne() throws {
        let healthy = try JSONDecoder().decode(TelemetryData.self, from: Data(#"{"nsat":5,"hacc":1}"#.utf8))
        let bad = try JSONDecoder().decode(TelemetryData.self, from: Data(#"{"nsat":4,"hacc":29}"#.utf8))
        XCTAssertEqual(healthy.num_sats - bad.num_sats, 1, "the counts are one apart")
        XCTAssertGreaterThan(
            try XCTUnwrap(bad.gnss_h_acc_m), try XCTUnwrap(healthy.gnss_h_acc_m) * 10,
            "but the accuracies differ more than tenfold - that is the separation")
    }
}

// MARK: - #850 rail currents (camera / servo high-side switches)

extension TelemetryDataTests {

    /// An absent key means the board has NO monitor fitted (V7/V8, mini, or
    /// pre-#850 firmware). That is not the same fact as "measured 0.0 A", and
    /// the difference is the whole point: a camera that is off and a camera
    /// with no monitor both sit at zero, but only one of them is a reading.
    func testRailCurrents_AbsentKeysDecodeAsNilNotZero() throws {
        let json = #"{"soc": 85.0, "vol": 7.4, "cur": -450.0}"#
        let t = try JSONDecoder().decode(TelemetryData.self, from: Data(json.utf8))

        XCTAssertNil(t.cam_current)
        XCTAssertNil(t.servo_current)
        XCTAssertEqual(t.camCurrentDisplay, "—")
        XCTAssertEqual(t.servoCurrentDisplay, "—")
    }

    func testRailCurrents_PresentKeysDecode() throws {
        let json = #"{"soc": 85.0, "ccur": 1.48, "scur": 0.34}"#
        let t = try JSONDecoder().decode(TelemetryData.self, from: Data(json.utf8))

        XCTAssertEqual(t.cam_current ?? 0, 1.48, accuracy: 0.001)
        XCTAssertEqual(t.servo_current ?? 0, 0.34, accuracy: 0.001)
    }

    /// A genuine measured zero is distinct from absent and must render as a
    /// number, not an em dash.
    func testRailCurrents_MeasuredZeroIsNotAbsent() throws {
        let json = #"{"ccur": 0.0}"#
        let t = try JSONDecoder().decode(TelemetryData.self, from: Data(json.utf8))

        XCTAssertNotNil(t.cam_current)
        XCTAssertEqual(t.camCurrentDisplay, "0 mA")
        XCTAssertNil(t.servo_current)
        XCTAssertEqual(t.servoCurrentDisplay, "—")
    }

    /// Amps at and above 1 A, milliamps below — matching the Android twin.
    func testRailCurrents_DisplayCrossesOverAtOneAmp() {
        XCTAssertEqual(TelemetryData.railAmpsDisplay(1.48), "1.48 A")
        XCTAssertEqual(TelemetryData.railAmpsDisplay(1.0), "1.00 A")
        XCTAssertEqual(TelemetryData.railAmpsDisplay(0.999), "999 mA")
        XCTAssertEqual(TelemetryData.railAmpsDisplay(0.34), "340 mA")
        XCTAssertEqual(TelemetryData.railAmpsDisplay(nil), "—")
    }
}

/// #838 item 4 — "szd" (LoRa protocol-mismatch drops) was emitted by the base
/// station and decoded by neither app.
///
/// It is the sibling of "nidd" with the same recency window but a different
/// fault: nidd means somebody else's traffic, szd means OUR rocket is
/// unreadable because the two ends were flashed from different builds. When
/// that happens every frame is dropped, `lora_netid_mismatch_drops` stays 0
/// because the netid never gets read — so the only counter that had the answer
/// was the one being thrown away, and the operator saw "Searching for rocket…"
/// with no diagnostic.
final class SizeDropDecodeTests: XCTestCase {

    private func decode(_ json: String) throws -> TelemetryData {
        try JSONDecoder().decode(TelemetryData.self, from: Data(json.utf8))
    }

    func testSzdDecodes() throws {
        XCTAssertEqual(try decode(#"{"st":"PRELAUNCH","szd":12}"#).size_drops, 12)
    }

    func testOmittedWhenHealthy() throws {
        XCTAssertNil(try decode(#"{"st":"PRELAUNCH"}"#).size_drops)
    }

    /// Same lenient-optional contract as hch/nidd (#571): the base station has
    /// shipped these as strings and as doubles, and one off-type value must
    /// never fail the whole frame.
    func testLenientTypes() throws {
        XCTAssertEqual(try decode(#"{"st":"PRELAUNCH","szd":"7"}"#).size_drops, 7)
        XCTAssertEqual(try decode(#"{"st":"PRELAUNCH","szd":4.0}"#).size_drops, 4)
        XCTAssertNil(try decode(#"{"st":"PRELAUNCH","szd":"bogus"}"#).size_drops)
    }

    /// Independent counters — a mixed-build pair at a site with another pair
    /// nearby reports both, and neither may swallow the other.
    func testBothFaultsAtOnce() throws {
        let t = try decode(#"{"st":"PRELAUNCH","nidd":3,"szd":9}"#)
        XCTAssertEqual(t.netid_drops, 3)
        XCTAssertEqual(t.size_drops, 9)
    }

    func testProtocolMismatchIsNotANetidMismatch() throws {
        let t = try decode(#"{"st":"PRELAUNCH","szd":12}"#)
        XCTAssertNil(t.netid_drops)
    }

    // MARK: - Hold-up supercap (#1166)

    func testHoldup_PresentKeysDecode() throws {
        let json = #"{"soc": 85.0, "scap": 2.47, "hu": 2}"#
        let t = try JSONDecoder().decode(TelemetryData.self, from: Data(json.utf8))
        XCTAssertEqual(t.scap_voltage ?? 0, 2.47, accuracy: 0.001)
        XCTAssertEqual(t.holdupState, .charged)
        XCTAssertNil(t.holdupAdvisoryText)
    }

    func testHoldup_AbsentKeysStayNil() throws {
        // V7/V8/V9 and every relayed frame: no sense line, no key, no line.
        let t = try JSONDecoder().decode(TelemetryData.self, from: Data(#"{"soc": 85.0}"#.utf8))
        XCTAssertNil(t.scap_voltage)
        XCTAssertNil(t.holdup_state)
        XCTAssertNil(t.holdupAdvisoryText)
    }

    func testHoldup_AdvisoryOnlyWhenNotCharging() throws {
        let charging = try JSONDecoder().decode(TelemetryData.self,
                                                from: Data(#"{"scap": 0.8, "hu": 1}"#.utf8))
        XCTAssertNil(charging.holdupAdvisoryText)
        let failed = try JSONDecoder().decode(TelemetryData.self,
                                              from: Data(#"{"scap": 0.31, "hu": 3}"#.utf8))
        XCTAssertEqual(failed.holdupAdvisoryText, "Hold-up capacitor not detected")
        // "hu" as a float: the #571 tolerance every integer key has.
        let loose = try JSONDecoder().decode(TelemetryData.self, from: Data(#"{"hu": 3.0}"#.utf8))
        XCTAssertEqual(loose.holdupAdvisoryText, "Hold-up capacitor not detected")
        // A sense that exists but does not answer is not silence.
        let dead = try JSONDecoder().decode(TelemetryData.self, from: Data(#"{"hu": 4}"#.utf8))
        XCTAssertEqual(dead.holdupState, .noReading)
        XCTAssertEqual(dead.holdupAdvisoryText, "Hold-up capacitor not detected")
        // #1485: a sense line that jumps faster than a capacitor can move.
        let missing = try JSONDecoder().decode(TelemetryData.self, from: Data(#"{"scap": 2.9, "hu": 5}"#.utf8))
        XCTAssertEqual(missing.holdupState, .notFitted)
        XCTAssertEqual(missing.holdupAdvisoryText, "Hold-up capacitor not detected")
        // An unknown future code is no verdict at all.
        let future = try JSONDecoder().decode(TelemetryData.self, from: Data(#"{"hu": 9}"#.utf8))
        XCTAssertNil(future.holdupState)
        XCTAssertNil(future.holdupAdvisoryText)
    }

    // MARK: - Pack too high for the board
    // Android twin: TelemetryDataTest, batteryHigh_*.

    private func batteryHigh(_ health: Int, _ volts: String?, _ state: String = "READY") throws -> String? {
        let vol = volts.map { ",\"vol\":\($0)" } ?? ""
        return try decode("{\"st\":\"\(state)\",\"h\":\(health << 10)\(vol)}").batteryHighAdvisoryText
    }

    func testBatteryHigh_SaysWhyTheBatteryIsRed() throws {
        let text = "Battery voltage too high. Use a 2S pack."
        // A 3S on the direct link, and one a base station relays (the voltage stops at 10 V).
        XCTAssertEqual(try batteryHigh(3, "12.3"), text)
        XCTAssertEqual(try batteryHigh(3, "10.0", "PRELAUNCH"), text)
        // Sagged under 9 V with the refusal still on: it lifts at 8.8 V.
        XCTAssertEqual(try batteryHigh(3, "8.8"), text)
        // The rail-off frame, before any state.
        XCTAssertEqual(try decode("{\"h\":\(3 << 10),\"vol\":12.3}").batteryHighAdvisoryText, text)
    }

    func testBatteryHigh_QuietForEverythingElse() throws {
        XCTAssertNil(try batteryHigh(3, "6.4"), "a flat pack is red too, and not for this")
        XCTAssertNil(try batteryHigh(1, "8.4"))
        XCTAssertNil(try batteryHigh(1, "8.7"), "a full high-voltage 2S")
        XCTAssertNil(try batteryHigh(2, "7.1"))
        XCTAssertNil(try batteryHigh(1, "9.5"), "the rocket decides, not the app")
        XCTAssertNil(try batteryHigh(0, "12.0"), "no health: a base station's own frame, older firmware")
        XCTAssertNil(try batteryHigh(3, nil))
        XCTAssertNil(try batteryHigh(3, "12.3", "INFLIGHT"), "shown bad in flight without a refusal")
        XCTAssertNil(TelemetryData.batteryHighAdvisoryText(battery: .bad, volts: .nan, state: "READY"))
    }

    // MARK: - Pyro fault-current trip (#1553)
    // Android twin: TelemetryDataTest, pyroFault_*.

    func testPyroFault_AbsentKeysStayNil() throws {
        // No trip, no overlap, or a board without the consent stage.
        let t = try JSONDecoder().decode(TelemetryData.self, from: Data(#"{"soc": 85.0}"#.utf8))
        XCTAssertNil(t.pyro_fault_trips)
        XCTAssertNil(t.pyro_fault_peak_a)
        XCTAssertNil(t.pyro_overlap)
        XCTAssertNil(t.pyroFaultAdvisoryText)
        XCTAssertNil(t.pyroOverlapAdvisoryText)
    }

    func testPyroFault_TripAdvisory() throws {
        let one = try JSONDecoder().decode(TelemetryData.self,
                                           from: Data(#"{"pft": 1, "pfa": 34.2}"#.utf8))
        XCTAssertEqual(one.pyro_fault_trips, 1)
        XCTAssertEqual(one.pyro_fault_peak_a ?? 0, 34.2, accuracy: 0.001)
        XCTAssertEqual(one.pyroFaultAdvisoryText,
                       "Pyro fault-current trip — pack 34.2 A."
                       + " A shorted e-match or harness likely kept that channel from firing. Inspect before flying.")
        // 40.9 is the INA230's ceiling: say clipped, not a measurement.
        let clipped = try JSONDecoder().decode(TelemetryData.self,
                                               from: Data(#"{"pft": 3, "pfa": 40.9}"#.utf8))
        XCTAssertEqual(clipped.pyroFaultAdvisoryText,
                       "Pyro fault-current trip ×3 — pack ≥ 40.9 A (clipped)."
                       + " A shorted e-match or harness likely kept that channel from firing. Inspect before flying.")
        // "pft" as a float, no "pfa": the #571 tolerance, and no amps clause.
        let loose = try JSONDecoder().decode(TelemetryData.self, from: Data(#"{"pft": 2.0}"#.utf8))
        XCTAssertEqual(loose.pyroFaultAdvisoryText,
                       "Pyro fault-current trip ×2."
                       + " A shorted e-match or harness likely kept that channel from firing. Inspect before flying.")
        // A zero count is no trip.
        let zero = try JSONDecoder().decode(TelemetryData.self, from: Data(#"{"pft": 0}"#.utf8))
        XCTAssertNil(zero.pyroFaultAdvisoryText)
    }

    /// What a base station last heard of the charges ("pr", #2157).
    func testRadioPyroReport() throws {
        func report(_ json: String) throws -> TelemetryData {
            try JSONDecoder().decode(TelemetryData.self, from: Data(json.utf8))
        }
        // Nothing heard is not "nothing fired", and 0 is a report.
        XCTAssertNil(try report(#"{"soc": 85.0}"#).radioPyro)
        let silent = try XCTUnwrap(report(#"{"pr": 0}"#).radioPyro)
        XCTAssertFalse(silent.isCurrent || silent.faultTrip || silent.isFinal)
        // Fired bits without the flight computer's word mean nothing; the trip holds.
        let old = try XCTUnwrap(report(#"{"pr": 303}"#).radioPyro)
        XCTAssertFalse(old.isCurrent || old.isFinal || (1...4).contains(where: old.fired))
        XCTAssertTrue(old.faultTrip)
        // As a float: the #571 tolerance.
        let landed = try XCTUnwrap(report(#"{"pr": 281.0}"#).radioPyro)
        XCTAssertEqual((0...5).map(landed.fired), [false, true, false, false, true, false])
        XCTAssertTrue(landed.isFinal && !landed.faultTrip)
        XCTAssertFalse(try XCTUnwrap(report(#"{"pr": 25}"#).radioPyro).isFinal)
        XCTAssertEqual(try report(#"{"pr": 48}"#).pyroFaultAdvisoryText,
                       "Pyro fault-current trip."
                       + " A shorted e-match or harness likely kept that channel from firing. Inspect before flying.")
        XCTAssertNil(try report(#"{"pr": 16}"#).pyroFaultAdvisoryText)
    }

    func testPyroFault_OverlapAdvisoryOnlyAboveTwo() throws {
        let three = try JSONDecoder().decode(TelemetryData.self, from: Data(#"{"pfo": 3}"#.utf8))
        XCTAssertEqual(three.pyroOverlapAdvisoryText,
                       "3 pyro channels fire at once (~34 A), over the 30 A fault trip,"
                       + " so some may not fire. Stagger deployment triggers."
                       + " Never stagger an air start: light no more than two igniters at once.")
        let four = try JSONDecoder().decode(TelemetryData.self, from: Data(#"{"pfo": 4}"#.utf8))
        XCTAssertEqual(four.pyroOverlapAdvisoryText,
                       "4 pyro channels fire at once (~43 A), over the 30 A fault trip,"
                       + " so some may not fire. Stagger deployment triggers."
                       + " Never stagger an air start: light no more than two igniters at once.")
        // Two is inside the trip's cover: nothing to say even if it arrives.
        let two = try JSONDecoder().decode(TelemetryData.self, from: Data(#"{"pfo": 2}"#.utf8))
        XCTAssertNil(two.pyroOverlapAdvisoryText)
        // The two advisories are independent.
        let both = try JSONDecoder().decode(TelemetryData.self,
                                            from: Data(#"{"pft": 1, "pfa": 31.0, "pfo": 3}"#.utf8))
        XCTAssertNotNil(both.pyroFaultAdvisoryText)
        XCTAssertNotNil(both.pyroOverlapAdvisoryText)
    }
}
