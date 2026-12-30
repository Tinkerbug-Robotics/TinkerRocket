//
//  TelemetryData.swift
//  TinkerRocketApp
//
//  Data model matching ESP32 telemetry JSON structure
//

import Foundation

struct TelemetryData: Codable {
    var soc: Float?                   // Battery state of charge %, nil for a LiFePO4 pack
    /// "btp", in place of "soc": the pack is LiFePO4 (`BatteryCode`).
    var battery_type: Int?
    /// "slp": the board had switched itself off to save its LiPo.
    var battery_slept: Bool = false
    var current: Float?               // Battery current mA
    // #850: camera / servo high-side-switch load currents, AMPS (not mA — the
    // battery `current` above is the shunt; these are load rails). nil means
    // the key was absent, i.e. this board has no TPS22811 monitor fitted or
    // the read failed. Render as "--", never as 0.0 A: a camera that is off
    // and a camera with no monitor look identical at zero, and only one of
    // those is something we measured.
    var cam_current: Float?           // Camera rail current A  (nil = not measured)
    var servo_current: Float?         // Servo rail current A   (nil = not measured)
    // #1166: the hold-up supercap on rocket-computer-mini (V_SCAP, volts) and
    // the out computer's verdict on it ("hu": 1 charging, 2 charged, 3 never
    // charged — HoldupState).  nil = no sense line on this board, or a relay
    // link (LoRa does not carry it).  Rendered as one quiet advisory line.
    var scap_voltage: Float?
    var holdup_state: Int?
    // #1553: the pyro fault-current trip — trips this OC boot ("pft"), the
    // last trip's peak pack current in amps ("pfa"; 40.9 = INA230 clipped),
    // and the most channels the live pyro config fires at once ("pfo", only
    // sent above the 2 the 30 A trip covers).  nil = no trip / no overlap,
    // a board without the arm-consent stage, or a relay link.
    var pyro_fault_trips: Int?
    var pyro_fault_peak_a: Float?
    var pyro_overlap: Int?
    /// "pr" (#2157): what a base station last heard this rocket say of its
    /// charges, see `RadioPyroReport`.  nil: nothing, so nobody may read "not
    /// fired" out of it.  Never on the rocket's own link, which has "ps".
    var pyro_radio_report: Int?
    var radioPyro: RadioPyroReport? { pyro_radio_report.map(RadioPyroReport.init) }
    // #412: the LoRa daughterboard's own firmware version ("mfw") and the out
    // computer's verdict on it ("mst"). Direct link only — a protocol mismatch
    // disables the radio, so the fault cannot announce itself over LoRa.
    var modem_fw: String?
    var modem_state: Int?
    var voltage: Float?               // Battery voltage V
    var latitude: Double?             // GPS latitude degrees
    var longitude: Double?            // GPS longitude degrees
    var gdop: Float?                  // GPS dilution of precision
    var num_sats: Int = 0             // Number of GPS satellites
    /// #552: GNSS horizontal accuracy in metres, nil when the rocket does not
    /// report it (pre-#552 firmware, or a receiver with no equivalent).
    ///
    /// nil is not "good". The landing radius derives a GNSS velocity by
    /// differencing successive fixes, and that derivative is only as good as
    /// the fixes: on the 2026-08-29 Rolly Polly V flight, where this reached
    /// 29 m, the derived velocity over-read the truth fourfold. `num_sats`
    /// does NOT substitute — the healthy Rolly Polly 54 mm flight also dropped
    /// to 5 satellites — so this is the field that says when to widen.
    ///
    /// Zero is only meaningful WITH a fix. Bench 2026-09-13: with no fix
    /// the firmware zeroes the whole GNSS block — `nsat` 0, lat/lon 0.0,
    /// and this 0 — so read it only once `num_sats` shows a usable fix,
    /// exactly as position already is. With a fix, 0 genuinely is a good
    /// one (Eagle Claw flew at 0 m on 14+ satellites).
    var gnss_h_acc_m: Int? = nil      // "hacc"
    /// What the rocket's GNSS receiver tracks while it has no fix ("gt"): the
    /// satellites it tracks with a signal in the low byte, the strongest of
    /// those signals in dB-Hz in the high byte (the flight computer's
    /// FC_STATUS v5 word, gnssTrackWord in RocketComputerTypes.h).
    ///
    /// `num_sats` is the satellites IN THE FIX, 0 until the first one, so on
    /// its own a receiver that hears and one that hears nothing read the same:
    /// on 2026-12-12 a PX100 on a new antenna tracked seven satellites, the
    /// strongest at 42 dB-Hz, and the dashboard showed "0 sats".
    ///
    /// The out computer sends it on a direct link, only while the receiver has
    /// no fix, and only where the frame has room. nil with a fix, from older
    /// firmware, from a receiver whose driver gives no count (the mosaic-G5,
    /// the GNSS board) and on a base-station link (LoRa has no room): the
    /// satellite count then shows alone, as before.
    var gnss_track: Int? = nil        // "gt"
    /// The satellites the receiver tracks and its strongest signal (dB-Hz),
    /// from "gt"; nil without it. A low byte of 255 is the firmware's "no
    /// count" (it sends no key then), and anything outside 16 bits is not the
    /// word: both read as absent.  Android twin: `gnssTracking`.
    var gnssTracking: (sats: Int, strongestDbHz: Int)? {
        guard let word = gnss_track, (0...0xFFFF).contains(word), word & 0xFF != 0xFF else { return nil }
        return (word & 0xFF, word >> 8)
    }
    /// The satellite count with what the receiver tracks beside it:
    /// "0 in the fix, 7 tracked, strongest 42 dB-Hz"; with nothing tracked
    /// there is no strongest signal, "0 in the fix, 0 tracked".  nil without
    /// "gt": the count shows alone.  Shown under the GPS row and read by
    /// `satsNoFixText`.  Android twin: `gnssTrackingLine`, word for word.
    var gnssTrackingLine: String? {
        guard let tracking = gnssTracking else { return nil }
        let counts = "\(num_sats) in the fix, \(tracking.sats) tracked"
        return tracking.sats > 0 ? counts + ", strongest \(tracking.strongestDbHz) dB-Hz" : counts
    }
    /// The satellites for a "no fix yet" line (the preflight checklist, the
    /// ground test): `gnssTrackingLine` where the rocket sends "gt", the
    /// count alone ("0 sats") where it does not.  Android twin:
    /// `satsNoFixText`.
    var satsNoFixText: String { gnssTrackingLine ?? "\(num_sats) sats" }
    var state: String = "UNKNOWN"     // Rocket state
    /// #1766: "st" was in the frame. Absent, "UNKNOWN" means no state yet;
    /// present, it is the firmware not naming the state (a newer FC's state
    /// through an older OC or base station, a corrupt byte).
    var state_received: Bool = false
    var active_file: String = ""
    var rx_kbs: Float?                // I2C RX rate kB/s
    var wr_kbs: Float?                // Flash write rate kB/s
    var frames_rx: UInt32 = 0         // Frames received
    var frames_drop: UInt32 = 0       // Frames dropped
    /// #2210: the flight ID a base station relays from the rocket's SLOW
    /// frame, on one frame in a few. nil on any other frame, on a direct link,
    /// and from a rocket that sends none.
    var flight_id: UInt16?
    var max_alt_m: Float?             // Maximum altitude meters
    var max_speed_mps: Float?         // Maximum speed m/s
    var pressure_alt: Float?          // Barometric pressure altitude meters
    var altitude_rate: Float?         // Vertical rate m/s
    var gnss_alt: Float?              // GNSS altitude meters (from ECEF, base station only)

    /// Where the rocket last had a usable fix, from the base station's memory
    /// (#2157, `T05-S1`), and how many whole seconds ago that was.  Sent only on
    /// a relayed frame whose own packet has no usable position.  Never where
    /// the rocket is now: that is `latitude` and `longitude`.
    var last_fix_lat: Double?
    var last_fix_lon: Double?
    var last_fix_age_s: Int?

    // EKF launch-relative ENU velocity (#191).  nil = firmware predates the
    // fields or no FC data — the ascent landing prediction gates on these.
    var vel_e: Float?                 // East m/s
    var vel_n: Float?                 // North m/s
    var vel_u: Float?                 // Up m/s (EKF channel; altitude_rate is the baro KF)

    // IMU data (ISM6HG256)
    var low_g_x: Float?               // Low-G accelerometer X m/s²
    var low_g_y: Float?               // Low-G accelerometer Y m/s²
    var low_g_z: Float?               // Low-G accelerometer Z m/s²
    var high_g_x: Float?              // High-G accelerometer X m/s²
    var high_g_y: Float?              // High-G accelerometer Y m/s²
    var high_g_z: Float?              // High-G accelerometer Z m/s²
    var gyro_x: Float?                // Gyroscope X deg/s
    var gyro_y: Float?                // Gyroscope Y deg/s
    var gyro_z: Float?                // Gyroscope Z deg/s

    // Attitude (from FlightComputer onboard estimation)
    var roll_cmd: Float?              // Roll command degrees (PID output)
    var q0: Float?                    // Quaternion w (scalar-first, body-to-NED)
    var q1: Float?                    // Quaternion x
    var q2: Float?                    // Quaternion y
    var q3: Float?                    // Quaternion z

    // Roll/pitch/yaw derived from quaternion (not sent over BLE)
    // Guard: reject malformed quaternions (e.g. all zeros from uninitialized EKF)
    var roll: Float? {
        guard let w = q0, let x = q1, let y = q2, let z = q3 else { return nil }
        let norm = w*w + x*x + y*y + z*z
        guard norm > 0.1 && norm < 2.0 else { return nil }
        // Body-Z roll, matching the FC roll controller (flight_computer/main.cpp:
        // actual_roll_deg = -atan2(z_east, z_north)). Stays well-defined when the
        // rocket is vertical, unlike the ZYX-Euler roll which gimbal-locks and
        // cycles near pitch ±90°. Keep in sync with SensorConverter.convertNonSensor.
        let zNorth = 2.0 * (x * z + w * y)
        let zEast  = 2.0 * (y * z - w * x)
        return -atan2(zEast, zNorth) * 180.0 / .pi
    }
    var pitch: Float? {
        guard let w = q0, let x = q1, let y = q2, let z = q3 else { return nil }
        let norm = w*w + x*x + y*y + z*z
        guard norm > 0.1 && norm < 2.0 else { return nil }
        let sinp = 2.0 * (w * y - z * x)
        if abs(sinp) >= 1.0 { return copysign(90.0, sinp) }
        return asin(sinp) * 180.0 / .pi
    }
    var yaw: Float? {
        guard let w = q0, let x = q1, let y = q2, let z = q3 else { return nil }
        let norm = w*w + x*x + y*y + z*z
        guard norm > 0.1 && norm < 2.0 else { return nil }
        let siny = 2.0 * (w * z + x * y)
        let cosy = 1.0 - 2.0 * (y * y + z * z)
        return atan2(siny, cosy) * 180.0 / .pi
    }

    // LoRa signal quality (base station only)
    var rssi: Float?                  // LoRa RSSI dBm
    var snr: Float?                   // LoRa SNR dB
    // #150: hop-state surface.  hop_channel only arrives while the BS is
    // following a hop schedule; netid_drops only once the BS has dropped
    // packets on a network-id mismatch (a rising count = a device is on
    // the wrong network id — the failure that used to be silent).
    var hop_channel: Int?
    var netid_drops: Int?
    /// "nidh": the network ID of the last frame the base station dropped, so
    /// the dashboard can name it (2026-12-11 bench: a rocket on 153, the base
    /// station on 240, and the app could only say "mismatch").  Sent beside
    /// "nidd" only; absent from older firmware.  0 is a real ID here.
    var netid_heard: Int?
    /// "bscn": seconds left in the base station's noise scan (its boot scan,
    /// or one asked for in Frequency Scan), rounded up.  The base station
    /// hears no rocket while it scans; the dashboard says so and that it
    /// carries on after the scan.  Absent when no scan runs.
    var bs_scan_s: Int?
    /// "szd" — LoRa frames dropped because the rocket and this base station
    /// disagree about the protocol (#570, #838 item 4).  Sibling of
    /// `netid_drops` with the same recency window but a different fault: nidd
    /// means somebody else's traffic, szd means OUR rocket is unreadable
    /// because the two were flashed from different builds.  Since #925 it also
    /// counts frames whose LORA_PROTO_VERSION nibble is not ours.
    ///
    /// Emitted by the base station since #570; neither app decoded it, so the
    /// blackout it exists to explain stayed silent.
    var size_drops: Int?

    // Base station (base station only)
    var bs_soc: Float?                // Base station SOC %
    var bs_voltage: Float?            // Base station voltage V
    var bs_current: Float?            // Base station current mA
    // #714: the flight pack on the base station's charger jack, from its own
    // dividers — absent unless a pack is connected.
    var pack_voltage: Float?          // "pvol" whole pack V
    var pack_cell1: Float?            // "pc1"
    var pack_cell2: Float?            // "pc2"
    // Seconds remaining until the BS silence-timeout closes the active log.
    // Sent only when bs_logging_active is true (BS omits the JSON key
    // otherwise) — nil here = no countdown to show.
    var bs_log_silence_remaining_s: UInt16?

    // #390: rocket board→rocket mounting orientation relayed over LoRa
    // flags2, packed (mode << 5) | code ("imo" key).  nil = not reported:
    // pre-#390 rocket firmware, FC not up yet, or the key fell off the
    // MTU-trimmed tail.  Direct links ignore this and use the richer
    // imu_orient config message on BLEDevice.
    var imu_orient_packed: Int?

    // Packed flight-status bits ("fs" JSON key, decoded in init).  Replaces
    // 8 separate boolean keys to keep the BLE notify payload under MTU —
    // see TR_BLE_To_APP.cpp:buildTelemetryJSON.  Bit layout must stay in
    // sync with the firmware side.
    var flight_status_bits: Int = 0
    var launch_flag: Bool       { (flight_status_bits & 0x01) != 0 }
    var vel_apo: Bool           { (flight_status_bits & 0x02) != 0 }
    var alt_apo: Bool           { (flight_status_bits & 0x04) != 0 }
    var landed_flag: Bool       { (flight_status_bits & 0x08) != 0 }
    var pwr_pin_on: Bool        { (flight_status_bits & 0x10) != 0 }
    var camera_recording: Bool  { (flight_status_bits & 0x20) != 0 }
    var logging_active: Bool    { (flight_status_bits & 0x40) != 0 }
    var bs_logging_active: Bool { (flight_status_bits & 0x80) != 0 }
    // #393: simulated flight in progress, reported by the rocket (NSF_SIM_ACTIVE
    // -> fs bit 8).  Drives the sim banner / Stop-sim control so it survives BLE
    // reconnects, unlike the client-side simLaunched latch.
    var sim_active: Bool        { (flight_status_bits & 0x100) != 0 }
    // #191: motor burnout detected (fs bit 9).  Gates the ascent landing
    // prediction to post-burnout coast, where the ballistic model is valid.
    var burnout_flag: Bool      { (flight_status_bits & 0x200) != 0 }

    // #968: LATCHED "this flight is past apogee" (fs bit 10).
    //
    // `alt_apo` and `vel_apo` above are LIVE VOTES, not phase latches: the FC
    // builds them from a leaky counter whose baro test requires
    // `alt_est > 15.0f`, so both CLEAR below ~15 m AGL and every consumer that
    // read them as "we are past apogee" silently flipped back to "pre-apogee"
    // for the last seconds of every flight (measured: 130.96 s -> 138.84 s on
    // the 2026-08-27 sim flight).  That is what let a stale burnout be
    // announced just before landing (#964), and the same clearing caused #235.
    //
    // The firmware HAS a latched master vote (`NSF2_MASTER_APOGEE`) but does
    // not put it on the wire, and there is no room to add it: LoRa
    // `flags_state` is fully allocated and `num_sats` has only 6 bits left
    // against a real 0-40 range.  So the app latches it itself, into the bit
    // position the firmware would use — if a future protocol version does send
    // it, this reads through unchanged.
    static let pastApogeeBit = 0x400
    var past_apogee: Bool       { (flight_status_bits & Self.pastApogeeBit) != 0 }

    /// Why the flight computer started its navigation filter without GNSS: its
    /// FCS_NO_GNSS_WHY_* code (RocketComputerTypes.h), in fs bits 11-12.
    enum NoGnssReason: Int {
        /// The receiver does not answer: it failed its bring-up, or it has sent
        /// nothing for 30 s.  The only one that means a faulty or unplugged module.
        case noAnswer = 1
        /// The receiver answers and has given no usable fix.
        case noFix = 2
        /// The flight computer left the receiver out of this boot (after a crash
        /// restart), or its image only logs it.  Says nothing about the module.
        case leftOut = 3

        /// For the banner and the checklist. A fix can still come once the
        /// filter has started without one, and in flight it is held out, so of
        /// `noFix` this says only how it started.
        var text: String {
            switch self {
            case .noAnswer: return "The GNSS module does not answer"
            case .noFix:    return "There was no GNSS fix in time"
            case .leftOut:  return "The flight computer started without its GNSS module"
            }
        }
    }
    /// The reason behind `gnssAbsentMode`, or nil: not in that mode, or the
    /// rocket does not say (firmware from before it on any board of the link, or
    /// not known yet).  Nil in that mode is not "the module is fine".  It can
    /// come later than the mode itself: up to 3 s on a base-station link (the
    /// LoRa slow frame), a fraction of a second on a direct one.  It can also
    /// change while the mode lasts, when the receiver goes silent or starts to
    /// answer.  Android twin: `noGnssReason`.
    var noGnssReason: NoGnssReason? {
        gnssAbsentMode ? NoGnssReason(rawValue: (flight_status_bits >> 11) & 0x3) : nil
    }

    /// The board switched its flight computer on by itself, from a flight that
    /// never ended cleanly.  A direct link only, like the next (#2157 T03-S8).
    var selfPowered: Bool { flight_status_bits & 0x2000 != 0 }
    /// It took a flight up again after a restart, and that flight goes on: the
    /// one command 69 can end (`RestoredFlight`).
    var restoredFlight: Bool { flight_status_bits & 0x4000 != 0 }

    // Source rocket identity (base station relay only, nil for direct BLE)
    var source_rocket_id: Int?        // rocket_id from LoRa header
    var source_unit_name: String?     // rocket unit name from LoRa beacon
    /// Base station: which BOARD is on this board ID ("rui"): the hardware ID
    /// its name beacon carries, as My Devices keys the board. Three cases, read
    /// by `KnownDeviceStore.rocket(networkID:rocketID:…)`: the ID; "" = the base
    /// station cannot say right now (no beacon yet on this contact, or the
    /// board's frame counter restarted since); nil = the key was not sent (a
    /// base station or a board from before it), and the board ID and the name
    /// are all there is.
    var source_unit_id: String?
    /// Base station: two rockets appear to share this rocket ID ("dup", 1 =
    /// suspected; omitted when clear). Any nonzero value counts — it gates
    /// pyro commands, so an unexpected value fails toward blocking.
    var duplicate_id: Int?
    var duplicateIDSuspected: Bool { (duplicate_id ?? 0) != 0 }

    // Telemetry freshness status (#95).  Sent by the BS in periodic-push
    // payloads; absent from RX-path payloads (which are always live).  iOS
    // treats a missing "ds" as live.
    //
    // #831: a DIRECT rocket connection also sends it — SYNCING until the OC
    // has seen the FC's first NonSensorData frame, so stale zeroed continuity
    // cannot render green.  So .syncing does NOT imply "base station".  See
    // DashboardVisibility: the state banner must stay visible through it.
    enum DataStatus: Int, Codable { case live = 0, stale = 1, syncing = 2 }
    var data_status: DataStatus = .live
    var data_age_ms: UInt32 = 0      // only meaningful when .stale

    // #282: the firmware sets "tr" (1 or 2) when a worst-case frame was
    // trimmed to fit the BLE MTU window — low-priority tail fields (link
    // stats, unit name, active filename, some IMU detail) were dropped so the
    // recovery/dashboard-critical fields still got through.  The frame is
    // still valid; this just flags that it's partial so the absence of those
    // fields reads as "trimmed for bandwidth", not "sensor offline".
    var fields_trimmed: Bool = false

    // Which trim it was. "tr":1 = a Tier 1 field (state, flags, position,
    // altitude, battery) was left out, or firmware older than "tr":2, which
    // sends 1 for every trim. "tr":2 = Tier 1 arrived whole and only attitude,
    // IMU detail or diagnostics were left out: a base station's relay of a
    // rocket with a fix trims like that on every frame. Only this one drives
    // the dashboard's trim advisory (`BLEDevice.showTrimAdvisory`).
    var tier1_trimmed: Bool = false

    /// "fs" and "nsat" were in the frame.  The firmware sends both on every
    /// frame they fit in, so absent they did not fit: the flags then read
    /// clear and the count 0, and neither is the rocket's word.  Asked only
    /// of a frame marked "tr":1, where the pre-flight checklist judges a
    /// value by whether its own key came (`PreflightChecklist.autoStatus`):
    /// firmware from before "tr":2 marks every trim 1, with Tier 1 whole.
    var flags_received: Bool = false
    var num_sats_received: Bool = false

    // Pyro channel status (packed bitfield from "ps" JSON key, decoded in init).
    // New PCB: bit 0 = global armed (single shared ARM FET), then per-channel
    // (cont, fired) pairs for channels 1..4. 9 bits total.
    var pyro_status_bits: Int = 0
    var pyro_armed: Bool { (pyro_status_bits & 0x001) != 0 }
    var pyro1_cont:  Bool { (pyro_status_bits & 0x002) != 0 }
    var pyro1_fired: Bool { (pyro_status_bits & 0x004) != 0 }
    var pyro2_cont:  Bool { (pyro_status_bits & 0x008) != 0 }
    var pyro2_fired: Bool { (pyro_status_bits & 0x010) != 0 }
    var pyro3_cont:  Bool { (pyro_status_bits & 0x020) != 0 }
    var pyro3_fired: Bool { (pyro_status_bits & 0x040) != 0 }
    var pyro4_cont:  Bool { (pyro_status_bits & 0x080) != 0 }
    var pyro4_fired: Bool { (pyro_status_bits & 0x100) != 0 }
    func pyroCont(channel: Int) -> Bool {
        switch channel { case 1: return pyro1_cont; case 2: return pyro2_cont
                          case 3: return pyro3_cont; case 4: return pyro4_cont
                          default: return false }
    }
    func pyroFired(channel: Int) -> Bool {
        switch channel { case 1: return pyro1_fired; case 2: return pyro2_fired
                          case 3: return pyro3_fired; case 4: return pyro4_fired
                          default: return false }
    }

    // ── Sensor health scorecard (#303) ────────────────────────────────────
    // Packed "h" bitfield: FC sets sensors + EKF, OC sets battery.  2 bits per
    // item; layout mirrors RocketComputerTypes.h (SH_*_SHIFT).  0 = nothing
    // reported (older firmware or a BS self-frame) → card hidden.
    var sensor_health: Int = 0
    enum SensorHealth: Int { case na = 0, ok = 1, degraded = 2, bad = 3
        var label: String {
            switch self { case .na: return "N/A"; case .ok: return "OK"
                          case .degraded: return "DEGRADED"; case .bad: return "BAD" }
        }
    }
    private func shState(_ shift: Int) -> SensorHealth {
        SensorHealth(rawValue: (sensor_health >> shift) & 0x3) ?? .na
    }
    var baroHealth: SensorHealth { shState(0) }
    var imuHealth:  SensorHealth { shState(2) }
    var ekfHealth:  SensorHealth { shState(4) }   // filter health: init + isHealthy + covariance converged
    var magHealth:  SensorHealth { shState(6) }   // advisory only — never gates go/no-go
    var gnssHealth: SensorHealth { shState(8) }
    var battHealth: SensorHealth { shState(10) }
    var storageHealth: SensorHealth { shState(20) }   // #281/#278: flight-log NAND — BAD = full/failing, won't record
    // #557: GNSS-absent degraded flight (shift 22) — DISTINCT from gnssHealth
    // (fix health, shift 8).  .bad = the FC initialized the EKF on the baro+IMU
    // path, so there is no absolute position and flight stabilization is off.
    // It does not say why: the module failed bring-up (dead/deaf UART), or, since
    // #1762, a working one gave no usable fix within 2 minutes of the start.
    // Never call it a missing module (user, 2026-12-28).  Rides sensor_health, so
    // it reaches the app on both the direct-BLE and base-station-relay paths.
    var gnssAbsentMode: Bool { shState(22) == .bad }

    // The GNSS board's own IMU ("gi"): whether that board's tracking loops are
    // using its IMU.  A plain integer with the SensorHealth values (0 not
    // applicable, 1 OK, 2 degraded, 3 bad), NOT part of the "h" bitfield.  The
    // out computer sends it while the flight computer reports it, and a base
    // station relays it from the LoRa slow frame, so on a base-station link it
    // updates every 3 s.  It is absent from older firmware and from a v5 rocket
    // or base station, so nil means "not applicable", never "fine".  Advisory
    // only, like Mag.
    var gnss_imu_state: Int?
    var gnssImuHealth: SensorHealth {
        gnss_imu_state.flatMap(SensorHealth.init(rawValue:)) ?? .na
    }
    // Why that dot is amber or red ("gw"): the flight computer's reason code
    // (FC_STATUS v4 gnss_imu_why, FCS_GNSS_IMU_WHY_* in RocketComputerTypes.h).
    // The out computer sends it only while "gi" is 2 or 3 and the code is not
    // 0.  LoRa does not carry it, so it is absent on a base-station link, and
    // it is absent from older firmware on either board: the colour's own line
    // shows then.
    var gnss_imu_why: Int?
    /// One plain sentence on what the GNSS IMU dot means, or nil when the row
    /// is hidden.  Amber or red, it says why: the line for `why` ("gw"), or
    /// the colour's own line without one (a base-station link, older
    /// firmware, or a code newer than this build).  Read out by VoiceOver as
    /// the dot's hint, and shown under the dots (`gnssImuReasonLine`).
    /// Android twin: `gnssImuHealthDetail(SensorHealth, Int?)`.
    static func gnssImuHealthDetail(_ state: SensorHealth, why: Int? = nil) -> String? {
        switch state {
        case .ok:
            return "The GNSS board's IMU is fully aiding its tracking loops."
        case .degraded:
            return why.flatMap { gnssImuWhyLines[$0] } ?? "The GNSS board's IMU isn't fully aiding yet."
        case .bad:
            return why.flatMap { gnssImuWhyLines[$0] } ?? "The GNSS board's IMU isn't aiding."
        case .na:
            return nil
        }
    }
    /// FCS_GNSS_IMU_WHY_* -> its line.  The codes are append-only: one this
    /// build does not know (from a newer out computer) gets the colour's own
    /// line.  Android twin: `GNSS_IMU_WHY_LINES`, word for word.
    private static let gnssImuWhyLines: [Int: String] = [
        // NO_WORD: no frame from the board for 2 s.
        1: "Waiting for the GNSS board to report on its IMU.",
        // STARTING: its report says IMU off, under 10 s (its start).
        2: "The GNSS board's IMU is starting.",
        // NO_FIX: its report says aid asked; no epochs (no fix yet, or lost).
        3: "The GNSS board's IMU starts aiding once the board has a fix.",
        // SETTLING: epochs, aid asked, nothing given yet (its levelling).
        4: "The GNSS board's IMU is getting ready to aid. Keep the rocket still.",
        // NO_MOUNT: no whole mounting into the flight computer's IMU.
        5: "The GNSS board doesn't know how it's mounted, so its IMU can't fully aid."
            + " Run Accelerometer Calibration in Settings.",
        // NO_ATT: the vertical only; no valid attitude sent to the board within 1 s.
        6: "The GNSS board's IMU aids the vertical only until the flight computer's attitude"
            + " and heading are ready. Check the EKF and Mag dots.",
        // MATCHING: the vertical only; attitude sent, mounting whole, not agreed yet.
        7: "The GNSS board's IMU aids the vertical only while it checks the flight computer's attitude.",
        // DISAGREE: the vertical only; the attitude disagrees through the mounting.
        8: "The GNSS board's mounting doesn't match the flight computer's attitude, so its IMU"
            + " aids the vertical only. If the board moved, rerun Accelerometer Calibration.",
        // IMU_OFF (red): its IMU off or never started.
        9: "The GNSS board's IMU is off or didn't start, so it won't aid. Power-cycle the rocket;"
            + " if the dot stays red, check the GNSS board's settings.",
        // WATCH_ONLY (amber its first 10 s, then red): its IMU watched only.
        10: "The GNSS board's IMU runs but won't aid: its settings keep it out, or it failed its"
            + " at-rest check. Keep the rocket still and power-cycle it; if the dot stays red,"
            + " check the GNSS board's settings.",
        // PAD_CHECK (red): refused by its at-rest (pad) check.
        11: "The GNSS board's IMU failed its at-rest check, so it won't aid. Keep the rocket still"
            + " and power-cycle it; if the dot stays red, rerun Accelerometer Calibration before flying.",
        // DROPPED (red): given, then dropped (samples stopped, a gap, attitude lapsed).
        12: "The GNSS board stopped using its IMU when its data dropped out. If the dot stays red"
            + " on the pad, power-cycle the rocket.",
    ]
    /// The line under the health dots while the GNSS IMU dot is amber or red,
    /// else nil: the dot's hint, word for word.  Android twin:
    /// `gnssImuReasonLine`.
    var gnssImuReasonLine: String? {
        gnssImuHealth == .degraded || gnssImuHealth == .bad
            ? Self.gnssImuHealthDetail(gnssImuHealth, why: gnss_imu_why) : nil
    }

    // #1755: on AUTO board-to-rocket mounting, whether a still moment on the
    // pad confirmed the frame lately ("mo"): the flight computer flies the
    // frame its last still pad window found, and a board snapped on a prep
    // table, then racked on a rail swaying too much to finish one, flies the
    // table's.  A plain integer with the SensorHealth values (0 not
    // applicable, 1 OK: a window in the last 30 s, 2 degraded: none), NOT part
    // of the "h" bitfield.  0 or absent on a manual mounting code, off the pad
    // (anything but READY and PRELAUNCH), from older firmware on either board,
    // and from an older base station, so nil means "not applicable", never
    // "fine".  On a base-station link it updates every 3 s.  Degraded holds
    // "Ready to fly" to amber, never red (flightReadiness).
    var mount_state: Int?
    /// The rocket's LoRa region ("lrg"), a LoraRegion code: on the rocket's
    /// own telemetry, and on a base station's relay from the rocket's v7 slow
    /// frames (every 3 s). Absent (nil) when 0: no region, or a rocket from
    /// before regions.
    var lora_region: Int?
    var mountHealth: SensorHealth {
        mount_state.flatMap(SensorHealth.init(rawValue:)) ?? .na
    }
    /// One plain sentence on what the Mounting dot means, or nil when the row
    /// is hidden.  Read out by VoiceOver as the dot's hint.  Android twin:
    /// `mountHealthDetail(SensorHealth)`.
    static func mountHealthDetail(_ state: SensorHealth) -> String? {
        switch state {
        case .ok:
            return "The board found which way its nose points from a still moment on the pad in the last 30 s."
        case .degraded, .bad:
            return "The AUTO mounting has not been confirmed by a still moment on the pad in the last 30 s:"
                + " let the rocket sit still on the rail, or set a manual mounting code."
        case .na:
            return nil
        }
    }

    // #1166: the out computer's verdict on the hold-up supercap ("hu").
    enum HoldupState: Int { case charging = 1, charged = 2, notCharging = 3, noReading = 4, notFitted = 5 }
    var holdupState: HoldupState? { holdup_state.flatMap(HoldupState.init(rawValue:)) }
    /// The one quiet advisory line, or nil when there is nothing to say: a
    /// cap that never charged speaks, and so does a sense that exists but
    /// does not answer — a dead ADC must not be silence either.  Charging and
    /// charged stay quiet.  Android twin: `holdupAdvisoryText(Int?)`.
    // #412: the out computer's verdict on the LoRa daughterboard ("mst").
    // Absent entirely on boards with no daughterboard, so nil means "not
    // applicable", never "fine".
    enum ModemState: Int { case up = 1, absent = 2, incompatible = 3 }
    var modemState: ModemState? { modem_state.flatMap(ModemState.init(rawValue:)) }
    /// One quiet advisory line, or nil when there is nothing to say. `up` is
    /// silent. The two faults are kept apart because the fix differs: a
    /// mismatch is a reflash, an absent modem is a cable, a rail or a dead
    /// board. Either way the radio is off, which is why this only ever
    /// arrives over the direct link. Android twin: `modemAdvisoryText(Int?)`.
    var modemAdvisoryText: String? {
        switch modemState {
        case .absent:       return "Radio daughterboard not answering — no LoRa"
        case .incompatible: return "Radio daughterboard firmware mismatch — no LoRa"
        case .up, .none:    return nil
        }
    }

    var holdupAdvisoryText: String? {
        switch holdupState {
        case .notCharging, .noReading, .notFitted:
            // One line for all three (user, 2026-12-30): what it means for the
            // flight and what to do is the same.  Not fitted (#1485): the
            // sense line jumps faster than a capacitor can move, so there is
            // none, or an open joint.
            return "Hold-up capacitor not detected"
        default:
            return nil
        }
    }

    /// Why the battery is red when it is not low: the pack is too high for the
    /// board. The Beetle takes a 2S pack only, and a 3S fits its connector; over
    /// 9.0 V the out computer refuses fire tests until it is back under 8.8 V
    /// (pack_overvoltage_policy.h). No key of its own: a battery is BAD either
    /// under 7.0 V or for this, so the voltage says which. No figure either,
    /// because a relayed voltage stops near 10 V. Quiet in flight, where nobody
    /// can change the pack and the channels fire anyway.
    /// Android twin: `batteryHighAdvisoryText(SensorHealth, Float?, String)`.
    static func batteryHighAdvisoryText(battery: SensorHealth, volts: Float?, state: String) -> String? {
        guard battery == .bad, let v = volts, v > 8.0, state != "INFLIGHT" else { return nil }
        return "Battery voltage too high. Use a 2S pack."
    }
    var batteryHighAdvisoryText: String? {
        // LiFePO4 on a board that does not start on one is BAD at any voltage:
        // only from 8.8 V can it be the refusal as well.
        if batteryCode == .lifepo4Unfit, (voltage ?? 0) < 8.8 { return nil }
        return Self.batteryHighAdvisoryText(battery: battHealth, volts: voltage, state: state)
    }

    /// What this frame says of the pack's type.
    var batteryCode: BatteryCode { battery_type.flatMap(BatteryCode.init(rawValue:)) ?? .percent }

    /// Neither a percentage nor, for a LiFePO4 pack, a voltage to judge it by.
    var chargeUnknown: Bool { batteryCode == .percent ? soc == nil : voltage == nil }

    /// What the color of the battery does not say, or cannot while the flight
    /// computer is off. `family`: the board's, where it is known. nil: nothing
    /// to add.
    func batteryAdvisoryText(family: BoardFamily?) -> String? {
        let now = batteryHighAdvisoryText
            ?? BatteryText.advisory(code: batteryCode, volts: voltage, health: battHealth, state: state,
                                    flightComputerOff: !pwr_pin_on, family: family)
        guard battery_slept else { return now }
        return [BatteryText.slept, now].compactMap { $0 }.joined(separator: " ")
    }

    /// #1553: the out computer dropped arm consent for 250 ms because the
    /// pack went over 30 A with consent up — a shorted e-match or harness
    /// mid-pulse.  Not quiet: the channel that tripped it likely did not
    /// fire, and nothing else on the phone says why.  nil = no trip this
    /// boot.  Over the radio only that there was one is known, not how many or
    /// the current (#2157).  Android twin: `pyroFaultAdvisoryText(Int?, Float?)`.
    var pyroFaultAdvisoryText: String? {
        guard let n = pyro_fault_trips ?? (radioPyro?.faultTrip == true ? 1 : nil), n > 0 else { return nil }
        var head = n == 1 ? "Pyro fault-current trip" : "Pyro fault-current trip ×\(n)"
        if let a = pyro_fault_peak_a {
            // 40.9 is the INA230's ceiling, not a measurement.
            head += a >= 40.9 ? " — pack ≥ 40.9 A (clipped)"
                              : String(format: " — pack %.1f A", a)
        }
        return head + ". A shorted e-match or harness likely kept that channel from firing."
            + " Inspect before flying."
    }

    /// #1553: the live pyro config can fire more channels at once than the
    /// 30 A trip covers (2), so a clean multi-channel event could trip and
    /// lose those pulses.  ~9.6 A per e-match plus ~5 A of board.  Advisory
    /// only — the fix is to stagger deployment triggers; an air start is never
    /// staggered (owner rule 2026-12-02), so there the fix is two igniters at
    /// most.  Firmware from 2026-12-02 on fires deployment channels one at a
    /// time and an air start's together, and never sends "pfo", so this shows
    /// only for older firmware.  Android twin: `pyroOverlapAdvisoryText(Int?)`.
    var pyroOverlapAdvisoryText: String? {
        guard let n = pyro_overlap, n > 2 else { return nil }
        let amps = Int((Double(n) * 9.6 + 5).rounded())
        return "\(n) pyro channels fire at once (~\(amps) A), over the 30 A fault trip,"
            + " so some may not fire. Stagger deployment triggers."
            + " Never stagger an air start: light no more than two igniters at once."
    }
    func pyroHealth(channel: Int) -> SensorHealth {   // channel 1...4; .na = not configured
        guard (1...4).contains(channel) else { return .na }
        return shState(12 + (channel - 1) * 2)
    }
    /// MEASURED continuity (SH_PYRO_MEAS_SHIFT, bits 24-30), reported for every
    /// channel whether or not it is configured for flight — unlike pyroHealth,
    /// which is config-gated because it feeds the go/no-go rollup.  This is the
    /// ground-test answer: .na = never tested this session, .ok = continuity
    /// present, .bad = tested and open.  Never .degraded.
    ///
    /// Returns nil when the rocket predates this field (all four read NA), so
    /// callers fall back to pyroHealth instead of showing "never tested"
    /// forever against older firmware.
    func pyroMeasuredContinuity(channel: Int) -> SensorHealth? {
        guard (1...4).contains(channel) else { return nil }
        let anyReported = (1...4).contains { shState(24 + ($0 - 1) * 2) != .na }
        guard anyReported else { return nil }
        return shState(24 + (channel - 1) * 2)
    }
    var hasSensorHealth: Bool { sensor_health != 0 }

    // Rows for the pre-launch health card.  Core sensors always shown; a pyro
    // channel appears only when configured for the flight (state != .na), and
    // one grey "Pyro" stands for none of them (user, 2026-12-28).
    // `detail` is an optional plain-language line (VoiceOver hint).
    struct SensorHealthRow: Identifiable {
        let name: String; let state: SensorHealth; var detail: String? = nil
        var id: String { name }
    }
    /// What is most often wrong comes first; the IMU and the barometer almost
    /// never are, so they are last (user, 2026-12-28). `PadVerdict` gives its
    /// reasons in the same order.
    var sensorHealthRows: [SensorHealthRow] {
        var rows = (1...4).filter { pyroHealth(channel: $0) != .na }
            .map { SensorHealthRow(name: "Pyro \($0)", state: pyroHealth(channel: $0)) }
        if rows.isEmpty { rows.append(SensorHealthRow(name: "Pyro", state: .na)) }
        rows.append(SensorHealthRow(name: "Battery", state: battHealth))
        if storageHealth != .na {   // OC-reported only; absent on older firmware / BS self-frames
            rows.append(SensorHealthRow(name: "Storage", state: storageHealth))
        }
        rows += [SensorHealthRow(name: "GNSS", state: gnssHealth),
                 SensorHealthRow(name: "Mag",  state: magHealth),
                 SensorHealthRow(name: "EKF",  state: ekfHealth)]
        if mountHealth != .na {     // "mo": absent on a manual code, off the pad, or from older firmware / BS
            rows.append(SensorHealthRow(name: "Mounting", state: mountHealth,
                                        detail: Self.mountHealthDetail(mountHealth)))
        }
        if gnssImuHealth != .na {   // "gi": absent from older firmware / a v5 rocket or BS
            rows.append(SensorHealthRow(name: "GNSS IMU", state: gnssImuHealth,
                                        detail: Self.gnssImuHealthDetail(gnssImuHealth, why: gnss_imu_why)))
        }
        rows += [SensorHealthRow(name: "IMU",  state: imuHealth),
                 SensorHealthRow(name: "Baro", state: baroHealth)]
        return rows
    }

    // Go/no-go rollup (#303).  Red = a hard fault waiting won't fix (baro/IMU/
    // battery BAD, a full/failing flight-log store, or a configured pyro with no
    // continuity).  Green needs every required item OK — including EKF
    // initialized/converged and a GNSS fix.  Mag and the GNSS board's IMU
    // ("gi") are advisory and never gate: neither is read below.
    // Storage is OC-reported: absent (N/A) on older firmware → ignored, not red.
    // #1755: an AUTO mounting not confirmed on the pad lately ("mo" degraded)
    // holds green back to amber but never turns it red: the frame is most
    // often still right, and the flight computer's thrust-axis check stands
    // guard in the boost.  N/A (a manual code, off the pad, older firmware or
    // BS) is ignored.
    // Amber = anything in between.
    // #1766: and only on the pad. A launch is armed in READY and PRELAUNCH; in
    // any other state the sensors say nothing about flying. LANDED above all:
    // the flight computer holds it (#317) until a power-cycle, or a flown-out
    // sim's (sim_active, NSF_SIM_ACTIVE) until its Stop, and a rocket launched
    // from it never enters INFLIGHT -- no deployment, no flight log. Its card
    // said "Ready to fly". INFLIGHT reads "In flight" (grey, no alarm); any
    // other state, a state the firmware could not name ("UNKNOWN" received)
    // included, reads "Do not fly". No state received yet: the sensors alone.
    enum FlightReadiness { case unknown, ready, caution, checkBatteryType, notReady, landed, landedSim, inFlight
        var label: String {
            switch self { case .unknown:   return "Waiting for telemetry…"
                          case .ready:     return "Ready to fly"
                          case .caution:   return "Not ready — check sensors"
                          // LiFePO4 is set, and the pack's voltage is too high for one.
                          case .checkBatteryType: return "Not ready: check battery type"
                          case .notReady:  return "Do not fly"
                          case .landed:    return "Do not fly — LANDED: power-cycle to re-arm"
                          case .landedSim: return "Do not fly — the sim's LANDED: press Stop on the SIM banner to re-arm"
                          case .inFlight:  return "In flight" }
        }
    }
    var flightReadiness: FlightReadiness {
        guard hasSensorHealth else { return .unknown }
        switch state {
        case "READY", "PRELAUNCH":             break
        case "LANDED":                         return sim_active ? .landedSim : .landed
        case "INFLIGHT":                       return .inFlight
        case "UNKNOWN" where !state_received:  break   // no state yet: the sensors alone
        default:                               return .notReady
        }
        let hardFault = [baroHealth, imuHealth, battHealth, storageHealth].contains(.bad)
            || (1...4).contains { pyroHealth(channel: $0) == .bad }
        if hardFault { return .notReady }
        var mustBeOK = [baroHealth, imuHealth, battHealth, ekfHealth, gnssHealth]
        if storageHealth != .na { mustBeOK.append(storageHealth) }   // #281/#278: low/full space gates green
        if mountHealth != .na { mustBeOK.append(mountHealth) }       // #1755: amber at worst (not in hardFault)
        for ch in 1...4 where pyroHealth(channel: ch) != .na { mustBeOK.append(pyroHealth(channel: ch)) }
        if mustBeOK.allSatisfy({ $0 == .ok }) { return .ready }
        return isNotItsBatteryType ? .checkBatteryType : .caution
    }

    /// LiFePO4 is set, and the pack's voltage is too high for one.
    var isNotItsBatteryType: Bool { battHealth == .degraded && lifepo4Charge == BatteryText.checkType }

    // ── FC boot progress ──────────────────────────────────────────────────
    // The FC spends ~10 s in setup_fc() before its state machine runs, and it
    // transmits no NonSensorData in that window — so the OC's zeroed
    // latest_non_sensor makes rocket_state read 0 == INITIALIZATION, and "FC
    // rail off", "FC still booting" and "FC genuinely initializing" all
    // rendered as the same bare INIT.  The FC now reports each step as it
    // STARTS (FC_BOOT_STATUS_MSG), and the OC forwards it ONLY while the FC is
    // still booting — so the absence of "bs" is itself information: the FC has
    // not spoken at all this session (see BootProgressLine).
    var fc_boot_step: Int?          // "bs": FcBootStep now starting (raw wire value)
    var fc_boot_ms: Int?            // "bt": ms since FC reset, saturating at 65535
    var fc_boot_degraded: Int = 0   // "bd": FCB_DEG_* bits; key omitted on a normal boot

    /// setup_fc()'s reportable steps (RocketComputerTypes.h FcBootStep).  The
    /// wire enum is append-only, so an unrecognized value must still render —
    /// a newer FC may report a step this build has never heard of.
    enum FcBootStep: Int {
        case links = 0, nvs, sensors, gnss, servos, complete
        /// FCB_RESCUE: not a step but where a boot that cannot finish ends up.
        /// The FC's last boots stalled in setup or kept resetting, so it brought
        /// up only the out-computer link and serves firmware updates and nothing
        /// else, until an update lands or the rocket is power-cycled
        /// (flight_computer fc_rescue_policy.h).  Outside the progress range on
        /// the wire, hence the explicit value.
        case rescue = 64
        /// FCB_NO_FLIGHT_LOOP: setup finished, but the flight task could not be
        /// created (too little internal RAM for its stack), so no flight loop
        /// runs: no data, no commands, no flight.  It used to stop at COMPLETE
        /// and read "Flight computer ready" while the dashboard sat on
        /// "Syncing…" (Beetle bench image, 2026-10-26).  Only another image
        /// fixes it, flashed over USB: the app's update needs the flight loop.
        case noFlightLoop = 65
        var label: String {
            switch self {
            case .links:    return "Linking to flight computer"
            case .nvs:      return "Loading saved settings"
            case .sensors:  return "Starting sensors"
            case .gnss:     return "Starting GNSS"
            case .servos:   return "Starting servos"
            case .complete: return "Flight computer ready"
            case .rescue:   return "Rescue mode — ready for a firmware update"
            case .noFlightLoop: return "Flight computer not running — no flight loop"
            }
        }
    }

    /// One frame's view of the FC boot, rendered as the secondary line under
    /// the rocket state.  Kept a value type so the view rebuilds it per frame.
    struct FcBootProgress: Equatable {
        let step: Int          // raw "bs" — may outrun the FcBootStep this build knows
        let elapsedMs: Int     // "bt"
        let degradedBits: Int  // "bd"

        var knownStep: FcBootStep? { FcBootStep(rawValue: step) }

        /// The FC is in rescue mode: it will not finish booting on its own, and
        /// a flight computer firmware update is the thing it is waiting for.
        var isRescue: Bool { knownStep == .rescue }

        /// The FC finished starting but runs no flight loop, and nothing the
        /// app can send will change that.
        var isNoFlightLoop: Bool { knownStep == .noFlightLoop }

        // FCB_DEG_* (RocketComputerTypes.h).  A set bit means the step finished
        // DEGRADED and boot CONTINUED — nothing stopped, which is exactly why
        // it has to be said out loud: a dead receiver or an unread config
        // otherwise only shows up as a missing fix or wrong settings in flight.
        static let degSensors = 0x01
        static let degGnss    = 0x02
        static let degServos  = 0x04
        static let degNvs     = 0x08

        var degradedSubsystems: [String] {
            var names: [String] = []
            if degradedBits & Self.degSensors != 0 { names.append("sensors") }
            if degradedBits & Self.degGnss    != 0 { names.append("GNSS") }
            if degradedBits & Self.degServos  != 0 { names.append("servos") }
            if degradedBits & Self.degNvs     != 0 { names.append("saved settings") }
            return names
        }

        /// How long the app watches this SAME step before calling it stuck.
        /// PER STEP, because their legitimate durations differ by four orders
        /// of magnitude — measured on the bench 2026-08-19 (FC boot, healthy
        /// board): LINKS 3 ms, NVS 12 ms, SENSORS ~21 s, GNSS 11 ms,
        /// SERVOS 4.2 s, setup_fc complete at 25.4 s.
        ///
        /// SENSORS is the outlier and must not be judged by the others: GNSS
        /// bootstrap runs INSIDE sensor_collector.begin(), which blocks until a
        /// ~35 s deadline when the module is unresponsive, so a healthy board
        /// legitimately sits here for tens of seconds. A single 12 s threshold
        /// (what this shipped with before the bench run) flagged EVERY normal
        /// boot as stalled — the precise way to train an operator to ignore the
        /// one warning this feature exists to give.
        static func stallAfter(_ step: FcBootStep?) -> TimeInterval {
            switch step {
            case .sensors: return 45   // ~35 s GNSS bring-up deadline + margin
            case .servos:  return 15   // neutral settle measured at 4.2 s
            default:       return 8    // links/NVS/GNSS are all milliseconds
            }
        }

        /// `dwell` is the app's own time on the current step, NOT elapsedMs:
        /// "bt" is stamped when the step STARTS and then repeats unchanged in
        /// every frame, so a wedged boot and a just-started one carry the same
        /// "bt" — only the dwell separates them.  FCB_COMPLETE is exempt: the
        /// FC has finished and the app is just waiting for the first real
        /// NonSensorData to arrive.  So are rescue mode and "no flight loop",
        /// which stay put by design: "no progress" would only tell the operator
        /// to keep waiting.
        func isStalled(dwell: TimeInterval) -> Bool {
            knownStep != .complete && !isRescue && !isNoFlightLoop
                && dwell >= Self.stallAfter(knownStep)
        }

        /// The secondary line.  `dwell` defaults to 0 = "just seen", so a caller
        /// with no clock of its own still gets the step and any degraded bits.
        func line(dwell: TimeInterval = 0) -> String {
            var parts = [knownStep?.label ?? "Starting up…"]
            if isStalled(dwell: dwell) {
                // FCB_SENSORS covers GNSS bring-up too — sensor_collector.begin()
                // blocks to its ~35 s deadline when the module is dead — so a boot
                // parked there IS the dead-GNSS stall, and naming it is the
                // difference between "wait longer" and "check the receiver".
                parts.append(knownStep == .sensors
                    ? "no progress for \(Int(dwell))s, GNSS may be dead"
                    : "no progress for \(Int(dwell))s")
            }
            if !degradedSubsystems.isEmpty {
                parts.append("degraded: " + degradedSubsystems.joined(separator: ", "))
            }
            return parts.joined(separator: " — ")
        }
    }

    /// nil on every frame from a running FC — "bs" rides only the boot window.
    var fcBootProgress: FcBootProgress? {
        guard let step = fc_boot_step else { return nil }
        return FcBootProgress(step: step,
                              elapsedMs: fc_boot_ms ?? 0,
                              degradedBits: fc_boot_degraded)
    }

    // Short JSON keys → Swift property names (saves ~150 bytes in BLE payload)
    enum CodingKeys: String, CodingKey {
        case soc
        case battery_type = "btp"      // #2157
        case battery_slept = "slp"     // #2157
        case current = "cur"
        case cam_current = "ccur"      // #850
        case servo_current = "scur"    // #850
        case scap_voltage = "scap"     // #1166
        case holdup_state = "hu"       // #1166
        case pyro_fault_trips = "pft"  // #1553
        case pyro_fault_peak_a = "pfa" // #1553
        case pyro_overlap = "pfo"      // #1553
        case pyro_radio_report = "pr"  // #2157, a base station's
        case modem_fw = "mfw"          // #412
        case modem_state = "mst"       // #412
        case voltage = "vol"
        case latitude = "lat"
        case longitude = "lon"
        case num_sats = "nsat"
        case gnss_h_acc_m = "hacc"     // #552
        case gnss_track = "gt"         // tracked satellites + strongest signal, no fix only; direct link only
        case state = "st"
        case active_file = "af"
        case rx_kbs = "rxk"
        case wr_kbs = "wrk"
        case frames_rx = "frx"
        case frames_drop = "fdr"
        case flight_id = "fid"
        case max_alt_m = "malt"
        case max_speed_mps = "mspd"
        case pressure_alt = "palt"
        case altitude_rate = "arate"
        case gnss_alt = "galt"
        case last_fix_lat = "fla"
        case last_fix_lon = "flo"
        case last_fix_age_s = "fag"
        case vel_e = "ve"      // #191 EKF ENU velocity
        case vel_n = "vn"
        case vel_u = "vu"
        case low_g_x = "lx"
        case low_g_y = "ly"
        case low_g_z = "lz"
        case high_g_x = "hx"
        case high_g_y = "hy"
        case high_g_z = "hz"
        case gyro_x = "gx"
        case gyro_y = "gy"
        case gyro_z = "gz"
        case roll_cmd = "rcmd"
        case q0, q1, q2, q3
        case rssi, snr
        case hop_channel = "hch"
        case netid_drops = "nidd"
        case netid_heard = "nidh"
        case bs_scan_s = "bscn"
        case size_drops = "szd"
        case bs_soc = "bsoc"
        case bs_voltage = "bvol"
        case bs_current = "bcur"
        case pack_voltage = "pvol"
        case pack_cell1 = "pc1"
        case pack_cell2 = "pc2"
        case bs_log_silence_remaining_s = "slrm"
        case imu_orient_packed = "imo"
        // Packed flight-status bitfield (replaces lnch/vapo/aapo/land/pwr/
        // cam/log/bslog).  Bit layout mirrors TR_BLE_To_APP.cpp.
        case flight_status_bits = "fs"
        case pyro_status_bits = "ps"  // packed bitfield: b0=armed (global), then (cont,fired) per channel 1..4
        case sensor_health = "h"      // #303 scorecard: 2 bits/sensor, see RocketComputerTypes.h
        case gnss_imu_state = "gi"    // GNSS board IMU: SensorHealth value; BS link: every 3 s
        case gnss_imu_why = "gw"      // why "gi" is 2 or 3: FCS_GNSS_IMU_WHY_*; direct link only
        case mount_state = "mo"       // #1755: AUTO mounting confirmed on the pad lately; BS link: every 3 s
        case lora_region = "lrg"      // the rocket's LoRa region code; BS link: every 3 s
        case source_rocket_id = "rid"
        case source_unit_name = "run"
        case source_unit_id = "rui"
        case duplicate_id = "dup"      // three rockets, one base station
        case data_status = "ds"        // #95
        case data_age_ms = "age"       // #95
        case fields_trimmed = "tr"     // #282: frame trimmed to fit MTU
        // FC boot progress, Tier 1 right after "st" because it QUALIFIES the
        // state; all three are absent once the FC is running.
        case fc_boot_step = "bs"
        case fc_boot_ms = "bt"
        case fc_boot_degraded = "bd"
    }

    // Custom decoder: non-optional fields with defaults need decodeIfPresent
    init(from decoder: Decoder) throws {
        let c = try decoder.container(keyedBy: CodingKeys.self)
        // #293: tolerate a high-value field emitted as a float or string instead
        // of an int — firmware-contract drift on one field would otherwise throw
        // and the catch discards the WHOLE telemetry frame. Mirrors the defensive
        // config decode. Float fields already accept int JSON, so only the ints
        // below need this.
        // Int(_:) traps on a number it cannot hold: such a one is none.
        func whole(_ d: Double) -> Int? { d.isFinite && abs(d) < 1e15 ? Int(d) : nil }
        func flexInt(_ key: CodingKeys) -> Int? {
            if let i = try? c.decodeIfPresent(Int.self, forKey: key) { return i }
            if let d = try? c.decodeIfPresent(Double.self, forKey: key) { return whole(d) }
            if let s = try? c.decodeIfPresent(String.self, forKey: key) {
                return Int(s) ?? Double(s).flatMap(whole)
            }
            return nil
        }
        soc = try c.decodeIfPresent(Float.self, forKey: .soc)
        battery_type = flexInt(.battery_type)
        battery_slept = flexInt(.battery_slept) == 1
        // As a base station from before the setting relays it.
        let relayed = BatteryCode.ofSoc(soc)
        if relayed != .percent {
            soc = nil
            battery_type = relayed.rawValue
        }
        current = try c.decodeIfPresent(Float.self, forKey: .current)
        // #850: decodeIfPresent, so an absent key stays nil ("no monitor
        // fitted") rather than becoming 0 ("measured zero amps").
        cam_current = try c.decodeIfPresent(Float.self, forKey: .cam_current)
        servo_current = try c.decodeIfPresent(Float.self, forKey: .servo_current)
        // #1166: absent stays nil ("no sense line / relay"), never 0.
        scap_voltage = try c.decodeIfPresent(Float.self, forKey: .scap_voltage)
        holdup_state = flexInt(.holdup_state)
        // #1553: same shape — absent stays nil ("no trip / no consent stage").
        pyro_fault_trips = flexInt(.pyro_fault_trips)
        pyro_fault_peak_a = try c.decodeIfPresent(Float.self, forKey: .pyro_fault_peak_a)
        pyro_overlap = flexInt(.pyro_overlap)
        pyro_radio_report = flexInt(.pyro_radio_report)              // absent stays nil, and 0 is a report
        // #412: absent stays nil ("no daughterboard on this board"), never 0.
        // flexInt for the same reason every integer key uses it (#571): one
        // field emitted as a float would otherwise throw and lose the frame.
        modem_state = flexInt(.modem_state)
        modem_fw = try c.decodeIfPresent(String.self, forKey: .modem_fw)
        voltage = try c.decodeIfPresent(Float.self, forKey: .voltage)
        latitude = try c.decodeIfPresent(Double.self, forKey: .latitude)
        longitude = try c.decodeIfPresent(Double.self, forKey: .longitude)
        // #571: complete the #293 hardening — every integer key goes through
        // flexInt. The stragglers below were still strict decodeIfPresent, so
        // ONE field emitted as float/string (firmware-contract drift) threw in
        // init(from:) and the caller's catch discarded the WHOLE frame — on a
        // BS-relayed stream that made the rocket vanish from the dashboard
        // instead of degrading one field.
        num_sats = flexInt(.num_sats) ?? 0
        num_sats_received = c.contains(.num_sats)
        // #552: nil when the key is absent — NOT 0, which would read as a
        // perfect fix. flexInt tolerates the firmware sending it as a
        // number or a string, like every other numeric key here.
        gnss_h_acc_m = flexInt(.gnss_h_acc_m)
        gnss_track = flexInt(.gnss_track)                            // absent stays nil: the count alone
        state = try c.decodeIfPresent(String.self, forKey: .state) ?? "UNKNOWN"
        state_received = c.contains(.state)
        active_file = try c.decodeIfPresent(String.self, forKey: .active_file) ?? ""
        rx_kbs = try c.decodeIfPresent(Float.self, forKey: .rx_kbs)
        wr_kbs = try c.decodeIfPresent(Float.self, forKey: .wr_kbs)
        frames_rx = UInt32(clamping: flexInt(.frames_rx) ?? 0)      // #571
        frames_drop = UInt32(clamping: flexInt(.frames_drop) ?? 0)  // #571
        flight_id = flexInt(.flight_id).flatMap { (1...65535).contains($0) ? UInt16($0) : nil }
        max_alt_m = try c.decodeIfPresent(Float.self, forKey: .max_alt_m)
        max_speed_mps = try c.decodeIfPresent(Float.self, forKey: .max_speed_mps)
        pressure_alt = try c.decodeIfPresent(Float.self, forKey: .pressure_alt)
        altitude_rate = try c.decodeIfPresent(Float.self, forKey: .altitude_rate)
        gnss_alt = try c.decodeIfPresent(Float.self, forKey: .gnss_alt)
        last_fix_lat = try c.decodeIfPresent(Double.self, forKey: .last_fix_lat)
        last_fix_lon = try c.decodeIfPresent(Double.self, forKey: .last_fix_lon)
        last_fix_age_s = flexInt(.last_fix_age_s)
        vel_e = try c.decodeIfPresent(Float.self, forKey: .vel_e)
        vel_n = try c.decodeIfPresent(Float.self, forKey: .vel_n)
        vel_u = try c.decodeIfPresent(Float.self, forKey: .vel_u)
        low_g_x = try c.decodeIfPresent(Float.self, forKey: .low_g_x)
        low_g_y = try c.decodeIfPresent(Float.self, forKey: .low_g_y)
        low_g_z = try c.decodeIfPresent(Float.self, forKey: .low_g_z)
        high_g_x = try c.decodeIfPresent(Float.self, forKey: .high_g_x)
        high_g_y = try c.decodeIfPresent(Float.self, forKey: .high_g_y)
        high_g_z = try c.decodeIfPresent(Float.self, forKey: .high_g_z)
        gyro_x = try c.decodeIfPresent(Float.self, forKey: .gyro_x)
        gyro_y = try c.decodeIfPresent(Float.self, forKey: .gyro_y)
        gyro_z = try c.decodeIfPresent(Float.self, forKey: .gyro_z)
        roll_cmd = try c.decodeIfPresent(Float.self, forKey: .roll_cmd)
        q0 = try c.decodeIfPresent(Float.self, forKey: .q0)
        q1 = try c.decodeIfPresent(Float.self, forKey: .q1)
        q2 = try c.decodeIfPresent(Float.self, forKey: .q2)
        q3 = try c.decodeIfPresent(Float.self, forKey: .q3)
        rssi = try c.decodeIfPresent(Float.self, forKey: .rssi)
        snr = try c.decodeIfPresent(Float.self, forKey: .snr)
        hop_channel = flexInt(.hop_channel)                          // #571
        netid_drops = flexInt(.netid_drops)                          // #571
        netid_heard = flexInt(.netid_heard)
        bs_scan_s = flexInt(.bs_scan_s)
        size_drops = flexInt(.size_drops)                            // #838 item 4
        bs_soc = try c.decodeIfPresent(Float.self, forKey: .bs_soc)
        bs_voltage = try c.decodeIfPresent(Float.self, forKey: .bs_voltage)
        bs_current = try c.decodeIfPresent(Float.self, forKey: .bs_current)
        pack_voltage = try c.decodeIfPresent(Float.self, forKey: .pack_voltage)   // #714
        pack_cell1 = try c.decodeIfPresent(Float.self, forKey: .pack_cell1)
        pack_cell2 = try c.decodeIfPresent(Float.self, forKey: .pack_cell2)
        bs_log_silence_remaining_s = flexInt(.bs_log_silence_remaining_s).map { UInt16(clamping: $0) }  // #571
        imu_orient_packed = flexInt(.imu_orient_packed)   // #293: tolerant, like fs/ps
        flight_status_bits = flexInt(.flight_status_bits) ?? 0   // #293: tolerant
        flags_received = c.contains(.flight_status_bits)
        pyro_status_bits = flexInt(.pyro_status_bits) ?? 0       // #293: tolerant
        sensor_health = flexInt(.sensor_health) ?? 0                 // #571
        gnss_imu_state = flexInt(.gnss_imu_state)                    // absent stays nil = N/A
        gnss_imu_why = flexInt(.gnss_imu_why)                        // absent stays nil: the colour's own line
        mount_state = flexInt(.mount_state)                          // #1755: absent stays nil = N/A
        lora_region = flexInt(.lora_region)                          // absent stays nil: none reported
        source_rocket_id = flexInt(.source_rocket_id)                // #571: rid is the demux key
        source_unit_name = try c.decodeIfPresent(String.self, forKey: .source_unit_name)
        // Not a string (no firmware sends that): read as not sent, never at
        // the cost of the frame.
        source_unit_id = (try? c.decodeIfPresent(String.self, forKey: .source_unit_id)) ?? nil
        duplicate_id = flexInt(.duplicate_id)
        // #95: missing "ds" → .live (older firmware doesn't emit it)
        let dsRaw = flexInt(.data_status) ?? 0                       // #571
        data_status = DataStatus(rawValue: dsRaw) ?? .live
        data_age_ms = UInt32(clamping: flexInt(.data_age_ms) ?? 0)   // #293: tolerant
        let trimRaw = flexInt(.fields_trimmed) ?? 0                  // #282
        fields_trimmed = trimRaw != 0
        // 2 is the one value that says Tier 1 is whole; 1, or a value this app
        // predates, reads as the case the operator needs told about.
        tier1_trimmed = trimRaw != 0 && trimRaw != 2
        // Absent on every frame from a running FC, and "bd" is absent on a
        // normal boot as well — lenient like hch/nidd, never an error.
        fc_boot_step = flexInt(.fc_boot_step)
        fc_boot_ms = flexInt(.fc_boot_ms)
        fc_boot_degraded = flexInt(.fc_boot_degraded) ?? 0
    }

    // Default memberwise init (for creating empty telemetry)
    init() {}

    // Computed properties for display
    /// Clamped to 0...100 for display only — the stored value and the CSV keep
    /// whatever came off the wire. SOC is packed as an i16 spanning -25...125%
    /// for headroom, so an exact 0% round-trips to -0.00077 and "%.1f%%" prints
    /// it as "-0.0%", which is what a rocket on USB shows on every line.
    var socDisplay: String {
        if let soc = soc {
            // The `+ 0` is what actually kills "-0.0%", and it is not
            // redundant with the clamp: the OC prints SOC to one decimal, so
            // an exact 0% arrives as the literal -0.0, and -0.0 == 0 means
            // max(0, soc) hands it straight back. Adding positive zero is the
            // IEEE way to drop the sign.
            return String(format: "%.1f%%", min(100, max(0, soc)) + 0)
        }
        return lifepo4Charge ?? "N/A"
    }

    /// The Charge reading of a LiFePO4 pack, which has no percentage.
    private var lifepo4Charge: String? {
        BatteryText.charge(code: batteryCode, volts: voltage, health: battHealth)
    }

    /// #850: format a high-side-switch load current for display.
    ///
    /// Amps with 2 decimals at 1 A and above, whole milliamps below — the
    /// TPS22811 GIMON spread is +/-13%, so finer absolute precision would be a
    /// fiction, but that error is a stable per-board GAIN term and relative
    /// movement is faithful. Watching for a stalled servo depends on the
    /// latter, not the former.
    ///
    /// nil renders as an em dash: the key was absent, meaning this board has no
    /// monitor fitted. Never render that as 0.
    ///
    /// Android twin: `railAmpsDisplay(Float?)`.
    static func railAmpsDisplay(_ amps: Float?) -> String {
        guard let a = amps else { return "—" }
        return a >= 1.0 ? String(format: "%.2f A", a)
                        : String(format: "%.0f mA", a * 1000)
    }

    var camCurrentDisplay: String { Self.railAmpsDisplay(cam_current) }
    var servoCurrentDisplay: String { Self.railAmpsDisplay(servo_current) }

    var voltageDisplay: String {
        if let voltage = voltage {
            return String(format: "%.2f V", voltage)
        }
        return "N/A"
    }

    var currentDisplay: String {
        if let current = current {
            return String(format: "%.0f mA", current)
        }
        return "N/A"
    }

    var coordinatesDisplay: String {
        if let lat = latitude, let lon = longitude {
            return String(format: "%.6f, %.6f", lat, lon)
        }
        return "N/A"
    }

    var maxAltDisplay: String {
        if let max_alt_m = max_alt_m {
            return UnitFormatter.altitude(Double(max_alt_m))
        }
        return "N/A"
    }

    var maxSpeedDisplay: String {
        if let max_speed_mps = max_speed_mps {
            return UnitFormatter.speed(Double(max_speed_mps))
        }
        return "N/A"
    }

    var pressureAltDisplay: String {
        if let alt = pressure_alt {
            return UnitFormatter.altitude(Double(alt))
        }
        return "N/A"
    }

    var altitudeRateDisplay: String {
        if let rate = altitude_rate {
            return UnitFormatter.speed(Double(rate))
        }
        return "N/A"
    }

    // IMU display helpers.  Values are converted to the display unit (m/s² or
    // g); the unit label is shown separately by the IMU row.
    var lowGDisplay: String {
        if let x = low_g_x, let y = low_g_y, let z = low_g_z {
            let s = UnitSystem.current
            return String(format: "%.2f  %.2f  %.2f",
                          UnitFormatter.accelerationValue(Double(x), system: s),
                          UnitFormatter.accelerationValue(Double(y), system: s),
                          UnitFormatter.accelerationValue(Double(z), system: s))
        }
        return "N/A"
    }

    var highGDisplay: String {
        if let x = high_g_x, let y = high_g_y, let z = high_g_z {
            let s = UnitSystem.current
            return String(format: "%.1f  %.1f  %.1f",
                          UnitFormatter.accelerationValue(Double(x), system: s),
                          UnitFormatter.accelerationValue(Double(y), system: s),
                          UnitFormatter.accelerationValue(Double(z), system: s))
        }
        return "N/A"
    }

    var gyroDisplay: String {
        if let x = gyro_x, let y = gyro_y, let z = gyro_z {
            return String(format: "%.1f  %.1f  %.1f", x, y, z)
        }
        return "N/A"
    }

    // Attitude display helpers
    var rollDisplay: String {
        if let r = roll { return String(format: "%.1f\u{00B0}", r) }
        return "N/A"
    }

    var pitchDisplay: String {
        if let p = pitch { return String(format: "%.1f\u{00B0}", p) }
        return "N/A"
    }

    var yawDisplay: String {
        if let y = yaw { return String(format: "%.1f\u{00B0}", y) }
        return "N/A"
    }

    var rollCmdDisplay: String {
        if let r = roll_cmd { return String(format: "%.1f\u{00B0}", r) }
        return "N/A"
    }

    // LoRa signal display helpers
    var rssiDisplay: String {
        if let rssi = rssi {
            return String(format: "%.0f dBm", rssi)
        }
        return "N/A"
    }

    var snrDisplay: String {
        if let snr = snr {
            return String(format: "%.1f dB", snr)
        }
        return "N/A"
    }

    // Base station battery display helpers
    /// Same clamp and negative-zero guard as `socDisplay` — the base station's
    /// pack reaches 0 the same way the rocket's does, and would print the same
    /// "-0.0%".
    /// #714: the flight pack on the base station's charger jack, as one line
    /// under the Base Stn row — the pack, the two cells, and how far apart
    /// they are once that is worth saying. Nil when no pack is connected.
    /// Android renders the identical string.
    static let packCellDeltaNoteV: Float = 0.10
    var packDisplay: String? {
        guard let pack = pack_voltage else { return nil }
        var s = String(format: "Flight pack %.2f V", pack)
        if let c1 = pack_cell1, let c2 = pack_cell2 {
            s += String(format: " · cells %.2f / %.2f V", c1, c2)
            let delta = abs(c1 - c2)
            if delta > TelemetryData.packCellDeltaNoteV {
                s += String(format: " · differ by %.2f V", delta)
            }
        }
        return s
    }

    var bsSocDisplay: String {
        if let soc = bs_soc {
            return String(format: "%.1f%%", min(100, max(0, soc)) + 0)
        }
        return "N/A"
    }

    var bsVoltageDisplay: String {
        if let voltage = bs_voltage {
            return String(format: "%.2f V", voltage)
        }
        return "N/A"
    }

    var bsCurrentDisplay: String {
        if let current = bs_current {
            return String(format: "%.0f mA", current)
        }
        return "N/A"
    }

    /// Whether the rocket itself is currently writing its onboard flight
    /// log.  The raw `logging_active` flag comes from the OC's
    /// `logger.isLoggingActive()` which returns true while the end-flight
    /// queue is still draining — so for several seconds post-landing it
    /// stays true, and if the drain wedges (END_FLIGHT lost over I2C, etc.)
    /// it can stick true indefinitely.
    ///
    /// Only suppress the indicator during the post-flight drain window
    /// (state == LANDED).  Trust the flag in every other state — manual
    /// pre-flight bench-test logging from READY/PRELAUNCH is a real
    /// scenario and the button label needs to flip to "Stop Rocket Log"
    /// when it succeeds (#137 originally over-gated this to INFLIGHT only).
    /// A stuck-true that survives the user resetting to READY is a genuine
    /// anomaly; surfacing it is more useful than hiding it.
    var rocketLoggingActive: Bool {
        if state == "LANDED" { return false }
        return logging_active
    }

    // ── Relayed IMU orientation (#390) ─────────────────────────────────────
    // Wire layout mirrors LORA2_ORIENT_* in RocketComputerTypes.h:
    // bits 0-4 = discrete code (31 = auto-exact, no code), bits 5-6 = mode
    // (1 default / 2 manual / 3 auto; 0 never arrives — the BS omits "imo").

    var relayedOrientationMode: IMUOrientationMode {
        guard let packed = imu_orient_packed else { return .unknown }
        let code = packed & 0x1F
        switch (packed >> 5) & 0x3 {
        case 1: return .defaultMounting
        case 2: return .manual
        case 3: return code == 31 ? .autoExact : .autoSnap
        default: return .unknown
        }
    }

    var relayedOrientationName: String {
        guard let packed = imu_orient_packed,
              relayedOrientationMode != .unknown else { return "" }
        let code = UInt8(packed & 0x1F)
        // Auto-exact carries no discrete code — name it so the IMU card's
        // line still renders (it gates on a non-empty name).
        return code < 24 ? FlightSettingsData.b2rName(code: code) : "custom"
    }
}

/// Format an elapsed-time interval as H:MM:SS (or M:SS when under an hour).
/// Used in place of bare seconds so multi-minute waits read as durations
/// the operator can scan at a glance — e.g. "4:32" remaining on the BS
/// silence-close, or "1:03:15" since the last received packet during a
/// long stale stretch.  Negative or implausibly large values clamp to 0.
func formatElapsed(seconds: Int) -> String {
    let s = max(0, seconds)
    let h = s / 3600
    let m = (s % 3600) / 60
    let sec = s % 60
    if h > 0 {
        return String(format: "%d:%02d:%02d", h, m, sec)
    }
    return String(format: "%d:%02d", m, sec)
}

/// Convenience: same as the Int version but for milliseconds, rounded to
/// the nearest second.  Avoids divisor noise at the call site.
func formatElapsed(ms: UInt32) -> String {
    return formatElapsed(seconds: Int((ms + 500) / 1000))
}
