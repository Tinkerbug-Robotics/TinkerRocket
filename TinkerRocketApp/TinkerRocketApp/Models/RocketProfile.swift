//
//  RocketProfile.swift
//  TinkerRocketApp
//
//  A rocket's settings (docs/plans/rockets-and-devices.md): gains, biases,
//  roll profile, camera, pyro and the rest of what a board is sent. One record
//  per rocket, with the rocket's id, kept by the app and not by a flight
//  computer, so the same settings go to whichever board flies in that
//  airframe. The groups the rocket owns (`ownedGroups`) are the ones somebody
//  chose: a person's edit, or a value a board vouched for. A board in the
//  rocket is sent those and is read for the rest (ActiveRocketSyncer). A
//  board's calibrations are the board's (BoardRecord).
//
//  Field defaults mirror RocketConfig (BLETypes.swift) and the firmware
//  factory defaults, so a new rocket's settings match an out-of-the-box
//  board.  Keep them in sync if the firmware defaults change.
//
//  Config export (#297): the export deliberately mirrors this full
//  RocketProfile — the complete GUI-editable set — NOT the flight
//  FlightSettingsData snapshot.  The two are non-overlapping supersets by
//  design: app-only recovery fields (drogueRateFps, mainRateFps,
//  mainDeployAltAglFt, notes, waypoint metadata) never reach
//  the flight .bin, and snapshot-only fields (d_lpf_hz, gain-schedule params,
//  roll_rate_set_point, IMU full-scales) aren't part of the editable profile.
//  So a field "missing from the export" is intended, not an omission.
//

import Foundation

/// LEGACY segment mode (pre-v4 firmware; ROLL_SEG_* in RocketComputerTypes.h).
/// Since firmware v4 the profile is pure (time, angle) waypoints — the target
/// ramps linearly between them, null-rate flies before the first waypoint, and
/// the last angle holds after it. The enum survives only for the wire byte
/// (always sent as .angle) and for decoding old saved profiles.
enum RollSegmentMode: UInt8, Codable, CaseIterable {
    case angle    = 0
    case nullRate = 1
}

/// One roll-profile waypoint.  `id` gives SwiftUI stable identity in the
/// editor; it is persisted but otherwise carries no wire meaning.
/// `mode` is legacy (see RollSegmentMode) — ignored by v4+ firmware and no
/// longer editable; kept so old saved profiles still decode.
struct RollWaypoint: Codable, Equatable, Identifiable {
    var id: UUID = UUID()
    var timeSeconds: Float
    var angleDeg: Float
    var mode: RollSegmentMode = .angle
}

/// Saved magnetometer hard-iron calibration: the phone's copy of what the
/// board has, sent back only to a board that has none (CalibrationSync).  Tagged with the hardware ID it was
/// captured on: applying a cal taken on a different board would make heading
/// drift, so it is kept in that board's record (BoardRecord) and only there.
struct MagCalData: Codable, Equatable {
    var offsetX: Int16        // hard-iron offset, raw IIS2MDC LSB (0.15 µT/LSB)
    var offsetY: Int16
    var offsetZ: Int16
    var fieldR_uT: Float      // fitted Earth-field magnitude when accepted
    var residualUT: Float     // fit RMS residual when accepted
    var calibratedOnUnitID: String   // hardware ID of the board cal ran on
    var calibratedAt: Date
    /// The rocket the board was in when it was calibrated: the offset is also
    /// that of what is mounted around the board. nil: not known.
    var rocketId: UUID? = nil
}

extension MagCalData {
    /// Without a rocket, or with one that is no ID, it is a calibration all the
    /// same.
    init(from decoder: Decoder) throws {
        let c = try decoder.container(keyedBy: CodingKeys.self)
        offsetX = try c.decode(Int16.self, forKey: .offsetX)
        offsetY = try c.decode(Int16.self, forKey: .offsetY)
        offsetZ = try c.decode(Int16.self, forKey: .offsetZ)
        fieldR_uT = try c.decode(Float.self, forKey: .fieldR_uT)
        residualUT = try c.decode(Float.self, forKey: .residualUT)
        calibratedOnUnitID = try c.decode(String.self, forKey: .calibratedOnUnitID)
        calibratedAt = try c.decode(Date.self, forKey: .calibratedAt)
        rocketId = try? c.decode(UUID.self, forKey: .rocketId)
    }
}

/// Saved on-pad sensor calibration (issue #132): gyro zero-rate bias (raw
/// LSB) + high-g accel bias (m/s²).  Like mag cal it's board-specific, so
/// it's tagged with the hardware ID it was captured on and kept in that
/// board's record.  The low-g accelerometer is the cal reference and isn't
/// itself corrected, so there's nothing to store for it.
struct SensorCalData: Codable, Equatable {
    var gyroX: Int16
    var gyroY: Int16
    var gyroZ: Int16
    var hgX: Float            // high-g accel bias, m/s²
    var hgY: Float
    var hgZ: Float
    var calibratedOnUnitID: String
    var calibratedAt: Date
}

struct RocketProfile: Codable, Equatable, Identifiable {
    // MARK: Identity / meta
    /// The rocket these settings are of.
    var id: UUID = UUID()
    /// The rocket's name, and further down its recovery numbers: copies that
    /// RocketProfileStore.updateRocket keeps in step, for the screens, flight
    /// records and callouts that read them off the active settings.
    var name: String
    var notes: String = ""
    var createdAt: Date = Date()
    var updatedAt: Date = Date()
    /// The groups the rocket has a chosen value for, in table order. The
    /// others hold a factory default, or what a board reported without
    /// vouching for it: shown, never sent. Only ever grows, in
    /// RocketProfileStore.
    var ownedGroups: [ConfigGroup] = []

    // MARK: Rocket toggles
    var servoControlEnabled: Bool = true
    var gainScheduleEnabled: Bool = true
    var useAngleControl: Bool = false
    var rollDelayMs: UInt16 = 0
    // Control-authority speed gate (m/s). Roll control and flight stabilization wait for
    // BOTH the activation delay and this airspeed. 0 = no speed gate, which is
    // the firmware default (config::ROLL_CONTROL_MIN_SPEED_MPS).
    var rollMinSpeedMps: Float = 0
    var rateCapDps: Float = 60          // outer-loop angle→rate cap (deg/s)
    var kpAngle: Float = 2.0            // outer angle-loop P-gain (cascaded angle control)
    var flightStabilizationEnabled: Bool = false
    // Flight stabilization params. Defaults MUST equal config.h (PN_*): "Send All
    // Settings to Board" sends them as shown, so a mismatch here silently
    // re-tunes flight stabilization.
    var pnNavGain: Float = 5.0          // config::PN_NAV_GAIN
    var pnMaxAccel: Float = 20.0        // config::PN_MAX_ACCEL_MPS2
    var pnAccelToFin: Float = 4.0       // config::PN_ACCEL_TO_FIN_DEG
    var pnMaxFinDeg: Float = 15.0       // config::PN_MAX_FIN_DEG
    var pnMinSpeed: Float = 15.0        // config::PN_MIN_SPEED_MPS
    var pnCoastDelayMs: UInt16 = 0      // config::PN_COAST_DELAY_MS
    var pnTargetAltM: Float = 600.0     // config::PN_TARGET_ALT_M
    var pnTargetMode: UInt8 = 0         // GUIDE_TARGET_OVERHEAD (Phase 1: locked)
    var pnTargetE: Float = 0
    var pnTargetN: Float = 0
    // Station-keep PD gains + law selector (#534). Defaults MUST equal config.h
    // (PN_KP_POS_PER_S2 / PN_KD_VEL_PER_S / FLIGHT_STABILIZATION_LAW_DEFAULT), as above.
    // The gains are PROVISIONAL (seeded from the sim's flight stabilization scenario,
    // pending the #534 acceptance A/B); keep them in lockstep with config.h
    // and tinkerrocket-sim scenarios.py.
    var pnKpPos: Float = 0.8            // config::PN_KP_POS_PER_S2
    var pnKdVel: Float = 1.5            // config::PN_KD_VEL_PER_S
    var pnFlightStabilizationLaw: UInt8 = 0        // config::FLIGHT_STABILIZATION_LAW_DEFAULT (0 = PN, 1 = station-keep)
    // Flight stabilization tilt limits (cmd 65 tail, offsets 45/49): the off-vertical
    // angle above which the FC latches flight stabilization off for the rest of the
    // flight, before and after burnout.  Defaults MUST equal config.h.  The
    // FC accepts (0, 60] deg; reported back in config_tilt by firmware that
    // has them.
    var pnTiltLimitBoostDeg: Float = 15.0   // config::FLIGHT_STABILIZATION_TILT_LIMIT_BOOST_DEG
    var pnTiltLimitCoastDeg: Float = 20.0   // config::FLIGHT_STABILIZATION_TILT_LIMIT_COAST_DEG
    // The additions to the guided fin command (cmd 65 tail, offset 53), each
    // off at 0.  Defaults MUST equal config.h; reported back in config_tilt by
    // firmware that has them.
    var pnGainFallSpeed: Float = 0      // config::PN_GAIN_FALL_SPEED_MPS, m/s: Accel→Fin and Boost Tilt Hold fall with speed² above it
    var pnRateDamp: Float = 0           // config::PN_RATE_DAMP_DEG_PER_RPS, fin deg per rad/s at 35 m/s
    var pnBoostTilt: Float = 0          // config::PN_BOOST_TILT_DEG_PER_RAD, fin deg per rad of lean, motor burning
    var pnFinPulseDeg: Float = 0        // config::PN_FIN_PULSE_DEG, measuring pulses in the coast
    var cameraType: UInt8 = 2          // 0=None, 1=GoPro, 2=RunCam
    /// IMU mounting orientation: 0xFF = auto (pad-gravity detect), 0..23 =
    /// manual board→rocket code. Manual fixes the roll clocking the control
    /// surfaces need — required for roll-controlled/guided flights with an
    /// off-axis board; optional for non-controlled flights.
    // #1095 item 2: pad auto-detect, in lockstep with the Android
    // RocketProfile default and config::BOARD_TO_ROCKET_ORIENT on both
    // firmwares (docs/protocol-change-checklist.md — a mismatch silently
    // re-tunes the rocket on connect).
    //
    // Pad gravity resolves the NOSE AXIS only: rotation ABOUT the nose is
    // unobservable from a vector parallel to it, so auto leaves the roll
    // clocking to whatever the snap picks. A manual code 0...23 fixes both,
    // and RocketComputerTypes.h requires one "when roll control / flight stabilization
    // must know which way the control surfaces point". servoControlEnabled
    // defaults to true, so a rocket flown on defaults IS roll-controlled.
    var imuOrientSetting: UInt8 = 0xFF   // IMU_ORIENT_AUTO (pad auto-detect)

    /// IMU logging rate: `RocketProfile.imuRateDynamic` (0, "4k Dynamic") or
    /// `RocketProfile.imuRateDynamic8k` (1, "8k Dynamic") for the dynamic
    /// modes, or a fixed ISM6HG256 ODR of 960, 1920, 3840 or 7680 Hz. Logged
    /// samples follow this rate; the control loop always consumes the freshest
    /// sample regardless.
    ///
    /// 4k Dynamic is the default: the rocket logs at 3840 Hz from the pad
    /// through boost and coast, then drops to 960 Hz once its deployment
    /// detector sees the recovery device come out (8k Dynamic: 7680 Hz, then
    /// 960). The switch happens entirely on the flight computer — the app only
    /// selects the mode.
    var imuRateHz: UInt16 = RocketProfile.imuRateDynamic

    /// Sentinels for the dynamic logging rates, matching `IMU_RATE_DYNAMIC` and
    /// `IMU_RATE_DYNAMIC_8K` in RocketComputerTypes.h. They ride in the same
    /// 2-byte cmd-67 field as a fixed rate; firmware predating a mode rejects
    /// it and keeps its current rate.
    static let imuRateDynamic: UInt16 = 0
    static let imuRateDynamic8k: UInt16 = 1

    /// #1485: what a rocket can fly when it doesn't say (no `irmax`): every
    /// board before the 8k rates topped out here.
    static let imuRateBaselineMaxHz: UInt16 = 3840

    /// One logging-rate choice. `peakHz` is the fastest the choice ever runs
    /// (a dynamic mode's boost rate) — what a rocket's `irmax` has to cover.
    struct ImuRateChoice: Hashable {
        let label: String
        let setting: UInt16
        let peakHz: UInt16
    }

    /// The logging-rate choices, in picker order.
    static let imuRateChoices: [ImuRateChoice] = [
        ImuRateChoice(label: "4k Dynamic", setting: imuRateDynamic, peakHz: 3840),
        ImuRateChoice(label: "8k Dynamic", setting: imuRateDynamic8k, peakHz: 7680),
        ImuRateChoice(label: "1k", setting: 960, peakHz: 960),
        ImuRateChoice(label: "2k", setting: 1920, peakHz: 1920),
        ImuRateChoice(label: "4k", setting: 3840, peakHz: 3840),
        ImuRateChoice(label: "8k", setting: 7680, peakHz: 7680),
    ]

    /// GNSS log (BLE cmd 79): what the rocket logs of a Septentrio
    /// mosaic-G5's data. `gnssLogDetailed` (0, the default) logs all of it,
    /// raw measurements included, and holds the IMU at 4k; `gnssLogReduced`
    /// (1) logs the position at 20 Hz and the raw measurements once a second,
    /// which leaves room for the 8k rates. The receiver's own microSD card
    /// keeps everything either way. No other receiver has data this changes.
    var gnssLogSetting: UInt8 = RocketProfile.gnssLogDetailed

    /// `GNSS_LOG_DETAILED` / `GNSS_LOG_REDUCED` in RocketComputerTypes.h.
    static let gnssLogDetailed: UInt8 = 0
    static let gnssLogReduced: UInt8 = 1

    /// What the rocket's pack is (BLE cmd 88, `BatteryType`). The out computer
    /// measures the pack, keeps this, and judges it by it.
    var batteryType: UInt8 = BatteryType.lipo.rawValue

    /// GNSS antenna offset (BLE cmd 81): from the flight computer's IMU to
    /// the GNSS antenna's phase center, in millimeters along the BOARD's own
    /// axes (+X forward, +Y left, +Z up out of the component side — the axes
    /// the six-face accelerometer calibration names). The flight computer
    /// rotates it into the rocket frame with its own mounting setting, so the
    /// app never needs the mounting. Unknown (the default) is today's
    /// behavior: the navigation filter allows for an antenna up to 30 cm
    /// away. Unknown always stores zeros, as it goes on the wire. Only the
    /// raw-GNSS navigation filter uses it (a mosaic-G5, a PX1105R / PX100 or
    /// the GNSS board).
    var antennaOffsetKnown: Bool = false
    var antennaXMm: Int16 = 0
    var antennaYMm: Int16 = 0
    var antennaZMm: Int16 = 0

    /// The four antenna fields as one value. Setting `.unknown` (or any
    /// offset with `known == false`) stores zeros.
    var antennaOffset: AntennaOffset {
        get {
            antennaOffsetKnown
                ? AntennaOffset(known: true, xMm: antennaXMm, yMm: antennaYMm, zMm: antennaZMm)
                : .unknown
        }
        set {
            antennaOffsetKnown = newValue.known
            antennaXMm = newValue.known ? newValue.xMm : 0
            antennaYMm = newValue.known ? newValue.yMm : 0
            antennaZMm = newValue.known ? newValue.zMm : 0
        }
    }

    // MARK: Servo
    // #561: default 0 (neutral) to match config.h SERVO_BIAS_N and biases 2-4.
    // Per-airframe mechanical trim is dialed in per rocket and kept with its
    // settings; the generic default must not carry one.
    var servoBias1: Int16 = 0
    var servoBias2: Int16 = 0
    var servoBias3: Int16 = 0
    var servoBias4: Int16 = 0
    var servoHz: Int16 = 333
    // #449: the servo calibration is exactly three datasheet numbers — the pulse
    // endpoints and the total fin travel swept between them. MUST match config.h
    // SERVO_MIN_US/MAX_US.
    var servoMinUs: Int16 = 1000
    var servoMaxUs: Int16 = 2000
    // Total fin deflection (deg) swept between servoMinUs and servoMaxUs: the
    // servo's rated travel across that pulse range, times the linkage ratio
    // (1:1 for a fin bolted straight to the arm). finMinDeg/finMaxDeg are
    // DERIVED from it — see below.
    var finTravelDeg: Float = 120.0

    // MARK: Fin layout
    // Servo→fin mapping + ring orientation, sent as FinConfigData (cmd 66): each
    // servo's fin RING-POSITION azimuth (deg) + a reverse bitmask. finServoAtSlot[s]
    // is the servo (1-4) at ring slot s; slot position azimuths are {0,90,180,270}
    // ("+") or {45,135,225,315} ("×"). The FC maps position→tangential force itself
    // (TR_ControlMixer::setFinLayout), so with the "+" defaults servo 1 (top) is a
    // yaw rudder and servo 2 (right) a pitch elevator.
    var finRingMode: UInt8 = 0                              // 0 = "+" on-axis, 1 = "×" 45°
    var finServoAtSlot: [Int] = [1, 2, 3, 4]               // servo (1-4) at slot 0..3
    var finReverse: [Bool] = [false, false, false, false]  // per-servo (1-4) tilt (pitch/yaw) reverse
    var finRollReverse: [Bool] = [false, false, false, false]  // per-servo (1-4) roll reverse (independent)

    // MARK: PID
    // Defaults match the FC factory config (#267): kp=0.12 reproduces the flown
    // physical roll authority on the corrected 1:1 fin-angle scale; ki is a small
    // bench-tunable seed (SIL roll plant unvalidated). MinCmd/MaxCmd are the max
    // command deflection (+/-20deg), well inside the +/-60deg mechanical limit.
    // MUST stay in sync with config.h KP/KI/MIN_CMD/MAX_CMD -- they seed a new
    // rocket's settings, until the rocket owns its own or a board is read.
    var pidKp: Float = 0.12
    var pidKi: Float = 0.01
    var pidKd: Float = 0.0
    var pidMinCmd: Float = -20.0
    var pidMaxCmd: Float = 20.0
    var integralSepThreshold: Float = 200  // PID integral-separation anti-windup threshold (deg/s); 0 disables

    // MARK: Roll profile
    var rollWaypoints: [RollWaypoint] = []

    // MARK: Pyro (arming stays a separate explicit action, never driven by
    // these settings). Four channels sharing a single ARM FET.
    var pyro1Enabled: Bool = false
    var pyro1TriggerMode: UInt8 = 0
    var pyro1TriggerValue: Float = 1.0
    var pyro2Enabled: Bool = false
    var pyro2TriggerMode: UInt8 = 0
    var pyro2TriggerValue: Float = 100.0
    var pyro3Enabled: Bool = false
    var pyro3TriggerMode: UInt8 = 0
    var pyro3TriggerValue: Float = 0.0
    var pyro4Enabled: Bool = false
    var pyro4TriggerMode: UInt8 = 0
    var pyro4TriggerValue: Float = 0.0
    // Each channel's two tilt limits, whole degrees of the nose from
    // vertical. The rocket reads them only for an ascent mode (2 = time after
    // launch, 3 = time after burnout: staging, air start), but each channel's
    // are sent whatever its mode.
    //
    // Max tilt WHEN IT FIRES (cmd 34 at offset 24, PyroAscentConfigData): read
    // when the delay runs out, and while the channel waits its turn (up to
    // about 0.5 s); over it then, the channel never fires that flight. The
    // rocket accepts 1-45. Reported back in config_pyro ("p<n>t") for an
    // ascent channel.
    var pyro1MaxTiltDeg: UInt8 = PyroTriggerRule.defaultMaxTiltDeg
    var pyro2MaxTiltDeg: UInt8 = PyroTriggerRule.defaultMaxTiltDeg
    var pyro3MaxTiltDeg: UInt8 = PyroTriggerRule.defaultMaxTiltDeg
    var pyro4MaxTiltDeg: UInt8 = PyroTriggerRule.defaultMaxTiltDeg
    // Max tilt SINCE LAUNCH (cmd 34 at offset 28, PyroAscentEverData): the
    // largest angle the nose may reach at any moment from launch to the fire,
    // LATCHED (one moment over it and the channel never fires that flight).
    // The rocket accepts the channel's own tilt when it fires up to 90.
    // Reported back in config_pyro_lim ("p<n>te") for an ascent channel. A
    // profile saved before the setting loads with the default, 60.
    var pyro1MaxTiltEverDeg: UInt8 = PyroTriggerRule.defaultMaxTiltEverDeg
    var pyro2MaxTiltEverDeg: UInt8 = PyroTriggerRule.defaultMaxTiltEverDeg
    var pyro3MaxTiltEverDeg: UInt8 = PyroTriggerRule.defaultMaxTiltEverDeg
    var pyro4MaxTiltEverDeg: UInt8 = PyroTriggerRule.defaultMaxTiltEverDeg
    // Min height above the pad (meters) and min climb rate (m/s) when the
    // delay runs out (cmd 34 at offsets 32 and 48, f32 each): under either
    // then, the channel never fires that flight. Fixed at 15 and 15 until
    // 2026-12-06, settings per channel since (owner). The rocket accepts
    // 3-10000 m and 3-1000 m/s. Reported back in config_pyro_lim ("p<n>h",
    // "p<n>c", one decimal) for an ascent channel. A profile saved before
    // the settings loads with the old fixed values.
    var pyro1AscentMinHeightM: Float = PyroTriggerRule.defaultAscentMinHeightM
    var pyro2AscentMinHeightM: Float = PyroTriggerRule.defaultAscentMinHeightM
    var pyro3AscentMinHeightM: Float = PyroTriggerRule.defaultAscentMinHeightM
    var pyro4AscentMinHeightM: Float = PyroTriggerRule.defaultAscentMinHeightM
    var pyro1AscentMinClimbMps: Float = PyroTriggerRule.defaultAscentMinClimbMps
    var pyro2AscentMinClimbMps: Float = PyroTriggerRule.defaultAscentMinClimbMps
    var pyro3AscentMinClimbMps: Float = PyroTriggerRule.defaultAscentMinClimbMps
    var pyro4AscentMinClimbMps: Float = PyroTriggerRule.defaultAscentMinClimbMps
    // Delay until (owner, 2026-12-06; cmd 34 at offsets 64 and 68): with it
    // on, the delay is the earliest the channel fires; from then it waits
    // until the tilt the rocket predicts 3 s ahead reaches the predicted tilt
    // (whole degrees, 1 to the channel's own tilt when it fires), or until
    // the max delay (seconds, on the delay's own clock: from the delay to
    // 60), whichever comes first. Off by default; the predicted tilt and max
    // delay are kept while it is off, though only an ascent channel with it
    // on sends them. Reported back in config_pyro_lim ("p<n>ut", 0 = off,
    // and "p<n>um") for an ascent channel. A profile saved before the setting
    // loads with it off.
    var pyro1UntilOn: Bool = false
    var pyro2UntilOn: Bool = false
    var pyro3UntilOn: Bool = false
    var pyro4UntilOn: Bool = false
    var pyro1UntilTiltDeg: UInt8 = PyroTriggerRule.defaultUntilTiltDeg
    var pyro2UntilTiltDeg: UInt8 = PyroTriggerRule.defaultUntilTiltDeg
    var pyro3UntilTiltDeg: UInt8 = PyroTriggerRule.defaultUntilTiltDeg
    var pyro4UntilTiltDeg: UInt8 = PyroTriggerRule.defaultUntilTiltDeg
    var pyro1UntilMaxDelayS: Float = PyroTriggerRule.defaultUntilMaxDelaySeconds
    var pyro2UntilMaxDelayS: Float = PyroTriggerRule.defaultUntilMaxDelaySeconds
    var pyro3UntilMaxDelayS: Float = PyroTriggerRule.defaultUntilMaxDelaySeconds
    var pyro4UntilMaxDelayS: Float = PyroTriggerRule.defaultUntilMaxDelaySeconds

    // MARK: Recovery (issue #156) — the rocket's own numbers (Rocket), for
    // landing-point prediction and drift-cast; DriftCastView reads these (with
    // a global @AppStorage fallback when no rocket is active).
    /// Whether the rocket has a drogue (Rocket.hasDrogue).  Off: one chute,
    /// out at apogee, and mainRateFps all the way down.
    var hasDrogue: Bool = true
    /// The rate above the main deploy altitude, as the descent model takes
    /// it: the drogue's, or with no drogue the rocket's one rate.
    var rateAboveMainFps: Double { hasDrogue ? drogueRateFps : mainRateFps }
    /// Drogue / no-chute descent rate, fps.  Used above mainDeployAltAglFt.
    var drogueRateFps: Double = 60.0
    /// Main chute descent rate, fps.  Used below mainDeployAltAglFt.
    var mainRateFps: Double = 12.0
    /// Altitude AGL at which the main pyro fires (drogue→main transition).
    var mainDeployAltAglFt: Double = 700.0
    // (ballisticDragK was dropped 2026-11-27: the coast uses coastDragK.
    // Files that still carry the key decode with it ignored.)

    /// `ownedGroups` as a set.
    var owned: Set<ConfigGroup> {
        get { Set(ownedGroups) }
        set { ownedGroups = ConfigGroup.ordered(newValue) }
    }

    // MARK: Summary helpers

    /// Human label for the active control mode, shown in the dashboard header
    /// and the settings summary.  Flight stabilization is the *top-level* mode (it
    /// rate-nulls roll and ignores the roll profile, so the Null Roll /
    /// Track Profile sub-mode is moot); otherwise it's Roll Control, whose
    /// sub-mode is angle-track vs null-rate.  Mirrors `controlModeBinding` /
    /// the Control Mode picker in SettingsView so summaries can't drift from it.
    var controlModeLabel: String {
        if flightStabilizationEnabled { return "Flight Stabilization" }
        return useAngleControl ? "Track Profile" : "Null Roll"
    }

    /// Settings with all firmware factory defaults, owning nothing.
    static func makeDefault(name: String) -> RocketProfile {
        RocketProfile(name: name)
    }

    // MARK: Stored key names
    //
    // The key each field is saved under. They are listed out because two
    // fields keep the spelling they were first saved with ("guidanceEnabled",
    // "pnGuidanceLaw"): a build from either side of the rename to flight
    // stabilization then reads the other's profiles. Under a new key an older
    // build would find nothing and fall back to the default, which is flight
    // stabilization off and the PN law.
    //
    // Every stored property needs a case here, or it is never saved
    // (RocketProfileStoreTests compares the two lists).
    enum CodingKeys: String, CodingKey, CaseIterable {
        case id, name, notes, createdAt, updatedAt, ownedGroups
        case servoControlEnabled, gainScheduleEnabled, useAngleControl, rollDelayMs
        case rollMinSpeedMps, rateCapDps, kpAngle
        case flightStabilizationEnabled = "guidanceEnabled"
        case pnNavGain, pnMaxAccel, pnAccelToFin, pnMaxFinDeg, pnMinSpeed, pnCoastDelayMs
        case pnTargetAltM, pnTargetMode, pnTargetE, pnTargetN, pnKpPos, pnKdVel
        case pnFlightStabilizationLaw = "pnGuidanceLaw"
        case pnTiltLimitBoostDeg, pnTiltLimitCoastDeg
        case pnGainFallSpeed, pnRateDamp, pnBoostTilt, pnFinPulseDeg
        case cameraType, imuOrientSetting, imuRateHz
        case gnssLogSetting, batteryType, antennaOffsetKnown, antennaXMm, antennaYMm, antennaZMm, servoBias1
        case servoBias2, servoBias3, servoBias4, servoHz, servoMinUs, servoMaxUs, finTravelDeg
        case finRingMode, finServoAtSlot, finReverse, finRollReverse, pidKp, pidKi, pidKd
        case pidMinCmd, pidMaxCmd, integralSepThreshold, rollWaypoints, pyro1Enabled, pyro1TriggerMode
        case pyro1TriggerValue, pyro2Enabled, pyro2TriggerMode, pyro2TriggerValue, pyro3Enabled
        case pyro3TriggerMode, pyro3TriggerValue, pyro4Enabled, pyro4TriggerMode, pyro4TriggerValue
        case pyro1MaxTiltDeg, pyro2MaxTiltDeg, pyro3MaxTiltDeg, pyro4MaxTiltDeg, pyro1MaxTiltEverDeg
        case pyro2MaxTiltEverDeg, pyro3MaxTiltEverDeg, pyro4MaxTiltEverDeg, pyro1AscentMinHeightM
        case pyro2AscentMinHeightM, pyro3AscentMinHeightM, pyro4AscentMinHeightM, pyro1AscentMinClimbMps
        case pyro2AscentMinClimbMps, pyro3AscentMinClimbMps, pyro4AscentMinClimbMps, pyro1UntilOn
        case pyro2UntilOn, pyro3UntilOn, pyro4UntilOn, pyro1UntilTiltDeg, pyro2UntilTiltDeg
        case pyro3UntilTiltDeg, pyro4UntilTiltDeg, pyro1UntilMaxDelayS, pyro2UntilMaxDelayS
        case pyro3UntilMaxDelayS, pyro4UntilMaxDelayS, drogueRateFps, mainRateFps, mainDeployAltAglFt
        case hasDrogue
    }
}

// MARK: - Fin calibration (#449)
//
// The servo response is linear in pulse width, so the fin angle at any pulse is
// fully determined by the two endpoints and the travel between them. Storing the
// endpoint ANGLES separately (as this type used to) allowed a pair that describes
// no physical servo — e.g. 1250/1750 µs declared as ±60°, which the FC then used
// as calibration and drove to half the commanded deflection. Deriving them makes
// that state unrepresentable.
extension RocketProfile {
    /// Rated travel of a standard hobby servo: 120° across a 1000 µs span
    /// (1000→2000 µs), 1:1 fin linkage. Only used to seed `finTravelDeg` for a
    /// profile that predates the field (#267 line).
    static let standardFinDegPerUs: Float = 120.0 / 1000.0

    /// Default travel for the given endpoints, assuming a standard servo.
    /// 1000/2000 → 120°, 1250/1750 → 60°.
    static func standardFinTravelDeg(minUs: Int16, maxUs: Int16) -> Float {
        Float(maxUs - minUs) * standardFinDegPerUs
    }

    /// Pulse (µs) at zero fin deflection — the midpoint of the endpoints.
    /// Per-servo mechanical trim rides on top of this via `servoBiasN`.
    var servoCenterUs: Float { Float(servoMinUs) + Float(servoMaxUs - servoMinUs) / 2.0 }

    /// Slope of the calibration line, °/µs. Zero-span profiles yield 0.
    var finDegPerUs: Float {
        let span = Float(servoMaxUs - servoMinUs)
        return span == 0 ? 0 : finTravelDeg / span
    }

    /// Physical fin angle (deg) reached at `servoMinUs` — always −travel/2.
    var finMinDeg: Float { -finTravelDeg / 2.0 }
    /// Physical fin angle (deg) reached at `servoMaxUs` — always +travel/2.
    var finMaxDeg: Float { finTravelDeg / 2.0 }

    /// Physical fin angle (deg) this profile's servo reaches at `us`.
    func finDeg(forPulse us: Int16) -> Float {
        (Float(us) - servoCenterUs) * finDegPerUs
    }
}

// MARK: - Backward-compatible decoding
//
// The synthesized Decodable conformance treats missing JSON keys as a hard
// decode failure even when the property has a default — so adding any new
// field without a custom decoder would silently drop existing saved
// profiles in RocketProfileStore.load() (it does `try? decoder.decode(...)`
// and skips on nil).  This extension uses decodeIfPresent ?? default for
// every field so old profiles upgrade gracefully and future additions only
// need a single line here.
extension RocketProfile {
    init(from decoder: Decoder) throws {
        let c = try decoder.container(keyedBy: CodingKeys.self)
        let defaults = RocketProfile(name: "")

        id = try c.decodeIfPresent(UUID.self, forKey: .id) ?? UUID()
        name = try c.decode(String.self, forKey: .name)
        notes = try c.decodeIfPresent(String.self, forKey: .notes) ?? defaults.notes
        createdAt = try c.decodeIfPresent(Date.self, forKey: .createdAt) ?? defaults.createdAt
        updatedAt = try c.decodeIfPresent(Date.self, forKey: .updatedAt) ?? defaults.updatedAt
        ownedGroups = ConfigGroup.parse(try c.decodeIfPresent([String].self, forKey: .ownedGroups) ?? [])

        servoControlEnabled = try c.decodeIfPresent(Bool.self, forKey: .servoControlEnabled) ?? defaults.servoControlEnabled
        gainScheduleEnabled = try c.decodeIfPresent(Bool.self, forKey: .gainScheduleEnabled) ?? defaults.gainScheduleEnabled
        useAngleControl = try c.decodeIfPresent(Bool.self, forKey: .useAngleControl) ?? defaults.useAngleControl
        rollDelayMs = try c.decodeIfPresent(UInt16.self, forKey: .rollDelayMs) ?? defaults.rollDelayMs
        rollMinSpeedMps = try c.decodeIfPresent(Float.self, forKey: .rollMinSpeedMps) ?? defaults.rollMinSpeedMps
        rateCapDps = try c.decodeIfPresent(Float.self, forKey: .rateCapDps) ?? defaults.rateCapDps
        kpAngle = try c.decodeIfPresent(Float.self, forKey: .kpAngle) ?? defaults.kpAngle
        flightStabilizationEnabled = try c.decodeIfPresent(Bool.self, forKey: .flightStabilizationEnabled) ?? defaults.flightStabilizationEnabled
        pnNavGain = try c.decodeIfPresent(Float.self, forKey: .pnNavGain) ?? defaults.pnNavGain
        pnMaxAccel = try c.decodeIfPresent(Float.self, forKey: .pnMaxAccel) ?? defaults.pnMaxAccel
        pnAccelToFin = try c.decodeIfPresent(Float.self, forKey: .pnAccelToFin) ?? defaults.pnAccelToFin
        pnMaxFinDeg = try c.decodeIfPresent(Float.self, forKey: .pnMaxFinDeg) ?? defaults.pnMaxFinDeg
        pnMinSpeed = try c.decodeIfPresent(Float.self, forKey: .pnMinSpeed) ?? defaults.pnMinSpeed
        pnCoastDelayMs = try c.decodeIfPresent(UInt16.self, forKey: .pnCoastDelayMs) ?? defaults.pnCoastDelayMs
        pnTargetAltM = try c.decodeIfPresent(Float.self, forKey: .pnTargetAltM) ?? defaults.pnTargetAltM
        pnTargetMode = try c.decodeIfPresent(UInt8.self, forKey: .pnTargetMode) ?? defaults.pnTargetMode
        pnTargetE = try c.decodeIfPresent(Float.self, forKey: .pnTargetE) ?? defaults.pnTargetE
        pnTargetN = try c.decodeIfPresent(Float.self, forKey: .pnTargetN) ?? defaults.pnTargetN
        pnKpPos = try c.decodeIfPresent(Float.self, forKey: .pnKpPos) ?? defaults.pnKpPos
        pnKdVel = try c.decodeIfPresent(Float.self, forKey: .pnKdVel) ?? defaults.pnKdVel
        pnFlightStabilizationLaw = try c.decodeIfPresent(UInt8.self, forKey: .pnFlightStabilizationLaw) ?? defaults.pnFlightStabilizationLaw
        pnTiltLimitBoostDeg = try c.decodeIfPresent(Float.self, forKey: .pnTiltLimitBoostDeg) ?? defaults.pnTiltLimitBoostDeg
        pnTiltLimitCoastDeg = try c.decodeIfPresent(Float.self, forKey: .pnTiltLimitCoastDeg) ?? defaults.pnTiltLimitCoastDeg
        pnGainFallSpeed = try c.decodeIfPresent(Float.self, forKey: .pnGainFallSpeed) ?? defaults.pnGainFallSpeed
        pnRateDamp = try c.decodeIfPresent(Float.self, forKey: .pnRateDamp) ?? defaults.pnRateDamp
        pnBoostTilt = try c.decodeIfPresent(Float.self, forKey: .pnBoostTilt) ?? defaults.pnBoostTilt
        pnFinPulseDeg = try c.decodeIfPresent(Float.self, forKey: .pnFinPulseDeg) ?? defaults.pnFinPulseDeg
        cameraType = try c.decodeIfPresent(UInt8.self, forKey: .cameraType) ?? defaults.cameraType
        imuOrientSetting = try c.decodeIfPresent(UInt8.self, forKey: .imuOrientSetting) ?? defaults.imuOrientSetting
        imuRateHz = try c.decodeIfPresent(UInt16.self, forKey: .imuRateHz) ?? defaults.imuRateHz
        // A value that is neither setting reads as the default, as the
        // firmware reads its NVS.
        let gnssLog = try c.decodeIfPresent(UInt8.self, forKey: .gnssLogSetting) ?? defaults.gnssLogSetting
        gnssLogSetting = gnssLog <= RocketProfile.gnssLogReduced ? gnssLog : defaults.gnssLogSetting
        let battery = try c.decodeIfPresent(UInt8.self, forKey: .batteryType) ?? defaults.batteryType
        batteryType = BatteryType(rawValue: battery) != nil ? battery : defaults.batteryType
        // The antenna offset reads as one value: a profile from before the
        // setting, or one holding anything the firmware would refuse (a
        // component outside ±2000 mm, a wrong type), reads as Unknown rather
        // than failing the whole profile. Decoded as Int, not Int16, so an
        // out-of-range number is a value to reject rather than a throw.
        let antKnown = try? c.decodeIfPresent(Bool.self, forKey: .antennaOffsetKnown)
        let antX = try? c.decodeIfPresent(Int.self, forKey: .antennaXMm)
        let antY = try? c.decodeIfPresent(Int.self, forKey: .antennaYMm)
        let antZ = try? c.decodeIfPresent(Int.self, forKey: .antennaZMm)
        var ant: AntennaOffset? = nil
        if antKnown == true, let x = antX, let y = antY, let z = antZ {
            ant = AntennaOffset(known: 1, xMm: x, yMm: y, zMm: z)
        }
        antennaOffsetKnown = ant?.known ?? false
        antennaXMm = ant?.xMm ?? 0
        antennaYMm = ant?.yMm ?? 0
        antennaZMm = ant?.zMm ?? 0

        servoBias1 = try c.decodeIfPresent(Int16.self, forKey: .servoBias1) ?? defaults.servoBias1
        servoBias2 = try c.decodeIfPresent(Int16.self, forKey: .servoBias2) ?? defaults.servoBias2
        servoBias3 = try c.decodeIfPresent(Int16.self, forKey: .servoBias3) ?? defaults.servoBias3
        servoBias4 = try c.decodeIfPresent(Int16.self, forKey: .servoBias4) ?? defaults.servoBias4
        servoHz = try c.decodeIfPresent(Int16.self, forKey: .servoHz) ?? defaults.servoHz
        servoMinUs = try c.decodeIfPresent(Int16.self, forKey: .servoMinUs) ?? defaults.servoMinUs
        servoMaxUs = try c.decodeIfPresent(Int16.self, forKey: .servoMaxUs) ?? defaults.servoMaxUs
        // #449: the legacy `finMinDeg`/`finMaxDeg` keys are deliberately NOT read.
        // They were free-form user input and are exactly the values that could
        // contradict the pulse limits — every profile written before this build
        // carries 1250/1750 µs paired with ±60°, which is no physical servo (that
        // pulse span sweeps 60° total on a standard arm). Reading them back would
        // preserve the 2×-off calibration the FC was flying. Seed the travel from
        // the endpoints on the standard-servo line instead; a non-standard servo
        // is one field edit away, and thereafter the stored value is honoured.
        finTravelDeg = try c.decodeIfPresent(Float.self, forKey: .finTravelDeg)
            ?? RocketProfile.standardFinTravelDeg(minUs: servoMinUs, maxUs: servoMaxUs)
        finRingMode = try c.decodeIfPresent(UInt8.self, forKey: .finRingMode) ?? defaults.finRingMode
        let finSlots = try c.decodeIfPresent([Int].self, forKey: .finServoAtSlot) ?? defaults.finServoAtSlot
        finServoAtSlot = finSlots.count == 4 ? finSlots : defaults.finServoAtSlot
        let finRev = try c.decodeIfPresent([Bool].self, forKey: .finReverse) ?? defaults.finReverse
        finReverse = finRev.count == 4 ? finRev : defaults.finReverse
        let finRollRev = try c.decodeIfPresent([Bool].self, forKey: .finRollReverse) ?? defaults.finRollReverse
        finRollReverse = finRollRev.count == 4 ? finRollRev : defaults.finRollReverse

        pidKp = try c.decodeIfPresent(Float.self, forKey: .pidKp) ?? defaults.pidKp
        pidKi = try c.decodeIfPresent(Float.self, forKey: .pidKi) ?? defaults.pidKi
        pidKd = try c.decodeIfPresent(Float.self, forKey: .pidKd) ?? defaults.pidKd
        pidMinCmd = try c.decodeIfPresent(Float.self, forKey: .pidMinCmd) ?? defaults.pidMinCmd
        pidMaxCmd = try c.decodeIfPresent(Float.self, forKey: .pidMaxCmd) ?? defaults.pidMaxCmd
        integralSepThreshold = try c.decodeIfPresent(Float.self, forKey: .integralSepThreshold) ?? defaults.integralSepThreshold

        rollWaypoints = try c.decodeIfPresent([RollWaypoint].self, forKey: .rollWaypoints) ?? defaults.rollWaypoints

        pyro1Enabled = try c.decodeIfPresent(Bool.self, forKey: .pyro1Enabled) ?? defaults.pyro1Enabled
        pyro1TriggerMode = try c.decodeIfPresent(UInt8.self, forKey: .pyro1TriggerMode) ?? defaults.pyro1TriggerMode
        pyro1TriggerValue = try c.decodeIfPresent(Float.self, forKey: .pyro1TriggerValue) ?? defaults.pyro1TriggerValue
        pyro2Enabled = try c.decodeIfPresent(Bool.self, forKey: .pyro2Enabled) ?? defaults.pyro2Enabled
        pyro2TriggerMode = try c.decodeIfPresent(UInt8.self, forKey: .pyro2TriggerMode) ?? defaults.pyro2TriggerMode
        pyro2TriggerValue = try c.decodeIfPresent(Float.self, forKey: .pyro2TriggerValue) ?? defaults.pyro2TriggerValue
        pyro3Enabled = try c.decodeIfPresent(Bool.self, forKey: .pyro3Enabled) ?? defaults.pyro3Enabled
        pyro3TriggerMode = try c.decodeIfPresent(UInt8.self, forKey: .pyro3TriggerMode) ?? defaults.pyro3TriggerMode
        pyro3TriggerValue = try c.decodeIfPresent(Float.self, forKey: .pyro3TriggerValue) ?? defaults.pyro3TriggerValue
        pyro4Enabled = try c.decodeIfPresent(Bool.self, forKey: .pyro4Enabled) ?? defaults.pyro4Enabled
        pyro4TriggerMode = try c.decodeIfPresent(UInt8.self, forKey: .pyro4TriggerMode) ?? defaults.pyro4TriggerMode
        pyro4TriggerValue = try c.decodeIfPresent(Float.self, forKey: .pyro4TriggerValue) ?? defaults.pyro4TriggerValue
        pyro1MaxTiltDeg = try c.decodeIfPresent(UInt8.self, forKey: .pyro1MaxTiltDeg) ?? defaults.pyro1MaxTiltDeg
        pyro2MaxTiltDeg = try c.decodeIfPresent(UInt8.self, forKey: .pyro2MaxTiltDeg) ?? defaults.pyro2MaxTiltDeg
        pyro3MaxTiltDeg = try c.decodeIfPresent(UInt8.self, forKey: .pyro3MaxTiltDeg) ?? defaults.pyro3MaxTiltDeg
        pyro4MaxTiltDeg = try c.decodeIfPresent(UInt8.self, forKey: .pyro4MaxTiltDeg) ?? defaults.pyro4MaxTiltDeg
        pyro1MaxTiltEverDeg = try c.decodeIfPresent(UInt8.self, forKey: .pyro1MaxTiltEverDeg) ?? defaults.pyro1MaxTiltEverDeg
        pyro2MaxTiltEverDeg = try c.decodeIfPresent(UInt8.self, forKey: .pyro2MaxTiltEverDeg) ?? defaults.pyro2MaxTiltEverDeg
        pyro3MaxTiltEverDeg = try c.decodeIfPresent(UInt8.self, forKey: .pyro3MaxTiltEverDeg) ?? defaults.pyro3MaxTiltEverDeg
        pyro4MaxTiltEverDeg = try c.decodeIfPresent(UInt8.self, forKey: .pyro4MaxTiltEverDeg) ?? defaults.pyro4MaxTiltEverDeg
        pyro1AscentMinHeightM = try c.decodeIfPresent(Float.self, forKey: .pyro1AscentMinHeightM) ?? defaults.pyro1AscentMinHeightM
        pyro2AscentMinHeightM = try c.decodeIfPresent(Float.self, forKey: .pyro2AscentMinHeightM) ?? defaults.pyro2AscentMinHeightM
        pyro3AscentMinHeightM = try c.decodeIfPresent(Float.self, forKey: .pyro3AscentMinHeightM) ?? defaults.pyro3AscentMinHeightM
        pyro4AscentMinHeightM = try c.decodeIfPresent(Float.self, forKey: .pyro4AscentMinHeightM) ?? defaults.pyro4AscentMinHeightM
        pyro1AscentMinClimbMps = try c.decodeIfPresent(Float.self, forKey: .pyro1AscentMinClimbMps) ?? defaults.pyro1AscentMinClimbMps
        pyro2AscentMinClimbMps = try c.decodeIfPresent(Float.self, forKey: .pyro2AscentMinClimbMps) ?? defaults.pyro2AscentMinClimbMps
        pyro3AscentMinClimbMps = try c.decodeIfPresent(Float.self, forKey: .pyro3AscentMinClimbMps) ?? defaults.pyro3AscentMinClimbMps
        pyro4AscentMinClimbMps = try c.decodeIfPresent(Float.self, forKey: .pyro4AscentMinClimbMps) ?? defaults.pyro4AscentMinClimbMps
        pyro1UntilOn = try c.decodeIfPresent(Bool.self, forKey: .pyro1UntilOn) ?? defaults.pyro1UntilOn
        pyro2UntilOn = try c.decodeIfPresent(Bool.self, forKey: .pyro2UntilOn) ?? defaults.pyro2UntilOn
        pyro3UntilOn = try c.decodeIfPresent(Bool.self, forKey: .pyro3UntilOn) ?? defaults.pyro3UntilOn
        pyro4UntilOn = try c.decodeIfPresent(Bool.self, forKey: .pyro4UntilOn) ?? defaults.pyro4UntilOn
        pyro1UntilTiltDeg = try c.decodeIfPresent(UInt8.self, forKey: .pyro1UntilTiltDeg) ?? defaults.pyro1UntilTiltDeg
        pyro2UntilTiltDeg = try c.decodeIfPresent(UInt8.self, forKey: .pyro2UntilTiltDeg) ?? defaults.pyro2UntilTiltDeg
        pyro3UntilTiltDeg = try c.decodeIfPresent(UInt8.self, forKey: .pyro3UntilTiltDeg) ?? defaults.pyro3UntilTiltDeg
        pyro4UntilTiltDeg = try c.decodeIfPresent(UInt8.self, forKey: .pyro4UntilTiltDeg) ?? defaults.pyro4UntilTiltDeg
        pyro1UntilMaxDelayS = try c.decodeIfPresent(Float.self, forKey: .pyro1UntilMaxDelayS) ?? defaults.pyro1UntilMaxDelayS
        pyro2UntilMaxDelayS = try c.decodeIfPresent(Float.self, forKey: .pyro2UntilMaxDelayS) ?? defaults.pyro2UntilMaxDelayS
        pyro3UntilMaxDelayS = try c.decodeIfPresent(Float.self, forKey: .pyro3UntilMaxDelayS) ?? defaults.pyro3UntilMaxDelayS
        pyro4UntilMaxDelayS = try c.decodeIfPresent(Float.self, forKey: .pyro4UntilMaxDelayS) ?? defaults.pyro4UntilMaxDelayS

        hasDrogue = try c.decodeIfPresent(Bool.self, forKey: .hasDrogue) ?? defaults.hasDrogue
        drogueRateFps = try c.decodeIfPresent(Double.self, forKey: .drogueRateFps) ?? defaults.drogueRateFps
        mainRateFps = try c.decodeIfPresent(Double.self, forKey: .mainRateFps) ?? defaults.mainRateFps
        mainDeployAltAglFt = try c.decodeIfPresent(Double.self, forKey: .mainDeployAltAglFt) ?? defaults.mainDeployAltAglFt
    }
}

// MARK: - GNSS antenna offset (cmd 81)

/// Where the GNSS antenna's phase center sits relative to the flight
/// computer's IMU, in millimeters along the board's own axes — or unknown.
/// One value for the profile, the `"antk"/"antx"/"anty"/"antz"` readback and
/// the cmd-81 frame `[known u8][x_mm i16][y_mm i16][z_mm i16]`. Unknown always
/// carries zeros, as it goes on the wire.
nonisolated struct AntennaOffset: Equatable {
    var known: Bool
    var xMm: Int16
    var yMm: Int16
    var zMm: Int16

    static let unknown = AntennaOffset(known: false, xMm: 0, yMm: 0, zMm: 0)

    /// The firmware refuses a component outside ±2000 mm, so the app never
    /// holds or sends one.
    static let limitMm = 2000
    static let rangeMm: ClosedRange<Int> = -limitMm...limitMm

    init(known: Bool, xMm: Int16, yMm: Int16, zMm: Int16) {
        self.known = known
        self.xMm = known ? xMm : 0
        self.yMm = known ? yMm : 0
        self.zMm = known ? zMm : 0
    }

    /// From the wire's integers: nil unless `known` is 0 or 1 and every
    /// component is within ±2000 mm. Unknown keeps zeros whatever came with it.
    init?(known: Int, xMm: Int, yMm: Int, zMm: Int) {
        guard known == 0 || known == 1,
              Self.rangeMm.contains(xMm), Self.rangeMm.contains(yMm), Self.rangeMm.contains(zMm)
        else { return nil }
        self.init(known: known == 1, xMm: Int16(xMm), yMm: Int16(yMm), zMm: Int16(zMm))
    }

    /// True when the firmware would take it.
    var isSendable: Bool {
        Self.rangeMm.contains(Int(xMm)) && Self.rangeMm.contains(Int(yMm))
            && Self.rangeMm.contains(Int(zMm))
    }

    /// The cmd-81 payload, 7 bytes little-endian.
    var payload: Data {
        var data = Data([known ? 1 : 0])
        for v in [xMm, yMm, zMm] {
            let bits = UInt16(bitPattern: v)
            data.append(UInt8(bits & 0xFF))
            data.append(UInt8(bits >> 8))
        }
        return data
    }

    /// One typed component: a whole number of millimeters within ±2000, or
    /// nil (empty, not a whole number, or out of range).
    static func parseMm(_ text: String) -> Int16? {
        guard let v = Int(text.trimmingCharacters(in: .whitespaces)), rangeMm.contains(v)
        else { return nil }
        return Int16(v)
    }

    /// How the settings screen says it, e.g. "X 312, Y -25, Z 4 mm".
    var label: String {
        known ? "X \(xMm), Y \(yMm), Z \(zMm) mm" : "Unknown"
    }
}

// MARK: - The airframe's gains

extension RocketProfile {
    /// What working out an airframe's gains needs of these settings.
    var airframeFlight: AirframeGains.Flight {
        AirframeGains.Flight(posGain: Double(pnKpPos), velGain: Double(pnKdVel),
                             startDelay: Double(rollDelayMs) / 1000, startSpeed: Double(rollMinSpeedMps),
                             minSpeed: Double(pnMinSpeed))
    }

    /// Put an airframe's gains in, and Max Fin when it has one. Nothing else
    /// changes: flight stabilization stays on or off, as it is.
    mutating func take(_ result: AirframeGains.Result) {
        pnAccelToFin = Float(result.gains.accelToFin)
        pnGainFallSpeed = Float(result.gains.gainFallSpeed)
        pnRateDamp = Float(result.gains.rateDamp)
        pnBoostTilt = Float(result.gains.boostTilt)
        if let maxFin = result.maxFin { pnMaxFinDeg = Float(maxFin) }
    }

    /// Whether they are what `take` would put in.
    func holds(_ result: AirframeGains.Result) -> Bool {
        var with = self
        with.take(result)
        return ConfigGroup.flightStabilization.same(self, with)
    }
}
