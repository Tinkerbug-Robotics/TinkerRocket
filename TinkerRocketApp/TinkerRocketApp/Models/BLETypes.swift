//
//  BLETypes.swift
//  TinkerRocketApp
//
//  Shared types used by BLEFleet, BLEDevice, and views.
//  Extracted from BLEManager.swift.
//

import Foundation
import CoreBluetooth

/// A pyro test the OC refused to queue (0xCE on the file_ops characteristic),
/// and why. With the FC power rail off, for one, a held cmd would deliver its
/// fire/ARM pulse at the next power-on.
struct PyroTestRefusal: Equatable {
    let cmd: UInt8       // refused BLE cmd: 35 continuity / 36 fire
    let channel: UInt8   // 1..4
    // 1 FC power rail off, 2 INFLIGHT, 3 pack overvoltage (fire only),
    // 4 it waited too long on the board (a base station sends this one too)
    let reason: UInt8
    /// Arrival stamp so consecutive refusals of the same channel still
    /// register as a change for SwiftUI onChange observers.
    let at: Date

    /// What the test-fire screen says when the rocket refuses a fire. The
    /// codes are append-only (TR_BLE_To_APP.h, sendPyroTestRefusal); one this
    /// build does not know is given as its number rather than guessed at.
    /// Android twin: `pyroFireRefusalText(Int)`; both apps say the same.
    static func fireRefusalText(reason: UInt8) -> String {
        switch reason {
        case 1:  return "Rocket refused the fire — power is off"
        case 2:  return "Rocket refused the fire — it is in flight"
        case 3:  return "Rocket refused the fire — battery voltage too high"
        // Not "Rocket": the base station refuses a relayed one the same way.
        case 4:  return "Fire refused — the command waited too long"
        default: return "Rocket refused the fire — reason \(reason)"
        }
    }
}

/// A test the rocket was asked for and did not start (0xD6 on the file_ops
/// characteristic): the command waited too long, e.g. while the out computer
/// was sending a file. Run then, it would move the fins, or begin a simulated
/// flight, minutes after the tap. Android twin: `StartRefusal`; the same texts.
struct StartRefusal: Equatable {
    /// By the BLE cmd that starts it. A simulation's config (5) counts as its start.
    enum Test: UInt8 {
        case simulation = 6
        case groundTest = 15
        case servoTest = 24
    }

    let test: Test
    /// The list of `PyroTestRefusal.reason`. The rocket sends only 4 so far; one
    /// this build has no text for is given as its number.
    let reason: UInt8

    var text: String {
        let name: String
        switch test {
        case .simulation: name = "Simulation"
        case .groundTest: name = "Ground test"
        case .servoTest:  name = "Servo test"
        }
        return "\(name) not started — "
            + (reason == 4 ? "the command waited too long" : "reason \(reason)")
    }
}

/// Why no pyro command may go out on a DIRECT rocket link now, although the link
/// is up. While the out computer streams a file it handles no command and sends
/// no telemetry, for up to minutes, and nothing stops the stream: a test fire
/// sent meanwhile waited in its queue and went off at the end of the file.
/// Newer firmware refuses it then (reason 4 above); it must not be sent at all.
///
/// Android twin: `PyroPathBlock`; the same rules and the same texts.
enum PyroPathBlock: Equatable {
    /// This app is downloading a file from the board, or gave a download up
    /// that the board has not ended (`BLEDevice.isBusyWithFile`).
    case sendingFile
    /// No frame for `BLEDevice.telemetryStaleThresholdMs`: the out computer is
    /// busy.
    case noTelemetry

    /// The reason, as shown at a disabled pyro button.
    var text: String {
        switch self {
        case .sendingFile: return "The board is sending a file"
        case .noTelemetry: return "No telemetry from the board"
        }
    }
}

struct FileInfo: Identifiable, Codable, Equatable {
    let name: String
    let size: UInt32
    /// The flight ID the rocket sent by radio during this flight (#2210), or
    /// nil: an older rocket, a flight written from recovered data, or a base
    /// station's log.  A hint and not proof of which flight a base station
    /// heard: `FlightPairing` checks it against the logs themselves.
    var flightID: UInt16? = nil
    var id: String { name }

    enum CodingKeys: String, CodingKey {
        case name, size
        case flightID = "fid"
    }

    private static let utcDateFormatter: DateFormatter = {
        let f = DateFormatter()
        // #1091 item 2: a fixed-format parse must not follow the user's
        // locale or calendar. Without en_US_POSIX the 12/24-hour override
        // makes "HH" return nil and both lists fall back to raw filenames;
        // without .gregorian a Buddhist or Japanese region calendar parses
        // a Date off by the era. Android pins both (Locale.ROOT, STRICT).
        f.locale = Locale(identifier: "en_US_POSIX")
        f.calendar = Calendar(identifier: .gregorian)
        f.dateFormat = "yyyyMMddHHmmss"
        f.timeZone = TimeZone(identifier: "UTC")
        return f
    }()

    private static let localDisplayFormatter: DateFormatter = {
        let f = DateFormatter()
        f.dateStyle = .short
        f.timeStyle = .short
        f.timeZone = .current
        // #1091 item 2: display stays localized, but on the Gregorian
        // calendar the parsed Date is on — the locale's own calendar is
        // for rendering, not for round-tripping a filename timestamp.
        f.calendar = Calendar(identifier: .gregorian)
        return f
    }()

    var flightDate: Date? {
        let prefixLen: Int
        if name.hasPrefix("flight_") && name.count >= 26 {
            prefixLen = 7
        } else if name.hasPrefix("lora_") && name.count >= 23 {
            prefixLen = 5
        } else {
            return nil
        }

        let dateStart = name.index(name.startIndex, offsetBy: prefixLen)
        let dateEnd = name.index(dateStart, offsetBy: 8)
        let timeStart = name.index(dateEnd, offsetBy: 1)
        let timeEnd = name.index(timeStart, offsetBy: 6)

        let dateStr = String(name[dateStart..<dateEnd])
        let timeStr = String(name[timeStart..<timeEnd])

        guard dateStr.count == 8, timeStr.count == 6,
              dateStr.allSatisfy(\.isNumber), timeStr.allSatisfy(\.isNumber) else { return nil }

        return Self.utcDateFormatter.date(from: dateStr + timeStr)
    }

    var displayTitle: String {
        guard let date = flightDate else { return name }
        return Self.localDisplayFormatter.string(from: date)
    }

    var timestampDisplay: String { displayTitle }
}

extension FileInfo {
    /// A name or size the app cannot read fails the page, as it always has.
    /// A flight ID it cannot read (not a whole number from 1 to 65535) loses
    /// only itself: the list is worth more than the ID.
    init(from decoder: Decoder) throws {
        let c = try decoder.container(keyedBy: CodingKeys.self)
        name = try c.decode(String.self, forKey: .name)
        size = try c.decode(UInt32.self, forKey: .size)
        let id = try? c.decodeIfPresent(UInt16.self, forKey: .flightID)
        flightID = id == 0 ? nil : id
    }
}

enum DownloadState {
    case notDownloaded
    case downloading
    case generatingCSV
    case completed
    case failed
}

struct DiscoveredDevice: Identifiable {
    let id: UUID
    let peripheral: CBPeripheral
    /// Mutable: the first advertising report for a peripheral often carries no
    /// local name, so the name is upgraded when a later report brings the real
    /// one (see BLEFleet.centralManager(_:didDiscover:...)).
    var name: String
    var rssi: Int

    /// Type recovered from the known-device registry at discovery time
    /// (matched by advertised name).  nil when the device isn't in the
    /// registry — e.g. a fresh app install, or a board renamed on another
    /// phone.
    var knownType: BLEDeviceType? = nil

    /// What its broadcast says of its owner; nil with older firmware.
    var owner: OwnerBroadcast? = nil
}

/// Servo trim 2-4, fin travel and fin layout, from the rocket's own
/// `config_servo` readback (#915).  Grouped so "did this rocket report them?"
/// is one nil check instead of nine, and so the settings UI can say which
/// groups it cannot verify rather than implying the whole screen is confirmed.
/// Absent on firmware that predates the config report, and on the mini, which
/// has none of this hardware.
nonisolated struct RocketServoExtras: Equatable {
    var bias2: Int16
    var bias3: Int16
    var bias4: Int16
    var finMinDeg: Float
    var finMaxDeg: Float
    var finAzimuths: [Float]      // 4, per-servo ring-position azimuth
    var finReverseMask: UInt8     // bit i ⇒ servo i pitch/yaw reversed
    var finRollReverseMask: UInt8 // bit i ⇒ servo i roll reversed (independent)
}

/// One roll-profile waypoint as the rocket reports it (#915).  A named type,
/// not a tuple: a tuple array blocks Swift's synthesised `Equatable`, and the
/// hand-written conformance that replaced it was a single `&&` chain long
/// enough to blow the type-checker's budget in CI.  Mirrors Android's
/// `ReportedRollWaypoint`.
nonisolated struct ReportedRollWaypoint: Equatable {
    var timeSeconds: Float
    var angleDeg: Float
}

/// The PN / station-keep parameters behind the flight stabilization on/off flag, from the
/// rocket's `config_guid` readback (#915).
nonisolated struct RocketFlightStabilizationExtras: Equatable {
    var navGain: Float
    var maxAccel: Float
    var accelToFin: Float
    var maxFinDeg: Float
    var minSpeed: Float
    var coastDelayMs: UInt16
    var targetMode: UInt8
    var targetE: Float
    var targetN: Float
    var targetAltM: Float
    var kpPos: Float
    var kdVel: Float
    var flightStabilizationLaw: UInt8
    /// The flight computer's own flight stabilization on/off (`"gen"`), sent only while
    /// its rail is up.  nil = not vouched for by the flight computer: rail
    /// off, or an out computer that predates the key.  Unlike `RocketConfig.
    /// flightStabilizationEnabled` (the `config` frame's `"ge"`, the out computer's own
    /// copy) this is what the rocket will fly — GTV Blue, 2026-11-01, flew
    /// with flight stabilization off while the app showed it on.
    var enabled: Bool? = nil
}

/// The flight stabilization tilt limits (cmd 65's tail) from the rocket's `config_tilt`
/// readback: the off-vertical angle above which the flight computer latches
/// flight stabilization off, before (`boostDeg`) and after (`coastDeg`) burnout.  A frame
/// of its own because config_guid is already near the BLE notify limit.
nonisolated struct RocketFlightStabilizationTilt: Equatable {
    var boostDeg: Float
    var coastDeg: Float
    /// nil = not reported: firmware from before the additions to the guided
    /// fin command, which flies without them.
    var rateTilt: RocketFlightStabilizationRateTilt? = nil
}

/// The additions to the guided fin command the rocket reports, each off at 0
/// (in the same `config_tilt` frame).
nonisolated struct RocketFlightStabilizationRateTilt: Equatable {
    var gainFallSpeed: Float   // m/s
    var rateDamp: Float        // fin deg per rad/s, at 35 m/s
    var boostTilt: Float       // fin deg per rad of lean
    var finPulseDeg: Float
}

/// Source of a `config_pyro` readback (#1231).  Raw values are the wire
/// spelling of the frame's `"src"` key.
///
/// The OC's `config_pyro` frame used to be the OC echoing its own cache —
/// never the flight computer's live `pyro_config`, the struct that actually
/// fires — so a divergence between the two was invisible on every screen.
/// Now the OC serves the FC's copy whenever the FC is up and reporting, and
/// its own cache only with the rail off or under older FC firmware.
enum PyroConfigSource: String, Equatable {
    case unknown                        // pre-#1231 out computer: no `src` key
    case outComputerCache = "oc"
    case flightComputer = "fc"
}

/// Where `RocketConfig.cameraType` came from (#1472).
///
/// The `config` frame's `"camt"` has no provenance, and on firmware before
/// #1472 it was always the out computer's copy of the last cmd 33 it relayed —
/// which the flight computer may never have applied.  Read into the rocket's
/// settings and sent back by "Send all", it could switch a GoPro rocket to
/// RunCam mode.  Since #1472 the camera type also rides `config_pyro` with a
/// `"camsrc"` key, and only a flight-computer-sourced value is read.
enum CameraTypeSource: Equatable {
    /// The `config` frame's `"camt"`: no provenance, so never treated as the
    /// flight computer's.  Also what a pre-#1472 out computer only ever sends.
    case configFrame
    case outComputerCache               // config_pyro "camsrc":"oc"
    case flightComputer                 // config_pyro "camsrc":"fc"

    /// The `"camsrc"` wire spelling; nil for anything else, including absence.
    init?(wire: String?) {
        switch wire {
        case "fc": self = .flightComputer
        case "oc": self = .outComputerCache
        default:   return nil
        }
    }
}

struct RocketConfig {
    var servoBias1: Int16 = 0   // #561: match RocketProfile/config.h (was 85 → ~10° servo-1 trim)
    var servoHz: Int16 = 333
    // #407: match RocketProfile (the source of truth) and config.h
    // SERVO_MIN_US/MAX_US = 1000/2000. The old 1250/1750 disagreed with the
    // profile default and, paired with the ±60° fin cal, under-deflected ~2×.
    var servoMinUs: Int16 = 1000
    var servoMaxUs: Int16 = 2000
    // #915: match RocketProfile and config.h KP/KI/KD/MIN_CMD/MAX_CMD, the
    // same alignment #407 and #561 made for the servo fields. These defaults
    // survive into the rocket's settings whenever a readback omits the key, so
    // a stale set here is a silent re-tune — the old 0.08/0.005/0.003/±10
    // matched neither the firmware nor RocketProfile.
    var pidKp: Float = 0.12
    var pidKi: Float = 0.01
    var pidKd: Float = 0.0
    var pidMinCmd: Float = -20.0
    var pidMaxCmd: Float = 20.0
    var servoEnabled: Bool = true
    var gainScheduleEnabled: Bool = true
    /// #1708: true when `servoEnabled` / `gainScheduleEnabled` are the flight
    /// computer's own ("sensrc" / "gssrc":"fc"). False for the out computer's
    /// copy of the last cmd 14 / cmd 22 it relayed ("oc": the rail off, a
    /// command still on its way, or a flight computer too old to report it),
    /// which the flight computer may not hold; an out computer that predates
    /// the keys reads the same. Only the flight computer's is read into the
    /// rocket's settings.
    var servoEnabledFromFlightComputer: Bool = false
    var gainScheduleFromFlightComputer: Bool = false
    var useAngleControl: Bool = false
    var rollDelayMs: UInt16 = 0
    /// Control-authority speed gate (m/s): roll control and flight stabilization wait for
    /// this airspeed as well as `rollDelayMs`. 0 = no speed gate, nil = not
    /// reported: firmware from before 2026-09-05.
    var rollMinSpeedMps: Float?
    var rateCapDps: Float = 60
    var kpAngle: Float = 2.0               // outer angle-loop P-gain (cascaded angle control)
    var integralSepThreshold: Float = 200  // PID integral-separation anti-windup threshold (deg/s); 0 disables
    /// True once the rocket reported real roll-control gains instead of the
    /// "use firmware default" sentinels (#253: rcap/kpang <= 0, iwind < 0).
    /// Until then the three fields above hold the APP's defaults, not the
    /// rocket's values, and are no report.
    var rollGainsReported: Bool = false
    /// The `config` frame's `"ge"`: the out computer's copy — its NVS from the
    /// last cmd 32 until the flight computer's frames flow.  Not the flight
    /// computer's word; see `flightStabilizationEnabledOnFlightComputer`.
    var flightStabilizationEnabled: Bool = false
    var cameraType: UInt8 = 2
    /// Where `cameraType` came from (#1472).  nil = this rocket reports no
    /// camera type at all (the mini, which has no camera) — `cameraType` is
    /// then just the default and nothing about it is claimed.
    var cameraSource: CameraTypeSource? = nil
    var imuOrientSetting: UInt8? = nil   // 0xFF auto / 0..23 manual (nil = not reported)
    var imuRateHz: UInt16? = nil         // ISM6 logging rate readback (nil = not reported)
    /// #1485: the fastest IMU rate this rocket flies ("irmax"). nil = firmware
    /// from before the 8k rates, which tops out at 3840 Hz.
    var imuRateMaxHz: UInt16? = nil
    /// The GNSS log setting ("glog", cmd 79): `RocketProfile.gnssLogDetailed`
    /// or `.gnssLogReduced`. nil = firmware that has no such setting.
    var gnssLogSetting: UInt8? = nil

    /// What the pack is ("bty", cmd 88): `BatteryType`. A rocket sends it in
    /// "config_region", which has the room. nil = firmware that has no such
    /// setting.
    var batteryType: UInt8? = nil
    /// Nobody has set it on this board ("bty" -1): it judges the pack as a LiPo.
    var batteryTypeNeverSet = false
    /// The GNSS antenna offset ("antk"/"antx"/"anty"/"antz", cmd 81), in the
    /// board's own axes. nil = firmware that has no such setting, or a report
    /// missing a key or holding a value the firmware would refuse.
    var antennaOffset: AntennaOffset? = nil
    /// True when `antennaOffset` is the flight computer's own report
    /// ("antsrc":"fc"). False for the out computer's copy of the last cmd 81
    /// it relayed ("oc": the rail off, or a flight computer too old to report
    /// it), which the flight computer may not hold; an out computer that
    /// predates the key reads the same. Only the flight computer's is read
    /// into the rocket's settings.
    var antennaOffsetFromFlightComputer: Bool = false
    var loraFreqMHz: Float? = nil
    var loraSF: UInt8? = nil
    var loraBwKHz: Float? = nil
    var loraCR: UInt8? = nil
    var loraTxPower: Int8? = nil
    var loraHopDisabled: Bool? = nil   // #106 fixed-frequency override (BS-controlled)
    // #150: firmware-computed hop dwell for the current modulation.
    // 0 = hopping not legally possible at this preset (GUI greys the
    // option); nil = device doesn't report it (pre-#150 firmware).
    var loraHopDwell: Int? = nil
    /// "LoRa off": the rocket is holding radio silence — no telemetry, no name
    /// beacon, no hopping — while still listening for uplink.  nil = the
    /// firmware predates the setting, which is NOT the same as "transmitting":
    /// only `false` positively means the radio is on the air.
    var loraTxDisabled: Bool? = nil
    /// Transmit slots, base station only ("lts"): true = the base station
    /// places each rocket's frames in its own slot. nil = the firmware
    /// predates the setting, and must not be sent the command.
    var loraTxSlots: Bool? = nil
    /// LoRa band by region (lora-region-ble-protocol.md). Every field is nil
    /// on firmware from before regions, which is not the same as "no region".
    /// "lrg": the region in force, a LoraRegion code; 0 = none, so the device
    /// keeps its transmitter off.
    var loraRegion: UInt8? = nil
    /// "lrs": where `loraRegion` came from (`LoraRegion.Source`).
    var loraRegionSource: LoraRegion.Source? = nil
    /// "lro": the user's override; 0 = Automatic.
    var loraRegionOverride: UInt8? = nil
    /// "lrf", rocket only: what its latest good GNSS fix looked up (0 = not in
    /// the table, 255 = border cell). nil until a good fix.
    var loraRegionFix: UInt8? = nil
    /// "lrl": the region's power limit, conducted dBm, for the link mode in use.
    var loraPowerLimitDbm: Int? = nil
    /// "lra": the power of the link mode in use (`loraHopTxPower` while
    /// hopping, `loraTxPower` on Fixed Channel) is above `loraPowerLimitDbm`.
    var loraPowerAboveLimit: Bool? = nil
    /// "lhp": the hopping power, conducted dBm (cmd 18): the region's maximum
    /// while hopping, within this radio's range, or the user's pick until the
    /// board powers off. A base station sends it in "config", a rocket in
    /// "config_region". nil = firmware from before 2026-12-11, which hops at
    /// `loraTxPower` and keeps power locked while hopping.
    var loraHopTxPower: Int? = nil
    /// "lhpa": true = `loraHopTxPower` is the region's maximum, false = a pick.
    var loraHopTxAuto: Bool? = nil
    /// "lrd": airtime limit, permille of each hour (0 = none).
    var loraDutyPermille: Int? = nil
    /// "lru": airtime used in the last hour, ms (only when "lrd" > 0).
    var loraAirtimeUsedMs: Int? = nil
    /// "lrp", rocket only: the user's pad rate override (cmd 87). true = Full
    /// rate (every frame on the pad, the hourly airtime limit not applied
    /// there); false = Automatic. nil on firmware without the setting.
    var loraPadFullRate: Bool? = nil
    /// "lrr", base station only: the region the latest rocket heard reports in
    /// its v7 slow frames (0 = none yet, or only rockets from before v7).
    var loraRocketRegion: UInt8? = nil
    /// "lrh": a region is in force but the board sends nothing (#2030): 1 the
    /// region needs listen before talk, which this radio can't do; 2 a frame
    /// is longer than the region's longest send. nil: it sends.
    var loraRegionHeld: Int? = nil
    /// "lrk": the saved channel this board starts on, MHz, in a region that
    /// keeps its channel (IREC). nil: none saved, it starts on the region's own.
    var loraKeptMHz: Double? = nil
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
    /// Each channel's max tilt when it fires, whole degrees (config_pyro
    /// "p<n>t", or the last cmd 34 mirrored here).  nil = not reported: the
    /// readback carries it only for a channel in an ascent mode (2/3), and
    /// firmware from before the ascent modes never.  Once known it is kept
    /// until the next report of it, never reset; RocketProfile holds the
    /// editable copy.
    var pyro1MaxTiltDeg: UInt8? = nil
    var pyro2MaxTiltDeg: UInt8? = nil
    var pyro3MaxTiltDeg: UInt8? = nil
    var pyro4MaxTiltDeg: UInt8? = nil
    /// Each channel's max tilt since launch, whole degrees: the limit the
    /// rocket flies (config_pyro_lim "p<n>te", or the last cmd 34 mirrored
    /// here).  nil = not reported, as for the tilt when it fires: only for a
    /// channel in an ascent mode, and never by firmware from before the
    /// setting.  A config_pyro frame on its own leaves it (and the min height
    /// and climb below) as it is; the next config_pyro_lim refreshes them.
    var pyro1MaxTiltEverDeg: UInt8? = nil
    var pyro2MaxTiltEverDeg: UInt8? = nil
    var pyro3MaxTiltEverDeg: UInt8? = nil
    var pyro4MaxTiltEverDeg: UInt8? = nil
    /// Each channel's min height above the pad, meters, and min climb rate,
    /// m/s, when the delay runs out (config_pyro_lim "p<n>h" and "p<n>c", one
    /// decimal, or the last cmd 34 mirrored here). nil = not reported, as for
    /// the tilts: only for a channel in an ascent mode, and never by firmware
    /// from before the settings.
    var pyro1AscentMinHeightM: Float? = nil
    var pyro2AscentMinHeightM: Float? = nil
    var pyro3AscentMinHeightM: Float? = nil
    var pyro4AscentMinHeightM: Float? = nil
    var pyro1AscentMinClimbMps: Float? = nil
    var pyro2AscentMinClimbMps: Float? = nil
    var pyro3AscentMinClimbMps: Float? = nil
    var pyro4AscentMinClimbMps: Float? = nil
    /// Each channel's delay until, as on the wire: the predicted tilt, whole
    /// degrees, 0 = off (config_pyro_lim "p<n>ut", or the last cmd 34
    /// mirrored here), and the max delay, seconds ("p<n>um", two decimals),
    /// which means nothing while the tilt is 0.  nil = not reported, as for
    /// the other limits: only for a channel in an ascent mode, and never by
    /// firmware from before the setting.
    var pyro1UntilTiltDeg: UInt8? = nil
    var pyro2UntilTiltDeg: UInt8? = nil
    var pyro3UntilTiltDeg: UInt8? = nil
    var pyro4UntilTiltDeg: UInt8? = nil
    var pyro1UntilMaxDelayS: Float? = nil
    var pyro2UntilMaxDelayS: Float? = nil
    var pyro3UntilMaxDelayS: Float? = nil
    var pyro4UntilMaxDelayS: Float? = nil
    /// Where the last config_pyro_lim came from ("src", as in config_pyro).
    /// nil = none has arrived. Limits from the out computer's copy say nothing
    /// of a channel the flight computer reports.
    var pyroLimitsSource: PyroConfigSource? = nil

    // MARK: - #915 config report
    // nil in all three cases means "this rocket does not report it", which is
    // a real answer the UI shows as unverifiable — never a reason to invent a
    // value and present it as the vehicle's.

    var servoExtras: RocketServoExtras?
    var flightStabilizationExtras: RocketFlightStabilizationExtras?
    /// nil = not reported: firmware from before the tilt limits were
    /// settable, which flies its compiled ones.
    var flightStabilizationTilt: RocketFlightStabilizationTilt?
    /// nil = not reported.  EMPTY = reported, and the rocket is flying
    /// rate-only.  The two must not be conflated: one means "we don't know",
    /// the other means "we know, and there are none".
    var rollWaypoints: [ReportedRollWaypoint]?

    // MARK: - #1231 deployment-config provenance

    /// Where the pyro fields above came from.  See `PyroConfigSource`.
    var pyroSource: PyroConfigSource = .unknown
    /// FC-sourced only (`"fnv"`): false = the flight computer holds no stored
    /// deployment configuration and is reporting its all-disabled default —
    /// which looks exactly like four channels somebody switched off, and is
    /// not.  nil when the source is not the FC.
    var pyroStoredOnFlightComputer: Bool? = nil
    /// True when the pyro tiles show what the flight computer will fire on.
    var pyroIsFlightComputerSourced: Bool { pyroSource == .flightComputer }

    /// The four channels as sendPyroConfig and PyroTriggerRule take them.  An
    /// ascent limit not reported (a tilt, the min height or the min climb
    /// nil) is the one of `fallback(channel 1-4)`, the channel in the rocket's
    /// settings: a recovery channel's, which the rocket neither reads nor
    /// reports, still has to be sent.  The enabled flag, mode and value are
    /// always the rocket's.  Delay until reported off (0) is off, with the
    /// fallback's predicted tilt and max delay kept for when it is switched
    /// back on; reported on, both are the rocket's (the max delay the
    /// fallback's if its key was missing); not reported, all three are the
    /// fallback's.
    func pyroChannels(fallback: (Int) -> PyroChannelConfig) -> [PyroChannelConfig] {
        let enabled = [pyro1Enabled, pyro2Enabled, pyro3Enabled, pyro4Enabled]
        let mode = [pyro1TriggerMode, pyro2TriggerMode, pyro3TriggerMode, pyro4TriggerMode]
        let value = [pyro1TriggerValue, pyro2TriggerValue, pyro3TriggerValue, pyro4TriggerValue]
        let tilt = [pyro1MaxTiltDeg, pyro2MaxTiltDeg, pyro3MaxTiltDeg, pyro4MaxTiltDeg]
        let tiltEver = [pyro1MaxTiltEverDeg, pyro2MaxTiltEverDeg, pyro3MaxTiltEverDeg, pyro4MaxTiltEverDeg]
        let height = [pyro1AscentMinHeightM, pyro2AscentMinHeightM, pyro3AscentMinHeightM,
                      pyro4AscentMinHeightM]
        let climb = [pyro1AscentMinClimbMps, pyro2AscentMinClimbMps, pyro3AscentMinClimbMps,
                     pyro4AscentMinClimbMps]
        let untilTilt = [pyro1UntilTiltDeg, pyro2UntilTiltDeg, pyro3UntilTiltDeg, pyro4UntilTiltDeg]
        let untilMax = [pyro1UntilMaxDelayS, pyro2UntilMaxDelayS, pyro3UntilMaxDelayS,
                        pyro4UntilMaxDelayS]
        return (0..<4).map { i in
            let fb = fallback(i + 1)
            // nil: not reported; 0: reported off; else: reported on.
            let on = untilTilt[i].map { $0 != 0 }
            return (enabled[i], mode[i], value[i],
                    tilt[i] ?? fb.maxTiltDeg, tiltEver[i] ?? fb.maxTiltEverDeg,
                    height[i] ?? fb.minHeightM, climb[i] ?? fb.minClimbMps,
                    on ?? fb.untilOn,
                    on == true ? untilTilt[i] ?? fb.untilTiltDeg : fb.untilTiltDeg,
                    on == true ? untilMax[i] ?? fb.untilMaxDelayS : fb.untilMaxDelayS)
        }
    }

    /// True when `cameraType` is the mode the flight computer will drive
    /// (#1472) — the only camera type read into the rocket's settings.
    var cameraIsFlightComputerSourced: Bool { cameraSource == .flightComputer }

    /// Flight stabilization on/off as the flight computer holds it — the only value read
    /// into the rocket's settings, or that a screen may present as the
    /// board's.  nil = not vouched for (see `RocketFlightStabilizationExtras.enabled`).
    var flightStabilizationEnabledOnFlightComputer: Bool? { flightStabilizationExtras?.enabled }

    /// The settings of a board of `family` that this one does not report back,
    /// by name.  Empty once the config report has landed; the pre-#915 list on
    /// firmware that can't send one.  "Camera" whenever the camera type
    /// reported is not the flight computer's own (#1472): rail off, a pre-v3
    /// flight computer, or an out computer that predates the provenance key.
    func unreportedGroups(on family: BoardFamily?) -> [String] {
        var out: [(group: ConfigGroup, name: String)] = []
        if servoExtras == nil {
            out += [(.servo, "Servo trim 2-4"), (.servo, "Fin travel"), (.finLayout, "Fin layout")]
        }
        if flightStabilizationExtras == nil { out.append((.flightStabilization, "Flight stabilization parameters")) }
        if rollWaypoints == nil { out.append((.rollProfile, "Roll profile")) }
        if cameraSource != nil && !cameraIsFlightComputerSourced { out.append((.camera, "Camera")) }
        return out.filter { $0.group.applies(to: family) }.map(\.name)
    }
}


// MARK: - Flight-stabilization-target echo (#435)

/// FC-authoritative flight stabilization aim-point state, relayed by the OC as a small
/// `{"type":"guid_target",...}` JSON frame (OutStatusQueryData v5 tail).
/// Live state, NOT folded into `RocketConfig` — it changes with every
/// processed cmd 28 / cmd-65 apply, and the Drift-Cast send button gates its
/// success on it. `status` describes the CURRENT target; `lastRc` the result
/// of the LAST processed cmd-28 upload. They are separate fields so a
/// rejected upload does not erase the display of a still-active target.
/// Absent entirely (nil on BLEDevice) on pre-#435 firmware.
nonisolated struct FlightStabilizationTargetEcho: Equatable {
    // tgt_status values — mirror GUID_TGT_* in RocketComputerTypes.h.
    static let statusNone = 0        // no aim point (overhead / cleared)
    static let statusGeoActive = 1   // cmd-28 geodetic point active
    static let statusEnActive = 2    // cmd-65 profile E/N point active

    /// Bumps on EVERY processed cmd 28 (accept or reject) and on any cmd-65
    /// apply that changes the echo content. The send flow captures a baseline
    /// before sending and treats any advance as "the FC processed something".
    let seq: Int
    let status: Int   // GUID_TGT_*
    let lastRc: Int   // GUID_RC_* (see FlightStabilizationPointRc)
    /// Receipt-time geodetic point as the FC stored it, f32-rounded on the
    /// wire (ulp ~0.4 m at mid-latitudes — verification precision, the FC
    /// keeps the f64 originals for navigation).
    let lat: Double
    let lon: Double
    let altM: Int     // stored/echoed only — station-keep ignores altitude

    /// Parse the OC's compact readback frame. Defensive per the MTU-budget
    /// rule (#282): every field individually optional.
    init?(json dict: [String: Any]) {
        guard dict["type"] as? String == "guid_target" else { return nil }
        self.init(seq: dict["seq"] as? Int ?? 0,
                  status: dict["st"] as? Int ?? 0,
                  lastRc: dict["rc"] as? Int ?? 0,
                  lat: (dict["lat"] as? Double) ?? 0,
                  lon: (dict["lon"] as? Double) ?? 0,
                  altM: dict["alt"] as? Int ?? 0)
    }

    init(seq: Int, status: Int, lastRc: Int, lat: Double, lon: Double, altM: Int) {
        self.seq = seq
        self.status = status
        self.lastRc = lastRc
        self.lat = lat
        self.lon = lon
        self.altM = altM
    }

    // Confirmation-match tolerances: the echo is f32-rounded (ulp ~4e-6 deg),
    // leaving >4x margin under these. Lon is looser than lat because a
    // degree of longitude shrinks with cos(lat) while the f32 ulp doesn't.
    static let latMatchTolDeg = 2e-5   // ~2.2 m
    static let lonMatchTolDeg = 3e-5   // ~2.6 m at mid-latitudes

    /// Pure confirmation predicate for a cmd-28 upload (unit-tested).
    /// `baselineSeq` is the echo seq captured immediately before sending.
    ///
    /// Attribution caveats (the reason `FlightStabilizationSendFlow` exists):
    /// - `baselineSeq < 0` means NO baseline — nothing can be attributed to
    ///   the upload, so every frame is `.pending` (the flow adopts the first
    ///   frame as its baseline instead of misreading it as a verdict).
    /// - `tgt_seq` also bumps on echo-changing cmd-65 applies, which never
    ///   write `tgt_last_rc` — so `rc == NONE` can never be a cmd-28 verdict
    ///   (the FC writes a nonzero GUID_RC_* on every processed cmd 28) and
    ///   maps to `.pending`, and a `.rejected`/`.mismatch` result may still
    ///   be an interleaved cmd-65 frame rather than OUR verdict.  Only
    ///   `.confirmed` is self-authenticating (fresh ACCEPTED + GEO_ACTIVE +
    ///   coordinate match); the flow treats the failures as provisional.
    func outcome(baselineSeq: Int, sentLat: Double, sentLon: Double) -> FlightStabilizationSendOutcome {
        if baselineSeq < 0 { return .pending }
        if seq == baselineSeq { return .pending }
        if lastRc == FlightStabilizationPointRc.none.rawValue { return .pending }
        if lastRc != FlightStabilizationPointRc.accepted.rawValue { return .rejected(rc: lastRc) }
        guard status == Self.statusGeoActive,
              abs(lat - sentLat) < Self.latMatchTolDeg,
              abs(lon - sentLon) < Self.lonMatchTolDeg else { return .mismatch }
        return .confirmed
    }
}

/// Result of matching a flight-stabilization-target echo against a just-sent point.
nonisolated enum FlightStabilizationSendOutcome: Equatable {
    case pending             // seq hasn't advanced — FC hasn't processed it yet
    case confirmed           // accepted, geodetic-active, coordinates match
    case rejected(rc: Int)   // FC processed and refused (GUID_RC_* reason)
    case mismatch            // FC accepted SOMETHING, but not our point
}

/// Pure verdict state machine for one cmd-28 send (#435, unit-tested).
///
/// Frame-attribution rules — each one closes a demonstrated false-verdict
/// path in the naive "first seq advance is the answer" reading:
/// - No baseline (`baselineSeq < 0`, e.g. send raced the connect-time
///   readback): the FIRST frame — typically the OC's stale connect push of a
///   PREVIOUS session's state — becomes the baseline, never a verdict.
///   Previously it could paint a false green for an upload the FC rejected,
///   or never even received.
/// - `.confirmed` is self-authenticating (fresh ACCEPTED + GEO_ACTIVE +
///   coordinate match after a real seq advance) and settles immediately.
/// - `.rejected` / `.mismatch` frames are only PROVISIONAL: an interleaved
///   cmd-65 apply (the rocket's flight stabilization settings being sent) also bumps
///   seq while carrying a STALE rc, so the true accept may still be one poll
///   behind. The provisional reason settles as `.failed` only at timeout, and
///   a later genuine `.confirmed` upgrades over it.
/// Net effect: false green and false red are both closed; the worst case for
/// a genuine rejection is that its reason displays at the timeout instead of
/// instantly.
nonisolated struct FlightStabilizationSendFlow: Equatable {
    enum Verdict: Equatable {
        case waiting
        case confirmed
        case failed(String)
    }

    static let timeoutMessage =
        "No confirmation from the rocket within 6 s. The firmware may predate #435, or the link dropped — the aim point is NOT confirmed."

    private(set) var baselineSeq: Int
    let sentLat: Double
    let sentLon: Double
    private(set) var provisionalFailure: String?
    private(set) var verdict: Verdict = .waiting

    init(baselineSeq: Int, sentLat: Double, sentLon: Double) {
        self.baselineSeq = baselineSeq
        self.sentLat = sentLat
        self.sentLon = sentLon
    }

    mutating func onEcho(_ echo: FlightStabilizationTargetEcho) {
        guard verdict == .waiting else { return }
        if baselineSeq < 0 {
            // Unattributable — adopt as baseline (see rules above).
            baselineSeq = echo.seq
            return
        }
        switch echo.outcome(baselineSeq: baselineSeq, sentLat: sentLat, sentLon: sentLon) {
        case .pending:
            break
        case .confirmed:
            verdict = .confirmed
        case .rejected(let rc):
            provisionalFailure = FlightStabilizationPointRc.message(forRawValue: rc)
        case .mismatch:
            provisionalFailure =
                "The rocket confirmed a different aim point than the one sent — resend, and check nothing else is pushing settings."
        }
    }

    mutating func onTimeout() {
        guard verdict == .waiting else { return }
        verdict = .failed(provisionalFailure ?? Self.timeoutMessage)
    }
}

/// FC cmd-28 result codes — mirror GUID_RC_* in RocketComputerTypes.h (#435).
nonisolated enum FlightStabilizationPointRc: Int {
    case none = 0
    case accepted = 1
    case rejectedRadius = 2
    case rejectedState = 3
    case rejectedLaw = 4
    case rejectedNoRef = 5
    case rejectedBadValue = 6

    var message: String {
        switch self {
        case .none:
            return "No upload has been processed."
        case .accepted:
            return "Aim point accepted."
        case .rejectedRadius:
            return "Aim point is more than 100 m from the launch reference — recompute closer to the pad."
        case .rejectedState:
            return "Rocket must be in READY or PRELAUNCH (and not post-flight)."
        case .rejectedLaw:
            return "Flight stabilization law is PN on this board — set it to Station-Keep in the rocket's settings first."
        case .rejectedNoRef:
            return "Rocket has no GNSS reference yet — wait for pad fix averaging."
        case .rejectedBadValue:
            return "Rejected: invalid values."
        }
    }

    static func message(forRawValue rc: Int) -> String {
        FlightStabilizationPointRc(rawValue: rc)?.message ?? "Rejected (unknown code \(rc))."
    }
}
