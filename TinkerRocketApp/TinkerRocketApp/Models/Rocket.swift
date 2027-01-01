//
//  Rocket.swift
//  TinkerRocketApp
//
//  A rocket: an airframe the user flies (name, notes, recovery, its CFD and
//  bench numbers), and the groups its settings come in (ConfigGroup). Android
//  twin: Rocket.kt. Design: docs/plans/rockets-and-devices.md.
//
//  A rocket has one set of settings, whichever board flies in it: the
//  RocketProfile with its id. Which boards fly in it is each board's own
//  record (BoardRecord), one rocket at a time.
//

import Foundation

struct Rocket: Codable, Equatable, Identifiable {
    var id: UUID = UUID()
    var name: String
    var notes: String = ""
    var createdAt: Date = Date()
    var updatedAt: Date = Date()

    // MARK: Recovery — app-only, never sent to a board (issue #156): descent
    // rates belong to the airframe and its chutes, not to whichever board is
    // flying in it.
    /// Whether the rocket comes down at two rates: under a drogue (or no
    /// chute) from apogee, then under the main. Off for a rocket with one
    /// chute, out at apogee: mainRateFps then holds all the way down, and
    /// drogueRateFps and mainDeployAltAglFt are kept but not used.
    var hasDrogue: Bool = true
    /// Drogue / no-chute descent rate, fps. Used above mainDeployAltAglFt.
    var drogueRateFps: Double = 60.0
    /// Main chute descent rate, fps. Used below mainDeployAltAglFt; with no
    /// drogue, from apogee to the ground.
    var mainRateFps: Double = 12.0
    /// Altitude AGL at which the main deploys (drogue→main transition). That of
    /// the pyro channel that fires on altitude, when there is one (`PyroMain`).
    var mainDeployAltAglFt: Double = 700.0
    /// Expected apogee, ft AGL: where Drift Prediction starts the descent
    /// (the drogue opens there, or with no drogue the one chute).
    var apogeeAglFt: Double = 3000.0

    // MARK: Airframe — app-only, never sent to a board
    /// Its CFD, bench and motor numbers, which the steering gains are worked
    /// out from (AirframeGains). nil: none entered.
    var airframe: Airframe?

    /// The rate above the main deploy altitude, as the descent model takes
    /// it: the drogue's, or with no drogue the rocket's one rate.
    var rateAboveMainFps: Double { hasDrogue ? drogueRateFps : mainRateFps }

    init(id: UUID = UUID(), name: String, notes: String = "",
         createdAt: Date = Date(), updatedAt: Date = Date()) {
        self.id = id
        self.name = name
        self.notes = notes
        self.createdAt = createdAt
        self.updatedAt = updatedAt
    }

    /// A rocket made from settings kept before rockets existed: same id (so
    /// the pre-flight checklist keyed by it carries over), name, notes, dates
    /// and recovery.
    init(migrating p: RocketProfile) {
        self.init(id: p.id, name: p.name, notes: p.notes,
                  createdAt: p.createdAt, updatedAt: p.updatedAt)
        hasDrogue = p.hasDrogue
        drogueRateFps = p.drogueRateFps
        mainRateFps = p.mainRateFps
        mainDeployAltAglFt = p.mainDeployAltAglFt
    }

    /// Tolerant like RocketProfile: a key missing from an older file reads as
    /// its default instead of dropping the rocket.
    init(from decoder: Decoder) throws {
        let c = try decoder.container(keyedBy: CodingKeys.self)
        let d = Rocket(name: "")
        id = try c.decodeIfPresent(UUID.self, forKey: .id) ?? UUID()
        name = try c.decode(String.self, forKey: .name)
        notes = try c.decodeIfPresent(String.self, forKey: .notes) ?? d.notes
        createdAt = try c.decodeIfPresent(Date.self, forKey: .createdAt) ?? d.createdAt
        updatedAt = try c.decodeIfPresent(Date.self, forKey: .updatedAt) ?? d.updatedAt
        hasDrogue = try c.decodeIfPresent(Bool.self, forKey: .hasDrogue) ?? d.hasDrogue
        drogueRateFps = try c.decodeIfPresent(Double.self, forKey: .drogueRateFps) ?? d.drogueRateFps
        mainRateFps = try c.decodeIfPresent(Double.self, forKey: .mainRateFps) ?? d.mainRateFps
        mainDeployAltAglFt = try c.decodeIfPresent(Double.self, forKey: .mainDeployAltAglFt) ?? d.mainDeployAltAglFt
        apogeeAglFt = try c.decodeIfPresent(Double.self, forKey: .apogeeAglFt) ?? d.apogeeAglFt
        // One that is not readable costs its numbers, not the rocket.
        airframe = try? c.decodeIfPresent(Airframe.self, forKey: .airframe)
    }
}

/// One configuration command's worth of a rocket's settings: the unit they are
/// owned, owed to a board, sent and read in, in the order they are sent. Raw
/// names are the names Android's ConfigGroup stores, so what one platform
/// stored reads on the other. Flight stabilization keeps "GUIDANCE", the name
/// it was first stored under, so a build from either side of the rename reads
/// the other's files.
nonisolated enum ConfigGroup: String, CaseIterable, Codable {
    case servo = "SERVO"                    // cmd 12
    case pid = "PID"                        // cmd 13
    case servoEnable = "SERVO_ENABLE"       // cmd 14
    case gainSchedule = "GAIN_SCHEDULE"     // cmd 22
    case rollControl = "ROLL_CONTROL"       // cmd 31
    case rollProfile = "ROLL_PROFILE"       // cmd 26
    case flightStabilization = "GUIDANCE"   // cmd 65
    case finLayout = "FIN_LAYOUT"           // cmd 66
    case camera = "CAMERA"                  // cmd 33
    case imuOrient = "IMU_ORIENT"           // cmd 64
    case imuRate = "IMU_RATE"               // cmd 67
    case gnssLog = "GNSS_LOG"               // cmd 79
    case antennaOffset = "ANTENNA_OFFSET"   // cmd 81
    case battery = "BATTERY"                // cmd 88
    case pyro = "PYRO"                      // cmd 34

    /// How the settings screen and the sync line name it.
    var label: String {
        switch self {
        case .servo: return "Servo"
        case .pid: return "PID gains"
        case .servoEnable: return "Servo control"
        case .gainSchedule: return "Gain schedule"
        case .rollControl: return "Roll control"
        case .rollProfile: return "Roll profile"
        case .flightStabilization: return "Flight stabilization"
        case .finLayout: return "Fin layout"
        case .camera: return "Camera"
        case .imuOrient: return "IMU mounting"
        case .imuRate: return "IMU rate"
        case .gnssLog: return "GNSS log"
        case .antennaOffset: return "GNSS antenna offset"
        case .battery: return "Battery type"
        case .pyro: return "Pyro"
        }
    }

    /// Copy this group's fields from `src` into `dst`, leaving every other
    /// field of `dst` alone. The one place the group-to-field mapping lives:
    /// `same` and `changed` are built on it, so a field added here is covered
    /// by both.
    func copy(from src: RocketProfile, into dst: inout RocketProfile) {
        switch self {
        case .servo:
            dst.servoBias1 = src.servoBias1
            dst.servoBias2 = src.servoBias2
            dst.servoBias3 = src.servoBias3
            dst.servoBias4 = src.servoBias4
            dst.servoHz = src.servoHz
            dst.servoMinUs = src.servoMinUs
            dst.servoMaxUs = src.servoMaxUs
            dst.finTravelDeg = src.finTravelDeg
        case .pid:
            dst.pidKp = src.pidKp
            dst.pidKi = src.pidKi
            dst.pidKd = src.pidKd
            dst.pidMinCmd = src.pidMinCmd
            dst.pidMaxCmd = src.pidMaxCmd
        case .servoEnable:
            dst.servoControlEnabled = src.servoControlEnabled
        case .gainSchedule:
            dst.gainScheduleEnabled = src.gainScheduleEnabled
        case .rollControl:
            dst.useAngleControl = src.useAngleControl
            dst.rollDelayMs = src.rollDelayMs
            dst.rateCapDps = src.rateCapDps
            dst.kpAngle = src.kpAngle
            dst.integralSepThreshold = src.integralSepThreshold
            dst.rollMinSpeedMps = src.rollMinSpeedMps
        case .rollProfile:
            dst.rollWaypoints = src.rollWaypoints
        case .flightStabilization:
            dst.flightStabilizationEnabled = src.flightStabilizationEnabled
            dst.pnNavGain = src.pnNavGain
            dst.pnMaxAccel = src.pnMaxAccel
            dst.pnAccelToFin = src.pnAccelToFin
            dst.pnMaxFinDeg = src.pnMaxFinDeg
            dst.pnMinSpeed = src.pnMinSpeed
            dst.pnCoastDelayMs = src.pnCoastDelayMs
            dst.pnTargetAltM = src.pnTargetAltM
            dst.pnTargetMode = src.pnTargetMode
            dst.pnTargetE = src.pnTargetE
            dst.pnTargetN = src.pnTargetN
            dst.pnKpPos = src.pnKpPos
            dst.pnKdVel = src.pnKdVel
            dst.pnFlightStabilizationLaw = src.pnFlightStabilizationLaw
            dst.pnTiltLimitBoostDeg = src.pnTiltLimitBoostDeg
            dst.pnTiltLimitCoastDeg = src.pnTiltLimitCoastDeg
            dst.pnGainFallSpeed = src.pnGainFallSpeed
            dst.pnRateDamp = src.pnRateDamp
            dst.pnBoostTilt = src.pnBoostTilt
            dst.pnFinPulseDeg = src.pnFinPulseDeg
        case .finLayout:
            dst.finRingMode = src.finRingMode
            dst.finServoAtSlot = src.finServoAtSlot
            dst.finReverse = src.finReverse
            dst.finRollReverse = src.finRollReverse
        case .camera:
            dst.cameraType = src.cameraType
        case .imuOrient:
            dst.imuOrientSetting = src.imuOrientSetting
        case .imuRate:
            dst.imuRateHz = src.imuRateHz
        case .gnssLog:
            dst.gnssLogSetting = src.gnssLogSetting
        case .antennaOffset:
            dst.antennaOffsetKnown = src.antennaOffsetKnown
            dst.antennaXMm = src.antennaXMm
            dst.antennaYMm = src.antennaYMm
            dst.antennaZMm = src.antennaZMm
        case .battery:
            dst.batteryType = src.batteryType
        case .pyro:
            dst.pyro1Enabled = src.pyro1Enabled
            dst.pyro1TriggerMode = src.pyro1TriggerMode
            dst.pyro1TriggerValue = src.pyro1TriggerValue
            dst.pyro2Enabled = src.pyro2Enabled
            dst.pyro2TriggerMode = src.pyro2TriggerMode
            dst.pyro2TriggerValue = src.pyro2TriggerValue
            dst.pyro3Enabled = src.pyro3Enabled
            dst.pyro3TriggerMode = src.pyro3TriggerMode
            dst.pyro3TriggerValue = src.pyro3TriggerValue
            dst.pyro4Enabled = src.pyro4Enabled
            dst.pyro4TriggerMode = src.pyro4TriggerMode
            dst.pyro4TriggerValue = src.pyro4TriggerValue
            dst.pyro1MaxTiltDeg = src.pyro1MaxTiltDeg
            dst.pyro2MaxTiltDeg = src.pyro2MaxTiltDeg
            dst.pyro3MaxTiltDeg = src.pyro3MaxTiltDeg
            dst.pyro4MaxTiltDeg = src.pyro4MaxTiltDeg
            dst.pyro1MaxTiltEverDeg = src.pyro1MaxTiltEverDeg
            dst.pyro2MaxTiltEverDeg = src.pyro2MaxTiltEverDeg
            dst.pyro3MaxTiltEverDeg = src.pyro3MaxTiltEverDeg
            dst.pyro4MaxTiltEverDeg = src.pyro4MaxTiltEverDeg
            dst.pyro1AscentMinHeightM = src.pyro1AscentMinHeightM
            dst.pyro2AscentMinHeightM = src.pyro2AscentMinHeightM
            dst.pyro3AscentMinHeightM = src.pyro3AscentMinHeightM
            dst.pyro4AscentMinHeightM = src.pyro4AscentMinHeightM
            dst.pyro1AscentMinClimbMps = src.pyro1AscentMinClimbMps
            dst.pyro2AscentMinClimbMps = src.pyro2AscentMinClimbMps
            dst.pyro3AscentMinClimbMps = src.pyro3AscentMinClimbMps
            dst.pyro4AscentMinClimbMps = src.pyro4AscentMinClimbMps
            dst.pyro1UntilOn = src.pyro1UntilOn
            dst.pyro2UntilOn = src.pyro2UntilOn
            dst.pyro3UntilOn = src.pyro3UntilOn
            dst.pyro4UntilOn = src.pyro4UntilOn
            dst.pyro1UntilTiltDeg = src.pyro1UntilTiltDeg
            dst.pyro2UntilTiltDeg = src.pyro2UntilTiltDeg
            dst.pyro3UntilTiltDeg = src.pyro3UntilTiltDeg
            dst.pyro4UntilTiltDeg = src.pyro4UntilTiltDeg
            dst.pyro1UntilMaxDelayS = src.pyro1UntilMaxDelayS
            dst.pyro2UntilMaxDelayS = src.pyro2UntilMaxDelayS
            dst.pyro3UntilMaxDelayS = src.pyro3UntilMaxDelayS
            dst.pyro4UntilMaxDelayS = src.pyro4UntilMaxDelayS
        }
    }

    /// True when `a` and `b` agree exactly on every field of this group: what
    /// an edit changed is a group that is not. A roll waypoint's id and its
    /// legacy mode are not settings, so they are not compared.
    @MainActor func same(_ a: RocketProfile, _ b: RocketProfile) -> Bool {
        if self == .rollProfile {
            return a.rollWaypoints.elementsEqual(b.rollWaypoints) {
                $0.timeSeconds == $1.timeSeconds && $0.angleDeg == $1.angleDeg
            }
        }
        var probe = a
        copy(from: b, into: &probe)
        return probe == a
    }

    /// The groups whose fields differ between two versions of a rocket's
    /// settings.
    @MainActor static func changed(from old: RocketProfile, to new: RocketProfile) -> Set<ConfigGroup> {
        Set(allCases.filter { !$0.same(old, new) })
    }

    /// Whether this group means anything on a board of `family`. A Beetle has
    /// no servos, no camera port and a built-in antenna; its firmware stores
    /// and reports those values all the same, so they are never read from it
    /// (they must not become a rocket's) and never sent to it. Every group
    /// applies to a Mantis, and to a board whose family is not known.
    func applies(to family: BoardFamily?) -> Bool {
        guard family == .beetle else { return true }
        switch self {
        case .imuOrient, .imuRate, .gnssLog, .battery, .pyro:
            return true
        case .servo, .pid, .servoEnable, .gainSchedule, .rollControl, .rollProfile, .flightStabilization,
             .finLayout, .camera, .antennaOffset:
            return false
        }
    }

    /// Every group that applies to a board of `family`.
    static func applying(to family: BoardFamily?) -> Set<ConfigGroup> {
        Set(allCases.filter { $0.applies(to: family) })
    }

    /// `groups` in the order they are sent, stored and named in.
    static func ordered(_ groups: Set<ConfigGroup>) -> [ConfigGroup] {
        allCases.filter(groups.contains)
    }

    /// `groups` as a sentence lists them: "Servo, PID gains, Pyro".
    static func names(_ groups: [ConfigGroup]) -> String {
        groups.map(\.label).joined(separator: ", ")
    }

    /// The groups named in a stored list; unknown names are dropped.
    static func parse(_ raw: [String]) -> [ConfigGroup] {
        allCases.filter { raw.contains($0.rawValue) }
    }
}
