//
//  Rocket.swift
//  TinkerRocketApp
//
//  A rocket: an airframe the user flies, with its own settings (name, notes,
//  recovery) and one settings set per board flown in it. Android twin:
//  Rocket.kt. Design: docs/plans/rockets-and-devices.md.
//
//  A board can fly in more than one rocket, but it holds one settings set of
//  its own, so at any time it belongs to one rocket: the last one it was in
//  (RocketProfileStore.rocketOfBoard). Each board's settings inside a rocket
//  are a RocketProfile (`rocketId` + `lastUsedUnitID`).
//

import Foundation

struct Rocket: Codable, Equatable, Identifiable {
    var id: UUID = UUID()
    var name: String
    var notes: String = ""
    var createdAt: Date = Date()
    var updatedAt: Date = Date()

    // MARK: Recovery — app-only, never sent to a board. Moved here from
    // RocketProfile (issue #156): descent rates belong to the airframe and its
    // chutes, not to whichever board is flying in it.
    /// Drogue / no-chute descent rate, fps. Used above mainDeployAltAglFt.
    var drogueRateFps: Double = 60.0
    /// Main chute descent rate, fps. Used below mainDeployAltAglFt.
    var mainRateFps: Double = 12.0
    /// Altitude AGL at which the main deploys (drogue→main transition).
    var mainDeployAltAglFt: Double = 700.0
    /// Expected apogee, ft AGL: where Drift Prediction starts the descent
    /// (the drogue opens there).
    var apogeeAglFt: Double = 3000.0

    init(id: UUID = UUID(), name: String, notes: String = "",
         createdAt: Date = Date(), updatedAt: Date = Date()) {
        self.id = id
        self.name = name
        self.notes = notes
        self.createdAt = createdAt
        self.updatedAt = updatedAt
    }

    /// A rocket made from a pre-rockets profile: same id (so the pre-flight
    /// checklist keyed by it carries over), name, notes, dates and recovery.
    init(migrating p: RocketProfile) {
        self.init(id: p.id, name: p.name, notes: p.notes,
                  createdAt: p.createdAt, updatedAt: p.updatedAt)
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
        drogueRateFps = try c.decodeIfPresent(Double.self, forKey: .drogueRateFps) ?? d.drogueRateFps
        mainRateFps = try c.decodeIfPresent(Double.self, forKey: .mainRateFps) ?? d.mainRateFps
        mainDeployAltAglFt = try c.decodeIfPresent(Double.self, forKey: .mainDeployAltAglFt) ?? d.mainDeployAltAglFt
        apogeeAglFt = try c.decodeIfPresent(Double.self, forKey: .apogeeAglFt) ?? d.apogeeAglFt
    }
}

extension RocketProfile {
    /// The key of the pre-flight checklist these settings fly under: their
    /// rocket's (a rocket has one checklist, whichever board is flying).
    var checklistKey: UUID { rocketId ?? id }
}

/// One configuration command's worth of a board's settings: the unit an edit
/// made offline is queued and sent in. Raw names are the names Android's
/// ConfigGroup stores, so a queue written on one platform reads on the other.
/// Flight stabilization keeps "GUIDANCE", the name its queues were first
/// stored under, so a build from either side of the rename reads them.
enum ConfigGroup: String, CaseIterable, Codable {
    case servo = "SERVO"                    // cmd 12
    case pid = "PID"                        // cmd 13
    case servoEnable = "SERVO_ENABLE"       // cmd 14
    case gainSchedule = "GAIN_SCHEDULE"     // cmd 22
    case rollControl = "ROLL_CONTROL"       // cmd 31
    case rollProfile = "ROLL_PROFILE"       // cmd 26
    case flightStabilization = "GUIDANCE"   // cmds 32 + 65
    case finLayout = "FIN_LAYOUT"           // cmd 66
    case camera = "CAMERA"                  // cmd 33
    case imuOrient = "IMU_ORIENT"           // cmd 64
    case imuRate = "IMU_RATE"               // cmd 67
    case gnssLog = "GNSS_LOG"               // cmd 79
    case antennaOffset = "ANTENNA_OFFSET"   // cmd 81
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
        case .pyro: return "Pyro"
        }
    }

    /// Copy this group's fields from `src` into `dst`, leaving every other
    /// field of `dst` alone. The one place the group-to-field mapping lives:
    /// `same` and `changed` are built on it, so a field added here is covered
    /// everywhere.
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

    /// True when `a` and `b` agree on every field of this group.
    func same(_ a: RocketProfile, _ b: RocketProfile) -> Bool {
        var probe = a
        copy(from: b, into: &probe)
        return probe == a
    }

    /// The groups whose fields differ between two versions of a settings set,
    /// in declaration order.
    static func changed(from old: RocketProfile, to new: RocketProfile) -> [ConfigGroup] {
        allCases.filter { !$0.same(old, new) }
    }

    /// The groups named in a stored queue; unknown names are dropped.
    static func parse(_ raw: [String]) -> [ConfigGroup] {
        allCases.filter { raw.contains($0.rawValue) }
    }
}
