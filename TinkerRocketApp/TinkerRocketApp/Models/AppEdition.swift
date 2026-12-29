//
//  AppEdition.swift
//  TinkerRocketApp
//
//  Which app this build is, and what it shows for the rocket it talks to.
//  Android twin: AppEdition.kt — keep the two in step.
//
//  One codebase, two editions (docs/app-editions.md):
//
//    store  The App Store app, TinkerbugRobotics.TinkerRocket, "Tinker Rocket".
//           Supports the Beetle only, the first flight computer
//           released. Built by the Store configuration (the "TinkerRocketApp
//           Store" scheme), which sets TR_STORE.
//    dev    Every board. Debug and Release, TinkerbugRobotics.TinkerRocketApp,
//           "Tinker Rocket Dev": the app already on the bench phones, so its
//           flights and settings stay where they are.
//
//  A feature here follows what the BOARD has, not just the edition. The board
//  files say it: board_m2.h has "no servos -- no fin control" and no camera
//  channel; board_v10.h has three servo outputs and a GoPro/RunCam port. So the
//  dev edition hides the fin and camera screens too while a Beetle is the
//  rocket in front of it, and shows them when it cannot tell.
//
//  Every rule is a pure function of (edition, board) so the store's rules are
//  unit-tested from the dev build the tests run in.
//

import Foundation

nonisolated enum AppEdition: Equatable {
    case store
    case dev

    static let current: AppEdition = {
        #if TR_STORE
        return .store
        #else
        return .dev
        #endif
    }()
}

/// The family a board revision names, from its letter
/// (board_identity::revCodeToString): "M2", "M2 (asserted)", "M3", "V10".
nonisolated enum BoardFamily: Equatable {
    /// The M family: the Beetle (M2 = Beetle V2, M3 = Beetle V3).
    case beetle
    /// The V family: the Mantis (V10, V11) and the V boards before it (V9).
    case mantis

    /// What the app calls such a board, in both editions.
    var displayName: String {
        switch self {
        case .beetle: return "Beetle"
        case .mantis: return "Mantis"
        }
    }

    /// nil when the text names no family this app knows: empty, unprovisioned,
    /// or a letter without a revision number after it.
    init?(revision: String?) {
        guard let r = revision?.trimmingCharacters(in: .whitespaces).uppercased(),
              let letter = r.first,
              r.dropFirst().first?.isNumber == true
        else { return nil }
        switch letter {
        case "M": self = .beetle
        case "V": self = .mantis
        default: return nil
        }
    }

    /// The rocket's family from everything the link says about it, best
    /// source first: what each board was PROVISIONED as (#773 step 2), then
    /// the board its running firmware was built for — every board provisioned
    /// before #773 reports no revision, so that fallback is the ordinary case.
    static func of(fcBoard: String?, ocBoard: String?,
                   fcFirmware: String?, ocFirmware: String?) -> BoardFamily? {
        BoardFamily(revision: fcBoard)
            ?? BoardFamily(revision: ocBoard)
            ?? BoardFamily(revision: fcFirmware.flatMap(EspImage.boardSuffix(of:)))
            ?? BoardFamily(revision: ocFirmware.flatMap(EspImage.boardSuffix(of:)))
    }
}

/// What this build shows for the rocket in front of it.
nonisolated struct AppFeatures: Equatable {
    let edition: AppEdition
    /// nil: nothing connected, a base station relay, or a board that has not
    /// said what it is.
    let board: BoardFamily?

    init(edition: AppEdition = .current, board: BoardFamily?) {
        self.edition = edition
        self.board = board
    }

    /// For a rocket's settings, opened from its page: the Beetle's when it has
    /// boards and all are Beetles, by what they last reported, otherwise an
    /// unknown board's.
    init(edition: AppEdition = .current, families: [BoardFamily?]) {
        let allBeetles = !families.isEmpty && families.allSatisfy { $0 == .beetle }
        self.init(edition: edition, board: allBeetles ? .beetle : nil)
    }

    /// The fin servos and everything that only reaches the fins through them:
    /// Settings' Control tab (servo control, PID gains, servo calibration,
    /// control mode, roll control, flight stabilization, fin layout), Servo Test, Ground
    /// Test and Drift Cast's "Send to Unit" (an aim point flight stabilization flies).
    /// The Beetle has no servo outputs.
    var finControl: Bool {
        switch edition {
        case .store: return false
        case .dev:   return board != .beetle
        }
    }

    /// The camera (GoPro / RunCam): Settings' Camera tab, the Start Camera
    /// control, the Status card's Camera badge, the camera in the rocket's
    /// summary line, and the pre-flight "camera recording" check.
    /// The Beetle has no camera port.
    var camera: Bool {
        switch edition {
        case .store: return false
        case .dev:   return board != .beetle
        }
    }

    /// The dashboard's Rail Current card: the camera and servo load currents
    /// (user 2026-11-30). A board with neither a camera nor fin servos (the
    /// Beetle) has nothing on those rails.
    var railCurrent: Bool { camera || finControl }

    /// Settings' GNSS Antenna Offset. The Beetle's patch antenna is part of the
    /// board, so its flight computer always flies the offset measured on the
    /// layout (firmware board_m2.h) and has no setting.
    var antennaOffsetSetting: Bool {
        switch edition {
        case .store: return false
        case .dev:   return board != .beetle
        }
    }

    /// The GNSS board (gnss-sdr-dev, on the flight computer's J1): its IMU's
    /// mounting and accelerometer calibration on the six-face screen, and the
    /// commands that run it. A development board only: the Beetle carries its
    /// own receiver (the PX100) and has no place for one (user 2026-12-20).
    var gnssBoard: Bool {
        switch edition {
        case .store: return false
        case .dev:   return board != .beetle
        }
    }

    /// The columns of a flight's CSV that its chart doesn't offer: what fin
    /// control was told to do, and the navigation filter's own counters, which
    /// are for development. `board` is the flight's own (CachedFlight.boardFamily),
    /// whatever is connected.
    var hiddenChartColumns: Set<String> {
        finControl ? [] : [
            "Roll Command (deg)",
            "FC Flight Stabilization Enabled",
            "FC Guidance Enabled",      // before the rename to flight stabilization
            "EKF Ticks",
            "EKF Shock Gate Trips",
        ]
    }

    /// The groups the settings screen shows.
    var shownGroups: Set<ConfigGroup> {
        Set(ConfigGroup.allCases.filter { group in
            switch group {
            case .servo, .pid, .servoEnable, .gainSchedule, .rollControl, .rollProfile, .flightStabilization, .finLayout:
                return finControl
            case .camera: return camera
            case .antennaOffset: return antennaOffsetSetting
            case .imuOrient, .imuRate, .gnssLog, .battery, .pyro: return true
            }
        })
    }

    /// The picture of the board's axes, on the six-face screen and in IMU
    /// Mounting's manual mode (BoardAxesView). It is a picture of
    /// the Beetle, so it shows where the board is one: always in the store
    /// edition, and in the dev edition while a Beetle is connected. Any other
    /// board gets the axes in a line of text.
    var beetleAxesDiagram: Bool {
        switch edition {
        case .store: return true
        case .dev:   return board == .beetle
        }
    }

    /// Whether this edition supports the rocket at all. The store edition
    /// supports the Beetle only; an unknown board gets the benefit of the
    /// doubt, because a Beetle reads as unknown until its identity arrives.
    var boardSupported: Bool {
        guard edition == .store, let board else { return true }
        return board == .beetle
    }

    /// Whether to offer a release image in the firmware catalog. The store
    /// edition offers rocket images for the Beetle only (plus images built
    /// for every board, which carry no board suffix). Neither edition leaves
    /// out a base station's; FirmwareCatalog.forUnit picks those by board.
    static func offersFirmware(_ image: FirmwareImage,
                               edition: AppEdition = .current) -> Bool {
        guard edition == .store, image.project != EspImage.projectBS,
              let board = image.board
        else { return true }
        return BoardFamily(revision: board) == .beetle
    }
}

extension BLEDevice {
    /// The rocket's board family, from what this link has heard, else from the
    /// board's record in My Devices. nil on a base station: its own firmware
    /// carries a board suffix too ("-v5" on a Tinker-Base V2), which names a
    /// base-station board, not a rocket's.
    var boardFamily: BoardFamily? {
        guard !isBaseStation else { return nil }
        return BoardFamily.of(fcBoard: fcBoardRev, ocBoard: ocBoardRev,
                              fcFirmware: fcFirmwareVersion, ocFirmware: firmwareVersion)
            ?? fleet?.knownDevices.device(for: unitID)?.boardFamily
    }

    /// What this build shows for this rocket.
    var features: AppFeatures { AppFeatures(board: boardFamily) }
}
