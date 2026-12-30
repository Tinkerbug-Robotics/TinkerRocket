//
//  CalibrationSync.swift
//  TinkerRocketApp
//
//  Which calibration counts when a phone connects to a board (#2157 T09-S3;
//  Android CalibrationSync; shared cases: calibration_sync.json). The board's
//  own does. It can be newer than any phone's: the board calibrates itself on
//  the pad, and another phone may have run one. So the phone reads first and
//  takes what the board has as its spare copy, and sends that copy only to a
//  board that has none: one that was erased, or had its storage replaced.
//

import Foundation

enum CalibrationSync {
    /// What Settings says about a calibration of the connected board.
    enum Advisory: Equatable {
        case none
        /// Neither the board nor the phone has one.
        case missing
        /// The board had none, and was sent the phone's copy.
        case sent
    }

    /// What the board's answer asks of the phone.
    struct Step<Calibration: Equatable>: Equatable {
        /// The board's record takes this; nil: it stays as it is.
        var keep: Calibration? = nil
        /// The board is sent this.
        var send: Calibration? = nil
        /// nil: what it said before stands.
        var advisory: Advisory? = nil
        /// The board's next status frame is no answer to this question.
        var done: Bool
    }

    /// `saved` is the copy in the record of the board `unitID`, and `sent`
    /// whether it was sent on this connection already. A copy with the offset
    /// the board reports stays as it is, with its date and its rocket.
    static func mag(_ status: MagCalStatus, saved: MagCalData?, sent: Bool, unitID: String,
                    now: Date) -> Step<MagCalData> {
        switch status.subType {
        case .applied:
            let board = MagCalData(status: status, unitID: unitID, at: now)
            let same = saved?.hasOffset(of: board) == true
            return Step(keep: same || !board.isFinite ? nil : board, advisory: sent && same ? nil : Advisory.none,
                        done: true)
        case .idle:
            return none(saved, sent: sent)
        case .sampling, .review, .verifying, .aborted:
            // One is being made: its screen saves it, with the rocket it was
            // made in.
            return Step(done: true)
        }
    }

    /// As `mag`. The board stores the gyro's and the high-g's part each on its
    /// own, and one frame reports both: a part that it has not stored reads as
    /// zeros there, so zeros are filled in from the phone's copy.
    static func gyro(_ status: SensorCalStatus, saved: SensorCalData?, sent: Bool, unitID: String,
                     now: Date) -> Step<SensorCalData> {
        guard status.valid else { return none(saved, sent: sent) }
        var whole = SensorCalData(status: status, unitID: unitID, at: now)
        var fills = false
        if let saved, !whole.hasGyro, saved.hasGyro {
            (whole.gyroX, whole.gyroY, whole.gyroZ) = (saved.gyroX, saved.gyroY, saved.gyroZ)
            fills = true
        }
        if let saved, !whole.hasHighG, saved.hasHighG {
            (whole.hgX, whole.hgY, whole.hgZ) = (saved.hgX, saved.hgY, saved.hgZ)
            fills = true
        }
        guard whole.isFinite else { return Step(advisory: Advisory.none, done: true) }
        var dated = whole
        if let saved { dated.calibratedAt = saved.calibratedAt }
        let same = dated == saved
        return Step(keep: same ? nil : whole, send: fills && !sent ? whole : nil,
                    advisory: sent && same && !fills ? nil : Advisory.none, done: !fills)
    }

    /// The board has none.
    private static func none<Calibration: Equatable>(_ saved: Calibration?, sent: Bool) -> Step<Calibration> {
        // The answer to a read that was asked before the copy went out.
        if sent { return Step(done: false) }
        guard let saved else { return Step(advisory: .missing, done: true) }
        return Step(send: saved, advisory: .sent, done: false)
    }

    /// As the screens call the two.
    enum Kind: String {
        case magnetometer, gyro
    }

    /// The line in Settings, or nil.
    static func text(_ kind: Kind, _ advisory: Advisory) -> String? {
        switch advisory {
        case .none: return nil
        case .missing: return "No \(kind.rawValue) calibration saved. Run calibration in Settings."
        case .sent: return "This board had no \(kind.rawValue) calibration. The one saved on this phone was sent."
        }
    }
}

extension MagCalData {
    /// Snapshot a cal status frame into a savable cal, tagged with the board it
    /// was captured on. The rocket it was made in is not known from that.
    init(status: MagCalStatus, unitID: String, at date: Date = Date()) {
        self.init(offsetX: status.offsetX,
                  offsetY: status.offsetY,
                  offsetZ: status.offsetZ,
                  fieldR_uT: status.fieldR_uT,
                  residualUT: status.residualUT,
                  calibratedOnUnitID: unitID,
                  calibratedAt: date)
    }

    func hasOffset(of other: MagCalData) -> Bool {
        (offsetX, offsetY, offsetZ) == (other.offsetX, other.offsetY, other.offsetZ)
    }

    /// No file can hold a number that is not.
    var isFinite: Bool { fieldR_uT.isFinite && residualUT.isFinite }
}

extension SensorCalData {
    /// Snapshot a sensor cal readback into a savable cal, tagged with the board
    /// it was captured on.
    init(status: SensorCalStatus, unitID: String, at date: Date = Date()) {
        self.init(gyroX: status.gyroX,
                  gyroY: status.gyroY,
                  gyroZ: status.gyroZ,
                  hgX: status.hgX,
                  hgY: status.hgY,
                  hgZ: status.hgZ,
                  calibratedOnUnitID: unitID,
                  calibratedAt: date)
    }

    /// A part a board has not stored comes from it as zeros.
    var hasGyro: Bool { gyroX != 0 || gyroY != 0 || gyroZ != 0 }
    var hasHighG: Bool { hgX != 0 || hgY != 0 || hgZ != 0 }

    var isFinite: Bool { hgX.isFinite && hgY.isFinite && hgZ.isFinite }
}
