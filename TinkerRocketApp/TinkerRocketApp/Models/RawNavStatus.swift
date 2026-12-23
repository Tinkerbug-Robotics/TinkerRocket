//
//  RawNavStatus.swift
//  TinkerRocketApp
//
//  How GNSS feeds the raw-GNSS filter's state: the flight computer's
//  RawNavStatusData (RAW_NAV_STATUS_MSG), once a second on the ground, which
//  the out computer forwards on file_ops behind 0xD5. The GNSS page's
//  Navigation Filter section (GnssReadout.navFilterRows). Wire layout mirrors
//  RawNavStatusData in RocketComputerTypes.h -- keep both in sync.
//  Android twin: RawNavStatus (core/protocol).
//
//  Wire (20 bytes, little-endian, packed):
//    [0..3]   u32 time_us         the filter's time
//    [4]      u8  flags           RNS_*: bit 0 running, 1 an epoch applied in
//                                 the last 2 s, 2 the heading not yet set
//    [5]      u8  used_pr         the last epoch's pseudoranges fused
//    [6]      u8  rejected_pr       and refused
//    [7]      u8  used_rr         its range rates (Dopplers) fused
//    [8]      u8  rejected_rr       and refused
//    [9]      u8  reserved
//    [10..11] u16 pos_sigma_cm    3-D position 1-sigma
//    [12..13] u16 vel_sigma_mmps  3-D velocity 1-sigma
//    [14..15] u16 hdg_sigma_cdeg  heading 1-sigma
//    [16..17] u16 pr_resid_cm     RMS of the fused pseudoranges' innovations (0xFFFF: none)
//    [18..19] u16 rr_resid_mmps   and of the fused range rates' (0xFFFF: none)
//

import Foundation

nonisolated struct RawNavStatus: Equatable {

    static let marker: UInt8 = 0xD5
    static let payloadLength = 20

    static let flagRunning: UInt8 = 0x01
    static let flagAided: UInt8 = 0x02
    static let flagHeadingUnset: UInt8 = 0x04
    static let noResidual: UInt16 = 0xFFFF

    let timeUs: UInt32
    let flags: UInt8
    let usedRanges: Int
    let refusedRanges: Int
    let usedDopplers: Int
    let refusedDopplers: Int
    /// Metres, m/s and degrees, 1-sigma.
    let positionSigmaM: Double
    let velocitySigmaMps: Double
    let headingSigmaDeg: Double
    /// nil when the epoch fused none of that kind.
    let rangeResidualM: Double?
    let dopplerResidualMps: Double?

    var running: Bool { flags & Self.flagRunning != 0 }
    var aided: Bool { flags & Self.flagAided != 0 }
    var headingUnset: Bool { flags & Self.flagHeadingUnset != 0 }

    /// The payload after the 0xD5 marker; nil when it is short.
    static func decode(_ p: [UInt8]) -> RawNavStatus? {
        guard p.count >= payloadLength else { return nil }
        func u16(_ o: Int) -> UInt16 { UInt16(p[o]) | UInt16(p[o + 1]) << 8 }
        func u32(_ o: Int) -> UInt32 {
            UInt32(p[o]) | UInt32(p[o + 1]) << 8 | UInt32(p[o + 2]) << 16 | UInt32(p[o + 3]) << 24
        }
        let pr = u16(16), rr = u16(18)
        return RawNavStatus(
            timeUs: u32(0), flags: p[4],
            usedRanges: Int(p[5]), refusedRanges: Int(p[6]),
            usedDopplers: Int(p[7]), refusedDopplers: Int(p[8]),
            positionSigmaM: Double(u16(10)) / 100.0,
            velocitySigmaMps: Double(u16(12)) / 1000.0,
            headingSigmaDeg: Double(u16(14)) / 100.0,
            rangeResidualM: pr == noResidual ? nil : Double(pr) / 100.0,
            dopplerResidualMps: rr == noResidual ? nil : Double(rr) / 1000.0)
    }
}
