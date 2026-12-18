//
//  GnssSatReport.swift
//  TinkerRocketApp
//
//  The flight computer's per-satellite record (GNSSSatData, GNSS_SAT_MSG) as
//  the out computer forwards it on file_ops behind 0xD3, at most once a
//  second: the header, then only the entries with a signal, as many as one
//  notification holds (RocketComputerTypes.h gnssSatForApp). A u-blox fills
//  it from NAV-SAT; the PX1105R, the mosaic-G5 and the gnss-sdr-dev board from
//  their raw epochs, on the ground only (gnss_sat_from_raw.h). The GNSS page
//  draws it (GnssSignalHistory, GnssSignalBars).
//
//  Wire (10 + 6 n bytes, little-endian, packed):
//    [0..3]  u32 time_us      FC clock
//    [4..7]  u32 itow_ms      GPS time of week of the epoch
//    [8]     u8  num_svs      entries in the receiver's table
//    [9]     u8  num_blocks   n, the entries that follow
//    then n of:
//    [0] u8 gnss_id  (UBX: 0 GPS, 1 SBAS, 2 Galileo, 3 BeiDou, 5 QZSS, 6 GLONASS, 7 NavIC)
//    [1] u8 sv_id    [2] u8 cno_dbhz
//    [3] i8 elev_deg (-128: not known)   [4] u8 azim_2deg (255: not known)
//    [5] u8 flags    (GNSS_SAT_F_*: bit 0 used in the fix, bit 6 ephemeris)
//  Android twin: GnssSatReport (core/protocol).
//

import Foundation

/// A constellation by its UBX gnssId, in the order the GNSS page colours
/// and lists them.
nonisolated enum GnssConstellation: UInt8, CaseIterable, Comparable {
    case gps = 0
    case galileo = 2
    case beidou = 3
    case glonass = 6
    case qzss = 5
    case sbas = 1
    case navic = 7

    /// The page's order: the colour slots, fixed (never by rank).
    var order: Int { Self.allCases.firstIndex(of: self) ?? 0 }

    static func < (a: Self, b: Self) -> Bool { a.order < b.order }

    /// RINEX's letter, as a satellite's label starts: "G12".
    var letter: String {
        switch self {
        case .gps: return "G"
        case .galileo: return "E"
        case .beidou: return "C"
        case .glonass: return "R"
        case .qzss: return "J"
        case .sbas: return "S"
        case .navic: return "I"
        }
    }

    var name: String {
        switch self {
        case .gps: return "GPS"
        case .galileo: return "Galileo"
        case .beidou: return "BeiDou"
        case .glonass: return "GLONASS"
        case .qzss: return "QZSS"
        case .sbas: return "SBAS"
        case .navic: return "NavIC"
        }
    }
}

nonisolated struct GnssSatReport: Equatable {

    static let marker: UInt8 = 0xD3
    /// A raw receiver's L5-band record (GNSS_SAT_L5_MSG), the same layout;
    /// behind 0xD3 then is its L1 band.
    static let l5Marker: UInt8 = 0xD4
    static let headerLength = 10
    static let entryLength = 6
    static let maxEntries = 32

    // GNSS_SAT_F_* bits the page reads.
    static let flagUsed: UInt8 = 0x01
    static let flagEphemeris: UInt8 = 0x40

    struct Sat: Equatable {
        let gnssId: UInt8
        let svId: UInt8
        let cnoDbHz: Int
        /// nil where the record could not say (GNSS_SAT_ELEV_UNKNOWN).
        let elevationDeg: Int?
        /// Degrees, 0-358; nil where the record could not say.
        let azimuthDeg: Int?
        let flags: UInt8

        var constellation: GnssConstellation? { GnssConstellation(rawValue: gnssId) }
        /// "G12", "E07"; "?05" for a constellation this app does not know.
        var label: String { (constellation?.letter ?? "?") + String(format: "%02d", svId) }
        /// One satellite, whatever the app knows of its constellation.
        var key: String { "\(gnssId):\(svId)" }
        var usedInFix: Bool { flags & GnssSatReport.flagUsed != 0 }
    }

    let timeUs: UInt32
    let itowMs: UInt32
    /// The receiver's table, searched-for satellites included.
    let numSvs: Int
    let sats: [Sat]

    /// The payload after the 0xD3 marker; nil when it is not a whole record.
    static func decode(_ p: [UInt8]) -> GnssSatReport? {
        guard p.count >= headerLength else { return nil }
        let n = Int(p[9])
        guard n <= maxEntries, p.count >= headerLength + n * entryLength else { return nil }
        func u32(_ o: Int) -> UInt32 {
            UInt32(p[o]) | UInt32(p[o + 1]) << 8 | UInt32(p[o + 2]) << 16 | UInt32(p[o + 3]) << 24
        }
        var sats: [Sat] = []
        sats.reserveCapacity(n)
        for i in 0..<n {
            let o = headerLength + i * entryLength
            let elev = Int8(bitPattern: p[o + 3])
            sats.append(Sat(gnssId: p[o], svId: p[o + 1], cnoDbHz: Int(p[o + 2]),
                            elevationDeg: elev == Int8.min ? nil : Int(elev),
                            azimuthDeg: p[o + 4] == 0xFF ? nil : Int(p[o + 4]) * 2,
                            flags: p[o + 5]))
        }
        return GnssSatReport(timeUs: u32(0), itowMs: u32(4), numSvs: Int(p[8]), sats: sats)
    }
}
