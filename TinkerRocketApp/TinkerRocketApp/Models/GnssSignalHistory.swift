//
//  GnssSignalHistory.swift
//  TinkerRocketApp
//
//  The last minute of the rocket's per-satellite records (GnssSatReport, 0xD3,
//  about one a second on the ground): each satellite's C/N0 now and its trace
//  over the window, for the GNSS page's bars. A satellite that leaves the
//  record reads 0 from then on, so its trace shows the drop.
//
//  THE ORDER HOLDS FOR A MINUTE. Re-sorted on every record, the bars traded
//  places each second as C/N0 wandered by a dB-Hz. So the rows are ranked
//  once a minute, strongest over the window first; in between a newly
//  tracked satellite joins at the bottom and a lost one keeps its row, and
//  only the next ranking drops a satellite whose window holds no signal.
//
//  Times are the phone's (seconds, any epoch), so tests can feed their own.
//  Android twin: GnssSignalHistory.
//

import Foundation

nonisolated struct GnssSignalHistory: Equatable {

    /// The trace's span, seconds.
    static let window: TimeInterval = 60
    /// No record for this long: the bars are not live (the link dropped, the
    /// rocket launched, or its firmware sends none).
    static let staleAfter: TimeInterval = 5
    /// How long the rows' order holds between rankings.
    static let reorderEvery: TimeInterval = 60

    struct Sample: Equatable {
        let t: TimeInterval
        let cno: Int
    }

    struct Row: Equatable, Identifiable {
        let id: String
        let label: String
        let constellation: GnssConstellation?
        /// Its C/N0 in the latest record, dB-Hz; 0 when it is no longer in it.
        let cno: Int
        let usedInFix: Bool
        /// Its angle above the horizon, degrees, as the latest record that
        /// placed it gave it; nil until one has (a raw receiver's satellite
        /// before its ephemeris or a receiver position).
        let elevationDeg: Int?
        /// Oldest first, inside the window.
        let trace: [Sample]
    }

    private struct Track: Equatable {
        let label: String
        let constellation: GnssConstellation?
        let svId: UInt8
        var cno: Int
        var usedInFix: Bool
        var elevationDeg: Int?
        var samples: [Sample]
    }

    private var tracks: [String: Track] = [:]
    /// The rows' keys in the order shown, and when it was last ranked.
    private var order: [String] = []
    private var rankedAt: TimeInterval?
    private(set) var latestAt: TimeInterval?
    /// The latest record's satellites in the receiver's table, tracked or not.
    private(set) var latestNumSvs: Int = 0

    var hasReport: Bool { latestAt != nil }

    func isLive(now: TimeInterval) -> Bool {
        guard let at = latestAt else { return false }
        return now - at <= Self.staleAfter
    }

    mutating func add(_ report: GnssSatReport, at t: TimeInterval) {
        latestAt = t
        latestNumSvs = report.numSvs
        var seen = Set<String>()
        for s in report.sats {
            seen.insert(s.key)
            var track = tracks[s.key] ?? Track(label: s.label, constellation: s.constellation, svId: s.svId,
                                               cno: 0, usedInFix: false, elevationDeg: nil, samples: [])
            track.cno = s.cnoDbHz
            track.usedInFix = s.usedInFix
            if let e = s.elevationDeg { track.elevationDeg = e }   // an unplaced record keeps the last place
            track.samples.append(Sample(t: t, cno: s.cnoDbHz))
            tracks[s.key] = track
        }
        // Gone from this record: 0 from here, so the trace shows the drop
        for key in tracks.keys where !seen.contains(key) {
            tracks[key]?.cno = 0
            tracks[key]?.usedInFix = false
            tracks[key]?.samples.append(Sample(t: t, cno: 0))
        }
        // The window
        let oldest = t - Self.window
        for key in Array(tracks.keys) {
            tracks[key]?.samples.removeAll { $0.t < oldest }
        }
        if let at = rankedAt, t - at < Self.reorderEvery {
            // Held: a newcomer joins at the bottom, the strongest of several first
            let placed = Set(order)
            order += ranked(tracks.keys.filter { !placed.contains($0) })
        } else {
            // Ranked: a satellite with no signal left in its window goes
            for key in Array(tracks.keys) where tracks[key]?.samples.contains(where: { $0.cno > 0 }) != true {
                tracks.removeValue(forKey: key)
            }
            order = ranked(Array(tracks.keys))
            rankedAt = t
        }
    }

    /// Strongest over the window first (its mean C/N0, the drops' zeros
    /// counted); equal ones by constellation, then number.
    private func ranked(_ keys: [String]) -> [String] {
        // Plain typed steps: CI's older compiler times out on a closure chain here
        var scored: [(key: String, mean: Double, order: Int, label: String)] = []
        for key in keys {
            guard let tr = tracks[key] else { continue }
            var sum: Int = 0
            for sample in tr.samples { sum += sample.cno }
            let mean: Double = tr.samples.isEmpty ? 0 : Double(sum) / Double(tr.samples.count)
            let order: Int = tr.constellation?.order ?? Int.max
            scored.append((key: key, mean: mean, order: order, label: tr.label))
        }
        scored.sort { a, b in
            if a.mean != b.mean { return a.mean > b.mean }
            if a.order != b.order { return a.order < b.order }
            return a.label < b.label
        }
        return scored.map { $0.key }
    }

    /// In the held order (see the file's header).
    var rows: [Row] {
        order.compactMap { key in
            tracks[key].map { tr in
                Row(id: key, label: tr.label, constellation: tr.constellation, cno: tr.cno,
                    usedInFix: tr.usedInFix, elevationDeg: tr.elevationDeg, trace: tr.samples)
            }
        }
    }

    /// The constellations on the page, in its fixed order: the legend.
    var constellations: [GnssConstellation] {
        Array(Set(tracks.values.compactMap(\.constellation))).sorted()
    }

    /// The satellites with a signal in the latest record.
    var trackedNow: Int { tracks.values.filter { $0.cno > 0 }.count }
}
