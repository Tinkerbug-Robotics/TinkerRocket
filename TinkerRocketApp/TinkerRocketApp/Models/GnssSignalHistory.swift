//
//  GnssSignalHistory.swift
//  TinkerRocketApp
//
//  The last minute of the rocket's per-satellite records (GnssSatReport, 0xD3,
//  about one a second on the ground): each satellite's C/N0 now and its trace
//  over the window, for the GNSS page's bars. A satellite that leaves the
//  record reads 0 from then on, so its trace shows the drop; it leaves the
//  page once its window holds no signal. Times are the phone's (seconds, any
//  epoch), so tests can feed their own. Android twin: GnssSignalHistory.
//

import Foundation

nonisolated struct GnssSignalHistory: Equatable {

    /// The trace's span, seconds.
    static let window: TimeInterval = 60
    /// No record for this long: the bars are not live (the link dropped, the
    /// rocket launched, or its firmware sends none).
    static let staleAfter: TimeInterval = 5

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
        /// Oldest first, inside the window.
        let trace: [Sample]
    }

    private struct Track: Equatable {
        let label: String
        let constellation: GnssConstellation?
        let svId: UInt8
        var cno: Int
        var usedInFix: Bool
        var samples: [Sample]
    }

    private var tracks: [String: Track] = [:]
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
                                               cno: 0, usedInFix: false, samples: [])
            track.cno = s.cnoDbHz
            track.usedInFix = s.usedInFix
            track.samples.append(Sample(t: t, cno: s.cnoDbHz))
            tracks[s.key] = track
        }
        // Gone from this record: 0 from here, so the trace shows the drop
        for key in tracks.keys where !seen.contains(key) {
            tracks[key]?.cno = 0
            tracks[key]?.usedInFix = false
            tracks[key]?.samples.append(Sample(t: t, cno: 0))
        }
        // The window, and a satellite with no signal left in it goes
        let oldest = t - Self.window
        for key in Array(tracks.keys) {
            tracks[key]?.samples.removeAll { $0.t < oldest }
            if tracks[key]?.samples.contains(where: { $0.cno > 0 }) != true {
                tracks.removeValue(forKey: key)
            }
        }
    }

    /// Strongest first; equal ones by constellation, then number.
    var rows: [Row] {
        tracks.map { key, tr in
            Row(id: key, label: tr.label, constellation: tr.constellation, cno: tr.cno,
                usedInFix: tr.usedInFix, trace: tr.samples)
        }
        .sorted { a, b in
            if a.cno != b.cno { return a.cno > b.cno }
            let ao = a.constellation?.order ?? Int.max, bo = b.constellation?.order ?? Int.max
            if ao != bo { return ao < bo }
            return a.label < b.label
        }
    }

    /// The constellations on the page, in its fixed order: the legend.
    var constellations: [GnssConstellation] {
        Array(Set(tracks.values.compactMap(\.constellation))).sorted()
    }

    /// The satellites with a signal in the latest record.
    var trackedNow: Int { tracks.values.filter { $0.cno > 0 }.count }
}
