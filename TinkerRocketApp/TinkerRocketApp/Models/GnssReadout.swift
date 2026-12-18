//
//  GnssReadout.swift
//  TinkerRocketApp
//
//  What the GNSS page says about the receiver, from telemetry: which receiver
//  the flight computer found, the satellites in its fix, what it tracks and
//  how good the fix's geometry is. The pad survey below it is the 0xD0
//  frame's, worded by PadCalStatus. Kept out of the view so the wording can be
//  tested. Android twin: GnssReadout, word for word.
//

import Foundation

nonisolated enum GnssReadout {

    /// The Receiver section, top to bottom.
    ///   - receiver: the flight computer's receiver name (the fc_identity
    ///     readback), nil or empty when not known.
    static func receiverRows(_ t: TelemetryData, receiver: String?) -> [PadCalStatus.Row] {
        var rows: [PadCalStatus.Row] = []
        if let receiver, !receiver.isEmpty {
            rows.append(.init(label: "Receiver", value: receiver))
        }
        rows.append(.init(label: "In the fix", value: "\(t.num_sats)"))
        // "gt" comes only while there is no fix, so this row shows only then.
        if let tracking = t.gnssTracking {
            rows.append(.init(label: "Tracked", value: tracking.sats > 0
                ? "\(tracking.sats), strongest \(tracking.strongestDbHz) dB-Hz" : "0"))
        }
        // The firmware zeroes the whole GNSS block without a fix, so GDOP is
        // read only with one.
        if t.num_sats > 0, let gdop = t.gdop {
            rows.append(.init(label: "GDOP", value: String(format: "%.1f", gdop)))
        }
        return rows
    }

    /// Under the Receiver section, on a rocket whose 0xD0 frames say it runs
    /// no raw-GNSS filter, so the page has no pad survey to show.
    static let noSurveyText = "This rocket's receiver runs no pad survey."

    // MARK: - Satellites (the 0xD3 records)

    /// The Satellites section's header: "Satellites", and with a record the
    /// ones with a signal: "Satellites · 18 with a signal". A raw receiver
    /// that sends its L5 band gets one section a band, titled by `l1BandTitle`
    /// and `l5BandTitle` instead.
    static func satellitesHeader(_ h: GnssSignalHistory, title: String = satellitesTitle) -> String {
        h.hasReport ? "\(title) · \(h.trackedNow) with a signal" : title
    }

    static let satellitesTitle = "Satellites"
    static let l1BandTitle = "L1 band"
    static let l5BandTitle = "L5 band"

    /// Split into the two bands once the rocket sends its L5 band's records.
    static func showsBands(l5: GnssSignalHistory) -> Bool { l5.hasReport }

    /// In the section before there are bars to draw.
    static func satellitesWaitingText(hasReport: Bool) -> String {
        hasReport ? "No satellite has a signal." : "No satellite report from the rocket yet."
    }

    /// Under the bars once the records stop: they are greyed, and this says
    /// since when. nil while they come.
    static func satellitesStaleText(_ h: GnssSignalHistory, now: TimeInterval) -> String? {
        guard let at = h.latestAt, !h.isLive(now: now) else { return nil }
        return "Last report \(Int((now - at).rounded())) s ago."
    }

    static let satellitesFooter =
        "Each bar is a satellite's C/N0 now, in dB-Hz (full at 55); the faint line behind it is its last minute. "
        + "Beside its name, its angle above the horizon. "
        + "Strongest over the minute first, re-sorted once a minute. The rocket sends these on the ground."

    /// Under the L5 band's bars, when the page shows the two.
    static let bandsFooter = satellitesFooter
        + " The L1 band: GPS, QZSS and GLONASS L1, Galileo E1, BeiDou B1. "
        + "The L5 band: GPS and QZSS L5, Galileo E5a, BeiDou B2a."

    // MARK: - The phone's ionosphere (IonosphereStore), under the rocket's

    static let phoneIonosphereLabel = "On this phone"

    /// The phone's broadcast set: what it sends each rocket it connects to.
    static func phoneIonosphereText(_ held: Klobuchar?) -> String {
        guard let held else { return "none" }
        return "broadcast set of \(PadCalStatus.day(held.gpsDay))"
    }

    /// The Download button shows when the phone's set is not today's.
    static func ionosphereIsStale(_ held: Klobuchar?, todayGpsDay: Int) -> Bool {
        (held?.gpsDay ?? 0) < todayGpsDay
    }

    static let ionosphereDownloadTitle = "Download Ionosphere"
    static let ionosphereDownloadingText = "Downloading the ionosphere…"
    static let ionosphereOfflineText = "No internet: connect to download today's set."

    /// The last Download's result, nil before one.
    static func ionosphereDownloadText(_ outcome: IonosphereDownload?, todayGpsDay: Int) -> String? {
        switch outcome {
        case nil:
            return nil
        case .got(let day)? where day >= todayGpsDay:
            return "Downloaded the set of \(PadCalStatus.day(day)). A connected rocket gets it on its own."
        case .got(let day)?:
            return "Today's file is not posted yet; this phone has the set of \(PadCalStatus.day(day))."
        case .failed?:
            return "The download failed; the phone keeps the set it has."
        }
    }
}
