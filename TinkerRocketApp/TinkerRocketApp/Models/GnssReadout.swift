//
//  GnssReadout.swift
//  TinkerRocketApp
//
//  What the GNSS page says about the receiver, from telemetry: which receiver
//  the flight computer found, what it tracks before its first fix and how
//  good the fix's geometry is (no count of the satellites in the receiver's
//  own fix: on a raw receiver that fix is not what the rocket navigates on,
//  user 2026-12-20); the satellites' headers; and the
//  Navigation Filter section, from the 0xD5 frame (RawNavStatus): how GNSS
//  feeds the raw-GNSS filter's state; and the Ionosphere section, from the
//  0xD0 frame and the phone's set. Kept out of the view
//  so the wording can be tested. Android twin: GnssReadout, word for word.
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
    /// no raw-GNSS filter, so the page has no Navigation Filter section.
    static let noSurveyText = "This rocket's receiver runs no raw-GNSS filter."

    // MARK: - Navigation Filter (the 0xD5 frame)

    static let navFilterTitle = "Navigation Filter"

    /// What GNSS does to the raw-GNSS filter's state (user 2026-12-20): the
    /// last epoch's ranges and Dopplers, fused and refused, and how well they
    /// agreed with the state; the position, velocity and heading 1-sigmas
    /// GNSS holds it to. Without an epoch in the last 2 s the epoch's rows
    /// say so instead of showing an old one's numbers.
    static func navFilterRows(_ s: RawNavStatus) -> [PadCalStatus.Row] {
        guard s.running else { return [.init(label: "Filter", value: "not running")] }
        var rows: [PadCalStatus.Row] = []
        if s.aided {
            rows.append(.init(label: "Ranges", value: countText(s.usedRanges, s.refusedRanges)))
            rows.append(.init(label: "Dopplers", value: countText(s.usedDopplers, s.refusedDopplers)))
            rows.append(.init(label: "Range residual RMS",
                              value: s.rangeResidualM.map { String(format: "%.2f m", $0) } ?? "none fused"))
            rows.append(.init(label: "Doppler residual RMS",
                              value: s.dopplerResidualMps.map { String(format: "%.3f m/s", $0) } ?? "none fused"))
        } else {
            rows.append(.init(label: "GNSS", value: "no epoch in the last 2 s"))
        }
        rows.append(.init(label: "Position", value: String(format: "±%.2f m", s.positionSigmaM)))
        rows.append(.init(label: "Velocity", value: String(format: "±%.3f m/s", s.velocitySigmaMps)))
        rows.append(.init(label: "Heading", value: s.headingUnset
            ? "not set yet" : String(format: "±%.1f°", s.headingSigmaDeg)))
        return rows
    }

    /// "14 fused, 2 refused"; "14 fused" with none refused.
    static func countText(_ used: Int, _ refused: Int) -> String {
        refused > 0 ? "\(used) fused, \(refused) refused" : "\(used) fused"
    }

    static let navFilterFooter =
        "From the last GNSS epoch: the measurements the filter fused, the ones it refused as outliers, "
        + "and how far the fused ones were from what it expected. ± is the filter's 1-sigma."

    // MARK: - Satellites (the 0xD3 records)

    /// The Satellites section's header: "Satellites", and with a record the
    /// ones with a signal: "Satellites: 18". A raw receiver that sends its L5
    /// band gets one section a band, titled by `l1BandTitle` and
    /// `l5BandTitle` instead: "L1 Band: 19 Satellites".
    static func satellitesHeader(_ h: GnssSignalHistory, title: String = satellitesTitle) -> String {
        guard h.hasReport else { return title }
        let n = h.trackedNow
        if title == satellitesTitle { return "\(title): \(n)" }
        return "\(title): \(n) " + (n == 1 ? "Satellite" : "Satellites")
    }

    static let satellitesTitle = "Satellites"
    static let l1BandTitle = "L1 Band"
    static let l5BandTitle = "L5 Band"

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

    /// Under the bars: the last section's, when the page shows the two bands.
    static let satellitesFooter = "Bar: C/N0 now, in dB-Hz. Line trace: the last minute of C/N0 history."

    // MARK: - Ionosphere (its own section: the rocket's sets and the phone's)

    static let ionosphereTitle = "Ionosphere"

    /// The section's rows: what the rocket's raw-GNSS filter uses, the set
    /// the rocket stores (the one a phone sent), and this phone's.
    static func ionosphereRows(_ s: PadCalStatus, phone: Klobuchar?) -> [PadCalStatus.Row] {
        [
            .init(label: "Rocket uses", value: s.ionosphereText),
            .init(label: "Rocket stores", value: setText(s.ionoGpsDay > 0 ? Int(s.ionoGpsDay) : nil)),
            .init(label: phoneIonosphereLabel, value: phoneIonosphereText(phone)),
        ]
    }

    static let phoneIonosphereLabel = "This phone has"

    /// The phone's set: what it sends each rocket it connects to.
    static func phoneIonosphereText(_ held: Klobuchar?) -> String {
        setText(held?.gpsDay)
    }

    /// A set by its navigation file's date, or "none".
    static func setText(_ gpsDay: Int?) -> String {
        guard let gpsDay else { return "none" }
        return "set of \(PadCalStatus.day(gpsDay))"
    }

    /// What the set is and where it comes from, under the section: one line.
    static let ionosphereFooter =
        "The eight numbers GPS broadcasts for the ionosphere: the receiver decodes them, "
        + "or this phone downloads them from NOAA and sends them."

    /// Whether the phone's set is from before today: offline, the section
    /// then says it cannot get today's. The Download button shows whenever
    /// the phone is online.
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
