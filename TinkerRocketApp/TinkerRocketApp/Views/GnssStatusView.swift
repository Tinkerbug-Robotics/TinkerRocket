//
//  GnssStatusView.swift
//  TinkerRocketApp
//
//  The GNSS page, opened by tapping the GNSS bar on the dashboard's Signal
//  card on a direct link. Its sections:
//    - Receiver: from telemetry (GnssReadout);
//    - Satellites: each one's C/N0 now and over the last minute, from the
//      0xD3 records (GnssSignalHistory, GnssSignalBars), once one has come;
//    - Pad Survey: the 0xD0 frame's GNSS block, shown only on a board that
//      runs the raw-GNSS filter;
//    - Ionosphere: on the same boards, the set the rocket's filter uses, the
//      one it stores and the phone's, with a Download button whenever the
//      phone is online.
//
//  The survey used to sit under the gyro calibration (PadCalibrationView),
//  because the two share the 0xD0 frame and a pad calibration once restarted
//  the survey. Since 2026-12-05 it is a rolling 2-minute window that nothing
//  restarts (pad_average.h), so it has a page of its own. The rocket sends
//  0xD0 once a second on the ground whether or not anything is calibrating,
//  so this page is live.
//
//  Android twin: GnssScreen.
//

import SwiftUI

struct GnssStatusView: View {
    @ObservedObject var device: BLEDevice
    @ObservedObject private var ionosphere: IonosphereStore = .shared
    @ObservedObject private var network = NetworkMonitor.shared

    var body: some View {
        Form {
            Section {
                ForEach(GnssReadout.receiverRows(device.telemetry, receiver: device.fcGnss)) { row in
                    LabeledContent(row.label, value: row.value)
                }
            } header: {
                Text("Receiver")
            } footer: {
                if let s = device.padCalStatus, !s.runsRawGnss {
                    Text(GnssReadout.noSurveyText)
                }
            }
            if GnssReadout.showsBands(l5: device.gnssSignalsL5) {
                satellitesSection(device.gnssSignals, title: GnssReadout.l1BandTitle, footer: nil)
                satellitesSection(device.gnssSignalsL5, title: GnssReadout.l5BandTitle,
                                  footer: GnssReadout.satellitesFooter)
            } else {
                satellitesSection(device.gnssSignals, title: GnssReadout.satellitesTitle,
                                  footer: GnssReadout.satellitesFooter)
            }
            if let n = device.rawNavStatus {
                navFilterSection(n, padMismatch: device.padCalStatus?.padMismatch == true)
            }
            if let s = device.padCalStatus, s.runsRawGnss {
                ionosphereSection(s)
            }
        }
        .navigationTitle("GNSS")
        .navigationBarTitleDisplayMode(.inline)
        .onAppear {
            // A live display: keep the screen awake, as the gyro page does.
            // Connecting already did and the last disconnect re-arms
            // auto-lock; this restates it and leaves the release to them.
            if device.isConnected { UIApplication.shared.isIdleTimerDisabled = true }
        }
    }

    /// Live: a second's tick inside the section, so a record that stops
    /// coming shows as stale. One for the satellites, or one a band.
    private func satellitesSection(_ h: GnssSignalHistory, title: String, footer: String?) -> some View {
        Section {
            TimelineView(.periodic(from: .now, by: 1)) { ctx in
                let now = ctx.date.timeIntervalSince1970
                VStack(alignment: .leading, spacing: 6) {
                    if h.hasReport && !h.rows.isEmpty {
                        GnssSignalBars(history: h, now: now)
                            .opacity(h.isLive(now: now) ? 1 : 0.4)
                    } else {
                        Text(GnssReadout.satellitesWaitingText(hasReport: h.hasReport))
                            .font(.caption)
                            .foregroundColor(.secondary)
                    }
                    if let stale = GnssReadout.satellitesStaleText(h, now: now) {
                        Text(stale)
                            .font(.caption)
                            .foregroundColor(.secondary)
                    }
                }
            }
        } header: {
            Text(GnssReadout.satellitesHeader(h, title: title))
        } footer: {
            if let footer {
                Text(footer)
            }
        }
    }

    /// How GNSS feeds the raw-GNSS filter's state (the 0xD5 frame).
    private func navFilterSection(_ n: RawNavStatus, padMismatch: Bool) -> some View {
        Section {
            if padMismatch {
                Label(PadCalStatus.padMismatchText, systemImage: "exclamationmark.triangle.fill")
                    .foregroundColor(.orange)
            }
            ForEach(GnssReadout.navFilterRows(n)) { row in
                LabeledContent(row.label, value: row.value)
            }
        } header: {
            Text(GnssReadout.navFilterTitle)
        } footer: {
            Text(GnssReadout.navFilterFooter)
        }
    }

    /// The rocket's sets and the phone's, and getting the phone a fresh one.
    private func ionosphereSection(_ s: PadCalStatus) -> some View {
        let held = ionosphere.held?.klobuchar
        let today = ionosphere.todayGpsDay
        return Section {
            ForEach(GnssReadout.ionosphereRows(s, phone: held)) { row in
                LabeledContent(row.label, value: row.value)
            }
            if let why = s.ionosphereReason {
                Text(why)
                    .font(.caption)
                    .foregroundColor(.secondary)
            }
            if ionosphere.isRefreshing {
                HStack(spacing: 10) {
                    ProgressView()
                    Text(GnssReadout.ionosphereDownloadingText)
                }
                .font(.caption)
                .foregroundColor(.secondary)
            } else if network.isOnline {
                Button {
                    ionosphere.download()
                } label: {
                    Label(GnssReadout.ionosphereDownloadTitle, systemImage: "arrow.down.circle")
                }
            } else if GnssReadout.ionosphereIsStale(held, todayGpsDay: today) {
                Text(GnssReadout.ionosphereOfflineText)
                    .font(.caption)
                    .foregroundColor(.secondary)
            }
            if !ionosphere.isRefreshing,
               let result = GnssReadout.ionosphereDownloadText(ionosphere.lastDownload, todayGpsDay: today) {
                Text(result)
                    .font(.caption)
                    .foregroundColor(.secondary)
            }
        } header: {
            Text(GnssReadout.ionosphereTitle)
        } footer: {
            Text(GnssReadout.ionosphereFooter)
        }
    }
}
