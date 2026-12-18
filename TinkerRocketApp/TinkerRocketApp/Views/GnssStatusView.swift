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
//      runs the raw-GNSS filter.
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
            satellitesSection
            if let s = device.padCalStatus, s.runsRawGnss {
                padSurveySection(s)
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
    /// coming shows as stale.
    private var satellitesSection: some View {
        let h = device.gnssSignals
        return Section {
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
            Text(GnssReadout.satellitesHeader(h))
        } footer: {
            Text(GnssReadout.satellitesFooter)
        }
    }

    private func padSurveySection(_ s: PadCalStatus) -> some View {
        Section {
            if s.padMismatch {
                Label(PadCalStatus.padMismatchText, systemImage: "exclamationmark.triangle.fill")
                    .foregroundColor(.orange)
            }
            ForEach(s.gnssRows) { row in
                LabeledContent(row.label, value: row.value)
            }
        } header: {
            Text("Pad Survey")
        } footer: {
            Text(PadCalStatus.surveyFooter)
        }
    }
}
