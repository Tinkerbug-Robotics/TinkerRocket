//
//  FlightDetailView.swift
//  TinkerRocketApp
//
//  Flight summary detail page showing all computed flight statistics
//

import CoreLocation
import SwiftUI

struct FlightDetailView: View {
    private let given: CachedFlight
    var onDelete: (() -> Void)?
    /// The same flight with the numbers an older download was saved without.
    @State private var refreshed: CachedFlight?
    @State private var isReadingLog = false
    @Environment(\.dismiss) private var dismiss
    @State private var showDeleteConfirm = false
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial
    /// #1658: the FC board read from the log, for a summary that predates
    /// `settings.board`. nil until read, or when the log predates it too.
    @State private var logBoard: String?
    /// #2210: the base station logs on this phone that are not on this flight.
    @State private var otherLogs: [CachedFlight] = []

    init(flight: CachedFlight, onDelete: (() -> Void)? = nil) {
        given = flight
        self.onDelete = onDelete
    }

    private var flight: CachedFlight { refreshed ?? given }

    var body: some View {
        List {
            // The numbers first: they are what a flight is opened for.
            if flight.type == .rocket {
                numbers
                baseStationLogs
            } else {
                heardByRadio
            }

            // Visualizations
            Section {
                NavigationLink(destination: FlightChartView(flight: flight)) {
                    HStack {
                        Image(systemName: "chart.xyaxis.line")
                            .foregroundColor(.blue)
                        Text("View Plot")
                    }
                }
                NavigationLink(destination: FlightTrajectoryView(flight: flight)) {
                    HStack {
                        Image(systemName: "map")
                            .foregroundColor(.green)
                        Text("View Trajectory")
                    }
                }
            }

            // Flight info
            Section("Flight Info") {
                HStack {
                    Text("Type")
                    Spacer()
                    if flight.type == .rocket {
                        Text("Rocket Flight")
                            .foregroundColor(.blue)
                    } else {
                        Text("LoRa Log")
                            .foregroundColor(.orange)
                    }
                }

                HStack {
                    Text("File Size")
                    Spacer()
                    Text(formatFileSize(flight.size))
                        .foregroundColor(.secondary)
                }

                if let date = flight.flightDate {
                    HStack {
                        Text("Date")
                        Spacer()
                        Text(formatDate(date))
                            .foregroundColor(.secondary)
                    }
                }
            }

            // #1658: which rocket and computer this flight came from, so a
            // flight can still be matched to its computer after launch day.
            if flight.type == .rocket {
                Section {
                    SourceRow(label: "Rocket", value: flight.source?.rocket_profile ?? "Unknown")
                    SourceRow(label: "Computer", value: flight.source?.unit_name ?? "Unknown",
                              detail: flight.source?.unit_id.map { "Unit \($0)" })
                    SourceRow(label: "Board", value: board ?? "Unknown")
                    if let fw = flight.source?.fc_fw {
                        SourceRow(label: "FC firmware", value: fw, monospaced: true)
                    }
                    if let fw = flight.source?.oc_fw {
                        SourceRow(label: "OC firmware", value: fw, monospaced: true)
                    }
                    if let gnss = flight.source?.fc_gnss {
                        SourceRow(label: "GNSS", value: gnss)
                    }
                    if let gnssFw = flight.source?.fc_gnss_fw {
                        SourceRow(label: "GNSS firmware", value: gnssFw, monospaced: true)
                    }
                    if let date = flight.source?.downloaded_at
                        .flatMap({ ISO8601DateFormatter().date(from: $0) }) {
                        SourceRow(label: "Downloaded", value: formatDate(date))
                    }
                } header: {
                    Text("Source")
                } footer: {
                    if flight.source == nil {
                        Text("Downloaded with an older app that didn't record the source.")
                    }
                }
            }

            // Actions
            Section {
                Button {
                    ShareHelper.share(flights: [flight])
                } label: {
                    HStack {
                        Image(systemName: "square.and.arrow.up")
                        Text("Share Flight Data")
                    }
                }

                // #2210: a rocket's flight is shared as one flight file, which
                // has the logs and not the tables made from them.
                if flight.flightFile != nil {
                    Button {
                        ShareHelper.share(items: flight.tables)
                    } label: {
                        HStack {
                            Image(systemName: "tablecells")
                            Text("Share CSV")
                        }
                    }
                }

                if onDelete != nil {
                    Button(role: .destructive) {
                        showDeleteConfirm = true
                    } label: {
                        HStack {
                            Image(systemName: "trash")
                            Text("Delete from This Phone")
                        }
                    }
                }
            }
        }
        .listStyle(InsetGroupedListStyle())
        .navigationTitle(flight.displayTitle)
        .task {
            if given.needsNewSummary, refreshed == nil {
                isReadingLog = true
                let old = given
                refreshed = await Task.detached(priority: .userInitiated) {
                    FileCache.shared.refreshSummary(of: old) ? FileCache.shared.savedFlight(named: old.name) : nil
                }.value
                isReadingLog = false
            }
            loadOtherLogs()
            // A summary written before #1658 has no board; the log has it.
            guard flight.type == .rocket, flight.fcBoard == nil,
                  let bin = flight.binaryURL else { return }
            logBoard = await Task.detached(priority: .utility) {
                FileCache.boardFromLog(bin)
            }.value
        }
        .alert("Delete Flight Log?", isPresented: $showDeleteConfirm) {
            Button("Delete", role: .destructive) {
                onDelete?()
                dismiss()
            }
            Button("Cancel", role: .cancel) {}
        } message: {
            Text(["Removes \"\(flight.displayTitle)\" from this phone only.",
                  FlightPairing.deleteNote(logsGoing: FileCache.logsGoing(with: [flight])),
                  "This cannot be undone."].compactMap { $0 }.joined(separator: " "))
        }
    }

    // MARK: - The base station's log of this flight (#2210)

    /// The logs that heard this flight, each with how the app came to put it
    /// here; a log with this flight's ID that it did not put here, and why;
    /// and a way to add one by hand or take one off.
    @ViewBuilder
    private var baseStationLogs: some View {
        if !flight.baseLogs.isEmpty || !flight.refusedBaseLogs.isEmpty || !otherLogs.isEmpty {
            Section {
                ForEach(flight.baseLogs) { on in
                    NavigationLink(destination: FlightDetailView(flight: on.shown)) {
                        VStack(alignment: .leading, spacing: 2) {
                            Text(on.shown.displayTitle)
                            if let heard = on.heard, let line = SavedFlightText.headline(heard, system: unitSystem) {
                                Text("By radio: \(line)")
                                    .font(.subheadline)
                                    .foregroundColor(.secondary)
                            }
                            Text(FlightPairing.text(on.basis))
                                .font(.subheadline)
                                .foregroundColor(.secondary)
                        }
                    }
                    Button(FlightPairing.removeTitle) { setLog(on.log, on: false) }
                }
                ForEach(flight.refusedBaseLogs) { refused in
                    VStack(alignment: .leading, spacing: 2) {
                        Text(refused.log.displayTitle)
                        if let why = FlightPairing.text(refused.why) {
                            Text(why)
                                .font(.subheadline)
                                .foregroundColor(.orange)
                        }
                    }
                    Button(FlightPairing.addAnywayTitle) { setLog(refused.log, on: true) }
                }
                let toAdd = otherLogs.filter { log in !flight.refusedBaseLogs.contains { $0.log.name == log.name } }
                if !toAdd.isEmpty {
                    Menu {
                        ForEach(toAdd) { log in
                            Button(log.displayTitle) { setLog(log, on: true) }
                        }
                    } label: {
                        Label(FlightPairing.addTitle, systemImage: "plus")
                    }
                }
            } header: {
                Text(FlightPairing.sectionTitle)
            } footer: {
                if !flight.baseLogs.isEmpty { Text(FlightPairing.removeNote) }
            }
        }
    }

    private func setLog(_ log: CachedFlight, on: Bool) {
        guard FileCache.shared.setBaseLog(log.logName, on: on, for: flight) else { return }
        refreshed = FileCache.shared.savedFlight(named: given.name) ?? refreshed
        loadOtherLogs()
    }

    private func loadOtherLogs() {
        guard flight.type == .rocket else { return }
        let mine = Set(flight.baseLogs.map(\.log.name))
        otherLogs = FileCache.shared.listCachedFlights().filter {
            $0.type == .loraLog && $0.bsLogRocketID == nil && !mine.contains($0.name)
        }
    }

    /// The computer's board: as provisioned (the OC's, then the FC's, at
    /// download), else what the log recorded.
    private var board: String? {
        flight.source?.oc_board ?? flight.source?.fc_board ?? flight.fcBoard ?? logBoard
    }

    // MARK: - The flight's numbers (#2157, T08-S9)

    @ViewBuilder
    private var numbers: some View {
        Section("Flight Summary") {
            let rows = SavedFlightText.rows(flight.figures, system: unitSystem)
            ForEach(rows, id: \.label) { SummaryRow(label: $0.label, value: $0.value) }
            if let landing = flight.figures.landing {
                LandingRow(label: SavedFlightText.landing(landing, byRadio: false), landing: landing)
            }
            if isReadingLog {
                readingLog
            } else if rows.isEmpty, flight.figures.landing == nil {
                Text("No launch in this log.")
                    .foregroundColor(.secondary)
            }
        }

        let channels = SavedFlightText.pyro(flight.figures, system: unitSystem)
        if !channels.isEmpty {
            Section(SavedFlightText.pyroTitle) {
                ForEach(channels, id: \.setting) { line in
                    VStack(alignment: .leading, spacing: 2) {
                        Text(line.setting)
                        if let outcome = line.outcome {
                            Text(outcome)
                                .font(.subheadline)
                                .foregroundColor(line.isWarning ? .orange : .secondary)
                        }
                    }
                }
            }
        }
    }

    /// A base station's log: each flight heard in it (T08-S12).
    @ViewBuilder
    private var heardByRadio: some View {
        let flights = flight.radioFlights ?? []
        if isReadingLog {
            Section("Flight Summary") { readingLog }
        }
        ForEach(flights.indices, id: \.self) { i in
            Section {
                ForEach(SavedFlightText.rows(flights[i], system: unitSystem), id: \.label) {
                    SummaryRow(label: $0.label, value: $0.value)
                }
                if let landing = flights[i].landing {
                    LandingRow(label: SavedFlightText.landing(landing, byRadio: true), landing: landing)
                }
            } header: {
                Text(SavedFlightText.radioTitle(i, of: flights))
            } footer: {
                if i == flights.count - 1 { Text(SavedFlightText.radioNote) }
            }
        }
    }

    private var readingLog: some View {
        HStack(spacing: 8) {
            ProgressView()
            Text("Reading the log…")
                .foregroundColor(.secondary)
        }
    }

    // MARK: - Formatting Helpers

    private func formatFileSize(_ bytes: UInt64) -> String {
        let kb = Double(bytes) / 1024.0
        if kb < 1024 {
            return String(format: "%.1f KB", kb)
        } else {
            let mb = kb / 1024.0
            return String(format: "%.2f MB", mb)
        }
    }

    // Reusable DateFormatter — avoid allocating a new one per call
    private static let dateFormatter: DateFormatter = {
        let f = DateFormatter()
        f.dateStyle = .medium
        f.timeStyle = .medium
        f.timeZone = .current
        return f
    }()

    private func formatDate(_ date: Date) -> String {
        Self.dateFormatter.string(from: date)
    }
}

// MARK: - Source Row

/// #1658: one line of the Source section, with an optional caption under the value.
private struct SourceRow: View {
    let label: String
    let value: String
    var detail: String? = nil
    var monospaced = false

    var body: some View {
        HStack(alignment: .firstTextBaseline) {
            Text(label)
            Spacer()
            VStack(alignment: .trailing, spacing: 2) {
                Text(value)
                    .font(monospaced ? .system(.caption, design: .monospaced) : .body)
                    .foregroundColor(.secondary)
                    .lineLimit(1)
                    .minimumScaleFactor(0.7)
                if let detail {
                    Text(detail)
                        .font(.caption)
                        .foregroundColor(.secondary)
                }
            }
        }
    }
}

// MARK: - Summary Row

struct SummaryRow: View {
    let label: String
    let value: String

    var body: some View {
        HStack(alignment: .firstTextBaseline) {
            Text(label)
            Spacer()
            Text(value)
                .foregroundColor(.secondary)
                .multilineTextAlignment(.trailing)
        }
        .accessibilityElement(children: .combine)
    }
}

/// Where a log says the rocket came down, to copy and share.
struct LandingRow: View {
    let label: String
    let landing: FlightLanding

    var body: some View {
        VStack(alignment: .leading, spacing: 6) {
            Text(label)
            CoordinateLine(coordinate: CLLocationCoordinate2D(latitude: landing.lat, longitude: landing.lon)) {}
        }
    }
}
