//
//  FlightLogsView.swift
//  TinkerRocketApp
//
//  Browse all locally cached flight data and LoRa logs
//

import SwiftUI

struct FlightLogsView: View {
    @State private var cachedFlights: [CachedFlight] = []

    // Multi-select, to share or delete several at once (id = filename).
    @State private var isSelecting = false
    @State private var selection: Set<String> = []
    @State private var showBulkDeleteConfirm = false

    private var allSelected: Bool {
        !cachedFlights.isEmpty && cachedFlights.allSatisfy { selection.contains($0.id) }
    }

    var body: some View {
        Group {
            if cachedFlights.isEmpty {
                VStack(spacing: 16) {
                    Image(systemName: "tray")
                        .font(.system(size: 48))
                        .foregroundColor(.secondary)
                    Text("No downloaded flights yet")
                        .font(.headline)
                        .foregroundColor(.secondary)
                    Text("Connect to a board or base station and download a flight to see it here.")
                        .font(.caption)
                        .foregroundColor(.secondary)
                        .multilineTextAlignment(.center)
                        .padding(.horizontal, 40)
                }
                .frame(maxWidth: .infinity, maxHeight: .infinity)
            } else {
                VStack(spacing: 0) {
                    // Select / Cancel (+ Select all while selecting).
                    HStack {
                        if isSelecting {
                            Button(allSelected ? "Deselect all" : "Select all") {
                                if allSelected {
                                    selection.removeAll()
                                } else {
                                    selection = Set(cachedFlights.map { $0.id })
                                }
                            }
                            Spacer()
                            Button("Cancel") { exitSelection() }
                        } else {
                            Spacer()
                            Button("Select") { isSelecting = true }
                        }
                    }
                    .foregroundColor(.blue)
                    .padding(.horizontal)
                    .padding(.vertical, 8)

                    List {
                        ForEach(cachedFlights) { flight in
                            if isSelecting {
                                Button {
                                    toggleSelection(flight.id)
                                } label: {
                                    HStack {
                                        Image(systemName: selection.contains(flight.id)
                                              ? "checkmark.circle.fill" : "circle")
                                            .font(.title3)
                                            .foregroundColor(selection.contains(flight.id) ? .blue : .secondary)
                                        FlightLogRow(flight: flight)
                                    }
                                    .contentShape(Rectangle())
                                }
                                .buttonStyle(.plain)
                            } else {
                                NavigationLink(destination: FlightDetailView(flight: flight, onDelete: {
                                    FileCache.shared.deleteCachedFlight(flight)
                                    cachedFlights = FileCache.shared.listCachedFlights()
                                })) {
                                    FlightLogRow(flight: flight)
                                }
                            }
                        }
                    }
                    .listStyle(InsetGroupedListStyle())

                    if isSelecting {
                        HStack {
                            bulkButton("Share", icon: "square.and.arrow.up", color: .blue) {
                                ShareHelper.share(items: selected.files)
                            }
                            Spacer()
                            bulkButton("Delete", icon: "trash", color: .red) { showBulkDeleteConfirm = true }
                        }
                        .padding(.horizontal)
                        .padding(.vertical, 8)
                    }
                }
                .alert("Delete \(selection.count) Flight\(selection.count == 1 ? "" : "s")?",
                       isPresented: $showBulkDeleteConfirm) {
                    Button("Delete", role: .destructive) { deleteSelected() }
                    Button("Cancel", role: .cancel) {}
                } message: {
                    Text("Removes \(selection.count) flight\(selection.count == 1 ? "" : "s") from this phone only. This cannot be undone.")
                }
            }
        }
        .navigationTitle("Saved Flights")
        .brandedToolbar()
        .onAppear {
            cachedFlights = FileCache.shared.listCachedFlights()
        }
    }

    private var selected: [CachedFlight] { cachedFlights.filter { selection.contains($0.id) } }

    /// One button of the bar under the list, with how many it acts on.
    private func bulkButton(_ title: String, icon: String, color: Color, action: @escaping () -> Void) -> some View {
        Button(action: action) {
            HStack(spacing: 6) {
                Image(systemName: icon)
                Text("\(title)\(selection.isEmpty ? "" : " (\(selection.count))")")
            }
            .padding(.horizontal, 16)
            .padding(.vertical, 8)
            .background(selection.isEmpty ? Color.gray : color)
            .foregroundColor(.white)
            .cornerRadius(8)
        }
        .disabled(selection.isEmpty)
    }

    private func toggleSelection(_ id: String) {
        if selection.contains(id) { selection.remove(id) } else { selection.insert(id) }
    }

    private func exitSelection() {
        isSelecting = false
        selection.removeAll()
    }

    private func deleteSelected() {
        for flight in selected { FileCache.shared.deleteCachedFlight(flight) }
        exitSelection()
        cachedFlights = FileCache.shared.listCachedFlights()
    }
}

struct FlightLogRow: View {
    let flight: CachedFlight
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial

    var body: some View {
        HStack(spacing: 12) {
            // Type icon
            DeviceTypeIcon(kind: flight.type == .rocket ? .rocket : .baseStation)
                .frame(width: 32)

            // Title and subtitle
            VStack(alignment: .leading, spacing: 4) {
                // #1658: the rocket beside the date, so flights from several
                // rockets on one base station can be told apart in the list.
                HStack(spacing: 6) {
                    Text(flight.displayTitle)
                        .font(.body)
                    if let rocket = flight.rocketLabel {
                        Text(rocket)
                            .font(.subheadline)
                            .foregroundColor(.secondary)
                            .lineLimit(1)
                    }
                }

                HStack(spacing: 6) {
                    Text(formatFileSize(flight.size))
                        .font(.caption)
                        .foregroundColor(.secondary)

                    if flight.type == .rocket {
                        Text("Rocket Flight")
                            .font(.caption)
                            .foregroundColor(.blue)
                    } else {
                        Text("LoRa Log")
                            .font(.caption)
                            .foregroundColor(.orange)
                    }
                }

                if let headline = flight.headline(system: unitSystem) {
                    Text(headline)
                        .font(.caption)
                        .foregroundColor(.secondary)
                }
            }
        }
        .padding(.vertical, 4)
    }

    private func formatFileSize(_ bytes: UInt64) -> String {
        let kb = Double(bytes) / 1024.0
        if kb < 1024 {
            return String(format: "%.1f KB", kb)
        } else {
            let mb = kb / 1024.0
            return String(format: "%.2f MB", mb)
        }
    }
}

struct FlightLogsView_Previews: PreviewProvider {
    static var previews: some View {
        NavigationView {
            FlightLogsView()
        }
    }
}
