//
//  OfflineMapsView.swift
//  TinkerRocketApp
//
//  Offline maps — Trial 2 (see docs/plans/offline-maps.md).
//
//  Manage downloaded regions: see what's saved, how much space it uses, delete
//  to reclaim space, and add a new region. Shared entry point from both the
//  Rocket Map and Drift Cast.
//

import SwiftUI
import CoreLocation

struct OfflineMapsView: View {
    /// Default center for a new region (the calling map's current center).
    let suggestedCenter: CLLocationCoordinate2D

    @Environment(\.dismiss) private var dismiss
    @ObservedObject private var store: OfflineRegionStore
    @State private var showSave = false
    /// Gets the missing tiles of one area at a time.
    @StateObject private var downloader: TileDownloader
    @State private var completing: UUID?

    init(suggestedCenter: CLLocationCoordinate2D, store: OfflineRegionStore = .shared,
         downloader: @autoclosure @escaping () -> TileDownloader = TileDownloader()) {
        self.suggestedCenter = suggestedCenter
        self.store = store
        _downloader = StateObject(wrappedValue: downloader())
    }

    var body: some View {
        NavigationView {
            List {
                if store.regions.isEmpty {
                    Section {
                        Text("No offline areas yet. Save a launch site's map while you have signal.")
                            .font(.callout)
                            .foregroundColor(.secondary)
                    }
                } else {
                    Section {
                        ForEach(store.regions) { region in
                            regionRow(region)
                        }
                        .onDelete { idx in
                            idx.map { store.regions[$0] }.forEach(store.delete)
                        }
                    } footer: {
                        Text("Total offline storage · \(formatMB(store.totalBytes)) across \(store.regions.count) region\(store.regions.count == 1 ? "" : "s")")
                    }
                }
            }
            .navigationTitle("Offline Maps")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .cancellationAction) {
                    Button("Done") { dismiss() }
                }
                ToolbarItem(placement: .primaryAction) {
                    Button { showSave = true } label: { Image(systemName: "plus") }
                }
            }
            .sheet(isPresented: $showSave) {
                SaveAreaView(initialCenter: suggestedCenter)
            }
        }
    }

    private func regionRow(_ r: OfflineRegion) -> some View {
        VStack(alignment: .leading, spacing: 3) {
            Text(r.name).fontWeight(.medium)
            Text("\(String(format: "%.1f", r.radiusMeters / 1000)) km · z\(r.minZoom)–\(r.maxZoom) · \(formatMB(r.bytes)) · \(r.tileSource?.displayName ?? r.source)")
                .font(.caption)
                .foregroundColor(.secondary)
            Text("Saved \(r.savedAt.formatted(date: .abbreviated, time: .omitted))")
                .font(.caption2)
                .foregroundColor(.secondary)
            if let missing = OfflineAreaText.missing(failed: r.failed ?? 0, tiles: r.tileCount) {
                missingRow(r, missing)
            }
        }
        .padding(.vertical, 2)
    }

    @ViewBuilder
    private func missingRow(_ r: OfflineRegion, _ missing: String) -> some View {
        Text(missing)
            .font(.caption)
            .foregroundColor(.orange)
        if completing == r.id && downloader.isRunning {
            ProgressView(value: downloader.total > 0 ? Double(downloader.done) / Double(downloader.total) : 0)
        } else {
            if completing == r.id && downloader.phase == .failed {
                Text(OfflineAreaText.failed)
                    .font(.caption)
                    .foregroundColor(.red)
            }
            Button(OfflineAreaText.getMissing) { getMissing(r) }
                .font(.callout)
                .buttonStyle(.borderless)
                .disabled(downloader.isRunning)
        }
    }

    /// The same area again: tiles that are there are not fetched twice.
    private func getMissing(_ r: OfflineRegion) {
        guard let source = r.tileSource else { return }
        completing = r.id
        downloader.start(region: r.spec, source: source, completing: true) { [store] tiles, bytes, failed in
            store.completed(r, tileCount: tiles, bytes: bytes, failed: failed)
        }
    }

    private func formatMB(_ bytes: Int64) -> String {
        let mb = Double(bytes) / 1_048_576
        if mb < 0.1 { return "0 MB" }
        return String(format: "%.0f MB", mb)
    }
}
