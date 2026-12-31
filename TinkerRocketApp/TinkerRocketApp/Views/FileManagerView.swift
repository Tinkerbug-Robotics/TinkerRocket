//
//  FileManagerView.swift
//  TinkerRocketApp
//
//  File browser for rocket data files
//

import SwiftUI
import UIKit
import UniformTypeIdentifiers

struct FileManagerView: View {
    @ObservedObject var device: BLEDevice
    /// #2210: the connected base station that hears this rocket. Its log of a
    /// flight is downloaded with the flight. None on a base station's own screen.
    var baseStation: () -> BLEDevice? = { nil }
    @StateObject private var baseLog = BaseLogFetch()
    /// #1658: the downloaded flight records the rocket this board flies in.
    @EnvironmentObject private var profileStore: RocketProfileStore
    @ObservedObject private var failures = DownloadFailures.shared
    /// The file that was last on its way, by its cached name: a dropped
    /// connection leaves no list to say it under.
    @State private var lastDownload: String?
    /// The numbers of the files on this phone, by the board's name for them.
    @State private var saved: [String: CachedFlight] = [:]
    @State private var fileToDelete: FileInfo?
    @State private var showDeleteConfirm = false
    /// #2157 E5: a download the operator has to confirm first, because the board
    /// would not hear a launch during it.
    @State private var fileToDownload: FileInfo?
    @State private var showDownloadWarning = false

    // Multi-select for bulk delete. `selection` holds file names (FileInfo.id),
    // so it survives paging — you can select across pages and the count in the
    // action bar reflects the full set even when some aren't on the visible page.
    @State private var isSelecting = false
    @State private var selection: Set<String> = []
    @State private var showBulkDeleteConfirm = false

    // ESP32 already excludes recovery files from the BLE file list
    private var displayedFiles: [FileInfo] {
        device.files
    }

    // True when every file on the current page is selected (drives Select-all vs
    // Deselect-all). False for an empty page so the toggle reads "Select all".
    private var allOnPageSelected: Bool {
        !displayedFiles.isEmpty && displayedFiles.allSatisfy { selection.contains($0.name) }
    }

    // #1144: the page size is negotiated from the link MTU rather than fixed
    // at 5, and the device may serve a different number than we asked for
    // (older firmware ignores the request). The page navigator has to count
    // in whatever the device actually serves, so read it off the device.
    private var filesPerPage: Int { device.observedFileListPageSize }

    /// Authoritative total page count when we know the full file count, else nil.
    /// The rocket's storage stats report `flightCount` (== the flight-log index
    /// size, which is exactly what the file list paginates over), so we can show
    /// a fixed numbered navigator. The base station reports no count, so its
    /// navigator is discovered page-by-page instead (see FilePageNavigator).
    private var totalFilePages: Int? {
        guard !device.isBaseStation,
              let s = device.rocketStorage, s.initialized else { return nil }
        return FilePageNavigator.totalPages(forFileCount: s.flightCount,
                                            pageSize: filesPerPage)
    }

    /// Show the navigator whenever there's more than one page. With a known
    /// total this also hides it (and the phantom "next") for an exactly-full
    /// single page, which the count==pageSize "hasMore" heuristic can't.
    private var showPagination: Bool {
        if let total = totalFilePages { return total > 1 }
        return device.currentPage > 0 || device.hasMoreFiles
    }

    var body: some View {
        VStack(spacing: 20) {
            if !device.isConnected {
                Text("Not connected")
                    .foregroundColor(.secondary)
                    .padding()
                if let lastDownload, failures.reasons[lastDownload] == .dropped {
                    Text(device.downloadFailureText(.dropped))
                        .font(.subheadline)
                        .foregroundColor(.red)
                        .padding(.horizontal)
                }
            } else {
                // Flash-space usage for this device's log storage (rocket NAND
                // on a rocket link, base-station filesystem on a BS link).
                StorageBarView(device: device)

                // Header with refresh button
                HStack {
                    VStack(alignment: .leading) {
                        Text(device.isBaseStation ? "LoRa Logs" : "Flights")
                            .font(.headline)
                        if let owner = FilesText.on(device.unitName) {
                            Text(owner)
                                .font(.caption)
                                .foregroundColor(.secondary)
                        }
                        if let total = totalFilePages, total > 1 {
                            Text("Page \(Int(device.currentPage) + 1) of \(total)")
                                .font(.caption)
                                .foregroundColor(.secondary)
                        } else if device.currentPage > 0 || device.hasMoreFiles {
                            Text("Page \(Int(device.currentPage) + 1)")
                                .font(.caption)
                                .foregroundColor(.secondary)
                        } else if emptyState == .empty {
                            Text("\(displayedFiles.count) \(device.isBaseStation ? "log" : "flight")\(displayedFiles.count == 1 ? "" : "s")")
                                .font(.caption)
                                .foregroundColor(.secondary)
                        }
                    }
                    Spacer()
                    if isSelecting {
                        Button("Cancel") { exitSelection() }
                            .foregroundColor(.blue)
                    } else {
                        if !displayedFiles.isEmpty {
                            Button("Select") { isSelecting = true }
                                .foregroundColor(device.isBusyWithFile || baseLog.isBusy ? .gray : .blue)
                                .padding(.trailing, 4)
                                .disabled(device.isBusyWithFile || baseLog.isBusy)
                        }
                        Button(action: {
                            print("Requesting file list...")
                            device.requestFileList(page: device.currentPage)
                        }) {
                            HStack {
                                Image(systemName: "arrow.clockwise")
                                Text("Refresh")
                            }
                            .padding(.horizontal, 12)
                            .padding(.vertical, 6)
                            .background(emptyState == .off ? Color.gray : Color.blue)
                            .foregroundColor(.white)
                            .cornerRadius(8)
                        }
                        .disabled(emptyState == .off)
                    }
                }
                .padding()

                // Download progress
                if baseLog.isBusy {
                    HStack(alignment: .top, spacing: 8) {
                        ProgressView()
                        Text(JointDownload.getting)
                            .font(.caption)
                            .foregroundColor(.secondary)
                            .fixedSize(horizontal: false, vertical: true)
                        Spacer()
                    }
                    .padding(.horizontal)
                    .padding(.bottom, 8)
                } else if device.isDownloading {
                    DownloadProgressCard(device: device)
                        .padding(.horizontal)
                        .padding(.bottom, 8)
                } else if device.sendsFile {
                    Text(BLEDevice.sendsFileText)
                        .font(.caption)
                        .foregroundColor(.orange)
                        .padding(.horizontal)
                        .padding(.bottom, 8)
                }

                // CSV generation progress
                if device.downloadStates.values.contains(.generatingCSV) {
                    VStack(spacing: 8) {
                        HStack {
                            Text("Generating CSV...")
                                .font(.subheadline)
                                .foregroundColor(.secondary)
                            Spacer()
                            Text("\(Int(device.csvGenerationProgress * 100))%")
                                .font(.subheadline)
                                .foregroundColor(.secondary)
                        }
                        ProgressView(value: device.csvGenerationProgress)
                            .progressViewStyle(LinearProgressViewStyle())
                            .tint(.orange)
                    }
                    .padding(.horizontal)
                    .padding(.bottom, 8)
                }

                // A CSV that could not be generated must SAY so. The bytes are
                // cached either way, so the data is safe — but silence here
                // reads as success, and the file then simply never appears in
                // Saved Files (which lists the CSV cache, not the .bin cache).
                if let csvError = device.csvGenerationError {
                    HStack(alignment: .top, spacing: 8) {
                        Image(systemName: "exclamationmark.triangle.fill")
                            .foregroundColor(.orange)
                        VStack(alignment: .leading, spacing: 2) {
                            Text(csvError)
                                .font(.caption)
                            Text("The .bin was saved; only the CSV failed.")
                                .font(.caption2)
                                .foregroundColor(.secondary)
                        }
                        Spacer()
                    }
                    .padding(.horizontal)
                    .padding(.bottom, 8)
                }

                // A download kept short of its listing (the board ended it
                // itself) must say so too: the row turns green, and without
                // this nothing would tell the operator bytes are missing.
                if let warning = device.downloadWarning {
                    HStack(alignment: .top, spacing: 8) {
                        Image(systemName: "exclamationmark.triangle.fill")
                            .foregroundColor(.orange)
                        VStack(alignment: .leading, spacing: 2) {
                            Text(warning)
                                .font(.caption)
                            Text("Update the board's firmware to get the whole file.")
                                .font(.caption2)
                                .foregroundColor(.secondary)
                        }
                        Spacer()
                    }
                    .padding(.horizontal)
                    .padding(.bottom, 8)
                }

                // File list
                if displayedFiles.isEmpty {
                    VStack(spacing: 10) {
                        Image(systemName: emptyState == .off ? "power" : "doc.text")
                            .font(.system(size: 48))
                            .foregroundColor(.secondary)
                        Text(FilesText.emptyTitle(emptyState, baseStation: device.isBaseStation))
                            .font(emptyState == .off ? .headline : .body)
                            .foregroundColor(emptyState == .off ? .primary : .secondary)
                        if let text = FilesText.emptyText(emptyState) {
                            Text(text)
                                .font(emptyState == .off ? .subheadline : .caption)
                                .foregroundColor(.secondary)
                                .multilineTextAlignment(.center)
                                .fixedSize(horizontal: false, vertical: true)
                        }
                        NavigationLink(FilesText.savedOnPhone) { FlightLogsView() }
                            .padding(.top, 8)
                    }
                    .padding()
                } else {
                    List {
                        Section {
                            ForEach(displayedFiles) { file in
                                if isSelecting {
                                    Button {
                                        toggleSelection(file.name)
                                    } label: {
                                        FileRow(file: file, onDelete: {}, onDownload: {},
                                                device: device, selectionMode: true,
                                                isSelected: selection.contains(file.name))
                                    }
                                    .buttonStyle(.plain)
                                } else {
                                    FileRow(
                                        file: file,
                                        onDelete: {
                                            fileToDelete = file
                                            showDeleteConfirm = true
                                        },
                                        onDownload: {
                                            print("Download button tapped for: \(file.name)")
                                            if device.warnsOfLaunchDuringTransfer {
                                                fileToDownload = file
                                                showDownloadWarning = true
                                            } else {
                                                download(file)
                                            }
                                        },
                                        device: device,
                                        failure: failures.reasons[device.cachedName(for: file.name)],
                                        flight: saved[file.name],
                                        onDeleteFromPhone: { deleteFromPhone(file.name) },
                                        gettingBaseLog: baseLog.flight == file.name,
                                        waits: baseLog.isBusy,
                                        baseLogNote: baseLog.outcomes[file.name].flatMap(JointDownload.text)
                                    )
                                }
                            }
                        } footer: {
                            if !device.isDownloading, !baseLog.isBusy, !isSelecting,
                               displayedFiles.contains(where: { !isSaved($0.name) }) {
                                Text(jointBase == nil
                                     ? FilesText.cannotStop(baseStation: device.isBaseStation, started: false)
                                     : JointDownload.before)
                            }
                        }
                        // The way there without disconnecting (T08-S7).
                        if !isSelecting {
                            Section {
                                NavigationLink(FilesText.savedOnPhone) { FlightLogsView() }
                            }
                        }
                    }
                    .listStyle(InsetGroupedListStyle())
                    .alert(TransferLaunchRisk.downloadTitle, isPresented: $showDownloadWarning) {
                        Button("Download") {
                            if let file = fileToDownload { download(file) }
                            fileToDownload = nil
                        }
                        Button("Cancel", role: .cancel) { fileToDownload = nil }
                    } message: {
                        Text(TransferLaunchRisk.downloadText(armNeedsConsent: device.armNeedsConsent))
                    }
                    .alert(device.isBaseStation ? "Delete LoRa Log?" : "Delete Flight?",
                           isPresented: $showDeleteConfirm) {
                        Button("Delete", role: .destructive) {
                            if let file = fileToDelete {
                                device.deleteFile(file.name)
                            }
                            fileToDelete = nil
                        }
                        Button("Cancel", role: .cancel) {
                            fileToDelete = nil
                        }
                    } message: {
                        if let file = fileToDelete {
                            Text(deleteText([file.name]))
                        }
                    }
                    .alert("Delete \(selection.count) \(device.isBaseStation ? "LoRa Log" : "Flight")\(selection.count == 1 ? "" : "s")?",
                           isPresented: $showBulkDeleteConfirm) {
                        Button("Delete", role: .destructive) { deleteSelected() }
                        Button("Cancel", role: .cancel) {}
                    } message: {
                        Text(deleteText(Array(selection)))
                    }

                    // Pagination — numbered page navigator so many saved files
                    // are easy to jump through (not just Prev/Next one at a time).
                    if showPagination {
                        FilePageNavigator(
                            currentPage: Int(device.currentPage),
                            totalPages: totalFilePages,
                            hasMore: device.hasMoreFiles,
                            onSelect: { device.requestFileList(page: UInt8(clamping: $0)) }
                        )
                        .padding(.horizontal)
                        .padding(.bottom, isSelecting ? 4 : 10)
                    }

                    // Multi-select action bar.
                    if isSelecting {
                        HStack {
                            Button(allOnPageSelected ? "Deselect all" : "Select all") {
                                if allOnPageSelected {
                                    displayedFiles.forEach { selection.remove($0.name) }
                                } else {
                                    displayedFiles.forEach { selection.insert($0.name) }
                                }
                            }
                            .foregroundColor(.blue)

                            Spacer()

                            Button(action: { showBulkDeleteConfirm = true }) {
                                HStack(spacing: 6) {
                                    Image(systemName: "trash")
                                    Text("Delete\(selection.isEmpty ? "" : " (\(selection.count))")")
                                }
                                .padding(.horizontal, 16)
                                .padding(.vertical, 8)
                                .background(selection.isEmpty || device.isBusyWithFile || baseLog.isBusy ? Color.gray : Color.red)
                                .foregroundColor(.white)
                                .cornerRadius(8)
                            }
                            .disabled(selection.isEmpty || device.isBusyWithFile || baseLog.isBusy)
                        }
                        .padding(.horizontal)
                        .padding(.bottom, 10)
                    }
                }
            }
        }
        .frame(maxWidth: .infinity, maxHeight: .infinity, alignment: .top)
        .navigationTitle(device.isBaseStation ? "LoRa Logs" : "Flights")
        .brandedToolbar()
        .onAppear {
            // Auto-load file list when view appears
            print("FileManagerView appeared, connected: \(device.isConnected)")
            if device.isConnected {
                print("Auto-requesting file list...")
                device.requestFileList()
            }
        }
        .onChange(of: device.files) { files in
            // Rebuild download states from cache when file list updates
            device.rebuildDownloadStates(for: files.map { $0.name })
            findSaved()
        }
        .onChange(of: device.downloadStates) { _ in findSaved() }
        .onChange(of: device.downloadingFilename) { name in
            if let name { lastDownload = device.cachedName(for: name) }
        }
        // The flight computer was off, or still starting, when the list was
        // asked for.
        .onChange(of: canList) { canList in
            if canList, device.isConnected, device.files.isEmpty, !device.isBusyWithFile {
                device.requestFileList()
            }
        }
    }

    private var emptyState: FilesText.EmptyState {
        FilesText.emptyState(baseStation: device.isBaseStation,
                             hasReceivedTelemetry: device.hasReceivedTelemetry,
                             railOn: device.telemetry.pwr_pin_on)
    }

    /// The rocket's flight log is up.
    private var canList: Bool {
        !device.isBaseStation && device.hasReceivedTelemetry && device.telemetry.pwr_pin_on
            && device.rocketStorage?.initialized == true
    }

    /// Whether this phone has the board's file. One on a page that was never
    /// shown counts as not saved.
    private func isSaved(_ name: String) -> Bool { device.getDownloadState(for: name) == .completed }

    /// The phone's copy of each listed file, for its numbers and its page.
    private func findSaved() {
        let listed = displayedFiles.map(\.name).filter(isSaved)
        guard !listed.isEmpty else { return saved = [:] }
        let flights = Dictionary(FileCache.shared.listCachedFlights().map { ($0.name, $0) }, uniquingKeysWith: { a, _ in a })
        saved = Dictionary(uniqueKeysWithValues: listed.compactMap { name in
            flights[FileCache.shared.listName(of: device.cachedName(for: name))].map { (name, $0) }
        })
    }

    /// The board's copy stays, so its row offers the download again.
    private func deleteFromPhone(_ name: String) {
        // #2210: a rocket's flight takes the base station logs on it along.
        if let flight = saved[name] { FileCache.shared.deleteSavedFlights([flight]) }
        saved[name] = nil
        device.downloadStates[name] = nil
    }

    /// #2210: the base station whose log of a flight comes with it.
    private var jointBase: BLEDevice? {
        guard !device.isBaseStation, let base = baseStation(), base.isConnected else { return nil }
        return base
    }

    /// With a base station connected too, its log of the flight first: that
    /// takes seconds and the flight minutes, and whatever comes of it the
    /// flight follows.
    private func download(_ file: FileInfo) {
        guard let base = jointBase else { return downloadFromBoard(file) }
        baseLog.get(for: file.name, from: base) { downloadFromBoard(file) }
    }

    private func downloadFromBoard(_ file: FileInfo) {
        let rocket = profileStore.rocketName(ofBoard: device.unitID)
        device.downloadAndCacheFlight(file.name, rocketProfile: rocket) { success in
            print("[DOWNLOAD] \(success ? "Success" : "Failed"): \(file.name)")
        }
    }

    /// Under the question whether to delete: what this phone has of it, and on
    /// a board that would not hear a launch meanwhile, that too (#2157 E5).
    private func deleteText(_ names: [String]) -> String {
        let title = names.first.map { FileInfo(name: $0, size: 0).displayTitle } ?? ""
        let text = FilesText.delete(title: title, saved: names.map(isSaved), baseStation: device.isBaseStation)
        guard device.warnsOfLaunchDuringTransfer else { return text }
        return text + "\n\n" + TransferLaunchRisk.deleteText(armNeedsConsent: device.armNeedsConsent)
    }

    private func toggleSelection(_ name: String) {
        if selection.contains(name) { selection.remove(name) } else { selection.insert(name) }
    }

    private func exitSelection() {
        isSelecting = false
        selection.removeAll()
    }

    private func deleteSelected() {
        let names = Array(selection)
        device.deleteFiles(names)
        exitSelection()
        // Resync from the device: a bulk delete can empty the current page or
        // shift the total, so jump back to the first page.
        device.requestFileList(page: 0)
    }
}

// Numbered page bar for the saved-files list. Tapping a number jumps straight
// to that page; chevrons step one at a time. Two modes:
//   • totalPages known (rocket, from flightCount) → fixed pills 1…N, so you can
//     jump to any page including the last.
//   • totalPages nil (base station reports no count) → pills are discovered as
//     you page forward (1…current, plus a "…" while more remain).
// The row scrolls horizontally and keeps the current page centered.
struct FilePageNavigator: View {
    let currentPage: Int          // 0-based
    let totalPages: Int?          // nil when the device reports no total
    let hasMore: Bool             // used only in the discovered (nil-total) mode
    let onSelect: (Int) -> Void

    // 0-based page indices to render.
    private var pageIndices: [Int] {
        Self.pageIndices(currentPage: currentPage, totalPages: totalPages, hasMore: hasMore)
    }

    private var canGoNext: Bool {
        Self.canGoNext(currentPage: currentPage, totalPages: totalPages, hasMore: hasMore)
    }

    // --- Pure paging logic (unit-tested; see FilePageNavigatorTests) ---

    /// Total pages for a known file count, paginated at `pageSize`. At least 1.
    static func totalPages(forFileCount count: Int, pageSize: Int) -> Int {
        guard pageSize > 0 else { return 1 }
        return max(1, (count + pageSize - 1) / pageSize)
    }

    static func pageIndices(currentPage: Int, totalPages: Int?, hasMore: Bool) -> [Int] {
        if let total = totalPages, total > 0 { return Array(0..<total) }
        let last = currentPage + (hasMore ? 1 : 0)
        return Array(0...max(0, last))
    }

    static func canGoNext(currentPage: Int, totalPages: Int?, hasMore: Bool) -> Bool {
        if let total = totalPages { return currentPage < total - 1 }
        return hasMore
    }

    var body: some View {
        HStack(spacing: 12) {
            chevron("chevron.left", enabled: currentPage > 0) {
                onSelect(currentPage - 1)
            }

            ScrollViewReader { proxy in
                ScrollView(.horizontal, showsIndicators: false) {
                    HStack(spacing: 8) {
                        ForEach(pageIndices, id: \.self) { p in
                            pagePill(p).id(p)
                        }
                        if totalPages == nil && hasMore {
                            Text("…")
                                .font(.subheadline)
                                .foregroundColor(.secondary)
                                .padding(.horizontal, 2)
                        }
                    }
                    .padding(.horizontal, 2)
                }
                .onChange(of: currentPage) { p in
                    withAnimation { proxy.scrollTo(p, anchor: .center) }
                }
                .onAppear { proxy.scrollTo(currentPage, anchor: .center) }
            }

            chevron("chevron.right", enabled: canGoNext) {
                onSelect(currentPage + 1)
            }
        }
    }

    private func pagePill(_ p: Int) -> some View {
        let isCurrent = (p == currentPage)
        return Button {
            if !isCurrent { onSelect(p) }
        } label: {
            Text("\(p + 1)")
                .font(.subheadline.weight(isCurrent ? .semibold : .regular))
                .frame(minWidth: 34, minHeight: 34)
                .background(isCurrent ? Color.blue : Color(.systemGray5))
                .foregroundColor(isCurrent ? .white : .primary)
                .clipShape(Circle())
        }
        .disabled(isCurrent)
        .accessibilityLabel("Page \(p + 1)")
    }

    private func chevron(_ system: String, enabled: Bool,
                         action: @escaping () -> Void) -> some View {
        Button(action: action) {
            Image(systemName: system)
                .frame(width: 34, height: 34)
                .background(enabled ? Color.blue : Color(.systemGray4))
                .foregroundColor(.white)
                .clipShape(Circle())
        }
        .disabled(!enabled)
    }
}

struct FileRow: View {
    let file: FileInfo
    let onDelete: () -> Void
    let onDownload: () -> Void
    @ObservedObject var device: BLEDevice
    // In selection mode the per-row Download/Delete buttons give way to a leading
    // checkmark and the whole row acts as a selection toggle (handled by the
    // caller wrapping this in a Button).
    var selectionMode: Bool = false
    var isSelected: Bool = false
    /// Why its last download failed.
    var failure: DownloadFailure? = nil
    /// This phone's copy: a tap on the row opens it.
    var flight: CachedFlight? = nil
    var onDeleteFromPhone: () -> Void = {}
    /// #2210: the base station's log of this flight is on its way, before the flight.
    var gettingBaseLog: Bool = false
    /// That of any flight is: nothing else is started meanwhile.
    var waits: Bool = false
    /// What came of getting the base station's log, where that needs saying.
    var baseLogNote: String? = nil
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial

    private var isSaved: Bool { device.getDownloadState(for: file.name) == .completed }

    /// The size, and before it is on this phone how long that takes. How fast a
    /// base station sends is not known beforehand.
    private var subtitle: String {
        let size = FilesText.size(Int(file.size))
        guard !device.isBaseStation, !isSaved, let time = FilesText.estimate(Int(file.size)) else { return size }
        return "\(size) · \(time)"
    }

    var body: some View {
        if let flight, !selectionMode {
            NavigationLink { FlightDetailView(flight: flight, onDelete: onDeleteFromPhone) } label: { row }
        } else {
            row
        }
    }

    private var row: some View {
        HStack {
            if selectionMode {
                Image(systemName: isSelected ? "checkmark.circle.fill" : "circle")
                    .font(.title3)
                    .foregroundColor(isSelected ? .blue : .secondary)
            }

            VStack(alignment: .leading, spacing: 4) {
                Text(file.displayTitle)
                    .font(.body)

                Text(subtitle)
                    .font(.caption)
                    .foregroundColor(.secondary)

                if let headline = flight?.headline(system: unitSystem) {
                    Text(headline)
                        .font(.caption)
                        .foregroundColor(.secondary)
                }

                if let failure, !isSaved, !device.isDownloading {
                    Text(device.downloadFailureText(failure))
                        .font(.caption)
                        .foregroundColor(.red)
                        .fixedSize(horizontal: false, vertical: true)
                }

                // #2210: the base station's log is on the saved flight's page.
                if let logs = FlightPairing.listLine(logs: flight?.baseLogs.count ?? 0) {
                    Text(logs)
                        .font(.caption)
                        .foregroundColor(.orange)
                } else if let baseLogNote, !gettingBaseLog {
                    Text(baseLogNote)
                        .font(.caption)
                        .foregroundColor(.orange)
                        .fixedSize(horizontal: false, vertical: true)
                }
            }

            Spacer()

            if selectionMode {
                if isSaved { savedMark }
            } else {
                // Download button
                Button(action: onDownload) {
                    downloadButtonContent
                }
                .buttonStyle(BorderlessButtonStyle())
                .disabled(downloadButtonDisabled)

                // Delete button
                Button(action: onDelete) {
                    Image(systemName: "trash")
                        .foregroundColor(device.isBusyWithFile || waits ? .gray : .red)
                        .accessibilityLabel("Delete")
                }
                .buttonStyle(BorderlessButtonStyle())
                .disabled(device.isBusyWithFile || waits)
            }
        }
        .padding(.vertical, 4)
        .contentShape(Rectangle())
    }

    // Download button content based on state
    @ViewBuilder
    private var downloadButtonContent: some View {
        let state = gettingBaseLog ? .downloading : device.getDownloadState(for: file.name)

        switch state {
        case .notDownloaded:
            Image(systemName: "arrow.down.circle")
                .foregroundColor(.blue)
                .accessibilityLabel("Download")
        case .downloading:
            ProgressView()
                .progressViewStyle(CircularProgressViewStyle())
        case .generatingCSV:
            ProgressView()
                .progressViewStyle(CircularProgressViewStyle())
                .tint(.orange)
        case .completed:
            savedMark
        case .failed:
            Image(systemName: "exclamationmark.circle")
                .foregroundColor(.red)
                .accessibilityLabel("Download failed. Tap to try again.")
        }
    }

    private var savedMark: some View {
        Image(systemName: "checkmark.circle.fill")
            .foregroundColor(.green)
            .accessibilityLabel("Saved on this phone")
    }

    private var downloadButtonDisabled: Bool {
        if !device.isConnected { return true }
        // #1076: one transfer at a time — do not offer the tap that would
        // have wedged the first row.
        if device.isBusyWithFile || waits { return true }
        let state = device.getDownloadState(for: file.name)
        return state == .downloading || state == .generatingCSV || state == .completed
    }
}

extension BLEDevice {
    /// Why a download from this board failed, as its newest data has it.
    func downloadFailureText(_ reason: DownloadFailure) -> String {
        FilesText.failure(reason, baseStation: isBaseStation, hasReceivedTelemetry: hasReceivedTelemetry,
                          railOn: telemetry.pwr_pin_on, state: telemetry.state)
    }
}

/// The file on its way: how much of it is here, how long it still takes, and
/// that it can't be stopped.
struct DownloadProgressCard: View {
    @ObservedObject var device: BLEDevice
    /// It comes and goes with the card, so each file is measured on its own.
    @State private var rate = TransferRate()

    private var total: Int { device.downloadExpectedSize }
    private var received: Int { Int((device.downloadProgress * Double(total)).rounded()) }

    var body: some View {
        VStack(alignment: .leading, spacing: 8) {
            Text("Downloading \(title)")
                .font(.subheadline)
                .foregroundColor(.secondary)
            ProgressView(value: device.downloadProgress)
                .progressViewStyle(LinearProgressViewStyle())
            if total > 0 {
                Text(FilesText.progress(received: received, total: total,
                                        secondsLeft: rate.secondsLeft(total: total)))
                    .font(.subheadline.monospacedDigit())
            }
            Text(FilesText.cannotStop(baseStation: device.isBaseStation, started: true))
                .font(.caption)
                .foregroundColor(.secondary)
                .fixedSize(horizontal: false, vertical: true)
        }
        .frame(maxWidth: .infinity, alignment: .leading)
        .onAppear { noteRate() }
        .onChange(of: device.downloadProgress) { _ in noteRate() }
    }

    private func noteRate() {
        rate.note(Double(DispatchTime.now().uptimeNanoseconds) / 1e9, received: received)
    }

    private var title: String {
        device.downloadingFilename.map { FileInfo(name: $0, size: 0).displayTitle } ?? "file"
    }
}

// Preview requires a connected BLEDevice — omitted for now.

// MARK: - Share Helper (presents UIActivityViewController via UIKit to avoid SwiftUI .sheet blank screen)

struct ShareHelper {
    /// Share items. File URLs (usually from Documents/CSVCache or
    /// Documents/BinaryCache) are first copied into the app's
    /// temporaryDirectory — LaunchServices can't reliably access
    /// app-private cache subdirectories (Code=256 / Code=-10814), which
    /// otherwise stalls the share sheet and spams the log. See #67.
    ///
    /// Each URL is then wrapped in a `FlightFileItemSource` that:
    ///  - declares an explicit UTType (skips LaunchServices'
    ///    extension-based type inference)
    ///  - returns a nil Quick Look thumbnail (suppresses preview
    ///    generation for the multi-MB CSV, which dominates first-share
    ///    latency after a fresh install)
    ///  - supplies a Mail-friendly subject derived from the filename
    ///
    /// Non-URL items pass through untouched.
    ///
    /// The copies go when the sheet closes, those of an AirDrop at the app's
    /// next start.
    static func share(items: [Any]) {
        guard let windowScene = UIApplication.shared.connectedScenes.first as? UIWindowScene,
              let rootVC = windowScene.windows.first?.rootViewController else { return }

        // Walk up to the topmost presented controller
        var topVC = rootVC
        while let presented = topVC.presentedViewController {
            topVC = presented
        }
        topVC.present(sheet(for: items), animated: true)
    }

    /// #2210: share saved flights. A rocket's flight goes as one flight file
    /// (.trflight) with its log, its summary and its base station logs in it;
    /// a base station's log, and a flight saved without its log, go as the
    /// files they are.
    static func share(flights: [CachedFlight]) {
        guard let windowScene = UIApplication.shared.connectedScenes.first as? UIWindowScene,
              let rootVC = windowScene.windows.first?.rootViewController else { return }
        var topVC = rootVC
        while let presented = topVC.presentedViewController {
            topVC = presented
        }
        topVC.present(sheet(forFlights: flights), animated: true)
    }

    /// The sheet for saved flights, with each flight file written.
    static func sheet(forFlights flights: [CachedFlight]) -> UIActivityViewController {
        let folder = try? TemporaryFlightFiles.makeFolder(for: .share)
        var sources: [Any] = []
        var asFiles: [CachedFlight] = []
        for flight in flights {
            if let folder, let url = flightFile(of: flight, in: folder) {
                sources.append(FlightFileItemSource(fileURL: url, utType: utType(for: url.pathExtension)))
            } else {
                asFiles.append(flight)
            }
        }
        return sheet(of: sources + prepared(asFiles.files, in: folder), cleaning: folder)
    }

    /// The flight's file, written in `folder`; nil where the flight does not
    /// go as one (CachedFlight.flightFile) or the file could not be written.
    private static func flightFile(of flight: CachedFlight, in folder: URL) -> URL? {
        guard let parts = flight.flightFile else { return nil }
        let url = folder.appendingPathComponent(FlightFile.name(forLog: parts.log))
        do {
            try FlightFile.write(parts, madeBy: FlightFile.madeBy, to: url)
            return url
        } catch {
            print("ShareHelper: no flight file for \(flight.name): \(error)")
            return nil
        }
    }

    /// The sheet, with the copies it hands out made.
    static func sheet(for items: [Any]) -> UIActivityViewController {
        let folder = try? TemporaryFlightFiles.makeFolder(for: .share)
        return sheet(of: prepared(items, in: folder), cleaning: folder)
    }

    /// File URLs as copies in `folder`, each with its type declared.
    private static func prepared(_ items: [Any], in folder: URL?) -> [Any] {
        items.map { item -> Any in
            guard let url = item as? URL, url.isFileURL else { return item }
            let shareURL = folder.flatMap { copy(url, to: $0) } ?? url
            return FlightFileItemSource(fileURL: shareURL,
                                        utType: utType(for: shareURL.pathExtension))
        }
    }

    private static func sheet(of preparedItems: [Any], cleaning folder: URL?) -> UIActivityViewController {
        let activityVC = UIActivityViewController(
            activityItems: preparedItems,
            applicationActivities: nil
        )
        activityVC.completionWithItemsHandler = { [weak activityVC] activity, _, _, _ in
            // It may still be sending: iOS doesn't say when it has read the
            // files.
            if activity == .airDrop { return }
            // iOS can call this while the sheet is still up, when the person
            // backs out of one way to share, and they can pick another then.
            // WebKit's share sheet tells the two apart like this as well.
            if let activityVC, activityVC.presentingViewController != nil,
               !activityVC.isBeingDismissed { return }
            if let folder { try? FileManager.default.removeItem(at: folder) }
        }
        return activityVC
    }

    /// Copy a source file URL into the share's folder, preserving filename +
    /// extension. Returns the copy's URL on success, or nil on failure (in
    /// which case callers fall back to the original URL).
    private static func copy(_ src: URL, to folder: URL) -> URL? {
        let dst = folder.appendingPathComponent(src.lastPathComponent)
        do {
            try FileManager.default.copyItem(at: src, to: dst)
            return dst
        } catch {
            print("ShareHelper.copy failed for \(src.lastPathComponent): \(error)")
            return nil
        }
    }

    /// Map a filename extension to a UTType. Declared explicitly for the
    /// flight-data file types so LaunchServices doesn't need to infer them.
    private static func utType(for pathExtension: String) -> UTType {
        switch pathExtension.lowercased() {
        case "csv":  return .commaSeparatedText
        case "json": return .json
        case "bin":  return .data
        case FlightFile.fileExtension:
            return UTType(exportedAs: FlightFile.typeIdentifier, conformingTo: .data)
        default:     return UTType(filenameExtension: pathExtension) ?? .data
        }
    }
}

/// UIActivityItemSource wrapper used by ShareHelper. See the doc comment on
/// ShareHelper.share for rationale. Minimal overrides — just enough to
/// declare a UTType up front and suppress the Quick Look thumbnail that
/// otherwise blocks first-share latency while iOS renders the full CSV.
final class FlightFileItemSource: NSObject, UIActivityItemSource {
    // The swiftlang/swift#87316 workaround, see BLEFleet.
    nonisolated deinit {}

    let fileURL: URL
    let declaredUTType: UTType

    init(fileURL: URL, utType: UTType) {
        self.fileURL = fileURL
        self.declaredUTType = utType
    }

    // Placeholder shown while the activity picker is being built. Returning
    // the file URL lets the picker know what kind of thing is being shared
    // without triggering a full file read.
    func activityViewControllerPlaceholderItem(_ activityViewController: UIActivityViewController) -> Any {
        return fileURL
    }

    // Actual item once an activity is selected.
    func activityViewController(_ activityViewController: UIActivityViewController,
                                itemForActivityType activityType: UIActivity.ActivityType?) -> Any? {
        return fileURL
    }

    // Pre-declared UTI — skips LaunchServices' extension-based inference,
    // which is what's logging the Code=-10814 noise.
    func activityViewController(_ activityViewController: UIActivityViewController,
                                dataTypeIdentifierForActivityType activityType: UIActivity.ActivityType?) -> String {
        return declaredUTType.identifier
    }

    // Default email subject — Mail uses this when the share destination is Mail.
    func activityViewController(_ activityViewController: UIActivityViewController,
                                subjectForActivityType activityType: UIActivity.ActivityType?) -> String {
        return fileURL.deletingPathExtension().lastPathComponent
    }

    // Return nil thumbnail — iOS otherwise reads + renders the multi-MB CSV
    // for a preview, which is the bulk of first-share latency.
    func activityViewController(_ activityViewController: UIActivityViewController,
                                thumbnailImageForActivityType activityType: UIActivity.ActivityType?,
                                suggestedSize size: CGSize) -> UIImage? {
        return nil
    }
}
