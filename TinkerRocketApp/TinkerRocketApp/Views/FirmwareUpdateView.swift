//
//  FirmwareUpdateView.swift
//  TinkerRocketApp
//
//  OTA firmware update flow — pick a .bin from Files, push it over BLE,
//  wait for device reboot, confirm the new firmware version.
//
//  Phase 2 (#8): scoped to Base Station only via the call-site gate in
//  SettingsView. Phase 3 will drop the gate to include the Out Computer.
//

import SwiftUI
import UniformTypeIdentifiers
import CryptoKit

struct FirmwareUpdateView: View {
    /// The device the screen was opened on. Only its peripheral is used; the
    /// screen itself runs on the fleet's live instance (see body).
    let device: BLEDevice
    @EnvironmentObject var fleet: BLEFleet

    /// OTASession lives on BLEFleet (not BLEDevice) because BLEFleet
    /// destroys+recreates BLEDevice on every BLE disconnect/reconnect —
    /// including the post-OTA reboot cycle. Same pattern as #140's
    /// lastValidRocketFixes. The fleet returns the same session instance
    /// for this peripheral across reconnects, so the .verified result
    /// survives the view being torn down + re-shown. See #15 second pass.
    ///
    /// The device is re-resolved for the same reason. Settings hands in the
    /// instance it was opened with, and an out-computer flash reboots the OC,
    /// so that instance goes dead mid-screen. Held directly, it kept the Flash
    /// button disabled (`isConnected` false for good) for the FC flash that
    /// follows, until the operator left Settings and came back (2026-10-16).
    var body: some View {
        let live = fleet.liveDevice(for: device)
        FirmwareUpdateContent(device: live, session: fleet.otaSession(for: live),
                              rocket: fleet.rocketUpdateSession(for: live))
    }
}

private struct FirmwareUpdateContent: View {
    /// The fleet's live instance, swapped in by FirmwareUpdateView after a
    /// reconnect. The @State below (picked file, target, verdict) survives
    /// the swap; only what is read off the device changes.
    @ObservedObject var device: BLEDevice
    @ObservedObject var session: OTASession
    /// The whole-rocket update (docs/plans/rocket-firmware-bundle.md), built
    /// on `session`: its transfers are this screen's OTA runs.
    @ObservedObject var rocket: RocketUpdateSession
    @StateObject private var pairPick = RocketUpdatePick()
    /// The one file importer serves both sources: two files for the whole
    /// rocket, one for a single computer.
    @State private var pickingPair = false
    /// "One computer at a time", folded away for a rocket: the whole-rocket
    /// update is the one to use.
    @State private var showSingle = false
    @State private var showingFilePicker = false
    @State private var pickedFileURL: URL?
    @State private var pickedFileSize: Int = 0
    @State private var pickedFileName: String = ""
    @State private var pickedFileSha: String = ""   // SHA-256 of the picked file, for build-machine comparison
    @State private var targetIsFC = false   // #14: relay the OTA to the Flight Computer via the OC
    // #773: what the picked image actually IS, checked before a byte goes over
    // BLE. Recomputed when the target changes, because the expected program
    // depends on which unit is being flashed.
    @State private var pickedFileData: Data?
    @State private var imageVerdict: EspImageVerdict?

    // #773 step 4c: the other way to get an image — a published release,
    // instead of a file the operator had to build or be sent. It ends by
    // adopting the download as the picked file, so a downloaded image and a
    // hand-picked one go through exactly the same verdict and flash path.
    @StateObject private var catalog = FirmwareCatalogSession()

    // The screen scrolls. It was a bare VStack, and on a 402 x 874 pt phone
    // (iPhone 17) it stops fitting once a file is picked and a flash runs.
    // SwiftUI then squeezed it instead: the Device box slid under the nav bar,
    // Cancel and Try again fell off the bottom of the screen, and the rollback
    // and failure messages were cut to one line (2026-12-04).
    var body: some View {
        ScrollViewReader { proxy in
            ScrollView {
                content
                    .padding()
                    .frame(maxWidth: .infinity, alignment: .leading)
            }
            // A result block is taller than the Flash button it replaces, so
            // each new phase scrolls its status into view. Keyed on the phase,
            // not the state: the upload's byte count changes on every chunk,
            // and following it would drag the screen down while the user
            // reads the image details above.
            .onChange(of: statusPhase) { phase in
                guard phase != .idle else { return }
                withAnimation { proxy.scrollTo(Self.statusAnchor, anchor: .bottom) }
            }
        }
        .navigationTitle("Firmware update")
        .navigationBarTitleDisplayMode(.inline)
        .fileImporter(
            isPresented: $showingFilePicker,
            allowedContentTypes: [.data, UTType(filenameExtension: "bin") ?? .data],
            allowsMultipleSelection: pickingPair
        ) { result in
            if pickingPair {
                pairPick.load(result, device: device)
            } else {
                handleFileImport(result)
            }
        }
    }

    private var content: some View {
        VStack(alignment: .leading, spacing: 16) {

            // ----- Current device state -----
            GroupBox("Device") {
                LabeledRow(label: "Name", value: device.displayName)
                LabeledRow(label: "Hardware ID", value: device.unitID.isEmpty ? "—" : device.unitID)
                // Which computer a version belongs to is said in its words, and
                // a version not heard yet reads the same on both rows (#2157,
                // GAP-U7).
                LabeledRow(label: UpdateScreenText.firmwareLabel(device.isBaseStation ? .baseStation : .outComputer),
                           value: device.firmwareVersion.isEmpty ? UpdateScreenText.versionNotReported
                                                                 : device.firmwareVersion,
                           mono: true)
                // FC firmware is relayed by the OC (#8 Phase 4). Shown for every
                // rocket so the user can watch both flip during a whole-rocket
                // update (or stay put on a rollback) — the OC's own version
                // above never changes on an FC-only OTA.
                if !device.isBaseStation {
                    LabeledRow(label: UpdateScreenText.firmwareLabel(.flightComputer),
                               value: device.fcFirmwareVersion.isEmpty ? UpdateScreenText.versionNotReported
                                                                       : device.fcFirmwareVersion,
                               mono: true)
                }
                LabeledRow(label: "Connection", value: device.isConnected ? "Connected" : "Disconnected")
            }

            if device.isBaseStation {
                singleComputer
            } else {
                RocketUpdateSection(device: device, session: rocket, ota: session,
                                    pick: pairPick,
                                    choosePair: {
                                        pickingPair = true
                                        showingFilePicker = true
                                    })
                DisclosureGroup("One computer at a time", isExpanded: $showSingle) {
                    VStack(alignment: .leading, spacing: 16) { singleComputer }
                        .padding(.top, 8)
                }
                // A rocket run drives this screen's OTA session; a second
                // flash started from here between its steps would break it.
                .disabled(rocket.isRunning)
            }
        }
    }

    /// The single-computer update: pick one image, pick the computer, flash.
    @ViewBuilder
    private var singleComputer: some View {
            // ----- Picked-file summary -----
            GroupBox("Firmware image") {
                if let url = pickedFileURL {
                    LabeledRow(label: "File", value: pickedFileName)
                    LabeledRow(label: "Size", value: "\(pickedFileSize) B · \(byteCountString(pickedFileSize))")
                    LabeledRow(label: "Path", value: url.lastPathComponent, mono: true)
                    if !pickedFileSha.isEmpty {
                        LabeledRow(label: "SHA-256",
                                   value: String(pickedFileSha.prefix(16)),
                                   mono: true)
                    }
                } else {
                    Text("No file selected")
                        .foregroundColor(.secondary)
                        .font(.subheadline)
                }
                if let verdict = imageVerdict {
                    imageVerdictView(verdict)
                }
                Button(action: { pickingPair = false; showingFilePicker = true }) {
                    HStack {
                        Image(systemName: "doc.badge.plus")
                        Text(pickedFileURL == nil ? "Choose .bin…" : "Choose a different file…")
                    }
                }
                .buttonStyle(.bordered)
                .padding(.top, 4)
                .disabled(isInProgress)

                Divider().padding(.vertical, 4)
                catalogView
            }

            // ----- Target picker (#14) -----
            // A rocket's BLE peer is the Out Computer, which can relay an OTA
            // over the OC↔FC link to the Flight Computer. (The Base Station has
            // no FC, so it only ever flashes itself.)
            if !device.isBaseStation {
                GroupBox("Target") {
                    Picker("Target", selection: $targetIsFC) {
                        // Named, not "This device": the picker only appears for a
                        // rocket, whose BLE peer IS the Out Computer, and the
                        // choice that matters is OC vs FC — "this device" made the
                        // default read as "the whole rocket".
                        Text("Out Computer").tag(false)
                        Text("Flight Computer").tag(true)
                    }
                    .pickerStyle(.segmented)
                    .disabled(isInProgress)
                    .onChange(of: targetIsFC) { _ in revalidateImage() }
                }
            }

            // ----- Action / status block -----
            statusBlock
                .id(Self.statusAnchor)

            // Advice for a run still to come or under way; a finished one has
            // its own words above. The same line as Android's (#2157, GAP-U8).
            if !isTerminalState {
                Text(UpdateScreenText.keepNear(
                        isInProgress ? session.unit
                                     : UpdateUnit.of(targetIsFC: targetIsFC, isBaseStation: device.isBaseStation)))
                    .font(.footnote)
                    .foregroundColor(.secondary)
                    .fixedSize(horizontal: false, vertical: true)
            }
    }

    // MARK: - Action / status

    private static let statusAnchor = "status"

    /// `session.state` without its payload: which status block is showing.
    private enum StatusPhase: Equatable {
        case idle, loading, uploading, verifying, rebooting, verified, rollbackDetected
        case versionNotReported, failed
    }

    private var statusPhase: StatusPhase {
        switch session.state {
        case .idle:             return .idle
        case .loading:          return .loading
        case .uploading:        return .uploading
        case .verifying:        return .verifying
        case .rebooting:        return .rebooting
        case .verified:         return .verified
        case .rollbackDetected: return .rollbackDetected
        case .versionNotReported: return .versionNotReported
        case .failed:           return .failed
        }
    }

    @ViewBuilder
    private var statusBlock: some View {
        switch session.state {
        case .idle:
            flashButton

        // The words are the two apps' own (`UpdateScreenText`, #2157 GAP-U7
        // and GAP-U8), and name the unit the RUN is for: the Target picker
        // above can have moved since it started.
        case .loading:
            ProgressView(UpdateScreenText.reading)
                .frame(maxWidth: .infinity)

        case .uploading(let sent, let total):
            VStack(alignment: .leading, spacing: 8) {
                HStack {
                    Text(UpdateScreenText.sending).font(.subheadline)
                    Spacer()
                    Text("\(byteCountString(sent)) / \(byteCountString(total))")
                        .font(.caption.monospacedDigit())
                        .foregroundColor(.secondary)
                }
                ProgressView(value: Double(sent), total: Double(total))
                    .progressViewStyle(LinearProgressViewStyle())
                cancelButton
            }

        case .verifying:
            VStack(alignment: .leading, spacing: 8) {
                waiting(UpdateScreenText.checking(session.unit))
                cancelButton
            }

        case .rebooting:
            // #1337: an FC relay never drops this link — the peer is the
            // out computer, which stays up while the FC reboots behind it.
            // Promising a reconnect there misdescribes the wait.
            waiting(UpdateScreenText.restarting(
                session.unit,
                reconnectS: Int(OTATimeouts.seconds(.reconnect, targetIsFC: session.targetIsFC))))

        case .verified(let newVersion):
            VStack(alignment: .leading, spacing: 8) {
                HStack {
                    Image(systemName: "checkmark.seal.fill").foregroundColor(.green)
                    Text(UpdateScreenText.updated).font(.headline)
                }
                LabeledRow(label: UpdateScreenText.previous, value: session.preFlashFirmwareVersion, mono: true)
                LabeledRow(label: UpdateScreenText.nowRunning, value: newVersion, mono: true)
                flashButton
            }

        case .rollbackDetected(let version):
            VStack(alignment: .leading, spacing: 8) {
                HStack {
                    Image(systemName: "arrow.uturn.backward.circle.fill").foregroundColor(.orange)
                    Text(UpdateScreenText.wentBackTitle).font(.headline)
                }
                Text(UpdateScreenText.wentBack(session.unit, version: version))
                    .font(.subheadline).foregroundColor(.secondary)
                    .fixedSize(horizontal: false, vertical: true)
                flashButton
            }

        case .versionNotReported(let sentVersion):
            VStack(alignment: .leading, spacing: 8) {
                HStack {
                    Image(systemName: "questionmark.circle.fill").foregroundColor(.orange)
                    Text(UpdateScreenText.notReportedTitle).font(.headline)
                }
                Text(UpdateScreenText.notReported(session.unit))
                    .font(.subheadline).foregroundColor(.secondary)
                    .fixedSize(horizontal: false, vertical: true)
                if !sentVersion.isEmpty {
                    LabeledRow(label: "Sent", value: sentVersion, mono: true)
                }
                flashButton
            }

        case .failed(let reason, let detail):
            VStack(alignment: .leading, spacing: 8) {
                HStack {
                    Image(systemName: "xmark.octagon.fill").foregroundColor(.red)
                    Text(UpdateScreenText.failed).font(.headline)
                }
                Text(reason).font(.subheadline)
                    .fixedSize(horizontal: false, vertical: true)
                // The retry below is off while the link is down, and the app
                // never reconnects by itself: say why, or the greyed button
                // reads as a broken app.
                if let hint = OTAReconnectHint.forFailedUpdate(isConnected: device.isConnected) {
                    Label(hint, systemImage: "exclamationmark.triangle")
                        .font(.subheadline)
                        .foregroundColor(.orange)
                        .fixedSize(horizontal: false, vertical: true)
                }
                // The unit's own word, small, for whoever is asked to help
                // (#2157, GAP-U7).
                if let detail {
                    Text(detail)
                        .font(.caption.monospaced())
                        .foregroundColor(.secondary)
                        .fixedSize(horizontal: false, vertical: true)
                        .textSelection(.enabled)
                }
                flashButton
            }
        }
    }

    /// A spinner beside its line, not ProgressView("…"): inside the ScrollView
    /// the labelled form drops a label too long for one line on a 402 pt
    /// phone and shows a bare spinner.
    private func waiting(_ text: String) -> some View {
        HStack(alignment: .top, spacing: 8) {
            ProgressView()
            Text(text)
                .font(.subheadline)
                .foregroundColor(.secondary)
                .fixedSize(horizontal: false, vertical: true)
        }
    }

    // The Flash action, shown in .idle and (greyed) in the terminal states.
    // After a result it's disabled — choosing a file (which re-arms the
    // session, see handleFileImport) is the explicit way to start the next
    // flash, so there's no separate "flash another firmware" reset button.
    private var flashButton: some View {
        // What keeps it off, and the question it asks first, are the button's
        // own (#2157, GAP-U2).
        ComputerFlashButton(device: device,
                            targetIsFC: targetIsFC,
                            hasFile: pickedFileURL != nil,
                            imageRefused: imageVerdict?.isRefusal ?? false,
                            completed: isCompletedState,
                            failed: isFailedState,
                            start: startFlash)
    }

    // #773: what the image says it is, and whether it belongs on this unit.
    @ViewBuilder
    private func imageVerdictView(_ verdict: EspImageVerdict) -> some View {
        VStack(alignment: .leading, spacing: 4) {
            if let img = verdict.image {
                LabeledRow(label: "Program", value: img.projectName, mono: true)
                LabeledRow(label: "Version", value: img.version, mono: true)
                LabeledRow(label: "Built for", value: img.chipName)
                LabeledRow(label: "Built", value: "\(img.buildDate) \(img.buildTime)")
            }
            switch verdict {
            case .ok:
                Label("Matches this unit", systemImage: "checkmark.seal")
                    .font(.footnote).foregroundColor(.green)
            case .warn(_, let why):
                Label(why, systemImage: "exclamationmark.triangle")
                    .font(.footnote).foregroundColor(.orange)
            case .refuse(_, let why):
                Label(why, systemImage: "xmark.octagon")
                    .font(.footnote).foregroundColor(.red)
            }
        }
        .padding(.top, 4)
    }

    /// Which program the connected unit should be running, and the chip it is
    /// on. The flight computer's chip differs by board (ESP32-P4 on V9, S3 on
    /// the mini), so it is left unchecked rather than warning on every mini.
    private var expectedProject: String {
        if device.isBaseStation { return EspImage.projectBS }
        return targetIsFC ? EspImage.projectFC : EspImage.projectOC
    }
    private var expectedChipId: Int? {
        if device.isBaseStation { return 0x0009 }
        return targetIsFC ? nil : 0x0009
    }

    private func revalidateImage() {
        guard let data = pickedFileData else { imageVerdict = nil; return }
        // #773 step 2: the provisioned revision is the board's own answer and
        // beats the running version, which is the image's claim about itself.
        imageVerdict = EspImage.check(data,
                                      expectedProject: expectedProject,
                                      expectedChipId: expectedChipId,
                                      runningVersion: targetIsFC
                                          ? device.fcFirmwareVersion
                                          : device.firmwareVersion,
                                      provisionedBoard: targetIsFC
                                          ? device.fcBoardRev
                                          : device.ocBoardRev)
    }

    private var isTerminalState: Bool {
        switch session.state {
        case .verified, .rollbackDetected, .versionNotReported, .failed: return true
        default: return false
        }
    }

    private var isFailedState: Bool {
        if case .failed = session.state { return true }
        return false
    }

    /// Terminal AND the image reached the device — the cases where re-flashing
    /// the same file is not what the user wants. `.failed` is deliberately
    /// excluded: retrying is exactly what they want.
    private var isCompletedState: Bool {
        switch session.state {
        case .verified, .rollbackDetected, .versionNotReported: return true
        default: return false
        }
    }

    private var cancelButton: some View {
        Button(role: .destructive, action: { session.cancel() }) {
            Text("Cancel")
        }
        .buttonStyle(.bordered)
    }

    private var isInProgress: Bool {
        switch session.state {
        case .idle, .verified, .rollbackDetected, .versionNotReported, .failed: return false
        default: return true
        }
    }

    // MARK: - Published releases (#773 step 4c)

    /// The published-release source, rendered from `catalog.state` and nothing
    /// else.
    ///
    /// Every image the release holds for this unit is listed, not just the
    /// best one. The catalog ranks a matching board first and an unsuffixed
    /// image second, but it deliberately refuses to DEFAULT to a revision this
    /// board is not — so when `best` is nil the list is still here for a
    /// deliberate choice, with the reason said out loud rather than an empty
    /// panel.
    @ViewBuilder
    private var catalogView: some View {
        switch catalog.state {
        case .idle:
            Button(action: startCheck) {
                HStack {
                    Image(systemName: "arrow.down.circle")
                    Text("Check for a published release…")
                }
            }
            .buttonStyle(.bordered)
            .disabled(isInProgress)

        case .checking:
            HStack(spacing: 8) { ProgressView(); Text("Looking for a release…").font(.subheadline) }

        case .ready(let release, let images, let best, let alreadyRunning, let boardKnown,
                    let offline, let held):
            VStack(alignment: .leading, spacing: 6) {
                Text("Release \(release.tag)").font(.subheadline)
                if offline {
                    // The images are real and still verified on the way out; it
                    // is the CATALOG that may be older than what has since been
                    // published, and the operator should know which they are
                    // looking at rather than assume it is current.
                    Text("Offline: showing what this phone saved earlier. A newer release may exist.")
                        .font(.caption).foregroundColor(.secondary)
                }
                if alreadyRunning {
                    // Not hidden and not blocked: re-flashing the running
                    // version is a legitimate repair. It just should not look
                    // like an update when it is not one.
                    Text("This unit already runs this build, so this is a re-flash, not an update.")
                        .font(.caption).foregroundColor(.secondary)
                }
                if best == nil {
                    // Different problem, different sentence: an unknown board
                    // cannot be ranked at all, and guessing there recommended
                    // the mini's image to a V9 (#773, bench 2026-09-10).
                    Text(boardKnown
                         ? "Nothing in this release is built for this board. Choose one only if you know it fits."
                         : "This unit hasn't reported its board revision. Choose the image that matches your hardware.")
                        .font(.caption).foregroundColor(.red)
                }
                ForEach(images, id: \.file) { img in
                    Button { catalog.download(img) } label: {
                        HStack {
                            if img == best { Image(systemName: "checkmark") }
                            Text("\(img.summary) · \(byteCountString(Int(img.sizeBytes)))"
                                 // What is already on the phone, so the operator
                                 // can see at a glance what a dead signal still
                                 // leaves them.
                                 + (held.contains(img.sha256) ? " · on this phone" : ""))
                                .font(.caption)
                            Spacer()
                        }
                    }
                    .buttonStyle(.bordered)
                    .disabled(isInProgress)
                }
                HStack {
                    // The "do this at home" action, which is what makes a field
                    // with no signal survivable at all.
                    Button("Download all for offline use") { catalog.prefetch(images) }
                        .font(.caption)
                    Button("Cancel") { catalog.reset() }.font(.caption)
                }
            }

        case .downloading(let image):
            HStack(spacing: 8) {
                ProgressView()
                Text("Downloading \(image.file)…").font(.subheadline)
            }

        case .prefetching(let image, let index, let total):
            HStack(spacing: 8) {
                ProgressView()
                Text("Downloading \(index) of \(total): \(image.file)…").font(.subheadline)
            }

        case .prefetched(_, let stored, let failed, let bytesHeld):
            VStack(alignment: .leading, spacing: 4) {
                Text("\(stored) image(s) ready offline · \(byteCountString(Int(bytesHeld))) on this phone")
                    .font(.caption)
                if !failed.isEmpty {
                    // Named rather than counted: knowing WHICH one is missing is
                    // what lets someone retry the one that matters before leaving.
                    Text("Could not download: \(failed.joined(separator: ", "))")
                        .font(.caption).foregroundColor(.red)
                }
                Button("Back to the list", action: startCheck).font(.caption)
            }

        // Terminal only for an instant: adoptDownload picks the bytes up and
        // resets the session.
        case .downloaded(let release, let image, let bytes):
            Text("Downloaded \(image.file)").font(.caption)
                .onAppear { adoptDownload(release: release, image: image, bytes: bytes) }

        case .failed(let reason):
            VStack(alignment: .leading, spacing: 4) {
                Text(reason).font(.caption).foregroundColor(.red)
                Button("Try again", action: startCheck).font(.caption)
            }
        }
    }

    private func startCheck() {
        catalog.check(
            expectedProject: expectedProject,
            provisionedBoard: targetIsFC ? device.fcBoardRev : device.ocBoardRev,
            runningVersion: targetIsFC ? device.fcFirmwareVersion : device.firmwareVersion
        )
    }

    /// Adopt a verified download as the picked file.
    ///
    /// Routing a download through the same fields as a hand-picked file means
    /// EspImage.check reads the DOWNLOADED image's own header, so the manifest
    /// that described it is never the last word on what is about to be flashed.
    /// The temp file is what makes the picked-file UI (name, size, the Flash
    /// gate) work; since #812 the flash itself goes from `bytes` rather than a
    /// re-read of that file, so the verified bytes and the sent bytes are one
    /// and the same on this path too.
    private func adoptDownload(release: FirmwareRelease, image: FirmwareImage, bytes: Data) {
        let url = FileManager.default.temporaryDirectory
            .appendingPathComponent(image.file)
        do {
            try bytes.write(to: url, options: .atomic)
        } catch {
            catalog.reset()
            return
        }
        pickedFileURL = url
        pickedFileName = "\(image.file) (\(release.tag))"
        pickedFileSize = bytes.count
        pickedFileSha = Data(SHA256.hash(data: bytes)).map { String(format: "%02x", $0) }.joined()
        pickedFileData = bytes
        revalidateImage()
        if isTerminalState { session.reset() }
        catalog.reset()
    }

    // MARK: - File picker

    private func handleFileImport(_ result: Result<[URL], Error>) {
        switch result {
        case .success(let urls):
            guard let url = urls.first else { return }
            pickedFileURL = url
            pickedFileName = url.lastPathComponent
            // Size: peek with security-scoped access
            let didOpen = url.startAccessingSecurityScopedResource()
            defer { if didOpen { url.stopAccessingSecurityScopedResource() } }
            if let attrs = try? FileManager.default.attributesOfItem(atPath: url.path),
               let size = attrs[.size] as? Int {
                pickedFileSize = size
            } else {
                pickedFileSize = 0
            }
            // Hash the picked file up front and show it. A `sha_mismatch` from
            // the device says the bytes it received differ from the bytes we
            // hashed — but NOT whether the file on the phone was already wrong
            // (bad copy off the Mac) or the BLE transfer corrupted it. Reading
            // this against the build machine's sha256sum separates the two
            // before committing to a multi-minute flash.
            //
            // #812: read it ONCE, into a heap buffer, and flash that same
            // buffer (see startFlash). Two separate things were wrong with the
            // old shape. `Data(contentsOf:)` can memory-map, so an
            // iCloud-backed file the OS re-materializes reads back different
            // after it was hashed — the leading hypothesis for the one
            // unreproduced sha_mismatch, and the reason for the post-pump
            // re-hash in OTASession step 4b. And the session then re-read the
            // URL at flash time, so the SHA displayed here — the one the
            // operator checks against the build machine — was never the SHA of
            // the bytes actually sent. A second read that differed would have
            // flashed unverified bytes with every check still green, which is
            // the dangerous direction to be silent in.
            //
            // FileHandle.readToEnd() copies into memory with no mapping behind
            // it, which is also what the Android twin has always done
            // (contentResolver.openInputStream(uri).readBytes(), one read).
            do {
                let handle = try FileHandle(forReadingFrom: url)
                defer { try? handle.close() }
                let data = try handle.readToEnd() ?? Data()
                pickedFileSha = Data(SHA256.hash(data: data))
                    .map { String(format: "%02x", $0) }.joined()
                pickedFileData = data
            } catch {
                pickedFileSha = ""
                pickedFileData = nil
            }
            revalidateImage()   // #773
            // Re-arm after a completed/failed run: clearing the terminal state
            // back to .idle re-enables the Flash button for this new file.
            if isTerminalState { session.reset() }
        case .failure(let error):
            print("File picker error: \(error)")
        }
    }

    private func startFlash() {
        guard let url = pickedFileURL else { return }
        // Retry after a failure: clear the terminal state first so the run
        // starts from .idle. Without this the previous .failed reason would
        // linger behind the new attempt's progress.
        if isTerminalState { session.reset() }
        // #812: flash the bytes that were hashed at pick time, not a fresh read
        // of the file. The SHA on screen — the one compared against the build
        // machine before committing to a multi-minute flash — is this buffer's,
        // and so is the EspImage verdict from revalidateImage(); re-reading the
        // URL here would re-open the gap between what was verified and what is
        // sent. The URL path stays for the case where the pick-time read failed
        // outright, so a read error still reports itself through the session's
        // own "Could not read file" state rather than silently flashing nothing.
        if let data = pickedFileData {
            session.start(data: data, targetIsFC: targetIsFC)
        } else {
            session.start(fileURL: url, targetIsFC: targetIsFC)
        }
    }

    private func byteCountString(_ bytes: Int) -> String {
        ByteCountFormatter.string(fromByteCount: Int64(bytes), countStyle: .binary)
    }
}

private struct LabeledRow: View {
    let label: String
    let value: String
    var mono: Bool = false

    var body: some View {
        HStack(alignment: .firstTextBaseline) {
            Text(label).foregroundColor(.secondary)
            Spacer()
            Text(value)
                .font(mono ? .body.monospaced() : .body)
                .multilineTextAlignment(.trailing)
                .lineLimit(2)
        }
    }
}
