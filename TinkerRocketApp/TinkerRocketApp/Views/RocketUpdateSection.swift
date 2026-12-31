//
//  RocketUpdateSection.swift
//  TinkerRocketApp
//
//  "Update the board" on the firmware screen: pick the out computer's and the
//  flight computer's images together and update both in one run
//  (docs/plans/rocket-firmware-bundle.md). Android twin: the rocket update
//  card in FirmwareUpdateScreen.kt.
//

import Combine
import SwiftUI

/// Two picked files, read once and sorted into a pair. Owned by the firmware
/// screen, which has the one file importer (SwiftUI shows only one per
/// hierarchy).
@MainActor
final class RocketUpdatePick: ObservableObject {

    nonisolated deinit {}

    struct Pair {
        let oc: Data
        let fc: Data
        let ocImage: EspAppImage
        let fcImage: EspAppImage
        let ocVerdict: EspImageVerdict
        let fcVerdict: EspImageVerdict
        /// Where the pair came from, for the card: the files picked, a
        /// .trfw's name and tag, or a release.
        let source: String

        var target: RocketUpdateTarget {
            RocketUpdateTarget(ocVersion: ocImage.version, fcVersion: fcImage.version)
        }
        var refused: Bool { ocVerdict.isRefusal || fcVerdict.isRefusal }
    }

    @Published private(set) var pair: Pair?
    @Published private(set) var error: String?

    func clear() {
        pair = nil
        error = nil
    }

    /// Read the picked files and check them against the connected rocket:
    /// a .trfw, or the two .bin files.
    func load(_ result: Result<[URL], Error>, device: BLEDevice) {
        pair = nil
        error = nil
        guard case .success(let urls) = result else { return }
        // Read each once, into memory, and flash those same bytes (#812).
        var datas: [Data] = []
        for url in urls {
            let open = url.startAccessingSecurityScopedResource()
            defer { if open { url.stopAccessingSecurityScopedResource() } }
            guard let handle = try? FileHandle(forReadingFrom: url),
                  let data = try? handle.readToEnd() else {
                error = "Could not read \(url.lastPathComponent)."
                return
            }
            try? handle.close()
            datas.append(data)
        }
        if datas.count == 1, let url = urls.first,
           RocketPackage.looksLikePackage(datas[0])
            || url.pathExtension.lowercased() == RocketPackage.fileExtension {
            loadPackage(datas[0], name: url.lastPathComponent, device: device)
            return
        }
        evaluate(datas, source: urls.map(\.lastPathComponent).joined(separator: " + "),
                 device: device)
    }

    /// A .trfw's two images, checked like two picked files.
    func loadPackage(_ data: Data, name: String, device: BLEDevice) {
        pair = nil
        error = nil
        switch RocketPackage.read(data) {
        case .failure(let why): error = why.message
        case .success(let c): evaluate([c.oc, c.fc], source: "\(name) (\(c.tag))", device: device)
        }
    }

    /// A release's pair, downloaded and matched against its manifest, checked
    /// like two picked files: the images' own headers are the last word.
    func adopt(releaseTag: String, oc: Data, fc: Data, device: BLEDevice) {
        pair = nil
        error = nil
        evaluate([oc, fc], source: "Release \(releaseTag)", device: device)
    }

    private func evaluate(_ datas: [Data], source: String, device: BLEDevice) {
        let images = datas.map(EspImage.parse)
        switch RocketUpdatePlan.pair(projects: images.map { $0?.projectName },
                                     versions: images.map { $0?.version }) {
        case .refuse(let why):
            error = why.message
        case .pair(let o, let f):
            guard let ocImage = images[o], let fcImage = images[f] else {
                error = RocketUpdatePairRefusal.notFirmware.message
                return
            }
            pair = Pair(
                oc: datas[o], fc: datas[f], ocImage: ocImage, fcImage: fcImage,
                ocVerdict: EspImage.check(datas[o], expectedProject: EspImage.projectOC,
                                          expectedChipId: 0x0009,
                                          runningVersion: device.firmwareVersion,
                                          provisionedBoard: device.ocBoardRev),
                // The flight computer's chip differs by board, so it is not
                // checked, as on the single-computer path.
                fcVerdict: EspImage.check(datas[f], expectedProject: EspImage.projectFC,
                                          expectedChipId: nil,
                                          runningVersion: device.fcFirmwareVersion,
                                          provisionedBoard: device.fcBoardRev),
                source: source)
        }
    }
}

struct RocketUpdateSection: View {
    @ObservedObject var device: BLEDevice
    @ObservedObject var session: RocketUpdateSession
    @ObservedObject var ota: OTASession
    @ObservedObject var pick: RocketUpdatePick
    /// Opens the firmware screen's file importer for two files.
    let choosePair: () -> Void
    /// The published release, once it is asked for.
    @StateObject var release = RocketReleaseSession()
    @ObservedObject private var store = RocketUpdateStore.shared
    @ObservedObject private var inbox = RocketPackageInbox.shared

    @State private var confirmingStart = false
    @State private var confirmingDiscard = false

    var body: some View {
        GroupBox("Update the board") {
            VStack(alignment: .leading, spacing: 10) {
                Text("Updates the out computer and the flight computer together, in the right "
                     + "order, and checks both at the end. About 3 to 5 minutes; keep the phone "
                     + "next to the rocket.")
                    .font(.subheadline).foregroundColor(.secondary)
                    .fixedSize(horizontal: false, vertical: true)

                if !session.isRunning, !unfinished.isEmpty, let rec = record {
                    unfinishedBlock(rec)
                }

                phaseBlock
            }
            .frame(maxWidth: .infinity, alignment: .leading)
        }
        // A .trfw opened from another app waits in the inbox for this screen.
        .onAppear { takeFromInbox() }
        .onChange(of: inbox.pending) { _ in takeFromInbox() }
        // The same question as before one computer is flashed (ComputerFlashButton).
        .alert(RocketUpdateText.boardTitle, isPresented: $confirmingStart) {
            Button(RocketUpdateText.confirm) { startFull() }
            Button(RocketUpdateText.cancel, role: .cancel) {}
        } message: {
            Text(RocketUpdateText.question)
        }
        .confirmationDialog("Discard the unfinished update?", isPresented: $confirmingDiscard,
                            titleVisibility: .visible) {
            Button("Discard", role: .destructive) {
                session.discard(unitID: device.unitID)
            }
        } message: {
            Text("Settings are sent to the board again. Its two computers may still be on "
                 + "different firmware: don't fly it until they match.")
        }
    }

    // MARK: - State read off the rocket

    private var record: RocketUpdateStore.Record? { store.record(for: device.unitID) }

    private var unfinished: [RocketComputer] {
        RocketUpdatePlan.unfinished(pending: record?.target,
                                    runningOC: device.firmwareVersion,
                                    runningFC: device.fcFirmwareVersion)
    }

    private var refusal: RocketUpdateRefusal? {
        RocketUpdatePlan.startRefusal(isConnected: device.isConnected,
                                      isBaseStation: device.isBaseStation,
                                      hasTelemetry: device.hasReceivedTelemetry,
                                      state: device.telemetry.state,
                                      pyroArmed: device.telemetry.pyro_armed,
                                      soc: device.telemetry.soc,
                                      battery: device.telemetry.batteryCode,
                                      volts: device.telemetry.voltage)
    }

    private func message(of refusal: RocketUpdateRefusal) -> String {
        refusal.message(soc: device.telemetry.soc, battery: device.telemetry.batteryCode,
                        volts: device.telemetry.voltage)
    }

    // MARK: - Blocks

    @ViewBuilder
    private func unfinishedBlock(_ rec: RocketUpdateStore.Record) -> some View {
        VStack(alignment: .leading, spacing: 6) {
            Label("Update not finished", systemImage: "exclamationmark.triangle.fill")
                .font(.headline).foregroundColor(.orange)
            Text("The update to \(RocketUpdatePlan.commit(of: rec.target.ocVersion) ?? rec.target.ocVersion) "
                 + "still has to reach the "
                 + unfinished.map(\.name).joined(separator: " and ")
                 + ". Don't fly the rocket until it has.")
                .font(.subheadline)
                .fixedSize(horizontal: false, vertical: true)
            if let r = refusal {
                Text(message(of: r)).font(.footnote).foregroundColor(.red)
            }
            HStack {
                Button {
                    session.finish()
                } label: {
                    Label("Finish update", systemImage: "arrow.triangle.2.circlepath")
                }
                .buttonStyle(.borderedProminent)
                .disabled(refusal != nil)
                Button("Discard", role: .destructive) { confirmingDiscard = true }
                    .buttonStyle(.bordered)
            }
        }
        .padding(10)
        .background(Color.orange.opacity(0.12), in: RoundedRectangle(cornerRadius: 8))
    }

    @ViewBuilder
    private var phaseBlock: some View {
        switch session.phase {
        case .idle:
            pickBlock

        case .flashing(let computer, let step, let of):
            VStack(alignment: .leading, spacing: 8) {
                Text("Step \(step) of \(of): updating the \(computer.name)").font(.subheadline)
                if case .uploading(let sent, let total) = ota.state {
                    ProgressView(value: Double(sent), total: Double(max(total, 1)))
                    Text("\(byteCount(sent)) / \(byteCount(total))")
                        .font(.caption.monospacedDigit()).foregroundColor(.secondary)
                } else {
                    HStack(spacing: 8) {
                        ProgressView()
                        Text(otaLine(computer)).font(.caption).foregroundColor(.secondary)
                    }
                }
                cancelButton
            }

        case .startingFlightComputer:
            VStack(alignment: .leading, spacing: 8) {
                HStack(spacing: 8) {
                    ProgressView()
                    Text("Starting the flight computer…").font(.subheadline)
                }
                cancelButton
            }

        case .confirming(let computer):
            VStack(alignment: .leading, spacing: 8) {
                HStack(spacing: 8) {
                    ProgressView()
                    Text("Waiting for the \(computer.name) to confirm its new firmware…")
                        .font(.subheadline)
                        .fixedSize(horizontal: false, vertical: true)
                }
                cancelButton
            }

        case .done(let target):
            VStack(alignment: .leading, spacing: 6) {
                Label("Board updated", systemImage: "checkmark.seal.fill")
                    .font(.headline).foregroundColor(.green)
                row("Out computer", target.ocVersion)
                row("Flight computer", target.fcVersion)
                Button("Done") { pick.clear(); session.reset() }
                    .buttonStyle(.bordered)
            }

        case .failed(let reason):
            VStack(alignment: .leading, spacing: 6) {
                Label("Update stopped", systemImage: "xmark.octagon.fill")
                    .font(.headline).foregroundColor(.red)
                Text(reason).font(.subheadline)
                    .fixedSize(horizontal: false, vertical: true)
                if let hint = OTAReconnectHint.forFailedUpdate(isConnected: device.isConnected) {
                    Label(hint, systemImage: "exclamationmark.triangle")
                        .font(.footnote).foregroundColor(.orange)
                        .fixedSize(horizontal: false, vertical: true)
                }
                Button("OK") { session.reset() }.buttonStyle(.bordered)
            }
        }
    }

    @ViewBuilder
    private var pickBlock: some View {
        VStack(alignment: .leading, spacing: 8) {
            releaseBlock

            Button(action: choosePair) {
                Label(pick.pair == nil ? "Choose a .trfw file…"
                                       : "Choose a different file…",
                      systemImage: "doc.on.doc")
            }
            .buttonStyle(.bordered)

            if let error = pick.error {
                Label(error, systemImage: "xmark.octagon")
                    .font(.footnote).foregroundColor(.red)
                    .fixedSize(horizontal: false, vertical: true)
            }

            if let pair = pick.pair {
                Text(pair.source).font(.caption).foregroundColor(.secondary)
                    .fixedSize(horizontal: false, vertical: true)
                imageRows("Out computer", pair.ocImage, pair.ocVerdict)
                imageRows("Flight computer", pair.fcImage, pair.fcVerdict)
                if let r = refusal {
                    Text(message(of: r))
                        .font(.footnote).foregroundColor(.red)
                } else if device.telemetry.chargeUnknown {
                    Text(RocketUpdateText.chargeUnknown)
                        .font(.footnote).foregroundColor(.orange)
                }
                Button {
                    confirmingStart = true
                } label: {
                    Label("Update board", systemImage: "arrow.up.circle.fill")
                        .frame(maxWidth: .infinity)
                }
                .buttonStyle(.borderedProminent)
                .disabled(pair.refused || refusal != nil)
            }
        }
    }

    @ViewBuilder
    private func imageRows(_ title: String, _ img: EspAppImage, _ verdict: EspImageVerdict) -> some View {
        VStack(alignment: .leading, spacing: 2) {
            row(title, img.version)
            switch verdict {
            case .ok:
                Label("Matches this board", systemImage: "checkmark.seal")
                    .font(.footnote).foregroundColor(.green)
            case .warn(_, let why):
                Label(why, systemImage: "exclamationmark.triangle")
                    .font(.footnote).foregroundColor(.orange)
                    .fixedSize(horizontal: false, vertical: true)
            case .refuse(_, let why):
                Label(why, systemImage: "xmark.octagon")
                    .font(.footnote).foregroundColor(.red)
                    .fixedSize(horizontal: false, vertical: true)
            }
        }
    }

    private func row(_ label: String, _ value: String) -> some View {
        HStack(alignment: .firstTextBaseline) {
            Text(label).foregroundColor(.secondary)
            Spacer()
            Text(value).font(.body.monospaced()).lineLimit(2).multilineTextAlignment(.trailing)
        }
    }

    /// The published release's pair for this rocket (Phase 2).
    @ViewBuilder
    private var releaseBlock: some View {
        switch release.state {
        case .idle:
            Button(action: checkRelease) {
                Label("Check for a published release…", systemImage: "arrow.down.circle")
            }
            .buttonStyle(.bordered)

        case .checking:
            HStack(spacing: 8) { ProgressView(); Text("Looking for a release…").font(.subheadline) }

        case .ready(let rel, let bundle, let boardKnown, let offline, let held, let alreadyRunning):
            VStack(alignment: .leading, spacing: 6) {
                Text("Release \(rel.tag)").font(.subheadline)
                if offline {
                    Text("Offline: showing what this phone saved earlier. A newer release may exist.")
                        .font(.caption).foregroundColor(.secondary)
                }
                if let b = bundle {
                    row("Out computer", b.oc.version)
                    row("Flight computer", b.fc.version)
                    if held.contains(b.oc.sha256) && held.contains(b.fc.sha256) {
                        Text("Both images are on this phone.").font(.caption)
                            .foregroundColor(.secondary)
                    }
                    if alreadyRunning {
                        Text("This board already runs this pair, so this is a re-flash, not an update.")
                            .font(.caption).foregroundColor(.secondary)
                    }
                    HStack {
                        Button("Use this release") { release.download(b) }
                            .buttonStyle(.bordered)
                        Button("Download for offline use") { release.download(b, keepOnly: true) }
                            .font(.caption)
                    }
                } else {
                    Text(boardKnown
                         ? "This release has no firmware for this board. Use files instead."
                         : "This board hasn't reported its revision, so the release's pair can't be "
                            + "chosen. Use files instead.")
                        .font(.caption).foregroundColor(.orange)
                        .fixedSize(horizontal: false, vertical: true)
                }
                Button("Cancel") { release.reset() }.font(.caption)
            }

        case .downloading(let image, let index, _):
            HStack(spacing: 8) {
                ProgressView()
                Text("Downloading \(index) of 2: \(image.file)…").font(.subheadline)
            }

        // Terminal only for an instant: the pick takes the bytes.
        case .downloaded(let rel, _, let oc, let fc):
            Text("Downloaded \(rel.tag)").font(.caption)
                .onAppear {
                    pick.adopt(releaseTag: rel.tag, oc: oc, fc: fc, device: device)
                    release.reset()
                }

        case .kept(let rel, _, let bytesHeld):
            VStack(alignment: .leading, spacing: 4) {
                Text("Both images of \(rel.tag) are on this phone for offline use · "
                     + "\(byteCount(Int(bytesHeld))) of firmware held")
                    .font(.caption)
                Button("Back to the release", action: checkRelease).font(.caption)
            }

        case .failed(let reason):
            VStack(alignment: .leading, spacing: 4) {
                Text(reason).font(.caption).foregroundColor(.red)
                    .fixedSize(horizontal: false, vertical: true)
                Button("Try again", action: checkRelease).font(.caption)
            }
        }
    }

    private func checkRelease() {
        release.check(ocBoard: device.ocBoardRev, runningOC: device.firmwareVersion,
                      runningFC: device.fcFirmwareVersion)
    }

    private func takeFromInbox() {
        guard !session.isRunning, let r = inbox.take() else { return }
        pick.loadPackage(r.data, name: r.name, device: device)
    }

    private var cancelButton: some View {
        Button("Cancel", role: .destructive) { session.cancel() }
            .buttonStyle(.bordered)
    }

    private func otaLine(_ computer: RocketComputer) -> String {
        switch ota.state {
        case .loading:   return "Preparing the image…"
        case .verifying: return "Checking the image on the \(computer.name)…"
        case .rebooting:
            return computer == .flightComputer
                ? "Flight computer restarting…"
                : "Out computer restarting, waiting for it to reconnect…"
        default:         return "Waiting for the \(computer.name)…"
        }
    }

    private func startFull() {
        guard let pair = pick.pair, !pair.refused else { return }
        session.start(oc: pair.oc, fc: pair.fc, target: pair.target, mode: .full)
    }

    private func byteCount(_ n: Int) -> String {
        ByteCountFormatter.string(fromByteCount: Int64(n), countStyle: .binary)
    }
}
