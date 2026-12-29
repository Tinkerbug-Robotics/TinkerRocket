//
//  EnterOwnerCodeView.swift
//  TinkerRocketApp
//
//  Where an owner code goes in: typed, pasted or scanned, for a board that
//  "Needs a Code" or for later (docs/plans/2157-owner-code.md). And the way
//  back to a board whose code is lost. Android twin: EnterOwnerCodeScreen.kt.
//  Words: OwnerCopy.
//

import AVFoundation
import SwiftUI

struct EnterOwnerCodeView: View {
    /// nil: no board is meant, the code is kept for later.
    let request: OwnerCodeRequest?
    /// Not observed: a board that connects redraws it with every frame, and
    /// this page has text fields.
    let fleet: BLEFleet
    /// The code is in, and the board connects.
    var onConnect: () -> Void = {}
    @Environment(\.dismiss) private var dismiss

    @State private var text = ""
    @State private var from = ""
    @State private var use = OwnerCodeUse.today
    @State private var problem: String?
    @State private var scanning = false

    private var code: String? { OwnerCode.parse(text) }

    var body: some View {
        NavigationStack {
            Form {
                Section {
                    TextField("XXXX-XXXX", text: $text)
                        .font(.system(.title2, design: .monospaced))
                        .textInputAutocapitalization(.characters)
                        .autocorrectionDisabled()
                        .accessibilityLabel(OwnerCopy.ownerCode)
                        .onChange(of: text) { typed in
                            take(typed)
                            problem = nil
                        }
                    Button { scanning = true } label: { Label(OwnerCopy.scanQR, systemImage: "qrcode.viewfinder") }
                } header: { Text(OwnerCopy.ownerCode) } footer: {
                    if let problem { Text(problem).foregroundColor(.red) } else { Text(intro) }
                }
                Section(OwnerCopy.keepHeader) {
                    useRow(.today, OwnerCopy.today, OwnerCopy.todayNote)
                    useRow(.always, OwnerCopy.always, nil)
                    useRow(.mine, OwnerCopy.mine, OwnerCopy.mineNote)
                }
                if use != .mine {
                    Section(OwnerCopy.fromLabel) { TextField(OwnerCopy.fromPlaceholder, text: $from) }
                }
                if let request {
                    Section {
                        NavigationLink(OwnerCopy.lostCode) {
                            LostOwnerCodeView(request: request, fleet: fleet) {
                                onConnect()
                                dismiss()
                            }
                        }
                    }
                }
            }
            .navigationTitle(OwnerCopy.ownerCode)
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .cancellationAction) { Button("Cancel") { dismiss() } }
                ToolbarItem(placement: .confirmationAction) {
                    Button(request == nil ? OwnerCopy.save : OwnerCopy.connect, action: enter)
                        .disabled(text.isEmpty)
                }
            }
            .fullScreenCover(isPresented: $scanning) {
                QRScannerSheet { found in
                    text = OwnerCode.shown(found.code)
                    if let name = found.from { from = name }
                    scanning = false
                }
            }
        }
        // The board says whose code it has while the page is up: the one it had
        // when the page opened may be old.
        .onAppear { if let request { fleet.watch(request.id) } }
        .onDisappear { fleet.stopWatching() }
    }

    private var intro: String {
        guard let request else { return OwnerCopy.enterIntro(board: nil) }
        return request.changed ? OwnerCopy.changedIntro(board: request.name) : OwnerCopy.enterIntro(board: request.name)
    }

    /// A message that was pasted brings the name of who sent it.
    private func take(_ typed: String) {
        if let name = OwnerCode.find(in: typed)?.from { from = name }
        let shown = OwnerCode.typed(typed)
        if shown != typed { text = shown }
    }

    private func useRow(_ value: OwnerCodeUse, _ title: String, _ note: String?) -> some View {
        Button { use = value } label: {
            HStack {
                VStack(alignment: .leading, spacing: 2) {
                    Text(title).foregroundColor(.primary)
                    if let note { Text(note).font(.caption).foregroundColor(.secondary) }
                }
                Spacer()
                if use == value { Image(systemName: "checkmark").foregroundColor(.accentColor) }
            }
            .contentShape(Rectangle())
        }
        .buttonStyle(.plain)
        .accessibilityAddTraits(use == value ? .isSelected : [])
    }

    private func enter() {
        guard let code else { return problem = OwnerCopy.incomplete }
        problem = fleet.enterOwnerCode(code, use: use, from: from, for: request)
        guard problem == nil else { return }
        if request != nil { onConnect() }
        dismiss()
    }
}

extension BLEFleet {
    /// Keeps the code and connects to the board it was entered for. What is
    /// wrong with it, or nil.
    func enterOwnerCode(_ code: String, use: OwnerCodeUse, from: String?, for request: OwnerCodeRequest?) -> String? {
        let label = OwnerKey(code: code).scanLabel.hex
        if let request {
            let boards = watched.map { $0.hasOwner ? $0.label.hex : nil } ?? request.label
            if let boards, boards != label { return OwnerCopy.wrongCode }
        }
        guard owners.add(code, use: use, from: from) != nil else { return OwnerCopy.notSaved }
        if let request {
            owners.noteLink(request.id, label: label)
            connect(link: request.id, name: request.name)
        }
        return nil
    }
}

/// A board whose code nobody has: reconnected to its battery, it takes a new
/// owner for two minutes.
struct LostOwnerCodeView: View {
    let request: OwnerCodeRequest
    @ObservedObject var fleet: BLEFleet
    let onTaken: () -> Void

    private var isReady: Bool { fleet.watched.map { $0.canTakeBack || !$0.hasOwner } ?? false }

    var body: some View {
        List {
            Section {
                ForEach(Array(OwnerCopy.lostSteps(isBaseStation: request.isBaseStation).enumerated()), id: \.offset) { i, step in
                    Label { Text(step) } icon: { Image(systemName: "\(i + 1).circle.fill") }
                }
            } header: { Text(OwnerCopy.lostIntro).textCase(nil) } footer: { Text(OwnerCopy.lostFooter) }
            Section {
                Button(OwnerCopy.makeItMine) { fleet.takeBack(link: request.id, name: request.name) }
                    .disabled(!isReady || fleet.takingBack != nil)
                HStack(spacing: 8) {
                    if !isReady || fleet.takingBack != nil { ProgressView() }
                    Text(state).foregroundColor(.secondary)
                }
                .accessibilityElement(children: .combine)
            }
        }
        .navigationTitle(OwnerCopy.lostTitle)
        .navigationBarTitleDisplayMode(.inline)
        .onChange(of: isTaken) { if $0 { onTaken() } }
        // Not taken: it can be tried again.
        .onChange(of: fleet.takingBack) { if $0 == nil, !isTaken { fleet.watch(request.id) } }
        .onAppear { fleet.takeBackTooLate = false }
        .onDisappear { fleet.takingBack = nil }
    }

    private var isTaken: Bool {
        fleet.takingBack == nil && fleet.devices.contains { $0.peripheralID == request.id && $0.isLetIn }
    }

    private var state: String {
        if fleet.takingBack != nil { return "Connecting…" }
        if isReady { return OwnerCopy.lostReady }
        return fleet.takeBackTooLate ? OwnerCopy.lostTooLate : OwnerCopy.lostWaiting
    }
}

/// The camera, until it sees an owner code.
struct QRScannerSheet: View {
    let onFound: (OwnerCode.Found) -> Void
    @Environment(\.dismiss) private var dismiss
    @State private var isAllowed: Bool?
    @State private var sawOther = false

    var body: some View {
        NavigationStack {
            Group {
                switch isAllowed {
                case true?:
                    QRCamera { text in
                        if let found = OwnerCode.find(in: text) { onFound(found) } else { sawOther = true }
                    }
                    .ignoresSafeArea(edges: .bottom)
                    .overlay(alignment: .bottom) {
                        if sawOther {
                            Text(OwnerCopy.noCode)
                                .padding(12)
                                .background(.regularMaterial, in: RoundedRectangle(cornerRadius: TRShape.radiusButton))
                                .padding()
                        }
                    }
                case false?:
                    Text(OwnerCopy.cameraOff).foregroundColor(.secondary).multilineTextAlignment(.center).padding()
                case nil:
                    ProgressView()
                }
            }
            .frame(maxWidth: .infinity, maxHeight: .infinity)
            .navigationTitle(OwnerCopy.scanQR)
            .navigationBarTitleDisplayMode(.inline)
            .toolbar { ToolbarItem(placement: .cancellationAction) { Button("Cancel") { dismiss() } } }
        }
        .task {
            let isThere = AVCaptureDevice.default(for: .video) != nil
            isAllowed = isThere ? await AVCaptureDevice.requestAccess(for: .video) : false
        }
    }
}

private struct QRCamera: UIViewRepresentable {
    let onText: (String) -> Void

    func makeCoordinator() -> Reader { Reader(onText: onText) }

    func makeUIView(context: Context) -> Preview {
        let view = Preview(), session = context.coordinator.session
        if let camera = AVCaptureDevice.default(for: .video), let input = try? AVCaptureDeviceInput(device: camera),
           session.canAddInput(input) {
            session.addInput(input)
            let output = AVCaptureMetadataOutput()
            if session.canAddOutput(output) {
                session.addOutput(output)
                output.setMetadataObjectsDelegate(context.coordinator, queue: .main)
                output.metadataObjectTypes = [.qr]
            }
        }
        view.preview.session = session
        view.preview.videoGravity = .resizeAspectFill
        DispatchQueue.global(qos: .userInitiated).async { session.startRunning() }
        return view
    }

    func updateUIView(_ view: Preview, context: Context) {}

    static func dismantleUIView(_ view: Preview, coordinator: Reader) {
        let session = coordinator.session
        DispatchQueue.global(qos: .userInitiated).async { session.stopRunning() }
    }

    final class Preview: UIView {
        nonisolated deinit {}   // see KnownDeviceStore

        override class var layerClass: AnyClass { AVCaptureVideoPreviewLayer.self }
        var preview: AVCaptureVideoPreviewLayer { layer as! AVCaptureVideoPreviewLayer }
    }

    final class Reader: NSObject, AVCaptureMetadataOutputObjectsDelegate {
        nonisolated deinit {}   // see KnownDeviceStore

        let session = AVCaptureSession()
        private let onText: (String) -> Void
        init(onText: @escaping (String) -> Void) { self.onText = onText }

        func metadataOutput(_ output: AVCaptureMetadataOutput, didOutput objects: [AVMetadataObject],
                            from connection: AVCaptureConnection) {
            if let text = (objects.first as? AVMetadataMachineReadableCodeObject)?.stringValue { onText(text) }
        }
    }
}
