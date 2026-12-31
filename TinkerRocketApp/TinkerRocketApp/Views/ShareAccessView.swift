//
//  ShareAccessView.swift
//  TinkerRocketApp
//
//  "Share Access": the user's owner code to show, send and print, which of
//  their boards have it, and the codes others gave them
//  (docs/plans/2157-owner-code.md). From Settings and from My Devices. Android
//  twin: ShareAccessScreen.kt. Words: OwnerCopy.
//

import CoreImage.CIFilterBuiltins
import SwiftUI

struct ShareAccessView: View {
    @ObservedObject var fleet: BLEFleet
    @ObservedObject private var owners: OwnerCodeStore
    @ObservedObject private var store: KnownDeviceStore
    @EnvironmentObject private var rockets: RocketProfileStore
    @AppStorage("networkName") private var networkName: String = ""

    @State private var entering = false
    @State private var askingForNew = false
    @State private var askingToRemove = false
    @State private var askingToForget = false

    init(fleet: BLEFleet) {
        _fleet = ObservedObject(initialValue: fleet)
        _owners = ObservedObject(initialValue: fleet.owners)
        _store = ObservedObject(initialValue: fleet.knownDevices)
    }

    private var linked: [KnownDevice] {
        store.realDevices.filter { $0.provisioned || rockets.rocketOfBoard($0.unitID) != nil }
    }

    var body: some View {
        List {
            if owners.mode == .on || owners.own != nil && owners.mode == .undecided, let own = owners.own {
                Section { OwnerCodeCard(code: own.code) } footer: { Text(OwnerCopy.codeFooter) }
                Section { OwnerCodeActions(code: own.code, from: networkName, short: false) }
            } else {
                Section {
                    Button(OwnerCopy.protectYourBoards) { fleet.protectBoards() }
                } header: { Text(OwnerCopy.ownerCode) } footer: { Text(OwnerCopy.noOwnCode) }
            }
            // After "Remove Owner", too: until every board has dropped it.
            if owners.own != nil, !linked.isEmpty { boardsSection }
            givenSection
            if owners.mode == .on || owners.own != nil && owners.mode == .undecided {
                Section {
                    Button(OwnerCopy.newCode) { askingForNew = true }
                    Button(OwnerCopy.forgetCode) { askingToForget = true }
                    Button(OwnerCopy.removeOwner, role: .destructive) { askingToRemove = true }
                }
            }
        }
        .navigationTitle(OwnerCopy.shareAccess)
        .navigationBarTitleDisplayMode(.inline)
        .onAppear { owners.reload() }
        .sheet(isPresented: $entering) { EnterOwnerCodeView(request: nil, fleet: fleet) }
        .alert(OwnerCopy.newCodeQuestion, isPresented: $askingForNew) {
            Button("Cancel", role: .cancel) {}
            Button(OwnerCopy.makeNewCode, role: .destructive) { fleet.makeNewOwnerCode() }
        } message: { Text(OwnerCopy.newCodeWarning) }
        .alert(OwnerCopy.removeQuestion, isPresented: $askingToRemove) {
            Button("Cancel", role: .cancel) {}
            Button(OwnerCopy.removeConfirm, role: .destructive) { fleet.removeOwner() }
        } message: { Text(OwnerCopy.removeWarning) }
        .alert(OwnerCopy.forgetQuestion, isPresented: $askingToForget) {
            Button("Cancel", role: .cancel) {}
            Button(OwnerCopy.forgetConfirm, role: .destructive) { fleet.forgetOwnerCode() }
        } message: { Text(OwnerCopy.forgetWarning) }
        // Settings and My Devices are over the page that says these.
        .modifier(OwnerNotices(fleet: fleet))
    }

    private var boardsSection: some View {
        Section {
            ForEach(linked) { rec in
                VStack(alignment: .leading, spacing: 2) {
                    Text(rec.listName.isEmpty ? rec.unitID : rec.listName)
                    Text(owners.boardState(rec.unitID)).font(.caption).foregroundColor(.secondary)
                }
                .accessibilityElement(children: .combine)
            }
        } header: { Text(OwnerCopy.boardsHeader) } footer: { Text(OwnerCopy.boardsFooter) }
    }

    private var givenSection: some View {
        Section(OwnerCopy.givenHeader) {
            ForEach(owners.shared) { entry in
                VStack(alignment: .leading, spacing: 2) {
                    Text(OwnerCopy.sharedBy(entry.from))
                    Text(entry.until == nil ? OwnerCopy.givenAlways : OwnerCopy.givenToday)
                        .font(.caption).foregroundColor(.secondary)
                }
                .accessibilityElement(children: .combine)
                .swipeActions(edge: .trailing) {
                    Button(OwnerCopy.removeGiven, role: .destructive) { owners.remove(entry) }
                }
            }
            Button(OwnerCopy.enterACode) { entering = true }
        }
    }
}

/// The code, large, over its QR code.
struct OwnerCodeCard: View {
    let code: String
    @AppStorage("networkName") private var networkName: String = ""

    var body: some View {
        VStack(spacing: 16) {
            Text(OwnerCode.shown(code))
                .font(.system(.largeTitle, design: .monospaced).weight(.semibold))
                .lineLimit(1)
                .minimumScaleFactor(0.5)
                .textSelection(.enabled)
                // Letter by letter: it is read out to somebody who types it.
                .accessibilityLabel(OwnerCode.shown(code).map(String.init).joined(separator: " "))
            if let qr = OwnerQR.image(OwnerCopy.message(code: code, from: networkName.nonEmpty, forQR: true)) {
                Image(uiImage: qr)
                    .interpolation(.none)
                    .resizable()
                    .scaledToFit()
                    .padding(12)
                    .background(.white)   // a camera needs the light edge, in dark mode too
                    .cornerRadius(TRShape.radiusButton)
                    .frame(maxWidth: 220)
                    .accessibilityLabel("QR code of the owner code")
            }
        }
        .frame(maxWidth: .infinity)
        .padding(.vertical, 8)
    }
}

/// Send and print.
struct OwnerCodeActions: View {
    let code: String
    let from: String
    let short: Bool

    var body: some View {
        ShareLink(item: OwnerCopy.message(code: code, from: from.nonEmpty)) {
            Label(short ? OwnerCopy.share : OwnerCopy.sendMessage, systemImage: "square.and.arrow.up")
        }
        Button { OwnerCodePrint.show(code: code, from: from.nonEmpty) } label: {
            Label(short ? OwnerCopy.printShort : OwnerCopy.print, systemImage: "printer")
        }
    }
}

/// The code when it was just made, once.
struct NewOwnerCodeView: View {
    let code: String
    @AppStorage("networkName") private var networkName: String = ""
    @Environment(\.dismiss) private var dismiss

    var body: some View {
        NavigationStack {
            List {
                Section { OwnerCodeCard(code: code) } footer: { Text(OwnerCopy.newCodeBody) }
                Section { OwnerCodeActions(code: code, from: networkName, short: true) }
            }
            .navigationTitle(OwnerCopy.newCodeTitle)
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .confirmationAction) { Button("Done") { dismiss() } }
            }
        }
    }
}

/// What there is to say or ask about owner codes that nobody tapped for: lines
/// at the top of the page. What they open, OwnerNotices and BoardPrompts show.
struct OwnerLines: View {
    @ObservedObject var fleet: BLEFleet

    var body: some View {
        if let request = fleet.codeNeeded {
            line(request.changed ? OwnerCopy.changedIntro(board: request.name) : OwnerCopy.enterIntro(board: request.name)) {
                Button(OwnerCopy.enterCode) { fleet.askForCode(request) }
                Button(OwnerCopy.notNow) { fleet.codeNeeded = nil }.foregroundColor(.secondary)
            }
        }
        switch fleet.ownerLine {
        case nil:
            EmptyView()
        case .askToProtect?:
            line(OwnerCopy.protectTitle, OwnerCopy.protectMessage) {
                Button(OwnerCopy.protect) { fleet.protectBoards() }
                Button(OwnerCopy.notNow) { fleet.doNotProtectBoards() }.foregroundColor(.secondary)
            }
        case .newCode?:
            line(OwnerCopy.newCodeLine) { Button(OwnerCopy.showCode) { fleet.showNewOwnerCode() } }
        case .notSaved?:
            line(OwnerCopy.notSaved) { Button("OK") { fleet.ownerLine = nil } }
        case .damaged(let board, let givenAgain)?:
            line(OwnerCopy.damagedTitle, OwnerCopy.damaged(board: board, givenAgain: givenAgain)) {
                Button("OK") { fleet.ownerLine = nil }
            }
        }
    }

    private func line<Buttons: View>(_ title: String, _ message: String? = nil,
                                     @ViewBuilder buttons: () -> Buttons) -> some View {
        VStack(alignment: .leading, spacing: 6) {
            Text(title).font(.footnote.weight(.semibold))
            if let message { Text(message).font(.footnote).foregroundColor(.secondary) }
            HStack(spacing: 24) { buttons() }
                .font(.footnote.weight(.semibold))
                .buttonStyle(.borderless)
        }
        .fixedSize(horizontal: false, vertical: true)
        .padding(.horizontal, 12)
        .padding(.vertical, 10)
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(Color(.secondarySystemBackground))
        .cornerRadius(10)
    }
}

/// What a tap about owner codes opens, over the page it is on.
struct OwnerNotices: ViewModifier {
    @ObservedObject var fleet: BLEFleet
    /// Another sheet is up: this waits.
    var isHeld = false

    private func isShown(_ notice: OwnerNotice) -> Binding<Bool> {
        Binding(get: { !isHeld && fleet.ownerNotice == notice },
                set: { if !$0, fleet.ownerNotice == notice { fleet.ownerNotice = nil } })
    }

    func body(content: Content) -> some View {
        content
            .alert(OwnerCopy.notSaved, isPresented: isShown(.notSaved)) { Button("OK") {} }
            .sheet(isPresented: isShown(.newCode)) {
                if let own = fleet.owners.own { NewOwnerCodeView(code: own.code) }
            }
    }
}

enum OwnerQR {
    static func image(_ text: String) -> UIImage? {
        let filter = CIFilter.qrCodeGenerator()
        filter.message = Data(text.utf8)
        filter.correctionLevel = "M"
        guard let small = filter.outputImage else { return nil }
        let large = small.transformed(by: CGAffineTransform(scaleX: 8, y: 8))
        return CIContext().createCGImage(large, from: large.extent).map { UIImage(cgImage: $0) }
    }
}

/// The page for the flight box.
enum OwnerCodePrint {
    static func show(code: String, from: String?) {
        let info = UIPrintInfo(dictionary: nil)
        info.outputType = .grayscale
        info.jobName = OwnerCopy.ownerCode
        let printer = UIPrintInteractionController.shared
        printer.printInfo = info
        printer.printingItem = pdf(code: code, from: from)
        printer.present(animated: true)
    }

    /// Letter; the printer fits it to its own paper.
    static func pdf(code: String, from: String?) -> Data {
        let page = CGRect(x: 0, y: 0, width: 612, height: 792), margin: CGFloat = 72
        return UIGraphicsPDFRenderer(bounds: page).pdfData { context in
            context.beginPage()
            var y = margin
            func write(_ text: String, _ font: UIFont, gap: CGFloat) {
                let style = NSMutableParagraphStyle()
                style.alignment = .center
                let string = NSAttributedString(string: text, attributes: [
                    .font: font, .foregroundColor: UIColor.black, .paragraphStyle: style
                ])
                let width = page.width - 2 * margin
                let height = string.boundingRect(with: CGSize(width: width, height: .greatestFiniteMagnitude),
                                                 options: .usesLineFragmentOrigin, context: nil).height
                string.draw(in: CGRect(x: margin, y: y, width: width, height: ceil(height)))
                y += ceil(height) + gap
            }
            write("Tinker Rocket \(OwnerCopy.ownerCode)", .systemFont(ofSize: 24, weight: .semibold), gap: 4)
            if let from { write(from, .systemFont(ofSize: 18), gap: 0) }
            y += 24
            write(OwnerCode.shown(code), .monospacedSystemFont(ofSize: 48, weight: .bold), gap: 24)
            if let qr = OwnerQR.image(OwnerCopy.message(code: code, from: from, forQR: true)) {
                context.cgContext.interpolationQuality = .none
                qr.draw(in: CGRect(x: page.midX - 120, y: y, width: 240, height: 240))
                y += 264
            }
            write(OwnerCopy.printBody, .systemFont(ofSize: 14), gap: 0)
        }
    }
}

private extension String {
    var nonEmpty: String? {
        let trimmed = trimmingCharacters(in: .whitespacesAndNewlines)
        return trimmed.isEmpty ? nil : trimmed
    }
}
