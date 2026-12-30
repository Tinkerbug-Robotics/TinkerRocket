//
//  FrequencyScanView.swift
//  TinkerRocketApp
//
//  Which channels are noisy here, and what to do about it (#2157 `GAP-U21`):
//  the base station goes over its band, and the page leads with the answer
//  (ScanAnswer), with a chart under it.
//
//  On a Fixed Channel it offers the quietest one, or another by a tap on its
//  bar or from the list; the base station moves both boards, or neither (one
//  transactional cmd 10).  What may be picked is in ScanChannelPick.  The range
//  is filled in from the region (ScanRange) and waits under Advanced.  Android
//  twin: FreqScanScreen.kt.
//

import SwiftUI
import Charts
import Combine

struct FrequencyScanView: View {
    @ObservedObject var device: BLEDevice
    /// A page of the base station's settings, with their Back, and not a
    /// sheet, with a Done of its own.
    var isPage = false
    @Environment(\.dismiss) var dismiss

    /// The channel the user picked from this scan; nil means the one that the
    /// answer offers.  Cleared by every new scan so the new answer shows.
    @State private var pickMHz: Float?
    /// The frequency the question is about, so its text and the command sent
    /// cannot disagree if the pick moves underneath it.
    @State private var confirmMHz: Float?
    @State private var isAsking = false
    @StateObject private var typed = ScanRangeText()

    var body: some View {
        Form {
            if device.hasAutoSelectedChannel {
                Section {
                    Label {
                        Text("A quiet channel was picked automatically when the base station connected. Scan again to pick another.")
                            .font(.caption)
                    } icon: {
                        Image(systemName: "checkmark.circle.fill").foregroundColor(.green)
                    }
                }
            }
            if device.isScanning {
                running
            } else if let answer {
                result(answer)
                Section {
                    startButton("Scan Again")
                    whyNot
                }
            } else {
                Section {
                    card(ScanStart.introTitle, ScanStart.intro(channels: range.channels, dwellMs: range.dwellMs))
                    startButton("Start Scan")
                    whyNot
                }
            }
            Section {
                NavigationLink {
                    ScanRangePage(typed: typed, usual: usualRange, note: bandNote)
                } label: {
                    LabeledContent("Advanced", value: range.text)
                }
                .disabled(device.isScanning)
            }
        }
        .navigationTitle("Frequency Scan")
        .navigationBarTitleDisplayMode(.inline)
        .toolbar {
            ToolbarItem(placement: .navigationBarTrailing) {
                if !isPage { Button("Done") { dismiss() } }
            }
        }
        .alert(confirmMHz.map(ScanChannelPick.confirmTitle) ?? "", isPresented: $isAsking, presenting: confirmMHz) { f in
            Button("Change") { device.autoApplyFrequency(f) }
            Button("Cancel", role: .cancel) { }
        } message: { _ in
            Text(ScanChannelPick.confirmMessage)
        }
        .onChange(of: device.scanSamples) { _ in pickMHz = nil }
    }

    // MARK: - The scan

    private func card(_ title: String, _ detail: String) -> some View {
        VStack(alignment: .leading, spacing: 4) {
            Text(title).font(.headline)
            Text(detail).font(.subheadline)
        }
        .fixedSize(horizontal: false, vertical: true)
        .accessibilityElement(children: .combine)
    }

    private var running: some View {
        Section {
            VStack(alignment: .leading, spacing: 10) {
                card(ScanStart.runningTitle, ScanStart.running(secondsLeft: device.telemetry.bs_scan_s))
                if let done = ScanStart.done(secondsLeft: device.telemetry.bs_scan_s, channels: range.channels,
                                             dwellMs: range.dwellMs) {
                    ProgressView(value: done)
                } else {
                    ProgressView()
                }
            }
        }
    }

    private func startButton(_ title: String) -> some View {
        Button {
            device.startFrequencyScan(startMHz: Float(range.startMHz), stopMHz: Float(range.stopMHz),
                                      stepKHz: UInt16(clamping: Int(range.stepKHz)),
                                      dwellMs: UInt16(clamping: Int(range.dwellMs)))
        } label: {
            Text(title).frame(maxWidth: .infinity)
        }
        .disabled(startRefusal != nil || range.problem != nil)
    }

    /// Why the button is off (#2157, GAP-U18: the base station hears no rocket
    /// while it scans, and refuses a scan during a flight itself), and what
    /// became of a scan that brought nothing.
    @ViewBuilder private var whyNot: some View {
        ForEach([startRefusal?.message ?? range.problem, device.scanProblem].compactMap { $0 }, id: \.self) {
            Text($0).font(.footnote).foregroundColor(.red).fixedSize(horizontal: false, vertical: true)
        }
    }

    private var startRefusal: ScanStartRefusal? {
        ScanStart.refusal(isConnected: device.isConnected, heardInFlight: device.hearsRocketInFlight())
    }

    private var usualRange: ScanRange {
        ScanRange.of(region: device.rocketConfig?.loraRegion, bwKHz: bandwidthKHz, hopping: isHopping)
    }

    private var range: ScanRange { typed.range ?? usualRange }

    // MARK: - The answer

    /// #150: by what the base station reports; nothing said is not hopping.
    private var isHopping: Bool { device.rocketConfig?.loraHopDisabled == false }
    private var bandwidthKHz: Float? { device.rocketConfig?.loraBwKHz }
    private var currentMHz: Float? { device.rocketConfig?.loraFreqMHz }
    /// The base station's LoRa region in force ("lrg"); 0 = none or firmware
    /// from before regions, which keeps the 902–928 MHz rule.
    private var region: UInt8 { device.rocketConfig?.loraRegion ?? 0 }

    private var answer: ScanAnswer? {
        ScanAnswer.of(device.scanSamples, hopping: isHopping, bwKHz: bandwidthKHz,
                      region: device.rocketConfig?.loraRegion, currentMHz: currentMHz,
                      othersHeard: currentMHz.map { ScanChannelPick.sameChannel($0, device.scanOthersOnMHz) } ?? false)
    }

    /// The channels on offer, low to high.  Empty while hopping: the firmware
    /// refuses a move then, and skips the noisy ones by itself.
    private var offer: [FrequencyScanSample] {
        guard !isHopping, let bw = bandwidthKHz else { return [] }
        return ScanChannelPick.choices(device.scanSamples, bwKHz: bw, region: region)
    }

    private var bandNote: String? {
        isHopping ? nil : bandwidthKHz.map { ScanChannelPick.bandNote(bwKHz: $0, region: region) }
    }

    private func isNow(_ mhz: Float) -> Bool { ScanChannelPick.sameChannel(mhz, currentMHz) }

    @ViewBuilder private func result(_ answer: ScanAnswer) -> some View {
        let offer = offer
        let picked = offer.isEmpty ? nil : pickMHz ?? answer.moveToMHz ?? currentMHz
        let change = picked.flatMap { isNow($0) ? nil : $0 }
        Section {
            StatusCard(warns: answer.warns, title: answer.title, detail: answer.detail)
            if let change { changeButton(change) }
            moveText(isOffered: change != nil)
        }
        Section {
            Text("taller = noisier").font(.caption).foregroundColor(.secondary)
            chart(answer, picked: change, offer: offer)
                .frame(height: 220)
            legend(picks: change != nil)
            if let picked { channelPicker(picked, offer: offer, answer: answer) }
        }
        .listRowSeparator(.hidden)
    }

    private func changeButton(_ mhz: Float) -> some View {
        let isOn = device.autoApplyRefusalReason() == nil && device.frequencyMove?.failed != false
        return Button {
            confirmMHz = mhz
            isAsking = true
        } label: {
            Text(ScanChannelPick.changeLabel(mhz))
                .fontWeight(.semibold)
                .foregroundColor(isOn ? .white : .secondary)
                .frame(maxWidth: .infinity)
        }
        .listRowBackground(isOn ? Color.accentColor : nil)
        .disabled(!isOn)
    }

    /// How a change goes, or why there can be none now.
    @ViewBuilder private func moveText(isOffered: Bool) -> some View {
        if let move = device.frequencyMove, !move.failed {
            Text(move.text(currentMHz: nil)).font(.caption).foregroundColor(.secondary)
        } else if isOffered, let refusal = device.autoApplyRefusalReason() {
            Text(refusal.rawValue).font(.caption).foregroundColor(.orange)
        } else if isOffered, let move = device.frequencyMove {
            Text(move.text(currentMHz: currentMHz)).font(.caption).foregroundColor(.orange)
        }
    }

    // MARK: - The chart

    private func legend(picks: Bool) -> some View {
        HStack(spacing: 16) {
            if picks { legendItem(.blue, "picked") }
            legendItem(.green, isHopping ? "used" : "quiet")
            legendItem(.orange, isHopping ? "noisy, skipped" : "noisy")
        }
        .font(.caption)
    }

    private func legendItem(_ color: Color, _ text: String) -> some View {
        HStack(spacing: 4) {
            RoundedRectangle(cornerRadius: 2).fill(color).frame(width: 10, height: 10)
            Text(text).foregroundColor(.secondary)
        }
    }

    /// The channels on offer, and the one in use.
    private func channelPicker(_ picked: Float, offer: [FrequencyScanSample], answer: ScanAnswer) -> some View {
        let quietest = bandwidthKHz.flatMap {
            ScanChannelPick.recommended(device.scanSamples, bwKHz: $0, region: region)?.freqMHz
        }
        var channels = offer.map(\.freqMHz)
        if let now = currentMHz, !channels.contains(where: isNow) { channels = (channels + [now]).sorted() }
        // The tag of a channel in use is what the scan calls it.
        let selected = channels.first { ScanChannelPick.sameChannel($0, picked) } ?? picked
        return Picker("Channel", selection: Binding(get: { selected }, set: { pickMHz = $0 })) {
            ForEach(channels, id: \.self) { mhz in
                Text(ScanChannelPick.rowText(
                    freqMHz: mhz, isQuietest: ScanChannelPick.sameChannel(mhz, quietest), isNow: isNow(mhz),
                    isNoisy: offer.contains { ScanChannelPick.sameChannel($0.freqMHz, mhz) && answer.isNoisy($0.rssiDbm) }))
                    .tag(mhz)
            }
        }
        .pickerStyle(.navigationLink)
    }

    private func color(_ s: FrequencyScanSample, answer: ScanAnswer, picked: Float?) -> Color {
        if ScanChannelPick.sameChannel(s.freqMHz, picked) { return .blue }
        return answer.isNoisy(s.rssiDbm) ? .orange : .green
    }

    /// A bar for each channel, taller where it is noisier, and "now" over the
    /// one in use.  Bars are 6 pt wide at most, so a tap picks the nearest
    /// channel on offer rather than demanding a direct hit.
    private func chart(_ answer: ScanAnswer, picked: Float?, offer: [FrequencyScanSample]) -> some View {
        let bars = answer.shown
        let lo = Double(bars.first?.freqMHz ?? 902), hi = Double(bars.last?.freqMHz ?? 928)
        let step = bars.count > 1 ? (hi - lo) / Double(bars.count - 1) : 1
        let now = isHopping ? nil : currentMHz.flatMap { here in
            bars.firstIndex { abs(Double($0.freqMHz) - Double(here)) <= step / 2 + 0.0001 }
        }
        return Chart {
            ForEach(bars) { s in
                BarMark(
                    x: .value("Frequency", Double(s.freqMHz)),
                    y: .value("Noise", ScanAnswer.barHeight(s.rssiDbm)),
                    width: .fixed(min(6, 260 / CGFloat(max(bars.count, 1))))
                )
                .foregroundStyle(color(s, answer: answer, picked: picked))
                .accessibilityLabel("\(ScanChannelPick.mhzText(s.freqMHz)) MHz")
                .accessibilityValue(answer.isNoisy(s.rssiDbm) ? "noisy" : "quiet")
            }
            if let now {
                // Over the bars beside it too, which may be taller.
                let beside = bars[max(0, now - 3)...min(bars.count - 1, now + 3)]
                PointMark(
                    x: .value("Frequency", Double(bars[now].freqMHz)),
                    y: .value("Noise", beside.map { ScanAnswer.barHeight($0.rssiDbm) }.max() ?? 0)
                )
                .opacity(0)
                .annotation(position: .top, spacing: 0) {
                    Text("now").font(.caption2).foregroundColor(.secondary)
                }
                .accessibilityHidden(true)
            }
        }
        .chartOverlay { proxy in
            GeometryReader { geo in
                Rectangle().fill(.clear).contentShape(Rectangle())
                    .onTapGesture { location in
                        guard !offer.isEmpty else { return }
                        // plotAreaFrame: the app still deploys to iOS 16.
                        let x = location.x - geo[proxy.plotAreaFrame].origin.x
                        guard let mhz: Double = proxy.value(atX: x),
                              let hit = ScanChannelPick.nearest(toMHz: mhz, in: offer) else { return }
                        pickMHz = hit.freqMHz
                    }
            }
        }
        // Of its own, or Charts starts at zero and crushes the bars into a
        // sliver at the right edge.
        .chartXScale(domain: (lo - step / 2)...(hi + step / 2))
        // Room over the tallest bar for "now".
        .chartYScale(domain: 0...(ScanAnswer.chartTop + 8))
        .chartYAxis(.hidden)
        .chartXAxisLabel("Frequency (MHz)", alignment: .center)
        .chartXAxis {
            AxisMarks(values: .automatic(desiredCount: 5)) { value in
                AxisTick()
                if let mhz = value.as(Double.self) {
                    AxisValueLabel { Text(String(format: hi - lo < 8 ? "%.1f" : "%.0f", mhz)) }
                }
            }
        }
    }
}

// MARK: - Advanced

/// The four fields as they are typed; nil: the region's own range. An object,
/// so that the page with the fields is redrawn by them alone and not by what
/// the board sends (#361).
final class ScanRangeText: ObservableObject {
    struct Fields: Equatable {
        var start, stop, step, dwell: String

        init(_ range: ScanRange) {
            func plain(_ v: Double) -> String { v == v.rounded() ? String(format: "%.0f", v) : "\(v)" }
            start = ScanRange.mhz(range.startMHz)
            stop = ScanRange.mhz(range.stopMHz)
            step = plain(range.stepKHz)
            dwell = plain(range.dwellMs)
        }

        var range: ScanRange {
            func number(_ text: String) -> Double {
                Double(text.trimmingCharacters(in: .whitespaces).replacingOccurrences(of: ",", with: ".")) ?? 0
            }
            return ScanRange(startMHz: number(start), stopMHz: number(stop), stepKHz: number(step), dwellMs: number(dwell))
        }
    }

    @Published var fields: Fields?
    var range: ScanRange? { fields?.range }

    nonisolated deinit {}   // iOS 26.2 aborts in the default one
}

/// What a scan covers, for who wants to change it: back to the region's own
/// with one tap.
struct ScanRangePage: View {
    @ObservedObject var typed: ScanRangeText
    let usual: ScanRange
    let note: String?

    var body: some View {
        let range = typed.range ?? usual
        Form {
            Section {
                field("Start", "MHz", \.start)
                field("Stop", "MHz", \.stop)
                field("Step", "kHz", \.step)
                field("Dwell", "ms", \.dwell)
                LabeledContent("Channels", value: "\(range.channels)")
                LabeledContent("Duration",
                               value: ScanStart.duration(channels: range.channels, dwellMs: range.dwellMs) ?? "—")
                if let problem = range.problem {
                    Text(problem).font(.footnote).foregroundColor(.red)
                        .fixedSize(horizontal: false, vertical: true)
                }
            } footer: {
                if let note { Text(note) }
            }
            Section {
                Button { typed.fields = nil } label: {
                    Text(ScanRange.useRegions).frame(maxWidth: .infinity)
                }
                .disabled(typed.fields == nil)
            }
        }
        .navigationTitle("Advanced")
        .navigationBarTitleDisplayMode(.inline)
    }

    private func field(_ label: String, _ unit: String, _ part: WritableKeyPath<ScanRangeText.Fields, String>) -> some View {
        HStack {
            Text(label)
            Spacer()
            TextField(label, text: Binding(
                get: { (typed.fields ?? .init(usual))[keyPath: part] },
                set: { new in
                    var all = typed.fields ?? .init(usual)
                    guard all[keyPath: part] != new else { return }
                    all[keyPath: part] = new
                    typed.fields = all
                }))
                .keyboardType(.decimalPad)
                .multilineTextAlignment(.trailing)
                .accessibilityLabel("\(label) in \(unit)")
            Text(unit).foregroundColor(.secondary)
        }
    }
}
