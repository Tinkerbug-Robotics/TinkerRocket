//
//  FrequencyScanView.swift
//  TinkerRocketApp
//
//  Pre-launch RF collision-avoidance tool.  Tells the base station to sweep
//  the ISM band, reads the RSSI-per-channel result back over BLE, and plots
//  it as a bar chart so the user can pick a quiet channel.
//
//  On a Fixed Channel link the user then picks a channel (the quietest is
//  preselected and marked Recommended) by tapping a bar or from the list,
//  and Apply sends one transactional cmd 10 to the base station.  The rules
//  for what may be picked live in ScanChannelPick; the Android twin is
//  FreqScanScreen in ToolsScreens.kt.
//

import SwiftUI
import Charts

struct FrequencyScanView: View {
    @ObservedObject var device: BLEDevice
    /// A page of the base station's settings, with their Back, and not a
    /// sheet, with a Done of its own.
    var isPage = false
    @Environment(\.dismiss) var dismiss

    @State private var showApplyConfirm = false
    /// The channel the user picked from this scan; nil means the recommended
    /// one.  Cleared by every new scan so the new recommendation shows.
    @State private var pickMHz: Float? = nil
    /// The frequency the confirm was opened for, so the alert text and the
    /// command sent cannot disagree if the pick moves underneath the alert.
    @State private var confirmMHz: Float? = nil

    // Scan parameters, persisted so the user gets the same range next time.
    @AppStorage("scanStartMHz")  private var startMHz: Double = 902.0
    @AppStorage("scanStopMHz")   private var stopMHz:  Double = 928.0
    @AppStorage("scanStepKHz")   private var stepKHz:  Double = 500.0
    @AppStorage("scanDwellMs")   private var dwellMs:  Double = 30.0

    // Noise margin = −40 dBm − rssi; bars at or above 70 dB are green.
    private let quietMarginDb: Int = ScanChannelPick.quietMarginDb
    private func marginDb(_ rssi: Int) -> Int { ScanChannelPick.marginDb(rssi) }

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

            Section("Scan Range") {
                HStack {
                    Text("Start")
                    Spacer()
                    TextField("902.0", value: $startMHz, format: .number.precision(.fractionLength(1)))
                        .keyboardType(.decimalPad)
                        .multilineTextAlignment(.trailing)
                        .frame(width: 80)
                    Text("MHz").foregroundColor(.secondary)
                }
                HStack {
                    Text("Stop")
                    Spacer()
                    TextField("928.0", value: $stopMHz, format: .number.precision(.fractionLength(1)))
                        .keyboardType(.decimalPad)
                        .multilineTextAlignment(.trailing)
                        .frame(width: 80)
                    Text("MHz").foregroundColor(.secondary)
                }
                HStack {
                    Text("Step")
                    Spacer()
                    TextField("500", value: $stepKHz, format: .number.precision(.fractionLength(0)))
                        .keyboardType(.numberPad)
                        .multilineTextAlignment(.trailing)
                        .frame(width: 80)
                    Text("kHz").foregroundColor(.secondary)
                }
                HStack {
                    Text("Dwell")
                    Spacer()
                    TextField("30", value: $dwellMs, format: .number.precision(.fractionLength(0)))
                        .keyboardType(.numberPad)
                        .multilineTextAlignment(.trailing)
                        .frame(width: 80)
                    Text("ms").foregroundColor(.secondary)
                }
                HStack {
                    Text("Channels")
                    Spacer()
                    Text("\(estimatedChannels)")
                        .foregroundColor(.secondary)
                        .font(.system(.body, design: .monospaced))
                }
                HStack {
                    Text("Est. Duration")
                    Spacer()
                    Text(estimatedDurationLabel)
                        .foregroundColor(.secondary)
                        .font(.system(.body, design: .monospaced))
                }
            }

            Section {
                Button {
                    device.startFrequencyScan(
                        startMHz: Float(startMHz),
                        stopMHz:  Float(stopMHz),
                        stepKHz:  UInt16(clamping: Int(stepKHz)),
                        dwellMs:  UInt16(clamping: Int(dwellMs))
                    )
                } label: {
                    HStack {
                        Spacer()
                        if device.isScanning {
                            ProgressView().padding(.trailing, 6)
                            Text("Scanning…")
                        } else {
                            Image(systemName: "waveform.badge.magnifyingglass")
                            Text("Start Scan")
                        }
                        Spacer()
                    }
                }
                .disabled(device.isScanning || !paramsValid || startRefusal != nil)
                // Off, gray, with the reason under it (#2157, GAP-U18).
                if let refusal = startRefusal {
                    Text(refusal.message)
                        .font(.footnote).foregroundColor(.red)
                        .fixedSize(horizontal: false, vertical: true)
                }
                // The base station refused the scan, or nothing came back.
                if let problem = device.scanProblem {
                    Text(problem)
                        .font(.footnote).foregroundColor(.red)
                        .fixedSize(horizontal: false, vertical: true)
                }
            } footer: {
                Text(ScanStart.deafNote)
            }

            if !device.scanSamples.isEmpty {
                Section("Result") {
                    chart
                        .frame(height: 240)
                        .padding(.vertical, 4)
                    summary
                }

                if hoppingMode {
                    // #150: while hopping there is no single frequency to
                    // move to — the firmware refuses cmd 10 mid-hop, and
                    // the scan's real product is the channel-quality mask
                    // it pushes to the rocket automatically (cmd 15).
                    // Offering Apply here would report success for a
                    // change the firmware rejects.
                    Section("Change Channel") {
                        Label("Hopping: noisy channels from this scan are now skipped automatically. No frequency change needed.",
                              systemImage: "checkmark.circle")
                            .font(.caption)
                            .foregroundColor(.secondary)
                    }
                } else {
                    channelSection
                }
            }
        }
        .navigationTitle("Frequency Scan")
        .navigationBarTitleDisplayMode(.inline)
        .toolbar {
            ToolbarItem(placement: .navigationBarTrailing) {
                if !isPage { Button("Done") { dismiss() } }
            }
        }
        .alert(ScanChannelPick.confirmTitle, isPresented: $showApplyConfirm, presenting: confirmMHz) { f in
            Button("Apply", role: .destructive) { device.autoApplyFrequency(f) }
            Button("Cancel", role: .cancel) { }
        } message: { f in
            Text(ScanChannelPick.confirmMessage(f))
        }
        .onChange(of: device.scanSamples) { _ in pickMHz = nil }
    }

    /// Why a scan may not start now: the base station hears no rocket while
    /// it scans, and refuses one during a flight itself.
    private var startRefusal: ScanStartRefusal? {
        ScanStart.refusal(isConnected: device.isConnected,
                          heardInFlight: device.hearsRocketInFlight())
    }

    // MARK: - Channel pick (Fixed Channel only)

    @ViewBuilder private var channelSection: some View {
        Section {
            if let bw = bandwidthKHz {
                if let picked = pickedSample {
                    let recommendedID = recommendedSample?.id
                    Picker("Channel", selection: pickBinding(picked)) {
                        ForEach(channelChoices) { s in
                            Text(rowText(s, isRecommended: s.id == recommendedID)).tag(s.freqMHz)
                        }
                    }
                    .pickerStyle(.navigationLink)

                    Button {
                        confirmMHz = picked.freqMHz
                        showApplyConfirm = true
                    } label: {
                        HStack {
                            Spacer()
                            Image(systemName: "dot.radiowaves.left.and.right")
                            Text(ScanChannelPick.applyLabel(picked.freqMHz))
                            Spacer()
                        }
                    }
                    .disabled(applyRefusal != nil || isCurrent(picked) || device.frequencyMove?.failed == false)

                    if let move = device.frequencyMove, !move.failed {
                        Text(move.text(currentMHz: nil)).font(.caption).foregroundColor(.secondary)
                    } else if let refusal = applyRefusal {
                        Text(refusal.rawValue)
                            .font(.caption).foregroundColor(.orange)
                    } else if let move = device.frequencyMove {
                        Text(move.text(currentMHz: device.rocketConfig?.loraFreqMHz))
                            .font(.caption).foregroundColor(.orange)
                    } else if isCurrent(picked) {
                        Text(ScanChannelPick.alreadyOnChannel)
                            .font(.caption).foregroundColor(.secondary)
                    } else {
                        Text(ScanChannelPick.applyHelp)
                            .font(.caption).foregroundColor(.secondary)
                    }
                } else {
                    Text(ScanChannelPick.noChoice(region: regionCode))
                        .font(.caption).foregroundColor(.orange)
                }
                Text(ScanChannelPick.bandNote(bwKHz: bw, region: regionCode))
                    .font(.caption).foregroundColor(.secondary)
            } else {
                // No bandwidth yet means no readback (or no base station):
                // the refusal names which.
                Text((applyRefusal ?? .configMissing).rawValue)
                    .font(.caption).foregroundColor(.orange)
            }
        } header: {
            Text("Change Channel")
        }
    }

    private func pickBinding(_ picked: FrequencyScanSample) -> Binding<Float> {
        Binding(get: { picked.freqMHz }, set: { pickMHz = $0 })
    }

    private func rowText(_ s: FrequencyScanSample, isRecommended: Bool) -> String {
        ScanChannelPick.rowText(
            freqMHz: s.freqMHz, rssiDbm: s.rssiDbm,
            isRecommended: isRecommended,
            isCurrent: isCurrent(s))
    }

    private func isCurrent(_ s: FrequencyScanSample) -> Bool {
        ScanChannelPick.sameChannel(s.freqMHz, device.rocketConfig?.loraFreqMHz)
    }

    /// Re-evaluated on every view update so the button enables as soon as
    /// the rocket beacons in and disables again if it goes silent.
    private var applyRefusal: BLEDevice.AutoApplyRefusal? {
        device.autoApplyRefusalReason()
    }

    /// #150: link is in frequency-hopping mode (readback truth).
    private var hoppingMode: Bool {
        device.rocketConfig?.loraHopDisabled == false
    }

    /// The base station's current bandwidth; picking needs it to know which
    /// channels fit the band.
    private var bandwidthKHz: Float? { device.rocketConfig?.loraBwKHz }

    /// The base station's LoRa region in force ("lrg"); 0 = none or firmware
    /// from before regions, which keeps the 902–928 MHz rule.
    private var regionCode: UInt8 { device.rocketConfig?.loraRegion ?? 0 }

    /// Channels on offer, low to high.  Empty while hopping (nothing to pick)
    /// or before the readback.
    private var channelChoices: [FrequencyScanSample] {
        guard !hoppingMode, let bw = bandwidthKHz else { return [] }
        return ScanChannelPick.choices(device.scanSamples, bwKHz: bw, region: regionCode)
    }

    private var recommendedSample: FrequencyScanSample? {
        guard !hoppingMode, let bw = bandwidthKHz else { return nil }
        return ScanChannelPick.recommended(device.scanSamples, bwKHz: bw, region: regionCode)
    }

    /// The channel Apply would send: the user's pick, else the recommendation.
    private var pickedSample: FrequencyScanSample? {
        guard !hoppingMode, let bw = bandwidthKHz else { return nil }
        return ScanChannelPick.resolve(pickMHz: pickMHz, samples: device.scanSamples, bwKHz: bw,
                                       region: regionCode)
    }

    // MARK: - Derived values

    private var paramsValid: Bool {
        stopMHz > startMHz && stepKHz > 0 && dwellMs > 0 && estimatedChannels <= 128
    }

    private var estimatedChannels: Int {
        guard stepKHz > 0, stopMHz > startMHz else { return 0 }
        let span = (stopMHz - startMHz) * 1000.0
        return Int(span / stepKHz) + 1
    }

    private var estimatedDurationLabel: String {
        let totalMs = Double(estimatedChannels) * (dwellMs + 2.0)   // ~2 ms overhead per step
        if totalMs < 1000 {
            return String(format: "%.0f ms", totalMs)
        }
        return String(format: "%.1f s", totalMs / 1000.0)
    }

    private var quietestSample: FrequencyScanSample? {
        device.scanSamples.min(by: { $0.rssiDbm < $1.rssiDbm })
    }

    @ViewBuilder private var summary: some View {
        if let quiet = quietestSample {
            HStack {
                Text("Quietest channel")
                Spacer()
                Text(String(format: "%.2f MHz  \u{00B7}  %d dB",
                            quiet.freqMHz, marginDb(quiet.rssiDbm)))
                    .foregroundColor(.green)
                    .font(.system(.body, design: .monospaced))
            }
            let noisy = device.scanSamples.filter { marginDb($0.rssiDbm) < quietMarginDb }
            HStack {
                Text("Below \(quietMarginDb) dB margin")
                Spacer()
                Text("\(noisy.count) of \(device.scanSamples.count)")
                    .foregroundColor(noisy.isEmpty ? .green : .orange)
                    .font(.system(.body, design: .monospaced))
            }
        }
    }

    private var chartDomain: ClosedRange<Double> {
        // Prefer the actual scanned range; fall back to the form values so
        // Swift Charts never auto-extends to zero and crushes the bars into
        // a sliver at the right edge.
        if let first = device.scanSamples.first, let last = device.scanSamples.last {
            let lo = Double(min(first.freqMHz, last.freqMHz))
            let hi = Double(max(first.freqMHz, last.freqMHz))
            // Pad half a step either side so the first/last bars aren't clipped.
            let padMHz = Double(last.freqMHz - first.freqMHz) / Double(max(device.scanSamples.count - 1, 1)) * 0.5
            return (lo - padMHz)...(hi + padMHz)
        }
        return startMHz...stopMHz
    }

    /// Green = comfortable, orange = noisy.  On a Fixed Channel link the
    /// picked bar is blue and bars that cannot be picked (bandwidth would
    /// leave the band: the region's, or 902–928 MHz with none) are grey.
    private func barColor(_ s: FrequencyScanSample, picked: FrequencyScanSample?,
                          pickable: Set<UUID>?) -> Color {
        if let picked, picked.id == s.id { return .blue }
        if let pickable, !pickable.contains(s.id) { return Color.gray.opacity(0.4) }
        return marginDb(s.rssiDbm) >= quietMarginDb ? .green : .orange
    }

    @ViewBuilder private var chart: some View {
        let offer = channelChoices
        let picked = pickedSample
        let pickable: Set<UUID>? = picked == nil ? nil : Set(offer.map(\.id))
        Chart(device.scanSamples) { s in
            BarMark(
                x: .value("Freq", Double(s.freqMHz)),
                y: .value("Margin", marginDb(s.rssiDbm)),
                width: .fixed(6)
            )
            .foregroundStyle(barColor(s, picked: picked, pickable: pickable))
        }
        .chartOverlay { proxy in
            // Tap a bar to pick it.  Bars are 6 pt wide, so the tap picks the
            // nearest channel on offer rather than demanding a direct hit.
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
        .chartXScale(domain: chartDomain)
        .chartYScale(domain: 0...100)
        .chartYAxisLabel("Noise Margin (dB)")
        .chartXAxisLabel("Frequency (MHz)")
        .chartXAxis {
            AxisMarks(values: .automatic(desiredCount: 5)) { value in
                AxisGridLine()
                AxisTick()
                if let mhz = value.as(Double.self) {
                    AxisValueLabel { Text(String(format: "%.0f", mhz)) }
                }
            }
        }
    }
}
