//
//  FrequencyEntryView.swift
//  TinkerRocketApp
//
//  The base station's settings, Frequency: a frequency typed in, for one that
//  a scan does not offer (user 2026-12-28: "there is no option to set the
//  frequency"). It moves the base station and its rockets together, the same
//  way as the Frequency Scan does. What may be typed, and the words, are in
//  ScanChannelPick. Android twin: FrequencyDialog in SettingsScreen.kt.
//

import SwiftUI

struct FrequencyEntryView: View {
    /// Not observed here: the field's section is not redrawn with what the
    /// board sends while someone types in it (#361).
    let device: BLEDevice
    @Environment(\.dismiss) private var dismiss
    @State private var text: String
    @FocusState private var typing: Bool

    /// Opens on the frequency in use, or on `text`.
    init(device: BLEDevice, text: String? = nil) {
        self.device = device
        _text = State(initialValue: text ?? device.rocketConfig?.loraFreqMHz.map(ScanChannelPick.mhzText) ?? "")
    }

    var body: some View {
        Form {
            Section {
                HStack {
                    Text(LoraRegionText.rowFrequency)
                    Spacer()
                    TextField("915.50", text: $text)
                        .keyboardType(.decimalPad)
                        .multilineTextAlignment(.trailing)
                        .focused($typing)
                        .accessibilityLabel("Frequency in MHz")
                    Text("MHz").foregroundColor(.secondary)
                }
            }
            FrequencySwitchSection(device: device, text: text) { dismiss() }
        }
        .navigationTitle(LoraRegionText.rowFrequency)
        .navigationBarTitleDisplayMode(.inline)
        .onAppear { typing = true }
    }
}

/// The button, what may be typed, and why it can't be sent now. The settings
/// page says how the move goes, so that is where a tap leads back to.
private struct FrequencySwitchSection: View {
    @ObservedObject var device: BLEDevice
    let text: String
    let onSent: () -> Void

    var body: some View {
        let cfg = device.rocketConfig
        let region = cfg?.loraRegion ?? LoraRegion.none
        let refusal = device.autoApplyRefusalReason()
        let moving = device.frequencyMove.flatMap { $0.failed ? nil : $0 }
        let problem = cfg?.loraBwKHz.flatMap {
            ScanChannelPick.entryProblem(text, bwKHz: $0, region: region, currentMHz: cfg?.loraFreqMHz)
        }
        let typed = ScanChannelPick.parseMHz(text)
        Section {
            Button {
                if let typed, device.autoApplyFrequency(typed) { onSent() }
            } label: {
                Text(typed.map(ScanChannelPick.switchLabel) ?? "Switch").frame(maxWidth: .infinity)
            }
            .disabled(typed == nil || problem != nil || refusal != nil || moving != nil)
        } footer: {
            VStack(alignment: .leading, spacing: 6) {
                if let moving {
                    Text(moving.text(currentMHz: nil))
                } else if let refusal {
                    Text(refusal.rawValue).foregroundColor(.orange)
                } else if let problem {
                    // The frequency in use is what the page opens on: no fault.
                    Text(problem).foregroundColor(problem == ScanChannelPick.alreadyOnChannel ? .secondary : .orange)
                }
                if let bw = cfg?.loraBwKHz { Text(ScanChannelPick.entryNote(bwKHz: bw, region: region)) }
                Text(ScanChannelPick.switchHelp)
            }
        }
    }
}
