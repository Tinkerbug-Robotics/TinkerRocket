//
//  RestoredFlightCard.swift
//  TinkerRocketApp
//
//  Over the dashboard's cards while the board flies a flight that it took up
//  again after a restart, with the button that asks it to end that flight
//  (#2157 T03-S8; `RestoredFlight`).  Android twin: `RestoredFlightCard`.
//

import SwiftUI

struct RestoredFlightCard: View {
    let text: String
    let answer: RestoredFlight.Answer?
    /// No order without a link.
    let connected: Bool
    let onEnd: () -> Void

    @State private var asking = false

    var body: some View {
        VStack(alignment: .leading, spacing: 10) {
            Label {
                Text(text)
                    .font(.subheadline)
                    .fixedSize(horizontal: false, vertical: true)
            } icon: {
                Image(systemName: "exclamationmark.triangle.fill")
                    .foregroundColor(.red)
            }
            Button(RestoredFlight.button) { asking = true }
                .buttonStyle(.bordered)
                .tint(TRColor.rowStop)
                .disabled(!connected || answer?.isOpen == true)
            if let line = answer.flatMap(RestoredFlight.line) {
                Text(line.text)
                    .font(.caption)
                    .foregroundColor(line.level == .caution ? TRColor.rowCaution : .secondary)
                    .fixedSize(horizontal: false, vertical: true)
            }
        }
        .frame(maxWidth: .infinity, alignment: .leading)
        .padding()
        .background(Color.red.opacity(0.12))
        .cornerRadius(10)
        .alert(RestoredFlight.askTitle, isPresented: $asking) {
            Button("Cancel", role: .cancel) {}
            Button(RestoredFlight.confirm, role: .destructive, action: onEnd)
        } message: {
            Text(RestoredFlight.askText)
        }
    }
}
