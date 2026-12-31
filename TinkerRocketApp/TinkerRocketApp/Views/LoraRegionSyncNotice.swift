//
//  LoraRegionSyncNotice.swift
//  TinkerRocketApp
//
//  Above the connected page: what the app did about a base station and a
//  rocket on different LoRa regions, or the question it can't answer itself
//  (LoraRegionSync). Android twin: LoraRegionSyncNotice.kt.
//

import Combine
import SwiftUI

struct LoraRegionSyncNotice: ViewModifier {
    @ObservedObject var fleet: BLEFleet
    @StateObject private var syncer = LoraRegionSyncer()
    private let tick = Timer.publish(every: 2, on: .main, in: .common).autoconnect()

    func body(content: Content) -> some View {
        VStack(spacing: 12) {
            ForEach(syncer.notices) { notice in
                LoraRegionNoticeCard(notice: notice) { syncer.choose($0, fleet.devices) }
            }
            content
        }
        .onReceive(tick) { _ in syncer.run(fleet.devices) }
    }
}

struct LoraRegionNoticeCard: View {
    let notice: LoraRegionSyncer.Notice
    let onChoose: (LoraRegionSyncer.Choice) -> Void

    var body: some View {
        VStack(alignment: .leading, spacing: 8) {
            Label(notice.text, systemImage: notice.warn ? "exclamationmark.triangle.fill" : "checkmark.circle")
                .font(.caption)
                .foregroundColor(notice.warn ? TRColor.rowCaution : .secondary)
            if !notice.choices.isEmpty {
                HStack {
                    ForEach(notice.choices) { choice in
                        Button(choice.title) { onChoose(choice) }.buttonStyle(.bordered).font(.subheadline)
                    }
                }
            }
        }
        .frame(maxWidth: .infinity, alignment: .leading)
        .accessibilityElement(children: .contain)
    }
}

extension View {
    /// Match the LoRa regions of the connected boards, and say so above.
    func loraRegionSync(_ fleet: BLEFleet) -> some View { modifier(LoraRegionSyncNotice(fleet: fleet)) }
}
