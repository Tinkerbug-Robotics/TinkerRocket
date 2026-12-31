//
//  PyroQuestionSheet.swift
//  TinkerRocketApp
//
//  The question the sync asks before it sends a rocket's pyro change over pyro
//  settings on the board that this phone neither sent nor read: another phone
//  may have set them (docs/plans/rockets-and-devices.md, "Pyro settings the
//  phone has not seen"). Both sets side by side, channel by channel, and
//  nothing is sent until a person chooses. The words are BoardText's, the same
//  on Android.
//

import SwiftUI

struct PyroQuestionSheet: View {
    @ObservedObject var device: BLEDevice
    /// Put off: the question stays on the board's settings line.
    let notNow: () -> Void
    @EnvironmentObject private var syncer: ActiveRocketSyncer
    @EnvironmentObject private var store: RocketProfileStore

    var body: some View {
        Form {
            if let question = syncer.pyroQuestion, syncer.isAttached(device) {
                let rocket = store.rocket(question.rocketId)?.name ?? BoardText.newRocket
                Section {
                    Label {
                        Text(BoardText.pyroQuestionTitle(board: device.boardName))
                    } icon: {
                        Image(systemName: "exclamationmark.triangle.fill").foregroundColor(.orange)
                    }
                    .font(.headline)
                    .accessibilityAddTraits(.isHeader)
                    Text(BoardText.pyroQuestionMessage(rocket: rocket))
                        .font(.caption).foregroundColor(.secondary)
                }
                Section {
                    ForEach(BoardText.pyroQuestionRows(onBoard: question.onBoard.map(\.config),
                                                       ofRocket: question.ofRocket.map(\.config),
                                                       units: .current), id: \.channel) { row in
                        PyroQuestionRow(row: row, rocket: rocket)
                    }
                }
                Section {
                    Button { syncer.answerPyro(keepBoards: false) } label: {
                        Text(BoardText.pyroSendRockets(rocket: rocket)).fontWeight(.semibold).frame(maxWidth: .infinity)
                    }
                    Button { syncer.answerPyro(keepBoards: true) } label: {
                        Text(BoardText.pyroKeepBoards).frame(maxWidth: .infinity)
                    }
                    Button(action: notNow) {
                        Text("Not Now").foregroundColor(.secondary).frame(maxWidth: .infinity)
                    }
                } footer: {
                    Text(BoardText.pyroKeepNote(rocket: rocket))
                }
            }
        }
    }
}

/// One channel: what the board has over what the rocket would send. One that
/// is the same on both takes a single quiet line, so the ones that differ stand
/// out and the buttons stay in sight.
private struct PyroQuestionRow: View {
    let row: BoardText.PyroRow
    let rocket: String

    var body: some View {
        Group {
            if row.differs {
                VStack(alignment: .leading, spacing: 4) {
                    Text(row.channel).font(.subheadline.weight(.semibold))
                    side(BoardText.pyroOnBoard, Text(row.onBoard).fontWeight(.semibold))
                    side(rocket, Text(row.ofRocket).fontWeight(.semibold))
                }
            } else {
                side(row.channel, Text(BoardText.pyroOnBoth(row.onBoard))).foregroundColor(.secondary)
            }
        }
        .accessibilityElement(children: .combine)
    }

    private func side(_ head: String, _ words: Text) -> some View {
        HStack(alignment: .firstTextBaseline) {
            Text(head).font(.caption).foregroundColor(.secondary).frame(width: 110, alignment: .leading)
            words.font(.callout)
        }
    }
}

/// The way to the question, and the only one: it never opens by itself (user,
/// 2026-12-30). Under the settings line that says the pyro settings were not
/// sent.
struct PyroQuestionLink: View {
    @ObservedObject var device: BLEDevice
    @EnvironmentObject private var syncer: ActiveRocketSyncer
    @State private var isAsking = false

    var body: some View {
        if syncer.isAttached(device), syncer.pyroQuestion != nil {
            Button("Choose Pyro Settings") { isAsking = true }
                .font(.caption.weight(.semibold))
                .sheet(isPresented: $isAsking) {
                    PyroQuestionSheet(device: device, notNow: { isAsking = false })
                }
                // Answered, or gone with the link: the sheet goes too.
                .onChange(of: syncer.pyroQuestion) { if $0 == nil { isAsking = false } }
        }
    }
}
