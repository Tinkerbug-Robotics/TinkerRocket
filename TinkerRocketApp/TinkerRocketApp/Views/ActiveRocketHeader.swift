//
//  ActiveRocketHeader.swift
//  TinkerRocketApp
//
//  Top of a direct link's dashboard (issue #132): the rocket its board flies
//  in, the board, a few of the rocket's settings and whether the board has
//  them.  Tapping it opens the rocket picker, or for a board in no rocket the
//  question which one it is in (BoardPrompts).
//

import SwiftUI

struct ActiveRocketHeader: View {
    @ObservedObject var device: BLEDevice
    @EnvironmentObject var store: RocketProfileStore
    @EnvironmentObject var syncer: ActiveRocketSyncer

    var body: some View {
        if !device.unitID.isEmpty, store.rocketOfBoard(device.unitID) == nil {
            Button { device.isChoosingRocket = true } label: { card }
                .buttonStyle(.plain)
        } else {
            NavigationLink(destination: RocketProfileView(device: device)) { card }
                .buttonStyle(.plain)
        }
    }

    private var card: some View {
        let rocket = store.rocket(store.rocketOfBoard(device.unitID))
        let settings = store.settings(of: rocket?.id)
        let text = BoardText.card(identified: !device.unitID.isEmpty, board: device.unitName,
                                  hardwareID: device.unitID, family: device.boardFamily, rocket: rocket?.name)
        return VStack(alignment: .leading, spacing: 6) {
            HStack(spacing: 10) {
                // Always the rocket glyph (this header is about the rocket),
                // accent-tinted to read as tappable.
                DeviceTypeIcon(kind: .rocket, size: 24, tint: .custom(.accentColor))
                    .accessibilityHidden(true)
                VStack(alignment: .leading, spacing: 1) {
                    if text.board != nil {
                        Text("Current Rocket").font(.caption).foregroundColor(.secondary)
                    }
                    Text(text.rocket).font(.headline).foregroundColor(.primary)
                    if let hint = text.hint {
                        Text(hint).font(.caption).foregroundColor(.secondary)
                    }
                }
                Spacer()
                Image(systemName: "chevron.right")
                    .font(.caption).foregroundColor(.secondary)
                    .accessibilityHidden(true)
            }

            if let board = text.board {
                Text(board).font(.subheadline).foregroundColor(.secondary)
            }

            if let settings {
                Text(keyline(settings))
                    .font(.caption).foregroundColor(.secondary)
                // The keyline is the rocket's settings; this is the flight
                // computer's own word on flight stabilization, when the two disagree or it
                // has not given one (FlightStabilizationStateCheck).
                // Flight stabilization flies the fins: no line for a board without them,
                // nor before the rocket has the setting.
                if device.features.finControl, settings.owned.contains(.flightStabilization) {
                    FlightStabilizationStateLine(check: FlightStabilizationStateCheck.evaluate(
                        profile: settings, config: device.rocketConfig,
                        isConnected: device.isConnected,
                        isBaseStation: false))
                }
            }

            // For a board in no rocket the hint above says it.
            if text.hint == nil {
                SyncStatusRow(state: syncer.state(of: device))
                PyroQuestionLink(device: device)
            }
        }
        .padding()
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(Color(.secondarySystemBackground))
        .cornerRadius(10)
    }

    private func keyline(_ p: RocketProfile) -> String {
        // The control mode and camera only where the board has fins and a
        // camera (AppFeatures): a Beetle has neither, and a summary saying
        // "Null Roll \u{2022} RunCam" for it would describe hardware it lacks.
        // And only what the rocket has: until the board is read, the rest is
        // a default that nobody set.
        let features = device.features
        var parts: [String] = []
        if features.finControl, p.owned.isSuperset(of: [.flightStabilization, .rollControl]) {
            parts.append(p.controlModeLabel)
        }
        if features.camera, p.owned.contains(.camera) {
            switch p.cameraType {
            case 1: parts.append("GoPro")
            case 2: parts.append("RunCam")
            default: parts.append("No cam")
            }
        }
        if p.owned.contains(.pyro) {
            let anyPyro = p.pyro1Enabled || p.pyro2Enabled || p.pyro3Enabled || p.pyro4Enabled
            parts.append(anyPyro ? "Pyro on" : "Pyro off")
        }
        parts.append(store.magCalNote(of: device.unitID))
        return parts.joined(separator: " \u{2022} ")
    }
}

extension RocketProfileStore {
    /// What the card says of the board's saved magnetometer calibration. It
    /// stays with the board, but one that was made in another rocket is to be
    /// made again.
    func magCalNote(of unitID: String) -> String {
        guard let cal = calibrations(of: unitID).mag else { return "Uncalibrated" }
        return cal.rocketId == nil || cal.rocketId == rocketOfBoard(unitID) ? "Cal saved" : "Cal from another rocket"
    }
}

/// One line saying whether the flight computer holds the flight stabilization setting the
/// rocket's settings show: red when it will fly something else, orange when
/// nothing from it confirms that flight stabilization is on, nothing otherwise.  Shared by
/// this header and Settings' Control Mode section.
struct FlightStabilizationStateLine: View {
    let check: FlightStabilizationStateCheck

    var body: some View {
        if let line = check.message {
            Label(line, systemImage: check.isMismatch
                  ? "exclamationmark.octagon.fill" : "questionmark.circle")
                .font(.caption)
                .foregroundColor(check.isMismatch ? .red : .orange)
                .fixedSize(horizontal: false, vertical: true)
        }
    }
}
