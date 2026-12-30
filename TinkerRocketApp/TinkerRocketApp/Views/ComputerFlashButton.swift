//
//  ComputerFlashButton.swift
//  TinkerRocketApp
//
//  The Flash button of the one-computer update on the firmware screen, with
//  what keeps it off and the question it asks first (#2157, GAP-U2). Before
//  this it was off only for no file, no link, a finished run or a refused
//  image, and it started with no question, while the whole-board update beside
//  it refused in flight, while firing and on a low battery, and asked about
//  the charges. Now both go by RocketUpdatePlan, and say the same words.
//  Android twin: FlashButton in FirmwareUpdateScreen.kt.
//

import SwiftUI

struct ComputerFlashButton: View {
    @ObservedObject var device: BLEDevice
    /// The flight computer, through the out computer. Never true for a base
    /// station.
    let targetIsFC: Bool
    let hasFile: Bool
    /// The picked image does not belong on this computer (#773).
    let imageRefused: Bool
    /// The last run reached the board: the same file is not flashed twice.
    let completed: Bool
    /// The last run failed: the button reads "Try again".
    let failed: Bool
    /// Starts the flash. Called once the rules allow it, and after a yes to
    /// the question for a rocket's board.
    let start: () -> Void

    @State private var asking = false

    var body: some View {
        VStack(alignment: .leading, spacing: 8) {
            Button(action: tap) {
                Label(failed
                      ? "Try again"
                      : (targetIsFC ? "Flash Flight Computer" : "Flash \(device.displayName)"),
                      systemImage: failed ? "arrow.clockwise" : "arrow.up.circle.fill")
                    .frame(maxWidth: .infinity)
            }
            .buttonStyle(.borderedProminent)
            // A FAILED run stays retryable. Only a run that actually landed
            // (.verified / .rollbackDetected / .versionNotReported) disables the button, so a finished
            // flash can't be repeated by a stray tap. Previously any terminal state
            // disabled it and re-picking the file was the sole way back to .idle —
            // after a failure that reads as "the app is stuck", and it makes the
            // obvious response to a transient failure (press it again) impossible.
            // #773: a refused image is not flashable. The far end validates only
            // size and SHA-256, and the out computer and base station are both
            // ESP32-S3 with identical app slots — so if this does not stop it,
            // nothing does until the wrong image fails to boot.
            .disabled(!hasFile || completed || imageRefused || refusal != nil)

            // Off, gray, with the reason under it.
            if let reason {
                Text(reason)
                    .font(.footnote).foregroundColor(.red)
                    .fixedSize(horizontal: false, vertical: true)
            } else if asksAboutCharges, !completed, device.telemetry.chargeUnknown {
                Text(RocketUpdateText.chargeUnknown)
                    .font(.footnote).foregroundColor(.orange)
                    .fixedSize(horizontal: false, vertical: true)
            }
        }
        .alert(RocketUpdateText.title(for: targetIsFC ? .flightComputer : .outComputer),
               isPresented: $asking) {
            Button(RocketUpdateText.confirm) {
                // The rocket may have left the pad while the question stood.
                if refusal == nil { start() }
            }
            Button(RocketUpdateText.cancel, role: .cancel) {}
        } message: {
            Text(RocketUpdateText.question)
        }
    }

    private var asksAboutCharges: Bool {
        RocketUpdatePlan.asksAboutCharges(isBaseStation: device.isBaseStation)
    }

    /// Why a flash may not start now, by the one rule of both apps.
    private var refusal: RocketUpdateRefusal? {
        RocketUpdatePlan.computerStartRefusal(isConnected: device.isConnected,
                                              isBaseStation: device.isBaseStation,
                                              state: device.telemetry.state,
                                              pyroArmed: device.telemetry.pyro_armed,
                                              soc: device.telemetry.soc,
                                              battery: device.telemetry.batteryCode,
                                              volts: device.telemetry.voltage,
                                              heardInFlight: device.hearsRocketInFlight(),
                                              baseSoc: device.telemetry.bs_soc)
    }

    /// The refusal in words. Not after a run that reached the board, where the
    /// button is off for good, and not for a dropped link after a failed run,
    /// which OTAReconnectHint says right above.
    private var reason: String? {
        guard let refusal, !completed, !(failed && refusal == .notConnected) else { return nil }
        if device.isBaseStation {
            return refusal.message(soc: device.telemetry.bs_soc)
        }
        return refusal.message(soc: device.telemetry.soc, battery: device.telemetry.batteryCode,
                               volts: device.telemetry.voltage)
    }

    private func tap() {
        guard refusal == nil else { return }
        if asksAboutCharges { asking = true } else { start() }
    }
}
