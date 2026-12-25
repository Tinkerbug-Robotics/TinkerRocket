//
//  ServoTestView.swift
//  TinkerRocketApp
//
//  Manual servo test mode. Presents a slider per servo spanning the rocket's
//  fin calibration (servo_min_us<->finMinDeg, servo_max_us<->finMaxDeg), so
//  the test can command the full mechanical travel — different models use
//  different servos/cals, so the range is per-rocket, not a fixed ±20. Angles
//  are sent to the rocket in real time. On dismiss, servos return to their
//  midpoints.
//

import SwiftUI

/// The test with the fin limits of the rocket it moves. A base station relays
/// it to its focused rocket, so the limits are THAT rocket's — never the active
/// one's, which belongs to the last direct link — and only when its board is
/// known to hold them. On a direct link they are the board's rocket's, once the
/// board is matched. No known limits, no test, and what to do about it:
/// connecting to the board does not help while the rocket would refuse them.
struct ServoTestSheet: View {
    @ObservedObject var device: BLEDevice
    @EnvironmentObject private var profileStore: RocketProfileStore
    @EnvironmentObject private var syncer: ActiveRocketSyncer
    @EnvironmentObject private var fleet: BLEFleet

    var body: some View {
        let settings = device.isBaseStation ? focusedSettings(holding: .servo)
            : syncer.isMatched(device) ? profileStore.profile(boundToUnitID: device.unitID) : nil
        let notSent = focusedSettings().flatMap {
            $0.owned.contains(.servo) ? SettingsLimits.notSentText(.servo, $0) : nil
        }
        ServoTestView(device: device,
                      finMinDeg: Double(settings?.finMinDeg ?? -20),
                      finMaxDeg: Double(settings?.finMaxDeg ?? 20),
                      unavailableReason: settings != nil ? nil
                          : device.isBaseStation ? notSent ?? ServoTestView.unboundRelayReason
                          : syncer.waitingText(for: device))
    }

    /// Those of a base station's focused rocket. `holding`: only when its board
    /// is known to hold that group.
    private func focusedSettings(holding group: ConfigGroup? = nil) -> RocketProfile? {
        device.focusRocketID.flatMap { rid in
            profileStore.profile(
                networkID: device.networkID, rocketID: rid,
                name: device.remoteRockets.first { $0.rocketID == rid }?.unitName,
                knownDevices: fleet.knownDevices, holding: group)
        }
    }
}

struct ServoTestView: View {
    @ObservedObject var device: BLEDevice
    @Environment(\.dismiss) var dismiss

    // Fin-angle endpoints the test may command, from the rocket's fin
    // calibration. Falls back to ±20° when no calibration is available.
    var finMinDeg: Double = -20
    var finMaxDeg: Double = 20
    /// Set when the test must not run: the sliders stay disabled, nothing is
    /// sent, and this says why.
    var unavailableReason: String? = nil

    /// A relayed rocket's fin limits are known only once its board has been
    /// read or sent them over a direct Bluetooth link.
    static let unboundRelayReason =
        "Connect to this rocket over Bluetooth once to load its fin limits"

    /// Why nothing is sent now: there is no test here, or its angles wait.
    private var hold: String? { unavailableReason ?? device.servoTestHold }

    @State private var angles: [Double] = [0, 0, 0, 0]

    private var range: ClosedRange<Double> {
        let lo = Swift.min(finMinDeg, finMaxDeg)
        let hi = Swift.max(finMinDeg, finMaxDeg)
        return lo < hi ? lo...hi : -20...20
    }
    private let step: Double = 0.5

    var body: some View {
        NavigationView {
            Form {
                if let hold {
                    Section {
                        Label(hold, systemImage: unavailableReason == nil ? "clock" : "link.badge.plus")
                            .foregroundColor(.orange)
                    }
                }
                Section(header: Text("Servo Angles")) {
                    ForEach(0..<4, id: \.self) { index in
                        VStack(alignment: .leading, spacing: 4) {
                            HStack {
                                Text("Servo \(index + 1)")
                                    .font(.headline)
                                Spacer()
                                Text(String(format: "%.1f°", angles[index]))
                                    .font(.system(.body, design: .monospaced))
                                    .foregroundColor(.secondary)
                            }
                            Slider(
                                value: $angles[index],
                                in: range,
                                step: step
                            ) {
                                Text("Servo \(index + 1)")
                            }
                            .onChange(of: angles[index]) { _ in
                                sendAngles()
                            }
                            .disabled(hold != nil)
                        }
                        .padding(.vertical, 4)
                    }
                }

                Section {
                    Button {
                        angles = [0, 0, 0, 0]
                        sendAngles()
                    } label: {
                        HStack {
                            Image(systemName: "arrow.counterclockwise")
                            Text("Center All")
                        }
                        .frame(maxWidth: .infinity)
                        .foregroundColor(.white)
                    }
                    .listRowBackground(hold == nil ? Color.blue : Color.gray)
                    .disabled(hold != nil)
                }

                // Below the sliders: they don't jump when it goes with their next step.
                if let refusal = device.startRefusal, refusal.test == .servoTest {
                    Section {
                        Label(refusal.text, systemImage: "exclamationmark.triangle.fill")
                            .foregroundColor(.orange)
                    }
                }
            }
            .navigationTitle("Servo Test")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .navigationBarTrailing) {
                    Button("Done") {
                        dismiss()
                    }
                }
            }
            .onAppear {
                // Send initial zero angles
                sendAngles()
            }
            .onChange(of: hold) { hold in
                // After a wait, what the sliders show. Not through sendAngles():
                // this closure is of the body before the change, where the
                // reason still stands.
                if hold == nil { device.sendServoTestAngles(angles) }
            }
            .onDisappear {
                // Stop servo test — servos return to midpoints. Nothing was
                // started when the test was unavailable.
                if unavailableReason == nil { device.sendServoTestStop() }
            }
        }
    }

    private func sendAngles() {
        guard unavailableReason == nil else { return }
        device.sendServoTestAngles(angles)
    }
}
