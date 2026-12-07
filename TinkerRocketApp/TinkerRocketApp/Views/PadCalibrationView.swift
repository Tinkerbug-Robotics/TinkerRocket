//
//  PadCalibrationView.swift
//  TinkerRocketApp
//
//  Gyro calibration: the firmware's pad calibration (#1600 phase 5), opened
//  from Settings → General → Calibration as "Gyro Calibration" (it was "Pad
//  Calibration", and "Gyro & Accel Calibration" before that; the six-face
//  screen is the accelerometer's calibration). One button starts it at once:
//  command 75. The flight computer runs the gyro/accel window command 21
//  always ran. The GNSS pad survey shown below is a rolling window of the
//  last 2 minutes that nothing restarts (pad_average.h). The broadcast
//  ionosphere is no part of this screen: the phone sends it on its own when a
//  rocket's status shows an older set (command 84, BLEDevice.offerIonosphere).
//  75 carries the set only when the rocket still shows an older one, which is
//  firmware from before command 84.
//
//  The rocket reports in 0xD0 frames once a second on the ground, so this is a
//  live display, not a timer: determinate progress through the ~10 s window,
//  then its result; and on a board with the raw-GNSS filter, the survey —
//  satellites, ephemeris, corrections, ionosphere, pad average — which keeps
//  going until launch.
//
//  Older firmware ignores 75 and never sends 0xD0. BLEDevice.startPadCalibration
//  then sends 21 after 3 s, and this screen runs the flow it always ran for
//  21: a 12 s spinner and a gravity check from telemetry. Either way the 0xCB
//  readback at the window's close is snapshotted into the active profile
//  (#132), as it always was.
//

import SwiftUI

struct PadCalibrationView: View {
    @ObservedObject var device: BLEDevice
    @EnvironmentObject var store: RocketProfileStore
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial

    /// The phone's side of a start, until the rocket's frames take over.
    private enum Start: Equatable {
        case idle
        /// 75 is out; waiting for the frame that shows the window open.
        case sent
        /// Older firmware: 21 went out instead and the old 12 s spinner runs.
        case legacy
    }
    @State private var start: Start = .idle
    /// Which start the timers belong to, so a stale one cannot end a newer one.
    @State private var startGeneration = 0
    /// Set when the user kicks off a cal so the next sensor-cal readback gets
    /// snapshotted into the active profile (#132) — not arbitrary frames.
    @State private var pendingCalSnapshot = false
    @State private var showGravityWarning = false
    @State private var gravityMag: Float = 0.0
    @State private var gravityError: Float = 0.0

    private var status: PadCalStatus? { device.padCalStatus }

    /// Calibrations run on the rocket: connected directly and powered on.
    private var canRun: Bool {
        device.isConnected && !device.isBaseStation && device.telemetry.pwr_pin_on
    }

    private var busy: Bool { start != .idle || status?.state == .running }

    var body: some View {
        Form {
            startSection
            if let s = status {
                gyroAccelSection(s)
                if s.runsRawGnss { gnssSection(s) }
            } else if start != .idle {
                Section("Gyro") {
                    HStack(spacing: 10) {
                        ProgressView()
                        Text(start == .legacy ? "Calibrating the gyro (about 10 s)…" : "Starting…")
                    }
                }
            }
        }
        .navigationTitle("Gyro Calibration")
        .navigationBarTitleDisplayMode(.inline)
        .onAppear {
            // The frames keep coming on the ground, so this screen is a live
            // display: keep it awake. Connecting already did (BLEDevice
            // .onConnect) and the last disconnect re-arms auto-lock; this
            // restates it for this screen and leaves the release to them.
            if device.isConnected { UIApplication.shared.isIdleTimerDisabled = true }
        }
        // The legacy flow's check (#1059); frames carry their own (below).
        .alert("Accelerometer Warning", isPresented: $showGravityWarning) {
            Button("OK", role: .cancel) { }
        } message: {
            Text("Low-g accelerometer reads \(UnitFormatter.acceleration(Double(gravityMag), system: unitSystem)), \(String(format: "%.1f", gravityError))% off gravity (\(UnitFormatter.acceleration(9.80665, system: unitSystem))). Consider running a bench calibration before flight.")
        }
        // Snapshot the freshly-run sensor cal into the active profile (#132),
        // tagged with this board's id so the syncer re-applies it on connect.
        // The 0xCB frame comes at the window's close for 75 and 21 alike.
        .onChange(of: device.sensorCalStatus) { newStatus in
            guard pendingCalSnapshot, let s = newStatus, s.valid,
                  !device.unitID.isEmpty, let id = store.activeId else { return }
            pendingCalSnapshot = false
            store.update(id) { $0.sensorCal = SensorCalData(status: s, unitID: device.unitID) }
        }
        .onChange(of: device.padCalStatus) { newStatus in
            guard let s = newStatus else { return }
            // Frames flowing drive the display: a legacy spinner started for
            // a rocket that was slow to report gives way to them.
            if start == .legacy { start = .idle }
            if start == .sent, s.state == .running || s.state == .refused { start = .idle }
        }
    }

    // MARK: - Sections

    private var startSection: some View {
        Section {
            Button(action: startCalibration) {
                HStack {
                    Label(buttonTitle, systemImage: "gyroscope")
                    Spacer()
                    if busy { ProgressView() }
                }
            }
            .disabled(busy || !canRun)
            Text("Set the rocket down and keep it still for about 10 s.")
                .font(.caption).foregroundColor(.secondary)
            if !canRun {
                Label(device.isBaseStation
                          ? "Connect to the rocket itself to calibrate it."
                          : "Connect to the rocket and power it on to calibrate it.",
                      systemImage: "bolt.slash")
                    .font(.caption).foregroundColor(.orange)
            }
        }
    }

    private var buttonTitle: String {
        switch start {
        case .sent: return "Starting…"
        case .legacy: return "Calibrating…"
        case .idle: return status?.state == .running ? "Calibrating…" : "Start Gyro Calibration"
        }
    }

    private func gyroAccelSection(_ s: PadCalStatus) -> some View {
        Section {
            if start == .sent {
                // Not the last calibration's result while this one starts.
                HStack(spacing: 10) {
                    ProgressView()
                    Text("Starting…")
                }
            } else if s.state == .running {
                ProgressView(value: Double(min(s.calProgress, 100)), total: 100) {
                    Text(s.gyroAccelText)
                }
            } else {
                Label(s.gyroAccelText, systemImage: Self.icon(s.state))
                    .foregroundColor(Self.color(s.state))
                if let warning = s.gravityWarningText {
                    Text(warning).font(.caption).foregroundColor(.orange)
                }
            }
        } header: {
            Text("Gyro")
        } footer: {
            Text(PadCalStatus.windowFooter)
        }
    }

    private func gnssSection(_ s: PadCalStatus) -> some View {
        Section {
            if s.padMismatch {
                Label(PadCalStatus.padMismatchText, systemImage: "exclamationmark.triangle.fill")
                    .foregroundColor(.orange)
            }
            ForEach(s.gnssRows) { row in
                LabeledContent(row.label, value: row.value)
            }
        } header: {
            Text("GNSS Pad Survey")
        } footer: {
            Text(PadCalStatus.surveyFooter)
        }
    }

    private static func icon(_ state: PadCalStatus.CalState?) -> String {
        switch state {
        case .done?: return "checkmark.circle.fill"
        case .rejected?, .refused?: return "exclamationmark.triangle.fill"
        default: return "circle.dashed"
        }
    }

    private static func color(_ state: PadCalStatus.CalState?) -> Color {
        switch state {
        case .done?: return .green
        case .rejected?, .refused?: return .orange
        default: return .secondary
        }
    }

    // MARK: - Actions

    private func startCalibration() {
        startGeneration += 1
        let gen = startGeneration
        pendingCalSnapshot = true
        start = .sent
        // No fetch and no wait: what the phone holds, and only if the rocket
        // shows an older set (no status: firmware from before 0xD0).
        let iono = IonosphereOffer.setToSend(phone: device.ionosphere.held?.klobuchar,
                                             rocketDay: Int(status?.ionoGpsDay ?? 0))
        device.startPadCalibration(iono) { runLegacyFlow(gen) }
        // The net under "Starting…" if the frame that shows the start never
        // comes (a lost write; a refusal arrives as `refused`).
        DispatchQueue.main.asyncAfter(deadline: .now() + 4) {
            if gen == startGeneration, start == .sent { start = .idle }
        }
    }

    /// Older firmware: BLEDevice has sent 21; run the flow 21 always had.
    private func runLegacyFlow(_ gen: Int) {
        guard gen == startGeneration else { return }
        start = .legacy
        // Calibration takes ~10 seconds (1000 samples x 10ms)
        DispatchQueue.main.asyncAfter(deadline: .now() + 12.0) {
            // Frames took over: their result stands, not this blind check.
            guard gen == startGeneration, start == .legacy else { return }
            start = .idle

            // Check gravity magnitude from low-g accelerometer
            let lx = device.telemetry.low_g_x ?? 0
            let ly = device.telemetry.low_g_y ?? 0
            let lz = device.telemetry.low_g_z ?? 0
            let mag = sqrtf(lx * lx + ly * ly + lz * lz)
            let expected: Float = 9.80665
            let errorPct = fabsf(mag - expected) / expected * 100.0

            // Only alert if we actually have accel data (mag > 0)
            if mag > 0.1 && errorPct > 3.0 {
                gravityMag = mag
                gravityError = errorPct
                showGravityWarning = true
            }
        }
    }
}
