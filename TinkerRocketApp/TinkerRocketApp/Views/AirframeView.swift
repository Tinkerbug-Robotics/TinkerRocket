//
//  AirframeView.swift
//  TinkerRocketApp
//
//  A rocket's airframe, opened from its page: its CFD, bench and motor
//  numbers, and the steering gains worked out from them (AirframeGains), which
//  a button puts in the rocket's settings. The numbers are the app's own; only
//  the settings go to a board. Android twin: AirframeScreen.kt.
//

import SwiftUI

struct AirframeView: View {
    let rocketId: UUID

    @EnvironmentObject var store: RocketProfileStore

    /// The last gains worked out, and what from.
    @State private var worked: Worked?

    static let title = "Airframe"
    /// Under its row on the rocket's page.
    static let caption = "Its CFD, weight and servo numbers. The app works out the steering gains from them."

    private nonisolated struct Inputs: Equatable, Sendable {
        let airframe: Airframe
        let flight: AirframeGains.Flight
    }

    private struct Worked {
        let inputs: Inputs
        let outcome: AirframeGains.Outcome
    }

    private var airframe: Airframe { store.rocket(rocketId)?.airframe ?? Airframe() }

    /// nil once the rocket is deleted.
    private var inputs: Inputs? {
        store.settings(of: rocketId).map { Inputs(airframe: airframe, flight: $0.airframeFlight) }
    }

    var body: some View {
        Form {
            if let settings = store.settings(of: rocketId) {
                ChangesUnsavedSection()
                tabSection
                tiltSection
                shapeSection
                servoSection
                motorSections
                gainsSection(settings)
            } else {
                Text("This rocket was deleted.").foregroundColor(.secondary)
            }
        }
        .navigationTitle(Self.title)
        // Several motors take an older phone longer than a frame or two.
        .task(id: inputs) {
            guard let inputs else { return }
            let outcome = await Task.detached(priority: .userInitiated) {
                AirframeGains.workOut(inputs.airframe, inputs.flight)
            }.value
            // A number changed meanwhile: its own gains are on the way.
            guard !Task.isCancelled else { return }
            worked = Worked(inputs: inputs, outcome: outcome)
        }
    }

    // MARK: The airframe

    private var tabSection: some View {
        Section(header: Text("CFD: One Tab Moved"),
                footer: Text("All CFD runs at this one speed. Subtract the straight run from the side force. "
                             + "Distances are from the nose tip.")) {
            number("CFD Speed", "m/s", \.cfdSpeed)
            number("Tab Angle", "\u{00B0}", \.tabAngleDeg)
            number("Side Force", "N", \.tabForceN)
            number("Acts At", "mm", \.tabStationMm)
        }
    }

    private var tiltSection: some View {
        Section("CFD: Whole Rocket Tilted") {
            number("Tilt Angle", "\u{00B0}", \.tiltAngleDeg)
            number("Side Force", "N", \.tiltForceN)
            number("Acts At", "mm", \.tiltStationMm)
        }
    }

    private var shapeSection: some View {
        Section("Shape") {
            number("Body Diameter", "mm", \.bodyDiameterMm)
            number("Nose Cone Length", "mm", \.noseLengthMm)
        }
    }

    private var servoSection: some View {
        Section(header: Text("Servo"),
                footer: Text("Servo lag is measured on the bench, from command to movement, with the play of the "
                             + "linkage. Without the torque numbers Max Fin stays as it is.")) {
            number("Servo Lag", "ms", \.servoLagMs)
            number("Hinge Torque", "kg\u{00B7}cm", \.hingeTorqueKgcm)
            number("At Tab Angle", "\u{00B0}", \.hingeAngleDeg)
            number("Stall Torque", "kg\u{00B7}cm", \.servoStallKgcm)
        }
    }

    private func number(_ label: String, _ unit: String, _ field: WritableKeyPath<Airframe, Double>) -> some View {
        RecoveryNumberField(label: label, unit: unit, value: airframe[keyPath: field], min: 0, emptyIsZero: true) { v in
            update { $0[keyPath: field] = v }
        }
    }

    /// An airframe with nothing in it is none.
    private func update(_ change: (inout Airframe) -> Void) {
        store.updateRocket(rocketId) {
            var airframe = $0.airframe ?? Airframe()
            change(&airframe)
            $0.airframe = airframe == Airframe() ? nil : airframe
        }
    }

    // MARK: Its motors

    @ViewBuilder private var motorSections: some View {
        ForEach(Array(airframe.motors.enumerated()), id: \.element.id) { index, motor in
            motorSection(motor, called: AirframeGains.motorName("", number: index + 1))
        }
        Section(footer: Text("One set of gains is worked out for all of them. Inertia is about the balance point, "
                             + "end over end.")) {
            Button {
                update { $0.motors.append(Airframe.Motor()) }
            } label: {
                HStack { Image(systemName: "plus.circle.fill"); Text("Add Motor") }
            }
        }
    }

    /// `called`: what it goes by while it has no name.
    private func motorSection(_ motor: Airframe.Motor, called: String) -> some View {
        Section(motor.name.isEmpty ? called : motor.name) {
            MotorNameField(name: motor.name, prompt: called) { name in update(motor) { $0.name = name } }
            number("Mass at Launch", "g", \.massLaunchG, of: motor)
            number("Mass at Burnout", "g", \.massBurnoutG, of: motor)
            number("Balance at Launch", "mm", \.balanceLaunchMm, of: motor)
            number("Balance at Burnout", "mm", \.balanceBurnoutMm, of: motor)
            number("Inertia at Launch", "kg\u{00B7}m\u{00B2}", \.inertiaLaunch, of: motor)
            number("Inertia at Burnout", "kg\u{00B7}m\u{00B2}", \.inertiaBurnout, of: motor)
            number("Average Thrust", "N", \.thrustN, of: motor)
            number("Top Speed", "m/s", \.topSpeed, of: motor)
            Button("Remove Motor", role: .destructive) {
                update { $0.motors.removeAll { $0.id == motor.id } }
            }
        }
    }

    private func number(_ label: String, _ unit: String, _ field: WritableKeyPath<Airframe.Motor, Double>,
                        of motor: Airframe.Motor) -> some View {
        RecoveryNumberField(label: label, unit: unit, value: motor[keyPath: field], min: 0, emptyIsZero: true) { v in
            update(motor) { $0[keyPath: field] = v }
        }
    }

    /// By its id, not its place: a field of a motor that is removed while it is
    /// typed in saves as it goes, and must not reach the next one.
    private func update(_ motor: Airframe.Motor, _ change: (inout Airframe.Motor) -> Void) {
        update { airframe in
            guard let index = airframe.motors.firstIndex(where: { $0.id == motor.id }) else { return }
            change(&airframe.motors[index])
        }
    }

    // MARK: The gains

    private func gainsSection(_ settings: RocketProfile) -> some View {
        Section(header: Text("Steering Gains"),
                footer: Text("For the Station-Keep law. Each motor line is the worst over its speeds, with the tabs "
                             + "20 % weaker to 50 % stronger than entered. Reserve is how many times stronger still they "
                             + "could be before the rocket swings itself apart; 2 is the least that passes. A board gets "
                             + "the gains like any other setting.")) {
            switch worked?.outcome {
            case nil:
                ProgressView()
            case .problem(let why)?:
                Text(why.text).foregroundColor(.secondary)
            case .worked(let result)?:
                if result.ok {
                    gainRows(result)
                    motorLines(result)
                    if result.factor < 1 { Text(AirframeGains.Message.reduced.text).font(.caption).foregroundColor(.secondary) }
                    useRow(result, settings)
                } else {
                    Text(AirframeGains.Message.nonePass.text).foregroundColor(.red)
                    motorLines(result)
                }
            }
        }
    }

    @ViewBuilder private func gainRows(_ result: AirframeGains.Result) -> some View {
        gainRow("Accel\u{2192}Fin", result.gains.accelToFin.formatted())
        gainRow("Gain Falls Above", "\(result.gains.gainFallSpeed.formatted()) m/s")
        gainRow("Rate Damping", result.gains.rateDamp.formatted())
        gainRow("Boost Tilt Hold", result.gains.boostTilt.formatted())
        gainRow("Max Fin", result.maxFin.map { "\($0.formatted())\u{00B0}" } ?? "as it is")
    }

    private func gainRow(_ label: String, _ value: String) -> some View {
        SideBySide { Text(label) } trailing: { Text(value).foregroundColor(.secondary) }
            .accessibilityElement(children: .combine)
    }

    private func motorLines(_ result: AirframeGains.Result) -> some View {
        ForEach(Array(zip(result.motorLines, result.motors).enumerated()), id: \.offset) { _, motor in
            Text(motor.0).font(.caption).foregroundColor(motor.1.ok ? .secondary : .red)
        }
    }

    @ViewBuilder private func useRow(_ result: AirframeGains.Result, _ settings: RocketProfile) -> some View {
        if settings.holds(result) {
            Text("These are in the rocket's settings.").font(.caption).foregroundColor(.secondary)
        } else {
            // As an edit on the settings screen: the syncer sends it.
            Button("Use These Gains") { store.edit(rocketId) { $0.take(result) } }
                // While a changed number's are worked out, these are the old ones.
                .disabled(worked?.inputs != inputs)
        }
    }
}

/// A motor's name. Like the numbers, it keeps its own text while it has focus
/// and saves when focus leaves.
private struct MotorNameField: View {
    let name: String
    /// What the motor is called without one.
    let prompt: String
    let set: (String) -> Void

    @State private var text = ""
    /// What the field last showed of the saved name.
    @State private var shown = ""
    @FocusState private var focused: Bool

    var body: some View {
        HStack {
            Text("Name")
            Spacer()
            TextField("Name", text: $text, prompt: Text(prompt))
                .multilineTextAlignment(.trailing)
                .focused($focused)
        }
        .onAppear { show(name) }
        .onChange(of: name) { saved in
            if !focused { show(saved) }
        }
        .onChange(of: focused) { isFocused in
            if !isFocused { commit() }
        }
        .onDisappear { commit() }
    }

    private func show(_ saved: String) {
        shown = saved
        text = saved
    }

    private func commit() {
        guard text != shown else { return }
        let typed = text.trimmingCharacters(in: .whitespacesAndNewlines)
        show(typed)
        set(typed)
    }
}
