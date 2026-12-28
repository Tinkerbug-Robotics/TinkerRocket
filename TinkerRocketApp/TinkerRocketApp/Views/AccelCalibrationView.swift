//
//  AccelCalibrationView.swift
//  TinkerRocketApp
//
//  The low-g accelerometer's six-face calibration (#1629), opened from
//  Settings → General → Calibration. On a still pad the flight computer finds
//  level from gravity, and a small accelerometer offset looks just like a
//  small tilt; with GNSS correcting the attitude in flight, that false tilt
//  becomes a heading error in the boost. Turning each board axis straight up
//  and then straight down separates the two.
//
//  The flow is tools/accel_cal_six_face.py's, kept in AccelCalFlow: read the
//  stored offset (77), measure the faces in any order (78: a 3 s window each,
//  the face told from the reading), solve, save (76) and read it back (77).
//  The save goes out by itself after the sixth face; Save Again resends it.
//  This view sends what the flow asks for, arms its timeouts and hands it the
//  0xD1 frames. The offset is a board property that only this screen writes:
//  it is none of the rocket's settings and in no connect-time sync.
//
//  The same windows carry the high-g's reading (a flight and out computer
//  that send it): the screen fits it to the low-g (AccelSixFace.solveHighG),
//  shows its scale, offset, cross-axis, fit and its own gravity fit's
//  agreement, and saves it after the offset (80, read back with 77). The
//  pad calibration then keeps the alignment and re-measures only the
//  high-g's bias; the sensor cal the app has saved for this board gets the
//  new bias, so its connect-time push does not put the old one back.
//
//  While the board turns, a live line names the face it is on now (from
//  telemetry's lx/ly/lz turned back through the mounting, BLEDevice
//  .accelLiveFace), tints that row and names it on the Measure button. It is
//  only a hint: the measurement names its face from its own reading. Tapping
//  a row shows how to set the board on that face.
//
//  With a gnss-sdr-dev board on J1 the same faces calibrate its IMU too: the
//  board pairs each still second the flight computer sends it with its own
//  reading, which gives its mounting and its accelerometer's scale and
//  offset (BoardAlignFlow; its report comes behind 0xD2, command 83 drives
//  it). The first face starts the board afresh; each row says whether the
//  board holds that face; after the flight computer's save the board's
//  mounting is saved too, or the faces are asked for once more when the
//  flight computer's offset moved under the board's calibration.
//

import SwiftUI

struct AccelCalibrationView: View {
    @ObservedObject var device: BLEDevice
    @EnvironmentObject var store: RocketProfileStore

    @State private var flow = AccelCalFlow()
    /// The gnss-sdr-dev board's part, when the rocket has one.
    @State private var board = BoardAlignFlow()
    @State private var confirmBoardClear = false
    /// When the open face window's MEASURING frame came: drives the 3 s bar.
    @State private var windowOpenedAt: Date?
    @State private var confirmClear = false
    /// Asking before leaving with measurements not saved.
    @State private var confirmLeave = false
    @Environment(\.dismiss) private var dismiss

    private typealias Face = AccelSixFace.Face

    /// `initialFlow`: where the screen starts (a fresh flow; the tests' screen
    /// renders start from captured faces).
    init(device: BLEDevice, initialFlow: AccelCalFlow = AccelCalFlow()) {
        _device = ObservedObject(wrappedValue: device)
        _flow = State(initialValue: initialFlow)
    }

    private var status: AccelCalStatus? { device.accelCalStatus }

    /// Why the flight computer cannot be calibrated now, if it cannot. Like
    /// the pad calibration it needs the rocket itself, connected and powered;
    /// and its flight computer running and on the ground: it refuses these
    /// commands in flight, during a magnetometer calibration and after a
    /// flight (the post-flight lockout reads LANDED until it restarts), and
    /// measures no face during a sim.
    private var blockedReason: String? {
        if device.isBaseStation { return "Connect to the board itself to calibrate it." }
        guard device.isConnected, device.telemetry.pwr_pin_on else {
            return "Connect to the board and power it on to calibrate it."
        }
        if device.telemetry.state == "INITIALIZATION" || device.telemetry.fc_boot_step != nil {
            return "Wait for the flight computer to finish starting."
        }
        switch device.telemetry.state {
        case "INFLIGHT":
            return "Not while the rocket is flying."
        case "LANDED":
            return "Locked after a flight. Power the rocket off and on to calibrate."
        case "MAG_CAL":
            return "Not while a magnetometer calibration is running."
        default:
            break
        }
        if device.simLaunched { return "Not while a simulation is running." }
        return nil
    }

    private var canRun: Bool { blockedReason == nil }

    /// A high-g alignment is stored on the board.
    private var highGStored: Bool { status?.highG?.isStored == true }

    /// The gnss-sdr-dev board's report, when the rocket has the board and
    /// this build shows it (AppFeatures.gnssBoard).
    private var boardStatus: SdrAlignStatus? {
        guard device.features.gnssBoard, let s = board.status, s.boardPresent else { return nil }
        return s
    }

    /// The flight computer's offset in use now: what the rests it sends the
    /// board are corrected by.
    private var offsetInUse: [Float] {
        guard let s = status, s.isApplied else { return [0, 0, 0] }
        return s.offset
    }

    var body: some View {
        ScrollViewReader { page in
            Form {
                whySection
                storedSection
                facesSection
                if flow.posesOpen { posesSection }
                if let solution = flow.captures.solution { resultSection(solution) }
                if let highG = flow.captures.highG { highGSection(highG) }
                if let b = boardStatus { boardSection(b) }
                clearSection
            }
            // The poses open under the faces, and take the Measure button with
            // them: bring them on screen, once the form has their rows.
            .onChange(of: flow.posesOpen) { open in
                guard open else { return }
                Task {
                    try? await Task.sleep(for: .milliseconds(200))
                    withAnimation { page.scrollTo(Self.overPoses, anchor: .top) }
                }
            }
        }
        .navigationTitle("Accelerometer Calibration")
        .navigationBarTitleDisplayMode(.inline)
        // With faces or poses measured and not yet saved, or one being
        // measured, a swipe must not close the screen and drop them: the
        // sheet's swipe-down is off, and the back button (hiding it turns
        // the edge swipe off too) gives way to one that asks first.
        .interactiveDismissDisabled(flow.leaveLoses)
        .navigationBarBackButtonHidden(flow.leaveLoses)
        .toolbar {
            ToolbarItem(placement: .topBarLeading) {
                if flow.leaveLoses {
                    Button(action: { confirmLeave = true }) {
                        HStack(spacing: 4) {
                            Image(systemName: "chevron.backward").fontWeight(.semibold)
                            Text("Back")
                        }
                    }
                    .accessibilityLabel("Back")
                }
            }
        }
        .confirmationDialog(AccelSixFace.LeaveGuard.title, isPresented: $confirmLeave,
                            titleVisibility: .visible) {
            Button(AccelSixFace.LeaveGuard.leave, role: .destructive) { dismiss() }
            Button(AccelSixFace.LeaveGuard.stay, role: .cancel) { }
        } message: {
            Text(flow.leaveText)
        }
        .onAppear {
            // The faces take a minute or two of handling the rocket: keep the
            // screen awake, as the pad calibration does. Connecting already
            // did and the last disconnect re-arms auto-lock.
            if device.isConnected { UIApplication.shared.isIdleTimerDisabled = true }
            if canRun { run(flow.read()) }
            if let s = device.sdrAlignStatus { runBoard(board.take(s)) }
        }
        // The rocket came up with the screen open: read what it has stored.
        .onChange(of: canRun) { ok in
            if ok, status == nil { run(flow.read()) }
        }
        .onReceive(device.accelCalFrames) { frame in
            let wasOpen = flow.windowOpen
            let next = flow.take(frame)
            if flow.windowOpen, !wasOpen { windowOpenedAt = Date() }
            run(next)
        }
        // A high-g save's report, whether its read-back came or timed out.
        .onChange(of: flow.lastHighGWrite) { w in
            if let w { highGWritten(w) }
        }
        // The board's reports; its save once the flight computer's offset is
        // saved and read back.
        .onReceive(device.sdrAlignFrames) { s in runBoard(board.take(s)) }
        .onChange(of: flow.lastWrite) { w in
            if let w, w.confirmed, case .save(let o) = w.write {
                runBoard(board.flightComputerSaved(offset: o))
            }
        }
        .confirmationDialog("Clear the GNSS board's mounting?", isPresented: $confirmBoardClear,
                            titleVisibility: .visible) {
            Button("Clear Mounting", role: .destructive) { runBoard(board.request(SdrAlignCommand.opClear)) }
            Button("Cancel", role: .cancel) { }
        } message: {
            Text("Erases the GNSS board's saved mounting and accelerometer calibration. Until you measure the faces again, it finds only its tilt on the pad.")
        }
        .confirmationDialog(highGStored ? "Clear the stored calibration?" : "Clear the stored offset?",
                            isPresented: $confirmClear, titleVisibility: .visible) {
            Button(highGStored ? "Clear Calibration" : "Clear Offset", role: .destructive) {
                run(flow.clear(highG: highGStored))
            }
            Button("Cancel", role: .cancel) { }
        } message: {
            Text(highGStored
                 ? "The flight computer goes back to the raw low-g reading and drops the high-g alignment. The high-g bias stays until the next gyro calibration."
                 : "The flight computer goes back to the raw accelerometer reading.")
        }
    }

    // MARK: - Sections

    private var whySection: some View {
        Section {
            VStack(alignment: .leading, spacing: 8) {
                Text("Six-Face Accelerometer Calibration and High/Low-G Alignment")
                    .font(.headline)
                Text("Removes accelerometer bias, which reduces bias and heading error. Calibrate once per flight computer. Repeat if dropped or after several weeks.")
                    .font(.subheadline).foregroundColor(.secondary)
            }
            .padding(.vertical, 4)
        }
    }

    private var storedSection: some View {
        Section("Stored Offset") {
            if let s = status {
                if s.isStored {
                    ForEach(0..<3, id: \.self) { i in
                        LabeledContent(AccelSixFace.axisNames[i],
                                       value: AccelCalStatus.mg(Double(s.offset[i])))
                            .monospacedDigit()
                    }
                }
                Label(s.useText, systemImage: s.isStored ? "checkmark.seal.fill" : "circle.dashed")
                    .foregroundColor(.secondary)
                if let h = s.highG {
                    Label(h.alignmentText, systemImage: h.isStored ? "checkmark.seal.fill" : "circle.dashed")
                        .foregroundColor(.secondary)
                    if h.hasBias {
                        VStack(alignment: .leading, spacing: 2) {
                            Text("High-g bias: \(h.biasText)").monospacedDigit()
                            Text(h.sourceText.prefix(1).uppercased() + h.sourceText.dropFirst())
                        }
                        .font(.caption).foregroundColor(.secondary)
                    }
                } else {
                    Label("Update the flight computer and out computer firmware to calibrate the high-g.",
                          systemImage: "info.circle")
                        .font(.caption).foregroundColor(.secondary)
                }
            } else if flow.isReading {
                HStack(spacing: 10) {
                    ProgressView()
                    Text("Reading the flight computer…")
                }
            } else if flow.readAnswered == false {
                Label("No answer. The firmware may be too old for this calibration: update it, or read again.",
                      systemImage: "exclamationmark.triangle.fill")
                    .foregroundColor(.orange)
                Button("Read Again") { run(flow.read()) }
                    .disabled(!canRun || flow.isBusy)
            } else {
                Text("Not read yet").foregroundColor(.secondary)
            }
            if let reason = blockedReason {
                Label(reason, systemImage: "bolt.slash")
                    .font(.caption).foregroundColor(.orange)
            }
        }
    }

    /// The live face as this stage of the screen reads it: before the six
    /// faces are saved no reading is a pose, so a board tipped between two
    /// faces reads as a face askew, as its measurement would.
    private var live: AccelSixFace.LiveFace {
        let raw = device.accelLiveFace
        return flow.posesOpen ? raw : raw.facesOnly
    }

    private var facesSection: some View {
        // From the newest telemetry frame: a hint that follows the board as it
        // turns. The measurement still names its face from its own reading.
        let live = self.live
        return Section("Six Faces") {
            BoardAxesView(features: device.features)
            Text("Set the board on each face in any order. The board must be still for 3 seconds while it measures each face.")
                .font(.caption).foregroundColor(.secondary)
            ForEach(Face.allCases) { face in faceRow(face, isLive: live.face == face) }
            // The live line under the last face row, just above the Measure
            // button it leads to.
            liveRow(live)
            if let face = flow.placementFace {
                Label(face.placementText, systemImage: "info.circle")
                    .font(.callout).foregroundColor(.secondary)
            }
            // Once the poses are open the button and its report move under
            // them, the step the screen is on.
            if !flow.posesOpen { measureBlock(live) }
            if let again = board.again, boardStatus != nil {
                Label(again.text, systemImage: "arrow.triangle.2.circlepath")
                    .font(.callout).foregroundColor(.orange)
            }
            if !flow.captures.faces.isEmpty || !flow.captures.poses.isEmpty {
                Button("Start Over") { flow.startOver() }
                    .font(.callout)
                    .disabled(flow.isBusy)
                    .id(Self.overPoses)
            }
        }
    }

    /// The row over the poses, where the page goes when they open: with their
    /// own first row at the top, the section's title is behind the bar.
    private static let overPoses = "over the poses"

    /// The pose the board is on its target for, if any.
    private func livePose(_ live: AccelSixFace.LiveFace) -> AccelSixFace.Pose? {
        if case .onPose(let r) = live { return r.pose }
        return nil
    }

    /// The three optional 45° poses, once the six faces are saved: a picture
    /// of each (of a Beetle, as the axes picture over the faces is), the live
    /// gauge (each named axis's angle up against the 25° floor, the third
    /// against 10° of level, all green exactly when the measurement would
    /// keep it), a row per pose, and the Measure button.
    private var posesSection: some View {
        let live = self.live
        return Section(AccelSixFace.Pose.sectionTitle) {
            if device.features.beetleAxesDiagram {
                PosePictures(captured: Set(flow.captures.poses.keys), live: livePose(live)) { flow.showPlacement($0) }
                // Under the picture that was tapped; the rows may end off screen.
                placementRow
            }
            Text(AccelSixFace.Pose.howText).font(.caption).foregroundColor(.secondary)
            if live.isExact {
                Label(AccelSixFace.Pose.autoText, systemImage: "info.circle")
                    .font(.caption).foregroundColor(.secondary)
            } else {
                PoseGauge(live: live, reading: device.accelLivePose)
            }
            ForEach(AccelSixFace.Pose.allCases) { pose in poseRow(pose, live: live) }
            if let redo = flow.captures.solution?.redoPoseText {
                Label(redo, systemImage: "info.circle").font(.caption).foregroundColor(.secondary)
            }
            if !device.features.beetleAxesDiagram { placementRow }
            measureBlock(live)
        }
    }

    /// How to place the board for the pose that was tapped.
    @ViewBuilder private var placementRow: some View {
        if let pose = flow.placementPose {
            Label(pose.placementText, systemImage: "info.circle")
                .font(.callout).foregroundColor(.secondary)
        }
    }

    /// The Measure button, and what the last window came to.
    @ViewBuilder private func measureBlock(_ live: AccelSixFace.LiveFace) -> some View {
        measureRow(live)
        if let report = flow.lastFace, !flow.isMeasuring { faceReportRow(report) }
    }

    /// The live line under the six face rows.
    private func liveRow(_ live: AccelSixFace.LiveFace) -> some View {
        let icon: String
        let color: Color
        switch live {
        case .on, .onPose: icon = "cube.fill"; color = .accentColor
        case .askew, .nearPose: icon = "exclamationmark.triangle.fill"; color = .orange
        case .moving:  icon = "hand.raised.fill"; color = .orange
        case .waiting: icon = "hourglass"; color = .secondary
        }
        return Label(live.text, systemImage: icon).foregroundColor(color)
    }

    /// A checklist row. Tapping it shows how to set the board on that face;
    /// the live face's row is tinted and tagged "Now".
    private func faceRow(_ face: Face, isLive: Bool) -> some View {
        let capture = flow.captures.faces[face]
        return Button(action: { flow.showPlacement(face) }) {
            HStack(spacing: 12) {
                Image(systemName: capture == nil ? "circle" : "checkmark.circle.fill")
                    .foregroundColor(capture == nil ? .secondary : .green)
                VStack(alignment: .leading, spacing: 2) {
                    Text(face.name).foregroundColor(.primary)
                    Text(face.howTo).font(.caption).foregroundColor(.secondary)
                }
                Spacer()
                if let c = capture {
                    Text(String(format: "%.1f° off", c.tiltDeg))
                        .font(.caption).monospacedDigit().foregroundColor(.secondary)
                }
                if boardStatus != nil { boardMark(face) }
                if isLive { nowTag }
            }
            .contentShape(Rectangle())
        }
        .listRowBackground(isLive ? Color.accentColor.opacity(0.12) : nil)
        .accessibilityHint("Shows how to place the board for this face")
    }

    /// A pose row: the pose, how to hold it, its two angles once captured,
    /// and the tint and "Now" tag while the board is on its target (the
    /// gauge above shows the live angles). Tapping it shows how to set the
    /// board.
    private func poseRow(_ pose: AccelSixFace.Pose, live: AccelSixFace.LiveFace) -> some View {
        let capture = flow.captures.poses[pose]
        let isOn = livePose(live) == pose
        return Button(action: { flow.showPlacement(pose) }) {
            HStack(spacing: 12) {
                Image(systemName: capture == nil ? "circle" : "checkmark.circle.fill")
                    .foregroundColor(capture == nil ? .secondary : .green)
                VStack(alignment: .leading, spacing: 2) {
                    Text(pose.name).foregroundColor(.primary)
                    Text(pose.howTo).font(.caption).foregroundColor(.secondary)
                }
                Spacer()
                if let c = capture {
                    Text(AccelSixFace.readPose(c.mean).capturedText)
                        .font(.caption).monospacedDigit().foregroundColor(.secondary)
                }
                if isOn { nowTag }
            }
            .contentShape(Rectangle())
        }
        .listRowBackground(isOn ? Color.accentColor.opacity(0.12) : nil)
        .accessibilityHint("Shows how to place the board for this pose")
    }

    /// Whether the GNSS board holds this face, and its pairs.
    private func boardMark(_ face: Face) -> some View {
        let pairs = board.started ? (boardStatus?.pairsByFace[face] ?? 0) : 0
        return Label(pairs > 0 ? "\(pairs)" : "–",
                     systemImage: pairs > 0 ? "antenna.radiowaves.left.and.right.circle.fill"
                                            : "antenna.radiowaves.left.and.right.circle")
            .font(.caption).monospacedDigit()
            .foregroundColor(pairs > 0 ? .green : .secondary)
            .accessibilityLabel(pairs > 0 ? "GNSS board: \(pairs) readings" : "GNSS board: not yet")
    }

    private var nowTag: some View {
        Text("Now")
            .font(.caption.weight(.semibold))
            .foregroundColor(.white)
            .padding(.horizontal, 8)
            .padding(.vertical, 2)
            .background(Capsule().fill(Color.accentColor))
    }

    @ViewBuilder private func measureRow(_ live: AccelSixFace.LiveFace) -> some View {
        if flow.isMeasuring {
            if flow.windowOpen, let start = windowOpenedAt {
                TimelineView(.periodic(from: start, by: 0.1)) { context in
                    let elapsed = min(max(context.date.timeIntervalSince(start), 0), 3)
                    ProgressView(value: elapsed, total: 3) {
                        Text(elapsed < 3 ? "Hold still…" : "Finishing…")
                    }
                }
            } else {
                HStack(spacing: 10) {
                    ProgressView()
                    Text("Starting…")
                }
            }
        } else {
            // Named for the live face as a hint; enabled whatever the hint
            // says, since the measurement judges the face itself.
            // Dark blue and filled: the button to press at each face.
            Button(action: measure) {
                Label(AccelSixFace.measureLabel(live: live, allCaptured: flow.captures.isComplete,
                                               posesOpen: flow.posesOpen,
                                               posesComplete: flow.captures.posesComplete),
                      systemImage: "scope")
                    .frame(maxWidth: .infinity)
            }
            .buttonStyle(.borderedProminent)
            .tint(TRColor.nextStep)
            .controlSize(.large)
            .disabled(!canRun || flow.isBusy)
        }
    }

    private func faceReportRow(_ report: AccelCalFlow.FaceReport) -> some View {
        VStack(alignment: .leading, spacing: 4) {
            Label(report.text, systemImage: report.isAccepted
                      ? "checkmark.circle.fill" : "exclamationmark.triangle.fill")
                .foregroundColor(report.isAccepted ? .green : .orange)
            if let detail = report.detail {
                Text(detail).font(.caption).monospacedDigit().foregroundColor(.secondary)
            }
        }
    }

    private func resultSection(_ s: AccelSixFace.Solution) -> some View {
        Section {
            ForEach(0..<3, id: \.self) { i in
                HStack {
                    Text(AccelSixFace.axisNames[i])
                    Spacer()
                    VStack(alignment: .trailing, spacing: 2) {
                        Text(AccelCalStatus.mg(s.offset[i])).monospacedDigit()
                        Text("scale \(s.scaleText(i))")
                            .font(.caption).monospacedDigit().foregroundColor(.secondary)
                    }
                }
            }
            Text(s.solvedText)
                .font(.caption).foregroundColor(.secondary)
            if let moved = s.posesMovedText {
                Text(moved).font(.caption).monospacedDigit().foregroundColor(.secondary)
            }
            if let text = s.cannotSaveText {
                Label(text, systemImage: "xmark.octagon.fill").foregroundColor(.red)
            }
            if case .save(_)? = flow.writing {
                HStack(spacing: 10) {
                    ProgressView()
                    Text("Saving…")
                }
            } else {
                // The sixth face sends the save by itself; this sends it again.
                Button(action: { run(flow.save()) }) {
                    Label(flow.saveLabel, systemImage: "square.and.arrow.down")
                }
                .disabled(!canRun || flow.isBusy || !s.canSave)
            }
            if let w = flow.lastWrite, w.write != .clear { writeReportRows(w) }
        } header: {
            Text("Offset")
        } footer: {
            Text("Only the offset is saved; the scale is for reference.")
        }
    }

    private var clearSection: some View {
        Section {
            if flow.writing == .clear || flow.writingHighG == .clear {
                HStack(spacing: 10) {
                    ProgressView()
                    Text("Clearing…")
                }
            } else {
                Button(highGStored ? "Clear the Stored Calibration…" : "Clear the Stored Offset…",
                       role: .destructive) { confirmClear = true }
                    .disabled(!canRun || flow.isBusy || (status?.isStored != true && !highGStored))
            }
            if let w = flow.lastWrite, w.write == .clear { writeReportRows(w) }
            if let w = flow.lastHighGWrite, w.write == .clear { highGWriteReportRows(w) }
        } footer: {
            Text(highGStored
                 ? "Removes the offset and high-g alignment from the flight computer."
                 : "Removes the offset from the flight computer.")
        }
    }

    // MARK: - The high-g

    private func highGSection(_ result: AccelSixFace.HighGResult) -> some View {
        Section {
            switch result {
            case .solved(let h):
                ForEach(0..<3, id: \.self) { i in
                    HStack {
                        Text(AccelSixFace.axisNames[i])
                        Spacer()
                        VStack(alignment: .trailing, spacing: 2) {
                            Text("scale \(h.scaleText(i))").monospacedDigit()
                            Text("offset \(h.offsetText(i))")
                                .font(.caption).monospacedDigit().foregroundColor(.secondary)
                        }
                    }
                }
                VStack(alignment: .leading, spacing: 4) {
                    Text(h.crossText)
                    Text(h.residualText)
                }
                .font(.caption).monospacedDigit().foregroundColor(.secondary)
                // The two fits' cross-check, said quietly either way: what is
                // saved is the alignment to the low-g, so a difference here
                // changes nothing and does not earn the warn colour.
                Label(h.agreementText, systemImage: h.disagreeAxes.isEmpty ? "checkmark.circle" : "info.circle")
                    .font(.caption).monospacedDigit()
                    .foregroundColor(.secondary)
                if let problem = h.problemText {
                    Label("Not saved: \(problem)", systemImage: "xmark.octagon.fill").foregroundColor(.red)
                } else {
                    Label("Passed: saved with the offset", systemImage: "checkmark.seal.fill")
                        .foregroundColor(.green)
                }
            case .noReading, .singular:
                Label(result.unavailableText ?? "", systemImage: "exclamationmark.triangle.fill")
                    .foregroundColor(.orange)
            }
            if case .save? = flow.writingHighG {
                HStack(spacing: 10) {
                    ProgressView()
                    Text("Saving the high-g…")
                }
            }
            if let w = flow.lastHighGWrite, w.write != .clear { highGWriteReportRows(w) }
        } header: {
            Text("High-g Accelerometer")
        } footer: {
            Text("Aligns the high-g to the low-g so readings match at the switch to high-g near 16 g; ± is one standard deviation. Gyro calibration keeps the alignment and re-measures the high-g offset.")
        }
    }

    @ViewBuilder private func highGWriteReportRows(_ w: AccelCalFlow.HighGWriteReport) -> some View {
        Label(w.text, systemImage: w.confirmed ? "checkmark.circle.fill" : "exclamationmark.triangle.fill")
            .foregroundColor(w.confirmed ? .green : .orange)
        if w.readBack == nil {
            Button("Read It Back") { run(flow.readBackAgain()) }
                .disabled(!canRun || flow.isBusy)
        }
    }

    /// A confirmed high-g save: the board's saved sensor cal takes the new
    /// bias, so the connect-time push keeps it.
    private func highGWritten(_ w: AccelCalFlow.HighGWriteReport) {
        guard w.confirmed, case .save(_, let bias) = w.write,
              let updated = ActiveRocketSyncer.sensorCalAfterHighGSave(
                saved: store.calibrations(of: device.unitID).sensor, bias: bias)
        else { return }
        store.saveSensorCal(updated, for: device.unitID)
    }

    /// A save's or a clear's outcome; with no answer, a way to read it back.
    @ViewBuilder private func writeReportRows(_ w: AccelCalFlow.WriteReport) -> some View {
        Label(w.text, systemImage: w.confirmed ? "checkmark.circle.fill" : "exclamationmark.triangle.fill")
            .foregroundColor(w.confirmed ? .green : .orange)
        if let back = w.readBack, !w.confirmed {
            Text("Read back: \(back.offsetsText)")
                .font(.caption).monospacedDigit().foregroundColor(.secondary)
        }
        if w.readBack == nil {
            Button("Read It Back") { run(flow.readBackAgain()) }
                .disabled(!canRun || flow.isBusy)
        }
    }

    // MARK: - The GNSS board

    private func boardSection(_ b: SdrAlignStatus) -> some View {
        Section {
            Label(b.mountingText, systemImage: b.have == .whole ? "checkmark.circle.fill" : "circle.dashed")
                .foregroundColor(b.have == .whole ? .green : .primary)
            if b.have != .none {
                Text(b.rotationText).font(.caption).monospacedDigit().foregroundColor(.secondary)
            }
            ForEach(0..<3, id: \.self) { j in
                LabeledContent("Board \(AccelSixFace.axisNames[j])", value: b.axisText(j))
                    .monospacedDigit()
            }
            Label(b.savedText, systemImage: b.saved == .same ? "checkmark.seal.fill" : "circle.dashed")
                .foregroundColor(.secondary)
            if let moved = b.movedText {
                let warn = b.movedDeg > SdrAlignStatus.movedWarnDeg
                Label(moved, systemImage: warn ? "exclamationmark.triangle.fill" : "scope")
                    .font(.callout).foregroundColor(warn ? .orange : .secondary)
            }
            if let poor = b.poorFitText {
                Label(poor, systemImage: "exclamationmark.triangle.fill").font(.callout).foregroundColor(.orange)
            }
            if let why = b.blockedText {
                Label(why, systemImage: "exclamationmark.triangle.fill").font(.callout).foregroundColor(.orange)
            } else if let rest = b.lastRestText {
                Label(rest, systemImage: "hand.raised.fill").font(.callout).foregroundColor(.orange)
            }
            if board.isBusy {
                HStack(spacing: 10) {
                    ProgressView()
                    Text("Talking to the GNSS board…")
                }
            } else {
                Button(action: { runBoard(board.request(SdrAlignCommand.opSave)) }) {
                    Label("Save to the GNSS Board", systemImage: "square.and.arrow.down")
                }
                .disabled(!canRun || b.have != .whole)
                Button("Clear the Board's Mounting…", role: .destructive) { confirmBoardClear = true }
                    .disabled(!canRun)
            }
            if let o = board.lastOutcome {
                Label(o.text, systemImage: o.isGood ? "checkmark.circle.fill" : "exclamationmark.triangle.fill")
                    .foregroundColor(o.isGood ? .green : .orange)
            }
        } header: {
            Text("GNSS Board IMU")
        } footer: {
            Text("The same six faces find the GNSS board IMU's mounting and calibrate its accelerometer. Its saved mounting stays until the new one is saved.")
        }
    }

    // MARK: - Commands

    /// Measure a face; the first of a set starts the GNSS board afresh.
    private func measure() {
        let fresh = flow.captures.faces.isEmpty
        guard let command = flow.measure() else { return }
        runBoard(board.faceStarting(fresh: fresh, offsetInUse: offsetInUse))
        run(command)
    }

    /// Send the board's command and arm its timeout.
    private func runBoard(_ command: BoardAlignFlow.Command?) {
        // Never a word to a GNSS board this build does not show (AppFeatures.gnssBoard).
        guard let command, device.features.gnssBoard else { return }
        let gen = board.generation
        device.sendSdrAlignCommand(op: command.op, id: command.id)
        DispatchQueue.main.asyncAfter(deadline: .now() + BoardAlignFlow.timeout) {
            board.timedOut(gen)
        }
    }

    /// Send what the flow asked for and arm its timeout.
    private func run(_ command: AccelCalFlow.Command?) {
        guard let command else { return }
        // Taken before the send: an answer delivered during it moves the flow on.
        let gen = flow.generation
        let timeout = flow.timeout
        switch command {
        case .read:
            device.sendAccelCalRead()
        case .measureFace:
            windowOpenedAt = nil
            device.sendAccelFaceMeasure()
        case .apply(let o):
            device.sendAccelCalApply(x: o[0], y: o[1], z: o[2])
        case .applyHighG(let w):
            device.sendHighGCalApply(op: w.op, matrix: w.matrix, bias: w.bias)
        }
        DispatchQueue.main.asyncAfter(deadline: .now() + timeout) {
            run(flow.timedOut(gen))
        }
    }
}

/// The live pose gauge, under the poses once the six faces are saved: a line
/// naming the nearest pose and what to change, then a bar per axis -- each of
/// the pose's two axes against the 25° floor (0-90° up; the tick at 45°), the
/// third against 10° of level (±45°). A bar is green on its own limit, orange
/// off it; all three green is exactly the live line on the pose's target, the
/// measurement's own test (`PoseReading.isOnTarget`) with a degree to spare.
private struct PoseGauge: View {
    let live: AccelSixFace.LiveFace
    /// nil while the board moves or the reading waits.
    let reading: AccelSixFace.PoseReading?

    private var onTarget: Bool {
        if case .onPose = live { return true }
        return false
    }

    var body: some View {
        VStack(alignment: .leading, spacing: 10) {
            Label(live.gaugeText, systemImage: onTarget ? "checkmark.circle.fill" : "scope")
                .font(.callout.weight(.semibold))
                .foregroundColor(onTarget ? .green : reading == nil ? .secondary : .orange)
            if let r = reading {
                ForEach(Array(r.gaugeRows().enumerated()), id: \.offset) { _, row in bar(row) }
            }
        }
        .padding(.vertical, 4)
        .accessibilityElement(children: .combine)
    }

    private func bar(_ row: AccelSixFace.PoseGaugeRow) -> some View {
        let range: ClosedRange<Double> = row.isLevel ? -45...45 : 0...90
        let band: ClosedRange<Double> = row.isLevel
            ? -AccelSixFace.poseLevelMaxDeg...AccelSixFace.poseLevelMaxDeg
            : AccelSixFace.poseMinUpDeg...90
        let tint: Color = row.ok ? .green : .orange
        return HStack(spacing: 8) {
            Text(row.axis)
                .font(.caption.monospaced().weight(.semibold))
                .frame(width: 26, alignment: .leading)
            GeometryReader { geo in
                let w = geo.size.width
                let span = range.upperBound - range.lowerBound
                let x = { (d: Double) -> CGFloat in
                    CGFloat((min(max(d, range.lowerBound), range.upperBound) - range.lowerBound) / span) * w
                }
                ZStack(alignment: .leading) {
                    Capsule().fill(Color.secondary.opacity(0.18)).frame(height: 8)
                    Capsule().fill(Color.green.opacity(0.35))
                        .frame(width: x(band.upperBound) - x(band.lowerBound), height: 8)
                        .offset(x: x(band.lowerBound))
                    Rectangle().fill(Color.secondary.opacity(0.6))
                        .frame(width: 1.5, height: 12)
                        .offset(x: x(row.isLevel ? 0 : 45) - 0.75)
                    Circle().fill(tint)
                        .overlay(Circle().stroke(Color(.systemBackground), lineWidth: 2))
                        .frame(width: 16, height: 16)
                        .offset(x: x(row.deg) - 8)
                }
                .frame(height: 16)
            }
            .frame(height: 16)
            Text(row.text)
                .font(.caption).monospacedDigit()
                .foregroundColor(tint)
                .frame(width: 86, alignment: .trailing)
        }
        .accessibilityElement(children: .ignore)
        .accessibilityLabel("\(row.axis) \(row.text)\(row.ok ? "" : ", not yet")")
    }
}

/// The three 45° poses side by side, each drawn on the table with its two axes
/// at 45° (rendered from the Beetle V3's board file, in the colours of the axes
/// picture). A measured one is ticked, and the one the board is on now is
/// outlined. A tap shows how to set the board, as on the pose's row. The names
/// are text, so they grow with the phone's text size.
struct PosePictures: View {
    let captured: Set<AccelSixFace.Pose>
    let live: AccelSixFace.Pose?
    let onTap: (AccelSixFace.Pose) -> Void

    var body: some View {
        HStack(alignment: .top, spacing: 8) {
            ForEach(AccelSixFace.Pose.allCases) { pose in
                Button(action: { onTap(pose) }) { tile(pose) }
                    .buttonStyle(.plain)
                    .accessibilityLabel("\(pose.name). \(pose.pictureText)")
                    .accessibilityValue(captured.contains(pose) ? "Measured" : live == pose ? "Now" : "")
                    .accessibilityHint("Shows how to place the board for this pose")
            }
        }
        .padding(.vertical, 4)
    }

    private func tile(_ pose: AccelSixFace.Pose) -> some View {
        let shape = RoundedRectangle(cornerRadius: 8)
        return VStack(spacing: 4) {
            Image(pose.picture)
                .resizable().scaledToFit()
                .clipShape(shape)
                .overlay(shape.stroke(live == pose ? Color.accentColor : Color(.separator),
                                      lineWidth: live == pose ? 3 : 0.5))
                // The corner no axis letter is in.
                .overlay(alignment: .bottomLeading) {
                    if captured.contains(pose) {
                        Image(systemName: "checkmark.circle.fill")
                            .foregroundStyle(.white, .green)
                            .padding(4)
                    }
                }
            Text(pose.name)
                .font(.caption.weight(.semibold))
                .multilineTextAlignment(.center)
        }
        .frame(maxWidth: .infinity)
        .contentShape(Rectangle())
    }
}

private extension AccelSixFace.Pose {
    /// Its picture in the asset catalog.
    var picture: String {
        switch self {
        case .xy: return "BeetlePoseXY"
        case .xz: return "BeetlePoseXZ"
        case .yz: return "BeetlePoseYZ"
        }
    }
}

/// The board's axes: the Beetle's, drawn; any other board's, in a line
/// (AppFeatures.beetleAxesDiagram). On the six-face screen, and in a board's
/// settings beside IMU Mounting's nose axis.
struct BoardAxesView: View {
    let features: AppFeatures

    var body: some View {
        if features.beetleAxesDiagram {
            Image("BeetleBoardAxes")
                .resizable().scaledToFit()
                .clipShape(RoundedRectangle(cornerRadius: 8))
                .accessibilityLabel(AccelSixFace.beetleAxesDescription)
        } else {
            Text(AccelSixFace.boardAxesText)
                .font(.caption).foregroundColor(.secondary)
        }
    }
}
