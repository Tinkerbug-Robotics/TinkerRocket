//
//  AccelSixFace.swift
//  TinkerRocketApp
//
//  The low-g accelerometer's six-face hand calibration (#1629), without the
//  BLE and the timers: which face a reading is, the solve, the limits, the
//  rule that picks a face window's result out of the 0xD1 frames, and the
//  six-face screen's request/answer flow. AccelCalibrationView sends what
//  AccelCalFlow asks for and feeds it the frames and the timeouts. Also the
//  screen's live hint: which face the board is on now, from telemetry.
//
//  The reference for the flow is tools/accel_cal_six_face.py. On a still pad
//  the navigation filter levels on gravity, and an accelerometer offset there
//  looks exactly like a tilt. Turn each board axis straight up and then
//  straight down: gravity flips sign on that axis and the offset does not.
//  The per-axis average
//
//      offset_i = (mean with axis i up + mean with axis i down) / 2
//
//  cancels a face's tilt only when both faces of the axis are tilted alike,
//  so it only seeds the solve: one sphere fit, |k * (mean - offset)| = g for
//  all six faces at once with a scale per axis, which no tilt biases.
//  The board frame is +X forward, +Y left, +Z up out of the component side,
//  whatever the board's mounting in the rocket.
//
//  The same windows average the high-g accelerometer (a flight and out
//  computer that send it). Its correction is fitted to the low-g, the
//  accurate channel on the bench: the matrix M (scale and cross-axis) and
//  the offset b with
//
//      l = M * h - b   on every face (least squares)
//
//  l the raw low-g, h the raw high-g, so the high-g reads as the calibrated
//  low-g and takes over at the low-g's rail with no step (RocketComputerTypes.h,
//  HG_CAL_*). The high-g's own sphere fit is shown beside it as a check; when
//  the two disagree beyond their noise, the alignment to the low-g is what is
//  saved. The check runs the same sphere fit on the high-g the alignment
//  predicts from the low-g, so the two fits see the same faces through the
//  same model.
//

import Foundation

nonisolated enum AccelSixFace {

    /// Standard gravity, m/s²: the solve's g and the mg unit.
    static let g0 = 9.80665
    /// m/s²: the flight computer refuses a larger component
    /// (ACC_CAL_OFFSET_MAX_MPS2), so the screen will not save one.
    static let offsetMax = 1.0
    /// A face whose axis is further off vertical is measured again.
    static let tiltMaxDeg = 10.0
    /// m/s²: how close a read-back must be to what was sent.
    static let readBackTolerance = 1e-5

    static let axisNames = ["X", "Y", "Z"]
    /// What the Beetle's axes picture shows, for VoiceOver.
    static let beetleAxesDescription = "The Beetle's board axes, seen from the front and from the side. +X points toward the SMA end, +Y points left when you look at the front, and +Z points out of the front, the side with the square GNSS antenna."
    /// The axes of a board the picture is not of.
    static let boardAxesText = "Board axes: +X forward, +Y left, +Z out of the component side."

    // MARK: - Faces

    /// One of the six faces: a board axis pointing straight up or straight down.
    nonisolated struct Face: Hashable, Identifiable, CaseIterable, CustomStringConvertible {
        /// 0 = X, 1 = Y, 2 = Z.
        let axis: Int
        /// The axis points up: a still accelerometer reads +g along it.
        let up: Bool

        static let allCases: [Face] = (0..<3).flatMap { [Face(axis: $0, up: true), Face(axis: $0, up: false)] }

        /// "+X UP", as the reference script names it.
        var name: String { "+\(AccelSixFace.axisNames[axis]) \(up ? "UP" : "DOWN")" }
        var id: String { name }
        var description: String { name }

        /// The face in plain words.
        var howTo: String {
            let part = ["Forward end", "Left side", "Component side"][axis]
            return "\(part) \(up ? "up" : "down")"
        }

        /// `howTo` in lower case, inside a sentence: "left side up".
        var hint: String { howTo.lowercased() }

        /// How to set the board down on this face.
        var placement: String {
            switch (axis, up) {
            case (0, true):  return "stand it on its back end, forward end up."
            case (0, false): return "stand it on its forward end, forward end down."
            case (1, true):  return "lay it on its right side, left side up."
            case (1, false): return "lay it on its left side, left side down."
            case (2, true):  return "lay it flat, component side up."
            default:         return "lay it flat, component side down."
            }
        }
    }

    /// The face a still reading is: the axis nearest vertical (the largest
    /// |mean|), up if gravity reads positive on it, and how far that axis is
    /// off vertical.
    static func identify(_ mean: [Double]) -> (face: Face, tiltDeg: Double) {
        var axis = 0
        for i in 1..<3 where abs(mean[i]) > abs(mean[axis]) { axis = i }
        let norm = (mean[0] * mean[0] + mean[1] * mean[1] + mean[2] * mean[2]).squareRoot()
        let tilt = norm > 0 ? acos(min(1, abs(mean[axis]) / norm)) * 180 / .pi : 90
        return (Face(axis: axis, up: mean[axis] > 0), tilt)
    }

    // MARK: - The three 45° poses

    /// The three 45° poses: board axes `a` and `b` both about 45° from
    /// vertical, either way up (any of the pair's four diagonals: +Y -Z
    /// counts as the Y–Z pose), and the third (`level`) level. Each puts
    /// gravity across a pair of axes, which is what shows their cross-talk:
    /// the six faces alone give a sphere fit with no cross-axis terms, and on
    /// a face a few degrees off square that cross-talk reads as offset (about
    /// 1 mg). The signs do not matter to the fit (2000 simulated boards: the
    /// same 0.075 mg p95 on any diagonals as on the + ones).
    nonisolated enum Pose: Int, Hashable, Identifiable, CaseIterable, CustomStringConvertible {
        case xy, xz, yz

        var a: Int { self == .yz ? 1 : 0 }
        var b: Int { self == .xy ? 1 : 2 }
        /// The axis that stays level.
        var level: Int { 3 - a - b }

        /// "X–Y 45°".
        var name: String { "\(AccelSixFace.axisNames[a])–\(AccelSixFace.axisNames[b]) 45°" }
        var id: String { name }
        var description: String { name }

        /// The pose in plain words: "Flat, one end raised 45°".
        var howTo: String {
            switch self {
            case .xy: return "On a side, one end raised 45°"
            case .xz: return "Flat, one end raised 45°"
            case .yz: return "Flat, one side raised 45°"
            }
        }

        /// How to set the board in this pose.
        var placement: String {
            switch self {
            case .xy: return "stand it on its left or right side, then raise either end about 45°."
            case .xz: return "lay it flat, either side up, then raise either end about 45°."
            case .yz: return "lay it flat, either side up, then raise either side about 45°."
            }
        }
    }

    /// Degrees: each of a pose's two axes at least this far above level.
    static let poseMinUpDeg = 25.0
    /// Degrees: a pose's third axis within this of level.
    static let poseLevelMaxDeg = 10.0
    /// Degrees: a reading within this of one of a pose's diagonals, and not
    /// on or near a face, is that pose, short of its target.
    static let poseNearDeg = 40.0
    /// Degrees: the live reading calls a pose on target only this far inside
    /// both limits, so a 3 s window that averages a fraction of a degree off
    /// what the live line showed still lands on target.
    static let poseLiveMarginDeg = 1.0
    /// Degrees: a reading within this of a face's axis is that face, askew,
    /// rather than a pose short of its target. The pose floor
    /// (`poseMinUpDeg`): no pose on its target comes this close to a face.
    static let faceNearDeg = 25.0

    /// A still reading against the nearest pose: each board axis's angle above
    /// level (`upDeg`, negative below), how far it is from the nearest of the
    /// pose's four diagonals (`offDeg`), and whether it is on target -- both
    /// of the pose's axes at least 25° from level, either way up, the third
    /// within 10° of level. The rule keeps the nine windows well conditioned:
    /// no pose leaning far enough out of its plane to make the cross-axis
    /// terms hard to tell from the offset.
    nonisolated struct PoseReading: Equatable {
        let pose: Pose
        let upDeg: [Double]
        let offDeg: Double

        /// How far each of the pose's two axes is from level, whichever end is up.
        var upA: Double { abs(upDeg[pose.a]) }
        var upB: Double { abs(upDeg[pose.b]) }
        /// How far the third axis is from level.
        var levelDeg: Double { abs(upDeg[pose.level]) }

        /// On target with `margin` degrees to spare on both limits: 0 for a
        /// measured window, `poseLiveMarginDeg` for the live line.
        func isOnTarget(margin: Double = 0) -> Bool {
            let floor = AccelSixFace.poseMinUpDeg + margin
            return upA >= floor && upB >= floor && levelDeg <= AccelSixFace.poseLevelMaxDeg - margin
        }
        var onTarget: Bool { isOnTarget() }

        /// "+Y" or "-Z": the pose's axis `axis` with the end that is up.
        func signedAxis(_ axis: Int) -> String {
            "\(upDeg[axis] < 0 ? "-" : "+")\(AccelSixFace.axisNames[axis])"
        }
        /// "+Y -Z": which of the pose's four diagonals it is on.
        var signedName: String { "\(signedAxis(pose.a)) \(signedAxis(pose.b))" }
    }

    /// One bar of the live pose gauge (`PoseReading.gaugeRows`).
    nonisolated struct PoseGaugeRow: Equatable {
        /// "+Y", or the level axis's "X".
        let axis: String
        /// Degrees: how far up (0-90) for a pose axis; for the level axis its
        /// signed angle above level.
        let deg: Double
        let isLevel: Bool
        /// Its own limit is met (with the live margin).
        let ok: Bool
        /// "49° up", "3° off level".
        let text: String
    }

    /// The pose a still reading is nearest, whichever way up, and where it is
    /// against it.
    static func readPose(_ mean: [Double]) -> PoseReading {
        let norm = (mean[0] * mean[0] + mean[1] * mean[1] + mean[2] * mean[2]).squareRoot()
        let unit: [Double] = norm > 0 ? mean.map { $0 / norm } : [0, 0, 0]
        let up: [Double] = unit.map { asin(max(-1, min(1, $0))) * 180 / .pi }
        var best = Pose.xy
        var bestCos = -2.0
        for p in Pose.allCases {
            // The nearest of the pair's four diagonals, (±1, ±1)/√2.
            let c: Double = (abs(unit[p.a]) + abs(unit[p.b])) * (0.5).squareRoot()
            if c > bestCos {
                bestCos = c
                best = p
            }
        }
        return PoseReading(pose: best, upDeg: up, offDeg: acos(max(-1, min(1, bestCos))) * 180 / .pi)
    }

    /// A still board-frame reading, live or measured, as a face or a pose: a
    /// face within 10° (`.on`); a pose on its target (`.onPose`, with
    /// `margin` to spare); a face askew within 25° (`.askew`); a pose short
    /// of its target within 40° of a diagonal (`.nearPose`); otherwise the
    /// face, askew. With `poses` false (before the six faces are saved) no
    /// reading is a pose: a face askew instead.
    static func classify(_ board: [Double], poses: Bool = true, margin: Double = 0) -> LiveFace {
        let (face, tilt) = identify(board)
        if tilt <= tiltMaxDeg { return .on(face, tiltDeg: tilt) }
        guard poses else { return .askew(face, tiltDeg: tilt) }
        let p = readPose(board)
        if p.isOnTarget(margin: margin) { return .onPose(p) }
        if tilt <= faceNearDeg { return .askew(face, tiltDeg: tilt) }
        if p.offDeg <= poseNearDeg { return .nearPose(p) }
        return .askew(face, tiltDeg: tilt)
    }

    // MARK: - Which face it is on now (a hint; a measurement names its own)

    /// The board→rocket mounting rotations: orientCodeToMatrix in
    /// TR_Orientation.cpp, ported exactly. code = nose_sel * 4 + clock (24
    /// proper rotations; nose_sel picks the board axis toward the nose: +X,
    /// -X, +Y, -Y, +Z, -Z), R = Rx(clock) * B[nose_sel], row-major,
    /// v_rocket = R * v_board.
    nonisolated enum Mounting {
        static let codeCount = 24

        /// clock = 0: the shortest arc taking the selected board axis to the
        /// nose (+X). All entries exact 0 / ±1.
        private static let noseBase: [[Int]] = [
            [1, 0, 0, 0, 1, 0, 0, 0, 1],      // +X: identity
            [-1, 0, 0, 0, -1, 0, 0, 0, 1],    // -X: 180° about board +Z
            [0, 1, 0, -1, 0, 0, 0, 0, 1],     // +Y: 90° about -Z
            [0, -1, 0, 1, 0, 0, 0, 0, 1],     // -Y: 90° about +Z
            [0, 0, 1, 0, 1, 0, -1, 0, 0],     // +Z: 90° about +Y
            [0, 0, -1, 0, 1, 0, 1, 0, 0],     // -Z: 90° about -Y
        ]
        /// A quarter-turn about rocket +X (CCW), after the nose alignment.
        private static let clockCos: [Int] = [1, 0, -1, 0]
        private static let clockSin: [Int] = [0, 1, 0, -1]

        /// R for `code`, row-major; nil outside 0...23. (The firmware takes
        /// such a code as identity; the app gives no hint instead.)
        static func matrix(_ code: Int) -> [Int]? {
            guard code >= 0, code < codeCount else { return nil }
            let b = noseBase[code / 4]
            let c = clockCos[code % 4]
            let s = clockSin[code % 4]
            // R = Rx(clock) * B with Rx = [[1,0,0],[0,c,-s],[0,s,c]]:
            // row 0 = B row 0, row 1 = c B row 1 - s B row 2, row 2 = s B row 1 + c B row 2.
            var r = [Int](repeating: 0, count: 9)
            for j in 0..<3 {
                r[j] = b[j]
                r[3 + j] = c * b[3 + j] - s * b[6 + j]
                r[6 + j] = s * b[3 + j] + c * b[6 + j]
            }
            return r
        }

        /// R from a unit quaternion, scalar first (TR_Orientation's
        /// orientQuatToMatrix, the rotation the FC and the OC apply):
        /// row-major, v_rocket = R v_board. Normalised first; nil when it is
        /// not four finite numbers or has no length.
        static func matrix(quat q: [Double]) -> [Double]? {
            guard q.count == 4, q.allSatisfy(\.isFinite) else { return nil }
            let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).squareRoot()
            guard n > 1e-9 else { return nil }
            let w = q[0] / n, x = q[1] / n, y = q[2] / n, z = q[3] / n
            let r0: [Double] = [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)]
            let r1: [Double] = [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)]
            let r2: [Double] = [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]
            return r0 + r1 + r2
        }

        /// A rocket-frame vector back in the board frame through row-major
        /// `r`: R^T * v.
        static func toBoard(_ rocket: [Double], matrix r: [Double]) -> [Double]? {
            guard rocket.count == 3, r.count == 9 else { return nil }
            return (0..<3).map { j -> Double in
                let fromX: Double = r[j] * rocket[0]
                let fromY: Double = r[3 + j] * rocket[1]
                let fromZ: Double = r[6 + j] * rocket[2]
                return fromX + fromY + fromZ
            }
        }

        /// A rocket-frame vector back in the board frame: R^T * v.
        static func toBoard(_ rocket: [Double], code: Int) -> [Double]? {
            guard rocket.count == 3, let r = matrix(code) else { return nil }
            return (0..<3).map { j -> Double in
                let fromX: Double = Double(r[j]) * rocket[0]
                let fromY: Double = Double(r[3 + j]) * rocket[1]
                let fromZ: Double = Double(r[6 + j]) * rocket[2]
                return fromX + fromY + fromZ
            }
        }
    }

    /// m/s²: a reading this far off one g (0.1 g) is a board being moved.
    static let liveMovingTolerance = 0.98

    /// Degrees: under auto-exact, a still reading further than this from
    /// rocket +X is a board the flight computer has not re-read yet -- it
    /// re-reads after 2 s still (its OrientAuto::kAcceptDeg), and until then
    /// the code beside the reading still names the face the board was on.
    static let exactSettledDeg = 5.0

    /// Which face the board is on now, from the newest telemetry frame.
    enum LiveFace: Equatable {
        /// No reading yet, a field missing, or no mounting it can be turned
        /// back with.
        case waiting
        /// More than 0.1 g off one g, or, under auto-exact, more than 5° off
        /// rocket +X: a board the flight computer has not re-read since it
        /// was moved.
        case moving
        /// More than 10° off vertical.
        case askew(Face, tiltDeg: Double)
        /// On the face; `tiltDeg` nil when the mounting cannot tell the tilt
        /// (auto-exact).
        case on(Face, tiltDeg: Double?)
        /// On a 45° pose's target.
        case onPose(PoseReading)
        /// Nearest a 45° pose (within 40° of halfway, and more than 20° from
        /// every face), but not on its target.
        case nearPose(PoseReading)

        /// The checklist row to highlight.
        var face: Face? {
            switch self {
            case .on(let f, _), .askew(let f, _): return f
            case .waiting, .moving, .onPose, .nearPose: return nil
            }
        }

        /// The pose row the board is on or near.
        var pose: Pose? {
            switch self {
            case .onPose(let r), .nearPose(let r): return r.pose
            default: return nil
            }
        }

        /// An auto-exact mounting: the face, with no tilt or angles to read.
        var isExact: Bool {
            if case .on(_, nil) = self { return true }
            return false
        }

        /// As the faces see it, before the poses open: a pose is its nearest
        /// face, askew.
        var facesOnly: LiveFace {
            switch self {
            case .onPose(let r), .nearPose(let r):
                var axis = 0
                for i in 1..<3 where abs(r.upDeg[i]) > abs(r.upDeg[axis]) { axis = i }
                let face = Face(axis: axis, up: r.upDeg[axis] >= 0)
                return .askew(face, tiltDeg: 90 - abs(r.upDeg[axis]))
            default:
                return self
            }
        }
    }

    /// The mounting a frame's lx/ly/lz are in, as far as the app can name it.
    struct LiveMounting: Equatable {
        /// orientCodeToMatrix's code.
        let code: Int
        /// The rotation in use is the code's, so the tilt reads true. In
        /// auto-exact the flight computer uses the exact pad-gravity rotation
        /// and reports the code of the board axis nearest up beside it:
        /// turning back with that code still names the face, but snaps up
        /// onto its axis, so the tilt reads about 0 and means nothing.
        let tiltKnown: Bool
        /// The rotation itself (row-major, v_rocket = R v_board), when the out
        /// computer sends it: the reading turns back through it, and the
        /// tilt reads true on auto-exact too.
        var rotation: [Double]? = nil
    }

    /// The face from a rocket-frame low-g reading and the mounting it is in:
    /// turned back to the board frame (R^T), then named as a measurement is.
    /// Without a true tilt (auto-exact) it is never askew: the measurement
    /// judges the tilt. And there it names the face only once the reading has
    /// settled onto rocket +X.
    static func liveFace(rocket: [Double]?, mounting: LiveMounting?) -> LiveFace {
        guard let rocket, let mounting,
              let v = mounting.rotation.map({ Mounting.toBoard(rocket, matrix: $0) })
                ?? Mounting.toBoard(rocket, code: mounting.code) else { return .waiting }
        let norm = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).squareRoot()
        if abs(norm - g0) > liveMovingTolerance { return .moving }
        guard mounting.tiltKnown else {
            let cosOffNose: Double = max(-1, min(1, rocket[0] / norm))
            let offNoseDeg: Double = acos(cosOffNose) * 180 / .pi
            return offNoseDeg > exactSettledDeg ? .moving : .on(identify(v).face, tiltDeg: nil)
        }
        return classify(v, margin: poseLiveMarginDeg)
    }

    /// The live reading against its nearest pose, for the pose gauge: as
    /// `liveFace` reads it, nil while it waits or moves, and in auto-exact,
    /// which tells no angles. The same `readPose` the measurement uses, so
    /// the gauge's bars are all green exactly when the live line is on a
    /// pose's target.
    static func livePose(rocket: [Double]?, mounting: LiveMounting?) -> PoseReading? {
        guard let rocket, let mounting, mounting.tiltKnown,
              let v = mounting.rotation.map({ Mounting.toBoard(rocket, matrix: $0) })
                ?? Mounting.toBoard(rocket, code: mounting.code) else { return nil }
        let norm = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).squareRoot()
        if abs(norm - g0) > liveMovingTolerance { return nil }
        return readPose(v)
    }

    /// The mounting a telemetry frame's lx/ly/lz are in. The frame's own
    /// "imo" (code = imo & 0x1F; 31, the relay's auto-exact, names none)
    /// when it carries one; the base station's relay does. The rocket's own
    /// link leaves imo out and reports the mounting in its "imu_orient"
    /// message instead, re-sent as the pad auto-detect re-racks: its code
    /// with a true tilt in default, manual and auto-snap mode, and without
    /// one in auto-exact, unless the message carries the rotation itself
    /// (`reportedQuat`, an out computer from 2026-12-18 on). nil: no hint.
    static func liveMounting(imo: Int?, reportedCode: Int?, reportedMode: IMUOrientationMode,
                             reportedQuat: [Double]? = nil) -> LiveMounting? {
        if let imo { return LiveMounting(code: imo & 0x1F, tiltKnown: true) }
        guard let code = reportedCode else { return nil }
        switch reportedMode {
        case .defaultMounting, .manual, .autoSnap: return LiveMounting(code: code, tiltKnown: true)
        case .autoExact:
            if let r = reportedQuat.flatMap(Mounting.matrix(quat:)) {
                return LiveMounting(code: code, tiltKnown: true, rotation: r)
            }
            return LiveMounting(code: code, tiltKnown: false)
        case .unknown: return nil
        }
    }

    /// The Measure button's label: the live face when the board sits square
    /// on one (or on one under an auto-exact mounting, until the six faces
    /// are in: after them a pose reads the same there); the pose's on a
    /// pose's target. Otherwise what comes next: a face, then a pose until
    /// the three are in, then a face again. Only a hint: the measurement
    /// names its face or pose from its reading.
    static func measureLabel(live: LiveFace, allCaptured: Bool, posesOpen: Bool = false,
                             posesComplete: Bool = false) -> String {
        if case .on(let face, let tilt) = live, !(tilt == nil && allCaptured) { return "Measure \(face.name)" }
        if case .onPose(let r) = live, posesOpen { return "Measure \(r.pose.name)" }
        if !allCaptured { return "Measure This Face" }
        return posesOpen && !posesComplete ? "Measure a Pose" : "Measure a Face Again"
    }

    // MARK: - One face window

    /// What a face window came to.
    enum Verdict: Equatable {
        /// Still, one g, and square enough: captured.
        case accepted(Face, tiltDeg: Double)
        /// FAILED: it moved, or it is not one g.
        case moved
        /// Still and one g, but the axis is more than 10° off vertical.
        case tilted(Face, tiltDeg: Double)
        /// On a 45° pose's target: captured.
        case poseAccepted(PoseReading)
        /// Nearest a 45° pose, but short of its target.
        case poseOff(PoseReading)
        /// The flight computer would not open a window: in flight, after a
        /// flight, in a sim or during a magnetometer calibration.
        case refused
        /// Nothing came back in time.
        case noAnswer
    }

    /// The verdict on a window's closing frame (DONE or FAILED); `poses`
    /// false before the six faces are saved, when no window is a pose.
    static func verdict(for frame: AccelCalStatus, poses: Bool = true) -> Verdict {
        guard frame.state == .done else { return .moved }
        let mean = frame.faceMean.map(Double.init)
        switch classify(mean, poses: poses) {
        case .on(let face, let tilt?): return .accepted(face, tiltDeg: tilt)
        case .onPose(let r): return .poseAccepted(r)
        case .nearPose(let r): return .poseOff(r)
        default:
            let (face, tilt) = identify(mean)
            return .tilted(face, tiltDeg: tilt)
        }
    }

    /// The sequencing rule for one command 78: only a frame that follows the
    /// app's own 78 counts. Frames are ignored until a MEASURING frame, and the
    /// next DONE or FAILED after it is the result. A FAILED frame with no
    /// samples arriving instead of MEASURING is a refusal. Anything else before
    /// MEASURING -- a late answer to an earlier 77, which carries the previous
    /// window's state -- is not this face's result.
    nonisolated struct FaceMeasurement: Equatable {
        enum Result: Equatable {
            /// The window's closing frame, DONE or FAILED.
            case finished(AccelCalStatus)
            case refused
        }

        /// A MEASURING frame has come: the window is open.
        private(set) var windowOpen = false

        mutating func take(_ frame: AccelCalStatus) -> Result? {
            switch frame.state {
            case .measuring?:
                windowOpen = true
                return nil
            case .done?, .failed?:
                if windowOpen { return .finished(frame) }
                if frame.state == .failed && frame.faceN == 0 { return .refused }
                return nil
            case .idle?, nil:
                return nil
            }
        }
    }

    // MARK: - The six faces

    /// A captured face: its window's numbers.
    nonisolated struct Capture: Equatable {
        let mean: [Double]
        let sd: [Double]
        let sdMax: Double
        let samples: Int
        let tiltDeg: Double
        /// The same window's high-g mean and SD (board frame, m/s²); nil when
        /// the frame carried none.
        let highGMean: [Double]?
        let highGSD: [Double]?

        init(_ frame: AccelCalStatus, tiltDeg: Double) {
            mean = frame.faceMean.map(Double.init)
            sd = frame.faceSD.map(Double.init)
            sdMax = sd.max() ?? 0
            samples = Int(frame.faceN)
            self.tiltDeg = tiltDeg
            highGMean = frame.highG.map { $0.faceMean.map(Double.init) }
            highGSD = frame.highG.map { $0.faceSD.map(Double.init) }
        }
    }

    /// What leaving the screen would lose (2026-12-18): faces and poses
    /// measured on this visit that no save the read-back confirmed holds. The
    /// screen keeps them only while it is open, so while there are any, or a
    /// window is being measured, every way out asks first; once a save is
    /// confirmed, leaving loses nothing. Each accepted window counts, a
    /// re-measure too, so one measured after a save is caught.
    struct LeaveGuard: Equatable {
        /// Windows accepted on this visit.
        private(set) var measured = 0
        /// `measured` at the last confirmed save; -1 after a confirmed clear,
        /// which leaves whatever is still on the screen unsaved.
        private(set) var saved = 0
        /// `measured` when the save in flight went out.
        private(set) var saving: Int?
        /// A save on this visit was confirmed.
        private(set) var savedThisVisit = false

        mutating func captured() { measured += 1 }
        mutating func saveSent() { saving = measured }
        /// A save's or a clear's read-back answered. An unconfirmed save
        /// keeps `saving`, so reading it back again can still confirm it.
        mutating func writeAnswered(save: Bool, confirmed: Bool) {
            guard confirmed else { return }
            if save {
                guard let n = saving else { return }
                saved = n
                savedThisVisit = true
                saving = nil
            } else {
                saved = -1
                savedThisVisit = false
            }
        }
        /// Start Over dropped the captures: nothing left to lose.
        mutating func startedOver() {
            saved = measured
            saving = nil
        }

        /// Leaving now would lose a window being measured, or measured windows
        /// not yet saved.
        func loses(measuring: Bool, hasCaptures: Bool) -> Bool {
            measuring || (hasCaptures && measured != saved)
        }

        static let title = "Leave the calibration?"
        static let leave = "Leave"
        static let stay = "Stay"

        /// The ask's message, with `faces` and `poses` captured now.
        func text(faces: Int, poses: Int) -> String {
            guard faces + poses > 0, measured != saved else {
                return "A measurement is running. Leaving drops it."
            }
            if savedThisVisit {
                return "Your last save stays on the flight computer. What you measured after it is not saved, "
                    + "and leaving drops it."
            }
            let parts = [Self.count(faces, "face"), Self.count(poses, "pose")].compactMap { $0 }
            let one = faces + poses == 1
            return "The \(parts.joined(separator: " and ")) measured here \(one ? "is" : "are") not saved yet. "
                + "Leaving drops \(one ? "it" : "them")."
        }

        private static func count(_ n: Int, _ noun: String) -> String? {
            n == 0 ? nil : "\(n) \(noun)\(n == 1 ? "" : "s")"
        }
    }

    /// The faces captured so far, in any order.
    nonisolated struct Captures: Equatable {
        private(set) var faces: [Face: Capture] = [:]
        /// The 45° poses captured so far.
        private(set) var poses: [Pose: Capture] = [:]

        var missing: [Face] { Face.allCases.filter { faces[$0] == nil } }
        var isComplete: Bool { missing.isEmpty }
        /// All three poses are in.
        var posesComplete: Bool { Pose.allCases.allSatisfy { poses[$0] != nil } }

        /// Keep `capture` for `face`. True when it replaced an earlier one.
        @discardableResult
        mutating func record(_ face: Face, _ capture: Capture) -> Bool {
            faces.updateValue(capture, forKey: face) != nil
        }

        /// Keep `capture` for `pose`. True when it replaced an earlier one.
        @discardableResult
        mutating func record(_ pose: Pose, _ capture: Capture) -> Bool {
            poses.updateValue(capture, forKey: pose) != nil
        }

        /// The solve, once all six are in: with all three poses, the nine
        /// windows together.
        var solution: Solution? {
            isComplete ? AccelSixFace.solve(faces.mapValues(\.mean), poses: poses.mapValues(\.mean)) : nil
        }

        /// The high-g's alignment to the low-g, once all six are in.
        var highG: HighGResult? {
            guard isComplete, let lowG = solution else { return nil }
            return AccelSixFace.solveHighG(faces, lowG: lowG)
        }
    }

    // MARK: - The solve: one sphere fit over all six faces

    /// Save only scales within this range (1 / k), as a check on the fit.
    static let scaleMin = 0.97
    static let scaleMax = 1.03
    /// Gauss-Newton: stop on a step below `fitStepTolerance`, give up after
    /// `fitMaxIterations`; converged only on the step, with every face then
    /// within `fitResidualTolerance` (m/s²) of one g.
    static let fitMaxIterations = 20
    static let fitStepTolerance = 1e-9
    static let fitResidualTolerance = 1e-6

    nonisolated struct Solution: Equatable {
        /// m/s², board frame x, y, z: what gets saved.
        let offset: [Double]
        /// Per axis, 1 / k: shown for information, never sent.
        let scale: [Double]
        /// The fit stopped on its step size with every face on the sphere.
        let converged: Bool
        /// Gauss-Newton steps taken.
        let iterations: Int
        /// With the three 45° poses: each pair's cross-axis term, X–Y, X–Z,
        /// Y–Z, as a fraction (the sensor's symmetric cross-talk, -K_ij over
        /// sqrt(K_ii K_jj)); nil for the six faces alone.
        var cross: [Double]? = nil
        /// With the poses: the six faces' own offset, which the nine-window
        /// fit replaces.
        var sixFaceOffset: [Double]? = nil
        /// With all three poses: how many times the six faces' own offset
        /// noise the nine windows leave (`poseGain`).
        var poseGain: Double? = nil
        /// The three poses were not used, their gain past `poseGainMax`: the
        /// pose to measure again, nearer 45° and level.
        var redoPose: Pose? = nil

        /// The nine-window fit, cross-axis included.
        var withPoses: Bool { cross != nil }

        /// The axes past 1.0 m/s², which the flight computer would refuse.
        var tooLargeAxes: [Int] { (0..<3).filter { abs(offset[$0]) > AccelSixFace.offsetMax } }
        /// The axes whose scale is outside 0.97...1.03.
        var scaleOutOfRangeAxes: [Int] {
            (0..<3).filter { !(scale[$0] >= AccelSixFace.scaleMin && scale[$0] <= AccelSixFace.scaleMax) }
        }
        var canSave: Bool { converged && tooLargeAxes.isEmpty && scaleOutOfRangeAxes.isEmpty }

        /// The command-76 values.
        var payload: [Float] { offset.map(Float.init) }
    }

    /// The most the three poses may multiply the offset's noise by, over the
    /// six faces' own (`poseGain`). Each pose on its own target can still
    /// make a set the nine-window fit can barely solve -- poses near the
    /// corners of their targets with faces tilted the wrong way -- which
    /// turns the windows' noise into offset, by up to thousands of times. A
    /// set at random is 1.15x, past 3x about once in 11,000. Past 10x the
    /// six faces' fit stands: at 0.2 mg per window the nine windows then
    /// carry 1.4 mg rms per axis, more than the six faces' cross-talk bias in
    /// such sets (median ~1.7 mg at 1 % cross-axis). Below ~7x the nine
    /// windows win nine times in ten, past 15x the six faces every time.
    static let poseGainMax = 10.0

    /// The three poses' gain and the pose to measure again: how many times
    /// the six faces' own offset noise (sigma / sqrt 2, from two square
    /// opposite faces) the nine windows leave, from their directions about
    /// the six faces' offset `offset`; and the pose whose window, set square
    /// on its own diagonal (45°, level), brings the gain down most. nil
    /// short of three poses. Identical in the Android app and
    /// tools/accel_cal_six_face.py.
    static func poseGain(_ means: [Face: [Double]], poses: [Pose: [Double]],
                         offset: [Double]) -> (gain: Double, redo: Pose)? {
        func unit(_ m: [Double]) -> [Double] {
            var d: [Double] = [0, 0, 0]
            var sq: Double = 0
            for i in 0..<3 {
                d[i] = m[i] - offset[i]
                sq += d[i] * d[i]
            }
            let n: Double = sq.squareRoot()
            return d.map { $0 / n }
        }
        let faceMeans = Face.allCases.compactMap { means[$0] }
        let poseMeans = Pose.allCases.compactMap { poses[$0] }
        guard faceMeans.count == 6, poseMeans.count == 3 else { return nil }
        let dirs = (faceMeans + poseMeans).map(unit)
        var best = Double.infinity
        var redo = Pose.allCases[0]
        for (k, pose) in Pose.allCases.enumerated() {
            let u = dirs[6 + k]
            let half: Double = 0.5.squareRoot()
            var ideal: [Double] = [0, 0, 0]
            for ax in [pose.a, pose.b] { ideal[ax] = u[ax] < 0 ? -half : half }
            var trial = dirs
            trial[6 + k] = ideal
            let g = gain(of: trial)
            if g < best {
                best = g
                redo = pose
            }
        }
        return (gain(of: dirs), redo)
    }

    /// sqrt(2) times the largest row norm of J^-1's offset rows, J the nine
    /// windows' fit linearised at K = I, one row [u_x², u_y², u_z²,
    /// 2u_xu_y, 2u_xu_z, 2u_yu_z, -u_x, -u_y, -u_z] per window direction u;
    /// infinite when the nine cannot be solved.
    private static func gain(of dirs: [[Double]]) -> Double {
        // J transposed, built in plain steps: CI's type checker gives up on
        // the one-expression form.
        var jt = [[Double]](repeating: [Double](repeating: 0, count: dirs.count), count: 9)
        for (r, u) in dirs.enumerated() {
            let x: Double = u[0], y: Double = u[1], z: Double = u[2]
            jt[0][r] = x * x
            jt[1][r] = y * y
            jt[2][r] = z * z
            jt[3][r] = 2 * x * y
            jt[4][r] = 2 * x * z
            jt[5][r] = 2 * y * z
            jt[6][r] = -x
            jt[7][r] = -y
            jt[8][r] = -z
        }
        var worst: Double = 0
        for i in 0..<3 {
            var e = [Double](repeating: 0, count: 9)
            e[6 + i] = 1
            guard let x = solveLinear(jt, e) else { return .infinity }
            var sq: Double = 0
            for v in x {
                guard v.isFinite else { return .infinity }
                sq += v * v
            }
            worst = max(worst, sq.squareRoot())
        }
        return 2.0.squareRoot() * worst
    }

    /// The offset from the six faces, and with all three 45° poses from the
    /// nine windows together: |K (m - b)| = g on every window, b the offset
    /// and K symmetric (three scales and three cross-axis terms) -- nine
    /// unknowns, nine windows, fitted exactly. Gauss-Newton, seeded with the
    /// six faces' fit and no cross-talk; the same steps, stopping rule and
    /// limits. Short of three poses, when the six faces' own fit fails, or
    /// with three poses whose gain is past `poseGainMax` (then with the pose
    /// to measure again), the six faces' fit as it is. Identical in the
    /// Android app and tools/accel_cal_six_face.py.
    static func solve(_ means: [Face: [Double]], poses: [Pose: [Double]], g: Double = g0) -> Solution? {
        guard var six = solve(means, g: g) else { return nil }
        guard six.converged, Pose.allCases.allSatisfy({ poses[$0]?.count == 3 }) else { return six }
        let weak = poseGain(means, poses: poses, offset: six.offset)
        if let w = weak, !(w.gain <= poseGainMax) {
            six.poseGain = w.gain
            six.redoPose = w.redo
            return six
        }
        let rows: [[Double]] = Face.allCases.compactMap { means[$0] } + Pose.allCases.compactMap { poses[$0] }
        // p = (b_x, b_y, b_z, K_xx, K_yy, K_zz, K_xy, K_xz, K_yz)
        var p: [Double] = six.offset + six.scale.map { 1 / $0 } + [0, 0, 0]
        var onStep = false
        var iterations = 0
        while iterations < fitMaxIterations {
            guard let fitted = fullFitResiduals(rows, p, g) else { break }
            iterations += 1
            var a = [[Double]](repeating: [Double](repeating: 0, count: 9), count: 9)
            var rhs = [Double](repeating: 0, count: 9)
            for f in 0..<rows.count {
                for i in 0..<9 {
                    rhs[i] -= fitted.jac[f][i] * fitted.r[f]
                    for j in 0..<9 { a[i][j] += fitted.jac[f][i] * fitted.jac[f][j] }
                }
            }
            guard let dp = solveLinear(a, rhs) else { break }
            let next = (0..<9).map { p[$0] + dp[$0] }
            guard next.allSatisfy({ $0.isFinite }) else { break }
            p = next
            if dp.allSatisfy({ abs($0) < fitStepTolerance }) {
                onStep = true
                break
            }
        }
        let onSphere = fullFitResiduals(rows, p, g)?.r.allSatisfy { abs($0) < fitResidualTolerance } ?? false
        let k = Array(p[3..<6])
        let pairs: [(Int, Int, Int)] = [(6, 0, 1), (7, 0, 2), (8, 1, 2)]
        return Solution(offset: Array(p[0..<3]), scale: k.map { 1 / $0 },
                        converged: onStep && onSphere, iterations: iterations,
                        cross: pairs.map { -p[$0.0] / (k[$0.1] * k[$0.2]).squareRoot() },
                        sixFaceOffset: six.offset, poseGain: weak?.gain)
    }

    /// The nine-window fit's residuals |K (m - b)| - g, K symmetric from
    /// p[3...8], and their Jacobian rows: dr/db = -K v / n, dr/dK_ii =
    /// d_i v_i / n, dr/dK_ij = (v_i d_j + v_j d_i) / n (d = m - b, v = K d,
    /// n = |v|). nil when a window sits on the offset or anything is not
    /// finite.
    private static func fullFitResiduals(_ rows: [[Double]], _ p: [Double],
                                         _ g: Double) -> (r: [Double], jac: [[Double]])? {
        let kk: [[Double]] = [[p[3], p[6], p[7]], [p[6], p[4], p[8]], [p[7], p[8], p[5]]]
        var r: [Double] = []
        var jac: [[Double]] = []
        for m in rows {
            let d: [Double] = (0..<3).map { m[$0] - p[$0] }
            let v: [Double] = (0..<3).map { i in kk[i][0] * d[0] + kk[i][1] * d[1] + kk[i][2] * d[2] }
            let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).squareRoot()
            guard n > 1e-9, n.isFinite else { return nil }
            r.append(n - g)
            let dB: [Double] = (0..<3).map { i in -(kk[i][0] * v[0] + kk[i][1] * v[1] + kk[i][2] * v[2]) / n }
            let dK: [Double] = (0..<3).map { d[$0] * v[$0] / n }
            let dX: [Double] = [(v[0] * d[1] + v[1] * d[0]) / n,
                                (v[0] * d[2] + v[2] * d[0]) / n,
                                (v[1] * d[2] + v[2] * d[1]) / n]
            jac.append(dB + dK + dX)
        }
        return (r, jac)
    }

    /// Solve the offset and scale from the six faces' means (nil until all
    /// six are there): one sphere fit, |k * (m - b)| = g for every face, over
    /// p = (b_x, b_y, b_z, k_x, k_y, k_z) -- the offset b and k = 1 / scale per
    /// axis. Six faces, six unknowns: it fits them exactly, so a face a few
    /// degrees off square does not bias the offset as it does the per-axis
    /// average (up + down) / 2 when an axis's two faces are tilted unequally
    /// -- except through the axes' cross-talk, which it has no terms for (the
    /// poses' fit above does).
    /// That average seeds it, with k = 1. Gauss-Newton on the normal
    /// equations, double precision throughout.
    static func solve(_ means: [Face: [Double]], g: Double = g0) -> Solution? {
        var rows: [[Double]] = []
        for face in Face.allCases {
            guard let m = means[face], m.count == 3 else { return nil }
            rows.append(m)
        }
        var p: [Double] = [0, 0, 0, 1, 1, 1]
        for axis in 0..<3 {
            let up: Double = rows[2 * axis][axis]
            let down: Double = rows[2 * axis + 1][axis]
            p[axis] = 0.5 * (up + down)
        }
        var onStep = false
        var iterations = 0
        while iterations < fitMaxIterations {
            guard let fitted = fitResiduals(rows, p, g) else { break }
            let r = fitted.r
            let jac = fitted.jac
            iterations += 1
            // J^T J dp = -J^T r
            var a = [[Double]](repeating: [Double](repeating: 0, count: 6), count: 6)
            var rhs = [Double](repeating: 0, count: 6)
            for f in 0..<rows.count {
                for i in 0..<6 {
                    rhs[i] -= jac[f][i] * r[f]
                    for j in 0..<6 { a[i][j] += jac[f][i] * jac[f][j] }
                }
            }
            guard let dp = solveLinear(a, rhs) else { break }
            let next = (0..<6).map { p[$0] + dp[$0] }
            guard next.allSatisfy({ $0.isFinite }) else { break }
            p = next
            if dp.allSatisfy({ abs($0) < fitStepTolerance }) {
                onStep = true
                break
            }
        }
        let onSphere = fitResiduals(rows, p, g)?.r.allSatisfy { abs($0) < fitResidualTolerance } ?? false
        return Solution(offset: Array(p[0..<3]), scale: (3..<6).map { 1 / p[$0] },
                        converged: onStep && onSphere, iterations: iterations)
    }

    /// The fit's residuals |k * (m - b)| - g, one per face, and their
    /// Jacobian rows: dr/db_i = -k_i v_i / n, dr/dk_i = (m_i - b_i) v_i / n.
    /// nil when a face sits on the offset (n = 0) or anything is not finite.
    private static func fitResiduals(_ rows: [[Double]], _ p: [Double],
                                     _ g: Double) -> (r: [Double], jac: [[Double]])? {
        var r: [Double] = []
        var jac: [[Double]] = []
        for m in rows {
            let d: [Double] = (0..<3).map { m[$0] - p[$0] }
            let v: [Double] = (0..<3).map { p[3 + $0] * d[$0] }
            let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).squareRoot()
            guard n > 1e-9, n.isFinite else { return nil }
            r.append(n - g)
            let dB: [Double] = (0..<3).map { -p[3 + $0] * v[$0] / n }
            let dK: [Double] = (0..<3).map { d[$0] * v[$0] / n }
            jac.append(dB + dK)
        }
        return (r, jac)
    }

    /// Solve a x = b by Gaussian elimination with partial pivoting; nil when
    /// singular.
    private static func solveLinear(_ a: [[Double]], _ b: [Double]) -> [Double]? {
        let n = b.count
        var m = a
        var y = b
        for c in 0..<n {
            var pivot = c
            for row in (c + 1)..<n where abs(m[row][c]) > abs(m[pivot][c]) { pivot = row }
            guard abs(m[pivot][c]) > 1e-12 else { return nil }
            if pivot != c {
                m.swapAt(c, pivot)
                y.swapAt(c, pivot)
            }
            for row in (c + 1)..<n {
                let f = m[row][c] / m[c][c]
                for k in c..<n { m[row][k] -= f * m[c][k] }
                y[row] -= f * y[c]
            }
        }
        var x = [Double](repeating: 0, count: n)
        for row in stride(from: n - 1, through: 0, by: -1) {
            var s = y[row]
            for k in (row + 1)..<n { s -= m[row][k] * x[k] }
            x[row] = s / m[row][row]
        }
        return x
    }

    /// A save's read-back: stored, and each component within 1e-5 m/s² of
    /// what was sent.
    static func readBackMatches(_ status: AccelCalStatus, sent: [Float]) -> Bool {
        status.isStored && (0..<3).allSatisfy {
            abs(Double(status.offset[$0]) - Double(sent[$0])) < readBackTolerance
        }
    }

    // MARK: - The high-g, aligned to the low-g

    /// What the flight computer refuses (HG_CAL_SCALE_MIN...MAX,
    /// HG_CAL_CROSS_MAX, HG_CAL_BIAS_MAX_MPS2) and what the screen refuses on
    /// top: a face fitted worse than `highGResidualMax`, ~7x the residual of a
    /// still 3 s face.
    static let highGScaleMin = 0.97
    static let highGScaleMax = 1.03
    static let highGCrossMax = 0.03
    static let highGBiasMax = 11.0
    static let highGResidualMax = 0.03
    /// m/s²: each face mean's error beyond its samples' SD / sqrt(n) (the
    /// offset's drift while the board is handled, ~2 mg/°C, and slow noise).
    static let highGNoiseFloor = 0.002
    /// The floors under the two fits' agreement test, and its width.
    static let highGAgreeFloorOffset = 0.005
    static let highGAgreeFloorScale = 2e-4
    static let highGAgreeSigmas = 3.0
    /// How close a read-back's matrix must be to what was sent.
    static let matrixReadBackTolerance = 1e-6
    /// The off-diagonal entries of a row-major 3x3.
    static let crossIndices = [1, 2, 3, 5, 6, 7]

    nonisolated enum HighGResult: Equatable {
        /// The faces came without the high-g reading: an older flight or out
        /// computer.
        case noReading
        /// The fit could not be solved (the faces do not span three axes).
        case singular
        case solved(HighGSolution)
    }

    nonisolated struct HighGSolution: Equatable {
        enum Problem: Equatable {
            case residual, scale, cross, bias
        }

        /// M, row-major, and b (m/s², board frame): l = M h - b.
        let matrix: [Double]
        let bias: [Double]
        /// m/s², over the six faces' 18 equations.
        let residualRMS: Double
        let residualMax: Double
        /// 1-sigma of each M entry and of b, from the faces' noise.
        let sigmaMatrix: [Double]
        let sigmaBias: [Double]
        /// The high-g's own sphere fit, and the zero-g the alignment implies
        /// for it, M^-1 (b + the low-g's offset).
        let ownOffset: [Double]
        let ownScale: [Double]
        let impliedZero: [Double]
        /// The same sphere fit on the high-g the alignment predicts from the
        /// low-g, M^-1 (l + b) on each face: what the own fit is held to.
        let predictedOffset: [Double]
        let predictedScale: [Double]
        /// Per axis: the predicted fit less the own fit (offset, m/s²), the own
        /// scale over the predicted less 1, each difference's 1-sigma, and the
        /// axes where one is past 3 sigma.
        let diffOffset: [Double]
        let diffScale: [Double]
        let sigmaDiffOffset: [Double]
        let sigmaDiffScale: [Double]
        let disagreeAxes: [Int]
        let problems: [Problem]

        /// Within the limits: saved with the offset. A disagreement is not a
        /// problem: the alignment to the low-g is saved either way.
        var canSave: Bool { problems.isEmpty }
        var payloadMatrix: [Float] { matrix.map(Float.init) }
        var payloadBias: [Float] { bias.map(Float.init) }
        /// The largest cross-axis term, as an angle, degrees.
        var crossDeg: Double {
            atan(AccelSixFace.crossIndices.map { abs(matrix[$0]) }.max() ?? 0) * 180 / .pi
        }
        var sigmaCrossDeg: Double {
            (AccelSixFace.crossIndices.map { sigmaMatrix[$0] }.max() ?? 0) * 180 / .pi
        }
    }

    /// The high-g's alignment to the low-g from the six captures, with the
    /// low-g's own fit (`lowG`, for the agreement check): one row of M (and b)
    /// at a time, [h_x h_y h_z -1] (M_i, b_i) = l_i over the six faces -- four
    /// unknowns, six equations. Its 1-sigma comes from the faces' noise (each
    /// mean's SD / sqrt(n), the high-g's through M, and the noise floor), not
    /// the residuals, two degrees of freedom a row being too few to judge by.
    /// tools/accel_cal_six_face.py's solve_high_g, number for number.
    static func solveHighG(_ faces: [Face: Capture], lowG: Solution, g: Double = g0) -> HighGResult {
        var l: [[Double]] = []
        var h: [[Double]] = []
        var sl: [[Double]] = []
        var sh: [[Double]] = []
        var n: [Double] = []
        for face in Face.allCases {
            guard let c = faces[face], let hm = c.highGMean, let hs = c.highGSD else { return .noReading }
            l.append(c.mean)
            h.append(hm)
            sl.append(c.sd)
            sh.append(hs)
            n.append(Double(max(c.samples, 1)))
        }
        let x: [[Double]] = h.map { $0 + [-1] }
        var xtx = [[Double]](repeating: [Double](repeating: 0, count: 4), count: 4)
        for f in 0..<6 {
            for i in 0..<4 {
                for j in 0..<4 { xtx[i][j] += x[f][i] * x[f][j] }
            }
        }
        guard let xtxInv = invert(xtx) else { return .singular }
        var m = [Double](repeating: 0, count: 9)
        var b = [Double](repeating: 0, count: 3)
        for i in 0..<3 {
            var rhs = [Double](repeating: 0, count: 4)
            for f in 0..<6 {
                for j in 0..<4 { rhs[j] += x[f][j] * l[f][i] }
            }
            for j in 0..<4 {
                var t: Double = 0
                for k in 0..<4 { t += xtxInv[j][k] * rhs[k] }
                if j < 3 { m[3 * i + j] = t } else { b[i] = t }
            }
        }
        guard (m + b).allSatisfy({ $0.isFinite }) else { return .singular }

        var sumSq: Double = 0
        var worst: Double = 0
        for f in 0..<6 {
            let mh = mul(m, h[f])
            for i in 0..<3 {
                let r: Double = mh[i] - b[i] - l[f][i]
                sumSq += r * r
                worst = max(worst, abs(r))
            }
        }
        let rms = (sumSq / 18).squareRoot()
        // each row's noise: the mean over the faces of every reading's variance in that row's equation
        var sigRow: [Double] = []
        for i in 0..<3 {
            var v: Double = 0
            for f in 0..<6 {
                var hv: Double = 0
                for j in 0..<3 {
                    let mj: Double = m[3 * i + j] * sh[f][j]
                    hv += mj * mj
                }
                let lv: Double = sl[f][i] * sl[f][i]
                v += (lv + hv) / n[f] + highGNoiseFloor * highGNoiseFloor
            }
            sigRow.append((v / 6).squareRoot())
        }
        var sigM: [Double] = []
        for i in 0..<3 {
            for j in 0..<3 { sigM.append(sigRow[i] * xtxInv[j][j].squareRoot()) }
        }
        let sigB: [Double] = (0..<3).map { sigRow[$0] * xtxInv[3][3].squareRoot() }

        // The high-g's own gravity fit, against the same fit on the high-g the
        // alignment predicts from the low-g, M^-1 (l + b), face by face. Like
        // for like: the sphere fit has no cross-axis terms, so on faces a few
        // degrees off square each channel's non-orthogonality (~1 % on a MEMS
        // part) moves its own fit by mg and tenths of a percent. Set against
        // the low-g's fit through M (until 2026-12) that flagged most good
        // boards; on the same faces it cancels, and what is left is what the
        // high-g reads that the alignment does not explain.
        var ownMeans: [Face: [Double]] = [:]
        for (i, face) in Face.allCases.enumerated() { ownMeans[face] = h[i] }
        guard let own = solve(ownMeans, g: g),
              let mInv = invert([Array(m[0..<3]), Array(m[3..<6]), Array(m[6..<9])]) else { return .singular }
        let mInvFlat: [Double] = mInv.flatMap { $0 }
        let shifted: [Double] = (0..<3).map { b[$0] + lowG.offset[$0] }
        let zero: [Double] = mul(mInvFlat, shifted)
        var predictedMeans: [Face: [Double]] = [:]
        for (f, face) in Face.allCases.enumerated() {
            predictedMeans[face] = mul(mInvFlat, (0..<3).map { l[f][$0] + b[$0] })
        }
        guard let predicted = solve(predictedMeans, g: g) else { return .singular }
        var dOff: [Double] = []
        var dScl: [Double] = []
        var sdOff: [Double] = []
        var sdScl: [Double] = []
        var disagree: [Int] = []
        for i in 0..<3 {
            dOff.append(predicted.offset[i] - own.offset[i])
            dScl.append(own.scale[i] / predicted.scale[i] - 1)
            // the axis's up and down faces set its offset and scale in both fits: their row-i noise, as in sigRow
            var v: Double = 0
            for face in [Face(axis: i, up: true), Face(axis: i, up: false)] {
                let f = Face.allCases.firstIndex(of: face)!
                var hv: Double = 0
                for j in 0..<3 {
                    let mj: Double = m[3 * i + j] * sh[f][j]
                    hv += mj * mj
                }
                v += (sl[f][i] * sl[f][i] + hv) / n[f] + highGNoiseFloor * highGNoiseFloor
            }
            let offVar: Double = v / 4 + highGAgreeFloorOffset * highGAgreeFloorOffset
            let sclVar: Double = v / (4 * g * g) + highGAgreeFloorScale * highGAgreeFloorScale
            sdOff.append(offVar.squareRoot())
            sdScl.append(sclVar.squareRoot())
            if !(abs(dOff[i]) <= highGAgreeSigmas * sdOff[i] && abs(dScl[i]) <= highGAgreeSigmas * sdScl[i]) {
                disagree.append(i)
            }
        }

        var problems: [HighGSolution.Problem] = []
        if worst > highGResidualMax { problems.append(.residual) }
        if (0..<3).contains(where: { !(m[4 * $0] >= highGScaleMin && m[4 * $0] <= highGScaleMax) }) {
            problems.append(.scale)
        }
        if crossIndices.contains(where: { abs(m[$0]) > highGCrossMax }) { problems.append(.cross) }
        if b.contains(where: { abs($0) > highGBiasMax }) { problems.append(.bias) }
        return .solved(HighGSolution(matrix: m, bias: b, residualRMS: rms, residualMax: worst,
                                     sigmaMatrix: sigM, sigmaBias: sigB, ownOffset: own.offset,
                                     ownScale: own.scale, impliedZero: zero,
                                     predictedOffset: predicted.offset, predictedScale: predicted.scale,
                                     diffOffset: dOff, diffScale: dScl,
                                     sigmaDiffOffset: sdOff, sigmaDiffScale: sdScl, disagreeAxes: disagree,
                                     problems: problems))
    }

    /// m * v, m row-major 3x3.
    private static func mul(_ m: [Double], _ v: [Double]) -> [Double] {
        (0..<3).map { i -> Double in
            let a: Double = m[3 * i] * v[0]
            let b: Double = m[3 * i + 1] * v[1]
            let c: Double = m[3 * i + 2] * v[2]
            return a + b + c
        }
    }

    /// The inverse of a small square matrix, column by column; nil when singular.
    private static func invert(_ a: [[Double]]) -> [[Double]]? {
        let n = a.count
        var cols: [[Double]] = []
        for c in 0..<n {
            let e: [Double] = (0..<n).map { $0 == c ? 1 : 0 }
            guard let col = solveLinear(a, e) else { return nil }
            cols.append(col)
        }
        return (0..<n).map { r in (0..<n).map { cols[$0][r] } }
    }

    /// A high-g save's read-back: an alignment stored from the six faces, M
    /// within 1e-6 and b within 1e-5 m/s² of what was sent.
    static func highGReadBackMatches(_ status: AccelCalStatus, matrix: [Float], bias: [Float]) -> Bool {
        guard let h = status.highG, h.isStored, h.source == .sixFaces else { return false }
        let mOK = (0..<9).allSatisfy { abs(Double(h.matrix[$0]) - Double(matrix[$0])) < matrixReadBackTolerance }
        let bOK = (0..<3).allSatisfy { abs(Double(h.bias[$0]) - Double(bias[$0])) < readBackTolerance }
        return mOK && bOK
    }
}

// MARK: - The screen's flow

/// The six-face screen's requests and answers, one at a time: a read (77), a
/// face (78), a save or a clear (76, then 77 to read it back; and with the
/// high-g, 80 and 77 again after it). The save goes out by itself when a face
/// completes the six, and again when a face is measured again after that; the
/// Save button sends it once more. Pure: the view
/// sends the `Command` each step returns, arms a timer for `timeout` with the
/// `generation` it had, and hands back every 0xD1 frame (`take`) and every
/// timer that fires (`timedOut`).
nonisolated struct AccelCalFlow: Equatable {
    typealias Face = AccelSixFace.Face

    /// What the screen sends.
    enum Command: Equatable {
        case read                // 77
        case measureFace         // 78
        case apply([Float])      // 76: board-frame m/s², all zero clears
        case applyHighG(HighGWrite)  // 80
    }

    /// A write of the high-g's alignment.
    enum HighGWrite: Equatable {
        case save(matrix: [Float], bias: [Float])
        case clear

        var op: UInt8 {
            switch self {
            case .save: return HighGCalApply.opStore
            case .clear: return HighGCalApply.opClear
            }
        }
        var matrix: [Float] {
            if case .save(let m, _) = self { return m }
            return HighGCalApply.identity
        }
        var bias: [Float] {
            if case .save(_, let b) = self { return b }
            return [0, 0, 0]
        }
    }

    /// A write to the flight computer.
    enum Write: Equatable {
        case save([Float])
        case clear

        var sent: [Float] {
            switch self {
            case .save(let o): return o
            case .clear: return [0, 0, 0]
            }
        }
    }

    /// What the screen is waiting for.
    enum Wait: Equatable {
        case none
        /// 77 is out: the status.
        case reading
        /// 78 is out: the window's result.
        case measuring(AccelSixFace.FaceMeasurement)
        /// 76 is out: the flight computer's answer to the apply.
        case applying(Write)
        /// Then 77: the read-back (the apply's own answer is the fallback).
        case readingBack(Write, applyAnswer: AccelCalStatus?)
        /// After it, 80 is out: the answer to the high-g's write.
        case applyingHighG(HighGWrite)
        /// Then 77 again.
        case readingBackHighG(HighGWrite, applyAnswer: AccelCalStatus?)
    }

    /// The last face measurement, as the screen reports it.
    struct FaceReport: Equatable {
        let verdict: AccelSixFace.Verdict
        /// The window's closing frame; nil for a refusal or no answer.
        let frame: AccelCalStatus?
        /// It replaced an earlier capture of the same face.
        let replaced: Bool
    }

    /// The high-g's save or clear, and what its read-back said.
    struct HighGWriteReport: Equatable {
        let write: HighGWrite
        /// nil: no answer to the apply or the read-back.
        let readBack: AccelCalStatus?

        var confirmed: Bool {
            guard let b = readBack else { return false }
            switch write {
            case .save(let m, let bias): return AccelSixFace.highGReadBackMatches(b, matrix: m, bias: bias)
            case .clear: return b.highG.map { !$0.isStored } ?? false
            }
        }
    }

    /// A save or a clear, and what the read-back said.
    struct WriteReport: Equatable {
        let write: Write
        /// nil: no answer to the apply or the read-back.
        let readBack: AccelCalStatus?

        var confirmed: Bool {
            guard let b = readBack else { return false }
            switch write {
            case .save(let o): return AccelSixFace.readBackMatches(b, sent: o)
            case .clear: return !b.isStored
            }
        }
    }

    private(set) var wait: Wait = .none
    /// Bumped by every wait; a timer armed for an older one does nothing.
    private(set) var generation = 0
    /// The last read's answer: nil until one finishes, false for no answer.
    private(set) var readAnswered: Bool?
    private(set) var captures = AccelSixFace.Captures()
    /// What leaving would lose: the screen asks before it closes on any.
    private(set) var leaveGuard = AccelSixFace.LeaveGuard()
    private(set) var lastFace: FaceReport?
    private(set) var lastWrite: WriteReport?
    /// The high-g's part of the last save or clear; nil when it had none.
    private(set) var lastHighGWrite: HighGWriteReport?
    /// The high-g write that follows the low-g's, while that is out.
    private(set) var pendingHighG: HighGWrite?
    /// The face whose placement help shows under the checklist: the last row
    /// tapped, until a measurement starts.
    private(set) var placementFace: Face?
    /// The pose whose placement help shows instead: the last pose row tapped.
    private(set) var placementPose: AccelSixFace.Pose?

    var isBusy: Bool { wait != .none }
    /// The three 45° poses are offered: the six faces are in and their save
    /// was read back. Before that no window is a pose.
    var posesOpen: Bool { captures.isComplete && leaveGuard.savedThisVisit }
    /// Leaving the screen now would lose work: ask first.
    var leaveLoses: Bool {
        leaveGuard.loses(measuring: isMeasuring, hasCaptures: !captures.faces.isEmpty || !captures.poses.isEmpty)
    }
    /// The ask's message.
    var leaveText: String { leaveGuard.text(faces: captures.faces.count, poses: captures.poses.count) }
    var isReading: Bool { wait == .reading }
    var isMeasuring: Bool {
        if case .measuring = wait { return true }
        return false
    }
    /// The window is open: the flight computer is averaging.
    var windowOpen: Bool {
        if case .measuring(let m) = wait { return m.windowOpen }
        return false
    }
    /// The write in progress, if any.
    var writing: Write? {
        switch wait {
        case .applying(let w), .readingBack(let w, _): return w
        default: return nil
        }
    }
    /// The high-g write in progress, if any.
    var writingHighG: HighGWrite? {
        switch wait {
        case .applyingHighG(let w), .readingBackHighG(let w, _): return w
        default: return nil
        }
    }

    /// The current wait's timeout, s (the reference script's: 10 s for a face).
    var timeout: TimeInterval {
        switch wait {
        case .none: return 0
        case .reading, .readingBack, .readingBackHighG: return 6
        case .measuring: return 10
        case .applying, .applyingHighG: return 8
        }
    }

    // MARK: Requests (each nil while another is out)

    mutating func read() -> Command? {
        guard !isBusy else { return nil }
        readAnswered = nil
        begin(.reading)
        return .read
    }

    mutating func measure() -> Command? {
        guard !isBusy else { return nil }
        lastWrite = nil   // the faces are changing under it
        lastHighGWrite = nil
        placementFace = nil
        placementPose = nil
        begin(.measuring(AccelSixFace.FaceMeasurement()))
        return .measureFace
    }

    /// A checklist row was tapped: show how to set the board on that face.
    /// The rows only explain; the measurement still names its own face.
    mutating func showPlacement(_ face: Face) {
        placementFace = face
        placementPose = nil
    }

    /// A pose row was tapped: show how to set the board in that pose.
    mutating func showPlacement(_ pose: AccelSixFace.Pose) {
        placementPose = pose
        placementFace = nil
    }

    /// Save the solved offset; nil unless all six faces are in and it is
    /// within the flight computer's limit. The high-g's alignment follows it
    /// when that is within its limits too.
    mutating func save() -> Command? {
        guard !isBusy, let s = captures.solution, s.canSave else { return nil }
        let o = s.payload
        lastWrite = nil
        lastHighGWrite = nil
        pendingHighG = nil
        if case .solved(let h)? = captures.highG, h.canSave {
            pendingHighG = .save(matrix: h.payloadMatrix, bias: h.payloadBias)
        }
        leaveGuard.saveSent()
        begin(.applying(.save(o)))
        return .apply(o)
    }

    /// Clear the stored offset, and the high-g's alignment after it when
    /// `highG` (one is stored: an older flight computer would not answer 80).
    mutating func clear(highG: Bool = false) -> Command? {
        guard !isBusy else { return nil }
        lastWrite = nil
        lastHighGWrite = nil
        pendingHighG = highG ? .clear : nil
        begin(.applying(.clear))
        return .apply(Write.clear.sent)
    }

    /// After a write that got no answer: read it back again.
    mutating func readBackAgain() -> Command? {
        guard !isBusy else { return nil }
        if let w = lastWrite, w.readBack == nil {
            lastWrite = nil
            begin(.readingBack(w.write, applyAnswer: nil))
            return .read
        }
        if let w = lastHighGWrite, w.readBack == nil {
            lastHighGWrite = nil
            begin(.readingBackHighG(w.write, applyAnswer: nil))
            return .read
        }
        return nil
    }

    /// Drop the captured faces.
    mutating func startOver() {
        guard !isBusy else { return }
        captures = AccelSixFace.Captures()
        leaveGuard.startedOver()
        lastFace = nil
        lastWrite = nil
        lastHighGWrite = nil
    }

    // MARK: Answers

    /// A 0xD1 frame. Returns the next command when the flow moves on.
    mutating func take(_ frame: AccelCalStatus) -> Command? {
        switch wait {
        case .none:
            return nil
        case .reading:
            readAnswered = true
            wait = .none
            return nil
        case .measuring(var m):
            guard let result = m.take(frame) else {
                wait = .measuring(m)
                return nil
            }
            wait = .none
            // A face that completes the six (or replaces one of them), or the
            // third pose: save at once. save() sends nothing short of six or
            // past the limit.
            return finish(result) ? save() : nil
        case .applying(let w):
            begin(.readingBack(w, applyAnswer: frame))
            return .read
        case .readingBack(let w, _):
            wrote(WriteReport(write: w, readBack: frame))
            return nextHighG()
        case .applyingHighG(let w):
            begin(.readingBackHighG(w, applyAnswer: frame))
            return .read
        case .readingBackHighG(let w, _):
            lastHighGWrite = HighGWriteReport(write: w, readBack: frame)
            wait = .none
            return nil
        }
    }

    /// The low-g's write is done: the high-g's, if one follows.
    private mutating func nextHighG() -> Command? {
        guard let w = pendingHighG else {
            wait = .none
            return nil
        }
        pendingHighG = nil
        begin(.applyingHighG(w))
        return .applyHighG(w)
    }

    /// A timer armed at `generation` fired.
    mutating func timedOut(_ generation: Int) -> Command? {
        guard generation == self.generation else { return nil }
        switch wait {
        case .none:
            return nil
        case .reading:
            readAnswered = false
            wait = .none
            return nil
        case .measuring:
            lastFace = FaceReport(verdict: .noAnswer, frame: nil, replaced: false)
            wait = .none
            return nil
        case .applying(let w):
            // Read it back anyway: the answer may be what was lost.
            begin(.readingBack(w, applyAnswer: nil))
            return .read
        case .readingBack(let w, let applyAnswer):
            wrote(WriteReport(write: w, readBack: applyAnswer))
            return nextHighG()
        case .applyingHighG(let w):
            begin(.readingBackHighG(w, applyAnswer: nil))
            return .read
        case .readingBackHighG(let w, let applyAnswer):
            lastHighGWrite = HighGWriteReport(write: w, readBack: applyAnswer)
            wait = .none
            return nil
        }
    }

    /// A save's or a clear's outcome, read back or timed out.
    private mutating func wrote(_ report: WriteReport) {
        lastWrite = report
        let isSave: Bool
        if case .save = report.write { isSave = true } else { isSave = false }
        leaveGuard.writeAnswered(save: isSave, confirmed: report.confirmed)
    }

    private mutating func begin(_ next: Wait) {
        wait = next
        generation += 1
    }

    /// Report the face or pose; true when it calls for a save: a face
    /// captured, or a pose that makes (or replaces one of) the three.
    private mutating func finish(_ result: AccelSixFace.FaceMeasurement.Result) -> Bool {
        switch result {
        case .refused:
            lastFace = FaceReport(verdict: .refused, frame: nil, replaced: false)
            return false
        case .finished(let frame):
            let verdict = AccelSixFace.verdict(for: frame, poses: posesOpen)
            var replaced = false
            var captured = false
            if case .accepted(let face, let tilt) = verdict {
                replaced = captures.record(face, AccelSixFace.Capture(frame, tiltDeg: tilt))
                leaveGuard.captured()
                captured = true
            }
            if case .poseAccepted(let r) = verdict {
                replaced = captures.record(r.pose, AccelSixFace.Capture(frame, tiltDeg: r.offDeg))
                leaveGuard.captured()
                captured = captures.posesComplete
            }
            lastFace = FaceReport(verdict: verdict, frame: frame, replaced: replaced)
            return captured
        }
    }
}

// MARK: - What the screen says

nonisolated extension AccelCalFlow.FaceReport {

    /// The result line under the Measure button.
    var text: String {
        switch verdict {
        case .accepted(let face, let tilt):
            let tiltText = String(format: "%.1f", tilt)
            let again = replaced ? " — replaced the earlier one" : ""
            return "\(face.name), \(tiltText)° off vertical\(again)"
        case .moved:
            return "It moved, or it is not one g — hold it still and measure again"
        case .tilted(let face, let tilt):
            let tiltText = String(format: "%.0f", tilt)
            return "\(face.name) is \(tiltText)° off vertical — set it squarer and measure again"
        case .poseAccepted(let r):
            let again = replaced ? " — replaced the earlier one" : ""
            return "\(r.pose.name): \(r.anglesText)\(again)"
        case .poseOff(let r):
            return "\(r.pose.name) not kept: \(r.anglesText) — \(r.hintText()) and measure again"
        case .refused:
            return "The flight computer refused: it measures no face in flight, after a flight, "
                + "in a sim or during a magnetometer calibration"
        case .noAnswer:
            return "No answer from the flight computer — measure again"
        }
    }

    var isAccepted: Bool {
        switch verdict {
        case .accepted, .poseAccepted: return true
        default: return false
        }
    }

    /// The window's numbers: "(−0.083, +0.115, +9.821) m/s², SD max 1.4 mg, 2880 samples".
    var detail: String? {
        guard let f = frame else { return nil }
        let m = f.faceMean.map(Double.init)
        let sdMaxMg = (f.faceSD.map(Double.init).max() ?? 0) / AccelSixFace.g0 * 1000
        let numbers = String(format: "(%+.3f, %+.3f, %+.3f) m/s², SD max %.1f mg",
                             m[0], m[1], m[2], sdMaxMg)
        return "\(numbers), \(f.faceN) samples"
    }
}

nonisolated extension AccelCalFlow {

    /// The Save button's label: Save Again once a save has gone out, by
    /// itself after the sixth face or from the button.
    var saveLabel: String {
        if case .save? = lastWrite?.write { return "Save Again" }
        return "Save to the Flight Computer"
    }
}

nonisolated extension AccelCalFlow.WriteReport {

    var text: String {
        switch (write, readBack) {
        case (_, nil):
            return "No answer from the flight computer — read it back to check"
        case (.save, _?):
            return confirmed ? "Saved and read back" : "The read-back does not match what was sent"
        case (.clear, _?):
            return confirmed ? "Cleared: no offset stored" : "The flight computer still has an offset stored"
        }
    }
}

nonisolated extension AccelCalFlow.HighGWriteReport {

    var text: String {
        switch (write, readBack) {
        case (_, nil):
            return "No answer about the high-g from the flight computer — read it back to check"
        case (_, let b?) where b.highG == nil:
            return "The answer has no high-g in it: update the flight computer and the out computer"
        case (.save, _?):
            return confirmed ? "High-g alignment saved and read back"
                : "The high-g read-back does not match what was sent"
        case (.clear, _?):
            return confirmed ? "Cleared: no high-g alignment stored"
                : "The flight computer still has a high-g alignment stored"
        }
    }
}

nonisolated extension AccelSixFace.HighGSolution {

    /// "+0.812 % ± 0.041": the scale's difference from 1 and its 1-sigma.
    func scaleText(_ axis: Int) -> String {
        String(format: "%+.3f %% ± %.3f", (matrix[4 * axis] - 1) * 100, sigmaMatrix[4 * axis] * 100)
    }

    /// "+66.4 mg ± 0.24": the offset against the low-g.
    func offsetText(_ axis: Int) -> String {
        String(format: "%+.1f mg ± %.2f", bias[axis] / AccelSixFace.g0 * 1000,
               sigmaBias[axis] / AccelSixFace.g0 * 1000)
    }

    var crossText: String {
        String(format: "Cross-axis: up to %.2f° (± %.3f°)", crossDeg, sigmaCrossDeg)
    }

    var residualText: String {
        String(format: "Fit to the low-g: %.2f mg rms, %.2f mg at most (limit %.0f mg)",
               residualRMS / AccelSixFace.g0 * 1000, residualMax / AccelSixFace.g0 * 1000,
               AccelSixFace.highGResidualMax / AccelSixFace.g0 * 1000)
    }

    /// The two fits' agreement: the high-g's own gravity fit against what the
    /// alignment to the low-g implies.
    var agreementText: String {
        guard let first = disagreeAxes.first else {
            return "Its own gravity fit agrees with the alignment to the low-g within their noise."
        }
        let axes = disagreeAxes.map { AccelSixFace.axisNames[$0] }.joined(separator: ", ")
        let off = abs(diffOffset[first]) / AccelSixFace.g0 * 1000
        let lim = AccelSixFace.highGAgreeSigmas * sigmaDiffOffset[first] / AccelSixFace.g0 * 1000
        let scl = abs(diffScale[first]) * 100
        let sLim = AccelSixFace.highGAgreeSigmas * sigmaDiffScale[first] * 100
        let numbers = String(format: "%.1f mg (3σ %.1f) and %.3f %% (3σ %.3f)", off, lim, scl, sLim)
        return "Its own gravity fit differs on \(axes) by \(numbers): the alignment to the low-g, the "
            + "bench's reference, is what gets saved."
    }

    var problemText: String? {
        guard let p = problems.first else { return nil }
        switch p {
        case .residual:
            let limit = String(format: "%.0f", AccelSixFace.highGResidualMax / AccelSixFace.g0 * 1000)
            return "A face fits the low-g worse than \(limit) mg — did it move, or warm up between faces? "
                + "Measure the faces again."
        case .scale:
            return "A scale is outside 0.97–1.03."
        case .cross:
            return "A cross-axis term is past 0.03 (1.7°)."
        case .bias:
            return "An offset is past 11 m/s²."
        }
    }
}

nonisolated extension AccelSixFace.HighGResult {

    /// The line when there is nothing to show: no high-g with the faces, or
    /// no fit.
    var unavailableText: String? {
        switch self {
        case .noReading:
            return "The faces came without the high-g reading. Update the flight computer and the out "
                + "computer to calibrate the high-g; the low-g offset saves as before."
        case .singular:
            return "The high-g fit failed: are the six faces six different sides?"
        case .solved:
            return nil
        }
    }
}

nonisolated extension AccelCalStatus.HighG {

    /// "X +0.812 %, Y -0.664 %, Z +1.224 %": the stored alignment's scales.
    var scalesText: String {
        (0..<3).map { String(format: "\(AccelSixFace.axisNames[$0]) %+.3f %%", (Double(matrix[4 * $0]) - 1) * 100) }
            .joined(separator: ", ")
    }

    /// "X -66.4 mg, Y +150.9 mg, Z -31.9 mg": the bias in use.
    var biasText: String {
        (0..<3).map { String(format: "\(AccelSixFace.axisNames[$0]) %+.1f mg",
                             Double(bias[$0]) / AccelSixFace.g0 * 1000) }
            .joined(separator: ", ")
    }

    var sourceText: String {
        switch source {
        case .padCal?: return "measured by the gyro calibration"
        case .sixFaces?: return "from the six faces"
        case .none?, nil: return "source not recorded"
        }
    }

    var alignmentText: String {
        switch (isStored, isApplied) {
        case (true, true): return "High-g alignment in use: \(scalesText)"
        case (true, false): return "High-g alignment stored, but not in use while a sim runs"
        case (false, _): return "No high-g alignment stored"
        }
    }
}

nonisolated extension AccelSixFace.Solution {

    /// "+0.123 %": the scale's difference from 1.
    func scaleText(_ axis: Int) -> String {
        String(format: "%+.3f %%", (scale[axis] - 1) * 100)
    }

    /// The line under the offsets, from the six faces alone.
    static let solvedTogetherText =
        "All six faces are solved together. Cross-talk between the axes can still leave about 1 mg in "
        + "the offset; the three 45° poses take it out."

    /// The line under the offsets: with the poses, the cross-talk they found;
    /// with three it did not use, why.
    var solvedText: String {
        if let g = poseGain, redoPose != nil {
            return String(format: "All six faces are solved together. The three poses would leave the offset "
                          + "%.0f× noisier than the six faces alone, so they are not used.", g)
        }
        guard let c = cross else { return Self.solvedTogetherText }
        let pairs = ["X–Y", "X–Z", "Y–Z"]
        let terms = (0..<3).map { String(format: "\(pairs[$0]) %+.2f %%", c[$0] * 100) }.joined(separator: ", ")
        return "All nine windows are solved together, the axes' cross-talk included: \(terms)."
    }

    /// Three poses not used: which to measure again, under the poses.
    var redoPoseText: String? {
        guard let g = poseGain, let pose = redoPose else { return nil }
        return String(format: "Together these poses would leave the offset %.0f× noisier than the six faces "
                      + "alone (at most %.0f×), so the six faces' fit stands. Measure \(pose.name) again, "
                      + "nearer 45° and level.", g, AccelSixFace.poseGainMax)
    }

    /// With the poses: how far they moved the offset from the six faces' own.
    var posesMovedText: String? {
        guard let six = sixFaceOffset else { return nil }
        let moved = (0..<3).map {
            "\(AccelSixFace.axisNames[$0]) \(AccelCalStatus.mg(offset[$0] - six[$0]))"
        }.joined(separator: ", ")
        return "The poses moved the offset by \(moved) from the six faces alone."
    }

    static let redoText = "Redo the faces: was one of them not still, or the wrong way up?"

    /// Why the offset cannot be saved, if it cannot: past the flight
    /// computer's limit, or a fit that did not converge or has a scale outside
    /// 0.97...1.03.
    var cannotSaveText: String? {
        guard !canSave else { return nil }
        let axes = tooLargeAxes.map { AccelSixFace.axisNames[$0] }.joined(separator: ", ")
        guard converged, !axes.isEmpty else { return Self.redoText }
        return "Offset past 1.0 m/s² on \(axes) — the flight computer would refuse it. " + Self.redoText
    }
}

nonisolated extension AccelSixFace.LiveFace {

    /// The pose gauge's line, once the poses are open: green on a pose's
    /// target, orange near one with what to change, and on or near a face,
    /// which way to go.
    var gaugeText: String {
        switch self {
        case .onPose(let r):
            return "On \(r.pose.name) (\(r.signedName)): hold it still and measure"
        case .nearPose(let r):
            return "Near \(r.pose.name) (\(r.signedName)): \(r.hintText(margin: AccelSixFace.poseLiveMarginDeg))"
        case .on(let face, _), .askew(let face, _):
            return "On \(face.name): tip it about 45°, halfway toward another face"
        case .moving:
            return "Hold it still"
        case .waiting:
            return "Waiting for the board's reading…"
        }
    }

    /// The live line under the six face rows. The tilt is in whole
    /// degrees, and left out when the mounting cannot tell it.
    var text: String {
        switch self {
        case .on(let face, let tilt?):
            let deg = String(format: "%.0f", tilt)
            return "On now: \(face.name) (\(face.hint)), \(deg)° off vertical"
        case .on(let face, nil):
            return "On now: \(face.name) (\(face.hint))"
        case .askew(let face, let tilt):
            let deg = String(format: "%.0f", tilt)
            return "Set it squarer: \(face.name) is \(deg)° off vertical"
        case .onPose(let r):
            return "On now: \(r.pose.name) — \(r.anglesText)"
        case .nearPose(let r):
            return "Not yet \(r.pose.name): \(r.anglesText) — \(r.hintText(margin: AccelSixFace.poseLiveMarginDeg))"
        case .moving:
            return "Hold it still"
        case .waiting:
            return "Waiting for the board's reading…"
        }
    }
}

nonisolated extension AccelSixFace.Face {

    /// The line a tapped checklist row shows under the checklist.
    var placementText: String { "To measure \(name): \(placement)" }
}

nonisolated extension AccelSixFace.Pose {

    /// The line a tapped pose row shows under the checklist.
    var placementText: String { "To measure \(name): \(placement)" }

    /// What the pose's picture of the Beetle shows, for VoiceOver.
    var pictureText: String {
        switch self {
        case .xy: return "The Beetle on its side, its SMA end raised 45° from the table."
        case .xz: return "The Beetle flat, front up, its SMA end raised 45° from the table."
        case .yz: return "The Beetle flat, front up, its left side raised 45° from the table."
        }
    }

    static let sectionTitle = "Three 45° Poses"
    static let howText =
        "Optional, now that the six faces are saved. Each pose tips the board halfway between two "
        + "faces, either way up, which shows the cross-talk between those axes; the six faces alone "
        + "leave it in the offset, about 1 mg. Follow the bars until they are all green, hold it "
        + "still and measure. Saves automatically after the third."
    /// Under the poses, while the live reading is in an auto-exact mounting.
    static let autoText =
        "On auto, this out computer's firmware does not say how it turns the frame, so the live line "
        + "cannot show a pose's angles. Update the out computer, or measure the pose: the result says where it was."
}

nonisolated extension AccelSixFace.PoseReading {

    /// "+Y 49° up, -Z 41° up, X 3° off level": where a reading is against
    /// its pose, each of its two axes named by the end that is up.
    var anglesText: String {
        let a = String(format: "\(signedAxis(pose.a)) %.0f° up", upA)
        let b = String(format: "\(signedAxis(pose.b)) %.0f° up", upB)
        let level = String(format: "\(AccelSixFace.axisNames[pose.level]) %.0f° off level", levelDeg)
        return "\(a), \(b), \(level)"
    }

    /// What to change to reach the target, with `margin` as `isOnTarget`'s:
    /// the third axis first, then the lower of the two.
    func hintText(margin: Double = 0) -> String {
        if levelDeg > AccelSixFace.poseLevelMaxDeg - margin {
            return "bring \(AccelSixFace.axisNames[pose.level]) level"
        }
        let floor = AccelSixFace.poseMinUpDeg + margin
        return "raise \(signedAxis(upA < floor ? pose.a : pose.b))"
    }

    /// A captured pose beside its row: "+Y -Z, 49° and 41° up".
    var capturedText: String { String(format: "\(signedName), %.0f° and %.0f° up", upA, upB) }

    /// The live gauge's three bars: each of the pose's two axes against the
    /// 25° floor, the third against 10° of level, each green when its own
    /// limit is met with `margin` to spare. All three green is exactly
    /// `isOnTarget(margin:)`: the live line's "on target", and the
    /// measurement's test with the margin added.
    func gaugeRows(margin: Double = AccelSixFace.poseLiveMarginDeg) -> [AccelSixFace.PoseGaugeRow] {
        let floor = AccelSixFace.poseMinUpDeg + margin
        let levelMax = AccelSixFace.poseLevelMaxDeg - margin
        return [
            AccelSixFace.PoseGaugeRow(axis: signedAxis(pose.a), deg: upA, isLevel: false, ok: upA >= floor,
                                      text: String(format: "%.0f° up", upA)),
            AccelSixFace.PoseGaugeRow(axis: signedAxis(pose.b), deg: upB, isLevel: false, ok: upB >= floor,
                                      text: String(format: "%.0f° up", upB)),
            AccelSixFace.PoseGaugeRow(axis: AccelSixFace.axisNames[pose.level], deg: upDeg[pose.level],
                                      isLevel: true, ok: levelDeg <= levelMax,
                                      text: String(format: "%.0f° off level", levelDeg)),
        ]
    }
}

// MARK: - The live face on a device

extension BLEDevice {

    /// Which face the board is on now, from the newest telemetry frame: its
    /// lx/ly/lz (rocket frame) turned back through the mounting they are in.
    /// `.waiting` without a link, without a full reading, or without a
    /// mounting code (`liveMounting`); no tilt in auto-exact.
    var accelLiveFace: AccelSixFace.LiveFace {
        guard isConnected,
              let x = telemetry.low_g_x, let y = telemetry.low_g_y, let z = telemetry.low_g_z
        else { return .waiting }
        let rocket: [Double] = [Double(x), Double(y), Double(z)]
        let mounting = AccelSixFace.liveMounting(imo: telemetry.imu_orient_packed,
                                                 reportedCode: imuOrientationCode,
                                                 reportedMode: imuOrientationMode,
                                                 reportedQuat: imuOrientationQuat)
        return AccelSixFace.liveFace(rocket: rocket, mounting: mounting)
    }

    /// The newest telemetry frame against its nearest 45° pose, for the pose
    /// gauge (`AccelSixFace.livePose`).
    var accelLivePose: AccelSixFace.PoseReading? {
        guard isConnected,
              let x = telemetry.low_g_x, let y = telemetry.low_g_y, let z = telemetry.low_g_z
        else { return nil }
        let rocket: [Double] = [Double(x), Double(y), Double(z)]
        let mounting = AccelSixFace.liveMounting(imo: telemetry.imu_orient_packed,
                                                 reportedCode: imuOrientationCode,
                                                 reportedMode: imuOrientationMode,
                                                 reportedQuat: imuOrientationQuat)
        return AccelSixFace.livePose(rocket: rocket, mounting: mounting)
    }
}
