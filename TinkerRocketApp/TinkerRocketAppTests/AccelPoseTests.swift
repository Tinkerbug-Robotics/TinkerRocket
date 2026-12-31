//
//  AccelPoseTests.swift
//  TinkerRocketAppTests
//
//  The six-face calibration's three 45° poses (2026-12-18): which reading is
//  a pose (any of a pair's four diagonals) and when it is on target, the
//  nine-window fit that takes the axes' cross-talk out of the offset, the
//  flow that opens them after the six faces' save and saves after the third
//  pose, the live gauge, and their words. AccelSixFaceTest.kt / AccelCalReadoutTest.kt are the
//  Android twins; tools/accel_cal_six_face.py the reference.
//

import XCTest
@testable import TinkerRocketApp

final class AccelPoseTests: XCTestCase {

    private typealias Face = AccelSixFace.Face
    private typealias Pose = AccelSixFace.Pose
    private let g = AccelSixFace.g0
    private let mg = AccelSixFace.g0 / 1000

    /// Gravity's direction (board frame, unit) on `pose`: `inPlaneDeg` from
    /// its first axis toward its second (45 halfway), `levelDeg` toward its
    /// third; `signA`/`signB` -1 for the diagonal with that axis's other end
    /// up.
    private func posed(_ pose: Pose, inPlaneDeg: Double = 45, levelDeg: Double = 0,
                       signA: Double = 1, signB: Double = 1) -> [Double] {
        let t = inPlaneDeg * .pi / 180, l = levelDeg * .pi / 180
        var u = [0.0, 0.0, 0.0]
        u[pose.a] = signA * cos(t) * cos(l)
        u[pose.b] = signB * sin(t) * cos(l)
        u[pose.level] = sin(l)
        return u
    }

    /// A board whose axes are not orthogonal: offset + S (g u), through the
    /// wire's f32.
    private func board(_ u: [Double], offset o: [Double], s: [[Double]]) -> [Double] {
        (0..<3).map { (i: Int) -> Double in
            let exact: Double = o[i] + g * dot(s[i], u)
            return Double(Float(exact))
        }
    }

    /// One row of a 3x3 times a vector, in steps: CI's type checker gives up
    /// on the one-line sum inside a map.
    private func dot(_ a: [Double], _ v: [Double]) -> Double {
        let x: Double = a[0] * v[0]
        let y: Double = a[1] * v[1]
        let z: Double = a[2] * v[2]
        return x + y + z
    }

    /// The same-IC board of HighGCalTests: ~1 % cross-axis.
    private let sCross: [[Double]] = [
        [1.0006, 0.0090, -0.0070],
        [0.0090, 0.9991, 0.0080],
        [-0.0070, 0.0080, 1.0004],
    ]

    /// The user's first hand-held run: faces 3.7-9.1° off square.
    private let userTilts: [String: Double] = [
        "+X UP": 9.1, "+X DOWN": 5.0, "+Y UP": 6.9, "+Y DOWN": 4.5, "+Z UP": 3.7, "+Z DOWN": 9.0,
    ]

    /// Each face leaning toward the next axis: an axis's two faces lean alike.
    /// `lean` scales the user's tilts (their 9.0-9.1° faces sit past 10° once
    /// the offset and the cross-talk add theirs).
    private func leaningFaces(offset o: [Double], s: [[Double]], lean: Double = 1) -> [Face: [Double]] {
        var out: [Face: [Double]] = [:]
        for f in Face.allCases {
            let t = lean * userTilts[f.name]! * .pi / 180
            var u = [0.0, 0.0, 0.0]
            u[f.axis] = (f.up ? 1 : -1) * cos(t)
            u[(f.axis + 1) % 3] = sin(t)
            out[f] = board(u, offset: o, s: s)
        }
        return out
    }

    // MARK: - Which reading is a pose

    func testAPoseIsOnTargetWithBothAxesTwentyFiveUpAndTheThirdTenOfLevel() {
        for pose in Pose.allCases {
            let r = AccelSixFace.readPose(posed(pose).map { $0 * g })
            XCTAssertEqual(r.pose, pose)
            XCTAssertEqual(r.upDeg[pose.a], 45, accuracy: 1e-9)
            XCTAssertEqual(r.upDeg[pose.b], 45, accuracy: 1e-9)
            XCTAssertEqual(r.upDeg[pose.level], 0, accuracy: 1e-9)
            XCTAssertEqual(r.offDeg, 0, accuracy: 1e-6)
            XCTAssertTrue(r.onTarget)
        }
        func at(_ inPlane: Double, _ level: Double) -> AccelSixFace.PoseReading {
            AccelSixFace.readPose(posed(.xz, inPlaneDeg: inPlane, levelDeg: level).map { $0 * g })
        }
        XCTAssertTrue(at(27, 9.5).onTarget)
        XCTAssertTrue(at(63, -9.5).onTarget)
        XCTAssertFalse(at(45, 10.5).onTarget, "the third axis past 10° of level")
        XCTAssertFalse(at(66, 0).onTarget, "+X under 25° up")
    }

    func testAnyOfAPairsFourDiagonalsIsThatPose() {
        for pose in Pose.allCases {
            for (sa, sb) in [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)] {
                let r = AccelSixFace.readPose(posed(pose, inPlaneDeg: 40, levelDeg: 4, signA: sa, signB: sb)
                    .map { $0 * g })
                XCTAssertEqual(r.pose, pose, "\(pose) \(sa) \(sb)")
                XCTAssertTrue(r.onTarget, "\(pose) \(sa) \(sb)")
                XCTAssertEqual(r.upA, 49.8, accuracy: 0.1)
                XCTAssertEqual(r.upB, 39.9, accuracy: 0.1)
                XCTAssertEqual(r.offDeg, acos(cos(5 * .pi / 180) * cos(4 * .pi / 180)) * 180 / .pi, accuracy: 1e-6)
                let names = [sa > 0 ? "+" : "-", sb > 0 ? "+" : "-"]
                XCTAssertEqual(r.signedName, "\(names[0])\(AccelSixFace.axisNames[pose.a]) "
                               + "\(names[1])\(AccelSixFace.axisNames[pose.b])")
            }
        }
    }

    /// The user's first try at a pose (2026-12-18): +Y 49° up, -Z 41° up, X
    /// 3° off level. The + diagonals alone called it +Y UP, 41° off vertical,
    /// and asked for it squarer; it is the Y–Z pose on its target.
    func testTheUsersPlusYMinusZPoseIsKept() {
        let mean: [Double] = [-0.472, 7.406, -6.404]
        guard case .poseAccepted(let r) = AccelSixFace.verdict(for: .face(.done, mean: mean)) else {
            return XCTFail("the Y–Z pose on its target")
        }
        XCTAssertEqual(r.pose, .yz)
        XCTAssertEqual(r.anglesText, "+Y 49° up, -Z 41° up, X 3° off level")
        XCTAssertEqual(r.capturedText, "+Y -Z, 49° and 41° up")
        XCTAssertEqual(AccelCalFlow.FaceReport(verdict: .poseAccepted(r), frame: nil, replaced: false).text,
                       "Y–Z 45°: +Y 49° up, -Z 41° up, X 3° off level")
        // Before the six faces are saved it is no pose: that face, askew.
        guard case .tilted(let f, let tilt) = AccelSixFace.verdict(for: .face(.done, mean: mean), poses: false) else {
            return XCTFail("a face askew before the poses open")
        }
        XCTAssertEqual(f.name, "+Y UP")
        XCTAssertEqual(tilt, 41, accuracy: 0.5)
    }

    func testAWindowIsAFaceAPoseOrNeitherAsTheLiveLineTellsThem() {
        func verdict(_ u: [Double]) -> AccelSixFace.Verdict {
            AccelSixFace.verdict(for: .face(.done, mean: u.map { $0 * g }))
        }
        guard case .poseAccepted(let r) = verdict(posed(.yz)) else { return XCTFail("halfway is the pose") }
        XCTAssertEqual(r.pose, .yz)
        guard case .accepted(let f, _) = verdict(posed(.xy, inPlaneDeg: 81)) else {
            return XCTFail("9° off +Y is the face")
        }
        XCTAssertEqual(f.name, "+Y UP")
        guard case .tilted(let t, _) = verdict(posed(.xy, inPlaneDeg: 75)) else {
            return XCTFail("15° off +Y is that face askew")
        }
        XCTAssertEqual(t.name, "+Y UP")
        guard case .poseOff(let off) = verdict(posed(.xy, levelDeg: 15)) else {
            return XCTFail("leaning 15° out of the plane is the pose, not kept")
        }
        XCTAssertEqual(off.hintText(), "bring Z level")
        guard case .poseOff(let corner) = verdict([1, 1, 1].map { $0 / (3.0).squareRoot() }) else {
            return XCTFail("the corner is the nearest pose")
        }
        XCTAssertLessThan(corner.offDeg, AccelSixFace.poseNearDeg)
        let h = (0.5).squareRoot()
        guard case .poseAccepted(let minus) = verdict([h, -h, 0]) else {
            return XCTFail("+X and -Y halfway is the X–Y pose")
        }
        XCTAssertEqual(minus.signedName, "+X -Y")
    }

    func testTheLiveLineShowsAPoseOnTargetOrShortOfIt() {
        let identity = AccelSixFace.LiveMounting(code: 0, tiltKnown: true)
        guard case .onPose(let on) = AccelSixFace.liveFace(rocket: posed(.xy).map { $0 * g }, mounting: identity)
        else { return XCTFail("on target") }
        XCTAssertEqual(on.pose, .xy)
        let near = AccelSixFace.liveFace(rocket: posed(.xy, levelDeg: 14).map { $0 * g }, mounting: identity)
        guard case .nearPose = near else { return XCTFail("short of it") }
        XCTAssertEqual(near.pose, .xy)
        XCTAssertNil(near.face)
        // Auto-exact: no angles to read, as for the faces.
        let exact = AccelSixFace.liveFace(rocket: [g, 0, 0], mounting: .init(code: 0, tiltKnown: false))
        XCTAssertTrue(exact.isExact)
        XCTAssertNil(AccelSixFace.livePose(rocket: [g, 0, 0], mounting: .init(code: 0, tiltKnown: false)))
        XCTAssertEqual(AccelSixFace.measureLabel(live: .onPose(on), allCaptured: true, posesOpen: true),
                       "Measure X–Y 45°")
        XCTAssertEqual(AccelSixFace.measureLabel(live: .onPose(on), allCaptured: false), "Measure This Face",
                       "no pose before the six are saved")
        XCTAssertEqual(AccelSixFace.measureLabel(live: .on(Face.allCases[0], tiltDeg: 3), allCaptured: true,
                                                 posesOpen: true), "Measure +X UP")
        XCTAssertEqual(AccelSixFace.measureLabel(live: .moving, allCaptured: true, posesOpen: true), "Measure a Pose")
        XCTAssertEqual(AccelSixFace.measureLabel(live: .moving, allCaptured: true, posesOpen: true,
                                                 posesComplete: true), "Measure a Face Again")
        XCTAssertEqual(AccelSixFace.measureLabel(live: .moving, allCaptured: true), "Measure a Face Again",
                       "the six faces in, their save not read back")
        // Before the poses open, a pose reads as its nearest face, askew.
        guard case .askew(let asFace, let tilt) = AccelSixFace.LiveFace.onPose(on).facesOnly else {
            return XCTFail("a face askew")
        }
        XCTAssertEqual(asFace.name, "+X UP")
        XCTAssertEqual(tilt, 45, accuracy: 1e-6)
        XCTAssertEqual(near.facesOnly.face?.name, "+X UP")
        XCTAssertNil(near.facesOnly.pose)
    }

    /// The live line calls a pose on target a degree inside both limits, so
    /// a window that averages a little off it is still kept: whatever the
    /// live line or the gauge calls ready, the measurement keeps.
    func testTheLiveLineIsTheMeasurementsTestWithADegreeToSpare() {
        let identity = AccelSixFace.LiveMounting(code: 0, tiltKnown: true)
        func live(_ inPlane: Double, _ level: Double) -> AccelSixFace.LiveFace {
            AccelSixFace.liveFace(rocket: posed(.xz, inPlaneDeg: inPlane, levelDeg: level).map { $0 * g },
                                  mounting: identity)
        }
        func kept(_ inPlane: Double, _ level: Double) -> Bool {
            let mean = posed(.xz, inPlaneDeg: inPlane, levelDeg: level).map { $0 * g }
            if case .poseAccepted = AccelSixFace.verdict(for: .face(.done, mean: mean)) { return true }
            return false
        }
        XCTAssertTrue(kept(45, 9.5))
        guard case .nearPose(let r) = live(45, 9.5) else { return XCTFail("9.5° off level: not yet, live") }
        XCTAssertEqual(r.hintText(margin: AccelSixFace.poseLiveMarginDeg), "bring Y level")
        guard case .onPose = live(45, 8.5) else { return XCTFail("8.5° off level: on target") }
        XCTAssertTrue(kept(64.5, 0))
        guard case .nearPose = live(64.5, 0) else { return XCTFail("+X 25.5° up: not yet, live") }
        // Over a sweep of angles: live on target always means kept.
        var n = 0
        for inPlane in stride(from: 0.0, through: 90.0, by: 0.5) {
            for level in stride(from: -20.0, through: 20.0, by: 0.5) {
                guard case .onPose = live(inPlane, level) else { continue }
                n += 1
                XCTAssertTrue(kept(inPlane, level), "\(inPlane) \(level)")
            }
        }
        XCTAssertGreaterThan(n, 1000)
    }

    /// The gauge: a bar per axis, each green on its own limit; all green
    /// exactly when the live line is on the pose's target.
    func testTheGaugesBarsAreGreenTogetherOnlyOnTarget() throws {
        let identity = AccelSixFace.LiveMounting(code: 0, tiltKnown: true)
        let user: [Double] = [-0.472, 7.406, -6.404]
        let r = try XCTUnwrap(AccelSixFace.livePose(rocket: user, mounting: identity))
        XCTAssertEqual(r.gaugeRows(), [
            AccelSixFace.PoseGaugeRow(axis: "+Y", deg: r.upA, isLevel: false, ok: true, text: "49° up"),
            AccelSixFace.PoseGaugeRow(axis: "-Z", deg: r.upB, isLevel: false, ok: true, text: "41° up"),
            AccelSixFace.PoseGaugeRow(axis: "X", deg: r.upDeg[0], isLevel: true, ok: true, text: "3° off level"),
        ])
        XCTAssertEqual(AccelSixFace.liveFace(rocket: user, mounting: identity).gaugeText,
                       "On Y–Z 45° (+Y -Z): hold it still and measure")
        // Flat on +Z UP: the nearest pose's bars say which way to tip it.
        let flat = try XCTUnwrap(AccelSixFace.livePose(rocket: [0.05, -0.02, g], mounting: identity))
        XCTAssertEqual(flat.gaugeRows().map(\.ok), [false, true, true])
        XCTAssertEqual(AccelSixFace.liveFace(rocket: [0.05, -0.02, g], mounting: identity).gaugeText,
                       "On +Z UP: tip it about 45°, halfway toward another face")
        var greens = 0
        for inPlane in stride(from: 0.0, through: 90.0, by: 1) {
            for level in stride(from: -30.0, through: 30.0, by: 1) {
                let rocket = posed(.xy, inPlaneDeg: inPlane, levelDeg: level, signB: -1).map { $0 * g }
                let rows = try XCTUnwrap(AccelSixFace.livePose(rocket: rocket, mounting: identity)).gaugeRows()
                let allGreen = rows.allSatisfy(\.ok)
                var onPose = false
                if case .onPose = AccelSixFace.liveFace(rocket: rocket, mounting: identity) { onPose = true }
                XCTAssertEqual(allGreen, onPose, "\(inPlane) \(level)")
                if allGreen { greens += 1 }
            }
        }
        XCTAssertGreaterThan(greens, 300)
        XCTAssertNil(AccelSixFace.livePose(rocket: [0, 0, 1.2 * g], mounting: identity), "moving")
    }

    // MARK: - On AUTO-exact, through the out computer's rotation

    /// The shortest-arc rotation that turns board-frame `up` into rocket +X:
    /// the flight computer's AUTO-exact frame for a board resting with `up`
    /// up, as a scalar-first quaternion (the "q" of "imu_orient").
    private func autoExact(_ up: [Double]) -> [Double] {
        let n: Double = dot(up, up).squareRoot()
        let u: [Double] = up.map { $0 / n }
        let q: [Double] = [1 + u[0], 0, u[2], -u[1]]   // (1 + u·x, u × x), normalised: half the angle
        let qn: Double = (q[0] * q[0] + dot(Array(q[1...3]), Array(q[1...3]))).squareRoot()
        return q.map { $0 / qn }
    }

    private func rotate(_ r: [Double], _ v: [Double]) -> [Double] {
        (0..<3).map { (i: Int) -> Double in dot(Array(r[(3 * i)..<(3 * i + 3)]), v) }
    }

    func testAQuaternionGivesTheFirmwaresMatrix() throws {
        typealias M = AccelSixFace.Mounting
        for code in 0..<24 {
            let r = try XCTUnwrap(M.matrix(code)).map(Double.init)
            // Shepperd's method, the largest of w, x, y, z first.
            let t = r[0] + r[4] + r[8]
            var q: [Double]
            if t > 0 {
                let s = (1 + t).squareRoot() * 2
                q = [s / 4, (r[7] - r[5]) / s, (r[2] - r[6]) / s, (r[3] - r[1]) / s]
            } else if r[0] > r[4], r[0] > r[8] {
                let s = (1 + r[0] - r[4] - r[8]).squareRoot() * 2
                q = [(r[7] - r[5]) / s, s / 4, (r[1] + r[3]) / s, (r[2] + r[6]) / s]
            } else if r[4] > r[8] {
                let s = (1 + r[4] - r[0] - r[8]).squareRoot() * 2
                q = [(r[2] - r[6]) / s, (r[1] + r[3]) / s, s / 4, (r[5] + r[7]) / s]
            } else {
                let s = (1 + r[8] - r[0] - r[4]).squareRoot() * 2
                q = [(r[3] - r[1]) / s, (r[2] + r[6]) / s, (r[5] + r[7]) / s, s / 4]
            }
            q = q.map { ($0 * 1e4).rounded() / 1e4 }   // as the wire carries it
            let m = try XCTUnwrap(M.matrix(quat: q))
            for k in 0..<9 { XCTAssertEqual(m[k], r[k], accuracy: 2e-4, "code \(code) [\(k)]") }
            let board = [0.3, -0.5, 0.81]
            let back = try XCTUnwrap(M.toBoard(rotate(m, board), matrix: m))
            for k in 0..<3 { XCTAssertEqual(back[k], board[k], accuracy: 1e-9) }
        }
        XCTAssertNil(M.matrix(quat: [0, 0, 0, 0]), "no length")
        XCTAssertNil(M.matrix(quat: [1, 0, 0]), "three numbers")
    }

    func testOnAutoExactTheRotationShowsAPosesAngles() throws {
        let u = posed(.xz, inPlaneDeg: 41, levelDeg: 4)
        let q = autoExact(u)
        let r = try XCTUnwrap(AccelSixFace.Mounting.matrix(quat: q))
        let rocket = rotate(r, u.map { $0 * g })
        XCTAssertEqual(rocket[0], g, accuracy: 1e-9, "the nose straight up")
        let mounting = AccelSixFace.liveMounting(imo: nil, reportedCode: 0, reportedMode: .autoExact, reportedQuat: q)
        guard case .onPose(let on) = AccelSixFace.liveFace(rocket: rocket, mounting: mounting) else {
            return XCTFail("the pose, live")
        }
        XCTAssertEqual(on.pose, .xz)
        XCTAssertEqual(on.upDeg[0], asin(u[0]) * 180 / .pi, accuracy: 1e-6)
        XCTAssertEqual(on.upDeg[1], 4, accuracy: 1e-6)
        let older = AccelSixFace.liveMounting(imo: nil, reportedCode: 0, reportedMode: .autoExact)
        XCTAssertEqual(AccelSixFace.liveFace(rocket: rocket, mounting: older), .on(Face.allCases[0], tiltDeg: nil))
        // Short of the target the same way: orange, with what to change.
        let leaning = posed(.xz, levelDeg: 16)
        let q2 = autoExact(leaning)
        let r2 = try XCTUnwrap(AccelSixFace.Mounting.matrix(quat: q2))
        let live = AccelSixFace.liveFace(
            rocket: rotate(r2, leaning.map { $0 * g }),
            mounting: AccelSixFace.liveMounting(imo: nil, reportedCode: 0, reportedMode: .autoExact, reportedQuat: q2))
        guard case .nearPose = live else { return XCTFail("short of the target") }
    }

    // MARK: - The nine-window fit

    func testTheCrossTalkBiasesTheSixFacesAndTheThreePosesTakeItOut() throws {
        let o = [30.0, -46.0, 12.0].map { $0 * mg }
        let faces = leaningFaces(offset: o, s: sCross)
        var poses: [Pose: [Double]] = [:]
        for p in Pose.allCases { poses[p] = board(posed(p), offset: o, s: sCross) }
        let six = try XCTUnwrap(AccelSixFace.solve(faces))
        let sixErr = (0..<3).map { abs(six.offset[$0] - o[$0]) / mg }.max()!
        XCTAssertGreaterThan(sixErr, 1.0, "six faces alone: \(sixErr) mg")
        let nine = try XCTUnwrap(AccelSixFace.solve(faces, poses: poses))
        XCTAssertTrue(nine.converged)
        XCTAssertTrue(nine.canSave)
        XCTAssertTrue(nine.withPoses)
        let nineErr = (0..<3).map { abs(nine.offset[$0] - o[$0]) / mg }.max()!
        XCTAssertLessThan(nineErr, 0.01, "nine windows: \(nineErr) mg")
        XCTAssertEqual(nine.sixFaceOffset, six.offset)
        let cross = try XCTUnwrap(nine.cross)
        for (n, (i, j)) in [(0, 1), (0, 2), (1, 2)].enumerated() {
            XCTAssertEqual(cross[n], sCross[i][j], accuracy: 2e-4, "cross \(n)")
        }
        // Two poses of three: the six faces' fit, as it is.
        poses[.yz] = nil
        XCTAssertEqual(AccelSixFace.solve(faces, poses: poses), six)
    }

    /// 400 boards, 1 % cross-axis per element, faces 0-10° off square every
    /// way, poses anywhere the on-target rule allows, 0.05 mg of noise on
    /// every window: the six faces leave mg, the nine windows the noise.
    func testOverManyBoardsThePosesLeaveOnlyTheNoise() throws {
        var rng = PoseRandom(seed: 20261218)
        var sixErrs: [Double] = []
        var nineErrs: [Double] = []
        for trial in 0..<400 {
            let s: [[Double]] = (0..<3).map { i in
                (0..<3).map { j in i == j ? 1 + rng.gauss() * 0.004 : rng.gauss() * 0.01 }
            }
            let o = (0..<3).map { _ in rng.gauss() * 15 * mg }
            func noisy(_ v: [Double]) -> [Double] { v.map { $0 + rng.gauss() * 0.05 * mg } }
            var faces: [Face: [Double]] = [:]
            for f in Face.allCases {
                let t = rng.uniform() * 10 * .pi / 180, az = rng.uniform() * 2 * .pi
                var u = [0.0, 0.0, 0.0]
                u[f.axis] = (f.up ? 1 : -1) * cos(t)
                u[(f.axis + 1) % 3] = sin(t) * cos(az)
                u[(f.axis + 2) % 3] = sin(t) * sin(az)
                faces[f] = noisy(board(u, offset: o, s: s))
            }
            var poses: [Pose: [Double]] = [:]
            for p in Pose.allCases {
                let u = posed(p, inPlaneDeg: 27 + rng.uniform() * 36, levelDeg: -9.5 + rng.uniform() * 19)
                poses[p] = noisy(board(u, offset: o, s: s))
            }
            let six = try XCTUnwrap(AccelSixFace.solve(faces))
            let nine = try XCTUnwrap(AccelSixFace.solve(faces, poses: poses))
            XCTAssertTrue(nine.converged, "trial \(trial)")
            for i in 0..<3 {
                sixErrs.append(abs(six.offset[i] - o[i]) / mg)
                nineErrs.append(abs(nine.offset[i] - o[i]) / mg)
            }
        }
        func p95(_ v: [Double]) -> Double { v.sorted()[Int(Double(v.count) * 0.95)] }
        XCTAssertGreaterThan(p95(sixErrs), 1.0, "six faces' p95 \(p95(sixErrs)) mg")
        XCTAssertLessThan(p95(nineErrs), 0.15, "nine windows' p95 \(p95(nineErrs)) mg")
        XCTAssertLessThan(nineErrs.max()!, 0.4, "nine windows' worst \(nineErrs.max()!) mg")
    }

    /// Faces 9.3° off square, each leaning its own way (toward axis, sign),
    /// and three poses each on its target near a corner (in-plane, level,
    /// signs): a set the screen keeps window by window that the nine-window
    /// fit can barely solve. Identical in the Android and Python tests.
    private let weakLean: [String: (Int, Double)] = [
        "+X UP": (1, -1), "+X DOWN": (2, -1), "+Y UP": (2, 1), "+Y DOWN": (0, -1), "+Z UP": (0, -1), "+Z DOWN": (1, -1),
    ]
    private let weakPoses: [Pose: (Double, Double, Double, Double)] = [
        .xy: (28, 8.5, 1, -1), .xz: (62, 8.5, 1, -1), .yz: (62, 8.5, 1, 1),
    ]

    private func weakFaces() -> [Face: [Double]] {
        var out: [Face: [Double]] = [:]
        for f in Face.allCases {
            let (k, lean) = weakLean[f.name]!
            let t = 9.3 * .pi / 180
            var u = [0.0, 0.0, 0.0]
            u[f.axis] = (f.up ? 1 : -1) * cos(t)
            u[k] = lean * sin(t)
            out[f] = board(u, offset: [0, 0, 0], s: sCross)
        }
        return out
    }

    private func weakPose(_ p: Pose) -> [Double] {
        let (t, l, sa, sb) = weakPoses[p]!
        return board(posed(p, inPlaneDeg: t, levelDeg: l, signA: sa, signB: sb), offset: [0, 0, 0], s: sCross)
    }

    /// At 0.2 mg per window this set's nine-window offset is off by 3.9 mg
    /// rms (17 mg at worst), the six faces' by 0.28 mg: gain 36, so the six
    /// faces' fit stands and X–Z is the pose to measure again.
    func testThreePosesThatCannotSeparateTheCrossTalkLeaveTheSixFacesFit() throws {
        let faces = weakFaces()
        for (f, m) in faces { guard case .on = AccelSixFace.classify(m) else { return XCTFail("\(f.name)") } }
        var poses: [Pose: [Double]] = [:]
        for p in Pose.allCases {
            poses[p] = weakPose(p)
            guard case .onPose(let r) = AccelSixFace.classify(poses[p]!), r.pose == p else {
                return XCTFail("\(p.name) on target")
            }
        }
        let six = try XCTUnwrap(AccelSixFace.solve(faces))
        let w = try XCTUnwrap(AccelSixFace.poseGain(faces, poses: poses, offset: six.offset))
        XCTAssertEqual(w.gain, 36, accuracy: 1)
        XCTAssertEqual(w.redo, .xz)
        let s = try XCTUnwrap(AccelSixFace.solve(faces, poses: poses))
        XCTAssertFalse(s.withPoses)
        XCTAssertEqual(s.offset, six.offset)
        XCTAssertEqual(s.redoPose, .xz)
        XCTAssertTrue(s.canSave)
        XCTAssertEqual(s.solvedText, "All six faces are solved together. The three poses would leave the offset "
                       + "36× noisier than the six faces alone, so they are not used.")
        XCTAssertEqual(s.redoPoseText, "Together these poses would leave the offset 36× noisier than the six "
                       + "faces alone (at most 10×), so the six faces' fit stands. Measure X–Z 45° again, nearer "
                       + "45° and level.")
        // X–Z measured again, square on its +X -Z diagonal: the nine windows.
        poses[.xz] = board(posed(.xz, signB: -1), offset: [0, 0, 0], s: sCross)
        let nine = try XCTUnwrap(AccelSixFace.solve(faces, poses: poses))
        XCTAssertTrue(nine.withPoses)
        XCTAssertNil(nine.redoPose)
        XCTAssertNil(nine.redoPoseText)
        XCTAssertLessThan(try XCTUnwrap(nine.poseGain), 2.5)
        for i in 0..<3 { XCTAssertEqual(nine.offset[i], 0, accuracy: 0.01 * mg) }
        // Square faces and halfway poses: the six faces' own noise, one.
        var square: [Face: [Double]] = [:]
        for f in Face.allCases {
            var m: [Double] = [0, 0, 0]
            m[f.axis] = f.up ? g : -g
            square[f] = m
        }
        var halfway: [Pose: [Double]] = [:]
        for p in Pose.allCases { halfway[p] = posed(p).map { $0 * g } }
        XCTAssertEqual(try XCTUnwrap(AccelSixFace.poseGain(square, poses: halfway, offset: [0, 0, 0])).gain,
                       1, accuracy: 1e-9)
    }

    // MARK: - The flow

    @discardableResult
    private func measure(_ flow: inout AccelCalFlow, _ mean: [Double]) -> AccelCalFlow.Command? {
        XCTAssertEqual(flow.measure(), .measureFace)
        XCTAssertNil(flow.take(.face(.measuring, mean: [0, 0, 0], n: 0)))
        return flow.take(.face(.done, mean: mean))
    }

    func testPosesAfterTheSaveAskBeforeLeavingUntilTheirSave() throws {
        let o = [30.0, -46.0, 12.0].map { $0 * mg }
        var flow = AccelCalFlow()
        for (_, m) in leaningFaces(offset: o, s: sCross, lean: 0.7) {
            if let c = measure(&flow, m), case .apply(let sent) = c {
                XCTAssertEqual(flow.take(.stored(sent)), .read)
                XCTAssertNil(flow.take(.stored(sent)))
            }
        }
        XCTAssertFalse(flow.leaveLoses, "the six faces saved")
        XCTAssertNil(measure(&flow, board(posed(.xy), offset: o, s: sCross)))
        XCTAssertTrue(flow.leaveLoses, "a pose since the save")
        XCTAssertEqual(flow.leaveText, "Your last save stays on the flight computer. What you measured after it "
                       + "is not saved, and leaving drops it.")
        XCTAssertNil(measure(&flow, board(posed(.xz), offset: o, s: sCross)))
        let next = measure(&flow, board(posed(.yz), offset: o, s: sCross))
        guard case .apply(let sent)? = next else { return XCTFail("the third pose saves") }
        XCTAssertTrue(flow.leaveLoses, "until its read-back")
        XCTAssertEqual(flow.take(.stored(sent)), .read)
        XCTAssertNil(flow.take(.stored(sent)))
        XCTAssertFalse(flow.leaveLoses, "the nine windows saved")
    }

    func testTheThirdPoseSavesTheNineWindowsOffset() throws {
        let o = [30.0, -46.0, 12.0].map { $0 * mg }
        var flow = AccelCalFlow()
        for (_, m) in leaningFaces(offset: o, s: sCross, lean: 0.7) {
            if let c = measure(&flow, m), case .apply(let sent) = c {
                // The sixth face's save: the six faces' fit. Answer it.
                XCTAssertEqual(flow.take(.stored(sent)), .read)
                XCTAssertNil(flow.take(.stored(sent)))
            }
        }
        XCTAssertFalse(try XCTUnwrap(flow.captures.solution).withPoses)
        XCTAssertNil(measure(&flow, board(posed(.xy), offset: o, s: sCross)), "one pose: nothing to save")
        let line = try XCTUnwrap(flow.lastFace?.text)
        XCTAssertTrue(line.hasPrefix("X–Y 45°: +X ") && line.hasSuffix("off level"), line)
        XCTAssertTrue(flow.lastFace?.isAccepted == true)
        XCTAssertNil(measure(&flow, board(posed(.xz), offset: o, s: sCross)), "two poses: nothing to save")
        // A pose short of its target is reported, not kept.
        XCTAssertNil(measure(&flow, board(posed(.yz, levelDeg: 16), offset: o, s: sCross)))
        XCTAssertNil(flow.captures.poses[.yz])
        XCTAssertEqual(flow.lastFace?.isAccepted, false)
        let next = measure(&flow, board(posed(.yz), offset: o, s: sCross))
        let s = try XCTUnwrap(flow.captures.solution)
        XCTAssertTrue(s.withPoses)
        XCTAssertEqual(next, .apply(s.payload), "the third pose sends the save by itself")
        for i in 0..<3 { XCTAssertEqual(s.offset[i], o[i], accuracy: 0.01 * mg) }
        // Measured again: replaced, and saved again.
        XCTAssertEqual(flow.take(.stored(s.payload)), .read)
        XCTAssertNil(flow.take(.stored(s.payload)))
        XCTAssertNotNil(measure(&flow, board(posed(.yz, inPlaneDeg: 40), offset: o, s: sCross)))
        XCTAssertTrue(flow.lastFace?.replaced == true)
    }

    func testAWeakThirdPoseSavesTheSixFacesFitAndNamesThePoseToMeasureAgain() throws {
        var flow = AccelCalFlow()
        for (_, m) in weakFaces() {
            if let c = measure(&flow, m), case .apply(let sent) = c {
                XCTAssertEqual(flow.take(.stored(sent)), .read)
                XCTAssertNil(flow.take(.stored(sent)))
            }
        }
        XCTAssertTrue(flow.posesOpen)
        let six = try XCTUnwrap(flow.captures.solution)
        XCTAssertNil(measure(&flow, weakPose(.xy)))
        XCTAssertNil(measure(&flow, weakPose(.xz)))
        let next = measure(&flow, weakPose(.yz))
        XCTAssertEqual(next, .apply(six.payload), "the third pose saves: the six faces' fit")
        let s = try XCTUnwrap(flow.captures.solution)
        XCTAssertEqual(s.redoPose, .xz)
        XCTAssertEqual(flow.take(.stored(six.payload)), .read)
        XCTAssertNil(flow.take(.stored(six.payload)))
        XCTAssertFalse(flow.leaveLoses, "saved: nothing to lose")
        // X–Z again, square: replaced, and the nine windows saved.
        let again = measure(&flow, board(posed(.xz, signB: -1), offset: [0, 0, 0], s: sCross))
        XCTAssertTrue(flow.lastFace?.replaced == true)
        let nine = try XCTUnwrap(flow.captures.solution)
        XCTAssertTrue(nine.withPoses)
        XCTAssertEqual(again, .apply(nine.payload))
    }

    func testThePosesOpenOnceTheSixFacesSaveIsReadBack() throws {
        let o = [30.0, -46.0, 12.0].map { $0 * mg }
        var flow = AccelCalFlow()
        // Before the six faces: a pose window is that face, askew, and not kept.
        XCTAssertNil(measure(&flow, board(posed(.xy), offset: o, s: sCross)))
        XCTAssertTrue(flow.captures.poses.isEmpty)
        guard case .tilted? = flow.lastFace?.verdict else { return XCTFail("a face askew") }
        XCTAssertFalse(flow.posesOpen)
        var sent: [Float]?
        for (_, m) in leaningFaces(offset: o, s: sCross, lean: 0.7) {
            if let c = measure(&flow, m), case .apply(let p) = c { sent = p }
        }
        let payload = try XCTUnwrap(sent, "the sixth face saves")
        XCTAssertTrue(flow.captures.isComplete)
        XCTAssertFalse(flow.posesOpen, "not until the save is read back")
        XCTAssertEqual(flow.take(.stored(payload)), .read)
        XCTAssertNil(flow.take(.stored(payload)))
        XCTAssertTrue(flow.posesOpen)
        XCTAssertNil(measure(&flow, board(posed(.xy, signA: -1), offset: o, s: sCross)))
        XCTAssertEqual(flow.captures.poses.count, 1, "the -X +Y diagonal is the X–Y pose")
        flow.startOver()
        XCTAssertTrue(flow.captures.poses.isEmpty)
        XCTAssertFalse(flow.posesOpen, "Start Over closes them again")
    }

    func testATappedPoseRowShowsItsPlacement() {
        var flow = AccelCalFlow()
        flow.showPlacement(Face.allCases[0])
        flow.showPlacement(Pose.xz)
        XCTAssertNil(flow.placementFace)
        XCTAssertEqual(flow.placementPose?.placementText,
                       "To measure X–Z 45°: lay it flat, either side up, then raise either end about 45°.")
        _ = flow.measure()
        XCTAssertNil(flow.placementPose)
    }

    // MARK: - The words

    func testThePosesWords() {
        XCTAssertEqual(Pose.allCases.map(\.name), ["X–Y 45°", "X–Z 45°", "Y–Z 45°"])
        XCTAssertEqual(Pose.allCases.map(\.howTo),
                       ["On a side, one end raised 45°", "Flat, one end raised 45°", "Flat, one side raised 45°"])
        XCTAssertEqual(Pose.xy.placementText,
                       "To measure X–Y 45°: stand it on its left or right side, then raise either end about 45°.")
        XCTAssertEqual(Pose.yz.placementText,
                       "To measure Y–Z 45°: lay it flat, either side up, then raise either side about 45°.")
        XCTAssertEqual(Pose.allCases.map(\.pictureText),
                       ["The Beetle on its side, its SMA end raised 45° from the table.",
                        "The Beetle flat, front up, its SMA end raised 45° from the table.",
                        "The Beetle flat, front up, its left side raised 45° from the table."])
        let on = AccelSixFace.PoseReading(pose: .xy, upDeg: [43.2, 46.1, -1.6], offDeg: 2.3)
        let low = AccelSixFace.PoseReading(pose: .xy, upDeg: [72.0, -15.4, 3.0], offDeg: 28)
        let leaning = AccelSixFace.PoseReading(pose: .yz, upDeg: [-14.0, 40.0, -44.0], offDeg: 14)
        XCTAssertEqual(AccelSixFace.LiveFace.onPose(on).text, "On now: X–Y 45° — +X 43° up, +Y 46° up, Z 2° off level")
        XCTAssertEqual(AccelSixFace.LiveFace.nearPose(low).text,
                       "Not yet X–Y 45°: +X 72° up, -Y 15° up, Z 3° off level — raise -Y")
        XCTAssertEqual(AccelSixFace.LiveFace.nearPose(leaning).text,
                       "Not yet Y–Z 45°: +Y 40° up, -Z 44° up, X 14° off level — bring X level")
        XCTAssertEqual(AccelSixFace.LiveFace.nearPose(low).gaugeText, "Near X–Y 45° (+X -Y): raise -Y")
        XCTAssertEqual(AccelSixFace.LiveFace.moving.gaugeText, "Hold it still")
        XCTAssertEqual(on.capturedText, "+X +Y, 43° and 46° up")
        let off = AccelCalFlow.FaceReport(verdict: .poseOff(low), frame: nil, replaced: false)
        XCTAssertEqual(off.text, "X–Y 45° not kept: +X 72° up, -Y 15° up, Z 3° off level — raise -Y and measure again")
        XCTAssertEqual(AccelCalFlow.FaceReport(verdict: .poseAccepted(on), frame: nil, replaced: true).text,
                       "X–Y 45°: +X 43° up, +Y 46° up, Z 2° off level — replaced the earlier one")

        let s = AccelSixFace.Solution(offset: [0.0412, -0.0273, 0.0156], scale: [1.002, 0.997, 1.0],
                                      converged: true, iterations: 3)
        XCTAssertEqual(s.solvedText, "All six faces are solved together. Cross-talk between the axes can still "
                       + "leave about 1 mg in the offset; the three 45° poses take it out.")
        XCTAssertNil(s.posesMovedText)
        let nine = AccelSixFace.Solution(offset: s.offset, scale: s.scale, converged: true, iterations: 3,
                                         cross: [0.0042, -0.0010, 0.0031],
                                         sixFaceOffset: [0.0412 - 0.00598, -0.0273 + 0.01177, 0.0156])
        XCTAssertEqual(nine.solvedText, "All nine windows are solved together, the axes' cross-talk included: "
                       + "X–Y +0.42 %, X–Z -0.10 %, Y–Z +0.31 %.")
        XCTAssertEqual(nine.posesMovedText,
                       "The poses moved the offset by X +0.61 mg, Y -1.20 mg, Z +0.00 mg from the six faces alone.")
    }
}

/// A small seeded generator: the same boards on every run.
private struct PoseRandom {
    var state: UInt64
    init(seed: UInt64) { state = seed }
    mutating func next() -> UInt64 {
        state &+= 0x9E3779B97F4A7C15
        var z = state
        z = (z ^ (z >> 30)) &* 0xBF58476D1CE4E5B9
        z = (z ^ (z >> 27)) &* 0x94D049BB133111EB
        return z ^ (z >> 31)
    }
    mutating func uniform() -> Double { Double(next() >> 11) / Double(1 << 53) }
    mutating func gauss() -> Double {
        let u1 = max(uniform(), 1e-300), u2 = uniform()
        return (-2 * log(u1)).squareRoot() * cos(2 * .pi * u2)
    }
}
