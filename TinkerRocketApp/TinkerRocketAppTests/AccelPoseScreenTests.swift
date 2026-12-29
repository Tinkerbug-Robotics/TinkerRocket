//
//  AccelPoseScreenTests.swift
//  TinkerRocketAppTests
//
//  The six-face screen with its three 45° poses, rendered page by page to
//  PNGs for review (only with TR_SCREENSHOT_DIR set; xcodebuild:
//  TEST_RUNNER_TR_SCREENSHOT_DIR=...). The host answers each ready-<tag>
//  file with `simctl io screenshot` and a done-<tag> file, as for
//  HighGCalTests' renders.
//

import SwiftUI
import XCTest
@testable import TinkerRocketApp

final class AccelPoseScreenTests: XCTestCase {

    private typealias Face = AccelSixFace.Face
    private typealias Pose = AccelSixFace.Pose
    private let g = AccelSixFace.g0
    private let mg = AccelSixFace.g0 / 1000
    private let offset = [30.0, -46.0, 12.0].map { $0 * AccelSixFace.g0 / 1000 }
    private let s: [[Double]] = [
        [1.0006, 0.0090, -0.0070],
        [0.0090, 0.9991, 0.0080],
        [-0.0070, 0.0080, 1.0004],
    ]

    private func posed(_ pose: Pose, inPlaneDeg: Double = 45, levelDeg: Double = 0, signB: Double = 1) -> [Double] {
        let t = inPlaneDeg * .pi / 180, l = levelDeg * .pi / 180
        var u = [0.0, 0.0, 0.0]
        u[pose.a] = cos(t) * cos(l)
        u[pose.b] = signB * sin(t) * cos(l)
        u[pose.level] = sin(l)
        return u
    }

    private func board(_ u: [Double]) -> [Double] {
        (0..<3).map { (i: Int) -> Double in
            let row: [Double] = s[i]
            let x: Double = row[0] * u[0]
            let y: Double = row[1] * u[1]
            let z: Double = row[2] * u[2]
            let exact: Double = offset[i] + g * (x + y + z)
            return Double(Float(exact))
        }
    }

    /// Six faces 3-6° off square, each leaning toward the next axis.
    private var faces: [[Double]] {
        let tilts: [Double] = [6.4, 3.5, 4.8, 3.2, 2.6, 6.3]
        return Face.allCases.enumerated().map { n, f in
            let t = tilts[n] * .pi / 180
            var u = [0.0, 0.0, 0.0]
            u[f.axis] = (f.up ? 1 : -1) * cos(t)
            u[(f.axis + 1) % 3] = sin(t)
            return board(u)
        }
    }

    @MainActor
    private func render(_ name: String, poses: [(Pose, Double, Double)], live: [Double], imo: Int?,
                        quat: [Double]? = nil, faceCount: Int = 6, windows: [[Double]]? = nil) async throws {
        guard let dir = ProcessInfo.processInfo.environment["TR_SCREENSHOT_DIR"] else {
            throw XCTSkip("set TR_SCREENSHOT_DIR to render the screen")
        }
        var flow = AccelCalFlow()
        var stored: [Float]?
        func window(_ mean: [Double]) {
            _ = flow.measure()
            _ = flow.take(.face(.measuring, mean: [0, 0, 0], n: 0))
            if case .apply(let sent)? = flow.take(.face(.done, mean: mean)) {
                _ = flow.take(.stored(sent))
                _ = flow.take(.stored(sent))
                stored = sent
            }
        }
        if let ws = windows {
            for m in ws { window(m) }
        } else {
            for m in faces.prefix(faceCount) { window(m) }
            for (p, inPlane, level) in poses { window(board(posed(p, inPlaneDeg: inPlane, levelDeg: level))) }
        }
        let shown = AccelCalStatus.stored(stored ?? [0.0412, -0.0273, 0.0156])
        let device = BLEDevice(peripheral: nil, name: "RC V9")
        device.isConnected = true
        var json = String(format: #"{"st":"READY","fs":16,"lx":%.3f,"ly":%.3f,"lz":%.3f"#, live[0], live[1], live[2])
        json += imo.map { #","imo":\#($0)}"# } ?? "}"
        if imo == nil {
            // The rocket's own link: no imo; its imu_orient says auto-exact.
            device.imuOrientationMode = .autoExact
            device.imuOrientationCode = 0
            device.imuOrientationQuat = quat
        }
        device.parseTelemetryData(json.data(using: .utf8))
        device.handleFileOpsFrame(shown.wireFrame)
        let defaults = UserDefaults(suiteName: "PoseScreen")!
        defaults.removePersistentDomain(forName: "PoseScreen")
        let store = RocketProfileStore(directory: FileManager.default.temporaryDirectory
                                        .appendingPathComponent("posescreen-\(UUID())"), defaults: defaults)
        let view = NavigationView { AccelCalibrationView(device: device, initialFlow: flow) }
            .navigationViewStyle(.stack)
            .environmentObject(store)
        let scene = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first
        let w = scene.map { UIWindow(windowScene: $0) } ?? UIWindow()
        w.frame = scene?.coordinateSpace.bounds ?? CGRect(x: 0, y: 0, width: 402, height: 874)
        w.rootViewController = UIHostingController(rootView: view)
        w.makeKeyAndVisible()
        try? await Task.sleep(nanoseconds: 1_500_000_000)
        device.handleFileOpsFrame(shown.wireFrame)
        device.parseTelemetryData(json.data(using: .utf8))
        try? await Task.sleep(nanoseconds: 1_000_000_000)
        func views(_ v: UIView) -> [UIView] { [v] + v.subviews.flatMap(views) }
        let form = try XCTUnwrap(views(w).compactMap { $0 as? UICollectionView }.first)
        let page = form.bounds.height - form.adjustedContentInset.top - form.adjustedContentInset.bottom - 60
        var y = -form.adjustedContentInset.top
        var n = 0
        while true {
            let bottom = form.contentSize.height + form.adjustedContentInset.bottom - form.bounds.height
            form.setContentOffset(CGPoint(x: 0, y: min(y, max(bottom, -form.adjustedContentInset.top))), animated: false)
            try? await Task.sleep(nanoseconds: 800_000_000)
            let tag = "\(name)_\(n)"
            try Data().write(to: URL(fileURLWithPath: dir).appendingPathComponent("ready-\(tag)"))
            let done = URL(fileURLWithPath: dir).appendingPathComponent("done-\(tag)")
            let deadline = Date().addingTimeInterval(20)
            while !FileManager.default.fileExists(atPath: done.path), Date() < deadline {
                try? await Task.sleep(nanoseconds: 200_000_000)
            }
            n += 1
            let end = form.contentSize.height + form.adjustedContentInset.bottom - form.bounds.height
            if y >= end || n >= 8 { break }
            y += page
        }
        w.isHidden = true
    }

    /// Once the board has the six faces' offset, the poses open with a picture
    /// of each, the page goes to them, and a tap on one says how to place the
    /// board (user, 2026-12-28).
    @MainActor
    func testThePosesOpenWithTheirPictures() async throws {
        let was = try XCTUnwrap(AccessibilityAutomation.get(), "no accessibility automation setting")
        AccessibilityAutomation.set(1)
        defer { AccessibilityAutomation.set(was) }
        var flow = AccelCalFlow()
        var sent: [Float]?
        for m in faces {
            _ = flow.measure()
            _ = flow.take(.face(.measuring, mean: [0, 0, 0], n: 0))
            if case .apply(let offset)? = flow.take(.face(.done, mean: m)) { sent = offset }
        }
        let stored = AccelCalStatus.stored(try XCTUnwrap(sent)).wireFrame
        let device = BLEDevice(peripheral: nil, name: "TR-R-Test")
        device.isConnected = true
        func says(_ json: String) { device.parseTelemetryData(json.data(using: .utf8)) }
        says(#"{"type":"fc_identity","fc_fw":"abc","fc_board":"M3","oc_board":"M3"}"#)
        says(#"{"st":"READY","fs":16}"#)
        let defaults = try XCTUnwrap(UserDefaults(suiteName: "PosePictures"))
        defaults.removePersistentDomain(forName: "PosePictures")
        let store = RocketProfileStore(directory: FileManager.default.temporaryDirectory
                                        .appendingPathComponent("posepictures-\(UUID())"), defaults: defaults)
        let scene = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first
        let w = scene.map { UIWindow(windowScene: $0) } ?? UIWindow()
        w.frame = CGRect(x: 0, y: 0, width: 390, height: 844)
        let root = UIHostingController(rootView: NavigationView { AccelCalibrationView(device: device, initialFlow: flow) }
            .navigationViewStyle(.stack)
            .environmentObject(store))
        w.rootViewController = root
        w.makeKeyAndVisible()
        defer { w.isHidden = true }
        await settle(0.5)
        let pictures = Pose.allCases.map { "\($0.name). \($0.pictureText)" }
        XCTAssertTrue(root.buttons.isDisjoint(with: pictures), "\(root.buttons)")

        // Read back, and once more: the poses open.
        device.handleFileOpsFrame(stored)
        await settle()
        device.handleFileOpsFrame(stored)
        for _ in 0..<100 where !root.buttons.isSuperset(of: pictures) { await settle(0.05) }
        XCTAssertTrue(root.buttons.isSuperset(of: pictures), "\(root.buttons)")
        await settle(0.5)
        XCTAssertTrue(w.bounds.contains(try root.element(pictures[0]).accessibilityFrame), "the page goes to them")
        try await root.tap(pictures[1])
        for _ in 0..<100 where !root.labels.contains(Pose.xz.placementText) { await settle(0.05) }
        XCTAssertTrue(root.labels.contains(Pose.xz.placementText), "\(root.labels)")
    }

    /// Manual mounting, identity (mode 2, code 0): the rocket frame is the board's.
    private let manual = 2 << 5

    @MainActor
    func testRenderAPoseOnTarget() async throws {
        try await render("ios_pose_on", poses: [(.xy, 44, 2)],
                         live: posed(.xz, inPlaneDeg: 49, levelDeg: 3).map { $0 * g }, imo: manual)
    }

    /// The user's first try (2026-12-18): +Y 49° up, -Z 41° up, X 3° off
    /// level, on the Y–Z pose's target.
    @MainActor
    func testRenderTheUsersMinusZPose() async throws {
        try await render("ios_pose_user", poses: [(.xy, 44, 2)], live: [-0.472, 7.406, -6.404], imo: manual)
    }

    /// Four faces in: no poses yet, and a board tipped between two faces
    /// reads as a face askew.
    @MainActor
    func testRenderBeforeTheSixFacesNoPoses() async throws {
        try await render("ios_pose_faces", poses: [], live: [-0.472, 7.406, -6.404], imo: manual, faceCount: 4)
    }

    @MainActor
    func testRenderAPoseShortOfItsTarget() async throws {
        try await render("ios_pose_near", poses: [(.xy, 44, 2)],
                         live: posed(.xz, inPlaneDeg: 45, levelDeg: 16).map { $0 * g }, imo: manual)
    }

    @MainActor
    func testRenderAllThreePoses() async throws {
        try await render("ios_pose_done", poses: [(.xy, 44, 2), (.xz, 49, 3), (.yz, 41, -4)],
                         live: posed(.yz, inPlaneDeg: 41, levelDeg: -4).map { $0 * g }, imo: manual)
    }

    /// AccelPoseTests' weak set (no offset): three poses the nine-window fit
    /// can barely solve, so the six faces' fit stands and X–Z is named.
    @MainActor
    func testRenderThreePosesTheFitCannotUse() async throws {
        func unit(_ u: [Double]) -> [Double] {
            var out: [Double] = [0, 0, 0]
            for i in 0..<3 {
                let row: [Double] = s[i]
                let x: Double = row[0] * u[0]
                let y: Double = row[1] * u[1]
                let z: Double = row[2] * u[2]
                out[i] = Double(Float(g * (x + y + z)))
            }
            return out
        }
        let lean: [(Int, Double)] = [(1, -1), (2, -1), (2, 1), (0, -1), (0, -1), (1, -1)]
        let t = 9.3 * .pi / 180
        var ws: [[Double]] = Face.allCases.enumerated().map { n, f in
            var u = [0.0, 0.0, 0.0]
            u[f.axis] = (f.up ? 1 : -1) * cos(t)
            u[lean[n].0] = lean[n].1 * sin(t)
            return unit(u)
        }
        let spec: [(Pose, Double, Double, Double, Double)] = [
            (.xy, 28, 8.5, 1, -1), (.xz, 62, 8.5, 1, -1), (.yz, 62, 8.5, 1, 1),
        ]
        for (p, inPlane, level, sa, sb) in spec {
            let a = inPlane * .pi / 180, l = level * .pi / 180
            var u = [0.0, 0.0, 0.0]
            u[p.a] = sa * cos(a) * cos(l)
            u[p.b] = sb * sin(a) * cos(l)
            u[p.level] = sin(l)
            ws.append(unit(u))
        }
        try await render("ios_pose_weak", poses: [], live: ws[8], imo: manual, windows: ws)
    }

    @MainActor
    func testRenderAutoExactWithTheRotation() async throws {
        // An out computer that sends the rotation: the board in the +X +Z
        // pose, read straight up the nose, shown with its angles.
        let u = posed(.xz, inPlaneDeg: 49, levelDeg: 3)
        let q: [Double] = [1 + u[0], 0, u[2], -u[1]]
        let w2: Double = q[0] * q[0]
        let yz2: Double = q[2] * q[2] + q[3] * q[3]
        let n: Double = (w2 + yz2).squareRoot()
        try await render("ios_pose_auto_q", poses: [(.xy, 44, 2)], live: [g, 0, 0], imo: nil, quat: q.map { $0 / n })
    }

    @MainActor
    func testRenderAutoExact() async throws {
        try await render("ios_pose_auto", poses: [(.xy, 44, 2)], live: [g, 0, 0], imo: nil)
    }
}
