import AVFoundation
import Combine
import SwiftUI
import XCTest
@testable import TinkerRocketApp

/// Closing the pyro test page, or anything else that releases a main-actor
/// class, must not abort the process.
///
/// swiftlang/swift#87316: on iOS 26.2 and older, releasing a main-actor class
/// that is not an NSObject aborts with "pointer being freed was not allocated"
/// if a task-local value is bound on the main thread. XCTest binds one around
/// every test, so here it hits every such class without a `nonisolated deinit`.
/// Only a run on 26.2, which CI does, can fail.
@MainActor
final class ScreenCloseTests: XCTestCase {

    private var window: UIWindow?

    override func tearDown() async throws {
        window?.isHidden = true
        window?.rootViewController = nil
        window = nil
    }

    // MARK: - The pyro test page

    /// Which channel's page is up, nil for none.
    private final class Opened: ObservableObject {
        @Published var channel: Int?
    }

    private struct Channel: Identifiable { let id: Int }

    /// Opens the page the way Settings and the dashboard do: a full-screen
    /// cover on a view that observes the device.
    private struct Opener: View {
        @ObservedObject var device: BLEDevice
        @ObservedObject var opened: Opened

        var body: some View {
            Text(device.telemetry.state)
                .fullScreenCover(item: Binding<Channel?>(
                    get: { opened.channel.map(Channel.init) },
                    set: { opened.channel = $0?.id }
                )) { channel in
                    PyroTestView(device: device, target: PyroTestTarget(channel: channel.id, rocket: "Atlas", boardID: nil,
                                                                        setting: PyroTestText.unknown))
                }
        }
    }

    func testThePyroTestPageOpensAndCloses() async throws {
        let device = BLEDevice(peripheral: nil, name: "TR-R-Test")
        device.isConnected = true
        device.parseTelemetryData(#"{"st":"READY"}"#.data(using: .utf8)!)
        let opened = Opened()
        let root = try host(Opener(device: device, opened: opened))

        opened.channel = 1
        await wait(for: "the page to open") { root.presentedViewController?.isBeingPresented == false }
        // The page's own camera session, held by the page's objects: once it
        // is gone, so are they.
        weak var session: AVCaptureSession?
        session = previewLayer(in: root.presentedViewController?.view.layer)?.session
        XCTAssertNotNil(session, "the page shows no camera preview")

        opened.channel = nil
        await wait(for: "the page to close") { root.presentedViewController == nil }
        await wait(for: "the page to be released") { session == nil }
    }

    // MARK: - The other classes that abort, each released without its screen

    func testTheDriftCast3DCoordinatorIsReleased() { release(Trajectory3DView.Coordinator()) }

    func testTheFlightLog3DCoordinatorIsReleased() { release(FlightScene3DView.Coordinator()) }

    func testTheDemoRocketDriverIsReleased() { release(VirtualRocketDriver()) }

    // MARK: - Helpers

    private func release(_ make: @autoclosure () -> AnyObject) {
        weak var left: AnyObject?
        autoreleasepool {
            let object = make()
            left = object
        }
        XCTAssertNil(left, "something still holds it")
    }

    private func host<V: View>(_ view: V) throws -> UIViewController {
        let scenes = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }
        let controller = UIHostingController(rootView: view)
        let w = UIWindow(windowScene: try XCTUnwrap(scenes.first))
        w.rootViewController = controller
        w.makeKeyAndVisible()
        window = w
        return controller
    }

    private func previewLayer(in layer: CALayer?) -> AVCaptureVideoPreviewLayer? {
        guard let layer else { return nil }
        if let preview = layer as? AVCaptureVideoPreviewLayer { return preview }
        return (layer.sublayers ?? []).lazy.compactMap { self.previewLayer(in: $0) }.first
    }

    private func wait(for what: String, _ done: () -> Bool) async {
        let deadline = Date().addingTimeInterval(15)
        while !done(), Date() < deadline {
            try? await Task.sleep(nanoseconds: 50_000_000)
        }
        XCTAssertTrue(done(), "timed out waiting for \(what)")
    }
}
