import SwiftUI
import XCTest
@testable import TinkerRocketApp

/// One main deploy height (#2157 `T09-S5`): the cases both apps share
/// (tests_cpp/fixtures/app_behavior/main_deploy.json, Android PyroMainTest),
/// the store keeping to it, and the row that says so.
@MainActor
final class PyroMainTests: XCTestCase {
    private var tempDir: URL!
    private var suiteName: String!
    private var defaults: UserDefaults!
    private var window: UIWindow?

    override func setUp() async throws {
        tempDir = FileManager.default.temporaryDirectory.appendingPathComponent("PyroMain-\(UUID().uuidString)", isDirectory: true)
        suiteName = "PyroMain-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suiteName)
    }

    override func tearDown() async throws {
        window?.isHidden = true
        window?.rootViewController = nil
        window = nil
        try? FileManager.default.removeItem(at: tempDir)
        defaults.removePersistentDomain(forName: suiteName)
    }

    private func makeStore() -> RocketProfileStore { RocketProfileStore(directory: tempDir, defaults: defaults) }

    private func mainAt(_ m: Float) -> (inout RocketProfile) -> Void {
        { $0.pyro2Enabled = true; $0.pyro2TriggerMode = 1; $0.pyro2TriggerValue = m }
    }

    func testTheHighestChannelOnAltitudeIsTheMain() throws {
        let shared = try SharedCases.file("main_deploy.json")
        let cases = try XCTUnwrap(shared["main"] as? [SharedCases.Object])
        XCTAssertEqual(cases.count, 7, "the fixture lost its cases")
        for c in cases {
            let name = c["name"] as? String ?? "?"
            let ch = try XCTUnwrap(c["channels"] as? [[NSNumber]])
            var p = RocketProfile.makeDefault(name: "Atlas")
            (p.pyro1Enabled, p.pyro1TriggerMode, p.pyro1TriggerValue) = (ch[0][0].boolValue, ch[0][1].uint8Value, ch[0][2].floatValue)
            (p.pyro2Enabled, p.pyro2TriggerMode, p.pyro2TriggerValue) = (ch[1][0].boolValue, ch[1][1].uint8Value, ch[1][2].floatValue)
            (p.pyro3Enabled, p.pyro3TriggerMode, p.pyro3TriggerValue) = (ch[2][0].boolValue, ch[2][1].uint8Value, ch[2][2].floatValue)
            (p.pyro4Enabled, p.pyro4TriggerMode, p.pyro4TriggerValue) = (ch[3][0].boolValue, ch[3][1].uint8Value, ch[3][2].floatValue)
            let want = c["main"] as? SharedCases.Object
            XCTAssertEqual(p.pyroMain?.channel, (want?["channel"] as? NSNumber)?.intValue, name)
            XCTAssertEqual(p.pyroMain?.altitudeFt, (want?["ft"] as? NSNumber)?.doubleValue, name)
        }
        let from = try XCTUnwrap(shared["from"] as? SharedCases.Object)
        let channel = try XCTUnwrap(from["channel"] as? Int)
        XCTAssertEqual(PyroMain(channel: channel, altitudeM: 100).source, from["text"] as? String)
        XCTAssertEqual(RecoveryFields.footer, shared["footer"] as? String)
    }

    func testTheRocketsHeightFollowsTheChannelAndIsFreeWithoutOne() throws {
        let store = makeStore()
        let id = store.addRocket(name: "Atlas").id
        func heights() -> [Double?] { [store.rocket(id)?.mainDeployAltAglFt, store.settings(of: id)?.mainDeployAltAglFt] }
        store.updateRocket(id) { $0.mainDeployAltAglFt = 900 }
        XCTAssertEqual(heights(), [900, 900])

        store.edit(id, mainAt(152.4))
        XCTAssertEqual(heights(), [500, 500], "the channel's")
        store.updateRocket(id) { $0.mainDeployAltAglFt = 900; $0.mainRateFps = 15 }
        XCTAssertEqual(heights(), [500, 500], "not to be set beside it")
        XCTAssertEqual(store.rocket(id)?.mainRateFps, 15)

        // A board's own settings, read in, count too.
        store.moveBoard("U1", to: id)
        var read = try XCTUnwrap(store.settings(of: id))
        mainAt(182.88)(&read)
        store.take(read, changed: [.pyro], vouched: [.pyro], from: "U1")
        XCTAssertEqual(heights(), [600, 600])
        XCTAssertEqual(makeStore().rocket(id)?.mainDeployAltAglFt, 600, "on disk too")

        store.edit(id) { $0.pyro2TriggerMode = 0 }
        XCTAssertEqual(heights(), [600, 600], "what it was, and free again")
        store.updateRocket(id) { $0.mainDeployAltAglFt = 400 }
        XCTAssertEqual(heights(), [400, 400])
    }

    /// Saved before the two heights were one: the channel is what the rocket does.
    func testAnOlderRocketTakesTheChannelsHeight() throws {
        let store = makeStore()
        let id = store.addRocket(name: "Atlas").id
        store.edit(id, mainAt(152.4))
        let path = try XCTUnwrap(filesOnDisk(in: tempDir).keys.first { $0.hasPrefix("Rockets/") })
        let file = tempDir.appendingPathComponent(path)
        func height() throws -> Double? {
            let o = try JSONSerialization.jsonObject(with: Data(contentsOf: file)) as? SharedCases.Object
            return (o?["mainDeployAltAglFt"] as? NSNumber)?.doubleValue
        }
        XCTAssertEqual(try height(), 500)
        var o = try XCTUnwrap(JSONSerialization.jsonObject(with: Data(contentsOf: file)) as? SharedCases.Object)
        o["mainDeployAltAglFt"] = 700
        try JSONSerialization.data(withJSONObject: o).write(to: file)

        let opened = makeStore()
        XCTAssertEqual(opened.rocket(id)?.mainDeployAltAglFt, 500)
        XCTAssertEqual(opened.settings(of: id)?.mainDeployAltAglFt, 500)
        XCTAssertEqual(try height(), 500, "and saved")
    }

    /// The height is there to read, and says which channel has the say.
    func testTheRowIsNoField() async throws {
        let was = try XCTUnwrap(AccessibilityAutomation.get(), "no accessibility automation setting")
        AccessibilityAutomation.set(1)
        defer { AccessibilityAutomation.set(was) }
        let scene = try XCTUnwrap(UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first)
        for main in [PyroMain(channel: 2, altitudeM: 457.2), nil] {
            let controller = UIHostingController(rootView: Form {
                RecoveryFields(rocket: Rocket(name: "Atlas"), main: main) { _ in }
            })
            let w = UIWindow(windowScene: scene)
            w.frame = CGRect(x: 0, y: 0, width: 390, height: 844)
            w.rootViewController = controller
            w.makeKeyAndVisible()
            window?.isHidden = true
            window = w
            await settle(0.5)
            func fields(_ v: UIView) -> Int { (v is UITextField ? 1 : 0) + v.subviews.map(fields).reduce(0, +) }
            XCTAssertEqual(fields(controller.view), main == nil ? 4 : 3)
            let said = controller.labels.joined(separator: " | ")
            XCTAssertEqual(said.contains("From CH2, which fires at this height"), main != nil, said)
            if main != nil { XCTAssertTrue(said.contains(1500.0.formatted(.number)), said) }
        }
    }
}
