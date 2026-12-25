import XCTest
@testable import TinkerRocketApp

/// #1472: the camera type the app shows — and reads into the rocket — must
/// be the one the FLIGHT computer will drive.  The `config` frame's `"camt"`
/// was the out computer's copy of the last cmd 33 it relayed; on the V9 bench
/// (2026-09-22) the FC was in GoPro mode while that copy said RunCam, the app
/// adopted RunCam on connect, and the next "Send all" would have switched the
/// FC.  The camera type now rides `config_pyro` with its own `"camsrc"`.
@MainActor
final class CameraReadbackProvenanceTests: XCTestCase {

    private func makeRocket() -> BLEDevice {
        let d = BLEDevice(peripheral: nil, name: "TR-R-Test")
        d.isConnected = true
        return d
    }

    private func feed(_ rocket: BLEDevice, _ json: String) { rocket.receive(json) }

    // The connect-time frames, in the order the out computer queues them.
    // Every value matches RocketProfile's defaults except the camera, so the
    // camera is the only thing adoption can change.
    private static func configFrame(camt: Int) -> String {
        #"{"type":"config","sb1":0,"shz":333,"smn":1000,"smx":2000,"kp":0.1200,"ki":0.0100,"kd":0.0000,"pmn":-20.0,"pmx":20.0,"sen":true,"gs":true,"ac":false,"rdly":0,"rcap":60.0,"kpang":2.00,"iwind":200.0,"ge":false,"camt":\#(camt),"irate":0}"#
    }
    private static func pyroFrame(camTail: String, src: String = "fc") -> String {
        #"{"type":"config_pyro","p1e":false,"p1m":0,"p1v":1.0,"p2e":false,"p2m":0,"p2v":100.0,"p3e":false,"p3m":0,"p3v":0.0,"p4e":false,"p4m":0,"p4v":0.0,"src":"\#(src)""#
            + (src == "fc" ? #","fnv":true"# : "") + camTail + "}"
    }
    private static let identityFrame =
        #"{"type":"config_identity","uid":"boardA","un":"Atlas","nid":5,"rid":1,"dt":"R","fw":"test"}"#

    // MARK: - Parsing

    func testProvenance_ParsesTheCameraSourceFromConfigPyro() {
        let rocket = makeRocket()
        feed(rocket, Self.configFrame(camt: 2))
        XCTAssertEqual(rocket.rocketConfig?.cameraSource, .configFrame,
                       "the config frame's camt says nothing about where it came from")

        feed(rocket, Self.pyroFrame(camTail: #","camt":1,"camsrc":"fc","camfnv":true"#))
        XCTAssertEqual(rocket.rocketConfig?.cameraType, 1)
        XCTAssertEqual(rocket.rocketConfig?.cameraSource, .flightComputer)

        feed(rocket, Self.pyroFrame(camTail: #","camt":2,"camsrc":"oc""#))
        XCTAssertEqual(rocket.rocketConfig?.cameraType, 2)
        XCTAssertEqual(rocket.rocketConfig?.cameraSource, .outComputerCache)
    }

    func testProvenance_AConfigRebuildKeepsTheSourcedCameraType() {
        let rocket = makeRocket()
        feed(rocket, Self.configFrame(camt: 1))
        feed(rocket, Self.pyroFrame(camTail: #","camt":1,"camsrc":"fc","camfnv":true"#))
        // A re-sent `config` frame (cmd 20) whose camt disagrees must not
        // overwrite the value config_pyro vouched for, nor its source.
        feed(rocket, Self.configFrame(camt: 2))
        XCTAssertEqual(rocket.rocketConfig?.cameraType, 1)
        XCTAssertEqual(rocket.rocketConfig?.cameraSource, .flightComputer)
    }

    func testProvenance_AnOutComputerThatPredatesTheKeyStaysUnverified() {
        let rocket = makeRocket()
        feed(rocket, Self.configFrame(camt: 2))
        feed(rocket, Self.pyroFrame(camTail: ""))   // no camt / camsrc at all
        XCTAssertEqual(rocket.rocketConfig?.cameraType, 2)
        XCTAssertEqual(rocket.rocketConfig?.cameraSource, .configFrame)
        XCTAssertTrue(rocket.rocketConfig?.unreportedGroups(on: nil).contains("Camera") ?? false)

        // A camt without a recognised source is ignored, not trusted.
        feed(rocket, Self.pyroFrame(camTail: #","camt":1,"camsrc":"xx""#))
        XCTAssertEqual(rocket.rocketConfig?.cameraType, 2)
        XCTAssertEqual(rocket.rocketConfig?.cameraSource, .configFrame)
    }

    func testProvenance_ARocketWithNoCameraClaimsNothing() {
        // The mini has no camera: its config frame carries no camt.
        let rocket = makeRocket()
        feed(rocket, #"{"type":"config","shz":333}"#)
        XCTAssertNil(rocket.rocketConfig?.cameraSource)
        XCTAssertFalse(rocket.rocketConfig?.unreportedGroups(on: nil).contains("Camera") ?? true,
                       "a board without a camera must not be told it can't verify one")
    }

    // MARK: - The precedence rule

    func testOnlyTheFlightComputersCameraTypeIsAdopted() {
        var cfg = RocketConfig()
        cfg.cameraType = 2
        for source in [CameraTypeSource.configFrame, .outComputerCache] {
            var p = RocketProfile.makeDefault(name: "x")
            p.cameraType = 1
            cfg.cameraSource = source
            XCTAssertFalse(BoardRig.read(&p, from: cfg).contains(.camera),
                           "\(source): the OC's copy is not the rocket's camera")
            XCTAssertEqual(p.cameraType, 1)
        }
        var p = RocketProfile.makeDefault(name: "x")
        p.cameraType = 1
        cfg.cameraSource = .flightComputer
        XCTAssertTrue(BoardRig.read(&p, from: cfg).contains(.camera))
        XCTAssertEqual(p.cameraType, 2, "the flight computer's own type wins")
    }

    /// (It also pinned that the camera did not hold back a second read of the
    /// report groups. There is no second read to wait for any more: every
    /// report is read as it arrives.)
    func testAnUnverifiedCameraIsNamedOnItsOwn() {
        var cfg = RocketConfig()
        cfg.cameraSource = .configFrame
        cfg.servoExtras = RocketServoExtras(
            bias2: 0, bias3: 0, bias4: 0, finMinDeg: -60, finMaxDeg: 60,
            finAzimuths: [0, 90, 180, 270], finReverseMask: 0,
            finRollReverseMask: 0)
        cfg.flightStabilizationExtras = RocketFlightStabilizationExtras(
            navGain: 3, maxAccel: 30, accelToFin: 0.5, maxFinDeg: 15,
            minSpeed: 30, coastDelayMs: 0, targetMode: 0,
            targetE: 0, targetN: 0, targetAltM: 0,
            kpPos: 0, kdVel: 0, flightStabilizationLaw: 0)
        cfg.rollWaypoints = []
        XCTAssertEqual(cfg.unreportedGroups(on: nil), ["Camera"])
        XCTAssertEqual(cfg.unreportedGroups(on: .beetle), [], "it has no camera port")
    }

    // MARK: - End to end through the syncer

    /// A board in a rocket that owns every group, GoPro set, and that is owed
    /// nothing: what the connect may read.
    private func goProRig() -> BoardRig {
        let rig = BoardRig(unitID: "boardA")
        rig.rocket("Atlas", own: Set(ConfigGroup.allCases), delivered: true) { $0.cameraType = 1 }
        rig.connect()
        return rig
    }

    /// The 2026-09-22 bench state with the fix in both boards: the FC is in
    /// GoPro mode, the OC's cache says RunCam, and the rocket says GoPro.
    /// The readback now carries the FC's type, so nothing changes.
    func testBenchState_TheProfileKeepsTheFlightComputersGoPro() {
        let rig = goProRig()
        rig.feed(Self.configFrame(camt: 1))   // the OC serves the FC's type now
        rig.feed(Self.pyroFrame(camTail: #","camt":1,"camsrc":"fc","camfnv":true"#))
        rig.feed(Self.identityFrame)

        XCTAssertEqual(rig.store.activeProfile?.cameraType, 1)
        XCTAssertFalse(rig.syncer.unreportedGroups.contains("Camera"))
        XCTAssertEqual(rig.syncer.readGroups, [])
    }

    /// The same boards with an out computer that predates #1472: its camt is
    /// the RunCam cache.  The old rule adopted it — the bug.  Now the rocket
    /// keeps GoPro and the app says it cannot verify the camera.
    func testPreFixOutComputer_ItsCachedCameraIsNotAdopted() {
        let rig = goProRig()
        rig.feed(Self.configFrame(camt: 2))
        rig.feed(Self.pyroFrame(camTail: ""))
        rig.feed(Self.identityFrame)

        XCTAssertEqual(rig.store.activeProfile?.cameraType, 1,
                       "the OC's cached RunCam must not overwrite the rocket's")
        XCTAssertTrue(rig.syncer.unreportedGroups.contains("Camera"))
        XCTAssertFalse(rig.syncer.readGroups.contains(.camera))
    }

    /// Connected with the rail off: only the OC's cache is on offer, so the
    /// rocket keeps its own.  When the rail comes up and the FC's report
    /// lands, the FC's type is adopted — and said so.
    func testRailOffAtConnect_TheFlightComputersTypeIsAdoptedWhenItArrives() {
        let rig = goProRig()
        rig.power(.off)
        rig.feed(Self.configFrame(camt: 2))
        rig.feed(Self.pyroFrame(camTail: #","camt":2,"camsrc":"oc""#, src: "oc"))
        rig.feed(Self.identityFrame)

        XCTAssertEqual(rig.store.activeProfile?.cameraType, 1)
        XCTAssertTrue(rig.syncer.unreportedGroups.contains("Camera"))

        // Rail on: the FC boots, reports RunCam, the OC re-publishes.
        rig.power(.on)
        rig.feed(Self.pyroFrame(camTail: #","camt":2,"camsrc":"fc","camfnv":true"#))

        XCTAssertEqual(rig.store.activeProfile?.cameraType, 2,
                       "the flight computer's own type is the rocket's camera")
        XCTAssertFalse(rig.syncer.unreportedGroups.contains("Camera"))
        XCTAssertEqual(rig.syncer.readGroups, [.camera])
        XCTAssertEqual(rig.syncer.syncState, .synced)
    }

    /// "Camera" can sit in unreportedGroups for good (an OC that predates
    /// "camsrc"). The fin layout / roll groups of the config report are
    /// adopted from such a rocket all the same.
    func testReportGroupsAreStillReAdopted_WhileTheCameraStaysUnverified() {
        let rig = goProRig()
        rig.feed(Self.configFrame(camt: 2))
        rig.feed(Self.pyroFrame(camTail: ""))
        rig.feed(Self.identityFrame)
        XCTAssertEqual(rig.store.activeProfile?.servoBias2, 0)

        rig.feed(#"{"type":"config_servo","sb2":40,"sb3":0,"sb4":0,"fmn":-60.00,"fmx":60.00,"faz":[0.0,90.0,180.0,270.0],"frv":0,"frrv":0}"#)
        rig.feed(#"{"type":"config_guid","gng":3.00,"gma":30.0,"gaf":0.50,"gmf":15.0,"gms":30.0,"gcd":0,"gtm":0,"gte":0.0,"gtn":0.0,"gta":0.0,"gkp":0.00,"gkd":0.00,"glw":0}"#)
        rig.feed(#"{"type":"config_roll","n":0,"wp":[]}"#)

        XCTAssertEqual(rig.store.activeProfile?.servoBias2, 40,
                       "the report groups are adopted even though the camera is unverified")
        XCTAssertEqual(rig.syncer.unreportedGroups, ["Camera"])
    }
}
