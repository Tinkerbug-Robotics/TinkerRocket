import XCTest
@testable import TinkerRocketApp

/// Regression tests for #375: the syncer used to attach only on the fleet's
/// 0→1 connection edge, so a rocket connecting after the base station (or an
/// auto-reconnect, which creates a NEW BLEDevice) silently got no settings
/// sync, and its state rendered as .idle → EmptyView (no warning at all).
/// The dashboard now re-attaches on every device-list / active-device change,
/// which requires attach() to be (a) idempotent for the same device object and
/// (b) visibly non-idle (.reading) from the moment a rocket is attached.
@MainActor
final class ActiveRocketSyncerLifecycleTests: XCTestCase {

    private var rig: BoardRig!

    override func setUp() async throws { rig = BoardRig(unitID: "BOARD1") }

    override func tearDown() async throws { rig = nil }

    private func makeRocket() -> BLEDevice {
        let d = BLEDevice(peripheral: nil, name: "TR-R-Test")
        d.isConnected = true
        return d
    }

    // MARK: - #915: the rocket keeps its own settings

    /// The headline case: the phone is holding a DIFFERENT airframe's settings
    /// and connects to a known board.  The board's own rocket must become
    /// active and nothing may be written to it: it is owed nothing.
    func testConnectMakesTheBoardsRocketActiveAndSendsNothing() {
        let mine = rig.rocket("Atlas", own: Set(ConfigGroup.allCases), delivered: true)
        let other = rig.store.addRocket(name: "Some other rocket").id
        rig.store.edit(other) { $0.pidKp = 0.99 }
        rig.store.setActive(other)

        rig.connectAndReport()

        XCTAssertEqual(rig.store.activeId, mine,
                       "the board's own rocket is the one that becomes active")
        XCTAssertEqual(rig.syncer.syncState, .synced)
        XCTAssertEqual(rig.sent, [],
                       "connecting must never write settings to the rocket (#915)")
    }

    /// A board the app has never seen waits for the user to put it in a
    /// rocket (docs/plans/rockets-and-devices.md): nothing is made behind
    /// their back, and pushing whatever happened to be active is still the
    /// failure #915 names.
    func testUnknownBoardWaitsForARocket() {
        let other = rig.store.addRocket(name: "Some other rocket").id
        rig.store.edit(other) { $0.pidKp = 0.99 }
        rig.store.setActive(other)

        rig.connectAndReport()

        XCTAssertEqual(rig.syncer.syncState, .needsRocket(nil))
        XCTAssertNil(rig.store.rocketOfBoard(rig.unitID))
        XCTAssertEqual(rig.store.rockets.count, 1, "no rocket is created for it")
        XCTAssertEqual(rig.sent, [])
        XCTAssertEqual(rig.store.settings(of: other)?.pidKp, 0.99,
                       "the untouched rocket keeps its own values")
        XCTAssertEqual(rig.store.boards(in: other), [])
        // New with one set of settings per rocket: the active rocket is the
        // connected board's, and this one has none.
        XCTAssertNil(rig.store.activeId)
        rig.disconnect()
        XCTAssertEqual(rig.store.activeId, other, "the user's own choice is back")
    }

    /// The board's values win over the rocket's when it is owed nothing, and
    /// the difference is reported rather than applied silently.
    func testDisagreementAdoptsTheRocketsValueAndSaysSo() {
        rig.rocket("Atlas", own: Set(ConfigGroup.allCases), delivered: true) { $0.cameraType = 0 }

        // #1472: only the FC's is adopted.
        rig.connectAndReport(["config_pyro": ["camt": 1, "camsrc": "fc"]])

        XCTAssertEqual(rig.store.activeProfile?.cameraType, 1, "the board's value wins")
        XCTAssertEqual(rig.syncer.syncState, .synced)
        XCTAssertEqual(rig.syncer.readGroups, [.camera])
        XCTAssertFalse(rig.syncer.isFirstRead)
        XCTAssertEqual(rig.sent, [])
    }

    // MARK: - The board flies the rocket chosen last (#915 bench regression)

    /// Bench 2026-08-25: assign a second profile to a rocket, connect to a
    /// different rocket, come back — and the selection had reverted, decided
    /// alphabetically instead of by what the user chose. A board flies in one
    /// rocket at a time: the latest choice, whatever the names. (It used to
    /// keep settings of its own in each; now Alpha no longer has the board.)
    func testTheLaterChoiceIsTheRocketTheBoardFlies() {
        let alpha = rig.rocket("Alpha")        // sorts FIRST by name
        let zulu = rig.rocket("Zulu")          // the user's later choice

        XCTAssertEqual(rig.store.rocketOfBoard("BOARD1"), zulu)
        XCTAssertEqual(rig.store.profile(boundToUnitID: "BOARD1")?.id, zulu)
        XCTAssertEqual(rig.store.boards(in: alpha), [])
    }

    /// The symptom as reported: come back to the rocket and get the one you
    /// actually chose, not the alphabetically-earlier one.
    func testReconnectBindsTheChosenProfileNotTheAlphabeticallyFirst() {
        let alpha = rig.rocket("Alpha")
        let zulu = rig.rocket("Zulu")          // chosen later, so it wins
        rig.store.setActive(alpha)             // simulate being elsewhere

        rig.connectAndReport()

        XCTAssertEqual(rig.store.activeId, zulu,
                       "the board comes back in the rocket the user put it in")
    }

    /// End-to-end through the real JSON parser, in the order the out computer
    /// actually queues the readback: config, config_pyro, config_identity,
    /// then imu_orient.  The orientation setting rides that LAST frame, so it
    /// lands after the syncer has already reconciled everything else. (These
    /// frames name no source, so the flight computer counts as answering once
    /// the board can take settings: hence the telemetry.)
    func testLateOrientationFrameIsAdoptedToo() {
        // Manual, carried over from elsewhere.
        let mine = rig.rocket("Atlas", own: Set(ConfigGroup.allCases), delivered: true) { $0.imuOrientSetting = 7 }
        rig.connect()
        rig.power(.on)

        // Values chosen to match the rocket so only orientation differs.
        rig.feed("""
            {"type":"config","sb1":0,"shz":333,"smn":1000,"smx":2000,\
            "kp":0.1200,"ki":0.0100,"kd":0.0000,"pmn":-20.0,"pmx":20.0,\
            "sen":true,"gs":true,"ac":false,"rdly":0,\
            "rcap":60.0,"kpang":2.00,"iwind":200.0,\
            "ge":false,"camt":2,"irate":0}
            """)
        rig.feed("""
            {"type":"config_pyro","p1e":false,"p1m":0,"p1v":1.0,\
            "p2e":false,"p2m":0,"p2v":100.0,"p3e":false,"p3m":0,"p3v":0.0,\
            "p4e":false,"p4m":0,"p4v":0.0}
            """)
        rig.feed("""
            {"type":"config_identity","uid":"BOARD1","un":"Atlas","nid":5,\
            "rid":1,"dt":"R","fw":"test"}
            """)

        XCTAssertEqual(rig.store.activeId, mine)
        XCTAssertEqual(rig.syncer.syncState, .synced)
        XCTAssertEqual(rig.sent, [], "the readback alone must not trigger a write")

        // The orientation frame the OC queues last.
        rig.feed("""
            {"type":"imu_orient","code":0,"mode":0,"name":"+X","set":255}
            """)

        XCTAssertEqual(rig.store.activeProfile?.imuOrientSetting, 0xFF,
                       "this rocket is on pad auto-detect and stays that way")
        XCTAssertEqual(rig.syncer.syncState, .synced)
        XCTAssertEqual(rig.syncer.readGroups, [.imuOrient])
        XCTAssertEqual(rig.sent, [])
    }

    func testAttachRocket_IsVisiblyReading_NotSilentIdle() {
        let syncer = ActiveRocketSyncer()
        syncer.attach(device: makeRocket(), store: rig.store)
        XCTAssertEqual(syncer.syncState, .reading,
                       "connected-but-unsynced must be visible (#375), not .idle/EmptyView")
    }

    func testAttachBaseStation_StaysIdle() {
        let syncer = ActiveRocketSyncer()
        let bs = BLEDevice(peripheral: nil, name: "TR-B-Test")
        syncer.attach(device: bs, store: rig.store)
        XCTAssertEqual(syncer.syncState, .idle,
                       "a base station is never sent settings")
    }

    func testReattachSameDevice_IsIdempotent() {
        // The dashboard re-attaches on every fleet.devices / activeDeviceID
        // change; a redundant call for the SAME device object must not tear
        // down subscriptions or bounce the state.
        let syncer = ActiveRocketSyncer()
        let rocket = makeRocket()
        let store = rig.store!

        syncer.attach(device: rocket, store: store)
        let stateAfterFirst = syncer.syncState
        syncer.attach(device: rocket, store: store)
        XCTAssertEqual(syncer.syncState, stateAfterFirst,
                       "same-pair re-attach must be a no-op")
    }

    func testAttachNewDeviceObject_ReattachesFresh() {
        // A reconnect creates a NEW BLEDevice — the exact #375 gap. Attaching
        // the new object must run a full re-attach (fresh .reading), not
        // be swallowed by the idempotence guard.
        let syncer = ActiveRocketSyncer()
        let store = rig.store!

        syncer.attach(device: makeRocket(), store: store)
        XCTAssertEqual(syncer.syncState, .reading)

        let reconnected = makeRocket()   // new object, same physical rocket
        syncer.attach(device: reconnected, store: store)
        XCTAssertEqual(syncer.syncState, .reading,
                       "new device object must get its own attach cycle")
    }

    func testDetach_ResetsToIdle() {
        let syncer = ActiveRocketSyncer()
        syncer.attach(device: makeRocket(), store: rig.store)
        syncer.detach()
        XCTAssertEqual(syncer.syncState, .idle)
    }

    // MARK: - Role flip after a late config_identity (renamed devices)

    func testRoleFlipToRocket_ReattachesInsteadOfStayingLatched() {
        // A rocket renamed "SUBSONIC" parses as .baseStation via the legacy
        // "BS" substring check, so the first attach idles it.  When the
        // config_identity readback corrects the type, a re-attach for the
        // SAME device object must break through the idempotence guard —
        // otherwise the settings sync stays silently dead all session (#375's
        // failure mode through a different door).
        let syncer = ActiveRocketSyncer()
        let store = rig.store!
        let device = BLEDevice(peripheral: nil, name: "SUBSONIC")
        device.isConnected = true
        device.deviceType = .baseStation   // as the name parse / a stale seed left it

        syncer.attach(device: device, store: store)
        XCTAssertEqual(syncer.syncState, .idle)

        device.deviceType = .rocket        // config_identity "dt" correction
        syncer.attach(device: device, store: store)
        XCTAssertEqual(syncer.syncState, .reading,
                       "role correction must re-run the rocket attach path")
    }

    func testRoleFlipToBaseStation_DropsRocketSubscriptions() {
        // Mirror image: a base station mis-seeded as a rocket must fall back
        // to the read-only .idle role once the readback says "B".
        let syncer = ActiveRocketSyncer()
        let store = rig.store!
        let device = makeRocket()

        syncer.attach(device: device, store: store)
        XCTAssertEqual(syncer.syncState, .reading)

        device.deviceType = .baseStation
        syncer.attach(device: device, store: store)
        XCTAssertEqual(syncer.syncState, .idle,
                       "a corrected base station must not keep a rocket sync pipeline")
    }
}
