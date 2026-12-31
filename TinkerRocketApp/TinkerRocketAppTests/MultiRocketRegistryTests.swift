//
//  MultiRocketRegistryTests.swift
//  TinkerRocketAppTests
//
//  Three rockets, one base station — the registry side: next free rocket ID,
//  the "Same Board ID" badge, the board and firmware a
//  record keeps for a rocket later heard only over LoRa, and the settings a
//  relayed rocket's pyro cards and servo limits read.
//

import XCTest
@testable import TinkerRocketApp

final class MultiRocketRegistryTests: XCTestCase {

    private var suiteName: String!
    private var defaults: UserDefaults!
    private var tempDir: URL!

    override func setUpWithError() throws {
        suiteName = "MultiRocketRegistryTests-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suiteName)
        tempDir = FileManager.default.temporaryDirectory
            .appendingPathComponent("MultiRocketRegistryTests-\(UUID().uuidString)")
        try FileManager.default.createDirectory(at: tempDir, withIntermediateDirectories: true)
    }

    override func tearDownWithError() throws {
        defaults.removePersistentDomain(forName: suiteName)
        try? FileManager.default.removeItem(at: tempDir)
    }

    private func makeStore() -> KnownDeviceStore { KnownDeviceStore(defaults: defaults) }
    private func makeFleet() -> BLEFleet { BLEFleet(knownDevices: makeStore()) }

    private func addRocket(_ store: KnownDeviceStore, _ unitID: String, name: String,
                           nid: UInt8 = 7, rid: UInt8) {
        store.deviceDidReportIdentity(unitID: unitID, name: name, deviceType: .rocket,
                                      networkID: nid, rocketID: rid, pusher: nil)
    }

    // MARK: - Next free rocket ID

    func testRocketIDsInUse_otherRocketsOnTheSameNetworkOnly() {
        let store = makeStore()
        addRocket(store, "aaa", name: "Booster", rid: 1)
        addRocket(store, "bbb", name: "Dart", rid: 2)
        addRocket(store, "ccc", name: "Elsewhere", nid: 9, rid: 3)
        store.deviceDidReportIdentity(unitID: "bs1", name: "Base", deviceType: .baseStation,
                                      networkID: 7, rocketID: 0, pusher: nil)

        XCTAssertEqual(store.rocketIDsInUse(networkID: 7, excluding: "new"), [1, 2])
        XCTAssertEqual(store.rocketIDsInUse(networkID: 7, excluding: "aaa"), [2],
                       "the rocket being set up does not block its own ID")
    }

    func testRocketIDsInUse_countsAQueuedIDChange() {
        let store = makeStore()
        addRocket(store, "aaa", name: "Booster", rid: 1)
        store.setRocketID(4, for: "aaa", pusher: nil)   // offline: queued
        XCTAssertEqual(store.rocketIDsInUse(networkID: 7, excluding: "new"), [4],
                       "the target ID is the one that will collide")
    }

    func testNextFreeRocketID_lowestFromOne_includingWhatTheFleetHears() {
        let store = makeStore()
        addRocket(store, "aaa", name: "Booster", rid: 1)
        addRocket(store, "bbb", name: "Dart", rid: 3)
        XCTAssertEqual(store.nextFreeRocketID(networkID: 7, excluding: "new"), 2)
        XCTAssertEqual(store.nextFreeRocketID(networkID: 7, excluding: "new", alsoInUse: [2]), 4)
        XCTAssertEqual(store.nextFreeRocketID(networkID: 8, excluding: "new"), 1)
    }

    func testProvisioningRocketID_keepsAFreeReportedID_elseNextFree() {
        XCTAssertEqual(KnownDeviceStore.provisioningRocketID(reported: 5, taken: [1, 2]), 5)
        XCTAssertEqual(KnownDeviceStore.provisioningRocketID(reported: 1, taken: [1, 2]), 3,
                       "a factory-default ID 1 already in use must not be pre-filled")
        XCTAssertEqual(KnownDeviceStore.provisioningRocketID(reported: 0, taken: [1]), 2)
        XCTAssertEqual(KnownDeviceStore.provisioningRocketID(reported: 255, taken: []), 1)
    }

    func testFleetRocketIDsInUse_includesRocketsHeardOnlyThroughTheBaseStation() {
        let fleet = makeFleet()
        let store = fleet.knownDevices
        addRocket(store, "aaa", name: "Booster", rid: 1)

        let bs = BLEDevice(peripheral: nil, name: "TR-B-Test")
        bs.fleet = fleet
        bs.isConnected = true
        bs.networkID = 7
        fleet.devices = [bs]
        bs.parseTelemetryData(#"{"rid":3,"run":"Stranger","st":"READY"}"#.data(using: .utf8))

        XCTAssertEqual(fleet.rocketIDsInUse(networkID: 7, excludingUnitID: "new"), [1, 3],
                       "a rocket with no registry record still holds the ID it transmits under")
        XCTAssertEqual(KnownDeviceStore.provisioningRocketID(
            reported: 1, taken: fleet.rocketIDsInUse(networkID: 7, excludingUnitID: "new")), 2)
    }

    // MARK: - Badges

    func testConflicts_sameIDOnly() {
        let store = makeStore()
        addRocket(store, "aaa", name: "Booster", rid: 1)
        addRocket(store, "bbb", name: "Twin", rid: 1)
        addRocket(store, "ccc", name: "Fourth", rid: 4)     // asks for rid 1's slot: not a conflict
        addRocket(store, "ddd", name: "Dart", rid: 2)
        addRocket(store, "eee", name: "Far", nid: 9, rid: 1) // other network

        let c = store.rocketIDConflicts(for: "aaa")
        XCTAssertEqual(c.sameID.map(\.unitID), ["bbb"])
        XCTAssertTrue(store.rocketIDConflicts(for: "ccc").sameID.isEmpty,
                      "the base station gives a rocket whose slot is taken a free one")
        XCTAssertTrue(store.rocketIDConflicts(for: "ddd").sameID.isEmpty)

        let badges = DeviceManagerView.conflictBadges(c)
        XCTAssertEqual(badges.map(\.text), ["Same Board ID as Twin"])
        XCTAssertEqual(badges.map(\.severe), [true])
    }

    func testConflicts_threeRocketsOnOneToThree_haveNone() {
        let store = makeStore()
        addRocket(store, "aaa", name: "Booster", rid: 1)
        addRocket(store, "bbb", name: "Pad Rocket", rid: 2)
        addRocket(store, "ccc", name: "Dart", rid: 3)
        for id in ["aaa", "bbb", "ccc"] {
            XCTAssertTrue(DeviceManagerView.conflictBadges(store.rocketIDConflicts(for: id)).isEmpty)
        }
    }

    // MARK: - Board + firmware per rocket

    func testFirmwareAndBoards_recordedFromBothReadbacks_andPersisted() {
        let fleet = makeFleet()
        let rocket = BLEDevice(peripheral: nil, name: "TR-R-Test")
        rocket.fleet = fleet

        // fc_identity can arrive before config_identity names the record.
        rocket.parseTelemetryData(#"""
            {"type":"fc_identity","fc_fw":"ab12cd34-v9+20261019-1200","fc_board":"v9","oc_board":"v9"}
            """#.data(using: .utf8))
        rocket.parseTelemetryData(#"""
            {"type":"config_identity","uid":"aaa","un":"Booster","nid":7,"rid":1,"dt":"R",
             "fw":"ee4fe786-dirty-v9+20261019-1830"}
            """#.data(using: .utf8))

        let rec = fleet.knownDevices.device(for: "aaa")
        XCTAssertEqual(rec?.ocFirmware, "ee4fe786-dirty-v9+20261019-1830")
        XCTAssertEqual(rec?.fcFirmware, "ab12cd34-v9+20261019-1200")
        XCTAssertEqual(rec?.fcBoard, "v9")
        XCTAssertEqual(rec?.ocBoard, "v9")
        XCTAssertNotNil(rec?.firmwareSeen)

        // An OC that cannot reach the FC keeps the last good FC version.
        rocket.parseTelemetryData(#"{"type":"fc_identity","fc_fw":"unknown"}"#.data(using: .utf8))
        XCTAssertEqual(fleet.knownDevices.device(for: "aaa")?.fcFirmware, "ab12cd34-v9+20261019-1200")
    }

    /// Which settings a board has goes by its family: what it says itself, else
    /// what its record says. A store from an older build is converted by the
    /// stored records alone.
    func testBoardFamily_ofARecord_neverOfABaseStation() {
        let fleet = makeFleet()
        let store = fleet.knownDevices
        addRocket(store, "aaa", name: "Dart", rid: 1)
        store.deviceDidReportFlightComputer(unitID: "aaa", fcFirmware: "f204e64-m2+20261201-1000",
                                            fcBoard: nil, ocBoard: nil)
        addRocket(store, "bbb", name: "Never read", rid: 2)
        store.deviceDidReportIdentity(unitID: "bs1", name: "Base", deviceType: .baseStation, networkID: 7,
                                      rocketID: 0, firmware: "d7017c0-v10+20260827-1919", pusher: nil)
        let families: [(String, BoardFamily?)] = [("aaa", .beetle), ("bbb", nil), ("bs1", nil), ("unknown", nil)]
        for (unitID, family) in families {
            XCTAssertEqual(store.device(for: unitID)?.boardFamily, family, unitID)
            XCTAssertEqual(KnownDeviceStore.storedFamily(of: unitID, defaults: defaults), family, unitID)
        }

        // Connected, with firmware that names no board.
        let board = BLEDevice(peripheral: nil, name: "TR-R-Dart")
        board.fleet = fleet
        XCTAssertNil(board.boardFamily)
        board.parseTelemetryData(#"""
            {"type":"config_identity","uid":"aaa","un":"Dart","nid":7,"rid":1,"dt":"R","fw":"test"}
            """#.data(using: .utf8))
        XCTAssertEqual(board.boardFamily, .beetle)
    }

    func testKnownDevice_decodesARecordWrittenBeforeTheFirmwareFields() throws {
        let old = #"[{"unitID":"aaa","name":"Booster","deviceType":"R","networkID":7,"rocketID":1,"provisioned":true}]"#
        defaults.set(old.data(using: .utf8), forKey: "knownDevices.v1")
        let store = makeStore()
        let rec = try XCTUnwrap(store.device(for: "aaa"))
        XCTAssertEqual(rec.rocketID, 1)
        XCTAssertNil(rec.ocFirmware)
        XCTAssertNil(rec.fcBoard)
    }

    func testRocketLookup_byReportedIdentity_nameBreaksATie() {
        let store = makeStore()
        addRocket(store, "aaa", name: "Booster", rid: 1)
        addRocket(store, "bbb", name: "Twin", rid: 1)
        addRocket(store, "ccc", name: "Dart", rid: 3)

        XCTAssertEqual(store.rocket(networkID: 7, rocketID: 3)?.unitID, "ccc")
        XCTAssertNil(store.rocket(networkID: 7, rocketID: 1), "two claimants and no name: no guess")
        XCTAssertEqual(store.rocket(networkID: 7, rocketID: 1, name: "Twin")?.unitID, "bbb")
        XCTAssertNil(store.rocket(networkID: 7, rocketID: 2))
        XCTAssertNil(store.rocket(networkID: 9, rocketID: 3))
    }

    /// A base station that relays the board's hardware ID ("rui") is believed
    /// before the board ID and the name.
    func testRocketLookup_theRelayedHardwareIDComesFirst() {
        let store = makeStore()
        // Two boards set up with Skip: one name, one board ID.
        addRocket(store, "aaaa1111", name: "TinkerRocket", rid: 1)
        addRocket(store, "bbbb2222", name: "TinkerRocket", rid: 1)
        addRocket(store, "cccc3333", name: "Dart", rid: 3)
        store.deviceDidReportIdentity(unitID: "base0001", name: "Base", deviceType: .baseStation,
                                      networkID: 7, rocketID: 0, pusher: nil)

        // An ID: that board, where the name could never pick.
        XCTAssertNil(store.rocket(networkID: 7, rocketID: 1, name: "TinkerRocket"))
        XCTAssertEqual(store.rocket(networkID: 7, rocketID: 1, name: "TinkerRocket",
                                    relayedID: "bbbb2222")?.unitID, "bbbb2222")
        XCTAssertEqual(store.rocket(networkID: 7, rocketID: 1, name: "TinkerRocket",
                                    relayedID: "aaaa1111")?.unitID, "aaaa1111")
        // Whatever board ID, network or name My Devices last read from it: a
        // board renumbered from another phone is still that board.
        XCTAssertEqual(store.rocket(networkID: 7, rocketID: 5, name: "Renamed",
                                    relayedID: "cccc3333")?.unitID, "cccc3333")
        XCTAssertEqual(store.rocket(networkID: 9, rocketID: 3, relayedID: "cccc3333")?.unitID,
                       "cccc3333")
        // A board My Devices does not have is nobody's here: never the board
        // that happens to be on the ID, and never a base station.
        XCTAssertNil(store.rocket(networkID: 7, rocketID: 3, name: "Dart", relayedID: "dddd4444"))
        XCTAssertNil(store.rocket(networkID: 7, rocketID: 3, name: "Dart", relayedID: "base0001"))

        // "": it cannot say right now.  The one board on the ID is still
        // it; with two, nothing is, and the name is not asked.
        XCTAssertEqual(store.rocket(networkID: 7, rocketID: 3, name: "Other",
                                    relayedID: "")?.unitID, "cccc3333")
        addRocket(store, "aaaa1111", name: "Atlas FC", rid: 1)
        addRocket(store, "bbbb2222", name: "Zeus FC", rid: 1)
        XCTAssertNil(store.rocket(networkID: 7, rocketID: 1, name: "Zeus FC", relayedID: ""),
                     "after a swap the relayed name is still the last board's")
        // None sent (an older base station or board): the name, as before.
        XCTAssertEqual(store.rocket(networkID: 7, rocketID: 1, name: "Zeus FC")?.unitID, "bbbb2222")
        XCTAssertEqual(store.rocket(networkID: 7, rocketID: 1, name: "Zeus FC",
                                    relayedID: nil)?.unitID, "bbbb2222")

        // While two boards in range seem to share the ID both take turns in
        // it: neither of two, and always the one, whoever is named.
        for relayed in [nil, "", "aaaa1111", "bbbb2222", "dddd4444"] {
            XCTAssertNil(store.rocket(networkID: 7, rocketID: 1, name: "Zeus FC", relayedID: relayed, shared: true))
            XCTAssertEqual(store.rocket(networkID: 7, rocketID: 3, name: "Zeus FC", relayedID: relayed,
                                        shared: true)?.unitID, "cccc3333")
        }
    }

    /// What the screens call a board heard through a base station.
    func testHeardName_isTheRecordsUntilTheBoardHasSentOne() {
        let store = makeStore()
        func name(_ id: UInt8, _ sent: String?, nid: UInt8 = 7) -> String {
            store.heardName(networkID: nid, boardID: id, name: sent)
        }
        XCTAssertEqual(name(3, nil), "Board ID 3", "not in My Devices")
        addRocket(store, "aaaa0001", name: "Dart", rid: 3)
        XCTAssertEqual(name(3, nil), "Dart")
        XCTAssertEqual(name(3, ""), "Dart", "a frame without a name")
        XCTAssertEqual(name(3, "Booster"), "Booster", "renamed on another phone")
        XCTAssertEqual(name(3, nil, nid: 9), "Board ID 3", "that is another board")
        store.setName("Dart II", for: "aaaa0001", pusher: nil)
        XCTAssertEqual(name(3, nil), "Dart II", "as My Devices shows it")
        addRocket(store, "bbbb0002", name: "", rid: 4)
        XCTAssertEqual(name(4, nil), "Board 0002", "it has none")
        // Old firmware does not say what it runs on, so nothing calls it a board.
        store.deviceDidReportIdentity(unitID: "dddd0004", name: "", deviceType: .unknown, networkID: 7, rocketID: 5,
                                      pusher: nil)
        XCTAssertEqual(name(5, nil), "Board ID 5", "nor has its record one")

        // Two on one Board ID: without a name nobody knows which one it is.
        addRocket(store, "cccc0003", name: "Twin", rid: 3)
        XCTAssertEqual(name(3, nil), "Board ID 3")
        XCTAssertEqual(name(3, "Twin"), "Twin")
        XCTAssertEqual(name(3, "Dart"), "Dart")
        XCTAssertEqual(name(3, "Third"), "Third")
        // Its hardware ID says which, or that it is none of them.
        func relayed(_ id: String, shared: Bool = false) -> String {
            store.heardName(networkID: 7, boardID: 3, name: nil, relayedID: id, shared: shared)
        }
        XCTAssertEqual(relayed("cccc0003"), "Twin")
        XCTAssertEqual(relayed("ffff9999"), "Board ID 3")
        XCTAssertEqual(relayed(""), "Board ID 3")
        // Two in range on the ID take turns in it: the title does not follow.
        for id in ["cccc0003", "", "ffff9999", "aaaa0001"] {
            XCTAssertEqual(relayed(id, shared: true), "Board ID 3", id)
            XCTAssertEqual(store.heardName(networkID: 7, boardID: 4, name: nil, relayedID: id, shared: true),
                           "Board 0002", id)
        }
    }

    // MARK: - Settings per relayed rocket

    /// What a base station that follows board ID `rid` of network 7 has
    /// `profiles` say of its board's settings, once it has relayed a frame.
    private func settings(_ profiles: RocketProfileStore, _ known: KnownDeviceStore, rid: UInt8,
                          relaying keys: String = "", holding group: ConfigGroup? = nil) -> UUID? {
        let bs = BLEDevice(peripheral: nil, name: "TR-B-Test")
        bs.isConnected = true
        bs.networkID = 7
        bs.parseTelemetryData(Data(#"{"rid":\#(rid),"st":"READY"\#(keys)}"#.utf8))
        XCTAssertEqual(bs.focusRocketID, rid)
        return profiles.profile(ofBoardFollowedBy: bs, knownDevices: known, holding: group)?.id
    }

    /// What a relayed board's tiles and limits are drawn from follows the
    /// hardware ID the base station relays, and does not flip while two boards
    /// in range share the board ID.
    func testProfileLookup_followsTheRelayedHardwareID() {
        let known = makeStore()
        addRocket(known, "aaaa1111", name: "TinkerRocket", rid: 1)
        addRocket(known, "bbbb2222", name: "TinkerRocket", rid: 1)
        let profiles = RocketProfileStore(directory: tempDir, defaults: defaults)
        let atlas = profiles.addRocket(name: "Atlas").id, zeus = profiles.addRocket(name: "Zeus").id
        profiles.moveBoard("aaaa1111", to: atlas)
        profiles.moveBoard("bbbb2222", to: zeus)
        func shown(_ keys: String) -> UUID? {
            settings(profiles, known, rid: 1, relaying: #","run":"TinkerRocket""# + keys)
        }
        XCTAssertNil(shown(""), "one name on both: no guess")
        XCTAssertEqual(shown(#","rui":"aaaa1111""#), atlas)
        XCTAssertEqual(shown(#","rui":"bbbb2222""#), zeus)
        XCTAssertNil(shown(#","rui":"""#), "it cannot say right now")
        XCTAssertNil(shown(#","rui":"dddd4444""#), "not one of this phone's")

        // Shared: of two of this phone's boards neither, of one always that one.
        let shared = ["", #","rui":"""#, #","rui":"aaaa1111""#, #","rui":"bbbb2222""#, #","rui":"dddd4444""#]
            .map { $0 + #","dup":1"# }
        for keys in shared { XCTAssertNil(shown(keys), keys) }
        addRocket(known, "bbbb2222", name: "TinkerRocket", rid: 2)
        for keys in shared { XCTAssertEqual(shown(keys), atlas, keys) }
    }


    func testProfileLookup_relayedRocketGetsItsOwnBoundProfile_neverTheActiveOne() {
        let known = makeStore()
        addRocket(known, "aaa", name: "Booster", rid: 1)
        addRocket(known, "bbb", name: "Dart", rid: 2)
        addRocket(known, "ccc", name: "Unbound", rid: 3)

        let profiles = RocketProfileStore(directory: tempDir, defaults: defaults)
        let booster = profiles.addRocket(name: "Booster")
        let dart = profiles.addRocket(name: "Dart")
        let other = profiles.addRocket(name: "Last direct link")
        profiles.moveBoard("aaa", to: booster.id)
        profiles.moveBoard("bbb", to: dart.id)
        profiles.setActive(other.id)

        XCTAssertEqual(settings(profiles, known, rid: 2), dart.id)
        XCTAssertEqual(settings(profiles, known, rid: 1), booster.id)
        XCTAssertNil(settings(profiles, known, rid: 3),
                     "a board in no rocket has none — not the active one")
        XCTAssertNil(settings(profiles, known, rid: 4),
                     "a rocket never on a direct link has no record, so no settings")
    }

    /// The pyro cards and servo limits of a relayed rocket are the board's:
    /// they show the rocket's settings only when the rocket owns that group
    /// and the board is owed nothing of it.
    func testProfileLookup_forAGroupTheBoardIsKnownToHold() {
        let known = makeStore()
        addRocket(known, "aaa", name: "Booster", rid: 1)
        let profiles = RocketProfileStore(directory: tempDir, defaults: defaults)
        let booster = profiles.addRocket(name: "Booster").id
        profiles.edit(booster, own: [.pyro]) { _ in }
        profiles.moveBoard("aaa", to: booster)
        func shown(_ group: ConfigGroup) -> UUID? {
            settings(profiles, known, rid: 1, holding: group)
        }

        XCTAssertNil(shown(.pyro), "the board has yet to be sent it")
        XCTAssertNil(shown(.servo), "nobody chose the rocket's")
        profiles.delivered([.pyro], to: "aaa")
        XCTAssertEqual(shown(.pyro), booster)
        profiles.edit(booster) { $0.pyro1Enabled = true }
        XCTAssertNil(shown(.pyro), "changed while the board was away")
    }

    /// (Two records could name one board while each rocket kept its own
    /// settings for it; the newer won. A board is in one rocket now: the one
    /// chosen last.)
    func testProfileLookup_aBoardIsInTheRocketChosenLast() {
        let profiles = RocketProfileStore(directory: tempDir, defaults: defaults)
        let older = profiles.addRocket(name: "Older").id
        let newer = profiles.addRocket(name: "Newer").id
        profiles.moveBoard("aaa", to: older)
        profiles.moveBoard("aaa", to: newer)

        XCTAssertEqual(profiles.profile(boundToUnitID: "aaa")?.name, "Newer")
        profiles.moveBoard("aaa", to: older)
        XCTAssertEqual(profiles.profile(boundToUnitID: "aaa")?.name, "Older")
        profiles.moveBoard("", to: newer)
        XCTAssertNil(profiles.profile(boundToUnitID: ""), "a board is not known before its hardware ID")
        XCTAssertEqual(profiles.boards(in: newer), [])
    }

    func testUnboundRelayServoReason_isTheOperatorFacingCopy() {
        XCTAssertEqual(ServoTestView.unboundRelayReason,
                       "Connect to this rocket over Bluetooth once to load its fin limits")
    }
}
