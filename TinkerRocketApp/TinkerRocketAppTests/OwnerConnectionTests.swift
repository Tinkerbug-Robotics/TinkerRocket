//
//  OwnerConnectionTests.swift
//  TinkerRocketAppTests
//
//  The owner code on a connection (BLEFleetOwner.swift), against a stand-in for
//  the board that keeps the rules of OwnerGate.h: nothing but a proof, or a new
//  owner while it can be taken back, until it knows the phone has the code.
//  Android twin: OwnerConnectionTest.kt.
//

import XCTest
@testable import TinkerRocketApp

@MainActor
final class OwnerConnectionTests: XCTestCase {

    /// A board as the phone sees it over one link.
    @MainActor
    final class Board {
        let link = UUID()
        let unitID: String
        var type = "R"
        var network = 5
        var owner: OwnerKey?
        var mark: Data?
        var takeBackSeconds = 0
        var refuses = false
        /// Firmware from before owner codes.
        var isOld = false
        private(set) var device: BLEDevice!
        private(set) var isOpen = false
        private(set) var dropped = false
        /// Every command it took, and those it was sent while closed.
        private(set) var taken: [UInt8] = []
        private(set) var ignored: [UInt8] = []
        private var nonces: UInt8 = 0

        init(_ unitID: String, owner: OwnerKey? = nil) {
            self.unitID = unitID
            self.owner = owner
        }

        func connect(_ fleet: BLEFleet, saysHello: Bool = true, before: (BLEDevice) -> Void = { _ in }) {
            device = BLEFleetLinkDropTests.LinkedDevice(link, name: "TR-\(type)-\(unitID)")
            (isOpen, dropped, taken, ignored) = (owner == nil, false, [], [])
            device.commandTap = { [unowned self] in take($0, $1) }
            fleet.linkDidConnect(device, link: link, name: device.connectedDeviceName)
            before(device)
            if !isOld && saysHello { hello() }
        }

        var state: String { "\(owner == nil ? "no owner" : isOpen ? "open" : "closed")" }

        func identify() {
            guard isOpen || isOld, !dropped else { return }
            device.receive(#"{"type":"config_identity","uid":"\#(unitID)","un":"\#(unitID)","nid":\#(network),"rid":1,"dt":"\#(type)"}"#)
        }

        func hello() {
            nonces += 1
            var flags: UInt8 = owner == nil ? 0 : 1
            if isOpen { flags |= 2 }
            if let mark, mark != owner?.radioMark { flags |= 8 }
            device.handleFileOpsFrame(Data([0xD7, 1, flags, UInt8(isOpen ? 0 : takeBackSeconds)]) + nonce)
        }

        private var nonce: Data { Data(repeating: nonces, count: 16) }

        private func take(_ command: UInt8, _ payload: Data) {
            guard !isOld else { return taken.append(command) }
            let canName = isOpen || takeBackSeconds > 0
            guard isOpen || command == 89 || command == 90 && canName else { return ignored.append(command) }
            taken.append(command)
            switch command {
            case 89 where !payload.isEmpty && owner != nil:
                guard payload == owner?.proof(for: nonce) else { return dropped = true }
                isOpen = true
            case 90 where !refuses: (owner, mark, isOpen) = (OwnerKey(bytes: payload), nil, true)
            case 91 where !refuses: (owner, mark) = (nil, nil)
            case 92 where !refuses: mark = payload
            case 89, 90, 91, 92: break
            default: return
            }
            hello()
        }
    }

    private var suite: String!
    private var defaults: UserDefaults!
    private var known: KnownDeviceStore!
    private var storage: MemoryOwnerCodes!
    private var owners: OwnerCodeStore!
    private var fleet: BLEFleet!
    private var left: [UUID] = []

    override func setUp() async throws {
        suite = "OwnerConnectionTests-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suite)
        known = KnownDeviceStore(defaults: defaults)
        storage = MemoryOwnerCodes()
        owners = OwnerCodeStore(storage: storage, defaults: defaults)
        fleet = BLEFleet(knownDevices: known, owners: owners)
        fleet.cancelLink = { [unowned self] in left.append($0.peripheralID!) }
        left = []
    }

    override func tearDown() async throws {
        fleet.disconnectAll()
        defaults.removePersistentDomain(forName: suite)
    }

    private func setUp(_ unitIDs: String...) { unitIDs.forEach(known.markProvisioned) }

    private func see(_ board: Board) { owners.noteLink(board.link, label: board.owner?.scanLabel.hex) }

    private func drop(_ board: Board) { fleet.linkDidDrop(board.link, name: "") {} }

    private let theirs = OwnerKey(code: "AAAA0000")

    // MARK: - Getting in

    func testABoardWithoutAnOwnerConnectsAsEver() {
        owners.setMode(.off)
        for isOld in [false, true] {
            let board = Board("a1")
            board.isOld = isOld
            setUp("a1")
            board.connect(fleet)
            board.identify()
            XCTAssertTrue(board.device.isLetIn)
            board.device.sendCommand(20)
            XCTAssertEqual(board.taken.last, 20)
            XCTAssertTrue(Set(board.taken).isDisjoint(with: 89...92), "\(board.taken)")
            XCTAssertNil(fleet.ownerNotice)
            XCTAssertNil(fleet.ownerLine)
            XCTAssertEqual(owners.boards["a1"]?.state, isOld ? .oldFirmware : .noOwner)
            drop(board)
        }
    }

    func testTheUsersOwnBoard_andWhatWasSentBeforeTheProof() throws {
        let own = try XCTUnwrap(owners.makeOwn()), board = Board("a1", owner: own.key)
        setUp("a1")
        see(board)
        board.connect(fleet)
        XCTAssertEqual(board.state, "open")
        XCTAssertEqual(board.taken, [89, 9], "the proof, and the time after it")
        XCTAssertTrue(board.ignored.isEmpty)
        board.identify()
        XCTAssertNil(fleet.codeNeeded)
        XCTAssertEqual(owners.boardState("a1"), "Has the Code")
    }

    /// The region is sent once per connection: one the board dropped goes again.
    func testTheRegionOfThePhoneIsSentAgainAfterTheProof() throws {
        let own = try XCTUnwrap(owners.makeOwn()), board = Board("a1", owner: own.key)
        see(board)
        board.connect(fleet)
        XCTAssertEqual(board.state, "open")
        board.device.phoneRegionSent = 1
        board.hello()
        XCTAssertEqual(board.device.phoneRegionSent, 1, "it was in already")
        drop(board)
        board.connect(fleet) { $0.phoneRegionSent = 1 }
        XCTAssertNil(board.device.phoneRegionSent)
    }

    func testNothingButTheProofGoesToAClosedBoard() {
        let board = Board("a1", owner: theirs)
        board.connect(fleet)
        board.device.sendCommand(8)
        board.device.requestConfig()
        XCTAssertEqual(board.ignored, [])
        XCTAssertNil(board.device.settingsLink.leftOpen)
    }

    /// The page says so. The one to enter it opens for a tap on that.
    func testSomebodyElsesBoardIsLeft_andTheAppAsksForItsCode() throws {
        let board = Board("a1", owner: theirs)
        see(board)
        board.connect(fleet)
        XCTAssertEqual(left, [board.link])
        XCTAssertEqual(board.taken, [])
        XCTAssertNil(fleet.codeRequest)
        let needed = try XCTUnwrap(fleet.codeNeeded)
        XCTAssertEqual(needed, OwnerCodeRequest(id: board.link, name: "TR-R-a1", isBaseStation: false,
                                                label: theirs.scanLabel.hex))
        drop(board)
        XCTAssertTrue(fleet.lostLinks.isEmpty, "it is not looked for")
        XCTAssertFalse(fleet.showsDashboard)
        fleet.askForCode(needed)
        XCTAssertEqual(fleet.codeRequest, needed)
        XCTAssertNil(fleet.codeNeeded)
    }

    /// The line that a board needs its code goes once the board lets the phone
    /// in, and another board's stays.
    func testABoardThatIsOpenNeedsNoCode() throws {
        let board = Board("a1", owner: theirs), other = Board("a2", owner: OwnerKey(code: "BBBB0000"))
        for one in [board, other] {
            see(one)
            one.connect(fleet)
            drop(one)
        }
        XCTAssertEqual(fleet.codeNeeded?.id, other.link)
        owners.add("AAAA0000", use: .always, from: nil)
        board.connect(fleet)
        XCTAssertEqual(board.state, "open")
        XCTAssertEqual(fleet.codeNeeded?.id, other.link)
        owners.add("BBBB0000", use: .always, from: nil)
        other.connect(fleet)
        XCTAssertNil(fleet.codeNeeded)
    }

    func testASharedCodeOpensIt_andNothingOfItsOwnerChanges() {
        let board = Board("a1", owner: theirs)
        see(board)
        owners.setMode(.on)
        owners.add("AAAA0000", use: .today, from: "Night Owl")
        setUp("a1")
        board.connect(fleet)
        board.identify()
        XCTAssertEqual(board.state, "open")
        XCTAssertEqual(board.owner, theirs)
        XCTAssertFalse(board.taken.contains(90))
    }

    /// Its owner made a new code, and this phone has not seen its broadcast since.
    func testACodeThatIsNotTheBoardsAnyMore() throws {
        let own = try XCTUnwrap(owners.makeOwn()), board = Board("a1", owner: theirs)
        board.connect(fleet)
        XCTAssertTrue(board.dropped)
        drop(board)
        XCTAssertEqual(fleet.codeNeeded?.changed, true)
        XCTAssertNil(fleet.codeNeeded?.label)
        XCTAssertTrue(fleet.lostLinks.isEmpty)
        XCTAssertEqual(owners.own, own)
    }

    /// A base station's link can end on a proof in flight: it is looked for as
    /// after any drop. Twice is no accident.
    func testAWeakLinkIsNotAWrongCode() throws {
        let own = try XCTUnwrap(owners.makeOwn()), base = Board("b1", owner: theirs)
        base.type = "B"
        owners.noteLink(base.link, label: own.label)
        base.connect(fleet)
        drop(base)
        XCTAssertNil(fleet.codeNeeded)
        XCTAssertEqual(fleet.lostLinks.map(\.isLooking), [true])
        base.connect(fleet)
        drop(base)
        XCTAssertEqual(fleet.codeNeeded?.changed, true)
        XCTAssertTrue(fleet.lostLinks.isEmpty)
    }

    func testAnEnteredCode() {
        let board = Board("a1", owner: theirs)
        let request = OwnerCodeRequest(id: board.link, name: "Bench", isBaseStation: false, label: theirs.scanLabel.hex)
        XCTAssertEqual(fleet.enterOwnerCode("K7QF2MRX", use: .always, from: nil, for: request), OwnerCopy.wrongCode)
        XCTAssertEqual(owners.codes, [])
        storage.isBroken = true
        XCTAssertEqual(fleet.enterOwnerCode("AAAA0000", use: .always, from: nil, for: request), OwnerCopy.notSaved)
        storage.isBroken = false
        XCTAssertNil(fleet.enterOwnerCode("AAAA0000", use: .always, from: "Night Owl", for: request))
        // Its broadcast was never seen: the entered one is tried.
        board.connect(fleet)
        XCTAssertEqual(board.state, "open")
    }

    // MARK: - Giving it

    func testTheFirstBoardGetsACodeWithoutAQuestion_shownOnce() throws {
        let board = Board("a1")
        board.connect(fleet)
        board.identify()
        XCTAssertNil(board.owner, "the setup sheet is still up")
        known.markProvisioned("a1")
        fleet.boardWasSetUp(board.device)
        let own = try XCTUnwrap(owners.own)
        XCTAssertEqual(board.owner, own.key)
        XCTAssertEqual(fleet.ownerLine, .newCode)
        XCTAssertNil(fleet.ownerNotice, "it opens for a tap on the line")
        XCTAssertEqual(owners.boardState("a1"), "Has the Code")
        // The next one gets the same, and nothing is said.
        fleet.showNewOwnerCode()
        XCTAssertEqual(fleet.ownerNotice, .newCode)
        XCTAssertNil(fleet.ownerLine)
        let next = Board("a2")
        next.connect(fleet)
        next.identify()
        known.markProvisioned("a2")
        fleet.boardWasSetUp(next.device)
        XCTAssertEqual(next.owner, own.key)
        XCTAssertNil(fleet.ownerLine)
        XCTAssertEqual(owners.codes, [own])
    }

    /// Whoever tried the Virtual Rocket first has no board from before.
    func testTheVirtualBaseStationIsNoBoardOfTheUser() throws {
        fleet.startVirtualRocket()
        let deadline = Date().addingTimeInterval(5)
        while known.devices.isEmpty, Date() < deadline { RunLoop.main.run(until: Date().addingTimeInterval(0.01)) }
        setUp(VirtualRocketDriver.unitID)
        XCTAssertEqual(known.devices.map(\.unitID), [VirtualRocketDriver.unitID])
        XCTAssertEqual(known.realDevices, [])
        let board = Board("a1")
        board.connect(fleet)
        board.identify()
        known.markProvisioned("a1")
        fleet.boardWasSetUp(board.device)
        XCTAssertEqual(board.owner, try XCTUnwrap(owners.own).key)
        XCTAssertEqual(fleet.ownerLine, .newCode)
        fleet.removeOwner()
        XCTAssertNil(fleet.ownerLine, "there is none to show")
    }

    func testBoardsFromBeforeAreAskedAboutOnce() throws {
        setUp("a1", "b1")
        let board = Board("a1"), base = Board("b1")
        base.type = "B"
        for one in [board, base] {
            one.connect(fleet)
            one.identify()
            XCTAssertNil(one.owner)
        }
        XCTAssertEqual(fleet.ownerLine, .askToProtect)
        XCTAssertNil(fleet.ownerNotice)
        fleet.protectBoards()
        XCTAssertNil(fleet.ownerLine)
        let own = try XCTUnwrap(owners.own)
        XCTAssertEqual([board.owner, base.owner], [own.key, own.key], "both are connected")
        XCTAssertEqual(fleet.ownerNotice, .newCode)
    }

    func testNotNow() {
        setUp("a1", "a2")
        let board = Board("a1")
        board.connect(fleet)
        board.identify()
        fleet.doNotProtectBoards()
        drop(board)
        board.connect(fleet)
        board.identify()
        XCTAssertNil(fleet.ownerLine)
        XCTAssertNil(board.owner)
        XCTAssertEqual(owners.codes, [])
    }

    func testNoBoardGetsACodeThatThePhoneCannotKeep() {
        storage.isBroken = true
        let board = Board("a1")
        board.connect(fleet)
        board.identify()
        known.markProvisioned("a1")
        fleet.boardWasSetUp(board.device)
        XCTAssertNil(board.owner)
        XCTAssertEqual(fleet.ownerLine, .notSaved)
    }

    func testANewCodeReachesABoardWhenItConnects() throws {
        let old = try XCTUnwrap(owners.makeOwn())
        setUp("a1", "a2")
        let near = Board("a1", owner: old.key), away = Board("a2", owner: old.key)
        for board in [near, away] {
            see(board)
            board.connect(fleet)
            board.identify()
        }
        drop(away)
        owners.now = { Date().addingTimeInterval(60) }
        fleet.makeNewOwnerCode()
        let new = try XCTUnwrap(owners.own)
        XCTAssertNotEqual(new, old)
        XCTAssertEqual([near.owner, away.owner], [new.key, old.key])
        XCTAssertEqual(["a1", "a2"].map(owners.boardState), ["Has the Code", "Gets the New Code When It Next Connects"])
        away.connect(fleet)
        away.identify()
        XCTAssertEqual(away.owner, new.key)
        XCTAssertEqual(owners.boardState("a2"), "Has the Code")
        // And it opens again without a scan.
        drop(away)
        away.connect(fleet)
        XCTAssertEqual(away.state, "open")
    }

    func testRemoveOwner() throws {
        let own = try XCTUnwrap(owners.makeOwn())
        setUp("a1")
        let board = Board("a1", owner: own.key)
        see(board)
        board.connect(fleet)
        board.identify()
        fleet.removeOwner()
        XCTAssertNil(board.owner)
        XCTAssertEqual(owners.boardState("a1"), "No Code")
        drop(board)
        board.connect(fleet)
        board.identify()
        XCTAssertNil(board.owner, "and it does not come back")
    }

    /// They keep it, and the one that is connected is given no other.
    func testAForgottenCodeStaysOnTheBoards() throws {
        let own = try XCTUnwrap(owners.makeOwn()).key
        owners.add("AAAA0000", use: .always, from: "Dana")
        setUp("a1", "a2")
        let board = Board("a1", owner: own), new = Board("a2")
        see(board)
        for one in [board, new] {
            one.connect(fleet)
            one.identify()
        }
        XCTAssertEqual(new.owner, own)
        fleet.forgetOwnerCode()
        XCTAssertEqual(owners.mode, .undecided)
        for one in [board, new] { one.identify() }
        fleet.protectBoards()
        XCTAssertNotEqual(owners.own?.key, own)
        XCTAssertEqual([board.owner, new.owner], [own, own])
        XCTAssertEqual(board.state, "open")
        XCTAssertEqual(owners.shared.map(\.from), ["Dana"])
        XCTAssertTrue(owners.isAnothers("a1"))
        drop(board)
        see(board)
        board.connect(fleet)
        XCTAssertEqual(board.state, "closed", "it is somebody else's from here on")
    }

    /// The board refuses it then; and nothing in flight goes by the code.
    func testNothingIsChangedInFlight() throws {
        _ = try XCTUnwrap(owners.makeOwn())
        setUp("a1")
        let board = Board("a1")
        board.connect(fleet)
        board.device.receive(BoardPower.inFlight.rawValue)
        settleMainQueue()
        board.identify()
        XCTAssertNil(board.owner)
    }

    func testARefusedChangeIsNotSentAgainAndAgain() throws {
        _ = try XCTUnwrap(owners.makeOwn())
        setUp("a1")
        let board = Board("a1")
        board.refuses = true
        board.connect(fleet)
        for _ in 0..<3 { board.identify() }
        XCTAssertEqual(board.taken.filter { $0 == 90 }.count, 1)
        XCTAssertEqual(owners.boardState("a1"), "Gets the Code When It Next Connects")
    }

    // MARK: - The radio mark

    func testARocketGoesByTheMarkOfItsBaseStation() throws {
        let own = try XCTUnwrap(owners.makeOwn())
        setUp("a1", "b1")
        let base = Board("b1"), rocket = Board("a1")
        base.type = "B"
        base.isOld = true
        base.connect(fleet)
        base.identify()
        rocket.connect(fleet)
        rocket.identify()
        XCTAssertEqual(rocket.owner, own.key)
        XCTAssertEqual(rocket.mark, OwnerRules.noMark, "that base station sends none")
        // Again: nothing to do.
        let count = rocket.taken.count
        rocket.identify()
        XCTAssertEqual(rocket.taken.count, count)
        // It got the firmware, and the code: the rocket goes by it from then on.
        drop(base)
        base.isOld = false
        base.connect(fleet)
        base.identify()
        XCTAssertEqual(base.owner, own.key)
        rocket.identify()
        XCTAssertEqual(rocket.mark, own.key.radioMark)
        XCTAssertFalse(base.taken.contains(92))
    }

    func testAFriendsRocketOnTheUsersNetwork() throws {
        let own = try XCTUnwrap(owners.makeOwn())
        owners.add("AAAA0000", use: .today, from: nil)
        setUp("a1", "b1")
        let base = Board("b1", owner: own.key), rocket = Board("a1", owner: theirs)
        base.type = "B"
        rocket.network = 9
        for board in [base, rocket] {
            see(board)
            board.connect(fleet)
            board.identify()
        }
        XCTAssertNil(rocket.mark, "it is on its own network")
        rocket.network = 5
        rocket.identify()
        XCTAssertEqual(rocket.mark, own.key.radioMark)
        XCTAssertEqual(rocket.owner, theirs)
        XCTAssertFalse(rocket.taken.contains(91))
    }

    // MARK: - A lost code

    func testMakeItMine() throws {
        let board = Board("a1", owner: theirs)
        see(board)
        fleet.takingBack = board.link
        board.connect(fleet)
        XCTAssertTrue(fleet.takeBackTooLate)
        XCTAssertEqual(left, [board.link])
        drop(board)
        XCTAssertEqual(owners.codes, [], "no code was made for nothing")

        board.takeBackSeconds = 100
        fleet.takingBack = board.link
        board.connect(fleet)
        let own = try XCTUnwrap(owners.own)
        XCTAssertEqual(board.owner, own.key)
        XCTAssertEqual(board.state, "open")
        XCTAssertNil(fleet.takingBack)
        XCTAssertEqual(fleet.ownerNotice, .newCode)
        XCTAssertNil(fleet.codeRequest)
        // Only for the one it was tapped for.
        let other = Board("a2", owner: theirs)
        other.takeBackSeconds = 100
        see(other)
        other.connect(fleet)
        XCTAssertEqual(other.owner, theirs)
        XCTAssertEqual(fleet.codeNeeded?.id, other.link)
    }

    /// It is tapped again: no later connection takes the board by itself.
    func testMakeItMineEndsWithItsConnection() {
        let board = Board("a1", owner: theirs)
        see(board)
        fleet.takingBack = board.link
        board.connect(fleet, saysHello: false)
        drop(board)
        XCTAssertNil(fleet.takingBack)
        XCTAssertEqual(fleet.lostLinks.count, 0)
        fleet.takingBack = board.link
        fleet.connectDidFail(board.link) {}
        XCTAssertNil(fleet.takingBack)
        board.takeBackSeconds = 100
        board.connect(fleet)
        XCTAssertEqual(board.owner, theirs)
        XCTAssertEqual(fleet.codeNeeded?.id, board.link)
    }

    func testADamagedCodeIsSaidOnce() throws {
        let board = Board("a1")
        setUp("a1")
        owners.setMode(.off)
        board.connect(fleet)
        board.device.handleFileOpsFrame(Data([0xD7, 1, 4, 0]) + Data(count: 16))
        board.identify()
        XCTAssertEqual(fleet.ownerLine, .damaged(board: "a1", givenAgain: false))
        fleet.ownerLine = nil
        board.identify()
        XCTAssertNil(fleet.ownerLine)
    }
}
