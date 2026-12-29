//
//  OwnerCodeTests.swift
//  TinkerRocketAppTests
//
//  The owner code's rules (docs/plans/2157-owner-code.md): the bytes against
//  the vectors the firmware uses too, the rest against the cases both apps
//  share (tests_cpp/fixtures/app_behavior/owner_code.json, whose `_comment` is
//  the format), and what is kept on the phone. Android twin: OwnerCodeTest.kt.
//

import XCTest
@testable import TinkerRocketApp

@MainActor
final class OwnerCodeTests: XCTestCase {
    private typealias Object = [String: Any]

    private func json(_ path: String) throws -> Object {
        var url = URL(fileURLWithPath: #filePath)
        for _ in 0..<3 { url.deleteLastPathComponent() }   // this file, TinkerRocketAppTests, TinkerRocketApp
        url.appendPathComponent("tests_cpp/fixtures/" + path)
        return try XCTUnwrap(JSONSerialization.jsonObject(with: Data(contentsOf: url)) as? Object)
    }

    private func cases(_ name: String, atLeast count: Int) throws -> [Object] {
        let found = try XCTUnwrap(json("app_behavior/owner_code.json")[name] as? [Object])
        XCTAssertGreaterThanOrEqual(found.count, count, "the file lost its cases")
        return found
    }

    // MARK: - The bytes

    func testTheVectorsOfTheFirmware() throws {
        let v = try XCTUnwrap(json("ble_wire_format/owner_code_v1.json").compactMapValues { $0 as? String })
        func bytes(_ name: String) throws -> Data { try XCTUnwrap(Data(hex: XCTUnwrap(v[name]))) }
        let code = try XCTUnwrap(OwnerCode.parse(XCTUnwrap(v["code"])))
        let key = OwnerKey(code: code), nonce = try bytes("nonce")
        XCTAssertEqual(key.bytes, try bytes("key"))
        XCTAssertEqual(key.scanLabel, try bytes("scan_label"))
        XCTAssertEqual(key.radioMark, try bytes("radio_mark"))
        XCTAssertEqual(key.proof(for: nonce), try bytes("proof"))

        let hellos: [String: OwnerHello] = [
            "hello_no_owner": OwnerHello(isOpen: true, nonce: nonce),
            "hello_closed": OwnerHello(hasOwner: true, nonce: nonce),
            "hello_open": OwnerHello(hasOwner: true, isOpen: true, nonce: nonce),
            "hello_take_back": OwnerHello(hasOwner: true, takeBackSeconds: 120, nonce: nonce),
            "hello_other_mark": OwnerHello(hasOwner: true, isOpen: true, hasOtherMark: true, nonce: nonce),
        ]
        for (name, hello) in hellos { XCTAssertEqual(OwnerHello(try bytes(name)), hello, name) }
        XCTAssertEqual(Set(hellos.keys), Set(v.keys.filter { $0.hasPrefix("hello_") }))
        XCTAssertNil(OwnerHello(try bytes("hello_open").dropLast()))
        XCTAssertEqual(OwnerHello(Data([0xD7, 1, 5, 0]) + nonce)?.wasDamaged, true)

        let own = try XCTUnwrap(OwnerBroadcast(bytes("adv_owner")))
        XCTAssertEqual([own.hasOwner, own.canTakeBack], [true, false])
        XCTAssertEqual(own.label, key.scanLabel)
        XCTAssertEqual(OwnerBroadcast(try bytes("adv_take_back"))?.canTakeBack, true)
        XCTAssertEqual(OwnerBroadcast(try bytes("adv_no_owner"))?.hasOwner, false)
        XCTAssertNil(OwnerBroadcast(nil))
    }

    func testTheCommandsAsTheBoardReadsThem() throws {
        let v = try XCTUnwrap(json("ble_wire_format/owner_code_v1.json").compactMapValues { $0 as? String })
        let device = BLEDevice(peripheral: nil, name: "TR-R-Test")
        var sent: [String] = []
        device.commandTap = { sent.append((Data([$0]) + $1).hex) }
        let entry = OwnerEntry(code: "K7QF2MRX", kind: .own, added: Date())
        device.prove(entry, for: OwnerHello(nonce: try XCTUnwrap(Data(hex: XCTUnwrap(v["nonce"])))))
        device.giveOwner(entry)
        device.sendOwnerCommand(OwnerCommand.removeOwner)
        device.sendOwnerCommand(OwnerCommand.setRadioMark, Data([0x0A, 0x1B, 0x2C, 0x3D]))
        device.sendOwnerCommand(OwnerCommand.setRadioMark, OwnerCommand.noMark)
        XCTAssertEqual(sent, ["write_proof", "write_set_owner", "write_remove_owner", "write_set_radio_mark",
                              "write_no_radio_mark"].map { v[$0] })
    }

    func testACodeIsMadeOfItsAlphabet() {
        let codes = Set((0..<200).map { _ in OwnerCode.make() })
        XCTAssertEqual(codes.count, 200)
        XCTAssertTrue(codes.allSatisfy { OwnerCode.parse(OwnerCode.shown($0)) == $0 })
        XCTAssertEqual(Set(codes.joined()), Set(OwnerCode.alphabet))
        XCTAssertEqual(OwnerCode.alphabet.count, 32)
        XCTAssertTrue(Set("ILOU").isDisjoint(with: OwnerCode.alphabet))
    }

    // MARK: - The shared cases

    func testFindingACode() throws {
        for one in try cases("find", atLeast: 14) {
            let text = try XCTUnwrap(one["text"] as? String), found = OwnerCode.find(in: text)
            XCTAssertEqual(found?.code, one["code"] as? String, text)
            XCTAssertEqual(found?.from, one["from"] as? String, text)
        }
        for one in try cases("typed", atLeast: 7) {
            XCTAssertEqual(OwnerCode.typed(try XCTUnwrap(one["text"] as? String)), one["shown"] as? String)
        }
        for one in try cases("message", atLeast: 2) {
            let code = try XCTUnwrap(one["code"] as? String), from = one["from"] as? String
            for (key, isQR) in [("text", false), ("qr", true)] {
                let text = OwnerCopy.message(code: code, from: from, forQR: isQR)
                XCTAssertEqual(text, one[key] as? String)
                XCTAssertEqual(OwnerCode.find(in: text), OwnerCode.Found(code: code, from: from))
            }
        }
    }

    func testTheScanList() throws {
        for one in try cases("scan", atLeast: 9) {
            let name = try XCTUnwrap(one["name"] as? String)
            let store = OwnerCodeStore(storage: MemoryOwnerCodes())
            for code in one["codes"] as? [[String: String]] ?? [] {
                XCTAssertNotNil(store.add(try XCTUnwrap(code["code"]),
                                          use: try XCTUnwrap(OwnerCodeUse(rawValue: XCTUnwrap(code["use"]))),
                                          from: code["from"]))
            }
            let broadcast = OwnerBroadcast((one["field"] as? String).flatMap(Data.init(hex:)))
            XCTAssertEqual(store.scanText(broadcast), one["text"] as? String, name)
            XCTAssertEqual(store.needsCode(broadcast), one["needsCode"] as? Bool, name)
        }
    }

    func testWhatTheAppDoesNext() throws {
        for one in try cases("next", atLeast: 22) {
            let name = try XCTUnwrap(one["name"] as? String)
            func flag(_ key: String) -> Bool { one[key] as? Bool ?? false }
            func mark(_ key: String) -> Data? { (one[key] as? String).flatMap(Data.init(hex:)) }
            let step = OwnerRules.next(.init(
                mode: try XCTUnwrap(OwnerMode(rawValue: one["mode"] as? String ?? "")), hasOwner: flag("hasOwner"),
                access: try XCTUnwrap(OwnerRules.Access(rawValue: one["access"] as? String ?? "")),
                isSetUp: flag("isSetUp"), justSetUp: flag("justSetUp"), hasOtherBoards: flag("hasOtherBoards"),
                isRocket: flag("isRocket"), hasOtherMark: flag("hasOtherMark"), wantedMark: mark("wanted"),
                ownMark: mark("own"), lastMark: mark("last")))
            let text: String
            if case .setMark(let mark) = step { text = "setMark \(mark.hex)" } else { text = "\(step)" }
            XCTAssertEqual(text, one["step"] as? String, name)
        }
        for one in try cases("wanted", atLeast: 8) {
            let bases = try XCTUnwrap(one["bases"] as? [String])
            let mark = OwnerRules.wantedMark(try bases.map {
                switch $0 {
                case "unmarked": return .unmarked
                case "stranger": return .stranger
                default: return .mark(try XCTUnwrap(Data(hex: $0)))
                }
            })
            XCTAssertEqual(mark?.hex, one["mark"] as? String, "\(bases)")
        }
    }

    func testWhatShareAccessSaysOfABoard() throws {
        for one in try cases("state", atLeast: 13) {
            let owner = (one["state"] as? String).flatMap(BoardOwner.State.init).map {
                BoardOwner(state: $0, label: one["label"] as? String)
            }
            let mode = try XCTUnwrap(OwnerMode(rawValue: one["mode"] as? String ?? ""))
            XCTAssertEqual(OwnerCopy.boardState(owner, mode: mode, ownLabel: "own", oldLabels: ["old"]),
                           one["text"] as? String, "\(one)")
        }
    }

    // MARK: - On the phone

    private var clock = Date(timeIntervalSince1970: 1_800_000_000)

    private func store(_ storage: OwnerCodeStorage = MemoryOwnerCodes(), _ defaults: UserDefaults? = nil) -> OwnerCodeStore {
        let store = OwnerCodeStore(storage: storage, defaults: defaults)
        store.now = { [unowned self] in clock }
        return store
    }

    func testJustTodayEndsAtMidnight() throws {
        let storage = MemoryOwnerCodes(), store = store(storage)
        let today = try XCTUnwrap(store.add("K7QF2MRX", use: .today, from: "Night Owl"))
        let always = try XCTUnwrap(store.add("AAAA0000", use: .always, from: nil))
        let midnight = Calendar.current.startOfDay(for: clock.addingTimeInterval(86_400))
        XCTAssertEqual(today.until, midnight)
        clock = midnight.addingTimeInterval(-1)
        XCTAssertNotNil(store.entry(label: today.label))
        clock = midnight
        XCTAssertNil(store.entry(label: today.label), "before the list was read again")
        store.reload()
        XCTAssertEqual(store.codes, [always])
        XCTAssertEqual(storage.load(), [always])
    }

    func testTheNewestOwnCodeIsTheOneForBoards() throws {
        let storage = MemoryOwnerCodes(), store = store(storage)
        let first = try XCTUnwrap(store.makeOwn())
        clock += 60
        let second = try XCTUnwrap(store.makeOwn())
        XCTAssertEqual(store.own, second)
        XCTAssertEqual(store.oldOwn, [first])
        XCTAssertEqual([first, second, nil].map(store.access), [.oldOwn, .own, .none])
        // Entered again from a printed page, the old one stays old.
        clock += 60
        for use in OwnerCodeUse.allCases { XCTAssertEqual(store.add(first.code, use: use, from: "Me"), first) }
        XCTAssertEqual(store.own, second)
        // As after a new start, or on another phone of the user's.
        XCTAssertEqual(self.store(storage).own, second)
    }

    func testACodeThatCannotBeSavedIsNotUsed() {
        let storage = MemoryOwnerCodes(), store = store(storage)
        storage.isBroken = true
        XCTAssertNil(store.makeOwn())
        XCTAssertNil(store.protect())
        XCTAssertNil(store.add("K7QF2MRX", use: .mine, from: nil))
        XCTAssertEqual(store.codes, [])
        XCTAssertEqual(store.mode, .undecided)
    }

    /// Their boards have it: it is not to be taken off them again.
    func testEnteringOnesOwnCodeAfterRemoveOwner() {
        let store = store()
        store.setMode(.off)
        store.add("AAAA0000", use: .always, from: nil)
        XCTAssertEqual(store.mode, .off)
        store.add("K7QF2MRX", use: .mine, from: nil)
        XCTAssertEqual(store.mode, .undecided)
    }

    func testWhatIsKnownOfTheBoardsOutlivesTheApp_andHasNoCode() throws {
        let suite = "OwnerCodeTests-\(UUID().uuidString)", defaults = try XCTUnwrap(UserDefaults(suiteName: suite))
        defer { defaults.removePersistentDomain(forName: suite) }
        let link = UUID(), storage = MemoryOwnerCodes(), first = store(storage, defaults)
        let own = try XCTUnwrap(first.makeOwn())
        first.note(BoardOwner(state: .code, label: own.label), for: "a1b2c3d4")
        first.noteLink(link, label: own.label)
        let again = store(storage, defaults)
        XCTAssertEqual(again.mode, .on)
        XCTAssertEqual(again.boardState("a1b2c3d4"), "Has the Code")
        XCTAssertEqual(again.label(ofLink: link), own.label)
        XCTAssertNil(again.label(ofLink: UUID()))
        XCTAssertEqual(again.base("a1b2c3d4"), .mark(own.key.radioMark))
        XCTAssertEqual(again.base("never seen"), .unmarked)
        let kept = try XCTUnwrap(defaults.persistentDomain(forName: suite)).description
            + String(decoding: try XCTUnwrap(defaults.data(forKey: "ownerCodes.v1")), as: UTF8.self)
        for secret in [own.code, OwnerCode.shown(own.code), own.key.bytes.hex, own.key.bytes.base64EncodedString()] {
            XCTAssertFalse(kept.contains(secret))
        }
    }
}
