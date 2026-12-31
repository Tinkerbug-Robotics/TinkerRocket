//
//  AppNetworkTests.swift
//  TinkerRocketAppTests
//
//  The app's network (AppNetwork, user 2026-12-27): the ID is a number the
//  user types or has picked, apart from the name, and every board in My
//  Devices has a state against it. Android: AppNetworkTest, the same cases.
//

import XCTest
@testable import TinkerRocketApp

final class AppNetworkTests: XCTestCase {

    // MARK: - A typed ID

    func testATypedIDIsAWholeNumberFromOneTo255() {
        XCTAssertEqual(AppNetwork.id(fromText: "1"), 1)
        XCTAssertEqual(AppNetwork.id(fromText: "255"), 255)
        XCTAssertEqual(AppNetwork.id(fromText: " 42 "), 42)
        XCTAssertEqual(AppNetwork.id(fromText: "007"), 7)
        for bad in ["", " ", "0", "256", "1000", "-5", "4.2", "4a", "forty", "٤٢", "99999999999999999999"] {
            XCTAssertNil(AppNetwork.id(fromText: bad), bad)
        }
    }

    // MARK: - Another ID

    /// A generator that counts up, so every free ID comes out.
    private struct Counting: RandomNumberGenerator {
        var n: UInt64 = 0
        mutating func next() -> UInt64 {
            n &+= 0x0123_4567_89AB_CDEF
            return n
        }
    }

    func testAnotherIDIsNeverOneToAvoidNorZero() {
        var generator = Counting()
        var seen: Set<UInt8> = []
        for _ in 0..<5_000 {
            let id = AppNetwork.anotherID(avoiding: [42, 7, 0], using: &generator)
            XCTAssertTrue((1...255).contains(Int(id)))
            XCTAssertNotEqual(id, 42)
            XCTAssertNotEqual(id, 7)
            seen.insert(id)
        }
        XCTAssertGreaterThan(seen.count, 200, "it draws from all of them")
    }

    func testAnotherIDWithOneLeft() {
        var generator = Counting()
        let all = Set(1...255).subtracting([200])
        XCTAssertEqual(AppNetwork.anotherID(avoiding: all, using: &generator), 200)
    }

    // MARK: - A board's state

    private func board(on id: UInt8, queued: UInt8? = nil, read: Bool = true) -> KnownDevice {
        var rec = KnownDevice(unitID: "a1b2c3d4")
        rec.networkID = id
        rec.pendingNetworkID = queued
        rec.lastSeen = read ? Date(timeIntervalSince1970: 1_800_000_000) : nil
        return rec
    }

    func testABoardsState() {
        XCTAssertEqual(AppNetwork.state(of: board(on: 42), appID: 42), .on)
        XCTAssertEqual(AppNetwork.state(of: board(on: 7), appID: 42), .other(7))
        // Read, and it has no network yet: factory settings.
        XCTAssertEqual(AppNetwork.state(of: board(on: 0), appID: 42), .other(0))
        // A record that was never read says nothing of its board's network.
        XCTAssertEqual(AppNetwork.state(of: board(on: 0, read: false), appID: 42), .unread)
        // The move is queued: it is still on the old one.
        XCTAssertEqual(AppNetwork.state(of: board(on: 7, queued: 42), appID: 42), .queued(from: 7))
        XCTAssertEqual(AppNetwork.state(of: board(on: 0, queued: 42, read: false), appID: 42), .queued(from: 0))
        // A move queued to an ID the app has since left.
        XCTAssertEqual(AppNetwork.state(of: board(on: 7, queued: 9), appID: 42), .other(7))
        XCTAssertEqual(AppNetwork.state(of: board(on: 42, queued: 9), appID: 42), .leaving(to: 9))
    }

    /// It is where its owner has it: not to be moved with the user's own.
    func testAnotherOwnersBoardStaysOnItsNetwork() {
        func state(_ board: KnownDevice) -> AppNetwork.BoardState { AppNetwork.state(of: board, appID: 42, isAnothers: true) }
        XCTAssertEqual(state(board(on: 7)), .anothers(7))
        XCTAssertFalse(state(board(on: 7)).needsMove)
        XCTAssertEqual(state(board(on: 42)), .on)
        // One that the user has set to move.
        XCTAssertEqual(state(board(on: 7, queued: 42)), .queued(from: 7))
    }

    /// "Move all devices" acts on the boards My Devices marks as on another
    /// network: one rule, said twice.
    func testWhatNeedsAMoveIsWhatMyDevicesMarks() {
        for appID: UInt8 in [1, 42, 255] {
            for on: UInt8 in [0, 1, 7, 42, 255] {
                for queued: UInt8? in [nil, 1, 7, 42, 255] {
                    for read in [true, false] {
                        let rec = board(on: on, queued: queued, read: read)
                        XCTAssertEqual(AppNetwork.state(of: rec, appID: appID).needsMove, rec.isOffNetwork(appID),
                                       "app \(appID), on \(on), queued \(String(describing: queued)), read \(read)")
                    }
                }
            }
        }
    }
}
