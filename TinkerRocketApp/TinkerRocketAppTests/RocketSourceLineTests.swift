//
//  RocketSourceLineTests.swift
//  TinkerRocketAppTests
//
//  The rocket section header's transport line.  "Last seen" shows only once
//  nothing hears the rocket, and then names the link that heard it last
//  (LoRa through a base station, or Bluetooth from its My Devices record)
//  and how long ago.  It used to ride the board/firmware line as "last seen
//  over Bluetooth 2 days ago" even while LoRa heard the rocket live.
//

import XCTest
@testable import TinkerRocketApp

final class RocketSourceLineTests: XCTestCase {

    private let day: TimeInterval = 86_400

    /// A rocket heard only through base station "TR-B-Ridge", last at `heard`.
    private func relayed(heard: Date) -> RocketSubject {
        let bs = BLEDevice(peripheral: nil, name: "TR-B-Ridge")
        let remote = RemoteRocket(baseStationDeviceID: UUID(), rocketID: 1, unitName: "Booster")
        remote.lastSeen = heard
        return RocketSubject(id: .known(RocketKey(networkID: 0, rocketID: 1)), name: "Booster",
                             direct: nil, relays: [RelayPath(baseStation: bs, remote: remote)])
    }

    private func line(_ s: RocketSubject, bt: Date?, at now: Date) -> String {
        RocketSectionHeader.sourceLine(for: s, bluetoothSeen: bt, now: now)
    }

    func testHeardOverLoRa_noLastSeen_whateverTheBluetoothRecordSays() {
        let heard = Date()
        let s = relayed(heard: heard)
        for bt in [heard.addingTimeInterval(-2 * day), heard.addingTimeInterval(-1),
                   heard.addingTimeInterval(0.5), nil] {
            XCTAssertEqual(line(s, bt: bt, at: heard.addingTimeInterval(1)), "via TR-B-Ridge")
            XCTAssertEqual(line(s, bt: bt, at: heard.addingTimeInterval(10)), "via TR-B-Ridge · 10 s ago")
        }
    }

    func testLost_namesTheLinkThatHeardItLast_andHowLongAgo() {
        let heard = Date()
        let s = relayed(heard: heard)
        let lost = heard.addingTimeInterval(180)
        XCTAssertEqual(line(s, bt: heard.addingTimeInterval(-2 * day), at: lost),
                       "via TR-B-Ridge · lost, last seen over LoRa 3 minutes ago")
        XCTAssertEqual(line(s, bt: lost.addingTimeInterval(-60), at: lost),
                       "via TR-B-Ridge · lost, last seen over Bluetooth 1 minute ago")
        XCTAssertEqual(line(s, bt: heard, at: lost),
                       "via TR-B-Ridge · lost, last seen over LoRa 3 minutes ago",
                       "a tie goes to the link the section is on")
        XCTAssertEqual(line(s, bt: nil, at: lost),
                       "via TR-B-Ridge · lost, last seen over LoRa 3 minutes ago")
    }

    func testLastSeenText_namesTheLaterLink() {
        let now = Date()
        XCTAssertNil(RocketSectionHeader.lastSeenText(lora: nil, bluetooth: nil, now: now))
        XCTAssertEqual(RocketSectionHeader.lastSeenText(lora: now.addingTimeInterval(-120),
                                                        bluetooth: nil, now: now),
                       "last seen over LoRa 2 minutes ago")
        XCTAssertEqual(RocketSectionHeader.lastSeenText(lora: nil,
                                                        bluetooth: now.addingTimeInterval(-2 * day), now: now),
                       "last seen over Bluetooth 2 days ago")
        XCTAssertEqual(RocketSectionHeader.lastSeenText(lora: now.addingTimeInterval(-120),
                                                        bluetooth: now.addingTimeInterval(-30), now: now),
                       "last seen over Bluetooth 30 seconds ago")
        XCTAssertEqual(RocketSectionHeader.lastSeenText(lora: now.addingTimeInterval(-120),
                                                        bluetooth: now.addingTimeInterval(-3 * 3_600), now: now),
                       "last seen over LoRa 2 minutes ago")
    }
}
