//
//  LoraRegionSync.swift
//  TinkerRocketApp
//
//  Keeps the base station and a rocket that are both on Bluetooth in one LoRa
//  region. On two regions they sit on different channels and never hear each
//  other, and neither can say so over LoRa (bench 2026-12-28: base station
//  picked to IREC, rocket on US). Bluetooth reaches both.
//
//  The rule is `step`, played from tests_cpp/fixtures/app_behavior/
//  lora_region_sync.json by both apps; the Android twin is `LoraRegionSync` in
//  :core:session. Change both or none.
//
//   - A region picked by hand wins and goes to the board on Automatic.
//   - Both on Automatic: nothing to do. The base station finds the rocket and
//     follows it (firmware, serviceRegionSweep).
//   - The user is asked when both were picked, when the base station's pick is
//     not one of the channels allowed where the rocket is (a pick left over
//     from another country), and when the rocket is armed or has landed.
//   - Never in flight, and never between two networks: that is another pair.
//

import Combine
import Foundation

enum LoraRegionSync {

    struct Board: Equatable {
        var network: UInt8
        /// In force ("lrg"); nil: firmware from before regions, or no readback yet.
        var region: UInt8?
        /// The user's pick ("lro"); 0 = Automatic.
        var pick: UInt8 = LoraRegion.none
        /// A rocket's flight state.
        var state = ""
        /// Base station: the region it last heard a rocket report ("lrr").
        var heard: UInt8?
    }

    /// What the app last sent for a rocket and its base station.
    struct Tried: Equatable {
        var code: UInt8
        var seconds: TimeInterval
    }

    enum End: Equatable { case station, rocket }

    enum Step: Equatable {
        case none
        /// Sent; the answer is not in yet.
        case wait
        case send(to: End, code: UInt8)
        /// Only the user can choose. Each value is what that button sends.
        case ask(station: UInt8, rocket: UInt8)
        /// A board kept its region: its firmware has no such region.
        case refused(by: End, code: UInt8, rocket: UInt8)
        /// The rocket is not on Bluetooth; the base station heard it elsewhere.
        case relayed(heard: UInt8)
    }

    /// A board answers a pick with its settings within a second or two.
    static let answerSeconds: TimeInterval = 6

    static func step(station: Board, rocket: Board?, tried: Tried?) -> Step {
        guard let own = station.region else { return .none }
        guard let rocket else {
            guard station.pick != LoraRegion.none, let heard = station.heard,
                  heard != LoraRegion.none, heard != own else { return .none }
            return .relayed(heard: heard)
        }
        guard let theirs = rocket.region, theirs != own, station.network == rocket.network else { return .none }
        let mayMove: Bool
        switch rocket.state {
        case "READY", "INITIALIZATION": mayMove = true
        case "PRELAUNCH", "LANDED": mayMove = false
        default: return .none
        }
        let ask = Step.ask(station: station.pick, rocket: rocket.pick)
        let to: End, code: UInt8
        switch (station.pick != LoraRegion.none, rocket.pick != LoraRegion.none) {
        case (false, false): return .none
        case (true, true):
            // The same pick: one of them has yet to act on it.
            return station.pick == rocket.pick ? .wait : ask
        case (true, false):
            guard allowed(station.pick, where: theirs) else { return ask }
            (to, code) = (.rocket, station.pick)
        case (false, true): (to, code) = (.station, rocket.pick)
        }
        guard mayMove else { return ask }
        if let tried, tried.code == code {
            return tried.seconds < answerSeconds ? .wait : .refused(by: to, code: code, rocket: rocket.pick)
        }
        return .send(to: to, code: code)
    }

    /// Is every channel of `pick` inside the bands of the region the rocket is
    /// in? A rocket with no region has nothing to say against it.
    static func allowed(_ pick: UInt8, where region: UInt8) -> Bool {
        guard region != LoraRegion.none else { return true }
        guard let p = LoraRegion.profile(pick), let here = LoraRegion.profile(region) else { return false }
        let bands = here.fixedBands + here.hopBands
        return p.rendezvousBwKHz <= Double(here.maxBwKHz) && p.fixedBands.allSatisfy { b in
            bands.contains { $0.loMHz <= b.loMHz + LoraRegion.edgeSlackMHz && $0.hiMHz >= b.hiMHz - LoraRegion.edgeSlackMHz }
        }
    }
}

/// The words. Android: `LoraRegionSyncText`, the same.
enum LoraRegionSyncText {
    private static func name(_ code: UInt8) -> String { LoraRegion.name(code) ?? "another region" }

    static func moved(_ who: String, to code: UInt8, match other: String) -> String {
        "\(who) switched to the \(name(code)) region to match \(other)."
    }
    static func differ(station: String, stationRegion: UInt8, rocket: String, rocketRegion: UInt8) -> String {
        "\(station) is on the \(name(stationRegion)) region and \(rocket) on \(name(rocketRegion)), so they can\u{2019}t hear each other."
    }
    static func refused(_ who: String, code: UInt8, other: String) -> String {
        "\(who) can\u{2019}t switch to the \(name(code)) region, so it can\u{2019}t hear \(other). Update its firmware, or use one region both have."
    }
    static func relayed(station: String, stationRegion: UInt8, heard: UInt8) -> String {
        "A rocket is on the \(name(heard)) region and \(station) on \(name(stationRegion)), so they can\u{2019}t hear each other. Connect to the rocket too and the app matches them."
    }
    static func use(_ region: UInt8) -> String { "Use \(name(region))" }
}

/// Runs the rule for the connected boards and says what it did.
final class LoraRegionSyncer: ObservableObject {
    // Workaround for swiftlang/swift#87316 (see BLEFleet).
    nonisolated deinit {}

    struct Choice: Equatable, Identifiable {
        let title: String
        let code: UInt8
        var id: String { title }
    }

    struct Notice: Equatable, Identifiable {
        let id: String
        let text: String
        let warn: Bool
        var choices: [Choice] = []
    }

    @Published private(set) var notices: [Notice] = []

    /// How long "switched to …" stays.
    static let movedSeconds: TimeInterval = 30

    private struct Sent { var code: UInt8; var at: Date; var to: LoraRegionSync.End; var asked = false }
    /// By the two boards of this connection: a board that reconnects is a new
    /// BLEDevice, and is tried again.
    private var sent: [String: Sent] = [:]
    private var moved: [String: (notice: Notice, at: Date)] = [:]

    func run(_ devices: [BLEDevice], now: Date = Date()) {
        let up = devices.filter { $0.isConnected && $0.rocketConfig != nil && !$0.unitID.isEmpty }
        let stations = up.filter(\.isBaseStation)
        // With two base stations the app can't tell which one a rocket is for.
        guard stations.count == 1, let bs = stations.first else { return publish([]) }
        let rockets = up.filter { !$0.isBaseStation }
        let own = board(bs)
        var out: [Notice] = []

        if !devices.contains(where: { $0.isConnected && !$0.isBaseStation }) {
            if case .relayed(let heard) = LoraRegionSync.step(station: own, rocket: nil, tried: nil) {
                out.append(Notice(id: "relayed", text: LoraRegionSyncText.relayed(
                    station: bs.displayName, stationRegion: own.region ?? 0, heard: heard), warn: true,
                    choices: [Choice(title: LoraRegionSyncText.use(heard), code: LoraRegion.none)]))
            }
        }
        for r in rockets {
            let key = "\(ObjectIdentifier(bs).hashValue)/\(ObjectIdentifier(r).hashValue)"
            let theirs = board(r)
            if let s = sent[key], own.region != nil, own.region == theirs.region, own.region == s.code {
                let (who, other) = s.to == .rocket ? (r, bs) : (bs, r)
                moved[key] = (Notice(id: key, text: LoraRegionSyncText.moved(who.displayName, to: s.code,
                                                                            match: other.displayName), warn: false), now)
                sent[key] = nil
            }
            let tried = sent[key].map { LoraRegionSync.Tried(code: $0.code, seconds: now.timeIntervalSince($0.at)) }
            let choices = { (station: UInt8, rocket: UInt8) in
                [Choice(title: LoraRegionSyncText.use(own.region ?? 0), code: station),
                 Choice(title: LoraRegionSyncText.use(theirs.region ?? 0), code: rocket)]
            }
            switch LoraRegionSync.step(station: own, rocket: theirs, tried: tried) {
            case .none, .relayed: break
            case .wait:
                // The app shows its own pick until the board answers: past the
                // time an answer takes, ask for it.
                if let s = sent[key], !s.asked, now.timeIntervalSince(s.at) >= LoraRegionSync.answerSeconds {
                    sent[key]?.asked = true
                    (s.to == .rocket ? r : bs).requestConfig()
                }
            case .send(let to, let code):
                sent[key] = Sent(code: code, at: now, to: to)
                moved[key] = nil
                (to == .rocket ? r : bs).sendLoRaRegionOverride(code)
            case .ask(let station, let rocket):
                out.append(Notice(id: key, text: LoraRegionSyncText.differ(
                    station: bs.displayName, stationRegion: own.region ?? 0,
                    rocket: r.displayName, rocketRegion: theirs.region ?? 0), warn: true,
                    choices: choices(station, rocket)))
            case .refused(let by, let code, let rocket):
                let (who, other) = by == .rocket ? (r, bs) : (bs, r)
                // The region the refusing board keeps is the one both have.
                let keep = by == .rocket ? choices(0, rocket)[1] : choices(own.pick, 0)[0]
                out.append(Notice(id: key, text: LoraRegionSyncText.refused(who.displayName, code: code,
                                                                           other: other.displayName),
                                  warn: true, choices: [keep]))
            }
            if let m = moved[key], own.region == theirs.region, now.timeIntervalSince(m.at) < Self.movedSeconds {
                out.append(m.notice)
            }
        }
        publish(out)
    }

    /// A button: the region goes to every connected board, as a pick in
    /// Settings does.
    func choose(_ choice: Choice, _ devices: [BLEDevice]) {
        guard let bs = devices.first(where: { $0.isConnected && $0.isBaseStation }) else { return }
        sent = [:]
        BLEDevice.sendLoRaRegionOverride(choice.code, first: bs, others: devices)
        notices = []
    }

    private func board(_ d: BLEDevice) -> LoraRegionSync.Board {
        let cfg = d.rocketConfig
        return .init(network: d.networkID, region: cfg?.loraRegion,
                     pick: cfg?.loraRegionOverride ?? LoraRegion.none,
                     state: d.telemetry.state, heard: cfg?.loraRocketRegion)
    }

    private func publish(_ n: [Notice]) { if n != notices { notices = n } }
}
