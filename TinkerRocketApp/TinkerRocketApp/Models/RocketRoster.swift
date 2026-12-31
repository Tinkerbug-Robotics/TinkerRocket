//
//  RocketRoster.swift
//  TinkerRocketApp
//
//  #390: the rocket-centric model. A RocketSubject is one logical rocket,
//  merged across every link that can currently reach it — a direct BLE
//  connection and/or one or more base stations relaying it over LoRa.
//  The roster is rebuilt on demand from live BLEDevice/RemoteRocket state;
//  it holds references, not copies, so SwiftUI views observe the leaf
//  objects for per-frame updates and only re-derive the roster when the
//  set of links/rockets changes.
//
//  Identity is (networkID, rocketID) — rocket IDs are only unique within a
//  network, and two base-station/rocket pairs on different network IDs may
//  legitimately reuse the same rocket ID.
//

import Foundation
import CoreBluetooth

/// Network-scoped rocket identity. `rocketID` alone is only unique within
/// one network id, so every per-rocket cache/selection keys on the pair.
struct RocketKey: Hashable {
    let networkID: UInt8
    let rocketID: UInt8
}

/// How recently a rocket was heard from, across its best link.
/// Thresholds mirror the BS firmware's BLE_TELEMETRY_STALE_MS (3 s) so the
/// app and the base station agree on what "stale" means.
///
/// A relayed rocket on the ground in a region with an hourly airtime limit
/// sends one frame every `every` seconds (`LoraPadPacing`): up to ~80 s apart
/// at SF8 in Israel.  Between those frames it is `.paced`, not stale; it goes
/// stale once the next frame is 3 s late, and lost after three missed frames
/// (never sooner than the usual minute).  In flight the usual rule applies.
enum RocketFreshness: Equatable {
    case live
    /// Heard within its expected spacing on the ground; `every` is that spacing.
    case paced(age: TimeInterval, every: TimeInterval)
    case stale(age: TimeInterval)
    case lost(lastSeen: Date?)

    static let staleAfter: TimeInterval = 3.0
    static let lostAfter: TimeInterval = 60.0

    /// Compact age for operator-facing labels: seconds under a minute, then
    /// whole minutes.  Shared so the pinned row, the Details page
    /// and the held go/no-go all phrase the same age identically — three
    /// different renderings of "how old is this" on one screen is how an
    /// operator ends up trusting the freshest-sounding one.
    /// `.lost(lastSeen: nil)` — a rocket in the roster that has never been
    /// heard — yields a non-finite age, and `Int(Double.infinity)` TRAPS in
    /// Swift.  Callers get a word instead of a crash.
    static func ageText(_ age: TimeInterval) -> String {
        guard age.isFinite, age >= 0 else { return "unknown" }
        return age < 60 ? "\(Int(age)) s" : "\(Int(age) / 60) min"
    }

    var isLost: Bool {
        if case .lost = self { return true }
        return false
    }

    /// How much to fade the values fed by this stream.
    var cardOpacity: Double {
        switch self {
        case .live, .paced: return 1.0
        case .stale:        return 0.5
        case .lost:         return 0.35
        }
    }

    /// Age to hand the go/no-go card, or nil while live.  A paced rocket's
    /// verdict is not held: its last frame is the newest it will send until
    /// the next one is due.
    func staleAgeSec(now: Date = Date()) -> TimeInterval? {
        switch self {
        case .live, .paced:       return nil
        case .stale(let age):     return age
        case .lost(let seen):     return seen.map { now.timeIntervalSince($0) } ?? .infinity
        }
    }

    /// The same once the link has dropped: never live, no next frame is due.
    func withoutLink(lastSeen: Date?, now: Date) -> RocketFreshness {
        switch self {
        case .live, .paced:  return .stale(age: lastSeen.map { max(0, now.timeIntervalSince($0)) } ?? 0)
        case .stale, .lost:  return self
        }
    }

    /// `padGapMs`: the spacing the rocket keeps between frames right now
    /// (`LoraPadPacing.relayGapMs`); 0 = the usual rate.
    static func from(lastSeen: Date?, now: Date, padGapMs: Int = 0) -> RocketFreshness {
        guard let seen = lastSeen else { return .lost(lastSeen: nil) }
        let age = now.timeIntervalSince(seen)
        let paced = LoraPadPacing.isPaced(gapMs: padGapMs)
        let staleAfterSec = paced
            ? Double(LoraPadPacing.staleAfterMs(gapMs: padGapMs)) / 1000 : staleAfter
        let lostAfterSec = max(lostAfter, Double(LoraPadPacing.lostAfterMs(gapMs: padGapMs)) / 1000)
        if age <= staleAfterSec {
            return paced ? .paced(age: age, every: Double(padGapMs) / 1000) : .live
        }
        if age <= lostAfterSec { return .stale(age: age) }
        return .lost(lastSeen: seen)
    }
}

/// One base station currently relaying a rocket.
struct RelayPath {
    let baseStation: BLEDevice
    let remote: RemoteRocket
}

/// The transport a rocket-targeted command should take.
enum RocketCommandLink {
    case direct(BLEDevice)
    /// Send via this base station's targeted relay (BS cmd 50 → rid).
    case relay(baseStation: BLEDevice, rocketID: UInt8)
}

/// One logical rocket as the app sees it right now.
struct RocketSubject: Identifiable {
    /// Stable identity: network-scoped for identified rockets; a direct
    /// link whose config_identity readback hasn't arrived yet (rocketID 0)
    /// is provisionally identified by its peripheral so it can render as
    /// "identifying…" without colliding with anything.
    enum Identity: Hashable {
        case known(RocketKey)
        case identifying(UUID)
    }

    let id: Identity
    /// What the screens call it (`KnownDeviceStore.heardName`).
    let name: String
    let direct: BLEDevice?
    let relays: [RelayPath]
    /// Its own link, which dropped by itself, while nothing newer was heard of
    /// it (`LostLink`). Never beside `direct`.
    var lost: BLEDevice?

    /// The name one of its links gives it, or nil until one does.
    var givenName: String? { RocketRoster.givenName(direct: direct ?? lost, relays: relays) }

    var key: RocketKey? {
        if case .known(let k) = id { return k }
        return nil
    }

    /// True while only reachable through a base station.
    var isRelayOnly: Bool { direct == nil && !relays.isEmpty }

    /// Latest telemetry from the best source: a connected direct link wins,
    /// otherwise the most recently heard relay.
    var telemetry: TelemetryData? {
        if let d = direct, d.isConnected { return d.telemetry }
        return lost?.telemetry ?? freshestRelay?.remote.telemetry
    }

    var freshestRelay: RelayPath? {
        relays.max { $0.remote.lastSeen < $1.remote.lastSeen }
    }

    /// When this rocket was last heard on ANY link.
    var lastSeen: Date? {
        var candidates: [Date] = relays.map { $0.remote.lastSeen }
        if let d = direct, d.isConnected, let t = d.lastTelemetryAt {
            candidates.append(t)
        }
        if let t = lost?.lastTelemetryAt { candidates.append(t) }
        return candidates.max()
    }

    func freshness(now: Date = Date()) -> RocketFreshness {
        let freshness = RocketFreshness.from(lastSeen: lastSeen, now: now, padGapMs: padGapMs)
        // The link its newest frame came over is gone: old from the first second.
        guard lost != nil || (direct == nil && freshestRelay?.baseStation.droppedAt != nil) else { return freshness }
        return freshness.withoutLink(lastSeen: lastSeen, now: now)
    }

    /// The spacing this rocket keeps between frames right now, ms: 0 over a
    /// direct link (Bluetooth is not paced) or at the usual rate, else its
    /// freshest relay's pad spacing (`LoraPadPacing.relayGapMs`).
    var padGapMs: Int {
        if let d = direct, d.isConnected { return 0 }
        guard let relay = freshestRelay else { return 0 }
        return relay.remote.padGapMs(baseStation: relay.baseStation.rocketConfig)
    }

    /// Preferred transport for commands: a live direct BLE link
    /// unconditionally (writes work even between telemetry frames), else
    /// the foreground base station when it carries this rocket, else the
    /// relay that heard it most recently.
    func commandLink(foregroundBSID: UUID? = nil) -> RocketCommandLink? {
        if let d = direct, d.isConnected { return .direct(d) }
        // Not through a base station whose link dropped.
        let relays = relays.filter { $0.baseStation.droppedAt == nil }
        let freshestRelay = relays.max { $0.remote.lastSeen < $1.remote.lastSeen }
        // Only honour the foreground preference when one is actually set —
        // a bare `id == foregroundBSID` would match nil == nil and pick an
        // arbitrary relay instead of the freshest.
        let foreground = foregroundBSID.flatMap { fg in
            relays.first { $0.baseStation.peripheral?.identifier == fg }
        }
        guard let relay = foreground ?? freshestRelay else { return nil }
        return .relay(baseStation: relay.baseStation,
                      rocketID: relay.remote.rocketID)
    }
}

enum RocketRoster {

    /// Build the merged roster from the currently connected links.
    /// Pure with respect to its inputs so it can be unit-tested by
    /// constructing peripheral-less BLEDevices.
    ///
    /// Keys are derived from the LIVE networkID on each device, so an
    /// entry migrates from (0, rid) to (nid, rid) when the identity
    /// readback lands — the roster never splits one rocket in two.
    ///
    /// `knownDevices`: My Devices, for the name of a board that no link has
    /// given one yet.
    ///
    /// `lost`: the boards whose link dropped, with what they said last.
    static func build(devices: [BLEDevice], lost: [LostLink] = [],
                      knownDevices: KnownDeviceStore) -> [RocketSubject] {
        var direct: [RocketKey: BLEDevice] = [:]
        var identifying: [(UUID, BLEDevice)] = []
        var relays: [RocketKey: [RelayPath]] = [:]

        for device in devices.filter(\.isConnected) + lost.map(\.device).filter(\.isBaseStation) {
            switch device.deviceType {
            case .rocket, .unknown:
                // .unknown still gets a provisional row: the link exists and
                // the user connected it on purpose; the role usually
                // resolves within a beat (#330).
                if device.deviceType == .rocket, device.rocketID > 0 {
                    let key = RocketKey(networkID: device.networkID,
                                        rocketID: device.rocketID)
                    direct[key] = device
                } else {
                    let pid = device.peripheral?.identifier ?? UUID()
                    identifying.append((pid, device))
                }
            case .baseStation:
                for remote in device.remoteRockets {
                    let key = RocketKey(networkID: device.networkID,
                                        rocketID: remote.rocketID)
                    relays[key, default: []].append(
                        RelayPath(baseStation: device, remote: remote))
                }
            }
        }

        // A dropped rocket, until something newer is heard of it. After Power
        // Off that takes a frame from after the drop: the last one before the
        // board restarted can come over the radio.
        var dropped: [RocketKey: BLEDevice] = [:]
        var droppedIdentifying: [(UUID, BLEDevice)] = []
        for link in lost where !link.device.isBaseStation {
            let device = link.device
            guard device.deviceType == .rocket, device.rocketID > 0 else {
                droppedIdentifying.append((link.id, device))
                continue
            }
            let key = RocketKey(networkID: device.networkID, rocketID: device.rocketID)
            let since = link.poweringOff ? link.droppedAt : device.lastTelemetryAt ?? link.droppedAt
            if direct[key] == nil, relays[key]?.contains(where: { $0.remote.lastSeen > since }) != true {
                dropped[key] = device
            }
        }

        var subjects: [RocketSubject] = []
        let knownKeys = Set(direct.keys).union(relays.keys).union(dropped.keys)
        for key in knownKeys.sorted(by: {
            ($0.networkID, $0.rocketID) < ($1.networkID, $1.rocketID)
        }) {
            let dev = direct[key]
            let paths = relays[key] ?? []
            let name = knownDevices.heardName(networkID: key.networkID, boardID: key.rocketID,
                                              name: givenName(direct: dev ?? dropped[key], relays: paths),
                                              relayedID: paths.max { $0.remote.lastSeen < $1.remote.lastSeen }?
                                                  .remote.relayedUnitID,
                                              shared: paths.contains { $0.remote.telemetry.duplicateIDSuspected })
            subjects.append(RocketSubject(id: .known(key),
                                          name: name,
                                          direct: dev,
                                          relays: paths,
                                          lost: dropped[key]))
        }
        for (id, device) in droppedIdentifying {
            subjects.append(RocketSubject(id: .identifying(id), name: device.displayName, direct: nil, relays: [],
                                          lost: device))
        }
        for (pid, device) in identifying {
            subjects.append(RocketSubject(id: .identifying(pid),
                                          name: device.displayName,
                                          direct: device,
                                          relays: []))
        }
        return subjects
    }

    /// A direct link's own name for a rocket, else the one its board sends over
    /// the radio.
    static func givenName(direct: BLEDevice?, relays: [RelayPath]) -> String? {
        if let direct, !direct.displayName.isEmpty { return direct.displayName }
        return relays.first { !$0.remote.unitName.isEmpty }?.remote.unitName
    }
}
