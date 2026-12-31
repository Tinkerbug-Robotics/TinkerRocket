//
//  BoardRecord.swift
//  TinkerRocketApp
//
//  What the app keeps about one flight computer, by its hardware ID: the
//  rocket it flies in, what it has yet to be sent, and its calibrations. The
//  same on Android. Design: docs/plans/rockets-and-devices.md.
//
//  The records are one file (RocketProfileStore), and the only thing that says
//  which rocket a board is in. A base station has none.
//

import Foundation

struct BoardRecord: Equatable {
    /// The rocket the board flies in now. nil = Unassigned.
    var rocketId: UUID? = nil
    /// The rocket an Unassigned board was last in. Shown, never used to send
    /// anything.
    var lastRocketId: UUID? = nil
    /// The groups the board has not confirmed yet: only groups its rocket owns.
    var owed: Set<ConfigGroup> = []
    /// The groups it was sent and its firmware does not have all of
    /// (`RocketConfig.hasAll`). Once it reports them its firmware is newer: what
    /// it reports then is a default, and they are sent again.
    var tooOldFor: Set<ConfigGroup> = []
    /// What the board may be sent the rocket's pyro settings over (`PyroOver`):
    /// kept while it is owed them, and from a move until it has been read.
    /// nil: it is owed none, and has been read since it was put in its rocket.
    var pyroOver: PyroOver? = nil
    /// The board's saved calibrations, tagged with its hardware ID.
    var magCal: MagCalData? = nil
    var sensorCal: SensorCalData? = nil
}

extension BoardRecord {
    /// It is owed `groups` too. When pyro is new among them, `pyroHeld` is what
    /// the board is known to hold of it; nil: not known. A board that was put in
    /// the rocket and has not been read since is sent them all the same
    /// (`PyroOver.any`).
    mutating func owe(_ groups: Set<ConfigGroup>, pyroHeld: [PyroChannelConfig]?) {
        if groups.contains(.pyro), !owed.contains(.pyro), pyroOver?.any != true {
            pyroOver = PyroOver().with(pyroHeld.map { [$0] } ?? [])
        }
        owed.formUnion(groups)
    }
}

extension BoardRecord: Codable {
    private enum CodingKeys: String, CodingKey {
        case rocketId, lastRocketId, owed, tooOldFor, pyroOver, magCal, sensorCal
    }

    /// Tolerant like RocketProfile: a missing key reads as its default.
    init(from decoder: Decoder) throws {
        let c = try decoder.container(keyedBy: CodingKeys.self)
        rocketId = try c.decodeIfPresent(UUID.self, forKey: .rocketId)
        lastRocketId = try c.decodeIfPresent(UUID.self, forKey: .lastRocketId)
        owed = Set(ConfigGroup.parse(try c.decodeIfPresent([String].self, forKey: .owed) ?? []))
        tooOldFor = Set(ConfigGroup.parse(try c.decodeIfPresent([String].self, forKey: .tooOldFor) ?? []))
        pyroOver = try? c.decodeIfPresent(PyroOver.self, forKey: .pyroOver)
        magCal = try c.decodeIfPresent(MagCalData.self, forKey: .magCal)
        sensorCal = try c.decodeIfPresent(SensorCalData.self, forKey: .sensorCal)
    }

    func encode(to encoder: Encoder) throws {
        var c = encoder.container(keyedBy: CodingKeys.self)
        try c.encodeIfPresent(rocketId, forKey: .rocketId)
        try c.encodeIfPresent(lastRocketId, forKey: .lastRocketId)
        try c.encode(ConfigGroup.ordered(owed), forKey: .owed)
        if !tooOldFor.isEmpty { try c.encode(ConfigGroup.ordered(tooOldFor), forKey: .tooOldFor) }
        try c.encodeIfPresent(pyroOver, forKey: .pyroOver)
        try c.encodeIfPresent(magCal, forKey: .magCal)
        try c.encodeIfPresent(sensorCal, forKey: .sensorCal)
    }
}

/// What a board may be sent its rocket's pyro settings over, without a question
/// (docs/plans/rockets-and-devices.md, "Pyro settings the phone has not seen").
/// A phone keeps its own rockets, and a change that waits on it for a board is
/// sent at the next connect: over what another phone set since, if nobody asks.
struct PyroOver: Equatable {
    /// A person said to send them, whatever the board holds: it was put in the
    /// rocket, or Send All.
    var any = false
    /// The pyro settings the board can hold as far as this phone knows, oldest
    /// first: the rocket's when the change was made, what the board reported
    /// when a write went out, and what was written since.
    var held: [[StoredPyroChannel]] = []

    static let anything = PyroOver(any: true)
    /// More than a board is ever sent before it confirms one.
    static let mostHeld = 8

    /// The same and `more`, without what is there already; the oldest go when
    /// there are too many.
    func with(_ more: [[PyroChannelConfig]]) -> PyroOver {
        guard !any else { return self }
        var all = held
        for channels in more.map({ $0.map(StoredPyroChannel.init) }) where !all.contains(channels) {
            all.append(channels)
        }
        return PyroOver(held: Array(all.suffix(Self.mostHeld)))
    }
}

extension PyroOver: Codable {
    private enum CodingKeys: String, CodingKey { case any, held }

    /// Settings that cannot be read are left out: what is not known to be held
    /// is asked about.
    init(from decoder: Decoder) throws {
        let c = try decoder.container(keyedBy: CodingKeys.self)
        any = (try? c.decodeIfPresent(Bool.self, forKey: .any)) ?? false
        let all = (try? c.decodeIfPresent([Lossy].self, forKey: .held)) ?? []
        held = all.compactMap(\.channels).filter { $0.count == 4 }
    }

    func encode(to encoder: Encoder) throws {
        var c = encoder.container(keyedBy: CodingKeys.self)
        if any { try c.encode(true, forKey: .any) }
        if !held.isEmpty { try c.encode(held, forKey: .held) }
    }

    private struct Lossy: Decodable {
        let channels: [StoredPyroChannel]?
        init(from decoder: Decoder) throws { channels = try? [StoredPyroChannel](from: decoder) }
    }
}

/// One pyro channel as a file holds it: `PyroChannelConfig`, field for field,
/// under the same names on Android.
struct StoredPyroChannel: Codable, Equatable {
    var enabled: Bool
    var mode: UInt8
    var value: Float
    var maxTiltDeg: UInt8
    var maxTiltEverDeg: UInt8
    var minHeightM: Float
    var minClimbMps: Float
    var untilOn: Bool
    var untilTiltDeg: UInt8
    var untilMaxDelayS: Float

    init(_ ch: PyroChannelConfig) {
        enabled = ch.enabled; mode = ch.mode; value = ch.value
        maxTiltDeg = ch.maxTiltDeg; maxTiltEverDeg = ch.maxTiltEverDeg
        minHeightM = ch.minHeightM; minClimbMps = ch.minClimbMps
        untilOn = ch.untilOn; untilTiltDeg = ch.untilTiltDeg; untilMaxDelayS = ch.untilMaxDelayS
    }

    var config: PyroChannelConfig {
        (enabled: enabled, mode: mode, value: value, maxTiltDeg: maxTiltDeg, maxTiltEverDeg: maxTiltEverDeg,
         minHeightM: minHeightM, minClimbMps: minClimbMps, untilOn: untilOn, untilTiltDeg: untilTiltDeg,
         untilMaxDelayS: untilMaxDelayS)
    }
}

/// Why a board is Unassigned, when the app took it out of its rocket by itself:
/// the prompt says it. Kept in memory only.
enum UnassignReason: Equatable {
    /// Its flight computer has no stored settings: it was erased or replaced.
    case erased
    /// Its settings were not the rocket's when an older build's store became
    /// one set of settings per rocket.
    case differed
}

/// What putting a board in a rocket does, for the prompts: the board is sent
/// the groups the rocket owns and is read for the rest, among the groups that
/// apply to it.
nonisolated struct BoardMove: Equatable {
    let sends: Set<ConfigGroup>
    let reads: Set<ConfigGroup>

    init(owned: Set<ConfigGroup>, family: BoardFamily?) {
        let applying = ConfigGroup.applying(to: family)
        sends = applying.intersection(owned)
        reads = applying.subtracting(owned)
    }
}
