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
    /// The board's saved calibrations, tagged with its hardware ID.
    var magCal: MagCalData? = nil
    var sensorCal: SensorCalData? = nil
}

extension BoardRecord: Codable {
    private enum CodingKeys: String, CodingKey {
        case rocketId, lastRocketId, owed, tooOldFor, magCal, sensorCal
    }

    /// Tolerant like RocketProfile: a missing key reads as its default.
    init(from decoder: Decoder) throws {
        let c = try decoder.container(keyedBy: CodingKeys.self)
        rocketId = try c.decodeIfPresent(UUID.self, forKey: .rocketId)
        lastRocketId = try c.decodeIfPresent(UUID.self, forKey: .lastRocketId)
        owed = Set(ConfigGroup.parse(try c.decodeIfPresent([String].self, forKey: .owed) ?? []))
        tooOldFor = Set(ConfigGroup.parse(try c.decodeIfPresent([String].self, forKey: .tooOldFor) ?? []))
        magCal = try c.decodeIfPresent(MagCalData.self, forKey: .magCal)
        sensorCal = try c.decodeIfPresent(SensorCalData.self, forKey: .sensorCal)
    }

    func encode(to encoder: Encoder) throws {
        var c = encoder.container(keyedBy: CodingKeys.self)
        try c.encodeIfPresent(rocketId, forKey: .rocketId)
        try c.encodeIfPresent(lastRocketId, forKey: .lastRocketId)
        try c.encode(ConfigGroup.ordered(owed), forKey: .owed)
        if !tooOldFor.isEmpty { try c.encode(ConfigGroup.ordered(tooOldFor), forKey: .tooOldFor) }
        try c.encodeIfPresent(magCal, forKey: .magCal)
        try c.encodeIfPresent(sensorCal, forKey: .sensorCal)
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
