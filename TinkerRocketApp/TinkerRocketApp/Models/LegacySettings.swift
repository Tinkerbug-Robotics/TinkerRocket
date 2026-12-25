//
//  LegacySettings.swift
//  TinkerRocketApp
//
//  Settings as the builds before 2026-12-22 kept them: one record per board in
//  each rocket it flew in, or a rocket's starting settings. And how a rocket's
//  records become its one set of settings (docs/plans/rockets-and-devices.md,
//  "Stores from an older build"). Pure; RocketProfileStore reads the files,
//  writes what comes out and moves the old ones away.
//

import Foundation

/// One record of an older build: the values as RocketProfile holds them, and
/// the fields that have left it.
struct LegacySettings {
    /// The config values, name, dates and recovery numbers. Owns nothing.
    var values: RocketProfile
    /// The board these were the settings of. nil = the rocket's starting
    /// settings.
    var unitID: String?
    /// nil only on a record from before rockets existed.
    var rocketId: UUID?
    /// Raw names of the groups the board had yet to be sent.
    var pendingGroups: [String] = []
    /// When the board was last read or sent these. nil = never.
    var boardReadAt: Date?
    var magCal: MagCalData?
    var sensorCal: SensorCalData?

    var queue: Set<ConfigGroup> { Set(ConfigGroup.parse(pendingGroups)) }

    /// The record is of a board that was read.
    var isRead: Bool { unitID != nil && boardReadAt != nil }

    /// When the board, or the person editing for it, last had a say here.
    /// `updatedAt` alone will not do: renaming a rocket touched every record's.
    var lastSeen: Date {
        let edited = !queue.isEmpty || boardReadAt == nil ? values.updatedAt : .distantPast
        return max(boardReadAt ?? .distantPast, edited)
    }

    /// Whether the record has a value to offer for `group`: a board that was
    /// read says what it holds; a record that was not, only what somebody set
    /// in it.
    func hasValue(for group: ConfigGroup, family: (String) -> BoardFamily?) -> Bool {
        if let unitID, isRead { return group.applies(to: family(unitID)) }
        if unitID != nil && !queue.contains(group) { return false }
        return Self.isChosen(group, in: values)
    }

    /// Whether `values` holds something else than the factory default for
    /// `group`. Four pyro channels off are the default, whatever their
    /// triggers say.
    static func isChosen(_ group: ConfigGroup, in values: RocketProfile) -> Bool {
        if group == .pyro {
            return values.pyro1Enabled || values.pyro2Enabled || values.pyro3Enabled || values.pyro4Enabled
        }
        return !group.same(values, .makeDefault(name: ""))
    }
}

extension LegacySettings: Codable {
    private enum CodingKeys: String, CodingKey {
        case lastUsedUnitID, rocketId, pendingGroups, boardReadAt, magCal, sensorCal
    }

    init(from decoder: Decoder) throws {
        values = try RocketProfile(from: decoder)
        let c = try decoder.container(keyedBy: CodingKeys.self)
        unitID = try c.decodeIfPresent(String.self, forKey: .lastUsedUnitID).flatMap { $0.isEmpty ? nil : $0 }
        rocketId = try c.decodeIfPresent(UUID.self, forKey: .rocketId)
        pendingGroups = try c.decodeIfPresent([String].self, forKey: .pendingGroups) ?? []
        boardReadAt = try c.decodeIfPresent(Date.self, forKey: .boardReadAt)
        magCal = try c.decodeIfPresent(MagCalData.self, forKey: .magCal)
        sensorCal = try c.decodeIfPresent(SensorCalData.self, forKey: .sensorCal)
    }

    func encode(to encoder: Encoder) throws {
        try values.encode(to: encoder)
        var c = encoder.container(keyedBy: CodingKeys.self)
        try c.encodeIfPresent(unitID, forKey: .lastUsedUnitID)
        try c.encodeIfPresent(rocketId, forKey: .rocketId)
        try c.encode(pendingGroups, forKey: .pendingGroups)
        try c.encodeIfPresent(boardReadAt, forKey: .boardReadAt)
        try c.encodeIfPresent(magCal, forKey: .magCal)
        try c.encodeIfPresent(sensorCal, forKey: .sensorCal)
    }
}

/// One rocket of an older build, converted.
struct ConvertedRocket {
    /// The rocket's settings: values and owned groups.
    let settings: RocketProfile
    /// The boards that stay in it, each with what it is still owed.
    let staying: [String: Set<ConfigGroup>]
    /// The boards that leave it, because the settings they hold are not the
    /// ones that became the rocket's.
    let leaving: [String]

    /// - Parameters:
    ///   - records: every record of this rocket.
    ///   - boards: the boards that were in it.
    ///   - family: what a board is, as far as the app knows.
    init(rocket: Rocket, records: [LegacySettings], boards: [String],
         family: (String) -> BoardFamily?) {
        let inOrder = records.sorted { Self.rank($0, boards: boards) < Self.rank($1, boards: boards) }

        // The first record with a value for a group sets it. The rocket owns
        // it when it is not the factory default, or when a board that was read
        // was still to be sent that very default.
        var settings = RocketProfile.makeDefault(name: rocket.name)
        settings.id = rocket.id
        var owned: Set<ConfigGroup> = []
        for g in ConfigGroup.allCases {
            guard let first = inOrder.first(where: { $0.hasValue(for: g, family: family) }) else { continue }
            g.copy(from: first.values, into: &settings)
            let queued = inOrder.contains {
                $0.isRead && $0.queue.contains(g) && $0.hasValue(for: g, family: family)
                    && g.same($0.values, first.values)
            }
            if LegacySettings.isChosen(g, in: first.values) || queued { owned.insert(g) }
        }
        settings.owned = owned

        // A value a rocket would refuse was never on a board: it is owed, so
        // that the app says why.
        let refused = owned.filter { SettingsLimits.refuses($0, settings) }
        var staying: [String: Set<ConfigGroup>] = [:]
        var leaving: [String] = []
        for unitID in boards {
            guard let record = inOrder.first(where: { $0.unitID == unitID }) else {
                if owned.isEmpty { staying[unitID] = [] } else { leaving.append(unitID) }
                continue
            }
            let applying = ConfigGroup.applying(to: family(unitID))
            let agrees = { (groups: Set<ConfigGroup>) in
                groups.allSatisfy { $0.sameOnWire(record.values, settings) }
            }
            let ownedHere = owned.intersection(applying)
            let stays = record.isRead
                ? agrees(applying)
                : ownedHere.isSubset(of: record.queue) && agrees(ownedHere)
            if stays {
                staying[unitID] = record.queue.intersection(owned).union(refused.intersection(applying))
            } else {
                leaving.append(unitID)
            }
        }
        self.settings = settings
        self.staying = staying
        self.leaving = leaving
    }

    /// The order the records are asked in: read records of boards in the
    /// rocket, never-read ones of boards in it, starting settings, other read
    /// ones, other never-read ones; a pyro channel on goes first, then the one
    /// last seen, then the smallest id.
    private static func rank(_ r: LegacySettings, boards: [String]) -> (Int, Int, Double, String) {
        let kind: Int
        if let unitID = r.unitID {
            kind = boards.contains(unitID) ? (r.isRead ? 0 : 1) : (r.isRead ? 3 : 4)
        } else {
            kind = 2
        }
        return (kind, LegacySettings.isChosen(.pyro, in: r.values) ? 0 : 1,
                -r.lastSeen.timeIntervalSinceReferenceDate, r.values.id.uuidString)
    }
}
