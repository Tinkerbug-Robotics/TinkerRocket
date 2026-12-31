//
//  FleetFirmware.swift
//  TinkerRocketApp
//
//  Three rockets, one base station: which board and firmware each rocket on
//  the dashboard runs, and whether the units disagree on the commit. A rocket
//  heard only through the base station never reports either over LoRa, so its
//  values come from the known-device registry — what the rocket said the last
//  time it was on a direct Bluetooth link.
//

import Foundation

enum FirmwareStamp {

    /// The commit part of a version stamp. Stamps read
    /// `<sha>[-dirty]<board suffix>[bench suffix]+<build date>`, for example
    /// `ee4fe786-dirty-v9-bench+20261019-1830`; only the sha says which source
    /// the image came from, so that is all the mismatch check compares. nil
    /// for an empty stamp or the out computer's "unknown" (FC unreachable).
    static func gitSha(of version: String?) -> String? {
        guard let version else { return nil }
        let trimmed = version.trimmingCharacters(in: .whitespaces)
        guard !trimmed.isEmpty, trimmed.lowercased() != "unknown" else { return nil }
        let sha = trimmed.prefix { $0 != "-" && $0 != "+" }
        return sha.isEmpty ? nil : String(sha)
    }

    /// One unit's firmware for the mismatch check: who, and the stamp.
    /// `rocket` is set on the two entries of a rocket whose own computers
    /// disagree, and names that rocket.
    struct Unit: Equatable {
        let label: String
        let version: String?
        var rocket: String? = nil
    }

    /// Where every one of these lines sends the reader. The form
    /// `pinned_rows.json` pins.
    static let whereToUpdate = "Settings › Firmware"

    /// One sentence that says which unit to update, and where, or nil when
    /// every unit that reported a version is on the same commit (or fewer
    /// than two reported) (#2157, `T10-S8`). Before this it listed the commits
    /// ("Firmware differs — ee4fe786: Base 1, Booster · ab12cd34: Dart"),
    /// which says neither. Pinned by
    /// tests_cpp/fixtures/app_behavior/firmware_mismatch.json; Android twin:
    /// `FirmwareStamp.mismatchLine`.
    ///
    ///  - A rocket whose own two computers disagree comes first: its update
    ///    did not finish, and running it again is the whole fix.
    ///  - Otherwise the units on the older firmware are named, by the build
    ///    time in the stamp. Only when every stamp has one, none is a
    ///    developer's build, and the newest commit's builds are all later than
    ///    every other's: a wrong "older" would send the reader to update the
    ///    wrong unit.
    ///  - Otherwise every unit is named, and none is called older.
    static func mismatchLine(_ units: [Unit]) -> String? {
        var order: [String] = []
        var groups: [String: [Unit]] = [:]
        for unit in units {
            guard let sha = gitSha(of: unit.version) else { continue }
            if groups[sha] == nil { order.append(sha) }
            if !(groups[sha]?.contains { $0.label == unit.label } ?? false) {
                groups[sha, default: []].append(unit)
            }
        }
        guard order.count > 1 else { return nil }
        let all = order.flatMap { groups[$0] ?? [] }

        if let rocket = all.lazy.compactMap(\.rocket).first {
            return "Firmware versions differ inside \(rocket): run its firmware update again in \(whereToUpdate)."
        }
        guard let newest = newestGroup(groups) else {
            return "Firmware versions differ: \(listed(all.map(\.label))) are not on the same release. "
                + "Update them all in \(whereToUpdate)."
        }
        let older = order.filter { $0 != newest }
        let names = older.flatMap { groups[$0] ?? [] }.map(\.label)
        let one = names.count == 1
        return "Firmware versions differ: \(listed(names)) \(one ? "is" : "are") on "
            + "\(older.count == 1 ? "an older release" : "older releases") than "
            + "\(listed((groups[newest] ?? []).map(\.label))). "
            + "Update \(one ? "it" : "them") in \(whereToUpdate)."
    }

    /// The commit whose builds are all later than every other commit's, or
    /// nil when the stamps cannot say (see `mismatchLine`).
    private static func newestGroup(_ groups: [String: [Unit]]) -> String? {
        var times: [String: (first: String, last: String)] = [:]
        for (sha, units) in groups {
            for unit in units {
                let version = unit.version ?? ""
                guard !developerMarks.contains(where: version.contains),
                      let t = RocketUpdatePlan.buildStamp(of: version) else { return nil }
                let seen = times[sha] ?? (t, t)
                times[sha] = (min(seen.first, t), max(seen.last, t))
            }
        }
        guard let newest = times.max(by: { $0.value.last < $1.value.last }) else { return nil }
        let overlaps = times.contains { $0.key != newest.key && $0.value.last >= newest.value.first }
        return overlaps ? nil : newest.key
    }

    /// A stamp with one of these is a developer's build, whose time says
    /// nothing about a release.
    private static let developerMarks = ["-dirty", "-bench"]

    /// "A", "A and B", "A, B, and C".
    private static func listed(_ names: [String]) -> String {
        guard let last = names.last else { return "" }
        switch names.count {
        case 1:  return last
        case 2:  return "\(names[0]) and \(last)"
        default: return names.dropLast().joined(separator: ", ") + ", and " + last
        }
    }

    /// The Signal card's line for packets of our own rocket that the base
    /// station could not read because the two run different firmware (#2157,
    /// `T10-S8`). Once "Protocol mismatch: 12 packets dropped. Flash the
    /// rocket and base station from the same build."
    static func unreadPacketsLine(_ count: Int) -> String {
        "The rocket and the base station are on different firmware: \(count) "
            + "\(count == 1 ? "packet" : "packets") could not be read. "
            + "Update both to the same release in \(whereToUpdate)."
    }

    /// Board + firmware for a relayed rocket's Details page, from its
    /// registry record (what the rocket said on its last Bluetooth link):
    /// "Board v9 · fw ee4fe786". nil when the record holds neither. The board
    /// is the provisioned one, falling back to the image's own board suffix.
    ///
    /// No "last seen" here: while the rocket is heard over LoRa that read as
    /// though it were not.  The page's source line says when and over which
    /// link it was last seen, once nothing hears it
    /// (`RocketLink.sourceLine`).
    static func identityLine(for rec: KnownDevice) -> String? {
        var parts: [String] = []

        let oc = rec.ocBoard ?? rec.ocFirmware.flatMap(EspImage.boardSuffix(of:))
        let fc = rec.fcBoard ?? rec.fcFirmware.flatMap(EspImage.boardSuffix(of:))
        switch (oc, fc) {
        case let (o?, f?) where o.caseInsensitiveCompare(f) != .orderedSame:
            parts.append("OC \(o) / FC \(f)")
        case let (o?, _):
            parts.append("Board \(o)")
        case let (nil, f?):
            parts.append("Board \(f)")
        case (nil, nil):
            break
        }

        let ocSha = gitSha(of: rec.ocFirmware)
        let fcSha = gitSha(of: rec.fcFirmware)
        switch (ocSha, fcSha) {
        case let (o?, f?) where o != f:
            parts.append("OC fw \(o) / FC fw \(f)")
        case let (o?, _):
            parts.append("fw \(o)")
        case let (nil, f?):
            parts.append("FC fw \(f)")
        case (nil, nil):
            break
        }

        guard !parts.isEmpty else { return nil }
        return parts.joined(separator: " · ")
    }

    /// "3 minutes ago", "2 days ago" (en_US, full style).
    static func relative(_ date: Date, now: Date) -> String {
        let f = RelativeDateTimeFormatter()
        f.unitsStyle = .full
        f.locale = Locale(identifier: "en_US")
        return f.localizedString(for: date, relativeTo: now)
    }
}
