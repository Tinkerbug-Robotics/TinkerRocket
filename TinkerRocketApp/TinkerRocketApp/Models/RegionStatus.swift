//
//  RegionStatus.swift
//  TinkerRocketApp
//
//  How the LoRa region stands, and what to do about it: the card at the top of
//  Settings › Radio Link › Region (#2157 `GAP-U22`). The Android twin is
//  RegionStatus.kt in :core:session, with the same words; both are checked
//  against tests_cpp/fixtures/app_behavior/region_status.json.
//

import Foundation

struct RegionStatus: Equatable {
    let title: String
    let detail: String
    /// Orange: the radio is off somewhere, or two regions are in use.
    let warns: Bool

    /// What one board reports of its region. Only for one that reports a
    /// region at all, so not for firmware from before regions.
    struct Board: Equatable {
        /// The region in force ("lrg"), `LoraRegion.none` for no region yet.
        let region: UInt8
        /// "lrh": why it sends nothing although it has a region.
        var held: Int?
        /// Its own fix lies in none of the regions ("lrf" 0). A rocket only.
        var isOutside = false
        /// LoRa Telemetry is switched off ("ltxd"). A rocket only.
        var isSwitchedOff = false
    }

    static let off = "The radio is off"
    private static let pickBelow = "You can also pick one below."

    /// `heard`: the region of the rocket that the base station heard last
    /// ("lrr"), for one that is not connected itself; 0 or nil: none said.
    /// Nil where no connected board reports a region.
    static func of(station: Board?, rocket: Board?, heard: UInt8?) -> RegionStatus? {
        guard let mine = station ?? rocket else { return nil }
        let none = LoraRegion.none

        // No region: that board sends nothing.
        if station?.region == none || rocket?.region == none {
            let detail: String
            if rocket?.region == none, rocket?.isOutside == true {
                detail = "The rocket's position is in none of the regions this app knows. Pick one below."
            } else if station?.region == none, rocket?.region == none {
                detail = "The base station and the rocket have no region yet. They get one from this phone's location. "
                    + pickBelow
            } else if station?.region == none {
                detail = "The base station has no region yet. It gets one from this phone's location. " + pickBelow
            } else {
                detail = "The rocket has no region yet. It gets one when its GNSS finds its position,"
                    + " or from this phone's location. " + pickBelow
            }
            return RegionStatus(title: off, detail: detail, warns: true)
        }

        // A region, and still nothing is sent (#2030).
        for board in [station, rocket] {
            guard let board, let held = board.held, let text = heldText(held, region: board.region) else { continue }
            return RegionStatus(title: off, detail: text, warns: true)
        }

        if let station {
            let other: (who: String, region: UInt8)? =
                if let own = rocket?.region, own != station.region { ("the rocket", own) }
                else if let heard, heard != none, heard != station.region { ("a rocket", heard) }
                else { nil }
            if let other {
                let known = LoraRegion.name(station.region) != nil && LoraRegion.name(other.region) != nil
                return RegionStatus(
                    title: "Two regions in use",
                    detail: "The base station uses \(name(station.region)) and \(other.who) uses \(name(other.region)). "
                        + (known ? "Pick one region below for both." : "Update the app."),
                    warns: true)
            }
        }

        if rocket?.isSwitchedOff == true {
            let words = LoraDot.switchedOff.detail
            return RegionStatus(title: off, detail: words.why + " " + words.fix, warns: true)
        }

        guard let inUse = LoraRegion.name(mine.region) else {
            return RegionStatus(title: "Unknown region",
                                detail: "The radio is on, with a region that this app does not know. Update the app.",
                                warns: true)
        }
        let both = station != nil && (rocket != nil || (heard ?? none) != none)
        let who = both ? "The base station and the rocket both use"
            : station != nil ? "The base station uses" : "The rocket uses"
        return RegionStatus(title: "\(inUse) rules", detail: "The radio is on. \(who) this region.", warns: false)
    }

    private static func name(_ region: UInt8) -> String {
        LoraRegion.name(region) ?? "a region that this app does not know"
    }

    private static func heldText(_ why: Int, region: UInt8) -> String? {
        let name = LoraRegion.name(region) ?? "This region"
        switch why {
        case 1: return "\(name) requires listen before talk, which this radio can't do."
        case 2: return "The radio's settings do not fit \(LoraRegion.name(region) ?? "this region")."
            + " Switch the base station and the rocket off and on."
        default: return nil
        }
    }
}

extension RegionStatus.Board {
    /// Nil for a board that reports no region.
    init?(_ config: RocketConfig?, isRocket: Bool) {
        guard let config, let region = config.loraRegion else { return nil }
        self.init(region: region, held: config.loraRegionHeld,
                  isOutside: isRocket && config.loraRegionFix == 0,
                  isSwitchedOff: isRocket && config.loraTxDisabled == true)
    }
}
