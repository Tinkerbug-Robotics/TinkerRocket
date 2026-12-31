//
//  PinnedRow.swift
//  TinkerRocketApp
//
//  What the three lines of a rocket's pinned row say, from its newest frame:
//  name, phase and how old the data is; the one thing that matters in this
//  phase; and four slots (Pyro, Battery, GNSS, Log).  Pure rules, no views:
//  `PinnedRowsView` only draws them.
//
//  Android twin: PinnedRow.kt.  Both apps run the cases in
//  tests_cpp/fixtures/app_behavior/pinned_rows.json, words included.
//

import Foundation

struct PinnedRow: Equatable {

    /// One of the four slots of line 3.
    struct Slot: Equatable {
        let text: String
        let level: StatusLevel
        init(_ text: String, _ level: StatusLevel = .neutral) {
            self.text = text
            self.level = level
        }
    }

    /// How far off the rocket is, seen from the phone.
    struct Away: Equatable {
        let distanceM: Double
        let bearingDeg: Double
    }

    /// Line 2, which changes with the phase.
    enum Headline: Equatable {
        case verdict(PadVerdict)
        /// Above the ground, and up (+) or down.
        case flight(altitudeM: Double?, rateMps: Double?)
        case recovery(Away)
    }

    let phase: DisplayPhase
    /// The rocket says that the flight is a simulated one. The row is tagged
    /// then: its phase and numbers are those of a real flight (#2157 T07-S2).
    var sim = false
    /// How old the data is, in words, and its colour: old is orange, lost red.
    let age: Slot
    let headline: Headline
    /// Also when `headline` shows something else, for the cards under the row.
    let verdict: PadVerdict
    /// The verdict is on line 2 and has reasons: a tap on the row opens them
    /// right under it.
    var opensReasons: Bool {
        guard case .verdict(let shown) = headline else { return false }
        return !shown.reasons.isEmpty
    }
    let pyro: Slot
    let battery: Slot
    let gnss: Slot
    let log: Slot

    /// - Parameters:
    ///   - away: the last fix as seen from the phone, or nil when either
    ///     position is unknown.
    ///   - powerOffSent: the link dropped after a confirmed Power Off, and
    ///     nobody has seen what came of it (`LostLink.poweringOff`). The last
    ///     frame is of before, so none of it is said.
    static func of(_ t: TelemetryData, relayed: Bool, freshness: RocketFreshness, now: Date = Date(),
                   away: Away? = nil, known: PadVerdict.Known = .init(), powerOffSent: Bool = false) -> PinnedRow {
        if powerOffSent {
            let sent = PadVerdict.powerOffSent
            return PinnedRow(phase: .powerOffSent, age: ageSlot(freshness, now: now), headline: .verdict(sent),
                             verdict: sent, pyro: Slot("Not Known", .caution), battery: Slot("—"), gnss: Slot("—"),
                             log: Slot("—"))
        }
        let phase = DisplayPhase.of(t, relayed: relayed)
        let staleAge = freshness.staleAgeSec(now: now)
        // On the ground, or out of the radio's reach: someone will walk to it.
        var down = phase == .landed
        if case .lost = freshness, phase.inFlight { down = true }
        let verdict = PadVerdict.of(t, relayed: relayed, staleAgeSec: staleAge, known: known)
        return PinnedRow(phase: phase,
                         sim: SimBanner.isTagged(t, phase: phase),
                         age: ageSlot(freshness, now: now),
                         headline: headline(t, phase: phase, down: down, away: away, verdict: verdict),
                         verdict: verdict,
                         pyro: pyroSlot(t, phase: phase, relayed: relayed, held: staleAge != nil, down: down),
                         battery: batterySlot(t),
                         gnss: gnssSlot(t, phase: phase),
                         log: logSlot(t, phase: phase))
    }

    // MARK: - Line 1

    static func ageSlot(_ freshness: RocketFreshness, now: Date) -> Slot {
        switch freshness {
        case .live:                return Slot("Now")
        case .paced(let age, _):   return Slot(RocketFreshness.ageText(age))
        case .stale(let age):      return Slot("\(RocketFreshness.ageText(age)) Old", .caution)
        case .lost(nil):           return Slot("Not Heard Yet", .stop)
        case .lost(let seen?):
            return Slot("Lost \(RocketFreshness.ageText(now.timeIntervalSince(seen)))", .stop)
        }
    }

    // MARK: - Line 2

    private static func headline(_ t: TelemetryData, phase: DisplayPhase, down: Bool,
                                 away: Away?, verdict: PadVerdict) -> Headline {
        if let away, down { return .recovery(away) }
        if phase.inFlight {
            return .flight(altitudeM: t.pressure_alt.map(Double.init), rateMps: t.altitude_rate.map(Double.init))
        }
        return .verdict(verdict)
    }

    // MARK: - Line 3

    /// `held`: the newest frame is old. On the pad an old reading is not shown
    /// as continuity at all (#297); in flight it is the last reading, and the
    /// age on line 1 says so. `down`: someone will walk to it, and through the
    /// base station this row is all they have (owner, 2026-12-28).
    static func pyroSlot(_ t: TelemetryData, phase: DisplayPhase, relayed: Bool, held: Bool, down: Bool) -> Slot {
        let enabled = PadVerdict.enabledChannels(t)
        switch phase {
        // SAFE is only said of live Bluetooth data (docs/glossary.md): once the
        // link is gone, another phone can power it on.
        case .off:     return held ? Slot("Not Known", .caution) : Slot("SAFE")
        case .waiting, .powerOffSent: return Slot("—")
        case .descent, .landed:
            if t.sim_active { return Slot("Sim") }
            if !PadVerdict.firedUnknown(t, relayed: relayed, lost: down).isEmpty {
                return down ? Slot("Treat as Live", .caution) : Slot(PyroLadder.Mark.notReported.text)
            }
            if enabled.isEmpty { return Slot("None Enabled") }
            if phase == .descent {
                let fired = PadVerdict.firedChannels(t, relayed: relayed)
                return Slot("\(enabled.filter(fired.contains).count)/\(enabled.count) FIRED")
            }
            if let live = PadVerdict.unfiredChannels(t, relayed: relayed).first {
                return Slot("CH\(live) Not Fired", .stop)
            }
            // Every one of them fired. That the board is locked too is not said here:
            // LOCKED never stands without the charge words (docs/glossary.md).
            return Slot("\(enabled.count)/\(enabled.count) FIRED")
        case .starting, .calibrating, .onPad, .boost, .coast, .unknown:
            break
        }
        guard t.hasSensorHealth else { return Slot("—") }
        if held && !phase.inFlight { return Slot("No Data") }
        if !phase.inFlight {
            for ch in 1...4 {
                if PadVerdict.wiredNotEnabled(t, channel: ch) { return Slot("CH\(ch) Not Enabled", .stop) }
                guard t.pyroHealth(channel: ch) == .bad else { continue }
                return Slot(t.pyroMeasuredContinuity(channel: ch) == .ok ? "CH\(ch) Invalid" : "CH\(ch) OPEN", .stop)
            }
            if let ch = enabled.first(where: { t.pyroHealth(channel: $0) == .degraded }) {
                return Slot("CH\(ch) Not Read", .caution)
            }
        }
        if enabled.isEmpty { return Slot("None Enabled") }
        if !phase.inFlight && PadVerdict.noFlightBattery(t) { return Slot(PyroReading.needsBattery, .caution) }
        return Slot("\(enabled.filter { t.pyroHealth(channel: $0) == .ok }.count)/\(enabled.count) CONT")
    }

    /// The charge in percent (user, 2026-12-28); the volts while the rocket
    /// sends none (a LiFePO4 pack has none), and where a percentage would
    /// mislead: a pack too high for the board would read 100%, and no pack at
    /// all 0%.
    static func batterySlot(_ t: TelemetryData) -> Slot {
        guard let volts = t.voltage else { return Slot("—") }
        let noPack = t.hasSensorHealth && t.battHealth == .na
        guard let soc = t.soc, soc.isFinite, !noPack, t.batteryHighAdvisoryText == nil else {
            return Slot(PadVerdict.voltsText(volts), level(of: t.battHealth))
        }
        return Slot(PadVerdict.percentText(soc), level(of: t.battHealth))
    }

    static func gnssSlot(_ t: TelemetryData, phase: DisplayPhase) -> Slot {
        if phase == .off || phase == .waiting || phase == .powerOffSent { return Slot("—") }
        let fix = t.num_sats > 0 ? "3D · \(t.num_sats)" : "3D"
        if t.gnssHealth != .ok {
            if t.noGnssReason == .noAnswer { return Slot("No Answer", .caution) }
            if t.noGnssReason == .leftOut { return Slot("Off", .caution) }
        }
        switch t.gnssHealth {
        // The navigation filter started without GNSS and has not taken this fix.
        case .ok:       return Slot(fix, t.gnssAbsentMode ? .caution : .neutral)
        case .degraded: return Slot(fix, .caution)
        case .bad:      return Slot("No Fix", .caution)
        case .na:       // not reported: older firmware
            if t.num_sats > 0 { return Slot(fix) }
            return t.num_sats_received ? Slot("No Fix", .caution) : Slot("—")
        }
    }

    /// The flight log starts by itself at launch, so on the pad "not
    /// recording" is right and says when it will be.
    static func logSlot(_ t: TelemetryData, phase: DisplayPhase) -> Slot {
        switch phase {
        case .off, .waiting, .powerOffSent: return Slot("—")
        case .landed:        return Slot("Ended")
        case .boost, .coast, .descent:
            if t.rocketLoggingActive { return Slot("Recording") }
            return t.flags_received ? Slot("Not Recording", .stop) : Slot("—")
        case .starting, .calibrating, .onPad, .unknown:
            if t.storageHealth == .bad { return Slot("Won't Record", .caution) }
            if t.rocketLoggingActive { return Slot("Recording") }
            return t.storageHealth == .degraded ? Slot("Space Low", .caution) : Slot("Starts at Launch")
        }
    }

    private static func level(of health: TelemetryData.SensorHealth) -> StatusLevel {
        switch health {
        case .bad:      return .stop
        case .degraded: return .caution
        case .ok, .na:  return .neutral
        }
    }
}

// MARK: - Tapping a row

/// What a tap on another rocket's row does.
///
/// The whole dashboard switches: cards, arrow, voice, the pyro test's target
/// and the rocket the base station follows (owner, 2026-12-27). Nothing may
/// show one rocket and act on another.
///
/// The base station's radio keeps every tracked rocket's hopping only while
/// three rockets' frames fit its half second (`bs_tx_slots::airtimeFits`). At
/// a slower setting it follows one, so switching away from a rocket in the
/// air can lose it. Then the tap asks first.
enum RowTap: Equatable {
    case select
    /// The rocket it would let go of is in the air.
    case confirm

    static let confirmTitle = "Switch while a rocket is in the air?"
    /// `lost`: nothing has been heard of the flying one for a minute.
    static func confirmText(flying: String, lost: Bool = false, target: String) -> String {
        "\(flying) \(lost ? "was last heard" : "is") in flight. At this radio setting the Tinker Base can follow only one rocket, so switching to"
            + " \(target) may lose \(flying)'s telemetry."
    }

    /// `followed`: the phase of the rocket the base station follows, nil when
    /// it follows none or the tapped one. `sf`, `bwKHz`, `cr`: its radio
    /// settings, nil when not read yet, which counts as slow.
    static func of(followed: DisplayPhase?, sf: Int?, bwKHz: Double?, cr: Int?) -> RowTap {
        guard let followed, followed.inFlight else { return .select }
        guard let sf, let bwKHz, let cr else { return .confirm }
        return followsAll(sf: sf, bwKHz: bwKHz, cr: cr) ? .select : .confirm
    }

    /// `bs_tx_slots::airtimeFits`: a FAST frame and its 30 ms guard, three
    /// times in 500 ms.
    static func followsAll(sf: Int, bwKHz: Double, cr: Int) -> Bool {
        let fast = LoraPadPacing.timeOnAirMs(payloadLen: LoraPadPacing.fastFrameBytes, sf: sf, bwKHz: bwKHz, cr: cr)
        return (fast + 30) * 3 <= 500
    }
}
