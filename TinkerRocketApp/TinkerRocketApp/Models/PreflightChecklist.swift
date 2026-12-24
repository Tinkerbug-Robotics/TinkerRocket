//
//  PreflightChecklist.swift
//  TinkerRocketApp
//
//  Pre-flight checklist data model.  A single MASTER checklist (a template
//  of steps every rocket starts from) plus a per-rocket config that
//  references it: each rocket can exclude master steps and add its own.
//  The master is LIVE — editing a master step updates it on every rocket
//  that includes it; the per-rocket file stores only the diff (excluded
//  ids + extra items) plus the checked state of the current run.
//
//  Steps come in two kinds.  MANUAL steps are free-text items the operator
//  checks off by hand ("wadding installed", "motor retained").  AUTO steps
//  are verified by the app from live telemetry / sync state and can never
//  be hand-checked — the checklist only completes when the app has actually
//  observed the condition (camera recording, logging active, …).  A HEADING
//  is neither: a line that groups the steps under it ("At the pad"), never
//  ticked and never counted.
//
//  A RUN is one flight day's worth of ticks on one rocket, and it ends only
//  when the operator resets it.  Hand ticks stay until then.  An auto step
//  the app has seen good stays ticked too, with its time: a lost link or the
//  end of the flight changes nothing.  Only the rocket itself reporting the
//  step bad while it is still on the pad takes the tick off, and from liftoff
//  the whole list stands as it stood (docs/plans/rockets-and-devices.md,
//  "a checklist's run").
//
//  Storage schema is shared with the Android app (same JSON key names,
//  Apple-epoch dates, uppercase UUID strings) so checklists could
//  round-trip across platforms — the same contract RocketProfile keeps.
//

import Foundation

// MARK: - Item kinds

/// What a checklist step is and, for auto steps, which app-observable
/// condition satisfies it.  Raw string rides in the JSON.
enum PreflightItemKind: String, Codable, CaseIterable {
    case manual                       // operator checks it off by hand

    // Auto steps — verified from telemetry / app state, never hand-checked.
    case connected                    // rocket powered on & telemetry flowing
    case settingsSynced               // profile reconciled with the rocket (#915)
    case gnssFix                      // usable GNSS solution
    case loraRegion                   // a LoRa region in force, so the radio transmits (#2019)
    case cameraRecording              // camera reports recording
    case loggingActive                // flight logging running
    case pyroArmed                    // pyro ARM FET on
    case pyroContinuity               // continuity on every enabled channel

    // Not a step: a line that groups the steps under it.  Never ticked,
    // never counted.  An app from before headings reads it as a manual step.
    case heading

    var isAuto: Bool { self != .manual && self != .heading }
    var isHeading: Bool { self == .heading }

    /// Default title when the step is added from the auto library.  The
    /// title stays user-editable — it's just a label; `kind` drives the
    /// verification.
    var defaultTitle: String {
        switch self {
        case .manual, .heading: return ""
        case .connected:       return "Rocket powered on & connected"
        case .settingsSynced:  return "Rocket settings confirmed"
        case .gnssFix:         return "GNSS fix acquired"
        case .loraRegion:      return "LoRa region set"
        case .cameraRecording: return "Camera recording"
        case .loggingActive:   return "Flight logging active"
        case .pyroArmed:       return "Pyro channels armed"
        case .pyroContinuity:  return "Pyro continuity good"
        }
    }

    var defaultDetail: String {
        switch self {
        case .manual, .heading: return ""
        case .connected:       return "Verified from live telemetry."
        case .settingsSynced:  return "The rocket reported its settings and they match the app."
        case .gnssFix:         return "Position fix with enough satellites for a 3D solution."
        case .loraRegion:      return "The rocket has a LoRa region, so its radio transmits."
        case .cameraRecording: return "The flight computer reports the camera is recording."
        case .loggingActive:   return "The flight computer is writing the flight log."
        case .pyroArmed:       return "The shared pyro arming switch is on."
        case .pyroContinuity:  return "Every enabled channel shows continuity. Needs the flight battery: on USB power alone, every channel falsely shows continuity."
        }
    }
}

// MARK: - Items

/// One checklist step.  Lives either in the master list or in a rocket's
/// extra items; `id` is the checked-state key, so it must be stable.
struct PreflightItem: Codable, Equatable, Identifiable {
    var id: UUID = UUID()
    var title: String
    var detail: String = ""
    var kind: PreflightItemKind = .manual

    /// A step seeded from the auto library.
    static func auto(_ kind: PreflightItemKind) -> PreflightItem {
        PreflightItem(title: kind.defaultTitle, detail: kind.defaultDetail, kind: kind)
    }

    /// A heading: a line that groups the steps under it.
    static func heading(_ title: String) -> PreflightItem {
        PreflightItem(title: title, kind: .heading)
    }

    // Decode-with-defaults (the RocketProfile rule): a missing key must
    // never drop the file, and an auto kind added by a NEWER app decodes
    // as .manual here rather than failing — the step stays visible and
    // checkable instead of vanishing.
    init(from decoder: Decoder) throws {
        let c = try decoder.container(keyedBy: CodingKeys.self)
        id = try c.decodeIfPresent(UUID.self, forKey: .id) ?? UUID()
        title = try c.decodeIfPresent(String.self, forKey: .title) ?? ""
        detail = try c.decodeIfPresent(String.self, forKey: .detail) ?? ""
        let raw = try c.decodeIfPresent(String.self, forKey: .kind) ?? "manual"
        kind = PreflightItemKind(rawValue: raw) ?? .manual
    }

    init(id: UUID = UUID(), title: String, detail: String = "",
         kind: PreflightItemKind = .manual) {
        self.id = id
        self.title = title
        self.detail = detail
        self.kind = kind
    }
}

// MARK: - Master + per-rocket config

/// The master checklist: the ordered template every rocket starts from.
struct PreflightMaster: Codable, Equatable {
    var items: [PreflightItem] = []
    var updatedAt: Date = Date()
    /// The one-time move to the Step Menu model has run
    /// (PreflightStore.migrateToStepMenu). From then on a rocket with no
    /// assigned steps has none; before, it read as the whole menu.
    var stepMenuMigrated: Bool = false

    init(items: [PreflightItem] = [], updatedAt: Date = Date(), stepMenuMigrated: Bool = false) {
        self.items = items
        self.updatedAt = updatedAt
        self.stepMenuMigrated = stepMenuMigrated
    }

    init(from decoder: Decoder) throws {
        let c = try decoder.container(keyedBy: CodingKeys.self)
        // #1090: per ELEMENT, like the id arrays. A strict decode threw the
        // whole master list away on one malformed item, and PreflightStore's
        // `try?` then fell back to the built-in default master — the
        // operator's edits gone with no message.
        items = lenientItems(c, .items)
        // Same throw, same blast radius as the items above: a strict Date
        // decode loses the WHOLE master to one bad timestamp.
        updatedAt = lenientDate(c, .updatedAt) ?? Date()
        stepMenuMigrated = (try? c.decodeIfPresent(Bool.self, forKey: .stepMenuMigrated)) ?? false
    }
}

/// A rocket's diff against the master, plus the state of the current run.
/// `checked` maps item id (uppercase UUID string — JSON dictionary keys must
/// be strings) to when the operator checked it; only manual steps ever
/// appear in it.
///
/// The auto steps' side of the run, kept by `PreflightStore.record`:
/// `verified` maps an auto step's id to when the app saw it good, `lapsed`
/// maps one the rocket then reported bad on the pad to when it had last been
/// good (a step is in at most one of the two), and `launchedAt` is when the
/// app saw the rocket leave the pad.  From then the run is frozen.  All four
/// are cleared together, and only by `PreflightStore.resetRun`.
///
/// `orderedIds` is this rocket's step order, set the first time the
/// operator reorders its list.  Empty = the default order (master order,
/// extras appended).  Ids of later-added steps won't be in it — they
/// append after the custom-ordered block — and stale ids (deleted or
/// excluded steps) are simply skipped, so the order survives master
/// edits without maintenance.
struct PreflightRocketConfig: Codable, Equatable {
    var profileId: UUID
    /// The rocket's checklist: Step Menu step ids in run order
    /// (docs/plans/rockets-and-devices.md, "the Step Menu"). nil = never
    /// customized: the whole Step Menu, in menu order, later additions
    /// included. The three fields below are the pre-Step-Menu diff, read only
    /// to migrate (PreflightStore.load).
    var assignedIds: [UUID]? = nil
    var disabledMasterIds: [UUID] = []
    var extraItems: [PreflightItem] = []
    var orderedIds: [UUID] = []
    var checked: [String: Date] = [:]
    var verified: [String: Date] = [:]
    var lapsed: [String: Date] = [:]
    var launchedAt: Date? = nil
    var updatedAt: Date = Date()

    // Explicit so lenientUUIDs can name the type in its signature — the
    // synthesized CodingKeys isn't referable from other members' signatures.
    enum CodingKeys: String, CodingKey {
        case profileId, assignedIds, disabledMasterIds, extraItems, orderedIds, checked
        case verified, lapsed, launchedAt, updatedAt
    }

    /// Whether the run holds anything a reset would clear.
    var hasRunState: Bool {
        !(checked.isEmpty && verified.isEmpty && lapsed.isEmpty) || launchedAt != nil
    }

    /// The earliest tick of the run, hand-made or auto: when it began.
    var runStartedAt: Date? {
        (Array(checked.values) + Array(verified.values) + Array(lapsed.values)).min()
    }

    /// True while the pre-Step-Menu fields still hold a customization.
    var needsStepMenuMigration: Bool {
        assignedIds == nil
            && !(disabledMasterIds.isEmpty && extraItems.isEmpty && orderedIds.isEmpty)
    }

    init(profileId: UUID, assignedIds: [UUID]? = nil, disabledMasterIds: [UUID] = [],
         extraItems: [PreflightItem] = [], orderedIds: [UUID] = [],
         checked: [String: Date] = [:], verified: [String: Date] = [:],
         lapsed: [String: Date] = [:], launchedAt: Date? = nil,
         updatedAt: Date = Date()) {
        self.profileId = profileId
        self.assignedIds = assignedIds
        self.disabledMasterIds = disabledMasterIds
        self.extraItems = extraItems
        self.orderedIds = orderedIds
        self.checked = checked
        self.verified = verified
        self.lapsed = lapsed
        self.launchedAt = launchedAt
        self.updatedAt = updatedAt
    }

    init(from decoder: Decoder) throws {
        let c = try decoder.container(keyedBy: CodingKeys.self)
        profileId = try c.decode(UUID.self, forKey: .profileId)
        // Absent = never customized; present decodes leniently like the rest.
        assignedIds = c.contains(.assignedIds) ? Self.lenientUUIDs(c, .assignedIds) : nil
        // Id arrays decode LENIENTLY, per entry (Android decodeUuidList
        // parity): [UUID].self would throw on one malformed element and
        // PreflightStore.load() then discards the WHOLE config — exclusions,
        // extras, checked state all lost for one bad string.
        disabledMasterIds = Self.lenientUUIDs(c, .disabledMasterIds)
        // #1090: the id arrays either side of this line have decoded leniently
        // since the port; this one threw, and PreflightStore.load() swallows
        // the throw with `continue` — so ONE malformed id reverted that
        // airframe to the untouched master list, losing its exclusions, extra
        // steps, run order and checked state silently. A malformed item is
        // DROPPED rather than repaired with a fresh UUID (Android did that,
        // and an item with a new identity no longer matches its own `checked`
        // and `orderedIds` entries — it is present but inert); Android drops
        // it too since #1090.
        extraItems = lenientItems(c, .extraItems)
        orderedIds = Self.lenientUUIDs(c, .orderedIds)
        // The last two strict decodes in this struct, closed for the same
        // reason as the arrays above: [String: Date] throws on ONE malformed
        // timestamp, and load()'s `continue` then reverts that airframe to the
        // untouched master list — exclusions, extras, order and every tick
        // gone with no message.  Android never could: PreflightCodec.dateMs
        // takes a fallback instead of failing, so a bad value costs a step its
        // clock reading, never its tick.
        checked = Self.lenientChecked(c, .checked)
        // The auto steps' record decodes the same way, and a file from before
        // it has none: every key absent reads as nothing recorded.
        verified = Self.lenientChecked(c, .verified)
        lapsed = Self.lenientChecked(c, .lapsed)
        launchedAt = lenientDate(c, .launchedAt)
        updatedAt = lenientDate(c, .updatedAt) ?? Date()
    }

    /// A UUID array where malformed or non-string entries are skipped, and
    /// a wrong-typed value for the whole key yields [] — never a throw.
    private static func lenientUUIDs(_ c: KeyedDecodingContainer<CodingKeys>,
                                     _ key: CodingKeys) -> [UUID] {
        let raw = (try? c.decodeIfPresent([FailableUUID].self, forKey: key)) ?? nil
        return raw?.compactMap(\.value) ?? []
    }

    /// Checked state where a malformed timestamp costs that step its CLOCK
    /// READING, never its tick: the key survives with a fallback of now, which
    /// is what Android's dateMs already did.  The tick is the fact the pad
    /// cares about; when it was made is decoration.  A wrong-typed value for
    /// the whole key yields [:] — never a throw.
    private static func lenientChecked(_ c: KeyedDecodingContainer<CodingKeys>,
                                       _ key: CodingKeys) -> [String: Date] {
        let raw = (try? c.decodeIfPresent([String: FailableDate].self, forKey: key)) ?? nil
        return raw?.mapValues { $0.value ?? Date() } ?? [:]
    }

    func isChecked(_ itemId: UUID) -> Bool {
        checked[itemId.uuidString] != nil
    }

    /// Forget one step's part of the run (it left the list, or the menu).
    mutating func dropRunState(of itemId: UUID) {
        checked.removeValue(forKey: itemId.uuidString)
        verified.removeValue(forKey: itemId.uuidString)
        lapsed.removeValue(forKey: itemId.uuidString)
    }
}

/// Per-entry tolerant UUID decode: a malformed string or non-string entry
/// decodes as nil (skipped by the caller) instead of throwing and taking
/// the whole file down with it.
private struct FailableItem: Decodable {
    let value: PreflightItem?
    init(from decoder: Decoder) { value = try? PreflightItem(from: decoder) }
}

/// #1090: drop only the malformed element, never the whole array. Free and
/// generic because both PreflightMaster and PreflightRocketConfig decode item
/// arrays and each has its own CodingKeys.
private func lenientItems<K: CodingKey>(_ c: KeyedDecodingContainer<K>,
                                        _ key: K) -> [PreflightItem] {
    let raw = (try? c.decodeIfPresent([FailableItem].self, forKey: key)) ?? nil
    return raw?.compactMap(\.value) ?? []
}

/// Per-entry tolerant Date decode: a malformed or wrong-typed value decodes
/// as nil (the caller defaults it) instead of throwing.
private struct FailableDate: Decodable {
    let value: Date?
    init(from decoder: Decoder) {
        // Through the container, not Date(from:), so a date decoding strategy
        // set on the decoder is still honoured.
        value = (try? decoder.singleValueContainer())
            .flatMap { try? $0.decode(Date.self) }
    }
}

/// A date that never throws: missing, null or malformed all yield nil for the
/// caller to default.  Android parity — PreflightCodec.dateMs takes a fallback
/// rather than failing the file.  Free and generic because both
/// PreflightMaster and PreflightRocketConfig decode one.
private func lenientDate<K: CodingKey>(_ c: KeyedDecodingContainer<K>,
                                       _ key: K) -> Date? {
    let raw = (try? c.decodeIfPresent(FailableDate.self, forKey: key)) ?? nil
    return raw?.value
}

private struct FailableUUID: Decodable {
    let value: UUID?
    init(from decoder: Decoder) {
        let s = (try? decoder.singleValueContainer())
            .flatMap { try? $0.decode(String.self) }
        value = s.flatMap(UUID.init(uuidString:))
    }
}

// MARK: - Effective list + progress

/// What the app can see of one AUTO step right now, from live app state
/// alone.  `PreflightAutoState` joins it with what the run has recorded.
enum PreflightAutoStatus: Equatable {
    case satisfied
    /// The rocket (or the settings sync with it) says the condition is not
    /// met; the string says what's missing.
    case pending(String)
    /// Nothing to judge by right now: no link, no telemetry yet, settings not
    /// read.  The string says which.  Not evidence against the step.
    case waiting(String)
    /// The step doesn't apply to this rocket (e.g. no camera configured).
    /// Counts as done — an inapplicable step must not block completion.
    case notApplicable(String)

    /// Whether this status alone counts toward completion.
    var countsAsDone: Bool {
        switch self {
        case .satisfied, .notApplicable: return true
        case .pending, .waiting:         return false
        }
    }
}

/// How one AUTO step stands in the current run: what the app sees now joined
/// with what the run has recorded (`PreflightChecklist.autoState`).
enum PreflightAutoState: Equatable {
    /// Good right now; `since` is when the run first saw it good, once recorded.
    case good(since: Date?)
    /// Seen good at `since` and nothing has said otherwise: the tick stands
    /// while the app cannot look (no link, flight over).  `note` says why not.
    case held(since: Date, note: String?)
    /// Seen good at `wasGood`, then the rocket reported it bad on the pad.
    case lapsed(wasGood: Date, reason: String)
    /// Not seen good in this run; the string says what's missing.
    case pending(String)
    case notApplicable(String)

    var countsAsDone: Bool {
        switch self {
        case .good, .held, .notApplicable: return true
        case .lapsed, .pending:            return false
        }
    }
}

/// What one look at the live rocket adds to a run's record
/// (`PreflightChecklist.observe`, written by `PreflightStore.record`).
struct PreflightObservation: Equatable {
    /// Auto steps good now that the run does not hold as good.
    var verified: [UUID] = []
    /// Auto steps the run holds as good that the rocket now reports bad.
    var lapsed: [UUID] = []
    /// The rocket has left the pad: the run freezes.
    var launched = false

    var isEmpty: Bool { verified.isEmpty && lapsed.isEmpty && !launched }
}

/// A rocket's checklist split at its headings, for the run screen.
struct PreflightSection: Equatable, Identifiable {
    /// nil for the steps above the first heading.
    var heading: PreflightItem?
    var steps: [PreflightItem]

    var id: UUID { heading?.id ?? Self.leadingId }
    private static let leadingId = UUID(uuidString: "00000000-0000-0000-0000-000000000000")!
}

/// Everything the auto evaluation can see.  Bundled so the pure functions
/// stay unit-testable without a live BLE stack.
struct PreflightAutoContext {
    var isConnected: Bool = false
    var hasTelemetry: Bool = false
    /// Base-station relay link: some signals never ride LoRa (settings
    /// sync is a direct-BLE flow), so the affected steps go N/A instead
    /// of pending forever.
    var isRelay: Bool = false
    var telemetry: TelemetryData = TelemetryData()
    var syncState: ActiveRocketSyncer.SyncState = .idle
    var profile: RocketProfile? = nil
    /// The flight computer's guidance on/off against the profile's.
    var guidance: GuidanceStateCheck = .notApplicable
    /// Whether the rocket's board has a camera port (AppFeatures.camera). A
    /// profile defaults to RunCam, so without this a Beetle, which has no
    /// camera, would wait on "Not recording" forever.
    var cameraAvailable: Bool = true
    /// The rocket's own settings have been read over the direct link.
    var rocketConfigRead: Bool = false
    /// "lrg" in those settings: the LoRa region in force, 0 = none (its
    /// transmitter is off). nil once read: firmware from before regions.
    var loraRegion: UInt8? = nil
}

struct PreflightProgress: Equatable {
    var done: Int = 0
    var total: Int = 0
    var isComplete: Bool { total > 0 && done == total }
}

enum PreflightChecklist {

    /// A rocket's effective checklist: master items minus the ones this
    /// rocket excludes, plus the rocket's own extras — in the rocket's
    /// custom order when it has one, else master order with extras appended.
    static func effectiveItems(master: PreflightMaster,
                               config: PreflightRocketConfig?) -> [PreflightItem] {
        // No list of its own: none once the Step Menu model is in (a new
        // rocket starts empty); the whole menu before the one-time move.
        let untouched = master.stepMenuMigrated ? [] : master.items
        guard let config else { return untouched }
        if let assigned = config.assignedIds {
            let byId = Dictionary(master.items.map { ($0.id, $0) }, uniquingKeysWith: { a, _ in a })
            var seen = Set<UUID>()
            return assigned.compactMap { id in
                guard seen.insert(id).inserted else { return nil }
                return byId[id]
            }
        }
        guard config.needsStepMenuMigration else { return untouched }
        let disabled = Set(config.disabledMasterIds)
        let base = master.items.filter { !disabled.contains($0.id) } + config.extraItems
        return applyOrder(base, orderedIds: config.orderedIds)
    }

    /// Sort `items` by their position in `orderedIds`.  Ids not listed
    /// (steps added after the order was saved) append after the ordered
    /// block in their base order; listed ids with no matching item
    /// (deleted or excluded steps) are skipped.  An empty order is the
    /// identity — the base order stands.
    static func applyOrder(_ items: [PreflightItem],
                           orderedIds: [UUID]) -> [PreflightItem] {
        guard !orderedIds.isEmpty else { return items }
        var position: [UUID: Int] = [:]
        for (idx, id) in orderedIds.enumerated() where position[id] == nil {
            position[id] = idx
        }
        // Partition rather than sort: base order must be PRESERVED for the
        // unlisted tail, and a single sort with a synthetic "infinity" key
        // wouldn't be documented-stable across both halves.
        let listed = items.filter { position[$0.id] != nil }
            .sorted { position[$0.id]! < position[$1.id]! }
        let unlisted = items.filter { position[$0.id] == nil }
        return listed + unlisted
    }

    /// Live status of one auto step; nil for manual steps and headings.
    ///
    /// `.pending` is the rocket saying the condition is not met; `.waiting`
    /// is the app having nothing to judge by.  The difference decides whether
    /// a tick the run already holds comes off (`autoState`).
    static func autoStatus(_ kind: PreflightItemKind,
                           in ctx: PreflightAutoContext) -> PreflightAutoStatus? {
        guard kind.isAuto else { return nil }

        // Everything below reads telemetry — without a link there is
        // nothing to verify against.
        guard ctx.isConnected else { return .waiting("Not connected") }

        switch kind {
        case .manual, .heading:
            return nil

        case .connected:
            return ctx.hasTelemetry ? .satisfied : .waiting("Waiting for telemetry")

        case .settingsSynced:
            if ctx.isRelay { return .notApplicable("Needs a direct connection") }
            // Read and adopted is not enough when the rocket will fly
            // something else: a guidance send can be lost after the adopt,
            // and the profile then shows a guidance the flight computer does
            // not hold (GTV Blue, 2026-11-01).  Unverified does not block —
            // older out computers never say — the header carries that line.
            if ctx.guidance.isMismatch, let line = ctx.guidance.message {
                return .pending(line)
            }
            switch ctx.syncState {
            // #915: adopted means the app read the rocket's own settings and
            // brought the profile into line — app and vehicle agree, which is
            // exactly what this step asks.  The changed groups are surfaced
            // as their own line, not as a blocked checklist item.
            case .synced, .adopted:   return .satisfied
            case .noProfile: return .waiting("No active rocket selected")
            // A send the rocket did not take: the app and it disagree.
            case .failed(let reason): return .pending(reason)
            default:         return .waiting("Rocket settings not read yet")
            }

        case .gnssFix:
            guard ctx.hasTelemetry else { return .waiting("Waiting for telemetry") }
            let t = ctx.telemetry
            // Same usability bar as the map's latched fix (LastValidRocketFix):
            // a real position and enough satellites for a 3D solution.
            if let lat = t.latitude, let lon = t.longitude,
               !(lat == 0 && lon == 0),
               t.num_sats >= LastValidRocketFix.minSatsForValidFix {
                return .satisfied
            }
            // With "gt" the line also says what the receiver tracks, so
            // "0 sats" before the first fix no longer reads as a dead antenna.
            return .pending("No fix (\(t.satsNoFixText))")

        case .loraRegion:
            // Heard through a base station: it is transmitting, so it has one.
            if ctx.isRelay {
                return ctx.hasTelemetry ? .satisfied : .waiting("Waiting for telemetry")
            }
            guard ctx.rocketConfigRead else { return .waiting("Rocket settings not read yet") }
            guard let r = ctx.loraRegion else { return .notApplicable("Rocket firmware reports no region") }
            return r != LoraRegion.none ? .satisfied : .pending(LoraRegionText.transmitterOff)

        case .cameraRecording:
            if !ctx.cameraAvailable {
                return .notApplicable("No camera on this board")
            }
            if let p = ctx.profile, p.cameraType == 0 {
                return .notApplicable("No camera on this rocket")
            }
            guard ctx.hasTelemetry else { return .waiting("Waiting for telemetry") }
            return ctx.telemetry.camera_recording ? .satisfied : .pending("Not recording")

        case .loggingActive:
            guard ctx.hasTelemetry else { return .waiting("Waiting for telemetry") }
            return ctx.telemetry.logging_active ? .satisfied : .pending("Not logging")

        case .pyroArmed:
            guard let p = ctx.profile, !enabledPyroChannels(p).isEmpty else {
                return .notApplicable("No pyro channels enabled")
            }
            guard ctx.hasTelemetry else { return .waiting("Waiting for telemetry") }
            return ctx.telemetry.pyro_armed ? .satisfied : .pending("Not armed")

        case .pyroContinuity:
            guard let p = ctx.profile else {
                return .notApplicable("No pyro channels enabled")
            }
            let channels = enabledPyroChannels(p)
            guard !channels.isEmpty else {
                return .notApplicable("No pyro channels enabled")
            }
            guard ctx.hasTelemetry else { return .waiting("Waiting for telemetry") }
            let open = channels.filter { !ctx.telemetry.pyroCont(channel: $0) }
            if open.isEmpty { return .satisfied }
            return .pending("Ch \(open.map(String.init).joined(separator: ", ")) open")
        }
    }

    // MARK: - A run: what the app has seen, held until the operator resets

    /// Whether the live frame says the rocket has left the pad: the same rule
    /// as `BLEFleet.noteFlightProgress` (a simulated flight does not count,
    /// nor does a frame the base station is replaying from memory).
    static func showsFlight(_ ctx: PreflightAutoContext) -> Bool {
        guard ctx.isConnected, ctx.hasTelemetry else { return false }
        let t = ctx.telemetry
        guard t.data_status == .live, !t.sim_active else { return false }
        return t.state == "INFLIGHT" || t.state == "LANDED" || t.launch_flag
    }

    static let notGoodAtLiftoff = "Not good at liftoff"
    static let notSeenBeforeLiftoff = "Not seen good before liftoff"
    static let stillReportsLastFlight = "The rocket still reports its last flight"

    /// How one auto step stands in the run; nil for manual steps and headings.
    ///
    /// On the pad a step is live, and a tick the run holds stays unless the
    /// rocket itself says otherwise: no link, or nothing read yet, is not
    /// evidence against it.  From liftoff the list stands as recorded, so a
    /// camera that stops at landing, or a link lost on the walk out, takes
    /// nothing off.
    static func autoState(_ item: PreflightItem,
                          in ctx: PreflightAutoContext,
                          config: PreflightRocketConfig?) -> PreflightAutoState? {
        guard let live = autoStatus(item.kind, in: ctx) else { return nil }
        let key = item.id.uuidString
        let goodSince = config?.verified[key]
        let wasGood = config?.lapsed[key]

        let frozen = config?.launchedAt != nil
        if frozen || showsFlight(ctx) {
            if let goodSince { return .held(since: goodSince, note: nil) }
            if let wasGood { return .lapsed(wasGood: wasGood, reason: notGoodAtLiftoff) }
            if case .notApplicable(let why) = live { return .notApplicable(why) }
            // Reset with the rocket still on the ground from its flight: the
            // run is new, but that rocket has nothing to say about a pad.
            return .pending(frozen ? notSeenBeforeLiftoff : stillReportsLastFlight)
        }

        switch live {
        case .satisfied:
            return .good(since: goodSince)
        case .notApplicable(let why):
            // Verified over the direct link, now heard through a base station
            // that cannot check it: the tick stands.
            if let goodSince { return .held(since: goodSince, note: why) }
            return .notApplicable(why)
        case .waiting(let why):
            if let goodSince { return .held(since: goodSince, note: why) }
            if let wasGood { return .lapsed(wasGood: wasGood, reason: why) }
            return .pending(why)
        case .pending(let why):
            // `goodSince` here is the frame before `record` moves it to lapsed.
            if let was = goodSince ?? wasGood { return .lapsed(wasGood: was, reason: why) }
            return .pending(why)
        }
    }

    /// What this look at the live rocket adds to the run's record: auto steps
    /// newly good, ones held good that the rocket now reports bad, and liftoff.
    /// Empty once the run is frozen, and most of the time before.
    static func observe(items: [PreflightItem],
                        config: PreflightRocketConfig?,
                        ctx: PreflightAutoContext) -> PreflightObservation {
        var seen = PreflightObservation()
        guard config?.launchedAt == nil else { return seen }
        if showsFlight(ctx) {
            // Only a run that saw this rocket on the pad has a liftoff to
            // record.  One reset while the rocket still says LANDED has none,
            // and freezing it would lock the next flight's list.
            seen.launched = !(config?.verified.isEmpty ?? true) || !(config?.lapsed.isEmpty ?? true)
            return seen
        }
        for item in items {
            guard let live = autoStatus(item.kind, in: ctx) else { continue }
            let held = config?.verified[item.id.uuidString] != nil
            switch live {
            case .satisfied: if !held { seen.verified.append(item.id) }
            case .pending:   if held { seen.lapsed.append(item.id) }
            case .waiting, .notApplicable: break
            }
        }
        return seen
    }

    /// The checklist split at its headings, in run order.  Steps above the
    /// first heading come first, under no heading.
    static func sections(_ items: [PreflightItem]) -> [PreflightSection] {
        var out: [PreflightSection] = []
        var current = PreflightSection(heading: nil, steps: [])
        for item in items {
            if item.kind.isHeading {
                if current.heading != nil || !current.steps.isEmpty { out.append(current) }
                current = PreflightSection(heading: item, steps: [])
            } else {
                current.steps.append(item)
            }
        }
        if current.heading != nil || !current.steps.isEmpty { out.append(current) }
        return out
    }

    /// Rollup: manual steps count when checked, auto steps when good, held
    /// or N/A (`autoState`).  Headings are not steps.  An empty list is never
    /// "complete" — no checklist, no badge.
    static func progress(items: [PreflightItem],
                         config: PreflightRocketConfig?,
                         ctx: PreflightAutoContext) -> PreflightProgress {
        var done = 0
        var total = 0
        for item in items where !item.kind.isHeading {
            total += 1
            if let state = autoState(item, in: ctx, config: config) {
                if state.countsAsDone { done += 1 }
            } else if config?.isChecked(item.id) == true {
                done += 1
            }
        }
        return PreflightProgress(done: done, total: total)
    }

    /// Pyro channels (1–4) enabled in the profile — the set continuity and
    /// arming are judged against.
    /// `PyroTriggerMode` — 0 = time after apogee, 1 = altitude on descent,
    /// 2/3 = time after launch/burnout (staging, air start: not deployments).
    private static let triggerAltitudeOnDescent: UInt8 = 1

    private static func triggerMode(_ p: RocketProfile, channel: Int) -> UInt8 {
        switch channel {
        case 1:  return p.pyro1TriggerMode
        case 2:  return p.pyro2TriggerMode
        case 3:  return p.pyro3TriggerMode
        default: return p.pyro4TriggerMode
        }
    }

    /// #878: one line when every enabled deployment channel fires on ALTITUDE.
    ///
    /// After #877 the main-deploy trigger declines to fire when BOTH altitude
    /// sources are gone (a dead barometer AND unusable GNSS) — deliberately: a
    /// main released at an unknown altitude is a range-safety problem. That
    /// leaves a residual no-deploy, and a rocket that never releases its main
    /// descends on drogue at 20-30 m/s. Firmware cannot close it, so the
    /// mitigation is to say so while the operator can still add a channel.
    ///
    /// A TIME_AFTER_APOGEE channel alongside it clears the advisory: that path
    /// never touches the barometer, and apogee detection is a baro-independent
    /// quorum (#257). Advisory only — never a block. Nil when no channel is
    /// enabled: the pyro checklist items already cover that.
    ///
    /// An ascent channel (time after launch or after burnout: a motor igniter
    /// or a separation charge) is not a deployment channel, so it neither
    /// clears the advisory nor counts toward it; with only ascent channels
    /// enabled there is no deployment channel to judge, and nil, as with none.
    static func deploymentRedundancyAdvisory(_ p: RocketProfile?) -> String? {
        guard let p = p else { return nil }
        let channels = enabledPyroChannels(p).filter {
            !PyroTriggerRule.isAscent(triggerMode(p, channel: $0))
        }
        guard !channels.isEmpty else { return nil }
        guard channels.allSatisfy({ triggerMode(p, channel: $0) == triggerAltitudeOnDescent })
        else { return nil }
        return "Every enabled deployment channel fires on altitude. If the barometer and GNSS are both lost the rocket has no way to release its main — add a time-after-apogee channel so one failure is not the whole recovery."
    }

    static func enabledPyroChannels(_ p: RocketProfile) -> [Int] {
        var channels: [Int] = []
        if p.pyro1Enabled { channels.append(1) }
        if p.pyro2Enabled { channels.append(2) }
        if p.pyro3Enabled { channels.append(3) }
        if p.pyro4Enabled { channels.append(4) }
        return channels
    }
}
