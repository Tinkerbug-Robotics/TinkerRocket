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
//  step bad while it is still on the pad takes the tick off, or a setting one
//  of its boards is yet to be sent.  From liftoff the whole list stands as it
//  stood (docs/plans/rockets-and-devices.md, "a checklist's run").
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
    case connected                    // the board is on and its telemetry flows
    case settingsSynced               // the board has the rocket's settings (#915)
    case gnssFix                      // usable GNSS solution
    case loraRegion                   // a LoRa region in force, so the radio transmits (#2019)
    case cameraRecording              // camera reports recording
    case loggingActive                // the flight log runs, or will from launch
    case pyroContinuity               // continuity on every enabled channel
    case readyToFly                   // the pinned row's verdict is "Ready to fly"

    // Not a step: a line that groups the steps under it.  Never ticked,
    // never counted.  An app from before headings reads it as a manual step.
    case heading

    var isAuto: Bool { self != .manual && self != .heading }
    var isHeading: Bool { self == .heading }

    /// Steps this app no longer has.  A saved one is dropped, and does not
    /// become a step to tick by hand the way a newer app's kind does.
    /// "pyroArmed" ("Pyro channels armed"): the flight computer raises the arm
    /// only during a fire pulse, so on the pad it could never be met.
    static let retired: Set<String> = ["pyroArmed"]

    /// Default title when the step is added from the auto library.  The
    /// title stays user-editable — it's just a label; `kind` drives the
    /// verification.
    var defaultTitle: String {
        switch self {
        case .manual, .heading: return ""
        case .connected:       return "Board powered on & connected"
        case .settingsSynced:  return "Board settings confirmed"
        case .gnssFix:         return "GNSS fix acquired"
        case .loraRegion:      return "LoRa region set"
        case .cameraRecording: return "Camera recording"
        case .loggingActive:   return "Flight log ready"
        case .pyroContinuity:  return "Pyro continuity good"
        case .readyToFly:      return "Ready to fly"
        }
    }

    var defaultDetail: String {
        switch self {
        case .manual, .heading: return ""
        case .connected:       return "Verified from live telemetry."
        case .settingsSynced:  return "The board reported its settings and they match the rocket's."
        case .gnssFix:         return "Position fix with enough satellites for a 3D solution."
        case .loraRegion:      return "The rocket has a LoRa region, so its radio transmits."
        case .cameraRecording: return "The flight computer reports the camera is recording."
        case .loggingActive:   return "The flight log starts by itself at launch, and the board has room for it."
        case .pyroContinuity:  return "Every enabled channel shows continuity. Checked only on the flight battery: on USB power alone, every channel falsely shows continuity."
        case .readyToFly:      return "The dashboard says the rocket is ready to fly."
        }
    }

    /// Whether a list is offered the step: no camera step for a board without a
    /// camera port. One that is on a list already stays, and says so.
    func isOffered(for features: AppFeatures) -> Bool { self != .cameraRecording || features.camera }

    /// The auto steps an add menu offers, in its order.
    static func addable(for features: AppFeatures) -> [PreflightItemKind] {
        allCases.filter { $0.isAuto && $0.isOffered(for: features) }
    }

    /// What older apps called the step, and said of it. A step keeps the words
    /// it was added with (`PreflightItem.init(from:)`).
    fileprivate var olderWords: (titles: [String], details: [String]) {
        switch self {
        case .connected:
            return (["Rocket powered on & connected"], ["Verified from the live telemetry link."])
        case .settingsSynced:
            return (["Rocket settings confirmed", "Settings applied to rocket"],
                    ["The rocket reported its settings and they match the app.",
                     "The rocket has reported its settings and the active profile matches them.",
                     "The active rocket profile has been pushed and confirmed."])
        case .pyroContinuity:
            return ([], ["Every channel enabled in this rocket's profile shows continuity. Requires the flight battery — USB power alone fakes continuity on all channels.",
                         "Every enabled channel shows continuity. Needs the flight battery: on USB power alone, every channel falsely shows continuity."])
        case .loggingActive:
            return (["Flight logging active"], ["The flight computer is writing the flight log."])
        case .manual, .heading, .gnssFix, .loraRegion, .cameraRecording, .readyToFly:
            return ([], [])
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
        // `lenientItems` drops what throws, and with it the step.
        guard !PreflightItemKind.retired.contains(raw) else {
            throw DecodingError.dataCorruptedError(forKey: .kind, in: c,
                                                   debugDescription: "retired step \(raw)")
        }
        kind = PreflightItemKind(rawValue: raw) ?? .manual
        // An auto step with an older app's own words gets today's. What a
        // person typed stays.
        let older = kind.olderWords
        if older.titles.contains(title) { title = kind.defaultTitle }
        if older.details.contains(detail) { detail = kind.defaultDetail }
    }

    init(id: UUID = UUID(), title: String, detail: String = "",
         kind: PreflightItemKind = .manual) {
        self.id = id
        self.title = title
        self.detail = detail
        self.kind = kind
    }
}

/// The checklist to start from (#2157 `T01-S7`; the steps are the user's,
/// 2026-12-30). An empty list offers it; nothing adds it unasked, and every
/// step can be changed or taken off like any other. Android twin:
/// `PreflightStarter`. Both apps run the cases in
/// tests_cpp/fixtures/app_behavior/checklist.json.
///
/// It has no GNSS step: "Ready to fly" waits for the fix.
enum PreflightStarter {
    static var steps: [PreflightItem] {
        [
            .heading("At the table"),
            PreflightItem(title: "Charges wired, battery unplugged"),
            PreflightItem(title: "Parachutes packed"),
            PreflightItem(title: "Battery charged and plugged in"),
            .heading("On the pad"),
            .auto(.connected),
            .auto(.settingsSynced),
            .auto(.loraRegion),
            .auto(.pyroContinuity),
            .auto(.loggingActive),
            .auto(.readyToFly),
            PreflightItem(title: "Motor igniter in, last"),
        ]
    }

    /// The step of the Step Menu that is `step` already: an auto check exists
    /// once, whatever it is called, and a hand step or a heading is known by
    /// its words.
    static func existing(_ step: PreflightItem, in menu: [PreflightItem]) -> PreflightItem? {
        menu.first { $0.kind == step.kind && (step.kind.isAuto || $0.title == step.title) }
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

    /// The steps in a saved Step Menu that this app no longer has
    /// (`PreflightItemKind.retired`).  Decoding drops them; the store then
    /// takes what they left off every checklist (`PreflightStore.load`).
    static func retiredStepIds(in data: Data) -> [UUID] {
        struct Step: Decodable {
            let id: UUID?
            enum CodingKeys: String, CodingKey { case id, kind }
            init(from decoder: Decoder) {
                let c = try? decoder.container(keyedBy: CodingKeys.self)
                let kind = (try? c?.decodeIfPresent(String.self, forKey: .kind)) ?? nil
                let retired = kind.map(PreflightItemKind.retired.contains) ?? false
                id = retired ? ((try? c?.decodeIfPresent(UUID.self, forKey: .id)) ?? nil) : nil
            }
        }
        struct Menu: Decodable { let items: [Step]? }
        return ((try? JSONDecoder().decode(Menu.self, from: data))?.items ?? []).compactMap(\.id)
    }
}

/// Whose checklist.  Each board has its own, for the rocket it is in: two
/// boards in one rocket have two lists, and a board that is moved to another
/// rocket leaves its list behind, where it waits for it to come back.
///
/// No `unitID` is the rocket's own list, which it has while no board is in
/// it.  The first board put in it takes that list over
/// (`PreflightStore.giveListsToBoards`).
struct ChecklistID: Hashable {
    let rocketId: UUID
    /// The board, by its hardware ID.
    var unitID: String? = nil
}

/// One checklist (`list` says whose): its steps, plus the state of the
/// current run.
/// `checked` maps item id (uppercase UUID string — JSON dictionary keys must
/// be strings) to when the operator checked it; only manual steps ever
/// appear in it.
///
/// The auto steps' side of the run, kept by `PreflightStore.record`:
/// `verified` maps an auto step's id to when the app saw it good, `lapsed`
/// maps one whose tick came off since to when it had last been good (a step is
/// in at most one of the two), and `launchedAt` is when the app saw the rocket
/// leave the pad.  From then the run is frozen.
/// `notApplicable` maps an auto step the app saw not to apply (no camera, no
/// pyro channel, a base station that cannot check it) to the reason, so the
/// step still counts once the link is gone; a step is never in it and in
/// `verified` or `lapsed`.  All five are cleared together, and only by
/// `PreflightStore.resetRun`.
///
/// `orderedIds` is the step order from before the Step Menu, set the first
/// time the operator reordered the list.  Empty = the default order (master order,
/// extras appended).  Ids of later-added steps won't be in it — they
/// append after the custom-ordered block — and stale ids (deleted or
/// excluded steps) are simply skipped, so the order survives master
/// edits without maintenance.
struct PreflightRocketConfig: Codable, Equatable {
    /// The rocket's id.
    var profileId: UUID
    /// The hardware ID of the board whose list this is.  nil = the rocket's
    /// own, which it has while no board is in it.
    var unitID: String? = nil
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
    var notApplicable: [String: String] = [:]
    var launchedAt: Date? = nil
    var updatedAt: Date = Date()

    // Explicit so lenientUUIDs can name the type in its signature — the
    // synthesized CodingKeys isn't referable from other members' signatures.
    enum CodingKeys: String, CodingKey {
        case profileId, unitID, assignedIds, disabledMasterIds, extraItems, orderedIds, checked
        case verified, lapsed, notApplicable, launchedAt, updatedAt
    }

    /// Whether the run holds anything a reset would clear: a tick, a step
    /// recorded as not applying (it counts as done, so it has to be
    /// clearable), or a liftoff.
    var hasRunState: Bool {
        !(checked.isEmpty && verified.isEmpty && lapsed.isEmpty && notApplicable.isEmpty)
            || launchedAt != nil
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

    var list: ChecklistID { ChecklistID(rocketId: profileId, unitID: unitID) }

    init(profileId: UUID, unitID: String? = nil,
         assignedIds: [UUID]? = nil, disabledMasterIds: [UUID] = [],
         extraItems: [PreflightItem] = [], orderedIds: [UUID] = [],
         checked: [String: Date] = [:], verified: [String: Date] = [:],
         lapsed: [String: Date] = [:], notApplicable: [String: String] = [:],
         launchedAt: Date? = nil, updatedAt: Date = Date()) {
        self.profileId = profileId
        self.unitID = unitID
        self.assignedIds = assignedIds
        self.disabledMasterIds = disabledMasterIds
        self.extraItems = extraItems
        self.orderedIds = orderedIds
        self.checked = checked
        self.verified = verified
        self.lapsed = lapsed
        self.notApplicable = notApplicable
        self.launchedAt = launchedAt
        self.updatedAt = updatedAt
    }

    init(from decoder: Decoder) throws {
        let c = try decoder.container(keyedBy: CodingKeys.self)
        profileId = try c.decode(UUID.self, forKey: .profileId)
        // A list from before each board had its own names none.
        let board = (try? c.decodeIfPresent(String.self, forKey: .unitID)) ?? nil
        unitID = board?.isEmpty == false ? board : nil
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
        notApplicable = Self.lenientReasons(c, .notApplicable)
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

    /// Step id to reason, where an entry that is not a string is skipped and a
    /// wrong-typed value for the whole key yields [:] — never a throw.  The
    /// next look at the rocket records a skipped one again.
    private static func lenientReasons(_ c: KeyedDecodingContainer<CodingKeys>,
                                       _ key: CodingKeys) -> [String: String] {
        let raw = (try? c.decodeIfPresent([String: FailableString].self, forKey: key)) ?? nil
        return raw?.compactMapValues(\.value) ?? [:]
    }

    func isChecked(_ itemId: UUID) -> Bool {
        checked[itemId.uuidString] != nil
    }

    /// Forget one step's part of the run (it left the list, or the menu).
    mutating func dropRunState(of itemId: UUID) {
        checked.removeValue(forKey: itemId.uuidString)
        verified.removeValue(forKey: itemId.uuidString)
        lapsed.removeValue(forKey: itemId.uuidString)
        notApplicable.removeValue(forKey: itemId.uuidString)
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

/// Per-entry tolerant String decode: anything but a string decodes as nil.
private struct FailableString: Decodable {
    let value: String?
    init(from decoder: Decoder) {
        value = (try? decoder.singleValueContainer())
            .flatMap { try? $0.decode(String.self) }
    }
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
    /// The rocket, or the settings sync with its boards, says the condition is
    /// not met; the string says what's missing.
    case pending(String)
    /// Nothing to judge by right now: no link, no telemetry yet, settings not
    /// read.  The string says which.  Not evidence against the step.
    case waiting(String)
    /// The step doesn't apply to this rocket (e.g. no camera configured).
    /// Counts as done — an inapplicable step must not block completion.
    case notApplicable(String)
    /// This link can never check the step: a base station relays no settings
    /// sync.  A tick or a lapse the run holds stands; with neither, the step
    /// counts as done the way a not-applicable one does.
    case cannotCheck(String)

    /// Whether this status alone counts toward completion.
    var countsAsDone: Bool {
        switch self {
        case .satisfied, .notApplicable, .cannotCheck: return true
        case .pending, .waiting:                       return false
        }
    }
}

/// How one AUTO step stands in the current run: what the app sees now joined
/// with what the run has recorded (`PreflightChecklist.autoState`).
enum PreflightAutoState: Equatable {
    /// Good right now; `since` is when the run first saw it good, once recorded.
    case good(since: Date?)
    /// Seen good at `since` and nothing has said otherwise: the tick stands
    /// while the app cannot look (no link, flight over).  `note` says why not;
    /// nil: the list is flown, and nothing is waited for.
    case held(since: Date, note: String?)
    /// Seen good at `wasGood`, then found not met before liftoff; `reason` says
    /// why.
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
    /// Auto steps the run holds as good that are now found not met.
    var lapsed: [UUID] = []
    /// Auto steps that do not apply, with the reason, where the run does not
    /// hold that yet.
    var notApplicable: [UUID: String] = [:]
    /// Auto steps the run holds as not applicable that apply after all: the
    /// rocket reports one as not met, or a link that can check it waits on it.
    var applicable: [UUID] = []
    /// The rocket has left the pad: the run freezes.
    var launched = false

    var isEmpty: Bool {
        verified.isEmpty && lapsed.isEmpty && notApplicable.isEmpty
            && applicable.isEmpty && !launched
    }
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
    /// sync is a direct-BLE flow), so the affected steps read as ones this
    /// link cannot check (`cannotCheck`) instead of pending forever.
    var isRelay: Bool = false
    var telemetry: TelemetryData = TelemetryData()
    var syncState: ActiveRocketSyncer.SyncState = .idle
    /// The board's two computers do not run one firmware, as after an update
    /// that stopped half-way (`BoardFirmware`); nil: they do, or this link
    /// cannot tell.  Its settings are not confirmed then, owed or not.
    var firmware: BoardFirmware? = nil
    /// What the boards in the rocket are yet to be sent, in words
    /// (`KnownDeviceStore.owedSettings`); nil: nothing.  The one thing here
    /// that is known without a link.
    var owedSettings: String? = nil
    /// The settings of the rocket whose checklist this is.
    var profile: RocketProfile? = nil
    /// The board's flight computer has said that it has no pyro settings
    /// stored: none will be read from it.
    var pyroNotStored: Bool = false
    /// The flight computer's flight stabilization on/off against those settings'.
    var flightStabilization: FlightStabilizationStateCheck = .notApplicable
    /// Whether the rocket's board has a camera port (AppFeatures.camera). A
    /// rocket's settings default to RunCam, so without this a Beetle, which has
    /// no camera, would wait on "Not recording" forever.
    var cameraAvailable: Bool = true
    /// The board's own settings have been read over the direct link.
    var rocketConfigRead: Bool = false
    /// "lrg" in those settings: the LoRa region in force, 0 = none (its
    /// transmitter is off). nil once read: firmware from before regions.
    var loraRegion: UInt8? = nil
    /// What the pinned row knows of the board beside its frame, for
    /// "Ready to fly".
    var known = PadVerdict.Known()

    /// The verdict of the board's pinned row on this frame.
    var verdict: PadVerdict { PadVerdict.of(telemetry, relayed: isRelay, known: known) }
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
    /// `.pending` says that the condition is not met: the rocket says so, or a
    /// board is yet to be sent a setting; `.waiting` is the app having nothing
    /// to judge by.  The difference decides whether a tick the run already
    /// holds comes off (`autoState`).
    static func autoStatus(_ kind: PreflightItemKind,
                           in ctx: PreflightAutoContext) -> PreflightAutoStatus? {
        guard kind.isAuto else { return nil }

        // Everything below reads telemetry — without a link there is
        // nothing to verify against.  What a board is yet to be sent is known
        // all the same.
        guard ctx.isConnected else {
            if kind == .settingsSynced, let owed = ctx.owedSettings { return .pending(owed) }
            return .waiting("Not connected")
        }

        // Only a live frame is the rocket's word, and on one cut short only
        // the values whose keys came (`flagsUnheard`).  Not one a base
        // station replays from memory, nor its placeholder before any rocket
        // is heard; not the out computer's frame while the flight computer is
        // switched off, whose every flag is clear; not one cut so short that
        // not even the state came; not one in a flight state that cannot say
        // whether the flight is simulated (`simUnheard`), which is neither a
        // pad to judge nor a liftoff.  Read as a report, each would tick
        // steps the rocket never showed or take ticks off for a rocket that
        // said nothing.  `noFrame` says why there is nothing to judge by.  A
        // frame with no status is live (older firmware).
        let noFrame = frameWait(ctx)
        // What a clear flag or a zero means where its value has not come (a
        // frame cut short without its key, `relayHalfHeard`): nothing yet.
        let unheard = PreflightAutoStatus.waiting("Waiting for telemetry")

        switch kind {
        case .manual, .heading:
            return nil

        case .connected:
            if let noFrame { return .waiting(noFrame) }
            return .satisfied

        case .settingsSynced:
            if !ctx.isRelay {
                // A half-updated board is not confirmed, whatever was synced:
                // its two computers may not agree on a setting (#2157 GAP-U6).
                if let firmware = ctx.firmware { return .pending(firmware.text) }
                // Synced is not enough when the rocket will fly something
                // else: a flight stabilization send can be acknowledged and still not
                // reach the flight computer (GTV Blue, 2026-11-01).
                // Unverified does not block — older out computers never say —
                // the header carries that line.
                if ctx.flightStabilization.isMismatch, let line = ctx.flightStabilization.message {
                    return .pending(line)
                }
                if lacksSettings(ctx.syncState), let text = ctx.syncState.text {
                    return .pending(text)
                }
            }
            // On any link: the rocket's other boards count too, and of two
            // connected directly only one has its settings synced.
            if let owed = ctx.owedSettings { return .pending(owed) }
            if ctx.isRelay { return .cannotCheck(needsDirectLink) }
            // #915: synced means the app read the board's own settings and
            // the two agree, which is exactly what this step asks.  What was
            // read into the rocket on the way is a line of its own, not a
            // blocked checklist item.
            if ctx.syncState == .synced { return .satisfied }
            return .waiting(ctx.syncState.text ?? settingsNotRead)

        case .gnssFix:
            if let noFrame { return .waiting(noFrame) }
            let t = ctx.telemetry
            // Same usability bar as the map's latched fix (LastValidRocketFix):
            // a real position and enough satellites for a 3D solution.
            if let lat = t.latitude, let lon = t.longitude,
               !(lat == 0 && lon == 0),
               t.num_sats >= LastValidRocketFix.minSatsForValidFix {
                return .satisfied
            }
            if relayHalfHeard(ctx) || positionUnheard(t) { return unheard }
            if let why = t.noGnssReason, why != .noFix { return .pending(why.text) }
            // With "gt" the line also says what the receiver tracks, so
            // "0 sats" before the first fix no longer reads as a dead antenna.
            return .pending("No fix (\(t.satsNoFixText))")

        case .loraRegion:
            // Heard through a base station: it is transmitting, so it has one.
            if ctx.isRelay {
                if let noFrame { return .waiting(noFrame) }
                return .satisfied
            }
            guard ctx.rocketConfigRead else { return .waiting(settingsNotRead) }
            guard let r = ctx.loraRegion else { return .notApplicable("This board's firmware reports no region") }
            return r != LoraRegion.none ? .satisfied : .pending(LoraRegionText.transmitterOff)

        case .cameraRecording:
            if !ctx.cameraAvailable {
                return .notApplicable("No camera on this board")
            }
            if let p = ctx.profile, p.cameraType == 0 {
                return .notApplicable("No camera on this rocket")
            }
            if let noFrame { return .waiting(noFrame) }
            if ctx.telemetry.camera_recording { return .satisfied }
            return flagsUnheard(ctx.telemetry) ? unheard : .pending("Not recording")

        case .loggingActive:
            // The log starts by itself at launch, so before one it is the room
            // for it that counts, as in the pinned row (`PinnedRow.logSlot`).
            if let noFrame { return .waiting(noFrame) }
            let t = ctx.telemetry
            if t.storageHealth == .bad { return .pending("Log storage full or not working") }
            if t.logging_active { return .satisfied }
            if relayHalfHeard(ctx) || flagsUnheard(t) { return unheard }
            if showsFlight(ctx) { return .pending("Not logging") }
            switch t.storageHealth {
            case .ok:       return .satisfied
            case .degraded: return .pending("Log storage low")
            // Not in a frame cut short, or older firmware, which never says.
            case .na, .bad: return t.tier1_trimmed && !t.hasSensorHealth ? unheard : .pending("Not logging")
            }

        case .pyroContinuity:
            guard let p = pyroSettings(ctx) else { return .waiting(pyroWait(ctx)) }
            let channels = enabledPyroChannels(p)
            guard !channels.isEmpty else {
                return .notApplicable("No pyro channels enabled")
            }
            if let noFrame { return .waiting(noFrame) }
            // Through a base station continuity rides the health word, which
            // has not come yet: not heard is not "not read".
            if relayHalfHeard(ctx) { return unheard }
            // The same reading as the pyro cards, on either link, and a
            // channel that was not read is not an open one.  Only a measured
            // open is the rocket saying the step is not met, and it is read
            // from set bits alone, so a frame cut short cannot invent one.
            let read = channels.map {
                ($0, ctx.telemetry.pyroContinuity(channel: $0, viaRelay: ctx.isRelay))
            }
            let open = read.filter { $0.1 == .open }.map(\.0)
            if !open.isEmpty {
                return .pending("Ch \(open.map(String.init).joined(separator: ", ")) open")
            }
            let unread = read.filter { $0.1 != .present }.map(\.0)
            if !unread.isEmpty {
                return .waiting("Ch \(unread.map(String.init).joined(separator: ", ")) not read")
            }
            // On USB power alone the hardware shows continuity on every
            // channel, wired or not, so "present" is worth nothing without
            // the pack.  An open one is real on either, and was said above.
            if onFlightBattery(ctx.telemetry) { return .satisfied }
            // On a frame cut short the voltage may be a key that did not fit:
            // not heard is not "no battery".
            if ctx.telemetry.tier1_trimmed, ctx.telemetry.voltage == nil { return unheard }
            return .waiting(BatteryText.needsFlightBattery(ctx.telemetry.batteryCode.type))

        case .readyToFly:
            if let noFrame { return .waiting(noFrame) }
            // Without the health word the verdict has nothing to go by.
            if relayHalfHeard(ctx) { return unheard }
            let verdict = ctx.verdict
            switch verdict.level {
            case .ok:             return .satisfied
            case .neutral:        return .waiting(verdict.headline)
            case .caution, .stop: return .pending(verdict.headline)
            }
        }
    }

    /// "Do not fly" is red wherever it is said (`PadVerdict`); what a step
    /// still waits for is orange.
    static func isStop(_ kind: PreflightItemKind, in ctx: PreflightAutoContext) -> Bool {
        kind == .readyToFly && ctx.isConnected && frameWait(ctx) == nil && !relayHalfHeard(ctx)
            && ctx.verdict.level == .stop
    }

    /// Whether the settings sync says the board lacks some of the rocket's
    /// settings.  The other states say only that nobody knows yet, which is no
    /// evidence against a tick.
    private static func lacksSettings(_ state: ActiveRocketSyncer.SyncState) -> Bool {
        switch state {
        case .waitingForPower(let groups):
            return !groups.isEmpty
        case .waitingInFlight, .waitingForDownload, .sending, .confirmingPyro, .asksPyro, .failed:
            return true
        case .idle, .reading, .otherBoard, .needsRocket, .synced:
            return false
        }
    }

    /// Whether the board runs on its flight battery, by the voltage it
    /// measures: USB is about 5 V, and under 7.0 V (6.4 V for a LiFePO4 pack)
    /// the board calls the pack "do not fly".  By the voltage and not by that
    /// verdict, which is also "bad" for a pack that is too high.  No reading
    /// is no battery.
    private static func onFlightBattery(_ t: TelemetryData) -> Bool {
        (t.voltage ?? 0) >= t.batteryCode.type.minVolts
    }

    /// The rocket's settings once its pyro channels are in them.  Before, they
    /// read as four channels off that nobody chose, which would tick the pyro
    /// steps of a rocket whose board has charges on it.
    private static func pyroSettings(_ ctx: PreflightAutoContext) -> RocketProfile? {
        ctx.profile.flatMap { $0.owned.contains(.pyro) ? $0 : nil }
    }

    /// Why the pyro steps wait until then. The channels may still come from the
    /// board, until that has said that it has none: from then on only the person
    /// can set them.
    private static func pyroWait(_ ctx: PreflightAutoContext) -> String {
        ctx.pyroNotStored ? pyroNotSet : pyroNotKnown
    }

    // MARK: - A run: what the app has seen, held until the operator resets

    /// Whether the live frame says the rocket has left the pad: the same rule
    /// as `BLEFleet.noteFlightProgress` (a simulated flight does not count,
    /// nor does a frame the base station is replaying from memory).  Nor one
    /// that cannot say whether the flight is simulated (`simUnheard`).
    static func showsFlight(_ ctx: PreflightAutoContext) -> Bool {
        guard ctx.isConnected, ctx.hasTelemetry else { return false }
        let t = ctx.telemetry
        guard t.data_status == .live, !t.sim_active, !simUnheard(ctx) else { return false }
        return inFlightState(t)
    }

    /// The frame's state or launch flag says the rocket has left the pad.
    private static func inFlightState(_ t: TelemetryData) -> Bool {
        t.state == "INFLIGHT" || t.state == "LANDED" || t.launch_flag
    }

    /// A frame cut short to fit the link ("tr":1) says nothing about a key
    /// that did not fit: its flags read clear and its counts zero.  So on
    /// such a frame a value is judged only when its own key came.  The frame
    /// as a whole still counts: firmware from before "tr":2 (2026-12-17)
    /// marks every trim 1, and a base station running it relays a rocket
    /// with a fix that way on every frame, with all of these keys in it.
    private static func flagsUnheard(_ t: TelemetryData) -> Bool {
        t.tier1_trimmed && !t.flags_received
    }

    /// The satellite count alone says "no fix" when it came and is too low:
    /// a base station sends no position at all then.  With enough satellites
    /// a missing position is one that did not fit.
    private static func positionUnheard(_ t: TelemetryData) -> Bool {
        guard t.tier1_trimmed else { return false }
        guard t.num_sats_received else { return true }
        if t.num_sats < LastValidRocketFix.minSatsForValidFix { return false }
        return t.latitude == nil || t.longitude == nil
    }

    /// "Simulated" is one of the flags, and one of the values a base station
    /// has not heard yet (`relayHalfHeard`).  Without it a flight state is
    /// not known to be a real flight.
    private static func simUnheard(_ ctx: PreflightAutoContext) -> Bool {
        flagsUnheard(ctx.telemetry) || relayHalfHeard(ctx)
    }

    /// A base station hears a rocket in two kinds of LoRa frame.  The state,
    /// the launch flag and the camera ride both; logging, the satellite
    /// count, "simulated" and the health word ride only the fuller one, and
    /// until the first of those arrives the base station sends zeros for
    /// them (up to a minute or more on the pad where airtime is limited).
    /// A health word of zero is that window: a rocket with any working
    /// sensor never sends one.  A zero or a clear flag in it is not the
    /// rocket's word; a set flag is.
    static func relayHalfHeard(_ ctx: PreflightAutoContext) -> Bool {
        ctx.isRelay && ctx.telemetry.sensor_health == 0
    }

    /// Under a step the run holds (`PreflightAutoState.held`), with when it was
    /// seen good.
    static func heldText(at time: String, note: String?) -> String {
        note.map { "Held, verified \(time) \u{00B7} \($0)" } ?? "Verified \(time)"
    }

    static let settingsNotRead = "Board settings not read yet"
    static let pyroNotKnown = "Pyro settings not known yet"
    static let pyroNotSet = "Pyro channels not set. Set them in the rocket's settings."
    /// A step this link never carries (`cannotCheck`).
    static let needsDirectLink = "Can't be checked over a base station"
    static let notGoodAtLiftoff = "Not good at liftoff"
    /// A step that came off, on a look that cannot say what is wrong now.
    static let notGoodWhenLastSeen = "Not good when last seen"

    /// Why a base station that hears the board ID of this rocket's board is not
    /// read for its auto steps (`BLEFleet.checklistPause`).
    static func pausedSharedNumber(rocketID: Int) -> String {
        "Auto steps are paused over the base station: two boards may be using board ID "
            + "\(rocketID). Connect to this rocket\u{2019}s board directly, or give one a different ID "
            + "in My Devices."
    }
    /// Two boards in My Devices are on the board ID and the name the base
    /// station relays picks neither (both have one name, or neither has it).
    static func pausedTwoBoards(rocketID: Int) -> String {
        "The base station can\u{2019}t tell which of your boards with board ID \(rocketID) this is, "
            + "so no checklist is read. Connect to the board directly, or give one a different "
            + "ID or name in My Devices."
    }
    /// For the dashboard's slot under a base station following a shared board
    /// ID that two or more boards in My Devices are on: there is no one rocket
    /// to show a line for.  It speaks of the missing line, not of auto steps:
    /// the lists may have none, or be flown already.
    static func sharedNumberNoLine(rocketID: Int) -> String {
        "Two boards may be using board ID \(rocketID), so the base station can\u{2019}t tell "
            + "which of your boards this is. Open the checklist from the rocket\u{2019}s page, "
            + "or give one a different ID in My Devices."
    }
    /// Two or more boards in My Devices are on the board ID and the base
    /// station has not said which one this is: no name relayed yet on this
    /// connection, or (a base station that relays hardware IDs) no beacon heard
    /// since it took the board ID up or since the board on it restarted.
    static func nameNotHeard(rocketID: Int) -> String {
        "The base station hasn\u{2019}t said yet which of your boards with board ID \(rocketID) "
            + "this is, so no checklist is read. Connect to the board directly to read it now."
    }
    /// The base station says which board it hears on the board ID (its hardware
    /// ID), and My Devices has no such board: another flyer's on the same
    /// network and board ID, or one this phone has never connected to.
    static func boardNotInMyDevices(rocketID: Int) -> String {
        "The base station is hearing a board with board ID \(rocketID) that is not in My Devices, "
            + "so no checklist is read. Connect to your board directly, or give it a different "
            + "ID in My Devices."
    }
    static let notSeenBeforeLiftoff = "Not seen good before liftoff"
    static let stillReportsLastFlight = "The rocket still reports its last flight"

    /// How one auto step stands in the run; nil for manual steps and headings.
    ///
    /// On the pad a step is live, and a tick the run holds stays unless the
    /// rocket itself says otherwise, or one of its boards is yet to be sent a
    /// setting: no link, or nothing read yet, is not evidence against it.  From
    /// liftoff the list stands as recorded, so a camera that stops at landing,
    /// or a link lost on the walk out, takes nothing off.
    static func autoState(_ item: PreflightItem,
                          in ctx: PreflightAutoContext,
                          config: PreflightRocketConfig?) -> PreflightAutoState? {
        guard let live = autoStatus(item.kind, in: ctx) else { return nil }
        let key = item.id.uuidString
        let goodSince = config?.verified[key]
        let wasGood = config?.lapsed[key]
        let doesNotApply = config?.notApplicable[key]

        let frozen = config?.launchedAt != nil
        if frozen || showsFlight(ctx) {
            if let goodSince { return .held(since: goodSince, note: nil) }
            if let wasGood { return .lapsed(wasGood: wasGood, reason: notGoodAtLiftoff) }
            if let doesNotApply { return .notApplicable(doesNotApply) }
            // A frozen run reads its record alone, so a row cannot change
            // with the link.  One reset with the rocket still on the ground
            // from its flight is new: what does not apply still does not, and
            // the rest waits, since that rocket has nothing to say about a pad.
            guard !frozen else { return .pending(notSeenBeforeLiftoff) }
            switch live {
            case .notApplicable(let why), .cannotCheck(let why): return .notApplicable(why)
            default: return .pending(stillReportsLastFlight)
            }
        }

        switch live {
        case .satisfied:
            return .good(since: goodSince)
        case .notApplicable(let why):
            // The rocket's own setup says the step does not apply.  That
            // beats a lapse: a camera taken off the rocket after it stopped
            // recording no longer blocks the list (`observe` drops the lapse).
            if let goodSince { return .held(since: goodSince, note: why) }
            return .notApplicable(why)
        case .cannotCheck(let why):
            // Verified over the direct link, now heard through a base station
            // that cannot check it: the tick stands, and so does a lapse.
            if let goodSince { return .held(since: goodSince, note: why) }
            if let wasGood { return .lapsed(wasGood: wasGood, reason: notGoodWhenLastSeen) }
            return .notApplicable(why)
        case .waiting(let why):
            if let goodSince { return .held(since: goodSince, note: why) }
            if let wasGood { return .lapsed(wasGood: wasGood, reason: notGoodWhenLastSeen) }
            // Seen not to apply the last time it could be judged: it still
            // counts, unless this wait itself says it applies now.
            if let doesNotApply, !waitingMeansItApplies(item.kind, ctx) {
                return .notApplicable(doesNotApply)
            }
            return .pending(why)
        case .pending(let why):
            // `goodSince` here is the frame before `record` moves it to lapsed.
            if let was = goodSince ?? wasGood { return .lapsed(wasGood: was, reason: why) }
            return .pending(why)
        }
    }

    /// Why the frame in hand is not the rocket's word about a pad, or nil
    /// when it is (`autoStatus` says which frames are not).
    private static func frameWait(_ ctx: PreflightAutoContext) -> String? {
        guard ctx.hasTelemetry else { return "Waiting for telemetry" }
        let t = ctx.telemetry
        if !ctx.isRelay, t.state == "OFF" { return "Rocket power is off" }
        if t.data_status != .live { return "Waiting for telemetry" }
        if t.tier1_trimmed, !t.state_received { return "Waiting for telemetry" }
        if inFlightState(t), simUnheard(ctx) { return "Waiting for telemetry" }
        return nil
    }

    /// Whether this look may put a tick into the run: only with a live frame
    /// in hand that is the rocket's word about a pad, or that says its power
    /// is off.  The steps read from the frame wait without one anyway.
    /// "Board settings confirmed" and, on a direct link, "LoRa region set"
    /// are read from the settings exchange, which answers before the first
    /// frame and whatever state the rocket is in.  Written down then, a run
    /// reset beside a landed rocket would hold a tick by the time its LANDED
    /// frame came, and that frame would freeze the new run.  They show
    /// their live answer meanwhile and are written down with the next such
    /// frame, so every tick the run holds was put there with the rocket
    /// known not to be flying.
    ///
    /// Taking a tick off needs no such frame.  It can only happen to a tick
    /// the run already holds, so it adds no sighting of the pad, and a
    /// failed settings send that waited for a frame was lost if the link
    /// dropped first: the row went back to "Verified".
    ///
    /// Putting one back does need the frame, like any tick.  A step that was
    /// off at liftoff reads good again on the reconnect beside the landed
    /// rocket (the settings exchange answers first), and put back then, the
    /// LANDED frame that follows would freeze the list with it "Verified".
    /// So a send put right while no frame is in hand shows good at once and
    /// is written with the next pad frame; if the link drops first the row
    /// reads "Not good when last seen" until the rocket is read again.
    private static func mayRecord(_ ctx: PreflightAutoContext) -> Bool {
        guard ctx.hasTelemetry, ctx.telemetry.data_status == .live else { return false }
        if !ctx.isRelay, ctx.telemetry.state == "OFF" { return true }
        return frameWait(ctx) == nil
    }

    /// Whether a `.waiting` status says the step applies and this link can
    /// check it.  With a link up it does: `autoStatus` answers "does not
    /// apply" and "this link cannot check it" before any wait.  So a record
    /// that the step did not apply is out of date (a pyro channel enabled
    /// since, a direct link where there was a base station), and `observe`
    /// drops it.  Two waits come first and say nothing about it: the LoRa
    /// region's, while the board's settings are still being read, and a pyro
    /// step's, while the rocket's pyro settings are not known.
    private static func waitingMeansItApplies(_ kind: PreflightItemKind,
                                              _ ctx: PreflightAutoContext) -> Bool {
        guard ctx.isConnected else { return false }
        switch kind {
        case .loraRegion:     return false
        case .pyroContinuity: return pyroSettings(ctx) != nil
        default:              return true
        }
    }

    /// What this look at the live rocket adds to the run's record: auto steps
    /// newly good, ones held good that are now found not met, ones that do
    /// not apply, and liftoff.  Empty once the run is frozen, and most of
    /// the time before.  Without a link it holds one thing at most: the
    /// settings step coming off for a setting a board is yet to be sent.
    static func observe(items: [PreflightItem],
                        config: PreflightRocketConfig?,
                        ctx: PreflightAutoContext) -> PreflightObservation {
        var seen = PreflightObservation()
        guard config?.launchedAt == nil else { return seen }
        if showsFlight(ctx) {
            // Only a run that saw this rocket on the pad has a liftoff to
            // record.  One reset while the rocket still says LANDED has none,
            // and freezing it would lock the next flight's list.  A tick, or
            // one that came off, is such a sighting (`mayRecord`).  A step
            // that does not apply is not: it is known from the rocket's
            // settings alone.
            seen.launched = !(config?.verified.isEmpty ?? true) || !(config?.lapsed.isEmpty ?? true)
            return seen
        }
        let recording = mayRecord(ctx)
        for item in items {
            guard let live = autoStatus(item.kind, in: ctx) else { continue }
            let key = item.id.uuidString
            let held = config?.verified[key] != nil
            let hasLapsed = config?.lapsed[key] != nil
            let doesNotApply = config?.notApplicable[key]
            switch live {
            case .satisfied:
                if !held, recording { seen.verified.append(item.id) }
            case .pending:
                if held { seen.lapsed.append(item.id) }
                else if doesNotApply != nil, ctx.isConnected { seen.applicable.append(item.id) }
            case .notApplicable(let why):
                if !held, doesNotApply != why { seen.notApplicable[item.id] = why }
            case .cannotCheck(let why):
                if !held, !hasLapsed, doesNotApply != why { seen.notApplicable[item.id] = why }
            case .waiting:
                if doesNotApply != nil, waitingMeansItApplies(item.kind, ctx) {
                    seen.applicable.append(item.id)
                }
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

    /// Pyro channels (1–4) enabled in the rocket's settings — the set
    /// continuity and arming are judged against.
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
