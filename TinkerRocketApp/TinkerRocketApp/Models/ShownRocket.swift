//
//  ShownRocket.swift
//  TinkerRocketApp
//
//  Which rocket the dashboard shows, switching to another one, and what each
//  rocket's pinned row is made from.  The words are `PinnedRow`'s.
//

import CoreLocation
import Foundation

// MARK: - The rocket on screen

extension BLEFleet {

    /// The rocket whose cards are on the dashboard, nil while there is none.
    ///
    /// The active board when it is connected directly, else the rocket the
    /// base station follows.  There is no choice of its own to keep in step:
    /// through a base station the cards, the arrow, the pyro test and the
    /// radio are always the same rocket's.  A board whose link dropped while it
    /// was on screen keeps the page (`heldDevice`).
    var shownRocket: RocketSubject? {
        if let held = heldDevice, let own = rocket(on: held) { return own }
        if let active = activeDevice, !active.isBaseStation, let own = rocket(on: active) { return own }
        if let followed = shownBaseStation.flatMap(rocket) { return followed }
        let rockets = scopedRockets
        return rockets.first { $0.direct != nil } ?? rockets.first { $0.lost != nil }
    }

    /// The board whose files the top bar opens: that of the rocket
    /// on screen (user, 2026-12-28), nil where the app only has it over the radio
    /// (`RadioOnlyPrompt`).  With no rocket on screen the base station's, which
    /// are always in its own line as well.
    var barDevice: BLEDevice? {
        guard let shown = shownRocket else { return mapDevice }
        return shown.direct
    }

    /// The board the top bar's Settings open for: that of the rocket on screen,
    /// else the base station's.  Either way they are the one page for both
    /// (`SettingsView`).  nil: neither is connected.
    var settingsDevice: BLEDevice? {
        guard let shown = shownRocket else { return foregroundBaseStation ?? activeDevice }
        return shown.direct ?? foregroundBaseStation
    }

    /// The board that page is from has dropped: its files are not
    /// to be had, over the radio either.
    var pageIsFromLostLink: Bool {
        guard let shown = shownRocket else { return shownBaseStation?.droppedAt != nil }
        return shown.lost != nil || (shown.direct == nil && shownBaseStation?.droppedAt != nil)
    }

    /// The rocket whose frames are `device`'s own telemetry: the board itself,
    /// or the one the base station follows, once it has heard it.
    func rocket(on device: BLEDevice) -> RocketSubject? {
        guard device.isBaseStation else {
            return scopedRockets.first { ($0.direct ?? $0.lost) === device }
        }
        guard let followed = device.focusRocketID else { return nil }
        return scopedRockets.first { $0.key?.rocketID == followed && $0.isHeard(by: device) }
    }

    /// What a tap on `rocket`'s row does (`RowTap`).
    func tap(on rocket: RocketSubject) -> RowTap {
        guard rocket.lost == nil, let bs = foregroundBaseStation, rocket.isHeard(by: bs),
              let target = rocket.key?.rocketID, let followed = bs.focusRocketID, followed != target,
              let left = bs.remoteRockets.first(where: { $0.rocketID == followed })
        else { return .select }
        return RowTap.of(followed: DisplayPhase.of(left.telemetry, relayed: true),
                         sf: bs.rocketConfig?.loraSF.map(Int.init), bwKHz: bs.rocketConfig?.loraBwKHz.map(Double.init),
                         cr: bs.rocketConfig?.loraCR.map(Int.init))
    }

    /// Switch the whole dashboard to `rocket`: the cards, and where the base
    /// station hears it, the rocket its radio follows (owner, 2026-12-27).
    /// Voice and the arrow follow the radio.
    func show(_ rocket: RocketSubject) {
        if let key = rocket.key, hiddenRocketKeys.contains(key) { hiddenRocketKeys.remove(key) }
        // Its link dropped, or that of the base station that heard it: the last
        // values, and the base station is told whom to follow once it is back.
        if let own = lostLink(of: rocket.lost ?? shownBaseStation), rocket.direct == nil,
           rocket.lost != nil || rocket.isHeard(by: own.device) {
            heldLinkID = own.id
            if own.device.isBaseStation, let target = rocket.key?.rocketID, own.device.focusRocketID != target {
                setFocus(baseStation: own.device, rocketID: target)
            }
            return
        }
        heldLinkID = nil
        let bs = foregroundBaseStation.flatMap { rocket.isHeard(by: $0) ? $0 : nil }
        if let id = (rocket.direct ?? bs)?.peripheralID, activeDeviceID != id { activeDeviceID = id }
        if let bs, let target = rocket.key?.rocketID, bs.focusRocketID != target {
            setFocus(baseStation: bs, rocketID: target)
        }
    }

    /// The dropped link of `rocket` to put under its row: while nothing newer
    /// was heard of it, and as long as the app looks for it, also when a base
    /// station hears it meanwhile, so that Stop is there.
    func lostLink(ofRow rocket: RocketSubject) -> LostLink? {
        if let own = lostLink(of: rocket.lost) { return own }
        guard rocket.direct == nil, let key = rocket.key else { return nil }
        return lostLinks.first {
            $0.isLooking && !$0.device.isBaseStation
                && RocketKey(networkID: $0.device.networkID, rocketID: $0.device.rocketID) == key
        }
    }

    /// The base stations of the page, with those whose link dropped.
    var pairs: [BLEDevice] { baseStations + lostLinks.map(\.device).filter(\.isBaseStation) }

    /// Its pair: its rocket's cards, not those of a board on its own link.
    func showPair(_ bs: BLEDevice) {
        if let lost = lostLink(of: bs) { return heldLinkID = lost.id }
        heldLinkID = nil
        foregroundBSID = bs.peripheralID
        if let id = bs.peripheralID { activeDeviceID = id }
    }

    /// The Bluetooth link of the rocket on screen has gone, as it does at every
    /// launch.  Where the base station hears that rocket too, the dashboard
    /// stays on it: its radio follows it from here on.  Not when that would let
    /// go of another rocket in the air (`RowTap`).
    func baseStation(takingOver key: RocketKey?) -> BLEDevice? {
        guard let bs = foregroundBaseStation, let key, key.networkID == bs.networkID,
              let rocket = rockets.first(where: { $0.key == key && $0.isHeard(by: bs) }),
              tap(on: rocket) == .select else { return nil }
        if bs.focusRocketID != key.rocketID { setFocus(baseStation: bs, rocketID: key.rocketID) }
        return bs
    }
}

extension RocketSubject {
    func isHeard(by baseStation: BLEDevice) -> Bool {
        relays.contains { $0.baseStation === baseStation }
    }

    /// The frames the dashboard shows of it: its own link's, else those of the
    /// base station on screen, else of the one that heard it last.
    func shownFrame(through baseStation: BLEDevice?) -> TelemetryData {
        if let own = direct ?? lost { return own.telemetry }
        return (relays.first { $0.baseStation === baseStation } ?? freshestRelay)?.remote.telemetry ?? TelemetryData()
    }

    /// How old that frame is.
    func shownFreshness(now: Date) -> RocketFreshness {
        guard let direct else { return freshness(now: now) }
        let link = RocketFreshness.from(lastSeen: direct.lastTelemetryAt, now: now)
        // The out computer keeps sending when the flight computer has gone
        // quiet (#831): the values are as old as it says.
        guard link == .live, direct.telemetry.data_status == .stale else { return link }
        return .stale(age: max(Double(direct.telemetry.data_age_ms) / 1000, RocketFreshness.staleAfter))
    }

    /// Whether `baseStation` hears it too, for the base station's line while the
    /// rocket is on screen by its own link: it is all that is left of the rocket
    /// once the phone is out of Bluetooth range. nil where there is nothing to
    /// say: its row is the base station's already, the board has not said which
    /// one it is, or the rocket is off and sends no telemetry.
    func heardSlot(by baseStation: BLEDevice, now: Date) -> PinnedRow.Slot? {
        guard let direct, key != nil, DisplayPhase.of(direct.telemetry, relayed: false) != .off else { return nil }
        guard let remote = relays.first(where: { $0.baseStation === baseStation })?.remote else {
            return .init("Not Connected", .caution)
        }
        if radioFrame(by: baseStation, now: now) != nil { return .init("Connected", .ok) }
        return .init("Last Heard \(RocketFreshness.ageText(now.timeIntervalSince(remote.lastSeen))) Ago", .caution)
    }

    /// The newest frame `baseStation` has of it over the radio, nil once that is
    /// old: how well it is received, also while its own link has the page.
    func radioFrame(by baseStation: BLEDevice, now: Date) -> TelemetryData? {
        guard let remote = relays.first(where: { $0.baseStation === baseStation })?.remote else { return nil }
        switch RocketFreshness.from(lastSeen: remote.lastSeen, now: now,
                                    padGapMs: remote.padGapMs(baseStation: baseStation.rocketConfig)) {
        case .live, .paced: return remote.telemetry
        case .stale, .lost: return nil
        }
    }
}

// MARK: - What a row is made from

extension RocketProfileStore {

    /// Whether the board has the pyro settings of its rocket. `state` is the
    /// sync state of its own link; nil when it is heard through a base station,
    /// which can send it none.
    ///
    /// A rocket with no channel enabled misses nothing, unless the board still
    /// has one enabled by its newest `frame`: it would fire that one by the old
    /// settings (owner, 2026-12-28).
    func pyroSettings(of unitID: String, frame: TelemetryData,
                      state: ActiveRocketSyncer.SyncState?) -> PadVerdict.PyroSettings {
        guard owed(to: unitID).contains(.pyro), let settings = settings(of: rocketOfBoard(unitID)) else {
            return .onBoard
        }
        if PreflightChecklist.enabledPyroChannels(settings).isEmpty && PadVerdict.enabledChannels(frame).isEmpty {
            return .onBoard
        }
        if SettingsLimits.notSentText(.pyro, settings) != nil { return .notSent }
        switch state {
        case .reading, .sending, .confirmingPyro: return .sending
        default:                                  return .notSent
        }
    }

    /// What this phone knows of a board and its frame does not say, for the
    /// verdict of its pinned row and of its checklist. `direct`: its own link;
    /// nil when it is heard through a base station.
    func padKnown(of unitID: String, frame: TelemetryData, direct: BLEDevice?, registry: KnownDeviceStore,
                  syncer: ActiveRocketSyncer, sharesID: Bool = false) -> PadVerdict.Known {
        .init(pyroSettings: pyroSettings(of: unitID, frame: frame, state: direct.map(syncer.state)),
              sharesID: sharesID,
              updateUnfinished: direct.map(syncer.settingsHold) ?? false,
              family: direct?.boardFamily ?? registry.device(for: unitID)?.boardFamily)
    }
}

extension RocketProfileStore {
    /// Where `rocketId`'s pyro settings are on the way to `boards`. nil: there
    /// is nothing to say of it, as while nobody has set them. `link`: a board's
    /// own, while it is connected.
    func pyroDelivery(of rocketId: UUID, to boards: [String], link: (String) -> BLEDevice?, syncer: ActiveRocketSyncer,
                      name: (String) -> String) -> PyroDelivery? {
        guard let settings = settings(of: rocketId), settings.owned.contains(.pyro) else { return nil }
        let waiting = boards.filter { owed(to: $0).contains(.pyro) }
        if waiting.isEmpty {
            let reports = boards.compactMap { link($0)?.rocketConfig }
            return !reports.isEmpty && reports.allSatisfy {
                $0.pyroSource == .flightComputer && $0.pyroStoredOnFlightComputer == true
            } ? .onBoard : nil
        }
        if let why = SettingsLimits.notSentText(.pyro, settings) { return .refused(why) }
        guard let board = waiting.lazy.compactMap(link).first else { return .waiting(PyroDelivery.saved(for: waiting.map(name))) }
        let state = syncer.state(of: board)
        switch state {
        case .waitingForPower, .waitingInFlight, .waitingForDownload, .otherBoard, .failed, .asksPyro:
            return state.text.map { .waiting($0) }
        case .idle, .reading, .needsRocket, .sending, .confirmingPyro, .synced:
            return .sending
        }
    }
}

/// One rocket's row: what it is called and what it says.
struct NamedRow {
    let rocket: RocketSubject
    /// The rocket its board flies in, or the board while it is in none.
    let name: String
    /// The board, where `name` is not it.
    let board: String?
    /// Another row has the same `name`.
    let isTwin: Bool
    let row: PinnedRow

    /// What to call it where there is room for one name.
    var shortName: String { isTwin ? board ?? name : name }
}

extension BLEFleet {
    /// The rows of the dashboard, in the roster's order.
    /// - Parameter phone: where the phone is, nil while that is not known.
    func namedRows(store: RocketProfileStore, syncer: ActiveRocketSyncer, phone: CLLocationCoordinate2D?,
                   now: Date) -> [NamedRow] {
        let rockets = dashboardRockets
        let units = rockets.map { ($0.direct ?? $0.lost)?.unitID ?? knownDevices.heardBoard($0, now: now)?.unitID ?? "" }
        let names = units.map { store.rocket(store.rocketOfBoard($0))?.name }
        return rockets.indices.map { i in
            let rocket = rockets[i], unit = units[i]
            // On its own link it is next to the phone, and whether a charge is
            // still live matters more than where it is.
            let dropped = lostLink(of: rocket.lost)
            let away = rocket.direct != nil ? nil : phone.flatMap { phone in
                rocket.key.flatMap { lastValidRocketFixes[$0] }.map { fix in
                    PinnedRow.Away(from: phone, to: fix.coordinate)
                }
            }
            let frame = rocket.shownFrame(through: shownBaseStation)
            let row = PinnedRow.of(
                frame, relayed: rocket.direct == nil && dropped == nil,
                freshness: rocket.shownFreshness(now: now), now: now, away: away,
                known: store.padKnown(of: unit, frame: frame, direct: rocket.direct, registry: knownDevices,
                                      syncer: syncer, sharesID: RocketLink.sharesID(rocket, now: now)),
                powerOffSent: dropped?.poweringOff == true)
            return NamedRow(rocket: rocket, name: names[i] ?? rocket.name,
                            board: names[i] == nil || names[i] == rocket.name ? nil : rocket.name,
                            isTwin: names[i] != nil && names.filter { $0 == names[i] }.count > 1, row: row)
        }
    }
}

extension PinnedRow.Away {
    init(from phone: CLLocationCoordinate2D, to fix: CLLocationCoordinate2D) {
        self.init(
            distanceM: LocationManager.haversineDistance(lat1: phone.latitude, lon1: phone.longitude,
                                                         lat2: fix.latitude, lon2: fix.longitude),
            bearingDeg: LocationManager.bearing(lat1: phone.latitude, lon1: phone.longitude,
                                                lat2: fix.latitude, lon2: fix.longitude))
    }
}
