//
//  ActiveRocketSyncer.swift
//  TinkerRocketApp
//
//  Reconciles the connected rocket's own settings with the app's profile
//  for that airframe (issues #132, #915).  The ROCKET is source-of-truth on
//  connect: it reports what it has, the app adopts it into the profile bound
//  to that board, and nothing is written to the rocket unless the user asks.
//
//  Why this way round (#915 reverses #132): the rocket persists essentially
//  its whole config in NVS and reloads it at boot, so it already remembers
//  what it was configured as.  The hazard #132 was aiming at — flying the
//  wrong rocket's settings — is better solved by binding a profile to a
//  board's hardware id than by having the phone overwrite whatever it
//  connects to.  Under the old rule, connecting to a rocket while the phone
//  held a different airframe's profile silently reconfigured the vehicle:
//  fourteen config frames inside two seconds, no user action, no UI notice.
//
//  Lifecycle: the dashboard calls attach(device:store:) when a rocket
//  connects and detach() on disconnect.  While attached, the syncer pushes
//  the whole profile only on an explicit user act — switching the active
//  profile onto this board, or pushProfileToRocket() from the UI — and
//  surfaces the cal advisories (cal is board-specific — see MagCalData).
//
//  What the app can't see is FIRMWARE-DEPENDENT, not a fixed list (corrected
//  #1101 — this used to say the readback echoes "about half the editable
//  surface" and named servo trim 2-4, fin travel, fin layout, roll waypoints,
//  the flight stabilization parameters as permanently unreported). Since
//  dd659b6 the readback carries the servo, flight stabilization and roll groups, so
//  `unreportedGroups` is empty against current firmware.
//
//  It is computed, not hardcoded: RocketConfig.unreportedGroups derives the
//  list from which optional groups came back nil, so an older rocket still
//  names what its firmware does not report and the settings screen still
//  declines to claim it verified those values. Read the property, not this
//  comment, for what a given board actually echoes.
//

import Foundation
import Combine

final class ActiveRocketSyncer: ObservableObject {

    // Workaround for swiftlang/swift#87316: with SWIFT_DEFAULT_ACTOR_ISOLATION
    // = MainActor, the implicit isolated deinit routes through the runtime's
    // back-deploy shim (swift_task_deinitOnExecutorMainActorBackDeploy), which
    // aborts with "pointer being freed was not allocated" when the object is
    // deallocated inside a synchronous XCTest. This class has no deinit-time
    // logic, so skipping the executor hop is free — and it un-crashes every
    // test that creates and tears down an instance.
    nonisolated deinit {}

    enum SyncState: Equatable {
        case idle              // not connected, or base station
        case awaitingSync      // attached to a rocket; config readback not in yet (#375)
        case noProfile         // connected to a rocket but no active profile
        /// The board is in no rocket yet (first setup, or its rocket was
        /// deleted): nothing is read or sent until the user picks one
        /// (docs/plans/rockets-and-devices.md).
        case needsRocket
        case syncing           // an explicit push of the whole profile is in flight
        case synced            // profile and rocket agree on everything reported
        /// The rocket reported settings the profile disagreed with; the
        /// profile was updated to match and these groups changed (#915).
        /// Informational, not a fault — the rocket kept flying what it had.
        case adopted([String])
        case failed(String)
    }

    /// Calibration is tied to a physical board, so it can't be blindly pushed.
    /// Shared by mag cal and sensor cal.
    enum CalAdvisory: Equatable {
        case none
        case missing                                   // no cal anywhere — run calibration
        case boardMismatch(savedOn: String, current: String)  // profile cal is for another board
        case rocketHasUnsavedCal                       // rocket carries a cal the profile doesn't
    }

    @Published private(set) var syncState: SyncState = .idle
    @Published private(set) var magCalAdvisory: CalAdvisory = .none
    @Published private(set) var sensorCalAdvisory: CalAdvisory = .none
    /// A profile previously flown on the just-connected board, offered as a
    /// soft switch suggestion.  The user always confirms — never auto-applied.
    /// Since #915 binds the board's profile automatically this is normally
    /// nil (the bound profile IS the active one, and this excludes the active
    /// id); it still fires if a second profile claims the same board.
    @Published private(set) var suggestedProfileId: UUID?

    /// Name of a profile this syncer created for a board it had never seen,
    /// seeded from the rocket's own reported settings (#915).  Surfaced as an
    /// info line so a silently-created profile is never a surprise; cleared
    /// on detach.
    @Published private(set) var createdProfileName: String?

    /// Setting groups the CONNECTED rocket does not report back, so the app
    /// shows the profile's values for them and cannot verify them against the
    /// vehicle.  Empty once the firmware's config report has landed; the full
    /// pre-report list on older firmware, and the servo/fin/flight stabilization groups on
    /// a mini, which has none of that hardware.
    @Published private(set) var unreportedGroups: [String] = []

    /// Groups edited offline (or owed after a move between rockets) that were
    /// sent to the board on this connection, by label. Cleared on detach.
    @Published private(set) var sentOfflineGroups: [String] = []

    /// Groups the app sent this attach: the late one-shot adopts (orientation,
    /// extras, camera, antenna) must not read the board's older copy back over
    /// them before it reports the new one.
    private var protectedGroups: Set<ConfigGroup> = []

    /// The rocket this attach bound the board to. The map changes when the
    /// syncer itself records a binding, too; only a change to a different
    /// rocket is the user moving the board.
    private var boundRocketId: UUID?

    /// While the board moves between rockets: the settings set it leaves.
    private var leavingSettings: RocketProfile?

    /// Whether the app must send this rocket no settings now: a whole-rocket
    /// firmware update is running on it or was left unfinished, so its two
    /// computers may disagree, and a pyro config the new out computer saves is
    /// one the old flight computer refuses (RocketUpdatePlan.holdsSettings,
    /// docs/plans/rocket-firmware-bundle.md). Reading the rocket's settings
    /// goes on; offline edits stay owed, a profile switch and Send All send
    /// nothing, and the state says why. Set by the dashboard; nothing is held
    /// by default.
    var settingsHold: (BLEDevice) -> Bool = { _ in false }

    static let heldText = "Settings not sent: the firmware update has not finished. "
        + "Finish it in Settings > Firmware."

    private weak var device: BLEDevice?
    private weak var store: RocketProfileStore?
    private var cancellables = Set<AnyCancellable>()
    private var magCalReadPending = false
    private var sensorCalReadPending = false
    /// The orientation setting rides a LATER readback frame than the main
    /// config (the OC queues imu_orient after config_identity), so the first
    /// adoption pass usually runs without it.  Armed once per attach to
    /// re-adopt when it lands; never re-armed, so a later user edit isn't
    /// mistaken for a rocket report.
    private var orientAdoptArmed = false
    /// Armed once per attach, for the same reason as orientAdoptArmed: the
    /// #915 config-report frames arrive after the main config readback.
    private var extrasAdoptArmed = false
    /// Armed once per attach, for the same reason: when the first adoption
    /// found an ascent channel whose config_pyro_lim (the tilt since launch,
    /// min height and min climb) had not landed.  Firmware from before that
    /// frame never sends it, and the one-shot never fires.
    private var pyroLimitsAdoptArmed = false
    /// Armed once per attach when the first adoption found a camera type the
    /// flight computer had not vouched for (#1472) — typically a phone that
    /// connected before power-on.  Fires when a flight-computer-sourced one
    /// lands; never re-armed, so a later user edit isn't mistaken for a report.
    private var cameraAdoptArmed = false
    /// The same for the GNSS antenna offset, adopted only from the flight
    /// computer ("antsrc":"fc").  Held apart from `cancellables` so a profile
    /// switch and the user's own cmd 81 can cancel it (see
    /// armAntennaAdoptIfNeeded).  A cmd 81 also sets the flag, so the
    /// one-shot is never armed after one.
    private var antennaAdoptArmed = false
    private var antennaAdopt: AnyCancellable?
    /// The profile id THIS syncer made active while binding the board.  The
    /// active-profile subscription is delivered on a later main-queue turn,
    /// so it cannot tell our own bind from a user tap — without this, binding
    /// a board would fire handleActiveProfileSwitch() and push the profile
    /// straight back at the rocket, reinstating the exact #915 behaviour the
    /// bind exists to remove.  Consumed by the first matching callback.
    private var selfSelectedProfileId: UUID?

    /// Which role the current attach ran under.  A renamed device can
    /// mis-parse its type from the BLE name until config_identity lands
    /// (e.g. a rocket called "SUBSONIC" reads as a base station via the
    /// legacy substring check), so the role at attach time isn't final —
    /// see the re-evaluation in attach().
    private var attachedAsBaseStation = false

    // MARK: - Lifecycle

    func attach(device: BLEDevice, store: RocketProfileStore) {
        // Idempotent for the same device+store pair (#375): the dashboard
        // re-attaches on every device-list / active-device change, and a
        // redundant call must not tear down subscriptions or reset a .synced
        // state back through the pipeline. A NEW device object (reconnects
        // create one) intentionally falls through to a full re-attach.
        //
        // Exception: if the device's ROLE changed since we attached (the
        // config_identity readback corrected a name-based mis-parse), fall
        // through and re-attach under the right role — otherwise a rocket
        // first mis-read as a base station keeps profile sync silently
        // disabled for the whole session (the #375 failure mode, back
        // through a different door).
        if device === self.device && store === self.store
            && attachedAsBaseStation == device.isBaseStation { return }

        detach()
        self.device = device
        self.store = store
        attachedAsBaseStation = device.isBaseStation

        guard !device.isBaseStation else {
            // Base station is a read-only display of the active rocket; it
            // never receives a profile push.
            syncState = .idle
            return
        }

        // Visible from the first moment we're responsible for this rocket:
        // "connected but not yet pushed" must not render as silent .idle
        // (#375 — that silence is how an unsynced rocket reached the pad).
        syncState = .awaitingSync

        // Sync once, when the first config readback AND the hardware id are
        // both in hand.  unitID arrives in a later readback message than the
        // main config, and we need it for the mag-cal board check + the
        // last-used binding, so wait for both.
        device.$rocketConfig.combineLatest(device.$unitID)
            .filter { cfg, uid in cfg != nil && !uid.isEmpty }
            .first()
            .receive(on: DispatchQueue.main)
            .sink { [weak self] _ in self?.onReadyToSync() }
            .store(in: &cancellables)

        // Connect-time cal READ replies (only honoured right after we ask).
        device.$magCalStatus
            .compactMap { $0 }
            .receive(on: DispatchQueue.main)
            .sink { [weak self] status in self?.handleMagCalStatus(status) }
            .store(in: &cancellables)

        device.$sensorCalStatus
            .compactMap { $0 }
            .receive(on: DispatchQueue.main)
            .sink { [weak self] status in self?.handleSensorCalStatus(status) }
            .store(in: &cancellables)

        // The user moved this board to another rocket (or deleted its rocket)
        // while it is connected: bind again from the map.
        store.$rocketOfBoardMap
            .map { [weak device] map in device.flatMap { map[$0.unitID] } }
            .removeDuplicates()
            .dropFirst()
            .receive(on: DispatchQueue.main)
            .sink { [weak self] _ in self?.handleBoardRocketChange() }
            .store(in: &cancellables)

        // Re-push when the user switches the active profile mid-connection.
        store.$activeId
            .removeDuplicates()
            .dropFirst()
            .receive(on: DispatchQueue.main)
            .sink { [weak self] _ in self?.handleActiveProfileSwitch() }
            .store(in: &cancellables)

        // Any cmd 81 this attach is the user's act (pushProfileToRocket, or
        // the settings screen's own send): the late antenna adopt stands
        // down.  Not hopped to the main queue: the sends run on it, and the
        // one-shot is disarmed before the send returns.
        device.antennaOffsetSent
            .sink { [weak self] _ in self?.disarmAntennaAdopt() }
            .store(in: &cancellables)
    }

    func detach() {
        cancellables.removeAll()
        device = nil
        store = nil
        attachedAsBaseStation = false
        magCalReadPending = false
        sensorCalReadPending = false
        orientAdoptArmed = false
        extrasAdoptArmed = false
        pyroLimitsAdoptArmed = false
        cameraAdoptArmed = false
        antennaAdoptArmed = false
        antennaAdopt = nil
        selfSelectedProfileId = nil
        syncState = .idle
        magCalAdvisory = .none
        sensorCalAdvisory = .none
        suggestedProfileId = nil
        createdProfileName = nil
        unreportedGroups = []
        sentOfflineGroups = []
        protectedGroups = []
        boundRocketId = nil
    }

    // MARK: - Triggers

    private func onReadyToSync() {
        guard let device, !device.isBaseStation else { return }
        guard bindProfileToBoard() else {
            syncState = .needsRocket
            return
        }
        computeSuggestion()
        adoptRocketConfig()
    }

    /// The board's rocket changed while it is connected: the user moved it
    /// (its settings in the new rocket are owed to it, so they are sent), or
    /// its rocket was deleted (it waits for a new one).
    private func handleBoardRocketChange() {
        guard let device, let store, device.isConnected, !device.isBaseStation,
              device.rocketConfig != nil, !device.unitID.isEmpty,
              store.rocketOfBoard(device.unitID) != boundRocketId else { return }
        antennaAdopt = nil
        createdProfileName = nil
        sentOfflineGroups = []
        // The settings the board leaves: what it holds now for the groups
        // already sent this attach (see bindProfileToBoard).
        leavingSettings = store.activeProfile
        onReadyToSync()
        leavingSettings = nil
    }

    private func handleActiveProfileSwitch() {
        guard let device, let store, device.isConnected, !device.isBaseStation else { return }
        // No settings set at all (its rocket was deleted, or the board was
        // taken out of it): nothing to push; the board waits for a rocket.
        if store.activeId == nil {
            selfSelectedProfileId = nil
            store.clearDeleteFallbackMarker()
            syncState = .needsRocket
            return
        }
        // Our own bind, arriving late — not a user choice, so no push.
        if let mine = selfSelectedProfileId, store.activeId == mine {
            selfSelectedProfileId = nil
            return
        }
        // Any other switch, the delete fallback below included: the active
        // profile is no longer the one reconciled at connect, so the flight
        // computer's late antenna offset is not adopted into it.
        antennaAdopt = nil
        // #1043: the store fell back to a surviving profile because the ACTIVE
        // one was deleted. Also not a user choice — `profiles` is name-sorted,
        // so this is the alphabetically first profile, and pushing it would
        // send another airframe's pyro trigger modes to a connected board and
        // rebind the board to it, off a swipe with no confirmation.
        if let fallback = store.deleteFallbackActiveId, store.activeId == fallback {
            store.clearDeleteFallbackMarker()
            selfSelectedProfileId = nil
            return
        }
        store.clearDeleteFallbackMarker()
        selfSelectedProfileId = nil
        suggestedProfileId = nil   // user has chosen; drop the hint
        createdProfileName = nil
        // Choosing a different profile for a CONNECTED rocket is the explicit
        // "make this rocket fly these settings" act, so it still pushes the
        // whole profile — the one place #915 leaves the old behaviour intact.
        pushProfileToRocket()
    }

    // MARK: - Binding

    /// Make the connected board's settings in its rocket the active ones.
    /// Returns false when the board is in no rocket: it then waits for the
    /// user to pick one (setup sheet, or the "which rocket" sheet), and the
    /// map change re-runs this.
    ///
    /// The board's rocket is the one it was last in (`rocketOfBoard`). A store
    /// from before rockets, or one whose map lost the entry, falls back to the
    /// most recently updated settings set naming the board — the old #915 rule
    /// — and records it. Nothing is created for a board in no rocket: before
    /// rockets the app made a profile per new board silently; the user now
    /// chooses its rocket (docs/plans/rockets-and-devices.md).
    private func bindProfileToBoard() -> Bool {
        guard let device, let store, !device.unitID.isEmpty else { return false }
        let unit = device.unitID

        var viaClaimant = false
        if store.rocketOfBoard(unit) == nil,
           let claimant = RocketProfileStore.profile(boundToUnitID: unit, in: store.profiles),
           claimant.rocketId != nil {
            viaClaimant = true
            store.bind(claimant.id, toUnitID: unit)
        }
        guard let rid = store.rocketOfBoard(unit), store.rocket(rid) != nil,
              let settings = store.addBoard(unit, to: rid) else {
            boundRocketId = nil
            return false
        }
        boundRocketId = rid

        // Moved while attached into a set never read from it: the groups sent
        // this attach are what the board holds now, but its readback predates
        // those sends, so they come from the set it left, not the readback.
        if let left = leavingSettings, left.id != settings.id,
           settings.boardReadAt == nil, settings.pendingGroups.isEmpty,
           !protectedGroups.isEmpty {
            var merged = settings
            for g in protectedGroups { g.copy(from: left, into: &merged) }
            if merged != settings { store.update(settings.id) { $0 = merged } }
        }

        // Settings never read from a board and owing it nothing: this connect
        // reads them in whole, so listing every group as "changed" would be
        // noise. Said once instead, like a created profile used to be. A set
        // already bound to the board before rockets has flown on it, so its
        // differences are worth naming as before.
        if settings.boardReadAt == nil && settings.pendingGroups.isEmpty && !viaClaimant {
            createdProfileName = store.rocket(rid)?.name
        }
        if store.activeId != settings.id {
            selfSelectedProfileId = settings.id
            store.setActive(settings.id)
        }
        return true
    }

    // MARK: - Adoption (rocket wins)

    /// Take the rocket's reported settings into the bound profile.  Nothing is
    /// written to the rocket.
    ///
    /// `fromExtras`: the re-run of armExtrasAdoptIfNeeded.  It never takes the
    /// GNSS antenna offset (see armAntennaAdoptIfNeeded), and adds the groups
    /// it changed to an existing `.adopted` instead of replacing it.
    private func adoptRocketConfig(fromExtras: Bool = false) {
        guard let device, let store, device.isConnected else {
            syncState = .idle
            return
        }
        guard let profile = store.activeProfile else {
            syncState = .noProfile
            return
        }
        guard let cfg = device.rocketConfig else {
            syncState = .awaitingSync
            return
        }

        unreportedGroups = cfg.unreportedGroups

        // Groups edited offline (or owed after a move) are the app's to send,
        // and groups already sent this attach are the board's old copy until
        // it reports again: the rocket wins everywhere else (#915).
        let pending = fromExtras ? [] : ConfigGroup.parse(profile.pendingGroups)
        let keep = protectedGroups.union(pending)

        var probe = profile
        // The connect-time pass takes an "fc" antenna and an "oc" one arms
        // the late antenna adopt, so the extras re-run has none to take.
        var changed = Self.adopt(&probe, from: cfg, takeAntenna: !fromExtras)
        for g in keep { g.copy(from: profile, into: &probe) }
        changed = changed.filter { label in
            Self.configGroup(forAdoptLabel: label).map { !keep.contains($0) } ?? true
        }
        if probe != profile { store.update(profile.id) { $0 = probe } }

        // #1775 meets the offline queue: a pyro config the rocket would
        // refuse is held back (Self.send sends nothing), stays owed and kept
        // against the board's later reports like the rest of the queue, and
        // says so below rather than reading as sent.
        var heldPyroChannel: Int? = nil
        let firmwareHold = settingsHold(device)
        if !fromExtras && !firmwareHold {
            if !pending.isEmpty {
                let held = pending.filter { !Self.send($0, profile: probe, to: device) }
                let sent = pending.filter { !held.contains($0) }
                protectedGroups.formUnion(pending)
                sentOfflineGroups = sent.map(\.label)
                if held.contains(.pyro) {
                    heldPyroChannel = PyroTriggerRule.firstRefused(Self.pyroChannels(probe))
                }
                store.markSyncedWithBoard(profile.id)
                if !held.isEmpty {
                    store.update(profile.id) { $0.pendingGroups = held.map(\.rawValue) }
                }
            } else {
                store.markSyncedWithBoard(profile.id)
            }
        }

        // What the connect-time pass and the late one-shots already said
        // stands; the extras re-run adds to it.
        var groups: [String] = []
        if fromExtras, case .adopted(let existing) = syncState { groups = existing }
        groups += changed.filter { !groups.contains($0) }

        // A profile we just created from this same readback matches the rocket
        // by construction — reporting its every factory-default field as
        // "changed" would be noise.  The createdProfileName line covers it.
        syncState = (groups.isEmpty || createdProfileName != nil)
            ? .synced : .adopted(groups)
        if let ch = heldPyroChannel {
            syncState = .failed(PyroTriggerRule.notSentText(channel: ch))
        }
        // Not synced while held: offline edits are still owed, and the board
        // is not marked synced, so they go out with resumeAfterHold.
        if firmwareHold { syncState = .failed(Self.heldText) }

        armOrientationAdoptIfNeeded(device: device, cfg: cfg)
        armExtrasAdoptIfNeeded(device: device, cfg: cfg)
        armPyroLimitsAdoptIfNeeded(device: device, cfg: cfg)
        armCameraAdoptIfNeeded(device: device, cfg: cfg)
        armAntennaAdoptIfNeeded(device: device, cfg: cfg)

        syncMagCal(profile: profile, device: device)
        syncSensorCal(profile: profile, device: device)
    }

    /// The orientation setting arrives in a later readback frame than the main
    /// config, so adopt it again when it lands.  Only while it is still
    /// missing, only once, and only on firmware that reports it at all
    /// (pre-v3-orientation FCs never send the frame — the subscription simply
    /// never fires, and the profile keeps its own value).
    private func armOrientationAdoptIfNeeded(device: BLEDevice, cfg: RocketConfig) {
        guard cfg.imuOrientSetting == nil, !orientAdoptArmed else { return }
        orientAdoptArmed = true
        device.$rocketConfig
            .compactMap { $0?.imuOrientSetting }
            .first()
            .receive(on: DispatchQueue.main)
            .sink { [weak self] _ in self?.adoptOrientationOnly() }
            .store(in: &cancellables)
    }

    /// The three config-report frames land after the main config, in their own
    /// paced readback slots.  Re-adopt as they arrive so the profile picks up
    /// the fin layout and flight stabilization parameters without a reconnect.  Bounded to
    /// the connect burst by `extrasAdoptArmed`, so a later user edit — which
    /// also flows back through the report — isn't reported as the rocket
    /// disagreeing with the phone.
    ///
    /// The re-run adds the groups it changed to those already reported, and
    /// never touches the GNSS antenna offset (see armAntennaAdoptIfNeeded).
    private func armExtrasAdoptIfNeeded(device: BLEDevice, cfg: RocketConfig) {
        // Keyed on the three report groups, not on unreportedGroups: that list
        // also names the camera (#1472), which an out computer predating
        // "camsrc" never verifies — see configReportGroupsMissing.
        guard cfg.configReportGroupsMissing, !extrasAdoptArmed else { return }
        extrasAdoptArmed = true
        device.$rocketConfig
            .compactMap { $0 }
            .filter { !$0.configReportGroupsMissing }
            .first()
            .receive(on: DispatchQueue.main)
            .sink { [weak self] _ in self?.adoptRocketConfig(fromExtras: true) }
            .store(in: &cancellables)
    }

    /// Staging / air start: config_pyro_lim rides its own frame after
    /// config_pyro, so an adoption pass may run before it lands.  Re-adopt
    /// once when it does, by the extras re-run (adds to the groups already
    /// reported, never takes the antenna offset), and only while an ascent
    /// channel's limits are still unreported.  Bounded to once per attach,
    /// as the extras re-run is.
    private func armPyroLimitsAdoptIfNeeded(device: BLEDevice, cfg: RocketConfig) {
        guard cfg.pyroAscentLimitsMissing, !pyroLimitsAdoptArmed else { return }
        pyroLimitsAdoptArmed = true
        device.$rocketConfig
            .compactMap { $0 }
            .filter { !$0.pyroAscentLimitsMissing }
            .first()
            .receive(on: DispatchQueue.main)
            .sink { [weak self] _ in self?.adoptRocketConfig(fromExtras: true) }
            .store(in: &cancellables)
    }

    /// The camera type is adopted only from the flight computer (#1472).  With
    /// the rail off at connect the out computer can only offer its own copy, so
    /// the first adoption leaves the profile's camera alone; adopt the flight
    /// computer's once the rail comes up and its report lands.  Only while it
    /// is unverified, only once, and only on a rocket that reports a camera at
    /// all (the mini has none).
    private func armCameraAdoptIfNeeded(device: BLEDevice, cfg: RocketConfig) {
        guard cfg.cameraSource != nil, !cfg.cameraIsFlightComputerSourced,
              !cameraAdoptArmed else { return }
        cameraAdoptArmed = true
        device.$rocketConfig
            .compactMap { $0 }
            .filter { $0.cameraIsFlightComputerSourced }
            .first()
            .receive(on: DispatchQueue.main)
            .sink { [weak self] _ in self?.adoptCameraOnly() }
            .store(in: &cancellables)
    }

    /// The GNSS antenna offset is adopted only from the flight computer, by the
    /// camera's rule: with the rail off at connect the out computer offers only
    /// its copy of the last cmd 81, so adopt the flight computer's once its
    /// report lands.  Armed once per attach, by an adoption pass whose readback
    /// carries the setting but not as the flight computer's; never re-armed.
    ///
    /// The first flight computer report is written only into the profile the
    /// one-shot was armed on, still holding the offset it held then, and only
    /// if it differs; otherwise it is dropped and nothing is said.  Either way
    /// the one-shot is spent.
    ///
    /// The user's act disarms it.  Any cmd 81 this attach (pushProfileToRocket,
    /// the push on a profile switch, the settings screen's own send, all
    /// through BLEDevice.antennaOffsetSent) cancels it, and one sent before it
    /// armed keeps it from arming: with the rail off the cmd 81 waits in the
    /// out computer, and the flight computer's boot report still carries its
    /// old value as "fc".  The id and offset check cannot tell an untouched
    /// profile from one the user sent unchanged, or changed and set back, so
    /// it is kept only as a second guard.  A profile switch and a detach
    /// cancel the one-shot too.
    ///
    /// The other writers of the antenna: the connect-time adoption, which runs
    /// before this arms, takes an "fc" offset; the extras re-adopt
    /// (armExtrasAdoptIfNeeded) never takes it, since its readback can already
    /// hold the boot report (config_servo/guid/roll copy the current readback,
    /// the "fc" offset with it).
    ///
    /// Known limit: across a disconnect and reconnect before the flight
    /// computer applies a staged cmd 81, the new attach's connect-time
    /// adoption can take the flight computer's old value.  The out computer
    /// firmware is being changed to keep "antsrc":"oc" until a staged cmd 81
    /// is confirmed, which resolves it.
    private func armAntennaAdoptIfNeeded(device: BLEDevice, cfg: RocketConfig) {
        guard cfg.antennaOffset != nil, !cfg.antennaOffsetFromFlightComputer,
              !antennaAdoptArmed, let armedOn = store?.activeProfile else { return }
        let armedId = armedOn.id
        let armedOffset = armedOn.antennaOffset
        antennaAdoptArmed = true
        antennaAdopt = device.$rocketConfig
            .compactMap { $0 }
            .filter { $0.antennaOffsetFromFlightComputer && $0.antennaOffset != nil }
            .first()
            .receive(on: DispatchQueue.main)
            .sink { [weak self] in
                self?.adoptAntennaOnly(from: $0, armedId: armedId, armedOffset: armedOffset)
            }
    }

    /// The user sent the antenna offset (cmd 81): the late antenna adopt is
    /// cancelled, and the flag stays set so it is not armed again this attach
    /// (see armAntennaAdoptIfNeeded).
    private func disarmAntennaAdopt() {
        antennaAdoptArmed = true
        antennaAdopt = nil
    }

    private func adoptOrientationOnly() {
        guard !protectedGroups.contains(.imuOrient) else { return }
        guard let device, let store, device.isConnected,
              let profile = store.activeProfile,
              let setting = device.rocketConfig?.imuOrientSetting,
              setting != profile.imuOrientSetting
        else { return }
        store.update(profile.id) { $0.imuOrientSetting = setting }
        guard createdProfileName == nil else { return }
        var groups: [String] = []
        if case .adopted(let existing) = syncState { groups = existing }
        if !groups.contains(Self.groupImuOrientation) {
            groups.append(Self.groupImuOrientation)
        }
        syncState = .adopted(groups)
    }

    private func adoptCameraOnly() {
        guard let device, let store, device.isConnected,
              let cfg = device.rocketConfig, cfg.cameraIsFlightComputerSourced
        else { return }
        // The camera is verifiable now, whether or not the profile differs.
        unreportedGroups = cfg.unreportedGroups
        guard !protectedGroups.contains(.camera),
              let profile = store.activeProfile, cfg.cameraType != profile.cameraType
        else { return }
        store.update(profile.id) { $0.cameraType = cfg.cameraType }
        guard createdProfileName == nil else { return }
        var groups: [String] = []
        if case .adopted(let existing) = syncState { groups = existing }
        if !groups.contains(Self.groupCamera) {
            groups.append(Self.groupCamera)
        }
        syncState = .adopted(groups)
    }

    private func adoptAntennaOnly(from reported: RocketConfig, armedId: UUID,
                                  armedOffset: AntennaOffset) {
        guard !protectedGroups.contains(.antennaOffset) else { return }
        guard let device, let store, device.isConnected,
              reported.antennaOffsetFromFlightComputer,
              let antenna = reported.antennaOffset,
              let profile = store.activeProfile,
              // Another profile, or this one edited since: the user's value stands.
              profile.id == armedId, profile.antennaOffset == armedOffset,
              antenna != profile.antennaOffset
        else { return }
        store.update(profile.id) { $0.antennaOffset = antenna }
        guard createdProfileName == nil else { return }
        var groups: [String] = []
        if case .adopted(let existing) = syncState { groups = existing }
        if !groups.contains(Self.groupAntennaOffset) {
            groups.append(Self.groupAntennaOffset)
        }
        syncState = .adopted(groups)
    }

    /// A rocket update on `unitID` finished and lifted the settings hold:
    /// read the rocket again and send what was held back (offline edits).
    /// A profile switch made during the hold is not replayed; the user makes
    /// it again.
    func resumeAfterHold(unitID: String) {
        guard let device, device.unitID == unitID, device.isConnected,
              !device.isBaseStation, device.rocketConfig != nil,
              !settingsHold(device) else { return }
        adoptRocketConfig()
    }

    // MARK: - Explicit push (user-initiated only)

    /// Write the whole active profile to the connected rocket.  This is the
    /// old #132 connect-time behaviour, kept as a deliberate user action:
    /// provisioning a fresh board, cloning a known-good setup onto a
    /// replacement computer, or making the unreported groups true after
    /// editing them offline.
    func pushProfileToRocket() {
        guard let device, let store, device.isConnected, !device.isBaseStation else {
            syncState = .idle
            return
        }
        guard let profile = store.activeProfile else {
            syncState = .noProfile
            return
        }
        if settingsHold(device) {
            syncState = .failed(Self.heldText)
            return
        }

        syncState = .syncing

        // #1775: Self.send holds back a pyro config the rocket would refuse
        // and says so; everything else goes.
        let pyro = Self.pyroChannels(profile)
        var pyroSent = true
        for g in ConfigGroup.allCases where !Self.send(g, profile: profile, to: device) {
            if g == .pyro { pyroSent = false }
        }
        protectedGroups.formUnion(ConfigGroup.allCases)

        syncMagCal(profile: profile, device: device)
        syncSensorCal(profile: profile, device: device)

        // These are now the settings this board flies with, and it owes
        // nothing more.
        store.bind(profile.id, toUnitID: device.unitID)
        store.markSyncedWithBoard(profile.id)

        // #1775: sendPyroConfig held back a pyro config the rocket would
        // refuse (a channel left mid-edit, or one adopted from a record saved
        // before the check). Everything else went; this says the deployment
        // settings did not, rather than "Profile matches this rocket".
        if !pyroSent, let ch = PyroTriggerRule.firstRefused(pyro) {
            syncState = .failed(PyroTriggerRule.notSentText(channel: ch))
            return
        }

        // Optimistic, like the rest of the app's config writes (no per-command
        // ack on this link).  Hold "syncing" briefly so the badge is visible.
        DispatchQueue.main.asyncAfter(deadline: .now() + 0.8) { [weak self] in
            guard let self, case .syncing = self.syncState else { return }
            self.syncState = .synced
        }
    }

    /// The four pyro channels of `profile`, as sendPyroConfig and
    /// PyroTriggerRule take them, each with its ascent limits (tilt when it
    /// fires, tilt since launch, min height, min climb, delay until).
    static func pyroChannels(_ profile: RocketProfile) -> [PyroChannelConfig] {
        [
            (profile.pyro1Enabled, profile.pyro1TriggerMode, profile.pyro1TriggerValue,
             profile.pyro1MaxTiltDeg, profile.pyro1MaxTiltEverDeg,
             profile.pyro1AscentMinHeightM, profile.pyro1AscentMinClimbMps,
             profile.pyro1UntilOn, profile.pyro1UntilTiltDeg, profile.pyro1UntilMaxDelayS),
            (profile.pyro2Enabled, profile.pyro2TriggerMode, profile.pyro2TriggerValue,
             profile.pyro2MaxTiltDeg, profile.pyro2MaxTiltEverDeg,
             profile.pyro2AscentMinHeightM, profile.pyro2AscentMinClimbMps,
             profile.pyro2UntilOn, profile.pyro2UntilTiltDeg, profile.pyro2UntilMaxDelayS),
            (profile.pyro3Enabled, profile.pyro3TriggerMode, profile.pyro3TriggerValue,
             profile.pyro3MaxTiltDeg, profile.pyro3MaxTiltEverDeg,
             profile.pyro3AscentMinHeightM, profile.pyro3AscentMinClimbMps,
             profile.pyro3UntilOn, profile.pyro3UntilTiltDeg, profile.pyro3UntilMaxDelayS),
            (profile.pyro4Enabled, profile.pyro4TriggerMode, profile.pyro4TriggerValue,
             profile.pyro4MaxTiltDeg, profile.pyro4MaxTiltEverDeg,
             profile.pyro4AscentMinHeightM, profile.pyro4AscentMinClimbMps,
             profile.pyro4UntilOn, profile.pyro4UntilTiltDeg, profile.pyro4UntilMaxDelayS),
        ]
    }

    /// Send one config group of `profile` to the board: the frames
    /// pushProfileToRocket sends for it, in the same order. False only for a
    /// pyro config the rocket would refuse (#1775), which is not sent.
    @discardableResult
    static func send(_ group: ConfigGroup, profile: RocketProfile, to device: BLEDevice) -> Bool {
        switch group {
        case .servo:
            device.sendServoConfig(
                biases: [profile.servoBias1, profile.servoBias2,
                         profile.servoBias3, profile.servoBias4],
                hz: profile.servoHz, minUs: profile.servoMinUs, maxUs: profile.servoMaxUs,
                finMinDeg: profile.finMinDeg, finMaxDeg: profile.finMaxDeg)
        case .pid:
            device.sendPIDConfig(
                kp: profile.pidKp, ki: profile.pidKi, kd: profile.pidKd,
                minCmd: profile.pidMinCmd, maxCmd: profile.pidMaxCmd)
        case .servoEnable:
            device.sendServoControlConfig(enabled: profile.servoControlEnabled)
        case .gainSchedule:
            device.sendGainScheduleConfig(enabled: profile.gainScheduleEnabled)
        case .rollControl:
            device.sendRollControlConfig(useAngleControl: profile.useAngleControl,
                                         rollDelayMs: profile.rollDelayMs,
                                         rateCapDps: profile.rateCapDps,
                                         kpAngle: profile.kpAngle,
                                         integralSepThreshold: profile.integralSepThreshold,
                                         rollMinSpeedMps: profile.rollMinSpeedMps)
        case .rollProfile:
            // mode byte is a legacy wire field (pre-v4 firmware); always send .angle
            device.sendRollProfile(waypoints: profile.rollWaypoints.map {
                (time: $0.timeSeconds, angle: $0.angleDeg, mode: RollSegmentMode.angle.rawValue)
            })
        case .flightStabilization:
            device.sendFlightStabilizationConfig(enabled: profile.flightStabilizationEnabled,
                                      navGain: profile.pnNavGain, maxAccel: profile.pnMaxAccel,
                                      accelToFin: profile.pnAccelToFin, maxFinDeg: profile.pnMaxFinDeg,
                                      minSpeed: profile.pnMinSpeed, coastDelayMs: profile.pnCoastDelayMs,
                                      targetMode: profile.pnTargetMode,
                                      targetE: profile.pnTargetE, targetN: profile.pnTargetN,
                                      targetAlt: profile.pnTargetAltM,
                                      kpPos: profile.pnKpPos, kdVel: profile.pnKdVel,
                                      flightStabilizationLaw: profile.pnFlightStabilizationLaw,
                                      tiltLimitBoostDeg: profile.pnTiltLimitBoostDeg,
                                      tiltLimitCoastDeg: profile.pnTiltLimitCoastDeg)
        case .finLayout:
            device.sendFinConfig(ringMode: profile.finRingMode,
                                 servoAtSlot: profile.finServoAtSlot,
                                 reverse: profile.finReverse,
                                 rollReverse: profile.finRollReverse)
        case .camera:
            device.sendCameraConfig(cameraType: profile.cameraType)
        case .imuOrient:
            device.sendImuOrientationConfig(profile.imuOrientSetting)
        case .imuRate:
            device.sendImuRateConfig(profile.imuRateHz)
        case .gnssLog:
            device.sendGnssLogConfig(profile.gnssLogSetting)   // an out computer without cmd 79 ignores it
        case .antennaOffset:
            device.sendAntennaOffsetConfig(profile.antennaOffset)   // and one without cmd 81 this
        case .pyro:
            return device.sendPyroConfig(channels: pyroChannels(profile))
        }
        return true
    }

    /// The config group an adoption label belongs to, or nil for a label
    /// this does not know.
    static func configGroup(forAdoptLabel label: String) -> ConfigGroup? {
        switch label {
        case groupServoTrim, groupServoTiming, groupServoTrim24, groupFinTravel: return .servo
        case groupPidGains: return .pid
        case groupServoControl: return .servoEnable
        case groupGainSchedule: return .gainSchedule
        case groupRollControl: return .rollControl
        case groupRollProfile: return .rollProfile
        case groupFlightStabilizationEnable, groupFlightStabilizationParams: return .flightStabilization
        case groupFinLayout: return .finLayout
        case groupCamera: return .camera
        case groupImuOrientation: return .imuOrient
        case groupImuRate: return .imuRate
        case groupGnssLog: return .gnssLog
        case groupAntennaOffset: return .antennaOffset
        default: return label.hasPrefix("Pyro ") ? .pyro : nil
        }
    }

    // MARK: - The precedence rule

    // Group labels for the "what the rocket disagreed about" line.  Groups,
    // not fields: "PID gains" reads better on a phone than five numbers, and
    // the settings screen is organised the same way.
    static let groupServoTrim      = "Servo trim"
    static let groupServoTiming    = "Servo timing"
    static let groupPidGains       = "PID gains"
    static let groupServoControl   = "Servo control"
    static let groupGainSchedule   = "Gain schedule"
    static let groupRollControl    = "Roll control"
    static let groupFlightStabilizationEnable = "Flight stabilization"
    static let groupCamera         = "Camera"
    static let groupImuOrientation = "IMU orientation"
    static let groupImuRate        = "IMU rate"
    static let groupGnssLog        = "GNSS log"
    static let groupAntennaOffset  = "GNSS antenna offset"
    // #915 firmware follow-up: reachable only once the rocket reports them.
    static let groupServoTrim24    = "Servo trim 2-4"
    static let groupFinTravel      = "Fin travel"
    static let groupFinLayout      = "Fin layout"
    static let groupFlightStabilizationParams = "Flight stabilization parameters"
    static let groupRollProfile    = "Roll profile"

    /// Reconcile a profile against what the rocket reported — rocket wins —
    /// and name the groups that differed.  Pure, so the precedence rule is
    /// testable without a peripheral (mirrors magCalSyncAction).
    ///
    /// Only fields the readback actually echoes are touched.  Anything the
    /// rocket doesn't report (see `unreportedGroups`) is left exactly as the
    /// profile has it, because the alternative — resetting it to a default we
    /// invented — would be a silent change of its own.
    ///
    /// Comparisons run at the precision the value crossed the wire at, so a
    /// profile Kp of 0.12 doesn't "differ" from a rocket reporting 0.1200
    /// every single connect.
    ///
    /// `takeAntenna` false: the profile keeps its GNSS antenna offset and the
    /// group is not named, whatever the rocket reported — the extras
    /// re-adopt's call, every time (see armAntennaAdoptIfNeeded).
    static func adopt(_ p: inout RocketProfile, from cfg: RocketConfig,
                      takeAntenna: Bool = true) -> [String] {
        var changed: [String] = []

        if p.servoBias1 != cfg.servoBias1 {
            p.servoBias1 = cfg.servoBias1
            changed.append(groupServoTrim)
        }

        if p.servoHz != cfg.servoHz || p.servoMinUs != cfg.servoMinUs
            || p.servoMaxUs != cfg.servoMaxUs {
            p.servoHz = cfg.servoHz
            p.servoMinUs = cfg.servoMinUs
            p.servoMaxUs = cfg.servoMaxUs
            changed.append(groupServoTiming)
        }

        if !same(p.pidKp, cfg.pidKp, decimals: 4)
            || !same(p.pidKi, cfg.pidKi, decimals: 4)
            || !same(p.pidKd, cfg.pidKd, decimals: 4)
            || !same(p.pidMinCmd, cfg.pidMinCmd, decimals: 1)
            || !same(p.pidMaxCmd, cfg.pidMaxCmd, decimals: 1) {
            p.pidKp = cfg.pidKp
            p.pidKi = cfg.pidKi
            p.pidKd = cfg.pidKd
            p.pidMinCmd = cfg.pidMinCmd
            p.pidMaxCmd = cfg.pidMaxCmd
            changed.append(groupPidGains)
        }

        // #1708: only the flight computer's own roll control and gain schedule
        // ("sensrc" / "gssrc":"fc"), by the camera's #1472 rule. Anything else
        // is the out computer's copy of the last cmd 14 / cmd 22 it relayed,
        // which the flight computer may not hold; adopting it let a connect
        // write the operator's last tap into the profile while the flight
        // computer flew something else (an FC that never got it, or a queue
        // that delivered it out of order), and let rail-off and rail-on
        // connects flip the profile between the two copies.
        if cfg.servoEnabledFromFlightComputer, p.servoControlEnabled != cfg.servoEnabled {
            p.servoControlEnabled = cfg.servoEnabled
            changed.append(groupServoControl)
        }

        if cfg.gainScheduleFromFlightComputer, p.gainScheduleEnabled != cfg.gainScheduleEnabled {
            p.gainScheduleEnabled = cfg.gainScheduleEnabled
            changed.append(groupGainSchedule)
        }

        // The three roll gains ride sentinels meaning "firmware default"
        // (#253).  When the rocket sends those, RocketConfig holds the app's
        // defaults rather than the vehicle's values — adopting them would
        // overwrite the profile with a number nobody chose.
        var rollDiffers = p.useAngleControl != cfg.useAngleControl
            || p.rollDelayMs != cfg.rollDelayMs
            || !same(p.rollMinSpeedMps, cfg.rollMinSpeedMps, decimals: 1)
        if cfg.rollGainsReported {
            rollDiffers = rollDiffers
                || !same(p.rateCapDps, cfg.rateCapDps, decimals: 1)
                || !same(p.kpAngle, cfg.kpAngle, decimals: 2)
                || !same(p.integralSepThreshold, cfg.integralSepThreshold, decimals: 1)
        }
        if rollDiffers {
            p.useAngleControl = cfg.useAngleControl
            p.rollDelayMs = cfg.rollDelayMs
            p.rollMinSpeedMps = cfg.rollMinSpeedMps
            if cfg.rollGainsReported {
                p.rateCapDps = cfg.rateCapDps
                p.kpAngle = cfg.kpAngle
                p.integralSepThreshold = cfg.integralSepThreshold
            }
            changed.append(groupRollControl)
        }

        // Only the flight computer's own on/off (config_guid "gen"), by the
        // camera's #1472 rule.  The config frame's "ge" is the out computer's
        // copy — its NVS until the FC's frames flow — and adopting it let a
        // connect with the rail off write a stale "on" into the profile that
        // nothing ever corrected (GTV Blue, 2026-11-01).  With no FC value the
        // profile is left alone and FlightStabilizationStateCheck says "unverified"; the
        // extras re-adopt picks the FC's up when config_guid lands.
        if let fcOn = cfg.flightStabilizationEnabledOnFlightComputer, p.flightStabilizationEnabled != fcOn {
            p.flightStabilizationEnabled = fcOn
            changed.append(groupFlightStabilizationEnable)
        }

        // #1472: only the flight computer's own camera type.  Anything else is
        // the out computer's copy of the last cmd 33 it relayed, which the FC
        // may never have applied — adopting it made the profile say RunCam
        // for a GoPro rocket, and the next "Send all" then switched the FC.
        if cfg.cameraIsFlightComputerSourced, p.cameraType != cfg.cameraType {
            p.cameraType = cfg.cameraType
            changed.append(groupCamera)
        }

        // nil = this firmware doesn't report it; keep what the profile has.
        if let orient = cfg.imuOrientSetting, p.imuOrientSetting != orient {
            p.imuOrientSetting = orient
            changed.append(groupImuOrientation)
        }
        if let rate = cfg.imuRateHz, p.imuRateHz != rate {
            p.imuRateHz = rate
            changed.append(groupImuRate)
        }
        if let log = cfg.gnssLogSetting, p.gnssLogSetting != log {
            p.gnssLogSetting = log
            changed.append(groupGnssLog)
        }
        // Only the flight computer's own antenna offset ("antsrc":"fc").
        // Anything else is the out computer's copy of the last cmd 81 it
        // relayed, which the flight computer may not hold (the #1472 camera
        // rule).
        if takeAntenna, cfg.antennaOffsetFromFlightComputer, let antenna = cfg.antennaOffset,
           p.antennaOffset != antenna {
            p.antennaOffset = antenna
            changed.append(groupAntennaOffset)
        }

        // Staging / air start: each ascent limit is adopted only where the
        // rocket reports it, a channel in an ascent mode ("p<n>t", the tilt
        // when it fires, in config_pyro; "p<n>te", "p<n>h" and "p<n>c", the
        // tilt since launch, min height and min climb, in config_pyro_lim,
        // each on its own: firmware from before config_pyro_lim reports only
        // the first); anywhere else the profile keeps its own, as the rocket
        // neither reads nor reports it there.  The profile's limits are the
        // "not reported" stand-ins.  Delay until ("p<n>ut" and "p<n>um", in
        // config_pyro_lim) likewise: reported off, the profile's switch goes
        // off and its predicted tilt and max delay stay for when it is
        // switched back on; reported on, all three are the rocket's.
        let profilePyro = Self.pyroChannels(p)
        let reportedTilt = [cfg.pyro1MaxTiltDeg, cfg.pyro2MaxTiltDeg, cfg.pyro3MaxTiltDeg, cfg.pyro4MaxTiltDeg]
        let reportedTiltEver = [cfg.pyro1MaxTiltEverDeg, cfg.pyro2MaxTiltEverDeg,
                                cfg.pyro3MaxTiltEverDeg, cfg.pyro4MaxTiltEverDeg]
        let reportedHeight = [cfg.pyro1AscentMinHeightM, cfg.pyro2AscentMinHeightM,
                              cfg.pyro3AscentMinHeightM, cfg.pyro4AscentMinHeightM]
        let reportedClimb = [cfg.pyro1AscentMinClimbMps, cfg.pyro2AscentMinClimbMps,
                             cfg.pyro3AscentMinClimbMps, cfg.pyro4AscentMinClimbMps]
        let reportedUntil = [cfg.pyro1UntilTiltDeg, cfg.pyro2UntilTiltDeg,
                             cfg.pyro3UntilTiltDeg, cfg.pyro4UntilTiltDeg]
        var pyro = cfg.pyroChannels { profilePyro[$0 - 1] }
        for i in 0..<4 {
            let ascent = PyroTriggerRule.isAscent(pyro[i].mode)
            if !ascent || reportedTilt[i] == nil { pyro[i].maxTiltDeg = profilePyro[i].maxTiltDeg }
            if !ascent || reportedTiltEver[i] == nil { pyro[i].maxTiltEverDeg = profilePyro[i].maxTiltEverDeg }
            if !ascent || reportedHeight[i] == nil { pyro[i].minHeightM = profilePyro[i].minHeightM }
            if !ascent || reportedClimb[i] == nil { pyro[i].minClimbMps = profilePyro[i].minClimbMps }
            if !ascent || reportedUntil[i] == nil {
                pyro[i].untilOn = profilePyro[i].untilOn
                pyro[i].untilTiltDeg = profilePyro[i].untilTiltDeg
                pyro[i].untilMaxDelayS = profilePyro[i].untilMaxDelayS
            }
        }
        // An ascent channel's delay crosses the wire to 0.01 s, a recovery
        // channel's to 0.1; the min height and climb to 0.1; the max delay
        // comes back to 0.01 s.
        for i in 0..<4 where profilePyro[i].enabled != pyro[i].enabled
            || profilePyro[i].mode != pyro[i].mode
            || !same(profilePyro[i].value, pyro[i].value,
                     decimals: PyroTriggerRule.isAscent(pyro[i].mode) ? 2 : 1)
            || profilePyro[i].maxTiltDeg != pyro[i].maxTiltDeg
            || profilePyro[i].maxTiltEverDeg != pyro[i].maxTiltEverDeg
            || !same(profilePyro[i].minHeightM, pyro[i].minHeightM, decimals: 1)
            || !same(profilePyro[i].minClimbMps, pyro[i].minClimbMps, decimals: 1)
            || untilDiffers(profilePyro[i], pyro[i]) {
            changed.append("Pyro \(i + 1)")
        }
        p.pyro1Enabled = pyro[0].enabled; p.pyro1TriggerMode = pyro[0].mode; p.pyro1TriggerValue = pyro[0].value
        p.pyro2Enabled = pyro[1].enabled; p.pyro2TriggerMode = pyro[1].mode; p.pyro2TriggerValue = pyro[1].value
        p.pyro3Enabled = pyro[2].enabled; p.pyro3TriggerMode = pyro[2].mode; p.pyro3TriggerValue = pyro[2].value
        p.pyro4Enabled = pyro[3].enabled; p.pyro4TriggerMode = pyro[3].mode; p.pyro4TriggerValue = pyro[3].value
        p.pyro1MaxTiltDeg = pyro[0].maxTiltDeg; p.pyro2MaxTiltDeg = pyro[1].maxTiltDeg
        p.pyro3MaxTiltDeg = pyro[2].maxTiltDeg; p.pyro4MaxTiltDeg = pyro[3].maxTiltDeg
        p.pyro1MaxTiltEverDeg = pyro[0].maxTiltEverDeg; p.pyro2MaxTiltEverDeg = pyro[1].maxTiltEverDeg
        p.pyro3MaxTiltEverDeg = pyro[2].maxTiltEverDeg; p.pyro4MaxTiltEverDeg = pyro[3].maxTiltEverDeg
        p.pyro1AscentMinHeightM = pyro[0].minHeightM; p.pyro2AscentMinHeightM = pyro[1].minHeightM
        p.pyro3AscentMinHeightM = pyro[2].minHeightM; p.pyro4AscentMinHeightM = pyro[3].minHeightM
        p.pyro1AscentMinClimbMps = pyro[0].minClimbMps; p.pyro2AscentMinClimbMps = pyro[1].minClimbMps
        p.pyro3AscentMinClimbMps = pyro[2].minClimbMps; p.pyro4AscentMinClimbMps = pyro[3].minClimbMps
        p.pyro1UntilOn = pyro[0].untilOn; p.pyro2UntilOn = pyro[1].untilOn
        p.pyro3UntilOn = pyro[2].untilOn; p.pyro4UntilOn = pyro[3].untilOn
        p.pyro1UntilTiltDeg = pyro[0].untilTiltDeg; p.pyro2UntilTiltDeg = pyro[1].untilTiltDeg
        p.pyro3UntilTiltDeg = pyro[2].untilTiltDeg; p.pyro4UntilTiltDeg = pyro[3].untilTiltDeg
        p.pyro1UntilMaxDelayS = pyro[0].untilMaxDelayS; p.pyro2UntilMaxDelayS = pyro[1].untilMaxDelayS
        p.pyro3UntilMaxDelayS = pyro[2].untilMaxDelayS; p.pyro4UntilMaxDelayS = pyro[3].untilMaxDelayS

        // ── The #915 firmware follow-up groups ─────────────────────────────
        // Each is nil on a rocket that cannot report it (pre-report firmware,
        // or the mini, which has none of this hardware).  nil means "we don't
        // know", and the only honest thing to do with that is leave the
        // profile alone — resetting it to an invented default would be a
        // silent change dressed up as a reconciliation.

        if let e = cfg.servoExtras {
            if p.servoBias2 != e.bias2 || p.servoBias3 != e.bias3
                || p.servoBias4 != e.bias4 {
                p.servoBias2 = e.bias2
                p.servoBias3 = e.bias3
                p.servoBias4 = e.bias4
                changed.append(groupServoTrim24)
            }

            // #449 made the profile store ONE travel number, from which the
            // endpoints are derived symmetrically.  An asymmetric rocket-side
            // cal therefore collapses to its span — the profile has no way to
            // express it, and inventing one here would be a bigger change
            // than the readback is asking for.
            let travel = e.finMaxDeg - e.finMinDeg
            if !same(p.finTravelDeg, travel, decimals: 2) {
                p.finTravelDeg = travel
                changed.append(groupFinTravel)
            }

            // Azimuths come back as degrees; the profile stores the ring slot
            // each servo sits in, which is what the GUI edits.
            let slots = Self.slotsFromAzimuths(e.finAzimuths)
            let reverse = (0..<4).map { e.finReverseMask & (1 << $0) != 0 }
            let rollReverse = (0..<4).map { e.finRollReverseMask & (1 << $0) != 0 }
            let ringMode = Self.ringModeFromAzimuths(e.finAzimuths)
            if let slots, p.finServoAtSlot != slots || p.finReverse != reverse
                || p.finRollReverse != rollReverse || p.finRingMode != ringMode {
                p.finServoAtSlot = slots
                p.finReverse = reverse
                p.finRollReverse = rollReverse
                p.finRingMode = ringMode
                changed.append(groupFinLayout)
            }
        }

        if let g = cfg.flightStabilizationExtras {
            if !same(p.pnNavGain, g.navGain, decimals: 2)
                || !same(p.pnMaxAccel, g.maxAccel, decimals: 1)
                || !same(p.pnAccelToFin, g.accelToFin, decimals: 2)
                || !same(p.pnMaxFinDeg, g.maxFinDeg, decimals: 1)
                || !same(p.pnMinSpeed, g.minSpeed, decimals: 1)
                || p.pnCoastDelayMs != g.coastDelayMs
                || p.pnTargetMode != g.targetMode
                || !same(p.pnTargetE, g.targetE, decimals: 1)
                || !same(p.pnTargetN, g.targetN, decimals: 1)
                || !same(p.pnTargetAltM, g.targetAltM, decimals: 1)
                || !same(p.pnKpPos, g.kpPos, decimals: 2)
                || !same(p.pnKdVel, g.kdVel, decimals: 2)
                || p.pnFlightStabilizationLaw != g.flightStabilizationLaw {
                p.pnNavGain = g.navGain
                p.pnMaxAccel = g.maxAccel
                p.pnAccelToFin = g.accelToFin
                p.pnMaxFinDeg = g.maxFinDeg
                p.pnMinSpeed = g.minSpeed
                p.pnCoastDelayMs = g.coastDelayMs
                p.pnTargetMode = g.targetMode
                p.pnTargetE = g.targetE
                p.pnTargetN = g.targetN
                p.pnTargetAltM = g.targetAltM
                p.pnKpPos = g.kpPos
                p.pnKdVel = g.kdVel
                p.pnFlightStabilizationLaw = g.flightStabilizationLaw
                changed.append(groupFlightStabilizationParams)
            }
        }

        // The tilt limits ride config_tilt, sent only by firmware that has
        // them; it lands before config_roll, so the extras re-adopt sees it.
        // Same group as the rest of the flight stabilization parameters.
        if let t = cfg.flightStabilizationTilt,
           !same(p.pnTiltLimitBoostDeg, t.boostDeg, decimals: 1)
            || !same(p.pnTiltLimitCoastDeg, t.coastDeg, decimals: 1) {
            p.pnTiltLimitBoostDeg = t.boostDeg
            p.pnTiltLimitCoastDeg = t.coastDeg
            if !changed.contains(groupFlightStabilizationParams) { changed.append(groupFlightStabilizationParams) }
        }

        if let wps = cfg.rollWaypoints {
            let differs = wps.count != p.rollWaypoints.count
                || zip(wps, p.rollWaypoints).contains {
                    !same($0.timeSeconds, $1.timeSeconds, decimals: 2)
                        || !same($0.angleDeg, $1.angleDeg, decimals: 1)
                }
            if differs {
                p.rollWaypoints = wps.map {
                    RollWaypoint(timeSeconds: $0.timeSeconds, angleDeg: $0.angleDeg)
                }
                changed.append(groupRollProfile)
            }
        }

        return changed
    }

    /// Ring mode from the reported azimuths: "+" is the on-axis set
    /// {0,90,180,270}, "×" the 45°-rotated one.  Anything else is treated as
    /// "+" — the profile has no third mode, and the azimuths still round-trip
    /// through finServoAtSlot.
    static func ringModeFromAzimuths(_ az: [Float]) -> UInt8 {
        let rotated = az.contains { a in
            let m = (a.truncatingRemainder(dividingBy: 90) + 90)
                .truncatingRemainder(dividingBy: 90)
            return abs(m - 45) < 1
        }
        return rotated ? 1 : 0
    }

    /// Invert the app's slot→servo mapping from the azimuths the FC reports.
    /// `finServoAtSlot[s]` is the servo (1-4) sitting at ring slot s, and the
    /// FC is told each servo's azimuth — so slot index is the azimuth's
    /// position in the ring.  Returns nil if the azimuths don't describe four
    /// distinct slots, in which case the layout is left alone rather than
    /// guessed at.
    static func slotsFromAzimuths(_ az: [Float]) -> [Int]? {
        guard az.count == 4 else { return nil }
        var slots = [Int](repeating: 0, count: 4)
        var filled = Set<Int>()
        for (servoIdx, a) in az.enumerated() {
            let norm = (a.truncatingRemainder(dividingBy: 360) + 360)
                .truncatingRemainder(dividingBy: 360)
            // FLOOR, not round-to-nearest: a slot IS a quadrant of the ring,
            // and the "×" layout's azimuths (45/135/225/315) land exactly on
            // rounding ties — where Swift breaks away from zero and Kotlin
            // breaks to even, so the two platforms derived DIFFERENT fin
            // mappings from the same rocket.  Flooring has no tie to break
            // and gives 0...3 for both ring modes.
            let slot = min(max(Int((norm / 90).rounded(.down)), 0), 3)
            if filled.contains(slot) { return nil }   // two servos, one slot
            filled.insert(slot)
            slots[slot] = servoIdx + 1                // servos are 1-based
        }
        return filled.count == 4 ? slots : nil
    }

    /// Equal once both sides are rounded to the decimals the value is
    /// serialised at in the readback JSON.
    ///
    /// #1090: compare the two values EXACTLY as the firmware serialises them —
    /// `snprintf("%.*f", decimals, (double)v)` — which is what this comment
    /// always claimed. The old form did a Float multiply and `.rounded()`
    /// (ties away from zero) while Android widened to Double and used
    /// `Math.round` (ties up), so the two platforms disagreed in two separate
    /// ways: a profile holding -20.05 against a rocket reporting "%.1f"
    /// "-20.0" made iOS compute exactly -200.5, round to -201, conclude the
    /// profile differed, overwrite it and show "Updated from this rocket" on
    /// EVERY connect, while Android stayed quiet. `String(format:)` is the C
    /// formatter, so this is the firmware's own rounding, ties included;
    /// Android matches it with BigDecimal/HALF_EVEN (its `String.format`
    /// rounds ties UP and would not agree).
    static func same(_ a: Float, _ b: Float, decimals: Int) -> Bool {
        String(format: "%.\(decimals)f", a) == String(format: "%.\(decimals)f", b)
    }

    /// Whether two channels' delay until differs: the switch, or, with it on,
    /// the predicted tilt or the max delay (to 0.01 s, as the readback
    /// carries it).  Off, the two values are not on the wire.
    static func untilDiffers(_ a: PyroChannelConfig, _ b: PyroChannelConfig) -> Bool {
        if a.untilOn != b.untilOn { return true }
        guard a.untilOn else { return false }
        return a.untilTiltDeg != b.untilTiltDeg || !same(a.untilMaxDelayS, b.untilMaxDelayS, decimals: 2)
    }

    // MARK: - Mag cal

    /// What to do with mag cal on connect, given the active profile's cal and
    /// the connected board's id.  Pure so it can be unit-tested without a
    /// peripheral (mirrors BLEDevice.autoApplyRefusalReason).
    enum MagCalSyncAction: Equatable {
        case push(MagCalData)                           // profile cal matches this board
        case warnMismatch(savedOn: String, current: String)  // cal is for another board
        case readRocket                                 // profile has none — query the rocket
    }

    static func magCalSyncAction(profileCal: MagCalData?,
                                 deviceUnitID: String) -> MagCalSyncAction {
        guard let cal = profileCal else { return .readRocket }
        if cal.calibratedOnUnitID == deviceUnitID {
            return .push(cal)
        }
        return .warnMismatch(savedOn: cal.calibratedOnUnitID, current: deviceUnitID)
    }

    private func syncMagCal(profile: RocketProfile, device: BLEDevice) {
        switch Self.magCalSyncAction(profileCal: profile.magCal,
                                     deviceUnitID: device.unitID) {
        case .push(let cal):
            magCalAdvisory = .none
            device.sendMagCalApply(cx: cal.offsetX, cy: cal.offsetY, cz: cal.offsetZ,
                                   fieldR_uT: cal.fieldR_uT, residualUT: cal.residualUT)
        case .warnMismatch(let savedOn, let current):
            magCalAdvisory = .boardMismatch(savedOn: savedOn, current: current)
        case .readRocket:
            // Ask the rocket whether it carries a cal so we can offer to import
            // it (rather than silently overwriting either side).
            magCalReadPending = true
            device.sendMagCalRead()
        }
    }

    private func handleMagCalStatus(_ status: MagCalStatus) {
        guard magCalReadPending else { return }   // only our connect-time READ
        magCalReadPending = false
        magCalAdvisory = (status.subType == .applied) ? .rocketHasUnsavedCal : .missing
    }

    /// Import the rocket's currently-applied cal into the active profile, tagged
    /// with this board's id.  Called from the UI when the user accepts the
    /// `rocketHasUnsavedCal` advisory.
    func importRocketCalIntoActiveProfile() {
        // #1074: `BLEDevice.unitID` is a non-optional String that starts "" and
        // is only filled by the config_identity readback ~1 s after connect.
        // Importing before it lands tagged the calibration with an EMPTY board
        // id, which no later board can match — so the profile carried a cal
        // that read as "saved on another board" forever. Android has refused
        // this since 1a54eb4; the advisory stays up, so the operator can
        // accept again a moment later.
        guard let device, let store,
              !device.unitID.isEmpty,
              let profile = store.activeProfile,
              let status = device.magCalStatus, status.subType == .applied
        else { return }
        store.update(profile.id) {
            $0.magCal = MagCalData(status: status, unitID: device.unitID)
        }
        magCalAdvisory = .none
    }

    // MARK: - Sensor cal (gyro + high-g) — mirrors mag cal

    enum SensorCalSyncAction: Equatable {
        case push(SensorCalData)
        case warnMismatch(savedOn: String, current: String)
        case readRocket
    }

    static func sensorCalSyncAction(profileCal: SensorCalData?,
                                    deviceUnitID: String) -> SensorCalSyncAction {
        guard let cal = profileCal else { return .readRocket }
        if cal.calibratedOnUnitID == deviceUnitID {
            return .push(cal)
        }
        return .warnMismatch(savedOn: cal.calibratedOnUnitID, current: deviceUnitID)
    }

    private func syncSensorCal(profile: RocketProfile, device: BLEDevice) {
        switch Self.sensorCalSyncAction(profileCal: profile.sensorCal,
                                        deviceUnitID: device.unitID) {
        case .push(let cal):
            sensorCalAdvisory = .none
            device.sendSensorCalApply(gyroX: cal.gyroX, gyroY: cal.gyroY, gyroZ: cal.gyroZ,
                                      hgX: cal.hgX, hgY: cal.hgY, hgZ: cal.hgZ)
        case .warnMismatch(let savedOn, let current):
            sensorCalAdvisory = .boardMismatch(savedOn: savedOn, current: current)
        case .readRocket:
            sensorCalReadPending = true
            device.sendSensorCalRead()
        }
    }

    private func handleSensorCalStatus(_ status: SensorCalStatus) {
        guard sensorCalReadPending else { return }
        sensorCalReadPending = false
        sensorCalAdvisory = status.valid ? .rocketHasUnsavedCal : .missing
    }

    /// After the six-face screen saved the high-g's alignment: the profile's
    /// sensor cal with the bias the flight computer now uses -- when the cal is
    /// this board's, whose connect-time push would otherwise put the older
    /// bias back under the new alignment. nil: nothing to change (no cal, or
    /// another board's, which is never pushed).
    static func sensorCalAfterHighGSave(profileCal: SensorCalData?, deviceUnitID: String,
                                        bias: [Float]) -> SensorCalData? {
        guard var cal = profileCal, !deviceUnitID.isEmpty, cal.calibratedOnUnitID == deviceUnitID,
              bias.count == 3 else { return nil }
        cal.hgX = bias[0]
        cal.hgY = bias[1]
        cal.hgZ = bias[2]
        return cal
    }

    func importRocketSensorCalIntoActiveProfile() {
        // #1074: same empty-unit-id guard as the mag-cal import above.
        guard let device, let store,
              !device.unitID.isEmpty,
              let profile = store.activeProfile,
              let status = device.sensorCalStatus, status.valid
        else { return }
        store.update(profile.id) {
            $0.sensorCal = SensorCalData(status: status, unitID: device.unitID)
        }
        sensorCalAdvisory = .none
    }

    // MARK: - Suggestion

    /// Off since rockets: a board has a settings set in every rocket it flies
    /// in, so "another profile last flew on this board" is the normal case,
    /// not a hint. The board's rocket is changed from the rocket page instead.
    private func computeSuggestion() {
        suggestedProfileId = nil
    }

    /// A profile previously flown on `unitID` other than the active one, or
    /// nil if none.  Pure for testability.
    static func suggestedProfile(in profiles: [RocketProfile],
                                 active: UUID?, unitID: String) -> UUID? {
        guard !unitID.isEmpty else { return nil }
        return profiles.first { $0.lastUsedUnitID == unitID && $0.id != active }?.id
    }
}

extension MagCalData {
    /// Snapshot a cal status frame into a savable profile cal, tagged with the
    /// board it was captured on.
    init(status: MagCalStatus, unitID: String) {
        self.init(offsetX: status.offsetX,
                  offsetY: status.offsetY,
                  offsetZ: status.offsetZ,
                  fieldR_uT: status.fieldR_uT,
                  residualUT: status.residualUT,
                  calibratedOnUnitID: unitID,
                  calibratedAt: Date())
    }
}

extension SensorCalData {
    /// Snapshot a sensor cal readback into a savable profile cal, tagged with
    /// the board it was captured on.
    init(status: SensorCalStatus, unitID: String) {
        self.init(gyroX: status.gyroX,
                  gyroY: status.gyroY,
                  gyroZ: status.gyroZ,
                  hgX: status.hgX,
                  hgY: status.hgY,
                  hgZ: status.hgZ,
                  calibratedOnUnitID: unitID,
                  calibratedAt: Date())
    }
}
