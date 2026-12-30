//
//  PreflightChecklistTests.swift
//  TinkerRocketAppTests
//
//  Pure-logic tests for the pre-flight checklist: effective-list
//  composition (live master template + per-rocket diff), auto-step
//  evaluation against telemetry / sync state, the run (ticks the app holds
//  until the operator resets), headings, and the progress rollup.
//

import XCTest
@testable import TinkerRocketApp

final class PreflightChecklistTests: XCTestCase {

    // MARK: - Helpers

    private func manual(_ title: String) -> PreflightItem {
        PreflightItem(title: title)
    }

    /// Telemetry with the given packed bits/fields, avoiding a live parser.
    private func telemetry(fs: Int = 0, ps: Int = 0, sats: Int = 0,
                           lat: Double? = nil, lon: Double? = nil) -> TelemetryData {
        var t = TelemetryData()
        t.voltage = 7.9     // on its flight battery
        t.flight_status_bits = fs
        t.pyro_status_bits = ps
        t.num_sats = sats
        t.latitude = lat
        t.longitude = lon
        return t
    }

    private func connectedCtx(fs: Int = 0, ps: Int = 0, sats: Int = 0,
                              lat: Double? = nil, lon: Double? = nil,
                              isRelay: Bool = false,
                              syncState: ActiveRocketSyncer.SyncState = .idle,
                              profile: RocketProfile? = nil) -> PreflightAutoContext {
        PreflightAutoContext(isConnected: true, hasTelemetry: true,
                             isRelay: isRelay,
                             telemetry: telemetry(fs: fs, ps: ps, sats: sats,
                                                  lat: lat, lon: lon),
                             syncState: syncState, profile: profile)
    }

    /// The settings of a rocket that has its pyro channels set, all four off.
    private func pyroSettings() -> RocketProfile {
        var p = RocketProfile.makeDefault(name: "pyro")
        p.owned = [.pyro]
        return p
    }

    /// A connected link whose frame is decoded from its JSON keys, so a key
    /// that did not fit is absent the way the firmware leaves it out.
    private func wire(_ keys: String, isRelay: Bool = false,
                      profile: RocketProfile? = nil) throws -> PreflightAutoContext {
        let frame = try JSONDecoder().decode(TelemetryData.self, from: Data("{\(keys)}".utf8))
        return PreflightAutoContext(isConnected: true, hasTelemetry: true, isRelay: isRelay,
                                    telemetry: frame, profile: profile)
    }

    // MARK: - Effective list

    func testEffectiveListIsMasterWhenNoConfig() {
        let master = PreflightMaster(items: [manual("A"), manual("B")])
        let items = PreflightChecklist.effectiveItems(master: master, config: nil)
        XCTAssertEqual(items.map(\.title), ["A", "B"])
    }

    func testEffectiveListExcludesDisabledAndAppendsExtras() {
        let a = manual("A"), b = manual("B")
        let master = PreflightMaster(items: [a, b])
        let config = PreflightRocketConfig(profileId: UUID(),
                                           disabledMasterIds: [a.id],
                                           extraItems: [manual("Extra")])
        let items = PreflightChecklist.effectiveItems(master: master, config: config)
        XCTAssertEqual(items.map(\.title), ["B", "Extra"])
    }

    /// The live-template contract: a master edit reaches a configured
    /// rocket without touching its stored diff.
    func testMasterEditFlowsThroughToConfiguredRocket() {
        var a = manual("A")
        let master = PreflightMaster(items: [a])
        let config = PreflightRocketConfig(profileId: UUID())
        a.title = "A, but sharper"
        let edited = PreflightMaster(items: [a])
        XCTAssertEqual(PreflightChecklist.effectiveItems(master: master, config: config)
                        .map(\.title), ["A"])
        XCTAssertEqual(PreflightChecklist.effectiveItems(master: edited, config: config)
                        .map(\.title), ["A, but sharper"])
    }

    // MARK: - Per-rocket ordering

    func testOrderedIdsReorderTheEffectiveList() {
        let a = manual("A"), b = manual("B")
        let master = PreflightMaster(items: [a, b])
        let extra = manual("Extra")
        // Custom order interleaves the extra between the master steps.
        let config = PreflightRocketConfig(profileId: UUID(),
                                           extraItems: [extra],
                                           orderedIds: [b.id, extra.id, a.id])
        XCTAssertEqual(PreflightChecklist.effectiveItems(master: master, config: config)
                        .map(\.title), ["B", "Extra", "A"])
    }

    func testUnlistedItemsAppendAfterTheOrderedBlock() {
        let a = manual("A"), b = manual("B")
        var master = PreflightMaster(items: [a, b])
        let config = PreflightRocketConfig(profileId: UUID(),
                                           orderedIds: [b.id, a.id])
        // A master step added AFTER the rocket's order was saved appends
        // at the end instead of vanishing or hijacking the custom order.
        let c = manual("C")
        master.items.append(c)
        XCTAssertEqual(PreflightChecklist.effectiveItems(master: master, config: config)
                        .map(\.title), ["B", "A", "C"])
    }

    func testStaleOrderedIdsAreSkipped() {
        let a = manual("A")
        let master = PreflightMaster(items: [a])
        // Order references a deleted step and excludes A behind a ghost id —
        // both are simply ignored.
        let config = PreflightRocketConfig(profileId: UUID(),
                                           orderedIds: [UUID(), a.id, UUID()])
        XCTAssertEqual(PreflightChecklist.effectiveItems(master: master, config: config)
                        .map(\.title), ["A"])
    }

    func testEmptyOrderIsTheDefaultOrder() {
        let a = manual("A"), b = manual("B")
        let master = PreflightMaster(items: [a, b])
        let config = PreflightRocketConfig(profileId: UUID(),
                                           extraItems: [manual("Extra")])
        XCTAssertEqual(PreflightChecklist.effectiveItems(master: master, config: config)
                        .map(\.title), ["A", "B", "Extra"])
    }

    // MARK: - Auto evaluation

    func testManualHasNoAutoStatus() {
        XCTAssertNil(PreflightChecklist.autoStatus(.manual, in: PreflightAutoContext()))
    }

    /// No link is nothing to judge by, not evidence against a step: it
    /// waits, so a tick the run already holds stays.
    func testEveryAutoKindWaitsWhenDisconnected() {
        let ctx = PreflightAutoContext()   // not connected
        for kind in PreflightItemKind.allCases where kind.isAuto {
            XCTAssertEqual(PreflightChecklist.autoStatus(kind, in: ctx),
                           .waiting("Not connected"), "\(kind)")
        }
    }

    func testConnectedNeedsTelemetry() {
        var ctx = PreflightAutoContext(isConnected: true)
        XCTAssertEqual(PreflightChecklist.autoStatus(.connected, in: ctx),
                       .waiting("Waiting for telemetry"))
        ctx.hasTelemetry = true
        XCTAssertEqual(PreflightChecklist.autoStatus(.connected, in: ctx), .satisfied)
    }

    /// The steps that are about the board say so.
    func testTheStepsOfTheBoardNameIt() {
        XCTAssertEqual(PreflightItemKind.connected.defaultTitle, "Board powered on & connected")
        XCTAssertEqual(PreflightItemKind.settingsSynced.defaultTitle, "Board settings confirmed")
        XCTAssertEqual(PreflightItemKind.settingsSynced.defaultDetail,
                       "The board reported its settings and they match the rocket's.")
    }

    /// Done only while the board is known to have every setting of its rocket;
    /// in any other state the step says what the sync line says.  A state that
    /// says the board lacks something is the step not being met; one that only
    /// says nobody knows yet is a wait.  (#915: settings taken from the board
    /// leave it `synced` too, with the groups on a line of their own.  They had
    /// a state, `adopted`.)
    func testSettingsSyncedFollowsSyncerState() {
        func status(_ state: ActiveRocketSyncer.SyncState, isRelay: Bool = false) -> PreflightAutoStatus? {
            PreflightChecklist.autoStatus(.settingsSynced, in: connectedCtx(isRelay: isRelay, syncState: state))
        }
        XCTAssertEqual(status(.synced), .satisfied)
        for (state, text) in lacking { XCTAssertEqual(status(state), .pending(text)) }
        for (state, text) in unknown { XCTAssertEqual(status(state), .waiting(text)) }
        // A relay link can't sync: it cannot check the step, which is not
        // pending-forever and not evidence against a tick either.  Whatever
        // the syncer says of another board.
        for state in [.synced] + (lacking + unknown).map(\.0) {
            XCTAssertEqual(status(state, isRelay: true), .cannotCheck(PreflightChecklist.needsDirectLink))
        }
    }

    /// The board lacks some of the rocket's settings.
    private let lacking: [(ActiveRocketSyncer.SyncState, String)] = [
        (.waitingForPower([.pyro]), "Power on the flight computer to send: Pyro."),
        (.waitingInFlight([.pyro]), "Not sent in flight: Pyro."),
        (.waitingForDownload([.pyro]), "Not sent during a file download: Pyro."),
        (.sending([.pid, .pyro]), "Sending the rocket's settings to this board: PID gains, Pyro..."),
        (.confirmingPyro, "Waiting for the flight computer to confirm: Pyro."),
        // A send the board did not take is the two disagreeing, not a wait.
        (.failed("The reason."), "The reason."),
    ]
    /// Nobody knows what the board has.
    private let unknown: [(ActiveRocketSyncer.SyncState, String)] = [
        (.idle, "Board settings not read yet"),
        (.reading, "Reading this board's settings..."),
        (.otherBoard("Bench 2"), "Not synced while Bench 2 is. Tap this board's rocket on the dashboard to sync it."),
        (.needsRocket(nil), "Not in a rocket. Choose the rocket this board flies in"),
        (.needsRocket(.erased), "Not in a rocket. Choose the rocket this board flies in"),
        (.waitingForPower([]), "Power on the flight computer to check its settings."),
    ]

    /// What the settings step goes by, the first that says something: the
    /// flight computer's flight stabilization and the sync state of the link it is read
    /// over, both on a direct link only, then what a board of the rocket is yet
    /// to be sent, on any link and on none.
    func testWhatTheSettingsStepGoesByInOrder() {
        let owed = "Waiting to send: Pyro."
        let flightStabilization = "Flight stabilization is OFF on this board, ON in the rocket's settings"
        func ctx(connected: Bool = true, isRelay: Bool = false, _ state: ActiveRocketSyncer.SyncState,
                 differs: Bool = false, owed: String? = nil) -> PreflightAutoContext {
            PreflightAutoContext(isConnected: connected, hasTelemetry: connected, isRelay: isRelay,
                                 syncState: state, owedSettings: owed,
                                 flightStabilization: differs ? .rocketOff : .agrees)
        }
        func status(_ ctx: PreflightAutoContext) -> PreflightAutoStatus? {
            PreflightChecklist.autoStatus(.settingsSynced, in: ctx)
        }
        let states = [.synced] + (lacking + unknown).map(\.0)
        for state in states {
            // 1. The flight stabilization, whatever else there is.
            XCTAssertEqual(status(ctx(state, differs: true)), .pending(flightStabilization), "\(state)")
            XCTAssertEqual(status(ctx(state, differs: true, owed: owed)), .pending(flightStabilization), "\(state)")
            // One that nothing confirms does not count against the step.
            var unverified = ctx(state)
            unverified.flightStabilization = .unverified("not reporting")
            XCTAssertEqual(status(unverified), status(ctx(state)), "\(state)")
        }
        // 2. What the state says the board lacks, before what it is owed.
        for (state, text) in lacking {
            XCTAssertEqual(status(ctx(state, owed: owed)), .pending(text), "\(state)")
        }
        // 3. What is owed: also where the state is synced (it is another
        // board that is owed it), or says nothing yet.
        for state in [.synced] + unknown.map(\.0) {
            XCTAssertEqual(status(ctx(state, owed: owed)), .pending(owed), "\(state)")
        }
        for state in states {
            // Through a base station and with no link nothing else counts.
            for differs in [false, true] {
                XCTAssertEqual(status(ctx(isRelay: true, state, differs: differs, owed: owed)),
                               .pending(owed), "\(state)")
                XCTAssertEqual(status(ctx(connected: false, state, differs: differs, owed: owed)),
                               .pending(owed), "\(state)")
                // 4. Nothing is owed: it can't be checked there.
                XCTAssertEqual(status(ctx(isRelay: true, state, differs: differs)),
                               .cannotCheck(PreflightChecklist.needsDirectLink), "\(state)")
                XCTAssertEqual(status(ctx(connected: false, state, differs: differs)),
                               .waiting("Not connected"), "\(state)")
            }
        }
        // 5. Only then is synced enough (testSettingsSyncedFollowsSyncerState).
        XCTAssertEqual(status(ctx(.synced)), .satisfied)
    }

    /// What is owed is about the settings step alone.
    func testWhatIsOwedChangesNoOtherStep() {
        var armed = pyroSettings()
        armed.pyro1Enabled = true
        let looks = [PreflightAutoContext()] + [false, true].map {
            connectedCtx(fs: 0x60, ps: 0x003, sats: 9, lat: 38, lon: -77, isRelay: $0, profile: armed)
        }
        for ctx in looks {
            var owed = ctx
            owed.owedSettings = "Waiting to send: Pyro."
            for kind in PreflightItemKind.allCases where kind != .settingsSynced {
                XCTAssertEqual(PreflightChecklist.autoStatus(kind, in: owed),
                               PreflightChecklist.autoStatus(kind, in: ctx), "\(kind)")
            }
        }
    }

    /// The sentences where a base station can't say which board it hears, the
    /// same in the Android app.
    func testTheWordsAboutASharedBoardID() {
        XCTAssertEqual(PreflightChecklist.pausedSharedNumber(rocketID: 2),
                       "Auto steps are paused over the base station: two boards may be using board ID 2. Connect to this rocket\u{2019}s board directly, or give one a different ID in My Devices.")
        XCTAssertEqual(PreflightChecklist.pausedTwoBoards(rocketID: 2),
                       "The base station can\u{2019}t tell which of your boards with board ID 2 this is, so no checklist is read. Connect to the board directly, or give one a different ID or name in My Devices.")
        XCTAssertEqual(PreflightChecklist.sharedNumberNoLine(rocketID: 2),
                       "Two boards may be using board ID 2, so the base station can\u{2019}t tell which of your boards this is. Open the checklist from the rocket\u{2019}s page, or give one a different ID in My Devices.")
        XCTAssertEqual(PreflightChecklist.nameNotHeard(rocketID: 2),
                       "The base station hasn\u{2019}t said yet which of your boards with board ID 2 this is, so no checklist is read. Connect to the board directly to read it now.")
    }

    /// A base station replays its last frame while the rocket is silent, and
    /// sends a zeroed placeholder before it has heard one.  Neither is the
    /// rocket's word, whatever its bits say.
    func testAFrameThatIsNotLiveIsNothingToJudgeBy() throws {
        var p = pyroSettings()
        p.pyro1Enabled = true
        let log = PreflightItem.auto(.loggingActive)
        let wait = PreflightAutoStatus.waiting("Waiting for telemetry")
        for status in [TelemetryData.DataStatus.stale, .syncing] {
            // Every bit good: still nothing to tick by.
            var good = connectedCtx(fs: 0x60, ps: 0x003, sats: 9, lat: 38, lon: -77, profile: p)
            good.telemetry.data_status = status
            for kind in [PreflightItemKind.connected, .gnssFix, .cameraRecording,
                         .loggingActive, .pyroContinuity] {
                XCTAssertEqual(PreflightChecklist.autoStatus(kind, in: good), wait, "\(kind) \(status)")
            }
            var relay = good
            relay.isRelay = true
            XCTAssertEqual(PreflightChecklist.autoStatus(.loraRegion, in: relay), wait, "\(status)")
            XCTAssertTrue(PreflightChecklist.observe(items: [log], config: nil, ctx: good).isEmpty,
                          "\(status)")

            // Every bit bad: a tick the run holds stays, and stays green.
            var bad = connectedCtx(fs: 0, profile: p)
            bad.telemetry.data_status = status
            let held = runConfig(verified: [log])
            XCTAssertTrue(PreflightChecklist.observe(items: [log], config: held, ctx: bad).isEmpty,
                          "\(status)")
            XCTAssertEqual(PreflightChecklist.autoState(log, in: bad, config: held),
                           .held(since: t0, note: "Waiting for telemetry"), "\(status)")
        }
        // A frame with no status key at all is live: older firmware sends none.
        let plain = try wire(#""st":"READY","fs":64"#)
        XCTAssertEqual(plain.telemetry.data_status, .live)
        XCTAssertEqual(PreflightChecklist.autoStatus(.loggingActive, in: plain), .satisfied)
        XCTAssertEqual(PreflightChecklist.observe(items: [log], config: nil, ctx: plain),
                       PreflightObservation(verified: [log.id]))
    }

    // MARK: - A frame cut short to fit the link ("tr":1)

    /// A frame cut short says nothing about a key that did not fit, and its
    /// flags then read clear.  So a flag is judged by whether its own key
    /// came: a set one is the rocket's word, a clear one only when "fs" was
    /// in the frame.
    func testAFrameCutShortIsJudgedKeyByKey() throws {
        let log = PreflightItem.auto(.loggingActive)
        let cam = PreflightItem.auto(.cameraRecording)
        let held = runConfig(verified: [log, cam])
        let wait = PreflightAutoStatus.waiting("Waiting for telemetry")

        // Set flags tick, cut short or not.
        let on = try wire(#""st":"READY","fs":96,"tr":1"#)
        XCTAssertTrue(on.telemetry.tier1_trimmed)
        XCTAssertEqual(PreflightChecklist.autoStatus(.loggingActive, in: on), .satisfied)
        XCTAssertEqual(PreflightChecklist.autoStatus(.cameraRecording, in: on), .satisfied)
        XCTAssertEqual(PreflightChecklist.observe(items: [log, cam], config: nil, ctx: on),
                       PreflightObservation(verified: [log.id, cam.id]))

        // "fs" came and both flags are clear: the rocket's word, and the
        // ticks come off.
        let off = try wire(#""st":"READY","fs":0,"h":1,"tr":1"#)
        XCTAssertEqual(PreflightChecklist.autoStatus(.loggingActive, in: off),
                       .pending("Not logging"))
        XCTAssertEqual(PreflightChecklist.autoStatus(.cameraRecording, in: off),
                       .pending("Not recording"))
        XCTAssertEqual(PreflightChecklist.observe(items: [log, cam], config: held, ctx: off),
                       PreflightObservation(lapsed: [log.id, cam.id]))

        // "fs" did not fit: clear means nothing, and nothing comes off.
        let cut = try wire(#""st":"READY","tr":1"#)
        XCTAssertEqual(PreflightChecklist.autoStatus(.loggingActive, in: cut), wait)
        XCTAssertEqual(PreflightChecklist.autoStatus(.cameraRecording, in: cut), wait)
        XCTAssertTrue(PreflightChecklist.observe(items: [log, cam], config: held, ctx: cut).isEmpty)
        XCTAssertEqual(PreflightChecklist.autoState(log, in: cut, config: held),
                       .held(since: t0, note: "Waiting for telemetry"))
        // The frame as a whole still counts: its state came.
        XCTAssertEqual(PreflightChecklist.autoStatus(.connected, in: cut), .satisfied)
    }

    /// Cut so short that not even the state came: the frame says nothing at
    /// all, whatever bits it carries.
    func testAFrameCutShortWithoutItsStateIsNothingToJudgeBy() throws {
        var p = pyroSettings()
        p.pyro1Enabled = true
        let kinds: [PreflightItemKind] = [.connected, .gnssFix, .cameraRecording,
                                          .loggingActive, .pyroContinuity]
        let items = kinds.map(PreflightItem.auto)
        let wait = PreflightAutoStatus.waiting("Waiting for telemetry")

        // Every bit good, and no "st".
        let good = #""fs":96,"ps":3,"nsat":9,"lat":38,"lon":-77,"vol":7.9,"tr":1"#
        let noState = try wire(good, profile: p)
        XCTAssertFalse(noState.telemetry.state_received)
        for kind in kinds {
            XCTAssertEqual(PreflightChecklist.autoStatus(kind, in: noState), wait, "\(kind)")
        }
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .loraRegion, in: try wire(good + #","h":1"#, isRelay: true)), wait)
        XCTAssertTrue(PreflightChecklist.observe(items: items, config: nil, ctx: noState).isEmpty)

        // Every bit bad, and no "st": the ticks the run holds stay.
        let bad = try wire(#""fs":0,"nsat":0,"lat":0,"lon":0,"tr":1"#, profile: p)
        let held = runConfig(verified: items)
        XCTAssertTrue(PreflightChecklist.observe(items: items, config: held, ctx: bad).isEmpty)

        // The same good keys with the state are the rocket's word.
        let withState = try wire(#""st":"READY","# + good, profile: p)
        for kind in kinds {
            XCTAssertEqual(PreflightChecklist.autoStatus(kind, in: withState), .satisfied, "\(kind)")
        }
    }

    /// A fix on a frame cut short ticks.  "No fix" is the rocket's word when
    /// the satellite count came and is too low, or came with both coordinates.
    func testAFixOnAFrameCutShortIsJudgedByItsOwnKeys() throws {
        let fix = PreflightItem.auto(.gnssFix)
        let held = runConfig(verified: [fix])
        func ctx(_ keys: String) throws -> PreflightAutoContext {
            try wire(#""st":"READY","tr":1,"# + keys)
        }
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .gnssFix, in: try ctx(#""nsat":9,"lat":38,"lon":-77"#)), .satisfied)

        // A base station sends no position at all while the count is zero:
        // the count alone is "no fix", and the tick comes off.
        let none = try ctx(#""nsat":0"#)
        XCTAssertEqual(PreflightChecklist.autoStatus(.gnssFix, in: none), .pending("No fix (0 sats)"))
        XCTAssertEqual(PreflightChecklist.observe(items: [fix], config: held, ctx: none),
                       PreflightObservation(lapsed: [fix.id]))
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .gnssFix, in: try ctx(#""nsat":3"#)), .pending("No fix (3 sats)"))

        // All three keys came and they are no fix: the tick comes off.
        let few = try ctx(#""nsat":2,"lat":38,"lon":-77"#)
        XCTAssertEqual(PreflightChecklist.autoStatus(.gnssFix, in: few), .pending("No fix (2 sats)"))
        XCTAssertEqual(PreflightChecklist.observe(items: [fix], config: held, ctx: few),
                       PreflightObservation(lapsed: [fix.id]))
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .gnssFix, in: try ctx(#""nsat":9,"lat":0,"lon":0"#)), .pending("No fix (9 sats)"))

        // The count did not fit, or with enough satellites (4 is enough)
        // the position did not, or half of it: nothing yet.
        let wait = PreflightAutoStatus.waiting("Waiting for telemetry")
        for keys in [#""lat":38,"lon":-77"#, #""nsat":9"#, #""nsat":4"#, #""nsat":9,"lat":38"#,
                     #""nsat":9,"lon":-77"#, #""fs":64"#] {
            let cut = try ctx(keys)
            XCTAssertEqual(PreflightChecklist.autoStatus(.gnssFix, in: cut), wait, keys)
            XCTAssertTrue(PreflightChecklist.observe(items: [fix], config: held, ctx: cut).isEmpty,
                          keys)
        }
    }

    /// "Simulated" is one of the flags.  A frame cut short that carries them
    /// and says INFLIGHT is a flight; without them it is not known to be a
    /// real one.
    func testAFrameCutShortIsAFlightOnlyWithItsFlags() throws {
        XCTAssertTrue(PreflightChecklist.showsFlight(try wire(#""st":"INFLIGHT","fs":0,"tr":1"#)))
        XCTAssertTrue(PreflightChecklist.showsFlight(try wire(#""st":"LANDED","fs":0,"tr":1"#)))
        XCTAssertTrue(PreflightChecklist.showsFlight(try wire(#""st":"READY","fs":1,"tr":1"#)))
        // The flags came and say simulated, or say the rocket is on the pad.
        XCTAssertFalse(PreflightChecklist.showsFlight(try wire(#""st":"INFLIGHT","fs":256,"tr":1"#)))
        XCTAssertFalse(PreflightChecklist.showsFlight(try wire(#""st":"READY","fs":0,"tr":1"#)))
        // The flags did not fit.
        XCTAssertFalse(PreflightChecklist.showsFlight(try wire(#""st":"INFLIGHT","tr":1"#)))
        XCTAssertFalse(PreflightChecklist.showsFlight(try wire(#""st":"LANDED","tr":1"#)))

        // With them, the run records its liftoff.
        let log = PreflightItem.auto(.loggingActive)
        XCTAssertEqual(PreflightChecklist.observe(items: [log], config: runConfig(verified: [log]),
                                                  ctx: try wire(#""st":"INFLIGHT","fs":0,"tr":1"#)),
                       PreflightObservation(launched: true))
    }

    /// A frame in a flight state without its flags cannot say whether the
    /// flight is simulated: it is neither a pad to judge nor a liftoff.
    /// Every step waits and nothing is recorded, so a held tick stays.
    func testAFlightStateThatCannotSayWhetherItIsSimulatedIsNothingToJudgeBy() throws {
        var p = pyroSettings()
        p.pyro1Enabled = true
        let kinds: [PreflightItemKind] = [.connected, .gnssFix, .cameraRecording,
                                          .loggingActive, .pyroContinuity]
        let items = kinds.map(PreflightItem.auto)
        let held = runConfig(verified: items)
        let wait = PreflightAutoStatus.waiting("Waiting for telemetry")
        // The fix and the pyro word came whole; "fs" did not.
        let rest = #""ps":3,"nsat":9,"lat":38,"lon":-77,"vol":7.9,"tr":1"#

        for state in ["INFLIGHT", "LANDED"] {
            let ctx = try wire(#""st":"\#(state)","# + rest, profile: p)
            for kind in kinds {
                XCTAssertEqual(PreflightChecklist.autoStatus(kind, in: ctx), wait, "\(kind) \(state)")
            }
            XCTAssertFalse(PreflightChecklist.showsFlight(ctx), state)
            // Nothing ticks, nothing comes off, and no liftoff is stamped.
            XCTAssertTrue(PreflightChecklist.observe(items: items, config: nil, ctx: ctx).isEmpty,
                          state)
            XCTAssertTrue(PreflightChecklist.observe(items: items, config: held, ctx: ctx).isEmpty,
                          state)
            XCTAssertEqual(PreflightChecklist.autoState(items[3], in: ctx, config: held),
                           .held(since: t0, note: "Waiting for telemetry"), state)
        }

        // On the pad the keys that came are the rocket's word.
        let pad = try wire(#""st":"READY","# + rest, profile: p)
        for kind in [PreflightItemKind.connected, .gnssFix, .pyroContinuity] {
            XCTAssertEqual(PreflightChecklist.autoStatus(kind, in: pad), .satisfied, "\(kind)")
        }
    }

    /// A base station on firmware from before "tr":2 (2026-12-17) marks every
    /// relayed frame of a rocket with a fix "tr":1, with all the vital keys
    /// in it.  Read as nothing to judge by, no list ticked over one.
    func testAnOlderBaseStationsFramesAreTheRocketsWord() throws {
        let here = PreflightItem.auto(.connected)
        let region = PreflightItem.auto(.loraRegion)
        let fix = PreflightItem.auto(.gnssFix)
        let log = PreflightItem.auto(.loggingActive)
        let items = [here, region, fix, log]
        let held = runConfig(verified: items)
        func relayed(_ state: String, fs: Int) throws -> PreflightAutoContext {
            try wire(#""rid":1,"run":"R","st":"\#(state)","fs":\#(fs),"nsat":11,"#
                     + #""lat":38.5,"lon":-77.5,"h":1,"tr":1"#, isRelay: true)
        }

        // On the pad, logging: connected, region, fix and logging all tick.
        let pad = try relayed("READY", fs: 0x40)
        XCTAssertTrue(pad.telemetry.tier1_trimmed)
        XCTAssertEqual(PreflightChecklist.observe(items: items, config: nil, ctx: pad),
                       PreflightObservation(verified: items.map(\.id)))
        XCTAssertTrue(PreflightChecklist.progress(items: items, config: held, ctx: pad).isComplete)

        // Logging stops: the held tick comes off.
        let quiet = try relayed("READY", fs: 0)
        XCTAssertEqual(PreflightChecklist.autoStatus(.loggingActive, in: quiet),
                       .pending("Not logging"))
        XCTAssertEqual(PreflightChecklist.observe(items: items, config: held, ctx: quiet),
                       PreflightObservation(lapsed: [log.id]))

        // INFLIGHT is a liftoff.
        let up = try relayed("INFLIGHT", fs: 0x41)
        XCTAssertTrue(PreflightChecklist.showsFlight(up))
        XCTAssertEqual(PreflightChecklist.observe(items: items, config: held, ctx: up),
                       PreflightObservation(launched: true))
    }

    /// A base station that has heard only the short kind of LoRa frame sends
    /// zeros for the rest: not logging, no satellites, not simulated.
    func testWhatABaseStationHasNotHeardYetIsNotTheRocketsWord() {
        let log = PreflightItem.auto(.loggingActive)
        let fix = PreflightItem.auto(.gnssFix)
        let held = runConfig(verified: [log, fix])
        let wait = PreflightAutoStatus.waiting("Waiting for telemetry")
        var half = connectedCtx(fs: 0, isRelay: true)       // health word 0
        XCTAssertEqual(PreflightChecklist.autoStatus(.loggingActive, in: half), wait)
        XCTAssertEqual(PreflightChecklist.autoStatus(.gnssFix, in: half), wait)
        XCTAssertTrue(PreflightChecklist.observe(items: [log, fix], config: held, ctx: half).isEmpty)
        // An in-flight state in it is no liftoff: simulated or not is unheard.
        half.telemetry.state = "INFLIGHT"
        XCTAssertFalse(PreflightChecklist.showsFlight(half))
        // A set flag is the rocket's word even then.
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .loggingActive, in: connectedCtx(fs: 0x40, isRelay: true)), .satisfied)
        // The fuller frame in: zeros now mean what they say.
        var whole = connectedCtx(fs: 0, isRelay: true)
        whole.telemetry.sensor_health = 1
        XCTAssertEqual(PreflightChecklist.autoStatus(.loggingActive, in: whole),
                       .pending("Not logging"))
        XCTAssertEqual(PreflightChecklist.observe(items: [log], config: held, ctx: whole),
                       PreflightObservation(lapsed: [log.id]))
        whole.telemetry.state = "INFLIGHT"
        XCTAssertTrue(PreflightChecklist.showsFlight(whole))
        // A direct link has no such window.
        XCTAssertEqual(PreflightChecklist.autoStatus(.loggingActive, in: connectedCtx(fs: 0)),
                       .pending("Not logging"))
    }

    /// The state and the launch flag ride the short kind of LoRa frame,
    /// "simulated" does not.  So a half-heard frame in a flight state is
    /// neither a pad to judge nor a liftoff: every step waits, nothing is
    /// recorded, and a held tick stays whatever its bit reads.
    func testAHalfHeardFrameInAFlightStateIsNothingToJudgeBy() {
        var p = pyroSettings()
        p.pyro1Enabled = true
        let cam = PreflightItem.auto(.cameraRecording)
        let kinds: [PreflightItemKind] = [.connected, .loraRegion, .gnssFix,
                                          .loggingActive, .pyroContinuity]
        let items = [cam] + kinds.map(PreflightItem.auto)
        let held = runConfig(verified: items)
        let wait = PreflightAutoStatus.waiting("Waiting for telemetry")

        // On the pad the half-heard frame still speaks for what rides it:
        // the rocket is there, it transmits, and its camera is not recording.
        let pad = connectedCtx(fs: 0, isRelay: true, profile: p)       // health word 0
        XCTAssertTrue(PreflightChecklist.relayHalfHeard(pad))
        XCTAssertEqual(PreflightChecklist.autoStatus(.connected, in: pad), .satisfied)
        XCTAssertEqual(PreflightChecklist.autoStatus(.loraRegion, in: pad), .satisfied)
        XCTAssertEqual(PreflightChecklist.autoStatus(.cameraRecording, in: pad),
                       .pending("Not recording"))

        // INFLIGHT, LANDED, or the launch flag on a pad state.
        for (state, fs) in [("INFLIGHT", 0), ("LANDED", 0), ("READY", 0x01)] {
            var half = pad
            half.telemetry.state = state
            half.telemetry.flight_status_bits = fs
            for kind in kinds + [.cameraRecording] {
                XCTAssertEqual(PreflightChecklist.autoStatus(kind, in: half), wait, "\(kind) \(state)")
            }
            XCTAssertFalse(PreflightChecklist.showsFlight(half), state)

            // A run with ticks: none comes off, the camera's included though
            // its bit reads clear, and no liftoff is stamped.
            XCTAssertTrue(PreflightChecklist.observe(items: items, config: held, ctx: half).isEmpty,
                          state)
            XCTAssertEqual(PreflightChecklist.autoState(cam, in: half, config: held),
                           .held(since: t0, note: "Waiting for telemetry"), state)
            // An empty run: nothing ticks, not even "connected" or the region.
            XCTAssertTrue(PreflightChecklist.observe(items: items, config: nil, ctx: half).isEmpty,
                          state)
            XCTAssertTrue(PreflightChecklist.observe(items: items, config: runConfig(), ctx: half).isEmpty,
                          state)
        }

        // The fuller frame in: the same flight state is a liftoff.
        var whole = pad
        whole.telemetry.state = "INFLIGHT"
        whole.telemetry.sensor_health = 1
        XCTAssertEqual(PreflightChecklist.observe(items: items, config: held, ctx: whole),
                       PreflightObservation(launched: true))
    }

    /// Flight computer switched off for the carry to the pad, out computer
    /// still connected: its frame says OFF with every flag clear.  That is
    /// the rocket saying nothing, not saying no.
    func testARocketSwitchedOffTakesNothingOff() {
        let log = PreflightItem.auto(.loggingActive)
        let here = PreflightItem.auto(.connected)
        var off = connectedCtx(fs: 0)
        off.telemetry.state = "OFF"
        let why = "Rocket power is off"
        XCTAssertEqual(PreflightChecklist.autoStatus(.loggingActive, in: off), .waiting(why))
        // "Powered on & connected" is not met by an out computer alone.
        XCTAssertEqual(PreflightChecklist.autoStatus(.connected, in: off), .waiting(why))
        let held = runConfig(verified: [log, here])
        XCTAssertTrue(PreflightChecklist.observe(items: [log, here], config: held, ctx: off).isEmpty)
        XCTAssertEqual(PreflightChecklist.autoState(log, in: off, config: held),
                       .held(since: t0, note: why))
        XCTAssertTrue(PreflightChecklist.observe(items: [log, here], config: nil, ctx: off).isEmpty)
        // Switched back on and not logging: that is the rocket's word.
        XCTAssertEqual(PreflightChecklist.observe(items: [log], config: held, ctx: connectedCtx(fs: 0)),
                       PreflightObservation(lapsed: [log.id]))
    }

    /// The standard flight day: pyro checked at the pad over Bluetooth, then
    /// the walk to the flight line and the base station.  LoRa carries no
    /// continuity bits, so read as they are they say "open" for a rocket that
    /// is not.
    func testPyroStepsAreNotTakenOffByABaseStation() {
        var p = pyroSettings()
        p.pyro1Enabled = true
        p.pyro2Enabled = true
        let cont = PreflightItem.auto(.pyroContinuity)
        let held = runConfig(verified: [cont])

        // Half heard: the health word, which carries continuity, has not come.
        // That is not "not read".
        let bare = connectedCtx(fs: 0x40, isRelay: true, profile: p)
        XCTAssertEqual(PreflightChecklist.autoStatus(.pyroContinuity, in: bare),
                       .waiting("Waiting for telemetry"))
        XCTAssertTrue(PreflightChecklist.observe(items: [cont], config: held, ctx: bare).isEmpty)
        XCTAssertEqual(PreflightChecklist.autoState(cont, in: bare, config: held),
                       .held(since: t0, note: "Waiting for telemetry"))

        // The health word in, and nothing about pyro in it: nobody has tested.
        var untested = bare
        untested.telemetry.sensor_health = 1
        XCTAssertEqual(PreflightChecklist.autoStatus(.pyroContinuity, in: untested),
                       .waiting("Ch 1, 2 not read"))
        XCTAssertTrue(PreflightChecklist.observe(items: [cont], config: held, ctx: untested).isEmpty)
        XCTAssertEqual(PreflightChecklist.autoState(cont, in: untested, config: held),
                       .held(since: t0, note: "Ch 1, 2 not read"))

        // Continuity does ride LoRa, in the health word: both measured good.
        var good = bare
        good.telemetry.sensor_health = (1 << 24) | (1 << 26)
        XCTAssertEqual(PreflightChecklist.autoStatus(.pyroContinuity, in: good), .satisfied)
        // Channel 2 measured open: that is the rocket's word, and the tick comes off.
        var open = bare
        open.telemetry.sensor_health = (1 << 24) | (3 << 26)
        XCTAssertEqual(PreflightChecklist.autoStatus(.pyroContinuity, in: open), .pending("Ch 2 open"))
        XCTAssertEqual(PreflightChecklist.observe(items: [cont], config: held, ctx: open),
                       PreflightObservation(lapsed: [cont.id]))
        // Older rocket firmware: only the configured-channel bits (12, 14).
        var older = bare
        older.telemetry.sensor_health = (1 << 12) | (3 << 14)
        XCTAssertEqual(PreflightChecklist.autoStatus(.pyroContinuity, in: older), .pending("Ch 2 open"))
    }

    func testGnssFixNeedsPositionAndSats() {
        // Same bar as LastValidRocketFix: real lat/lon + >= 4 sats.
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .gnssFix, in: connectedCtx(sats: 7, lat: 40.0, lon: -105.0)), .satisfied)
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .gnssFix, in: connectedCtx(sats: 3, lat: 40.0, lon: -105.0)),
            .pending("No fix (3 sats)"))
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .gnssFix, in: connectedCtx(sats: 9, lat: 0, lon: 0)),
            .pending("No fix (9 sats)"))
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .gnssFix, in: connectedCtx(sats: 9)),
            .pending("No fix (9 sats)"))
    }

    /// Before the first fix the count of satellites in the fix is 0 whatever
    /// the receiver hears. Where the rocket says what it tracks ("gt"), the
    /// row says so; the bar for the check itself does not move.
    func testGnssFixRowSaysWhatTheReceiverTracks() {
        var ctx = connectedCtx(sats: 0, lat: 0, lon: 0)
        ctx.telemetry.gnss_track = 7 | (42 << 8)
        XCTAssertEqual(PreflightChecklist.autoStatus(.gnssFix, in: ctx),
                       .pending("No fix (0 in the fix, 7 tracked, strongest 42 dB-Hz)"))
        // a receiver that hears nothing
        ctx.telemetry.gnss_track = 0
        XCTAssertEqual(PreflightChecklist.autoStatus(.gnssFix, in: ctx),
                       .pending("No fix (0 in the fix, 0 tracked)"))
        // tracked satellites are not a fix: the row stays pending however many
        ctx.telemetry.gnss_track = 20 | (45 << 8)
        XCTAssertEqual(PreflightChecklist.autoStatus(.gnssFix, in: ctx),
                       .pending("No fix (0 in the fix, 20 tracked, strongest 45 dB-Hz)"))
        // and a fix is satisfied with or without the word
        var fix = connectedCtx(sats: 7, lat: 40.0, lon: -105.0)
        fix.telemetry.gnss_track = 9 | (40 << 8)
        XCTAssertEqual(PreflightChecklist.autoStatus(.gnssFix, in: fix), .satisfied)
    }

    /// Waiting brings no fix from a module that does not answer, or that the
    /// flight computer left out: the row says so. One that answers reads as
    /// before.
    func testGnssFixRowSaysWhyNoneWillCome() {
        for (code, text) in [(1, TelemetryData.NoGnssReason.noAnswer.text), (2, "No fix (0 sats)"),
                             (3, TelemetryData.NoGnssReason.leftOut.text)] {
            var ctx = connectedCtx(sats: 0, lat: 0, lon: 0)
            ctx.telemetry.sensor_health = ctx.telemetry.sensor_health | 3 << 22
            ctx.telemetry.flight_status_bits |= code << 11
            XCTAssertEqual(PreflightChecklist.autoStatus(.gnssFix, in: ctx), .pending(text))
        }
    }

    // #2019: a rocket with no LoRa region sends nothing, in flight too.
    func testLoraRegionWaitsWhileTheRocketHasNone() {
        var direct = connectedCtx()
        XCTAssertEqual(PreflightChecklist.autoStatus(.loraRegion, in: direct),
                       .waiting("Board settings not read yet"))
        direct.rocketConfigRead = true
        direct.loraRegion = LoraRegion.none
        XCTAssertEqual(PreflightChecklist.autoStatus(.loraRegion, in: direct),
                       .pending(LoraRegionText.transmitterOff))
        direct.loraRegion = 1
        XCTAssertEqual(PreflightChecklist.autoStatus(.loraRegion, in: direct), .satisfied)
        // Firmware from before regions reports none: the step does not apply.
        direct.loraRegion = nil
        XCTAssertEqual(PreflightChecklist.autoStatus(.loraRegion, in: direct),
                       .notApplicable("This board's firmware reports no region"))
        // Heard through a base station: it transmits, so it has a region.
        XCTAssertEqual(PreflightChecklist.autoStatus(.loraRegion, in: connectedCtx(isRelay: true)),
                       .satisfied)
        XCTAssertEqual(PreflightItemKind.loraRegion.rawValue, "loraRegion")
    }

    func testCameraRecordingReadsFsBitAndProfile() {
        var withCam = RocketProfile.makeDefault(name: "cam")   // cameraType 2 = RunCam
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .cameraRecording, in: connectedCtx(fs: 0x20, profile: withCam)), .satisfied)
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .cameraRecording, in: connectedCtx(fs: 0, profile: withCam)),
            .pending("Not recording"))
        withCam.cameraType = 0
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .cameraRecording, in: connectedCtx(fs: 0x20, profile: withCam)),
            .notApplicable("No camera on this rocket"))
    }

    /// A Beetle has no camera port, and a profile defaults to RunCam: the step
    /// must stand aside for the board rather than wait on "Not recording".
    func testCameraRecordingStandsAsideOnABoardWithoutACamera() {
        let withCam = RocketProfile.makeDefault(name: "cam")   // cameraType 2 = RunCam
        var ctx = connectedCtx(fs: 0, profile: withCam)
        ctx.cameraAvailable = false
        XCTAssertEqual(PreflightChecklist.autoStatus(.cameraRecording, in: ctx),
                       .notApplicable("No camera on this board"))
    }

    func testLoggingActiveReadsFsBit() {
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .loggingActive, in: connectedCtx(fs: 0x40)), .satisfied)
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .loggingActive, in: connectedCtx(fs: 0)), .pending("Not logging"))
    }

    /// The log starts by itself at launch: on the pad the step asks for room.
    func testTheFlightLogIsReadyOnThePadWhenThereIsRoomForIt() throws {
        func step(_ keys: String, storage: Int? = 1) throws -> PreflightAutoStatus? {
            let h = storage.map { #","h":\#(1 + $0 << 20)"# } ?? ""
            return PreflightChecklist.autoStatus(.loggingActive, in: try wire(keys + h))
        }
        let pad = #""st":"PRELAUNCH","fs":16"#
        XCTAssertEqual(try step(pad), .satisfied)
        XCTAssertEqual(try step(pad, storage: 2), .pending("Log storage low"))
        XCTAssertEqual(try step(pad, storage: 3), .pending("Log storage full or not working"))
        // Recording by hand: low is no matter, not working still is.
        let recording = #""st":"PRELAUNCH","fs":80"#
        XCTAssertEqual(try step(recording, storage: 2), .satisfied)
        XCTAssertEqual(try step(recording, storage: 3), .pending("Log storage full or not working"))
        // The storage did not fit in the frame.
        XCTAssertEqual(try step(pad + #","tr":1"#, storage: nil), .waiting("Waiting for telemetry"))
        // Past the launch it has to run, but not in a simulated flight.
        XCTAssertEqual(try step(#""st":"INFLIGHT","fs":1"#), .pending("Not logging"))
        XCTAssertEqual(try step(#""st":"INFLIGHT","fs":257"#), .satisfied)
    }

    func testPyroContinuityChecksOnlyEnabledChannels() {
        var p = pyroSettings()
        p.pyro1Enabled = true
        p.pyro3Enabled = true
        // ch1 cont (0x002) + ch3 cont (0x020); ch2/4 open but disabled.
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .pyroContinuity, in: connectedCtx(ps: 0x002 | 0x020, profile: p)),
            .satisfied)
        // ch3's bit clear: nobody has measured it, which is not an open
        // circuit.  The pyro cards read it the same way.
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .pyroContinuity, in: connectedCtx(ps: 0x002, profile: p)),
            .waiting("Ch 3 not read"))
        // A measured open is the rocket's word, whatever the old bit says:
        // ch1 good (1 << 24), ch3 open (3 << 28).
        var measured = connectedCtx(ps: 0x002 | 0x020, profile: p)
        measured.telemetry.sensor_health = (1 << 24) | (3 << 28)
        XCTAssertEqual(PreflightChecklist.autoStatus(.pyroContinuity, in: measured),
                       .pending("Ch 3 open"))
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .pyroContinuity, in: connectedCtx(ps: 0, profile: pyroSettings())),
            .notApplicable("No pyro channels enabled"))
    }

    /// On USB power alone the hardware shows continuity on every channel, wired
    /// or not.  So closed channels tick only on the flight battery, on either
    /// link; no reading is no battery.  A tick earned on the battery stays when
    /// the board goes back on USB, and an open channel is real on either.
    func testPyroContinuityNeedsTheFlightBattery() {
        var p = pyroSettings()
        p.pyro1Enabled = true
        let cont = PreflightItem.auto(.pyroContinuity)
        let held = runConfig(verified: [cont])
        let needs = "Needs the flight battery (7.0 V or more)"
        for isRelay in [false, true] {
            func look(_ volts: Float?, open: Bool = false) -> PreflightAutoContext {
                var ctx = connectedCtx(ps: 0x002, isRelay: isRelay, profile: p)
                ctx.telemetry.sensor_health = open ? (3 << 24) : (1 << 24)
                ctx.telemetry.voltage = volts
                return ctx
            }
            for volts: Float? in [nil, 0, 5.2, 6.9] {
                let ctx = look(volts)
                XCTAssertEqual(PreflightChecklist.autoStatus(.pyroContinuity, in: ctx), .waiting(needs), "\(volts ?? -1)")
                XCTAssertTrue(PreflightChecklist.observe(items: [cont], config: nil, ctx: ctx).isEmpty)
                XCTAssertTrue(PreflightChecklist.observe(items: [cont], config: held, ctx: ctx).isEmpty)
                XCTAssertEqual(PreflightChecklist.autoState(cont, in: ctx, config: held), .held(since: t0, note: needs))
            }
            // 12.3: a Beetle's pack that is too high is a battery all the same.
            for volts: Float in [7.0, 8.4, 12.3] {
                XCTAssertEqual(PreflightChecklist.observe(items: [cont], config: nil, ctx: look(volts)),
                               PreflightObservation(verified: [cont.id]), "\(volts)")
            }
            // A LiFePO4 pack rests at about 6.6 V.
            func lifepo4(_ volts: Float) -> PreflightAutoContext {
                var ctx = look(volts)
                ctx.telemetry.battery_type = BatteryCode.lifepo4.rawValue
                return ctx
            }
            XCTAssertEqual(PreflightChecklist.autoStatus(.pyroContinuity, in: lifepo4(6.6)), .satisfied)
            XCTAssertEqual(PreflightChecklist.autoStatus(.pyroContinuity, in: lifepo4(5.2)),
                           .waiting("Needs the flight battery (6.4 V or more)"))
            // Cut short to fit the link, with the voltage left out: not heard.
            // One that came is the board's word on any frame.
            func cut(_ volts: Float?) -> PreflightAutoContext {
                var ctx = look(volts)
                ctx.telemetry.fields_trimmed = true
                ctx.telemetry.tier1_trimmed = true
                ctx.telemetry.state_received = true
                return ctx
            }
            XCTAssertEqual(PreflightChecklist.autoStatus(.pyroContinuity, in: cut(nil)),
                           .waiting("Waiting for telemetry"))
            XCTAssertEqual(PreflightChecklist.autoStatus(.pyroContinuity, in: cut(5.2)), .waiting(needs))
            XCTAssertEqual(PreflightChecklist.autoStatus(.pyroContinuity, in: cut(7.9)), .satisfied)
            XCTAssertEqual(PreflightChecklist.autoStatus(.pyroContinuity, in: look(5.2, open: true)),
                           .pending("Ch 1 open"))
            XCTAssertEqual(PreflightChecklist.observe(items: [cont], config: held, ctx: look(5.2, open: true)),
                           PreflightObservation(lapsed: [cont.id]))
        }
    }

    /// A rocket that nobody has set the pyro channels of, and no board that has
    /// any was read into: its settings hold four channels off that say nothing.
    /// "No pyro channels enabled" would tick both steps beside a board with
    /// charges on it.
    func testThePyroStepsWaitWhileThePyroSettingsAreNotKnown() {
        let wait = PreflightAutoStatus.waiting("Pyro settings not known yet")
        var notSet = RocketProfile.makeDefault(name: "new")
        notSet.owned = Set(ConfigGroup.allCases).subtracting([.pyro])
        for kind in [PreflightItemKind.pyroContinuity] {
            for profile in [RocketProfile.makeDefault(name: "new"), notSet, nil] {
                for isRelay in [false, true] {
                    // Whatever the frame's bits say, and with no frame at all.
                    var ctx = connectedCtx(ps: 0x003, isRelay: isRelay, profile: profile)
                    XCTAssertEqual(PreflightChecklist.autoStatus(kind, in: ctx), wait, "\(kind)")
                    ctx.hasTelemetry = false
                    XCTAssertEqual(PreflightChecklist.autoStatus(kind, in: ctx), wait, "\(kind)")
                }
            }
            // Set, and every channel off: that is the rocket's word.
            for isRelay in [false, true] {
                XCTAssertEqual(PreflightChecklist.autoStatus(
                    kind, in: connectedCtx(isRelay: isRelay, profile: pyroSettings())),
                    .notApplicable("No pyro channels enabled"), "\(kind)")
            }
            XCTAssertEqual(PreflightChecklist.autoStatus(kind, in: PreflightAutoContext(profile: notSet)),
                           .waiting("Not connected"), "\(kind)")
        }
        // Neither counts as done meanwhile.
        for isRelay in [false, true] {
            XCTAssertEqual(PreflightChecklist.progress(
                items: [.auto(.pyroContinuity)], config: nil,
                ctx: connectedCtx(ps: 0x003, isRelay: isRelay, profile: notSet)),
                PreflightProgress(done: 0, total: 1))
        }
    }

    /// Once the board has said that it has none stored, nothing comes by itself,
    /// and the rows say what to do. It is still a wait: four channels off that
    /// nobody chose are not "no pyro channels".
    func testThePyroStepsSayWhatToDoOnceTheBoardHasNone() {
        let notSet = PreflightAutoStatus.waiting("Pyro channels not set. Set them in the rocket's settings.")
        for kind in [PreflightItemKind.pyroContinuity] {
            var ctx = connectedCtx(syncState: .synced, profile: RocketProfile.makeDefault(name: "new"))
            XCTAssertEqual(PreflightChecklist.autoStatus(kind, in: ctx), .waiting("Pyro settings not known yet"),
                           "\(kind): in step, and it has not answered")
            ctx.pyroNotStored = true
            XCTAssertEqual(PreflightChecklist.autoStatus(kind, in: ctx), notSet, "\(kind)")
            // The rocket's own settings have the say once they are set.
            ctx.profile = pyroSettings()
            XCTAssertEqual(PreflightChecklist.autoStatus(kind, in: ctx),
                           .notApplicable("No pyro channels enabled"), "\(kind)")
        }
    }

    // MARK: - Progress rollup

    func testProgressCountsManualChecksAndAutoStates() {
        let m1 = manual("wadding"), m2 = manual("igniter")
        let cam = PreflightItem.auto(.cameraRecording)
        let master = PreflightMaster(items: [m1, m2, cam])
        var config = PreflightRocketConfig(profileId: UUID())
        config.checked[m1.id.uuidString] = Date()

        var profile = RocketProfile.makeDefault(name: "r")
        profile.cameraType = 0   // camera N/A → counts as done

        let items = PreflightChecklist.effectiveItems(master: master, config: config)
        let progress = PreflightChecklist.progress(
            items: items, config: config,
            ctx: connectedCtx(profile: profile))
        XCTAssertEqual(progress.done, 2)     // m1 checked + camera N/A
        XCTAssertEqual(progress.total, 3)
        XCTAssertFalse(progress.isComplete)
    }

    func testAutoStepCannotBeSatisfiedByManualCheck() {
        let cam = PreflightItem.auto(.cameraRecording)
        let master = PreflightMaster(items: [cam])
        var config = PreflightRocketConfig(profileId: UUID())
        // A stray checked entry for an auto item must not count.
        config.checked[cam.id.uuidString] = Date()

        let progress = PreflightChecklist.progress(
            items: master.items, config: config,
            ctx: connectedCtx(fs: 0, profile: RocketProfile.makeDefault(name: "r")))
        XCTAssertEqual(progress.done, 0)
        XCTAssertFalse(progress.isComplete)
    }

    func testEmptyChecklistIsNeverComplete() {
        let progress = PreflightChecklist.progress(items: [], config: nil,
                                                   ctx: PreflightAutoContext())
        XCTAssertFalse(progress.isComplete)
    }

    // MARK: - A run: ticks held until the operator resets

    private let t0 = Date(timeIntervalSince1970: 1_700_000_000)

    private func runConfig(verified: [PreflightItem] = [], lapsed: [PreflightItem] = [],
                           launchedAt: Date? = nil) -> PreflightRocketConfig {
        var c = PreflightRocketConfig(profileId: UUID())
        for i in verified { c.verified[i.id.uuidString] = t0 }
        for i in lapsed { c.lapsed[i.id.uuidString] = t0 }
        c.launchedAt = launchedAt
        return c
    }

    /// A live pad frame with the given state, for the liftoff rule.
    private func flightCtx(state: String, fs: Int = 0) -> PreflightAutoContext {
        var ctx = connectedCtx(fs: fs)
        ctx.telemetry.state = state
        return ctx
    }

    func testAnAutoStepSeenGoodIsRecordedOnce() {
        let log = PreflightItem.auto(.loggingActive)
        let seen = PreflightChecklist.observe(items: [log], config: nil,
                                              ctx: connectedCtx(fs: 0x40))
        XCTAssertEqual(seen, PreflightObservation(verified: [log.id]))
        // Already held: nothing more to write, frame after frame.
        XCTAssertTrue(PreflightChecklist.observe(items: [log], config: runConfig(verified: [log]),
                                                 ctx: connectedCtx(fs: 0x40)).isEmpty)
        XCTAssertEqual(PreflightChecklist.autoState(log, in: connectedCtx(fs: 0x40),
                                                    config: runConfig(verified: [log])),
                       .good(since: t0))
    }

    /// The reported "auto reset": a lost link un-ticked every auto step.
    func testALostLinkTakesNothingOff() {
        let log = PreflightItem.auto(.loggingActive)
        let config = runConfig(verified: [log])
        let gone = PreflightAutoContext()   // not connected
        XCTAssertEqual(PreflightChecklist.autoState(log, in: gone, config: config),
                       .held(since: t0, note: "Not connected"))
        XCTAssertTrue(PreflightChecklist.observe(items: [log], config: config, ctx: gone).isEmpty)
        XCTAssertTrue(PreflightChecklist.progress(items: [log], config: config, ctx: gone).isComplete)
        // Never seen good, the same lost link is just a step not done yet.
        XCTAssertEqual(PreflightChecklist.autoState(log, in: gone, config: nil),
                       .pending("Not connected"))
    }

    func testTheRocketReportingAStepBadOnThePadTakesItsTickOff() {
        let log = PreflightItem.auto(.loggingActive)
        let held = runConfig(verified: [log])
        let bad = connectedCtx(fs: 0)   // connected, telemetry says not logging
        XCTAssertEqual(PreflightChecklist.observe(items: [log], config: held, ctx: bad),
                       PreflightObservation(lapsed: [log.id]))
        // The frame before the record is written already shows it.
        XCTAssertEqual(PreflightChecklist.autoState(log, in: bad, config: held),
                       .lapsed(wasGood: t0, reason: "Not logging"))
        let lapsed = runConfig(lapsed: [log])
        XCTAssertEqual(PreflightChecklist.autoState(log, in: bad, config: lapsed),
                       .lapsed(wasGood: t0, reason: "Not logging"))
        XCTAssertFalse(PreflightChecklist.progress(items: [log], config: lapsed, ctx: bad).isComplete)
        // A lapse is not forgotten when the link then drops...
        XCTAssertEqual(PreflightChecklist.autoState(log, in: PreflightAutoContext(), config: lapsed),
                       .lapsed(wasGood: t0, reason: PreflightChecklist.notGoodWhenLastSeen))
        XCTAssertFalse(PreflightChecklist.progress(items: [log], config: lapsed,
                                                   ctx: PreflightAutoContext()).isComplete)
        // ...and good again is recorded afresh.
        XCTAssertEqual(PreflightChecklist.observe(items: [log], config: lapsed,
                                                  ctx: connectedCtx(fs: 0x40)),
                       PreflightObservation(verified: [log.id]))
    }

    /// A lapsed step on a look that cannot judge it now says only that it
    /// was not good when last seen.  The wait's own reason ("Not connected")
    /// would read as what is wrong with the step.
    func testALapsedStepThatCannotBeJudgedNowSaysNotGoodWhenLastSeen() {
        let log = PreflightItem.auto(.loggingActive)
        let lapsed = runConfig(lapsed: [log])
        let late = PreflightAutoState.lapsed(wasGood: t0,
                                             reason: PreflightChecklist.notGoodWhenLastSeen)
        XCTAssertEqual(PreflightChecklist.notGoodWhenLastSeen, "Not good when last seen")

        // No link, a link with no frame yet, a frame replayed from memory, a
        // rocket switched off, and a base station that has not heard the flag.
        var replay = connectedCtx(fs: 0)
        replay.telemetry.data_status = .stale
        var off = connectedCtx(fs: 0)
        off.telemetry.state = "OFF"
        let looks: [(String, PreflightAutoContext)] = [
            ("no link", PreflightAutoContext()),
            ("no frame", PreflightAutoContext(isConnected: true)),
            ("replay", replay),
            ("power off", off),
            ("half heard", connectedCtx(fs: 0, isRelay: true)),
        ]
        for (name, ctx) in looks {
            XCTAssertEqual(PreflightChecklist.autoState(log, in: ctx, config: lapsed), late, name)
            XCTAssertTrue(PreflightChecklist.observe(items: [log], config: lapsed, ctx: ctx).isEmpty,
                          name)
        }

        // The rocket saying what is wrong reads with that.
        XCTAssertEqual(PreflightChecklist.autoState(log, in: connectedCtx(fs: 0), config: lapsed),
                       .lapsed(wasGood: t0, reason: "Not logging"))
        // A step never seen good has no lapse to word: it reads with the wait.
        XCTAssertEqual(PreflightChecklist.autoState(log, in: PreflightAutoContext(), config: nil),
                       .pending("Not connected"))
    }

    /// Camera and logging stop at landing; that is the flight ending, not
    /// the checklist coming undone.
    func testFromLiftoffTheListStandsAsItStood() {
        let log = PreflightItem.auto(.loggingActive)
        let cam = PreflightItem.auto(.cameraRecording)
        let fix = PreflightItem.auto(.gnssFix)
        let items = [log, cam, fix]
        var config = runConfig(verified: [log], lapsed: [cam])

        // First sight of flight: liftoff is recorded, and nothing else.
        let landed = flightCtx(state: "LANDED", fs: 0)
        XCTAssertEqual(PreflightChecklist.observe(items: items, config: config, ctx: landed),
                       PreflightObservation(launched: true))
        // Shown frozen at once, before the stamp is written.
        XCTAssertEqual(PreflightChecklist.autoState(log, in: landed, config: config),
                       .held(since: t0, note: nil))

        config.launchedAt = t0
        XCTAssertTrue(PreflightChecklist.observe(items: items, config: config, ctx: landed).isEmpty)
        XCTAssertEqual(PreflightChecklist.autoState(log, in: landed, config: config),
                       .held(since: t0, note: nil))
        XCTAssertEqual(PreflightChecklist.autoState(cam, in: landed, config: config),
                       .lapsed(wasGood: t0, reason: PreflightChecklist.notGoodAtLiftoff))
        XCTAssertEqual(PreflightChecklist.autoState(fix, in: landed, config: config),
                       .pending(PreflightChecklist.notSeenBeforeLiftoff))

        // Restarted on the bench that evening, logging off: still frozen,
        // and a fix it gets now is not written into the flown run.
        let later = connectedCtx(fs: 0, sats: 9, lat: 38, lon: -77)
        XCTAssertTrue(PreflightChecklist.observe(items: items, config: config, ctx: later).isEmpty)
        XCTAssertEqual(PreflightChecklist.autoState(log, in: later, config: config),
                       .held(since: t0, note: nil))
        XCTAssertEqual(PreflightChecklist.autoState(fix, in: later, config: config),
                       .pending(PreflightChecklist.notSeenBeforeLiftoff))
    }

    /// Reset pressed in the recovery field: the rocket says LANDED until it
    /// is restarted, and that must not freeze the next flight's list.
    func testAResetRunIsNotFrozenByTheLastFlightStillOnTheAir() {
        let log = PreflightItem.auto(.loggingActive)
        let landed = flightCtx(state: "LANDED", fs: 0x40)
        XCTAssertTrue(PreflightChecklist.observe(items: [log], config: nil, ctx: landed).isEmpty)
        XCTAssertTrue(PreflightChecklist.observe(items: [log], config: runConfig(), ctx: landed).isEmpty)
        XCTAssertEqual(PreflightChecklist.autoState(log, in: landed, config: nil),
                       .pending(PreflightChecklist.stillReportsLastFlight))
    }

    /// The same reset, then a direct connection to the landed rocket.  Its
    /// settings answer before its first frame, so "Board settings confirmed"
    /// and "LoRa region set" read good with no frame in hand.  Written down
    /// then, the LANDED frame that follows would freeze the new run.  A tick
    /// is written only with a live frame that is no flight.
    func testAResetRunIsNotFrozenByStepsReadFromTheSettings() throws {
        let sync = PreflightItem.auto(.settingsSynced)
        let region = PreflightItem.auto(.loraRegion)
        let items = [sync, region]
        func look(_ ctx: PreflightAutoContext) -> PreflightAutoContext {
            var c = ctx
            c.syncState = .synced
            c.rocketConfigRead = true
            c.loraRegion = 1
            return c
        }
        // Connected, settings read and synced, no telemetry yet: both show
        // their live answer, and nothing is written.
        let gap = look(PreflightAutoContext(isConnected: true, hasTelemetry: false))
        XCTAssertEqual(PreflightChecklist.autoStatus(.settingsSynced, in: gap), .satisfied)
        XCTAssertEqual(PreflightChecklist.autoStatus(.loraRegion, in: gap), .satisfied)
        XCTAssertTrue(PreflightChecklist.observe(items: items, config: nil, ctx: gap).isEmpty)
        XCTAssertEqual(PreflightChecklist.autoState(sync, in: gap, config: nil), .good(since: nil))

        // The first frame says LANDED: no liftoff, and the rows wait.
        let landed = look(flightCtx(state: "LANDED", fs: 0x40))
        XCTAssertTrue(PreflightChecklist.showsFlight(landed))
        XCTAssertTrue(PreflightChecklist.observe(items: items, config: runConfig(), ctx: landed).isEmpty)
        XCTAssertEqual(PreflightChecklist.autoState(sync, in: landed, config: runConfig()),
                       .pending(PreflightChecklist.stillReportsLastFlight))

        // Telemetry gone quiet (a file download): that frame is no word either.
        var quiet = landed
        quiet.telemetry.data_status = .stale
        XCTAssertFalse(PreflightChecklist.showsFlight(quiet))
        XCTAssertTrue(PreflightChecklist.observe(items: items, config: runConfig(), ctx: quiet).isEmpty)

        // On the pad, or with the rocket's power off, both are written down.
        let pad = look(flightCtx(state: "READY"))
        XCTAssertEqual(PreflightChecklist.observe(items: items, config: nil, ctx: pad),
                       PreflightObservation(verified: [sync.id, region.id]))
        let off = look(flightCtx(state: "OFF"))
        XCTAssertEqual(PreflightChecklist.observe(items: items, config: nil, ctx: off),
                       PreflightObservation(verified: [sync.id, region.id]))

        // A live frame that is no pad writes nothing either: a flight state
        // that cannot say whether it is simulated, a frame cut short without
        // its state, and a power-off frame gone stale.
        func direct(_ keys: String) throws -> PreflightAutoContext { look(try wire(keys)) }
        let unsure = try direct(#""st":"LANDED","tr":1"#)
        XCTAssertFalse(PreflightChecklist.showsFlight(unsure))
        var staleOff = look(flightCtx(state: "OFF"))
        staleOff.telemetry.data_status = .stale
        for ctx in [unsure, try direct(#""fs":64,"tr":1"#), staleOff] {
            XCTAssertEqual(PreflightChecklist.autoStatus(.settingsSynced, in: ctx), .satisfied)
            XCTAssertTrue(PreflightChecklist.observe(items: items, config: nil, ctx: ctx).isEmpty)
        }

        // A tick comes off at once, frame or no frame: it can only happen to
        // a tick the run holds, and a failed send that waited for a frame was
        // lost when the link dropped first.
        let held = runConfig(verified: [sync])
        var failedGap = gap
        failedGap.syncState = .failed("no answer")
        guard case .pending(let why)? = PreflightChecklist.autoStatus(.settingsSynced, in: failedGap)
        else { return XCTFail("a failed send is not met") }
        XCTAssertEqual(PreflightChecklist.observe(items: [sync], config: held, ctx: failedGap),
                       PreflightObservation(lapsed: [sync.id]))
        XCTAssertEqual(PreflightChecklist.autoState(sync, in: failedGap, config: held),
                       .lapsed(wasGood: t0, reason: why))
        // Written, it stands with the link gone.
        let takenOff = runConfig(lapsed: [sync])
        XCTAssertEqual(PreflightChecklist.autoState(sync, in: PreflightAutoContext(),
                                                    config: takenOff),
                       .lapsed(wasGood: t0, reason: PreflightChecklist.notGoodWhenLastSeen))
        // Putting it back needs the frame, like any tick.  The step was off
        // at liftoff; on the reconnect beside the landed rocket it reads good
        // before the first frame.  Put back then, the LANDED frame would
        // freeze the list with it "Verified".
        XCTAssertEqual(PreflightChecklist.autoStatus(.settingsSynced, in: gap), .satisfied)
        XCTAssertTrue(PreflightChecklist.observe(items: [sync], config: takenOff, ctx: gap).isEmpty)
        // Meanwhile the row shows the live answer: good, with no time yet.
        XCTAssertEqual(PreflightChecklist.autoState(sync, in: gap, config: takenOff),
                       .good(since: nil))
        XCTAssertEqual(PreflightChecklist.observe(items: [sync], config: takenOff, ctx: landed),
                       PreflightObservation(launched: true))
        var flown = takenOff
        flown.launchedAt = t0.addingTimeInterval(1)
        XCTAssertEqual(PreflightChecklist.autoState(sync, in: landed, config: flown),
                       .lapsed(wasGood: t0, reason: PreflightChecklist.notGoodAtLiftoff))
        // On the pad it goes back on with the next frame.
        XCTAssertEqual(PreflightChecklist.observe(items: [sync], config: takenOff, ctx: pad),
                       PreflightObservation(verified: [sync.id]))

        // The LoRa region step, the other one read from the settings, goes
        // by the same rules: off without a frame, back on only with one.
        var noRegion = gap
        noRegion.loraRegion = LoraRegion.none
        XCTAssertEqual(PreflightChecklist.observe(items: [region], config: runConfig(verified: [region]),
                                                  ctx: noRegion),
                       PreflightObservation(lapsed: [region.id]))
        let regionOff = runConfig(lapsed: [region])
        XCTAssertTrue(PreflightChecklist.observe(items: [region], config: regionOff, ctx: gap).isEmpty)
        XCTAssertEqual(PreflightChecklist.observe(items: [region], config: regionOff, ctx: pad),
                       PreflightObservation(verified: [region.id]))

        // A list whose only tick is a settings step is still flown at liftoff.
        XCTAssertEqual(PreflightChecklist.observe(items: items, config: held, ctx: landed),
                       PreflightObservation(launched: true))
    }

    /// The same reset, heard through a base station.  While the rocket is
    /// silent it replays the last LANDED frame: that must not put ticks on the
    /// new run, or the next live LANDED frame would freeze it again.
    func testAResetRunIsNotFrozenByAReplayOfTheLastFlight() {
        let log = PreflightItem.auto(.loggingActive)
        let here = PreflightItem.auto(.connected)
        let fix = PreflightItem.auto(.gnssFix)
        let region = PreflightItem.auto(.loraRegion)
        let items = [log, here, fix, region]
        var replay = connectedCtx(fs: 0x40, sats: 9, lat: 38, lon: -77, isRelay: true)
        replay.telemetry.state = "LANDED"
        replay.telemetry.sensor_health = 1      // a whole relayed frame (relayHalfHeard)
        replay.telemetry.data_status = .stale
        var config = runConfig()
        let seen = PreflightChecklist.observe(items: items, config: config, ctx: replay)
        XCTAssertTrue(seen.isEmpty, "\(seen)")

        // And what a replay cannot add, the live frame after it does not freeze.
        var live = replay
        live.telemetry.data_status = .live
        XCTAssertTrue(PreflightChecklist.observe(items: items, config: config, ctx: live).isEmpty)
        XCTAssertEqual(PreflightChecklist.autoState(log, in: live, config: config),
                       .pending(PreflightChecklist.stillReportsLastFlight))

        // A step that does not apply is known from the settings, not from the
        // pad: holding one is no liftoff to record either.
        config.notApplicable[UUID().uuidString] = "No pyro channels enabled"
        XCTAssertFalse(PreflightChecklist.observe(items: items, config: config, ctx: live).launched)
    }

    func testFlightIsReadOffLiveRealFramesOnly() {
        XCTAssertTrue(PreflightChecklist.showsFlight(flightCtx(state: "INFLIGHT")))
        XCTAssertTrue(PreflightChecklist.showsFlight(flightCtx(state: "LANDED")))
        XCTAssertTrue(PreflightChecklist.showsFlight(flightCtx(state: "READY", fs: 0x01)))
        XCTAssertFalse(PreflightChecklist.showsFlight(flightCtx(state: "READY")))
        XCTAssertFalse(PreflightChecklist.showsFlight(flightCtx(state: "PRELAUNCH")))
        // A simulated flight is a bench test, not a flight day.
        XCTAssertFalse(PreflightChecklist.showsFlight(flightCtx(state: "INFLIGHT", fs: 0x100)))
        var stale = flightCtx(state: "LANDED")
        stale.telemetry.data_status = .stale
        XCTAssertFalse(PreflightChecklist.showsFlight(stale))
        var gone = flightCtx(state: "LANDED")
        gone.isConnected = false
        XCTAssertFalse(PreflightChecklist.showsFlight(gone))
    }

    /// Settings confirmed over the direct link, then heard through a base
    /// station, which cannot check them: the tick stands.
    func testAStepVerifiedDirectStaysOverARelay() {
        let sync = PreflightItem.auto(.settingsSynced)
        let relay = connectedCtx(isRelay: true)
        XCTAssertEqual(PreflightChecklist.autoState(sync, in: relay, config: runConfig(verified: [sync])),
                       .held(since: t0, note: PreflightChecklist.needsDirectLink))
        XCTAssertEqual(PreflightChecklist.autoState(sync, in: relay, config: nil),
                       .notApplicable(PreflightChecklist.needsDirectLink))
    }

    /// A send the rocket did not take, then the walk to the flight line and a
    /// base station that cannot check settings: the lapse is not hidden, and
    /// it is not recorded as a step that does not apply.  The row says not
    /// good when last seen on the pad, and not good at liftoff once the
    /// rocket flies.
    func testALapseStandsOverARelay() {
        let sync = PreflightItem.auto(.settingsSynced)
        let relay = connectedCtx(isRelay: true)
        let lapsed = runConfig(lapsed: [sync])
        XCTAssertEqual(PreflightChecklist.autoState(sync, in: relay, config: lapsed),
                       .lapsed(wasGood: t0, reason: PreflightChecklist.notGoodWhenLastSeen))
        XCTAssertTrue(PreflightChecklist.observe(items: [sync], config: lapsed, ctx: relay).isEmpty)
        XCTAssertFalse(PreflightChecklist.progress(items: [sync], config: lapsed, ctx: relay).isComplete)
        var flying = relay
        flying.telemetry.state = "INFLIGHT"
        flying.telemetry.sensor_health = 1      // a whole relayed frame (relayHalfHeard)
        XCTAssertEqual(PreflightChecklist.autoState(sync, in: flying, config: lapsed),
                       .lapsed(wasGood: t0, reason: PreflightChecklist.notGoodAtLiftoff))
    }

    // MARK: - Steps that do not apply

    /// The rocket's settings say that no channel is enabled.
    private func noPyro() -> RocketProfile { pyroSettings() }
    private let noChannels = "No pyro channels enabled"

    /// A pyro step on a rocket with no channel enabled counted as done at the
    /// pad and dropped out of the count on the walk away.
    func testAStepSeenNotToApplyStillCountsWithTheLinkGone() {
        let cont = PreflightItem.auto(.pyroContinuity)
        let pad = connectedCtx(profile: noPyro())
        XCTAssertEqual(PreflightChecklist.observe(items: [cont], config: nil, ctx: pad),
                       PreflightObservation(notApplicable: [cont.id: noChannels]))

        var config = runConfig()
        config.notApplicable[cont.id.uuidString] = noChannels
        // Recorded once, not on every frame.
        XCTAssertTrue(PreflightChecklist.observe(items: [cont], config: config, ctx: pad).isEmpty)

        let gone = PreflightAutoContext()
        XCTAssertEqual(PreflightChecklist.autoState(cont, in: gone, config: config),
                       .notApplicable(noChannels))
        XCTAssertTrue(PreflightChecklist.progress(items: [cont], config: config, ctx: gone).isComplete)
        // Never seen, the app cannot say it does not apply.
        XCTAssertEqual(PreflightChecklist.autoState(cont, in: gone, config: nil),
                       .pending("Not connected"))
    }

    /// From liftoff a row reads the record alone, so it cannot change with
    /// the link: not applicable at the pad is not applicable in the field.
    func testAFlownListKeepsWhatDidNotApply() {
        let cont = PreflightItem.auto(.pyroContinuity)
        let log = PreflightItem.auto(.loggingActive)
        var config = runConfig(verified: [log], launchedAt: t0)
        config.notApplicable[cont.id.uuidString] = noChannels
        for ctx in [PreflightAutoContext(), flightCtx(state: "LANDED"), connectedCtx(profile: noPyro())] {
            XCTAssertEqual(PreflightChecklist.autoState(cont, in: ctx, config: config),
                           .notApplicable(noChannels))
            XCTAssertTrue(PreflightChecklist.progress(items: [cont, log], config: config, ctx: ctx).isComplete)
        }
        // One the pad never saw as not applicable does not become so later.
        config.notApplicable = [:]
        XCTAssertEqual(PreflightChecklist.autoState(cont, in: connectedCtx(profile: noPyro()), config: config),
                       .pending(PreflightChecklist.notSeenBeforeLiftoff))
    }

    /// A channel enabled after the step was recorded as not applicable: the
    /// record must go, or the step would read done once the link drops.
    func testAStepThatAppliesAfterAllLosesItsRecord() {
        let cont = PreflightItem.auto(.pyroContinuity)
        var config = runConfig()
        config.notApplicable[cont.id.uuidString] = noChannels
        var p = noPyro()
        p.pyro1Enabled = true
        XCTAssertEqual(PreflightChecklist.observe(items: [cont], config: config,
                                                  ctx: connectedCtx(ps: 0, profile: p)),
                       PreflightObservation(applicable: [cont.id]))
        XCTAssertEqual(PreflightChecklist.autoState(cont, in: connectedCtx(ps: 0, profile: p), config: config),
                       .pending("Ch 1 not read"))
        XCTAssertEqual(PreflightChecklist.observe(items: [cont], config: config,
                                                  ctx: connectedCtx(ps: 0x002, profile: p)),
                       PreflightObservation(verified: [cont.id]))
    }

    /// The camera stops, and the operator takes it off the rocket to fly
    /// without it: the step no longer applies, and that beats the lapse.
    func testAStepThatNoLongerAppliesIsNotHeldAgainstTheList() {
        let cam = PreflightItem.auto(.cameraRecording)
        var p = RocketProfile.makeDefault(name: "cam")
        p.cameraType = 0
        let ctx = connectedCtx(fs: 0, profile: p)
        let lapsed = runConfig(lapsed: [cam])
        XCTAssertEqual(PreflightChecklist.autoState(cam, in: ctx, config: lapsed),
                       .notApplicable("No camera on this rocket"))
        XCTAssertEqual(PreflightChecklist.observe(items: [cam], config: lapsed, ctx: ctx),
                       PreflightObservation(notApplicable: [cam.id: "No camera on this rocket"]))
        // A tick it had earned stays, with the reason beside it.
        let held = runConfig(verified: [cam])
        XCTAssertEqual(PreflightChecklist.autoState(cam, in: ctx, config: held),
                       .held(since: t0, note: "No camera on this rocket"))
        XCTAssertTrue(PreflightChecklist.observe(items: [cam], config: held, ctx: ctx).isEmpty)
    }

    /// Flown through a base station alone: settings cannot be checked, the
    /// step counts, and it keeps counting when the base station is out of reach.
    func testAStepTheLinkCannotCheckIsKeptAsNotApplicable() {
        let sync = PreflightItem.auto(.settingsSynced)
        let relay = connectedCtx(isRelay: true)
        let why = PreflightChecklist.needsDirectLink
        // The words the row shows, the same in the Android app.
        XCTAssertEqual(why, "Can't be checked over a base station")
        XCTAssertEqual(PreflightChecklist.observe(items: [sync], config: nil, ctx: relay),
                       PreflightObservation(notApplicable: [sync.id: why]))
        var config = runConfig()
        config.notApplicable[sync.id.uuidString] = why
        XCTAssertTrue(PreflightChecklist.observe(items: [sync], config: config, ctx: relay).isEmpty)
        XCTAssertEqual(PreflightChecklist.autoState(sync, in: relay, config: config),
                       .notApplicable(why))
        XCTAssertEqual(PreflightChecklist.autoState(sync, in: PreflightAutoContext(), config: config),
                       .notApplicable(why))
        // A direct link later checks it for real.
        XCTAssertEqual(PreflightChecklist.observe(items: [sync], config: config,
                                                  ctx: connectedCtx(syncState: .synced)),
                       PreflightObservation(verified: [sync.id]))
        XCTAssertEqual(PreflightChecklist.observe(items: [sync], config: config,
                                                  ctx: connectedCtx(syncState: .failed("Pyro 1 not sent"))),
                       PreflightObservation(applicable: [sync.id]))
    }

    /// The same record, and then the rocket's board connects directly.  Its
    /// settings are not read yet, which is a wait on a link that can check
    /// them: the step applies, so it is back on the list and the record goes.
    func testADirectLinkPutsAStepABaseStationCouldNotCheckBackOnTheList() {
        let sync = PreflightItem.auto(.settingsSynced)
        var config = runConfig()
        config.notApplicable[sync.id.uuidString] = PreflightChecklist.needsDirectLink
        for (state, wait) in unknown {
            let direct = connectedCtx(syncState: state)
            XCTAssertEqual(PreflightChecklist.autoStatus(.settingsSynced, in: direct), .waiting(wait))
            XCTAssertEqual(PreflightChecklist.autoState(sync, in: direct, config: config),
                           .pending(wait))
            XCTAssertEqual(PreflightChecklist.observe(items: [sync], config: config, ctx: direct),
                           PreflightObservation(applicable: [sync.id]))
            XCTAssertFalse(PreflightChecklist.progress(items: [sync], config: config, ctx: direct).isComplete)
        }
        // With no link at all nothing says it applies: the record stands, and
        // nothing is taken off it.
        let gone = PreflightAutoContext()
        XCTAssertEqual(PreflightChecklist.autoState(sync, in: gone, config: config),
                       .notApplicable(PreflightChecklist.needsDirectLink))
        XCTAssertTrue(PreflightChecklist.observe(items: [sync], config: config, ctx: gone).isEmpty)
        XCTAssertTrue(PreflightChecklist.progress(items: [sync], config: config, ctx: gone).isComplete)
    }

    /// "Pyro continuity good" was recorded as not applying while no channel
    /// was enabled.  Channel 1 is then enabled in the rocket's settings and
    /// nobody has tested it: the step waits on the rocket now, so the record
    /// is out of date and must not count as done.
    func testAChannelEnabledSinceTheRecordPutsContinuityBackOnTheList() {
        let cont = PreflightItem.auto(.pyroContinuity)
        var config = runConfig()
        config.notApplicable[cont.id.uuidString] = noChannels
        // While no channel is enabled the record matches the rocket.
        let before = connectedCtx(ps: 0, profile: noPyro())
        XCTAssertEqual(PreflightChecklist.autoState(cont, in: before, config: config),
                       .notApplicable(noChannels))
        XCTAssertTrue(PreflightChecklist.observe(items: [cont], config: config, ctx: before).isEmpty)
        XCTAssertTrue(PreflightChecklist.progress(items: [cont], config: config, ctx: before).isComplete)

        var p = noPyro()
        p.pyro1Enabled = true
        let now = connectedCtx(ps: 0, profile: p)
        XCTAssertEqual(PreflightChecklist.autoStatus(.pyroContinuity, in: now),
                       .waiting("Ch 1 not read"))
        XCTAssertEqual(PreflightChecklist.autoState(cont, in: now, config: config),
                       .pending("Ch 1 not read"))
        XCTAssertEqual(PreflightChecklist.observe(items: [cont], config: config, ctx: now),
                       PreflightObservation(applicable: [cont.id]))
        XCTAssertFalse(PreflightChecklist.progress(items: [cont], config: config, ctx: now).isComplete)

        // The link gone, the app cannot tell: the record still reads, and
        // stays, whatever the settings on the phone say.
        var gone = PreflightAutoContext()
        gone.profile = p
        XCTAssertEqual(PreflightChecklist.autoState(cont, in: gone, config: config),
                       .notApplicable(noChannels))
        XCTAssertTrue(PreflightChecklist.observe(items: [cont], config: config, ctx: gone).isEmpty)
    }

    /// The LoRa region waits first, while the board's settings are still
    /// being read, so its wait says nothing about whether the step applies:
    /// a record that the firmware reports no region stands through it.
    func testALoraRegionRecordStandsWhileTheSettingsAreBeingRead() {
        let region = PreflightItem.auto(.loraRegion)
        let why = "This board's firmware reports no region"
        var config = runConfig()
        config.notApplicable[region.id.uuidString] = why
        var direct = connectedCtx()                 // settings not read yet
        XCTAssertEqual(PreflightChecklist.autoStatus(.loraRegion, in: direct),
                       .waiting("Board settings not read yet"))
        XCTAssertEqual(PreflightChecklist.autoState(region, in: direct, config: config),
                       .notApplicable(why))
        XCTAssertTrue(PreflightChecklist.observe(items: [region], config: config, ctx: direct).isEmpty)
        XCTAssertTrue(PreflightChecklist.progress(items: [region], config: config, ctx: direct).isComplete)
        // Read, and the rocket says it has no region set: that is its word.
        direct.rocketConfigRead = true
        direct.loraRegion = LoraRegion.none
        XCTAssertEqual(PreflightChecklist.observe(items: [region], config: config, ctx: direct),
                       PreflightObservation(applicable: [region.id]))
    }

    /// The same for the pyro steps while the rocket's pyro settings are not
    /// known: a record that no channel was enabled stands through that wait,
    /// and so does a tick.
    func testAPyroRecordStandsWhileThePyroSettingsAreNotKnown() {
        let cont = PreflightItem.auto(.pyroContinuity)
        let items = [cont]
        let why = "Pyro settings not known yet"
        var config = runConfig()
        for item in items { config.notApplicable[item.id.uuidString] = noChannels }
        for isRelay in [false, true] {
            let ctx = connectedCtx(isRelay: isRelay, profile: RocketProfile.makeDefault(name: "new"))
            for item in items {
                XCTAssertEqual(PreflightChecklist.autoState(item, in: ctx, config: config),
                               .notApplicable(noChannels))
                XCTAssertEqual(PreflightChecklist.autoState(item, in: ctx, config: runConfig(verified: items)),
                               .held(since: t0, note: why))
                XCTAssertEqual(PreflightChecklist.autoState(item, in: ctx, config: nil), .pending(why))
            }
            for run in [config, runConfig(verified: items), runConfig()] {
                XCTAssertTrue(PreflightChecklist.observe(items: items, config: run, ctx: ctx).isEmpty)
            }
        }
        // Known, with a channel on that nobody has tested: the wait is about
        // the step now, so the record goes.
        var p = pyroSettings()
        p.pyro1Enabled = true
        XCTAssertEqual(PreflightChecklist.observe(items: items, config: config,
                                                  ctx: connectedCtx(ps: 0, profile: p)),
                       PreflightObservation(applicable: [cont.id]))
    }

    // MARK: - Settings a board is yet to be sent

    private let owed = "Waiting to send: Pyro."

    /// The rocket's settings were changed with nothing connected.  The tick of
    /// the settings step comes off at once and that is written down, though
    /// without a link nothing else is.
    func testASettingYetToBeSentTakesTheTickOffWithNoLink() {
        let sync = PreflightItem.auto(.settingsSynced)
        let others = PreflightItemKind.allCases.filter { $0.isAuto && $0 != .settingsSynced }
            .map(PreflightItem.auto)
        let items = [sync] + others
        let ctx = PreflightAutoContext(owedSettings: owed)

        let held = runConfig(verified: items)
        XCTAssertEqual(PreflightChecklist.observe(items: items, config: held, ctx: ctx),
                       PreflightObservation(lapsed: [sync.id]))
        // The look before the record is written shows it already.
        for config in [held, runConfig(verified: others, lapsed: [sync])] {
            XCTAssertEqual(PreflightChecklist.autoState(sync, in: ctx, config: config),
                           .lapsed(wasGood: t0, reason: owed))
            for item in others {
                XCTAssertEqual(PreflightChecklist.autoState(item, in: ctx, config: config),
                               .held(since: t0, note: "Not connected"), item.title)
            }
            XCTAssertEqual(PreflightChecklist.progress(items: items, config: config, ctx: ctx),
                           PreflightProgress(done: others.count, total: items.count))
        }
        XCTAssertTrue(PreflightChecklist.observe(items: items, config: runConfig(verified: others, lapsed: [sync]),
                                                 ctx: ctx).isEmpty)

        // A step never seen good reads what it waits for, and nothing is
        // written: not of this one, not of the ones that did not apply.
        XCTAssertEqual(PreflightChecklist.autoState(sync, in: ctx, config: nil), .pending(owed))
        var config = runConfig()
        for item in items { config.notApplicable[item.id.uuidString] = "Not this rocket" }
        XCTAssertEqual(PreflightChecklist.autoState(sync, in: ctx, config: config), .pending(owed))
        XCTAssertEqual(PreflightChecklist.autoState(others[0], in: ctx, config: config),
                       .notApplicable("Not this rocket"))
        for run in [nil, runConfig(), config] {
            XCTAssertTrue(PreflightChecklist.observe(items: items, config: run, ctx: ctx).isEmpty)
        }
        // Sent, that record is what the row goes by again.
        XCTAssertEqual(PreflightChecklist.autoState(sync, in: PreflightAutoContext(), config: config),
                       .notApplicable("Not this rocket"))
    }

    /// Through a base station it is the one thing the step can be judged by.
    func testASettingYetToBeSentTakesTheTickOffThroughABaseStation() {
        let sync = PreflightItem.auto(.settingsSynced)
        var relay = connectedCtx(isRelay: true)
        relay.owedSettings = owed
        XCTAssertEqual(PreflightChecklist.observe(items: [sync], config: runConfig(verified: [sync]), ctx: relay),
                       PreflightObservation(lapsed: [sync.id]))
        XCTAssertEqual(PreflightChecklist.autoState(sync, in: relay, config: runConfig(verified: [sync])),
                       .lapsed(wasGood: t0, reason: owed))
        // It counted as one a base station can't check: that no longer holds.
        var config = runConfig()
        config.notApplicable[sync.id.uuidString] = PreflightChecklist.needsDirectLink
        XCTAssertEqual(PreflightChecklist.autoState(sync, in: relay, config: config), .pending(owed))
        XCTAssertEqual(PreflightChecklist.observe(items: [sync], config: config, ctx: relay),
                       PreflightObservation(applicable: [sync.id]))
    }

    /// On a direct link, too: the board on it may still be read, or be the one
    /// that has every setting while the rocket's other board waits for it.
    func testASettingYetToBeSentTakesTheTickOffOnADirectLink() {
        let sync = PreflightItem.auto(.settingsSynced)
        let held = runConfig(verified: [sync]), lapsed = runConfig(lapsed: [sync])
        for state in [ActiveRocketSyncer.SyncState.reading, .otherBoard("Bench 2"), .synced] {
            var direct = connectedCtx(syncState: state)
            direct.owedSettings = owed
            XCTAssertEqual(PreflightChecklist.observe(items: [sync], config: held, ctx: direct),
                           PreflightObservation(lapsed: [sync.id]), "\(state)")
            for config in [held, lapsed] {
                XCTAssertEqual(PreflightChecklist.autoState(sync, in: direct, config: config),
                               .lapsed(wasGood: t0, reason: owed), "\(state)")
                XCTAssertFalse(PreflightChecklist.progress(items: [sync], config: config, ctx: direct).isComplete)
            }
            // Written down, it is written once.
            XCTAssertTrue(PreflightChecklist.observe(items: [sync], config: lapsed, ctx: direct).isEmpty, "\(state)")
        }
    }

    /// Sent, the tick comes back like any other: with a live pad frame in
    /// hand, never by the setting no longer being owed.
    func testTheTickComesBackOnceTheBoardHasTheSetting() {
        let sync = PreflightItem.auto(.settingsSynced)
        let lapsed = runConfig(lapsed: [sync])
        let late = PreflightAutoState.lapsed(wasGood: t0, reason: PreflightChecklist.notGoodWhenLastSeen)
        for ctx in [PreflightAutoContext(), connectedCtx(isRelay: true)] {
            XCTAssertEqual(PreflightChecklist.autoState(sync, in: ctx, config: lapsed), late)
            XCTAssertTrue(PreflightChecklist.observe(items: [sync], config: lapsed, ctx: ctx).isEmpty)
        }
        var gap = PreflightAutoContext(isConnected: true, syncState: .synced)
        XCTAssertEqual(PreflightChecklist.autoState(sync, in: gap, config: lapsed), .good(since: nil))
        XCTAssertTrue(PreflightChecklist.observe(items: [sync], config: lapsed, ctx: gap).isEmpty)
        gap.hasTelemetry = true
        XCTAssertEqual(PreflightChecklist.observe(items: [sync], config: lapsed, ctx: gap),
                       PreflightObservation(verified: [sync.id]))
    }

    /// An edit for the next flight, made while the list of the last one still
    /// stands: that list keeps what it was at liftoff.
    func testASettingYetToBeSentChangesNoFlownList() {
        let sync = PreflightItem.auto(.settingsSynced)
        let sending = connectedCtx(syncState: .sending([.pyro])), synced = connectedCtx(syncState: .synced)
        for var ctx in [PreflightAutoContext(), connectedCtx(isRelay: true), sending, synced,
                        flightCtx(state: "LANDED")] {
            ctx.owedSettings = owed
            let flown = runConfig(verified: [sync], launchedAt: t0)
            XCTAssertEqual(PreflightChecklist.autoState(sync, in: ctx, config: flown),
                           .held(since: t0, note: nil))
            XCTAssertTrue(PreflightChecklist.observe(items: [sync], config: flown, ctx: ctx).isEmpty)
            XCTAssertTrue(PreflightChecklist.progress(items: [sync], config: flown, ctx: ctx).isComplete)
            XCTAssertEqual(PreflightChecklist.autoState(sync, in: ctx, config: runConfig(launchedAt: t0)),
                           .pending(PreflightChecklist.notSeenBeforeLiftoff))
        }
        // Nor one that is flying, before the liftoff is written.
        var flying = flightCtx(state: "INFLIGHT")
        flying.owedSettings = owed
        XCTAssertEqual(PreflightChecklist.autoState(sync, in: flying, config: runConfig(verified: [sync])),
                       .held(since: t0, note: nil))
        XCTAssertEqual(PreflightChecklist.observe(items: [sync], config: runConfig(verified: [sync]), ctx: flying),
                       PreflightObservation(launched: true))
    }

    /// A step recorded as not applying counts as done, so Reset has to be
    /// able to clear it: on its own it is run state.
    func testARecordThatAStepDoesNotApplyIsRunState() {
        var config = PreflightRocketConfig(profileId: UUID(), assignedIds: [UUID()])
        XCTAssertFalse(config.hasRunState, "a list alone is no run")
        config.notApplicable[UUID().uuidString] = noChannels
        XCTAssertTrue(config.hasRunState)
    }

    // MARK: - Headings

    func testAHeadingIsNeitherAStepNorAnAutoCheck() {
        XCTAssertFalse(PreflightItemKind.heading.isAuto)
        XCTAssertTrue(PreflightItemKind.heading.isHeading)
        XCTAssertEqual(PreflightItemKind.heading.rawValue, "heading")
        XCTAssertNil(PreflightChecklist.autoStatus(.heading, in: connectedCtx()))

        let pad = PreflightItem.heading("At the pad")
        let m = manual("igniter")
        var config = PreflightRocketConfig(profileId: UUID())
        // A stray tick on a heading must not count either.
        config.checked[pad.id.uuidString] = Date()
        var progress = PreflightChecklist.progress(items: [pad, m], config: config,
                                                   ctx: PreflightAutoContext())
        XCTAssertEqual(progress, PreflightProgress(done: 0, total: 1))
        config.checked[m.id.uuidString] = Date()
        progress = PreflightChecklist.progress(items: [pad, m], config: config,
                                               ctx: PreflightAutoContext())
        XCTAssertTrue(progress.isComplete)
        // Headings alone are not a checklist.
        XCTAssertFalse(PreflightChecklist.progress(items: [pad], config: nil,
                                                   ctx: PreflightAutoContext()).isComplete)
    }

    func testSectionsSplitAtHeadings() {
        let a = manual("a"), b = manual("b"), c = manual("c")
        let prep = PreflightItem.heading("Prep"), pad = PreflightItem.heading("Pad")
        let empty = PreflightItem.heading("After")
        XCTAssertEqual(PreflightChecklist.sections([a, prep, b, pad, c, empty]), [
            PreflightSection(heading: nil, steps: [a]),
            PreflightSection(heading: prep, steps: [b]),
            PreflightSection(heading: pad, steps: [c]),
            PreflightSection(heading: empty, steps: []),
        ])
        XCTAssertEqual(PreflightChecklist.sections([a, b]),
                       [PreflightSection(heading: nil, steps: [a, b])])
        XCTAssertEqual(PreflightChecklist.sections([prep, a]),
                       [PreflightSection(heading: prep, steps: [a])])
        XCTAssertTrue(PreflightChecklist.sections([]).isEmpty)
    }

    // MARK: - Codable

    func testItemDecodeUnknownKindFallsBackToManual() throws {
        let json = """
        {"id":"11111111-2222-3333-4444-555555555555","title":"future step",
         "detail":"","kind":"quantumFluxCheck"}
        """.data(using: .utf8)!
        let item = try JSONDecoder().decode(PreflightItem.self, from: json)
        XCTAssertEqual(item.kind, .manual)
        XCTAssertEqual(item.title, "future step")
    }

    func testConfigRoundTrip() throws {
        let extra = manual("rail buttons")
        var config = PreflightRocketConfig(profileId: UUID(),
                                           disabledMasterIds: [UUID()],
                                           extraItems: [extra],
                                           orderedIds: [extra.id, UUID()])
        config.checked[extra.id.uuidString] = Date(timeIntervalSince1970: 1_700_000_000)
        config.verified[UUID().uuidString] = Date(timeIntervalSince1970: 1_700_000_100)
        config.lapsed[UUID().uuidString] = Date(timeIntervalSince1970: 1_700_000_200)
        config.notApplicable[UUID().uuidString] = "No camera on this rocket"
        config.launchedAt = Date(timeIntervalSince1970: 1_700_000_300)

        let data = try JSONEncoder().encode(config)
        let decoded = try JSONDecoder().decode(PreflightRocketConfig.self, from: data)
        XCTAssertEqual(decoded, config)
    }

    /// A file written before the run kept the auto steps: nothing recorded,
    /// not flown, and the hand ticks intact.
    func testAConfigFromBeforeTheRunRecordReadsAsNothingRecorded() throws {
        let id = UUID()
        let json = """
        {"profileId":"\(id.uuidString)","assignedIds":[],
         "checked":{"11111111-2222-3333-4444-555555555555":700000000},
         "updatedAt":700000000}
        """.data(using: .utf8)!
        let c = try JSONDecoder().decode(PreflightRocketConfig.self, from: json)
        XCTAssertEqual(c.checked.count, 1)
        XCTAssertTrue(c.verified.isEmpty)
        XCTAssertTrue(c.lapsed.isEmpty)
        XCTAssertTrue(c.notApplicable.isEmpty)
        XCTAssertNil(c.launchedAt)
        XCTAssertTrue(c.hasRunState)
        XCTAssertEqual(c.runStartedAt, Date(timeIntervalSinceReferenceDate: 700_000_000))
    }

    /// One reason that is not a string costs that step its record, which the
    /// next look at the rocket writes again.  It does not cost the file.
    func testAMalformedNotApplicableEntryIsSkippedNotFatal() throws {
        let id = UUID()
        let json = """
        {"profileId":"\(id.uuidString)","assignedIds":[],
         "checked":{"11111111-2222-3333-4444-555555555555":700000000},
         "notApplicable":{"AAAAAAAA-2222-3333-4444-555555555555":"No camera on this rocket",
                          "BBBBBBBB-2222-3333-4444-555555555555":7},
         "updatedAt":700000000}
        """.data(using: .utf8)!
        let c = try JSONDecoder().decode(PreflightRocketConfig.self, from: json)
        XCTAssertEqual(c.notApplicable,
                       ["AAAAAAAA-2222-3333-4444-555555555555": "No camera on this rocket"])
        XCTAssertEqual(c.checked.count, 1)

        let wrong = """
        {"profileId":"\(id.uuidString)","assignedIds":[],"notApplicable":[1,2],"updatedAt":700000000}
        """.data(using: .utf8)!
        XCTAssertEqual(try JSONDecoder().decode(PreflightRocketConfig.self, from: wrong).notApplicable, [:])
    }

    /// Android-parity leniency: a malformed or non-string entry in a UUID
    /// array skips just that entry — [UUID].self would throw and the store
    /// would then discard the whole config file.
    func testMalformedIdArrayEntriesAreSkippedNotFatal() throws {
        let json = """
        {"profileId":"AAAAAAAA-BBBB-CCCC-DDDD-EEEEEEEEEEEE",
         "disabledMasterIds":["not-a-uuid","11111111-2222-3333-4444-555555555555"],
         "orderedIds":["22222222-2222-3333-4444-555555555555","garbage",7],
         "extraItems":[{"id":"33333333-2222-3333-4444-555555555555",
                        "title":"kept","detail":"","kind":"manual"}]}
        """.data(using: .utf8)!
        let config = try JSONDecoder().decode(PreflightRocketConfig.self, from: json)
        XCTAssertEqual(config.disabledMasterIds.map(\.uuidString),
                       ["11111111-2222-3333-4444-555555555555"])
        XCTAssertEqual(config.orderedIds.map(\.uuidString),
                       ["22222222-2222-3333-4444-555555555555"])
        XCTAssertEqual(config.extraItems.map(\.title), ["kept"])
    }

    func testMasterRoundTrip() throws {
        let master = PreflightMaster(items: [manual("A"), .auto(.loggingActive)])
        let data = try JSONEncoder().encode(master)
        let decoded = try JSONDecoder().decode(PreflightMaster.self, from: data)
        XCTAssertEqual(decoded, master)
    }

    // MARK: - #1090 lenient decode

    func testOneMalformedExtraItemDoesNotDiscardTheWholeConfig() throws {
        // One bad id used to throw out of PreflightRocketConfig.init, and
        // PreflightStore.load()'s `try?` then dropped the entire per-rocket
        // config: exclusions, extras, run order and checked state, silently.
        let json = """
        {"profileId":"\(UUID().uuidString)",
         "disabledMasterIds":["\(UUID().uuidString)"],
         "extraItems":[{"id":"not-a-uuid","title":"Bad","detail":"","kind":"manual"},
                       {"id":"\(UUID().uuidString)","title":"Good","detail":"","kind":"manual"}],
         "orderedIds":[],"checked":{},"updatedAt":0}
        """
        let cfg = try JSONDecoder().decode(PreflightRocketConfig.self,
                                           from: Data(json.utf8))
        XCTAssertEqual(cfg.extraItems.count, 1, "only the malformed item is dropped")
        XCTAssertEqual(cfg.extraItems.first?.title, "Good")
        XCTAssertEqual(cfg.disabledMasterIds.count, 1, "the rest of the config survives")
    }

    func testOneMalformedMasterItemKeepsTheRestOfTheList() throws {
        let json = """
        {"items":[{"id":"nope","title":"Bad","detail":"","kind":"manual"},
                  {"id":"\(UUID().uuidString)","title":"Good","detail":"","kind":"manual"}],
         "updatedAt":0}
        """
        let master = try JSONDecoder().decode(PreflightMaster.self,
                                              from: Data(json.utf8))
        XCTAssertEqual(master.items.count, 1)
        XCTAssertEqual(master.items.first?.title, "Good")
    }

    // MARK: - #878 deployment-redundancy advisory

    private func profile(_ channels: [(Bool, UInt8)]) -> RocketProfile {
        var p = RocketProfile(name: "Redundancy")
        for (i, c) in channels.enumerated() {
            switch i {
            case 0: p.pyro1Enabled = c.0; p.pyro1TriggerMode = c.1
            case 1: p.pyro2Enabled = c.0; p.pyro2TriggerMode = c.1
            case 2: p.pyro3Enabled = c.0; p.pyro3TriggerMode = c.1
            default: p.pyro4Enabled = c.0; p.pyro4TriggerMode = c.1
            }
        }
        return p
    }

    func testAdvisoryFiresWhenEveryEnabledChannelIsAltitudeOnDescent() {
        let one = PreflightChecklist.deploymentRedundancyAdvisory(profile([(true, 1)]))
        XCTAssertNotNil(one)
        XCTAssertTrue(one!.contains("time-after-apogee"))
        XCTAssertNotNil(PreflightChecklist.deploymentRedundancyAdvisory(profile([(true, 1), (true, 1)])))
    }

    func testAdvisoryClearsWhenATimeAfterApogeeChannelIsEnabled() {
        // #257: apogee detection is a baro-independent quorum.
        XCTAssertNil(PreflightChecklist.deploymentRedundancyAdvisory(profile([(true, 1), (true, 0)])))
        XCTAssertNil(PreflightChecklist.deploymentRedundancyAdvisory(profile([(true, 0)])))
    }

    /// Staging / air start: an ascent channel (mode 2 or 3) is not a
    /// deployment channel, so it neither clears the advisory nor raises it.
    func testAnAscentChannelIsNotADeploymentChannel() {
        XCTAssertNotNil(PreflightChecklist.deploymentRedundancyAdvisory(profile([(true, 1), (true, 2)])))
        XCTAssertNotNil(PreflightChecklist.deploymentRedundancyAdvisory(profile([(true, 3), (true, 1)])))
        XCTAssertNil(PreflightChecklist.deploymentRedundancyAdvisory(profile([(true, 2), (true, 3)])))
        XCTAssertNil(PreflightChecklist.deploymentRedundancyAdvisory(profile([(true, 2), (true, 0)])))
    }

    func testAdvisoryIsSilentWithNoChannelsAndNoProfile() {
        XCTAssertNil(PreflightChecklist.deploymentRedundancyAdvisory(profile([])))
        XCTAssertNil(PreflightChecklist.deploymentRedundancyAdvisory(nil))
        XCTAssertNil(PreflightChecklist.deploymentRedundancyAdvisory(profile([(false, 1), (false, 1)])))
    }
}
