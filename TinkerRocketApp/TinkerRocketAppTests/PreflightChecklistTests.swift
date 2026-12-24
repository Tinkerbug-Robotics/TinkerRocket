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

    func testSettingsSyncedFollowsSyncerState() {
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .settingsSynced, in: connectedCtx(syncState: .synced)), .satisfied)
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .settingsSynced, in: connectedCtx(syncState: .awaitingSync)),
            .waiting("Rocket settings not read yet"))
        // A send the rocket did not take is the two disagreeing, not a wait.
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .settingsSynced, in: connectedCtx(syncState: .failed("Pyro 1 not sent"))),
            .pending("Pyro 1 not sent"))
        // #915: the app took the rocket's own settings — the two agree, which
        // is what this step checks.  What changed rides its own status line.
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .settingsSynced, in: connectedCtx(syncState: .adopted(["PID gains"]))),
            .satisfied)
        // A relay link can't sync — N/A, not pending-forever.
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .settingsSynced, in: connectedCtx(isRelay: true, syncState: .idle)),
            .notApplicable("Needs a direct connection"))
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

    // #2019: a rocket with no LoRa region sends nothing, in flight too.
    func testLoraRegionWaitsWhileTheRocketHasNone() {
        var direct = connectedCtx()
        XCTAssertEqual(PreflightChecklist.autoStatus(.loraRegion, in: direct),
                       .waiting("Rocket settings not read yet"))
        direct.rocketConfigRead = true
        direct.loraRegion = LoraRegion.none
        XCTAssertEqual(PreflightChecklist.autoStatus(.loraRegion, in: direct),
                       .pending(LoraRegionText.transmitterOff))
        direct.loraRegion = 1
        XCTAssertEqual(PreflightChecklist.autoStatus(.loraRegion, in: direct), .satisfied)
        // Firmware from before regions reports none: the step does not apply.
        direct.loraRegion = nil
        XCTAssertEqual(PreflightChecklist.autoStatus(.loraRegion, in: direct),
                       .notApplicable("Rocket firmware reports no region"))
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

    func testPyroArmedGatedOnEnabledChannels() {
        var p = RocketProfile.makeDefault(name: "pyro")
        // No channels enabled (factory default) — N/A even when armed.
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .pyroArmed, in: connectedCtx(ps: 0x001, profile: p)),
            .notApplicable("No pyro channels enabled"))
        p.pyro1Enabled = true
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .pyroArmed, in: connectedCtx(ps: 0x001, profile: p)), .satisfied)
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .pyroArmed, in: connectedCtx(ps: 0, profile: p)), .pending("Not armed"))
    }

    func testPyroContinuityChecksOnlyEnabledChannels() {
        var p = RocketProfile.makeDefault(name: "pyro")
        p.pyro1Enabled = true
        p.pyro3Enabled = true
        // ch1 cont (0x002) + ch3 cont (0x020); ch2/4 open but disabled.
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .pyroContinuity, in: connectedCtx(ps: 0x002 | 0x020, profile: p)),
            .satisfied)
        // ch3 open → named in the reason.
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .pyroContinuity, in: connectedCtx(ps: 0x002, profile: p)),
            .pending("Ch 3 open"))
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .pyroContinuity, in: connectedCtx(ps: 0, profile: RocketProfile.makeDefault(name: "x"))),
            .notApplicable("No pyro channels enabled"))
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
                       .lapsed(wasGood: t0, reason: "Not connected"))
        // ...and good again is recorded afresh.
        XCTAssertEqual(PreflightChecklist.observe(items: [log], config: lapsed,
                                                  ctx: connectedCtx(fs: 0x40)),
                       PreflightObservation(verified: [log.id]))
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
                       .held(since: t0, note: "Needs a direct connection"))
        XCTAssertEqual(PreflightChecklist.autoState(sync, in: relay, config: nil),
                       .notApplicable("Needs a direct connection"))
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
        XCTAssertNil(c.launchedAt)
        XCTAssertTrue(c.hasRunState)
        XCTAssertEqual(c.runStartedAt, Date(timeIntervalSinceReferenceDate: 700_000_000))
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
