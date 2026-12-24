//
//  PreflightChecklistTests.swift
//  TinkerRocketAppTests
//
//  Pure-logic tests for the pre-flight checklist: effective-list
//  composition (live master template + per-rocket diff), auto-step
//  evaluation against telemetry / sync state, and the progress rollup.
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

    func testEveryAutoKindPendsWhenDisconnected() {
        let ctx = PreflightAutoContext()   // not connected
        for kind in PreflightItemKind.allCases where kind.isAuto {
            XCTAssertEqual(PreflightChecklist.autoStatus(kind, in: ctx),
                           .pending("Not connected"), "\(kind)")
        }
    }

    func testConnectedNeedsTelemetry() {
        var ctx = PreflightAutoContext(isConnected: true)
        XCTAssertEqual(PreflightChecklist.autoStatus(.connected, in: ctx),
                       .pending("Waiting for telemetry"))
        ctx.hasTelemetry = true
        XCTAssertEqual(PreflightChecklist.autoStatus(.connected, in: ctx), .satisfied)
    }

    /// The steps that are about the board say so.
    func testTheStepsOfTheBoardNameIt() {
        XCTAssertEqual(PreflightItemKind.connected.defaultTitle, "Board powered on & connected")
        XCTAssertEqual(PreflightItemKind.settingsSynced.defaultTitle, "Board settings confirmed")
    }

    /// Done only while the board is known to have every setting of its rocket;
    /// in any other state the step says what the sync line says.  (#915:
    /// settings taken from the board leave it `synced` too, with the groups on
    /// a line of their own.  They had a state, `adopted`.)
    func testSettingsSyncedFollowsSyncerState() {
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .settingsSynced, in: connectedCtx(syncState: .synced)), .satisfied)
        XCTAssertEqual(PreflightChecklist.autoStatus(
            .settingsSynced, in: connectedCtx(syncState: .idle)),
            .pending("Board settings not read yet"))
        let pending: [(ActiveRocketSyncer.SyncState, String)] = [
            (.reading, "Reading this board's settings..."),
            (.needsRocket(nil), "Not in a rocket. Choose the rocket this board flies in"),
            (.waitingForPower([]), "Power on the rocket to check its settings."),
            (.waitingForPower([.pyro]), "Power on the rocket to send: Pyro."),
            (.waitingInFlight([.pyro]), "Not sent in flight: Pyro."),
            (.waitingForDownload([.pyro]), "Not sent during a file download: Pyro."),
            (.sending([.pid, .pyro]), "Sending the rocket's settings to this board: PID gains, Pyro..."),
            (.confirmingPyro, "Waiting for the flight computer to confirm: Pyro."),
            (.failed("The reason."), "The reason."),
        ]
        for (state, text) in pending {
            XCTAssertEqual(PreflightChecklist.autoStatus(
                .settingsSynced, in: connectedCtx(syncState: state)), .pending(text))
        }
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
                       .pending("Board settings not read yet"))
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

        let data = try JSONEncoder().encode(config)
        let decoded = try JSONDecoder().decode(PreflightRocketConfig.self, from: data)
        XCTAssertEqual(decoded, config)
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
