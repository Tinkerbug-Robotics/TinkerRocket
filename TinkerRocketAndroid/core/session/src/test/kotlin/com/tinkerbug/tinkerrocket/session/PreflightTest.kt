package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import java.io.File
import java.util.UUID
import kotlin.test.AfterTest
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNull
import kotlin.test.assertTrue
import kotlin.test.assertNotNull

/**
 * Pre-flight checklist: effective-list composition (the Step Menu + each
 * rocket's assigned steps, and the pre-Step-Menu read the migration uses),
 * auto-step evaluation, progress rollup, the iOS-schema JSON codec, and the
 * file-per-entity store.  Twin of the iOS PreflightChecklistTests /
 * PreflightStoreTests.
 */
class PreflightTest {

    // ── #878: deployment-redundancy advisory ─────────────────────────────

    private fun profileWith(
        vararg channels: Pair<Boolean, Int>,
    ): RocketProfile {
        var p = RocketProfile.makeDefault("Redundancy", nowMs = 0)
        channels.forEachIndexed { i, (enabled, mode) ->
            p = when (i) {
                0 -> p.copy(pyro1Enabled = enabled, pyro1TriggerMode = mode)
                1 -> p.copy(pyro2Enabled = enabled, pyro2TriggerMode = mode)
                2 -> p.copy(pyro3Enabled = enabled, pyro3TriggerMode = mode)
                else -> p.copy(pyro4Enabled = enabled, pyro4TriggerMode = mode)
            }
        }
        return p
    }

    @Test
    fun advisory_firesWhenEveryEnabledChannelIsAltitudeOnDescent() {
        val one = assertNotNull(
            PreflightChecklist.deploymentRedundancyAdvisory(
                profileWith(true to 1, false to 0, false to 0, false to 0),
            ),
        )
        assertTrue(one.contains("time-after-apogee"), "the advisory names the remedy")
        // Two altitude channels are still one failure away from no main.
        assertNotNull(
            PreflightChecklist.deploymentRedundancyAdvisory(
                profileWith(true to 1, true to 1, false to 0, false to 0),
            ),
        )
    }

    @Test
    fun advisory_clearsWhenATimeAfterApogeeChannelIsEnabled() {
        // #257: apogee detection is a baro-independent quorum, so this path
        // survives the failure the advisory is about.
        assertNull(
            PreflightChecklist.deploymentRedundancyAdvisory(
                profileWith(true to 1, true to 0, false to 0, false to 0),
            ),
        )
        assertNull(
            PreflightChecklist.deploymentRedundancyAdvisory(
                profileWith(true to 0, false to 0, false to 0, false to 0),
            ),
        )
    }

    /**
     * An ascent channel (time after launch / burnout: staging, air start) is
     * not a deployment: it neither clears the advisory nor makes one.
     */
    @Test
    fun advisory_ascentChannelsAreNotDeployments() {
        for (ascent in listOf(2, 3)) {
            assertNotNull(
                PreflightChecklist.deploymentRedundancyAdvisory(
                    profileWith(true to 1, true to ascent, false to 0, false to 0),
                ),
                "mode $ascent",
            )
            assertNull(
                PreflightChecklist.deploymentRedundancyAdvisory(
                    profileWith(true to ascent, false to 0, false to 0, false to 0),
                ),
                "mode $ascent",
            )
        }
        assertNull(
            PreflightChecklist.deploymentRedundancyAdvisory(
                profileWith(true to 1, true to 2, true to 0, false to 0),
            ),
        )
    }

    @Test
    fun advisory_isSilentWithNoChannelsAndNoProfile() {
        // "No deployment configured" is a different statement — the pyro
        // checklist items already make it.
        assertNull(PreflightChecklist.deploymentRedundancyAdvisory(profileWith()))
        assertNull(PreflightChecklist.deploymentRedundancyAdvisory(null))
        // A DISABLED altitude channel does not speak either.
        assertNull(
            PreflightChecklist.deploymentRedundancyAdvisory(
                profileWith(false to 1, false to 1, false to 1, false to 1),
            ),
        )
    }

    private fun manual(title: String) = PreflightItem(title = title)

    private fun connectedCtx(
        fs: Int = 0,
        ps: Int = 0,
        sats: Int = 0,
        lat: Double? = null,
        lon: Double? = null,
        isRelay: Boolean = false,
        syncState: ActiveRocketSyncer.SyncState = ActiveRocketSyncer.SyncState.Idle,
        profile: RocketProfile? = null,
    ) = PreflightAutoContext(
        isConnected = true,
        hasTelemetry = true,
        isRelay = isRelay,
        telemetry = TelemetryData(
            flightStatusBits = fs, pyroStatusBits = ps,
            numSats = sats, latitude = lat, longitude = lon,
        ),
        syncState = syncState,
        profile = profile,
    )

    // ── Effective list ───────────────────────────────────────────────────

    @Test
    fun effectiveList_isMasterWhenNoConfig() {
        val master = PreflightMaster(items = listOf(manual("A"), manual("B")), updatedAtMs = 0)
        assertEquals(
            listOf("A", "B"),
            PreflightChecklist.effectiveItems(master, null).map { it.title },
        )
    }

    /**
     * Nothing assigned (no config, or checked state only): no steps once the
     * Step Menu migration ran; before it, the whole menu.
     */
    @Test
    fun effectiveList_nothingAssigned_isEmptyOnceMigrated() {
        val before = PreflightMaster(items = listOf(manual("A"), manual("B")), updatedAtMs = 0)
        val after = before.copy(stepMenuMigrated = true)
        val checkedOnly = PreflightRocketConfig(
            profileId = UUID.randomUUID(),
            checked = mapOf(before.items[0].id.toString().uppercase() to 1L),
            updatedAtMs = 0,
        )
        for (config in listOf(null, checkedOnly)) {
            assertTrue(PreflightChecklist.effectiveItems(after, config).isEmpty())
            assertEquals(
                listOf("A", "B"),
                PreflightChecklist.unassignedItems(after, config).map { it.title },
            )
            assertEquals(
                listOf("A", "B"),
                PreflightChecklist.effectiveItems(before, config).map { it.title },
            )
        }
        // Assigned steps read the same either side of the marker.
        val assigned = checkedOnly.copy(assignedIds = listOf(before.items[1].id))
        assertEquals(listOf("B"), PreflightChecklist.effectiveItems(after, assigned).map { it.title })
        assertEquals(listOf("B"), PreflightChecklist.effectiveItems(before, assigned).map { it.title })
    }

    @Test
    fun effectiveList_assignedIdsInOrderSkippingGoneStepsAndRepeats() {
        val a = manual("A")
        val b = manual("B")
        val c = manual("C")
        val master = PreflightMaster(items = listOf(a, b, c), updatedAtMs = 0)
        val config = PreflightRocketConfig(
            profileId = UUID.randomUUID(),
            assignedIds = listOf(c.id, UUID.randomUUID(), a.id, c.id),
            updatedAtMs = 0,
        )
        assertEquals(
            listOf("C", "A"),
            PreflightChecklist.effectiveItems(master, config).map { it.title },
        )
        assertEquals(
            listOf("B"),
            PreflightChecklist.unassignedItems(master, config).map { it.title },
        )
        // An empty assigned list is a rocket customized to no steps, not "the menu".
        assertTrue(
            PreflightChecklist.effectiveItems(master, config.copy(assignedIds = emptyList()))
                .isEmpty(),
        )
    }

    /** Pre-Step-Menu read (what the load-time migration materializes). */
    @Test
    fun effectiveList_excludesDisabledAndAppendsExtras() {
        val a = manual("A")
        val b = manual("B")
        val master = PreflightMaster(items = listOf(a, b), updatedAtMs = 0)
        val config = PreflightRocketConfig(
            profileId = UUID.randomUUID(),
            disabledMasterIds = listOf(a.id),
            extraItems = listOf(manual("Extra")),
            updatedAtMs = 0,
        )
        assertEquals(
            listOf("B", "Extra"),
            PreflightChecklist.effectiveItems(master, config).map { it.title },
        )
    }

    /** The live-template contract: a master edit reaches configured rockets. */
    @Test
    fun masterEdit_flowsThroughToConfiguredRocket() {
        val a = manual("A")
        val config = PreflightRocketConfig(profileId = UUID.randomUUID(), updatedAtMs = 0)
        val edited = PreflightMaster(
            items = listOf(a.copy(title = "A, but sharper")), updatedAtMs = 0,
        )
        assertEquals(
            listOf("A, but sharper"),
            PreflightChecklist.effectiveItems(edited, config).map { it.title },
        )
    }

    // ── Pre-Step-Menu ordering (read only to migrate) ────────────────────

    @Test
    fun orderedIds_reorderAndInterleaveTheEffectiveList() {
        val a = manual("A")
        val b = manual("B")
        val extra = manual("Extra")
        val master = PreflightMaster(items = listOf(a, b), updatedAtMs = 0)
        val config = PreflightRocketConfig(
            profileId = UUID.randomUUID(),
            extraItems = listOf(extra),
            orderedIds = listOf(b.id, extra.id, a.id),
            updatedAtMs = 0,
        )
        assertEquals(
            listOf("B", "Extra", "A"),
            PreflightChecklist.effectiveItems(master, config).map { it.title },
        )
    }

    @Test
    fun orderedIds_unlistedItemsAppendAndStaleIdsAreSkipped() {
        val a = manual("A")
        val b = manual("B")
        val config = PreflightRocketConfig(
            profileId = UUID.randomUUID(),
            // Stale ghost id + only B listed: B first, A appends, ghost skipped.
            orderedIds = listOf(UUID.randomUUID(), b.id),
            updatedAtMs = 0,
        )
        // "C" added after the order was saved appends at the end.
        val master = PreflightMaster(items = listOf(a, b, manual("C")), updatedAtMs = 0)
        assertEquals(
            listOf("B", "A", "C"),
            PreflightChecklist.effectiveItems(master, config).map { it.title },
        )
    }

    // ── Auto evaluation ──────────────────────────────────────────────────

    @Test
    fun manualHasNoAutoStatus() {
        assertNull(PreflightChecklist.autoStatus(PreflightItemKind.MANUAL, PreflightAutoContext()))
    }

    @Test
    fun everyAutoKind_pendsWhenDisconnected() {
        val ctx = PreflightAutoContext()   // not connected
        for (kind in PreflightItemKind.entries.filter { it.isAuto }) {
            assertEquals(
                PreflightAutoStatus.Pending("Not connected"),
                PreflightChecklist.autoStatus(kind, ctx),
                kind.name,
            )
        }
    }

    @Test
    fun connected_needsTelemetry() {
        assertEquals(
            PreflightAutoStatus.Pending("Waiting for telemetry"),
            PreflightChecklist.autoStatus(
                PreflightItemKind.CONNECTED, PreflightAutoContext(isConnected = true),
            ),
        )
        assertEquals(
            PreflightAutoStatus.Satisfied,
            PreflightChecklist.autoStatus(PreflightItemKind.CONNECTED, connectedCtx()),
        )
    }

    @Test
    fun whatIsCheckedOfTheLink_isTheBoards() {
        assertEquals("Board powered on & connected", PreflightItemKind.CONNECTED.defaultTitle)
        assertEquals("Board settings confirmed", PreflightItemKind.SETTINGS_SYNCED.defaultTitle)
        assertEquals(
            "The board reported its settings and they match the rocket's.",
            PreflightItemKind.SETTINGS_SYNCED.defaultDetail,
        )
    }

    /**
     * Done only while the board is known to have every setting of its rocket;
     * in any other state the step says what the sync line says.  (#915:
     * settings taken from the board leave it Synced too, with the groups on a
     * line of their own.  They had a state, Adopted.)
     */
    @Test
    fun settingsSynced_followsSyncerState() {
        fun step(state: ActiveRocketSyncer.SyncState) =
            PreflightChecklist.autoStatus(PreflightItemKind.SETTINGS_SYNCED, connectedCtx(syncState = state))
        assertEquals(PreflightAutoStatus.Satisfied, step(ActiveRocketSyncer.SyncState.Synced))
        assertEquals(
            PreflightAutoStatus.Pending("Board settings not read yet"),
            step(ActiveRocketSyncer.SyncState.Idle),
        )
        listOf(
            ActiveRocketSyncer.SyncState.Reading to "Reading this board's settings...",
            ActiveRocketSyncer.SyncState.NeedsRocket() to "Not in a rocket. Choose the rocket this board flies in",
            ActiveRocketSyncer.SyncState.WaitingForPower(emptySet()) to "Power on the rocket to check its settings.",
            ActiveRocketSyncer.SyncState.WaitingForPower(setOf(ConfigGroup.PYRO)) to "Power on the rocket to send: Pyro.",
            ActiveRocketSyncer.SyncState.WaitingInFlight(setOf(ConfigGroup.PYRO)) to "Not sent in flight: Pyro.",
            ActiveRocketSyncer.SyncState.WaitingForDownload(setOf(ConfigGroup.PYRO)) to
                "Not sent during a file download: Pyro.",
            ActiveRocketSyncer.SyncState.Sending(setOf(ConfigGroup.PID, ConfigGroup.PYRO)) to
                "Sending the rocket's settings to this board: PID gains, Pyro...",
            ActiveRocketSyncer.SyncState.ConfirmingPyro to "Waiting for the flight computer to confirm: Pyro.",
            ActiveRocketSyncer.SyncState.Failed("The reason.") to "The reason.",
        ).forEach { (state, text) -> assertEquals(PreflightAutoStatus.Pending(text), step(state)) }
        // A relay link can't sync — N/A, not pending-forever.
        assertEquals(
            PreflightAutoStatus.NotApplicable("Needs a direct connection"),
            PreflightChecklist.autoStatus(
                PreflightItemKind.SETTINGS_SYNCED, connectedCtx(isRelay = true),
            ),
        )
    }

    @Test
    fun gnssFix_needsPositionAndSats() {
        assertEquals(
            PreflightAutoStatus.Satisfied,
            PreflightChecklist.autoStatus(
                PreflightItemKind.GNSS_FIX, connectedCtx(sats = 7, lat = 40.0, lon = -105.0),
            ),
        )
        assertEquals(
            PreflightAutoStatus.Pending("No fix (3 sats)"),
            PreflightChecklist.autoStatus(
                PreflightItemKind.GNSS_FIX, connectedCtx(sats = 3, lat = 40.0, lon = -105.0),
            ),
        )
        // (0, 0) origin and missing lat/lon both fail regardless of sats.
        assertEquals(
            PreflightAutoStatus.Pending("No fix (9 sats)"),
            PreflightChecklist.autoStatus(
                PreflightItemKind.GNSS_FIX, connectedCtx(sats = 9, lat = 0.0, lon = 0.0),
            ),
        )
        assertEquals(
            PreflightAutoStatus.Pending("No fix (9 sats)"),
            PreflightChecklist.autoStatus(PreflightItemKind.GNSS_FIX, connectedCtx(sats = 9)),
        )
    }

    /**
     * Before the first fix the count of satellites in the fix is 0 whatever
     * the receiver hears. Where the rocket says what it tracks ("gt"), the row
     * says so; the bar for the check itself does not move. iOS twin:
     * testGnssFixRowSaysWhatTheReceiverTracks.
     */
    @Test
    fun gnssFix_rowSaysWhatTheReceiverTracks() {
        fun tracking(sats: Int, strongest: Int, ctx: PreflightAutoContext = connectedCtx(lat = 0.0, lon = 0.0)) =
            ctx.copy(telemetry = ctx.telemetry.copy(gnssTrack = sats or (strongest shl 8)))
        assertEquals(
            PreflightAutoStatus.Pending("No fix (0 in the fix, 7 tracked, strongest 42 dB-Hz)"),
            PreflightChecklist.autoStatus(PreflightItemKind.GNSS_FIX, tracking(7, 42)),
        )
        // a receiver that hears nothing
        assertEquals(
            PreflightAutoStatus.Pending("No fix (0 in the fix, 0 tracked)"),
            PreflightChecklist.autoStatus(PreflightItemKind.GNSS_FIX, tracking(0, 0)),
        )
        // tracked satellites are not a fix: the row stays pending however many
        assertEquals(
            PreflightAutoStatus.Pending("No fix (0 in the fix, 20 tracked, strongest 45 dB-Hz)"),
            PreflightChecklist.autoStatus(PreflightItemKind.GNSS_FIX, tracking(20, 45)),
        )
        // and a fix is satisfied with or without the word
        assertEquals(
            PreflightAutoStatus.Satisfied,
            PreflightChecklist.autoStatus(
                PreflightItemKind.GNSS_FIX,
                tracking(9, 40, connectedCtx(sats = 7, lat = 40.0, lon = -105.0)),
            ),
        )
    }

    // #2019: a rocket with no LoRa region sends nothing, in flight too.
    @Test
    fun loraRegion_waitsWhileTheRocketHasNone() {
        val direct = connectedCtx()
        assertEquals(
            PreflightAutoStatus.Pending("Board settings not read yet"),
            PreflightChecklist.autoStatus(PreflightItemKind.LORA_REGION, direct),
        )
        assertEquals(
            PreflightAutoStatus.Pending(LoraRegionText.TRANSMITTER_OFF),
            PreflightChecklist.autoStatus(
                PreflightItemKind.LORA_REGION,
                direct.copy(rocketConfigRead = true, loraRegion = LoraRegion.NONE),
            ),
        )
        assertEquals(
            PreflightAutoStatus.Satisfied,
            PreflightChecklist.autoStatus(
                PreflightItemKind.LORA_REGION, direct.copy(rocketConfigRead = true, loraRegion = 1),
            ),
        )
        // Firmware from before regions reports none: the step does not apply.
        assertEquals(
            PreflightAutoStatus.NotApplicable("This board's firmware reports no region"),
            PreflightChecklist.autoStatus(
                PreflightItemKind.LORA_REGION, direct.copy(rocketConfigRead = true, loraRegion = null),
            ),
        )
        // Heard through a base station: it transmits, so it has a region.
        assertEquals(
            PreflightAutoStatus.Satisfied,
            PreflightChecklist.autoStatus(PreflightItemKind.LORA_REGION, connectedCtx(isRelay = true)),
        )
        assertEquals("loraRegion", PreflightItemKind.LORA_REGION.wire)
        assertEquals(PreflightItemKind.LORA_REGION, PreflightItemKind.fromWire("loraRegion"))
    }

    @Test
    fun cameraRecording_readsFsBitAndProfile() {
        val withCam = RocketProfile.makeDefault("cam", nowMs = 0)   // cameraType 2 = RunCam
        assertEquals(
            PreflightAutoStatus.Satisfied,
            PreflightChecklist.autoStatus(
                PreflightItemKind.CAMERA_RECORDING, connectedCtx(fs = 0x20, profile = withCam),
            ),
        )
        assertEquals(
            PreflightAutoStatus.Pending("Not recording"),
            PreflightChecklist.autoStatus(
                PreflightItemKind.CAMERA_RECORDING, connectedCtx(fs = 0, profile = withCam),
            ),
        )
        assertEquals(
            PreflightAutoStatus.NotApplicable("No camera on this rocket"),
            PreflightChecklist.autoStatus(
                PreflightItemKind.CAMERA_RECORDING,
                connectedCtx(fs = 0x20, profile = withCam.copy(cameraType = 0)),
            ),
        )
    }

    /**
     * A Beetle has no camera port, and a profile defaults to RunCam: the step
     * must stand aside for the board rather than wait on "Not recording".
     */
    @Test
    fun cameraRecording_standsAsideOnABoardWithoutACamera() {
        val withCam = RocketProfile.makeDefault("cam", nowMs = 0)   // cameraType 2 = RunCam
        assertEquals(
            PreflightAutoStatus.NotApplicable("No camera on this board"),
            PreflightChecklist.autoStatus(
                PreflightItemKind.CAMERA_RECORDING,
                connectedCtx(fs = 0, profile = withCam).copy(cameraAvailable = false),
            ),
        )
    }

    @Test
    fun loggingActive_readsFsBit() {
        assertEquals(
            PreflightAutoStatus.Satisfied,
            PreflightChecklist.autoStatus(
                PreflightItemKind.LOGGING_ACTIVE, connectedCtx(fs = 0x40),
            ),
        )
        assertEquals(
            PreflightAutoStatus.Pending("Not logging"),
            PreflightChecklist.autoStatus(PreflightItemKind.LOGGING_ACTIVE, connectedCtx()),
        )
    }

    @Test
    fun pyroArmed_gatedOnEnabledChannels() {
        val p = RocketProfile.makeDefault("pyro", nowMs = 0)
        // No channels enabled (factory default) — N/A even when armed.
        assertEquals(
            PreflightAutoStatus.NotApplicable("No pyro channels enabled"),
            PreflightChecklist.autoStatus(
                PreflightItemKind.PYRO_ARMED, connectedCtx(ps = 0x001, profile = p),
            ),
        )
        val armed = p.copy(pyro1Enabled = true)
        assertEquals(
            PreflightAutoStatus.Satisfied,
            PreflightChecklist.autoStatus(
                PreflightItemKind.PYRO_ARMED, connectedCtx(ps = 0x001, profile = armed),
            ),
        )
        assertEquals(
            PreflightAutoStatus.Pending("Not armed"),
            PreflightChecklist.autoStatus(
                PreflightItemKind.PYRO_ARMED, connectedCtx(ps = 0, profile = armed),
            ),
        )
    }

    @Test
    fun pyroContinuity_checksOnlyEnabledChannels() {
        val p = RocketProfile.makeDefault("pyro", nowMs = 0)
            .copy(pyro1Enabled = true, pyro3Enabled = true)
        // ch1 cont (0x002) + ch3 cont (0x020); ch2/4 open but disabled.
        assertEquals(
            PreflightAutoStatus.Satisfied,
            PreflightChecklist.autoStatus(
                PreflightItemKind.PYRO_CONTINUITY,
                connectedCtx(ps = 0x002 or 0x020, profile = p),
            ),
        )
        assertEquals(
            PreflightAutoStatus.Pending("Ch 3 open"),
            PreflightChecklist.autoStatus(
                PreflightItemKind.PYRO_CONTINUITY, connectedCtx(ps = 0x002, profile = p),
            ),
        )
    }

    // ── Progress rollup ──────────────────────────────────────────────────

    @Test
    fun progress_countsManualChecksAndAutoStates() {
        val m1 = manual("wadding")
        val m2 = manual("igniter")
        val cam = PreflightItem.auto(PreflightItemKind.CAMERA_RECORDING)
        val master = PreflightMaster(items = listOf(m1, m2, cam), updatedAtMs = 0)
        val config = PreflightRocketConfig(
            profileId = UUID.randomUUID(),
            checked = mapOf(m1.id.toString().uppercase() to 1L),
            updatedAtMs = 0,
        )
        val profile = RocketProfile.makeDefault("r", nowMs = 0).copy(cameraType = 0)

        val progress = PreflightChecklist.progress(
            PreflightChecklist.effectiveItems(master, config), config,
            connectedCtx(profile = profile),
        )
        assertEquals(2, progress.done)   // m1 checked + camera N/A
        assertEquals(3, progress.total)
        assertFalse(progress.isComplete)
    }

    @Test
    fun autoStep_cannotBeSatisfiedByManualCheck() {
        val cam = PreflightItem.auto(PreflightItemKind.CAMERA_RECORDING)
        val config = PreflightRocketConfig(
            profileId = UUID.randomUUID(),
            // A stray checked entry for an auto item must not count.
            checked = mapOf(cam.id.toString().uppercase() to 1L),
            updatedAtMs = 0,
        )
        val progress = PreflightChecklist.progress(
            listOf(cam), config,
            connectedCtx(profile = RocketProfile.makeDefault("r", nowMs = 0)),
        )
        assertEquals(0, progress.done)
    }

    @Test
    fun emptyChecklist_isNeverComplete() {
        assertFalse(
            PreflightChecklist.progress(emptyList(), null, PreflightAutoContext()).isComplete,
        )
    }

    // ── Codec ────────────────────────────────────────────────────────────

    @Test
    fun masterRoundTrip() {
        val master = PreflightMaster(
            items = listOf(manual("A"), PreflightItem.auto(PreflightItemKind.LOGGING_ACTIVE)),
            updatedAtMs = 1_700_000_000_000,
        )
        val decoded = PreflightCodec.decodeMaster(PreflightCodec.encodeMaster(master), 0)
        assertEquals(master, decoded)
        val migrated = master.copy(stepMenuMigrated = true)
        assertEquals(migrated, PreflightCodec.decodeMaster(PreflightCodec.encodeMaster(migrated), 0))
    }

    @Test
    fun decode_stepMenuMigratedIsLenient() {
        fun marker(value: String?) = PreflightCodec.decodeMaster(
            if (value == null) """{"items":[],"updatedAt":0}"""
            else """{"items":[],"updatedAt":0,"stepMenuMigrated":$value}""",
            0,
        )!!.stepMenuMigrated
        assertFalse(marker(null), "absent: the migration has not run")
        assertTrue(marker("true"))
        assertFalse(marker("false"))
        assertFalse(marker("\"maybe\""))
        assertFalse(marker("[1]"))
    }

    @Test
    fun configRoundTrip() {
        val extra = manual("rail buttons")
        val config = PreflightRocketConfig(
            profileId = UUID.randomUUID(),
            assignedIds = listOf(UUID.randomUUID(), extra.id),
            disabledMasterIds = listOf(UUID.randomUUID()),
            extraItems = listOf(extra),
            orderedIds = listOf(extra.id, UUID.randomUUID()),
            checked = mapOf(extra.id.toString().uppercase() to 1_700_000_000_000),
            updatedAtMs = 1_700_000_123_000,
        )
        val decoded = PreflightCodec.decodeConfig(PreflightCodec.encodeConfig(config), 0)
        assertEquals(config, decoded)
    }

    @Test
    fun config_nullAssignedIdsIsOmittedAndEmptyIsKept() {
        val untouched = PreflightRocketConfig(profileId = UUID.randomUUID(), updatedAtMs = 0)
        val text = PreflightCodec.encodeConfig(untouched)
        assertFalse(text.contains("assignedIds"), "nil keys are omitted, as iOS Codable does")
        assertNull(PreflightCodec.decodeConfig(text, 0)!!.assignedIds)

        val none = untouched.copy(assignedIds = emptyList())
        assertEquals(
            emptyList(),
            PreflightCodec.decodeConfig(PreflightCodec.encodeConfig(none), 0)!!.assignedIds,
        )
    }

    @Test
    fun decode_assignedIdsIsLenientPerElement() {
        val json = """
            {"profileId":"AAAAAAAA-BBBB-CCCC-DDDD-EEEEEEEEEEEE",
             "assignedIds":["not-a-uuid",42,"11111111-2222-3333-4444-555555555555"],
             "updatedAt":0}
        """.trimIndent()
        val config = PreflightCodec.decodeConfig(json, 0)!!
        assertEquals(
            listOf(UUID.fromString("11111111-2222-3333-4444-555555555555")),
            config.assignedIds,
        )
        // Not an array at all: read as never customized, not as an empty list.
        val garbage = """{"profileId":"AAAAAAAA-BBBB-CCCC-DDDD-EEEEEEEEEEEE","assignedIds":"x"}"""
        assertNull(PreflightCodec.decodeConfig(garbage, 0)!!.assignedIds)
    }

    /** An iOS-written file (Apple-epoch dates, uppercase UUIDs) decodes. */
    @Test
    fun decode_iosShapedConfig() {
        val json = """
            {"profileId":"AAAAAAAA-BBBB-CCCC-DDDD-EEEEEEEEEEEE",
             "disabledMasterIds":["11111111-2222-3333-4444-555555555555"],
             "extraItems":[{"id":"99999999-8888-7777-6666-555555555555",
                            "title":"Rail buttons","detail":"","kind":"manual"}],
             "checked":{"99999999-8888-7777-6666-555555555555":776587200.0},
             "updatedAt":776587200.5}
        """.trimIndent()
        val config = PreflightCodec.decodeConfig(json, 0)!!
        assertEquals("AAAAAAAA-BBBB-CCCC-DDDD-EEEEEEEEEEEE", config.profileId.toString().uppercase())
        assertNull(config.assignedIds, "a pre-Step-Menu file has no assignedIds")
        assertTrue(config.needsStepMenuMigration)
        assertEquals(listOf("Rail buttons"), config.extraItems.map { it.title })
        assertTrue(config.isChecked(UUID.fromString("99999999-8888-7777-6666-555555555555")))
        // 776587200 s after 2001-01-01 = 2025-08-11T06:40:00Z.
        assertEquals(1754894400000L, config.checked.values.single())
    }

    @Test
    fun decode_unknownKindFallsBackToManual() {
        val json = """{"items":[{"id":"11111111-2222-3333-4444-555555555555",
            "title":"future step","detail":"","kind":"quantumFluxCheck"}],"updatedAt":0}"""
        val master = PreflightCodec.decodeMaster(json, 0)!!
        assertEquals(PreflightItemKind.MANUAL, master.items.single().kind)
        assertEquals("future step", master.items.single().title)
    }

    @Test
    fun decode_garbageReturnsNull() {
        assertNull(PreflightCodec.decodeMaster("not json {", 0))
        assertNull(PreflightCodec.decodeConfig("not json {", 0))
        // Config without a profileId is unusable.
        assertNull(PreflightCodec.decodeConfig("""{"extraItems":[]}""", 0))
    }
}

class PreflightStoreTest {

    private val dir = File(
        System.getProperty("java.io.tmpdir"),
        "preflight-test-${UUID.randomUUID()}",
    )
    private var clock = 1_000L

    @AfterTest
    fun cleanup() {
        dir.deleteRecursively()
    }

    private fun makeStore() = PreflightStore(dir, nowMs = { clock++ })

    /** A store past the one-time Step Menu migration, as the app runs. */
    private fun makeMigratedStore(rocketIds: List<UUID> = emptyList()) =
        makeStore().also { it.migrateToStepMenu(rocketIds) }

    private fun titles(store: PreflightStore, rocket: UUID) =
        store.effectiveItems(rocket).map { it.title }

    private fun configFile(rocket: UUID) = File(dir, "${rocket.toString().uppercase()}.json")

    // ── Step Menu ────────────────────────────────────────────────────────

    @Test
    fun masterAddEditDeletePersists() {
        val store = makeMigratedStore()
        val item = store.addMasterItem(manualItem("Wadding"))
        store.updateMasterItem(item.id) { it.copy(title = "Recovery wadding") }

        val reloaded = makeStore()
        assertEquals(listOf("Recovery wadding"), reloaded.master.value.items.map { it.title })

        reloaded.deleteMasterItem(item.id)
        assertTrue(makeStore().master.value.items.isEmpty())
    }

    /** A drag's drop index minus its pickup index, one or several slots. */
    @Test
    fun masterMove_dragReordersAndPersists() {
        val store = makeMigratedStore()
        val a = store.addMasterItem(manualItem("A"))
        store.addMasterItem(manualItem("B"))
        store.addMasterItem(manualItem("C"))
        val d = store.addMasterItem(manualItem("D"))
        store.moveMasterItem(a.id, delta = +3)
        assertEquals(listOf("B", "C", "D", "A"), makeStore().master.value.items.map { it.title })
        store.moveMasterItem(d.id, delta = -2)
        assertEquals(listOf("D", "B", "C", "A"), makeStore().master.value.items.map { it.title })
        store.moveMasterItem(a.id, delta = -1)
        assertEquals(listOf("D", "B", "A", "C"), makeStore().master.value.items.map { it.title })
        // Past either end, and unknown ids, are no-ops.
        store.moveMasterItem(d.id, delta = -1)
        store.moveMasterItem(a.id, delta = +2)
        store.moveMasterItem(UUID.randomUUID(), delta = -1)
        assertEquals(listOf("D", "B", "A", "C"), makeStore().master.value.items.map { it.title })
    }

    // ── A rocket's checklist ─────────────────────────────────────────────

    @Test
    fun newRocket_hasNoSteps() {
        val store = makeMigratedStore()
        val a = store.addMasterItem(manualItem("A"))
        store.addMasterItem(manualItem("B"))
        val noConfig = UUID.randomUUID()
        val onlyChecks = UUID.randomUUID()
        store.setChecked(a.id, checked = true, profileId = onlyChecks)

        val reloaded = makeStore()
        for (rocket in listOf(noConfig, onlyChecks)) {
            assertTrue(titles(reloaded, rocket).isEmpty())
            assertEquals(listOf("A", "B"), reloaded.unassignedItems(rocket).map { it.title })
        }
        // A step added to the menu later is not added to it either.
        reloaded.addMasterItem(manualItem("C"))
        assertTrue(titles(reloaded, noConfig).isEmpty())
    }

    /** Before the migration has run, nothing assigned still reads the old way. */
    @Test
    fun beforeTheMigration_anUntouchedRocketReadsAsTheWholeMenu() {
        val store = makeStore()
        val a = store.addMasterItem(manualItem("A"))
        val b = store.addMasterItem(manualItem("B"))
        val rocket = UUID.randomUUID()
        assertFalse(store.master.value.stepMenuMigrated)
        assertEquals(listOf("A", "B"), titles(store, rocket))
        // Its first edit starts from that list.
        store.unassign(b.id, rocket)
        assertEquals(listOf(a.id), store.config(rocket)!!.assignedIds)
    }

    @Test
    fun assign_appendsToTheEnd() {
        val store = makeMigratedStore()
        val a = store.addMasterItem(manualItem("A"))
        val b = store.addMasterItem(manualItem("B"))
        store.addMasterItem(manualItem("C"))
        val rocket = UUID.randomUUID()

        store.assign(b.id, rocket)
        store.assign(a.id, rocket)
        assertEquals(listOf("B", "A"), titles(makeStore(), rocket))
        assertEquals(listOf("C"), store.unassignedItems(rocket).map { it.title })

        // Twice, or a step not in the menu: no-ops, and nothing is written
        // for a rocket that has no config yet.
        store.assign(a.id, rocket)
        store.assign(UUID.randomUUID(), rocket)
        assertEquals(listOf(b.id, a.id), makeStore().config(rocket)!!.assignedIds)
        val other = UUID.randomUUID()
        store.assign(UUID.randomUUID(), other)
        assertNull(store.config(other))
        assertFalse(configFile(other).exists())
    }

    /** Drag reorder: a drop index minus the pickup index, within bounds. */
    @Test
    fun moveAssigned_dragReordersWithinBounds() {
        val store = makeMigratedStore()
        val steps = listOf("A", "B", "C", "D").map { store.addMasterItem(manualItem(it)) }
        val (a, b, _, d) = steps
        val rocket = UUID.randomUUID()
        steps.forEach { store.assign(it.id, rocket) }

        store.moveAssigned(a.id, delta = +3, rocketId = rocket)
        assertEquals(listOf("B", "C", "D", "A"), titles(store, rocket))
        store.moveAssigned(a.id, delta = -2, rocketId = rocket)
        assertEquals(listOf("B", "A", "C", "D"), titles(makeStore(), rocket))
        store.moveAssigned(b.id, delta = +1, rocketId = rocket)
        assertEquals(listOf("A", "B", "C", "D"), titles(makeStore(), rocket))

        // Past either end, and unknown ids, are no-ops.
        store.moveAssigned(a.id, delta = -1, rocketId = rocket)
        store.moveAssigned(d.id, delta = +1, rocketId = rocket)
        store.moveAssigned(b.id, delta = +5, rocketId = rocket)
        store.moveAssigned(UUID.randomUUID(), delta = +1, rocketId = rocket)
        assertEquals(listOf("A", "B", "C", "D"), titles(makeStore(), rocket))

        // The menu keeps its own order.
        assertEquals(listOf("A", "B", "C", "D"), store.master.value.items.map { it.title })
    }

    @Test
    fun unassign_removesFromThisRocketOnly() {
        val store = makeMigratedStore()
        val a = store.addMasterItem(manualItem("A"))
        val b = store.addMasterItem(manualItem("B"))
        val rocket = UUID.randomUUID()
        val other = UUID.randomUUID()
        for (r in listOf(rocket, other)) {
            store.assign(a.id, r)
            store.assign(b.id, r)
            store.setChecked(a.id, checked = true, profileId = r)
        }

        store.unassign(a.id, rocket)
        val reloaded = makeStore()
        assertEquals(listOf("B"), titles(reloaded, rocket))
        assertEquals(listOf("A"), reloaded.unassignedItems(rocket).map { it.title })
        assertFalse(reloaded.isChecked(a.id, rocket), "its check goes with it")
        // It stays in the Step Menu and on every other rocket, checked there.
        assertEquals(listOf("A", "B"), reloaded.master.value.items.map { it.title })
        assertEquals(listOf("A", "B"), titles(reloaded, other))
        assertTrue(reloaded.isChecked(a.id, other))

        // Assigned again, it comes back at the end and UNCHECKED (stale evidence).
        reloaded.assign(a.id, rocket)
        assertEquals(listOf("B", "A"), titles(reloaded, rocket))
        assertFalse(reloaded.isChecked(a.id, rocket))
    }

    @Test
    fun deleteMasterItem_cascadesToEveryRocket() {
        val store = makeMigratedStore()
        val a = store.addMasterItem(manualItem("A"))
        val b = store.addMasterItem(manualItem("B"))
        val assigned = UUID.randomUUID()
        val onlyChecks = UUID.randomUUID()
        store.assign(b.id, assigned)
        store.assign(a.id, assigned)
        store.setChecked(a.id, checked = true, profileId = assigned)
        store.setChecked(a.id, checked = true, profileId = onlyChecks)

        store.deleteMasterItem(a.id)
        val reloaded = makeStore()
        assertEquals(listOf("B"), reloaded.master.value.items.map { it.title })
        assertEquals(listOf(b.id), reloaded.config(assigned)!!.assignedIds)
        assertTrue(reloaded.config(assigned)!!.checked.isEmpty())
        assertTrue(reloaded.config(onlyChecks)!!.checked.isEmpty())
        assertNull(reloaded.config(onlyChecks)!!.assignedIds)
    }

    @Test
    fun laterMenuStep_isNotAddedToAnyRocket() {
        val store = makeMigratedStore()
        val a = store.addMasterItem(manualItem("A"))
        val b = store.addMasterItem(manualItem("B"))
        val rocket = UUID.randomUUID()
        store.assign(b.id, rocket)
        store.assign(a.id, rocket)

        store.addMasterItem(manualItem("C"))
        val reloaded = makeStore()
        assertEquals(listOf("B", "A"), titles(reloaded, rocket))
        assertEquals(listOf("C"), reloaded.unassignedItems(rocket).map { it.title })
    }

    // ── Migration from the pre-Step-Menu diff ────────────────────────────

    /** Writes a pre-Step-Menu master + configs straight to disk. */
    private fun writeLegacy(master: PreflightMaster, vararg configs: PreflightRocketConfig) {
        assertFalse(master.stepMenuMigrated)
        dir.mkdirs()
        File(dir, "master.json").writeText(PreflightCodec.encodeMaster(master))
        for (c in configs) {
            assertNull(c.assignedIds)
            configFile(c.profileId).writeText(PreflightCodec.encodeConfig(c))
        }
    }

    private fun checkedOnly(rocket: UUID, step: PreflightItem) = PreflightRocketConfig(
        profileId = rocket,
        checked = mapOf(step.id.toString().uppercase() to 5_000L),
        updatedAtMs = 0,
    )

    private fun menuIds(store: PreflightStore) = store.master.value.items.map { it.id }

    private fun markerOnDisk() =
        PreflightCodec.decodeMaster(File(dir, "master.json").readText(), 0)!!.stepMenuMigrated

    @Test
    fun migration_excludedExtrasAndCustomOrder_keepRunOrderAndChecks() {
        val a = manualItem("A")
        val b = manualItem("B")
        val c = manualItem("C")
        val d = PreflightItem.auto(PreflightItemKind.LOGGING_ACTIVE)
        val x = manualItem("Rail buttons")
        val y = manualItem("Wadding")
        val master = PreflightMaster(items = listOf(a, b, c, d), updatedAtMs = 0)
        val rocket = UUID.randomUUID()
        val legacy = PreflightRocketConfig(
            profileId = rocket,
            disabledMasterIds = listOf(b.id),
            extraItems = listOf(x, y),
            orderedIds = listOf(y.id, c.id, a.id, x.id),
            checked = mapOf(a.id.toString().uppercase() to 5_000L, x.id.toString().uppercase() to 6_000L),
            updatedAtMs = 0,
        )
        val before = PreflightChecklist.effectiveItems(master, legacy)
        assertEquals(listOf("Wadding", "C", "A", "Rail buttons", "Flight logging active"),
            before.map { it.title })
        writeLegacy(master, legacy)

        val store = makeStore()
        // Until the migration runs, an old-shape config reads the old way.
        assertEquals(before, store.effectiveItems(rocket))
        assertTrue(store.config(rocket)!!.needsStepMenuMigration)

        store.migrateToStepMenu(listOf(rocket))
        // The run order and the checks are what the rocket showed before.
        assertEquals(before, store.effectiveItems(rocket))
        assertTrue(store.isChecked(a.id, rocket))
        assertTrue(store.isChecked(x.id, rocket), "an extra keeps its id, so its check still matches")
        assertEquals(legacy.checked, store.config(rocket)!!.checked)
        // The extras joined the Step Menu with their ids, at the end.
        assertEquals(listOf(a.id, b.id, c.id, d.id, x.id, y.id), menuIds(store))
        // Excluded B is in the menu but not on the rocket.
        assertEquals(listOf("B"), store.unassignedItems(rocket).map { it.title })

        // Saved: the config holds assignedIds, old fields cleared; the menu
        // holds the extras and the marker.
        val onDisk = PreflightCodec.decodeConfig(configFile(rocket).readText(), 0)!!
        assertEquals(before.map { it.id }, onDisk.assignedIds)
        assertTrue(onDisk.disabledMasterIds.isEmpty())
        assertTrue(onDisk.extraItems.isEmpty())
        assertTrue(onDisk.orderedIds.isEmpty())
        assertFalse(onDisk.needsStepMenuMigration)
        val menuOnDisk = PreflightCodec.decodeMaster(File(dir, "master.json").readText(), 0)!!
        assertEquals(store.master.value.items, menuOnDisk.items)
        assertTrue(menuOnDisk.stepMenuMigrated)
        assertEquals(before, makeStore().effectiveItems(rocket))
    }

    /**
     * Untouched rockets (no config, checked-only) get exactly the menu they
     * showed, whether or not another rocket's extras join it.
     */
    @Test
    fun migration_untouchedRocketsKeepTheMenuTheyShowed() {
        for (withExtras in listOf(true, false)) {
            dir.deleteRecursively()
            val a = manualItem("A")
            val b = manualItem("B")
            val x = manualItem("X")
            val customized = UUID.randomUUID()
            val onlyChecks = UUID.randomUUID()
            val noConfig = UUID.randomUUID()
            writeLegacy(
                PreflightMaster(items = listOf(a, b), updatedAtMs = 0),
                PreflightRocketConfig(
                    profileId = customized,
                    disabledMasterIds = listOf(a.id),
                    extraItems = if (withExtras) listOf(x) else emptyList(),
                    updatedAtMs = 0,
                ),
                checkedOnly(onlyChecks, a),
            )
            // What they show before.
            makeStore().let { s ->
                for (r in listOf(onlyChecks, noConfig)) assertEquals(listOf("A", "B"), titles(s, r))
            }

            makeMigratedStore(listOf(customized, onlyChecks, noConfig))
            val reloaded = makeStore()
            for (rocket in listOf(onlyChecks, noConfig)) {
                assertEquals(listOf(a.id, b.id), reloaded.config(rocket)!!.assignedIds, "extras=$withExtras")
                assertEquals(listOf("A", "B"), titles(reloaded, rocket))
            }
            assertTrue(reloaded.isChecked(a.id, onlyChecks), "the checks are kept")
            assertEquals(if (withExtras) listOf("B", "X") else listOf("B"), titles(reloaded, customized))
            // A step added to the menu later is not added to them.
            reloaded.addMasterItem(manualItem("C"))
            assertEquals(listOf("A", "B"), titles(reloaded, noConfig))
        }
    }

    /**
     * Each rocket's order comes from the menu as it was before ANY extras
     * joined it: one rocket's extras must not land on another customized
     * rocket as menu steps it never excluded.
     */
    @Test
    fun migration_aRocketDoesNotPickUpAnotherRocketsExtras() {
        val a = manualItem("A")
        val b = manualItem("B")
        val x = manualItem("X")
        val y = manualItem("Y")
        val master = PreflightMaster(items = listOf(a, b), updatedAtMs = 0)
        // Fixed ids: configs migrate in id order, and the rocket with extras
        // going FIRST is the order that would leak them into the next one.
        val withExtras = UUID.fromString("00000000-0000-0000-0000-000000000001")
        val excluding = UUID.fromString("FFFFFFFF-0000-0000-0000-000000000002")
        writeLegacy(
            master,
            PreflightRocketConfig(profileId = withExtras, extraItems = listOf(x, y), updatedAtMs = 0),
            PreflightRocketConfig(profileId = excluding, disabledMasterIds = listOf(a.id), updatedAtMs = 0),
        )

        val store = makeMigratedStore(listOf(withExtras, excluding))
        assertEquals(listOf("A", "B", "X", "Y"), titles(store, withExtras))
        assertEquals(listOf("B"), titles(store, excluding))
        assertEquals(listOf("A", "X", "Y"), store.unassignedItems(excluding).map { it.title })
    }

    /** The marker is set, and a rocket created afterwards stays empty across launches. */
    @Test
    fun migration_setsTheMarkerAndALaterRocketStaysEmpty() {
        val a = manualItem("A")
        writeLegacy(PreflightMaster(items = listOf(a), updatedAtMs = 0))
        val store = makeMigratedStore()
        assertTrue(store.master.value.stepMenuMigrated)
        assertTrue(markerOnDisk())

        // Created after the migration: no config, no steps — next launch too,
        // when the migration is called again with its id.
        val later = UUID.randomUUID()
        assertTrue(titles(store, later).isEmpty())
        val nextLaunch = makeMigratedStore(listOf(later))
        assertTrue(titles(nextLaunch, later).isEmpty())
        assertNull(nextLaunch.config(later))
        assertFalse(configFile(later).exists())
        // A step added to the menu keeps the marker.
        nextLaunch.addMasterItem(manualItem("B"))
        assertTrue(markerOnDisk())
    }

    /** A second run, in the same store or after a restart, changes nothing. */
    @Test
    fun migration_reRunIsANoOp() {
        val a = manualItem("A")
        val x = manualItem("X")
        val rocket = UUID.randomUUID()
        val untouched = UUID.randomUUID()
        writeLegacy(
            PreflightMaster(items = listOf(a), updatedAtMs = 0),
            PreflightRocketConfig(profileId = rocket, extraItems = listOf(x), updatedAtMs = 0),
        )
        val store = makeMigratedStore(listOf(rocket, untouched))
        val files = dir.listFiles()!!.filter { it.extension == "json" }
            .associate { it.name to it.readText() }
        val configsAfter = store.configs.value
        val menuAfter = store.master.value
        // Compared disk to disk: the codec's Apple-epoch dates can read back
        // a millisecond off what is held in memory.
        val reloadedAfter = makeStore().configs.value

        store.migrateToStepMenu(listOf(rocket, untouched))
        val again = makeMigratedStore(listOf(rocket, untouched))
        assertEquals(configsAfter, store.configs.value)
        assertEquals(menuAfter, store.master.value)
        assertEquals(reloadedAfter, again.configs.value)
        assertEquals(
            files,
            dir.listFiles()!!.filter { it.extension == "json" }.associate { it.name to it.readText() },
            "nothing rewritten",
        )
        assertEquals(listOf("A", "X"), titles(again, rocket))
        assertEquals(listOf("A"), titles(again, untouched))
    }

    /**
     * A crash after the menu was saved but before the configs and the marker:
     * the re-run must not add the extras twice, and must still compute the
     * orders against the menu as it was before the extras joined.
     */
    @Test
    fun migration_reRunAfterACrashBetweenTheFiles() {
        val a = manualItem("A")
        val b = manualItem("B")
        val x = manualItem("X")
        val withExtras = UUID.randomUUID()
        val excluding = UUID.randomUUID()
        val untouched = UUID.randomUUID()
        writeLegacy(
            PreflightMaster(items = listOf(a, b, x), updatedAtMs = 0),   // X already joined
            PreflightRocketConfig(profileId = withExtras, extraItems = listOf(x), updatedAtMs = 0),
            PreflightRocketConfig(profileId = excluding, disabledMasterIds = listOf(a.id), updatedAtMs = 0),
        )

        val store = makeMigratedStore(listOf(withExtras, excluding, untouched))
        assertEquals(listOf(a.id, b.id, x.id), menuIds(store), "X is not added twice")
        assertEquals(listOf("A", "B", "X"), titles(store, withExtras))
        assertEquals(listOf("B"), titles(store, excluding))
        assertEquals(listOf("A", "B"), titles(store, untouched))
    }

    /** An empty menu: untouched rockets showed nothing, and no file is written for them. */
    @Test
    fun migration_withAnEmptyMenu_writesNoFileForUntouchedRockets() {
        val untouched = UUID.randomUUID()
        val store = makeMigratedStore(listOf(untouched))
        assertTrue(markerOnDisk())
        assertNull(store.config(untouched))
        assertFalse(configFile(untouched).exists())
        store.addMasterItem(manualItem("A"))
        assertTrue(titles(makeStore(), untouched).isEmpty())
    }

    // ── Run state and files ──────────────────────────────────────────────

    @Test
    fun checkedRoundTripAndReset() {
        val store = makeMigratedStore()
        val item = store.addMasterItem(manualItem("A"))
        val rocket = UUID.randomUUID()

        store.setChecked(item.id, checked = true, profileId = rocket)
        assertTrue(makeStore().isChecked(item.id, rocket))

        store.setChecked(item.id, checked = false, profileId = rocket)
        assertFalse(makeStore().isChecked(item.id, rocket))

        store.setChecked(item.id, checked = true, profileId = rocket)
        store.resetRun(rocket)
        assertFalse(makeStore().isChecked(item.id, rocket))
    }

    @Test
    fun deleteConfigRemovesFile() {
        val store = makeMigratedStore()
        val a = store.addMasterItem(manualItem("A"))
        val rocket = UUID.randomUUID()
        store.assign(a.id, rocket)
        assertEquals(1, makeStore().configs.value.size)

        store.deleteConfig(rocket)
        assertNull(store.config(rocket))
        assertTrue(makeStore().configs.value.isEmpty())
    }

    @Test
    fun corruptConfigFileLosesOneRocketNotTheSet() {
        val store = makeMigratedStore()
        val a = store.addMasterItem(manualItem("A"))
        val b = store.addMasterItem(manualItem("B"))
        val rocketA = UUID.randomUUID()
        val rocketB = UUID.randomUUID()
        store.assign(a.id, rocketA)
        store.assign(b.id, rocketB)

        configFile(rocketA).writeText("not json {")

        val reloaded = makeStore()
        assertNull(reloaded.config(rocketA))
        assertEquals(listOf("B"), titles(reloaded, rocketB))
    }

    @Test
    fun corruptMasterYieldsEmptyMasterButKeepsConfigs() {
        val store = makeMigratedStore()
        val rocket = UUID.randomUUID()
        val a = store.addMasterItem(manualItem("A"))
        store.assign(a.id, rocket)

        File(dir, "master.json").writeText("garbage")

        val reloaded = makeStore()
        assertTrue(reloaded.master.value.items.isEmpty())
        assertEquals(listOf(a.id), reloaded.config(rocket)!!.assignedIds)
        // The migration runs again (the marker went with the file) and
        // changes nothing for a rocket with steps assigned.
        reloaded.migrateToStepMenu(listOf(rocket))
        assertEquals(listOf(a.id), reloaded.config(rocket)!!.assignedIds)
        assertTrue(reloaded.master.value.stepMenuMigrated)
    }

    private fun manualItem(title: String) = PreflightItem(title = title)
}
