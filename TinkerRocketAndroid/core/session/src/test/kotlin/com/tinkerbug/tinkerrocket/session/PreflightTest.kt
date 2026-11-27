package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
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

    @Test
    fun effectiveList_nullAssignedIdsIsTheWholeMenu() {
        val master = PreflightMaster(items = listOf(manual("A"), manual("B")), updatedAtMs = 0)
        // Only checked state: still never customized.
        val config = PreflightRocketConfig(
            profileId = UUID.randomUUID(),
            checked = mapOf(master.items[0].id.toString().uppercase() to 1L),
            updatedAtMs = 0,
        )
        assertEquals(
            listOf("A", "B"),
            PreflightChecklist.effectiveItems(master, config).map { it.title },
        )
        assertTrue(PreflightChecklist.unassignedItems(master, config).isEmpty())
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
    fun settingsSynced_followsSyncerState() {
        assertEquals(
            PreflightAutoStatus.Satisfied,
            PreflightChecklist.autoStatus(
                PreflightItemKind.SETTINGS_SYNCED,
                connectedCtx(syncState = ActiveRocketSyncer.SyncState.Synced),
            ),
        )
        assertEquals(
            PreflightAutoStatus.Pending("Rocket settings not read yet"),
            PreflightChecklist.autoStatus(
                PreflightItemKind.SETTINGS_SYNCED,
                connectedCtx(syncState = ActiveRocketSyncer.SyncState.AwaitingSync),
            ),
        )
        // #915: the app took the rocket's own settings — the two agree, which
        // is what this step checks.  What changed rides its own status line.
        assertEquals(
            PreflightAutoStatus.Satisfied,
            PreflightChecklist.autoStatus(
                PreflightItemKind.SETTINGS_SYNCED,
                connectedCtx(
                    syncState = ActiveRocketSyncer.SyncState.Adopted(listOf("PID gains")),
                ),
            ),
        )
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

    private fun titles(store: PreflightStore, rocket: UUID) =
        store.effectiveItems(rocket).map { it.title }

    private fun configFile(rocket: UUID) = File(dir, "${rocket.toString().uppercase()}.json")

    // ── Step Menu ────────────────────────────────────────────────────────

    @Test
    fun masterAddEditDeletePersists() {
        val store = makeStore()
        val item = store.addMasterItem(manualItem("Wadding"))
        store.updateMasterItem(item.id) { it.copy(title = "Recovery wadding") }

        val reloaded = makeStore()
        assertEquals(listOf("Recovery wadding"), reloaded.master.value.items.map { it.title })

        reloaded.deleteMasterItem(item.id)
        assertTrue(makeStore().master.value.items.isEmpty())
    }

    @Test
    fun masterMovePersistsOrder() {
        val store = makeStore()
        val a = store.addMasterItem(manualItem("A"))
        store.addMasterItem(manualItem("B"))
        val c = store.addMasterItem(manualItem("C"))
        store.moveMasterItem(a.id, delta = +1)
        store.moveMasterItem(a.id, delta = +1)
        assertEquals(listOf("B", "C", "A"), makeStore().master.value.items.map { it.title })
        // Up from the top, down from the bottom, and unknown ids are no-ops.
        store.moveMasterItem(a.id, delta = +1)
        store.moveMasterItem(store.master.value.items.first().id, delta = -1)
        store.moveMasterItem(UUID.randomUUID(), delta = -1)
        assertEquals(listOf("B", "C", "A"), makeStore().master.value.items.map { it.title })
        store.moveMasterItem(c.id, delta = -1)
        assertEquals(listOf("C", "B", "A"), makeStore().master.value.items.map { it.title })
    }

    // ── A rocket's checklist ─────────────────────────────────────────────

    @Test
    fun untouchedRocket_followsTheMenuIncludingLaterAdditions() {
        val store = makeStore()
        val a = store.addMasterItem(manualItem("A"))
        store.addMasterItem(manualItem("B"))
        val noConfig = UUID.randomUUID()
        val onlyChecks = UUID.randomUUID()
        store.setChecked(a.id, checked = true, profileId = onlyChecks)
        assertNull(store.config(onlyChecks)!!.assignedIds, "checking a step is not customizing")

        store.addMasterItem(manualItem("C"))
        store.moveMasterItem(a.id, delta = +1)
        val reloaded = makeStore()
        for (rocket in listOf(noConfig, onlyChecks)) {
            assertEquals(listOf("B", "A", "C"), titles(reloaded, rocket))
            assertTrue(reloaded.unassignedItems(rocket).isEmpty())
        }
        assertNull(reloaded.config(onlyChecks)!!.assignedIds)
    }

    @Test
    fun firstEdit_materializesWhatTheRocketShowsNow() {
        val store = makeStore()
        val a = store.addMasterItem(manualItem("A"))
        val b = store.addMasterItem(manualItem("B"))
        val c = store.addMasterItem(manualItem("C"))

        // A remove materializes the rest of the menu, in menu order.
        val removed = UUID.randomUUID()
        store.unassign(b.id, removed)
        assertEquals(listOf(a.id, c.id), makeStore().config(removed)!!.assignedIds)

        // A move materializes the whole menu, then moves.
        val movedRocket = UUID.randomUUID()
        store.moveAssigned(c.id, delta = -1, rocketId = movedRocket)
        assertEquals(listOf(a.id, c.id, b.id), makeStore().config(movedRocket)!!.assignedIds)

        // No-ops write nothing, so an untouched rocket stays untouched.  (An
        // untouched rocket has every menu step, so an assign is always one.)
        val untouched = UUID.randomUUID()
        store.assign(a.id, untouched)                          // already on it
        store.moveAssigned(a.id, delta = -1, rocketId = untouched)   // already first
        store.moveAssigned(c.id, delta = +1, rocketId = untouched)   // already last
        store.unassign(UUID.randomUUID(), untouched)           // not on it
        assertNull(store.config(untouched))
        assertFalse(configFile(untouched).exists())
    }

    @Test
    fun assign_appendsToTheEnd() {
        val store = makeStore()
        val a = store.addMasterItem(manualItem("A"))
        val b = store.addMasterItem(manualItem("B"))
        store.addMasterItem(manualItem("C"))
        val rocket = UUID.randomUUID()
        store.unassign(a.id, rocket)
        store.unassign(b.id, rocket)
        assertEquals(listOf("C"), titles(store, rocket))
        assertEquals(listOf("A", "B"), store.unassignedItems(rocket).map { it.title })

        store.assign(b.id, rocket)
        store.assign(a.id, rocket)
        assertEquals(listOf("C", "B", "A"), titles(makeStore(), rocket))
        assertTrue(store.unassignedItems(rocket).isEmpty())

        // Twice, or a step not in the menu: no-ops.
        store.assign(a.id, rocket)
        store.assign(UUID.randomUUID(), rocket)
        assertEquals(listOf("C", "B", "A"), titles(makeStore(), rocket))
        assertEquals(3, store.config(rocket)!!.assignedIds!!.size)
    }

    @Test
    fun moveAssigned_upAndDownByOneWithinBounds() {
        val store = makeStore()
        val a = store.addMasterItem(manualItem("A"))
        val b = store.addMasterItem(manualItem("B"))
        val c = store.addMasterItem(manualItem("C"))
        val rocket = UUID.randomUUID()

        store.moveAssigned(a.id, delta = +1, rocketId = rocket)
        assertEquals(listOf("B", "A", "C"), titles(store, rocket))
        store.moveAssigned(c.id, delta = -1, rocketId = rocket)
        assertEquals(listOf("B", "C", "A"), titles(makeStore(), rocket))

        // Bounds: up from the top, down from the bottom, unknown ids.
        store.moveAssigned(b.id, delta = -1, rocketId = rocket)
        store.moveAssigned(a.id, delta = +1, rocketId = rocket)
        store.moveAssigned(UUID.randomUUID(), delta = +1, rocketId = rocket)
        assertEquals(listOf("B", "C", "A"), titles(makeStore(), rocket))

        // Another rocket and the menu keep their own order.
        assertEquals(listOf("A", "B", "C"), titles(store, UUID.randomUUID()))
        assertEquals(listOf("A", "B", "C"), store.master.value.items.map { it.title })
    }

    @Test
    fun unassign_removesFromThisRocketOnly() {
        val store = makeStore()
        val a = store.addMasterItem(manualItem("A"))
        store.addMasterItem(manualItem("B"))
        val rocket = UUID.randomUUID()
        val other = UUID.randomUUID()
        store.setChecked(a.id, checked = true, profileId = rocket)
        store.setChecked(a.id, checked = true, profileId = other)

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
        val store = makeStore()
        val a = store.addMasterItem(manualItem("A"))
        val b = store.addMasterItem(manualItem("B"))
        val customized = UUID.randomUUID()
        val untouched = UUID.randomUUID()
        store.moveAssigned(a.id, delta = +1, rocketId = customized)   // [B, A]
        store.setChecked(a.id, checked = true, profileId = customized)
        store.setChecked(a.id, checked = true, profileId = untouched)

        store.deleteMasterItem(a.id)
        val reloaded = makeStore()
        assertEquals(listOf("B"), reloaded.master.value.items.map { it.title })
        assertEquals(listOf(b.id), reloaded.config(customized)!!.assignedIds)
        assertTrue(reloaded.config(customized)!!.checked.isEmpty())
        assertTrue(reloaded.config(untouched)!!.checked.isEmpty())
        assertNull(reloaded.config(untouched)!!.assignedIds, "an untouched rocket stays untouched")
        assertEquals(listOf("B"), titles(reloaded, untouched))
    }

    @Test
    fun laterMenuStep_isNotAddedToACustomizedRocket() {
        val store = makeStore()
        val a = store.addMasterItem(manualItem("A"))
        store.addMasterItem(manualItem("B"))
        val customized = UUID.randomUUID()
        store.moveAssigned(a.id, delta = +1, rocketId = customized)   // [B, A]

        store.addMasterItem(manualItem("C"))
        val reloaded = makeStore()
        assertEquals(listOf("B", "A"), titles(reloaded, customized))
        assertEquals(listOf("C"), reloaded.unassignedItems(customized).map { it.title })
        // An untouched rocket gets it.
        assertEquals(listOf("A", "B", "C"), titles(reloaded, UUID.randomUUID()))
    }

    // ── Migration from the pre-Step-Menu diff ────────────────────────────

    /** Writes a pre-Step-Menu master + configs straight to disk. */
    private fun writeLegacy(master: PreflightMaster, vararg configs: PreflightRocketConfig) {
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

        // Both files were saved: the config holds assignedIds, old fields cleared.
        val onDisk = PreflightCodec.decodeConfig(configFile(rocket).readText(), 0)!!
        assertEquals(before.map { it.id }, onDisk.assignedIds)
        assertTrue(onDisk.disabledMasterIds.isEmpty())
        assertTrue(onDisk.extraItems.isEmpty())
        assertTrue(onDisk.orderedIds.isEmpty())
        assertFalse(onDisk.needsStepMenuMigration)
        val menuOnDisk = PreflightCodec.decodeMaster(File(dir, "master.json").readText(), 0)!!
        assertEquals(store.master.value.items, menuOnDisk.items)
        assertEquals(before, makeStore().effectiveItems(rocket))
    }

    /** (c) A second run, in the same store or after a restart, changes nothing. */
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
        val store = makeStore()
        store.migrateToStepMenu(listOf(rocket, untouched))
        val files = dir.listFiles()!!.filter { it.extension == "json" }
            .associate { it.name to it.readText() }
        val configsAfter = store.configs.value
        val menuAfter = store.master.value
        // Compared disk to disk: the codec's Apple-epoch dates can read back
        // a millisecond off what is held in memory.
        val reloadedAfter = makeStore().configs.value

        store.migrateToStepMenu(listOf(rocket, untouched))
        val again = makeStore()
        again.migrateToStepMenu(listOf(rocket, untouched))
        assertEquals(configsAfter, store.configs.value)
        assertEquals(menuAfter, store.master.value)
        assertEquals(reloadedAfter, again.configs.value)
        assertEquals(
            files,
            dir.listFiles()!!.filter { it.extension == "json" }.associate { it.name to it.readText() },
            "nothing left to migrate, nothing rewritten",
        )
        assertEquals(listOf("A", "X"), titles(again, rocket))
        assertEquals(listOf("A"), titles(again, untouched))
    }

    /**
     * A crash after the menu was saved but before the configs were: the
     * re-run must not add the extras twice, and must still compute orders
     * and pins against the menu as it was before the extras joined.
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

        val store = makeStore()
        store.migrateToStepMenu(listOf(withExtras, excluding, untouched))
        assertEquals(listOf(a.id, b.id, x.id), menuIds(store), "X is not added twice")
        assertEquals(listOf("A", "B", "X"), titles(store, withExtras))
        assertEquals(listOf("B"), titles(store, excluding))
        assertEquals(listOf("A", "B"), titles(store, untouched))
    }

    /** (b) No extras join: rockets following the whole menu keep following it. */
    @Test
    fun migration_withNoExtras_untouchedRocketsStayOnTheMenu() {
        val a = manualItem("A")
        val b = manualItem("B")
        val excluding = UUID.randomUUID()
        val onlyChecks = UUID.randomUUID()
        val noConfig = UUID.randomUUID()
        writeLegacy(
            PreflightMaster(items = listOf(a, b), updatedAtMs = 0),
            PreflightRocketConfig(profileId = excluding, disabledMasterIds = listOf(a.id), updatedAtMs = 0),
            checkedOnly(onlyChecks, a),
        )
        val checkedText = configFile(onlyChecks).readText()

        val store = makeStore()
        store.migrateToStepMenu(listOf(excluding, onlyChecks, noConfig))
        assertEquals(listOf(b.id), store.config(excluding)!!.assignedIds)
        assertNull(store.config(onlyChecks)!!.assignedIds)
        assertTrue(store.isChecked(a.id, onlyChecks))
        assertEquals(checkedText, configFile(onlyChecks).readText(), "not rewritten")
        assertNull(store.config(noConfig), "no config is created")
        assertFalse(configFile(noConfig).exists())
        // Both still follow the menu, later additions included.
        store.addMasterItem(manualItem("C"))
        val reloaded = makeStore()
        assertEquals(listOf("A", "B", "C"), titles(reloaded, onlyChecks))
        assertEquals(listOf("A", "B", "C"), titles(reloaded, noConfig))
        assertEquals(listOf("B"), titles(reloaded, excluding))
    }

    /**
     * (a) Owner rule 2026-11-27: a rocket never customized must not start
     * showing another rocket's former rocket-only steps.  When extras join
     * the menu, a rocket with no config and a checked-only rocket are pinned
     * to exactly the original menu.
     */
    @Test
    fun migration_untouchedRocketsKeepTheOriginalMenuWhenExtrasJoin() {
        val a = manualItem("A")
        val b = manualItem("B")
        val x = manualItem("X")
        val withExtras = UUID.randomUUID()
        val onlyChecks = UUID.randomUUID()
        val noConfig = UUID.randomUUID()
        writeLegacy(
            PreflightMaster(items = listOf(a, b), updatedAtMs = 0),
            PreflightRocketConfig(profileId = withExtras, extraItems = listOf(x), updatedAtMs = 0),
            checkedOnly(onlyChecks, a),
        )

        makeStore().migrateToStepMenu(listOf(withExtras, onlyChecks, noConfig))
        val reloaded = makeStore()
        assertEquals(listOf(a.id, b.id, x.id), menuIds(reloaded))
        for (rocket in listOf(onlyChecks, noConfig)) {
            assertEquals(listOf(a.id, b.id), reloaded.config(rocket)!!.assignedIds, "pinned, on disk")
            assertEquals(listOf("A", "B"), titles(reloaded, rocket))
            assertEquals(listOf("X"), reloaded.unassignedItems(rocket).map { it.title })
        }
        assertTrue(reloaded.isChecked(a.id, onlyChecks), "the pin keeps the checks")
        assertEquals(listOf("A", "B", "X"), titles(reloaded, withExtras))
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

        val store = makeStore()
        store.migrateToStepMenu(listOf(withExtras, excluding))
        assertEquals(listOf("A", "B", "X", "Y"), titles(store, withExtras))
        assertEquals(listOf("B"), titles(store, excluding))
        assertEquals(listOf("A", "X", "Y"), store.unassignedItems(excluding).map { it.title })
    }

    // ── Run state and files ──────────────────────────────────────────────

    @Test
    fun checkedRoundTripAndReset() {
        val store = makeStore()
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
        val store = makeStore()
        val a = store.addMasterItem(manualItem("A"))
        val rocket = UUID.randomUUID()
        store.unassign(a.id, rocket)
        assertEquals(1, makeStore().configs.value.size)

        store.deleteConfig(rocket)
        assertNull(store.config(rocket))
        assertTrue(makeStore().configs.value.isEmpty())
    }

    @Test
    fun corruptConfigFileLosesOneRocketNotTheSet() {
        val store = makeStore()
        val a = store.addMasterItem(manualItem("A"))
        val b = store.addMasterItem(manualItem("B"))
        val rocketA = UUID.randomUUID()
        val rocketB = UUID.randomUUID()
        store.unassign(b.id, rocketA)
        store.unassign(a.id, rocketB)

        configFile(rocketA).writeText("not json {")

        val reloaded = makeStore()
        assertNull(reloaded.config(rocketA))
        assertEquals(listOf("B"), titles(reloaded, rocketB))
    }

    @Test
    fun corruptMasterYieldsEmptyMasterButKeepsConfigs() {
        val store = makeStore()
        val rocket = UUID.randomUUID()
        val a = store.addMasterItem(manualItem("A"))
        store.addMasterItem(manualItem("B"))
        store.unassign(a.id, rocket)

        File(dir, "master.json").writeText("garbage")

        val reloaded = makeStore()
        assertTrue(reloaded.master.value.items.isEmpty())
        assertEquals(1, reloaded.config(rocket)!!.assignedIds!!.size)
    }

    private fun manualItem(title: String) = PreflightItem(title = title)
}
