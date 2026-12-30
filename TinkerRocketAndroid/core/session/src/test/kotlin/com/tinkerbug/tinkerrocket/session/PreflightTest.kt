package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState
import java.io.File
import java.util.UUID
import kotlin.test.AfterTest
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertIs
import kotlin.test.assertNull
import kotlin.test.assertTrue
import kotlin.test.assertNotNull

/**
 * Pre-flight checklist: effective-list composition (the Step Menu + each
 * rocket's assigned steps, and the pre-Step-Menu read the migration uses),
 * auto-step evaluation, the run (ticks the app holds until the operator
 * resets), headings, progress rollup, the iOS-schema JSON codec, and the
 * file-per-entity store.  Twin of the iOS PreflightChecklistTests /
 * PreflightStoreTests.
 */
private const val NO_CHANNELS = "No pyro channels enabled"

/** What a rocket's one board still has to be sent, as [PreflightAutoContext.owedSettings] has it. */
private const val OWED = "Waiting to send: Pyro."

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

    /**
     * A rocket's settings with its pyro channels set, those in [on] enabled.
     * (While they are not set nobody knows which it uses:
     * pyroSteps_waitWhileTheRocketsPyroSettingsAreNotSet.)
     */
    private fun pyroSet(vararg on: Int) = RocketProfile.makeDefault("pyro", nowMs = 0).copy(
        ownedGroups = setOf(ConfigGroup.PYRO),
        pyro1Enabled = 1 in on, pyro2Enabled = 2 in on, pyro3Enabled = 3 in on, pyro4Enabled = 4 in on,
    )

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
            voltage = 7.9f,     // on its flight battery
        ),
        syncState = syncState,
        profile = profile,
    )

    /**
     * [ctx]'s frame as one cut short to fit the link ("tr":1).  [state] is
     * its state key, null when that did not fit; [flags] and [nsat] say
     * whether "fs" and "nsat" came.  A key that did not fit reads as the
     * decoder leaves it: the flags clear, the count 0.
     */
    private fun cutShort(
        ctx: PreflightAutoContext,
        state: String? = "READY",
        flags: Boolean = false,
        nsat: Boolean = false,
    ): PreflightAutoContext {
        val t = ctx.telemetry
        return ctx.copy(
            telemetry = t.copy(
                fieldsTrimmed = true,
                tier1Trimmed = true,
                state = state ?: "UNKNOWN",
                stateReceived = state != null,
                flightStatusBits = if (flags) t.flightStatusBits else 0,
                flagsReceived = flags,
                numSats = if (nsat) t.numSats else 0,
                numSatsReceived = nsat,
            ),
        )
    }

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

    /**
     * No link is nothing to judge by, not evidence against a step: it waits,
     * so a tick the run already holds stays.
     */
    @Test
    fun everyAutoKind_waitsWhenDisconnected() {
        val ctx = PreflightAutoContext()   // not connected
        for (kind in PreflightItemKind.entries.filter { it.isAuto }) {
            assertEquals(
                PreflightAutoStatus.Waiting("Not connected"),
                PreflightChecklist.autoStatus(kind, ctx),
                kind.name,
            )
        }
    }

    @Test
    fun connected_needsTelemetry() {
        assertEquals(
            PreflightAutoStatus.Waiting("Waiting for telemetry"),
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
     * On a direct link the step goes by the state of the board on it.  Done
     * only while the board is known to have every setting of its rocket; not
     * met, so that a held tick comes off, while it lacks one; and in any other
     * state there is nothing to judge by yet.  The row says what the sync line
     * says.  (#915: settings taken from the board leave it Synced too, with
     * the groups on a line of their own.  They had a state, Adopted.)
     */
    @Test
    fun settingsSynced_followsSyncerState() {
        fun step(state: SyncState) =
            PreflightChecklist.autoStatus(PreflightItemKind.SETTINGS_SYNCED, connectedCtx(syncState = state))
        assertEquals(PreflightAutoStatus.Satisfied, step(SyncState.Synced))
        for ((state, text) in unknown) assertEquals(PreflightAutoStatus.Waiting(text), step(state))
        for ((state, text) in lacking) assertEquals(PreflightAutoStatus.Pending(text), step(state))
        // A relay link can't sync: it cannot check the step, which is not
        // pending-forever and not evidence against a tick either.  Whatever
        // the syncer says of another board.
        for (state in (unknown + lacking).map { it.first } + SyncState.Synced) {
            assertEquals(
                PreflightAutoStatus.CannotCheck(PreflightChecklist.NEEDS_DIRECT_LINK),
                PreflightChecklist.autoStatus(
                    PreflightItemKind.SETTINGS_SYNCED, connectedCtx(syncState = state, isRelay = true),
                ),
                "$state",
            )
        }
    }

    /** The states in which the app does not know yet what the board has, or it is in no rocket. */
    private val unknown = listOf(
        SyncState.Idle to "Board settings not read yet",
        SyncState.Reading to "Reading this board's settings...",
        SyncState.OtherBoard("Bench 2") to
            "Not synced while Bench 2 is. Tap this board's rocket on the dashboard to sync it.",
        SyncState.NeedsRocket() to "Not in a rocket. Choose the rocket this board flies in",
        SyncState.NeedsRocket(UnassignReason.ERASED) to "Not in a rocket. Choose the rocket this board flies in",
        SyncState.WaitingForPower(emptySet()) to "Power on the flight computer to check its settings.",
    )

    /** The states in which the board lacks a setting of its rocket, or has not confirmed one. */
    private val lacking = listOf(
        SyncState.WaitingForPower(setOf(ConfigGroup.PYRO)) to "Power on the flight computer to send: Pyro.",
        SyncState.WaitingInFlight(setOf(ConfigGroup.PYRO)) to "Not sent in flight: Pyro.",
        SyncState.WaitingForDownload(setOf(ConfigGroup.PYRO)) to "Not sent during a file download: Pyro.",
        SyncState.Sending(setOf(ConfigGroup.PID, ConfigGroup.PYRO)) to
            "Sending the rocket's settings to this board: PID gains, Pyro...",
        SyncState.ConfirmingPyro to "Waiting for the flight computer to confirm: Pyro.",
        SyncState.Failed("The reason.") to "The reason.",
    )

    /**
     * What is said first when several things are true: the flight computer's
     * flight stabilization is not the rocket's; the board on the link lacks something; a
     * board of this rocket still has to be sent something; then what this link
     * can say of the step.
     */
    @Test
    fun settingsSynced_saysTheFirstThingThatIsWrong() {
        fun step(ctx: PreflightAutoContext) =
            PreflightChecklist.autoStatus(PreflightItemKind.SETTINGS_SYNCED, ctx)
        val flightStabilization =
            PreflightAutoStatus.Pending("Flight stabilization is OFF on this board, ON in the rocket's settings")
        val owed = PreflightAutoStatus.Pending(OWED)

        for (state in (lacking + unknown).map { it.first } + SyncState.Synced) {
            val direct = connectedCtx(syncState = state)
            val everything = direct.copy(flightStabilization = FlightStabilizationStateCheck.RocketOff, owedSettings = OWED)
            assertEquals(flightStabilization, step(everything), "$state")
            assertEquals(flightStabilization, step(everything.copy(owedSettings = null)), "$state")
            // A flight stabilization that nothing confirms does not count against the step.
            val fine = listOf(
                FlightStabilizationStateCheck.Agrees, FlightStabilizationStateCheck.Unverified("not reporting"),
            )
            for (check in fine) {
                assertEquals(step(direct), step(direct.copy(flightStabilization = check)), "$state $check")
            }

            val lacks = lacking.firstOrNull { it.first == state }?.second
            assertEquals(
                lacks?.let { PreflightAutoStatus.Pending(it) } ?: owed,
                step(direct.copy(owedSettings = OWED)),
                "$state",
            )

            // Through a base station and with no link neither is asked: they
            // are about a board that is not on this link.
            for (check in listOf(FlightStabilizationStateCheck.RocketOff, FlightStabilizationStateCheck.Agrees)) {
                val relay = connectedCtx(syncState = state, isRelay = true).copy(flightStabilization = check)
                assertEquals(owed, step(relay.copy(owedSettings = OWED)), "$state $check")
                assertEquals(
                    PreflightAutoStatus.CannotCheck(PreflightChecklist.NEEDS_DIRECT_LINK), step(relay), "$state $check",
                )
                val gone = PreflightAutoContext(syncState = state, flightStabilization = check)
                assertEquals(owed, step(gone.copy(owedSettings = OWED)), "$state $check")
                assertEquals(PreflightAutoStatus.Waiting("Not connected"), step(gone), "$state $check")
            }
        }
    }

    /**
     * A base station replays its last frame while the rocket is silent, and
     * sends a zeroed placeholder before it has heard one.  Neither is the
     * rocket's word, whatever its bits say.
     */
    @Test
    fun aFrameThatIsNotLive_isNothingToJudgeBy() {
        val p = pyroSet(1)
        val log = PreflightItem.auto(PreflightItemKind.LOGGING_ACTIVE)
        val wait = PreflightAutoStatus.Waiting("Waiting for telemetry")
        for (status in listOf(TelemetryData.DataStatus.STALE, TelemetryData.DataStatus.SYNCING)) {
            // Every bit good: still nothing to tick by.
            val live = connectedCtx(fs = 0x60, ps = 0x003, sats = 9, lat = 38.0, lon = -77.0, profile = p)
            val good = live.copy(telemetry = live.telemetry.copy(dataStatus = status))
            for (kind in listOf(
                PreflightItemKind.CONNECTED, PreflightItemKind.GNSS_FIX,
                PreflightItemKind.CAMERA_RECORDING, PreflightItemKind.LOGGING_ACTIVE,
                PreflightItemKind.PYRO_CONTINUITY,
            )) {
                assertEquals(wait, PreflightChecklist.autoStatus(kind, good), "$kind $status")
            }
            assertEquals(
                wait,
                PreflightChecklist.autoStatus(PreflightItemKind.LORA_REGION, good.copy(isRelay = true)),
                "$status",
            )
            assertTrue(PreflightChecklist.observe(listOf(log), null, good).isEmpty, "$status")

            // Every bit bad: a tick the run holds stays, and stays green.
            val dark = connectedCtx(fs = 0, profile = p)
            val bad = dark.copy(telemetry = dark.telemetry.copy(dataStatus = status))
            val held = runConfig(verified = listOf(log))
            assertTrue(PreflightChecklist.observe(listOf(log), held, bad).isEmpty, "$status")
            assertEquals(
                PreflightAutoState.Held(t0, "Waiting for telemetry"),
                PreflightChecklist.autoState(log, bad, held),
                "$status",
            )
        }
        // A frame with no status at all is live: older firmware sends none.
        assertEquals(TelemetryData.DataStatus.LIVE, TelemetryData().dataStatus)
    }

    /**
     * A frame cut short to fit the link drops keys, and a flag whose key did
     * not fit reads as clear.  So the frame is judged key by key: a clear
     * flag is the rocket's word only when the flags key came, a set one always.
     */
    @Test
    fun aFrameCutShort_isJudgedKeyByKey() {
        val p = RocketProfile.makeDefault("cam", nowMs = 0)   // cameraType 2 = RunCam
        val log = PreflightItem.auto(PreflightItemKind.LOGGING_ACTIVE)
        val cam = PreflightItem.auto(PreflightItemKind.CAMERA_RECORDING)
        val held = runConfig(verified = listOf(log, cam))
        val wait = PreflightAutoStatus.Waiting("Waiting for telemetry")

        // The flags key did not fit: not logging and not recording are unheard.
        val noFlags = cutShort(connectedCtx(fs = 0, profile = p))
        assertEquals(wait, PreflightChecklist.autoStatus(PreflightItemKind.LOGGING_ACTIVE, noFlags))
        assertEquals(wait, PreflightChecklist.autoStatus(PreflightItemKind.CAMERA_RECORDING, noFlags))
        assertTrue(PreflightChecklist.observe(listOf(log, cam), held, noFlags).isEmpty)
        // The frame itself still counts: its state came.
        assertEquals(
            PreflightAutoStatus.Satisfied,
            PreflightChecklist.autoStatus(PreflightItemKind.CONNECTED, noFlags),
        )

        // The flags key came with both clear: that is the rocket's word.
        val clear = cutShort(connectedCtx(fs = 0, profile = p), flags = true)
            .let { it.copy(telemetry = it.telemetry.copy(sensorHealth = 1)) }
        assertEquals(
            PreflightAutoStatus.Pending("Not logging"),
            PreflightChecklist.autoStatus(PreflightItemKind.LOGGING_ACTIVE, clear),
        )
        assertEquals(
            PreflightAutoStatus.Pending("Not recording"),
            PreflightChecklist.autoStatus(PreflightItemKind.CAMERA_RECORDING, clear),
        )
        assertEquals(
            PreflightObservation(lapsed = listOf(log.id, cam.id)),
            PreflightChecklist.observe(listOf(log, cam), held, clear),
        )

        // A set flag is met on a frame cut short as on a whole one.
        val set = cutShort(connectedCtx(fs = 0x60, profile = p), flags = true)
        assertEquals(
            PreflightObservation(verified = listOf(log.id, cam.id)),
            PreflightChecklist.observe(listOf(log, cam), null, set),
        )
    }

    /**
     * Cut so short that not even the state came: nothing in the frame is
     * judged, whatever the keys that did come say.
     */
    @Test
    fun aFrameCutShortWithoutItsState_isNothingToJudgeBy() {
        val p = pyroSet(1)
        val wait = PreflightAutoStatus.Waiting("Waiting for telemetry")
        val direct = listOf(
            PreflightItemKind.CONNECTED, PreflightItemKind.GNSS_FIX,
            PreflightItemKind.CAMERA_RECORDING, PreflightItemKind.LOGGING_ACTIVE,
            PreflightItemKind.PYRO_CONTINUITY,
        )
        // Every key that came reads good.
        val good = connectedCtx(fs = 0x60, ps = 0x003, sats = 9, lat = 38.0, lon = -77.0, profile = p)
        val noState = cutShort(good, state = null, flags = true, nsat = true)
        for (kind in direct) {
            assertEquals(wait, PreflightChecklist.autoStatus(kind, noState), "$kind")
        }
        assertEquals(
            wait,
            PreflightChecklist.autoStatus(PreflightItemKind.LORA_REGION, noState.copy(isRelay = true)),
        )
        assertTrue(
            PreflightChecklist.observe(direct.map { PreflightItem.auto(it) }, null, noState).isEmpty,
        )

        // The same keys with the state among them: every step is met.
        val withState = cutShort(good, flags = true, nsat = true)
        for (kind in direct) {
            assertEquals(
                PreflightAutoStatus.Satisfied, PreflightChecklist.autoStatus(kind, withState), "$kind",
            )
        }
        assertEquals(
            PreflightAutoStatus.Satisfied,
            PreflightChecklist.autoStatus(PreflightItemKind.LORA_REGION, withState.copy(isRelay = true)),
        )
    }

    /**
     * The satellite count and the position are keys of their own.  A fix is
     * a fix on any frame; on one cut short "no fix" is the rocket's word
     * when the count came and is too low, or came with both halves of the
     * position.
     */
    @Test
    fun gnssFix_onAFrameCutShort_saysNoFixOnlyWithItsOwnKeys() {
        val fix = PreflightItem.auto(PreflightItemKind.GNSS_FIX)
        val held = runConfig(verified = listOf(fix))
        val wait = PreflightAutoStatus.Waiting("Waiting for telemetry")
        fun status(ctx: PreflightAutoContext) =
            PreflightChecklist.autoStatus(PreflightItemKind.GNSS_FIX, ctx)

        assertEquals(
            PreflightAutoStatus.Satisfied,
            status(cutShort(connectedCtx(sats = 9, lat = 38.0, lon = -77.0), nsat = true)),
        )
        // The count came and is too low: the rocket's word, and a held tick comes off.
        val tooFew = cutShort(connectedCtx(sats = 3, lat = 38.0, lon = -77.0), nsat = true)
        assertEquals(PreflightAutoStatus.Pending("No fix (3 sats)"), status(tooFew))
        assertEquals(
            PreflightObservation(lapsed = listOf(fix.id)),
            PreflightChecklist.observe(listOf(fix), held, tooFew),
        )
        // A base station sends no position at all while the count is zero:
        // the count alone is "no fix".
        val none = cutShort(connectedCtx(sats = 0), nsat = true)
        assertEquals(PreflightAutoStatus.Pending("No fix (0 sats)"), status(none))
        assertEquals(
            PreflightObservation(lapsed = listOf(fix.id)),
            PreflightChecklist.observe(listOf(fix), held, none),
        )
        assertEquals(
            PreflightAutoStatus.Pending("No fix (3 sats)"),
            status(cutShort(connectedCtx(sats = 3), nsat = true)),
        )
        // So is a position of (0, 0) that came whole.
        assertEquals(
            PreflightAutoStatus.Pending("No fix (9 sats)"),
            status(cutShort(connectedCtx(sats = 9, lat = 0.0, lon = 0.0), nsat = true)),
        )

        // The count did not fit: its 0 is not "no satellites".
        val noCount = cutShort(connectedCtx(sats = 9, lat = 38.0, lon = -77.0))
        assertEquals(wait, status(noCount))
        assertTrue(PreflightChecklist.observe(listOf(fix), held, noCount).isEmpty)
        // Enough satellites (4 is enough) and no position.
        assertEquals(wait, status(cutShort(connectedCtx(sats = 4), nsat = true)))
        // Half the position did not fit.
        assertEquals(wait, status(cutShort(connectedCtx(sats = 9, lat = 38.0), nsat = true)))
        assertEquals(wait, status(cutShort(connectedCtx(sats = 9, lon = -77.0), nsat = true)))
        // Nor any of it.
        assertEquals(wait, status(cutShort(connectedCtx(sats = 9), nsat = true)))
    }

    /**
     * "Simulated" is one of the flags.  A frame cut short that says INFLIGHT
     * is a liftoff when the flags key came with it, and only then.
     */
    @Test
    fun aFrameCutShort_isAFlightOnlyWithItsFlags() {
        val log = PreflightItem.auto(PreflightItemKind.LOGGING_ACTIVE)
        val held = runConfig(verified = listOf(log))

        val flying = cutShort(connectedCtx(fs = 0x40), state = "INFLIGHT", flags = true)
        assertTrue(PreflightChecklist.showsFlight(flying))
        assertEquals(
            PreflightObservation(launched = true),
            PreflightChecklist.observe(listOf(log), held, flying),
        )
        // The flags came and say simulated: a bench test.
        assertFalse(
            PreflightChecklist.showsFlight(
                cutShort(connectedCtx(fs = 0x140), state = "INFLIGHT", flags = true),
            ),
        )
        // The flags did not fit: simulated or not is unheard.
        val unheard = cutShort(connectedCtx(fs = 0x40), state = "INFLIGHT")
        assertFalse(PreflightChecklist.showsFlight(unheard))
        assertTrue(PreflightChecklist.observe(listOf(log), held, unheard).isEmpty)
    }

    /**
     * A frame in a flight state that cannot say whether the flight is
     * simulated is neither a liftoff nor a pad to judge.  Every step waits,
     * nothing is recorded, and a held tick is not taken off.
     */
    @Test
    fun aFlightStateThatCannotSayIfItIsSimulated_isNothingToJudgeBy() {
        val p = pyroSet(1)
        val wait = PreflightAutoStatus.Waiting("Waiting for telemetry")
        val items = listOf(
            PreflightItemKind.CONNECTED, PreflightItemKind.GNSS_FIX,
            PreflightItemKind.CAMERA_RECORDING, PreflightItemKind.LOGGING_ACTIVE,
            PreflightItemKind.PYRO_CONTINUITY,
        ).map { PreflightItem.auto(it) }
        val fix = items[1]
        val held = runConfig(verified = items)
        // The count and the position came and say "no fix"; the pyro status
        // came with channel 1 good; the flags did not.
        val keys = connectedCtx(fs = 0, ps = 0x002, sats = 2, lat = 38.0, lon = -77.0, profile = p)

        for (state in listOf("INFLIGHT", "LANDED")) {
            val frame = cutShort(keys, state = state, nsat = true)
            assertFalse(PreflightChecklist.showsFlight(frame), state)
            for (item in items) {
                assertEquals(wait, PreflightChecklist.autoStatus(item.kind, frame), "${item.kind} $state")
            }
            // An empty run gets no tick, a full one loses none.
            assertTrue(PreflightChecklist.observe(items, null, frame).isEmpty, state)
            assertTrue(PreflightChecklist.observe(items, held, frame).isEmpty, state)
            assertEquals(
                PreflightAutoState.Held(t0, "Waiting for telemetry"),
                PreflightChecklist.autoState(fix, frame, held),
                state,
            )
        }

        // The same keys from a rocket on the pad are judged as they read:
        // connected and continuity good, and no fix.
        val pad = cutShort(keys, state = "READY", nsat = true)
        assertEquals(
            PreflightObservation(verified = listOf(items[0].id, items[4].id)),
            PreflightChecklist.observe(items, null, pad),
        )
        assertEquals(
            PreflightObservation(lapsed = listOf(fix.id)),
            PreflightChecklist.observe(items, held, pad),
        )
    }

    /**
     * A base station on firmware from before 2026-12-17 marks every relayed
     * frame of a rocket with a fix as cut short, with every vital key in it.
     * Read as nothing to judge by, no step would tick through it and no
     * flight would freeze the list.
     */
    @Test
    fun anOlderBaseStation_marksEveryFrameCutShort_andTheListStillRuns() {
        fun relayed(state: String, fs: Int) = PreflightAutoContext(
            isConnected = true,
            hasTelemetry = true,
            isRelay = true,
            telemetry = assertNotNull(
                TelemetryData.decode(
                    """{"rid":1,"run":"Alpha","st":"$state","fs":$fs,"nsat":9,""" +
                        """"lat":38.0,"lon":-77.0,"h":1,"tr":1}""",
                ),
            ),
        )
        val here = PreflightItem.auto(PreflightItemKind.CONNECTED)
        val fix = PreflightItem.auto(PreflightItemKind.GNSS_FIX)
        val log = PreflightItem.auto(PreflightItemKind.LOGGING_ACTIVE)
        val items = listOf(here, fix, log)

        val pad = relayed("READY", fs = 0x40)
        assertTrue(pad.telemetry.tier1Trimmed)
        assertEquals(
            PreflightObservation(verified = items.map { it.id }),
            PreflightChecklist.observe(items, null, pad),
        )
        assertTrue(PreflightChecklist.progress(items, null, pad).isComplete)

        // Logging stops: the flags key came, so its tick comes off, and only its.
        val held = runConfig(verified = items)
        val stopped = relayed("READY", fs = 0)
        assertEquals(
            PreflightObservation(lapsed = listOf(log.id)),
            PreflightChecklist.observe(items, held, stopped),
        )
        assertEquals(
            PreflightAutoState.Lapsed(t0, "Not logging"),
            PreflightChecklist.autoState(log, stopped, held),
        )

        // And liftoff freezes the list.
        val flying = relayed("INFLIGHT", fs = 0x41)
        assertTrue(PreflightChecklist.showsFlight(flying))
        assertEquals(
            PreflightObservation(launched = true),
            PreflightChecklist.observe(items, held, flying),
        )
    }

    /**
     * A base station that has heard only the short kind of LoRa frame sends
     * zeros for the rest: not logging, no satellites, not simulated.
     */
    @Test
    fun whatABaseStationHasNotHeardYet_isNotTheRocketsWord() {
        val log = PreflightItem.auto(PreflightItemKind.LOGGING_ACTIVE)
        val fix = PreflightItem.auto(PreflightItemKind.GNSS_FIX)
        val held = runConfig(verified = listOf(log, fix))
        val wait = PreflightAutoStatus.Waiting("Waiting for telemetry")
        val half = connectedCtx(fs = 0, isRelay = true)       // health word 0
        assertEquals(wait, PreflightChecklist.autoStatus(PreflightItemKind.LOGGING_ACTIVE, half))
        assertEquals(wait, PreflightChecklist.autoStatus(PreflightItemKind.GNSS_FIX, half))
        assertTrue(PreflightChecklist.observe(listOf(log, fix), held, half).isEmpty)
        // An in-flight state in it is no liftoff: simulated or not is unheard.
        assertFalse(
            PreflightChecklist.showsFlight(half.copy(telemetry = half.telemetry.copy(state = "INFLIGHT"))),
        )
        // A set flag is the rocket's word even then.
        assertEquals(
            PreflightAutoStatus.Satisfied,
            PreflightChecklist.autoStatus(
                PreflightItemKind.LOGGING_ACTIVE, connectedCtx(fs = 0x40, isRelay = true),
            ),
        )
        // The fuller frame in: zeros now mean what they say.
        val whole = half.copy(telemetry = half.telemetry.copy(sensorHealth = 1))
        assertEquals(
            PreflightAutoStatus.Pending("Not logging"),
            PreflightChecklist.autoStatus(PreflightItemKind.LOGGING_ACTIVE, whole),
        )
        assertEquals(
            PreflightObservation(lapsed = listOf(log.id)),
            PreflightChecklist.observe(listOf(log), held, whole),
        )
        assertTrue(
            PreflightChecklist.showsFlight(whole.copy(telemetry = whole.telemetry.copy(state = "INFLIGHT"))),
        )
        // A direct link has no such window.
        assertEquals(
            PreflightAutoStatus.Pending("Not logging"),
            PreflightChecklist.autoStatus(PreflightItemKind.LOGGING_ACTIVE, connectedCtx(fs = 0)),
        )
    }

    /**
     * The state and the launch flag ride the short LoRa frame, "simulated"
     * does not.  So a half-heard frame in a flight state is no liftoff, and
     * no pad to judge either: the camera stops at landing, and its clear
     * bit there is not the rocket reporting the step bad on the pad.
     */
    @Test
    fun aHalfHeardFlightState_isNeitherALiftoffNorAPadToJudge() {
        val p = RocketProfile.makeDefault("cam", nowMs = 0)   // cameraType 2 = RunCam
        val here = PreflightItem.auto(PreflightItemKind.CONNECTED)
        val region = PreflightItem.auto(PreflightItemKind.LORA_REGION)
        val cam = PreflightItem.auto(PreflightItemKind.CAMERA_RECORDING)
        val log = PreflightItem.auto(PreflightItemKind.LOGGING_ACTIVE)
        val fix = PreflightItem.auto(PreflightItemKind.GNSS_FIX)
        val items = listOf(here, region, cam, log, fix)
        val held = runConfig(verified = listOf(cam))
        val wait = PreflightAutoStatus.Waiting("Waiting for telemetry")
        // Health word 0, camera bit clear.
        fun half(state: String, fs: Int = 0): PreflightAutoContext {
            val ctx = connectedCtx(fs = fs, isRelay = true, profile = p)
            return ctx.copy(telemetry = ctx.telemetry.copy(state = state))
        }

        for (flight in listOf(half("INFLIGHT"), half("LANDED"), half("READY", fs = 0x01))) {
            val what = "${flight.telemetry.state} fs ${flight.telemetry.flightStatusBits}"
            assertTrue(PreflightChecklist.relayHalfHeard(flight), what)
            assertFalse(PreflightChecklist.showsFlight(flight), what)
            for (item in items) {
                assertEquals(wait, PreflightChecklist.autoStatus(item.kind, flight), "${item.kind} $what")
            }
            // An empty run: "connected" and "LoRa region set" are not ticked.
            assertTrue(PreflightChecklist.observe(items, null, flight).isEmpty, what)
            // A run holding the camera's tick keeps it.
            assertTrue(PreflightChecklist.observe(items, held, flight).isEmpty, what)
            assertEquals(
                PreflightAutoState.Held(t0, "Waiting for telemetry"),
                PreflightChecklist.autoState(cam, flight, held),
                what,
            )
        }

        // On the pad the same half-heard frame is judged by what rides it.
        assertEquals(
            PreflightObservation(verified = listOf(here.id, region.id), lapsed = listOf(cam.id)),
            PreflightChecklist.observe(items, held, half("READY")),
        )
    }

    /**
     * Flight computer switched off for the carry to the pad, out computer
     * still connected: its frame says OFF with every flag clear.  That is the
     * rocket saying nothing, not saying no.
     */
    @Test
    fun aRocketSwitchedOff_takesNothingOff() {
        val log = PreflightItem.auto(PreflightItemKind.LOGGING_ACTIVE)
        val here = PreflightItem.auto(PreflightItemKind.CONNECTED)
        val on = connectedCtx(fs = 0)
        val off = on.copy(telemetry = on.telemetry.copy(state = "OFF"))
        val why = "Rocket power is off"
        assertEquals(
            PreflightAutoStatus.Waiting(why),
            PreflightChecklist.autoStatus(PreflightItemKind.LOGGING_ACTIVE, off),
        )
        // "Powered on & connected" is not met by an out computer alone.
        assertEquals(
            PreflightAutoStatus.Waiting(why),
            PreflightChecklist.autoStatus(PreflightItemKind.CONNECTED, off),
        )
        val held = runConfig(verified = listOf(log, here))
        assertTrue(PreflightChecklist.observe(listOf(log, here), held, off).isEmpty)
        assertEquals(PreflightAutoState.Held(t0, why), PreflightChecklist.autoState(log, off, held))
        assertTrue(PreflightChecklist.observe(listOf(log, here), null, off).isEmpty)
        // Switched back on and not logging: that is the rocket's word.
        assertEquals(
            PreflightObservation(lapsed = listOf(log.id)),
            PreflightChecklist.observe(listOf(log), held, on),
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
     * Waiting brings no fix from a module that does not answer, or that the
     * flight computer left out: the row says so.  One that answers reads as
     * before.  iOS twin: testGnssFixRowSaysWhyNoneWillCome.
     */
    @Test
    fun gnssFix_rowSaysWhyNoneWillCome() {
        for ((code, text) in listOf(
            1 to TelemetryData.NoGnssReason.NO_ANSWER.text, 2 to "No fix (0 sats)",
            3 to TelemetryData.NoGnssReason.LEFT_OUT.text,
        )) {
            val ctx = connectedCtx(lat = 0.0, lon = 0.0).let {
                it.copy(
                    telemetry = it.telemetry.copy(
                        numSats = 0, sensorHealth = it.telemetry.sensorHealth or (3 shl 22),
                        flightStatusBits = it.telemetry.flightStatusBits or (code shl 11),
                    ),
                )
            }
            assertEquals(PreflightAutoStatus.Pending(text), PreflightChecklist.autoStatus(PreflightItemKind.GNSS_FIX, ctx))
        }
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
            PreflightAutoStatus.Waiting("Board settings not read yet"),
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

    /** The log starts by itself at launch: on the pad the step asks for room. */
    @Test
    fun theFlightLogIsReadyOnThePad_whenThereIsRoomForIt() {
        fun step(state: String, fs: Int, storage: Int = 1) = PreflightChecklist.autoStatus(
            PreflightItemKind.LOGGING_ACTIVE,
            connectedCtx(fs = fs).let {
                it.copy(telemetry = it.telemetry.copy(state = state, sensorHealth = 1 + (storage shl 20)))
            },
        )
        val broken = PreflightAutoStatus.Pending("Log storage full or not working")
        assertEquals(PreflightAutoStatus.Satisfied, step("PRELAUNCH", 0x10))
        assertEquals(PreflightAutoStatus.Pending("Log storage low"), step("PRELAUNCH", 0x10, storage = 2))
        assertEquals(broken, step("PRELAUNCH", 0x10, storage = 3))
        // Recording by hand: low is no matter, not working still is.
        assertEquals(PreflightAutoStatus.Satisfied, step("PRELAUNCH", 0x50, storage = 2))
        assertEquals(broken, step("PRELAUNCH", 0x50, storage = 3))
        // The storage did not fit in the frame.
        assertEquals(
            PreflightAutoStatus.Waiting("Waiting for telemetry"),
            PreflightChecklist.autoStatus(
                PreflightItemKind.LOGGING_ACTIVE, cutShort(connectedCtx(fs = 0x10), flags = true),
            ),
        )
        // Past the launch it has to run, but not in a simulated flight.
        assertEquals(PreflightAutoStatus.Pending("Not logging"), step("INFLIGHT", 1))
        assertEquals(PreflightAutoStatus.Satisfied, step("INFLIGHT", 0x101))
    }

    /**
     * On USB power alone the hardware shows continuity on every channel, wired
     * or not.  So closed channels tick only on the flight battery, on either
     * link; no reading is no battery.  A tick earned on the battery stays when
     * the board goes back on USB, and an open channel is real on either.
     */
    @Test
    fun pyroContinuity_needsTheFlightBattery() {
        val cont = PreflightItem.auto(PreflightItemKind.PYRO_CONTINUITY)
        val held = runConfig(verified = listOf(cont))
        val needs = "Needs the flight battery (7.0 V or more)"
        for (isRelay in listOf(false, true)) {
            fun look(volts: Float?, open: Boolean = false): PreflightAutoContext {
                val ctx = connectedCtx(ps = 0x002, isRelay = isRelay, profile = pyroSet(1))
                return ctx.copy(
                    telemetry = ctx.telemetry.copy(sensorHealth = (if (open) 3 else 1) shl 24, voltage = volts),
                )
            }
            for (volts in listOf(null, 0f, 5.2f, 6.9f)) {
                val ctx = look(volts)
                assertEquals(
                    PreflightAutoStatus.Waiting(needs),
                    PreflightChecklist.autoStatus(PreflightItemKind.PYRO_CONTINUITY, ctx), "$volts",
                )
                assertTrue(PreflightChecklist.observe(listOf(cont), null, ctx).isEmpty, "$volts")
                assertTrue(PreflightChecklist.observe(listOf(cont), held, ctx).isEmpty, "$volts")
                assertEquals(PreflightAutoState.Held(t0, needs), PreflightChecklist.autoState(cont, ctx, held))
            }
            // 12.3: a Beetle's pack that is too high is a battery all the same.
            for (volts in listOf(7.0f, 8.4f, 12.3f)) {
                assertEquals(
                    PreflightObservation(verified = listOf(cont.id)),
                    PreflightChecklist.observe(listOf(cont), null, look(volts)), "$volts",
                )
            }
            // A LiFePO4 pack rests at about 6.6 V.
            fun lifepo4(volts: Float): PreflightAutoStatus? = look(volts).let {
                PreflightChecklist.autoStatus(
                    PreflightItemKind.PYRO_CONTINUITY, it.copy(telemetry = it.telemetry.copy(batteryTypeCode = 1)),
                )
            }
            assertEquals(PreflightAutoStatus.Satisfied, lifepo4(6.6f))
            assertEquals(PreflightAutoStatus.Waiting("Needs the flight battery (6.4 V or more)"), lifepo4(5.2f))
            // Cut short to fit the link, with the voltage left out: not heard.
            // One that came is the board's word on any frame.
            fun cut(volts: Float?) =
                PreflightChecklist.autoStatus(PreflightItemKind.PYRO_CONTINUITY, cutShort(look(volts), flags = true))
            assertEquals(PreflightAutoStatus.Waiting("Waiting for telemetry"), cut(null))
            assertEquals(PreflightAutoStatus.Waiting(needs), cut(5.2f))
            assertEquals(PreflightAutoStatus.Satisfied, cut(7.9f))
            assertEquals(
                PreflightAutoStatus.Pending("Ch 1 open"),
                PreflightChecklist.autoStatus(PreflightItemKind.PYRO_CONTINUITY, look(5.2f, open = true)),
            )
            assertEquals(
                PreflightObservation(lapsed = listOf(cont.id)),
                PreflightChecklist.observe(listOf(cont), held, look(5.2f, open = true)),
            )
        }
    }

    @Test
    fun pyroContinuity_checksOnlyEnabledChannels() {
        val p = pyroSet(1, 3)
        // ch1 cont (0x002) + ch3 cont (0x020); ch2/4 open but disabled.
        assertEquals(
            PreflightAutoStatus.Satisfied,
            PreflightChecklist.autoStatus(
                PreflightItemKind.PYRO_CONTINUITY,
                connectedCtx(ps = 0x002 or 0x020, profile = p),
            ),
        )
        // ch3's bit clear: nobody has measured it, which is not an open
        // circuit.  The pyro cards read it the same way.
        assertEquals(
            PreflightAutoStatus.Waiting("Ch 3 not read"),
            PreflightChecklist.autoStatus(
                PreflightItemKind.PYRO_CONTINUITY, connectedCtx(ps = 0x002, profile = p),
            ),
        )
        // A measured open is the rocket's word, whatever the old bit says:
        // ch1 good (1 shl 24), ch3 open (3 shl 28).
        val both = connectedCtx(ps = 0x002 or 0x020, profile = p)
        val measured = both.copy(
            telemetry = both.telemetry.copy(sensorHealth = (1 shl 24) or (3 shl 28)),
        )
        assertEquals(
            PreflightAutoStatus.Pending("Ch 3 open"),
            PreflightChecklist.autoStatus(PreflightItemKind.PYRO_CONTINUITY, measured),
        )
    }

    /**
     * The standard flight day: pyro checked at the pad over Bluetooth, then
     * the walk to the flight line and the base station.  LoRa carries no
     * armed bit and no continuity bits, so read as they are they say "not
     * armed" and "open" for a rocket that is neither.
     */
    @Test
    fun pyroSteps_areNotTakenOffByABaseStation() {
        val p = pyroSet(1, 2)
        val cont = PreflightItem.auto(PreflightItemKind.PYRO_CONTINUITY)
        val held = runConfig(verified = listOf(cont))
        fun health(ctx: PreflightAutoContext, word: Int) =
            ctx.copy(telemetry = ctx.telemetry.copy(sensorHealth = word))

        // Half heard: the health word, which carries continuity, has not
        // come yet.  That is not "not read".
        val half = connectedCtx(fs = 0x40, isRelay = true, profile = p)
        assertEquals(
            PreflightAutoStatus.Waiting("Waiting for telemetry"),
            PreflightChecklist.autoStatus(PreflightItemKind.PYRO_CONTINUITY, half),
        )
        assertTrue(PreflightChecklist.observe(listOf(cont), held, half).isEmpty)
        assertEquals(
            PreflightAutoState.Held(t0, "Waiting for telemetry"),
            PreflightChecklist.autoState(cont, half, held),
        )

        // The health word in, with nothing about pyro in it: nobody has tested.
        val bare = health(half, 1)
        assertEquals(
            PreflightAutoStatus.Waiting("Ch 1, 2 not read"),
            PreflightChecklist.autoStatus(PreflightItemKind.PYRO_CONTINUITY, bare),
        )
        assertTrue(PreflightChecklist.observe(listOf(cont), held, bare).isEmpty)
        assertEquals(
            PreflightAutoState.Held(t0, "Ch 1, 2 not read"),
            PreflightChecklist.autoState(cont, bare, held),
        )

        // Continuity does ride LoRa, in the health word: both measured good.
        assertEquals(
            PreflightAutoStatus.Satisfied,
            PreflightChecklist.autoStatus(
                PreflightItemKind.PYRO_CONTINUITY, health(bare, (1 shl 24) or (1 shl 26)),
            ),
        )
        // Channel 2 measured open: that is the rocket's word, and the tick comes off.
        val open = health(bare, (1 shl 24) or (3 shl 26))
        assertEquals(
            PreflightAutoStatus.Pending("Ch 2 open"),
            PreflightChecklist.autoStatus(PreflightItemKind.PYRO_CONTINUITY, open),
        )
        assertEquals(
            PreflightObservation(lapsed = listOf(cont.id)),
            PreflightChecklist.observe(listOf(cont), held, open),
        )
        // Older rocket firmware: only the configured-channel bits (12, 14).
        assertEquals(
            PreflightAutoStatus.Pending("Ch 2 open"),
            PreflightChecklist.autoStatus(
                PreflightItemKind.PYRO_CONTINUITY, health(bare, (1 shl 12) or (3 shl 14)),
            ),
        )
    }

    /**
     * Once the board has said that it has none stored, nothing comes by itself,
     * and the rows say what to do.  It is still a wait: four channels off that
     * nobody chose are not "no pyro channels".
     */
    @Test
    fun pyroSteps_sayWhatToDo_onceTheBoardHasNone() {
        val notSet = PreflightAutoStatus.Waiting("Pyro channels not set. Set them in the rocket's settings.")
        for (kind in listOf(PreflightItemKind.PYRO_CONTINUITY)) {
            val ctx = connectedCtx(profile = RocketProfile.makeDefault("new", nowMs = 0), syncState = SyncState.Synced)
            assertEquals(
                PreflightAutoStatus.Waiting("Pyro settings not known yet"), PreflightChecklist.autoStatus(kind, ctx),
                "$kind: in step, and it has not answered",
            )
            val none = ctx.copy(pyroNotStored = true)
            assertEquals(notSet, PreflightChecklist.autoStatus(kind, none), "$kind")
            // The rocket's own settings have the say once they are set.
            assertEquals(
                PreflightAutoStatus.NotApplicable(NO_CHANNELS),
                PreflightChecklist.autoStatus(kind, none.copy(profile = pyroSet())), "$kind",
            )
        }
    }

    /**
     * A rocket whose pyro settings nobody has set (they are read from its next
     * board) holds the factory's four channels off, which is not a rocket
     * without pyro.  The steps wait, on either link, and that wait says nothing
     * about whether they apply: a record that one did not stands.
     */
    @Test
    fun pyroSteps_waitWhileTheRocketsPyroSettingsAreNotSet() {
        val steps = listOf(PreflightItemKind.PYRO_CONTINUITY).map { PreflightItem.auto(it) }
        val wait = "Pyro settings not known yet"
        val unset = pyroSet().copy(ownedGroups = ConfigGroup.entries.toSet() - ConfigGroup.PYRO)
        // Every bit good, on a frame that counts.
        for (isRelay in listOf(false, true)) {
            fun look(settings: RocketProfile?): PreflightAutoContext {
                val ctx = connectedCtx(ps = 0x003, isRelay = isRelay, profile = settings)
                return ctx.copy(telemetry = ctx.telemetry.copy(sensorHealth = 1 shl 24))
            }
            for (step in steps) {
                val what = "${step.kind} relay $isRelay"
                // A new rocket has none of its settings, and there may be no
                // rocket to ask.  With no frame at all, too.
                for (settings in listOf(unset, RocketProfile.makeDefault("new", nowMs = 0), null)) {
                    for (ctx in listOf(look(settings), look(settings).copy(hasTelemetry = false))) {
                        assertEquals(PreflightAutoStatus.Waiting(wait), PreflightChecklist.autoStatus(step.kind, ctx), what)
                    }
                }
                assertEquals(
                    PreflightAutoState.Pending(wait), PreflightChecklist.autoState(step, look(unset), null), what,
                )
                // Nothing is written, no tick comes off, no record goes.
                val noChannels = runConfig().copy(notApplicable = mapOf(key(step) to NO_CHANNELS))
                val held = runConfig(verified = listOf(step))
                for (config in listOf(null, held, noChannels)) {
                    assertTrue(PreflightChecklist.observe(listOf(step), config, look(unset)).isEmpty, what)
                }
                assertEquals(
                    PreflightAutoState.Held(t0, wait), PreflightChecklist.autoState(step, look(unset), held), what,
                )
                assertEquals(
                    PreflightAutoState.NotApplicable(NO_CHANNELS),
                    PreflightChecklist.autoState(step, look(unset), noChannels), what,
                )
                // Set, with every channel off: the step does not apply.
                assertEquals(
                    PreflightAutoStatus.NotApplicable(NO_CHANNELS),
                    PreflightChecklist.autoStatus(step.kind, look(pyroSet())), what,
                )
                // With no link that is what the row says.
                assertEquals(
                    PreflightAutoStatus.Waiting("Not connected"),
                    PreflightChecklist.autoStatus(step.kind, look(unset).copy(isConnected = false)), what,
                )
            }
            assertEquals(
                PreflightProgress(done = 0, total = 1), PreflightChecklist.progress(steps, null, look(unset)),
            )
        }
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

    // ── A run: ticks held until the operator resets ──────────────────────

    private val t0 = 1_700_000_000_000L

    private fun key(item: PreflightItem) = item.id.toString().uppercase()

    private fun runConfig(
        verified: List<PreflightItem> = emptyList(),
        lapsed: List<PreflightItem> = emptyList(),
        launchedAtMs: Long? = null,
    ) = PreflightRocketConfig(
        profileId = UUID.randomUUID(),
        verified = verified.associate { key(it) to t0 },
        lapsed = lapsed.associate { key(it) to t0 },
        launchedAtMs = launchedAtMs,
        updatedAtMs = 0,
    )

    /** A live frame with the given state, for the liftoff rule. */
    private fun flightCtx(state: String, fs: Int = 0): PreflightAutoContext {
        val ctx = connectedCtx(fs = fs)
        return ctx.copy(telemetry = ctx.telemetry.copy(state = state))
    }

    @Test
    fun run_anAutoStepSeenGoodIsRecordedOnce() {
        val log = PreflightItem.auto(PreflightItemKind.LOGGING_ACTIVE)
        assertEquals(
            PreflightObservation(verified = listOf(log.id)),
            PreflightChecklist.observe(listOf(log), null, connectedCtx(fs = 0x40)),
        )
        // Already held: nothing more to write, frame after frame.
        val held = runConfig(verified = listOf(log))
        assertTrue(PreflightChecklist.observe(listOf(log), held, connectedCtx(fs = 0x40)).isEmpty)
        assertEquals(
            PreflightAutoState.Good(t0),
            PreflightChecklist.autoState(log, connectedCtx(fs = 0x40), held),
        )
    }

    /** The reported "auto reset": a lost link un-ticked every auto step. */
    @Test
    fun run_aLostLinkTakesNothingOff() {
        val log = PreflightItem.auto(PreflightItemKind.LOGGING_ACTIVE)
        val config = runConfig(verified = listOf(log))
        val gone = PreflightAutoContext()   // not connected
        assertEquals(
            PreflightAutoState.Held(t0, "Not connected"),
            PreflightChecklist.autoState(log, gone, config),
        )
        assertTrue(PreflightChecklist.observe(listOf(log), config, gone).isEmpty)
        assertTrue(PreflightChecklist.progress(listOf(log), config, gone).isComplete)
        // Never seen good, the same lost link is just a step not done yet.
        assertEquals(
            PreflightAutoState.Pending("Not connected"),
            PreflightChecklist.autoState(log, gone, null),
        )
    }

    @Test
    fun run_theRocketReportingAStepBadOnThePadTakesItsTickOff() {
        val log = PreflightItem.auto(PreflightItemKind.LOGGING_ACTIVE)
        val held = runConfig(verified = listOf(log))
        val bad = connectedCtx(fs = 0)   // connected, telemetry says not logging
        assertEquals(
            PreflightObservation(lapsed = listOf(log.id)),
            PreflightChecklist.observe(listOf(log), held, bad),
        )
        // The frame before the record is written already shows it.
        assertEquals(
            PreflightAutoState.Lapsed(t0, "Not logging"),
            PreflightChecklist.autoState(log, bad, held),
        )
        val lapsed = runConfig(lapsed = listOf(log))
        assertEquals(
            PreflightAutoState.Lapsed(t0, "Not logging"),
            PreflightChecklist.autoState(log, bad, lapsed),
        )
        assertFalse(PreflightChecklist.progress(listOf(log), lapsed, bad).isComplete)
        // A lapse is not forgotten when the link then drops.  "Not connected"
        // is not what was wrong with the step, so the row does not say it...
        assertEquals(
            PreflightAutoState.Lapsed(t0, PreflightChecklist.NOT_GOOD_WHEN_LAST_SEEN),
            PreflightChecklist.autoState(log, PreflightAutoContext(), lapsed),
        )
        // ...and good again is recorded afresh.
        assertEquals(
            PreflightObservation(verified = listOf(log.id)),
            PreflightChecklist.observe(listOf(log), lapsed, connectedCtx(fs = 0x40)),
        )
    }

    /**
     * Camera and logging stop at landing; that is the flight ending, not the
     * checklist coming undone.
     */
    @Test
    fun run_fromLiftoffTheListStandsAsItStood() {
        val log = PreflightItem.auto(PreflightItemKind.LOGGING_ACTIVE)
        val cam = PreflightItem.auto(PreflightItemKind.CAMERA_RECORDING)
        val fix = PreflightItem.auto(PreflightItemKind.GNSS_FIX)
        val items = listOf(log, cam, fix)
        val onPad = runConfig(verified = listOf(log), lapsed = listOf(cam))

        // First sight of flight: liftoff is recorded, and nothing else.
        val landed = flightCtx("LANDED")
        assertEquals(
            PreflightObservation(launched = true),
            PreflightChecklist.observe(items, onPad, landed),
        )
        // Shown frozen at once, before the stamp is written.
        assertEquals(
            PreflightAutoState.Held(t0, null),
            PreflightChecklist.autoState(log, landed, onPad),
        )

        val flown = onPad.copy(launchedAtMs = t0)
        assertTrue(PreflightChecklist.observe(items, flown, landed).isEmpty)
        assertEquals(
            PreflightAutoState.Held(t0, null),
            PreflightChecklist.autoState(log, landed, flown),
        )
        assertEquals(
            PreflightAutoState.Lapsed(t0, PreflightChecklist.NOT_GOOD_AT_LIFTOFF),
            PreflightChecklist.autoState(cam, landed, flown),
        )
        assertEquals(
            PreflightAutoState.Pending(PreflightChecklist.NOT_SEEN_BEFORE_LIFTOFF),
            PreflightChecklist.autoState(fix, landed, flown),
        )

        // Restarted on the bench that evening, logging off: still frozen, and
        // a fix it gets now is not written into the flown run.
        val later = connectedCtx(fs = 0, sats = 9, lat = 38.0, lon = -77.0)
        assertTrue(PreflightChecklist.observe(items, flown, later).isEmpty)
        assertEquals(
            PreflightAutoState.Held(t0, null),
            PreflightChecklist.autoState(log, later, flown),
        )
        assertEquals(
            PreflightAutoState.Pending(PreflightChecklist.NOT_SEEN_BEFORE_LIFTOFF),
            PreflightChecklist.autoState(fix, later, flown),
        )
    }

    /**
     * Reset pressed in the recovery field: the rocket says LANDED until it is
     * restarted, and that must not freeze the next flight's list.
     */
    @Test
    fun run_aResetRunIsNotFrozenByTheLastFlightStillOnTheAir() {
        val log = PreflightItem.auto(PreflightItemKind.LOGGING_ACTIVE)
        val landed = flightCtx("LANDED", fs = 0x40)
        assertTrue(PreflightChecklist.observe(listOf(log), null, landed).isEmpty)
        assertTrue(PreflightChecklist.observe(listOf(log), runConfig(), landed).isEmpty)
        assertEquals(
            PreflightAutoState.Pending(PreflightChecklist.STILL_REPORTS_LAST_FLIGHT),
            PreflightChecklist.autoState(log, landed, null),
        )
    }

    /**
     * The same reset, then a direct connection to the landed rocket.  Its
     * settings answer before its first frame, so "Board settings confirmed"
     * and "LoRa region set" read good with no frame in hand.  Written down
     * then, the LANDED frame that follows would freeze the new run.  A tick
     * is written only with a live frame that is no flight.
     */
    @Test
    fun run_aResetRunIsNotFrozenByStepsReadFromTheSettings() {
        val sync = PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED)
        val region = PreflightItem.auto(PreflightItemKind.LORA_REGION)
        val items = listOf(sync, region)
        fun look(ctx: PreflightAutoContext) = ctx.copy(
            syncState = ActiveRocketSyncer.SyncState.Synced,
            rocketConfigRead = true,
            loraRegion = 1,
        )
        // Connected, settings read and synced, no telemetry yet: both show
        // their live answer, and nothing is written.
        val gap = look(PreflightAutoContext(isConnected = true, hasTelemetry = false))
        assertEquals(
            PreflightAutoStatus.Satisfied,
            PreflightChecklist.autoStatus(PreflightItemKind.SETTINGS_SYNCED, gap),
        )
        assertEquals(
            PreflightAutoStatus.Satisfied,
            PreflightChecklist.autoStatus(PreflightItemKind.LORA_REGION, gap),
        )
        assertTrue(PreflightChecklist.observe(items, null, gap).isEmpty)
        assertEquals(PreflightAutoState.Good(null), PreflightChecklist.autoState(sync, gap, null))

        // The first frame says LANDED: no liftoff, and the rows wait.
        val landed = look(flightCtx("LANDED", fs = 0x40))
        assertTrue(PreflightChecklist.showsFlight(landed))
        assertTrue(PreflightChecklist.observe(items, runConfig(), landed).isEmpty)
        assertEquals(
            PreflightAutoState.Pending(PreflightChecklist.STILL_REPORTS_LAST_FLIGHT),
            PreflightChecklist.autoState(sync, landed, runConfig()),
        )

        // Telemetry gone quiet (a file download): that frame is no word either.
        val quiet = landed.copy(
            telemetry = landed.telemetry.copy(dataStatus = TelemetryData.DataStatus.STALE),
        )
        assertFalse(PreflightChecklist.showsFlight(quiet))
        assertTrue(PreflightChecklist.observe(items, runConfig(), quiet).isEmpty)

        // On the pad, or with the rocket's power off, both are written down.
        val pad = look(flightCtx("READY"))
        assertEquals(
            PreflightObservation(verified = listOf(sync.id, region.id)),
            PreflightChecklist.observe(items, null, pad),
        )
        assertEquals(
            PreflightObservation(verified = listOf(sync.id, region.id)),
            PreflightChecklist.observe(items, null, look(flightCtx("OFF"))),
        )

        // A live frame that is no pad writes nothing either: a flight state
        // that cannot say whether it is simulated, a frame cut short without
        // its state, and a power-off frame gone stale.
        val unsure = cutShort(look(flightCtx("LANDED")), state = "LANDED")
        assertFalse(PreflightChecklist.showsFlight(unsure))
        val off = look(flightCtx("OFF"))
        val staleOff = off.copy(
            telemetry = off.telemetry.copy(dataStatus = TelemetryData.DataStatus.STALE),
        )
        for (ctx in listOf(unsure, cutShort(look(connectedCtx(fs = 0x40)), state = null, flags = true), staleOff)) {
            assertEquals(
                PreflightAutoStatus.Satisfied,
                PreflightChecklist.autoStatus(PreflightItemKind.SETTINGS_SYNCED, ctx),
            )
            assertTrue(PreflightChecklist.observe(items, null, ctx).isEmpty)
        }

        // A tick comes off at once, frame or no frame: it can only happen to
        // a tick the run holds, and a failed send that waited for a frame was
        // lost when the link dropped first.
        val held = runConfig(verified = listOf(sync))
        val failed = ActiveRocketSyncer.SyncState.Failed("no answer")
        val failedGap = gap.copy(syncState = failed)
        val why = assertIs<PreflightAutoStatus.Pending>(
            PreflightChecklist.autoStatus(PreflightItemKind.SETTINGS_SYNCED, failedGap),
        ).reason
        assertEquals(
            PreflightObservation(lapsed = listOf(sync.id)),
            PreflightChecklist.observe(listOf(sync), held, failedGap),
        )
        assertEquals(
            PreflightAutoState.Lapsed(t0, why),
            PreflightChecklist.autoState(sync, failedGap, held),
        )
        // Written, it stands with the link gone.
        val takenOff = runConfig(lapsed = listOf(sync))
        assertEquals(
            PreflightAutoState.Lapsed(t0, PreflightChecklist.NOT_GOOD_WHEN_LAST_SEEN),
            PreflightChecklist.autoState(sync, PreflightAutoContext(), takenOff),
        )
        // Putting it back needs the frame, like any tick.  The step was off
        // at liftoff; on the reconnect beside the landed rocket it reads good
        // before the first frame.  Put back then, the LANDED frame would
        // freeze the list with it "Verified".
        assertEquals(
            PreflightAutoStatus.Satisfied,
            PreflightChecklist.autoStatus(PreflightItemKind.SETTINGS_SYNCED, gap),
        )
        assertTrue(PreflightChecklist.observe(listOf(sync), takenOff, gap).isEmpty)
        // Meanwhile the row shows the live answer: good, with no time yet.
        assertEquals(PreflightAutoState.Good(null), PreflightChecklist.autoState(sync, gap, takenOff))
        assertEquals(
            PreflightObservation(launched = true),
            PreflightChecklist.observe(listOf(sync), takenOff, landed),
        )
        assertEquals(
            PreflightAutoState.Lapsed(t0, PreflightChecklist.NOT_GOOD_AT_LIFTOFF),
            PreflightChecklist.autoState(sync, landed, takenOff.copy(launchedAtMs = t0 + 1)),
        )
        // On the pad it goes back on with the next frame.
        assertEquals(
            PreflightObservation(verified = listOf(sync.id)),
            PreflightChecklist.observe(listOf(sync), takenOff, pad),
        )

        // The LoRa region step, the other one read from the settings, goes
        // by the same rules: off without a frame, back on only with one.
        val noRegion = gap.copy(loraRegion = LoraRegion.NONE)
        assertEquals(
            PreflightObservation(lapsed = listOf(region.id)),
            PreflightChecklist.observe(listOf(region), runConfig(verified = listOf(region)), noRegion),
        )
        val regionOff = runConfig(lapsed = listOf(region))
        assertTrue(PreflightChecklist.observe(listOf(region), regionOff, gap).isEmpty)
        assertEquals(
            PreflightObservation(verified = listOf(region.id)),
            PreflightChecklist.observe(listOf(region), regionOff, pad),
        )

        // A list whose only tick is a settings step is still flown at liftoff.
        assertEquals(
            PreflightObservation(launched = true),
            PreflightChecklist.observe(items, held, landed),
        )
    }

    /**
     * The same reset, heard through a base station.  While the rocket is
     * silent it replays the last LANDED frame: that must not put ticks on the
     * new run, or the next live LANDED frame would freeze it again.
     */
    @Test
    fun run_aResetRunIsNotFrozenByAReplayOfTheLastFlight() {
        val log = PreflightItem.auto(PreflightItemKind.LOGGING_ACTIVE)
        val items = listOf(
            log,
            PreflightItem.auto(PreflightItemKind.CONNECTED),
            PreflightItem.auto(PreflightItemKind.GNSS_FIX),
            PreflightItem.auto(PreflightItemKind.LORA_REGION),
        )
        val heard = connectedCtx(fs = 0x40, sats = 9, lat = 38.0, lon = -77.0, isRelay = true)
        // A whole relayed frame: the health word is in (relayHalfHeard).
        val live = heard.copy(telemetry = heard.telemetry.copy(state = "LANDED", sensorHealth = 1))
        val replay = live.copy(
            telemetry = live.telemetry.copy(dataStatus = TelemetryData.DataStatus.STALE),
        )
        val config = runConfig()
        val seen = PreflightChecklist.observe(items, config, replay)
        assertTrue(seen.isEmpty, "$seen")

        // And what a replay cannot add, the live frame after it does not freeze.
        assertTrue(PreflightChecklist.observe(items, config, live).isEmpty)
        assertEquals(
            PreflightAutoState.Pending(PreflightChecklist.STILL_REPORTS_LAST_FLIGHT),
            PreflightChecklist.autoState(log, live, config),
        )

        // A step that does not apply is known from the settings, not from the
        // pad: holding one is no liftoff to record either.
        val onlyNotApplicable = config.copy(
            notApplicable = mapOf(UUID.randomUUID().toString().uppercase() to NO_CHANNELS),
        )
        assertFalse(PreflightChecklist.observe(items, onlyNotApplicable, live).launched)
    }

    @Test
    fun run_flightIsReadOffLiveRealFramesOnly() {
        assertTrue(PreflightChecklist.showsFlight(flightCtx("INFLIGHT")))
        assertTrue(PreflightChecklist.showsFlight(flightCtx("LANDED")))
        assertTrue(PreflightChecklist.showsFlight(flightCtx("READY", fs = 0x01)))
        assertFalse(PreflightChecklist.showsFlight(flightCtx("READY")))
        assertFalse(PreflightChecklist.showsFlight(flightCtx("PRELAUNCH")))
        // A simulated flight is a bench test, not a flight day.
        assertFalse(PreflightChecklist.showsFlight(flightCtx("INFLIGHT", fs = 0x100)))
        val landed = flightCtx("LANDED")
        assertFalse(
            PreflightChecklist.showsFlight(
                landed.copy(
                    telemetry = landed.telemetry.copy(dataStatus = TelemetryData.DataStatus.STALE),
                ),
            ),
        )
        assertFalse(PreflightChecklist.showsFlight(landed.copy(isConnected = false)))
    }

    /**
     * Settings confirmed over the direct link, then heard through a base
     * station, which cannot check them: the tick stands.
     */
    @Test
    fun run_aStepVerifiedDirectStaysOverARelay() {
        val sync = PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED)
        val relay = connectedCtx(isRelay = true)
        assertEquals(
            PreflightAutoState.Held(t0, PreflightChecklist.NEEDS_DIRECT_LINK),
            PreflightChecklist.autoState(sync, relay, runConfig(verified = listOf(sync))),
        )
        assertEquals(
            PreflightAutoState.NotApplicable(PreflightChecklist.NEEDS_DIRECT_LINK),
            PreflightChecklist.autoState(sync, relay, null),
        )
    }

    /**
     * A send the rocket did not take, then the walk to the flight line and a
     * base station that cannot check settings: the lapse is not hidden.  On
     * the pad the row says the step was not good when last seen, which the
     * base station cannot add to; from liftoff, that it was not good then.
     */
    @Test
    fun run_aLapseStandsOverARelay() {
        val sync = PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED)
        val relay = connectedCtx(isRelay = true)
        val lapsed = runConfig(lapsed = listOf(sync))
        assertEquals(
            PreflightAutoState.Lapsed(t0, PreflightChecklist.NOT_GOOD_WHEN_LAST_SEEN),
            PreflightChecklist.autoState(sync, relay, lapsed),
        )
        assertTrue(PreflightChecklist.observe(listOf(sync), lapsed, relay).isEmpty)
        assertFalse(PreflightChecklist.progress(listOf(sync), lapsed, relay).isComplete)
        val flying = relay.copy(
            telemetry = relay.telemetry.copy(state = "INFLIGHT", sensorHealth = 1),
        )
        assertEquals(
            PreflightAutoState.Lapsed(t0, PreflightChecklist.NOT_GOOD_AT_LIFTOFF),
            PreflightChecklist.autoState(sync, flying, lapsed),
        )
    }

    /**
     * A step that came off says what is wrong while the rocket is saying it.
     * On a look that cannot judge it, the wait's own reason ("Waiting for
     * telemetry") would read as the fault, so the row says only that the
     * step was not good when last seen.
     */
    @Test
    fun run_aLapsedStepOnALookThatCannotJudgeIt_saysNotGoodWhenLastSeen() {
        val log = PreflightItem.auto(PreflightItemKind.LOGGING_ACTIVE)
        val lapsed = runConfig(lapsed = listOf(log))
        val lastSeen = PreflightAutoState.Lapsed(t0, PreflightChecklist.NOT_GOOD_WHEN_LAST_SEEN)
        val notLogging = connectedCtx(fs = 0)

        val looks = mapOf(
            "no link" to PreflightAutoContext(),
            "link up, no frame yet" to PreflightAutoContext(isConnected = true),
            "a frame the base station replays from memory" to notLogging.copy(
                telemetry = notLogging.telemetry.copy(dataStatus = TelemetryData.DataStatus.STALE),
            ),
            "flight computer switched off" to notLogging.copy(telemetry = notLogging.telemetry.copy(state = "OFF")),
            "a base station that has not heard the flag" to connectedCtx(fs = 0, isRelay = true),
        )
        for ((what, look) in looks) {
            assertEquals(lastSeen, PreflightChecklist.autoState(log, look, lapsed), what)
            // None of those looks adds to the record.
            assertTrue(PreflightChecklist.observe(listOf(log), lapsed, look).isEmpty, what)
        }

        // The rocket's own word: the row says what is wrong.
        assertEquals(
            PreflightAutoState.Lapsed(t0, "Not logging"),
            PreflightChecklist.autoState(log, notLogging, lapsed),
        )
        // A step never seen good has no lapse to word: it reads with the wait.
        assertEquals(
            PreflightAutoState.Pending("Not connected"),
            PreflightChecklist.autoState(log, PreflightAutoContext(), null),
        )
    }

    // ── What a board still has to be sent ────────────────────────────────

    /**
     * A rocket's settings can be edited here with nothing connected, and then
     * no board has the edit.  The tick comes off there and then, and that is
     * all that is written down without a link.
     */
    @Test
    fun owedSettings_takeTheTickOffWithNoLink_andNothingElse() {
        val sync = PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED)
        val items = PreflightItemKind.entries.filter { it.isAuto && it != PreflightItemKind.SETTINGS_SYNCED }
            .map { PreflightItem.auto(it) } + sync
        val owed = PreflightAutoContext(owedSettings = OWED)
        val held = runConfig(verified = items)

        assertEquals(PreflightObservation(lapsed = listOf(sync.id)), PreflightChecklist.observe(items, held, owed))
        assertEquals(PreflightAutoState.Lapsed(t0, OWED), PreflightChecklist.autoState(sync, owed, held))
        for (other in items - sync) {
            assertEquals(
                PreflightAutoState.Held(t0, "Not connected"), PreflightChecklist.autoState(other, owed, held), other.title,
            )
        }
        assertEquals(
            PreflightProgress(done = items.size - 1, total = items.size), PreflightChecklist.progress(items, held, owed),
        )

        // Written down, it is written once.
        val lapsed = runConfig(verified = items - sync, lapsed = listOf(sync))
        assertTrue(PreflightChecklist.observe(items, lapsed, owed).isEmpty)
        assertEquals(PreflightAutoState.Lapsed(t0, OWED), PreflightChecklist.autoState(sync, owed, lapsed))

        // With no tick to take off there is nothing to write: not on a new
        // run, nor that a step a base station could not check applies after all.
        assertTrue(PreflightChecklist.observe(items, null, owed).isEmpty)
        assertEquals(PreflightAutoState.Pending(OWED), PreflightChecklist.autoState(sync, owed, null))
        val noLink = PreflightChecklist.NEEDS_DIRECT_LINK
        val notChecked = runConfig().copy(notApplicable = items.associate { key(it) to noLink })
        assertTrue(PreflightChecklist.observe(items, notChecked, owed).isEmpty)
        assertEquals(PreflightAutoState.Pending(OWED), PreflightChecklist.autoState(sync, owed, notChecked))
        // Sent, that record is what the row goes by again.
        assertEquals(
            PreflightAutoState.NotApplicable(noLink),
            PreflightChecklist.autoState(sync, PreflightAutoContext(), notChecked),
        )
    }

    @Test
    fun owedSettings_sayNothingOfAnyOtherStep() {
        val set = pyroSet(1)
        for (ctx in listOf(PreflightAutoContext(), connectedCtx(profile = set), connectedCtx(isRelay = true, profile = set))) {
            for (kind in PreflightItemKind.entries - PreflightItemKind.SETTINGS_SYNCED) {
                assertEquals(
                    PreflightChecklist.autoStatus(kind, ctx),
                    PreflightChecklist.autoStatus(kind, ctx.copy(owedSettings = OWED)), kind.name,
                )
            }
        }
    }

    /** The base station cannot check the settings, but this phone knows what it has not sent. */
    @Test
    fun owedSettings_takeTheTickOffOverABaseStation() {
        val sync = PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED)
        val relay = connectedCtx(isRelay = true)
        val owed = relay.copy(owedSettings = OWED)
        val held = runConfig(verified = listOf(sync))
        assertEquals(
            PreflightObservation(lapsed = listOf(sync.id)), PreflightChecklist.observe(listOf(sync), held, owed),
        )
        assertEquals(PreflightAutoState.Lapsed(t0, OWED), PreflightChecklist.autoState(sync, owed, held))
        assertFalse(PreflightChecklist.progress(listOf(sync), held, owed).isComplete)

        // Never ticked, the step counted as one this link cannot check.  Now
        // it is known not to be met, and that record goes.
        val notChecked = runConfig()
            .copy(notApplicable = mapOf(key(sync) to PreflightChecklist.NEEDS_DIRECT_LINK))
        assertTrue(PreflightChecklist.progress(listOf(sync), notChecked, relay).isComplete)
        assertEquals(PreflightAutoState.Pending(OWED), PreflightChecklist.autoState(sync, owed, notChecked))
        assertEquals(
            PreflightObservation(applicable = listOf(sync.id)),
            PreflightChecklist.observe(listOf(sync), notChecked, owed),
        )
    }

    /**
     * On a direct link too: the state of the board on it may still be
     * "reading", or be that of a rocket's one board while its other one waits.
     * Sent, the tick comes back with the next pad frame.
     */
    @Test
    fun owedSettings_theTickComesBackOnceTheyAreSent() {
        val sync = PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED)
        val held = runConfig(verified = listOf(sync))
        val lapsed = runConfig(lapsed = listOf(sync))
        for (state in listOf(SyncState.Reading, SyncState.Synced)) {
            val owed = connectedCtx(syncState = state).copy(owedSettings = OWED)
            assertEquals(
                PreflightObservation(lapsed = listOf(sync.id)),
                PreflightChecklist.observe(listOf(sync), held, owed), "$state",
            )
            assertEquals(PreflightAutoState.Lapsed(t0, OWED), PreflightChecklist.autoState(sync, owed, held), "$state")
            assertTrue(PreflightChecklist.observe(listOf(sync), lapsed, owed).isEmpty, "$state")
        }

        val sent = connectedCtx(syncState = SyncState.Synced)
        assertEquals(
            PreflightObservation(verified = listOf(sync.id)),
            PreflightChecklist.observe(listOf(sync), lapsed, sent),
        )
        assertEquals(PreflightAutoState.Good(null), PreflightChecklist.autoState(sync, sent, lapsed))
        // With no frame in hand yet the row says so, and nothing is written.
        val gap = sent.copy(hasTelemetry = false)
        assertEquals(PreflightAutoState.Good(null), PreflightChecklist.autoState(sync, gap, lapsed))
        assertTrue(PreflightChecklist.observe(listOf(sync), lapsed, gap).isEmpty)
        // Not by the last board that was owed something leaving the rocket, nor
        // where a base station can't check it: nobody has seen the settings
        // confirmed since.
        for (blind in listOf(PreflightAutoContext(), connectedCtx(isRelay = true))) {
            assertTrue(PreflightChecklist.observe(listOf(sync), lapsed, blind).isEmpty)
            assertEquals(
                PreflightAutoState.Lapsed(t0, PreflightChecklist.NOT_GOOD_WHEN_LAST_SEEN),
                PreflightChecklist.autoState(sync, blind, lapsed),
            )
        }
    }

    /** A flown list stands as it stood: an edit for the next flight is not this one's. */
    @Test
    fun owedSettings_changeNothingOnAFlownRun() {
        val sync = PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED)
        val onPad = runConfig(verified = listOf(sync))
        val flown = onPad.copy(launchedAtMs = t0)
        for (link in listOf(
            PreflightAutoContext(), connectedCtx(syncState = SyncState.Synced),
            connectedCtx(syncState = SyncState.Sending(setOf(ConfigGroup.PYRO))), connectedCtx(isRelay = true),
            flightCtx("LANDED"),
        )) {
            val owed = link.copy(owedSettings = OWED)
            assertTrue(PreflightChecklist.observe(listOf(sync), flown, owed).isEmpty)
            assertEquals(PreflightAutoState.Held(t0, null), PreflightChecklist.autoState(sync, owed, flown))
            assertTrue(PreflightChecklist.progress(listOf(sync), flown, owed).isComplete)
            // Never ticked, it says so and not what it waits for now.
            assertEquals(
                PreflightAutoState.Pending(PreflightChecklist.NOT_SEEN_BEFORE_LIFTOFF),
                PreflightChecklist.autoState(sync, owed, runConfig(launchedAtMs = t0)),
            )
        }
        // Nor by the frame that says the rocket has left the pad.
        val liftoff = flightCtx("INFLIGHT").copy(owedSettings = OWED)
        assertEquals(
            PreflightObservation(launched = true), PreflightChecklist.observe(listOf(sync), onPad, liftoff),
        )
        assertEquals(PreflightAutoState.Held(t0, null), PreflightChecklist.autoState(sync, liftoff, onPad))
    }

    // ── Steps that do not apply ──────────────────────────────────────────

    private fun noPyro() = pyroSet()

    /**
     * A pyro step on a rocket with no channel enabled counted as done at the
     * pad and dropped out of the count on the walk away.
     */
    @Test
    fun notApplicable_stillCountsWithTheLinkGone() {
        val cont = PreflightItem.auto(PreflightItemKind.PYRO_CONTINUITY)
        val pad = connectedCtx(profile = noPyro())
        assertEquals(
            PreflightObservation(notApplicable = mapOf(cont.id to NO_CHANNELS)),
            PreflightChecklist.observe(listOf(cont), null, pad),
        )

        val config = runConfig().copy(notApplicable = mapOf(key(cont) to NO_CHANNELS))
        // Recorded once, not on every frame.
        assertTrue(PreflightChecklist.observe(listOf(cont), config, pad).isEmpty)

        val gone = PreflightAutoContext()
        assertEquals(
            PreflightAutoState.NotApplicable(NO_CHANNELS),
            PreflightChecklist.autoState(cont, gone, config),
        )
        assertTrue(PreflightChecklist.progress(listOf(cont), config, gone).isComplete)
        // Never seen, the app cannot say it does not apply.
        assertEquals(
            PreflightAutoState.Pending("Not connected"),
            PreflightChecklist.autoState(cont, gone, null),
        )
    }

    /**
     * From liftoff a row reads the record alone, so it cannot change with
     * the link: not applicable at the pad is not applicable in the field.
     */
    @Test
    fun notApplicable_aFlownListKeepsIt() {
        val cont = PreflightItem.auto(PreflightItemKind.PYRO_CONTINUITY)
        val log = PreflightItem.auto(PreflightItemKind.LOGGING_ACTIVE)
        val config = runConfig(verified = listOf(log), launchedAtMs = t0)
            .copy(notApplicable = mapOf(key(cont) to NO_CHANNELS))
        for (ctx in listOf(PreflightAutoContext(), flightCtx("LANDED"), connectedCtx(profile = noPyro()))) {
            assertEquals(
                PreflightAutoState.NotApplicable(NO_CHANNELS),
                PreflightChecklist.autoState(cont, ctx, config),
            )
            assertTrue(PreflightChecklist.progress(listOf(cont, log), config, ctx).isComplete)
        }
        // One the pad never saw as not applicable does not become so later.
        assertEquals(
            PreflightAutoState.Pending(PreflightChecklist.NOT_SEEN_BEFORE_LIFTOFF),
            PreflightChecklist.autoState(
                cont, connectedCtx(profile = noPyro()), config.copy(notApplicable = emptyMap()),
            ),
        )
    }

    /**
     * A channel enabled after the step was recorded as not applicable: the
     * record must go, or the step would read done once the link drops.
     */
    @Test
    fun notApplicable_aStepThatAppliesAfterAllLosesItsRecord() {
        val cont = PreflightItem.auto(PreflightItemKind.PYRO_CONTINUITY)
        val config = runConfig().copy(notApplicable = mapOf(key(cont) to NO_CHANNELS))
        val p = noPyro().copy(pyro1Enabled = true)
        assertEquals(
            PreflightObservation(applicable = listOf(cont.id)),
            PreflightChecklist.observe(listOf(cont), config, connectedCtx(ps = 0, profile = p)),
        )
        assertEquals(
            PreflightAutoState.Pending("Ch 1 not read"),
            PreflightChecklist.autoState(cont, connectedCtx(ps = 0, profile = p), config),
        )
        assertEquals(
            PreflightObservation(verified = listOf(cont.id)),
            PreflightChecklist.observe(listOf(cont), config, connectedCtx(ps = 0x002, profile = p)),
        )
    }

    /**
     * The camera stops, and the operator takes it off the rocket to fly
     * without it: the step no longer applies, and that beats the lapse.
     */
    @Test
    fun notApplicable_isNotHeldAgainstTheListAfterALapse() {
        val cam = PreflightItem.auto(PreflightItemKind.CAMERA_RECORDING)
        val p = RocketProfile.makeDefault("cam", nowMs = 0).copy(cameraType = 0)
        val ctx = connectedCtx(fs = 0, profile = p)
        val lapsed = runConfig(lapsed = listOf(cam))
        assertEquals(
            PreflightAutoState.NotApplicable("No camera on this rocket"),
            PreflightChecklist.autoState(cam, ctx, lapsed),
        )
        assertEquals(
            PreflightObservation(notApplicable = mapOf(cam.id to "No camera on this rocket")),
            PreflightChecklist.observe(listOf(cam), lapsed, ctx),
        )
        // A tick it had earned stays, with the reason beside it.
        val held = runConfig(verified = listOf(cam))
        assertEquals(
            PreflightAutoState.Held(t0, "No camera on this rocket"),
            PreflightChecklist.autoState(cam, ctx, held),
        )
        assertTrue(PreflightChecklist.observe(listOf(cam), held, ctx).isEmpty)
    }

    /**
     * Flown through a base station alone: settings cannot be checked, the
     * step counts, and it keeps counting when the base station is out of reach.
     */
    @Test
    fun notApplicable_aStepTheLinkCannotCheckIsKept() {
        val sync = PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED)
        val relay = connectedCtx(isRelay = true)
        val why = PreflightChecklist.NEEDS_DIRECT_LINK
        assertEquals(
            PreflightObservation(notApplicable = mapOf(sync.id to why)),
            PreflightChecklist.observe(listOf(sync), null, relay),
        )
        val config = runConfig().copy(notApplicable = mapOf(key(sync) to why))
        assertTrue(PreflightChecklist.observe(listOf(sync), config, relay).isEmpty)
        assertEquals(
            PreflightAutoState.NotApplicable(why),
            PreflightChecklist.autoState(sync, PreflightAutoContext(), config),
        )
        // A direct link later checks it for real.
        assertEquals(
            PreflightObservation(verified = listOf(sync.id)),
            PreflightChecklist.observe(
                listOf(sync), config, connectedCtx(syncState = ActiveRocketSyncer.SyncState.Synced),
            ),
        )
        assertEquals(
            PreflightObservation(applicable = listOf(sync.id)),
            PreflightChecklist.observe(
                listOf(sync), config,
                connectedCtx(syncState = ActiveRocketSyncer.SyncState.Failed("Pyro 1 not sent")),
            ),
        )
    }

    /**
     * The same record, and then the rocket's board connects itself: this link
     * can check the settings and has not read them yet.  The step is owed,
     * not done, and the record goes.
     */
    @Test
    fun notApplicable_aStepABaseStationCouldNotCheckIsOwedOnADirectLink() {
        val sync = PreflightItem.auto(PreflightItemKind.SETTINGS_SYNCED)
        val why = PreflightChecklist.NEEDS_DIRECT_LINK
        val config = runConfig().copy(notApplicable = mapOf(key(sync) to why))
        for ((state, wait) in unknown) {
            val direct = connectedCtx(syncState = state)
            assertEquals(PreflightAutoState.Pending(wait), PreflightChecklist.autoState(sync, direct, config))
            assertEquals(
                PreflightObservation(applicable = listOf(sync.id)),
                PreflightChecklist.observe(listOf(sync), config, direct), "$state",
            )
            assertFalse(PreflightChecklist.progress(listOf(sync), config, direct).isComplete, "$state")
        }

        // With no link at all nothing says the step applies: the record stands.
        val gone = PreflightAutoContext()
        assertEquals(
            PreflightAutoState.NotApplicable(why),
            PreflightChecklist.autoState(sync, gone, config),
        )
        assertTrue(PreflightChecklist.observe(listOf(sync), config, gone).isEmpty)
        assertTrue(PreflightChecklist.progress(listOf(sync), config, gone).isComplete)
    }

    /**
     * "Pyro continuity good" was recorded as not applying while no channel
     * was enabled.  Channel 1 is enabled since and nobody has tested it:
     * the step waits, and a wait with the link up says it applies now.
     * Left standing, the record would count an untested channel as done.
     */
    @Test
    fun notApplicable_aChannelEnabledSinceIsOwedWhileItWaitsToBeTested() {
        val cont = PreflightItem.auto(PreflightItemKind.PYRO_CONTINUITY)
        val config = runConfig().copy(notApplicable = mapOf(key(cont) to NO_CHANNELS))

        // Still no channel: the record stands, written once.
        val none = connectedCtx(ps = 0, profile = noPyro())
        assertEquals(
            PreflightAutoState.NotApplicable(NO_CHANNELS),
            PreflightChecklist.autoState(cont, none, config),
        )
        assertTrue(PreflightChecklist.observe(listOf(cont), config, none).isEmpty)

        val enabled = connectedCtx(ps = 0, profile = noPyro().copy(pyro1Enabled = true))
        assertEquals(
            PreflightAutoStatus.Waiting("Ch 1 not read"),
            PreflightChecklist.autoStatus(PreflightItemKind.PYRO_CONTINUITY, enabled),
        )
        assertEquals(
            PreflightAutoState.Pending("Ch 1 not read"),
            PreflightChecklist.autoState(cont, enabled, config),
        )
        assertEquals(
            PreflightObservation(applicable = listOf(cont.id)),
            PreflightChecklist.observe(listOf(cont), config, enabled),
        )
        assertFalse(PreflightChecklist.progress(listOf(cont), config, enabled).isComplete)

        // The link gone, the app cannot see the settings: the record stands.
        val gone = PreflightAutoContext()
        assertEquals(
            PreflightAutoState.NotApplicable(NO_CHANNELS),
            PreflightChecklist.autoState(cont, gone, config),
        )
        assertTrue(PreflightChecklist.observe(listOf(cont), config, gone).isEmpty)
        assertTrue(PreflightChecklist.progress(listOf(cont), config, gone).isComplete)
    }

    /**
     * The LoRa region's wait comes before its "does not apply": while the
     * board's settings are still being read, a record that its firmware
     * reports no region stands.
     */
    @Test
    fun notApplicable_theLoraRegionKeepsItsRecordWhileSettingsAreRead() {
        val region = PreflightItem.auto(PreflightItemKind.LORA_REGION)
        val why = "This board's firmware reports no region"
        val config = runConfig().copy(notApplicable = mapOf(key(region) to why))
        val reading = connectedCtx()   // direct link, settings not read yet
        assertEquals(
            PreflightAutoStatus.Waiting("Board settings not read yet"),
            PreflightChecklist.autoStatus(PreflightItemKind.LORA_REGION, reading),
        )
        assertEquals(
            PreflightAutoState.NotApplicable(why),
            PreflightChecklist.autoState(region, reading, config),
        )
        assertTrue(PreflightChecklist.observe(listOf(region), config, reading).isEmpty)
        assertTrue(PreflightChecklist.progress(listOf(region), config, reading).isComplete)

        // Read, with the transmitter off: that is the rocket saying it applies.
        val off = reading.copy(rocketConfigRead = true, loraRegion = LoraRegion.NONE)
        assertEquals(
            PreflightObservation(applicable = listOf(region.id)),
            PreflightChecklist.observe(listOf(region), config, off),
        )
        assertEquals(
            PreflightAutoState.Pending(LoraRegionText.TRANSMITTER_OFF),
            PreflightChecklist.autoState(region, off, config),
        )
    }

    // ── Headings ─────────────────────────────────────────────────────────

    @Test
    fun heading_isNeitherAStepNorAnAutoCheck() {
        assertFalse(PreflightItemKind.HEADING.isAuto)
        assertTrue(PreflightItemKind.HEADING.isHeading)
        assertEquals("heading", PreflightItemKind.HEADING.wire)
        assertNull(PreflightChecklist.autoStatus(PreflightItemKind.HEADING, connectedCtx()))

        val pad = PreflightItem.heading("At the pad")
        val m = manual("igniter")
        // A stray tick on a heading must not count either.
        var config = PreflightRocketConfig(
            profileId = UUID.randomUUID(), checked = mapOf(key(pad) to 1L), updatedAtMs = 0,
        )
        assertEquals(
            PreflightProgress(done = 0, total = 1),
            PreflightChecklist.progress(listOf(pad, m), config, PreflightAutoContext()),
        )
        config = config.copy(checked = config.checked + (key(m) to 2L))
        assertTrue(
            PreflightChecklist.progress(listOf(pad, m), config, PreflightAutoContext()).isComplete,
        )
        // Headings alone are not a checklist.
        assertFalse(
            PreflightChecklist.progress(listOf(pad), null, PreflightAutoContext()).isComplete,
        )
    }

    @Test
    fun sections_splitAtHeadings() {
        val a = manual("a")
        val b = manual("b")
        val c = manual("c")
        val prep = PreflightItem.heading("Prep")
        val pad = PreflightItem.heading("Pad")
        val after = PreflightItem.heading("After")
        assertEquals(
            listOf(
                PreflightSection(null, listOf(a)),
                PreflightSection(prep, listOf(b)),
                PreflightSection(pad, listOf(c)),
                PreflightSection(after, emptyList()),
            ),
            PreflightChecklist.sections(listOf(a, prep, b, pad, c, after)),
        )
        assertEquals(
            listOf(PreflightSection(null, listOf(a, b))),
            PreflightChecklist.sections(listOf(a, b)),
        )
        assertEquals(
            listOf(PreflightSection(prep, listOf(a))),
            PreflightChecklist.sections(listOf(prep, a)),
        )
        assertTrue(PreflightChecklist.sections(emptyList()).isEmpty())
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
            verified = mapOf(UUID.randomUUID().toString().uppercase() to 1_700_000_100_000),
            lapsed = mapOf(UUID.randomUUID().toString().uppercase() to 1_700_000_200_000),
            notApplicable = mapOf(UUID.randomUUID().toString().uppercase() to "No camera on this rocket"),
            launchedAtMs = 1_700_000_300_000,
            updatedAtMs = 1_700_000_123_000,
        )
        val decoded = PreflightCodec.decodeConfig(PreflightCodec.encodeConfig(config), 0)
        assertEquals(config, decoded)
    }

    /**
     * A file written before the run kept the auto steps: nothing recorded,
     * not flown, and the hand ticks intact.  A run not flown writes no
     * launchedAt key (iOS Codable omits a nil).
     */
    @Test
    fun config_fromBeforeTheRunRecordReadsAsNothingRecorded() {
        val id = UUID.randomUUID().toString().uppercase()
        val old = "{\"profileId\":\"$id\",\"assignedIds\":[]," +
            "\"checked\":{\"11111111-2222-3333-4444-555555555555\":700000000}," +
            "\"updatedAt\":700000000}"
        val c = assertNotNull(PreflightCodec.decodeConfig(old, 0))
        assertEquals(1, c.checked.size)
        assertTrue(c.verified.isEmpty())
        assertTrue(c.lapsed.isEmpty())
        assertTrue(c.notApplicable.isEmpty())
        assertNull(c.launchedAtMs)
        assertTrue(c.hasRunState)
        assertEquals((700_000_000L + 978_307_200L) * 1000, c.runStartedAtMs)
        assertFalse(PreflightCodec.encodeConfig(c).contains("launchedAt"))
        // Wrong-typed run keys cost the record, never the file.
        val odd = "{\"profileId\":\"$id\",\"verified\":7,\"lapsed\":\"x\",\"launchedAt\":\"y\"}"
        val o = assertNotNull(PreflightCodec.decodeConfig(odd, 0))
        assertFalse(o.hasRunState)
    }

    /**
     * One reason that is not a string costs that step its record, which the
     * next look at the rocket writes again.  It does not cost the file.
     */
    @Test
    fun config_aMalformedNotApplicableEntryIsSkippedNotFatal() {
        val id = UUID.randomUUID().toString().uppercase()
        val json = "{\"profileId\":\"$id\",\"assignedIds\":[]," +
            "\"checked\":{\"11111111-2222-3333-4444-555555555555\":700000000}," +
            "\"notApplicable\":{\"AAAAAAAA-2222-3333-4444-555555555555\":\"No camera on this rocket\"," +
            "\"BBBBBBBB-2222-3333-4444-555555555555\":7}," +
            "\"updatedAt\":700000000}"
        val c = assertNotNull(PreflightCodec.decodeConfig(json, 0))
        assertEquals(
            mapOf("AAAAAAAA-2222-3333-4444-555555555555" to "No camera on this rocket"),
            c.notApplicable,
        )
        assertEquals(1, c.checked.size)

        val wrong = "{\"profileId\":\"$id\",\"assignedIds\":[],\"notApplicable\":[1,2],\"updatedAt\":700000000}"
        assertEquals(emptyMap(), assertNotNull(PreflightCodec.decodeConfig(wrong, 0)).notApplicable)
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
        store.setChecked(a.id, checked = true, rocketId = onlyChecks)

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
            store.setChecked(a.id, checked = true, rocketId = r)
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
        store.setChecked(a.id, checked = true, rocketId = assigned)
        store.setChecked(a.id, checked = true, rocketId = onlyChecks)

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
        assertEquals(listOf("Wadding", "C", "A", "Rail buttons", "Flight log ready"),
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

    // ── The run: only a reset clears it ──────────────────────────────────

    @Test
    fun run_whatTheAppSawIsKeptAcrossLaunchesUntilReset() {
        val store = makeMigratedStore()
        val log = store.addMasterItem(PreflightItem.auto(PreflightItemKind.LOGGING_ACTIVE))
        val cam = store.addMasterItem(PreflightItem.auto(PreflightItemKind.CAMERA_RECORDING))
        val hand = store.addMasterItem(manualItem("igniter"))
        val rocket = UUID.randomUUID()
        listOf(log, cam, hand).forEach { store.assign(it.id, rocket) }
        fun k(item: PreflightItem) = item.id.toString().uppercase()

        store.setChecked(hand.id, checked = true, rocketId = rocket)
        store.record(PreflightObservation(verified = listOf(log.id, cam.id)), rocket)
        val seenAt = assertNotNull(store.config(rocket)).verified.getValue(k(log))
        // The rocket then reports the camera stopped: its tick becomes a
        // lapse that keeps when it had been good.
        store.record(PreflightObservation(lapsed = listOf(cam.id)), rocket)
        store.record(PreflightObservation(launched = true), rocket)

        val reloaded = assertNotNull(makeStore().config(rocket))
        assertEquals(mapOf(k(log) to seenAt), reloaded.verified)
        assertEquals(mapOf(k(cam) to seenAt), reloaded.lapsed)
        val launchedAt = assertNotNull(reloaded.launchedAtMs)
        assertTrue(makeStore().hasRunState(rocket))

        // Liftoff is stamped once; a later sighting does not move it.
        store.record(PreflightObservation(launched = true), rocket)
        assertEquals(launchedAt, store.config(rocket)?.launchedAtMs)

        // Good again clears the lapse and takes the new time.
        store.record(PreflightObservation(verified = listOf(cam.id)), rocket)
        assertEquals(emptyMap(), store.config(rocket)?.lapsed)
        assertTrue(assertNotNull(store.config(rocket)).verified.getValue(k(cam)) > seenAt)

        store.resetRun(rocket)
        val cleared = assertNotNull(makeStore().config(rocket))
        assertFalse(cleared.hasRunState)
        assertNull(cleared.launchedAtMs)
        assertFalse(makeStore().hasRunState(rocket))
        assertEquals(listOf(log.id, cam.id, hand.id), cleared.assignedIds, "a reset leaves the list alone")
    }

    /**
     * What does not apply is part of the run: kept with its reason, never
     * beside a tick or a lapse for the same step, and gone at a reset.
     */
    @Test
    fun run_whatDoesNotApplyIsKeptUntilTheRocketSaysOtherwiseOrAReset() {
        val store = makeMigratedStore()
        val armed = store.addMasterItem(PreflightItem.auto(PreflightItemKind.PYRO_CONTINUITY))
        val cam = store.addMasterItem(PreflightItem.auto(PreflightItemKind.CAMERA_RECORDING))
        val log = store.addMasterItem(PreflightItem.auto(PreflightItemKind.LOGGING_ACTIVE))
        val rocket = UUID.randomUUID()
        listOf(armed, cam, log).forEach { store.assign(it.id, rocket) }
        fun k(item: PreflightItem) = item.id.toString().uppercase()
        fun config() = assertNotNull(store.config(rocket))

        store.record(PreflightObservation(notApplicable = mapOf(armed.id to NO_CHANNELS)), rocket)
        assertEquals(mapOf(k(armed) to NO_CHANNELS), makeStore().config(rocket)?.notApplicable)
        // Not a tick, but it counts as done: Reset has to be able to clear it.
        assertTrue(store.hasRunState(rocket))

        // A step that lapsed and then stops applying loses the lapse.
        store.record(PreflightObservation(verified = listOf(cam.id)), rocket)
        store.record(PreflightObservation(lapsed = listOf(cam.id)), rocket)
        store.record(
            PreflightObservation(notApplicable = mapOf(cam.id to "No camera on this rocket")), rocket,
        )
        assertEquals(emptyMap(), config().lapsed)
        assertEquals("No camera on this rocket", config().notApplicable[k(cam)])

        // One the run holds as good is never also not applicable.
        store.record(PreflightObservation(verified = listOf(log.id)), rocket)
        val seenAt = config().verified.getValue(k(log))
        store.record(PreflightObservation(notApplicable = mapOf(log.id to "stale")), rocket)
        assertFalse(k(log) in config().notApplicable)
        assertEquals(seenAt, config().verified[k(log)])

        // The rocket reports on it after all: by a tick, or by saying it is not met.
        store.record(PreflightObservation(verified = listOf(cam.id)), rocket)
        assertFalse(k(cam) in config().notApplicable)
        store.record(PreflightObservation(applicable = listOf(armed.id)), rocket)
        assertEquals(emptyMap(), config().notApplicable)

        store.record(PreflightObservation(notApplicable = mapOf(armed.id to NO_CHANNELS)), rocket)
        store.resetRun(rocket)
        assertEquals(emptyMap(), makeStore().config(rocket)?.notApplicable)
        assertFalse(makeStore().hasRunState(rocket))
    }

    /**
     * A run that holds nothing but a step recorded as not applying still
     * counts that step as done.  So it is run state: Reset is offered, and
     * clears it.
     */
    @Test
    fun run_aRecordThatAStepDoesNotApplyIsEnoughToReset() {
        val store = makeMigratedStore()
        val armed = store.addMasterItem(PreflightItem.auto(PreflightItemKind.PYRO_CONTINUITY))
        val rocket = UUID.randomUUID()
        store.assign(armed.id, rocket)
        fun done() = PreflightChecklist.progress(
            store.effectiveItems(rocket), store.config(rocket), PreflightAutoContext(),
        ).isComplete
        assertFalse(store.hasRunState(rocket), "a list is not a run")
        assertFalse(done())

        store.record(PreflightObservation(notApplicable = mapOf(armed.id to NO_CHANNELS)), rocket)
        val recorded = assertNotNull(makeStore().config(rocket))
        assertTrue(recorded.checked.isEmpty() && recorded.verified.isEmpty() && recorded.lapsed.isEmpty())
        assertNull(recorded.launchedAtMs)
        assertTrue(recorded.hasRunState)
        assertTrue(done(), "it counts with no link")

        store.resetRun(rocket)
        assertFalse(makeStore().hasRunState(rocket))
        assertFalse(done())
        assertEquals(listOf(armed.id), makeStore().config(rocket)?.assignedIds, "the list stays")
    }

    /**
     * A step recorded as not applying, then a look that waits on it (a pyro
     * channel enabled since): the record is dropped, so the step is not
     * counted as done once the link is gone.
     */
    @Test
    fun run_aLookThatWaitsOnAStep_dropsTheRecordThatItDoesNotApply() {
        val store = makeMigratedStore()
        val cont = store.addMasterItem(PreflightItem.auto(PreflightItemKind.PYRO_CONTINUITY))
        val rocket = UUID.randomUUID()
        store.assign(cont.id, rocket)
        fun look(ctx: PreflightAutoContext) =
            store.record(PreflightChecklist.observe(store.effectiveItems(rocket), store.config(rocket), ctx), rocket)
        fun isComplete(ctx: PreflightAutoContext) =
            PreflightChecklist.progress(store.effectiveItems(rocket), store.config(rocket), ctx).isComplete
        val gone = PreflightAutoContext()

        // No channel enabled: recorded, and it counts with the link gone.
        val off = RocketProfile.makeDefault("r", nowMs = 0).copy(ownedGroups = setOf(ConfigGroup.PYRO))
        val pad = PreflightAutoContext(isConnected = true, hasTelemetry = true, profile = off)
        look(pad)
        assertEquals(
            mapOf(cont.id.toString().uppercase() to NO_CHANNELS), makeStore().config(rocket)?.notApplicable,
        )
        assertTrue(isComplete(gone))

        // With no link the record stays, whatever the phone's settings say.
        val on = off.copy(pyro1Enabled = true)
        look(gone.copy(profile = on))
        assertEquals(1, store.config(rocket)?.notApplicable?.size)

        // Channel 1 enabled and not tested yet: the connected look drops it.
        look(pad.copy(profile = on))
        assertEquals(emptyMap(), makeStore().config(rocket)?.notApplicable)
        assertFalse(makeStore().hasRunState(rocket))
        assertFalse(isComplete(gone))
    }

    /**
     * Every link, frame, sync state and pyro setting, with and without a
     * setting yet to be sent, against every record a run can hold.  A look is
     * written once: the same look again has nothing to write, or the file
     * would be written with every frame, and no row reads differently for it.
     * While a board is yet to be sent something the settings step is not done,
     * and with no link nothing but that is written.  A flown list reads its
     * record alone.
     */
    @Test
    fun run_everyLookIsWrittenOnce() {
        val store = PreflightStore(dir, nowMs = { 1_700_000_000_000L }).also { it.migrateToStepMenu(emptyList()) }
        val steps = PreflightItemKind.entries.filter { it.isAuto }.map { store.addMasterItem(PreflightItem.auto(it)) }
        val sync = steps.single { it.kind == PreflightItemKind.SETTINGS_SYNCED }
        val ids = steps.map { it.id }

        // The rocket's pyro channels: not known, all off, the first on.
        val new = RocketProfile.makeDefault("new", nowMs = 0)
        val off = new.copy(ownedGroups = setOf(ConfigGroup.PYRO))
        val on = off.copy(pyro1Enabled = true)
        // Everything good on the pad, and everything bad.
        val good = TelemetryData(
            state = "READY",
            flightStatusBits = 0x60,                       // camera, logging
            pyroStatusBits = 0x003,                        // armed, channel 1 present
            sensorHealth = 0x0100_0001,                    // channel 1 measured present
            numSats = 9, latitude = 38.0, longitude = -77.0,
        )
        val bad = TelemetryData(state = "READY", sensorHealth = 0x0300_0001)   // channel 1 measured open
        val replayed = good.copy(dataStatus = TelemetryData.DataStatus.STALE)
        val frames = listOf(null, good, bad, replayed, good.copy(state = "OFF"), good.copy(state = "LANDED"))

        val looks = buildList {
            for (settings in listOf(new, off, on)) for (owed in listOf(null, OWED)) {
                add(PreflightAutoContext(owedSettings = owed, profile = settings))
                for (frame in frames) {
                    val relay = PreflightAutoContext(
                        isConnected = true, hasTelemetry = frame != null, isRelay = true,
                        telemetry = frame ?: TelemetryData(), owedSettings = owed, profile = settings,
                    )
                    add(relay)
                    for (state in listOf(SyncState.Synced, SyncState.Reading, SyncState.Sending(setOf(ConfigGroup.PYRO)))) {
                        val checks = listOf(FlightStabilizationStateCheck.Agrees, FlightStabilizationStateCheck.RocketOff)
                        for (flightStabilization in checks) {
                            add(
                                relay.copy(
                                    isRelay = false, syncState = state, flightStabilization = flightStabilization,
                                    rocketConfigRead = true, loraRegion = 1,
                                ),
                            )
                        }
                    }
                }
            }
        }
        val records = listOf(
            emptyList(),
            listOf(PreflightObservation(verified = ids)),
            listOf(PreflightObservation(verified = ids), PreflightObservation(lapsed = ids)),
            listOf(PreflightObservation(notApplicable = ids.associateWith { "Not on this rocket" })),
        )

        for (record in records) for (flown in listOf(false, true)) for (ctx in looks) {
            val rocket = UUID.randomUUID()
            for (seen in record) store.record(seen, rocket)
            if (flown) store.record(PreflightObservation(launched = true), rocket)
            fun look() = PreflightChecklist.observe(steps, store.config(rocket), ctx)
            /** The time a step was seen good first is not in it. */
            fun row(step: PreflightItem, on: PreflightAutoContext) =
                PreflightChecklist.autoState(step, on, store.config(rocket))
                    .let { if (it is PreflightAutoState.Good) PreflightAutoState.Good(null) else it }
            val what = "$ctx $record"
            val seen = look()
            val rows = steps.map { row(it, ctx) }
            val held = sync.id.toString().uppercase() in store.config(rocket)?.verified.orEmpty()
            store.record(seen, rocket)
            assertTrue(look().isEmpty, what)

            if (flown) {
                assertTrue(seen.isEmpty, what)
                assertEquals(rows, steps.map { row(it, PreflightAutoContext()) }, what)
                continue
            }
            if (!ctx.isConnected) {
                val lapsed = if (held && ctx.owedSettings != null) listOf(sync.id) else emptyList()
                assertEquals(PreflightObservation(lapsed = lapsed), seen, what)
            }
            if (PreflightChecklist.showsFlight(ctx)) continue
            assertEquals(rows, steps.map { row(it, ctx) }, what)
            if (ctx.owedSettings != null) assertEquals(false, row(sync, ctx)?.countsAsDone, what)
        }
    }

    @Test
    fun run_anEmptyObservationWritesNothing() {
        val store = makeMigratedStore()
        val rocket = UUID.randomUUID()
        store.record(PreflightObservation(), rocket)
        assertNull(store.config(rocket), "no config made, so no file written per telemetry frame")
        assertFalse(configFile(rocket).exists())
    }

    @Test
    fun run_takingAStepOffARocketDropsWhatTheAppSawOfIt() {
        val store = makeMigratedStore()
        val log = store.addMasterItem(PreflightItem.auto(PreflightItemKind.LOGGING_ACTIVE))
        val cam = store.addMasterItem(PreflightItem.auto(PreflightItemKind.CAMERA_RECORDING))
        val rocket = UUID.randomUUID()
        store.assign(log.id, rocket)
        store.assign(cam.id, rocket)
        store.record(PreflightObservation(verified = listOf(log.id, cam.id)), rocket)
        store.unassign(log.id, rocket)
        assertFalse(log.id.toString().uppercase() in assertNotNull(store.config(rocket)).verified)
        store.deleteMasterItem(cam.id)
        assertEquals(emptyMap(), store.config(rocket)?.verified)

        val armed = store.addMasterItem(PreflightItem.auto(PreflightItemKind.PYRO_CONTINUITY))
        store.assign(armed.id, rocket)
        store.record(PreflightObservation(notApplicable = mapOf(armed.id to NO_CHANNELS)), rocket)
        store.unassign(armed.id, rocket)
        assertEquals(emptyMap(), store.config(rocket)?.notApplicable)
        // Left on no list but still recorded: deleting it from the menu clears that too.
        val cont = store.addMasterItem(PreflightItem.auto(PreflightItemKind.PYRO_CONTINUITY))
        store.record(PreflightObservation(notApplicable = mapOf(cont.id to NO_CHANNELS)), rocket)
        store.deleteMasterItem(cont.id)
        assertEquals(emptyMap(), store.config(rocket)?.notApplicable)
    }

    // ── Building a rocket's list ─────────────────────────────────────────

    @Test
    fun addStep_joinsTheMenuAndThatRocketOnly() {
        val store = makeMigratedStore()
        val a = UUID.randomUUID()
        val b = UUID.randomUUID()
        val step = store.addStep(manualItem("Retainer on"), a)
        assertEquals(listOf(step.id), store.master.value.items.map { it.id })
        assertEquals(listOf("Retainer on"), titles(store, a))
        assertTrue(titles(store, b).isEmpty())
        assertEquals(listOf(step.id), store.unassignedItems(b).map { it.id })
        assertEquals(listOf("Retainer on"), titles(makeStore(), a))
    }

    @Test
    fun copyChecklist_takesStepsAndOrderNotTicks() {
        val store = makeMigratedStore()
        val x = store.addMasterItem(manualItem("X"))
        val pad = store.addMasterItem(PreflightItem.heading("Pad"))
        val y = store.addMasterItem(manualItem("Y"))
        val z = store.addMasterItem(manualItem("Z"))
        val source = UUID.randomUUID()
        val target = UUID.randomUUID()
        listOf(y, pad, x).forEach { store.assign(it.id, source) }
        store.setChecked(y.id, checked = true, rocketId = source)

        // The target had its own list and ticks: X stays ticked (still on
        // the list), Z's tick goes with Z.
        store.assign(z.id, target)
        store.assign(x.id, target)
        store.setChecked(z.id, checked = true, rocketId = target)
        store.setChecked(x.id, checked = true, rocketId = target)

        store.copyChecklist(source, target)
        val reloaded = makeStore()
        assertEquals(listOf("Y", "Pad", "X"), titles(reloaded, target))
        assertFalse(reloaded.isChecked(y.id, target), "the source's ticks do not come along")
        assertTrue(reloaded.isChecked(x.id, target))
        assertFalse(reloaded.isChecked(z.id, target))
        assertTrue(reloaded.isChecked(y.id, source), "the source is untouched")

        // Onto itself: nothing.
        store.copyChecklist(source, source)
        assertEquals(listOf("Y", "Pad", "X"), titles(store, source))
    }

    @Test
    fun headings_doNotUseUpAnAutoCheck() {
        val store = makeMigratedStore()
        store.addMasterItem(PreflightItem.heading("Pad"))
        store.addMasterItem(PreflightItem.auto(PreflightItemKind.GNSS_FIX))
        assertEquals(setOf(PreflightItemKind.GNSS_FIX), store.masterAutoKinds())
    }

    @Test
    fun checkedRoundTripAndReset() {
        val store = makeMigratedStore()
        val item = store.addMasterItem(manualItem("A"))
        val rocket = UUID.randomUUID()

        store.setChecked(item.id, checked = true, rocketId = rocket)
        assertTrue(makeStore().isChecked(item.id, rocket))

        store.setChecked(item.id, checked = false, rocketId = rocket)
        assertFalse(makeStore().isChecked(item.id, rocket))

        store.setChecked(item.id, checked = true, rocketId = rocket)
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

    // ── A list per board ─────────────────────────────────────────────────

    private fun inRocket(rocketId: UUID?) = BoardRecord(rocketId = rocketId)

    /**
     * Two boards in one rocket: each has its own steps, order and ticks, and
     * each list is still its board's after a restart.
     */
    @Test
    fun eachBoardInARocket_hasItsOwnList() {
        val store = makeMigratedStore()
        val rocket = UUID.randomUUID()
        val a = ChecklistId(rocket, "a1b2")
        val b = ChecklistId(rocket, "c3d4")
        val igniter = store.addStep(manualItem("Igniter in"), a)
        val battery = store.addStep(manualItem("Battery taped"), a)
        store.assign(battery.id, b)
        store.moveAssigned(battery.id, -1, a)
        store.setChecked(battery.id, checked = true, list = a)

        for (s in listOf(store, makeStore())) {
            assertEquals(listOf(battery, igniter), s.effectiveItems(a))
            assertEquals(listOf(battery), s.effectiveItems(b))
            assertEquals(listOf(igniter), s.unassignedItems(b))
            assertTrue(s.isChecked(battery.id, a))
            assertFalse(s.isChecked(battery.id, b))
            assertTrue(s.effectiveItems(ChecklistId(rocket)).isEmpty())
        }
        store.setChecked(battery.id, checked = true, list = b)
        store.resetRun(a)
        assertFalse(makeStore().hasRunState(a))
        assertTrue(makeStore().hasRunState(b))
        // A step taken out of the menu leaves both.
        store.deleteMasterItem(battery.id)
        assertEquals(listOf(igniter), makeStore().effectiveItems(a))
        assertTrue(makeStore().effectiveItems(b).isEmpty())
        assertFalse(makeStore().hasRunState(b))
        // And the rocket takes every list with it.
        store.deleteChecklists(rocket)
        assertTrue(makeStore().configs.value.isEmpty())
    }

    /**
     * A rocket's own list with a hand tick, a step seen good, one that lapsed
     * and one that does not apply: the hand step and the one seen good.
     */
    private fun listWithARun(store: PreflightStore, own: ChecklistId): Pair<PreflightItem, PreflightItem> {
        val hand = store.addStep(manualItem("Igniter in"), own)
        val seen = store.addStep(PreflightItem.auto(PreflightItemKind.CONNECTED), own)
        val fix = store.addStep(PreflightItem.auto(PreflightItemKind.GNSS_FIX), own)
        val camera = store.addStep(PreflightItem.auto(PreflightItemKind.CAMERA_RECORDING), own)
        store.setChecked(hand.id, checked = true, list = own)
        store.record(PreflightObservation(verified = listOf(seen.id, fix.id)), own)
        store.record(
            PreflightObservation(lapsed = listOf(fix.id), notApplicable = mapOf(camera.id to "No camera")), own,
        )
        return hand to seen
    }

    /**
     * The lists of an app from before each board had one, and that of a
     * rocket with no board yet: the one board takes it as it stands.
     */
    @Test
    fun theOnlyBoardInARocket_takesItsListAndRun() {
        val store = makeMigratedStore()
        val own = ChecklistId(UUID.randomUUID())
        val board = own.copy(unitId = "a1b2")
        listWithARun(store, own)
        val elsewhere = ChecklistId(UUID.randomUUID())
        store.addStep(manualItem("Other"), elsewhere)
        val before = assertNotNull(store.config(own))
        val other = assertNotNull(store.config(elsewhere))

        // A board in no rocket takes nothing, and neither does another rocket's.
        store.giveListsToBoards(mapOf("a1b2" to inRocket(null), "ffff" to inRocket(UUID.randomUUID())))
        assertEquals(before, store.config(own))

        store.giveListsToBoards(mapOf("a1b2" to inRocket(own.rocketId)))
        for (s in listOf(store, makeStore())) {
            assertEquals(mapOf(board to before.copy(unitId = "a1b2"), elsewhere to other), s.configs.value)
        }
    }

    /**
     * An older app ticked continuity on USB power too, where every channel
     * shows it.  That tick is not the board's; one it earns itself stays, and
     * so does what a list that has flown says.
     */
    @Test
    fun aContinuityTickOfAnOlderApp_doesNotGoToTheBoard() {
        for (flown in listOf(false, true)) {
            val store = makeMigratedStore()
            val own = ChecklistId(UUID.randomUUID())
            val board = own.copy(unitId = "a1b2")
            val continuity = store.addStep(PreflightItem.auto(PreflightItemKind.PYRO_CONTINUITY), own)
            val fix = store.addStep(PreflightItem.auto(PreflightItemKind.GNSS_FIX), own)
            store.record(PreflightObservation(verified = listOf(continuity.id, fix.id), launched = flown), own)
            store.giveListsToBoards(mapOf("a1b2" to inRocket(own.rocketId)))
            val key = continuity.id.toString().uppercase()
            assertEquals(flown, store.config(board)?.verified?.containsKey(key))
            assertEquals(true, store.config(board)?.verified?.containsKey(fix.id.toString().uppercase()))

            store.record(PreflightObservation(verified = listOf(continuity.id)), board)
            store.giveListsToBoards(mapOf("a1b2" to inRocket(own.rocketId)))
            assertEquals(true, store.config(board)?.verified?.containsKey(key))
        }
    }

    /**
     * With two boards in the rocket nobody knows which one the app saw good:
     * a tick for the wrong board would say it was checked.  Hand ticks stay.
     */
    @Test
    fun twoBoards_eachTakeTheListWithoutWhatTheAppSaw() {
        val store = makeMigratedStore()
        val own = ChecklistId(UUID.randomUUID())
        listWithARun(store, own)
        val before = assertNotNull(store.config(own))
        store.giveListsToBoards(mapOf("a1b2" to inRocket(own.rocketId), "c3d4" to inRocket(own.rocketId)))
        val kept = before.copy(verified = emptyMap(), lapsed = emptyMap(), notApplicable = emptyMap())
        for (s in listOf(store, makeStore())) {
            assertEquals(
                listOf("a1b2", "c3d4").associate { own.copy(unitId = it) to kept.copy(unitId = it) },
                s.configs.value,
            )
        }
    }

    /**
     * A flown list is a record, and frozen: without its ticks every auto step
     * would read as not seen before liftoff.
     */
    @Test
    fun aFlownList_goesWholeToEachBoard() {
        val store = makeMigratedStore()
        val own = ChecklistId(UUID.randomUUID())
        val (_, seen) = listWithARun(store, own)
        store.record(PreflightObservation(launched = true), own)
        store.giveListsToBoards(mapOf("a1b2" to inRocket(own.rocketId), "c3d4" to inRocket(own.rocketId)))
        for (unitId in listOf("a1b2", "c3d4")) {
            val config = assertNotNull(makeStore().config(own.copy(unitId = unitId)))
            assertNotNull(config.launchedAtMs)
            assertTrue(seen.id.toString().uppercase() in config.verified)
        }
    }

    /**
     * A board that leaves finds its list as it was when it comes back.  What
     * the rocket was given while it was empty waits for a board with none.
     */
    @Test
    fun aBoardsList_waitsForItInTheRocket() {
        val store = makeMigratedStore()
        val rocket = UUID.randomUUID()
        val own = ChecklistId(rocket)
        val a = ChecklistId(rocket, "a1b2")
        val b = ChecklistId(rocket, "c3d4")
        val mine = store.addStep(manualItem("A's step"), a)
        store.setChecked(mine.id, checked = true, list = a)
        store.giveListsToBoards(mapOf("a1b2" to inRocket(null)))
        assertEquals(listOf(mine), store.effectiveItems(a))
        val loose = store.addStep(manualItem("Rocket's step"), own)

        store.giveListsToBoards(mapOf("a1b2" to inRocket(rocket)))
        assertEquals(listOf(mine), store.effectiveItems(a))
        assertTrue(store.isChecked(mine.id, a))
        assertEquals(listOf(loose), store.effectiveItems(own))

        store.giveListsToBoards(mapOf("a1b2" to inRocket(rocket), "c3d4" to inRocket(rocket)))
        assertEquals(listOf(mine), store.effectiveItems(a))
        assertEquals(listOf(loose), store.effectiveItems(b))
        assertNull(store.config(own))
    }

    /**
     * Before the move to the Step Menu a list without steps shows the whole
     * menu: nothing is handed over until every rocket's list is explicit.
     */
    @Test
    fun noListIsGiven_beforeTheStepMenuMove() {
        val store = makeStore()
        val step = store.addMasterItem(manualItem("Wadding"))
        val own = ChecklistId(UUID.randomUUID())
        store.setChecked(step.id, checked = true, list = own)
        val boards = mapOf("a1b2" to inRocket(own.rocketId))
        store.giveListsToBoards(boards)
        assertNotNull(store.config(own))

        store.migrateToStepMenu(listOf(own.rocketId))
        store.giveListsToBoards(boards)
        val list = own.copy(unitId = "a1b2")
        assertEquals(listOf(step), makeStore().effectiveItems(list))
        assertTrue(makeStore().isChecked(step.id, list))
        assertNull(makeStore().config(own))
    }

    /**
     * The disk will not take the second board's file: the rocket's own stays,
     * and the next start gives the list to the board that went without.
     */
    @Test
    fun aListThatCouldNotBeWritten_isNotLost() {
        val store = makeMigratedStore()
        val own = ChecklistId(UUID.randomUUID())
        val step = store.addStep(manualItem("Igniter in"), own)
        val boards = mapOf("a1b2" to inRocket(own.rocketId), "c3d4" to inRocket(own.rocketId))
        // A folder with something in it, where the temporary file would go.
        val inTheWay = File(dir, "${own.rocketId.toString().uppercase()}_c3d4.json.tmp")
        File(inTheWay, "x").mkdirs()
        store.giveListsToBoards(boards)
        assertEquals(listOf(step), store.effectiveItems(own.copy(unitId = "c3d4")))

        inTheWay.deleteRecursively()
        val next = makeStore()
        assertEquals(listOf(step), next.effectiveItems(own))
        next.giveListsToBoards(boards)
        for (unitId in listOf("a1b2", "c3d4")) {
            assertEquals(listOf(step), makeStore().effectiveItems(own.copy(unitId = unitId)))
        }
        assertNull(makeStore().config(own))
    }

    /** Which list a copy of a rocket starts from: it has no board, so it gets one. */
    @Test
    fun theListACopyOfARocketStartsFrom() {
        val store = makeMigratedStore()
        val rocket = UUID.randomUUID()
        fun list(unitId: String?) = ChecklistId(rocket, unitId)
        val boards = listOf("a1b2", "c3d4")
        assertNull(store.listToDuplicate(rocket, boards))
        for (unitId in listOf("0000", "c3d4", "a1b2", null)) {
            store.addStep(manualItem("$unitId"), list(unitId))
            assertEquals(list(unitId), store.listToDuplicate(rocket, boards))
        }
    }

    /**
     * "Pyro channels armed" could never be met on the pad and is gone.  A
     * saved one goes with it, from the menu and from every checklist, record
     * and all: left in, it would come back as a step to tick by hand, and its
     * record alone would keep Reset lit on an empty run.
     */
    @Test
    fun aStepThisAppNoLongerHas_leavesEveryChecklist() {
        val armed = UUID.randomUUID()
        val hand = PreflightItem(title = "Igniter in")
        val rocket = UUID.randomUUID()
        val armedKey = armed.toString().uppercase()
        dir.mkdirs()
        val menu = File(dir, "master.json")
        menu.writeText(
            """{"items":[{"id":"$armedKey","title":"Pyro channels armed","detail":"","kind":"pyroArmed"},""" +
                """{"id":"${hand.id.toString().uppercase()}","title":"Igniter in","detail":"","kind":"manual"}],""" +
                """"updatedAt":800000000,"stepMenuMigrated":true}""",
        )
        val config = PreflightRocketConfig(
            profileId = rocket, assignedIds = listOf(armed, hand.id),
            notApplicable = mapOf(armedKey to NO_CHANNELS), updatedAtMs = 0,
        )
        File(dir, "${rocket.toString().uppercase()}.json").writeText(PreflightCodec.encodeConfig(config))

        repeat(2) {     // and it stays gone
            val store = PreflightStore(dir)
            assertEquals(listOf(hand), store.master.value.items)
            assertTrue(store.master.value.stepMenuMigrated)
            assertEquals(listOf(hand), store.effectiveItems(rocket))
            assertEquals(listOf(hand.id), store.config(rocket)?.assignedIds)
            assertFalse(store.hasRunState(rocket))
        }
        assertFalse("pyroArmed" in menu.readText())
        // A kind that a newer app added still comes in as a step to tick by hand.
        assertEquals(PreflightItemKind.MANUAL, PreflightItemKind.fromWire("somethingNew"))
    }

    /**
     * A step keeps the words it was added with.  Where those are an older app's
     * own, it gets today's: the steps about the board said "rocket".  What a
     * person typed stays, and so do the ids the ticks go by.
     */
    @Test
    fun theStepsOfAnOlderApp_getTodaysWords() {
        val older = listOf(
            Triple(PreflightItemKind.CONNECTED, "Rocket powered on & connected", "Verified from the live telemetry link."),
            Triple(PreflightItemKind.LOGGING_ACTIVE, "Flight logging active", "The flight computer is writing the flight log."),
            Triple(
                PreflightItemKind.SETTINGS_SYNCED, "Rocket settings confirmed",
                "The rocket reported its settings and they match the app.",
            ),
            Triple(
                PreflightItemKind.SETTINGS_SYNCED, "Settings applied to rocket",
                "The active rocket profile has been pushed and confirmed.",
            ),
            Triple(
                PreflightItemKind.SETTINGS_SYNCED, "Rocket settings confirmed",
                "The rocket has reported its settings and the active profile matches them.",
            ),
            Triple(
                PreflightItemKind.PYRO_CONTINUITY, "Pyro continuity good",
                "Every channel enabled in this rocket's profile shows continuity. Requires the flight battery — " +
                    "USB power alone fakes continuity on all channels.",
            ),
            Triple(
                PreflightItemKind.PYRO_CONTINUITY, "Pyro continuity good",
                "Every enabled channel shows continuity. Needs the flight battery: on USB power alone, " +
                    "every channel falsely shows continuity.",
            ),
        )
        val typed = PreflightItem(
            title = "Rocket on", detail = "Verified from the live telemetry link.", kind = PreflightItemKind.CONNECTED,
        )
        val byHand = PreflightItem(title = "Rocket settings confirmed", detail = "Ask twice.")
        val items = older.map { (kind, title, detail) -> PreflightItem(title = title, detail = detail, kind = kind) } +
            typed + byHand
        val rocket = UUID.randomUUID()
        val config = PreflightRocketConfig(
            profileId = rocket, assignedIds = items.map { it.id },
            verified = mapOf(items[0].id.toString().uppercase() to 5_000L), updatedAtMs = 0,
        )
        dir.mkdirs()
        File(dir, "master.json").writeText(
            PreflightCodec.encodeMaster(PreflightMaster(items = items, updatedAtMs = 0, stepMenuMigrated = true)),
        )
        configFile(rocket).writeText(PreflightCodec.encodeConfig(config))

        val store = makeStore()
        val now = store.master.value.items
        assertEquals(items.map { it.id }, now.map { it.id })
        assertEquals(
            older.map { (kind, _, _) -> kind.defaultTitle to kind.defaultDetail },
            now.take(older.size).map { it.title to it.detail },
        )
        val own = now.drop(older.size)
        assertEquals("Rocket on" to PreflightItemKind.CONNECTED.defaultDetail, own[0].let { it.title to it.detail }, "typed")
        assertEquals(byHand, own[1])
        assertEquals(config.verified, store.config(rocket)!!.verified)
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
