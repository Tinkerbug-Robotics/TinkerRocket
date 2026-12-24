package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.AntennaOffset
import com.tinkerbug.tinkerrocket.protocol.Commands
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import java.io.File
import java.lang.reflect.Modifier
import java.util.UUID
import kotlin.test.Test
import kotlin.test.assertContentEquals
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertIs
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * In-memory [ActiveProfileStorage] that keeps the board → rocket map and the
 * migration flag too, so a reload sees what a phone would.
 */
internal class MemProfileStorage : ActiveProfileStorage {
    var active: String? = null
    var mapJson: String? = null
    var migrated: Boolean = false
    override fun loadActiveId() = active
    override fun saveActiveId(id: String?) { active = id }
    override fun loadRocketOfBoardJson() = mapJson
    override fun saveRocketOfBoardJson(json: String) { mapJson = json }
    override fun loadRocketsMigrated() = migrated
    override fun saveRocketsMigrated(done: Boolean) { migrated = done }
}

private fun tempDir(prefix: String): File =
    File.createTempFile(prefix, "").let { f -> f.delete(); File(f.path).apply { mkdirs() } }

/** docs/plans/rockets-and-devices.md, "Store API" and "Migration". */
class RocketStoreTest {

    private fun legacy(
        name: String,
        unit: String?,
        updatedAtMs: Long,
        mutate: (RocketProfile) -> RocketProfile = { it },
    ): RocketProfile = mutate(
        // Whole seconds: the dates go through Apple reference seconds on disk.
        RocketProfile(
            name = name, notes = "$name notes", createdAtMs = T0, updatedAtMs = T0 + updatedAtMs,
            lastUsedUnitID = unit,
        ),
    )

    private companion object {
        const val T0 = 1_700_000_000_000L
    }

    /** A profile directory as a build before rockets left it. */
    private fun writeLegacy(dir: File, vararg profiles: RocketProfile) {
        profiles.forEach { p ->
            File(dir, "${p.id.toString().uppercase()}.json").writeText(RocketProfileCodec.encode(p))
        }
    }

    // ── Migration ────────────────────────────────────────────────────────

    @Test
    fun migration_aBoundProfileBecomesARocketWithItsBoard() {
        val dir = tempDir("mig")
        val p = legacy("Atlas", "boardA", 5_000) { it.copy(drogueRateFps = 55.0, mainRateFps = 15.0, pidKp = 0.3f) }
        writeLegacy(dir, p)
        val storage = MemProfileStorage()
        val store = RocketProfileStore(dir, storage) { 9_000 }

        val rocket = assertNotNull(store.rocket(p.id), "the rocket reuses the profile's id")
        assertEquals("Atlas", rocket.name)
        assertEquals("Atlas notes", rocket.notes)
        assertEquals(55.0, rocket.drogueRateFps)
        assertEquals(15.0, rocket.mainRateFps)
        assertEquals(T0, rocket.createdAtMs)
        assertEquals(T0 + 5_000, rocket.updatedAtMs)
        val set = assertNotNull(store.settings(p.id, "boardA"))
        assertEquals(p.id, set.id)
        assertEquals(p.id, set.rocketId)
        assertEquals(T0 + 5_000, set.boardReadAtMs, "read at its last update")
        assertEquals(T0 + 5_000, set.updatedAtMs, "the settings themselves did not change")
        assertEquals(0.3f, set.pidKp)
        assertEquals(p.id, store.rocketOfBoard("boardA")?.id)
        assertTrue(storage.migrated)
        assertTrue(File(File(dir, "rockets"), "${p.id.toString().uppercase()}.json").exists())

        // On disk: a reload finds the same rocket, and makes no second one.
        val reloaded = RocketProfileStore(dir, storage) { 10_000 }
        assertEquals(1, reloaded.rockets.value.size)
        assertEquals(p.id, reloaded.profiles.value.single().rocketId)
        assertEquals(p.id, reloaded.rocketOfBoard("boardA")?.id)
    }

    @Test
    fun migration_anUnboundProfileBecomesStartingSettings() {
        val dir = tempDir("mig")
        val p = legacy("Spare", null, 5_000) { it.copy(pidKi = 0.02f) }
        writeLegacy(dir, p)
        val store = RocketProfileStore(dir, MemProfileStorage()) { 9_000 }

        val rocket = assertNotNull(store.rocket(p.id))
        assertTrue(store.boardSettings(rocket.id).isEmpty())
        val starting = assertNotNull(store.startingSettings(rocket.id))
        assertEquals(p.id, starting.id)
        assertNull(starting.boardReadAtMs)
        assertEquals(0.02f, starting.pidKi)
        assertTrue(store.rocketOfBoardMap.value.isEmpty())
    }

    @Test
    fun migration_twoClaimants_theMostRecentlyUpdatedWinsTheBoard() {
        val dir = tempDir("mig")
        val older = legacy("Alpha", "boardA", 1_000)
        val newer = legacy("Zulu", "boardA", 2_000)
        writeLegacy(dir, older, newer)
        val store = RocketProfileStore(dir, MemProfileStorage()) { 9_000 }

        assertEquals(2, store.rockets.value.size, "each profile is a rocket")
        assertEquals(newer.id, store.rocketOfBoard("boardA")?.id, "today's rule")
        assertEquals(listOf(older.id, newer.id), store.rocketsContaining("boardA").map { it.id })
        assertEquals(newer.id, store.profileBoundTo("boardA")?.id)
    }

    @Test
    fun migration_isIdempotent_andKeepsARocketAlreadyThere() {
        val dir = tempDir("mig")
        val bound = legacy("Atlas", "boardA", 1_000)
        val free = legacy("Spare", null, 1_000)
        writeLegacy(dir, bound, free)
        // A rocket file with the bound profile's id already exists: kept as is.
        File(dir, "rockets").mkdirs()
        File(File(dir, "rockets"), "${bound.id.toString().uppercase()}.json").writeText(
            RocketCodec.encode(Rocket(id = bound.id, name = "Kept", createdAtMs = 1, updatedAtMs = 1)),
        )
        val storage = MemProfileStorage()
        RocketProfileStore(dir, storage) { 9_000 }
        // The flag lost (a restore, say): the migration runs again and finds nothing to do.
        storage.migrated = false
        val again = RocketProfileStore(dir, storage) { 9_500 }

        assertEquals(listOf("Kept", "Spare"), again.rockets.value.map { it.name })
        assertEquals(2, again.profiles.value.size)
        assertEquals(bound.id, again.rocketOfBoard("boardA")?.id)
        assertEquals(T0 + 1_000, again.settings(bound.id, "boardA")?.boardReadAtMs)
        assertTrue(storage.migrated)
    }

    @Test
    fun migration_aPreflightConfigKeyedByTheProfileNamesTheRocket() {
        val dir = tempDir("mig")
        val p = legacy("Atlas", "boardA", 1_000)
        writeLegacy(dir, p)
        val preflight = PreflightStore(tempDir("pre")) { 0 }
        preflight.addMasterItem(PreflightItem(title = "Wadding"))
        val igniter = preflight.addMasterItem(PreflightItem(title = "Igniter"))
        preflight.unassign(igniter.id, p.id)
        val store = RocketProfileStore(dir, MemProfileStorage(), preflight = preflight) { 0 }
        val rocket = assertNotNull(store.rocket(p.id))
        assertEquals(listOf("Wadding"), preflight.effectiveItems(rocket.id).map { it.title })
    }

    // ── Boards ───────────────────────────────────────────────────────────

    private fun store(storage: MemProfileStorage = MemProfileStorage(), clock: () -> Long = { 1_000 }) =
        RocketProfileStore(tempDir("rkt"), storage, nowMs = clock)

    @Test
    fun addBoard_withoutStartingSettings_isFactoryDefaultsNeverRead() {
        val store = store()
        val rocket = store.addRocket("Atlas")
        val set = assertNotNull(store.addBoard("boardA", rocket.id, boardName = "Atlas FC"))
        assertEquals(rocket.id, set.rocketId)
        assertEquals("boardA", set.lastUsedUnitID)
        assertNull(set.boardReadAtMs)
        assertTrue(set.pendingGroups.isEmpty())
        assertEquals(RocketProfile.makeDefault("x", 0).pidKp, set.pidKp)
        assertEquals("Atlas · Atlas FC", set.name)
        assertNull(store.rocketOfBoard("boardA"), "adding is not moving")
        assertEquals(set.id, store.addBoard("boardA", rocket.id)?.id, "at most one set per board per rocket")
        assertNull(store.addBoard("", rocket.id))
        assertNull(store.addBoard("boardA", UUID.randomUUID()))
    }

    @Test
    fun startingSettings_areConsumedOnce_byTheFirstBoardAdded() {
        val store = store()
        val source = store.addRocket("Kit")
        val seed = assertNotNull(store.addBoard("old", source.id))
        store.update(seed.id) { it.copy(pidKp = 0.4f, cameraType = 1) }
        val copy = assertNotNull(store.duplicateRocket(source.id))
        val starting = assertNotNull(store.startingSettings(copy.id))

        val first = assertNotNull(store.addBoard("b1", copy.id))
        assertEquals(starting.id, first.id, "the starting settings became this board's")
        assertEquals(0.4f, first.pidKp)
        assertEquals(1, first.cameraType)
        assertEquals(ConfigGroup.entries.map { it.storedName }, first.pendingGroups, "every group is sent")
        assertNull(store.startingSettings(copy.id), "consumed")

        val second = assertNotNull(store.addBoard("b2", copy.id))
        assertEquals(RocketProfile.makeDefault("x", 0).pidKp, second.pidKp, "the next board gets defaults")
        assertTrue(second.pendingGroups.isEmpty())
    }

    @Test
    fun moveBoard_setsTheMap_andASetReadBeforeOwesEveryGroup() {
        val store = store()
        val a = store.addRocket("A")
        val b = store.addRocket("B")
        val inA = assertNotNull(store.moveBoard("boardA", a.id))
        assertEquals(a.id, store.rocketOfBoard("boardA")?.id)
        assertTrue(inA.pendingGroups.isEmpty(), "never read: the board is read, not overwritten")
        store.markBoardRead(inA.id)

        store.moveBoard("boardA", b.id)
        assertEquals(b.id, store.rocketOfBoard("boardA")?.id)
        store.markBoardRead(store.settings(b.id, "boardA")!!.id)

        val back = assertNotNull(store.moveBoard("boardA", a.id))
        assertEquals(a.id, store.rocketOfBoard("boardA")?.id)
        assertEquals(inA.id, back.id)
        assertEquals(ConfigGroup.entries.map { it.storedName }, back.pendingGroups,
            "the board holds B's settings: A's are owed")

        // Into the rocket it is already in: nothing changes.
        store.markBoardRead(back.id)
        val same = assertNotNull(store.moveBoard("boardA", a.id))
        assertTrue(same.pendingGroups.isEmpty())
    }

    @Test
    fun removeBoard_deletesItsSet_andTheMapEntryOnlyWhenItFliesThere() {
        val storage = MemProfileStorage()
        val store = store(storage)
        val a = store.addRocket("A")
        val b = store.addRocket("B")
        val inB = assertNotNull(store.addBoard("boardA", b.id))
        val inA = assertNotNull(store.moveBoard("boardA", a.id))
        store.setActive(inA.id)

        store.removeBoard("boardA", b.id)
        assertNull(store.settings(b.id, "boardA"))
        assertNull(store.profile(inB.id))
        assertEquals(a.id, store.rocketOfBoard("boardA")?.id, "it still flies in A")

        store.removeBoard("boardA", a.id)
        assertNull(store.settings(a.id, "boardA"))
        assertNull(store.rocketOfBoard("boardA"))
        assertNull(store.activeId.value, "the active set went with it")
        assertTrue(store.rocketsContaining("boardA").isEmpty())
        assertFalse(storage.mapJson.orEmpty().contains("boardA"))
    }

    @Test
    fun deleteRocket_cascades() {
        val dir = tempDir("rkt")
        val preflight = PreflightStore(tempDir("pre")) { 0 }
        val store = RocketProfileStore(dir, MemProfileStorage(), preflight = preflight) { 1_000 }
        val doomed = store.addRocket("Doomed")
        val other = store.addRocket("Other")
        val s1 = assertNotNull(store.moveBoard("b1", doomed.id))
        val s2 = assertNotNull(store.moveBoard("b2", doomed.id))
        val kept = assertNotNull(store.moveBoard("b3", other.id))
        val step = preflight.addMasterItem(PreflightItem(title = "Igniter"))
        preflight.unassign(step.id, doomed.id)
        preflight.unassign(step.id, other.id)
        store.setActive(s1.id)

        store.deleteRocket(doomed.id)

        assertNull(store.rocket(doomed.id))
        assertFalse(File(File(dir, "rockets"), "${doomed.id.toString().uppercase()}.json").exists())
        for (s in listOf(s1, s2)) {
            assertNull(store.profile(s.id))
            assertFalse(File(dir, "${s.id.toString().uppercase()}.json").exists())
        }
        assertNull(store.rocketOfBoard("b1"))
        assertNull(store.rocketOfBoard("b2"))
        assertNull(preflight.config(doomed.id), "its pre-flight config goes too")
        assertNull(store.activeId.value)
        // Another rocket is untouched.
        assertEquals(kept.id, store.settings(other.id, "b3")?.id)
        assertEquals(other.id, store.rocketOfBoard("b3")?.id)
        assertNotNull(preflight.config(other.id))
    }

    @Test
    fun updateOffline_marksOnlyTheGroupsThatChanged() {
        val store = store()
        val rocket = store.addRocket("A")
        val set = assertNotNull(store.addBoard("boardA", rocket.id))

        store.updateOffline(set.id) { it.copy(pidKp = 0.5f, pyro2Enabled = true) }
        assertEquals(listOf("PID", "PYRO"), store.profile(set.id)?.pendingGroups)

        // An edit that sets a value to what it already is queues nothing.
        store.updateOffline(set.id) { it.copy(pidKp = 0.5f) }
        assertEquals(listOf("PID", "PYRO"), store.profile(set.id)?.pendingGroups)

        // More groups join in wire order; a live update queues nothing.
        store.updateOffline(set.id) { it.copy(cameraType = 0) }
        assertEquals(listOf("PID", "CAMERA", "PYRO"), store.profile(set.id)?.pendingGroups)
        store.update(set.id) { it.copy(servoHz = 200) }
        assertEquals(listOf("PID", "CAMERA", "PYRO"), store.profile(set.id)?.pendingGroups)

        // App-only fields are no group.
        store.updateOffline(set.id) { it.copy(notes = "x", drogueRateFps = 40.0) }
        assertEquals(listOf("PID", "CAMERA", "PYRO"), store.profile(set.id)?.pendingGroups)

        store.markBoardRead(set.id)
        assertTrue(store.profile(set.id)!!.pendingGroups.isEmpty())
        assertEquals(1_000, store.profile(set.id)?.boardReadAtMs)
    }

    @Test
    fun profileBoundTo_followsTheMap_thenTheNewestSet() {
        var now = 1_000L
        val store = store(clock = { now })
        val a = store.addRocket("A")
        val b = store.addRocket("B")
        val inA = assertNotNull(store.addBoard("boardA", a.id))
        now = 2_000
        val inB = assertNotNull(store.addBoard("boardA", b.id))
        assertEquals(inB.id, store.profileBoundTo("boardA")?.id, "no map entry: the newest set")
        store.moveBoard("boardA", a.id)
        assertEquals(inA.id, store.profileBoundTo("boardA")?.id, "the board's current rocket")
        assertEquals(a.id, store.rocketOfBoard("boardA")?.id)
        assertNull(store.profileBoundTo(""))
    }

    /** My Devices as a phone has it after a direct link to each board. */
    private fun registry(vararg boards: Triple<String, String, Int>, nid: Int = 7): KnownDeviceStore =
        KnownDeviceStore(InMemoryKnownStorage(), nowEpochMillis = { 0L }).apply {
            boards.forEach { (unit, name, rid) ->
                deviceDidReportIdentity(unit, name, BleDeviceType.ROCKET, nid, rid, pusher = null)
            }
        }

    @Test
    fun profileFor_aRelayedBoard_readsItsOwnSettings_neverTheActiveSet() {
        // #1676 (iOS profile(networkID:rocketID:name:knownDevices:)).
        val store = store()
        val known = registry(Triple("boardB", "Booster", 1), Triple("boardD", "Dart", 3))
        val bSet = assertNotNull(store.addBoard("boardB", store.addRocket("Booster").id))
        val dSet = assertNotNull(store.addBoard("boardD", store.addRocket("Dart").id))
        store.update(bSet.id) { it.copy(pyro1Enabled = true, pyro1TriggerValue = 150f) }
        // Dart was the last board on Bluetooth: its set is the active one.
        store.setActive(dSet.id)

        val booster = assertNotNull(store.profileFor(7, 1, "Booster", known))
        assertEquals(bSet.id, booster.id)
        assertTrue(booster.pyro1Enabled)
        assertEquals(150f, booster.pyro1TriggerValue)
        assertEquals(dSet.id, store.profileFor(7, 3, null, known)?.id)
        // Never on a direct link: no record, so no settings, not the active set.
        assertNull(store.profileFor(7, 2, "Pad Rocket", known))
        assertNull(store.profileFor(8, 1, "Booster", known), "rocket IDs are per network")
    }

    @Test
    fun profileFor_aSharedRadioId_takesTheRelayedNameToPick() {
        val store = store()
        val known = registry(Triple("boardB", "Booster", 1), Triple("boardS", "Sustainer", 1))
        assertNotNull(store.addBoard("boardB", store.addRocket("Booster").id))
        val sSet = assertNotNull(store.addBoard("boardS", store.addRocket("Sustainer").id))
        assertEquals(sSet.id, store.profileFor(7, 1, "Sustainer", known)?.id)
        assertNull(store.profileFor(7, 1, null, known), "no name to go on: no guess")
        assertNull(store.profileFor(7, 1, "", known))
    }

    @Test
    fun profileFor_aRecordWithNoSettings_isUnbound() {
        val store = store()
        assertNull(store.profileFor(7, 1, "Booster", registry(Triple("boardB", "Booster", 1))))
    }

    @Test
    fun rockets_sortByName_dedupe_rename_andUpdate() {
        val store = store()
        val z = store.addRocket("Zulu")
        val a = store.addRocket("alpha")
        assertEquals(listOf("alpha", "Zulu"), store.rockets.value.map { it.name })
        val set = assertNotNull(store.addBoard("boardA", z.id, boardName = "FC"))
        store.renameRocket(z.id, "alpha")
        assertEquals("alpha 2", store.rocket(z.id)?.name)
        assertEquals("alpha 2 · FC", store.profile(set.id)?.name)
        assertEquals(set.updatedAtMs, store.profile(set.id)?.updatedAtMs, "a rename is not an edit")
        store.updateRocket(a.id) { it.copy(mainDeployAltAglFt = 500.0) }
        assertEquals(500.0, store.rocket(a.id)?.mainDeployAltAglFt)
    }

    @Test
    fun activeRocket_andTheFlightProfile_takeRecoveryFromTheRocket() {
        val store = store()
        val rocket = store.addRocket("A")
        store.updateRocket(rocket.id) {
            it.copy(drogueRateFps = 70.0, mainRateFps = 18.0, mainDeployAltAglFt = 450.0)
        }
        val set = assertNotNull(store.moveBoard("boardA", rocket.id))
        store.update(set.id) { it.copy(drogueRateFps = 1.0, pyro1Enabled = true, pyro1TriggerMode = 1) }
        assertNull(store.activeFlightProfile())
        store.setActive(set.id)

        assertEquals(rocket.id, store.activeRocket?.id)
        val flight = assertNotNull(store.activeFlightProfile())
        assertEquals(70.0, flight.drogueRateFps, "the rocket's, not the set's stale copy")
        assertEquals(18.0, flight.mainRateFps)
        assertEquals(450.0, flight.mainDeployAltAglFt)
        assertTrue(flight.pyro1Enabled, "pyro stays the board's")
        assertEquals(70.0 * 0.3048, RecoveryProfile.from(flight).drogueMps, 1e-9)
    }

    /** The setup sheet's and "Which rocket" dialog's default: never a silent guess. */
    @Test
    fun rocketPickDefault_isTheCurrentRocket_elseNewWhenNone_elseNothing() {
        val current = UUID.randomUUID()
        assertEquals(RocketPick.Existing(current), RocketPick.default(current, rocketCount = 3))
        assertEquals(RocketPick.Existing(current), RocketPick.default(current, rocketCount = 1))
        assertEquals(RocketPick.New, RocketPick.default(null, rocketCount = 0))
        assertNull(RocketPick.default(null, rocketCount = 1), "rockets exist: the user chooses")
        assertNull(RocketPick.default(null, rocketCount = 4))
    }

    // ── Codecs ───────────────────────────────────────────────────────────

    /**
     * The system was renamed from guidance to flight stabilization.  What a
     * profile stores keeps the names it was first stored under, so a build
     * from either side of the rename reads the other's profiles and queue.
     */
    @Test
    fun profileCodec_flightStabilizationKeepsItsStoredNames() {
        assertEquals("GUIDANCE", ConfigGroup.FLIGHT_STABILIZATION.storedName)
        val p = RocketProfile.makeDefault("A · b", 1_700_000_000_000).copy(
            flightStabilizationEnabled = true,
            pnFlightStabilizationLaw = 1,
            pendingGroups = listOf("GUIDANCE"),
        )
        val json = RocketProfileCodec.encode(p)
        assertTrue(json.contains("\"guidanceEnabled\":true"), json)
        assertTrue(json.contains("\"pnGuidanceLaw\":1"), json)
        assertTrue(json.contains("\"pendingGroups\":[\"GUIDANCE\"]"), json)
        assertFalse(json.contains("lightStabilization"), json)

        val back = assertNotNull(RocketProfileCodec.decode(json, 0))
        assertTrue(back.flightStabilizationEnabled)
        assertEquals(1, back.pnFlightStabilizationLaw)
        assertEquals(listOf(ConfigGroup.FLIGHT_STABILIZATION), back.pendingConfigGroups)
        assertEquals(listOf("GUIDANCE"), ConfigGroups.union(emptyList(), listOf(ConfigGroup.FLIGHT_STABILIZATION)))
    }

    @Test
    fun profileCodec_roundTripsTheNewFields_andToleratesTheirAbsence() {
        val rid = UUID.randomUUID()
        val p = RocketProfile.makeDefault("A · b", 1_700_000_000_000).copy(
            rocketId = rid,
            pendingGroups = listOf("PID", "SOMETHING_NEWER", "PYRO"),
            boardReadAtMs = 1_700_000_123_000,
        )
        val json = RocketProfileCodec.encode(p)
        assertTrue(json.contains("\"rocketId\":\"${rid.toString().uppercase()}\""), json)
        val back = assertNotNull(RocketProfileCodec.decode(json, 0))
        assertEquals(rid, back.rocketId)
        assertEquals(listOf("PID", "SOMETHING_NEWER", "PYRO"), back.pendingGroups, "unknown names round-trip")
        assertEquals(listOf(ConfigGroup.PID, ConfigGroup.PYRO), back.pendingConfigGroups)
        assertEquals(1_700_000_123_000, back.boardReadAtMs)

        // A profile written before rockets: no keys, the defaults.
        val old = assertNotNull(RocketProfileCodec.decode("""{"name":"Old"}""", 0))
        assertNull(old.rocketId)
        assertTrue(old.pendingGroups.isEmpty())
        assertNull(old.boardReadAtMs)
        // nil keys are omitted, as iOS Codable does.
        val bare = RocketProfileCodec.encode(RocketProfile.makeDefault("x", 0))
        assertFalse(bare.contains("rocketId"))
        assertFalse(bare.contains("boardReadAt"))
    }

    @Test
    fun rocketCodec_roundTrips_inAppleReferenceSeconds() {
        val r = Rocket(
            id = UUID.randomUUID(), name = "Atlas", notes = "n",
            createdAtMs = 978_307_200_000 + 5_000, updatedAtMs = 978_307_200_000 + 6_000,
            drogueRateFps = 61.0, mainRateFps = 13.0, mainDeployAltAglFt = 650.0,
        )
        val json = RocketCodec.encode(r)
        assertTrue(json.contains("\"createdAt\":5.0"), json)
        assertTrue(json.contains("\"id\":\"${r.id.toString().uppercase()}\""), json)
        assertEquals(r, RocketCodec.decode(json, 0))
        val minimal = assertNotNull(RocketCodec.decode("""{"id":"${r.id}","name":"M"}""", 42))
        assertEquals(60.0, minimal.drogueRateFps)
        assertNull(RocketCodec.decode("""{"name":"no id"}""", 0))
    }
}

/** docs/plans/rockets-and-devices.md, "Config groups": every field, exactly once. */
class ConfigGroupsTest {

    private val nonGroupFields = setOf(
        "id", "name", "notes", "createdAtMs", "updatedAtMs", "lastUsedUnitID", "rocketId",
        "pendingGroups", "boardReadAtMs",
        // Recovery: app-only, never sent (now on the Rocket).
        // (ballisticDragK was dropped 2026-11-27: the live coast uses a fixed k.)
        "drogueRateFps", "mainRateFps", "mainDeployAltAglFt",
        // Calibrations keep their own board-tagged rule.
        "magCal", "sensorCal",
    )

    /** The spec's table: field → its group, and an edit of that field alone. */
    private val edits: Map<String, Pair<ConfigGroup, (RocketProfile) -> RocketProfile>> = mapOf(
        "servoBias1" to (ConfigGroup.SERVO to { p -> p.copy(servoBias1 = 7) }),
        "servoBias2" to (ConfigGroup.SERVO to { p -> p.copy(servoBias2 = 7) }),
        "servoBias3" to (ConfigGroup.SERVO to { p -> p.copy(servoBias3 = 7) }),
        "servoBias4" to (ConfigGroup.SERVO to { p -> p.copy(servoBias4 = 7) }),
        "servoHz" to (ConfigGroup.SERVO to { p -> p.copy(servoHz = 50) }),
        "servoMinUs" to (ConfigGroup.SERVO to { p -> p.copy(servoMinUs = 900) }),
        "servoMaxUs" to (ConfigGroup.SERVO to { p -> p.copy(servoMaxUs = 2100) }),
        "finTravelDeg" to (ConfigGroup.SERVO to { p -> p.copy(finTravelDeg = 90f) }),
        "pidKp" to (ConfigGroup.PID to { p -> p.copy(pidKp = 0.5f) }),
        "pidKi" to (ConfigGroup.PID to { p -> p.copy(pidKi = 0.5f) }),
        "pidKd" to (ConfigGroup.PID to { p -> p.copy(pidKd = 0.5f) }),
        "pidMinCmd" to (ConfigGroup.PID to { p -> p.copy(pidMinCmd = -5f) }),
        "pidMaxCmd" to (ConfigGroup.PID to { p -> p.copy(pidMaxCmd = 5f) }),
        "servoControlEnabled" to (ConfigGroup.SERVO_ENABLE to { p -> p.copy(servoControlEnabled = false) }),
        "gainScheduleEnabled" to (ConfigGroup.GAIN_SCHEDULE to { p -> p.copy(gainScheduleEnabled = false) }),
        "useAngleControl" to (ConfigGroup.ROLL_CONTROL to { p -> p.copy(useAngleControl = true) }),
        "rollDelayMs" to (ConfigGroup.ROLL_CONTROL to { p -> p.copy(rollDelayMs = 250) }),
        "rateCapDps" to (ConfigGroup.ROLL_CONTROL to { p -> p.copy(rateCapDps = 90f) }),
        "kpAngle" to (ConfigGroup.ROLL_CONTROL to { p -> p.copy(kpAngle = 3f) }),
        "integralSepThreshold" to (ConfigGroup.ROLL_CONTROL to { p -> p.copy(integralSepThreshold = 100f) }),
        "rollMinSpeedMps" to (ConfigGroup.ROLL_CONTROL to { p -> p.copy(rollMinSpeedMps = 20f) }),
        "rollWaypoints" to (ConfigGroup.ROLL_PROFILE to { p ->
            p.copy(rollWaypoints = listOf(ProfileRollWaypoint(timeSeconds = 1f, angleDeg = 90f)))
        }),
        "flightStabilizationEnabled" to (ConfigGroup.FLIGHT_STABILIZATION to { p -> p.copy(flightStabilizationEnabled = true) }),
        "pnNavGain" to (ConfigGroup.FLIGHT_STABILIZATION to { p -> p.copy(pnNavGain = 3f) }),
        "pnMaxAccel" to (ConfigGroup.FLIGHT_STABILIZATION to { p -> p.copy(pnMaxAccel = 30f) }),
        "pnAccelToFin" to (ConfigGroup.FLIGHT_STABILIZATION to { p -> p.copy(pnAccelToFin = 2f) }),
        "pnMaxFinDeg" to (ConfigGroup.FLIGHT_STABILIZATION to { p -> p.copy(pnMaxFinDeg = 10f) }),
        "pnMinSpeed" to (ConfigGroup.FLIGHT_STABILIZATION to { p -> p.copy(pnMinSpeed = 25f) }),
        "pnCoastDelayMs" to (ConfigGroup.FLIGHT_STABILIZATION to { p -> p.copy(pnCoastDelayMs = 100) }),
        "pnTargetAltM" to (ConfigGroup.FLIGHT_STABILIZATION to { p -> p.copy(pnTargetAltM = 300f) }),
        "pnTargetMode" to (ConfigGroup.FLIGHT_STABILIZATION to { p -> p.copy(pnTargetMode = 1) }),
        "pnTargetE" to (ConfigGroup.FLIGHT_STABILIZATION to { p -> p.copy(pnTargetE = 5f) }),
        "pnTargetN" to (ConfigGroup.FLIGHT_STABILIZATION to { p -> p.copy(pnTargetN = 5f) }),
        "pnKpPos" to (ConfigGroup.FLIGHT_STABILIZATION to { p -> p.copy(pnKpPos = 1f) }),
        "pnKdVel" to (ConfigGroup.FLIGHT_STABILIZATION to { p -> p.copy(pnKdVel = 1f) }),
        "pnFlightStabilizationLaw" to (ConfigGroup.FLIGHT_STABILIZATION to { p -> p.copy(pnFlightStabilizationLaw = 1) }),
        "pnTiltLimitBoostDeg" to (ConfigGroup.FLIGHT_STABILIZATION to { p -> p.copy(pnTiltLimitBoostDeg = 25f) }),
        "pnTiltLimitCoastDeg" to (ConfigGroup.FLIGHT_STABILIZATION to { p -> p.copy(pnTiltLimitCoastDeg = 25f) }),
        "finRingMode" to (ConfigGroup.FIN_LAYOUT to { p -> p.copy(finRingMode = 1) }),
        "finServoAtSlot" to (ConfigGroup.FIN_LAYOUT to { p -> p.copy(finServoAtSlot = listOf(2, 1, 3, 4)) }),
        "finReverse" to (ConfigGroup.FIN_LAYOUT to { p -> p.copy(finReverse = listOf(true, false, false, false)) }),
        "finRollReverse" to (ConfigGroup.FIN_LAYOUT to { p ->
            p.copy(finRollReverse = listOf(false, true, false, false))
        }),
        "cameraType" to (ConfigGroup.CAMERA to { p -> p.copy(cameraType = 1) }),
        "imuOrientSetting" to (ConfigGroup.IMU_ORIENT to { p -> p.copy(imuOrientSetting = 5) }),
        "imuRateHz" to (ConfigGroup.IMU_RATE to { p -> p.copy(imuRateHz = 960) }),
        "gnssLogSetting" to (ConfigGroup.GNSS_LOG to { p -> p.copy(gnssLogSetting = RocketProfile.GNSS_LOG_REDUCED) }),
        "antennaOffsetKnown" to (ConfigGroup.ANTENNA_OFFSET to { p -> p.copy(antennaOffsetKnown = true) }),
        "antennaXMm" to (ConfigGroup.ANTENNA_OFFSET to { p -> p.copy(antennaXMm = 10) }),
        "antennaYMm" to (ConfigGroup.ANTENNA_OFFSET to { p -> p.copy(antennaYMm = 10) }),
        "antennaZMm" to (ConfigGroup.ANTENNA_OFFSET to { p -> p.copy(antennaZMm = 10) }),
        "pyro1Enabled" to (ConfigGroup.PYRO to { p -> p.copy(pyro1Enabled = true) }),
        "pyro1TriggerMode" to (ConfigGroup.PYRO to { p -> p.copy(pyro1TriggerMode = 1) }),
        "pyro1TriggerValue" to (ConfigGroup.PYRO to { p -> p.copy(pyro1TriggerValue = 3f) }),
        "pyro2Enabled" to (ConfigGroup.PYRO to { p -> p.copy(pyro2Enabled = true) }),
        "pyro2TriggerMode" to (ConfigGroup.PYRO to { p -> p.copy(pyro2TriggerMode = 1) }),
        "pyro2TriggerValue" to (ConfigGroup.PYRO to { p -> p.copy(pyro2TriggerValue = 3f) }),
        "pyro3Enabled" to (ConfigGroup.PYRO to { p -> p.copy(pyro3Enabled = true) }),
        "pyro3TriggerMode" to (ConfigGroup.PYRO to { p -> p.copy(pyro3TriggerMode = 1) }),
        "pyro3TriggerValue" to (ConfigGroup.PYRO to { p -> p.copy(pyro3TriggerValue = 3f) }),
        "pyro4Enabled" to (ConfigGroup.PYRO to { p -> p.copy(pyro4Enabled = true) }),
        "pyro4TriggerMode" to (ConfigGroup.PYRO to { p -> p.copy(pyro4TriggerMode = 1) }),
        "pyro4TriggerValue" to (ConfigGroup.PYRO to { p -> p.copy(pyro4TriggerValue = 3f) }),
        // cmd 34's tail: the ascent channels' tilt limits and floors.
        "pyro1MaxTiltDeg" to (ConfigGroup.PYRO to { p -> p.copy(pyro1MaxTiltDeg = 30) }),
        "pyro2MaxTiltDeg" to (ConfigGroup.PYRO to { p -> p.copy(pyro2MaxTiltDeg = 30) }),
        "pyro3MaxTiltDeg" to (ConfigGroup.PYRO to { p -> p.copy(pyro3MaxTiltDeg = 30) }),
        "pyro4MaxTiltDeg" to (ConfigGroup.PYRO to { p -> p.copy(pyro4MaxTiltDeg = 30) }),
        "pyro1MaxTiltEverDeg" to (ConfigGroup.PYRO to { p -> p.copy(pyro1MaxTiltEverDeg = 70) }),
        "pyro2MaxTiltEverDeg" to (ConfigGroup.PYRO to { p -> p.copy(pyro2MaxTiltEverDeg = 70) }),
        "pyro3MaxTiltEverDeg" to (ConfigGroup.PYRO to { p -> p.copy(pyro3MaxTiltEverDeg = 70) }),
        "pyro4MaxTiltEverDeg" to (ConfigGroup.PYRO to { p -> p.copy(pyro4MaxTiltEverDeg = 70) }),
        "pyro1MinHeightM" to (ConfigGroup.PYRO to { p -> p.copy(pyro1MinHeightM = 30f) }),
        "pyro2MinHeightM" to (ConfigGroup.PYRO to { p -> p.copy(pyro2MinHeightM = 30f) }),
        "pyro3MinHeightM" to (ConfigGroup.PYRO to { p -> p.copy(pyro3MinHeightM = 30f) }),
        "pyro4MinHeightM" to (ConfigGroup.PYRO to { p -> p.copy(pyro4MinHeightM = 30f) }),
        "pyro1MinClimbMps" to (ConfigGroup.PYRO to { p -> p.copy(pyro1MinClimbMps = 30f) }),
        "pyro2MinClimbMps" to (ConfigGroup.PYRO to { p -> p.copy(pyro2MinClimbMps = 30f) }),
        "pyro3MinClimbMps" to (ConfigGroup.PYRO to { p -> p.copy(pyro3MinClimbMps = 30f) }),
        "pyro4MinClimbMps" to (ConfigGroup.PYRO to { p -> p.copy(pyro4MinClimbMps = 30f) }),
        // ... and delay until predicted tilt, its toggle and both values.
        "pyro1UntilTiltOn" to (ConfigGroup.PYRO to { p -> p.copy(pyro1UntilTiltOn = true) }),
        "pyro2UntilTiltOn" to (ConfigGroup.PYRO to { p -> p.copy(pyro2UntilTiltOn = true) }),
        "pyro3UntilTiltOn" to (ConfigGroup.PYRO to { p -> p.copy(pyro3UntilTiltOn = true) }),
        "pyro4UntilTiltOn" to (ConfigGroup.PYRO to { p -> p.copy(pyro4UntilTiltOn = true) }),
        "pyro1UntilTiltDeg" to (ConfigGroup.PYRO to { p -> p.copy(pyro1UntilTiltDeg = 12) }),
        "pyro2UntilTiltDeg" to (ConfigGroup.PYRO to { p -> p.copy(pyro2UntilTiltDeg = 12) }),
        "pyro3UntilTiltDeg" to (ConfigGroup.PYRO to { p -> p.copy(pyro3UntilTiltDeg = 12) }),
        "pyro4UntilTiltDeg" to (ConfigGroup.PYRO to { p -> p.copy(pyro4UntilTiltDeg = 12) }),
        "pyro1UntilMaxDelayS" to (ConfigGroup.PYRO to { p -> p.copy(pyro1UntilMaxDelayS = 20f) }),
        "pyro2UntilMaxDelayS" to (ConfigGroup.PYRO to { p -> p.copy(pyro2UntilMaxDelayS = 20f) }),
        "pyro3UntilMaxDelayS" to (ConfigGroup.PYRO to { p -> p.copy(pyro3UntilMaxDelayS = 20f) }),
        "pyro4UntilMaxDelayS" to (ConfigGroup.PYRO to { p -> p.copy(pyro4UntilMaxDelayS = 20f) }),
    )

    private val base = RocketProfile.makeDefault("base", 0)

    /** A new profile field has to be put in a group (or named app-only) here. */
    @Test
    fun everyProfileFieldIsInExactlyOneGroupOrIsNoGroup() {
        val declared = RocketProfile::class.java.declaredFields
            .filterNot { Modifier.isStatic(it.modifiers) }
            .map { it.name }
            .toSet()
        assertEquals(declared, nonGroupFields + edits.keys)
        assertTrue(nonGroupFields.intersect(edits.keys).isEmpty())
        assertEquals(ConfigGroup.entries.toSet(), edits.values.map { it.first }.toSet(), "no group is empty")
    }

    @Test
    fun compare_seesEveryFieldOfItsGroup_andNoOther() {
        for ((field, e) in edits) {
            val (group, edit) = e
            val edited = edit(base)
            assertFalse(ConfigGroups.same(base, edited, group), field)
            assertEquals(listOf(group), ConfigGroups.changed(base, edited), field)
        }
        // App-only and identity fields are no group.
        val appOnly = base.copy(
            name = "n", notes = "x", drogueRateFps = 1.0, lastUsedUnitID = "u",
            pendingGroups = listOf("PID"), boardReadAtMs = 5,
            magCal = MagCalData(1, 2, 3, 4f, 5f, "u", 0),
        )
        assertTrue(ConfigGroups.changed(base, appOnly).isEmpty())
        // Waypoint ids are bookkeeping.
        val wp = ProfileRollWaypoint(timeSeconds = 1f, angleDeg = 2f)
        assertTrue(
            ConfigGroups.same(
                base.copy(rollWaypoints = listOf(wp)),
                base.copy(rollWaypoints = listOf(wp.copy(id = UUID.randomUUID()))),
                ConfigGroup.ROLL_PROFILE,
            ),
        )
    }

    @Test
    fun copy_carriesEveryFieldOfItsGroup_andNoOther() {
        // Every field edited at once.
        val all = edits.values.fold(base) { p, (_, edit) -> edit(p) }
        assertEquals(ConfigGroup.entries, ConfigGroups.changed(base, all))
        for (g in ConfigGroup.entries) {
            val copied = ConfigGroups.copy(g, from = all, to = base)
            assertEquals(listOf(g), ConfigGroups.changed(base, copied), "$g copies only its own fields")
            assertTrue(ConfigGroups.same(copied, all, g), "$g copies all of its fields")
        }
        for ((field, e) in edits) {
            val (group, edit) = e
            val edited = edit(base)
            assertEquals(edited, ConfigGroups.copy(group, from = edited, to = base), field)
            assertEquals(base, ConfigGroups.copy(group, from = base, to = edited), field)
        }
    }

    @Test
    fun everyAdoptionLabelHasItsGroup() {
        val labels = mapOf(
            ActiveRocketSyncer.GROUP_SERVO_TRIM to ConfigGroup.SERVO,
            ActiveRocketSyncer.GROUP_SERVO_TIMING to ConfigGroup.SERVO,
            ActiveRocketSyncer.GROUP_SERVO_TRIM_24 to ConfigGroup.SERVO,
            ActiveRocketSyncer.GROUP_FIN_TRAVEL to ConfigGroup.SERVO,
            ActiveRocketSyncer.GROUP_PID_GAINS to ConfigGroup.PID,
            ActiveRocketSyncer.GROUP_SERVO_CONTROL to ConfigGroup.SERVO_ENABLE,
            ActiveRocketSyncer.GROUP_GAIN_SCHEDULE to ConfigGroup.GAIN_SCHEDULE,
            ActiveRocketSyncer.GROUP_ROLL_CONTROL to ConfigGroup.ROLL_CONTROL,
            ActiveRocketSyncer.GROUP_ROLL_PROFILE to ConfigGroup.ROLL_PROFILE,
            ActiveRocketSyncer.GROUP_FLIGHT_STABILIZATION_ENABLE to ConfigGroup.FLIGHT_STABILIZATION,
            ActiveRocketSyncer.GROUP_FLIGHT_STABILIZATION_PARAMS to ConfigGroup.FLIGHT_STABILIZATION,
            ActiveRocketSyncer.GROUP_FIN_LAYOUT to ConfigGroup.FIN_LAYOUT,
            ActiveRocketSyncer.GROUP_CAMERA to ConfigGroup.CAMERA,
            ActiveRocketSyncer.GROUP_IMU_ORIENTATION to ConfigGroup.IMU_ORIENT,
            ActiveRocketSyncer.GROUP_IMU_RATE to ConfigGroup.IMU_RATE,
            ActiveRocketSyncer.GROUP_GNSS_LOG to ConfigGroup.GNSS_LOG,
            ActiveRocketSyncer.GROUP_ANTENNA_OFFSET to ConfigGroup.ANTENNA_OFFSET,
            "Pyro 1" to ConfigGroup.PYRO,
            "Pyro 4" to ConfigGroup.PYRO,
        )
        for ((label, g) in labels) assertEquals(g, ConfigGroups.ofAdoptionLabel(label), label)
        assertNull(ConfigGroups.ofAdoptionLabel("Something else"))
    }

    /** The pure precedence rule with groups kept: their fields and names stay out. */
    @Test
    fun adopt_keepsTheKeptGroups() {
        val p = base.copy(pidKp = 0.5f, pyro2Enabled = true, imuRateHz = 0)
        val cfg = com.tinkerbug.tinkerrocket.protocol.RocketConfig(
            servoBias1 = 0, servoHz = 333, servoMinUs = 1000, servoMaxUs = 2000,
            pidKp = 0.08f, pidKi = p.pidKi, pidKd = p.pidKd, pidMinCmd = p.pidMinCmd, pidMaxCmd = p.pidMaxCmd,
            servoEnabled = true, gainScheduleEnabled = true, useAngleControl = false, rollDelayMs = 0,
            rateCapDps = p.rateCapDps, kpAngle = p.kpAngle, integralSepThreshold = p.integralSepThreshold,
            rollGainsReported = true, flightStabilizationEnabled = false, cameraType = 2,
            imuOrientSetting = 0xFF, imuRateHz = 1920,
            pyro1Enabled = false, pyro1TriggerMode = 0, pyro1TriggerValue = 1f,
            pyro2Enabled = false, pyro2TriggerMode = 0, pyro2TriggerValue = 100f,
            pyro3Enabled = false, pyro3TriggerMode = 0, pyro3TriggerValue = 0f,
            pyro4Enabled = false, pyro4TriggerMode = 0, pyro4TriggerValue = 0f,
        )
        val plain = ActiveRocketSyncer.adopt(p, cfg)
        assertTrue(ActiveRocketSyncer.GROUP_PID_GAINS in plain.changed)
        val kept = ActiveRocketSyncer.adopt(p, cfg, keep = setOf(ConfigGroup.PID, ConfigGroup.PYRO))
        assertEquals(0.5f, kept.profile.pidKp)
        assertTrue(kept.profile.pyro2Enabled)
        assertEquals(1920, kept.profile.imuRateHz, "the rest is still read")
        assertEquals(listOf(ActiveRocketSyncer.GROUP_IMU_RATE), kept.changed)
    }
}

/**
 * docs/plans/rockets-and-devices.md, "When a board connects": pending groups,
 * protected groups, and the board leaving its rocket while attached.  The
 * waiting, first-read and move cases are in ActiveRocketSyncerTest.
 */
class RocketSyncTest {

    private class Rig(
        val syncer: ActiveRocketSyncer,
        val session: DeviceSession,
        val fw: FakeFirmware,
        val store: RocketProfileStore,
        val rocket: Rocket,
        val setId: UUID,
    ) {
        fun sent(): List<Int> = fw.commandFrames.map { it[0].toInt() }
        fun adopted(): List<String> =
            (syncer.syncState.value as? ActiveRocketSyncer.SyncState.Adopted)?.groups.orEmpty()
    }

    /** boardA in "Atlas", its set read before (the board has flown it). */
    private fun TestScope.rig(): Rig {
        val fw = FakeFirmware(backgroundScope).apply {
            configIdentityJson =
                """{"type":"config_identity","uid":"boardA","un":"Atlas","nid":5,"rid":1,"dt":"R"}"""
        }
        val session = DeviceSession(
            scope = backgroundScope, transport = fw, connectedDeviceName = "TR-R-Atlas",
            clock = { currentTime },
        )
        session.start()
        runCurrent()
        val store = RocketProfileStore(tempDir("sync"), MemProfileStorage()) { currentTime }
        val rocket = store.addRocket("Atlas")
        val set = assertNotNull(store.moveBoard("boardA", rocket.id))
        store.update(set.id) { it.copy(boardReadAtMs = 0L) }
        return Rig(ActiveRocketSyncer(backgroundScope), session, fw, store, rocket, set.id)
    }

    private fun Rig.connect(scope: TestScope) {
        syncer.attach(session, store)
        scope.advanceTimeBy(1100)
        scope.runCurrent()
    }

    @Test
    fun pendingGroups_areSentAtConnect_andKeptAgainstTheReadback() = runTest {
        val r = rig()
        r.store.updateOffline(r.setId) { it.copy(pidKp = 0.5f, pyro2Enabled = true) }
        assertEquals(listOf("PID", "PYRO"), r.store.profile(r.setId)?.pendingGroups)

        r.connect(this)

        val set = assertNotNull(r.store.profile(r.setId))
        assertEquals(0.5f, set.pidKp, "the offline edit wins over the board's 0.08")
        assertTrue(set.pyro2Enabled)
        assertEquals(1920, set.imuRateHz, "every other group is still read")
        val config = r.sent().filter { it in listOf(12, 13, 14, 22, 31, 26, 65, 66, 33, 64, 67, 79, 81, 34) }
        assertEquals(listOf(13, 34), config, "exactly the pending groups, in wire order")
        val pid = r.fw.commandFrames.first { it[0].toInt() == 13 }
        assertContentEquals(
            Commands.pidConfig(kp = 0.5f, ki = set.pidKi, kd = set.pidKd, minCmd = set.pidMinCmd, maxCmd = set.pidMaxCmd),
            pid,
        )
        assertTrue(set.pendingGroups.isEmpty(), "sent: nothing owed")
        assertTrue(set.boardReadAtMs!! > 0L, "read (and sent) now")
        assertEquals(listOf(ConfigGroup.PID, ConfigGroup.PYRO), r.syncer.sentOfflineGroups.value)
        val adopted = r.adopted()
        assertTrue(ActiveRocketSyncer.GROUP_IMU_RATE in adopted, "$adopted")
        assertFalse(ActiveRocketSyncer.GROUP_PID_GAINS in adopted, "$adopted")
        assertTrue(adopted.none { it.startsWith("Pyro") }, "$adopted")
    }

    /**
     * #1775 meets the offline queue: a pyro config the rocket would refuse
     * (an altitude trigger under 30 m) is not sent at connect, stays owed,
     * and the state says so; the rest of the queue goes. (iOS twin.)
     */
    @Test
    fun aQueuedPyroConfigTheRocketWouldRefuse_staysQueuedAndSaysSo() = runTest {
        val r = rig()
        r.store.updateOffline(r.setId) {
            it.copy(pidKp = 0.5f, pyro2Enabled = true, pyro2TriggerMode = 1, pyro2TriggerValue = 10f)
        }

        r.connect(this)

        val set = assertNotNull(r.store.profile(r.setId))
        val config = r.sent().filter { it in listOf(12, 13, 14, 22, 31, 26, 65, 66, 33, 64, 67, 79, 81, 34) }
        assertEquals(listOf(13), config, "the PID frame only: the pyro config is held back")
        assertEquals(listOf("PYRO"), set.pendingGroups, "still owed")
        assertEquals(10f, set.pyro2TriggerValue, "the edit is kept, not replaced by the board's")
        assertEquals(listOf(ConfigGroup.PID), r.syncer.sentOfflineGroups.value)
        assertEquals(
            ActiveRocketSyncer.SyncState.Failed(com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule.notSentText(2)),
            r.syncer.syncState.value,
        )
    }

    /**
     * A whole-rocket firmware update holds every send while the two computers
     * may disagree (docs/plans/rocket-firmware-bundle.md): the offline edits
     * stay owed, Send All sends nothing, the state says why, and once the
     * update has finished the held edits go out. (iOS twin:
     * testAFirmwareUpdateHoldsOfflineEditsUntilItFinishes.)
     */
    @Test
    fun aFirmwareUpdateHoldsOfflineEditsUntilItFinishes() = runTest {
        val r = rig()
        r.store.updateOffline(r.setId) { it.copy(pidKp = 0.55f) }
        var held = true
        r.syncer.settingsHold = { held }
        fun config() = r.sent().filter { it in listOf(12, 13, 14, 22, 31, 26, 65, 66, 33, 64, 67, 79, 81, 34) }

        r.connect(this)

        assertTrue(config().isEmpty(), "nothing is sent while held: ${config()}")
        val during = assertNotNull(r.store.profile(r.setId))
        assertEquals(0.55f, during.pidKp, "the edit is kept, not replaced by the board's")
        assertEquals(listOf("PID"), during.pendingGroups, "still owed")
        assertEquals(ActiveRocketSyncer.SyncState.Failed(ActiveRocketSyncer.HELD_TEXT), r.syncer.syncState.value)

        r.syncer.pushProfileToRocket()
        runCurrent()
        assertTrue(config().isEmpty(), "Send All sends nothing while held: ${config()}")
        assertEquals(ActiveRocketSyncer.SyncState.Failed(ActiveRocketSyncer.HELD_TEXT), r.syncer.syncState.value)

        held = false
        r.syncer.resumeAfterHold("boardA")
        runCurrent()
        assertEquals(listOf(13), config(), "the held PID edit goes out")
        assertTrue(assertNotNull(r.store.profile(r.setId)).pendingGroups.isEmpty())
        assertTrue(r.syncer.syncState.value != ActiveRocketSyncer.SyncState.Failed(ActiveRocketSyncer.HELD_TEXT))
    }

    /** Another board's update finishing is not this one's to resume. */
    @Test
    fun resumeAfterHold_isForTheAttachedBoardOnly() = runTest {
        val r = rig()
        r.store.updateOffline(r.setId) { it.copy(pidKp = 0.55f) }
        var held = true
        r.syncer.settingsHold = { held }
        r.connect(this)
        held = false
        r.syncer.resumeAfterHold("otherBoard")
        runCurrent()
        assertEquals(listOf("PID"), assertNotNull(r.store.profile(r.setId)).pendingGroups)
        assertTrue(r.sent().none { it == 13 }, "${r.sent()}")
    }

    /**
     * The board's later reports of what was just sent — the orientation
     * frame, the camera from the flight computer, the #915 report groups —
     * carry its OLD values; for the rest of the attach they do not come back.
     */
    @Test
    fun groupsSentThisAttach_surviveTheLateOneShots() = runTest {
        val r = rig()
        r.fw.configPyroJson =
            """{"type":"config_pyro","p1e":true,"p1m":0,"p1v":1.0,"p2e":false,"p2m":1,""" +
                """"p2v":100.0,"p3e":false,"p3m":0,"p3v":0.0,"p4e":false,"p4m":0,"p4v":0.0,""" +
                """"src":"fc","fnv":true,"camt":2,"camsrc":"oc"}"""
        r.store.updateOffline(r.setId) {
            it.copy(imuOrientSetting = 5, cameraType = 1, servoBias2 = 33)
        }

        r.connect(this)
        val cfg = assertNotNull(r.session.rocketConfig.value)
        assertNull(cfg.imuOrientSetting, "the orientation one-shot is armed")
        assertTrue(cfg.configReportGroupsMissing, "the extras one-shot is armed")
        assertTrue(listOf(12, 33, 64).all { it in r.sent() }, "${r.sent()}")

        // The board's old values arrive.
        r.fw.emitTelemetryJson("""{"type":"imu_orient","name":"+X","mode":1,"set":255}""")
        r.fw.emitTelemetryJson(
            """{"type":"config_pyro","p1e":true,"p1m":0,"p1v":1.0,"p2e":false,"p2m":1,""" +
                """"p2v":100.0,"p3e":false,"p3m":0,"p3v":0.0,"p4e":false,"p4m":0,"p4v":0.0,""" +
                """"src":"fc","fnv":true,"camt":2,"camsrc":"fc","camfnv":true}""",
        )
        r.fw.emitTelemetryJson(
            """{"type":"config_servo","sb2":40,"sb3":0,"sb4":0,"fmn":-60.00,"fmx":60.00,""" +
                """"faz":[0.0,90.0,180.0,270.0],"frv":0,"frrv":0,"snd":true}""",
        )
        r.fw.emitTelemetryJson(
            """{"type":"config_guid","gng":3.00,"gma":30.0,"gaf":0.50,"gmf":15.0,"gms":30.0,""" +
                """"gcd":0,"gtm":0,"gte":0.0,"gtn":0.0,"gta":0.0,"gkp":0.00,"gkd":0.00,"glw":0}""",
        )
        r.fw.emitTelemetryJson("""{"type":"config_roll","n":0,"wp":[]}""")
        runCurrent()

        val set = assertNotNull(r.store.profile(r.setId))
        assertEquals(5, set.imuOrientSetting, "orientation: what was sent stands")
        assertEquals(1, set.cameraType, "camera: what was sent stands")
        assertEquals(33, set.servoBias2, "servo: what was sent stands")
        assertEquals(3.0f, set.pnNavGain, "a group not sent is still taken from the report")
        val adopted = r.adopted()
        assertFalse(ActiveRocketSyncer.GROUP_IMU_ORIENTATION in adopted, "$adopted")
        assertFalse(ActiveRocketSyncer.GROUP_CAMERA in adopted, "$adopted")
        assertFalse(ActiveRocketSyncer.GROUP_SERVO_TRIM_24 in adopted, "$adopted")
        assertTrue(ActiveRocketSyncer.GROUP_FLIGHT_STABILIZATION_PARAMS in adopted, "$adopted")
    }

    /** A live edit is a group sent this attach too: the late orientation report does not undo it. */
    @Test
    fun aLiveEdit_beatsTheLateOrientationReport() = runTest {
        val r = rig()
        r.connect(this)
        assertNull(r.session.rocketConfig.value?.imuOrientSetting, "the orientation one-shot is armed")
        r.store.update(r.setId) { it.copy(imuOrientSetting = 7) }
        r.syncer.pushGroup(ConfigGroup.IMU_ORIENT)
        runCurrent()
        assertTrue(64 in r.sent())

        r.fw.emitTelemetryJson("""{"type":"imu_orient","name":"+X","mode":1,"set":255}""")
        runCurrent()
        assertEquals(7, r.store.profile(r.setId)?.imuOrientSetting)
    }

    /**
     * Moved while attached into a rocket it has never flown: its new set is
     * read — and for a group sent this attach, "read" is what the board holds
     * now (the set it left), not the readback from before the send.
     */
    @Test
    fun aMoveIntoANewRocket_carriesWhatWasSentThisAttach() = runTest {
        val r = rig()
        r.connect(this)
        r.store.update(r.setId) { it.copy(pidKp = 0.5f) }
        r.syncer.pushGroup(ConfigGroup.PID)
        runCurrent()

        val fresh = r.store.addRocket("Fresh")
        r.store.moveBoard("boardA", fresh.id)
        runCurrent()

        val moved = assertNotNull(r.store.settings(fresh.id, "boardA"))
        assertEquals(moved.id, r.syncer.boundSettingsId.value)
        assertEquals(moved.id, r.store.activeId.value)
        assertEquals(0.5f, moved.pidKp, "what the board holds now, not the connect-time 0.08")
        assertEquals(1920, moved.imuRateHz, "the rest is read from the board")
        assertNotNull(moved.boardReadAtMs)
        assertIs<ActiveRocketSyncer.SyncState.Synced>(r.syncer.syncState.value)
        assertTrue(r.syncer.sentOfflineGroups.value.isEmpty(), "a new set is read, nothing sent")
    }

    /** Removed from its rocket while connected: the board waits for one, and nothing is sent. */
    @Test
    fun removingTheAttachedBoardFromItsRocket_waitsForARocket() = runTest {
        val r = rig()
        r.connect(this)
        assertEquals(r.setId, r.syncer.boundSettingsId.value)

        r.store.removeBoard("boardA", r.rocket.id)
        runCurrent()

        assertIs<ActiveRocketSyncer.SyncState.NeedsRocket>(r.syncer.syncState.value)
        assertNull(r.syncer.boundSettingsId.value)
        val before = r.fw.commandFrames.size
        r.syncer.pushGroup(ConfigGroup.PID)
        runCurrent()
        assertEquals(before, r.fw.commandFrames.size)
    }

    /** An offline edit of the board's set in ANOTHER rocket waits for a move there. */
    @Test
    fun anEditInAnotherRocket_isNotSentToTheBoardFlyingElsewhere() = runTest {
        val r = rig()
        val other = r.store.addRocket("Other")
        val there = assertNotNull(r.store.addBoard("boardA", other.id))
        r.store.updateOffline(there.id) { it.copy(pidKp = 0.9f) }

        r.connect(this)

        assertTrue(13 !in r.sent(), "the board flies Atlas: Other's edit is not sent")
        assertEquals(listOf("PID"), r.store.profile(there.id)?.pendingGroups, "still owed there")
        assertEquals(r.setId, r.store.activeId.value)
    }

    @Test
    fun antennaPending_isSentAndTheLateAntennaAdoptNeverArms() = runTest {
        val r = rig()
        r.fw.configJson = FakeFirmware.DEFAULT_CONFIG_JSON.removeSuffix("}") +
            ""","antk":1,"antx":10,"anty":20,"antz":30,"antsrc":"oc"}"""
        r.store.updateOffline(r.setId) { it.withAntennaOffset(AntennaOffset(true, 50, 60, 70)) }

        r.connect(this)
        r.fw.emitTelemetryJson(
            FakeFirmware.DEFAULT_CONFIG_JSON.removeSuffix("}") +
                ""","antk":1,"antx":10,"anty":20,"antz":30,"antsrc":"fc"}""",
        )
        runCurrent()

        assertTrue(81 in r.sent())
        assertEquals(AntennaOffset(true, 50, 60, 70), r.store.profile(r.setId)?.antennaOffset)
        assertFalse(ActiveRocketSyncer.GROUP_ANTENNA_OFFSET in r.adopted())
    }
}
