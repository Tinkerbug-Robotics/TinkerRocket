package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.AntennaOffset
import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.protocol.CameraTypeSource
import com.tinkerbug.tinkerrocket.protocol.Commands
import com.tinkerbug.tinkerrocket.protocol.FlightStabilizationRateTilt
import com.tinkerbug.tinkerrocket.protocol.FlightStabilizationTilt
import com.tinkerbug.tinkerrocket.protocol.LeBuffer
import com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig
import com.tinkerbug.tinkerrocket.protocol.PyroConfigSource
import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import com.tinkerbug.tinkerrocket.protocol.ReportedRollWaypoint
import com.tinkerbug.tinkerrocket.protocol.RocketConfig
import com.tinkerbug.tinkerrocket.protocol.RocketFlightStabilizationExtras
import com.tinkerbug.tinkerrocket.protocol.RocketServoExtras
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.cancel
import kotlinx.coroutines.launch
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.jsonObject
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
 * In-memory [ActiveProfileStorage] that keeps the migration flag and what an
 * older build left too, so a reload sees what a phone would.
 */
internal class MemProfileStorage : ActiveProfileStorage {
    var active: String? = null
    var olderActive: String? = null
    var mapJson: String? = null
    var migrated: Boolean = false
    override fun loadActiveId() = active
    override fun saveActiveId(id: String?) { active = id }
    override fun loadOlderActiveId() = olderActive
    override fun loadRocketOfBoardJson() = mapJson
    override fun loadRocketsMigrated() = migrated
    override fun saveRocketsMigrated(done: Boolean) { migrated = done }
}

private fun tempDir(prefix: String): File =
    File.createTempFile(prefix, "").let { f -> f.delete(); File(f.path).apply { mkdirs() } }

/** docs/plans/rockets-and-devices.md, "Store API" and "Stores from an older build". */
class RocketStoreTest {

    /** A record of a build from before rockets: the settings and the board they were for. */
    private class Legacy(val settings: RocketProfile, val unit: String?) {
        val id: UUID get() = settings.id
    }

    private fun legacy(
        name: String,
        unit: String?,
        updatedAtMs: Long,
        mutate: (RocketProfile) -> RocketProfile = { it },
    ): Legacy = Legacy(
        // Whole seconds: the dates go through Apple reference seconds on disk.
        mutate(RocketProfile(name = name, notes = "$name notes", createdAtMs = T0, updatedAtMs = T0 + updatedAtMs)),
        unit,
    )

    private companion object {
        const val T0 = 1_700_000_000_000L
    }

    /** A profile directory as a build before rockets left it. */
    private fun writeLegacy(dir: File, vararg records: Legacy) {
        val folder = File(dir, "rocket_profiles").apply { mkdirs() }
        records.forEach { r ->
            val fields = Json.parseToJsonElement(RocketProfileCodec.encode(r.settings)).jsonObject - "ownedGroups"
            val board = r.unit?.let { mapOf("lastUsedUnitID" to JsonPrimitive(it)) }.orEmpty()
            File(folder, "${r.id.toString().uppercase()}.json").writeText(JsonObject(fields + board).toString())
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
        val settings = assertNotNull(store.settingsOf(p.id))
        assertEquals(p.id, settings.id)
        assertEquals(T0 + 5_000, settings.updatedAtMs, "the settings themselves did not change")
        assertEquals(0.3f, settings.pidKp)
        assertEquals(setOf(ConfigGroup.PID), store.ownedBy(p.id), "somebody set what is not the factory default")
        assertEquals(p.id, store.rocketOfBoard("boardA")?.id)
        assertEquals(emptySet(), store.owedTo("boardA"), "read at its last update")
        assertTrue(storage.migrated)
        assertTrue(File(File(dir, "rockets"), "${p.id.toString().uppercase()}.json").exists())

        // On disk: a reload finds the same rocket, and makes no second one.
        val reloaded = RocketProfileStore(dir, storage) { 10_000 }
        assertEquals(1, reloaded.rockets.value.size)
        assertEquals(settings, reloaded.profiles.value.single())
        assertEquals(p.id, reloaded.rocketOfBoard("boardA")?.id)
    }

    /** They were starting settings, for the first board put in the rocket: now they are the rocket's. */
    @Test
    fun migration_anUnboundProfilesSettingsAreTheRockets() {
        val dir = tempDir("mig")
        val p = legacy("Spare", null, 5_000) { it.copy(pidKi = 0.02f) }
        writeLegacy(dir, p)
        val store = RocketProfileStore(dir, MemProfileStorage()) { 9_000 }

        val rocket = assertNotNull(store.rocket(p.id))
        assertTrue(store.boards.value.isEmpty())
        assertEquals(0.02f, store.settingsOf(rocket.id)?.pidKi)
        assertEquals(setOf(ConfigGroup.PID), store.ownedBy(rocket.id))
        store.moveBoard("boardA", rocket.id)
        assertEquals(setOf(ConfigGroup.PID), store.owedTo("boardA"), "so the first board is sent them, as before")
    }

    @Test
    fun migration_twoClaimants_theMostRecentlyUpdatedWinsTheBoard() {
        val dir = tempDir("mig")
        val older = legacy("Alpha", "boardA", 1_000) { it.copy(pidKp = 0.5f) }
        val newer = legacy("Zulu", "boardA", 2_000)
        writeLegacy(dir, older, newer)
        val store = RocketProfileStore(dir, MemProfileStorage()) { 9_000 }

        assertEquals(2, store.rockets.value.size, "each profile is a rocket")
        assertEquals(newer.id, store.rocketOfBoard("boardA")?.id, "the rule since #915")
        assertEquals(newer.id, store.profileBoundTo("boardA")?.id)
        // The other rocket keeps the settings it had for the board.
        assertEquals(emptyList(), store.boardsIn(older.id))
        assertEquals(0.5f, store.settingsOf(older.id)?.pidKp)
        assertEquals(setOf(ConfigGroup.PID), store.ownedBy(older.id))
    }

    @Test
    fun migration_isIdempotent_andKeepsARocketAlreadyThere() {
        val dir = tempDir("mig")
        val bound = legacy("Atlas", "boardA", 1_000) { it.copy(cameraType = 1) }
        val free = legacy("Spare", null, 1_000)
        writeLegacy(dir, bound, free)
        // A rocket file with the bound profile's id already exists: kept as is.
        File(dir, "rockets").mkdirs()
        File(File(dir, "rockets"), "${bound.id.toString().uppercase()}.json").writeText(
            RocketCodec.encode(Rocket(id = bound.id, name = "Kept", createdAtMs = 1, updatedAtMs = 1)),
        )
        val storage = MemProfileStorage()
        val first = RocketProfileStore(dir, storage) { 9_000 }
        // The flag lost (a restore, say): the migration runs again and finds nothing to do.
        storage.migrated = false
        val again = RocketProfileStore(dir, storage) { 9_500 }

        assertEquals(listOf("Kept", "Spare"), again.rockets.value.map { it.name })
        assertEquals(first.profiles.value.toSet(), again.profiles.value.toSet())
        assertEquals("Kept", again.settingsOf(bound.id)?.name, "the settings' name is the rocket's")
        assertEquals(1, again.settingsOf(bound.id)?.cameraType)
        assertEquals(bound.id, again.rocketOfBoard("boardA")?.id)
        assertEquals(first.boards.value, again.boards.value)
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

    // ── Rockets and their boards ─────────────────────────────────────────

    /** A store on its own directory, and the same one after a restart. */
    private class Phone(val preflight: PreflightStore? = null, val clock: () -> Long = { T0 }) {
        val dir = tempDir("rkt")
        val storage = MemProfileStorage()

        /** What the store logged. */
        val errors = mutableListOf<String>()
        val store = reloaded()

        fun reloaded() = RocketProfileStore(
            dir, storage, preflight = preflight, logError = { what, _ -> errors += what }, nowMs = clock,
        )

        /** The running store and the one after a restart: what holds in both. */
        fun both() = listOf(store, reloaded())

        fun file(folder: String, id: UUID) = File(File(dir, folder), "${id.toString().uppercase()}.json")

        /** [file] can't be written while [block] runs, as when the phone is full. */
        fun cannotWrite(file: File, block: () -> Unit) {
            val inTheWay = File(file.parentFile, "${file.name}.tmp").apply { check(mkdir()) }
            block()
            check(inTheWay.delete())
        }

        /** Nor anything in [folder]. */
        fun cannotWriteTo(folder: String, block: () -> Unit) {
            val there = File(dir, folder)
            val aside = File(dir, "aside")
            check(there.renameTo(aside) && there.createNewFile())
            block()
            check(there.delete() && aside.renameTo(there))
        }

        /** Nothing is written meanwhile, not even the same text again. */
        fun writesNothing(block: () -> Unit) {
            fun files() = dir.walk().filter { it.isFile }.associateWith { it.readText() }
            val before = files()
            before.keys.forEach { it.setLastModified(T0) }
            block()
            assertEquals(before, files())
            assertEquals(emptyList(), before.keys.filter { it.lastModified() != T0 })
        }
    }

    private fun store(storage: MemProfileStorage = MemProfileStorage(), clock: () -> Long = { 1_000 }) =
        RocketProfileStore(tempDir("rkt"), storage, nowMs = clock)

    @Test
    fun aNewRocket_hasASettingsFile_andOwnsNothing() {
        val phone = Phone()
        val rocket = phone.store.addRocket("Atlas")
        assertTrue(phone.file("rocket_settings", rocket.id).exists())
        for (s in phone.both()) {
            assertEquals(listOf(rocket), s.rockets.value)
            assertEquals(
                RocketProfile.makeDefault("Atlas", T0).copy(id = rocket.id), s.settingsOf(rocket.id),
                "the factory defaults",
            )
            assertEquals(emptySet(), s.ownedBy(rocket.id))
        }
    }

    /**
     * It is read, not overwritten: before, because its own set had never been
     * read; now because the rocket owns nothing it could be sent.
     */
    @Test
    fun aBoardPutInANewRocket_isOwedNothing() {
        val phone = Phone()
        val rocket = phone.store.addRocket("Atlas")
        phone.store.moveBoard("boardA", rocket.id)
        phone.store.moveBoard("", rocket.id)
        phone.store.moveBoard("boardB", UUID.randomUUID())
        for (s in phone.both()) {
            // Whatever pyro settings it holds, it is sent the rocket's: the move said so.
            assertEquals(mapOf("boardA" to BoardRecord(rocketId = rocket.id, pyroOver = PyroOver.ANY)), s.boards.value)
            assertEquals(listOf("boardA"), s.boardsIn(rocket.id))
            assertEquals(rocket, s.rocketOfBoard("boardA"))
            assertNull(s.rocketOfBoard("boardB"), "no such rocket")
        }
    }

    /**
     * The first board put in a duplicate got its settings and the next one
     * factory defaults.  They are the rocket's now: every board is owed them.
     */
    @Test
    fun aDuplicatesSettings_areOwedToEveryBoardPutInIt() {
        val phone = Phone()
        val store = phone.store
        val source = store.addRocket("Kit")
        store.moveBoard("old", source.id)
        store.edit(source.id) { it.copy(pidKp = 0.4f, cameraType = 1) }
        val copy = assertNotNull(store.duplicateRocket(source.id))
        store.moveBoard("b1", copy.id)
        store.moveBoard("b2", copy.id)
        for (s in phone.both()) {
            assertEquals(0.4f, s.settingsOf(copy.id)?.pidKp)
            assertEquals(1, s.settingsOf(copy.id)?.cameraType)
            assertEquals(setOf(ConfigGroup.PID, ConfigGroup.CAMERA), s.ownedBy(copy.id))
            for (board in listOf("b1", "b2")) {
                assertEquals(setOf(ConfigGroup.PID, ConfigGroup.CAMERA), s.owedTo(board), board)
            }
            assertEquals(listOf("old"), s.boardsIn(source.id))
        }
        // Its own from now on.
        store.edit(copy.id) { it.copy(pidKp = 0.1f) }
        assertEquals(0.4f, store.settingsOf(source.id)?.pidKp)
        assertNull(store.duplicateRocket(UUID.randomUUID()))
    }

    /** Its checklist too, in the order it has and with no tick on it: the copy's run is its own. */
    @Test
    fun aDuplicate_hasTheSameChecklist() {
        val phone = Phone(preflight = PreflightStore(tempDir("pre")) { 0 })
        val (store, preflight) = phone.store to phone.preflight!!
        val source = store.addRocket("Kit").id
        val (wadding, igniter, buttons) = listOf("Wadding", "Igniter", "Rail buttons")
            .map { preflight.addMasterItem(PreflightItem(title = it)) }
        preflight.migrateToStepMenu(emptyList())
        for (step in listOf(buttons, wadding)) preflight.assign(step.id, source)
        preflight.setChecked(wadding.id, true, source)

        fun steps(id: UUID) = preflight.effectiveItems(id).map { it.title }
        val copy = assertNotNull(store.duplicateRocket(source)).id
        assertEquals(listOf("Rail buttons", "Wadding"), steps(copy))
        assertFalse(preflight.hasRunState(copy))
        assertTrue(preflight.isChecked(wadding.id, source))
        preflight.unassign(wadding.id, copy)
        preflight.assign(igniter.id, copy)
        assertEquals(listOf("Rail buttons", "Wadding"), steps(source), "its own from now on")

        // One with no steps makes one with none.
        val bare = assertNotNull(store.duplicateRocket(store.addRocket("Bare").id)).id
        assertEquals(emptyList(), steps(bare))
    }

    /**
     * A checklist is a board's in its rocket.  A rocket without one keeps its
     * list for the first board that is put in it; a copy of the rocket gets
     * that board's list for its own, and a deleted rocket takes them all.
     */
    @Test
    fun aRocketsChecklist_goesToTheBoardThatIsPutInIt() {
        val phone = Phone(preflight = PreflightStore(tempDir("pre")) { 0 })
        val (store, preflight) = phone.store to phone.preflight!!
        preflight.migrateToStepMenu(emptyList())
        val kit = store.addRocket("Kit").id
        val wadding = preflight.addStep(PreflightItem(title = "Wadding"), ChecklistId(kit))
        fun steps(list: ChecklistId) = preflight.effectiveItems(list).map { it.title }

        store.moveBoard("b1", kit)
        assertNull(preflight.config(ChecklistId(kit)), "it is the board's now")
        assertEquals(listOf("Wadding"), steps(ChecklistId(kit, "b1")))
        // The next board starts with none: its list is its own to build.
        store.moveBoard("b2", kit)
        assertEquals(emptyList(), steps(ChecklistId(kit, "b2")))
        // Out of the rocket and in it again, the first one finds its list as it was.
        preflight.setChecked(wadding.id, true, ChecklistId(kit, "b1"))
        store.unassignBoard("b1")
        store.moveBoard("b1", kit)
        assertTrue(preflight.isChecked(wadding.id, ChecklistId(kit, "b1")))

        val copy = assertNotNull(store.duplicateRocket(kit)).id
        assertEquals(listOf("Wadding"), steps(ChecklistId(copy)))
        assertFalse(preflight.hasRunState(ChecklistId(copy)))

        store.deleteRocket(kit)
        assertEquals(setOf(ChecklistId(copy)), preflight.configs.value.keys)
    }

    /** Whether the board was in the rocket before makes no difference: it holds other settings now. */
    @Test
    fun moveBoard_owesEveryGroupTheRocketOwns() {
        val phone = Phone()
        val store = phone.store
        val a = store.addRocket("A").id
        val b = store.addRocket("B").id
        store.edit(a) { it.copy(pidKp = 0.5f, cameraType = 0) }
        val owned = setOf(ConfigGroup.PID, ConfigGroup.CAMERA)
        store.moveBoard("X", a)
        assertEquals(owned, store.owedTo("X"))

        // Into the rocket it is already in: nothing changes.
        store.delivered("X", owned)
        phone.writesNothing { store.moveBoard("X", a) }
        assertEquals(emptySet(), store.owedTo("X"))

        store.moveBoard("X", b)
        assertEquals(b, store.rocketOfBoard("X")?.id)
        assertEquals(emptyList(), store.boardsIn(a))
        assertEquals(emptySet(), store.owedTo("X"), "B owns nothing")
        store.moveBoard("X", a)
        for (s in phone.both()) {
            assertEquals(a, s.rocketOfBoard("X")?.id)
            assertEquals(owned, s.owedTo("X"), "the board holds B's settings: A's are owed")
        }
        // Out of it and back in: nor is it known what it holds after that.
        store.delivered("X", owned)
        store.unassignBoard("X")
        store.moveBoard("X", a)
        assertEquals(owned, store.owedTo("X"))
        assertNull(store.lastRocketOf("X"), "it is in one")
    }

    /**
     * What a board was sent and its firmware does not have: kept with the
     * board until it is sent again, or is in another rocket.
     */
    @Test
    fun whatABoardsFirmwareIsTooOldFor_isKeptWithIt() {
        val phone = Phone()
        val store = phone.store
        val a = store.addRocket("A").id
        val b = store.addRocket("B").id
        store.edit(a) { it.copy(pidKp = 0.5f, cameraType = 0, gnssLogSetting = 1) }
        store.moveBoard("X", a)
        val log = setOf(ConfigGroup.GNSS_LOG)
        fun sent() {
            store.owe("X", log + ConfigGroup.PID)
            store.delivered("X", log + ConfigGroup.PID, tooOldFor = log)
        }
        sent()
        for (s in phone.both()) {
            assertEquals(log, s.tooOldFor("X"))
            assertEquals(setOf(ConfigGroup.CAMERA), s.owedTo("X"))
        }
        store.owe("X", log)
        assertEquals(log, store.tooOldFor("X"), "until it is sent again")
        store.delivered("X", setOf(ConfigGroup.CAMERA))
        assertEquals(log, store.tooOldFor("X"), "another group says nothing of it")
        store.delivered("X", log)
        assertEquals(emptySet(), store.tooOldFor("X"))

        sent()
        store.moveBoard("X", b)
        assertEquals(emptySet(), store.tooOldFor("X"), "they were the other rocket's")
        store.moveBoard("X", a)
        sent()
        store.unassignBoard("X")
        for (s in phone.both()) assertEquals(emptySet(), s.tooOldFor("X"))
    }

    /**
     * Removing a board deleted its settings in that rocket, and the active set
     * with them.  Now it only takes the board out: the rocket keeps its
     * settings, and which rocket is active is the syncer's.
     */
    @Test
    fun unassignBoard_keepsTheRocketsSettings_andTheBoardsRecord() {
        val phone = Phone()
        val store = phone.store
        val a = store.addRocket("A").id
        store.edit(a) { it.copy(pidKp = 0.5f) }
        store.moveBoard("X", a)
        store.saveMagCal("X", mag(1))
        store.setActive(a)
        store.unassignBoard("X", UnassignReason.ERASED)
        phone.writesNothing {
            store.unassignBoard("X")
            store.unassignBoard("UNKNOWN")
        }
        for (s in phone.both()) {
            assertNull(s.rocketOfBoard("X"))
            assertNull(s.profileBoundTo("X"))
            assertEquals(a, s.lastRocketOf("X")?.id)
            assertEquals("A", s.flightRocketOf("X")?.name, "a flight downloaded from it is filed there")
            assertEquals(emptySet(), s.owedTo("X"))
            assertEquals(1, s.calibrationsOf("X").mag?.offsetX)
            assertEquals(setOf(ConfigGroup.PID), s.ownedBy(a))
            assertEquals(a, s.activeId.value)
            assertEquals(setOf("X"), s.boards.value.keys)
        }
        assertEquals(UnassignReason.ERASED, store.unassignReason("X"))
        assertNull(phone.reloaded().unassignReason("X"), "only until the app is closed")
        store.moveBoard("X", a)
        assertNull(store.unassignReason("X"))
    }

    @Test
    fun deleteRocket_cascades() {
        val phone = Phone(preflight = PreflightStore(tempDir("pre")) { 0 })
        val (store, preflight) = phone.store to phone.preflight!!
        val doomed = store.addRocket("Doomed")
        val other = store.addRocket("Other")
        store.edit(doomed.id) { it.copy(pidKp = 0.5f) }
        store.moveBoard("b1", doomed.id)
        store.moveBoard("b2", doomed.id)
        store.moveBoard("b3", other.id)
        store.saveMagCal("b1", mag(1))
        val step = preflight.addMasterItem(PreflightItem(title = "Igniter"))
        preflight.unassign(step.id, doomed.id)
        preflight.unassign(step.id, other.id)
        store.setActive(doomed.id)

        store.deleteRocket(doomed.id)

        assertFalse(phone.file("rockets", doomed.id).exists())
        assertFalse(phone.file("rocket_settings", doomed.id).exists())
        for (s in phone.both()) {
            assertNull(s.rocket(doomed.id))
            assertNull(s.settingsOf(doomed.id))
            for (board in listOf("b1", "b2")) {
                assertNull(s.rocketOfBoard(board))
                assertEquals(emptySet(), s.owedTo(board))
                assertNull(s.flightRocketOf(board), "there is no such rocket")
            }
            assertEquals(1, s.calibrationsOf("b1").mag?.offsetX, "the board's own")
            assertNull(s.activeId.value, "and no other rocket is active for it (#1043)")
            // Another rocket is untouched.
            assertEquals(other, s.rocket(other.id))
            assertNotNull(s.settingsOf(other.id))
            assertEquals(other.id, s.rocketOfBoard("b3")?.id)
        }
        assertNull(preflight.config(doomed.id), "its pre-flight config goes too")
        assertNotNull(preflight.config(other.id))
        // A board taken out of it before: its last rocket is no longer one to name.
        store.unassignBoard("b3")
        store.deleteRocket(other.id)
        for (s in phone.both()) assertNull(s.lastRocketOf("b3"))
    }

    // ── A rocket's settings ──────────────────────────────────────────────

    /** Boards A and B in one rocket, C in another. */
    private fun Phone.rocketWithBoards(): UUID {
        val id = store.addRocket("R").id
        store.moveBoard("A", id)
        store.moveBoard("B", id)
        store.moveBoard("C", store.addRocket("S").id)
        return id
    }

    /**
     * The same edit from every screen, the board connected or not (it was
     * `updateOffline`, which queued for the one board of the set).
     */
    @Test
    fun edit_ownsAndOwesOnlyTheGroupsThatChanged() {
        val phone = Phone()
        val store = phone.store
        val id = phone.rocketWithBoards()
        store.edit(id) { it.copy(pidKp = 0.5f, pyro2Enabled = true) }
        val both = setOf(ConfigGroup.PID, ConfigGroup.PYRO)
        assertEquals(both, store.ownedBy(id))
        assertEquals(both, store.owedTo("A"))
        assertEquals(both, store.owedTo("B"))
        assertEquals(emptySet(), store.owedTo("C"), "in another rocket")

        // An edit that sets a value to what it already is owes nothing.
        store.delivered("A", both)
        store.edit(id) { it.copy(pidKp = 0.5f) }
        assertEquals(emptySet(), store.owedTo("A"))

        // What is owned and owed only grows, until a board has confirmed it.
        store.edit(id) { it.copy(cameraType = 0) }
        for (s in phone.both()) {
            assertEquals(both + ConfigGroup.CAMERA, s.ownedBy(id))
            assertEquals(setOf(ConfigGroup.CAMERA), s.owedTo("A"))
            assertEquals(both + ConfigGroup.CAMERA, s.owedTo("B"))
            assertEquals(store.settingsOf(id), s.settingsOf(id))
        }

        // The name, notes and recovery are the rocket's, not the settings'.
        phone.writesNothing {
            store.edit(id) { it.copy(name = "Other", notes = "x", drogueRateFps = 40.0, ownedGroups = emptySet()) }
            store.edit(UUID.randomUUID()) { it.copy(pidKp = 9f) }
        }
        assertEquals("R", store.settingsOf(id)?.name)
        store.delivered("NOWHERE", both)
        assertNull(store.boards.value["NOWHERE"])
    }

    @Test
    fun anEditThatChangesNothing_writesNothing() {
        var now = T0
        val phone = Phone(clock = { now })
        val store = phone.store
        val id = phone.rocketWithBoards()
        store.edit(id) { it.copy(rollWaypoints = listOf(ProfileRollWaypoint(timeSeconds = 1f, angleDeg = 90f))) }
        store.delivered("A", setOf(ConfigGroup.ROLL_PROFILE))
        now += 5_000
        phone.writesNothing {
            store.edit(id) { it.copy(pidKp = RocketProfile.makeDefault("x", 0).pidKp) }
            // The editor gives a waypoint a new id, and its mode is not a setting.
            store.edit(id) {
                it.copy(rollWaypoints = listOf(ProfileRollWaypoint(timeSeconds = 1f, angleDeg = 90f, mode = 1)))
            }
        }
        assertEquals(setOf(ConfigGroup.ROLL_PROFILE), store.ownedBy(id))
        assertEquals(emptySet(), store.owedTo("A"))
        assertEquals(T0, store.settingsOf(id)?.updatedAtMs)
    }

    /**
     * A NaN is not the same as itself, so a board could never be said to hold
     * it: it would be sent again and again.  Nor does a file bring one in.
     */
    @Test
    fun aNumberThatIsNone_isNotTaken() {
        val phone = Phone()
        val id = phone.rocketWithBoards()
        phone.writesNothing {
            for (none in listOf(Float.NaN, Float.POSITIVE_INFINITY)) {
                phone.store.edit(id) { it.copy(pidKp = none, cameraType = 1) }
            }
        }
        for (s in phone.both()) {
            assertEquals(0.12f, s.settingsOf(id)?.pidKp)
            assertEquals(emptySet(), s.ownedBy(id))
            assertEquals(emptySet(), s.owedTo("A"))
        }

        val file = phone.file("rocket_settings", id)
        file.writeText(file.readText().replace("\"pidKp\":0.12", "\"pidKp\":NaN"))
        assertEquals(0.12f, phone.reloaded().settingsOf(id)?.pidKp)
    }

    /** The pyro channels confirmed as they are shown: owned and owed though no value changed. */
    @Test
    fun aGroupConfirmedAsShown_isOwnedAndOwed() {
        val phone = Phone()
        val store = phone.store
        val id = phone.rocketWithBoards()
        store.edit(id, own = setOf(ConfigGroup.PYRO)) { it }
        for (s in phone.both()) {
            assertEquals(setOf(ConfigGroup.PYRO), s.ownedBy(id))
            assertEquals(setOf(ConfigGroup.PYRO), s.owedTo("A"))
            assertEquals(setOf(ConfigGroup.PYRO), s.owedTo("B"))
        }
        store.delivered("A", setOf(ConfigGroup.PYRO))
        phone.writesNothing { store.edit(id, own = setOf(ConfigGroup.PYRO)) { it } }
        assertEquals(emptySet(), store.owedTo("A"), "it was the rocket's already")
    }

    @Test
    fun whatABoardReported_isOwedToTheRocketsOtherBoardsOnly() {
        val phone = Phone()
        val store = phone.store
        val id = phone.rocketWithBoards()
        val read = store.settingsOf(id)!!.copy(pidKp = 0.5f, cameraType = 1, servoHz = 50)
        // PID changed.  The IMU rate is as it was, but now the board vouches
        // for it.  The camera is not vouched for: shown, not owned.  The servo
        // group is not one the caller says changed.
        store.take(
            "A", read, changed = setOf(ConfigGroup.PID, ConfigGroup.CAMERA),
            vouched = setOf(ConfigGroup.PID, ConfigGroup.IMU_RATE),
        )
        val vouched = setOf(ConfigGroup.PID, ConfigGroup.IMU_RATE)
        for (s in phone.both()) {
            assertEquals(0.5f, s.settingsOf(id)?.pidKp)
            assertEquals(1, s.settingsOf(id)?.cameraType)
            assertEquals(333, s.settingsOf(id)?.servoHz)
            assertEquals(vouched, s.ownedBy(id))
            assertEquals(emptySet(), s.owedTo("A"))
            assertEquals(vouched, s.owedTo("B"), "never known to hold either, whatever the values")
            assertEquals(emptySet(), s.owedTo("C"))
        }
        store.delivered("B", vouched)
        phone.writesNothing {
            store.take("A", read, changed = emptySet(), vouched = vouched)
            store.take("NOWHERE", read, changed = setOf(ConfigGroup.SERVO), vouched = setOf(ConfigGroup.SERVO))
        }
        assertEquals(emptySet(), store.owedTo("B"), "nothing new in it")
    }

    /**
     * Killed between the two writes of an edit, the app owes a board something
     * it has.  The other way round the board's next report would undo the edit.
     */
    @Test
    fun anEditOwesTheBoards_beforeItSavesTheSettings() {
        val phone = Phone()
        val store = phone.store
        val id = phone.rocketWithBoards()
        store.edit(id) { it.copy(pidKp = 0.2f) }
        store.delivered("A", setOf(ConfigGroup.PID))
        store.delivered("B", setOf(ConfigGroup.PID))

        // The settings can't be written, as if the app were gone by then.
        phone.cannotWrite(phone.file("rocket_settings", id)) {
            store.edit(id) { it.copy(pidKp = 0.3f, imuRateHz = 960) }
        }

        val reloaded = phone.reloaded()
        assertEquals(0.2f, reloaded.settingsOf(id)?.pidKp)
        assertEquals(setOf(ConfigGroup.PID), reloaded.ownedBy(id))
        for (board in listOf("A", "B")) {
            assertEquals(setOf(ConfigGroup.PID), reloaded.owedTo(board), "$board: cut to what the rocket owns")
        }
        phone.writesNothing { phone.reloaded() }
    }

    /**
     * The other way round, the next start would find a rocket without settings
     * and take it for an older build's.
     */
    @Test
    fun aNewRocketsSettings_areSavedBeforeTheRocket() {
        for (folder in listOf("rocket_settings", "rockets")) {
            val phone = Phone()
            val store = phone.store
            val id = phone.rocketWithBoards()
            store.edit(id) { it.copy(pidKp = 0.5f) }
            var copy: Rocket? = null
            phone.cannotWriteTo(folder) { copy = store.duplicateRocket(id) }
            assertEquals(listOf("R", "S"), phone.reloaded().rockets.value.map { it.name }, folder)

            store.saveMagCal("A", mag(1))
            val reloaded = phone.reloaded()
            assertEquals(copy, reloaded.rocket(copy!!.id), folder)
            assertEquals(0.5f, reloaded.settingsOf(copy!!.id)?.pidKp, folder)
        }
    }

    /**
     * Nor is anything else saved without a new rocket's first settings: opened
     * again, the app would have a board in a rocket that is not there.
     */
    @Test
    fun nothingIsSaved_withoutANewRocketsFirstSettings() {
        val phone = Phone()
        val store = phone.store
        val id = phone.rocketWithBoards()
        lateinit var comet: UUID
        phone.writesNothing {
            phone.cannotWriteTo("rocket_settings") {
                comet = store.addRocket("Comet").id
                assertFalse(store.boardsUnsaved.value, "no board has changed")
                assertTrue(store.changesUnsaved.value)
                store.moveBoard("A", comet)
                assertTrue(store.boardsUnsaved.value)
            }
        }
        phone.reloaded().let {
            assertNull(it.rocket(comet))
            assertEquals(id, it.rocketOfBoard("A")?.id)
        }

        store.saveAgain()
        assertFalse(store.boardsUnsaved.value || store.changesUnsaved.value)
        assertEquals(comet, phone.reloaded().rocketOfBoard("A")?.id)

        // Deleted before its settings could be saved, it holds up nothing any more.
        phone.cannotWriteTo("rocket_settings") {
            val dione = store.addRocket("Dione").id
            store.moveBoard("A", dione)
            store.deleteRocket(dione)
            assertFalse(store.boardsUnsaved.value || store.changesUnsaved.value)
        }
        assertNull(phone.reloaded().rocketOfBoard("A"))
    }

    /**
     * A rocket's settings, or its own file: said until it is written, or the
     * rocket is deleted.  The boards are said by themselves.
     */
    @Test
    fun aRocketThatIsNotSaved_isSaid_untilItIs() {
        val phone = Phone()
        val store = phone.store
        val id = phone.rocketWithBoards()
        assertFalse(store.changesUnsaved.value)
        val changes = listOf(
            phone.file("rocket_settings", id) to { store.edit(id) { it.copy(pidKp = 0.3f) } },
            phone.file("rockets", id) to { store.updateRocket(id) { it.copy(notes = "54 mm") } },
        )
        for ((file, change) in changes) {
            phone.cannotWrite(file) {
                change()
                assertTrue(store.changesUnsaved.value, file.path)
                assertFalse(store.boardsUnsaved.value)
                store.saveAgain()
                assertTrue(store.changesUnsaved.value, file.path)
            }
            store.saveAgain()
            assertFalse(store.changesUnsaved.value, file.path)
        }
        phone.reloaded().let {
            assertEquals(0.3f, it.settingsOf(id)?.pidKp)
            assertEquals("54 mm", it.rocket(id)?.notes)
        }

        phone.cannotWrite(phone.file("rockets", id)) {
            store.updateRocket(id) { it.copy(notes = "38 mm") }
            assertTrue(store.changesUnsaved.value)
            store.deleteRocket(id)
            assertFalse(store.changesUnsaved.value)
        }
        phone.cannotWrite(File(phone.dir, "boards.json")) {
            store.unassignBoard("C")
            assertTrue(store.boardsUnsaved.value)
            assertFalse(store.changesUnsaved.value)
        }
    }

    /** Its boards, then its file, then its settings, for the same reason. */
    @Test
    fun aRocketsSettings_areTheLastToBeDeleted() {
        val phone = Phone()
        val store = phone.store
        val id = phone.rocketWithBoards()
        store.edit(id) { it.copy(pidKp = 0.5f) }
        val rocket = phone.file("rockets", id)
        val settings = phone.file("rocket_settings", id)

        phone.cannotWrite(File(phone.dir, "boards.json")) { store.deleteRocket(id) }
        val untouched = phone.reloaded()
        assertEquals(listOf("A", "B"), untouched.boardsIn(id))
        assertEquals(0.5f, untouched.settingsOf(id)?.pidKp)

        // The rocket's file can't be deleted: a folder with something in it is in its place.
        val aside = File(phone.dir, "aside")
        check(rocket.renameTo(aside) && File(rocket, "in the way").mkdirs())
        store.saveMagCal("C", mag(1))
        check(rocket.deleteRecursively() && aside.renameTo(rocket))
        val between = phone.reloaded()
        assertEquals(emptyList(), between.boardsIn(id))
        assertEquals(0.5f, between.settingsOf(id)?.pidKp)

        store.saveMagCal("C", mag(2))
        assertFalse(rocket.exists() || settings.exists())
    }

    /**
     * The settings are not written where the boards could not be, or the edit
     * would be undone by the board's next report after a restart.  Nothing is
     * thrown: the app has the edit, and the next change of anything saves both.
     */
    @Test
    fun whatCouldNotBeWritten_isWrittenAtTheNextChange() {
        val phone = Phone()
        val store = phone.store
        val id = phone.rocketWithBoards()
        store.edit(id) { it.copy(pidKp = 0.2f) }
        store.delivered("A", setOf(ConfigGroup.PID))
        val boards = File(phone.dir, "boards.json")
        val settings = phone.file("rocket_settings", id)

        phone.writesNothing { phone.cannotWrite(boards) { store.edit(id) { it.copy(pidKp = 0.3f) } } }
        assertEquals(listOf("boards.json could not be written"), phone.errors)
        assertEquals(0.3f, store.settingsOf(id)?.pidKp)
        assertEquals(setOf(ConfigGroup.PID), store.owedTo("A"))

        phone.cannotWrite(settings) { store.saveMagCal("C", mag(1)) }
        assertEquals("${settings.name} could not be written", phone.errors.last())
        phone.reloaded().let {
            assertEquals(setOf(ConfigGroup.PID), it.owedTo("A"))
            assertEquals(0.2f, it.settingsOf(id)?.pidKp)
        }

        store.renameRocket(store.rocketOfBoard("C")!!.id, "Other")
        assertEquals(2, phone.errors.size)
        val reloaded = phone.reloaded()
        assertEquals(store.boards.value, reloaded.boards.value)
        assertEquals(store.settingsOf(id), reloaded.settingsOf(id))
    }

    /**
     * Looked at with every change of any part: every board's rocket exists and
     * every rocket has settings, a duplicate its original's.
     */
    @Test
    fun theScreensNeverSeeHalfAChange() {
        val phone = Phone()
        val store = phone.store
        val id = phone.rocketWithBoards()
        store.edit(id) { it.copy(pidKp = 0.5f) }
        store.setActive(id)

        val broken = mutableListOf<String>()
        var looks = 0
        val eyes = CoroutineScope(Dispatchers.Unconfined)
        for (part in listOf(store.rockets, store.profiles, store.boards, store.activeId)) {
            eyes.launch {
                part.collect {
                    looks += 1
                    for ((unit, board) in store.boards.value) {
                        if (board.rocketId != null && store.rocketOfBoard(unit) == null) broken += "$unit's rocket is gone"
                    }
                    for (rocket in store.rockets.value) {
                        val kp = store.settingsOf(rocket.id)?.pidKp
                        if (kp != if (rocket.name == "S") 0.12f else 0.5f) broken += "${rocket.name}'s Kp is $kp"
                    }
                }
            }
        }
        looks = 0
        store.duplicateRocket(id)
        assertEquals(2, looks, "its settings, then the rocket")
        store.renameRocket(id, "New name")
        assertEquals(4, looks)
        store.deleteRocket(id)
        assertEquals(8, looks, "its boards, the active rocket, the rocket and its settings")
        eyes.cancel()
        assertEquals(emptyList(), broken)
    }

    // ── Send All ─────────────────────────────────────────────────────────

    @Test
    fun sendAll_ownsAndOwesWhatApplies_butNotPyroNobodySet() {
        val phone = Phone()
        val store = phone.store
        val id = phone.rocketWithBoards()
        val all = ConfigGroup.entries.toSet()
        val noPyro = all - ConfigGroup.PYRO
        assertEquals(noPyro, store.sendAll("A", BoardFamily.MANTIS))
        for (s in phone.both()) {
            assertEquals(noPyro, s.ownedBy(id))
            assertEquals(noPyro, s.owedTo("A"))
            assertEquals(noPyro, s.owedTo("B"), "the rocket's own from now on, so it is owed them too")
        }
        store.delivered("A", all)
        store.delivered("B", all)
        assertEquals(noPyro, store.sendAll("A", null))
        assertEquals(noPyro, store.owedTo("A"), "again, though it was confirmed")
        assertEquals(emptySet(), store.owedTo("B"), "nothing changed for the other board")

        store.edit(id, own = setOf(ConfigGroup.PYRO)) { it }
        assertEquals(all, store.sendAll("A", BoardFamily.MANTIS), "four channels off, but chosen")
        assertEquals(emptySet(), store.sendAll("NOWHERE", null))
        store.unassignBoard("A")
        assertEquals(emptySet(), store.sendAll("A", null))
        assertEquals(emptySet(), store.owedTo("A"))
    }

    @Test
    fun sendAll_toABeetle_isOnlyWhatItHas() {
        val phone = Phone()
        val store = phone.store
        val id = phone.rocketWithBoards()
        val has = setOf(ConfigGroup.IMU_ORIENT, ConfigGroup.IMU_RATE, ConfigGroup.GNSS_LOG, ConfigGroup.BATTERY)
        assertEquals(has, store.sendAll("A", BoardFamily.BEETLE))
        assertEquals(has, store.ownedBy(id))
        assertEquals(has, store.owedTo("A"))
        // A channel that is on, though the rocket does not own the group: a
        // board reported it without saying whose copy it is.
        store.take(
            "A", store.settingsOf(id)!!.copy(pyro1Enabled = true),
            changed = setOf(ConfigGroup.PYRO), vouched = emptySet(),
        )
        assertEquals(has + ConfigGroup.PYRO, store.sendAll("A", BoardFamily.BEETLE))
        assertEquals(has + ConfigGroup.PYRO, store.ownedBy(id))
    }

    /** For the prompts. */
    @Test
    fun whatAMoveDoes_isSendWhatTheRocketOwns_andReadTheRest() {
        val has = setOf(
            ConfigGroup.IMU_ORIENT, ConfigGroup.IMU_RATE, ConfigGroup.GNSS_LOG, ConfigGroup.BATTERY, ConfigGroup.PYRO,
        )
        val fresh = BoardMove(owned = emptySet(), family = BoardFamily.BEETLE)
        assertEquals(emptySet(), fresh.sends)
        assertEquals(has, fresh.reads)
        val owned = setOf(ConfigGroup.PYRO, ConfigGroup.PID, ConfigGroup.IMU_RATE)
        val beetle = BoardMove(owned, BoardFamily.BEETLE)
        assertEquals(setOf(ConfigGroup.IMU_RATE, ConfigGroup.PYRO), beetle.sends, "it has no fins")
        assertEquals(has - owned, beetle.reads)
        for (family in listOf(BoardFamily.MANTIS, null)) {
            val move = BoardMove(owned, family)
            assertEquals(owned, move.sends)
            assertEquals(ConfigGroup.entries.toSet() - owned, move.reads)
        }
    }

    // ── What the board is known to hold ──────────────────────────────────

    /**
     * The board's current rocket, nothing else.  (With no entry in the old map
     * it was the newest set the board was in.)
     */
    @Test
    fun profileBoundTo_isTheBoardsRocket() {
        val store = store()
        val a = store.addRocket("A")
        val b = store.addRocket("B")
        assertNull(store.profileBoundTo("boardA"), "never put in one")
        store.moveBoard("boardA", b.id)
        assertEquals(b.id, store.profileBoundTo("boardA")?.id)
        store.moveBoard("boardA", a.id)
        assertEquals(a.id, store.profileBoundTo("boardA")?.id, "the board's current rocket")
        store.unassignBoard("boardA")
        assertNull(store.profileBoundTo("boardA"), "not its last one")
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
    fun profileFor_aRelayedBoard_readsItsOwnSettings_neverTheActiveOnes() {
        // #1676 (iOS profile(ofBoardFollowedBy:knownDevices:holding:)).
        val store = store()
        val known = registry(Triple("boardB", "Booster", 1), Triple("boardD", "Dart", 3))
        val booster = store.addRocket("Booster")
        val dart = store.addRocket("Dart")
        store.moveBoard("boardB", booster.id)
        store.moveBoard("boardD", dart.id)
        store.edit(booster.id) { it.copy(pyro1Enabled = true, pyro1TriggerValue = 150f) }
        store.edit(dart.id) { it.copy(pyro2Enabled = true) }
        for (board in listOf("boardB", "boardD")) store.delivered(board, setOf(ConfigGroup.PYRO))
        // Dart was the last board on Bluetooth: its rocket is the active one.
        store.setActive(dart.id)

        val heard = assertNotNull(store.profileFor(7, 1, "Booster", known, ConfigGroup.PYRO))
        assertEquals(booster.id, heard.id)
        assertTrue(heard.pyro1Enabled)
        assertEquals(150f, heard.pyro1TriggerValue)
        assertEquals(dart.id, store.profileFor(7, 3, null, known, ConfigGroup.PYRO)?.id)
        // Never on a direct link: no record, so no settings, not the active ones.
        assertNull(store.profileFor(7, 2, "Pad Rocket", known, ConfigGroup.PYRO))
        assertNull(store.profileFor(8, 1, "Booster", known, ConfigGroup.PYRO), "rocket IDs are per network")
    }

    /** What the rocket says is what the board holds only when the board has confirmed it. */
    @Test
    fun profileFor_onlyWhatTheBoardIsKnownToHold() {
        val store = store()
        val known = registry(Triple("boardB", "Booster", 1))
        val id = store.addRocket("Booster").id
        store.moveBoard("boardB", id)
        assertNull(store.profileFor(7, 1, "Booster", known, ConfigGroup.PYRO), "nobody set the channels")
        store.edit(id) { it.copy(pyro1Enabled = true) }
        assertNull(store.profileFor(7, 1, "Booster", known, ConfigGroup.PYRO), "owed: not on the board yet")
        assertNull(store.settingsHeldBy("boardB", ConfigGroup.PYRO))
        assertEquals(id, store.profileFor(7, 1, "Booster", known)?.id, "without a group: what its rocket has")
        store.delivered("boardB", setOf(ConfigGroup.PYRO))
        assertEquals(id, store.profileFor(7, 1, "Booster", known, ConfigGroup.PYRO)?.id)
        assertEquals(id, store.settingsHeldBy("boardB", ConfigGroup.PYRO)?.id)
        assertNull(store.profileFor(7, 1, "Booster", known, ConfigGroup.SERVO), "each group by itself")
    }

    @Test
    fun profileFor_aSharedRadioId_takesTheRelayedNameToPick() {
        val store = store()
        val known = registry(Triple("boardB", "Booster", 1), Triple("boardS", "Sustainer", 1))
        store.moveBoard("boardB", store.addRocket("Booster").id)
        val sustainer = store.addRocket("Sustainer")
        store.edit(sustainer.id) { it.copy(pyro1Enabled = true) }
        store.moveBoard("boardS", sustainer.id)
        store.delivered("boardS", setOf(ConfigGroup.PYRO))
        assertEquals(sustainer.id, store.profileFor(7, 1, "Sustainer", known, ConfigGroup.PYRO)?.id)
        assertNull(store.profileFor(7, 1, null, known, ConfigGroup.PYRO), "no name to go on: no guess")
        assertNull(store.profileFor(7, 1, "", known, ConfigGroup.PYRO))
    }

    /**
     * What a relayed board's tiles and limits are drawn from follows the
     * hardware ID the base station relays, and does not flip while two boards
     * in range share the board ID.
     */
    @Test
    fun profileFor_twoBoardsWithOneName_takesTheRelayedHardwareIdToPick() {
        val store = store()
        val known = registry(Triple("boardB", "TinkerRocket", 1), Triple("boardS", "TinkerRocket", 1))
        val rockets = listOf("boardB", "boardS").associateWith { board ->
            store.addRocket(board).id.also {
                store.edit(it) { p -> p.copy(pyro1Enabled = true) }
                store.moveBoard(board, it)
                store.delivered(board, setOf(ConfigGroup.PYRO))
            }
        }
        fun heard(relayedId: String?, shared: Boolean = false, known: KnownDeviceStore) =
            store.profileFor(7, 1, "TinkerRocket", known, ConfigGroup.PYRO, relayedId, shared)?.id
        assertNull(heard(null, known = known), "one name on both: no guess")
        for ((board, rocket) in rockets) assertEquals(rocket, heard(board, known = known))
        assertNull(heard("", known = known), "it cannot say right now")
        assertNull(heard("ffff9999", known = known), "not one of this phone's")

        // Shared: of two of this phone's boards neither, of one always that one.
        val one = registry(Triple("boardB", "TinkerRocket", 1))
        for (relayed in listOf(null, "", "boardB", "boardS", "ffff9999")) {
            assertNull(heard(relayed, shared = true, known), relayed)
            assertEquals(rockets["boardB"], heard(relayed, shared = true, one), relayed)
        }
    }

    @Test
    fun profileFor_aBoardInNoRocket_isNoSettings() {
        val store = store()
        assertNull(
            store.profileFor(7, 1, "Booster", registry(Triple("boardB", "Booster", 1)), ConfigGroup.PYRO),
        )
    }

    // ── Calibrations ─────────────────────────────────────────────────────

    private fun mag(x: Int, board: String = "X") = MagCalData(
        offsetX = x, offsetY = 2, offsetZ = 3, fieldRuT = 48f, residualUT = 2f,
        calibratedOnUnitID = board, calibratedAtMs = T0,
    )

    private fun sensor(x: Int, board: String = "X") = SensorCalData(
        gyroX = x, gyroY = 5, gyroZ = 6, hgX = 0.1f, hgY = 0.2f, hgZ = 0.3f,
        calibratedOnUnitID = board, calibratedAtMs = T0,
    )

    /** They are the board's, whatever rocket it is in, and in none at all. */
    @Test
    fun calibrations_followTheBoard() {
        val phone = Phone()
        val store = phone.store
        store.saveMagCal("X", mag(1, board = "SOMEONE"))
        store.saveSensorCal("X", sensor(4, board = "SOMEONE"))
        fun holds(what: String, x: Int) {
            for (s in phone.both()) {
                assertEquals(BoardCalibrations(mag(x), sensor(4)), s.calibrationsOf("X"), what)
            }
        }
        holds("saved for a board in no rocket, under its own hardware ID", 1)
        val a = store.addRocket("A").id
        val b = store.addRocket("B").id
        store.moveBoard("X", a)
        store.moveBoard("X", b)
        holds("in another rocket", 1)
        store.saveMagCal("X", mag(7))
        holds("a newer one replaces it", 7)
        store.unassignBoard("X")
        holds("in none again", 7)
        store.moveBoard("X", b)
        store.deleteRocket(b)
        holds("its rocket deleted", 7)

        assertEquals(BoardCalibrations(null, null), store.calibrationsOf("Y"))
        phone.writesNothing {
            store.saveMagCal("", mag(9))
            store.saveSensorCal("", sensor(9))
        }
        assertEquals(setOf("X"), store.boards.value.keys)
    }

    /** It goes with the calibration through every move, and says what the question before a move says of it. */
    @Test
    fun theRocketACalibrationWasMadeIn_isKeptWithIt() {
        val phone = Phone()
        val store = phone.store
        val atlas = store.addRocket("Atlas").id
        val comet = store.addRocket("Comet").id
        store.moveBoard("X", atlas)
        fun saysOf(rocketId: UUID?) = store.magCalElsewhere("X", rocketId)
        val nothing = MagCalOrigin(false, null)
        for (rocketId in listOf(atlas, comet, null)) assertEquals(nothing, saysOf(rocketId), "it has none")

        store.saveMagCal("X", mag(1))
        for (rocketId in listOf(atlas, comet, null)) {
            assertEquals(MagCalOrigin(true, null), saysOf(rocketId), "nobody knows where it was made")
        }

        store.saveMagCal("X", mag(1).copy(rocketId = atlas))
        assertEquals(nothing, saysOf(atlas))
        for (rocketId in listOf(comet, null)) assertEquals(MagCalOrigin(true, "Atlas"), saysOf(rocketId))
        store.moveBoard("X", comet)
        store.renameRocket(atlas, "Atlas II")
        for (s in phone.both()) assertEquals(mag(1).copy(rocketId = atlas), s.calibrationsOf("X").mag)
        assertEquals(MagCalOrigin(true, "Atlas II"), saysOf(null))

        store.deleteRocket(atlas)
        for (rocketId in listOf(comet, null)) assertEquals(MagCalOrigin(true, null), saysOf(rocketId))
        assertEquals(nothing, store.magCalElsewhere("Y", atlas), "no board of that ID")
    }

    /** There is no such number in JSON: the file with every board in it could not be read again. */
    @Test
    fun aCalibrationThatIsNotFinite_isNotSaved() {
        val phone = Phone()
        phone.store.saveMagCal("X", mag(1))
        phone.store.saveSensorCal("X", sensor(4))
        phone.writesNothing {
            for (none in listOf(Float.NaN, Float.POSITIVE_INFINITY, Float.NEGATIVE_INFINITY)) {
                phone.store.saveMagCal("X", mag(9).copy(fieldRuT = none))
                phone.store.saveMagCal("X", mag(9).copy(residualUT = none))
                phone.store.saveSensorCal("X", sensor(9).copy(hgX = none))
                phone.store.saveSensorCal("X", sensor(9).copy(hgY = none))
                phone.store.saveSensorCal("X", sensor(9).copy(hgZ = none))
            }
        }
        for (s in phone.both()) assertEquals(BoardCalibrations(mag(1), sensor(4)), s.calibrationsOf("X"))
    }

    // ── Rockets ──────────────────────────────────────────────────────────

    @Test
    fun rockets_sortByName_dedupe_rename_andUpdate() {
        val phone = Phone()
        val store = phone.store
        val z = store.addRocket("Zulu")
        val a = store.addRocket("alpha")
        assertEquals(listOf("alpha", "Zulu"), store.rockets.value.map { it.name })
        val before = store.settingsOf(z.id)!!
        store.renameRocket(z.id, "alpha")
        store.updateRocket(a.id) { it.copy(mainDeployAltAglFt = 500.0) }
        for (s in phone.both()) {
            assertEquals("alpha 2", s.rocket(z.id)?.name)
            assertEquals("alpha 2", s.settingsOf(z.id)?.name, "the settings keep a copy")
            assertEquals(before.updatedAtMs, s.settingsOf(z.id)?.updatedAtMs, "a rename is not an edit")
            assertEquals(500.0, s.rocket(a.id)?.mainDeployAltAglFt)
            assertEquals(500.0, s.settingsOf(a.id)?.mainDeployAltAglFt)
            assertEquals(emptySet(), s.ownedBy(a.id))
        }
        for (name in listOf("  ", "alpha", " alpha ", "alpha 2")) {
            store.renameRocket(z.id, name)
            assertEquals("alpha 2", store.rocket(z.id)?.name, "as $name")
        }
        store.updateRocket(UUID.randomUUID()) { it.copy(name = "Nobody") }
        assertEquals(2, store.rockets.value.size)
    }

    /**
     * A rocket's page is opened for any rocket: what is typed there is that
     * one's, whichever is active.  The landing prediction reads the active one's
     * recovery numbers.
     */
    @Test
    fun anEditOfOneRocket_leavesTheActiveOneAlone() {
        val phone = Phone()
        val store = phone.store
        val atlas = store.addRocket("Atlas").id
        val comet = store.addRocket("Comet").id
        store.setActive(atlas)
        val before = store.activeRocket to store.activeProfile
        store.updateRocket(comet) {
            it.copy(
                name = "Comet II", notes = "54 mm",
                apogeeAglFt = 1500.0, drogueRateFps = 70.0, mainRateFps = 20.0, mainDeployAltAglFt = 400.0,
            )
        }
        for (s in phone.both()) {
            assertEquals(atlas, s.activeId.value)
            assertEquals(before, s.activeRocket to s.activeProfile)
            assertEquals(listOf("Comet II", "54 mm"), s.rocket(comet)?.let { listOf(it.name, it.notes) })
            assertEquals(1500.0, s.rocket(comet)?.apogeeAglFt)
            val settings = assertNotNull(s.settingsOf(comet))
            assertEquals(
                listOf(70.0, 20.0, 400.0),
                listOf(settings.drogueRateFps, settings.mainRateFps, settings.mainDeployAltAglFt),
            )
        }
    }

    @Test
    fun activeRocket_andItsSettings_takeRecoveryFromTheRocket() {
        val store = store()
        val rocket = store.addRocket("A")
        store.updateRocket(rocket.id) {
            it.copy(drogueRateFps = 70.0, mainRateFps = 18.0, mainDeployAltAglFt = 450.0)
        }
        store.moveBoard("boardA", rocket.id)
        store.edit(rocket.id) { it.copy(drogueRateFps = 1.0, pyro1Enabled = true, pyro1TriggerMode = 1) }
        assertNull(store.activeProfile)
        store.setActive(rocket.id)

        assertEquals(rocket.id, store.activeRocket?.id)
        val flight = assertNotNull(store.activeProfile)
        assertEquals(70.0, flight.drogueRateFps, "the rocket's: a settings edit does not reach it")
        assertEquals(18.0, flight.mainRateFps)
        assertEquals(450.0, flight.mainDeployAltAglFt)
        assertTrue(flight.pyro1Enabled)
        assertEquals(70.0 * 0.3048, RecoveryProfile.from(flight).drogueMps, 1e-9)
    }

    /** Suspended while a board in no rocket is connected: the choice is only put aside. */
    @Test
    fun aSuspendedActiveRocket_comesBack() {
        val phone = Phone()
        val store = phone.store
        val a = store.addRocket("A").id
        store.setActive(a)
        store.suspendActive()
        assertNull(store.activeId.value)
        assertNull(store.activeProfile)
        assertNull(store.activeRocket)
        assertEquals(a, phone.reloaded().activeId.value, "the app closed meanwhile")
        store.restoreActive()
        assertEquals(a, store.activeId.value)

        store.suspendActive()
        store.deleteRocket(a)
        store.restoreActive()
        assertNull(store.activeId.value, "deleted meanwhile")
        store.setActive(UUID.randomUUID())
        for (s in phone.both()) assertNull(s.activeId.value, "nor one that is not there")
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

    // ── A file that can't be read ────────────────────────────────────────

    @Test
    fun corruptSettings_areFactoryDefaultsNobodyChose() {
        val phone = Phone()
        val id = phone.rocketWithBoards()
        phone.store.edit(id) { it.copy(pidKp = 0.5f) }
        phone.file("rocket_settings", id).writeText("{ not json")
        val s = phone.reloaded()
        assertEquals("R", s.settingsOf(id)?.name)
        assertEquals(RocketProfile.makeDefault("x", 0).pidKp, s.settingsOf(id)?.pidKp)
        assertEquals(emptySet(), s.ownedBy(id), "never sent: the next board is read")
        assertEquals(listOf("A", "B"), s.boardsIn(id))
        assertEquals(emptySet(), s.owedTo("A"))
        phone.writesNothing { phone.reloaded() }
    }

    @Test
    fun aCorruptRocketFile_leavesItsBoardsUnassigned() {
        val phone = Phone()
        val id = phone.rocketWithBoards()
        phone.store.edit(id) { it.copy(pidKp = 0.5f) }
        phone.store.setActive(id)
        phone.file("rockets", id).writeText("{ not json")
        val s = phone.reloaded()
        assertEquals(listOf("S"), s.rockets.value.map { it.name })
        for (board in listOf("A", "B")) assertEquals(BoardRecord(), s.boards.value[board], board)
        assertNotNull(s.rocketOfBoard("C"))
        assertNull(s.activeId.value)
    }

    @Test
    fun aCorruptBoardsFile_leavesEveryBoardUnassigned() {
        val phone = Phone()
        val id = phone.rocketWithBoards()
        phone.store.edit(id) { it.copy(pidKp = 0.5f) }
        File(phone.dir, "boards.json").writeText("{ not json")
        val s = phone.reloaded()
        assertTrue(s.boards.value.isEmpty())
        assertEquals(0.5f, s.settingsOf(id)?.pidKp, "the rockets keep their settings")
        assertEquals(setOf(ConfigGroup.PID), s.ownedBy(id))
    }

    @Test
    fun oneBadBoardRecord_costsOneBoard() {
        val phone = Phone()
        phone.rocketWithBoards()
        val file = File(phone.dir, "boards.json")
        file.writeText(JsonObject(Json.parseToJsonElement(file.readText()).jsonObject + ("A" to JsonPrimitive(3))).toString())
        assertEquals(setOf("B", "C"), phone.reloaded().boards.value.keys)
        // One that names no rocket there could be is in none, so owed nothing.
        file.writeText("""{"A":{"rocketId":"R","owed":["PID"]}}""")
        assertEquals(mapOf("A" to BoardRecord()), phone.reloaded().boards.value)
    }

    // ── Pyro settings the phone has not seen ─────────────────────────────

    private fun RocketProfile.withPyro1(seconds: Float) =
        withPyroChannels(pyroChannels.mapIndexed { i, ch -> if (i == 0) ch.copy(enabled = true, value = seconds) else ch })

    /**
     * A pyro change notes what the rocket's boards held until then: that is
     * what one of them may be sent the change over without a question.
     */
    @Test
    fun aPyroChange_notesWhatTheRocketsBoardsHeld() {
        val phone = Phone()
        val store = phone.store
        val id = phone.rocketWithBoards()
        assertEquals(PyroOver.ANY, store.pyroOverOf("A"), "put in the rocket and never read")
        store.pyroAgreed("A")
        assertNull(store.pyroOverOf("A"), "read since, and owed none")
        val before = store.settingsOf(id)!!.pyroChannels
        store.edit(id) { it.withPyro1(2f) }
        val first = store.settingsOf(id)!!.pyroChannels
        store.edit(id) { it.withPyro1(3f) }
        for (s in phone.both()) {
            assertEquals(PyroOver(held = listOf(before)), s.pyroOverOf("A"), "not the change it was never sent")
            assertEquals(PyroOver.ANY, s.pyroOverOf("B"), "the move still says to send")
            assertEquals(PyroOver.ANY, s.pyroOverOf("C"), "another rocket's board")
        }
        // What it reported as a write went out, and what was written.
        store.pyroHeld("A", listOf(before, first))
        store.pyroHeld("B", listOf(first))
        assertEquals(PyroOver(held = listOf(before, first)), store.pyroOverOf("A"))
        assertEquals(PyroOver.ANY, store.pyroOverOf("B"))
        store.delivered("A", setOf(ConfigGroup.PYRO))
        store.pyroHeld("A", listOf(first))
        for (s in phone.both()) {
            assertNull(s.pyroOverOf("A"), "it has the rocket's, and only a board that is owed them holds others")
            assertEquals(PyroOver.ANY, s.pyroOverOf("B"))
        }
    }

    /** The oldest go when there are too many, and one that is there already is not there twice. */
    @Test
    fun whatABoardMayHold_isKeptToTheLatest() {
        val settings = (1..10).map { n -> RocketProfile.makeDefault("R", 0).withPyro1(n.toFloat()).pyroChannels }
        val latest = settings.takeLast(PyroOver.MOST_HELD)
        assertEquals(latest, PyroOver().with(settings).held)
        assertEquals(latest, PyroOver().with(settings).with(settings.takeLast(2)).held)
        assertEquals(PyroOver.ANY, PyroOver.ANY.with(settings))
    }

    /** The board's pyro settings stay: it is owed none, and the rocket's other boards still are. */
    @Test
    fun keepingTheBoardsPyroSettings_dropsTheChangeThatWaitedForIt() {
        val phone = Phone()
        val store = phone.store
        val id = phone.rocketWithBoards()
        store.pyroAgreed("A")
        store.edit(id) { it.withPyro1(2f).copy(pidKp = 0.5f) }
        store.keepPyroOfBoard("A")
        store.keepPyroOfBoard("nobody")
        for (s in phone.both()) {
            assertEquals(setOf(ConfigGroup.PID), s.owedTo("A"))
            assertNull(s.pyroOverOf("A"))
            assertEquals(setOf(ConfigGroup.PID, ConfigGroup.PYRO), s.owedTo("B"))
        }
    }

    @Test
    fun sendAll_sendsThePyroSettingsWhateverTheBoardHolds() {
        val phone = Phone()
        val store = phone.store
        val id = phone.rocketWithBoards()
        store.pyroAgreed("A")
        store.edit(id) { it.withPyro1(2f) }
        assertFalse(store.pyroOverOf("A")!!.any)
        store.sendAll("A", BoardFamily.MANTIS)
        for (s in phone.both()) assertEquals(PyroOver.ANY, s.pyroOverOf("A"))
        // And taken out of the rocket, there is nothing to send it.
        store.unassignBoard("A")
        for (s in phone.both()) assertNull(s.pyroOverOf("A"))
    }

    /**
     * A pyro change that waited when a build from before 2026-12-29 was last
     * run has no word on what the board held: it is sent once more as that
     * build would have sent it.  And what a board held means nothing once it is
     * owed no pyro settings.
     */
    @Test
    fun aPyroChangeThatWaitedUnderAnOlderBuild_isSentWithoutAQuestion() {
        val phone = Phone()
        val id = phone.rocketWithBoards()
        phone.store.pyroAgreed("A")
        phone.store.pyroAgreed("B")
        phone.store.edit(id) { it.withPyro1(2f) }
        val file = File(phone.dir, "boards.json")
        val written = Json.parseToJsonElement(file.readText()).jsonObject
        assertTrue("\"held\"" in written.getValue("A").toString(), written.toString())

        file.writeText(JsonObject(written.mapValues { (_, b) -> JsonObject(b.jsonObject - "pyroOver") }).toString())
        var s = phone.reloaded()
        assertEquals(PyroOver.ANY, s.pyroOverOf("A"))
        assertEquals(PyroOver.ANY, s.pyroOverOf("B"))
        assertNull(s.pyroOverOf("C"), "owed none")

        file.writeText(JsonObject(written + ("A" to JsonObject(written.getValue("A").jsonObject - "owed"))).toString())
        s = phone.reloaded()
        assertNull(s.pyroOverOf("A"))
        assertEquals(emptySet(), s.owedTo("A"))
        assertFalse(s.pyroOverOf("B")!!.any)
    }

    // ── Codecs ───────────────────────────────────────────────────────────

    /**
     * The system was renamed from guidance to flight stabilization.  What a
     * rocket's settings and a board's record store keeps the names it was
     * first stored under, so a build from either side of the rename reads the
     * other's files.
     */
    @Test
    fun flightStabilizationKeepsItsStoredNames() {
        val group = setOf(ConfigGroup.FLIGHT_STABILIZATION)
        assertEquals("GUIDANCE", ConfigGroup.FLIGHT_STABILIZATION.storedName)
        val p = RocketProfile.makeDefault("A", 1_700_000_000_000).copy(
            flightStabilizationEnabled = true,
            pnFlightStabilizationLaw = 1,
            ownedGroups = group,
        )
        val json = RocketProfileCodec.encode(p)
        assertTrue(json.contains("\"guidanceEnabled\":true"), json)
        assertTrue(json.contains("\"pnGuidanceLaw\":1"), json)
        assertTrue(json.contains("\"ownedGroups\":[\"GUIDANCE\"]"), json)
        assertFalse(json.contains("lightStabilization"), json)

        val back = assertNotNull(RocketProfileCodec.decode(json, 0))
        assertTrue(back.flightStabilizationEnabled)
        assertEquals(1, back.pnFlightStabilizationLaw)
        assertEquals(group, back.ownedGroups)

        val boards = BoardRecordCodec.encode(mapOf("b" to BoardRecord(rocketId = p.id, owed = group)))
        assertTrue(boards.contains("\"owed\":[\"GUIDANCE\"]"), boards)
        assertEquals(group, BoardRecordCodec.decode(boards, 0L)?.get("b")?.owed)
    }

    @Test
    fun profileCodec_roundTripsTheOwnedGroups_andToleratesTheirAbsence() {
        val p = RocketProfile.makeDefault("A", 1_700_000_000_000).copy(
            ownedGroups = setOf(ConfigGroup.PYRO, ConfigGroup.PID),
        )
        val json = RocketProfileCodec.encode(p)
        assertTrue(json.contains("\"ownedGroups\":[\"PID\",\"PYRO\"]"), "in table order: $json")
        assertEquals(p, RocketProfileCodec.decode(json, 0))
        // A group this build does not know has no value here either.
        val newer = assertNotNull(
            RocketProfileCodec.decode("""{"name":"N","ownedGroups":["PID","SOMETHING_NEWER",7]}""", 0),
        )
        assertEquals(setOf(ConfigGroup.PID), newer.ownedGroups)

        // A record written before rockets owned anything: no key, nothing owned.
        val old = assertNotNull(RocketProfileCodec.decode("""{"name":"Old"}""", 0))
        assertEquals(emptySet(), old.ownedGroups)
        // What an older build kept per board is not in a rocket's settings.
        for (key in listOf("rocketId", "lastUsedUnitID", "pendingGroups", "boardReadAt", "magCal", "sensorCal")) {
            assertFalse(json.contains("\"$key\""), key)
        }
    }

    /** What a board may be sent pyro settings over, under the names iOS stores a channel's fields by. */
    @Test
    fun boardRecordCodec_roundTripsWhatPyroMayBeSentOver() {
        val rocket = UUID.randomUUID()
        val off = PyroChannelConfig(false, PyroTriggerRule.MODE_TIME_AFTER_APOGEE, 1f)
        val stage = PyroChannelConfig(
            true, PyroTriggerRule.MODE_TIME_AFTER_BURNOUT, 1.25f, maxTiltDeg = 25, maxTiltEverDeg = 45,
            minHeightM = 15f, minClimbMps = 12.5f, untilTiltOn = true, untilTiltDeg = 12, untilMaxDelayS = 15.5f,
        )
        val held = listOf(listOf(off, off, off, off), listOf(off, off, stage, off))
        val pyro = setOf(ConfigGroup.PYRO)
        val boards = mapOf(
            "A" to BoardRecord(rocketId = rocket, pyroOver = PyroOver.ANY),
            "B" to BoardRecord(rocketId = rocket, owed = pyro, pyroOver = PyroOver(held = held)),
            "C" to BoardRecord(rocketId = rocket, owed = pyro, pyroOver = PyroOver()),
        )
        val json = BoardRecordCodec.encode(boards)
        assertEquals(boards, BoardRecordCodec.decode(json, 0))
        assertTrue("\"pyroOver\":{\"any\":true}" in json, json)
        assertTrue("\"pyroOver\":{}" in json, "owed, and nothing known of what it holds: $json")
        val channel = "{\"enabled\":true,\"mode\":3,\"value\":1.25,\"maxTiltDeg\":25,\"maxTiltEverDeg\":45," +
            "\"minHeightM\":15.0,\"minClimbMps\":12.5,\"untilOn\":true,\"untilTiltDeg\":12,\"untilMaxDelayS\":15.5}"
        assertTrue(channel in json, json)

        // Settings that cannot be read are not known to be held: three channels, or one without its mode.
        fun read(over: String) =
            BoardRecordCodec.decode("{\"A\":{\"rocketId\":\"$rocket\",\"owed\":[\"PYRO\"],\"pyroOver\":$over}}", 0)?.get("A")?.pyroOver
        val one = "{\"enabled\":false,\"mode\":0,\"value\":1.0,\"maxTiltDeg\":${off.maxTiltDeg}," +
            "\"maxTiltEverDeg\":${off.maxTiltEverDeg},\"minHeightM\":${off.minHeightM},\"minClimbMps\":${off.minClimbMps}," +
            "\"untilOn\":false,\"untilTiltDeg\":${off.untilTiltDeg},\"untilMaxDelayS\":${off.untilMaxDelayS}}"
        assertEquals(PyroOver(held = listOf(held[0])), read("{\"held\":[[$one,$one,$one,$one]]}"))
        assertEquals(PyroOver(), read("{\"held\":[[$one,$one,$one]]}"))
        assertEquals(PyroOver(), read("{\"held\":[[$one,$one,$one,${one.replace("\"mode\":0,", "")}],7]}"))
        assertEquals(PyroOver(), read("{\"any\":\"yes\",\"held\":3}"))
        assertNull(read("true"), "not a record of it: read as none")
    }

    @Test
    fun boardRecordCodec_roundTrips_andLeavesOutWhatIsNotThere() {
        val rocket = UUID.randomUUID()
        val last = UUID.randomUUID()
        val mag = MagCalData(-321, 456, -789, 48.2f, 3.7f, "A", 1_753_000_000_000)
        val boards = mapOf(
            "B" to BoardRecord(rocketId = rocket, owed = setOf(ConfigGroup.PYRO, ConfigGroup.SERVO)),
            "A" to BoardRecord(
                lastRocketId = last,
                magCal = mag,
                sensorCal = SensorCalData(-4, 5, 6, -0.65f, 1.48f, 0.91f, "A", 1_753_000_001_000),
            ),
        )
        val json = BoardRecordCodec.encode(boards)
        assertEquals(boards, BoardRecordCodec.decode(json, 0))
        assertEquals(1, "\"rocketId\"".toRegex().findAll(json).count(), json)
        assertFalse("tooOldFor" in json, json)
        assertFalse("pyroOver" in json, json)
        val old = mapOf("B" to boards.getValue("B").copy(tooOldFor = setOf(ConfigGroup.GNSS_LOG)))
        assertEquals(old, BoardRecordCodec.decode(BoardRecordCodec.encode(old), 0))
        // A calibration without its rocket, or with one that is no ID, is a calibration all the same.
        val made = BoardRecordCodec.encode(mapOf("A" to BoardRecord(magCal = mag.copy(rocketId = rocket))))
        val id = rocket.toString().uppercase()
        assertTrue(made.contains("\"rocketId\":\"$id\""), made)
        assertEquals(rocket, BoardRecordCodec.decode(made, 0)?.get("A")?.magCal?.rocketId)
        assertEquals(mag, BoardRecordCodec.decode(made.replace(id, "Atlas"), 0)?.get("A")?.magCal)
        assertTrue(
            json.contains("\"B\":{\"rocketId\":\"${rocket.toString().uppercase()}\",\"owed\":[\"SERVO\",\"PYRO\"]}"),
            json,
        )
        assertEquals(mapOf("C" to BoardRecord()), BoardRecordCodec.decode("""{"C":{}}""", 0))
        assertNull(BoardRecordCodec.decode("[1]", 0))
        assertNull(BoardRecordCodec.decode("{", 0))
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

/**
 * docs/plans/rockets-and-devices.md, "Config groups": every field, exactly
 * once, in every place that has to know it: compared, copied, sent, read back
 * and saved.
 */
class ConfigGroupsTest {

    private val nonGroupFields = setOf(
        "id", "name", "notes", "createdAtMs", "updatedAtMs", "ownedGroups",
        // Recovery: app-only, never sent (a copy of the Rocket's).
        // (ballisticDragK was dropped 2026-11-27: the live coast uses a fixed k.)
        "drogueRateFps", "mainRateFps", "mainDeployAltAglFt", "hasDrogue",
    )

    /** The spec's table: field → its group, and an edit of that field alone, on [base] and on [wire]. */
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
        "pnGainFallSpeed" to (ConfigGroup.FLIGHT_STABILIZATION to { p -> p.copy(pnGainFallSpeed = 80f) }),
        "pnRateDamp" to (ConfigGroup.FLIGHT_STABILIZATION to { p -> p.copy(pnRateDamp = 45f) }),
        "pnBoostTilt" to (ConfigGroup.FLIGHT_STABILIZATION to { p -> p.copy(pnBoostTilt = 60f) }),
        "pnFinPulseDeg" to (ConfigGroup.FLIGHT_STABILIZATION to { p -> p.copy(pnFinPulseDeg = 8f) }),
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
        // Unknown is always held with zeros (AntennaOffset).
        "antennaOffsetKnown" to (ConfigGroup.ANTENNA_OFFSET to { p ->
            p.withAntennaOffset(if (p.antennaOffsetKnown) AntennaOffset.UNKNOWN else AntennaOffset(true, 0, 0, 0))
        }),
        "antennaXMm" to (ConfigGroup.ANTENNA_OFFSET to { p -> p.copy(antennaXMm = 10) }),
        "antennaYMm" to (ConfigGroup.ANTENNA_OFFSET to { p -> p.copy(antennaYMm = 10) }),
        "antennaZMm" to (ConfigGroup.ANTENNA_OFFSET to { p -> p.copy(antennaZMm = 10) }),
        "batteryType" to (ConfigGroup.BATTERY to { p -> p.copy(batteryType = 1) }),
        "pyro1Enabled" to (ConfigGroup.PYRO to { p -> p.copy(pyro1Enabled = !p.pyro1Enabled) }),
        "pyro1TriggerMode" to (ConfigGroup.PYRO to { p -> p.copy(pyro1TriggerMode = 3) }),
        "pyro1TriggerValue" to (ConfigGroup.PYRO to { p -> p.copy(pyro1TriggerValue = 3f) }),
        "pyro2Enabled" to (ConfigGroup.PYRO to { p -> p.copy(pyro2Enabled = !p.pyro2Enabled) }),
        "pyro2TriggerMode" to (ConfigGroup.PYRO to { p -> p.copy(pyro2TriggerMode = 3) }),
        "pyro2TriggerValue" to (ConfigGroup.PYRO to { p -> p.copy(pyro2TriggerValue = 3f) }),
        "pyro3Enabled" to (ConfigGroup.PYRO to { p -> p.copy(pyro3Enabled = !p.pyro3Enabled) }),
        "pyro3TriggerMode" to (ConfigGroup.PYRO to { p -> p.copy(pyro3TriggerMode = 3) }),
        "pyro3TriggerValue" to (ConfigGroup.PYRO to { p -> p.copy(pyro3TriggerValue = 3f) }),
        "pyro4Enabled" to (ConfigGroup.PYRO to { p -> p.copy(pyro4Enabled = !p.pyro4Enabled) }),
        "pyro4TriggerMode" to (ConfigGroup.PYRO to { p -> p.copy(pyro4TriggerMode = 3) }),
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
        "pyro1UntilTiltOn" to (ConfigGroup.PYRO to { p -> p.copy(pyro1UntilTiltOn = !p.pyro1UntilTiltOn) }),
        "pyro2UntilTiltOn" to (ConfigGroup.PYRO to { p -> p.copy(pyro2UntilTiltOn = !p.pyro2UntilTiltOn) }),
        "pyro3UntilTiltOn" to (ConfigGroup.PYRO to { p -> p.copy(pyro3UntilTiltOn = !p.pyro3UntilTiltOn) }),
        "pyro4UntilTiltOn" to (ConfigGroup.PYRO to { p -> p.copy(pyro4UntilTiltOn = !p.pyro4UntilTiltOn) }),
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

    /**
     * Settings of which a board is sent and reports every field: each pyro
     * channel an ascent one that waits for a predicted tilt, and an antenna
     * offset that is known.
     */
    private val wire = base
        .withPyroChannels(
            base.pyroChannels.map {
                it.copy(enabled = true, mode = PyroTriggerRule.MODE_TIME_AFTER_LAUNCH, value = 4f, untilTiltOn = true)
            },
        )
        .withAntennaOffset(AntennaOffset(true, 1, 2, 3))

    /** A new settings field has to be put in a group (or named app-only) here. */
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
        for (from in listOf(base, wire)) {
            for ((field, e) in edits) {
                val (group, edit) = e
                val edited = edit(from)
                assertFalse(ConfigGroups.same(from, edited, group), field)
                assertEquals(setOf(group), ConfigGroups.changed(from, edited), field)
            }
        }
        // App-only and identity fields are no group.
        val appOnly = base.copy(
            id = UUID.randomUUID(), name = "n", notes = "x", createdAtMs = 1, updatedAtMs = 2,
            ownedGroups = setOf(ConfigGroup.PID), drogueRateFps = 1.0, mainRateFps = 2.0, mainDeployAltAglFt = 3.0,
        )
        assertTrue(ConfigGroups.changed(base, appOnly).isEmpty())
        // Waypoint ids are bookkeeping, and their mode is never sent.
        val wp = ProfileRollWaypoint(timeSeconds = 1f, angleDeg = 2f)
        val (a, b) = listOf(wp, wp.copy(id = UUID.randomUUID(), mode = 1)).map { base.copy(rollWaypoints = listOf(it)) }
        assertTrue(ConfigGroups.same(a, b, ConfigGroup.ROLL_PROFILE))
        assertTrue(ConfigGroups.sameOnWire(a, b, ConfigGroup.ROLL_PROFILE))
    }

    /** The comparison for what a board reports misses no field either. */
    @Test
    fun sameOnWire_seesEveryFieldOfItsGroup_andNoOther() {
        for ((field, e) in edits) {
            val (group, edit) = e
            val edited = edit(wire)
            assertEquals(listOf(group), ConfigGroup.entries.filterNot { ConfigGroups.sameOnWire(wire, edited, it) }, field)
        }
    }

    /**
     * A rocket reads a channel's ascent settings only in an ascent mode, and
     * delay until's two values only while it is on, so it reports no others:
     * an edit of one differs from before, but never from a report.
     */
    @Test
    fun sameOnWire_leavesOutWhatTheChannelDoesNotUse() {
        fun with(mode: Int, untilOn: Boolean) =
            base.copy(pyro1Enabled = true, pyro1TriggerMode = mode, pyro1UntilTiltOn = untilOn)
        val limits = listOf("pyro1MaxTiltDeg", "pyro1MaxTiltEverDeg", "pyro1MinHeightM", "pyro1MinClimbMps")
        val until = listOf("pyro1UntilTiltDeg", "pyro1UntilMaxDelayS")
        fun unseen(p: RocketProfile, fields: List<String>) = fields.filter { field ->
            val edited = edits.getValue(field).second(p)
            assertFalse(ConfigGroups.same(p, edited, ConfigGroup.PYRO), field)
            ConfigGroups.sameOnWire(p, edited, ConfigGroup.PYRO)
        }
        for (recovery in listOf(PyroTriggerRule.MODE_TIME_AFTER_APOGEE, PyroTriggerRule.MODE_ALTITUDE_ON_DESCENT)) {
            assertEquals(limits + until, unseen(with(recovery, untilOn = true), limits + until))
        }
        for (ascent in listOf(PyroTriggerRule.MODE_TIME_AFTER_LAUNCH, PyroTriggerRule.MODE_TIME_AFTER_BURNOUT)) {
            assertEquals(until, unseen(with(ascent, untilOn = false), limits + until))
            assertEquals(emptyList(), unseen(with(ascent, untilOn = true), limits + until))
        }
    }

    /**
     * A limit of 0 is "not given" to a rocket, which reports what it goes by
     * instead: only that is no difference, and only for a channel that is off.
     * One that is on is not sent with a 0.  In the rocket's settings the 0 is a
     * value of its own.
     */
    @Test
    fun sameOnWire_takesALimitOfZero_asWhatTheRocketGoesByInstead() {
        class Zero(
            val name: String,
            val typed: (RocketProfile) -> RocketProfile,
            val reported: (RocketProfile) -> RocketProfile,
            val another: (RocketProfile) -> RocketProfile,
        )
        val zeros = listOf(
            Zero(
                "tilt since launch: the tilt when it fires", { it.copy(pyro1MaxTiltEverDeg = 0) },
                { it.copy(pyro1MaxTiltEverDeg = 25) }, { it.copy(pyro1MaxTiltEverDeg = 60) },
            ),
            Zero(
                "min height: 15 m", { it.copy(pyro1MinHeightM = 0f) },
                { it.copy(pyro1MinHeightM = 15f) }, { it.copy(pyro1MinHeightM = 20f) },
            ),
            Zero(
                "min climb: 15 m/s", { it.copy(pyro1MinClimbMps = 0f) },
                { it.copy(pyro1MinClimbMps = 15f) }, { it.copy(pyro1MinClimbMps = 20f) },
            ),
            Zero(
                "predicted tilt: delay until is off", { it.copy(pyro1UntilTiltDeg = 0) },
                { it.copy(pyro1UntilTiltOn = false) }, { it.copy(pyro1UntilTiltDeg = 10) },
            ),
        )
        for (ascent in listOf(PyroTriggerRule.MODE_TIME_AFTER_LAUNCH, PyroTriggerRule.MODE_TIME_AFTER_BURNOUT)) {
            val channel = base.copy(
                pyro1TriggerMode = ascent, pyro1MaxTiltDeg = 25, pyro1MaxTiltEverDeg = 70,
                pyro1MinHeightM = 30f, pyro1MinClimbMps = 40f, pyro1UntilTiltOn = true, pyro1UntilTiltDeg = 12,
            )
            for (zero in zeros) {
                val typed = zero.typed(channel)
                val reported = zero.reported(channel)
                val another = zero.another(channel)
                assertTrue(ConfigGroups.sameOnWire(typed, reported, ConfigGroup.PYRO), zero.name)
                assertTrue(ConfigGroups.sameOnWire(reported, typed, ConfigGroup.PYRO), zero.name)
                assertFalse(ConfigGroups.sameOnWire(typed, another, ConfigGroup.PYRO), zero.name)
                assertFalse(ConfigGroups.sameOnWire(another, typed, ConfigGroup.PYRO), zero.name)
                assertEquals(setOf(ConfigGroup.PYRO), ConfigGroups.changed(reported, typed), zero.name)
                val on = listOf(typed, reported).map { it.copy(pyro1Enabled = true) }
                assertFalse(ConfigGroups.sameOnWire(on[0], on[1], ConfigGroup.PYRO), "${zero.name}, the channel on")
            }
            // One so small that the rocket reports it as 0.0 is the one that was set.
            for ((name, small, asReported) in listOf(
                Triple("min height", channel.copy(pyro1MinHeightM = 0.03f), channel.copy(pyro1MinHeightM = 0f)),
                Triple("min climb", channel.copy(pyro1MinClimbMps = 0.04f), channel.copy(pyro1MinClimbMps = 0f)),
            )) {
                assertTrue(ConfigGroups.sameOnWire(small, asReported, ConfigGroup.PYRO), "$name, so small")
                assertTrue(ConfigGroups.sameOnWire(asReported, small, ConfigGroup.PYRO), "$name, so small")
                assertEquals(setOf(ConfigGroup.PYRO), ConfigGroups.changed(asReported, small), "$name: an edit")
            }
        }
    }

    @Test
    fun copy_carriesEveryFieldOfItsGroup_andNoOther() {
        // Every field edited at once.
        val all = edits.values.fold(base) { p, (_, edit) -> edit(p) }
        assertEquals(ConfigGroup.entries.toSet(), ConfigGroups.changed(base, all))
        for (g in ConfigGroup.entries) {
            val copied = ConfigGroups.copy(g, from = all, to = base)
            assertEquals(setOf(g), ConfigGroups.changed(base, copied), "$g copies only its own fields")
            assertTrue(ConfigGroups.same(copied, all, g), "$g copies all of its fields")
        }
        for ((field, e) in edits) {
            val (group, edit) = e
            val edited = edit(base)
            assertEquals(edited, ConfigGroups.copy(group, from = edited, to = base), field)
            assertEquals(base, ConfigGroups.copy(group, from = base, to = edited), field)
        }
    }

    /** A field its command leaves out would be saved, shown and owed, and never reach the board. */
    @Test
    fun frame_carriesEveryFieldOfItsGroup() {
        for ((field, e) in edits) {
            val (group, edit) = e
            val before = assertNotNull(ConfigGroups.frame(group, wire), field)
            val after = assertNotNull(ConfigGroups.frame(group, edit(wire)), field)
            assertEquals(before[0], after[0], "$field: one command a group")
            assertFalse(before.contentEquals(after), "$field is sent")
        }
    }

    /**
     * ... and each where the firmware reads it: of two fields in each other's
     * place both still change the frame.
     */
    @Test
    fun frame_hasEveryFieldWhereTheFirmwareReadsIt() {
        fun RocketProfile.valueOf(field: String): Any? =
            if (field == "rollWaypoints") rollWaypoints.map { it.timeSeconds to it.angleDeg }
            else RocketProfile::class.java.getDeclaredField(field).apply { isAccessible = true }.get(this)

        val read = mutableSetOf<String>()
        for ((field, e) in edits) {
            val (group, edit) = e
            val edited = edit(wire)
            val fields = asTheFirmwareReads(group, assertNotNull(ConfigGroups.frame(group, edited), field))
            assertEquals(fields.mapValues { (name, _) -> edited.valueOf(name) }, fields, "$field edited")
            read += fields.keys
        }
        assertEquals(edits.keys, read)
    }

    /**
     * The command of [group] as the firmware's structs have it
     * (RocketComputerTypes.h), under the names of the settings' fields.
     */
    private fun asTheFirmwareReads(group: ConfigGroup, frame: ByteArray): Map<String, Any> {
        val b = LeBuffer(frame)
        val number = b.u8()
        fun flag() = b.u8().also { assertTrue(it in 0..1, "$group: a flag of $it") } == 1
        fun perServo() = b.u8().let { mask -> List(4) { mask shr it and 1 == 1 } }
        fun floats(vararg names: String) = names.associateWith { b.f32() }
        val command: Pair<Int, Map<String, Any>> = when (group) {
            // ServoConfigData
            ConfigGroup.SERVO -> 12 to buildMap {
                for (i in 1..4) put("servoBias$i", b.i16())
                for (name in listOf("servoHz", "servoMinUs", "servoMaxUs")) put(name, b.i16())
                val (min, max) = b.f32() to b.f32()
                assertEquals(-max, min, "the travel is even")
                put("finTravelDeg", max - min)
            }
            // PIDConfigData
            ConfigGroup.PID -> 13 to floats("pidKp", "pidKi", "pidKd", "pidMinCmd", "pidMaxCmd")
            ConfigGroup.SERVO_ENABLE -> 14 to mapOf("servoControlEnabled" to flag())
            ConfigGroup.GAIN_SCHEDULE -> 22 to mapOf("gainScheduleEnabled" to flag())
            // RollControlConfigData
            ConfigGroup.ROLL_CONTROL -> 31 to buildMap {
                put("useAngleControl", flag())
                b.bytes(1)
                put("rollDelayMs", b.u16())
                putAll(floats("rateCapDps", "kpAngle", "integralSepThreshold", "rollMinSpeedMps"))
            }
            // RollProfileData: always room for eight.
            ConfigGroup.ROLL_PROFILE -> 26 to buildMap {
                val used = b.u8()
                b.bytes(3)
                val waypoints = List(8) { (b.f32() to b.f32()).also { b.bytes(1) } }
                put("rollWaypoints", waypoints.take(used))
            }
            // FlightStabilizationConfigData
            ConfigGroup.FLIGHT_STABILIZATION -> 65 to buildMap {
                putAll(floats("pnNavGain", "pnMaxAccel", "pnAccelToFin", "pnMaxFinDeg", "pnMinSpeed"))
                putAll(floats("pnTargetE", "pnTargetN", "pnTargetAltM"))
                put("pnCoastDelayMs", b.u16())
                put("flightStabilizationEnabled", flag())
                put("pnTargetMode", b.u8())
                putAll(floats("pnKpPos", "pnKdVel"))
                put("pnFlightStabilizationLaw", b.u8())
                putAll(floats("pnTiltLimitBoostDeg", "pnTiltLimitCoastDeg"))
                putAll(floats("pnGainFallSpeed", "pnRateDamp", "pnBoostTilt", "pnFinPulseDeg"))
                assertEquals(1, b.u8(), "this app knows the rate and tilt terms")
            }
            // FinConfigData: where on the ring the fin of each servo is.
            ConfigGroup.FIN_LAYOUT -> 66 to buildMap {
                val azimuths = List(4) { b.f32() }
                val slots = azimuths.sorted()
                assertTrue(slots[0] in setOf(0f, 45f) && slots == List(4) { slots[0] + 90 * it }, "$azimuths")
                put("finRingMode", if (slots[0] == 0f) 0 else 1)
                put("finServoAtSlot", slots.map { azimuths.indexOf(it) + 1 })
                put("finReverse", perServo())
                put("finRollReverse", perServo())
            }
            ConfigGroup.CAMERA -> 33 to mapOf("cameraType" to b.u8())
            ConfigGroup.IMU_ORIENT -> 64 to mapOf("imuOrientSetting" to b.u8())
            ConfigGroup.IMU_RATE -> 67 to mapOf("imuRateHz" to b.u16())
            ConfigGroup.GNSS_LOG -> 79 to mapOf("gnssLogSetting" to b.u8())
            // AntennaOffsetConfigData
            ConfigGroup.ANTENNA_OFFSET -> 81 to buildMap {
                put("antennaOffsetKnown", flag())
                for (name in listOf("antennaXMm", "antennaYMm", "antennaZMm")) put(name, b.i16())
            }
            ConfigGroup.BATTERY -> 88 to mapOf("batteryType" to b.u8())
            // PyroConfigFrame
            ConfigGroup.PYRO -> 34 to buildMap {
                for (i in 1..4) {
                    put("pyro${i}Enabled", flag())
                    put("pyro${i}TriggerMode", b.u8())
                    put("pyro${i}TriggerValue", b.f32())
                }
                for (i in 1..4) put("pyro${i}MaxTiltDeg", b.u8())
                for (i in 1..4) put("pyro${i}MaxTiltEverDeg", b.u8())
                for (i in 1..4) put("pyro${i}MinHeightM", b.f32())
                for (i in 1..4) put("pyro${i}MinClimbMps", b.f32())
                // Delay until predicted tilt: 0 for off, and then no max delay either.
                val tilts = List(4) { b.u8() }
                val maxDelaysMs = List(4) { b.u16() }
                for (i in 1..4) {
                    val (tilt, maxDelayMs) = tilts[i - 1] to maxDelaysMs[i - 1]
                    put("pyro${i}UntilTiltOn", tilt > 0)
                    if (tilt > 0) {
                        put("pyro${i}UntilTiltDeg", tilt)
                        put("pyro${i}UntilMaxDelayS", maxDelayMs / 1000f)
                    } else {
                        assertEquals(0, maxDelayMs)
                    }
                }
            }
        }
        assertEquals(command.first, number, "$group's command")
        assertEquals(0, b.remaining, "$group: nothing is left over")
        return command.second
    }

    /** ... and one left out here would never be read from it. */
    @Test
    fun aReport_carriesEveryFieldOfItsGroup() {
        for ((field, e) in edits) {
            val (group, edit) = e
            val edited = edit(wire)
            val link = SettingsLink(report = fullReport(edited), mainReported = true, pyroReportedAt = 0)
            val reported = assertNotNull(link.reported(group, over = wire), field)
            assertEquals(setOf(group), ConfigGroups.changed(wire, reported), field)
            assertTrue(ConfigGroups.same(reported, edited, group), "$field is read back")
        }
    }

    @Test
    fun theSettingsFile_carriesEveryField() {
        val edited = edits.mapValues { (_, e) -> e.second(wire) } + mapOf(
            "id" to wire.copy(id = UUID.randomUUID()),
            "name" to wire.copy(name = "n"),
            "notes" to wire.copy(notes = "x"),
            // Whole seconds: the dates go through Apple reference seconds.
            "createdAtMs" to wire.copy(createdAtMs = 978_307_205_000),
            "updatedAtMs" to wire.copy(updatedAtMs = 978_307_206_000),
            "ownedGroups" to wire.copy(ownedGroups = setOf(ConfigGroup.PID)),
            "drogueRateFps" to wire.copy(drogueRateFps = 61.0),
            "mainRateFps" to wire.copy(mainRateFps = 13.0),
            "mainDeployAltAglFt" to wire.copy(mainDeployAltAglFt = 650.0),
            "hasDrogue" to wire.copy(hasDrogue = false),
        )
        assertEquals(nonGroupFields + edits.keys, edited.keys)
        for ((field, p) in edited) {
            assertTrue(p != wire, field)
            assertEquals(p, RocketProfileCodec.decode(RocketProfileCodec.encode(p), 0), field)
        }
    }

    /** iOS's names (they were the adoption's own: "PID", "IMU orientation"). */
    @Test
    fun everyGroupHasItsLabel() {
        val labels = listOf(
            "Servo", "PID gains", "Servo control", "Gain schedule", "Roll control", "Roll profile", "Flight stabilization",
            "Fin layout", "Camera", "IMU mounting", "IMU rate", "GNSS log", "GNSS antenna offset", "Battery type",
            "Pyro",
        )
        assertEquals(labels, ConfigGroup.entries.map { ConfigGroups.label(it) })
        assertEquals(labels.joinToString(), ConfigGroups.labels(ConfigGroup.entries.toSet()))
        assertEquals(
            "PID gains, Pyro", ConfigGroups.labels(listOf(ConfigGroup.PYRO, ConfigGroup.PID)), "in the order they are sent",
        )
        assertEquals("", ConfigGroups.labels(emptySet()))
    }

    @Test
    fun aBeetle_hasFiveOfTheGroups() {
        assertEquals(
            listOf(
                ConfigGroup.IMU_ORIENT, ConfigGroup.IMU_RATE, ConfigGroup.GNSS_LOG, ConfigGroup.BATTERY,
                ConfigGroup.PYRO,
            ),
            ConfigGroups.applyingTo(BoardFamily.BEETLE).toList(),
        )
        assertEquals(ConfigGroup.entries, ConfigGroups.applyingTo(BoardFamily.MANTIS).toList())
        assertEquals(ConfigGroup.entries, ConfigGroups.applyingTo(null).toList(), "a board not known is not guessed at")
    }
}

/**
 * What a flight computer that holds [p]'s settings reports, every group of it
 * its own word.
 */
internal fun fullReport(p: RocketProfile): RocketConfig {
    fun until(on: Boolean, deg: Int) = if (on) deg else 0
    fun untilMax(on: Boolean, s: Float) = if (on) s else 0f
    val servoAzimuths = (1..4).map { servo ->
        p.finServoAtSlot.indexOf(servo) * 90f + if (p.finRingMode == 1) 45f else 0f
    }
    fun mask(reversed: List<Boolean>) = reversed.foldIndexed(0) { i, mask, on -> if (on) mask or (1 shl i) else mask }
    return RocketConfig(
        servoBias1 = p.servoBias1, servoHz = p.servoHz, servoMinUs = p.servoMinUs, servoMaxUs = p.servoMaxUs,
        pidKp = p.pidKp, pidKi = p.pidKi, pidKd = p.pidKd, pidMinCmd = p.pidMinCmd, pidMaxCmd = p.pidMaxCmd,
        servoEnabled = p.servoControlEnabled, servoEnabledFromFlightComputer = true,
        gainScheduleEnabled = p.gainScheduleEnabled, gainScheduleFromFlightComputer = true,
        useAngleControl = p.useAngleControl, rollDelayMs = p.rollDelayMs, rollMinSpeedMps = p.rollMinSpeedMps,
        rateCapDps = p.rateCapDps, kpAngle = p.kpAngle, integralSepThreshold = p.integralSepThreshold,
        rollGainsReported = true,
        flightStabilizationEnabled = p.flightStabilizationEnabled,
        cameraType = p.cameraType, cameraSource = CameraTypeSource.FLIGHT_COMPUTER,
        imuOrientSetting = p.imuOrientSetting, imuRateHz = p.imuRateHz, gnssLogSetting = p.gnssLogSetting,
        batteryType = p.batteryType,
        antennaOffset = p.antennaOffset, antennaOffsetFromFlightComputer = true,
        servoExtras = RocketServoExtras(
            bias2 = p.servoBias2, bias3 = p.servoBias3, bias4 = p.servoBias4,
            finMinDeg = p.finMinDeg, finMaxDeg = p.finMaxDeg, finAzimuths = servoAzimuths,
            finReverseMask = mask(p.finReverse), finRollReverseMask = mask(p.finRollReverse),
        ),
        flightStabilizationExtras = RocketFlightStabilizationExtras(
            navGain = p.pnNavGain, maxAccel = p.pnMaxAccel, accelToFin = p.pnAccelToFin, maxFinDeg = p.pnMaxFinDeg,
            minSpeed = p.pnMinSpeed, coastDelayMs = p.pnCoastDelayMs, targetMode = p.pnTargetMode,
            targetE = p.pnTargetE, targetN = p.pnTargetN, targetAltM = p.pnTargetAltM,
            kpPos = p.pnKpPos, kdVel = p.pnKdVel,
            flightStabilizationLaw = p.pnFlightStabilizationLaw, enabled = p.flightStabilizationEnabled,
        ),
        flightStabilizationTilt = FlightStabilizationTilt(
            boostDeg = p.pnTiltLimitBoostDeg, coastDeg = p.pnTiltLimitCoastDeg,
            rateTilt = FlightStabilizationRateTilt(p.pnGainFallSpeed, p.pnRateDamp, p.pnBoostTilt, p.pnFinPulseDeg),
        ),
        rollWaypoints = p.rollWaypoints.map { ReportedRollWaypoint(timeS = it.timeSeconds, angleDeg = it.angleDeg) },
        pyroSource = PyroConfigSource.FLIGHT_COMPUTER, pyroStoredOnFlightComputer = true,
        pyroLimitsSource = PyroConfigSource.FLIGHT_COMPUTER,
        pyro1Enabled = p.pyro1Enabled, pyro1TriggerMode = p.pyro1TriggerMode, pyro1TriggerValue = p.pyro1TriggerValue,
        pyro2Enabled = p.pyro2Enabled, pyro2TriggerMode = p.pyro2TriggerMode, pyro2TriggerValue = p.pyro2TriggerValue,
        pyro3Enabled = p.pyro3Enabled, pyro3TriggerMode = p.pyro3TriggerMode, pyro3TriggerValue = p.pyro3TriggerValue,
        pyro4Enabled = p.pyro4Enabled, pyro4TriggerMode = p.pyro4TriggerMode, pyro4TriggerValue = p.pyro4TriggerValue,
        pyro1MaxTiltDeg = p.pyro1MaxTiltDeg, pyro2MaxTiltDeg = p.pyro2MaxTiltDeg,
        pyro3MaxTiltDeg = p.pyro3MaxTiltDeg, pyro4MaxTiltDeg = p.pyro4MaxTiltDeg,
        pyro1MaxTiltEverDeg = p.pyro1MaxTiltEverDeg, pyro2MaxTiltEverDeg = p.pyro2MaxTiltEverDeg,
        pyro3MaxTiltEverDeg = p.pyro3MaxTiltEverDeg, pyro4MaxTiltEverDeg = p.pyro4MaxTiltEverDeg,
        pyro1MinHeightM = p.pyro1MinHeightM, pyro2MinHeightM = p.pyro2MinHeightM,
        pyro3MinHeightM = p.pyro3MinHeightM, pyro4MinHeightM = p.pyro4MinHeightM,
        pyro1MinClimbMps = p.pyro1MinClimbMps, pyro2MinClimbMps = p.pyro2MinClimbMps,
        pyro3MinClimbMps = p.pyro3MinClimbMps, pyro4MinClimbMps = p.pyro4MinClimbMps,
        // Delay until switched off comes back as 0 and 0.
        pyro1UntilTiltDeg = until(p.pyro1UntilTiltOn, p.pyro1UntilTiltDeg),
        pyro2UntilTiltDeg = until(p.pyro2UntilTiltOn, p.pyro2UntilTiltDeg),
        pyro3UntilTiltDeg = until(p.pyro3UntilTiltOn, p.pyro3UntilTiltDeg),
        pyro4UntilTiltDeg = until(p.pyro4UntilTiltOn, p.pyro4UntilTiltDeg),
        pyro1UntilMaxDelayS = untilMax(p.pyro1UntilTiltOn, p.pyro1UntilMaxDelayS),
        pyro2UntilMaxDelayS = untilMax(p.pyro2UntilTiltOn, p.pyro2UntilMaxDelayS),
        pyro3UntilMaxDelayS = untilMax(p.pyro3UntilTiltOn, p.pyro3UntilMaxDelayS),
        pyro4UntilMaxDelayS = untilMax(p.pyro4UntilTiltOn, p.pyro4UntilMaxDelayS),
    )
}

/**
 * docs/plans/rockets-and-devices.md, "When a board connects": what is owed and
 * sent, what was sent on this connection, and the board leaving its rocket
 * while attached.  The first-read, late-report and calibration cases are in
 * ProfileAndSyncerTest, the shared ones in RocketSettingsCasesTest.
 */
class RocketSyncTest {

    private class Rig(
        val syncer: ActiveRocketSyncer,
        val session: DeviceSession,
        val fw: FakeFirmware,
        val store: RocketProfileStore,
        val rocket: Rocket,
    ) {
        fun sent(): List<Int> = fw.commandFrames.map { it[0].toInt() }

        /** The settings commands among them. */
        fun config(): List<Int> = sent().filter { it in listOf(12, 13, 14, 22, 31, 26, 65, 66, 33, 64, 67, 79, 81, 88, 34) }
        fun settings(): RocketProfile = store.settingsOf(rocket.id)!!
        val state get() = syncer.syncState.value
        val exchange get() = syncer.exchange.value
    }

    /** boardA in "Atlas", which owns nothing yet. */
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
        store.moveBoard("boardA", rocket.id)
        return Rig(ActiveRocketSyncer(backgroundScope), session, fw, store, rocket)
    }

    /** Attached, its reports in, and the rocket [powered] on, which nothing is sent without. */
    private fun Rig.connect(scope: TestScope, powered: Boolean = true) {
        syncer.attach(session, store)
        scope.advanceTimeBy(1100)
        fw.emitTelemetryJson("""{"st":"READY","fs":${if (powered) 16 else 0}}""")
        scope.runCurrent()
    }

    /** Heard running until its flight computer has had the time to take everything written to it. */
    private fun Rig.takesAll(scope: TestScope) {
        while (session.settingsLink.value.run { taken < writes }) {
            scope.advanceTimeBy(ActiveRocketSyncer.TAKE_MS)
            fw.emitTelemetryJson("""{"st":"READY","fs":16}""")
            scope.runCurrent()
        }
    }

    @Test
    fun owedGroups_areSentAtConnect_andKeptAgainstTheReadback() = runTest {
        val r = rig()
        r.store.edit(r.rocket.id) { it.copy(pidKp = 0.5f, pyro2Enabled = true) }
        assertEquals(setOf(ConfigGroup.PID, ConfigGroup.PYRO), r.store.owedTo("boardA"))

        r.connect(this)

        val set = r.settings()
        assertEquals(0.5f, set.pidKp, "the offline edit wins over the board's 0.08")
        assertTrue(set.pyro2Enabled)
        assertEquals(1920, set.imuRateHz, "every other group is still read")
        assertEquals(listOf(13, 34), r.config(), "exactly the owed groups, in wire order")
        val pid = r.fw.commandFrames.first { it[0].toInt() == 13 }
        assertContentEquals(
            Commands.pidConfig(kp = 0.5f, ki = set.pidKi, kd = set.pidKd, minCmd = set.pidMinCmd, maxCmd = set.pidMaxCmd),
            pid,
        )
        assertEquals(setOf(ConfigGroup.PID, ConfigGroup.PYRO), r.store.owedTo("boardA"), "acknowledged, not taken yet")
        r.takesAll(this)
        assertEquals(emptySet(), r.store.owedTo("boardA"), "sent and confirmed: nothing owed")
        assertEquals(ActiveRocketSyncer.SyncState.Synced, r.state)
        assertEquals(setOf(ConfigGroup.PID, ConfigGroup.PYRO), r.exchange.sent)
        val read = r.exchange.read
        assertTrue(ConfigGroup.IMU_RATE in read, "$read")
        assertFalse(ConfigGroup.PID in read, "$read")
        assertFalse(ConfigGroup.PYRO in read, "$read")
    }

    /**
     * #1775 meets what was edited offline: a pyro config the rocket would
     * refuse (an altitude trigger under 30 m) is not sent at connect, stays
     * owed, and the state says so; the rest goes. (iOS twin.)
     */
    @Test
    fun aQueuedPyroConfigTheRocketWouldRefuse_staysQueuedAndSaysSo() = runTest {
        val r = rig()
        r.store.edit(r.rocket.id) {
            it.copy(pidKp = 0.5f, pyro2Enabled = true, pyro2TriggerMode = 1, pyro2TriggerValue = 10f)
        }

        r.connect(this)
        r.takesAll(this)

        assertEquals(listOf(13), r.config(), "the PID frame only: the pyro config is held back")
        assertEquals(setOf(ConfigGroup.PYRO), r.store.owedTo("boardA"), "still owed")
        assertEquals(10f, r.settings().pyro2TriggerValue, "the edit is kept, not replaced by the board's")
        assertEquals(setOf(ConfigGroup.PID), r.exchange.sent)
        assertEquals(ActiveRocketSyncer.SyncState.Failed(PyroTriggerRule.notSentText(2)), r.state)
    }

    /**
     * A whole-rocket firmware update holds every send while the two computers
     * may disagree (docs/plans/rocket-firmware-bundle.md): the offline edits
     * stay owed, the state says why, and once the update has finished the held
     * edits go out. (iOS twin: testAFirmwareUpdateHoldsOfflineEditsUntilItFinishes.)
     */
    @Test
    fun aFirmwareUpdateHoldsOfflineEditsUntilItFinishes() = runTest {
        val r = rig()
        r.store.edit(r.rocket.id) { it.copy(pidKp = 0.55f) }
        var held = true
        r.syncer.settingsHold = { held }

        r.connect(this)

        assertTrue(r.config().isEmpty(), "nothing is sent while held: ${r.config()}")
        assertEquals(0.55f, r.settings().pidKp, "the edit is kept, not replaced by the board's")
        assertEquals(setOf(ConfigGroup.PID), r.store.owedTo("boardA"), "still owed")
        assertEquals(ActiveRocketSyncer.SyncState.Failed(ActiveRocketSyncer.HELD_TEXT), r.state)

        held = false
        r.syncer.refresh()
        runCurrent()
        assertEquals(listOf(13), r.config(), "the held PID edit goes out")
        r.takesAll(this)
        assertEquals(emptySet(), r.store.owedTo("boardA"))
        assertEquals(ActiveRocketSyncer.SyncState.Synced, r.state)
    }

    /**
     * Send All did nothing while held.  It sends nothing then now, either, but
     * what the person asked for is not lost: every group is owed, and goes out
     * when the hold ends.
     */
    @Test
    fun sendAllDuringAHold_goesOutWhenItEnds() = runTest {
        val r = rig()
        var held = true
        r.syncer.settingsHold = { held }
        r.connect(this)

        r.syncer.sendAllSettings()
        advanceTimeBy(5_000)
        runCurrent()
        assertTrue(r.config().isEmpty(), "Send All sends nothing while held: ${r.config()}")
        assertEquals(ActiveRocketSyncer.SyncState.Failed(ActiveRocketSyncer.HELD_TEXT), r.state)

        held = false
        r.syncer.refresh()
        runCurrent()
        assertEquals(listOf(12, 13, 14, 22, 31, 26, 65, 66, 33, 64, 67, 79, 81, 88, 34), r.config())
        r.takesAll(this)
        assertEquals(ActiveRocketSyncer.SyncState.Synced, r.state)
    }

    /**
     * The syncer asks whether its own board is held: being told that some
     * update ended (it was told which board's) is not a reason to send.
     */
    @Test
    fun aRefreshWhileTheBoardIsStillHeld_sendsNothing() = runTest {
        val r = rig()
        r.store.edit(r.rocket.id) { it.copy(pidKp = 0.55f) }
        val asked = mutableSetOf<DeviceSession>()
        r.syncer.settingsHold = { asked += it; true }
        r.connect(this)
        r.syncer.refresh()
        runCurrent()
        assertEquals(setOf(ConfigGroup.PID), r.store.owedTo("boardA"))
        assertTrue(r.sent().none { it == 13 }, "${r.sent()}")
        assertEquals(setOf(r.session), asked)
    }

    /** With the flight computer off nothing is sent; what is owed keeps the rocket's value, the rest shows the board's. */
    @Test
    fun whatTheBoardIsOwed_isNotRead() = runTest {
        val r = rig()
        r.store.edit(r.rocket.id) { it.copy(pidKp = 0.5f, pyro2Enabled = true, imuOrientSetting = 5) }
        r.store.delivered("boardA", setOf(ConfigGroup.IMU_ORIENT))
        r.connect(this, powered = false)
        r.fw.emitTelemetryJson("""{"type":"imu_orient","name":"+X","mode":1,"set":255}""")
        runCurrent()

        assertTrue(r.config().isEmpty(), "${r.config()}")
        assertEquals(0.5f, r.settings().pidKp)
        assertTrue(r.settings().pyro2Enabled)
        assertEquals(1920, r.settings().imuRateHz, "the rest is still read")
        assertEquals(
            setOf(ConfigGroup.PID, ConfigGroup.PYRO, ConfigGroup.IMU_ORIENT), r.store.ownedBy(r.rocket.id),
            "but nobody vouches for it with the flight computer off",
        )
        assertEquals(5, r.settings().imuOrientSetting, "nor for another value of a group the rocket owns")
        assertEquals(
            ActiveRocketSyncer.SyncState.WaitingForPower(setOf(ConfigGroup.PID, ConfigGroup.PYRO)), r.state,
        )
    }

    /**
     * The board's later reports of what was just sent — the orientation
     * frame, the camera from the flight computer, the #915 report groups —
     * carry its OLD values; for the rest of the connection they do not come
     * back.
     */
    @Test
    fun groupsSentOnThisConnection_surviveTheLateReports() = runTest {
        val r = rig()
        r.fw.configPyroJson =
            """{"type":"config_pyro","p1e":true,"p1m":0,"p1v":1.0,"p2e":false,"p2m":1,""" +
                """"p2v":100.0,"p3e":false,"p3m":0,"p3v":0.0,"p4e":false,"p4m":0,"p4v":0.0,""" +
                """"src":"fc","fnv":true,"camt":2,"camsrc":"oc"}"""
        r.store.edit(r.rocket.id) {
            it.copy(imuOrientSetting = 5, cameraType = 1, servoBias2 = 33)
        }

        r.connect(this)
        val cfg = assertNotNull(r.session.rocketConfig.value)
        assertNull(cfg.imuOrientSetting, "the orientation is still to be reported")
        assertNull(cfg.servoExtras, "and the servo report")
        assertEquals(listOf(12, 33, 64), r.config())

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
                """"gcd":0,"gtm":0,"gte":0.0,"gtn":0.0,"gta":0.0,"gkp":0.00,"gkd":0.00,"glw":0,"gen":false}""",
        )
        r.fw.emitTelemetryJson("""{"type":"config_roll","n":0,"wp":[]}""")
        runCurrent()

        val set = r.settings()
        assertEquals(5, set.imuOrientSetting, "orientation: what was sent stands")
        assertEquals(1, set.cameraType, "camera: what was sent stands")
        assertEquals(33, set.servoBias2, "servo: what was sent stands")
        assertEquals(3.0f, set.pnNavGain, "a group not sent is still taken from the report")
        assertEquals(listOf(12, 33, 64), r.config(), "and nothing is sent again")
        val read = r.exchange.read
        for (g in listOf(ConfigGroup.IMU_ORIENT, ConfigGroup.CAMERA, ConfigGroup.SERVO)) {
            assertFalse(g in read, "$read")
        }
        assertTrue(ConfigGroup.FLIGHT_STABILIZATION in read, "$read")
    }

    /** A live edit is a group sent on this connection too: the late orientation report does not undo it. */
    @Test
    fun aLiveEdit_beatsTheLateOrientationReport() = runTest {
        val r = rig()
        r.connect(this)
        assertNull(r.session.rocketConfig.value?.imuOrientSetting, "the orientation is still to be reported")
        r.store.edit(r.rocket.id) { it.copy(imuOrientSetting = 7) }
        runCurrent()
        assertTrue(64 in r.sent())

        r.fw.emitTelemetryJson("""{"type":"imu_orient","name":"+X","mode":1,"set":255}""")
        runCurrent()
        assertEquals(7, r.settings().imuOrientSetting)
    }

    /**
     * Moved while attached into a rocket that owns nothing: the board is read
     * — and for a group sent on this connection, "read" is what the board
     * holds now, not the readback from before the send.
     */
    @Test
    fun aMoveIntoANewRocket_carriesWhatWasSentOnThisConnection() = runTest {
        val r = rig()
        r.connect(this)
        r.store.edit(r.rocket.id) { it.copy(pidKp = 0.5f) }
        runCurrent()
        r.takesAll(this)
        assertEquals(listOf(13), r.config())

        val fresh = r.store.addRocket("Fresh")
        r.store.moveBoard("boardA", fresh.id)
        runCurrent()

        val moved = assertNotNull(r.store.settingsOf(fresh.id))
        assertEquals(fresh.id, r.syncer.matchedRocketId.value)
        assertEquals(fresh.id, r.store.activeId.value)
        assertEquals(0.5f, moved.pidKp, "what the board holds now, not the connect-time 0.08")
        assertEquals(1920, moved.imuRateHz, "the rest is read from the board")
        assertTrue(r.store.ownedBy(fresh.id).containsAll(setOf(ConfigGroup.PID, ConfigGroup.IMU_RATE)))
        assertIs<ActiveRocketSyncer.SyncState.Synced>(r.state)
        assertEquals("Read this board's settings into Fresh", r.exchange.readText("Fresh"))
        assertTrue(r.exchange.sent.isEmpty(), "a new rocket is read into, nothing sent")
        assertEquals(listOf(13), r.config())
    }

    /** Taken out of its rocket while connected: the board waits for one, and nothing is sent. */
    @Test
    fun removingTheAttachedBoardFromItsRocket_waitsForARocket() = runTest {
        val r = rig()
        r.connect(this)
        assertEquals(r.rocket.id, r.syncer.matchedRocketId.value)

        r.store.unassignBoard("boardA")
        runCurrent()

        assertEquals(ActiveRocketSyncer.SyncState.NeedsRocket(), r.state)
        assertNull(r.syncer.matchedRocketId.value)
        assertNull(r.store.activeId.value, "no rocket's recovery numbers, checklist or pyro are this board's")
        val before = r.fw.commandFrames.size
        r.store.edit(r.rocket.id) { it.copy(pidKp = 0.5f) }
        r.syncer.sendAllSettings()
        runCurrent()
        assertEquals(before, r.fw.commandFrames.size)
    }

    /** An edit of another rocket is that one's boards' business: this board is owed it only once it moves there. */
    @Test
    fun anEditInAnotherRocket_isNotSentToTheBoardFlyingElsewhere() = runTest {
        val r = rig()
        val other = r.store.addRocket("Other")
        r.store.edit(other.id) { it.copy(pidKp = 0.9f) }

        r.connect(this)

        assertTrue(13 !in r.sent(), "the board flies Atlas: Other's edit is not sent")
        assertEquals(emptySet(), r.store.owedTo("boardA"))
        assertEquals(setOf(ConfigGroup.PID), r.store.ownedBy(other.id), "still set there")
        assertEquals(r.rocket.id, r.store.activeId.value)

        r.store.moveBoard("boardA", other.id)
        runCurrent()
        assertEquals(listOf(13), r.config())
    }

    @Test
    fun anOwedAntennaOffset_isSent_andTheLateReportIsNotReadOverIt() = runTest {
        val r = rig()
        r.fw.configJson = FakeFirmware.DEFAULT_CONFIG_JSON.removeSuffix("}") +
            ""","antk":1,"antx":10,"anty":20,"antz":30,"antsrc":"oc"}"""
        r.store.edit(r.rocket.id) { it.withAntennaOffset(AntennaOffset(true, 50, 60, 70)) }

        r.connect(this)
        r.fw.emitTelemetryJson(
            FakeFirmware.DEFAULT_CONFIG_JSON.removeSuffix("}") +
                ""","antk":1,"antx":10,"anty":20,"antz":30,"antsrc":"fc"}""",
        )
        runCurrent()

        assertTrue(81 in r.sent())
        assertEquals(AntennaOffset(true, 50, 60, 70), r.settings().antennaOffset)
        assertFalse(ConfigGroup.ANTENNA_OFFSET in r.exchange.read)
    }
}
