package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonArray
import kotlinx.serialization.json.JsonElement
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.jsonObject
import org.junit.jupiter.api.Test
import org.junit.jupiter.api.io.TempDir
import java.io.File
import java.util.UUID
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * An older build's store, one settings record per board in each rocket, becomes
 * one settings set per rocket (docs/plans/rockets-and-devices.md, "Stores from
 * an older build"): what the shared cases (RocketSettingsCasesTest) leave out
 * of it.
 */
class OlderStoreTest {

    @TempDir
    lateinit var directory: File

    private class Prefs : ActiveProfileStorage {
        var active: String? = null
        var olderActive: String? = null
        var rocketOfBoard: Map<String, UUID> = emptyMap()
        var corruptMap: String? = null
        var migrated = true

        override fun loadActiveId(): String? = active
        override fun saveActiveId(id: String?) { active = id }
        override fun loadOlderActiveId(): String? = olderActive
        override fun loadRocketOfBoardJson(): String =
            corruptMap ?: JsonObject(rocketOfBoard.mapValues { jsonOf(it.value) }).toString()
        override fun loadRocketsMigrated(): Boolean = migrated
        override fun saveRocketsMigrated(done: Boolean) { migrated = done }
    }

    private val prefs = Prefs()

    // ── What the older build left ────────────────────────────────────────

    /** This build starts.  [families]: what My Devices says of the boards. */
    private fun load(vararg families: Pair<String, BoardFamily>) =
        RocketProfileStore(directory, prefs, family = { families.toMap()[it] })

    private fun file(folder: String, id: UUID) = directory.resolve(folder).resolve("${id.toString().uppercase()}.json")

    private fun write(folder: String, id: UUID, text: String) =
        file(folder, id).apply { parentFile.mkdirs() }.writeText(text)

    private fun rocket(name: String, mutate: (Rocket) -> Rocket = { it }): UUID {
        val rocket = mutate(Rocket.makeDefault(name, 0L))
        write("rockets", rocket.id, RocketCodec.encode(rocket))
        return rocket.id
    }

    /**
     * One of its records: the settings of [board] in [rocket], or without a
     * board the rocket's starting settings.  Times are seconds; no [readAt]:
     * the board was never read.
     */
    private fun record(
        rocket: UUID?,
        board: String? = null,
        readAt: Int? = null,
        updatedAt: Int = 0,
        queue: Set<ConfigGroup> = emptySet(),
        id: UUID = UUID.randomUUID(),
        cals: Map<String, JsonElement> = emptyMap(),
        values: (RocketProfile) -> RocketProfile = { it },
    ): UUID {
        val settings = values(RocketProfile.makeDefault("Record", 0L)).copy(id = id, updatedAtMs = updatedAt * 1000L)
        val fields = Json.parseToJsonElement(RocketProfileCodec.encode(settings)).jsonObject - "ownedGroups" +
            listOfNotNull(
                rocket?.let { "rocketId" to jsonOf(it) },
                board?.let { "lastUsedUnitID" to JsonPrimitive(it) },
                readAt?.let { "boardReadAt" to appleDate(it * 1000L) },
                "pendingGroups" to JsonArray(queue.map { JsonPrimitive(it.storedName) }),
            )
        write("rocket_profiles", id, JsonObject(fields + cals).toString())
        return id
    }

    private fun mag(board: String, at: Int, x: Int = at) = "magCal" to JsonObject(
        mapOf(
            "offsetX" to JsonPrimitive(x), "offsetY" to JsonPrimitive(0), "offsetZ" to JsonPrimitive(0),
            "calibratedOnUnitID" to JsonPrimitive(board), "calibratedAt" to appleDate(at * 1000L),
        ),
    )

    private fun sensor(board: String, at: Int, x: Int = at) = "sensorCal" to JsonObject(
        mapOf(
            "gyroX" to JsonPrimitive(x), "gyroY" to JsonPrimitive(0), "gyroZ" to JsonPrimitive(0),
            "calibratedOnUnitID" to JsonPrimitive(board), "calibratedAt" to appleDate(at * 1000L),
        ),
    )

    private fun files() = directory.walk().filter { it.isFile }
        .associate { it.relativeTo(directory).path to (it.lastModified() to it.readText()) }

    /** The records an older build would still find. */
    private fun records() =
        directory.resolve("rocket_profiles").listFiles { f -> f.isFile }.orEmpty().map { it.name }.toSet()

    // ── Which settings become the rocket's ───────────────────────────────

    /** THIRD and FOURTH were put in their rockets and have no record: nobody knows what they hold. */
    @Test
    fun aBoardStays_whenWhatItReportsIsTheRockets_orThereIsNothingToSendIt() {
        val atlas = rocket("Atlas")
        val bravo = rocket("Bravo")
        record(atlas, BOARD, readAt = 200) { it.copy(pidKp = 0.12341f) }
        record(atlas, OTHER, readAt = 100) { it.copy(pidKp = 0.1234f) }
        prefs.rocketOfBoard = mapOf(BOARD to atlas, OTHER to atlas, THIRD to atlas, FOURTH to bravo)

        val store = load()
        assertEquals(0.12341f, store.settingsOf(atlas)?.pidKp)
        assertEquals(setOf(ConfigGroup.PID), store.ownedBy(atlas))
        assertEquals(listOf(BOARD, OTHER), store.boardsIn(atlas))
        assertEquals(emptySet(), store.owedTo(BOARD) + store.owedTo(OTHER))

        assertNull(store.rocketOfBoard(THIRD))
        assertEquals(atlas, store.lastRocketOf(THIRD)?.id)
        assertEquals(UnassignReason.DIFFERED, store.unassignReason(THIRD))

        assertEquals(bravo, store.rocketOfBoard(FOURTH)?.id)
        assertEquals(emptySet(), store.owedTo(FOURTH))
    }

    /**
     * Each older than the ones after it, and each gone in turn: the boards in
     * the rocket, then its starting settings (the last updated, if it has two),
     * then the boards that have moved on; of either, the ones that were read
     * before the ones that never were.
     */
    @Test
    fun theRecordsOfARocket_countInThisOrder() {
        val kinds = listOf<(UUID, Int) -> Unit>(
            { r, i -> record(r, BOARD, readAt = i) { it.copy(pidKp = 1f) } },
            { r, i -> record(r, OTHER, updatedAt = i, queue = setOf(ConfigGroup.PID)) { it.copy(pidKp = 2f) } },
            { r, i ->
                val ids = List(2) { UUID.randomUUID() }.sortedBy { it.toString() }
                record(r, updatedAt = i, id = ids[1]) { it.copy(pidKp = 3f) }
                record(r, updatedAt = i - 1, id = ids[0]) { it.copy(pidKp = 6f) }
            },
            { r, i -> record(r, THIRD, readAt = i) { it.copy(pidKp = 4f) } },
            { r, i -> record(r, FOURTH, updatedAt = i, queue = setOf(ConfigGroup.PID)) { it.copy(pidKp = 5f) } },
        )
        for (first in kinds.indices) {
            val atlas = rocket("Atlas")
            for (i in first until kinds.size) kinds[i](atlas, i)
            prefs.rocketOfBoard = mapOf(BOARD to atlas, OTHER to atlas)
            assertEquals(first + 1f, load().settingsOf(atlas)?.pidKp)
            directory.resolve("boards.json").delete()
        }
    }

    /** What was set for a board to come counts only where it is not the default. */
    @Test
    fun startingSettings_leaveTheirDefaultsToTheBoardsThatMovedOn() {
        val atlas = rocket("Atlas")
        record(atlas) { it.copy(pidKp = 0.7f) }
        record(atlas, OTHER, readAt = 900) { it.copy(pidKp = 0.9f, cameraType = 1) }

        val store = load()
        assertEquals(0.7f, store.settingsOf(atlas)?.pidKp)
        assertEquals(1, store.settingsOf(atlas)?.cameraType)
        assertEquals(setOf(ConfigGroup.PID, ConfigGroup.CAMERA), store.ownedBy(atlas))
    }

    /**
     * The rocket gets a default from the board last seen, and does not own it:
     * not for the other one's edit either, which was of another value.  That
     * board holds something else, so it leaves, though nothing is owned.
     */
    @Test
    fun aBoardThatDiffersOnlyInWhatNobodyOwns_leavesToo() {
        val atlas = rocket("Atlas")
        record(atlas, BOARD, readAt = 200)
        record(atlas, OTHER, readAt = 100, updatedAt = 150, queue = setOf(ConfigGroup.PID)) { it.copy(pidKp = 0.2f) }
        prefs.rocketOfBoard = mapOf(BOARD to atlas, OTHER to atlas)

        val store = load()
        assertEquals(FACTORY.pidKp, store.settingsOf(atlas)?.pidKp)
        assertEquals(emptySet(), store.ownedBy(atlas))
        assertEquals(listOf(BOARD), store.boardsIn(atlas))
        assertEquals(emptySet(), store.owedTo(BOARD))
        assertEquals(UnassignReason.DIFFERED, store.unassignReason(OTHER))
    }

    /** Every copy of a roll profile has waypoint ids of its own: they are no difference. */
    @Test
    fun boardsWithTheSameRollProfile_bothStay_whateverItsWaypointIds() {
        val atlas = rocket("Atlas")
        for (board in listOf(BOARD, OTHER)) {
            record(atlas, board, readAt = 100) {
                it.copy(rollWaypoints = listOf(ProfileRollWaypoint(timeSeconds = 1f, angleDeg = 90f)))
            }
        }
        prefs.rocketOfBoard = mapOf(BOARD to atlas, OTHER to atlas)

        val store = load()
        assertEquals(listOf(BOARD, OTHER), store.boardsIn(atlas))
        assertEquals(setOf(ConfigGroup.ROLL_PROFILE), store.ownedBy(atlas))
        assertEquals(emptySet(), store.owedTo(BOARD) + store.owedTo(OTHER))
    }

    /** Renaming a rocket saved all its records again, so of a board that was read `updatedAt` says nothing. */
    @Test
    fun theBoardLastSeen_setsTheRocket_andTheOtherLeavesIt_alsoAfterARename() {
        val atlas = rocket("Atlas")
        record(atlas, BOARD, readAt = 100, updatedAt = 900) { it.copy(pidKp = 0.2f) }
        record(atlas, OTHER, readAt = 200, updatedAt = 200) { it.copy(pidKp = 0.3f) }
        prefs.rocketOfBoard = mapOf(BOARD to atlas, OTHER to atlas)

        val store = load()
        assertEquals(0.3f, store.settingsOf(atlas)?.pidKp)
        assertEquals(listOf(OTHER), store.boardsIn(atlas))
        assertNull(store.rocketOfBoard(BOARD))
        assertEquals(atlas, store.lastRocketOf(BOARD)?.id)
        assertEquals(UnassignReason.DIFFERED, store.unassignReason(BOARD))
        assertNull(store.unassignReason(OTHER))

        val restarted = load()
        assertEquals(store.boards.value, restarted.boards.value)
        assertNull(restarted.unassignReason(BOARD), "said until the app is closed")
    }

    /** With an edit waiting for its board, `updatedAt` is when that was made. */
    @Test
    fun anEditWaitingForItsBoard_countsFromWhenItWasMade() {
        val atlas = rocket("Atlas")
        record(atlas, BOARD, readAt = 100, updatedAt = 900, queue = setOf(ConfigGroup.PID)) { it.copy(pidKp = 0.2f) }
        record(atlas, OTHER, readAt = 200) { it.copy(pidKp = 0.3f) }
        prefs.rocketOfBoard = mapOf(BOARD to atlas, OTHER to atlas)

        val store = load()
        assertEquals(0.2f, store.settingsOf(atlas)?.pidKp)
        assertEquals(listOf(BOARD), store.boardsIn(atlas))
        assertEquals(setOf(ConfigGroup.PID), store.owedTo(BOARD))
        assertEquals(UnassignReason.DIFFERED, store.unassignReason(OTHER))
    }

    @Test
    fun ofTwoSeenAtTheSameTime_theSmallestIdSetsTheRocket() {
        for (boards in listOf(listOf(BOARD, OTHER), listOf(OTHER, BOARD))) {
            val atlas = rocket("Atlas")
            val ids = List(2) { UUID.randomUUID() }.sortedBy { it.toString() }
            record(atlas, boards[0], readAt = 100, id = ids[0]) { it.copy(pidKp = 0.2f) }
            record(atlas, boards[1], readAt = 100, id = ids[1]) { it.copy(pidKp = 0.3f) }
            prefs.rocketOfBoard = mapOf(BOARD to atlas, OTHER to atlas)
            val store = load()
            assertEquals(0.2f, store.settingsOf(atlas)?.pidKp)
            assertEquals(listOf(boards[0]), store.boardsIn(atlas))
            directory.resolve("boards.json").delete()
        }
    }

    /** The settings of a board that flies elsewhere now count only for what no board here has a value for. */
    @Test
    fun aBoardThatHasMovedOn_comesLast() {
        val atlas = rocket("Atlas")
        val bravo = rocket("Bravo")
        record(atlas, OTHER, readAt = 900) { it.copy(pidKp = 0.9f, cameraType = 1, imuRateHz = 960) }
        record(atlas, BOARD, readAt = 100) { it.copy(imuRateHz = 3840) }
        prefs.rocketOfBoard = mapOf(BOARD to atlas, OTHER to bravo)

        val store = load(BOARD to BoardFamily.BEETLE, OTHER to BoardFamily.MANTIS)
        assertEquals(3840, store.settingsOf(atlas)?.imuRateHz, "the board in it")
        assertEquals(0.9f, store.settingsOf(atlas)?.pidKp, "a Beetle has no fins: nobody else says")
        assertEquals(1, store.settingsOf(atlas)?.cameraType)
        assertEquals(setOf(ConfigGroup.IMU_RATE, ConfigGroup.PID, ConfigGroup.CAMERA), store.ownedBy(atlas))
        assertEquals(listOf(BOARD), store.boardsIn(atlas))
        assertEquals(emptySet(), store.owedTo(BOARD), "it is not sent what it does not have")
        assertEquals(listOf(OTHER), store.boardsIn(bravo), "no record there, and nothing to send it")
    }

    /** Known to be Beetles, two boards that differ in their fins agree.  Not known, they do not. */
    @Test
    fun aBoardOfUnknownFamily_hasEveryGroup() {
        val known = rocket("Known")
        val unknown = rocket("Unknown")
        for ((rocket, boards) in listOf(known to listOf(BOARD, OTHER), unknown to listOf(THIRD, FOURTH))) {
            record(rocket, boards[0], readAt = 100) { it.copy(pidKp = 0.2f, imuRateHz = 960) }
            record(rocket, boards[1], readAt = 200) { it.copy(pidKp = 0.3f, imuRateHz = 960) }
        }
        prefs.rocketOfBoard = mapOf(BOARD to known, OTHER to known, THIRD to unknown, FOURTH to unknown)

        val store = load(BOARD to BoardFamily.BEETLE, OTHER to BoardFamily.BEETLE)
        assertEquals(listOf(BOARD, OTHER), store.boardsIn(known))
        assertEquals(setOf(ConfigGroup.IMU_RATE), store.ownedBy(known))
        assertEquals(FACTORY.pidKp, store.settingsOf(known)?.pidKp, "a Beetle's gain is nobody's")
        assertEquals(listOf(FOURTH), store.boardsIn(unknown))
        assertEquals(setOf(ConfigGroup.PID, ConfigGroup.IMU_RATE), store.ownedBy(unknown))
        assertEquals(0.3f, store.settingsOf(unknown)?.pidKp)
    }

    // ── What the older build had not sent yet ────────────────────────────

    /**
     * Somebody set it back to the default, and the board has not heard.  Four
     * pyro channels off are the default whatever their triggers say.
     */
    @Test
    fun aFactoryDefaultWaitingForItsBoard_isOwned_andOneThatIsNotWaitingIsNot() {
        val atlas = rocket("Atlas")
        val bravo = rocket("Bravo")
        val waiting = setOf(ConfigGroup.IMU_RATE, ConfigGroup.PYRO)
        for ((rocket, board) in listOf(atlas to BOARD, bravo to OTHER)) {
            val queue = if (rocket == atlas) waiting else emptySet()
            record(rocket, board, readAt = 100, queue = queue) { it.copy(pyro1TriggerValue = 5f) }
        }
        prefs.rocketOfBoard = mapOf(BOARD to atlas, OTHER to bravo)

        val store = load()
        assertEquals(waiting, store.ownedBy(atlas))
        assertEquals(waiting, store.owedTo(BOARD))
        assertEquals(emptySet(), store.ownedBy(bravo))
        assertEquals(5f, store.settingsOf(bravo)?.pyro1TriggerValue, "shown as not set yet")
        assertEquals(listOf(BOARD, OTHER), store.boardsIn(atlas) + store.boardsIn(bravo))
    }

    /** The older build sent the rest and kept nothing waiting.  Owed, it is said why the board does not have it. */
    @Test
    fun aPyroConfigTheBoardWouldRefuse_staysOwed() {
        val atlas = rocket("Atlas")
        record(atlas, BOARD, readAt = 100) {
            it.copy(
                pidKp = 0.2f, pyro1Enabled = true, pyro1TriggerMode = PyroTriggerRule.MODE_ALTITUDE_ON_DESCENT,
                pyro1TriggerValue = PyroTriggerRule.MIN_ALTITUDE_M - 1f,
            )
        }
        prefs.rocketOfBoard = mapOf(BOARD to atlas)

        val store = load()
        assertEquals(setOf(ConfigGroup.PID, ConfigGroup.PYRO), store.ownedBy(atlas))
        assertEquals(setOf(ConfigGroup.PYRO), store.owedTo(BOARD))
    }

    /** Also where a Mantis that flew here before has the same value for it. */
    @Test
    fun whatWaitedForABeetle_thatItDoesNotHave_isNobodys() {
        val atlas = rocket("Atlas")
        record(atlas, BOARD, readAt = 100, queue = setOf(ConfigGroup.PID, ConfigGroup.IMU_RATE))
        record(atlas, OTHER, readAt = 50)
        prefs.rocketOfBoard = mapOf(BOARD to atlas)

        val store = load(BOARD to BoardFamily.BEETLE, OTHER to BoardFamily.MANTIS)
        assertEquals(setOf(ConfigGroup.IMU_RATE), store.ownedBy(atlas))
        assertEquals(setOf(ConfigGroup.IMU_RATE), store.owedTo(BOARD))
    }

    /** What was set for a board that has not connected since is in its queue; the rest of its record nobody set. */
    @Test
    fun ofANeverReadRecord_onlyWhatWaitsForItsBoardCounts() {
        val atlas = rocket("Atlas")
        record(atlas, BOARD, queue = setOf(ConfigGroup.PID, ConfigGroup.CAMERA, ConfigGroup.PYRO)) {
            it.copy(pidKp = 0.2f, imuRateHz = 960)
        }
        prefs.rocketOfBoard = mapOf(BOARD to atlas)

        val store = load()
        assertEquals(0.2f, store.settingsOf(atlas)?.pidKp)
        assertEquals(FACTORY.imuRateHz, store.settingsOf(atlas)?.imuRateHz)
        assertEquals(setOf(ConfigGroup.PID), store.ownedBy(atlas), "the queue's factory defaults are nobody's choice")
        assertEquals(listOf(BOARD), store.boardsIn(atlas))
        assertEquals(setOf(ConfigGroup.PID), store.owedTo(BOARD))
    }

    @Test
    fun aNeverReadFactoryDefault_neverSuppliesAValue() {
        val atlas = rocket("Atlas")
        record(atlas, BOARD, updatedAt = 900, queue = ConfigGroup.entries.toSet()) { it.copy(pidKp = 0.2f) }
        record(atlas) { it.copy(pidKp = 0.7f, cameraType = 1) }  // the starting settings
        prefs.rocketOfBoard = mapOf(BOARD to atlas)

        val store = load()
        assertEquals(0.2f, store.settingsOf(atlas)?.pidKp, "the board's record comes first")
        assertEquals(1, store.settingsOf(atlas)?.cameraType, "but its camera is only the default")
        assertEquals(setOf(ConfigGroup.PID, ConfigGroup.CAMERA), store.ownedBy(atlas))
        assertNull(store.rocketOfBoard(BOARD), "another camera waited for it")
        assertEquals(UnassignReason.DIFFERED, store.unassignReason(BOARD))
    }

    /** Else it would be sent a setting that did not wait for it. */
    @Test
    fun aNeverReadBoard_stays_onlyWhenAllTheRocketOwnsWaitedForIt() {
        for ((queue, stays) in listOf(
            setOf(ConfigGroup.PID) to false,
            setOf(ConfigGroup.PID, ConfigGroup.CAMERA, ConfigGroup.IMU_RATE) to true,
        )) {
            val atlas = rocket("Atlas")
            for (board in listOf(BOARD, OTHER)) {
                val read = board == BOARD
                record(atlas, board, readAt = if (read) 100 else null, queue = if (read) emptySet() else queue) {
                    it.copy(pidKp = 0.2f, cameraType = 1)
                }
            }
            prefs.rocketOfBoard = mapOf(BOARD to atlas, OTHER to atlas)

            val store = load()
            val owned = setOf(ConfigGroup.PID, ConfigGroup.CAMERA)
            assertEquals(owned, store.ownedBy(atlas))
            assertEquals(if (stays) atlas else null, store.rocketOfBoard(OTHER)?.id, "$queue")
            assertEquals(if (stays) owned else emptySet(), store.owedTo(OTHER), "$queue")
            assertEquals(atlas, store.rocketOfBoard(BOARD)?.id)
            directory.resolve("boards.json").delete()
        }
    }

    // ── A board that was forgotten ───────────────────────────────────────

    /** This build starts.  My Devices has a record of [boards] only. */
    private fun loadWith(vararg boards: String) =
        RocketProfileStore(directory, prefs, isForgotten = { it !in boards })

    /**
     * Forget in an older build left the board in its rocket, where no screen
     * lists it now.  It leaves, with that rocket as its last; the rocket keeps
     * the settings it has from it, and nothing waits for it.
     */
    @Test
    fun aForgottenBoard_leavesItsRocket_whichKeepsItsSettings() {
        val atlas = rocket("Atlas")
        val bravo = rocket("Bravo")
        record(atlas, BOARD, readAt = 100) { it.copy(pidKp = 0.2f) }
        record(atlas, OTHER, readAt = 200) { it.copy(pidKp = 0.2f) }
        record(bravo, THIRD, readAt = 100) { it.copy(pyro1Enabled = true) }
        prefs.rocketOfBoard = mapOf(BOARD to atlas, OTHER to atlas, THIRD to bravo)
        for (start in 1..2) {
            val store = loadWith(OTHER)
            assertEquals(listOf(OTHER), store.boardsIn(atlas), "start $start")
            assertEquals(emptyList(), store.boardsIn(bravo), "start $start")
            assertEquals(setOf(ConfigGroup.PID), store.ownedBy(atlas))
            assertEquals(setOf(ConfigGroup.PYRO), store.ownedBy(bravo))
            assertEquals(atlas, store.lastRocketOf(BOARD)?.id)
            assertEquals(bravo, store.lastRocketOf(THIRD)?.id)
            assertNull(store.unassignReason(BOARD), "its settings did not differ")
            store.edit(atlas) { it.copy(pidKp = 0.2f + start / 10f) }
            assertEquals(setOf(ConfigGroup.PID), store.owedTo(OTHER))
            assertEquals(emptySet(), store.owedTo(BOARD))
        }
    }

    /**
     * The rocket goes by the board in use: a forgotten one's settings, a pyro
     * channel that is on included, do not become the rocket's and put the board
     * in use out of it.
     */
    @Test
    fun aForgottenBoardsPyroChannels_doNotPutOutTheBoardInUse() {
        val atlas = rocket("Atlas")
        record(atlas, BOARD, readAt = 900) { it.copy(pyro1Enabled = true, pidKp = 0.9f) }
        record(atlas, OTHER, readAt = 200) { it.copy(pidKp = 0.2f) }
        prefs.rocketOfBoard = mapOf(BOARD to atlas, OTHER to atlas)
        val store = loadWith(OTHER)
        assertEquals(listOf(OTHER), store.boardsIn(atlas))
        assertEquals(0.2f, store.settingsOf(atlas)?.pidKp)
        assertEquals(false, store.settingsOf(atlas)?.pyro1Enabled)
        assertEquals(setOf(ConfigGroup.PID), store.ownedBy(atlas))
        assertNull(store.unassignReason(OTHER))
    }

    /** An older build that is run in between forgets a board of this build's store the same way. */
    @Test
    fun aBoardForgottenByAnOlderBuildSince_leavesItsRocket() {
        val atlas = rocket("Atlas")
        record(atlas, BOARD, readAt = 100) { it.copy(pidKp = 0.2f) }
        prefs.rocketOfBoard = mapOf(BOARD to atlas)
        assertEquals(listOf(BOARD), loadWith(BOARD).boardsIn(atlas))
        val store = loadWith(OTHER)
        assertEquals(emptyList(), store.boardsIn(atlas))
        assertEquals(atlas, store.lastRocketOf(BOARD)?.id)
        assertEquals(0.2f, store.settingsOf(atlas)?.pidKp)
        assertEquals(emptyList(), loadWith(BOARD, OTHER).boardsIn(atlas), "and stays out")
    }

    // ── The rest of the store ────────────────────────────────────────────

    @Test
    fun theRocketsOwnFile_hasTheSayAboutItsNameAndRecovery() {
        val atlas = rocket("Atlas") { it.copy(mainRateFps = 20.0) }
        record(atlas, BOARD, readAt = 100) { it.copy(name = "Old name", mainRateFps = 8.0) }
        for (store in listOf(load(), load())) {
            assertEquals("Atlas", store.settingsOf(atlas)?.name)
            assertEquals(20.0, store.settingsOf(atlas)?.mainRateFps)
        }
    }

    /**
     * Whichever record they were in: copying settings copied them into other
     * boards'.  The magnetometer's was made in the rocket of that record.
     */
    @Test
    fun aBoardGetsItsNewestCalibrations_whicheverRecordTheyWereIn() {
        val atlas = rocket("Atlas")
        val bravo = rocket("Bravo")
        record(atlas, BOARD, readAt = 900, cals = mapOf(mag(BOARD, at = 10), sensor(BOARD, at = 40)))
        record(bravo, BOARD, readAt = 100, cals = mapOf(mag(BOARD, at = 20), sensor(OTHER, at = 5)))
        record(bravo, OTHER, readAt = 100, cals = mapOf(mag(BOARD, at = 30), sensor(BOARD, at = 35)))
        record(bravo, cals = mapOf(mag(THIRD, at = 1), sensor("", at = 99)))
        record(bravo, FOURTH, readAt = 100)
        prefs.rocketOfBoard = mapOf(BOARD to atlas, OTHER to bravo)

        for (store in listOf(load(), load())) {
            assertEquals(30, store.calibrationsOf(BOARD).mag?.offsetX)
            assertEquals(bravo, store.calibrationsOf(BOARD).mag?.rocketId, "not the one it is in now")
            assertEquals(40, store.calibrationsOf(BOARD).sensor?.gyroX)
            assertNull(store.calibrationsOf(OTHER).mag, "not its own")
            assertEquals(5, store.calibrationsOf(OTHER).sensor?.gyroX)
            assertEquals(1, store.calibrationsOf(THIRD).mag?.offsetX, "in no rocket, and kept")
            assertEquals(bravo, store.calibrationsOf(THIRD).mag?.rocketId)
            assertNull(store.rocketOfBoard(THIRD))
            assertEquals(setOf(BOARD, OTHER, THIRD, FOURTH), store.boards.value.keys, "every board it knew")
        }
    }

    @Test
    fun aCalibrationAnOlderBuildAddsLater_replacesOnlyAnOlderOne() {
        val atlas = rocket("Atlas")
        load().apply {
            saveMagCal(BOARD, MagCalData(50, 0, 0, 0f, 0f, BOARD, calibratedAtMs = 50_000))
            saveSensorCal(BOARD, SensorCalData(50, 0, 0, 0f, 0f, 0f, BOARD, calibratedAtMs = 50_000))
        }
        for ((magAt, sensorAt) in listOf(45 to 60, 70 to 55)) {
            record(atlas, BOARD, readAt = 100, cals = mapOf(mag(BOARD, at = magAt), sensor(BOARD, at = sensorAt)))
            val store = load()
            assertEquals(maxOf(50, magAt), store.calibrationsOf(BOARD).mag?.offsetX)
            assertEquals(60, store.calibrationsOf(BOARD).sensor?.gyroX)
        }
    }

    @Test
    fun theOldActiveRecordsRocket_isTheActiveOne() {
        val atlas = rocket("Atlas")
        rocket("Another")
        prefs.olderActive = record(atlas, BOARD, readAt = 100).toString().uppercase()
        assertEquals(atlas, load().activeId.value)
        assertEquals(atlas, load().activeId.value, "the record is put away by now")
    }

    // ── The files ────────────────────────────────────────────────────────

    @Test
    fun recordsFromBeforeRockets_becomeOneRocketEach_andTheOldFilesAreMovedAsideOnce() {
        prefs.migrated = false
        val atlas = record(null, BOARD, updatedAt = 100, cals = mapOf(mag(BOARD, at = 7))) {
            it.copy(name = "Atlas", notes = "Atlas's notes", drogueRateFps = 100.0, cameraType = 1)
        }
        val spare = record(null, updatedAt = 50) { it.copy(name = "Spare") }
        prefs.olderActive = atlas.toString().uppercase()
        val old = records().associateWith { directory.resolve("rocket_profiles/$it").readText() }

        val store = load()
        assertEquals(listOf(atlas, spare), store.rockets.value.map { it.id })
        assertEquals("Atlas's notes", store.rocket(atlas)?.notes)
        assertEquals(100.0, store.rocket(atlas)?.drogueRateFps)
        assertEquals(atlas, store.rocketOfBoard(BOARD)?.id)
        assertEquals(setOf(ConfigGroup.CAMERA), store.ownedBy(atlas))
        assertEquals(1, store.settingsOf(atlas)!!.cameraType)
        assertEquals(emptySet(), store.owedTo(BOARD))
        assertEquals(7, store.calibrationsOf(BOARD).mag?.offsetX)
        assertEquals(emptySet(), store.ownedBy(spare))
        assertEquals(atlas, store.activeId.value)
        assertTrue(prefs.migrated)
        assertEquals(emptySet(), records())
        for ((name, text) in old) {
            assertEquals(text, directory.resolve("rocket_profiles/Before 2026-12-22/$name").readText(), "as it was")
        }
        assertEquals(
            listOf(atlas, spare).flatMap { id ->
                listOf("rockets", "rocket_settings", "rocket_profiles/Before 2026-12-22")
                    .map { file(it, id).relativeTo(directory).path }
            }.toSet() + "boards.json",
            files().keys,
        )

        val before = files()
        val again = load()
        assertEquals(before, files())
        assertEquals(store.boards.value, again.boards.value)
        assertEquals(store.profiles.value.toSet(), again.profiles.value.toSet())
        assertEquals(atlas, again.activeId.value)
    }

    /** Two profiles named the same board: the one last updated has it, unless the map says where it flies. */
    @Test
    fun ofRecordsFromBeforeRockets_theLastUpdatedHasTheBoard_unlessTheMapSaysOtherwise() {
        prefs.migrated = false
        val first = record(null, BOARD, updatedAt = 100) { it.copy(name = "First") }
        val second = record(null, BOARD, updatedAt = 200) { it.copy(name = "Second") }
        assertEquals(second, load().rocketOfBoard(BOARD)?.id)

        for (name in listOf("rockets", "rocket_settings", "rocket_profiles", "boards.json")) {
            directory.resolve(name).deleteRecursively()
        }
        prefs.migrated = false
        record(null, BOARD, updatedAt = 100, id = first) { it.copy(name = "First") }
        record(null, BOARD, updatedAt = 200, id = second) { it.copy(name = "Second") }
        prefs.rocketOfBoard = mapOf(BOARD to first)
        assertEquals(first, load().rocketOfBoard(BOARD)?.id)
    }

    /**
     * A phone goes back to an older build for a while: that finds its rockets
     * and no records, and makes new ones.  A board it put in another rocket has
     * one there, and is in none here.
     */
    @Test
    fun whatAnOlderBuildAddsLater_isConvertedToo_andItsBoardLeavesARocketConvertedBefore() {
        val atlas = rocket("Atlas")
        record(atlas, BOARD, readAt = 100) { it.copy(cameraType = 1) }
        prefs.rocketOfBoard = mapOf(BOARD to atlas)
        load().setActive(atlas)

        val bravo = rocket("Bravo")
        record(atlas, OTHER, readAt = 200) { it.copy(cameraType = 2, pidKp = 0.9f) }
        record(bravo, BOARD, readAt = 200) { it.copy(cameraType = 1) }
        prefs.olderActive = record(bravo, THIRD, readAt = 200) { it.copy(cameraType = 1) }.toString().uppercase()
        prefs.rocketOfBoard = mapOf(BOARD to bravo, OTHER to atlas, THIRD to bravo)

        val store = load()
        assertEquals(1, store.settingsOf(atlas)!!.cameraType)
        assertEquals(setOf(ConfigGroup.CAMERA), store.ownedBy(atlas))
        assertEquals(1, store.settingsOf(bravo)!!.cameraType)
        assertEquals(bravo, store.rocketOfBoard(THIRD)?.id)
        assertNull(store.rocketOfBoard(BOARD))
        assertEquals(bravo, store.lastRocketOf(BOARD)?.id)
        assertEquals(emptySet(), store.owedTo(BOARD))
        assertNull(store.rocketOfBoard(OTHER))
        assertEquals(atlas, store.lastRocketOf(OTHER)?.id)
        assertEquals("Atlas", store.flightRocketOf(OTHER)?.name)
        assertNull(store.unassignReason(OTHER), "nobody compared them")
        assertEquals(atlas, store.activeId.value)
    }

    /**
     * Two rockets that were converted before, and one that the older build
     * added.  The board can hold the settings of the one it was put in there,
     * which are not to be read into the one it is in here.  What is known of
     * the board itself stays, and so does what the user then says.
     */
    @Test
    fun aBoardThatAnOlderBuildMoved_isInNoRocket_untilTheUserSaysWhich() {
        val atlas = rocket("Atlas")
        val bravo = rocket("Bravo")
        for (board in listOf(BOARD, OTHER)) record(atlas, board, readAt = 100) { it.copy(cameraType = 1) }
        prefs.rocketOfBoard = mapOf(BOARD to atlas, OTHER to atlas)
        load().apply {
            saveMagCal(BOARD, MagCalData(50, 0, 0, 0f, 0f, BOARD, calibratedAtMs = 50_000))
            owe(BOARD, setOf(ConfigGroup.CAMERA))
        }

        // First to Bravo, then on to Comet: the map says where it is.
        val comet = rocket("Comet")
        for (there in listOf(bravo, comet)) record(there, BOARD, readAt = 200) { it.copy(cameraType = 2) }
        prefs.rocketOfBoard += BOARD to comet
        load().apply {
            assertNull(rocketOfBoard(BOARD))
            assertEquals(comet, lastRocketOf(BOARD)?.id)
            assertEquals(emptySet(), owedTo(BOARD))
            assertEquals(50, calibrationsOf(BOARD).mag?.offsetX)
            assertEquals(1, settingsOf(atlas)?.cameraType)
            assertEquals(listOf(OTHER), boardsIn(atlas))
            assertEquals(emptySet(), owedTo(OTHER))
            moveBoard(BOARD, atlas)
        }
        assertEquals(atlas, load().rocketOfBoard(BOARD)?.id, "asked about once")
    }

    /**
     * It says where the board was when the older build ran last.  Moved here
     * since, or read by that build in the rocket it is in, the board stays.
     */
    @Test
    fun anOldMapThatWasLeftBehind_changesNothing() {
        val atlas = rocket("Atlas")
        val bravo = rocket("Bravo")
        record(atlas, BOARD, readAt = 100) { it.copy(cameraType = 1) }
        prefs.rocketOfBoard = mapOf(BOARD to atlas)
        load().moveBoard(BOARD, bravo)
        assertEquals(bravo, load().rocketOfBoard(BOARD)?.id)

        // Not where the older build says the board is.
        record(atlas, BOARD, readAt = 200) { it.copy(cameraType = 1) }
        record(bravo, BOARD, readAt = 300) { it.copy(cameraType = 1) }
        prefs.rocketOfBoard = mapOf(BOARD to bravo)
        assertEquals(bravo, load().rocketOfBoard(BOARD)?.id)
    }

    /** It stays where it is. */
    @Test
    fun aCorruptRecord_costsOnlyItself() {
        val atlas = rocket("Atlas")
        val bravo = rocket("Bravo")
        val bad = UUID.randomUUID()
        write("rocket_profiles", bad, "{ not json")
        record(bravo, OTHER, readAt = 100) { it.copy(pidKp = 0.2f) }
        prefs.rocketOfBoard = mapOf(BOARD to atlas, OTHER to bravo)

        for (store in listOf(load(), load())) {
            assertEquals(emptySet(), store.ownedBy(atlas))
            assertEquals(atlas, store.rocketOfBoard(BOARD)?.id, "no record and nothing to send: read at its next connect")
            assertEquals(setOf(ConfigGroup.PID), store.ownedBy(bravo))
            assertEquals(bravo, store.rocketOfBoard(OTHER)?.id)
        }
        assertEquals("{ not json", file("rocket_profiles", bad).readText())
        assertEquals(setOf("${bad.toString().uppercase()}.json"), records())
    }

    /** Its rocket's file can't be read, say.  The day it can, the rocket gets the settings. */
    @Test
    fun aRecordWhoseRocketIsNotThere_stays() {
        val atlas = rocket("Atlas")
        val bravo = rocket("Bravo")
        record(atlas, BOARD, readAt = 100) { it.copy(pidKp = 0.2f) }
        val waiting = record(bravo, OTHER, readAt = 100) { it.copy(pidKp = 0.3f) }
        prefs.rocketOfBoard = mapOf(BOARD to atlas, OTHER to bravo)
        val text = file("rockets", bravo).readText()
        write("rockets", bravo, "{ not json")

        for (store in listOf(load(), load())) {
            assertEquals(listOf(atlas), store.rockets.value.map { it.id })
            assertEquals(atlas, store.rocketOfBoard(BOARD)?.id)
            assertNull(store.rocketOfBoard(OTHER))
        }
        assertEquals(setOf("${waiting.toString().uppercase()}.json"), records())

        write("rockets", bravo, text)
        val store = load()
        assertEquals(0.3f, store.settingsOf(bravo)?.pidKp)
        assertEquals(setOf(ConfigGroup.PID), store.ownedBy(bravo))
        assertNull(store.rocketOfBoard(OTHER), "known by then, and in no rocket")
        assertEquals(bravo, store.lastRocketOf(OTHER)?.id)
        assertEquals(emptySet(), records())
    }

    /** Which board flies where is then not known.  What was set for a rocket is. */
    @Test
    fun aCorruptMap_leavesTheBoardsUnassigned_andTheRocketsTheirSettings() {
        val atlas = rocket("Atlas")
        record(atlas, BOARD, readAt = 100, cals = mapOf(mag(BOARD, at = 7))) { it.copy(pidKp = 0.2f) }
        prefs.corruptMap = "{ not json"
        for (store in listOf(load(), load())) {
            assertEquals(0.2f, store.settingsOf(atlas)?.pidKp)
            assertEquals(setOf(ConfigGroup.PID), store.ownedBy(atlas))
            assertNull(store.rocketOfBoard(BOARD))
            assertEquals(7, store.calibrationsOf(BOARD).mag?.offsetX)
        }
    }

    /**
     * The phone is full, or the app is killed while it converts: the next start
     * begins again with what the older build left.  Once the rocket has its
     * settings but its boards are not saved, it no longer knows how they
     * compared: they are asked about, not sent anything.
     */
    @Test
    fun theOldRecords_stayUntilTheNewFilesAreWritten() {
        val atlas = rocket("Atlas")
        val old = "${record(atlas, BOARD, readAt = 100, cals = mapOf(mag(BOARD, at = 7))) { it.copy(pidKp = 0.2f) }}"
        prefs.rocketOfBoard = mapOf(BOARD to atlas)

        val settings = directory.resolve("rocket_settings").apply { writeText("in the way") }
        val boards = directory.resolve("boards.json")
        load()
        assertEquals(setOf("${old.uppercase()}.json"), records())
        assertFalse(boards.exists())
        settings.delete()

        boards.resolve("in the way").mkdirs()
        load()
        assertEquals(setOf("${old.uppercase()}.json"), records())
        boards.deleteRecursively()

        for (store in listOf(load(), load())) {
            assertEquals(0.2f, store.settingsOf(atlas)?.pidKp)
            assertEquals(setOf(ConfigGroup.PID), store.ownedBy(atlas))
            assertNull(store.rocketOfBoard(BOARD))
            assertEquals(atlas, store.lastRocketOf(BOARD)?.id)
            assertEquals(7, store.calibrationsOf(BOARD).mag?.offsetX)
            assertEquals(emptySet(), records())
        }
    }

    /** The app that made them has them, and saves them with its next change. */
    @Test
    fun newFilesThatCouldNotBeWritten_areWrittenAtTheNextChange() {
        val atlas = rocket("Atlas")
        record(atlas, BOARD, readAt = 100, queue = setOf(ConfigGroup.PID)) { it.copy(pidKp = 0.2f) }
        prefs.rocketOfBoard = mapOf(BOARD to atlas)
        val inTheWay = directory.resolve("rocket_settings").apply { writeText("") }
        val store = load()
        assertEquals(0.2f, store.settingsOf(atlas)?.pidKp)
        assertEquals(atlas, store.rocketOfBoard(BOARD)?.id)
        assertTrue(store.changesUnsaved.value)
        assertTrue(store.boardsUnsaved.value, "no board is sent anything until they are written")
        inTheWay.delete()

        store.saveMagCal(OTHER, MagCalData(1, 0, 0, 0f, 0f, OTHER, calibratedAtMs = 0))
        assertFalse(store.changesUnsaved.value)
        assertEquals(emptySet(), records())
        for (s in listOf(store, load())) {
            assertEquals(0.2f, s.settingsOf(atlas)?.pidKp)
            assertEquals(atlas, s.rocketOfBoard(BOARD)?.id)
            assertEquals(setOf(ConfigGroup.PID), s.owedTo(BOARD))
        }
    }

    /**
     * The file of a rocket that an old profile became could not be written.  It
     * is said and tried again, and the profile stays until then.
     */
    @Test
    fun aRocketFromAnOldProfile_thatCouldNotBeWritten_isWrittenLater() {
        prefs.migrated = false
        record(null, BOARD) { it.copy(name = "Atlas", pidKp = 0.2f) }
        val inTheWay = directory.resolve("rockets").apply { writeText("") }
        val store = load()
        assertTrue(store.changesUnsaved.value)
        assertEquals(1, records().size)
        inTheWay.delete()

        store.saveAgain()
        assertFalse(store.changesUnsaved.value)
        assertEquals(emptySet(), records())
        assertEquals(listOf("Atlas"), load().rockets.value.map { it.name })
    }

    private companion object {
        const val BOARD = "A1000001"
        const val OTHER = "B2000002"
        const val THIRD = "C3000003"
        const val FOURTH = "D4000004"
        val FACTORY = RocketProfile.makeDefault("", 0L)
    }
}
