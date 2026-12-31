package com.tinkerbug.tinkerrocket.app

import android.app.Application
import android.content.Intent
import android.net.Uri
import androidx.compose.runtime.CompositionLocalProvider
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.onLast
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.test.core.app.ApplicationProvider
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.app.theme.LocalUnitSystem
import com.tinkerbug.tinkerrocket.protocol.FlightPairing
import com.tinkerbug.tinkerrocket.session.UnitSystem
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Before
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.Shadows.shadowOf
import org.robolectric.annotation.Config

/**
 * One flight, both logs, on the screens (#2210): Saved Flights has one entry
 * for a flight and the base station log that heard it, and the log is on the
 * flight's page, where it can be taken off or another added. Which log goes
 * on which flight is FlightPairingTest's and SavedFlightPairsTest's; the
 * summaries here are written by hand to say so.
 */
@RunWith(AndroidJUnit4::class)
@Config(qualifiers = "w411dp-h891dp")
class SavedFlightPairsScreenTest : BoardTestBench() {

    private val context = ApplicationProvider.getApplicationContext<Application>()

    @Before fun files() = installFileProvider(context)

    @After fun forget() {
        FlightCache.binDir(context).deleteRecursively()
        FlightCache.csvDir(context).deleteRecursively()
        FlightCache.sharesDir(context).deleteRecursively()
    }

    private companion object {
        /** RSS_FLAG_HEARS_LAUNCH of a storage frame. */
        const val HEARS_LAUNCH = 0x08
    }

    private val flightName = "flight_20261214_142530.bin"
    private val logName = "lora_20261214_142000.bin"

    /** Rocket 2's flight 529, which sent the radio frames with these marks. */
    private fun saveFlight(name: String = flightName, marks: IntRange = 1..30): FlightCache.SavedFlight {
        FlightCache.binFileFor(context, name).writeText("log")
        FlightCache.csvFileFor(context, name).writeText("time\n")
        FlightCache.summaryFileFor(context, name).writeText(
            """{"summary_version":4,"max_altitude_m":356.3,
                "radio":{"rocket_id":2,"flight_ids":[529],"frames":[${marks.joinToString(",")}]}}""",
        )
        return FlightCache.savedFlight(context, name)!!
    }

    /** A base station's log that heard rocket 2's flight 529 in the frames with these marks. */
    private fun saveLog(name: String = logName, marks: IntRange = 1..30): FlightCache.SavedFlight {
        FlightCache.binFileFor(context, name).writeText("log")
        FlightCache.csvFileFor(context, name).writeText("time\n")
        FlightCache.summaryFileFor(context, name).writeText(
            """{"summary_version":4,"basis":"radio","flights":[{"rocket_id":2,"max_altitude_m":350,
                "flight_ids":[529],"frames":[${marks.joinToString(",")}],"from_s":330,"to_s":400,"landed":true}]}""",
        )
        return FlightCache.savedFlight(context, name)!!
    }

    private fun showSavedFlights() = show {
        CompositionLocalProvider(LocalUnitSystem provides UnitSystem.METRIC) { SavedFlightsScreen(onBack = {}) }
    }

    /** A button of the flight's page, which is longer than the screen. */
    private fun pressOnPage(text: String) {
        compose.waitForIdle()
        compose.onNodeWithText(text).performScrollTo().performClick()
        compose.waitForIdle()
    }

    private fun press(text: String) {
        compose.waitForIdle()
        compose.onNodeWithText(text).performClick()
        compose.waitForIdle()
    }

    private fun listedNames(): List<String> =
        FlightCache.listSavedFlights(context).filter { it.isListed }.map { it.name }

    /** What the chooser was started with, and the names of the files in it. */
    private fun sent(): Pair<String?, List<String>> {
        val send = shadowOf(context).nextStartedActivity.getParcelableExtra(Intent.EXTRA_INTENT, Intent::class.java)!!
        val files = if (send.action == Intent.ACTION_SEND) {
            listOfNotNull(send.getParcelableExtra(Intent.EXTRA_STREAM, Uri::class.java))
        } else {
            send.getParcelableArrayListExtra(Intent.EXTRA_STREAM, Uri::class.java).orEmpty()
        }
        return send.action to files.map { it.lastPathSegment!!.substringAfterLast("/") }
    }

    /**
     * #2210 part 3: a flight is shared as one flight file, and that as one
     * file; its tables go by a button of their own. A base station's log has
     * no flight file, so its page has one Share, of the files it is.
     */
    @Test
    fun aFlight_isSharedAsOneFlightFile_andItsTablesByTheirOwnButton() {
        saveLog()
        val flight = saveFlight()
        val other = saveLog("lora_20261214_152000.bin", marks = 500..530)
        showSavedFlights()
        press(flight.title)

        pressOnPage("Share")
        assertEquals(Intent.ACTION_SEND to listOf("flight_20261214_142530.trflight"), sent())
        pressOnPage("Share CSV")
        assertEquals(
            Intent.ACTION_SEND_MULTIPLE to listOf("flight_20261214_142530.csv", "lora_20261214_142000.csv"), sent(),
        )

        press("← Back")
        press(other.title)
        assertEquals(0, count("Share CSV"))
        pressOnPage("Share")
        assertEquals(
            Intent.ACTION_SEND_MULTIPLE to
                listOf("lora_20261214_152000.bin", "lora_20261214_152000.csv", "lora_20261214_152000.json"),
            sent(),
        )
    }

    @Test
    fun aFlightsLog_isOnItsPage_andNoEntryOfItsOwn() {
        val log = saveLog()
        val flight = saveFlight()
        showSavedFlights()

        assertEquals("one entry", 1, count("1 flight on this phone"))
        assertEquals(1, count("With the base station's log"))
        assertEquals("the log is no entry", 0, count(log.title))

        press(flight.title)
        assertEquals(1, count("Base Station Log"))
        assertEquals(1, count(log.title))
        assertEquals(1, count("By radio: Max Altitude 350 m"))
        assertEquals(1, count("The same radio frames are in both logs."))
        assertEquals(1, count("Remove from This Flight"))
        assertEquals(1, count("A log removed from this flight stays on this phone, as an entry of its own."))
        assertEquals("the only log on this phone is on it already", 0, count("Add a Base Station Log"))
    }

    @Test
    fun aLogTakenOff_isAnEntryAgain_andCanBeAddedBack() {
        val log = saveLog()
        val flight = saveFlight()
        showSavedFlights()
        press(flight.title)

        pressOnPage("Remove from This Flight")
        assertEquals(listOf(flightName, logName), listedNames())
        assertEquals(0, count("The same radio frames are in both logs."))
        assertEquals("nothing on the flight to remove", 0, count("Remove from This Flight"))
        assertEquals(0, count("A log removed from this flight stays on this phone, as an entry of its own."))

        // It is one of the logs on this phone to add.
        pressOnPage("Add a Base Station Log")
        press(log.title)
        assertEquals(listOf(flightName), listedNames())
        assertEquals("the app's own reason, where it has one", 1, count("The same radio frames are in both logs."))

        // Off again, and the list has both.
        pressOnPage("Remove from This Flight")
        press("← Back")
        assertEquals(1, count("2 flights on this phone"))
        assertEquals(0, count("With the base station's log"))
        assertEquals(1, count(log.title))
    }

    /** The same rocket and flight ID, and other frames: a flight ID that came again. */
    @Test
    fun aRefusedLog_saysWhy_andCanBeAddedAnyway() {
        val log = saveLog(marks = 101..130)
        val flight = saveFlight()
        showSavedFlights()
        assertEquals(1, count("2 flights on this phone"))

        press(flight.title)
        assertEquals(1, count("Base Station Log"))
        assertEquals(1, count(log.title))
        assertEquals(
            1, count("Not added: it has this flight's ID, but none of its radio frames are in this flight's log."),
        )
        assertEquals("it has its own way on", 0, count("Add a Base Station Log"))

        pressOnPage("Add Anyway")
        assertEquals(1, count("Added by you."))
        assertEquals(0, count("Add Anyway"))
        assertEquals(listOf(flightName), listedNames())
    }

    @Test
    fun theLogsOwnPage_opensFromTheFlight_withoutADelete() {
        val log = saveLog()
        val flight = saveFlight()
        showSavedFlights()
        press(flight.title)
        assertEquals(1, count("Delete"))

        pressOnPage(log.title)
        assertEquals("the log's page", 1, count("LoRa Log"))
        assertEquals("its flight is what is deleted", 0, count("Delete"))
        assertEquals(0, count("Base Station Log"))

        press("← Back")
        assertEquals("the flight's page", listOf(1, 1), listOf(count("Base Station Log"), count("Delete")))
    }

    /** The rocket's own list of files says it of a flight that is on this phone, and reads it again after its page. */
    @Test
    fun theRocketsList_saysThatAFlightHasItsLog() {
        saveLog()
        saveFlight()
        val board = Board("BOARD1")
        board.reports()
        board.storage(HEARS_LAUNCH)
        board.lists("""[{"name":"$flightName","size":3}]""")
        show { CompositionLocalProvider(LocalUnitSystem provides UnitSystem.METRIC) { FilesScreen(board.device, scope) } }
        assertEquals(1, count("With the base station's log"))

        press("Max Altitude 356 m")
        pressOnPage("Remove from This Flight")
        press("← Back")
        assertEquals(0, count("With the base station's log"))
    }

    @Test
    fun deletingAFlight_saysThatItsLogGoesAlong() {
        saveLog()
        val flight = saveFlight()
        showSavedFlights()
        press(flight.title)

        press("Delete")
        assertEquals(
            1,
            count(
                "Removes \"${flight.title}\" from this phone only. " +
                    "Its base station log is deleted with it. This cannot be undone.",
            ),
        )
        compose.onAllNodesWithText("Delete").onLast().performClick()
        assertEquals(emptyList<FlightCache.SavedFlight>(), FlightCache.listSavedFlights(context))
        assertEquals("the list", 1, count("No downloaded flights yet", substring = true))
    }

    /**
     * A log that also heard rocket 3, which has no flight on this phone: the
     * flight's page opens rocket 2's part of it, rocket 3's part is still an
     * entry, and the log stays for it when the flight is deleted.
     */
    @Test
    fun aLogOfTwoRockets_opensThisRocketsPart_andStaysForTheOther() {
        FlightCache.binFileFor(context, logName).writeText("log")
        FlightCache.csvFileFor(context, logName).writeText("time\n")
        for (rocket in 2..3) {
            java.io.File(FlightCache.csvDir(context), "lora_20261214_142000_rocket$rocket.csv").writeText("time\n")
        }
        FlightCache.summaryFileFor(context, logName).writeText(
            """{"summary_version":4,"basis":"radio","flights":[
                {"rocket_id":2,"max_altitude_m":350,"flight_ids":[529],"frames":[${(1..30).joinToString(",")}],"landed":true},
                {"rocket_id":3,"max_altitude_m":120,"flight_ids":[7],"frames":[${(501..530).joinToString(",")}],"landed":true}]}""",
        )
        val flight = saveFlight()
        val part = FlightCache.savedFlight(context, "lora_20261214_142000_rocket2.bin")!!
        val other = FlightCache.savedFlight(context, "lora_20261214_142000_rocket3.bin")!!
        val log = FlightCache.savedFlight(context, logName)!!
        assertEquals(listOf(flightName, other.name), listedNames())
        showSavedFlights()
        assertEquals(1, count("2 flights on this phone"))
        assertEquals(1, count(other.title))

        press(flight.title)
        assertEquals("titled as this rocket's part", listOf(1, 0), listOf(count(part.title), count(log.title)))
        assertEquals(1, count("By radio: Max Altitude 350 m"))
        pressOnPage(part.title)
        assertEquals("its page", listOf(1, 1), listOf(count("LoRa Log"), count(part.title)))
        assertEquals("rocket 2's flight, and not rocket 3's", listOf(1, 0), listOf(count("350 m"), count("120 m")))
        press("← Back")

        // Rocket 3's part is still an entry, so the log is not deleted with the flight.
        press("Delete")
        assertEquals(1, count("Removes \"${flight.title}\" from this phone only. This cannot be undone."))
        compose.onAllNodesWithText("Delete").onLast().performClick()
        assertEquals(listOf(logName, other.name), listedNames())
        assertNull("the CSV of the rocket whose flight went", FlightCache.savedFlight(context, part.name))
    }

    /** Taking the log off a flight takes the whole log off, and each rocket's part is an entry again. */
    @Test
    fun aLogOfTwoRocketsTakenOff_isWholeAgain() {
        FlightCache.binFileFor(context, logName).writeText("log")
        FlightCache.csvFileFor(context, logName).writeText("time\n")
        for (rocket in 2..3) {
            java.io.File(FlightCache.csvDir(context), "lora_20261214_142000_rocket$rocket.csv").writeText("time\n")
        }
        FlightCache.summaryFileFor(context, logName).writeText(
            """{"summary_version":4,"basis":"radio","flights":[
                {"rocket_id":2,"max_altitude_m":350,"flight_ids":[529],"frames":[${(1..30).joinToString(",")}],"landed":true},
                {"rocket_id":3,"max_altitude_m":120,"flight_ids":[7],"frames":[${(501..530).joinToString(",")}],"landed":true}]}""",
        )
        val flight = saveFlight()
        showSavedFlights()
        press(flight.title)

        pressOnPage("Remove from This Flight")
        assertEquals(
            listOf(flightName, logName, "lora_20261214_142000_rocket2.bin", "lora_20261214_142000_rocket3.bin"),
            listedNames(),
        )
        assertEquals(0, count("Remove from This Flight"))
    }

    /** A log two flights share goes with the last of them, and with both at once. */
    @Test
    fun deletingSeveral_saysThatTheirLogGoesAlong() {
        saveLog()
        saveFlight()
        // A second flight of the same rocket, put on the log by hand.
        val second = saveFlight("flight_20261213_142530.bin", marks = 201..230)
        FlightCache.setBaseLog(context, logName, on = true, flight = second)
        assertEquals(listOf(flightName, "flight_20261213_142530.bin"), listedNames())
        showSavedFlights()

        press("Select")
        press("Select all")
        press("Delete (2)")
        assertEquals(
            1,
            count("Removes 2 flights from this phone only. Their base station log is deleted with them. This cannot be undone."),
        )
        // The dialog's, over the list's own.
        compose.onAllNodesWithText("Cancel").onLast().performClick()

        // One of them alone leaves the log to the other.
        press(FlightCache.savedFlight(context, flightName)!!.title)
        press("Delete (1)")
        assertEquals(1, count("Removes 1 flight from this phone only. This cannot be undone."))
        press("Delete")
        assertNull(FlightCache.savedFlight(context, "flight_20261213_142530.bin"))
        assertNotNull("the log stays with the flight that still has it", FlightCache.savedFlight(context, logName))
        assertEquals(listOf(flightName), listedNames())
    }
}
