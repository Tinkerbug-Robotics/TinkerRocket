package com.tinkerbug.tinkerrocket.app

import android.app.Application
import androidx.compose.ui.semantics.SemanticsProperties
import androidx.compose.ui.test.assertIsEnabled
import androidx.compose.ui.test.assertIsNotEnabled
import androidx.compose.ui.test.hasSetTextAction
import androidx.compose.ui.test.hasText
import androidx.compose.ui.test.junit4.createComposeRule
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.compose.ui.test.performTextReplacement
import androidx.test.core.app.ApplicationProvider
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.session.ActiveProfileStorage
import com.tinkerbug.tinkerrocket.session.AppNetwork
import com.tinkerbug.tinkerrocket.session.DeviceIdentityPusher
import com.tinkerbug.tinkerrocket.session.KnownDeviceStorage
import com.tinkerbug.tinkerrocket.session.KnownDeviceStore
import com.tinkerbug.tinkerrocket.session.NetworkIdentity
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import java.io.File
import org.json.JSONArray
import org.json.JSONObject
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith

/**
 * The Network page as it is drawn (user 2026-12-27): the app's network, its
 * name and ID changed apart, every board's state against it, and the move of
 * all of them.  iOS: NetworkViewTests, the same cases.  The rows that open it
 * are in DeviceManagerScreenTest and LoraSectionsTest.
 */
@RunWith(AndroidJUnit4::class)
class NetworkPageTest {

    @get:Rule val compose = createComposeRule()

    private companion object {
        const val BENCH = "A1B2C3D4"
        const val GROUND = "C0FFEE01"
        const val BACKUP = "5E6F7A8B"
    }

    private class Registry(private val devices: JSONArray) : KnownDeviceStorage {
        override fun loadDevicesJson(): String = devices.toString()
        override fun saveDevicesJson(json: String) = Unit
        override fun loadLegacyKnownIds(): List<String>? = null
        override fun removeLegacyKnownIds() = Unit
    }

    /** A device that was set up here, as last read on this network ID. */
    private fun device(unitId: String, name: String, type: String, network: Int) =
        JSONObject().put("unitID", unitId).put("name", name).put("deviceType", type).put("networkID", network)
            .put("rocketID", if (type == "R") 2 else 0).put("provisioned", true).put("lastSeen", 800_000_000.0)

    private val folder = java.nio.file.Files.createTempDirectory("networkpage").toFile()
    private val rockets = RocketProfileStore(
        File(folder, "rockets"),
        object : ActiveProfileStorage {
            override fun loadActiveId(): String? = null
            override fun saveActiveId(id: String?) = Unit
        },
    )

    /** Network "Test Field", ID 5. */
    private val network = AppNetworkStore(ApplicationProvider.getApplicationContext<Application>())
        .also { it.setNetwork("Test Field", 5) }

    /** What each connected device was told. */
    private val told = mutableListOf<Pair<String, Int>>()
    private var connected = emptySet<String>()

    private fun link(unitId: String) = object : DeviceIdentityPusher {
        override fun sendSetUnitName(name: String) = Unit
        override fun sendSetNetworkId(nid: Int) { told += unitId to nid }
        override fun sendSetRocketId(rid: Int) = Unit
    }

    private lateinit var known: KnownDeviceStore
    private var backs = 0

    /** A board ("Bench 2") and a base station ("Ground") on the network, and [more]. */
    private fun show(vararg more: JSONObject) {
        val devices = JSONArray().put(device(BENCH, "Bench 2", "R", 5)).put(device(GROUND, "Ground", "B", 5))
        more.forEach { devices.put(it) }
        known = KnownDeviceStore(Registry(devices))
        compose.setContent {
            NetworkPage(
                store = known, rockets = rockets, network = network,
                pusher = { unit -> if (unit in connected) link(unit) else null },
                onBack = { backs++ },
            )
        }
    }

    @After fun close() {
        folder.deleteRecursively()
    }

    private fun count(text: String): Int {
        compose.waitForIdle()
        return compose.onAllNodesWithText(text).fetchSemanticsNodes().size
    }

    /** Scrolled to first: the page is longer than the screen. */
    private fun tap(text: String) {
        compose.onNodeWithText(text).performScrollTo().performClick()
        compose.waitForIdle()
    }

    /** What the row of this device says, read out as one. */
    private fun row(name: String): List<String> {
        compose.waitForIdle()
        return compose.onNode(hasText(name)).fetchSemanticsNode().config[SemanticsProperties.Text].map { it.text }
    }

    private fun field(label: String) = compose.onNode(hasSetTextAction() and hasText(label))

    private fun typed(label: String): String =
        field(label).fetchSemanticsNode().config[SemanticsProperties.EditableText].text

    @Test
    fun thePage_showsTheNetwork_andWhereEachBoardStands() {
        show(device(BACKUP, "Backup", "R", 9))
        for (text in listOf(
            "Name", "Test Field", "ID", "5", NetworkCopy.CHANGE_NAME_OR_ID,
            NetworkCopy.networkFooter(savedId = 5, typedId = null),
            "Move all devices to ID 5", NetworkCopy.devicesFooter(toMove = 1, queued = 0, total = 3),
        )) {
            assertEquals(text, 1, count(text))
        }
        assertEquals(listOf("Bench 2", "On this network"), row("Bench 2"))
        assertEquals(listOf("B", "Ground", "On this network"), row("Ground"))
        assertEquals(listOf("Backup", "On ID 9"), row("Backup"))
    }

    @Test
    fun withEveryBoardOnTheNetwork_nothingIsOfferedToMove() {
        show()
        assertEquals(0, count("Move all devices to ID 5"))
        assertEquals(1, count("All your devices are on this network."))
        tap("← Back")
        assertEquals(1, backs)
    }

    /** A device that connected once and was never set up is not in My Devices: it is not listed, counted or moved. */
    @Test
    fun aDeviceThatWasNeverSetUp_isLeftAlone() {
        show(device("0DDBA110", "Drawer", "R", 9).put("provisioned", false))
        assertEquals(true, known.device("0DDBA110")?.isOffNetwork(5))
        assertEquals(0, count("Drawer"))
        assertEquals(0, count("Move all devices to ID 5"))
        assertEquals(1, count("All your devices are on this network."))
    }

    /** The name is the app's label: the ID stays, and no board has to move. */
    @Test
    fun aRename_keepsTheId() {
        assertNotEquals(5, NetworkIdentity.networkIdForName("Club Field"))
        show()
        tap(NetworkCopy.CHANGE_NAME_OR_ID)
        assertEquals(listOf("Test Field", "5"), listOf(typed("Name"), typed("ID")))
        field("Name").performTextReplacement("  Club Field ")
        tap("Save")

        assertEquals("Club Field" to 5, network.name.value to network.id.value)
        assertEquals(1, count("Club Field"))
        assertEquals(0, count("Save"))
        assertEquals(0, count("Move all devices to ID 5"))
    }

    /**
     * A typed ID changes the app only.  The boards then stand on the old one,
     * and "Move all devices" tells the connected one now and queues the other.
     */
    @Test
    fun aTypedId_isSaved_andTheBoardsFollowWithMoveAll() {
        connected = setOf(BENCH)
        show()
        tap(NetworkCopy.CHANGE_NAME_OR_ID)
        field("ID").performTextReplacement("77")
        assertEquals(1, count(NetworkCopy.networkFooter(savedId = 5, typedId = 77)))
        tap("Save")

        assertEquals("Test Field" to 77, network.name.value to network.id.value)
        assertTrue("saving tells no board", told.isEmpty())
        assertEquals(listOf("Bench 2", "On ID 5"), row("Bench 2"))
        assertEquals(listOf("B", "Ground", "On ID 5"), row("Ground"))
        assertEquals(1, count(NetworkCopy.devicesFooter(toMove = 2, queued = 0, total = 2)))

        tap("Move all devices to ID 77")
        assertEquals("the connected board is told now", listOf(BENCH to 77), told)
        assertEquals(77, known.device(BENCH)?.networkID)
        // The base station is not connected.
        assertEquals(5 to 77, known.device(GROUND)?.let { it.networkID to it.pendingNetworkID })
        assertEquals(listOf("Bench 2", "On this network"), row("Bench 2"))
        assertEquals(listOf("B", "Ground", "On ID 5 until its next Bluetooth connection"), row("Ground"))
        assertEquals(1, count(NetworkCopy.devicesFooter(toMove = 0, queued = 1, total = 2)))
        assertEquals(0, count("Move all devices to ID 77"))
    }

    @Test
    fun anIdThatIsNoId_isNotSaved() {
        show()
        tap(NetworkCopy.CHANGE_NAME_OR_ID)
        assertEquals(0, count(NetworkCopy.ID_INVALID))
        compose.onNodeWithText("Save").assertIsEnabled()
        for (bad in listOf("0", "256", "4x")) {
            field("ID").performTextReplacement(bad)
            assertEquals(bad, 1, count(NetworkCopy.ID_INVALID))
            compose.onNodeWithText("Save").assertIsNotEnabled()
        }
        tap("Cancel")
        assertEquals(5, network.id.value)
        assertEquals(0, count("Save"))
    }

    @Test
    fun aNameIsNeeded() {
        show()
        tap(NetworkCopy.CHANGE_NAME_OR_ID)
        field("Name").performTextReplacement("  ")
        compose.onNodeWithText("Save").assertIsNotEnabled()
        assertEquals("Test Field", network.name.value)
    }

    /** Each tap gives another ID: never the saved one, nor the one it shows. */
    @Test
    fun pickAnotherId_givesAnotherOne() {
        show()
        tap(NetworkCopy.CHANGE_NAME_OR_ID)
        var before = "5"
        repeat(12) {
            tap(NetworkCopy.PICK_ANOTHER_ID)
            val picked = typed("ID")
            val id = AppNetwork.idFromText(picked)
            assertTrue(picked, id != null && id != 5)
            assertNotEquals(before, picked)
            before = picked
        }
        // Nothing is saved before Save.
        assertEquals(5, network.id.value)
    }
}
