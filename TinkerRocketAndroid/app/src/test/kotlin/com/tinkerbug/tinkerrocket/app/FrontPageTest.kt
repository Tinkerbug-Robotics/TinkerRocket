package com.tinkerbug.tinkerrocket.app

import android.Manifest
import android.app.Application
import android.bluetooth.BluetoothManager
import androidx.compose.runtime.CompositionLocalProvider
import androidx.compose.ui.test.getUnclippedBoundsInRoot
import androidx.compose.ui.test.hasClickAction
import androidx.compose.ui.test.hasText
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.dp
import androidx.test.core.app.ApplicationProvider
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.app.theme.TrColorsDark
import com.tinkerbug.tinkerrocket.app.theme.TrColorsLight
import com.tinkerbug.tinkerrocket.session.BleAdvertisement
import com.tinkerbug.tinkerrocket.session.BleScanner
import com.tinkerbug.tinkerrocket.session.BluetoothAvailability
import com.tinkerbug.tinkerrocket.session.FleetOwner
import com.tinkerbug.tinkerrocket.session.OwnerCodeStorage
import com.tinkerbug.tinkerrocket.session.OwnerCodeStore
import com.tinkerbug.tinkerrocket.session.OwnerCopy
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.flow.emptyFlow
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.Shadows.shadowOf
import org.robolectric.annotation.Config
import org.robolectric.annotation.GraphicsMode

/**
 * The page with no board connected (#2157 `T10-S11`; the user approved the
 * drawing 2026-12-30): to find a board comes first, and the places that need
 * none stand under it, two across.  iOS: FrontPageTests.
 */
@RunWith(AndroidJUnit4::class)
@Config(qualifiers = "w360dp-h640dp-hdpi")   // a small phone
@GraphicsMode(GraphicsMode.Mode.NATIVE)   // text as wide as it is
class FrontPageTest : BoardTestBench() {

    private val places =
        listOf("Rockets", "My Devices", "Saved Flights", "Saved Landings", "Preflight Checklist", "Drift Prediction")
    private val opened = mutableListOf<String>()
    private val app: Application get() = ApplicationProvider.getApplicationContext()
    private val adapter get() = shadowOf(app.getSystemService(BluetoothManager::class.java).adapter)
    private val owner = FleetOwner(
        scope,
        OwnerCodeStore(object : OwnerCodeStorage {
            override fun loadCodes(): String? = null
            override fun saveCodes(json: String) = true
            override fun loadBoards(): String? = null
            override fun saveBoards(json: String) = Unit
        }),
        known, object : BleScanner { override fun advertisements() = emptyFlow<BleAdvertisement>() }, { fleet },
        Dispatchers.Unconfined,
    )

    @Before fun bluetoothIsOn() {
        shadowOf(app).grantPermissions(Manifest.permission.BLUETOOTH_SCAN, Manifest.permission.BLUETOOTH_CONNECT)
        adapter.setEnabled(true)
    }

    private fun showFrontPage() = show {
        CompositionLocalProvider(LocalFleetOwner provides owner) {
            ScannerScreen(
                fleet, store, onDemo = {},
                onRockets = { opened += "Rockets" }, onMyDevices = { opened += "My Devices" },
                onSavedFlights = { opened += "Saved Flights" }, onSavedLandings = { opened += "Saved Landings" },
                onPreflight = { opened += "Preflight Checklist" }, onDriftPrediction = { opened += "Drift Prediction" },
            )
        }
    }

    private fun bounds(text: String) = compose.onNodeWithText(text).getUnclippedBoundsInRoot()
    private fun button(text: String) = compose.onNode(hasText(text) and hasClickAction()).getUnclippedBoundsInRoot()

    private fun assertInOrder(vararg texts: String) {
        val tops = texts.map { bounds(it).top }
        assertEquals(texts.toList(), texts.toList().sortedBy { tops[texts.indexOf(it)] })
    }

    @Test
    @Config(qualifiers = "w360dp-h800dp-hdpi")
    fun scanLeads_andTheButtonsStandTwoAcross_onOneScreen() {
        showFrontPage()
        assertInOrder("TinkerRocket", "Scan", "Available Devices", "Virtual Rocket", "Rockets", "Saved Flights", "Preflight Checklist")
        for ((left, right) in places.chunked(2)) {
            val (a, b) = button(left) to button(right)
            assertEquals("$left and $right", listOf(a.top, a.bottom), listOf(b.top, b.bottom))
            assertTrue("$left is left of $right", a.right < b.left)
            assertTrue("$left can be hit with a thumb", a.bottom - a.top >= 48.dp)
        }
        val end = button("Drift Prediction").bottom
        assertTrue("no scrolling, with 72 dp for the system's bars: $end", end <= 728.dp)
        assertEquals(emptyList<String>(), compose.cut())
    }

    @Test
    fun eachButtonOpensItsPlace() {
        showFrontPage()
        for (place in places) compose.onNodeWithText(place).performScrollTo().performClick()
        assertEquals(places, opened)
    }

    /** What the page has to say stands over the buttons, on the first screen of a small phone. */
    @Test
    fun theLines_standAboveTheButtons() {
        val board = Board("a1")
        board.reports()
        board.hasNoOwner()
        known.markProvisioned("a1")
        owner.takeOwnerStep(board.session)
        adapter.setEnabled(false)
        showFrontPage()
        val advice = BluetoothAvailability.ADAPTER_OFF.advice!!
        assertInOrder("TinkerRocket", OwnerCopy.PROTECT_TITLE, "Scan", advice, "Available Devices", "Rockets")
        assertEquals(1, count("No devices — Bluetooth is off."))
        val fix: Dp = bounds(BluetoothAvailability.ADAPTER_OFF.fix.label!!).bottom
        assertTrue("the last of them ends at $fix", fix <= 640.dp)
    }

    @Test
    @Config(qualifiers = "w320dp-h640dp-hdpi", fontScale = 2f)
    fun withLargeText_theButtonsStandOneBelowTheOther() {
        showFrontPage()
        val all = places.map(::button)
        for ((above, below) in all.zipWithNext()) assertTrue(above.bottom < below.top)
        assertEquals(1, all.map { it.left to it.right }.toSet().size)
        assertEquals(emptyList<String>(), compose.cut())
        assertEquals(emptyList<String>(), compose.broken())
    }

    /** Red is for trouble. */
    @Test
    fun driftPredictionIsNotRed() {
        for (colors in listOf(TrColorsLight, TrColorsDark)) {
            assertNotEquals(colors.statusBad, colors.driftCast)
            assertEquals("as on the iPhone", colors.statusWarn, colors.rockets)
        }
    }
}
