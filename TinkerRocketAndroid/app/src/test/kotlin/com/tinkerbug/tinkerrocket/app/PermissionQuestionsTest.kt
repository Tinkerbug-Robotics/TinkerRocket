package com.tinkerbug.tinkerrocket.app

import android.Manifest
import android.app.Activity
import android.app.Application
import android.bluetooth.BluetoothManager
import android.content.Intent
import android.content.pm.PackageManager
import android.provider.Settings
import androidx.activity.ComponentActivity
import androidx.compose.ui.test.assertIsEnabled
import androidx.compose.ui.test.assertIsNotEnabled
import androidx.compose.ui.test.hasClickAction
import androidx.compose.ui.test.hasText
import androidx.compose.ui.test.junit4.createAndroidComposeRule
import androidx.compose.ui.test.onAllNodesWithText
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.lifecycle.Lifecycle
import androidx.test.core.app.ApplicationProvider
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.session.ActiveProfileStorage
import com.tinkerbug.tinkerrocket.session.BluetoothAvailability
import com.tinkerbug.tinkerrocket.session.BluetoothFix
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import java.io.File
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.cancel
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.Shadows.shadowOf

/**
 * What a phone that has just got the app is asked, and when (user, 2026-12-30):
 * nothing as the app opens, Bluetooth and then location at the first Scan, and
 * nothing about notifications.  Each may be refused, and the page then says how
 * to allow it.
 */
@RunWith(AndroidJUnit4::class)
class PermissionQuestionsTest {

    @get:Rule val compose = createAndroidComposeRule<ComponentActivity>()

    private val app: Application get() = ApplicationProvider.getApplicationContext()
    private val scope = CoroutineScope(Dispatchers.Unconfined)
    private val fleet by lazy { buildDemoFleet(app, scope) }
    private val folder = java.nio.file.Files.createTempDirectory("permissions").toFile()
    private val rockets = RocketProfileStore(
        File(folder, "rockets"),
        object : ActiveProfileStorage {
            override fun loadActiveId(): String? = null
            override fun saveActiveId(id: String?) = Unit
        },
    )

    private val bluetooth = setOf(Manifest.permission.BLUETOOTH_SCAN, Manifest.permission.BLUETOOTH_CONNECT)
    private val location = PhoneLocationManager.PERMISSIONS.toSet()

    @Before fun bluetoothIsOn() {
        shadowOf(app.getSystemService(BluetoothManager::class.java).adapter).setEnabled(true)
    }

    @After fun close() {
        scope.cancel()
        folder.deleteRecursively()
    }

    private fun showFrontPage() {
        compose.setContent { ScannerScreen(fleet, rockets, onDemo = {}) }
        compose.waitForIdle()
    }

    private val scan get() = compose.onNode(hasText("Scan") and hasClickAction())
    private fun tapScan() {
        scan.performScrollTo().performClick()
        compose.waitForIdle()
    }

    /** What the phone was asked for last; null: nothing yet. */
    private val asked get() = shadowOf(compose.activity).lastRequestedPermission?.requestedPermissions?.toSet()

    /** The user refused it once, so that Android asks once more; or it does not any more. */
    private fun refused(permissions: Set<String>, asksAgain: Boolean = true) = permissions.forEach {
        shadowOf(app.packageManager).setShouldShowRequestPermissionRationale(it, asksAgain)
    }

    private fun answer(vararg granted: String) {
        compose.activity.answerPermissions(app, *granted) { compose.runOnUiThread(it) }
        compose.waitForIdle()
    }

    private fun count(text: String) = compose.onAllNodesWithText(text).fetchSemanticsNodes().size

    @Test
    fun theFirstScan_asksForBluetooth_andThenForLocation() {
        showFrontPage()
        assertNull("asked as the app opened", asked)
        assertEquals(1, count("No devices found. Tap Scan to search."))
        tapScan()
        assertEquals(bluetooth, asked)
        assertFalse(fleet.isScanning.value)
        answer(*bluetooth.toTypedArray())
        assertTrue("the tap goes on", fleet.isScanning.value)
        assertEquals(location, asked)
        // Refused: boards are found all the same, and nothing asks again.
        refused(location)
        answer()
        val last = shadowOf(compose.activity).lastRequestedPermission
        fleet.stopScanning()
        compose.waitForIdle()
        tapScan()
        assertTrue(fleet.isScanning.value)
        assertTrue(last === shadowOf(compose.activity).lastRequestedPermission)
    }

    @Test
    fun bluetoothRefused_canBeAllowedByTheNextScan_andThenInSettings() {
        showFrontPage()
        tapScan()
        refused(bluetooth)
        answer()
        assertFalse(fleet.isScanning.value)
        assertEquals("location is of no use without it", bluetooth, asked)
        assertEquals(1, count(BluetoothAvailability.PERMISSION_REFUSED.advice!!))
        scan.assertIsEnabled()

        val first = shadowOf(compose.activity).lastRequestedPermission
        tapScan()
        assertFalse("asked again", first === shadowOf(compose.activity).lastRequestedPermission)
        refused(bluetooth, asksAgain = false)
        answer()
        assertEquals(1, count(BluetoothAvailability.PERMISSION_DENIED.advice!!))
        scan.assertIsNotEnabled()
        compose.onNodeWithText(BluetoothFix.APP_SETTINGS.label!!).performScrollTo().performClick()
        assertEquals(
            Settings.ACTION_APPLICATION_DETAILS_SETTINGS, shadowOf(compose.activity).nextStartedActivity.action,
        )

        // Allowed there: the page knows as the user comes back.
        shadowOf(app).grantPermissions(*bluetooth.toTypedArray())
        compose.activityRule.scenario.moveToState(Lifecycle.State.STARTED)
        compose.activityRule.scenario.moveToState(Lifecycle.State.RESUMED)
        compose.waitForIdle()
        scan.assertIsEnabled()
        assertEquals(0, count(BluetoothAvailability.PERMISSION_DENIED.advice!!))
    }

    /** A page that needs the phone's position asks as it is opened, and not again after a no. */
    @Test
    fun aPageThatNeedsLocation_asksUntilItWasRefused() {
        refused(location)
        compose.setContent { AskForLocation(PhoneLocationManager(app)) }
        compose.waitForIdle()
        assertNull(asked)
    }

    @Test
    fun aPageThatNeedsLocation_asksAsItOpens() {
        compose.setContent { AskForLocation(PhoneLocationManager(app)) }
        compose.waitForIdle()
        assertEquals(location, asked)
    }
}

/**
 * The system's answer to the open request, sent back the way the permission
 * controller's is: through the activity, which clears its request-in-flight
 * flag before the registry calls whoever asked.
 */
internal fun ComponentActivity.answerPermissions(
    app: Application, vararg granted: String, onUiThread: (() -> Unit) -> Unit,
) {
    val activity = shadowOf(this)
    var request = activity.nextStartedActivityForResult.intent
    // An older one that was not answered here is not what is asked now.
    while (true) request = activity.nextStartedActivityForResult?.intent ?: break
    val names = activity.lastRequestedPermission.requestedPermissions
    shadowOf(app).grantPermissions(*granted)
    val data = Intent()
        .putExtra("android.content.pm.extra.REQUEST_PERMISSIONS_NAMES", names)
        .putExtra(
            // PackageManager's keys for the permission controller's result.
            // They are hidden from the SDK stubs, so they are spelled out here.
            "android.content.pm.extra.REQUEST_PERMISSIONS_RESULTS",
            IntArray(names.size) { i ->
                if (names[i] in granted) PackageManager.PERMISSION_GRANTED else PackageManager.PERMISSION_DENIED
            },
        )
    onUiThread { activity.receiveResult(request, Activity.RESULT_OK, data) }
}
