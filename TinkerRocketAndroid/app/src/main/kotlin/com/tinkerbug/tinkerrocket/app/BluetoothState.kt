package com.tinkerbug.tinkerrocket.app

import android.Manifest
import android.app.Activity
import android.bluetooth.BluetoothAdapter
import android.bluetooth.BluetoothManager
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.content.pm.PackageManager
import android.net.Uri
import android.provider.Settings
import androidx.activity.compose.LocalActivity
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.runtime.staticCompositionLocalOf
import androidx.compose.ui.platform.LocalContext
import androidx.core.content.ContextCompat
import androidx.lifecycle.compose.LifecycleResumeEffect
import com.tinkerbug.tinkerrocket.session.BluetoothAvailability
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.FleetManager
import com.tinkerbug.tinkerrocket.session.NearbyDevices

/** Android refuses Nearby devices without asking: for every page, until the app ends. */
internal class NearbyDevicesRefusal {
    var isForGood by mutableStateOf(false)
}

/** null: a page has its own, as in a test. */
internal val LocalNearbyDevicesRefusal = staticCompositionLocalOf<NearbyDevicesRefusal?> { null }

/** What Bluetooth can do for a page now, and the page's Scan. */
internal class PageBluetooth(
    val availability: BluetoothAvailability,
    /** Looks for boards. The first one asks for the permission it needs. */
    val scan: () -> Unit,
)

private val NEARBY = arrayOf(Manifest.permission.BLUETOOTH_SCAN, Manifest.permission.BLUETOOTH_CONNECT)

/**
 * #1413: the live Bluetooth state, for screens that need to say something
 * about it.
 *
 * Nothing in the app asked the adapter anything before this — there was no
 * `BluetoothAdapter.isEnabled` call anywhere in the sources. The user found out
 * the radio was off by tapping Scan and reading the scanner's exception text in
 * the status pill.
 *
 * Updates live: the adapter broadcasts ACTION_STATE_CHANGED when it is switched
 * on or off, including from the notification-shade tile while the app is in
 * front, which is the common case at a launch site.
 *
 * Nothing is asked as the app opens (user, 2026-12-30). A scan needs the Nearby
 * devices permission, so the first tap on one asks for it, and then for
 * location: a base station with no region yet does not transmit, and gets its
 * region from the phone. Notifications are never asked for: the only one is
 * [FleetService]'s, which keeps the connection without it.
 */
@Composable
internal fun rememberPageBluetooth(fleet: FleetManager<DeviceSession>): PageBluetooth {
    val context = LocalContext.current
    val activity = LocalActivity.current
    val refusal = LocalNearbyDevicesRefusal.current ?: remember { NearbyDevicesRefusal() }

    fun isAllowed() = NEARBY.all {
        ContextCompat.checkSelfPermission(context, it) == PackageManager.PERMISSION_GRANTED
    }

    // Android tells "refused once" only: after that it asks once more.
    fun mayAskAgain() = activity?.shouldShowRequestPermissionRationale(Manifest.permission.BLUETOOTH_SCAN) == true

    fun read(): BluetoothAvailability {
        val adapter = (context.getSystemService(Context.BLUETOOTH_SERVICE) as? BluetoothManager)
            ?.adapter
        // BLUETOOTH_CONNECT is what ACTION_REQUEST_ENABLE and most adapter
        // reads need on API 31+; BLUETOOTH_SCAN is what scanning needs.
        val nearby = when {
            isAllowed() -> NearbyDevices.ALLOWED
            mayAskAgain() -> NearbyDevices.REFUSED
            refusal.isForGood -> NearbyDevices.REFUSED_FOR_GOOD
            else -> NearbyDevices.NOT_ASKED
        }
        return BluetoothAvailability.of(
            hasAdapter = adapter != null,
            // isEnabled needs no permission, but guard anyway: without it
            // `nearby` already decides the answer above.
            adapterOn = nearby == NearbyDevices.ALLOWED && adapter?.isEnabled == true,
            nearby = nearby,
        )
    }

    var state by remember { mutableStateOf(read()) }

    DisposableEffect(context) {
        val receiver = object : BroadcastReceiver() {
            override fun onReceive(ctx: Context?, intent: Intent?) {
                state = read()
            }
        }
        ContextCompat.registerReceiver(
            context,
            receiver,
            IntentFilter(BluetoothAdapter.ACTION_STATE_CHANGED),
            ContextCompat.RECEIVER_NOT_EXPORTED,
        )
        onDispose { context.unregisterReceiver(receiver) }
    }
    // The state changed while this screen was away, or the permission in
    // Settings or by another page's Scan.
    LifecycleResumeEffect(context) {
        state = read()
        onPauseOrDispose {}
    }

    val askLocation = rememberLauncherForActivityResult(
        ActivityResultContracts.RequestMultiplePermissions(),
    ) { /* the pages that use it read it again as they resume */ }
    val askNearby = rememberLauncherForActivityResult(ActivityResultContracts.RequestMultiplePermissions()) {
        refusal.isForGood = !isAllowed() && !mayAskAgain()
        state = read()
        if (state == BluetoothAvailability.READY) fleet.scan(userInitiated = true)
        if (isAllowed() && isLocationUnasked(context, activity)) askLocation.launch(PhoneLocationManager.PERMISSIONS)
    }
    return PageBluetooth(state) { if (isAllowed()) fleet.scan(userInitiated = true) else askNearby.launch(NEARBY) }
}

/** The phone was never asked about location, as far as Android tells. */
private fun isLocationUnasked(context: Context, activity: Activity?): Boolean =
    PhoneLocationManager.PERMISSIONS.none {
        ContextCompat.checkSelfPermission(context, it) == PackageManager.PERMISSION_GRANTED ||
            activity?.shouldShowRequestPermissionRationale(it) == true
    }

/** On a page that needs to know where the phone is: asks as it is opened, unless the user has said no. */
@Composable
internal fun AskForLocation(phoneLocation: PhoneLocationManager) {
    val context = LocalContext.current
    val activity = LocalActivity.current
    val ask = rememberLauncherForActivityResult(
        ActivityResultContracts.RequestMultiplePermissions(),
    ) { phoneLocation.restartIfHeld() }
    LaunchedEffect(Unit) {
        if (isLocationUnasked(context, activity)) ask.launch(PhoneLocationManager.PERMISSIONS)
    }
}

/** This app's own page in Settings, where its permissions live. */
internal fun Context.openAppSettings() = startActivity(
    Intent(Settings.ACTION_APPLICATION_DETAILS_SETTINGS, Uri.fromParts("package", packageName, null)),
)

/**
 * #1413: the system "turn on Bluetooth?" dialog. Nothing in the app offered a
 * route to it before — no ACTION_REQUEST_ENABLE, no Settings intent of any
 * kind.
 *
 * The result is deliberately ignored: the adapter broadcast above is what
 * updates the UI, and it fires whether the user accepted here, switched the
 * radio on from the shade instead, or turned it on and straight back off.
 */
@Composable
fun rememberBluetoothEnableLauncher(): () -> Unit {
    val launcher = rememberLauncherForActivityResult(
        ActivityResultContracts.StartActivityForResult(),
    ) { /* see above */ }
    return { launcher.launch(Intent(BluetoothAdapter.ACTION_REQUEST_ENABLE)) }
}
