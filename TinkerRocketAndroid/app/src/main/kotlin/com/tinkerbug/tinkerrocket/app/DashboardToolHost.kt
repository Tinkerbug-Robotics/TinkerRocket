package com.tinkerbug.tinkerrocket.app

import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.Stable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.key
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import com.tinkerbug.tinkerrocket.session.ChecklistId
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.FleetDevice
import com.tinkerbug.tinkerrocket.session.FleetManager

/*
 * What the dashboard opens over itself, and which of it a lost link closes.
 *
 * A TOOL (servo test, pyro test, a calibration, the firmware screen) is its
 * link's: it talks to one board.  Its state lives with the active device, so
 * it goes when that device does, and it closes when the dashboard moves to
 * another board.
 *
 * The pre-flight CHECKLIST is its board's in the rocket it flies in (iOS
 * `DashboardSheet.preflight` carries those two, not a device).  It reads
 * whichever link speaks for the board and is ticked by hand with none, so it
 * is held above the device: it stays up when its link drops, on the list it
 * was opened for, until the person goes back.
 */

/**
 * The checklist that the dashboard's "Preflight n/m" line opened.
 * MainActivity holds one above everything that depends on a device.
 */
@Stable
class DashboardChecklist {
    var list: ChecklistId? by mutableStateOf(null)
        private set

    /**
     * Opens [list] from its line, on [deviceId], which [fleet] makes the
     * active device, as opening its settings or a tool does (iOS `makeActive`,
     * then the sheet).  Only one of the boards connected directly is synced:
     * "Board settings confirmed" can then be read of the board whose line was
     * tapped.  Only on opening: the list does not go with the active device
     * from then on, nor that device with the list.
     */
    fun open(list: ChecklistId, deviceId: String, fleet: FleetManager<*>) {
        fleet.setActiveDevice(deviceId)
        this.list = list
    }

    fun close() {
        list = null
    }

    /**
     * Whether [DashboardToolHost] has something to draw: a device is active,
     * or a checklist opened from the dashboard is still open.  Without one
     * the app is on the screens it shows with no device (the scanner, or a
     * firmware update waiting for its board).
     */
    fun holdsTheScreen(activeDevice: FleetDevice<*>?): Boolean =
        list != null || activeDevice != null
}

/** The tool open on the active device's link. */
@Stable
class DashboardTools {
    /**
     * The open tool's route ("servo", "magcal", "details", ...); null on the
     * dashboard itself.
     */
    var tool: String? by mutableStateOf(null)
        private set

    // #1650: the device the tool was opened for.  A rocket section's tool
    // makes its device active first, and that hop must not close the tool it
    // opened.
    private var deviceId: String? = null

    /** Open [name] on [deviceId]'s link; a null [name] closes the tool. */
    fun open(name: String?, deviceId: String) {
        this.deviceId = deviceId
        tool = name
    }

    fun close() {
        tool = null
    }

    /**
     * The active device is now [deviceId].  An active-device hop swaps the
     * session underneath a tool screen without disposing it (FleetManager
     * falls through to a surviving key rather than null), which would leave
     * the screen driving a different rocket: the tool closes unless it was
     * opened for this device.
     */
    internal fun activeDeviceIs(deviceId: String) {
        if (deviceId != this.deviceId) tool = null
    }

    /**
     * That device's link has dropped, and a tool has nothing left to talk to.
     * The firmware screen stays: an update that ends by powering the board off
     * drops the link itself, and says there how it went.
     */
    internal fun linkDropped() {
        if (tool != "ota") tool = null
    }
}

/**
 * The dashboard's screens while [DashboardChecklist.holdsTheScreen]:
 * [checklistScreen] for the checklist that is open, whatever became of the
 * link it was opened on, else [connected] for the active device.
 *
 * [connected] gets tool state that is remembered only while a device is on the
 * page.  [isLost]: its link has dropped, and it is there as the drop left it;
 * the dashboard stays then, and its tools close.
 * The checklist is drawn in one place, with or without a device, so the
 * screen the person is ticking is not rebuilt when its link drops.
 */
@Composable
fun DashboardToolHost(
    checklist: DashboardChecklist,
    activeDevice: FleetDevice<DeviceSession>?,
    checklistScreen: @Composable (list: ChecklistId, onBack: () -> Unit) -> Unit,
    isLost: Boolean = false,
    connected: @Composable (device: FleetDevice<DeviceSession>, tools: DashboardTools) -> Unit,
) {
    val list = checklist.list
    when {
        list != null -> key(list) { checklistScreen(list, checklist::close) }
        activeDevice != null -> {
            val tools = remember { DashboardTools() }
            LaunchedEffect(activeDevice.deviceId, isLost) {
                tools.activeDeviceIs(activeDevice.deviceId)
                if (isLost) tools.linkDropped()
            }
            connected(activeDevice, tools)
        }
    }
}
