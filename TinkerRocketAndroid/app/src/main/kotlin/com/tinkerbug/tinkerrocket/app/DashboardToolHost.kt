package com.tinkerbug.tinkerrocket.app

import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.Stable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.key
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.FleetDevice
import com.tinkerbug.tinkerrocket.session.FleetManager
import java.util.UUID

/*
 * What the dashboard opens over itself, and which of it a lost link closes.
 *
 * A TOOL (servo test, pyro test, a calibration, the firmware screen) is its
 * link's: it talks to one board.  Its state lives with the active device, so
 * it goes when that device does, and it closes when the dashboard moves to
 * another board.
 *
 * The pre-flight CHECKLIST is its rocket's (iOS `DashboardSheet.preflight`
 * carries the rocket's id, not a device).  It reads whichever link speaks for
 * the rocket and is ticked by hand with none, so it is held by rocket, above
 * the device: it stays up when its link drops, on the rocket it was opened
 * for, until the person goes back.
 */

/**
 * The rocket whose checklist the dashboard's "Preflight n/m" line opened.
 * MainActivity holds one above everything that depends on a device.
 */
@Stable
class DashboardChecklist {
    var rocketId: UUID? by mutableStateOf(null)
        private set

    /**
     * Opens [rocketId]'s checklist from the section of [deviceId], which
     * [fleet] makes the active device, as opening its settings or a tool does
     * (iOS `makeActive`, then the sheet).  Only one of the boards connected
     * directly is synced, and of a rocket's boards the list reads that one:
     * "Board settings confirmed" is then about the board whose line was
     * tapped.  Only on opening: the list does not go with the active device
     * from then on, nor that device with the list.
     */
    fun open(rocketId: UUID, deviceId: String, fleet: FleetManager<*>) {
        fleet.setActiveDevice(deviceId)
        this.rocketId = rocketId
    }

    fun close() {
        rocketId = null
    }

    /**
     * Whether [DashboardToolHost] has something to draw: a device is active,
     * or a checklist opened from the dashboard is still open.  Without one
     * the app is on the screens it shows with no device (the scanner, or a
     * firmware update waiting for its board).
     */
    fun holdsTheScreen(activeDevice: FleetDevice<*>?): Boolean =
        rocketId != null || activeDevice != null
}

/** The tool open on the active device's link. */
@Stable
class DashboardTools {
    /** The open tool's route ("servo", "magcal", ...); null on the dashboard itself. */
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
}

/**
 * The dashboard's screens while [DashboardChecklist.holdsTheScreen]:
 * [checklistScreen] for the rocket whose checklist is open, whatever became
 * of the link it was opened on, else [connected] for the active device.
 *
 * [connected] gets tool state that is remembered only while a device is
 * active, so every tool closes when the last link drops, as it always has.
 * The checklist is drawn in one place, with or without a device, so the
 * screen the person is ticking is not rebuilt when its link drops.
 */
@Composable
fun DashboardToolHost(
    checklist: DashboardChecklist,
    activeDevice: FleetDevice<DeviceSession>?,
    checklistScreen: @Composable (rocketId: UUID, onBack: () -> Unit) -> Unit,
    connected: @Composable (device: FleetDevice<DeviceSession>, tools: DashboardTools) -> Unit,
) {
    val rocketId = checklist.rocketId
    when {
        rocketId != null -> key(rocketId) { checklistScreen(rocketId, checklist::close) }
        activeDevice != null -> {
            val tools = remember { DashboardTools() }
            LaunchedEffect(activeDevice.deviceId) { tools.activeDeviceIs(activeDevice.deviceId) }
            connected(activeDevice, tools)
        }
    }
}
