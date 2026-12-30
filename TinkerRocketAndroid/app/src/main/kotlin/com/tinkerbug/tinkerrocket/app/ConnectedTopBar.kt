package com.tinkerbug.tinkerrocket.app

import androidx.activity.compose.BackHandler
import androidx.compose.foundation.clickable
import androidx.compose.foundation.combinedClickable
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.BoxWithConstraints
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.text.BasicText
import androidx.compose.foundation.text.TextAutoSize
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.automirrored.filled.KeyboardArrowLeft
import androidx.compose.material.icons.automirrored.filled.MenuBook
import androidx.compose.material.icons.automirrored.filled.VolumeOff
import androidx.compose.material.icons.automirrored.filled.VolumeUp
import androidx.compose.material.icons.filled.Air
import androidx.compose.material.icons.filled.Check
import androidx.compose.material.icons.filled.Close
import androidx.compose.material.icons.filled.Map
import androidx.compose.material.icons.filled.Settings
import androidx.compose.material.icons.filled.Straighten
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Card
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.DropdownMenuItem
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.platform.LocalDensity
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.clearAndSetSemantics
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.tinkerbug.tinkerrocket.app.theme.TrTheme
import com.tinkerbug.tinkerrocket.session.BoardPage
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.DisconnectPrompt
import com.tinkerbug.tinkerrocket.session.FleetDevice
import com.tinkerbug.tinkerrocket.session.HapticTap
import com.tinkerbug.tinkerrocket.session.RadioOnlyPrompt
import com.tinkerbug.tinkerrocket.session.UnitSystem

/**
 * The connected chrome, in the iOS toolbar arrangement (design pass, iOS =
 * reference), each icon with its name under it: leading ✕ or back-chevron;
 * trailing Files (book), Map, Drift Prediction (wind; user 2026-12-27: the front page's button is out of
 * reach while connected), voice toggle, Settings (gear).  Navigation mechanics
 * stay Android — the icons select tabs in place rather than pushing screens —
 * and the first button does double duty: from a tab or a tool a chevron goes
 * back to the dashboard, on the dashboard a ✕ disconnects.  The ✕ asks first
 * and names each board (iOS has the same ✕); with every link dropped already it
 * just closes the page.  Files are those of the rocket on screen
 * ([com.tinkerbug.tinkerrocket.session.barDevice]); Settings are one page for it
 * and the base station, and have the display units on top (#2157, T07-S10).
 *
 * Six buttons: each gives a little on a screen too narrow for them at full
 * size ([connectedTopBarSlot]), or the last one, Settings, would be squeezed
 * out.
 */
@Composable
fun ConnectedTopBar(
    tab: Int,
    onTab: (Int) -> Unit,
    /** The connected boards, for the question. */
    boards: Collection<FleetDevice<DeviceSession>>,
    onDisconnect: (deviceId: String) -> Unit,
    onDisconnectAll: () -> Unit,
    container: AppContainer,
    toolOpen: Boolean = false,
    onCloseTool: () -> Unit = {},
    /** The icon that is lit; none for a page of the base station's own, opened from its line. */
    lit: Int? = tab,
    /** The board on screen dropped: it has no files to open. */
    pageIsLost: Boolean = false,
    /** A board is connected whose settings can be opened. */
    hasSettings: Boolean = !pageIsLost,
) {
    var asking by remember { mutableStateOf(false) }
    if (asking) DisconnectQuestion(boards, onDisconnect, onDisconnectAll, onClose = { asking = false })
    // A page or a tool goes back to the dashboard with the system's Back, too.
    // What is open on it (a calibration, a pyro channel) comes after the bar and
    // has its own say first.
    val back = toolOpen || tab != 0
    fun goBack() = if (toolOpen) onCloseTool() else onTab(0)
    BackHandler(enabled = back) { goBack() }
    BoxWithConstraints(Modifier.fillMaxWidth()) {
    val slot = connectedTopBarSlot(maxWidth)
    Row(
        Modifier.fillMaxWidth().padding(horizontal = 4.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        // A tool sub-screen leaves `tab` at 0, so this chevron used to take its
        // disconnect branch while looking and reading like back -- and a
        // disconnect tears the GATT down before the tool screen's teardown hook
        // runs, so the servo-test stop or mag-cal abort never reached the
        // rocket. From a tool it now closes the tool, which is what it looks
        // like it does and what iOS does from a pushed screen.
        BarButton(
            if (back) Icons.AutoMirrored.Filled.KeyboardArrowLeft else Icons.Filled.Close,
            name = if (back) "Back" else if (boards.isEmpty()) "Close" else "Disconnect", slot,
            spoken = if (back) "Back to dashboard" else null, active = true,
        ) {
            when {
                back -> goBack()
                boards.isEmpty() -> onDisconnectAll()
                else -> asking = true
            }
        }
        Spacer(Modifier.weight(1f))
        BarButton(
            Icons.AutoMirrored.Filled.MenuBook, "Files", slot, active = lit == 1, enabled = !pageIsLost,
        ) { onTab(1) }
        BarButton(Icons.Filled.Map, "Map", slot, active = lit == 2) { onTab(2) }
        BarButton(
            Icons.Filled.Air, "Drift", slot, spoken = DRIFT_PREDICTION_TITLE, active = lit == DRIFT_PREDICTION_TAB,
        ) { onTab(DRIFT_PREDICTION_TAB) }
        VoiceIconButton(container, size = slot)
        BarButton(
            Icons.Filled.Settings, SettingsCopy.TITLE, slot, active = lit == 3, enabled = hasSettings,
        ) { onTab(3) }
    }
    }
}

/** The question of the dashboard's ✕ ([DisconnectPrompt]). */
@Composable
private fun DisconnectQuestion(
    boards: Collection<FleetDevice<DeviceSession>>,
    onDisconnect: (String) -> Unit,
    onDisconnectAll: () -> Unit,
    onClose: () -> Unit,
) {
    val prompt = DisconnectPrompt(
        // Its name comes with the identity.
        boards.map { board -> board.session.identity.collectAsState().value.let { board.session.displayName } },
    )

    val vibrate = rememberHaptics()

    @Composable
    fun Choice(text: String, onClick: () -> Unit) =
        TextButton(onClick = { vibrate(HapticTap.DISCONNECT); onClose(); onClick() }) { Text(text, color = MaterialTheme.colorScheme.error) }

    AlertDialog(
        onDismissRequest = onClose,
        title = { Text(prompt.title) },
        text = { Text(DisconnectPrompt.MESSAGE) },
        confirmButton = {
            Column(horizontalAlignment = Alignment.End) {
                boards.zip(prompt.buttons).forEach { (board, text) -> Choice(text) { onDisconnect(board.deviceId) } }
                prompt.all?.let { Choice(it, onDisconnectAll) }
                if (boards.size > 1) TextButton(onClick = onClose) { Text("Cancel") }
            }
        },
        dismissButton = if (boards.size > 1) null else ({ TextButton(onClick = onClose) { Text("Cancel") } }),
    )
}

/** The question of the bar's Files for a rocket that is only on the radio ([RadioOnlyPrompt]). */
@Composable
internal fun RadioOnlyQuestion(
    prompt: RadioOnlyPrompt,
    canConnect: Boolean,
    onConnect: () -> Unit,
    onBaseStation: () -> Unit,
    onClose: () -> Unit,
) {
    @Composable
    fun Choice(text: String, onClick: () -> Unit = {}) = TextButton(onClick = { onClose(); onClick() }) { Text(text) }

    AlertDialog(
        onDismissRequest = onClose,
        title = { Text(prompt.title) },
        text = { Text(prompt.message) },
        confirmButton = {
            Column(horizontalAlignment = Alignment.End) {
                if (canConnect) Choice(RadioOnlyPrompt.CONNECT, onConnect)
                Choice(RadioOnlyPrompt.BASE_STATION, onBaseStation)
                Choice("Cancel")
            }
        },
    )
}

/** The connected bar's tab of a page in the menu of the base station's line. */
internal val BoardPage.tab: Int get() = if (this == BoardPage.FILES) 1 else 3

/** The connected bar's tab for Drift Prediction (0 dashboard, 1 files, 2 map, 3 settings). */
internal const val DRIFT_PREDICTION_TAB: Int = 4

/** The buttons of [ConnectedTopBar]: chevron or ✕, files, map, drift prediction, voice, settings. */
private const val CONNECTED_TOP_BAR_BUTTONS: Int = 6

/**
 * The width of each button of [ConnectedTopBar] on a screen [width] wide: 60 dp,
 * which "Disconnect" takes, where all of them fit beside the bar's 4 dp of
 * padding at each end (368 dp and up), else an equal share of the width.
 */
internal fun connectedTopBarSlot(width: Dp): Dp =
    minOf(60.dp, (width - 8.dp) / CONNECTED_TOP_BAR_BUTTONS)

/** One button of the bar.  [spoken]: what TalkBack calls it, where its [name] is short for more. */
@Composable
private fun BarButton(
    icon: ImageVector,
    name: String,
    width: Dp,
    spoken: String? = null,
    active: Boolean = false,
    enabled: Boolean = true,
    onClick: () -> Unit,
) = Box(
    Modifier.size(width, BAR_BUTTON_HEIGHT)
        .clip(RoundedCornerShape(10.dp))
        .clickable(enabled = enabled, role = Role.Button, onClick = onClick)
        .semantics { contentDescription = spoken ?: name },
    contentAlignment = Alignment.Center,
) {
    val tint = if (active) TrTheme.colors.savedFlights else MaterialTheme.colorScheme.onSurface
    NamedIcon(icon, name, if (enabled) tint else tint.copy(alpha = 0.38f))
}

private val BAR_BUTTON_HEIGHT = 48.dp

/**
 * An icon with its name under it, which its button says to TalkBack.  The name
 * keeps to one line: it grows with the phone's text a little, and gives where
 * its button is narrow.
 */
@Composable
private fun NamedIcon(icon: ImageVector, name: String, tint: Color) = Column(horizontalAlignment = Alignment.CenterHorizontally) {
    Icon(icon, contentDescription = null, tint = tint)
    val density = LocalDensity.current
    val size = with(density) { (10.dp * density.fontScale.coerceIn(1f, 1.3f)).toSp() }
    BasicText(
        name, Modifier.clearAndSetSemantics {}, maxLines = 1,
        style = MaterialTheme.typography.labelSmall.copy(color = tint, fontSize = size, lineHeight = size * 1.2f, letterSpacing = 0.sp),
        autoSize = TextAutoSize.StepBased(minFontSize = with(density) { 7.dp.toSp() }, maxFontSize = size, stepSize = 0.25.sp),
    )
}

/**
 * iOS voiceIcon twin: speaker slashed when off, and under it which of the two;
 * colored by session health (gray off, green ready, amber engine-not-ready, red
 * error).  Tap toggles,
 * long-press speaks the test phrase — same gestures as the old text chip.
 */
@Composable
fun VoiceIconButton(container: AppContainer, size: Dp = 60.dp) {
    val vibrate = rememberHaptics()
    val enabled by container.announcer.enabled.collectAsState()
    val ready by container.ttsSpeaker.ready.collectAsState()
    val error by container.ttsSpeaker.lastError.collectAsState()
    val tint = when {
        !enabled -> TrTheme.colors.rowQuiet
        error != null -> TrTheme.colors.rowStop
        ready -> TrTheme.colors.rowOk
        else -> TrTheme.colors.rowCaution
    }
    Box(
        Modifier
            .size(size, BAR_BUTTON_HEIGHT)
            .clip(RoundedCornerShape(10.dp))
            .semantics { contentDescription = if (enabled) "Voice on" else "Voice off" }
            .combinedClickable(
                onClick = { vibrate(HapticTap.VOICE); container.announcer.setEnabled(!enabled) },
                // A long press vibrates by itself.
                onLongClick = { container.announcer.testVoice() },
            ),
        contentAlignment = Alignment.Center,
    ) {
        NamedIcon(
            if (enabled) Icons.AutoMirrored.Filled.VolumeUp else Icons.AutoMirrored.Filled.VolumeOff,
            if (enabled) "Voice On" else "Voice Off", tint,
        )
    }
}

/** The ruler units menu of the front page (iOS #160).  While connected the units are in Settings ([UnitsRow]). */
@Composable
fun UnitsMenuButton(store: UnitStore) {
    var menuOpen by remember { mutableStateOf(false) }
    Box {
        IconButton(onClick = { menuOpen = true }) {
            Icon(
                Icons.Filled.Straighten, contentDescription = "Display Units",
                tint = TrTheme.colors.savedFlights,
            )
        }
        UnitsMenu(store, menuOpen) { menuOpen = false }
    }
}

/** Settings' first row: the units of everything the app shows. */
@Composable
internal fun UnitsRow(store: UnitStore) {
    val current by store.system.collectAsState()
    var menuOpen by remember { mutableStateOf(false) }
    Card(onClick = { menuOpen = true }) {
        Box(Modifier.fillMaxWidth().padding(12.dp)) {
            SummaryRow("Display Units", "${current.label} ▾")
            Box(Modifier.align(Alignment.BottomEnd)) { UnitsMenu(store, menuOpen) { menuOpen = false } }
        }
    }
}

private val UnitSystem.label: String
    get() = when (this) {
        UnitSystem.METRIC -> "Metric (SI)"
        UnitSystem.IMPERIAL -> "Imperial"
    }

@Composable
private fun UnitsMenu(store: UnitStore, open: Boolean, onClose: () -> Unit) {
    val current by store.system.collectAsState()
    DropdownMenu(expanded = open, onDismissRequest = onClose) {
        listOf(UnitSystem.METRIC, UnitSystem.IMPERIAL).forEach { system ->
            DropdownMenuItem(
                text = { Text(system.label) },
                leadingIcon = { if (current == system) Icon(Icons.Filled.Check, contentDescription = null) },
                onClick = {
                    store.set(system)
                    onClose()
                },
            )
        }
    }
}
