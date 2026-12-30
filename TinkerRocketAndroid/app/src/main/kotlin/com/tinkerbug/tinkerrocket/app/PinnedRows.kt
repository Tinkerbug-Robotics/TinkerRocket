package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.ExperimentalFoundationApi
import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.combinedClickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ExperimentalLayoutApi
import androidx.compose.foundation.layout.FlowRow
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.text.BasicText
import androidx.compose.foundation.text.TextAutoSize
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.automirrored.filled.VolumeUp
import androidx.compose.material.icons.filled.Bluetooth
import androidx.compose.material.icons.filled.CellTower
import androidx.compose.material.icons.filled.CheckCircle
import androidx.compose.material.icons.filled.Dangerous
import androidx.compose.material.icons.filled.KeyboardArrowDown
import androidx.compose.material.icons.filled.KeyboardArrowUp
import androidx.compose.material.icons.filled.Navigation
import androidx.compose.material.icons.filled.RemoveCircleOutline
import androidx.compose.material.icons.filled.Sensors
import androidx.compose.material.icons.filled.Warning
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.DropdownMenuItem
import androidx.compose.material3.HorizontalDivider
import androidx.compose.material3.Icon
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.key
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.rotate
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.layout.Layout
import androidx.compose.ui.platform.LocalDensity
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.selected
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.SpanStyle
import androidx.compose.ui.text.TextStyle
import androidx.compose.ui.text.buildAnnotatedString
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.text.withStyle
import androidx.compose.ui.unit.Constraints
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.tinkerbug.tinkerrocket.app.theme.LocalUnitSystem
import com.tinkerbug.tinkerrocket.app.theme.TrShape
import com.tinkerbug.tinkerrocket.app.theme.TrTheme
import com.tinkerbug.tinkerrocket.protocol.Commands
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.BaseStationLine
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.BoardPage
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.DisplayPhase
import com.tinkerbug.tinkerrocket.session.DriftCast
import com.tinkerbug.tinkerrocket.session.FleetDevice
import com.tinkerbug.tinkerrocket.session.FleetManager
import com.tinkerbug.tinkerrocket.session.HapticTap
import com.tinkerbug.tinkerrocket.session.KnownDeviceStore
import com.tinkerbug.tinkerrocket.session.LinkLoss
import com.tinkerbug.tinkerrocket.session.LostLink
import com.tinkerbug.tinkerrocket.session.NamedRow
import com.tinkerbug.tinkerrocket.session.PadVerdict
import com.tinkerbug.tinkerrocket.session.PinnedRow
import com.tinkerbug.tinkerrocket.session.RocketKey
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import com.tinkerbug.tinkerrocket.session.RocketSubject
import com.tinkerbug.tinkerrocket.session.RowTap
import com.tinkerbug.tinkerrocket.session.SimBanner
import com.tinkerbug.tinkerrocket.session.StatusLevel
import com.tinkerbug.tinkerrocket.session.UnitFormatter
import com.tinkerbug.tinkerrocket.session.UnitSystem
import com.tinkerbug.tinkerrocket.session.heardSlot
import com.tinkerbug.tinkerrocket.session.lostLink
import com.tinkerbug.tinkerrocket.session.scopedRockets
import com.tinkerbug.tinkerrocket.session.show
import com.tinkerbug.tinkerrocket.session.tapOn
import kotlin.math.abs

/*
 * The rows that stay at the top of the connected dashboard: three lines for the
 * rocket on screen, one for every other one, and one for the base station.
 * What they say is [PinnedRow]'s; which rocket is on screen is
 * [com.tinkerbug.tinkerrocket.session.FleetDashboard.shown]'s.
 *
 * iOS twin: PinnedRowsView.swift.
 */

/** Of the page. With more rockets the rows scroll. */
private const val PINNED_ROWS_SHARE = 0.4f

/** While the reasons of the verdict are open. */
private const val PINNED_ROWS_SHARE_WITH_REASONS = 0.6f

/**
 * @param displayed the rockets with a row ([com.tinkerbug.tinkerrocket.session.FleetDashboard.displayed])
 * @param hidden the ones the user took off the dashboard
 * @param station the page's base station, also once its link has dropped
 * @param voiceKey the rocket the voice callouts follow; null while they are off
 * @param lost the links that dropped: each says so, with Reconnect, or Stop
 *   while the app looks for the board (owner, 2026-12-28)
 * @param pageHeight for how tall the rockets' rows may get
 */
@Composable
internal fun PinnedRows(
    fleet: FleetManager<DeviceSession>,
    displayed: List<RocketSubject>,
    shown: RocketSubject?,
    station: FleetDevice<DeviceSession>?,
    hidden: List<RocketKey>,
    rockets: RocketProfileStore,
    syncer: ActiveRocketSyncer?,
    phoneLocation: PhoneLocationManager?,
    voiceKey: RocketKey?,
    checklists: DashboardChecklists?,
    lost: List<LostLink<DeviceSession>>,
    pageHeight: Dp,
    canAdd: Boolean,
    onAdd: () -> Unit,
    onBaseStation: (BoardPage) -> Unit,
) {
    val rows = rememberNamedRows(fleet, displayed, station, rockets, syncer, phoneLocation, lost)
    val heading = phoneLocation?.headingDeg?.collectAsState()?.value ?: 0.0
    /** The rocket a tap asked about first ([RowTap.CONFIRM]), and the question. */
    var asking by remember { mutableStateOf<Pair<RocketSubject.Identity, String>?>(null) }
    /** A tap on the rocket on screen opened its verdict's reasons. */
    var showsReasons by remember(shown?.id) { mutableStateOf(false) }

    fun tap(named: NamedRow) {
        if (named.rocket.id == shown?.id) {
            if (named.row.opensReasons) showsReasons = !showsReasons
            return
        }
        if (fleet.tapOn(named.rocket) == RowTap.SELECT) return fleet.show(named.rocket)
        val followed = rows.firstOrNull {
            it.rocket.direct == null && it.rocket.key?.rocketId == station?.session?.focusRocketId?.value
        }
        asking = named.rocket.id to RowTap.confirmText(
            flying = followed?.shortName ?: "The rocket it follows",
            lost = followed?.row?.age?.level == StatusLevel.STOP,
            target = named.shortName,
        )
    }

    val vibrate = rememberHaptics()

    @Composable
    fun Look(link: LostLink<DeviceSession>) = LookButton(
        link, canAdd, onLook = { fleet.lookFor(link.deviceId) }, onStop = { fleet.stopLooking(link.deviceId) },
    )

    @Composable
    fun Bluetooth(link: LostLink<DeviceSession>) = LostLine(link, "Bluetooth", Icons.Filled.Bluetooth) { Look(link) }

    // The last one's stands under the rows, where it does not scroll away.
    val underRows = rows.lastOrNull()?.rocket?.takeIf { it.id == shown?.id }?.lostLink(lost)
    val cap = pageHeight * if (showsReasons) PINNED_ROWS_SHARE_WITH_REASONS else PINNED_ROWS_SHARE
    Column(Modifier.fillMaxWidth().background(MaterialTheme.colorScheme.background)) {
        Column(Modifier.heightIn(max = cap).verticalScroll(rememberScrollState())) {
            val listening = shown == null && station != null
            if (listening) ListeningRow(station!!, fleet.knownDevices)
            rows.forEachIndexed { i, named ->
                key(named.rocket.id) {
                    if (i > 0 || listening) HorizontalDivider()
                    val isShown = named.rocket.id == shown?.id
                    val speaks = voiceKey != null && named.rocket.key == voiceKey
                    val link = named.rocket.lostLink(lost)
                    @Composable
                    fun Row() = RowOfRocket(
                        spoken = named.spoken(isShown, speaks, showsReasons, LocalUnitSystem.current),
                        isShown = isShown,
                        tapLabel = when {
                            !isShown -> "Show this rocket"
                            named.row.opensReasons -> if (showsReasons) "Hide the reasons" else "Show every reason"
                            else -> null
                        },
                        onTap = { tap(named) },
                        // Not the one in the air: its row is how it is followed down.
                        onHide = named.rocket.key?.takeIf { !isShown && !named.row.phase.inFlight }
                            ?.let { { fleet.hideRocket(it) } },
                        onDisconnect = named.rocket.direct?.let { { vibrate(HapticTap.DISCONNECT); fleet.disconnect(it.deviceId) } },
                        onRemove = named.rocket.lost?.let { { fleet.forget(it.deviceId) } },
                    ) {
                        if (isShown) ShownRocketRow(named, heading, speaks, showsReasons)
                        else OtherRocketRow(named, speaks, link)
                    }
                    if (link != null && !isShown) {
                        BesideOrBelow({ Row() }) { Look(link) }
                    } else {
                        Row()
                        if (link != null && underRows == null) Bluetooth(link)
                    }
                    // Another rocket's board can pass a check while this one
                    // is on screen.
                    checklists?.Record(named.rocket, station)
                }
            }
        }
        if (underRows != null) Bluetooth(underRows)
        HorizontalDivider()
        val buttons = @Composable {
            HiddenRocketsButton(hidden.size) { hidden.forEach(fleet::unhideRocket) }
            AddDeviceButton(canAdd, onAdd)
        }
        val stationLost = lost.firstOrNull { it.deviceId == station?.deviceId }
        when {
            station == null -> NoBaseLine(fleet, buttons)
            stationLost != null -> LostLine(stationLost, station.session.displayName, Icons.Filled.CellTower) {
                Look(stationLost)
                buttons()
            }
            else -> BaseLine(station, shown, onBaseStation, buttons)
        }
        HorizontalDivider()
    }

    asking?.let { (target, text) ->
        AlertDialog(
            onDismissRequest = { asking = null },
            title = { Text(RowTap.CONFIRM_TITLE) },
            text = { Text(text) },
            confirmButton = {
                TextButton(onClick = {
                    vibrate(HapticTap.SWITCH_ROCKET)
                    fleet.scopedRockets().firstOrNull { it.id == target }?.let { fleet.show(it) }
                    asking = null
                }) { Text("Switch") }
            },
            dismissButton = { TextButton(onClick = { asking = null }) { Text("Cancel") } },
        )
    }
}

/**
 * The rows as they stand, made anew with every frame of a link, every change in
 * the rockets and boards, and every second: a rocket that has gone quiet sends
 * nothing, and its age still has to count.
 */
@Composable
private fun rememberNamedRows(
    fleet: FleetManager<DeviceSession>,
    displayed: List<RocketSubject>,
    station: FleetDevice<DeviceSession>?,
    rockets: RocketProfileStore,
    syncer: ActiveRocketSyncer?,
    phoneLocation: PhoneLocationManager?,
    lost: List<LostLink<DeviceSession>>,
): List<NamedRow> {
    val known by fleet.knownDevices.devices.collectAsState()
    val fixes by fleet.lastValidRocketFixes.collectAsState()
    val phone = phoneLocation?.location?.collectAsState()?.value
    // Read here only to make the rows anew when they change.  A relayed
    // rocket's frame comes with the roster.
    rockets.rockets.collectAsState().value
    rockets.boards.collectAsState().value
    rockets.profiles.collectAsState().value
    syncer?.attachedTo?.collectAsState()?.value
    syncer?.syncState?.collectAsState()?.value
    displayed.forEach { rocket ->
        rocket.direct?.let {
            key(it.deviceId) {
                it.session.telemetry.collectAsState().value
                // Which firmware its two computers run (`BoardFirmware`).
                it.session.identity.collectAsState().value
            }
        }
    }
    return NamedRow.of(
        displayed, station, known, rockets, syncer, fixes, phone?.let { it.lat to it.lon }, rememberNowMs(), lost,
    )
}

// ── What the rows are drawn with ─────────────────────────────────────────

/** As text on the page. */
@Composable
internal fun StatusLevel.textColor(): Color = when (this) {
    StatusLevel.NEUTRAL -> MaterialTheme.colorScheme.onSurface
    StatusLevel.OK -> TrTheme.colors.rowOk
    StatusLevel.CAUTION -> TrTheme.colors.rowCaution
    StatusLevel.STOP -> TrTheme.colors.rowStop
}

/** Under white text. */
@Composable
private fun StatusLevel.fillColor(): Color = when (this) {
    StatusLevel.NEUTRAL -> TrTheme.colors.verdictIdle
    StatusLevel.OK -> TrTheme.colors.verdictOk
    StatusLevel.CAUTION -> TrTheme.colors.verdictCaution
    StatusLevel.STOP -> TrTheme.colors.verdictStop
}

internal val StatusLevel.icon: ImageVector
    get() = when (this) {
        StatusLevel.NEUTRAL -> Icons.Filled.RemoveCircleOutline
        StatusLevel.OK -> Icons.Filled.CheckCircle
        StatusLevel.CAUTION -> Icons.Filled.Warning
        StatusLevel.STOP -> Icons.Filled.Dangerous
    }

internal fun altitudeText(meters: Double?, units: UnitSystem): String =
    meters?.let { UnitFormatter.altitude(it, units) } ?: "—"

/** Without a sign: an arrow or a word says which way. */
internal fun rateText(mps: Double?, units: UnitSystem): String =
    mps?.let { UnitFormatter.speed(abs(it), units, decimals = 0) } ?: "—"

/** "1840 ft NE". */
private fun PinnedRow.Away.text(units: UnitSystem): String =
    "${UnitFormatter.distance(distanceM, units)} ${DriftCast.compassLabel(bearingDeg)}"

/** "1840 ft · ↑ 312 ft/s". */
private fun PinnedRow.Headline.Flight.text(units: UnitSystem): String =
    "${altitudeText(altitudeM, units)} · ${if ((rateMps ?: 0.0) < 0) "↓" else "↑"} ${rateText(rateMps, units)}"

private val PinnedRow.slots: List<Pair<String, PinnedRow.Slot>>
    get() = listOf("Pyro" to pyro, "Battery" to battery, "GNSS" to gnss, "Log" to log)

/** The whole row for a screen reader. */
private fun NamedRow.spoken(isShown: Boolean, speaks: Boolean, showsReasons: Boolean, units: UnitSystem): String {
    val headline = when (val h = row.headline) {
        is PinnedRow.Headline.Verdict -> h.verdict.headline
        is PinnedRow.Headline.Flight ->
            "${altitudeText(h.altitudeM, units)}, ${if ((h.rateMps ?: 0.0) < 0) "down" else "up"} ${rateText(h.rateMps, units)}"
        is PinnedRow.Headline.Recovery -> "${h.away.text(units)} to Last Fix"
    }
    val phase = row.phase.word.lowercase().replaceFirstChar(Char::uppercase)
    return buildList {
        add(name)
        board?.let(::add)
        if (row.phase != DisplayPhase.POWER_OFF_SENT) add(phase)
        if (row.sim) add(SimBanner.TAG_SPOKEN)
        add(row.age.text)
        add(headline)
        if (rocket.lost != null) add("Bluetooth Lost")
        if (isShown && showsReasons && row.opensReasons) row.verdict.reasons.forEach { add(it.long) }
        if (isShown) row.slots.forEach { (label, slot) -> add("$label ${slot.text}") }
        if (speaks) add("Voice callouts")
    }.joinToString(", ")
}

/** With the largest text sizes nothing is kept to one line: it goes on below. */
@Composable
internal fun textIsLarge(): Boolean = LocalDensity.current.fontScale > 1.3f

/** The word that matters most, in one line: smaller where it does not fit. */
@Composable
internal fun OneLine(text: String, style: TextStyle, modifier: Modifier = Modifier) {
    if (textIsLarge()) return Text(text, modifier, style = style)
    BasicText(
        text, modifier, style = style, maxLines = 1, overflow = TextOverflow.Ellipsis,
        autoSize = TextAutoSize.StepBased(minFontSize = 13.sp, maxFontSize = style.fontSize, stepSize = 0.5.sp),
    )
}

// ── The rockets ──────────────────────────────────────────────────────────

/**
 * One rocket's row: a tap shows it, or why it is not ready; a long press hides
 * or disconnects it, or takes one off whose link has dropped.
 */
@OptIn(ExperimentalFoundationApi::class)
@Composable
private fun RowOfRocket(
    spoken: String,
    isShown: Boolean,
    tapLabel: String?,
    onTap: () -> Unit,
    onHide: (() -> Unit)?,
    onDisconnect: (() -> Unit)?,
    onRemove: (() -> Unit)?,
    content: @Composable () -> Unit,
) {
    var menu by remember { mutableStateOf(false) }
    val hasMenu = onHide != null || onDisconnect != null || onRemove != null
    Box {
        Box(
            Modifier
                .fillMaxWidth()
                .combinedClickable(
                    onClickLabel = tapLabel,
                    onLongClickLabel = if (hasMenu) "More" else null,
                    onLongClick = if (hasMenu) ({ menu = true }) else null,
                    onClick = onTap,
                )
                .semantics { contentDescription = spoken; selected = isShown },
        ) { content() }
        DropdownMenu(expanded = menu, onDismissRequest = { menu = false }) {
            onHide?.let {
                DropdownMenuItem(text = { Text("Hide") }, onClick = { menu = false; it() })
            }
            for ((text, action) in listOf("Disconnect" to onDisconnect, "Remove" to onRemove)) {
                if (action == null) continue
                DropdownMenuItem(
                    text = { Text(text, color = TrTheme.colors.rowStop) },
                    onClick = { menu = false; action() },
                )
            }
        }
    }
}

/** [button] in the line of [row] where the whole of that fits beside it, else under it. */
@Composable
private fun BesideOrBelow(row: @Composable () -> Unit, button: @Composable () -> Unit) = Layout(
    content = { Box { row() }; Box { button() } },
) { (rowPart, buttonPart), constraints ->
    val width = constraints.maxWidth
    val margin = 16.dp.roundToPx()
    val end = buttonPart.measure(constraints.copy(minWidth = 0, minHeight = 0))
    val beside = rowPart.maxIntrinsicWidth(Constraints.Infinity) + end.width + margin <= width
    val main = rowPart.measure(Constraints.fixedWidth(if (beside) width - end.width - margin else width))
    layout(width, if (beside) maxOf(main.height, end.height) else main.height + end.height) {
        main.placeRelative(0, 0)
        end.placeRelative(width - margin - end.width, if (beside) (main.height - end.height) / 2 else main.height)
    }
}

/**
 * The three lines of the rocket whose cards are below. [heading]: which way the
 * phone points; [showsReasons]: every reason of the verdict stands under it.
 */
@Composable
internal fun ShownRocketRow(
    named: NamedRow,
    heading: Double = 0.0,
    speaks: Boolean = false,
    showsReasons: Boolean = false,
) {
    Column(
        Modifier.fillMaxWidth().padding(start = 16.dp, end = 16.dp, top = 5.dp, bottom = 6.dp),
        verticalArrangement = Arrangement.spacedBy(4.dp),
    ) {
        TitleLine(named, named.name, named.board, speaks)
        Headline(named.row, heading, showsReasons)
        if (showsReasons && named.row.opensReasons) {
            Column(
                Modifier.padding(horizontal = 10.dp, vertical = 6.dp),
                verticalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                named.row.verdict.reasons.forEach { reason ->
                    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                        Icon(reason.level.icon, null, Modifier.size(16.dp), tint = reason.level.textColor())
                        Text(reason.long, style = MaterialTheme.typography.bodySmall)
                    }
                }
            }
        }
        SlotLine(named.row.slots)
    }
}

/** Name, board, phase, and at the end how old the data is, with [middle] before it. */
@OptIn(ExperimentalLayoutApi::class)
@Composable
private fun TitleLine(
    named: NamedRow,
    name: String,
    board: String?,
    speaks: Boolean,
    age: PinnedRow.Slot = named.row.age,
    middle: (@Composable () -> Unit)? = null,
) {
    val row = named.row
    val nameStyle = MaterialTheme.typography.titleSmall.copy(fontWeight = FontWeight.Bold)
    val boardStyle = MaterialTheme.typography.bodySmall
    val quiet = MaterialTheme.colorScheme.onSurfaceVariant

    @Composable
    fun Phase() {
        Text(row.phase.word, style = MaterialTheme.typography.labelMedium, fontWeight = FontWeight.SemiBold, maxLines = 1)
        if (row.sim) SimTag()
        if (speaks) Icon(Icons.AutoMirrored.Filled.VolumeUp, null, Modifier.size(14.dp), tint = quiet)
    }

    @Composable
    fun Age() = Text(
        age.text, style = MaterialTheme.typography.labelLarge, fontWeight = FontWeight.SemiBold,
        color = age.level.textColor(), maxLines = 1,
    )

    if (textIsLarge()) {
        FlowRow(horizontalArrangement = Arrangement.spacedBy(8.dp), itemVerticalAlignment = Alignment.CenterVertically) {
            Text(name, style = nameStyle)
            board?.let { Text(it, style = boardStyle, color = quiet) }
            Phase()
            middle?.invoke()
            Age()
        }
        return
    }
    Row(horizontalArrangement = Arrangement.spacedBy(8.dp), verticalAlignment = Alignment.CenterVertically) {
        Row(
            Modifier.weight(1f),
            horizontalArrangement = Arrangement.spacedBy(8.dp),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Text(
                buildAnnotatedString {
                    append(name)
                    // Cut first where there is no room for both.
                    board?.let { withStyle(boardStyle.toSpanStyle() + SpanStyle(color = quiet)) { append("  $it") } }
                },
                Modifier.weight(1f, fill = false), style = nameStyle, maxLines = 1, overflow = TextOverflow.Ellipsis,
            )
            Phase()
        }
        middle?.invoke()
        Age()
    }
}

/** Beside the phase of a rocket whose flight is a simulated one. */
@Composable
private fun SimTag() = Text(
    SimBanner.TAG,
    Modifier
        .background(StatusLevel.CAUTION.fillColor(), RoundedCornerShape(4.dp))
        .padding(horizontal = 5.dp, vertical = 1.dp),
    color = Color.White, style = MaterialTheme.typography.labelSmall, fontWeight = FontWeight.Black, maxLines = 1,
    softWrap = false,
)

/** Line 2, 32 dp tall: the verdict in its colour, the climb, or the way to the rocket. */
@OptIn(ExperimentalLayoutApi::class)
@Composable
private fun Headline(row: PinnedRow, heading: Double, showsReasons: Boolean) {
    val units = LocalUnitSystem.current
    val style = MaterialTheme.typography.titleLarge.copy(
        fontSize = 20.sp, lineHeight = 26.sp, fontWeight = FontWeight.Bold, color = MaterialTheme.colorScheme.onSurface,
    )
    when (val headline = row.headline) {
        is PinnedRow.Headline.Verdict -> {
            val verdict = headline.verdict
            Row(
                Modifier
                    .fillMaxWidth()
                    .heightIn(min = 32.dp)
                    .background(verdict.level.fillColor(), RoundedCornerShape(TrShape.radiusChip))
                    .padding(horizontal = 10.dp),
                horizontalArrangement = Arrangement.spacedBy(8.dp),
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Icon(verdict.level.icon, null, Modifier.size(20.dp), tint = Color.White)
                OneLine(verdict.headline, style.copy(color = Color.White), Modifier.weight(1f))
                if (row.opensReasons) {
                    // The arrow: a tap opens them, right here under the bar.
                    Row(verticalAlignment = Alignment.CenterVertically) {
                        if (verdict.more > 0) {
                            Text(
                                "+${verdict.more}", color = Color.White, style = MaterialTheme.typography.titleSmall,
                                fontWeight = FontWeight.Bold,
                            )
                        }
                        Icon(
                            if (showsReasons) Icons.Filled.KeyboardArrowUp else Icons.Filled.KeyboardArrowDown, null,
                            Modifier.size(20.dp), tint = Color.White,
                        )
                    }
                }
            }
        }
        is PinnedRow.Headline.Flight -> Box(Modifier.heightIn(min = 32.dp), contentAlignment = Alignment.CenterStart) {
            OneLine(headline.text(units), style)
        }
        is PinnedRow.Headline.Recovery -> FlowRow(
            Modifier.heightIn(min = 32.dp),
            horizontalArrangement = Arrangement.spacedBy(8.dp),
            verticalArrangement = Arrangement.Center,
            itemVerticalAlignment = Alignment.CenterVertically,
        ) {
            Icon(
                Icons.Filled.Navigation, null,
                Modifier.size(22.dp).rotate((headline.away.bearingDeg - heading).toFloat()), tint = TrTheme.colors.accent,
            )
            Text(headline.away.text(units), style = style)
            Text(
                "to Last Fix", style = MaterialTheme.typography.bodyMedium,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
            )
        }
    }
}

/** Line 3: side by side, and with larger text or on a narrow phone two in a line, or one. */
@Composable
private fun SlotLine(slots: List<Pair<String, PinnedRow.Slot>>) {
    Layout(
        modifier = Modifier.fillMaxWidth(),
        content = {
            slots.forEach { (label, slot) ->
                Column {
                    Text(
                        label, style = MaterialTheme.typography.labelSmall.copy(lineHeight = 14.sp),
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                    Text(
                        slot.text,
                        style = MaterialTheme.typography.bodySmall.copy(
                            fontSize = 13.sp, lineHeight = 17.sp, fontWeight = FontWeight.SemiBold,
                        ),
                        color = slot.level.textColor(),
                    )
                }
            }
        },
    ) { measurables, constraints ->
        val natural = measurables.map { it.maxIntrinsicWidth(Constraints.Infinity) }
        fun widths(columns: Int) = (0 until columns).map { c -> natural.filterIndexed { i, _ -> i % columns == c }.max() }
        val gap = 8.dp.roundToPx()
        val columns = listOf(4, 2).firstOrNull { widths(it).sum() + gap * (it - 1) <= constraints.maxWidth } ?: 1
        val widths = widths(columns)
        val placed = measurables.map { it.measure(Constraints(maxWidth = constraints.maxWidth)) }.chunked(columns)
        val between = 4.dp.roundToPx()
        layout(constraints.maxWidth, placed.sumOf { line -> line.maxOf { it.height } } + between * (placed.size - 1)) {
            var y = 0
            placed.forEach { line ->
                var x = 0
                line.forEachIndexed { c, slot ->
                    slot.placeRelative(x, y)
                    // All four spread over the line; two stand together.
                    x += widths[c] + if (columns == 4) (constraints.maxWidth - widths.sum()) / 3 else 2 * gap
                }
                y += line.maxOf { it.height } + between
            }
        }
    }
}

/** Any other rocket, in one line.  [lost]: its own link, which dropped. */
@Composable
private fun OtherRocketRow(named: NamedRow, speaks: Boolean, lost: LostLink<DeviceSession>?) {
    val units = LocalUnitSystem.current
    val style = MaterialTheme.typography.labelLarge.copy(fontWeight = FontWeight.SemiBold)
    Box(
        Modifier.fillMaxWidth().heightIn(min = 44.dp).padding(horizontal = 16.dp, vertical = 4.dp),
        contentAlignment = Alignment.CenterStart,
    ) {
        TitleLine(
            named, named.shortName, board = null, speaks, age = lost?.state(rememberNowMs()) ?: named.row.age,
        ) {
            when (val headline = named.row.headline) {
                is PinnedRow.Headline.Verdict -> {
                    val level = headline.verdict.level
                    val color = if (level == StatusLevel.NEUTRAL) MaterialTheme.colorScheme.onSurfaceVariant else level.textColor()
                    Row(
                        horizontalArrangement = Arrangement.spacedBy(4.dp),
                        verticalAlignment = Alignment.CenterVertically,
                    ) {
                        Icon(level.icon, null, Modifier.size(16.dp), tint = color)
                        Text(headline.verdict.brief, style = style, color = color)
                    }
                }
                is PinnedRow.Headline.Flight -> Text(headline.text(units), style = style)
                is PinnedRow.Headline.Recovery -> Text(headline.away.text(units), style = style)
            }
        }
    }
}

/** While the base station has yet to hear the rocket it follows, or any. */
@Composable
private fun ListeningRow(station: FleetDevice<DeviceSession>, knownDevices: KnownDeviceStore) {
    val followed by station.session.focusRocketId.collectAsState()
    val identity by station.session.identity.collectAsState()
    val known by knownDevices.devices.collectAsState()
    Row(
        Modifier.fillMaxWidth().heightIn(min = 44.dp).padding(horizontal = 16.dp, vertical = 4.dp),
        horizontalArrangement = Arrangement.spacedBy(8.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Icon(Icons.Filled.Sensors, null, Modifier.size(18.dp), tint = MaterialTheme.colorScheme.onSurfaceVariant)
        Text(
            followed?.let { "${KnownDeviceStore.heardName(known, identity.networkId, it, name = null)}: Not Heard Yet" }
                ?: "No rocket heard yet",
            style = MaterialTheme.typography.titleSmall,
        )
    }
}

// ── The base station ─────────────────────────────────────────────────────

private val baseLine = Modifier.fillMaxWidth().heightIn(min = 32.dp).padding(horizontal = 16.dp)

/**
 * Where the base station's line will be: Add is how it gets there while the
 * rocket's board stays connected.
 */
@Composable
private fun NoBaseLine(fleet: FleetManager<DeviceSession>, buttons: @Composable () -> Unit) {
    val devices by fleet.devices.collectAsState()
    // A board that has yet to say what it is may be one.
    val known = devices.values.map { it.session.identity.collectAsState().value.deviceType != BleDeviceType.UNKNOWN }
    val quiet = MaterialTheme.colorScheme.onSurfaceVariant
    Row(baseLine, horizontalArrangement = Arrangement.spacedBy(10.dp), verticalAlignment = Alignment.CenterVertically) {
        Icon(Icons.Filled.CellTower, null, Modifier.size(16.dp), tint = quiet)
        Text(
            if (known.all { it }) "No base station connected" else "", Modifier.weight(1f),
            style = MaterialTheme.typography.bodySmall.copy(fontSize = 13.sp, color = quiet),
        )
        buttons()
    }
}

/**
 * The base station in one line: its battery, its own log, whether it hears the
 * rocket that is on screen by its own link, and Add.  Its name opens its own
 * settings and logs, and starts or stops its log: the bar and the page are the
 * rocket's (user, 2026-12-28).
 */
@OptIn(ExperimentalLayoutApi::class)
@Composable
private fun BaseLine(
    station: FleetDevice<DeviceSession>,
    shown: RocketSubject?,
    onPage: (BoardPage) -> Unit,
    buttons: @Composable () -> Unit,
) {
    val telemetry by station.session.telemetry.collectAsState()
    val battery by station.session.baseBattery.collectAsState()
    val storage by station.session.bsStorage.collectAsState()
    val line = BaseStationLine.of(battery, telemetry.bsLoggingActive, telemetry.bsLogSilenceRemainingS, storage)
    val vibrate = rememberHaptics()
    // Its name comes with the identity.
    station.session.identity.collectAsState().value
    val quiet = MaterialTheme.colorScheme.onSurfaceVariant
    val style = MaterialTheme.typography.bodySmall.copy(fontSize = 13.sp, color = quiet)
    val heard = shown?.heardSlot(station, rememberNowMs())

    @Composable
    fun Says() {
        listOfNotNull(line.battery, line.log, heard).forEach {
            // Quiet, unless it says something: what is heard always does.
            val says = it.level != StatusLevel.NEUTRAL || it === heard
            Text(
                it.text, maxLines = 1,
                style = if (says) style.copy(fontWeight = FontWeight.SemiBold, color = it.level.textColor()) else style,
            )
        }
    }

    BoardLine(
        name = { icon ->
            BaseStationName(
                station.session.displayName, style.copy(fontWeight = FontWeight.Bold), icon, onPage,
                logs = telemetry.bsLoggingActive,
                onLog = { vibrate(HapticTap.LOGGING); station.session.sendCommandFrame(Commands.bsLogging(it)) },
            )
        },
        says = { Says() }, buttons,
    )
    // What is wrong with the base station itself. It holds no rocket back.
    line.notes.forEach { note ->
        Row(
            Modifier.fillMaxWidth().padding(horizontal = 16.dp).padding(bottom = 6.dp),
            horizontalArrangement = Arrangement.spacedBy(6.dp), verticalAlignment = Alignment.CenterVertically,
        ) {
            Icon(note.level.icon, null, Modifier.size(18.dp), tint = note.level.textColor())
            Text(note.text, style = style.copy(color = note.level.textColor()))
        }
    }
}

/**
 * A board in one line.  What it says goes on in a second one where the first is
 * too narrow for the whole name beside it.
 */
@OptIn(ExperimentalLayoutApi::class)
@Composable
private fun BoardLine(
    name: @Composable (icon: Boolean) -> Unit,
    says: @Composable () -> Unit,
    buttons: @Composable () -> Unit,
) {
    if (textIsLarge()) {
        FlowRow(
            baseLine, horizontalArrangement = Arrangement.spacedBy(10.dp), itemVerticalAlignment = Alignment.CenterVertically,
        ) {
            name(false)
            says()
            buttons()
        }
        return
    }
    Layout(
        modifier = baseLine,
        content = {
            name(true)
            Row(horizontalArrangement = Arrangement.spacedBy(10.dp)) { says() }
            Row(horizontalArrangement = Arrangement.spacedBy(10.dp), verticalAlignment = Alignment.CenterVertically) {
                buttons()
            }
        },
    ) { (namePart, saysPart, buttonsPart), constraints ->
        val gap = 10.dp.roundToPx()
        val loose = constraints.copy(minWidth = 0, minHeight = 0)
        val says = saysPart.measure(loose)
        val end = buttonsPart.measure(loose)
        val room = (constraints.maxWidth - end.width - gap).coerceAtLeast(0)
        val inOne = namePart.maxIntrinsicWidth(constraints.maxHeight) + gap + says.width <= room
        val name = namePart.measure(loose.copy(maxWidth = if (inOne) room - gap - says.width else room))
        val line = maxOf(constraints.minHeight, maxOf(name.height, end.height))
        layout(constraints.maxWidth, if (inOne) line else line + says.height + 6.dp.roundToPx()) {
            name.placeRelative(0, (line - name.height) / 2)
            if (inOne) says.placeRelative(name.width + gap, (line - says.height) / 2)
            else says.placeRelative(0, line)
            end.placeRelative(constraints.maxWidth - end.width, (line - end.height) / 2)
        }
    }
}

@Composable
private fun BaseStationName(
    name: String, style: TextStyle, icon: Boolean, onPage: (BoardPage) -> Unit,
    logs: Boolean, onLog: (Boolean) -> Unit,
) {
    var open by remember { mutableStateOf(false) }
    Box {
        Row(
            Modifier.clickable(onClickLabel = "Its settings and logs") { open = true }.heightIn(min = 32.dp),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            if (icon) {
                Icon(
                    Icons.Filled.CellTower, null, Modifier.padding(end = 10.dp).size(16.dp), tint = TrTheme.colors.rowCaution,
                )
            }
            Text(name, Modifier.weight(1f, fill = false), style = style, maxLines = 1, overflow = TextOverflow.Ellipsis)
            Icon(Icons.Filled.KeyboardArrowDown, null, Modifier.size(16.dp), tint = style.color)
        }
        DropdownMenu(expanded = open, onDismissRequest = { open = false }) {
            for ((text, page) in listOf("Settings" to BoardPage.SETTINGS, "LoRa Logs" to BoardPage.FILES)) {
                DropdownMenuItem(text = { Text(text) }, onClick = { open = false; onPage(page) })
            }
            DropdownMenuItem(
                text = { Text(if (logs) "Stop base stn log" else "Start base stn log") },
                onClick = { open = false; onLog(!logs) },
            )
        }
    }
}

/**
 * Under what a board said last, its link: since when it is gone, and Reconnect;
 * while the app looks for it, that, and Stop (owner, 2026-12-28).
 */
@Composable
private fun LostLine(
    link: LostLink<DeviceSession>, name: String, icon: ImageVector, buttons: @Composable () -> Unit,
) {
    val quiet = MaterialTheme.colorScheme.onSurfaceVariant
    val style = MaterialTheme.typography.bodySmall.copy(fontSize = 13.sp, color = quiet)
    val state = link.state(rememberNowMs())
    BoardLine(
        name = { withIcon ->
            Row(Modifier.heightIn(min = 32.dp), verticalAlignment = Alignment.CenterVertically) {
                if (withIcon) Icon(icon, null, Modifier.padding(end = 10.dp).size(16.dp), tint = quiet)
                Text(
                    name, style = style.copy(fontWeight = FontWeight.Bold), maxLines = 1, overflow = TextOverflow.Ellipsis,
                )
            }
        },
        says = {
            Text(
                state.text, maxLines = 1,
                style = style.copy(fontWeight = FontWeight.SemiBold, color = state.level.textColor()),
            )
        },
        buttons,
    )
}

/** Reconnect, or Stop while the app looks for the board.  With Bluetooth off only Stop works. */
@Composable
private fun LookButton(link: LostLink<DeviceSession>, canLook: Boolean, onLook: () -> Unit, onStop: () -> Unit) {
    val can = link.isLooking || canLook
    val vibrate = rememberHaptics()
    RowButton(
        if (link.isLooking) LinkLoss.STOP else LinkLoss.RECONNECT,
        if (can) TrTheme.colors.accent else MaterialTheme.colorScheme.onSurfaceVariant,
        onClickLabel = if (link.isLooking) "Stop looking for this board" else "Look for this board until it is back",
        enabled = can,
        onClick = {
            vibrate(if (link.isLooking) HapticTap.STOP_LOOKING else HapticTap.RECONNECT)
            if (link.isLooking) onStop() else onLook()
        },
    )
}

/** Brings back the rows that were hidden. */
@Composable
internal fun HiddenRocketsButton(hidden: Int, onClick: () -> Unit) {
    if (hidden == 0) return
    RowButton("$hidden Hidden", TrTheme.colors.accent, onClickLabel = "Show $hidden Hidden", onClick = onClick)
}

/**
 * Scan, and connect another board while this one stays connected. Greyed out
 * while Bluetooth cannot scan; the reason is on the scanner screen (#1413).
 */
@Composable
internal fun AddDeviceButton(enabled: Boolean, onClick: () -> Unit) = RowButton(
    "+ Add", if (enabled) TrTheme.colors.accent else MaterialTheme.colorScheme.onSurfaceVariant,
    onClickLabel = "Add a device", enabled = enabled, onClick = onClick,
)

@Composable
private fun RowButton(
    text: String,
    color: Color,
    onClickLabel: String,
    enabled: Boolean = true,
    onClick: () -> Unit,
) = Box(
    Modifier.clickable(enabled = enabled, onClickLabel = onClickLabel, onClick = onClick).heightIn(min = 32.dp),
    contentAlignment = Alignment.Center,
) {
    Text(
        text, color = color, style = MaterialTheme.typography.bodySmall.copy(fontSize = 13.sp, fontWeight = FontWeight.Bold),
        maxLines = 1,
    )
}
