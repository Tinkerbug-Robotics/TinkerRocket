package com.tinkerbug.tinkerrocket.app

import androidx.activity.compose.BackHandler
import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ColumnScope
import androidx.compose.foundation.layout.ExperimentalLayoutApi
import androidx.compose.foundation.layout.FlowRow
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.navigationBarsPadding
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.text.BasicText
import androidx.compose.foundation.text.TextAutoSize
import androidx.compose.foundation.text.selection.SelectionContainer
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.BatteryAlert
import androidx.compose.material.icons.filled.ChevronRight
import androidx.compose.material.icons.filled.SignalCellularAlt
import androidx.compose.material.icons.filled.SignalCellularOff
import androidx.compose.material.icons.filled.SyncProblem
import androidx.compose.material.icons.filled.Timer
import androidx.compose.material.icons.filled.Warning
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Card
import androidx.compose.material3.ExperimentalMaterial3Api
import androidx.compose.material3.HorizontalDivider
import androidx.compose.material3.Icon
import androidx.compose.material3.LocalContentColor
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.ModalBottomSheet
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.material3.rememberModalBottomSheetState
import androidx.compose.runtime.Composable
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.alpha
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.platform.LocalDensity
import androidx.compose.ui.semantics.clearAndSetSemantics
import androidx.compose.ui.semantics.heading
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.semantics.stateDescription
import androidx.compose.ui.text.SpanStyle
import androidx.compose.ui.text.buildAnnotatedString
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.text.withStyle
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.tinkerbug.tinkerrocket.app.theme.LocalLinkDropped
import com.tinkerbug.tinkerrocket.app.theme.LocalUnitSystem
import com.tinkerbug.tinkerrocket.app.theme.TrCompactButton
import com.tinkerbug.tinkerrocket.app.theme.TrTheme
import com.tinkerbug.tinkerrocket.app.theme.greyedByDrop
import com.tinkerbug.tinkerrocket.protocol.Commands
import com.tinkerbug.tinkerrocket.protocol.MagCalSubType
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.ArrowText
import com.tinkerbug.tinkerrocket.session.CalibrationSync
import com.tinkerbug.tinkerrocket.session.DashboardSection
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.DisplayPhase
import com.tinkerbug.tinkerrocket.session.DotDetail
import com.tinkerbug.tinkerrocket.session.FirmwareStamp
import com.tinkerbug.tinkerrocket.session.FleetDashboard
import com.tinkerbug.tinkerrocket.session.FleetDevice
import com.tinkerbug.tinkerrocket.session.FleetManager
import com.tinkerbug.tinkerrocket.session.FlightReading
import com.tinkerbug.tinkerrocket.session.FlightSeen
import com.tinkerbug.tinkerrocket.session.GnssReading
import com.tinkerbug.tinkerrocket.session.HapticTap
import com.tinkerbug.tinkerrocket.session.LastValidRocketFix
import com.tinkerbug.tinkerrocket.session.LoraDot
import com.tinkerbug.tinkerrocket.session.PadNotes
import com.tinkerbug.tinkerrocket.session.PadVerdict
import com.tinkerbug.tinkerrocket.session.PinnedRow
import com.tinkerbug.tinkerrocket.session.PyroLadder
import com.tinkerbug.tinkerrocket.session.RelayOrder
import com.tinkerbug.tinkerrocket.session.RocketFreshness
import com.tinkerbug.tinkerrocket.session.RocketKey
import com.tinkerbug.tinkerrocket.session.RocketPlateText
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import com.tinkerbug.tinkerrocket.session.RocketRoster
import com.tinkerbug.tinkerrocket.session.StatusLevel
import com.tinkerbug.tinkerrocket.session.UnitFormatter
import java.util.Locale

/*
 * The cards of the rocket on screen that the pinned rows brought with them: its
 * warnings, Readiness, Flight, Recovery, Position, Recording and the Details
 * page.  Their order is [com.tinkerbug.tinkerrocket.session.DashboardCard]'s.
 * The other cards (Signal, Pyro, Battery, Tools) are in DashboardScreen.kt.
 *
 * iOS twin: DashboardCards.swift.
 */

/**
 * How the cards over the Signal card look, and it: all of it has to be on the
 * first screen of a small phone with two rockets on it (owner, 2026-12-27), so
 * they are close-set.
 */
@Composable
internal fun RocketCard(
    title: String,
    modifier: Modifier = Modifier,
    spacing: Dp = 8.dp,
    content: @Composable ColumnScope.() -> Unit,
) = Card(modifier.fillMaxWidth()) {
    Column(
        Modifier.fillMaxWidth().padding(horizontal = 16.dp, vertical = 12.dp),
        verticalArrangement = Arrangement.spacedBy(spacing),
    ) {
        if (title.isNotEmpty()) Text(title, style = MaterialTheme.typography.titleMedium)
        content()
    }
}

/** What a card says beside its numbers. */
@Composable
private fun QuietText(text: String, modifier: Modifier = Modifier) = Text(
    text, modifier, style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.onSurfaceVariant,
)

// ── Warnings ─────────────────────────────────────────────────────────────

/** One line above the first card. A tap, where it has one, opens what mends it. */
internal class AttentionNote(
    val text: String,
    val icon: ImageVector = Icons.Filled.Warning,
    val level: StatusLevel = StatusLevel.CAUTION,
    val open: (() -> Unit)? = null,
)

/**
 * One of the list's own lines ([PadNotes]).  [settings]: what opens Settings
 * here, null where nothing can.
 */
internal fun AttentionNote(note: PadNotes.Note, settings: (() -> Unit)? = null): AttentionNote =
    AttentionNote(note.text, note.kind.icon, note.level, settings.takeIf { note.opensSettings })

private val PadNotes.Kind.icon: ImageVector
    get() = when (this) {
        PadNotes.Kind.FIRMWARE -> Icons.Filled.SyncProblem
        PadNotes.Kind.LORA_OFF, PadNotes.Kind.NO_REGION, PadNotes.Kind.LOST_ON_CHANNEL, PadNotes.Kind.RADIO_BOARD ->
            Icons.Filled.SignalCellularOff
        PadNotes.Kind.BATTERY, PadNotes.Kind.HOLDUP -> Icons.Filled.BatteryAlert
        PadNotes.Kind.TRIMMED -> Icons.Filled.SignalCellularAlt
        PadNotes.Kind.PACING -> Icons.Filled.Timer
        PadNotes.Kind.PYRO_FAULT, PadNotes.Kind.SELF_POWERED, PadNotes.Kind.TWO_BOARDS, PadNotes.Kind.PYRO_OVERLAP,
        PadNotes.Kind.NOT_CALIBRATED, PadNotes.Kind.FIRMWARE_DIFFERS,
        -> Icons.Filled.Warning
    }

/**
 * Every warning that is not a reason of the verdict, together ([PadNotes]).
 * None of them changes the verdict or keeps a board from arming, and none is
 * red while the verdict judges the board: what is red on the pad is a reason.
 */
@Composable
internal fun AttentionCard(notes: List<AttentionNote>) {
    if (notes.isEmpty()) return
    Column(
        Modifier
            .fillMaxWidth()
            .background(TrTheme.colors.statusWarn.copy(alpha = 0.12f), RoundedCornerShape(10.dp))
            .padding(horizontal = 12.dp, vertical = 10.dp),
        verticalArrangement = Arrangement.spacedBy(8.dp),
    ) {
        notes.forEach { note ->
            val color = note.level.textColor()
            val open = note.open?.takeUnless { LocalLinkDropped.current }
            Row(
                (open?.let { Modifier.clickable(onClick = it) } ?: Modifier.semantics(mergeDescendants = true) {})
                    .fillMaxWidth(),
                horizontalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                Icon(note.icon, null, Modifier.size(18.dp), tint = color)
                Text(note.text, Modifier.weight(1f), color = color, style = MaterialTheme.typography.labelLarge)
                if (open != null) Icon(Icons.Filled.ChevronRight, null, Modifier.size(18.dp), tint = color)
            }
        }
    }
}

// ── On the pad ───────────────────────────────────────────────────────────

/**
 * The subsystems' dots, the checklist's count and whether the board has its
 * rocket's settings.  The verdict and its reasons are in the pinned row, and are
 * not said again (user, 2026-12-28).
 */
@OptIn(ExperimentalLayoutApi::class)
@Composable
internal fun ReadinessCard(
    telemetry: TelemetryData,
    verdict: PadVerdict,
    modifier: Modifier = Modifier,
    relayed: Boolean = false,
    known: PadVerdict.Known = PadVerdict.Known(),
    /** Null: no base station is connected, and the card has no LoRa dot. */
    lora: LoraDot? = null,
    /** The values are the rocket's (`showValueViews`). */
    showsDots: Boolean = true,
    /** Between the frames of a rocket that spaces them out on the ground. */
    pacing: String? = null,
    checklist: @Composable () -> Unit = {},
    settings: @Composable () -> Unit = {},
) {
    RocketCard("", modifier) {
        SideBySide {
            Text("Readiness", style = MaterialTheme.typography.titleMedium)
            checklist()
        }
        BootProgressLine(telemetry)
        // What the row has no room for: of a start-up that failed, what to do.
        verdict.detail?.let { Text(it, style = MaterialTheme.typography.bodySmall) }
        if (showsDots && telemetry.hasSensorHealth) {
            HealthDots(telemetry, relayed, known, lora)
            // It matters under a green verdict. Until then there are reasons to
            // see to first.
            if (relayed && verdict.reasons.isEmpty()) QuietText(PadVerdict.notOverRadio(telemetry))
        }
        if (pacing != null) {
            Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                Icon(Icons.Filled.Timer, null, Modifier.size(16.dp), tint = MaterialTheme.colorScheme.onSurfaceVariant)
                QuietText(pacing)
            }
        }
        settings()
    }
}

/** iOS HealthDotRow.maxPerLine — keeps a line legible on the narrowest phone (#1070). */
private const val HEALTH_DOTS_PER_LINE = 6

/**
 * The sensor-health scorecard's dots (#303).  #1070: WRAP, never scroll.  Six
 * core sensors + Storage + one per configured pyro channel is nine dots on a
 * two-pyro flight, and the trailing ones sat off the right edge of a phone
 * inside a scroll row that gave no hint it could scroll.  Balanced, so nine
 * dots read 5+4 rather than 6+3.
 */
@OptIn(ExperimentalLayoutApi::class)
@Composable
private fun HealthDots(telemetry: TelemetryData, relayed: Boolean, known: PadVerdict.Known, lora: LoraDot?) {
    val board = PadVerdict.healthRows(telemetry, known.pyroSettings)
    val rows = lora?.among(board) ?: board
    // The dot whose page is open, by its name: the page follows the dot, so it
    // shows when what was done about it helped.
    var asked by rememberSaveable { mutableStateOf<String?>(null) }
    asked?.let { name ->
        if (name == LoraDot.NAME) {
            val radio = lora ?: LoraDot.NoBaseStation
            DotDetailSheet(radio.state, radio.detail) { asked = null }
            return@let
        }
        // A channel's own row goes when it is not enabled any more.
        val row = rows.firstOrNull { it.name == name }
            ?: TelemetryData.SensorHealthRow(name, TelemetryData.SensorHealth.OK)
        DotDetailSheet(row.state, DotDetail.of(row, telemetry, relayed, known)) { asked = null }
    }
    val lines = ((rows.size + HEALTH_DOTS_PER_LINE - 1) / HEALTH_DOTS_PER_LINE).coerceAtLeast(1)
    val perLine = ((rows.size + lines - 1) / lines).coerceAtLeast(1)
    Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
        rows.chunked(perLine).forEach { line ->
            FlowRow(
                horizontalArrangement = Arrangement.spacedBy(10.dp),
                verticalArrangement = Arrangement.spacedBy(6.dp),
            ) {
                line.forEach { row ->
                    HealthDot(row.name, row.state, row.detail, if (DotDetail.opens(row)) ({ asked = row.name }) else null)
                }
            }
        }
    }
    // The GNSS board's IMU, while its dot is amber or red: why, in one line
    // under the dots ("gw"; without it, the colour's own line).
    telemetry.gnssImuReasonLine?.let { line ->
        Text(
            line, style = MaterialTheme.typography.bodySmall,
            color = if (telemetry.gnssImuHealth == TelemetryData.SensorHealth.BAD) TrTheme.colors.rowStop
            else TrTheme.colors.rowCaution,
        )
    }
}

/** Why a health dot is not green, what to do, and what it means for the flight. */
@OptIn(ExperimentalMaterial3Api::class)
@Composable
private fun DotDetailSheet(state: TelemetryData.SensorHealth, detail: DotDetail, onDismiss: () -> Unit) =
    ModalBottomSheet(
        onDismissRequest = onDismiss,
        // All of it at once: what it means for the flight is at the end.
        sheetState = rememberModalBottomSheetState(skipPartiallyExpanded = true),
        contentColor = MaterialTheme.colorScheme.onSurface,
    ) { DotDetailPage(state, detail) }

@Composable
internal fun DotDetailPage(state: TelemetryData.SensorHealth, detail: DotDetail) = Column(
    Modifier
        .fillMaxWidth()
        .verticalScroll(rememberScrollState())
        .padding(start = 20.dp, end = 20.dp, bottom = 24.dp),
    verticalArrangement = Arrangement.spacedBy(16.dp),
) {
    Row(
        Modifier.semantics(mergeDescendants = true) {
            heading()
            stateDescription = DotDetail.word(state)
        },
        horizontalArrangement = Arrangement.spacedBy(10.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        HealthMark(state, 16.dp)
        Text(detail.title, style = MaterialTheme.typography.titleLarge, fontWeight = FontWeight.Bold)
    }
    for ((title, text) in listOf(
        DotDetail.WHY_TITLE to detail.why,
        DotDetail.FIX_TITLE to detail.fix,
        DotDetail.flightTitle(state) to detail.flight,
    )) {
        if (text.isEmpty()) continue
        Column(verticalArrangement = Arrangement.spacedBy(4.dp)) {
            Text(title, Modifier.semantics { heading() }, style = MaterialTheme.typography.titleMedium)
            Text(text, style = MaterialTheme.typography.bodyLarge)
        }
    }
}

/**
 * Whether the board has a magnetometer calibration: this phone's own copy of it,
 * or the board's answer when asked; null while neither has said.
 */
@Composable
internal fun rememberMagCalibrated(
    profileStore: RocketProfileStore,
    unitId: String,
    session: DeviceSession,
    syncer: ActiveRocketSyncer?,
    relayed: Boolean,
): Boolean? {
    val boards by profileStore.boards.collectAsState()
    val status by session.magCalStatus.collectAsState()
    val advisory = syncer?.magCalAdvisory?.collectAsState()?.value
    val attached = syncer?.attachedTo?.collectAsState()?.value === session
    return when {
        boards[unitId]?.magCal != null -> true
        relayed -> null
        status?.subType == MagCalSubType.APPLIED -> true
        attached && advisory == CalibrationSync.Advisory.MISSING -> false
        else -> null
    }
}

// ── In the air ───────────────────────────────────────────────────────────

/** "Flight", and beside it the clock from launch. */
@OptIn(ExperimentalLayoutApi::class)
@Composable
internal fun FlightTitle(seen: FlightSeen?, nowMs: Long) = FlowRow(
    horizontalArrangement = Arrangement.spacedBy(10.dp), itemVerticalAlignment = Alignment.CenterVertically,
) {
    Text("Flight", style = MaterialTheme.typography.titleMedium)
    seen?.clock(nowMs)?.let {
        Text(it, style = MaterialTheme.typography.titleMedium, color = MaterialTheme.colorScheme.onSurfaceVariant)
    }
}

/**
 * A line whose place is there before its text is.  [longest]: about as long as
 * it gets, for the rows it takes in large text.
 */
@Composable
private fun HeldLine(
    text: String?,
    longest: String,
    fontWeight: FontWeight? = null,
    alignment: Alignment = Alignment.TopStart,
) = Box(contentAlignment = alignment) {
    Text(longest, Modifier.holdsPlace(), style = MaterialTheme.typography.bodySmall, fontWeight = fontWeight)
    text?.let { Text(it, style = MaterialTheme.typography.bodySmall, fontWeight = fontWeight) }
}

/** Takes its room and is neither seen nor read out (SwiftUI's `hidden()`). */
internal fun Modifier.holdsPlace(): Modifier = alpha(0f).clearAndSetSemantics {}

/**
 * The Flight card ([FlightReading]): two numbers large enough to read at arm's
 * length, and under them the rest.
 *
 * In the air what comes and goes has its place from the launch on, blank until
 * there is something to say, so that no card below moves when it comes (owner,
 * 2026-12-30).  There is room for one line of it over the Signal card, which
 * stays on the first screen: the parachute seen last.  The touchdown stands
 * beside the title, in the place of "Last Values" ([isLast], the link dropped).
 */
@Composable
internal fun FlightCard(
    telemetry: TelemetryData,
    phase: DisplayPhase,
    modifier: Modifier = Modifier,
    isLast: Boolean = false,
    seen: FlightSeen? = null,
    nowMs: Long = 0,
) = RocketCard("", modifier, 8.dp) {
    val reading = FlightReading.of(telemetry, phase, LocalUnitSystem.current)
    val touchdown = seen?.touchdown(nowMs)
    SideBySide {
        FlightTitle(seen, nowMs)
        if (isLast) {
            Text(
                "Last Values", color = TrTheme.colors.rowCaution, fontWeight = FontWeight.SemiBold,
                style = MaterialTheme.typography.bodySmall,
            )
        } else if (phase.inFlight) {
            HeldLine(touchdown, longest = "Touchdown in a Few Seconds", alignment = Alignment.TopEnd)
        }
    }
    if (reading.large.isNotEmpty()) FlightFigureRow(reading.large, large = true)
    if (reading.small.isNotEmpty()) FlightFigureRow(reading.small)
    val canopies = seen?.canopyLines(LocalUnitSystem.current).orEmpty()
    if (phase.inFlight) {
        Column {
            HeldLine(reading.highest, longest = "Max 10000 ft AGL · 548 ft/s, Mach 0.49")
            HeldLine(canopies.lastOrNull(), longest = "Drogue Seen T+2:05 at 10000 ft", fontWeight = FontWeight.SemiBold)
            if (isLast) touchdown?.let { Text(it, style = MaterialTheme.typography.bodySmall) }
        }
    } else if (canopies.isNotEmpty()) {
        // On the ground every parachute is listed.
        Column {
            canopies.forEach {
                Text(it, style = MaterialTheme.typography.bodySmall, fontWeight = FontWeight.SemiBold)
            }
        }
    }
    FlightFlags(telemetry)
}

/** Two numbers side by side, each under its name; one under the other in large text. */
@Composable
internal fun FlightFigureRow(figures: List<FlightReading.Figure>, large: Boolean = false) {
    // Fixed in dp: it is read at arm's length at every text size, and larger
    // still "12,840 ft" would not fit half a phone.
    val digits = with(LocalDensity.current) { 36.dp.toSp() }
    val text = MaterialTheme.typography.bodyLarge.copy(
        color = LocalContentColor.current, fontWeight = if (large) FontWeight.Bold else FontWeight.SemiBold,
        fontFeatureSettings = "tnum",
    )
    val style = if (large) text.copy(fontSize = digits, lineHeight = digits * 1.15f) else text

    @Composable
    fun number(figure: FlightReading.Figure, modifier: Modifier) = Column(
        modifier.semantics(mergeDescendants = true) {}, verticalArrangement = Arrangement.spacedBy(2.dp),
    ) {
        QuietText(figure.label)
        BasicText(
            figure.text, style = style, maxLines = 1,
            autoSize = TextAutoSize.StepBased(minFontSize = style.fontSize * 0.5f, maxFontSize = style.fontSize, stepSize = 0.5.sp),
        )
    }
    if (textIsLarge()) {
        Column(verticalArrangement = Arrangement.spacedBy(8.dp)) { figures.forEach { number(it, Modifier.fillMaxWidth()) } }
    } else {
        Row(horizontalArrangement = Arrangement.spacedBy(12.dp)) { figures.forEach { number(it, Modifier.weight(1f)) } }
    }
}

// ── Where it is ──────────────────────────────────────────────────────────

/** "34.496120, -116.959040", to read out, copy and share. */
@OptIn(ExperimentalLayoutApi::class)
@Composable
internal fun CoordinateLine(latitude: Double, longitude: Double, more: @Composable () -> Unit = {}) {
    val text = RocketPlateText.position(latitude, longitude)
    val actions = positionActions()
    SelectionContainer {
        Text(text, style = MaterialTheme.typography.bodySmall.copy(fontFamily = FontFamily.Monospace))
    }
    FlowRow(
        horizontalArrangement = Arrangement.spacedBy(10.dp), verticalArrangement = Arrangement.spacedBy(8.dp),
    ) {
        TrCompactButton("Copy", TrTheme.colors.accent, { actions.copy(text) }, needsLink = false)
        TrCompactButton("Share", TrTheme.colors.accent, { actions.share(text) }, needsLink = false)
        more()
    }
}

/**
 * Coming down and on the ground: how far, which way, and how old that is.  The
 * arrow is the Signal card's, right below.
 */
@OptIn(ExperimentalLayoutApi::class)
@Composable
internal fun RecoveryCard(
    fix: LastValidRocketFix,
    away: PinnedRow.Away?,
    nowMs: Long,
    modifier: Modifier = Modifier,
    onOpenMap: () -> Unit,
) = RocketCard("", modifier) {
    val ageMs = maxOf(0, nowMs - fix.fixEpochMillis)
    SideBySide {
        Text("Recovery", style = MaterialTheme.typography.titleMedium)
        Text(
            ArrowText.lastFix(ageMs),
            style = MaterialTheme.typography.labelLarge,
            color = if (ageMs > RocketFreshness.LOST_AFTER_MS) TrTheme.colors.rowStop
            else MaterialTheme.colorScheme.onSurfaceVariant,
        )
    }
    if (away != null) {
        FlowRow(horizontalArrangement = Arrangement.spacedBy(12.dp), itemVerticalAlignment = Alignment.Bottom) {
            Text(
                UnitFormatter.distance(away.distanceM, LocalUnitSystem.current),
                style = MaterialTheme.typography.headlineMedium, fontWeight = FontWeight.Bold,
            )
            Text(ArrowText.bearing(away.bearingDeg), style = MaterialTheme.typography.titleMedium)
        }
    }
    // A short word: a second row of buttons pushes the arrow off a small phone's first screen.
    CoordinateLine(fix.latitude, fix.longitude) { TrCompactButton("Map", TrTheme.colors.accent, onOpenMap, needsLink = false) }
}

/**
 * Over a position that the rocket's newest packet does not have any more: how
 * old it is.
 */
@Composable
internal fun LastFixAge(telemetry: TelemetryData, fix: LastValidRocketFix, nowMs: Long) {
    if (LastValidRocketFix.fromTelemetry(telemetry, fix.rocketId, nowMs) != null) return
    Text(
        ArrowText.lastFix(nowMs - fix.fixEpochMillis), color = TrTheme.colors.rowCaution,
        fontWeight = FontWeight.SemiBold, style = MaterialTheme.typography.bodySmall,
    )
}

/**
 * How good the satellite lock is, in the colour of the GNSS dot, then how close,
 * and by which receiver.
 */
@Composable
internal fun GnssLockLine(telemetry: TelemetryData, hadFix: Boolean, receiver: String?, modifier: Modifier = Modifier) {
    val lock = GnssReading.line(telemetry, hadFix)
    val accuracy = telemetry.gnssHAccM?.let { "±${UnitFormatter.distance(it.toDouble(), LocalUnitSystem.current)}" }
    val color = lock.level.textColor()
    Text(
        buildAnnotatedString {
            withStyle(SpanStyle(color = color, fontWeight = FontWeight.SemiBold)) { append(lock.text) }
            listOfNotNull(accuracy, receiver).forEach { append(" · $it") }
        },
        modifier, style = MaterialTheme.typography.bodySmall,
    )
}

/**
 * The receiver's own word on its fix, and the last position.  [receiver]: the
 * one the flight computer found ("u-blox", "mosaic-G5"): a V9 finds its
 * receiver at boot, and this is how the pad sees which.  Only its own words
 * are [faded] with age: the last position is still the one to walk to.
 */
@Composable
internal fun PositionCard(
    telemetry: TelemetryData,
    fix: LastValidRocketFix?,
    receiver: String?,
    faded: Modifier = Modifier,
    nowMs: Long = 0,
    title: String = "Position",
) = RocketCard(title) {
    GnssLockLine(telemetry, hadFix = fix != null, receiver, faded)
    // Before the first fix: what the receiver hears ("gt").
    telemetry.gnssTrackingLine?.let { QuietText(it, faded) }
    fix?.let {
        LastFixAge(telemetry, it, nowMs)
        CoordinateLine(it.latitude, it.longitude)
    }
}

// ── Recording ────────────────────────────────────────────────────────────

/**
 * The camera, the rocket's own log and the base station's: what runs, and the
 * buttons for each.  #390: the camera and the rocket's log go to the rocket of
 * the [section], in the cmd-50 envelope on a relay, with the DESIRED state
 * computed from that rocket's telemetry; a bare toggle inverts whenever the app
 * and the board disagree (a "start" tap stopping the camera, bench 2026-08-16).
 * The base station's log (cmd 46) never uplinks: it is its own CSV.
 */
@OptIn(ExperimentalLayoutApi::class)
@Composable
internal fun RecordingCard(session: DeviceSession, telemetry: TelemetryData, section: DashboardSection?) =
    RocketCard("Recording") {
        val tr = TrTheme.colors
        val vibrate = rememberHaptics()
        val relayed = session.isBaseStation
        // A relayed rocket names no board, so on a base station link the
        // edition decides (AppFeatures with a null board).
        val showsCamera = rememberFeatures(session).camera
        // Without a section (a base station still searching) the focus decides,
        // and with no focus there is no rocket to command.
        val focus by session.focusRocketId.collectAsState()
        val followed = focus
        val send: ((ByteArray) -> Unit)? = when {
            section != null -> { inner -> section.send(inner) }
            !relayed -> { inner -> session.sendCommandFrame(inner) }
            followed != null -> { inner -> session.sendCommandFrame(Commands.relayToRocket(followed, inner)) }
            else -> null
        }
        val camera = telemetry.cameraRecording
        val log = telemetry.rocketLoggingActive
        val baseLog = telemetry.bsLoggingActive
        val canSend = send != null && !LocalLinkDropped.current
        val orders by session.relayOrders.collectAsState()

        FlowRow(Modifier.greyedByDrop(), horizontalArrangement = Arrangement.spacedBy(20.dp)) {
            if (showsCamera) StatusBadge("Camera", camera, on = "Recording")
            StatusBadge("Rocket Log", log)
            if (relayed) StatusBadge("Base Stn Log", baseLog)
        }
        if (telemetry.activeFile.isNotEmpty()) QuietText("File: ${telemetry.activeFile}")
        // The base station closes its log after a silence: an imminent close is
        // exactly what the operator needs to catch mid-flight.
        val remaining = telemetry.bsLogSilenceRemainingS.takeUnless { LocalLinkDropped.current }
        if (relayed && baseLog && remaining != null) {
            Text(
                String.format(Locale.ROOT, "Auto-close in %d:%02d", remaining / 60, remaining % 60),
                style = MaterialTheme.typography.bodySmall,
                color = when {
                    remaining > 60 -> tr.rowOk
                    remaining > 10 -> tr.rowCaution
                    else -> tr.rowStop
                },
            )
        }
        // Boards with a camera port only (AppFeatures.camera).
        if (showsCamera) {
            Button(
                onClick = {
                    vibrate(HapticTap.CAMERA)
                    send?.invoke(Commands.cameraToggleWithState(!camera))
                    session.noteRelayOrder(RelayOrder.Kind.CAMERA, on = !camera)
                },
                enabled = canSend,
                modifier = Modifier.fillMaxWidth(),
            ) { Text(if (camera) "Stop camera" else "Start camera") }
            RelayOrderLine(orders[RelayOrder.Kind.CAMERA])
        }
        Button(
            onClick = {
                vibrate(HapticTap.LOGGING)
                send?.invoke(Commands.toggleLoggingWithState(!log))
                session.noteRelayOrder(RelayOrder.Kind.ROCKET_LOG, on = !log)
            },
            enabled = canSend,
            modifier = Modifier.fillMaxWidth(),
            colors = ButtonDefaults.buttonColors(containerColor = if (log) tr.verdictStop else tr.verdictCaution),
            // Which of the two, also where the base station's has no button here
            // (user, 2026-12-28).
        ) { Text(if (log) "Stop rocket log" else "Start rocket log") }
        RelayOrderLine(orders[RelayOrder.Kind.ROCKET_LOG])
        // Beside a rocket on its own link it is in the menu of the base
        // station's line (BaseStationName).
        if (relayed) {
            Button(
                onClick = { vibrate(HapticTap.LOGGING); session.sendCommandFrame(Commands.bsLogging(!baseLog)) },
                modifier = Modifier.fillMaxWidth(),
                enabled = !LocalLinkDropped.current,
            ) { Text(if (baseLog) "Stop base stn log" else "Start base stn log") }
        }
    }

/**
 * Under a button whose command goes through a base station: that the rocket has
 * yet to be seen doing it, or that it did not ([RelayOrder]).  Nothing once done.
 */
@Composable
private fun RelayOrderLine(order: RelayOrder.Open?) {
    val line = order?.line ?: return
    if (line.level != StatusLevel.CAUTION) return QuietText(line.text)
    Text(line.text, style = MaterialTheme.typography.bodySmall, color = TrTheme.colors.rowCaution)
}

/** What a recording does, in words: its colour only repeats them. */
@Composable
private fun StatusBadge(label: String, active: Boolean, on: String = "On") =
    Column(Modifier.semantics(mergeDescendants = true) {}) {
        QuietText(label)
        Text(
            if (active) on else "Off", style = MaterialTheme.typography.bodyMedium, fontWeight = FontWeight.SemiBold,
            color = if (active) TrTheme.colors.rowOk else MaterialTheme.colorScheme.onSurface,
        )
    }

// ── After Power off ──────────────────────────────────────────────────────

/**
 * After a confirmed Power off, until live Bluetooth data says how it went: the
 * card without its tiles, since nobody has seen the board since.
 */
@Composable
internal fun PyroNotKnownCard(ladder: PyroLadder) = RocketCard(ladder.title, spacing = 6.dp) { PyroLadderLines(ladder) }

/** The lines under the pyro card's title: red and orange ones stand out, the rest is quiet. */
@Composable
internal fun PyroLadderLines(ladder: PyroLadder) = ladder.lines.forEach { line ->
    when (line.level) {
        StatusLevel.STOP, StatusLevel.CAUTION -> Text(
            line.text, style = MaterialTheme.typography.bodyMedium, fontWeight = FontWeight.SemiBold,
            color = if (line.level == StatusLevel.STOP) TrTheme.colors.rowStop else TrTheme.colors.rowCaution,
        )
        StatusLevel.NEUTRAL, StatusLevel.OK -> QuietText(line.text)
    }
}

// ── Details ──────────────────────────────────────────────────────────────

/** The way to [RocketDetailsScreen]. */
@Composable
internal fun DetailsRow(onOpen: () -> Unit) = RocketCard("", Modifier.clickable(onClick = onOpen)) {
    Row(verticalAlignment = Alignment.CenterVertically) {
        Column(Modifier.weight(1f), verticalArrangement = Arrangement.spacedBy(2.dp)) {
            Text("Details", style = MaterialTheme.typography.titleMedium)
            QuietText("Motion, radio, data rates and firmware")
        }
        Icon(Icons.Filled.ChevronRight, null, tint = MaterialTheme.colorScheme.onSurfaceVariant)
    }
}

/**
 * The numbers that a flyer rarely reads, one tap from the dashboard: motion,
 * radio, data rates, the firmware's own words.
 *
 * [header]: the rocket and the board, on a direct link.
 */
@Composable
internal fun RocketDetailsScreen(
    fleet: FleetManager<DeviceSession>,
    device: FleetDevice<DeviceSession>,
    onBack: () -> Unit,
    header: @Composable () -> Unit,
) {
    BackHandler(onBack = onBack)
    val session = device.session
    val relayed = session.isBaseStation
    val telemetry by session.telemetry.collectAsState()
    val identity by session.identity.collectAsState()
    val directName by session.imuOrientationName.collectAsState()
    val directMode by session.imuOrientationMode.collectAsState()
    val devices by fleet.devices.collectAsState()
    val foregroundId by fleet.foregroundBSID.collectAsState()
    val station = if (relayed) device else FleetDashboard.foregroundBaseStation(devices.values, foregroundId)
    Column(
        Modifier.fillMaxSize().verticalScroll(rememberScrollState()).navigationBarsPadding().padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(12.dp),
    ) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            TextButton(onClick = onBack) { Text("← Dashboard") }
            Text("Details", style = MaterialTheme.typography.titleLarge)
        }
        if (!relayed) header()
        LinkAndFirmware(fleet, device, telemetry)
        MotionCard(telemetry)
        // The orientation is picked strictly by link type: the relayed flags2
        // "imo", or the imu_orient config readback.
        ImuCard(
            telemetry, relayed,
            orientationName = if (relayed) telemetry.relayedOrientationName else directName,
            orientationMode = if (relayed) telemetry.relayedOrientationMode else directMode,
        )
        if (relayed) {
            // #1093: a degrading link shows in the SNR before the RSSI.
            RocketCard("LoRa signal") {
                Row(horizontalArrangement = Arrangement.spacedBy(20.dp)) {
                    DiagStat("RSSI", telemetry.rssi?.let { String.format(Locale.ROOT, "%.0f dBm", it) } ?: "N/A")
                    DiagStat("SNR", telemetry.snr?.let { String.format(Locale.ROOT, "%.1f dB", it) } ?: "N/A")
                }
            }
        }
        val fixes by fleet.lastValidRocketFixes.collectAsState()
        val linkFix by session.lastValidRocketFix.collectAsState()
        val focus by session.focusRocketId.collectAsState()
        val key = if (relayed) focus?.let { RocketKey(identity.networkId ?: 0, it) }
        else identity.rocketId?.let { RocketKey(identity.networkId ?: 0, it) }
        PositionCard(
            telemetry, fix = key?.let(fixes::get) ?: linkFix?.takeIf { !relayed || it.rocketId == focus },
            receiver = if (relayed) null else identity.fcGnss, nowMs = rememberNowMs(), title = "GNSS",
        )
        BatteryCard(telemetry, DisplayPhase.of(telemetry, relayed), station?.session, exact = true)
        if (!relayed) LinkDiagnosticsCard(telemetry)
    }
}

/** The Flight card's four numbers, and which way the rocket points. */
@Composable
private fun MotionCard(telemetry: TelemetryData) = RocketCard("Flight", spacing = 10.dp) {
    FlightReading.all(telemetry, LocalUnitSystem.current).chunked(2).forEach { FlightFigureRow(it) }
    HorizontalDivider()
    val style = MaterialTheme.typography.bodySmall

    @Composable
    fun row(label: String, values: List<String>, font: FontFamily?, color: Color) = Row(Modifier.fillMaxWidth()) {
        Text(label, Modifier.width(70.dp), style = style)
        values.forEach {
            Text(it, Modifier.weight(1f), color = color, fontFamily = font, textAlign = TextAlign.Center, style = style)
        }
    }
    row("", listOf("Roll", "Pitch", "Yaw"), null, MaterialTheme.colorScheme.onSurfaceVariant)
    row(
        "Attitude",
        listOf(telemetry.roll, telemetry.pitch, telemetry.yaw)
            // #1093: match iOS attitude precision (one decimal).
            .map { v -> v?.let { String.format(Locale.ROOT, "%.1f°", it) } ?: "—" },
        FontFamily.Monospace, Color.Unspecified,
    )
}

/** Which link the values come by, and what the boards run. */
@Composable
private fun LinkAndFirmware(
    fleet: FleetManager<DeviceSession>,
    device: FleetDevice<DeviceSession>,
    telemetry: TelemetryData,
) = RocketCard("Link and firmware", spacing = 6.dp) {
    val session = device.session
    val relayed = session.isBaseStation
    val nowMs = rememberNowMs()
    val devices by fleet.devices.collectAsState()
    val known by fleet.knownDevices.devices.collectAsState()
    val identity by session.identity.collectAsState()
    val config by session.rocketConfig.collectAsState()
    val focus by session.focusRocketId.collectAsState()
    val lost by fleet.lostLinks.collectAsState()
    val subject = RocketRoster.build(devices.values, known, lost).firstOrNull { rocket ->
        if (relayed) rocket.relays.any { it.baseStation.deviceId == device.deviceId && it.remote.rocketId == focus }
        else (rocket.direct ?: rocket.lost)?.deviceId == device.deviceId
    }
    // A relayed board's record is from its last Bluetooth link.
    val record = subject?.takeIf { relayed }?.let { FirmwareStamp.record(it, known, nowMs) }
    val lines = listOfNotNull(
        subject?.let { FleetDashboard.sourceLine(it, nowMs, record?.lastSeenEpochMillis) },
        record?.let { "Settings as last confirmed over Bluetooth" },
        "Firmware state: ${telemetry.state}",
        hopText(relayed, config?.loraHopDisabled == false, telemetry.hopChannel, telemetry.state),
    )
    lines.forEach { Text(it, style = MaterialTheme.typography.bodySmall) }
    val versions = if (relayed) {
        listOfNotNull(record?.let(FirmwareStamp::identityLine))
    } else {
        listOf("Out computer" to identity.firmwareVersion, "Flight computer" to identity.fcFirmwareVersion)
            .filter { it.second.isNotEmpty() }.map { (board, version) -> "$board $version" }
    }
    versions.forEach { QuietText(it) }
}

/**
 * What the hop schedule of a relayed rocket is doing; null while hopping is off (iOS `hopBadge`).
 * Never "armed": that word is the pyro state's alone (docs/glossary.md).
 */
internal fun hopText(relayed: Boolean, hopModeOn: Boolean, hopChannel: Int?, state: String): String? = when {
    !relayed || !hopModeOn -> null
    state !in setOf("PRELAUNCH", "INFLIGHT", "LANDED") -> HOP_WAITING
    hopChannel != null -> "Frequency Hopping · Channel $hopChannel"
    else -> "Hopping — engaging…"
}

/**
 * READY, which the phase word shows as ON PAD too: the rocket starts to hop when it has finished its
 * checks (the pad verdict's "finishing checks"), mostly a wait for GNSS.
 */
internal const val HOP_WAITING: String = "Hopping not started — starts when the checks finish"
