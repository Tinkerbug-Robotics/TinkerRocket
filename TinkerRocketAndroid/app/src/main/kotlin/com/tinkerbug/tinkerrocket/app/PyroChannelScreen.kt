package com.tinkerbug.tinkerrocket.app

import androidx.activity.compose.BackHandler
import androidx.compose.foundation.clickable
import androidx.compose.foundation.gestures.detectTapGestures
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.FlowRow
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.imePadding
import androidx.compose.foundation.layout.navigationBarsPadding
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.statusBarsPadding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.text.KeyboardActions
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Card
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.Stable
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.key
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.runtime.staticCompositionLocalOf
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.platform.LocalFocusManager
import androidx.compose.ui.semantics.clearAndSetSemantics
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.ImeAction
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.unit.dp
import com.tinkerbug.tinkerrocket.app.theme.LocalUnitSystem
import com.tinkerbug.tinkerrocket.app.theme.TrPyroContinuityBadge
import com.tinkerbug.tinkerrocket.app.theme.TrTheme
import com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig
import com.tinkerbug.tinkerrocket.protocol.PyroContinuity
import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.session.AboveApogee
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.FleetManager
import com.tinkerbug.tinkerrocket.session.HapticTap
import com.tinkerbug.tinkerrocket.session.KnownDeviceStore
import com.tinkerbug.tinkerrocket.session.PyroChannelDraft
import com.tinkerbug.tinkerrocket.session.PyroChannelText
import com.tinkerbug.tinkerrocket.session.PyroDelivery
import com.tinkerbug.tinkerrocket.session.PyroHeld
import com.tinkerbug.tinkerrocket.session.PyroReading
import com.tinkerbug.tinkerrocket.session.PyroRocket
import com.tinkerbug.tinkerrocket.session.PyroTestBlock
import com.tinkerbug.tinkerrocket.session.PyroTestTarget
import com.tinkerbug.tinkerrocket.session.PyroTestText
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import com.tinkerbug.tinkerrocket.session.UnitFormatter
import com.tinkerbug.tinkerrocket.session.UnitSystem
import com.tinkerbug.tinkerrocket.session.pyroDelivery
import com.tinkerbug.tinkerrocket.session.pyroRocket
import com.tinkerbug.tinkerrocket.session.pyroTestBlockFlow
import java.util.UUID
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.flow.combine
import kotlinx.coroutines.flow.distinctUntilChanged
import kotlinx.coroutines.flow.map
import kotlinx.coroutines.launch

/**
 * The page of one pyro channel that is open, and what is typed on it (iOS
 * `PyroChannelView`).  The app holds it, not the dashboard or Settings, and
 * not the activity: those go when a link drops or the phone is turned, and what
 * is typed would go with them without a question.
 */
@Stable
class PyroChannelPage {
    /**
     * [rocketId]: of a rocket's own settings, whatever is connected; null, the
     * rocket that the board [unitId] flies in.
     */
    internal class Open(val channel: Int, val unitId: String?, val rocketId: UUID?, val onSaved: () -> Unit)

    internal var open: Open? by mutableStateOf(null)
        private set

    /** What is typed, and the rocket it is for.  Null until the board has reported its channels. */
    internal var typed: Pair<UUID, PyroChannelDraft>? by mutableStateOf(null)

    val isOpen: Boolean get() = open != null

    fun open(channel: Int, unitId: String?, rocketId: UUID? = null, onSaved: () -> Unit = {}) {
        typed = null
        open = Open(channel, unitId, rocketId, onSaved)
    }

    fun close() {
        open = null
        typed = null
    }
}

/** Where a channel's tile and its row in Settings open the page; null: nowhere. */
val LocalPyroChannelPage = staticCompositionLocalOf<PyroChannelPage?> { null }

/** Of what lies under the open page: not read out. */
internal fun Modifier.coveredBy(page: PyroChannelPage): Modifier =
    if (page.isOpen) clearAndSetSemantics {} else this

/**
 * The open page, over the whole screen.  [links]: the flight computers
 * connected directly, by hardware ID; a reconnect brings a new one, and what is
 * typed stays.
 */
@Composable
internal fun PyroChannelPageHost(
    page: PyroChannelPage,
    fleet: FleetManager<DeviceSession>,
    store: RocketProfileStore,
    syncer: ActiveRocketSyncer,
    known: KnownDeviceStore,
    fleetScope: CoroutineScope,
    links: Map<String, DeviceSession>,
) {
    val open = page.open ?: return
    Surface(Modifier.fillMaxSize()) {
        Box(Modifier.clearOfTheSides()) {
            key(open) { PyroChannelScreen(page, open, fleet, store, syncer, known, fleetScope, open.unitId?.let(links::get)) }
        }
    }
}

/**
 * One pyro channel, with ✕ and Save: it changes only on Save (owner,
 * 2026-12-28; docs/design-language.md, "Commit discipline").  The syncer sends
 * the board what it is then owed.
 */
@Composable
private fun PyroChannelScreen(
    page: PyroChannelPage,
    open: PyroChannelPage.Open,
    fleet: FleetManager<DeviceSession>,
    store: RocketProfileStore,
    syncer: ActiveRocketSyncer,
    known: KnownDeviceStore,
    fleetScope: CoroutineScope,
    session: DeviceSession?,
) {
    val channel = open.channel
    // A test fire keeps the link it was started on: it must not go on over
    // another one (#292).
    var test by remember { mutableStateOf<PyroTestRun?>(null) }
    test?.let { run ->
        Column(Modifier.fillMaxSize().statusBarsPadding()) {
            PyroTestFireScreen(run.session, run.target, onClose = { test = null })
        }
        return
    }

    val units = LocalUnitSystem.current
    val boards by store.boards.collectAsState()
    val profiles by store.profiles.collectAsState()
    val rockets by store.rockets.collectAsState()
    val knownList by known.devices.collectAsState()
    val rocketId = open.rocketId ?: open.unitId?.let { boards[it]?.rocketId }
    val settings = profiles.firstOrNull { it.id == rocketId }
    val channels = settings?.pyroChannels
    val isSet = settings != null && ConfigGroup.PYRO in settings.ownedGroups
    // Until the board has reported its channels they may still change.
    val ready = session == null || rememberMatchedPyroRocketId(syncer, session) == rocketId
    val draft = page.typed?.takeIf { it.first == rocketId }?.second

    // The rocket's channel into the fields, and again when it changes.  Not
    // over what was typed.
    LaunchedEffect(rocketId, ready, channels, isSet) {
        if (rocketId == null || channels == null || !ready || draft?.hasChanges == true) return@LaunchedEffect
        page.typed = rocketId to PyroChannelDraft(channels[channel - 1], isSet, units)
    }
    LaunchedEffect(units) { page.typed = page.typed?.let { (id, typed) -> id to typed.showIn(units) } }

    val focus = LocalFocusManager.current
    val vibrate = rememberHaptics()
    // Whatever was typed in under the page.
    LaunchedEffect(Unit) { focus.clearFocus() }
    var asking by remember { mutableStateOf(false) }
    // Both read what is typed when they run, and are called from lambdas: two
    // `::leave` are equal whatever they captured, so Compose keeps the first.
    fun leave() {
        focus.clearFocus()
        if (page.typed?.second?.hasChanges == true) asking = true else page.close()
    }
    fun save() {
        val (rocket, edits) = page.typed ?: return
        val edited = edits.takeIf { rocket == rocketId && it.canSave }?.channel ?: return
        vibrate(HapticTap.PYRO_SAVE)
        // Saving states all four channels, so they become the rocket's own.
        fleetScope.launch {
            store.edit(rocket, own = setOf(ConfigGroup.PYRO)) { s ->
                s.withPyroChannels(s.pyroChannels.mapIndexed { i, c -> if (i == channel - 1) edited else c })
            }
        }
        open.onSaved()
        page.close()
    }
    BackHandler { leave() }

    val held = session?.let { rememberPyroHeld(it, channel, units) }
    Column(Modifier.fillMaxSize().statusBarsPadding().imePadding()) {
        Row(Modifier.fillMaxWidth().padding(horizontal = 4.dp), verticalAlignment = Alignment.CenterVertically) {
            TextButton(onClick = { leave() }, Modifier.semantics { contentDescription = "Cancel" }) {
                Text("✕", style = MaterialTheme.typography.titleLarge)
            }
            Text(
                listOfNotNull(PyroChannelText.title(channel), rockets.firstOrNull { it.id == rocketId }?.name).joinToString(" · "),
                Modifier.weight(1f), style = MaterialTheme.typography.titleLarge,
            )
            TextButton(onClick = { save() }, enabled = draft?.canSave == true) { Text(PyroChannelText.SAVE) }
        }
        Column(
            Modifier.weight(1f).fillMaxWidth()
                .pointerInput(Unit) { detectTapGestures(onTap = { focus.clearFocus() }) }
                .verticalScroll(rememberScrollState()).navigationBarsPadding().padding(16.dp),
            verticalArrangement = Arrangement.spacedBy(10.dp),
        ) {
            ChangesUnsavedLine(store)
            if (draft == null) {
                SettingsCaption(waitingText(session, syncer, known, matchedToRocket = ready))
                return@Column
            }
            PyroChannelFields(draft, rockets.firstOrNull { it.id == rocketId }?.apogeeAglFt) { edited ->
                page.typed = rocketId!! to edited
            }
            held?.let { SettingsCaption(it.line) }
            if (session == null && open.rocketId == null && open.unitId != null) {
                SettingsCaption(PyroChannelText.notConnected(boardName(open.unitId, knownList)))
            }
            // Another enabled channel with a trigger the rocket refuses.  This
            // one can be saved all the same: with two such channels each would
            // wait for the other.
            (1..4).firstOrNull { it != channel && channels?.get(it - 1)?.let { c -> PyroTriggerRule.anyRefused(listOf(c)) } == true }
                ?.let { RefusedLine(PyroChannelText.otherRefused(it)) }
            // A test fires what the board holds, whatever is typed here.
            if (session != null) {
                PyroTestControls(session, rememberPyroRocket(fleet, session, store, syncer), channel) { test = it }
            }
        }
    }

    if (asking) {
        val canSave = draft?.canSave == true
        AlertDialog(
            onDismissRequest = { asking = false },
            title = {
                Text(if (canSave) PyroChannelText.leaveTitle(channel) else PyroChannelText.discardTitle(channel))
            },
            text = { Text(PyroChannelText.leaveMessage(channel, held)) },
            confirmButton = {
                if (canSave) TextButton(onClick = { asking = false; save() }) { Text(PyroChannelText.SAVE) }
            },
            dismissButton = {
                TextButton(onClick = page::close) {
                    Text(PyroChannelText.DISCARD, color = MaterialTheme.colorScheme.error)
                }
                TextButton(onClick = { asking = false }) { Text(PyroChannelText.KEEP_EDITING) }
            },
        )
    }
}

/** Why the channel is not there yet. */
@Composable
private fun waitingText(
    session: DeviceSession?, syncer: ActiveRocketSyncer, known: KnownDeviceStore, matchedToRocket: Boolean,
): String {
    val reading = SyncState.Reading.text.orEmpty()
    if (session == null || matchedToRocket) return reading
    return when (val state = rememberSyncState(syncer, session, known)) {
        SyncState.Synced -> reading
        else -> state.text ?: reading
    }
}

/** What the flight computer on [session] has for [channel]; null before it has reported. */
@Composable
private fun rememberPyroHeld(session: DeviceSession, channel: Int, units: UnitSystem): PyroHeld? {
    val report by session.rocketConfig.collectAsState()
    val poweredOn by remember(session) { session.telemetry.map { it.pwrPinOn }.distinctUntilChanged() }
        .collectAsState(initial = session.telemetry.value.pwrPinOn)
    return report?.let { PyroHeld.of(it, channel, poweredOn, units) }
}

// ── The fields ───────────────────────────────────────────────────────────

@Composable
private fun PyroChannelFields(
    draft: PyroChannelDraft,
    /** How high the rocket is expected to fly. */
    apogeeFt: Double?,
    onEdit: (PyroChannelDraft) -> Unit,
) = PageCard {
    ToggleRow("Enabled", draft.enabled) { onEdit(draft.enabled(it)) }
    if (!draft.enabled) return@PageCard
    // Four triggers do not fit a segmented row, so a menu.
    DropdownField("Trigger", PyroTriggerRule.MODE_NAMES, draft.mode, { onEdit(draft.pick(it)) }, Modifier.fillMaxWidth())
    val altitude = UnitFormatter.altitudeUnit(draft.units)
    val delayUnit = when (draft.mode) {
        PyroTriggerRule.MODE_TIME_AFTER_LAUNCH -> "s after launch"
        PyroTriggerRule.MODE_TIME_AFTER_BURNOUT -> "s after burnout"
        else -> "s after apogee"
    }
    DraftField(
        PyroTriggerRule.valueLabel(draft.mode, draft.untilOn), draft.value, draft.valueRange,
        unit = if (PyroTriggerRule.isTime(draft.mode)) delayUnit else "$altitude on descent",
        help = PyroTriggerRule.triggerHelp(draft.mode, draft.untilOn),
    ) { onEdit(draft.value(it)) }
    AboveApogee.editorLine(draft.channel, apogeeFt, draft.units)?.let {
        Text(it, style = MaterialTheme.typography.bodySmall, color = TrTheme.colors.rowCaution)
    }
    if (!draft.isAscent) return@PageCard
    // Staging / air start: the channel's limits (owner, 2026-12-06).  The one
    // that is latched over the whole flight comes first.
    DraftField("Max tilt since launch (°)", draft.tiltEver, draft.tiltEverRange, whole = true) { onEdit(draft.tiltEver(it)) }
    DraftField("Max tilt when it fires (°)", draft.tilt, draft.tiltRange, whole = true) { onEdit(draft.tilt(it)) }
    DraftField("Min height AGL ($altitude)", draft.minHeight, draft.minHeightRange) { onEdit(draft.minHeight(it)) }
    DraftField("Min climb rate ($altitude/s)", draft.minClimb, draft.minClimbRange) { onEdit(draft.minClimb(it)) }
    ToggleRow("Delay until predicted tilt", draft.untilOn) { onEdit(draft.until(it)) }
    if (draft.untilOn) {
        DraftField(
            "Predicted tilt (°)", draft.untilTilt, draft.untilTiltRange, whole = true,
            help = PyroTriggerRule.UNTIL_TILT_CAPTION,
        ) { onEdit(draft.untilTilt(it)) }
        DraftField(
            "Max delay", draft.untilMax, draft.untilMaxRange, unit = delayUnit,
            help = PyroTriggerRule.UNTIL_MAX_DELAY_CAPTION,
        ) { onEdit(draft.untilMax(it)) }
    }
    SettingsCaption(PyroTriggerRule.ASCENT_EXPLANATION)
}

@Composable
private fun PageCard(content: @Composable () -> Unit) = Card {
    Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) { content() }
}

/** A number, and under it what the rocket accepts, red while it holds Save off. */
@Composable
private fun DraftField(
    label: String,
    text: String,
    range: PyroChannelDraft.RangeLine,
    unit: String? = null,
    whole: Boolean = false,
    help: String? = null,
    onType: (String) -> Unit,
) = Column(verticalArrangement = Arrangement.spacedBy(2.dp)) {
    val focus = LocalFocusManager.current
    Row(horizontalArrangement = Arrangement.spacedBy(8.dp), verticalAlignment = Alignment.CenterVertically) {
        OutlinedTextField(
            value = text,
            onValueChange = onType,
            modifier = Modifier.weight(1f),
            label = { Text(label) },
            isError = !range.accepted,
            singleLine = true,
            keyboardOptions = KeyboardOptions(
                keyboardType = if (whole) KeyboardType.Number else KeyboardType.Decimal, imeAction = ImeAction.Done,
            ),
            keyboardActions = KeyboardActions(onDone = { focus.clearFocus() }),
        )
        if (unit != null) ValueUnit(unit)
    }
    if (help != null) SettingsCaption(help)
    if (range.accepted) SettingsCaption(range.text) else RefusedLine(range.text)
}

// ── The rows in Settings ─────────────────────────────────────────────────

/** The rocket's four channels, each row opening its page. */
@Composable
internal fun PyroChannelRows(channels: List<PyroChannelConfig>, delivery: PyroDelivery?, onOpen: (Int) -> Unit) {
    val units = LocalUnitSystem.current
    Rows {
        channels.forEachIndexed { i, c ->
            ValueRow(
                PyroChannelText.title(i + 1),
                if (c.enabled) UnitFormatter.pyroTrigger(c.mode, c.value, units) else PyroHeld.DISABLED,
                refused = PyroTriggerRule.anyRefused(listOf(c)),
            ) { onOpen(i + 1) }
        }
    }
    delivery?.let { PyroDeliveryLine(it) }
}

@Composable
internal fun PyroDeliveryLine(delivery: PyroDelivery) = when (delivery) {
    PyroDelivery.OnBoard -> Text(
        "✓ ${delivery.text}", style = MaterialTheme.typography.bodySmall, color = TrTheme.colors.statusOk,
    )
    PyroDelivery.Sending, is PyroDelivery.Waiting -> SettingsCaption(delivery.text)
    is PyroDelivery.Refused -> RefusedLine(delivery.text)
}

/** [pyroDelivery] of [rocketId], followed.  [links]: the connected ones of [boards], by hardware ID. */
@Composable
internal fun rememberPyroDelivery(
    store: RocketProfileStore,
    syncer: ActiveRocketSyncer,
    known: KnownDeviceStore?,
    rocketId: UUID,
    boards: List<String>,
    links: Map<String, DeviceSession>,
): PyroDelivery? {
    val profiles by store.profiles.collectAsState()
    val records by store.boards.collectAsState()
    val knownList = known?.devices?.collectAsState()?.value.orEmpty()
    val state = boards.mapNotNull { unit ->
        links[unit]?.let { session ->
            key(session) {
                unit to PyroDelivery.Link(rememberSyncState(syncer, session, known), session.rocketConfig.collectAsState().value)
            }
        }
    }.toMap()
    return remember(profiles, records, knownList, state, rocketId, boards) {
        store.pyroDelivery(rocketId, boards, state::get) { boardName(it, knownList) }
    }
}

// ── Through a base station ───────────────────────────────────────────────

/** The dashboard tool route of [channel]'s page through a base station. */
internal fun pyroChannelTool(channel: Int): String = "pyrochannel:$channel"

/** The channel a [pyroChannelTool] route names, or null for any other route. */
internal fun pyroChannelOf(tool: String?): Int? =
    tool?.takeIf { it.startsWith("pyrochannel:") }?.removePrefix("pyrochannel:")?.toIntOrNull()?.takeIf { it in 1..4 }

/**
 * The page of a channel whose rocket is on the radio, where nothing can be
 * changed: what the board holds as far as the app knows, and the test (owner,
 * 2026-12-28; iOS `PyroChannelInfoView`).
 */
@Composable
internal fun PyroChannelInfoScreen(session: DeviceSession, rocket: PyroRocket, channel: Int, onBack: () -> Unit) {
    val units = LocalUnitSystem.current
    PyroToolPage(session, "${PyroChannelText.title(channel)} · ${rocket.name}", onBack) { onTest ->
        PageCard {
            val set = rocket.channels?.get(channel - 1)
            if (set == null) Text(PyroTestText.UNKNOWN)
            else PyroTestText.rows(set, units).forEach { (label, value) ->
                Box(Modifier.semantics(mergeDescendants = true) {}) { InfoRow(label, value) }
            }
        }
        if (rocket.note != null) PyroRocketNote(rocket) else SettingsCaption(PyroTestText.TO_CHANGE)
        PyroTestControls(session, rocket, channel, onTest)
    }
}

/** Why the triggers are not known: orange where the board would fire by other ones than its rocket's. */
@Composable
internal fun PyroRocketNote(rocket: PyroRocket) {
    val note = rocket.note ?: return
    if (rocket.noteWarns) {
        Text(
            note, color = TrTheme.colors.rowCaution, fontWeight = FontWeight.SemiBold,
            style = MaterialTheme.typography.bodyMedium,
        )
    } else {
        SettingsCaption(note)
    }
}

/** A dashboard tool of [session]'s link, and over it the test fire that it opens. */
@Composable
private fun PyroToolPage(
    session: DeviceSession,
    title: String,
    onBack: () -> Unit,
    content: @Composable ((PyroTestRun) -> Unit) -> Unit,
) {
    var test by remember(session) { mutableStateOf<PyroTestRun?>(null) }
    test?.let { run ->
        PyroTestFireScreen(run.session, run.target, onClose = { test = null })
        return
    }
    BackHandler { onBack() }
    Column(
        Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        // A long name goes under the button.
        FlowRow(itemVerticalAlignment = Alignment.CenterVertically) {
            TextButton(onClick = onBack) { Text("← Dashboard") }
            Text(title, style = MaterialTheme.typography.titleLarge)
        }
        content { test = it }
    }
}

// ── The test ─────────────────────────────────────────────────────────────

/** The dashboard tool route of [PyroTestPicker]. */
internal const val PYRO_TEST_TOOL = "pyrotest"

/** A test fire, held on the link it was started on. */
internal class PyroTestRun(val session: DeviceSession, val target: PyroTestTarget)

/** Which channel to test, from the button under the tiles (iOS `PyroTestPicker`). */
@Composable
internal fun PyroTestPicker(session: DeviceSession, rocket: PyroRocket, onBack: () -> Unit) {
    val units = LocalUnitSystem.current
    val block = rememberPyroTestBlock(session, rocket.boardId)
    PyroToolPage(session, "${PyroTestText.TITLE} · ${rocket.name}", onBack) { onTest ->
        Rows {
            for (channel in 1..4) {
                val set = rocket.channels?.get(channel - 1)
                Row(
                    Modifier.fillMaxWidth()
                        .clickable(enabled = block == null) { onTest(PyroTestRun(session, rocket.target(channel, units))) }
                        .padding(vertical = 8.dp),
                    horizontalArrangement = Arrangement.spacedBy(12.dp),
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    Column(Modifier.weight(1f), verticalArrangement = Arrangement.spacedBy(4.dp)) {
                        SideBySide {
                            Text(PyroChannelText.title(channel), fontWeight = FontWeight.SemiBold)
                            rememberPyroReading(session, rocket, channel)?.let { TrPyroContinuityBadge(it) }
                        }
                        SettingsCaption(PyroTestText.trigger(set, units))
                    }
                    Text(
                        "Test", fontWeight = FontWeight.SemiBold,
                        color = if (block == null) TrTheme.colors.rowCaution else MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
            }
        }
        UnknownBoardNote(session)
        PyroTestNote(block, relayed = session.isBaseStation)
    }
}

/** Beside a test through a base station: a board that My Devices does not have. */
@Composable
private fun UnknownBoardNote(session: DeviceSession) {
    val unknown by remember(session) { session.followsUnknownBoardFlow() }.collectAsState(initial = false)
    if (unknown) {
        Text(PyroTestText.UNKNOWN_BOARD, style = MaterialTheme.typography.bodySmall, color = TrTheme.colors.rowCaution)
    }
}

/** Under a button that opens a test: why it is gray, or how far to stand. */
@Composable
internal fun PyroTestNote(block: PyroTestBlock?, relayed: Boolean, modifier: Modifier = Modifier) {
    val text = block?.text ?: PyroTestText.STAND_BACK.takeIf { relayed } ?: return
    Text(
        text, modifier, style = MaterialTheme.typography.bodySmall,
        color = if (block != null) TrTheme.colors.rowCaution else MaterialTheme.colorScheme.onSurfaceVariant,
    )
}

@Composable
internal fun rememberPyroTestBlock(session: DeviceSession, boardId: Int?): PyroTestBlock? =
    remember(session, boardId) { session.pyroTestBlockFlow(boardId) }
        .collectAsState(initial = session.pyroTestBlock(boardId)).value

/** [pyroRocket], followed: with the followed rocket, My Devices, the rockets and the board's report. */
@Composable
internal fun rememberPyroRocket(
    fleet: FleetManager<DeviceSession>, session: DeviceSession, store: RocketProfileStore, syncer: ActiveRocketSyncer?,
): PyroRocket {
    val follows = listOf(
        session.identity, session.rocketConfig, session.focusRocketId, session.remoteRockets, fleet.devices,
        fleet.lostLinks, fleet.knownDevices.devices, store.rockets, store.profiles, store.boards,
    ).map { it.collectAsState().value }
    return remember(session, follows) { fleet.pyroRocket(session, store, syncer, System.currentTimeMillis()) }
}

/** The tile's reading ([PyroReading]) of a channel of [rocket]; none of another one that is followed since. */
@Composable
private fun rememberPyroReading(session: DeviceSession, rocket: PyroRocket, channel: Int): PyroReading? {
    val enabled = rocket.channels?.get(channel - 1)?.enabled == true
    fun read(t: TelemetryData, continuity: PyroContinuity) =
        if (!session.reaches(rocket.boardId)) null
        else PyroReading.of(t, channel, continuity, relayed = session.isBaseStation, enabled = enabled)
    return remember(session, rocket.boardId, channel, enabled) {
        combine(session.telemetry, session.pyroContinuityFlow(channel), session.focusRocketId) { t, continuity, _ ->
            read(t, continuity)
        }.distinctUntilChanged()
    }.collectAsState(initial = read(session.telemetry.value, session.pyroContinuity(channel))).value
}

/**
 * iOS PyroChannelTestControls twin — a CHILD composable so telemetry-rate
 * recomposition stays contained (the #361 keyboard fix).  The button opens the
 * full-screen test fire (#1650, [onTest]).
 */
@Composable
private fun PyroTestControls(session: DeviceSession, rocket: PyroRocket, channel: Int, onTest: (PyroTestRun) -> Unit) {
    val units = LocalUnitSystem.current
    val block = rememberPyroTestBlock(session, rocket.boardId)
    rememberPyroReading(session, rocket, channel)?.let {
        Row(
            Modifier.fillMaxWidth().semantics(mergeDescendants = true) {},
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Text("Continuity", style = MaterialTheme.typography.bodyLarge)
            TrPyroContinuityBadge(it, textStyle = MaterialTheme.typography.bodyMedium)
        }
    }
    TextButton(enabled = block == null, onClick = { onTest(PyroTestRun(session, rocket.target(channel, units))) }) {
        Text(PyroChannelText.TEST, color = if (block == null) TrTheme.colors.rowCaution else Color.Unspecified)
    }
    UnknownBoardNote(session)
    PyroTestNote(block, relayed = session.isBaseStation)
}
