package com.tinkerbug.tinkerrocket.app

import androidx.activity.compose.BackHandler
import androidx.compose.foundation.gestures.detectTapGestures
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.imePadding
import androidx.compose.foundation.layout.navigationBarsPadding
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.statusBarsPadding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.text.KeyboardActions
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Card
import androidx.compose.material3.CircularProgressIndicator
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
import androidx.compose.ui.text.input.ImeAction
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.unit.dp
import com.tinkerbug.tinkerrocket.app.theme.LocalUnitSystem
import com.tinkerbug.tinkerrocket.app.theme.TrPyroContinuityBadge
import com.tinkerbug.tinkerrocket.app.theme.TrTheme
import com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig
import com.tinkerbug.tinkerrocket.protocol.PyroContinuity
import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.KnownDeviceStore
import com.tinkerbug.tinkerrocket.session.PyroChannelDraft
import com.tinkerbug.tinkerrocket.session.PyroChannelText
import com.tinkerbug.tinkerrocket.session.PyroDelivery
import com.tinkerbug.tinkerrocket.session.PyroHeld
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import com.tinkerbug.tinkerrocket.session.UnitFormatter
import com.tinkerbug.tinkerrocket.session.UnitSystem
import com.tinkerbug.tinkerrocket.session.pyroDelivery
import com.tinkerbug.tinkerrocket.session.pyroPathBlockFlow
import java.util.UUID
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.delay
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
    store: RocketProfileStore,
    syncer: ActiveRocketSyncer,
    known: KnownDeviceStore,
    fleetScope: CoroutineScope,
    links: Map<String, DeviceSession>,
) {
    val open = page.open ?: return
    Surface(Modifier.fillMaxSize()) {
        key(open) { PyroChannelScreen(page, open, store, syncer, known, fleetScope, open.unitId?.let(links::get)) }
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
    store: RocketProfileStore,
    syncer: ActiveRocketSyncer,
    known: KnownDeviceStore,
    fleetScope: CoroutineScope,
    session: DeviceSession?,
) {
    val channel = open.channel
    // A test fire keeps the link it was started on: it must not go on over
    // another one (#292).
    var test by remember { mutableStateOf<DeviceSession?>(null) }
    test?.let {
        Column(Modifier.fillMaxSize().statusBarsPadding()) { PyroTestFireScreen(it, channel, onClose = { test = null }) }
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
            PyroChannelFields(draft) { edited -> page.typed = rocketId!! to edited }
            held?.let { SettingsCaption(it.line) }
            if (session == null && open.rocketId == null && open.unitId != null) {
                SettingsCaption(PyroChannelText.notConnected(boardName(open.unitId, knownList)))
            }
            // Another enabled channel with a trigger the rocket refuses.  This
            // one can be saved all the same: with two such channels each would
            // wait for the other.
            (1..4).firstOrNull { it != channel && channels?.get(it - 1)?.let { c -> PyroTriggerRule.anyRefused(listOf(c)) } == true }
                ?.let { RefusedLine(PyroChannelText.otherRefused(it)) }
            if (session != null) PyroTestControls(session, channel) { test = session }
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

/** The trigger menu, in `PyroTriggerMode` order: index = mode. */
private val PYRO_TRIGGER_LABELS = listOf(
    "Time after apogee", "Altitude on descent", "Time after launch", "Time after burnout",
)

@Composable
private fun PyroChannelFields(draft: PyroChannelDraft, onEdit: (PyroChannelDraft) -> Unit) = PageCard {
    ToggleRow("Enabled", draft.enabled) { onEdit(draft.enabled(it)) }
    if (!draft.enabled) return@PageCard
    // Four triggers do not fit a segmented row, so a menu.
    DropdownField("Trigger", PYRO_TRIGGER_LABELS, draft.mode, { onEdit(draft.pick(it)) }, Modifier.fillMaxWidth())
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
    if (!draft.isAscent) return@PageCard
    // Staging / air start: the channel's limits (owner, 2026-12-06).  The one
    // that is latched over the whole flight comes first.
    DraftField("Max tilt since launch (°)", draft.tiltEver, draft.tiltEverRange, whole = true) { onEdit(draft.tiltEver(it)) }
    DraftField("Max tilt when it fires (°)", draft.tilt, draft.tiltRange, whole = true) { onEdit(draft.tilt(it)) }
    DraftField("Min height above pad ($altitude)", draft.minHeight, draft.minHeightRange) { onEdit(draft.minHeight(it)) }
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

// ── The test ─────────────────────────────────────────────────────────────

/**
 * iOS PyroChannelTestControls twin — a CHILD composable so telemetry-rate
 * recomposition stays contained (the #361 keyboard fix).  Direct connected
 * rocket links only.  Its last button opens the full-screen test fire (#1650,
 * [onTestFire]); a base station's test fire opens from the dashboard's relay
 * pyro tiles.
 */
@Composable
private fun PyroTestControls(session: DeviceSession, channel: Int, onTestFire: () -> Unit) {
    val tr = TrTheme.colors
    if (session.isBaseStation) return
    val connected by session.isConnected.collectAsState()
    if (!connected) return

    val armed by remember(session) {
        session.telemetry.map { it.pyroArmed }.distinctUntilChanged()
    }.collectAsState(initial = false)
    val fired by remember(session, channel) {
        session.telemetry.map { it.pyroFired(channel) }.distinctUntilChanged()
    }.collectAsState(initial = false)
    // #828: was `telemetry.pyroCont(channel)` ANDed with a LIVE check and
    // drawn green/red. That collapse cannot express "never measured this
    // session", so an untested channel rendered as a confident MEASURED open
    // — read by an operator as a dead igniter or a spent charge, on a channel
    // that is in fact live. The flow already folds in connection and the #297
    // live gate, and emits only when the verdict changes.
    val continuity by remember(session, channel) {
        session.pyroContinuityFlow(channel)
    }.collectAsState(initial = PyroContinuity.NO_DATA)
    val inflight by remember(session) {
        session.telemetry.map { it.state == "INFLIGHT" }.distinctUntilChanged()
    }.collectAsState(initial = false)
    val contPendingUntil by session.contTestPendingUntil.collectAsState()

    // iOS contTestActive: a 5 s reveal window after a manual test, so the
    // readout is visible even while unarmed.
    var contTestActive by remember { mutableStateOf(false) }
    LaunchedEffect(contTestActive) {
        if (contTestActive) {
            delay(5_000)
            contTestActive = false
        }
    }
    // TESTING ends on a clock edge — tick until the window expires.
    var nowMs by remember { mutableStateOf(System.currentTimeMillis()) }
    LaunchedEffect(contPendingUntil) {
        // The state and the loop condition must read the SAME sample —
        // sampling twice lets the deadline fall between them and strands the
        // spinner on forever (nothing rewrites nowMs once the loop exits).
        while (true) {
            nowMs = System.currentTimeMillis()
            if ((contPendingUntil[channel] ?: 0L) <= nowMs) break
            delay(150)
        }
    }
    val testing = (contPendingUntil[channel] ?: 0L) > nowMs

    if (armed || contTestActive) {
        Row(
            Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Text("Continuity", style = MaterialTheme.typography.bodyLarge)
            if (testing) {
                Row(
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                ) {
                    CircularProgressIndicator(Modifier.size(14.dp), strokeWidth = 1.5.dp)
                    Text(
                        "TESTING",
                        style = MaterialTheme.typography.bodyMedium,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
            } else {
                TrPyroContinuityBadge(
                    state = continuity,
                    dotSize = 8.dp,
                    // This row sits beside a bodyLarge label, so it overrides
                    // the badge's compact default rather than forking it.
                    textStyle = MaterialTheme.typography.bodyMedium,
                )
            }
        }
    }
    val blocked = armed || fired || inflight
    if (!blocked) {
        // Rail gate (iOS PyroChannelTestControls twin): with the FC powered
        // off the OC refuses cmd 35 outright — a queued test would deliver
        // its ARM pulse at the next power-on — so don't offer a button that
        // can only be refused.  pwrPinOn reads false until the first
        // telemetry frame, which fails safe to disabled (#377).
        val railOn by remember(session) {
            session.telemetry.map { it.pwrPinOn }.distinctUntilChanged()
        }.collectAsState(initial = false)
        // Nor while the rocket sends a file, or nothing at all: a test would
        // wait there and run later.
        val pathBlock by remember(session) { session.pyroPathBlockFlow() }
            .collectAsState(initial = session.pyroPathBlock())
        val canTest = railOn && pathBlock == null
        TextButton(
            enabled = canTest,
            onClick = {
                session.sendPyroContTest(channel)
                contTestActive = true
            },
        ) { Text("Test Continuity") }
        // Same gates: the OC refuses cmd 36 with the rail off, since a queued
        // fire would go off at the next power-on.
        TextButton(enabled = canTest, onClick = onTestFire) {
            Text(PyroChannelText.TEST, color = if (canTest) tr.statusWarn else Color.Unspecified)
        }
        if (!canTest) {
            Text(
                pathBlock?.text ?: "Power on the rocket to test.",
                style = MaterialTheme.typography.bodySmall,
                color = tr.statusWarn,
            )
        }
    }
}
