package com.tinkerbug.tinkerrocket.app

import androidx.activity.compose.LocalActivity
import androidx.compose.foundation.Image
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.safeDrawingPadding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.text.selection.SelectionContainer
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.Print
import androidx.compose.material.icons.filled.Share
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.Card
import androidx.compose.material3.Icon
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.runtime.staticCompositionLocalOf
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.FilterQuality
import androidx.compose.ui.graphics.asImageBitmap
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.window.Dialog
import androidx.compose.ui.window.DialogProperties
import com.tinkerbug.tinkerrocket.app.theme.TrShape
import com.tinkerbug.tinkerrocket.protocol.OwnerCode
import com.tinkerbug.tinkerrocket.session.FleetOwner
import com.tinkerbug.tinkerrocket.session.KnownDeviceStore
import com.tinkerbug.tinkerrocket.session.OwnerCodeStore
import com.tinkerbug.tinkerrocket.session.OwnerCopy
import com.tinkerbug.tinkerrocket.session.OwnerMode
import com.tinkerbug.tinkerrocket.session.OwnerLine
import com.tinkerbug.tinkerrocket.session.OwnerNotice
import com.tinkerbug.tinkerrocket.session.RocketProfileStore

/** The owner codes of the app's boards; null where there are none to speak of (a test of one screen). */
internal val LocalFleetOwner = staticCompositionLocalOf<FleetOwner?> { null }

/**
 * "Share Access": the user's owner code to show, send and print, which of their
 * boards have it, and the codes others gave them (docs/plans/2157-owner-code.md).
 * From Settings and from My Devices.  iOS twin: ShareAccessView.swift.  Words:
 * [OwnerCopy].
 */
@Composable
internal fun ShareAccessPage(
    owner: FleetOwner,
    known: KnownDeviceStore,
    rockets: RocketProfileStore,
    networkName: String,
    onBack: () -> Unit,
) {
    LaunchedEffect(Unit) { owner.reload() }
    val owners = owner.owners
    val codes by owners.codes.collectAsState()
    val mode by owners.mode.collectAsState()
    val states by owners.boards.collectAsState()
    val allDevices by known.devices.collectAsState()
    val boards by rockets.boards.collectAsState()
    val linked = allDevices.filter { it.provisioned || boards[it.unitID]?.rocketId != null }
    val own = codes.firstOrNull { it.isOwn }
    val inUse = own?.takeIf { mode != OwnerMode.OFF }
    var entering by rememberSaveable { mutableStateOf(false) }
    var askingForNew by rememberSaveable { mutableStateOf(false) }
    var askingToRemove by rememberSaveable { mutableStateOf(false) }
    var askingToForget by rememberSaveable { mutableStateOf(false) }

    Column(
        Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            TextButton(onClick = onBack) { Text("← Back") }
            Text(OwnerCopy.SHARE_ACCESS, style = MaterialTheme.typography.titleLarge)
        }
        if (inUse != null) {
            PageCard {
                OwnerCodeCard(inUse.code, networkName)
                Note(OwnerCopy.CODE_FOOTER)
                OwnerCodeActions(inUse.code, networkName, isShort = false)
            }
        } else {
            PageCard(OwnerCopy.OWNER_CODE) {
                Note(OwnerCopy.NO_OWN_CODE)
                Button(onClick = { owner.protectBoards() }) { Text(OwnerCopy.PROTECT_YOUR_BOARDS) }
            }
        }
        // After "Remove Owner", too: until every board has dropped it.
        if (own != null && linked.isNotEmpty()) {
            PageCard(OwnerCopy.BOARDS_HEADER) {
                val old = codes.filter { it.isOwn }.drop(1).map { it.label }
                for (rec in linked) {
                    TwoLines(deviceName(rec), OwnerCopy.boardState(states[rec.unitID], mode, own.label, old))
                }
                Note(OwnerCopy.BOARDS_FOOTER)
            }
        }
        PageCard(OwnerCopy.GIVEN_HEADER) {
            for (entry in codes.filterNot { it.isOwn }) {
                Row(verticalAlignment = Alignment.CenterVertically) {
                    TwoLines(
                        OwnerCopy.sharedBy(entry.from),
                        if (entry.untilMs == null) OwnerCopy.ALWAYS else OwnerCopy.GIVEN_TODAY,
                        Modifier.weight(1f),
                    )
                    TextButton(onClick = { owner.removeGiven(entry) }) { Text(OwnerCopy.REMOVE_GIVEN) }
                }
            }
            TextButton(onClick = { entering = true }) { Text(OwnerCopy.ENTER_A_CODE) }
        }
        if (inUse != null) {
            PageCard {
                TextButton(onClick = { askingForNew = true }) { Text(OwnerCopy.NEW_CODE) }
                TextButton(onClick = { askingToForget = true }) { Text(OwnerCopy.FORGET_CODE) }
                TextButton(onClick = { askingToRemove = true }) {
                    Text(OwnerCopy.REMOVE_OWNER, color = MaterialTheme.colorScheme.error)
                }
            }
        }
    }

    if (entering) EnterOwnerCodeDialog(owner, request = null, onClose = { entering = false })
    if (askingForNew) {
        Question(
            OwnerCopy.NEW_CODE_QUESTION, OwnerCopy.NEW_CODE_WARNING, OwnerCopy.MAKE_NEW_CODE,
            onYes = { owner.makeNewCode() }, onClose = { askingForNew = false },
        )
    }
    if (askingToRemove) {
        Question(
            OwnerCopy.REMOVE_QUESTION, OwnerCopy.REMOVE_WARNING, OwnerCopy.REMOVE_CONFIRM,
            onYes = { owner.removeOwner() }, onClose = { askingToRemove = false },
        )
    }
    if (askingToForget) {
        Question(
            OwnerCopy.FORGET_QUESTION, OwnerCopy.FORGET_WARNING, OwnerCopy.FORGET_CONFIRM,
            onYes = { owner.forgetCode() }, onClose = { askingToForget = false },
        )
    }
}

/** Whether a board of My Devices, by its unit ID, has another owner ([OwnerCodeStore.isAnothers]). */
@Composable
internal fun rememberIsAnothers(): (String) -> Boolean {
    val owners = LocalFleetOwner.current?.owners ?: return { false }
    val boards by owners.boards.collectAsState()
    val codes by owners.codes.collectAsState()
    return remember(boards, codes) { { unitId -> owners.isAnothers(unitId) } }
}

/** The page over Settings, which keeps its place underneath ([NetworkPageDialog]). */
@Composable
internal fun ShareAccessDialog(
    owner: FleetOwner, known: KnownDeviceStore, rockets: RocketProfileStore, networkName: String, onClose: () -> Unit,
) = FullPage(onClose) { ShareAccessPage(owner, known, rockets, networkName, onBack = onClose) }

/**
 * What there is to say or ask about owner codes that nobody tapped for: lines at
 * the top of the page.  What they open, [OwnerNotices] shows.
 */
@Composable
internal fun OwnerLines(owner: FleetOwner) {
    val needed by owner.codeNeeded.collectAsState()
    needed?.let { request ->
        PageLine(
            if (request.changed) OwnerCopy.changedIntro(request.name) else OwnerCopy.enterIntro(request.name),
            buttons = listOf(OwnerCopy.ENTER_CODE to { owner.ask(request) }, OwnerCopy.NOT_NOW to owner::closeCodeNeeded),
        )
    }
    val line by owner.line.collectAsState()
    when (val said = line) {
        null -> Unit
        OwnerLine.AskToProtect -> PageLine(
            OwnerCopy.PROTECT_TITLE, OwnerCopy.PROTECT_MESSAGE,
            listOf(
                OwnerCopy.PROTECT to { owner.protectBoards() }, OwnerCopy.NOT_NOW to { owner.doNotProtectBoards() },
            ),
        )
        OwnerLine.NewCode ->
            PageLine(OwnerCopy.NEW_CODE_LINE, buttons = listOf(OwnerCopy.SHOW_CODE to owner::showNewCode))
        OwnerLine.NotSaved -> PageLine(OwnerCopy.NOT_SAVED, buttons = listOf("OK" to owner::closeLine))
        is OwnerLine.Damaged -> PageLine(
            OwnerCopy.DAMAGED_TITLE, OwnerCopy.damaged(said.board, said.givenAgain), listOf("OK" to owner::closeLine),
        )
    }
}

@Composable
private fun PageLine(title: String, message: String? = null, buttons: List<Pair<String, () -> Any>>) = Card {
    Column(Modifier.fillMaxWidth().padding(start = 12.dp, end = 12.dp, top = 10.dp)) {
        Text(title, style = MaterialTheme.typography.labelLarge)
        message?.let {
            Text(it, style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.onSurfaceVariant)
        }
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            for ((label, action) in buttons) TextButton(onClick = { action() }) { Text(label) }
        }
    }
}

/** What a tap about owner codes opens, over whatever is on screen. */
@Composable
internal fun OwnerNotices(
    owner: FleetOwner,
    networkName: String,
    /** Another question is up: these wait. */
    isHeld: Boolean = false,
) {
    val request by owner.codeRequest.collectAsState()
    request?.let { asked ->
        androidx.compose.runtime.key(asked.deviceId) {
            EnterOwnerCodeDialog(owner, asked, onClose = { owner.closeRequest() })
        }
    }
    val notice by owner.notice.collectAsState()
    if (isHeld) return
    when (notice) {
        null -> Unit
        OwnerNotice.NEW_CODE -> {
            val codes by owner.owners.codes.collectAsState()
            codes.firstOrNull { it.isOwn }?.let { own ->
                AlertDialog(
                    // Only Done closes it: a tap beside it would lose the page.
                    onDismissRequest = {},
                    title = { Text(OwnerCopy.NEW_CODE_TITLE) },
                    text = {
                        Column(
                            Modifier.verticalScroll(rememberScrollState()),
                            verticalArrangement = Arrangement.spacedBy(8.dp),
                        ) {
                            OwnerCodeCard(own.code, networkName)
                            Text(OwnerCopy.NEW_CODE_BODY)
                            OwnerCodeActions(own.code, networkName, isShort = true)
                        }
                    },
                    confirmButton = { TextButton(onClick = { owner.closeNotice() }) { Text("Done") } },
                )
            }
        }
        OwnerNotice.NOT_SAVED -> Said(null, OwnerCopy.NOT_SAVED) { owner.closeNotice() }
    }
}

/** The code, large, over its QR code. */
@Composable
private fun OwnerCodeCard(code: String, networkName: String) {
    val shown = OwnerCode.shown(code)
    val text = OwnerCopy.message(code, networkName.trim().ifEmpty { null }, forQr = true)
    val qr = remember(text) { QrCode.image(text).asImageBitmap() }
    Column(
        Modifier.fillMaxWidth(),
        horizontalAlignment = Alignment.CenterHorizontally,
        verticalArrangement = Arrangement.spacedBy(12.dp),
    ) {
        SelectionContainer {
            Text(
                shown,
                // Letter by letter: it is read out to somebody who types it.
                Modifier.semantics { contentDescription = shown.toList().joinToString(" ") },
                style = MaterialTheme.typography.headlineMedium,
                fontFamily = FontFamily.Monospace,
                fontWeight = FontWeight.SemiBold,
                softWrap = false,
                color = MaterialTheme.colorScheme.onSurface,   // a dialog's text is dimmed
            )
        }
        Image(
            qr, "QR code of the owner code",
            Modifier.size(200.dp).clip(RoundedCornerShape(TrShape.radiusButton)),
            filterQuality = FilterQuality.None,
        )
    }
}

/** Send and print. */
@Composable
private fun OwnerCodeActions(code: String, networkName: String, isShort: Boolean) {
    val activity = LocalActivity.current ?: return
    val from = networkName.trim().ifEmpty { null }
    Column {
        TextButton(onClick = { OwnerCodeOut.share(activity, code, from) }) {
            Icon(Icons.Filled.Share, contentDescription = null, Modifier.padding(end = 8.dp).size(20.dp))
            Text(if (isShort) OwnerCopy.SHARE else OwnerCopy.SEND_MESSAGE)
        }
        TextButton(onClick = { OwnerCodeOut.print(activity, code, from) }) {
            Icon(Icons.Filled.Print, contentDescription = null, Modifier.padding(end = 8.dp).size(20.dp))
            Text(if (isShort) OwnerCopy.PRINT_SHORT else OwnerCopy.PRINT)
        }
    }
}

// ── The pieces of these pages ────────────────────────────────────────────

/**
 * A page over the one it was opened from.  Only its own button and Back close
 * it: the swipe that leaves the app starts at the bottom edge, and whoever gets
 * an owner code from a message comes back to the page.
 */
@Composable
internal fun FullPage(onClose: () -> Unit, content: @Composable () -> Unit) {
    Dialog(
        onDismissRequest = onClose,
        properties = DialogProperties(
            dismissOnClickOutside = false, usePlatformDefaultWidth = false, decorFitsSystemWindows = false,
        ),
    ) {
        Surface(Modifier.fillMaxSize(), color = MaterialTheme.colorScheme.background) {
            Box(Modifier.safeDrawingPadding()) { content() }
        }
    }
}

@Composable
internal fun PageCard(title: String? = null, content: @Composable () -> Unit) {
    Card {
        Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
            title?.let { Text(it, style = MaterialTheme.typography.titleMedium) }
            content()
        }
    }
}

@Composable
internal fun Note(text: String) = Text(
    text, style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.onSurfaceVariant,
)

/** Read out as one. */
@Composable
internal fun TwoLines(title: String, note: String?, modifier: Modifier = Modifier) {
    Column(modifier.semantics(mergeDescendants = true) {}) {
        Text(title, style = MaterialTheme.typography.bodyLarge)
        note?.let { Note(it) }
    }
}

@Composable
private fun Question(title: String, text: String, yes: String, onYes: () -> Unit, onClose: () -> Unit) = AlertDialog(
    onDismissRequest = onClose,
    title = { Text(title) },
    text = { Text(text) },
    confirmButton = {
        TextButton(onClick = { onYes(); onClose() }) { Text(yes, color = MaterialTheme.colorScheme.error) }
    },
    dismissButton = { TextButton(onClick = onClose) { Text("Cancel") } },
)

@Composable
private fun Said(title: String?, text: String, onClose: () -> Unit) = AlertDialog(
    onDismissRequest = onClose,
    title = title?.let { { Text(it) } },
    text = { Text(text) },
    confirmButton = { TextButton(onClick = onClose) { Text("OK") } },
)
