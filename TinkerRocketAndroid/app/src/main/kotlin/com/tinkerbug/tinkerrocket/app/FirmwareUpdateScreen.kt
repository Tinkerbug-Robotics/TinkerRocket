package com.tinkerbug.tinkerrocket.app

import android.net.Uri
import android.provider.OpenableColumns
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.Card
import androidx.compose.material3.CircularProgressIndicator
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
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
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.unit.dp
import com.tinkerbug.tinkerrocket.protocol.BatteryCode
import com.tinkerbug.tinkerrocket.protocol.FirmwareImage
import com.tinkerbug.tinkerrocket.protocol.FirmwareRepository
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.FirmwareCache
import com.tinkerbug.tinkerrocket.session.FirmwareCatalogSession
import com.tinkerbug.tinkerrocket.session.HttpFirmwareFetch
import com.tinkerbug.tinkerrocket.session.OtaReconnectHint
import com.tinkerbug.tinkerrocket.session.OtaSession
import com.tinkerbug.tinkerrocket.session.RocketUpdateRefusal
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import androidx.activity.compose.BackHandler
import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.ButtonDefaults
import com.tinkerbug.tinkerrocket.protocol.EspAppImage
import com.tinkerbug.tinkerrocket.protocol.EspImage
import com.tinkerbug.tinkerrocket.protocol.EspImageVerdict
import com.tinkerbug.tinkerrocket.protocol.FirmwareBundle
import com.tinkerbug.tinkerrocket.protocol.RocketPackage
import com.tinkerbug.tinkerrocket.protocol.RocketPackageResult
import com.tinkerbug.tinkerrocket.session.DeviceIdentity
import com.tinkerbug.tinkerrocket.session.RocketComputer
import com.tinkerbug.tinkerrocket.session.RocketPackageInbox
import com.tinkerbug.tinkerrocket.session.RocketReleaseSession
import com.tinkerbug.tinkerrocket.session.RocketUpdatePairRefusal
import com.tinkerbug.tinkerrocket.session.RocketUpdatePairing
import com.tinkerbug.tinkerrocket.session.RocketUpdatePlan
import com.tinkerbug.tinkerrocket.session.RocketUpdateText
import com.tinkerbug.tinkerrocket.session.RocketUpdateSession
import com.tinkerbug.tinkerrocket.session.RocketUpdateStore
import com.tinkerbug.tinkerrocket.session.RocketUpdateTarget
import com.tinkerbug.tinkerrocket.session.UpdateScreenText
import com.tinkerbug.tinkerrocket.session.UpdateUnit
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.flow.combine
import kotlinx.coroutines.flow.distinctUntilChanged
import kotlinx.coroutines.flow.map
import java.util.Locale

/**
 * OTA firmware update — port of iOS FirmwareUpdateView: pick a .bin via
 * SAF, push it over BLE, wait for the reboot, confirm the new version.
 *
 * The [OtaSession] is owned by [AppContainer] keyed on device id, NOT by
 * this screen or the DeviceSession: the fleet destroys and recreates the
 * session across the post-OTA reboot (#140), and the result must survive
 * both that and this screen being navigated away from.
 *
 * A rocket gets the whole-rocket update on top ([RocketUpdateCard],
 * docs/plans/rocket-firmware-bundle.md: two picked .bin files, a .trfw picked
 * or opened from another app, or the published release's pair), and the
 * single-computer update
 * below it, folded away under "One computer at a time" as on iOS. The
 * [RocketUpdateSession] lives in [AppContainer] beside the OTA session it
 * drives, for the same reason.
 */
@Composable
fun FirmwareUpdateScreen(
    container: AppContainer,
    deviceId: String,
    session: DeviceSession,
    onBack: () -> Unit,
) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    val context = LocalContext.current
    val ota = remember(deviceId) { container.otaSessionFor(deviceId) }
    val state by ota.state.collectAsState()
    // The whole-rocket update (docs/plans/rocket-firmware-bundle.md), built on
    // `ota`: its transfers are this screen's OTA runs.
    val rocket = remember(deviceId) { container.rocketUpdateSessionFor(deviceId) }
    val rocketPhase by rocket.phase.collectAsState()
    val rocketRunning = RocketUpdateSession.isRunning(rocketPhase)
    // "One computer at a time", folded away for a rocket: the whole-rocket
    // update is the one to use.
    var showSingle by remember { mutableStateOf(false) }
    // The two files picked for the whole rocket (iOS RocketUpdatePick).
    var pairPick by remember(deviceId) { mutableStateOf(RocketPairPick()) }
    val identity by session.identity.collectAsState()
    val connected by session.isConnected.collectAsState()
    val scope = androidx.compose.runtime.rememberCoroutineScope()

    var pickedName by remember { mutableStateOf<String?>(null) }
    var pickedBytes by remember { mutableStateOf<ByteArray?>(null) }
    var pickError by remember { mutableStateOf<String?>(null) }

    // #773 step 4c: the other way to get an image — a published release,
    // instead of a file the operator had to build or be sent. It ends by
    // setting pickedBytes, so a downloaded image and a hand-picked one go
    // through exactly the same verdict and the same flash path below.
    val catalog = remember {
        FirmwareCatalogSession(
            FirmwareRepository(HttpFirmwareFetch.fetch, HttpFirmwareFetch.sha256),
            scope,
            // Internal storage, not the cache dir: Android reclaims cacheDir
            // under pressure, and firmware fetched at home specifically to
            // survive a field with no signal is the last thing that should
            // evaporate on the drive there.
            FirmwareCache(java.io.File(context.filesDir, "firmware"), HttpFirmwareFetch.sha256),
            // The store edition lists rocket images for the Beetle only (AppEdition.kt).
            edition = currentEdition,
        )
    }
    val catalogState by catalog.state.collectAsState()
    // The published release's pair for the whole rocket (Phase 2 of
    // docs/plans/rocket-firmware-bundle.md), from the same releases and the
    // same phone cache as the single-image catalog above. iOS keeps it in
    // RocketUpdateSection; here it is remembered beside `catalog` for the
    // same scope.
    val rocketRelease = remember {
        RocketReleaseSession(
            FirmwareRepository(HttpFirmwareFetch.fetch, HttpFirmwareFetch.sha256),
            scope,
            FirmwareCache(java.io.File(context.filesDir, "firmware"), HttpFirmwareFetch.sha256),
            edition = currentEdition,
        )
    }
    // A rocket's BLE peer is the OC, which can relay the image on to the FC.
    // A base station has no FC, so it only ever flashes itself.
    var targetIsFc by remember { mutableStateOf(false) }

    // #773: what the picked image actually IS, checked before a byte goes over
    // BLE. The far end validates only size and SHA-256, and the OC and the base
    // station are both ESP32-S3 with byte-identical app slots — so a
    // base-station image pushed to an out computer is accepted by both ends
    // today, and only rollback catches it, and only if it fails to boot.
    //
    // The expected program depends on the target, so this recomputes when the
    // target chip changes. The flight computer's chip differs by board
    // (ESP32-P4 on V9, ESP32-S3 on the mini), so it is left unchecked rather
    // than warning on every mini.
    val expectedProject = when {
        session.isBaseStation -> EspImage.PROJECT_BS
        targetIsFc -> EspImage.PROJECT_FC
        else -> EspImage.PROJECT_OC
    }
    val expectedChipId = if (targetIsFc && !session.isBaseStation) null else 0x0009
    val verdict = remember(pickedBytes, expectedProject, identity.firmwareVersion,
                           identity.fcBoardRev, identity.ocBoardRev) {
        pickedBytes?.let {
            EspImage.check(
                it,
                expectedProject = expectedProject,
                expectedChipId = expectedChipId,
                runningVersion = if (targetIsFc) null else identity.firmwareVersion,
                // #773 step 2: the board's own answer, which beats the image's
                // claim about itself. Android can supply this for the FC too,
                // where it has no firmware version to fall back on.
                provisionedBoard = if (targetIsFc) identity.fcBoardRev else identity.ocBoardRev,
            )
        }
    }

    // A verified download becomes the picked image. Deliberately routed through
    // the same field rather than flashed directly: EspImage.check then reads
    // the DOWNLOADED image's own header, so the manifest that described it is
    // never the last word on what is about to be flashed.
    androidx.compose.runtime.LaunchedEffect(catalogState) {
        val done = catalogState as? FirmwareCatalogSession.State.Downloaded ?: return@LaunchedEffect
        pickedBytes = done.bytes
        pickedName = "${done.image.file} (${done.release.tag})"
        pickError = null
        // A new file is the way to the next run (#2157, GAP-U8).
        if (ota.hasEnded) ota.reset()
        catalog.reset()
    }

    val picker = rememberLauncherForActivityResult(
        ActivityResultContracts.OpenDocument(),
    ) { uri: Uri? ->
        if (uri == null) return@rememberLauncherForActivityResult
        scope.launch {
            runCatching {
                withContext(Dispatchers.IO) {
                    val bytes = context.contentResolver.openInputStream(uri)?.use { it.readBytes() }
                        ?: error("could not open the file")
                    displayName(context, uri) to bytes
                }
            }.onSuccess { (name, bytes) ->
                pickedName = name; pickedBytes = bytes; pickError = null
                // A new file is the way to the next run (#2157, GAP-U8).
                if (ota.hasEnded) ota.reset()
            }.onFailure {
                pickError = it.message ?: "Could not read the file"
            }
        }
    }

    // Both files picked together, or one .trfw: the system picker allows
    // more than one.
    val pairPicker = rememberLauncherForActivityResult(
        ActivityResultContracts.OpenMultipleDocuments(),
    ) { uris: List<Uri> ->
        if (uris.isEmpty()) return@rememberLauncherForActivityResult
        scope.launch {
            // Read each once, into memory, and flash those same bytes (#812).
            val read: Result<List<Pair<String, ByteArray>>> = withContext(Dispatchers.IO) {
                val out = mutableListOf<Pair<String, ByteArray>>()
                for (uri in uris) {
                    val name = displayName(context, uri)
                    val bytes = runCatching {
                        context.contentResolver.openInputStream(uri)?.use { it.readBytes() }
                    }.getOrNull()
                        ?: return@withContext Result.failure(
                            IllegalStateException("Could not read $name."),
                        )
                    out += name to bytes
                }
                Result.success(out)
            }
            pairPick = read.fold(
                onSuccess = { loadRocketPick(it, session.identity.value) },
                onFailure = { RocketPairPick(error = it.message) },
            )
        }
    }

    val busy = ota.isRunning

    Column(
        Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            // A whole-rocket run lives in AppContainer and goes on without this
            // screen; only a transfer in progress keeps the operator here.
            TextButton(onClick = onBack, enabled = !busy) { Text("← Dashboard") }
            Text("Firmware update", style = MaterialTheme.typography.titleLarge)
        }

        Card {
            Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
                Text("Device", style = MaterialTheme.typography.titleMedium)
                OtaRow("Name", identity.unitName.ifEmpty { session.connectedDeviceName })
                OtaRow("Hardware ID", identity.unitId ?: "—")
                // Which computer a version belongs to is said in its words, and a
                // version not heard yet reads the same on both rows (#2157, GAP-U7).
                OtaRow(
                    UpdateScreenText.firmwareLabel(
                        if (session.isBaseStation) UpdateUnit.BASE_STATION else UpdateUnit.OUT_COMPUTER,
                    ),
                    identity.firmwareVersion?.ifEmpty { null } ?: UpdateScreenText.VERSION_NOT_REPORTED,
                )
                // The OC's own version never moves on an FC-only OTA, so the
                // relayed FC version is shown for every rocket: both flip
                // during a whole-rocket update (or stay put on a rollback).
                if (!session.isBaseStation) {
                    OtaRow(
                        UpdateScreenText.firmwareLabel(UpdateUnit.FLIGHT_COMPUTER),
                        identity.fcFirmwareVersion?.ifEmpty { null } ?: UpdateScreenText.VERSION_NOT_REPORTED,
                    )
                }
                OtaRow("Connection", if (connected) "Connected" else "Disconnected")
            }
        }

        if (!session.isBaseStation) {
            RocketUpdateCard(
                session = session,
                rocket = rocket,
                ota = ota,
                store = container.rocketUpdates,
                fleetScope = container.fleetScope,
                pick = pairPick,
                onChoosePair = { pairPicker.launch(arrayOf("*/*")) },
                onClearPick = { pairPick = RocketPairPick() },
                onPick = { pairPick = it },
                release = rocketRelease,
                inbox = container.rocketPackages,
            )
            // A rocket run drives this screen's OTA session; a second flash
            // started from here between its steps would break it, so the
            // single-computer update is closed while one runs.
            val open = showSingle && !rocketRunning
            Row(
                Modifier
                    .fillMaxWidth()
                    .clickable(enabled = !rocketRunning) { showSingle = !showSingle }
                    .padding(vertical = 8.dp),
                verticalAlignment = Alignment.CenterVertically,
                horizontalArrangement = Arrangement.SpaceBetween,
            ) {
                Text(
                    "One computer at a time",
                    style = MaterialTheme.typography.titleMedium,
                    color = if (rocketRunning) MaterialTheme.colorScheme.onSurfaceVariant
                    else Color.Unspecified,
                )
                Text(if (open) "▾" else "▸", style = MaterialTheme.typography.titleMedium)
            }
        }

        if (session.isBaseStation || (showSingle && !rocketRunning)) {
            Card {
                Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
                    Text("Firmware image", style = MaterialTheme.typography.titleMedium)
                    val bytes = pickedBytes
                    if (bytes != null) {
                        OtaRow("File", pickedName ?: "—")
                        OtaRow("Size", humanBytes(bytes.size.toLong()))
                    } else {
                        Text(
                            "No file selected",
                            style = MaterialTheme.typography.bodySmall,
                            color = MaterialTheme.colorScheme.onSurfaceVariant,
                        )
                    }
                    pickError?.let {
                        Text(it, color = MaterialTheme.colorScheme.error, style = MaterialTheme.typography.bodySmall)
                    }
                    verdict?.let { ImageVerdictBlock(it) }
                    OutlinedButton(
                        enabled = !busy,
                        // .bin has no registered MIME type; */* with the SAF picker
                        // is what actually lets the user reach a firmware file.
                        onClick = { picker.launch(arrayOf("*/*")) },
                    ) { Text(if (bytes == null) "Choose .bin…" else "Choose a different file…") }

                    androidx.compose.material3.HorizontalDivider()
                    CatalogBlock(
                        state = catalogState,
                        busy = busy,
                        onCheck = {
                            catalog.check(
                                expectedProject = expectedProject,
                                provisionedBoard =
                                    if (targetIsFc) identity.fcBoardRev else identity.ocBoardRev,
                                runningVersion =
                                    if (targetIsFc) identity.fcFirmwareVersion
                                    else identity.firmwareVersion,
                            )
                        },
                        onDownload = { catalog.download(it) },
                        onPrefetch = {
                            (catalogState as? FirmwareCatalogSession.State.Ready)
                                ?.let { catalog.prefetch(it.images) }
                        },
                        onDismiss = { catalog.reset() },
                    )
                }
            }

            if (!session.isBaseStation) {
                Card {
                    Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
                        Text("Target", style = MaterialTheme.typography.titleMedium)
                        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                            // Named, not "This device": the picker only appears for a
                            // rocket, whose BLE peer IS the Out Computer, and the choice
                            // that matters is OC vs FC — "this device" made the default
                            // read as "the whole rocket".
                            TargetChip("Out Computer", !targetIsFc, !busy) { targetIsFc = false }
                            TargetChip("Flight Computer", targetIsFc, !busy) { targetIsFc = true }
                        }
                        if (targetIsFc) {
                            Text(
                                "Relayed through the Out Computer. Starting takes longer, and the " +
                                    "new version shows once the Flight Computer reboots.",
                                style = MaterialTheme.typography.bodySmall,
                                color = MaterialTheme.colorScheme.onSurfaceVariant,
                            )
                        }
                    }
                }
            }

            // ── Action / status ──────────────────────────────────────────────
            // The words are the two apps' own ([UpdateScreenText], #2157 GAP-U7
            // and GAP-U8), and name the unit the RUN is for: the Target chips
            // above can have moved since it started.
            val name = identity.unitName.ifEmpty { session.connectedDeviceName }
            val flash: @Composable (failed: Boolean, completed: Boolean) -> Unit = { failed, completed ->
                FlashButton(
                    session,
                    pickedBytes,
                    targetIsFc = targetIsFc,
                    refused = verdict is EspImageVerdict.Refuse,
                    name = name,
                    failed = failed,
                    completed = completed,
                ) {
                    // A retry starts from a clean slate, as iOS's does.
                    if (ota.hasEnded) ota.reset()
                    ota.start(it, targetIsFc)
                }
            }
            when (val s = state) {
                is OtaSession.State.Idle -> flash(false, false)

                is OtaSession.State.Loading -> Row(
                    horizontalArrangement = Arrangement.spacedBy(10.dp),
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    CircularProgressIndicator(Modifier.padding(2.dp))
                    Text(UpdateScreenText.READING)
                }

                is OtaSession.State.Uploading -> Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
                    Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
                        Text(UpdateScreenText.SENDING)
                        Text(
                            "${humanBytes(s.bytesSent)} / ${humanBytes(s.totalBytes)}",
                            fontFamily = FontFamily.Monospace,
                            style = MaterialTheme.typography.bodySmall,
                        )
                    }
                    LinearProgressIndicator(
                        progress = {
                            if (s.totalBytes > 0) s.bytesSent.toFloat() / s.totalBytes else 0f
                        },
                        modifier = Modifier.fillMaxWidth(),
                    )
                    OutlinedButton(onClick = { ota.cancel() }, modifier = Modifier.fillMaxWidth()) {
                        Text("Cancel")
                    }
                }

                is OtaSession.State.Verifying -> Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
                    Row(
                        horizontalArrangement = Arrangement.spacedBy(10.dp),
                        verticalAlignment = Alignment.CenterVertically,
                    ) {
                        CircularProgressIndicator(Modifier.padding(2.dp))
                        Text(UpdateScreenText.checking(ota.unit))
                    }
                    OutlinedButton(onClick = { ota.cancel() }, modifier = Modifier.fillMaxWidth()) {
                        Text("Cancel")
                    }
                }

                is OtaSession.State.Rebooting -> Row(
                    horizontalArrangement = Arrangement.spacedBy(10.dp),
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    CircularProgressIndicator(Modifier.padding(2.dp))
                    // #1337: only a flash of the BLE peer's OWN firmware drops the
                    // link.  On an FC relay the peer is the out computer, which
                    // stays up while the FC reboots behind it, so there is no
                    // reconnect to wait through and promising one misreads the wait.
                    Text(UpdateScreenText.restarting(ota.unit, OtaSession.RECONNECT_TIMEOUT_MS / 1000))
                }

                is OtaSession.State.Verified -> Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
                    Text("✅ ${UpdateScreenText.UPDATED}", style = MaterialTheme.typography.titleMedium, color = tr.statusOk)
                    OtaRow(UpdateScreenText.PREVIOUS, ota.preFlashVersion.ifEmpty { "—" })
                    OtaRow(UpdateScreenText.NOW_RUNNING, s.newVersion)
                    flash(false, true)
                }

                is OtaSession.State.RollbackDetected -> Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
                    Text("↩ ${UpdateScreenText.WENT_BACK}", style = MaterialTheme.typography.titleMedium, color = tr.statusWarn)
                    Text(
                        UpdateScreenText.wentBack(ota.unit, s.version),
                        style = MaterialTheme.typography.bodySmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                    flash(false, true)
                }

                is OtaSession.State.VersionNotReported -> Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
                    Text("? ${UpdateScreenText.NOT_REPORTED}", style = MaterialTheme.typography.titleMedium, color = tr.statusWarn)
                    Text(
                        UpdateScreenText.notReported(ota.unit),
                        style = MaterialTheme.typography.bodySmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                    if (s.sentVersion.isNotEmpty()) OtaRow("Sent", s.sentVersion)
                    flash(false, true)
                }

                is OtaSession.State.Failed -> Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
                    Text("✕ ${UpdateScreenText.FAILED}", style = MaterialTheme.typography.titleMedium, color = MaterialTheme.colorScheme.error)
                    FailureLines(s, connected)
                    flash(true, false)
                }
            }
        }

        // Advice for a run still to come or under way; a finished one has its
        // own words above.
        if (!ota.hasEnded) {
            Text(
                UpdateScreenText.keepNear(
                    if (busy) ota.unit else UpdateUnit.of(targetIsFc, session.isBaseStation),
                ),
                style = MaterialTheme.typography.bodySmall,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
            )
        }
    }
}

/**
 * A failed update: the sentence, the line about a lost connection, and under
 * them, small, the unit's own word for whoever is asked to help (#2157, GAP-U7).
 */
@Composable
private fun FailureLines(failed: OtaSession.State.Failed, connected: Boolean) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    Text(failed.reason, style = MaterialTheme.typography.bodyMedium)
    // A retry needs the link, and the app never reconnects by itself.
    OtaReconnectHint.forFailedUpdate(connected)?.let {
        Text(it, style = MaterialTheme.typography.bodySmall, color = tr.statusWarn)
    }
    failed.detail?.let {
        Text(
            it,
            style = MaterialTheme.typography.labelSmall,
            fontFamily = FontFamily.Monospace,
            color = MaterialTheme.colorScheme.onSurfaceVariant,
        )
    }
}

/** #773: what the image says it is, and whether it belongs on this unit. */
/**
 * #773 step 4c: the published-release source, rendered from
 * [FirmwareCatalogSession.State] and nothing else.
 *
 * Every image the release holds for this unit is listed, not just the best
 * one. The catalog ranks a matching board first and an unsuffixed image
 * second, but it deliberately refuses to DEFAULT to a revision this board is
 * not — so when `best` is null the list is still here for a deliberate
 * choice, with the reason said out loud rather than an empty panel.
 */
@Composable
private fun CatalogBlock(
    state: FirmwareCatalogSession.State,
    busy: Boolean,
    onCheck: () -> Unit,
    onDownload: (FirmwareImage) -> Unit,
    onPrefetch: () -> Unit,
    onDismiss: () -> Unit,
) {
    when (state) {
        is FirmwareCatalogSession.State.Idle -> OutlinedButton(
            enabled = !busy, onClick = onCheck,
        ) { Text("Check for a published release…") }

        is FirmwareCatalogSession.State.Checking -> Row(
            horizontalArrangement = Arrangement.spacedBy(10.dp),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            CircularProgressIndicator(Modifier.padding(2.dp))
            Text("Looking for a release…", style = MaterialTheme.typography.bodySmall)
        }

        is FirmwareCatalogSession.State.Ready -> Column(
            verticalArrangement = Arrangement.spacedBy(6.dp),
        ) {
            Text(
                "Release ${state.release.tag}",
                style = MaterialTheme.typography.bodyMedium,
            )
            if (state.offline) {
                // The images are real and still verified on the way out; it is
                // the CATALOG that may be older than what has since been
                // published, and the operator should know which they are
                // looking at rather than assume it is current.
                Text(
                    "Offline: showing what this phone saved earlier. A newer release may exist.",
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
            if (state.alreadyRunning) {
                // Not hidden and not blocked: re-flashing the running version
                // is a legitimate repair. It just should not look like an
                // update when it is not one.
                Text(
                    "This unit already runs this build, so this is a re-flash, not an update.",
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
            if (state.best == null) {
                Text(
                    if (state.boardKnown) {
                        "Nothing in this release is built for this board. Choose one only " +
                            "if you know it fits."
                    } else {
                        // Different problem, different sentence: we do not know
                        // what this board is, so we cannot rank the images at
                        // all. Guessing here recommended the mini's image to a
                        // V9 (#773, bench 2026-09-10).
                        "This unit hasn't reported its board revision. Choose the image " +
                            "that matches your hardware."
                    },
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.error,
                )
            }
            state.images.forEach { img ->
                OutlinedButton(
                    enabled = !busy,
                    onClick = { onDownload(img) },
                    modifier = Modifier.fillMaxWidth(),
                ) {
                    Text(
                        (if (img == state.best) "✓ " else "") +
                            "${img.summary} · ${humanBytes(img.sizeBytes)}" +
                            // What is already on the phone, so the operator can
                            // see at a glance what a dead signal still leaves.
                            (if (img.sha256 in state.held) " · on this phone" else ""),
                        style = MaterialTheme.typography.bodySmall,
                    )
                }
            }
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                // The "do this at home" action, which is what makes a field
                // with no signal survivable at all.
                OutlinedButton(enabled = !busy, onClick = onPrefetch) {
                    Text("Download all for offline use", style = MaterialTheme.typography.bodySmall)
                }
                TextButton(enabled = !busy, onClick = onDismiss) { Text("Cancel") }
            }
        }

        is FirmwareCatalogSession.State.Prefetching -> Row(
            horizontalArrangement = Arrangement.spacedBy(10.dp),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            CircularProgressIndicator(Modifier.padding(2.dp))
            Text(
                "Downloading ${state.index} of ${state.total}: ${state.image.file}…",
                style = MaterialTheme.typography.bodySmall,
            )
        }

        is FirmwareCatalogSession.State.Prefetched -> Column(
            verticalArrangement = Arrangement.spacedBy(4.dp),
        ) {
            Text(
                "${state.stored} image(s) ready offline · ${humanBytes(state.bytesHeld)} on this phone",
                style = MaterialTheme.typography.bodySmall,
            )
            if (state.failed.isNotEmpty()) {
                // Named rather than counted: knowing WHICH one is missing is
                // what lets someone retry the one that matters before leaving.
                Text(
                    "Could not download: ${state.failed.joinToString(", ")}",
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.error,
                )
            }
            OutlinedButton(enabled = !busy, onClick = onCheck) { Text("Back to the list") }
        }

        is FirmwareCatalogSession.State.Downloading -> Row(
            horizontalArrangement = Arrangement.spacedBy(10.dp),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            CircularProgressIndicator(Modifier.padding(2.dp))
            Text(
                "Downloading ${state.image.file}…",
                style = MaterialTheme.typography.bodySmall,
            )
        }

        // Terminal only for an instant: the screen picks the bytes up and
        // resets the session, so this is what a stray recomposition sees.
        is FirmwareCatalogSession.State.Downloaded -> Text(
            "Downloaded ${state.image.file}",
            style = MaterialTheme.typography.bodySmall,
        )

        is FirmwareCatalogSession.State.Failed -> Column(
            verticalArrangement = Arrangement.spacedBy(4.dp),
        ) {
            Text(
                state.reason,
                color = MaterialTheme.colorScheme.error,
                style = MaterialTheme.typography.bodySmall,
            )
            OutlinedButton(enabled = !busy, onClick = onCheck) { Text("Try again") }
        }
    }
}

@Composable
private fun ImageVerdictBlock(verdict: EspImageVerdict) {
    val img = when (verdict) {
        is EspImageVerdict.Ok -> verdict.image
        is EspImageVerdict.Warn -> verdict.image
        is EspImageVerdict.Refuse -> verdict.image
    }
    Column(verticalArrangement = Arrangement.spacedBy(2.dp)) {
        if (img != null) {
            OtaRow("Program", img.projectName)
            OtaRow("Version", img.version)
            OtaRow("Built for", img.chipName)
            OtaRow("Built", "${img.buildDate} ${img.buildTime}")
        }
        when (verdict) {
            is EspImageVerdict.Ok -> Text(
                "Matches this unit",
                color = MaterialTheme.colorScheme.primary,
                style = MaterialTheme.typography.bodySmall,
            )
            is EspImageVerdict.Warn -> Text(
                verdict.reason,
                color = MaterialTheme.colorScheme.tertiary,
                style = MaterialTheme.typography.bodySmall,
            )
            is EspImageVerdict.Refuse -> Text(
                verdict.reason,
                color = MaterialTheme.colorScheme.error,
                style = MaterialTheme.typography.bodySmall,
            )
        }
    }
}

/**
 * The Flash button of the one-computer update, with what keeps it off and the
 * question it asks first (#2157, GAP-U2). Before this it was off only for no
 * file, no link or a refused image, and it started with no question, while the
 * whole-board update beside it refused in flight, while firing and on a low
 * battery, and asked about the charges. Now both go by [RocketUpdatePlan], and
 * say the same words. iOS twin: ComputerFlashButton.
 *
 * The reasons are kept apart deliberately. A refused image ([refused]) prints
 * nothing here: its own explanation is already on screen, in red, right above.
 * It once arrived folded into "connected", and printed "Not connected" under a
 * Device card that said Connected (bench, 2026-09-10).
 */
@Composable
internal fun FlashButton(
    session: DeviceSession,
    bytes: ByteArray?,
    /** The flight computer, through the out computer. Never true for a base station. */
    targetIsFc: Boolean,
    refused: Boolean,
    /** The unit's name, for the button. */
    name: String = "",
    /** The last run failed: the button starts the same file again. */
    failed: Boolean = false,
    /** The last run reached the unit: choosing a file is the way to the next one. */
    completed: Boolean = false,
    onFlash: (ByteArray) -> Unit,
) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    val connected by session.isConnected.collectAsState()
    val gate by remember(session) {
        session.telemetry.map { FlashGate(RocketStartGate(it), it.bsSoc) }.distinctUntilChanged()
    }.collectAsState(initial = FlashGate(RocketStartGate("UNKNOWN", false, null), null))
    // Asked again on every frame: a rocket last heard in flight stops
    // counting after a while, with no frame of its own to say so.
    val heardInFlight by remember(session) {
        combine(session.remoteRockets, session.telemetry) { _, _ -> session.hearsRocketInFlight() }
            .distinctUntilChanged()
    }.collectAsState(initial = session.hearsRocketInFlight())
    var asking by remember { mutableStateOf(false) }

    val refusal = RocketUpdatePlan.computerStartRefusal(
        isConnected = connected,
        isBaseStation = session.isBaseStation,
        state = gate.rocket.state,
        pyroArmed = gate.rocket.pyroArmed,
        soc = gate.rocket.soc,
        battery = gate.rocket.battery,
        volts = gate.rocket.volts,
        heardInFlight = heardInFlight,
        baseSoc = gate.baseSoc,
    )
    val asksAboutCharges = RocketUpdatePlan.asksAboutCharges(session.isBaseStation)

    Button(
        enabled = bytes != null && !refused && refusal == null && !completed,
        onClick = { if (asksAboutCharges) asking = true else bytes?.let(onFlash) },
        modifier = Modifier.fillMaxWidth(),
    ) { Text(UpdateScreenText.flash(failed, targetIsFc, name)) }
    // Off, gray, with the reason under it. Not after a finished run, which
    // says its own, and not "connect first" after a failure: the line about
    // the lost connection is already there.
    val silent = completed || (failed && refusal == RocketUpdateRefusal.NOT_CONNECTED)
    if (silent) {
        // nothing
    } else if (refusal != null) {
        Text(
            if (session.isBaseStation) refusal.message(gate.baseSoc) else gate.rocket.message(refusal),
            style = MaterialTheme.typography.bodySmall,
            color = MaterialTheme.colorScheme.error,
        )
    } else if (asksAboutCharges && gate.rocket.chargeUnknown) {
        Text(RocketUpdateText.CHARGE_UNKNOWN, style = MaterialTheme.typography.bodySmall, color = tr.statusWarn)
    }

    if (asking) {
        val computer = if (targetIsFc) RocketComputer.FLIGHT_COMPUTER else RocketComputer.OUT_COMPUTER
        AlertDialog(
            onDismissRequest = { asking = false },
            title = { Text(RocketUpdateText.title(computer)) },
            text = { Text(RocketUpdateText.QUESTION) },
            confirmButton = {
                TextButton(onClick = {
                    asking = false
                    // The rocket may have left the pad while the question stood.
                    if (refusal == null && !refused) bytes?.let(onFlash)
                }) { Text(RocketUpdateText.CONFIRM) }
            },
            dismissButton = { TextButton(onClick = { asking = false }) { Text(RocketUpdateText.CANCEL) } },
        )
    }
}

/** What the Flash button reads off the telemetry, so it does not recompose per frame. */
private data class FlashGate(
    val rocket: RocketStartGate,
    /** A base station's own battery ("bsoc"). */
    val baseSoc: Float?,
)

@Composable
private fun TargetChip(label: String, selected: Boolean, enabled: Boolean, onClick: () -> Unit) {
    if (selected) {
        Button(onClick = onClick, enabled = enabled) { Text(label) }
    } else {
        OutlinedButton(onClick = onClick, enabled = enabled) { Text(label) }
    }
}

@Composable
private fun OtaRow(label: String, value: String) {
    Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
        Text(label, color = MaterialTheme.colorScheme.onSurfaceVariant)
        Text(value, fontFamily = FontFamily.Monospace, style = MaterialTheme.typography.bodySmall)
    }
}

private fun humanBytes(n: Long): String = when {
    n >= 1_048_576 -> String.format(Locale.ROOT, "%.2f MB", n / 1_048_576.0)
    n >= 1024 -> String.format(Locale.ROOT, "%.1f kB", n / 1024.0)
    else -> "$n B"
}

/**
 * Device-less OTA progress, shown while the device is away rebooting and the
 * normal device UI has unmounted.  Bench 2026-07-28: without this the app
 * dropped to the scanner mid-flash — the OTA state survived (it is fleet-keyed
 * in AppContainer), but the user lost sight of it exactly when reassurance
 * matters most.
 */
@Composable
fun OtaProgressScreen(ota: OtaSession) {
    val state by ota.state.collectAsState()
    // #1063: a terminal state is not "in progress", and the don't-power-cycle
    // line below is actively wrong once the run is over.
    val terminal = state is OtaSession.State.Failed ||
        state is OtaSession.State.Verified ||
        state is OtaSession.State.RollbackDetected ||
        state is OtaSession.State.VersionNotReported
    BackHandler(enabled = terminal) { ota.reset() }
    Column(
        Modifier.fillMaxSize().padding(24.dp),
        verticalArrangement = Arrangement.spacedBy(12.dp, Alignment.CenterVertically),
        horizontalAlignment = Alignment.CenterHorizontally,
    ) {
        Text(
            when (state) {
                is OtaSession.State.Failed -> UpdateScreenText.FAILED
                is OtaSession.State.Verified -> UpdateScreenText.UPDATED
                is OtaSession.State.RollbackDetected -> UpdateScreenText.WENT_BACK
                is OtaSession.State.VersionNotReported -> UpdateScreenText.NOT_REPORTED
                else -> "Firmware Update"
            },
            style = MaterialTheme.typography.titleLarge,
        )
        // The same words as the firmware screen's own status ([UpdateScreenText]).
        when (val s = state) {
            is OtaSession.State.Uploading -> {
                Text(UpdateScreenText.SENDING)
                Text("${humanBytes(s.bytesSent)} / ${humanBytes(s.totalBytes)}", fontFamily = FontFamily.Monospace)
                LinearProgressIndicator(
                    progress = { if (s.totalBytes > 0) s.bytesSent.toFloat() / s.totalBytes else 0f },
                    modifier = Modifier.fillMaxWidth(),
                )
            }
            is OtaSession.State.Verifying -> {
                CircularProgressIndicator()
                Text(UpdateScreenText.checking(ota.unit))
            }
            is OtaSession.State.Rebooting -> {
                CircularProgressIndicator()
                Text(UpdateScreenText.restarting(ota.unit, OtaSession.RECONNECT_TIMEOUT_MS / 1000))
            }
            // #1063: the three terminal states used to fall into the `else`
            // below — a spinner and "Working…" under a header that still said
            // "in progress", with the reason OtaSession had written (which
            // names the remedy) never shown at all.
            //
            // This screen shows only while the device is gone from the fleet,
            // so the phone is not connected to it.
            is OtaSession.State.Failed -> FailureLines(s, connected = false)
            is OtaSession.State.Verified -> {
                OtaRow(UpdateScreenText.NOW_RUNNING, s.newVersion)
            }
            is OtaSession.State.VersionNotReported -> {
                Text(
                    UpdateScreenText.notReported(ota.unit),
                    style = MaterialTheme.typography.bodyMedium,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
            is OtaSession.State.RollbackDetected -> {
                Text(
                    UpdateScreenText.wentBack(ota.unit, s.version),
                    style = MaterialTheme.typography.bodyMedium,
                    color = MaterialTheme.colorScheme.error,
                )
            }
            else -> {
                CircularProgressIndicator()
                Text(UpdateScreenText.READING)
            }
        }
        if (terminal) {
            Button(onClick = { ota.reset() }) { Text("Dismiss") }
        } else {
            Text(
                UpdateScreenText.keepNear(ota.unit),
                style = MaterialTheme.typography.bodySmall,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
            )
        }
    }
}

/**
 * The picked file's name as the picker shows it, else the end of its URI.
 * Also names a .trfw another app hands over (MainActivity).
 */
internal fun displayName(context: android.content.Context, uri: Uri): String =
    runCatching {
        context.contentResolver.query(uri, null, null, null, null)?.use { c ->
            val i = c.getColumnIndex(OpenableColumns.DISPLAY_NAME)
            if (i >= 0 && c.moveToFirst()) c.getString(i) else null
        }
    }.getOrNull() ?: uri.lastPathSegment.orEmpty()

// ── Update the board (docs/plans/rocket-firmware-bundle.md) ──────────────
// iOS twin: RocketUpdateSection.swift, worded the same.

/**
 * Two picked images sorted into the out computer's and the flight computer's,
 * each checked against the connected rocket (iOS `RocketUpdatePick.Pair`).
 */
internal class RocketPickedPair(
    val oc: ByteArray,
    val fc: ByteArray,
    val ocImage: EspAppImage,
    val fcImage: EspAppImage,
    val ocVerdict: EspImageVerdict,
    val fcVerdict: EspImageVerdict,
    /**
     * Where the pair came from, for the card: the files picked, a .trfw's
     * name and tag, or a release.
     */
    val source: String,
) {
    val target: RocketUpdateTarget get() = RocketUpdateTarget(ocImage.version, fcImage.version)
    val refused: Boolean
        get() = ocVerdict is EspImageVerdict.Refuse || fcVerdict is EspImageVerdict.Refuse
}

/** The two-file pick: a pair, or why the files are not one (iOS `RocketUpdatePick`). */
internal data class RocketPairPick(val pair: RocketPickedPair? = null, val error: String? = null)

/**
 * Read the picked files and check them against the connected rocket: a
 * .trfw, or the two .bin files (iOS `RocketUpdatePick.load`). [files] are
 * each file's name and bytes, in the order picked.
 */
internal fun loadRocketPick(files: List<Pair<String, ByteArray>>, identity: DeviceIdentity): RocketPairPick {
    val single = files.singleOrNull()
    if (single != null &&
        (RocketPackage.looksLikePackage(single.second) ||
            single.first.substringAfterLast('.', "").lowercase() == RocketPackage.FILE_EXTENSION)
    ) {
        return pickRocketPackage(single.second, single.first, identity)
    }
    return pickRocketPair(files.map { it.second }, identity, source = files.joinToString(" + ") { it.first })
}

/** A .trfw's two images, checked like two picked files (iOS `RocketUpdatePick.loadPackage`). */
internal fun pickRocketPackage(data: ByteArray, name: String, identity: DeviceIdentity): RocketPairPick =
    when (val r = RocketPackage.read(data)) {
        is RocketPackageResult.Failed -> RocketPairPick(error = r.why.message)
        is RocketPackageResult.Ok ->
            pickRocketPair(listOf(r.value.oc, r.value.fc), identity, source = "$name (${r.value.tag})")
    }

/**
 * A release's pair, downloaded and matched against its manifest, checked like
 * two picked files: the images' own headers are the last word (iOS
 * `RocketUpdatePick.adopt`).
 */
internal fun adoptRocketRelease(
    releaseTag: String,
    oc: ByteArray,
    fc: ByteArray,
    identity: DeviceIdentity,
): RocketPairPick = pickRocketPair(listOf(oc, fc), identity, source = "Release $releaseTag")

/**
 * Sort the images into a pair ([RocketUpdatePlan.pair]) and check each
 * against the connected rocket (iOS `RocketUpdatePick.evaluate`).
 */
internal fun pickRocketPair(datas: List<ByteArray>, identity: DeviceIdentity, source: String): RocketPairPick {
    val images = datas.map { EspImage.parse(it) }
    return when (val p = RocketUpdatePlan.pair(images.map { it?.projectName }, images.map { it?.version })) {
        is RocketUpdatePairing.Refuse -> RocketPairPick(error = p.why.message)
        is RocketUpdatePairing.Pair -> {
            val ocImage = images[p.oc]
            val fcImage = images[p.fc]
            if (ocImage == null || fcImage == null) {
                RocketPairPick(error = RocketUpdatePairRefusal.NOT_FIRMWARE.message)
            } else {
                RocketPairPick(
                    pair = RocketPickedPair(
                        oc = datas[p.oc], fc = datas[p.fc], ocImage = ocImage, fcImage = fcImage,
                        ocVerdict = EspImage.check(
                            datas[p.oc], EspImage.PROJECT_OC, expectedChipId = 0x0009,
                            runningVersion = identity.firmwareVersion,
                            provisionedBoard = identity.ocBoardRev,
                        ),
                        // The flight computer's chip differs by board, so it is
                        // not checked, as on the single-computer path.
                        fcVerdict = EspImage.check(
                            datas[p.fc], EspImage.PROJECT_FC, expectedChipId = null,
                            runningVersion = identity.fcFirmwareVersion,
                            provisionedBoard = identity.fcBoardRev,
                        ),
                        source = source,
                    ),
                )
            }
        }
    }
}

/** What a start refusal reads off the telemetry, so the card does not recompose per frame. */
private data class RocketStartGate(
    val state: String,
    val pyroArmed: Boolean,
    val soc: Float?,
    val battery: BatteryCode = BatteryCode.PERCENT,
    /** Of a LiFePO4 pack, which has no percentage; null for any other. */
    val volts: Float? = null,
) {
    constructor(t: TelemetryData) : this(
        t.state, t.pyroArmed, t.soc, t.batteryCode, t.voltage.takeIf { t.batteryCode != BatteryCode.PERCENT },
    )

    val chargeUnknown: Boolean get() = if (battery == BatteryCode.PERCENT) soc == null else volts == null

    fun message(refusal: RocketUpdateRefusal): String = refusal.message(soc, battery, volts)
}

/**
 * "Update the board": pick the out computer's and the flight computer's images
 * together and update both in one run. Every control goes through the fleet
 * dispatcher, where the run lives.
 */
@Composable
internal fun RocketUpdateCard(
    session: DeviceSession,
    rocket: RocketUpdateSession,
    ota: OtaSession,
    store: RocketUpdateStore,
    fleetScope: CoroutineScope,
    pick: RocketPairPick,
    onChoosePair: () -> Unit,
    onClearPick: () -> Unit,
    /** A new pick from a .trfw handed over or a release's pair. */
    onPick: (RocketPairPick) -> Unit,
    release: RocketReleaseSession,
    inbox: RocketPackageInbox,
) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    val phase by rocket.phase.collectAsState()
    val releaseState by release.state.collectAsState()
    val pending by inbox.pending.collectAsState()
    val otaState by ota.state.collectAsState()
    val identity by session.identity.collectAsState()
    val connected by session.isConnected.collectAsState()
    val hasTelemetry by session.hasReceivedTelemetry.collectAsState()
    val gate by remember(session) {
        session.telemetry.map { RocketStartGate(it) }.distinctUntilChanged()
    }.collectAsState(initial = RocketStartGate("UNKNOWN", false, null))
    val records by store.records.collectAsState()
    var confirmingStart by remember { mutableStateOf(false) }
    var confirmingDiscard by remember { mutableStateOf(false) }

    // State read off the rocket.
    val record = identity.unitId.takeIf { it.isNotEmpty() }?.let { records[it] }
    val unfinished = RocketUpdatePlan.unfinished(
        pending = record?.target,
        runningOc = identity.firmwareVersion,
        runningFc = identity.fcFirmwareVersion,
    )
    val refusal = RocketUpdatePlan.startRefusal(
        isConnected = connected,
        isBaseStation = session.isBaseStation,
        hasTelemetry = hasTelemetry,
        state = gate.state,
        pyroArmed = gate.pyroArmed,
        soc = gate.soc,
        battery = gate.battery,
        volts = gate.volts,
    )
    val running = RocketUpdateSession.isRunning(phase)

    // A .trfw opened from another app waits in the inbox for this screen: on
    // first showing, and whenever another arrives (iOS onAppear + onChange).
    androidx.compose.runtime.LaunchedEffect(pending) {
        if (RocketUpdateSession.isRunning(rocket.phase.value)) return@LaunchedEffect
        val r = inbox.take() ?: return@LaunchedEffect
        onPick(pickRocketPackage(r.data, r.name, session.identity.value))
    }
    // Downloaded is terminal only for an instant: the pick takes the bytes.
    androidx.compose.runtime.LaunchedEffect(releaseState) {
        val done = releaseState as? RocketReleaseSession.State.Downloaded ?: return@LaunchedEffect
        onPick(adoptRocketRelease(done.release.tag, done.oc, done.fc, session.identity.value))
        release.reset()
    }
    val checkRelease = {
        release.check(
            ocBoard = identity.ocBoardRev,
            runningOc = identity.firmwareVersion,
            runningFc = identity.fcFirmwareVersion,
        )
    }

    Card {
        Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
            Text("Update the board", style = MaterialTheme.typography.titleMedium)
            Text(
                "Updates the out computer and the flight computer together, in the right " +
                    "order, and checks both at the end. About 3 to 5 minutes; keep the phone " +
                    "next to the rocket.",
                style = MaterialTheme.typography.bodySmall,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
            )

            if (!running && unfinished.isNotEmpty() && record != null) {
                Column(
                    Modifier
                        .fillMaxWidth()
                        .background(tr.statusWarn.copy(alpha = 0.12f), RoundedCornerShape(8.dp))
                        .padding(10.dp),
                    verticalArrangement = Arrangement.spacedBy(6.dp),
                ) {
                    Text("⚠ Update not finished", style = MaterialTheme.typography.titleSmall, color = tr.statusWarn)
                    Text(
                        "The update to ${RocketUpdatePlan.commit(record.target.ocVersion) ?: record.target.ocVersion} " +
                            "still has to reach the " +
                            unfinished.joinToString(" and ") { it.label } +
                            ". Don't fly the rocket until it has.",
                        style = MaterialTheme.typography.bodySmall,
                    )
                    refusal?.let {
                        Text(
                            gate.message(it),
                            style = MaterialTheme.typography.bodySmall,
                            color = MaterialTheme.colorScheme.error,
                        )
                    }
                    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                        Button(
                            enabled = refusal == null,
                            onClick = { fleetScope.launch { rocket.finish() } },
                        ) { Text("Finish update") }
                        OutlinedButton(
                            onClick = { confirmingDiscard = true },
                            colors = ButtonDefaults.outlinedButtonColors(contentColor = tr.statusBad),
                        ) { Text("Discard") }
                    }
                }
            }

            when (val p = phase) {
                is RocketUpdateSession.Phase.Idle -> RocketPickBlock(
                    pick = pick,
                    refusal = refusal?.let { gate.message(it) },
                    socUnknown = gate.chargeUnknown,
                    onChoosePair = onChoosePair,
                    onUpdate = { confirmingStart = true },
                    release = {
                        RocketReleaseBlock(
                            state = releaseState,
                            onCheck = checkRelease,
                            onUse = { release.download(it) },
                            onKeep = { release.download(it, keepOnly = true) },
                            onCancel = { release.reset() },
                        )
                    },
                )

                is RocketUpdateSession.Phase.Flashing -> Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
                    Text("Step ${p.step} of ${p.of}: updating the ${p.computer.label}")
                    val up = otaState as? OtaSession.State.Uploading
                    if (up != null) {
                        LinearProgressIndicator(
                            progress = { if (up.totalBytes > 0) up.bytesSent.toFloat() / up.totalBytes else 0f },
                            modifier = Modifier.fillMaxWidth(),
                        )
                        Text(
                            "${humanBytes(up.bytesSent)} / ${humanBytes(up.totalBytes)}",
                            fontFamily = FontFamily.Monospace,
                            style = MaterialTheme.typography.bodySmall,
                            color = MaterialTheme.colorScheme.onSurfaceVariant,
                        )
                    } else {
                        RocketWaitRow(rocketOtaLine(otaState, p.computer))
                    }
                    RocketCancelButton { fleetScope.launch { rocket.cancel() } }
                }

                is RocketUpdateSession.Phase.StartingFlightComputer -> Column(
                    verticalArrangement = Arrangement.spacedBy(6.dp),
                ) {
                    RocketWaitRow("Starting the flight computer…")
                    RocketCancelButton { fleetScope.launch { rocket.cancel() } }
                }

                is RocketUpdateSession.Phase.Confirming -> Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
                    RocketWaitRow("Waiting for the ${p.computer.label} to confirm its new firmware…")
                    RocketCancelButton { fleetScope.launch { rocket.cancel() } }
                }

                is RocketUpdateSession.Phase.Done -> Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
                    Text("✅ Board updated", style = MaterialTheme.typography.titleMedium, color = tr.statusOk)
                    OtaRow("Out computer", p.target.ocVersion)
                    OtaRow("Flight computer", p.target.fcVersion)
                    OutlinedButton(onClick = {
                        onClearPick()
                        fleetScope.launch { rocket.reset() }
                    }) { Text("Done") }
                }

                is RocketUpdateSession.Phase.Failed -> Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
                    Text(
                        "✕ Update stopped",
                        style = MaterialTheme.typography.titleMedium,
                        color = MaterialTheme.colorScheme.error,
                    )
                    Text(p.reason, style = MaterialTheme.typography.bodySmall)
                    OtaReconnectHint.forFailedUpdate(connected)?.let {
                        Text(it, style = MaterialTheme.typography.bodySmall, color = tr.statusWarn)
                    }
                    OutlinedButton(onClick = { fleetScope.launch { rocket.reset() } }) { Text("OK") }
                }
            }
        }
    }

    if (confirmingStart) {
        AlertDialog(
            onDismissRequest = { confirmingStart = false },
            // The same question as before one computer is flashed (FlashButton).
            title = { Text(RocketUpdateText.BOARD_TITLE) },
            text = { Text(RocketUpdateText.QUESTION) },
            confirmButton = {
                TextButton(onClick = {
                    confirmingStart = false
                    val pair = pick.pair
                    if (pair != null && !pair.refused) {
                        fleetScope.launch {
                            rocket.start(pair.oc, pair.fc, pair.target, RocketUpdatePlan.Mode.FULL)
                        }
                    }
                }) { Text(RocketUpdateText.CONFIRM) }
            },
            dismissButton = { TextButton(onClick = { confirmingStart = false }) { Text(RocketUpdateText.CANCEL) } },
        )
    }

    if (confirmingDiscard) {
        AlertDialog(
            onDismissRequest = { confirmingDiscard = false },
            title = { Text("Discard the unfinished update?") },
            text = {
                Text(
                    "Settings are sent to the board again. Its two computers may still be on " +
                        "different firmware: don't fly it until they match.",
                )
            },
            confirmButton = {
                TextButton(
                    onClick = {
                        confirmingDiscard = false
                        val unit = identity.unitId
                        fleetScope.launch { rocket.discard(unit) }
                    },
                    colors = ButtonDefaults.textButtonColors(contentColor = tr.statusBad),
                ) { Text("Discard") }
            },
            dismissButton = { TextButton(onClick = { confirmingDiscard = false }) { Text("Cancel") } },
        )
    }
}

/** Find the release's pair or choose the files, see what they are, and start. */
@Composable
private fun RocketPickBlock(
    pick: RocketPairPick,
    refusal: String?,
    socUnknown: Boolean,
    onChoosePair: () -> Unit,
    onUpdate: () -> Unit,
    /** The published release's pair ([RocketReleaseBlock]). */
    release: @Composable () -> Unit,
) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
        release()

        // .bin and .trfw have no MIME type a picker knows; */* is what reaches the files.
        OutlinedButton(onClick = onChoosePair) {
            Text(
                if (pick.pair == null) "Choose a .trfw file…"
                else "Choose a different file…",
            )
        }
        pick.error?.let {
            Text(it, style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.error)
        }
        val pair = pick.pair ?: return@Column
        Text(
            pair.source,
            style = MaterialTheme.typography.bodySmall,
            color = MaterialTheme.colorScheme.onSurfaceVariant,
        )
        RocketImageRows("Out computer", pair.ocImage, pair.ocVerdict)
        RocketImageRows("Flight computer", pair.fcImage, pair.fcVerdict)
        if (refusal != null) {
            Text(refusal, style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.error)
        } else if (socUnknown) {
            Text(
                RocketUpdateText.CHARGE_UNKNOWN,
                style = MaterialTheme.typography.bodySmall,
                color = tr.statusWarn,
            )
        }
        Button(
            enabled = !pair.refused && refusal == null,
            onClick = onUpdate,
            modifier = Modifier.fillMaxWidth(),
        ) { Text("Update board") }
    }
}

/**
 * The published release's pair for this rocket (Phase 2), rendered from
 * [RocketReleaseSession.State] and nothing else (iOS `releaseBlock`). Sizes
 * read as [humanBytes], as everywhere on this screen, where iOS uses its
 * ByteCountFormatter.
 */
@Composable
private fun RocketReleaseBlock(
    state: RocketReleaseSession.State,
    onCheck: () -> Unit,
    onUse: (FirmwareBundle) -> Unit,
    onKeep: (FirmwareBundle) -> Unit,
    onCancel: () -> Unit,
) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    val caption = MaterialTheme.typography.bodySmall
    val secondary = MaterialTheme.colorScheme.onSurfaceVariant
    when (state) {
        is RocketReleaseSession.State.Idle ->
            OutlinedButton(onClick = onCheck) { Text("Check for a published release…") }

        is RocketReleaseSession.State.Checking -> RocketWaitRow("Looking for a release…")

        is RocketReleaseSession.State.Ready -> Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
            Text("Release ${state.release.tag}", style = MaterialTheme.typography.bodyMedium)
            if (state.offline) {
                Text(
                    "Offline: showing what this phone saved earlier. A newer release may exist.",
                    style = caption,
                    color = secondary,
                )
            }
            val b = state.bundle
            if (b != null) {
                OtaRow("Out computer", b.oc.version)
                OtaRow("Flight computer", b.fc.version)
                if (b.oc.sha256 in state.held && b.fc.sha256 in state.held) {
                    Text("Both images are on this phone.", style = caption, color = secondary)
                }
                if (state.alreadyRunning) {
                    Text(
                        "This board already runs this pair, so this is a re-flash, not an update.",
                        style = caption,
                        color = secondary,
                    )
                }
                Row(
                    horizontalArrangement = Arrangement.spacedBy(8.dp),
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    OutlinedButton(onClick = { onUse(b) }) { Text("Use this release") }
                    TextButton(onClick = { onKeep(b) }) {
                        Text("Download for offline use", style = caption)
                    }
                }
            } else {
                Text(
                    if (state.boardKnown) {
                        "This release has no firmware for this board. Use files instead."
                    } else {
                        "This board hasn't reported its revision, so the release's pair can't be " +
                            "chosen. Use files instead."
                    },
                    style = caption,
                    color = tr.statusWarn,
                )
            }
            TextButton(onClick = onCancel) { Text("Cancel", style = caption) }
        }

        is RocketReleaseSession.State.Downloading ->
            RocketWaitRow("Downloading ${state.index} of 2: ${state.image.file}…")

        // Terminal only for an instant: the card's effect hands the bytes to the pick.
        is RocketReleaseSession.State.Downloaded ->
            Text("Downloaded ${state.release.tag}", style = caption)

        is RocketReleaseSession.State.Kept -> Column(verticalArrangement = Arrangement.spacedBy(4.dp)) {
            Text(
                "Both images of ${state.release.tag} are on this phone for offline use · " +
                    "${humanBytes(state.bytesHeld)} of firmware held",
                style = caption,
            )
            TextButton(onClick = onCheck) { Text("Back to the release", style = caption) }
        }

        is RocketReleaseSession.State.Failed -> Column(verticalArrangement = Arrangement.spacedBy(4.dp)) {
            Text(state.reason, style = caption, color = MaterialTheme.colorScheme.error)
            TextButton(onClick = onCheck) { Text("Try again", style = caption) }
        }
    }
}

@Composable
private fun RocketImageRows(title: String, img: EspAppImage, verdict: EspImageVerdict) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    Column(verticalArrangement = Arrangement.spacedBy(2.dp)) {
        OtaRow(title, img.version)
        when (verdict) {
            is EspImageVerdict.Ok -> Text(
                "Matches this board",
                style = MaterialTheme.typography.bodySmall,
                color = tr.statusOk,
            )
            is EspImageVerdict.Warn -> Text(
                verdict.reason,
                style = MaterialTheme.typography.bodySmall,
                color = tr.statusWarn,
            )
            is EspImageVerdict.Refuse -> Text(
                verdict.reason,
                style = MaterialTheme.typography.bodySmall,
                color = MaterialTheme.colorScheme.error,
            )
        }
    }
}

@Composable
private fun RocketWaitRow(text: String) {
    Row(
        horizontalArrangement = Arrangement.spacedBy(10.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        CircularProgressIndicator(Modifier.padding(2.dp))
        Text(text, style = MaterialTheme.typography.bodySmall)
    }
}

@Composable
private fun RocketCancelButton(onCancel: () -> Unit) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    OutlinedButton(
        onClick = onCancel,
        colors = ButtonDefaults.outlinedButtonColors(contentColor = tr.statusBad),
    ) { Text("Cancel") }
}

/** What the transfer is doing between its progress bars (iOS `otaLine`). */
private fun rocketOtaLine(state: OtaSession.State, computer: RocketComputer): String = when (state) {
    is OtaSession.State.Loading -> "Preparing the image…"
    is OtaSession.State.Verifying -> "Checking the image on the ${computer.label}…"
    is OtaSession.State.Rebooting ->
        if (computer == RocketComputer.FLIGHT_COMPUTER) "Flight computer restarting…"
        else "Out computer restarting, waiting for it to reconnect…"
    else -> "Waiting for the ${computer.label}…"
}
