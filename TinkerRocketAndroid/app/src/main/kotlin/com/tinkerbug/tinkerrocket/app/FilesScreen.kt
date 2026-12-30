package com.tinkerbug.tinkerrocket.app

import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Checkbox
import androidx.compose.material3.TextButton
import androidx.compose.foundation.clickable
import android.content.Context
import android.os.SystemClock
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.material3.Button
import androidx.compose.material3.Card
import androidx.compose.material3.CircularProgressIndicator
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.platform.testTag
import androidx.compose.ui.unit.dp
import com.tinkerbug.tinkerrocket.app.theme.LocalUnitSystem
import com.tinkerbug.tinkerrocket.protocol.BsLogCsvGenerator
import com.tinkerbug.tinkerrocket.protocol.CsvGenerator
import com.tinkerbug.tinkerrocket.protocol.FileInfo
import com.tinkerbug.tinkerrocket.session.BaseLogFetch
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.DownloadFailure
import com.tinkerbug.tinkerrocket.session.DownloadProgress
import com.tinkerbug.tinkerrocket.session.DownloadResult
import com.tinkerbug.tinkerrocket.session.FilesEmptyState
import com.tinkerbug.tinkerrocket.session.FilesText
import com.tinkerbug.tinkerrocket.session.FleetDevice
import com.tinkerbug.tinkerrocket.session.JointDownload
import com.tinkerbug.tinkerrocket.session.TransferLaunchRisk
import com.tinkerbug.tinkerrocket.session.TransferRate
import com.tinkerbug.tinkerrocket.session.armNeedsConsent
import com.tinkerbug.tinkerrocket.session.warnsOfLaunchDuringTransfer
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import java.io.File
import androidx.compose.foundation.background
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.CheckCircle
import androidx.compose.material.icons.filled.ChevronLeft
import androidx.compose.material.icons.filled.ChevronRight
import androidx.compose.material.icons.filled.Delete
import androidx.compose.material.icons.filled.Description
import androidx.compose.material.icons.filled.Download
import androidx.compose.material.icons.filled.PowerSettingsNew
import androidx.compose.material.icons.filled.Refresh
import androidx.compose.material.icons.filled.Share
import androidx.compose.material.icons.filled.ShowChart
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextAlign
import com.tinkerbug.tinkerrocket.protocol.FilePageNavigator
import com.tinkerbug.tinkerrocket.protocol.FlightPairing
import com.tinkerbug.tinkerrocket.protocol.FlightSource
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import java.time.Instant
import java.time.temporal.ChronoUnit

/**
 * Phase 4 slice — the post-flight loop: paged device file list (5/page,
 * FILES_PER_PAGE contract), download over the session engine, on-device
 * bin→CSV via the golden-pinned CsvGenerator, storage in the iOS-mirror
 * layout (filesDir/BinaryCache + CSVCache — durable app files, NEVER
 * cacheDir), and share via FileProvider.
 */
@Composable
fun FilesScreen(
    device: FleetDevice<DeviceSession>,
    fleetScope: CoroutineScope,
    /** #1658: the downloaded flight records the rocket this unit is in. */
    profileStore: RocketProfileStore? = null,
    /**
     * #2210: the connected base station that can have heard this rocket
     * (FleetManager.baseStationHearing). Its log of a flight is downloaded
     * with the flight. None on a base station's own screen.
     */
    baseStation: FleetDevice<DeviceSession>? = null,
) {
    // #2210: the rocket's file whose base station log is on its way, and what
    // came of it for each, for as long as the screen is open. Above the pages
    // this one gives way to, so they are still here after a chart.
    var gettingLogOf by remember(device.session) { mutableStateOf<String?>(null) }
    var baseLogOutcomes by remember(device.session) {
        mutableStateOf<Map<String, JointDownload.Outcome>>(emptyMap())
    }
    // Post-flight chart route: set = show that flight's chart.
    var charted by remember { mutableStateOf<FlightCache.SavedFlight?>(null) }
    charted?.let { flight ->
        FlightChartScreen(flight, onBack = { charted = null })
        return
    }
    val session = device.session
    val files by session.files.collectAsState()
    val page by session.currentPage.collectAsState()
    val hasMore by session.hasMoreFiles.collectAsState()
    // What a full page of this board's list holds: 5 on an older board, else
    // what the link carries (#1144, #2210). The page count is taken in it.
    val filePageSize by session.filePageSize.collectAsState()
    val downloadState by session.downloadState.collectAsState()
    // The board may still send a file whose download failed.
    val sendsFile by session.sendsFile.collectAsState()
    // #2210: nothing else is started while a base station's log comes.
    val busy = downloadState.active || sendsFile || gettingLogOf != null
    // The base station whose log of a flight comes with it.
    val jointBase = baseStation?.session?.takeIf { !session.isBaseStation }?.let { base ->
        val connected by base.isConnected.collectAsState()
        base.takeIf { connected }
    }
    val context = LocalContext.current
    val identity by session.identity.collectAsState()
    val unitId = identity.unitId

    var status by remember { mutableStateOf<String?>(null) }

    // Whether a row already has a CSV is read off the FILESYSTEM, which Compose
    // cannot observe — so it needs an explicit invalidation signal.  Without
    // one the row goes stale exactly when it matters: `downloadState.active`
    // clears BEFORE the CSV is written, so the row recomposes with no CSV, and
    // the later `status` update doesn't invalidate it (the row never reads
    // status).  A finished download kept showing its download arrow until the
    // screen was left and re-entered.  Bumping this after a conversion both
    // fixes that and caches the stat, which was otherwise re-run for every
    // visible row on every recomposition.
    var csvEpoch by remember { mutableStateOf(0) }

    // The phone's own copies, which need no board: the page of one downloaded
    // flight (T08-S7), and all of them.
    var openFlight by remember(session) { mutableStateOf<FlightCache.SavedFlight?>(null) }
    openFlight?.let { flight ->
        FlightDetailScreen(
            flight = flight,
            // Its page may have worked its numbers out, or changed which base
            // station logs are on it (#2210): the rows are read again.
            onBack = { openFlight = null; csvEpoch++ },
            // The board's copy stays, so its row offers the download again.
            // #2210: a rocket's flight takes the base station logs on it along.
            onDelete = {
                FlightCache.deleteSavedFlights(context, listOf(flight))
                openFlight = null
                csvEpoch++
            },
        )
        return
    }
    var showsSaved by remember(session) { mutableStateOf(false) }
    if (showsSaved) {
        SavedFlightsScreen(onBack = { showsSaved = false; csvEpoch++ })
        return
    }

    // #634 multi-select, mirroring iOS FileManagerView: keyed by file NAME, not
    // index, so a selection survives paging — you can select across pages and
    // the count reflects the whole set even when some rows aren't visible.
    var selecting by remember { mutableStateOf(false) }
    // With what the board says of each: whether this phone has it takes its size.
    var selection by remember { mutableStateOf<Map<String, FileInfo>>(emptyMap()) }
    var confirmBulkDelete by remember { mutableStateOf(false) }

    // Fetch page 0 on entry (once per session shown).
    androidx.compose.runtime.LaunchedEffect(session) {
        if (files.isEmpty()) session.requestFileList(0)
    }

    // The flight computer was off, or still starting, when the list was asked for.
    val telemetry by session.telemetry.collectAsState()
    val hasReceivedTelemetry by session.hasReceivedTelemetry.collectAsState()
    val storage by session.rocketStorage.collectAsState()
    val emptyState = FilesText.emptyState(session.isBaseStation, hasReceivedTelemetry, telemetry.pwrPinOn)
    val canList = !session.isBaseStation && hasReceivedTelemetry && telemetry.pwrPinOn && storage?.initialized == true
    androidx.compose.runtime.LaunchedEffect(session, canList) {
        if (canList && files.isEmpty() && !busy) session.requestFileList(0)
    }

    /** Whether this phone has the board's file. */
    fun isSaved(file: FileInfo): Boolean =
        FlightCache.isCachedComplete(context, FlightCache.cachedName(context, file.name, unitId), file.size)

    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors

    Column(
        Modifier.fillMaxSize().padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        // Storage bar first (iOS StorageBarView sits directly under the nav
        // bar): lives on the Files screen like iOS, not the dashboard (moved
        // 2026-07-31).  0xCC on rocket links, 0xCD on BS links.
        val rocketStorage by session.rocketStorage.collectAsState()
        val bsStorage by session.bsStorage.collectAsState()
        StorageCard(session.isBaseStation, rocketStorage, bsStorage)

        // #1271: ABOVE/OUTSIDE StorageCard's own `initialized` gate on purpose.
        // StorageCard bails with `else -> return` when the flight log did not
        // come up, and that is exactly the state in which a lost flight most
        // needs saying. An advisory, never a go/no-go input: the vehicle is
        // fine, a past dataset is gone.
        if (!session.isBaseStation && rocketStorage?.blindLaunch == true) {
            BlindLaunchAdvisory(
                TransferLaunchRisk.missedLaunchText(session.armNeedsConsent),
                onAcknowledge = { session.ackBlindLaunch() },
            )
        }

        // iOS totalPages: rocket flightCount is authoritative (also kills the
        // phantom next page an exactly-full single page would imply); the BS
        // reports no count → discovered mode.
        val totalPages = rocketStorage
            ?.takeIf { !session.isBaseStation && it.initialized }
            ?.let { FilePageNavigator.totalPages(it.flightCount, filePageSize) }

        // iOS header row: title + page/count caption left, Select/Cancel and
        // the blue Refresh pill right.
        Row(Modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically) {
            Column(Modifier.weight(1f)) {
                Text(
                    if (session.isBaseStation) "LoRa Logs" else "Flights",
                    style = MaterialTheme.typography.titleLarge,
                )
                // With a rocket and a base station both connected, either one's
                // files may be open.
                FilesText.on(identity.unitName)?.let {
                    Text(
                        it,
                        style = MaterialTheme.typography.bodySmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
                val caption = when {
                    (totalPages ?: 0) > 1 -> "Page ${page + 1} of $totalPages"
                    page > 0 || hasMore -> "Page ${page + 1}"
                    // With nothing to list, no count of it.
                    emptyState != FilesEmptyState.EMPTY -> null
                    else -> {
                        val noun = if (session.isBaseStation) "log" else "flight"
                        "${files.size} $noun${if (files.size == 1) "" else "s"}"
                    }
                }
                if (caption != null) {
                    Text(
                        caption,
                        style = MaterialTheme.typography.bodySmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
            }
            if (selecting) {
                TextButton(onClick = { selecting = false; selection = emptyMap() }) {
                    Text("Cancel", color = tr.savedFlights)
                }
            } else {
                if (files.isNotEmpty()) {
                    TextButton(
                        onClick = { selecting = true },
                        enabled = !busy,
                    ) { Text("Select", color = tr.savedFlights) }
                }
                val refreshes = emptyState != FilesEmptyState.OFF
                Row(
                    Modifier
                        .background(if (refreshes) tr.savedFlights else tr.statusIdle, RoundedCornerShape(8.dp))
                        .clickable(enabled = refreshes) { session.requestFileList(page) }
                        .padding(horizontal = 12.dp, vertical = 6.dp),
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(4.dp),
                ) {
                    Icon(
                        Icons.Filled.Refresh, contentDescription = null,
                        tint = Color.White, modifier = Modifier.size(16.dp),
                    )
                    Text("Refresh", color = Color.White, style = MaterialTheme.typography.bodyMedium)
                }
            }
        }

        if (gettingLogOf != null) {
            // #2210: the base station's log of the flight first.
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                CircularProgressIndicator(Modifier.size(18.dp), strokeWidth = 2.dp)
                Text(
                    JointDownload.GETTING,
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
        } else if (downloadState.active) {
            DownloadProgressCard(downloadState, session.isBaseStation)
        }
        if (sendsFile && !downloadState.active) {
            Text(
                DeviceSession.SENDS_FILE_TEXT,
                style = MaterialTheme.typography.bodySmall,
                color = tr.statusWarn,
            )
        }
        // Android-only transient status line (download/CSV/delete results) —
        // iOS reports CSV progress with a dedicated banner instead; our
        // conversion is synchronous inside downloadAndConvert.
        status?.let {
            Text(
                it,
                style = MaterialTheme.typography.bodySmall,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
            )
        }

        if (confirmBulkDelete) {
            val noun = if (session.isBaseStation) "LoRa Log" else "Flight"
            val n = selection.size
            val text = remember(selection) {
                deleteText(session, selection.values.firstOrNull(), selection.values.map(::isSaved))
            }
            val s = if (n == 1) "" else "s"
            AlertDialog(
                onDismissRequest = { confirmBulkDelete = false },
                title = { Text("Delete $n $noun$s?") },
                text = { Text(text) },
                confirmButton = {
                    TextButton(onClick = {
                        // The name-keyed selection survives paging by design —
                        // delete the WHOLE set, not just the current page.
                        session.deleteFiles(selection.keys.toList())
                        status = "Deleted $n file$s"
                        confirmBulkDelete = false
                        selecting = false
                        selection = emptyMap()
                        // Resync: a bulk delete can empty the current page or
                        // shift the total, so go back to page 0 (iOS does the
                        // same in deleteSelected()).
                        session.requestFileList(0)
                    }) { Text("Delete") }
                },
                dismissButton = {
                    TextButton(onClick = { confirmBulkDelete = false }) { Text("Cancel") }
                },
            )
        }

        // What stands where the list would be, and why.
        if (files.isEmpty() && !downloadState.active) {
            val off = emptyState == FilesEmptyState.OFF
            // It gives way on a low screen (a phone on its side), where it pushed
            // the way to the flights on this phone off the page (#2157 GAP-E4).
            Column(
                Modifier.fillMaxWidth().weight(1f, fill = false).verticalScroll(rememberScrollState())
                    .padding(vertical = 32.dp),
                horizontalAlignment = Alignment.CenterHorizontally,
                verticalArrangement = Arrangement.spacedBy(6.dp),
            ) {
                Icon(
                    if (off) Icons.Filled.PowerSettingsNew else Icons.Filled.Description, contentDescription = null,
                    modifier = Modifier.size(48.dp),
                    tint = MaterialTheme.colorScheme.onSurfaceVariant,
                )
                Text(
                    FilesText.emptyTitle(emptyState, session.isBaseStation),
                    style = if (off) MaterialTheme.typography.titleMedium else MaterialTheme.typography.bodyLarge,
                    color = if (off) MaterialTheme.colorScheme.onSurface else MaterialTheme.colorScheme.onSurfaceVariant,
                )
                FilesText.emptyText(emptyState)?.let {
                    Text(
                        it,
                        style = if (off) MaterialTheme.typography.bodyMedium else MaterialTheme.typography.bodySmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                        textAlign = TextAlign.Center,
                    )
                }
            }
        }

        var fileToDelete by remember { mutableStateOf<FileInfo?>(null) }
        fileToDelete?.let { doomed ->
            AlertDialog(
                onDismissRequest = { fileToDelete = null },
                title = { Text(if (session.isBaseStation) "Delete LoRa Log?" else "Delete Flight?") },
                text = { Text(remember(doomed) { deleteText(session, doomed, listOf(isSaved(doomed))) }) },
                confirmButton = {
                    TextButton(onClick = {
                        // No refetch: deleteFiles drops the row optimistically,
                        // so the user stays on the page they were reading (iOS
                        // resyncs only after a BULK delete, which can empty the
                        // current page).
                        session.deleteFiles(listOf(doomed.name))
                        status = "Deleted ${displayTitle(doomed)}"
                        fileToDelete = null
                    }) { Text("Delete") }
                },
                dismissButton = {
                    TextButton(onClick = { fileToDelete = null }) { Text("Cancel") }
                },
            )
        }

        val download: (FileInfo) -> Unit = download@{ file ->
            // One flight at a time.
            if (gettingLogOf != null) return@download
            status = null
            // #2210: with a base station connected too, its log of the flight
            // first: that takes seconds and the flight minutes, and whatever
            // comes of it the flight follows.
            val base = jointBase
            if (base != null) {
                baseLogOutcomes = baseLogOutcomes - file.name
                gettingLogOf = file.name
            }
            fleetScope.launch {
                if (base != null) {
                    try {
                        val outcome = baseLogOf(context, file, base, profileStore)
                        baseLogOutcomes = baseLogOutcomes + (file.name to outcome)
                    } finally {
                        gettingLogOf = null
                    }
                }
                status = downloadAndConvert(context, session, file, profileStore)
                csvEpoch++      // a CSV may now exist for this row
            }
        }
        // #2157 E5: a download to confirm first, because the board would not
        // hear a launch during it.
        var fileToDownload by remember { mutableStateOf<FileInfo?>(null) }
        fileToDownload?.let { wanted ->
            AlertDialog(
                onDismissRequest = { fileToDownload = null },
                title = { Text(TransferLaunchRisk.DOWNLOAD_TITLE) },
                text = { Text(TransferLaunchRisk.downloadText(session.armNeedsConsent)) },
                confirmButton = {
                    TextButton(onClick = {
                        fileToDownload = null
                        download(wanted)
                    }) { Text("Download") }
                },
                dismissButton = {
                    TextButton(onClick = { fileToDownload = null }) { Text("Cancel") }
                },
            )
        }

        // This unit's copies of the board's files (unit-qualified cache names).
        val saved = remember(files, csvEpoch, unitId) {
            val onPhone = FlightCache.listSavedFlights(context)
            files.filter(::isSaved).mapNotNull { file ->
                val name = FlightCache.cachedName(context, file.name, unitId)
                onPhone.firstOrNull { it.isNamed(name) }?.let { file.name to it }
            }.toMap()
        }
        val somethingToDownload = files.any { it.name !in saved }
        LazyColumn(Modifier.weight(1f, fill = false), verticalArrangement = Arrangement.spacedBy(8.dp)) {
            items(files, key = { it.name }) { file ->
                FileRow(
                    file = file,
                    busy = busy,
                    baseStation = session.isBaseStation,
                    failure = DownloadFailures[FlightCache.cacheName(file.name, unitId)]
                        ?.takeIf { !downloadState.active }
                        ?.let {
                            // The newest telemetry says why the board stopped.
                            FilesText.failure(
                                it, session.isBaseStation, hasReceivedTelemetry, telemetry.pwrPinOn, telemetry.state,
                            )
                        },
                    onDownload = {
                        if (session.warnsOfLaunchDuringTransfer) fileToDownload = file else download(file)
                    },
                    onOpen = { openFlight = it },
                    onShare = { FlightCache.share(context, listOf(it)) },
                    onChart = { charted = it },
                    // #854: size-aware, not existence-only
                    flight = saved[file.name],
                    selecting = selecting,
                    selected = file.name in selection,
                    onToggleSelected = {
                        selection = if (file.name in selection) selection - file.name
                                    else selection + (file.name to file)
                    },
                    onDelete = { fileToDelete = file },
                    gettingBaseLog = gettingLogOf == file.name,
                    baseLogNote = baseLogOutcomes[file.name]?.let(JointDownload::text),
                )
            }
            if (!busy && !selecting && somethingToDownload) {
                item {
                    Text(
                        // #2210: a download gets the base station's log too.
                        if (jointBase == null) FilesText.cannotStop(session.isBaseStation, started = false)
                        else JointDownload.BEFORE,
                        style = MaterialTheme.typography.bodySmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                        modifier = Modifier.padding(horizontal = 4.dp),
                    )
                }
            }
        }
        // The way there without disconnecting (T08-S7).
        if (!selecting) {
            TextButton(onClick = { showsSaved = true }) { Text(FilesText.SAVED_ON_PHONE, color = tr.savedFlights) }
        }

        // iOS FilePageNavigator: chevrons + numbered circular pills below the
        // list (fixed 1..N on rocket links, discovered pages + "…" on BS).
        FilePageNavigatorBar(
            currentPage = page,
            totalPages = totalPages,
            hasMore = hasMore,
            onSelect = { session.requestFileList(it) },
        )

        // iOS selection action bar at the bottom: Select all/Deselect all +
        // the red Delete pill.  Deletes are irreversible and the files are
        // the only copy until downloaded, so this always confirms and always
        // names the count.
        if (selecting) {
            val allOnPageSelected =
                files.isNotEmpty() && files.all { it.name in selection }
            Row(
                Modifier.fillMaxWidth().padding(vertical = 4.dp),
                verticalAlignment = Alignment.CenterVertically,
            ) {
                TextButton(onClick = {
                    // iOS: acts on the CURRENT page's names only; the
                    // selection itself survives paging.
                    selection = if (allOnPageSelected) selection - files.map { it.name }.toSet()
                                else selection + files.associateBy { it.name }
                }) {
                    Text(
                        if (allOnPageSelected) "Deselect all" else "Select all",
                        color = tr.savedFlights,
                    )
                }
                Box(Modifier.weight(1f))
                BulkButton(
                    "Delete", selection.size, Icons.Filled.Delete, tr.driftCast, enabled = !busy,
                ) { confirmBulkDelete = true }
            }
        }
    }
}

/** One button of the bar under a list in Select mode, with how many it acts on. */
@Composable
internal fun BulkButton(
    title: String, count: Int, icon: ImageVector, color: Color, enabled: Boolean = true, onClick: () -> Unit,
) {
    val on = enabled && count > 0
    Row(
        Modifier
            .background(if (on) color else com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.statusIdle, RoundedCornerShape(8.dp))
            .clickable(enabled = on, onClick = onClick)
            .padding(horizontal = 16.dp, vertical = 8.dp),
        verticalAlignment = Alignment.CenterVertically,
        horizontalArrangement = Arrangement.spacedBy(6.dp),
    ) {
        Icon(icon, contentDescription = null, tint = Color.White, modifier = Modifier.size(16.dp))
        Text(
            if (count == 0) title else "$title ($count)",
            color = Color.White, style = MaterialTheme.typography.bodyMedium,
        )
    }
}

/**
 * iOS FilePageNavigator twin (logic in :core:protocol FilePageNavigator).
 * Hidden entirely for a single known page; discovered mode trails a "…"
 * while the wire hasMore flag stays set.
 */
@Composable
private fun FilePageNavigatorBar(
    currentPage: Int,
    totalPages: Int?,
    hasMore: Boolean,
    onSelect: (Int) -> Unit,
) {
    val show = if (totalPages != null && totalPages > 0) totalPages > 1
               else currentPage > 0 || hasMore
    if (!show) return
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    val pages = FilePageNavigator.pageIndices(currentPage, totalPages, hasMore)
    val canNext = FilePageNavigator.canGoNext(currentPage, totalPages, hasMore)

    @Composable
    fun chevron(icon: androidx.compose.ui.graphics.vector.ImageVector, enabled: Boolean, target: Int) {
        Box(
            Modifier
                .size(34.dp)
                .background(if (enabled) tr.savedFlights else tr.statusIdle, CircleShape)
                .let { if (enabled) it.clickable { onSelect(target) } else it },
            contentAlignment = Alignment.Center,
        ) {
            Icon(icon, contentDescription = null, tint = Color.White)
        }
    }

    Row(
        Modifier.fillMaxWidth(),
        verticalAlignment = Alignment.CenterVertically,
        horizontalArrangement = Arrangement.spacedBy(12.dp),
    ) {
        chevron(Icons.Filled.ChevronLeft, currentPage > 0, currentPage - 1)
        Row(
            Modifier.weight(1f).horizontalScroll(rememberScrollState()),
            horizontalArrangement = Arrangement.spacedBy(8.dp),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            pages.forEach { p ->
                val current = p == currentPage
                Box(
                    Modifier
                        .size(34.dp)
                        .background(
                            if (current) tr.savedFlights else tr.cardSecondary,
                            CircleShape,
                        )
                        .let { if (current) it else it.clickable { onSelect(p) } },
                    contentAlignment = Alignment.Center,
                ) {
                    Text(
                        "${p + 1}",
                        color = if (current) Color.White else MaterialTheme.colorScheme.onSurface,
                        style = MaterialTheme.typography.bodyMedium.copy(
                            fontWeight = if (current) FontWeight.SemiBold else FontWeight.Normal,
                        ),
                    )
                }
            }
            if (totalPages == null && hasMore) {
                Text("…", color = MaterialTheme.colorScheme.onSurfaceVariant)
            }
        }
        chevron(Icons.Filled.ChevronRight, canNext, currentPage + 1)
    }
}

/** iOS FileInfo.displayTitle: the parsed flight/lora timestamp in the local
 *  zone, short date + short time; raw filename when unparseable. */
private fun displayTitle(file: FileInfo): String = file.flightDateUtc?.let(::localDateTime) ?: file.name

/** "12/20/26, 9:45 AM", as the phone's language writes it. */
internal fun localDateTime(instant: java.time.Instant): String =
    java.time.format.DateTimeFormatter
        .ofLocalizedDateTime(java.time.format.FormatStyle.SHORT, java.time.format.FormatStyle.SHORT)
        .withZone(java.time.ZoneId.systemDefault())
        .format(instant)

/**
 * The file on its way: how much of it is here, how long it still takes, and
 * that it can't be stopped.
 */
@Composable
private fun DownloadProgressCard(download: DownloadProgress, baseStation: Boolean) {
    val rate = remember(download.filename) { TransferRate() }
    val left = remember(download.receivedBytes) {
        rate.note(SystemClock.elapsedRealtime() / 1000.0, download.receivedBytes)
        rate.secondsLeft(download.totalBytes)
    }
    Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
        Text(
            "Downloading ${download.filename?.let { displayTitle(FileInfo(name = it, size = 0)) } ?: "file"}",
            style = MaterialTheme.typography.bodyMedium,
            color = MaterialTheme.colorScheme.onSurfaceVariant,
        )
        LinearProgressIndicator(progress = { download.progress.toFloat() }, modifier = Modifier.fillMaxWidth())
        if (download.totalBytes > 0) {
            Text(
                FilesText.progress(download.receivedBytes, download.totalBytes, left),
                style = MaterialTheme.typography.bodyMedium,
            )
        }
        Text(
            FilesText.cannotStop(baseStation, started = true),
            style = MaterialTheme.typography.bodySmall,
            color = MaterialTheme.colorScheme.onSurfaceVariant,
        )
    }
}

@Composable
private fun FileRow(
    file: FileInfo,
    busy: Boolean,
    baseStation: Boolean,
    /** This phone's copy: a tap on the row opens it. */
    flight: FlightCache.SavedFlight?,
    /** Why its last download failed, and what to do. */
    failure: String?,
    onDownload: () -> Unit,
    onOpen: (FlightCache.SavedFlight) -> Unit,
    onShare: (FlightCache.SavedFlight) -> Unit,
    onChart: (FlightCache.SavedFlight) -> Unit,
    selecting: Boolean = false,
    selected: Boolean = false,
    onToggleSelected: () -> Unit = {},
    onDelete: () -> Unit = {},
    /** #2210: the base station's log of this flight is on its way, before the flight. */
    gettingBaseLog: Boolean = false,
    /** What came of getting the base station's log, where that needs saying. */
    baseLogNote: String? = null,
) {
    val hasCsv = flight != null
    Card(
        Modifier.fillMaxWidth().let {
            // Whole row toggles while selecting — a checkbox alone is a
            // thumb-miss target, the same finding that moved the chart column
            // picker to row-click.
            when {
                selecting -> it.clickable(onClick = onToggleSelected)
                flight != null -> it.clickable { onOpen(flight) }
                else -> it
            }
        },
    ) {
        Row(
            Modifier.fillMaxWidth().padding(14.dp),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            if (selecting) {
                Checkbox(checked = selected, onCheckedChange = { onToggleSelected() })
            }
            Column(Modifier.weight(1f)) {
                // iOS FileRow: localized flight date as the title (raw name
                // only when unparseable). The size, and before it is on this
                // phone how long that takes; how fast a base station sends is
                // not known beforehand.
                Text(displayTitle(file), style = MaterialTheme.typography.bodyLarge)
                val time = if (baseStation || hasCsv) null else FilesText.estimate(file.size)
                Text(
                    listOfNotNull(FilesText.size(file.size), time).joinToString(" · "),
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
                flight?.headline(LocalUnitSystem.current)?.let {
                    Text(
                        it,
                        style = MaterialTheme.typography.bodySmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
                if (failure != null && !hasCsv) {
                    Text(
                        failure,
                        style = MaterialTheme.typography.bodySmall,
                        color = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.statusBad,
                    )
                }
                // #2210: the base station's log is on the saved flight's page;
                // else what came of getting it, where that needs saying.
                (FlightPairing.listLine(flight?.baseLogs?.size ?: 0) ?: baseLogNote?.takeIf { !gettingBaseLog })?.let {
                    Text(
                        it,
                        style = MaterialTheme.typography.bodySmall,
                        color = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.statusWarn,
                    )
                }
            }
            // Per-row actions would fight the selection gesture, so they step
            // aside while selecting.
            if (selecting) {
                // The action bar owns the verbs in this mode; what is already
                // on this phone still shows, since it is what a delete turns on.
                if (hasCsv) {
                    Icon(
                        Icons.Filled.CheckCircle, contentDescription = "Saved on this phone",
                        tint = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.statusOk,
                    )
                }
            } else {
                // iOS-style trailing icon actions.  Android keeps its richer
                // post-download verbs (chart + share) alongside iOS's
                // download/trash pair.
                val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
                if (flight != null) {
                    IconButton(onClick = { onChart(flight) }) {
                        Icon(
                            Icons.Filled.ShowChart, contentDescription = "Chart",
                            tint = tr.savedFlights,
                        )
                    }
                    IconButton(onClick = { onShare(flight) }) {
                        Icon(
                            Icons.Filled.Share, contentDescription = "Share",
                            tint = tr.savedFlights,
                        )
                    }
                } else if (gettingBaseLog) {
                    // The progress mark, where its Download was.
                    Box(Modifier.size(48.dp).testTag(GETTING_BASE_LOG_TAG), contentAlignment = Alignment.Center) {
                        CircularProgressIndicator(Modifier.size(22.dp), strokeWidth = 2.dp)
                    }
                } else {
                    IconButton(onClick = onDownload, enabled = !busy) {
                        Icon(
                            Icons.Filled.Download, contentDescription = "Download",
                            tint = if (busy) tr.statusIdle else tr.savedFlights,
                        )
                    }
                }
                IconButton(onClick = onDelete, enabled = !busy) {
                    Icon(
                        Icons.Filled.Delete, contentDescription = "Delete",
                        tint = tr.driftCast,
                    )
                }
            }
        }
    }
}

/** The progress mark of the row whose base station log is on its way (#2210). */
internal const val GETTING_BASE_LOG_TAG = "gettingBaseLog"

// iOS FileCache mirror.  Moved to FlightCache for #635 so Saved Flights can
// browse the same layout with no device attached; these stay as thin aliases
// to keep this screen readable.
private fun binFileFor(context: Context, name: String) = FlightCache.binFileFor(context, name)

private fun csvFileFor(context: Context, name: String) = FlightCache.csvFileFor(context, name)

private fun summaryFileFor(context: Context, name: String) =
    FlightCache.summaryFileFor(context, name)

/**
 * #1658: who a flight came from, from the live identity of the unit it is
 * being downloaded from and the rocket it is in (looked up by unit ID, as
 * iOS does). Every field is optional and left out when unknown.
 */
private fun downloadSource(session: DeviceSession, profileStore: RocketProfileStore?): FlightSource {
    val id = session.identity.value
    fun text(s: String): String? = s.ifEmpty { null }
    return FlightSource(
        unitId = text(id.unitId),
        unitName = text(id.unitName),
        rocketProfile = profileStore?.flightRocketOf(id.unitId)?.name,
        rocketId = if (id.unitId.isNotEmpty()) id.rocketId else null,
        // #2210: 0 is no network set, and no word on which it was.
        networkId = id.networkId.takeIf { id.unitId.isNotEmpty() && it != 0 },
        fcBoard = id.fcBoardRev,
        ocBoard = id.ocBoardRev,
        fcFw = text(id.fcFirmwareVersion),
        ocFw = text(id.firmwareVersion),
        fcGnss = id.fcGnss,
        downloadedAt = Instant.now().truncatedTo(ChronoUnit.SECONDS).toString(),
    )
}

/**
 * Runs on the fleet dispatcher (downloadFile contract); CSV work hops to
 * Default. What to say of it; null when it failed, which stands under the
 * file's own row.
 */
private suspend fun downloadAndConvert(
    context: Context,
    session: DeviceSession,
    file: FileInfo,
    profileStore: RocketProfileStore? = null,
): String? {
    // A dropped connection takes the unit's identity with it.
    val unitId = session.identity.value.unitId
    val name = FlightCache.cacheName(file.name, unitId)
    DownloadFailures.note(null, name)
    val result = session.downloadFile(file.name)
    DownloadFailures.note(result.failure(), name)
    return (result as? DownloadResult.Success)?.let { save(context, session, file, name, it, profileStore) }
}

/**
 * #2210: what came of getting the base station's log of a rocket's flight from
 * [base]: picked from its list, and downloaded and kept as its own Files screen
 * does, unless this phone has it by that screen's own test. Runs where
 * [downloadAndConvert] does.
 */
private suspend fun baseLogOf(
    context: Context,
    flight: FileInfo,
    base: DeviceSession,
    profileStore: RocketProfileStore?,
): JointDownload.Outcome {
    val unitId = base.identity.value.unitId
    return BaseLogFetch.get(
        flight = flight.name,
        base = base,
        isSaved = { log ->
            FlightCache.isCachedComplete(context, FlightCache.cachedName(context, log.name, unitId), log.size)
        },
        download = { log -> downloadAndConvert(context, base, log, profileStore) != null },
    )
}

/** The file that came, and the CSV and summary made of it, kept on this phone. */
private suspend fun save(
    context: Context,
    session: DeviceSession,
    file: FileInfo,
    /** Cached under the unit-qualified name, so another board's file of the
     *  same name can never replace this one (FlightCache.cacheName). */
    name: String,
    result: DownloadResult.Success,
    profileStore: RocketProfileStore?,
): String? = withContext(Dispatchers.Default) {
    // #1658: snapshotted before the conversion, while still connected.
    // #2210: with the flight ID the rocket lists this flight with, for putting
    // it together with the base station log that heard it.
    val source = downloadSource(session, profileStore).copy(flightId = file.flightId)
    try {
        binFileFor(context, name).writeBytes(result.bytes)
    } catch (e: java.io.IOException) {
        // No room: what was written of it is not a flight.
        binFileFor(context, name).delete()
        DownloadFailures.note(DownloadFailure.PHONE, name)
        return@withContext null
    }
    // Kept although short of the listing: the board ended the transfer
    // itself (older out-computer firmware left out stored bytes outside
    // whole log frames). Remember it, and say so in the status line.
    val shortNote = if (result.isShortOfListing) {
        FlightCache.recordShortDownload(
            context, name, result.listedSize.toLong(), result.bytes.size.toLong(),
        )
        " — the board sent ${result.bytes.size} of ${result.listedSize} bytes " +
            "(${result.listedSize - result.bytes.size} short); kept. " +
            "Update the board's firmware to get the whole file."
    } else {
        ""
    }
    try {
        // #850: a base-station log is a different binary format (TRBSLOG
        // magic): a packet record, whose summary is the flights heard in it
        // (T08-S12). Dispatch on the magic rather than the filename so a
        // renamed file still converts correctly.
        if (BsLogCsvGenerator.isBaseStationLog(result.bytes)) {
            // The combined CSV, plus one per rocket when the log holds
            // several (three rockets, one base station; "Rocket N" in
            // Saved Flights).
            val rockets = FlightCache.cacheBaseStationCsvs(
                context, name, BsLogCsvGenerator().writeCsvs(result.bytes),
            )
            val perRocket = if (rockets > 0) " + one CSV for each of its $rockets rockets" else ""
            "Saved ${file.name} (${result.bytes.size / 1000} kB) + CSV$perRocket$shortNote"
        } else if (file.name.startsWith("lora_") && file.name.endsWith(".csv")) {
            // #1062: a base-station log written before a53d337 (2026-08-25)
            // is ASCII CSV with no TRBSLOG magic. iOS copies it straight into
            // the CSV cache; this branch was never ported, so the rocket
            // parser ran, found no frames, and the row reported "CSV failed"
            // with no Share or Chart while the bytes sat in BinaryCache.
            csvFileFor(context, name).writeBytes(result.bytes)
            "Saved ${file.name} (${result.bytes.size / 1000} kB) — legacy CSV, cached as-is$shortNote"
        } else {
            val (csv, summary) = CsvGenerator().writeCsv(result.bytes)
            csvFileFor(context, name).writeText(csv)
            // #1658: the log's own records of its computer and its GNSS
            // receiver win; the live identity adds the rocket, the FC and when.
            // #2210: what a person decided about its base station logs
            // outlives a new download of the flight.
            summaryFileFor(context, name).writeText(
                summary.copy(
                    source = FlightSource.merged(summary.source, source),
                    baseLogs = FlightCache.baseLogDecisions(context, name),
                ).toJson(),
            )
            "Saved ${file.name} (${result.bytes.size / 1000} kB) + CSV$shortNote"
        }
    } catch (e: Exception) {
        // Keep the .bin either way — the data survives a converter bug.
        "Saved .bin; CSV failed: ${e.message}$shortNote"
    }
}

/**
 * Under the question whether to delete: what this phone has of it, and on a
 * board that would not hear a launch meanwhile, that too (#2157 E5). [file] is
 * the one to delete, or any of several.
 */
private fun deleteText(session: DeviceSession, file: FileInfo?, saved: List<Boolean>): String {
    val text = FilesText.delete(file?.let(::displayTitle).orEmpty(), saved, session.isBaseStation)
    return if (session.warnsOfLaunchDuringTransfer) {
        text + "\n\n" + TransferLaunchRisk.deleteText(session.armNeedsConsent)
    } else {
        text
    }
}

/**
 * #1271: a launch was lost to a phone-IO blind window — the rocket flew while
 * the app was transferring files, so the out computer never received the
 * ascent. Persisted on the board, so it survives the power cycle between the
 * lost flight and the operator connecting to download.
 *
 * Acknowledging does not optimistically clear the flag locally: the next 0xCC
 * storage frame is the confirmation, and the out computer refuses the clear
 * outright if a further loss landed after the frame this tap was based on.
 */
@Composable
private fun BlindLaunchAdvisory(message: String, onAcknowledge: () -> Unit) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    Row(
        Modifier.fillMaxWidth().padding(horizontal = 4.dp),
        horizontalArrangement = Arrangement.spacedBy(8.dp),
    ) {
        Column(Modifier.weight(1f), verticalArrangement = Arrangement.spacedBy(2.dp)) {
            Text(
                "A launch was not recorded",
                style = MaterialTheme.typography.bodyMedium,
                color = tr.statusIdle,
            )
            Text(
                message,
                style = MaterialTheme.typography.bodySmall,
            )
            TextButton(onClick = onAcknowledge) { Text("Acknowledge") }
        }
    }
}
