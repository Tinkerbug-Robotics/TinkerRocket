package com.tinkerbug.tinkerrocket.app

import androidx.activity.compose.BackHandler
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
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.CircularProgressIndicator
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.DropdownMenuItem
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.unit.dp
import com.tinkerbug.tinkerrocket.app.theme.LocalUnitSystem
import com.tinkerbug.tinkerrocket.app.theme.TrCard
import com.tinkerbug.tinkerrocket.app.theme.TrCompactButton
import com.tinkerbug.tinkerrocket.app.theme.TrTheme
import com.tinkerbug.tinkerrocket.protocol.FlightLanding
import com.tinkerbug.tinkerrocket.protocol.FlightPairing
import com.tinkerbug.tinkerrocket.session.SavedFlightText
import java.time.Instant
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.withContext

/**
 * One saved flight: its numbers, what its pyro channels did, where it came
 * from, and the ways to its chart, its files and its deletion (#2157, T08-S10).
 * iOS `FlightDetailView`. Reached from Saved Flights and, while a board is
 * connected, from a downloaded row of its Files page. A rocket's flight has
 * the base station logs that heard it on its page (#2210), and each of those
 * opens its own page from there.
 *
 * [onDelete] removes it from the phone and leaves the page; null where the
 * page has no way to delete it: a base station log opened from its flight.
 */
@OptIn(ExperimentalLayoutApi::class)
@Composable
internal fun FlightDetailScreen(
    flight: FlightCache.SavedFlight,
    /** What a deletion takes along, or leaves. */
    deleteNote: String = "",
    onBack: () -> Unit,
    onDelete: (() -> Unit)?,
) {
    val context = LocalContext.current
    var showsChart by remember(flight.name) { mutableStateOf(false) }
    // The same flight with the numbers an older download was saved without,
    // or as it is after a base station log was put on it or taken off.
    var refreshed by remember(flight.name) { mutableStateOf<FlightCache.SavedFlight?>(null) }
    if (showsChart) {
        FlightChartScreen(refreshed ?: flight, onBack = { showsChart = false })
        return
    }
    // #2210: the page of a base station log on this flight. Its flight is
    // what is deleted, so that page has no delete of its own.
    var openLog by remember(flight.name) { mutableStateOf<FlightCache.SavedFlight?>(null) }
    openLog?.let { log ->
        FlightDetailScreen(log, onBack = { openLog = null }, onDelete = null)
        return
    }
    BackHandler(onBack = onBack)

    var isReadingLog by remember(flight.name) { mutableStateOf(flight.needsNewSummary) }
    // #1658: a summary written before settings.board has no board; the log has it.
    var logBoard by remember(flight.name) { mutableStateOf<String?>(null) }
    LaunchedEffect(flight.name) {
        // As the page has it now: a base station log put on it or taken off
        // (#2210) leaves an older summary as much in need of its numbers.
        val current = refreshed ?: flight
        if (current.needsNewSummary) {
            // A log that cannot be read leaves the page as it is, with what
            // was changed on it meanwhile.
            withContext(Dispatchers.Default) { FlightCache.refreshSummary(context, current) }?.let { refreshed = it }
        }
        isReadingLog = false
        val bin = flight.bin
        if (!flight.isLoraLog && flight.fcBoard == null && bin != null) {
            logBoard = withContext(Dispatchers.IO) { FlightCache.boardFromLog(bin) }
        }
    }
    val shown = refreshed ?: flight
    var askingToDelete by remember { mutableStateOf(false) }
    // #2210: the base station logs on this phone that are not on this flight.
    val otherLogs = remember(shown) {
        if (shown.isLoraLog) return@remember emptyList()
        val mine = shown.baseLogs.map { it.log.name }
        FlightCache.listSavedFlights(context).filter { it.isLoraLog && it.bsLogSplit == null && it.name !in mine }
    }
    fun setLog(log: FlightCache.SavedFlight, on: Boolean) {
        if (!FlightCache.setBaseLog(context, log.logName, on, shown)) return
        FlightCache.savedFlight(context, flight.name)?.let { refreshed = it }
    }

    Column(Modifier.fillMaxSize()) {
        Row(Modifier.fillMaxWidth().padding(horizontal = 4.dp), verticalAlignment = Alignment.CenterVertically) {
            TextButton(onClick = onBack) { Text("← Back") }
            Text(shown.title, style = MaterialTheme.typography.titleMedium)
        }
        Column(
            Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(16.dp),
            verticalArrangement = Arrangement.spacedBy(12.dp),
        ) {
            FlowRow(
                horizontalArrangement = Arrangement.spacedBy(10.dp), verticalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                val color = TrTheme.colors.savedFlights
                // The chart needs the CSV; a .bin that did not convert is listed all the same.
                TrCompactButton("Chart", color, { showsChart = true }, enabled = shown.hasCsv, needsLink = false)
                TrCompactButton(
                    "Share", color, { FlightCache.share(context, listOf(shown)) }, enabled = shown.hasAnyFile, needsLink = false,
                )
                // #2210: a rocket's flight is shared as one flight file, which
                // has the logs and not the tables made from them.
                if (shown.goesAsFlightFile) {
                    TrCompactButton(
                        "Share CSV", color, { FlightCache.shareTables(context, shown) },
                        enabled = shown.tables.isNotEmpty(), needsLink = false,
                    )
                }
                if (onDelete != null) {
                    TrCompactButton("Delete", TrTheme.colors.statusBad, { askingToDelete = true }, needsLink = false)
                }
            }
            if (shown.isLoraLog) {
                HeardByRadio(shown, isReadingLog)
            } else {
                Numbers(shown, isReadingLog)
                BaseStationLogs(shown, otherLogs, onOpen = { openLog = it }, onSet = ::setLog)
            }
            if (!shown.isLoraLog) Source(shown, logBoard)
            Section("File") {
                Line("Type", if (shown.isLoraLog) "LoRa Log" else "Rocket Flight")
                Line("Name", shown.displayName)
                Line("Size", formatSize(shown.sizeBytes) + if (shown.hasCsv) "" else ", not converted")
                Line("Downloaded", downloadedText(shown))
            }
        }
    }

    if (askingToDelete && onDelete != null) {
        DeleteFromPhoneDialog(shown, deleteNote, onDismiss = { askingToDelete = false }) {
            askingToDelete = false
            onDelete()
        }
    }
}

/**
 * The base station's log of this flight (#2210): the logs that heard it, each
 * with how the app came to put it here; a log with this flight's ID that it
 * did not put here, and why; and a way to add one by hand or take one off.
 */
@Composable
private fun BaseStationLogs(
    flight: FlightCache.SavedFlight,
    /** The base station logs on this phone that are not on this flight. */
    otherLogs: List<FlightCache.SavedFlight>,
    onOpen: (FlightCache.SavedFlight) -> Unit,
    onSet: (FlightCache.SavedFlight, Boolean) -> Unit,
) {
    if (flight.baseLogs.isEmpty() && flight.refusedBaseLogs.isEmpty() && otherLogs.isEmpty()) return
    val units = LocalUnitSystem.current
    val quiet = MaterialTheme.colorScheme.onSurfaceVariant
    val action = TrTheme.colors.savedFlights
    Section(FlightPairing.SECTION_TITLE) {
        for (on in flight.baseLogs) {
            // This rocket's part of a log that holds several rockets.
            Column(Modifier.fillMaxWidth().clickable { onOpen(on.shown) }) {
                Text(on.shown.title, style = MaterialTheme.typography.bodyMedium)
                on.heard?.let { SavedFlightText.headline(it, units) }?.let {
                    Text("By radio: $it", style = MaterialTheme.typography.bodySmall, color = quiet)
                }
                Text(FlightPairing.text(on.basis), style = MaterialTheme.typography.bodySmall, color = quiet)
            }
            TextButton(onClick = { onSet(on.log, false) }) { Text(FlightPairing.REMOVE_TITLE, color = action) }
        }
        for (refused in flight.refusedBaseLogs) {
            Column(Modifier.fillMaxWidth().semantics(mergeDescendants = true) {}) {
                Text(refused.log.title, style = MaterialTheme.typography.bodyMedium)
                FlightPairing.text(refused.why)?.let {
                    Text(it, style = MaterialTheme.typography.bodySmall, color = TrTheme.colors.statusWarn)
                }
            }
            TextButton(onClick = { onSet(refused.log, true) }) { Text(FlightPairing.ADD_ANYWAY_TITLE, color = action) }
        }
        // A refused log has its own way on, just above.
        val toAdd = otherLogs.filter { log -> flight.refusedBaseLogs.none { it.log.name == log.name } }
        if (toAdd.isNotEmpty()) {
            var choosing by remember { mutableStateOf(false) }
            Box {
                TextButton(onClick = { choosing = true }) { Text(FlightPairing.ADD_TITLE, color = action) }
                DropdownMenu(choosing, onDismissRequest = { choosing = false }) {
                    for (log in toAdd) {
                        DropdownMenuItem({ Text(log.title) }, onClick = { choosing = false; onSet(log, true) })
                    }
                }
            }
        }
        if (flight.baseLogs.isNotEmpty()) {
            Text(FlightPairing.REMOVE_NOTE, style = MaterialTheme.typography.bodySmall, color = quiet)
        }
    }
}

/** What its own log says, and what its pyro channels did (T08-S9). */
@Composable
private fun Numbers(flight: FlightCache.SavedFlight, isReadingLog: Boolean) {
    val units = LocalUnitSystem.current
    val rows = SavedFlightText.rows(flight.figures, units)
    Section("Flight Summary") {
        for (row in rows) Line(row.label, row.value)
        flight.figures.landing?.let { LandingPosition(it, byRadio = false) }
        if (isReadingLog) {
            ReadingLog()
        } else if (rows.isEmpty() && flight.figures.landing == null) {
            Text(
                if (flight.hasCsv) "No launch in this log." else "This log could not be converted.",
                style = MaterialTheme.typography.bodyMedium, color = MaterialTheme.colorScheme.onSurfaceVariant,
            )
        }
    }
    val channels = SavedFlightText.pyro(flight.figures, units)
    if (channels.isNotEmpty()) {
        Section(SavedFlightText.PYRO_TITLE) {
            for (line in channels) {
                Column {
                    Text(line.setting, style = MaterialTheme.typography.bodyMedium)
                    line.outcome?.let {
                        Text(
                            it, style = MaterialTheme.typography.bodySmall,
                            color = if (line.isWarning) TrTheme.colors.statusWarn else MaterialTheme.colorScheme.onSurfaceVariant,
                        )
                    }
                }
            }
        }
    }
}

/** A base station's log: each flight heard in it (T08-S12). */
@Composable
private fun HeardByRadio(flight: FlightCache.SavedFlight, isReadingLog: Boolean) {
    val flights = flight.radioFlights.orEmpty()
    if (isReadingLog) Section("Flight Summary") { ReadingLog() }
    flights.forEachIndexed { i, figures ->
        Section(SavedFlightText.radioTitle(i, flights)) {
            for (row in SavedFlightText.rows(figures, LocalUnitSystem.current)) Line(row.label, row.value)
            figures.landing?.let { LandingPosition(it, byRadio = true) }
        }
    }
    if (flights.isNotEmpty()) {
        Text(
            SavedFlightText.RADIO_NOTE,
            style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.onSurfaceVariant,
        )
    }
}

/**
 * #1658: which rocket and computer this flight came from, so a flight can still
 * be matched to its computer after launch day.
 */
@Composable
private fun Source(flight: FlightCache.SavedFlight, logBoard: String?) {
    val source = flight.source
    Section("Source") {
        Line("Rocket", source?.rocketProfile ?: "Unknown")
        Line("Computer", source?.unitName ?: "Unknown", source?.unitId?.let { "Unit $it" })
        Line("Board", source?.ocBoard ?: source?.fcBoard ?: flight.fcBoard ?: logBoard ?: "Unknown")
        source?.fcFw?.let { Line("FC firmware", it) }
        source?.ocFw?.let { Line("OC firmware", it) }
        source?.fcGnss?.let { Line("GNSS", it) }
        source?.fcGnssFw?.let { Line("GNSS firmware", it) }
        if (source == null) {
            Text(
                "Downloaded with an older app that didn't record the source.",
                style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.onSurfaceVariant,
            )
        }
    }
}

/** Where a log says the rocket came down, to copy and share. */
@Composable
internal fun LandingPosition(landing: FlightLanding, byRadio: Boolean) {
    Text(SavedFlightText.landing(landing, byRadio), style = MaterialTheme.typography.bodyMedium)
    CoordinateLine(landing.lat, landing.lon)
}

@Composable
private fun ReadingLog() = Row(
    verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(8.dp),
) {
    CircularProgressIndicator(Modifier.size(18.dp), strokeWidth = 2.dp)
    Text(
        "Reading the log…",
        style = MaterialTheme.typography.bodyMedium, color = MaterialTheme.colorScheme.onSurfaceVariant,
    )
}

@Composable
private fun Section(title: String, content: @Composable ColumnScope.() -> Unit) = TrCard {
    Text(title, style = MaterialTheme.typography.titleMedium)
    content()
}

@Composable
private fun Line(label: String, value: String, detail: String? = null) = Row(
    Modifier.fillMaxWidth().semantics(mergeDescendants = true) {}, horizontalArrangement = Arrangement.spacedBy(12.dp),
) {
    Text(label, style = MaterialTheme.typography.bodyMedium)
    Column(Modifier.weight(1f), horizontalAlignment = Alignment.End) {
        Text(
            value, style = MaterialTheme.typography.bodyMedium, textAlign = TextAlign.End,
            color = MaterialTheme.colorScheme.onSurfaceVariant,
        )
        detail?.let {
            Text(it, style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.onSurfaceVariant)
        }
    }
}

/**
 * #1080: ask first, and say where it is being deleted from: this is the only
 * copy once the board's has been deleted (the Files screen's Delete is that one).
 */
@Composable
internal fun DeleteFromPhoneDialog(
    flight: FlightCache.SavedFlight, note: String, onDismiss: () -> Unit, onDelete: () -> Unit,
) = AlertDialog(
    onDismissRequest = onDismiss,
    title = { Text("Delete from this phone?") },
    text = {
        // #2210: the base station logs that are on no other flight go with it.
        val logs = FlightPairing.deleteNote(FlightCache.logsGoing(listOf(flight)))?.plus(" ").orEmpty()
        Text("Removes \"${flight.title}\" from this phone only. $note${logs}This cannot be undone.")
    },
    confirmButton = { TextButton(onClick = onDelete) { Text("Delete") } },
    dismissButton = { TextButton(onClick = onDismiss) { Text("Cancel") } },
)

/** "12/20/26, 9:45 AM · Rocket 2": when it flew, else the file's name (iOS `CachedFlight.displayTitle`). */
internal val FlightCache.SavedFlight.title: String
    get() {
        val date = flightDate?.let(::localDateTime) ?: return displayName
        return bsLogRocketId?.let { "$date · Rocket $it" } ?: date
    }

/** The day and time it was downloaded, as the phone writes them. */
internal fun downloadedText(flight: FlightCache.SavedFlight): String =
    if (flight.lastModified <= 0) "—" else localDateTime(Instant.ofEpochMilli(flight.lastModified))
