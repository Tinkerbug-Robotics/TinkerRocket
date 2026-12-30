package com.tinkerbug.tinkerrocket.app

import androidx.activity.compose.BackHandler
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.CheckCircle
import androidx.compose.material.icons.filled.Delete
import androidx.compose.material.icons.filled.RadioButtonUnchecked
import androidx.compose.material.icons.filled.Share
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Card
import androidx.compose.material3.Icon
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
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
import androidx.compose.ui.unit.dp
import com.tinkerbug.tinkerrocket.app.theme.LocalUnitSystem
import com.tinkerbug.tinkerrocket.app.theme.TrTheme
import com.tinkerbug.tinkerrocket.protocol.FlightPairing
import java.util.Locale
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.withContext

/**
 * Flights already downloaded to this phone — browsable with nothing connected.
 *
 * #635: the chart and share paths read purely from `filesDir`, but they lived
 * only inside FilesScreen, which is mounted in the connected-device tab row.
 * That made the normal post-flight workflow impossible: download logs at the
 * pad, drive home, and the data was unreachable without powering a board and
 * reconnecting to it. iOS has had "Saved Flights" on its main screen all along
 * (`DashboardView.swift:92`).
 *
 * Deliberately does NOT list the device's own files — that half genuinely needs
 * a session. This is the local cache only, which is the half that never did.
 */
@Composable
fun SavedFlightsScreen(onBack: () -> Unit) {
    val context = LocalContext.current

    // Re-listed on every entry: a download that happened while connected must
    // show up here without an app restart.
    // #1080: a delete has to re-list, so this is state rather than a one-shot
    // remember.
    // #2210: one entry for a flight. A base station log that is on a flight is
    // on that flight's page.
    fun listed(): List<FlightCache.SavedFlight> = FlightCache.listSavedFlights(context).filter { it.isListed }
    var flights by remember { mutableStateOf(listed()) }
    var flightToDelete by remember { mutableStateOf<FlightCache.SavedFlight?>(null) }
    // #2210: a base station log saved by an app from before it kept what puts
    // a log on a flight is read again, once, and off the main thread.
    LaunchedEffect(Unit) {
        if (withContext(Dispatchers.Default) { FlightCache.refreshBaseLogSummaries(context) }) flights = listed()
    }

    var charted by remember { mutableStateOf<FlightCache.SavedFlight?>(null) }
    charted?.let { flight ->
        FlightChartScreen(flight, onBack = { charted = null })
        return
    }

    // #2210: a rocket's flight takes the base station logs on it along.
    fun delete(doomed: List<FlightCache.SavedFlight>) {
        FlightCache.deleteSavedFlights(context, doomed)
        flights = listed()
    }
    // A base-station log and its per-rocket CSVs (#1676 item 8): say which
    // files go along and which stay.
    fun deleteNote(flight: FlightCache.SavedFlight): String = when {
        flight.bsLogSplit != null -> "The base station's log and the other rockets' CSVs stay. "
        flights.any { it.bsLogName == flight.name } -> "Its per-rocket CSVs go with it. "
        else -> ""
    }
    // One flight's page (T08-S10).
    var openFlight by remember { mutableStateOf<FlightCache.SavedFlight?>(null) }
    openFlight?.let { flight ->
        FlightDetailScreen(
            flight, deleteNote(flight),
            onBack = {
                openFlight = null
                // Its page may have worked its numbers out, or changed which
                // base station logs are on it.
                flights = listed()
            },
            onDelete = { openFlight = null; delete(listOf(flight)) },
        )
        return
    }

    // Select mode, to share or delete several at once (iOS FlightLogsView).
    var selection by remember { mutableStateOf<Set<String>?>(null) }
    var confirmBulkDelete by remember { mutableStateOf(false) }
    // To where the list was opened from, the front page or Files: from the
    // front page the app was left (#2157 GAP-E6).  Out of Select mode first.
    BackHandler(onBack = onBack)
    BackHandler(enabled = selection != null) { selection = null }
    val blue = TrTheme.colors.savedFlights

    Column(Modifier.fillMaxSize().padding(12.dp)) {
        Row(
            Modifier.fillMaxWidth(),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            TextButton(onClick = onBack) { Text("← Back") }
            Text("Saved Flights", Modifier.weight(1f), style = MaterialTheme.typography.titleMedium)
            if (flights.isNotEmpty()) {
                TextButton(onClick = { selection = if (selection == null) emptySet() else null }) {
                    Text(if (selection == null) "Select" else "Cancel", color = blue)
                }
            }
        }

        if (flights.isEmpty()) {
            Text(
                "No downloaded flights yet.\n\nConnect to a board or base station " +
                    "and download a flight to see it here.",
                style = MaterialTheme.typography.bodyMedium,
                modifier = Modifier.padding(top = 16.dp),
            )
            return@Column
        }

        Text(
            "${flights.size} flight${if (flights.size == 1) "" else "s"} on this phone",
            style = MaterialTheme.typography.bodySmall,
            modifier = Modifier.padding(bottom = 8.dp),
        )

        LazyColumn(Modifier.weight(1f), verticalArrangement = Arrangement.spacedBy(8.dp)) {
            items(flights, key = { it.name }) { flight ->
                SavedFlightRow(
                    flight = flight,
                    selected = selection?.contains(flight.name),
                    onOpen = {
                        val chosen = selection
                        when {
                            chosen == null -> openFlight = flight
                            flight.name in chosen -> selection = chosen - flight.name
                            else -> selection = chosen + flight.name
                        }
                    },
                    onChart = { charted = flight },
                    onShare = { FlightCache.share(context, listOf(flight)) },
                    onDelete = { flightToDelete = flight },
                )
            }
        }

        selection?.let { chosen ->
            val all = flights.map { it.name }.toSet()
            Row(
                Modifier.fillMaxWidth().padding(top = 8.dp),
                verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                TextButton(onClick = { selection = if (chosen == all) emptySet() else all }) {
                    Text(if (chosen == all) "Deselect all" else "Select all", color = blue)
                }
                Spacer(Modifier.weight(1f))
                BulkButton("Share", chosen.size, Icons.Filled.Share, blue) {
                    FlightCache.share(context, flights.filter { it.name in chosen })
                }
                BulkButton("Delete", chosen.size, Icons.Filled.Delete, TrTheme.colors.driftCast) { confirmBulkDelete = true }
            }
        }
    }

    selection?.takeIf { confirmBulkDelete }?.let { chosen ->
        val s = if (chosen.size == 1) "" else "s"
        val doomed = flights.filter { it.name in chosen }
        AlertDialog(
            onDismissRequest = { confirmBulkDelete = false },
            title = { Text("Delete ${chosen.size} Flight$s?") },
            text = {
                Text(
                    listOfNotNull(
                        "Removes ${chosen.size} flight$s from this phone only.",
                        FlightPairing.deleteNote(FlightCache.logsGoing(doomed), flights = chosen.size),
                        "This cannot be undone.",
                    ).joinToString(" "),
                )
            },
            confirmButton = {
                TextButton(onClick = {
                    confirmBulkDelete = false
                    selection = null
                    delete(doomed)
                }) { Text("Delete") }
            },
            dismissButton = { TextButton(onClick = { confirmBulkDelete = false }) { Text("Cancel") } },
        )
    }

    flightToDelete?.let { doomed ->
        DeleteFromPhoneDialog(doomed, deleteNote(doomed), onDismiss = { flightToDelete = null }) {
            flightToDelete = null
            delete(listOf(doomed))
        }
    }
}

@Composable
private fun SavedFlightRow(
    flight: FlightCache.SavedFlight,
    /** null outside Select mode. */
    selected: Boolean?,
    onOpen: () -> Unit,
    onChart: () -> Unit,
    onShare: () -> Unit,
    onDelete: () -> Unit,
) {
    val tr = TrTheme.colors
    Card(Modifier.fillMaxWidth().clickable(onClick = onOpen)) {
        Column(Modifier.padding(12.dp)) {
            // #1658: the rocket beside the date, so flights from several
            // rockets on one base station can be told apart in the list.
            Row(verticalAlignment = Alignment.Bottom, horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                if (selected != null) {
                    Icon(
                        if (selected) Icons.Filled.CheckCircle else Icons.Filled.RadioButtonUnchecked,
                        contentDescription = if (selected) "Selected" else "Not selected",
                        tint = if (selected) tr.savedFlights else MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
                Text(flight.title, style = MaterialTheme.typography.bodyLarge)
                flight.source?.rocketLabel?.let { rocket ->
                    Text(
                        rocket,
                        style = MaterialTheme.typography.bodyMedium,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                        maxLines = 1,
                    )
                }
            }
            flight.headline(LocalUnitSystem.current)?.let {
                Text(it, style = MaterialTheme.typography.bodyMedium)
            }
            if (flight.isLoraLog) {
                Text("LoRa Log", style = MaterialTheme.typography.bodySmall, color = tr.statusWarn)
            }
            // #2210: the base station's log of this flight is on its page.
            FlightPairing.listLine(flight.baseLogs.size)?.let {
                Text(it, style = MaterialTheme.typography.bodySmall, color = tr.statusWarn)
            }
            Text(
                listOfNotNull(
                    flight.displayName.takeIf { it != flight.title },
                    formatSize(flight.sizeBytes),
                    "not converted".takeUnless { flight.hasCsv },
                    "Downloaded ${downloadedText(flight)}",
                ).joinToString(" · "),
                style = MaterialTheme.typography.bodySmall,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
            )
            // A tap anywhere on the card selects it.
            if (selected != null) return@Column
            Row(
                Modifier.fillMaxWidth().padding(top = 8.dp),
                horizontalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                // Both need the CSV: the chart parses it and the share sends it.
                // A .bin whose conversion failed is still listed, so the row has
                // to say why its buttons are dead rather than just disabling them.
                OutlinedButton(onClick = onChart, enabled = flight.hasCsv) { Text("Chart") }
                OutlinedButton(onClick = onShare, enabled = flight.hasAnyFile) { Text("Share") }   // #1067: bin-only flights export too
                // #1080: the third verb — see FlightCache.deleteSavedFlight.
                OutlinedButton(onClick = onDelete) { Text("Delete") }
            }
        }
    }
}

// #1091 item 1: one unit base on both phones — iOS's binary KB/MB
// (FlightLogsView.formatFileSize), not 1000-based kB.
internal fun formatSize(bytes: Long): String = when {
    bytes >= 1024L * 1024L -> String.format(Locale.US, "%.1f MB", bytes / (1024.0 * 1024.0))
    bytes >= 1024L -> String.format(Locale.US, "%.1f KB", bytes / 1024.0)
    else -> "$bytes B"
}
