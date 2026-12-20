package com.tinkerbug.tinkerrocket.app

import androidx.activity.compose.BackHandler
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Card
import androidx.compose.material3.CircularProgressIndicator
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableDoubleStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.draw.alpha
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.platform.LocalView
import androidx.compose.ui.unit.dp
import com.tinkerbug.tinkerrocket.app.theme.TrTheme
import com.tinkerbug.tinkerrocket.protocol.PadCalStatus
import com.tinkerbug.tinkerrocket.protocol.RawNavStatus
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.GnssReadout
import com.tinkerbug.tinkerrocket.session.GnssSignalHistory
import com.tinkerbug.tinkerrocket.session.IonosphereSource
import com.tinkerbug.tinkerrocket.session.PadCalReadout
import kotlinx.coroutines.delay

/**
 * The GNSS page, opened by tapping the GNSS bar on the dashboard's Signal card
 * on a direct link (the "gnss" tool).  Its cards:
 *  - Receiver: from telemetry ([GnssReadout]);
 *  - Satellites: each one's C/N0 now and over the last minute, from the 0xD3
 *    records ([GnssSignalHistory], [GnssSignalBars]);
 *  - Navigation Filter: how GNSS feeds the raw-GNSS filter's state, from the
 *    0xD5 frame ([GnssReadout.navFilterRows]), on a board that sends it (it
 *    took the Pad survey's place, user 2026-12-20);
 *  - Ionosphere: on the same boards, the set the rocket's filter uses, the
 *    one it stores and the phone's ([IonosphereSource]), with a Download
 *    button whenever the phone is online.
 *
 * The survey used to sit under the gyro calibration ([SensorCalScreen]),
 * because the two share the 0xD0 frame and a pad calibration once restarted
 * the survey.  Since 2026-12-05 it is a rolling 2-minute window that nothing
 * restarts (pad_average.h), so it has a page of its own.  The rocket sends
 * 0xD0 once a second on the ground whether or not anything is calibrating,
 * so this page is live.
 *
 * iOS twin: GnssStatusView.
 */
@Composable
fun GnssScreen(session: DeviceSession, ionosphere: IonosphereSource?, onBack: () -> Unit) {
    val telemetry by session.telemetry.collectAsState()
    val identity by session.identity.collectAsState()
    val padCal by session.padCalStatus.collectAsState()
    val rawNav by session.rawNavStatus.collectAsState()
    val signals by session.gnssSignals.collectAsState()
    val signalsL5 by session.gnssSignalsL5.collectAsState()

    // A second's tick, so a record that stops coming shows as stale.
    var now by remember { mutableDoubleStateOf(session.clockSeconds()) }
    LaunchedEffect(session) {
        while (true) {
            now = session.clockSeconds()
            delay(1_000)
        }
    }

    // A live display: keep the screen on while it shows the frames, as the
    // gyro page does.
    val view = LocalView.current
    val live = padCal != null || rawNav != null || signals.hasReport || signalsL5.hasReport
    DisposableEffect(view, live) {
        val before = view.keepScreenOn
        if (live) view.keepScreenOn = true
        onDispose { view.keepScreenOn = before }
    }

    BackHandler { onBack() }

    Column(
        Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            TextButton(onClick = onBack) { Text("← Dashboard") }
            Text("GNSS", style = MaterialTheme.typography.titleLarge)
        }

        Card {
            Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
                Text("Receiver", style = MaterialTheme.typography.titleMedium)
                GnssReadout.receiverRows(telemetry, identity.fcGnss).forEach {
                    Text(it.text, style = MaterialTheme.typography.bodyMedium)
                }
                padCal?.takeIf { !it.rawGnss }?.let {
                    Text(
                        GnssReadout.NO_SURVEY_TEXT,
                        style = MaterialTheme.typography.bodySmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
            }
        }

        if (GnssReadout.showsBands(signalsL5)) {
            SatellitesCard(signals, now, GnssReadout.L1_BAND_TITLE, footer = null)
            SatellitesCard(signalsL5, now, GnssReadout.L5_BAND_TITLE, GnssReadout.SATELLITES_FOOTER)
        } else {
            SatellitesCard(signals, now, GnssReadout.SATELLITES_TITLE, GnssReadout.SATELLITES_FOOTER)
        }

        rawNav?.let { NavFilterCard(it, padMismatch = padCal?.padMismatch == true) }
        padCal?.takeIf { it.rawGnss }?.let { IonosphereCard(it, ionosphere) }
    }
}

/**
 * Each satellite's C/N0 now and over the last minute; greyed once the records
 * stop.  One for the satellites, or one a band.
 */
@Composable
private fun SatellitesCard(h: GnssSignalHistory, now: Double, title: String, footer: String?) {
    Card {
        Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
            Text(GnssReadout.satellitesHeader(h, title), style = MaterialTheme.typography.titleMedium)
            if (h.hasReport && h.rows.isNotEmpty()) {
                GnssSignalBars(h, now, Modifier.alpha(if (h.isLive(now)) 1f else 0.4f))
            } else {
                Text(
                    GnssReadout.satellitesWaitingText(h.hasReport),
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
            GnssReadout.satellitesStaleText(h, now)?.let {
                Text(it, style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.onSurfaceVariant)
            }
            footer?.let {
                Text(
                    it,
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
        }
    }
}

/** How GNSS feeds the raw-GNSS filter's state (the 0xD5 frame). */
@Composable
private fun NavFilterCard(s: RawNavStatus, padMismatch: Boolean) {
    Card {
        Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
            Text(GnssReadout.NAV_FILTER_TITLE, style = MaterialTheme.typography.titleMedium)
            if (padMismatch) {
                Text(
                    "Receiver's fix disagrees with its raw measurements — pad corrections off",
                    style = MaterialTheme.typography.bodyMedium,
                    color = TrTheme.colors.statusWarn,
                )
            }
            GnssReadout.navFilterRows(s).forEach { Text(it.text, style = MaterialTheme.typography.bodyMedium) }
            Text(
                GnssReadout.NAV_FILTER_FOOTER,
                style = MaterialTheme.typography.bodySmall,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
            )
        }
    }
}

/** The rocket's sets and the phone's, and getting the phone a fresh one. */
@Composable
private fun IonosphereCard(s: PadCalStatus, ionosphere: IonosphereSource?) {
    Card {
        Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
            Text(GnssReadout.IONOSPHERE_TITLE, style = MaterialTheme.typography.titleMedium)
            if (ionosphere != null) {
                PhoneIonosphere(s, ionosphere)
            } else {
                GnssReadout.ionosphereRows(s, null).take(2).forEach {
                    Text(it.text, style = MaterialTheme.typography.bodyMedium)
                }
                PadCalReadout.ionosphereReason(s)?.let { QuietLine(it) }
            }
            QuietLine(GnssReadout.IONOSPHERE_FOOTER)
        }
    }
}

/** The rows with the phone's set, and the Download button whenever online. */
@Composable
private fun PhoneIonosphere(s: PadCalStatus, ionosphere: IonosphereSource) {
    val held by ionosphere.held.collectAsState()
    val refreshing by ionosphere.refreshing.collectAsState()
    val outcome by ionosphere.lastDownload.collectAsState()
    val context = LocalContext.current
    val online by remember(context) { networkOnline(context) }.collectAsState(initial = true)
    val today = ionosphere.todayGpsDay()
    val k = held?.klobuchar
    GnssReadout.ionosphereRows(s, k).forEach {
        Text(it.text, style = MaterialTheme.typography.bodyMedium)
    }
    PadCalReadout.ionosphereReason(s)?.let { QuietLine(it) }
    when {
        refreshing -> Row(verticalAlignment = Alignment.CenterVertically) {
            CircularProgressIndicator(Modifier.size(16.dp), strokeWidth = 2.dp)
            Spacer(Modifier.width(10.dp))
            QuietLine(GnssReadout.IONOSPHERE_DOWNLOADING_TEXT)
        }
        online -> TextButton(onClick = { ionosphere.download() }) { Text(GnssReadout.IONOSPHERE_DOWNLOAD_TITLE) }
        GnssReadout.ionosphereIsStale(k, today) -> QuietLine(GnssReadout.IONOSPHERE_OFFLINE_TEXT)
    }
    if (!refreshing) GnssReadout.ionosphereDownloadText(outcome, today)?.let { QuietLine(it) }
}

@Composable
private fun QuietLine(text: String) {
    Text(text, style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.onSurfaceVariant)
}

